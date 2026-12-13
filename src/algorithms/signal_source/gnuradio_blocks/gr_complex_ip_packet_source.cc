/*!
 * \file gr_complex_ip_packet_source.cc
 *
 * \brief Receives ip frames containing samples in UDP frame encapsulation
 * using a high performance packet capture library (libpcap)
 * \author Javier Arribas jarribas (at) cttc.es
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * Copyright (C) 2010-2020  (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */


#include "gr_complex_ip_packet_source.h"
#include "command_event.h"
#include <gnuradio/io_signature.h>
#include <volk/volk.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <unistd.h>
#include <utility>
#if HAS_GENERIC_LAMBDA
#else
#include <boost/bind/bind.hpp>
#endif

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

const int FIFO_SIZE = 1472000;


struct byte_2bit_struct
{
    signed two_bit_sample : 2;  // <- 2 bits wide only
};

/* 4 bytes IP address */
typedef struct gr_ip_address
{
    u_char byte1;
    u_char byte2;
    u_char byte3;
    u_char byte4;
} gr_ip_address;


/* IPv4 header */
typedef struct gr_ip_header
{
    u_char ver_ihl;          // Version (4 bits) + Internet header length (4 bits)
    u_char tos;              // Type of service
    u_short tlen;            // Total length
    u_short identification;  // Identification
    u_short flags_fo;        // Flags (3 bits) + Fragment offset (13 bits)
    u_char ttl;              // Time to live
    u_char proto;            // Protocol
    u_short crc;             // Header checksum
    gr_ip_address saddr;     // Source address
    gr_ip_address daddr;     // Destination address
    u_int op_pad;            // Option + Padding
} gr_ip_header;


/* UDP header*/
typedef struct gr_udp_header
{
    u_short sport;  // Source port
    u_short dport;  // Destination port
    u_short len;    // Datagram length
    u_short crc;    // Checksum
} gr_udp_header;


Gr_Complex_Ip_Packet_Source::sptr
Gr_Complex_Ip_Packet_Source::make(std::string src_device,
    const std::string &origin_address,
    int udp_port,
    int udp_packet_size,
    int n_baseband_channels,
    const std::string &wire_sample_type,
    size_t item_size,
    bool IQ_swap_,
    Concurrent_Queue<pmt::pmt_t> *queue)
{
    return sptr(new Gr_Complex_Ip_Packet_Source(std::move(src_device),
        origin_address,
        udp_port,
        udp_packet_size,
        n_baseband_channels,
        wire_sample_type,
        item_size,
        IQ_swap_,
        queue));
}


/*
 * The private constructor
 */
Gr_Complex_Ip_Packet_Source::Gr_Complex_Ip_Packet_Source(std::string src_device,
    __attribute__((unused)) const std::string &origin_address,
    int udp_port,
    int udp_packet_size __attribute__((unused)),
    int n_baseband_channels,
    const std::string &wire_sample_type,
    size_t item_size,
    bool IQ_swap_,
    Concurrent_Queue<pmt::pmt_t> *queue)
    : gr::sync_block("gr_complex_ip_packet_source",
          gr::io_signature::make(0, 0, 0),
          gr::io_signature::make(1, 4, item_size)),  // 1 to 4 baseband complex channels
      d_pcap_thread(nullptr),
      d_queue(queue),
      d_dropped_packets(0),
      d_src_device(std::move(src_device)),
      descr(nullptr),
      fifo_buff(static_cast<char *>(volk_malloc(static_cast<int32_t>(FIFO_SIZE * sizeof(char)), volk_get_alignment()))),
      fifo_read_ptr(0),
      fifo_write_ptr(0),
      fifo_items(0),
      d_fifo_size(FIFO_SIZE),
      d_bytes_per_step(1),
      d_samples_per_step(1),
      d_sock_raw(-1),
      d_udp_port(udp_port),
      d_n_baseband_channels(n_baseband_channels),
      d_IQ_swap(IQ_swap_)
{
    memset(reinterpret_cast<char *>(&si_me), 0, sizeof(si_me));
    if (wire_sample_type == "cbyte")
        {
            d_wire_sample_type = 1;
            d_bytes_per_step = d_n_baseband_channels * 2;
        }
    else if (wire_sample_type == "c2bits")
        {
            d_wire_sample_type = 5;
            d_bytes_per_step = d_n_baseband_channels;  // one byte per channel
            d_samples_per_step = 2;                    // with two samples in each byte
            set_output_multiple(2);
        }
    else if (wire_sample_type == "c4bits")
        {
            d_wire_sample_type = 2;
            d_bytes_per_step = d_n_baseband_channels;
        }
    else if (wire_sample_type == "cfloat")
        {
            d_wire_sample_type = 3;
            d_bytes_per_step = d_n_baseband_channels * 8;
        }
    else if (wire_sample_type == "ishort")
        {
            d_wire_sample_type = 4;
            d_bytes_per_step = d_n_baseband_channels * 4;
        }
    else
        {
            volk_free(fifo_buff);
            throw std::invalid_argument("Custom_UDP_Signal_Source: sample_type " + wire_sample_type + " is not cbyte, c2bits, c4bits, cfloat or ishort");
        }
    if (d_bytes_per_step > 0)
        {
            d_fifo_size = FIFO_SIZE - (FIFO_SIZE % d_bytes_per_step);
        }
    std::cout << "Start Ethernet packet capture\n";
    std::cout << "Overflow events will be indicated by o's\n";
    std::cout << "d_wire_sample_type:" << d_wire_sample_type << '\n';
}


// Called by gnuradio to enable drivers, etc for i/o devices.
bool Gr_Complex_Ip_Packet_Source::start()
{
    std::cout << "gr_complex_ip_packet_source START\n";
    // open the ethernet device
    if (open() == true)
        {
            gr::thread::scoped_lock guard(d_setlock);
            // the capture thread gets its own copy of the device descriptor
            pcap_t *pcap_handle = descr;
            // start pcap capture thread
            d_pcap_thread = new boost::thread(
#if HAS_GENERIC_LAMBDA
                [this, pcap_handle] { my_pcap_loop_thread(pcap_handle); });
#else
                boost::bind(&Gr_Complex_Ip_Packet_Source::my_pcap_loop_thread, this, pcap_handle));
#endif
            return true;
        }
    // Nothing is left half open. Without the capture there are no samples and
    // the receiver would keep running with nothing to process, so it is told to stop.
    close_capture();
    LOG(WARNING) << "The capture of UDP packets on " << d_src_device << " could not be started. Stopping the receiver.";
    d_queue->push(pmt::make_any(command_event_make(200, 0)));
    return false;
}


// Called by gnuradio to disable drivers, etc for i/o devices.
bool Gr_Complex_Ip_Packet_Source::stop()
{
    std::cout << "gr_complex_ip_packet_source STOP\n";
    close_capture();
    gr::thread::scoped_lock guard(d_setlock);
    if (d_dropped_packets > 0)
        {
            LOG(WARNING) << "The UDP packet source dropped " << d_dropped_packets << " packets because its FIFO was full";
            d_dropped_packets = 0;
        }
    return true;
}


bool Gr_Complex_Ip_Packet_Source::check_topology(__attribute__((unused)) int ninputs, int noutputs)
{
    // Each demux step takes one byte group with all the channels of the
    // packets, so every one of them needs a connected output.
    if (noutputs != d_n_baseband_channels)
        {
            LOG(WARNING) << "Configuration error: the UDP packet source has " << noutputs << " connected outputs for " << d_n_baseband_channels << " baseband channels in the packets";
            return false;
        }
    return true;
}


void Gr_Complex_Ip_Packet_Source::close_capture()
{
    pcap_t *pcap_handle;
    boost::thread *pcap_thread;
    int sock;
    {
        gr::thread::scoped_lock guard(d_setlock);
        pcap_handle = descr;
        pcap_thread = d_pcap_thread;
        sock = d_sock_raw;
        descr = nullptr;
        d_pcap_thread = nullptr;
        d_sock_raw = -1;
    }
    // The lock is not held while waiting for the capture thread, which takes it
    // for each packet and could not end otherwise.
    if (pcap_thread != nullptr)
        {
            pcap_breakloop(pcap_handle);
            pcap_thread->join();
            delete pcap_thread;
        }
    if (pcap_handle != nullptr)
        {
            pcap_close(pcap_handle);
        }
    if (sock != -1)
        {
            ::close(sock);
        }
}


bool Gr_Complex_Ip_Packet_Source::open()
{
    std::array<char, PCAP_ERRBUF_SIZE> errbuf{};
    // boost::mutex::scoped_lock lock(d_mutex);  // hold mutex for duration of this function
    gr::thread::scoped_lock guard(d_setlock);
    // open device for reading
    // whole packets are captured: the callback checks the lengths in the headers against the captured bytes
    descr = pcap_open_live(d_src_device.c_str(), 65535, 1, 1000, errbuf.data());
    if (descr == nullptr)
        {
            std::cout << "Error opening Ethernet device " << d_src_device << '\n';
            std::cout << "Fatal Error in pcap_open_live(): " << std::string(errbuf.data()) << '\n';
            return false;
        }
    // bind UDP port to avoid automatic reply with ICMP port unreachable packets from kernel
    d_sock_raw = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (d_sock_raw == -1)
        {
            std::cout << "Error opening UDP socket\n";
            return false;
        }

    // zero out the structure
    memset(reinterpret_cast<char *>(&si_me), 0, sizeof(si_me));

    si_me.sin_family = AF_INET;
    si_me.sin_port = htons(d_udp_port);
    si_me.sin_addr.s_addr = htonl(INADDR_ANY);

    // bind socket to port
    if (bind(d_sock_raw, reinterpret_cast<struct sockaddr *>(&si_me), sizeof(si_me)) == -1)
        {
            std::cout << "Error opening UDP socket\n";
            return false;
        }
    return true;
}


Gr_Complex_Ip_Packet_Source::~Gr_Complex_Ip_Packet_Source()
{
    try
        {
            close_capture();  // stop() has normally done it already
        }
    catch (const std::exception &e)
        {
            LOG(WARNING) << "Exception when closing the capture of UDP packets: " << e.what();
        }
    catch (const boost::thread_interrupted &)
        {
            LOG(WARNING) << "Interrupted when closing the capture of UDP packets";
        }
    volk_free(fifo_buff);
    std::cout << "Stop Ethernet packet capture\n";
}


void Gr_Complex_Ip_Packet_Source::static_pcap_callback(u_char *args, const struct pcap_pkthdr *pkthdr,
    const u_char *packet)
{
    auto *bridge = reinterpret_cast<Gr_Complex_Ip_Packet_Source *>(args);
    bridge->pcap_callback(args, pkthdr, packet);
}


void Gr_Complex_Ip_Packet_Source::pcap_callback(__attribute__((unused)) u_char *args, const struct pcap_pkthdr *pkthdr,
    const u_char *packet)
{
    // boost::mutex::scoped_lock lock(d_mutex);  // hold mutex for duration of this function

    const gr_ip_header *ih;
    const gr_udp_header *uh;

    // eth frame parameters
    // **** UDP RAW PACKET DECODER ****
    gr::thread::scoped_lock guard(d_setlock);
    // Nothing in the packet is trusted: the headers and the payload must fit in
    // the captured bytes. Ethernet header: 14 bytes, IPv4: 20 or more, UDP: 8.
    const u_int captured_bytes = pkthdr->caplen;
    if ((captured_bytes >= 42) && (packet[12] == 0x08) && (packet[13] == 0x00))  // IP FRAME
        {
            // retrieve the position of the ip header
            ih = reinterpret_cast<const gr_ip_header *>(packet + 14);  // length of ethernet header

            // retrieve the position of the udp header
            u_int ip_len;
            ip_len = (ih->ver_ihl & 0xf) * 4;
            if (((ih->ver_ihl >> 4) != 4) || (ip_len < 20) || (captured_bytes < 14 + ip_len + 8) ||
                (ih->proto != 17) || ((ntohs(ih->flags_fo) & 0x1FFF) != 0))
                {
                    return;  // not IPv4, not UDP, cut short, or not the first fragment (no UDP header)
                }
            uh = reinterpret_cast<const gr_udp_header *>(reinterpret_cast<const u_char *>(ih) + ip_len);

            // convert from network byte order to host byte order
            // u_short sport;
            u_short dport;
            dport = ntohs(uh->dport);
            // sport = ntohs(uh->sport);
            if (dport == d_udp_port)
                {
                    // print ip addresses and udp ports
                    //            printf("%d.%d.%d.%d.%d -> %d.%d.%d.%d.%d\n",
                    //                   ih->saddr.byte1,
                    //                   ih->saddr.byte2,
                    //                   ih->saddr.byte3,
                    //                   ih->saddr.byte4,
                    //                   sport,
                    //                   ih->daddr.byte1,
                    //                   ih->daddr.byte2,
                    //                   ih->daddr.byte3,
                    //                   ih->daddr.byte4,
                    //                   dport);
                    //            std::cout<<"uh->len:"<<ntohs(uh->len)<< '\n';

                    int payload_length_bytes = ntohs(uh->len) - 8;  // total udp packet length minus the header length
                    if ((payload_length_bytes <= 0) || (static_cast<u_int>(payload_length_bytes) > captured_bytes - 14 - ip_len - 8))
                        {
                            return;  // the length field is wrong, or the payload was not captured whole
                        }
                    // read the payload bytes and insert them into the shared circular buffer
                    const u_char *udp_payload = (reinterpret_cast<const u_char *>(uh) + sizeof(gr_udp_header));
                    if (fifo_items <= (d_fifo_size - payload_length_bytes))
                        {
                            int aligned_write_items = d_fifo_size - fifo_write_ptr;
                            if (aligned_write_items >= payload_length_bytes)
                                {
                                    // write all in a single memcpy
                                    memcpy(&fifo_buff[fifo_write_ptr], &udp_payload[0], payload_length_bytes);  // size in bytes
                                    fifo_write_ptr += payload_length_bytes;
                                    if (fifo_write_ptr == d_fifo_size)
                                        {
                                            fifo_write_ptr = 0;
                                        }
                                    fifo_items += payload_length_bytes;
                                }
                            else
                                {
                                    // two step wrap write
                                    memcpy(&fifo_buff[fifo_write_ptr], &udp_payload[0], aligned_write_items);  // size in bytes
                                    fifo_write_ptr = payload_length_bytes - aligned_write_items;
                                    memcpy(&fifo_buff[0], &udp_payload[aligned_write_items], fifo_write_ptr);  // size in bytes
                                    fifo_items += payload_length_bytes;
                                }
                            d_fifo_has_samples.notify_one();
                        }
                    else
                        {
                            // notify overflow
                            std::cout << "o" << std::flush;
                            // The packet is dropped. The log tells how many, once
                            // per second at most.
                            d_dropped_packets++;
                            const auto now = std::chrono::steady_clock::now();
                            if (now >= d_next_overflow_report)
                                {
                                    LOG(WARNING) << "The FIFO of the UDP packet source is full: " << d_dropped_packets << " packets dropped so far";
                                    d_next_overflow_report = now + std::chrono::seconds(1);
                                }
                        }
                }
        }
}


void Gr_Complex_Ip_Packet_Source::my_pcap_loop_thread(pcap_t *pcap_handle)
{
    const int status = pcap_loop(pcap_handle, -1, Gr_Complex_Ip_Packet_Source::static_pcap_callback, reinterpret_cast<u_char *>(this));
    if (status == PCAP_ERROR_BREAK)
        {
            return;  // ended by close_capture()
        }
    // The capture ended on its own: no more samples, so the receiver is told to stop.
    const std::string reason = (status == PCAP_ERROR) ? std::string(": ") + pcap_geterr(pcap_handle) : std::string();
    LOG(WARNING) << "The capture of UDP packets on " << d_src_device << " ended" << reason << ". Stopping the receiver.";
    d_queue->push(pmt::make_any(command_event_make(200, 0)));
}


void Gr_Complex_Ip_Packet_Source::demux_samples(const gr_vector_void_star &output_items, int num_samples_readed)
{
    if (d_wire_sample_type == 5)
        {
            // interleaved 2-bit I 2-bit Q samples packed in bytes: 1 byte -> 2 complex samples
            byte_2bit_struct sample{};  // <- 2 bits wide only
            int real;
            int imag;
            for (int nsample = 0; nsample < num_samples_readed; nsample += 2)
                {
                    for (const auto &output_item : output_items)
                        {
                            // Read packed input sample (1 byte = 2 complex samples)
                            // *     Packing Order
                            // *     Most Significant Nibble  - Sample n
                            // *     Least Significant Nibble - Sample n+1
                            // *     Bit Packing order in Nibble Q1 Q0 I1 I0
                            // normal
                            int8_t c = fifo_buff[fifo_read_ptr++];

                            // Q[n]
                            sample.two_bit_sample = (c >> 6) & 3;
                            imag = (2 * static_cast<int8_t>(sample.two_bit_sample) + 1);
                            // I[n]
                            sample.two_bit_sample = (c >> 4) & 3;
                            real = (2 * static_cast<int8_t>(sample.two_bit_sample) + 1);

                            if (d_IQ_swap)
                                {
                                    static_cast<gr_complex *>(output_item)[nsample] = gr_complex(real, imag);
                                }
                            else
                                {
                                    static_cast<gr_complex *>(output_item)[nsample] = gr_complex(imag, real);
                                }


                            // Q[n+1]
                            sample.two_bit_sample = (c >> 2) & 3;
                            imag = (2 * static_cast<int8_t>(sample.two_bit_sample) + 1);
                            // I[n+1]
                            sample.two_bit_sample = c & 3;
                            real = (2 * static_cast<int8_t>(sample.two_bit_sample) + 1);

                            if (d_IQ_swap)
                                {
                                    static_cast<gr_complex *>(output_item)[nsample + 1] = gr_complex(real, imag);
                                }
                            else
                                {
                                    static_cast<gr_complex *>(output_item)[nsample + 1] = gr_complex(imag, real);
                                }
                        }
                    if (fifo_read_ptr == d_fifo_size)
                        {
                            fifo_read_ptr = 0;
                        }
                }
        }
    else
        {
            for (int n = 0; n < num_samples_readed; n++)
                {
                    switch (d_wire_sample_type)
                        {
                        case 1:  // interleaved byte samples
                            for (const auto &output_item : output_items)
                                {
                                    int8_t real;
                                    int8_t imag;
                                    real = fifo_buff[fifo_read_ptr++];
                                    imag = fifo_buff[fifo_read_ptr++];
                                    if (d_IQ_swap)
                                        {
                                            static_cast<gr_complex *>(output_item)[n] = gr_complex(real, imag);
                                        }
                                    else
                                        {
                                            static_cast<gr_complex *>(output_item)[n] = gr_complex(imag, real);
                                        }
                                }
                            break;
                        case 2:  // 4-bit samples
                            for (const auto &output_item : output_items)
                                {
                                    int8_t real;
                                    int8_t imag;
                                    uint8_t tmp_char2;
                                    tmp_char2 = fifo_buff[fifo_read_ptr] & 0x0F;
                                    if (tmp_char2 >= 8)
                                        {
                                            real = 2 * (tmp_char2 - 16) + 1;
                                        }
                                    else
                                        {
                                            real = 2 * tmp_char2 + 1;
                                        }
                                    tmp_char2 = fifo_buff[fifo_read_ptr++] >> 4;
                                    tmp_char2 = tmp_char2 & 0x0F;
                                    if (tmp_char2 >= 8)
                                        {
                                            imag = 2 * (tmp_char2 - 16) + 1;
                                        }
                                    else
                                        {
                                            imag = 2 * tmp_char2 + 1;
                                        }
                                    if (d_IQ_swap)
                                        {
                                            static_cast<gr_complex *>(output_item)[n] = gr_complex(imag, real);
                                        }
                                    else
                                        {
                                            static_cast<gr_complex *>(output_item)[n] = gr_complex(real, imag);
                                        }
                                }
                            break;
                        case 3:  // interleaved float samples
                            for (const auto &output_item : output_items)
                                {
                                    float real;
                                    float imag;
                                    memcpy(&real, &fifo_buff[fifo_read_ptr], sizeof(real));
                                    fifo_read_ptr += 4;  // Four bytes in float
                                    memcpy(&imag, &fifo_buff[fifo_read_ptr], sizeof(imag));
                                    fifo_read_ptr += 4;  // Four bytes in float
                                    if (d_IQ_swap)
                                        {
                                            static_cast<gr_complex *>(output_item)[n] = gr_complex(real, imag);
                                        }
                                    else
                                        {
                                            static_cast<gr_complex *>(output_item)[n] = gr_complex(imag, real);
                                        }
                                }
                            break;
                        case 4:  // interleaved short samples
                            for (const auto &output_item : output_items)
                                {
                                    int16_t real;
                                    int16_t imag;
                                    memcpy(&real, &fifo_buff[fifo_read_ptr], sizeof(real));
                                    fifo_read_ptr += 2;  // two bytes in short
                                    memcpy(&imag, &fifo_buff[fifo_read_ptr], sizeof(imag));
                                    fifo_read_ptr += 2;  // two bytes in short
                                    if (d_IQ_swap)
                                        {
                                            static_cast<gr_complex *>(output_item)[n] = gr_complex(real, imag);
                                        }
                                    else
                                        {
                                            static_cast<gr_complex *>(output_item)[n] = gr_complex(imag, real);
                                        }
                                }
                            break;
                        default:
                            break;  // not reachable: the constructor rejects unknown sample types
                        }
                    if (fifo_read_ptr == d_fifo_size)
                        {
                            fifo_read_ptr = 0;
                        }
                }
        }
}


int Gr_Complex_Ip_Packet_Source::work(int noutput_items,
    __attribute__((unused)) gr_vector_const_void_star &input_items,
    gr_vector_void_star &output_items)
{
    // send samples to next GNU Radio block
    int items_in_fifo;
    {
        // the capture thread writes the FIFO and its counter
        gr::thread::scoped_lock guard(d_setlock);
        if (descr == nullptr)
            {
                return this->WORK_DONE;  // the capture could not be started, see start()
            }
        // Wait here for the capture thread instead of returning without samples
        // at once: GNU Radio would not call this function again until 250 ms
        // later, and the FIFO does not hold that much at high sample rates.
        // The wait has a time limit because nothing ends it when the flow graph
        // is stopped and no packets arrive.
        if (!d_fifo_has_samples.wait_for(guard, std::chrono::milliseconds(100),
                [this] { return fifo_items >= d_bytes_per_step; }))
            {
                return 0;
            }
        items_in_fifo = fifo_items;
    }

    // whole demux steps only: what is asked for, or what we have
    const int steps = std::min(noutput_items / d_samples_per_step, items_in_fifo / d_bytes_per_step);
    const int num_samples_readed = steps * d_samples_per_step;
    const int bytes_requested = steps * d_bytes_per_step;

    // read all in a single loop
    demux_samples(output_items, num_samples_readed);  // it also increases the fifo read pointer

    {
        // update fifo items. The bytes are given back to the capture thread
        // only now, once they have been read.
        gr::thread::scoped_lock guard(d_setlock);
        fifo_items -= bytes_requested;
    }

    for (uint64_t n = 0; n < output_items.size(); n++)
        {
            produce(static_cast<int>(n), num_samples_readed);
        }
    return this->WORK_CALLED_PRODUCE;
}
