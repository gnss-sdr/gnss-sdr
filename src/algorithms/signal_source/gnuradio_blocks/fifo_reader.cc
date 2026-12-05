/*!
 * \file fifo_reader.cc
 *
 * \brief Implementation of the class to retrieve samples from an existing Unix FIFO
 * \author Malte Lenhart, 2021. malte.lenhart(at)mailbox.org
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

#include "fifo_reader.h"
#include "command_event.h"
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <sys/select.h>
#include <sys/stat.h>
#include <system_error>
#include <thread>
#include <unistd.h>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

namespace
{
// Samples gathered in each call to work(): what a default stream buffer
// offers, however large the buffer after this block.
const int MAX_ITEMS_PER_CALL = 4096;

// Time that a call to work() can take to gather them. GNU Radio cannot stop a
// block that does not return from work().
const int MAX_WAIT_MS = 100;

// Time that a call to work() waits when it has nothing to deliver because
// nobody has the FIFO open for writing. GNU Radio 3.7 calls again at once a
// source that delivers nothing, which would keep a processor busy until a
// writer comes; later versions wait up to 250 ms by themselves.
const int NO_WRITER_WAIT_MS = 10;

// Waits until there is something to read in the FIFO, for timeout_ms at most.
// Returns false if it cannot wait.
bool wait_for_data(int fd, int timeout_ms)
{
    if (fd >= FD_SETSIZE)
        {
            // Out of the reach of select(): short waits, for the reason below
            struct pollfd fifo = {fd, POLLIN, 0};
            return ::poll(&fifo, 1, std::min(timeout_ms, 1)) >= 0 || errno == EINTR;
        }
    // Not poll(): in macOS it misses the data of a writer that waits in a
    // write larger than the FIFO buffer, as cat does.
    fd_set read_set;
    FD_ZERO(&read_set);
    FD_SET(fd, &read_set);
    struct timeval timeout = {timeout_ms / 1000, (timeout_ms % 1000) * 1000};
    return ::select(fd + 1, &read_set, nullptr, nullptr, &timeout) >= 0 || errno == EINTR;
}
}  // namespace


// initial construction; pass to private constructor
FifoReader::sptr FifoReader::make(const std::string &file_name, const std::string &sample_type, Concurrent_Queue<pmt::pmt_t> *queue)
{
    return gnuradio::get_initial_sptr(new FifoReader(file_name, sample_type, queue));
}


// private constructor called by ::make
FifoReader::FifoReader(const std::string &file_name, const std::string &sample_type, Concurrent_Queue<pmt::pmt_t> *queue)
    : gr::sync_block("fifo_reader",
          gr::io_signature::make(0, 0, 0),                    // no input
          gr::io_signature::make(1, 1, sizeof(gr_complex))),  // <+MIN_OUT+>, <+MAX_OUT+>, sizeof(<+OTYPE+>)
      file_name_(file_name),
      queue_(queue),
      bytes_per_sample_(0),
      pending_bytes_(0),
      fd_(-1),
      sample_type_(SampleType::ISHORT)
{
    if (sample_type == "ishort")
        {
            // ishort == int16_t
            sample_type_ = SampleType::ISHORT;
            bytes_per_sample_ = 2 * sizeof(int16_t);
        }
    else if (sample_type == "ibyte")
        {
            // ibyte == int8_t
            sample_type_ = SampleType::IBYTE;
            bytes_per_sample_ = 2 * sizeof(int8_t);
        }
    else if (sample_type == "gr_complex")
        {
            // gr_complex == complex<float>
            sample_type_ = SampleType::GR_COMPLEX;
            bytes_per_sample_ = sizeof(gr_complex);
        }
    else
        {
            // please see gr_complex_ip_packet_source for inspiration on how to implement other sample types
            throw std::invalid_argument("Fifo_Signal_Source: sample_type " + sample_type + " is not ishort, ibyte or gr_complex");
        }

    // A FIFO that cannot be read is a configuration error. It is not opened
    // until start(): opening it here would let a waiting writer go before the
    // flow graph runs.
    struct stat file_info;
    if (::stat(file_name_.c_str(), &file_info) != 0 || ::access(file_name_.c_str(), R_OK) != 0)
        {
            throw std::invalid_argument("Fifo_Signal_Source: cannot read " + file_name_ + ": " + std::generic_category().message(errno));
        }
    if (S_ISDIR(file_info.st_mode))
        {
            throw std::invalid_argument("Fifo_Signal_Source: cannot read " + file_name_ + ": it is a directory");
        }

    buffer_.resize(MAX_ITEMS_PER_CALL * bytes_per_sample_);
    DLOG(INFO) << "Starting FifoReader";
}


FifoReader::~FifoReader()
{
    close_fifo();
}


bool FifoReader::start()
{
    if (fd_ >= 0)
        {
            return true;
        }
    // Neither this open nor the reads in work() wait: the receiver could not
    // be stopped while this block is held in a system call, with no writer at
    // the other end of the FIFO or with one that sends nothing.
    fd_ = ::open(file_name_.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd_ < 0)
        {
            stop_receiver("opening", errno);
            return false;
        }
    pending_bytes_ = 0;
    return true;
}


bool FifoReader::stop()
{
    close_fifo();
    return true;
}


void FifoReader::close_fifo()
{
    if (fd_ >= 0)
        {
            ::close(fd_);
            fd_ = -1;
        }
    pending_bytes_ = 0;
}


void FifoReader::stop_receiver(const std::string &action, int error_number) const
{
    LOG(WARNING) << "Fifo_Signal_Source: error " << action << " " << file_name_ << ": "
                 << std::generic_category().message(error_number) << ". Stopping the receiver.";
    if (queue_ != nullptr)
        {
            queue_->push(pmt::make_any(command_event_make(200, 0)));
        }
}


// work loop
int FifoReader::work(int noutput_items,
    __attribute__((unused)) gr_vector_const_void_star &input_items,
    gr_vector_void_star &output_items)
{
    if (fd_ < 0)
        {
            // start() could not open the FIFO and has told the receiver to stop
            return this->WORK_DONE;
        }

    // Gather samples until there are enough of them, the writer goes away or
    // the time is over. The bytes of an unfinished sample stay in the buffer
    // for the next call.
    const size_t wanted_bytes = static_cast<size_t>(std::min(noutput_items, MAX_ITEMS_PER_CALL)) * bytes_per_sample_;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(MAX_WAIT_MS);
    size_t available_bytes = pending_bytes_;
    bool end_of_stream = false;
    while (available_bytes < wanted_bytes)
        {
            const ssize_t bytes_read = ::read(fd_, buffer_.data() + available_bytes, wanted_bytes - available_bytes);
            if (bytes_read == 0)
                {
                    // End of file: nobody has the FIFO open for writing
                    end_of_stream = true;
                    break;
                }
            if (bytes_read < 0 && errno != EAGAIN && errno != EINTR)
                {
                    stop_receiver("reading", errno);
                    return this->WORK_DONE;
                }
            if (bytes_read > 0)
                {
                    available_bytes += static_cast<size_t>(bytes_read);
                    if (available_bytes == wanted_bytes)
                        {
                            break;
                        }
                }
            // A writer has the FIFO open and there is nothing else to read yet
            const auto remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
            if (remaining_ms <= 0 || !wait_for_data(fd_, static_cast<int>(remaining_ms)))
                {
                    break;
                }
        }

    const size_t samples = available_bytes / bytes_per_sample_;
    auto *out = static_cast<gr_complex *>(output_items[0]);
    const auto *bytes = reinterpret_cast<const int8_t *>(buffer_.data());
    switch (sample_type_)
        {
        case SampleType::ISHORT:
            for (size_t n = 0; n < samples; n++)
                {
                    int16_t real = 0;
                    int16_t imag = 0;
                    std::memcpy(&real, buffer_.data() + n * bytes_per_sample_, sizeof(int16_t));
                    std::memcpy(&imag, buffer_.data() + n * bytes_per_sample_ + sizeof(int16_t), sizeof(int16_t));
                    out[n] = gr_complex(real, imag);
                }
            break;
        case SampleType::IBYTE:
            for (size_t n = 0; n < samples; n++)
                {
                    out[n] = gr_complex(bytes[2 * n], bytes[2 * n + 1]);
                }
            break;
        case SampleType::GR_COMPLEX:
            std::memcpy(out, buffer_.data(), samples * sizeof(gr_complex));
            break;
        }

    // A writer that leaves a sample unfinished does not shift the samples of
    // the next writer.
    const size_t used_bytes = samples * bytes_per_sample_;
    pending_bytes_ = end_of_stream ? 0 : available_bytes - used_bytes;
    if (pending_bytes_ > 0 && used_bytes > 0)
        {
            std::memmove(buffer_.data(), buffer_.data() + used_bytes, pending_bytes_);
        }

    if (end_of_stream && samples == 0)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(NO_WRITER_WAIT_MS));
        }

    return static_cast<int>(samples);
}
