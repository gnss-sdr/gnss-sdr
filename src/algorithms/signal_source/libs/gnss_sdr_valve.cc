/*!
 * \file gnss_sdr_valve.cc
 * \brief Implementation of a GNU Radio block that sends a STOP message to the
 * control queue right after a specific number of samples have passed through it.
 * \author Javier Arribas, 2018. jarribas(at)cttc.es
 * \author Carlos Aviles, 2010. carlos.avilesr(at)googlemail.com
 * \author Carles Fernandez, 2026 carles.fernandez(at)cttc.es
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * Copyright (C) 2010-2026  (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */

#include "gnss_sdr_valve.h"
#include "command_event.h"
#include "deterministic_clock.h"
#include <gnuradio/io_signature.h>  // for io_signature
#include <algorithm>                // for min
#include <cstring>                  // for memcpy

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/check.h>
#include <absl/log/log.h>
#endif

Gnss_Sdr_Valve::Gnss_Sdr_Valve(size_t sizeof_stream_item,
    uint64_t nitems,
    Concurrent_Queue<pmt::pmt_t>* queue,
    bool stop_flowgraph,
    int n_streams) : gr::sync_block("valve",
                         gr::io_signature::make(n_streams, n_streams, sizeof_stream_item),
                         gr::io_signature::make(n_streams, n_streams, sizeof_stream_item)),
                     d_nitems(nitems),
                     d_ncopied_items(0),
                     d_queue(queue),
                     d_stop_flowgraph(stop_flowgraph),
                     d_open_valve(false)
{
}


gnss_shared_ptr<Gnss_Sdr_Valve> gnss_sdr_make_valve(size_t sizeof_stream_item, uint64_t nitems, Concurrent_Queue<pmt::pmt_t>* queue, bool stop_flowgraph)
{
    gnss_shared_ptr<Gnss_Sdr_Valve> valve_(new Gnss_Sdr_Valve(sizeof_stream_item, nitems, queue, stop_flowgraph, 1));
    return valve_;
}


gnss_shared_ptr<Gnss_Sdr_Valve> gnss_sdr_make_valve(size_t sizeof_stream_item, uint64_t nitems, Concurrent_Queue<pmt::pmt_t>* queue, bool stop_flowgraph, int n_streams)
{
    CHECK(n_streams > 0) << "A valve must have at least one stream";
    gnss_shared_ptr<Gnss_Sdr_Valve> valve_(new Gnss_Sdr_Valve(sizeof_stream_item, nitems, queue, stop_flowgraph, n_streams));
    return valve_;
}


gnss_shared_ptr<Gnss_Sdr_Valve> gnss_sdr_make_valve(size_t sizeof_stream_item, uint64_t nitems, Concurrent_Queue<pmt::pmt_t>* queue)
{
    gnss_shared_ptr<Gnss_Sdr_Valve> valve_(new Gnss_Sdr_Valve(sizeof_stream_item, nitems, queue, true, 1));
    return valve_;
}


void Gnss_Sdr_Valve::open_valve()
{
    d_open_valve = true;
}


bool Gnss_Sdr_Valve::dump_to_file(const std::string& filename)
{
    d_dump_file.open(filename.c_str(), std::ios::out | std::ios::binary | std::ios::trunc);
    if (!d_dump_file.is_open())
        {
            LOG(WARNING) << "Valve: unable to open the dump file " << filename;
            return false;
        }
    d_dump_filename = filename;
    return true;
}


void Gnss_Sdr_Valve::write_dump(const void* items, uint64_t nitems)
{
    if (d_dump_file.is_open())
        {
            d_dump_file.write(static_cast<const char*>(items), static_cast<std::streamsize>(nitems * input_signature()->sizeof_stream_item(0)));
            check_dump();
        }
}


void Gnss_Sdr_Valve::flush_dump()
{
    if (d_dump_file.is_open())
        {
            d_dump_file.flush();
            check_dump();
        }
}


void Gnss_Sdr_Valve::check_dump()
{
    if (!d_dump_file)
        {
            // reported once: the file is closed and the receiver goes on without the dump
            LOG(WARNING) << "Valve: error writing to the dump file " << d_dump_filename
                         << ". The dump stops here and the file is incomplete.";
            d_dump_file.close();
        }
}


bool Gnss_Sdr_Valve::stop()
{
    flush_dump();
    return true;
}


int Gnss_Sdr_Valve::work(int noutput_items,
    gr_vector_const_void_star& input_items,
    gr_vector_void_star& output_items)
{
    if (d_open_valve == false)
        {
            if (input_items.size() != output_items.size())
                {
                    LOG(ERROR) << "Valve input and output stream counts must match";
                    return -1;
                }
            if (d_ncopied_items >= d_nitems)
                {
                    LOG(INFO) << "Stopping receiver, " << d_ncopied_items << " samples processed";
                    flush_dump();  // the dump is complete before the receiver is told to stop
                    if (!DeterministicClock::instance().enabled())
                        {
                            d_queue->push(pmt::make_any(command_event_make(200, 0)));
                        }
                    // else the receiver stops once the samples have gone through the flowgraph
                    if (d_stop_flowgraph)
                        {
                            return -1;  // Done!
                        }
                    return 0;  // do not produce or consume
                }
            uint64_t n = std::min(d_nitems - d_ncopied_items, static_cast<uint64_t>(noutput_items));
            if (n == 0)
                {
                    return 0;
                }
            // multichannel support
            for (size_t ch = 0; ch < output_items.size(); ch++)
                {
                    std::memcpy(output_items[ch], input_items[ch], n * input_signature()->sizeof_stream_item(ch));
                }
            write_dump(input_items[0], n);
            d_ncopied_items += n;
            return n;
        }
    if (input_items.size() != output_items.size())
        {
            LOG(ERROR) << "Valve input and output stream counts must match";
            return -1;
        }
    for (size_t ch = 0; ch < output_items.size(); ch++)
        {
            std::memcpy(output_items[ch], input_items[ch], noutput_items * input_signature()->sizeof_stream_item(ch));
        }
    write_dump(input_items[0], static_cast<uint64_t>(noutput_items));
    return noutput_items;
}
