/*!
 * \file gnss_sdr_timestamp.h
 * \brief  GNURadio block that adds to sample stream timestamp metadata information stored on a sepparated file
 * \author Javier Arribas, 2021. jarribas(at)cttc.es
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * Copyright (C) 2010-2021  (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */


#include "gnss_sdr_timestamp.h"
#include "command_event.h"
#include <gnuradio/io_signature.h>  // for io_signature
#include <pmt/pmt.h>                // for make_any
#include <pmt/pmt_sugar.h>          // for mp
#include <algorithm>                // for min
#include <cmath>
#include <cstring>  // for memcpy
#include <iostream>
#include <memory>
#include <utility>


Gnss_Sdr_Timestamp::Gnss_Sdr_Timestamp(size_t sizeof_stream_item,
    std::string timestamp_file, double clock_offset_ms, int items_to_samples, uint64_t items_to_skip)
    : gr::sync_block("Timestamp",
          gr::io_signature::make(1, 20, sizeof_stream_item),
          gr::io_signature::make(1, 20, sizeof_stream_item)),
      d_timefile(std::move(timestamp_file)),
      d_clock_offset_ms(clock_offset_ms),
      d_fraction_ms_offset(modf(d_clock_offset_ms, &d_integer_ms_offset)),  // optional clockoffset parameter to convert UTC timestamps to GPS time in some receiver's configuration
      d_items_to_samples(items_to_samples),
      d_items_to_skip(items_to_skip),
      d_next_timetag_samplecount(0),
      d_get_next_timetag(true),
      d_no_more_timetags(false)
{
}


gnss_shared_ptr<Gnss_Sdr_Timestamp> gnss_sdr_make_Timestamp(size_t sizeof_stream_item, std::string timestamp_file, double clock_offset_ms, int items_to_samples, uint64_t items_to_skip)
{
    gnss_shared_ptr<Gnss_Sdr_Timestamp> Timestamp_(new Gnss_Sdr_Timestamp(sizeof_stream_item, std::move(timestamp_file), clock_offset_ms, items_to_samples, items_to_skip));
    return Timestamp_;
}


bool Gnss_Sdr_Timestamp::read_next_timetag()
{
    d_timefilestream.read(reinterpret_cast<char*>(&d_next_timetag_samplecount), sizeof(uint64_t));
    if (!d_timefilestream)
        {
            return false;
        }
    d_timefilestream.read(reinterpret_cast<char*>(&next_timetag.week), sizeof(int32_t));
    if (!d_timefilestream)
        {
            return false;
        }
    d_timefilestream.read(reinterpret_cast<char*>(&next_timetag.tow_ms), sizeof(int32_t));
    if (!d_timefilestream)
        {
            return false;
        }
    return true;
}


bool Gnss_Sdr_Timestamp::start()
{
    d_timefilestream.open(d_timefile, std::ios::in | std::ios::binary);

    if (d_timefilestream.is_open() == false)
        {
            std::cout << "ERROR: Could not open timestamp file: " << d_timefile << "\n";
            return false;
        }
    else
        {
            return true;
        }
}


int Gnss_Sdr_Timestamp::work(int noutput_items,
    gr_vector_const_void_star& input_items,
    gr_vector_void_star& output_items)
{
    // multichannel support
    for (size_t ch = 0; ch < output_items.size(); ch++)
        {
            std::memcpy(output_items[ch], input_items[ch], noutput_items * input_signature()->sizeof_stream_item(ch));
        }

    // Position in the capture of the items of this call (all the channels carry
    // the same number of items). A time tag is attached to its own item, so
    // every record that falls in this call is delivered, whatever their spacing.
    const uint64_t first_item = d_items_to_skip + this->nitems_written(0);
    const uint64_t end_item = first_item + static_cast<uint64_t>(noutput_items);
    while (d_no_more_timetags == false)
        {
            if (d_get_next_timetag == true)
                {
                    if (read_next_timetag() == false)
                        {
                            // End of the time tag file, or no file at all
                            d_no_more_timetags = true;
                            break;
                        }
                    d_get_next_timetag = false;
                }
            const uint64_t timetag_item = d_next_timetag_samplecount * static_cast<uint64_t>(d_items_to_samples);
            if (timetag_item >= end_item)
                {
                    break;  // it belongs to a later call
                }
            if (timetag_item >= first_item)
                {
                    for (size_t ch = 0; ch < output_items.size(); ch++)
                        {
                            const std::shared_ptr<GnssTime> tmp_obj = std::make_shared<GnssTime>(GnssTime());
                            tmp_obj->tow_ms = next_timetag.tow_ms + static_cast<int>(d_integer_ms_offset);
                            tmp_obj->week = next_timetag.week;
                            tmp_obj->tow_ms_fraction = d_fraction_ms_offset;
                            tmp_obj->rx_time = 0;
                            add_item_tag(ch, timetag_item - d_items_to_skip, pmt::mp("timetag"), pmt::make_any(tmp_obj));
                        }
                }
            // A time tag before first_item belongs to an item that was skipped: it is dropped
            d_get_next_timetag = true;
        }

    return noutput_items;
}
