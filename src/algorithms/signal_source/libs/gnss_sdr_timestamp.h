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


#ifndef GNSS_SDR_GNSS_SDR_TIMESTAMP_H
#define GNSS_SDR_GNSS_SDR_TIMESTAMP_H

#include "gnss_block_interface.h"
#include "gnss_time.h"
#include <gnuradio/sync_block.h>  // for sync_block
#include <gnuradio/types.h>       // for gr_vector_const_void_star
#include <pmt/pmt.h>
#include <cstddef>  // for size_t
#include <cstdint>
#include <fstream>
#include <string>

/** \addtogroup Signal_Source
 * \{ */
/** \addtogroup Signal_Source_libs
 * \{ */


class Gnss_Sdr_Timestamp;

/*!
 * \brief Makes a block that copies its input and attaches to it the time tags
 * read from timestamp_file. Each record of the file holds the sample count
 * from the beginning of the capture (uint64_t), the week number (int32_t) and
 * the time of week in ms (int32_t). A sample is items_to_samples items of the
 * stream, and items_to_skip is the number of items of the capture that come
 * before the first one received by this block (those skipped in the file).
 */
gnss_shared_ptr<Gnss_Sdr_Timestamp> gnss_sdr_make_Timestamp(
    size_t sizeof_stream_item,
    std::string timestamp_file,
    double clock_offset_ms,
    int items_to_samples,
    uint64_t items_to_skip = 0);


class Gnss_Sdr_Timestamp : public gr::sync_block
{
public:
    int work(int noutput_items,
        gr_vector_const_void_star& input_items,
        gr_vector_void_star& output_items);
    bool start();

private:
    friend gnss_shared_ptr<Gnss_Sdr_Timestamp> gnss_sdr_make_Timestamp(
        size_t sizeof_stream_item,
        std::string timestamp_file,
        double clock_offset_ms,
        int items_to_samples,
        uint64_t items_to_skip);

    Gnss_Sdr_Timestamp(size_t sizeof_stream_item,
        std::string timestamp_file,
        double clock_offset_ms,
        int items_to_samples,
        uint64_t items_to_skip);

    bool read_next_timetag();
    std::string d_timefile;
    std::fstream d_timefilestream;
    GnssTime next_timetag{};
    double d_clock_offset_ms;
    double d_fraction_ms_offset;
    double d_integer_ms_offset;
    int d_items_to_samples;
    uint64_t d_items_to_skip;
    uint64_t d_next_timetag_samplecount;
    bool d_get_next_timetag;
    bool d_no_more_timetags;
};


/** \} */
/** \} */
#endif  // GNSS_SDR_GNSS_SDR_TIMESTAMP_H
