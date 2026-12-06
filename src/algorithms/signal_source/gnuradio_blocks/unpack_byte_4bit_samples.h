/*!
 * \file unpack_byte_4bit_samples.h
 *
 * \brief Unpacks complex samples of 4 bits per component, packed one sample
 * per byte, to shorts.
 *
 *     7   6   5   4   3   2   1   0     : Bit number
 *    b_3 b_2 b_1 b_0 a_3 a_2 a_1 a_0    : a is the first component, b the second
 *
 *  Each component is a two's complement integer x (from -8 to 7), delivered
 *  as 2*x + 1 (odd values from -15 to 15). The output is a, b, a, b, ...
 *  (I, Q, I, Q, ... or Q, I, Q, I, ... depending on the file).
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

#ifndef GNSS_SDR_UNPACK_BYTE_4BIT_SAMPLES_H
#define GNSS_SDR_UNPACK_BYTE_4BIT_SAMPLES_H

#include "gnss_block_interface.h"
#include <gnuradio/sync_interpolator.h>

/** \addtogroup Signal_Source
 * \{ */
/** \addtogroup Signal_Source_gnuradio_blocks
 * \{ */


class unpack_byte_4bit_samples;

using unpack_byte_4bit_samples_sptr = gnss_shared_ptr<unpack_byte_4bit_samples>;

unpack_byte_4bit_samples_sptr make_unpack_byte_4bit_samples();

/*!
 * \brief This class takes bytes that hold one complex sample each (4 bits per
 * component) and delivers two shorts per byte: first the component in the low
 * nibble, then the component in the high nibble.
 */
class unpack_byte_4bit_samples : public gr::sync_interpolator
{
public:
    ~unpack_byte_4bit_samples() = default;
    int work(int noutput_items,
        gr_vector_const_void_star &input_items,
        gr_vector_void_star &output_items);

private:
    friend unpack_byte_4bit_samples_sptr make_unpack_byte_4bit_samples();
    unpack_byte_4bit_samples();
};


/** \} */
/** \} */
#endif  // GNSS_SDR_UNPACK_BYTE_4BIT_SAMPLES_H
