/*!
 * \file freq_xlating_fir_filter_dp_ccf.h
 * \brief A frequency-translating decimating FIR filter whose frequency
 * translation is carried in double precision.
 *
 * It computes what GNU Radio's freq_xlating_fir_filter_ccf computes: the
 * taps turned, about the middle tap, into a band-pass filter centred on the
 * intermediate frequency, applied at every decimation-th input sample, and
 * the output turned down by the intermediate frequency. Its output equals
 * that of GNU Radio 3.9 and later, phase included. GNU Radio 3.7 and 3.8
 * leave the middle tap's phase, (N-1)/2 * 2*pi*IF/fs for N taps, out of the
 * start of their output rotation, so their output differs from this block's
 * by that constant phase. GNU Radio holds the phase step of that
 * translation in single precision (2*pi*IF/fs as a float, its exponential as
 * a complex float), so the frequency it shifts by differs from the
 * intermediate frequency by up to a few hertz, more the larger the
 * intermediate frequency: 1.8 Hz at -23.902 MHz and 61.44 Msps with a
 * decimation of 6, which every tracked Doppler and carrier phase of that band
 * then carries. Here the phase step and the output rotation are double
 * precision, so the shift is the intermediate frequency.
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

#ifndef GNSS_SDR_FREQ_XLATING_FIR_FILTER_DP_CCF_H
#define GNSS_SDR_FREQ_XLATING_FIR_FILTER_DP_CCF_H

#include "gnss_block_interface.h"
#include <gnuradio/filter/fir_filter.h>
#include <gnuradio/sync_decimator.h>
#include <complex>
#include <cstdint>
#include <vector>

/** \addtogroup Input_Filter
 * \{ */
/** \addtogroup Input_filter_gnuradio_blocks
 * \{ */


class freq_xlating_fir_filter_dp_ccf;

using freq_xlating_fir_filter_dp_ccf_sptr = gnss_shared_ptr<freq_xlating_fir_filter_dp_ccf>;

freq_xlating_fir_filter_dp_ccf_sptr make_freq_xlating_fir_filter_dp_ccf(
    int decimation,
    const std::vector<float>& taps,
    double center_freq,
    double sampling_freq);

class freq_xlating_fir_filter_dp_ccf : public gr::sync_decimator
{
public:
    ~freq_xlating_fir_filter_dp_ccf() = default;

    int work(int noutput_items,
        gr_vector_const_void_star& input_items,
        gr_vector_void_star& output_items) override;

private:
    friend freq_xlating_fir_filter_dp_ccf_sptr make_freq_xlating_fir_filter_dp_ccf(
        int decimation, const std::vector<float>& taps, double center_freq, double sampling_freq);
    freq_xlating_fir_filter_dp_ccf(int decimation, const std::vector<float>& taps,
        double center_freq, double sampling_freq);

    gr::filter::kernel::fir_filter_ccc d_fir;
    std::complex<double> d_phase{1.0, 0.0};  // the output rotation
    std::complex<double> d_phase_incr;       // per output sample
    uint32_t d_since_normalization{0};
};


/** \} */
/** \} */
#endif  // GNSS_SDR_FREQ_XLATING_FIR_FILTER_DP_CCF_H
