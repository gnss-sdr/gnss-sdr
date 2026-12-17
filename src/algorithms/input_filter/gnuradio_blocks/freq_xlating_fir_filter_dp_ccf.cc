/*!
 * \file freq_xlating_fir_filter_dp_ccf.cc
 * \brief A frequency-translating decimating FIR filter whose frequency
 * translation is carried in double precision.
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

#include "freq_xlating_fir_filter_dp_ccf.h"
#include <gnuradio/io_signature.h>
#include <volk/volk.h>
#include <algorithm>
#include <cmath>

namespace
{
// The taps turned into a band-pass filter centred on the intermediate
// frequency, about the middle tap, with the angle computed in double
// precision. GNU Radio's freq_xlating_fir_filter turns them from tap 0 and,
// since 3.9, starts its output rotation at -(N-1)/2 * w (the retune phase
// correction in build_composite_fir(), which the constructor runs with the
// previous centre frequency at 0); the two come to the same output. GNU
// Radio 3.7 and 3.8 leave that start phase out, so their output is this
// block's turned by (N-1)/2 * w, a constant.
std::vector<gr_complex> bandpass_taps(const std::vector<float>& taps, double w)
{
    std::vector<gr_complex> ctaps(taps.size());
    const double middle = (static_cast<double>(taps.size()) - 1.0) / 2.0;
    for (size_t i = 0; i < taps.size(); i++)
        {
            const std::complex<double> turn = std::polar(1.0, (static_cast<double>(i) - middle) * w);
            ctaps[i] = gr_complex(static_cast<float>(taps[i] * turn.real()), static_cast<float>(taps[i] * turn.imag()));
        }
    return ctaps;
}

// The output rotation is a running product; renormalising it this often keeps
// its magnitude at one to double precision.
constexpr uint32_t NORMALIZATION_PERIOD = 4096;
}  // namespace


freq_xlating_fir_filter_dp_ccf_sptr make_freq_xlating_fir_filter_dp_ccf(
    int decimation,
    const std::vector<float>& taps,
    double center_freq,
    double sampling_freq)
{
    return freq_xlating_fir_filter_dp_ccf_sptr(
        new freq_xlating_fir_filter_dp_ccf(decimation, taps, center_freq, sampling_freq));
}


freq_xlating_fir_filter_dp_ccf::freq_xlating_fir_filter_dp_ccf(
    int decimation,
    const std::vector<float>& taps,
    double center_freq,
    double sampling_freq)
    : gr::sync_decimator("freq_xlating_fir_filter_dp_ccf",
          gr::io_signature::make(1, 1, sizeof(gr_complex)),
          gr::io_signature::make(1, 1, sizeof(gr_complex)),
          decimation),
#ifdef GR_GREATER_39
      d_fir(bandpass_taps(taps, 2.0 * M_PI * center_freq / sampling_freq)),
#else
      // Before GNU Radio 3.9 the kernel also takes a decimation, which
      // filter() does not use: work() steps through the input itself.
      d_fir(1, bandpass_taps(taps, 2.0 * M_PI * center_freq / sampling_freq)),
#endif
      d_phase_incr(std::polar(1.0, -2.0 * M_PI * center_freq / sampling_freq * decimation))
{
    set_history(static_cast<unsigned int>(taps.size()));
    const int alignment_multiple = static_cast<int>(volk_get_alignment() / sizeof(gr_complex));
    set_alignment(std::max(1, alignment_multiple));
}


int freq_xlating_fir_filter_dp_ccf::work(int noutput_items,
    gr_vector_const_void_star& input_items,
    gr_vector_void_star& output_items)
{
    const auto* in = reinterpret_cast<const gr_complex*>(input_items[0]);
    auto* out = reinterpret_cast<gr_complex*>(output_items[0]);
    const auto decim = static_cast<size_t>(decimation());
    for (int i = 0; i < noutput_items; i++)
        {
            const std::complex<double> filtered(d_fir.filter(&in[static_cast<size_t>(i) * decim]));
            const std::complex<double> turned = filtered * d_phase;
            out[i] = gr_complex(static_cast<float>(turned.real()), static_cast<float>(turned.imag()));
            d_phase *= d_phase_incr;
            if (++d_since_normalization == NORMALIZATION_PERIOD)
                {
                    d_phase /= std::abs(d_phase);
                    d_since_normalization = 0;
                }
        }
    return noutput_items;
}
