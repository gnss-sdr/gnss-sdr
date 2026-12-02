/*!
 * \file freq_xlating_fir_filter_dp_test.cc
 * \brief Tests the frequency-translating FIR filter with double-precision
 * translation (InputFilter.double_precision_mixing=true).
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

#include "freq_xlating_fir_filter.h"
#include "freq_xlating_fir_filter_dp_ccf.h"
#include "in_memory_configuration.h"
#include <gnuradio/filter/firdes.h>
#include <gnuradio/top_block.h>
#ifdef GR_GREATER_38
#include <gnuradio/blocks/vector_sink.h>
#include <gnuradio/blocks/vector_source.h>
#include <gnuradio/filter/freq_xlating_fir_filter.h>
#else
#include <gnuradio/blocks/vector_sink_c.h>
#include <gnuradio/blocks/vector_source_c.h>
#include <gnuradio/filter/freq_xlating_fir_filter_ccf.h>
#endif
#include <gtest/gtest.h>
#include <cmath>
#include <complex>
#include <vector>

namespace
{
constexpr double XLATING_FS = 61.44e6;
constexpr int XLATING_DECIMATION = 6;
constexpr double XLATING_TONE_HZ = 1000.0;  // above the intermediate frequency

// A tone at IF + 1 kHz, generated in double precision.
std::vector<gr_complex> xlating_tone(double intermediate_freq, size_t n)
{
    std::vector<gr_complex> x(n);
    for (size_t k = 0; k < n; k++)
        {
            const double phase = 2.0 * M_PI * std::fmod((intermediate_freq + XLATING_TONE_HZ) * static_cast<double>(k) / XLATING_FS, 1.0);
            x[k] = gr_complex(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
        }
    return x;
}

std::vector<gr_complex> xlating_run(const gr::basic_block_sptr& filter, const std::vector<gr_complex>& x)
{
    auto top_block = gr::make_top_block("xlating");
    auto source = gr::blocks::vector_source_c::make(x, false);
    auto sink = gr::blocks::vector_sink_c::make();
    top_block->connect(source, 0, filter, 0);
    top_block->connect(filter, 0, sink, 0);
    top_block->run();
    return sink->data();
}

// The frequency of a tone, from the slope of its unwrapped phase, leaving
// out the filter's start-up.
double xlating_frequency(const std::vector<gr_complex>& y)
{
    const double fs_out = XLATING_FS / XLATING_DECIMATION;
    const size_t skip = 2000;
    double sum_t = 0.0;
    double sum_p = 0.0;
    double sum_tt = 0.0;
    double sum_tp = 0.0;
    double unwrapped = 0.0;
    double previous = std::arg(std::complex<double>(y[skip]));
    const auto n = static_cast<double>(y.size() - skip);
    for (size_t k = skip; k < y.size(); k++)
        {
            const double p = std::arg(std::complex<double>(y[k]));
            double d = p - previous;
            if (d > M_PI)
                {
                    d -= 2.0 * M_PI;
                }
            if (d < -M_PI)
                {
                    d += 2.0 * M_PI;
                }
            unwrapped += d;
            previous = p;
            const double t = static_cast<double>(k - skip) / fs_out;
            sum_t += t;
            sum_p += unwrapped;
            sum_tt += t * t;
            sum_tp += t * unwrapped;
        }
    const double slope = (n * sum_tp - sum_t * sum_p) / (n * sum_tt - sum_t * sum_t);
    return slope / (2.0 * M_PI);
}

std::vector<float> xlating_taps()
{
    return gr::filter::firdes::low_pass(1.0, XLATING_FS, 3.4816e6, 0.5e6);
}
}  // namespace


TEST(FreqXlatingFirFilterDpTest, ShiftsByTheIntermediateFrequencyExactly)
{
    // GPS L1 / Galileo E1 / BeiDou B1C, BeiDou B1I and GLONASS L1 bands of a
    // recording centred on 1585 MHz. GNU Radio's own block is off by 0.07,
    // 1.8 and 0.05 Hz on these.
    for (const double intermediate_freq : {-9.58e6, -23.902e6, 17.0e6})
        {
            const auto x = xlating_tone(intermediate_freq, 3000000);
            const auto y = xlating_run(make_freq_xlating_fir_filter_dp_ccf(XLATING_DECIMATION, xlating_taps(), intermediate_freq, XLATING_FS), x);
            ASSERT_EQ(y.size(), x.size() / XLATING_DECIMATION);
            EXPECT_NEAR(xlating_frequency(y), XLATING_TONE_HZ, 1e-3) << "IF " << intermediate_freq;
        }
}


TEST(FreqXlatingFirFilterDpTest, FiltersAsGnuRadiosBlockDoes)
{
    // Same taps, same band-pass, same phase reference: the outputs differ only
    // by GNU Radio's small frequency error, so their magnitudes agree.
    const double intermediate_freq = -23.902e6;
    const auto x = xlating_tone(intermediate_freq, 600000);
    const auto ours = xlating_run(make_freq_xlating_fir_filter_dp_ccf(XLATING_DECIMATION, xlating_taps(), intermediate_freq, XLATING_FS), x);
    const auto theirs = xlating_run(gr::filter::freq_xlating_fir_filter_ccf::make(XLATING_DECIMATION, xlating_taps(), intermediate_freq, XLATING_FS), x);
    ASSERT_EQ(ours.size(), theirs.size());
    for (size_t k = 0; k < ours.size(); k += 97)
        {
            EXPECT_NEAR(std::abs(ours[k]), std::abs(theirs[k]), 1e-4) << k;
        }
#ifdef GR_GREATER_39
    const gr_complex start(1.0F, 0.0F);
#else
    // GNU Radio 3.7 and 3.8 start their output rotation without the middle
    // tap's phase, (N-1)/2 * w, which 3.9 adds when it sets the centre
    // frequency.
    const double w = 2.0 * M_PI * intermediate_freq / XLATING_FS;
    const double middle = (static_cast<double>(xlating_taps().size()) - 1.0) / 2.0;
    const auto start = gr_complex(std::polar(1.0, -middle * w));
#endif
    // Early on, before GNU Radio's frequency error has turned its output
    // noticeably (1.8 Hz: 0.3 mrad in 300 outputs), the two are the same
    // sample for sample, phase included.
    EXPECT_NEAR(std::abs(ours[300] - theirs[300] * start), 0.0, 1e-3);
    EXPECT_NEAR(std::abs(ours[301] - theirs[301] * start), 0.0, 1e-3);
}


TEST(FreqXlatingFirFilterDpTest, TheAdapterUsesItWhenAsked)
{
    for (const bool double_precision : {false, true})
        {
            InMemoryConfiguration config;
            config.set_property("InputFilter.implementation", "Freq_Xlating_Fir_Filter");
            config.set_property("InputFilter.input_item_type", "gr_complex");
            config.set_property("InputFilter.output_item_type", "gr_complex");
            config.set_property("InputFilter.taps_item_type", "float");
            config.set_property("InputFilter.filter_type", "lowpass");
            config.set_property("InputFilter.sampling_frequency", "61440000");
            config.set_property("InputFilter.IF", "-23902000");
            config.set_property("InputFilter.decimation_factor", "6");
            config.set_property("InputFilter.bw", "3481600");
            config.set_property("InputFilter.tw", "500000");
            if (double_precision)
                {
                    config.set_property("InputFilter.double_precision_mixing", "true");
                }
            FreqXlatingFirFilter adapter(&config, "InputFilter", 1, 1);
            EXPECT_EQ(adapter.get_left_block()->name() == "freq_xlating_fir_filter_dp_ccf", double_precision);
            // GNU Radio's own frequency error depends on its version, so only
            // the double-precision chain is run and checked.
            if (double_precision)
                {
                    const auto y = xlating_run(adapter.get_left_block(), xlating_tone(-23.902e6, 3000000));
                    EXPECT_NEAR(xlating_frequency(y) - XLATING_TONE_HZ, 0.0, 1e-3);
                }
        }
}


TEST(FreqXlatingFirFilterDpTest, OtherItemTypesKeepGnuRadiosBlock)
{
    // Only gr_complex -> gr_complex has a double-precision block; with short
    // input the option is ignored, with a warning, and the filter still built.
    InMemoryConfiguration config;
    config.set_property("InputFilter.implementation", "Freq_Xlating_Fir_Filter");
    config.set_property("InputFilter.input_item_type", "short");
    config.set_property("InputFilter.output_item_type", "gr_complex");
    config.set_property("InputFilter.taps_item_type", "float");
    config.set_property("InputFilter.filter_type", "lowpass");
    config.set_property("InputFilter.sampling_frequency", "61440000");
    config.set_property("InputFilter.IF", "-23902000");
    config.set_property("InputFilter.decimation_factor", "6");
    config.set_property("InputFilter.double_precision_mixing", "true");
    FreqXlatingFirFilter adapter(&config, "InputFilter", 1, 1);
    EXPECT_NE(adapter.get_left_block()->name(), "freq_xlating_fir_filter_dp_ccf");
}
