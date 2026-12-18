/*!
 * \file freq_xlating_fir_filter_dp_test.cc
 * \brief Tests the frequency-translating FIR filters with double-precision
 * translation (InputFilter.double_precision_mixing=true).
 * \author Oleksandr Suvorov, 2026.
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

#include "complex_byte_to_float_x2.h"
#include "cshort_to_float_x2.h"
#include "freq_xlating_fir_filter.h"
#include "freq_xlating_fir_filter_dp.h"
#include "in_memory_configuration.h"
#include "pulse_blanking_filter.h"
#include <gnuradio/blocks/float_to_complex.h>
#include <gnuradio/filter/firdes.h>
#include <gnuradio/top_block.h>
#ifdef GR_GREATER_38
#include <gnuradio/blocks/vector_sink.h>
#include <gnuradio/blocks/vector_source.h>
#include <gnuradio/filter/freq_xlating_fir_filter.h>
#else
#include <gnuradio/blocks/vector_sink_c.h>
#include <gnuradio/blocks/vector_source_b.h>
#include <gnuradio/blocks/vector_source_c.h>
#include <gnuradio/blocks/vector_source_f.h>
#include <gnuradio/blocks/vector_source_s.h>
#include <gnuradio/filter/freq_xlating_fir_filter_ccf.h>
#include <gnuradio/filter/freq_xlating_fir_filter_fcf.h>
#include <gnuradio/filter/freq_xlating_fir_filter_scf.h>
#endif
#include <gtest/gtest.h>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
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

// The same tone as real samples. Its image, at -(IF + 1 kHz), falls outside
// the filter, so the output is the complex tone at half the amplitude.
std::vector<float> xlating_real_tone(double intermediate_freq, size_t n, double amplitude)
{
    std::vector<float> x(n);
    for (size_t k = 0; k < n; k++)
        {
            const double phase = 2.0 * M_PI * std::fmod((intermediate_freq + XLATING_TONE_HZ) * static_cast<double>(k) / XLATING_FS, 1.0);
            x[k] = static_cast<float>(amplitude * std::cos(phase));
        }
    return x;
}

// Real samples rounded to an integer item type (in two's complement for the
// byte source, whose items are unsigned).
template <typename T>
std::vector<T> xlating_rounded(const std::vector<float>& x)
{
    std::vector<T> rounded(x.size());
    for (size_t k = 0; k < x.size(); k++)
        {
            rounded[k] = static_cast<T>(std::lround(x[k]));
        }
    return rounded;
}

std::vector<gr_complex> xlating_run_from(const gr::basic_block_sptr& source, const gr::basic_block_sptr& filter)
{
    auto top_block = gr::make_top_block("xlating");
    auto sink = gr::blocks::vector_sink_c::make();
    top_block->connect(source, 0, filter, 0);
    top_block->connect(filter, 0, sink, 0);
    top_block->run();
    return sink->data();
}

std::vector<gr_complex> xlating_run(const gr::basic_block_sptr& filter, const std::vector<gr_complex>& x)
{
    return xlating_run_from(gr::blocks::vector_source_c::make(x, false), filter);
}

std::vector<gr_complex> xlating_run(const gr::basic_block_sptr& filter, const std::vector<float>& x)
{
    return xlating_run_from(gr::blocks::vector_source_f::make(x, false), filter);
}

std::vector<gr_complex> xlating_run(const gr::basic_block_sptr& filter, const std::vector<int16_t>& x)
{
    return xlating_run_from(gr::blocks::vector_source_s::make(x, false), filter);
}

// The frequency of a tone sampled at fs_out, from the slope of its unwrapped
// phase, leaving out the filter's start-up. Not a number if the output is too
// short for that, so that a check on the result fails.
double xlating_frequency(const std::vector<gr_complex>& y, double fs_out = XLATING_FS / XLATING_DECIMATION)
{
    const size_t skip = 2000;
    if (y.size() < skip + 2)
        {
            return std::numeric_limits<double>::quiet_NaN();
        }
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

// What GNU Radio's output is to be turned by to give that of the
// double-precision blocks. Nothing from GNU Radio 3.9 on; 3.7 and 3.8 start
// their output rotation without the middle tap's phase, (N-1)/2 * w, which
// 3.9 adds when it sets the centre frequency.
gr_complex xlating_gnuradio_start(double intermediate_freq)
{
#ifdef GR_GREATER_39
    const double middle_taps_left_out = 0.0;
#else
    const double middle_taps_left_out = 1.0;
#endif
    const double w = 2.0 * M_PI * intermediate_freq / XLATING_FS;
    const double middle = (static_cast<double>(xlating_taps().size()) - 1.0) / 2.0;
    return gr_complex(std::polar(1.0, -middle_taps_left_out * middle * w));
}

// Same taps, same band-pass, same phase reference: the outputs of a
// double-precision block and of GNU Radio's differ only by GNU Radio's small
// frequency error. amplitude is that of the output tone.
void xlating_expect_same_filtering(const std::vector<gr_complex>& ours, const std::vector<gr_complex>& theirs, double intermediate_freq, double amplitude)
{
    ASSERT_EQ(ours.size(), theirs.size());
    ASSERT_GT(ours.size(), 301U);
    // The frequency error does not change the magnitudes.
    for (size_t k = 0; k < ours.size(); k += 97)
        {
            EXPECT_NEAR(std::abs(ours[k]), std::abs(theirs[k]), 1e-4 * amplitude) << k;
        }
    // Early on, before GNU Radio's frequency error has turned its output
    // noticeably (1.8 Hz: 0.3 mrad in 300 outputs), the two are the same
    // sample for sample, phase included.
    const gr_complex start = xlating_gnuradio_start(intermediate_freq);
    EXPECT_NEAR(std::abs(ours[300] - theirs[300] * start), 0.0, 1e-3 * amplitude);
    EXPECT_NEAR(std::abs(ours[301] - theirs[301] * start), 0.0, 1e-3 * amplitude);
}

// The BeiDou B1I band of a recording centred on 1585 MHz, as set by
// xlating_configure().
constexpr double XLATING_ADAPTER_IF = -23.902e6;

void xlating_configure(InMemoryConfiguration& config, const std::string& input_item_type, const std::string& output_item_type, bool double_precision)
{
    config.set_property("InputFilter.implementation", "Freq_Xlating_Fir_Filter");
    config.set_property("InputFilter.input_item_type", input_item_type);
    config.set_property("InputFilter.output_item_type", output_item_type);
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
}

// The item types that Freq_Xlating_Fir_Filter takes and gives, and how close
// to the tone's frequency the estimate from its output gets. The byte to
// cbyte output is hard-limited (the adapter scales the bytes by 256 and the
// filtered samples by 127 before it saturates them to a byte), which leaves
// four phases to estimate from; GNU Radio's 1.8 Hz error still stands out.
struct XlatingItemTypes
{
    const char* input;
    const char* output;
    double tolerance_hz;
};

const XlatingItemTypes XLATING_ITEM_TYPES[] = {
    {"gr_complex", "gr_complex", 1e-3},
    {"float", "gr_complex", 1e-3},
    {"short", "gr_complex", 1e-3},
    {"short", "cshort", 1e-3},
    {"byte", "gr_complex", 1e-3},
    {"byte", "cbyte", 0.1},
};

// Runs n samples of the tone, in the adapter's input item type, through the
// adapter's blocks, and gives their output as gr_complex.
std::vector<gr_complex> xlating_run_adapter(FreqXlatingFirFilter& adapter, const std::string& input_item_type, const std::string& output_item_type, size_t n)
{
    auto top_block = gr::make_top_block("xlating");
    gr::basic_block_sptr source;
    if (input_item_type == "gr_complex")
        {
            source = gr::blocks::vector_source_c::make(xlating_tone(XLATING_ADAPTER_IF, n), false);
        }
    else if (input_item_type == "float")
        {
            source = gr::blocks::vector_source_f::make(xlating_real_tone(XLATING_ADAPTER_IF, n, 1.0), false);
        }
    else if (input_item_type == "short")
        {
            source = gr::blocks::vector_source_s::make(xlating_rounded<int16_t>(xlating_real_tone(XLATING_ADAPTER_IF, n, 2000.0)), false);
        }
    else
        {
            source = gr::blocks::vector_source_b::make(xlating_rounded<uint8_t>(xlating_real_tone(XLATING_ADAPTER_IF, n, 100.0)), false);
        }
    auto sink = gr::blocks::vector_sink_c::make();
    adapter.connect(top_block);
    top_block->connect(std::move(source), 0, adapter.get_left_block(), 0);
    if (output_item_type == "gr_complex")
        {
            top_block->connect(adapter.get_right_block(), 0, sink, 0);
        }
    else
        {
            gr::basic_block_sptr to_floats;
            if (output_item_type == "cshort")
                {
                    to_floats = make_cshort_to_float_x2();
                }
            else
                {
                    to_floats = make_complex_byte_to_float_x2();
                }
            auto to_complex = gr::blocks::float_to_complex::make();
            top_block->connect(adapter.get_right_block(), 0, to_floats, 0);
            top_block->connect(to_floats, 0, to_complex, 0);
            top_block->connect(std::move(to_floats), 1, to_complex, 1);
            top_block->connect(to_complex, 0, sink, 0);
        }
    top_block->run();
    adapter.disconnect(std::move(top_block));
    return sink->data();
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


TEST(FreqXlatingFirFilterDpTest, ShiftsRealInputByTheIntermediateFrequencyExactly)
{
    // The same bands, sampled as real float and short items.
    for (const double intermediate_freq : {-9.58e6, -23.902e6, 17.0e6})
        {
            const auto x = xlating_real_tone(intermediate_freq, 3000000, 2000.0);
            const auto y_float = xlating_run(make_freq_xlating_fir_filter_dp_fcf(XLATING_DECIMATION, xlating_taps(), intermediate_freq, XLATING_FS), x);
            ASSERT_EQ(y_float.size(), x.size() / XLATING_DECIMATION);
            EXPECT_NEAR(xlating_frequency(y_float), XLATING_TONE_HZ, 1e-3) << "float, IF " << intermediate_freq;
            const auto y_short = xlating_run(make_freq_xlating_fir_filter_dp_scf(XLATING_DECIMATION, xlating_taps(), intermediate_freq, XLATING_FS), xlating_rounded<int16_t>(x));
            ASSERT_EQ(y_short.size(), x.size() / XLATING_DECIMATION);
            EXPECT_NEAR(xlating_frequency(y_short), XLATING_TONE_HZ, 1e-3) << "short, IF " << intermediate_freq;
        }
}


TEST(FreqXlatingFirFilterDpTest, FiltersAsGnuRadiosBlockDoes)
{
    const double intermediate_freq = -23.902e6;
    const auto x = xlating_tone(intermediate_freq, 600000);
    const auto ours = xlating_run(make_freq_xlating_fir_filter_dp_ccf(XLATING_DECIMATION, xlating_taps(), intermediate_freq, XLATING_FS), x);
    const auto theirs = xlating_run(gr::filter::freq_xlating_fir_filter_ccf::make(XLATING_DECIMATION, xlating_taps(), intermediate_freq, XLATING_FS), x);
    xlating_expect_same_filtering(ours, theirs, intermediate_freq, 1.0);
}


TEST(FreqXlatingFirFilterDpTest, FiltersRealInputAsGnuRadiosBlocksDo)
{
    const double intermediate_freq = -23.902e6;
    const double amplitude = 2000.0;  // of the real tone: the output's is half
    const auto x = xlating_real_tone(intermediate_freq, 600000, amplitude);
    const auto ours_float = xlating_run(make_freq_xlating_fir_filter_dp_fcf(XLATING_DECIMATION, xlating_taps(), intermediate_freq, XLATING_FS), x);
    const auto theirs_float = xlating_run(gr::filter::freq_xlating_fir_filter_fcf::make(XLATING_DECIMATION, xlating_taps(), intermediate_freq, XLATING_FS), x);
    xlating_expect_same_filtering(ours_float, theirs_float, intermediate_freq, amplitude / 2.0);
    const auto x_short = xlating_rounded<int16_t>(x);
    const auto ours_short = xlating_run(make_freq_xlating_fir_filter_dp_scf(XLATING_DECIMATION, xlating_taps(), intermediate_freq, XLATING_FS), x_short);
    const auto theirs_short = xlating_run(gr::filter::freq_xlating_fir_filter_scf::make(XLATING_DECIMATION, xlating_taps(), intermediate_freq, XLATING_FS), x_short);
    xlating_expect_same_filtering(ours_short, theirs_short, intermediate_freq, amplitude / 2.0);
}


TEST(FreqXlatingFirFilterDpTest, TheAdapterUsesItWhenAsked)
{
    for (const bool double_precision : {false, true})
        {
            InMemoryConfiguration config;
            xlating_configure(config, "gr_complex", "gr_complex", double_precision);
            FreqXlatingFirFilter adapter(&config, "InputFilter", 1, 1);
            EXPECT_EQ(adapter.get_left_block()->name() == "freq_xlating_fir_filter_dp_ccf", double_precision);
            // GNU Radio's own frequency error depends on its version, so only
            // the double-precision chain is run and checked.
            if (double_precision)
                {
                    const auto y = xlating_run(adapter.get_left_block(), xlating_tone(XLATING_ADAPTER_IF, 3000000));
                    EXPECT_NEAR(xlating_frequency(y) - XLATING_TONE_HZ, 0.0, 1e-3);
                }
        }
}


TEST(FreqXlatingFirFilterDpTest, TheAdapterUsesItForEveryItemType)
{
    for (const auto& types : XLATING_ITEM_TYPES)
        {
            for (const bool double_precision : {false, true})
                {
                    InMemoryConfiguration config;
                    xlating_configure(config, types.input, types.output, double_precision);
                    FreqXlatingFirFilter adapter(&config, "InputFilter", 1, 1);
                    if (std::string(types.input) != "byte")
                        {
                            // the filter is the adapter's first block
                            EXPECT_EQ(adapter.get_left_block()->name().find("freq_xlating_fir_filter_dp_") == 0, double_precision) << types.input << " to " << types.output;
                        }
                    // GNU Radio's own frequency error depends on its version,
                    // so its chain is only run, and the double-precision one
                    // also checked.
                    const size_t n = double_precision ? 3000000 : 60000;
                    const auto y = xlating_run_adapter(adapter, types.input, types.output, n);
                    ASSERT_EQ(y.size(), n / XLATING_DECIMATION) << types.input << " to " << types.output;
                    if (double_precision)
                        {
                            EXPECT_NEAR(xlating_frequency(y), XLATING_TONE_HZ, types.tolerance_hz) << types.input << " to " << types.output;
                        }
                }
        }
}


TEST(FreqXlatingFirFilterDpTest, ThePulseBlankingFilterUsesItWhenAsked)
{
    // Pulse_Blanking_Filter shifts the band when InputFilter.IF is set,
    // without decimating, and then blanks.
    for (const bool double_precision : {false, true})
        {
            InMemoryConfiguration config;
            config.set_property("InputFilter.implementation", "Pulse_Blanking_Filter");
            config.set_property("InputFilter.item_type", "gr_complex");
            config.set_property("InputFilter.sampling_frequency", "61440000");
            config.set_property("InputFilter.IF", "-23902000");
            config.set_property("InputFilter.bw", "3481600");
            config.set_property("InputFilter.tw", "500000");
            if (double_precision)
                {
                    config.set_property("InputFilter.double_precision_mixing", "true");
                }
            PulseBlankingFilter adapter(&config, "InputFilter", 1, 1);
            // The shift is the adapter's first block.
            EXPECT_EQ(adapter.get_left_block()->name() == "freq_xlating_fir_filter_dp_ccf", double_precision);
            // GNU Radio's own frequency error depends on its version, so only
            // the double-precision block is run and checked. It is run on its
            // own: the blanking block that follows it waits for whole segments
            // and does not finish when its input ends.
            if (double_precision)
                {
                    const auto x = xlating_tone(XLATING_ADAPTER_IF, 1500000);
                    const auto y = xlating_run(adapter.get_left_block(), x);
                    ASSERT_EQ(y.size(), x.size());
                    EXPECT_NEAR(xlating_frequency(y, XLATING_FS), XLATING_TONE_HZ, 1e-3);
                }
        }
}
