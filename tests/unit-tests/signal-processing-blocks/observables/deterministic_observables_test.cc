/*!
 * \file deterministic_observables_test.cc
 * \brief Checks progress bounds for deterministic observables with short lookaheads
 * \author Carles Fernandez-Prades, 2026. cfernandez(at)cttc.es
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

#include "deterministic_clock.h"
#include "gnss_synchro.h"
#include "hybrid_observables_gs.h"
#include "obs_conf.h"
#include "stream_batcher_limits.h"
#include <gnuradio/blocks/null_sink.h>
#include <gnuradio/top_block.h>
#include <gtest/gtest.h>
#include <algorithm>
#include <cstdint>
#include <vector>

#ifdef GR_GREATER_38
#include <gnuradio/blocks/vector_source.h>
#else
#include <gnuradio/blocks/vector_source_b.h>
#endif


class DeterministicObservablesTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        DeterministicClock::instance().enable(4000000.0, 4000, 400000);
    }

    void TearDown() override
    {
        DeterministicClock::instance().disable();
    }

    void check_clock_progress(bool always_output, bool expand_lookahead)
    {
        Obs_Conf conf;
        conf.nchannels_in = 2;
        conf.nchannels_out = 1;
        conf.always_output_gs = always_output;
        auto observables = hybrid_observables_gs_make(conf);
        auto& clock = DeterministicClock::instance();
        if (expand_lookahead)
            {
                // Flowgraph construction creates observables before channels,
                // whose acquisition/tracking spans may raise the lookahead.
                clock.require_span(400000);
            }

        // Allocate stream buffers, then drive work manually to control exactly
        // when the downstream PVT consumer finishes each output epoch.
        const auto item_size = sizeof(Gnss_Synchro);
        auto channel_source = gr::blocks::vector_source_b::make(std::vector<uint8_t>{}, false, item_size);
        auto clock_source = gr::blocks::vector_source_b::make(std::vector<uint8_t>{}, false, item_size);
        auto pvt_sink = gr::blocks::null_sink::make(item_size);
        auto top_block = gr::make_top_block("deterministic_observables_test");
        top_block->connect(channel_source, 0, observables, 0);
        top_block->connect(clock_source, 0, observables, 1);
        top_block->connect(observables, 0, pvt_sink, 0);
        top_block->run();

        Gnss_Synchro channel{};
        Gnss_Synchro clock_input{};
        Gnss_Synchro output{};
        clock_input.fs = 4000000;
        gr_vector_const_void_star inputs{&channel, &clock_input};
        gr_vector_void_star outputs{&output};
        gr_vector_int available{0, 1};
        const uint64_t samples_per_tick = conf.observable_interval_ms * 4000ULL;
        const uint64_t history_ticks = observables_clock_ticks(conf.observable_interval_ms);
        const uint64_t quantum = std::max<uint64_t>(1, clock.lookahead() / 8);
        for (uint64_t tick = 1; tick <= 50; ++tick)
            {
                SCOPED_TRACE(tick);
                clock_input.Tracking_sample_counter = tick * samples_per_tick;
                const uint64_t horizon = clock.min_progress() + clock.lookahead();
                // The same rounding used by the control thread must still
                // release the next clock tick; otherwise the graph deadlocks.
                ASSERT_GE(horizon - horizon % quantum, clock_input.Tracking_sample_counter);
                const int produced = observables->general_work(1, available, inputs, outputs);
                ASSERT_EQ(produced, always_output ? 1 : 0);
                if (produced > 0)
                    {
                        observables->produce(0, produced);
                        const uint64_t pending_progress = clock.min_progress();
                        pvt_sink->consume_each(produced);
                        if (tick >= history_ticks)
                            {
                                // An unread PVT epoch must retain its bound,
                                // even though observables has computed it.
                                EXPECT_GT(clock.min_progress(), pending_progress);
                            }
                    }
            }
    }
};


TEST_F(DeterministicObservablesTest, ShortLookaheadWithPvtOutput)
{
    check_clock_progress(true, false);
}


TEST_F(DeterministicObservablesTest, ShortLookaheadWithoutValidObservations)
{
    check_clock_progress(false, false);
}


TEST_F(DeterministicObservablesTest, ExpandedLookaheadWithPvtOutput)
{
    check_clock_progress(true, true);
}


TEST_F(DeterministicObservablesTest, ExpandedLookaheadWithoutValidObservations)
{
    check_clock_progress(false, true);
}


TEST_F(DeterministicObservablesTest, TrackingOnlyChannelKeepsTheObservationEpoch)
{
    Obs_Conf conf;
    conf.nchannels_in = 3;
    conf.nchannels_out = 2;
    conf.enable_monitor = false;
    auto observables = hybrid_observables_gs_make(conf);
    const auto item_size = sizeof(Gnss_Synchro);
    auto top_block = gr::make_top_block("tracking_only_observables_test");
    for (int i = 0; i < 3; ++i)
        {
            top_block->connect(gr::blocks::vector_source_b::make(std::vector<uint8_t>{}, false, item_size), 0, observables, i);
        }
    for (int i = 0; i < 2; ++i)
        {
            top_block->connect(observables, i, gr::blocks::null_sink::make(item_size), 0);
        }
    top_block->run();

    // GPS samples bracket the first epoch at 20 ms. The latest E6 sample
    // is ahead of that epoch and has no time of week.
    Gnss_Synchro gps[2]{};
    for (int i = 0; i < 2; ++i)
        {
            gps[i].System = 'G';
            gps[i].PRN = 1;
            gps[i].fs = 4000000;
            gps[i].Tracking_sample_counter = 76000 + 8000 * i;
            gps[i].TOW_at_current_symbol_ms = 100019 + 2 * i;
            gps[i].Flag_valid_word = true;
        }
    Gnss_Synchro e6{};
    e6.Channel_ID = 1;
    e6.System = 'E';
    e6.PRN = 3;
    e6.Signal[0] = 'E';
    e6.Signal[1] = '6';
    e6.tracking_component = Gnss_Synchro::TrackingComponent::Pilot;
    e6.fs = 4000000;
    e6.Tracking_sample_counter = 100000;
    e6.CN0_dB_hz = 42.0;
    Gnss_Synchro clock_input{};
    Gnss_Synchro output[2]{};
    gr_vector_const_void_star inputs{gps, &e6, &clock_input};
    gr_vector_void_star outputs{&output[0], &output[1]};
    gr_vector_int available{2, 1, 1};
    const uint32_t history_ticks = observables_clock_ticks(conf.observable_interval_ms);
    for (uint32_t tick = 1; tick <= history_ticks; ++tick)
        {
            clock_input.Tracking_sample_counter = tick * 80000ULL;
            ASSERT_EQ(observables->general_work(1, available, inputs, outputs), tick == history_ticks ? 1 : 0);
            available[0] = available[1] = 0;
        }
    ASSERT_TRUE(output[0].Flag_valid_word);
    EXPECT_EQ(output[1].PRN, e6.PRN);
    EXPECT_STREQ(output[1].observation_code(), "6C");
    EXPECT_DOUBLE_EQ(output[1].CN0_dB_hz, e6.CN0_dB_hz);
    EXPECT_FALSE(output[1].Flag_valid_word);
    EXPECT_FALSE(output[1].Flag_valid_pseudorange);
    EXPECT_DOUBLE_EQ(output[1].RX_time, output[0].RX_time);
    EXPECT_EQ(output[1].Tracking_sample_counter, 0U);

    // Tracking alone must not produce an extra epoch with the monitor off.
    clock_input.Tracking_sample_counter += 80000;
    EXPECT_EQ(observables->general_work(1, available, inputs, outputs), 0);
}
