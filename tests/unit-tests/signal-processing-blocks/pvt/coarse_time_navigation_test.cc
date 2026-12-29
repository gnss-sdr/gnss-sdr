/*!
 * \file coarse_time_navigation_test.cc
 * \brief Tests for the position fix computed before the time of week is
 * decoded
 * \author Miguel Gómez López, 2026. mgomezl(at)ing.uc3m.es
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

#include "GNSS_MATH_CONSTANTS.h"
#include "GPS_L1_CA.h"
#include "coarse_time_navigation.h"
#include "coarse_time_reference.h"
#include "gps_ephemeris.h"
#include "gps_iono.h"
#include "rtklib_conversions.h"
#include "rtklib_ephemeris.h"
#include "rtklib_rtkcmn.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <vector>

namespace
{
const int kWeek = 2449;
const double kTowAtSampleZero = 58900.0;
const double kFs = 2.0e6;
const uint64_t kCommonSample = 20000000;  // ten seconds after the first sample
const double kBitPeriod = 0.020;
const double kCodePeriod = 0.001;
}  // namespace


// A receiver with a perfect clock, and a constellation of 32 satellites in
// eight planes whose clocks and group delays are all different. Eight of
// them are in view.
class CoarseTimeNavigationTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        truth_llh_[0] = 40.0 * D2R;
        truth_llh_[1] = -3.5 * D2R;
        truth_llh_[2] = 700.0;
        pos2ecef(truth_llh_, truth_ecef_);
        for (int plane = 0; plane < 8; plane++)
            {
                for (int slot = 0; slot < 4; slot++)
                    {
                        Gps_Ephemeris eph;
                        eph.PRN = static_cast<uint32_t>(plane * 4 + slot + 1);
                        eph.sqrtA = 5153.7;
                        eph.ecc = 0.01;
                        eph.i_0 = 55.0 * D2R;
                        eph.omega = 0.5 * plane;
                        eph.OMEGA_0 = plane * 45.0 * D2R;
                        eph.M_0 = (slot * 90.0 + plane * 11.25) * D2R;
                        eph.OMEGAdot = -8.0e-9;
                        eph.delta_n = 4.5e-9;
                        eph.toe = 57600;
                        eph.toc = 57600;
                        eph.WN = kWeek;
                        eph.af0 = (static_cast<double>(eph.PRN) - 16.0) * 5.0e-5;
                        eph.af1 = 1.0e-11;
                        eph.TGD = (static_cast<double>(eph.PRN % 5) - 2.0) * 5.0e-9;
                        eph.SV_health = 0;
                        ephemeris_[static_cast<int>(eph.PRN)] = eph;
                    }
            }
        reference_.lat_deg = 40.12;  // about 18 km away
        reference_.lon_deg = -3.35;
        reference_.position_uncertainty_m = 20000.0;
        reference_.gps_week = kWeek;
        reference_.gps_tow_s = kTowAtSampleZero + 2.0;  // two seconds fast
        reference_.receiver_time_s = 0.0;
        reference_.valid = true;
    }

    gtime_t true_time(uint64_t sample) const
    {
        return timeadd(gpst2time(kWeek, kTowAtSampleZero), static_cast<double>(sample) / kFs);
    }

    // Transmit time of the signal received at rx_time, in the time of the
    // satellite and relative to rx_time. False below 16 degrees of elevation.
    bool transmit_time(const Gps_Ephemeris& eph, const gtime_t& rx_time, double* relative_s) const
    {
        const eph_t rtklib_eph = eph_to_rtklib(eph, kWeek);
        double sat_ecef[3];
        double line_of_sight[3];
        double azel[2] = {0.0, 0.0};
        double clock_s = 0.0;
        double variance;
        double travel_time_s = 0.075;
        for (int i = 0; i < 4; i++)
            {
                eph2pos(timeadd(rx_time, -travel_time_s), &rtklib_eph, sat_ecef, &clock_s, &variance);
                const double distance_m = geodist(sat_ecef, truth_ecef_, line_of_sight);
                satazel(truth_llh_, line_of_sight, azel);
                travel_time_s = (distance_m + tropmodel(rx_time, truth_llh_, azel, 0.7)) / SPEED_OF_LIGHT_M_S;
            }
        *relative_s = -travel_time_s + clock_s - eph.TGD;
        return azel[1] > 16.0 * D2R;
    }

    // The code epoch that a tracking loop would report for each of the first
    // num_sats satellites in view
    std::vector<Coarse_Time_Measurement> measure(size_t num_sats, double period_s = kBitPeriod) const
    {
        std::vector<Coarse_Time_Measurement> measurements;
        const gtime_t rx_time = true_time(kCommonSample);
        const double rx_tow = time2gpst(rx_time, nullptr);
        for (const auto& item : ephemeris_)
            {
                double relative_s;
                double later_s;
                double earlier_s;
                if (measurements.size() == num_sats || !transmit_time(item.second, rx_time, &relative_s))
                    {
                        continue;
                    }
                transmit_time(item.second, timeadd(rx_time, 0.5), &later_s);
                transmit_time(item.second, timeadd(rx_time, -0.5), &earlier_s);
                const double code_rate = 1.0 + (later_s - earlier_s);
                const double phase_s = std::fmod(rx_tow + relative_s, period_s);
                const double epoch_sample = static_cast<double>(kCommonSample) - phase_s * kFs / code_rate;
                Coarse_Time_Measurement meas;
                meas.prn = item.second.PRN;
                meas.fs = static_cast<int64_t>(kFs);
                meas.cn0_db_hz = 45.0;
                meas.carrier_doppler_hz = (code_rate - 1.0) * GPS_L1_FREQ_HZ;
                meas.tracking_sample_counter = static_cast<uint64_t>(std::floor(epoch_sample));
                meas.code_phase_samples = epoch_sample - std::floor(epoch_sample);
                measurements.push_back(meas);
            }
        return measurements;
    }

    static void delay(Coarse_Time_Measurement& meas, double meters)
    {
        const double epoch_sample = static_cast<double>(meas.tracking_sample_counter) + meas.code_phase_samples + meters / SPEED_OF_LIGHT_M_S * kFs;
        meas.tracking_sample_counter = static_cast<uint64_t>(std::floor(epoch_sample));
        meas.code_phase_samples = epoch_sample - std::floor(epoch_sample);
    }

    double position_error_m(const Coarse_Time_Solution& solution) const
    {
        return std::sqrt(std::pow(solution.ecef_m[0] - truth_ecef_[0], 2) + std::pow(solution.ecef_m[1] - truth_ecef_[1], 2) + std::pow(solution.ecef_m[2] - truth_ecef_[2], 2));
    }

    double time_error_s(const Coarse_Time_Solution& solution) const
    {
        return timediff(solution.gps_time, true_time(solution.sample_counter));
    }

    Coarse_Time_Solution fix(const std::vector<Coarse_Time_Measurement>& measurements, double period_s = kBitPeriod) const
    {
        Coarse_Time_Conf conf;
        conf.ambiguity_s = period_s;
        return coarse_time_fix(measurements, ephemeris_, Gps_Iono(), reference_, conf);
    }

    std::map<int, Gps_Ephemeris> ephemeris_;
    Coarse_Time_Reference reference_;
    double truth_llh_[3]{};
    double truth_ecef_[3]{};
};


TEST_F(CoarseTimeNavigationTest, RecoversPositionAndTimeFromBitEdges)
{
    const auto measurements = measure(8);
    ASSERT_EQ(measurements.size(), 8U);

    const Coarse_Time_Solution solution = fix(measurements);

    ASSERT_TRUE(solution.valid) << solution.reason;
    EXPECT_EQ(solution.status, Coarse_Time_Status::Fix);
    EXPECT_TRUE(solution.verified);
    EXPECT_EQ(solution.prn.size(), 8U);
    EXPECT_LT(position_error_m(solution), 0.1);
    EXPECT_LT(std::abs(time_error_s(solution)), 1.0e-5);
    EXPECT_NEAR(solution.time_error_s, -2.0, 0.021);
    EXPECT_LT(solution.residual_rms_m, 0.01);
}


TEST_F(CoarseTimeNavigationTest, RecoversPositionAndTimeFromCodeEpochs)
{
    const Coarse_Time_Solution solution = fix(measure(8, kCodePeriod), kCodePeriod);

    ASSERT_TRUE(solution.valid) << solution.reason;
    EXPECT_LT(position_error_m(solution), 0.1);
    EXPECT_LT(std::abs(time_error_s(solution)), 1.0e-5);
}


TEST_F(CoarseTimeNavigationTest, PositionErrorWithNoiseFollowsTheGeometry)
{
    auto measurements = measure(8);
    const double noise_m[8] = {4.0, -6.0, 3.0, -2.0, 5.0, -4.0, 1.0, -3.0};
    for (size_t i = 0; i < measurements.size(); i++)
        {
            delay(measurements[i], noise_m[i]);
        }

    const Coarse_Time_Solution solution = fix(measurements);

    ASSERT_TRUE(solution.valid) << solution.reason;
    EXPECT_GT(position_error_m(solution), 0.1);
    EXPECT_LT(position_error_m(solution), 3.0 * solution.pdop * 4.0);
}


TEST_F(CoarseTimeNavigationTest, NeedsARedundantSatellite)
{
    const Coarse_Time_Solution five = fix(measure(5));
    EXPECT_FALSE(five.valid);
    EXPECT_EQ(five.status, Coarse_Time_Status::Few_Satellites);
    EXPECT_EQ(five.prn.size(), 5U);

    const Coarse_Time_Solution six = fix(measure(6));
    ASSERT_TRUE(six.valid) << six.reason;
    EXPECT_FALSE(six.verified);
    EXPECT_LT(position_error_m(six), 0.1);

    const Coarse_Time_Solution seven = fix(measure(7));
    ASSERT_TRUE(seven.valid) << seven.reason;
    EXPECT_TRUE(seven.verified);
}


TEST_F(CoarseTimeNavigationTest, RejectsAPrioriPositionTooFar)
{
    const auto measurements = measure(8);
    reference_.lat_deg = 43.0;  // more than 300 km away

    reference_.position_uncertainty_m = 0.0;  // not known
    EXPECT_EQ(fix(measurements).status, Coarse_Time_Status::Position_Out_Of_Range);

    reference_.position_uncertainty_m = 20000.0;
    EXPECT_EQ(fix(measurements).status, Coarse_Time_Status::Position_Out_Of_Range);

    reference_.position_uncertainty_m = 400000.0;  // too loose to be used
    EXPECT_EQ(fix(measurements).status, Coarse_Time_Status::Loose_Reference);
    EXPECT_FALSE(fix(measurements).valid);
}


TEST_F(CoarseTimeNavigationTest, RejectsAPrioriTimeTooFar)
{
    const auto measurements = measure(8);

    reference_.gps_tow_s = kTowAtSampleZero + 60.0;
    const Coarse_Time_Solution one_minute = fix(measurements);
    ASSERT_TRUE(one_minute.valid) << one_minute.reason;
    EXPECT_LT(position_error_m(one_minute), 0.1);

    reference_.gps_tow_s = kTowAtSampleZero + 250.0;
    EXPECT_FALSE(fix(measurements).valid);
    EXPECT_EQ(fix(measurements).status, Coarse_Time_Status::Time_Out_Of_Range);
}


TEST_F(CoarseTimeNavigationTest, RejectsAChannelSynchronizedToTheWrongBitEdge)
{
    auto measurements = measure(8);
    measurements[3].tracking_sample_counter -= static_cast<uint64_t>(kFs * kCodePeriod);

    EXPECT_FALSE(fix(measurements).valid);
    EXPECT_EQ(fix(measurements).status, Coarse_Time_Status::Large_Residuals);
}


TEST_F(CoarseTimeNavigationTest, RejectsASatelliteOneKilometerOff)
{
    auto measurements = measure(8);
    delay(measurements[2], 1000.0);

    const Coarse_Time_Solution solution = fix(measurements);

    EXPECT_FALSE(solution.valid);
    EXPECT_EQ(solution.status, Coarse_Time_Status::Large_Residuals);
    EXPECT_EQ(solution.residual_m.size(), 8U);
}


TEST_F(CoarseTimeNavigationTest, LeavesOutSatellitesThatCannotBeUsed)
{
    auto measurements = measure(8);
    const uint32_t stale = measurements[0].prn;
    const uint32_t unhealthy = measurements[1].prn;
    const uint32_t weak = measurements[2].prn;
    const uint32_t stopped = measurements[3].prn;
    ephemeris_[static_cast<int>(stale)].toe -= 3 * 3600;
    ephemeris_[static_cast<int>(unhealthy)].SV_health = 1;
    measurements[2].cn0_db_hz = 25.0;
    measurements[3].tracking_sample_counter -= static_cast<uint64_t>(kFs * 0.1);

    const Coarse_Time_Solution four_left = fix(measurements);
    EXPECT_FALSE(four_left.valid);
    EXPECT_EQ(four_left.prn.size(), 4U);

    measurements[2].cn0_db_hz = 45.0;
    ephemeris_[static_cast<int>(unhealthy)].SV_health = 0;
    const Coarse_Time_Solution solution = fix(measurements);
    ASSERT_TRUE(solution.valid) << solution.reason;
    EXPECT_EQ(solution.prn.size(), 6U);
    EXPECT_EQ(std::count(solution.prn.cbegin(), solution.prn.cend(), stale), 0);
    EXPECT_EQ(std::count(solution.prn.cbegin(), solution.prn.cend(), stopped), 0);
    EXPECT_EQ(std::count(solution.prn.cbegin(), solution.prn.cend(), weak), 1);
    EXPECT_EQ(std::count(solution.prn.cbegin(), solution.prn.cend(), unhealthy), 1);
}


TEST_F(CoarseTimeNavigationTest, NeedsAReference)
{
    reference_.valid = false;

    EXPECT_FALSE(fix(measure(8)).valid);
    EXPECT_EQ(fix(measure(8)).status, Coarse_Time_Status::No_Reference);
}
