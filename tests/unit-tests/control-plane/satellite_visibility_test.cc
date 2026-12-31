/*!
 * \file satellite_visibility_test.cc
 * \brief Regression tests for satellite visibility classification and timing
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

#include "agnss_ref_location.h"
#include "agnss_ref_time.h"
#include "channel_status_msg_receiver.h"
#include "geofunctions.h"
#include "gnss_frequencies.h"
#include "gnss_sdr_sample_counter.h"
#include "gnss_synchro.h"
#include "hybrid_observables_gs.h"
#include "in_memory_configuration.h"
#include "monitor_pvt.h"
#include "pvt_conf.h"
#include "pvt_interface.h"
#include "rtklib_conversions.h"
#include "rtklib_ephemeris.h"
#include "rtklib_pvt_gs.h"
#include "rtklib_rtkcmn.h"
#include "rtklib_rtksvr.h"
#include "satellite_visibility.h"
#include "sensor_data/sensor_data_source_configuration.h"
#include <gnuradio/blocks/null_sink.h>
#include <gnuradio/blocks/null_source.h>
#include <gtest/gtest.h>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <thread>
#include <utility>

class VisibilityTestPvt : public PvtInterface
{
public:
    std::map<int, Gps_Ephemeris> gps_eph;
    std::map<int, Galileo_Ephemeris> gal_eph;
    std::map<int, Beidou_Dnav_Ephemeris> bds_eph;
    std::map<int, Gps_Almanac> gps_alm;
    std::map<int, Galileo_Almanac> gal_alm;
    std::map<int, Beidou_Dnav_Almanac> bds_alm;
    std::map<int, Gps_CNAV_Ephemeris> gps_cnav_ephemeris;
    std::map<int, Glonass_Gnav_Ephemeris> glonass_ephemeris;
    std::map<int, Glonass_Gnav_Almanac> glonass_almanac;
    Glonass_Gnav_Utc_Model glo_utc;
    mutable unsigned int gps_reads = 0;

    std::string role() override { return "PVT"; }
    std::string implementation() override { return "VisibilityTestPvt"; }
    size_t item_size() override { return 0; }
    void connect(gr::top_block_sptr /*top_block*/) override {}
    void disconnect(gr::top_block_sptr /*top_block*/) override {}
    gr::basic_block_sptr get_left_block() override { return nullptr; }
    gr::basic_block_sptr get_right_block() override { return nullptr; }
    void reset() override {}
    void clear_ephemeris() override {}
    void clear_ephemeris_keep_almanac() override {}
    std::map<int, Gps_Ephemeris> get_gps_ephemeris() const override
    {
        ++gps_reads;
        return gps_eph;
    }
    std::map<int, Galileo_Ephemeris> get_galileo_ephemeris() const override { return gal_eph; }
    std::map<int, Beidou_Dnav_Ephemeris> get_beidou_dnav_ephemeris() const override { return bds_eph; }
    std::map<int, Gps_Almanac> get_gps_almanac() const override { return gps_alm; }
    std::map<int, Galileo_Almanac> get_galileo_almanac() const override { return gal_alm; }
    std::map<int, Beidou_Dnav_Almanac> get_beidou_dnav_almanac() const override { return bds_alm; }
    std::map<int, Gps_CNAV_Ephemeris> get_gps_cnav_ephemeris() const override { return gps_cnav_ephemeris; }
    std::map<int, Glonass_Gnav_Ephemeris> get_glonass_ephemeris() const override { return glonass_ephemeris; }
    std::map<int, Glonass_Gnav_Almanac> get_glonass_almanac() const override { return glonass_almanac; }
    Glonass_Gnav_Utc_Model get_glonass_utc_model() const override { return glo_utc; }
    bool get_latest_PVT(double* /*longitude_deg*/, double* /*latitude_deg*/, double* /*height_m*/, double* /*ground_speed_kmh*/, double* /*course_over_ground_deg*/, time_t* /*UTC_time*/) override { return false; }
};


class SatelliteVisibilityTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        configuration = std::make_shared<InMemoryConfiguration>();
        configuration->set_property("GNSS-SDR.enable_visibility_aware_search", "true");
        pvt = std::make_shared<VisibilityTestPvt>();
        fix = Monitor_Pvt{};
        fix.week = 2400;
        fix.RX_time = 100000.0;
        fix.latitude = 0.0;
        fix.longitude = 0.0;
        fix.height = 0.0;
    }

    void SetGpsAlmanac(int toa)
    {
        Gps_Almanac almanac;
        almanac.PRN = 1;
        almanac.WNa = fix.week % 256;
        almanac.toa = toa;
        almanac.sqrtA = 5153.795;
        almanac.ecc = 0.01;
        pvt->gps_alm[1] = almanac;
    }

    void SetConstellationData(int tow)
    {
        Gps_Ephemeris gps;
        gps.PRN = 1;
        gps.WN = fix.week % 1024;
        gps.toe = gps.toc = gps.tow = tow;
        gps.sqrtA = 5153.795;
        pvt->gps_eph[1] = std::move(gps);
        SetGpsAlmanac(tow);
        Gps_Almanac gps_almanac = pvt->gps_alm.at(1);
        gps_almanac.PRN = 2;
        pvt->gps_alm.clear();
        pvt->gps_alm[2] = gps_almanac;

        Galileo_Ephemeris galileo;
        galileo.PRN = 1;
        galileo.WN = fix.week - 1024;
        galileo.toe = galileo.toc = galileo.tow = tow;
        galileo.sqrtA = 5440.0;
        pvt->gal_eph[1] = std::move(galileo);
        Galileo_Almanac galileo_almanac;
        galileo_almanac.PRN = 2;
        galileo_almanac.WNa = (fix.week - 1024) % 4;
        galileo_almanac.toa = tow;
        galileo_almanac.sqrtA = 5440.0;
        pvt->gal_alm[2] = galileo_almanac;

        Beidou_Dnav_Ephemeris beidou;
        beidou.PRN = 10;
        beidou.WN = fix.week - 1356;
        beidou.toe = beidou.toc = beidou.tow = tow;
        beidou.sqrtA = 5282.0;
        pvt->bds_eph[10] = std::move(beidou);
        Beidou_Dnav_Almanac beidou_almanac;
        beidou_almanac.PRN = 11;
        beidou_almanac.WNa = fix.week - 1356;
        beidou_almanac.toa = tow;
        beidou_almanac.sqrtA = 5282.0;
        pvt->bds_alm[11] = beidou_almanac;
    }

    size_t ClassifiedCount(const gtime_t& time)
    {
        std::vector<std::pair<int, Gnss_Satellite>> excluded;
        const auto visible = compute_visible_satellites(pvt, time, arma::vec{6378137.0, 0.0, 0.0},
            -90.0, &excluded, 259200.0);
        return visible.size() + excluded.size();
    }

    double GpsElevation(double height_m = 0.0) const
    {
        const auto almanac = alm_to_rtklib(pvt->gps_alm.at(1), fix.week);
        double position[3];
        double clock_bias;
        alm2pos(gpst2time(fix.week, fix.RX_time), &almanac, position, &clock_bias);
        const arma::vec receiver{6378137.0 + height_m, 0.0, 0.0};
        const arma::vec satellite{position[0], position[1], position[2]};
        double azimuth;
        double elevation;
        double distance;
        topocent(&azimuth, &elevation, &distance, receiver, satellite - receiver);
        return elevation;
    }

    double AlmanacRangeRateDoppler(const alm_t& almanac, double carrier_hz) const
    {
        const double position[3] = {fix.latitude * D2R, fix.longitude * D2R, fix.height};
        const double enu_velocity[3] = {fix.vel_e, fix.vel_n, fix.vel_u};
        double receiver[3];
        double velocity[3];
        pos2ecef(position, receiver);
        enu2ecef(position, enu_velocity, velocity);
        const auto epoch = gpst2time(fix.week, fix.RX_time);
        const double dt = 0.1;
        double ranges[2]{};
        for (int sample = 0; sample < 2; ++sample)
            {
                const double offset = sample == 0 ? -dt : dt;
                double satellite[3];
                double clock_bias;
                alm2pos(timeadd(epoch, offset), &almanac, satellite, &clock_bias);
                double squared_range = 0.0;
                for (int axis = 0; axis < 3; ++axis)
                    {
                        const double delta = satellite[axis] - receiver[axis] - velocity[axis] * offset;
                        squared_range += delta * delta;
                    }
                ranges[sample] = std::sqrt(squared_range);
            }
        return -(ranges[1] - ranges[0]) / (2.0 * dt) / SPEED_OF_LIGHT_M_S * carrier_hz - fix.user_clk_drift_ppm * 1.0e-6 * carrier_hz;
    }

    std::shared_ptr<InMemoryConfiguration> configuration;
    std::shared_ptr<VisibilityTestPvt> pvt;
    Monitor_Pvt fix{};
};


TEST_F(SatelliteVisibilityTest, RejectsWeekOldDataAcrossConstellations)
{
    SetConstellationData(100000);
    EXPECT_EQ(6U, ClassifiedCount(gpst2time(fix.week, fix.RX_time)));
    EXPECT_EQ(0U, ClassifiedCount(gpst2time(fix.week + 1, fix.RX_time)));
}


TEST_F(SatelliteVisibilityTest, AcceptsFreshDataAcrossWeekRollover)
{
    SetConstellationData(604700);
    EXPECT_EQ(6U, ClassifiedCount(gpst2time(fix.week + 1, 100.0)));
}


TEST_F(SatelliteVisibilityTest, PreservesFractionalMaskClassification)
{
    SetGpsAlmanac(100000);
    const double elevation = GpsElevation();
    const double mask = std::floor(elevation) + 0.1;
    ASSERT_GT(elevation, mask);
    configuration->set_property("GNSS-SDR.search_elevation_mask", std::to_string(mask));
    SatelliteVisibility visibility(configuration);
    EXPECT_TRUE(visibility.Tick(pvt, fix));
    EXPECT_TRUE(visibility.IsVisible(Gnss_Satellite("GPS", 1)));
    EXPECT_FALSE(visibility.IsExcluded(Gnss_Satellite("GPS", 1)));
}


TEST_F(SatelliteVisibilityTest, ExcludesUnhealthySatelliteAboveFractionalMask)
{
    SetGpsAlmanac(100000);
    const double mask = std::floor(GpsElevation()) + 0.1;
    configuration->set_property("GNSS-SDR.search_elevation_mask", std::to_string(mask));
    pvt->gps_alm.at(1).SV_health = 1;
    SatelliteVisibility visibility(configuration);
    EXPECT_TRUE(visibility.Tick(pvt, fix));
    EXPECT_FALSE(visibility.IsVisible(Gnss_Satellite("GPS", 1)));
    EXPECT_TRUE(visibility.IsExcluded(Gnss_Satellite("GPS", 1)));
}


TEST_F(SatelliteVisibilityTest, ExcludesHealthySatelliteBelowMask)
{
    SetGpsAlmanac(100000);
    configuration->set_property("GNSS-SDR.search_elevation_mask", std::to_string(GpsElevation() + 0.1));
    SatelliteVisibility visibility(configuration);
    EXPECT_TRUE(visibility.Tick(pvt, fix));
    EXPECT_FALSE(visibility.IsVisible(Gnss_Satellite("GPS", 1)));
    EXPECT_TRUE(visibility.IsExcluded(Gnss_Satellite("GPS", 1)));
}


TEST_F(SatelliteVisibilityTest, PeriodicSweepCrossesWeekRollover)
{
    SetGpsAlmanac(604700);
    fix.RX_time = 604700.0;
    SatelliteVisibility visibility(configuration);
    visibility.Tick(pvt, fix);
    const unsigned int reads = pvt->gps_reads;
    fix.week++;
    fix.RX_time = 19.0;
    visibility.Tick(pvt, fix);
    EXPECT_EQ(reads, pvt->gps_reads);
    fix.RX_time = 20.0;
    visibility.Tick(pvt, fix);
    EXPECT_GT(pvt->gps_reads, reads);
}


TEST_F(SatelliteVisibilityTest, ExpiryCrossesWeekRolloverWithoutPeriodicSweep)
{
    configuration->set_property("GNSS-SDR.visibility_recompute_interval_s", "1000000");
    configuration->set_property("GNSS-SDR.visibility_almanac_max_age_s", "200");
    SetGpsAlmanac(604700);
    fix.RX_time = 604790.0;
    SatelliteVisibility visibility(configuration);
    visibility.Tick(pvt, fix);
    const Gnss_Satellite satellite("GPS", 1);
    ASSERT_TRUE(visibility.IsVisible(satellite) || visibility.IsExcluded(satellite));
    fix.week++;
    fix.RX_time = 101.0;
    EXPECT_TRUE(visibility.Tick(pvt, fix));
    EXPECT_FALSE(visibility.IsVisible(satellite));
    EXPECT_FALSE(visibility.IsExcluded(satellite));
}


TEST_F(SatelliteVisibilityTest, StaleFixReclassifiesRisingSatellite)
{
    SetGpsAlmanac(100000);
    pvt->gps_alm.at(1).M_0 = -0.5;
    const double initial_elevation = GpsElevation();
    fix.RX_time += 21600.0;
    const double later_elevation = GpsElevation();
    fix.RX_time -= 21600.0;
    ASSERT_LT(initial_elevation, 0.0);
    ASSERT_GT(later_elevation, 0.0);
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite satellite("GPS", 1);
    ASSERT_TRUE(visibility.Tick(pvt, fix, 0.0));
    ASSERT_TRUE(visibility.IsExcluded(satellite));
    // No new fix or navigation message arrives, only more samples.
    EXPECT_TRUE(visibility.Tick(pvt, fix, 21600.0));
    EXPECT_TRUE(visibility.IsVisible(satellite));
    EXPECT_FALSE(visibility.IsExcluded(satellite));
}


TEST_F(SatelliteVisibilityTest, DopplerPredictionRejectsRetainedFix)
{
    SetGpsAlmanac(100000);
    pvt->gps_alm.at(1).M_0 = -0.5;
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite satellite("GPS", 1);
    double doppler = 123.0;
    EXPECT_FALSE(visibility.PredictedDopplerHz(pvt, fix, 0.0, satellite, "1C", doppler));
    EXPECT_DOUBLE_EQ(123.0, doppler);
    visibility.Tick(pvt, fix, 0.0);
    EXPECT_TRUE(visibility.PredictedDopplerHz(pvt, fix, 1.0, satellite, "1C", doppler));
    doppler = 123.0;
    // Expiry must work even before another visibility tick arrives.
    EXPECT_FALSE(visibility.PredictedDopplerHz(pvt, fix, 1.1, satellite, "1C", doppler));
    EXPECT_DOUBLE_EQ(123.0, doppler);
    visibility.Tick(pvt, fix, 21600.0);
    ASSERT_TRUE(visibility.IsVisible(satellite));
    EXPECT_FALSE(visibility.PredictedDopplerHz(pvt, fix, 21600.0, satellite, "1C", doppler));
    EXPECT_DOUBLE_EQ(123.0, doppler);
    fix.RX_time += 21600.0;
    visibility.Tick(pvt, fix, 21600.0);
    EXPECT_TRUE(visibility.PredictedDopplerHz(pvt, fix, 21600.0, satellite, "1C", doppler));
}


TEST_F(SatelliteVisibilityTest, DopplerPredictionFreshnessCrossesWeekRollover)
{
    SetGpsAlmanac(604799);
    fix.RX_time = 604799.5;
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite satellite("GPS", 1);
    double doppler = 0.0;
    visibility.Tick(pvt, fix, 20.0);
    fix.RX_time = 0.0;
    ++fix.week;
    // A new epoch is not anchored until Tick observes it.
    EXPECT_FALSE(visibility.PredictedDopplerHz(pvt, fix, 20.5, satellite, "1C", doppler));
    visibility.Tick(pvt, fix, 20.5);
    EXPECT_TRUE(visibility.PredictedDopplerHz(pvt, fix, 21.0, satellite, "1C", doppler));
    visibility.Tick(pvt, fix, 21.6);
    EXPECT_FALSE(visibility.PredictedDopplerHz(pvt, fix, 21.6, satellite, "1C", doppler));
}


TEST_F(SatelliteVisibilityTest, DopplerPredictionRejectsSupersededFix)
{
    SetGpsAlmanac(100000);
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite satellite("GPS", 1);
    double doppler = 0.0;
    visibility.Tick(pvt, fix, 0.0);
    ASSERT_TRUE(visibility.PredictedDopplerHz(pvt, fix, 0.0, satellite, "1C", doppler));
    const auto utc = gpst2utc(gpst2time(fix.week, fix.RX_time));
    visibility.SetCommandReference(utc.time, std::array<float, 3>{{1.0F, 2.0F, 3.0F}}, fix, 0.0);
    EXPECT_FALSE(visibility.PredictedDopplerHz(pvt, fix, 0.0, satellite, "1C", doppler));
    fix.RX_time += 0.5;
    visibility.Tick(pvt, fix, 0.5);
    EXPECT_TRUE(visibility.PredictedDopplerHz(pvt, fix, 0.5, satellite, "1C", doppler));
}


TEST_F(SatelliteVisibilityTest, BeidouAlmanacDopplerMatchesRangeRate)
{
    SetConstellationData(100000);
    pvt->bds_eph.clear();
    fix.latitude = 40.0;
    fix.longitude = 116.0;
    fix.vel_e = 12.0;
    fix.vel_n = -5.0;
    fix.vel_u = 1.0;
    fix.user_clk_drift_ppm = 0.15;
    auto almanac = pvt->bds_alm.at(11);
    almanac.M_0 = 0.7;
    almanac.omega = 0.4;
    almanac.OMEGA_0 = 1.2;
    almanac.OMEGAdot = -8e-9;
    almanac.delta_i = 0.01;
    almanac.ecc = 0.01;
    SatelliteVisibility visibility(configuration);
    visibility.Tick(pvt, fix, 0.0);
    // Cover MEO/IGSO and both GEO PRN ranges, whose reference inclination is zero.
    for (const int prn : {3, 11, 60})
        {
            SCOPED_TRACE(prn);
            almanac.PRN = prn;
            almanac.sqrtA = prn == 11 ? 5282.0 : 6493.0;
            pvt->bds_alm[prn] = almanac;
            for (const std::string signal : {"B1", "B3"})
                {
                    SCOPED_TRACE(signal);
                    double doppler = 0.0;
                    ASSERT_TRUE(visibility.PredictedDopplerHz(pvt, fix, 0.0, Gnss_Satellite("Beidou", prn), signal, doppler));
                    EXPECT_NEAR(AlmanacRangeRateDoppler(alm_to_rtklib(almanac), SIGNAL_FREQ_MAP.at(signal)), doppler, 0.01);
                }
        }
}


TEST_F(SatelliteVisibilityTest, GpsGalileoAlmanacDopplerMatchesRangeRate)
{
    SetConstellationData(100000);
    SatelliteVisibility visibility(configuration);
    visibility.Tick(pvt, fix, 0.0);
    auto& gps = pvt->gps_alm.at(2);
    gps.M_0 = 0.2;
    gps.omega = 0.3;
    gps.OMEGA_0 = 0.4;
    gps.OMEGAdot = -2e-9;
    auto& galileo = pvt->gal_alm.at(2);
    galileo.M_0 = gps.M_0;
    galileo.omega = gps.omega;
    galileo.OMEGA_0 = gps.OMEGA_0;
    galileo.OMEGAdot = gps.OMEGAdot;
    double doppler = 0.0;
    ASSERT_TRUE(visibility.PredictedDopplerHz(pvt, fix, 0.0, Gnss_Satellite("GPS", 2), "1C", doppler));
    EXPECT_NEAR(AlmanacRangeRateDoppler(alm_to_rtklib(gps, fix.week), FREQ1), doppler, 0.01);
    ASSERT_TRUE(visibility.PredictedDopplerHz(pvt, fix, 0.0, Gnss_Satellite("Galileo", 2), "1B", doppler));
    EXPECT_NEAR(AlmanacRangeRateDoppler(alm_to_rtklib(galileo, fix.week), FREQ1), doppler, 0.01);
}


TEST_F(SatelliteVisibilityTest, BeidouEphemerisDopplerUsesBdtAcrossWeekRollover)
{
    SetConstellationData(604000);
    fix.RX_time = 5.0;
    ++fix.week;
    auto& ephemeris = pvt->bds_eph.at(10);
    ephemeris.M_0 = 0.7;
    ephemeris.omega = 0.4;
    ephemeris.OMEGA_0 = 1.2;
    ephemeris.i_0 = 0.95;
    ephemeris.OMEGAdot = -8e-9;
    ephemeris.ecc = 0.01;
    SatelliteVisibility visibility(configuration);
    visibility.Tick(pvt, fix, 0.0);
    double doppler = 0.0;
    ASSERT_TRUE(visibility.PredictedDopplerHz(pvt, fix, 0.0, Gnss_Satellite("Beidou", 10), "B1", doppler));
    // GPST Sunday +5 s is still BDT Saturday, at TOW 604791 s.
    const double expected = ephemeris.predicted_doppler(604791.0, fix.latitude, fix.longitude, fix.height, 0.0, 0.0, 0.0, 1);
    // RTKLIB positions now yield velocity by central difference; allow its
    // sub-millihertz numerical error relative to the native analytic model.
    constexpr double tolerance_hz = 1e-3;
    EXPECT_NEAR(expected, doppler, tolerance_hz);
    // Keep the tolerance well below the error caused by passing GPST as BDT.
    const double wrong_time_doppler = ephemeris.predicted_doppler(fix.RX_time, fix.latitude, fix.longitude, fix.height, 0.0, 0.0, 0.0, 1);
    EXPECT_GT(std::abs(expected - wrong_time_doppler), 100.0 * tolerance_hz);
}


TEST_F(SatelliteVisibilityTest, StaleFixExpiresAcrossWeekRollover)
{
    configuration->set_property("GNSS-SDR.visibility_recompute_interval_s", "1000000");
    configuration->set_property("GNSS-SDR.visibility_almanac_max_age_s", "200");
    SetGpsAlmanac(604700);
    fix.RX_time = 604790.0;
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite satellite("GPS", 1);
    ASSERT_TRUE(visibility.Tick(pvt, fix, 0.0));
    EXPECT_TRUE(visibility.Tick(pvt, fix, 111.0));
    EXPECT_FALSE(visibility.IsVisible(satellite));
    EXPECT_FALSE(visibility.IsExcluded(satellite));
}


TEST_F(SatelliteVisibilityTest, FreshFixReanchorsSampleClock)
{
    configuration->set_property("GNSS-SDR.visibility_recompute_interval_s", "1000000");
    configuration->set_property("GNSS-SDR.visibility_almanac_max_age_s", "200");
    SetGpsAlmanac(100000);
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite satellite("GPS", 1);
    ASSERT_TRUE(visibility.Tick(pvt, fix, 0.0));
    fix.RX_time += 100.0;
    visibility.Tick(pvt, fix, 100.0);
    visibility.Tick(pvt, fix, 150.0);
    EXPECT_TRUE(visibility.IsVisible(satellite) || visibility.IsExcluded(satellite));
    EXPECT_TRUE(visibility.Tick(pvt, fix, 201.0));
    EXPECT_FALSE(visibility.IsVisible(satellite));
    EXPECT_FALSE(visibility.IsExcluded(satellite));
}


TEST_F(SatelliteVisibilityTest, AgnssReferenceExpiresWithoutFirstFix)
{
    configuration->set_property("GNSS-SDR.AGNSS_ref_location", "0,0");
    configuration->set_property("GNSS-SDR.AGNSS_ref_utc_time", "01/01/2024 00:00:00");
    configuration->set_property("GNSS-SDR.visibility_recompute_interval_s", "1000000");
    configuration->set_property("GNSS-SDR.visibility_almanac_max_age_s", "200");
    const double utc_epoch[6] = {2024, 1, 1, 0, 0, 0};
    int week = 0;
    const double tow = time2gpst(utc2gpst(epoch2time(utc_epoch)), &week);
    fix.week = week;
    SetGpsAlmanac(static_cast<int>(tow));
    fix.RX_time = -1.0;
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite satellite("GPS", 1);
    ASSERT_TRUE(visibility.Tick(pvt, fix, 0.0));
    EXPECT_TRUE(visibility.Tick(pvt, fix, 201.0));
    EXPECT_FALSE(visibility.IsVisible(satellite));
    EXPECT_FALSE(visibility.IsExcluded(satellite));
}


TEST_F(SatelliteVisibilityTest, CommandReferenceWorksWithoutFixAndAnchorsSampleClock)
{
    configuration->set_property("GNSS-SDR.visibility_recompute_interval_s", "1000000");
    configuration->set_property("GNSS-SDR.visibility_almanac_max_age_s", "200");
    SetGpsAlmanac(100000);
    const time_t utc = gpst2utc(gpst2time(fix.week, fix.RX_time)).time;
    fix.RX_time = -1.0;
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite satellite("GPS", 1);
    EXPECT_FALSE(visibility.Tick(pvt, fix, 900000.0));
    visibility.SetCommandReference(utc, {0.0F, 0.0F, 0.0F}, fix, 900000.0);
    ASSERT_TRUE(visibility.Tick(pvt, fix, 900000.0));
    EXPECT_TRUE(visibility.IsVisible(satellite) || visibility.IsExcluded(satellite));
    visibility.Tick(pvt, fix, 900150.0);
    EXPECT_TRUE(visibility.IsVisible(satellite) || visibility.IsExcluded(satellite));
    EXPECT_TRUE(visibility.Tick(pvt, fix, 900201.0));
    EXPECT_FALSE(visibility.IsVisible(satellite));
    EXPECT_FALSE(visibility.IsExcluded(satellite));
}


TEST_F(SatelliteVisibilityTest, CommandReferenceOverridesConfiguredAssistance)
{
    configuration->set_property("GNSS-SDR.AGNSS_ref_location", "0,0");
    configuration->set_property("GNSS-SDR.AGNSS_ref_utc_time", "01/01/2024 00:00:00");
    SetGpsAlmanac(100000);
    const time_t utc = gpst2utc(gpst2time(fix.week, fix.RX_time)).time;
    fix.RX_time = -1.0;
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite satellite("GPS", 1);
    visibility.Tick(pvt, fix, 100.0);
    ASSERT_FALSE(visibility.IsVisible(satellite));
    ASSERT_FALSE(visibility.IsExcluded(satellite));
    visibility.SetCommandReference(utc, {0.0F, 0.0F, 0.0F}, fix, 100.0);
    EXPECT_TRUE(visibility.Tick(pvt, fix, 100.0));
    EXPECT_TRUE(visibility.IsVisible(satellite) || visibility.IsExcluded(satellite));
}


namespace
{
Agnss_Ref_Location ServerLocation(double lat, double lon)
{
    Agnss_Ref_Location location;
    location.lat = lat;
    location.lon = lon;
    location.valid = true;
    return location;
}


Agnss_Ref_Time ServerTime(int week, double tow)
{
    Agnss_Ref_Time time;
    time.week = week;
    time.tow = tow;
    time.valid = true;
    return time;
}
}  // namespace


TEST_F(SatelliteVisibilityTest, ServerReferenceEnablesPreFixDopplerAnchoredToSampleTime)
{
    configuration->set_property("GNSS-SDR.doppler_prediction_before_fix", "true");
    configuration->set_property("GNSS-SDR.clock_frequency_max_error_ppm", "1.0");
    configuration->set_property("GNSS-SDR.receiver_max_velocity_m_s", "0");
    SetGpsAlmanac(100000);
    pvt->gps_alm.at(1).M_0 = -0.5;
    const Gnss_Satellite satellite("GPS", 1);

    // Reference: a live fix at the epoch the server time reaches 10 s later
    Monitor_Pvt later_fix = fix;
    later_fix.RX_time = fix.RX_time + 10.0;
    SatelliteVisibility with_fix(configuration);
    with_fix.Tick(pvt, later_fix, 0.0);
    double fix_doppler = 0.0;
    ASSERT_TRUE(with_fix.PredictedDopplerHz(pvt, later_fix, 0.0, satellite, "1C", fix_doppler));

    Monitor_Pvt no_fix = fix;
    no_fix.RX_time = -1.0;
    SatelliteVisibility visibility(configuration);
    double doppler = 123.0;
    EXPECT_FALSE(visibility.Tick(pvt, no_fix, 50.0));
    EXPECT_FALSE(visibility.PredictedDopplerHz(pvt, no_fix, 50.0, satellite, "1C", doppler));
    visibility.SetAgnssReference(ServerLocation(0.0, 0.0), 0.0, ServerTime(static_cast<int>(fix.week), fix.RX_time), 50.0);
    visibility.Tick(pvt, no_fix, 50.0);
    ASSERT_TRUE(visibility.PredictedDopplerHz(pvt, no_fix, 60.0, satellite, "1C", doppler));
    EXPECT_NEAR(fix_doppler, doppler, 1e-6);
    EXPECT_DOUBLE_EQ(1.0e-6 * FREQ1, visibility.PredictedDopplerUncertaintyHz(no_fix, "1C"));
}


TEST_F(SatelliteVisibilityTest, ServerTimeCompletesConfiguredLocation)
{
    // What a server returns for the default cell: a reference time and no location
    configuration->set_property("GNSS-SDR.AGNSS_ref_location", "0,0");
    configuration->set_property("GNSS-SDR.doppler_prediction_before_fix", "true");
    configuration->set_property("GNSS-SDR.clock_frequency_max_error_ppm", "1.0");
    configuration->set_property("GNSS-SDR.receiver_max_velocity_m_s", "0");
    SetGpsAlmanac(100000);
    pvt->gps_alm.at(1).M_0 = -0.5;
    const Gnss_Satellite satellite("GPS", 1);

    SatelliteVisibility with_fix(configuration);
    with_fix.Tick(pvt, fix, 0.0);
    double fix_doppler = 0.0;
    ASSERT_TRUE(with_fix.PredictedDopplerHz(pvt, fix, 0.0, satellite, "1C", fix_doppler));

    Monitor_Pvt no_fix = fix;
    no_fix.RX_time = -1.0;
    SatelliteVisibility visibility(configuration);
    visibility.SetAgnssReference(Agnss_Ref_Location(), 0.0, ServerTime(static_cast<int>(fix.week), fix.RX_time - 3.0), 7.0);
    visibility.Tick(pvt, no_fix, 7.0);
    double doppler = 0.0;
    ASSERT_TRUE(visibility.PredictedDopplerHz(pvt, no_fix, 10.0, satellite, "1C", doppler));
    EXPECT_NEAR(fix_doppler, doppler, 1e-6);
}


TEST_F(SatelliteVisibilityTest, ConfiguredReferenceTakesPrecedenceOverServer)
{
    configuration->set_property("GNSS-SDR.AGNSS_ref_location", "0,0");
    const auto utc = gpst2utc(gpst2time(fix.week, fix.RX_time));
    char utc_str[32];
    double epoch[6];
    time2epoch(utc, epoch);
    std::snprintf(utc_str, sizeof(utc_str), "%02d/%02d/%04d %02d:%02d:%02d", static_cast<int>(epoch[2]), static_cast<int>(epoch[1]),
        static_cast<int>(epoch[0]), static_cast<int>(epoch[3]), static_cast<int>(epoch[4]), static_cast<int>(epoch[5]));
    configuration->set_property("GNSS-SDR.AGNSS_ref_utc_time", utc_str);
    configuration->set_property("GNSS-SDR.doppler_prediction_before_fix", "true");
    configuration->set_property("GNSS-SDR.clock_frequency_max_error_ppm", "1.0");
    configuration->set_property("GNSS-SDR.receiver_max_velocity_m_s", "0");
    SetGpsAlmanac(100000);
    pvt->gps_alm.at(1).M_0 = -0.5;
    const Gnss_Satellite satellite("GPS", 1);
    Monitor_Pvt no_fix = fix;
    no_fix.RX_time = -1.0;

    SatelliteVisibility configured(configuration);
    configured.Tick(pvt, no_fix, 5.0);
    double configured_doppler = 0.0;
    ASSERT_TRUE(configured.PredictedDopplerHz(pvt, no_fix, 5.0, satellite, "1C", configured_doppler));

    SatelliteVisibility visibility(configuration);
    visibility.SetAgnssReference(ServerLocation(40.0, -3.0), 30000.0, ServerTime(static_cast<int>(fix.week), fix.RX_time + 3600.0), 5.0);
    visibility.Tick(pvt, no_fix, 5.0);
    double doppler = 0.0;
    ASSERT_TRUE(visibility.PredictedDopplerHz(pvt, no_fix, 5.0, satellite, "1C", doppler));
    EXPECT_DOUBLE_EQ(configured_doppler, doppler);
    EXPECT_DOUBLE_EQ(configured.PredictedDopplerUncertaintyHz(no_fix, "1C"), visibility.PredictedDopplerUncertaintyHz(no_fix, "1C"));
}


TEST_F(SatelliteVisibilityTest, ServerPositionExcludesNoSatelliteBeforeTheFix)
{
    configuration->set_property("GNSS-SDR.search_elevation_mask", "89");
    SetGpsAlmanac(100000);
    const Gnss_Satellite satellite("GPS", 1);
    Monitor_Pvt no_fix = fix;
    no_fix.RX_time = -1.0;
    const auto server_time = ServerTime(static_cast<int>(fix.week), fix.RX_time);

    // A server position, that of the configured cell, does not exclude it
    SatelliteVisibility visibility(configuration);
    visibility.SetAgnssReference(ServerLocation(0.0, 0.0), 1000.0, server_time, 0.0);
    visibility.Tick(pvt, no_fix, 0.0);
    EXPECT_FALSE(visibility.IsSearchExcluded(satellite));
    EXPECT_FALSE(visibility.IsSearchVisible(satellite));
    // A fix does
    visibility.Tick(pvt, fix, 1.0);
    EXPECT_TRUE(visibility.IsSearchExcluded(satellite));

    // The same configured position does, below the 89 degree mask
    configuration->set_property("GNSS-SDR.AGNSS_ref_location", "0,0");
    SatelliteVisibility configured(configuration);
    configured.SetAgnssReference(Agnss_Ref_Location(), 0.0, server_time, 0.0);
    configured.Tick(pvt, no_fix, 0.0);
    EXPECT_TRUE(configured.IsSearchExcluded(satellite));
}


TEST_F(SatelliteVisibilityTest, ReferencePositionUncertaintyWidensPreFixDopplerBound)
{
    configuration->set_property("GNSS-SDR.clock_frequency_max_error_ppm", "0.5");
    configuration->set_property("GNSS-SDR.receiver_max_velocity_m_s", "0");
    Monitor_Pvt no_fix = fix;
    no_fix.RX_time = -1.0;
    const double clock_hz = 0.5e-6 * FREQ1;
    const double hz_per_m = 4000.0 / 19.1e6 / SPEED_OF_LIGHT_M_S * FREQ1;

    SatelliteVisibility visibility(configuration);
    EXPECT_DOUBLE_EQ(clock_hz, visibility.PredictedDopplerUncertaintyHz(no_fix, "1C"));
    visibility.SetAgnssReference(ServerLocation(40.0, -3.0), 10000.0, Agnss_Ref_Time(), 0.0);
    EXPECT_NEAR(clock_hz + 10000.0 * hz_per_m, visibility.PredictedDopplerUncertaintyHz(no_fix, "1C"), 1e-9);
    EXPECT_NEAR(1.1, 1000.0 * hz_per_m, 0.01);  // about 1.1 Hz per km in L1
    // A live fix needs no bound
    EXPECT_DOUBLE_EQ(0.0, visibility.PredictedDopplerUncertaintyHz(fix, "1C"));

    // A position whose uncertainty is unknown is not taken
    SatelliteVisibility unknown(configuration);
    unknown.SetAgnssReference(ServerLocation(40.0, -3.0), agnss_uncertainty_code_to_m(200.0), Agnss_Ref_Time(), 0.0);
    EXPECT_DOUBLE_EQ(clock_hz, unknown.PredictedDopplerUncertaintyHz(no_fix, "1C"));

    configuration->set_property("GNSS-SDR.AGNSS_ref_location", "40,-3");
    SatelliteVisibility configured(configuration);
    configured.SetAgnssReference(ServerLocation(40.0, -3.0), 10000.0, Agnss_Ref_Time(), 0.0);
    EXPECT_DOUBLE_EQ(clock_hz, configured.PredictedDopplerUncertaintyHz(no_fix, "1C"));
}


namespace
{
std::shared_ptr<Gnss_Synchro> Tracked(char system, uint32_t prn, const char* signal, double doppler_hz, bool synchronized)
{
    auto synchro = std::make_shared<Gnss_Synchro>();
    synchro->System = system;
    synchro->Signal[0] = signal[0];
    synchro->Signal[1] = signal[1];
    synchro->PRN = prn;
    synchro->Carrier_Doppler_hz = doppler_hz;
    synchro->Flag_valid_symbol_output = true;
    synchro->Flag_valid_word = synchronized;
    return synchro;
}
}  // namespace


TEST_F(SatelliteVisibilityTest, LearnsTheOscillatorOffsetBeforeTheFix)
{
    configuration->set_property("GNSS-SDR.doppler_prediction_before_fix", "true");
    configuration->set_property("GNSS-SDR.clock_frequency_max_error_ppm", "5.0");
    configuration->set_property("GNSS-SDR.receiver_max_velocity_m_s", "0");
    SetConstellationData(100000);
    Monitor_Pvt no_fix = fix;
    no_fix.RX_time = -1.0;
    const auto server_time = ServerTime(static_cast<int>(fix.week), fix.RX_time);
    const Gnss_Satellite g1("GPS", 1);
    const Gnss_Satellite g2("GPS", 2);
    const Gnss_Satellite e1("Galileo", 1);

    // Geometric Doppler: no offset known yet
    SatelliteVisibility unaware(configuration);
    unaware.SetAgnssReference(ServerLocation(0.0, 0.0), 0.0, server_time, 0.0);
    unaware.Tick(pvt, no_fix, 0.0);
    double g1_hz = 0.0;
    double g2_hz = 0.0;
    double e1_hz = 0.0;
    ASSERT_TRUE(unaware.PredictedDopplerHz(pvt, no_fix, 10.0, g1, "1C", g1_hz));
    ASSERT_TRUE(unaware.PredictedDopplerHz(pvt, no_fix, 10.0, g2, "1C", g2_hz));
    ASSERT_TRUE(unaware.PredictedDopplerHz(pvt, no_fix, 10.0, e1, "1B", e1_hz));
    EXPECT_DOUBLE_EQ(5.0e-6 * FREQ1, unaware.PredictedDopplerUncertaintyHz(no_fix, "1C"));

    // An oscillator 3 ppm off: tracked satellites are 3 ppm below their geometric Doppler
    const double offset_hz = 3.0e-6 * FREQ1;
    double doppler = 0.0;
    SatelliteVisibility one(configuration);
    one.SetAgnssReference(ServerLocation(0.0, 0.0), 0.0, server_time, 0.0);
    one.Tick(pvt, no_fix, 0.0);
    // One synchronized satellite, and a channel without synchronization (maybe a false lock)
    one.LearnClockOffset(pvt, no_fix, {{0, Tracked('G', 1, "1C", g1_hz - offset_hz, true)}, {2, Tracked('G', 2, "1C", g2_hz + 4000.0, false)}}, 10.0);
    ASSERT_TRUE(one.PredictedDopplerHz(pvt, no_fix, 10.0, g2, "1C", doppler));
    EXPECT_NEAR(g2_hz, doppler, 1e-6);
    EXPECT_DOUBLE_EQ(5.0e-6 * FREQ1, one.PredictedDopplerUncertaintyHz(no_fix, "1C"));

    // Two that agree, in two systems
    SatelliteVisibility two(configuration);
    two.SetAgnssReference(ServerLocation(0.0, 0.0), 0.0, server_time, 0.0);
    two.Tick(pvt, no_fix, 0.0);
    two.LearnClockOffset(pvt, no_fix, {{0, Tracked('G', 1, "1C", g1_hz - offset_hz, true)}, {1, Tracked('E', 1, "1B", e1_hz - offset_hz, true)}, {2, Tracked('G', 2, "1C", g2_hz + 4000.0, false)}}, 10.0);
    ASSERT_TRUE(two.PredictedDopplerHz(pvt, no_fix, 10.0, g2, "1C", doppler));
    EXPECT_NEAR(g2_hz - offset_hz, doppler, 1e-6);
    EXPECT_NEAR(0.1e-6 * FREQ1, two.PredictedDopplerUncertaintyHz(no_fix, "1C"), 1e-6);
    // Not again within the same second
    two.LearnClockOffset(pvt, no_fix, {{0, Tracked('G', 1, "1C", g1_hz, true)}, {1, Tracked('E', 1, "1B", e1_hz, true)}}, 10.5);
    ASSERT_TRUE(two.PredictedDopplerHz(pvt, no_fix, 10.0, g2, "1C", doppler));
    EXPECT_NEAR(g2_hz - offset_hz, doppler, 1e-6);

    // Two that disagree teach nothing
    SatelliteVisibility disagree(configuration);
    disagree.SetAgnssReference(ServerLocation(0.0, 0.0), 0.0, server_time, 0.0);
    disagree.Tick(pvt, no_fix, 0.0);
    disagree.LearnClockOffset(pvt, no_fix, {{0, Tracked('G', 1, "1C", g1_hz - offset_hz, true)}, {1, Tracked('E', 1, "1B", e1_hz + offset_hz, true)}}, 10.0);
    ASSERT_TRUE(disagree.PredictedDopplerHz(pvt, no_fix, 10.0, g2, "1C", doppler));
    EXPECT_NEAR(g2_hz, doppler, 1e-6);

    // With a fix, the PVT clock drift is used instead
    two.Tick(pvt, fix, 20.0);
    two.LearnClockOffset(pvt, fix, {{0, Tracked('G', 1, "1C", g1_hz, true)}, {1, Tracked('E', 1, "1B", e1_hz, true)}}, 20.0);
    EXPECT_DOUBLE_EQ(0.0, two.PredictedDopplerUncertaintyHz(fix, "1C"));
}


TEST_F(SatelliteVisibilityTest, LearnsTheOscillatorOffsetFromSatellitesNotChannels)
{
    configuration->set_property("GNSS-SDR.doppler_prediction_before_fix", "true");
    configuration->set_property("GNSS-SDR.clock_frequency_max_error_ppm", "5.0");
    configuration->set_property("GNSS-SDR.receiver_max_velocity_m_s", "0");
    SetConstellationData(100000);
    Monitor_Pvt no_fix = fix;
    no_fix.RX_time = -1.0;
    const auto server_time = ServerTime(static_cast<int>(fix.week), fix.RX_time);
    const Gnss_Satellite g1("GPS", 1);
    const Gnss_Satellite g2("GPS", 2);
    const Gnss_Satellite e1("Galileo", 1);

    SatelliteVisibility unaware(configuration);
    unaware.SetAgnssReference(ServerLocation(0.0, 0.0), 0.0, server_time, 0.0);
    unaware.Tick(pvt, no_fix, 0.0);
    double g1_l1_hz = 0.0;
    double g1_l5_hz = 0.0;
    double e1_e1_hz = 0.0;
    double e1_e5_hz = 0.0;
    double g2_hz = 0.0;
    ASSERT_TRUE(unaware.PredictedDopplerHz(pvt, no_fix, 10.0, g1, "1C", g1_l1_hz));
    ASSERT_TRUE(unaware.PredictedDopplerHz(pvt, no_fix, 10.0, g1, "L5", g1_l5_hz));
    ASSERT_TRUE(unaware.PredictedDopplerHz(pvt, no_fix, 10.0, e1, "1B", e1_e1_hz));
    ASSERT_TRUE(unaware.PredictedDopplerHz(pvt, no_fix, 10.0, e1, "5X", e1_e5_hz));
    ASSERT_TRUE(unaware.PredictedDopplerHz(pvt, no_fix, 10.0, g2, "1C", g2_hz));
    const double bound_hz = 5.0e-6 * FREQ1;
    EXPECT_DOUBLE_EQ(bound_hz, unaware.PredictedDopplerUncertaintyHz(no_fix, "1C"));

    // One satellite in two bands, both 4 ppm below their geometric Doppler
    // (3 ppm of oscillator plus 1 ppm of geometry error): its two channels
    // always agree, but they are one satellite, which teaches nothing
    double doppler = 0.0;
    SatelliteVisibility dual_band(configuration);
    dual_band.SetAgnssReference(ServerLocation(0.0, 0.0), 0.0, server_time, 0.0);
    dual_band.Tick(pvt, no_fix, 0.0);
    EXPECT_FALSE(dual_band.LearnClockOffset(pvt, no_fix, {{0, Tracked('G', 1, "1C", g1_l1_hz - 4.0e-6 * FREQ1, true)}, {1, Tracked('G', 1, "L5", g1_l5_hz - 4.0e-6 * FREQ5, true)}}, 10.0));
    EXPECT_DOUBLE_EQ(bound_hz, dual_band.PredictedDopplerUncertaintyHz(no_fix, "1C"));
    ASSERT_TRUE(dual_band.PredictedDopplerHz(pvt, no_fix, 10.0, g2, "1C", doppler));
    EXPECT_NEAR(g2_hz, doppler, 1e-6);

    // Two satellites in two bands each, 3 ppm off: learned from two satellites
    SatelliteVisibility two(configuration);
    two.SetAgnssReference(ServerLocation(0.0, 0.0), 0.0, server_time, 0.0);
    two.Tick(pvt, no_fix, 0.0);
    EXPECT_TRUE(two.LearnClockOffset(pvt, no_fix,
        {{0, Tracked('G', 1, "1C", g1_l1_hz - 3.0e-6 * FREQ1, true)}, {1, Tracked('G', 1, "L5", g1_l5_hz - 3.0e-6 * FREQ5, true)},
            {2, Tracked('E', 1, "1B", e1_e1_hz - 3.0e-6 * FREQ1, true)}, {3, Tracked('E', 1, "5X", e1_e5_hz - 3.0e-6 * FREQ5, true)}},
        10.0));
    ASSERT_TRUE(two.PredictedDopplerHz(pvt, no_fix, 10.0, g2, "1C", doppler));
    EXPECT_NEAR(g2_hz - 3.0e-6 * FREQ1, doppler, 1e-6);
    EXPECT_NEAR(0.1e-6 * FREQ1, two.PredictedDopplerUncertaintyHz(no_fix, "1C"), 1e-6);
}


TEST_F(SatelliteVisibilityTest, LearnedOffsetBoundKeepsPositionAndVelocityTerms)
{
    configuration->set_property("GNSS-SDR.doppler_prediction_before_fix", "true");
    configuration->set_property("GNSS-SDR.clock_frequency_max_error_ppm", "5.0");
    configuration->set_property("GNSS-SDR.receiver_max_velocity_m_s", "10");
    SetConstellationData(100000);
    Monitor_Pvt no_fix = fix;
    no_fix.RX_time = -1.0;
    const auto server_time = ServerTime(static_cast<int>(fix.week), fix.RX_time);
    const double velocity_hz = 10.0 / SPEED_OF_LIGHT_M_S * FREQ1;
    const double position_hz = 4000.0 / 19.1e6 * 10000.0 / SPEED_OF_LIGHT_M_S * FREQ1;

    SatelliteVisibility visibility(configuration);
    visibility.SetAgnssReference(ServerLocation(0.0, 0.0), 10000.0, server_time, 0.0);
    visibility.Tick(pvt, no_fix, 0.0);
    double g1_hz = 0.0;
    double e1_hz = 0.0;
    ASSERT_TRUE(visibility.PredictedDopplerHz(pvt, no_fix, 10.0, Gnss_Satellite("GPS", 1), "1C", g1_hz));
    ASSERT_TRUE(visibility.PredictedDopplerHz(pvt, no_fix, 10.0, Gnss_Satellite("Galileo", 1), "1B", e1_hz));
    EXPECT_NEAR(5.0e-6 * FREQ1 + velocity_hz + position_hz, visibility.PredictedDopplerUncertaintyHz(no_fix, "1C"), 1e-6);
    visibility.LearnClockOffset(pvt, no_fix, {{0, Tracked('G', 1, "1C", g1_hz, true)}, {1, Tracked('E', 1, "1B", e1_hz, true)}}, 10.0);
    // The learned offset may be biased by the position and velocity errors, so they count twice
    EXPECT_NEAR(0.1e-6 * FREQ1 + 2.0 * (velocity_hz + position_hz), visibility.PredictedDopplerUncertaintyHz(no_fix, "1C"), 1e-6);
}


TEST_F(SatelliteVisibilityTest, ServerPositionStillExcludesUnhealthySatellites)
{
    SetGpsAlmanac(100000);
    pvt->gps_alm.at(1).SV_health = 1;
    const Gnss_Satellite satellite("GPS", 1);
    Monitor_Pvt no_fix = fix;
    no_fix.RX_time = -1.0;
    const auto server_time = ServerTime(static_cast<int>(fix.week), fix.RX_time);
    const double elevation = GpsElevation();
    ASSERT_GT(elevation - std::floor(elevation), 0.1);

    // Below the mask at the cell position
    configuration->set_property("GNSS-SDR.search_elevation_mask", std::to_string(elevation + 2.0));
    SatelliteVisibility below(configuration);
    below.SetAgnssReference(ServerLocation(0.0, 0.0), 1000.0, server_time, 0.0);
    below.Tick(pvt, no_fix, 0.0);
    EXPECT_TRUE(below.IsSearchExcluded(satellite));

    // Less than a degree above the mask: its floored elevation is not
    configuration->set_property("GNSS-SDR.search_elevation_mask", std::to_string(std::floor(elevation) + 0.1));
    SatelliteVisibility above(configuration);
    above.SetAgnssReference(ServerLocation(0.0, 0.0), 1000.0, server_time, 0.0);
    above.Tick(pvt, no_fix, 0.0);
    EXPECT_TRUE(above.IsSearchExcluded(satellite));

    // Healthy and below the mask, it is only maybe visible from a server position
    pvt->gps_alm.at(1).SV_health = 0;
    configuration->set_property("GNSS-SDR.search_elevation_mask", std::to_string(elevation + 2.0));
    SatelliteVisibility healthy(configuration);
    healthy.SetAgnssReference(ServerLocation(0.0, 0.0), 1000.0, server_time, 0.0);
    healthy.Tick(pvt, no_fix, 0.0);
    EXPECT_FALSE(healthy.IsSearchExcluded(satellite));
}


TEST(AgnssRefLocationTest, UncertaintyCodeToMeters)
{
    // 3GPP TS 23.032 clause 6.2: r = C((1 + x)^K - 1), C = 10 m, x = 0.1
    EXPECT_DOUBLE_EQ(0.0, agnss_uncertainty_code_to_m(0.0));
    EXPECT_NEAR(1.0, agnss_uncertainty_code_to_m(1.0), 1e-12);
    EXPECT_NEAR(57.275, agnss_uncertainty_code_to_m(20.0), 1e-3);
    EXPECT_NEAR(1.8e6, agnss_uncertainty_code_to_m(127.0), 0.1e6);
    EXPECT_TRUE(std::isinf(agnss_uncertainty_code_to_m(128.0)));
    EXPECT_TRUE(std::isinf(agnss_uncertainty_code_to_m(-1.0)));
}


TEST_F(SatelliteVisibilityTest, CommandReferenceOverridesRetainedFixUntilNewEpoch)
{
    SetGpsAlmanac(100000);
    pvt->gps_alm.at(1).M_0 = -0.5;
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite satellite("GPS", 1);
    ASSERT_TRUE(visibility.Tick(pvt, fix, 100.0));
    ASSERT_TRUE(visibility.IsExcluded(satellite));
    const time_t utc = gpst2utc(gpst2time(fix.week, fix.RX_time + 21600.0)).time;
    visibility.SetCommandReference(utc, {0.0F, 0.0F, 0.0F}, fix, 100.0);
    ASSERT_TRUE(visibility.Tick(pvt, fix, 100.0));
    ASSERT_TRUE(visibility.IsVisible(satellite));
    // Even after another full sweep, the unchanged pre-command fix is ignored.
    visibility.Tick(pvt, fix, 221.0);
    EXPECT_TRUE(visibility.IsVisible(satellite));
    fix.RX_time += 1.0;
    EXPECT_TRUE(visibility.Tick(pvt, fix, 222.0));
    EXPECT_TRUE(visibility.IsExcluded(satellite));
    EXPECT_FALSE(visibility.IsVisible(satellite));
}


TEST_F(SatelliteVisibilityTest, CommandReferenceForcesPositionRefreshAndIncludesHeight)
{
    SetGpsAlmanac(100000);
    const double ground_elevation = GpsElevation();
    const double raised_elevation = GpsElevation(2000.0);
    ASSERT_GT(ground_elevation, raised_elevation);
    configuration->set_property("GNSS-SDR.search_elevation_mask", std::to_string((ground_elevation + raised_elevation) / 2.0));
    configuration->set_property("GNSS-SDR.visibility_recompute_position_threshold_m", "1000000000");
    configuration->set_property("GNSS-SDR.visibility_recompute_interval_s", "1000000");
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite satellite("GPS", 1);
    ASSERT_TRUE(visibility.Tick(pvt, fix, 100.0));
    ASSERT_TRUE(visibility.IsVisible(satellite));
    const time_t utc = gpst2utc(gpst2time(fix.week, fix.RX_time)).time;
    visibility.SetCommandReference(utc, {0.0F, 0.0F, 2000.0F}, fix, 100.0);
    EXPECT_TRUE(visibility.Tick(pvt, fix, 100.0));
    EXPECT_TRUE(visibility.IsExcluded(satellite));
    // Repeated commands also force a refresh below the movement/time thresholds.
    visibility.SetCommandReference(utc, {0.0F, 0.0F, 0.0F}, fix, 100.0);
    EXPECT_TRUE(visibility.Tick(pvt, fix, 100.0));
    EXPECT_TRUE(visibility.IsVisible(satellite));
}


TEST_F(SatelliteVisibilityTest, ObservablesReportSampleTimeWithoutTracking)
{
    Obs_Conf conf;
    conf.nchannels_in = 2;
    conf.nchannels_out = 1;
    const auto observables = hybrid_observables_gs_make(conf);
    const auto samples = gr::blocks::null_source::make(sizeof(gr_complex));
    const auto tracking = gr::blocks::null_source::make(sizeof(Gnss_Synchro));
    const auto counter = gnss_sdr_make_sample_counter(4000.0, 20, sizeof(gr_complex));
    const auto sink = gr::blocks::null_sink::make(sizeof(Gnss_Synchro));
    const auto status = channel_status_msg_receiver_make();
    const auto flowgraph = gr::make_top_block("visibility_sample_clock_test");
    flowgraph->connect(samples, 0, counter, 0);
    flowgraph->connect(counter, 0, observables, 1);
    flowgraph->connect(tracking, 0, observables, 0);
    flowgraph->connect(observables, 0, sink, 0);
    flowgraph->msg_connect(observables, pmt::mp("status"), status, pmt::mp("status"));
    flowgraph->start();
    double receiver_time_s = 0.0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (receiver_time_s < 2.0 && std::chrono::steady_clock::now() < deadline)
        {
            status->get_current_status_pvt(&receiver_time_s);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    flowgraph->stop();
    flowgraph->wait();
    EXPECT_GE(receiver_time_s, 2.0);
    EXPECT_LT(status->get_current_status_pvt().RX_time, 0.0);
    EXPECT_TRUE(status->get_current_tracking_map().empty());
}


TEST_F(SatelliteVisibilityTest, DisabledSearchDoesNotReadNavigationData)
{
    auto disabled_configuration = std::make_shared<InMemoryConfiguration>();
    SatelliteVisibility visibility(disabled_configuration);
    SetGpsAlmanac(100000);
    EXPECT_FALSE(visibility.Tick(pvt, fix));
    EXPECT_EQ(0U, pvt->gps_reads);
}


TEST_F(SatelliteVisibilityTest, ConcurrentNavigationSnapshotsAndClears)
{
    Pvt_Conf conf;
    conf.output_enabled = false;
    conf.rinex_output_enabled = false;
    conf.gpx_output_enabled = false;
    conf.geojson_output_enabled = false;
    conf.nmea_output_file_enabled = false;
    conf.kml_output_enabled = false;
    conf.xml_output_enabled = false;
    conf.rtcm_output_file_enabled = false;
    conf.enable_rx_clock_correction = false;
    conf.output_rate_ms = 1000;
    conf.display_rate_ms = 1000;
    conf.signal_enabled_flags = 1;
    rtk_t rtk{};
    rtk.opt = PRCOPT_DEFAULT;
    const SensorDataSourceConfiguration sensor_configuration(configuration.get());
    const auto block = rtklib_make_pvt_gs(1, conf, rtk, sensor_configuration);
    const auto source = gr::blocks::null_source::make(sizeof(Gnss_Synchro));
    const auto flowgraph = gr::make_top_block("visibility_navigation_snapshot_test");
    flowgraph->connect(source, 0, block, 0);
    flowgraph->start();

    // Telemetry runs on the GNU Radio worker while snapshots and clears run
    // on this thread, just as they do during visibility-aware acquisition.
    for (int update = 1; update <= 256; ++update)
        {
            auto almanac = std::make_shared<Gps_Almanac>();
            almanac->PRN = 1 + update % 32;
            almanac->toa = update;
            almanac->af0 = update;
            almanac->af1 = -update;
            block->_post(pmt::mp("telemetry"), pmt::make_any(almanac));
            for (const auto& entry : block->get_gps_almanac_map())
                {
                    EXPECT_EQ(entry.first, static_cast<int>(entry.second.PRN));
                    EXPECT_DOUBLE_EQ(entry.second.toa, entry.second.af0);
                    EXPECT_DOUBLE_EQ(-entry.second.toa, entry.second.af1);
                }
            if (update % 32 == 0)
                {
                    block->clear_ephemeris();
                }
        }

    // Wait for a final record after the last clear, proving that the worker
    // consumed telemetry and did not deadlock against the snapshot getter.
    auto sentinel = std::make_shared<Gps_Almanac>();
    sentinel->PRN = 1;
    sentinel->toa = 10000;
    block->_post(pmt::mp("telemetry"), pmt::make_any(sentinel));
    bool received = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline)
        {
            const auto snapshot = block->get_gps_almanac_map();
            const auto it = snapshot.find(1);
            if (it != snapshot.end() && it->second.toa == sentinel->toa)
                {
                    received = true;
                    break;
                }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    EXPECT_TRUE(received);
    const auto retained_almanac = block->get_gps_almanac_map();
    auto gps = std::make_shared<Gps_Ephemeris>();
    gps->PRN = 1;
    auto galileo = std::make_shared<Galileo_Ephemeris>();
    galileo->PRN = 1;
    galileo->nav_message_type = Galileo_Nav_Message_Type::INAV;
    auto galileo_almanac = std::make_shared<Galileo_Almanac>();
    galileo_almanac->PRN = 1;
    auto beidou = std::make_shared<Beidou_Dnav_Ephemeris>();
    beidou->PRN = 10;
    auto beidou_almanac = std::make_shared<Beidou_Dnav_Almanac>();
    beidou_almanac->PRN = 10;
    block->_post(pmt::mp("telemetry"), pmt::make_any(gps));
    block->_post(pmt::mp("telemetry"), pmt::make_any(galileo));
    block->_post(pmt::mp("telemetry"), pmt::make_any(galileo_almanac));
    block->_post(pmt::mp("telemetry"), pmt::make_any(beidou));
    block->_post(pmt::mp("telemetry"), pmt::make_any(beidou_almanac));
    const auto navigation_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (block->get_beidou_dnav_almanac_map().empty() && std::chrono::steady_clock::now() < navigation_deadline)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    EXPECT_EQ(1U, block->get_gps_ephemeris_map().size());
    EXPECT_EQ(1U, block->get_galileo_ephemeris_map().size());
    EXPECT_EQ(1U, block->get_galileo_almanac_map().size());
    EXPECT_EQ(1U, block->get_beidou_dnav_ephemeris_map().size());
    EXPECT_EQ(1U, block->get_beidou_dnav_almanac_map().size());

    // Clear must be immediately visible to readers. The first subsequent
    // message must also clear the worker's maps before publishing new data.
    block->clear_ephemeris();
    EXPECT_TRUE(block->get_gps_almanac_map().empty());
    EXPECT_TRUE(block->get_gps_ephemeris_map().empty());
    EXPECT_TRUE(block->get_galileo_ephemeris_map().empty());
    EXPECT_TRUE(block->get_galileo_almanac_map().empty());
    EXPECT_TRUE(block->get_beidou_dnav_ephemeris_map().empty());
    EXPECT_TRUE(block->get_beidou_dnav_almanac_map().empty());
    auto replacement = std::make_shared<Gps_Almanac>(*sentinel);
    replacement->PRN = 2;
    block->_post(pmt::mp("telemetry"), pmt::make_any(replacement));
    const auto replacement_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (block->get_gps_almanac_map().count(2) == 0 && std::chrono::steady_clock::now() < replacement_deadline)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    const auto replaced = block->get_gps_almanac_map();
    EXPECT_EQ(1U, replaced.size());
    EXPECT_EQ(1U, replaced.count(2));
    EXPECT_EQ(0U, replaced.count(1));
    EXPECT_EQ(sentinel->toa, retained_almanac.at(1).toa);
    EXPECT_TRUE(block->get_gps_ephemeris_map().empty());
    EXPECT_TRUE(block->get_galileo_ephemeris_map().empty());
    EXPECT_TRUE(block->get_galileo_almanac_map().empty());
    EXPECT_TRUE(block->get_beidou_dnav_ephemeris_map().empty());
    EXPECT_TRUE(block->get_beidou_dnav_almanac_map().empty());

    double longitude;
    double latitude;
    double height;
    double speed;
    double course;
    time_t utc;
    EXPECT_FALSE(block->get_latest_PVT(&longitude, &latitude, &height, &speed, &course, &utc));
    flowgraph->stop();
    flowgraph->wait();
    block->clear_ephemeris();
    EXPECT_TRUE(block->get_gps_almanac_map().empty());
}


TEST_F(SatelliteVisibilityTest, GlonassAlmanacMatchesIcdExample)
{
    // GLONASS ICD 5.1, Appendix A.3.2.3. Published coordinates are inertial
    // kilometres; rotate them to ECEF using the example's sidereal angle.
    const double pi = std::acos(-1.0);
    Glonass_Gnav_Almanac almanac;
    almanac.d_N_4 = 2;
    almanac.d_N_A = 615;
    almanac.d_lambda_n_A = -0.189986229 * pi;
    almanac.d_t_lambda_n_A = 27122.09375;
    almanac.d_Delta_i_n_A = 0.011929512 * pi;
    almanac.d_Delta_T_n_A = -2655.76171875;
    almanac.d_Delta_T_n_A_dot = 0.000549316;
    almanac.d_epsilon_n_A = 0.001482010;
    almanac.d_omega_n_A = 0.440277100 * pi;
    std::array<double, 3> position{};
    ASSERT_TRUE(almanac.satellite_position(33300.0 - almanac.d_t_lambda_n_A, position));
    const double sidereal = 6.02401539573 + 7.292115e-5 * (33300.0 - 10800.0);
    EXPECT_NEAR(10947021.572 * std::cos(sidereal) + 13078978.287 * std::sin(sidereal), position[0], 0.2);
    EXPECT_NEAR(-10947021.572 * std::sin(sidereal) + 13078978.287 * std::cos(sidereal), position[1], 0.2);
    EXPECT_NEAR(18922063.362, position[2], 0.2);
    const double utc_epoch[6] = {2001, 9, 6, 0, 0, 0};
    EXPECT_NEAR(almanac.d_t_lambda_n_A - 10800.0,
        timediff(gpst2utc(glonass_almanac_epoch(almanac)), epoch2time(utc_epoch)), 1.0e-9);
}


TEST_F(SatelliteVisibilityTest, GlonassAlmanacHealthAgeAndMissingDate)
{
    Glonass_Gnav_Almanac almanac;
    almanac.PRN = 1;
    almanac.d_N_4 = 8;
    almanac.d_N_A = 1;
    almanac.d_t_lambda_n_A = 10000.0;
    almanac.d_C_n = true;
    pvt->glonass_almanac[1] = almanac;
    const auto epoch = glonass_almanac_epoch(almanac);
    std::vector<std::pair<int, Gnss_Satellite>> excluded;
    const arma::vec receiver{6378137.0, 0.0, 0.0};
    auto visible = compute_visible_satellites(pvt, epoch, receiver, 0.0, &excluded, 259200.0);
    ASSERT_EQ(1U, visible.size());
    EXPECT_EQ("Glonass", visible.front().second.get_system());
    EXPECT_TRUE(excluded.empty());
    pvt->glonass_almanac[1].d_C_n = false;
    EXPECT_TRUE(compute_visible_satellites(pvt, epoch, receiver, 0.0, &excluded, 259200.0).empty());
    EXPECT_EQ(1U, excluded.size());
    pvt->glonass_almanac[1].d_C_n = true;
    pvt->glonass_almanac[1].d_l_n = true;
    excluded.clear();
    EXPECT_TRUE(compute_visible_satellites(pvt, epoch, receiver, 0.0, &excluded, 259200.0).empty());
    EXPECT_EQ(1U, excluded.size());
    EXPECT_EQ(0U, ClassifiedCount(timeadd(epoch, 604800.0)));
    EXPECT_EQ(1U, ClassifiedCount(timeadd(epoch, 86400.0)));  // across the four-year boundary
    pvt->glonass_almanac[1].d_N_A = 0;
    EXPECT_EQ(0U, ClassifiedCount(epoch));
    pvt->glonass_almanac[1].d_N_A = 1;
    pvt->glonass_almanac[1].d_epsilon_n_A = 1.0;
    EXPECT_EQ(0U, ClassifiedCount(epoch));
}


TEST_F(SatelliteVisibilityTest, GlonassSearchCombinesSlotsOnTheSameFrequency)
{
    Glonass_Gnav_Ephemeris ephemeris;
    ephemeris.PRN = ephemeris.i_satellite_slot_number = 1;
    ephemeris.d_yr = 2024;
    ephemeris.d_N_T = 1;
    ephemeris.d_t_b = ephemeris.d_t_k = 10800.0;
    ephemeris.d_Xn = -25500.0;
    ephemeris.d_VZn = 3.9;
    pvt->glonass_ephemeris[1] = ephemeris;
    const auto epoch = eph_to_rtklib(ephemeris, pvt->glo_utc).toe;
    int week = 0;
    fix.RX_time = time2gpst(epoch, &week);
    fix.week = week;
    SatelliteVisibility visibility(configuration);
    const Gnss_Satellite representative("Glonass", 1);
    const Gnss_Satellite partner("Glonass", 5);
    auto update = [&]() {
        for (int tick = 0; tick < 20; ++tick)
            {
                visibility.Tick(pvt, fix);
            }
    };

    // Slot 1 is below the horizon, but missing data for slot 5 must leave
    // their shared frequency searchable as unknown.
    update();
    EXPECT_TRUE(visibility.IsExcluded(representative));
    EXPECT_FALSE(visibility.IsSearchExcluded(representative));
    EXPECT_FALSE(visibility.IsSearchVisible(representative));

    ephemeris.PRN = ephemeris.i_satellite_slot_number = 5;
    ephemeris.d_Xn = 25500.0;
    pvt->glonass_ephemeris[5] = ephemeris;
    update();
    EXPECT_TRUE(visibility.IsExcluded(representative));
    EXPECT_TRUE(visibility.IsVisible(partner));
    for (const auto& satellite : {representative, partner})
        {
            EXPECT_TRUE(visibility.IsSearchVisible(satellite));
            EXPECT_FALSE(visibility.IsSearchExcluded(satellite));
        }

    // A visible slot on another frequency cannot keep this one eligible.
    ephemeris.PRN = ephemeris.i_satellite_slot_number = 2;
    pvt->glonass_ephemeris[2] = ephemeris;
    pvt->glonass_ephemeris[5].d_B_n = 4;
    update();
    EXPECT_TRUE(visibility.IsVisible(Gnss_Satellite("Glonass", 2)));
    for (const auto& satellite : {representative, partner})
        {
            EXPECT_FALSE(visibility.IsSearchVisible(satellite));
            EXPECT_TRUE(visibility.IsSearchExcluded(satellite));
        }

    pvt->glonass_ephemeris.erase(5);
    update();
    EXPECT_FALSE(visibility.IsSearchExcluded(representative));
    EXPECT_FALSE(visibility.IsSearchVisible(representative));

    fix.RX_time += MAXDTOE_GLO + 1.0;
    update();
    EXPECT_FALSE(visibility.IsExcluded(representative));
    EXPECT_FALSE(visibility.IsSearchExcluded(representative));
    EXPECT_FALSE(visibility.IsSearchVisible(representative));
}


TEST_F(SatelliteVisibilityTest, GlonassEphemerisPrecedesAlmanacAndExpires)
{
    Glonass_Gnav_Ephemeris ephemeris;
    ephemeris.PRN = ephemeris.i_satellite_slot_number = 1;
    ephemeris.d_yr = 2024;
    ephemeris.d_N_T = 1;
    ephemeris.d_t_b = ephemeris.d_t_k = 10800.0;
    ephemeris.d_Xn = -25500.0;  // below the horizon
    ephemeris.d_VZn = 3.9;
    pvt->glonass_ephemeris[1] = ephemeris;
    Glonass_Gnav_Almanac almanac;
    almanac.PRN = 1;
    almanac.d_N_4 = 8;
    almanac.d_N_A = 1;
    almanac.d_t_lambda_n_A = 10800.0;
    almanac.d_C_n = true;  // directly above the receiver at this ascending node
    pvt->glonass_almanac[1] = almanac;
    const auto epoch = glonass_almanac_epoch(almanac);
    const arma::vec receiver{6378137.0, 0.0, 0.0};
    std::vector<std::pair<int, Gnss_Satellite>> excluded;
    double expiry = 0.0;
    EXPECT_TRUE(compute_visible_satellites(pvt, epoch, receiver, 0.0, &excluded, 259200.0, &expiry).empty());
    ASSERT_EQ(1U, excluded.size());
    EXPECT_NEAR(MAXDTOE_GLO, expiry, 1.0e-6);
    excluded.clear();
    EXPECT_EQ(1U, compute_visible_satellites(pvt, timeadd(epoch, MAXDTOE_GLO + 1.0), receiver, 0.0, &excluded, 259200.0).size());
    EXPECT_TRUE(excluded.empty());
    pvt->glonass_almanac.clear();
    pvt->glonass_ephemeris[1].d_Xn = 25500.0;
    pvt->glonass_ephemeris[1].d_B_n = 4;
    EXPECT_TRUE(compute_visible_satellites(pvt, epoch, receiver, 0.0).empty());
    EXPECT_EQ(1U, compute_visible_satellites(pvt, epoch, receiver, 0.0, nullptr, 259200.0, nullptr, nullptr, false).size());
    pvt->glonass_ephemeris[1].d_l3rd_n = true;
    EXPECT_TRUE(compute_visible_satellites(pvt, epoch, receiver, 0.0, nullptr, 259200.0, nullptr, nullptr, false).empty());
    EXPECT_EQ(0U, ClassifiedCount(timeadd(epoch, 86400.0)));
}


TEST_F(SatelliteVisibilityTest, QzssLnavCnavAlmanacAndAlias)
{
    SetConstellationData(static_cast<int>(fix.RX_time));
    auto lnav = pvt->gps_eph.at(1);
    auto almanac = pvt->gps_alm.at(2);
    pvt->gps_eph.clear();
    pvt->gps_alm.clear();
    pvt->gal_eph.clear();
    pvt->gal_alm.clear();
    pvt->bds_eph.clear();
    pvt->bds_alm.clear();
    lnav.PRN = 196;
    lnav.sqrtA = std::sqrt(42164000.0);
    pvt->gps_eph[196] = lnav;
    almanac.PRN = 194;
    almanac.sqrtA = lnav.sqrtA;
    almanac.set_system('J');
    pvt->gps_alm[194] = almanac;
    Gps_CNAV_Ephemeris cnav;
    cnav.PRN = 195;
    cnav.WN = fix.week;
    cnav.toe1 = cnav.toe2 = cnav.toc = cnav.tow = static_cast<int>(fix.RX_time);
    cnav.sqrtA = lnav.sqrtA;
    pvt->gps_cnav_ephemeris[195] = cnav;
    configuration->set_property("GNSS-SDR.search_elevation_mask", "-90");
    SatelliteVisibility visibility(configuration);
    EXPECT_TRUE(visibility.Tick(pvt, fix));
    EXPECT_TRUE(visibility.IsVisible(Gnss_Satellite("QZSS", 194)));
    EXPECT_TRUE(visibility.IsVisible(Gnss_Satellite("QZSS", 195)));
    EXPECT_TRUE(visibility.IsVisible(Gnss_Satellite("QZSS", 196)));
    EXPECT_TRUE(visibility.IsVisible(Gnss_Satellite("QZSS", 203)));  // alias of 196
    EXPECT_TRUE(visibility.IsSearchVisible(Gnss_Satellite("QZSS", 203)));
    EXPECT_FALSE(visibility.IsSearchExcluded(Gnss_Satellite("QZSS", 203)));
    EXPECT_EQ(3U, ClassifiedCount(gpst2time(fix.week, fix.RX_time)));
    EXPECT_EQ(0U, ClassifiedCount(gpst2time(fix.week + 1, fix.RX_time)));
    pvt->gps_eph[196].SV_health = 1;
    for (int tick = 0; tick < 20; ++tick)
        {
            visibility.Tick(pvt, fix);
        }
    EXPECT_TRUE(visibility.IsExcluded(Gnss_Satellite("QZSS", 203)));
    EXPECT_TRUE(visibility.IsSearchExcluded(Gnss_Satellite("QZSS", 203)));
    EXPECT_FALSE(visibility.IsSearchVisible(Gnss_Satellite("QZSS", 203)));
}
