/*!
 * \file nmea_printer_test.cc
 * \brief Implements Unit Tests for the Nmea_Printer class.
 * \author Carles Fernandez-Prades, 2017. cfernandez(at)cttc.es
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


#include "gnss_obs_codes.h"
#include "gnss_synchro.h"
#include "in_memory_configuration.h"
#include "nmea_printer.h"
#include "pvt_conf.h"
#include "rtklib_rtkcmn.h"
#include "rtklib_rtkpos.h"
#include "rtklib_solution.h"
#include "rtklib_solver.h"
#include "sbas_raw_message.h"
#include "sensor_data/sensor_data_aggregator.h"
#include "sensor_data/sensor_data_source_configuration.h"
#include "signal_enabled_flags.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>


class NmeaPrinterTest : public ::testing::Test
{
protected:
    NmeaPrinterTest()
    {
        this->conf();
    }
    ~NmeaPrinterTest() = default;
    void conf();
    rtk_t rtk;
};

void NmeaPrinterTest::conf()
{
    snrmask_t snrmask = {{}, {{}, {}}};
    int positioning_mode = 0;  // Single
    int number_of_frequencies = 1;
    double elevation_mask = 5;
    int navigation_system = 1;  // GPS
    int integer_ambiguity_resolution_gps = 0;
    int integer_ambiguity_resolution_glo = 0;
    int integer_ambiguity_resolution_bds = 0;
    int outage_reset_ambiguity = 5;
    int min_lock_to_fix_ambiguity = 0;
    int iono_model = 0;
    int trop_model = 0;
    int dynamics_model = 0;
    int earth_tide = 0;
    int number_filter_iter = 1;
    double code_phase_error_ratio_l1 = 100.0;
    double code_phase_error_ratio_l2 = 100.0;
    double code_phase_error_ratio_l5 = 100.0;
    double carrier_phase_error_factor_a = 0.003;
    double carrier_phase_error_factor_b = 0.003;
    double bias_0 = 30.0;
    double iono_0 = 0.03;
    double trop_0 = 0.3;
    double sigma_bias = 1e-4;
    double sigma_iono = 1e-3;
    double sigma_trop = 1e-4;
    double sigma_acch = 1e-1;
    double sigma_accv = 1e-2;
    double sigma_pos = 0.0;
    double min_ratio_to_fix_ambiguity = 3.0;
    double min_elevation_to_fix_ambiguity = 0.0;
    double slip_threshold = 0.05;
    double threshold_reject_innovation = 30.0;
    double threshold_reject_gdop = 30.0;
    int sat_PCV = 0;
    int rec_PCV = 0;
    int phwindup = 0;
    int reject_GPS_IIA = 0;
    int raim_fde = 0;

    prcopt_t rtklib_configuration_options = {
        positioning_mode,                                                                  /* positioning mode (PMODE_XXX) see src/algorithms/libs/rtklib/rtklib.h */
        0,                                                                                 /* solution type (0:forward,1:backward,2:combined) */
        number_of_frequencies,                                                             /* number of frequencies (1:L1, 2:L1+L2, 3:L1+L2+L5)*/
        navigation_system,                                                                 /* navigation system  */
        elevation_mask * D2R,                                                              /* elevation mask angle (degrees) */
        snrmask,                                                                           /* snrmask_t snrmask    SNR mask */
        0,                                                                                 /* satellite ephemeris/clock (EPHOPT_XXX) */
        integer_ambiguity_resolution_gps,                                                  /* AR mode (0:off,1:continuous,2:instantaneous,3:fix and hold,4:ppp-ar) */
        integer_ambiguity_resolution_glo,                                                  /* GLONASS AR mode (0:off,1:on,2:auto cal,3:ext cal) */
        integer_ambiguity_resolution_bds,                                                  /* BeiDou AR mode (0:off,1:on) */
        outage_reset_ambiguity,                                                            /* obs outage count to reset bias */
        min_lock_to_fix_ambiguity,                                                         /* min lock count to fix ambiguity */
        10,                                                                                /* min fix count to hold ambiguity */
        1,                                                                                 /* max iteration to resolve ambiguity */
        iono_model,                                                                        /* ionosphere option (IONOOPT_XXX) */
        trop_model,                                                                        /* troposphere option (TROPOPT_XXX) */
        dynamics_model,                                                                    /* dynamics model (0:none, 1:velocity, 2:accel) */
        earth_tide,                                                                        /* earth tide correction (0:off,1:solid,2:solid+otl+pole) */
        number_filter_iter,                                                                /* number of filter iteration */
        0,                                                                                 /* code smoothing window size (0:none) */
        0,                                                                                 /* interpolate reference obs (for post mission) */
        0,                                                                                 /* sbssat_t sbssat  SBAS correction options */
        0,                                                                                 /* sbsion_t sbsion[MAXBAND+1] SBAS satellite selection (0:all) */
        0,                                                                                 /* rover position for fixed mode */
        0,                                                                                 /* base position for relative mode */
                                                                                           /*    0:pos in prcopt,  1:average of single pos, */
                                                                                           /*    2:read from file, 3:rinex header, 4:rtcm pos */
        {code_phase_error_ratio_l1, code_phase_error_ratio_l2, code_phase_error_ratio_l5}, /* eratio[NFREQ] code/phase error ratio */
        {100.0, carrier_phase_error_factor_a, carrier_phase_error_factor_b, 0.0, 1.0},     /* err[5]:  measurement error factor [0]:reserved, [1-3]:error factor a/b/c of phase (m) , [4]:doppler frequency (hz) */
        {bias_0, iono_0, trop_0},                                                          /* std[3]: initial-state std [0]bias,[1]iono [2]trop*/
        {sigma_bias, sigma_iono, sigma_trop, sigma_acch, sigma_accv, sigma_pos},           /* prn[6] process-noise std */
        5e-12,                                                                             /* sclkstab: satellite clock stability (sec/sec) */
        {min_ratio_to_fix_ambiguity, 0.9999, 0.25, 0.1, 0.05, 0.0, 0.0, 0.0},              /* thresar[8]: AR validation threshold */
        min_elevation_to_fix_ambiguity,                                                    /* elevation mask of AR for rising satellite (deg) */
        0.0,                                                                               /* elevation mask to hold ambiguity (deg) */
        slip_threshold,                                                                    /* slip threshold of geometry-free phase (m) */
        0.0,                                                                               /* slip threshold of doppler (m/s) (0:disabled) */
        30.0,                                                                              /* max difference of time (sec) */
        {threshold_reject_innovation, threshold_reject_innovation},                        /* reject threshold of innovation {phase, code} (m) */
        threshold_reject_gdop,                                                             /* reject threshold of gdop */
        {},                                                                                /* double baseline[2] baseline length constraint {const,sigma} (m) */
        {},                                                                                /* double ru[3]  rover position for fixed mode {x,y,z} (ecef) (m) */
        {},                                                                                /* double rb[3]  base position for relative mode {x,y,z} (ecef) (m) */
        {"", ""},                                                                          /* char anttype[2][MAXANT]  antenna types {rover,base}  */
        {{}, {}},                                                                          /* double antdel[2][3]   antenna delta {{rov_e,rov_n,rov_u},{ref_e,ref_n,ref_u}} */
        {},                                                                                /* pcv_t pcvr[2]   receiver antenna parameters {rov,base} */
        {},                                                                                /* unsigned char exsats[MAXSAT]  excluded satellites (1:excluded, 2:included) */
        0,                                                                                 /* max averaging epoches */
        0,                                                                                 /* initialize by restart */
        1,                                                                                 /* output single by dgps/float/fix/ppp outage */
        {"", ""},                                                                          /* char rnxopt[2][256]   rinex options {rover,base} */
        {sat_PCV, rec_PCV, phwindup, reject_GPS_IIA, raim_fde},                            /*  posopt[6] positioning options [0]: satellite and receiver antenna PCV model; [1]: interpolate antenna parameters; [2]: apply phase wind-up correction for PPP modes; [3]: exclude measurements of GPS Block IIA satellites satellite [4]: RAIM FDE (fault detection and exclusion) [5]: handle day-boundary clock jump */
        0,                                                                                 /* solution sync mode (0:off,1:on) */
        {{}, {}},                                                                          /*  odisp[2][6*11] ocean tide loading parameters {rov,base} */
        {{}, {{}, {}}, {{}, {}}, {}, {}},                                                  /*  exterr_t exterr   extended receiver error model */
        0,                                                                                 /* disable L2-AR */
        {},                                                                                /* char pppopt[256]   ppp option   "-GAP_RESION="  default gap to reset iono parameters (ep) */
        true,                                                                              /* enable Bancroft initialization for the first iteration of the PVT computation, useful in some geometries */
        false,                                                                             /* estimate QZS-GPS inter-system bias */
        0, 0, 0, 0, 0.0, 0.0                                                               /* demo5 AR management options: arfilter, minfixsats, minholdsats, mindropsats, varholdamb, armaxposvar (all off) */
    };

    rtkinit(&rtk, &rtklib_configuration_options);
}

std::string PrintGsv(const sol_t& sol, const std::array<ssat_t, MAXSAT>& ssat)
{
    return outnmea_gsv(&sol, ssat.data());
}


TEST_F(NmeaPrinterTest, GsvUsesStrongestNonL1SnrAndMatchingSignalId)
{
    sol_t sol = sol_t();
    std::array<ssat_t, MAXSAT> ssat{{}};
    const int galileo_sat = satno(SYS_GAL, 1);
    ASSERT_GT(galileo_sat, 0);

    sol.stat = SOLQ_FIX;
    ssat[galileo_sat - 1].vs = 1;
    ssat[galileo_sat - 1].azel[0] = 3.514475;
    ssat[galileo_sat - 1].azel[1] = 0.644151;
    ssat[galileo_sat - 1].snr[0] = 0;
    ssat[galileo_sat - 1].code[0] = CODE_NONE;
    ssat[galileo_sat - 1].snr[2] = 220;
    ssat[galileo_sat - 1].code[2] = CODE_L7X;

    EXPECT_EQ(PrintGsv(sol, ssat), "$GAGSV,1,1,01,01,37,201,55,,,,,,,,,,,,,2*41\r\n");
}


TEST_F(NmeaPrinterTest, GsvSplitsSatellitesBySelectedSignalId)
{
    sol_t sol = sol_t();
    std::array<ssat_t, MAXSAT> ssat{{}};
    const int gps_l1_sat = satno(SYS_GPS, 1);
    const int gps_l5_sat = satno(SYS_GPS, 2);
    ASSERT_GT(gps_l1_sat, 0);
    ASSERT_GT(gps_l5_sat, 0);

    sol.stat = SOLQ_FIX;
    ssat[gps_l1_sat - 1].vs = 1;
    ssat[gps_l1_sat - 1].azel[0] = 3.514475;
    ssat[gps_l1_sat - 1].azel[1] = 0.644151;
    ssat[gps_l1_sat - 1].snr[0] = 204;
    ssat[gps_l1_sat - 1].code[0] = CODE_L1C;

    ssat[gps_l5_sat - 1].vs = 1;
    ssat[gps_l5_sat - 1].azel[0] = 2.968734;
    ssat[gps_l5_sat - 1].azel[1] = 0.950019;
    ssat[gps_l5_sat - 1].snr[0] = 0;
    ssat[gps_l5_sat - 1].code[0] = CODE_NONE;
    ssat[gps_l5_sat - 1].snr[2] = 220;
    ssat[gps_l5_sat - 1].code[2] = CODE_L5X;

    EXPECT_EQ(PrintGsv(sol, ssat),
        "$GPGSV,1,1,01,01,37,201,51,,,,,,,,,,,,,1*57\r\n"
        "$GPGSV,1,1,01,02,54,170,55,,,,,,,,,,,,,7*56\r\n");
}


TEST_F(NmeaPrinterTest, GsvReportsGpsL2AndL5Snr)
{
    sol_t sol = sol_t();
    std::array<ssat_t, MAXSAT> ssat{{}};
    const int gps_l2_sat = satno(SYS_GPS, 1);
    const int gps_l5_sat = satno(SYS_GPS, 2);
    ASSERT_GT(gps_l2_sat, 0);
    ASSERT_GT(gps_l5_sat, 0);

    sol.stat = SOLQ_FIX;
    ssat[gps_l2_sat - 1].vs = 1;
    ssat[gps_l2_sat - 1].azel[0] = 3.514475;
    ssat[gps_l2_sat - 1].azel[1] = 0.644151;
    ssat[gps_l2_sat - 1].snr[1] = 180;
    ssat[gps_l2_sat - 1].code[1] = CODE_L2S;

    ssat[gps_l5_sat - 1].vs = 1;
    ssat[gps_l5_sat - 1].azel[0] = 2.968734;
    ssat[gps_l5_sat - 1].azel[1] = 0.950019;
    ssat[gps_l5_sat - 1].snr[2] = 220;
    ssat[gps_l5_sat - 1].code[2] = CODE_L5X;

    EXPECT_EQ(PrintGsv(sol, ssat),
        "$GPGSV,1,1,01,01,37,201,45,,,,,,,,,,,,,5*56\r\n"
        "$GPGSV,1,1,01,02,54,170,55,,,,,,,,,,,,,7*56\r\n");
}


TEST_F(NmeaPrinterTest, GsvReportsSatellitesExcludedFromTheFix)
{
    sol_t sol = sol_t();
    sol.stat = SOLQ_SINGLE;
    std::array<ssat_t, MAXSAT> ssat{{}};
    const auto set_gps = [&](int prn, double az, double el, unsigned char snr, int reason) {
        const int sat = satno(SYS_GPS, prn);
        ASSERT_GT(sat, 0);
        auto& status = ssat[sat - 1];
        status.vs = reason == EXCL_NONE;
        status.excl = static_cast<unsigned char>(reason);
        status.azel[0] = az * D2R;
        status.azel[1] = el * D2R;
        status.snr[0] = static_cast<unsigned char>(snr * 4);
        status.code[0] = CODE_L1C;
    };

    set_gps(1, 201.0, 37.0, 51, EXCL_NONE);
    set_gps(2, 170.0, 5.0, 42, EXCL_ELEV);
    set_gps(3, 84.0, 44.0, 46, EXCL_RAIM);
    set_gps(4, 256.0, -2.0, 36, EXCL_ELEV);
    set_gps(5, 0.0, 0.0, 40, EXCL_NOPOS);
    set_gps(6, std::numeric_limits<double>::quiet_NaN(), 25.0, 38, EXCL_NOPOS);
    set_gps(7, 84.0, std::numeric_limits<double>::infinity(), 38, EXCL_ELEV);

    EXPECT_EQ(PrintGsv(sol, ssat), "$GPGSV,1,1,03,01,37,201,51,02,05,170,42,03,44,084,46,,,,,1*5F\r\n");

    std::array<unsigned char, 1024> buff{{}};
    outnmea_gsa(buff.data(), &sol, ssat.data());
    EXPECT_EQ(std::string(reinterpret_cast<const char*>(buff.data())), "$GPGSA,A,3,01,,,,,,,,,,,,0.0,0.0,0.0,1*2E\r\n");

    sol.stat = SOLQ_NONE;
    EXPECT_EQ(PrintGsv(sol, ssat), "$GPGSV,1,1,0,,,,,,,,,,,,,,,,*49\r\n");
}


TEST_F(NmeaPrinterTest, GsvPaginatesMoreThanTwelveGpsSatellites)
{
    sol_t sol = sol_t();
    sol.stat = SOLQ_SINGLE;
    std::array<ssat_t, MAXSAT> ssat{{}};
    for (int prn = 1; prn <= 13; ++prn)
        {
            const int sat = satno(SYS_GPS, prn);
            ASSERT_GT(sat, 0);
            auto& status = ssat[sat - 1];
            status.vs = 1;
            status.azel[0] = prn * 10.0 * D2R;
            status.azel[1] = 29.0 * D2R;
            status.snr[0] = 180;
            status.code[0] = CODE_L1C;
        }

    EXPECT_EQ(PrintGsv(sol, ssat),
        "$GPGSV,4,1,13,01,29,010,45,02,29,020,45,03,29,030,45,04,29,040,45,1*63\r\n"
        "$GPGSV,4,2,13,05,29,050,45,06,29,060,45,07,29,070,45,08,29,080,45,1*60\r\n"
        "$GPGSV,4,3,13,09,29,090,45,10,29,100,45,11,29,110,45,12,29,120,45,1*61\r\n"
        "$GPGSV,4,4,13,13,29,130,45,,,,,,,,,,,,,1*5C\r\n");
}


TEST_F(NmeaPrinterTest, GsvIncludesLastSbasSatellite)
{
    sol_t sol = sol_t();
    sol.stat = SOLQ_SINGLE;
    std::array<ssat_t, MAXSAT> ssat{{}};
    const int sat = satno(SYS_SBS, MAXPRNSBS);
    ASSERT_GT(sat, 0);
    auto& status = ssat[sat - 1];
    status.vs = 1;
    status.azel[0] = 201.0 * D2R;
    status.azel[1] = 37.0 * D2R;
    status.snr[0] = 204;
    status.code[0] = CODE_L1C;

    // The last SBAS satellite (PRN 142) is GPGSV ID 55.
    EXPECT_EQ(PrintGsv(sol, ssat), "$GPGSV,1,1,01,55,37,201,51,,,,,,,,,,,,,1*56\r\n");
}


TEST_F(NmeaPrinterTest, GsvReportsAllPagesInMultiSystemSolution)
{
    sol_t sol = sol_t();
    sol.stat = SOLQ_SINGLE;
    std::array<ssat_t, MAXSAT> ssat{{}};
    for (const int sys : {SYS_GPS, SYS_GLO, SYS_GAL, SYS_BDS})
        {
            for (int prn = 1; prn <= 16; ++prn)
                {
                    const int sat = satno(sys, prn);
                    ASSERT_GT(sat, 0);
                    auto& status = ssat[sat - 1];
                    status.vs = prn == 1;
                    status.azel[0] = 0.0;
                    status.azel[1] = 37.0 * D2R;
                    status.snr[0] = 204;
                    status.code[0] = CODE_L1C;
                }
        }

    const std::string gsv = PrintGsv(sol, ssat);
    EXPECT_GT(gsv.size(), 1024U);
    EXPECT_EQ(std::count(gsv.begin(), gsv.end(), '\n'), 16);
    EXPECT_NE(gsv.find("$BDGSV,4,4,16,13,37,000,51"), std::string::npos);

    solopt_t opt = solopt_t();
    opt.posf = SOLF_NMEA;
    std::array<unsigned char, MAXSOLMSG> buff{{}};
    const int n = outsolexs(buff.data(), &sol, ssat.data(), &opt);
    const std::string output(reinterpret_cast<const char*>(buff.data()), n);
    EXPECT_EQ(output.find("$GPGSA"), 0U);
    ASSERT_GT(output.size(), gsv.size());
    EXPECT_EQ(output.substr(output.size() - gsv.size()), gsv);
}


TEST_F(NmeaPrinterTest, GsvKeepsAzimuthBelow360)
{
    sol_t sol = sol_t();
    sol.stat = SOLQ_SINGLE;
    std::array<ssat_t, MAXSAT> ssat{{}};
    const auto set_gps = [&](int prn, double az) {
        const int sat = satno(SYS_GPS, prn);
        ASSERT_GT(sat, 0);
        auto& status = ssat[sat - 1];
        status.vs = 1;
        status.azel[0] = az * D2R;
        status.azel[1] = 37.0 * D2R;
        status.snr[0] = 204;
        status.code[0] = CODE_L1C;
    };

    set_gps(1, 359.4);
    set_gps(2, 359.6);
    set_gps(3, -0.4);
    set_gps(4, -0.6);

    // An azimuth that rounds to 360 degrees is reported as 000.
    EXPECT_EQ(PrintGsv(sol, ssat), "$GPGSV,1,1,04,01,37,359,51,02,37,000,51,03,37,000,51,04,37,359,51,1*64\r\n");
}


TEST_F(NmeaPrinterTest, GsvLimitsEachSignalToNineSentences)
{
    sol_t sol = sol_t();
    sol.stat = SOLQ_SINGLE;
    std::array<ssat_t, MAXSAT> ssat{{}};
    const auto set_sat = [&](int sys, int prn, bool used) {
        const int sat = satno(sys, prn);
        ASSERT_GT(sat, 0);
        auto& status = ssat[sat - 1];
        status.vs = used;
        status.azel[0] = 201.0 * D2R;
        status.azel[1] = 37.0 * D2R;
        status.snr[0] = 204;
        status.code[0] = CODE_L1C;
    };

    // GPGSV also carries SBAS, so these 40 satellites share signal ID 1.
    for (int prn = MINPRNGPS; prn <= MAXPRNGPS; ++prn)
        {
            set_sat(SYS_GPS, prn, false);
        }
    const int used_sbas_prn = MINPRNSBS + 7;
    for (int prn = MINPRNSBS; prn <= used_sbas_prn; ++prn)
        {
            set_sat(SYS_SBS, prn, prn == used_sbas_prn);
        }

    const std::string gsv = PrintGsv(sol, ssat);
    EXPECT_EQ(std::count(gsv.begin(), gsv.end(), '\n'), 9);
    EXPECT_EQ(gsv.find("$GPGSV,9,1,36,01,37,201,51,02,37,201,51,03,37,201,51,04,37,201,51,1*6D\r\n"), 0U);
    // The satellite used in the fix (PRN 127, ID 40) takes the place of an
    // unused one (PRN 123, ID 36).
    const std::string last_sentence("$GPGSV,9,9,36,33,37,201,51,34,37,201,51,35,37,201,51,40,37,201,51,1*64\r\n");
    ASSERT_GT(gsv.size(), last_sentence.size());
    EXPECT_EQ(gsv.substr(gsv.size() - last_sentence.size()), last_sentence);

    // A prediction must not displace a tracked satellite from the last page.
    ssat[0].snr[0] = 0;
    const std::string tracked = PrintGsv(sol, ssat);
    EXPECT_EQ(tracked.find("$GPGSV,9,1,36,02,37,201,51"), 0U);
    EXPECT_NE(tracked.find(",36,37,201,51,40,37,201,51,"), std::string::npos);
}


TEST_F(NmeaPrinterTest, GsvUsesTheCurrentFixForSatellitesWithoutObservations)
{
    const Nmea_Printer printer("", false, false, "");
    Pvt_Conf conf;
    const auto solver = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", GPS_1C, false, false);
    auto& sol = solver->pvt_sol;
    sol.stat = SOLQ_SINGLE;
    sol.time = gpst2time(2200, 0.0);
    sol.rr[0] = RE_WGS84;

    // At the start of the week the satellite is 30 degrees east of the
    // receiver. The almanac puts it to the west at the same epoch.
    auto& eph = solver->gps_ephemeris_map[3];
    eph.PRN = 3;
    eph.WN = 2200;
    eph.sqrtA = std::sqrt(26560000.0);
    eph.OMEGA_0 = GNSS_PI / 6.0;
    auto& alm = solver->gps_almanac_map[3];
    alm.PRN = 3;
    alm.WNa = 2200 % 256;
    alm.sqrtA = eph.sqrtA;
    alm.OMEGA_0 = -1.0 / 6.0;

    const std::string gsa = printer.get_GPGSA(solver.get());
    EXPECT_EQ(printer.get_GPGSV(solver.get()), "$GPGSV,1,1,01,03,51,090,,,,,,,,,,,,,,1*5B\r\n");
    EXPECT_EQ(printer.get_GPGSA(solver.get()), gsa);
    EXPECT_DOUBLE_EQ(solver->pvt_ssat[2].azel[1], 0.0);

    eph.WN--;
    EXPECT_EQ(printer.get_GPGSV(solver.get()), "$GPGSV,1,1,01,03,51,270,,,,,,,,,,,,,,1*57\r\n");
    sol.rr[0] = -RE_WGS84;
    EXPECT_TRUE(printer.get_GPGSV(solver.get()).empty());
    sol.rr[0] = RE_WGS84;
    sol.time = gpst2time(2201, 0.0);
    EXPECT_TRUE(printer.get_GPGSV(solver.get()).empty());
}


TEST_F(NmeaPrinterTest, GsvKeepsAFreshGpsOrbitAcrossAnIssueChange)
{
    const Nmea_Printer printer("", false, false, "");
    Pvt_Conf conf;
    const auto solver = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", GPS_1C, false, false);
    auto& sol = solver->pvt_sol;
    sol.stat = SOLQ_SINGLE;
    sol.time = gpst2time(2200, 0.0);
    sol.rr[0] = RE_WGS84;

    Gps_Ephemeris eph{};
    eph.PRN = 3;
    eph.WN = 2200;
    eph.sqrtA = std::sqrt(26560000.0);
    eph.OMEGA_0 = GNSS_PI / 6.0;
    eph.IODE_SF3 = 1;
    solver->store_gps_ephemeris(eph);
    eph.IODE_SF3 = 2;
    eph.sqrtA = 0.0;
    solver->store_gps_ephemeris(eph);

    ASSERT_EQ(solver->gps_previous_ephemeris_map.count(3), 1U);
    EXPECT_EQ(printer.get_GPGSV(solver.get()), "$GPGSV,1,1,01,03,51,090,,,,,,,,,,,,,,1*5B\r\n");
    EXPECT_DOUBLE_EQ(solver->pvt_ssat[2].azel[1], 0.0);
    sol.time = gpst2time(2201, 0.0);
    EXPECT_TRUE(printer.get_GPGSV(solver.get()).empty());
}


TEST_F(NmeaPrinterTest, GsvKeepsAFreshGalileoOrbitAcrossAnIssueChange)
{
    const Nmea_Printer printer("", false, false, "");
    Pvt_Conf conf;
    const auto solver = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", GAL_1B, false, false);
    auto& sol = solver->pvt_sol;
    sol.stat = SOLQ_SINGLE;
    sol.time = gst2time(1176, 0.0);
    sol.rr[0] = RE_WGS84;

    Galileo_Ephemeris eph{};
    eph.PRN = 3;
    eph.WN = 1176;
    eph.nav_message_type = Galileo_Nav_Message_Type::INAV;
    eph.IOD_ephemeris = 1;
    eph.sqrtA = std::sqrt(29600000.0);
    ASSERT_TRUE(solver->store_galileo_ephemeris(eph));
    eph.IOD_ephemeris = 2;
    eph.ecc = 1.0;
    ASSERT_TRUE(solver->store_galileo_ephemeris(eph));
    EXPECT_EQ(printer.get_GPGSV(solver.get()), "$GAGSV,1,1,01,03,90,000,,,,,,,,,,,,,,7*48\r\n");
    sol.time = gst2time(1176, MAXDTOE_GAL + 1.0);
    EXPECT_TRUE(printer.get_GPGSV(solver.get()).empty());
}


TEST_F(NmeaPrinterTest, GsvUsesGalileoReducedCedOnlyDuringItsValidityInterval)
{
    const Nmea_Printer printer("", false, false, "");
    Pvt_Conf conf;
    const auto solver = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", GAL_1B | GAL_E5b, false, false);
    auto& sol = solver->pvt_sol;
    sol.stat = SOLQ_SINGLE;
    sol.rr[0] = RE_WGS84;
    auto& ced = solver->galileo_reduced_ced_map[3];
    ced.PRN = 3;
    ced.WN = 1176;
    ced.TOTRedCED = 0;
    ced.Omega0red = 1.0 / 6.0;
    Gnss_Synchro channel{};
    channel.System = 'E';
    channel.PRN = 3;
    channel.Signal[0] = '7';
    channel.Signal[1] = 'X';
    channel.tracking_component = Gnss_Synchro::TrackingComponent::Pilot;
    channel.CN0_dB_hz = 42.0;

    // The reference epoch is one second into this GST week.
    sol.time = gst2time(1176, 0.0);
    EXPECT_TRUE(printer.get_GPGSV(solver.get(), {channel}).empty());
    sol.time = gst2time(1176, 1.0);
    EXPECT_EQ(printer.get_GPGSV(solver.get(), {channel}), "$GAGSV,1,1,01,03,52,090,42,,,,,,,,,,,,,2*4C\r\n");
    sol.time = gst2time(1176, 601.0);
    EXPECT_TRUE(printer.get_GPGSV(solver.get(), {channel}).empty());
    sol.time = gst2time(1177, 1.0);
    EXPECT_TRUE(printer.get_GPGSV(solver.get(), {channel}).empty());

    // A valid full orbit places the satellite below the horizon.
    sol.time = gst2time(1176, 1.0);
    auto& eph = solver->galileo_ephemeris_map[3];
    eph.PRN = 3;
    eph.WN = 1176;
    eph.sqrtA = std::sqrt(29600000.0);
    eph.OMEGA_0 = GNSS_PI;
    EXPECT_TRUE(printer.get_GPGSV(solver.get(), {channel}).empty());
}


TEST_F(NmeaPrinterTest, GsvIdentifiesBeiDouB1cAndB2aTrackingComponents)
{
    const Nmea_Printer printer("", false, false, "");
    Pvt_Conf conf;
    const auto solver = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", BDS_B1C | BDS_B2A, false, false);
    solver->pvt_sol.stat = SOLQ_SINGLE;
    solver->pvt_sol.time = bdt2gpst(bdt2time(844, 0.0));
    solver->pvt_sol.rr[0] = RE_WGS84;
    auto& eph = solver->beidou_cnav1_ephemeris_map[19];
    eph.PRN = 19;
    eph.WN = 844;
    eph.sat_type = 3;
    eph.A0 = 27906100.0;
    Gnss_Synchro channel{};
    channel.System = 'C';
    channel.PRN = 19;
    channel.Signal[1] = 'D';
    channel.CN0_dB_hz = 42.0;
    for (const auto component : {Gnss_Synchro::TrackingComponent::Data, Gnss_Synchro::TrackingComponent::Pilot})
        {
            channel.tracking_component = component;
            channel.Signal[0] = '1';
            EXPECT_EQ(printer.get_GPGSV(solver.get(), {channel}), "$BDGSV,1,1,01,19,90,000,42,,,,,,,,,,,,,3*41\r\n");
            channel.Signal[0] = '5';
            EXPECT_EQ(printer.get_GPGSV(solver.get(), {channel}), "$BDGSV,1,1,01,19,90,000,42,,,,,,,,,,,,,5*47\r\n");
        }
}


TEST_F(NmeaPrinterTest, GsvUsesFreshSbasGeoEphemeris)
{
    const Nmea_Printer printer("", false, false, "");
    Pvt_Conf conf;
    const auto solver = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", GPS_1C, false, false);
    solver->set_ref_gps_week(2200);

    // MT9 at the start of the GPS week. Place the GEO over longitude zero.
    std::vector<uint8_t> frame(SBAS_L1_MSG_LENGTH_BYTES, 0U);
    frame[0] = SBAS_L1_PREAMBLE_1;
    setbitu(frame.data(), 8, 6, 9);
    setbitu(frame.data(), 39, 30, 527050000);  // 42,164 km in units of 0.08 m
    solver->store_sbas_message(Sbas_Raw_Message(0.0, 136, frame));

    // Supply the observation epoch that timestamps the queued SBAS message.
    std::map<int, Gnss_Synchro> observations;
    for (int prn = 1; prn <= 4; ++prn)
        {
            auto& observation = observations[prn];
            observation.PRN = prn;
            observation.System = 'G';
            observation.Signal[0] = '1';
            observation.Signal[1] = 'C';
            observation.fs = 4000000;
            auto& eph = solver->gps_ephemeris_map[prn];
            eph.PRN = prn;
            eph.WN = 2200;
            eph.sqrtA = std::sqrt(26560000.0);
        }
    InMemoryConfiguration configuration;
    const SensorDataSourceConfiguration sensors(&configuration);
    const SensorDataAggregator aggregator(sensors, {});
    solver->get_PVT(observations, 1.0, aggregator, false);
    ASSERT_TRUE(solver->solution_attempted());

    // Isolate the GEO and use a known receiver position on the equator.
    solver->clear_gps_ephemerides();
    solver->pvt_ssat.fill(ssat_t{});
    auto& sol = solver->pvt_sol;
    sol = sol_t{};
    sol.stat = SOLQ_SINGLE;
    sol.time = gpst2time(2200, 0.0);
    sol.rr[0] = RE_WGS84;
    const std::string gsa = printer.get_GPGSA(solver.get());
    EXPECT_EQ(printer.get_GPGSV(solver.get()), "$GPGSV,1,1,01,49,90,000,,,,,,,,,,,,,,1*51\r\n");
    Gnss_Synchro channel{};
    channel.PRN = 136;
    channel.System = 'S';
    channel.Signal[0] = 'S';
    channel.Signal[1] = '1';
    channel.CN0_dB_hz = 41.0;
    EXPECT_EQ(printer.get_GPGSV(solver.get(), {channel}), "$GPGSV,1,1,01,49,90,000,41,,,,,,,,,,,,,1*54\r\n");
    EXPECT_EQ(printer.get_GPGSA(solver.get()), gsa);
    sol.rr[0] = -RE_WGS84;
    EXPECT_TRUE(printer.get_GPGSV(solver.get()).empty());
    sol.rr[0] = RE_WGS84;
    sol.time = gpst2time(2200, MAXDTOE_SBS + 1.0);
    EXPECT_TRUE(printer.get_GPGSV(solver.get()).empty());
}


TEST_F(NmeaPrinterTest, GsvReportsTheStrongestSignalFilteredBeforeTheFix)
{
    const Nmea_Printer printer("", false, false, "");
    Pvt_Conf conf;
    const auto solver = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", GPS_1C, false, false);
    solver->pvt_sol.stat = SOLQ_SINGLE;
    solver->pvt_sol.time = gpst2time(2200, 0.0);
    solver->pvt_sol.rr[0] = RE_WGS84;
    auto& eph = solver->gps_ephemeris_map[3];
    eph.PRN = 3;
    eph.WN = 2200;
    eph.sqrtA = std::sqrt(26560000.0);
    eph.OMEGA_0 = GNSS_PI / 6.0;
    eph.SV_health = 1;

    Gnss_Synchro l1{};
    l1.System = 'G';
    l1.PRN = 3;
    l1.Signal[0] = '1';
    l1.Signal[1] = 'C';
    l1.CN0_dB_hz = 38.0;
    Gnss_Synchro l2 = l1;
    l2.Signal[0] = '2';
    l2.Signal[1] = 'S';
    l2.CN0_dB_hz = 43.0;
    EXPECT_EQ(printer.get_GPGSV(solver.get(), {l2, l1}), "$GPGSV,1,1,01,03,51,090,43,,,,,,,,,,,,,5*58\r\n");
    EXPECT_EQ(solver->pvt_ssat[2].vs, 0);
    EXPECT_EQ(solver->pvt_ssat[2].snr[0], 0);

    l2.CN0_dB_hz = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(printer.get_GPGSV(solver.get(), {l2, l1}), "$GPGSV,1,1,01,03,51,090,38,,,,,,,,,,,,,1*50\r\n");
    EXPECT_EQ(printer.get_GPGSV(solver.get()), "$GPGSV,1,1,01,03,51,090,,,,,,,,,,,,,,1*5B\r\n");

    // A tie must preserve the signal already selected by the solver.
    solver->pvt_ssat[2].snr[1] = 172;
    solver->pvt_ssat[2].code[1] = CODE_L2S;
    l1.CN0_dB_hz = 43.0;
    EXPECT_EQ(printer.get_GPGSV(solver.get(), {l1}), "$GPGSV,1,1,01,03,51,090,43,,,,,,,,,,,,,5*58\r\n");
    solver->pvt_sol.stat = SOLQ_NONE;
    EXPECT_EQ(printer.get_GPGSV(solver.get(), {l1}), "$GPGSV,1,1,0,,,,,,,,,,,,,,,,*49\r\n");
}


TEST_F(NmeaPrinterTest, GsvKeepsMeasuredAnglesAndSeparatesConstellations)
{
    const Nmea_Printer printer("", false, false, "");
    Pvt_Conf conf;
    const auto solver = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", GPS_1C, false, false);
    solver->pvt_sol.stat = SOLQ_SINGLE;
    solver->pvt_sol.time = gpst2time(2200, 0.0);
    solver->pvt_sol.rr[0] = RE_WGS84;
    auto& gps = solver->gps_almanac_map[3];
    gps.PRN = 3;
    gps.WNa = 2200 % 256;
    gps.sqrtA = std::sqrt(26560000.0);
    auto& gal = solver->galileo_almanac_map[3];
    gal.PRN = 3;
    gal.WNa = (2200 - 1024) % 4;
    gal.sqrtA = std::sqrt(29600000.0);
    auto& status = solver->pvt_ssat[2];
    status.vs = 1;
    status.azel[0] = 201.0 * D2R;
    status.azel[1] = 37.0 * D2R;
    status.snr[0] = 192;
    const std::string measured = "$GPGSV,1,1,01,03,37,201,48,,,,,,,,,,,,,1*5D\r\n";
    EXPECT_EQ(printer.get_GPGSV(solver.get()), measured + "$GAGSV,1,1,01,03,90,000,,,,,,,,,,,,,,7*48\r\n");
    gal.ecc = 1.0;
    EXPECT_EQ(printer.get_GPGSV(solver.get()), measured);
}


TEST_F(NmeaPrinterTest, GsvMatchesQzssL1CbToTheNominalPrn)
{
    const Nmea_Printer printer("", false, false, "");
    Pvt_Conf conf;
    const auto solver = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", QZS_J1, false, false);
    solver->pvt_sol.stat = SOLQ_SINGLE;
    solver->pvt_sol.time = gpst2time(2200, 0.0);
    solver->pvt_sol.rr[0] = RE_WGS84;
    auto& eph = solver->gps_ephemeris_map[196];
    eph.PRN = 196;
    eph.WN = 2200;
    eph.sqrtA = std::sqrt(26560000.0);
    eph.OMEGA_0 = GNSS_PI / 6.0;
    Gnss_Synchro channel{};
    channel.System = 'J';
    channel.PRN = 203;
    channel.Signal[0] = 'J';
    channel.Signal[1] = '1';
    channel.CN0_dB_hz = 43.0;
    EXPECT_EQ(printer.get_GPGSV(solver.get(), {channel}), "$QZGSV,1,1,01,196,51,090,43,,,,,,,,,,,,,1*7D\r\n");
}


TEST_F(NmeaPrinterTest, PrintLine)
{
    std::string filename("nmea_test.nmea");
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    std::shared_ptr<Rtklib_Solver> pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", GPS_1C, false, false);

    boost::posix_time::ptime pt(boost::gregorian::date(1994, boost::date_time::Nov, 19),
        boost::posix_time::hours(22) + boost::posix_time::minutes(54) + boost::posix_time::seconds(46));
    std::time_t tim = (pt - boost::posix_time::ptime(boost::gregorian::date(1970, 1, 1))).total_seconds();
    gtime_t gtime;
    gtime.time = tim;
    gtime.sec = 0.0;

    pvt_solution->pvt_sol.rr[0] = -2282104.0;  // 49.27416667;
    pvt_solution->pvt_sol.rr[1] = -3489369.0;  // -123.18533333;
    pvt_solution->pvt_sol.rr[2] = 4810507.0;   // 0
    pvt_solution->pvt_sol.rr[3] = 0.0;
    pvt_solution->pvt_sol.rr[4] = 0.0;
    pvt_solution->pvt_sol.rr[5] = 0.0;
    pvt_solution->pvt_sol.stat = 1;  // SOLQ_FIX
    pvt_solution->pvt_sol.time = gtime;
    pvt_solution->pvt_ssat[0].vs = 1;
    pvt_solution->pvt_ssat[0].azel[0] = 3.514475;
    pvt_solution->pvt_ssat[0].azel[1] = 0.644151;
    pvt_solution->pvt_ssat[0].vsat[0] = 48;
    pvt_solution->pvt_ssat[0].snr[0] = 204;
    pvt_solution->pvt_ssat[0].fix[0] = 48;
    pvt_solution->pvt_ssat[0].slip[0] = 48;
    pvt_solution->pvt_ssat[0].half[0] = 48;
    pvt_solution->pvt_ssat[96].vs = 1;
    pvt_solution->pvt_ssat[96].azel[0] = 0.808051;
    pvt_solution->pvt_ssat[96].azel[1] = 1.489340;
    pvt_solution->pvt_ssat[96].vsat[0] = 48;
    pvt_solution->pvt_ssat[96].snr[0] = 203;
    pvt_solution->pvt_ssat[96].fix[0] = 48;
    pvt_solution->pvt_ssat[96].slip[0] = 48;
    pvt_solution->pvt_ssat[96].half[0] = 48;
    pvt_solution->pvt_ssat[97].vs = 1;
    pvt_solution->pvt_ssat[97].azel[0] = 2.968734;
    pvt_solution->pvt_ssat[97].azel[1] = 0.950019;
    pvt_solution->pvt_ssat[97].vsat[0] = 48;
    pvt_solution->pvt_ssat[97].snr[0] = 213;
    pvt_solution->pvt_ssat[97].fix[0] = 48;
    pvt_solution->pvt_ssat[97].slip[0] = 48;
    pvt_solution->pvt_ssat[97].half[0] = 48;
    bool flag_nmea_output_file = true;
    ASSERT_NO_THROW({
        std::shared_ptr<Nmea_Printer> nmea_printer = std::make_shared<Nmea_Printer>(filename, flag_nmea_output_file, false, "");
        nmea_printer->Print_Nmea_Line(pvt_solution.get());
    }) << "Failure printing NMEA messages.";

    std::ifstream test_file(filename);
    std::string line;
    std::string GPRMC("$GPRMC");
    std::string GPGSA("$GPGSA");
    std::string GPGSV("$GPGSV");
    std::string QZGSA("$QZGSA");
    std::string QZGSV("$QZGSV");
    if (test_file.is_open())
        {
            while (getline(test_file, line))
                {
                    std::size_t found = line.find(GPRMC);
                    if (found != std::string::npos)
                        {
                            EXPECT_EQ(line, "$GPRMC,225436.00,A,4916.4497617,N,12311.1202744,W,0.00,0.00,191194,0.0,E,D*21\r");
                        }
                    found = line.find(GPGSA);
                    if (found != std::string::npos)
                        {
                            EXPECT_EQ(line, "$GPGSA,A,3,01,,,,,,,,,,,,0.0,0.0,0.0,1*2E\r");
                        }
                    found = line.find(GPGSV);
                    if (found != std::string::npos)
                        {
                            EXPECT_EQ(line, "$GPGSV,1,1,01,01,37,201,51,,,,,,,,,,,,,1*57\r");
                        }
                    found = line.find(QZGSA);
                    if (found != std::string::npos)
                        {
                            EXPECT_EQ(line, "$QZGSA,A,3,194,195,,,,,,,,,,,0.0,0.0,0.0,5*36\r");
                        }
                    found = line.find(QZGSV);
                    if (found != std::string::npos)
                        {
                            EXPECT_EQ(line, "$QZGSV,1,1,02,194,85,046,51,195,54,170,53,,,,,,,,,1*71\r");
                        }
                }
            test_file.close();
        }
    errorlib::error_code ec;
    EXPECT_EQ(true, fs::remove(fs::path(filename), ec)) << "Failure deleting a temporary file.";
}
