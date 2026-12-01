/*!
 * \file rinex_printer_test.cc
 * \brief Implements Unit Tests for the Rinex_Printer class.
 * \author Carles Fernandez-Prades, 2016. cfernandez(at)cttc.es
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

#include "Beidou_DNAV.h"
#include "GPS_CNAV.h"
#include "gnss_sdr_filesystem.h"
#include "pvt_conf.h"
#include "rinex_printer.h"
#include "rtklib_conversions.h"
#include "rtklib_rtkcmn.h"
#include "rtklib_rtkpos.h"
#include "rtklib_solver.h"
#include "signal_enabled_flags.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>


class RinexPrinterTest : public ::testing::Test
{
protected:
    RinexPrinterTest()
    {
        this->conf();
    }
    ~RinexPrinterTest() = default;
    void SetUp() override;
    void TearDown() override;
    void conf();

    /*!
     * Builds a Rinex_Printer whose files live in a directory private to that
     * printer.
     */
    std::shared_ptr<Rinex_Printer> make_rinex_printer(uint32_t signal_enabled_flags, int version = 3);

    rtk_t rtk;

private:
    fs::path test_dir;
    int printer_count = 0;
};


void RinexPrinterTest::SetUp()
{
    const auto stamp = std::chrono::high_resolution_clock::now().time_since_epoch().count();
    const auto* test_info = ::testing::UnitTest::GetInstance()->current_test_info();
    test_dir = fs::temp_directory_path() / ("rinex_printer_test_" + std::string(test_info->name()) + "_" + std::to_string(stamp));
    fs::create_directories(test_dir);
}


void RinexPrinterTest::TearDown()
{
    errorlib::error_code ec;
    fs::remove_all(test_dir, ec);
}


std::shared_ptr<Rinex_Printer> RinexPrinterTest::make_rinex_printer(uint32_t signal_enabled_flags, int version)
{
    const fs::path printer_dir = test_dir / std::to_string(++printer_count);
    fs::create_directories(printer_dir);
    return std::make_shared<Rinex_Printer>(signal_enabled_flags, version, printer_dir.string());
}


void RinexPrinterTest::conf()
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


void find_obs_record_lines(const std::string& obsfile, const std::string& sat, std::string& line_epoch, std::string& line_sat)
{
    std::fstream fstr(obsfile.c_str(), std::fstream::in);
    if (!fstr.is_open())
        {
            return;
        }
    fstr.seekg(0);

    std::string line_str;
    bool no_more_finds = false;

    while (!fstr.eof())
        {
            std::getline(fstr, line_str);
            if (!no_more_finds)
                {
                    if (line_str.find('>', 0) != std::string::npos)
                        {
                            line_epoch = line_str;
                        }
                    // Observation records start with the satellite identifier; header
                    // lines may also contain it (e.g. GLONASS SLOT / FRQ #), so the
                    // match is anchored to the beginning of the line
                    if (line_str.compare(0, sat.size(), sat) == 0)
                        {
                            no_more_finds = true;
                            line_sat = line_str;
                        }
                }
        }

    fstr.close();
}


std::string find_rinex_header_line(const std::string& filename, const std::string& label)
{
    std::fstream fstr(filename.c_str(), std::fstream::in);
    if (!fstr.is_open())
        {
            return {};
        }
    fstr.seekg(0);

    std::string line_str;
    while (!fstr.eof())
        {
            std::getline(fstr, line_str);
            if (line_str.find(label, 59) != std::string::npos)
                {
                    return line_str;
                }
        }

    return {};
}


std::string find_line_starting_with(const std::string& filename, const std::string& prefix)
{
    std::fstream fstr(filename.c_str(), std::fstream::in);
    if (!fstr.is_open())
        {
            return {};
        }
    fstr.seekg(0);

    std::string line_str;
    while (!fstr.eof())
        {
            std::getline(fstr, line_str);
            if (line_str.compare(0, prefix.length(), prefix) == 0)
                {
                    return line_str;
                }
        }

    return {};
}


std::string find_line_containing(const std::string& filename, const std::string& text, bool data_records_only = false)
{
    std::fstream fstr(filename.c_str(), std::fstream::in);
    if (!fstr.is_open())
        {
            return {};
        }
    fstr.seekg(0);

    std::string line_str;
    bool in_header = data_records_only;
    while (!fstr.eof())
        {
            std::getline(fstr, line_str);
            if (in_header)
                {
                    if (line_str.find("END OF HEADER", 60) != std::string::npos)
                        {
                            in_header = false;
                        }
                    continue;
                }
            if (line_str.find(text) != std::string::npos)
                {
                    return line_str;
                }
        }

    return {};
}


int32_t count_record_body_lines(const std::string& filename, const std::string& record_header)
{
    std::fstream fstr(filename.c_str(), std::fstream::in);
    if (!fstr.is_open())
        {
            return -1;
        }
    fstr.seekg(0);

    std::string line_str;
    bool found = false;
    int32_t body_lines = 0;
    while (!fstr.eof())
        {
            std::getline(fstr, line_str);
            if (!found)
                {
                    if (line_str.compare(0, record_header.length(), record_header) == 0)
                        {
                            found = true;
                        }
                }
            else
                {
                    if (line_str.empty() || line_str[0] == '>')
                        {
                            break;
                        }
                    body_lines++;
                }
        }

    return found ? body_lines : -1;
}


std::string find_record_body_line(const std::string& filename, const std::string& record_header, int32_t body_line_index)
{
    std::fstream fstr(filename.c_str(), std::fstream::in);
    if (!fstr.is_open())
        {
            return {};
        }

    std::string line_str;
    bool found = false;
    int32_t current_body_line = 0;
    while (std::getline(fstr, line_str))
        {
            if (!found)
                {
                    found = line_str.compare(0, record_header.length(), record_header) == 0;
                    continue;
                }

            if (line_str.empty() || line_str[0] == '>')
                {
                    return {};
                }
            if (current_body_line == body_line_index)
                {
                    return line_str;
                }
            current_body_line++;
        }

    return {};
}


int32_t count_lines_starting_with(const std::string& filename, const std::string& prefix)
{
    std::fstream fstr(filename.c_str(), std::fstream::in);
    if (!fstr.is_open())
        {
            return -1;
        }

    int32_t count = 0;
    std::string line;
    while (std::getline(fstr, line))
        {
            if (line.compare(0, prefix.size(), prefix) == 0)
                {
                    count++;
                }
        }
    return count;
}


int32_t count_rinex_header_lines(const std::string& filename, const std::string& label)
{
    std::fstream fstr(filename.c_str(), std::fstream::in);
    if (!fstr.is_open())
        {
            return -1;
        }

    int32_t count = 0;
    std::string line;
    while (std::getline(fstr, line))
        {
            if (line.find(label, 59) != std::string::npos)
                {
                    count++;
                }
        }
    return count;
}


double rinex_nav_field(const std::string& line, int32_t field_index, int32_t version)
{
    const size_t first_field = version == 4 ? 4U : static_cast<size_t>(version + 2);
    const size_t field_start = first_field + static_cast<size_t>(field_index) * 19;
    std::string value = line.substr(field_start, version == 4 ? 19U : 18U);
    std::replace(value.begin(), value.end(), 'D', 'E');
    return std::stod(value);
}


int32_t expand_test_lnav_utc_week(int32_t utc_week, int32_t reference_week)
{
    int32_t expanded_week = utc_week;
    while ((expanded_week - reference_week) < -128)
        {
            expanded_week += 256;
        }
    while ((expanded_week - reference_week) > 127)
        {
            expanded_week -= 256;
        }

    return expanded_week;
}


TEST_F(RinexPrinterTest, GpsUtcHeaderExpandsEightBitWeekFields)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_Ephemeris eph;
    eph.PRN = 1;
    eph.WN = 512;
    pvt_solution->gps_ephemeris_map[1] = eph;
    pvt_solution->gps_iono.valid = true;
    pvt_solution->gps_utc_model.A0 = 1.0e-9;
    pvt_solution->gps_utc_model.A1 = 0.0;
    pvt_solution->gps_utc_model.tot = 0;
    pvt_solution->gps_utc_model.WN_T = 5;
    pvt_solution->gps_utc_model.DeltaT_LS = 18;
    pvt_solution->gps_utc_model.WN_LSF = 7;
    pvt_solution->gps_utc_model.DN = 4;
    pvt_solution->gps_utc_model.DeltaT_LSF = 19;
    pvt_solution->gps_utc_model.valid = true;

    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.System = 'G';
    gs.PRN = 1;
    std::memcpy(static_cast<void*>(gs.Signal), "1C", 3);
    gs.Pseudorange_m = 22000000.0;
    gs.Carrier_phase_rads = 23.4;
    gs.Carrier_Doppler_hz = 1534.0;
    gs.CN0_dB_hz = 42.0;
    gs.Flag_valid_pseudorange = true;
    std::map<int, Gnss_Synchro> gnss_observables_map;
    gnss_observables_map[1] = gs;

    auto rp = make_rinex_printer(signal_enabled_flags);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 42.0, true);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    const int32_t reference_week = adjgpsweek(eph.WN);
    const int32_t expected_wn_t = expand_test_lnav_utc_week(pvt_solution->gps_utc_model.WN_T, reference_week);
    const int32_t expected_wn_lsf = expand_test_lnav_utc_week(pvt_solution->gps_utc_model.WN_LSF, reference_week);

    const std::string time_corr_line = find_rinex_header_line(navfile, "TIME SYSTEM CORR");
    EXPECT_NE(std::string::npos, time_corr_line.find(std::to_string(expected_wn_t)));

    const std::string leap_second_line = find_rinex_header_line(navfile, "LEAP SECONDS");
    EXPECT_NE(std::string::npos, leap_second_line.find(std::to_string(expected_wn_lsf)));
}


TEST_F(RinexPrinterTest, Rinex4GpsNavAndObs)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_Ephemeris eph;
    eph.PRN = 1;
    eph.WN = 512;
    pvt_solution->gps_ephemeris_map[1] = eph;
    pvt_solution->gps_iono.alpha0 = 1.1175870895385742e-08;
    pvt_solution->gps_iono.alpha1 = -7.4505805969238281e-09;
    pvt_solution->gps_iono.alpha2 = -5.9604644775390625e-08;
    pvt_solution->gps_iono.alpha3 = 1.1920928955078125e-07;
    pvt_solution->gps_iono.beta0 = 90112.0;
    pvt_solution->gps_iono.beta1 = -16384.0;
    pvt_solution->gps_iono.beta2 = -131072.0;
    pvt_solution->gps_iono.beta3 = 589824.0;
    pvt_solution->gps_iono.valid = true;
    pvt_solution->gps_utc_model.A0 = 9.3132257461547852e-10;
    pvt_solution->gps_utc_model.A1 = 8.8817841970012523e-16;
    pvt_solution->gps_utc_model.tot = 233472;
    pvt_solution->gps_utc_model.WN_T = 5;
    pvt_solution->gps_utc_model.DeltaT_LS = 18;
    pvt_solution->gps_utc_model.WN_LSF = 7;
    pvt_solution->gps_utc_model.DN = 7;
    pvt_solution->gps_utc_model.DeltaT_LSF = 18;
    pvt_solution->gps_utc_model.valid = true;

    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.System = 'G';
    gs.PRN = 1;
    std::memcpy(static_cast<void*>(gs.Signal), "1C", 3);
    gs.Pseudorange_m = 22000000.0;
    gs.Carrier_phase_rads = 23.4;
    gs.Carrier_Doppler_hz = 1534.0;
    gs.CN0_dB_hz = 42.0;
    gs.Flag_valid_pseudorange = true;
    std::map<int, Gnss_Synchro> gnss_observables_map;
    gnss_observables_map[1] = gs;

    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 42.0, true);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;  // close the RINEX files so we can inspect them

    const std::string obs_version_line = find_rinex_header_line(obsfile, "RINEX VERSION / TYPE");
    EXPECT_NE(std::string::npos, obs_version_line.find("4.02"));
    EXPECT_NE(std::string::npos, obs_version_line.find("OBSERVATION DATA"));

    const std::string nav_version_line = find_rinex_header_line(navfile, "RINEX VERSION / TYPE");
    EXPECT_NE(std::string::npos, nav_version_line.find("4.02"));
    EXPECT_NE(std::string::npos, nav_version_line.find("N: GNSS NAV DATA"));

    // From RINEX 4 on, the iono and time system corrections are ION / STO data
    // records instead of header lines
    EXPECT_TRUE(find_rinex_header_line(navfile, "IONOSPHERIC CORR").empty());
    EXPECT_TRUE(find_rinex_header_line(navfile, "TIME SYSTEM CORR").empty());

    const std::string leap_second_line = find_rinex_header_line(navfile, "LEAP SECONDS");
    EXPECT_NE(std::string::npos, leap_second_line.find("18"));

    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH G01 LNAV").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> ION G   LNAV").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> STO G   LNAV").empty());

    const std::string sto_line = find_line_containing(navfile, "GPUT");
    EXPECT_NE(std::string::npos, sto_line.find("UTC(USNO)"));

    // RINEX 4 navigation records use the 'e' exponent indicator instead of 'D'.
    // Ignore header comments: a version containing HEAD-0 is not an exponent.
    EXPECT_TRUE(find_line_containing(navfile, "D+0", true).empty());
    EXPECT_TRUE(find_line_containing(navfile, "D-0", true).empty());
    EXPECT_FALSE(find_line_containing(navfile, "e+0", true).empty());
}


TEST_F(RinexPrinterTest, NavigationExponentSearchSkipsHeader)
{
    auto rp = make_rinex_printer(GPS_1C, 4);
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    {
        std::ofstream out(navfile);
        ASSERT_TRUE(out.is_open());
        const std::string version = "GNSS-SDR VERSION 0.0.22.git-HEAD-068cc29";
        out << version << std::string(60 - version.size(), ' ') << "COMMENT\n";
        out << std::string(60, ' ') << "END OF HEADER\n";
        out << "> EPH G01 LNAV\n 1.000000000000e+00\n";
    }

    EXPECT_FALSE(find_line_containing(navfile, "D-0").empty());
    EXPECT_TRUE(find_line_containing(navfile, "D-0", true).empty());
    EXPECT_TRUE(find_line_containing(navfile, "D+0", true).empty());
    EXPECT_FALSE(find_line_containing(navfile, "e+0", true).empty());

    {
        std::ofstream out(navfile, std::ios::app);
        ASSERT_TRUE(out.is_open());
        out << " 1.000000000000D-01\n 1.000000000000D+01\n";
    }

    EXPECT_EQ(" 1.000000000000D-01", find_line_containing(navfile, "D-0", true));
    EXPECT_EQ(" 1.000000000000D+01", find_line_containing(navfile, "D+0", true));
}


TEST_F(RinexPrinterTest, ObservationRecordsReportLossOfLockIndicatorBits)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_Ephemeris eph;
    eph.PRN = 1;
    eph.WN = 512;
    pvt_solution->gps_ephemeris_map[1] = eph;

    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.System = 'G';
    std::memcpy(static_cast<void*>(gs.Signal), "1C", 3);
    gs.Pseudorange_m = 22000000.0;
    gs.Carrier_phase_rads = 23.4;
    gs.Carrier_Doppler_hz = 1534.0;
    gs.CN0_dB_hz = 42.0;
    gs.Flag_valid_pseudorange = true;

    std::map<int, Gnss_Synchro> gnss_observables_map;
    gs.PRN = 1;  // clean
    gnss_observables_map[1] = gs;
    gs.PRN = 2;  // cycle slip
    gs.Flag_cycle_slip = true;
    gnss_observables_map[2] = gs;
    gs.PRN = 3;  // half-cycle slip
    gs.Flag_cycle_slip = false;
    gs.Flag_half_cycle_slip = true;
    gnss_observables_map[3] = gs;
    gs.PRN = 4;  // both
    gs.Flag_cycle_slip = true;
    gnss_observables_map[4] = gs;
    for (int prn = 2; prn <= 4; prn++)
        {
            pvt_solution->gps_ephemeris_map[prn] = eph;
        }

    auto rp = make_rinex_printer(signal_enabled_flags, 3);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 42.0, true);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;  // close the RINEX files so we can inspect them

    // the LLI of the carrier phase observation sits right after its 14-character
    // value, which follows the 3-character satellite id and the pseudorange field
    const std::size_t phase_lli_position = 3 + 16 + 14;
    const auto phase_lli_of = [&obsfile](const std::string& satellite) {
        const std::string record = find_line_starting_with(obsfile, satellite);
        EXPECT_FALSE(record.empty()) << "no observation record for " << satellite;
        return record.size() > phase_lli_position ? record[phase_lli_position] : '?';
    };

    EXPECT_EQ(' ', phase_lli_of("G01"));
    EXPECT_EQ('1', phase_lli_of("G02"));
    // a half-cycle slip is a one-epoch event, reported through bit 0: RINEX
    // bit 1 means "half-cycle ambiguity currently unresolved", which never
    // applies to observations produced after polarity resolution
    EXPECT_EQ('1', phase_lli_of("G03"));
    EXPECT_EQ('1', phase_lli_of("G04"));
}


TEST_F(RinexPrinterTest, Rinex4GalileoNav)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GAL_1B;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    auto eph = Galileo_Ephemeris();
    eph.PRN = 11;
    eph.WN = 120;
    pvt_solution->galileo_ephemeris_map[11] = std::move(eph);
    pvt_solution->galileo_iono.ai0 = 45.75;
    pvt_solution->galileo_iono.ai1 = 0.1875;
    pvt_solution->galileo_iono.ai2 = 0.0135;
    pvt_solution->galileo_iono.WN = 120;
    pvt_solution->galileo_iono.tow = 0;
    pvt_solution->galileo_iono.valid = true;
    pvt_solution->galileo_utc_model.A0 = -9.3132257461547852e-10;
    pvt_solution->galileo_utc_model.A1 = -8.8817841970012523e-16;
    pvt_solution->galileo_utc_model.tot = 432000;
    pvt_solution->galileo_utc_model.WNot = 41;
    pvt_solution->galileo_utc_model.Delta_tLS = 18;
    pvt_solution->galileo_utc_model.WN_LSF = 137;
    pvt_solution->galileo_utc_model.DN = 7;
    pvt_solution->galileo_utc_model.Delta_tLSF = 18;
    pvt_solution->galileo_utc_model.flag_utc_model = true;

    std::map<int, Gnss_Synchro> gnss_observables_map;
    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.PRN = 11;
    gnss_observables_map[11] = std::move(gs);

    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;  // close the RINEX files so we can inspect them

    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH E11 INAV").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> ION E   IFNV").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> STO E   IFNV").empty());

    const std::string sto_line = find_line_containing(navfile, "GAUT");
    EXPECT_NE(std::string::npos, sto_line.find("UTCGAL"));
}


TEST_F(RinexPrinterTest, Rinex4GlonassNav)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GLO_1G;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    auto eph = Glonass_Gnav_Ephemeris();
    eph.PRN = 1;
    eph.d_yr = 2020;
    eph.d_N_T = 260;
    pvt_solution->glonass_gnav_ephemeris_map[1] = std::move(eph);
    pvt_solution->glonass_gnav_utc_model.d_tau_c = -9.3132257461547852e-09;
    pvt_solution->glonass_gnav_utc_model.d_tau_gps = 1.8626451492309570e-09;
    pvt_solution->glonass_gnav_utc_model.valid = true;

    std::map<int, Gnss_Synchro> gnss_observables_map;
    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.PRN = 1;
    gnss_observables_map[1] = std::move(gs);

    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;  // close the RINEX files so we can inspect them

    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH R01 FDMA").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> STO R   FDMA").empty());

    const std::string sto_line = find_line_containing(navfile, "GLUT");
    EXPECT_NE(std::string::npos, sto_line.find("UTC(SU)"));
    EXPECT_FALSE(find_line_containing(navfile, "GLGP").empty());

    // The FDMA record has the SV / EPOCH / SV CLK line plus four broadcast
    // orbit lines (see RINEX 4.02 specification, Table A15)
    EXPECT_EQ(5, count_record_body_lines(navfile, "> EPH R01 FDMA"));
}


TEST_F(RinexPrinterTest, Rinex4GpsCnavNav)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_2S;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_CNAV_Ephemeris eph;
    eph.PRN = 1;
    eph.WN = 2338;
    eph.WNop = 34;
    pvt_solution->gps_cnav_ephemeris_map[1] = eph;
    pvt_solution->gps_cnav_iono.alpha0 = 1.1175870895385742e-08;
    pvt_solution->gps_cnav_iono.beta0 = 90112.0;
    pvt_solution->gps_cnav_iono.valid = true;
    pvt_solution->gps_cnav_utc_model.A0 = 9.3132257461547852e-10;
    pvt_solution->gps_cnav_utc_model.A1 = 8.8817841970012523e-16;
    pvt_solution->gps_cnav_utc_model.tot = 233472;
    pvt_solution->gps_cnav_utc_model.WN_T = 2338;
    pvt_solution->gps_cnav_utc_model.DeltaT_LS = 18;
    pvt_solution->gps_cnav_utc_model.valid = true;
    pvt_solution->gps_cnav_eop.PRN = 1;
    pvt_solution->gps_cnav_eop.tow = 253248.0;
    pvt_solution->gps_cnav_eop.t_eop = 233472.0;
    pvt_solution->gps_cnav_eop.pm_x = 0.2070846557617;
    pvt_solution->gps_cnav_eop.pm_x_dot = -0.0002679824829102;
    pvt_solution->gps_cnav_eop.pm_y = 0.3392457962036;
    pvt_solution->gps_cnav_eop.pm_y_dot = -0.001400947570801;
    pvt_solution->gps_cnav_eop.delta_ut1_gps = -0.1759799122810;
    pvt_solution->gps_cnav_eop.delta_ut1_gps_dot = -0.00007975101470947;
    pvt_solution->gps_cnav_eop.valid = true;

    std::map<int, Gnss_Synchro> gnss_observables_map;
    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.System = 'G';
    gs.PRN = 1;
    std::memcpy(static_cast<void*>(gs.Signal), "2S", 3);
    gnss_observables_map[1] = std::move(gs);

    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 42.0, true);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 43.0, false);
    pvt_solution->gps_cnav_eop.pm_x += CNAV_PM_X_LSB;
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 44.0, false);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;  // close the RINEX files so we can inspect them

    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH G01 CNAV").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> EOP G01 CNVX").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> ION G   CNVX").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> STO G   CNVX").empty());

    // The CNAV record has the SV / EPOCH / SV CLK line plus eight broadcast
    // orbit lines (see RINEX 4.02 specification, Table A10)
    EXPECT_EQ(9, count_record_body_lines(navfile, "> EPH G01 CNAV"));
    EXPECT_EQ(3, count_record_body_lines(navfile, "> EOP G01 CNVX"));
    EXPECT_EQ(2, count_lines_starting_with(navfile, "> EOP G01 CNVX"));
    const std::string eop_x_line = find_record_body_line(navfile, "> EOP G01 CNVX", 0);
    const std::string eop_y_line = find_record_body_line(navfile, "> EOP G01 CNVX", 1);
    const std::string eop_ut1_line = find_record_body_line(navfile, "> EOP G01 CNVX", 2);
    ASSERT_EQ(80U, eop_x_line.size());
    ASSERT_EQ(80U, eop_y_line.size());
    ASSERT_EQ(80U, eop_ut1_line.size());
    EXPECT_DOUBLE_EQ(0.2070846557617, std::stod(eop_x_line.substr(23, 19)));
    EXPECT_DOUBLE_EQ(-0.0002679824829102, std::stod(eop_x_line.substr(42, 19)));
    EXPECT_DOUBLE_EQ(0.0, std::stod(eop_x_line.substr(61, 19)));
    EXPECT_DOUBLE_EQ(0.3392457962036, std::stod(eop_y_line.substr(23, 19)));
    EXPECT_DOUBLE_EQ(-0.001400947570801, std::stod(eop_y_line.substr(42, 19)));
    EXPECT_DOUBLE_EQ(0.0, std::stod(eop_y_line.substr(61, 19)));
    EXPECT_DOUBLE_EQ(253248.0, rinex_nav_field(eop_ut1_line, 0, 4));
    EXPECT_DOUBLE_EQ(-0.1759799122810, rinex_nav_field(eop_ut1_line, 1, 4));
    EXPECT_DOUBLE_EQ(-0.00007975101470947, rinex_nav_field(eop_ut1_line, 2, 4));
    EXPECT_DOUBLE_EQ(0.0, rinex_nav_field(eop_ut1_line, 3, 4));
}


TEST_F(RinexPrinterTest, Rinex3GpsCnavOnlyPromotesBothFilesToRinex4)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_2S;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_CNAV_Ephemeris eph;
    eph.PRN = 1;
    eph.WN = 2338;
    pvt_solution->gps_cnav_ephemeris_map[1] = eph;

    const std::map<int, Gnss_Synchro> no_observations;
    auto rp = make_rinex_printer(signal_enabled_flags, 3);
    rp->print_rinex_annotation(pvt_solution.get(), no_observations, 42.0, false);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    EXPECT_NE(std::string::npos, find_rinex_header_line(obsfile, "RINEX VERSION / TYPE").find("4.02"));
    EXPECT_NE(std::string::npos, find_rinex_header_line(navfile, "RINEX VERSION / TYPE").find("4.02"));
    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH G01 CNAV").empty());
}


TEST_F(RinexPrinterTest, Rinex4QzssNav)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = QZS_J1;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_Ephemeris eph;
    eph.PRN = 193;  // QZSS J01
    eph.WN = 512;
    pvt_solution->gps_ephemeris_map[193] = eph;
    pvt_solution->qzss_iono.alpha0 = 2.6077032089233398e-08;
    pvt_solution->qzss_iono.alpha1 = -7.4505805969238281e-09;
    pvt_solution->qzss_iono.beta0 = 118784.0;
    pvt_solution->qzss_iono.beta1 = -16384.0;
    pvt_solution->qzss_iono.valid = true;
    pvt_solution->qzss_utc_model.A0 = -9.3132257461547852e-10;
    pvt_solution->qzss_utc_model.A1 = -8.8817841970012523e-16;
    pvt_solution->qzss_utc_model.tot = 233472;
    pvt_solution->qzss_utc_model.WN_T = 5;
    pvt_solution->qzss_utc_model.DeltaT_LS = 18;
    pvt_solution->qzss_utc_model.WN_LSF = 7;
    pvt_solution->qzss_utc_model.DN = 7;
    pvt_solution->qzss_utc_model.DeltaT_LSF = 18;
    pvt_solution->qzss_utc_model.valid = true;

    std::map<int, Gnss_Synchro> gnss_observables_map;
    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.System = 'J';
    gs.PRN = 193;
    std::memcpy(static_cast<void*>(gs.Signal), "J1", 3);
    gnss_observables_map[193] = std::move(gs);

    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 42.0, true);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;  // close the RINEX files so we can inspect them

    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH J01 LNAV").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> ION J   LNAV").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> STO J   LNAV").empty());

    const std::string sto_line = find_line_containing(navfile, "QZUT");
    EXPECT_NE(std::string::npos, sto_line.find("UTC(NICT)"));

    const std::string leap_second_line = find_rinex_header_line(navfile, "LEAP SECONDS");
    EXPECT_NE(std::string::npos, leap_second_line.find("18"));
}


TEST_F(RinexPrinterTest, Rinex4QzssCnavNav)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = QZS_J5;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_CNAV_Ephemeris eph;
    eph.PRN = 193;  // QZSS J01
    eph.WN = 2338;
    pvt_solution->gps_cnav_ephemeris_map[193] = eph;
    pvt_solution->qzss_cnav_iono.alpha0 = 2.6077032089233398e-08;
    pvt_solution->qzss_cnav_iono.beta0 = 118784.0;
    pvt_solution->qzss_cnav_iono.valid = true;
    pvt_solution->qzss_cnav_utc_model.A0 = -9.3132257461547852e-10;
    pvt_solution->qzss_cnav_utc_model.A1 = -8.8817841970012523e-16;
    pvt_solution->qzss_cnav_utc_model.tot = 233472;
    pvt_solution->qzss_cnav_utc_model.WN_T = 2338;
    pvt_solution->qzss_cnav_utc_model.DeltaT_LS = 18;
    pvt_solution->qzss_cnav_utc_model.valid = true;
    pvt_solution->qzss_cnav_eop.PRN = 193;
    pvt_solution->qzss_cnav_eop.tow = 172986.0;
    pvt_solution->qzss_cnav_eop.t_eop = 233472.0;
    pvt_solution->qzss_cnav_eop.pm_x = 0.2082471847534;
    pvt_solution->qzss_cnav_eop.pm_x_dot = -0.0006551742553711;
    pvt_solution->qzss_cnav_eop.pm_y = 0.3444433212280;
    pvt_solution->qzss_cnav_eop.pm_y_dot = -0.0009121894836426;
    pvt_solution->qzss_cnav_eop.delta_ut1_gps = -0.1754972934723;
    pvt_solution->qzss_cnav_eop.delta_ut1_gps_dot = 0.0005635917186737;
    pvt_solution->qzss_cnav_eop.valid = true;

    std::map<int, Gnss_Synchro> gnss_observables_map;
    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.System = 'J';
    gs.PRN = 193;
    std::memcpy(static_cast<void*>(gs.Signal), "J5", 3);
    gnss_observables_map[193] = std::move(gs);

    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 42.0, true);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;  // close the RINEX files so we can inspect them

    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH J01 CNAV").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> EOP J01 CNVX").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> ION J   CNVX WIDE").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> STO J   CNVX").empty());

    const std::string sto_line = find_line_containing(navfile, "QZUT");
    EXPECT_NE(std::string::npos, sto_line.find("UTC(NICT)"));

    const std::string leap_second_line = find_rinex_header_line(navfile, "LEAP SECONDS");
    EXPECT_NE(std::string::npos, leap_second_line.find("18"));

    EXPECT_EQ(3, count_record_body_lines(navfile, "> EOP J01 CNVX"));
    const std::string eop_ut1_line = find_record_body_line(navfile, "> EOP J01 CNVX", 2);
    EXPECT_DOUBLE_EQ(172986.0, rinex_nav_field(eop_ut1_line, 0, 4));
    EXPECT_DOUBLE_EQ(-0.1754972934723, rinex_nav_field(eop_ut1_line, 1, 4));
}


TEST_F(RinexPrinterTest, Rinex3QzssCnavOnlyPromotesBothFilesToRinex4)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = QZS_J5;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_CNAV_Ephemeris eph;
    eph.PRN = 193;  // QZSS J01
    eph.WN = 2338;
    pvt_solution->gps_cnav_ephemeris_map[193] = eph;

    const std::map<int, Gnss_Synchro> no_observations;
    auto rp = make_rinex_printer(signal_enabled_flags, 3);
    rp->print_rinex_annotation(pvt_solution.get(), no_observations, 42.0, false);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    EXPECT_NE(std::string::npos, find_rinex_header_line(obsfile, "RINEX VERSION / TYPE").find("4.02"));
    EXPECT_NE(std::string::npos, find_rinex_header_line(navfile, "RINEX VERSION / TYPE").find("4.02"));
    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH J01 CNAV").empty());
}


TEST_F(RinexPrinterTest, Rinex3GpsCnavObservationsUseLnavNavigationWhenAvailable)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C | GPS_2S;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_Ephemeris lnav_eph;
    lnav_eph.PRN = 1;
    lnav_eph.WN = 512;
    pvt_solution->gps_ephemeris_map[1] = lnav_eph;

    Gps_CNAV_Ephemeris cnav_eph;
    cnav_eph.PRN = 1;
    cnav_eph.WN = 2338;
    pvt_solution->gps_cnav_ephemeris_map[1] = cnav_eph;

    const std::map<int, Gnss_Synchro> no_observations;
    auto rp = make_rinex_printer(signal_enabled_flags, 3);
    rp->print_rinex_annotation(pvt_solution.get(), no_observations, 42.0, false);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    EXPECT_NE(std::string::npos, find_rinex_header_line(obsfile, "RINEX VERSION / TYPE").find("3.02"));
    EXPECT_NE(std::string::npos, find_rinex_header_line(navfile, "RINEX VERSION / TYPE").find("3.02"));
    EXPECT_NE(std::string::npos, find_rinex_header_line(obsfile, "SYS / # / OBS TYPES").find("C2S L2S D2S S2S"));
    EXPECT_FALSE(find_line_starting_with(navfile, "G01 ").empty());
    EXPECT_TRUE(find_line_starting_with(navfile, "> EPH G01 CNAV").empty());
}


TEST_F(RinexPrinterTest, Rinex4GpsWritesLnavAndCnavWhenBothAreAvailable)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C | GPS_2S;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_Ephemeris lnav_eph;
    lnav_eph.PRN = 1;
    lnav_eph.WN = 512;
    pvt_solution->gps_ephemeris_map[1] = lnav_eph;

    Gps_CNAV_Ephemeris cnav_eph;
    cnav_eph.PRN = 1;
    cnav_eph.WN = 2338;
    pvt_solution->gps_cnav_ephemeris_map[1] = cnav_eph;

    const std::map<int, Gnss_Synchro> no_observations;
    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), no_observations, 42.0, false);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH G01 LNAV").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH G01 CNAV").empty());
}


TEST_F(RinexPrinterTest, Rinex4ModelRecordsAreNavOnlyDeduplicatedAndRefreshable)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_Ephemeris eph;
    eph.PRN = 1;
    eph.WN = 2300;
    pvt_solution->gps_ephemeris_map[1] = eph;

    // An all-zero model is valid and must not be confused with an unavailable model.
    pvt_solution->gps_iono.valid = true;
    pvt_solution->gps_utc_model.valid = true;
    pvt_solution->gps_utc_model.WN_T = 2300;
    pvt_solution->gps_utc_model.DeltaT_LS = 18;

    const std::map<int, Gnss_Synchro> no_observations;
    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), no_observations, 42.0, false);
    rp->print_rinex_annotation(pvt_solution.get(), no_observations, 43.0, false);

    pvt_solution->gps_iono.alpha0 = 1.0e-8;
    pvt_solution->gps_utc_model.A0 = 2.0e-9;
    pvt_solution->gps_utc_model.DeltaT_LS = 19;
    rp->print_rinex_annotation(pvt_solution.get(), no_observations, 44.0, false);
    rp->print_rinex_annotation(pvt_solution.get(), no_observations, 45.0, false);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    EXPECT_EQ(2, count_lines_starting_with(navfile, "> ION G   LNAV"));
    EXPECT_EQ(2, count_lines_starting_with(navfile, "> STO G   LNAV"));
    EXPECT_EQ(1, count_rinex_header_lines(navfile, "LEAP SECONDS"));
    EXPECT_EQ(1, count_rinex_header_lines(obsfile, "LEAP SECONDS"));
    EXPECT_NE(std::string::npos, find_rinex_header_line(navfile, "LEAP SECONDS").find("19"));
    EXPECT_NE(std::string::npos, find_rinex_header_line(obsfile, "LEAP SECONDS").find("19"));
}


TEST_F(RinexPrinterTest, Rinex4GpsAndQzssLnavFieldsUseRinexSemantics)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C | QZS_J1;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Gps_Ephemeris gps;
    gps.PRN = 1;
    gps.WN = 2300;
    gps.toe = 10000.0;
    gps.toc = 10000.0;
    gps.tow = 10030.0;
    gps.IODE_SF2 = 12;
    gps.IODE_SF3 = 12;
    gps.code_on_L2 = 2;
    gps.L2_P_data_flag = true;
    gps.SV_accuracy = 5;
    gps.IODC = 240;
    gps.fit_interval_flag = true;
    gps.satelliteBlock[1] = "IIA";
    pvt_solution->gps_ephemeris_map[1] = gps;

    Gps_Ephemeris qzss = gps;
    qzss.PRN = 193;
    qzss.code_on_L2 = 3;
    qzss.L2_P_data_flag = false;
    qzss.SV_accuracy = 7;
    qzss.fit_interval_flag = true;
    qzss.satelliteBlock[193] = "QZS-2";
    pvt_solution->gps_ephemeris_map[193] = qzss;

    const std::map<int, Gnss_Synchro> no_observations;
    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), no_observations, 10030.0, false);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    const std::string gps_orbit5 = find_record_body_line(navfile, "> EPH G01 LNAV", 5);
    const std::string gps_orbit6 = find_record_body_line(navfile, "> EPH G01 LNAV", 6);
    const std::string gps_orbit7 = find_record_body_line(navfile, "> EPH G01 LNAV", 7);
    ASSERT_FALSE(gps_orbit5.empty());
    ASSERT_FALSE(gps_orbit6.empty());
    ASSERT_FALSE(gps_orbit7.empty());
    EXPECT_DOUBLE_EQ(2.0, rinex_nav_field(gps_orbit5, 1, 4));
    EXPECT_DOUBLE_EQ(1.0, rinex_nav_field(gps_orbit5, 3, 4));
    EXPECT_NEAR(11.3, rinex_nav_field(gps_orbit6, 0, 4), 1.0e-12);
    EXPECT_DOUBLE_EQ(8.0, rinex_nav_field(gps_orbit7, 1, 4));

    const std::string qzss_orbit5 = find_record_body_line(navfile, "> EPH J01 LNAV", 5);
    const std::string qzss_orbit6 = find_record_body_line(navfile, "> EPH J01 LNAV", 6);
    const std::string qzss_orbit7 = find_record_body_line(navfile, "> EPH J01 LNAV", 7);
    ASSERT_FALSE(qzss_orbit5.empty());
    ASSERT_FALSE(qzss_orbit6.empty());
    ASSERT_FALSE(qzss_orbit7.empty());
    EXPECT_DOUBLE_EQ(3.0, rinex_nav_field(qzss_orbit5, 1, 4));
    EXPECT_DOUBLE_EQ(1.0, rinex_nav_field(qzss_orbit5, 3, 4));
    EXPECT_DOUBLE_EQ(32.0, rinex_nav_field(qzss_orbit6, 0, 4));
    EXPECT_DOUBLE_EQ(1.0, rinex_nav_field(qzss_orbit7, 1, 4));
}


TEST_F(RinexPrinterTest, Rinex4GalileoFieldsPreserveSignalProvenanceAndPhysicalUnits)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GAL_1B | GAL_E5a | GAL_E5b;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Galileo_Ephemeris inav;
    inav.PRN = 11;
    inav.WN = 120;
    inav.toe = 0.0;
    inav.toc = 3600.0;
    inav.tow = 3700.0;
    inav.nav_message_type = Galileo_Nav_Message_Type::INAV;
    inav.nav_message_source = Galileo_Nav_Message_Source::E5b;
    inav.SISA = 75;
    inav.E1B_DVS = true;
    inav.E1B_HS = 2;
    inav.E5a_DVS = true;  // unavailable in I/NAV and therefore ignored
    inav.E5a_HS = 3;
    inav.E5b_DVS = true;
    inav.E5b_HS = 1;
    inav.BGD_E1E5a = 1.0e-9;
    inav.BGD_E1E5b = 2.0e-9;
    pvt_solution->galileo_ephemeris_map[11] = inav;

    Galileo_Ephemeris fnav = inav;
    fnav.PRN = 12;
    fnav.nav_message_type = Galileo_Nav_Message_Type::FNAV;
    fnav.nav_message_source = Galileo_Nav_Message_Source::E5a;
    fnav.SISA = 126;
    fnav.E1B_DVS = true;  // unavailable in F/NAV and therefore ignored
    fnav.E1B_HS = 3;
    fnav.E5a_DVS = true;
    fnav.E5a_HS = 2;
    fnav.E5b_DVS = true;  // unavailable in F/NAV and therefore ignored
    fnav.E5b_HS = 3;
    fnav.BGD_E1E5b = 9.0e-9;
    pvt_solution->galileo_ephemeris_map[12] = fnav;

    const std::map<int, Gnss_Synchro> no_observations;
    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), no_observations, 3700.0, false);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    const std::string inav_epoch = find_record_body_line(navfile, "> EPH E11 INAV", 0);
    const std::string inav_orbit5 = find_record_body_line(navfile, "> EPH E11 INAV", 5);
    const std::string inav_orbit6 = find_record_body_line(navfile, "> EPH E11 INAV", 6);
    ASSERT_FALSE(inav_epoch.empty());
    ASSERT_FALSE(inav_orbit5.empty());
    ASSERT_FALSE(inav_orbit6.empty());
    EXPECT_NE(std::string::npos, inav_epoch.find(" 01 00 00"));
    EXPECT_DOUBLE_EQ(516.0, rinex_nav_field(inav_orbit5, 1, 4));
    EXPECT_DOUBLE_EQ(1.0, rinex_nav_field(inav_orbit6, 0, 4));
    EXPECT_DOUBLE_EQ(197.0, rinex_nav_field(inav_orbit6, 1, 4));
    EXPECT_DOUBLE_EQ(2.0e-9, rinex_nav_field(inav_orbit6, 3, 4));

    const std::string fnav_orbit5 = find_record_body_line(navfile, "> EPH E12 FNAV", 5);
    const std::string fnav_orbit6 = find_record_body_line(navfile, "> EPH E12 FNAV", 6);
    ASSERT_FALSE(fnav_orbit5.empty());
    ASSERT_FALSE(fnav_orbit6.empty());
    EXPECT_DOUBLE_EQ(258.0, rinex_nav_field(fnav_orbit5, 1, 4));
    EXPECT_DOUBLE_EQ(-1.0, rinex_nav_field(fnav_orbit6, 0, 4));
    EXPECT_DOUBLE_EQ(40.0, rinex_nav_field(fnav_orbit6, 1, 4));
    EXPECT_DOUBLE_EQ(0.0, rinex_nav_field(fnav_orbit6, 3, 4));
}


TEST_F(RinexPrinterTest, GalileoObsHeaderUsesContinuationLines)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = true;
    const auto signal_enabled_flags = GAL_1B | GAL_E5a | GAL_E5b | GAL_E6;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Galileo_Ephemeris eph;
    eph.PRN = 11;
    eph.WN = 120;
    pvt_solution->galileo_ephemeris_map[11] = eph;

    const std::map<int, Gnss_Synchro> no_observations;
    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), no_observations, 0.0, false);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    std::vector<std::string> observation_type_lines;
    std::fstream obs(obsfile.c_str(), std::fstream::in);
    std::string line;
    while (std::getline(obs, line))
        {
            if (line.find("SYS / # / OBS TYPES", 59) != std::string::npos)
                {
                    observation_type_lines.push_back(line);
                }
        }

    ASSERT_EQ(3U, observation_type_lines.size());
    EXPECT_EQ(80U, observation_type_lines[0].size());
    EXPECT_EQ(80U, observation_type_lines[1].size());
    EXPECT_EQ("E   32", observation_type_lines[0].substr(0, 6));
    EXPECT_NE(std::string::npos, observation_type_lines[2].find(" C6C"));
    EXPECT_EQ("      ", observation_type_lines[1].substr(0, 6));
    EXPECT_NE(std::string::npos, observation_type_lines[2].find(" D6B S6B"));
}


namespace
{
using CivilEpoch = std::array<double, 6>;

CivilEpoch read_civil_epoch(const std::string& text)
{
    CivilEpoch epoch{};
    std::istringstream input(text);
    for (auto& field : epoch)
        {
            input >> field;
        }
    EXPECT_FALSE(input.fail()) << text;
    return epoch;
}

std::vector<CivilEpoch> read_observation_epochs(const std::string& path)
{
    std::ifstream input(path);
    std::vector<CivilEpoch> epochs;
    std::string line;
    while (std::getline(input, line))
        {
            if (line.compare(0, 2, "> ") == 0)
                {
                    epochs.push_back(read_civil_epoch(line.substr(2)));
                }
        }
    return epochs;
}
}  // namespace


TEST_F(RinexPrinterTest, ObservationBeidouFirstWrittenEpochAndNavigationToc)
{
    for (const auto signal : {BDS_B1, BDS_B1C, BDS_B2A})
        {
            SCOPED_TRACE(signal);
            Pvt_Conf conf;
            Rtklib_Solver solver(rtk, conf, "filename", signal, false, false);
            auto fill = [](Gnss_Ephemeris& eph) {
                eph.PRN = 23;
                eph.WN = 832;
                eph.tow = 270342;
                eph.toe = eph.toc = 270000;
            };
            if (signal == BDS_B1)
                {
                    fill(solver.beidou_dnav_ephemeris_map[23]);
                }
            else if (signal == BDS_B1C)
                {
                    fill(solver.beidou_cnav1_ephemeris_map[23]);
                }
            else
                {
                    fill(solver.beidou_cnav2_ephemeris_map[23]);
                }
            auto printer = make_rinex_printer(signal, 4);
            Gnss_Synchro obs{};
            obs.System = 'C';
            obs.PRN = 23;
            obs.tracking_component = Gnss_Synchro::TrackingComponent::Pilot;
            obs.Flag_valid_pseudorange = true;
            std::memcpy(obs.Signal, signal == BDS_B1 ? "B1" : (signal == BDS_B1C ? "1D" : "5D"), 3);
            std::map<int, Gnss_Synchro> observations{{0, obs}};
            printer->print_rinex_annotation(&solver, observations, 270374.04, false);
            printer->print_rinex_annotation(&solver, observations, 270375.00, true);
            printer->print_rinex_annotation(&solver, observations, 270375.12, false);
            printer->print_rinex_annotation(&solver, observations, 270376.125, true);
            const auto obs_path = printer->get_obsfilename();
            const auto nav_path = printer->get_navfilename().front();
            printer.reset();
            const std::vector<CivilEpoch> expected{{2021, 12, 15, 3, 6, 1}, {2021, 12, 15, 3, 6, 2.125}};
            const auto header = find_rinex_header_line(obs_path, "TIME OF FIRST OBS");
            ASSERT_GE(header.size(), 51U);
            EXPECT_EQ("BDT", header.substr(48, 3));
            EXPECT_EQ(expected.front(), read_civil_epoch(header));
            EXPECT_EQ(expected, read_observation_epochs(obs_path));
            EXPECT_FALSE(find_line_starting_with(obs_path, "C23").empty());
            EXPECT_FALSE(find_line_starting_with(nav_path, "C23 2021 12 15 03 00 00").empty());
        }
}


TEST_F(RinexPrinterTest, ObservationBeidouAdjacentBroadcastWeeksAndMidnight)
{
    Pvt_Conf conf;
    Rtklib_Solver solver(rtk, conf, "filename", BDS_B1C, false, false);
    auto& eph = solver.beidou_cnav1_ephemeris_map[23];
    eph.PRN = 23;
    eph.WN = 832;
    eph.tow = 604782;
    auto printer = make_rinex_printer(BDS_B1C, 4);
    // GPST has rolled over while the BDT broadcast and observation are still Saturday.
    printer->print_rinex_annotation(&solver, {}, 0.25, true);
    printer->print_rinex_annotation(&solver, {}, 13.875, true);
    printer->print_rinex_annotation(&solver, {}, 14.125, true);
    // The new broadcast arrives; an observation from the preceding week can still be buffered.
    ++eph.WN;
    eph.tow = 0;
    printer->print_rinex_annotation(&solver, {}, 13.75, true);
    printer->print_rinex_annotation(&solver, {}, 86413.875, true);
    printer->print_rinex_annotation(&solver, {}, 86414.125, true);
    const auto path = printer->get_obsfilename();
    printer.reset();
    const std::vector<CivilEpoch> expected{{2021, 12, 18, 23, 59, 46.25}, {2021, 12, 18, 23, 59, 59.875},
        {2021, 12, 19, 0, 0, 0.125}, {2021, 12, 18, 23, 59, 59.75},
        {2021, 12, 19, 23, 59, 59.875}, {2021, 12, 20, 0, 0, 0.125}};
    EXPECT_EQ(expected.front(), read_civil_epoch(find_rinex_header_line(path, "TIME OF FIRST OBS")));
    EXPECT_EQ(expected, read_observation_epochs(path));
}


TEST_F(RinexPrinterTest, ObservationMixedGpsBeidouKeepsGpsScale)
{
    const auto signals = GPS_1C | BDS_B1C;
    Pvt_Conf conf;
    Rtklib_Solver solver(rtk, conf, "filename", signals, false, false);
    solver.gps_ephemeris_map[1].PRN = 1;
    solver.gps_ephemeris_map[1].WN = 2188;
    solver.beidou_cnav1_ephemeris_map[23].PRN = 23;
    solver.beidou_cnav1_ephemeris_map[23].WN = 832;
    solver.beidou_cnav1_ephemeris_map[23].tow = 270342;
    std::map<int, Gnss_Synchro> obs;
    obs[0].System = 'G';
    obs[0].PRN = 1;
    std::memcpy(obs[0].Signal, "1C", 3);
    obs[0].Flag_valid_pseudorange = true;
    obs[1].System = 'C';
    obs[1].PRN = 23;
    obs[1].tracking_component = Gnss_Synchro::TrackingComponent::Pilot;
    std::memcpy(obs[1].Signal, "1D", 3);
    obs[1].Flag_valid_pseudorange = true;
    auto printer = make_rinex_printer(signals, 4);
    printer->print_rinex_annotation(&solver, obs, 270374.04, false);
    printer->print_rinex_annotation(&solver, obs, 270375.125, true);
    const auto path = printer->get_obsfilename();
    printer.reset();
    const auto header = find_rinex_header_line(path, "TIME OF FIRST OBS");
    ASSERT_GE(header.size(), 51U);
    EXPECT_EQ("GPS", header.substr(48, 3));
    const CivilEpoch expected{2021, 12, 15, 3, 6, 15.125};
    EXPECT_EQ(expected, read_civil_epoch(header));
    EXPECT_EQ(std::vector<CivilEpoch>{expected}, read_observation_epochs(path));
    EXPECT_FALSE(find_line_starting_with(path, "G01").empty());
    EXPECT_FALSE(find_line_starting_with(path, "C23").empty());
}


TEST_F(RinexPrinterTest, ObservationNoEpochKeepsNavigationAndNoFictitiousTime)
{
    Pvt_Conf conf;
    Rtklib_Solver solver(rtk, conf, "filename", BDS_B1C, false, false);
    auto& eph = solver.beidou_cnav1_ephemeris_map[23];
    eph.PRN = 23;
    eph.WN = 832;
    eph.tow = 270342;
    eph.toc = 270000;
    auto printer = make_rinex_printer(BDS_B1C, 4);
    printer->print_rinex_annotation(&solver, {}, 270374.04, false);
    const auto obs_path = printer->get_obsfilename();
    const auto nav_path = printer->get_navfilename().front();
    printer.reset();
    ASSERT_FALSE(find_rinex_header_line(obs_path, "SYS / # / OBS TYPES").empty());
    const auto header = find_rinex_header_line(obs_path, "TIME OF FIRST OBS");
    ASSERT_GE(header.size(), 51U);
    EXPECT_EQ(std::string(43, ' '), header.substr(0, 43));
    EXPECT_TRUE(read_observation_epochs(obs_path).empty());
    EXPECT_FALSE(find_line_starting_with(nav_path, "C23 2021 12 15 03 00 00").empty());
}


TEST_F(RinexPrinterTest, Rinex4BeidouDnavAndObs)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = BDS_B1;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Beidou_Dnav_Ephemeris d1_eph;
    d1_eph.PRN = 6;
    d1_eph.WN = 1000;
    d1_eph.nav_type = 1;
    d1_eph.SV_accuracy = 5;
    d1_eph.sqrtA = 5153.5;
    d1_eph.toc = 960.0;
    d1_eph.toe = 960;
    d1_eph.tow = 1000;
    pvt_solution->beidou_dnav_ephemeris_map[6] = d1_eph;

    Beidou_Dnav_Ephemeris d2_eph = d1_eph;
    d2_eph.PRN = 3;
    d2_eph.nav_type = 2;
    d2_eph.SV_accuracy = 15;
    pvt_solution->beidou_dnav_ephemeris_map[3] = d2_eph;

    pvt_solution->beidou_dnav_iono.valid = true;
    pvt_solution->beidou_dnav_iono.alpha0 = 1.1175870895385742e-08;
    pvt_solution->beidou_dnav_iono.beta0 = 90112.0;

    auto& utc_model = pvt_solution->beidou_dnav_utc_model;
    utc_model.valid = true;
    utc_model.A0_UTC = 0.0;  // Zero is a valid broadcast coefficient.
    utc_model.A1_UTC = 8.8817841970012523e-16;
    utc_model.A0_GPS = 1.0e-9;
    utc_model.A1_GPS = 2.0e-15;
    utc_model.A0_GAL = -3.0e-9;
    utc_model.A1_GAL = -4.0e-15;
    utc_model.A0_GLO = 5.0e-9;
    utc_model.A1_GLO = 6.0e-15;
    utc_model.DeltaT_LS = 4;
    utc_model.DeltaT_LSF = 5;
    utc_model.WN_LSF = 235;
    utc_model.DN = 6;

    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.System = 'C';
    gs.PRN = 6;
    std::memcpy(static_cast<void*>(gs.Signal), "B1", 3);
    gs.Pseudorange_m = 22000000.0;
    gs.Carrier_phase_rads = 23.4;
    gs.Carrier_Doppler_hz = 1534.0;
    gs.CN0_dB_hz = 42.0;
    gs.Flag_valid_pseudorange = true;
    std::map<int, Gnss_Synchro> gnss_observables_map;
    gnss_observables_map[6] = gs;

    auto rp = make_rinex_printer(signal_enabled_flags, 4);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 1000.0, true);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    const std::string obs_types_line = find_rinex_header_line(obsfile, "SYS / # / OBS TYPES");
    EXPECT_NE(std::string::npos, obs_types_line.find("C2I L2I D2I S2I"));
    EXPECT_EQ(std::string::npos, obs_types_line.find("C1I"));
    EXPECT_FALSE(find_line_starting_with(obsfile, "C06").empty());
    const std::string time_of_first_obs_line = find_rinex_header_line(obsfile, "TIME OF FIRST OBS");
    ASSERT_GE(time_of_first_obs_line.size(), 51U);
    EXPECT_EQ("BDT", time_of_first_obs_line.substr(48, 3));

    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH C06 D1").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> EPH C03 D2").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "> ION C   D1D2").empty());
    EXPECT_FALSE(find_line_containing(navfile, "BDUT").empty());
    EXPECT_FALSE(find_line_containing(navfile, "BDGP").empty());
    EXPECT_FALSE(find_line_containing(navfile, "BDGA").empty());
    EXPECT_FALSE(find_line_containing(navfile, "BDGL").empty());

    const std::string d1_accuracy_line = find_record_body_line(navfile, "> EPH C06 D1", 6);
    const std::string d2_accuracy_line = find_record_body_line(navfile, "> EPH C03 D2", 6);
    ASSERT_GE(d1_accuracy_line.size(), 23U);
    ASSERT_GE(d2_accuracy_line.size(), 23U);
    EXPECT_DOUBLE_EQ(11.3, std::stod(d1_accuracy_line.substr(4, 19)));
    EXPECT_DOUBLE_EQ(8192.0, std::stod(d2_accuracy_line.substr(4, 19)));

    const int32_t expected_lsf_week = expand_test_lnav_utc_week(utc_model.WN_LSF, d1_eph.WN) + BEIDOU_DNAV_BDT2GPST_WEEK_NUM_OFFSET;
    for (const auto& leap_second_line : {find_rinex_header_line(navfile, "LEAP SECONDS"), find_rinex_header_line(obsfile, "LEAP SECONDS")})
        {
            ASSERT_GE(leap_second_line.size(), 24U);
            EXPECT_EQ(18, std::stoi(leap_second_line.substr(0, 6)));
            EXPECT_EQ(19, std::stoi(leap_second_line.substr(6, 6)));
            EXPECT_EQ(expected_lsf_week, std::stoi(leap_second_line.substr(12, 6)));
            EXPECT_EQ(7, std::stoi(leap_second_line.substr(18, 6)));
        }
}


TEST_F(RinexPrinterTest, Rinex3BeidouModelsAreInsertedWhenValid)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = BDS_B1;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);

    Beidou_Dnav_Ephemeris eph;
    eph.PRN = 6;
    eph.WN = 1000;
    eph.sqrtA = 5153.5;
    eph.toc = 960.0;
    eph.toe = 960;
    eph.tow = 1000;
    pvt_solution->beidou_dnav_ephemeris_map[6] = eph;

    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.System = 'C';
    gs.PRN = 6;
    std::memcpy(static_cast<void*>(gs.Signal), "B1", 3);
    gs.Flag_valid_pseudorange = true;
    std::map<int, Gnss_Synchro> gnss_observables_map;
    gnss_observables_map[6] = gs;

    auto rp = make_rinex_printer(signal_enabled_flags, 3);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 1000.0, true);

    pvt_solution->beidou_dnav_iono.valid = true;
    pvt_solution->beidou_dnav_iono.alpha0 = 1.0e-8;
    pvt_solution->beidou_dnav_iono.beta0 = 90112.0;
    auto& utc_model = pvt_solution->beidou_dnav_utc_model;
    utc_model.valid = true;
    utc_model.A0_UTC = 0.0;
    utc_model.A1_UTC = 1.0e-15;
    utc_model.DeltaT_LS = 4;
    utc_model.DeltaT_LSF = 4;
    utc_model.WN_LSF = 235;
    utc_model.DN = 6;
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 1001.0, true);

    const std::string obsfile = rp->get_obsfilename();
    const std::string navfile = rp->get_navfilename()[0];
    rp = nullptr;

    const std::string obs_types_line = find_rinex_header_line(obsfile, "SYS / # / OBS TYPES");
    EXPECT_NE(std::string::npos, obs_types_line.find("C1I L1I D1I S1I"));
    EXPECT_EQ(std::string::npos, obs_types_line.find("C2I"));
    const std::string time_of_first_obs_line = find_rinex_header_line(obsfile, "TIME OF FIRST OBS");
    ASSERT_GE(time_of_first_obs_line.size(), 51U);
    EXPECT_EQ("BDT", time_of_first_obs_line.substr(48, 3));

    const std::string alpha_line = find_line_starting_with(navfile, "BDSA");
    ASSERT_GE(alpha_line.size(), 17U);
    std::string alpha0_field = alpha_line.substr(5, 12);
    const std::size_t exponent_pos = alpha0_field.find('D');
    ASSERT_NE(std::string::npos, exponent_pos);
    alpha0_field[exponent_pos] = 'E';
    EXPECT_DOUBLE_EQ(1.0e-8, std::stod(alpha0_field));
    EXPECT_FALSE(find_line_starting_with(navfile, "BDSB").empty());
    EXPECT_FALSE(find_line_starting_with(navfile, "BDUT").empty());
    EXPECT_TRUE(find_line_containing(navfile, "BDGP").empty());

    const std::string leap_second_line = find_rinex_header_line(navfile, "LEAP SECONDS");
    ASSERT_GE(leap_second_line.size(), 24U);
    EXPECT_EQ(18, std::stoi(leap_second_line.substr(0, 6)));
    EXPECT_EQ(7, std::stoi(leap_second_line.substr(18, 6)));
}


TEST_F(RinexPrinterTest, GalileoObsHeader)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GAL_1B;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);
    auto eph = Galileo_Ephemeris();
    eph.PRN = 1;
    pvt_solution->galileo_ephemeris_map[1] = std::move(eph);

    std::map<int, Gnss_Synchro> gnss_observables_map;
    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.PRN = 1;
    gnss_observables_map[1] = std::move(gs);

    auto rp = make_rinex_printer(signal_enabled_flags);

    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    std::string obsfile = rp->get_obsfilename();
    std::string navfile = rp->get_navfilename()[0];

    rp = nullptr;  // close the RINEX files so we can inspect them

    std::fstream fstr(obsfile.c_str(), std::fstream::in);

    fstr.seekg(0);
    std::string line_aux;
    std::string line_str;
    bool no_more_finds = false;

    while (!fstr.eof())
        {
            std::getline(fstr, line_str);
            if (!no_more_finds)
                {
                    if (line_str.find("SYS / # / OBS TYPES", 59) != std::string::npos)
                        {
                            no_more_finds = true;
                            line_aux = std::string(line_str);
                        }
                }
        }
    std::string expected_str("E    8 C1B L1B D1B S1B C1C L1C D1C S1C                      SYS / # / OBS TYPES ");
    EXPECT_EQ(0, expected_str.compare(line_aux));
    fstr.close();

    auto rp2 = make_rinex_printer(GAL_1B | GAL_E5b);

    rp2->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);
    obsfile = rp2->get_obsfilename();
    navfile = rp2->get_navfilename()[0];

    rp2 = nullptr;  // close the RINEX files so we can inspect them

    std::fstream fstr2(obsfile.c_str(), std::fstream::in);
    fstr2.seekg(0);

    no_more_finds = false;
    while (!fstr2.eof())
        {
            std::getline(fstr2, line_str);
            if (!no_more_finds)
                {
                    if (line_str.find("SYS / # / OBS TYPES", 59) != std::string::npos)
                        {
                            no_more_finds = true;
                            line_aux = std::string(line_str);
                        }
                }
        }
    std::string expected_str2("E   16 C1B L1B D1B S1B C1C L1C D1C S1C C7I L7I D7I S7I C7Q  SYS / # / OBS TYPES ");
    EXPECT_EQ(0, expected_str2.compare(line_aux));
    fstr2.close();
}


TEST_F(RinexPrinterTest, GlonassObsHeader)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GLO_1G;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);
    auto eph = Glonass_Gnav_Ephemeris();
    eph.PRN = 1;
    pvt_solution->glonass_gnav_ephemeris_map[1] = std::move(eph);

    std::map<int, Gnss_Synchro> gnss_observables_map;
    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.PRN = 1;
    gnss_observables_map[1] = std::move(gs);

    auto rp = make_rinex_printer(signal_enabled_flags);

    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    std::string obsfile = rp->get_obsfilename();
    std::string navfile = rp->get_navfilename()[0];

    rp = nullptr;  // close the RINEX files so we can inspect them

    std::fstream fstr(obsfile.c_str(), std::fstream::in);

    fstr.seekg(0);
    std::string line_aux;
    std::string line_slot_frq;
    std::string line_str;

    while (!fstr.eof())
        {
            std::getline(fstr, line_str);
            if (line_aux.empty() && line_str.find("SYS / # / OBS TYPES", 59) != std::string::npos)
                {
                    line_aux = std::string(line_str);
                }
            if (line_slot_frq.empty() && line_str.find("GLONASS SLOT / FRQ #", 59) != std::string::npos)
                {
                    line_slot_frq = std::string(line_str);
                }
        }
    std::string expected_str("R    4 C1C L1C D1C S1C                                      SYS / # / OBS TYPES ");
    std::string expected_slot_frq(" 27 R01  1 R02 -4 R03  5 R04  6 R05  1 R06 -4 R07  5 R08  6 GLONASS SLOT / FRQ #");
    EXPECT_EQ(0, expected_str.compare(line_aux));
    EXPECT_EQ(0, expected_slot_frq.compare(line_slot_frq));
    fstr.close();
}


TEST_F(RinexPrinterTest, MixedObsHeader)
{
    std::string line_aux;
    std::string line_aux2;
    std::string line_str;
    bool no_more_finds = false;
    auto eph_gal = Galileo_Ephemeris();
    auto eph_gps = Gps_Ephemeris();
    eph_gal.PRN = 1;
    eph_gps.PRN = 1;
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C | GAL_1B | GAL_E5a;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);
    pvt_solution->galileo_ephemeris_map[1] = std::move(eph_gal);

    pvt_solution->gps_ephemeris_map[1] = std::move(eph_gps);

    std::map<int, Gnss_Synchro> gnss_observables_map;
    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.PRN = 1;
    gnss_observables_map[1] = gs;
    gnss_observables_map[2] = std::move(gs);

    auto rp = make_rinex_printer(signal_enabled_flags);

    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    std::string obsfile = rp->get_obsfilename();
    std::string navfile = rp->get_navfilename()[0];

    rp = nullptr;  // close the RINEX files so we can inspect them

    std::fstream fstr(obsfile.c_str(), std::fstream::in);

    fstr.seekg(0);
    int systems_found = 0;

    while (!fstr.eof())
        {
            std::getline(fstr, line_str);
            if (!no_more_finds)
                {
                    if (line_str.find("SYS / # / OBS TYPES", 59) != std::string::npos)
                        {
                            systems_found++;
                            if (systems_found == 1)
                                {
                                    line_aux = std::string(line_str);
                                }
                            if (systems_found == 2)
                                {
                                    line_aux2 = std::string(line_str);
                                    no_more_finds = true;
                                }
                        }
                }
        }

    std::string expected_str("G    4 C1C L1C D1C S1C                                      SYS / # / OBS TYPES ");
    std::string expected_str2("E   16 C1B L1B D1B S1B C1C L1C D1C S1C C5I L5I D5I S5I C5Q  SYS / # / OBS TYPES ");
    EXPECT_EQ(0, expected_str.compare(line_aux));
    EXPECT_EQ(0, expected_str2.compare(line_aux2));
    fstr.close();
}


TEST_F(RinexPrinterTest, MixedObsHeaderGpsGlo)
{
    std::string line_aux;
    std::string line_aux2;
    std::string line_str;
    bool no_more_finds = false;
    auto eph_glo = Glonass_Gnav_Ephemeris();
    auto eph_gps = Gps_Ephemeris();
    eph_glo.PRN = 1;
    eph_gps.PRN = 1;
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C | GLO_1G;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);
    pvt_solution->glonass_gnav_ephemeris_map[1] = std::move(eph_glo);

    pvt_solution->gps_ephemeris_map[1] = std::move(eph_gps);

    std::map<int, Gnss_Synchro> gnss_observables_map;
    Gnss_Synchro gs{};
    gs.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    gs.PRN = 1;
    gnss_observables_map[1] = gs;
    gnss_observables_map[2] = std::move(gs);

    auto rp = make_rinex_printer(signal_enabled_flags);

    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    std::string obsfile = rp->get_obsfilename();
    std::string navfile = rp->get_navfilename()[0];

    rp = nullptr;  // close the RINEX files so we can inspect them

    std::fstream fstr(obsfile.c_str(), std::fstream::in);

    fstr.seekg(0);

    int systems_found = 0;
    while (!fstr.eof())
        {
            std::getline(fstr, line_str);
            if (!no_more_finds)
                {
                    if (line_str.find("SYS / # / OBS TYPES", 59) != std::string::npos)
                        {
                            systems_found++;
                            if (systems_found == 1)
                                {
                                    line_aux = std::string(line_str);
                                }
                            if (systems_found == 2)
                                {
                                    line_aux2 = std::string(line_str);
                                    no_more_finds = true;
                                }
                        }
                }
        }

    std::string expected_str("G    4 C1C L1C D1C S1C                                      SYS / # / OBS TYPES ");
    std::string expected_str2("R    4 C1C L1C D1C S1C                                      SYS / # / OBS TYPES ");
    EXPECT_EQ(0, expected_str.compare(line_aux));
    EXPECT_EQ(0, expected_str2.compare(line_aux2));
    fstr.close();
}


TEST_F(RinexPrinterTest, GalileoObsLog)
{
    auto eph = Galileo_Ephemeris();
    eph.PRN = 1;
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GAL_1B;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);
    pvt_solution->galileo_ephemeris_map[1] = eph;
    std::map<int, Gnss_Synchro> gnss_observables_map;

    Gnss_Synchro gs1 = Gnss_Synchro();
    gs1.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs2 = Gnss_Synchro();
    gs2.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs3 = Gnss_Synchro();
    gs3.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs4 = Gnss_Synchro();
    gs4.tracking_component = Gnss_Synchro::TrackingComponent::Data;

    std::string sys = "E";
    gs1.System = *sys.c_str();
    gs2.System = *sys.c_str();
    gs3.System = *sys.c_str();
    gs4.System = *sys.c_str();

    std::string sig = "1B";
    std::memcpy(static_cast<void*>(gs1.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs2.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs3.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs4.Signal), sig.c_str(), 3);

    gs1.PRN = 3;
    gs2.PRN = 8;
    gs3.PRN = 10;
    gs4.PRN = 22;

    gs1.Flag_valid_pseudorange = true;
    gs2.Flag_valid_pseudorange = true;
    gs3.Flag_valid_pseudorange = true;
    gs4.Flag_valid_pseudorange = true;

    gs4.Pseudorange_m = 22000000;
    gs4.Carrier_phase_rads = 23.4;
    gs4.Carrier_Doppler_hz = 1534;
    gs4.CN0_dB_hz = 42;

    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(1, gs1));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(2, gs2));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(3, gs3));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(4, gs4));

    auto rp = make_rinex_printer(signal_enabled_flags);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    std::string obsfile = rp->get_obsfilename();
    std::string navfile = rp->get_navfilename()[0];

    rp = nullptr;  // close the RINEX files so we can inspect them

    std::string line_epoch;
    std::string line_sat;
    find_obs_record_lines(obsfile, "E22", line_epoch, line_sat);

    std::string expected_epoch = "> 1999 08 22 00 00 00.0000000  0  4                                             ";
    std::string expected_sat("E22  22000000.000 7         3.724 7      1534.000 7        42.000                                                                  ");
    EXPECT_EQ(0, expected_epoch.compare(line_epoch));
    EXPECT_EQ(0, expected_sat.compare(line_sat));
}


TEST_F(RinexPrinterTest, GlonassObsLog)
{
    auto eph = Glonass_Gnav_Ephemeris();
    eph.PRN = 22;
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GLO_1G;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);
    pvt_solution->glonass_gnav_ephemeris_map[1] = eph;
    std::map<int, Gnss_Synchro> gnss_observables_map;

    Gnss_Synchro gs1 = Gnss_Synchro();
    gs1.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs2 = Gnss_Synchro();
    gs2.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs3 = Gnss_Synchro();
    gs3.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs4 = Gnss_Synchro();
    gs4.tracking_component = Gnss_Synchro::TrackingComponent::Data;

    std::string sys = "R";
    gs1.System = *sys.c_str();
    gs2.System = *sys.c_str();
    gs3.System = *sys.c_str();
    gs4.System = *sys.c_str();

    std::string sig = "1G";
    std::memcpy(reinterpret_cast<void*>(gs1.Signal), sig.c_str(), 3);
    std::memcpy(reinterpret_cast<void*>(gs2.Signal), sig.c_str(), 3);
    std::memcpy(reinterpret_cast<void*>(gs3.Signal), sig.c_str(), 3);
    std::memcpy(reinterpret_cast<void*>(gs4.Signal), sig.c_str(), 3);

    gs1.PRN = 3;
    gs2.PRN = 8;
    gs3.PRN = 10;
    gs4.PRN = 22;

    gs1.Flag_valid_pseudorange = true;
    gs2.Flag_valid_pseudorange = true;
    gs3.Flag_valid_pseudorange = true;
    gs4.Flag_valid_pseudorange = true;

    gs4.Pseudorange_m = 22000000;
    gs4.Carrier_phase_rads = 23.4;
    gs4.Carrier_Doppler_hz = 1534;
    gs4.CN0_dB_hz = 42;

    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(1, gs1));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(2, gs2));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(3, gs3));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(4, gs4));

    auto rp = make_rinex_printer(signal_enabled_flags);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    std::string obsfile = rp->get_obsfilename();
    std::string navfile = rp->get_navfilename()[0];

    rp = nullptr;  // close the RINEX files so we can inspect them

    std::string line_epoch;
    std::string line_sat;
    find_obs_record_lines(obsfile, "R22", line_epoch, line_sat);

    std::string expected_epoch = "> 1972 12 31 00 00 00.0000000  0  4                                             ";
    std::string expected_sat("R22  22000000.000 7         3.724 7      1534.000 7        42.000               ");
    EXPECT_EQ(0, expected_epoch.compare(line_epoch));
    EXPECT_EQ(0, expected_sat.compare(line_sat));
}


TEST_F(RinexPrinterTest, GpsObsLogDualBand)
{
    auto eph = Gps_Ephemeris();
    auto eph_cnav = Gps_CNAV_Ephemeris();
    eph.PRN = 1;
    eph_cnav.PRN = 1;
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C | GPS_2S;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);
    pvt_solution->gps_ephemeris_map[1] = std::move(eph);
    pvt_solution->gps_cnav_ephemeris_map[1] = std::move(eph_cnav);
    std::map<int, Gnss_Synchro> gnss_observables_map;

    Gnss_Synchro gs1 = Gnss_Synchro();
    gs1.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs2 = Gnss_Synchro();
    gs2.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs3 = Gnss_Synchro();
    gs3.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs4 = Gnss_Synchro();
    gs4.tracking_component = Gnss_Synchro::TrackingComponent::Data;

    std::string sys = "G";
    gs1.System = *sys.c_str();
    gs2.System = *sys.c_str();
    gs3.System = *sys.c_str();
    gs4.System = *sys.c_str();

    std::string sig = "1C";
    std::memcpy(static_cast<void*>(gs1.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs2.Signal), sig.c_str(), 3);

    sig = "2S";
    std::memcpy(static_cast<void*>(gs3.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs4.Signal), sig.c_str(), 3);

    gs1.PRN = 3;
    gs2.PRN = 8;
    gs3.PRN = 7;
    gs4.PRN = 8;

    gs1.Flag_valid_pseudorange = true;
    gs2.Flag_valid_pseudorange = true;
    gs3.Flag_valid_pseudorange = true;
    gs4.Flag_valid_pseudorange = true;

    gs2.Pseudorange_m = 22000002.1;
    gs2.Carrier_phase_rads = 45.4;
    gs2.Carrier_Doppler_hz = 321;
    gs2.CN0_dB_hz = 39;

    gs4.Pseudorange_m = 22000000;
    gs4.Carrier_phase_rads = 23.4;
    gs4.Carrier_Doppler_hz = 1534;
    gs4.CN0_dB_hz = 42;

    gs3.Pseudorange_m = 22000007;
    gs3.Carrier_phase_rads = -23.4;
    gs3.Carrier_Doppler_hz = -1534;
    gs3.CN0_dB_hz = 47;

    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(1, gs1));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(2, gs2));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(3, gs3));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(4, gs4));

    auto rp = make_rinex_printer(signal_enabled_flags);
    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    std::string obsfile = rp->get_obsfilename();
    std::string navfile = rp->get_navfilename()[0];

    rp = nullptr;  // close the RINEX files so we can inspect them

    std::string line_epoch;
    std::string line_sat;
    find_obs_record_lines(obsfile, "G08", line_epoch, line_sat);

    std::string expected_epoch = "> 2019 04 14 00 00 00.0000000  0  3                                             ";
    std::string expected_sat("G08  22000002.100 6         7.226 6       321.000 6        39.000    22000000.000 7         3.724 7      1534.000 7        42.000  ");
    EXPECT_EQ(0, expected_epoch.compare(line_epoch));
    EXPECT_EQ(0, expected_sat.compare(line_sat));
}


TEST_F(RinexPrinterTest, GalileoObsLogDualBand)
{
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GAL_1B | GAL_E5a;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);
    auto eph = Galileo_Ephemeris();
    eph.PRN = 1;
    pvt_solution->galileo_ephemeris_map[1] = eph;

    std::map<int, Gnss_Synchro> gnss_observables_map;
    Gnss_Synchro gs1 = Gnss_Synchro();
    gs1.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs2 = Gnss_Synchro();
    gs2.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs3 = Gnss_Synchro();
    gs3.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs4 = Gnss_Synchro();
    gs4.tracking_component = Gnss_Synchro::TrackingComponent::Data;

    std::string sys = "E";
    gs1.System = *sys.c_str();
    gs2.System = *sys.c_str();
    gs3.System = *sys.c_str();
    gs4.System = *sys.c_str();

    std::string sig = "1B";
    std::memcpy(static_cast<void*>(gs1.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs2.Signal), sig.c_str(), 3);

    sig = "5X";
    std::memcpy(static_cast<void*>(gs3.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs4.Signal), sig.c_str(), 3);

    gs1.PRN = 3;
    gs2.PRN = 8;
    gs3.PRN = 3;
    gs4.PRN = 8;

    gs1.Flag_valid_pseudorange = true;
    gs2.Flag_valid_pseudorange = true;
    gs3.Flag_valid_pseudorange = true;
    gs4.Flag_valid_pseudorange = true;

    gs2.Pseudorange_m = 22000002.1;
    gs2.Carrier_phase_rads = 45.4;
    gs2.Carrier_Doppler_hz = 321;
    gs2.CN0_dB_hz = 39;

    gs3.Pseudorange_m = 22000003.3;
    gs3.Carrier_phase_rads = 43.3;
    gs3.Carrier_Doppler_hz = -321;
    gs3.CN0_dB_hz = 40;

    gs4.Pseudorange_m = 22000000;
    gs4.Carrier_phase_rads = 23.4;
    gs4.Carrier_Doppler_hz = 1534;
    gs4.CN0_dB_hz = 42;

    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(1, gs1));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(2, gs2));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(3, gs3));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(4, gs4));

    auto rp = make_rinex_printer(signal_enabled_flags);

    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    std::string obsfile = rp->get_obsfilename();
    std::string navfile = rp->get_navfilename()[0];

    rp = nullptr;  // close the RINEX files so we can inspect them

    std::string line_epoch;
    std::string line_sat;
    find_obs_record_lines(obsfile, "E08", line_epoch, line_sat);

    std::string expected_epoch = "> 1999 08 22 00 00 00.0000000  0  2                                             ";
    std::string expected_sat("E08  22000002.100 6         7.226 6       321.000 6        39.000                                                                    22000000.000 7         3.724 7      1534.000 7        42.000                                                                  ");
    EXPECT_EQ(0, expected_epoch.compare(line_epoch));
    EXPECT_EQ(0, expected_sat.compare(line_sat));
}


TEST_F(RinexPrinterTest, MixedObsLog)
{
    auto eph_gps = Gps_Ephemeris();
    auto eph_gal = Galileo_Ephemeris();
    eph_gps.PRN = 1;
    eph_gal.PRN = 1;
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C | GAL_1B | GAL_E5a;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);
    pvt_solution->gps_ephemeris_map[1] = std::move(eph_gps);
    pvt_solution->galileo_ephemeris_map[1] = std::move(eph_gal);
    std::map<int, Gnss_Synchro> gnss_observables_map;

    Gnss_Synchro gs1 = Gnss_Synchro();
    gs1.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs2 = Gnss_Synchro();
    gs2.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs3 = Gnss_Synchro();
    gs3.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs4 = Gnss_Synchro();
    gs4.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs5 = Gnss_Synchro();
    gs5.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs6 = Gnss_Synchro();
    gs6.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs7 = Gnss_Synchro();
    gs7.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs8 = Gnss_Synchro();
    gs8.tracking_component = Gnss_Synchro::TrackingComponent::Data;

    std::string sys = "G";
    gs1.System = *sys.c_str();
    gs2.System = *sys.c_str();
    gs3.System = *sys.c_str();
    gs4.System = *sys.c_str();

    sys = "E";
    gs5.System = *sys.c_str();
    gs6.System = *sys.c_str();
    gs7.System = *sys.c_str();
    gs8.System = *sys.c_str();

    std::string sig = "1C";
    std::memcpy(static_cast<void*>(gs1.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs2.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs3.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs4.Signal), sig.c_str(), 3);

    sig = "5X";
    std::memcpy(static_cast<void*>(gs5.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs6.Signal), sig.c_str(), 3);

    sig = "1B";
    std::memcpy(static_cast<void*>(gs7.Signal), sig.c_str(), 3);
    std::memcpy(static_cast<void*>(gs8.Signal), sig.c_str(), 3);

    gs1.PRN = 3;
    gs2.PRN = 8;
    gs3.PRN = 14;
    gs4.PRN = 16;
    gs5.PRN = 3;
    gs6.PRN = 16;
    gs7.PRN = 14;
    gs8.PRN = 16;

    gs1.Flag_valid_pseudorange = true;
    gs2.Flag_valid_pseudorange = true;
    gs3.Flag_valid_pseudorange = true;
    gs4.Flag_valid_pseudorange = true;
    gs5.Flag_valid_pseudorange = true;
    gs6.Flag_valid_pseudorange = true;
    gs7.Flag_valid_pseudorange = true;
    gs8.Flag_valid_pseudorange = true;

    gs2.Pseudorange_m = 22000002.1;
    gs2.Carrier_phase_rads = 45.4;
    gs2.Carrier_Doppler_hz = 321;
    gs2.CN0_dB_hz = 39;

    gs4.Pseudorange_m = 22000000;
    gs4.Carrier_phase_rads = 23.4;
    gs4.Carrier_Doppler_hz = -1534;
    gs4.CN0_dB_hz = 40;

    gs6.Pseudorange_m = 22000000;
    gs6.Carrier_phase_rads = 52.1;
    gs6.Carrier_Doppler_hz = 1534;
    gs6.CN0_dB_hz = 41;

    gs8.Pseudorange_m = 22000000;
    gs8.Carrier_phase_rads = 0.8;
    gs8.Carrier_Doppler_hz = -20;
    gs8.CN0_dB_hz = 42;

    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(1, gs1));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(2, gs2));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(3, gs3));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(4, gs4));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(5, gs5));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(6, gs6));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(7, gs7));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(8, gs8));

    auto rp = make_rinex_printer(signal_enabled_flags);

    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    std::string obsfile = rp->get_obsfilename();
    std::string navfile = rp->get_navfilename()[0];

    rp = nullptr;  // close the RINEX files so we can inspect them

    std::string line_epoch;
    std::string line_sat;
    find_obs_record_lines(obsfile, "E16", line_epoch, line_sat);

    std::string expected_epoch = "> 2019 04 14 00 00 00.0000000  0  7                                             ";
    std::string expected_sat("E16  22000000.000 7         0.127 7       -20.000 7        42.000                                                                    22000000.000 6         8.292 6      1534.000 6        41.000                                                                  ");
    EXPECT_EQ(0, expected_epoch.compare(line_epoch));
    EXPECT_EQ(0, expected_sat.compare(line_sat));
}


TEST_F(RinexPrinterTest, MixedObsLogGpsGlo)
{
    auto eph_gps = Gps_Ephemeris();
    auto eph_glo = Glonass_Gnav_Ephemeris();
    eph_gps.PRN = 1;
    eph_glo.PRN = 1;
    Pvt_Conf conf;
    conf.use_e6_for_pvt = false;
    const auto signal_enabled_flags = GPS_1C | GLO_1G | GLO_2G;
    auto pvt_solution = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", signal_enabled_flags, false, false);
    pvt_solution->gps_ephemeris_map[1] = std::move(eph_gps);
    pvt_solution->glonass_gnav_ephemeris_map[1] = std::move(eph_glo);
    std::map<int, Gnss_Synchro> gnss_observables_map;

    Gnss_Synchro gs1 = Gnss_Synchro();
    gs1.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs2 = Gnss_Synchro();
    gs2.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs3 = Gnss_Synchro();
    gs3.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs4 = Gnss_Synchro();
    gs4.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs5 = Gnss_Synchro();
    gs5.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs6 = Gnss_Synchro();
    gs6.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs7 = Gnss_Synchro();
    gs7.tracking_component = Gnss_Synchro::TrackingComponent::Data;
    Gnss_Synchro gs8 = Gnss_Synchro();
    gs8.tracking_component = Gnss_Synchro::TrackingComponent::Data;

    std::string sys = "G";
    gs1.System = *sys.c_str();
    gs2.System = *sys.c_str();
    gs3.System = *sys.c_str();
    gs4.System = *sys.c_str();

    sys = "R";
    gs5.System = *sys.c_str();
    gs6.System = *sys.c_str();
    gs7.System = *sys.c_str();
    gs8.System = *sys.c_str();

    std::string sig = "1C";
    std::memcpy(reinterpret_cast<void*>(gs1.Signal), sig.c_str(), 3);
    std::memcpy(reinterpret_cast<void*>(gs2.Signal), sig.c_str(), 3);
    std::memcpy(reinterpret_cast<void*>(gs3.Signal), sig.c_str(), 3);
    std::memcpy(reinterpret_cast<void*>(gs4.Signal), sig.c_str(), 3);

    sig = "1G";
    std::memcpy(reinterpret_cast<void*>(gs5.Signal), sig.c_str(), 3);
    std::memcpy(reinterpret_cast<void*>(gs6.Signal), sig.c_str(), 3);
    std::memcpy(reinterpret_cast<void*>(gs7.Signal), sig.c_str(), 3);

    sig = "2G";
    std::memcpy(reinterpret_cast<void*>(gs8.Signal), sig.c_str(), 3);

    gs1.PRN = 3;
    gs2.PRN = 8;
    gs3.PRN = 14;
    gs4.PRN = 16;
    gs5.PRN = 3;
    gs6.PRN = 16;
    gs7.PRN = 14;
    gs8.PRN = 16;

    gs1.Flag_valid_pseudorange = true;
    gs2.Flag_valid_pseudorange = true;
    gs3.Flag_valid_pseudorange = true;
    gs4.Flag_valid_pseudorange = true;
    gs5.Flag_valid_pseudorange = true;
    gs6.Flag_valid_pseudorange = true;
    gs7.Flag_valid_pseudorange = true;
    gs8.Flag_valid_pseudorange = true;

    gs2.Pseudorange_m = 22000002.1;
    gs2.Carrier_phase_rads = 45.4;
    gs2.Carrier_Doppler_hz = 321;
    gs2.CN0_dB_hz = 39;

    gs4.Pseudorange_m = 22000000;
    gs4.Carrier_phase_rads = 23.4;
    gs4.Carrier_Doppler_hz = -1534;
    gs4.CN0_dB_hz = 40;

    gs6.Pseudorange_m = 22000000;
    gs6.Carrier_phase_rads = 52.1;
    gs6.Carrier_Doppler_hz = 1534;
    gs6.CN0_dB_hz = 41;

    gs8.Pseudorange_m = 22000000;
    gs8.Carrier_phase_rads = 0.8;
    gs8.Carrier_Doppler_hz = -20;
    gs8.CN0_dB_hz = 42;

    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(1, gs1));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(2, gs2));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(3, gs3));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(4, gs4));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(5, gs5));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(6, gs6));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(7, gs7));
    gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(8, gs8));

    auto rp = make_rinex_printer(signal_enabled_flags);

    rp->print_rinex_annotation(pvt_solution.get(), gnss_observables_map, 0.0, true);

    std::string obsfile = rp->get_obsfilename();
    std::string navfile = rp->get_navfilename()[0];

    rp = nullptr;  // close the RINEX files so we can inspect them

    std::string line_epoch;
    std::string line_sat;
    find_obs_record_lines(obsfile, "R16", line_epoch, line_sat);

    std::string expected_epoch = "> 2019 04 14 00 00 00.0000000  0  7                                             ";
    std::string expected_sat("R16  22000000.000 6         8.292 6      1534.000 6        41.000    22000000.000 7         0.127 7       -20.000 7        42.000  ");
    EXPECT_EQ(0, expected_epoch.compare(line_epoch));
    EXPECT_EQ(0, expected_sat.compare(line_sat));
}


TEST_F(RinexPrinterTest, TrackingComponentsHaveDistinctColumnsAcrossSupportedVersions)
{
    struct Case
    {
        char system;
        const char* signal;
        uint32_t flags;
        const char* data;
        const char* pilot;
    };
    const Case cases[] = {
        {'G', "L5", GPS_1C | GPS_L5, "5I", "5Q"},
        {'G', "1S", GPS_1C | GPS_L1C, "1S", "1L"},
        {'E', "1B", GAL_1B, "1B", "1C"},
        {'E', "5X", GAL_E5a, "5I", "5Q"},
        {'E', "7X", GAL_E5b, "7I", "7Q"},
        {'E', "E6", GAL_E6, "6B", "6C"},
        {'C', "1D", BDS_B1C, "1D", "1P"},
        {'C', "5D", BDS_B2A, "5D", "5P"},
        {'J', "J5", QZS_J1 | QZS_J5, "5I", "5Q"}};
    for (const auto& test : cases)
        {
            for (const int version : {2, 3, 4})
                {
                    SCOPED_TRACE(std::string(1, test.system) + test.signal + " version " + std::to_string(version));
                    Pvt_Conf conf;
                    auto solver = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", test.flags, false, false);
                    Gps_Ephemeris gps;
                    gps.PRN = 1;
                    gps.WN = 200;
                    solver->gps_ephemeris_map[1] = gps;
                    Gps_CNAV_Ephemeris cnav;
                    cnav.PRN = 1;
                    cnav.WN = 2200;
                    solver->gps_cnav_ephemeris_map[1] = cnav;
                    Gps_CNAV2_Ephemeris cnav2;
                    cnav2.PRN = 1;
                    cnav2.WN = 2200;
                    solver->gps_cnav2_ephemeris_map[1] = cnav2;
                    Galileo_Ephemeris gal;
                    gal.PRN = 1;
                    gal.WN = 1200;
                    solver->galileo_ephemeris_map[1] = gal;
                    Beidou_Dnav_Ephemeris bds;
                    bds.PRN = 1;
                    bds.WN = 800;
                    solver->beidou_dnav_ephemeris_map[1] = bds;

                    Gnss_Synchro data;
                    data.System = test.system;
                    std::copy_n(test.signal, 3, data.Signal);
                    data.PRN = test.system == 'J' ? 193 : 1;
                    data.tracking_component = Gnss_Synchro::TrackingComponent::Data;
                    data.Flag_valid_pseudorange = true;
                    data.Pseudorange_m = 22000000.0;
                    data.Carrier_phase_rads = 100.25 * TWO_PI;
                    data.Carrier_Doppler_hz = -123.0;
                    data.CN0_dB_hz = 42.0;
                    Gnss_Synchro pilot = data;
                    pilot.tracking_component = Gnss_Synchro::TrackingComponent::Pilot;
                    pilot.Pseudorange_m += 10.0;
                    pilot.Carrier_phase_rads += 2.0 * TWO_PI;
                    for (const auto& measurement : {data, pilot})
                        {
                            obsd_t converted{};
                            insert_obs_to_rtklib(converted, measurement, 2200, 0);
                            const char* expected_code = measurement.tracking_component == Gnss_Synchro::TrackingComponent::Pilot ? test.pilot : test.data;
                            EXPECT_STREQ(expected_code, code2obs(converted.code[0], nullptr));
                            EXPECT_DOUBLE_EQ(measurement.Pseudorange_m, converted.P[0]);
                            EXPECT_DOUBLE_EQ(measurement.Carrier_phase_rads / TWO_PI, converted.L[0]);
                        }
                    Gnss_Synchro unknown = data;
                    unknown.PRN++;
                    unknown.tracking_component = Gnss_Synchro::TrackingComponent::Unknown;
                    auto printer = make_rinex_printer(test.flags, version);
                    printer->print_rinex_annotation(solver.get(), {{0, data}, {2, unknown}}, 0.0, true);
                    printer->print_rinex_annotation(solver.get(), {{0, data}, {1, pilot}}, 1.0, true);
                    const auto filename = printer->get_obsfilename();
                    printer.reset();

                    std::ifstream input(filename);
                    std::vector<std::string> types;
                    std::vector<std::string> records;
                    std::vector<std::string> phase_codes;
                    std::vector<std::string> phase_corrections;
                    std::string line;
                    ASSERT_TRUE(static_cast<bool>(std::getline(input, line)));
                    EXPECT_DOUBLE_EQ(version == 4 || test.system == 'C' ? 4.02 : 3.02, std::stod(line.substr(0, 9)));
                    char header_system = '\0';
                    bool header = true;
                    while (std::getline(input, line))
                        {
                            if (header && line.find("SYS / # / OBS TYPES", 60) != std::string::npos)
                                {
                                    if (line[0] != ' ')
                                        {
                                            header_system = line[0];
                                        }
                                    if (header_system == test.system)
                                        {
                                            for (size_t pos = 7; pos + 3 <= 60; pos += 4)
                                                {
                                                    if (line[pos] != ' ')
                                                        {
                                                            types.push_back(line.substr(pos, 3));
                                                        }
                                                }
                                        }
                                }
                            if (header && line[0] == test.system && line.find("SYS / PHASE SHIFT", 60) != std::string::npos)
                                {
                                    EXPECT_EQ(80U, line.size());
                                    phase_codes.push_back(line.substr(2, 3));
                                    phase_corrections.push_back(line.substr(6, 8));
                                }
                            if (header && line.find("END OF HEADER", 60) != std::string::npos)
                                {
                                    header = false;
                                }
                            else if (!header && line[0] == test.system)
                                {
                                    records.push_back(line);
                                }
                        }
                    ASSERT_EQ(2U, records.size());  // Unknown component was not mislabeled.
                    if (version == 4 || test.system == 'C')
                        {
                            // RINEX 4.02 deprecates the record
                            EXPECT_TRUE(phase_codes.empty());
                        }
                    else
                        {
                            // RINEX 3.02: blank for the reference signal of the band, zero for those aligned to it
                            const auto data_phase = std::find(phase_codes.begin(), phase_codes.end(), std::string("L") + test.data);
                            const auto pilot_phase = std::find(phase_codes.begin(), phase_codes.end(), std::string("L") + test.pilot);
                            ASSERT_NE(phase_codes.end(), data_phase);
                            ASSERT_NE(phase_codes.end(), pilot_phase);
                            const bool data_is_reference = std::string(test.signal) != "1S";  // the reference of GPS L1C is L1 C/A
                            EXPECT_EQ(data_is_reference ? std::string(8, ' ') : std::string(" 0.00000"), phase_corrections[std::distance(phase_codes.begin(), data_phase)]);
                            EXPECT_EQ(std::string(" 0.00000"), phase_corrections[std::distance(phase_codes.begin(), pilot_phase)]);
                        }
                    const auto data_type = std::find(types.begin(), types.end(), std::string("C") + test.data);
                    const auto pilot_type = std::find(types.begin(), types.end(), std::string("C") + test.pilot);
                    ASSERT_NE(types.end(), data_type);
                    ASSERT_NE(types.end(), pilot_type);
                    const size_t data_pos = 3 + 16 * std::distance(types.begin(), data_type);
                    const size_t pilot_pos = 3 + 16 * std::distance(types.begin(), pilot_type);
                    EXPECT_DOUBLE_EQ(data.Pseudorange_m, std::stod(records[0].substr(data_pos, 14)));
                    EXPECT_EQ(std::string(64, ' '), records[0].substr(pilot_pos, 64));
                    EXPECT_DOUBLE_EQ(data.Pseudorange_m, std::stod(records[1].substr(data_pos, 14)));
                    EXPECT_DOUBLE_EQ(pilot.Pseudorange_m, std::stod(records[1].substr(pilot_pos, 14)));
                    EXPECT_DOUBLE_EQ(100.25, std::stod(records[1].substr(data_pos + 16, 14)));
                    EXPECT_DOUBLE_EQ(102.25, std::stod(records[1].substr(pilot_pos + 16, 14)));
                }
        }
}


TEST_F(RinexPrinterTest, Rinex211KeepsFixedComponentObservationTypes)
{
    Pvt_Conf conf;
    auto solver = std::make_shared<Rtklib_Solver>(rtk, conf, "filename", GPS_1C, false, false);
    Gps_Ephemeris eph;
    eph.PRN = 1;
    eph.WN = 200;
    solver->gps_ephemeris_map[1] = eph;
    Gnss_Synchro observation;
    observation.System = 'G';
    std::memcpy(observation.Signal, "1C", 3);
    observation.PRN = 1;
    observation.Flag_valid_pseudorange = true;
    observation.Pseudorange_m = 22000000.0;
    auto printer = make_rinex_printer(GPS_1C, 2);
    printer->print_rinex_annotation(solver.get(), {{0, observation}}, 0.0, true);
    const auto filename = printer->get_obsfilename();
    printer.reset();
    std::ifstream input(filename);
    std::string line;
    ASSERT_TRUE(static_cast<bool>(std::getline(input, line)));
    EXPECT_DOUBLE_EQ(2.11, std::stod(line.substr(0, 9)));
    bool found_types = false;
    bool found_measurement = false;
    while (std::getline(input, line))
        {
            if (line.find("# / TYPES OF OBSERV", 60) != std::string::npos)
                {
                    found_types = true;
                    EXPECT_NE(std::string::npos, line.find("C1"));
                    EXPECT_NE(std::string::npos, line.find("L1"));
                }
            found_measurement = found_measurement || line.find("22000000.000") != std::string::npos;
        }
    EXPECT_TRUE(found_types);
    EXPECT_TRUE(found_measurement);
}
