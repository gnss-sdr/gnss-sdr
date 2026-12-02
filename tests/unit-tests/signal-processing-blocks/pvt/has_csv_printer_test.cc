/*!
 * \file has_csv_printer_test.cc
 * \brief Unit tests for the printer of Galileo HAS corrections in CSV files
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

#include "Galileo_CNAV.h"
#include "galileo_has_data.h"
#include "gnss_sdr_filesystem.h"
#include "gnss_sdr_make_unique.h"  // for std::make_unique in C++11
#include "has_csv_printer.h"
#include <gtest/gtest.h>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

// MT1 for GPS PRNs 3, 7 and 12 and Galileo PRNs 5 and 11, with code and phase
// biases for GPS L1 C/A and L5 I, and for Galileo E1-C, E5a-Q and E5b-Q, the
// latter restricted by a Cell Mask:
// - GPS PRN 7 has no radial orbit correction available,
// - GPS PRN 12 shall not be used (clock correction),
// - Galileo PRN 11 has neither in-track orbit nor clock corrections available,
// - some biases are not available.
class HasCsvPrinterTest : public ::testing::Test
{
protected:
    static constexpr uint32_t GALILEO_WEEK = 1380U;  // GPS week 2404
    static constexpr uint32_t TOW = 346205U;
    static constexpr uint16_t TOH = 600U;
    static constexpr uint8_t IOD_SET_ID = 3U;

    void SetUp() override
    {
        const auto stamp = std::chrono::high_resolution_clock::now().time_since_epoch().count();
        const auto* test_info = ::testing::UnitTest::GetInstance()->current_test_info();
        test_dir = fs::temp_directory_path() / ("has_csv_printer_test_" + std::string(test_info->name()) + "_" + std::to_string(stamp));
        fs::create_directories(test_dir);
    }

    void TearDown() override
    {
        errorlib::error_code ec;
        fs::remove_all(test_dir, ec);
    }

    std::unique_ptr<Has_Csv_Printer> make_printer() const
    {
        return std::make_unique<Has_Csv_Printer>(test_dir.string(), "HAS_test", false);
    }

    static uint64_t satellite_bit(int prn)
    {
        return uint64_t{1} << (HAS_MSG_NUMBER_SATELLITE_IDS - prn);  // MSB is PRN 1
    }

    static uint16_t signal_bit(int signal_index)
    {
        return static_cast<uint16_t>(1U << (HAS_MSG_NUMBER_SIGNAL_MASKS - 1 - signal_index));  // MSB is index 0
    }

    static Galileo_HAS_data make_message()
    {
        Galileo_HAS_data has_data;
        has_data.week = GALILEO_WEEK;
        has_data.tow = TOW;
        has_data.has_status = 1;
        has_data.header = mt1_header{};
        has_data.header.toh = TOH;
        has_data.header.mask_id = 1;
        has_data.header.iod_set_id = IOD_SET_ID;
        has_data.header.mask_flag = true;
        has_data.header.orbit_correction_flag = true;
        has_data.header.clock_fullset_flag = true;
        has_data.header.code_bias_flag = true;
        has_data.header.phase_bias_flag = true;

        has_data.Nsys = 2;
        has_data.gnss_id_mask = {HAS_MSG_GPS_SYSTEM, HAS_MSG_GALILEO_SYSTEM};
        has_data.satellite_mask = {satellite_bit(3) | satellite_bit(7) | satellite_bit(12),
            satellite_bit(5) | satellite_bit(11)};
        has_data.signal_mask = {static_cast<uint16_t>(signal_bit(0) | signal_bit(11)),
            static_cast<uint16_t>(signal_bit(1) | signal_bit(4) | signal_bit(7))};
        has_data.cell_mask_availability_flag = {false, true};
        has_data.cell_mask = {
            {{false, false}, {false, false}, {false, false}},  // ignored, since there is no Cell Mask for GPS
            {{true, true, false}, {false, true, true}}};       // E05: E1-C, E5a-Q; E11: E5a-Q, E5b-Q
        has_data.nav_message = {0, 0};

        has_data.validity_interval_index_orbit_corrections = 10;         // 300 s
        has_data.validity_interval_index_clock_fullset_corrections = 5;  // 60 s
        has_data.validity_interval_index_clock_subset_corrections = 2;   // 15 s
        has_data.validity_interval_index_code_bias_corrections = 11;     // 600 s
        has_data.validity_interval_index_phase_bias_corrections = 11;    // 600 s

        //                                 G03  G07  G12  E05  E11
        has_data.gnss_iod = {45, 46, 47, 300, 301};
        has_data.delta_radial = {100, -4096, -200, 40, 80};   // 0.0025 m
        has_data.delta_in_track = {-50, 10, 25, -12, -2048};  // 0.008 m
        has_data.delta_cross_track = {20, 3, -7, 30, -2};     // 0.008 m
        has_data.delta_clock_multiplier = {2, 1};
        has_data.delta_clock_correction = {-2048, 400, HAS_MSG_DELTA_CLOCK_DO_NOT_USE_RAW,
            -40, HAS_MSG_DELTA_CLOCK_UNAVAILABLE_RAW};  // 0.0025 m

        // Nsat x max(signals) as stored by the HAS message receiver, -1024 if not available or not transmitted
        has_data.code_bias = {{10, -5, -1024}, {-1024, 7, -1024}, {0, 1, -1024},
            {-15, 22, -1024}, {-1024, 30, -1024}};  // 0.02 m
        has_data.phase_bias = {{12, -3, -1024}, {0, 0, -1024}, {-1024, 50, -1024},
            {5, -1024, 99}, {99, -7, 100}};  // 0.01 cycles
        has_data.phase_discontinuity_indicator = {{0, 1, 0}, {2, 2, 0}, {0, 3, 0},
            {1, 1, 1}, {0, 2, 3}};
        return has_data;
    }

    // Clock subset for GPS PRNs 3 and 12, the latter not available, and for Galileo PRN 11
    static Galileo_HAS_data make_clock_subset_message()
    {
        Galileo_HAS_data has_data = make_message();
        has_data.tow = TOW + 10;
        has_data.header.toh = TOH + 10;
        has_data.header.mask_flag = false;
        has_data.header.orbit_correction_flag = false;
        has_data.header.clock_fullset_flag = false;
        has_data.header.clock_subset_flag = true;
        has_data.header.code_bias_flag = false;
        has_data.header.phase_bias_flag = false;
        has_data.Nsys_sub = 2;
        has_data.gnss_id_clock_subset = {HAS_MSG_GPS_SYSTEM, HAS_MSG_GALILEO_SYSTEM};
        has_data.satellite_submask = {0x5, 0x1};  // MSB first over the satellites of each system in the mask
        has_data.delta_clock_multiplier_clock_subset = {1, 3};
        has_data.delta_clock_correction_clock_subset = {{8, HAS_MSG_DELTA_CLOCK_UNAVAILABLE_RAW}, {-12}};
        return has_data;
    }

    static std::string read_file(const std::string& filename)
    {
        std::ifstream file(filename);
        std::stringstream content;
        content << file.rdbuf();
        return content.str();
    }

    static bool file_exists(const std::string& filename)
    {
        errorlib::error_code ec;
        return fs::exists(fs::path(filename), ec);
    }

    fs::path test_dir;
};


TEST_F(HasCsvPrinterTest, FileNames)
{
    auto printer = make_printer();
    const std::string base = (test_dir / "HAS_test").string();
    EXPECT_EQ(printer->get_orbit_filename(), base + "_has_orb.csv");
    EXPECT_EQ(printer->get_clock_filename(), base + "_has_clk.csv");
    EXPECT_EQ(printer->get_code_bias_filename(), base + "_has_cb.csv");
    EXPECT_EQ(printer->get_phase_bias_filename(), base + "_has_cp.csv");
}


TEST_F(HasCsvPrinterTest, OrbitCorrections)
{
    auto printer = make_printer();
    const Galileo_HAS_data has_data = make_message();
    ASSERT_TRUE(printer->print_message(&has_data));
    EXPECT_EQ(read_file(printer->get_orbit_filename()),
        "ToW,WN,ToH,IOD,maskID,gnssIOD,validity,gnssID,PRN,delta_radial,delta_in_track,delta_cross_track\n"
        "346205,2404,600,3,1,45,300,0,3,0.2500,-0.400,0.160\n"
        "346205,2404,600,3,1,46,300,0,7,nan,0.080,0.024\n"
        "346205,2404,600,3,1,47,300,0,12,-0.5000,0.200,-0.056\n"
        "346205,2404,600,3,1,300,300,2,5,0.1000,-0.096,0.240\n"
        "346205,2404,600,3,1,301,300,2,11,0.2000,nan,-0.016\n");
}


TEST_F(HasCsvPrinterTest, ClockFullsetAndSubsetCorrections)
{
    auto printer = make_printer();
    const Galileo_HAS_data has_data = make_message();
    const Galileo_HAS_data has_data_subset = make_clock_subset_message();
    ASSERT_TRUE(printer->print_message(&has_data));
    ASSERT_TRUE(printer->print_message(&has_data_subset));
    EXPECT_EQ(read_file(printer->get_clock_filename()),
        "ToW,WN,ToH,IOD,maskID,gnssIOD,validity,gnssID,PRN,multiplier,delta_clock_c0,status\n"
        "346205,2404,600,3,1,45,60,0,3,2,-5.1200,0\n"
        "346205,2404,600,3,1,46,60,0,7,2,1.0000,0\n"
        "346205,2404,600,3,1,47,60,0,12,2,0.0000,2\n"
        "346205,2404,600,3,1,300,60,2,5,1,-0.1000,0\n"
        "346205,2404,600,3,1,301,60,2,11,1,0.0000,1\n"
        "346215,2404,610,3,1,45,15,0,3,1,0.0200,0\n"
        "346215,2404,610,3,1,47,15,0,12,1,0.0000,1\n"
        "346215,2404,610,3,1,301,15,2,11,3,-0.0300,0\n");
}


TEST_F(HasCsvPrinterTest, CodeBiases)
{
    auto printer = make_printer();
    const Galileo_HAS_data has_data = make_message();
    ASSERT_TRUE(printer->print_message(&has_data));
    EXPECT_EQ(read_file(printer->get_code_bias_filename()),
        "ToW,WN,ToH,IOD,maskID,validity,gnssID,PRN,signal,code_bias,av_flag\n"
        "346205,2404,600,3,1,600,0,3,0,0.20,1\n"
        "346205,2404,600,3,1,600,0,3,11,-0.10,1\n"
        "346205,2404,600,3,1,600,0,7,0,0.00,0\n"
        "346205,2404,600,3,1,600,0,7,11,0.14,1\n"
        "346205,2404,600,3,1,600,0,12,0,0.00,1\n"
        "346205,2404,600,3,1,600,0,12,11,0.02,1\n"
        "346205,2404,600,3,1,600,2,5,1,-0.30,1\n"
        "346205,2404,600,3,1,600,2,5,4,0.44,1\n"
        "346205,2404,600,3,1,600,2,11,4,0.60,1\n"
        "346205,2404,600,3,1,600,2,11,7,0.00,0\n");
}


TEST_F(HasCsvPrinterTest, PhaseBiases)
{
    auto printer = make_printer();
    const Galileo_HAS_data has_data = make_message();
    ASSERT_TRUE(printer->print_message(&has_data));
    EXPECT_EQ(read_file(printer->get_phase_bias_filename()),
        "ToW,WN,ToH,IOD,maskID,validity,gnssID,PRN,signal,phase_bias,av_flag,phase_discontinuity_ind\n"
        "346205,2404,600,3,1,600,0,3,0,0.12,1,0\n"
        "346205,2404,600,3,1,600,0,3,11,-0.03,1,1\n"
        "346205,2404,600,3,1,600,0,7,0,0.00,1,2\n"
        "346205,2404,600,3,1,600,0,7,11,0.00,1,2\n"
        "346205,2404,600,3,1,600,0,12,0,0.00,0,0\n"
        "346205,2404,600,3,1,600,0,12,11,0.50,1,3\n"
        "346205,2404,600,3,1,600,2,5,1,0.05,1,1\n"
        "346205,2404,600,3,1,600,2,5,4,0.00,0,1\n"
        "346205,2404,600,3,1,600,2,11,4,-0.07,1,2\n"
        "346205,2404,600,3,1,600,2,11,7,1.00,1,3\n");
}


TEST_F(HasCsvPrinterTest, UnknownTimeAndValidity)
{
    auto printer = make_printer();
    Galileo_HAS_data has_data = make_message();
    has_data.week = GALILEO_HAS_INVALID_WEEK;
    has_data.tow = GALILEO_HAS_INVALID_TOW;
    has_data.validity_interval_index_orbit_corrections = 15;  // reserved
    has_data.gnss_iod.clear();
    has_data.header.clock_fullset_flag = false;
    has_data.header.code_bias_flag = false;
    has_data.header.phase_bias_flag = false;
    ASSERT_TRUE(printer->print_message(&has_data));
    const std::string content = read_file(printer->get_orbit_filename());
    EXPECT_NE(content.find("\n-1,-1,600,3,1,-1,-1,0,3,0.2500,-0.400,0.160\n"), std::string::npos) << content;
}


TEST_F(HasCsvPrinterTest, MessageWithoutCorrections)
{
    auto printer = make_printer();
    Galileo_HAS_data has_data = make_message();
    has_data.header.orbit_correction_flag = false;
    has_data.header.clock_fullset_flag = false;
    has_data.header.code_bias_flag = false;
    has_data.header.phase_bias_flag = false;
    EXPECT_FALSE(printer->print_message(&has_data));
    EXPECT_FALSE(printer->print_message(nullptr));
}


TEST_F(HasCsvPrinterTest, FilesWithoutCorrectionsAreRemoved)
{
    std::string orbit_filename;
    std::string clock_filename;
    std::string code_bias_filename;
    std::string phase_bias_filename;
    {
        auto printer = make_printer();
        orbit_filename = printer->get_orbit_filename();
        clock_filename = printer->get_clock_filename();
        code_bias_filename = printer->get_code_bias_filename();
        phase_bias_filename = printer->get_phase_bias_filename();
        EXPECT_TRUE(file_exists(clock_filename));  // with the header line
        const Galileo_HAS_data has_data = make_clock_subset_message();
        ASSERT_TRUE(printer->print_message(&has_data));
    }
    EXPECT_FALSE(file_exists(orbit_filename));
    EXPECT_TRUE(file_exists(clock_filename));
    EXPECT_FALSE(file_exists(code_bias_filename));
    EXPECT_FALSE(file_exists(phase_bias_filename));
}
