/*!
 * \file beidou_b3i_signal_replica_test.cc
 * \brief Unit tests for BeiDou B3I ranging-code generation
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
#include "beidou_b3i_signal_replica.h"
#include <gtest/gtest.h>
#include <array>
#include <cstdint>
#include <cstdio>
#include <string>

namespace
{
constexpr int B3I_CODE_LENGTH = 10230;

// Named distinctly from the other replica tests, which share this translation
// unit through tests/unit_tests_core.cc.
// Chip +1 is logic 1, as beidou_b3i_code_gen_int() writes it.
std::string chips_to_octal24_b3i(const std::array<int, B3I_CODE_LENGTH>& chips, int start)
{
    uint32_t v = 0;
    for (int i = 0; i < 24; i++)
        {
            v = (v << 1) | static_cast<uint32_t>(chips[start + i] > 0 ? 1 : 0);
        }
    char buf[9];
    std::snprintf(buf, sizeof(buf), "%08o", v);
    return {buf};
}

struct B3iReference
{
    int prn;
    const char* first24;     // chips 0-23
    const char* g1_reset24;  // chips 8178-8201, across the end of the first G1 period
    const char* last24;      // chips 10206-10229
};

// The ICD truncates the 13-stage G1 sequence to 8190 chips, and the code is
// G1 xor G2 over 10230 chips. Generated with PocketSDR's B3I code generator
// (gen_code_B3I() in src/sdr_code.c) and written in octal like the ICD tables
// of other BeiDou signals. Chips 8189 (0-based) and later depend on where G1
// is reset: a G1 period of 8189 chips gets every g1_reset24 and last24 value
// wrong.
const std::array<B3iReference, 63> B3I_REFERENCE = {{
    {1, "00051340", "04270002", "75217463"},
    {2, "12700750", "13770534", "70703761"},
    {3, "53412753", "33772560", "10175302"},
    {4, "10001216", "31210400", "72614757"},
    {5, "01661470", "43570073", "26707724"},
    {6, "66330754", "13777315", "06152112"},
    {7, "55000721", "30236640", "45425205"},
    {8, "20043176", "40625002", "35754507"},
    {9, "57750317", "30532776", "45326512"},
    {10, "11755374", "44254476", "32006316"},
    {11, "74240732", "77017612", "77714354"},
    {12, "41457017", "47532062", "70225163"},
    {13, "25547016", "64025266", "53520374"},
    {14, "46706544", "65042334", "71040240"},
    {15, "33472640", "62045563", "15177125"},
    {16, "60340233", "54347016", "72760367"},
    {17, "27156367", "73075346", "27552320"},
    {18, "62177315", "16143107", "34413545"},
    {19, "05271653", "55264253", "00423113"},
    {20, "41137326", "23006045", "70606764"},
    {21, "22755073", "36335136", "23764354"},
    {22, "53454260", "45566562", "06646246"},
    {23, "03136667", "65240145", "60057701"},
    {24, "56314442", "70046714", "73451131"},
    {25, "73216015", "34027550", "14533670"},
    {26, "32666156", "17425533", "71036054"},
    {27, "15111477", "31624644", "55235172"},
    {28, "56052524", "41726702", "41373140"},
    {29, "24134645", "14431205", "55000205"},
    {30, "00007411", "00020000", "31450470"},
    {31, "03446734", "73730162", "32500051"},
    {32, "33452305", "06155562", "31207212"},
    {33, "12532206", "62710525", "03257141"},
    {34, "26461623", "55235323", "16000660"},
    {35, "21323250", "75545055", "10463227"},
    {36, "64200406", "30033210", "22263137"},
    {37, "06255642", "44434312", "64642172"},
    {38, "75642554", "41777672", "57750633"},
    {39, "75421172", "12573661", "26410732"},
    {40, "43122534", "62226145", "17155631"},
    {41, "64770555", "26543237", "70734667"},
    {42, "31025002", "03201441", "77636035"},
    {43, "60444305", "45443022", "45050353"},
    {44, "34320051", "30771615", "41460435"},
    {45, "56615124", "20642730", "07462277"},
    {46, "27127752", "35301345", "01036736"},
    {47, "46032355", "62612301", "30574014"},
    {48, "73201456", "60057550", "00414015"},
    {49, "33274152", "53301553", "03106464"},
    {50, "62573676", "40333127", "27332444"},
    {51, "63302254", "57613154", "24142175"},
    {52, "03466271", "17620163", "16670366"},
    {53, "71774175", "45743477", "67764747"},
    {54, "67773620", "75237377", "76676203"},
    {55, "46514557", "70132324", "26664757"},
    {56, "47313361", "07752354", "45123142"},
    {57, "70307726", "35357414", "61244636"},
    {58, "53057122", "35722542", "53134475"},
    {59, "44061074", "55626203", "41514005"},
    {60, "27332160", "06245355", "10641513"},
    {61, "76705536", "44657734", "66660666"},
    {62, "57315566", "36562754", "06367265"},
    {63, "43356551", "65052156", "72332155"},
}};
}  // namespace


TEST(BeidouB3iSignalReplicaTest, ChipsMatchReferenceForEveryPrn)
{
    for (const auto& ref : B3I_REFERENCE)
        {
            std::array<int, B3I_CODE_LENGTH> chips{};
            beidou_b3i_code_gen_int(chips, ref.prn, 0);
            EXPECT_EQ(chips_to_octal24_b3i(chips, 0), ref.first24) << "PRN " << ref.prn;
            EXPECT_EQ(chips_to_octal24_b3i(chips, 8178), ref.g1_reset24) << "PRN " << ref.prn;
            EXPECT_EQ(chips_to_octal24_b3i(chips, B3I_CODE_LENGTH - 24), ref.last24) << "PRN " << ref.prn;
        }
}


TEST(BeidouB3iSignalReplicaTest, ChipShiftRotatesTheCode)
{
    std::array<int, B3I_CODE_LENGTH> chips{};
    std::array<int, B3I_CODE_LENGTH> shifted{};
    beidou_b3i_code_gen_int(chips, 27, 0);
    beidou_b3i_code_gen_int(shifted, 27, 2041);
    int mismatches = 0;
    for (int i = 0; i < B3I_CODE_LENGTH; i++)
        {
            mismatches += shifted[i] != chips[(i + 2041) % B3I_CODE_LENGTH];
        }
    EXPECT_EQ(mismatches, 0);
}
