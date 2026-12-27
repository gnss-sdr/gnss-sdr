/*!
 * \file sbas_rtklib_corrections_test.cc
 * \brief Unit tests for feeding raw SBAS messages into RTKLIB correction state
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

#include "GNSS_MATH_CONSTANTS.h"
#include "SBAS_L1.h"
#include "rtklib_rtkcmn.h"
#include "rtklib_sbas.h"
#include "sbas_raw_message.h"
#include "sbas_rtklib_corrections.h"
#include <gtest/gtest.h>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace sbas_rtklib_corrections_test
{
void set_unsigned_bits(std::vector<uint8_t>& frame, int32_t position, int32_t length, uint32_t value)
{
    for (int32_t bit = 0; bit < length; ++bit)
        {
            const int32_t frame_bit = position + bit;
            const uint8_t mask = static_cast<uint8_t>(1U << (7 - frame_bit % 8));
            if ((value >> (length - bit - 1)) & 1U)
                {
                    frame[static_cast<size_t>(frame_bit / 8)] |= mask;
                }
            else
                {
                    frame[static_cast<size_t>(frame_bit / 8)] &= static_cast<uint8_t>(~mask);
                }
        }
}


void set_signed_bits(std::vector<uint8_t>& frame, int32_t position, int32_t length, int32_t value)
{
    set_unsigned_bits(frame, position, length, static_cast<uint32_t>(value));  // two's complement
}


std::vector<uint8_t> make_message(uint32_t type)
{
    std::vector<uint8_t> frame(SBAS_L1_MSG_LENGTH_BYTES, 0U);
    frame[0] = SBAS_L1_PREAMBLE_1;
    set_unsigned_bits(frame, 8, 6, type);
    return frame;
}


std::vector<uint8_t> frame_from_hex(const std::string& hex)
{
    std::vector<uint8_t> frame;
    for (size_t i = 0; i + 1 < hex.size(); i += 2)
        {
            frame.push_back(static_cast<uint8_t>(std::stoul(hex.substr(i, 2), nullptr, 16)));
        }
    return frame;
}


void expect_gps_time(gtime_t time, int expected_week, double expected_tow)
{
    int week = 0;
    const double tow = time2gpst(time, &week);
    EXPECT_EQ(week, expected_week);
    EXPECT_NEAR(tow, expected_tow, 1e-9);
}
}  // namespace sbas_rtklib_corrections_test


TEST(SbasRtklibCorrectionsTest, DecodesMasksAndFastCorrectionsWithGpsTime)
{
    using namespace sbas_rtklib_corrections_test;
    Sbas_Rtklib_Corrections corrections(136);

    auto mask_message = make_message(1);
    set_unsigned_bits(mask_message, 14, 1, 1);   // GPS PRN 1
    set_unsigned_bits(mask_message, 224, 2, 2);  // IODP
    corrections.push(Sbas_Raw_Message(99.0, 136, mask_message));
    corrections.update(2400, 100.0, 100.0);

    ASSERT_EQ(corrections.active_prn(), 136);
    ASSERT_EQ(corrections.satellite_corrections().iodp, 2);
    ASSERT_EQ(corrections.satellite_corrections().nsat, 1);
    EXPECT_EQ(corrections.satellite_corrections().sat[0].sat, satno(SYS_GPS, 1));

    auto fast_correction_message = make_message(2);
    set_unsigned_bits(fast_correction_message, 14, 2, 1);    // IODF
    set_unsigned_bits(fast_correction_message, 16, 2, 2);    // IODP
    set_unsigned_bits(fast_correction_message, 18, 12, 80);  // 80 * 0.125 m = 10 m
    set_unsigned_bits(fast_correction_message, 174, 4, 0);   // UDREI 0
    corrections.push(Sbas_Raw_Message(100.0, 136, fast_correction_message));
    corrections.update(2400, 101.0, 100.0);

    const auto& fast_correction = corrections.satellite_corrections().sat[0].fcorr;
    EXPECT_DOUBLE_EQ(fast_correction.prc, 10.0);
    EXPECT_EQ(fast_correction.udre, 1);
    EXPECT_EQ(fast_correction.iodf, 1);

    int correction_week = 0;
    const double correction_tow = time2gpst(fast_correction.t0, &correction_week);
    EXPECT_EQ(correction_week, 2400);
    EXPECT_NEAR(correction_tow, 101.0, 1e-9);

    auto long_correction_message = make_message(25);
    const int32_t half_positions[2] = {14, 120};
    for (const int32_t half_position : half_positions)
        {
            set_unsigned_bits(long_correction_message, half_position + 103, 2, 2);  // IODP
            const int32_t correction_positions[2] = {half_position + 1, half_position + 52};
            for (const int32_t correction_position : correction_positions)
                {
                    set_unsigned_bits(long_correction_message, correction_position, 6, 1);       // Mask slot 1
                    set_unsigned_bits(long_correction_message, correction_position + 6, 8, 7);   // IODE
                    set_unsigned_bits(long_correction_message, correction_position + 14, 9, 8);  // 1 m X offset
                }
        }
    corrections.push(Sbas_Raw_Message(102.0, 136, long_correction_message));
    corrections.update(2400, 102.0, 102.0);

    const auto& long_correction = corrections.satellite_corrections().sat[0].lcorr;
    EXPECT_EQ(long_correction.iode, 7);
    EXPECT_DOUBLE_EQ(long_correction.dpos[0], 1.0);

    nav_t navigation_data{};
    corrections.copy_to(navigation_data);
    EXPECT_DOUBLE_EQ(navigation_data.sbssat.sat[0].fcorr.prc, 10.0);
    EXPECT_EQ(navigation_data.ns, NSATSBS * 2);
    EXPECT_NE(navigation_data.seph, nullptr);
}


TEST(SbasRtklibCorrectionsTest, DecodesIonosphericGridDelay)
{
    using namespace sbas_rtklib_corrections_test;
    Sbas_Rtklib_Corrections corrections(136);

    auto igp_mask_message = make_message(18);
    set_unsigned_bits(igp_mask_message, 18, 4, 4);  // IGP band 4
    set_unsigned_bits(igp_mask_message, 22, 2, 1);  // IODI
    set_unsigned_bits(igp_mask_message, 24, 1, 1);  // First IGP in the band
    corrections.push(Sbas_Raw_Message(200.0, 136, igp_mask_message));
    corrections.update(2400, 200.0, 200.0);

    ASSERT_EQ(corrections.ionosphere_corrections()[4].iodi, 1);
    ASSERT_EQ(corrections.ionosphere_corrections()[4].nigp, 1);

    auto ionosphere_message = make_message(26);
    set_unsigned_bits(ionosphere_message, 14, 4, 4);   // IGP band 4
    set_unsigned_bits(ionosphere_message, 18, 4, 0);   // Block 0
    set_unsigned_bits(ionosphere_message, 22, 9, 40);  // 40 * 0.125 m = 5 m
    set_unsigned_bits(ionosphere_message, 31, 4, 2);   // GIVEI 2
    set_unsigned_bits(ionosphere_message, 217, 2, 1);  // IODI
    corrections.push(Sbas_Raw_Message(201.0, 136, ionosphere_message));
    corrections.update(2400, 201.0, 201.0);

    const auto& igp = corrections.ionosphere_corrections()[4].igp[0];
    EXPECT_FLOAT_EQ(igp.delay, 5.0F);
    EXPECT_EQ(igp.give, 3);
}


TEST(SbasRtklibCorrectionsTest, KeepsOneCorrectionStreamAndDefersFutureMessages)
{
    using namespace sbas_rtklib_corrections_test;
    Sbas_Rtklib_Corrections corrections;

    auto first_mask = make_message(1);
    set_unsigned_bits(first_mask, 14, 1, 1);
    set_unsigned_bits(first_mask, 224, 2, 1);
    corrections.push(Sbas_Raw_Message(10.0, 123, first_mask));

    auto other_mask = make_message(1);
    set_unsigned_bits(other_mask, 14, 1, 1);
    set_unsigned_bits(other_mask, 224, 2, 3);
    corrections.push(Sbas_Raw_Message(10.1, 136, other_mask));

    auto future_mask = make_message(1);
    set_unsigned_bits(future_mask, 14, 1, 1);
    set_unsigned_bits(future_mask, 224, 2, 2);
    corrections.push(Sbas_Raw_Message(12.0, 123, future_mask));

    corrections.update(2400, 10.0, 10.0);
    EXPECT_EQ(corrections.active_prn(), 123);
    EXPECT_EQ(corrections.satellite_corrections().iodp, 1);
    EXPECT_EQ(corrections.pending_messages(), 1U);

    corrections.update(2400, 12.0, 12.0);
    EXPECT_EQ(corrections.satellite_corrections().iodp, 2);
    EXPECT_EQ(corrections.pending_messages(), 0U);
}


TEST(SbasRtklibCorrectionsTest, ResolvesTruncatedWeekNumbers)
{
    EXPECT_EQ(sbsfullweek(365, 2413, 1024), 2413);
    EXPECT_EQ(sbsfullweek(109, 2413, 256), 2413);
    EXPECT_EQ(sbsfullweek(128, 2431, 256), 2432);
    EXPECT_EQ(sbsfullweek(126, 2431, 256), 2430);
    EXPECT_EQ(sbsfullweek(0, 2047, 1024), 2048);
    EXPECT_EQ(sbsfullweek(1023, 2048, 1024), 2047);
}


// MT12 broadcast by EGNOS PRN 121 in GPS week 2413, logged by a Septentrio
// receiver (GEORawL1) at TOW 225151 s, the end of the message.
TEST(SbasRtklibCorrectionsTest, DecodesEgnosNetworkTimeParameters)
{
    using namespace sbas_rtklib_corrections_test;
    Sbas_Rtklib_Corrections corrections(121);

    const auto frame = frame_from_hex("533000004000000064ddb44a241c499b7bf2da0000000000000000002e6aef80");
    corrections.push(Sbas_Raw_Message(225150.0, 121, frame));
    corrections.update(2413, 225150.0, 225150.0);

    const auto& utc = corrections.network_time_parameters();
    EXPECT_DOUBLE_EQ(utc.a1, 16 * TWO_N50);
    EXPECT_DOUBLE_EQ(utc.a0, 25 * TWO_N30);
    EXPECT_EQ(utc.tot, 225280);
    EXPECT_EQ(utc.wnt, 2413);
    EXPECT_EQ(utc.dt_ls, 18);
    EXPECT_EQ(utc.wn_lsf, 137);  // week 1929 modulo 256: the leap second at the end of 2016
    EXPECT_EQ(utc.dn, 7);
    EXPECT_EQ(utc.dt_lsf, 18);
    EXPECT_EQ(utc.utc_id, 3);  // UTC as operated by the BIPM
    EXPECT_EQ(utc.tow, 225150);
    EXPECT_EQ(utc.week, 2413);
    expect_gps_time(utc.tof, 2413, 225150.0);
}


// MT17 broadcast by EGNOS PRN 136 in GPS week 2413, logged by a Septentrio
// receiver (GEORawL1) at TOW 225259 s, the end of the message.
TEST(SbasRtklibCorrectionsTest, DecodesEgnosGeoAlmanacs)
{
    using namespace sbas_rtklib_corrections_test;
    Sbas_Rtklib_Corrections corrections(136);

    const auto frame = frame_from_hex("534479117e39e9ec000011022fc6c2c28000000000000000000000cd094e2ac0");
    corrections.push(Sbas_Raw_Message(225258.0, 136, frame));
    corrections.update(2413, 225258.0, 225258.0);

    const sbsalm_t* almanacs = corrections.geo_almanacs();
    const auto& prn121 = almanacs[121 - MINPRNSBS];
    EXPECT_EQ(prn121.prn, 121);
    EXPECT_EQ(prn121.data_id, 0);
    EXPECT_EQ(prn121.health, 0x11);  // EGNOS, ranging off
    EXPECT_DOUBLE_EQ(prn121.pos[0], 16156 * 2600.0);
    EXPECT_DOUBLE_EQ(prn121.pos[1], -1413 * 2600.0);
    EXPECT_DOUBLE_EQ(prn121.pos[2], 0.0);
    EXPECT_DOUBLE_EQ(prn121.vel[0], 0.0);
    EXPECT_DOUBLE_EQ(prn121.vel[1], 0.0);
    EXPECT_DOUBLE_EQ(prn121.vel[2], 0.0);
    expect_gps_time(prn121.t0, 2413, 225280.0);  // time of day 52480 s
    expect_gps_time(prn121.tof, 2413, 225258.0);
    EXPECT_NEAR(std::atan2(prn121.pos[1], prn121.pos[0]) * R2D, -5.0, 0.1);

    const auto& prn136 = almanacs[136 - MINPRNSBS];
    EXPECT_EQ(prn136.prn, 136);
    EXPECT_EQ(prn136.health, 0x11);
    EXPECT_DOUBLE_EQ(prn136.pos[0], 16155 * 2600.0);
    EXPECT_DOUBLE_EQ(prn136.pos[1], 1413 * 2600.0);
    EXPECT_NEAR(std::atan2(prn136.pos[1], prn136.pos[0]) * R2D, 5.0, 0.1);

    EXPECT_EQ(almanacs[123 - MINPRNSBS].prn, 0);
}


TEST(SbasRtklibCorrectionsTest, DecodesSignedFieldsWeekAndDayRollovers)
{
    using namespace sbas_rtklib_corrections_test;
    Sbas_Rtklib_Corrections corrections(130);

    auto utc_message = make_message(12);
    set_signed_bits(utc_message, 14, 24, -3);    // A1SNT
    set_signed_bits(utc_message, 38, 32, -100);  // A0SNT
    set_unsigned_bits(utc_message, 70, 8, 74);   // t0t = 74 * 4096 s
    set_unsigned_bits(utc_message, 78, 8, 128);  // WNt: week 2432 modulo 256
    set_signed_bits(utc_message, 86, 8, 18);     // delta t_LS
    set_unsigned_bits(utc_message, 94, 8, 130);  // WN_LSF
    set_unsigned_bits(utc_message, 102, 8, 7);   // DN
    set_signed_bits(utc_message, 110, 8, 19);    // delta t_LSF
    set_unsigned_bits(utc_message, 118, 3, 5);   // UTC(NTSC)
    set_unsigned_bits(utc_message, 121, 20, 302400);
    set_unsigned_bits(utc_message, 141, 10, 383);  // week 2431 modulo 1024
    corrections.push(Sbas_Raw_Message(302400.0, 130, utc_message));
    corrections.update(2431, 302400.0, 302400.0);

    const auto& utc = corrections.network_time_parameters();
    EXPECT_DOUBLE_EQ(utc.a1, -3 * TWO_N50);
    EXPECT_DOUBLE_EQ(utc.a0, -100 * TWO_N30);
    EXPECT_EQ(utc.tot, 303104);
    EXPECT_EQ(utc.wnt, 2432);
    EXPECT_EQ(utc.dt_ls, 18);
    EXPECT_EQ(utc.wn_lsf, 130);
    EXPECT_EQ(utc.dt_lsf, 19);
    EXPECT_EQ(utc.utc_id, 5);
    EXPECT_EQ(utc.week, 2431);
    EXPECT_EQ(utc.tow, 302400);

    // Received at 100 s of day 2: the almanacs apply at 86336 s of day 1
    auto almanac_message = make_message(17);
    set_unsigned_bits(almanac_message, 16, 8, 143);   // BDSBAS GEO PRN 143
    set_unsigned_bits(almanac_message, 24, 8, 0x50);  // BDSBAS, ranging on
    set_signed_bits(almanac_message, 32, 15, -5000);
    set_signed_bits(almanac_message, 47, 15, 15000);
    set_signed_bits(almanac_message, 62, 9, -10);
    set_signed_bits(almanac_message, 71, 3, -4);
    set_signed_bits(almanac_message, 74, 3, 3);
    set_signed_bits(almanac_message, 77, 4, -8);
    set_unsigned_bits(almanac_message, 83, 8, 0);       // second almanac unused
    set_unsigned_bits(almanac_message, 91, 8, 0xFF);    // ignored with PRN 0
    set_unsigned_bits(almanac_message, 150, 8, 200);    // third almanac out of the SBAS PRN range
    set_unsigned_bits(almanac_message, 215, 11, 1349);  // t0 = 86336 s
    corrections.push(Sbas_Raw_Message(172900.0, 130, almanac_message));
    corrections.update(2431, 172900.0, 172900.0);

    const sbsalm_t* almanacs = corrections.geo_almanacs();
    const auto& prn143 = almanacs[143 - MINPRNSBS];
    EXPECT_EQ(prn143.prn, 143);
    EXPECT_EQ(prn143.health, 0x50);
    EXPECT_DOUBLE_EQ(prn143.pos[0], -5000 * 2600.0);
    EXPECT_DOUBLE_EQ(prn143.pos[1], 15000 * 2600.0);
    EXPECT_DOUBLE_EQ(prn143.pos[2], -10 * 26000.0);
    EXPECT_DOUBLE_EQ(prn143.vel[0], -40.0);
    EXPECT_DOUBLE_EQ(prn143.vel[1], 30.0);
    EXPECT_DOUBLE_EQ(prn143.vel[2], -480.0);
    expect_gps_time(prn143.t0, 2431, 86400.0 + 86336.0);

    int decoded_almanacs = 0;
    for (int index = 0; index < NSBSALM; ++index)
        {
            decoded_almanacs += almanacs[index].prn != 0 ? 1 : 0;
        }
    EXPECT_EQ(decoded_almanacs, 1);
}
