/*!
 * \file galileo_fnav_message_test.cc
 * \brief Tests for the Galileo F/NAV ephemeris publication after word types 1 to 4
 * \author Ben Gant, 2026. indigma04(at)gmail.com
 *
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

#include "Galileo_FNAV.h"
#include "galileo_ephemeris.h"
#include "galileo_fnav_message.h"
#include <gtest/gtest.h>
#include <cstddef>
#include <cstdint>
#include <string>

namespace
{
// Write value (two complement if negative) into the len bits starting at the
// 1-based ICD position pos of a 214-bit F/NAV page string.
void fnav_put(std::string& bits, int pos, int len, int64_t value)
{
    for (int i = 0; i < len; i++)
        {
            const int shift = len - 1 - i;
            bits[static_cast<size_t>(pos - 1 + i)] = ((static_cast<uint64_t>(value) >> shift) & 1U) ? '1' : '0';
        }
}

// CRC-24Q (polynomial 0x1864CFB, zero initial value) over the 214 page bits
// preceded by two zero bits, MSB first, as in the F/NAV ICD.
std::string fnav_crc24q(const std::string& bits)
{
    const std::string padded = "00" + bits;
    uint32_t reg = 0;
    for (const char c : padded)
        {
            const uint32_t in = (c == '1') ? 1U : 0U;
            const uint32_t top = (reg >> 23U) & 1U;
            reg = (reg << 1U) & 0xFFFFFFU;
            if ((top ^ in) != 0U)
                {
                    reg ^= 0x864CFBU;
                }
        }
    std::string out;
    for (int i = 23; i >= 0; i--)
        {
            out += ((reg >> static_cast<uint32_t>(i)) & 1U) ? '1' : '0';
        }
    return out;
}

// A valid 238-bit F/NAV page of the given word type and IODnav. For word type 1,
// af0 is the raw clock bias field, so that sets can be told apart.
std::string fnav_page(int word_type, int iodnav, int64_t af0_raw = 0)
{
    std::string bits(214, '0');
    fnav_put(bits, 1, 6, word_type);
    if (word_type == 1)
        {
            fnav_put(bits, 7, 6, 11);  // SVID
            fnav_put(bits, 13, 10, iodnav);
            fnav_put(bits, 37, 31, af0_raw);
        }
    else
        {
            fnav_put(bits, 7, 10, iodnav);
        }
    return bits + fnav_crc24q(bits);
}

struct FnavEvents
{
    bool ephemeris{false};
    bool iono{false};
    bool utc{false};
};

// The calls the telemetry decoder makes after every F/NAV page.
FnavEvents fnav_feed(Galileo_Fnav_Message& msg, const std::string& page)
{
    FnavEvents ev;
    msg.split_page(page);
    ev.ephemeris = msg.have_new_ephemeris();
    ev.iono = msg.have_new_iono_and_GST();
    ev.utc = msg.have_new_utc_model();
    return ev;
}
}  // namespace


TEST(GalileoFnavMessageTest, PageHelperProducesValidCRC)
{
    Galileo_Fnav_Message msg;
    const auto ev = fnav_feed(msg, fnav_page(1, 5, 1234));
    // A page that passes the CRC sets the iono flag of word type 1 only when UTC is valid,
    // so check the clock through a complete set instead
    EXPECT_FALSE(ev.ephemeris);
    fnav_feed(msg, fnav_page(2, 5));
    fnav_feed(msg, fnav_page(3, 5));
    EXPECT_TRUE(fnav_feed(msg, fnav_page(4, 5)).ephemeris);
    // A corrupted page is rejected
    Galileo_Fnav_Message msg2;
    std::string bad = fnav_page(1, 5, 1234);
    bad[40] = (bad[40] == '1') ? '0' : '1';
    fnav_feed(msg2, bad);
    fnav_feed(msg2, fnav_page(2, 5));
    fnav_feed(msg2, fnav_page(3, 5));
    EXPECT_FALSE(fnav_feed(msg2, fnav_page(4, 5)).ephemeris);
}


TEST(GalileoFnavMessageTest, EphemerisOnSecondSetWithNewIODnav)
{
    Galileo_Fnav_Message msg;
    EXPECT_FALSE(fnav_feed(msg, fnav_page(1, 5, 1000)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(2, 5)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(3, 5)).ephemeris);
    EXPECT_TRUE(fnav_feed(msg, fnav_page(4, 5)).ephemeris);
    EXPECT_EQ(msg.get_ephemeris().IOD_ephemeris, 5);

    // Second set, UTC model is valid now
    EXPECT_FALSE(fnav_feed(msg, fnav_page(1, 6, 2000)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(2, 6)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(3, 6)).ephemeris);
    EXPECT_TRUE(fnav_feed(msg, fnav_page(4, 6)).ephemeris);
    const Galileo_Ephemeris eph = msg.get_ephemeris();
    EXPECT_EQ(eph.IOD_ephemeris, 6);
    EXPECT_DOUBLE_EQ(eph.af0, 2000 * FNAV_AF0_1_LSB);
}


TEST(GalileoFnavMessageTest, EphemerisOnLastOfFourPagesInAnyOrder)
{
    Galileo_Fnav_Message msg;
    fnav_feed(msg, fnav_page(1, 5, 1000));
    fnav_feed(msg, fnav_page(2, 5));
    fnav_feed(msg, fnav_page(3, 5));
    ASSERT_TRUE(fnav_feed(msg, fnav_page(4, 5)).ephemeris);

    // 2, 3, 1, 4
    EXPECT_FALSE(fnav_feed(msg, fnav_page(2, 6)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(3, 6)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(1, 6, 2000)).ephemeris);
    EXPECT_TRUE(fnav_feed(msg, fnav_page(4, 6)).ephemeris);
    EXPECT_EQ(msg.get_ephemeris().IOD_ephemeris, 6);
    EXPECT_DOUBLE_EQ(msg.get_ephemeris().af0, 2000 * FNAV_AF0_1_LSB);

    // 4, 3, 2, 1
    EXPECT_FALSE(fnav_feed(msg, fnav_page(4, 7)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(3, 7)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(2, 7)).ephemeris);
    EXPECT_TRUE(fnav_feed(msg, fnav_page(1, 7, 3000)).ephemeris);
    EXPECT_EQ(msg.get_ephemeris().IOD_ephemeris, 7);
    EXPECT_DOUBLE_EQ(msg.get_ephemeris().af0, 3000 * FNAV_AF0_1_LSB);
}


TEST(GalileoFnavMessageTest, IODnavChangeInTheMiddleDoesNotMix)
{
    Galileo_Fnav_Message msg;
    fnav_feed(msg, fnav_page(1, 5, 1000));
    fnav_feed(msg, fnav_page(2, 5));
    fnav_feed(msg, fnav_page(3, 5));
    ASSERT_TRUE(fnav_feed(msg, fnav_page(4, 5)).ephemeris);

    // Words 1 and 2 with IODnav 6, words 3 and 4 with IODnav 7
    EXPECT_FALSE(fnav_feed(msg, fnav_page(1, 6, 2000)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(2, 6)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(3, 7)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(4, 7)).ephemeris);

    // The missing words with IODnav 7 complete it
    EXPECT_FALSE(fnav_feed(msg, fnav_page(1, 7, 3000)).ephemeris);
    EXPECT_TRUE(fnav_feed(msg, fnav_page(2, 7)).ephemeris);
    const Galileo_Ephemeris eph = msg.get_ephemeris();
    EXPECT_EQ(eph.IOD_ephemeris, 7);
    EXPECT_DOUBLE_EQ(eph.af0, 3000 * FNAV_AF0_1_LSB);
}


TEST(GalileoFnavMessageTest, IonoAndGSTPublishedOnWordType1OnceUTCIsValid)
{
    Galileo_Fnav_Message msg;
    // No UTC model yet: word type 1 is held back
    EXPECT_FALSE(fnav_feed(msg, fnav_page(1, 5, 1000)).iono);
    fnav_feed(msg, fnav_page(2, 5));
    fnav_feed(msg, fnav_page(3, 5));
    const auto ev4 = fnav_feed(msg, fnav_page(4, 5));
    EXPECT_TRUE(ev4.utc);
    // Word type 4 made the UTC model valid: the held iono data go out, once
    EXPECT_TRUE(ev4.iono);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(2, 5)).iono);

    // Every later word type 1 publishes iono and GST on its own page, and only there
    for (int iod = 6; iod < 9; iod++)
        {
            EXPECT_TRUE(fnav_feed(msg, fnav_page(1, iod, 1000)).iono);
            EXPECT_FALSE(fnav_feed(msg, fnav_page(2, iod)).iono);
            EXPECT_FALSE(fnav_feed(msg, fnav_page(3, iod)).iono);
            EXPECT_FALSE(fnav_feed(msg, fnav_page(4, iod)).iono);
        }
}


TEST(GalileoFnavMessageTest, ClockWordIsUsedOncePerEphemeris)
{
    Galileo_Fnav_Message msg;
    fnav_feed(msg, fnav_page(1, 5, 1000));
    fnav_feed(msg, fnav_page(2, 5));
    fnav_feed(msg, fnav_page(3, 5));
    ASSERT_TRUE(fnav_feed(msg, fnav_page(4, 5)).ephemeris);

    // Words 2, 3 and 4 again with the same IODnav, no new word type 1
    EXPECT_FALSE(fnav_feed(msg, fnav_page(2, 5)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(3, 5)).ephemeris);
    EXPECT_FALSE(fnav_feed(msg, fnav_page(4, 5)).ephemeris);

    // A word type 1 with the same IODnav completes it on its own page
    EXPECT_TRUE(fnav_feed(msg, fnav_page(1, 5, 1000)).ephemeris);
    EXPECT_EQ(msg.get_ephemeris().IOD_ephemeris, 5);
}
