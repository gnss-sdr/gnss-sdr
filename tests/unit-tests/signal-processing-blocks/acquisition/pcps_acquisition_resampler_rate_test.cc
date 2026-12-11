/*!
 * \file pcps_acquisition_resampler_rate_test.cc
 * \brief Checks that, with GNSS-SDR.use_acquisition_resampler, the PCPS
 * acquisition sets each signal up for the rate the flowgraph connects it at:
 * GNSSFlowgraph::acquisition_rate_for_signal() gives GLONASS L1 and L2 and
 * BeiDou B3I the full-rate stream, at any rate, and other signals a stream
 * decimated towards their optimum acquisition rate. It reads no signal file.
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

#include "in_memory_configuration.h"
#include "pcps_acquisition_adapter.h"
#include <gtest/gtest.h>
#include <memory>
#include <string>

namespace
{
unsigned int decimation_at(double fs, const std::string& signal, const std::string& implementation, signal_flag flag)
{
    auto config = std::make_shared<InMemoryConfiguration>();
    config->set_property("GNSS-SDR.internal_fs_sps", std::to_string(static_cast<int64_t>(fs)));
    config->set_property("GNSS-SDR.use_acquisition_resampler", "true");
    const std::string role = "Acquisition_" + signal;
    config->set_property(role + ".implementation", implementation);
    config->set_property(role + ".item_type", "gr_complex");
    config->set_property(role + ".doppler_max", "5000");
    // One Doppler bin: only the rate is checked, and at 245.76 Msps 40 bins
    // would allocate about 118 MiB of search grid per construction.
    config->set_property(role + ".doppler_step", "10000");
    const PcpsAcquisitionAdapter acquisition(config.get(), role, implementation, 1, 0, flag);
    return acquisition.resampler_decimation();
}
}  // namespace


TEST(PcpsAcquisitionResamplerRateTest, BeidouB3iIsAcquiredAtTheFullRateItIsConnectedAt)
{
    // 61.44 Msps / 3: above B3I's 10 MHz optimum, which halved it before.
    EXPECT_EQ(decimation_at(20.48e6, "B3", "BEIDOU_B3I_PCPS_Acquisition", BDS_B3), 1U);
    EXPECT_EQ(decimation_at(30.72e6, "B3", "BEIDOU_B3I_PCPS_Acquisition", BDS_B3), 1U);
    // An ADRV9009/AD9361-class rate, above the 100 MHz bound used before.
    EXPECT_EQ(decimation_at(245.76e6, "B3", "BEIDOU_B3I_PCPS_Acquisition", BDS_B3), 1U);
}


TEST(PcpsAcquisitionResamplerRateTest, GlonassStaysAtTheFullRate)
{
    EXPECT_EQ(decimation_at(20.48e6, "1G", "GLONASS_L1_CA_PCPS_Acquisition", GLO_1G), 1U);
    EXPECT_EQ(decimation_at(20.48e6, "2G", "GLONASS_L2_CA_PCPS_Acquisition", GLO_2G), 1U);
    // At 245.76 Msps too, where the old 100 MHz bound decimated them by 2.
    EXPECT_EQ(decimation_at(245.76e6, "1G", "GLONASS_L1_CA_PCPS_Acquisition", GLO_1G), 1U);
    EXPECT_EQ(decimation_at(245.76e6, "2G", "GLONASS_L2_CA_PCPS_Acquisition", GLO_2G), 1U);
}


TEST(PcpsAcquisitionResamplerRateTest, GpsL2cIsStillDecimatedTowardsItsOptimum)
{
    // 20.48 Msps towards L2C's 2 Msps: 10, a divisor of the rate.
    EXPECT_EQ(decimation_at(20.48e6, "2S", "GPS_L2_M_PCPS_Acquisition", GPS_2S), 10U);
}
