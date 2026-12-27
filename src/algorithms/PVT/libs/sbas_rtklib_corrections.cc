/*!
 * \file sbas_rtklib_corrections.cc
 * \brief Bridge between raw SBAS messages and RTKLIB correction state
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

#include "sbas_rtklib_corrections.h"
#include "SBAS_L1.h"
#include "rtklib_rtkcmn.h"
#include "rtklib_sbas.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

namespace
{
const char* utc_standard_name(int utc_id)
{
    static const std::array<const char*, 8> names{
        "NICT", "NIST", "USNO", "BIPM", "European laboratory", "NTSC", "reserved", "not provided"};
    return (utc_id >= 0 && utc_id < 8) ? names[static_cast<size_t>(utc_id)] : "unknown";
}


const char* service_provider_name(int provider_id)
{
    static const std::array<const char*, 9> names{
        "WAAS", "EGNOS", "MSAS", "GAGAN", "SDCM", "BDSBAS", "KASS", "A-SBAS", "SPAN"};
    return (provider_id >= 0 && provider_id < 9) ? names[static_cast<size_t>(provider_id)] : "unassigned";
}


void log_network_time(const sbsmsg_t& message, const sbsutc_t& utc)
{
    LOG(INFO) << "SBAS PRN " << message.prn << " MT12: GPS week " << utc.week
              << ", TOW " << utc.tow << " s, UTC(" << utc_standard_name(utc.utc_id)
              << "), leap seconds " << utc.dt_ls << " s, " << utc.dt_lsf
              << " s from day " << utc.dn << " of week " << utc.wn_lsf
              << " (mod 256), A0=" << utc.a0 << " s, A1=" << utc.a1 << " s/s";
    const double time_difference_s = timediff(gpst2time(utc.week, utc.tow), utc.tof);
    if (std::fabs(time_difference_s) >= 1.0)
        {
            LOG(WARNING) << "SBAS PRN " << message.prn << " MT12 time differs from its reception time by "
                         << time_difference_s << " s";
        }
}


void log_geo_almanacs(const sbsmsg_t& message, const sbsalm_t* almanacs)
{
    const gtime_t reception_time = gpst2time(message.week, message.tow);
    for (int index = 0; index < NSBSALM; ++index)
        {
            const sbsalm_t& almanac = almanacs[index];
            if (almanac.prn == 0 || timediff(almanac.tof, reception_time) != 0.0)
                {
                    continue;
                }
            LOG(INFO) << "SBAS PRN " << message.prn << " MT17: GEO PRN " << almanac.prn
                      << " of " << service_provider_name(almanac.health >> 4)
                      << " at longitude " << std::atan2(almanac.pos[1], almanac.pos[0]) * R2D
                      << " deg, ranging " << ((almanac.health & 1) ? "off" : "on")
                      << ", precision corrections " << ((almanac.health & 2) ? "off" : "on");
        }
}
}  // namespace


constexpr size_t Sbas_Rtklib_Corrections::MAX_PENDING_MESSAGES;
constexpr double Sbas_Rtklib_Corrections::FUTURE_MESSAGE_TOLERANCE_S;

Sbas_Rtklib_Corrections::Sbas_Rtklib_Corrections(int32_t selected_prn)
    : d_selected_prn(selected_prn)
{
    // A zero-initialized IOD would incorrectly admit correction messages that
    // arrive before their corresponding mask. Force the first MT1/MT18 to set it.
    d_navigation_data.sbssat.iodp = -1;
    for (auto& ionosphere_band : d_navigation_data.sbsion)
        {
            ionosphere_band.iodi = -1;
        }
    d_navigation_data.seph = d_sbas_ephemerides.data();
}


void Sbas_Rtklib_Corrections::push(const Sbas_Raw_Message& message)
{
    if (message.prn() < SBAS_L1_PRN_MIN || message.prn() > SBAS_L1_PRN_MAX)
        {
            return;
        }
    if (d_selected_prn != 0 && message.prn() != static_cast<uint32_t>(d_selected_prn))
        {
            return;
        }

    d_pending_messages.push_back(message);
    if (d_pending_messages.size() > MAX_PENDING_MESSAGES)
        {
            d_pending_messages.pop_front();
        }
}


void Sbas_Rtklib_Corrections::update(int32_t gps_week, double gps_tow_s,
    double receiver_sample_stamp_s)
{
    if (gps_week <= 0 || d_pending_messages.empty())
        {
            return;
        }

    std::vector<Sbas_Raw_Message> messages(d_pending_messages.cbegin(), d_pending_messages.cend());
    std::stable_sort(messages.begin(), messages.end(),
        [](const Sbas_Raw_Message& lhs, const Sbas_Raw_Message& rhs) {
            return lhs.sample_stamp_s() < rhs.sample_stamp_s();
        });

    d_pending_messages.clear();
    for (const auto& message : messages)
        {
            if (message.sample_stamp_s() > receiver_sample_stamp_s + FUTURE_MESSAGE_TOLERANCE_S)
                {
                    d_pending_messages.push_back(message);
                    continue;
                }

            if (d_active_prn == 0)
                {
                    d_active_prn = d_selected_prn != 0 ? d_selected_prn : static_cast<int32_t>(message.prn());
                }
            if (message.prn() != static_cast<uint32_t>(d_active_prn))
                {
                    continue;
                }

            int32_t message_week = gps_week;
            double message_tow_s = gps_tow_s + message.sample_stamp_s() - receiver_sample_stamp_s;
            while (message_tow_s < 0.0)
                {
                    message_tow_s += 604800.0;
                    --message_week;
                }
            while (message_tow_s >= 604800.0)
                {
                    message_tow_s -= 604800.0;
                    ++message_week;
                }

            auto integer_tow_s = static_cast<int32_t>(std::lround(message_tow_s));
            if (integer_tow_s >= 604800)
                {
                    integer_tow_s -= 604800;
                    ++message_week;
                }

            sbsmsg_t rtklib_message{};
            rtklib_message.week = message_week;
            rtklib_message.tow = integer_tow_s;
            rtklib_message.prn = static_cast<int32_t>(message.prn());
            std::copy_n(message.frame().cbegin(), SBAS_L1_DATA_FIELD_BYTES, rtklib_message.msg);
            rtklib_message.msg[SBAS_L1_DATA_FIELD_BYTES - 1] &= 0xC0U;

            const int decoded_type = sbsupdatecorr(&rtklib_message, &d_navigation_data);
            if (decoded_type == 12)
                {
                    log_network_time(rtklib_message, d_navigation_data.sbsutc);
                }
            else if (decoded_type == 17)
                {
                    log_geo_almanacs(rtklib_message, d_navigation_data.sbsalm);
                }
        }
}


void Sbas_Rtklib_Corrections::copy_to(nav_t& navigation_data)
{
    navigation_data.sbssat = d_navigation_data.sbssat;
    for (size_t band = 0; band <= MAXBAND; ++band)
        {
            navigation_data.sbsion[band] = d_navigation_data.sbsion[band];
        }
    navigation_data.seph = d_sbas_ephemerides.data();
    navigation_data.ns = NSATSBS * 2;
}
