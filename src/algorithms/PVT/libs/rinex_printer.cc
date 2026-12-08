/*!
 * \file rinex_printer.cc
 * \brief Implementation of a RINEX 2.11 / 3.02 / 4.02 printer
 * See https://files.igs.org/pub/data/format/rinex_4.02.pdf
 * \author Carles Fernandez Prades, 2011-2026. cfernandez(at)cttc.es
 * \author Mathieu Favreau, 2025-2026. favreau.mathieu(at)hotmail.com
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

#include "rinex_printer.h"
#include "Beidou_CNAV1.h"
#include "Beidou_DNAV.h"
#include "GLONASS_L1_L2_CA.h"
#include "beidou_cnav1_ephemeris.h"
#include "beidou_cnav1_navigation_message.h"
#include "beidou_dnav_ephemeris.h"
#include "beidou_dnav_iono.h"
#include "beidou_dnav_utc_model.h"
#include "galileo_ephemeris.h"
#include "galileo_iono.h"
#include "galileo_utc_model.h"
#include "glonass_gnav_ephemeris.h"
#include "glonass_gnav_utc_model.h"
#include "gnss_satellite.h"
#include "gnss_sdr_filesystem.h"
#include "gnss_synchro.h"
#include "gps_cnav2_ephemeris.h"
#include "gps_cnav_eop.h"
#include "gps_cnav_ephemeris.h"
#include "gps_cnav_iono.h"
#include "gps_cnav_utc_model.h"
#include "gps_ephemeris.h"
#include "gps_iono.h"
#include "gps_navigation_message.h"
#include "gps_utc_model.h"
#include "rtklib.h"
#include "rtklib_rtkcmn.h"
#include "rtklib_solver.h"
#include <boost/date_time/gregorian/gregorian.hpp>
#include <boost/date_time/local_time/local_time.hpp>
#include <boost/date_time/time_zone_base.hpp>
#include <algorithm>  // for min and max, swap
#include <array>
#include <cmath>  // for floor, abs
#include <exception>
#include <iomanip>
#include <iostream>  // for cout
#include <limits>
#include <ostream>
#include <set>
#include <sstream>
#include <unistd.h>  // for getlogin_r()
#include <utility>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

namespace
{
using Observation_Key = std::pair<signal_flag, std::string>;
using Observation_Schema = std::map<char, std::set<Observation_Key>>;
using Constellation_Observables_Map = std::map<char, std::map<uint32_t, std::map<Observation_Key, Gnss_Synchro>>>;

const std::unordered_map<std::string, char> satelliteSystem = {
    {"GPS", 'G'},
    {"GLONASS", 'R'},
    {"SBAS payload", 'S'},
    {"Galileo", 'E'},
    {"Beidou", 'C'},
    {"QZSS", 'J'},
    {"Mixed", 'M'}};  // RINEX v3.02 codes


std::string signal_flag_to_string(signal_flag flag)
{
    switch (flag)
        {
        case GPS_1C:
            return "1C";
        case SBAS_S1:
            return "S1";
        case GPS_2S:
            return "2S";
        case GPS_L5:
            return "L5";
        case GPS_L1C:
            return "1S";
        case GAL_1B:
            return "1B";
        case GAL_E5a:
            return "5X";
        case GAL_E5b:
            return "7X";
        case GAL_E6:
            return "E6";
        case GLO_1G:
            return "1G";
        case GLO_2G:
            return "2G";
        case BDS_B1:
            return "B1";
        case BDS_B3:
            return "B3";
        case BDS_B1C:
            return "1D";
        case BDS_B2A:
            return "5D";
        case QZS_J1:
            return "J1";
        case QZS_J5:
            return "J5";
        }

    throw std::runtime_error("Invalid signal");
}


// Galileo E6 carries no ephemeris: a receiver with no other Galileo signal
// never gets one
bool galileo_ephemeris_expected(const Signal_Enabled_Flags& flags)
{
    return flags.check_any_enabled(GAL_1B, GAL_E5a, GAL_E5b);
}


std::map<std::string, signal_flag> string_to_signal_flag_map()
{
    std::map<std::string, signal_flag> convertion_map;

    for (const auto flag : {GPS_1C, GPS_2S, GPS_L5, GPS_L1C, GAL_1B, GAL_E5a, GAL_E5b, GAL_E6, GLO_1G, GLO_2G, BDS_B1, BDS_B3, BDS_B1C, BDS_B2A, QZS_J1, QZS_J5})
        {
            convertion_map[signal_flag_to_string(flag)] = flag;
        }

    return convertion_map;
}


signal_flag string_to_signal_flag(const std::string& signal_str)
{
    static const auto convertion_map = string_to_signal_flag_map();
    return convertion_map.at(signal_str);
}


// Observation code of a measurement in the requested RINEX version. RINEX 3.02
// names BeiDou B1I as 1I, and has no code for QZSS L1 C/B, which stays in the
// L1 C/A columns there.
std::string rinex_observation_code(const Gnss_Synchro& synchro, signal_flag flag, int version)
{
    std::string code = synchro.observation_code();
    if (version == 3)
        {
            if (flag == BDS_B1)
                {
                    code = "1I";
                }
            else if (flag == QZS_J1 && code == "1E")
                {
                    code = "1C";
                }
        }
    return code;
}


Observation_Schema get_observation_schema(const Signal_Enabled_Flags& flags, int version, uint32_t data_signals, uint32_t pilot_signals)
{
    Observation_Schema schema;
    for (const auto& constellation : std::map<char, std::set<signal_flag>>{{'G', {GPS_1C, GPS_2S, GPS_L5, GPS_L1C}}, {'E', {GAL_1B, GAL_E5a, GAL_E5b, GAL_E6}}, {'R', {GLO_1G, GLO_2G}}, {'C', {BDS_B1, BDS_B3, BDS_B1C, BDS_B2A}}, {'J', {QZS_J1, QZS_J5}}})
        {
            for (const auto flag : constellation.second)
                {
                    if (!flags.check_any_enabled(flag))
                        {
                            continue;
                        }
                    Gnss_Synchro synchro;
                    synchro.System = constellation.first;
                    const auto signal = signal_flag_to_string(flag);
                    std::copy_n(signal.data(), 2, synchro.Signal);
                    // Reserve the components that the channels of this signal can
                    // measure: channels may start late, and data and pilot tracking
                    // may coexist. Both when nothing is known about the signal.
                    const bool any_known = ((data_signals | pilot_signals) & flag) != 0U;
                    for (const auto component : {Gnss_Synchro::TrackingComponent::Data, Gnss_Synchro::TrackingComponent::Pilot})
                        {
                            const uint32_t component_signals = component == Gnss_Synchro::TrackingComponent::Data ? data_signals : pilot_signals;
                            if (any_known && (component_signals & flag) == 0U)
                                {
                                    continue;
                                }
                            synchro.tracking_component = component;
                            schema[constellation.first].emplace(flag, rinex_observation_code(synchro, flag, version));
                        }
                    if (flag == QZS_J1 && version == 4)
                        {
                            // L1 C/B, which some satellites broadcast instead of L1 C/A
                            schema[constellation.first].emplace(flag, "1E");
                        }
                }
        }
    return schema;
}

// Reference signal of each band for the carrier phase alignment (RINEX 3.02,
// Table A19). GPS L2C is not one: the reference of the L2 band is L2 P(Y).
bool is_phase_reference_signal(char system, const std::string& code)
{
    switch (system)
        {
        case 'G':
            return code == "1C" || code == "5I";
        case 'E':
            return code == "1B" || code == "5I" || code == "7I" || code == "6B";
        case 'R':
            return code == "1C" || code == "2C";
        case 'C':
            return code == "1I" || code == "6I";
        case 'J':
            return code == "1C" || code == "5I";
        default:
            return false;
        }
}


bool is_qzss_prn(uint32_t prn)
{
    return prn >= MINPRNQZS && prn <= MAXPRNQZS;
}


bool is_gps_prn(uint32_t prn)
{
    return prn >= MINPRNGPS && prn <= MAXPRNGPS;
}


boost::posix_time::ptime gps_time_to_ptime(int32_t gps_week, double tow_s)
{
    const gtime_t time = gpst2time(gps_week, tow_s);
    boost::posix_time::ptime p_time = boost::posix_time::from_time_t(time.time);
    p_time += boost::posix_time::microseconds(static_cast<long>(std::round(time.sec * 1e6)));  // NOLINT(google-runtime-int)
    return p_time;
}


int32_t expand_lnav_utc_week(int32_t utc_week, int32_t ephemeris_week, int32_t ref_gps_week)
{
    constexpr int32_t LNAV_UTC_WEEK_MODULUS = 256;
    constexpr int32_t LNAV_UTC_WEEK_HALF_MODULUS = LNAV_UTC_WEEK_MODULUS / 2;

    if (utc_week > 1023)
        {
            return utc_week;
        }
    if (utc_week > 255)
        {
            return adjgpsweek(utc_week, ref_gps_week);
        }

    const int32_t reference_week = adjgpsweek(ephemeris_week, ref_gps_week);
    int32_t expanded_week = utc_week;
    while ((expanded_week - reference_week) < -LNAV_UTC_WEEK_HALF_MODULUS)
        {
            expanded_week += LNAV_UTC_WEEK_MODULUS;
        }
    while ((expanded_week - reference_week) > LNAV_UTC_WEEK_HALF_MODULUS - 1)
        {
            expanded_week -= LNAV_UTC_WEEK_MODULUS;
        }

    return expanded_week;
}


uint32_t to_rinex_qzss_prn(uint32_t prn)
{
    return prn - MINPRNQZS + 1;
}


bool is_beidou_geo_prn(uint32_t prn)
{
    // BeiDou-2/3 GEO satellites (D2 navigation message) use PRNs 1-5 and 59-63
    return prn <= 5 || prn >= 59;
}


double legacy_urai_to_rinex_accuracy(int32_t urai)
{
    // GPS LNAV, QZSS LNAV, and BeiDou DNAV use the same nominal-accuracy
    // mapping. RINEX stores meters, not the broadcast 4-bit index.
    // The value 8192 m denotes use at own risk (URAI 15 or an invalid index).
    if (urai < 0 || urai > 15)
        {
            return 8192.0;
        }

    if (urai <= 6)
        {
            const double nominal_accuracy = std::pow(2.0, 1.0 + static_cast<double>(urai) / 2.0);
            return std::round(nominal_accuracy * 10.0) / 10.0;
        }

    return std::pow(2.0, static_cast<double>(urai - 2));
}


double galileo_sisa_to_rinex_accuracy(int32_t sisa)
{
    // RINEX stores the nominal SISA in meters. Indices 126-255 denote NAPA.
    if (sisa < 0 || sisa > 125)
        {
            return -1.0;
        }
    if (sisa <= 49)
        {
            return static_cast<double>(sisa) * 0.01;
        }
    if (sisa <= 74)
        {
            return 0.5 + static_cast<double>(sisa - 50) * 0.02;
        }
    if (sisa <= 99)
        {
            return 1.0 + static_cast<double>(sisa - 75) * 0.04;
        }
    return 2.0 + static_cast<double>(sisa - 100) * 0.16;
}


double gps_fit_interval_hours(const Gps_Ephemeris& eph, const std::string& satellite_block)
{
    if (!eph.fit_interval_flag)
        {
            return 4.0;
        }

    int32_t fit_interval = 6;
    if (satellite_block == "II" || satellite_block == "IIA")
        {
            if (eph.IODC >= 240 && eph.IODC <= 247)
                {
                    fit_interval = 8;
                }
            else if ((eph.IODC >= 248 && eph.IODC <= 255) || eph.IODC == 496)
                {
                    fit_interval = 14;
                }
            else if (eph.IODC >= 497 && eph.IODC <= 503)
                {
                    fit_interval = 26;
                }
            else if (eph.IODC >= 504 && eph.IODC <= 510)
                {
                    fit_interval = 50;
                }
            else if (eph.IODC == 511 || (eph.IODC >= 752 && eph.IODC <= 756))
                {
                    fit_interval = 74;
                }
            else if (eph.IODC == 757)
                {
                    fit_interval = 98;
                }
        }
    else if (satellite_block == "IIR" || satellite_block == "IIR-M" ||
             satellite_block == "IIF" || satellite_block == "III" || satellite_block == "IIIF")
        {
            if (eph.IODC >= 240 && eph.IODC <= 247)
                {
                    fit_interval = 8;
                }
            else if ((eph.IODC >= 248 && eph.IODC <= 255) || eph.IODC == 496)
                {
                    fit_interval = 14;
                }
            else if ((eph.IODC >= 497 && eph.IODC <= 503) ||
                     (eph.IODC >= 1021 && eph.IODC <= 1023))
                {
                    fit_interval = 26;
                }
        }

    return static_cast<double>(fit_interval);
}


void append_signature_values(std::ostringstream& /*unused*/)
{
}


template <typename T, typename... Values>
void append_signature_values(std::ostringstream& stream, const T& value, const Values&... values)
{
    stream << value << '|';
    append_signature_values(stream, values...);
}


template <typename... Values>
std::string make_record_signature(const Values&... values)
{
    std::ostringstream stream;
    stream << std::setprecision(std::numeric_limits<double>::max_digits10);
    append_signature_values(stream, values...);
    return stream.str();
}


/*
 * Resolves the ambiguity of a truncated week number broadcast modulo
 * 2^num_bits by choosing the candidate closest to a full reference week
 */
int32_t expand_truncated_week(int32_t week, int32_t reference_week, int32_t modulus)
{
    int32_t expanded_week = week;
    while ((expanded_week - reference_week) < -modulus / 2)
        {
            expanded_week += modulus;
        }
    while ((expanded_week - reference_week) > modulus / 2 - 1)
        {
            expanded_week -= modulus;
        }

    return expanded_week;
}


/*
 * Changes the sign of a value, keeping a zero positive so that it is not
 * written as a negative zero
 */
double negated(double value)
{
    return value == 0.0 ? 0.0 : -value;
}


/*
 * Continuous Galileo week number as used in RINEX files, which is aligned to
 * the continuous GPS week number (GAL week = GST week + 1024 + n * 4096)
 */
int32_t galileo_continuous_week(int32_t gst_week)
{
    return gst_week + 1024 + 4096 * ((gst_week + 1024) / 4096);
}


/*
 * Continuous GPS week number of an epoch
 */
int32_t continuous_gps_week(const boost::posix_time::ptime& epoch)
{
    return static_cast<int32_t>((epoch.date() - boost::gregorian::date(1980, 1, 6)).days() / 7);
}


/*
 * Number of weeks from the week in which a navigation message was transmitted
 * to the week of one of its reference times (toe, toc), both given in seconds
 * of week. The reference time is within half a week of the transmission time
 * (see IS-GPS-200, Section 20.3.3.4.3)
 */
int32_t reference_week_offset(double reference_tow_s, double transmission_tow_s)
{
    const double half_week_s = 302400.0;
    const double dt = reference_tow_s - transmission_tow_s;
    if (dt < -half_week_s)
        {
            return 1;
        }
    if (dt > half_week_s)
        {
            return -1;
        }
    return 0;
}


/*
 * BDT seconds of week from the receiver time, which is kept in GPST seconds of
 * week also for BeiDou-only receivers
 */
double gpst_tow_to_bdt_tow(double gpst_tow)
{
    double bdt_tow = std::fmod(gpst_tow - BEIDOU_DNAV_BDT2GPST_LEAP_SEC_OFFSET, BEIDOU_DNAV_SECONDS_PER_WEEK);
    if (bdt_tow < 0.0)
        {
            bdt_tow += BEIDOU_DNAV_SECONDS_PER_WEEK;
        }
    return bdt_tow;
}


boost::posix_time::ptime beidou_observation_epoch(const Gnss_Ephemeris& eph, double bdt_tow)
{
    // The available broadcast can belong to the adjacent BDT week.
    const int32_t week = eph.WN + reference_week_offset(bdt_tow, eph.tow);
    return boost::posix_time::from_time_t(bdt2time(week, std::floor(bdt_tow)).time);
}


Constellation_Observables_Map get_constellation_observables_map(
    const Observation_Schema& schema,
    const std::map<int32_t, Gnss_Synchro>& observables,
    int version,
    std::set<std::string>& undeclared_codes_reported)
{
    Constellation_Observables_Map result;
    for (const auto& constellation : schema)
        {
            result[constellation.first] = {};
        }
    for (const auto& entry : observables)
        {
            const auto& synchro = entry.second;
            const auto constellation = schema.find(synchro.System);
            if (constellation == schema.end() || synchro.observation_code()[0] == '\0')
                {
                    continue;
                }
            const auto flag = string_to_signal_flag(std::string(synchro.Signal, 2));
            const Observation_Key key(flag, rinex_observation_code(synchro, flag, version));
            if (constellation->second.count(key) == 0)
                {
                    const std::string code = std::string(1, synchro.System) + " " + key.second;
                    if (undeclared_codes_reported.insert(code).second)
                        {
                            LOG(WARNING) << "RINEX: " << code << " measurements are left out of the observation file, "
                                         << "whose header does not declare that observation code";
                        }
                    continue;
                }
            auto& satellite = result[synchro.System][synchro.PRN];
            if (satellite.empty())
                {
                    for (const auto& column : constellation->second)
                        {
                            satellite.emplace(column, Gnss_Synchro{});
                        }
                }
            satellite[key] = synchro;
        }
    return result;
}

std::map<std::string, std::string> getObservationCodes()
{
    return {
        {"GPS_L1_CA", "1C"},          // "1C" GPS L1 C/A
        {"GPS_L1_P", "1P"},           // "1P" GPS L1 P
        {"GPS_L1_Z_TRACKING", "1W"},  // "1W" GPS L1 Z-tracking and similar (AS on)
        {"GPS_L1_Y", "1Y"},           // "1Y" GPS L1 Y
        {"GPS_L1_M ", "1M"},          // "1M" GPS L1 M
        {"GPS_L1_CODELESS", "1N"},    // "1N" GPS L1 codeless
        {"GPS_L1C_D", "1S"},          // "1S" GPS L1C (D)
        {"GPS_L1C_P", "1L"},          // "1L" GPS L1C (P)
        {"GPS_L1C_DP", "1X"},         // "1X" GPS L1C (D+P)
        {"GPS_L2_CA", "2C"},          // "2C" GPS L2 C/A
        {"L2_SEMI_CODELESS", "2D"},   // "2D" GPS L2 L1(C/A)+(P2-P1) semi-codeless
        {"GPS_L2_L2CM", "2S"},        // "2S" GPS L2 L2C (M)
        {"GPS_L2_L2CL", "2L"},        // "2L" GPS L2 L2C (L)
        {"GPS_L2_L2CML", "2X"},       // "2X" GPS L2 L2C (M+L)
        {"GPS_L2_P", "2P"},           // "2P" GPS L2 P
        {"GPS_L2_Z_TRACKING", "2W"},  // "2W" GPS L2 Z-tracking and similar (AS on)
        {"GPS_L2_Y", "2Y"},           // "2Y" GPS L2 Y
        {"GPS_L2_M", "2M"},           // "2M" GPS GPS L2 M
        {"GPS_L2_codeless", "2N"},    // "2N" GPS L2 codeless
        {"GPS_L5_I", "5I"},           // "5I" GPS L5 I
        {"GPS_L5_Q", "5Q"},           // "5Q" GPS L5 Q
        {"GPS_L5_IQ", "5X"},          // "5X" GPS L5 I+Q
        {"GLONASS_G1_CA", "1C"},      // "1C" GLONASS G1 C/A
        {"GLONASS_G1_P", "1P"},       // "1P" GLONASS G1 P
        {"GLONASS_G2_CA", "2C"},      // "2C" GLONASS G2 C/A  (Glonass M)
        {"GLONASS_G2_P", "2P"},       // "2P" GLONASS G2 P
        {"GALILEO_E1_A", "1A"},       // "1A" GALILEO E1 A (PRS)
        {"GALILEO_E1_B", "1B"},       // "1B" GALILEO E1 B (I/NAV OS/CS/SoL)
        {"GALILEO_E1_C", "1C"},       // "1C" GALILEO E1 C (no data)
        {"GALILEO_E1_BC", "1X"},      // "1X" GALILEO E1 B+C
        {"GALILEO_E1_ABC", "1Z"},     // "1Z" GALILEO E1 A+B+C
        {"GALILEO_E5a_I", "5I"},      // "5I" GALILEO E5a I (F/NAV OS)
        {"GALILEO_E5a_Q", "5Q"},      // "5Q" GALILEO E5a Q  (no data)
        {"GALILEO_E5a_IQ", "5X"},     // "5X" GALILEO E5a I+Q
        {"GALILEO_E5b_I", "7I"},      // "7I" GALILEO E5b I
        {"GALILEO_E5b_Q", "7Q"},      // "7Q" GALILEO E5b Q
        {"GALILEO_E5b_IQ", "7X"},     // "7X" GALILEO E5b I+Q
        {"GALILEO_E5_I", "8I"},       // "8I" GALILEO E5 I
        {"GALILEO_E5_Q", "8Q"},       // "8Q" GALILEO E5 Q
        {"GALILEO_E5_IQ", "8X"},      // "8X" GALILEO E5 I+Q
        {"GALILEO_E56_A", "6A"},      // "6A" GALILEO E6 A
        {"GALILEO_E56_B", "6B"},      // "6B" GALILEO E6 B
        {"GALILEO_E56_C", "6C"},      // "6C" GALILEO E6 C
        {"GALILEO_E56_BC", "6X"},     // "6X" GALILEO E6 B+C
        {"GALILEO_E56_ABC", "6Z"},    // "6Z" GALILEO E6 A+B+C
        {"SBAS_L1_CA", "1C"},         // "1C" SBAS L1 C/A
        {"SBAS_L5_I", "5I"},          // "5I" SBAS L5 I
        {"SBAS_L5_Q", "5Q"},          // "5Q" SBAS L5 Q
        {"SBAS_L5_IQ", "5X"},         // "5X" SBAS L5 I+Q
        {"COMPASS_E2_I", "2I"},
        {"COMPASS_E2_Q", "2Q"},
        {"COMPASS_E2_IQ", "2X"},
        {"COMPASS_E5b_I", "7I"},
        {"COMPASS_E5b_Q", "7Q"},
        {"COMPASS_E5b_IQ", "7X"},
        {"COMPASS_E6_I", "6I"},
        {"COMPASS_E6_Q", "6Q"},
        {"COMPASS_E6_IQ", "6X"},
        {"BEIDOU_B1_I", "1I"},
        {"BEIDOU_B1_Q", "1Q"},
        {"BEIDOU_B1_IQ", "1X"},
        {"BEIDOU_B1C_D", "1D"},
        {"BEIDOU_B2A_D", "5D"},
        {"BEIDOU_B1_I_RINEX4", "2I"},
        {"BEIDOU_B1_Q_RINEX4", "2Q"},
        {"BEIDOU_B1_IQ_RINEX4", "2X"},
        {"BEIDOU_B3_I", "6I"},
        {"BEIDOU_B3_Q", "6Q"},
        {"BEIDOU_B3_IQ", "6X"},
        {"QZSS_L1_CA", "1C"},
        {"QZSS_L5_I", "5I"},
        {"PULSAR_X1", "X1"},
        {"PULSAR_X5", "X5"},

        // RINEX v2.10 and v2.11 codes
        {"GPS_L1_CA_v2", "1"},
        {"GLONASS_G1_CA_v2", "1"}};
}


std::map<std::string, std::string> getObservationTypes()
{
    return {
        {"PSEUDORANGE", "C"},
        {"CARRIER_PHASE", "L"},
        {"DOPPLER", "D"},
        {"SIGNAL_STRENGTH", "S"},

        // RINEX v2.10 and v2.11 codes
        {"PSEUDORANGE_CA_v2", "C"},
        {"PSEUDORANGE_P_v2", "P"},
        {"CARRIER_PHASE_CA_v2", "L"},
        {"DOPPLER_v2", "D"},
        {"SIGNAL_STRENGTH_v2", "S"},
    };
}


std::string getAndCreateBaseRinexPath(const std::string& base_path)
{
    std::string base_rinex_path = base_path;
    fs::path full_path(fs::current_path());
    const fs::path p(base_rinex_path);
    if (!fs::exists(p))
        {
            std::string new_folder;
            for (const auto& folder : fs::path(base_rinex_path))
                {
                    new_folder += folder.string();
                    errorlib::error_code ec;
                    if (!fs::exists(new_folder))
                        {
                            if (!fs::create_directory(new_folder, ec))
                                {
                                    std::cout << "Could not create the " << new_folder << " folder.\n";
                                    base_rinex_path = full_path.string();
                                }
                        }
                    new_folder += fs::path::preferred_separator;
                }
        }
    else
        {
            base_rinex_path = p.string();
        }
    if (base_rinex_path != ".")
        {
            std::cout << "RINEX files will be stored at " << base_rinex_path << '\n';
        }

    return base_rinex_path;
}


/* Creates RINEX file names according to the naming convention
 *
 * See ftp://igs.org/pub/data/format/rinex301.pdf
 * Section 4, page 6
 *
 * \param[in] type of RINEX file. Can be:
 * "RINEX_FILE_TYPE_OBS" - Observation file.
 * "RINEX_FILE_TYPE_GPS_NAV" - GPS navigation message file.
 * "RINEX_FILE_TYPE_MET" - Meteorological data file.
 * "RINEX_FILE_TYPE_GLO_NAV" - GLONASS navigation file.
 * "RINEX_FILE_TYPE_GAL_NAV"  - Galileo navigation message file.
 * "RINEX_FILE_TYPE_MIXED_NAV" - Mixed GNSS navigation message file.
 * "RINEX_FILE_TYPE_GEO_NAV" - SBAS Payload navigation message file.
 * "RINEX_FILE_TYPE_SBAS" - SBAS broadcast data file.
 * "RINEX_FILE_TYPE_CLK" - Clock file.
 */
std::string createFilename(const std::string& type, const std::string& base_name)
{
    const std::string stationName = "GSDR";  // 4-character station name designator
    const boost::gregorian::date today = boost::gregorian::day_clock::local_day();
    const int32_t dayOfTheYear = today.day_of_year();
    std::stringstream strm0;
    if (dayOfTheYear < 100)
        {
            strm0 << "0";  // three digits for day of the year
        }
    if (dayOfTheYear < 10)
        {
            strm0 << "0";  // three digits for day of the year
        }
    strm0 << dayOfTheYear;
    const std::string dayOfTheYearTag = strm0.str();

    const std::map<std::string, std::string> fileType = {
        {"RINEX_FILE_TYPE_OBS", "O"},        // O - Observation file.
        {"RINEX_FILE_TYPE_GPS_NAV", "N"},    // N - GPS navigation message file.
        {"RINEX_FILE_TYPE_MET", "M"},        // M - Meteorological data file.
        {"RINEX_FILE_TYPE_GLO_NAV", "G"},    // G - GLONASS navigation file.
        {"RINEX_FILE_TYPE_GAL_NAV", "L"},    // L - Galileo navigation message file.
        {"RINEX_FILE_TYPE_MIXED_NAV", "P"},  // P - Mixed GNSS navigation message file.
        {"RINEX_FILE_TYPE_GEO_NAV", "H"},    // H - SBAS Payload navigation message file.
        {"RINEX_FILE_TYPE_SBAS", "B"},       // B - SBAS broadcast data file.
        {"RINEX_FILE_TYPE_CLK", "C"},        // C - Clock file.
        {"RINEX_FILE_TYPE_SUMMARY", "S"},    // S - Summary file (used e.g., by IGS, not a standard!).
        {"RINEX_FILE_TYPE_BDS_NAV", "F"},    // F - BeiDou navigation file.
    };

    const boost::posix_time::ptime pt = boost::posix_time::second_clock::local_time();
    const tm pt_tm = boost::posix_time::to_tm(pt);
    const int32_t local_hour = pt_tm.tm_hour;
    std::stringstream strm;
    strm << local_hour;

    const std::map<std::string, std::string> Hmap = {
        {"0", "a"},
        {"1", "b"},
        {"2", "c"},
        {"3", "d"},
        {"4", "e"},
        {"5", "f"},
        {"6", "g"},
        {"7", "h"},
        {"8", "i"},
        {"9", "j"},
        {"10", "k"},
        {"11", "l"},
        {"12", "m"},
        {"13", "n"},
        {"14", "o"},
        {"15", "p"},
        {"16", "q"},
        {"17", "r"},
        {"18", "s"},
        {"19", "t"},
        {"20", "u"},
        {"21", "v"},
        {"22", "w"},
        {"23", "x"},
    };

    const std::string& hourTag = Hmap.at(strm.str());

    const int32_t local_minute = pt_tm.tm_min;
    std::stringstream strm2;
    if (local_minute < 10)
        {
            strm2 << "0";  // at least two digits for minutes
        }
    strm2 << local_minute;

    const std::string minTag = strm2.str();

    const int32_t local_year = pt_tm.tm_year - 100;  // 2012 is 112
    std::stringstream strm3;
    strm3 << local_year;
    std::string yearTag = strm3.str();

    const std::string& typeOfFile = fileType.at(type);
    std::string filename;
    if (base_name == "-")
        {
            filename = stationName + dayOfTheYearTag + hourTag + minTag + "." + yearTag + typeOfFile;
        }
    else
        {
            filename = base_name + "." + yearTag + typeOfFile;
        }
    return filename;
}


std::string getFilePath(const std::string& type, const std::string& base_name, const std::string& base_rinex_path)
{
    return base_rinex_path + fs::path::preferred_separator + createFilename(type, base_name);
}


std::string getNavFilePath(const Signal_Enabled_Flags& flags, int version, const std::string& base_name, const std::string& base_rinex_path)
{
    std::string type;

    if (flags.only_gps)
        {
            type = "RINEX_FILE_TYPE_GPS_NAV";
        }
    else if (flags.only_galileo)
        {
            type = "RINEX_FILE_TYPE_GAL_NAV";
        }
    else if (flags.only_glonass)
        {
            type = "RINEX_FILE_TYPE_GLO_NAV";
        }
    else if (flags.only_beidou)
        {
            type = "RINEX_FILE_TYPE_BDS_NAV";
        }
    else if (version == 2)
        {
            type = "RINEX_FILE_TYPE_GPS_NAV";  // Will need one file for GPS and one for GlONASS
        }
    else
        {
            type = "RINEX_FILE_TYPE_MIXED_NAV";
        }

    return base_rinex_path + fs::path::preferred_separator + createFilename(type, base_name);
}


/*
 * (modified versions from GNSSTk https://github.com/SGL-UT/gnsstk)
 * If the string is bigger than length, truncate it from the right.
 * otherwise, add pad characters to its right.
 *
 * Left-justifies the input in a string of the specified
 * length. If the new length (\a length) is larger than the
 * current length, the string is extended by the pad
 * character (\a pad). The default pad character is a
 * blank.
 * \param[in] s string to be modified.
 * \param[in] length new desired length of string.
 * \param[in] pad character to pad string with (blank by default).
 * \return a reference to \a s.  */
std::string& leftJustify(std::string& s,
    std::string::size_type length,
    char pad)
{
    if (length < s.length())
        {
            s = s.substr(0, length);
        }
    else
        {
            s.append(length - s.length(), pad);
        }
    return s;
}


/*
 * If the string is bigger than length, truncate it from the right.
 * otherwise, add pad characters to its right.
 *
 * Left-justifies the receiver in a string of the specified
 * length (const version). If the new length (\a length) is larger
 * than the current length, the string is extended by the pad
 * character (\a pad). The default pad character is a
 * blank.
 * \param[in] s string to be modified.
 * \param[in] length new desired length of string.
 * \param[in] pad character to pad string with (blank by default).
 * \return a reference to \a s.  */
std::string leftJustify(const std::string& s,
    std::string::size_type length,
    char pad = ' ')
{
    std::string t(s);
    return leftJustify(t, length, pad);
}


/*
 * Right-justifies the receiver in a string of the specified
 * length. If the receiver's data is shorter than the
 * requested length (\a length), it is padded on the left with
 * the pad character (\a pad). The default pad
 * character is a blank. */
std::string& rightJustify(std::string& s,
    std::string::size_type length,
    char pad)
{
    if (length < s.length())
        {
            s = s.substr(s.length() - length, std::string::npos);
        }
    else
        {
            s.insert(static_cast<std::string::size_type>(0), length - s.length(), pad);
        }
    return s;
}


/*
 * Right-justifies the receiver in a string of the specified
 * length (const version). If the receiver's data is shorter than the
 * requested length (\a length), it is padded on the left with
 * the pad character (\a pad). The default pad
 * character is a blank.*/
std::string rightJustify(const std::string& s,
    std::string::size_type length,
    char pad = ' ')
{
    std::string t(s);
    return rightJustify(t, length, pad);
}


/*
 * Convert a string to a double precision floating point number.
 * @param s string containing a number.
 * @return double representation of string.
 */
double asDouble(const std::string& s)
{
    return strtod(s.c_str(), nullptr);
}


/*
 * Convert a string to an integer.
 * @param s string containing a number.
 * @return int64_t  integer representation of string.
 */
int64_t asInt(const std::string& s)
{
    return strtol(s.c_str(), nullptr, 10);
}


/*
 * Convert a double to a string in fixed notation.
 * @param x double.
 * @param precision the number of decimal places you want displayed.
 * @return string representation of \a x.
 */
std::string asString(double x, std::string::size_type precision = 17)
{
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(precision) << x;
    return ss.str();
}


/*
 * Convert any old object to a string.
 * The class must have stream operators defined.
 * @param x object to turn into a string.
 * @return string representation of \a x.
 */
template <class X>
std::string asString(const X x)
{
    std::ostringstream ss;
    ss << x;
    return ss.str();
}


/*
 * Convert scientific notation to FORTRAN notation.
 * As an example, the string "1.5636E5" becomes " .15636D6".
 * Note that the first character of the string will be '-' if
 * the number is negative or ' ' if the first character is positive.
 * @param aStr string with number to convert
 * @param startPos start position of number in string
 * @param length length (in characters) of number, including exponent.
 * @param expLen length (in characters of exponent, not including sign.
 * @param checkSwitch will keep the method running as originally programmed
 * when set to true.  If false, the method will always resize exponentials,
 * produce an exponential with an E instead of a D, and always have a leading
 * zero.  For example -> 0.87654E-0004 or -0.1234E00005.
 */
std::string& sci2for(std::string& aStr,
    std::string::size_type startPos,
    std::string::size_type length,
    std::string::size_type expLen,
    bool checkSwitch)
{
    const auto dotIdx = aStr.find('.', startPos);
    if (dotIdx == std::string::npos || dotIdx <= startPos || dotIdx >= (startPos + length - expLen - 1))
        {
            // Invalid position for decimal point
            return aStr;
        }

    bool redoExp = !checkSwitch;
    int expAdd = 0;

    // Swap digit before '.' if exists, e.g., "1.234E5" -> ".1234E6"
    if (dotIdx > startPos)
        {
            redoExp = true;
            std::swap(aStr[dotIdx], aStr[dotIdx - 1]);
            if (asDouble(aStr.substr(startPos, length)) != 0.0)
                {
                    expAdd = 1;
                }
        }

    // Find exponent marker ('e' or 'E')
    auto expIdx = aStr.find('e', startPos);
    if (expIdx == std::string::npos)
        {
            expIdx = aStr.find('E', startPos);
            if (expIdx == std::string::npos)
                {
                    // No exponent found; not a scientific notation
                    return aStr;
                }
        }

    // Replace exponent letter: 'D' for Fortran-style, or 'E' if checkSwitch is false
    aStr[expIdx] = checkSwitch ? 'D' : 'E';

    if (redoExp)
        {
            std::string expStr = aStr.substr(expIdx + 1);
            int64_t expVal = asInt(expStr) + expAdd;

            // Replace exponent part
            aStr.erase(expIdx + 1);
            aStr += (expVal < 0) ? "-" : "+";
            aStr += rightJustify(asString(std::abs(expVal)), expLen, '0');
        }

    // Ensure leading space for positive values starting with '.'
    if (aStr[startPos] == '.')
        {
            aStr.insert(startPos, 1, ' ');
        }

    // If checkSwitch is false, always insert a leading 0 before the decimal
    if (!checkSwitch && aStr[startPos + 1] == '.')
        {
            aStr.insert(startPos + 1, 1, '0');
        }

    return aStr;
}


/*
 * Convert a double to a scientific notation number.
 * @param d the double to convert
 * @param length length (in characters) of output, including exponent
 * @param expLen length (in characters) of the exponent, with sign
 * @param showSign if true, reserves 1 character for +/- sign
 * @param checkSwitch if true, keeps the exponential sanity check for
 * exponentials above three characters in length.  If false, it removes
 * that check.
 */
std::string doub2sci(double d,
    std::string::size_type length,
    std::string::size_type expLen,
    bool showSign,
    bool checkSwitch)
{
    std::string toReturn;
    int16_t exponentLength = expLen;

    /* Validate the assumptions regarding the input arguments */
    if (exponentLength < 0)
        {
            exponentLength = 1;
        }

    if (exponentLength > 3 && checkSwitch)
        {
            exponentLength = 3;
        }

    std::stringstream c;
    c.setf(std::ios::scientific, std::ios::floatfield);

    // length - 3 for special characters ('.', 'e', '+' or '-')
    // - exponentlength (e04)
    // - 1 for the digit before the decimal (2.)
    // and if showSign == true,
    //    an extra -1 for '-' or ' ' if it's positive or negative
    int expSize = 0;
    if (showSign)
        {
            expSize = 1;
        }

    c.precision(length - 3 - exponentLength - 1 - expSize);
    c << d;
    c >> toReturn;
    return toReturn;
}


/*
 * Convert double precision floating point to a string
 * containing the number in FORTRAN notation.
 * As an example, the number 156360 becomes ".15636D6".
 * @param d number to convert.
 * @param length length (in characters) of number, including exponent.
 * @param expLen length (in characters of exponent, including sign.
 * @param checkSwitch if true, keeps the exponential sanity check for
 * exponentials above three characters in length.  If false, it removes
 * that check.
 * @return a string containing \a d in FORTRAN notation.
 */
std::string doub2for(double d,
    std::string::size_type length,
    std::string::size_type expLen,
    bool checkSwitch = true)
{
    int16_t exponentLength = expLen;

    /* Validate the assumptions regarding the input arguments */
    if (exponentLength < 0)
        {
            exponentLength = 1;
        }

    if (exponentLength > 3 && checkSwitch)
        {
            exponentLength = 3;
        }

    std::string toReturn = doub2sci(d, length, exponentLength, true, checkSwitch);
    sci2for(toReturn, 0, length, exponentLength, checkSwitch);

    return toReturn;
}


/*
 * Convert a double to the E19.12 field used in RINEX 4 navigation data
 * records (e.g., " 1.330170780420e-04"). RINEX 4 recommends the 'e'
 * exponent indicator and deprecates the FORTRAN 'D' notation
 * (see RINEX 4.02 specification, Section 6.8).
 */
std::string doub2e(double d)
{
    std::ostringstream ss;
    ss << std::scientific << std::setprecision(12) << d;
    return rightJustify(ss.str(), 19);
}


/*
 * Formats an epoch as used in RINEX 4 navigation data records:
 * yyyy mm dd hh mm ss (I4, 5(1X,I2.2))
 */
std::string get_v4_epoch_string(const boost::posix_time::ptime& p_time)
{
    const std::string timestring = boost::posix_time::to_iso_string(p_time);
    std::string line;
    line += timestring.substr(0, 4);  // year
    line += std::string(1, ' ');
    line += timestring.substr(4, 2);  // month
    line += std::string(1, ' ');
    line += timestring.substr(6, 2);  // day
    line += std::string(1, ' ');
    line += timestring.substr(9, 2);  // hour
    line += std::string(1, ' ');
    line += timestring.substr(11, 2);  // minutes
    line += std::string(1, ' ');
    line += timestring.substr(13, 2);  // seconds
    return line;
}


/*
 * RINEX 4 navigation data record header line, e.g. "> EPH G01 LNAV".
 * A blank prn (0) identifies system-wide records such as STO or ION
 */
std::string get_nav_record_header_line(const std::string& record_type, char sys_char, uint32_t prn, const std::string& msg_type)
{
    std::string line;
    line += std::string("> ");
    line += record_type;
    line += std::string(1, ' ');
    line += sys_char;
    if (prn > 0)
        {
            if (prn < 10)
                {
                    line += std::string("0");
                }
            line += std::to_string(prn);
        }
    else
        {
            line += std::string(2, ' ');
        }
    line += std::string(1, ' ');
    line += msg_type;
    return line;
}


/*
 *  Checks that the line is 80 characters length
 */
void lengthCheck(const std::string& line)
{
    if (line.length() != 80)
        {
            LOG(ERROR) << "Bad defined RINEX line: "
                       << line.length() << " characters (must be 80)" << '\n'
                       << line << '\n'
                       << "----|---1|0---|---2|0---|---3|0---|---4|0---|---5|0---|---6|0---|---7|0---|---8|\n";
        }
}


/*
 * Generation of RINEX signal strength indicators
 */
int32_t signal_strength(double snr)
{
    auto ss = static_cast<int32_t>(std::min(std::max(static_cast<int32_t>(floor(snr / 6)), 1), 9));
    return ss;
}


void override_stream_with_new_data(std::fstream& out, const std::string& filename, const std::vector<std::string>& data)
{
    out.close();
    out.open(filename, std::ios::out | std::ios::trunc);
    out.seekp(0);
    for (const auto& line : data)
        {
            out << line << '\n';
        }
    out.close();
    out.open(filename, std::ios::out | std::ios::in | std::ios::app);
    out.seekp(0, std::ios::end);
}


void add_obs_rinex_version_and_type(std::fstream& out, const std::string& type, const std::string& version)
{
    std::string line;
    line += std::string(5, ' ');
    line += version;
    line += std::string(11, ' ');
    line += leftJustify("OBSERVATION DATA", 20);
    line += satelliteSystem.at(type);
    line += std::string(19, ' ');
    line += std::string("RINEX VERSION / TYPE");
    lengthCheck(line);
    out << line << '\n';
}


void add_constellation_legend(std::fstream& out, const std::string& constellation_legend)
{
    std::string line;
    line += leftJustify(constellation_legend, 60);
    line += leftJustify("COMMENT", 20);
    lengthCheck(line);
    out << line << '\n';
}


void add_run_by_line(std::fstream& out, const std::string& local_time)
{
    std::string line;
    line += local_time;
    line += std::string("PGM / RUN BY / DATE");
    line += std::string(1, ' ');
    lengthCheck(line);
    out << line << '\n';
}


void add_generated_by_gnss_sdr(std::fstream& out, const std::string& constellation, const std::string& file_type)
{
    std::string line;
    line += leftJustify(constellation + " " + file_type + " FILE GENERATED BY GNSS-SDR", 60);
    line += leftJustify("COMMENT", 20);
    lengthCheck(line);
    out << line << '\n';
}


void add_gnss_sdr_version(std::fstream& out)
{
    std::string line;
    std::string gnss_sdr_version(GNSS_SDR_VERSION);
    line += "GNSS-SDR VERSION ";
    line += leftJustify(gnss_sdr_version, 43);
    line += leftJustify("COMMENT", 20);
    lengthCheck(line);
    out << line << '\n';
}


void add_gnss_sdr_url(std::fstream& out)
{
    std::string line;
    line += leftJustify("See https://gnss-sdr.org", 60);
    line += leftJustify("COMMENT", 20);
    lengthCheck(line);
    out << line << '\n';
}


void add_marker_name(std::fstream& out)
{
    std::string line;
    line += leftJustify("DEFAULT MARKER NAME", 60);  // put a flag or a property,
    line += leftJustify("MARKER NAME", 20);
    lengthCheck(line);
    out << line << '\n';
}


void add_obs_observer_agency(std::fstream& out)
{
    // -------- Line OBSERVER / AGENCY
    std::string line;
    std::string username;
#if ANDROID
    username = "ANDROID USER";
#else
    std::array<char, 20> c_username{};
    const int32_t nGet = getlogin_r(c_username.data(), c_username.size() - 1);
    if (nGet == 0)
        {
            username = c_username.data();
        }
    else
        {
            username = "UNKNOWN USER";
        }
#endif
    line += leftJustify(username, 20);
    line += leftJustify("CTTC", 40);  // add flag and property
    line += leftJustify("OBSERVER / AGENCY", 20);
    lengthCheck(line);
    out << line << '\n';
}


/*
 * Fits a GNSS-SDR version string into the 20 characters of the receiver
 * version field. Development builds are named <release>.git-<branch>-<commit>:
 * if that is too long, the branch name is dropped, since the commit already
 * identifies the build
 */
std::string get_receiver_version(std::string version)
{
    const std::string::size_type field_width = 20;
    if (version.length() > field_width)
        {
            const std::string git_tag(".git-");
            const auto git_pos = version.find(git_tag);
            const auto commit_pos = version.rfind('-');
            if (git_pos != std::string::npos && commit_pos >= git_pos + git_tag.length())
                {
                    version = version.substr(0, git_pos + git_tag.length()) + version.substr(commit_pos + 1);
                }
            if (version.length() > field_width)
                {
                    version.resize(field_width);
                }
        }
    return version;
}


void add_obs_rec_type(std::fstream& out)
{
    std::string line;
    // -------- Line  REC / TYPE VERS
    line += leftJustify("GNSS-SDR", 20);           // add flag and property
    line += leftJustify("Software Receiver", 20);  // add flag and property
    line += leftJustify(get_receiver_version(GNSS_SDR_VERSION), 20);
    line += leftJustify("REC # / TYPE / VERS", 20);
    lengthCheck(line);
    out << line << '\n';
}


void add_obs_antenna(std::fstream& out)
{
    std::string line;

    // -------- ANTENNA TYPE
    line.clear();
    line += leftJustify("Antenna number", 20);  // add flag and property
    line += leftJustify("Antenna type", 20);    // add flag and property
    line += std::string(20, ' ');
    line += leftJustify("ANT # / TYPE", 20);
    lengthCheck(line);
    out << line << '\n';

    // -------- APPROX POSITION  (optional for moving platforms)
    // put here real data!
    double antena_x = 0.0;
    double antena_y = 0.0;
    double antena_z = 0.0;
    line.clear();
    line += rightJustify(asString(antena_x, 4), 14);
    line += rightJustify(asString(antena_y, 4), 14);
    line += rightJustify(asString(antena_z, 4), 14);
    line += std::string(18, ' ');
    line += leftJustify("APPROX POSITION XYZ", 20);
    lengthCheck(line);
    out << line << '\n';

    // -------- ANTENNA: DELTA H/E/N
    // put here real data!
    double antena_h = 0.0;
    double antena_e = 0.0;
    double antena_n = 0.0;
    line.clear();
    line += rightJustify(asString(antena_h, 4), 14);
    line += rightJustify(asString(antena_e, 4), 14);
    line += rightJustify(asString(antena_n, 4), 14);
    line += std::string(18, ' ');
    line += leftJustify("ANTENNA: DELTA H/E/N", 20);
    lengthCheck(line);
    out << line << '\n';
}


std::string get_local_time(int version)
{
    std::string line;
    line += std::string("GNSS-SDR");
    line += std::string(12, ' ');
    std::string username;
#if ANDROID
    username = "ANDROID USER";
#else
    std::array<char, 20> c_username{};
    const int32_t nGet = getlogin_r(c_username.data(), c_username.size() - 1);
    if (nGet == 0)
        {
            username = c_username.data();
        }
    else
        {
            username = "UNKNOWN USER";
        }
#endif

    line += leftJustify(username, 20);
    const boost::gregorian::date today = boost::gregorian::day_clock::local_day();

    const boost::local_time::time_zone_ptr zone(new boost::local_time::posix_time_zone("UTC"));
    const boost::local_time::local_date_time pt = boost::local_time::local_sec_clock::local_time(zone);
    const tm pt_tm = boost::local_time::to_tm(pt);

    std::stringstream strmHour;
    const int32_t utc_hour = pt_tm.tm_hour;
    if (utc_hour < 10)
        {
            strmHour << "0";  //  two digits for hours
        }
    strmHour << utc_hour;

    std::stringstream strmMin;
    const int32_t utc_minute = pt_tm.tm_min;
    if (utc_minute < 10)
        {
            strmMin << "0";  //  two digits for minutes
        }
    strmMin << utc_minute;

    if (version == 2)
        {
            const int32_t day = pt_tm.tm_mday;
            line += rightJustify(std::to_string(day), 2);
            line += std::string("-");

            const std::map<int32_t, std::string> months = {
                {0, "JAN"}, {1, "FEB"}, {2, "MAR"}, {3, "APR"}, {4, "MAY"}, {5, "JUN"},
                {6, "JUL"}, {7, "AUG"}, {8, "SEP"}, {9, "OCT"}, {10, "NOV"}, {11, "DEC"}};

            line += months.at(pt_tm.tm_mon);
            line += std::string("-");
            line += std::to_string(pt_tm.tm_year - 100);
            line += std::string(1, ' ');
            line += strmHour.str();
            line += std::string(":");
            line += strmMin.str();
            line += std::string(5, ' ');
        }

    if (version >= 3)
        {
            line += boost::gregorian::to_iso_string(today);
            line += std::string(1, ' ');
            line += strmHour.str();
            line += strmMin.str();

            std::stringstream strm2;
            const int32_t utc_seconds = pt_tm.tm_sec;
            if (utc_seconds < 10)
                {
                    strm2 << "0";  //  two digits for seconds
                }
            strm2 << utc_seconds;
            line += strm2.str();
            line += std::string(1, ' ');
            line += std::string("UTC");
            line += std::string(1, ' ');
        }
    return line;
}


void add_navigation_header_start(std::fstream& out, const std::string& type, const std::string& constellation, int version, const std::string& version_str)
{
    std::string line;

    // -------- Line 1
    line = std::string(5, ' ');
    line += version_str;
    line += std::string(11, ' ');

    if (version == 2)
        {
            if (constellation == "GPS")
                {
                    line += std::string("N: GPS NAV DATA");
                    line += std::string(25, ' ');
                }
            else
                {
                    line += std::string("G: GLONASS NAV DATA");
                    line += std::string(21, ' ');
                }
        }
    else
        {
            line += std::string("N: GNSS NAV DATA");
            line += std::string(4, ' ');
            line += type;
            line += std::string(20 - type.size(), ' ');
        }

    line += std::string("RINEX VERSION / TYPE");
    lengthCheck(line);
    out << line << '\n';

    // -------- Line 2
    add_run_by_line(out, get_local_time(version));

    // -------- Line COMMENT
    add_generated_by_gnss_sdr(out, constellation, "NAVIGATION MESSAGE");

    // -------- Line COMMENT
    add_gnss_sdr_version(out);

    // -------- Line COMMENT
    add_gnss_sdr_url(out);
}


void add_observation_header_start(std::fstream& out,
    const std::string& type,
    const std::string& constellation,
    const std::string& local_time,
    const std::string& version,
    const std::string& constellation_legend)
{
    // -------- Line 1
    add_obs_rinex_version_and_type(out, type, version);

    // -------- Line 2
    add_constellation_legend(out, constellation_legend);

    // -------- Line 3
    add_run_by_line(out, local_time);

    // -------- Line COMMENT
    add_generated_by_gnss_sdr(out, constellation, "OBSERVATION DATA");

    // -------- Line COMMENT
    add_gnss_sdr_version(out);

    // -------- Line COMMENT
    add_gnss_sdr_url(out);

    // -------- Line MARKER NAME
    add_marker_name(out);

    // -------- Line OBSERVER / AGENCY
    add_obs_observer_agency(out);

    // -------- Line  REC / TYPE VERS
    add_obs_rec_type(out);

    add_obs_antenna(out);
}


std::string get_iono_line(const std::string& identifier, double value0, double value1, double value2, double value3)
{
    std::string line;

    line += identifier;
    line += std::string(1, ' ');
    line += rightJustify(doub2for(value0, 10, 2), 12);
    line += rightJustify(doub2for(value1, 10, 2), 12);
    line += rightJustify(doub2for(value2, 10, 2), 12);
    line += rightJustify(doub2for(value3, 10, 2), 12);
    line += std::string(7, ' ');
    line += leftJustify("IONOSPHERIC CORR", 20);
    lengthCheck(line);

    return line;
}


std::string get_iono_line_v2(const std::string& identifier, double value0, double value1, double value2, double value3)
{
    std::string line;

    line += std::string(2, ' ');
    line += rightJustify(doub2for(value0, 10, 2), 12);
    line += rightJustify(doub2for(value1, 10, 2), 12);
    line += rightJustify(doub2for(value2, 10, 2), 12);
    line += rightJustify(doub2for(value3, 10, 2), 12);
    line += std::string(10, ' ');
    line += leftJustify(identifier, 20);
    lengthCheck(line);

    return line;
}


std::string get_gps_iono_alpha_line_v2(const Gps_Iono& iono)
{
    return get_iono_line_v2("ION ALPHA", iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3);
}


std::string get_gps_iono_beta_line_v2(const Gps_Iono& iono)
{
    return get_iono_line_v2("ION BETA", iono.beta0, iono.beta1, iono.beta2, iono.beta3);
}


std::string get_delta_utc_line_v2(const Gps_Utc_Model& utc_model, const Gps_Ephemeris& eph, int32_t ref_gps_week)
{
    std::string line;

    line += std::string(3, ' ');
    line += rightJustify(doub2for(utc_model.A0, 18, 2), 19);
    line += rightJustify(doub2for(utc_model.A1, 18, 2), 19);
    line += rightJustify(std::to_string(utc_model.tot), 9);

    const int32_t WN_T = expand_lnav_utc_week(utc_model.WN_T, eph.WN, ref_gps_week);
    line += rightJustify(std::to_string(WN_T), 9);

    line += std::string(1, ' ');
    line += leftJustify("DELTA-UTC: A0,A1,T,W", 20);
    lengthCheck(line);

    return line;
}


std::string get_time_corr_line(const std::string& identifier, double a0, double a1, const int32_t* tot = nullptr, const int32_t* wn = nullptr)
{
    std::string line;

    line += identifier;
    line += rightJustify(doub2for(a0, 16, 2), 18);
    line += rightJustify(doub2for(a1, 15, 2), 16);

    if (tot && wn)
        {
            line += rightJustify(std::to_string(*tot), 7);
            line += rightJustify(std::to_string(*wn), 5);
            line += std::string(10, ' ');
        }
    else
        {
            line += std::string(22, ' ');
        }

    line += leftJustify("TIME SYSTEM CORR", 20);
    lengthCheck(line);

    return line;
}


// For leap second information, see https://endruntechnologies.com/support/leap-seconds
std::string get_leap_second_line(int32_t Delta_tLS, int32_t Delta_tLSF, int32_t WN_LSF, int32_t DN)
{
    std::string line;

    line += rightJustify(std::to_string(Delta_tLS), 6);
    line += rightJustify(std::to_string(Delta_tLSF), 6);
    line += rightJustify(std::to_string(WN_LSF), 6);
    line += rightJustify(std::to_string(DN), 6);
    line += std::string(36, ' ');
    line += leftJustify("LEAP SECONDS", 20);
    lengthCheck(line);

    return line;
}


std::string get_blank_leap_second_line()
{
    std::string line;

    line += std::string(60, ' ');
    line += leftJustify("LEAP SECONDS", 20);
    lengthCheck(line);

    return line;
}


std::string get_end_of_header_line()
{
    std::string line;

    line += std::string(60, ' ');
    line += leftJustify("END OF HEADER", 20);
    lengthCheck(line);

    return line;
}


std::string get_gps_iono_alpha_line(const Gps_Iono& iono)
{
    return get_iono_line("GPSA", iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3);
}


std::string get_gps_iono_beta_line(const Gps_Iono& iono)
{
    return get_iono_line("GPSB", iono.beta0, iono.beta1, iono.beta2, iono.beta3);
}


std::string get_gps_iono_alpha_line(const Gps_CNAV_Iono& iono)
{
    return get_iono_line("GPSA", iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3);
}


std::string get_gps_iono_beta_line(const Gps_CNAV_Iono& iono)
{
    return get_iono_line("GPSB", iono.beta0, iono.beta1, iono.beta2, iono.beta3);
}


std::string get_galileo_iono_alpha_line(const Galileo_Iono& iono)
{
    return get_iono_line("GAL ", iono.ai0, iono.ai1, iono.ai2, 0.0);
}


std::string get_beidou_iono_alpha_line(const Beidou_Dnav_Iono& iono)
{
    return get_iono_line("BDSA", iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3);
}


std::string get_beidou_iono_beta_line(const Beidou_Dnav_Iono& iono)
{
    return get_iono_line("BDSB", iono.beta0, iono.beta1, iono.beta2, iono.beta3);
}


std::string get_gps_time_corr_line(const Gps_Utc_Model& utc_model, const Gps_Ephemeris& gps_eph, int32_t ref_gps_week)
{
    int32_t WN_T = expand_lnav_utc_week(utc_model.WN_T, gps_eph.WN, ref_gps_week);

    return get_time_corr_line("GPUT", utc_model.A0, utc_model.A1, &utc_model.tot, &WN_T);
}


std::string get_gps_time_corr_line(const Gps_CNAV_Utc_Model& utc_model)
{
    return get_time_corr_line("GPUT", utc_model.A0, utc_model.A1, &utc_model.tot, &utc_model.WN_T);
}


std::string get_galileo_time_corr_line(const Galileo_Utc_Model& utc_model, int32_t ref_week)
{
    // The reference week is broadcast modulo 256; RINEX requires a continuous number
    const int32_t wn_ot = expand_truncated_week(utc_model.WNot, ref_week, 256);
    return get_time_corr_line("GAUT", utc_model.A0, utc_model.A1, &utc_model.tot, &wn_ot);
}


std::string get_beidou_time_corr_line(const Beidou_Dnav_Utc_Model& utc_model)
{
    return get_time_corr_line("BDUT", utc_model.A0_UTC, utc_model.A1_UTC);
}


std::string get_beidou_time_corr_line(const Beidou_Cnav1_Utc_Model& utc_model)
{
    // Unlike DNAV, B-CNAV1 broadcasts the reference time and full BDT week.
    return get_time_corr_line("BDUT", utc_model.A0, utc_model.A1, &utc_model.tot, &utc_model.WN_t);
}


std::string get_glonass_time_corr_line(const Glonass_Gnav_Utc_Model& utc_model)
{
    // TauC is stored as -TauC (see RINEX 3.02, Section 8.3.1), and T and W
    // are zero for GLONASS (Table A5)
    const int32_t zero = 0;
    return get_time_corr_line("GLUT", negated(utc_model.d_tau_c), 0.0, &zero, &zero);
}


std::string get_gps_to_galileo_time_corr_line(const Galileo_Utc_Model& utc_model, int32_t ref_week)
{
    // The reference week is broadcast modulo 64; RINEX requires a continuous number
    const int32_t wn_0g = expand_truncated_week(utc_model.WN_0G, ref_week, 64);
    return get_time_corr_line("GPGA", utc_model.A_0G, utc_model.A_1G, &utc_model.t_0G, &wn_0g);
}


std::string get_glonass_to_gps_time_corr_line(const Glonass_Gnav_Utc_Model& utc_model)
{
    // T and W are zero for GLONASS (see RINEX 3.02, Table A5)
    const int32_t zero = 0;
    return get_time_corr_line("GLGP", utc_model.d_tau_gps, 0.0, &zero, &zero);
}


std::string get_glonass_time_corr_line_v2(const Glonass_Gnav_Utc_Model& utc_model, const Glonass_Gnav_Ephemeris& eph)
{
    // Set reference time and its clock corrections
    const boost::posix_time::ptime p_utc_ref_time = eph.glot_to_utc(eph.d_t_b, 0.0);
    const std::string timestring = boost::posix_time::to_iso_string(p_utc_ref_time);
    const std::string year(timestring, 0, 4);
    const std::string month(timestring, 4, 2);
    const std::string day(timestring, 6, 2);

    std::string line;
    line += rightJustify(year, 6);
    line += rightJustify(month, 6);
    line += rightJustify(day, 6);
    line += std::string(3, ' ');
    line += rightJustify(doub2for(negated(utc_model.d_tau_c), 18, 2), 19);
    line += std::string(20, ' ');
    line += leftJustify("CORR TO SYSTEM TIME", 20);
    lengthCheck(line);

    return line;
}


std::string get_leap_second_line_v2(const Gps_Utc_Model& utc_model)
{
    std::string line;
    line += rightJustify(std::to_string(utc_model.DeltaT_LS), 6);
    line += std::string(54, ' ');
    line += leftJustify("LEAP SECONDS", 20);
    lengthCheck(line);
    return line;
}


std::string get_leap_second_line(const Gps_Utc_Model& utc_model, const Gps_Ephemeris& gps_eph, int32_t ref_gps_week)
{
    const int32_t WN_LSF = expand_lnav_utc_week(utc_model.WN_LSF, gps_eph.WN, ref_gps_week);
    return get_leap_second_line(utc_model.DeltaT_LS, utc_model.DeltaT_LSF, WN_LSF, utc_model.DN);
}


std::string get_leap_second_line(const Gps_CNAV_Utc_Model& utc_model)
{
    return get_leap_second_line(utc_model.DeltaT_LS, utc_model.DeltaT_LSF, utc_model.WN_LSF, utc_model.DN);
}


std::string get_leap_second_line(const Galileo_Utc_Model& utc_model, int32_t ref_week)
{
    // WN_LSF is broadcast modulo 256; RINEX requires a continuous number
    const int32_t wn_lsf = expand_truncated_week(utc_model.WN_LSF, ref_week, 256);
    return get_leap_second_line(utc_model.Delta_tLS, utc_model.Delta_tLSF, wn_lsf, utc_model.DN);
}


std::string get_leap_second_line(const Beidou_Dnav_Utc_Model& utc_model, const Beidou_Dnav_Ephemeris& eph)
{
    // BeiDou broadcasts BDT-UTC, a modulo-256 BDT week, and day 0-6;
    // RINEX requires GPS-UTC, a continuous GPS week, and day 1-7.
    const int32_t bds_week_lsf = expand_truncated_week(utc_model.WN_LSF, eph.WN, 256);
    const int32_t gps_week_lsf = bds_week_lsf + BEIDOU_DNAV_BDT2GPST_WEEK_NUM_OFFSET;
    const int32_t gps_delta_tls = utc_model.DeltaT_LS + BEIDOU_DNAV_BDT2GPST_LEAP_SEC_OFFSET;
    const int32_t gps_delta_tlsf = static_cast<int32_t>(utc_model.DeltaT_LSF) + BEIDOU_DNAV_BDT2GPST_LEAP_SEC_OFFSET;
    const int32_t gps_day_number = utc_model.DN + 1;
    return get_leap_second_line(gps_delta_tls, gps_delta_tlsf, gps_week_lsf, gps_day_number);
}


std::string get_leap_second_line(const Beidou_Cnav1_Utc_Model& utc_model)
{
    // B-CNAV1 broadcasts BDT-UTC, a full 13-bit BDT week, and day 0-6;
    // RINEX requires GPS-UTC, a continuous GPS week, and day 1-7.
    const int32_t gps_week_lsf = utc_model.WN_LSF + BEIDOU_DNAV_BDT2GPST_WEEK_NUM_OFFSET;
    const int32_t gps_delta_tls = utc_model.delta_t_LS + BEIDOU_DNAV_BDT2GPST_LEAP_SEC_OFFSET;
    const int32_t gps_delta_tlsf = utc_model.delta_t_LSF + BEIDOU_DNAV_BDT2GPST_LEAP_SEC_OFFSET;
    const int32_t gps_day_number = utc_model.DN + 1;
    return get_leap_second_line(gps_delta_tls, gps_delta_tlsf, gps_week_lsf, gps_day_number);
}


void write_two_digits_string(const std::string& two_digit_string, bool remove_leading_zero, std::string& line)
{
    if (remove_leading_zero && boost::lexical_cast<int32_t>(two_digit_string) < 10)
        {
            line += std::string(1, ' ');
            line += two_digit_string.substr(1, 1);
        }
    else
        {
            line += two_digit_string;
        }
}


void add_svclk_to_line(const boost::posix_time::ptime& system_time, bool log_seconds, int version, std::string& line)
{
    const std::string timestring = boost::posix_time::to_iso_string(system_time);
    // RINEX 2.11 writes two-digit years
    const std::string year = (version == 2) ? std::string(timestring, 2, 2) : std::string(timestring, 0, 4);
    const std::string month(timestring, 4, 2);
    const std::string day(timestring, 6, 2);
    const std::string hour(timestring, 9, 2);
    const std::string minutes(timestring, 11, 2);
    const std::string seconds(timestring, 13, 2);

    line += std::string(1, ' ');
    line += year;
    line += std::string(1, ' ');
    write_two_digits_string(month, version == 2, line);
    line += std::string(1, ' ');
    write_two_digits_string(day, version == 2, line);
    line += std::string(1, ' ');
    line += hour;
    line += std::string(1, ' ');
    line += minutes;
    line += std::string(1, ' ');

    if (log_seconds)
        {
            line += seconds;
            line += std::string(1, ' ');
        }
}


std::string get_obs_epoch_record_lines(const boost::posix_time::ptime& system_time, double seconds, int version)
{
    // -------- EPOCH record
    // RINEX 2.11: 1X,I2.2,4(1X,I2),F11.7,2X,I1
    // RINEX 3.02 and 4.02: A1,1X,I4,4(1X,I2.2),F11.7,2X,I1
    std::string line = (version == 2) ? std::string() : std::string(1, '>');

    // double utc_t = nav_msg.utc_time(nav_msg.sv_clock_correction(obs_time));
    // const double gps_t = eph.sv_clock_correction(obs_time);

    add_svclk_to_line(system_time, false, version, line);

    // Add extra 0 if seconds are < 10
    if (seconds < 10)
        {
            line += std::string(1, '0');
        }
    line += asString(seconds, 7);
    line += std::string(2, ' ');

    // Epoch flag 0: OK     1: power failure between previous and current epoch   <1: Special event
    line += std::string(1, '0');

    return line;
}


void add_obs_sat_record_line(const Gnss_Synchro& synchro, std::string& line, bool padding = true)
{
    if (!synchro.Flag_valid_pseudorange)
        {
            // No valid observation for this signal (e.g. not currently
            // tracked for this satellite). RINEX allows 0.0 or blanks, but
            // a formatted zero carries an SSI and reads as a real observation.
            line += std::string(4 * 16, ' ');
            if (padding && line.size() < 80)
                {
                    line += std::string(80 - line.size(), ' ');
                }
            return;
        }

    const int32_t ssi = signal_strength(synchro.CN0_dB_hz);
    const char lli = synchro.Flag_cycle_slip ? '1' : ' ';
    // bit 0: loss of lock or cycle slip; a half-cycle re-resolution is a
    // one-epoch slip event on the carrier phase only. RINEX defines bit 1 as
    // a persistent "half-cycle ambiguity unresolved" state, which never
    // applies here (polarity is always resolved before observations are
    // produced), so writing the event to bit 1 would make post-processors
    // see two spurious state transitions per event
    const char phase_lli = (synchro.Flag_cycle_slip || synchro.Flag_half_cycle_slip) ? '1' : ' ';

    // PSEUDORANGE
    line += rightJustify(asString(synchro.Pseudorange_m, 3), 14);
    line += std::string(1, lli);                      // Loss of lock indicator (LLI)
    line += rightJustify(asString<int32_t>(ssi), 1);  // Signal Strength Indicator (SSI)

    // PHASE
    line += rightJustify(asString(synchro.Carrier_phase_rads / TWO_PI, 3), 14);
    line += std::string(1, phase_lli);                // Loss of lock indicator (LLI)
    line += rightJustify(asString<int32_t>(ssi), 1);  // Signal Strength Indicator (SSI)

    // DOPPLER
    line += rightJustify(asString(synchro.Carrier_Doppler_hz, 3), 14);
    line += std::string(1, lli);                      // Loss of lock indicator (LLI)
    line += rightJustify(asString<int32_t>(ssi), 1);  // Signal Strength Indicator (SSI)

    // SIGNAL STRENGTH
    line += rightJustify(asString(synchro.CN0_dB_hz, 3), 14);
    line += std::string(2, ' ');  // LLI and SSI are not applicable to signal strength

    if (padding && line.size() < 80)
        {
            line += std::string(80 - line.size(), ' ');
        }
}


void add_constellation_obs_sat_record_lines(std::fstream& out, const std::string& system, const Constellation_Observables_Map& observables, int version)
{
    const auto system_char = satelliteSystem.at(system);

    for (const auto& it : observables.at(system_char))
        {
            std::string line;

            if (version >= 3)
                {
                    auto prn = it.first;
                    if (system_char == satelliteSystem.at("QZSS"))
                        {
                            prn = to_rinex_qzss_prn(prn);
                        }
                    line += system_char;
                    if (static_cast<int32_t>(prn) < 10)
                        {
                            line += std::string(1, '0');
                        }
                    line += std::to_string(static_cast<int32_t>(prn));
                }

            for (const auto& observable_iter : it.second)
                {
                    add_obs_sat_record_line(observable_iter.second, line, false);
                }

            if (line.size() < 80)
                {
                    line += std::string(80 - line.size(), ' ');
                }

            out << line << '\n';
        }
}


void add_constellation_obs_sat_record_lines(std::fstream& out, const Signal_Enabled_Flags& flags, const Constellation_Observables_Map& observables, int version)
{
    if (flags.has_gps)
        {
            add_constellation_obs_sat_record_lines(out, "GPS", observables, version);
        }
    if (flags.has_galileo)
        {
            add_constellation_obs_sat_record_lines(out, "Galileo", observables, version);
        }
    if (flags.has_glonass)
        {
            add_constellation_obs_sat_record_lines(out, "GLONASS", observables, version);
        }
    if (flags.has_beidou)
        {
            add_constellation_obs_sat_record_lines(out, "Beidou", observables, version);
        }
    if (flags.has_qzss)
        {
            add_constellation_obs_sat_record_lines(out, "QZSS", observables, version);
        }
}


std::string get_nav_sv_epoch_svclk_line(const boost::posix_time::ptime& p_utc_time, char sys_char, uint32_t prn, double value0, double value1, double value2, int version = 3)
{
    std::string line;

    line += sys_char;

    if (prn < 10)
        {
            line += std::string("0");
        }

    line += std::to_string(prn);

    if (version == 4)
        {
            line += std::string(1, ' ');
            line += get_v4_epoch_string(p_utc_time);
            line += doub2e(value0);
            line += doub2e(value1);
            line += doub2e(value2);

            lengthCheck(line);

            return line;
        }

    add_svclk_to_line(p_utc_time, true, 3, line);

    line += doub2for(value0, 18, 2);
    line += std::string(1, ' ');
    line += doub2for(value1, 18, 2);
    line += std::string(1, ' ');
    line += doub2for(value2, 18, 2);

    lengthCheck(line);

    return line;
}


std::string get_nav_broadcast_orbit(const double* value0, const double* value1, const double* value2, const double* value3, uint32_t version = 3)
{
    std::string line;

    if (version == 4)
        {
            // 4X,4E19.12 with blank fields for data not known / not defined
            line += std::string(4, ' ');
            line += value0 ? doub2e(*value0) : std::string(19, ' ');
            line += value1 ? doub2e(*value1) : std::string(19, ' ');
            line += value2 ? doub2e(*value2) : std::string(19, ' ');
            line += value3 ? doub2e(*value3) : std::string(19, ' ');

            lengthCheck(line);

            return line;
        }

    line += std::string(version + 2, ' ');
    line += value0 ? doub2for(*value0, 18, 2) : std::string(18, ' ');
    line += std::string(1, ' ');
    line += value1 ? doub2for(*value1, 18, 2) : std::string(18, ' ');
    line += std::string(1, ' ');
    line += value2 ? doub2for(*value2, 18, 2) : std::string(18, ' ');
    line += std::string(1, ' ');
    line += value3 ? doub2for(*value3, 18, 2) : std::string(18, ' ');

    if (version == 2)
        {
            line += std::string(1, ' ');
        }

    lengthCheck(line);

    return line;
}


/*
 * RINEX 4 System Time Offset (STO) data record
 * (see RINEX 4.02 specification, Table A33)
 */
void add_sto_record(std::fstream& out, char sys_char, const std::string& msg_type,
    const boost::posix_time::ptime& ref_epoch, const std::string& sto_label,
    const std::string& utc_id, double t_tm, double a0, double a1, double a2)
{
    out << get_nav_record_header_line("STO", sys_char, 0, msg_type) << '\n';

    std::string line;
    line += std::string(4, ' ');
    line += get_v4_epoch_string(ref_epoch);
    line += std::string(1, ' ');
    line += leftJustify(sto_label, 18);
    line += std::string(1, ' ');
    line += leftJustify("", 18);  // SBAS ID, blank if not SBUT
    line += std::string(1, ' ');
    line += leftJustify(utc_id, 18);
    lengthCheck(line);
    out << line << '\n';

    line.clear();
    line += std::string(4, ' ');
    line += doub2e(t_tm);
    line += doub2e(a0);
    line += doub2e(a1);
    line += doub2e(a2);
    lengthCheck(line);
    out << line << '\n';
}


/*
 * RINEX 4 Earth Orientation Parameter (EOP) data record
 * (see RINEX 4.02 specification, Table A34)
 */
void add_eop_record(std::fstream& out, char sys_char, uint32_t prn,
    const boost::posix_time::ptime& ref_epoch, double t_tm,
    double pm_x, double pm_x_dot, double pm_y, double pm_y_dot,
    double delta_ut1, double delta_ut1_dot)
{
    const double unavailable_second_order_term = 0.0;
    out << get_nav_record_header_line("EOP", sys_char, prn, "CNVX") << '\n';

    std::string line;
    line += std::string(4, ' ');
    line += get_v4_epoch_string(ref_epoch);
    line += doub2e(pm_x);
    line += doub2e(pm_x_dot);
    line += doub2e(unavailable_second_order_term);
    lengthCheck(line);
    out << line << '\n';

    line.clear();
    line += std::string(23, ' ');  // 4X,A19 spare field
    line += doub2e(pm_y);
    line += doub2e(pm_y_dot);
    line += doub2e(unavailable_second_order_term);
    lengthCheck(line);
    out << line << '\n';

    // CNAV does not broadcast second-order terms; RINEX requires unavailable
    // EOP parameters to be represented by zero rather than a blank field.
    out << get_nav_broadcast_orbit(&t_tm, &delta_ut1, &delta_ut1_dot, &unavailable_second_order_term, 4) << '\n';
}


/*
 * RINEX 4 Ionosphere (ION) Klobuchar model data record
 * (see RINEX 4.02 specification, Table A35). The message subtype is
 * compulsory for the QZSS CNVX message type (WIDE or JAPN) and shall be
 * left blank otherwise
 */
void add_ion_klobuchar_record(std::fstream& out, char sys_char, const std::string& msg_type,
    const boost::posix_time::ptime& transmit_time,
    double alpha0, double alpha1, double alpha2, double alpha3,
    double beta0, double beta1, double beta2, double beta3,
    const std::string& subtype = "")
{
    std::string header_line = get_nav_record_header_line("ION", sys_char, 0, msg_type);
    if (!subtype.empty())
        {
            header_line += std::string(1, ' ');
            header_line += subtype;
        }
    out << header_line << '\n';

    std::string line;
    line += std::string(4, ' ');
    line += get_v4_epoch_string(transmit_time);
    line += doub2e(alpha0);
    line += doub2e(alpha1);
    line += doub2e(alpha2);
    lengthCheck(line);
    out << line << '\n';

    out << get_nav_broadcast_orbit(&alpha3, &beta0, &beta1, &beta2, 4) << '\n';
    out << get_nav_broadcast_orbit(&beta3, nullptr, nullptr, nullptr, 4) << '\n';
}


/*
 * RINEX 4 Ionosphere (ION) BDGIM model data record
 * (see RINEX 4.02 specification, Table A37)
 */
void add_ion_bdgim_record(std::fstream& out, char sys_char,
    const boost::posix_time::ptime& transmit_time,
    double alpha1, double alpha2, double alpha3, double alpha4, double alpha5,
    double alpha6, double alpha7, double alpha8, double alpha9)
{
    out << get_nav_record_header_line("ION", sys_char, 0, "CNVX") << '\n';

    std::string line;
    line += std::string(4, ' ');
    line += get_v4_epoch_string(transmit_time);
    line += doub2e(alpha1);
    line += doub2e(alpha2);
    line += doub2e(alpha3);
    lengthCheck(line);
    out << line << '\n';

    out << get_nav_broadcast_orbit(&alpha4, &alpha5, &alpha6, &alpha7, 4) << '\n';
    out << get_nav_broadcast_orbit(&alpha8, &alpha9, nullptr, nullptr, 4) << '\n';
}


/*
 * RINEX 4 Ionosphere (ION) NeQuick-G model data record
 * (see RINEX 4.02 specification, Table A36)
 */
void add_ion_nequick_g_record(std::fstream& out,
    const boost::posix_time::ptime& transmit_time,
    double ai0, double ai1, double ai2, double disturbance_flags)
{
    out << get_nav_record_header_line("ION", satelliteSystem.at("Galileo"), 0, "IFNV") << '\n';

    std::string line;
    line += std::string(4, ' ');
    line += get_v4_epoch_string(transmit_time);
    line += doub2e(ai0);
    line += doub2e(ai1);
    line += doub2e(ai2);
    lengthCheck(line);
    out << line << '\n';

    out << get_nav_broadcast_orbit(&disturbance_flags, nullptr, nullptr, nullptr, 4) << '\n';
}


void add_obs_signal_strength(std::fstream& out)
{
    std::string line;
    line += leftJustify("DBHZ", 20);
    line += std::string(40, ' ');
    line += leftJustify("SIGNAL STRENGTH UNIT", 20);
    lengthCheck(line);
    out << line << '\n';
}


std::string get_time_of_first_obs_line(const std::string& time_system_id, const boost::posix_time::ptime& system_time, double seconds)
{
    std::string line(43, ' ');
    if (!system_time.is_not_a_date_time())
        {
            const std::string time = boost::posix_time::to_iso_string(system_time);
            line = rightJustify(time.substr(0, 4), 6);
            line += rightJustify(time.substr(4, 2), 6);
            line += rightJustify(time.substr(6, 2), 6);
            line += rightJustify(time.substr(9, 2), 6);
            line += rightJustify(time.substr(11, 2), 6);
            line += rightJustify(asString(seconds, 7), 13);
        }
    line += rightJustify(time_system_id, 8);
    line += std::string(9, ' ');
    line += leftJustify("TIME OF FIRST OBS", 20);
    lengthCheck(line);
    return line;
}


std::string get_datetime_v2(const boost::posix_time::ptime& p_utc_time)
{
    std::string line;

    const std::string timestring = boost::posix_time::to_iso_string(p_utc_time);
    const std::string year(timestring, 2, 2);
    const std::string month(timestring, 4, 2);
    const std::string day(timestring, 6, 2);
    const std::string hour(timestring, 9, 2);
    const std::string minutes(timestring, 11, 2);
    const std::string seconds(timestring, 13, 2);

    line += year;
    line += std::string(1, ' ');
    write_two_digits_string(month, true, line);
    line += std::string(1, ' ');
    write_two_digits_string(day, true, line);
    line += std::string(1, ' ');
    write_two_digits_string(hour, true, line);
    line += std::string(1, ' ');
    write_two_digits_string(minutes, true, line);
    line += std::string(1, ' ');
    write_two_digits_string(seconds, true, line);
    line += std::string(1, '.');
    std::string decimal = "0";
    if (timestring.size() > 16)
        {
            decimal = std::string(timestring, 16, 1);
        }
    line += decimal;

    return line;
}


void add_obs_sys_obs_type(std::fstream& out,
    char sys_char,
    int numberTypesObservations,
    const std::map<std::string, std::string>& observationType,
    const std::vector<std::string>& obsCodes)
{
    std::vector<std::string> observation_descriptors;
    observation_descriptors.reserve(obsCodes.size() * 4);
    for (const auto& obsCode : obsCodes)
        {
            observation_descriptors.push_back(observationType.at("PSEUDORANGE") + obsCode);
            observation_descriptors.push_back(observationType.at("CARRIER_PHASE") + obsCode);
            observation_descriptors.push_back(observationType.at("DOPPLER") + obsCode);
            observation_descriptors.push_back(observationType.at("SIGNAL_STRENGTH") + obsCode);
        }

    size_t descriptor_index = 0;
    bool first_line = true;
    do
        {
            std::string line;
            if (first_line)
                {
                    line += sys_char;
                    line += std::string(2, ' ');
                    line += rightJustify(std::to_string(numberTypesObservations), 3);
                }
            else
                {
                    line += std::string(6, ' ');
                }

            const size_t descriptors_on_line = std::min<size_t>(13, observation_descriptors.size() - descriptor_index);
            for (size_t i = 0; i < descriptors_on_line; ++i)
                {
                    line += std::string(1, ' ');
                    line += observation_descriptors[descriptor_index++];
                }

            line += std::string(60 - line.size(), ' ');
            line += leftJustify("SYS / # / OBS TYPES", 20);
            lengthCheck(line);
            out << line << '\n';
            first_line = false;
        }
    while (descriptor_index < observation_descriptors.size());
}


void add_wavelength(std::fstream& out)
{
    // put here real data!
    std::string line;
    line += rightJustify("1", 6);
    line += rightJustify("1", 6);
    line += std::string(48, ' ');
    line += leftJustify("WAVELENGTH FACT L1/2", 20);
    lengthCheck(line);
    out << line << '\n';
}


void add_obs_sys_obs_type_v2(std::fstream& out,
    const std::string& codeKey,
    const std::map<std::string, std::string>& observationType,
    const std::map<std::string, std::string>& observationCode)
{
    std::string line;
    std::stringstream strm;
    strm << 4;
    line += rightJustify(strm.str(), 6);
    // per type of observation
    line += rightJustify(observationType.at("PSEUDORANGE_CA_v2"), 5);
    line += observationCode.at(codeKey);
    line += rightJustify(observationType.at("CARRIER_PHASE_CA_v2"), 5);
    line += observationCode.at(codeKey);
    line += rightJustify(observationType.at("DOPPLER_v2"), 5);
    line += observationCode.at(codeKey);
    line += rightJustify(observationType.at("SIGNAL_STRENGTH_v2"), 5);
    line += observationCode.at(codeKey);
    line += std::string(60 - line.size(), ' ');
    line += leftJustify("# / TYPES OF OBSERV", 20);
    lengthCheck(line);
    out << line << '\n';
}


void add_obs_glonass_slot_freq(std::fstream& out)
{
    // List of slot / frequency channel pairs known to the receiver, taken from
    // the GLONASS_PRN table (slot 0 is reserved for test purposes)
    std::vector<std::pair<uint32_t, int32_t>> slots;
    for (const auto& slot_freq : GLONASS_PRN)
        {
            if (slot_freq.first != 0)
                {
                    slots.emplace_back(slot_freq);
                }
        }

    std::string line;
    line += rightJustify(std::to_string(slots.size()), 3);  // Number of satellites in list
    size_t sats_in_line = 0;
    for (const auto& slot_freq : slots)
        {
            if (sats_in_line == 8)
                {
                    // Continuation lines hold up to eight satellites each
                    line += std::string(60 - line.size(), ' ');
                    line += leftJustify("GLONASS SLOT / FRQ #", 20);
                    lengthCheck(line);
                    out << line << '\n';
                    line = std::string(3, ' ');
                    sats_in_line = 0;
                }
            line += std::string(1, ' ');
            line += satelliteSystem.at("GLONASS");
            if (slot_freq.first < 10)
                {
                    line += std::string("0");
                }
            line += std::to_string(slot_freq.first);                    // Slot Number
            line += rightJustify(std::to_string(slot_freq.second), 3);  // Frequency Number
            sats_in_line++;
        }
    line += std::string(60 - line.size(), ' ');
    line += leftJustify("GLONASS SLOT / FRQ #", 20);
    lengthCheck(line);
    out << line << '\n';
}


void add_obs_glonass_code_phase_bias(std::fstream& out,
    const std::map<std::string, std::string>& observationType,
    const std::map<std::string, std::string>& observationCode)
{
    // No GLONASS Phase bias correction used to align code and phase observations.
    std::string line;
    line += std::string(1, ' ');
    line += observationType.at("PSEUDORANGE");
    line += observationCode.at("GLONASS_G1_CA");
    line += std::string(1, ' ');
    line += rightJustify(asString(0.0, 3), 8);
    line += std::string(1, ' ');
    line += observationType.at("PSEUDORANGE");
    line += observationCode.at("GLONASS_G1_P");
    line += std::string(1, ' ');
    line += rightJustify(asString(0.0, 3), 8);
    line += std::string(1, ' ');
    line += observationType.at("PSEUDORANGE");
    line += observationCode.at("GLONASS_G2_CA");
    line += std::string(1, ' ');
    line += rightJustify(asString(0.0, 3), 8);
    line += std::string(1, ' ');
    line += observationType.at("PSEUDORANGE");
    line += observationCode.at("GLONASS_G2_P");
    line += std::string(1, ' ');
    line += rightJustify(asString(0.0, 3), 8);
    line += std::string(60 - line.size(), ' ');
    line += leftJustify("GLONASS COD/PHS/BIS", 20);
    lengthCheck(line);
    out << line << '\n';
}


void add_obs_epoch_record(std::fstream& out, const boost::posix_time::ptime& system_time, double seconds, int version, const Constellation_Observables_Map& constel_observables, double receiver_clock_offset_s)
{
    std::string line = get_obs_epoch_record_lines(system_time, seconds, version);

    int32_t number_satellites = 0;

    for (const auto& it : constel_observables)
        {
            number_satellites += it.second.size();
        }

    line += rightJustify(std::to_string(number_satellites), 3);

    // Receiver clock offset (optional): F12.9 in RINEX 2.11, F15.12 in RINEX
    // 3.02 and 4.02. Left blank if it is not available or does not fit
    const std::string::size_type offset_width = (version == 2) ? 12 : 15;
    std::string offset;
    if (std::isfinite(receiver_clock_offset_s))
        {
            offset = asString(receiver_clock_offset_s, (version == 2) ? 9 : 12);
            if (offset.size() > offset_width)
                {
                    offset.clear();
                }
        }

    if (version == 2)
        {
            // List of satellites, 12(A1,I2) per line, with the receiver clock
            // offset closing the first line. Continuation lines: 32X,12(A1,I2)
            std::vector<std::string> lines;
            int32_t satellites_in_line = 0;
            for (const auto& it : constel_observables)
                {
                    for (const auto& observables_iter : it.second)
                        {
                            if (satellites_in_line == 12)
                                {
                                    lines.push_back(std::move(line));
                                    line = std::string(32, ' ');
                                    satellites_in_line = 0;
                                }
                            line += it.first;
                            if (static_cast<int32_t>(observables_iter.first) < 10)
                                {
                                    line += std::string(1, '0');
                                }
                            line += std::to_string(static_cast<int32_t>(observables_iter.first));
                            satellites_in_line++;
                        }
                }
            lines.push_back(std::move(line));
            if (!offset.empty())
                {
                    lines.front().resize(68, ' ');
                    lines.front() += rightJustify(offset, offset_width);
                }
            for (auto& epoch_line : lines)
                {
                    epoch_line.resize(80, ' ');
                    out << epoch_line << '\n';
                }
            return;
        }

    if (!offset.empty())
        {
            line += std::string(6, ' ');
            line += rightJustify(offset, offset_width);
        }

    line += std::string(80 - line.size(), ' ');
    lengthCheck(line);
    out << line << '\n';
}


struct NavHeaderInfo
{
    std::string prefix;
    std::string suffix;
    std::string new_line;

    NavHeaderInfo() = default;

    NavHeaderInfo(std::string p, std::string s, std::string nl)
        : prefix(std::move(p)), suffix(std::move(s)), new_line(std::move(nl))
    {
    }
};


void update_nav_header_from_info(std::fstream& out, const std::string& filename, const std::vector<NavHeaderInfo>& infos)
{
    std::vector<std::string> data;
    std::vector<bool> info_updated(infos.size(), false);

    out.flush();
    out.clear();
    out.seekg(0);
    data.clear();

    bool no_more_finds = false;
    std::string line_str;

    while (std::getline(out, line_str))
        {
            if (!no_more_finds)
                {
                    bool updated = false;

                    for (std::size_t i = 0; i < infos.size(); ++i)
                        {
                            const auto& info = infos[i];
                            if ((info.prefix.empty() || line_str.find(info.prefix, 0) != std::string::npos) &&
                                (info.suffix.empty() || line_str.find(info.suffix, 59) != std::string::npos))
                                {
                                    data.push_back(info.new_line);
                                    info_updated[i] = true;
                                    updated = true;
                                    break;
                                }
                        }

                    if (!updated)
                        {
                            data.push_back(line_str);

                            if (line_str.find("END OF HEADER", 59) != std::string::npos)
                                {
                                    data.pop_back();
                                    for (std::size_t i = 0; i < infos.size(); ++i)
                                        {
                                            if (!info_updated[i])
                                                {
                                                    data.push_back(infos[i].new_line);
                                                }
                                        }
                                    data.push_back(line_str);
                                    no_more_finds = true;
                                }
                        }
                }
            else
                {
                    data.push_back(line_str);
                }
        }

    override_stream_with_new_data(out, filename, data);
}


int get_version(const Signal_Enabled_Flags& flags, int version)
{
    if (version != 4 && flags.check_any_enabled(BDS_B1C, BDS_B2A))
        {
            std::cout << "WARNING: Changing RINEX version to 4.02 because RINEX 2.11/3.02 do not define BeiDou B1C/B2a observation codes.\n";
            return 4;
        }

    // GPS L1C carries CNAV-2, whose ephemeris records only exist from RINEX 4 on
    const bool gps_requires_cnav = flags.check_any_enabled(GPS_2S, GPS_L5, GPS_L1C) && !flags.check_any_enabled(GPS_1C);
    const bool qzss_requires_cnav = flags.check_any_enabled(QZS_J5) && !flags.check_any_enabled(QZS_J1);
    if ((version == 2 || version == 3) && (gps_requires_cnav || qzss_requires_cnav))
        {
            std::cout << "WARNING: Changing RINEX version to 4.02 because RINEX 2/3 navigation files cannot represent the required GPS CNAV/CNAV-2 or QZSS CNAV data.\n";
            return 4;
        }

    if (version == 2)
        {
            if (flags.check_only_enabled(GPS_1C) ||
                flags.check_only_enabled(GLO_1G) ||
                flags.check_only_enabled(GPS_1C, GLO_1G))
                {
                    return 2;
                }

            std::cout << "Changing RINEX version to 3.02, because version 2.11 is incompatible with signal selection.\n";
        }

    if (version == 4)
        {
            return 4;
        }

    return 3;  // Only support versions 2.11, 3.02 and 4.02
}

}  // namespace


Rinex_Printer::Rinex_Printer(uint32_t signal_enabled_flags,
    int version,
    const std::string& base_path,
    const std::string& base_name,
    int32_t ref_gps_week) : Rinex_Printer(signal_enabled_flags, base_name, getAndCreateBaseRinexPath(base_path), version, ref_gps_week)
{
}


Rinex_Printer::Rinex_Printer(uint32_t signal_enabled_flags,
    const std::string& base_name,
    const std::string& base_rinex_path,
    int version,
    int32_t ref_gps_week) : observationType(getObservationTypes()),
                            observationCode(getObservationCodes()),
                            d_flags(signal_enabled_flags),
                            d_version(get_version(d_flags, version)),
                            d_stringVersion(d_version == 2 ? "2.11" : (d_version == 4 ? "4.02" : "3.02")),  // Only versions 2.11, 3.02 and 4.02
                            d_data_component_signals(0xFFFFFFFFU),
                            d_pilot_component_signals(0xFFFFFFFFU),
                            d_ref_gps_week(ref_gps_week),
                            navfilename(getNavFilePath(d_flags, d_version, base_name, base_rinex_path)),
                            obsfilename(getFilePath("RINEX_FILE_TYPE_OBS", base_name, base_rinex_path)),
                            navGlofilename(getFilePath("RINEX_FILE_TYPE_GLO_NAV", base_name, base_rinex_path)),
                            output_navfilename({navfilename}),
                            d_rinex_header_updated(false),
                            d_rinex_header_gps_updated(!d_flags.has_gps),
                            d_rinex_header_galileo_updated(!d_flags.has_galileo),
                            d_rinex_header_glonass_updated(!d_flags.has_glonass),
                            // Klobuchar comes from DNAV only; B1C-only configs get BDGIM,
                            // which has no RINEX 3 header representation.
                            d_rinex_header_beidou_iono_updated(!d_flags.check_any_enabled(BDS_B1, BDS_B3)),
                            d_rinex_header_beidou_time_updated(!d_flags.has_beidou),
                            d_rinex_header_written(false),
                            d_first_obs_time_pending(false)
{
    std::map<std::string, std::fstream&> fileMap = {
        {navfilename, navFile},
        {obsfilename, obsFile}};

    if (d_version == 2 && navfilename != navGlofilename)
        {
            fileMap.emplace(navGlofilename, navGloFile);
        }

    bool all_open = true;

    for (const auto& it : fileMap)
        {
            it.second.open(it.first, std::ios::out | std::ios::in | std::ios::trunc);
            all_open = all_open && it.second.is_open();
        }

    if (!all_open)
        {
            std::cout << "RINEX files cannot be saved. Wrong permissions?\n";
        }
}


Rinex_Printer::~Rinex_Printer() noexcept
{
    DLOG(INFO) << "RINEX printer destructor called.";

    const auto close_and_remove_if_empty = [](const std::string& filename, std::fstream& file) noexcept {
        std::fstream::pos_type pos = -1;
        try
            {
                pos = file.tellp();
                file.close();
            }
        catch (const std::exception& e)
            {
                std::cerr << e.what() << '\n';
            }
        catch (...)
            {
                LOG(INFO) << "Unknown exception closing temporary RINEX file";
            }

        if (pos != 0)
            {
                return;
            }

        try
            {
                errorlib::error_code ec;
                if (!fs::remove(fs::path(filename), ec))
                    {
                        LOG(INFO) << "Error deleting temporary file";
                    }
            }
        catch (const std::exception& e)
            {
                LOG(INFO) << "Exception deleting temporary RINEX file: " << e.what();
            }
        catch (...)
            {
                LOG(INFO) << "Unknown exception deleting temporary RINEX file";
            }
    };

    close_and_remove_if_empty(navfilename, navFile);
    close_and_remove_if_empty(obsfilename, obsFile);
    if (d_version == 2 && navfilename != navGlofilename)
        {
            close_and_remove_if_empty(navGlofilename, navGloFile);
        }
}


void Rinex_Printer::set_tracked_components(uint32_t data_signals, uint32_t pilot_signals)
{
    d_data_component_signals = data_signals;
    d_pilot_component_signals = pilot_signals;
}


void Rinex_Printer::add_measured_components(const std::map<int, Gnss_Synchro>& gnss_observables_map)
{
    // The header declares the components that the channels are set to track.
    // The measurements at hand have the last word, should they differ.
    static const auto signal_flags = string_to_signal_flag_map();
    for (const auto& observable : gnss_observables_map)
        {
            const auto& synchro = observable.second;
            const auto signal = signal_flags.find(std::string(synchro.Signal, 2));
            if (signal == signal_flags.end())
                {
                    continue;
                }
            uint32_t* component_signals = nullptr;
            if (synchro.tracking_component == Gnss_Synchro::TrackingComponent::Data)
                {
                    component_signals = &d_data_component_signals;
                }
            else if (synchro.tracking_component == Gnss_Synchro::TrackingComponent::Pilot)
                {
                    component_signals = &d_pilot_component_signals;
                }
            const bool any_known = ((d_data_component_signals | d_pilot_component_signals) & signal->second) != 0U;
            if (component_signals != nullptr && any_known && (*component_signals & signal->second) == 0U)
                {
                    *component_signals |= signal->second;
                    LOG(WARNING) << "RINEX: adding the " << synchro.System << " " << synchro.observation_code()
                                 << " observation types found in the measurements, which the tracking configuration did not announce";
                }
        }
}


void Rinex_Printer::print_rinex_annotation(const Rtklib_Solver* pvt_solver,
    const std::map<int, Gnss_Synchro>& gnss_observables_map,
    double rx_time,
    bool flag_write_RINEX_obs_output,
    double receiver_clock_offset_s,
    bool receiver_clock_offset_applied)
{
    const auto galileo_ephemeris_iter = pvt_solver->galileo_ephemeris_map.cbegin();
    const auto gps_ephemeris_iter = pvt_solver->gps_ephemeris_map.cbegin();
    const auto gps_cnav_ephemeris_iter = pvt_solver->gps_cnav_ephemeris_map.cbegin();
    const auto gps_cnav2_ephemeris_iter = pvt_solver->gps_cnav2_ephemeris_map.cbegin();
    const auto glonass_gnav_ephemeris_iter = pvt_solver->glonass_gnav_ephemeris_map.cbegin();
    const auto beidou_dnav_ephemeris_iter = pvt_solver->beidou_dnav_ephemeris_map.cbegin();
    const auto beidou_cnav1_ephemeris_iter = pvt_solver->beidou_cnav1_ephemeris_map.cbegin();
    const auto beidou_cnav2_ephemeris_iter = pvt_solver->beidou_cnav2_ephemeris_map.cbegin();

    const bool has_gps_lnav_eph = !pvt_solver->gps_ephemeris_map.empty();
    const bool has_gps_cnav_eph = !pvt_solver->gps_cnav_ephemeris_map.empty();
    const bool has_gps_cnav2_eph = !pvt_solver->gps_cnav2_ephemeris_map.empty();
    const bool has_galileo_eph = !pvt_solver->galileo_ephemeris_map.empty();
    const bool has_glonass_eph = !pvt_solver->glonass_gnav_ephemeris_map.empty();
    const bool has_beidou_dnav_eph = !pvt_solver->beidou_dnav_ephemeris_map.empty();
    const bool has_beidou_cnav1_eph = !pvt_solver->beidou_cnav1_ephemeris_map.empty();
    const bool has_beidou_cnav2_eph = !pvt_solver->beidou_cnav2_ephemeris_map.empty();

    // We require at least one ephemeris for an active signal of a constellation
    // Note: this is currently required because ephemeris are used when creating the headers,
    //       but we already have code to update the headers later, so this should not be needed,
    //       we should instead write blank statements in the header and update them when we receive
    //       the ephemeris of the different constellations
    if (d_flags.check_any_enabled(GPS_1C, QZS_J1) && !has_gps_lnav_eph)
        {
            return;
        }
    if (d_flags.check_any_enabled(GPS_2S, GPS_L5, QZS_J5) && !has_gps_cnav_eph)
        {
            return;
        }
    if (d_flags.check_any_enabled(GPS_L1C) && !has_gps_cnav2_eph)
        {
            return;
        }
    if (galileo_ephemeris_expected(d_flags) && !has_galileo_eph)
        {
            return;
        }
    if (d_flags.has_glonass && !has_glonass_eph)
        {
            return;
        }
    if (d_flags.has_beidou && !has_beidou_dnav_eph && !has_beidou_cnav1_eph && !has_beidou_cnav2_eph)
        {
            return;
        }

    double seconds{};
    boost::posix_time::ptime system_time;
    std::string system_time_str;

    // Order is important, it defines which time is used with multiple constellations
    if (d_flags.check_any_enabled(GPS_1C))
        {
            system_time = Rinex_Printer::compute_GPS_time(gps_ephemeris_iter->second, rx_time);
            seconds = fmod(rx_time, 60);
            system_time_str = "GPS";
        }
    else if (d_flags.has_gps)
        {
            if (d_flags.check_any_enabled(GPS_2S, GPS_L5))
                {
                    system_time = Rinex_Printer::compute_GPS_time(gps_cnav_ephemeris_iter->second, rx_time);
                }
            else if (d_flags.check_any_enabled(GPS_L1C))
                {
                    system_time = Rinex_Printer::compute_GPS_time(gps_cnav2_ephemeris_iter->second, rx_time);
                }
            seconds = fmod(rx_time, 60);
            system_time_str = "GPS";
        }
    else if (has_galileo_eph && (galileo_ephemeris_expected(d_flags) || d_flags.only_galileo))
        {
            // With E6 as the only Galileo signal, Galileo time is used only if
            // no other constellation can give the time
            system_time = Rinex_Printer::compute_Galileo_time(galileo_ephemeris_iter->second, rx_time);
            seconds = fmod(rx_time, 60);
            system_time_str = "GAL";
        }
    else if (d_flags.has_glonass)
        {
            double int_sec = 0;
            system_time = Rinex_Printer::compute_UTC_time(glonass_gnav_ephemeris_iter->second, rx_time);
            seconds = modf(rx_time, &int_sec) + system_time.time_of_day().seconds();
            system_time_str = "GLO";
        }
    else if (d_flags.has_beidou)
        {
            // Observables carry GPST seconds of week; broadcast WN/tow are in BDT.
            const double bdt_tow = gpst_tow_to_bdt_tow(rx_time);
            if (has_beidou_cnav1_eph)
                {
                    system_time = beidou_observation_epoch(beidou_cnav1_ephemeris_iter->second, bdt_tow);
                }
            else if (has_beidou_cnav2_eph)
                {
                    system_time = beidou_observation_epoch(beidou_cnav2_ephemeris_iter->second, bdt_tow);
                }
            else
                {
                    system_time = beidou_observation_epoch(beidou_dnav_ephemeris_iter->second, bdt_tow);
                }
            seconds = std::fmod(bdt_tow, 60.0);
            system_time_str = "BDT";
        }
    else if (d_flags.has_qzss)
        {
            if (d_flags.check_any_enabled(QZS_J1))
                {
                    system_time = Rinex_Printer::compute_GPS_time(gps_ephemeris_iter->second, rx_time);
                }
            else if (d_flags.check_any_enabled(QZS_J5))
                {
                    system_time = Rinex_Printer::compute_GPS_time(gps_cnav_ephemeris_iter->second, rx_time);
                }
            seconds = fmod(rx_time, 60);
            system_time_str = "QZS";
        }

    if (system_time.is_not_a_date_time())
        {
            return;
        }

    // the week of the PVT solution: the first ephemeris of a map can be an old one
    if (pvt_solver->pvt_sol.time.time != 0)
        {
            const boost::posix_time::ptime solution_time = boost::posix_time::from_time_t(pvt_solver->pvt_sol.time.time);
            const auto weeks = std::lround(static_cast<double>((system_time - solution_time).total_seconds()) / 604800.0);
            system_time -= boost::posix_time::hours(168 * weeks);
        }

    // Continuous week number used to expand the truncated week numbers of the
    // Galileo UTC and GGTO parameters
    const int32_t galileo_ref_week = has_galileo_eph ? galileo_continuous_week(galileo_ephemeris_iter->second.WN) : continuous_gps_week(system_time);

    if (!d_rinex_header_written)  // & we have utc data in nav message!
        {
            std::vector<std::string> iono_lines;
            std::vector<std::string> time_corr_lines;
            std::string leap_second_line;

            // From RINEX 4 on, the ionospheric and time system corrections are no
            // longer header lines: they are logged as ION and STO data records once
            // the corresponding data are received (see log_rinex_nav_v4_aux_records)
            if (d_flags.check_any_enabled(GPS_1C))
                {
                    if (d_version == 2)
                        {
                            if (pvt_solver->gps_iono.valid)
                                {
                                    iono_lines.emplace_back(get_gps_iono_alpha_line_v2(pvt_solver->gps_iono));
                                    iono_lines.emplace_back(get_gps_iono_beta_line_v2(pvt_solver->gps_iono));
                                }
                            if (pvt_solver->gps_utc_model.valid)
                                {
                                    time_corr_lines.emplace_back(get_delta_utc_line_v2(pvt_solver->gps_utc_model, gps_ephemeris_iter->second, d_ref_gps_week));
                                    leap_second_line = get_leap_second_line_v2(pvt_solver->gps_utc_model);
                                }
                        }
                    else
                        {
                            if (d_version == 3 && pvt_solver->gps_iono.valid)
                                {
                                    iono_lines.emplace_back(get_gps_iono_alpha_line(pvt_solver->gps_iono));
                                    iono_lines.emplace_back(get_gps_iono_beta_line(pvt_solver->gps_iono));
                                }
                            if (d_version == 3 && pvt_solver->gps_utc_model.valid)
                                {
                                    time_corr_lines.emplace_back(get_gps_time_corr_line(pvt_solver->gps_utc_model, gps_ephemeris_iter->second, d_ref_gps_week));
                                }
                            if (pvt_solver->gps_utc_model.valid)
                                {
                                    leap_second_line = get_leap_second_line(pvt_solver->gps_utc_model, gps_ephemeris_iter->second, d_ref_gps_week);
                                }
                        }
                }
            else if (d_flags.check_any_enabled(GPS_2S, GPS_L5, GPS_L1C))
                {
                    // CNAV and CNAV-2 ionospheric and UTC parameters share storage
                    if (d_version == 3 && pvt_solver->gps_cnav_iono.valid)
                        {
                            iono_lines.emplace_back(get_gps_iono_alpha_line(pvt_solver->gps_cnav_iono));
                            iono_lines.emplace_back(get_gps_iono_beta_line(pvt_solver->gps_cnav_iono));
                        }
                    if (d_version == 3 && pvt_solver->gps_cnav_utc_model.valid)
                        {
                            time_corr_lines.emplace_back(get_gps_time_corr_line(pvt_solver->gps_cnav_utc_model));
                        }
                    if (pvt_solver->gps_cnav_utc_model.valid)
                        {
                            leap_second_line = get_leap_second_line(pvt_solver->gps_cnav_utc_model);
                        }
                }

            if (d_flags.has_galileo)
                {
                    if (d_version == 3 && pvt_solver->galileo_iono.valid)
                        {
                            iono_lines.emplace_back(get_galileo_iono_alpha_line(pvt_solver->galileo_iono));
                        }
                    if (d_version == 3 && pvt_solver->galileo_utc_model.flag_utc_model)
                        {
                            time_corr_lines.emplace_back(get_galileo_time_corr_line(pvt_solver->galileo_utc_model, galileo_ref_week));
                            if (pvt_solver->galileo_utc_model.flag_GGTO)
                                {
                                    time_corr_lines.emplace_back(get_gps_to_galileo_time_corr_line(pvt_solver->galileo_utc_model, galileo_ref_week));
                                }
                        }

                    if (system_time_str == "GAL" && pvt_solver->galileo_utc_model.flag_utc_model)
                        {
                            leap_second_line = get_leap_second_line(pvt_solver->galileo_utc_model, galileo_ref_week);
                        }
                }
            if (d_flags.has_glonass)
                {
                    if (d_version == 2)
                        {
                            std::vector<std::string> glonass_time_corr_lines;
                            if (pvt_solver->glonass_gnav_utc_model.valid)
                                {
                                    glonass_time_corr_lines.emplace_back(get_glonass_time_corr_line_v2(pvt_solver->glonass_gnav_utc_model, glonass_gnav_ephemeris_iter->second));
                                }

                            if (navfilename != navGlofilename)
                                {
                                    // GPS + GLONASS: the GLONASS navigation data go to a file
                                    // of their own, which needs its header whether or not the
                                    // system time correction has been received
                                    rinex_nav_header(navGloFile, {}, glonass_time_corr_lines, {});
                                    output_navfilename.push_back(navGlofilename);
                                }
                            else
                                {
                                    time_corr_lines.insert(time_corr_lines.end(), glonass_time_corr_lines.cbegin(), glonass_time_corr_lines.cend());
                                }
                        }
                    else if (d_version == 3 && pvt_solver->glonass_gnav_utc_model.valid)
                        {
                            time_corr_lines.emplace_back(get_glonass_time_corr_line(pvt_solver->glonass_gnav_utc_model));
                            time_corr_lines.emplace_back(get_glonass_to_gps_time_corr_line(pvt_solver->glonass_gnav_utc_model));
                        }
                }
            if (d_flags.has_beidou)
                {
                    const auto& utc_model = pvt_solver->beidou_dnav_utc_model;
                    const auto& cnav1_utc_model = pvt_solver->beidou_cnav1_utc_model;
                    if (d_version == 3 && pvt_solver->beidou_dnav_iono.valid)
                        {
                            iono_lines.emplace_back(get_beidou_iono_alpha_line(pvt_solver->beidou_dnav_iono));
                            iono_lines.emplace_back(get_beidou_iono_beta_line(pvt_solver->beidou_dnav_iono));
                        }
                    // BDGIM (B1C-only) has no RINEX 3 header representation.
                    if (d_version == 3 && utc_model.valid)
                        {
                            time_corr_lines.emplace_back(get_beidou_time_corr_line(utc_model));
                        }
                    else if (d_version == 3 && cnav1_utc_model.valid)
                        {
                            time_corr_lines.emplace_back(get_beidou_time_corr_line(cnav1_utc_model));
                        }

                    if (system_time_str == "BDT" && utc_model.valid)
                        {
                            leap_second_line = get_leap_second_line(utc_model, beidou_dnav_ephemeris_iter->second);
                        }
                    else if (system_time_str == "BDT" && cnav1_utc_model.valid)
                        {
                            leap_second_line = get_leap_second_line(cnav1_utc_model);
                        }
                }

            add_measured_components(gnss_observables_map);
            d_first_obs_time_pending = !flag_write_RINEX_obs_output;
            rinex_obs_header(obsFile, system_time_str, d_first_obs_time_pending ? boost::posix_time::ptime() : system_time, seconds, receiver_clock_offset_applied);
            rinex_nav_header(navFile, iono_lines, time_corr_lines, leap_second_line);

            if (has_gps_lnav_eph)
                {
                    log_rinex_nav_gps_nav(pvt_solver->gps_ephemeris_map);
                }
            if (has_gps_cnav_eph && d_version == 4)
                {
                    log_rinex_nav_gps_cnav(pvt_solver->gps_cnav_ephemeris_map);
                }
            if (has_gps_cnav2_eph && d_version == 4)
                {
                    log_rinex_nav_gps_cnav2(pvt_solver->gps_cnav2_ephemeris_map);
                }

            if (has_galileo_eph)
                {
                    if (pvt_solver->galileo_ephemeris_store.empty())
                        {
                            log_rinex_nav_gal_nav(pvt_solver->galileo_ephemeris_map);
                        }
                    else
                        {
                            log_rinex_nav_gal_nav(pvt_solver->galileo_ephemeris_store.inav());
                            log_rinex_nav_gal_nav(pvt_solver->galileo_ephemeris_store.fnav());
                        }
                }
            if (has_glonass_eph)
                {
                    log_rinex_nav_glo_gnav(pvt_solver->glonass_gnav_ephemeris_map);
                }
            if (has_beidou_dnav_eph)
                {
                    log_rinex_nav_bds_dnav(pvt_solver->beidou_dnav_ephemeris_map);
                }
            if (has_beidou_cnav1_eph)
                {
                    log_rinex_nav_bds_cnav1(pvt_solver->beidou_cnav1_ephemeris_map, pvt_solver->beidou_cnav1_page_data_map);
                }
            if (has_beidou_cnav2_eph)
                {
                    log_rinex_nav_bds_cnav2(pvt_solver->beidou_cnav2_ephemeris_map);
                }

            d_rinex_header_written = true;
        }

    if (d_rinex_header_written && flag_write_RINEX_obs_output)  // The header is already written, we can now log the navigation message data
        {
            if (d_first_obs_time_pending)
                {
                    update_obs_header(obsFile, get_time_of_first_obs_line(system_time_str, system_time, seconds), "TIME OF FIRST OBS");
                    d_first_obs_time_pending = false;
                }
            const auto schema = get_observation_schema(d_flags, d_version, d_data_component_signals, d_pilot_component_signals);
            const auto constel_observables = get_constellation_observables_map(schema, gnss_observables_map, d_version, d_undeclared_codes_reported);
            add_obs_epoch_record(obsFile, system_time, seconds, d_version, constel_observables, receiver_clock_offset_s);
            add_constellation_obs_sat_record_lines(obsFile, d_flags, constel_observables, d_version);

            if (!d_rinex_header_updated && d_version != 4)
                {
                    std::string leap_second_line;
                    std::vector<NavHeaderInfo> nav_header_info;

                    if (!d_rinex_header_gps_updated)
                        {
                            if (d_flags.check_any_enabled(GPS_1C) && pvt_solver->gps_utc_model.valid && pvt_solver->gps_iono.valid)
                                {
                                    if (d_version == 2)
                                        {
                                            nav_header_info.emplace_back("", "ION ALPHA", get_gps_iono_alpha_line_v2(pvt_solver->gps_iono));
                                            nav_header_info.emplace_back("", "ION BETA", get_gps_iono_beta_line_v2(pvt_solver->gps_iono));
                                            nav_header_info.emplace_back("", "DELTA-UTC", get_delta_utc_line_v2(pvt_solver->gps_utc_model, gps_ephemeris_iter->second, d_ref_gps_week));
                                            leap_second_line = get_leap_second_line_v2(pvt_solver->gps_utc_model);
                                        }
                                    else
                                        {
                                            nav_header_info.emplace_back("GPSA", "IONOSPHERIC CORR", get_gps_iono_alpha_line(pvt_solver->gps_iono));
                                            nav_header_info.emplace_back("GPSB", "IONOSPHERIC CORR", get_gps_iono_beta_line(pvt_solver->gps_iono));
                                            nav_header_info.emplace_back("GPUT", "TIME SYSTEM CORR", get_gps_time_corr_line(pvt_solver->gps_utc_model, gps_ephemeris_iter->second, d_ref_gps_week));
                                            leap_second_line = get_leap_second_line(pvt_solver->gps_utc_model, gps_ephemeris_iter->second, d_ref_gps_week);
                                        }
                                    d_rinex_header_gps_updated = true;
                                }
                            else if (d_flags.check_any_enabled(GPS_2S, GPS_L5, GPS_L1C) && pvt_solver->gps_cnav_utc_model.valid && pvt_solver->gps_cnav_iono.valid)
                                {
                                    nav_header_info.emplace_back("GPSA", "IONOSPHERIC CORR", get_gps_iono_alpha_line(pvt_solver->gps_cnav_iono));
                                    nav_header_info.emplace_back("GPSB", "IONOSPHERIC CORR", get_gps_iono_beta_line(pvt_solver->gps_cnav_iono));
                                    nav_header_info.emplace_back("GPUT", "TIME SYSTEM CORR", get_gps_time_corr_line(pvt_solver->gps_cnav_utc_model));
                                    leap_second_line = get_leap_second_line(pvt_solver->gps_cnav_utc_model);
                                    d_rinex_header_gps_updated = true;
                                }
                        }
                    if (!d_rinex_header_galileo_updated && pvt_solver->galileo_utc_model.flag_utc_model && pvt_solver->galileo_iono.valid)
                        {
                            nav_header_info.emplace_back("GAL", "IONOSPHERIC CORR", get_galileo_iono_alpha_line(pvt_solver->galileo_iono));
                            nav_header_info.emplace_back("GAUT", "TIME SYSTEM CORR", get_galileo_time_corr_line(pvt_solver->galileo_utc_model, galileo_ref_week));
                            if (pvt_solver->galileo_utc_model.flag_GGTO)
                                {
                                    nav_header_info.emplace_back("GPGA", "TIME SYSTEM CORR", get_gps_to_galileo_time_corr_line(pvt_solver->galileo_utc_model, galileo_ref_week));
                                }
                            d_rinex_header_galileo_updated = true;

                            if (system_time_str == "GAL")
                                {
                                    leap_second_line = get_leap_second_line(pvt_solver->galileo_utc_model, galileo_ref_week);
                                }
                        }
                    bool glonass_nav_file_updated = false;
                    if (!d_rinex_header_glonass_updated && pvt_solver->glonass_gnav_utc_model.valid)
                        {
                            if (d_version == 3)
                                {
                                    nav_header_info.emplace_back("GLUT", "TIME SYSTEM CORR", get_glonass_time_corr_line(pvt_solver->glonass_gnav_utc_model));
                                    nav_header_info.emplace_back("GLGP", "TIME SYSTEM CORR", get_glonass_to_gps_time_corr_line(pvt_solver->glonass_gnav_utc_model));
                                }
                            else
                                {
                                    const NavHeaderInfo info("", "CORR TO SYSTEM TIME", get_glonass_time_corr_line_v2(pvt_solver->glonass_gnav_utc_model, glonass_gnav_ephemeris_iter->second));
                                    if (navfilename != navGlofilename)
                                        {
                                            // GPS + GLONASS: the GLONASS navigation data are in a file of their own
                                            update_nav_header_from_info(navGloFile, navGlofilename, {info});
                                            glonass_nav_file_updated = true;
                                        }
                                    else
                                        {
                                            nav_header_info.push_back(info);
                                        }
                                }
                            d_rinex_header_glonass_updated = true;
                        }
                    if (!d_rinex_header_beidou_iono_updated && pvt_solver->beidou_dnav_iono.valid)
                        {
                            nav_header_info.emplace_back("BDSA", "IONOSPHERIC CORR", get_beidou_iono_alpha_line(pvt_solver->beidou_dnav_iono));
                            nav_header_info.emplace_back("BDSB", "IONOSPHERIC CORR", get_beidou_iono_beta_line(pvt_solver->beidou_dnav_iono));
                            d_rinex_header_beidou_iono_updated = true;
                        }
                    if (!d_rinex_header_beidou_time_updated && pvt_solver->beidou_dnav_utc_model.valid)
                        {
                            nav_header_info.emplace_back("BDUT", "TIME SYSTEM CORR", get_beidou_time_corr_line(pvt_solver->beidou_dnav_utc_model));
                            d_rinex_header_beidou_time_updated = true;

                            if (system_time_str == "BDT")
                                {
                                    leap_second_line = get_leap_second_line(pvt_solver->beidou_dnav_utc_model, beidou_dnav_ephemeris_iter->second);
                                }
                        }
                    else if (!d_rinex_header_beidou_time_updated && !d_flags.check_any_enabled(BDS_B1, BDS_B3) && pvt_solver->beidou_cnav1_utc_model.valid)
                        {
                            nav_header_info.emplace_back("BDUT", "TIME SYSTEM CORR", get_beidou_time_corr_line(pvt_solver->beidou_cnav1_utc_model));
                            d_rinex_header_beidou_time_updated = true;

                            if (system_time_str == "BDT")
                                {
                                    leap_second_line = get_leap_second_line(pvt_solver->beidou_cnav1_utc_model);
                                }
                        }

                    if (nav_header_info.empty() && !glonass_nav_file_updated)
                        {
                            return;
                        }

                    if (!nav_header_info.empty())
                        {
                            if (!leap_second_line.empty())
                                {
                                    update_obs_header(obsFile, leap_second_line, "LEAP SECONDS");
                                    nav_header_info.emplace_back("", "LEAP SECONDS", std::move(leap_second_line));
                                }

                            update_nav_header_from_info(navFile, navfilename, nav_header_info);
                        }
                    std::cout << "The RINEX Navigation file header has been updated with UTC and IONO info.\n";
                    d_rinex_header_updated = d_rinex_header_gps_updated && d_rinex_header_galileo_updated && d_rinex_header_glonass_updated &&
                                             d_rinex_header_beidou_iono_updated && d_rinex_header_beidou_time_updated;
                }
        }

    if (d_rinex_header_written && d_version == 4)
        {
            // RINEX 4 auxiliary navigation records are independent of whether
            // observation epochs are enabled and may be refreshed over time.
            log_rinex_nav_v4_aux_records(pvt_solver, rx_time, system_time_str);
        }
}


void Rinex_Printer::log_rinex_nav_v4_aux_records(const Rtklib_Solver* pvt_solver, double rx_time, const std::string& system_time_str)
{
    auto& out = navFile;
    bool records_written = false;
    std::string leap_second_line;
    const double tow = fmod(rx_time, 604800.0);
    // Transmission times of BeiDou records are given in BDT (RINEX 4.02, Section 6.11)
    const double bdt_tow = gpst_tow_to_bdt_tow(rx_time);

    if (d_flags.check_any_enabled(GPS_1C) && !pvt_solver->gps_ephemeris_map.empty())
        {
            const auto& eph = pvt_solver->gps_ephemeris_map.cbegin()->second;
            const auto& utc_model = pvt_solver->gps_utc_model;
            const auto& iono = pvt_solver->gps_iono;
            if (iono.valid)
                {
                    const std::string signature = make_record_signature(
                        iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3,
                        iono.beta0, iono.beta1, iono.beta2, iono.beta3);
                    if (signature != d_last_gps_lnav_iono_signature)
                        {
                            add_ion_klobuchar_record(out, satelliteSystem.at("GPS"), "LNAV", Rinex_Printer::compute_GPS_time(eph, rx_time),
                                iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3,
                                iono.beta0, iono.beta1, iono.beta2, iono.beta3);
                            d_last_gps_lnav_iono_signature = signature;
                            records_written = true;
                        }
                }
            if (utc_model.valid)
                {
                    const std::string signature = make_record_signature(utc_model.A0, utc_model.A1, utc_model.A2, utc_model.tot, utc_model.WN_T);
                    if (signature != d_last_gps_lnav_sto_signature)
                        {
                            const int32_t wn_t = expand_lnav_utc_week(utc_model.WN_T, eph.WN, d_ref_gps_week);
                            add_sto_record(out, satelliteSystem.at("GPS"), "LNAV", gps_time_to_ptime(wn_t, utc_model.tot),
                                "GPUT", "UTC(USNO)", tow, utc_model.A0, utc_model.A1, utc_model.A2);
                            d_last_gps_lnav_sto_signature = signature;
                            records_written = true;
                        }
                    if (system_time_str == "GPS")
                        {
                            leap_second_line = get_leap_second_line(utc_model, eph, d_ref_gps_week);
                        }
                }
        }
    if (d_flags.check_any_enabled(GPS_2S, GPS_L5, GPS_L1C) && (!pvt_solver->gps_cnav_ephemeris_map.empty() || !pvt_solver->gps_cnav2_ephemeris_map.empty()))
        {
            // CNAV and CNAV-2 share the EOP, ION and STO parameters (CNVX records)
            const Gps_CNAV_Ephemeris& eph = pvt_solver->gps_cnav_ephemeris_map.empty() ? pvt_solver->gps_cnav2_ephemeris_map.cbegin()->second : pvt_solver->gps_cnav_ephemeris_map.cbegin()->second;
            const auto& utc_model = pvt_solver->gps_cnav_utc_model;
            const auto& eop = pvt_solver->gps_cnav_eop;
            const auto& iono = pvt_solver->gps_cnav_iono;
            const Gps_CNAV_Ephemeris* eop_eph = nullptr;
            const auto eop_eph_iter = pvt_solver->gps_cnav_ephemeris_map.find(static_cast<int32_t>(eop.PRN));
            const auto eop_eph2_iter = pvt_solver->gps_cnav2_ephemeris_map.find(static_cast<int32_t>(eop.PRN));
            if (eop_eph_iter != pvt_solver->gps_cnav_ephemeris_map.cend())
                {
                    eop_eph = &eop_eph_iter->second;
                }
            else if (eop_eph2_iter != pvt_solver->gps_cnav2_ephemeris_map.cend())
                {
                    eop_eph = &eop_eph2_iter->second;
                }
            if (eop.valid && eop_eph != nullptr && is_gps_prn(eop.PRN))
                {
                    const int32_t ref_week = utc_model.valid && eop.t_eop == utc_model.tot ? utc_model.WN_T : eop_eph->WN;
                    const double t_tm = eop.tow + 604800.0 * static_cast<double>(eop_eph->WN - ref_week);
                    const std::string signature = make_record_signature(
                        eop.PRN, ref_week, eop.tow, eop.t_eop,
                        eop.pm_x, eop.pm_x_dot, eop.pm_y, eop.pm_y_dot,
                        eop.delta_ut1_gps, eop.delta_ut1_gps_dot);
                    if (signature != d_last_gps_cnav_eop_signature)
                        {
                            add_eop_record(out, satelliteSystem.at("GPS"), eop.PRN,
                                gps_time_to_ptime(ref_week, eop.t_eop), t_tm,
                                eop.pm_x, eop.pm_x_dot, eop.pm_y, eop.pm_y_dot,
                                eop.delta_ut1_gps, eop.delta_ut1_gps_dot);
                            d_last_gps_cnav_eop_signature = signature;
                            records_written = true;
                        }
                }
            if (iono.valid)
                {
                    const std::string signature = make_record_signature(
                        iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3,
                        iono.beta0, iono.beta1, iono.beta2, iono.beta3);
                    if (signature != d_last_gps_cnav_iono_signature)
                        {
                            add_ion_klobuchar_record(out, satelliteSystem.at("GPS"), "CNVX", Rinex_Printer::compute_GPS_time(eph, rx_time),
                                iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3,
                                iono.beta0, iono.beta1, iono.beta2, iono.beta3);
                            d_last_gps_cnav_iono_signature = signature;
                            records_written = true;
                        }
                }
            if (utc_model.valid)
                {
                    const std::string signature = make_record_signature(utc_model.A0, utc_model.A1, utc_model.A2, utc_model.tot, utc_model.WN_T);
                    if (signature != d_last_gps_cnav_sto_signature)
                        {
                            add_sto_record(out, satelliteSystem.at("GPS"), "CNVX", gps_time_to_ptime(utc_model.WN_T, utc_model.tot),
                                "GPUT", "UTC(USNO)", tow, utc_model.A0, utc_model.A1, utc_model.A2);
                            d_last_gps_cnav_sto_signature = signature;
                            records_written = true;
                        }
                    if (system_time_str == "GPS")
                        {
                            // Preferred over LNAV, which truncates the week of the leap second event
                            leap_second_line = get_leap_second_line(utc_model);
                        }
                }
        }
    if (d_flags.check_any_enabled(QZS_J1) && !pvt_solver->gps_ephemeris_map.empty())
        {
            const auto& eph = pvt_solver->gps_ephemeris_map.cbegin()->second;
            const auto& utc_model = pvt_solver->qzss_utc_model;
            const auto& iono = pvt_solver->qzss_iono;
            if (iono.valid)
                {
                    const std::string signature = make_record_signature(
                        iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3,
                        iono.beta0, iono.beta1, iono.beta2, iono.beta3);
                    if (signature != d_last_qzss_lnav_iono_signature)
                        {
                            add_ion_klobuchar_record(out, satelliteSystem.at("QZSS"), "LNAV", Rinex_Printer::compute_GPS_time(eph, rx_time),
                                iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3,
                                iono.beta0, iono.beta1, iono.beta2, iono.beta3);
                            d_last_qzss_lnav_iono_signature = signature;
                            records_written = true;
                        }
                }
            if (utc_model.valid)
                {
                    const std::string signature = make_record_signature(utc_model.A0, utc_model.A1, utc_model.A2, utc_model.tot, utc_model.WN_T);
                    if (signature != d_last_qzss_lnav_sto_signature)
                        {
                            const int32_t wn_t = expand_lnav_utc_week(utc_model.WN_T, eph.WN, d_ref_gps_week);
                            add_sto_record(out, satelliteSystem.at("QZSS"), "LNAV", gps_time_to_ptime(wn_t, utc_model.tot),
                                "QZUT", "UTC(NICT)", tow, utc_model.A0, utc_model.A1, utc_model.A2);
                            d_last_qzss_lnav_sto_signature = signature;
                            records_written = true;
                        }
                    if (system_time_str == "QZS")
                        {
                            leap_second_line = get_leap_second_line(utc_model, eph, d_ref_gps_week);
                        }
                }
        }
    if (d_flags.check_any_enabled(QZS_J5) && !pvt_solver->gps_cnav_ephemeris_map.empty())
        {
            const auto& eph = pvt_solver->gps_cnav_ephemeris_map.cbegin()->second;
            const auto& utc_model = pvt_solver->qzss_cnav_utc_model;
            const auto& eop = pvt_solver->qzss_cnav_eop;
            const auto& iono = pvt_solver->qzss_cnav_iono;
            const auto eop_eph_iter = pvt_solver->gps_cnav_ephemeris_map.find(static_cast<int32_t>(eop.PRN));
            if (eop.valid && eop_eph_iter != pvt_solver->gps_cnav_ephemeris_map.cend() && is_qzss_prn(eop.PRN))
                {
                    const auto& eop_eph = eop_eph_iter->second;
                    const int32_t ref_week = utc_model.valid && eop.t_eop == utc_model.tot ? utc_model.WN_T : eop_eph.WN;
                    const double t_tm = eop.tow + 604800.0 * static_cast<double>(eop_eph.WN - ref_week);
                    const std::string signature = make_record_signature(
                        eop.PRN, ref_week, eop.tow, eop.t_eop,
                        eop.pm_x, eop.pm_x_dot, eop.pm_y, eop.pm_y_dot,
                        eop.delta_ut1_gps, eop.delta_ut1_gps_dot);
                    if (signature != d_last_qzss_cnav_eop_signature)
                        {
                            add_eop_record(out, satelliteSystem.at("QZSS"), to_rinex_qzss_prn(eop.PRN),
                                gps_time_to_ptime(ref_week, eop.t_eop), t_tm,
                                eop.pm_x, eop.pm_x_dot, eop.pm_y, eop.pm_y_dot,
                                eop.delta_ut1_gps, eop.delta_ut1_gps_dot);
                            d_last_qzss_cnav_eop_signature = signature;
                            records_written = true;
                        }
                }
            if (iono.valid)
                {
                    const std::string signature = make_record_signature(
                        iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3,
                        iono.beta0, iono.beta1, iono.beta2, iono.beta3);
                    if (signature != d_last_qzss_cnav_iono_signature)
                        {
                            // QZSS CNAV Message Type 30 broadcasts the Wide Area
                            // coefficient set; the Japan-area MT61 set is not decoded.
                            add_ion_klobuchar_record(out, satelliteSystem.at("QZSS"), "CNVX", Rinex_Printer::compute_GPS_time(eph, rx_time),
                                iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3,
                                iono.beta0, iono.beta1, iono.beta2, iono.beta3, "WIDE");
                            d_last_qzss_cnav_iono_signature = signature;
                            records_written = true;
                        }
                }
            if (utc_model.valid)
                {
                    const std::string signature = make_record_signature(utc_model.A0, utc_model.A1, utc_model.A2, utc_model.tot, utc_model.WN_T);
                    if (signature != d_last_qzss_cnav_sto_signature)
                        {
                            add_sto_record(out, satelliteSystem.at("QZSS"), "CNVX", gps_time_to_ptime(utc_model.WN_T, utc_model.tot),
                                "QZUT", "UTC(NICT)", tow, utc_model.A0, utc_model.A1, utc_model.A2);
                            d_last_qzss_cnav_sto_signature = signature;
                            records_written = true;
                        }
                    if (system_time_str == "QZS")
                        {
                            // Preferred over LNAV, which truncates the week of the leap second event
                            leap_second_line = get_leap_second_line(utc_model);
                        }
                }
        }
    if (d_flags.has_galileo && !pvt_solver->galileo_ephemeris_map.empty())
        {
            const auto& eph = pvt_solver->galileo_ephemeris_map.cbegin()->second;
            const auto& utc_model = pvt_solver->galileo_utc_model;
            const auto& iono = pvt_solver->galileo_iono;
            if (iono.valid)
                {
                    const std::string signature = make_record_signature(
                        iono.ai0, iono.ai1, iono.ai2, iono.WN, iono.tow,
                        iono.Region1_flag, iono.Region2_flag, iono.Region3_flag,
                        iono.Region4_flag, iono.Region5_flag);
                    if (signature != d_last_galileo_iono_signature)
                        {
                            const auto disturbance_flags = static_cast<double>(((iono.Region1_flag ? 1U : 0U) << 4U) |
                                                                               ((iono.Region2_flag ? 1U : 0U) << 3U) |
                                                                               ((iono.Region3_flag ? 1U : 0U) << 2U) |
                                                                               ((iono.Region4_flag ? 1U : 0U) << 1U) |
                                                                               (iono.Region5_flag ? 1U : 0U));
                            Galileo_Ephemeris iono_epoch = eph;
                            iono_epoch.WN = iono.WN;
                            iono_epoch.tow = iono.tow;
                            add_ion_nequick_g_record(out, Rinex_Printer::compute_Galileo_time(iono_epoch, iono.tow),
                                iono.ai0, iono.ai1, iono.ai2, disturbance_flags);
                            d_last_galileo_iono_signature = signature;
                            records_written = true;
                        }
                }
            if (utc_model.flag_utc_model)
                {
                    const std::string signature = make_record_signature(
                        utc_model.A0, utc_model.A1, utc_model.tot, utc_model.WNot,
                        utc_model.flag_GGTO, utc_model.A_0G, utc_model.A_1G,
                        utc_model.t_0G, utc_model.WN_0G, eph.WN);
                    if (signature != d_last_galileo_sto_signature)
                        {
                            // The continuous GAL week number is aligned to the continuous GPS week number.
                            const int32_t gal_continuous_week = galileo_continuous_week(eph.WN);
                            const int32_t wn_ot = expand_truncated_week(utc_model.WNot, gal_continuous_week, 256);
                            add_sto_record(out, satelliteSystem.at("Galileo"), "IFNV", gps_time_to_ptime(wn_ot, utc_model.tot),
                                "GAUT", "UTCGAL", tow, utc_model.A0, utc_model.A1, 0.0);
                            if (utc_model.flag_GGTO)
                                {
                                    const int32_t wn_0g = expand_truncated_week(utc_model.WN_0G, gal_continuous_week, 64);
                                    add_sto_record(out, satelliteSystem.at("Galileo"), "IFNV", gps_time_to_ptime(wn_0g, utc_model.t_0G),
                                        "GAGP", "", tow, utc_model.A_0G, utc_model.A_1G, 0.0);
                                }
                            d_last_galileo_sto_signature = signature;
                            records_written = true;
                        }
                    if (system_time_str == "GAL")
                        {
                            leap_second_line = get_leap_second_line(utc_model, galileo_continuous_week(eph.WN));
                        }
                }
        }
    if (d_flags.has_glonass && pvt_solver->glonass_gnav_utc_model.valid && !pvt_solver->glonass_gnav_ephemeris_map.empty())
        {
            const auto& eph = pvt_solver->glonass_gnav_ephemeris_map.cbegin()->second;
            const auto& utc_model = pvt_solver->glonass_gnav_utc_model;
            const std::string signature = make_record_signature(utc_model.d_tau_c, utc_model.d_tau_gps, eph.d_N_T, eph.d_t_b);
            if (signature != d_last_glonass_sto_signature)
                {
                    const boost::posix_time::ptime day_start(eph.glot_to_utc(eph.d_t_b, 0.0).date());
                    const boost::posix_time::ptime p_utc_time = Rinex_Printer::compute_UTC_time(eph, rx_time);
                    const double utc_tow = static_cast<double>(p_utc_time.date().day_of_week()) * 86400.0 +
                                           static_cast<double>(p_utc_time.time_of_day().total_seconds());
                    add_sto_record(out, satelliteSystem.at("GLONASS"), "FDMA", day_start,
                        "GLUT", "UTC(SU)", utc_tow, negated(utc_model.d_tau_c), 0.0, 0.0);
                    add_sto_record(out, satelliteSystem.at("GLONASS"), "FDMA", day_start,
                        "GLGP", "", utc_tow, negated(utc_model.d_tau_gps), 0.0, 0.0);
                    d_last_glonass_sto_signature = signature;
                    records_written = true;
                }
        }
    if (d_flags.has_beidou && pvt_solver->beidou_dnav_iono.valid && !pvt_solver->beidou_dnav_ephemeris_map.empty())
        {
            const auto& eph = pvt_solver->beidou_dnav_ephemeris_map.cbegin()->second;
            const auto& iono = pvt_solver->beidou_dnav_iono;
            const std::string signature = make_record_signature(
                iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3,
                iono.beta0, iono.beta1, iono.beta2, iono.beta3);
            if (signature != d_last_beidou_iono_signature)
                {
                    add_ion_klobuchar_record(out, satelliteSystem.at("Beidou"), "D1D2", beidou_observation_epoch(eph, bdt_tow),
                        iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3,
                        iono.beta0, iono.beta1, iono.beta2, iono.beta3);
                    d_last_beidou_iono_signature = signature;
                    records_written = true;
                }
        }
    if (d_flags.has_beidou && pvt_solver->beidou_dnav_utc_model.valid && !pvt_solver->beidou_dnav_ephemeris_map.empty())
        {
            const auto& eph = pvt_solver->beidou_dnav_ephemeris_map.cbegin()->second;
            const auto& utc_model = pvt_solver->beidou_dnav_utc_model;
            const std::string signature = make_record_signature(
                utc_model.A0_UTC, utc_model.A1_UTC, utc_model.A0_GPS, utc_model.A1_GPS,
                utc_model.A0_GAL, utc_model.A1_GAL, utc_model.A0_GLO, utc_model.A1_GLO, eph.WN);
            if (signature != d_last_beidou_sto_signature)
                {
                    const boost::posix_time::ptime bds_week_start = Rinex_Printer::compute_BDS_time(eph, 0.0);
                    add_sto_record(out, satelliteSystem.at("Beidou"), "D1D2", bds_week_start,
                        "BDUT", "UTC(NTSC)", bdt_tow, utc_model.A0_UTC, utc_model.A1_UTC, 0.0);
                    add_sto_record(out, satelliteSystem.at("Beidou"), "D1D2", bds_week_start,
                        "BDGP", "", bdt_tow, utc_model.A0_GPS, utc_model.A1_GPS, 0.0);
                    add_sto_record(out, satelliteSystem.at("Beidou"), "D1D2", bds_week_start,
                        "BDGA", "", bdt_tow, utc_model.A0_GAL, utc_model.A1_GAL, 0.0);
                    add_sto_record(out, satelliteSystem.at("Beidou"), "D1D2", bds_week_start,
                        "BDGL", "", bdt_tow, utc_model.A0_GLO, utc_model.A1_GLO, 0.0);
                    d_last_beidou_sto_signature = signature;
                    records_written = true;
                }
            if (system_time_str == "BDT")
                {
                    leap_second_line = get_leap_second_line(utc_model, eph);
                }
        }
    if (d_flags.check_any_enabled(BDS_B1C) && pvt_solver->beidou_cnav1_iono.valid && !pvt_solver->beidou_cnav1_ephemeris_map.empty())
        {
            const auto& eph = pvt_solver->beidou_cnav1_ephemeris_map.cbegin()->second;
            const auto& iono = pvt_solver->beidou_cnav1_iono;
            const std::string signature = make_record_signature(
                iono.alpha1, iono.alpha2, iono.alpha3, iono.alpha4, iono.alpha5,
                iono.alpha6, iono.alpha7, iono.alpha8, iono.alpha9);
            if (signature != d_last_bds_cnav1_iono_signature)
                {
                    add_ion_bdgim_record(out, satelliteSystem.at("Beidou"), beidou_observation_epoch(eph, bdt_tow),
                        iono.alpha1, iono.alpha2, iono.alpha3, iono.alpha4, iono.alpha5,
                        iono.alpha6, iono.alpha7, iono.alpha8, iono.alpha9);
                    d_last_bds_cnav1_iono_signature = signature;
                    records_written = true;
                }
        }
    if (d_flags.check_any_enabled(BDS_B1C) && pvt_solver->beidou_cnav1_utc_model.valid)
        {
            const auto& utc_model = pvt_solver->beidou_cnav1_utc_model;
            const std::string signature = make_record_signature(utc_model.A0, utc_model.A1, utc_model.A2, utc_model.tot, utc_model.WN_t);
            if (signature != d_last_bds_cnav1_sto_signature)
                {
                    // B-CNAV1 provides the full 13-bit BDT reference week WN_t.
                    const boost::posix_time::ptime ref_epoch(boost::gregorian::date(2006, 1, 1),
                        boost::posix_time::seconds(static_cast<int64_t>(utc_model.WN_t) * 604800LL + static_cast<int64_t>(utc_model.tot)));
                    add_sto_record(out, satelliteSystem.at("Beidou"), "CNVX", ref_epoch,
                        "BDUT", "UTC(NTSC)", bdt_tow, utc_model.A0, utc_model.A1, utc_model.A2);
                    d_last_bds_cnav1_sto_signature = signature;
                    records_written = true;
                }
            if (system_time_str == "BDT" && leap_second_line.empty())
                {
                    leap_second_line = get_leap_second_line(utc_model);
                }
        }

    if (!leap_second_line.empty() && leap_second_line != d_last_leap_second_line)
        {
            update_obs_header(obsFile, leap_second_line, "LEAP SECONDS");
            update_nav_header_from_info(navFile, navfilename, {NavHeaderInfo("", "LEAP SECONDS", leap_second_line)});
            d_last_leap_second_line = std::move(leap_second_line);
            records_written = true;
        }

    if (records_written)
        {
            std::cout << "The RINEX Navigation file has been updated with auxiliary data records.\n";
        }
}


void Rinex_Printer::log_rinex_nav_gps_nav(const std::map<int32_t, Gps_Ephemeris>& new_eph)
{
    std::string line;
    auto& out = navFile;

    for (const auto& gps_ephemeris_iter : new_eph)
        {
            const auto& eph = gps_ephemeris_iter.second;

            const bool key_matches_prn = gps_ephemeris_iter.first >= 0 && static_cast<uint32_t>(gps_ephemeris_iter.first) == eph.PRN;
            if (!key_matches_prn || (!is_gps_prn(eph.PRN) && !is_qzss_prn(eph.PRN)))
                {
                    LOG(WARNING) << "Skipping malformed GPS/QZSS LNAV ephemeris in RINEX output: map key="
                                 << gps_ephemeris_iter.first << ", PRN=" << eph.PRN;
                    continue;
                }

            const auto satellite_block_iter = eph.satelliteBlock.find(eph.PRN);
            std::string satellite_block;
            if (satellite_block_iter != eph.satelliteBlock.cend())
                {
                    satellite_block = satellite_block_iter->second;
                }
            else
                {
                    const std::string system = is_qzss_prn(eph.PRN) ? "QZSS" : "GPS";
                    satellite_block = Gnss_Satellite().what_block(system, eph.PRN);
                    LOG(WARNING) << "Missing satellite block metadata for " << system << " PRN " << eph.PRN
                                 << " in RINEX output; reconstructed block as " << satellite_block;
                }

            // The broadcast week number is that of the transmission. Toc and Toe
            // may belong to the next or to the previous week
            const int32_t tx_week = adjgpsweek(eph.WN, d_ref_gps_week);
            const auto tx_tow = static_cast<double>(eph.tow);
            const int32_t toc_week = tx_week + reference_week_offset(static_cast<double>(eph.toc), tx_tow);
            const int32_t toe_week = tx_week + reference_week_offset(static_cast<double>(eph.toe), tx_tow);

            // -------- SV / EPOCH / SV CLK
            const boost::posix_time::ptime p_utc_time = gps_time_to_ptime(toc_week, static_cast<double>(eph.toc));

            if (d_version == 2)
                {
                    if (is_qzss_prn(eph.PRN))
                        {
                            continue;
                        }
                    line += rightJustify(std::to_string(eph.PRN), 2);
                    line += std::string(1, ' ');
                    line += get_datetime_v2(p_utc_time);
                    line += std::string(1, ' ');
                    line += doub2for(eph.af0, 18, 2);
                    line += std::string(1, ' ');
                    line += doub2for(eph.af1, 18, 2);
                    line += std::string(1, ' ');
                    line += doub2for(eph.af2, 18, 2);
                    line += std::string(1, ' ');
                    lengthCheck(line);
                    out << line << '\n';
                    line.clear();
                }
            if (d_version >= 3)
                {
                    const auto sat_system_char = is_qzss_prn(eph.PRN) ? satelliteSystem.at("QZSS") : satelliteSystem.at("GPS");
                    const auto rinex_prn = is_qzss_prn(eph.PRN) ? to_rinex_qzss_prn(eph.PRN) : eph.PRN;
                    if (d_version == 4)
                        {
                            out << get_nav_record_header_line("EPH", sat_system_char, rinex_prn, "LNAV") << '\n';
                        }
                    out << get_nav_sv_epoch_svclk_line(p_utc_time, sat_system_char, rinex_prn, eph.af0, eph.af1, eph.af2, d_version) << '\n';
                }

            // -------- BROADCAST ORBIT - 1
            const bool discontinued_reception = eph.IODE_SF2 != eph.IODE_SF3;
            const double* p_value0 = nullptr;
            double iode_d = 0.0;
            if (!discontinued_reception)
                {
                    iode_d = static_cast<double>(eph.IODE_SF2);
                    p_value0 = &iode_d;
                }
            out << get_nav_broadcast_orbit(p_value0, &eph.Crs, &eph.delta_n, &eph.M_0, d_version) << '\n';

            // If there is a discontinued reception the ephemeris is not validated
            if (discontinued_reception)
                {
                    LOG(WARNING) << "Discontinued reception of Frame 2 and 3";
                }

            // -------- BROADCAST ORBIT - 2
            out << get_nav_broadcast_orbit(&eph.Cuc, &eph.ecc, &eph.Cus, &eph.sqrtA, d_version) << '\n';

            // -------- BROADCAST ORBIT - 3
            const auto toe_d = static_cast<double>(eph.toe);
            out << get_nav_broadcast_orbit(&toe_d, &eph.Cic, &eph.OMEGA_0, &eph.Cis, d_version) << '\n';

            // -------- BROADCAST ORBIT - 4
            out << get_nav_broadcast_orbit(&eph.i_0, &eph.Crc, &eph.omega, &eph.OMEGAdot, d_version) << '\n';

            // -------- BROADCAST ORBIT - 5

            // This week goes with Toe. This is different from the GPS week in the original satellite message!
            const auto GPS_week_continuous_number = static_cast<double>(toe_week);

            const auto codes_on_l2 = static_cast<double>(eph.code_on_L2);
            const auto l2_p_data_flag = is_qzss_prn(eph.PRN) ? 1.0 : static_cast<double>(eph.L2_P_data_flag);

            out << get_nav_broadcast_orbit(&eph.idot, &codes_on_l2, &GPS_week_continuous_number, &l2_p_data_flag, d_version) << '\n';

            // -------- BROADCAST ORBIT - 6
            const auto aux1 = legacy_urai_to_rinex_accuracy(eph.SV_accuracy);
            const auto aux2 = static_cast<double>(eph.SV_health);
            const auto aux3 = static_cast<double>(eph.IODC);
            out << get_nav_broadcast_orbit(&aux1, &aux2, &eph.TGD, &aux3, d_version) << '\n';

            // -------- BROADCAST ORBIT - 7
            // Referred to the week reported in BROADCAST ORBIT - 5 (see RINEX 3.02, Table A6)
            const double tx_time_of_message = tx_tow + 604800.0 * static_cast<double>(tx_week - toe_week);

            const double fit_d = is_qzss_prn(eph.PRN) ? static_cast<double>(eph.fit_interval_flag) : gps_fit_interval_hours(eph, satellite_block);
            out << get_nav_broadcast_orbit(&tx_time_of_message, &fit_d, nullptr, nullptr, d_version) << '\n';
        }
}


void Rinex_Printer::log_rinex_nav_gps_cnav(const std::map<int32_t, Gps_CNAV_Ephemeris>& new_cnav_eph)
{
    // RINEX 2 and 3 have no native CNAV ephemeris record. CNAV-only signal
    // selections are promoted to RINEX 4 by get_version(); mixed legacy/CNAV
    // RINEX 3 output keeps its legacy navigation records and CNAV observations.
    if (d_version != 4)
        {
            return;
        }

    auto& out = navFile;

    for (const auto& gps_ephemeris_iter : new_cnav_eph)
        {
            const auto& eph = gps_ephemeris_iter.second;

            // -------- SV / EPOCH / SV CLK
            const boost::posix_time::ptime p_utc_time = Rinex_Printer::compute_GPS_time(eph, eph.toc);
            const auto sat_system_char = is_qzss_prn(eph.PRN) ? satelliteSystem.at("QZSS") : satelliteSystem.at("GPS");
            const auto rinex_prn = is_qzss_prn(eph.PRN) ? to_rinex_qzss_prn(eph.PRN) : eph.PRN;

            // CNAV navigation message record, see RINEX 4.02 specification, Table A10
            out << get_nav_record_header_line("EPH", sat_system_char, rinex_prn, "CNAV") << '\n';
            out << get_nav_sv_epoch_svclk_line(p_utc_time, sat_system_char, rinex_prn, eph.af0, eph.af1, eph.af2, d_version) << '\n';

            // -------- BROADCAST ORBIT - 1
            out << get_nav_broadcast_orbit(&eph.Adot, &eph.Crs, &eph.delta_n, &eph.M_0, d_version) << '\n';

            // -------- BROADCAST ORBIT - 2
            out << get_nav_broadcast_orbit(&eph.Cuc, &eph.ecc, &eph.Cus, &eph.sqrtA, d_version) << '\n';

            // -------- BROADCAST ORBIT - 3
            const auto top_d = static_cast<double>(eph.top);
            out << get_nav_broadcast_orbit(&top_d, &eph.Cic, &eph.OMEGA_0, &eph.Cis, d_version) << '\n';

            // -------- BROADCAST ORBIT - 4
            out << get_nav_broadcast_orbit(&eph.i_0, &eph.Crc, &eph.omega, &eph.OMEGAdot, d_version) << '\n';

            // -------- BROADCAST ORBIT - 5
            const auto uraned0_d = static_cast<double>(eph.URANED0);
            const auto uraned1_d = static_cast<double>(eph.URANED1);
            out << get_nav_broadcast_orbit(&eph.idot, &eph.delta_ndot, &uraned0_d, &uraned1_d, d_version) << '\n';

            // -------- BROADCAST ORBIT - 6
            const auto uraed_d = static_cast<double>(eph.URAED);
            const auto health_d = static_cast<double>(eph.signal_health);
            const auto uraned2_d = static_cast<double>(eph.URANED2);
            out << get_nav_broadcast_orbit(&uraed_d, &health_d, &eph.TGD, &uraned2_d, d_version) << '\n';

            // -------- BROADCAST ORBIT - 7
            out << get_nav_broadcast_orbit(&eph.ISCL1, &eph.ISCL2, &eph.ISCL5I, &eph.ISCL5Q, d_version) << '\n';

            // -------- BROADCAST ORBIT - 8
            const auto tow_d = static_cast<double>(eph.tow);
            // wn_op: GPS continuous week number with the 8-bit MT30 ambiguity resolved
            const auto wn_op_d = static_cast<double>(eph.WNop >= 0 ? expand_truncated_week(eph.WNop, eph.WN, 256) : eph.WN);
            const auto flags_d = static_cast<double>((eph.integrity_status_flag ? 1 : 0) |
                                                     (eph.l2c_phasing_flag ? 2 : 0) |
                                                     (eph.alert_flag ? 4 : 0));
            out << get_nav_broadcast_orbit(&tow_d, &wn_op_d, &flags_d, nullptr, d_version) << '\n';
        }
}


void Rinex_Printer::log_rinex_nav_gps_cnav2(const std::map<int32_t, Gps_CNAV2_Ephemeris>& new_cnav2_eph)
{
    // RINEX 2 and 3 have no CNAV-2 ephemeris record. L1C-only signal
    // selections are promoted to RINEX 4 by get_version()
    if (d_version != 4)
        {
            return;
        }

    auto& out = navFile;

    for (const auto& gps_ephemeris_iter : new_cnav2_eph)
        {
            const auto& eph = gps_ephemeris_iter.second;

            // -------- SV / EPOCH / SV CLK
            const boost::posix_time::ptime p_utc_time = Rinex_Printer::compute_GPS_time(eph, eph.toc);
            const auto sat_system_char = is_qzss_prn(eph.PRN) ? satelliteSystem.at("QZSS") : satelliteSystem.at("GPS");
            const auto rinex_prn = is_qzss_prn(eph.PRN) ? to_rinex_qzss_prn(eph.PRN) : eph.PRN;

            // CNAV-2 navigation message record, see RINEX 4.02 specification, Table A11
            out << get_nav_record_header_line("EPH", sat_system_char, rinex_prn, "CNV2") << '\n';
            out << get_nav_sv_epoch_svclk_line(p_utc_time, sat_system_char, rinex_prn, eph.af0, eph.af1, eph.af2, d_version) << '\n';

            // -------- BROADCAST ORBIT - 1
            out << get_nav_broadcast_orbit(&eph.Adot, &eph.Crs, &eph.delta_n, &eph.M_0, d_version) << '\n';

            // -------- BROADCAST ORBIT - 2
            out << get_nav_broadcast_orbit(&eph.Cuc, &eph.ecc, &eph.Cus, &eph.sqrtA, d_version) << '\n';

            // -------- BROADCAST ORBIT - 3
            const auto top_d = static_cast<double>(eph.top);
            out << get_nav_broadcast_orbit(&top_d, &eph.Cic, &eph.OMEGA_0, &eph.Cis, d_version) << '\n';

            // -------- BROADCAST ORBIT - 4
            out << get_nav_broadcast_orbit(&eph.i_0, &eph.Crc, &eph.omega, &eph.OMEGAdot, d_version) << '\n';

            // -------- BROADCAST ORBIT - 5
            const auto uraned0_d = static_cast<double>(eph.URANED0);
            const auto uraned1_d = static_cast<double>(eph.URANED1);
            out << get_nav_broadcast_orbit(&eph.idot, &eph.delta_ndot, &uraned0_d, &uraned1_d, d_version) << '\n';

            // -------- BROADCAST ORBIT - 6 (the health field holds the L1C health bit)
            const auto uraed_d = static_cast<double>(eph.URAED);
            const auto health_d = static_cast<double>(eph.l1c_health);
            const auto uraned2_d = static_cast<double>(eph.URANED2);
            out << get_nav_broadcast_orbit(&uraed_d, &health_d, &eph.TGD, &uraned2_d, d_version) << '\n';

            // -------- BROADCAST ORBIT - 7
            // ISC_L1CA, ISC_L2C, ISC_L5I5 and ISC_L5Q5 come from subframe 3, page 1;
            // leave them blank until that page has been decoded
            if (eph.sf3_page1_iscs)
                {
                    out << get_nav_broadcast_orbit(&eph.ISCL1, &eph.ISCL2, &eph.ISCL5I, &eph.ISCL5Q, d_version) << '\n';
                }
            else
                {
                    out << get_nav_broadcast_orbit(nullptr, nullptr, nullptr, nullptr, d_version) << '\n';
                }

            // -------- BROADCAST ORBIT - 8
            out << get_nav_broadcast_orbit(&eph.ISCL1CD, &eph.ISCL1CP, nullptr, nullptr, d_version) << '\n';

            // -------- BROADCAST ORBIT - 9
            const auto tow_d = static_cast<double>(eph.tow);
            // wn_op: GPS continuous week number with the 8-bit ambiguity resolved
            const auto wn_op_d = static_cast<double>(eph.WNop >= 0 ? expand_truncated_week(eph.WNop, eph.WN, 256) : eph.WN);
            const auto flags_d = static_cast<double>(eph.integrity_status_flag ? 1 : 0);  // bit 0: integrity status flag
            out << get_nav_broadcast_orbit(&tow_d, &wn_op_d, &flags_d, nullptr, d_version) << '\n';
        }
}


void Rinex_Printer::log_rinex_nav_gal_nav(const std::map<int32_t, Galileo_Ephemeris>& new_gal_eph)
{
    auto& out = navFile;
    const auto& sys_char = satelliteSystem.at("Galileo");

    for (const auto& galileo_ephemeris_iter : new_gal_eph)
        {
            const auto& eph = galileo_ephemeris_iter.second;

            // -------- SV / EPOCH / SV CLK
            const boost::posix_time::ptime p_utc_time = Rinex_Printer::compute_Galileo_time(eph, eph.toc);
            if (d_version == 4)
                {
                    const std::string msg_type = eph.nav_message_type == Galileo_Nav_Message_Type::FNAV ? "FNAV" : "INAV";
                    out << get_nav_record_header_line("EPH", sys_char, eph.PRN, msg_type) << '\n';
                }
            out << get_nav_sv_epoch_svclk_line(p_utc_time, sys_char, eph.PRN, eph.af0, eph.af1, eph.af2, d_version) << '\n';

            // -------- BROADCAST ORBIT - 1
            const auto iod_d = static_cast<double>(eph.IOD_ephemeris);
            out << get_nav_broadcast_orbit(&iod_d, &eph.Crs, &eph.delta_n, &eph.M_0, d_version) << '\n';

            // -------- BROADCAST ORBIT - 2
            out << get_nav_broadcast_orbit(&eph.Cuc, &eph.ecc, &eph.Cus, &eph.sqrtA, d_version) << '\n';

            // -------- BROADCAST ORBIT - 3
            const auto toe_d = static_cast<double>(eph.toe);
            out << get_nav_broadcast_orbit(&toe_d, &eph.Cic, &eph.OMEGA_0, &eph.Cis, d_version) << '\n';

            // -------- BROADCAST ORBIT - 4
            out << get_nav_broadcast_orbit(&eph.i_0, &eph.Crc, &eph.omega, &eph.OMEGAdot, d_version) << '\n';

            // -------- BROADCAST ORBIT - 5
            // RINEX Galileo data-source bits: bit 0 is I/NAV E1-B, bit 1 is
            // F/NAV E5a-I, bit 8 marks F/NAV clock parameters, and bit 9
            // marks I/NAV clock parameters.
            uint32_t data_source = 0U;
            if (eph.nav_message_type == Galileo_Nav_Message_Type::FNAV)
                {
                    data_source = (1U << 1U) | (1U << 8U);
                }
            else
                {
                    if (eph.nav_message_source == Galileo_Nav_Message_Source::E5b)
                        {
                            data_source = (1U << 2U) | (1U << 9U);
                        }
                    else if (eph.nav_message_source == Galileo_Nav_Message_Source::E1B)
                        {
                            data_source = (1U << 0U) | (1U << 9U);
                        }
                    else
                        {
                            // Legacy ephemeris objects did not retain signal provenance.
                            // Preserve the historical E1-B interpretation in that case.
                            data_source = (1U << 0U) | (1U << 9U);
                        }
                }
            const auto data_source_rinex = static_cast<double>(data_source);

            const auto GST_week = static_cast<double>(eph.WN);
            const double num_GST_rollovers = floor((GST_week + 1024.0) / 4096.0);
            const double Galileo_week_continuous_number = GST_week + 1024.0 + num_GST_rollovers * 4096.0;
            const double zero = 0.0;
            out << get_nav_broadcast_orbit(&eph.idot, &data_source_rinex, &Galileo_week_continuous_number, d_version == 4 ? nullptr : &zero, d_version) << '\n';

            // -------- BROADCAST ORBIT - 6
            const bool is_fnav = eph.nav_message_type == Galileo_Nav_Message_Type::FNAV;
            const uint32_t e1b_hs = is_fnav ? 0U : static_cast<uint32_t>(eph.E1B_HS);
            const uint32_t e1b_dvs = is_fnav ? 0U : static_cast<uint32_t>(eph.E1B_DVS);
            const uint32_t e5a_hs = is_fnav ? static_cast<uint32_t>(eph.E5a_HS) : 0U;
            const uint32_t e5a_dvs = is_fnav ? static_cast<uint32_t>(eph.E5a_DVS) : 0U;
            const uint32_t e5b_hs = is_fnav ? 0U : static_cast<uint32_t>(eph.E5b_HS);
            const uint32_t e5b_dvs = is_fnav ? 0U : static_cast<uint32_t>(eph.E5b_DVS);
            const uint32_t health_bits =
                (e1b_dvs & 0x1U) |
                ((e1b_hs & 0x3U) << 1U) |
                ((e5a_dvs & 0x1U) << 3U) |
                ((e5a_hs & 0x3U) << 4U) |
                ((e5b_dvs & 0x1U) << 6U) |
                ((e5b_hs & 0x3U) << 7U);
            const auto SVhealth = static_cast<double>(health_bits);
            const auto SISA_d = galileo_sisa_to_rinex_accuracy(eph.SISA);
            const double zero_bgd = 0.0;
            const double* bgd_e1e5b = is_fnav ? &zero_bgd : &eph.BGD_E1E5b;
            out << get_nav_broadcast_orbit(&SISA_d, &SVhealth, &eph.BGD_E1E5a, bgd_e1e5b, d_version) << '\n';

            // -------- BROADCAST ORBIT - 7
            const auto tow_d = static_cast<double>(eph.tow);
            if (d_version == 4)
                {
                    // Only the transmission time of message (4X,1E19.12), see Table A13
                    out << get_nav_broadcast_orbit(&tow_d, nullptr, nullptr, nullptr, d_version) << '\n';
                }
            else
                {
                    out << get_nav_broadcast_orbit(&tow_d, &zero, nullptr, nullptr) << '\n';
                }
        }
}


void Rinex_Printer::log_rinex_nav_glo_gnav(const std::map<int32_t, Glonass_Gnav_Ephemeris>& new_glo_eph)
{
    std::string line;
    auto& out = (d_version == 2 && navfilename != navGlofilename) ? navGloFile : navFile;
    const auto& sys_char = satelliteSystem.at("GLONASS");

    for (const auto& glonass_gnav_ephemeris_iter : new_glo_eph)
        {
            const auto& eph = glonass_gnav_ephemeris_iter.second;

            // -------- SV / EPOCH / SV CLK
            const boost::posix_time::ptime p_utc_time = eph.glot_to_utc(eph.d_t_b, 0.0);

            // Message frame time in UTC (tk is given in seconds of the GLONASS
            // day, which is offset 3 h from UTC)
            const boost::posix_time::ptime p_frame_time_utc = eph.glot_to_utc(eph.d_t_k, 0.0);
            const auto frame_seconds_of_day = static_cast<double>(p_frame_time_utc.time_of_day().total_seconds());

            if (d_version == 2)
                {
                    line += rightJustify(std::to_string(eph.PRN), 2);
                    line += std::string(1, ' ');
                    line += get_datetime_v2(p_utc_time);
                    line += std::string(1, ' ');
                    line += doub2for(negated(eph.d_tau_n), 18, 2);
                    line += std::string(1, ' ');
                    line += doub2for(eph.d_gamma_n, 18, 2);
                    line += std::string(1, ' ');
                    // Seconds of the UTC day (see RINEX 2.11, Table A11)
                    line += doub2for(frame_seconds_of_day, 18, 2);
                    line += std::string(1, ' ');
                    lengthCheck(line);
                    out << line << '\n';
                }
            if (d_version >= 3)
                {
                    // Seconds of the UTC week
                    const auto frame_day_of_week = static_cast<double>(p_frame_time_utc.date().day_of_week());
                    const double message_frame_time = frame_day_of_week * 86400.0 + frame_seconds_of_day;
                    if (d_version == 4)
                        {
                            out << get_nav_record_header_line("EPH", sys_char, eph.PRN, "FDMA") << '\n';
                        }
                    out << get_nav_sv_epoch_svclk_line(p_utc_time, sys_char, eph.PRN, negated(eph.d_tau_n), +eph.d_gamma_n, message_frame_time, d_version) << '\n';
                }
            line.clear();

            // -------- BROADCAST ORBIT - 1
            // RINEX expects the health flag in the MSB of the 3-bit Bn word (0 = OK)
            const auto health_d = static_cast<double>(((static_cast<int32_t>(eph.d_B_n) & 4) == 0) ? 0 : 1);
            out << get_nav_broadcast_orbit(&eph.d_Xn, &eph.d_VXn, &eph.d_AXn, &health_d, d_version) << '\n';

            // -------- BROADCAST ORBIT - 2
            const auto freq_channel_d = static_cast<double>(eph.i_satellite_freq_channel);
            out << get_nav_broadcast_orbit(&eph.d_Yn, &eph.d_VYn, &eph.d_AYn, &freq_channel_d, d_version) << '\n';

            // -------- BROADCAST ORBIT - 3
            out << get_nav_broadcast_orbit(&eph.d_Zn, &eph.d_VZn, &eph.d_AZn, &eph.d_E_n, d_version) << '\n';

            // -------- BROADCAST ORBIT - 4 (only from RINEX 4 on, see Table A15)
            if (d_version == 4)
                {
                    // P1 is stored in minutes (0/30/45/60); map it back to the 2-bit broadcast code
                    const auto p1_minutes = static_cast<int32_t>(eph.d_P_1);
                    int32_t p1_code = 0;
                    if (p1_minutes == 30)
                        {
                            p1_code = 1;
                        }
                    else if (p1_minutes == 45)
                        {
                            p1_code = 2;
                        }
                    else if (p1_minutes == 60)
                        {
                            p1_code = 3;
                        }
                    const auto status_flags = static_cast<double>((static_cast<uint32_t>(eph.d_M) << 7U) |
                                                                  ((eph.d_P_4 ? 1U : 0U) << 6U) |
                                                                  ((eph.d_P_3 ? 1U : 0U) << 5U) |
                                                                  ((eph.d_P_2 ? 1U : 0U) << 4U) |
                                                                  (static_cast<uint32_t>(p1_code) << 2U) |
                                                                  static_cast<uint32_t>(eph.d_P));
                    // Health flags: bit 2 holds the string 3 health bit l(3); the almanac
                    // health bit (bit 0) is not decoded, and bit 1 = 0 marks it as not reported
                    const auto health_flags = static_cast<double>((eph.d_l3rd_n ? 1U : 0U) << 2U);
                    out << get_nav_broadcast_orbit(&status_flags, &eph.d_Delta_tau_n, &eph.d_F_T, &health_flags, d_version) << '\n';
                }
        }
}


void Rinex_Printer::log_rinex_nav_bds_dnav(const std::map<int32_t, Beidou_Dnav_Ephemeris>& new_bds_eph)
{
    auto& out = navFile;
    const auto& sys_char = satelliteSystem.at("Beidou");

    for (const auto& bds_ephemeris_iter : new_bds_eph)
        {
            const auto& eph = bds_ephemeris_iter.second;

            // -------- SV / EPOCH / SV CLK
            const boost::posix_time::ptime p_utc_time = Rinex_Printer::compute_BDS_time(eph, eph.toc);
            if (d_version == 4)
                {
                    const bool is_d2 = eph.nav_type == 2 || (eph.nav_type == 0 && is_beidou_geo_prn(eph.PRN));
                    const std::string msg_type = is_d2 ? "D2" : "D1";
                    out << get_nav_record_header_line("EPH", sys_char, eph.PRN, msg_type) << '\n';
                }
            out << get_nav_sv_epoch_svclk_line(p_utc_time, sys_char, eph.PRN, eph.af0, eph.af1, eph.af2, d_version) << '\n';

            // -------- BROADCAST ORBIT - 1
            out << get_nav_broadcast_orbit(&eph.AODE, &eph.Crs, &eph.delta_n, &eph.M_0, d_version) << '\n';

            // -------- BROADCAST ORBIT - 2
            out << get_nav_broadcast_orbit(&eph.Cuc, &eph.ecc, &eph.Cus, &eph.sqrtA, d_version) << '\n';

            // -------- BROADCAST ORBIT - 3
            const auto toe_d = static_cast<double>(eph.toe);
            out << get_nav_broadcast_orbit(&toe_d, &eph.Cic, &eph.OMEGA_0, &eph.Cis, d_version) << '\n';

            // -------- BROADCAST ORBIT - 4
            out << get_nav_broadcast_orbit(&eph.i_0, &eph.Crc, &eph.omega, &eph.OMEGAdot, d_version) << '\n';

            // -------- BROADCAST ORBIT - 5
            const auto wn_d = static_cast<double>(eph.WN);
            out << get_nav_broadcast_orbit(&eph.idot, nullptr, &wn_d, nullptr, d_version) << '\n';

            // -------- BROADCAST ORBIT - 6
            const double acc_d = legacy_urai_to_rinex_accuracy(eph.SV_accuracy);
            const auto health_d = static_cast<double>(eph.SV_health);
            out << get_nav_broadcast_orbit(&acc_d, &health_d, &eph.TGD1, &eph.TGD2, d_version) << '\n';

            // -------- BROADCAST ORBIT - 7
            const auto tow_d = static_cast<double>(eph.tow);
            out << get_nav_broadcast_orbit(&tow_d, &eph.AODC, nullptr, nullptr, d_version) << '\n';
        }
}


void Rinex_Printer::log_rinex_nav_bds_cnav1(const std::map<int32_t, Beidou_Cnav1_Ephemeris>& new_bds_eph,
    const std::map<int32_t, Bds3_B1c_PageData>& bds_page_data)
{
    auto& out = navFile;
    const auto& sys_char = satelliteSystem.at("Beidou");

    for (const auto& bds_ephemeris_iter : new_bds_eph)
        {
            const auto& eph = bds_ephemeris_iter.second;
            const boost::posix_time::ptime p_utc_time = Rinex_Printer::compute_BDS_time(eph, eph.toc);

            if (d_version == 4)
                {
                    // B-CNAV1 EPH record, RINEX 4.02 Table A24 (CNV1).
                    out << get_nav_record_header_line("EPH", sys_char, eph.PRN, "CNV1") << '\n';
                    out << get_nav_sv_epoch_svclk_line(p_utc_time, sys_char, eph.PRN, eph.af0, eph.af1, eph.af2, d_version) << '\n';

                    // -------- BROADCAST ORBIT - 1: ADOT, Crs, Delta_n0, M0
                    out << get_nav_broadcast_orbit(&eph.Adot, &eph.Crs, &eph.delta_n, &eph.M_0, d_version) << '\n';

                    // -------- BROADCAST ORBIT - 2: Cuc, e, Cus, sqrt(A0)
                    const double sqrt_a0 = std::sqrt(eph.A0);
                    out << get_nav_broadcast_orbit(&eph.Cuc, &eph.ecc, &eph.Cus, &sqrt_a0, d_version) << '\n';

                    // -------- BROADCAST ORBIT - 3: ToE, Cic, OMEGA0, Cis
                    const auto toe_d = static_cast<double>(eph.toe);
                    out << get_nav_broadcast_orbit(&toe_d, &eph.Cic, &eph.OMEGA_0, &eph.Cis, d_version) << '\n';

                    // -------- BROADCAST ORBIT - 4: i0, Crc, omega, OMEGA_DOT
                    out << get_nav_broadcast_orbit(&eph.i_0, &eph.Crc, &eph.omega, &eph.OMEGAdot, d_version) << '\n';

                    // The stored page is the last one decoded, and each page type
                    // carries a different SISAI subset (ICD §6.2.3): page 1 has
                    // SISAI_oe and the SISAI_OC group, pages 2/4 only SISAI_OC,
                    // page 3 only SISAI_oe. The 22-bit SISAI_OC group packs
                    // t_op(11)/SISAI_ocb(5)/SISAI_oc1(3)/SISAI_oc2(3). Fields the
                    // stored page does not carry are left blank.
                    double top_s = 0.0;
                    double sisai_ocb = 0.0;
                    double sisai_oc1 = 0.0;
                    double sisai_oc2 = 0.0;
                    double sisai_oe = 0.0;
                    double sismai = 0.0;
                    double integrity_flags = 0.0;
                    const double* top_p = nullptr;
                    const double* sisai_ocb_p = nullptr;
                    const double* sisai_oc1_p = nullptr;
                    const double* sisai_oc2_p = nullptr;
                    const double* sisai_oe_p = nullptr;
                    const double* sismai_p = nullptr;
                    const double* integrity_flags_p = nullptr;
                    const auto page_it = bds_page_data.find(static_cast<int32_t>(eph.PRN));
                    if (page_it != bds_page_data.cend())
                        {
                            const auto& page = page_it->second;
                            const int32_t page_id = page.common.page_id;
                            if (page_id == 1 || page_id == 2 || page_id == 4)
                                {
                                    const auto sisai_oc = static_cast<uint32_t>(page.sisaioc);
                                    top_s = static_cast<double>((sisai_oc >> 11U) & 0x7FFU) * BEIDOU_CNAV1_TOE_TOC_LSB;
                                    sisai_ocb = static_cast<double>((sisai_oc >> 6U) & 0x1FU);
                                    sisai_oc1 = static_cast<double>((sisai_oc >> 3U) & 0x7U);
                                    sisai_oc2 = static_cast<double>(sisai_oc & 0x7U);
                                    top_p = &top_s;
                                    sisai_ocb_p = &sisai_ocb;
                                    sisai_oc1_p = &sisai_oc1;
                                    sisai_oc2_p = &sisai_oc2;
                                }
                            if (page_id == 1 || page_id == 3)
                                {
                                    sisai_oe = static_cast<double>(page.sisaioe);
                                    sisai_oe_p = &sisai_oe;
                                }
                            sismai = static_cast<double>(page.common.sismai);
                            sismai_p = &sismai;
                            integrity_flags = static_cast<double>((page.common.dif ? 4 : 0) + (page.common.sif ? 2 : 0) + (page.common.aif ? 1 : 0));
                            integrity_flags_p = &integrity_flags;
                        }

                    // -------- BROADCAST ORBIT - 5: IDOT, Delta_n0_dot, SatType, t_op
                    const auto sat_type_d = static_cast<double>(eph.sat_type);
                    const double* sat_type_p = (eph.sat_type > 0) ? &sat_type_d : nullptr;  // 0 = reserved
                    out << get_nav_broadcast_orbit(&eph.idot, &eph.delta_ndot, sat_type_p, top_p, d_version) << '\n';

                    // -------- BROADCAST ORBIT - 6: SISAI_oe, SISAI_ocb, SISAI_oc1, SISAI_oc2
                    out << get_nav_broadcast_orbit(sisai_oe_p, sisai_ocb_p, sisai_oc1_p, sisai_oc2_p, d_version) << '\n';

                    // -------- BROADCAST ORBIT - 7: ISC_B1Cd, spare, TGD_B1Cp, TGD_B2ap
                    out << get_nav_broadcast_orbit(&eph.ISC_B1Cd, nullptr, &eph.TGD_B1Cp, &eph.TGD_B2ap, d_version) << '\n';

                    // -------- BROADCAST ORBIT - 8: SISMAI, Health, B1C integrity flags, IODC
                    const auto health_d = static_cast<double>(eph.hs);
                    out << get_nav_broadcast_orbit(sismai_p, &health_d, integrity_flags_p, &eph.IODC, d_version) << '\n';

                    // -------- BROADCAST ORBIT - 9: t_tm, spare, spare, IODE
                    const auto ttm_d = static_cast<double>(eph.tow);
                    out << get_nav_broadcast_orbit(&ttm_d, nullptr, nullptr, &eph.IODE, d_version) << '\n';

                    continue;
                }

            // RINEX 3: D1-style stand-in (CNAV1 has no representation before
            // RINEX 4). IODE/IODC land in AODE/AODC, TGD_B1Cp/TGD_B2ap in
            // TGD1/TGD2, and the Adot term is dropped (no D1 field).
            out << get_nav_sv_epoch_svclk_line(p_utc_time, sys_char, eph.PRN, eph.af0, eph.af1, eph.af2, d_version) << '\n';

            const auto iode_d = eph.IODE;
            out << get_nav_broadcast_orbit(&iode_d, &eph.Crs, &eph.delta_n, &eph.M_0, d_version) << '\n';

            // B-CNAV1 broadcasts the semi-major axis (A0 at toe); the D1 field
            // expects its square root.
            const double sqrt_a = std::sqrt(eph.A0);
            out << get_nav_broadcast_orbit(&eph.Cuc, &eph.ecc, &eph.Cus, &sqrt_a, d_version) << '\n';

            const auto toe_d = static_cast<double>(eph.toe);
            out << get_nav_broadcast_orbit(&toe_d, &eph.Cic, &eph.OMEGA_0, &eph.Cis, d_version) << '\n';
            out << get_nav_broadcast_orbit(&eph.i_0, &eph.Crc, &eph.omega, &eph.OMEGAdot, d_version) << '\n';

            const auto wn_d = static_cast<double>(eph.WN);
            out << get_nav_broadcast_orbit(&eph.idot, nullptr, &wn_d, nullptr, d_version) << '\n';

            // Acc left 0; health = SF3 HS; TGD1/TGD2 hold TGD_B1Cp/TGD_B2ap.
            const double sv_accuracy = 0.0;
            const auto health_d = static_cast<double>(eph.hs);
            out << get_nav_broadcast_orbit(&sv_accuracy, &health_d, &eph.TGD_B1Cp, &eph.TGD_B2ap, d_version) << '\n';

            const auto tow_d = static_cast<double>(eph.tow);
            const auto iodc_d = eph.IODC;
            out << get_nav_broadcast_orbit(&tow_d, &iodc_d, nullptr, nullptr, d_version) << '\n';
        }
}


void Rinex_Printer::log_rinex_nav_bds_cnav2(const std::map<int32_t, Beidou_Cnav1_Ephemeris>& new_bds_eph)
{
    // RINEX 3 has no CNV2 record. Do not emit a CNV1 or D1 stand-in.
    if (d_version != 4)
        {
            return;
        }

    auto& out = navFile;
    const auto& sys_char = satelliteSystem.at("Beidou");

    for (const auto& bds_ephemeris_iter : new_bds_eph)
        {
            const auto& eph = bds_ephemeris_iter.second;
            const boost::posix_time::ptime p_utc_time = Rinex_Printer::compute_BDS_time(eph, eph.toc);

            // B-CNAV2 EPH record, RINEX 4.02 Table A25 (CNV2).
            out << get_nav_record_header_line("EPH", sys_char, eph.PRN, "CNV2") << '\n';
            out << get_nav_sv_epoch_svclk_line(p_utc_time, sys_char, eph.PRN, eph.af0, eph.af1, eph.af2, d_version) << '\n';

            out << get_nav_broadcast_orbit(&eph.Adot, &eph.Crs, &eph.delta_n, &eph.M_0, d_version) << '\n';

            const double sqrt_a0 = std::sqrt(eph.A0);
            out << get_nav_broadcast_orbit(&eph.Cuc, &eph.ecc, &eph.Cus, &sqrt_a0, d_version) << '\n';

            const auto toe_d = static_cast<double>(eph.toe);
            out << get_nav_broadcast_orbit(&toe_d, &eph.Cic, &eph.OMEGA_0, &eph.Cis, d_version) << '\n';
            out << get_nav_broadcast_orbit(&eph.i_0, &eph.Crc, &eph.omega, &eph.OMEGAdot, d_version) << '\n';

            const auto sat_type_d = static_cast<double>(eph.sat_type);
            const double* sat_type_p = (eph.sat_type > 0) ? &sat_type_d : nullptr;
            out << get_nav_broadcast_orbit(&eph.idot, &eph.delta_ndot, sat_type_p, nullptr, d_version) << '\n';

            // The B-CNAV2 parser does not populate SISAI fields; leave them blank.
            out << get_nav_broadcast_orbit(nullptr, nullptr, nullptr, nullptr, d_version) << '\n';

            // -------- BROADCAST ORBIT - 7: spare, ISC_B2ad, TGD_B1Cp, TGD_B2ap
            out << get_nav_broadcast_orbit(nullptr, &eph.ISC_B2ad, &eph.TGD_B1Cp, &eph.TGD_B2ap, d_version) << '\n';

            const auto health_d = static_cast<double>(eph.hs);
            out << get_nav_broadcast_orbit(nullptr, &health_d, nullptr, &eph.IODC, d_version) << '\n';

            const auto ttm_d = static_cast<double>(eph.tow);
            out << get_nav_broadcast_orbit(&ttm_d, nullptr, nullptr, &eph.IODE, d_version) << '\n';
        }
}


void Rinex_Printer::rinex_nav_header(std::fstream& out,
    const std::vector<std::string>& iono_lines,
    const std::vector<std::string>& time_corr_lines,
    const std::string& leap_second_line) const
{
    std::string type;
    std::string constellation;

    if (d_flags.only_gps)
        {
            type = "G: GPS";
            constellation = "GPS";
        }
    else if (d_flags.only_galileo)
        {
            type = "E: GALILEO";
            constellation = "GALILEO";
        }
    else if (d_flags.only_glonass)
        {
            type = "R: GLONASS";
            constellation = "GLONASS";
        }
    else if (d_flags.only_beidou)
        {
            type = "C: BEIDOU";
            constellation = "BEIDOU";
        }
    else if (d_flags.only_qzss)
        {
            type = "J: QZSS";
            constellation = "QZSS";
        }
    else
        {
            type = "M: MIXED";
            constellation = "GNSS";
        }

    if (d_version == 2 && !d_flags.only_gps && !d_flags.only_glonass)
        {
            // A RINEX 2.11 navigation file holds a single constellation: in a
            // GPS + GLONASS receiver, the GLONASS data go to a file of their own
            constellation = (&out == &navGloFile) ? "GLONASS" : "GPS";
        }

    add_navigation_header_start(out, type, constellation, d_version, d_stringVersion);

    if (d_version == 4)
        {
            // From RINEX 4 on, station navigation files are to include the
            // receiver line (see Table A7)
            add_obs_rec_type(out);
        }

    for (const auto& iono_line : iono_lines)
        {
            out << iono_line << '\n';
        }

    for (const auto& time_corr_line : time_corr_lines)
        {
            out << time_corr_line << '\n';
        }

    if (!leap_second_line.empty())
        {
            out << leap_second_line << '\n';
        }
    else if (d_version == 4)
        {
            // LEAP SECONDS is a compulsory header record in RINEX 4 (see Table A7);
            // write a blank record to be updated once the data are received
            out << get_blank_leap_second_line() << '\n';
        }

    out << get_end_of_header_line() << '\n';
}


void Rinex_Printer::rinex_obs_header(std::fstream& out,
    const std::string& time_constellation,
    const boost::posix_time::ptime& system_time,
    double seconds,
    bool receiver_clock_offset_applied)
{
    std::string constellation_legend;

    if (d_version == 2)
        {
            constellation_legend = "BLANK OR G = GPS,  R = GLONASS,  E = GALILEO,  M = MIXED";
        }
    else
        {
            constellation_legend = "G = GPS  R = GLONASS  E = GALILEO  C = BEIDOU  M = MIXED";
        }

    std::string type;
    std::string header_constellation;

    if (d_flags.only_gps)
        {
            type = "GPS";
            header_constellation = "GPS";
        }
    else if (d_flags.only_galileo)
        {
            type = "Galileo";
            header_constellation = "GALILEO";
        }
    else if (d_flags.only_glonass)
        {
            type = "GLONASS";
            header_constellation = "GLONASS";
        }
    else if (d_flags.only_beidou)
        {
            type = "Beidou";
            header_constellation = "BEIDOU";
        }
    else if (d_flags.only_qzss)
        {
            type = "QZSS";
            header_constellation = "QZSS";
        }
    else
        {
            type = "Mixed";
            header_constellation = "MIXED";

            std::vector<std::string> constellations;

            if (d_flags.has_gps)
                {
                    constellations.emplace_back("GPS");
                }
            if (d_flags.has_galileo)
                {
                    constellations.emplace_back("GAL");
                }
            if (d_flags.has_glonass)
                {
                    constellations.emplace_back("GLO");
                }
            if (d_flags.has_beidou)
                {
                    constellations.emplace_back("BDS");
                }
            if (d_flags.has_qzss)
                {
                    constellations.emplace_back("QZS");
                }

            header_constellation += " (";

            for (size_t i = 0; i < constellations.size(); ++i)
                {
                    if (i > 0)
                        {
                            header_constellation += "/";
                        }

                    header_constellation += constellations[i];
                }

            header_constellation += ")";
        }

    add_observation_header_start(out, type, header_constellation, get_local_time(d_version), d_stringVersion, constellation_legend);

    if (d_version == 2)
        {
            // --------- WAVELENGTH FACTOR
            add_wavelength(out);

            // -------- SYS / OBS TYPES
            // Note: These two are basically the same, and we don't want to add two lines
            if (d_flags.has_gps)
                {
                    add_obs_sys_obs_type_v2(out, "GPS_L1_CA_v2", observationType, observationCode);
                }
            else if (d_flags.has_glonass)
                {
                    add_obs_sys_obs_type_v2(out, "GLONASS_G1_CA_v2", observationType, observationCode);
                }
        }
    else
        {
            // Header and records share exactly the same component-aware schema.
            const auto schema = get_observation_schema(d_flags, d_version, d_data_component_signals, d_pilot_component_signals);
            for (const char system : {'G', 'E', 'R', 'C', 'J'})
                {
                    const auto constellation = schema.find(system);
                    if (constellation == schema.end())
                        {
                            continue;
                        }
                    std::vector<std::string> codes;
                    for (const auto& column : constellation->second)
                        {
                            codes.push_back(column.second);
                        }
                    add_obs_sys_obs_type(out, system, 4 * codes.size(), observationType, codes);
                }

            // -------- Signal Strength units
            add_obs_signal_strength(out);
        }

    // -------- TIME OF FIRST OBS
    out << get_time_of_first_obs_line(time_constellation, system_time, seconds) << '\n';

    // -------- RCV CLOCK OFFS APPL
    // Required if the epoch records report the receiver clock offset
    std::string clock_offset_line = rightJustify(receiver_clock_offset_applied ? "1" : "0", 6);
    clock_offset_line.resize(60, ' ');
    clock_offset_line += leftJustify("RCV CLOCK OFFS APPL", 20);
    out << clock_offset_line << '\n';

    // -------- SYS / PHASE SHIFT
    // Mandatory in RINEX 3.02 (section 9.1). Tracking and telemetry decoding
    // already align the carrier phases, so no correction is applied here: the
    // field is left blank for the reference signal of each band and is zero for
    // the signals aligned to it. RINEX 4.02 (section 5.2.12) deprecates the
    // record and tells encoders to ignore it, so it is not written there.
    if (d_version == 3)
        {
            const auto schema = get_observation_schema(d_flags, d_version, d_data_component_signals, d_pilot_component_signals);
            for (const char system : {'G', 'E', 'R', 'C', 'J'})
                {
                    const auto constellation = schema.find(system);
                    if (constellation == schema.end())
                        {
                            continue;
                        }
                    for (const auto& column : constellation->second)
                        {
                            std::string line = std::string(1, system) + " L" + column.second;
                            if (!is_phase_reference_signal(system, column.second))
                                {
                                    line += " " + rightJustify("0.00000", 8);
                                }
                            line.resize(60, ' ');
                            line += leftJustify("SYS / PHASE SHIFT", 20);
                            out << line << '\n';
                        }
                }
        }

    if (d_version >= 3 && d_flags.has_glonass)
        {
            // -------- GLONASS SLOT / FRQ #
            add_obs_glonass_slot_freq(out);

            // -------- GLONASS CODE/PHS/BIS
            add_obs_glonass_code_phase_bias(out, observationType, observationCode);
        }

    // -------- end of header
    out << get_end_of_header_line() << '\n';
}


void Rinex_Printer::update_obs_header(std::fstream& out, const std::string& record, const std::string& label) const
{
    out.flush();
    out.clear();
    out.seekg(0);

    std::vector<std::string> data;
    bool record_updated = false;
    std::string line_str;

    while (std::getline(out, line_str))
        {
            if (!record_updated && line_str.find(label, 59) != std::string::npos)
                {
                    data.push_back(record);
                    record_updated = true;
                    continue;
                }
            if (!record_updated && line_str.find("END OF HEADER", 59) != std::string::npos)
                {
                    data.push_back(record);
                    record_updated = true;
                }
            data.push_back(line_str);
        }

    override_stream_with_new_data(out, obsfilename, data);
}


void Rinex_Printer::to_date_time(int32_t gps_week, int32_t gps_tow, int& year, int& month, int& day, int& hour, int& minute, int& second) const
{
    // represents GPS time (week, TOW) in the date time format of the Gregorian calendar.
    // -> Leap years are considered, but leap seconds are not.
    const std::array<int32_t, 12> days_per_month{31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};

    // seconds in a not leap year
    const int32_t secs_per_day = 24 * 60 * 60;
    const int32_t secs_per_week = 7 * secs_per_day;
    const int32_t secs_per_normal_year = 365 * secs_per_day;
    const int32_t secs_per_leap_year = secs_per_normal_year + secs_per_day;

    // the GPS epoch is 06.01.1980 00:00, i.e. midnight 5. / 6. January 1980
    // -> seconds since then
    const int32_t secs_since_gps_epoch = gps_week * secs_per_week + gps_tow;

    // find year, consider leap years
    bool is_leap_year;
    int32_t remaining_secs = secs_since_gps_epoch + 5 * secs_per_day;
    for (int32_t y = 1980; true; y++)
        {
            is_leap_year = y % 4 == 0 && (y % 100 != 0 || y % 400 == 0);
            int32_t secs_in_year_y = is_leap_year ? secs_per_leap_year : secs_per_normal_year;

            if (secs_in_year_y <= remaining_secs)
                {
                    remaining_secs -= secs_in_year_y;
                }
            else
                {
                    year = y;
                    // std::cout << "year: year=" << year << " secs_in_year_y="<< secs_in_year_y << " remaining_secs="<< remaining_secs << '\n';
                    break;
                }
            // std::cout << "year: y=" << y << " secs_in_year_y="<< secs_in_year_y << " remaining_secs="<< remaining_secs << '\n';
        }

    // find month
    for (int32_t m = 1; true; m++)
        {
            int32_t secs_in_month_m = days_per_month[m - 1] * secs_per_day;
            if (is_leap_year && m == 2)  // consider February of leap year
                {
                    secs_in_month_m += secs_per_day;
                }

            if (secs_in_month_m <= remaining_secs)
                {
                    remaining_secs -= secs_in_month_m;
                }
            else
                {
                    month = m;
                    // std::cout << "month: month=" << month << " secs_in_month_m="<< secs_in_month_m << " remaining_secs="<< remaining_secs << '\n';
                    break;
                }
            // std::cout << "month: m=" << m << " secs_in_month_m="<< secs_in_month_m << " remaining_secs="<< remaining_secs << '\n';
        }

    day = remaining_secs / secs_per_day + 1;
    remaining_secs = remaining_secs % secs_per_day;

    hour = remaining_secs / (60 * 60);
    remaining_secs = remaining_secs % (60 * 60);

    minute = remaining_secs / 60;
    second = remaining_secs % 60;
}


boost::posix_time::ptime Rinex_Printer::compute_UTC_time(const Gps_Navigation_Message& nav_msg) const
{
    // if we are processing a file -> wait to leap second to resolve the ambiguity else take the week from the local system time
    // idea: resolve the ambiguity with the leap second
    const double utc_t = nav_msg.utc_time(nav_msg.get_TOW());
    return gps_time_to_ptime(adjgpsweek(nav_msg.get_GPS_week(), d_ref_gps_week), utc_t);
}


boost::posix_time::ptime Rinex_Printer::compute_BDS_time(const Beidou_Dnav_Ephemeris& eph, double obs_time) const
{
    // BeiDou observation epochs use BDT, so no UTC leap-second adjustment is needed here.
    const double bds_t = obs_time;
    const boost::posix_time::time_duration t = boost::posix_time::milliseconds(static_cast<int64_t>((bds_t + 604800 * static_cast<double>(eph.WN % 8192)) * 1000));
    boost::posix_time::ptime p_time(boost::gregorian::date(2006, 1, 1), t);
    return p_time;
}


boost::posix_time::ptime Rinex_Printer::compute_BDS_time(const Beidou_Cnav1_Ephemeris& eph, double obs_time) const
{
    const double bds_t = obs_time;
    const boost::posix_time::time_duration t = boost::posix_time::milliseconds(static_cast<int64_t>((bds_t + 604800 * static_cast<double>(eph.WN % 8192)) * 1000));
    boost::posix_time::ptime p_time(boost::gregorian::date(2006, 1, 1), t);
    return p_time;
}


boost::posix_time::ptime Rinex_Printer::compute_GPS_time(const Gps_Ephemeris& eph, double obs_time) const
{
    // The RINEX v2.11 v3.00 format uses GPS time for the observations epoch, not UTC time, thus, no leap seconds needed here.
    // (see Section 3 in ftp://igs.org/pub/data/format/rinex211.txt)
    // (see Pag. 17 in ftp://igs.org/pub/data/format/rinex300.pdf)
    // No time correction here, since it will be done in the PVT processor
    // the broadcast week number is that of the transmission
    const int32_t gps_week = adjgpsweek(eph.WN, d_ref_gps_week) + reference_week_offset(obs_time, static_cast<double>(eph.tow));

    return gps_time_to_ptime(gps_week, obs_time);
}


boost::posix_time::ptime Rinex_Printer::compute_GPS_time(const Gps_CNAV_Ephemeris& eph, double obs_time) const
{
    // The RINEX v2.11 v3.00 format uses GPS time for the observations epoch, not UTC time, thus, no leap seconds needed here.
    // (see Section 3 in ftp://igs.org/pub/data/format/rinex211.txt)
    // (see Pag. 17 in ftp://igs.org/pub/data/format/rinex300.pdf)
    // --??? No time correction here, since it will be done in the RINEX processor
    return gps_time_to_ptime(eph.WN + reference_week_offset(obs_time, static_cast<double>(eph.tow)), obs_time);
}


boost::posix_time::ptime Rinex_Printer::compute_Galileo_time(const Galileo_Ephemeris& eph, double obs_time) const
{
    // The RINEX v2.11 v3.00 format uses Galileo time for the observations epoch, not UTC time, thus, no leap seconds needed here.
    // (see Pag. 17 in ftp://igs.org/pub/data/format/rinex301.pdf)
    // --??? No time correction here, since it will be done in the RINEX processor
    const double galileo_t = obs_time;
    const int32_t week = eph.WN + reference_week_offset(obs_time, static_cast<double>(eph.tow));
    const boost::posix_time::time_duration t = boost::posix_time::milliseconds(static_cast<int64_t>((galileo_t + 604800 * static_cast<double>(week)) * 1000));  //
    boost::posix_time::ptime p_time(boost::gregorian::date(1999, 8, 22), t);
    return p_time;
}


boost::posix_time::ptime Rinex_Printer::compute_UTC_time(const Glonass_Gnav_Ephemeris& eph, double obs_time) const
{
    double tod = 0.0;
    const double glot2utc = 3 * 3600;
    double obs_time_glot = 0.0;
    int32_t i = 0;
    int J = 0;
    if (eph.d_N_T >= 1 && eph.d_N_T <= 366)
        {
            J = 1;
        }
    else if (eph.d_N_T >= 367 && eph.d_N_T <= 731)
        {
            J = 2;
        }
    else if (eph.d_N_T >= 732 && eph.d_N_T <= 1096)
        {
            J = 3;
        }
    else if (eph.d_N_T >= 1097 && eph.d_N_T <= 1461)
        {
            J = 4;
        }

    // Get observation time in nearly GLONASS time. Correction for leap seconds done at the end
    obs_time_glot = obs_time + glot2utc;

    // Get seconds of day in glonass time
    tod = fmod(obs_time_glot, 86400);

    // Form date and time duration types. The date is taken from the ephemeris,
    // so it must be adjusted if the observation time has crossed a GLONASS day
    // boundary after the ephemeris reference time
    const boost::posix_time::time_duration t1(0, 0, tod);
    const boost::gregorian::date d1(eph.d_yr - J + 1.0, 1, 1);
    boost::gregorian::days d2(eph.d_N_T - 1);
    if (tod - eph.d_t_b > 43200.0)
        {
            d2 = boost::gregorian::days(eph.d_N_T - 2);
        }
    else if (tod - eph.d_t_b < -43200.0)
        {
            d2 = boost::gregorian::days(eph.d_N_T);
        }
    const boost::posix_time::ptime glo_time(d1 + d2, t1);

    // Convert to utc
    const boost::posix_time::time_duration t2(0, 0, glot2utc);
    boost::posix_time::ptime utc_time = glo_time - t2;

    // Adjust for leap second correction
    for (i = 0; GLONASS_LEAP_SECONDS[i][0] > 0; i++)
        {
            const boost::posix_time::time_duration t3(GLONASS_LEAP_SECONDS[i][3], GLONASS_LEAP_SECONDS[i][4], GLONASS_LEAP_SECONDS[i][5]);
            const boost::gregorian::date d3(GLONASS_LEAP_SECONDS[i][0], GLONASS_LEAP_SECONDS[i][1], GLONASS_LEAP_SECONDS[i][2]);
            const boost::posix_time::ptime ls_time(d3, t3);
            if (utc_time >= ls_time)
                {
                    // We subtract the leap second when going from gpst to utc, values store as negatives
                    utc_time = utc_time + boost::posix_time::time_duration(0, 0, GLONASS_LEAP_SECONDS[i][6]);
                    break;
                }
        }

    return utc_time;
}


/*

enum RINEX_enumMarkerType {
    GEODETIC,      //!< GEODETIC Earth-fixed, high-precision monumentation
    NON_GEODETIC,  //!< NON_GEODETIC Earth-fixed, low-precision monumentation
    SPACEBORNE,    //!< SPACEBORNE Orbiting space vehicle
    AIRBORNE ,     //!< AIRBORNE Aircraft, balloon, etc.
    WATER_CRAFT,   //!< WATER_CRAFT Mobile water craft
    GROUND_CRAFT,  //!< GROUND_CRAFT Mobile terrestrial vehicle
    FIXED_BUOY,    //!< FIXED_BUOY "Fixed" on water surface
    FLOATING_BUOY, //!< FLOATING_BUOY Floating on water surface
    FLOATING_ICE,  //!< FLOATING_ICE Floating ice sheet, etc.
    GLACIER,       //!< GLACIER "Fixed" on a glacier
    BALLISTIC,     //!< BALLISTIC Rockets, shells, etc
    ANIMAL,        //!< ANIMAL Animal carrying a receiver
    HUMAN          //!< HUMAN Human being
};

 */
