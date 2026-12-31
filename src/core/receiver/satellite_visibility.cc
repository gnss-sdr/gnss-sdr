/*!
 * \file satellite_visibility.cc
 * \brief Runtime satellite-visibility tracking for acquisition search
 * prioritization.
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * SPDX-FileCopyrightText: 2026 (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */

#include "satellite_visibility.h"
#include "Beidou_CNAV2.h"
#include "GLONASS_L1_L2_CA.h"     // for GLONASS_PRN
#include "GNSS_MATH_CONSTANTS.h"  // for D2R, SPEED_OF_LIGHT_M_S
#include "agnss_ref_location.h"   // for parse_agnss_ref_location
#include "agnss_ref_time.h"       // for parse_agnss_ref_utc_time
#include "configuration_interface.h"
#include "geofunctions.h"
#include "gnss_frequencies.h"  // for SIGNAL_FREQ_MAP
#include "gnss_synchro.h"
#include "monitor_pvt.h"
#include "pvt_interface.h"
#include "qzss.h"
#include "rtklib_conversions.h"  // for alm_to_rtklib, eph_to_rtklib
#include "rtklib_ephemeris.h"    // for alm2pos, eph2pos, glorbit
#include "rtklib_rtkcmn.h"       // for utc2gpst, gpst2time
#include <algorithm>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <limits>
#include <sstream>
#include <vector>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

namespace
{
// Keeps (search_ratio_ + 1) clear of uint32_t overflow in
// GNSSFlowgraph::pop_by_visibility()'s counter modulo.
constexpr uint32_t kMaxSearchRatio = 1000000U;

// Tick() calls between DataChanged() runs, which copy every ephemeris/almanac map.
constexpr int kDataCheckEveryNTicks = 20;

// Permit the normal 500 ms PVT cadence, but do not retain a one-bin
// velocity/clock estimate through a solution outage.
constexpr double kMaxDopplerFixAgeS = 1.0;

// Bound of (satellite speed) / (receiver-satellite range), in 1/s: about 4 km/s
// over the 19100 km altitude of the lowest constellation (GLONASS) at zenith.
// About 1.1 Hz of geometric Doppler per kilometer of position error in L1.
constexpr double kMaxLineOfSightRotationRate = 4000.0 / 19.1e6;

// Learning of the oscillator offset before the first fix: satellites that
// must agree, largest spread among them, and margin added to that spread
constexpr size_t kClockLearningMinSatellites = 2;
constexpr double kClockLearningMaxSpreadPpm = 0.3;
constexpr double kClockLearningMarginPpm = 0.1;

// Integration step of the GLONASS ephemeris orbit model, as in RTKLIB's
// geph2pos().
constexpr double kGlonassIntegrationStepS = 60.0;

// Half-width of the central difference used to derive a satellite velocity
// from position-only orbit models (GLONASS almanac, RTKLIB eph2pos/alm2pos).
constexpr double kVelocityHalfStepS = 0.5;


// Position at offset 0 and velocity by central difference of a position-only
// orbit model. position_at(offset_s, position_m) must return false on failure.
template <typename PositionAt>
bool position_and_velocity(const PositionAt& position_at,
    std::array<double, 3>& position_m, std::array<double, 3>& velocity_mps)
{
    std::array<double, 3> before{};
    std::array<double, 3> after{};
    if (!position_at(0.0, position_m) || !position_at(-kVelocityHalfStepS, before) || !position_at(kVelocityHalfStepS, after))
        {
            return false;
        }
    for (int i = 0; i < 3; i++)
        {
            velocity_mps[i] = (after[i] - before[i]) / (2.0 * kVelocityHalfStepS);
        }
    return true;
}


// Geometric Doppler, in Hz, from satellite and receiver ECEF states.
bool range_rate_doppler_hz(const std::array<double, 3>& sat_pos_m, const std::array<double, 3>& sat_vel_mps,
    const std::array<double, 3>& rx_pos_m, const std::array<double, 3>& rx_vel_mps, double carrier_freq_hz,
    double& doppler_hz)
{
    double range_m = 0.0;
    double range_rate_mps = 0.0;
    for (int i = 0; i < 3; i++)
        {
            const double los = sat_pos_m[i] - rx_pos_m[i];
            range_m += los * los;
            range_rate_mps += (sat_vel_mps[i] - rx_vel_mps[i]) * los;
        }
    range_m = std::sqrt(range_m);
    if (!std::isfinite(range_m) || range_m <= 0.0 || !std::isfinite(range_rate_mps))
        {
            return false;
        }
    doppler_hz = -range_rate_mps / range_m / SPEED_OF_LIGHT_M_S * carrier_freq_hz;
    return true;
}


// RTKLIB can return without writing a position when propagation fails.
bool beidou_ephemeris_position(const gtime_t& time, const eph_t& ephemeris,
    std::array<double, 3>& position)
{
    position.fill(std::numeric_limits<double>::quiet_NaN());
    double clock_bias_s;
    double variance_m2;
    eph2pos(time, &ephemeris, position.data(), &clock_bias_s, &variance_m2);
    return std::all_of(position.cbegin(), position.cend(), [](double value) { return std::isfinite(value); });
}


bool beidou_almanac_position(const gtime_t& time, const alm_t& almanac,
    double max_age_s, std::array<double, 3>& position)
{
    const double age = timediff(time, almanac.toa);
    if (!std::isfinite(age) || std::abs(age) > max_age_s ||
        !std::isfinite(almanac.A) || almanac.A <= 0.0 ||
        !std::isfinite(almanac.e) || almanac.e < 0.0 || almanac.e >= 1.0)
        {
            return false;
        }
    position.fill(std::numeric_limits<double>::quiet_NaN());
    double clock_bias_s;
    alm2pos(time, &almanac, position.data(), &clock_bias_s);
    return std::all_of(position.cbegin(), position.cend(), [](double value) { return std::isfinite(value); });
}


std::map<uint32_t, eph_t> select_beidou_ephemerides(const std::shared_ptr<PvtInterface>& pvt_ptr,
    const gtime_t& gps_gtime, const std::set<std::pair<std::string, uint32_t>>* only_prns)
{
    // Use the fresh orbit closest to the query epoch. Equal-age records keep
    // DNAV, then CNAV1, then CNAV2 priority, regardless of telemetry arrival
    // order. Fall back to almanac when no fresh ephemeris exists.
    std::map<uint32_t, eph_t> bds_eph_map;
    const auto add_bds_ephemeris = [&](uint32_t prn, const eph_t& ephemeris) {
        if (only_prns != nullptr && only_prns->count(std::make_pair(std::string("Beidou"), prn)) == 0)
            {
                return;
            }
        const double age = timediff(gps_gtime, ephemeris.toe);
        if (!std::isfinite(age) || std::abs(age) > MAXDTOE_BDS ||
            !std::isfinite(ephemeris.A) || ephemeris.A <= 0.0 ||
            !std::isfinite(ephemeris.e) || ephemeris.e < 0.0 || ephemeris.e >= 1.0)
            {
                return;
            }
        std::array<double, 3> position;
        if (!beidou_ephemeris_position(gps_gtime, ephemeris, position))
            {
                return;
            }
        const auto previous = bds_eph_map.find(prn);
        if (previous == bds_eph_map.cend() ||
            std::abs(age) < std::abs(timediff(gps_gtime, previous->second.toe)))
            {
                bds_eph_map[prn] = ephemeris;
            }
    };
    for (const auto& entry : pvt_ptr->get_beidou_dnav_ephemeris())
        {
            add_bds_ephemeris(entry.second.PRN, eph_to_rtklib(entry.second));
        }
    const std::array<std::map<int, Beidou_Cnav1_Ephemeris>, 2> bds_cnav_maps{
        {pvt_ptr->get_beidou_cnav1_ephemeris(), pvt_ptr->get_beidou_cnav2_ephemeris()}};
    for (size_t source = 0; source < bds_cnav_maps.size(); ++source)
        {
            const int expected_source = source == 0 ? BDS_EPH_SOURCE_CNAV1 : BDS_EPH_SOURCE_CNAV2;
            for (const auto& entry : bds_cnav_maps[source])
                {
                    const auto& ephemeris = entry.second;
                    if (ephemeris.sig_type == expected_source &&
                        (ephemeris.sat_type == 2 || ephemeris.sat_type == 3))
                        {
                            add_bds_ephemeris(ephemeris.PRN, eph_to_rtklib(ephemeris));
                        }
                }
        }
    return bds_eph_map;
}


// Same state propagation as RTKLIB's geph2pos(), keeping the velocity that
// geph2pos() discards. Both are PZ-90 Earth-fixed.
void glonass_ephemeris_pos_vel(const gtime_t& time, const geph_t& geph,
    std::array<double, 3>& position_m, std::array<double, 3>& velocity_mps)
{
    double t = timediff(time, geph.toe);
    std::array<double, 6> x{};
    for (int i = 0; i < 3; i++)
        {
            x[i] = geph.pos[i];
            x[i + 3] = geph.vel[i];
        }
    double tt = t < 0.0 ? -kGlonassIntegrationStepS : kGlonassIntegrationStepS;
    while (std::fabs(t) > 1e-9)
        {
            if (std::fabs(t) < kGlonassIntegrationStepS)
                {
                    tt = t;
                }
            glorbit(tt, x.data(), geph.acc);
            t -= tt;
        }
    for (int i = 0; i < 3; i++)
        {
            position_m[i] = x[i];
            velocity_mps[i] = x[i + 3];
        }
}
}  // namespace


SatelliteVisibility::SatelliteVisibility(const std::shared_ptr<ConfigurationInterface>& configuration)
    : enabled_(configuration->property("GNSS-SDR.enable_visibility_aware_search", false)),
      search_ratio_(std::min(configuration->property("GNSS-SDR.visible_vs_mayvisible_search_ratio", 3U), kMaxSearchRatio)),
      // Satellites move negligibly over minutes; fast reaction comes from the
      // event-driven triggers (data arrival, movement, expiry), not polling.
      recompute_interval_s_(configuration->property("GNSS-SDR.visibility_recompute_interval_s", 120.0)),
      elevation_mask_deg_(configuration->property("GNSS-SDR.search_elevation_mask", 0.0)),
      position_threshold_m_(configuration->property("GNSS-SDR.visibility_recompute_position_threshold_m", 1000.0)),
      // Maximum absolute age of the resolved almanac epoch. Default: 3 days.
      almanac_max_age_s_(configuration->property("GNSS-SDR.visibility_almanac_max_age_s", 259200.0)),
      glonass_strict_health_(configuration->property("PVT.glonass_strict_health", true)),
      have_agnss_reference_(false),
      agnss_ref_lat_deg_(0.0),
      agnss_ref_lon_deg_(0.0),
      agnss_ref_position_uncertainty_m_(0.0),
      agnss_ref_receiver_time_s_(0.0),
      agnss_ref_location_configured_(false),
      agnss_ref_time_configured_(false),
      doppler_prediction_before_fix_(configuration->property("GNSS-SDR.doppler_prediction_before_fix", false)),
      clock_frequency_offset_ppm_(configuration->property("GNSS-SDR.clock_frequency_offset_ppm", 0.0)),
      clock_frequency_max_error_ppm_(configuration->property("GNSS-SDR.clock_frequency_max_error_ppm", std::numeric_limits<double>::quiet_NaN())),
      receiver_max_velocity_m_s_(configuration->property("GNSS-SDR.receiver_max_velocity_m_s", std::numeric_limits<double>::quiet_NaN())),
      have_doppler_uncertainty_budget_(configuration->is_present("GNSS-SDR.clock_frequency_max_error_ppm") &&
                                       configuration->is_present("GNSS-SDR.receiver_max_velocity_m_s") &&
                                       std::isfinite(clock_frequency_max_error_ppm_) && clock_frequency_max_error_ppm_ >= 0.0 &&
                                       std::isfinite(receiver_max_velocity_m_s_) && receiver_max_velocity_m_s_ >= 0.0),
      last_recompute_rx_time_s_(-1.0e9),
      last_recompute_r_eb_e_(arma::vec{0.0, 0.0, 0.0}),
      next_expiry_deadline_rx_time_(std::numeric_limits<double>::infinity()),
      ticks_since_data_check_(kDataCheckEveryNTicks),
      last_fix_valid_(false),
      first_data_check_(true)
{
    // Parsing shared with ControlThread::init(); an empty AGNSS_ref_utc_time
    // means wall-clock time.
    const Agnss_Ref_Location parsed_location = parse_agnss_ref_location(
        configuration->property("GNSS-SDR.AGNSS_ref_location", std::string("")));
    have_agnss_reference_ = parsed_location.valid;
    agnss_ref_location_configured_ = parsed_location.valid;
    agnss_ref_lat_deg_ = parsed_location.lat;
    agnss_ref_lon_deg_ = parsed_location.lon;

    const std::string ref_time_str = configuration->property("GNSS-SDR.AGNSS_ref_utc_time", std::string(""));
    const Agnss_Ref_Time parsed_time = parse_agnss_ref_utc_time(ref_time_str);
    // An empty or malformed string falls back to wall-clock time, which a
    // server time may replace.
    agnss_ref_time_configured_ = parsed_time.valid && !ref_time_str.empty();
    gtime_t utc_gtime{};
    utc_gtime.time = parsed_time.valid ? static_cast<time_t>(parsed_time.seconds) : std::time(nullptr);
    agnss_ref_gps_time_ = utc2gpst(utc_gtime);

    // Same GNSS-SDR.<System>_banned_prns parsing as GNSSFlowgraph::set_signals_list().
    for (const std::string system : {"GPS", "Galileo", "Beidou", "Glonass", "QZSS"})
        {
            const auto sv_banned = configuration->property("GNSS-SDR." + system + "_banned_prns", std::string(""));
            if (sv_banned.empty())
                {
                    continue;
                }
            std::stringstream ss(sv_banned);
            while (ss.good())
                {
                    std::string substr;
                    std::getline(ss, substr, ',');
                    try
                        {
                            banned_.emplace(system, static_cast<uint32_t>(std::stoi(substr)));
                        }
                    catch (const std::invalid_argument& ia)
                        {
                            LOG(WARNING) << "Invalid argument at GNSS-SDR." << system << "_banned_prns configuration parameter: " << ia.what();
                        }
                    catch (const std::out_of_range& oor)
                        {
                            LOG(WARNING) << "Out of range at GNSS-SDR." << system << "_banned_prns configuration parameter: " << oor.what();
                        }
                }
        }

    // Signal codes per system, as in gnss_block_factory.cc's signal_mapping.
    static const std::map<std::string, std::vector<std::string>> system_signals{
        {"GPS", {"1C", "1S", "2S", "L5"}},
        {"Galileo", {"1B", "5X", "E6", "7X"}},
        {"Beidou", {"B1", "1D", "B3", "5D"}},
        {"Glonass", {"1G", "2G"}},
        {"QZSS", {"J1", "J5"}}};
    for (const auto& entry : system_signals)
        {
            for (const auto& signal : entry.second)
                {
                    if (configuration->property("Channels_" + signal + ".count", 0) > 0)
                        {
                            configured_systems_.insert(entry.first);
                            break;
                        }
                }
        }
}


std::vector<std::pair<int, Gnss_Satellite>> compute_visible_satellites(
    const std::shared_ptr<PvtInterface>& pvt_ptr,
    const gtime_t& gps_gtime,
    const arma::vec& r_eb_e,
    double elevation_mask_deg,
    std::vector<std::pair<int, Gnss_Satellite>>* below_mask_out,
    double almanac_max_age_s,
    double* seconds_until_next_expiry_out,
    const std::set<std::pair<std::string, uint32_t>>* only_prns,
    bool glonass_strict_health,
    std::set<std::pair<std::string, uint32_t>>* unhealthy_out)
{
    std::vector<std::pair<int, Gnss_Satellite>> available_satellites;
    // Truncated week fields (GPS ephemeris WN mod 1024, GPS/Galileo almanac
    // WNa) are resolved against the query epoch's own week: always available
    // and near-correct, unlike a config-supplied reference week.
    int ref_gps_week = 0;
    time2gpst(gps_gtime, &ref_gps_week);
    if (seconds_until_next_expiry_out != nullptr)
        {
            *seconds_until_next_expiry_out = std::numeric_limits<double>::infinity();
        }
    auto note_freshness = [&](double age, double max_age_s) {
        if (seconds_until_next_expiry_out != nullptr && std::isfinite(max_age_s))
            {
                *seconds_until_next_expiry_out = std::min(*seconds_until_next_expiry_out, max_age_s - age);
            }
    };
    // Unhealthy satellites, wherever they are, apart from those below the mask
    auto note_unhealthy = [&](bool healthy, const Gnss_Satellite& satellite) {
        if (!healthy && unhealthy_out != nullptr)
            {
                unhealthy_out->emplace(satellite.get_system(), satellite.get_PRN());
            }
    };
    // PRNs already classified by ephemeris (either way). Almanac loops skip
    // them, so a satellite never lands in both available_satellites and
    // *below_mask_out.
    std::vector<unsigned int> handled_gps;
    std::vector<unsigned int> handled_gal;
    std::vector<unsigned int> handled_bds;

    const std::map<int, Gps_Ephemeris> gps_eph_map = pvt_ptr->get_gps_ephemeris();
    for (const auto& it : gps_eph_map)
        {
            const std::string system = (it.second.PRN >= MINPRNQZS && it.second.PRN <= MAXPRNQZS) ? "QZSS" : "GPS";
            if (only_prns != nullptr && only_prns->count(std::make_pair(system, it.second.PRN)) == 0)
                {
                    continue;
                }
            const eph_t rtklib_eph = eph_to_rtklib(it.second, ref_gps_week);
            const double age = timediff(gps_gtime, rtklib_eph.toe);
            if (std::abs(age) > MAXDTOE)
                {
                    continue;  // stale -- treat as if no ephemeris exists; almanac may still classify it
                }
            note_freshness(age, MAXDTOE);
            std::array<double, 3> r_sat{};
            double clock_bias_s;
            double sat_pos_variance_m2;
            eph2pos(gps_gtime, &rtklib_eph, r_sat.data(), &clock_bias_s,
                &sat_pos_variance_m2);
            double Az;
            double El;
            double dist_m;
            const arma::vec r_sat_eb_e = arma::vec{r_sat[0], r_sat[1], r_sat[2]};
            const arma::vec dx = r_sat_eb_e - r_eb_e;
            topocent(&Az, &El, &dist_m, r_eb_e, dx);
            handled_gps.push_back(it.second.PRN);
            // Unhealthy is treated like below-mask, not like "no data".
            note_unhealthy(it.second.SV_health == 0, Gnss_Satellite(system, it.second.PRN));
            if (El > elevation_mask_deg && it.second.SV_health == 0)
                {
                    LOG(INFO) << "Using " << system << " Ephemeris: Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    available_satellites.emplace_back(floor(El),
                        (Gnss_Satellite(system, it.second.PRN)));
                }
            else if (below_mask_out != nullptr)
                {
                    LOG(INFO) << "Using " << system << " Ephemeris (excluded): Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    below_mask_out->emplace_back(floor(El), Gnss_Satellite(system, it.second.PRN));
                }
        }

    const std::map<int, Gps_CNAV_Ephemeris> qzss_cnav_map = pvt_ptr->get_gps_cnav_ephemeris();
    for (const auto& it : qzss_cnav_map)
        {
            if (it.second.PRN < MINPRNQZS || it.second.PRN > MAXPRNQZS ||
                std::find(handled_gps.begin(), handled_gps.end(), it.second.PRN) != handled_gps.end())
                {
                    continue;
                }
            const std::string system("QZSS");
            if (only_prns != nullptr && only_prns->count(std::make_pair(system, it.second.PRN)) == 0)
                {
                    continue;
                }
            const eph_t rtklib_eph = eph_to_rtklib(it.second);
            const double age = timediff(gps_gtime, rtklib_eph.toe);
            if (std::abs(age) > MAXDTOE_QZS)
                {
                    continue;  // stale -- treat as if no ephemeris exists; almanac may still classify it
                }
            note_freshness(age, MAXDTOE_QZS);
            std::array<double, 3> r_sat{};
            double clock_bias_s;
            double sat_pos_variance_m2;
            eph2pos(gps_gtime, &rtklib_eph, r_sat.data(), &clock_bias_s,
                &sat_pos_variance_m2);
            double Az;
            double El;
            double dist_m;
            const arma::vec r_sat_eb_e = arma::vec{r_sat[0], r_sat[1], r_sat[2]};
            const arma::vec dx = r_sat_eb_e - r_eb_e;
            topocent(&Az, &El, &dist_m, r_eb_e, dx);
            handled_gps.push_back(it.second.PRN);
            // Unhealthy is treated like below-mask, not like "no data".
            note_unhealthy(it.second.signal_health == 0, Gnss_Satellite(system, it.second.PRN));
            if (El > elevation_mask_deg && it.second.signal_health == 0)
                {
                    LOG(INFO) << "Using " << system << " CNAV ephemeris: Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    available_satellites.emplace_back(floor(El),
                        (Gnss_Satellite(system, it.second.PRN)));
                }
            else if (below_mask_out != nullptr)
                {
                    LOG(INFO) << "Using " << system << " CNAV ephemeris (excluded): Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    below_mask_out->emplace_back(floor(El), Gnss_Satellite(system, it.second.PRN));
                }
        }

    const std::map<int, Galileo_Ephemeris> gal_eph_map = pvt_ptr->get_galileo_ephemeris();
    for (const auto& it : gal_eph_map)
        {
            if (only_prns != nullptr && only_prns->count(std::make_pair(std::string("Galileo"), it.second.PRN)) == 0)
                {
                    continue;
                }
            const eph_t rtklib_eph = eph_to_rtklib(it.second);
            const double age = timediff(gps_gtime, rtklib_eph.toe);
            if (std::abs(age) > MAXDTOE_GAL)
                {
                    continue;  // stale -- treat as if no ephemeris exists; almanac may still classify it
                }
            note_freshness(age, MAXDTOE_GAL);
            std::array<double, 3> r_sat{};
            double clock_bias_s;
            double sat_pos_variance_m2;
            eph2pos(gps_gtime, &rtklib_eph, r_sat.data(), &clock_bias_s,
                &sat_pos_variance_m2);
            double Az;
            double El;
            double dist_m;
            const arma::vec r_sat_eb_e = arma::vec{r_sat[0], r_sat[1], r_sat[2]};
            const arma::vec dx = r_sat_eb_e - r_eb_e;
            topocent(&Az, &El, &dist_m, r_eb_e, dx);
            handled_gal.push_back(it.second.PRN);
            // E1B_HS gates the whole satellite: 1B initiates the search and
            // 5X is only searched once 1B is tracked.
            note_unhealthy(it.second.E1B_HS == 0, Gnss_Satellite(std::string("Galileo"), it.second.PRN));
            if (El > elevation_mask_deg && it.second.E1B_HS == 0)
                {
                    LOG(INFO) << "Using Galileo Ephemeris: Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    available_satellites.emplace_back(floor(El),
                        (Gnss_Satellite(std::string("Galileo"), it.second.PRN)));
                }
            else if (below_mask_out != nullptr)
                {
                    LOG(INFO) << "Using Galileo Ephemeris (excluded): Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    below_mask_out->emplace_back(floor(El), Gnss_Satellite(std::string("Galileo"), it.second.PRN));
                }
        }

    const auto bds_eph_map = select_beidou_ephemerides(pvt_ptr, gps_gtime, only_prns);
    for (const auto& it : bds_eph_map)
        {
            const eph_t& rtklib_eph = it.second;
            std::array<double, 3> r_sat{};
            if (!beidou_ephemeris_position(gps_gtime, rtklib_eph, r_sat))
                {
                    continue;
                }
            double Az;
            double El;
            double dist_m;
            const arma::vec r_sat_eb_e = arma::vec{r_sat[0], r_sat[1], r_sat[2]};
            const arma::vec dx = r_sat_eb_e - r_eb_e;
            topocent(&Az, &El, &dist_m, r_eb_e, dx);
            if (!std::isfinite(El))
                {
                    continue;
                }
            note_freshness(timediff(gps_gtime, rtklib_eph.toe), MAXDTOE_BDS);
            handled_bds.push_back(it.first);
            note_unhealthy(rtklib_eph.svh == 0, Gnss_Satellite(std::string("Beidou"), it.first));
            if (El > elevation_mask_deg && rtklib_eph.svh == 0)
                {
                    LOG(INFO) << "Using BeiDou Ephemeris (source " << rtklib_eph.code << "): Sat " << it.first << " Az: " << Az << " El: " << El;
                    available_satellites.emplace_back(floor(El), Gnss_Satellite(std::string("Beidou"), it.first));
                }
            else if (below_mask_out != nullptr)
                {
                    LOG(INFO) << "Using BeiDou Ephemeris (source " << rtklib_eph.code << ", excluded): Sat " << it.first << " Az: " << Az << " El: " << El;
                    below_mask_out->emplace_back(floor(El), Gnss_Satellite(std::string("Beidou"), it.first));
                }
        }

    const auto glonass_utc = pvt_ptr->get_glonass_utc_model();
    std::set<uint32_t> handled_glonass;
    for (const auto& it : pvt_ptr->get_glonass_ephemeris())
        {
            const auto& ephemeris = it.second;
            if (only_prns != nullptr && only_prns->count(std::make_pair(std::string("Glonass"), ephemeris.PRN)) == 0)
                {
                    continue;
                }
            if (ephemeris.d_N_T < 1.0 || ephemeris.d_N_T > 1461.0 || ephemeris.d_yr < 1996.0)
                {
                    continue;
                }
            const auto geph = eph_to_rtklib(ephemeris, glonass_utc, glonass_strict_health);
            const double age = timediff(gps_gtime, geph.toe);
            if (std::abs(age) > MAXDTOE_GLO)
                {
                    continue;
                }
            std::array<double, 3> position{};
            double clock_bias;
            double variance;
            geph2pos(gps_gtime, &geph, position.data(), &clock_bias, &variance);
            if (!std::isfinite(position[0]) || !std::isfinite(position[1]) || !std::isfinite(position[2]) ||
                std::hypot(std::hypot(position[0], position[1]), position[2]) < 6378136.0)
                {
                    continue;
                }
            note_freshness(age, MAXDTOE_GLO);
            handled_glonass.insert(ephemeris.PRN);
            double azimuth;
            double elevation;
            double distance;
            topocent(&azimuth, &elevation, &distance, r_eb_e, arma::vec{position[0], position[1], position[2]} - r_eb_e);
            const auto entry = std::make_pair(static_cast<int>(std::floor(elevation)), Gnss_Satellite("Glonass", ephemeris.PRN));
            note_unhealthy(geph.svh == 0, entry.second);
            if (elevation > elevation_mask_deg && geph.svh == 0)
                {
                    available_satellites.push_back(entry);
                }
            else if (below_mask_out != nullptr)
                {
                    below_mask_out->push_back(entry);
                }
        }
    for (const auto& it : pvt_ptr->get_glonass_almanac())
        {
            const auto& almanac = it.second;
            if (handled_glonass.count(almanac.PRN) != 0 ||
                (only_prns != nullptr && only_prns->count(std::make_pair(std::string("Glonass"), almanac.PRN)) == 0))
                {
                    continue;
                }
            const auto epoch = glonass_almanac_epoch(almanac);
            const double age = timediff(gps_gtime, epoch);
            if (epoch.time == 0 || std::abs(age) > almanac_max_age_s)
                {
                    continue;
                }
            std::array<double, 3> position{};
            if (!almanac.satellite_position(timediff(gpst2utc(gps_gtime), gpst2utc(epoch)), position))
                {
                    continue;
                }
            note_freshness(age, almanac_max_age_s);
            double azimuth;
            double elevation;
            double distance;
            topocent(&azimuth, &elevation, &distance, r_eb_e, arma::vec{position[0], position[1], position[2]} - r_eb_e);
            const auto entry = std::make_pair(static_cast<int>(std::floor(elevation)), Gnss_Satellite("Glonass", almanac.PRN));
            // ICD Table 5.1: Cn=1 is operational; ln=1 indicates malfunction.
            note_unhealthy((almanac.d_C_n && !almanac.d_l_n), entry.second);
            if (elevation > elevation_mask_deg && almanac.d_C_n && !almanac.d_l_n)
                {
                    available_satellites.push_back(entry);
                }
            else if (below_mask_out != nullptr)
                {
                    below_mask_out->push_back(entry);
                }
        }

    const std::map<int, Gps_Almanac> gps_alm_map = pvt_ptr->get_gps_almanac();
    for (const auto& it : gps_alm_map)
        {
            const std::string system = (it.second.PRN >= MINPRNQZS && it.second.PRN <= MAXPRNQZS) ? "QZSS" : "GPS";
            if (only_prns != nullptr && only_prns->count(std::make_pair(system, it.second.PRN)) == 0)
                {
                    continue;
                }
            if (std::find(handled_gps.begin(), handled_gps.end(), it.second.PRN) != handled_gps.end())
                {
                    continue;  // ephemeris already classified this PRN
                }
            const alm_t rtklib_alm = alm_to_rtklib(it.second, ref_gps_week);
            const double age = timediff(gps_gtime, rtklib_alm.toa);
            if (std::abs(age) > almanac_max_age_s)
                {
                    continue;  // stale -- treat as if no almanac exists for this PRN either
                }
            note_freshness(age, almanac_max_age_s);
            std::array<double, 3> r_sat{};
            double clock_bias_s;
            // gps_gtime and rtklib_alm.toa are both absolute epochs; a
            // seconds-of-week query time here would corrupt tk in alm2pos().
            alm2pos(gps_gtime, &rtklib_alm, r_sat.data(), &clock_bias_s);
            double Az;
            double El;
            double dist_m;
            const arma::vec r_sat_eb_e = arma::vec{r_sat[0], r_sat[1], r_sat[2]};
            const arma::vec dx = r_sat_eb_e - r_eb_e;
            topocent(&Az, &El, &dist_m, r_eb_e, dx);
            note_unhealthy(it.second.SV_health == 0, Gnss_Satellite(system, it.second.PRN));
            if (El > elevation_mask_deg && it.second.SV_health == 0)
                {
                    LOG(INFO) << "Using " << system << " Almanac:  Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    available_satellites.emplace_back(floor(El),
                        (Gnss_Satellite(system, it.second.PRN)));
                }
            else if (below_mask_out != nullptr)
                {
                    LOG(INFO) << "Using " << system << " Almanac (excluded):  Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    below_mask_out->emplace_back(floor(El), Gnss_Satellite(system, it.second.PRN));
                }
        }

    const std::map<int, Galileo_Almanac> gal_alm_map = pvt_ptr->get_galileo_almanac();
    for (const auto& it : gal_alm_map)
        {
            if (only_prns != nullptr && only_prns->count(std::make_pair(std::string("Galileo"), it.second.PRN)) == 0)
                {
                    continue;
                }
            if (std::find(handled_gal.begin(), handled_gal.end(), it.second.PRN) != handled_gal.end())
                {
                    continue;  // ephemeris already classified this PRN
                }
            const alm_t rtklib_alm = alm_to_rtklib(it.second, ref_gps_week);
            const double age = timediff(gps_gtime, rtklib_alm.toa);
            if (std::abs(age) > almanac_max_age_s)
                {
                    continue;  // stale -- treat as if no almanac exists for this PRN either
                }
            note_freshness(age, almanac_max_age_s);
            std::array<double, 3> r_sat{};
            double clock_bias_s;
            alm2pos(gps_gtime, &rtklib_alm, r_sat.data(), &clock_bias_s);
            double Az;
            double El;
            double dist_m;
            const arma::vec r_sat_eb_e = arma::vec{r_sat[0], r_sat[1], r_sat[2]};
            const arma::vec dx = r_sat_eb_e - r_eb_e;
            topocent(&Az, &El, &dist_m, r_eb_e, dx);
            // Sporadic single-tick extreme elevations have been seen from a
            // Galileo almanac while every other satellite in the same tick
            // was normal. Dump every alm2pos() input to diagnose the next one.
            if (std::abs(El) > 85.0)
                {
                    LOG(WARNING) << "[visibility] extreme-El diag: Galileo Almanac Sat " << it.second.PRN
                                 << " El=" << El << " week=" << rtklib_alm.week
                                 << " toa.time=" << rtklib_alm.toa.time << " toa.sec=" << rtklib_alm.toa.sec
                                 << " gps_gtime.time=" << gps_gtime.time << " gps_gtime.sec=" << gps_gtime.sec
                                 << " M_0=" << it.second.M_0 << " ecc=" << it.second.ecc
                                 << " sqrtA=" << it.second.sqrtA << " OMEGA_0=" << it.second.OMEGA_0
                                 << " omega=" << it.second.omega << " OMEGAdot=" << it.second.OMEGAdot
                                 << " delta_i=" << it.second.delta_i << " af0=" << it.second.af0
                                 << " af1=" << it.second.af1 << " r_sat=(" << r_sat[0] << "," << r_sat[1] << "," << r_sat[2] << ")"
                                 << " r_eb_e=(" << r_eb_e[0] << "," << r_eb_e[1] << "," << r_eb_e[2] << ")";
                }
            note_unhealthy(it.second.E1B_HS == 0, Gnss_Satellite(std::string("Galileo"), it.second.PRN));
            if (El > elevation_mask_deg && it.second.E1B_HS == 0)
                {
                    LOG(INFO) << "Using Galileo Almanac:  Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    available_satellites.emplace_back(floor(El),
                        (Gnss_Satellite(std::string("Galileo"), it.second.PRN)));
                }
            else if (below_mask_out != nullptr)
                {
                    LOG(INFO) << "Using Galileo Almanac (excluded):  Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    below_mask_out->emplace_back(floor(El), Gnss_Satellite(std::string("Galileo"), it.second.PRN));
                }
        }

    const std::map<int, Beidou_Dnav_Almanac> bds_alm_map = pvt_ptr->get_beidou_dnav_almanac();
    for (const auto& it : bds_alm_map)
        {
            if (only_prns != nullptr && only_prns->count(std::make_pair(std::string("Beidou"), it.second.PRN)) == 0)
                {
                    continue;
                }
            if (std::find(handled_bds.begin(), handled_bds.end(), it.second.PRN) != handled_bds.end())
                {
                    continue;  // ephemeris already classified this PRN
                }
            const alm_t rtklib_alm = alm_to_rtklib(it.second);
            const double age = timediff(gps_gtime, rtklib_alm.toa);
            std::array<double, 3> r_sat{};
            if (!beidou_almanac_position(gps_gtime, rtklib_alm, almanac_max_age_s, r_sat))
                {
                    continue;
                }
            note_freshness(age, almanac_max_age_s);
            double Az;
            double El;
            double dist_m;
            const arma::vec r_sat_eb_e = arma::vec{r_sat[0], r_sat[1], r_sat[2]};
            const arma::vec dx = r_sat_eb_e - r_eb_e;
            topocent(&Az, &El, &dist_m, r_eb_e, dx);
            note_unhealthy(it.second.SV_health == 0, Gnss_Satellite(std::string("Beidou"), it.second.PRN));
            if (El > elevation_mask_deg && it.second.SV_health == 0)
                {
                    LOG(INFO) << "Using BeiDou Almanac:  Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    available_satellites.emplace_back(floor(El),
                        (Gnss_Satellite(std::string("Beidou"), it.second.PRN)));
                }
            else if (below_mask_out != nullptr)
                {
                    LOG(INFO) << "Using BeiDou Almanac (excluded):  Sat " << it.second.PRN << " Az: " << Az << " El: " << El;
                    below_mask_out->emplace_back(floor(El), Gnss_Satellite(std::string("Beidou"), it.second.PRN));
                }
        }

    std::sort(available_satellites.begin(), available_satellites.end(), [](const std::pair<int, Gnss_Satellite>& a, const std::pair<int, Gnss_Satellite>& b) {
        return a.first < b.first;
    });
    std::reverse(available_satellites.begin(), available_satellites.end());
    return available_satellites;
}


bool SatelliteVisibility::DataChanged(const std::shared_ptr<PvtInterface>& pvt_ptr,
    std::set<std::pair<std::string, uint32_t>>* changed_prns_out)
{
    // Fingerprint on (toe/toa, health) so a replaced entry counts as a
    // change, not only a new PRN.
    std::map<std::tuple<std::string, std::string, uint32_t>, NavigationFingerprint> current;
    auto add = [&current](const char* system, const char* type, uint32_t prn, double ref_time, int32_t health,
                   uint32_t iode = 0, uint32_t iodc = 0, int32_t sat_type = 0, int32_t signal_type = 0) {
        current.emplace(std::make_tuple(std::string(system), std::string(type), prn),
            std::make_tuple(ref_time, health, iode, iodc, sat_type, signal_type));
    };
    for (const auto& it : pvt_ptr->get_gps_ephemeris())
        {
            add(it.second.PRN >= MINPRNQZS && it.second.PRN <= MAXPRNQZS ? "QZSS" : "GPS", "EPH", it.second.PRN, it.second.WN * 604800.0 + it.second.toe, it.second.SV_health);
        }
    for (const auto& it : pvt_ptr->get_galileo_ephemeris())
        {
            add("Galileo", "EPH", it.second.PRN, it.second.WN * 604800.0 + it.second.toe, it.second.E1B_HS);
        }
    for (const auto& it : pvt_ptr->get_beidou_dnav_ephemeris())
        {
            add("Beidou", "EPH", it.second.PRN, it.second.WN * 604800.0 + it.second.toe, it.second.SV_health);
        }
    const std::array<std::map<int, Beidou_Cnav1_Ephemeris>, 2> bds_cnav_maps{
        {pvt_ptr->get_beidou_cnav1_ephemeris(), pvt_ptr->get_beidou_cnav2_ephemeris()}};
    for (size_t source = 0; source < bds_cnav_maps.size(); ++source)
        {
            for (const auto& it : bds_cnav_maps[source])
                {
                    const auto& ephemeris = it.second;
                    add("Beidou", source == 0 ? "CNAV1" : "CNAV2", ephemeris.PRN,
                        ephemeris.WN * 604800.0 + ephemeris.toe, ephemeris.hs,
                        ephemeris.IODE, ephemeris.IODC, ephemeris.sat_type, ephemeris.sig_type);
                }
        }
    for (const auto& it : pvt_ptr->get_gps_almanac())
        {
            add(it.second.PRN >= MINPRNQZS && it.second.PRN <= MAXPRNQZS ? "QZSS" : "GPS", "ALM", it.second.PRN, it.second.WNa * 604800.0 + it.second.toa, it.second.SV_health);
        }
    for (const auto& it : pvt_ptr->get_galileo_almanac())
        {
            add("Galileo", "ALM", it.second.PRN, it.second.WNa * 604800.0 + it.second.toa, it.second.E1B_HS);
        }
    for (const auto& it : pvt_ptr->get_beidou_dnav_almanac())
        {
            add("Beidou", "ALM", it.second.PRN, it.second.WNa * 604800.0 + it.second.toa, it.second.SV_health);
        }

    for (const auto& it : pvt_ptr->get_gps_cnav_ephemeris())
        {
            if (it.second.PRN >= MINPRNQZS && it.second.PRN <= MAXPRNQZS)
                {
                    add("QZSS", "CNAV", it.second.PRN, it.second.WN * 604800.0 + it.second.toe1, it.second.signal_health);
                }
        }
    for (const auto& it : pvt_ptr->get_glonass_ephemeris())
        {
            add("Glonass", "EPH", it.second.PRN, (it.second.d_yr * 1461.0 + it.second.d_N_T) * 86400.0 + it.second.d_t_b,
                (static_cast<int32_t>(it.second.d_B_n) & 4) | static_cast<int32_t>(it.second.d_l3rd_n));
        }
    for (const auto& it : pvt_ptr->get_glonass_almanac())
        {
            add("Glonass", "ALM", it.second.PRN, (it.second.d_N_4 * 1461.0 + it.second.d_N_A) * 86400.0 + it.second.d_t_lambda_n_A,
                (it.second.d_C_n ? 0 : 2) | static_cast<int32_t>(it.second.d_l_n));
        }

    const bool changed = first_data_check_ || (current != last_data_fingerprints_);
    if (changed && !first_data_check_)
        {
            size_t added = 0;
            size_t updated = 0;
            size_t removed = 0;
            for (const auto& entry : current)
                {
                    const auto it = last_data_fingerprints_.find(entry.first);
                    if (it == last_data_fingerprints_.end())
                        {
                            ++added;
                            if (changed_prns_out != nullptr)
                                {
                                    changed_prns_out->emplace(std::get<0>(entry.first), std::get<2>(entry.first));
                                }
                        }
                    else if (it->second != entry.second)
                        {
                            ++updated;
                            if (changed_prns_out != nullptr)
                                {
                                    changed_prns_out->emplace(std::get<0>(entry.first), std::get<2>(entry.first));
                                }
                        }
                }
            for (const auto& entry : last_data_fingerprints_)
                {
                    if (current.find(entry.first) == current.end())
                        {
                            ++removed;
                            // A removed PRN has nothing to recompute from, but
                            // Tick() must still drop it from visible_/excluded_.
                            if (changed_prns_out != nullptr)
                                {
                                    changed_prns_out->emplace(std::get<0>(entry.first), std::get<2>(entry.first));
                                }
                        }
                }
            LOG(INFO) << "[visibility] data_changed: " << added << " new, " << updated
                      << " updated, " << removed << " removed (ephemeris/almanac entries, by PRN)";
        }
    first_data_check_ = false;
    last_data_fingerprints_ = std::move(current);
    return changed;
}


void SatelliteVisibility::SetCommandReference(time_t utc_time, const std::array<float, 3>& LLH,
    const Monitor_Pvt& current_fix, double receiver_time_s)
{
    command_reference_utc_time_ = utc_time;
    command_reference_llh_ = LLH;
    command_reference_receiver_time_s_ = receiver_time_s;
    command_previous_fix_time_s_ = -1.0;
    if (current_fix.RX_time >= 0.0)
        {
            const auto epoch = gpst2time(static_cast<int>(current_fix.week), current_fix.RX_time);
            command_previous_fix_time_s_ = static_cast<double>(epoch.time) + epoch.sec;
        }
    have_command_reference_ = true;
    command_reference_changed_ = true;
    ticks_since_data_check_ = kDataCheckEveryNTicks;
}


void SatelliteVisibility::SetAgnssReference(const Agnss_Ref_Location& location, double position_uncertainty_m,
    const Agnss_Ref_Time& time, double receiver_time_s)
{
    bool changed = false;
    if (location.valid && agnss_ref_location_configured_)
        {
            LOG(INFO) << "[visibility] reference position from the server not used: GNSS-SDR.AGNSS_ref_location is configured";
        }
    if (time.valid && agnss_ref_time_configured_)
        {
            LOG(INFO) << "[visibility] reference time from the server not used: GNSS-SDR.AGNSS_ref_utc_time is configured";
        }
    if (location.valid && !agnss_ref_location_configured_ && std::isfinite(location.lat) && std::isfinite(location.lon) &&
        std::abs(location.lat) <= 90.0 && std::abs(location.lon) <= 180.0 &&
        std::isfinite(position_uncertainty_m) && position_uncertainty_m >= 0.0)
        {
            have_agnss_reference_ = true;
            agnss_ref_lat_deg_ = location.lat;
            agnss_ref_lon_deg_ = location.lon;
            agnss_ref_position_uncertainty_m_ = position_uncertainty_m;
            agnss_ref_location_from_server_ = true;
            changed = true;
            LOG(INFO) << "[visibility] AGNSS reference position from the server: " << location.lat << ", " << location.lon
                      << " +/- " << position_uncertainty_m << " m";
        }
    if (time.valid && !agnss_ref_time_configured_ && std::isfinite(time.week) && std::isfinite(time.tow) &&
        time.week >= 1024.0 && time.tow >= 0.0 && time.tow < 604800.0 && std::isfinite(receiver_time_s))
        {
            agnss_ref_gps_time_ = gpst2time(static_cast<int>(time.week), time.tow);
            agnss_ref_receiver_time_s_ = receiver_time_s;
            changed = true;
            LOG(INFO) << "[visibility] AGNSS reference time from the server: GPS week " << time.week << ", TOW " << time.tow
                      << " s at sample time " << receiver_time_s << " s";
        }
    if (changed)
        {
            agnss_reference_changed_ = true;
            ticks_since_data_check_ = kDataCheckEveryNTicks;
        }
}


gtime_t SatelliteVisibility::AgnssReferenceEpoch(double receiver_time_s) const
{
    return timeadd(agnss_ref_gps_time_, receiver_time_s - agnss_ref_receiver_time_s_);
}


bool SatelliteVisibility::LearnClockOffset(const std::shared_ptr<PvtInterface>& pvt_ptr, const Monitor_Pvt& fix_status,
    const std::map<int, std::shared_ptr<Gnss_Synchro>>& tracking, double receiver_time_s)
{
    const bool fix_valid = (std::isfinite(fix_status.RX_time) && fix_status.RX_time >= 0.0);
    if (!enabled_ || !pvt_ptr || fix_valid || !doppler_prediction_before_fix_ || receiver_time_s < last_clock_learning_s_ + 1.0)
        {
            return false;
        }
    last_clock_learning_s_ = receiver_time_s;
    static const std::map<char, std::string> kSystemName = {{'G', "GPS"}, {'E', "Galileo"}, {'C', "Beidou"}, {'J', "QZSS"}};
    const double offset_in_use_ppm = std::isfinite(learned_clock_offset_ppm_) ? learned_clock_offset_ppm_ : clock_frequency_offset_ppm_;
    // One value per satellite: the channels of one satellite in several bands
    // always agree, since an error of its geometric Doppler is the same in ppm
    std::map<std::pair<char, uint32_t>, std::pair<double, int>> sums_ppm;
    for (const auto& channel : tracking)
        {
            const Gnss_Synchro& synchro = *channel.second;
            const auto system_it = kSystemName.find(synchro.System);
            const std::string signal(synchro.Signal, 2);
            const auto freq_it = SIGNAL_FREQ_MAP.find(signal);
            if (!synchro.Flag_valid_word || system_it == kSystemName.cend() || freq_it == SIGNAL_FREQ_MAP.cend() || synchro.PRN == 0)
                {
                    continue;
                }
            double predicted_hz = 0.0;
            if (!PredictedDopplerHz(pvt_ptr, fix_status, receiver_time_s, Gnss_Satellite(system_it->second, synchro.PRN), signal, predicted_hz))
                {
                    continue;
                }
            // The prediction subtracts the offset in use from the geometric Doppler
            const double geometric_hz = predicted_hz + offset_in_use_ppm * 1.0e-6 * freq_it->second;
            auto& sum = sums_ppm[std::make_pair(synchro.System, synchro.PRN)];
            sum.first += (geometric_hz - synchro.Carrier_Doppler_hz) / freq_it->second * 1.0e6;
            sum.second++;
        }
    std::vector<double> offsets_ppm;
    offsets_ppm.reserve(sums_ppm.size());
    for (const auto& sum : sums_ppm)
        {
            offsets_ppm.push_back(sum.second.first / sum.second.second);
        }
    if (offsets_ppm.size() < kClockLearningMinSatellites)
        {
            return false;
        }
    std::sort(offsets_ppm.begin(), offsets_ppm.end());
    const size_t middle = offsets_ppm.size() / 2;
    const double median_ppm = (offsets_ppm.size() % 2 != 0) ? offsets_ppm[middle] : 0.5 * (offsets_ppm[middle - 1] + offsets_ppm[middle]);
    double spread_ppm = 0.0;
    for (const double offset_ppm : offsets_ppm)
        {
            spread_ppm = std::max(spread_ppm, std::abs(offset_ppm - median_ppm));
        }
    if (spread_ppm > kClockLearningMaxSpreadPpm)
        {
            if (!clock_learning_disagreed_)
                {
                    LOG(INFO) << "[visibility] oscillator offset not learned: " << offsets_ppm.size()
                              << " synchronized satellites disagree by up to " << spread_ppm << " ppm";
                }
            clock_learning_disagreed_ = true;
            return false;
        }
    clock_learning_disagreed_ = false;
    const bool changed = !std::isfinite(learned_clock_offset_ppm_) || std::abs(median_ppm - learned_clock_offset_ppm_) > kClockLearningMarginPpm / 2.0;
    if (changed)
        {
            LOG(INFO) << "[visibility] oscillator offset learned from " << offsets_ppm.size() << " satellites: "
                      << median_ppm << " ppm (spread " << spread_ppm << " ppm)";
        }
    learned_clock_offset_ppm_ = median_ppm;
    learned_clock_spread_ppm_ = spread_ppm;
    return changed;
}


bool SatelliteVisibility::Tick(const std::shared_ptr<PvtInterface>& pvt_ptr, const Monitor_Pvt& fix_status,
    double receiver_time_s)
{
    if (!enabled_ || !pvt_ptr)
        {
            return false;
        }

    bool fix_valid = (fix_status.RX_time >= 0.0);
    if (have_command_reference_ && fix_valid)
        {
            const auto epoch = gpst2time(static_cast<int>(fix_status.week), fix_status.RX_time);
            // The status receiver keeps publishing the pre-command fix during
            // an outage. Only a new PVT epoch may replace the supplied reference.
            have_command_reference_ = (static_cast<double>(epoch.time) + epoch.sec == command_previous_fix_time_s_);
        }
    fix_valid = fix_valid && !have_command_reference_;
    const bool fix_became_valid = fix_valid && !last_fix_valid_;
    last_fix_valid_ = fix_valid;

    std::array<float, 3> LLH{};
    bool using_agnss_reference = false;
    gtime_t gps_gtime{};
    if (have_command_reference_)
        {
            LLH = command_reference_llh_;
            gtime_t utc_gtime{};
            utc_gtime.time = command_reference_utc_time_;
            gps_gtime = timeadd(utc2gpst(utc_gtime), std::max(0.0, receiver_time_s - command_reference_receiver_time_s_));
        }
    else if (fix_valid)
        {
            LLH[0] = static_cast<float>(fix_status.latitude);
            LLH[1] = static_cast<float>(fix_status.longitude);
            LLH[2] = static_cast<float>(fix_status.height);
            gps_gtime = gpst2time(static_cast<int>(fix_status.week), fix_status.RX_time);
            const double fix_time_s = static_cast<double>(gps_gtime.time) + gps_gtime.sec;
            if (fix_became_valid || fix_time_s != last_fix_time_s_)
                {
                    last_fix_time_s_ = fix_time_s;
                    last_fix_receiver_time_s_ = receiver_time_s;
                }
            // The status receiver retains the last successful fix during an
            // outage. Keep its position, but advance its epoch with samples so
            // rising satellites and expired navigation data can be reconsidered.
            gps_gtime = timeadd(gps_gtime, std::max(0.0, receiver_time_s - last_fix_receiver_time_s_));
        }
    else if (have_agnss_reference_)
        {
            using_agnss_reference = true;
            LLH[0] = static_cast<float>(agnss_ref_lat_deg_);
            LLH[1] = static_cast<float>(agnss_ref_lon_deg_);
            LLH[2] = 0.0F;
            // Configured AGNSS_ref_utc_time, server time, or wall clock: in
            // replay runs the latter two are unrelated to the samples' GNSS time.
            gps_gtime = AgnssReferenceEpoch(receiver_time_s);
        }
    else
        {
            return false;  // no position/time source available yet
        }

    const arma::vec LLH_rad = arma::vec{degtorad(LLH[0]), degtorad(LLH[1]), LLH[2]};
    arma::mat C_tmp = arma::zeros(3, 3);
    arma::vec r_eb_e = arma::zeros(3, 1);
    arma::vec v_eb_e = arma::zeros(3, 1);
    Geo_to_ECEF(LLH_rad, arma::vec{0, 0, 0}, C_tmp, r_eb_e, v_eb_e, C_tmp);

    // DataChanged() copies every ephemeris/almanac map; pay that only every
    // few ticks.
    bool data_changed = false;
    std::set<std::pair<std::string, uint32_t>> changed_prns;
    if (++ticks_since_data_check_ >= kDataCheckEveryNTicks)
        {
            ticks_since_data_check_ = 0;
            data_changed = DataChanged(pvt_ptr, &changed_prns);
        }

    // Include the GPS week so cadence and expiry survive the TOW rollover.
    const double rx_time_s = static_cast<double>(gps_gtime.time) + gps_gtime.sec;
    const bool interval_elapsed = (rx_time_s - last_recompute_rx_time_s_) >= recompute_interval_s_;

    const bool moved_significantly = arma::norm(r_eb_e - last_recompute_r_eb_e_, 2) >= position_threshold_m_;

    const bool expired = rx_time_s >= next_expiry_deadline_rx_time_;

    const bool command_reference_changed = command_reference_changed_;
    const bool agnss_reference_changed = agnss_reference_changed_;
    const bool reference_changed = command_reference_changed || agnss_reference_changed;
    command_reference_changed_ = false;
    agnss_reference_changed_ = false;
    if (!reference_changed && !fix_became_valid && !data_changed && !interval_elapsed && !moved_significantly && !expired)
        {
            return false;
        }

    // Position/time/expiry triggers can change every satellite's elevation,
    // so they need a full sweep. data_changed alone only affects the PRNs in
    // changed_prns, so the recompute is scoped to them via only_prns.
    const bool needs_full_recompute = reference_changed || fix_became_valid || interval_elapsed || moved_significantly || expired;

    // Advance the full-sweep baselines only after a full sweep: resetting
    // them on targeted recomputes would starve the interval/displacement
    // triggers whenever data arrives faster than either threshold.
    if (needs_full_recompute)
        {
            last_recompute_rx_time_s_ = rx_time_s;
            last_recompute_r_eb_e_ = r_eb_e;
        }

    std::vector<std::pair<int, Gnss_Satellite>> below_mask;
    std::set<std::pair<std::string, uint32_t>> unhealthy;
    double seconds_until_next_expiry = std::numeric_limits<double>::infinity();
    // A reference position from a server is only that of the configured cell:
    // it orders the search, but it does not exclude satellites below the mask.
    const bool exclusion_allowed = !(using_agnss_reference && agnss_ref_location_from_server_);
    const auto elevations = compute_visible_satellites(pvt_ptr, gps_gtime, r_eb_e, elevation_mask_deg_,
        &below_mask, almanac_max_age_s_,
        needs_full_recompute ? &seconds_until_next_expiry : nullptr,
        needs_full_recompute ? nullptr : &changed_prns, glonass_strict_health_, &unhealthy);
    // Only a full sweep sees every classified satellite's freshness; a
    // targeted sweep could push the deadline past the true soonest expiry.
    if (needs_full_recompute)
        {
            next_expiry_deadline_rx_time_ = std::isfinite(seconds_until_next_expiry)
                                                ? rx_time_s + seconds_until_next_expiry
                                                : std::numeric_limits<double>::infinity();
        }

    // Full recompute: classify from scratch. Targeted: keep the current
    // membership, erase only changed_prns (their data may be gone) and
    // re-add whatever was recomputed.
    std::set<std::pair<std::string, uint32_t>> new_visible = needs_full_recompute ? std::set<std::pair<std::string, uint32_t>>{} : visible_;
    std::set<std::pair<std::string, uint32_t>> new_excluded = needs_full_recompute ? std::set<std::pair<std::string, uint32_t>>{} : excluded_;
    if (!needs_full_recompute)
        {
            for (const auto& key : changed_prns)
                {
                    new_visible.erase(key);
                    new_excluded.erase(key);
                }
        }
    // The computation already applied the mask and health check using the
    // full-precision elevation. Floored elevations are only for diagnostics.
    for (const auto& entry : elevations)
        {
            const auto key = std::make_pair(entry.second.get_system(), entry.second.get_PRN());
            reference_elevation_deg_[key] = entry.first;
            if (banned_.count(key) == 0)
                {
                    new_visible.emplace(key);
                }
        }
    for (const auto& entry : below_mask)
        {
            const auto key = std::make_pair(entry.second.get_system(), entry.second.get_PRN());
            reference_elevation_deg_[key] = entry.first;
            // An unhealthy satellite is excluded wherever the receiver is
            if (exclusion_allowed || unhealthy.count(key) != 0)
                {
                    new_excluded.emplace(key);
                }
        }

    const bool changed = (new_visible != visible_) || (new_excluded != excluded_);
    visible_ = std::move(new_visible);
    excluded_ = std::move(new_excluded);

    // Always-on diagnostic (LOG, not DLOG, which is compiled out in release
    // builds): VISIBLE/EXCLUDED with floored elevation, MAYBE VISIBLE by PRN
    // only. GNSSFlowgraph::pop_by_visibility() logs what is actually searched.
    {
        auto short_id = [](const Gnss_Satellite& sat) {
            std::ostringstream os;
            os << sat.get_system_short() << std::setfill('0') << std::setw(2) << sat.get_PRN();
            return os.str();
        };
        auto sort_by_prn = [](std::vector<std::pair<int, Gnss_Satellite>> entries) {
            std::sort(entries.begin(), entries.end(), [](const std::pair<int, Gnss_Satellite>& a, const std::pair<int, Gnss_Satellite>& b) {
                return a.second.get_PRN() < b.second.get_PRN();
            });
            return entries;
        };
        auto append_with_el = [&](std::ostringstream& os, const std::vector<std::pair<int, Gnss_Satellite>>& entries) {
            bool first = true;
            for (const auto& entry : sort_by_prn(entries))
                {
                    if (!first)
                        {
                            os << ", ";
                        }
                    os << short_id(entry.second) << "(" << std::showpos << entry.first << std::noshowpos << ")";
                    first = false;
                }
        };
        // Built from the post-merge sets so a targeted recompute reports every
        // satellite; reference_elevation_deg_ keeps the last value of PRNs not
        // recomputed this tick.
        auto elevation_for = [&](const std::pair<std::string, uint32_t>& key) -> int {
            const auto it = reference_elevation_deg_.find(key);
            return it != reference_elevation_deg_.end() ? static_cast<int>(it->second) : 0;
        };
        std::vector<std::pair<int, Gnss_Satellite>> visible_entries;
        visible_entries.reserve(visible_.size());
        for (const auto& key : visible_)
            {
                visible_entries.emplace_back(elevation_for(key), Gnss_Satellite(key.first, key.second));
            }
        std::vector<std::pair<int, Gnss_Satellite>> excluded_entries;
        excluded_entries.reserve(excluded_.size());
        for (const auto& key : excluded_)
            {
                excluded_entries.emplace_back(elevation_for(key), Gnss_Satellite(key.first, key.second));
            }
        // Maybe-visible = full PRN range of each configured system minus
        // banned/visible/excluded. Scoped to configured_systems_ so an
        // unconfigured system's range is not listed as permanent noise.
        std::vector<Gnss_Satellite> maybe_visible;
        for (const auto& system_range : {std::make_tuple(std::string("GPS"), static_cast<uint32_t>(MINPRNGPS), static_cast<uint32_t>(MAXPRNGPS)),
                 std::make_tuple(std::string("Galileo"), static_cast<uint32_t>(MINPRNGAL), static_cast<uint32_t>(MAXPRNGAL)),
                 std::make_tuple(std::string("Beidou"), static_cast<uint32_t>(MINPRNBDS), static_cast<uint32_t>(MAXPRNBDS)),
                 std::make_tuple(std::string("Glonass"), static_cast<uint32_t>(MINPRNGLO), static_cast<uint32_t>(MAXPRNGLO)),
                 std::make_tuple(std::string("QZSS"), static_cast<uint32_t>(MINPRNQZS), static_cast<uint32_t>(QZSS_L5_MAX_PRN))})
            {
                const auto& system = std::get<0>(system_range);
                if (configured_systems_.count(system) == 0)
                    {
                        continue;
                    }
                for (uint32_t prn = std::get<1>(system_range); prn <= std::get<2>(system_range); prn++)
                    {
                        const auto key = std::make_pair(system, prn);
                        if (banned_.count(key) > 0 || visible_.count(key) > 0 || excluded_.count(key) > 0)
                            {
                                continue;
                            }
                        maybe_visible.emplace_back(system, prn);
                    }
            }
        std::sort(maybe_visible.begin(), maybe_visible.end(), [](const Gnss_Satellite& a, const Gnss_Satellite& b) { return a.get_PRN() < b.get_PRN(); });

        std::ostringstream oss;
        oss << "[visibility] recompute (triggered by:"
            << (command_reference_changed ? " command_reference_changed" : "")
            << (agnss_reference_changed ? " agnss_reference_changed" : "")
            << (fix_became_valid ? " fix_became_valid" : "")
            << (data_changed ? " data_changed" : "")
            << (interval_elapsed ? " interval_elapsed" : "")
            << (moved_significantly ? " moved_significantly" : "")
            << (expired ? " data_expired" : "")
            << "; " << (needs_full_recompute ? "full" : "targeted (" + std::to_string(changed_prns.size()) + " sat)")
            << "; fix " << (have_command_reference_ ? "using telecommand reference" : (fix_valid ? "valid" : (agnss_ref_location_from_server_ ? "not valid, using the server reference position" : "not valid, using AGNSS_ref_location")))
            << ", LLH " << LLH[0] << " deg, " << LLH[1] << " deg, " << LLH[2] << " m, GPS time " << gps_gtime.time
            << ", mask " << elevation_mask_deg_ << " deg)\n"
            << "VISIBLE (" << visible_entries.size() << "): ";
        append_with_el(oss, visible_entries);
        oss << "\nEXCLUDED (" << excluded_entries.size() << "): ";
        append_with_el(oss, excluded_entries);
        oss << "\nMAYBE VISIBLE (" << maybe_visible.size() << "): ";
        bool first = true;
        for (const auto& sat : maybe_visible)
            {
                if (!first)
                    {
                        oss << ", ";
                    }
                oss << short_id(sat);
                first = false;
            }
        LOG(INFO) << oss.str();
    }

    return changed;
}


bool SatelliteVisibility::IsVisible(const Gnss_Satellite& sat) const
{
    return visible_.find(std::make_pair(sat.get_system(), sat.get_system() == "QZSS" ? qzss_l1cb_prn_to_nominal_prn(sat.get_PRN()) : sat.get_PRN())) != visible_.end();
}


bool SatelliteVisibility::IsExcluded(const Gnss_Satellite& sat) const
{
    return excluded_.find(std::make_pair(sat.get_system(), sat.get_system() == "QZSS" ? qzss_l1cb_prn_to_nominal_prn(sat.get_PRN()) : sat.get_PRN())) != excluded_.end();
}


SatelliteVisibility::SearchVisibility SatelliteVisibility::GetSearchVisibility(const Gnss_Satellite& sat) const
{
    if (sat.get_system() != "Glonass")
        {
            return IsVisible(sat) ? SearchVisibility::Visible : (IsExcluded(sat) ? SearchVisibility::Excluded : SearchVisibility::Unknown);
        }

    const auto frequency = GLONASS_PRN.find(sat.get_PRN());
    if (sat.get_PRN() == 0 || frequency == GLONASS_PRN.cend())
        {
            return SearchVisibility::Unknown;
        }

    // Keep an FDMA frequency searchable if any sharing slot lacks navigation
    // data, even when its pool representative is excluded.
    bool all_excluded = true;
    for (const auto& slot : GLONASS_PRN)
        {
            if (slot.first == 0 || slot.second != frequency->second)
                {
                    continue;
                }
            const auto key = std::make_pair(std::string("Glonass"), slot.first);
            if (visible_.count(key) != 0)
                {
                    return SearchVisibility::Visible;
                }
            all_excluded = all_excluded && excluded_.count(key) != 0;
        }
    return all_excluded ? SearchVisibility::Excluded : SearchVisibility::Unknown;
}


bool SatelliteVisibility::IsSearchVisible(const Gnss_Satellite& sat) const
{
    return GetSearchVisibility(sat) == SearchVisibility::Visible;
}


bool SatelliteVisibility::IsSearchExcluded(const Gnss_Satellite& sat) const
{
    return GetSearchVisibility(sat) == SearchVisibility::Excluded;
}


bool SatelliteVisibility::PredictedDopplerHz(const std::shared_ptr<PvtInterface>& pvt_ptr,
    const Monitor_Pvt& fix_status, double receiver_time_s, const Gnss_Satellite& sat, const std::string& signal,
    double& doppler_hz) const
{
    if (!enabled_ || !pvt_ptr || have_command_reference_)
        {
            return false;
        }

    const bool fix_valid = (std::isfinite(fix_status.RX_time) && fix_status.RX_time >= 0.0);
    if (!fix_valid && (!doppler_prediction_before_fix_ || !have_agnss_reference_ || !have_doppler_uncertainty_budget_))
        {
            return false;
        }

    gtime_t gps_gtime{};
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double h_m = 0.0;
    double ve_mps = 0.0;
    double vn_mps = 0.0;
    double vu_mps = 0.0;
    double clock_drift_ppm = 0.0;
    if (fix_valid)
        {
            // Status retains the last successful solution during an outage. Use
            // Tick's sample-clock anchor, which repeated snapshots do not refresh,
            // to bound the age of the velocity and oscillator estimate for one bin.
            gps_gtime = gpst2time(static_cast<int>(fix_status.week), fix_status.RX_time);
            const double fix_time_s = static_cast<double>(gps_gtime.time) + gps_gtime.sec;
            const double fix_age_s = receiver_time_s - last_fix_receiver_time_s_;
            if (fix_time_s != last_fix_time_s_ || !std::isfinite(fix_age_s) || fix_age_s < 0.0 || fix_age_s > kMaxDopplerFixAgeS)
                {
                    return false;
                }
            lat_deg = fix_status.latitude;
            lon_deg = fix_status.longitude;
            h_m = fix_status.height;
            ve_mps = fix_status.vel_e;
            vn_mps = fix_status.vel_n;
            vu_mps = fix_status.vel_u;
            clock_drift_ppm = fix_status.user_clk_drift_ppm;
        }
    else
        {
            // No live fix: predict at the AGNSS reference that Tick() also uses
            // (zero height), assuming zero velocity and a clock drift equal to
            // GNSS-SDR.clock_frequency_offset_ppm. PredictedDopplerUncertaintyHz()
            // gives the matching search half-width.
            lat_deg = agnss_ref_lat_deg_;
            lon_deg = agnss_ref_lon_deg_;
            gps_gtime = AgnssReferenceEpoch(receiver_time_s);
            clock_drift_ppm = std::isfinite(learned_clock_offset_ppm_) ? learned_clock_offset_ppm_ : clock_frequency_offset_ppm_;
        }

    // Gnss_Ephemeris::predicted_doppler()/Gnss_Almanac::predicted_doppler()'s
    // own band codes, keyed by signal the same way SIGNAL_FREQ_MAP is.
    // GLONASS uses them only to tell L1 from L2.
    static const std::map<std::string, int> kBandForSignal = {
        {"1C", 1}, {"1S", 1}, {"1B", 1}, {"1D", 1}, {"J1", 1}, {"B1", 1}, {"1G", 1},
        {"2S", 2}, {"B2", 2}, {"2G", 2},
        {"L5", 5}, {"5X", 5}, {"J5", 5}, {"5D", 5},
        {"E6", 6},
        {"7X", 7},
        {"B3", 3}};
    const auto band_it = kBandForSignal.find(signal);
    const auto freq_it = SIGNAL_FREQ_MAP.find(signal);
    if (band_it == kBandForSignal.cend() || freq_it == SIGNAL_FREQ_MAP.cend())
        {
            return false;
        }
    const int band = band_it->second;
    double carrier_freq_hz = freq_it->second;

    const double rx_time_s = time2gpst(gps_gtime, nullptr);
    int ref_gps_week = 0;
    time2gpst(gps_gtime, &ref_gps_week);
    const std::string system = sat.get_system();
    const auto prn = static_cast<int>(sat.get_PRN());

    bool geometric_available = false;
    double geometric_doppler_hz = 0.0;
    // Receiver ECEF state, for the orbit models evaluated here rather than
    // by Gnss_Ephemeris/Gnss_Almanac::predicted_doppler().
    const std::array<double, 3> rx_llh{{lat_deg * D2R, lon_deg * D2R, h_m}};
    const std::array<double, 3> rx_enu_vel{{ve_mps, vn_mps, vu_mps}};
    std::array<double, 3> rx_pos{};
    std::array<double, 3> rx_vel{};
    pos2ecef(rx_llh.data(), rx_pos.data());
    enu2ecef(rx_llh.data(), rx_enu_vel.data(), rx_vel.data());
    if (system == "GPS")
        {
            const auto eph_map = pvt_ptr->get_gps_ephemeris();
            const auto eph_it = eph_map.find(prn);
            if (eph_it != eph_map.cend() && std::abs(timediff(gps_gtime, eph_to_rtklib(eph_it->second, ref_gps_week).toe)) <= MAXDTOE)
                {
                    geometric_doppler_hz = eph_it->second.predicted_doppler(rx_time_s, lat_deg, lon_deg, h_m, ve_mps, vn_mps, vu_mps, band);
                    geometric_available = true;
                }
            else
                {
                    const auto alm_map = pvt_ptr->get_gps_almanac();
                    const auto alm_it = alm_map.find(prn);
                    if (alm_it != alm_map.cend() && std::abs(timediff(gps_gtime, alm_to_rtklib(alm_it->second, ref_gps_week).toa)) <= almanac_max_age_s_)
                        {
                            geometric_doppler_hz = alm_it->second.predicted_doppler(rx_time_s, lat_deg, lon_deg, h_m, ve_mps, vn_mps, vu_mps, band);
                            geometric_available = true;
                        }
                }
        }
    else if (system == "Galileo")
        {
            const auto eph_map = pvt_ptr->get_galileo_ephemeris();
            const auto eph_it = eph_map.find(prn);
            if (eph_it != eph_map.cend() && std::abs(timediff(gps_gtime, eph_to_rtklib(eph_it->second).toe)) <= MAXDTOE_GAL)
                {
                    geometric_doppler_hz = eph_it->second.predicted_doppler(rx_time_s, lat_deg, lon_deg, h_m, ve_mps, vn_mps, vu_mps, band);
                    geometric_available = true;
                }
            else
                {
                    const auto alm_map = pvt_ptr->get_galileo_almanac();
                    const auto alm_it = alm_map.find(prn);
                    if (alm_it != alm_map.cend() && std::abs(timediff(gps_gtime, alm_to_rtklib(alm_it->second, ref_gps_week).toa)) <= almanac_max_age_s_)
                        {
                            geometric_doppler_hz = alm_it->second.predicted_doppler(rx_time_s, lat_deg, lon_deg, h_m, ve_mps, vn_mps, vu_mps, band);
                            geometric_available = true;
                        }
                }
        }
    else if (system == "Beidou")
        {
            geometric_available = BeidouGeometricDopplerHz(pvt_ptr, gps_gtime, static_cast<uint32_t>(prn),
                rx_pos, rx_vel, carrier_freq_hz, geometric_doppler_hz);
        }
    else if (system == "Glonass")
        {
            geometric_available = GlonassGeometricDopplerHz(pvt_ptr, gps_gtime, static_cast<uint32_t>(prn), band,
                rx_pos, rx_vel, geometric_doppler_hz, carrier_freq_hz);
        }
    else if (system == "QZSS")
        {
            geometric_available = QzssGeometricDopplerHz(pvt_ptr, gps_gtime, static_cast<uint32_t>(prn),
                rx_pos, rx_vel, carrier_freq_hz, geometric_doppler_hz);
        }

    if (!geometric_available)
        {
            return false;
        }

    // Receiver clock drift, common to all satellites: the PVT-solved value with
    // a live fix, else GNSS-SDR.clock_frequency_offset_ppm. It is SUBTRACTED,
    // as verified empirically against the dual-frequency projection of
    // project_doppler() (gnss_flowgraph.cc): geometric - clock_offset matched
    // within noise, while geometric + clock_offset was off by 2 * clock_offset.
    const double clock_offset_hz = clock_drift_ppm * 1.0e-6 * carrier_freq_hz;
    const double prediction_hz = geometric_doppler_hz - clock_offset_hz;
    if (!std::isfinite(prediction_hz))
        {
            return false;
        }
    doppler_hz = prediction_hz;
    return true;
}


double SatelliteVisibility::PredictedDopplerUncertaintyHz(const Monitor_Pvt& fix_status, const std::string& signal) const
{
    const bool fix_valid = (std::isfinite(fix_status.RX_time) && fix_status.RX_time >= 0.0);
    if (fix_valid)
        {
            return 0.0;
        }
    if (!have_doppler_uncertainty_budget_)
        {
            return std::numeric_limits<double>::infinity();
        }
    const auto freq_it = SIGNAL_FREQ_MAP.find(signal);
    if (freq_it == SIGNAL_FREQ_MAP.cend())
        {
            return 0.0;
        }
    const double carrier_freq_hz = freq_it->second;
    const double clock_error_ppm = std::isfinite(learned_clock_offset_ppm_) ? learned_clock_spread_ppm_ + kClockLearningMarginPpm : clock_frequency_max_error_ppm_;
    const double clock_uncertainty_hz = clock_error_ppm * 1.0e-6 * carrier_freq_hz;
    const double velocity_uncertainty_hz = (receiver_max_velocity_m_s_ / SPEED_OF_LIGHT_M_S) * carrier_freq_hz;
    // Moving the receiver by dr turns the line of sight by at most dr / range,
    // changing the range rate by at most (satellite speed) * dr / range.
    const double position_uncertainty_hz = kMaxLineOfSightRotationRate * agnss_ref_position_uncertainty_m_ / SPEED_OF_LIGHT_M_S * carrier_freq_hz;
    // A learned offset comes from geometric Dopplers with the same position
    // and velocity errors: they may bias it by up to as much again
    const double learning_bias_hz = std::isfinite(learned_clock_offset_ppm_) ? velocity_uncertainty_hz + position_uncertainty_hz : 0.0;
    return clock_uncertainty_hz + velocity_uncertainty_hz + position_uncertainty_hz + learning_bias_hz;
}


bool SatelliteVisibility::GlonassGeometricDopplerHz(const std::shared_ptr<PvtInterface>& pvt_ptr,
    const gtime_t& gps_gtime, uint32_t prn, int band, const std::array<double, 3>& rx_pos_m,
    const std::array<double, 3>& rx_vel_mps, double& geometric_doppler_hz, double& carrier_freq_hz) const
{
    const auto channel_it = GLONASS_PRN.find(prn);
    if (prn == 0 || channel_it == GLONASS_PRN.cend() || (band != 1 && band != 2))
        {
            return false;
        }

    // Antipodal slots share an FDMA frequency (see GetSearchVisibility()), and
    // the channel's PRN is only one of them. Predict for the slot that is
    // actually visible; if none or several are, the Doppler cannot be pinned to
    // a single bin.
    uint32_t visible_slot = 0;
    int visible_slots = 0;
    for (const auto& slot : GLONASS_PRN)
        {
            if (slot.first != 0 && slot.second == channel_it->second &&
                visible_.count(std::make_pair(std::string("Glonass"), slot.first)) != 0)
                {
                    visible_slot = slot.first;
                    ++visible_slots;
                }
        }
    if (visible_slots != 1)
        {
            return false;
        }

    std::array<double, 3> sat_pos{};
    std::array<double, 3> sat_vel{};
    bool state_available = false;
    const auto eph_map = pvt_ptr->get_glonass_ephemeris();
    const auto eph_it = eph_map.find(static_cast<int>(visible_slot));
    if (eph_it != eph_map.cend() && eph_it->second.d_N_T >= 1.0 && eph_it->second.d_N_T <= 1461.0 && eph_it->second.d_yr >= 1996.0)
        {
            const auto geph = eph_to_rtklib(eph_it->second, pvt_ptr->get_glonass_utc_model(), glonass_strict_health_);
            if (std::abs(timediff(gps_gtime, geph.toe)) <= MAXDTOE_GLO)
                {
                    glonass_ephemeris_pos_vel(gps_gtime, geph, sat_pos, sat_vel);
                    state_available = true;
                }
        }
    if (!state_available)
        {
            const auto alm_map = pvt_ptr->get_glonass_almanac();
            const auto alm_it = alm_map.find(static_cast<int>(visible_slot));
            if (alm_it != alm_map.cend())
                {
                    const auto epoch = glonass_almanac_epoch(alm_it->second);
                    if (epoch.time != 0 && std::abs(timediff(gps_gtime, epoch)) <= almanac_max_age_s_)
                        {
                            // The almanac model runs on UTC(SU) elapsed time.
                            const double elapsed_s = timediff(gpst2utc(gps_gtime), gpst2utc(epoch));
                            const auto& almanac = alm_it->second;
                            state_available = position_and_velocity(
                                [&](double offset_s, std::array<double, 3>& position_m) { return almanac.satellite_position(elapsed_s + offset_s, position_m); },
                                sat_pos, sat_vel);
                        }
                }
        }
    if (!state_available)
        {
            return false;
        }

    // Each frequency channel k transmits on its own carrier. The acquisition
    // block adds the same k offset (see pcps_acquisition::is_fdma()), so the
    // Doppler it searches is relative to this carrier.
    const int32_t k = channel_it->second;
    const double slot_carrier_hz = (band == 1) ? (FREQ1_GLO + k * DFRQ1_GLO) : (FREQ2_GLO + k * DFRQ2_GLO);
    if (!range_rate_doppler_hz(sat_pos, sat_vel, rx_pos_m, rx_vel_mps, slot_carrier_hz, geometric_doppler_hz))
        {
            return false;
        }
    carrier_freq_hz = slot_carrier_hz;
    return true;
}


bool SatelliteVisibility::QzssGeometricDopplerHz(const std::shared_ptr<PvtInterface>& pvt_ptr,
    const gtime_t& gps_gtime, uint32_t prn, const std::array<double, 3>& rx_pos_m,
    const std::array<double, 3>& rx_vel_mps, double carrier_freq_hz, double& geometric_doppler_hz) const
{
    // L1 C/B PRNs (203-206) are transmitted by the satellites whose
    // navigation data are stored under their nominal PRNs.
    const auto nominal_prn = static_cast<int>(qzss_l1cb_prn_to_nominal_prn(prn));
    if (nominal_prn < MINPRNQZS || nominal_prn > MAXPRNQZS)
        {
            return false;
        }
    int ref_gps_week = 0;
    time2gpst(gps_gtime, &ref_gps_week);

    // Same data sources and freshness rules, in the same order, as
    // compute_visible_satellites(): LNAV, then CNAV, then almanac.
    bool have_eph = false;
    eph_t rtklib_eph{};
    const auto lnav_map = pvt_ptr->get_gps_ephemeris();
    const auto lnav_it = lnav_map.find(nominal_prn);
    if (lnav_it != lnav_map.cend())
        {
            rtklib_eph = eph_to_rtklib(lnav_it->second, ref_gps_week);
            have_eph = std::abs(timediff(gps_gtime, rtklib_eph.toe)) <= MAXDTOE;
        }
    if (!have_eph)
        {
            const auto cnav_map = pvt_ptr->get_gps_cnav_ephemeris();
            const auto cnav_it = cnav_map.find(nominal_prn);
            if (cnav_it != cnav_map.cend())
                {
                    rtklib_eph = eph_to_rtklib(cnav_it->second);
                    have_eph = std::abs(timediff(gps_gtime, rtklib_eph.toe)) <= MAXDTOE_QZS;
                }
        }

    std::array<double, 3> sat_pos{};
    std::array<double, 3> sat_vel{};
    bool state_available = false;
    if (have_eph)
        {
            state_available = position_and_velocity(
                [&](double offset_s, std::array<double, 3>& position_m) {
                    double clock_bias_s;
                    double variance_m2;
                    eph2pos(timeadd(gps_gtime, offset_s), &rtklib_eph, position_m.data(), &clock_bias_s, &variance_m2);
                    return true;
                },
                sat_pos, sat_vel);
        }
    else
        {
            const auto alm_map = pvt_ptr->get_gps_almanac();
            const auto alm_it = alm_map.find(nominal_prn);
            if (alm_it != alm_map.cend())
                {
                    const alm_t rtklib_alm = alm_to_rtklib(alm_it->second, ref_gps_week);
                    if (std::abs(timediff(gps_gtime, rtklib_alm.toa)) <= almanac_max_age_s_)
                        {
                            state_available = position_and_velocity(
                                [&](double offset_s, std::array<double, 3>& position_m) {
                                    double clock_bias_s;
                                    alm2pos(timeadd(gps_gtime, offset_s), &rtklib_alm, position_m.data(), &clock_bias_s);
                                    return true;
                                },
                                sat_pos, sat_vel);
                        }
                }
        }
    return state_available && range_rate_doppler_hz(sat_pos, sat_vel, rx_pos_m, rx_vel_mps, carrier_freq_hz, geometric_doppler_hz);
}


bool SatelliteVisibility::BeidouGeometricDopplerHz(const std::shared_ptr<PvtInterface>& pvt_ptr,
    const gtime_t& gps_gtime, uint32_t prn, const std::array<double, 3>& rx_pos_m,
    const std::array<double, 3>& rx_vel_mps, double carrier_freq_hz, double& geometric_doppler_hz) const
{
    const std::set<std::pair<std::string, uint32_t>> requested{std::make_pair(std::string("Beidou"), prn)};
    const auto ephemerides = select_beidou_ephemerides(pvt_ptr, gps_gtime, &requested);
    const auto ephemeris = ephemerides.find(prn);
    std::array<double, 3> sat_pos{};
    std::array<double, 3> sat_vel{};
    bool state_available = false;
    if (ephemeris != ephemerides.cend())
        {
            // An unhealthy selected ephemeris excludes this satellite in
            // visibility too; an older record must not override its health.
            if (ephemeris->second.svh != 0)
                {
                    return false;
                }
            state_available = position_and_velocity(
                [&](double offset_s, std::array<double, 3>& position_m) {
                    return beidou_ephemeris_position(timeadd(gps_gtime, offset_s), ephemeris->second, position_m);
                },
                sat_pos, sat_vel);
        }
    else
        {
            const auto almanacs = pvt_ptr->get_beidou_dnav_almanac();
            const auto almanac = almanacs.find(static_cast<int>(prn));
            if (almanac == almanacs.cend() || almanac->second.SV_health != 0)
                {
                    return false;
                }
            const alm_t rtklib_alm = alm_to_rtklib(almanac->second);
            if (!beidou_almanac_position(gps_gtime, rtklib_alm, almanac_max_age_s_, sat_pos))
                {
                    return false;
                }
            state_available = position_and_velocity(
                [&](double offset_s, std::array<double, 3>& position_m) {
                    // Freshness is evaluated at the query epoch, not at the
                    // neighbouring samples used only to estimate velocity.
                    return beidou_almanac_position(timeadd(gps_gtime, offset_s), rtklib_alm,
                        almanac_max_age_s_ + kVelocityHalfStepS, position_m);
                },
                sat_pos, sat_vel);
        }
    return state_available && range_rate_doppler_hz(sat_pos, sat_vel, rx_pos_m, rx_vel_mps, carrier_freq_hz, geometric_doppler_hz);
}
