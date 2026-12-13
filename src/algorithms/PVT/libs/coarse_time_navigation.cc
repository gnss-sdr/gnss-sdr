/*!
 * \file coarse_time_navigation.cc
 * \brief Position fix from code phases, before the time of week is decoded
 * \author Miguel Gómez López, 2026. mgomezl(at)ing.uc3m.es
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

#include "coarse_time_navigation.h"
#include "GNSS_MATH_CONSTANTS.h"
#include "GPS_L1_CA.h"
#include "rtklib_conversions.h"
#include "rtklib_ephemeris.h"
#include "rtklib_rtkcmn.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <sstream>

namespace
{
const size_t kMinSatellites = 6;          // one redundant satellite
const size_t kMinSatellitesVerified = 7;  // two redundant satellites
const int kMaxIterations = 10;
const int kNumUnknowns = 5;  // x, y, z, clock bias, time error
const double kMaxResidualRmsM = 12.0;
const double kMaxPdop = 10.0;
const double kMinHeightM = -500.0;
const double kMaxHeightM = 9000.0;
const double kRelativeHumidity = 0.7;
const double kRangeRateStepS = 0.5;

// How far the a priori time and position can be. The ranges were checked by
// simulation, and they grow with the ambiguity period: the whole number of
// periods of each satellite is told from the a priori values.
struct Limits
{
    double max_time_error_s;
    double max_position_error_m;
};


Limits limits_for(double ambiguity_s)
{
    return (ambiguity_s >= 0.020) ? Limits{100.0, 150.0e3} : Limits{30.0, 50.0e3};
}


struct Satellite
{
    eph_t eph{};
    double tgd_s{};
    double phase_s{};      // transmit time at the common sample, modulo the ambiguity period
    double predicted_s{};  // predicted transmit time, relative to the a priori reception time
    double tx_time_s{};    // measured transmit time, relative to the a priori reception time
    double elevation_rad{};
    uint32_t prn{};
};


// Pseudorange without the bias common to all the satellites: geometric range,
// with the rotation of the Earth during the travel time, minus the clock of
// the satellite. tx_time is in the time of the satellite.
bool modeled_range(const Satellite& sat, const gtime_t& tx_time, const double* receiver_ecef, double* range_m, double* line_of_sight)
{
    double sat_ecef[3];
    double clock_s;
    double variance;
    // the clock of the satellite drifts too slowly for the time scale of its
    // argument to matter
    eph2pos(tx_time, &sat.eph, sat_ecef, &clock_s, &variance);
    const gtime_t tx_gps_time = timeadd(tx_time, -(clock_s - sat.tgd_s));
    eph2pos(tx_gps_time, &sat.eph, sat_ecef, &clock_s, &variance);
    const double distance_m = geodist(sat_ecef, receiver_ecef, line_of_sight);
    if (!(distance_m > 0.0) || !std::isfinite(clock_s))
        {
            return false;
        }
    *range_m = distance_m - SPEED_OF_LIGHT_M_S * (clock_s - sat.tgd_s);
    return true;
}


// Transmit time predicted from the a priori position and time, and elevation
bool predict(Satellite& sat, const gtime_t& rx_time, const double* receiver_ecef, const double* receiver_llh)
{
    double sat_ecef[3];
    double line_of_sight[3];
    double clock_s = 0.0;
    double variance;
    double travel_time_s = 0.075;
    for (int i = 0; i < 3; i++)
        {
            eph2pos(timeadd(rx_time, -travel_time_s), &sat.eph, sat_ecef, &clock_s, &variance);
            const double distance_m = geodist(sat_ecef, receiver_ecef, line_of_sight);
            if (!(distance_m > 0.0) || !std::isfinite(clock_s))
                {
                    return false;
                }
            travel_time_s = distance_m / SPEED_OF_LIGHT_M_S;
        }
    double azel[2];
    satazel(receiver_llh, line_of_sight, azel);
    sat.elevation_rad = azel[1];
    sat.predicted_s = -travel_time_s + clock_s - sat.tgd_s;
    return true;
}


std::string rejected(const std::string& what, double value, const std::string& unit)
{
    std::ostringstream ss;
    ss << what << " " << value;
    if (!unit.empty())
        {
            ss << " " << unit;
        }
    return ss.str();
}
}  // namespace


Coarse_Time_Solution coarse_time_fix(const std::vector<Coarse_Time_Measurement>& measurements,
    const std::map<int, Gps_Ephemeris>& ephemeris,
    const Gps_Iono& iono,
    const Coarse_Time_Reference& reference,
    const Coarse_Time_Conf& conf)
{
    Coarse_Time_Solution solution;
    const double period_s = conf.ambiguity_s;
    const Limits limits = limits_for(period_s);
    if (!reference.valid || !(period_s > 0.0))
        {
            solution.status = Coarse_Time_Status::No_Reference;
            solution.reason = "no a priori position and time";
            return solution;
        }
    if (reference.position_uncertainty_m > limits.max_position_error_m)
        {
            solution.status = Coarse_Time_Status::Loose_Reference;
            solution.reason = rejected("a priori position uncertainty of", reference.position_uncertainty_m / 1000.0, "km");
            return solution;
        }

    // 1. All the measurements refer to the most recent code epoch
    int64_t fs = 0;
    uint64_t common_sample = 0;
    for (const auto& meas : measurements)
        {
            if (meas.fs > 0 && meas.prn != 0)
                {
                    fs = (fs == 0) ? meas.fs : fs;
                    if (meas.fs == fs)
                        {
                            common_sample = std::max(common_sample, meas.tracking_sample_counter);
                        }
                }
        }
    if (fs == 0)
        {
            solution.status = Coarse_Time_Status::Few_Satellites;
            solution.reason = "fewer than 6 satellites";
            return solution;
        }
    const auto fs_hz = static_cast<double>(fs);
    solution.sample_counter = common_sample;

    const gtime_t rx_time = timeadd(gpst2time(reference.gps_week, reference.gps_tow_s),
        static_cast<double>(common_sample) / fs_hz - reference.receiver_time_s);
    double prior_llh[3] = {reference.lat_deg * D2R, reference.lon_deg * D2R, 0.0};
    double prior_ecef[3];
    pos2ecef(prior_llh, prior_ecef);

    // 2. Satellites with a valid ephemeris, above the mask and strong enough
    std::vector<Satellite> sats;
    for (const auto& meas : measurements)
        {
            if (meas.fs != fs || meas.prn == 0 || meas.cn0_db_hz < conf.min_cn0_db_hz)
                {
                    continue;
                }
            const double age_samples = static_cast<double>(common_sample - meas.tracking_sample_counter) - meas.code_phase_samples;
            if (age_samples / fs_hz > 2.0 * period_s)
                {
                    continue;  // the channel stopped
                }
            const auto eph_it = ephemeris.find(static_cast<int>(meas.prn));
            if (eph_it == ephemeris.cend() || eph_it->second.SV_health != 0)
                {
                    continue;
                }
            if (std::any_of(sats.cbegin(), sats.cend(), [&meas](const Satellite& s) { return s.prn == meas.prn; }))
                {
                    continue;
                }
            Satellite sat;
            sat.prn = meas.prn;
            sat.eph = eph_to_rtklib(eph_it->second, reference.gps_week);
            sat.tgd_s = eph_it->second.TGD;
            if (std::abs(timediff(rx_time, sat.eph.toe)) > MAXDTOE)
                {
                    continue;
                }
            if (!predict(sat, rx_time, prior_ecef, prior_llh) || sat.elevation_rad < conf.elevation_mask_deg * D2R)
                {
                    continue;
                }
            // the code runs faster or slower than nominal as the carrier does
            const double elapsed_s = age_samples / fs_hz * (1.0 + meas.carrier_doppler_hz / GPS_L1_FREQ_HZ);
            sat.phase_s = std::fmod(elapsed_s, period_s);
            if (sat.phase_s < 0.0)
                {
                    sat.phase_s += period_s;
                }
            sats.push_back(sat);
        }
    const size_t num_sats = sats.size();
    if (num_sats < kMinSatellites)
        {
            for (const auto& sat : sats)
                {
                    solution.prn.push_back(sat.prn);
                }
            solution.status = Coarse_Time_Status::Few_Satellites;
            solution.reason = "fewer than 6 satellites";
            return solution;
        }

    // 3. Whole number of periods of each satellite. That of the highest one
    // comes from its prediction; the others, from theirs once the error of
    // the prediction of the highest one, common to all, is removed.
    const double offset_s = std::fmod(time2gpst(rx_time, nullptr), period_s);
    const auto highest = std::max_element(sats.cbegin(), sats.cend(),
        [](const Satellite& a, const Satellite& b) { return a.elevation_rad < b.elevation_rad; });
    const double highest_periods = std::round((offset_s + highest->predicted_s - highest->phase_s) / period_s);
    const double common_error_s = offset_s + highest->predicted_s - (highest_periods * period_s + highest->phase_s);
    for (auto& sat : sats)
        {
            const double periods = std::round((offset_s + sat.predicted_s - common_error_s - sat.phase_s) / period_s);
            sat.tx_time_s = periods * period_s + sat.phase_s - offset_s;
        }

    // 4. Least squares on the position, the clock bias and the error of the
    // a priori time, which moves the satellites
    double ecef[3] = {prior_ecef[0], prior_ecef[1], prior_ecef[2]};
    double llh[3];
    double clock_bias_m = 0.0;
    double time_error_s = 0.0;
    const double ion[8] = {iono.alpha0, iono.alpha1, iono.alpha2, iono.alpha3, iono.beta0, iono.beta1, iono.beta2, iono.beta3};
    std::vector<double> design(num_sats * kNumUnknowns);
    std::vector<double> residual(num_sats);
    double covariance[kNumUnknowns * kNumUnknowns] = {};
    bool converged = false;
    for (int iteration = 0; iteration <= kMaxIterations; iteration++)
        {
            ecef2pos(ecef, llh);
            for (size_t k = 0; k < num_sats; k++)
                {
                    const gtime_t tx_time = timeadd(rx_time, sats[k].tx_time_s + time_error_s);
                    double line_of_sight[3];
                    double unused[3];
                    double range_m;
                    double range_later_m;
                    double range_earlier_m;
                    if (!modeled_range(sats[k], tx_time, ecef, &range_m, line_of_sight) ||
                        !modeled_range(sats[k], timeadd(tx_time, kRangeRateStepS), ecef, &range_later_m, unused) ||
                        !modeled_range(sats[k], timeadd(tx_time, -kRangeRateStepS), ecef, &range_earlier_m, unused))
                        {
                            solution.status = Coarse_Time_Status::No_Solution;
                            solution.reason = "satellite position not available";
                            return solution;
                        }
                    double azel[2];
                    satazel(llh, line_of_sight, azel);
                    const double atmosphere_m = tropmodel(rx_time, llh, azel, kRelativeHumidity) +
                                                (iono.valid ? ionmodel(rx_time, ion, llh, azel) : 0.0);
                    const double pseudorange_m = -SPEED_OF_LIGHT_M_S * sats[k].tx_time_s;
                    residual[k] = pseudorange_m - (range_m + clock_bias_m + atmosphere_m);
                    design[k * kNumUnknowns] = -line_of_sight[0];
                    design[k * kNumUnknowns + 1] = -line_of_sight[1];
                    design[k * kNumUnknowns + 2] = -line_of_sight[2];
                    design[k * kNumUnknowns + 3] = 1.0;
                    design[k * kNumUnknowns + 4] = (range_later_m - range_earlier_m) / (2.0 * kRangeRateStepS);
                }
            if (converged || iteration == kMaxIterations)
                {
                    break;  // the residuals are those of the last estimate
                }
            double step[kNumUnknowns];
            if (lsq(design.data(), residual.data(), kNumUnknowns, static_cast<int>(num_sats), step, covariance) != 0)
                {
                    solution.status = Coarse_Time_Status::No_Solution;
                    solution.reason = "satellite geometry not solvable";
                    return solution;
                }
            ecef[0] += step[0];
            ecef[1] += step[1];
            ecef[2] += step[2];
            clock_bias_m += step[3];
            time_error_s += step[4];
            converged = std::sqrt(step[0] * step[0] + step[1] * step[1] + step[2] * step[2]) < 1.0e-3 &&
                        std::abs(step[3]) < 1.0e-3 && std::abs(step[4]) < 1.0e-8;
        }

    double sum_squares = 0.0;
    for (size_t k = 0; k < num_sats; k++)
        {
            solution.prn.push_back(sats[k].prn);
            solution.residual_m.push_back(residual[k]);
            sum_squares += residual[k] * residual[k];
        }
    solution.residual_rms_m = std::sqrt(sum_squares / static_cast<double>(num_sats));
    solution.pdop = std::sqrt(covariance[0] + covariance[kNumUnknowns + 1] + covariance[2 * kNumUnknowns + 2]);
    solution.ecef_m = {ecef[0], ecef[1], ecef[2]};
    solution.lat_deg = llh[0] * R2D;
    solution.lon_deg = llh[1] * R2D;
    solution.height_m = llh[2];
    solution.clock_bias_m = clock_bias_m;
    solution.time_error_s = time_error_s;
    solution.gps_time = timeadd(rx_time, time_error_s - clock_bias_m / SPEED_OF_LIGHT_M_S);

    // 5. A fix is given only if nothing looks wrong
    const double from_prior[3] = {ecef[0] - prior_ecef[0], ecef[1] - prior_ecef[1], ecef[2] - prior_ecef[2]};
    double enu[3];
    ecef2enu(prior_llh, from_prior, enu);
    const double horizontal_m = std::hypot(enu[0], enu[1]);
    const double max_horizontal_m = (reference.position_uncertainty_m > 0.0) ? std::min(3.0 * reference.position_uncertainty_m + 1000.0, limits.max_position_error_m) : limits.max_position_error_m;
    if (!converged)
        {
            solution.status = Coarse_Time_Status::No_Solution;
            solution.reason = "no convergence";
        }
    else if (!(solution.residual_rms_m <= kMaxResidualRmsM))
        {
            solution.status = Coarse_Time_Status::Large_Residuals;
            solution.reason = rejected("residuals of", solution.residual_rms_m, "m RMS");
        }
    else if (!(solution.pdop <= kMaxPdop))
        {
            solution.status = Coarse_Time_Status::Poor_Geometry;
            solution.reason = rejected("PDOP of", solution.pdop, "");
        }
    else if (std::abs(time_error_s) > limits.max_time_error_s)
        {
            solution.status = Coarse_Time_Status::Time_Out_Of_Range;
            solution.reason = rejected("a priori time off by", time_error_s, "s");
        }
    else if (horizontal_m > max_horizontal_m)
        {
            solution.status = Coarse_Time_Status::Position_Out_Of_Range;
            solution.reason = rejected("fix at", horizontal_m / 1000.0, "km from the a priori position");
        }
    else if (solution.height_m < kMinHeightM || solution.height_m > kMaxHeightM)
        {
            solution.status = Coarse_Time_Status::Height_Out_Of_Range;
            solution.reason = rejected("height of", solution.height_m, "m");
        }
    else
        {
            solution.status = Coarse_Time_Status::Fix;
            solution.valid = true;
            solution.verified = num_sats >= kMinSatellitesVerified;
        }
    return solution;
}
