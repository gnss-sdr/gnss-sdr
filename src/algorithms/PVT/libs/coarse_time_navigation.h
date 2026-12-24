/*!
 * \file coarse_time_navigation.h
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

#ifndef GNSS_SDR_COARSE_TIME_NAVIGATION_H
#define GNSS_SDR_COARSE_TIME_NAVIGATION_H

#include "coarse_time_reference.h"
#include "gps_ephemeris.h"
#include "gps_iono.h"
#include "rtklib.h"
#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

/** \addtogroup PVT
 * \{ */
/** \addtogroup PVT_libs
 * \{ */


/*!
 * \brief What a tracking loop knows about a GPS L1 C/A satellite before its
 * time of week is decoded: the sample in which a code epoch arrived.
 */
struct Coarse_Time_Measurement
{
    uint64_t tracking_sample_counter{};  //!< Sample stamp of the code epoch
    double code_phase_samples{};         //!< Fraction of a sample to add to the sample stamp
    double carrier_doppler_hz{};         //!< Carrier Doppler [Hz]
    double cn0_db_hz{};                  //!< Carrier-to-noise density ratio [dB-Hz]
    int64_t fs{};                        //!< Sampling frequency [Sps]
    uint32_t prn{};                      //!< PRN of the satellite
};


struct Coarse_Time_Conf
{
    //! The transmit time at the code epochs is a multiple of this period, in
    //! the time of the satellite: 20 ms for epochs on the edges of the data
    //! bits, 1 ms for epochs of the code.
    double ambiguity_s{0.020};
    double elevation_mask_deg{15.0};
    double min_cn0_db_hz{30.0};
};


//! Outcome of coarse_time_fix(): a fix, or what prevented it
enum class Coarse_Time_Status : uint8_t
{
    Fix,
    No_Reference,           //!< no a priori position and time
    Loose_Reference,        //!< the a priori position is too uncertain to be used
    Few_Satellites,         //!< fewer than six usable satellites
    No_Solution,            //!< the least-squares fit fails or does not converge
    Large_Residuals,        //!< the satellites do not agree with each other
    Poor_Geometry,          //!< dilution of precision too high
    Time_Out_Of_Range,      //!< the a priori time is too far from the solution
    Position_Out_Of_Range,  //!< the a priori position is too far from the solution
    Height_Out_Of_Range     //!< the solution is not near the surface of the Earth
};


struct Coarse_Time_Solution
{
    std::string reason;              //!< Why there is no fix, if valid is false
    std::vector<uint32_t> prn;       //!< Satellites of the fix, or those that could be used if they are too few
    std::vector<double> residual_m;  //!< Residual of each satellite [m]
    std::array<double, 3> ecef_m{};  //!< Position, ECEF [m]
    gtime_t gps_time{};              //!< GPS time at sample_counter
    uint64_t sample_counter{};       //!< Sample the fix refers to
    double lat_deg{};                //!< Geodetic latitude [deg]
    double lon_deg{};                //!< Geodetic longitude [deg]
    double height_m{};               //!< Height above the ellipsoid [m]
    double clock_bias_m{};           //!< Bias common to all the satellites [m]
    double time_error_s{};           //!< Correction of the a priori time [s]
    double residual_rms_m{};         //!< Root mean square of the residuals [m]
    double pdop{};                   //!< Position dilution of precision, with the time error as fifth unknown
    Coarse_Time_Status status{Coarse_Time_Status::No_Reference};
    bool valid{};  //!< The fix passed all the checks
    //! More than one redundant satellite. With a single one, a satellite
    //! that is some hundred meters off goes unnoticed.
    bool verified{};
};


/*!
 * \brief Computes a position fix from the code epochs of GPS L1 C/A
 * satellites whose time of week is not known yet (coarse-time navigation,
 * F. van Diggelen, A-GPS: Assisted GPS, GNSS, and SBAS, Artech House, 2009,
 * chapter 4). The whole number of ambiguity periods of each satellite comes
 * from the a priori position and time, and the error of the a priori time is
 * a fifth unknown, besides the position and the clock bias.
 *
 * The code period of the received signal is scaled by the carrier Doppler,
 * which holds for front-ends that derive the local oscillator and the
 * sampling clock from the same oscillator.
 */
Coarse_Time_Solution coarse_time_fix(const std::vector<Coarse_Time_Measurement>& measurements,
    const std::map<int, Gps_Ephemeris>& ephemeris,
    const Gps_Iono& iono,
    const Coarse_Time_Reference& reference,
    const Coarse_Time_Conf& conf);


/** \} */
/** \} */
#endif  // GNSS_SDR_COARSE_TIME_NAVIGATION_H
