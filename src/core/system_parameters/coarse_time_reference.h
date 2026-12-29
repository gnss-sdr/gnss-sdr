/*!
 * \file coarse_time_reference.h
 * \brief A priori position and time of the receiver, for a position fix
 * computed before the time of week is decoded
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

#ifndef GNSS_SDR_COARSE_TIME_REFERENCE_H
#define GNSS_SDR_COARSE_TIME_REFERENCE_H

#include <cstdint>

/** \addtogroup Core
 * \{ */
/** \addtogroup System_Parameters
 * \{ */


/*!
 * \brief Where the receiver roughly is and what time it roughly is. The
 * time is tied to the sample clock of the receiver: it is the GPS time at
 * the instant in which the sample time was receiver_time_s.
 */
class Coarse_Time_Reference
{
public:
    enum class Time_Source : uint8_t
    {
        Unknown,
        Configuration,  //!< GNSS-SDR.AGNSS_ref_utc_time
        Server,         //!< reference time of an assistance server
        System_Clock    //!< clock of the host computer
    };

    double lat_deg{};                 //!< Geodetic latitude [deg]
    double lon_deg{};                 //!< Geodetic longitude [deg]
    double position_uncertainty_m{};  //!< Radius of the position uncertainty [m]. 0: not known
    double gps_tow_s{};               //!< GPS time of week at receiver_time_s [s]
    double receiver_time_s{};         //!< Sample time the GPS time refers to [s]
    int32_t gps_week{};               //!< GPS week number, not truncated
    Time_Source time_source{Time_Source::Unknown};
    bool valid{};  //!< Both the position and the time are available
};


/** \} */
/** \} */
#endif  // GNSS_SDR_COARSE_TIME_REFERENCE_H
