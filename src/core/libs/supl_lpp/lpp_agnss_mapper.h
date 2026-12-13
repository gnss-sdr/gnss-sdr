/*!
 * \file lpp_agnss_mapper.h
 * \brief Conversion of LPP assistance data into GNSS-SDR objects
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

#ifndef GNSS_SDR_LPP_AGNSS_MAPPER_H
#define GNSS_SDR_LPP_AGNSS_MAPPER_H

#include "agnss_ref_location.h"
#include "agnss_ref_time.h"
#include "beidou_dnav_almanac.h"
#include "beidou_dnav_ephemeris.h"
#include "beidou_dnav_iono.h"
#include "beidou_dnav_utc_model.h"
#include "galileo_ephemeris.h"
#include "galileo_iono.h"
#include "galileo_utc_model.h"
#include "glonass_gnav_almanac.h"
#include "glonass_gnav_ephemeris.h"
#include "glonass_gnav_utc_model.h"
#include "gps_almanac.h"
#include "gps_ephemeris.h"
#include "gps_iono.h"
#include "gps_utc_model.h"
#include "qzss_utc_model.h"
#include <cstdint>
#include <map>
#include <string>
#include <vector>

/** \addtogroup Core
 * \{ */
/** \addtogroup Core_Receiver_Library
 * \{ */

/*!
 * \brief Assistance data of one SUPL session. Maps are keyed by PRN (slot
 * number in GLONASS). Objects not delivered keep their valid flag unset.
 */
struct Lpp_Agnss_Data
{
    std::map<int, Gps_Ephemeris> gps_ephemeris;  //!< QZSS satellites too, PRN 193 and up
    std::map<int, Galileo_Ephemeris> gal_inav_ephemeris;
    std::map<int, Galileo_Ephemeris> gal_fnav_ephemeris;
    std::map<int, Glonass_Gnav_Ephemeris> glo_ephemeris;
    std::map<int, Beidou_Dnav_Ephemeris> bds_ephemeris;
    std::map<int, Gps_Almanac> gps_almanac;
    std::map<int, Glonass_Gnav_Almanac> glo_almanac;
    std::map<int, Beidou_Dnav_Almanac> bds_almanac;
    Gps_Iono gps_iono;
    Galileo_Iono gal_iono;
    Beidou_Dnav_Iono bds_iono;
    Gps_Utc_Model gps_utc;
    Galileo_Utc_Model gal_utc;
    Glonass_Gnav_Utc_Model glo_utc;
    Beidou_Dnav_Utc_Model bds_utc;
    Qzss_Utc_Model qzss_utc;
    Agnss_Ref_Time ref_time;
    Agnss_Ref_Location ref_location;
    std::vector<std::string> notes;  //!< What was left out, and why
};

/*!
 * \brief Converts the LPP ProvideAssistanceData messages of a session.
 * Returns false, with \a reason, if a message cannot be read.
 */
bool lpp_agnss_map(const std::vector<std::vector<uint8_t>>& messages, Lpp_Agnss_Data* data, std::string* reason);

/** \} */
/** \} */
#endif  // GNSS_SDR_LPP_AGNSS_MAPPER_H
