/*!
 * \file lpp_agnss_request.h
 * \brief LPP messages sent by the assistance client, and header inspection of
 * the received ones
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

#ifndef GNSS_SDR_LPP_AGNSS_REQUEST_H
#define GNSS_SDR_LPP_AGNSS_REQUEST_H

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

/** \addtogroup Core
 * \{ */
/** \addtogroup Core_Receiver_Library
 * \{ */


/*!
 * \brief Assistance data to ask for. Reference time, reference location,
 * ionospheric, UTC and time models are always requested.
 */
struct Lpp_Agnss_Request
{
    bool gps = true;
    bool galileo = false;
    bool glonass = false;
    bool beidou = false;
    bool qzss = false;
    bool navigation_model = true;
    bool almanac = true;                  //!< GPS, GLONASS and BeiDou
    bool beidou_ionosphere_only = false;  //!< Ask only for the Klobuchar model of BeiDou
};


/*!
 * \brief Header of a received LPP message
 */
struct Lpp_Message_Info
{
    enum Body
    {
        BODY_NONE,
        BODY_REQUEST_CAPABILITIES,
        BODY_PROVIDE_CAPABILITIES,
        BODY_REQUEST_ASSISTANCE_DATA,
        BODY_PROVIDE_ASSISTANCE_DATA,
        BODY_REQUEST_LOCATION_INFORMATION,
        BODY_PROVIDE_LOCATION_INFORMATION,
        BODY_ABORT,
        BODY_ERROR,
        BODY_OTHER
    };

    std::string reason;  //!< Why the message is not decodable or not accepted
    Body body = BODY_NONE;
    int initiator = 0;  //!< 0: location server, 1: target device
    int transaction_number = 0;
    bool decodable = false;  //!< The header fields are meaningful
    bool accepted = false;   //!< The whole message passes the acceptance rule
    bool has_transaction = false;
    bool end_transaction = false;
    bool ack_requested = false;
};


namespace supl_lpp
{
//! Initiator value of the transactions started by this client
const int INITIATOR_TARGET_DEVICE = 1;

//! RequestAssistanceData of a transaction started by the client. Empty on failure.
std::vector<uint8_t> make_request_assistance_data(const Lpp_Agnss_Request& request, int transaction_number);

//! ProvideCapabilities answering \a received: A-GNSS assistance for the requested systems
std::vector<uint8_t> make_provide_capabilities(const Lpp_Agnss_Request& request, const Lpp_Message_Info& received);

//! Error answering \a received. \a coding_error: the message could not be decoded.
std::vector<uint8_t> make_error(const Lpp_Message_Info& received, bool coding_error);

//! Reads the header of a received message and applies the acceptance rule
Lpp_Message_Info read_message_info(const uint8_t* buffer, size_t size);
}  // namespace supl_lpp


/** \} */
/** \} */
#endif  // GNSS_SDR_LPP_AGNSS_REQUEST_H
