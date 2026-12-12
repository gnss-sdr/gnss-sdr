/*!
 * \file supl_lpp_session.h
 * \brief SET-initiated SUPL 2.0 session that fetches A-GNSS assistance data
 * with LPP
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

#ifndef GNSS_SDR_SUPL_LPP_SESSION_H
#define GNSS_SDR_SUPL_LPP_SESSION_H

#include "lpp_agnss_request.h"
#include "supl_lpp_transport.h"
#include <cstdint>
#include <string>
#include <vector>

/** \addtogroup Core
 * \{ */
/** \addtogroup Core_Receiver_Library
 * \{ */


/*!
 * \brief GSM cell sent as the location ID of the SET
 */
struct Supl_Lpp_Cell
{
    int mcc = 0;
    int mnc = 0;
    int lac = 0;
    int ci = 0;
};


/*!
 * \brief One SUPL session: SUPL START, SUPL RESPONSE, SUPL POS INIT with the
 * LPP request, SUPL POS with the LPP answer, SUPL END.
 */
class Supl_Lpp_Session
{
public:
    enum Result
    {
        SESSION_OK,
        SESSION_BAD_REQUEST,      //!< Nothing was sent
        SESSION_TRANSPORT_ERROR,  //!< Read or write failed or timed out
        SESSION_DECODE_ERROR,     //!< An LPP message of the answer was refused
        SESSION_PROTOCOL_ERROR    //!< The server ended or broke the session
    };

    //! \a stream is not owned and must outlive the session
    explicit Supl_Lpp_Session(Supl_Lpp_Byte_Stream* stream);

    Result run(const Supl_Lpp_Cell& cell, const Lpp_Agnss_Request& request);

    //! Accepted LPP ProvideAssistanceData messages of the last run, encoded
    const std::vector<std::vector<uint8_t>>& assistance() const;

    //! Reason of the last failure
    const std::string& last_error() const;

private:
    enum Step
    {
        STEP_CONTINUE,
        STEP_DONE,
        STEP_FAILED
    };

    bool send_start(const Supl_Lpp_Cell& cell);
    bool send_pos_init(const Supl_Lpp_Cell& cell, const std::vector<uint8_t>& lpp_request);
    bool send_pos(const std::vector<uint8_t>& lpp_message);
    bool send_end(int64_t status_code);
    bool send(const std::vector<uint8_t>& pdu, const char* name);
    int receive(std::vector<uint8_t>* pdu);
    Result fail(Result result, const std::string& reason, int64_t status_code);
    Step handle_lpp(const std::vector<uint8_t>& lpp_message, const Lpp_Agnss_Request& request);

    Supl_Lpp_Byte_Stream* d_stream;
    std::vector<std::vector<uint8_t>> d_assistance;
    std::vector<uint8_t> d_set_session;
    std::vector<uint8_t> d_slp_session;
    std::string d_error;
    size_t d_assistance_size;
    Result d_result;
};


/** \} */
/** \} */
#endif  // GNSS_SDR_SUPL_LPP_SESSION_H
