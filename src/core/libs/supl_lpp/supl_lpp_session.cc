/*!
 * \file supl_lpp_session.cc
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

#include "supl_lpp_session.h"
#include "supl_lpp_codec.h"
#include <MCC-MNC-Digit.h>
#include <MCC.h>
#include <PLMN-Identity.h>
#include <PosProtocolVersion3GPP.h>
#include <SUPLPOS.h>
#include <ServCellNR.h>
#include <SetSessionID.h>
#include <SlpSessionID.h>
#include <Ver2-PosProtocol-extension.h>
#include <algorithm>
#include <cstring>
#include <uper_decoder.h>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

namespace
{
// Version of the ULP module the codec was generated from
const int64_t ULP_VERSION_MAJOR = 2;
// Version of the LPP module the codec was generated from (TS 37.355 V18.4.0)
const int64_t LPP_VERSION[3] = {18, 4, 0};
const int64_t SET_SESSION_ID = 1;
// IMSI of the test network 001-01: the SET has no subscription
const char SET_IMSI[] = "001010123456789";
const int LPP_TRANSACTION = 1;
const size_t MAX_RECEIVED_MESSAGES = 64;
const size_t MAX_ASSISTANCE_SIZE = 1048576;
const int64_t NO_STATUS = -1;
// Sizes and ranges of the cell identifiers
const int LTE_TAC_BITS = 16;
const int LTE_CELL_IDENTITY_BITS = 28;
const int NR_TAC_BITS = 24;
const int NR_CELL_IDENTITY_BITS = 36;
const int64_t MAX_LTE_TAC = (static_cast<int64_t>(1) << LTE_TAC_BITS) - 1;
const int64_t MAX_LTE_CELL_IDENTITY = (static_cast<int64_t>(1) << LTE_CELL_IDENTITY_BITS) - 1;
const int64_t MAX_NR_TAC = (static_cast<int64_t>(1) << NR_TAC_BITS) - 1;
const int64_t MAX_NR_CELL_IDENTITY = (static_cast<int64_t>(1) << NR_CELL_IDENTITY_BITS) - 1;
const int64_t MAX_LTE_PCI = 503;
const int64_t MAX_NR_PCI = 1007;
const int64_t MAX_NR_ARFCN = 3279165;


supl_lpp::Ulp_Ptr new_pdu(UlpMessage_PR present, const std::vector<uint8_t>& slp_session)
{
    supl_lpp::Ulp_Ptr pdu(supl_lpp::znew<ULP_PDU_t>());
    pdu->version.maj = ULP_VERSION_MAJOR;
    pdu->message.present = present;
    SetSessionID_t* set = supl_lpp::znew_member(pdu->sessionID.setSessionID);
    set->sessionId = SET_SESSION_ID;
    set->setId.present = SETId_PR_imsi;
    // TBCD digits, unused nibbles set to 1
    uint8_t imsi[8];
    memset(imsi, 0xFF, sizeof(imsi));
    const size_t digits = std::min(sizeof(SET_IMSI) - 1, 2 * sizeof(imsi));
    for (size_t i = 0; i < digits; i++)
        {
            const auto digit = static_cast<uint8_t>(SET_IMSI[i] - '0');
            if (i % 2 == 0)
                {
                    imsi[i / 2] = static_cast<uint8_t>((imsi[i / 2] & 0xF0U) | digit);
                }
            else
                {
                    imsi[i / 2] = static_cast<uint8_t>((imsi[i / 2] & 0x0FU) | (digit << 4U));
                }
        }
    supl_lpp::set_octets(&set->setId.choice.imsi, imsi, sizeof(imsi));
    if (!slp_session.empty())
        {
            void* slp = nullptr;
            const asn_dec_rval_t rval = uper_decode_complete(nullptr, &asn_DEF_SlpSessionID, &slp, slp_session.data(), slp_session.size());
            pdu->sessionID.slpSessionID = static_cast<SlpSessionID_t*>(slp);
            if (rval.code != RC_OK || slp == nullptr)
                {
                    return {};
                }
        }
    return pdu;
}


// SET-based and autonomous positioning, LPP as the only positioning protocol
void fill_capabilities(SETCapabilities_t* capabilities)
{
    capabilities->posTechnology.agpsSETBased = 1;
    capabilities->posTechnology.autonomousGPS = 1;
    capabilities->prefMethod = PrefMethod_agpsSETBasedPreferred;
    Ver2_PosProtocol_extension_t* extension = supl_lpp::znew_member(capabilities->posProtocol.ver2_PosProtocol_extension);
    extension->lpp = 1;
    PosProtocolVersion3GPP_t* version = supl_lpp::znew_member(extension->posProtocolVersionLPP);
    version->majorVersionField = LPP_VERSION[0];
    version->technicalVersionField = LPP_VERSION[1];
    version->editorialVersionField = LPP_VERSION[2];
}


bool in_range(int64_t value, int64_t last)
{
    return value >= 0 && value <= last;
}


// Reason why a cell cannot be sent, or nullptr
const char* cell_error(const Supl_Lpp_Cell& cell)
{
    if (!in_range(cell.mcc, 999) || !in_range(cell.mnc, 999))
        {
            return "MCC or MNC out of range";
        }
    if (cell.type == Supl_Lpp_Cell::GSM)
        {
            return (in_range(cell.lac, 65535) && in_range(cell.ci, 65535)) ? nullptr : "cell identity out of range";
        }
    if (cell.type != Supl_Lpp_Cell::LTE && cell.type != Supl_Lpp_Cell::NR)
        {
            return "unknown cell type";
        }
    const bool lte = cell.type == Supl_Lpp_Cell::LTE;
    if (cell.mnc_digits != 3 && (cell.mnc_digits != 2 || cell.mnc > 99))
        {
            return "MNC out of range";
        }
    if (!in_range(cell.tac, lte ? MAX_LTE_TAC : MAX_NR_TAC))
        {
            return "tracking area code out of range";
        }
    if (!in_range(cell.cell_identity, lte ? MAX_LTE_CELL_IDENTITY : MAX_NR_CELL_IDENTITY))
        {
            return "cell identity out of range";
        }
    if (!in_range(cell.pci, lte ? MAX_LTE_PCI : MAX_NR_PCI))
        {
            return "physical cell identity out of range";
        }
    if (!lte && !in_range(cell.nr_arfcn, MAX_NR_ARFCN))
        {
            return "NR-ARFCN out of range";
        }
    return nullptr;
}


// Decimal digits of \a value, most significant first
void add_digits(void* list, int value, int ndigits)
{
    int divisor = 1;
    for (int i = 1; i < ndigits; i++)
        {
            divisor *= 10;
        }
    for (int i = 0; i < ndigits; i++)
        {
            auto* digit = supl_lpp::znew<MCC_MNC_Digit_t>();
            *digit = (value / divisor) % 10;
            supl_lpp::add_to_list(list, digit);
            divisor /= 10;
        }
}


void fill_plmn(PLMN_Identity_t* plmn, const Supl_Lpp_Cell& cell)
{
    add_digits(&supl_lpp::znew_member(plmn->mcc)->list, cell.mcc, 3);
    add_digits(&plmn->mnc.list, cell.mnc, cell.mnc_digits);
}


void fill_location(LocationId_t* location, const Supl_Lpp_Cell& cell)
{
    location->status = Status_current;
    if (cell.type == Supl_Lpp_Cell::GSM)
        {
            location->cellInfo.present = CellInfo_PR_gsmCell;
            GsmCellInformation_t& gsm = location->cellInfo.choice.gsmCell;
            gsm.refMCC = cell.mcc;
            gsm.refMNC = cell.mnc;
            gsm.refLAC = cell.lac;
            gsm.refCI = cell.ci;
            return;
        }
    location->cellInfo.present = CellInfo_PR_ver2_CellInfo_extension;
    Ver2_CellInfo_extension_t& extension = location->cellInfo.choice.ver2_CellInfo_extension;
    if (cell.type == Supl_Lpp_Cell::LTE)
        {
            extension.present = Ver2_CellInfo_extension_PR_lteCell;
            LteCellInformation_t& lte = extension.choice.lteCell;
            fill_plmn(&lte.cellGlobalIdEUTRA.plmn_Identity, cell);
            supl_lpp::set_bits(&lte.cellGlobalIdEUTRA.cellIdentity, static_cast<uint64_t>(cell.cell_identity), LTE_CELL_IDENTITY_BITS);
            lte.physCellId = cell.pci;
            supl_lpp::set_bits(&lte.trackingAreaCode, static_cast<uint64_t>(cell.tac), LTE_TAC_BITS);
            return;
        }
    extension.present = Ver2_CellInfo_extension_PR_nrCell;
    // One serving cell: the primary one
    auto* nr = supl_lpp::znew<ServCellNR_t>();
    supl_lpp::add_to_list(&extension.choice.nrCell.servingCellInformation.list, nr);
    nr->physCellId = cell.pci;
    nr->arfcn_NR = cell.nr_arfcn;
    fill_plmn(&nr->cellGlobalId.plmn_Identity, cell);
    supl_lpp::set_bits(&nr->cellGlobalId.cellIdentityNR, static_cast<uint64_t>(cell.cell_identity), NR_CELL_IDENTITY_BITS);
    supl_lpp::set_bits(&nr->trackingAreaCode, static_cast<uint64_t>(cell.tac), NR_TAC_BITS);
}


void fill_payload(PosPayLoad_t* payload, const std::vector<uint8_t>& lpp_message)
{
    payload->present = PosPayLoad_PR_ver2_PosPayLoad_extension;
    auto* list = supl_lpp::znew_member(payload->choice.ver2_PosPayLoad_extension.lPPPayload);
    auto* octets = supl_lpp::znew<OCTET_STRING_t>();
    supl_lpp::add_to_list(&list->list, octets);
    supl_lpp::set_octets(octets, lpp_message.data(), lpp_message.size());
}


bool same_session(const ULP_PDU_t& pdu, const std::vector<uint8_t>& set_session, const std::vector<uint8_t>& slp_session)
{
    if (pdu.sessionID.setSessionID == nullptr ||
        supl_lpp::encode_type(&asn_DEF_SetSessionID, pdu.sessionID.setSessionID) != set_session)
        {
            return false;
        }
    if (slp_session.empty())
        {
            return true;
        }
    return pdu.sessionID.slpSessionID != nullptr &&
           supl_lpp::encode_type(&asn_DEF_SlpSessionID, pdu.sessionID.slpSessionID) == slp_session;
}
}  // namespace


Supl_Lpp_Session::Supl_Lpp_Session(Supl_Lpp_Byte_Stream* stream)
    : d_stream(stream),
      d_assistance_size(0),
      d_result(SESSION_OK)
{
}


const std::vector<std::vector<uint8_t>>& Supl_Lpp_Session::assistance() const
{
    return d_assistance;
}


const std::string& Supl_Lpp_Session::last_error() const
{
    return d_error;
}


bool Supl_Lpp_Session::send(const std::vector<uint8_t>& pdu, const char* name)
{
    if (pdu.empty())
        {
            d_error = std::string("cannot encode ") + name;
            d_result = SESSION_BAD_REQUEST;
            return false;
        }
    if (!d_stream->write_all(pdu.data(), pdu.size()))
        {
            d_error = std::string("cannot send ") + name;
            d_result = SESSION_TRANSPORT_ERROR;
            return false;
        }
    LOG(INFO) << "SUPL: sent " << name << " (" << pdu.size() << " octets)";
    return true;
}


bool Supl_Lpp_Session::send_start(const Supl_Lpp_Cell& cell)
{
    const supl_lpp::Ulp_Ptr pdu = new_pdu(UlpMessage_PR_msSUPLSTART, d_slp_session);
    d_set_session = supl_lpp::encode_type(&asn_DEF_SetSessionID, pdu->sessionID.setSessionID);
    fill_capabilities(&pdu->message.choice.msSUPLSTART.sETCapabilities);
    fill_location(&pdu->message.choice.msSUPLSTART.locationId, cell);
    return send(supl_lpp::encode_ulp(pdu.get()), "SUPL START");
}


bool Supl_Lpp_Session::send_pos_init(const Supl_Lpp_Cell& cell, const std::vector<uint8_t>& lpp_request)
{
    const supl_lpp::Ulp_Ptr pdu = new_pdu(UlpMessage_PR_msSUPLPOSINIT, d_slp_session);
    if (!pdu)
        {
            return send(std::vector<uint8_t>(), "SUPL POS INIT");
        }
    SUPLPOSINIT_t& pos_init = pdu->message.choice.msSUPLPOSINIT;
    fill_capabilities(&pos_init.sETCapabilities);
    fill_location(&pos_init.locationId, cell);
    fill_payload(&supl_lpp::znew_member(pos_init.suplpos)->posPayLoad, lpp_request);
    return send(supl_lpp::encode_ulp(pdu.get()), "SUPL POS INIT");
}


bool Supl_Lpp_Session::send_pos(const std::vector<uint8_t>& lpp_message)
{
    const supl_lpp::Ulp_Ptr pdu = new_pdu(UlpMessage_PR_msSUPLPOS, d_slp_session);
    if (!pdu || lpp_message.empty())
        {
            return send(std::vector<uint8_t>(), "SUPL POS");
        }
    fill_payload(&pdu->message.choice.msSUPLPOS.posPayLoad, lpp_message);
    return send(supl_lpp::encode_ulp(pdu.get()), "SUPL POS");
}


bool Supl_Lpp_Session::send_end(int64_t status_code)
{
    const supl_lpp::Ulp_Ptr pdu = new_pdu(UlpMessage_PR_msSUPLEND, d_slp_session);
    if (!pdu)
        {
            return send(std::vector<uint8_t>(), "SUPL END");
        }
    if (status_code != NO_STATUS)
        {
            *supl_lpp::znew_member(pdu->message.choice.msSUPLEND.statusCode) = status_code;
        }
    return send(supl_lpp::encode_ulp(pdu.get()), "SUPL END");
}


// 1: message read, 0: transport failure, -1: impossible length
int Supl_Lpp_Session::receive(std::vector<uint8_t>* pdu)
{
    uint8_t header[2];
    if (!d_stream->read_exact(header, sizeof(header)))
        {
            return 0;
        }
    const size_t length = (static_cast<size_t>(header[0]) << 8U) | header[1];
    if (length <= sizeof(header))
        {
            return -1;
        }
    pdu->assign(length, 0);
    (*pdu)[0] = header[0];
    (*pdu)[1] = header[1];
    if (!d_stream->read_exact(pdu->data() + sizeof(header), length - sizeof(header)))
        {
            return 0;
        }
    return 1;
}


Supl_Lpp_Session::Result Supl_Lpp_Session::fail(Result result, const std::string& reason, int64_t status_code)
{
    // The server is told why, when there is a connection to tell it
    if (result != SESSION_TRANSPORT_ERROR)
        {
            send_end(status_code);
        }
    d_error = reason;
    d_result = result;
    return result;
}


Supl_Lpp_Session::Step Supl_Lpp_Session::handle_lpp(const std::vector<uint8_t>& lpp_message, const Lpp_Agnss_Request& request)
{
    const Lpp_Message_Info info = supl_lpp::read_message_info(lpp_message.data(), lpp_message.size());
    const bool is_assistance = info.body == Lpp_Message_Info::BODY_PROVIDE_ASSISTANCE_DATA;
    if (!info.decodable || (is_assistance && !info.accepted))
        {
            send_pos(supl_lpp::make_error(info, true));
            fail(SESSION_DECODE_ERROR, "LPP message refused: " + info.reason, StatusCode_protocolError);
            return STEP_FAILED;
        }
    if (info.ack_requested)
        {
            // TS 37.355 clause 4.3.1: no LPP acknowledgements in the user plane
            LOG(INFO) << "SUPL: LPP acknowledgement request ignored";
        }
    switch (info.body)
        {
        case Lpp_Message_Info::BODY_PROVIDE_ASSISTANCE_DATA:
            d_assistance_size += lpp_message.size();
            if (d_assistance_size > MAX_ASSISTANCE_SIZE)
                {
                    fail(SESSION_PROTOCOL_ERROR, "LPP answer too large", StatusCode_resourceShortage);
                    return STEP_FAILED;
                }
            d_assistance.push_back(lpp_message);
            LOG(INFO) << "SUPL: received LPP ProvideAssistanceData (" << lpp_message.size() << " octets)";
            if (info.end_transaction && info.has_transaction &&
                info.initiator == supl_lpp::INITIATOR_TARGET_DEVICE && info.transaction_number == LPP_TRANSACTION)
                {
                    return STEP_DONE;
                }
            return STEP_CONTINUE;
        case Lpp_Message_Info::BODY_REQUEST_CAPABILITIES:
            if (!send_pos(supl_lpp::make_provide_capabilities(request, info)))
                {
                    return STEP_FAILED;
                }
            return STEP_CONTINUE;
        case Lpp_Message_Info::BODY_REQUEST_LOCATION_INFORMATION:
            // The client never reports position or measurements
            send_pos(supl_lpp::make_error(info, false));
            fail(SESSION_PROTOCOL_ERROR, "the server asked for location information", StatusCode_posMethodMismatch);
            return STEP_FAILED;
        case Lpp_Message_Info::BODY_ERROR:
        case Lpp_Message_Info::BODY_ABORT:
            fail(SESSION_PROTOCOL_ERROR, "the server reported an LPP error or abort", StatusCode_posMethodFailure);
            return STEP_FAILED;
        case Lpp_Message_Info::BODY_NONE:
            return STEP_CONTINUE;
        default:
            send_pos(supl_lpp::make_error(info, false));
            fail(SESSION_PROTOCOL_ERROR, "unexpected LPP message", StatusCode_unexpectedMessage);
            return STEP_FAILED;
        }
}


Supl_Lpp_Session::Result Supl_Lpp_Session::run(const Supl_Lpp_Cell& cell, const Lpp_Agnss_Request& request)
{
    d_assistance.clear();
    d_assistance_size = 0;
    d_set_session.clear();
    d_slp_session.clear();
    d_error.clear();
    d_result = SESSION_OK;
    if (d_stream == nullptr)
        {
            d_error = "no connection";
            return SESSION_BAD_REQUEST;
        }
    const char* bad_cell = cell_error(cell);
    if (bad_cell != nullptr)
        {
            d_error = bad_cell;
            return SESSION_BAD_REQUEST;
        }
    const std::vector<uint8_t> lpp_request = supl_lpp::make_request_assistance_data(request, LPP_TRANSACTION);
    if (lpp_request.empty())
        {
            d_error = "no system to ask for";
            return SESSION_BAD_REQUEST;
        }

    // Reads and decodes one ULP message; on failure the reason is recorded
    const auto next = [this]() -> supl_lpp::Ulp_Ptr {
        std::vector<uint8_t> buffer;
        const int status = receive(&buffer);
        if (status == 0)
            {
                fail(SESSION_TRANSPORT_ERROR, "no answer from the server", NO_STATUS);
                return {};
            }
        std::string reason = "impossible length";
        supl_lpp::Ulp_Ptr pdu;
        if (status > 0)
            {
                pdu = supl_lpp::decode_ulp(buffer.data(), buffer.size(), &reason);
            }
        if (!pdu)
            {
                fail(SESSION_PROTOCOL_ERROR, "ULP message refused: " + reason, StatusCode_protocolError);
            }
        else if (pdu->version.maj != ULP_VERSION_MAJOR)
            {
                fail(SESSION_PROTOCOL_ERROR, "ULP version not supported", StatusCode_versionNotSupported);
                pdu.reset();
            }
        return pdu;
    };

    if (!send_start(cell))
        {
            return d_result;
        }
    supl_lpp::Ulp_Ptr pdu = next();
    if (!pdu)
        {
            return d_result;
        }
    if (pdu->message.present == UlpMessage_PR_msSUPLEND)
        {
            const StatusCode_t* status = pdu->message.choice.msSUPLEND.statusCode;
            d_error = "the server refused the session" + (status != nullptr ? ", status " + std::to_string(*status) : std::string());
            d_result = SESSION_PROTOCOL_ERROR;
            return d_result;
        }
    if (pdu->message.present != UlpMessage_PR_msSUPLRESPONSE)
        {
            return fail(SESSION_PROTOCOL_ERROR, "SUPL RESPONSE expected", StatusCode_unexpectedMessage);
        }
    if (!same_session(*pdu, d_set_session, d_slp_session) || pdu->sessionID.slpSessionID == nullptr)
        {
            return fail(SESSION_PROTOCOL_ERROR, "session identity mismatch", StatusCode_invalidSessionId);
        }
    d_slp_session = supl_lpp::encode_type(&asn_DEF_SlpSessionID, pdu->sessionID.slpSessionID);
    LOG(INFO) << "SUPL: received SUPL RESPONSE, positioning method " << pdu->message.choice.msSUPLRESPONSE.posMethod;

    if (!send_pos_init(cell, lpp_request))
        {
            return d_result;
        }
    for (size_t count = 0; count < MAX_RECEIVED_MESSAGES; count++)
        {
            pdu = next();
            if (!pdu)
                {
                    return d_result;
                }
            if (pdu->message.present == UlpMessage_PR_msSUPLEND)
                {
                    const StatusCode_t* status = pdu->message.choice.msSUPLEND.statusCode;
                    d_error = "the server ended the session" + (status != nullptr ? ", status " + std::to_string(*status) : std::string());
                    d_result = SESSION_PROTOCOL_ERROR;
                    return d_result;
                }
            if (pdu->message.present != UlpMessage_PR_msSUPLPOS)
                {
                    return fail(SESSION_PROTOCOL_ERROR, "SUPL POS expected", StatusCode_unexpectedMessage);
                }
            if (!same_session(*pdu, d_set_session, d_slp_session))
                {
                    return fail(SESSION_PROTOCOL_ERROR, "session identity mismatch", StatusCode_invalidSessionId);
                }
            const PosPayLoad_t& payload = pdu->message.choice.msSUPLPOS.posPayLoad;
            if (payload.present != PosPayLoad_PR_ver2_PosPayLoad_extension ||
                payload.choice.ver2_PosPayLoad_extension.lPPPayload == nullptr)
                {
                    return fail(SESSION_PROTOCOL_ERROR, "SUPL POS without an LPP payload", StatusCode_posProtocolMismatch);
                }
            const auto& list = payload.choice.ver2_PosPayLoad_extension.lPPPayload->list;
            bool done = false;
            for (int i = 0; i < list.count; i++)
                {
                    const OCTET_STRING_t* octets = list.array[i];
                    const std::vector<uint8_t> lpp_message(octets->buf, octets->buf + octets->size);
                    const Step step = handle_lpp(lpp_message, request);
                    if (step == STEP_FAILED)
                        {
                            return d_result;
                        }
                    done = done || step == STEP_DONE;
                }
            if (done)
                {
                    // The data is complete: a failure to say goodbye does not matter
                    send_end(NO_STATUS);
                    d_error.clear();
                    d_result = SESSION_OK;
                    return d_result;
                }
        }
    return fail(SESSION_PROTOCOL_ERROR, "too many messages", StatusCode_resourceShortage);
}
