/*!
 * \file lpp_agnss_request.cc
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

#include "lpp_agnss_request.h"
#include "supl_lpp_codec.h"
#include <GNSS-AuxiliaryInformationReq.h>
#include <GNSS-AuxiliaryInformationSupport.h>
#include <A-GNSS-ProvideCapabilities.h>
#include <A-GNSS-RequestAssistanceData.h>
#include <Acknowledgement.h>
#include <AssistanceDataSupportList.h>
#include <CommonIEsError.h>
#include <GNSS-AlmanacReq.h>
#include <GNSS-AlmanacSupport.h>
#include <GNSS-CommonAssistDataReq.h>
#include <GNSS-GenericAssistDataReq.h>
#include <GNSS-GenericAssistDataReqElement.h>
#include <GNSS-GenericAssistDataSupportElement.h>
#include <GNSS-ID.h>
#include <GNSS-IonosphericModelReq.h>
#include <GNSS-IonosphericModelSupport.h>
#include <GNSS-NavigationModelReq.h>
#include <GNSS-NavigationModelSupport.h>
#include <GNSS-ReferenceLocationReq.h>
#include <GNSS-ReferenceLocationSupport.h>
#include <GNSS-ReferenceTimeReq.h>
#include <GNSS-ReferenceTimeSupport.h>
#include <GNSS-SupportElement.h>
#include <GNSS-SupportList.h>
#include <GNSS-TimeModelElementReq.h>
#include <GNSS-TimeModelListReq.h>
#include <GNSS-TimeModelListSupport.h>
#include <GNSS-UTC-ModelReq.h>
#include <GNSS-UTC-ModelSupport.h>
#include <LPP-TransactionID.h>

namespace supl_lpp
{
namespace
{
// gnss-TO-ID values of TS 37.355
const int64_t TO_ID_GPS = 1;
const int64_t TO_ID_GALILEO = 2;

// What the mapper reads for one system
struct System_Support
{
    int64_t gnss_id;
    uint64_t signals;  // GNSS-SignalIDs, bit 0 first
    uint64_t model;    // clock and orbit model, bit 0 is Model-1
    uint64_t utc;      // UTC model
    uint64_t almanac;  // almanac model, 0 if not read
    bool auxiliary;
};


std::vector<System_Support> systems_of(const Lpp_Agnss_Request& request)
{
    std::vector<System_Support> systems;
    if (request.gps)
        {
            // L1 C/A, L2C, L5; NAV models; UTC Model-1; NAV almanac
            const System_Support gps = {GNSS_ID__gnss_id_gps, 0xB0, 0x40, 0x80, request.almanac ? 0x40U : 0U, false};
            systems.push_back(gps);
        }
    if (request.galileo)
        {
            // E1, E5a, E5b, E6; Model-1; UTC Model-1
            const System_Support galileo = {GNSS_ID__gnss_id_galileo, 0xF0, 0x80, 0x80, 0, false};
            systems.push_back(galileo);
        }
    if (request.glonass)
        {
            // G1, G2; Model-4; UTC Model-3; almanac Model-5; channel numbers
            const System_Support glonass = {GNSS_ID__gnss_id_glonass, 0xC0, 0x10, 0x20, request.almanac ? 0x08U : 0U, true};
            systems.push_back(glonass);
        }
    if (request.beidou)
        {
            // B1I, B3I; Model-6; UTC Model-5; almanac Model-7
            const System_Support beidou = {GNSS_ID__gnss_id_bds, 0x90, 0x04, 0x08, request.almanac ? 0x02U : 0U, false};
            systems.push_back(beidou);
        }
    if (request.qzss)
        {
            // L1 C/A, L5; NAV models; UTC Model-1
            const System_Support qzss = {GNSS_ID__gnss_id_qzss, 0x90, 0x40, 0x80, 0, false};
            systems.push_back(qzss);
        }
    return systems;
}


Lpp_Ptr new_message(bool has_transaction, int initiator, int transaction_number, bool end_transaction, LPP_MessageBody__c1_PR body)
{
    Lpp_Ptr msg(znew<LPP_Message_t>());
    if (has_transaction)
        {
            msg->transactionID = znew<LPP_TransactionID_t>();
            msg->transactionID->initiator = initiator;
            msg->transactionID->transactionNumber = transaction_number;
        }
    msg->endTransaction = end_transaction ? 1 : 0;
    msg->lpp_MessageBody = znew<LPP_MessageBody_t>();
    msg->lpp_MessageBody->present = LPP_MessageBody_PR_c1;
    msg->lpp_MessageBody->choice.c1.present = body;
    return msg;
}


BIT_STRING_t* new_bits(uint64_t value, int nbits)
{
    auto* bits = znew<BIT_STRING_t>();
    try
        {
            set_bits(bits, value, nbits);
        }
    catch (const std::bad_alloc&)
        {
            free(bits);
            throw;
        }
    return bits;
}


void add_time_model_request(GNSS_GenericAssistDataReqElement_t* element, int64_t to_id)
{
    element->gnss_TimeModelsReq = znew<GNSS_TimeModelListReq_t>();
    auto* model = znew<GNSS_TimeModelElementReq_t>();
    add_to_list(&element->gnss_TimeModelsReq->list, model);
    model->gnss_TO_IDsReq = to_id;
    model->deltaTreq = 1;
}


void add_system_request(GNSS_GenericAssistDataReq_t* list, const System_Support& system, const Lpp_Agnss_Request& request)
{
    auto* element = znew<GNSS_GenericAssistDataReqElement_t>();
    add_to_list(&list->list, element);
    element->gnss_ID.gnss_id = system.gnss_id;
    if (system.gnss_id == GNSS_ID__gnss_id_galileo || system.gnss_id == GNSS_ID__gnss_id_glonass)
        {
            add_time_model_request(element, TO_ID_GPS);
        }
    else if (system.gnss_id == GNSS_ID__gnss_id_gps && request.galileo)
        {
            add_time_model_request(element, TO_ID_GALILEO);
        }
    if (request.navigation_model)
        {
            auto* nav = znew<GNSS_NavigationModelReq_t>();
            element->gnss_NavigationModelReq = nav;
            nav->present = GNSS_NavigationModelReq_PR_reqNavList;
            set_bits(&nav->choice.reqNavList.svReqList, ~0ULL, 64);
            if (system.gnss_id == GNSS_ID__gnss_id_gps || system.gnss_id == GNSS_ID__gnss_id_qzss)
                {
                    nav->choice.reqNavList.addNavparamReq = znew<BOOLEAN_t>();
                    *nav->choice.reqNavList.addNavparamReq = 1;
                }
        }
    if (system.almanac != 0)
        {
            element->gnss_AlmanacReq = znew<GNSS_AlmanacReq_t>();
        }
    element->gnss_UTCModelReq = znew<GNSS_UTC_ModelReq_t>();
    if (system.auxiliary)
        {
            element->gnss_AuxiliaryInformationReq = znew<GNSS_AuxiliaryInformationReq_t>();
        }
}


void add_system_support(A_GNSS_ProvideCapabilities_t* caps, const System_Support& system)
{
    auto* element = znew<GNSS_SupportElement_t>();
    add_to_list(&caps->gnss_SupportList->list, element);
    element->gnss_ID.gnss_id = system.gnss_id;
    // standalone and UE-based
    set_bits(&element->agnss_Modes.posModes, 0xC0, 8);
    set_bits(&element->gnss_Signals.gnss_SignalIDs, system.signals, 8);
    element->adr_Support = 0;
    element->velocityMeasurementSupport = 0;

    auto* data = znew<GNSS_GenericAssistDataSupportElement_t>();
    add_to_list(&caps->assistanceDataSupportList->gnss_GenericAssistanceDataSupport.list, data);
    data->gnss_ID.gnss_id = system.gnss_id;
    data->gnss_TimeModelsSupport = znew<GNSS_TimeModelListSupport_t>();
    data->gnss_NavigationModelSupport = znew<GNSS_NavigationModelSupport_t>();
    data->gnss_NavigationModelSupport->clockModel = new_bits(system.model, 8);
    data->gnss_NavigationModelSupport->orbitModel = new_bits(system.model, 8);
    if (system.almanac != 0)
        {
            data->gnss_AlmanacSupport = znew<GNSS_AlmanacSupport_t>();
            data->gnss_AlmanacSupport->almanacModel = new_bits(system.almanac, 8);
        }
    data->gnss_UTC_ModelSupport = znew<GNSS_UTC_ModelSupport_t>();
    data->gnss_UTC_ModelSupport->utc_Model = new_bits(system.utc, 8);
    if (system.auxiliary)
        {
            data->gnss_AuxiliaryInformationSupport = znew<GNSS_AuxiliaryInformationSupport_t>();
        }
}


Lpp_Message_Info::Body body_of(const LPP_Message_t& msg)
{
    if (msg.lpp_MessageBody == nullptr)
        {
            return Lpp_Message_Info::BODY_NONE;
        }
    if (msg.lpp_MessageBody->present != LPP_MessageBody_PR_c1)
        {
            return Lpp_Message_Info::BODY_OTHER;
        }
    switch (msg.lpp_MessageBody->choice.c1.present)
        {
        case LPP_MessageBody__c1_PR_requestCapabilities:
            return Lpp_Message_Info::BODY_REQUEST_CAPABILITIES;
        case LPP_MessageBody__c1_PR_provideCapabilities:
            return Lpp_Message_Info::BODY_PROVIDE_CAPABILITIES;
        case LPP_MessageBody__c1_PR_requestAssistanceData:
            return Lpp_Message_Info::BODY_REQUEST_ASSISTANCE_DATA;
        case LPP_MessageBody__c1_PR_provideAssistanceData:
            return Lpp_Message_Info::BODY_PROVIDE_ASSISTANCE_DATA;
        case LPP_MessageBody__c1_PR_requestLocationInformation:
            return Lpp_Message_Info::BODY_REQUEST_LOCATION_INFORMATION;
        case LPP_MessageBody__c1_PR_provideLocationInformation:
            return Lpp_Message_Info::BODY_PROVIDE_LOCATION_INFORMATION;
        case LPP_MessageBody__c1_PR_abort:
            return Lpp_Message_Info::BODY_ABORT;
        case LPP_MessageBody__c1_PR_error:
            return Lpp_Message_Info::BODY_ERROR;
        default:
            return Lpp_Message_Info::BODY_OTHER;
        }
}
}  // namespace


std::vector<uint8_t> make_request_assistance_data(const Lpp_Agnss_Request& request, int transaction_number)
{
    const std::vector<System_Support> systems = systems_of(request);
    if (systems.empty())
        {
            return {};
        }
    const Lpp_Ptr msg = new_message(true, INITIATOR_TARGET_DEVICE, transaction_number, false, LPP_MessageBody__c1_PR_requestAssistanceData);
    RequestAssistanceData_t& body = msg->lpp_MessageBody->choice.c1.choice.requestAssistanceData;
    body.criticalExtensions.present = RequestAssistanceData__criticalExtensions_PR_c1;
    body.criticalExtensions.choice.c1.present = RequestAssistanceData__criticalExtensions__c1_PR_requestAssistanceData_r9;
    auto* agnss = znew<A_GNSS_RequestAssistanceData_t>();
    body.criticalExtensions.choice.c1.choice.requestAssistanceData_r9.a_gnss_RequestAssistanceData = agnss;

    auto* common = znew<GNSS_CommonAssistDataReq_t>();
    agnss->gnss_CommonAssistDataReq = common;
    if (request.beidou_ionosphere_only)
        {
            // A Klobuchar request carries one data ID: '01' is BeiDou
            common->gnss_IonosphericModelReq = znew<GNSS_IonosphericModelReq_t>();
            common->gnss_IonosphericModelReq->klobucharModelReq = new_bits(1, 2);
            agnss->gnss_GenericAssistDataReq = znew<GNSS_GenericAssistDataReq_t>();
            auto* element = znew<GNSS_GenericAssistDataReqElement_t>();
            add_to_list(&agnss->gnss_GenericAssistDataReq->list, element);
            element->gnss_ID.gnss_id = GNSS_ID__gnss_id_bds;
            return encode_lpp(msg.get());
        }
    // GPS time preferred, then Galileo System Time
    common->gnss_ReferenceTimeReq = znew<GNSS_ReferenceTimeReq_t>();
    const int64_t time_preference[2] = {GNSS_ID__gnss_id_gps, GNSS_ID__gnss_id_galileo};
    for (const int64_t gnss_id : time_preference)
        {
            auto* id = znew<GNSS_ID_t>();
            add_to_list(&common->gnss_ReferenceTimeReq->gnss_TimeReqPrefList.list, id);
            id->gnss_id = gnss_id;
        }
    common->gnss_ReferenceLocationReq = znew<GNSS_ReferenceLocationReq_t>();
    // Klobuchar model of GPS (data ID '00'), also used for GLONASS
    common->gnss_IonosphericModelReq = znew<GNSS_IonosphericModelReq_t>();
    common->gnss_IonosphericModelReq->klobucharModelReq = new_bits(0, 2);
    if (request.galileo)
        {
            common->gnss_IonosphericModelReq->neQuickModelReq = znew<NULL_t>();
        }

    agnss->gnss_GenericAssistDataReq = znew<GNSS_GenericAssistDataReq_t>();
    for (const auto& system : systems)
        {
            add_system_request(agnss->gnss_GenericAssistDataReq, system, request);
        }
    return encode_lpp(msg.get());
}


std::vector<uint8_t> make_provide_capabilities(const Lpp_Agnss_Request& request, const Lpp_Message_Info& received)
{
    const Lpp_Ptr msg = new_message(received.has_transaction, received.initiator, received.transaction_number, true, LPP_MessageBody__c1_PR_provideCapabilities);
    ProvideCapabilities_t& body = msg->lpp_MessageBody->choice.c1.choice.provideCapabilities;
    body.criticalExtensions.present = ProvideCapabilities__criticalExtensions_PR_c1;
    body.criticalExtensions.choice.c1.present = ProvideCapabilities__criticalExtensions__c1_PR_provideCapabilities_r9;
    const std::vector<System_Support> systems = systems_of(request);
    if (!systems.empty())
        {
            auto* caps = znew<A_GNSS_ProvideCapabilities_t>();
            body.criticalExtensions.choice.c1.choice.provideCapabilities_r9.a_gnss_ProvideCapabilities = caps;
            caps->gnss_SupportList = znew<GNSS_SupportList_t>();
            caps->assistanceDataSupportList = znew<AssistanceDataSupportList_t>();
            GNSS_CommonAssistanceDataSupport_t& common = caps->assistanceDataSupportList->gnss_CommonAssistanceDataSupport;
            // GPS time and Galileo System Time
            common.gnss_ReferenceTimeSupport = znew<GNSS_ReferenceTimeSupport_t>();
            set_bits(&common.gnss_ReferenceTimeSupport->gnss_SystemTime.gnss_ids, 0x90, 8);
            common.gnss_ReferenceLocationSupport = znew<GNSS_ReferenceLocationSupport_t>();
            // Klobuchar, and NeQuick with Galileo
            common.gnss_IonosphericModelSupport = znew<GNSS_IonosphericModelSupport_t>();
            set_bits(&common.gnss_IonosphericModelSupport->ionoModel, request.galileo ? 0xC0 : 0x80, 8);
            for (const auto& system : systems)
                {
                    add_system_support(caps, system);
                }
        }
    return encode_lpp(msg.get());
}


std::vector<uint8_t> make_error(const Lpp_Message_Info& received, bool coding_error)
{
    const Lpp_Ptr msg = new_message(received.decodable && received.has_transaction, received.initiator, received.transaction_number, true, LPP_MessageBody__c1_PR_error);
    Error_t& body = msg->lpp_MessageBody->choice.c1.choice.error;
    body.present = Error_PR_error_r9;
    body.choice.error_r9.commonIEsError = znew<CommonIEsError_t>();
    body.choice.error_r9.commonIEsError->errorCause = coding_error ? CommonIEsError__errorCause_lppMessageBodyError : CommonIEsError__errorCause_undefined;
    return encode_lpp(msg.get());
}


Lpp_Message_Info read_message_info(const uint8_t* buffer, size_t size)
{
    Lpp_Message_Info info;
    bool accepted = false;
    const Lpp_Ptr msg = decode_lpp_lenient(buffer, size, &accepted, &info.reason);
    if (!msg)
        {
            return info;
        }
    info.decodable = true;
    info.accepted = accepted;
    if (msg->transactionID != nullptr)
        {
            info.has_transaction = true;
            info.initiator = static_cast<int>(msg->transactionID->initiator);
            info.transaction_number = static_cast<int>(msg->transactionID->transactionNumber);
        }
    info.end_transaction = msg->endTransaction != 0;
    info.ack_requested = msg->acknowledgement != nullptr && msg->acknowledgement->ackRequested != 0;
    info.body = body_of(*msg);
    return info;
}
}  // namespace supl_lpp
