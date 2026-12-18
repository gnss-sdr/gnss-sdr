/*!
 * \file lpp_agnss_mapper.cc
 * \brief Conversion of LPP assistance data into GNSS-SDR objects
 * \author Carles Fernandez-Prades, 2026. cfernandez(at)cttc.es
 *
 * Field scales and interpretations follow 3GPP TS 37.355, clause 6.5.2.2.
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

#include "lpp_agnss_mapper.h"
#include "Beidou_DNAV.h"
#include "GLONASS_L1_L2_CA.h"
#include "GNSS_MATH_CONSTANTS.h"
#include "GPS_L1_CA.h"
#include "Galileo_INAV.h"
#include "supl_lpp_codec.h"
#include <GNSS-AuxiliaryInformation.h>
#include <A-GNSS-Error.h>
#include <A-GNSS-ProvideAssistanceData.h>
#include <GNSS-Almanac.h>
#include <GNSS-AlmanacElement.h>
#include <GNSS-CommonAssistData.h>
#include <GNSS-GenericAssistData.h>
#include <GNSS-GenericAssistDataElement.h>
#include <GNSS-ID-GLONASS-SatElement.h>
#include <GNSS-IonosphericModel.h>
#include <GNSS-NavModelSatelliteElement.h>
#include <GNSS-NavigationModel.h>
#include <GNSS-ReferenceLocation.h>
#include <GNSS-ReferenceTime.h>
#include <GNSS-TimeModelElement.h>
#include <GNSS-TimeModelList.h>
#include <GNSS-UTC-Model.h>
#include <KlobucharModelParameter.h>
#include <NeQuickModelParameter.h>
#include <StandardClockModelElement.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace
{
const int64_t SECONDS_PER_DAY = 86400;
const int64_t SECONDS_PER_WEEK = 604800;
const int64_t GPS_EPOCH_UNIX_S = 315964800;   // 1980-01-06 00:00:00 UTC
const int64_t GPS_EPOCH_UNIX_DAYS = 3657;     // 1980-01-06
const int64_t GALILEO_EPOCH_GPS_DAYS = 7168;  // GST origin, GPS week 1024
const int64_t BDS_EPOCH_GPS_DAYS = 9492;      // 2006-01-01
const int64_t BDS_TO_GPS_S = 14;
const int64_t GLONASS_EPOCH_GPS_DAYS = 5839;  // 1996-01-01, first day of N4 = 1
const int64_t GLONASS_TO_UTC_S = 10800;       // GLONASS time is UTC(SU) + 3 h
const int64_t GLONASS_FOUR_YEARS_DAYS = 1461;
const int64_t TO_ID_GPS = 1;
const int GPS_MAX_PRN = 32;
const int GALILEO_MAX_PRN = 36;
const int GLONASS_MAX_SLOT = 24;
const int BEIDOU_MAX_PRN = 63;
const int QZSS_FIRST_PRN = 193;
const int QZSS_MAX_PRN = 202;
const double GLONASS_ALMANAC_MAX_ERROR_M = 1.0e6;  // against the ephemeris position


// Days from 1970-01-01 to a date of the Gregorian calendar
int64_t days_from_civil(int64_t year, int64_t month, int64_t day)
{
    year -= month <= 2 ? 1 : 0;
    const int64_t era = (year >= 0 ? year : year - 399) / 400;
    const int64_t yoe = year - era * 400;
    const int64_t doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
    const int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}


// GPS - UTC at a GPS time, from the leap second table of the receiver
int64_t leap_seconds_at(int64_t gps_seconds)
{
    for (int i = 0; GLONASS_LEAP_SECONDS[i][0] > 0; i++)
        {
            const double* row = GLONASS_LEAP_SECONDS[i];
            const int64_t leap = -static_cast<int64_t>(row[6]);
            const int64_t start = (days_from_civil(static_cast<int64_t>(row[0]), static_cast<int64_t>(row[1]), static_cast<int64_t>(row[2])) - GPS_EPOCH_UNIX_DAYS) * SECONDS_PER_DAY +
                                  static_cast<int64_t>(row[3]) * 3600 + static_cast<int64_t>(row[4]) * 60 + static_cast<int64_t>(row[5]);
            if (gps_seconds - leap >= start)
                {
                    return leap;
                }
        }
    return 0;
}


const char* system_name(int64_t gnss_id)
{
    switch (gnss_id)
        {
        case GNSS_ID__gnss_id_gps:
            return "GPS";
        case GNSS_ID__gnss_id_sbas:
            return "SBAS";
        case GNSS_ID__gnss_id_qzss:
            return "QZSS";
        case GNSS_ID__gnss_id_galileo:
            return "Galileo";
        case GNSS_ID__gnss_id_glonass:
            return "GLONASS";
        case GNSS_ID__gnss_id_bds:
            return "BeiDou";
        case GNSS_ID__gnss_id_navic_v1610:
            return "NavIC";
        default:
            return "unknown system";
        }
}


// GPS time of the reference time of the session
struct Reference_Epoch
{
    int32_t week() const { return static_cast<int32_t>(gps_seconds / SECONDS_PER_WEEK); }
    int32_t tow() const { return static_cast<int32_t>(gps_seconds % SECONDS_PER_WEEK); }
    int64_t bdt_seconds() const { return gps_seconds - BDS_EPOCH_GPS_DAYS * SECONDS_PER_DAY - BDS_TO_GPS_S; }
    // Days of GLONASS time since 1996-01-01
    int64_t glonass_day() const { return (gps_seconds - leap_seconds_at(gps_seconds) + GLONASS_TO_UTC_S) / SECONDS_PER_DAY - GLONASS_EPOCH_GPS_DAYS; }
    int64_t gps_seconds{};
    int32_t msec{};
    bool valid{};
};


class Mapper
{
public:
    explicit Mapper(Lpp_Agnss_Data* data) : d_data(data) {}
    void read_common(const GNSS_CommonAssistData_t& common);
    void read_models(const GNSS_GenericAssistDataElement_t& element);
    void set_time();
    void read_satellites(const GNSS_GenericAssistDataElement_t& element);
    void check_glonass_almanac();
    void note(const std::string& text) { d_data->notes.push_back(text); }
    void note_skipped();

private:
    void read_reference_time(const GNSS_ReferenceTime_t& ref);
    void read_reference_location(const GNSS_ReferenceLocation_t& ref);
    void read_ionosphere(const GNSS_IonosphericModel_t& iono);
    void read_utc(int64_t gnss_id, const GNSS_UTC_Model_t& utc);
    void read_time_models(int64_t gnss_id, const GNSS_TimeModelList_t& list);
    void read_glonass_channels(const GNSS_AuxiliaryInformation_t& aux);
    void read_navigation_model(int64_t gnss_id, const GNSS_NavigationModel_t& model);
    void read_almanac(int64_t gnss_id, const GNSS_Almanac_t& almanac);
    void read_glonass_almanac(const GNSS_Almanac_t& almanac);
    void read_beidou_almanac(const GNSS_Almanac_t& almanac, int week);
    void map_gps(const GNSS_NavModelSatelliteElement_t& sat, bool qzss);
    void map_galileo(const GNSS_NavModelSatelliteElement_t& sat);
    void map_glonass(const GNSS_NavModelSatelliteElement_t& sat);
    void map_beidou(const GNSS_NavModelSatelliteElement_t& sat);
    void skip(const char* system, int prn, const char* why);
    bool have_epoch();

    Lpp_Agnss_Data* d_data;
    Reference_Epoch d_epoch;
    std::map<int, int> d_glo_channel;
    std::map<std::string, std::string> d_skipped;
    bool d_no_epoch_noted{};
};


void Mapper::skip(const char* system, int prn, const char* why)
{
    std::string& list = d_skipped[std::string(system) + " satellites not mapped (" + why + "):"];
    list += (list.empty() ? " " : ", ") + std::to_string(prn);
}


void Mapper::note_skipped()
{
    for (const auto& skipped : d_skipped)
        {
            note(skipped.first + skipped.second);
        }
    d_skipped.clear();
}


bool Mapper::have_epoch()
{
    if (!d_epoch.valid && !d_no_epoch_noted)
        {
            d_no_epoch_noted = true;
            note("navigation models not mapped: no usable reference time");
        }
    return d_epoch.valid;
}


void Mapper::read_reference_time(const GNSS_ReferenceTime_t& ref)
{
    const GNSS_SystemTime_t& st = ref.gnss_SystemTime;
    int64_t days = st.gnss_DayNumber;
    int64_t offset = 0;
    switch (st.gnss_TimeID.gnss_id)
        {
        case GNSS_ID__gnss_id_gps:
        case GNSS_ID__gnss_id_qzss:
            break;
        case GNSS_ID__gnss_id_galileo:
            days += GALILEO_EPOCH_GPS_DAYS;
            break;
        case GNSS_ID__gnss_id_bds:
            days += BDS_EPOCH_GPS_DAYS;
            offset = BDS_TO_GPS_S;
            break;
        default:
            note(std::string("reference time in ") + system_name(st.gnss_TimeID.gnss_id) + " time not mapped");
            return;
        }
    d_epoch.gps_seconds = days * SECONDS_PER_DAY + st.gnss_TimeOfDay + offset;
    d_epoch.msec = st.gnss_TimeOfDayFrac_msec != nullptr ? static_cast<int32_t>(*st.gnss_TimeOfDayFrac_msec) : 0;
    d_epoch.valid = true;
}


void Mapper::read_reference_location(const GNSS_ReferenceLocation_t& ref)
{
    const EllipsoidPointWithAltitudeAndUncertaintyEllipsoid_t& loc = ref.threeDlocation;
    const double sign = loc.latitudeSign == EllipsoidPointWithAltitudeAndUncertaintyEllipsoid__latitudeSign_south ? -1.0 : 1.0;
    d_data->ref_location.lat = sign * static_cast<double>(loc.degreesLatitude) * 90.0 / 8388608.0;
    d_data->ref_location.lon = static_cast<double>(loc.degreesLongitude) * 360.0 / 16777216.0;
    // Uncertainty code K of TS 23.032, as in the RRLP client
    d_data->ref_location.uncertainty = static_cast<double>(std::max(loc.uncertaintySemiMajor, loc.uncertaintySemiMinor));
    d_data->ref_location.valid = true;
}


void Mapper::read_ionosphere(const GNSS_IonosphericModel_t& iono)
{
    if (iono.klobucharModel != nullptr)
        {
            const KlobucharModelParameter_t& k = *iono.klobucharModel;
            uint64_t data_id = 0;
            if (supl_lpp::get_bits(k.dataID, 2, &data_id) && data_id == 0)
                {
                    Gps_Iono& out = d_data->gps_iono;
                    out.alpha0 = static_cast<double>(k.alfa0) * ALPHA_0_LSB;
                    out.alpha1 = static_cast<double>(k.alfa1) * ALPHA_1_LSB;
                    out.alpha2 = static_cast<double>(k.alfa2) * ALPHA_2_LSB;
                    out.alpha3 = static_cast<double>(k.alfa3) * ALPHA_3_LSB;
                    out.beta0 = static_cast<double>(k.beta0) * BETA_0_LSB;
                    out.beta1 = static_cast<double>(k.beta1) * BETA_1_LSB;
                    out.beta2 = static_cast<double>(k.beta2) * BETA_2_LSB;
                    out.beta3 = static_cast<double>(k.beta3) * BETA_3_LSB;
                    out.valid = true;
                }
            else if (data_id == 1)
                {
                    Beidou_Dnav_Iono& out = d_data->bds_iono;
                    out.alpha0 = static_cast<double>(k.alfa0) * D1_ALPHA0_LSB;
                    out.alpha1 = static_cast<double>(k.alfa1) * D1_ALPHA1_LSB;
                    out.alpha2 = static_cast<double>(k.alfa2) * D1_ALPHA2_LSB;
                    out.alpha3 = static_cast<double>(k.alfa3) * D1_ALPHA3_LSB;
                    out.beta0 = static_cast<double>(k.beta0) * D1_BETA0_LSB;
                    out.beta1 = static_cast<double>(k.beta1) * D1_BETA1_LSB;
                    out.beta2 = static_cast<double>(k.beta2) * D1_BETA2_LSB;
                    out.beta3 = static_cast<double>(k.beta3) * D1_BETA3_LSB;
                    out.valid = true;
                }
            else
                {
                    note("Klobuchar model not mapped: its data ID is not the one of GPS or BeiDou");
                }
        }
    if (iono.neQuickModel != nullptr)
        {
            const NeQuickModelParameter_t& n = *iono.neQuickModel;
            Galileo_Iono& out = d_data->gal_iono;
            out.ai0 = static_cast<double>(n.ai0) * AI0_5_LSB;
            out.ai1 = static_cast<double>(n.ai1) * AI1_5_LSB;
            out.ai2 = static_cast<double>(n.ai2) * AI2_5_LSB;
            // An absent disturbance flag means unknown
            out.Region1_flag = n.ionoStormFlag1 != nullptr && *n.ionoStormFlag1 != 0;
            out.Region2_flag = n.ionoStormFlag2 != nullptr && *n.ionoStormFlag2 != 0;
            out.Region3_flag = n.ionoStormFlag3 != nullptr && *n.ionoStormFlag3 != 0;
            out.Region4_flag = n.ionoStormFlag4 != nullptr && *n.ionoStormFlag4 != 0;
            out.Region5_flag = n.ionoStormFlag5 != nullptr && *n.ionoStormFlag5 != 0;
            out.valid = true;
        }
}


void Mapper::read_common(const GNSS_CommonAssistData_t& common)
{
    if (common.gnss_ReferenceTime != nullptr)
        {
            read_reference_time(*common.gnss_ReferenceTime);
        }
    if (common.gnss_ReferenceLocation != nullptr)
        {
            read_reference_location(*common.gnss_ReferenceLocation);
        }
    if (common.gnss_IonosphericModel != nullptr)
        {
            read_ionosphere(*common.gnss_IonosphericModel);
        }
}


void Mapper::read_utc(int64_t gnss_id, const GNSS_UTC_Model_t& utc)
{
    if (gnss_id == GNSS_ID__gnss_id_gps && utc.present == GNSS_UTC_Model_PR_utcModel1)
        {
            const UTC_ModelSet1_t& in = utc.choice.utcModel1;
            Gps_Utc_Model& out = d_data->gps_utc;
            out.A0 = static_cast<double>(in.gnss_Utc_A0) * A_0_LSB;
            out.A1 = static_cast<double>(in.gnss_Utc_A1) * A_1_LSB;
            out.A2 = 0.0;
            out.tot = static_cast<int32_t>(in.gnss_Utc_Tot) * static_cast<int32_t>(T_OT_LSB);
            out.WN_T = static_cast<int32_t>(in.gnss_Utc_WNt);
            out.DeltaT_LS = static_cast<int32_t>(in.gnss_Utc_DeltaTls);
            out.WN_LSF = static_cast<int32_t>(in.gnss_Utc_WNlsf);
            out.DN = static_cast<int32_t>(in.gnss_Utc_DN);
            out.DeltaT_LSF = static_cast<int32_t>(in.gnss_Utc_DeltaTlsf);
            out.valid = true;
        }
    else if (gnss_id == GNSS_ID__gnss_id_galileo && utc.present == GNSS_UTC_Model_PR_utcModel1)
        {
            const UTC_ModelSet1_t& in = utc.choice.utcModel1;
            Galileo_Utc_Model& out = d_data->gal_utc;
            out.A0 = static_cast<double>(in.gnss_Utc_A0) * A0_6_LSB;
            out.A1 = static_cast<double>(in.gnss_Utc_A1) * A1_6_LSB;
            // Scale factor 2^12 s also for Galileo in UTC-ModelSet1
            out.tot = static_cast<int32_t>(in.gnss_Utc_Tot) * static_cast<int32_t>(T_OT_LSB);
            out.WNot = static_cast<int32_t>(in.gnss_Utc_WNt);
            out.Delta_tLS = static_cast<int32_t>(in.gnss_Utc_DeltaTls);
            out.WN_LSF = static_cast<int32_t>(in.gnss_Utc_WNlsf);
            out.DN = static_cast<int32_t>(in.gnss_Utc_DN);
            out.Delta_tLSF = static_cast<int32_t>(in.gnss_Utc_DeltaTlsf);
            out.flag_utc_model = true;
        }
    else if (gnss_id == GNSS_ID__gnss_id_qzss && utc.present == GNSS_UTC_Model_PR_utcModel1)
        {
            const UTC_ModelSet1_t& in = utc.choice.utcModel1;
            Qzss_Utc_Model& out = d_data->qzss_utc;
            out.A0 = static_cast<double>(in.gnss_Utc_A0) * A_0_LSB;
            out.A1 = static_cast<double>(in.gnss_Utc_A1) * A_1_LSB;
            out.A2 = 0.0;
            out.tot = static_cast<int32_t>(in.gnss_Utc_Tot) * static_cast<int32_t>(T_OT_LSB);
            out.WN_T = static_cast<int32_t>(in.gnss_Utc_WNt);
            out.DeltaT_LS = static_cast<int32_t>(in.gnss_Utc_DeltaTls);
            out.WN_LSF = static_cast<int32_t>(in.gnss_Utc_WNlsf);
            out.DN = static_cast<int32_t>(in.gnss_Utc_DN);
            out.DeltaT_LSF = static_cast<int32_t>(in.gnss_Utc_DeltaTlsf);
            out.valid = true;
        }
    else if (gnss_id == GNSS_ID__gnss_id_bds && utc.present == GNSS_UTC_Model_PR_utcModel5_r12)
        {
            const UTC_ModelSet5_r12_t& in = utc.choice.utcModel5_r12;
            Beidou_Dnav_Utc_Model& out = d_data->bds_utc;
            out.A0_UTC = static_cast<double>(in.utcA0_r12) * D1_A0UTC_LSB;
            out.A1_UTC = static_cast<double>(in.utcA1_r12) * D1_A1UTC_LSB;
            out.DeltaT_LS = static_cast<int>(in.utcDeltaTls_r12);
            out.WN_LSF = static_cast<int>(in.utcWNlsf_r12);
            out.DN = static_cast<int>(in.utcDN_r12);
            out.DeltaT_LSF = static_cast<double>(in.utcDeltaTlsf_r12);
            out.valid = true;
        }
    else if (gnss_id == GNSS_ID__gnss_id_glonass && utc.present == GNSS_UTC_Model_PR_utcModel3)
        {
            const UTC_ModelSet3_t& in = utc.choice.utcModel3;
            Glonass_Gnav_Utc_Model& out = d_data->glo_utc;
            uint64_t kp = 0;
            out.d_N_A = static_cast<double>(in.nA);
            out.d_tau_c = static_cast<double>(in.tauC) * TWO_N31;
            out.d_B1 = in.b1 != nullptr ? static_cast<double>(*in.b1) * TWO_N10 : 0.0;
            out.d_B2 = in.b2 != nullptr ? static_cast<double>(*in.b2) * TWO_N16 : 0.0;
            out.d_KP = in.kp != nullptr && supl_lpp::get_bits(*in.kp, 2, &kp) ? static_cast<double>(kp) : 0.0;
            out.valid = true;
        }
    else
        {
            note(std::string(system_name(gnss_id)) + " UTC model not mapped");
        }
}


void Mapper::read_time_models(int64_t gnss_id, const GNSS_TimeModelList_t& list)
{
    for (int i = 0; i < list.list.count; i++)
        {
            const GNSS_TimeModelElement_t& in = *list.list.array[i];
            const double a0 = static_cast<double>(in.tA0) * TWO_N35;
            const double a1 = in.tA1 != nullptr ? static_cast<double>(*in.tA1) * TWO_N51 : 0.0;
            const int64_t t0 = static_cast<int64_t>(in.gnss_TimeModelRefTime) * 16;
            // only GGTO from the Galileo element: the sign of the other models is not reliable
            if (gnss_id == GNSS_ID__gnss_id_galileo && in.gnss_TO_ID == TO_ID_GPS)
                {
                    if (t0 >= SECONDS_PER_WEEK || (a1 != 0.0 && in.weekNumber == nullptr))
                        {
                            note("GPS to Galileo time offset not mapped: reference time out of range or without week");
                            continue;
                        }
                    Galileo_Utc_Model& out = d_data->gal_utc;
                    out.A_0G = a0;
                    out.A_1G = a1;
                    out.t_0G = static_cast<int32_t>(t0);
                    out.WN_0G = in.weekNumber != nullptr ? static_cast<int32_t>(*in.weekNumber % 64) : 0;
                    out.flag_GGTO = true;
                }
        }
}


void Mapper::read_glonass_channels(const GNSS_AuxiliaryInformation_t& aux)
{
    if (aux.present != GNSS_AuxiliaryInformation_PR_gnss_ID_GLONASS)
        {
            return;
        }
    const GNSS_ID_GLONASS_t& list = aux.choice.gnss_ID_GLONASS;
    for (int i = 0; i < list.list.count; i++)
        {
            const GNSS_ID_GLONASS_SatElement_t& sat = *list.list.array[i];
            if (sat.channelNumber != nullptr)
                {
                    d_glo_channel[static_cast<int>(sat.svID.satellite_id) + 1] = static_cast<int>(*sat.channelNumber);
                }
        }
}


void Mapper::read_models(const GNSS_GenericAssistDataElement_t& element)
{
    const int64_t gnss_id = element.gnss_ID.gnss_id;
    if (element.gnss_UTC_Model != nullptr)
        {
            read_utc(gnss_id, *element.gnss_UTC_Model);
        }
    if (element.gnss_TimeModels != nullptr)
        {
            read_time_models(gnss_id, *element.gnss_TimeModels);
        }
    if (element.gnss_AuxiliaryInformation != nullptr && gnss_id == GNSS_ID__gnss_id_glonass)
        {
            read_glonass_channels(*element.gnss_AuxiliaryInformation);
        }
}


void Mapper::set_time()
{
    if (!d_epoch.valid)
        {
            if (d_data->glo_utc.valid)
                {
                    // N4 comes from the reference time
                    d_data->glo_utc.valid = false;
                    note("GLONASS UTC model not mapped: no usable reference time");
                }
            return;
        }
    const int64_t leap = d_data->gps_utc.valid ? d_data->gps_utc.DeltaT_LS : leap_seconds_at(d_epoch.gps_seconds);
    Agnss_Ref_Time& ref = d_data->ref_time;
    ref.week = static_cast<double>(d_epoch.week());
    ref.tow = static_cast<double>(d_epoch.tow()) + static_cast<double>(d_epoch.msec) / 1000.0;
    ref.seconds = static_cast<double>(d_epoch.gps_seconds + GPS_EPOCH_UNIX_S - leap);
    ref.microseconds = static_cast<double>(d_epoch.msec) * 1000.0;
    ref.valid = true;

    if (d_data->gal_iono.valid)
        {
            d_data->gal_iono.WN = d_epoch.week() - 1024;
            d_data->gal_iono.tow = d_epoch.tow();
        }

    const int64_t glonass_seconds = d_epoch.gps_seconds - leap_seconds_at(d_epoch.gps_seconds) + GLONASS_TO_UTC_S;
    const int64_t glonass_day = glonass_seconds / SECONDS_PER_DAY - GLONASS_EPOCH_GPS_DAYS;
    const int64_t four_year_period = glonass_day / GLONASS_FOUR_YEARS_DAYS + 1;
    d_data->glo_utc.d_N_4 = static_cast<double>(four_year_period);
}


void Mapper::map_gps(const GNSS_NavModelSatelliteElement_t& sat, bool qzss)
{
    const char* system = qzss ? "QZSS" : "GPS";
    const int prn = static_cast<int>(sat.svID.satellite_id) + (qzss ? QZSS_FIRST_PRN : 1);
    uint64_t health = 0;
    uint64_t iod = 0;
    if (prn > (qzss ? QZSS_MAX_PRN : GPS_MAX_PRN) ||
        sat.gnss_ClockModel.present != GNSS_ClockModel_PR_nav_ClockModel ||
        sat.gnss_OrbitModel.present != GNSS_OrbitModel_PR_nav_KeplerianSet ||
        !supl_lpp::get_bits(sat.svHealth, 8, &health) ||
        !supl_lpp::get_bits(sat.iod, 11, &iod) || iod > 1023)
        {
            skip(system, prn, "not an LNAV navigation model");
            return;
        }
    const NAV_ClockModel_t& clk = sat.gnss_ClockModel.choice.nav_ClockModel;
    const NavModelNAV_KeplerianSet_t& orb = sat.gnss_OrbitModel.choice.nav_KeplerianSet;
    if (orb.navAPowerHalf == 0)
        {
            skip(system, prn, "null semi-major axis");
            return;
        }
    Gps_Ephemeris eph;
    if (qzss)
        {
            eph.set_system('J');
        }
    eph.PRN = static_cast<uint32_t>(prn);
    // Bits 1 to 6 of svHealth hold the SV health of subframe 1
    eph.SV_health = static_cast<int32_t>(health >> 2U);
    eph.IODC = static_cast<int32_t>(iod);
    eph.IODE_SF2 = eph.IODC & 0xFF;
    eph.IODE_SF3 = eph.IODC & 0xFF;
    eph.SV_accuracy = static_cast<int32_t>(orb.navURA);
    eph.fit_interval_flag = orb.navFitFlag != 0;

    eph.toc = static_cast<int32_t>(clk.navToc) * T_OC_LSB;
    eph.af2 = static_cast<double>(clk.navaf2) * A_F2_LSB;
    eph.af1 = static_cast<double>(clk.navaf1) * A_F1_LSB;
    eph.af0 = static_cast<double>(clk.navaf0) * A_F0_LSB;
    eph.TGD = static_cast<double>(clk.navTgd) * T_GD_LSB;

    eph.toe = static_cast<int32_t>(orb.navToe) * T_OE_LSB;
    eph.omega = static_cast<double>(orb.navOmega) * OMEGA_LSB;
    eph.delta_n = static_cast<double>(orb.navDeltaN) * DELTA_N_LSB;
    eph.M_0 = static_cast<double>(orb.navM0) * M_0_LSB;
    eph.OMEGAdot = static_cast<double>(orb.navOmegaADot) * OMEGA_DOT_LSB;
    eph.ecc = static_cast<double>(orb.navE) * ECCENTRICITY_LSB;
    eph.idot = static_cast<double>(orb.navIDot) * I_DOT_LSB;
    eph.sqrtA = static_cast<double>(orb.navAPowerHalf) * SQRT_A_LSB;
    eph.i_0 = static_cast<double>(orb.navI0) * I_0_LSB;
    eph.OMEGA_0 = static_cast<double>(orb.navOmegaA0) * OMEGA_0_LSB;
    eph.Crs = static_cast<double>(orb.navCrs) * C_RS_LSB;
    eph.Cis = static_cast<double>(orb.navCis) * C_IS_LSB;
    eph.Cus = static_cast<double>(orb.navCus) * C_US_LSB;
    eph.Crc = static_cast<double>(orb.navCrc) * C_RC_LSB;
    eph.Cic = static_cast<double>(orb.navCic) * C_IC_LSB;
    eph.Cuc = static_cast<double>(orb.navCuc) * C_UC_LSB;
    if (orb.addNAVparam != nullptr)
        {
            eph.code_on_L2 = static_cast<int32_t>(orb.addNAVparam->ephemCodeOnL2);
            eph.L2_P_data_flag = orb.addNAVparam->ephemL2Pflag != 0;
            eph.AODO = static_cast<int32_t>(orb.addNAVparam->ephemAODA) * AODO_LSB;
        }
    // Week of the broadcast message: 10 bits
    eph.WN = d_epoch.week() % 1024;
    eph.tow = d_epoch.tow();
    d_data->gps_ephemeris[prn] = std::move(eph);
}


void Mapper::map_beidou(const GNSS_NavModelSatelliteElement_t& sat)
{
    const int prn = static_cast<int>(sat.svID.satellite_id) + 1;
    uint64_t health = 0;
    if (prn > BEIDOU_MAX_PRN ||
        sat.gnss_ClockModel.present != GNSS_ClockModel_PR_bds_ClockModel_r12 ||
        sat.gnss_OrbitModel.present != GNSS_OrbitModel_PR_bds_KeplerianSet_r12 ||
        !supl_lpp::get_bits(sat.svHealth, 8, &health))
        {
            skip("BeiDou", prn, "not a D1 or D2 navigation model");
            return;
        }
    const BDS_ClockModel_r12_t& clk = sat.gnss_ClockModel.choice.bds_ClockModel_r12;
    const NavModel_BDS_KeplerianSet_r12_t& orb = sat.gnss_OrbitModel.choice.bds_KeplerianSet_r12;
    if (orb.bdsAPowerHalf_r12 == 0 || orb.bdsToe_r12 * 8 >= SECONDS_PER_WEEK || clk.bdsToc_r12 * 8 >= SECONDS_PER_WEEK ||
        d_epoch.bdt_seconds() < 0)
        {
            skip("BeiDou", prn, "parameters out of range");
            return;
        }
    Beidou_Dnav_Ephemeris eph;
    eph.PRN = static_cast<uint32_t>(prn);
    eph.AODC = static_cast<double>(clk.bdsAODC_r12);
    eph.AODE = static_cast<double>(orb.bdsAODE_r12);
    eph.SV_accuracy = static_cast<int>(orb.bdsURAI_r12);
    // Bits 1 and 2 of svHealth hold SatH1 for B1I and for B3I
    eph.SV_health = (health >> 6U) != 0 ? 1 : 0;
    eph.sig_type = 1;
    eph.nav_type = (prn <= 5 || prn >= 59) ? 2 : 1;

    eph.toc = static_cast<int32_t>(clk.bdsToc_r12 * 8);
    eph.af0 = static_cast<double>(clk.bdsA0_r12) * D1_A0_LSB;
    eph.af1 = static_cast<double>(clk.bdsA1_r12) * D1_A1_LSB;
    eph.af2 = static_cast<double>(clk.bdsA2_r12) * D1_A2_LSB;
    eph.TGD1 = static_cast<double>(clk.bdsTgd1_r12) * D1_TGD1_LSB;
    eph.TGD2 = clk.ext1 != nullptr && clk.ext1->bdsTgd2_r16 != nullptr ? static_cast<double>(*clk.ext1->bdsTgd2_r16) * D1_TGD2_LSB : 0.0;

    eph.toe = static_cast<int32_t>(orb.bdsToe_r12 * 8);
    eph.sqrtA = static_cast<double>(orb.bdsAPowerHalf_r12) * D1_SQRT_A_LSB;
    eph.ecc = static_cast<double>(orb.bdsE_r12) * D1_E_LSB;
    eph.omega = static_cast<double>(orb.bdsW_r12) * D1_OMEGA_LSB;
    eph.delta_n = static_cast<double>(orb.bdsDeltaN_r12) * D1_DELTA_N_LSB;
    eph.M_0 = static_cast<double>(orb.bdsM0_r12) * D1_M0_LSB;
    eph.OMEGA_0 = static_cast<double>(orb.bdsOmega0_r12) * D1_OMEGA0_LSB;
    eph.OMEGAdot = static_cast<double>(orb.bdsOmegaDot_r12) * D1_OMEGA_DOT_LSB;
    eph.i_0 = static_cast<double>(orb.bdsI0_r12) * D1_I0_LSB;
    eph.idot = static_cast<double>(orb.bdsIDot_r12) * D1_IDOT_LSB;
    eph.Cuc = static_cast<double>(orb.bdsCuc_r12) * D1_CUC_LSB;
    eph.Cus = static_cast<double>(orb.bdsCus_r12) * D1_CUS_LSB;
    eph.Crc = static_cast<double>(orb.bdsCrc_r12) * D1_CRC_LSB;
    eph.Crs = static_cast<double>(orb.bdsCrs_r12) * D1_CRS_LSB;
    eph.Cic = static_cast<double>(orb.bdsCic_r12) * D1_CIC_LSB;
    eph.Cis = static_cast<double>(orb.bdsCis_r12) * D1_CIS_LSB;
    // BDT week and seconds of week of the reference time
    eph.WN = static_cast<int32_t>(d_epoch.bdt_seconds() / SECONDS_PER_WEEK);
    eph.tow = static_cast<int32_t>(d_epoch.bdt_seconds() % SECONDS_PER_WEEK);
    d_data->bds_ephemeris[prn] = std::move(eph);
}


void Mapper::map_galileo(const GNSS_NavModelSatelliteElement_t& sat)
{
    const int prn = static_cast<int>(sat.svID.satellite_id) + 1;
    uint64_t health = 0;
    uint64_t iod = 0;
    if (prn > GALILEO_MAX_PRN ||
        sat.gnss_ClockModel.present != GNSS_ClockModel_PR_standardClockModelList ||
        sat.gnss_OrbitModel.present != GNSS_OrbitModel_PR_keplerianSet ||
        !supl_lpp::get_bits(sat.svHealth, 8, &health) ||
        !supl_lpp::get_bits(sat.iod, 11, &iod) || iod > 1023)
        {
            skip("Galileo", prn, "not a Galileo navigation model");
            return;
        }
    const NavModelKeplerianSet_t& orb = sat.gnss_OrbitModel.choice.keplerianSet;
    if (orb.keplerAPowerHalf == 0 || orb.keplerToe * T0E_1_LSB >= SECONDS_PER_WEEK)
        {
            skip("Galileo", prn, "orbit parameters out of range");
            return;
        }
    const StandardClockModelElement_t* inav = nullptr;
    const StandardClockModelElement_t* fnav = nullptr;
    const StandardClockModelList_t& clocks = sat.gnss_ClockModel.choice.standardClockModelList;
    for (int i = 0; i < clocks.list.count; i++)
        {
            const StandardClockModelElement_t* clk = clocks.list.array[i];
            if (clk->stanModelID == nullptr || clk->stanClockToc * T0C_4_LSB >= SECONDS_PER_WEEK)
                {
                    continue;
                }
            if (*clk->stanModelID == 0)
                {
                    inav = clk;
                }
            else
                {
                    fnav = clk;
                }
        }
    if (inav == nullptr && fnav == nullptr)
        {
            skip("Galileo", prn, "no clock model identified as I/NAV or F/NAV");
            return;
        }

    Galileo_Ephemeris eph;
    eph.PRN = static_cast<uint32_t>(prn);
    eph.IOD_nav = static_cast<int32_t>(iod);
    eph.IOD_ephemeris = eph.IOD_nav;
    eph.flag_all_ephemeris = true;
    eph.toe = static_cast<int32_t>(orb.keplerToe) * T0E_1_LSB;
    eph.omega = static_cast<double>(orb.keplerW) * OMEGA_2_LSB;
    eph.delta_n = static_cast<double>(orb.keplerDeltaN) * DELTA_N_3_LSB;
    eph.M_0 = static_cast<double>(orb.keplerM0) * M0_1_LSB;
    eph.OMEGAdot = static_cast<double>(orb.keplerOmegaDot) * OMEGA_DOT_3_LSB;
    eph.ecc = static_cast<double>(orb.keplerE) * E_1_LSB;
    eph.idot = static_cast<double>(orb.keplerIDot) * I_DOT_2_LSB;
    eph.sqrtA = static_cast<double>(orb.keplerAPowerHalf) * A_1_LSB_GAL;
    eph.i_0 = static_cast<double>(orb.keplerI0) * I_0_2_LSB;
    eph.OMEGA_0 = static_cast<double>(orb.keplerOmega0) * OMEGA_0_2_LSB;
    eph.Crs = static_cast<double>(orb.keplerCrs) * C_RS_3_LSB;
    eph.Cis = static_cast<double>(orb.keplerCis) * C_IS_4_LSB;
    eph.Cus = static_cast<double>(orb.keplerCus) * C_US_3_LSB;
    eph.Crc = static_cast<double>(orb.keplerCrc) * C_RC_3_LSB;
    eph.Cic = static_cast<double>(orb.keplerCic) * C_IC_4_LSB;
    eph.Cuc = static_cast<double>(orb.keplerCuc) * C_UC_3_LSB;
    eph.WN = d_epoch.week() - 1024;
    eph.tow = d_epoch.tow();

    // svHealth: E5a DVS, E5b DVS, E1-B DVS, E5a HS (2 bits), 3 reserved bits
    const bool e5a_dvs = ((health >> 7U) & 1U) != 0;
    const bool e5b_dvs = ((health >> 6U) & 1U) != 0;
    const bool e1b_dvs = ((health >> 5U) & 1U) != 0;
    const auto e5a_hs = static_cast<int32_t>((health >> 3U) & 3U);
    const double bgd_e1e5a = fnav != nullptr && fnav->stanClockTgd != nullptr ? static_cast<double>(*fnav->stanClockTgd) * BGD_E1_E5A_5_LSB : 0.0;

    if (fnav != nullptr)
        {
            Galileo_Ephemeris out = eph;
            out.nav_message_type = Galileo_Nav_Message_Type::FNAV;
            out.nav_message_source = Galileo_Nav_Message_Source::E5a;
            out.toc = static_cast<int32_t>(fnav->stanClockToc) * T0C_4_LSB;
            out.af2 = static_cast<double>(fnav->stanClockAF2) * AF2_4_LSB;
            out.af1 = static_cast<double>(fnav->stanClockAF1) * AF1_4_LSB;
            out.af0 = static_cast<double>(fnav->stanClockAF0) * AF0_4_LSB;
            out.SISA = static_cast<int32_t>(fnav->sisa);
            out.BGD_E1E5a = bgd_e1e5a;
            out.E5a_DVS = e5a_dvs;
            out.E5a_HS = e5a_hs;
            d_data->gal_fnav_ephemeris[prn] = std::move(out);
        }
    if (inav != nullptr)
        {
            // The signal health of E5b and E1-B is in svHealthExt: 2 bits each
            uint64_t health_ext = 0;
            if (sat.ext1 == nullptr || sat.ext1->svHealthExt_v1240 == nullptr || !supl_lpp::get_bits(*sat.ext1->svHealthExt_v1240, 4, &health_ext))
                {
                    skip("Galileo", prn, "I/NAV model without E1-B and E5b signal health");
                    return;
                }
            Galileo_Ephemeris out = std::move(eph);
            out.nav_message_type = Galileo_Nav_Message_Type::INAV;
            out.toc = static_cast<int32_t>(inav->stanClockToc) * T0C_4_LSB;
            out.af2 = static_cast<double>(inav->stanClockAF2) * AF2_4_LSB;
            out.af1 = static_cast<double>(inav->stanClockAF1) * AF1_4_LSB;
            out.af0 = static_cast<double>(inav->stanClockAF0) * AF0_4_LSB;
            out.SISA = static_cast<int32_t>(inav->sisa);
            out.BGD_E1E5a = bgd_e1e5a;
            out.BGD_E1E5b = inav->stanClockTgd != nullptr ? static_cast<double>(*inav->stanClockTgd) * BGD_E1_E5B_5_LSB : 0.0;
            out.E5b_DVS = e5b_dvs;
            out.E1B_DVS = e1b_dvs;
            out.E5b_HS = static_cast<int32_t>((health_ext >> 2U) & 3U);
            out.E1B_HS = static_cast<int32_t>(health_ext & 3U);
            d_data->gal_inav_ephemeris[prn] = std::move(out);
        }
}


void Mapper::map_glonass(const GNSS_NavModelSatelliteElement_t& sat)
{
    const int slot = static_cast<int>(sat.svID.satellite_id) + 1;
    uint64_t health = 0;
    uint64_t iod = 0;
    uint64_t p1 = 0;
    if (slot > GLONASS_MAX_SLOT ||
        sat.gnss_ClockModel.present != GNSS_ClockModel_PR_glonass_ClockModel ||
        sat.gnss_OrbitModel.present != GNSS_OrbitModel_PR_glonass_ECEF ||
        !supl_lpp::get_bits(sat.svHealth, 8, &health) ||
        !supl_lpp::get_bits(sat.iod, 11, &iod) || iod > 95 ||
        !supl_lpp::get_bits(sat.gnss_OrbitModel.choice.glonass_ECEF.gloP1, 2, &p1))
        {
            skip("GLONASS", slot, "not a GLONASS navigation model");
            return;
        }
    const auto channel = d_glo_channel.find(slot);
    if (channel == d_glo_channel.end())
        {
            skip("GLONASS", slot, "frequency channel not delivered");
            return;
        }
    const GLONASS_ClockModel_t& clk = sat.gnss_ClockModel.choice.glonass_ClockModel;
    const NavModel_GLONASS_ECEF_t& orb = sat.gnss_OrbitModel.choice.glonass_ECEF;

    Glonass_Gnav_Ephemeris eph;
    eph.PRN = static_cast<uint32_t>(slot);
    eph.i_satellite_slot_number = static_cast<uint32_t>(slot);
    eph.d_n = static_cast<double>(slot);
    eph.i_satellite_freq_channel = channel->second;
    // svHealth: MSB of Bn, then FT (4 bits)
    eph.d_B_n = ((health >> 7U) & 1U) != 0 ? 4.0 : 0.0;
    eph.d_F_T = static_cast<double>((health >> 3U) & 15U);
    // iod holds tb in units of 15 minutes
    eph.d_iode = static_cast<double>(iod);
    eph.d_t_b = static_cast<double>(iod) * 900.0;
    eph.d_E_n = static_cast<double>(orb.gloEn);
    eph.d_P_1 = p1 == 0 ? 0.0 : static_cast<double>(p1 + 1) * 15.0;
    eph.d_P_2 = orb.gloP2 != 0;
    eph.d_M = static_cast<double>(orb.gloM);
    eph.d_Xn = static_cast<double>(orb.gloX) * TWO_N11;
    eph.d_Yn = static_cast<double>(orb.gloY) * TWO_N11;
    eph.d_Zn = static_cast<double>(orb.gloZ) * TWO_N11;
    eph.d_VXn = static_cast<double>(orb.gloXdot) * TWO_N20;
    eph.d_VYn = static_cast<double>(orb.gloYdot) * TWO_N20;
    eph.d_VZn = static_cast<double>(orb.gloZdot) * TWO_N20;
    eph.d_AXn = static_cast<double>(orb.gloXdotdot) * TWO_N30;
    eph.d_AYn = static_cast<double>(orb.gloYdotdot) * TWO_N30;
    eph.d_AZn = static_cast<double>(orb.gloZdotdot) * TWO_N30;
    eph.d_tau_n = static_cast<double>(clk.gloTau) * TWO_N30;
    eph.d_gamma_n = static_cast<double>(clk.gloGamma) * TWO_N40;
    eph.d_Delta_tau_n = clk.gloDeltaTau != nullptr ? static_cast<double>(*clk.gloDeltaTau) * TWO_N30 : 0.0;
    eph.d_tau_c = d_data->glo_utc.d_tau_c;

    // Day of tb: the one that puts tb within 12 h of the reference time
    const int64_t glonass_seconds = d_epoch.gps_seconds - leap_seconds_at(d_epoch.gps_seconds) + GLONASS_TO_UTC_S;
    int64_t day = glonass_seconds / SECONDS_PER_DAY - GLONASS_EPOCH_GPS_DAYS;
    int64_t tk = glonass_seconds % SECONDS_PER_DAY;
    const int64_t tb = static_cast<int64_t>(iod) * 900;
    if (tb - tk > SECONDS_PER_DAY / 2)
        {
            day--;
            tk = SECONDS_PER_DAY - 30;
        }
    else if (tb - tk < -SECONDS_PER_DAY / 2)
        {
            day++;
            tk = 0;
        }
    const int64_t n_t = day % GLONASS_FOUR_YEARS_DAYS + 1;
    const int64_t year_in_period = n_t <= 366 ? 0 : (n_t - 367) / 365 + 1;
    eph.d_N_T = static_cast<double>(n_t);
    const int64_t year = 1996 + 4 * (day / GLONASS_FOUR_YEARS_DAYS) + year_in_period;
    eph.d_yr = static_cast<double>(year);
    // The frame time is not delivered: the reference time stands for it
    eph.d_t_k = static_cast<double>(tk - tk % 30);
    eph.d_tod = eph.d_t_k;
    eph.glot_to_gpst(eph.d_t_k, d_data->glo_utc.d_tau_c, d_data->glo_utc.d_tau_gps, &eph.d_WN, &eph.d_TOW);
    d_data->glo_ephemeris[slot] = eph;
}


void Mapper::read_navigation_model(int64_t gnss_id, const GNSS_NavigationModel_t& model)
{
    if (gnss_id != GNSS_ID__gnss_id_gps && gnss_id != GNSS_ID__gnss_id_galileo && gnss_id != GNSS_ID__gnss_id_glonass &&
        gnss_id != GNSS_ID__gnss_id_bds && gnss_id != GNSS_ID__gnss_id_qzss)
        {
            note(std::string(system_name(gnss_id)) + " navigation models not mapped");
            return;
        }
    if (model.nonBroadcastIndFlag != 0)
        {
            note(std::string(system_name(gnss_id)) + " navigation models not mapped: not derived from broadcast data");
            return;
        }
    if (!have_epoch())
        {
            return;
        }
    for (int i = 0; i < model.gnss_SatelliteList.list.count; i++)
        {
            const GNSS_NavModelSatelliteElement_t& sat = *model.gnss_SatelliteList.list.array[i];
            if (gnss_id == GNSS_ID__gnss_id_gps || gnss_id == GNSS_ID__gnss_id_qzss)
                {
                    map_gps(sat, gnss_id == GNSS_ID__gnss_id_qzss);
                }
            else if (gnss_id == GNSS_ID__gnss_id_galileo)
                {
                    map_galileo(sat);
                }
            else if (gnss_id == GNSS_ID__gnss_id_bds)
                {
                    map_beidou(sat);
                }
            else
                {
                    map_glonass(sat);
                }
        }
}


void Mapper::read_glonass_almanac(const GNSS_Almanac_t& almanac)
{
    if (!d_epoch.valid)
        {
            // N4 comes from the reference time
            note("GLONASS almanac not mapped: no usable reference time");
            return;
        }
    const int64_t day = d_epoch.glonass_day();
    const int64_t n_t = day % GLONASS_FOUR_YEARS_DAYS + 1;
    for (int i = 0; i < almanac.gnss_AlmanacList.list.count; i++)
        {
            const GNSS_AlmanacElement_t& element = *almanac.gnss_AlmanacList.list.array[i];
            if (element.present != GNSS_AlmanacElement_PR_keplerianGLONASS)
                {
                    continue;
                }
            const AlmanacGLONASS_AlmanacSet_t& in = element.choice.keplerianGLONASS;
            const int slot = static_cast<int>(in.gloAlmnA);
            if (slot < 1 || slot > GLONASS_MAX_SLOT || in.gloAlm_NA < 1 || in.gloAlm_NA > GLONASS_FOUR_YEARS_DAYS)
                {
                    skip("GLONASS", slot, "almanac out of range");
                    continue;
                }
            Glonass_Gnav_Almanac alm;
            uint64_t type = 0;
            alm.d_N_A = static_cast<int32_t>(in.gloAlm_NA);
            // Four-year interval of NA: the one that puts it within two years of the reference time
            alm.d_N_4 = static_cast<int32_t>(day / GLONASS_FOUR_YEARS_DAYS + 1);
            if (in.gloAlm_NA - n_t > 730)
                {
                    --alm.d_N_4;
                }
            else if (n_t - in.gloAlm_NA > 730)
                {
                    ++alm.d_N_4;
                }
            alm.d_n_A = static_cast<double>(slot);
            alm.d_H_n_A = static_cast<double>(in.gloAlmHA);
            alm.d_lambda_n_A = static_cast<double>(in.gloAlmLambdaA) * TWO_N20 * GNSS_PI;
            alm.d_t_lambda_n_A = static_cast<double>(in.gloAlmtlambdaA) * TWO_N5;
            alm.d_Delta_i_n_A = static_cast<double>(in.gloAlmDeltaIa) * TWO_N20 * GNSS_PI;
            alm.d_Delta_T_n_A = static_cast<double>(in.gloAlmDeltaTA) * TWO_N9;
            alm.d_Delta_T_n_A_dot = static_cast<double>(in.gloAlmDeltaTdotA) * TWO_N14;
            alm.d_epsilon_n_A = static_cast<double>(in.gloAlmEpsilonA) * TWO_N20;
            alm.d_omega_n_A = static_cast<double>(in.gloAlmOmegaA) * TWO_N15 * GNSS_PI;
            alm.d_tau_n_A = static_cast<double>(in.gloAlmTauA) * TWO_N18;
            alm.d_C_n = in.gloAlmCA != 0;
            alm.d_M_n_A = in.gloAlmMA != nullptr && supl_lpp::get_bits(*in.gloAlmMA, 2, &type) ? static_cast<double>(type) : 0.0;
            // HnA 25 to 31 stand for the channels -7 to -1
            alm.i_satellite_freq_channel = static_cast<int32_t>(in.gloAlmHA > 24 ? in.gloAlmHA - 32 : in.gloAlmHA);
            alm.i_satellite_slot_number = static_cast<uint32_t>(slot);
            alm.PRN = static_cast<uint32_t>(slot);
            d_data->glo_almanac[slot] = alm;
        }
}


void Mapper::read_beidou_almanac(const GNSS_Almanac_t& almanac, int week)
{
    if (!d_epoch.valid || d_epoch.bdt_seconds() < 0 || week < 0)
        {
            // The week number of the almanac has 8 bits
            note("BeiDou almanac not mapped: no week number or no usable reference time");
            return;
        }
    const int64_t bdt_week = d_epoch.bdt_seconds() / SECONDS_PER_WEEK;
    int64_t almanac_week = bdt_week - bdt_week % 256 + week;
    if (almanac_week - bdt_week > 128)
        {
            almanac_week -= 256;
        }
    else if (bdt_week - almanac_week > 128)
        {
            almanac_week += 256;
        }
    for (int i = 0; i < almanac.gnss_AlmanacList.list.count; i++)
        {
            const GNSS_AlmanacElement_t& element = *almanac.gnss_AlmanacList.list.array[i];
            if (element.present != GNSS_AlmanacElement_PR_keplerianBDS_Almanac_r12)
                {
                    continue;
                }
            const AlmanacBDS_AlmanacSet_r12_t& in = element.choice.keplerianBDS_Almanac_r12;
            const int prn = static_cast<int>(in.svID.satellite_id) + 1;
            if (prn > BEIDOU_MAX_PRN || in.bdsAlmSqrtA_r12 == 0 || (in.bdsAlmToa_r12 == nullptr && almanac.toa == nullptr))
                {
                    skip("BeiDou", prn, "almanac out of range");
                    continue;
                }
            const int64_t toa = in.bdsAlmToa_r12 != nullptr ? *in.bdsAlmToa_r12 : *almanac.toa;
            // Angles in radians, as in the almanac of the D1 and D2 decoder
            Beidou_Dnav_Almanac alm;
            uint64_t health = 0;
            alm.PRN = static_cast<uint32_t>(prn);
            alm.WNa = static_cast<int32_t>(almanac_week);
            alm.toa = static_cast<int32_t>(toa) * static_cast<int32_t>(D1_TOA_LSB);
            alm.sqrtA = static_cast<double>(in.bdsAlmSqrtA_r12) * D1_SQRT_A_ALMANAC_LSB;
            alm.ecc = static_cast<double>(in.bdsAlmE_r12) * D1_E_ALMANAC_LSB;
            alm.omega = static_cast<double>(in.bdsAlmW_r12) * D1_OMEGA_ALMANAC_LSB;
            alm.M_0 = static_cast<double>(in.bdsAlmM0_r12) * D1_M0_ALMANAC_LSB;
            alm.OMEGA_0 = static_cast<double>(in.bdsAlmOmega0_r12) * D1_OMEGA0_ALMANAC_LSB;
            alm.OMEGAdot = static_cast<double>(in.bdsAlmOmegaDot_r12) * D1_OMEGA_DOT_ALMANAC_LSB;
            alm.delta_i = static_cast<double>(in.bdsAlmDeltaI_r12) * D1_DELTA_I_LSB;
            alm.af0 = static_cast<double>(in.bdsAlmA0_r12) * D1_A0_ALMANAC_LSB;
            alm.af1 = static_cast<double>(in.bdsAlmA1_r12) * D1_A1_ALMANAC_LSB;
            alm.SV_health = in.bdsSvHealth_r12 != nullptr && supl_lpp::get_bits(*in.bdsSvHealth_r12, 9, &health) ? static_cast<int>(health) : 0;
            alm.expanded = prn > 30;
            d_data->bds_almanac[prn] = alm;
        }
}


void Mapper::read_almanac(int64_t gnss_id, const GNSS_Almanac_t& almanac)
{
    if (gnss_id == GNSS_ID__gnss_id_glonass)
        {
            read_glonass_almanac(almanac);
            return;
        }
    int week = -1;
    if (almanac.weekNumber != nullptr)
        {
            week = static_cast<int>(*almanac.weekNumber);
        }
    else if (almanac.ext2 != nullptr && almanac.ext2->weekNumber_ext_r16 != nullptr)
        {
            week = static_cast<int>(*almanac.ext2->weekNumber_ext_r16 % 256);
        }
    if (gnss_id == GNSS_ID__gnss_id_bds)
        {
            read_beidou_almanac(almanac, week);
            return;
        }
    if (gnss_id != GNSS_ID__gnss_id_gps || almanac.toa == nullptr || week < 0)
        {
            note(std::string(system_name(gnss_id)) + " almanac not mapped");
            return;
        }
    for (int i = 0; i < almanac.gnss_AlmanacList.list.count; i++)
        {
            const GNSS_AlmanacElement_t& element = *almanac.gnss_AlmanacList.list.array[i];
            if (element.present != GNSS_AlmanacElement_PR_keplerianNAV_Almanac)
                {
                    continue;
                }
            const AlmanacNAV_KeplerianSet_t& in = element.choice.keplerianNAV_Almanac;
            const int prn = static_cast<int>(in.svID.satellite_id) + 1;
            if (prn > GPS_MAX_PRN || in.navAlmSqrtA == 0)
                {
                    skip("GPS", prn, "almanac out of range");
                    continue;
                }
            // Angles stay in semicircles, as in the almanac of the LNAV decoder
            Gps_Almanac alm;
            alm.PRN = static_cast<uint32_t>(prn);
            alm.WNa = week;
            alm.toa = static_cast<int32_t>(*almanac.toa) * ALM_TOA_LSB;
            alm.ecc = static_cast<double>(in.navAlmE) * ALM_ECC_LSB;
            alm.delta_i = static_cast<double>(in.navAlmDeltaI) * ALM_DELTAI_LSB;
            alm.OMEGAdot = static_cast<double>(in.navAlmOMEGADOT) * ALM_OMEGADOT_LSB;
            alm.SV_health = static_cast<int32_t>(in.navAlmSVHealth);
            alm.sqrtA = static_cast<double>(in.navAlmSqrtA) * ALM_SQUAREA_LSB;
            alm.OMEGA_0 = static_cast<double>(in.navAlmOMEGAo) * ALM_OMEGAZERO_LSB;
            alm.omega = static_cast<double>(in.navAlmOmega) * ALM_OMEGA_LSB;
            alm.M_0 = static_cast<double>(in.navAlmMo) * ALM_MZERO_LSB;
            alm.af0 = static_cast<double>(in.navAlmaf0) * ALM_AF0_LSB;
            alm.af1 = static_cast<double>(in.navAlmaf1) * ALM_AF1_LSB;
            d_data->gps_almanac[prn] = alm;
        }
}


// An almanac dated with another day is thousands of kilometres from the ephemeris
void Mapper::check_glonass_almanac()
{
    std::vector<int> wrong;
    size_t compared = 0;
    for (const auto& item : d_data->glo_almanac)
        {
            const auto found = d_data->glo_ephemeris.find(item.first);
            if (found == d_data->glo_ephemeris.end())
                {
                    continue;
                }
            const Glonass_Gnav_Almanac& alm = item.second;
            const Glonass_Gnav_Ephemeris& eph = found->second;
            const double eph_day = std::floor((eph.d_yr - 1996.0) / 4.0) * static_cast<double>(GLONASS_FOUR_YEARS_DAYS) + eph.d_N_T;
            const double alm_day = static_cast<double>(alm.d_N_4 - 1) * static_cast<double>(GLONASS_FOUR_YEARS_DAYS) + static_cast<double>(alm.d_N_A);
            const double elapsed_s = (eph_day - alm_day) * static_cast<double>(SECONDS_PER_DAY) + eph.d_t_b - alm.d_t_lambda_n_A;
            std::array<double, 3> pos{{0.0, 0.0, 0.0}};
            compared++;
            if (!alm.satellite_position(elapsed_s, pos) ||
                std::hypot(std::hypot(pos[0] - eph.d_Xn * 1000.0, pos[1] - eph.d_Yn * 1000.0), pos[2] - eph.d_Zn * 1000.0) > GLONASS_ALMANAC_MAX_ERROR_M)
                {
                    wrong.push_back(item.first);
                }
        }
    if (compared == 0)
        {
            if (!d_data->glo_almanac.empty())
                {
                    note("GLONASS almanac not checked: no ephemeris to compare it with");
                }
            return;
        }
    if (2 * wrong.size() > compared)
        {
            note("GLONASS almanac not mapped: it does not match the ephemerides (" + std::to_string(wrong.size()) + " of " + std::to_string(compared) + " satellites)");
            d_data->glo_almanac.clear();
            return;
        }
    for (const int slot : wrong)
        {
            skip("GLONASS", slot, "almanac does not match the ephemeris");
            d_data->glo_almanac.erase(slot);
        }
}


void Mapper::read_satellites(const GNSS_GenericAssistDataElement_t& element)
{
    const int64_t gnss_id = element.gnss_ID.gnss_id;
    if (element.gnss_NavigationModel != nullptr)
        {
            read_navigation_model(gnss_id, *element.gnss_NavigationModel);
        }
    if (element.gnss_Almanac != nullptr)
        {
            read_almanac(gnss_id, *element.gnss_Almanac);
        }
}


const A_GNSS_ProvideAssistanceData_t* agnss_of(const LPP_Message_t& msg, bool* is_assistance)
{
    *is_assistance = false;
    if (msg.lpp_MessageBody == nullptr || msg.lpp_MessageBody->present != LPP_MessageBody_PR_c1 ||
        msg.lpp_MessageBody->choice.c1.present != LPP_MessageBody__c1_PR_provideAssistanceData)
        {
            return nullptr;
        }
    const ProvideAssistanceData_t& pad = msg.lpp_MessageBody->choice.c1.choice.provideAssistanceData;
    if (pad.criticalExtensions.present != ProvideAssistanceData__criticalExtensions_PR_c1 ||
        pad.criticalExtensions.choice.c1.present != ProvideAssistanceData__criticalExtensions__c1_PR_provideAssistanceData_r9)
        {
            return nullptr;
        }
    *is_assistance = true;
    return pad.criticalExtensions.choice.c1.choice.provideAssistanceData_r9.a_gnss_ProvideAssistanceData;
}
}  // namespace


bool lpp_agnss_map(const std::vector<std::vector<uint8_t>>& messages, Lpp_Agnss_Data* data, std::string* reason)
{
    *data = Lpp_Agnss_Data();
    std::vector<supl_lpp::Lpp_Ptr> decoded;
    std::vector<const A_GNSS_ProvideAssistanceData_t*> parts;
    for (size_t i = 0; i < messages.size(); i++)
        {
            std::string why;
            supl_lpp::Lpp_Ptr msg = supl_lpp::decode_lpp(messages[i].data(), messages[i].size(), &why);
            bool is_assistance = false;
            const A_GNSS_ProvideAssistanceData_t* part = msg ? agnss_of(*msg, &is_assistance) : nullptr;
            if (!is_assistance)
                {
                    *reason = "LPP message " + std::to_string(i + 1) + ": " + (msg ? std::string("not a ProvideAssistanceData") : std::move(why));
                    return false;
                }
            if (part != nullptr)
                {
                    parts.push_back(part);
                }
            decoded.push_back(std::move(msg));
        }

    Mapper mapper(data);
    for (const auto* part_ptr : parts)
        {
            const A_GNSS_ProvideAssistanceData_t& part = *part_ptr;
            if (part.gnss_CommonAssistData != nullptr)
                {
                    mapper.read_common(*part.gnss_CommonAssistData);
                }
            for (int k = 0; part.gnss_GenericAssistData != nullptr && k < part.gnss_GenericAssistData->list.count; k++)
                {
                    mapper.read_models(*part.gnss_GenericAssistData->list.array[k]);
                }
            if (part.gnss_Error != nullptr && part.gnss_Error->present == A_GNSS_Error_PR_locationServerErrorCauses)
                {
                    mapper.note("the server reported undelivered assistance data, cause " + std::to_string(part.gnss_Error->choice.locationServerErrorCauses.cause));
                }
        }
    // Satellite data is dated with the reference time: it is read last
    mapper.set_time();
    for (const auto* part_ptr : parts)
        {
            const A_GNSS_ProvideAssistanceData_t& part = *part_ptr;
            for (int k = 0; part.gnss_GenericAssistData != nullptr && k < part.gnss_GenericAssistData->list.count; k++)
                {
                    mapper.read_satellites(*part.gnss_GenericAssistData->list.array[k]);
                }
        }
    mapper.check_glonass_almanac();
    mapper.note_skipped();
    return true;
}
