/*!
 * \file pvt_conf.h
 * \brief Class that contains all the configuration parameters for the PVT block
 * \author Carles Fernandez, 2018. cfernandez(at)cttc.es
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * Copyright (C) 2010-2020  (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */

#ifndef GNSS_SDR_PVT_CONF_H
#define GNSS_SDR_PVT_CONF_H

#include "secure_string.h"
#include <cstdint>
#include <map>
#include <string>

/** \addtogroup PVT
 * \{ */
/** \addtogroup PVT_libs
 * \{ */


class Pvt_Conf
{
public:
    std::map<int, int> rtcm_msg_rate_ms;

    std::string rinex_name = std::string("-");
    std::string dump_filename;
    std::string nmea_dump_filename;
    std::string nmea_dump_devname;
    std::string rtcm_dump_devname;
    std::string an_dump_devname;
    std::string output_path = std::string(".");
    std::string rinex_output_path = std::string(".");
    std::string gpx_output_path = std::string(".");
    std::string geojson_output_path = std::string(".");
    std::string nmea_output_file_path = std::string(".");
    std::string kml_output_path = std::string(".");
    std::string xml_output_path = std::string(".");
    std::string rtcm_output_file_path = std::string(".");
    std::string has_output_file_path = std::string(".");
    std::string antex_file;               //!< ANTEX file with the calibrations of the satellite antennas, and of the receiver ones if it has them
    std::string receiver_antex_file;      //!< ANTEX file with the calibration of the receiver antenna, if it is not in antex_file
    std::string satellite_metadata_file;  //!< IGS satellite metadata file, for the satellite antennas of an ANTEX 2.0 file
    std::string antenna_type;             //!< receiver antenna and radome, as named in the ANTEX file
    std::string udp_addresses;
    std::string udp_ports;
    std::string udp_eph_addresses;
    std::string log_source_timetag_file;
    std::string ntrip_caster_address;
    std::string ntrip_mountpoint;
    // Self-scrubbing: every copy of this struct wipes the caster credentials
    // on release, so new holders need no manual scrub site (the explicit
    // early scrubs via secure_clear_ntrip_credentials() remain worthwhile
    // for long-lived copies)
    Secure_String ntrip_username;
    Secure_String ntrip_password;
    Secure_String ntrip_password_env;

    uint32_t signal_enabled_flags = 0;
    // Signals (signal_flag) whose channels are set to track the data or the
    // pilot component. RINEX declares both for a signal that is in neither.
    uint32_t data_component_signals = 0xFFFFFFFFU;
    uint32_t pilot_component_signals = 0xFFFFFFFFU;
    uint32_t observable_interval_ms = 20;

    int32_t output_rate_ms = 0;
    int32_t display_rate_ms = 0;
    int32_t kml_rate_ms = 20;
    int32_t gpx_rate_ms = 20;
    int32_t geojson_rate_ms = 20;
    int32_t nmea_rate_ms = 20;
    int32_t rinex_version = 0;
    int32_t rinexobs_rate_ms = 0;
    int32_t an_rate_ms = 20;
    int32_t nmea_dump_baudrate = 9600;
    int32_t rtcm_dump_baudrate = 9600;
    int32_t max_obs_block_rx_clock_offset_ms = 40;
    int32_t ref_gps_week = 0;  // reference GPS week to resolve the mod-1024 week rollover in post-processing (0: use system clock)
    int udp_eph_port = 0;
    int rtk_trace_level = 0;
    int32_t ntrip_timeout_ms = 10000;
    int32_t ntrip_reconnect_interval_ms = 10000;
    int32_t ntrip_version = 2;  // 2: prefer v2 with one compatible v1 retry; 1: force legacy v1
    int32_t ntrip_gga_period_ms = 10000;
    int32_t ssr_reference_point = 0;  // point of the satellite that the SSR orbits refer to. 0: phase center of the primary frequency; 1: phase center of the navigation message, as Galileo HAS; 2: center of mass

    uint16_t rtcm_tcp_port = 0;
    uint16_t rtcm_station_id = 0;
    uint16_t ntrip_port = 2101;
    uint16_t ntrip_station_id = 0;

    double ntrip_max_correction_age_s = 5.0;

    bool flag_nmea_tty_port = false;
    bool flag_rtcm_server = false;
    bool flag_rtcm_tty_port = false;
    bool output_enabled = true;
    bool rinex_output_enabled = true;
    bool gpx_output_enabled = true;
    bool geojson_output_enabled = true;
    bool nmea_output_file_enabled = true;
    bool an_output_enabled = false;
    bool kml_output_enabled = true;
    bool xml_output_enabled = true;
    bool rtcm_output_file_enabled = true;
    bool has_csv_output_enabled = false;
    bool monitor_enabled = false;
    bool monitor_ephemeris_enabled = false;
    bool protobuf_enabled = true;
    bool enable_rx_clock_correction = true;
    bool coarse_time_navigation = false;  //!< position fix before the time of week is decoded
    bool show_local_time_zone = false;
    bool dump = false;
    bool dump_mat = true;
    bool log_source_timetag = false;
    bool ntrip_client_enabled = false;
    bool ntrip_ssr_corrections = false;  //!< the NTRIP stream carries SSR corrections, for the PPP modes, instead of the data of a base station
    bool ntrip_fallback_to_single = true;
    bool ntrip_tls_enabled = false;
    bool ntrip_send_gga = true;  // VRS/nearest-station casters need the rover GGA to serve corrections
    bool use_e6_for_pvt = true;
    bool use_has_corrections = true;
    double antenna_delta_east_m = 0.0;   //!< position of the antenna reference point with respect to the marker
    double antenna_delta_north_m = 0.0;  //!< position of the antenna reference point with respect to the marker
    double antenna_delta_up_m = 0.0;     //!< position of the antenna reference point with respect to the marker
    bool use_unhealthy_sats = false;
    bool glonass_strict_health = true;
    bool osnma_strict = false;

    // PVT KF parameters
    bool enable_pvt_kf = false;
    double measures_ecef_pos_sd_m = 1.0;
    double measures_ecef_vel_sd_ms = 0.1;
    double system_ecef_pos_sd_m = 0.01;
    double system_ecef_vel_sd_ms = 0.001;

    // Sensor Data parameters
    bool kf_use_imu_vel = false;
};


/** \} */
/** \} */
#endif  // GNSS_SDR_PVT_CONF_H
