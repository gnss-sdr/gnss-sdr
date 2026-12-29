/*!
 * \file rtklib_pvt_gs.cc
 * \brief Interface of a Position Velocity and Time computation block
 * \author Javier Arribas, 2017. jarribas(at)cttc.es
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

#include "rtklib_pvt_gs.h"
#include "Beidou_CNAV2.h"
#include "GLONASS_L1_L2_CA.h"
#include "GNSS_MATH_CONSTANTS.h"
#include "Galileo_CNAV.h"
#include "an_packet_printer.h"
#include "beidou_cnav1_ephemeris.h"
#include "beidou_cnav1_iono.h"
#include "beidou_cnav1_navigation_message.h"
#include "beidou_cnav1_utc_model.h"
#include "beidou_dnav_almanac.h"
#include "beidou_dnav_ephemeris.h"
#include "beidou_dnav_iono.h"
#include "beidou_dnav_utc_model.h"
#include "display.h"
#include "galileo_almanac.h"
#include "galileo_almanac_helper.h"
#include "galileo_ephemeris.h"
#include "galileo_has_data.h"
#include "galileo_inav_message.h"
#include "galileo_iono.h"
#include "galileo_reduced_ced.h"
#include "galileo_utc_model.h"
#include "geohash.h"
#include "geojson_printer.h"
#include "glonass_gnav_almanac.h"
#include "glonass_gnav_ephemeris.h"
#include "glonass_gnav_utc_model.h"
#include "gnss_frequencies.h"
#include "gnss_satellite.h"
#include "gnss_sdr_create_directory.h"
#include "gnss_sdr_filesystem.h"
#include "gnss_sdr_make_unique.h"
#include "gps_almanac.h"
#include "gps_cnav2_ephemeris.h"
#include "gps_cnav_eop.h"
#include "gps_cnav_ephemeris.h"
#include "gps_cnav_iono.h"
#include "gps_cnav_utc_model.h"
#include "gps_ephemeris.h"
#include "gps_iono.h"
#include "gps_utc_model.h"
#include "gpx_printer.h"
#include "has_csv_printer.h"
#include "has_simple_printer.h"
#include "kml_printer.h"
#include "monitor_ephemeris_udp_sink.h"
#include "monitor_pvt.h"
#include "monitor_pvt_udp_sink.h"
#include "nmea_printer.h"
#include "ntrip_rtcm_client.h"
#include "osnma_data.h"
#include "pvt_conf.h"
#include "qzss.h"
#include "qzss_cnav_eop.h"
#include "qzss_cnav_iono.h"
#include "qzss_cnav_utc_model.h"
#include "qzss_iono.h"
#include "qzss_utc_model.h"
#include "rinex_printer.h"
#include "rtcm_printer.h"
#include "rtklib_rtkcmn.h"
#include "rtklib_solver.h"
#include "sbas_raw_message.h"
#include "signal_enabled_flags.h"
#include "trackingcmd.h"
#include <boost/archive/xml_iarchive.hpp>  // for xml_iarchive
#include <boost/archive/xml_oarchive.hpp>  // for xml_oarchive
#include <boost/exception/diagnostic_information.hpp>
#include <boost/exception/exception.hpp>
#include <boost/serialization/map.hpp>
#include <boost/serialization/nvp.hpp>  // for nvp, make_nvp
#include <gnuradio/io_signature.h>      // for io_signature
#include <pmt/pmt_sugar.h>              // for mp
#include <algorithm>                    // for sort, unique
#include <cerrno>                       // for errno
#include <cmath>                        // for isfinite, round
#include <cstring>                      // for strerror
#include <exception>                    // for exception
#include <fstream>                      // for ofstream
#include <iomanip>                      // for put_time, setprecision
#include <iostream>                     // for operator<<
#include <iterator>                     // for make_move_iterator
#include <limits>                       // for numeric_limits
#include <locale>                       // for locale
#include <sstream>                      // for ostringstream
#include <stdexcept>                    // for length_error
#include <typeinfo>                     // for std::type_info, typeid
#include <utility>                      // for pair

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

#if HAS_GENERIC_LAMBDA
#else
#include <boost/bind/bind.hpp>
#endif

#if USE_STD_COMMON_FACTOR
#include <numeric>
namespace bc = std;
#else
#if USE_OLD_BOOST_MATH_COMMON_FACTOR
#include <boost/math/common_factor_rt.hpp>
namespace bc = boost::math;
#else
#include <boost/integer/common_factor_rt.hpp>
namespace bc = boost::integer;
#endif
#endif

#if PMT_USES_BOOST_ANY
#include <boost/any.hpp>
namespace wht = boost;
#else
#include <any>
namespace wht = std;
#endif

namespace
{
// Carrier frequency of an observable in Hz, or 0.0 if unknown. GLONASS FDMA
// signals have their own carrier per satellite: the frequency channel is the
// one of the slot, as in the tracking blocks
double carrier_frequency_hz(const Gnss_Synchro& observable)
{
    const int32_t freq_channel = (observable.System == 'R') ? glonass_freq_channel(observable.PRN) : 0;
    return signal_carrier_frequency_hz(std::string(observable.Signal, 2), freq_channel);
}


/* console tag for the RTKLIB solution status; empty for single-point and
   no-solution so that the default output is unchanged. In the PPP modes,
   RTKLIB reports a solution with fixed ambiguities as SOLQ_FIX, the status
   of the RTK ones, and a float solution as SOLQ_PPP */
std::string solution_status_tag(int solution_status, bool ppp_mode)
{
    switch (solution_status)
        {
        case SOLQ_FIX:
            return ppp_mode ? " [PPP FIXED]" : " [RTK FIXED]";
        case SOLQ_FLOAT:
            return " [RTK FLOAT]";
        case SOLQ_SBAS:
            return " [SBAS]";
        case SOLQ_DGPS:
            return " [DGNSS]";
        case SOLQ_PPP:
            return " [PPP]";
        default:
            return "";
        }
}


const std::string& solution_status_color(int solution_status)
{
    switch (solution_status)
        {
        case SOLQ_FIX:
            return TEXT_BOLD_GREEN;
        case SOLQ_FLOAT:
        case SOLQ_DGPS:
            return TEXT_BOLD_YELLOW;
        case SOLQ_SBAS:
            return TEXT_BOLD_CYAN;
        case SOLQ_PPP:
            return TEXT_BOLD_MAGENTA;
        default:
            return TEXT_RESET;
        }
}
}  // namespace


rtklib_pvt_gs_sptr rtklib_make_pvt_gs(uint32_t nchannels,
    const Pvt_Conf& conf_,
    const rtk_t& rtk,
    const SensorDataSourceConfiguration& sensor_data_configuration)
{
    return rtklib_pvt_gs_sptr(new rtklib_pvt_gs(nchannels,
        conf_,
        rtk,
        sensor_data_configuration));
}


struct rtklib_pvt_gs::NavigationSnapshot
{
    // Type aliases keep the closing template brackets out of the member
    // initializers: GCC 4.8 parses in-class initializers late and reads a
    // ">>" there as a right shift.
    using GpsCnavEphemerisMap = std::map<int, Gps_CNAV_Ephemeris>;
    using GlonassEphemerisMap = std::map<int, Glonass_Gnav_Ephemeris>;
    using GlonassAlmanacMap = std::map<int, Glonass_Gnav_Almanac>;
    using GpsEphemerisMap = std::map<int, Gps_Ephemeris>;
    using GpsAlmanacMap = std::map<int, Gps_Almanac>;
    using GalileoEphemerisMap = std::map<int, Galileo_Ephemeris>;
    using GalileoAlmanacMap = std::map<int, Galileo_Almanac>;
    using BeidouEphemerisMap = std::map<int, Beidou_Dnav_Ephemeris>;
    using BeidouCnavEphemerisMap = std::map<int, Beidou_Cnav1_Ephemeris>;
    using BeidouAlmanacMap = std::map<int, Beidou_Dnav_Almanac>;

    std::shared_ptr<const GpsCnavEphemerisMap> gps_cnav_ephemeris = std::make_shared<const GpsCnavEphemerisMap>();
    std::shared_ptr<const GlonassEphemerisMap> glonass_ephemeris = std::make_shared<const GlonassEphemerisMap>();
    std::shared_ptr<const GlonassAlmanacMap> glonass_almanac = std::make_shared<const GlonassAlmanacMap>();
    Glonass_Gnav_Utc_Model glonass_utc_model;
    std::shared_ptr<const GpsEphemerisMap> gps_ephemeris = std::make_shared<const GpsEphemerisMap>();
    std::shared_ptr<const GpsAlmanacMap> gps_almanac = std::make_shared<const GpsAlmanacMap>();
    std::shared_ptr<const GalileoEphemerisMap> galileo_ephemeris = std::make_shared<const GalileoEphemerisMap>();
    std::shared_ptr<const GalileoAlmanacMap> galileo_almanac = std::make_shared<const GalileoAlmanacMap>();
    std::shared_ptr<const BeidouEphemerisMap> beidou_ephemeris = std::make_shared<const BeidouEphemerisMap>();
    std::shared_ptr<const BeidouCnavEphemerisMap> beidou_cnav1_ephemeris = std::make_shared<const BeidouCnavEphemerisMap>();
    std::shared_ptr<const BeidouCnavEphemerisMap> beidou_cnav2_ephemeris = std::make_shared<const BeidouCnavEphemerisMap>();
    std::shared_ptr<const BeidouAlmanacMap> beidou_almanac = std::make_shared<const BeidouAlmanacMap>();
};


rtklib_pvt_gs::rtklib_pvt_gs(uint32_t nchannels,
    const Pvt_Conf& conf_,
    const rtk_t& rtk,
    const SensorDataSourceConfiguration& sensor_data_configuration)
    : gr::sync_block("rtklib_pvt_gs",
          gr::io_signature::make(nchannels, nchannels, sizeof(Gnss_Synchro)),
          gr::io_signature::make(0, 0, 0)),
      d_empty_navigation_snapshot(std::make_shared<const NavigationSnapshot>()),
      d_navigation_snapshot(d_empty_navigation_snapshot),
      d_queue_name("gnss_sdr_ttff_message_queue"),
      d_dump_filename(conf_.dump_filename),
      d_geohash(std::make_unique<Geohash>()),
      d_gps_ephemeris_sptr_type_hash_code(typeid(std::shared_ptr<Gps_Ephemeris>).hash_code()),
      d_gps_iono_sptr_type_hash_code(typeid(std::shared_ptr<Gps_Iono>).hash_code()),
      d_gps_utc_model_sptr_type_hash_code(typeid(std::shared_ptr<Gps_Utc_Model>).hash_code()),
      d_gps_cnav_ephemeris_sptr_type_hash_code(typeid(std::shared_ptr<Gps_CNAV_Ephemeris>).hash_code()),
      d_gps_cnav2_ephemeris_sptr_type_hash_code(typeid(std::shared_ptr<Gps_CNAV2_Ephemeris>).hash_code()),
      d_gps_cnav_eop_sptr_type_hash_code(typeid(std::shared_ptr<Gps_CNAV_Eop>).hash_code()),
      d_gps_cnav_iono_sptr_type_hash_code(typeid(std::shared_ptr<Gps_CNAV_Iono>).hash_code()),
      d_gps_cnav_utc_model_sptr_type_hash_code(typeid(std::shared_ptr<Gps_CNAV_Utc_Model>).hash_code()),
      d_gps_almanac_sptr_type_hash_code(typeid(std::shared_ptr<Gps_Almanac>).hash_code()),
      d_qzss_iono_sptr_type_hash_code(typeid(std::shared_ptr<Qzss_Iono>).hash_code()),
      d_qzss_utc_model_sptr_type_hash_code(typeid(std::shared_ptr<Qzss_Utc_Model>).hash_code()),
      d_qzss_cnav_eop_sptr_type_hash_code(typeid(std::shared_ptr<Qzss_CNAV_Eop>).hash_code()),
      d_qzss_cnav_iono_sptr_type_hash_code(typeid(std::shared_ptr<Qzss_CNAV_Iono>).hash_code()),
      d_qzss_cnav_utc_model_sptr_type_hash_code(typeid(std::shared_ptr<Qzss_CNAV_Utc_Model>).hash_code()),
      d_galileo_ephemeris_sptr_type_hash_code(typeid(std::shared_ptr<Galileo_Ephemeris>).hash_code()),
      d_galileo_reduced_ced_sptr_type_hash_code(typeid(std::shared_ptr<Galileo_Reduced_CED>).hash_code()),
      d_galileo_iono_sptr_type_hash_code(typeid(std::shared_ptr<Galileo_Iono>).hash_code()),
      d_galileo_utc_model_sptr_type_hash_code(typeid(std::shared_ptr<Galileo_Utc_Model>).hash_code()),
      d_galileo_almanac_helper_sptr_type_hash_code(typeid(std::shared_ptr<Galileo_Almanac_Helper>).hash_code()),
      d_galileo_almanac_sptr_type_hash_code(typeid(std::shared_ptr<Galileo_Almanac>).hash_code()),
      d_glonass_gnav_ephemeris_sptr_type_hash_code(typeid(std::shared_ptr<Glonass_Gnav_Ephemeris>).hash_code()),
      d_glonass_gnav_utc_model_sptr_type_hash_code(typeid(std::shared_ptr<Glonass_Gnav_Utc_Model>).hash_code()),
      d_glonass_gnav_almanac_sptr_type_hash_code(typeid(std::shared_ptr<Glonass_Gnav_Almanac>).hash_code()),
      d_beidou_dnav_ephemeris_sptr_type_hash_code(typeid(std::shared_ptr<Beidou_Dnav_Ephemeris>).hash_code()),
      d_beidou_dnav_iono_sptr_type_hash_code(typeid(std::shared_ptr<Beidou_Dnav_Iono>).hash_code()),
      d_beidou_dnav_utc_model_sptr_type_hash_code(typeid(std::shared_ptr<Beidou_Dnav_Utc_Model>).hash_code()),
      d_beidou_dnav_almanac_sptr_type_hash_code(typeid(std::shared_ptr<Beidou_Dnav_Almanac>).hash_code()),
      d_beidou_cnav1_ephemeris_sptr_type_hash_code(typeid(std::shared_ptr<Beidou_Cnav1_Ephemeris>).hash_code()),
      d_beidou_cnav1_iono_sptr_type_hash_code(typeid(std::shared_ptr<Beidou_Cnav1_Iono>).hash_code()),
      d_beidou_cnav1_utc_model_sptr_type_hash_code(typeid(std::shared_ptr<Beidou_Cnav1_Utc_Model>).hash_code()),
      d_beidou_cnav1_page_data_sptr_type_hash_code(typeid(std::shared_ptr<Beidou_Cnav1_PageData_Message>).hash_code()),
      d_sbas_raw_message_sptr_type_hash_code(typeid(std::shared_ptr<Sbas_Raw_Message>).hash_code()),
      d_galileo_has_data_sptr_type_hash_code(typeid(std::shared_ptr<Galileo_HAS_data>).hash_code()),
      d_coarse_time_reference_sptr_type_hash_code(typeid(std::shared_ptr<Coarse_Time_Reference>).hash_code()),
      d_rinex_version(conf_.rinex_version),
      d_rx_time(0.0),
      d_rx_clock_offset_t0_s(0.0),
      d_rx_clock_offset_t1_s(0.0),
      d_rinex_clock_offset_s(0.0),
      d_local_counter_ms(0ULL),
      d_timestamp_rx_clock_offset_correction_msg_ms(0LL),
      d_rinexobs_rate_ms(conf_.rinexobs_rate_ms),
      d_kml_rate_ms(conf_.kml_rate_ms),
      d_gpx_rate_ms(conf_.gpx_rate_ms),
      d_geojson_rate_ms(conf_.geojson_rate_ms),
      d_nmea_rate_ms(conf_.nmea_rate_ms),
      d_an_rate_ms(conf_.an_rate_ms),
      d_output_rate_ms(conf_.output_rate_ms),
      d_display_rate_ms(conf_.display_rate_ms),
      d_report_rate_ms(1000),
      d_max_obs_block_rx_clock_offset_ms(conf_.max_obs_block_rx_clock_offset_ms),
      d_nchannels(nchannels),
      d_signal_enabled_flags(conf_.signal_enabled_flags),
      d_observable_interval_ms(conf_.observable_interval_ms),
      d_ntrip_max_correction_age_s(conf_.ntrip_max_correction_age_s),
      d_pvt_errors_counter(0),
      d_pvt_solver_errors_counter(0),
      d_last_fixed_base_status(-1),
      d_last_solution_status(SOLQ_NONE),
      d_ppp_mode(rtk.opt.mode >= PMODE_PPP_KINEMA),
      d_dump(conf_.dump),
      d_dump_mat(conf_.dump_mat && conf_.dump),
      d_rinex_output_enabled(conf_.rinex_output_enabled),
      d_geojson_output_enabled(conf_.geojson_output_enabled),
      d_gpx_output_enabled(conf_.gpx_output_enabled),
      d_kml_output_enabled(conf_.kml_output_enabled),
      d_nmea_output_file_enabled(conf_.nmea_output_file_enabled || conf_.flag_nmea_tty_port),
      d_xml_storage(conf_.xml_output_enabled),
      d_flag_monitor_pvt_enabled(conf_.monitor_enabled),
      d_flag_monitor_ephemeris_enabled(conf_.monitor_ephemeris_enabled),
      d_show_local_time_zone(conf_.show_local_time_zone),
      d_enable_rx_clock_correction(conf_.enable_rx_clock_correction || (conf_.ntrip_client_enabled && !conf_.ntrip_ssr_corrections)),
      d_round_rx_clock_offset_to_ns(false),
      d_ntrip_client_enabled(conf_.ntrip_client_enabled),
      d_ntrip_ssr_corrections(conf_.ntrip_ssr_corrections),
      d_an_printer_enabled(conf_.an_output_enabled),
      d_log_timetag(conf_.log_source_timetag),
      d_use_has_corrections(conf_.use_has_corrections),
      d_use_unhealthy_sats(conf_.use_unhealthy_sats),
      d_osnma_strict(conf_.osnma_strict)
{
    if (conf_.ntrip_client_enabled && !conf_.ntrip_ssr_corrections && !conf_.enable_rx_clock_correction)
        {
            // do not override an explicit user setting silently: the timetag
            // processing path only runs when the clock correction is disabled
            std::cout << "Warning: PVT.enable_rx_clock_correction=false is overridden because the NTRIP client requires the receiver clock correction\n";
            LOG(WARNING) << "PVT.enable_rx_clock_correction=false overridden: the NTRIP client requires the receiver clock correction, so source-timetag processing is disabled";
        }
    // Send feedback message to observables block with the receiver clock offset
    this->message_port_register_out(pmt::mp("pvt_to_observables"));
    // Experimental: VLT commands from PVT to tracking channels
    this->message_port_register_out(pmt::mp("pvt_to_trk"));
    // Send PVT status to gnss_flowgraph
    this->message_port_register_out(pmt::mp("status"));

    // Telemetry data and PVT messages carry sample stamps (GNSS-SDR.deterministic=true)
    d_deterministic = DeterministicClock::instance().enabled();

    // GPS Ephemeris data message port in
    this->message_port_register_in(pmt::mp("telemetry"));
    this->set_msg_handler(pmt::mp("telemetry"),
#if HAS_GENERIC_LAMBDA
        [this](auto&& PH1) { msg_handler_telemetry(PH1); });
#else
#if USE_BOOST_BIND_PLACEHOLDERS
        boost::bind(&rtklib_pvt_gs::msg_handler_telemetry, this, boost::placeholders::_1));
#else
        boost::bind(&rtklib_pvt_gs::msg_handler_telemetry, this, _1));
#endif
#endif

    // Galileo E6 HAS messages port in
    this->message_port_register_in(pmt::mp("E6_HAS_to_PVT"));
    this->set_msg_handler(pmt::mp("E6_HAS_to_PVT"),
#if HAS_GENERIC_LAMBDA
        [this](auto&& PH1) { msg_handler_has_data(PH1); });
#else
#if USE_BOOST_BIND_PLACEHOLDERS
        boost::bind(&rtklib_pvt_gs::msg_handler_has_data, this, boost::placeholders::_1));
#else
        boost::bind(&rtklib_pvt_gs::msg_handler_has_data, this, _1));
#endif
#endif

    // Galileo OSNMA messages port in
    this->message_port_register_in(pmt::mp("OSNMA_to_PVT"));
    this->set_msg_handler(pmt::mp("OSNMA_to_PVT"),
#if HAS_GENERIC_LAMBDA
        [this](auto&& PH1) { msg_handler_osnma(PH1); });
#else
#if USE_BOOST_BIND_PLACEHOLDERS
        boost::bind(&rtklib_pvt_gs::msg_handler_osnma, this, boost::placeholders::_1));
#else
        boost::bind(&rtklib_pvt_gs::msg_handler_osnma, this, _1));
#endif
#endif

    d_initial_carrier_phase_offset_estimation_rads = std::vector<double>(nchannels, 0.0);
    d_channel_initialized = std::vector<bool>(nchannels, false);
    d_unknown_component_reported = std::vector<bool>(nchannels, false);

    std::string dump_ls_pvt_filename = conf_.dump_filename;

    // The dump file name also names the KML, GPX, GeoJSON and RTCM files
    std::string dump_path;
    // Get path
    if (d_dump_filename.find_last_of('/') != std::string::npos)
        {
            std::string dump_filename_ = d_dump_filename.substr(d_dump_filename.find_last_of('/') + 1);
            dump_path = d_dump_filename.substr(0, d_dump_filename.find_last_of('/'));
            d_dump_filename = std::move(dump_filename_);
        }
    else
        {
            dump_path = std::string(".");
        }
    if (d_dump_filename.empty())
        {
            d_dump_filename = "pvt";
        }
    // remove extension if any
    if (d_dump_filename.substr(1).find_last_of('.') != std::string::npos)
        {
            d_dump_filename = d_dump_filename.substr(0, d_dump_filename.find_last_of('.'));
        }
    if (d_dump)
        {
            dump_ls_pvt_filename = dump_path + fs::path::preferred_separator + d_dump_filename;
            dump_ls_pvt_filename.append(".dat");
            // create directory
            if (!gnss_sdr_create_directory(dump_path))
                {
                    std::cerr << "GNSS-SDR cannot create dump file for the PVT block. Wrong permissions?\n";
                    d_dump = false;
                }
        }

    // initialize kml_printer
    const std::string kml_dump_filename = d_dump_filename;
    if (d_kml_rate_ms == 0)
        {
            d_kml_output_enabled = false;
        }
    if (d_kml_output_enabled)
        {
            d_kml_dump = std::make_unique<Kml_Printer>(conf_.kml_output_path);
            d_kml_dump->set_headers(kml_dump_filename);
        }
    else
        {
            d_kml_dump = nullptr;
        }

    // initialize gpx_printer
    const std::string gpx_dump_filename = d_dump_filename;
    if (d_gpx_rate_ms == 0)
        {
            d_gpx_output_enabled = false;
        }
    if (d_gpx_output_enabled)
        {
            d_gpx_dump = std::make_unique<Gpx_Printer>(conf_.gpx_output_path);
            d_gpx_dump->set_headers(gpx_dump_filename);
        }
    else
        {
            d_gpx_dump = nullptr;
        }

    // initialize geojson_printer
    const std::string geojson_dump_filename = d_dump_filename;
    if (d_geojson_rate_ms == 0)
        {
            d_geojson_output_enabled = false;
        }
    if (d_geojson_output_enabled)
        {
            d_geojson_printer = std::make_unique<GeoJSON_Printer>(conf_.geojson_output_path);
            d_geojson_printer->set_headers(geojson_dump_filename);
        }
    else
        {
            d_geojson_printer = nullptr;
        }

    // initialize nmea_printer
    if (d_nmea_rate_ms == 0)
        {
            d_nmea_output_file_enabled = false;
        }

    if (d_nmea_output_file_enabled)
        {
            d_nmea_printer = std::make_unique<Nmea_Printer>(conf_.nmea_dump_filename, conf_.nmea_output_file_enabled, conf_.flag_nmea_tty_port, conf_.nmea_dump_devname, conf_.nmea_output_file_path, conf_.nmea_dump_baudrate);
        }
    else
        {
            d_nmea_printer = nullptr;
        }

    // initialize rtcm_printer
    const std::string rtcm_dump_filename = d_dump_filename;
    if (conf_.flag_rtcm_server || conf_.flag_rtcm_tty_port || conf_.rtcm_output_file_enabled)
        {
            d_rtcm_printer = std::make_unique<Rtcm_Printer>(rtcm_dump_filename, conf_.rtcm_output_file_enabled, conf_.flag_rtcm_server, conf_.flag_rtcm_tty_port, conf_.rtcm_tcp_port, conf_.rtcm_station_id, conf_.rtcm_dump_devname, d_signal_enabled_flags, true, conf_.rtcm_output_file_path, conf_.rtcm_dump_baudrate);
            std::map<int, int> rtcm_msg_rate_ms = conf_.rtcm_msg_rate_ms;
            if (rtcm_msg_rate_ms.find(1019) != rtcm_msg_rate_ms.end())
                {
                    d_rtcm_MT1019_rate_ms = rtcm_msg_rate_ms[1019];
                }
            else
                {
                    d_rtcm_MT1019_rate_ms = bc::lcm(5000, d_output_rate_ms);  // default value if not set
                }
            if (rtcm_msg_rate_ms.find(1020) != rtcm_msg_rate_ms.end())
                {
                    d_rtcm_MT1020_rate_ms = rtcm_msg_rate_ms[1020];
                }
            else
                {
                    d_rtcm_MT1020_rate_ms = bc::lcm(5000, d_output_rate_ms);  // default value if not set
                }
            if (rtcm_msg_rate_ms.find(1045) != rtcm_msg_rate_ms.end())
                {
                    d_rtcm_MT1045_rate_ms = rtcm_msg_rate_ms[1045];
                }
            else
                {
                    d_rtcm_MT1045_rate_ms = bc::lcm(5000, d_output_rate_ms);  // default value if not set
                }
            if (rtcm_msg_rate_ms.find(1046) != rtcm_msg_rate_ms.end())
                {
                    d_rtcm_MT1046_rate_ms = rtcm_msg_rate_ms[1046];
                }
            else
                {
                    d_rtcm_MT1046_rate_ms = d_rtcm_MT1045_rate_ms;  // default value if not set
                }
            if (rtcm_msg_rate_ms.find(1077) != rtcm_msg_rate_ms.end())  // whatever between 1071 and 1077
                {
                    d_rtcm_MT1077_rate_ms = rtcm_msg_rate_ms[1077];
                }
            else
                {
                    d_rtcm_MT1077_rate_ms = bc::lcm(1000, d_output_rate_ms);  // default value if not set
                }
            if (rtcm_msg_rate_ms.find(1087) != rtcm_msg_rate_ms.end())  // whatever between 1081 and 1087
                {
                    d_rtcm_MT1087_rate_ms = rtcm_msg_rate_ms[1087];
                }
            else
                {
                    d_rtcm_MT1087_rate_ms = bc::lcm(1000, d_output_rate_ms);  // default value if not set
                }
            if (rtcm_msg_rate_ms.find(1097) != rtcm_msg_rate_ms.end())  // whatever between 1091 and 1097
                {
                    d_rtcm_MT1097_rate_ms = rtcm_msg_rate_ms[1097];
                    d_rtcm_MSM_rate_ms = rtcm_msg_rate_ms[1097];
                }
            else
                {
                    d_rtcm_MT1097_rate_ms = bc::lcm(1000, d_output_rate_ms);  // default value if not set
                    d_rtcm_MSM_rate_ms = bc::lcm(1000, d_output_rate_ms);     // default value if not set
                }
            d_rtcm_enabled = true;
        }
    else
        {
            d_rtcm_MT1019_rate_ms = 0;
            d_rtcm_MT1045_rate_ms = 0;
            d_rtcm_MT1046_rate_ms = 0;
            d_rtcm_MT1020_rate_ms = 0;
            d_rtcm_MT1077_rate_ms = 0;
            d_rtcm_MT1087_rate_ms = 0;
            d_rtcm_MT1097_rate_ms = 0;
            d_rtcm_MSM_rate_ms = 0;
            d_rtcm_enabled = false;
            d_rtcm_printer = nullptr;
        }

    // initialize RINEX printer
    if (d_rinex_output_enabled)
        {
            d_rp = std::make_unique<Rinex_Printer>(d_signal_enabled_flags, d_rinex_version, conf_.rinex_output_path, conf_.rinex_name, conf_.ref_gps_week);
            d_rp->set_tracked_components(conf_.data_component_signals, conf_.pilot_component_signals);
            d_round_rx_clock_offset_to_ns = d_enable_rx_clock_correction && d_rp->get_rinex_version() == 2;
        }
    else
        {
            d_rp = nullptr;
        }

    // XML printer
    if (d_xml_storage)
        {
            d_xml_base_path = conf_.xml_output_path;
            fs::path full_path(fs::current_path());
            const fs::path p(d_xml_base_path);
            if (!fs::exists(p))
                {
                    std::string new_folder;
                    for (const auto& folder : fs::path(d_xml_base_path))
                        {
                            new_folder += folder.string();
                            errorlib::error_code ec;
                            if (!fs::exists(new_folder))
                                {
                                    if (!fs::create_directory(new_folder, ec))
                                        {
                                            std::cout << "Could not create the " << new_folder << " folder.\n";
                                            d_xml_base_path = full_path.string();
                                        }
                                }
                            new_folder += fs::path::preferred_separator;
                        }
                }
            else
                {
                    d_xml_base_path = p.string();
                }
            if (d_xml_base_path != ".")
                {
                    std::cout << "XML files will be stored at " << d_xml_base_path << '\n';
                }

            d_xml_base_path = d_xml_base_path + fs::path::preferred_separator;
        }

    const Signal_Enabled_Flags signal_enabled_flags(d_signal_enabled_flags);

    // Initialize HAS simple printer
    d_enable_has_messages = (signal_enabled_flags.check_any_enabled(GAL_E6) && (conf_.output_enabled));
    if (d_enable_has_messages)
        {
            d_has_simple_printer = std::make_unique<Has_Simple_Printer>(conf_.has_output_file_path);
        }
    else
        {
            d_has_simple_printer = nullptr;
        }

    // Initialize HAS CSV printer
    if (signal_enabled_flags.check_any_enabled(GAL_E6) && conf_.has_csv_output_enabled)
        {
            d_has_csv_printer = std::make_unique<Has_Csv_Printer>(conf_.has_output_file_path);
        }

    // Initialize AN printer
    if (d_an_printer_enabled)
        {
            d_an_printer = std::make_unique<An_Packet_Printer>(conf_.an_dump_devname);
        }
    else
        {
            d_an_printer = nullptr;
        }

    // PVT MONITOR
    if (d_flag_monitor_pvt_enabled)
        {
            std::string address_string = conf_.udp_addresses;
            std::vector<std::string> udp_addr_vec = split_string(address_string, '_');
            std::sort(udp_addr_vec.begin(), udp_addr_vec.end());
            udp_addr_vec.erase(std::unique(udp_addr_vec.begin(), udp_addr_vec.end()), udp_addr_vec.end());

            std::string port_string = conf_.udp_ports;
            std::vector<std::string> udp_port_vec = split_string(port_string, '_');
            std::sort(udp_port_vec.begin(), udp_port_vec.end());
            udp_port_vec.erase(std::unique(udp_port_vec.begin(), udp_port_vec.end()), udp_port_vec.end());

            d_udp_sink_ptr = std::make_unique<Monitor_Pvt_Udp_Sink>(udp_addr_vec, udp_port_vec, conf_.protobuf_enabled);
        }
    else
        {
            d_udp_sink_ptr = nullptr;
        }

    // EPHEMERIS MONITOR
    if (d_flag_monitor_ephemeris_enabled)
        {
            std::string address_string = conf_.udp_eph_addresses;
            std::vector<std::string> udp_addr_vec = split_string(address_string, '_');
            std::sort(udp_addr_vec.begin(), udp_addr_vec.end());
            udp_addr_vec.erase(std::unique(udp_addr_vec.begin(), udp_addr_vec.end()), udp_addr_vec.end());

            d_eph_udp_sink_ptr = std::make_unique<Monitor_Ephemeris_Udp_Sink>(udp_addr_vec, conf_.udp_eph_port, conf_.protobuf_enabled);
        }
    else
        {
            d_eph_udp_sink_ptr = nullptr;
        }

    d_coarse_time_navigation = conf_.coarse_time_navigation;
    d_coarse_time_conf.elevation_mask_deg = rtk.opt.elmin * R2D;

    // Create message queue
    d_first_fix = true;
    const std::size_t max_num_messages = 100;
    try
        {
            // Remove any existing queue with the same name
            boost::interprocess::message_queue::remove(d_queue_name.c_str());

            // Create a new message queue
            d_mq = std::make_unique<boost::interprocess::message_queue>(
                boost::interprocess::create_only,  // Create a new queue
                d_queue_name.c_str(),              // Queue name
                max_num_messages,                  // Maximum number of messages
                sizeof(double)                     // Maximum message size
            );
        }

    catch (const boost::interprocess::interprocess_exception& e)
        {
            std::cerr << "Error creating message queue: " << e.what() << std::endl;
        }

    // Display time in local time zone
    std::ostringstream os;
#ifdef HAS_PUT_TIME
    time_t when = std::time(nullptr);
    const auto& tm = *std::localtime(&when);
    os << std::put_time(&tm, "%z");
#endif
    std::string utc_diff_str = os.str();  // in ISO 8601 format: "+HHMM" or "-HHMM"
    if (utc_diff_str.empty())
        {
            utc_diff_str = "+0000";
        }
    const int h = std::stoi(utc_diff_str.substr(0, 3), nullptr, 10);
    const int m = std::stoi(utc_diff_str[0] + utc_diff_str.substr(3), nullptr, 10);
    d_utc_diff_time = boost::posix_time::hours(h) + boost::posix_time::minutes(m);
    std::ostringstream os2;
#ifdef HAS_PUT_TIME
    os2 << std::put_time(&tm, "%Z");
#endif
    const std::string time_zone_abrv = os2.str();
    if (time_zone_abrv.empty())
        {
            if (utc_diff_str == "+0000")
                {
                    d_local_time_str = " UTC";
                }
            else
                {
                    d_local_time_str = " (UTC " + utc_diff_str.substr(0, 3) + ":" + utc_diff_str.substr(3, 2) + ")";
                }
        }
    else
        {
            d_local_time_str = std::string(" ") + time_zone_abrv + " (UTC " + utc_diff_str.substr(0, 3) + ":" + utc_diff_str.substr(3, 2) + ")";
        }

    if (d_enable_rx_clock_correction == true)
        {
            // setup two PVT solvers: internal solver for rx clock and user solver
            // user PVT solver
            d_user_pvt_solver = std::make_shared<Rtklib_Solver>(rtk, conf_, dump_ls_pvt_filename, d_signal_enabled_flags, d_dump, d_dump_mat);
            d_user_pvt_solver->set_ref_gps_week(conf_.ref_gps_week);

            // internal PVT solver, mainly used to estimate the receiver clock
            rtk_t internal_rtk = rtk;
            internal_rtk.opt.mode = PMODE_SINGLE;  // use single positioning mode in internal PVT solver
            d_internal_pvt_solver = std::make_shared<Rtklib_Solver>(internal_rtk, conf_, dump_ls_pvt_filename, d_signal_enabled_flags, false, false);
            d_internal_pvt_solver->set_ref_gps_week(conf_.ref_gps_week);
            // the user solver reports the satellites left out of the solutions
            d_internal_pvt_solver->set_log_exclusions_only_without_solution(true);
        }
    else
        {
            // only one solver, customized by the user options
            d_internal_pvt_solver = std::make_shared<Rtklib_Solver>(rtk, conf_, dump_ls_pvt_filename, d_signal_enabled_flags, d_dump, d_dump_mat);
            d_internal_pvt_solver->set_ref_gps_week(conf_.ref_gps_week);
            d_user_pvt_solver = d_internal_pvt_solver;
        }

    if (d_osnma_strict)
        {
            // Galileo HAS and SSR corrections can refer to the ephemeris replaced by
            // the current one, which only the solver gets to select
            const auto is_verified = [this](const Galileo_Ephemeris& ephemeris) { return is_verified_by_osnma(ephemeris); };
            d_internal_pvt_solver->set_galileo_osnma_test(is_verified);
            d_user_pvt_solver->set_galileo_osnma_test(is_verified);
        }

    // set the RTKLIB trace (debug) level
    tracelevel(conf_.rtk_trace_level);

    if (d_ntrip_client_enabled)
        {
            // the configuration's Secure_String credentials wipe themselves
            // when this local copy dies, on the throwing paths included
            const Ntrip_Rtcm_Client_Config ntrip_config = make_ntrip_rtcm_client_config(conf_);
            d_ntrip_client = std::make_unique<Ntrip_Rtcm_Client>(ntrip_config);
            const bool ntrip_started = d_ntrip_client->start();
            if (!ntrip_started)
                {
                    throw std::runtime_error("Unable to start the NTRIP RTCM client");
                }
        }

    // timetag
    if (d_log_timetag)
        {
            try
                {
                    d_log_timetag_file.open(conf_.log_source_timetag_file, std::ios::out | std::ios::binary);
                    std::cout << "Log PVT timetag metadata enabled, log file: " << conf_.log_source_timetag_file << '\n';
                }
            catch (const std::exception& e)
                {
                    std::cerr << "Log PVT timetag metadata file cannot be created: " << e.what() << '\n';
                    d_log_timetag = false;
                }
        }

    // Sensor Data
    std::vector<SensorIdentifier::value_type> required_sensors{};
    if (conf_.kf_use_imu_vel)
        {
            required_sensors.emplace_back(SensorIdentifier::IMU_VEL_X);
            required_sensors.emplace_back(SensorIdentifier::IMU_VEL_Y);
            required_sensors.emplace_back(SensorIdentifier::IMU_VEL_Z);
        }
    d_sensor_data_aggregator = std::make_unique<SensorDataAggregator>(sensor_data_configuration, required_sensors);

    d_start = std::chrono::system_clock::now();
}


rtklib_pvt_gs::~rtklib_pvt_gs()
{
    try
        {
            // Apply a clear requested after the last work() call, so that the
            // navigation data saved below reflects it
            apply_pending_navigation_clear();
        }
    catch (const std::exception& e)
        {
            LOG(WARNING) << "Failed to apply a pending navigation data clear: " << e.what();
        }
    DLOG(INFO) << "PVT block destructor called.";
    if (d_ntrip_client)
        {
            d_ntrip_client->stop();
        }
    if (d_mq)
        {
            boost::interprocess::message_queue::remove(d_queue_name.c_str());
        }
    try
        {
            if (d_xml_storage)
                {
                    // save GPS L2CM ephemeris to XML file
                    std::string file_name = d_xml_base_path + "gps_cnav_ephemeris.xml";
                    if (d_internal_pvt_solver->gps_cnav_ephemeris_map.empty() == false)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_cnav_ephemeris_map", d_internal_pvt_solver->gps_cnav_ephemeris_map);
                                    LOG(INFO) << "Saved GPS L2CM or L5 Ephemeris map data";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save GPS L2CM or L5 Ephemeris, map is empty";
                        }

                    // save GPS L1 CA ephemeris to XML file
                    file_name = d_xml_base_path + "gps_ephemeris.xml";
                    if (d_internal_pvt_solver->gps_ephemeris_map.empty() == false)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_ephemeris_map", d_internal_pvt_solver->gps_ephemeris_map);
                                    LOG(INFO) << "Saved GPS L1 CA Ephemeris map data";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save GPS L1 CA Ephemeris, map is empty";
                        }

                    // Keep the legacy file as a deterministic PVT view and
                    // persist both navigation families in companion files.
                    // Copies are used so serializing the full GPS week does
                    // not mutate live receiver state.
                    const auto save_galileo_ephemeris_map = [](const std::string& output_file,
                                                                const std::map<int, Galileo_Ephemeris>& source_map) {
                        if (source_map.empty())
                            {
                                return;
                            }
                        auto serialized_map = source_map;
                        for (auto& ephemeris : serialized_map)
                            {
                                ephemeris.second.WN += 1024;
                            }
                        try
                            {
                                std::ofstream ofs(output_file.c_str(), std::ofstream::trunc | std::ofstream::out);
                                boost::archive::xml_oarchive xml(ofs);
                                xml << boost::serialization::make_nvp("GNSS-SDR_gal_ephemeris_map", serialized_map);
                            }
                        catch (const std::exception& e)
                            {
                                LOG(WARNING) << e.what() << " File: " << output_file;
                            }
                    };
                    save_galileo_ephemeris_map(d_xml_base_path + "gal_ephemeris.xml",
                        d_internal_pvt_solver->get_galileo_ephemeris_map_for_pvt());
                    save_galileo_ephemeris_map(d_xml_base_path + "gal_inav_ephemeris.xml",
                        d_internal_pvt_solver->galileo_ephemeris_store.inav());
                    save_galileo_ephemeris_map(d_xml_base_path + "gal_fnav_ephemeris.xml",
                        d_internal_pvt_solver->galileo_ephemeris_store.fnav());

                    // save GLONASS GNAV ephemeris to XML file
                    file_name = d_xml_base_path + "eph_GLONASS_GNAV.xml";
                    if (d_internal_pvt_solver->glonass_gnav_ephemeris_map.empty() == false)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_gnav_ephemeris_map", d_internal_pvt_solver->glonass_gnav_ephemeris_map);
                                    LOG(INFO) << "Saved GLONASS GNAV Ephemeris map data";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save GLONASS GNAV Ephemeris, map is empty";
                        }

                    // Save GPS UTC model parameters
                    file_name = d_xml_base_path + "gps_utc_model.xml";
                    if (d_internal_pvt_solver->gps_utc_model.valid)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_utc_model", d_internal_pvt_solver->gps_utc_model);
                                    LOG(INFO) << "Saved GPS UTC model parameters";
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save GPS UTC model parameters, not valid data";
                        }

                    // Save Galileo UTC model parameters
                    file_name = d_xml_base_path + "gal_utc_model.xml";
                    if (d_internal_pvt_solver->galileo_utc_model.Delta_tLS != 0.0)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_gal_utc_model", d_internal_pvt_solver->galileo_utc_model);
                                    LOG(INFO) << "Saved Galileo UTC model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save Galileo UTC model parameters, not valid data";
                        }

                    // Save GPS iono parameters
                    file_name = d_xml_base_path + "gps_iono.xml";
                    if (d_internal_pvt_solver->gps_iono.valid == true)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_iono_model", d_internal_pvt_solver->gps_iono);
                                    LOG(INFO) << "Saved GPS ionospheric model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save GPS ionospheric model parameters, not valid data";
                        }

                    // Save GPS CNAV iono parameters
                    file_name = d_xml_base_path + "gps_cnav_iono.xml";
                    if (d_internal_pvt_solver->gps_cnav_iono.valid == true)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_cnav_iono_model", d_internal_pvt_solver->gps_cnav_iono);
                                    LOG(INFO) << "Saved GPS CNAV ionospheric model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save GPS CNAV ionospheric model parameters, not valid data";
                        }

                    // Save QZSS UTC model parameters
                    file_name = d_xml_base_path + "qzss_utc_model.xml";
                    if (d_internal_pvt_solver->qzss_utc_model.valid)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_qzss_utc_model", d_internal_pvt_solver->qzss_utc_model);
                                    LOG(INFO) << "Saved QZSS UTC model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save QZSS UTC model parameters, not valid data";
                        }

                    // Save QZSS iono parameters
                    file_name = d_xml_base_path + "qzss_iono.xml";
                    if (d_internal_pvt_solver->qzss_iono.valid == true)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_qzss_iono_model", d_internal_pvt_solver->qzss_iono);
                                    LOG(INFO) << "Saved QZSS ionospheric model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save QZSS ionospheric model parameters, not valid data";
                        }

                    // Save QZSS CNAV UTC model parameters
                    file_name = d_xml_base_path + "qzss_cnav_utc_model.xml";
                    if (d_internal_pvt_solver->qzss_cnav_utc_model.valid)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_qzss_cnav_utc_model", d_internal_pvt_solver->qzss_cnav_utc_model);
                                    LOG(INFO) << "Saved QZSS CNAV UTC model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save QZSS CNAV UTC model parameters, not valid data";
                        }

                    // Save QZSS CNAV iono parameters
                    file_name = d_xml_base_path + "qzss_cnav_iono.xml";
                    if (d_internal_pvt_solver->qzss_cnav_iono.valid == true)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_qzss_cnav_iono_model", d_internal_pvt_solver->qzss_cnav_iono);
                                    LOG(INFO) << "Saved QZSS CNAV ionospheric model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save QZSS CNAV ionospheric model parameters, not valid data";
                        }

                    // Save Galileo iono parameters
                    file_name = d_xml_base_path + "gal_iono.xml";
                    if (d_internal_pvt_solver->galileo_iono.ai0 != 0.0)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_gal_iono_model", d_internal_pvt_solver->galileo_iono);
                                    LOG(INFO) << "Saved Galileo ionospheric model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save Galileo ionospheric model parameters, not valid data";
                        }

                    // save GPS almanac to XML file
                    file_name = d_xml_base_path + "gps_almanac.xml";
                    if (d_internal_pvt_solver->gps_almanac_map.empty() == false)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_gps_almanac_map", d_internal_pvt_solver->gps_almanac_map);
                                    LOG(INFO) << "Saved GPS almanac map data";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save GPS almanac, map is empty";
                        }

                    // Save Galileo almanac
                    file_name = d_xml_base_path + "gal_almanac.xml";
                    if (d_internal_pvt_solver->galileo_almanac_map.empty() == false)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_gal_almanac_map", d_internal_pvt_solver->galileo_almanac_map);
                                    LOG(INFO) << "Saved Galileo almanac data";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save Galileo almanac, not valid data";
                        }

                    // Save GPS CNAV UTC model parameters
                    file_name = d_xml_base_path + "gps_cnav_utc_model.xml";
                    if (d_internal_pvt_solver->gps_cnav_utc_model.valid)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_cnav_utc_model", d_internal_pvt_solver->gps_cnav_utc_model);
                                    LOG(INFO) << "Saved GPS CNAV UTC model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save GPS CNAV UTC model parameters, not valid data";
                        }

                    // save GLONASS GNAV ephemeris to XML file
                    file_name = d_xml_base_path + "glo_gnav_ephemeris.xml";
                    if (d_internal_pvt_solver->glonass_gnav_ephemeris_map.empty() == false)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_gnav_ephemeris_map", d_internal_pvt_solver->glonass_gnav_ephemeris_map);
                                    LOG(INFO) << "Saved GLONASS GNAV ephemeris map data";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save GLONASS GNAV ephemeris, map is empty";
                        }

                    // save GLONASS UTC model parameters to XML file
                    file_name = d_xml_base_path + "glo_utc_model.xml";
                    if (d_internal_pvt_solver->glonass_gnav_utc_model.valid)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_gnav_utc_model", d_internal_pvt_solver->glonass_gnav_utc_model);
                                    LOG(INFO) << "Saved GLONASS UTC model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save GLONASS GNAV ephemeris, not valid data";
                        }

                    // save BeiDou DNAV ephemeris to XML file
                    file_name = d_xml_base_path + "bds_dnav_ephemeris.xml";
                    if (d_internal_pvt_solver->beidou_dnav_ephemeris_map.empty() == false)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_bds_dnav_ephemeris_map", d_internal_pvt_solver->beidou_dnav_ephemeris_map);
                                    LOG(INFO) << "Saved BeiDou DNAV Ephemeris map data";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save BeiDou DNAV Ephemeris, map is empty";
                        }

                    // Save BeiDou DNAV iono parameters
                    file_name = d_xml_base_path + "bds_dnav_iono.xml";
                    if (d_internal_pvt_solver->beidou_dnav_iono.valid)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_bds_dnav_iono_model", d_internal_pvt_solver->beidou_dnav_iono);
                                    LOG(INFO) << "Saved BeiDou DNAV ionospheric model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save BeiDou DNAV ionospheric model parameters, not valid data";
                        }

                    // save BeiDou DNAV almanac to XML file
                    file_name = d_xml_base_path + "bds_dnav_almanac.xml";
                    if (d_internal_pvt_solver->beidou_dnav_almanac_map.empty() == false)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_bds_dnav_almanac_map", d_internal_pvt_solver->beidou_dnav_almanac_map);
                                    LOG(INFO) << "Saved BeiDou DNAV almanac map data";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save BeiDou DNAV almanac, map is empty";
                        }

                    // Save BeiDou UTC model parameters
                    file_name = d_xml_base_path + "bds_dnav_utc_model.xml";
                    if (d_internal_pvt_solver->beidou_dnav_utc_model.valid)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_bds_dnav_utc_model", d_internal_pvt_solver->beidou_dnav_utc_model);
                                    LOG(INFO) << "Saved BeiDou DNAV UTC model parameters";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save BeiDou DNAV UTC model parameters, not valid data";
                        }

                    // save BeiDou B-CNAV1 ephemeris to XML file
                    file_name = d_xml_base_path + "bds_cnav1_ephemeris.xml";
                    if (d_internal_pvt_solver->beidou_cnav1_ephemeris_map.empty() == false)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_bds_cnav1_ephemeris_map", d_internal_pvt_solver->beidou_cnav1_ephemeris_map);
                                    LOG(INFO) << "Saved BeiDou B-CNAV1 Ephemeris map data";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                    else
                        {
                            LOG(INFO) << "Failed to save BeiDou B-CNAV1 Ephemeris, map is empty";
                        }

                    file_name = d_xml_base_path + "bds_cnav2_ephemeris.xml";
                    if (d_internal_pvt_solver->beidou_cnav2_ephemeris_map.empty() == false)
                        {
                            std::ofstream ofs;
                            try
                                {
                                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                                    boost::archive::xml_oarchive xml(ofs);
                                    xml << boost::serialization::make_nvp("GNSS-SDR_bds_cnav2_ephemeris_map", d_internal_pvt_solver->beidou_cnav2_ephemeris_map);
                                    LOG(INFO) << "Saved BeiDou B-CNAV2 Ephemeris map data";
                                }
                            catch (const boost::archive::archive_exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                            catch (const std::ofstream::failure& e)
                                {
                                    LOG(WARNING) << "Problem opening output XML file";
                                }
                            catch (const std::exception& e)
                                {
                                    LOG(WARNING) << e.what();
                                }
                        }
                }

            if (d_log_timetag_file.is_open())
                {
                    try
                        {
                            d_log_timetag_file.close();
                        }
                    catch (const std::exception& e)
                        {
                            LOG(WARNING) << "Problem closing Log PVT timetag metadata file: " << e.what();
                        }
                }
        }
    catch (const std::exception& e)
        {
            LOG(WARNING) << e.what();
        }
}


void rtklib_pvt_gs::msg_handler_telemetry(const pmt::pmt_t& msg)
{
    if (d_deterministic && pmt::is_pair(msg) && pmt::is_pair(pmt::car(msg)))
        {
            // ((sample stamp . channel) . message), from a telemetry decoder
            const pmt::pmt_t key = pmt::car(msg);
            const uint64_t stamp = pmt::is_uint64(pmt::car(key)) ? pmt::to_uint64(pmt::car(key)) : NO_SAMPLE_STAMP;
            if (stamp == NO_SAMPLE_STAMP)
                {
                    LOG(WARNING) << "Telemetry message without a sample stamp in deterministic processing";
                    msg_handler_telemetry(pmt::cdr(msg));
                    return;
                }
            d_det_telemetry.push_back(StampedTelemetry{stamp, pmt::to_long(pmt::cdr(key)), pmt::cdr(msg)});
            return;
        }
    apply_pending_navigation_clear();
    try
        {
            const size_t msg_type_hash_code = pmt::any_ref(msg).type().hash_code();
            // ************************* GPS telemetry *************************
            if (msg_type_hash_code == d_gps_ephemeris_sptr_type_hash_code)
                {
                    // ### GPS EPHEMERIS ###
                    const auto gps_eph = wht::any_cast<std::shared_ptr<Gps_Ephemeris>>(pmt::any_ref(msg));
                    // Ephemeris decoded from QZSS L1 C/B (PRN 203-206) belongs to the satellite
                    // identified by the PRN of its nominal PNT signals (RINEX 4.00, Table 6)
                    gps_eph->PRN = qzss_l1cb_prn_to_nominal_prn(gps_eph->PRN);
                    DLOG(INFO) << "Ephemeris record has arrived from SAT ID "
                               << gps_eph->PRN << " (Block "
                               << gps_eph->satelliteBlock[gps_eph->PRN] << ")"
                               << "inserted with Toe=" << gps_eph->toe << " and GPS Week="
                               << gps_eph->WN;

                    // todo: Send only new sets of ephemeris (new TOE), not sent to the client
                    // send the new eph to the eph monitor (if enabled)
                    if (d_flag_monitor_ephemeris_enabled)
                        {
                            d_eph_udp_sink_ptr->write_gps_ephemeris(gps_eph);
                        }
                    // update/insert new ephemeris record to the global ephemeris map
                    if (d_rinex_output_enabled && d_rp->is_rinex_header_written())  // The header is already written, we can now log the navigation message data
                        {
                            const auto eph_it = d_internal_pvt_solver->gps_ephemeris_map.find(gps_eph->PRN);

                            if (eph_it == d_internal_pvt_solver->gps_ephemeris_map.cend() || eph_it->second.toe != gps_eph->toe)
                                {
                                    d_rp->log_rinex_nav_gps_nav({{gps_eph->PRN, *gps_eph}});  // New record!
                                }
                        }
                    d_internal_pvt_solver->store_gps_ephemeris(*gps_eph);
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->store_gps_ephemeris(*gps_eph);
                        }
                    if (gps_eph->SV_health != 0)
                        {
                            const std::string sat_sys = (MINPRNQZS <= gps_eph->PRN && gps_eph->PRN <= MAXPRNQZS) ? "QZSS" : "GPS";
                            std::cout << TEXT_RED << "Satellite " << Gnss_Satellite(sat_sys, gps_eph->PRN)
                                      << " reports an unhealthy status,";
                            if (d_use_unhealthy_sats)
                                {
                                    std::cout << " use PVT solutions at your own risk" << TEXT_RESET << '\n';
                                }
                            else
                                {
                                    std::cout << " not used for navigation" << TEXT_RESET << '\n';
                                }
                        }
                }
            else if (msg_type_hash_code == d_gps_iono_sptr_type_hash_code)
                {
                    // ### GPS IONO ###
                    const auto gps_iono = wht::any_cast<std::shared_ptr<Gps_Iono>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->gps_iono = *gps_iono;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->gps_iono = *gps_iono;
                        }
                    DLOG(INFO) << "New IONO record has arrived";
                }
            else if (msg_type_hash_code == d_gps_utc_model_sptr_type_hash_code)
                {
                    // ### GPS UTC MODEL ###
                    const auto gps_utc_model = wht::any_cast<std::shared_ptr<Gps_Utc_Model>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->gps_utc_model = *gps_utc_model;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->gps_utc_model = *gps_utc_model;
                        }
                    DLOG(INFO) << "New UTC record has arrived";
                }
            else if (msg_type_hash_code == d_qzss_iono_sptr_type_hash_code)
                {
                    // ### QZSS IONO ###
                    const auto qzss_iono = wht::any_cast<std::shared_ptr<Qzss_Iono>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->qzss_iono = *qzss_iono;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->qzss_iono = *qzss_iono;
                        }
                    DLOG(INFO) << "New QZSS IONO record has arrived";
                }
            else if (msg_type_hash_code == d_qzss_utc_model_sptr_type_hash_code)
                {
                    // ### QZSS UTC MODEL ###
                    const auto qzss_utc_model = wht::any_cast<std::shared_ptr<Qzss_Utc_Model>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->qzss_utc_model = *qzss_utc_model;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->qzss_utc_model = *qzss_utc_model;
                        }
                    DLOG(INFO) << "New QZSS UTC record has arrived";
                }
            else if (msg_type_hash_code == d_qzss_cnav_iono_sptr_type_hash_code)
                {
                    // ### QZSS CNAV IONO ###
                    const auto qzss_cnav_iono = wht::any_cast<std::shared_ptr<Qzss_CNAV_Iono>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->qzss_cnav_iono = *qzss_cnav_iono;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->qzss_cnav_iono = *qzss_cnav_iono;
                        }
                    DLOG(INFO) << "New QZSS CNAV IONO record has arrived";
                }
            else if (msg_type_hash_code == d_qzss_cnav_eop_sptr_type_hash_code)
                {
                    // ### QZSS CNAV EARTH ORIENTATION PARAMETERS ###
                    const auto qzss_cnav_eop = wht::any_cast<std::shared_ptr<Qzss_CNAV_Eop>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->qzss_cnav_eop = *qzss_cnav_eop;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->qzss_cnav_eop = *qzss_cnav_eop;
                        }
                    DLOG(INFO) << "New QZSS CNAV EOP record has arrived";
                }
            else if (msg_type_hash_code == d_qzss_cnav_utc_model_sptr_type_hash_code)
                {
                    // ### QZSS CNAV UTC MODEL ###
                    const auto qzss_cnav_utc_model = wht::any_cast<std::shared_ptr<Qzss_CNAV_Utc_Model>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->qzss_cnav_utc_model = *qzss_cnav_utc_model;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->qzss_cnav_utc_model = *qzss_cnav_utc_model;
                        }
                    DLOG(INFO) << "New QZSS CNAV UTC record has arrived";
                }
            else if (msg_type_hash_code == d_gps_cnav_ephemeris_sptr_type_hash_code)
                {
                    // ### GPS CNAV message ###
                    const auto gps_cnav_ephemeris = wht::any_cast<std::shared_ptr<Gps_CNAV_Ephemeris>>(pmt::any_ref(msg));
                    // update/insert new ephemeris record to the global ephemeris map
                    if (d_rinex_output_enabled && d_rp->is_rinex_header_written())  // The header is already written, we can now log the navigation message data
                        {
                            const auto eph_it = d_internal_pvt_solver->gps_cnav_ephemeris_map.find(gps_cnav_ephemeris->PRN);

                            if (eph_it == d_internal_pvt_solver->gps_cnav_ephemeris_map.cend() || eph_it->second.toe1 != gps_cnav_ephemeris->toe1)
                                {
                                    d_rp->log_rinex_nav_gps_cnav({{gps_cnav_ephemeris->PRN, *gps_cnav_ephemeris}});  // New record!
                                }
                        }
                    d_internal_pvt_solver->gps_cnav_ephemeris_map[gps_cnav_ephemeris->PRN] = *gps_cnav_ephemeris;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->gps_cnav_ephemeris_map[gps_cnav_ephemeris->PRN] = *gps_cnav_ephemeris;
                        }
                    // The CNAV L1/L2/L5 health bits are not used to exclude observables
                    // from the PVT solution (pre-operational GPS L5 is broadcast as
                    // unhealthy), so they are only logged here. See
                    // Rtklib_Solver::get_broadcast_signal_health() for how they are reported.
                    if (gps_cnav_ephemeris->signal_health != 0)
                        {
                            const std::string sat_sys = (MINPRNQZS <= gps_cnav_ephemeris->PRN && gps_cnav_ephemeris->PRN <= MAXPRNQZS) ? "QZSS" : "GPS";
                            LOG(INFO) << "CNAV signal health of " << Gnss_Satellite(sat_sys, gps_cnav_ephemeris->PRN)
                                      << ": L1 " << ((gps_cnav_ephemeris->signal_health & 0x4) ? "bad" : "OK")
                                      << ", L2 " << ((gps_cnav_ephemeris->signal_health & 0x2) ? "bad" : "OK")
                                      << ", L5 " << ((gps_cnav_ephemeris->signal_health & 0x1) ? "bad" : "OK");
                        }
                    DLOG(INFO) << "New GPS CNAV ephemeris record has arrived";
                }
            else if (msg_type_hash_code == d_gps_cnav2_ephemeris_sptr_type_hash_code)
                {
                    // ### GPS L1C CNAV-2 message ###
                    const auto gps_cnav2_ephemeris = wht::any_cast<std::shared_ptr<Gps_CNAV2_Ephemeris>>(pmt::any_ref(msg));
                    if (d_rinex_output_enabled && d_rp->is_rinex_header_written())  // The header is already written, we can now log the navigation message data
                        {
                            const auto eph_it = d_internal_pvt_solver->gps_cnav2_ephemeris_map.find(gps_cnav2_ephemeris->PRN);
                            if (eph_it == d_internal_pvt_solver->gps_cnav2_ephemeris_map.cend() || eph_it->second.toe != gps_cnav2_ephemeris->toe)
                                {
                                    d_rp->log_rinex_nav_gps_cnav2({{gps_cnav2_ephemeris->PRN, *gps_cnav2_ephemeris}});  // New record!
                                }
                        }
                    d_internal_pvt_solver->gps_cnav2_ephemeris_map[gps_cnav2_ephemeris->PRN] = *gps_cnav2_ephemeris;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->gps_cnav2_ephemeris_map[gps_cnav2_ephemeris->PRN] = *gps_cnav2_ephemeris;
                        }
                    if (gps_cnav2_ephemeris->l1c_health != 0)
                        {
                            std::cout << TEXT_RED << "Satellite " << Gnss_Satellite("GPS", gps_cnav2_ephemeris->PRN)
                                      << " reports an unhealthy L1C signal,";
                            if (d_use_unhealthy_sats)
                                {
                                    std::cout << " use PVT solutions at your own risk" << TEXT_RESET << '\n';
                                }
                            else
                                {
                                    std::cout << " not used for navigation" << TEXT_RESET << '\n';
                                }
                        }
                    DLOG(INFO) << "New GPS CNAV-2 ephemeris record has arrived";
                }
            else if (msg_type_hash_code == d_gps_cnav_iono_sptr_type_hash_code)
                {
                    // ### GPS CNAV IONO ###
                    const auto gps_cnav_iono = wht::any_cast<std::shared_ptr<Gps_CNAV_Iono>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->gps_cnav_iono = *gps_cnav_iono;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->gps_cnav_iono = *gps_cnav_iono;
                        }
                    DLOG(INFO) << "New CNAV IONO record has arrived";
                }
            else if (msg_type_hash_code == d_gps_cnav_eop_sptr_type_hash_code)
                {
                    // ### GPS CNAV EARTH ORIENTATION PARAMETERS ###
                    const auto gps_cnav_eop = wht::any_cast<std::shared_ptr<Gps_CNAV_Eop>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->gps_cnav_eop = *gps_cnav_eop;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->gps_cnav_eop = *gps_cnav_eop;
                        }
                    DLOG(INFO) << "New GPS CNAV EOP record has arrived";
                }
            else if (msg_type_hash_code == d_gps_cnav_utc_model_sptr_type_hash_code)
                {
                    // ### GPS CNAV UTC MODEL ###
                    const auto gps_cnav_utc_model = wht::any_cast<std::shared_ptr<Gps_CNAV_Utc_Model>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->gps_cnav_utc_model = *gps_cnav_utc_model;
                    {
                        d_user_pvt_solver->gps_cnav_utc_model = *gps_cnav_utc_model;
                    }
                    DLOG(INFO) << "New CNAV UTC record has arrived";
                }

            else if (msg_type_hash_code == d_gps_almanac_sptr_type_hash_code)
                {
                    // ### GPS ALMANAC ###
                    const auto gps_almanac = wht::any_cast<std::shared_ptr<Gps_Almanac>>(pmt::any_ref(msg));
                    Gps_Almanac new_almanac = *gps_almanac;
                    // AS_status comes from page 25 of subframe 4: a channel that has not
                    // decoded it yet reports it as unknown (<= 0). Keep the stored value.
                    const auto stored_almanac = d_internal_pvt_solver->gps_almanac_map.find(static_cast<int>(new_almanac.PRN));
                    if ((new_almanac.AS_status <= 0) && (stored_almanac != d_internal_pvt_solver->gps_almanac_map.cend()) && (stored_almanac->second.AS_status > 0))
                        {
                            new_almanac.AS_status = stored_almanac->second.AS_status;
                        }
                    d_internal_pvt_solver->gps_almanac_map[new_almanac.PRN] = new_almanac;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->gps_almanac_map[new_almanac.PRN] = new_almanac;
                        }
                    DLOG(INFO) << "New GPS almanac record has arrived";
                }

            // *********************** Galileo telemetry ***********************
            else if (msg_type_hash_code == d_galileo_ephemeris_sptr_type_hash_code)
                {
                    // ### Galileo EPHEMERIS ###
                    auto galileo_eph = wht::any_cast<std::shared_ptr<Galileo_Ephemeris>>(pmt::any_ref(msg));
                    if (galileo_eph->nav_message_type == Galileo_Nav_Message_Type::Unknown)
                        {
                            galileo_eph = std::make_shared<Galileo_Ephemeris>(*galileo_eph);
                            galileo_eph->nav_message_type = d_internal_pvt_solver->galileo_nav_message_type_for_pvt();
                            LOG(WARNING) << "Galileo ephemeris for PRN " << galileo_eph->PRN
                                         << " has no navigation-message provenance; assigning the receiver's automatic PVT source";
                        }
                    // insert new ephemeris record
                    DLOG(INFO) << "Galileo New Ephemeris record inserted in global map with TOW =" << galileo_eph->tow
                               << ", GALILEO Week Number =" << galileo_eph->WN
                               << " and Ephemeris IOD = " << galileo_eph->IOD_ephemeris;
                    // todo: Send only new sets of ephemeris (new TOE), not sent to the client
                    // send the new eph to the eph monitor (if enabled)
                    if (d_flag_monitor_ephemeris_enabled)
                        {
                            d_eph_udp_sink_ptr->write_galileo_ephemeris(galileo_eph);
                        }
                    // update/insert new ephemeris record to the global ephemeris map
                    if (d_rinex_output_enabled && d_rp->is_rinex_header_written())  // The header is already written, we can now log the navigation message data
                        {
                            const auto& source_map = d_internal_pvt_solver->galileo_ephemeris_store.by_source(galileo_eph->nav_message_type);
                            const auto eph_it = source_map.find(galileo_eph->PRN);

                            if ((eph_it == source_map.cend() || eph_it->second.toe != galileo_eph->toe ||
                                    eph_it->second.IOD_ephemeris != galileo_eph->IOD_ephemeris) &&
                                galileo_eph->WN != 0 && galileo_eph->PRN <= 36)
                                {
                                    d_rp->log_rinex_nav_gal_nav({{galileo_eph->PRN, *galileo_eph}});  // New record!
                                }
                        }
                    d_internal_pvt_solver->store_galileo_ephemeris(*galileo_eph);
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->store_galileo_ephemeris(*galileo_eph);
                        }
                    const bool reports_unhealthy =
                        (galileo_eph->nav_message_type == Galileo_Nav_Message_Type::FNAV &&
                            ((galileo_eph->E5a_HS != 0) || galileo_eph->E5a_DVS)) ||
                        (galileo_eph->nav_message_type == Galileo_Nav_Message_Type::INAV &&
                            (((galileo_eph->E1B_HS != 0) || galileo_eph->E1B_DVS) ||
                                ((galileo_eph->E5b_HS != 0) || galileo_eph->E5b_DVS)));
                    if (reports_unhealthy)
                        {
                            std::cout << TEXT_RED << "Satellite " << Gnss_Satellite(std::string("Galileo"), galileo_eph->PRN)
                                      << " reports an unhealthy status,";
                            if (d_use_unhealthy_sats)
                                {
                                    std::cout << " use PVT solutions at your own risk" << TEXT_RESET << '\n';
                                }
                            else
                                {
                                    std::cout << " not used for navigation" << TEXT_RESET << '\n';
                                }
                        }
                }
            else if (msg_type_hash_code == d_galileo_reduced_ced_sptr_type_hash_code)
                {
                    // Reduced CED remains separate from full Galileo ephemerides so it cannot
                    // enter RINEX, RTCM, HAS, or IOD-based OSNMA processing.
                    const auto reduced_ced = wht::any_cast<std::shared_ptr<Galileo_Reduced_CED>>(pmt::any_ref(msg));
                    if (reduced_ced->PRN >= 1U && reduced_ced->PRN <= 36U)
                        {
                            d_internal_pvt_solver->galileo_reduced_ced_map[reduced_ced->PRN] = *reduced_ced;
                            if (d_enable_rx_clock_correction == true)
                                {
                                    d_user_pvt_solver->galileo_reduced_ced_map[reduced_ced->PRN] = *reduced_ced;
                                }
                            DLOG(INFO) << "Galileo Reduced CED stored for PRN " << reduced_ced->PRN
                                       << " at WN=" << reduced_ced->WN << ", TOW=" << reduced_ced->TOTRedCED;
                        }
                }
            else if (msg_type_hash_code == d_galileo_iono_sptr_type_hash_code)
                {
                    // ### Galileo IONO ###
                    const auto galileo_iono = wht::any_cast<std::shared_ptr<Galileo_Iono>>(pmt::any_ref(msg));
                    // In OSNMA strict mode, the model comes from the data that OSNMA verified
                    if (!d_osnma_strict)
                        {
                            d_internal_pvt_solver->galileo_iono = *galileo_iono;
                            if (d_enable_rx_clock_correction == true)
                                {
                                    d_user_pvt_solver->galileo_iono = *galileo_iono;
                                }
                        }
                    DLOG(INFO) << "New IONO record has arrived";
                }
            else if (msg_type_hash_code == d_galileo_utc_model_sptr_type_hash_code)
                {
                    // ### Galileo UTC MODEL ###
                    const auto galileo_utc_model = wht::any_cast<std::shared_ptr<Galileo_Utc_Model>>(pmt::any_ref(msg));
                    // In OSNMA strict mode, the model comes from the data that OSNMA verified
                    if (!d_osnma_strict)
                        {
                            d_internal_pvt_solver->galileo_utc_model = *galileo_utc_model;
                            if (d_enable_rx_clock_correction == true)
                                {
                                    d_user_pvt_solver->galileo_utc_model = *galileo_utc_model;
                                }
                        }
                    DLOG(INFO) << "New UTC record has arrived";
                }
            else if (msg_type_hash_code == d_galileo_almanac_helper_sptr_type_hash_code)
                {
                    // ### Galileo Almanac ###
                    const auto galileo_almanac_helper = wht::any_cast<std::shared_ptr<Galileo_Almanac_Helper>>(pmt::any_ref(msg));
                    const Galileo_Almanac sv1 = galileo_almanac_helper->get_almanac(1);
                    const Galileo_Almanac sv2 = galileo_almanac_helper->get_almanac(2);
                    const Galileo_Almanac sv3 = galileo_almanac_helper->get_almanac(3);

                    if (sv1.PRN != 0)
                        {
                            d_internal_pvt_solver->galileo_almanac_map[sv1.PRN] = sv1;
                            if (d_enable_rx_clock_correction == true)
                                {
                                    d_user_pvt_solver->galileo_almanac_map[sv1.PRN] = sv1;
                                }
                        }
                    if (sv2.PRN != 0)
                        {
                            d_internal_pvt_solver->galileo_almanac_map[sv2.PRN] = sv2;
                            if (d_enable_rx_clock_correction == true)
                                {
                                    d_user_pvt_solver->galileo_almanac_map[sv2.PRN] = sv2;
                                }
                        }
                    if (sv3.PRN != 0)
                        {
                            d_internal_pvt_solver->galileo_almanac_map[sv3.PRN] = sv3;
                            if (d_enable_rx_clock_correction == true)
                                {
                                    d_user_pvt_solver->galileo_almanac_map[sv3.PRN] = sv3;
                                }
                        }
                    DLOG(INFO) << "New Galileo Almanac data have arrived";
                }
            else if (msg_type_hash_code == d_galileo_almanac_sptr_type_hash_code)
                {
                    // ### Galileo Almanac ###
                    const auto galileo_alm = wht::any_cast<std::shared_ptr<Galileo_Almanac>>(pmt::any_ref(msg));
                    // update/insert new almanac record to the global almanac map
                    d_internal_pvt_solver->galileo_almanac_map[galileo_alm->PRN] = *galileo_alm;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->galileo_almanac_map[galileo_alm->PRN] = *galileo_alm;
                        }
                }

            // **************** GLONASS GNAV Telemetry *************************
            else if (msg_type_hash_code == d_glonass_gnav_ephemeris_sptr_type_hash_code)
                {
                    // ### GLONASS GNAV EPHEMERIS ###
                    const auto glonass_gnav_eph = wht::any_cast<std::shared_ptr<Glonass_Gnav_Ephemeris>>(pmt::any_ref(msg));
                    // TODO Add GLONASS with gps week number and tow,
                    // insert new ephemeris record
                    DLOG(INFO) << "GLONASS GNAV New Ephemeris record inserted in global map with TOW =" << glonass_gnav_eph->d_TOW
                               << ", Week Number =" << glonass_gnav_eph->d_WN
                               << " and Ephemeris IOD in UTC = " << glonass_gnav_eph->glot_to_utc(glonass_gnav_eph->d_t_b, 0.0)
                               << " from SV = " << glonass_gnav_eph->i_satellite_slot_number;
                    // update/insert new ephemeris record to the global ephemeris map
                    if (d_rinex_output_enabled && d_rp->is_rinex_header_written())  // The header is already written, we can now log the navigation message data
                        {
                            const auto eph_it = d_internal_pvt_solver->glonass_gnav_ephemeris_map.find(glonass_gnav_eph->PRN);

                            if (eph_it == d_internal_pvt_solver->glonass_gnav_ephemeris_map.cend() || eph_it->second.d_t_b != glonass_gnav_eph->d_t_b)
                                {
                                    d_rp->log_rinex_nav_glo_gnav({{glonass_gnav_eph->PRN, *glonass_gnav_eph}});  // New record!
                                }
                        }
                    d_internal_pvt_solver->glonass_gnav_ephemeris_map[glonass_gnav_eph->PRN] = *glonass_gnav_eph;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->glonass_gnav_ephemeris_map[glonass_gnav_eph->PRN] = *glonass_gnav_eph;
                        }
                }
            else if (msg_type_hash_code == d_glonass_gnav_utc_model_sptr_type_hash_code)
                {
                    // ### GLONASS GNAV UTC MODEL ###
                    const auto glonass_gnav_utc_model = wht::any_cast<std::shared_ptr<Glonass_Gnav_Utc_Model>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->glonass_gnav_utc_model = *glonass_gnav_utc_model;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->glonass_gnav_utc_model = *glonass_gnav_utc_model;
                        }
                    DLOG(INFO) << "New GLONASS GNAV UTC record has arrived";
                }
            else if (msg_type_hash_code == d_glonass_gnav_almanac_sptr_type_hash_code)
                {
                    // ### GLONASS GNAV Almanac ###
                    const auto glonass_gnav_almanac = wht::any_cast<std::shared_ptr<Glonass_Gnav_Almanac>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->glonass_gnav_almanac = *glonass_gnav_almanac;
                    d_internal_pvt_solver->glonass_gnav_almanac_map[glonass_gnav_almanac->PRN] = *glonass_gnav_almanac;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->glonass_gnav_almanac = *glonass_gnav_almanac;
                            d_user_pvt_solver->glonass_gnav_almanac_map[glonass_gnav_almanac->PRN] = *glonass_gnav_almanac;
                        }
                    DLOG(INFO) << "New GLONASS GNAV Almanac has arrived"
                               << ", GLONASS GNAV Slot Number =" << glonass_gnav_almanac->d_n_A;
                }

            // *********************** BeiDou telemetry ************************
            else if (msg_type_hash_code == d_beidou_dnav_ephemeris_sptr_type_hash_code)
                {
                    // ### Beidou EPHEMERIS ###
                    const auto bds_dnav_eph = wht::any_cast<std::shared_ptr<Beidou_Dnav_Ephemeris>>(pmt::any_ref(msg));
                    DLOG(INFO) << "Ephemeris record has arrived from SAT ID "
                               << bds_dnav_eph->PRN << " (Block "
                               << bds_dnav_eph->satelliteBlock[bds_dnav_eph->PRN] << ")"
                               << "inserted with Toe=" << bds_dnav_eph->toe << " and BDS Week="
                               << bds_dnav_eph->WN;
                    // update/insert new ephemeris record to the global ephemeris map
                    if (d_rinex_output_enabled && d_rp->is_rinex_header_written())  // The header is already written, we can now log the navigation message data
                        {
                            const auto eph_it = d_internal_pvt_solver->beidou_dnav_ephemeris_map.find(bds_dnav_eph->PRN);

                            if (eph_it == d_internal_pvt_solver->beidou_dnav_ephemeris_map.cend() || eph_it->second.toc != bds_dnav_eph->toc)
                                {
                                    d_rp->log_rinex_nav_bds_dnav({{bds_dnav_eph->PRN, *bds_dnav_eph}});  // New record!
                                }
                        }
                    d_internal_pvt_solver->beidou_dnav_ephemeris_map[bds_dnav_eph->PRN] = *bds_dnav_eph;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->beidou_dnav_ephemeris_map[bds_dnav_eph->PRN] = *bds_dnav_eph;
                        }
                    if (bds_dnav_eph->SV_health != 0)
                        {
                            std::cout << TEXT_RED << "Satellite " << Gnss_Satellite(std::string("Beidou"), bds_dnav_eph->PRN)
                                      << " reports an unhealthy status,";
                            if (d_use_unhealthy_sats)
                                {
                                    std::cout << " use PVT solutions at your own risk" << TEXT_RESET << '\n';
                                }
                            else
                                {
                                    std::cout << " not used for navigation" << TEXT_RESET << '\n';
                                }
                        }
                }
            else if (msg_type_hash_code == d_beidou_dnav_iono_sptr_type_hash_code)
                {
                    // ### BeiDou IONO ###
                    const auto bds_dnav_iono = wht::any_cast<std::shared_ptr<Beidou_Dnav_Iono>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->beidou_dnav_iono = *bds_dnav_iono;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->beidou_dnav_iono = *bds_dnav_iono;
                        }
                    DLOG(INFO) << "New BeiDou DNAV IONO record has arrived";
                }
            else if (msg_type_hash_code == d_beidou_dnav_utc_model_sptr_type_hash_code)
                {
                    // ### BeiDou UTC MODEL ###
                    const auto bds_dnav_utc_model = wht::any_cast<std::shared_ptr<Beidou_Dnav_Utc_Model>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->beidou_dnav_utc_model = *bds_dnav_utc_model;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->beidou_dnav_utc_model = *bds_dnav_utc_model;
                        }
                    DLOG(INFO) << "New BeiDou DNAV UTC record has arrived";
                }
            else if (msg_type_hash_code == d_beidou_dnav_almanac_sptr_type_hash_code)
                {
                    // ### BeiDou ALMANAC ###
                    const auto bds_dnav_almanac = wht::any_cast<std::shared_ptr<Beidou_Dnav_Almanac>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->beidou_dnav_almanac_map[bds_dnav_almanac->PRN] = *bds_dnav_almanac;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->beidou_dnav_almanac_map[bds_dnav_almanac->PRN] = *bds_dnav_almanac;
                        }
                    DLOG(INFO) << "New BeiDou DNAV almanac record has arrived";
                }
            else if (msg_type_hash_code == d_beidou_cnav1_ephemeris_sptr_type_hash_code)
                {
                    const auto bds_cnav_eph = wht::any_cast<std::shared_ptr<Beidou_Cnav1_Ephemeris>>(pmt::any_ref(msg));
                    const bool is_cnav2 = bds_cnav_eph->sig_type == BDS_EPH_SOURCE_CNAV2;
                    auto& eph_map = is_cnav2 ? d_internal_pvt_solver->beidou_cnav2_ephemeris_map
                                             : d_internal_pvt_solver->beidou_cnav1_ephemeris_map;
                    if (d_rinex_output_enabled && d_rp->is_rinex_header_written())
                        {
                            const auto eph_it = eph_map.find(bds_cnav_eph->PRN);
                            const bool is_new = eph_it == eph_map.cend() ||
                                                eph_it->second.toe != bds_cnav_eph->toe ||
                                                eph_it->second.toc != bds_cnav_eph->toc ||
                                                eph_it->second.IODE != bds_cnav_eph->IODE ||
                                                eph_it->second.IODC != bds_cnav_eph->IODC ||
                                                (is_cnav2 &&
                                                    (eph_it->second.hs != bds_cnav_eph->hs ||
                                                        eph_it->second.TGD_B1Cp != bds_cnav_eph->TGD_B1Cp ||
                                                        eph_it->second.TGD_B2ap != bds_cnav_eph->TGD_B2ap ||
                                                        eph_it->second.ISC_B2ad != bds_cnav_eph->ISC_B2ad));
                            if (is_new)
                                {
                                    if (is_cnav2)
                                        {
                                            d_rp->log_rinex_nav_bds_cnav2({{bds_cnav_eph->PRN, *bds_cnav_eph}});
                                        }
                                    else
                                        {
                                            d_rp->log_rinex_nav_bds_cnav1({{bds_cnav_eph->PRN, *bds_cnav_eph}}, d_internal_pvt_solver->beidou_cnav1_page_data_map);
                                        }
                                }
                        }
                    eph_map[bds_cnav_eph->PRN] = *bds_cnav_eph;
                    if (d_enable_rx_clock_correction == true)
                        {
                            auto& user_map = is_cnav2 ? d_user_pvt_solver->beidou_cnav2_ephemeris_map
                                                      : d_user_pvt_solver->beidou_cnav1_ephemeris_map;
                            user_map[bds_cnav_eph->PRN] = *bds_cnav_eph;
                        }
                    DLOG(INFO) << (is_cnav2 ? "New BeiDou B-CNAV2 ephemeris record has arrived from SAT ID "
                                            : "New BeiDou B-CNAV1 ephemeris record has arrived from SAT ID ")
                               << bds_cnav_eph->PRN;
                }
            else if (msg_type_hash_code == d_beidou_cnav1_iono_sptr_type_hash_code)
                {
                    const auto bds_cnav1_iono = wht::any_cast<std::shared_ptr<Beidou_Cnav1_Iono>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->beidou_cnav1_iono = *bds_cnav1_iono;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->beidou_cnav1_iono = *bds_cnav1_iono;
                        }
                    DLOG(INFO) << "New BeiDou B-CNAV1 IONO record has arrived";
                }
            else if (msg_type_hash_code == d_beidou_cnav1_utc_model_sptr_type_hash_code)
                {
                    const auto bds_cnav1_utc = wht::any_cast<std::shared_ptr<Beidou_Cnav1_Utc_Model>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->beidou_cnav1_utc_model = *bds_cnav1_utc;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->beidou_cnav1_utc_model = *bds_cnav1_utc;
                        }
                    DLOG(INFO) << "New BeiDou B-CNAV1 UTC record has arrived";
                }
            else if (msg_type_hash_code == d_beidou_cnav1_page_data_sptr_type_hash_code)
                {
                    const auto bds_cnav1_page = wht::any_cast<std::shared_ptr<Beidou_Cnav1_PageData_Message>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->beidou_cnav1_page_data_map[bds_cnav1_page->PRN] = bds_cnav1_page->page_data;
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->beidou_cnav1_page_data_map[bds_cnav1_page->PRN] = bds_cnav1_page->page_data;
                        }
                    DLOG(INFO) << "New BeiDou B-CNAV1 page data record has arrived from SAT ID " << bds_cnav1_page->PRN
                               << " PageID=" << bds_cnav1_page->page_data.common.page_id;
                }
            else if (msg_type_hash_code == d_sbas_raw_message_sptr_type_hash_code)
                {
                    const auto sbas_message = wht::any_cast<std::shared_ptr<Sbas_Raw_Message>>(pmt::any_ref(msg));
                    d_internal_pvt_solver->store_sbas_message(*sbas_message);
                    if (d_enable_rx_clock_correction == true)
                        {
                            d_user_pvt_solver->store_sbas_message(*sbas_message);
                        }
                    DLOG(INFO) << "SBAS MT" << sbas_message->message_type()
                               << " from PRN " << sbas_message->prn()
                               << " forwarded to the RTKLIB correction engine";
                }
            else if (msg_type_hash_code == d_coarse_time_reference_sptr_type_hash_code)
                {
                    d_coarse_time_reference = *wht::any_cast<std::shared_ptr<Coarse_Time_Reference>>(pmt::any_ref(msg));
                    if (d_coarse_time_navigation && d_coarse_time_reference.valid)
                        {
                            std::ostringstream ss;
                            ss << "[coarse-time] a priori position: " << d_coarse_time_reference.lat_deg << ", " << d_coarse_time_reference.lon_deg << "; a priori time from ";
                            switch (d_coarse_time_reference.time_source)
                                {
                                case Coarse_Time_Reference::Time_Source::Configuration:
                                    ss << "GNSS-SDR.AGNSS_ref_utc_time";
                                    break;
                                case Coarse_Time_Reference::Time_Source::Server:
                                    ss << "the assistance server";
                                    break;
                                default:
                                    ss << "the clock of this computer. For a recording, set GNSS-SDR.AGNSS_ref_utc_time to the time of its first sample";
                                    break;
                                }
                            LOG(INFO) << ss.str();
                        }
                }
            else
                {
                    LOG(WARNING) << "msg_handler_telemetry unknown object type!";
                }

            if (msg_type_hash_code == d_gps_ephemeris_sptr_type_hash_code)
                {
                    publish_navigation_snapshot(NavigationData::GpsEphemeris);
                }
            else if (msg_type_hash_code == d_gps_cnav_ephemeris_sptr_type_hash_code)
                {
                    publish_navigation_snapshot(NavigationData::GpsCnavEphemeris);
                }
            else if (msg_type_hash_code == d_glonass_gnav_ephemeris_sptr_type_hash_code)
                {
                    publish_navigation_snapshot(NavigationData::GlonassEphemeris);
                }
            else if (msg_type_hash_code == d_glonass_gnav_almanac_sptr_type_hash_code)
                {
                    publish_navigation_snapshot(NavigationData::GlonassAlmanac);
                }
            else if (msg_type_hash_code == d_glonass_gnav_utc_model_sptr_type_hash_code)
                {
                    publish_navigation_snapshot(NavigationData::GlonassUtcModel);
                }
            else if (msg_type_hash_code == d_gps_almanac_sptr_type_hash_code)
                {
                    publish_navigation_snapshot(NavigationData::GpsAlmanac);
                }
            else if (msg_type_hash_code == d_galileo_ephemeris_sptr_type_hash_code)
                {
                    publish_navigation_snapshot(NavigationData::GalileoEphemeris);
                }
            else if (msg_type_hash_code == d_galileo_almanac_sptr_type_hash_code || msg_type_hash_code == d_galileo_almanac_helper_sptr_type_hash_code)
                {
                    publish_navigation_snapshot(NavigationData::GalileoAlmanac);
                }
            else if (msg_type_hash_code == d_beidou_dnav_ephemeris_sptr_type_hash_code)
                {
                    publish_navigation_snapshot(NavigationData::BeidouEphemeris);
                }
            else if (msg_type_hash_code == d_beidou_cnav1_ephemeris_sptr_type_hash_code ||
                     msg_type_hash_code == d_beidou_cnav1_page_data_sptr_type_hash_code)
                {
                    publish_navigation_snapshot(NavigationData::BeidouCnavEphemeris);
                }
            else if (msg_type_hash_code == d_beidou_dnav_almanac_sptr_type_hash_code)
                {
                    publish_navigation_snapshot(NavigationData::BeidouAlmanac);
                }
        }
    catch (const wht::bad_any_cast& e)
        {
            LOG(WARNING) << "msg_handler_telemetry Bad any_cast: " << e.what();
        }
}


void rtklib_pvt_gs::msg_handler_has_data(const pmt::pmt_t& msg)
{
    try
        {
            const size_t msg_type_hash_code = pmt::any_ref(msg).type().hash_code();
            if (msg_type_hash_code == d_galileo_has_data_sptr_type_hash_code)
                {
                    const auto has_data = wht::any_cast<std::shared_ptr<Galileo_HAS_data>>(pmt::any_ref(msg));
                    const bool has_valid_gst =
                        has_data->week != GALILEO_HAS_INVALID_WEEK && has_data->tow < GALILEO_HAS_SECONDS_PER_WEEK;
                    if (d_use_has_corrections && (has_data->has_status == 3))  // do not use HAS
                        {
                            d_internal_pvt_solver->clear_has_corrections();
                            if (d_enable_rx_clock_correction == true)
                                {
                                    d_user_pvt_solver->clear_has_corrections();
                                }
                        }
                    else if (d_use_has_corrections && (has_data->has_status == 1) && has_valid_gst)  // operational mode
                        {
                            d_internal_pvt_solver->store_has_data(*has_data);
                            if (d_enable_rx_clock_correction == true)
                                {
                                    d_user_pvt_solver->store_has_data(*has_data);
                                }
                        }
                    if (d_has_simple_printer)
                        {
                            d_has_simple_printer->print_message(has_data.get());
                        }
                    if (d_has_csv_printer)
                        {
                            d_has_csv_printer->print_message(has_data.get());
                        }
                    if (d_rtcm_printer && has_valid_gst)
                        {
                            d_rtcm_printer->Print_IGM_Messages(*has_data.get());
                        }
                }
        }
    catch (const wht::bad_any_cast& e)
        {
            LOG(WARNING) << "msg_handler_has_data Bad any_cast: " << e.what();
        }
}


bool rtklib_pvt_gs::is_verified_by_osnma(const Galileo_Ephemeris& ephemeris) const
{
    // The ephemeris is authenticated only if it was decoded from the very bits
    // that OSNMA verified
    const auto auth_nav_data_list = d_auth_nav_data_map.find(ephemeris.PRN);
    if (auth_nav_data_list == d_auth_nav_data_map.cend())
        {
            return false;
        }
    const auto auth_it = auth_nav_data_list->second.find(ephemeris.osnma_nav_bits);
    if (auth_it == auth_nav_data_list->second.cend())
        {
            return false;
        }
    const auto eph_gst = osnma::galileo_gst_seconds(osnma::galileo_week_to_uint(ephemeris.WN),
        osnma::galileo_tow_to_uint(ephemeris.tow));
    return osnma::auth_gst_matches_nav_data(auth_it->second, eph_gst);
}


void rtklib_pvt_gs::msg_handler_osnma(const pmt::pmt_t& msg)
{
    try
        {
            // Navigation data verified by OSNMA: the satellite it belongs to, its bits,
            // and the time at the beginning of the subframe in which they were received.
            const size_t msg_type_hash_code = pmt::any_ref(msg).type().hash_code();
            if (msg_type_hash_code == typeid(std::shared_ptr<OSNMA_NavData>).hash_code())
                {
                    const auto osnma_data = wht::any_cast<std::shared_ptr<OSNMA_NavData>>(pmt::any_ref(msg));
                    if (osnma_data->get_verified_status())
                        {
                            auto auth_wn = osnma_data->get_wn_sf0();
                            auto auth_tow = osnma_data->get_tow_sf0();
                            if (auth_wn == 0 && auth_tow == 0 &&
                                (osnma_data->get_last_received_WN() != 0 || osnma_data->get_last_received_TOW() != 0))
                                {
                                    auth_wn = osnma_data->get_last_received_WN();
                                    auth_tow = osnma_data->get_last_received_TOW();
                                }
                            const uint64_t auth_gst = osnma::galileo_gst_seconds(auth_wn, auth_tow);

                            // I/NAV Words 1 to 5 (ADKD 0 and 12). Empty for the timing data of ADKD 4
                            const std::string auth_nav_bits = osnma_data->get_ephemeris_data();
                            if (!auth_nav_bits.empty())
                                {
                                    // Keep the verified bits: PRN and issue of data do not identify them
                                    d_auth_nav_data_map[osnma_data->get_prn_d()][auth_nav_bits] = auth_gst;
                                }

                            if (d_osnma_strict)
                                {
                                    // Models decoded from the verified bits. Data sets verified
                                    // late do not replace the models of more recent ones
                                    if (!auth_nav_bits.empty() && auth_gst >= d_auth_galileo_iono_gst)
                                        {
                                            Galileo_Iono galileo_iono = Galileo_Inav_Message::get_iono_from_osnma_nav_bits(auth_nav_bits);
                                            if (galileo_iono.valid)
                                                {
                                                    galileo_iono.WN = static_cast<int32_t>(auth_wn);
                                                    galileo_iono.tow = static_cast<int32_t>(auth_tow);
                                                    d_auth_galileo_iono_gst = auth_gst;
                                                    d_internal_pvt_solver->galileo_iono = galileo_iono;
                                                    if (d_enable_rx_clock_correction == true)
                                                        {
                                                            d_user_pvt_solver->galileo_iono = galileo_iono;
                                                        }
                                                }
                                        }
                                    // I/NAV Words 6 and 10 (ADKD 4)
                                    const std::string auth_timing_bits = osnma_data->get_utc_data();
                                    if (!auth_timing_bits.empty() && auth_gst >= d_auth_galileo_utc_model_gst)
                                        {
                                            const Galileo_Utc_Model galileo_utc_model = Galileo_Inav_Message::get_utc_model_from_osnma_nav_bits(auth_timing_bits);
                                            if (galileo_utc_model.flag_utc_model)
                                                {
                                                    d_auth_galileo_utc_model_gst = auth_gst;
                                                    d_internal_pvt_solver->galileo_utc_model = galileo_utc_model;
                                                    if (d_enable_rx_clock_correction == true)
                                                        {
                                                            d_user_pvt_solver->galileo_utc_model = galileo_utc_model;
                                                        }
                                                }
                                        }
                                }
                        }
                }
        }
    catch (const wht::bad_any_cast& e)
        {
            LOG(WARNING) << "msg_handler_osnma Bad any_cast: " << e.what();
        }
}


std::shared_ptr<const rtklib_pvt_gs::NavigationSnapshot> rtklib_pvt_gs::navigation_snapshot() const
{
    std::lock_guard<std::mutex> lock(d_snapshot_mutex);
    return d_navigation_snapshot;
}


void rtklib_pvt_gs::publish_navigation_snapshot(NavigationData data)
{
    const auto previous = navigation_snapshot();
    auto updated = std::make_shared<NavigationSnapshot>(*previous);
    switch (data)
        {
        case NavigationData::GpsCnavEphemeris:
            updated->gps_cnav_ephemeris = std::make_shared<const NavigationSnapshot::GpsCnavEphemerisMap>(d_internal_pvt_solver->gps_cnav_ephemeris_map);
            break;
        case NavigationData::GlonassEphemeris:
            updated->glonass_ephemeris = std::make_shared<const NavigationSnapshot::GlonassEphemerisMap>(d_internal_pvt_solver->glonass_gnav_ephemeris_map);
            break;
        case NavigationData::GlonassAlmanac:
            updated->glonass_almanac = std::make_shared<const NavigationSnapshot::GlonassAlmanacMap>(d_internal_pvt_solver->glonass_gnav_almanac_map);
            break;
        case NavigationData::GlonassUtcModel:
            updated->glonass_utc_model = d_internal_pvt_solver->glonass_gnav_utc_model;
            break;
        case NavigationData::GpsEphemeris:
            updated->gps_ephemeris = std::make_shared<const NavigationSnapshot::GpsEphemerisMap>(d_internal_pvt_solver->gps_ephemeris_map);
            break;
        case NavigationData::GpsAlmanac:
            updated->gps_almanac = std::make_shared<const NavigationSnapshot::GpsAlmanacMap>(d_internal_pvt_solver->gps_almanac_map);
            break;
        case NavigationData::GalileoEphemeris:
            updated->galileo_ephemeris = std::make_shared<const NavigationSnapshot::GalileoEphemerisMap>(d_internal_pvt_solver->get_galileo_ephemeris_map_for_pvt());
            break;
        case NavigationData::GalileoAlmanac:
            updated->galileo_almanac = std::make_shared<const NavigationSnapshot::GalileoAlmanacMap>(d_internal_pvt_solver->galileo_almanac_map);
            break;
        case NavigationData::BeidouEphemeris:
            updated->beidou_ephemeris = std::make_shared<const NavigationSnapshot::BeidouEphemerisMap>(d_internal_pvt_solver->beidou_dnav_ephemeris_map);
            break;
        case NavigationData::BeidouCnavEphemeris:
            {
                auto cnav1 = std::make_shared<NavigationSnapshot::BeidouCnavEphemerisMap>(d_internal_pvt_solver->beidou_cnav1_ephemeris_map);
                // B-CNAV1 health may arrive on a later page without a new orbit.
                // Use the same latest-page health as the PVT solver.
                for (auto& entry : *cnav1)
                    {
                        const auto page = d_internal_pvt_solver->beidou_cnav1_page_data_map.find(entry.first);
                        if (page != d_internal_pvt_solver->beidou_cnav1_page_data_map.cend())
                            {
                                entry.second.hs = page->second.common.hs;
                            }
                    }
                updated->beidou_cnav1_ephemeris = std::move(cnav1);
                updated->beidou_cnav2_ephemeris = std::make_shared<const NavigationSnapshot::BeidouCnavEphemerisMap>(d_internal_pvt_solver->beidou_cnav2_ephemeris_map);
                break;
            }
        case NavigationData::BeidouAlmanac:
            updated->beidou_almanac = std::make_shared<const NavigationSnapshot::BeidouAlmanacMap>(d_internal_pvt_solver->beidou_dnav_almanac_map);
            break;
        case NavigationData::RetainedAlmanacs:
            updated->gps_almanac = std::make_shared<const NavigationSnapshot::GpsAlmanacMap>(d_internal_pvt_solver->gps_almanac_map);
            updated->galileo_almanac = std::make_shared<const NavigationSnapshot::GalileoAlmanacMap>(d_internal_pvt_solver->galileo_almanac_map);
            updated->beidou_almanac = std::make_shared<const NavigationSnapshot::BeidouAlmanacMap>(d_internal_pvt_solver->beidou_dnav_almanac_map);
            updated->glonass_almanac = std::make_shared<const NavigationSnapshot::GlonassAlmanacMap>(d_internal_pvt_solver->glonass_gnav_almanac_map);
            // The GLONASS almanac date can come from its retained UTC model.
            updated->glonass_utc_model = d_internal_pvt_solver->glonass_gnav_utc_model;
            break;
        }
    std::shared_ptr<const NavigationSnapshot> published = std::move(updated);
    {
        std::lock_guard<std::mutex> lock(d_snapshot_mutex);
        // A concurrent clear must not be undone by a snapshot built before
        // the worker has applied that clear to the solver maps.
        if (d_navigation_generation.load(std::memory_order_relaxed) == d_applied_navigation_generation)
            {
                d_navigation_snapshot.swap(published);
            }
    }
}


std::map<int, Gps_Ephemeris> rtklib_pvt_gs::get_gps_ephemeris_map() const
{
    const auto snapshot = navigation_snapshot();
    return *snapshot->gps_ephemeris;
}


std::map<int, Gps_Almanac> rtklib_pvt_gs::get_gps_almanac_map() const
{
    const auto snapshot = navigation_snapshot();
    return *snapshot->gps_almanac;
}


std::map<int, Galileo_Ephemeris> rtklib_pvt_gs::get_galileo_ephemeris_map() const
{
    const auto snapshot = navigation_snapshot();
    return *snapshot->galileo_ephemeris;
}


std::map<int, Galileo_Almanac> rtklib_pvt_gs::get_galileo_almanac_map() const
{
    const auto snapshot = navigation_snapshot();
    return *snapshot->galileo_almanac;
}


std::map<int, Beidou_Dnav_Ephemeris> rtklib_pvt_gs::get_beidou_dnav_ephemeris_map() const
{
    const auto snapshot = navigation_snapshot();
    return *snapshot->beidou_ephemeris;
}


std::map<int, Beidou_Cnav1_Ephemeris> rtklib_pvt_gs::get_beidou_cnav1_ephemeris_map() const
{
    return *navigation_snapshot()->beidou_cnav1_ephemeris;
}


std::map<int, Beidou_Cnav1_Ephemeris> rtklib_pvt_gs::get_beidou_cnav2_ephemeris_map() const
{
    return *navigation_snapshot()->beidou_cnav2_ephemeris;
}


std::map<int, Beidou_Dnav_Almanac> rtklib_pvt_gs::get_beidou_dnav_almanac_map() const
{
    const auto snapshot = navigation_snapshot();
    return *snapshot->beidou_almanac;
}


namespace
{
void clear_navigation_maps(Rtklib_Solver& solver, bool keep_almanac)
{
    solver.clear_gps_ephemerides();
    solver.gps_cnav_ephemeris_map.clear();
    solver.gps_cnav2_ephemeris_map.clear();
    solver.glonass_gnav_ephemeris_map.clear();
    solver.galileo_ephemeris_map.clear();
    solver.galileo_ephemeris_store.clear();
    solver.galileo_reduced_ced_map.clear();
    solver.beidou_dnav_ephemeris_map.clear();
    solver.beidou_cnav1_ephemeris_map.clear();
    solver.beidou_cnav2_ephemeris_map.clear();
    solver.beidou_cnav1_page_data_map.clear();
    if (keep_almanac)
        {
            return;
        }
    solver.gps_almanac_map.clear();
    solver.glonass_gnav_almanac_map.clear();
    solver.glonass_gnav_almanac = Glonass_Gnav_Almanac();
    solver.galileo_almanac_map.clear();
    solver.beidou_dnav_almanac_map.clear();
}
}  // namespace


void rtklib_pvt_gs::clear_ephemeris()
{
    request_navigation_clear(NavigationClear::All);
}


void rtklib_pvt_gs::clear_ephemeris_keep_almanac()
{
    request_navigation_clear(NavigationClear::EphemerisOnly);
}


void rtklib_pvt_gs::request_navigation_clear(NavigationClear kind)
{
    // The worker owns the solvers. Invalidate readers immediately, but defer
    // clearing the mutable maps until it is between work/telemetry callbacks.
    std::shared_ptr<const NavigationSnapshot> previous;
    {
        std::lock_guard<std::mutex> lock(d_snapshot_mutex);
        std::shared_ptr<const NavigationSnapshot> replacement = d_empty_navigation_snapshot;
        if (kind == NavigationClear::EphemerisOnly)
            {
                // Pointer copies only: the almanac maps stay shared with the
                // current snapshot, the ephemeris entries point at the empty maps.
                auto almanac_only = std::make_shared<NavigationSnapshot>(*d_navigation_snapshot);
                almanac_only->gps_ephemeris = d_empty_navigation_snapshot->gps_ephemeris;
                almanac_only->gps_cnav_ephemeris = d_empty_navigation_snapshot->gps_cnav_ephemeris;
                almanac_only->glonass_ephemeris = d_empty_navigation_snapshot->glonass_ephemeris;
                almanac_only->galileo_ephemeris = d_empty_navigation_snapshot->galileo_ephemeris;
                almanac_only->beidou_ephemeris = d_empty_navigation_snapshot->beidou_ephemeris;
                almanac_only->beidou_cnav1_ephemeris = d_empty_navigation_snapshot->beidou_cnav1_ephemeris;
                almanac_only->beidou_cnav2_ephemeris = d_empty_navigation_snapshot->beidou_cnav2_ephemeris;
                replacement = std::move(almanac_only);
            }
        // A full clear requested before the worker has applied an
        // ephemeris-only one must not be downgraded by it.
        if (kind == NavigationClear::All || d_pending_navigation_clear == NavigationClear::None)
            {
                d_pending_navigation_clear = kind;
            }
        d_navigation_generation.fetch_add(1, std::memory_order_release);
        previous = std::move(d_navigation_snapshot);
        d_navigation_snapshot = std::move(replacement);
    }
    // The previous snapshot, and the maps only it referenced, die here, outside the lock.
}


void rtklib_pvt_gs::apply_pending_navigation_clear()
{
    if (d_navigation_generation.load(std::memory_order_acquire) == d_applied_navigation_generation)
        {
            return;
        }
    uint32_t generation;
    NavigationClear kind;
    {
        std::lock_guard<std::mutex> lock(d_snapshot_mutex);
        generation = d_navigation_generation.load(std::memory_order_acquire);
        kind = d_pending_navigation_clear;
        d_pending_navigation_clear = NavigationClear::None;
    }
    const bool keep_almanac = (kind == NavigationClear::EphemerisOnly);
    clear_navigation_maps(*d_internal_pvt_solver, keep_almanac);
    if (d_enable_rx_clock_correction == true)
        {
            clear_navigation_maps(*d_user_pvt_solver, keep_almanac);
        }
    d_applied_navigation_generation = generation;
    if (keep_almanac)
        {
            // An in-flight telemetry callback may have updated the retained
            // solver maps but lost publication to the clear's generation guard.
            // Republish them now; the same guard rejects this snapshot if a
            // newer clear arrives while these maps are being copied.
            publish_navigation_snapshot(NavigationData::RetainedAlmanacs);
        }
}


bool rtklib_pvt_gs::send_ttff_msg(double ttff) const
{
    if (d_mq)
        {
            try
                {
                    d_mq->send(&ttff, sizeof(ttff), 0);  // Priority 0
                    return true;
                }
            catch (const boost::interprocess::interprocess_exception& e)
                {
                    std::cerr << "Error sending message: " << e.what() << std::endl;
                }
        }
    return false;
}


bool rtklib_pvt_gs::save_gnss_synchro_map_xml(const std::string& file_name)
{
    if (d_gnss_observables_map.empty() == false)
        {
            std::ofstream ofs;
            try
                {
                    ofs.open(file_name.c_str(), std::ofstream::trunc | std::ofstream::out);
                    boost::archive::xml_oarchive xml(ofs);
                    xml << boost::serialization::make_nvp("GNSS-SDR_gnss_synchro_map", d_gnss_observables_map);
                    LOG(INFO) << "Saved gnss_sychro map data";
                }
            catch (const std::exception& e)
                {
                    LOG(WARNING) << e.what();
                    return false;
                }
            return true;
        }

    LOG(WARNING) << "Failed to save gnss_synchro, map is empty";
    return false;
}


void rtklib_pvt_gs::log_source_timetag_info(double RX_time_ns, double TAG_time_ns)
{
    if (d_log_timetag_file.is_open())
        {
            try
                {
                    d_log_timetag_file.write(reinterpret_cast<char*>(&RX_time_ns), sizeof(double));
                    d_log_timetag_file.write(reinterpret_cast<char*>(&TAG_time_ns), sizeof(double));
                }
            catch (const std::exception& e)
                {
                    std::cerr << "Problem writing at the log PVT timetag metadata file: " << e.what() << '\n';
                }
        }
}


bool rtklib_pvt_gs::load_gnss_synchro_map_xml(const std::string& file_name)
{
    // load from xml (boost serialize)
    std::ifstream ifs;
    try
        {
            ifs.open(file_name.c_str(), std::ifstream::binary | std::ifstream::in);
            boost::archive::xml_iarchive xml(ifs);
            d_gnss_observables_map.clear();
            xml >> boost::serialization::make_nvp("GNSS-SDR_gnss_synchro_map", d_gnss_observables_map);
            // std::cout << "Loaded gnss_synchro map data with " << gnss_synchro_map.size() << " pseudoranges\n";
        }
    catch (const std::exception& e)
        {
            std::cout << e.what() << "File: " << file_name;
            return false;
        }
    return true;
}


std::vector<std::string> rtklib_pvt_gs::split_string(const std::string& s, char delim) const
{
    std::vector<std::string> v;
    std::stringstream ss(s);
    std::string item;

    while (std::getline(ss, item, delim))
        {
            *(std::back_inserter(v)++) = item;
        }

    return v;
}


bool rtklib_pvt_gs::get_latest_PVT(double* longitude_deg,
    double* latitude_deg,
    double* height_m,
    double* ground_speed_kmh,
    double* course_over_ground_deg,
    time_t* UTC_time) const
{
    LatestPvt snapshot;
    {
        std::lock_guard<std::mutex> lock(d_snapshot_mutex);
        snapshot = d_latest_pvt;
    }
    if (!snapshot.valid)
        {
            return false;
        }
    *longitude_deg = snapshot.longitude_deg;
    *latitude_deg = snapshot.latitude_deg;
    *height_m = snapshot.height_m;
    *ground_speed_kmh = snapshot.ground_speed_kmh;
    *course_over_ground_deg = snapshot.course_over_ground_deg;
    *UTC_time = snapshot.utc_time;
    return true;
}


void rtklib_pvt_gs::publish_latest_pvt()
{
    LatestPvt snapshot;
    const auto& solver = d_enable_rx_clock_correction ? d_user_pvt_solver : d_internal_pvt_solver;
    snapshot.valid = solver->is_valid_position();
    if (snapshot.valid)
        {
            snapshot.latitude_deg = solver->get_latitude();
            snapshot.longitude_deg = solver->get_longitude();
            snapshot.height_m = solver->get_height();
            snapshot.ground_speed_kmh = solver->get_speed_over_ground() * 3.6;
            snapshot.course_over_ground_deg = solver->get_course_over_ground();
            snapshot.utc_time = convert_to_time_t(solver->get_position_UTC_time());
        }
    std::lock_guard<std::mutex> lock(d_snapshot_mutex);
    d_latest_pvt = snapshot;
}


void rtklib_pvt_gs::apply_rx_clock_offset(std::map<int, Gnss_Synchro>& observables_map,
    double rx_clock_offset_s,
    double rx_clock_drift_s_s)
{
    // apply corrections according to RINEX 4.02, Table 5: Observation Corrections for Receiver Clock Offset.
    // The Doppler correction removes the receiver clock drift. Its sign follows from the
    // RINEX sign conventions (the phase changes with the pseudorange, and the Doppler is
    // positive for approaching satellites, so Doppler = -d(phase)/dt) and from the RTKLIB
    // Doppler model (-lambda * D = range rate + c * drift): Doppler(corr) = Doppler(r) + drift * freq.
    // Table 5 of RINEX 4.02 prints a minus sign, which contradicts those conventions.
    std::map<int, Gnss_Synchro>::iterator observables_iter;

    for (observables_iter = observables_map.begin(); observables_iter != observables_map.end(); observables_iter++)
        {
            // all observables in the map are valid
            observables_iter->second.RX_time -= rx_clock_offset_s;
            // seconds of week
            if (observables_iter->second.RX_time < 0.0)
                {
                    observables_iter->second.RX_time += 604800.0;
                }
            else if (observables_iter->second.RX_time >= 604800.0)
                {
                    observables_iter->second.RX_time -= 604800.0;
                }
            observables_iter->second.Pseudorange_m -= rx_clock_offset_s * SPEED_OF_LIGHT_M_S;
            const double carrier_freq_hz = carrier_frequency_hz(observables_iter->second);
            if (carrier_freq_hz > 0.0)
                {
                    observables_iter->second.Carrier_phase_rads -= rx_clock_offset_s * carrier_freq_hz * TWO_PI;
                    observables_iter->second.Carrier_Doppler_hz += rx_clock_drift_s_s * carrier_freq_hz;
                }
        }
}


Gnss_Synchro rtklib_pvt_gs::interpolate_observable(const Gnss_Synchro& early,
    const Gnss_Synchro& late,
    double time_factor,
    double rx_time_s)
{
    Gnss_Synchro interpolated = early;
    interpolated.RX_time = rx_time_s;
    interpolated.Pseudorange_m += (late.Pseudorange_m - early.Pseudorange_m) * time_factor;
    interpolated.Carrier_Doppler_hz += (late.Carrier_Doppler_hz - early.Carrier_Doppler_hz) * time_factor;
    // interpolate the carrier phase in the late epoch's polarity frame: the
    // telemetry decoder adds pi to the reported phase while the PLL is locked
    // at 180 degrees, so when the resolution toggles between the two epochs
    // the raw phases differ by pi on top of the true motion (twin of
    // hybrid_observables_gs::interpolate_carrier_phase, kept local because
    // the PVT block does not link the observables block)
    double early_phase_rads = early.Carrier_phase_rads;
    const bool polarity_changed =
        early.Flag_PLL_180_deg_phase_locked != late.Flag_PLL_180_deg_phase_locked;
    if (polarity_changed)
        {
            early_phase_rads += late.Flag_PLL_180_deg_phase_locked ? (TWO_PI / 2.0) : -(TWO_PI / 2.0);
        }
    interpolated.Carrier_phase_rads = early_phase_rads +
                                      (late.Carrier_phase_rads - early_phase_rads) * time_factor;
    interpolated.Flag_PLL_180_deg_phase_locked = late.Flag_PLL_180_deg_phase_locked;
    // the half-cycle step lands on this output, and a slip on either endpoint
    // belongs to it too
    interpolated.Flag_cycle_slip = early.Flag_cycle_slip || late.Flag_cycle_slip;
    interpolated.Flag_half_cycle_slip = early.Flag_half_cycle_slip ||
                                        late.Flag_half_cycle_slip || polarity_changed;
    return interpolated;
}


std::map<int, Gnss_Synchro> rtklib_pvt_gs::interpolate_observables(const std::map<int, Gnss_Synchro>& observables_map_t0,
    const std::map<int, Gnss_Synchro>& observables_map_t1,
    double rx_time_s)
{
    std::map<int, Gnss_Synchro> interp_observables_map;
    // Linear interpolation: y(t) = y(t0) + (y(t1) - y(t0)) * (t - t0) / (t1 - t0)
    constexpr double GPS_WEEK_SECONDS = 604800.0;

    // time differences across the TOW rollover
    const double t0_s = observables_map_t0.cbegin()->second.RX_time;
    double interval_s = observables_map_t1.cbegin()->second.RX_time - t0_s;
    interval_s -= GPS_WEEK_SECONDS * std::round(interval_s / GPS_WEEK_SECONDS);
    double elapsed_s = rx_time_s - t0_s;
    elapsed_s -= GPS_WEEK_SECONDS * std::round(elapsed_s / GPS_WEEK_SECONDS);
    const double time_factor = interval_s != 0.0 ? elapsed_s / interval_s : 0.0;

    // The corrected measurements are interpolated between two independently
    // clock-corrected epochs. Interpolate their applied corrections as well.
    d_rinex_clock_offset_s = d_rx_clock_offset_t0_s +
                             (d_rx_clock_offset_t1_s - d_rx_clock_offset_t0_s) * time_factor;

    // RINEX 2.11 reports the receiver clock offset in nanoseconds, and asks to
    // round it to the nearest nanosecond before correcting the observables, so
    // that the uncorrected ones can be reconstructed (section 5.5). The
    // remainder, below 0.5 ns, is returned to the pseudoranges and the carrier
    // phases. The epoch is left as is: it is written with a 100 ns resolution.
    double clock_offset_remainder_s = 0.0;
    if (d_round_rx_clock_offset_to_ns && std::isfinite(d_rinex_clock_offset_s))
        {
            const double rounded_clock_offset_s = std::round(d_rinex_clock_offset_s * 1.0e9) / 1.0e9;
            clock_offset_remainder_s = d_rinex_clock_offset_s - rounded_clock_offset_s;
            d_rinex_clock_offset_s = rounded_clock_offset_s;
        }

    std::map<int, Gnss_Synchro>::const_iterator observables_iter;
    for (observables_iter = observables_map_t0.cbegin(); observables_iter != observables_map_t0.cend(); observables_iter++)
        {
            // 1. Check if the observable exist in t0 and t1
            // the map key is the channel ID (see work())
            try
                {
                    if (observables_map_t1.at(observables_iter->first).PRN == observables_iter->second.PRN)
                        {
                            Gnss_Synchro interpolated = interpolate_observable(observables_iter->second,
                                observables_map_t1.at(observables_iter->first),
                                time_factor, rx_time_s);
                            if (clock_offset_remainder_s != 0.0)
                                {
                                    // same frequency as in apply_rx_clock_offset()
                                    interpolated.Pseudorange_m += clock_offset_remainder_s * SPEED_OF_LIGHT_M_S;
                                    const double carrier_freq_hz = carrier_frequency_hz(interpolated);
                                    if (carrier_freq_hz > 0.0)
                                        {
                                            interpolated.Carrier_phase_rads += clock_offset_remainder_s * carrier_freq_hz * TWO_PI;
                                        }
                                }
                            // consume the slip flags latched from the epochs
                            // that streamed through t1 since the last output
                            auto& pending_slip = d_interp_pending_cycle_slip[observables_iter->first];
                            if (pending_slip)
                                {
                                    interpolated.Flag_cycle_slip = true;
                                    pending_slip = false;
                                }
                            auto& pending_half = d_interp_pending_half_cycle_slip[observables_iter->first];
                            if (pending_half)
                                {
                                    interpolated.Flag_half_cycle_slip = true;
                                    pending_half = false;
                                }
                            interp_observables_map.insert(std::pair<int, Gnss_Synchro>(observables_iter->first, interpolated));
                        }
                }
            catch (const std::out_of_range& oor)
                {
                    // observable does not exist in t1
                }
        }
    return interp_observables_map;
}


void rtklib_pvt_gs::initialize_and_apply_carrier_phase_offset()
{
    // we have a valid PVT. First check if we need to reset the initial carrier phase offsets to match their pseudoranges
    std::map<int, Gnss_Synchro>::iterator observables_iter;
    for (observables_iter = d_gnss_observables_map.begin(); observables_iter != d_gnss_observables_map.end(); observables_iter++)
        {
            // check if an initialization is required (new satellite or loss of lock)
            // it is set to false by the work function if the gnss_synchro is not valid
            if (d_channel_initialized.at(observables_iter->second.Channel_ID) == false)
                {
                    double wavelength_m = 1.0;
                    const double carrier_freq_hz = carrier_frequency_hz(observables_iter->second);
                    if (carrier_freq_hz > 0.0)
                        {
                            wavelength_m = SPEED_OF_LIGHT_M_S / carrier_freq_hz;
                        }
                    const double wrap_carrier_phase_rad = fmod(observables_iter->second.Carrier_phase_rads, TWO_PI);
                    d_initial_carrier_phase_offset_estimation_rads.at(observables_iter->second.Channel_ID) = TWO_PI * round(observables_iter->second.Pseudorange_m / wavelength_m) - observables_iter->second.Carrier_phase_rads + wrap_carrier_phase_rad;
                    d_channel_initialized.at(observables_iter->second.Channel_ID) = true;
                    DLOG(INFO) << "initialized carrier phase at channel " << observables_iter->second.Channel_ID;
                    if (d_rtcm_printer)
                        {
                            // The carrier phase now has a new integer-cycle offset
                            d_rtcm_printer->reset_lock_time(observables_iter->second);
                        }
                }
            // apply the carrier phase offset to this satellite
            observables_iter->second.Carrier_phase_rads = observables_iter->second.Carrier_phase_rads + d_initial_carrier_phase_offset_estimation_rads.at(observables_iter->second.Channel_ID);
        }
}


void rtklib_pvt_gs::update_HAS_corrections()
{
    this->d_internal_pvt_solver->update_has_corrections(this->d_gnss_observables_map);
    if (d_enable_rx_clock_correction == true)
        {
            this->d_user_pvt_solver->update_has_corrections(this->d_gnss_observables_map);
        }
}


void rtklib_pvt_gs::update_SSR_corrections()
{
    // deep-copy the snapshot only when the client's data changed
    const uint64_t snapshot_generation = d_ntrip_client->snapshot_generation();
    if (!d_fixed_base_snapshot || snapshot_generation != d_ntrip_snapshot_generation)
        {
            d_fixed_base_snapshot.reset(new Ntrip_Rtcm_Snapshot(d_ntrip_client->latest_snapshot()));
            d_ntrip_snapshot_generation = snapshot_generation;
        }
    this->d_internal_pvt_solver->update_ssr_corrections(this->d_gnss_observables_map, *d_fixed_base_snapshot);
    if (d_enable_rx_clock_correction == true)
        {
            this->d_user_pvt_solver->update_ssr_corrections(this->d_gnss_observables_map, *d_fixed_base_snapshot);
        }
}


void rtklib_pvt_gs::report_fixed_base_status()
{
    if (!d_ntrip_client || d_ntrip_ssr_corrections)
        {
            return;
        }
    const Rtklib_Fixed_Base_Status status = d_user_pvt_solver->get_fixed_base_status();
    const int status_value = static_cast<int>(status);
    if (status_value == d_last_fixed_base_status || status == Rtklib_Fixed_Base_Status::NOT_REQUESTED)
        {
            return;
        }
    d_last_fixed_base_status = status_value;

    switch (status)
        {
        case Rtklib_Fixed_Base_Status::APPLIED:
            LOG(INFO) << "NTRIP fixed-base observations applied: age="
                      << d_user_pvt_solver->get_fixed_base_age_s() << " s, common satellites="
                      << d_user_pvt_solver->get_fixed_base_common_satellites();
            break;
        case Rtklib_Fixed_Base_Status::SOLVER_FALLBACK:
            LOG(WARNING) << "NTRIP fixed-base data were available, but RTKLIB returned the configured single-point fallback";
            break;
        case Rtklib_Fixed_Base_Status::SOLVER_FAILURE:
            LOG(WARNING) << "NTRIP fixed-base data were available, but RTKLIB could not produce a position solution";
            break;
        case Rtklib_Fixed_Base_Status::MISSING_OBSERVATIONS:
            LOG(WARNING) << "NTRIP RTK waiting for a usable base observation epoch";
            break;
        case Rtklib_Fixed_Base_Status::MISSING_POSITION:
            LOG(WARNING) << "NTRIP RTK waiting for an RTCM 1005 or 1006 base position";
            break;
        case Rtklib_Fixed_Base_Status::STALE:
            LOG(WARNING) << "NTRIP base observations are stale: age="
                         << d_user_pvt_solver->get_fixed_base_age_s() << " s";
            break;
        case Rtklib_Fixed_Base_Status::INVALID_POSITION:
            LOG(WARNING) << "NTRIP base position is invalid";
            break;
        case Rtklib_Fixed_Base_Status::INSUFFICIENT_COMMON_SATELLITES:
            /* the count spans every RTK constellation; the threshold is the
               solver's, not this display layer's */
            LOG(WARNING) << "NTRIP RTK has fewer than " << Rtklib_Solver::NTRIP_MIN_COMMON_SATELLITES
                         << " common satellites: "
                         << d_user_pvt_solver->get_fixed_base_common_satellites();
            break;
        default:
            break;
        }
}


void rtklib_pvt_gs::report_solution_status()
{
    /* the solver already demotes broadcast-products PPP to SOLQ_SINGLE, so
       pvt_sol.stat is the effective status for every output */
    const int status = d_user_pvt_solver->pvt_sol.stat;
    if (status == d_last_solution_status)
        {
            return;
        }
    const int previous_status = d_last_solution_status;
    d_last_solution_status = status;
    /* announce only transitions involving a differential, SBAS or PPP state;
       plain single-point operation keeps the classic console output */
    if (solution_status_tag(previous_status, d_ppp_mode).empty() && solution_status_tag(status, d_ppp_mode).empty())
        {
            return;
        }
    /* in the PPP modes, SOLQ_FIX is a PPP solution with fixed ambiguities */
    const bool previous_ppp = previous_status == SOLQ_PPP || (d_ppp_mode && previous_status == SOLQ_FIX);
    std::ostringstream report;
    switch (status)
        {
        case SOLQ_FIX:
            if (d_ppp_mode)
                {
                    /* the PPP ambiguity resolution validates each ambiguity
                       on its own: there is no ratio to report */
                    report << "PPP ambiguities fixed";
                }
            else
                {
                    report << "RTK ambiguities fixed (AR ratio " << std::fixed << std::setprecision(1)
                           << d_user_pvt_solver->pvt_sol.ratio << ", threshold "
                           << d_user_pvt_solver->pvt_sol.thres << ")";
                }
            break;
        case SOLQ_FLOAT:
            if (previous_status == SOLQ_FIX)
                {
                    report << "RTK fix lost: float solution (AR ratio " << std::fixed
                           << std::setprecision(1) << d_user_pvt_solver->pvt_sol.ratio << ")";
                }
            else
                {
                    report << "RTK float solution";
                }
            break;
        case SOLQ_DGPS:
            report << "RTK degraded to code differential (DGNSS)";
            break;
        case SOLQ_SBAS:
            report << "SBAS-corrected solution";
            break;
        case SOLQ_PPP:
            if (previous_status == SOLQ_FIX)
                {
                    report << "PPP fix lost: float solution";
                }
            else
                {
                    report << "PPP solution";
                }
            break;
        default:
            /* fell back to single-point (or lost the solution) from a labeled state */
            if (previous_status == SOLQ_SBAS)
                {
                    report << "SBAS corrections lost: single-point solution";
                }
            else if (previous_ppp)
                {
                    report << "PPP lost: single-point solution";
                }
            else
                {
                    report << "RTK lost: single-point solution";
                }
            break;
        }
    const std::string& color = solution_status_tag(status, d_ppp_mode).empty() ? TEXT_BOLD_YELLOW : solution_status_color(status);
    std::cout << color << report.str() << TEXT_RESET << std::endl;
    LOG(INFO) << "Solution status change: " << report.str();
}


void rtklib_pvt_gs::report_solution_outage()
{
    /* a failed solve from a labeled state must be announced and must clear
       d_last_solution_status: otherwise an outage that recovers into the same
       status (e.g. FIXED -> outage -> FIXED) would print nothing at all */
    const int previous_status = d_last_solution_status;
    if (previous_status == SOLQ_NONE)
        {
            return;
        }
    d_last_solution_status = SOLQ_NONE;
    if (solution_status_tag(previous_status, d_ppp_mode).empty())
        {
            return; /* plain single-point operation keeps the classic output */
        }
    std::ostringstream report;
    if (previous_status == SOLQ_SBAS)
        {
            report << "SBAS corrections lost: no PVT solution";
        }
    else if (previous_status == SOLQ_PPP || (d_ppp_mode && previous_status == SOLQ_FIX))
        {
            report << "PPP lost: no PVT solution";
        }
    else
        {
            report << "RTK lost: no PVT solution";
        }
    std::cout << TEXT_BOLD_YELLOW << report.str() << TEXT_RESET << std::endl;
    LOG(INFO) << "Solution status change: " << report.str();
}


void rtklib_pvt_gs::try_coarse_time_fix(const Gnss_Synchro** in, int32_t epoch)
{
    std::vector<Coarse_Time_Measurement> measurements;
    uint64_t newest_sample = 0;
    for (uint32_t i = 0; i < d_nchannels; i++)
        {
            const Gnss_Synchro& obs = in[i][epoch];
            // what a channel reports when it loses the lock is not a code epoch
            if (obs.Flag_valid_symbol_output && obs.System == 'G' && obs.Signal[0] == '1' && obs.Signal[1] == 'C' && obs.PRN != 0 && obs.fs > 0)
                {
                    Coarse_Time_Measurement meas;
                    meas.prn = obs.PRN;
                    meas.fs = obs.fs;
                    meas.tracking_sample_counter = obs.Tracking_sample_counter;
                    meas.code_phase_samples = obs.Code_phase_samples;
                    meas.carrier_doppler_hz = obs.Carrier_Doppler_hz;
                    meas.cn0_db_hz = obs.CN0_dB_hz;
                    measurements.push_back(meas);
                    newest_sample = std::max(newest_sample, obs.Tracking_sample_counter);
                }
        }
    // every epoch until there is a fix, and once per second afterwards
    if (measurements.empty() || newest_sample < d_coarse_time_next_sample)
        {
            return;
        }

    const Coarse_Time_Solution solution = coarse_time_fix(measurements, d_internal_pvt_solver->gps_ephemeris_map,
        d_internal_pvt_solver->gps_iono, d_coarse_time_reference, d_coarse_time_conf);
    if (!solution.valid)
        {
            // each reason is reported once. Too few satellites is the normal
            // state until enough channels are synchronized to their data bits
            const uint32_t outcome = 1U << static_cast<uint32_t>(solution.status);
            const bool expected = solution.status == Coarse_Time_Status::Few_Satellites && measurements.size() < 6;
            if ((d_coarse_time_reported & outcome) == 0U && !expected)
                {
                    d_coarse_time_reported |= outcome;
                    std::ostringstream ss;
                    ss << "[coarse-time] no position fix: " << solution.reason;
                    if (solution.status == Coarse_Time_Status::Few_Satellites)
                        {
                            ss << ". Only " << solution.prn.size() << " of the " << measurements.size()
                               << " satellites synchronized to their data bits are above the elevation mask with a valid ephemeris and enough C/N0";
                        }
                    else if (solution.status == Coarse_Time_Status::No_Reference)
                        {
                            ss << ". Set GNSS-SDR.AGNSS_ref_location, or use an assistance server that gives a reference position";
                        }
                    else if (solution.status == Coarse_Time_Status::Time_Out_Of_Range)
                        {
                            ss << ". For a recording, set GNSS-SDR.AGNSS_ref_utc_time to the time of its first sample";
                        }
                    else if (solution.status == Coarse_Time_Status::Large_Residuals)
                        {
                            ss << " (";
                            for (size_t k = 0; k < solution.prn.size(); k++)
                                {
                                    ss << (k == 0 ? "G" : ", G") << solution.prn[k] << ": " << solution.residual_m[k] << " m";
                                }
                            ss << ")";
                        }
                    LOG(INFO) << ss.str();
                }
            return;
        }

    const bool is_first = !d_coarse_time_fix.valid;
    d_coarse_time_fix = solution;
    d_coarse_time_next_sample = solution.sample_counter + static_cast<uint64_t>(measurements.front().fs);

    const gtime_t utc = gpst2utc(solution.gps_time);
    const boost::posix_time::ptime utc_time = boost::posix_time::from_time_t(utc.time) + boost::posix_time::microseconds(static_cast<int64_t>(utc.sec * 1.0e6));
    std::ostringstream ss;
    ss << (is_first ? "First coarse-time position fix at " : "[coarse-time] position fix at ");
    if (d_show_local_time_zone)
        {
            ss << utc_time + d_utc_diff_time << d_local_time_str;
        }
    else
        {
            ss << utc_time << " UTC";
        }
    ss << " is Lat = " << solution.lat_deg
       << " [deg], Long = " << solution.lon_deg
       << " [deg], Height = " << solution.height_m
       << " [m], with " << solution.prn.size() << " satellites"
       << (solution.verified ? "" : " (unverified)");
    if (is_first)
        {
            std::cout << ss.str() << std::endl;
            const std::chrono::duration<double> elapsed_seconds = std::chrono::system_clock::now() - d_start;
            ss << "\nTime to first coarse-time fix: " << elapsed_seconds.count() << " [s] (wall clock)\n"
               << "Time to first coarse-time fix: " << static_cast<double>(solution.sample_counter) / static_cast<double>(measurements.front().fs) << " [s] (processing time)\n"
               << "[coarse-time]";
        }
    else
        {
            ss << ",";
        }
    ss << " a priori time corrected by " << solution.time_error_s
       << " s, residuals of " << solution.residual_rms_m
       << " m RMS, PDOP = " << solution.pdop << ", satellites:";
    for (const auto prn : solution.prn)
        {
            ss << " G" << prn;
        }
    LOG(INFO) << ss.str();
}


std::string rtklib_pvt_gs::compare_with_coarse_time_fix() const
{
    if (!d_coarse_time_fix.valid || d_gnss_observables_map.empty())
        {
            return {};
        }
    const Gnss_Synchro& obs = d_gnss_observables_map.cbegin()->second;
    if (obs.fs <= 0)
        {
            return {};
        }
    const auto fs = static_cast<double>(obs.fs);
    // The sample of this epoch is that of the tracking data of a channel plus
    // what its time of week advanced since
    const double tow_advance_s = std::remainder(obs.interp_TOW_ms - static_cast<double>(obs.TOW_at_current_symbol_ms), 604800000.0) / 1000.0;
    const double epoch_sample = static_cast<double>(obs.Tracking_sample_counter) + obs.Code_phase_samples + tow_advance_s * fs;
    const double elapsed_s = (epoch_sample - static_cast<double>(d_coarse_time_fix.sample_counter)) / fs;
    const double time_difference_s = timediff(d_coarse_time_fix.gps_time, timeadd(d_user_pvt_solver->pvt_sol.time, -elapsed_s));

    const std::array<double, 3> position = d_user_pvt_solver->get_rx_pos();
    const double llh[3] = {d_user_pvt_solver->get_latitude() * D2R, d_user_pvt_solver->get_longitude() * D2R, 0.0};
    const double difference[3] = {d_coarse_time_fix.ecef_m[0] - position[0], d_coarse_time_fix.ecef_m[1] - position[1], d_coarse_time_fix.ecef_m[2] - position[2]};
    double enu[3];
    ecef2enu(llh, difference, enu);

    std::ostringstream ss;
    ss << "[coarse-time] the last coarse-time fix, " << std::abs(elapsed_s) << (elapsed_s < 0.0 ? " s later" : " s earlier")
       << ", was " << std::hypot(enu[0], enu[1]) << " m away horizontally and " << enu[2]
       << " m vertically, and its time was off by " << time_difference_s * 1000.0 << " ms";
    return ss.str();
}


void rtklib_pvt_gs::apply_deterministic_telemetry(uint64_t epoch_sample)
{
    // Due messages in stamp order, then channel order. The messages of a
    // channel keep the order in which its decoder sent them.
    const auto due_end = std::stable_partition(d_det_telemetry.begin(), d_det_telemetry.end(),
        [epoch_sample](const StampedTelemetry& m) { return m.stamp <= epoch_sample; });
    if (due_end == d_det_telemetry.begin())
        {
            return;
        }
    std::vector<StampedTelemetry> due(std::make_move_iterator(d_det_telemetry.begin()), std::make_move_iterator(due_end));
    d_det_telemetry.erase(d_det_telemetry.begin(), due_end);
    std::stable_sort(due.begin(), due.end(), [](const StampedTelemetry& a, const StampedTelemetry& b) {
        return a.stamp != b.stamp ? a.stamp < b.stamp : a.channel < b.channel;
    });
    for (const auto& m : due)
        {
            msg_handler_telemetry(m.msg);
        }
}


pmt::pmt_t rtklib_pvt_gs::stamp_observables_message(const pmt::pmt_t& msg) const
{
    if (!d_deterministic || d_det_epoch_sample == NO_SAMPLE_STAMP)
        {
            return msg;
        }
    // The observables block applies it at a fixed delay after this epoch
    return pmt::cons(pmt::from_uint64(d_det_epoch_sample), msg);
}


int rtklib_pvt_gs::work(int noutput_items, gr_vector_const_void_star& input_items,
    gr_vector_void_star& output_items __attribute__((unused)))
{
    if (d_deterministic)
        {
            // GNU Radio dispatches messages only between calls: take the
            // navigation messages queued since then, which may be due at
            // the epochs of this call
            const pmt::pmt_t port = pmt::mp("telemetry");
            pmt::pmt_t msg;
            while ((msg = delete_head_nowait(port)))
                {
                    msg_handler_telemetry(msg);
                }
        }
    apply_pending_navigation_clear();
    bool latest_pvt_updated = false;
    // *************** time tags ****************
    if (d_enable_rx_clock_correction == false)  // todo: currently only works if clock correction is disabled
        {
            std::vector<gr::tag_t> tags_vec;
            // time tag from obs to pvt is always propagated in channel 0
            this->get_tags_in_range(tags_vec, 0, this->nitems_read(0), this->nitems_read(0) + noutput_items, pmt::mp("timetag"));
            for (const auto& it : tags_vec)
                {
                    try
                        {
                            if (pmt::any_ref(it.value).type().hash_code() == typeid(const std::shared_ptr<GnssTime>).hash_code())
                                {
                                    const auto timetag = wht::any_cast<const std::shared_ptr<GnssTime>>(pmt::any_ref(it.value));
                                    // std::cout << "PVT timetag: " << timetag->rx_time << '\n';
                                    d_TimeChannelTagTimestamps.push(*timetag);
                                }
                            else
                                {
                                    std::cout << "hash code not match\n";
                                }
                        }
                    catch (const wht::bad_any_cast& e)
                        {
                            std::cout << "msg Bad any_cast: " << e.what();
                        }
                }
        }
    // ************ end time tags **************

    std::vector<gr::tag_t> sensor_tags;
    this->get_tags_in_range(sensor_tags, 0, this->nitems_read(0), this->nitems_read(0) + noutput_items, d_sensor_data_aggregator->SENSOR_DATA_TAG);
    d_sensor_data_aggregator->update(sensor_tags);

    // Sample stamps of the epochs, set by the observables block
    std::vector<uint64_t> epoch_samples;
    if (d_deterministic)
        {
            epoch_samples.assign(noutput_items, NO_SAMPLE_STAMP);
            std::vector<gr::tag_t> epoch_tags;
            this->get_tags_in_range(epoch_tags, 0, this->nitems_read(0), this->nitems_read(0) + noutput_items, pmt::mp("deterministic_epoch"));
            for (const auto& tag : epoch_tags)
                {
                    epoch_samples[tag.offset - this->nitems_read(0)] = pmt::to_uint64(tag.value);
                }
        }

    for (int32_t epoch = 0; epoch < noutput_items; epoch++)
        {
            bool flag_display_pvt = false;
            bool flag_compute_pvt_output = false;
            bool flag_write_RTCM_1019_output = false;
            bool flag_write_RTCM_1020_output = false;
            bool flag_write_RTCM_1045_output = false;
            bool flag_write_RTCM_1046_output = false;
            bool flag_write_RTCM_MSM_output = false;
            bool flag_write_RINEX_obs_output = false;
            d_local_counter_ms += static_cast<uint64_t>(d_observable_interval_ms);

            if (d_deterministic)
                {
                    d_det_epoch_sample = epoch_samples[epoch];
                    if (d_det_epoch_sample != NO_SAMPLE_STAMP)
                        {
                            apply_deterministic_telemetry(d_det_epoch_sample);
                        }
                }

            d_gnss_observables_map.clear();
            const auto** in = reinterpret_cast<const Gnss_Synchro**>(&input_items[0]);  // Get the input buffer pointer
            // ############ 1. READ PSEUDORANGES ####
            for (uint32_t i = 0; i < d_nchannels; i++)
                {
                    Gnss_Synchro gnss_synchro = in[i][epoch];
                    if (gnss_synchro.System == 'J')
                        {
                            // QZSS L1 C/B is broadcast with a dedicated PRN (203-206), but the
                            // transmitting satellite is identified by the PRN of its nominal PNT
                            // signals (RINEX 4.00, Table 6: QZSS PRN to RINEX Satellite Identifier).
                            // The flag keeps the measurement apart from L1 C/A (RINEX code 1E)
                            const uint32_t nominal_prn = qzss_l1cb_prn_to_nominal_prn(gnss_synchro.PRN);
                            gnss_synchro.Flag_qzss_l1cb = nominal_prn != gnss_synchro.PRN;
                            gnss_synchro.PRN = nominal_prn;
                        }
                    if (gnss_synchro.Flag_valid_pseudorange)
                        {
                            const auto tmp_eph_iter_gps = d_internal_pvt_solver->gps_ephemeris_map.find(gnss_synchro.PRN);
                            const auto tmp_eph_iter_gal = d_internal_pvt_solver->galileo_ephemeris_map.find(gnss_synchro.PRN);
                            const auto tmp_eph_iter_cnav = d_internal_pvt_solver->gps_cnav_ephemeris_map.find(gnss_synchro.PRN);
                            const auto tmp_eph_iter_cnav2 = d_internal_pvt_solver->gps_cnav2_ephemeris_map.find(gnss_synchro.PRN);
                            const auto tmp_eph_iter_glo_gnav = d_internal_pvt_solver->glonass_gnav_ephemeris_map.find(gnss_synchro.PRN);
                            const auto tmp_eph_iter_bds_dnav = d_internal_pvt_solver->beidou_dnav_ephemeris_map.find(gnss_synchro.PRN);
                            const auto tmp_eph_iter_bds_cnav1 = d_internal_pvt_solver->beidou_cnav1_ephemeris_map.find(gnss_synchro.PRN);
                            const auto tmp_eph_iter_bds_cnav2 = d_internal_pvt_solver->beidou_cnav2_ephemeris_map.find(gnss_synchro.PRN);

                            bool store_valid_observable = false;

                            if (!d_osnma_strict && tmp_eph_iter_gps != d_internal_pvt_solver->gps_ephemeris_map.cend())
                                {
                                    const uint32_t prn_aux = tmp_eph_iter_gps->second.PRN;
                                    if ((prn_aux == gnss_synchro.PRN) &&
                                        ((std::string(gnss_synchro.Signal, 2) == std::string("1C")) || (std::string(gnss_synchro.Signal, 2) == std::string("J1"))) &&
                                        (d_use_unhealthy_sats || (tmp_eph_iter_gps->second.SV_health == 0)))
                                        {
                                            store_valid_observable = true;
                                        }
                                }
                            Galileo_Ephemeris selected_galileo_ephemeris;
                            bool selected_from_reduced_ced = false;
                            const std::string galileo_signal(gnss_synchro.Signal, 2);
                            const auto galileo_observation_tow = static_cast<uint32_t>(gnss_synchro.interp_TOW_ms / 1000.0);
                            if (d_internal_pvt_solver->select_galileo_ephemeris(gnss_synchro.PRN,
                                    galileo_signal, galileo_observation_tow,
                                    selected_galileo_ephemeris, selected_from_reduced_ced))
                                {
                                    bool signal_is_healthy = false;
                                    bool signal_health_available = false;
                                    if (selected_from_reduced_ced)
                                        {
                                            signal_health_available = galileo_signal == "1B" || galileo_signal == "7X";
                                            signal_is_healthy =
                                                (galileo_signal == "1B" && !selected_galileo_ephemeris.E1B_DVS && selected_galileo_ephemeris.E1B_HS == 0) ||
                                                (galileo_signal == "7X" && !selected_galileo_ephemeris.E5b_DVS && selected_galileo_ephemeris.E5b_HS == 0);
                                        }
                                    else
                                        {
                                            signal_health_available = d_internal_pvt_solver->get_galileo_signal_health(
                                                gnss_synchro.PRN, galileo_signal, galileo_observation_tow, signal_is_healthy);
                                        }
                                    signal_is_healthy = d_use_unhealthy_sats || (signal_health_available && signal_is_healthy);
                                    if (signal_is_healthy && !selected_from_reduced_ced && d_osnma_strict &&
                                        selected_galileo_ephemeris.nav_message_type == Galileo_Nav_Message_Type::INAV)
                                        {
                                            // Pick up only recently authenticated full-precision navigation data.
                                            const auto eph_gst = osnma::galileo_gst_seconds(osnma::galileo_week_to_uint(selected_galileo_ephemeris.WN),
                                                osnma::galileo_tow_to_uint(selected_galileo_ephemeris.tow));
                                            auto auth_nav_data_list = d_auth_nav_data_map.find(selected_galileo_ephemeris.PRN);
                                            if (auth_nav_data_list != d_auth_nav_data_map.cend())
                                                {
                                                    for (auto auth_it = auth_nav_data_list->second.begin(); auth_it != auth_nav_data_list->second.end();)
                                                        {
                                                            if (osnma::auth_gst_is_stale(auth_it->second, eph_gst))
                                                                {
                                                                    auth_it = auth_nav_data_list->second.erase(auth_it);
                                                                }
                                                            else
                                                                {
                                                                    ++auth_it;
                                                                }
                                                        }

                                                    if (is_verified_by_osnma(selected_galileo_ephemeris))
                                                        {
                                                            store_valid_observable = true;
                                                        }

                                                    if (auth_nav_data_list->second.empty())
                                                        {
                                                            d_auth_nav_data_map.erase(auth_nav_data_list);
                                                        }
                                                }
                                        }
                                    else if (signal_is_healthy && !d_osnma_strict)
                                        {
                                            store_valid_observable = true;
                                        }
                                }
                            else if (!d_osnma_strict &&
                                     d_internal_pvt_solver->is_galileo_observable_valid_outside_pvt(gnss_synchro.PRN,
                                         galileo_signal, galileo_observation_tow))
                                {
                                    // The solver ignores the E5 signal of the navigation service not
                                    // selected for PVT, but its observables belong in RINEX and RTCM.
                                    store_valid_observable = true;
                                }
                            if (!d_osnma_strict && tmp_eph_iter_cnav != d_internal_pvt_solver->gps_cnav_ephemeris_map.cend())
                                {
                                    const uint32_t prn_aux = tmp_eph_iter_cnav->second.PRN;
                                    if ((prn_aux == gnss_synchro.PRN) && (((std::string(gnss_synchro.Signal, 2) == std::string("2S")) || (std::string(gnss_synchro.Signal, 2) == std::string("L5")) || (std::string(gnss_synchro.Signal, 2) == std::string("J5")))))
                                        {
                                            store_valid_observable = true;
                                        }
                                }
                            if (!d_osnma_strict && tmp_eph_iter_cnav2 != d_internal_pvt_solver->gps_cnav2_ephemeris_map.cend())
                                {
                                    const uint32_t prn_aux = tmp_eph_iter_cnav2->second.PRN;
                                    if ((prn_aux == gnss_synchro.PRN) && (std::string(gnss_synchro.Signal, 2) == std::string("1S")) &&
                                        (d_use_unhealthy_sats || (tmp_eph_iter_cnav2->second.l1c_health == 0)))
                                        {
                                            store_valid_observable = true;
                                        }
                                }
                            if (!d_osnma_strict && tmp_eph_iter_glo_gnav != d_internal_pvt_solver->glonass_gnav_ephemeris_map.cend())
                                {
                                    const uint32_t prn_aux = tmp_eph_iter_glo_gnav->second.PRN;
                                    if ((prn_aux == gnss_synchro.PRN) && ((std::string(gnss_synchro.Signal, 2) == std::string("1G")) || (std::string(gnss_synchro.Signal, 2) == std::string("2G"))))
                                        {
                                            store_valid_observable = true;
                                        }
                                }
                            if (!d_osnma_strict && tmp_eph_iter_bds_dnav != d_internal_pvt_solver->beidou_dnav_ephemeris_map.cend())
                                {
                                    const uint32_t prn_aux = tmp_eph_iter_bds_dnav->second.PRN;
                                    if ((prn_aux == gnss_synchro.PRN) && (((std::string(gnss_synchro.Signal, 2) == std::string("B1")) || (std::string(gnss_synchro.Signal, 2) == std::string("B3"))) && (d_use_unhealthy_sats || (tmp_eph_iter_bds_dnav->second.SV_health == 0))))
                                        {
                                            store_valid_observable = true;
                                        }
                                }
                            if (!d_osnma_strict && tmp_eph_iter_bds_cnav1 != d_internal_pvt_solver->beidou_cnav1_ephemeris_map.cend())
                                {
                                    const uint32_t prn_aux = tmp_eph_iter_bds_cnav1->second.PRN;
                                    const std::string sig(gnss_synchro.Signal, 2);
                                    if (prn_aux == gnss_synchro.PRN && sig == "1D")
                                        {
                                            store_valid_observable = true;
                                        }
                                }
                            if (!d_osnma_strict && tmp_eph_iter_bds_cnav2 != d_internal_pvt_solver->beidou_cnav2_ephemeris_map.cend())
                                {
                                    const auto& cnav2 = tmp_eph_iter_bds_cnav2->second;
                                    const std::string sig(gnss_synchro.Signal, 2);
                                    if (cnav2.PRN == gnss_synchro.PRN && sig == "5D" &&
                                        cnav2.sat_type != 1 && cnav2.hs == 0)
                                        {
                                            store_valid_observable = true;
                                        }
                                }
                            if (std::string(gnss_synchro.Signal, 2) == std::string("E6"))
                                {
                                    if (d_osnma_strict)
                                        {
                                            // TODO
                                        }
                                    else
                                        {
                                            store_valid_observable = true;
                                        }
                                }

                            if (store_valid_observable)
                                {
                                    if (gnss_synchro.observation_code()[0] == '\0' && !d_unknown_component_reported[i])
                                        {
                                            // RINEX and RTCM cannot label this measurement, and RTKLIB gets CODE_NONE
                                            d_unknown_component_reported[i] = true;
                                            LOG(WARNING) << "Channel " << i << ": the tracking block does not report whether the "
                                                         << gnss_synchro.System << " " << std::string(gnss_synchro.Signal, 2)
                                                         << " measurements come from the data or the pilot component. "
                                                         << "They are left out of the PVT solution and of the RINEX and RTCM outputs.";
                                        }
                                    // store valid observables in a map.
                                    d_gnss_observables_map.insert(std::pair<int, Gnss_Synchro>(i, gnss_synchro));
                                }

                            if (d_rtcm_enabled)
                                {
                                    try
                                        {
                                            // Keep track of locking time. The ephemeris maps are keyed by
                                            // PRN only, so gate on the observable's system to avoid
                                            // cross-constellation PRN collisions (e.g., a BeiDou C19
                                            // observable touching the GPS G19 lock-time slot).
                                            switch (gnss_synchro.System)
                                                {
                                                case 'G':
                                                    if (tmp_eph_iter_gps != d_internal_pvt_solver->gps_ephemeris_map.cend())
                                                        {
                                                            d_rtcm_printer->lock_time(tmp_eph_iter_gps->second, gnss_synchro.RX_time, gnss_synchro);
                                                        }
                                                    if (tmp_eph_iter_cnav != d_internal_pvt_solver->gps_cnav_ephemeris_map.cend())
                                                        {
                                                            d_rtcm_printer->lock_time(tmp_eph_iter_cnav->second, gnss_synchro.RX_time, gnss_synchro);
                                                        }
                                                    break;
                                                case 'E':
                                                    if (tmp_eph_iter_gal != d_internal_pvt_solver->galileo_ephemeris_map.cend())
                                                        {
                                                            d_rtcm_printer->lock_time(tmp_eph_iter_gal->second, gnss_synchro.RX_time, gnss_synchro);
                                                        }
                                                    break;
                                                case 'R':
                                                    if (tmp_eph_iter_glo_gnav != d_internal_pvt_solver->glonass_gnav_ephemeris_map.cend())
                                                        {
                                                            d_rtcm_printer->lock_time(tmp_eph_iter_glo_gnav->second, gnss_synchro.RX_time, gnss_synchro);
                                                        }
                                                    break;
                                                default:
                                                    break;
                                                }
                                        }
                                    catch (const boost::exception& ex)
                                        {
                                            std::cout << "RTCM boost exception: " << boost::diagnostic_information(ex) << '\n';
                                            LOG(ERROR) << "RTCM boost exception: " << boost::diagnostic_information(ex);
                                        }
                                    catch (const std::exception& ex)
                                        {
                                            std::cout << "RTCM std exception: " << ex.what() << '\n';
                                            LOG(ERROR) << "RTCM std exception: " << ex.what();
                                        }
                                }
                        }
                    else
                        {
                            d_channel_initialized.at(i) = false;  // the current channel is not reporting valid observable
                        }
                }

            // ############ 2. APPLY HAS CORRECTIONS IF AVAILABLE ####
            if (d_coarse_time_navigation && d_first_fix)
                {
                    try_coarse_time_fix(in, epoch);
                }

            if (d_use_has_corrections && !d_gnss_observables_map.empty())
                {
                    this->update_HAS_corrections();
                }
            // SSR corrections of an NTRIP stream, in place of the Galileo HAS ones
            if (d_ntrip_ssr_corrections && d_ntrip_client && !d_gnss_observables_map.empty())
                {
                    this->update_SSR_corrections();
                }

            // ############ 2 COMPUTE THE PVT ################################
            bool flag_pvt_valid = false;
            if (d_gnss_observables_map.empty() == false)
                {
                    // LOG(INFO) << "diff raw obs time: " << d_gnss_observables_map.cbegin()->second.RX_time * 1000.0 - old_time_debug;
                    // old_time_debug = d_gnss_observables_map.cbegin()->second.RX_time * 1000.0;
                    uint32_t current_RX_time_ms = 0;
                    // If the Rx clock correction is disabled, d_internal_pvt_solver and d_user_pvt_solver
                    // are the same object and this is its only get_PVT call, executed at the observables
                    // rate; restrict dumping to epochs aligned with the configured output rate
                    bool dump_this_epoch = false;
                    if (d_enable_rx_clock_correction == false)
                        {
                            const auto rx_time_ms = static_cast<uint32_t>(std::llround(d_gnss_observables_map.cbegin()->second.RX_time * 1000.0));
                            dump_this_epoch = (rx_time_ms % d_output_rate_ms == 0);
                        }
                    // #### solve PVT and store the corrected observable set
                    latest_pvt_updated = latest_pvt_updated || !d_enable_rx_clock_correction;
                    if (d_internal_pvt_solver->get_PVT(d_gnss_observables_map, d_observable_interval_ms / 1000.0, *d_sensor_data_aggregator, dump_this_epoch))
                        {
                            d_pvt_errors_counter = 0;  // Reset consecutive PVT error counter
                            d_pvt_solver_errors_counter = 0;
                            const double Rx_clock_offset_s = d_internal_pvt_solver->get_time_offset_s();
                            if (d_ntrip_client)
                                {
                                    d_ntrip_client->update_rover_position(d_internal_pvt_solver->get_rx_pos(), d_internal_pvt_solver->pvt_sol.time);
                                }

                            // **************** time tags ****************
                            if (d_enable_rx_clock_correction == false)  // todo: currently only works if clock correction is disabled (computed clock offset is applied here)
                                {
                                    // ************ Source TimeTag comparison with GNSS computed TOW *************

                                    if (!d_TimeChannelTagTimestamps.empty())
                                        {
                                            double delta_rxtime_to_tag_ms;
                                            GnssTime current_tag;
                                            // 1. Find the nearest timetag to the current rx_time (it is relative to the receiver's start operation)
                                            do
                                                {
                                                    current_tag = d_TimeChannelTagTimestamps.front();
                                                    delta_rxtime_to_tag_ms = d_rx_time * 1000.0 - current_tag.rx_time;
                                                    d_TimeChannelTagTimestamps.pop();
                                                }
                                            while (fabs(delta_rxtime_to_tag_ms) >= 100 && !d_TimeChannelTagTimestamps.empty());

                                            // 2. If both timestamps (relative to the receiver's start) are closer than 100 ms (the granularituy of the PVT)
                                            if (fabs(delta_rxtime_to_tag_ms) <= 100)  // [ms]
                                                {
                                                    std::cout << "GNSS-SDR RX TIME: " << d_rx_time << " TAG RX TIME: " << current_tag.rx_time / 1000.0 << " [s]\n";
                                                    if (d_log_timetag == true)
                                                        {
                                                            double current_corrected_RX_clock_ns = (d_rx_time - Rx_clock_offset_s) * 1e9;
                                                            double TAG_time_ns = (static_cast<double>(current_tag.tow_ms) + current_tag.tow_ms_fraction + delta_rxtime_to_tag_ms) * 1e6;
                                                            log_source_timetag_info(current_corrected_RX_clock_ns, TAG_time_ns);
                                                            double tow_error_ns = current_corrected_RX_clock_ns - TAG_time_ns;
                                                            std::cout << "[Time ch] RX TimeTag Week: " << current_tag.week
                                                                      << ", TOW: " << current_tag.tow_ms
                                                                      << " [ms], TOW fraction: " << current_tag.tow_ms_fraction
                                                                      << " [ms], GNSS-SDR OBS CORRECTED TOW - EXTERNAL TIMETAG TOW: " << tow_error_ns << " [ns] \n";
                                                        }
                                                }
                                        }
                                }
                            // **********************************************

                            if (fabs(Rx_clock_offset_s) * 1000.0 > d_max_obs_block_rx_clock_offset_ms)
                                {
                                    // check if the message was just sent to not duplicate it while it is being applied
                                    if ((d_local_counter_ms - d_timestamp_rx_clock_offset_correction_msg_ms) > 1000)
                                        {
                                            this->message_port_pub(pmt::mp("pvt_to_observables"), stamp_observables_message(pmt::make_any(Rx_clock_offset_s)));
                                            d_timestamp_rx_clock_offset_correction_msg_ms = d_local_counter_ms;
                                            LOG(INFO) << "PVT: Sent clock offset correction to observables: " << Rx_clock_offset_s << "[s]";
                                        }
                                }
                            else
                                {
                                    if (d_enable_rx_clock_correction == true)
                                        {
                                            d_gnss_observables_map_t0 = d_gnss_observables_map_t1;
                                            d_rx_clock_offset_t0_s = d_rx_clock_offset_t1_s;
                                            // NaN (blank RINEX field) when the offset has no clock
                                            // reference; it propagates through the interpolation
                                            d_rx_clock_offset_t1_s = d_internal_pvt_solver->time_offset_referenced() ? Rx_clock_offset_s : std::numeric_limits<double>::quiet_NaN();
                                            apply_rx_clock_offset(d_gnss_observables_map, Rx_clock_offset_s,
                                                d_internal_pvt_solver->get_clock_drift_ppm() * 1e-6);
                                            d_gnss_observables_map_t1 = d_gnss_observables_map;
                                            // latch the slip flags of every epoch entering t1: with
                                            // output_rate_ms > observable_interval_ms most epochs are
                                            // never sampled by interpolate_observables, and a flag
                                            // riding one of them would otherwise vanish
                                            for (const auto& observable : d_gnss_observables_map_t1)
                                                {
                                                    if (observable.second.Flag_cycle_slip)
                                                        {
                                                            d_interp_pending_cycle_slip[observable.first] = true;
                                                        }
                                                    if (observable.second.Flag_half_cycle_slip)
                                                        {
                                                            d_interp_pending_half_cycle_slip[observable.first] = true;
                                                        }
                                                }

                                            // ### select the rx_time and interpolate observables at that time
                                            if (!d_gnss_observables_map_t0.empty() && !d_gnss_observables_map_t1.empty())
                                                {
                                                    const auto t0_int_ms = static_cast<uint32_t>(std::llround(d_gnss_observables_map_t0.cbegin()->second.RX_time * 1000.0));
                                                    const uint32_t adjust_next_obs_interval_ms = d_observable_interval_ms - t0_int_ms % d_observable_interval_ms;
                                                    current_RX_time_ms = (t0_int_ms + adjust_next_obs_interval_ms) % 604800000U;

                                                    if (current_RX_time_ms % d_output_rate_ms == 0)
                                                        {
                                                            d_rx_time = static_cast<double>(current_RX_time_ms) / 1000.0;
                                                            // std::cout << " obs time t0: " << d_gnss_observables_map_t0.cbegin()->second.RX_time
                                                            //           << " t1: " << d_gnss_observables_map_t1.cbegin()->second.RX_time
                                                            //           << " interp time: " << d_rx_time << '\n';
                                                            d_gnss_observables_map = interpolate_observables(d_gnss_observables_map_t0,
                                                                d_gnss_observables_map_t1,
                                                                d_rx_time);
                                                            flag_compute_pvt_output = true;
                                                            // d_rx_time = current_RX_time;
                                                            // std::cout.precision(17);
                                                            // std::cout << "current_RX_time: " << current_RX_time << " map time: " << d_gnss_observables_map.begin()->second.RX_time << '\n';
                                                        }
                                                }
                                        }
                                    else
                                        {
                                            d_rinex_clock_offset_s = d_internal_pvt_solver->time_offset_referenced() ? Rx_clock_offset_s : std::numeric_limits<double>::quiet_NaN();
                                            d_rx_time = d_gnss_observables_map.begin()->second.RX_time;
                                            current_RX_time_ms = static_cast<uint32_t>(std::llround(d_rx_time * 1000.0));
                                            if (current_RX_time_ms % d_output_rate_ms == 0)
                                                {
                                                    flag_compute_pvt_output = true;
                                                    // std::cout.precision(17);
                                                    // std::cout << "current_RX_time: " << current_RX_time_ms << " map time: " << d_gnss_observables_map.begin()->second.RX_time << '\n';
                                                }
                                            flag_pvt_valid = true;
                                        }
                                }
                        }
                    else
                        {
                            d_pvt_errors_counter++;
                            // the status banners track the output-rate solution stream while
                            // this solver runs at the observables rate: announce an outage
                            // only once a whole output period has elapsed without a solution,
                            // so a single-epoch transient between two valid outputs does not
                            // flap the console with lost/recovered pairs
                            uint32_t failed_epochs_per_output =
                                static_cast<uint32_t>(d_output_rate_ms) / d_observable_interval_ms;
                            if (failed_epochs_per_output == 0)
                                {
                                    failed_epochs_per_output = 1;
                                }
                            if (d_pvt_errors_counter >= failed_epochs_per_output)
                                {
                                    report_solution_outage();
                                }
                            // sanity check: If the PVT solver is getting 100 consecutive errors, send a reset command to observables block.
                            // Only the epochs in which the solver had what it takes to compute a solution and failed
                            // are errors: the epochs without enough satellites tell nothing about the receiver time.
                            // The command is sent once per outage: the receiver time would be set again from the
                            // same channels, so repeating it cannot help if the first one did not (e.g., with a poor
                            // geometry), and each one costs a gap in the observables of every channel
                            if (d_internal_pvt_solver->solution_attempted() && d_pvt_solver_errors_counter < 100)
                                {
                                    d_pvt_solver_errors_counter++;
                                    if (d_pvt_solver_errors_counter == 100)
                                        {
                                            int command = 1;
                                            this->message_port_pub(pmt::mp("pvt_to_observables"), stamp_observables_message(pmt::make_any(command)));
                                            LOG(INFO) << "PVT: Number of consecutive position solver error reached, Sent reset to observables.";
                                        }
                                }
                        }

                    // compute on the fly PVT solution at the output rate, on the clock-corrected
                    // and interpolated observables. If the Rx clock correction is disabled, the user
                    // solver is the same object as the internal one and already holds this epoch's
                    // solution (flag_pvt_valid was set above), so solving again would feed the same
                    // epoch twice to the solver and duplicate the dump record
                    if (flag_compute_pvt_output == true && d_enable_rx_clock_correction == true)
                        {
                            const Ntrip_Rtcm_Snapshot* fixed_base = nullptr;
                            if (d_ntrip_client && !d_ntrip_ssr_corrections)
                                {
                                    /* deep-copy the snapshot only when the client's data
                                       actually changed; base epochs arrive at ~1 Hz while
                                       this path runs at the output rate */
                                    const uint64_t snapshot_generation = d_ntrip_client->snapshot_generation();
                                    if (!d_fixed_base_snapshot || snapshot_generation != d_ntrip_snapshot_generation)
                                        {
                                            d_fixed_base_snapshot.reset(new Ntrip_Rtcm_Snapshot(
                                                d_ntrip_client->latest_snapshot(d_internal_pvt_solver->pvt_sol.time)));
                                            d_ntrip_snapshot_generation = snapshot_generation;
                                        }
                                    // the generation covers the received data, not the passage
                                    // of rover time: the cached copy's age/freshness must track
                                    // every epoch, or a stalled base stream would stay 'fresh'
                                    d_fixed_base_snapshot->refresh_age(
                                        d_internal_pvt_solver->pvt_sol.time,
                                        d_ntrip_max_correction_age_s);
                                    fixed_base = d_fixed_base_snapshot.get();
                                }
                            latest_pvt_updated = true;
                            flag_pvt_valid = d_user_pvt_solver->get_PVT(
                                d_gnss_observables_map,
                                d_output_rate_ms / 1000.0,
                                *d_sensor_data_aggregator,
                                true,
                                fixed_base);
                            report_fixed_base_status();
                            if (!flag_pvt_valid)
                                {
                                    report_solution_outage();
                                }
                        }

                    if (flag_pvt_valid == true)
                        {
                            report_solution_status();
                            // experimental VTL tests
                            // send tracking command
                            //                            const std::shared_ptr<TrackingCmd> trk_cmd_test = std::make_shared<TrackingCmd>(TrackingCmd());
                            //                            trk_cmd_test->carrier_freq_hz = 12345.4;
                            //                            trk_cmd_test->sample_counter = d_gnss_observables_map.begin()->second.Tracking_sample_counter;
                            //                            this->message_port_pub(pmt::mp("pvt_to_trk"), pmt::make_any(trk_cmd_test));

                            // initialize (if needed) the accumulated phase offset and apply it to the active channels
                            // required to report accumulated phase cycles comparable to pseudoranges
                            initialize_and_apply_carrier_phase_offset();

                            const double Rx_clock_offset_s = d_user_pvt_solver->get_time_offset_s();
                            if (d_enable_rx_clock_correction == true && fabs(Rx_clock_offset_s) > 0.000001)  // 1us !!
                                {
                                    LOG(INFO) << "Warning: Rx clock offset at interpolated RX time: " << Rx_clock_offset_s * 1000.0 << "[ms]"
                                              << " at RX time: " << static_cast<uint32_t>(d_rx_time * 1000.0) << " [ms]";
                                }
                            else
                                {
                                    DLOG(INFO) << "Rx clock offset at interpolated RX time: " << Rx_clock_offset_s * 1000.0 << "[s]"
                                               << " at RX time: " << static_cast<uint32_t>(d_rx_time * 1000.0) << " [ms]";
                                    // Optional debug code: export observables snapshot for rtklib unit testing
                                    // std::cout << "step 1: save gnss_synchro map\n";
                                    // save_gnss_synchro_map_xml("./gnss_synchro_map.xml");
                                    // getchar(); // stop the execution
                                    // end debug

                                    // allows deactivating messages by setting rate = 0
                                    const bool rtcm_MT1019_enabled = d_rtcm_MT1019_rate_ms != 0;
                                    const bool rtcm_MT1020_enabled = d_rtcm_MT1020_rate_ms != 0;
                                    const bool rtcm_MT1045_enabled = d_rtcm_MT1045_rate_ms != 0;
                                    const bool rtcm_MT1046_enabled = d_rtcm_MT1046_rate_ms != 0;
                                    const bool rtcm_MT1077_enabled = d_rtcm_MT1077_rate_ms != 0;
                                    const bool rtcm_MT1087_enabled = d_rtcm_MT1087_rate_ms != 0;
                                    const bool rtcm_MT1097_enabled = d_rtcm_MT1097_rate_ms != 0;
                                    const bool rtcm_MSM_enabled = d_rtcm_MSM_rate_ms != 0;

                                    if (d_display_rate_ms != 0)
                                        {
                                            if (current_RX_time_ms % d_display_rate_ms == 0)
                                                {
                                                    flag_display_pvt = true;
                                                }
                                        }
                                    if (rtcm_MT1019_enabled)
                                        {
                                            if (current_RX_time_ms % d_rtcm_MT1019_rate_ms == 0)
                                                {
                                                    flag_write_RTCM_1019_output = true;
                                                }
                                        }
                                    if (rtcm_MT1020_enabled)  // allows deactivating messages by setting rate = 0
                                        {
                                            if (current_RX_time_ms % d_rtcm_MT1020_rate_ms == 0)
                                                {
                                                    flag_write_RTCM_1020_output = true;
                                                }
                                        }
                                    if (rtcm_MT1045_enabled)
                                        {
                                            if (current_RX_time_ms % d_rtcm_MT1045_rate_ms == 0)
                                                {
                                                    flag_write_RTCM_1045_output = true;
                                                }
                                        }
                                    if (rtcm_MT1046_enabled)
                                        {
                                            if (current_RX_time_ms % d_rtcm_MT1046_rate_ms == 0)
                                                {
                                                    flag_write_RTCM_1046_output = true;
                                                }
                                        }

                                    // TODO: RTCM 1077, 1087 and 1097 are not used, so, disable the output rates
                                    // if (current_RX_time_ms % d_rtcm_MT1077_rate_ms==0 && d_rtcm_MT1077_rate_ms != 0)
                                    //     {
                                    //         last_RTCM_1077_output_time = current_RX_time;
                                    //     }
                                    // if (current_RX_time_ms % d_rtcm_MT1087_rate_ms==0 && d_rtcm_MT1087_rate_ms != 0)
                                    //     {
                                    //         last_RTCM_1087_output_time = current_RX_time;
                                    //     }
                                    // if (current_RX_time_ms % d_rtcm_MT1097_rate_ms==0 && d_rtcm_MT1097_rate_ms != 0)
                                    //     {
                                    //         last_RTCM_1097_output_time = current_RX_time;
                                    //     }

                                    if (rtcm_MSM_enabled)
                                        {
                                            if (current_RX_time_ms % d_rtcm_MSM_rate_ms == 0)
                                                {
                                                    flag_write_RTCM_MSM_output = true;
                                                }
                                        }
                                    if (d_rinexobs_rate_ms != 0)
                                        {
                                            if (current_RX_time_ms % static_cast<uint32_t>(d_rinexobs_rate_ms) == 0)
                                                {
                                                    flag_write_RINEX_obs_output = true;
                                                }
                                        }

                                    if (d_first_fix == true)
                                        {
                                            std::ostringstream ss;
                                            ss << "First position fix at ";
                                            if (d_show_local_time_zone)
                                                {
                                                    const boost::posix_time::ptime time_first_solution = d_user_pvt_solver->get_position_UTC_time() + d_utc_diff_time;
                                                    ss << time_first_solution << d_local_time_str;
                                                }
                                            else
                                                {
                                                    ss << d_user_pvt_solver->get_position_UTC_time() << " UTC";
                                                }
                                            ss << " is Lat = " << d_user_pvt_solver->get_latitude()
                                               << " [deg], Long = " << d_user_pvt_solver->get_longitude()
                                               << " [deg], Height = " << d_user_pvt_solver->get_height()
                                               << " [m], with GDOP = " << d_user_pvt_solver->get_gdop()
                                               << solution_status_tag(d_user_pvt_solver->pvt_sol.stat, d_ppp_mode);
                                            std::cout << ss.str() << std::endl;
                                            d_end = std::chrono::system_clock::now();
                                            std::chrono::duration<double> elapsed_seconds = d_end - d_start;
                                            double ttff = elapsed_seconds.count();
                                            ss << "\nTime to First Fix: " << ttff << " [s] (wall clock)\n";
                                            double ttff_processing = 0.0;
                                            for (const auto& observables_entry : d_gnss_observables_map)
                                                {
                                                    const auto sample_counter = observables_entry.second.Tracking_sample_counter;
                                                    const auto sampling_freq_sps = observables_entry.second.fs;
                                                    if (sampling_freq_sps > 0.0)
                                                        {
                                                            const double rx_time = static_cast<double>(sample_counter) / static_cast<double>(sampling_freq_sps);
                                                            ttff_processing = std::max(ttff_processing, rx_time);
                                                        }
                                                }
                                            ss << "Time to First Fix: " << ttff_processing << " [s] (processing time)";
                                            if (d_nmea_output_file_enabled)
                                                {
                                                    ss << "\nFirst NMEA message: " << d_nmea_printer->get_GPGGA(d_user_pvt_solver.get());
                                                }
                                            LOG(INFO) << ss.str();
                                            const std::string coarse_time_comparison = compare_with_coarse_time_fix();
                                            if (!coarse_time_comparison.empty())
                                                {
                                                    LOG(INFO) << coarse_time_comparison;
                                                }

                                            send_ttff_msg(ttff);
                                            d_first_fix = false;
                                        }
                                    if (d_kml_output_enabled)
                                        {
                                            if (current_RX_time_ms % d_kml_rate_ms == 0)
                                                {
                                                    d_kml_dump->print_position(d_user_pvt_solver.get());
                                                }
                                        }
                                    if (d_gpx_output_enabled)
                                        {
                                            if (current_RX_time_ms % d_gpx_rate_ms == 0)
                                                {
                                                    d_gpx_dump->print_position(d_user_pvt_solver.get());
                                                }
                                        }
                                    if (d_geojson_output_enabled)
                                        {
                                            if (current_RX_time_ms % d_geojson_rate_ms == 0)
                                                {
                                                    d_geojson_printer->print_position(d_user_pvt_solver.get());
                                                }
                                        }
                                    if (d_nmea_output_file_enabled)
                                        {
                                            if (current_RX_time_ms % d_nmea_rate_ms == 0)
                                                {
                                                    // GSV also reports signals filtered out of the PVT input.
                                                    std::vector<Gnss_Synchro> channels;
                                                    channels.reserve(d_nchannels);
                                                    for (uint32_t i = 0; i < d_nchannels; i++)
                                                        {
                                                            channels.push_back(in[i][epoch]);
                                                        }
                                                    d_nmea_printer->Print_Nmea_Line(d_user_pvt_solver.get(), channels);
                                                }
                                        }
                                    if (d_rinex_output_enabled)
                                        {
                                            d_rp->print_rinex_annotation(d_user_pvt_solver.get(), d_gnss_observables_map, d_rx_time, flag_write_RINEX_obs_output,
                                                d_rinex_clock_offset_s, d_enable_rx_clock_correction && d_internal_pvt_solver->time_offset_referenceable());
                                        }
                                    if (d_rtcm_enabled)
                                        {
                                            d_rtcm_printer->Print_Rtcm_Messages(d_user_pvt_solver.get(),
                                                d_gnss_observables_map,
                                                d_rx_time,
                                                rtcm_MSM_enabled,
                                                rtcm_MT1019_enabled,
                                                rtcm_MT1020_enabled,
                                                rtcm_MT1045_enabled,
                                                rtcm_MT1046_enabled,
                                                rtcm_MT1077_enabled,
                                                rtcm_MT1087_enabled,
                                                rtcm_MT1097_enabled,
                                                flag_write_RTCM_MSM_output,
                                                flag_write_RTCM_1019_output,
                                                flag_write_RTCM_1020_output,
                                                flag_write_RTCM_1045_output,
                                                flag_write_RTCM_1046_output,
                                                d_enable_rx_clock_correction);
                                        }
                                }
                        }

                    // DEBUG MESSAGE: Display position in console output
                    if (d_user_pvt_solver->is_valid_position() && flag_display_pvt)
                        {
                            boost::posix_time::ptime time_solution;
                            std::string UTC_solution_str;
                            if (d_show_local_time_zone)
                                {
                                    time_solution = d_user_pvt_solver->get_position_UTC_time() + d_utc_diff_time;
                                    UTC_solution_str = d_local_time_str;
                                }
                            else
                                {
                                    time_solution = d_user_pvt_solver->get_position_UTC_time();
                                    UTC_solution_str = " UTC";
                                }
                            std::streamsize ss = std::cout.precision();  // save current precision
                            std::cout.setf(std::ios::fixed, std::ios::floatfield);
                            auto* facet = new boost::posix_time::time_facet("%Y-%b-%d %H:%M:%S.%f %z");
                            std::cout.imbue(std::locale(std::cout.getloc(), facet));
                            const int solq = d_user_pvt_solver->pvt_sol.stat;
                            const std::string solq_tag = solution_status_tag(solq, d_ppp_mode);
                            const std::string solq_txt = solq_tag.empty() ? "" : solution_status_color(solq) + solq_tag;
                            std::cout
                                << TEXT_BOLD_GREEN
                                << "Position at " << time_solution << UTC_solution_str
                                << " using " << d_user_pvt_solver->get_num_valid_observations() << " observations is Lat = "
                                << std::fixed << std::setprecision(6) << d_user_pvt_solver->get_latitude()
                                << " [deg], Long = " << d_user_pvt_solver->get_longitude() << " [deg], Height = "
                                << std::fixed << std::setprecision(2) << d_user_pvt_solver->get_height() << std::setprecision(ss) << " [m]" << solq_txt << TEXT_RESET << std::endl;
                            DLOG(INFO) << "RX clock offset: " << d_user_pvt_solver->get_time_offset_s() << "[s]";

                            std::cout
                                << TEXT_BOLD_GREEN
                                << "Velocity: " << std::fixed << std::setprecision(2)
                                << "East: " << d_user_pvt_solver->get_rx_vel()[0] << " [m/s], North: " << d_user_pvt_solver->get_rx_vel()[1]
                                << " [m/s], Up = " << d_user_pvt_solver->get_rx_vel()[2] << std::setprecision(ss) << " [m/s]" << TEXT_RESET << std::endl;
                            LOG(INFO) << "RX clock drift: " << d_user_pvt_solver->get_clock_drift_ppm() << " [ppm]";

                            // boost::posix_time::ptime p_time;
                            // gtime_t rtklib_utc_time = gpst2time(adjgpsweek(d_user_pvt_solver->gps_ephemeris_map.cbegin()->second.i_GPS_week), d_rx_time);
                            // p_time = boost::posix_time::from_time_t(rtklib_utc_time.time);
                            // p_time += boost::posix_time::microseconds(round(rtklib_utc_time.sec * 1e6));
                            // std::cout << TEXT_MAGENTA << "Observable RX time (GPST) " << boost::posix_time::to_simple_string(p_time) << TEXT_RESET << '\n';

                            DLOG(INFO) << "Position at " << boost::posix_time::to_simple_string(d_user_pvt_solver->get_position_UTC_time())
                                       << " UTC using " << d_user_pvt_solver->get_num_valid_observations() << " observations is Lat = " << d_user_pvt_solver->get_latitude() << " [deg], Long = " << d_user_pvt_solver->get_longitude()
                                       << " [deg], Height = " << d_user_pvt_solver->get_height() << " [m]";

                            /* std::cout << "Dilution of Precision at " << boost::posix_time::to_simple_string(d_user_pvt_solver->get_position_UTC_time())
                                 << " UTC using "<< d_user_pvt_solver->get_num_valid_observations() <<" observations is HDOP = " << d_user_pvt_solver->get_hdop() << " VDOP = "
                                 << d_user_pvt_solver->get_vdop()
                                 << " GDOP = " << d_user_pvt_solver->get_gdop() << '\n'; */
                        }

                    // PVT MONITOR
                    if (d_user_pvt_solver->is_valid_position() && flag_compute_pvt_output == true)
                        {
                            const std::shared_ptr<Monitor_Pvt> monitor_pvt = std::make_shared<Monitor_Pvt>(d_user_pvt_solver->get_monitor_pvt());
                            monitor_pvt->geohash = d_geohash->encode(d_user_pvt_solver->get_latitude(), d_user_pvt_solver->get_longitude());
                            DLOG(INFO) << "geohash=" << monitor_pvt->geohash;
                            // publish new position to the gnss_flowgraph channel status monitor
                            if (current_RX_time_ms % d_report_rate_ms == 0)
                                {
                                    this->message_port_pub(pmt::mp("status"), pmt::make_any(monitor_pvt));
                                }
                            if (d_flag_monitor_pvt_enabled)
                                {
                                    d_udp_sink_ptr->write_monitor_pvt(monitor_pvt.get());
                                }
                        }
                }
            if (d_an_printer_enabled)
                {
                    if (d_local_counter_ms % static_cast<uint64_t>(d_an_rate_ms) == 0)
                        {
                            d_an_printer->print_packet(d_user_pvt_solver.get(), d_gnss_observables_map);
                        }
                }
        }

    if (latest_pvt_updated)
        {
            publish_latest_pvt();
        }
    return noutput_items;
}


std::map<int, Gps_CNAV_Ephemeris> rtklib_pvt_gs::get_gps_cnav_ephemeris_map() const
{
    const auto snapshot = navigation_snapshot();
    return *snapshot->gps_cnav_ephemeris;
}


std::map<int, Glonass_Gnav_Ephemeris> rtklib_pvt_gs::get_glonass_ephemeris_map() const
{
    const auto snapshot = navigation_snapshot();
    return *snapshot->glonass_ephemeris;
}


std::map<int, Glonass_Gnav_Almanac> rtklib_pvt_gs::get_glonass_almanac_map() const
{
    const auto snapshot = navigation_snapshot();
    return *snapshot->glonass_almanac;
}


Glonass_Gnav_Utc_Model rtklib_pvt_gs::get_glonass_utc_model() const
{
    return navigation_snapshot()->glonass_utc_model;
}
