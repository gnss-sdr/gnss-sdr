/*!
 * \file dll_pll_veml_tracking.cc
 * \brief Implementation of a code DLL + carrier PLL tracking block.
 * \author Javier Arribas, 2018-2025. jarribas(at)cttc.es
 * \author Carles Fernandez-Prades, 2018-2025 carles.fernandez(at)cttc.es
 * \author Antonio Ramos, 2018 antonio.ramosdet(at)gmail.com
 *
 * Code DLL + carrier PLL according to the algorithms described in:
 * [1] K.Borre, D.M.Akos, N.Bertelsen, P.Rinder, and S.H.Jensen,
 * A Software-Defined GPS and Galileo Receiver. A Single-Frequency
 * Approach, Birkhauser, 2007
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * Copyright (C) 2010-2025  (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */

#include "dll_pll_veml_tracking.h"
#include "Beidou_B1C.h"
#include "Beidou_B1C_codes.h"
#include "Beidou_B1I.h"
#include "Beidou_B2a.h"
#include "Beidou_B3I.h"
#include "GLONASS_L1_L2_CA.h"
#include "GNSS_MATH_CONSTANTS.h"
#include "GPS_L1C.h"
#include "GPS_L1_CA.h"
#include "GPS_L2C.h"
#include "GPS_L5.h"
#include "Galileo_E1.h"
#include "Galileo_E5a.h"
#include "Galileo_E5b.h"
#include "Galileo_E6.h"
#include "SBAS_L1.h"
#include "beidou_b1c_signal_replica.h"
#include "beidou_b1i_signal_replica.h"
#include "beidou_b2a_signal_replica.h"
#include "beidou_b3i_signal_replica.h"
#include "galileo_e1_signal_replica.h"
#include "galileo_e5_signal_replica.h"
#include "galileo_e6_signal_replica.h"
#include "glonass_l1_signal_replica.h"
#include "glonass_l2_signal_replica.h"
#include "gnss_satellite.h"
#include "gnss_sdr_create_directory.h"
#include "gnss_sdr_filesystem.h"
#include "gnss_sdr_make_unique.h"  // for std::make_unique in C++11
#include "gnss_synchro.h"
#include "gps_l1c_signal_replica.h"
#include "gps_l2c_signal_replica.h"
#include "gps_l5_signal_replica.h"
#include "gps_sdr_signal_replica.h"
#include "lock_detectors.h"
#include "matlab_writter_helper.h"
#include "qzss.h"
#include "qzss_signal_replica.h"
#include "sbas_signal_replica.h"
#include "tracking_discriminators.h"
#include "tracking_dump_socket_sink.h"
#include <gnuradio/io_signature.h>   // for io_signature
#include <gnuradio/thread/thread.h>  // for scoped_lock
#include <pmt/pmt_sugar.h>           // for mp
#include <volk_gnsssdr/volk_gnsssdr.h>
#include <algorithm>  // for fill_n
#include <array>
#include <atomic>
#include <cmath>      // for fmod, round, floor
#include <cstring>    // for memcpy
#include <exception>  // for exception
#include <iostream>   // for cout, cerr
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <set>
#include <sstream>
#include <vector>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

#if HAS_GENERIC_LAMBDA
#else
#include <boost/bind/bind.hpp>
#endif

#if PMT_USES_BOOST_ANY
#include <boost/any.hpp>
namespace wht = boost;
#else
#include <any>
namespace wht = std;
#endif

dll_pll_veml_tracking_sptr dll_pll_veml_make_tracking(const Dll_Pll_Conf &conf_)
{
    return dll_pll_veml_tracking_sptr(new dll_pll_veml_tracking(conf_));
}


dll_pll_veml_tracking::dll_pll_veml_tracking(const Dll_Pll_Conf &conf_)
    : gr::block("dll_pll_veml_tracking", gr::io_signature::make(1, 1, sizeof(gr_complex)),
          gr::io_signature::make(1, 1, sizeof(Gnss_Synchro))),
      d_trk_parameters(conf_),
      d_bit_sync(HistogramBitSynchronizer::Config()),
      d_acquisition_gnss_synchro(nullptr),
      d_code_chip_rate(0.0),
      d_acq_code_phase_samples(0.0),
      d_acq_carrier_doppler_hz(0.0),
      d_current_correlation_time_s(0.0),
      d_cfo_frequency_hz(0.0),
      d_cfo_phase_step_rad(0.0),
      d_carrier_doppler_hz(0.0),
      d_acc_carrier_phase_rad(0.0),
      d_ref_carrier_phase_offset_rad(0.0),
      d_rem_code_phase_chips(0.0),
      d_T_chip_seconds(0.0),
      d_T_prn_seconds(0.0),
      d_T_prn_samples(0.0),
      d_K_blk_samples(0.0),
      d_carrier_lock_test(1.0),
      d_CN0_SNV_dB_Hz(0.0),
      d_carrier_lock_threshold(d_trk_parameters.carrier_lock_th),
      d_carrier_phase_step_rad(0.0),
      d_carrier_phase_rate_step_rad(0.0),
      d_code_phase_step_chips(0.0),
      d_code_phase_rate_step_chips(0.0),
      d_rem_code_phase_samples(0.0),  // Residual code phase (in chips)
      d_acq_sample_stamp(0ULL),
      d_rem_carr_phase_rad(0.0),  // Residual carrier phase
      d_state(0),                 // initial state: standby
      d_current_prn_length_samples(static_cast<int32_t>(d_trk_parameters.vector_length)),
      d_extend_correlation_symbols_count(0),
      d_extend_correlation_symbols(d_trk_parameters.extend_correlation_symbols),
      d_cn0_estimation_counter(0),
      d_carrier_lock_fail_counter(0),
      d_code_lock_fail_counter(0),
      d_channel(0),
      d_secondary_code_length(0U),
      d_data_secondary_code_length(0U),
      d_f_error_num_bins(0U),
      d_f_error_bin_index(0U),
      d_f_error_accum_counter(0U),
      d_f_error_center_doppler_hz(0.0),
      d_pull_in_transitory(true),
      d_corrected_doppler(false),
      d_interchange_iq(false),
      d_veml(false),
      d_cloop(true),
      d_dump(d_trk_parameters.dump),
      d_dump_mat(d_trk_parameters.dump_mat && d_dump),
      d_acc_carrier_phase_initialized(false),
      d_Flag_PLL_180_deg_phase_locked(false),
      d_use_histogram_bit_sync(false),
      d_dll_bw_hz(0.0),
      d_pll_bw_hz(0.0),
      d_dll_tgt_bw_hz(0.0),
      d_pll_tgt_bw_hz(0.0)
{
    // Direct block construction can bypass SetFromConfiguration().
    d_trk_parameters.f_error_accumulation = std::max(1U, d_trk_parameters.f_error_accumulation);
#if GNURADIO_GREATER_THAN_38
    this->set_relative_rate(1, static_cast<uint64_t>(d_trk_parameters.vector_length));
#else
    this->set_relative_rate(1.0 / static_cast<double>(d_trk_parameters.vector_length));
#endif
    // prevent telemetry symbols accumulation in output buffers
    this->set_max_noutput_items(1);

    // Telemetry bit synchronization message port input
    this->message_port_register_out(pmt::mp("events"));

    // Telemetry message port input
    this->message_port_register_in(pmt::mp("telemetry_to_trk"));
    this->set_msg_handler(
        pmt::mp("telemetry_to_trk"),
#if HAS_GENERIC_LAMBDA
        [this](auto &&PH1) { msg_handler_telemetry_to_trk(PH1); });
#else
#if USE_BOOST_BIND_PLACEHOLDERS
        boost::bind(&dll_pll_veml_tracking::msg_handler_telemetry_to_trk, this, boost::placeholders::_1));
#else
        boost::bind(&dll_pll_veml_tracking::msg_handler_telemetry_to_trk, this, _1));
#endif
#endif

    // initialize internal vars
    d_dll_filt_history.set_capacity(1000);
    d_signal_type = std::string(d_trk_parameters.signal);

    std::map<std::string, std::string> map_signal_pretty_name;
    map_signal_pretty_name["1C"] = "L1 C/A";
    map_signal_pretty_name["1S"] = "L1C";
    map_signal_pretty_name["1B"] = "E1";
    map_signal_pretty_name["1G"] = "L1 C/A";
    map_signal_pretty_name["2S"] = "L2C";
    map_signal_pretty_name["2G"] = "L2 C/A";
    map_signal_pretty_name["5X"] = "E5a";
    map_signal_pretty_name["7X"] = "E5b";
    map_signal_pretty_name["L5"] = "L5";
    map_signal_pretty_name["B1"] = "B1I";
    map_signal_pretty_name["1D"] = "B1C";
    map_signal_pretty_name["5D"] = "B2a";
    map_signal_pretty_name["B3"] = "B3I";
    map_signal_pretty_name["E6"] = "E6";
    map_signal_pretty_name["J1"] = "L1 C/A";
    map_signal_pretty_name["J5"] = "L5";

    d_signal_pretty_name = map_signal_pretty_name[d_signal_type];

    if (d_trk_parameters.system == 'G')
        {
            d_systemName = "GPS";
            if (d_signal_type == "1C")
                {
                    d_signal_carrier_freq = GPS_L1_FREQ_HZ;
                    d_code_period = GPS_L1_CA_CODE_PERIOD_S;
                    d_code_chip_rate = GPS_L1_CA_CODE_RATE_CPS;
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_code_length_chips = static_cast<int32_t>(GPS_L1_CA_CODE_LENGTH_CHIPS);
                    // GPS L1 C/A does not have pilot component nor secondary code
                    d_secondary = false;
                    d_trk_parameters.track_pilot = false;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    // symbol integration: 20 trk symbols (20 ms) = 1 tlm bit
                    // set the bit transition pattern in secondary code to obtain bit synchronization
                    d_secondary_code_length = static_cast<uint32_t>(GPS_CA_PREAMBLE_LENGTH_SYMBOLS);
                    d_secondary_code_string = GPS_CA_PREAMBLE_SYMBOLS_STR;
                    d_symbols_per_bit = GPS_CA_TELEMETRY_SYMBOLS_PER_BIT;
                }
            else if (d_signal_type == "2S")
                {
                    d_signal_carrier_freq = GPS_L2_FREQ_HZ;
                    d_code_period = GPS_L2_M_PERIOD_S;
                    d_code_chip_rate = GPS_L2_M_CODE_RATE_CPS;
                    d_code_length_chips = static_cast<int32_t>(GPS_L2_M_CODE_LENGTH_CHIPS);
                    // GPS L2C has 1 trk symbol (20 ms) per tlm bit, no symbol integration required
                    d_symbols_per_bit = GPS_L2_SAMPLES_PER_SYMBOL;
                    d_correlation_length_ms = 20;
                    d_code_samples_per_chip = 2;  // for CM code with CL slots zeroed
                    // GPS L2 does not have pilot component nor secondary code
                    d_secondary = false;
                    d_trk_parameters.track_pilot = false;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                }
            else if (d_signal_type == "L5")
                {
                    d_signal_carrier_freq = GPS_L5_FREQ_HZ;
                    d_code_period = GPS_L5I_PERIOD_S;
                    d_code_chip_rate = GPS_L5I_CODE_RATE_CPS;
                    // symbol integration: 10 trk symbols (10 ms) = 1 tlm bit
                    d_symbols_per_bit = GPS_L5_SAMPLES_PER_SYMBOL;
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_code_length_chips = static_cast<int32_t>(GPS_L5I_CODE_LENGTH_CHIPS);
                    d_secondary = true;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    if (d_trk_parameters.track_pilot)
                        {
                            // synchronize pilot secondary code
                            d_secondary_code_length = static_cast<uint32_t>(GPS_L5Q_NH_CODE_LENGTH);
                            d_secondary_code_string = GPS_L5Q_NH_CODE_STR;
                            // remove data secondary code
                            // remove Neuman-Hofman Code (see IS-GPS-705D)
                            d_data_secondary_code_length = static_cast<uint32_t>(GPS_L5I_NH_CODE_LENGTH);
                            d_data_secondary_code_string = GPS_L5I_NH_CODE_STR;
                            d_signal_pretty_name = d_signal_pretty_name + "Q";
                        }
                    else
                        {
                            // synchronize and remove data secondary code
                            // remove Neuman-Hofman Code (see IS-GPS-705D)
                            d_secondary_code_length = static_cast<uint32_t>(GPS_L5I_NH_CODE_LENGTH);
                            d_secondary_code_string = GPS_L5I_NH_CODE_STR;
                            d_data_secondary_code_length = static_cast<uint32_t>(GPS_L5I_NH_CODE_LENGTH);
                            d_data_secondary_code_string = GPS_L5I_NH_CODE_STR;
                            d_signal_pretty_name = d_signal_pretty_name + "I";
                            d_interchange_iq = true;
                        }
                }
            else if (d_signal_type == "1S")
                {
                    d_signal_carrier_freq = GPS_L1C_FREQ_HZ;
                    d_code_period = GPS_L1C_CODE_PERIOD_S;
                    d_code_chip_rate = GPS_L1C_CODE_RATE_CPS;
                    d_code_length_chips = static_cast<int32_t>(GPS_L1C_CODE_LENGTH_CHIPS);
                    // GPS L1C has 1 trk symbol (10 ms) per tlm symbol, no symbol integration required
                    d_symbols_per_bit = GPS_L1C_SYMBOLS_PER_BIT;
                    d_correlation_length_ms = static_cast<int32_t>(GPS_L1C_CODE_PERIOD_MS);
                    // BOC(1,1): 2 samples per chip. TMBOC(6,1,4/33) pilot: 12 samples per chip
                    d_code_samples_per_chip = d_trk_parameters.tmboc ? GPS_L1C_TMBOC_SAMPLES_PER_CHIP : GPS_L1C_BOC_SAMPLES_PER_CHIP;
                    d_veml = true;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.slope = static_cast<float>(-CalculateSlopeAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc));
                    d_trk_parameters.y_intercept = static_cast<float>(GetYInterceptAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc));
                    if (d_trk_parameters.track_pilot)
                        {
                            // synchronize the L1CO overlay code. The string depends on the PRN
                            d_secondary = true;
                            d_secondary_code_length = static_cast<uint32_t>(GPS_L1C_OVERLAY_CODE_LENGTH);
                            d_signal_pretty_name = d_signal_pretty_name + "P";
                        }
                    else
                        {
                            d_secondary = false;
                            d_signal_pretty_name = d_signal_pretty_name + "D";
                        }
                    // L1CD and L1CP carriers are in phase (IS-GPS-800J, 3.2.1.6.1)
                }
            else
                {
                    LOG(WARNING) << "Invalid Signal argument when instantiating tracking blocks";
                    std::cerr << "Invalid Signal argument when instantiating tracking blocks\n";
                    d_correlation_length_ms = 1;
                    d_secondary = false;
                    d_signal_carrier_freq = 0.0;
                    d_code_period = 0.0;
                    d_code_length_chips = 0;
                    d_code_samples_per_chip = 0U;
                    d_symbols_per_bit = 0;
                }
        }
    else if (d_trk_parameters.system == 'E')
        {
            d_systemName = "Galileo";
            if (d_signal_type == "1B")
                {
                    d_signal_carrier_freq = GALILEO_E1_FREQ_HZ;
                    d_code_period = GALILEO_E1_CODE_PERIOD_S;
                    d_code_chip_rate = GALILEO_E1_CODE_CHIP_RATE_CPS;
                    d_code_length_chips = static_cast<int32_t>(GALILEO_E1_B_CODE_LENGTH_CHIPS);
                    // Galileo E1b has 1 trk symbol (4 ms) per tlm bit, no symbol integration required
                    d_symbols_per_bit = 1;
                    d_correlation_length_ms = 4;
                    d_code_samples_per_chip = 2;  // CBOC disabled: 2 samples per chip. CBOC enabled: 12 samples per chip
                    d_veml = true;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.slope = static_cast<float>(-CalculateSlopeAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc));
                    d_trk_parameters.y_intercept = static_cast<float>(GetYInterceptAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc));
                    if (d_trk_parameters.track_pilot)
                        {
                            d_secondary = true;
                            d_secondary_code_length = static_cast<uint32_t>(GALILEO_E1_C_SECONDARY_CODE_LENGTH);
                            d_secondary_code_string = GALILEO_E1_C_SECONDARY_CODE;
                            d_signal_pretty_name = d_signal_pretty_name + "C";
                        }
                    else
                        {
                            d_secondary = false;
                            d_signal_pretty_name = d_signal_pretty_name + "B";
                        }
                    // Note that E1-B and E1-C are in anti-phase, NOT IN QUADRATURE. See Galileo ICD.
                }
            else if (d_signal_type == "5X")
                {
                    d_signal_carrier_freq = GALILEO_E5A_FREQ_HZ;
                    d_code_period = GALILEO_E5A_CODE_PERIOD_S;
                    d_code_chip_rate = GALILEO_E5A_CODE_CHIP_RATE_CPS;
                    d_symbols_per_bit = 20;
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_code_length_chips = static_cast<int32_t>(GALILEO_E5A_CODE_LENGTH_CHIPS);
                    d_secondary = true;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    if (d_trk_parameters.track_pilot)
                        {
                            // synchronize pilot secondary code
                            d_secondary_code_length = static_cast<uint32_t>(GALILEO_E5A_Q_SECONDARY_CODE_LENGTH);
                            d_signal_pretty_name = d_signal_pretty_name + "Q";
                            // remove data secondary code
                            d_data_secondary_code_length = static_cast<uint32_t>(GALILEO_E5A_I_SECONDARY_CODE_LENGTH);
                            d_data_secondary_code_string = GALILEO_E5A_I_SECONDARY_CODE;
                            d_interchange_iq = true;
                        }
                    else
                        {
                            // synchronize and remove data secondary code
                            d_secondary_code_length = static_cast<uint32_t>(GALILEO_E5A_I_SECONDARY_CODE_LENGTH);
                            d_secondary_code_string = GALILEO_E5A_I_SECONDARY_CODE;
                            d_data_secondary_code_length = static_cast<uint32_t>(GALILEO_E5A_I_SECONDARY_CODE_LENGTH);
                            d_data_secondary_code_string = GALILEO_E5A_I_SECONDARY_CODE;
                            d_signal_pretty_name = d_signal_pretty_name + "I";
                        }
                }
            else if (d_signal_type == "7X")
                {
                    d_signal_carrier_freq = GALILEO_E5B_FREQ_HZ;
                    d_code_period = GALILEO_E5B_CODE_PERIOD_S;
                    d_code_chip_rate = GALILEO_E5B_CODE_CHIP_RATE_CPS;
                    d_symbols_per_bit = 4;
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_code_length_chips = static_cast<int32_t>(GALILEO_E5B_CODE_LENGTH_CHIPS);
                    d_secondary = true;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    if (d_trk_parameters.track_pilot)
                        {
                            // synchronize pilot secondary code
                            d_secondary_code_length = static_cast<uint32_t>(GALILEO_E5B_Q_SECONDARY_CODE_LENGTH);
                            d_signal_pretty_name = d_signal_pretty_name + "Q";
                            // remove data secondary code
                            d_data_secondary_code_length = static_cast<uint32_t>(GALILEO_E5B_I_SECONDARY_CODE_LENGTH);
                            d_data_secondary_code_string = GALILEO_E5B_I_SECONDARY_CODE;
                            d_interchange_iq = true;
                        }
                    else
                        {
                            // synchronize and remove data secondary code
                            d_secondary_code_length = static_cast<uint32_t>(GALILEO_E5B_I_SECONDARY_CODE_LENGTH);
                            d_secondary_code_string = GALILEO_E5B_I_SECONDARY_CODE;
                            d_data_secondary_code_length = static_cast<uint32_t>(GALILEO_E5B_I_SECONDARY_CODE_LENGTH);
                            d_data_secondary_code_string = GALILEO_E5B_I_SECONDARY_CODE;
                            d_signal_pretty_name = d_signal_pretty_name + "I";
                        }
                }
            else if (d_signal_type == "E6")
                {
                    d_signal_carrier_freq = GALILEO_E6_FREQ_HZ;
                    d_code_period = GALILEO_E6_CODE_PERIOD_S;
                    d_code_chip_rate = GALILEO_E6_B_CODE_CHIP_RATE_CPS;
                    d_symbols_per_bit = 1;
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_code_length_chips = static_cast<int32_t>(GALILEO_E6_B_CODE_LENGTH_CHIPS);
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    if (d_trk_parameters.track_pilot)
                        {
                            d_secondary = true;
                            d_signal_pretty_name = d_signal_pretty_name + "C";
                            d_secondary_code_length = static_cast<uint32_t>(GALILEO_E6_C_SECONDARY_CODE_LENGTH_CHIPS);
                        }
                    else
                        {
                            d_secondary = false;
                            d_signal_pretty_name = d_signal_pretty_name + "B";
                        }
                }
            else
                {
                    LOG(WARNING) << "Invalid Signal argument when instantiating tracking blocks";
                    std::cout << "Invalid Signal argument when instantiating tracking blocks\n";
                    d_correlation_length_ms = 1;
                    d_secondary = false;
                    d_signal_carrier_freq = 0.0;
                    d_code_period = 0.0;
                    d_code_length_chips = 0;
                    d_code_samples_per_chip = 0U;
                    d_symbols_per_bit = 0;
                }
        }
    else if (d_trk_parameters.system == 'C')
        {
            d_systemName = "Beidou";
            if (d_signal_type == "B1")
                {
                    // GEO Satellites use different secondary code
                    d_signal_carrier_freq = BEIDOU_B1I_FREQ_HZ;
                    d_code_period = BEIDOU_B1I_CODE_PERIOD_S;
                    d_code_chip_rate = BEIDOU_B1I_CODE_RATE_CPS;
                    d_code_length_chips = static_cast<int32_t>(BEIDOU_B1I_CODE_LENGTH_CHIPS);
                    d_symbols_per_bit = BEIDOU_B1I_TELEMETRY_SYMBOLS_PER_BIT;  // todo: enable after fixing beidou symbol synchronization
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_secondary = true;
                    d_trk_parameters.track_pilot = false;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    // synchronize and remove data secondary code
                    d_secondary_code_length = static_cast<uint32_t>(BEIDOU_B1I_SECONDARY_CODE_LENGTH);
                    d_secondary_code_string = BEIDOU_B1I_SECONDARY_CODE_STR;
                    d_data_secondary_code_length = static_cast<uint32_t>(BEIDOU_B1I_SECONDARY_CODE_LENGTH);
                    d_data_secondary_code_string = BEIDOU_B1I_SECONDARY_CODE_STR;
                }
            else if (d_signal_type == "5D")
                {
                    d_signal_carrier_freq = BEIDOU_B2A_FREQ_HZ;
                    d_code_period = BEIDOU_B2A_CODE_PERIOD_S;
                    d_code_chip_rate = BEIDOU_B2A_CODE_RATE_CPS;
                    d_code_length_chips = static_cast<int32_t>(BEIDOU_B2A_CODE_LENGTH_CHIPS);
                    d_symbols_per_bit = BEIDOU_B2A_SYMBOLS_PER_BIT;
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    if (d_trk_parameters.track_pilot)
                        {
                            d_secondary = true;
                            d_secondary_code_length = static_cast<uint32_t>(BEIDOU_B2A_PILOT_SECONDARY_CODE_LENGTH);
                            d_signal_pretty_name = d_signal_pretty_name + "P";
                            d_interchange_iq = true;
                        }
                    else
                        {
                            d_secondary = false;
                            d_signal_pretty_name = d_signal_pretty_name + "D";
                            d_secondary_code_length = 0;
                        }
                }
            else if (d_signal_type == "B3")
                {
                    // GEO Satellites use different secondary code
                    d_signal_carrier_freq = BEIDOU_B3I_FREQ_HZ;
                    d_code_period = BEIDOU_B3I_CODE_PERIOD_S;
                    d_code_chip_rate = BEIDOU_B3I_CODE_RATE_CPS;
                    d_code_length_chips = static_cast<int32_t>(BEIDOU_B3I_CODE_LENGTH_CHIPS);
                    d_symbols_per_bit = BEIDOU_B3I_TELEMETRY_SYMBOLS_PER_BIT;  // todo: enable after fixing beidou symbol synchronization
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_secondary = false;
                    d_trk_parameters.track_pilot = false;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    d_secondary_code_length = static_cast<uint32_t>(BEIDOU_B3I_SECONDARY_CODE_LENGTH);
                    d_secondary_code_string = BEIDOU_B3I_SECONDARY_CODE_STR;
                    d_data_secondary_code_length = static_cast<uint32_t>(BEIDOU_B3I_SECONDARY_CODE_LENGTH);
                    d_data_secondary_code_string = BEIDOU_B3I_SECONDARY_CODE_STR;
                }
            else if (d_signal_type == "1D")
                {
                    d_signal_carrier_freq = BEIDOU_B1C_FREQ_HZ;
                    d_code_period = BEIDOU_B1C_CODE_PERIOD_S;
                    d_code_chip_rate = BEIDOU_B1C_CODE_RATE_CPS;
                    d_code_length_chips = static_cast<int32_t>(BEIDOU_B1C_CODE_LENGTH_CHIPS);
                    d_symbols_per_bit = BEIDOU_B1C_SYMBOLS_PER_BIT;
                    d_correlation_length_ms = static_cast<int32_t>(BEIDOU_B1C_CODE_PERIOD_MS);
                    d_code_samples_per_chip = d_trk_parameters.qmboc ? 12 : 2;
                    d_veml = true;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.slope = static_cast<float>(-CalculateSlopeAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc));
                    d_trk_parameters.y_intercept = static_cast<float>(GetYInterceptAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc));
                    if (d_trk_parameters.track_pilot)
                        {
                            d_secondary = true;
                            d_secondary_code_length = static_cast<uint32_t>(BEIDOU_B1C_PILOT_SECONDARY_CODE_LENGTH);
                            d_signal_pretty_name = d_signal_pretty_name + "P";
                            if (d_trk_parameters.keep_phase_at_secondary_lock)
                                {
                                    // The data prompt delivered to the telemetry decoder is referred
                                    // to the pilot prompt (see assign_correlators_to_synchro), so the
                                    // decoder cannot detect a carrier half a cycle away from the
                                    // pilot: the PLL must lock to the polarity of the pilot
                                    d_trk_parameters.keep_phase_at_secondary_lock = false;
                                    LOG_FIRST_N(WARNING, 1) << "The keep_phase_at_secondary_lock tracking parameter is not available for BeiDou B1C and has been ignored";
                                }
                        }
                    else
                        {
                            d_secondary = false;
                            d_signal_pretty_name = d_signal_pretty_name + "D";
                        }
                }
            else
                {
                    LOG(WARNING) << "Invalid Signal argument when instantiating tracking blocks";
                    std::cout << "Invalid Signal argument when instantiating tracking blocks\n";
                    d_correlation_length_ms = 1;
                    d_secondary = false;
                    d_signal_carrier_freq = 0.0;
                    d_code_period = 0.0;
                    d_code_length_chips = 0;
                    d_code_samples_per_chip = 0;
                    d_symbols_per_bit = 0;
                }
        }
    else if (d_trk_parameters.system == 'R')
        {
            d_systemName = "Glonass";
            if (d_signal_type == "1G")
                {
                    d_signal_carrier_freq = GLONASS_L1_CA_FREQ_HZ;
                    d_code_period = GLONASS_L1_CA_CODE_PERIOD_S;
                    d_code_chip_rate = GLONASS_L1_CA_CODE_RATE_CPS;
                    d_code_length_chips = static_cast<int32_t>(GLONASS_L1_CA_CODE_LENGTH_CHIPS);
                    d_symbols_per_bit = GLONASS_GNAV_TELEMETRY_SYMBOLS_PER_BIT;
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_secondary = false;
                    d_trk_parameters.track_pilot = false;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    d_secondary_code_length = static_cast<uint32_t>(GLONASS_GNAV_PREAMBLE_LENGTH_SYMBOLS);
                    d_secondary_code_string = GLONASS_GNAV_PREAMBLE_STR;
                    d_symbols_per_bit = GLONASS_GNAV_TELEMETRY_SYMBOLS_PER_BIT;
                }
            else if (d_signal_type == "2G")
                {
                    d_signal_carrier_freq = GLONASS_L2_CA_FREQ_HZ;
                    d_code_period = GLONASS_L2_CA_CODE_PERIOD_S;
                    d_code_chip_rate = GLONASS_L2_CA_CODE_RATE_CPS;
                    d_code_length_chips = static_cast<int32_t>(GLONASS_L2_CA_CODE_LENGTH_CHIPS);
                    d_symbols_per_bit = GLONASS_GNAV_TELEMETRY_SYMBOLS_PER_BIT;
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_secondary = false;
                    d_trk_parameters.track_pilot = false;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    d_secondary_code_length = static_cast<uint32_t>(GLONASS_GNAV_PREAMBLE_LENGTH_SYMBOLS);
                    d_secondary_code_string = GLONASS_GNAV_PREAMBLE_STR;
                    d_symbols_per_bit = GLONASS_GNAV_TELEMETRY_SYMBOLS_PER_BIT;
                }
            else
                {
                    LOG(WARNING) << "Invalid Signal argument when instantiating tracking blocks";
                    std::cout << "Invalid Signal argument when instantiating tracking blocks\n";
                    d_correlation_length_ms = 1;
                    d_secondary = false;
                    d_signal_carrier_freq = 0.0;
                    d_code_period = 0.0;
                    d_code_length_chips = 0;
                    d_code_samples_per_chip = 0U;
                    d_symbols_per_bit = 0;
                }
        }
    else if (d_trk_parameters.system == 'J')
        {
            d_systemName = "QZSS";
            if (d_signal_type == "J1")
                {
                    d_signal_carrier_freq = QZSS_L1_FREQ_HZ;
                    d_code_period = QZSS_L1_CA_CODE_PERIOD_S;
                    d_code_chip_rate = QZSS_L1_CHIP_RATE;
                    d_correlation_length_ms = 1;
                    // 2 samples per chip: L1 C/A chips duplicated, or L1 C/B sinBOC(1,1) subchips
                    d_code_samples_per_chip = QZSS_L1_SAMPLES_PER_CHIP;
                    d_code_length_chips = static_cast<int32_t>(QZSS_L1_CODE_LENGTH);
                    // QZSS L1 C/A does not have pilot component nor secondary code
                    d_secondary = false;
                    d_trk_parameters.track_pilot = false;
                    // BPSK (L1 C/A) correlation function; updated per PRN in start_tracking()
                    // when the satellite broadcasts the BOC(1,1)-modulated L1 C/B signal
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    // symbol integration: 20 trk symbols (20 ms) = 1 tlm bit
                    // set the bit transition pattern in secondary code to obtain bit synchronization
                    d_secondary_code_length = static_cast<uint32_t>(QZSS_CA_PREAMBLE_LENGTH_SYMBOLS);
                    d_secondary_code_string = QZSS_CA_PREAMBLE_SYMBOLS_STR;
                    d_symbols_per_bit = QZSS_CA_TELEMETRY_SYMBOLS_PER_BIT;
                }
            else if (d_signal_type == "J5")
                {
                    d_signal_carrier_freq = QZSS_L5_FREQ_HZ;
                    d_code_period = QZSS_L5I_CODE_PERIOD_S;
                    d_code_chip_rate = QZSS_L5_CHIP_RATE;
                    // symbol integration: 10 trk symbols (10 ms) = 1 tlm bit
                    d_symbols_per_bit = QZSS_L5_SAMPLES_PER_SYMBOL;
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_code_length_chips = static_cast<int32_t>(QZSS_L5_CODE_LENGTH);
                    d_secondary = true;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    if (d_trk_parameters.track_pilot)
                        {
                            // synchronize pilot secondary code
                            d_secondary_code_length = static_cast<uint32_t>(QZSS_L5Q_NH_CODE_LENGTH);
                            d_secondary_code_string = QZSS_L5Q_NH_CODE_STR;
                            // remove data secondary code
                            // remove Neuman-Hofman Code
                            d_data_secondary_code_length = static_cast<uint32_t>(QZSS_L5I_NH_CODE_LENGTH);
                            d_data_secondary_code_string = QZSS_L5I_NH_CODE_STR;
                            d_signal_pretty_name = d_signal_pretty_name + "Q";
                        }
                    else
                        {
                            // synchronize and remove data secondary code
                            // remove Neuman-Hofman Code
                            d_secondary_code_length = static_cast<uint32_t>(QZSS_L5I_NH_CODE_LENGTH);
                            d_secondary_code_string = QZSS_L5I_NH_CODE_STR;
                            d_data_secondary_code_length = static_cast<uint32_t>(QZSS_L5I_NH_CODE_LENGTH);
                            d_data_secondary_code_string = QZSS_L5I_NH_CODE_STR;
                            d_signal_pretty_name = d_signal_pretty_name + "I";
                            d_interchange_iq = true;
                        }
                }
            else
                {
                    LOG(WARNING) << "Invalid Signal argument when instantiating tracking blocks";
                    std::cerr << "Invalid Signal argument when instantiating tracking blocks\n";
                    d_correlation_length_ms = 1;
                    d_secondary = false;
                    d_signal_carrier_freq = 0.0;
                    d_code_period = 0.0;
                    d_code_length_chips = 0;
                    d_code_samples_per_chip = 0U;
                    d_symbols_per_bit = 0;
                }
        }  // end QZSS
    else if (d_trk_parameters.system == 'S')
        {
            d_systemName = "SBAS";
            if (d_signal_type == "S1")
                {
                    d_signal_carrier_freq = SBAS_L1_FREQ_HZ;
                    d_code_period = SBAS_L1_CODE_PERIOD_S;
                    d_code_chip_rate = SBAS_L1_CODE_RATE_CPS;
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_code_length_chips = static_cast<int32_t>(SBAS_L1_CODE_LENGTH_CHIPS);
                    // SBAS has no pilot and no secondary code.
                    // FEC (rate-1/2, K=7) and bit-sync are handled by sbas_l1_telemetry_decoder_gs.
                    d_secondary = false;
                    d_trk_parameters.track_pilot = false;
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                    d_trk_parameters.y_intercept = 1.0;
                    // SBAS telemetry decoder handles preamble detection and Viterbi FEC.
                    // Set d_secondary_code_length to a non-zero value for buffer capacity.
                    // d_symbols_per_bit=1: each 1 ms correlation is forwarded directly;
                    // disables the GPS-style histogram bit synchronizer (wrong for SBAS).
                    d_secondary_code_length = 20U;                          // placeholder (not used with d_secondary=false)
                    d_secondary_code_string = GPS_CA_PREAMBLE_SYMBOLS_STR;  // placeholder
                    d_symbols_per_bit = 1;
                }
            else
                {
                    LOG(WARNING) << "Invalid Signal argument when instantiating tracking blocks";
                    std::cerr << "Invalid Signal argument when instantiating tracking blocks\n";
                    d_correlation_length_ms = 1;
                    d_secondary = false;
                    d_signal_carrier_freq = 0.0;
                    d_code_period = 0.0;
                    d_code_length_chips = 0;
                    d_code_samples_per_chip = 0U;
                    d_symbols_per_bit = 0;
                }
        }  // end SBAS
    else
        {
            LOG(WARNING) << "Invalid System argument when instantiating tracking blocks";
            std::cerr << "Invalid System argument when instantiating tracking blocks\n";
            d_correlation_length_ms = 1;
            d_secondary = false;
            d_signal_carrier_freq = 0.0;
            d_code_period = 0.0;
            d_code_length_chips = 0;
            d_code_samples_per_chip = 0U;
            d_symbols_per_bit = 0;
        }

    // The carrier phase is reported for the reference signal of the RINEX phase
    // alignment, which is the data component of the signals with a pilot. When
    // the pilot is tracked and the telemetry symbols are read from the
    // quadrature output of the data correlator, the data carrier is in
    // quadrature with the NCO: a quarter of a cycle is added here, and the
    // telemetry decoder resolves the remaining half cycle from the polarity of
    // the data symbols, as it does when the data component is tracked. Pilots
    // in phase or in antiphase with the data component (Galileo E1 and E6, GPS
    // L1C) only need the decoder's half cycle.
    if (d_trk_parameters.track_pilot &&
        (d_signal_type == "L5" || d_signal_type == "J5" || d_signal_type == "5X" || d_signal_type == "7X" || d_signal_type == "5D" ||
            (d_signal_type == "1D" && d_trk_parameters.b1c_prompt_use_data_q)))
        {
            d_ref_carrier_phase_offset_rad = HALF_PI;
        }
    else if (d_signal_type == "1S")
        {
            // The reference signal of GPS L1C is L1 C/A, whose carrier is a
            // quarter of a cycle behind the L1CD and L1CP ones (+1/4 cycle for
            // L1S, L1L and L1X in RINEX 3.05, Table A23)
            d_ref_carrier_phase_offset_rad = -HALF_PI;
        }
    else if (d_signal_type == "2S")
        {
            // The reference signal of GPS L2 is L2 P(Y), whose carrier is a
            // quarter of a cycle ahead of the L2C one (-1/4 cycle for L2S, L2L
            // and L2X in RINEX 3.05, Table A23). The shift is kept whatever the
            // L2C phasing flag of the CNAV message says (RINEX 4.02, Table A45,
            // note 1)
            d_ref_carrier_phase_offset_rad = HALF_PI;
        }

    // Initial code frequency basis of NCO
    d_code_freq_chips = d_code_chip_rate;

    // Initialize tracking  ==========================================
    d_code_loop_filter = Tracking_loop_filter(static_cast<float>(d_code_period), d_trk_parameters.dll_bw_hz, d_trk_parameters.dll_filter_order, false);
    d_carrier_loop_filter.set_params(d_trk_parameters.fll_bw_hz, d_trk_parameters.pll_bw_hz, d_trk_parameters.pll_filter_order);

    // Initialization of local code replica
    d_tracking_code.resize(static_cast<size_t>(d_code_samples_per_chip) * static_cast<size_t>(d_code_length_chips), 0.0);
    // correlator outputs (scalar)
    if (d_veml)
        {
            // Very-Early, Early, Prompt, Late, Very-Late
            d_n_correlator_taps = 5;
        }
    else
        {
            // Early, Prompt, Late
            d_n_correlator_taps = 3;
        }

    d_correlator_outs = volk_gnsssdr::vector<gr_complex>(d_n_correlator_taps);
    d_local_code_shift_chips = volk_gnsssdr::vector<float>(d_n_correlator_taps);
    // map memory pointers of correlator outputs
    if (d_veml)
        {
            d_Very_Early = &d_correlator_outs[0];
            d_Early = &d_correlator_outs[1];
            d_Prompt = &d_correlator_outs[2];
            d_Late = &d_correlator_outs[3];
            d_Very_Late = &d_correlator_outs[4];
            d_local_code_shift_chips[0] = -d_trk_parameters.very_early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
            d_local_code_shift_chips[1] = -d_trk_parameters.early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
            d_local_code_shift_chips[2] = 0.0;
            d_local_code_shift_chips[3] = d_trk_parameters.early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
            d_local_code_shift_chips[4] = d_trk_parameters.very_early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
            d_prompt_data_shift = &d_local_code_shift_chips[2];
        }
    else
        {
            d_Very_Early = nullptr;
            d_Early = &d_correlator_outs[0];
            d_Prompt = &d_correlator_outs[1];
            d_Late = &d_correlator_outs[2];
            d_Very_Late = nullptr;
            d_local_code_shift_chips[0] = -d_trk_parameters.early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
            d_local_code_shift_chips[1] = 0.0;
            d_local_code_shift_chips[2] = d_trk_parameters.early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
            d_prompt_data_shift = &d_local_code_shift_chips[1];
        }

    d_multicorrelator_cpu.init(static_cast<int>(2 * d_trk_parameters.vector_length), d_n_correlator_taps, d_trk_parameters.track_pilot);

    if (d_trk_parameters.extend_correlation_symbols > 1)
        {
            d_enable_extended_integration = true;
        }
    else
        {
            d_enable_extended_integration = false;
            d_trk_parameters.extend_correlation_symbols = 1;
        }

    // Enable Data component prompt correlator (slave to Pilot prompt) if tracking uses Pilot signal
    if (d_trk_parameters.track_pilot)
        {
            d_data_code.resize(static_cast<size_t>(d_code_samples_per_chip) * static_cast<size_t>(d_code_length_chips), 0.0);
        }

    // --- Initializations ---
    d_Prompt_circular_buffer.set_capacity(d_secondary_code_length);
    d_multicorrelator_cpu.set_high_dynamics_resampler(d_trk_parameters.high_dyn);

    // CN0 estimation and lock detector buffers
    d_Prompt_buffer = volk_gnsssdr::vector<gr_complex>(d_trk_parameters.cn0_samples);
    d_Prompt_Data = volk_gnsssdr::vector<gr_complex>(1);
    d_cn0_smoother = Exponential_Smoother();
    d_cn0_smoother.set_alpha(d_trk_parameters.cn0_smoother_alpha);
    d_cn0_smoother.set_min_value(static_cast<float>(d_trk_parameters.cn0_min));
    d_cn0_smoother.set_offset(0.0);

    if (d_code_period > 0.0)
        {
            d_cn0_smoother.set_samples_for_initialization(d_trk_parameters.cn0_smoother_samples / std::max(1, static_cast<int>(d_code_period * 1000.0)));
        }

    d_carrier_lock_test_smoother = Exponential_Smoother();
    d_carrier_lock_test_smoother.set_alpha(d_trk_parameters.carrier_lock_test_smoother_alpha);
    d_carrier_lock_test_smoother.set_min_value(-1.0);
    d_carrier_lock_test_smoother.set_offset(0.0);
    d_carrier_lock_test_smoother.set_samples_for_initialization(d_trk_parameters.carrier_lock_test_smoother_samples);

    clear_tracking_vars();

    if (d_trk_parameters.smoother_length > 0)
        {
            d_carr_ph_history.set_capacity(d_trk_parameters.smoother_length * 2);
            d_code_ph_history.set_capacity(d_trk_parameters.smoother_length * 2);
        }
    else
        {
            d_carr_ph_history.set_capacity(1);
            d_code_ph_history.set_capacity(1);
        }

    if (d_dump)
        {
            d_dump_filename = d_trk_parameters.dump_filename;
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
                    d_dump_filename = "trk_channel_";
                }
            // remove extension if any
            if (d_dump_filename.substr(1).find_last_of('.') != std::string::npos)
                {
                    d_dump_filename = d_dump_filename.substr(0, d_dump_filename.find_last_of('.'));
                }

            d_dump_filename = dump_path + fs::path::preferred_separator + d_dump_filename;
            // create directory
            if (!gnss_sdr_create_directory(dump_path))
                {
                    std::cerr << "GNSS-SDR cannot create dump files for the tracking block. Wrong permissions?\n";
                    d_dump = false;
                }
        }
    if (!d_trk_parameters.dump_socket.empty())
        {
            d_dump_socket = std::make_unique<Tracking_Dump_Socket_Sink>(d_trk_parameters.dump_socket,
                d_trk_parameters.system,
                d_trk_parameters.signal,
                d_trk_parameters.dump_socket_timeout_ms);
        }
    d_last_timetag_samplecounter = 0;
    d_timetag_waiting = false;
    set_tag_propagation_policy(TPP_DONT);  // no tag propagation, the time tag will be adjusted and regenerated in work()
    d_last_tow_received = std::make_shared<TOW_to_trk>();

    if (d_det.enabled())
        {
            if (d_trk_parameters.tow_to_trk)
                {
                    LOG(WARNING) << "tow_to_trk is ignored with GNSS-SDR.deterministic=true";
                    d_trk_parameters.tow_to_trk = false;
                }
            // Inputs needed beyond the progress: see forecast()
            d_det.require_span(2 * static_cast<uint64_t>(d_trk_parameters.vector_length));
        }
}


void dll_pll_veml_tracking::forecast(int noutput_items,
    gr_vector_int &ninput_items_required)
{
    if (noutput_items != 0)
        {
            ninput_items_required[0] = static_cast<int32_t>(d_trk_parameters.vector_length) * 2;
        }
}


void dll_pll_veml_tracking::msg_handler_telemetry_to_trk(const pmt::pmt_t &msg)
{
    {
        // Telemetry fault stamped with the sample of the offending symbol
        // (GNSS-SDR.deterministic=true). It takes effect a lookahead later.
        gr::thread::scoped_lock lock(d_setlock);
        if (d_det.take_fault(msg, this->nitems_read(0), d_state != 0, d_channel))
            {
                return;
            }
    }
    try
        {
            if (pmt::any_ref(msg).type().hash_code() == d_int_type_hash_code)
                {
                    const int tlm_event = wht::any_cast<int>(pmt::any_ref(msg));
                    if (tlm_event == 1)
                        {
                            gr::thread::scoped_lock lock(d_setlock);
                            DLOG(INFO) << "Telemetry fault received in ch " << this->d_channel;
                            d_force_loss_of_lock = true;
                        }
                }
            if (d_trk_parameters.tow_to_trk && pmt::any_ref(msg).type().hash_code() == d_tow_to_trk_type_hash_code)
                {
                    const auto tow_event = wht::any_cast<const std::shared_ptr<TOW_to_trk>>(pmt::any_ref(msg));
                    gr::thread::scoped_lock lock(d_setlock);
                    if (tow_event && d_acquisition_gnss_synchro != nullptr &&
                        tow_event->signal == d_signal_type &&
                        tow_event->channel == static_cast<int32_t>(d_channel) &&
                        tow_event->prn == d_acquisition_gnss_synchro->PRN)
                        {
                            d_last_tow_received = tow_event;
                        }
                }
        }
    catch (const wht::bad_any_cast &e)
        {
            LOG(WARNING) << "msg_handler_telemetry_to_trk Bad any_cast: " << e.what();
        }
    catch (std::exception &ex)
        {
            LOG(WARNING) << "msg_handler_telemetry_to_trk Bad any_cast: " << ex.what();
        }
}


void dll_pll_veml_tracking::start_tracking()
{
    gr::thread::scoped_lock l(d_setlock);
    // correct the code phase according to the delay between acq and trk
    d_acq_code_phase_samples = d_acquisition_gnss_synchro->Acq_delay_samples;
    d_acq_carrier_doppler_hz = d_acquisition_gnss_synchro->Acq_doppler_hz;
    d_acq_sample_stamp = d_acquisition_gnss_synchro->Acq_samplestamp_samples;
    d_tracking_time_start_sample = d_acq_sample_stamp;
    d_det.start(d_acq_sample_stamp);  // GNSS-SDR.deterministic=true

    d_carrier_doppler_hz = d_acq_carrier_doppler_hz;
    d_carrier_phase_step_rad = TWO_PI * d_carrier_doppler_hz / d_trk_parameters.fs_in;
    d_carrier_phase_rate_step_rad = 0.0;
    d_b1c_prelock_output_pending = false;
    d_carr_ph_history.clear();
    d_code_ph_history.clear();
    std::array<char, 3> Signal_{};
    Signal_[0] = d_acquisition_gnss_synchro->Signal[0];
    Signal_[1] = d_acquisition_gnss_synchro->Signal[1];
    Signal_[2] = d_acquisition_gnss_synchro->Signal[2];
    d_extend_correlation_symbols = d_trk_parameters.extend_correlation_symbols;

    if (d_systemName == "GPS" && d_signal_type == "1C")
        {
            gps_l1_ca_code_gen_float(d_tracking_code, d_acquisition_gnss_synchro->PRN, 0);
        }
    else if (d_systemName == "GPS" && d_signal_type == "2S")
        {
            gps_l2c_m_code_gen_float_cl_zeroed(d_tracking_code, d_acquisition_gnss_synchro->PRN);
        }
    else if (d_systemName == "GPS" && d_signal_type == "L5")
        {
            if (d_trk_parameters.track_pilot)
                {
                    gps_l5q_code_gen_float(d_tracking_code, d_acquisition_gnss_synchro->PRN);
                    gps_l5i_code_gen_float(d_data_code, d_acquisition_gnss_synchro->PRN);
                    d_Prompt_Data[0] = gr_complex(0.0, 0.0);
                    d_multicorrelator_cpu.set_data_code_and_prompt_tap(d_code_length_chips, d_data_code.data(), d_prompt_data_shift);
                }
            else
                {
                    gps_l5i_code_gen_float(d_tracking_code, d_acquisition_gnss_synchro->PRN);
                }
        }
    else if (d_systemName == "GPS" && d_signal_type == "1S")
        {
            if (d_trk_parameters.track_pilot)
                {
                    gps_l1c_code_gen_float(d_tracking_code, true, d_trk_parameters.tmboc, d_acquisition_gnss_synchro->PRN);
                    gps_l1c_code_gen_float(d_data_code, false, d_trk_parameters.tmboc, d_acquisition_gnss_synchro->PRN);
                    d_Prompt_Data[0] = gr_complex(0.0, 0.0);
                    d_multicorrelator_cpu.set_data_code_and_prompt_tap(d_code_samples_per_chip * d_code_length_chips, d_data_code.data(), d_prompt_data_shift);
                    d_secondary_code_string = gps_l1c_overlay_code(d_acquisition_gnss_synchro->PRN);
                }
            else
                {
                    gps_l1c_code_gen_float(d_tracking_code, false, d_trk_parameters.tmboc, d_acquisition_gnss_synchro->PRN);
                }
        }
    else if (d_systemName == "Galileo" && d_signal_type == "1B")
        {
            if (d_trk_parameters.track_pilot)
                {
                    const std::array<char, 3> pilot_signal = {{'1', 'C', '\0'}};
                    galileo_e1_code_gen_sinboc11_float(d_tracking_code, pilot_signal, d_acquisition_gnss_synchro->PRN);
                    galileo_e1_code_gen_sinboc11_float(d_data_code, Signal_, d_acquisition_gnss_synchro->PRN);
                    d_Prompt_Data[0] = gr_complex(0.0, 0.0);
                    d_multicorrelator_cpu.set_data_code_and_prompt_tap(d_code_samples_per_chip * d_code_length_chips, d_data_code.data(), d_prompt_data_shift);
                }
            else
                {
                    galileo_e1_code_gen_sinboc11_float(d_tracking_code, Signal_, d_acquisition_gnss_synchro->PRN);
                }
        }
    else if (d_systemName == "Galileo" && d_signal_type == "5X")
        {
            volk_gnsssdr::vector<gr_complex> aux_code(d_code_length_chips);
            const std::array<char, 3> signal_type_ = {{'5', 'X', '\0'}};
            galileo_e5_a_code_gen_complex_primary(aux_code, d_acquisition_gnss_synchro->PRN, signal_type_);
            if (d_trk_parameters.track_pilot)
                {
                    d_secondary_code_string = GALILEO_E5A_Q_SECONDARY_CODE[d_acquisition_gnss_synchro->PRN - 1];
                    for (int32_t i = 0; i < d_code_length_chips; i++)
                        {
                            d_tracking_code[i] = aux_code[i].imag();
                            d_data_code[i] = aux_code[i].real();  // the same because it is generated the full signal (E5aI + E5aQ)
                        }
                    d_Prompt_Data[0] = gr_complex(0.0, 0.0);
                    d_multicorrelator_cpu.set_data_code_and_prompt_tap(d_code_length_chips, d_data_code.data(), d_prompt_data_shift);
                }
            else
                {
                    for (int32_t i = 0; i < d_code_length_chips; i++)
                        {
                            d_tracking_code[i] = aux_code[i].real();
                        }
                }
        }
    else if (d_systemName == "Galileo" && d_signal_type == "7X")
        {
            volk_gnsssdr::vector<gr_complex> aux_code(d_code_length_chips);
            const std::array<char, 3> signal_type_ = {{'7', 'X', '\0'}};
            galileo_e5_b_code_gen_complex_primary(aux_code, d_acquisition_gnss_synchro->PRN, signal_type_);
            if (d_trk_parameters.track_pilot)
                {
                    d_secondary_code_string = GALILEO_E5B_Q_SECONDARY_CODE[d_acquisition_gnss_synchro->PRN - 1];
                    for (int32_t i = 0; i < d_code_length_chips; i++)
                        {
                            d_tracking_code[i] = aux_code[i].imag();
                            d_data_code[i] = aux_code[i].real();  // the same because it is generated the full signal (E5bI + E5bsQ)
                        }
                    d_Prompt_Data[0] = gr_complex(0.0, 0.0);
                    d_multicorrelator_cpu.set_data_code_and_prompt_tap(d_code_length_chips, d_data_code.data(), d_prompt_data_shift);
                }
            else
                {
                    for (int32_t i = 0; i < d_code_length_chips; i++)
                        {
                            d_tracking_code[i] = aux_code[i].real();
                        }
                }
        }
    else if (d_systemName == "Galileo" && d_signal_type == "E6")
        {
            if (d_trk_parameters.track_pilot)
                {
                    d_secondary_code_string = galileo_e6_c_secondary_code(d_acquisition_gnss_synchro->PRN);
                    galileo_e6_b_code_gen_float_primary(d_data_code, d_acquisition_gnss_synchro->PRN);
                    galileo_e6_c_code_gen_float_primary(d_tracking_code, d_acquisition_gnss_synchro->PRN);
                    d_Prompt_Data[0] = gr_complex(0.0, 0.0);
                    d_multicorrelator_cpu.set_data_code_and_prompt_tap(d_code_samples_per_chip * d_code_length_chips, d_data_code.data(), d_prompt_data_shift);
                }
            else
                {
                    galileo_e6_b_code_gen_float_primary(d_tracking_code, d_acquisition_gnss_synchro->PRN);
                }
        }
    else if (d_systemName == "Beidou" && d_signal_type == "B1")
        {
            beidou_b1i_code_gen_float(d_tracking_code, d_acquisition_gnss_synchro->PRN, 0);
            // GEO Satellites use different secondary code
            if ((d_acquisition_gnss_synchro->PRN > 0 && d_acquisition_gnss_synchro->PRN < 6) || (d_acquisition_gnss_synchro->PRN > 58))
                {
                    d_symbols_per_bit = BEIDOU_B1I_GEO_TELEMETRY_SYMBOLS_PER_BIT;  // todo: enable after fixing beidou symbol synchronization
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_secondary = false;
                    d_trk_parameters.track_pilot = false;
                    // set the preamble in the secondary code acquisition
                    d_secondary_code_length = static_cast<uint32_t>(BEIDOU_B1I_GEO_PREAMBLE_LENGTH_SYMBOLS);
                    d_secondary_code_string = BEIDOU_B1I_GEO_PREAMBLE_SYMBOLS_STR;
                    d_data_secondary_code_length = 0;
                    d_Prompt_circular_buffer.set_capacity(d_secondary_code_length);
                    if (d_extend_correlation_symbols > BEIDOU_B1I_GEO_TELEMETRY_SYMBOLS_PER_BIT)
                        {
                            d_extend_correlation_symbols = BEIDOU_B1I_GEO_TELEMETRY_SYMBOLS_PER_BIT;
                        }
                }
            else
                {
                    d_symbols_per_bit = BEIDOU_B1I_TELEMETRY_SYMBOLS_PER_BIT;  // todo: enable after fixing beidou symbol synchronization
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_secondary = true;
                    d_trk_parameters.track_pilot = false;
                    // synchronize and remove data secondary code
                    d_secondary_code_length = static_cast<uint32_t>(BEIDOU_B1I_SECONDARY_CODE_LENGTH);
                    d_secondary_code_string = BEIDOU_B1I_SECONDARY_CODE_STR;
                    d_data_secondary_code_length = static_cast<uint32_t>(BEIDOU_B1I_SECONDARY_CODE_LENGTH);
                    d_data_secondary_code_string = BEIDOU_B1I_SECONDARY_CODE_STR;
                    d_Prompt_circular_buffer.set_capacity(d_secondary_code_length);
                }
        }
    else if (d_systemName == "Beidou" && d_signal_type == "1D")
        {
            const int32_t prn_index = static_cast<int32_t>(d_acquisition_gnss_synchro->PRN) - 1;
            const auto b1c_replica_fs = static_cast<int32_t>(d_code_samples_per_chip * BEIDOU_B1C_CODE_RATE_CPS);
            if (d_trk_parameters.track_pilot)
                {
                    const std::array<char, 3> pilot_signal = {{'1', 'P', '\0'}};
                    // Pilot BOC(1,1) for the real multicorrelator (QMBOC is acquisition-only).
                    beidou_b1c_code_gen_float_sampled(
                        d_tracking_code, pilot_signal, d_trk_parameters.qmboc,
                        d_acquisition_gnss_synchro->PRN, b1c_replica_fs, 0, false);
                    beidou_b1c_code_gen_float_sampled(
                        d_data_code, Signal_, d_trk_parameters.qmboc,
                        d_acquisition_gnss_synchro->PRN, b1c_replica_fs, 0, false);
                    d_Prompt_Data[0] = gr_complex(0.0, 0.0);
                    d_multicorrelator_cpu.set_data_code_and_prompt_tap(
                        d_code_samples_per_chip * d_code_length_chips, d_data_code.data(), d_prompt_data_shift);
                    d_secondary_code_string = BEIDOU_B1C_PILOT_SECONDARY_CODE[prn_index];
                }
            else
                {
                    beidou_b1c_code_gen_float_sampled(
                        d_tracking_code, Signal_, d_trk_parameters.qmboc,
                        d_acquisition_gnss_synchro->PRN, b1c_replica_fs, 0, false);
                }
        }

    else if (d_systemName == "Beidou" && d_signal_type == "5D")
        {
            if (d_trk_parameters.track_pilot)
                {
                    beidou_b2a_pilot_code_gen_float(d_tracking_code, d_acquisition_gnss_synchro->PRN, 0);
                    beidou_b2a_data_code_gen_float(d_data_code, d_acquisition_gnss_synchro->PRN, 0);
                    d_Prompt_Data[0] = gr_complex(0.0, 0.0);
                    d_multicorrelator_cpu.set_data_code_and_prompt_tap(
                        d_code_samples_per_chip * d_code_length_chips, d_data_code.data(), d_prompt_data_shift);
                    d_secondary_code_string = beidou_b2a_pilot_secondary_code(d_acquisition_gnss_synchro->PRN);
                    d_secondary_code_length = static_cast<uint32_t>(BEIDOU_B2A_PILOT_SECONDARY_CODE_LENGTH);
                }
            else
                {
                    beidou_b2a_data_code_gen_float(d_tracking_code, d_acquisition_gnss_synchro->PRN, 0);
                }
        }

    else if (d_systemName == "Beidou" && d_signal_type == "B3")
        {
            beidou_b3i_code_gen_float(d_tracking_code, d_acquisition_gnss_synchro->PRN, 0);
            // Update secondary code settings for geo satellites
            if ((d_acquisition_gnss_synchro->PRN > 0 && d_acquisition_gnss_synchro->PRN < 6) || (d_acquisition_gnss_synchro->PRN > 58))
                {
                    d_symbols_per_bit = BEIDOU_B3I_GEO_TELEMETRY_SYMBOLS_PER_BIT;  // todo: enable after fixing beidou symbol synchronization
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_secondary = false;
                    d_trk_parameters.track_pilot = false;
                    // set the preamble in the secondary code acquisition
                    d_secondary_code_length = static_cast<uint32_t>(BEIDOU_B3I_GEO_PREAMBLE_LENGTH_SYMBOLS);
                    d_secondary_code_string = BEIDOU_B3I_GEO_PREAMBLE_SYMBOLS_STR;
                    d_data_secondary_code_length = 0;
                    d_Prompt_circular_buffer.set_capacity(d_secondary_code_length);
                    if (d_extend_correlation_symbols > BEIDOU_B3I_GEO_TELEMETRY_SYMBOLS_PER_BIT)
                        {
                            d_extend_correlation_symbols = BEIDOU_B3I_GEO_TELEMETRY_SYMBOLS_PER_BIT;
                        }
                }
            else
                {
                    d_symbols_per_bit = BEIDOU_B3I_TELEMETRY_SYMBOLS_PER_BIT;  // todo: enable after fixing beidou symbol synchronization
                    d_correlation_length_ms = 1;
                    d_code_samples_per_chip = 1;
                    d_secondary = true;
                    d_trk_parameters.track_pilot = false;
                    // synchronize and remove data secondary code
                    d_secondary_code_length = static_cast<uint32_t>(BEIDOU_B3I_SECONDARY_CODE_LENGTH);
                    d_secondary_code_string = BEIDOU_B3I_SECONDARY_CODE_STR;
                    d_data_secondary_code_length = static_cast<uint32_t>(BEIDOU_B3I_SECONDARY_CODE_LENGTH);
                    d_data_secondary_code_string = BEIDOU_B3I_SECONDARY_CODE_STR;
                    d_Prompt_circular_buffer.set_capacity(d_secondary_code_length);
                }
        }
    else if (d_systemName == "Glonass")
        {
            if (d_signal_type == "1G")
                {
                    glonass_l1_ca_code_gen_float(d_tracking_code, 0);
                    d_cfo_frequency_hz = (DFRQ1_GLO * GLONASS_PRN.at(d_acquisition_gnss_synchro->PRN));
                }
            else  // 2G
                {
                    glonass_l2_ca_code_gen_float(d_tracking_code, 0);
                    d_cfo_frequency_hz = (DFRQ2_GLO * GLONASS_PRN.at(d_acquisition_gnss_synchro->PRN));
                }
            d_carrier_phase_step_rad = TWO_PI * (d_cfo_frequency_hz + d_carrier_doppler_hz) / static_cast<double>(d_trk_parameters.fs_in);
            d_cfo_phase_step_rad = TWO_PI * d_cfo_frequency_hz / static_cast<double>(d_trk_parameters.fs_in);
            d_symbols_per_bit = GLONASS_GNAV_TELEMETRY_SYMBOLS_PER_BIT;
            d_correlation_length_ms = 1;
            d_code_samples_per_chip = 1;
            d_secondary = false;
            d_trk_parameters.track_pilot = false;
            // set the preamble in the secondary code acquisition
            d_secondary_code_length = static_cast<uint32_t>(GLONASS_GNAV_PREAMBLE_LENGTH_SYMBOLS);
            d_secondary_code_string = GLONASS_GNAV_PREAMBLE_STR;
            d_data_secondary_code_length = 0;
            d_Prompt_circular_buffer.set_capacity(d_secondary_code_length);
            if (d_extend_correlation_symbols > GLONASS_GNAV_TELEMETRY_SYMBOLS_PER_BIT)
                {
                    d_extend_correlation_symbols = GLONASS_GNAV_TELEMETRY_SYMBOLS_PER_BIT;
                }
        }
    else if (d_systemName == "QZSS" && d_signal_type == "J1")
        {
            qzss_l1_code_gen_float(d_tracking_code, d_acquisition_gnss_synchro->PRN);
            if (qzss_l1_code_is_boc(d_acquisition_gnss_synchro->PRN))
                {
                    // L1 C/B is BOC(1,1)-modulated: normalize the DLL discriminator
                    // with the sinBOC(1,1) correlation function, as done for Galileo E1
                    d_trk_parameters.slope = static_cast<float>(-CalculateSlopeAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc));
                    d_trk_parameters.y_intercept = static_cast<float>(GetYInterceptAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc));
                    if (d_trk_parameters.spc > 0.33F)
                        {
                            LOG(WARNING) << "early_late_space_chips = " << d_trk_parameters.spc
                                         << " places the correlators outside the BOC(1,1) main peak while tracking QZSS L1 C/B PRN "
                                         << d_acquisition_gnss_synchro->PRN << "; consider a value below 0.33";
                        }
                }
            else
                {
                    // L1 C/A is BPSK: triangular correlation function
                    d_trk_parameters.slope = 1.0;
                    d_trk_parameters.y_intercept = 1.0;
                }
        }
    else if (d_systemName == "QZSS" && d_signal_type == "J5")
        {
            if (d_trk_parameters.track_pilot)
                {
                    qzss_l5q_code_gen_float(d_tracking_code, d_acquisition_gnss_synchro->PRN);
                    qzss_l5i_code_gen_float(d_data_code, d_acquisition_gnss_synchro->PRN);
                    d_Prompt_Data[0] = gr_complex(0.0, 0.0);
                    d_multicorrelator_cpu.set_data_code_and_prompt_tap(d_code_length_chips, d_data_code.data(), d_prompt_data_shift);
                }
            else
                {
                    qzss_l5i_code_gen_float(d_tracking_code, d_acquisition_gnss_synchro->PRN);
                }
        }
    else if (d_systemName == "SBAS" && d_signal_type == "S1")
        {
            sbas_l1_code_gen_float(d_tracking_code, d_acquisition_gnss_synchro->PRN);
        }

    d_multicorrelator_cpu.set_local_code_and_taps(d_code_samples_per_chip * d_code_length_chips, d_tracking_code.data(), d_local_code_shift_chips.data());
    std::fill_n(d_correlator_outs.begin(), d_n_correlator_taps, gr_complex(0.0, 0.0));

    d_carrier_lock_fail_counter = 0;
    d_code_lock_fail_counter = 0;
    d_force_loss_of_lock = false;
    d_rem_code_phase_samples = 0.0;
    d_rem_carr_phase_rad = 0.0;
    d_rem_code_phase_chips = 0.0;
    d_acc_carrier_phase_rad = 0.0;
    d_carrier_phase_discontinuity = true;  // the carrier phase ambiguity starts again
    d_cn0_estimation_counter = 0;
    d_carrier_lock_test = 1.0;
    d_CN0_SNV_dB_Hz = 0.0;

    if (d_veml)
        {
            d_local_code_shift_chips[0] = -d_trk_parameters.very_early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
            d_local_code_shift_chips[1] = -d_trk_parameters.early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
            d_local_code_shift_chips[3] = d_trk_parameters.early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
            d_local_code_shift_chips[4] = d_trk_parameters.very_early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
        }
    else
        {
            d_local_code_shift_chips[0] = -d_trk_parameters.early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
            d_local_code_shift_chips[2] = d_trk_parameters.early_late_space_chips * static_cast<float>(d_code_samples_per_chip);
        }

    d_current_correlation_time_s = d_code_period;

    // Initialize tracking  ==========================================
    d_pll_bw_hz = d_pll_tgt_bw_hz = d_trk_parameters.pll_bw_hz;
    d_dll_bw_hz = d_dll_tgt_bw_hz = d_trk_parameters.dll_bw_hz;
    d_carrier_loop_filter.set_params(d_trk_parameters.fll_bw_hz, d_pll_bw_hz, d_trk_parameters.pll_filter_order);
    d_code_loop_filter.set_noise_bandwidth(d_dll_bw_hz);
    d_code_loop_filter.set_update_interval(static_cast<float>(d_code_period));
    // DLL/PLL filter initialization
    d_carrier_loop_filter.initialize(static_cast<float>(d_acq_carrier_doppler_hz));  // initialize the carrier filter
    d_code_loop_filter.initialize();                                                 // initialize the code filter

    // DEBUG OUTPUT
    std::cout << "Tracking of " << d_systemName << " " << d_signal_pretty_name << " signal started on channel " << d_channel << " for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN) << '\n';
    DLOG(INFO) << "Starting tracking of satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN) << " on channel " << d_channel;

    // enable tracking pull-in
    d_state = 1;
    d_cloop = true;
    d_pull_in_transitory = true;
    d_Prompt_circular_buffer.clear();
    d_corrected_doppler = false;
    d_acc_carrier_phase_initialized = false;
    configure_bit_synchronizer();
}


dll_pll_veml_tracking::~dll_pll_veml_tracking()
{
    if (d_dump_file.is_open())
        {
            try
                {
                    d_dump_file.close();
                }
            catch (const std::exception &ex)
                {
                    LOG(WARNING) << "Exception in Tracking block destructor: " << ex.what();
                }
        }
    if (d_dump_mat)
        {
            try
                {
                    save_matfile();
                }
            catch (const std::exception &ex)
                {
                    LOG(WARNING) << "Error saving the .mat file: " << ex.what();
                }
        }
    try
        {
            d_multicorrelator_cpu.free();
        }
    catch (const std::exception &ex)
        {
            LOG(WARNING) << "Exception in Tracking block destructor: " << ex.what();
        }
}


bool dll_pll_veml_tracking::acquire_secondary()
{
    // ******* preamble correlation ********
    // Differential (delta-phase) demodulation instead of an absolute sign detector: each bit
    // is decided from the phase change between consecutive Prompt symbols rather than from the
    // sign of the I arm, so this does not require the PLL to have reached absolute phase lock --
    // only that phase drift between two consecutive symbols stays under +-90 deg, i.e. that the
    // FLL/DLL has the frequency and code roughly right (see the d_pull_in_transitory clearing
    // check in general_work(), which is the only precondition left). This lets bit/secondary-code
    // sync start as soon as pull-in clears instead of waiting on d_carrier_lock_test.
    //
    // Re{s[i] * conj(s[i-1])} = |s[i]| * |s[i-1]| * cos(delta_phase): negative means |delta_phase|
    // > 90 deg, i.e. the data bit flipped between symbol i-1 and i.
    //
    // The first bit is an arbitrary reference. After synchronization, anchor the
    // polarity flag to the last Prompt, closest in phase to the following symbols.
    std::vector<bool> reconstructed_bit(d_secondary_code_length);
    reconstructed_bit[0] = false;
    for (uint32_t i = 1; i < d_secondary_code_length; i++)
        {
            const bool bit_flipped = (d_Prompt_circular_buffer[i] * std::conj(d_Prompt_circular_buffer[i - 1])).real() < 0.0;
            reconstructed_bit[i] = (reconstructed_bit[i - 1] != bit_flipped);
        }

    int32_t corr_value = 0;
    for (uint32_t i = 0; i < d_secondary_code_length; i++)
        {
            if (!reconstructed_bit[i])
                {
                    if (d_secondary_code_string[i] == '0')
                        {
                            corr_value++;
                        }
                    else
                        {
                            corr_value--;
                        }
                }
            else
                {
                    if (d_secondary_code_string[i] == '0')
                        {
                            corr_value--;
                        }
                    else
                        {
                            corr_value++;
                        }
                }
        }

    auto lock_threshold = static_cast<int32_t>(d_secondary_code_length);
    if (d_systemName == "GPS" && d_signal_type == "1S")
        {
            // The L1CO overlay codes are truncated 2047-chip m-sequences: their
            // off-peak correlation over 1800 chips is far below this threshold,
            // which tolerates a few differential demodulation errors
            lock_threshold = static_cast<int32_t>(std::lround(GPS_L1C_OVERLAY_LOCK_RATIO * static_cast<float>(d_secondary_code_length)));
        }
    if (d_systemName == "Beidou" && d_signal_type == "1D")
        {
            const float ratio = std::min(std::max(d_trk_parameters.b1c_secondary_lock_ratio, 0.5F), 1.0F);
            lock_threshold = std::max(1, static_cast<int32_t>(std::lround(
                                             ratio * static_cast<float>(d_secondary_code_length))));
        }

    if (abs(corr_value) >= lock_threshold)
        {
            const bool last_symbol_negative = d_Prompt_circular_buffer.back().real() < 0.0F;
            const bool reconstructed_last_negative = !reconstructed_bit.back();
            const bool invert_reconstruction = last_symbol_negative != reconstructed_last_negative;
            d_Flag_PLL_180_deg_phase_locked = (corr_value < 0) != invert_reconstruction;
            return true;
        }

    return false;
}


bool dll_pll_veml_tracking::cn0_and_tracking_lock_status(double coh_integration_time_s)
{
    // ####### CN0 ESTIMATION AND LOCK DETECTORS ######
    if (d_cn0_estimation_counter < d_trk_parameters.cn0_samples)
        {
            // fill buffer with prompt correlator output values
            d_Prompt_buffer[d_cn0_estimation_counter] = d_P_accu;
            d_cn0_estimation_counter++;
            return true;
        }

    d_Prompt_buffer[d_cn0_estimation_counter % d_trk_parameters.cn0_samples] = d_P_accu;
    d_cn0_estimation_counter++;
    // Code lock indicator
    const float d_CN0_SNV_dB_Hz_raw = cn0_m2m4_estimator(d_Prompt_buffer.data(), d_trk_parameters.cn0_samples, static_cast<float>(coh_integration_time_s));
    d_CN0_SNV_dB_Hz = d_cn0_smoother.smooth(d_CN0_SNV_dB_Hz_raw);
    // Carrier lock indicator
    d_carrier_lock_test = d_carrier_lock_test_smoother.smooth(carrier_lock_detector(&d_P_accu, 1));
    // Loss of lock detection
    if (!d_pull_in_transitory)
        {
            if (d_carrier_lock_test < d_carrier_lock_threshold)
                {
                    d_carrier_lock_fail_counter++;
                }
            else
                {
                    if (d_carrier_lock_fail_counter > 0)
                        {
                            d_carrier_lock_fail_counter--;
                        }
                }

            if (d_CN0_SNV_dB_Hz < d_trk_parameters.cn0_min)
                {
                    d_code_lock_fail_counter++;
                }
            else
                {
                    if (d_code_lock_fail_counter > 0)
                        {
                            d_code_lock_fail_counter--;
                        }
                }
        }
    if (d_force_loss_of_lock || d_carrier_lock_fail_counter > d_trk_parameters.max_carrier_lock_fail || d_code_lock_fail_counter > d_trk_parameters.max_code_lock_fail)
        {
            std::cout << "Loss of lock in channel " << d_channel << ", satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN) << " !\n";
            LOG(INFO) << "Loss of lock in channel " << d_channel << ", satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN)
                      << " (carrier_lock_fail_counter:" << d_carrier_lock_fail_counter
                      << " code_lock_fail_counter : " << d_code_lock_fail_counter
                      << (d_force_loss_of_lock ? " forced" : "") << ")";
            if (d_det.enabled())
                {
                    // raised by general_work(), without the lock held
                    d_det.raise_loss(this->nitems_read(0));
                }
            else
                {
                    this->message_port_pub(pmt::mp("events"), pmt::from_long(3));  // 3 -> loss of lock
                }
            flush_dump_socket();
            d_carrier_lock_fail_counter = 0;
            d_code_lock_fail_counter = 0;
            d_force_loss_of_lock = false;
            return false;
        }
    return true;
}


// correlation requires:
// - updated remnant carrier phase in radians (rem_carr_phase_rad)
// - updated remnant code phase in samples (d_rem_code_phase_samples)
// - d_code_freq_chips
// - d_carrier_doppler_hz
void dll_pll_veml_tracking::do_correlation_step(const gr_complex *input_samples)
{
    // ################# CARRIER WIPEOFF AND CORRELATORS ##############################
    // perform carrier wipe-off and compute Early, Prompt and Late correlation
    if (d_trk_parameters.track_pilot)
        {
            d_multicorrelator_cpu.set_input_output_vectors(d_correlator_outs.data(), d_Prompt_Data.data(), input_samples);
            d_multicorrelator_cpu.Carrier_wipeoff_multicorrelator_resampler_with_data_prompt(
                d_rem_carr_phase_rad,
                static_cast<float>(d_carrier_phase_step_rad), static_cast<float>(d_carrier_phase_rate_step_rad),
                static_cast<float>(d_rem_code_phase_chips) * static_cast<float>(d_code_samples_per_chip),
                static_cast<float>(d_code_phase_step_chips) * static_cast<float>(d_code_samples_per_chip),
                static_cast<float>(d_code_phase_rate_step_chips) * static_cast<float>(d_code_samples_per_chip),
                d_trk_parameters.vector_length);
        }
    else
        {
            d_multicorrelator_cpu.set_input_output_vectors(d_correlator_outs.data(), input_samples);
            d_multicorrelator_cpu.Carrier_wipeoff_multicorrelator_resampler(
                d_rem_carr_phase_rad,
                static_cast<float>(d_carrier_phase_step_rad), static_cast<float>(d_carrier_phase_rate_step_rad),
                static_cast<float>(d_rem_code_phase_chips) * static_cast<float>(d_code_samples_per_chip),
                static_cast<float>(d_code_phase_step_chips) * static_cast<float>(d_code_samples_per_chip),
                static_cast<float>(d_code_phase_rate_step_chips) * static_cast<float>(d_code_samples_per_chip),
                d_trk_parameters.vector_length);
        }
}


void dll_pll_veml_tracking::run_dll_pll()
{
    // ################## PLL ##########################################################
    // PLL discriminator
    if (d_cloop)
        {
            // Costas loop discriminator, insensitive to 180 deg phase transitions
            d_carr_phase_error_hz = pll_cloop_two_quadrant_atan(d_P_accu) / TWO_PI;
        }
    else
        {
            // Secondary code acquired. No symbols transition should be present in the signal
            if (d_trk_parameters.keep_phase_at_secondary_lock && !d_Flag_PLL_180_deg_phase_locked)
                {
                    // the wiped-off pilot comes out negative at the phase the Costas loop
                    // held; take it with that sign instead of pulling the carrier half a cycle
                    d_carr_phase_error_hz = pll_four_quadrant_atan(-d_P_accu) / TWO_PI;
                }
            else
                {
                    d_carr_phase_error_hz = pll_four_quadrant_atan(d_P_accu) / TWO_PI;
                }
        }

    if ((d_pull_in_transitory == true && d_trk_parameters.enable_fll_pull_in == true) || d_trk_parameters.enable_fll_steady_state)
        {
            // FLL discriminator
            // d_carr_freq_error_hz = fll_four_quadrant_atan(d_P_accu_old, d_P_accu, 0, d_current_correlation_time_s) / TWO_PI;
            d_carr_freq_error_hz = fll_diff_atan(d_P_accu_old, d_P_accu, 0, d_current_correlation_time_s) / TWO_PI;

            d_P_accu_old = d_P_accu;
            // std::cout << "d_carr_freq_error_hz: " << d_carr_freq_error_hz << '\n';
            // Carrier discriminator filter
            if ((d_pull_in_transitory == true && d_trk_parameters.enable_fll_pull_in == true))
                {
                    // pure FLL, disable PLL
                    d_carr_error_filt_hz = d_carrier_loop_filter.get_carrier_error(static_cast<float>(d_carr_freq_error_hz), 0.0F, static_cast<float>(d_current_correlation_time_s));
                }
            else
                {
                    // FLL-aided PLL
                    d_carr_error_filt_hz = d_carrier_loop_filter.get_carrier_error(static_cast<float>(d_carr_freq_error_hz), static_cast<float>(d_carr_phase_error_hz), static_cast<float>(d_current_correlation_time_s));
                }
        }
    else
        {
            // Carrier discriminator filter
            d_carr_error_filt_hz = d_carrier_loop_filter.get_carrier_error(0, static_cast<float>(d_carr_phase_error_hz), static_cast<float>(d_current_correlation_time_s));
        }

    // New carrier Doppler frequency estimation
    d_carrier_doppler_hz = d_carr_error_filt_hz;

    //    std::cout << "d_carrier_doppler_hz: " << d_carrier_doppler_hz << '\n';
    //    std::cout << "d_CN0_SNV_dB_Hz: " << this->d_CN0_SNV_dB_Hz << '\n';

    // ################## DLL ##########################################################
    // DLL discriminator
    if (d_veml)
        {
            d_code_error_chips = dll_nc_vemlp_normalized(d_VE_accu, d_E_accu, d_L_accu, d_VL_accu);  // [chips/Ti]
        }
    else
        {
            d_code_error_chips = dll_nc_e_minus_l_normalized(d_E_accu, d_L_accu, d_trk_parameters.spc, d_trk_parameters.slope, d_trk_parameters.y_intercept);  // [chips/Ti]
        }
    // Code discriminator filter
    d_code_error_filt_chips = d_code_loop_filter.apply(static_cast<float>(d_code_error_chips));  // [chips/second]
    // New code Doppler frequency estimation
    d_code_freq_chips = d_code_chip_rate - d_code_error_filt_chips;
    if (d_trk_parameters.carrier_aiding)
        {
            d_code_freq_chips += d_carrier_doppler_hz * d_code_chip_rate / d_signal_carrier_freq;
        }

    // Experimental: detect Carrier Doppler vs. Code Doppler incoherence and correct the Carrier Doppler
    if (d_trk_parameters.enable_doppler_correction == true)
        {
            if (d_pull_in_transitory == false && d_corrected_doppler == false)
                {
                    d_dll_filt_history.push_back(static_cast<float>(d_code_error_filt_chips));

                    if (d_dll_filt_history.full())
                        {
                            const float avg_code_error_chips_s = static_cast<float>(std::accumulate(d_dll_filt_history.begin(), d_dll_filt_history.end(), 0.0)) / static_cast<float>(d_dll_filt_history.capacity());
                            if (std::fabs(avg_code_error_chips_s) > 1.0)
                                {
                                    const float carrier_doppler_error_hz = static_cast<float>(d_signal_carrier_freq) * avg_code_error_chips_s / static_cast<float>(d_code_chip_rate);
                                    LOG(INFO) << "Detected and corrected carrier doppler error: " << carrier_doppler_error_hz << " [Hz] on sat " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN);
                                    d_carrier_loop_filter.initialize(static_cast<float>(d_carrier_doppler_hz) - carrier_doppler_error_hz);
                                    d_corrected_doppler = true;
                                }
                            d_dll_filt_history.clear();
                        }
                }
        }
}


void dll_pll_veml_tracking::check_carrier_phase_coherent_initialization()
{
    if (d_acc_carrier_phase_initialized == false)
        {
            d_acc_carrier_phase_rad = -(d_rem_carr_phase_rad + d_ref_carrier_phase_offset_rad);
            d_acc_carrier_phase_initialized = true;
            d_carrier_phase_discontinuity = true;  // the carrier phase ambiguity starts again
        }
}


void dll_pll_veml_tracking::clear_tracking_vars()
{
    std::fill_n(d_correlator_outs.begin(), d_n_correlator_taps, gr_complex(0.0, 0.0));
    if (d_trk_parameters.track_pilot)
        {
            d_Prompt_Data[0] = gr_complex(0.0, 0.0);
            d_P_data_accu = gr_complex(0.0, 0.0);
        }
    d_P_accu_old = gr_complex(0.0, 0.0);
    d_carr_phase_error_hz = 0.0;
    d_carr_freq_error_hz = 0.0;
    d_carr_error_filt_hz = 0.0;
    d_code_error_chips = 0.0;
    d_code_error_filt_chips = 0.0;
    d_current_symbol = 0;
    d_current_data_symbol = 0;
    d_b1c_prelock_output_pending = false;
    d_Prompt_circular_buffer.clear();
    d_carrier_phase_rate_step_rad = 0.0;
    d_code_phase_rate_step_chips = 0.0;
    d_tow_from_telemetry_ms = 0ULL;
    d_wn_from_telemetry = 0;
    d_carr_ph_history.clear();
    d_code_ph_history.clear();
    d_bit_sync.reset();
    d_wait_for_bit_edge = false;
    d_bit_sync_target_epoch = 0;
}


void dll_pll_veml_tracking::configure_bit_synchronizer()
{
    d_wait_for_bit_edge = false;
    d_bit_sync_target_epoch = 0;
    d_use_histogram_bit_sync = (!d_secondary && d_symbols_per_bit > 1) && (d_systemName != "Glonass");  // Glonass uses Manchester coding
    if (!d_use_histogram_bit_sync)
        {
            d_bit_sync.reset();
            return;
        }

    HistogramBitSynchronizer::Config cfg;
    cfg.bit_period_ms = d_symbols_per_bit * d_correlation_length_ms;
    cfg.epoch_ms = d_correlation_length_ms;
    cfg.min_events_for_lock = d_trk_parameters.bs_min_events_for_lock;
    cfg.stable_best_required = d_trk_parameters.bs_stable_best_required;
    cfg.dominance_ratio = d_trk_parameters.bs_dominance_ratio;
    cfg.runner_up_margin = d_trk_parameters.bs_runner_up_margin;
    cfg.min_prompt_mag = d_trk_parameters.bs_min_prompt_mag;
    cfg.transition_window_epochs = d_trk_parameters.bs_transition_window_epochs;
    cfg.transition_confidence = d_trk_parameters.bs_transition_confidence;
    cfg.tentative_events_required = d_trk_parameters.bs_tentative_events_required;
    cfg.use_phase_dot_detector = d_trk_parameters.bs_use_phase_dot_detector;
    d_bit_sync = HistogramBitSynchronizer(cfg);
    d_bit_sync.reset();
}


void dll_pll_veml_tracking::update_tracking_vars(bool estimate_rate)
{
    if (!estimate_rate)
        {
            // Deliberate scan bin changes are not physical carrier/code dynamics.
            d_carr_ph_history.clear();
            d_code_ph_history.clear();
            d_carrier_phase_rate_step_rad = 0.0;
            d_code_phase_rate_step_chips = 0.0;
        }
    d_T_chip_seconds = 1.0 / d_code_freq_chips;
    d_T_prn_seconds = d_T_chip_seconds * static_cast<double>(d_code_length_chips);

    // ################## CARRIER AND CODE NCO BUFFER ALIGNMENT #######################
    // keep alignment parameters for the next input buffer
    // Compute the next buffer length based in the new period of the PRN sequence and the code phase error estimation
    d_T_prn_samples = d_T_prn_seconds * d_trk_parameters.fs_in;
    d_K_blk_samples = d_T_prn_samples + d_rem_code_phase_samples;
    d_current_prn_length_samples = static_cast<int32_t>(std::floor(d_K_blk_samples));  // round to a discrete number of samples

    // ################### PLL COMMANDS #################################################
    // carrier phase step (NCO phase increment per sample) [rads/sample]
    d_carrier_phase_step_rad = TWO_PI * (d_carrier_doppler_hz + d_cfo_frequency_hz) / d_trk_parameters.fs_in;
    // carrier phase rate step (NCO phase increment rate per sample) [rads/sample^2]
    if (d_trk_parameters.high_dyn && estimate_rate)
        {
            d_carr_ph_history.push_back(std::pair<double, double>(d_carrier_phase_step_rad, static_cast<double>(d_current_prn_length_samples)));
            if (d_carr_ph_history.full())
                {
                    double tmp_cp1 = 0.0;
                    double tmp_cp2 = 0.0;
                    double tmp_samples = 0.0;
                    for (unsigned int k = 0; k < d_trk_parameters.smoother_length; k++)
                        {
                            tmp_cp1 += d_carr_ph_history[k].first;
                            tmp_cp2 += d_carr_ph_history[d_trk_parameters.smoother_length * 2 - k - 1].first;
                            tmp_samples += d_carr_ph_history[d_trk_parameters.smoother_length * 2 - k - 1].second;
                        }
                    tmp_cp1 /= static_cast<double>(d_trk_parameters.smoother_length);
                    tmp_cp2 /= static_cast<double>(d_trk_parameters.smoother_length);
                    d_carrier_phase_rate_step_rad = (tmp_samples != 0) ? (tmp_cp2 - tmp_cp1) / tmp_samples : 0.0;
                }
        }
    // std::cout << d_carrier_phase_rate_step_rad * d_trk_parameters.fs_in * d_trk_parameters.fs_in / TWO_PI << '\n';
    // remnant carrier phase to prevent overflow in the code NCO
    d_rem_carr_phase_rad += static_cast<float>(d_carrier_phase_step_rad * static_cast<double>(d_current_prn_length_samples) + 0.5 * d_carrier_phase_rate_step_rad * static_cast<double>(d_current_prn_length_samples) * static_cast<double>(d_current_prn_length_samples));
    d_rem_carr_phase_rad = fmod(d_rem_carr_phase_rad, TWO_PI);

    // carrier phase accumulator
    // double a = d_carrier_phase_step_rad * static_cast<double>(d_current_prn_length_samples);
    // double b = 0.5 * d_carrier_phase_rate_step_rad * static_cast<double>(d_current_prn_length_samples) * static_cast<double>(d_current_prn_length_samples);
    // std::cout << fmod(b, TWO_PI) / fmod(a, TWO_PI) << '\n';
    d_acc_carrier_phase_rad -= ((d_carrier_phase_step_rad - d_cfo_phase_step_rad) * static_cast<double>(d_current_prn_length_samples) + 0.5 * d_carrier_phase_rate_step_rad * static_cast<double>(d_current_prn_length_samples) * static_cast<double>(d_current_prn_length_samples));

    // ################### DLL COMMANDS #################################################
    // code phase step (Code resampler phase increment per sample) [chips/sample]
    d_code_phase_step_chips = d_code_freq_chips / d_trk_parameters.fs_in;
    if (d_trk_parameters.high_dyn && estimate_rate)
        {
            d_code_ph_history.push_back(std::pair<double, double>(d_code_phase_step_chips, static_cast<double>(d_current_prn_length_samples)));
            if (d_code_ph_history.full())
                {
                    double tmp_cp1 = 0.0;
                    double tmp_cp2 = 0.0;
                    double tmp_samples = 0.0;
                    for (unsigned int k = 0; k < d_trk_parameters.smoother_length; k++)
                        {
                            tmp_cp1 += d_code_ph_history[k].first;
                            tmp_cp2 += d_code_ph_history[d_trk_parameters.smoother_length * 2 - k - 1].first;
                            tmp_samples += d_code_ph_history[d_trk_parameters.smoother_length * 2 - k - 1].second;
                        }
                    tmp_cp1 /= static_cast<double>(d_trk_parameters.smoother_length);
                    tmp_cp2 /= static_cast<double>(d_trk_parameters.smoother_length);
                    if (tmp_samples >= 1.0)
                        {
                            d_code_phase_rate_step_chips = (tmp_cp2 - tmp_cp1) / tmp_samples;
                        }
                }
        }
    // remnant code phase [chips]
    d_rem_code_phase_samples = d_K_blk_samples - static_cast<double>(d_current_prn_length_samples);  // rounding error < 1 sample
    d_rem_code_phase_chips = d_code_freq_chips * d_rem_code_phase_samples / d_trk_parameters.fs_in;
}


void dll_pll_veml_tracking::save_correlation_results()
{
    if (d_secondary)
        {
            if (d_secondary_code_string[d_current_symbol] == '0')
                {
                    if (d_veml)
                        {
                            d_VE_accu += *d_Very_Early;
                            d_VL_accu += *d_Very_Late;
                        }
                    d_E_accu += *d_Early;
                    d_P_accu += *d_Prompt;
                    d_L_accu += *d_Late;
                }
            else
                {
                    if (d_veml)
                        {
                            d_VE_accu -= *d_Very_Early;
                            d_VL_accu -= *d_Very_Late;
                        }
                    d_E_accu -= *d_Early;
                    d_P_accu -= *d_Prompt;
                    d_L_accu -= *d_Late;
                }
            d_current_symbol++;
            // secondary code roll-up
            d_current_symbol %= d_secondary_code_length;
        }
    else
        {
            if (d_veml)
                {
                    d_VE_accu += *d_Very_Early;
                    d_VL_accu += *d_Very_Late;
                }
            d_E_accu += *d_Early;
            d_P_accu += *d_Prompt;
            d_L_accu += *d_Late;
        }

    // data secondary code roll-up
    if (d_symbols_per_bit > 1)
        {
            if (d_data_secondary_code_length > 0)
                {
                    if (d_trk_parameters.track_pilot)
                        {
                            if (d_data_secondary_code_string[d_current_data_symbol] == '0')
                                {
                                    d_P_data_accu += d_Prompt_Data[0];
                                }
                            else
                                {
                                    d_P_data_accu -= d_Prompt_Data[0];
                                }
                        }
                    else
                        {
                            if (d_data_secondary_code_string[d_current_data_symbol] == '0')
                                {
                                    d_P_data_accu += *d_Prompt;
                                }
                            else
                                {
                                    d_P_data_accu -= *d_Prompt;
                                }
                        }

                    d_current_data_symbol++;
                    // data secondary code roll-up
                    d_current_data_symbol %= d_data_secondary_code_length;
                }
            else
                {
                    if (d_trk_parameters.track_pilot)
                        {
                            d_P_data_accu += d_Prompt_Data[0];
                        }
                    else
                        {
                            d_P_data_accu += *d_Prompt;
                            // std::cout << "s[" << d_current_data_symbol << "]=" << (int)((*d_Prompt).real() > 0) << '\n';
                        }
                    d_current_data_symbol++;
                    d_current_data_symbol %= d_symbols_per_bit;
                }
        }
    else
        {
            if (d_trk_parameters.track_pilot)
                {
                    d_P_data_accu = d_Prompt_Data[0];
                }
            else
                {
                    d_P_data_accu = *d_Prompt;
                }
        }

    if (d_trk_parameters.track_pilot)
        {
            // If tracking pilot, disable Costas loop
            d_cloop = false;
        }
    else
        {
            d_cloop = true;
        }
}


void dll_pll_veml_tracking::map_correlator_to_iq(const gr_complex &c, float &out_i, float &out_q) const
{
    if (d_interchange_iq)
        {
            out_i = c.imag();
            out_q = c.real();
        }
    else
        {
            out_i = c.real();
            out_q = c.imag();
        }
}


void dll_pll_veml_tracking::assign_correlators_to_synchro(Gnss_Synchro &synchro) const
{
    if (d_systemName == "Beidou" && d_signal_type == "1D" && d_trk_parameters.track_pilot)
        {
            const gr_complex pilot_raw = *d_Prompt;
            gr_complex pilot_ref = (d_state == 2) ? pilot_raw : d_P_accu;
            const float pilot_abs = std::abs(pilot_ref);
            gr_complex data_aligned = d_P_data_accu;
            if (pilot_abs > 1e-6F)
                {
                    data_aligned = d_P_data_accu * std::conj(pilot_ref) / pilot_abs;
                }

            float data_prompt = d_trk_parameters.b1c_prompt_use_data_q ? data_aligned.imag() : data_aligned.real();
            float pilot_i_for_sync = 0.0F;
            float pilot_q_unused = 0.0F;
            map_correlator_to_iq(pilot_raw, pilot_i_for_sync, pilot_q_unused);
            float pilot_prompt = pilot_i_for_sync;
            if (d_trk_parameters.b1c_prompt_normalize_power)
                {
                    data_prompt *= d_trk_parameters.b1c_data_prompt_scale;
                    pilot_prompt *= d_trk_parameters.b1c_pilot_prompt_scale;
                }
            synchro.Prompt_I = static_cast<double>(data_prompt);
            synchro.Prompt_Q = static_cast<double>(pilot_prompt);
            return;
        }

    float prompt_i = 0.0F;
    float prompt_q = 0.0F;

    map_correlator_to_iq(d_P_data_accu, prompt_i, prompt_q);

    synchro.Prompt_I = static_cast<double>(prompt_i);
    synchro.Prompt_Q = static_cast<double>(prompt_q);
}


namespace
{
// Writes dump record fields in order; a wrong record size does not compile.
template <size_t Offset>
class Dump_Record_Writer
{
public:
    explicit Dump_Record_Writer(char *record) : d_record(record) {}

    // Stores value as a Field and returns the writer of the next field
    template <typename Field, typename Value>
    Dump_Record_Writer<Offset + sizeof(Field)> put(Value value) const
    {
        static_assert(Offset + sizeof(Field) <= Tracking_Dump_Socket_Sink::dump_record_size, "The tracking dump record is longer than Tracking_Dump_Socket_Sink::dump_record_size");
        const auto field = static_cast<Field>(value);
        std::memcpy(d_record + Offset, &field, sizeof(Field));
        return Dump_Record_Writer<Offset + sizeof(Field)>(d_record);
    }

    void end() const
    {
        static_assert(Offset == Tracking_Dump_Socket_Sink::dump_record_size, "The tracking dump record is shorter than Tracking_Dump_Socket_Sink::dump_record_size");
    }

private:
    char *d_record;
};
}  // namespace


void dll_pll_veml_tracking::log_data()
{
    if (d_dump || d_dump_socket)
        {
            // Dump results to file and/or to the socket sink
            float prompt_I;
            float prompt_Q;
            float tmp_VE;
            float tmp_E;
            float tmp_P;
            float tmp_L;
            float tmp_VL;
            if (d_trk_parameters.track_pilot)
                {
                    // Same I/Q interchange as assign_correlators_to_synchro(): for signals whose
                    // data and pilot components are true RF quadrature (e.g. Galileo E5a/E5b,
                    // GPS L5), d_interchange_iq is true and the data bits are on the imaginary
                    // axis of d_Prompt_Data, not the real one.
                    map_correlator_to_iq(*d_Prompt_Data.data(), prompt_I, prompt_Q);
                }
            else
                {
                    prompt_I = d_Prompt->real();
                    prompt_Q = d_Prompt->imag();
                }
            if (d_veml)
                {
                    tmp_VE = std::abs<float>(d_VE_accu);
                    tmp_VL = std::abs<float>(d_VL_accu);
                }
            else
                {
                    tmp_VE = 0.0;
                    tmp_VL = 0.0;
                }
            tmp_E = std::abs<float>(d_E_accu);
            tmp_P = std::abs<float>(d_P_accu);
            tmp_L = std::abs<float>(d_L_accu);

            // The record is built once and goes to the file, the socket, or both
            std::array<char, Tracking_Dump_Socket_Sink::dump_record_size> record{};
            Dump_Record_Writer<0>(record.data())
                // Dump correlators output
                .put<float>(tmp_VE)
                .put<float>(tmp_E)
                .put<float>(tmp_P)
                .put<float>(tmp_L)
                .put<float>(tmp_VL)
                // PROMPT I and Q (to analyze navigation symbols)
                .put<float>(prompt_I)
                .put<float>(prompt_Q)
                // PRN start sample stamp
                .put<uint64_t>(this->nitems_read(0) + static_cast<uint64_t>(d_current_prn_length_samples))
                // accumulated carrier phase (double, since it grows without bound)
                .put<double>(d_acc_carrier_phase_rad)
                // carrier and code frequency
                .put<float>(d_carrier_doppler_hz)
                // carrier phase rate [Hz/s]
                .put<float>(d_carrier_phase_rate_step_rad * d_trk_parameters.fs_in * d_trk_parameters.fs_in / TWO_PI)
                .put<float>(d_code_freq_chips)
                // code phase rate [chips/s^2]
                .put<float>(d_code_phase_rate_step_chips * d_trk_parameters.fs_in * d_trk_parameters.fs_in)
                // PLL commands
                .put<float>(d_carr_phase_error_hz)
                .put<float>(d_carr_error_filt_hz)
                // DLL commands
                .put<float>(d_code_error_chips)
                .put<float>(d_code_error_filt_chips)
                // CN0 and carrier lock test
                .put<float>(d_CN0_SNV_dB_Hz)
                .put<float>(d_carrier_lock_test)
                // AUX vars (for debug purposes)
                .put<float>(d_rem_code_phase_samples)
                .put<double>(this->nitems_read(0) + d_current_prn_length_samples)
                // PRN
                .put<uint32_t>(d_acquisition_gnss_synchro->PRN)
                // TOW
                .put<uint64_t>(d_tow_from_telemetry_ms)
                // Week Number
                .put<uint32_t>(d_wn_from_telemetry)
                .end();
            if (d_dump)
                {
                    try
                        {
                            d_dump_file.write(record.data(), record.size());
                        }
                    catch (const std::ofstream::failure &e)
                        {
                            LOG(WARNING) << "Exception writing trk dump file " << e.what();
                        }
                }
            if (d_dump_socket && !d_dump_socket->send(d_channel, record.data()))
                {
                    warn_dump_socket_failure();
                }
        }
}


void dll_pll_veml_tracking::flush_dump_socket()
{
    // The reader gets the last records when the channel stops tracking
    if (d_dump_socket && !d_dump_socket->flush())
        {
            warn_dump_socket_failure();
        }
}


void dll_pll_veml_tracking::warn_dump_socket_failure()
{
    if (!d_dump_socket_failure_logged)
        {
            d_dump_socket_failure_logged = true;
            LOG(WARNING) << "Channel " << d_channel << " cannot send the tracking dump to " << d_trk_parameters.dump_socket
                         << ": " << d_dump_socket->error_message();
        }
}


int32_t dll_pll_veml_tracking::save_matfile() const
{
    // READ DUMP FILE
    std::ifstream::pos_type size;
    const int32_t number_of_double_vars = 2;
    const int32_t number_of_float_vars = 18;
    const int32_t epoch_size_bytes = sizeof(uint64_t) + sizeof(double) * number_of_double_vars +
                                     sizeof(float) * number_of_float_vars + sizeof(uint32_t) +
                                     sizeof(uint64_t) + sizeof(int32_t);
    std::ifstream dump_file;
    std::string dump_filename_ = d_dump_filename;
    // add channel number to the filename
    dump_filename_.append(std::to_string(d_channel));
    // add extension
    dump_filename_.append(".dat");
    std::cout << "Generating .mat file for " << dump_filename_ << '\n';
    dump_file.exceptions(std::ifstream::failbit | std::ifstream::badbit);
    try
        {
            dump_file.open(dump_filename_.c_str(), std::ios::binary | std::ios::ate);
        }
    catch (const std::ifstream::failure &e)
        {
            std::cerr << "Problem opening dump file:" << e.what() << '\n';
            return 1;
        }
    // count number of epochs and rewind
    int64_t num_epoch = 0;
    if (dump_file.is_open())
        {
            size = dump_file.tellg();
            num_epoch = static_cast<int64_t>(size) / static_cast<int64_t>(epoch_size_bytes);
            dump_file.seekg(0, std::ios::beg);
        }
    else
        {
            return 1;
        }
    auto abs_VE = std::vector<float>(num_epoch);
    auto abs_E = std::vector<float>(num_epoch);
    auto abs_P = std::vector<float>(num_epoch);
    auto abs_L = std::vector<float>(num_epoch);
    auto abs_VL = std::vector<float>(num_epoch);
    auto Prompt_I = std::vector<float>(num_epoch);
    auto Prompt_Q = std::vector<float>(num_epoch);
    auto PRN_start_sample_count = std::vector<uint64_t>(num_epoch);
    auto acc_carrier_phase_rad = std::vector<double>(num_epoch);
    auto carrier_doppler_hz = std::vector<float>(num_epoch);
    auto carrier_doppler_rate_hz = std::vector<float>(num_epoch);
    auto code_freq_chips = std::vector<float>(num_epoch);
    auto code_freq_rate_chips = std::vector<float>(num_epoch);
    auto carr_error_hz = std::vector<float>(num_epoch);
    auto carr_error_filt_hz = std::vector<float>(num_epoch);
    auto code_error_chips = std::vector<float>(num_epoch);
    auto code_error_filt_chips = std::vector<float>(num_epoch);
    auto CN0_SNV_dB_Hz = std::vector<float>(num_epoch);
    auto carrier_lock_test = std::vector<float>(num_epoch);
    auto aux1 = std::vector<float>(num_epoch);
    auto aux2 = std::vector<double>(num_epoch);
    auto PRN = std::vector<uint32_t>(num_epoch);
    auto TOW = std::vector<uint64_t>(num_epoch);
    auto WN = std::vector<int32_t>(num_epoch);
    try
        {
            if (dump_file.is_open())
                {
                    for (int64_t i = 0; i < num_epoch; i++)
                        {
                            dump_file.read(reinterpret_cast<char *>(&abs_VE[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&abs_E[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&abs_P[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&abs_L[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&abs_VL[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&Prompt_I[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&Prompt_Q[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&PRN_start_sample_count[i]), sizeof(uint64_t));
                            dump_file.read(reinterpret_cast<char *>(&acc_carrier_phase_rad[i]), sizeof(double));
                            dump_file.read(reinterpret_cast<char *>(&carrier_doppler_hz[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&carrier_doppler_rate_hz[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&code_freq_chips[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&code_freq_rate_chips[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&carr_error_hz[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&carr_error_filt_hz[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&code_error_chips[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&code_error_filt_chips[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&CN0_SNV_dB_Hz[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&carrier_lock_test[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&aux1[i]), sizeof(float));
                            dump_file.read(reinterpret_cast<char *>(&aux2[i]), sizeof(double));
                            dump_file.read(reinterpret_cast<char *>(&PRN[i]), sizeof(uint32_t));
                            dump_file.read(reinterpret_cast<char *>(&TOW[i]), sizeof(uint64_t));
                            dump_file.read(reinterpret_cast<char *>(&WN[i]), sizeof(int32_t));
                        }
                }
            dump_file.close();
        }
    catch (const std::ifstream::failure &e)
        {
            std::cerr << "Problem reading dump file:" << e.what() << '\n';
            return 1;
        }

    // WRITE MAT FILE
    mat_t *matfp;
    std::string filename = std::move(dump_filename_);
    filename.erase(filename.length() - 4, 4);
    filename.append(".mat");
    matfp = Mat_CreateVer(filename.c_str(), nullptr, MAT_FT_MAT73);
    if (reinterpret_cast<int64_t *>(matfp) != nullptr)
        {
            std::array<size_t, 2> dims{1, static_cast<size_t>(num_epoch)};
            write_matlab_var<2, float>("abs_VE", abs_VE.data(), matfp, dims);
            write_matlab_var<2, float>("abs_E", abs_E.data(), matfp, dims);
            write_matlab_var<2, float>("abs_P", abs_P.data(), matfp, dims);
            write_matlab_var<2, float>("abs_L", abs_L.data(), matfp, dims);
            write_matlab_var<2, float>("abs_VL", abs_VL.data(), matfp, dims);
            write_matlab_var<2, float>("Prompt_I", Prompt_I.data(), matfp, dims);
            write_matlab_var<2, float>("Prompt_Q", Prompt_Q.data(), matfp, dims);
            write_matlab_var<2, uint64_t>("PRN_start_sample_count", PRN_start_sample_count.data(), matfp, dims);
            write_matlab_var<2, double>("acc_carrier_phase_rad", acc_carrier_phase_rad.data(), matfp, dims);
            write_matlab_var<2, float>("carrier_doppler_hz", carrier_doppler_hz.data(), matfp, dims);
            write_matlab_var<2, float>("carrier_doppler_rate_hz", carrier_doppler_rate_hz.data(), matfp, dims);
            write_matlab_var<2, float>("code_freq_chips", code_freq_chips.data(), matfp, dims);
            write_matlab_var<2, float>("code_freq_rate_chips", code_freq_rate_chips.data(), matfp, dims);
            write_matlab_var<2, float>("carr_error_hz", carr_error_hz.data(), matfp, dims);
            write_matlab_var<2, float>("carr_error_filt_hz", carr_error_filt_hz.data(), matfp, dims);
            write_matlab_var<2, float>("code_error_chips", code_error_chips.data(), matfp, dims);
            write_matlab_var<2, float>("code_error_filt_chips", code_error_filt_chips.data(), matfp, dims);
            write_matlab_var<2, float>("CN0_SNV_dB_Hz", CN0_SNV_dB_Hz.data(), matfp, dims);
            write_matlab_var<2, float>("carrier_lock_test", carrier_lock_test.data(), matfp, dims);
            write_matlab_var<2, float>("aux1", aux1.data(), matfp, dims);
            write_matlab_var<2, double>("aux2", aux2.data(), matfp, dims);
            write_matlab_var<2, uint32_t>("PRN", PRN.data(), matfp, dims);
            write_matlab_var<2, uint64_t>("TOW_ms", TOW.data(), matfp, dims);
            write_matlab_var<2, int32_t>("WN", WN.data(), matfp, dims);
        }
    Mat_Close(matfp);
    return 0;
}


void dll_pll_veml_tracking::set_channel(uint32_t channel)
{
    gr::thread::scoped_lock l(d_setlock);
    d_channel = channel;
    LOG(INFO) << "Tracking Channel set to " << d_channel;
    // ############# ENABLE DATA FILE LOG #################
    if (d_dump)
        {
            std::string dump_filename_ = d_dump_filename;
            // add channel number to the filename
            dump_filename_.append(std::to_string(d_channel));
            // add extension
            dump_filename_.append(".dat");

            if (!d_dump_file.is_open())
                {
                    try
                        {
                            d_dump_file.exceptions(std::ofstream::failbit | std::ofstream::badbit);
                            d_dump_file.open(dump_filename_.c_str(), std::ios::out | std::ios::binary);
                            LOG(INFO) << "Tracking dump enabled on channel " << d_channel << " Log file: " << dump_filename_.c_str();
                        }
                    catch (const std::ofstream::failure &e)
                        {
                            LOG(WARNING) << "channel " << d_channel << " Exception opening trk dump file " << e.what();
                        }
                }
        }
}


void dll_pll_veml_tracking::set_gnss_synchro(Gnss_Synchro *p_gnss_synchro)
{
    gr::thread::scoped_lock l(d_setlock);
    d_acquisition_gnss_synchro = p_gnss_synchro;
}


void dll_pll_veml_tracking::stop_tracking()
{
    gr::thread::scoped_lock l(d_setlock);
    d_state = 0;
    flush_dump_socket();
}


int64_t dll_pll_veml_tracking::uint64diff(uint64_t first, uint64_t second)
{
    uint64_t abs_diff = (first > second) ? (first - second) : (second - first);
    assert(abs_diff <= INT64_MAX);
    return (first > second) ? static_cast<int64_t>(abs_diff) : -static_cast<int64_t>(abs_diff);
}


double dll_pll_veml_tracking::f_error_bin_multiplier(uint32_t bin_index)
{
    // bin 0 -> 0; then alternating outward: +1, -1, +2, -2, +3, -3, ...
    if (bin_index == 0)
        {
            return 0.0;
        }
    const uint32_t half_steps = (bin_index + 1) / 2;
    const auto half = static_cast<double>(half_steps);
    return (bin_index % 2 == 1) ? half : -half;
}


namespace
{
// Thread-safe CSV append writer for the state-5 diagnostic, shared across all
// dll_pll_veml_tracking channel instances that dump to the same filename (the
// header is written once per filename; a monotonic scan_id groups the bins of
// each individual frequency-error-reduction scan for easy Octave post-processing,
// e.g. rows = csvread(filename, 1, 0); scan = rows(rows(:,1) == some_id, :);).
std::mutex g_f_error_dump_mutex;
std::set<std::string> g_f_error_dump_initialized;
std::atomic<uint64_t> g_f_error_scan_id{0};

void dump_f_error_csv(const std::string &filename, uint64_t scan_id, uint32_t prn, char system, uint32_t channel,
    double cn0_dBHz, double selected_doppler_hz, uint32_t selected_bin,
    const std::vector<double> &doppler_hz, const std::vector<double> &power)
{
    std::lock_guard<std::mutex> lock(g_f_error_dump_mutex);
    const bool need_header = g_f_error_dump_initialized.find(filename) == g_f_error_dump_initialized.end();
    // Truncate on the first write of this filename in this process (so each run starts a fresh
    // file instead of accumulating scans from previous runs); append for subsequent scans.
    std::ofstream f(filename, need_header ? std::ios::trunc : std::ios::app);
    if (!f.is_open())
        {
            return;
        }
    if (need_header)
        {
            // system_char is the ASCII code of Dll_Pll_Conf::system ('G' GPS, 'E' Galileo, 'R' Glonass, ...),
            // kept numeric so the whole file stays csvread()-compatible; PRN numbers alone collide across systems.
            f << "scan_id,prn,system_char,channel,cn0_dBHz,selected_doppler_hz,selected_bin,bin_index,doppler_hz,power\n";
            g_f_error_dump_initialized.insert(filename);
        }
    for (size_t i = 0; i < doppler_hz.size(); i++)
        {
            f << scan_id << "," << prn << "," << static_cast<uint32_t>(system) << "," << channel << "," << cn0_dBHz << "," << selected_doppler_hz << ","
              << selected_bin << "," << i << "," << doppler_hz[i] << "," << power[i] << "\n";
        }
}
}  // namespace


void dll_pll_veml_tracking::run_f_error_scan_step()
{
    // Doppler offsets tested around the pull-in estimate, centered at bin 0 and
    // alternating outward: +0, +step, -step, +2*step, -2*step, +3*step, -3*step, ...
    // d_f_error_num_bins (always odd) is set from d_trk_parameters.f_error_step_num.
    // Called from state 5 (case 5) only -- this state is fully passive: only
    // d_carrier_doppler_hz is driven here, neither run_dll_pll() runs during the
    // scan, so code phase and the carrier loop filter's state stay exactly as
    // pull-in left them for the whole scan.

    // incoherent accumulation of the correlated power for the current Doppler bin
    // (only the Prompt correlator matters here; state 5 never saves
    // Early/Late/Very-Early/Very-Late, since the DLL discriminator never runs)
    d_f_error_power[d_f_error_bin_index] += static_cast<double>(std::norm(*d_Prompt));
    d_f_error_prompt_samples[d_f_error_bin_index][d_f_error_accum_counter] = *d_Prompt;
    d_f_error_accum_counter++;

    if (d_f_error_accum_counter == d_trk_parameters.f_error_accumulation)
        {
            d_f_error_accum_counter = 0U;
            d_f_error_bin_index++;
        }

    if (d_f_error_bin_index < d_f_error_num_bins)
        {
            // prepare the carrier for the (possibly new) bin under test; no PLL/FLL filter update
            d_carrier_doppler_hz = d_f_error_center_doppler_hz + f_error_bin_multiplier(d_f_error_bin_index) * d_trk_parameters.f_error_doppler_step;
        }
    else
        {
            // all bins tested: keep the Doppler offset that provided the highest incoherent accumulation.
            // case 5 transitions to state 2 (normal run_dll_pll() tracking) right after this call
            // returns; this function won't run again for this channel until the next pull-in.
            uint32_t best_bin = 0U;
            for (uint32_t i = 1U; i < d_f_error_num_bins; i++)
                {
                    if (d_f_error_power[i] > d_f_error_power[best_bin])
                        {
                            best_bin = i;
                        }
                }
            d_carrier_doppler_hz = d_f_error_center_doppler_hz + f_error_bin_multiplier(best_bin) * d_trk_parameters.f_error_doppler_step;
            d_f_error_selected_doppler_hz = d_carrier_doppler_hz;

            // The carrier loop filter's internal state was seeded once in start_tracking(), from the raw
            // acquisition Doppler (d_acq_carrier_doppler_hz), before this scan ever ran; the scan itself
            // never touches the loop filter (run_dll_pll() isn't called until it's done). Without this,
            // the first closed-loop epoch after the scan would compute its output from that stale,
            // acquisition-anchored state and jump back near d_acq_carrier_doppler_hz before re-converging
            // on its own -- discarding the scan's whole point. Re-seed it here with the winning estimate.
            d_carrier_loop_filter.initialize(static_cast<float>(d_carrier_doppler_hz));

            LOG(INFO) << "Frequency error reduction: selected Doppler offset " << f_error_bin_multiplier(best_bin) * d_trk_parameters.f_error_doppler_step
                      << " Hz on channel " << d_channel << " for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN);

            // CN0 estimate for the winning bin, from its own raw Prompt samples (same
            // M2M4 estimator/coherent integration time as the state 2/3/4 CN0 estimation).
            const float f_error_cn0_dB_hz = cn0_m2m4_estimator(d_f_error_prompt_samples[best_bin].data(),
                static_cast<int>(d_trk_parameters.f_error_accumulation), static_cast<float>(d_code_period));

            // per-bin tested Doppler [Hz] and accumulated correlation power, plus the winning bin,
            // in increasing Doppler order (bin visiting order is 0, +step, -step, +2*step, -2*step, ...,
            // which is not frequency-sorted) so the sinc-shaped envelope, if present, is directly
            // visible in the dump -- see load_f_error_dump.m / plot_f_error_scan.m.
            std::vector<uint32_t> bins_by_doppler(d_f_error_num_bins);
            for (uint32_t i = 0U; i < d_f_error_num_bins; i++)
                {
                    bins_by_doppler[i] = i;
                }
            std::sort(bins_by_doppler.begin(), bins_by_doppler.end(),
                [](uint32_t a, uint32_t b) { return f_error_bin_multiplier(a) < f_error_bin_multiplier(b); });

            std::vector<double> bin_doppler_vec(d_f_error_num_bins);
            std::vector<double> bin_power_vec(d_f_error_num_bins);
            for (uint32_t n = 0U; n < d_f_error_num_bins; n++)
                {
                    const uint32_t i = bins_by_doppler[n];
                    bin_doppler_vec[n] = d_f_error_center_doppler_hz + f_error_bin_multiplier(i) * d_trk_parameters.f_error_doppler_step;
                    bin_power_vec[n] = d_f_error_power[i];
                }
            // position of the winning bin within the Doppler-sorted arrays dumped above
            const auto rank_it = std::find(bins_by_doppler.begin(), bins_by_doppler.end(), best_bin);
            const auto best_bin_doppler_rank = static_cast<uint32_t>(std::distance(bins_by_doppler.begin(), rank_it));

            if (d_trk_parameters.f_error_dump && !d_trk_parameters.f_error_dump_filename.empty())
                {
                    dump_f_error_csv(d_trk_parameters.f_error_dump_filename, g_f_error_scan_id.fetch_add(1),
                        d_acquisition_gnss_synchro->PRN, d_trk_parameters.system, d_channel, f_error_cn0_dB_hz, d_carrier_doppler_hz,
                        best_bin_doppler_rank, bin_doppler_vec, bin_power_vec);
                }
        }
}


void dll_pll_veml_tracking::begin_wide_tracking(uint64_t sample_count)
{
    if (d_state == 5 || sample_count > d_tracking_time_start_sample + static_cast<uint64_t>(d_trk_parameters.fs_in))
        {
            d_tracking_time_start_sample = sample_count;
            d_pull_in_transitory = true;
            d_carrier_lock_fail_counter = 0;
            d_code_lock_fail_counter = 0;
        }
    d_state = 2;
}


uint64_t dll_pll_veml_tracking::tracking_elapsed_seconds(uint64_t sample_count) const
{
    if (d_state == 5 || sample_count <= d_tracking_time_start_sample)
        {
            return 0;
        }
    return (sample_count - d_tracking_time_start_sample) / static_cast<uint64_t>(d_trk_parameters.fs_in);
}


int dll_pll_veml_tracking::general_work(int noutput_items, gr_vector_int &ninput_items,
    gr_vector_const_void_star &input_items, gr_vector_void_star &output_items)
{
    const int produced = process_input(noutput_items, ninput_items, input_items, output_items);
    if (d_det.enabled())
        {
            // The event reaches the control queue before the progress passes its stamp
            d_det.dispatch(d_channel, [this](int event) { this->message_port_pub(pmt::mp("events"), pmt::from_long(event)); });
            // consume_each() has already moved the read pointer
            d_det.publish(this->nitems_read(0));
        }
    return produced;
}


int dll_pll_veml_tracking::process_input(int noutput_items __attribute__((unused)), gr_vector_int &ninput_items,
    gr_vector_const_void_star &input_items, gr_vector_void_star &output_items)
{
    gr::thread::scoped_lock l(d_setlock);
    const auto *in = reinterpret_cast<const gr_complex *>(input_items[0]);
    auto **out = reinterpret_cast<Gnss_Synchro **>(&output_items[0]);
    Gnss_Synchro current_synchro_data = Gnss_Synchro();
    current_synchro_data.Flag_valid_symbol_output = false;
    bool loss_of_lock = false;
    d_tow_from_telemetry_ms = 0ULL;
    d_wn_from_telemetry = 0U;

    if (d_det.fault_due(this->nitems_read(0), d_channel) && d_state != 0)
        {
            DLOG(INFO) << "Telemetry fault applied in ch " << this->d_channel;
            d_force_loss_of_lock = true;
        }

    if (d_pull_in_transitory == true)
        {
            if (d_trk_parameters.pull_in_time_s < tracking_elapsed_seconds(this->nitems_read(0)))
                {
                    d_pull_in_transitory = false;
                    d_carrier_lock_fail_counter = 0;
                    d_code_lock_fail_counter = 0;
                }
        }

    // Estimate TOW if received from telemetry
    if (d_trk_parameters.tow_to_trk && (d_last_tow_received->prn == d_acquisition_gnss_synchro->PRN))  // ensure we have received async messages
        {
            const double time_diff_s = (static_cast<double>(this->nitems_read(0)) +
                                           d_current_prn_length_samples - static_cast<double>(d_last_tow_received->sample_stamp)) /
                                       d_trk_parameters.fs_in;
            const auto time_diff_ms = static_cast<uint64_t>((time_diff_s * 1000.0));
            d_tow_from_telemetry_ms = (d_last_tow_received->tow + time_diff_ms) % static_cast<uint64_t>(604800000);  // round to milliseconds in a week

            if (d_tow_from_telemetry_ms < d_last_tow_received->tow)
                {
                    d_wn_from_telemetry = d_last_tow_received->wn + 1;
                }
            else
                {
                    d_wn_from_telemetry = d_last_tow_received->wn;
                }
        }

    switch (d_state)
        {
        case 0:  // Standby - Consume samples at full throttle, do nothing
            {
                // d_sample_counter += static_cast<uint64_t>(ninput_items[0]);
                consume_each(ninput_items[0]);
                return 0;
                break;
            }
        case 1:  // Pull-in
            {
                const uint64_t det_skip = d_det.samples_to_pull_in(this->nitems_read(0), d_channel);
                if (det_skip > 0)
                    {
                        // GNSS-SDR.deterministic=true: pull in at the stamped sample
                        consume_each(static_cast<int>(std::min<uint64_t>(det_skip, static_cast<uint64_t>(ninput_items[0]))));
                        return 0;
                    }
                // Signal alignment (skip samples until the incoming signal is aligned with local replica)
                // const int64_t acq_trk_diff_samples = static_cast<int64_t>(d_sample_counter) - static_cast<int64_t>(d_acq_sample_stamp);
                const int64_t acq_trk_diff_samples = static_cast<int64_t>(this->nitems_read(0)) - static_cast<int64_t>(d_acq_sample_stamp);
                const double acq_trk_diff_seconds = static_cast<double>(acq_trk_diff_samples) / d_trk_parameters.fs_in;
                const double delta_trk_to_acq_prn_start_samples = static_cast<double>(acq_trk_diff_samples) - d_acq_code_phase_samples;

                d_code_freq_chips = d_code_chip_rate;
                if (d_trk_parameters.carrier_aiding)
                    {
                        // Doppler-aid the code rate used to bridge the acquisition-to-tracking gap
                        // (acq_trk_diff_samples above), same formula run_dll() uses every epoch. Without
                        // this, the elapsed code phase over that gap is computed at the bare nominal chip
                        // rate; since the gap itself varies attempt to attempt (scheduling/threading
                        // jitter), the resulting *uncompensated* phase error -- doppler_hz * chip_rate /
                        // carrier_freq * gap_seconds -- can reach a full chip or more at typical Doppler
                        // and gap values, landing the very first correlation on an arbitrary, unpredictable
                        // fractional-chip offset instead of the true code phase.
                        d_code_freq_chips += d_carrier_doppler_hz * d_code_chip_rate / d_signal_carrier_freq;
                    }
                d_code_phase_step_chips = d_code_freq_chips / d_trk_parameters.fs_in;
                d_code_phase_rate_step_chips = 0.0;
                const double T_chip_mod_seconds = 1.0 / d_code_freq_chips;
                const double T_prn_mod_seconds = T_chip_mod_seconds * static_cast<double>(d_code_length_chips);
                const double T_prn_mod_samples = T_prn_mod_seconds * d_trk_parameters.fs_in;

                d_acq_code_phase_samples = T_prn_mod_samples - std::fmod(delta_trk_to_acq_prn_start_samples, T_prn_mod_samples);
                d_current_prn_length_samples = round(T_prn_mod_samples);

                const int32_t samples_offset = round(d_acq_code_phase_samples);
                d_acc_carrier_phase_rad -= (d_carrier_phase_step_rad - d_cfo_phase_step_rad) * static_cast<double>(samples_offset);
                if (d_trk_parameters.f_error_step_num != 0)
                    {
                        // enter the frequency error reduction scan, centered on the pull-in Doppler estimate
                        d_state = 5;
                        d_f_error_center_doppler_hz = d_carrier_doppler_hz;
                        d_f_error_bin_index = 0U;
                        d_f_error_accum_counter = 0U;
                        d_f_error_num_bins = d_trk_parameters.f_error_step_num;
                        d_f_error_power.assign(d_f_error_num_bins, 0.0);
                        d_f_error_prompt_samples.assign(d_f_error_num_bins, std::vector<gr_complex>(d_trk_parameters.f_error_accumulation));
                    }
                else
                    {
                        begin_wide_tracking(this->nitems_read(0));
                    }
                // d_sample_counter += samples_offset;  // count for the processed samples
                d_cn0_smoother.reset();
                d_carrier_lock_test_smoother.reset();

                LOG(INFO) << "Pull-in: Number of samples between Acquisition and Tracking = " << acq_trk_diff_samples << " ( " << acq_trk_diff_seconds << " s)"
                          << "for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN) << " in channel " << d_channel;
                DLOG(INFO) << "PULL-IN Doppler [Hz] = " << d_carrier_doppler_hz
                           << ". PULL-IN Code Phase [samples] = " << d_acq_code_phase_samples;

                consume_each(samples_offset);  // shift input to perform alignment with local replica
                return 0;
            }
        case 2:  // Wide tracking and symbol synchronization
            {
                do_correlation_step(in);
                // Save single correlation step variables
                if (d_veml)
                    {
                        d_VE_accu = *d_Very_Early;
                        d_VL_accu = *d_Very_Late;
                    }
                d_E_accu = *d_Early;
                d_P_accu = *d_Prompt;
                d_L_accu = *d_Late;
                d_trk_parameters.spc = d_trk_parameters.early_late_space_chips;
                // if (std::string(d_trk_parameters.signal) == "E1")
                //    {
                //        d_trk_parameters.slope = -CalculateSlopeAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc);
                //        d_trk_parameters.y_intercept = GetYInterceptAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc);
                //    }

                // fail-safe: check if the secondary code or bit synchronization has not succeeded in a limited time period
                // if (d_trk_parameters.bit_synchronization_time_limit_s < (d_sample_counter - d_acq_sample_stamp) / static_cast<int>(d_trk_parameters.fs_in))
                if (d_trk_parameters.bit_synchronization_time_limit_s < tracking_elapsed_seconds(this->nitems_read(0)))
                    {
                        d_force_loss_of_lock = true;
                        LOG(INFO) << d_systemName << " " << d_signal_pretty_name << " tracking synchronization time limit reached in channel " << d_channel
                                  << " for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN) << '\n';
                    }
                // Check lock status
                if (!cn0_and_tracking_lock_status(d_code_period))
                    {
                        clear_tracking_vars();
                        d_state = 0;                                         // loss-of-lock detected
                        loss_of_lock = true;                                 // Set the flag so that the negative indication can be generated
                        current_synchro_data = *d_acquisition_gnss_synchro;  // Fill in the Gnss_Synchro object with basic info
                    }
                else
                    {
                        bool next_state = false;
                        // Perform DLL/PLL tracking loop computations. Costas Loop enabled
                        run_dll_pll();
                        update_tracking_vars();

                        // enable write dump file this cycle (valid DLL/PLL cycle)
                        log_data();

                        // Prefill telemetry history with 10 ms B1C symbols before secondary lock.
                        if (d_systemName == "Beidou" && d_signal_type == "1D" && d_trk_parameters.track_pilot &&
                            !d_pull_in_transitory && d_current_data_symbol == 0)
                            {
                                d_P_data_accu = d_Prompt_Data[0];
                                current_synchro_data = *d_acquisition_gnss_synchro;
                                assign_correlators_to_synchro(current_synchro_data);
                                current_synchro_data.Code_phase_samples = d_rem_code_phase_samples;
                                current_synchro_data.Carrier_phase_rads = d_acc_carrier_phase_rad;
                                current_synchro_data.Carrier_Doppler_hz = d_carrier_doppler_hz;
                                current_synchro_data.CN0_dB_hz = d_CN0_SNV_dB_Hz;
                                current_synchro_data.correlation_length_ms = d_correlation_length_ms;
                                // Keep symbols invalid until secondary-code lock enables telemetry decoding.
                                current_synchro_data.Flag_valid_symbol_output = false;
                                d_b1c_prelock_output_pending = true;
                                d_P_data_accu = gr_complex(0.0, 0.0);
                            }

                        // B2a: forward 1 ms primary-code epochs. Telemetry wipes the
                        // 5-chip secondary code and combines five epochs per
                        // 5 ms coded symbol. Default pull-in is 5 s,
                        // which can leave a short file with only one frame.
                        // Forward Prompt during wide tracking so B-CNAV2 can lock.
                        // When tracking the pilot, *d_Prompt is the pilot correlator.
                        if (d_systemName == "Beidou" && d_signal_type == "5D")
                            {
                                d_P_data_accu = d_trk_parameters.track_pilot ? d_Prompt_Data[0] : *d_Prompt;
                                current_synchro_data = *d_acquisition_gnss_synchro;
                                assign_correlators_to_synchro(current_synchro_data);
                                current_synchro_data.Code_phase_samples = d_rem_code_phase_samples;
                                current_synchro_data.Carrier_phase_rads = d_acc_carrier_phase_rad;
                                current_synchro_data.Carrier_Doppler_hz = d_carrier_doppler_hz;
                                current_synchro_data.CN0_dB_hz = d_CN0_SNV_dB_Hz;
                                current_synchro_data.correlation_length_ms = d_correlation_length_ms;
                                current_synchro_data.Flag_valid_symbol_output = true;
                            }

                        if (!d_pull_in_transitory)
                            {
                                if (d_secondary)
                                    {
                                        // ####### SECONDARY CODE LOCK #####
                                        // EXPERIMENT: decoupled from d_carrier_lock_test (removed the gate).
                                        // acquire_secondary() demodulates each bit from the delta-phase between
                                        // consecutive Prompt symbols (see its definition) -- that only needs
                                        // inter-symbol phase drift to stay under +-90 deg, which is a much looser
                                        // requirement than d_carrier_lock_threshold's coarse cos(2*phi) phase-lock
                                        // test. A prior attempt at this same removal (see
                                        // gnss_sdr_bitsync_differential project memory) was reverted after showing
                                        // loss-of-lock regressions, but re-testing with real numbers showed all
                                        // configured satellites used in the first fix every run with this gate
                                        // removed, versus some missing before -- kept removed.
                                        d_Prompt_circular_buffer.push_back(*d_Prompt);
                                        if (d_Prompt_circular_buffer.size() == d_secondary_code_length)
                                            {
                                                next_state = acquire_secondary();
                                                if (next_state)
                                                    {
                                                        LOG(INFO) << d_systemName << " " << d_signal_pretty_name << " secondary code locked in channel " << d_channel
                                                                  << " for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN) << '\n';
                                                        std::cout << d_systemName << " " << d_signal_pretty_name << " secondary code locked in channel " << d_channel
                                                                  << " for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN) << '\n';
                                                    }
                                            }
                                    }
                                else if (d_symbols_per_bit > 1)  // Signal does not have secondary code. Search a bit transition by sign change
                                    {
                                        if (d_use_histogram_bit_sync)
                                            {
                                                const bool lock_event = d_bit_sync.update(d_P_accu, true);
                                                if (lock_event)
                                                    {
                                                        d_wait_for_bit_edge = true;
                                                        const std::int64_t k_now = d_bit_sync.get_epoch_count() - 1;
                                                        int wait = d_bit_sync.epochs_until_next_edge() - 1;
                                                        if (wait < 0)
                                                            {
                                                                wait = wait + d_bit_sync.bins();
                                                            }
                                                        d_bit_sync_target_epoch = k_now + wait;
                                                    }
                                                if (d_wait_for_bit_edge)
                                                    {
                                                        const std::int64_t k_now = d_bit_sync.get_epoch_count() - 1;
                                                        if (k_now == d_bit_sync_target_epoch)
                                                            {
                                                                next_state = true;
                                                                d_wait_for_bit_edge = false;
                                                                d_use_histogram_bit_sync = false;  // disable histogram bit sync after first lock to avoid false lock events
                                                                LOG(INFO) << d_systemName << " " << d_signal_pretty_name << " histogram bit synchronization locked in channel " << d_channel
                                                                          << " for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN);
                                                                std::cout << d_systemName << " " << d_signal_pretty_name << " histogram bit synchronization locked in channel " << d_channel
                                                                          << " for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN) << '\n';
                                                            }
                                                    }
                                            }

                                        if (!next_state)
                                            {
                                                // ******* preamble correlation ********
                                                // EXPERIMENT: same decoupling from d_carrier_lock_test as the
                                                // secondary-code branch above -- see the comment there.
                                                d_Prompt_circular_buffer.push_back(*d_Prompt);
                                                if (d_Prompt_circular_buffer.size() == d_secondary_code_length)
                                                    {
                                                        next_state = acquire_secondary();
                                                        if (next_state)
                                                            {
                                                                LOG(INFO) << d_systemName << " " << d_signal_pretty_name << " tracking bit synchronization locked in channel " << d_channel
                                                                          << " for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN);
                                                                std::cout << d_systemName << " " << d_signal_pretty_name << " tracking bit synchronization locked in channel " << d_channel
                                                                          << " for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN) << '\n';
                                                            }
                                                    }
                                            }
                                    }
                                else
                                    {
                                        next_state = true;
                                    }
                            }
                        else
                            {
                                next_state = false;  // keep in state 2 during pull-in transitory
                            }
                        if (next_state)
                            {  // reset extended correlator
                                d_VE_accu = gr_complex(0.0, 0.0);
                                d_E_accu = gr_complex(0.0, 0.0);
                                d_P_accu = gr_complex(0.0, 0.0);
                                d_P_data_accu = gr_complex(0.0, 0.0);
                                d_L_accu = gr_complex(0.0, 0.0);
                                d_VL_accu = gr_complex(0.0, 0.0);
                                d_Prompt_circular_buffer.clear();
                                d_current_symbol = 0;
                                d_current_data_symbol = 0;
                                d_dll_tgt_bw_hz = d_trk_parameters.dll_bw_narrow_hz;
                                d_pll_tgt_bw_hz = d_trk_parameters.pll_bw_narrow_hz;

                                d_state = 4;
                            }
                    }
                break;
            }
        case 3:  // coherent integration (correlation time extension)
            {
                // perform a correlation step
                do_correlation_step(in);
                save_correlation_results();
                update_tracking_vars();
                // dump_every_code_period also logs the code periods inside a symbol
                if (d_current_data_symbol == 0 || d_trk_parameters.dump_every_code_period)
                    {
                        log_data();
                    }
                if (d_current_data_symbol == 0)
                    {
                        // ########### Output the tracking results to Telemetry block ##########
                        // Fill the acquisition data
                        current_synchro_data = *d_acquisition_gnss_synchro;
                        assign_correlators_to_synchro(current_synchro_data);
                        current_synchro_data.Code_phase_samples = d_rem_code_phase_samples;
                        current_synchro_data.Carrier_phase_rads = d_acc_carrier_phase_rad;
                        current_synchro_data.Carrier_Doppler_hz = d_carrier_doppler_hz;
                        current_synchro_data.CN0_dB_hz = d_CN0_SNV_dB_Hz;
                        current_synchro_data.correlation_length_ms = d_correlation_length_ms;
                        current_synchro_data.Flag_valid_symbol_output = true;
                        d_P_data_accu = gr_complex(0.0, 0.0);
                    }
                d_extend_correlation_symbols_count++;
                if (d_extend_correlation_symbols_count == (d_extend_correlation_symbols - 1))
                    {
                        d_extend_correlation_symbols_count = 0;
                        d_state = 4;
                    }
                break;
            }
        case 4:  // narrow tracking
            {
                // perform a correlation step
                do_correlation_step(in);
                save_correlation_results();

                // check lock status
                if (!cn0_and_tracking_lock_status(d_code_period * static_cast<double>((d_pll_bw_hz <= d_pll_tgt_bw_hz) ? d_extend_correlation_symbols : 1)))
                    {
                        clear_tracking_vars();
                        d_state = 0;                                         // loss-of-lock detected
                        loss_of_lock = true;                                 // Set the flag so that the negative indication can be generated
                        current_synchro_data = *d_acquisition_gnss_synchro;  // Fill in the Gnss_Synchro object with basic info
                    }
                else
                    {
                        bool enable_extended{};
                        run_dll_pll();
                        update_tracking_vars();
                        check_carrier_phase_coherent_initialization();
                        // enable write dump file this cycle (valid DLL/PLL cycle);
                        // dump_every_code_period also logs the code periods inside a symbol
                        if (d_current_data_symbol == 0 || d_trk_parameters.dump_every_code_period)
                            {
                                log_data();
                            }
                        if (d_current_data_symbol == 0)
                            {
                                // ########### Output the tracking results to Telemetry block ##########
                                // Fill the acquisition data
                                current_synchro_data = *d_acquisition_gnss_synchro;
                                assign_correlators_to_synchro(current_synchro_data);
                                current_synchro_data.Code_phase_samples = d_rem_code_phase_samples;
                                current_synchro_data.Carrier_phase_rads = d_acc_carrier_phase_rad;
                                current_synchro_data.Carrier_Doppler_hz = d_carrier_doppler_hz;
                                current_synchro_data.CN0_dB_hz = d_CN0_SNV_dB_Hz;
                                current_synchro_data.correlation_length_ms = d_correlation_length_ms;
                                current_synchro_data.Flag_valid_symbol_output = true;
                                d_P_data_accu = gr_complex(0.0, 0.0);
                                if (d_dll_bw_hz > d_dll_tgt_bw_hz)
                                    {
                                        if (d_trk_parameters.dll_bw_step == 0.F)
                                            {
                                                d_dll_bw_hz = d_dll_tgt_bw_hz;
                                            }
                                        else
                                            {
                                                d_dll_bw_hz *= (1.F - d_trk_parameters.dll_bw_step);
                                            }
                                        if (d_dll_bw_hz <= d_dll_tgt_bw_hz)
                                            {
                                                d_dll_bw_hz = d_dll_tgt_bw_hz;
                                                LOG(INFO) << "Reached narrow dll bw in channel " << d_channel << "\n";
                                            }
                                        d_code_loop_filter.set_noise_bandwidth(d_dll_bw_hz);
                                    }
                                if (d_pll_bw_hz > d_pll_tgt_bw_hz)
                                    {
                                        if (d_trk_parameters.pll_bw_step == 0.F)
                                            {
                                                d_pll_bw_hz = d_pll_tgt_bw_hz;
                                            }
                                        else
                                            {
                                                d_pll_bw_hz *= (1.F - d_trk_parameters.pll_bw_step);
                                            }
                                        if (d_pll_bw_hz <= d_pll_tgt_bw_hz)
                                            {
                                                d_pll_bw_hz = d_pll_tgt_bw_hz;
                                                LOG(INFO) << "Reached narrow pll bw in channel " << d_channel << "\n";
                                                enable_extended = true;
                                            }
                                        d_carrier_loop_filter.set_params(d_trk_parameters.fll_bw_hz, d_pll_bw_hz, d_trk_parameters.pll_filter_order);
                                    }
                            }

                        // reset extended correlator
                        d_VE_accu = gr_complex(0.0, 0.0);
                        d_E_accu = gr_complex(0.0, 0.0);
                        d_P_accu = gr_complex(0.0, 0.0);
                        d_L_accu = gr_complex(0.0, 0.0);
                        d_VL_accu = gr_complex(0.0, 0.0);
                        if (d_enable_extended_integration && (d_pll_bw_hz <= d_pll_tgt_bw_hz))
                            {
                                if (enable_extended)
                                    {
                                        // UPDATE INTEGRATION TIME
                                        d_extend_correlation_symbols_count = 0;
                                        d_current_correlation_time_s = static_cast<float>(d_extend_correlation_symbols) * static_cast<float>(d_code_period);
                                        // the CN0 estimation buffer must not mix prompts from different integration times
                                        d_cn0_estimation_counter = 0;
                                        // keep the smoother initialization at the same data-time budget under the new update period
                                        d_cn0_smoother.set_samples_for_initialization(d_trk_parameters.cn0_smoother_samples / std::max(1, static_cast<int>(d_current_correlation_time_s * 1000.0)));
                                        LOG(INFO) << "Enabled " << d_extend_correlation_symbols * static_cast<int32_t>(d_code_period * 1000.0) << " ms extended correlator in channel "
                                                  << d_channel << " for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN);
                                        std::cout << "Enabled " << d_extend_correlation_symbols * static_cast<int32_t>(d_code_period * 1000.0) << " ms extended correlator in channel "
                                                  << d_channel << " for satellite " << Gnss_Satellite(d_systemName, d_acquisition_gnss_synchro->PRN) << '\n';
                                        // Set narrow taps delay values [chips]
                                        d_code_loop_filter.set_update_interval(static_cast<float>(d_current_correlation_time_s));
                                        d_carrier_loop_filter.set_params(d_trk_parameters.fll_bw_hz, d_pll_bw_hz, d_trk_parameters.pll_filter_order);
                                        if (d_veml)
                                            {
                                                d_local_code_shift_chips[0] = -d_trk_parameters.very_early_late_space_narrow_chips * static_cast<float>(d_code_samples_per_chip);
                                                d_local_code_shift_chips[1] = -d_trk_parameters.early_late_space_narrow_chips * static_cast<float>(d_code_samples_per_chip);
                                                d_local_code_shift_chips[3] = d_trk_parameters.early_late_space_narrow_chips * static_cast<float>(d_code_samples_per_chip);
                                                d_local_code_shift_chips[4] = d_trk_parameters.very_early_late_space_narrow_chips * static_cast<float>(d_code_samples_per_chip);
                                                d_trk_parameters.spc = d_trk_parameters.early_late_space_narrow_chips;
                                                // if (std::string(d_trk_parameters.signal) == "E1")
                                                //    {
                                                //        d_trk_parameters.slope = -CalculateSlopeAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc);
                                                //        d_trk_parameters.y_intercept = GetYInterceptAbs(&SinBocCorrelationFunction<1, 1>, d_trk_parameters.spc);
                                                //    }
                                            }
                                        else
                                            {
                                                d_local_code_shift_chips[0] = -d_trk_parameters.early_late_space_narrow_chips * static_cast<float>(d_code_samples_per_chip);
                                                d_local_code_shift_chips[2] = d_trk_parameters.early_late_space_narrow_chips * static_cast<float>(d_code_samples_per_chip);
                                                d_trk_parameters.spc = d_trk_parameters.early_late_space_narrow_chips;
                                            }
                                    }
                                d_state = 3;  // new coherent integration (correlation time extension) cycle
                            }
                    }
            }
            break;
        case 5:  // Frequency error reduction: passive Doppler bin scan, no filter updates
            {
                do_correlation_step(in);
                run_f_error_scan_step();
                update_tracking_vars(false);
                if (d_f_error_bin_index >= d_f_error_num_bins)
                    {
                        // scan complete: run_f_error_scan_step() already left d_carrier_doppler_hz
                        // on the winning bin and re-seeded the carrier loop filter with it.
                        // Begin the tracking budget at the first sample after the scan.
                        begin_wide_tracking(this->nitems_read(0) + static_cast<uint64_t>(d_current_prn_length_samples));
                    }
            }
            break;
        }

    current_synchro_data.TOW_at_current_symbol_ms = d_tow_from_telemetry_ms;
    // time tags
    std::vector<gr::tag_t> tags_vec;
    this->get_tags_in_range(tags_vec, 0, this->nitems_read(0), this->nitems_read(0) + d_current_prn_length_samples);
    for (const auto &it : tags_vec)
        {
            try
                {
                    if (pmt::any_ref(it.value).type().hash_code() == typeid(const std::shared_ptr<GnssTime>).hash_code())
                        {
                            // std::cout << "ch[" << d_acquisition_gnss_synchro->Channel_ID << "] tracking time tag with offset " << it->offset << " vs. counter " << d_sample_counter << " vs. nread " << this->nitems_read(0) << " containing ";
                            // std::cout << "ch[" << d_acquisition_gnss_synchro->Channel_ID << "] tracking time tag with offset " << it->offset << " vs. nread " << this->nitems_read(0) << " containing ";
                            const auto last_timetag = wht::any_cast<const std::shared_ptr<GnssTime>>(pmt::any_ref(it.value));
                            d_last_timetag = *last_timetag;
                            d_last_timetag_samplecounter = it.offset;
                            d_timetag_waiting = true;
                        }
                    else
                        {
                            std::cout << "hash code not match\n";
                        }
                }
            catch (const wht::bad_any_cast &e)
                {
                    std::cout << "msg Bad any_cast: " << e.what();
                }
            catch (std::exception &ex)
                {
                    LOG(WARNING) << "Bad any_cast: " << ex.what();
                }
        }

    consume_each(d_current_prn_length_samples);
    // d_sample_counter += static_cast<uint64_t>(d_current_prn_length_samples);
    if (current_synchro_data.Flag_valid_symbol_output || loss_of_lock || d_b1c_prelock_output_pending)
        {
            current_synchro_data.fs = static_cast<int64_t>(d_trk_parameters.fs_in);
            current_synchro_data.Tracking_sample_counter = this->nitems_read(0);
            if (loss_of_lock)
                {
                    current_synchro_data.Flag_valid_symbol_output = false;
                    d_b1c_prelock_output_pending = false;
                }
            else if (d_b1c_prelock_output_pending)
                {
                    current_synchro_data.Flag_valid_symbol_output = false;
                    d_b1c_prelock_output_pending = false;
                }
            else
                {
                    current_synchro_data.Flag_valid_symbol_output = true;
                }
            current_synchro_data.Flag_PLL_180_deg_phase_locked = d_Flag_PLL_180_deg_phase_locked;

            // report a restarted carrier phase accumulator on the first valid
            // output that carries it, so that downstream blocks know that the
            // ambiguity of this channel is not the one they saw before
            current_synchro_data.Flag_carrier_phase_continuous = !d_carrier_phase_discontinuity;
            if (current_synchro_data.Flag_valid_symbol_output)
                {
                    d_carrier_phase_discontinuity = false;
                }

            // generate new tag associated with gnss-synchro object
            if (d_timetag_waiting == true)
                {
                    int64_t diff_samplecount = uint64diff(current_synchro_data.Tracking_sample_counter, d_last_timetag_samplecounter);

                    double intpart;
                    d_last_timetag.tow_ms_fraction = d_last_timetag.tow_ms_fraction + modf(1000.0 * static_cast<double>(diff_samplecount) / d_trk_parameters.fs_in, &intpart);

                    const std::shared_ptr<GnssTime> tmp_obj = std::make_shared<GnssTime>(GnssTime());
                    tmp_obj->week = d_last_timetag.week;
                    tmp_obj->tow_ms = d_last_timetag.tow_ms + static_cast<int>(intpart);
                    tmp_obj->tow_ms_fraction = d_last_timetag.tow_ms_fraction;
                    tmp_obj->rx_time = static_cast<double>(current_synchro_data.Tracking_sample_counter) / d_trk_parameters.fs_in;
                    add_item_tag(0, this->nitems_written(0) + 1, pmt::mp("timetag"), pmt::make_any(tmp_obj));

                    // std::cout << "[" << this->nitems_written(0) + 1 << "][diff_time: " << 1000.0 * static_cast<double>(diff_samplecount) / d_trk_parameters.fs_in << "] Sent TimeTag Week: " << d_last_timetag.week << ", TOW: " << d_last_timetag.tow_ms << " [ms], TOW fraction: " << d_last_timetag.tow_ms_fraction << " [ms] \n";
                    d_timetag_waiting = false;
                }

            // Propagate sensor data tags
            std::vector<gr::tag_t> tags{};
            get_tags_in_range(tags, 0, nitems_read(0) - d_current_prn_length_samples, nitems_read(0), pmt::mp("sensor_data"));
            for (const auto &tag : tags)
                {
                    add_item_tag(0, this->nitems_written(0) + 1, tag.key, tag.value);
                }

            d_det.record_output(this->nitems_written(0), current_synchro_data.Tracking_sample_counter);
            current_synchro_data.tracking_component = d_trk_parameters.track_pilot ? Gnss_Synchro::TrackingComponent::Pilot : Gnss_Synchro::TrackingComponent::Data;
            *out[0] = std::move(current_synchro_data);
            return 1;
        }
    return 0;
}
