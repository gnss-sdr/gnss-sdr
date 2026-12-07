/*!
 * \file beidou_b1c_telemetry_decoder_gs.cc
 * \brief BeiDou B1C B-CNAV1 telemetry decoder block
 * \author Wenhao Ou, 2026. ouwh(at)mail2.sysu.edu.cn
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

#include "beidou_b1c_telemetry_decoder_gs.h"
#include "Beidou_B1C.h"
#include "Beidou_B1C_codes.h"
#include "Beidou_CNAV1.h"
#include "Beidou_DNAV.h"
#include "GNSS_MATH_CONSTANTS.h"
#include "beidou_cnav1_ephemeris.h"
#include "beidou_cnav1_iono.h"
#include "beidou_cnav1_utc_model.h"
#include "dump_logger_helper.h"
#include "gnss_sdr_make_unique.h"
#include "gnss_synchro.h"
#include "telemetry_message_stamp.h"
#include "tlm_crc_stats.h"
#include "tlm_utils.h"
#include "tow_to_trk.h"
#include <pmt/pmt.h>
#include <pmt/pmt_sugar.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <utility>
#include <vector>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

namespace
{
constexpr int32_t CRC_ERROR_LIMIT = 8;
constexpr uint64_t B1C_REACQ_INTERVAL_SYMBOLS = static_cast<uint64_t>(BEIDOU_CNAV1_FRAME_SYMBOLS);
// Sign agreements minus disagreements over one period of the pilot secondary
// code: the code is found with up to 75 wrong signs out of 1800.
constexpr int32_t B1C_PILOT_MIN_CORRELATION = 1650;
constexpr int64_t B1C_WEEK_MS = 604800000;


// GPS time of week at the end of the current symbol, received
// symbols_after_frame symbols after the last one of a frame that started at
// tow_frame_start_bdt_s (BDT, a whole number of seconds).
uint32_t compute_b1c_tow_ms_at_current_symbol(
    double tow_frame_start_bdt_s,
    uint32_t symbols_after_frame,
    uint32_t symbol_duration_ms)
{
    const int64_t symbols = static_cast<int64_t>(BEIDOU_CNAV1_FRAME_SYMBOLS) + static_cast<int64_t>(symbols_after_frame);
    const int64_t tow_ms = (static_cast<int64_t>(std::llround(tow_frame_start_bdt_s)) + BEIDOU_DNAV_BDT2GPST_LEAP_SEC_OFFSET) * 1000 +
                           symbols * static_cast<int64_t>(symbol_duration_ms);
    return static_cast<uint32_t>(((tow_ms % B1C_WEEK_MS) + B1C_WEEK_MS) % B1C_WEEK_MS);
}


// At the first valid symbol G0, the frame F that precedes it is rebuilt with
// G0 in place of F0. Both carry the first PRN BCH bit. Only the preceding,
// pre-lock prompts still carry the pilot secondary-code sign.
bool build_prelock_wrapped_frame(const Gnss_Synchro* window, int32_t prn, std::vector<float>& frame)
{
    const int32_t n = BEIDOU_CNAV1_FRAME_SYMBOLS;
    const auto& current = window[n - 1];
    if (prn < 1 || prn > static_cast<int32_t>(BEIDOU_B1C_NUMBER_OF_PRNS) ||
        current.PRN != static_cast<uint32_t>(prn) || current.fs <= 0 ||
        !std::isfinite(current.Prompt_I))
        {
            return false;
        }
    const auto* secondary = BEIDOU_B1C_PILOT_SECONDARY_CODE[prn - 1];
    const double expected_samples = static_cast<double>(current.fs) * BEIDOU_B1C_CODE_PERIOD_MS / 1000.0;
    const double tolerance = std::max(2.0, expected_samples * 0.01);
    frame.resize(n);
    frame[0] = current.Prompt_I;
    for (int32_t i = 1; i < n; ++i)
        {
            const auto& symbol = window[i - 1];
            const auto& next = window[i];
            if (symbol.PRN != current.PRN || symbol.fs != current.fs ||
                symbol.Flag_valid_symbol_output || !std::isfinite(symbol.Prompt_I) ||
                next.Tracking_sample_counter <= symbol.Tracking_sample_counter ||
                std::abs(static_cast<double>(next.Tracking_sample_counter - symbol.Tracking_sample_counter) -
                         expected_samples) > tolerance)
                {
                    return false;
                }
            frame[i] = secondary[i] == '0' ? symbol.Prompt_I : -symbol.Prompt_I;
        }
    return true;
}


// Position in the window of the first symbol of a frame, or -1 if unknown.
// For a tracked pilot, Prompt_Q is the pilot correlator: it carries the
// secondary code, which has the length of a frame and starts with it. Only
// its sign is used: its level relative to Prompt_I, the data correlator,
// depends on the tracking configuration. When the data component is tracked,
// Prompt_Q is the quadrature of the data correlator and nothing is found.
int32_t find_frame_start_from_pilot(const Gnss_Synchro* window, int32_t prn)
{
    if (prn < 1 || prn > static_cast<int32_t>(BEIDOU_B1C_NUMBER_OF_PRNS))
        {
            return -1;
        }

    const auto n = static_cast<size_t>(BEIDOU_CNAV1_FRAME_SYMBOLS);
    const char* sec_code = BEIDOU_B1C_PILOT_SECONDARY_CODE[static_cast<size_t>(prn - 1)];
    std::vector<int32_t> code(n);
    // Two periods, so that a lag does not wrap
    std::vector<int32_t> pilot(2 * n);
    for (size_t i = 0; i < n; i++)
        {
            code[i] = (sec_code[i] == '0') ? 1 : -1;
            pilot[i] = (window[i].Prompt_Q >= 0.0) ? 1 : -1;
            pilot[i + n] = pilot[i];
        }

    int32_t best_corr = 0;
    int32_t best_lag = -1;
    for (int32_t lag = 0; lag < BEIDOU_CNAV1_FRAME_SYMBOLS; lag++)
        {
            const int32_t corr = std::abs(std::inner_product(code.begin(), code.end(), pilot.begin() + lag, 0));
            if (corr > best_corr)
                {
                    best_corr = corr;
                    best_lag = lag;
                }
        }
    return (best_corr >= B1C_PILOT_MIN_CORRELATION) ? best_lag : -1;
}
}  // namespace


beidou_b1c_telemetry_decoder_gs_sptr beidou_b1c_make_telemetry_decoder_gs(
    const Gnss_Satellite& satellite,
    const Tlm_Conf& conf)
{
    return beidou_b1c_telemetry_decoder_gs_sptr(new beidou_b1c_telemetry_decoder_gs(satellite, conf));
}


beidou_b1c_telemetry_decoder_gs::beidou_b1c_telemetry_decoder_gs(
    const Gnss_Satellite& satellite,
    const Tlm_Conf& conf)
    : telemetry_impl_interface("beidou_b1c_telemetry_decoder_gs",
          gr::io_signature::make(1, 1, sizeof(Gnss_Synchro)),
          gr::io_signature::make(1, 1, sizeof(Gnss_Synchro))),
      d_dump_filename(conf.dump_filename),

      d_symbol_duration_ms(BEIDOU_B1C_CODE_PERIOD_MS),
      d_dump(conf.dump),
      d_dump_mat(conf.dump_mat),
      d_remove_dat(conf.remove_dat),
      d_enable_navdata_monitor(conf.enable_navdata_monitor),
      d_dump_crc_stats(conf.dump_crc_stats),
      d_tow_to_trk(conf.tow_to_trk)
{
    set_history(static_cast<unsigned int>(BEIDOU_CNAV1_FRAME_SYMBOLS));
    set_output_multiple(1);
    configure_basic_outputs();
    d_satellite = Gnss_Satellite(satellite.get_system(), satellite.get_PRN());
    DLOG(INFO) << "Initializing BeiDou B1C B-CNAV1 telemetry decoder for satellite " << d_satellite;
    if (d_enable_navdata_monitor)
        {
            message_port_register_out(pmt::mp("Nav_msg_from_TLM"));
            d_nav_msg_packet.system = std::string("C");
            d_nav_msg_packet.signal = std::string("1D");
        }
    if (d_dump_crc_stats)
        {
            d_Tlm_CRC_Stats = std::make_unique<Tlm_CRC_Stats>();
            d_Tlm_CRC_Stats->initialize(conf.dump_crc_stats_filename);
        }
    else
        {
            d_Tlm_CRC_Stats = nullptr;
        }
}


beidou_b1c_telemetry_decoder_gs::~beidou_b1c_telemetry_decoder_gs()
{
    tlm_cleanup_and_save_files(d_dump_file, d_dump_filename, d_dump, d_dump_mat, d_remove_dat);
}


void beidou_b1c_telemetry_decoder_gs::set_satellite(const Gnss_Satellite& satellite)
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
    d_satellite = Gnss_Satellite(satellite.get_system(), satellite.get_PRN());
    DLOG(INFO) << "BeiDou B1C telemetry decoder set to satellite " << d_satellite;
}


void beidou_b1c_telemetry_decoder_gs::set_channel(int channel)
{
    d_channel = channel;
    DLOG(INFO) << "BeiDou B1C B-CNAV1 telemetry channel set to " << channel;
    configure_dump_file(d_channel, d_dump, d_dump_filename, d_dump_file);
    configure_crc_stats_channel(d_channel, d_dump_crc_stats, d_Tlm_CRC_Stats);
}


void beidou_b1c_telemetry_decoder_gs::reset()
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
    d_sample_counter = 0;
    d_frame_sync_index = 0;
    d_TOW_at_current_symbol_ms = 0;
    d_flag_valid_word = false;
    d_flag_frame_sync = false;
    d_flag_PLL_180_deg_phase_locked = false;
    d_stat = 0;
    d_CRC_error_counter = 0;
    d_frame_end_phase = -1;
    d_valid_symbols = 0;
    d_prev_valid_symbol_output = false;
    d_nav.clear_flags();
    DLOG(INFO) << "BeiDou B1C telemetry decoder reset for satellite " << d_satellite;
}


void beidou_b1c_telemetry_decoder_gs::forecast(int noutput_items, gr_vector_int& ninput_items_required)
{
    ninput_items_required[0] = BEIDOU_CNAV1_FRAME_SYMBOLS + std::max(noutput_items, 1) - 1;
}


bool beidou_b1c_telemetry_decoder_gs::decode_frame_from_window(const Gnss_Synchro* window, bool invert)
{
    // The data symbols are in Prompt_I, whether the pilot is tracked or not
    std::vector<float> frame(static_cast<size_t>(BEIDOU_CNAV1_FRAME_SYMBOLS));
    for (int32_t i = 0; i < BEIDOU_CNAV1_FRAME_SYMBOLS; i++)
        {
            const auto sample = static_cast<float>(window[i].Prompt_I);
            frame[static_cast<size_t>(i)] = invert ? -sample : sample;
        }
    return d_nav.decode_frame_symbols(frame.data(), BEIDOU_CNAV1_FRAME_SYMBOLS, d_satellite.get_PRN());
}


void beidou_b1c_telemetry_decoder_gs::publish_navigation(double cn0_db_hz)
{
    if (d_nav.have_new_ephemeris())
        {
            auto eph = std::make_shared<Beidou_Cnav1_Ephemeris>(d_nav.get_ephemeris());
            eph->PRN = d_satellite.get_PRN();
            message_port_pub(pmt::mp("telemetry"), stamp_telemetry_message(pmt::make_any(eph), d_channel));
#if __cplusplus == 201103L
            const int default_precision = std::cout.precision();
#else
            const auto default_precision{std::cout.precision()};
#endif
            std::cout << "New BeiDou B-CNAV1 ephemeris in channel " << d_channel
                      << " from satellite " << d_satellite
                      << " with CN0=" << std::setprecision(2) << cn0_db_hz << std::setprecision(default_precision)
                      << " dB-Hz" << std::endl;
            LOG(INFO) << "New BeiDou B-CNAV1 ephemeris from PRN " << d_satellite.get_PRN()
                      << " in channel " << d_channel << " with CN0=" << cn0_db_hz << " dB-Hz";
        }
    if (d_nav.have_new_iono())
        {
            auto iono = std::make_shared<Beidou_Cnav1_Iono>(d_nav.get_iono());
            iono->valid = true;
            message_port_pub(pmt::mp("telemetry"), stamp_telemetry_message(pmt::make_any(iono), d_channel));
            DLOG(INFO) << "New BeiDou B-CNAV1 iono model from PRN " << d_satellite.get_PRN()
                       << " in channel " << d_channel;
        }
    if (d_nav.have_new_utc_model())
        {
            auto utc = std::make_shared<Beidou_Cnav1_Utc_Model>(d_nav.get_utc_model());
            utc->valid = true;
            message_port_pub(pmt::mp("telemetry"), stamp_telemetry_message(pmt::make_any(utc), d_channel));
            DLOG(INFO) << "New BeiDou B-CNAV1 UTC model from PRN " << d_satellite.get_PRN()
                       << " in channel " << d_channel;
        }
    if (d_nav.have_new_page_data())
        {
            Beidou_Cnav1_PageData_Message page_msg{};
            page_msg.PRN = d_satellite.get_PRN();
            page_msg.page_data = d_nav.get_page_data();
            message_port_pub(pmt::mp("telemetry"), stamp_telemetry_message(pmt::make_any(std::make_shared<Beidou_Cnav1_PageData_Message>(page_msg)), d_channel));
            DLOG(INFO) << "New BeiDou B-CNAV1 page data from PRN " << d_satellite.get_PRN()
                       << " in channel " << d_channel
                       << " PageID=" << d_nav.get_page_data().common.page_id;
        }
    // Same port as DNAV/GPS: bit chars for the nav-data monitor (not a placeholder label).
    if (d_enable_navdata_monitor && !d_nav.get_last_nav_bits().empty())
        {
            d_nav_msg_packet.prn = static_cast<int32_t>(d_satellite.get_PRN());
            d_nav_msg_packet.tow_at_current_symbol_ms = static_cast<int32_t>(d_TOW_at_current_symbol_ms);
            d_nav_msg_packet.nav_message = d_nav.get_last_nav_bits();
            const auto tmp_obj = std::make_shared<Nav_Message_Packet>(d_nav_msg_packet);
            message_port_pub(pmt::mp("Nav_msg_from_TLM"), pmt::make_any(tmp_obj));
            d_nav_msg_packet.nav_message.clear();
        }
    d_nav.clear_flags();
}


int beidou_b1c_telemetry_decoder_gs::general_work(
    int noutput_items,
    gr_vector_int& ninput_items,
    gr_vector_const_void_star& input_items,
    gr_vector_void_star& output_items)
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with the setters called by the control thread

    const auto* in = reinterpret_cast<const Gnss_Synchro*>(input_items[0]);
    auto* out = reinterpret_cast<Gnss_Synchro*>(output_items[0]);
    if (ninput_items[0] < BEIDOU_CNAV1_FRAME_SYMBOLS || noutput_items <= 0)
        {
            return 0;
        }

    const int32_t hist = BEIDOU_CNAV1_FRAME_SYMBOLS;
    const Gnss_Synchro* frame_window = in;
    Gnss_Synchro current_symbol = in[hist - 1];
    // Navigation data sent to the PVT is stamped with this symbol
    const TelemetryWorkScope symbol_stamp(this, current_symbol.Tracking_sample_counter);
    current_symbol.PRN = d_satellite.get_PRN();
    d_sample_counter++;

    const bool valid_symbol = current_symbol.Flag_valid_symbol_output;
    const bool just_locked_event = valid_symbol && !d_prev_valid_symbol_output;
    d_prev_valid_symbol_output = valid_symbol;

    // Valid symbols in a row, up to a frame length: then the whole window
    // holds data symbols taken after the secondary-code lock
    if (!valid_symbol)
        {
            d_valid_symbols = 0;
        }
    else if (d_valid_symbols < hist)
        {
            d_valid_symbols++;
        }

    // A frame is decoded only when the window holds it whole, from its first
    // symbol to the current one: a window that straddles two frames would mix
    // their SOH words and their subframes. The exception is the first valid
    // symbol, which can complete the frame received before the secondary-code
    // lock. Until the symbols at which frames end are known, from the pilot
    // secondary code or from a decoded frame, every window is tried: the PRN
    // and SOH words, the LDPC codes and the CRCs reject those that do not
    // hold a frame.
    const auto frame_symbols = static_cast<uint64_t>(hist);
    const auto symbol_phase = static_cast<int32_t>(d_sample_counter % frame_symbols);
    bool frame_decoded = false;
    bool invert = false;
    // The decoded frame ended at the symbol before the current one
    bool preceding_frame = false;

    if (valid_symbol && d_sample_counter >= frame_symbols)
        {
            if (d_stat == 0)
                {
                    if (just_locked_event || (d_sample_counter % B1C_REACQ_INTERVAL_SYMBOLS) == 0U)
                        {
                            const int32_t expected_prn = d_satellite.get_PRN();
                            const int32_t frame_start = find_frame_start_from_pilot(frame_window, expected_prn);
                            if (just_locked_event && frame_start == hist - 1)
                                {
                                    // The pilot places G0, the current symbol, at a frame start
                                    std::vector<float> frame;
                                    if (build_prelock_wrapped_frame(frame_window, expected_prn, frame))
                                        {
                                            frame_decoded = d_nav.decode_frame_symbols(frame.data(), hist, expected_prn);
                                            if (!frame_decoded)
                                                {
                                                    for (auto& symbol : frame)
                                                        {
                                                            symbol = -symbol;
                                                        }
                                                    frame_decoded = d_nav.decode_frame_symbols(frame.data(), hist, expected_prn);
                                                    invert = frame_decoded;
                                                }
                                            preceding_frame = frame_decoded;
                                        }
                                }
                            if (frame_start >= 0)
                                {
                                    // The window will hold a whole frame frame_start symbols from now
                                    d_frame_end_phase = static_cast<int32_t>((d_sample_counter + static_cast<uint64_t>(frame_start)) % frame_symbols);
                                }
                        }

                    // Without a pilot in Prompt_Q (the data component is tracked, or
                    // the pilot is too weak) the frames are found by trial
                    if (!frame_decoded && d_valid_symbols == hist && (d_frame_end_phase < 0 || symbol_phase == d_frame_end_phase))
                        {
                            frame_decoded = decode_frame_from_window(frame_window, false);
                            if (!frame_decoded)
                                {
                                    frame_decoded = decode_frame_from_window(frame_window, true);
                                    invert = frame_decoded;
                                }
                        }
                }
            else if (d_sample_counter > d_frame_sync_index && (d_sample_counter - d_frame_sync_index) % frame_symbols == 0U)
                {
                    // Use polarity confirmed at first sync.
                    invert = d_flag_PLL_180_deg_phase_locked;
                    frame_decoded = decode_frame_from_window(frame_window, invert);
                    if (!frame_decoded)
                        {
                            d_CRC_error_counter++;
                            if (d_dump_crc_stats && d_Tlm_CRC_Stats)
                                {
                                    d_Tlm_CRC_Stats->update_CRC_stats(false);
                                }
                            if (d_CRC_error_counter > CRC_ERROR_LIMIT)
                                {
                                    DLOG(INFO) << "B-CNAV1 frame sync lost for satellite " << d_satellite
                                               << " in channel " << d_channel;
                                    d_flag_frame_sync = false;
                                    d_flag_valid_word = false;
                                    d_stat = 0;
                                    d_CRC_error_counter = 0;
                                    // Keep looking for frames at the same boundaries
                                    d_frame_end_phase = symbol_phase;
                                }
                        }
                }

            if (frame_decoded)
                {
                    d_CRC_error_counter = 0;
                    d_flag_PLL_180_deg_phase_locked = invert;
                    // A first-lock wrap decodes F at G0, one symbol after F ended.
                    d_frame_sync_index = d_sample_counter - (preceding_frame ? 1U : 0U);
                    d_TOW_at_current_symbol_ms = compute_b1c_tow_ms_at_current_symbol(
                        d_nav.get_tow_s(), preceding_frame ? 1U : 0U, d_symbol_duration_ms);
                    d_flag_valid_word = true;
                    if (d_dump_crc_stats && d_Tlm_CRC_Stats)
                        {
                            d_Tlm_CRC_Stats->update_CRC_stats(true);
                        }
                    publish_navigation(current_symbol.CN0_dB_hz);

                    if (!d_flag_frame_sync)
                        {
                            d_flag_frame_sync = true;
                            d_stat = 2;
                            LOG(INFO) << "Successful frame synchronization in channel " << d_channel
                                      << " for satellite " << d_satellite
                                      << " with CN0=" << current_symbol.CN0_dB_hz << " dB-Hz";
#if __cplusplus == 201103L
                            const int default_precision = std::cout.precision();
#else
                            const auto default_precision{std::cout.precision()};
#endif
                            LOG(INFO) << "B-CNAV1 frame sync on channel " << d_channel
                                      << ", satellite " << d_satellite
                                      << ", TOW=" << std::setprecision(3) << d_nav.get_tow_s()
                                      << std::setprecision(default_precision) << " s" << std::endl;
                        }
                }
        }

    if (d_flag_valid_word && !frame_decoded)
        {
            d_TOW_at_current_symbol_ms += d_symbol_duration_ms;
            if (!current_symbol.Flag_valid_symbol_output)
                {
                    d_flag_valid_word = false;
                }
        }

    if (d_flag_PLL_180_deg_phase_locked)
        {
            current_symbol.Carrier_phase_rads += GNSS_PI;
            current_symbol.Flag_PLL_180_deg_phase_locked = true;
        }
    else
        {
            current_symbol.Flag_PLL_180_deg_phase_locked = false;
        }

    consume_each(1);

    if (d_flag_valid_word)
        {
            current_symbol.TOW_at_current_symbol_ms = d_TOW_at_current_symbol_ms;
            current_symbol.Flag_valid_word = true;
            if (d_dump)
                {
                    try
                        {
                            write_value(d_dump_file, static_cast<double>(d_TOW_at_current_symbol_ms) / 1000.0);
                            write_value(d_dump_file, current_symbol.Tracking_sample_counter);
                            write_value(d_dump_file, static_cast<double>(d_TOW_at_current_symbol_ms) / 1000.0);
                            write_value(d_dump_file, current_symbol.Prompt_I > 0.0 ? 1 : -1);
                            write_value(d_dump_file, static_cast<int32_t>(current_symbol.PRN));
                        }
                    catch (const std::ofstream::failure& e)
                        {
                            LOG(WARNING) << "Exception writing Telemetry BeiDou B1C dump file " << e.what();
                        }
                }
            if (d_tow_to_trk)
                {
                    const auto tow_obj = std::make_shared<TOW_to_trk>(TOW_to_trk(
                        std::string(current_symbol.Signal),
                        d_channel,
                        d_TOW_at_current_symbol_ms,
                        current_symbol.Tracking_sample_counter,
                        d_nav.get_ephemeris().WN,
                        d_satellite.get_PRN()));
                    message_port_pub(pmt::mp("telemetry_to_trk"), pmt::make_any(tow_obj));
                }
            out[0] = std::move(current_symbol);
            return 1;
        }
    // No valid TOW yet: forward the tracking data flagged as not valid for
    // pseudorange computation, so that the Monitor and the channel status see it
    current_symbol.Flag_valid_word = false;
    out[0] = std::move(current_symbol);
    return 1;
}
