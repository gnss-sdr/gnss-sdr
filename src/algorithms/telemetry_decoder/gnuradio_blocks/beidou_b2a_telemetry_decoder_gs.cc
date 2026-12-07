/*!
 * \file beidou_b2a_telemetry_decoder_gs.cc
 * \brief BeiDou B2a B-CNAV2 telemetry decoder
 * \author huangchuhan, 2026. huangchh37(at)mail2.sysu.edu.cn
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

#include "beidou_b2a_telemetry_decoder_gs.h"
#include "Beidou_B2a.h"
#include "Beidou_DNAV.h"
#include "GNSS_MATH_CONSTANTS.h"
#include "beidou_cnav1_ephemeris.h"
#include "display.h"
#include "gnss_satellite.h"
#include "gnss_synchro.h"
#include "telemetry_message_stamp.h"
#include "tlm_crc_stats.h"
#include "tlm_utils.h"
#include "tow_to_trk.h"
#include <pmt/pmt.h>
#include <pmt/pmt_sugar.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

namespace
{
// ICD data secondary code 00010 mapped as {+1, +1, +1, -1, +1}.
constexpr float SECOND_CODE[BEIDOU_B2A_SECONDARY_CODE_LENGTH] = {1.0F, 1.0F, 1.0F, -1.0F, 1.0F};
// First CRC failure at the expected frame boundary drops sync immediately so
// the next 1 ms samples resume a sliding preamble search. Waiting for several
// consecutive CRC failures (the B1C long-file failure mode) would keep
// publishing a coasted TOW on a slipped alignment. With the soft two-frame
// preamble detector the search re-acquires the next preamble, so holding the
// alignment would not recover more frames.
}  // namespace


beidou_b2a_telemetry_decoder_gs_sptr beidou_b2a_make_telemetry_decoder_gs(
    const Gnss_Satellite& satellite, const Tlm_Conf& conf)
{
    return beidou_b2a_telemetry_decoder_gs_sptr(new beidou_b2a_telemetry_decoder_gs(satellite, conf));
}


beidou_b2a_telemetry_decoder_gs::beidou_b2a_telemetry_decoder_gs(const Gnss_Satellite& satellite, const Tlm_Conf& conf)
    : telemetry_impl_interface("beidou_b2a_telemetry_decoder_gs",
          gr::io_signature::make(1, 1, sizeof(Gnss_Synchro)),
          gr::io_signature::make(1, 1, sizeof(Gnss_Synchro))),
      d_satellite(satellite),
      d_dump_filename(conf.dump_filename),
      d_dump(conf.dump),
      d_dump_mat(conf.dump_mat),
      d_remove_dat(conf.remove_dat),
      d_enable_navdata_monitor(conf.enable_navdata_monitor),
      d_dump_crc_stats(conf.dump_crc_stats),
      d_tow_to_trk(conf.tow_to_trk)
{
    configure_basic_outputs();
    if (d_enable_navdata_monitor)
        {
            this->message_port_register_out(pmt::mp("Nav_msg_from_TLM"));
            d_nav_msg_packet.system = std::string("C");
            d_nav_msg_packet.signal = std::string("5D");
        }
}


beidou_b2a_telemetry_decoder_gs::~beidou_b2a_telemetry_decoder_gs()
{
    tlm_cleanup_and_save_files(d_dump_file, d_dump_filename, d_dump, d_dump_mat, d_remove_dat);
}


void beidou_b2a_telemetry_decoder_gs::set_satellite(const Gnss_Satellite& satellite)
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
    if (d_satellite.get_system() != satellite.get_system() ||
        d_satellite.get_PRN() != satellite.get_PRN())
        {
            reset_decoder_state();
        }
    d_satellite = Gnss_Satellite(satellite.get_system(), satellite.get_PRN());
    d_nav_msg_packet.prn = static_cast<int32_t>(d_satellite.get_PRN());
}


void beidou_b2a_telemetry_decoder_gs::set_channel(int channel)
{
    d_channel = channel;
    configure_dump_file(d_channel, d_dump, d_dump_filename, d_dump_file);
    configure_crc_stats_channel(d_channel, d_dump_crc_stats, d_Tlm_CRC_Stats);
}


void beidou_b2a_telemetry_decoder_gs::reset()
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
    reset_decoder_state();
}


void beidou_b2a_telemetry_decoder_gs::reset_decoder_state()
{
    d_symbol_history.clear();
    d_flag_frame_sync = false;
    d_flag_valid_word = false;
    d_flag_PLL_180_deg_phase_locked = false;
    d_CRC_error_counter = 0;
    d_sample_counter = 0;
    d_preamble_index = 0;
    d_TOW_at_current_symbol_ms = 0;
    d_nav.reset();
}


void beidou_b2a_telemetry_decoder_gs::forecast(int noutput_items, gr_vector_int& ninput_items_required)
{
    ninput_items_required[0] = noutput_items;
}


void beidou_b2a_telemetry_decoder_gs::publish_navigation(double cn0_db_hz)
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
            std::cout << TEXT_MAGENTA << "New BeiDou B-CNAV2 ephemeris in channel " << d_channel
                      << " from satellite " << d_satellite
                      << " with CN0=" << std::setprecision(2) << cn0_db_hz << std::setprecision(default_precision)
                      << " dB-Hz" << TEXT_RESET << std::endl;
            LOG(INFO) << "New BeiDou B-CNAV2 ephemeris from PRN " << d_satellite.get_PRN();
        }
    if (d_enable_navdata_monitor && !d_nav.get_last_nav_bits().empty())
        {
            d_nav_msg_packet.prn = static_cast<int32_t>(d_satellite.get_PRN());
            d_nav_msg_packet.tow_at_current_symbol_ms = static_cast<int32_t>(d_TOW_at_current_symbol_ms);
            d_nav_msg_packet.nav_message = d_nav.get_last_nav_bits();
            message_port_pub(pmt::mp("Nav_msg_from_TLM"), pmt::make_any(std::make_shared<Nav_Message_Packet>(d_nav_msg_packet)));
        }
    d_nav.clear_flags();
}


bool beidou_b2a_telemetry_decoder_gs::preamble_detected() const
{
    // Soft, scale-independent statistic on the 1 ms samples of the candidate
    // frame start, combined with the preamble one frame earlier when available.
    if (d_symbol_history.size() < static_cast<size_t>(BEIDOU_CNAV2_FRAME_MS))
        {
            return false;
        }
    std::array<float, BEIDOU_CNAV2_PREAMBLE_MS> current{};
    std::array<float, BEIDOU_CNAV2_PREAMBLE_MS> previous{};
    std::copy_n(d_symbol_history.end() - BEIDOU_CNAV2_FRAME_MS, BEIDOU_CNAV2_PREAMBLE_MS, current.begin());
    const bool have_previous = d_symbol_history.size() >= 2U * static_cast<size_t>(BEIDOU_CNAV2_FRAME_MS);
    if (have_previous)
        {
            std::copy_n(d_symbol_history.end() - 2 * BEIDOU_CNAV2_FRAME_MS, BEIDOU_CNAV2_PREAMBLE_MS, previous.begin());
        }
    return Beidou_Cnav2_Navigation_Message::preamble_detection_statistic(
               current.data(), have_previous ? previous.data() : nullptr) >= BEIDOU_CNAV2_PREAMBLE_DETECTION_THRESHOLD;
}


bool beidou_b2a_telemetry_decoder_gs::try_decode_frame()
{
    if (d_symbol_history.size() < static_cast<size_t>(BEIDOU_CNAV2_FRAME_MS))
        {
            return false;
        }

    std::array<float, BEIDOU_CNAV2_FRAME_SYMBOLS> nav{};
    auto it = d_symbol_history.end() - BEIDOU_CNAV2_FRAME_MS;
    for (int32_t i = 0; i < BEIDOU_CNAV2_FRAME_SYMBOLS; i++)
        {
            float acc = 0.0F;
            for (float k : SECOND_CODE)
                {
                    acc += (*it) * k;
                    ++it;
                }
            nav[static_cast<size_t>(i)] = acc;
        }
    return d_nav.decode_frame_symbols(nav.data(), BEIDOU_CNAV2_FRAME_SYMBOLS, d_satellite.get_PRN());
}


int beidou_b2a_telemetry_decoder_gs::general_work(
    int noutput_items,
    gr_vector_int& ninput_items,
    gr_vector_const_void_star& input_items,
    gr_vector_void_star& output_items)
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with the setters called by the control thread

    if ((noutput_items < 1) || (ninput_items[0] < 1))
        {
            return 0;
        }
    const auto* in = reinterpret_cast<const Gnss_Synchro*>(input_items[0]);
    auto* out = reinterpret_cast<Gnss_Synchro*>(output_items[0]);
    Gnss_Synchro current = in[0];
    // Navigation data sent to the PVT is stamped with this symbol
    const TelemetryWorkScope symbol_stamp(this, current.Tracking_sample_counter);
    current.PRN = d_satellite.get_PRN();
    current.Flag_valid_word = false;
    bool frame_decoded = false;

    if (current.Flag_valid_symbol_output)
        {
            d_sample_counter++;
            d_symbol_history.push_back(static_cast<float>(current.Prompt_I));
            if (d_symbol_history.size() > 2U * static_cast<size_t>(BEIDOU_CNAV2_FRAME_MS))
                {
                    d_symbol_history.pop_front();
                }

            const bool history_ready =
                d_symbol_history.size() >= static_cast<size_t>(BEIDOU_CNAV2_FRAME_MS);
            const bool at_frame_boundary =
                d_flag_frame_sync && (d_sample_counter > d_preamble_index) &&
                ((d_sample_counter - d_preamble_index) % static_cast<uint64_t>(BEIDOU_CNAV2_FRAME_MS)) == 0U;
            const bool try_now = history_ready &&
                                 (at_frame_boundary || (!d_flag_frame_sync && preamble_detected()));

            if (try_now)
                {
                    if (try_decode_frame())
                        {
                            frame_decoded = true;
                            d_flag_frame_sync = true;
                            d_CRC_error_counter = 0;
                            d_flag_valid_word = true;
                            d_flag_PLL_180_deg_phase_locked = d_nav.last_frame_inverted();
                            d_preamble_index = d_sample_counter;
                            const int32_t sow = d_nav.last_sow();
                            LOG(INFO) << "B-CNAV2 CRC ok ch " << d_channel
                                      << " " << d_satellite
                                      << " MT" << d_nav.last_mes_type()
                                      << " SOW=" << sow
                                      << " eph=" << (d_nav.have_new_ephemeris() ? "yes" : "no");
                            if (sow >= 0)
                                {
                                    const double tow_gpst_s = static_cast<double>(sow) +
                                                              static_cast<double>(BEIDOU_DNAV_BDT2GPST_LEAP_SEC_OFFSET);
                                    d_TOW_at_current_symbol_ms = static_cast<uint32_t>(std::fmod(
                                        tow_gpst_s * 1000.0 + static_cast<double>(BEIDOU_CNAV2_FRAME_MS),
                                        604800000.0));
                                }
                            if (d_Tlm_CRC_Stats)
                                {
                                    d_Tlm_CRC_Stats->update_CRC_stats(true);
                                }
                            publish_navigation(current.CN0_dB_hz);
                        }
                    else if (d_flag_frame_sync)
                        {
                            d_CRC_error_counter++;
                            if (d_Tlm_CRC_Stats)
                                {
                                    d_Tlm_CRC_Stats->update_CRC_stats(false);
                                }
                            d_flag_frame_sync = false;
                            d_flag_valid_word = false;
                            d_CRC_error_counter = 0;
                            LOG(INFO) << "B-CNAV2 frame sync lost for satellite "
                                      << d_satellite
                                      << " (CRC fail, resume preamble search)";
                        }
                }
        }

    if (d_flag_valid_word && !frame_decoded)
        {
            if (current.Flag_valid_symbol_output)
                {
                    d_TOW_at_current_symbol_ms = static_cast<uint32_t>(
                        (static_cast<uint64_t>(d_TOW_at_current_symbol_ms) + 1U) % 604800000ULL);
                }
            else
                {
                    d_flag_valid_word = false;
                }
        }

    if (d_flag_valid_word)
        {
            current.Flag_valid_word = true;
            current.TOW_at_current_symbol_ms = d_TOW_at_current_symbol_ms;
            if (d_flag_PLL_180_deg_phase_locked)
                {
                    // correct the accumulated phase for the Costas loop phase shift, if required
                    current.Carrier_phase_rads += GNSS_PI;
                    current.Flag_PLL_180_deg_phase_locked = true;
                }
            else
                {
                    current.Flag_PLL_180_deg_phase_locked = false;
                }
            if (d_tow_to_trk)
                {
                    const auto tow_obj = std::make_shared<TOW_to_trk>(TOW_to_trk(
                        std::string("5D"),
                        d_channel,
                        d_TOW_at_current_symbol_ms,
                        current.Tracking_sample_counter,
                        d_nav.get_ephemeris().WN,
                        d_satellite.get_PRN()));
                    message_port_pub(pmt::mp("telemetry_to_trk"), pmt::make_any(tow_obj));
                }
        }

    *out = current;
    consume_each(1);
    return 1;
}
