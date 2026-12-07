/*!
 * \file gps_l5_telemetry_decoder_gs.cc
 * \brief Implementation of a CNAV message demodulator block
 * \author Antonio Ramos, 2017. antonio.ramos(at)cttc.es
 * \author Carles Fernandez Prades, 2017-2026. cfernandez(at)cttc.es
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


#include "gps_l5_telemetry_decoder_gs.h"
#include "GPS_L5.h"
#include "deterministic_clock.h"
#include "display.h"
#include "dump_logger_helper.h"
#include "gnss_sdr_make_unique.h"  // for std::make_unique in C++11
#include "gnss_synchro.h"
#include "gps_cnav_eop.h"
#include "gps_cnav_ephemeris.h"
#include "gps_cnav_iono.h"
#include "gps_cnav_utc_model.h"   // for Gps_CNAV_Utc_Model
#include "qzss_cnav_eop.h"        // for Qzss_CNAV_Eop
#include "qzss_cnav_iono.h"       // for Qzss_CNAV_Iono
#include "qzss_cnav_utc_model.h"  // for Qzss_CNAV_Utc_Model
#include "telemetry_message_stamp.h"
#include "tlm_conf.h"
#include "tlm_crc_stats.h"
#include "tlm_utils.h"
#include "tow_to_trk.h"
#include "tow_utils.h"  // for gnss_tow helpers
#include <gnuradio/io_signature.h>
#include <pmt/pmt.h>        // for make_any
#include <pmt/pmt_sugar.h>  // for mp
#include <bitset>           // for std::bitset
#include <iomanip>          // for std::setprecision
#include <iostream>         // for std::cout

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

gps_l5_telemetry_decoder_gs_sptr
gps_l5_make_telemetry_decoder_gs(const Tlm_Conf &conf, CnavSystem system)
{
    return gps_l5_telemetry_decoder_gs_sptr(new gps_l5_telemetry_decoder_gs(conf, system));
}


gps_l5_telemetry_decoder_gs::gps_l5_telemetry_decoder_gs(const Tlm_Conf &conf,
    CnavSystem system)
    : telemetry_impl_interface("gps_l5_telemetry_decoder_gs",
          gr::io_signature::make(1, 1, sizeof(Gnss_Synchro)),
          gr::io_signature::make(1, 1, sizeof(Gnss_Synchro))),
      d_system(system),
      d_dump_filename(conf.dump_filename),
      d_sample_counter(0),
      d_last_valid_preamble(0),
      d_channel(0),
      d_TOW_at_current_symbol_ms(0U),
      d_TOW_at_Preamble_ms(0U),
      d_max_symbols_without_valid_frame(GPS_L5_CNAV_DATA_PAGE_BITS * GPS_L5_SYMBOLS_PER_BIT * 10),  // rise alarm if 20 consecutive subframes have no valid CRC
      d_flag_PLL_180_deg_phase_locked(false),
      d_flag_valid_word(false),
      d_sent_tlm_failed_msg(false),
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
            // register nav message monitor out
            this->message_port_register_out(pmt::mp("Nav_msg_from_TLM"));
            if (d_system == CnavSystem::GPS)
                {
                    d_nav_msg_packet.system = std::string("G");
                    d_nav_msg_packet.signal = std::string("L5");
                }
            else
                {
                    d_nav_msg_packet.system = std::string("J");
                    d_nav_msg_packet.signal = std::string("J5");
                }
        }

    d_CNAV_Message = std::make_unique<Gps_CNAV_Navigation_Message>(d_system);
    DLOG(INFO) << ((d_system == CnavSystem::GPS) ? "GPS" : "QZSS") << " L5 TELEMETRY PROCESSING: satellite " << d_satellite;

    // initialize the CNAV frame decoder (libswiftcnav)
    cnav_msg_decoder_init(&d_cnav_decoder);

    if (d_dump_crc_stats)
        {
            // initialize the telemetry CRC statistics class
            d_Tlm_CRC_Stats = std::make_unique<Tlm_CRC_Stats>();
            d_Tlm_CRC_Stats->initialize(conf.dump_crc_stats_filename);
        }
    else
        {
            d_Tlm_CRC_Stats = nullptr;
        }
}


gps_l5_telemetry_decoder_gs::~gps_l5_telemetry_decoder_gs()
{
    DLOG(INFO) << ((d_system == CnavSystem::GPS) ? "GPS" : "QZSS") << " L5 Telemetry decoder block (channel " << d_channel << ") destructor called.";
    tlm_cleanup_and_save_files(d_dump_file, d_dump_filename, d_dump, d_dump_mat, d_remove_dat);
}


void gps_l5_telemetry_decoder_gs::set_satellite(const Gnss_Satellite &satellite)
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
    d_satellite = Gnss_Satellite(satellite.get_system(), satellite.get_PRN());
    DLOG(INFO) << ((d_system == CnavSystem::GPS) ? "GPS" : "QZSS")
               << " L5 CNAV telemetry decoder in channel "
               << this->d_channel << " set to satellite " << d_satellite;
    d_CNAV_Message = std::make_unique<Gps_CNAV_Navigation_Message>(d_system);
}


void gps_l5_telemetry_decoder_gs::set_channel(int32_t channel)
{
    d_channel = channel;
    DLOG(INFO) << ((d_system == CnavSystem::GPS) ? "GPS" : "QZSS")
               << " L5 CNAV channel set to " << channel;

    configure_dump_file(d_channel, d_dump, d_dump_filename, d_dump_file);
    configure_crc_stats_channel(d_channel, d_dump_crc_stats, d_Tlm_CRC_Stats);
    d_CNAV_Message = std::make_unique<Gps_CNAV_Navigation_Message>(d_system);
}


void gps_l5_telemetry_decoder_gs::reset()
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
    cnav_msg_decoder_init(&d_cnav_decoder);
    d_last_valid_preamble = d_sample_counter;
    d_TOW_at_current_symbol_ms = 0;
    d_sent_tlm_failed_msg = false;
    d_flag_valid_word = false;
    d_flag_PLL_180_deg_phase_locked = false;
    DLOG(INFO) << "Telemetry decoder reset for satellite " << d_satellite;
}


int gps_l5_telemetry_decoder_gs::general_work(int noutput_items __attribute__((unused)),
    gr_vector_int &ninput_items __attribute__((unused)),
    gr_vector_const_void_star &input_items,
    gr_vector_void_star &output_items)
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with the setters called by the control thread

    // get pointers on in- and output gnss-synchro objects
    auto *out = reinterpret_cast<Gnss_Synchro *>(output_items[0]);            // Get the output buffer pointer
    const auto *in = reinterpret_cast<const Gnss_Synchro *>(input_items[0]);  // Get the input buffer pointer

    // UPDATE GNSS SYNCHRO DATA
    Gnss_Synchro current_synchro_data{};  // structure to save the synchronization information and send the output object to the next block
    // 1. Copy the current tracking output
    current_synchro_data = in[0];
    // Navigation data sent to the PVT is stamped with this symbol
    const TelemetryWorkScope symbol_stamp(this, current_synchro_data.Tracking_sample_counter);
    consume_each(1);  // one by one

    // check if there is a problem with the telemetry of the current satellite
    d_sample_counter++;  // count for the processed symbols
    if (d_sent_tlm_failed_msg == false)
        {
            if ((d_sample_counter - d_last_valid_preamble) > d_max_symbols_without_valid_frame)
                {
                    const int message = 1;  // bad telemetry
                    if (DeterministicClock::instance().enabled())
                        {
                            // Record before releasing progress; tracking reads this in its work call
                            DeterministicClock::instance().report_telemetry_fault(d_channel, current_synchro_data.Tracking_sample_counter);
                        }
                    else
                        {
                            this->message_port_pub(pmt::mp("telemetry_to_trk"), pmt::make_any(message));
                        }
                    d_sent_tlm_failed_msg = true;
                }
        }

    cnav_msg_t msg;
    uint32_t delay;
    const auto symbol_clip = static_cast<uint8_t>(current_synchro_data.Prompt_Q > 0) * 255;
    // 2. Add the telemetry decoder information
    // check if new CNAV frame is available
    bool new_page = cnav_msg_decoder_add_symbol(&d_cnav_decoder, symbol_clip, &msg, &delay);
    if (d_dump_crc_stats)
        {
            // update CRC statistics: one test per message checked under message lock
            if (d_cnav_decoder.crc_failed)
                {
                    d_Tlm_CRC_Stats->update_CRC_stats(false);
                }
            if (new_page)
                {
                    d_Tlm_CRC_Stats->update_CRC_stats(true);
                }
        }

    if (new_page)
        {
            // polarity of the symbols of this message, which has passed the CRC check
            d_flag_PLL_180_deg_phase_locked = msg.inverted;
            std::bitset<GPS_L5_CNAV_DATA_PAGE_BITS> raw_bits;
            // Expand packet bits to bitsets. Notice the reverse order of the bits sequence, required by the CNAV message decoder
            for (uint32_t i = 0; i < GPS_L5_CNAV_DATA_PAGE_BITS; i++)
                {
                    raw_bits[GPS_L5_CNAV_DATA_PAGE_BITS - 1 - i] = ((msg.raw_msg[i / 8] >> (7 - i % 8)) & 1U);
                }

            if (d_enable_navdata_monitor)
                {
                    d_nav_msg_packet.nav_message = raw_bits.to_string();
                }

            d_CNAV_Message->decode_page(raw_bits);

            // Push the new navigation data to the queues
            if (d_CNAV_Message->have_new_ephemeris() == true)
                {
                    // get ephemeris object for this SV
                    const std::shared_ptr<Gps_CNAV_Ephemeris> tmp_obj = std::make_shared<Gps_CNAV_Ephemeris>(d_CNAV_Message->get_ephemeris());
                    this->message_port_pub(pmt::mp("telemetry"), stamp_telemetry_message(pmt::make_any(tmp_obj), d_channel));
                    const auto default_precision = std::cout.precision();
                    std::cout << TEXT_MAGENTA << "New " << ((d_system == CnavSystem::GPS) ? "GPS" : "QZSS")
                              << " L5 CNAV message received in channel " << d_channel
                              << ": ephemeris from satellite " << d_satellite
                              << " with CN0=" << std::setprecision(2) << current_synchro_data.CN0_dB_hz
                              << std::setprecision(default_precision) << " dB-Hz" << TEXT_RESET << std::endl;
                }
            if (d_CNAV_Message->have_new_eop() == true)
                {
                    if (d_system == CnavSystem::QZSS)
                        {
                            const std::shared_ptr<Qzss_CNAV_Eop> tmp_obj = std::make_shared<Qzss_CNAV_Eop>(d_CNAV_Message->get_eop());
                            this->message_port_pub(pmt::mp("telemetry"), stamp_telemetry_message(pmt::make_any(tmp_obj), d_channel));
                        }
                    else
                        {
                            const std::shared_ptr<Gps_CNAV_Eop> tmp_obj = std::make_shared<Gps_CNAV_Eop>(d_CNAV_Message->get_eop());
                            this->message_port_pub(pmt::mp("telemetry"), stamp_telemetry_message(pmt::make_any(tmp_obj), d_channel));
                        }
                    const auto default_precision = std::cout.precision();
                    std::cout << TEXT_MAGENTA << "New " << ((d_system == CnavSystem::GPS) ? "GPS" : "QZSS")
                              << " L5 CNAV message received in channel " << d_channel
                              << ": Earth orientation parameters from satellite " << d_satellite
                              << " with CN0=" << std::setprecision(2) << current_synchro_data.CN0_dB_hz
                              << std::setprecision(default_precision) << " dB-Hz" << TEXT_RESET << std::endl;
                }
            if (d_CNAV_Message->have_new_iono() == true)
                {
                    if (d_system == CnavSystem::QZSS)
                        {
                            // QZSS broadcasts its own Klobuchar coefficients (the Wide Area
                            // set in Message Type 30); keep them separate from the GPS ones
                            const std::shared_ptr<Qzss_CNAV_Iono> tmp_obj = std::make_shared<Qzss_CNAV_Iono>(d_CNAV_Message->get_iono());
                            this->message_port_pub(pmt::mp("telemetry"), stamp_telemetry_message(pmt::make_any(tmp_obj), d_channel));
                        }
                    else
                        {
                            const std::shared_ptr<Gps_CNAV_Iono> tmp_obj = std::make_shared<Gps_CNAV_Iono>(d_CNAV_Message->get_iono());
                            this->message_port_pub(pmt::mp("telemetry"), stamp_telemetry_message(pmt::make_any(tmp_obj), d_channel));
                        }
                    const auto default_precision = std::cout.precision();
                    std::cout << TEXT_MAGENTA << "New " << ((d_system == CnavSystem::GPS) ? "GPS" : "QZSS")
                              << " L5 CNAV message received in channel " << d_channel
                              << ": iono model parameters from satellite " << d_satellite
                              << " with CN0=" << std::setprecision(2) << current_synchro_data.CN0_dB_hz << std::setprecision(default_precision)
                              << " dB-Hz" << TEXT_RESET << std::endl;
                }

            if (d_CNAV_Message->have_new_utc_model() == true)
                {
                    if (d_system == CnavSystem::QZSS)
                        {
                            // The QZSS UTC offset refers to UTC(NICT), not to UTC(USNO)
                            const std::shared_ptr<Qzss_CNAV_Utc_Model> tmp_obj = std::make_shared<Qzss_CNAV_Utc_Model>(d_CNAV_Message->get_utc_model());
                            this->message_port_pub(pmt::mp("telemetry"), stamp_telemetry_message(pmt::make_any(tmp_obj), d_channel));
                        }
                    else
                        {
                            const std::shared_ptr<Gps_CNAV_Utc_Model> tmp_obj = std::make_shared<Gps_CNAV_Utc_Model>(d_CNAV_Message->get_utc_model());
                            this->message_port_pub(pmt::mp("telemetry"), stamp_telemetry_message(pmt::make_any(tmp_obj), d_channel));
                        }
                    const auto default_precision = std::cout.precision();
                    std::cout << TEXT_MAGENTA << "New " << ((d_system == CnavSystem::GPS) ? "GPS" : "QZSS")
                              << " L5 CNAV message received in channel " << d_channel
                              << ": UTC model parameters from satellite " << d_satellite
                              << " with CN0=" << std::setprecision(2) << current_synchro_data.CN0_dB_hz
                              << std::setprecision(default_precision) << " dB-Hz" << TEXT_RESET << std::endl;
                }

            // update TOW at the preamble instant
            const auto decoded_tow_ms = static_cast<int64_t>(msg.tow) * 6000LL;
            const auto symbol_delay_ms = static_cast<int64_t>(delay + 12) * static_cast<int64_t>(GPS_L5I_SYMBOL_PERIOD_MS);
            d_TOW_at_Preamble_ms = gnss_tow::wrap_ms(decoded_tow_ms);

            // The time of the last input symbol can be computed from the message ToW and
            // delay by the formulae:
            // \code
            // symbolTime_ms = msg->tow * 6000 + *pdelay * 10 + (12 * 10); 12 symbols of the encoder's transitory

            // check TOW update consistency
            const uint32_t last_d_TOW_at_current_symbol_ms = d_TOW_at_current_symbol_ms;
            d_TOW_at_current_symbol_ms = gnss_tow::wrap_ms(decoded_tow_ms + symbol_delay_ms);
            const uint32_t tow_update_error_ms = gnss_tow::circular_error_ms(d_TOW_at_current_symbol_ms, last_d_TOW_at_current_symbol_ms);
            if (last_d_TOW_at_current_symbol_ms != 0 && tow_update_error_ms > GPS_L5I_SYMBOL_PERIOD_MS)
                {
                    DLOG(INFO) << "Warning: " << ((d_system == CnavSystem::GPS) ? "GPS" : "QZSS")
                               << " L5 TOW update in ch " << d_channel
                               << " does not match the TLM TOW counter " << tow_update_error_ms << " ms "
                               << " with delay: " << delay << " msg tow: " << decoded_tow_ms << " ms \n";

                    d_TOW_at_current_symbol_ms = 0;
                    d_flag_valid_word = false;
                }
            else
                {
                    d_last_valid_preamble = d_sample_counter;
                    d_flag_valid_word = true;
                    LOG(INFO) << "Successful frame synchronization in channel " << d_channel << " for satellite " << this->d_satellite
                              << " at sample_counter=" << d_sample_counter;
                }

            if (d_enable_navdata_monitor && !d_nav_msg_packet.nav_message.empty())
                {
                    d_nav_msg_packet.prn = static_cast<int32_t>(current_synchro_data.PRN);
                    d_nav_msg_packet.tow_at_current_symbol_ms = static_cast<int32_t>(d_TOW_at_current_symbol_ms);
                    const std::shared_ptr<Nav_Message_Packet> tmp_obj = std::make_shared<Nav_Message_Packet>(d_nav_msg_packet);
                    this->message_port_pub(pmt::mp("Nav_msg_from_TLM"), pmt::make_any(tmp_obj));
                    d_nav_msg_packet.nav_message = "";
                }
        }
    else
        {
            if (d_flag_valid_word)
                {
                    d_TOW_at_current_symbol_ms = gnss_tow::add_ms(d_TOW_at_current_symbol_ms, GPS_L5I_SYMBOL_PERIOD_MS);
                    if (current_synchro_data.Flag_valid_symbol_output == false)
                        {
                            d_flag_valid_word = false;
                        }
                }
        }

    if (d_flag_valid_word == true)
        {
            if (d_flag_PLL_180_deg_phase_locked == true)
                {
                    // correct the accumulated phase for the Costas loop phase shift, if required
                    current_synchro_data.Carrier_phase_rads += GNSS_PI;
                    current_synchro_data.Flag_PLL_180_deg_phase_locked = true;
                }
            else
                {
                    current_synchro_data.Flag_PLL_180_deg_phase_locked = false;
                }
            current_synchro_data.TOW_at_current_symbol_ms = d_TOW_at_current_symbol_ms;
            current_synchro_data.Flag_valid_word = d_flag_valid_word;

            if (d_dump == true)
                {
                    // MULTIPLEXED FILE RECORDING - Record results to file
                    try
                        {
                            write_value(d_dump_file, static_cast<double>(d_TOW_at_current_symbol_ms) / 1000.0);
                            write_value(d_dump_file, current_synchro_data.Tracking_sample_counter);
                            write_value(d_dump_file, static_cast<double>(d_TOW_at_Preamble_ms) / 1000.0);
                            write_value(d_dump_file, (current_synchro_data.Prompt_Q > 0.0 ? 1 : -1));
                            write_value(d_dump_file, static_cast<int32_t>(current_synchro_data.PRN));
                        }
                    catch (const std::ofstream::failure &e)
                        {
                            LOG(WARNING) << "Exception writing Telemetry "
                                         << ((d_system == CnavSystem::GPS) ? "GPS" : "QZSS")
                                         << " L5 dump file " << e.what();
                        }
                }

            // SEND TOW TO THE TRACKING BLOCK
            if (d_tow_to_trk)
                {
                    const std::shared_ptr<TOW_to_trk> tmp_tow_obj = std::make_shared<TOW_to_trk>(
                        std::string(((d_system == CnavSystem::GPS) ? "L5" : "J5")),
                        d_channel,
                        d_TOW_at_current_symbol_ms,
                        current_synchro_data.Tracking_sample_counter,
                        d_CNAV_Message->get_ephemeris().WN, d_satellite.get_PRN());
                    this->message_port_pub(pmt::mp("telemetry_to_trk"), pmt::make_any(tmp_tow_obj));
                }

            // 3. Make the output (move the object contents to the GNURadio reserved memory)
            out[0] = std::move(current_synchro_data);
            return 1;
        }
    // No valid TOW yet: forward the tracking data flagged as not valid for
    // pseudorange computation, so that the Monitor and the channel status see it
    current_synchro_data.Flag_valid_word = false;
    out[0] = std::move(current_synchro_data);
    return 1;
}
