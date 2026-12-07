/*!
 * \file galileo_telemetry_decoder_gs.h
 * \brief Implementation of a Galileo unified INAV and FNAV message demodulator
 * block
 * \author Javier Arribas 2018. jarribas(at)cttc.es
 * \author Carles Fernandez, 2021-2022. cfernandez(at)cttc.es
 *
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * Copyright (C) 2010-2022  (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */


#ifndef GNSS_SDR_GALILEO_TELEMETRY_DECODER_GS_H
#define GNSS_SDR_GALILEO_TELEMETRY_DECODER_GS_H

#include "galileo_cnav_message.h"  // for Galileo_Cnav_Message
#include "galileo_fnav_message.h"  // for Galileo_Fnav_Message
#include "galileo_inav_message.h"  // for Galileo_Inav_Message
#include "gnss_time.h"
#include "nav_message_packet.h"
#include "telemetry_impl_interface.h"  // for telemetry_impl_interface
#include <boost/circular_buffer.hpp>   // for boost::circular_buffer


/** \addtogroup Telemetry_Decoder
 * \{ */
/** \addtogroup Telemetry_Decoder_gnuradio_blocks
 * \{ */

class Viterbi_Decoder;               // forward declaration
class Gnss_Synchro;                  // forward declaration
class galileo_telemetry_decoder_gs;  // forward declaration

using galileo_telemetry_decoder_gs_sptr = gnss_shared_ptr<galileo_telemetry_decoder_gs>;

galileo_telemetry_decoder_gs_sptr galileo_make_telemetry_decoder_gs(const Tlm_Conf &conf, int frame_type);

/*!
 * \brief This class implements a block that decodes the INAV and FNAV data defined in Galileo ICD
 */
class galileo_telemetry_decoder_gs : public telemetry_impl_interface
{
public:
    ~galileo_telemetry_decoder_gs() override;
    void set_satellite(const Gnss_Satellite &satellite) override;  //!< Set satellite PRN
    void set_channel(int32_t channel) override;                    //!< Set receiver's channel
    void reset() override;

    /*!
     * \brief This is where all signal processing takes place
     */
    int general_work(int noutput_items, gr_vector_int &ninput_items,
        gr_vector_const_void_star &input_items, gr_vector_void_star &output_items) override;

private:
    friend galileo_telemetry_decoder_gs_sptr galileo_make_telemetry_decoder_gs(const Tlm_Conf &conf, int frame_type);

    galileo_telemetry_decoder_gs(const Tlm_Conf &conf, int frame_type);

    struct CnavPageReceptionTime
    {
        uint32_t week;
        uint32_t tow_ms;
    };

    // Callers must hold d_setlock while resetting or checking decoder state.
    void reset_decoder_state();
    void check_tlm_separation(uint64_t sample_stamp);
    // Correlation of the preamble with the history symbols starting at offset
    int32_t preamble_correlation(uint32_t offset) const;
    // Polarity of a preamble at a known position, if it can be read: the
    // correlation reaches the threshold and, for a partial match, the soft
    // symbol correlation has the same sign
    bool read_preamble_polarity(uint32_t offset, int32_t threshold, bool &inverted) const;

    void msg_handler_read_galileo_tow_map(const pmt::pmt_t &msg);
    void clear_galileo_tow_map_entry();
    void publish_galileo_tow_map_entry(uint32_t week, uint32_t tow_ms, uint64_t sample_counter);
    void publish_current_galileo_tow_map_entry(uint64_t sample_counter);
    void read_galileo_tow_history(uint64_t sample_counter);
    bool update_known_galileo_week(int32_t week);
    bool set_current_tow_from_preamble(uint32_t preamble_week, uint32_t preamble_tow_ms, int64_t delay_ms);
    void advance_current_tow(int64_t delta_ms);
    void capture_pending_reduced_ced(double cn0);
    void publish_pending_reduced_ced();
    CnavPageReceptionTime get_cnav_page_reception_time(const Gnss_Synchro &current_symbol) const;
    void deinterleaver(int32_t rows, int32_t cols, const float *in, float *out);
    void decode_INAV_word(float *page_part_symbols, int32_t frame_length, double cn0);
    void decode_FNAV_word(float *page_symbols, int32_t frame_length, double cn0);
    void decode_CNAV_word(uint64_t time_stamp, CnavPageReceptionTime page_reception_time, float *page_symbols, int32_t page_length, double cn0);

    std::unique_ptr<Viterbi_Decoder> d_viterbi;
    std::vector<int32_t> d_preamble_samples;
    std::vector<float> d_page_part_symbols;

    std::string d_dump_filename;
    std::ofstream d_dump_file;

    boost::circular_buffer<float> d_symbol_history;

    Gnss_Satellite d_satellite;

    // navigation message vars
    Galileo_Cnav_Message d_cnav_nav;
    Galileo_Inav_Message d_inav_nav;
    Galileo_Fnav_Message d_fnav_nav;
    Galileo_Reduced_CED d_pending_reduced_ced_data;

    Nav_Message_Packet d_nav_msg_packet;
    GnssTime d_current_timetag{};

    std::unique_ptr<Tlm_CRC_Stats> d_Tlm_CRC_Stats;

    double d_delta_t;  // GPS-GALILEO time offset

    uint64_t d_symbol_counter;
    uint64_t d_preamble_index;
    uint64_t d_last_valid_preamble;
    uint64_t d_received_sample_counter;
    uint64_t d_pending_reduced_ced_start_symbol;

    double d_pending_reduced_ced_cn0;

    int32_t d_mm;
    int32_t d_codelength;
    int32_t d_datalength;
    const int32_t d_frame_type;
    int32_t d_bits_per_preamble;
    int32_t d_samples_per_preamble;
    int32_t d_preamble_period_symbols;
    int32_t d_CRC_error_counter;
    int32_t d_channel;
    int32_t d_flag_even_word_arrived;

    uint32_t d_PRN_code_period_ms;
    uint32_t d_required_symbols;
    uint32_t d_frame_length_symbols;
    uint32_t d_stat;
    uint32_t d_TOW_at_Preamble_ms;
    uint32_t d_TOW_at_current_symbol_ms;
    uint32_t d_max_symbols_without_valid_frame;
    uint32_t d_received_week;
    uint32_t d_received_tow_ms;
    uint32_t d_TOW_week;
    uint32_t d_galileo_week;

    char d_band;  // This variable will store which band we are dealing with (Galileo E1 or E5b)

    bool d_sent_tlm_failed_msg;
    bool d_flag_frame_sync;
    bool d_flag_PLL_180_deg_phase_locked;
    bool d_flag_page_inverted;  // last page part polarity that could be read (threshold, and soft correlation sign for a partial match)
    bool d_flag_preamble;
    const bool d_dump;
    const bool d_dump_mat;
    const bool d_remove_dat;
    bool d_first_eph_sent;
    bool d_pending_reduced_ced;
    bool d_cnav_dummy_page;
    bool d_print_cnav_page;
    const bool d_enable_navdata_monitor;
    bool d_dump_crc_stats;
    bool d_enable_reed_solomon_inav;
    bool d_valid_timetag;
    bool d_E6_TOW_set;
    bool d_galileo_week_valid;
    const bool d_there_are_e1_channels;
    const bool d_there_are_e6_channels;
    const bool d_use_ced;
    const bool d_tow_to_trk;
};


/** \} */
/** \} */
#endif  // GNSS_SDR_GALILEO_TELEMETRY_DECODER_GS_H
