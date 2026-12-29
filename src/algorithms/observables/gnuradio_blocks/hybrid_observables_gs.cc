/*!
 * \file hybrid_observables_gs.cc
 * \brief Implementation of the observables computation block
 * \author Javier Arribas 2017. jarribas(at)cttc.es
 * \author Antonio Ramos  2018. antonio.ramos(at)cttc.es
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

#include "hybrid_observables_gs.h"
#include "GLONASS_L1_L2_CA.h"     // for glonass_freq_channel
#include "GNSS_MATH_CONSTANTS.h"  // for SPEED_OF_LIGHT_M_S, TWO_PI
#include "gnss_circular_deque.h"
#include "gnss_frequencies.h"
#include "gnss_satellite.h"
#include "gnss_sdr_create_directory.h"
#include "gnss_sdr_filesystem.h"
#include "gnss_sdr_make_unique.h"
#include "gnss_synchro.h"
#include "matlab_writter_helper.h"
#include "sensor_data/sensor_identifier.h"
#include "stream_batcher_limits.h"  // for observables_clock_ticks
#include <gnuradio/block_detail.h>
#include <gnuradio/buffer.h>
#include <gnuradio/io_signature.h>
#include <pmt/pmt.h>
#include <algorithm>  // for std::min
#include <array>
#include <cmath>      // for round
#include <cstdlib>    // for size_t, llabs
#include <exception>  // for exception
#include <iostream>   // for cerr, cout
#include <limits>     // for numeric_limits
#include <utility>    // for move

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

#if PMT_USES_BOOST_ANY
#include <boost/any.hpp>
namespace wht = boost;
#else
#include <any>
namespace wht = std;
#endif

#if HAS_GENERIC_LAMBDA
#else
#include <boost/bind/bind.hpp>
#endif


hybrid_observables_gs_sptr hybrid_observables_gs_make(const Obs_Conf &conf_)
{
    return hybrid_observables_gs_sptr(new hybrid_observables_gs(conf_));
}


hybrid_observables_gs::hybrid_observables_gs(const Obs_Conf &conf_)
    : gr::block("hybrid_observables_gs",
          gr::io_signature::make(conf_.nchannels_in, conf_.nchannels_in, sizeof(Gnss_Synchro)),
          gr::io_signature::make(conf_.nchannels_out, conf_.nchannels_out, sizeof(Gnss_Synchro))),
      d_conf(conf_),
      d_dump_filename(conf_.dump_filename),
      d_smooth_filter_M(static_cast<double>(conf_.smoothing_factor)),
      d_T_rx_step_s(static_cast<double>(conf_.observable_interval_ms) / 1000.0),
      d_last_rx_clock_round20ms_error(0.0),
      d_T_rx_TOW_ms(0U),
      d_T_rx_step_ms(conf_.observable_interval_ms),
      d_T_status_report_timer_ms(0),
      d_nchannels_in(conf_.nchannels_in),
      d_nchannels_out(conf_.nchannels_out),
      d_T_rx_TOW_set(false),
      d_always_output_gs(conf_.always_output_gs),
      d_dump(conf_.dump),
      d_dump_mat(conf_.dump_mat && d_dump)
{
    // PVT input message port
    this->message_port_register_in(pmt::mp("pvt_to_observables"));
    this->set_msg_handler(pmt::mp("pvt_to_observables"),
#if HAS_GENERIC_LAMBDA
        [this](auto &&PH1) { msg_handler_pvt_to_observables(PH1); });
#else
#if USE_BOOST_BIND_PLACEHOLDERS
        boost::bind(&hybrid_observables_gs::msg_handler_pvt_to_observables, this, boost::placeholders::_1));
#else
        boost::bind(&hybrid_observables_gs::msg_handler_pvt_to_observables, this, _1));
#endif
#endif

    // Send Channel status to gnss_flowgraph
    this->message_port_register_out(pmt::mp("status"));

    d_Rx_clock_buffer.set_capacity(observables_clock_ticks(d_T_rx_step_ms));
    d_Rx_clock_buffer.clear();

    constexpr uint32_t history_slack_ms = 1000U;
    const auto history_ms = static_cast<uint32_t>(d_Rx_clock_buffer.capacity()) * d_T_rx_step_ms + history_slack_ms;
    d_gnss_synchro_history = std::make_unique<Gnss_circular_deque<Gnss_Synchro>>(history_ms, d_nchannels_out);

    d_channel_last_pll_lock = std::vector<bool>(d_nchannels_out, false);
    d_channel_last_pseudorange_smooth = std::vector<double>(d_nchannels_out, 0.0);
    d_channel_last_carrier_phase_rads = std::vector<double>(d_nchannels_out, 0.0);
    d_channel_has_previous_observation = std::vector<bool>(d_nchannels_out, false);
    d_channel_phase_discontinuity_pending = std::vector<bool>(d_nchannels_out, false);
    d_channel_last_pll_180_locked = std::vector<bool>(d_nchannels_out, false);
    d_channel_last_valid_epoch = std::vector<uint64_t>(d_nchannels_out, 0);
    d_channel_last_valid_prn = std::vector<uint32_t>(d_nchannels_out, 0);
    d_last_trk_data = std::vector<Gnss_Synchro>(d_nchannels_out);

    d_SourceTagTimestamps = std::vector<std::queue<GnssTime>>(d_nchannels_out);

    set_tag_propagation_policy(TPP_DONT);  // no tag propagation, the time tag will be adjusted and regenerated in work()

    auto &deterministic_clock = DeterministicClock::instance();
    if (deterministic_clock.enabled())
        {
            const double fs = deterministic_clock.sampling_rate();
            const auto age_ms = observables_clock_delay_ms(d_T_rx_step_ms);
            d_det_margin_samples = static_cast<uint64_t>(std::ceil(DETERMINISTIC_OBSERVABLES_MARGIN_MS * fs / 1000.0));
            // Channels are constructed later and may increase the lookahead.
            // Cache only the epoch age; use the final lookahead at run time.
            d_det_epoch_age_samples = static_cast<uint64_t>(std::ceil(age_ms * fs / 1000.0));
            d_det_pending_trk = std::vector<std::deque<Gnss_Synchro>>(d_nchannels_out);
            d_det_producer = deterministic_clock.register_producer(DeterministicProducer::Kind::Observables);
            d_det_producer->set_progress(NO_SAMPLE_STAMP);
            d_det_producer->set_bound([this]() { return deterministic_downstream_bound(); });
        }

    // ############# ENABLE DATA FILE LOG #################
    if (d_dump)
        {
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
                    d_dump_filename = "observables.dat";
                }
            // remove extension if any
            if (d_dump_filename.substr(1).find_last_of('.') != std::string::npos)
                {
                    d_dump_filename = d_dump_filename.substr(0, d_dump_filename.find_last_of('.'));
                }
            d_dump_filename.append(".dat");
            d_dump_filename = dump_path + fs::path::preferred_separator + d_dump_filename;
            // create directory
            if (!gnss_sdr_create_directory(dump_path))
                {
                    std::cerr << "GNSS-SDR cannot create dump file for the Observables block. Wrong permissions?\n";
                    d_dump = false;
                }
            d_dump_file.exceptions(std::ofstream::failbit | std::ofstream::badbit);
            try
                {
                    d_dump_file.open(d_dump_filename.c_str(), std::ios::out | std::ios::binary);
                    LOG(INFO) << "Observables dump enabled Log file: " << d_dump_filename.c_str();
                }
            catch (const std::ofstream::failure &e)
                {
                    LOG(WARNING) << "Exception opening observables dump file " << e.what();
                    d_dump = false;
                }
        }
}


hybrid_observables_gs::~hybrid_observables_gs() noexcept
{
    if (d_det_producer)
        {
            d_det_producer->set_bound(nullptr);
        }
    DLOG(INFO) << "Observables block destructor called.";
    if (d_dump_file.is_open())
        {
            std::ofstream::pos_type pos = -1;
            try
                {
                    pos = d_dump_file.tellp();
                }
            catch (const std::exception &ex)
                {
                    LOG(WARNING) << "Exception in destructor reading the dump file position " << ex.what();
                }
            catch (...)
                {
                    LOG(WARNING) << "Unknown exception in destructor reading the dump file position";
                }
            try
                {
                    d_dump_file.close();
                }
            catch (const std::exception &ex)
                {
                    LOG(WARNING) << "Exception in destructor closing the dump file " << ex.what();
                }
            catch (...)
                {
                    LOG(WARNING) << "Unknown exception in destructor closing the dump file";
                }
            if (pos == 0)
                {
                    try
                        {
                            errorlib::error_code ec;
                            if (!fs::remove(fs::path(d_dump_filename), ec))
                                {
                                    std::cerr << "Problem removing temporary file " << d_dump_filename << '\n';
                                }
                        }
                    catch (const std::exception &ex)
                        {
                            LOG(WARNING) << "Exception in destructor removing the temporary dump file " << ex.what();
                        }
                    catch (...)
                        {
                            LOG(WARNING) << "Unknown exception in destructor removing the temporary dump file";
                        }
                    d_dump_mat = false;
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
            catch (...)
                {
                    LOG(WARNING) << "Unknown error saving the .mat file";
                }
        }
}


void hybrid_observables_gs::msg_handler_pvt_to_observables(const pmt::pmt_t &msg)
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
    if (d_det_producer && pmt::is_pair(msg) && pmt::is_uint64(pmt::car(msg)))
        {
            // Stamped with the sample of the PVT epoch that sent it
            d_det_pvt_messages.emplace_back(pmt::to_uint64(pmt::car(msg)) + deterministic_pvt_delay_samples(), pmt::cdr(msg));
            return;
        }
    apply_pvt_message(msg);
}


void hybrid_observables_gs::apply_pvt_message(const pmt::pmt_t &msg)
{
    try
        {
            if (pmt::any_ref(msg).type().hash_code() == d_double_type_hash_code)
                {
                    const auto new_rx_clock_offset_s = wht::any_cast<double>(pmt::any_ref(msg));
                    const auto new_rx_clock_offset_ms = static_cast<int64_t>(llround(new_rx_clock_offset_s * 1000.0));
                    const uint32_t old_tow_corrected_ms = align_rx_time_ms(static_cast<int64_t>(d_T_rx_TOW_ms) - new_rx_clock_offset_ms, 1U);
                    // align the receiver clock to integer multiple of d_T_rx_step_ms
                    d_T_rx_TOW_ms = align_rx_time_ms(old_tow_corrected_ms, d_T_rx_step_ms);
                    d_last_rx_clock_round20ms_error = static_cast<double>(tow_difference_ms(d_T_rx_TOW_ms, old_tow_corrected_ms)) + (new_rx_clock_offset_s * 1000.0 - static_cast<double>(new_rx_clock_offset_ms));
                    for (uint32_t n = 0; n < d_nchannels_out; n++)
                        {
                            d_gnss_synchro_history->clear(n);
                        }
                    LOG(INFO) << "Corrected new RX Time offset: " << new_rx_clock_offset_ms << "[ms]";
                }
            if (pmt::any_ref(msg).type().hash_code() == d_int_type_hash_code)
                {
                    const auto command_from_pvt = wht::any_cast<int>(pmt::any_ref(msg));
                    switch (command_from_pvt)
                        {
                        case 1:  // reset TOW
                            d_T_rx_TOW_ms = 0;
                            d_last_rx_clock_round20ms_error = 0;
                            d_T_rx_TOW_set = false;
                            for (uint32_t n = 0; n < d_nchannels_out; n++)
                                {
                                    d_gnss_synchro_history->clear(n);
                                }
                            LOG(INFO) << "Received reset observables TOW command from PVT";
                            break;
                        default:
                            break;
                        }
                }
        }
    catch (const wht::bad_any_cast &e)
        {
            LOG(WARNING) << "msg_handler_pvt_to_observables Bad any_cast: " << e.what();
        }
}


int32_t hybrid_observables_gs::save_matfile() const
{
    // READ DUMP FILE
    const std::string dump_filename = d_dump_filename;
    std::ifstream::pos_type size;
    const int32_t number_of_double_vars = 7;
    const int32_t epoch_size_bytes = sizeof(double) * number_of_double_vars * d_nchannels_out;
    std::ifstream dump_file;
    std::cout << "Generating .mat file for " << dump_filename << '\n';
    dump_file.exceptions(std::ifstream::failbit | std::ifstream::badbit);
    try
        {
            dump_file.open(dump_filename.c_str(), std::ios::binary | std::ios::ate);
        }
    catch (const std::ifstream::failure &e)
        {
            std::cerr << "Problem opening dump file:" << e.what() << '\n';
            return 1;
        }
    // count number of epochs and rewind
    int64_t num_epoch = 0LL;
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

    auto RX_time = std::vector<std::vector<double>>(d_nchannels_out, std::vector<double>(num_epoch));
    auto TOW_at_current_symbol_s = std::vector<std::vector<double>>(d_nchannels_out, std::vector<double>(num_epoch));
    auto Carrier_Doppler_hz = std::vector<std::vector<double>>(d_nchannels_out, std::vector<double>(num_epoch));
    auto Carrier_phase_cycles = std::vector<std::vector<double>>(d_nchannels_out, std::vector<double>(num_epoch));
    auto Pseudorange_m = std::vector<std::vector<double>>(d_nchannels_out, std::vector<double>(num_epoch));
    auto PRN = std::vector<std::vector<double>>(d_nchannels_out, std::vector<double>(num_epoch));
    auto Flag_valid_pseudorange = std::vector<std::vector<double>>(d_nchannels_out, std::vector<double>(num_epoch));

    try
        {
            if (dump_file.is_open())
                {
                    for (int64_t i = 0; i < num_epoch; i++)
                        {
                            for (uint32_t chan = 0; chan < d_nchannels_out; chan++)
                                {
                                    dump_file.read(reinterpret_cast<char *>(&RX_time[chan][i]), sizeof(double));
                                    dump_file.read(reinterpret_cast<char *>(&TOW_at_current_symbol_s[chan][i]), sizeof(double));
                                    dump_file.read(reinterpret_cast<char *>(&Carrier_Doppler_hz[chan][i]), sizeof(double));
                                    dump_file.read(reinterpret_cast<char *>(&Carrier_phase_cycles[chan][i]), sizeof(double));
                                    dump_file.read(reinterpret_cast<char *>(&Pseudorange_m[chan][i]), sizeof(double));
                                    dump_file.read(reinterpret_cast<char *>(&PRN[chan][i]), sizeof(double));
                                    dump_file.read(reinterpret_cast<char *>(&Flag_valid_pseudorange[chan][i]), sizeof(double));
                                }
                        }
                }
            dump_file.close();
        }
    catch (const std::ifstream::failure &e)
        {
            std::cerr << "Problem reading dump file:" << e.what() << '\n';
            return 1;
        }

    auto RX_time_aux = std::vector<double>(d_nchannels_out * num_epoch);
    auto TOW_at_current_symbol_s_aux = std::vector<double>(d_nchannels_out * num_epoch);
    auto Carrier_Doppler_hz_aux = std::vector<double>(d_nchannels_out * num_epoch);
    auto Carrier_phase_cycles_aux = std::vector<double>(d_nchannels_out * num_epoch);
    auto Pseudorange_m_aux = std::vector<double>(d_nchannels_out * num_epoch);
    auto PRN_aux = std::vector<double>(d_nchannels_out * num_epoch);
    auto Flag_valid_pseudorange_aux = std::vector<double>(d_nchannels_out * num_epoch);

    uint32_t k = 0U;
    for (int64_t j = 0; j < num_epoch; j++)
        {
            for (uint32_t i = 0; i < d_nchannels_out; i++)
                {
                    RX_time_aux[k] = RX_time[i][j];
                    TOW_at_current_symbol_s_aux[k] = TOW_at_current_symbol_s[i][j];
                    Carrier_Doppler_hz_aux[k] = Carrier_Doppler_hz[i][j];
                    Carrier_phase_cycles_aux[k] = Carrier_phase_cycles[i][j];
                    Pseudorange_m_aux[k] = Pseudorange_m[i][j];
                    PRN_aux[k] = PRN[i][j];
                    Flag_valid_pseudorange_aux[k] = Flag_valid_pseudorange[i][j];
                    k++;
                }
        }

    // WRITE MAT FILE
    mat_t *matfp;
    std::string filename = d_dump_filename;
    if (filename.size() > 4)
        {
            filename.erase(filename.end() - 4, filename.end());
        }
    filename.append(".mat");
    matfp = Mat_CreateVer(filename.c_str(), nullptr, MAT_FT_MAT73);
    if (reinterpret_cast<int64_t *>(matfp) != nullptr)
        {
            std::array<size_t, 2> dims{static_cast<size_t>(d_nchannels_out), static_cast<size_t>(num_epoch)};

            write_matlab_var<2>("RX_time", RX_time_aux.data(), matfp, dims);
            write_matlab_var<2>("TOW_at_current_symbol_s", TOW_at_current_symbol_s_aux.data(), matfp, dims);
            write_matlab_var<2>("Carrier_Doppler_hz", Carrier_Doppler_hz_aux.data(), matfp, dims);
            write_matlab_var<2>("Carrier_phase_cycles", Carrier_phase_cycles_aux.data(), matfp, dims);
            write_matlab_var<2>("Pseudorange_m", Pseudorange_m_aux.data(), matfp, dims);
            write_matlab_var<2>("PRN", PRN_aux.data(), matfp, dims);
            write_matlab_var<2>("Flag_valid_pseudorange", Flag_valid_pseudorange_aux.data(), matfp, dims);
        }
    Mat_Close(matfp);

    return 0;
}


Gnss_Satellite hybrid_observables_gs::pretty_satellite(char system, uint32_t prn)
{
    switch (system)
        {
        case 'G':
            return {std::string("GPS"), prn};
        case 'R':
            return {std::string("Glonass"), prn};
        case 'S':
            return {std::string("SBAS"), prn};
        case 'E':
            return {std::string("Galileo"), prn};
        case 'C':
            return {std::string("Beidou"), prn};
        case 'J':
            return {std::string("QZSS"), prn};
        default:
            return {};
        }
}


double hybrid_observables_gs::compute_T_rx_s(const Gnss_Synchro &a) const
{
    return ((static_cast<double>(a.Tracking_sample_counter) + a.Code_phase_samples) / static_cast<double>(a.fs));
}


bool hybrid_observables_gs::interp_trk_obs(Gnss_Synchro &interpolated_obs, uint32_t ch, uint64_t rx_clock, double *interp_tow_offset_ms) const
{
    const auto history_size = static_cast<int32_t>(d_gnss_synchro_history->size(ch));
    int32_t first_not_older = 0;
    int32_t search_end = history_size;
    while (first_not_older < search_end)
        {
            const int32_t mid = first_not_older + (search_end - first_not_older) / 2;
            if (d_gnss_synchro_history->get(ch, mid).Tracking_sample_counter < rx_clock)
                {
                    first_not_older = mid + 1;
                }
            else
                {
                    search_end = mid;
                }
        }

    int32_t nearest_element = -1;
    int64_t old_abs_diff = std::numeric_limits<int64_t>::max();
    for (int32_t i = std::max(first_not_older - 1, 0); i < std::min(first_not_older + 1, history_size); i++)
        {
            const int64_t abs_diff = llabs(static_cast<int64_t>(rx_clock) - static_cast<int64_t>(d_gnss_synchro_history->get(ch, i).Tracking_sample_counter));
            if (old_abs_diff > abs_diff)
                {
                    old_abs_diff = abs_diff;
                    nearest_element = i;
                }
        }

    if (nearest_element != -1 && nearest_element != static_cast<int32_t>(d_gnss_synchro_history->size(ch)))
        {
            if ((static_cast<double>(old_abs_diff) / static_cast<double>(d_gnss_synchro_history->get(ch, nearest_element).fs)) < d_T_rx_step_s)
                {
                    int32_t neighbor_element;
                    if (rx_clock > d_gnss_synchro_history->get(ch, nearest_element).Tracking_sample_counter)
                        {
                            neighbor_element = nearest_element + 1;
                        }
                    else
                        {
                            neighbor_element = nearest_element - 1;
                        }
                    if (neighbor_element < static_cast<int32_t>(d_gnss_synchro_history->size(ch)) && neighbor_element >= 0)
                        {
                            int32_t t1_idx;
                            int32_t t2_idx;
                            if (rx_clock > d_gnss_synchro_history->get(ch, nearest_element).Tracking_sample_counter)
                                {
                                    // std::cout << "S1= " << d_gnss_synchro_history->get(ch, nearest_element).Tracking_sample_counter
                                    //           << " Si=" << rx_clock << " S2=" << d_gnss_synchro_history->get(ch, neighbor_element).Tracking_sample_counter << '\n';
                                    t1_idx = nearest_element;
                                    t2_idx = neighbor_element;
                                }
                            else
                                {
                                    // std::cout << "inv S1= " << d_gnss_synchro_history->get(ch, neighbor_element).Tracking_sample_counter
                                    //           << " Si=" << rx_clock << " S2=" << d_gnss_synchro_history->get(ch, nearest_element).Tracking_sample_counter << '\n';
                                    t1_idx = neighbor_element;
                                    t2_idx = nearest_element;
                                }

                            if (!tracking_samples_are_consecutive(
                                    d_gnss_synchro_history->get(ch, t1_idx).RX_time,
                                    d_gnss_synchro_history->get(ch, t1_idx).TOW_at_current_symbol_ms,
                                    d_gnss_synchro_history->get(ch, t2_idx).RX_time,
                                    d_gnss_synchro_history->get(ch, t2_idx).TOW_at_current_symbol_ms))
                                {
                                    return false;
                                }

                            // 1st: copy the nearest gnss_synchro data for that channel
                            interpolated_obs = d_gnss_synchro_history->get(ch, nearest_element);
                            if (interpolated_obs.fs == 0LL)
                                {
                                    return false;
                                }

                            // 2nd: Linear interpolation: y(t) = y(t1) + (y(t2) - y(t1)) * (t - t1) / (t2 - t1)
                            // integer sample differences: a time since start-up loses resolution in a double
                            const Gnss_Synchro &t1 = d_gnss_synchro_history->get(ch, t1_idx);
                            const Gnss_Synchro &t2 = d_gnss_synchro_history->get(ch, t2_idx);
                            const double interval_samples = static_cast<double>(static_cast<int64_t>(t2.Tracking_sample_counter - t1.Tracking_sample_counter)) + (t2.Code_phase_samples - t1.Code_phase_samples);
                            const double elapsed_samples = static_cast<double>(static_cast<int64_t>(rx_clock - t1.Tracking_sample_counter)) - t1.Code_phase_samples;
                            if (!(interval_samples > 0.0))
                                {
                                    return false;
                                }
                            const double time_factor = elapsed_samples / interval_samples;

                            // CARRIER PHASE INTERPOLATION
                            // done in the late sample's polarity frame, whose PLL-180
                            // state is also stamped on the output so the half-cycle
                            // step and its flag land on the same epoch
                            interpolated_obs.Carrier_phase_rads = interpolate_carrier_phase(
                                d_gnss_synchro_history->get(ch, t1_idx).Carrier_phase_rads,
                                d_gnss_synchro_history->get(ch, t1_idx).Flag_PLL_180_deg_phase_locked,
                                d_gnss_synchro_history->get(ch, t2_idx).Carrier_phase_rads,
                                d_gnss_synchro_history->get(ch, t2_idx).Flag_PLL_180_deg_phase_locked,
                                time_factor);
                            interpolated_obs.Flag_PLL_180_deg_phase_locked = d_gnss_synchro_history->get(ch, t2_idx).Flag_PLL_180_deg_phase_locked;
                            // CARRIER DOPPLER INTERPOLATION
                            interpolated_obs.Carrier_Doppler_hz = d_gnss_synchro_history->get(ch, t1_idx).Carrier_Doppler_hz + (d_gnss_synchro_history->get(ch, t2_idx).Carrier_Doppler_hz - d_gnss_synchro_history->get(ch, t1_idx).Carrier_Doppler_hz) * time_factor;
                            // TOW INTERPOLATION
                            // the TOW increment is unwrapped across the TOW rollover
                            const double tow_increment_ms = static_cast<double>(tow_difference_ms(t2.TOW_at_current_symbol_ms, t1.TOW_at_current_symbol_ms)) * time_factor;
                            interpolated_obs.interp_TOW_ms = static_cast<double>(t1.TOW_at_current_symbol_ms) + tow_increment_ms;
                            if (interpolated_obs.interp_TOW_ms >= 604800000.0)
                                {
                                    interpolated_obs.interp_TOW_ms -= 604800000.0;
                                }
                            if (interp_tow_offset_ms != nullptr)
                                {
                                    // interpolated TOW minus the TOW_at_current_symbol_ms returned
                                    *interp_tow_offset_ms = static_cast<double>(tow_difference_ms(t1.TOW_at_current_symbol_ms, interpolated_obs.TOW_at_current_symbol_ms)) + tow_increment_ms;
                                }

                            return true;
                        }
                    return false;
                }
        }
    return false;
}


void hybrid_observables_gs::forecast(int noutput_items __attribute__((unused)), gr_vector_int &ninput_items_required)
{
    if (d_det_producer)
        {
            deterministic_forecast(ninput_items_required);
            return;
        }
    for (int32_t n = 0; n < static_cast<int32_t>(d_nchannels_in) - 1; n++)
        {
            ninput_items_required[n] = 0;
        }
    // last input channel is the sample counter, triggered each ms
    ninput_items_required[d_nchannels_in - 1] = 1;

    // Drain channel backlogs even when the clock is stalled: the channels and
    // clock can share an upstream buffer. Otherwise, backpressure from a channel
    // can prevent the very clock item we are waiting for from being produced.
    const auto block_detail = detail();
    if (block_detail)
        {
            for (uint32_t n = 0; n < d_nchannels_out; n++)
                {
                    const auto input = block_detail->input(n);
                    gr::thread::scoped_lock lock(*input->mutex());
                    if (input->items_available() > 0)
                        {
                            ninput_items_required[d_nchannels_in - 1] = 0;
                            break;
                        }
                }
        }
}


bool hybrid_observables_gs::has_fresh_trk_data(uint32_t ch, uint64_t rx_clock) const
{
    const Gnss_Synchro &trk = d_last_trk_data[ch];
    if (trk.fs <= 0)
        {
            return false;
        }
    // the interpolation epoch lags the latest tracking data, so a negative age is expected
    const auto age_samples = static_cast<int64_t>(rx_clock) - static_cast<int64_t>(trk.Tracking_sample_counter);
    return age_samples < trk.fs;  // tracking data not older than one second
}


void hybrid_observables_gs::update_TOW(const std::vector<Gnss_Synchro> &data)
{
    // 1. Set the TOW using the latest TOW in the observables.
    //    this will be the receiver time.
    // 2. If the TOW is set, it must be incremented by the desired receiver time step.
    //    the time step must match the observables timer block (connected to the las input channel)
    // 3. A channel can report a wrong TOW (e.g., after a false frame synchronization
    //    of its Telemetry Decoder), so the receiver time is set from the largest
    //    group of channels agreeing on it, and set again if such a group
    //    contradicts it: then the channels that set it were the wrong ones.
    const uint32_t week_ms = 604800000U;
    if (d_T_rx_TOW_set)
        {
            d_T_rx_TOW_ms += d_T_rx_step_ms;  // the tow time step increment must match the ref time channel step
            if (d_T_rx_TOW_ms >= week_ms)
                {
                    DLOG(INFO) << "TOW RX TIME rollover!";
                    d_T_rx_TOW_ms = d_T_rx_TOW_ms % week_ms;
                }
            if (rx_time_is_on_hold())
                {
                    d_T_rx_TOW_unconfirmed_ms += d_T_rx_step_ms;
                }
        }

    bool any_valid_tow = false;
    bool rx_time_contradicted = false;
    const int64_t max_rx_time_error_ms = MAX_RX_TIME_ERROR_MS + static_cast<int64_t>(d_T_rx_step_ms);
    for (const auto &obs : data)
        {
            if (obs.Flag_valid_word)
                {
                    any_valid_tow = true;
                    if (d_T_rx_TOW_set && llabs(tow_difference_ms(d_T_rx_TOW_ms, obs.TOW_at_current_symbol_ms % week_ms)) > max_rx_time_error_ms)
                        {
                            rx_time_contradicted = true;
                        }
                }
        }

    // nothing else to do while every channel is consistent with a receiver
    // time that a group of channels has already agreed on
    if (!any_valid_tow || (d_T_rx_TOW_set && d_T_rx_TOW_confirmed && !rx_time_contradicted))
        {
            d_T_rx_contradicted_ms = 0U;
            return;
        }

    // a single channel cannot tell whether it is the receiver time or itself
    // what is wrong, and neither can groups of the same size
    std::vector<uint32_t> tow_ms;
    tow_ms.reserve(data.size());
    for (const auto &obs : data)
        {
            if (obs.Flag_valid_word)
                {
                    tow_ms.push_back(obs.TOW_at_current_symbol_ms % week_ms);
                }
        }
    uint32_t consensus_tow_ms = 0U;
    bool is_unique = false;
    const uint32_t n_agreeing = find_tow_consensus(tow_ms, consensus_tow_ms, is_unique);
    const bool is_group = (n_agreeing > 1) && is_unique;

    if (!d_T_rx_TOW_set)
        {
            set_T_rx_TOW_ms(consensus_tow_ms);
            d_T_rx_TOW_set = true;
            d_T_rx_TOW_confirmed = is_group;
            LOG(INFO) << "Receiver time set to TOW " << d_T_rx_TOW_ms << " ms, from "
                      << n_agreeing << " of " << tow_ms.size() << " channels with a valid TOW";
            return;
        }

    // a receiver time that no group ever agreed on was set by a single channel
    // (or by one of several in disagreement), so it also yields to a channel
    // that is alone: that is as much as a receiver with a single channel has
    const bool is_challenger = is_group || (!d_T_rx_TOW_confirmed && tow_ms.size() == 1);
    rx_time_contradicted = is_challenger && (llabs(tow_difference_ms(d_T_rx_TOW_ms, consensus_tow_ms)) > max_rx_time_error_ms);
    if (!rx_time_contradicted)
        {
            d_T_rx_contradicted_ms = 0U;
            d_T_rx_TOW_confirmed = d_T_rx_TOW_confirmed || is_group;
            return;
        }

    // a group prevails at once over a receiver time that no group ever agreed
    // on; otherwise, the contradiction is required to last
    d_T_rx_contradicted_ms += d_T_rx_step_ms;
    if ((is_group && !d_T_rx_TOW_confirmed) || (static_cast<double>(d_T_rx_contradicted_ms) >= RX_TIME_CONTRADICTION_TIME_S * 1000.0))
        {
            const uint32_t old_T_rx_TOW_ms = d_T_rx_TOW_ms;
            set_T_rx_TOW_ms(consensus_tow_ms);
            d_T_rx_TOW_confirmed = is_group;
            LOG(WARNING) << "Receiver time changed from TOW " << old_T_rx_TOW_ms << " ms to TOW "
                         << d_T_rx_TOW_ms << " ms: " << n_agreeing << " of " << tow_ms.size()
                         << " channels with a valid TOW agree on a time that contradicts it";
        }
}


bool hybrid_observables_gs::rx_time_is_on_hold() const
{
    // The first epoch with valid words rarely finds more than one channel ready:
    // when the history is emptied, all of them are back within a telemetry
    // symbol, but not in the same epoch. A receiver time that no group of
    // channels has agreed on is not used until the rest had the chance to
    // contradict it
    return !d_T_rx_TOW_confirmed && (static_cast<double>(d_T_rx_TOW_unconfirmed_ms) < MAX_INTERPOLATION_INTERVAL_S * 1000.0);
}


void hybrid_observables_gs::set_T_rx_TOW_ms(uint32_t tow_ms)
{
    // align the receiver clock to integer multiple of d_T_rx_step_ms
    d_T_rx_TOW_ms = align_rx_time_ms(tow_ms, d_T_rx_step_ms);
    d_last_rx_clock_round20ms_error = 0.0;
    d_T_rx_contradicted_ms = 0U;
    d_T_rx_TOW_unconfirmed_ms = 0U;
    // the pseudoranges of all the channels step with the receiver time, which
    // the carrier phase does not follow: restart the carrier smoothing
    std::fill(d_channel_last_pll_lock.begin(), d_channel_last_pll_lock.end(), false);
}


void hybrid_observables_gs::compute_pranges(std::vector<Gnss_Synchro> &data, const std::vector<double> &interp_tow_offset_ms) const
{
    // std::cout.precision(17);
    // std::cout << " d_T_rx_TOW_ms: " << static_cast<double>(d_T_rx_TOW_ms) << '\n';
    std::vector<Gnss_Synchro>::iterator it;
    const auto current_T_rx_TOW_ms = static_cast<double>(d_T_rx_TOW_ms);
    const double current_T_rx_TOW_s = current_T_rx_TOW_ms / 1000.0;
    // the channels that update_TOW() takes as in agreement with the receiver time
    // can be this far from it
    const auto max_traveltime_ms = static_cast<double>(MAX_RX_TIME_ERROR_MS + MAX_TOW_SPREAD_MS + static_cast<int64_t>(d_T_rx_step_ms));
    for (it = data.begin(); it != data.end(); it++)
        {
            if (it->Flag_valid_word)
                {
                    // whole milliseconds as integers: a TOW in ms loses resolution in a double
                    const double traveltime_ms = static_cast<double>(tow_difference_ms(d_T_rx_TOW_ms, it->TOW_at_current_symbol_ms)) - interp_tow_offset_ms[static_cast<size_t>(it - data.begin())];
                    it->RX_time = current_T_rx_TOW_s;
                    if (rx_time_is_on_hold() || fabs(traveltime_ms) > max_traveltime_ms)
                        {
                            // either the TOW of this channel or the receiver time is
                            // wrong, or might be, which update_TOW() finds out from
                            // the other channels: not a pseudorange in the meantime
                            it->Flag_valid_pseudorange = false;
                            continue;
                        }
                    it->Pseudorange_m = traveltime_ms * SPEED_OF_LIGHT_M_MS;
                    it->Flag_valid_pseudorange = true;
                    // debug code
                    // std::cout << "[" << it->Channel_ID << "] interp_TOW_ms: " << it->interp_TOW_ms << '\n';
                    // std::cout << "[" << it->Channel_ID << "] Diff d_T_rx_TOW_ms - interp_TOW_ms: " << static_cast<double>(d_T_rx_TOW_ms) - it->interp_TOW_ms << '\n';
                }
            else
                {
                    it->RX_time = current_T_rx_TOW_s;
                }
        }
}


void hybrid_observables_gs::smooth_pseudoranges(std::vector<Gnss_Synchro> &data)
{
    std::vector<Gnss_Synchro>::iterator it;
    for (it = data.begin(); it != data.end(); it++)
        {
            if (it->Flag_valid_pseudorange)
                {
                    // 0. get wavelength for the current signal. GLONASS FDMA
                    //    signals have their own carrier per satellite
                    double wavelength_m = 0.0;
                    const int32_t freq_channel = (it->System == 'R') ? glonass_freq_channel(it->PRN) : 0;
                    const double carrier_freq_hz = signal_carrier_frequency_hz(std::string(it->Signal, 2), freq_channel);
                    if (carrier_freq_hz > 0.0)
                        {
                            wavelength_m = SPEED_OF_LIGHT_M_S / carrier_freq_hz;
                        }

                    // 1. restart the filter unless the channel was already producing
                    //    observations and its carrier phase is continuous with them:
                    //    a phase discontinuity would otherwise propagate into the
                    //    smoothed pseudorange through the carrier phase term below
                    //    (a half-cycle step is half a wavelength of the same poison)
                    if (d_channel_last_pll_lock[it->Channel_ID] == true && !it->Flag_cycle_slip &&
                        !it->Flag_half_cycle_slip)
                        {
                            // 2. Compute the smoothed pseudorange for this channel
                            // Hatch filter algorithm (https://insidegnss.com/can-you-list-all-the-properties-of-the-carrier-smoothing-filter/)
                            const double r_sm = d_channel_last_pseudorange_smooth[it->Channel_ID];
                            const double factor = ((d_smooth_filter_M - 1.0) / d_smooth_filter_M);
                            it->Pseudorange_m = factor * r_sm + (1.0 / d_smooth_filter_M) * it->Pseudorange_m + wavelength_m * (factor / TWO_PI) * (it->Carrier_phase_rads - d_channel_last_carrier_phase_rads[it->Channel_ID]);
                        }
                    d_channel_last_pseudorange_smooth[it->Channel_ID] = it->Pseudorange_m;
                    d_channel_last_carrier_phase_rads[it->Channel_ID] = it->Carrier_phase_rads;
                    d_channel_last_pll_lock[it->Channel_ID] = it->Flag_valid_pseudorange;
                }
            else
                {
                    d_channel_last_pll_lock[it->Channel_ID] = false;
                }
        }
}


bool hybrid_observables_gs::phase_stream_is_discontinuous(bool has_previous_observation,
    uint64_t last_valid_epoch,
    uint64_t current_epoch,
    uint32_t last_valid_prn,
    uint32_t current_prn,
    double epoch_interval_s)
{
    // A satellite seen for the first time on this channel always comes with a
    // new ambiguity
    if (!has_previous_observation || last_valid_prn != current_prn)
        {
            return true;
        }
    // Repeated or out-of-order epochs are not expected: assume the worst
    if (current_epoch <= last_valid_epoch)
        {
            return true;
        }
    // The gap is quantized in whole epochs, so the threshold is placed half an
    // epoch past the limit: an exact comparison against MIN_REACQUISITION_GAP_S
    // flips at the boundary on x87 targets, where gap_s carries excess precision
    const double gap_s = static_cast<double>(current_epoch - last_valid_epoch) * epoch_interval_s;
    return gap_s > MIN_REACQUISITION_GAP_S + 0.5 * epoch_interval_s;
}


bool hybrid_observables_gs::half_cycle_ambiguity_changed(bool has_previous_observation,
    bool carrier_phase_discontinuous,
    uint32_t last_valid_prn,
    uint32_t current_prn,
    bool last_pll_180_locked,
    bool current_pll_180_locked)
{
    // nothing to compare against, or the whole ambiguity is new anyway
    if (!has_previous_observation || carrier_phase_discontinuous || last_valid_prn != current_prn)
        {
            return false;
        }
    return last_pll_180_locked != current_pll_180_locked;
}


double hybrid_observables_gs::interpolate_carrier_phase(double phase_early_rads,
    bool pll_180_early,
    double phase_late_rads,
    bool pll_180_late,
    double time_factor)
{
    // The Telemetry Decoder adds half a cycle to the reported phase while the
    // PLL is locked at 180 degrees, so when the two samples disagree the early
    // one is shifted into the late sample's frame before interpolating; the
    // resulting half-cycle step between consecutive epochs is reported through
    // Flag_half_cycle_slip on the epoch stamped with the new polarity
    double early = phase_early_rads;
    if (pll_180_early != pll_180_late)
        {
            early += pll_180_late ? (TWO_PI / 2.0) : -(TWO_PI / 2.0);
        }
    return early + (phase_late_rads - early) * time_factor;
}


int64_t hybrid_observables_gs::tow_difference_ms(uint32_t tow_ms, uint32_t tow_ref_ms)
{
    constexpr int64_t week_ms = 604800000LL;
    int64_t difference_ms = (static_cast<int64_t>(tow_ms) - static_cast<int64_t>(tow_ref_ms)) % week_ms;
    if (difference_ms >= week_ms / 2)
        {
            difference_ms -= week_ms;
        }
    else if (difference_ms < -week_ms / 2)
        {
            difference_ms += week_ms;
        }
    return difference_ms;
}


uint32_t hybrid_observables_gs::align_rx_time_ms(int64_t tow_ms, uint32_t interval_ms)
{
    constexpr int64_t week_ms = 604800000LL;
    const auto interval = static_cast<int64_t>(interval_ms);
    tow_ms %= week_ms;
    if (tow_ms < 0)
        {
            tow_ms += week_ms;
        }
    if (tow_ms % interval)
        {
            tow_ms += interval - tow_ms % interval;
        }
    return static_cast<uint32_t>(tow_ms % week_ms);
}


bool hybrid_observables_gs::tracking_samples_are_consecutive(double rx_time_early_s,
    uint32_t tow_early_ms,
    double rx_time_late_s,
    uint32_t tow_late_ms)
{
    const double interval_s = rx_time_late_s - rx_time_early_s;
    // written so that a NaN fails the test
    if (!(interval_s > 0.0 && interval_s <= MAX_INTERPOLATION_INTERVAL_S))
        {
            return false;
        }
    const double tow_increment_error_ms = static_cast<double>(tow_difference_ms(tow_late_ms, tow_early_ms)) - interval_s * 1000.0;
    return std::fabs(tow_increment_error_ms) <= MAX_TOW_INCREMENT_ERROR_MS;
}


uint32_t hybrid_observables_gs::find_tow_consensus(const std::vector<uint32_t> &tow_ms,
    uint32_t &latest_tow_ms,
    bool &is_unique)
{
    latest_tow_ms = 0U;
    is_unique = false;
    if (tow_ms.empty())
        {
            return 0U;
        }

    // work with offsets to one of the channels, which are free of TOW rollovers
    // (the week becomes a line cut half a week away from that channel)
    std::vector<int64_t> offset_ms;
    offset_ms.reserve(tow_ms.size());
    for (const auto tow : tow_ms)
        {
            offset_ms.push_back(tow_difference_ms(tow, tow_ms.front()));
        }
    std::sort(offset_ms.begin(), offset_ms.end());

    // largest group of offsets within MAX_TOW_SPREAD_MS, the latest one if tied
    size_t group_first = 0;
    size_t group_last = 0;
    size_t first = 0;
    for (size_t last = 0; last < offset_ms.size(); last++)
        {
            while (offset_ms[last] - offset_ms[first] > MAX_TOW_SPREAD_MS)
                {
                    first++;
                }
            if (last - first >= group_last - group_first)
                {
                    group_first = first;
                    group_last = last;
                }
        }
    const size_t group_size = group_last - group_first + 1;

    // any other group of that size ends before this one starts
    is_unique = true;
    first = 0;
    for (size_t last = 0; last < group_first; last++)
        {
            while (offset_ms[last] - offset_ms[first] > MAX_TOW_SPREAD_MS)
                {
                    first++;
                }
            if (last - first + 1 == group_size)
                {
                    is_unique = false;
                    break;
                }
        }

    constexpr int64_t week_ms = 604800000LL;
    int64_t latest_ms = (static_cast<int64_t>(tow_ms.front()) + offset_ms[group_last]) % week_ms;
    if (latest_ms < 0)
        {
            latest_ms += week_ms;
        }
    latest_tow_ms = static_cast<uint32_t>(latest_ms);
    return static_cast<uint32_t>(group_size);
}


void hybrid_observables_gs::detect_cycle_slips(std::vector<Gnss_Synchro> &data, uint64_t rx_clock)
{
    constexpr double kCycleSlipThresholdCycles = 0.5;

    std::vector<double> residuals;
    std::vector<uint32_t> channels;
    residuals.reserve(data.size());
    channels.reserve(data.size());

    for (auto &obs : data)
        {
            obs.Flag_cycle_slip = false;
            obs.Flag_half_cycle_slip = false;
        }

    for (uint32_t n = 0; n < d_nchannels_out; n++)
        {
            auto &obs = data[n];
            if (!obs.Flag_valid_pseudorange)
                {
                    continue;
                }

            // A satellite whose observations resume after a loss of lock comes with
            // a brand-new carrier phase ambiguity, since the accumulated carrier
            // phase of the tracking channel restarts on every (re)acquisition.
            // Report the discontinuity and keep the observation out of the
            // common-mode estimate: its phase difference is meaningless and would
            // bias the median.
            const uint64_t previous_epoch = d_channel_last_valid_epoch[n];
            // the tracking block reports a restarted phase accumulator on a single
            // sample, which interpolation may skip, so the report is latched as it
            // enters the block and consumed here; the gap heuristic below covers
            // the tracking blocks that do not report it
            const bool reported_discontinuity = d_channel_phase_discontinuity_pending[n];
            d_channel_phase_discontinuity_pending[n] = false;
            const bool discontinuous = reported_discontinuity ||
                                       phase_stream_is_discontinuous(
                                           d_channel_has_previous_observation[n],
                                           d_channel_last_valid_epoch[n],
                                           d_epoch_counter,
                                           d_channel_last_valid_prn[n],
                                           obs.PRN,
                                           d_T_rx_step_s);
            const bool half_cycle_step = half_cycle_ambiguity_changed(
                d_channel_has_previous_observation[n],
                discontinuous,
                d_channel_last_valid_prn[n],
                obs.PRN,
                d_channel_last_pll_180_locked[n],
                obs.Flag_PLL_180_deg_phase_locked);
            d_channel_last_pll_180_locked[n] = obs.Flag_PLL_180_deg_phase_locked;
            d_channel_has_previous_observation[n] = true;
            d_channel_last_valid_epoch[n] = d_epoch_counter;
            d_channel_last_valid_prn[n] = obs.PRN;

            if (half_cycle_step)
                {
                    obs.Flag_half_cycle_slip = true;
                    LOG(INFO) << "Half-cycle slip on channel " << n
                              << " at RX time " << obs.RX_time
                              << " s, for satellite " << pretty_satellite(obs.System, obs.PRN)
                              << ", signal " << std::string(obs.Signal, 2)
                              << " (PLL 180 deg lock is now " << std::boolalpha
                              << obs.Flag_PLL_180_deg_phase_locked << ')';
                }

            if (discontinuous)
                {
                    obs.Flag_cycle_slip = true;
                    LOG(INFO) << "Carrier phase discontinuity on channel " << n
                              << " after " << static_cast<double>(d_epoch_counter - previous_epoch) * d_T_rx_step_s
                              << " s without observations, at RX time " << obs.RX_time
                              << " s, for satellite " << pretty_satellite(obs.System, obs.PRN)
                              << ", signal " << std::string(obs.Signal, 2);
                    continue;
                }

            if (obs.fs == 0LL)
                {
                    continue;
                }

            const auto step_samples = static_cast<uint64_t>(llround(d_T_rx_step_s * static_cast<double>(obs.fs)));
            if (step_samples == 0 || rx_clock <= step_samples)
                {
                    continue;
                }

            Gnss_Synchro prev_obs{};
            if (!interp_trk_obs(prev_obs, n, rx_clock - step_samples))
                {
                    continue;
                }

            const double current_phase_cycles = obs.Carrier_phase_rads / TWO_PI;
            const double previous_phase_cycles = prev_obs.Carrier_phase_rads / TWO_PI;
            const double delta_phase_cycles = current_phase_cycles - previous_phase_cycles;

            // the phase advances with the Doppler along the whole epoch: its final value
            // alone leaves a term with the Doppler rate, different for each satellite,
            // that grows with the square of the observables interval
            const double mean_doppler_hz = 0.5 * (obs.Carrier_Doppler_hz + prev_obs.Carrier_Doppler_hz);
            const double residual = delta_phase_cycles + mean_doppler_hz * d_T_rx_step_s;
            residuals.push_back(residual);
            channels.push_back(n);
        }

    if (residuals.empty())
        {
            return;
        }

    std::vector<double> sorted_residuals = residuals;
    std::sort(sorted_residuals.begin(), sorted_residuals.end());
    const size_t mid = sorted_residuals.size() / 2;
    const double offset = (sorted_residuals.size() % 2 == 0)
                              ? 0.5 * (sorted_residuals[mid - 1] + sorted_residuals[mid])
                              : sorted_residuals[mid];

    for (size_t i = 0; i < residuals.size(); i++)
        {
            if (std::abs(residuals[i] - offset) > kCycleSlipThresholdCycles)
                {
                    data[channels[i]].Flag_cycle_slip = true;
                    if (data[channels[i]].Flag_valid_pseudorange)
                        {
                            LOG(INFO) << "Cycle slip detected on channel " << channels[i]
                                      << " at RX time " << data[channels[i]].RX_time
                                      << " s, for satellite "
                                      << pretty_satellite(data[channels[i]].System, data[channels[i]].PRN)
                                      << ", signal " << std::string(data[channels[i]].Signal, 2);
                        }
                }
        }
}


void hybrid_observables_gs::set_tag_timestamp_in_sdr_timeframe(const std::vector<Gnss_Synchro> &data, uint64_t rx_clock)
{
    // it transforms the HW sample tag timestamp from a relative samplestamp (from receiver start)
    // to an absolute GPS TOW samplestamp associated with the current set of pseudoranges
    if (!d_TimeChannelTagTimestamps.empty())
        {
            double fs = 0.0;
            std::vector<Gnss_Synchro>::const_iterator it;
            for (it = data.begin(); it != data.end(); it++)
                {
                    if (it->Flag_valid_pseudorange == true)
                        {
                            fs = static_cast<double>(it->fs);
                            break;
                        }
                }
            if (fs < 1.0)
                {
                    return;
                }
            double delta_rxtime_to_tag;
            GnssTime current_tag;
            do
                {
                    current_tag = d_TimeChannelTagTimestamps.front();
                    delta_rxtime_to_tag = (static_cast<double>(rx_clock) / fs) - current_tag.rx_time;  // delta time relative to receiver's start time
                    if (delta_rxtime_to_tag >= 0.0)
                        {
                            d_TimeChannelTagTimestamps.pop();
                        }
                }
            while (delta_rxtime_to_tag >= 0.1 && !d_TimeChannelTagTimestamps.empty());

            if (delta_rxtime_to_tag >= 0.0 && delta_rxtime_to_tag <= 0.1)
                {
                    // std::cout << "[Time ch][" << delta_rxtime_to_tag
                    //           << "] OBS RX TimeTag Week: " << current_tag.week
                    //           << ", TOW: " << current_tag.tow_ms
                    //           << " [ms], TOW fraction: " << current_tag.tow_ms_fraction
                    //           << " [ms], DELTA TLM TOW: " << d_last_rx_clock_round20ms_error + delta_rxtime_to_tag * 1000.0 + static_cast<double>(current_tag.tow_ms) - static_cast<double>(d_T_rx_TOW_ms) + current_tag.tow_ms_fraction << " [ms] \n";
                    const std::shared_ptr<GnssTime> tmp_obj = std::make_shared<GnssTime>(GnssTime());
                    *tmp_obj = current_tag;
                    double intpart;
                    tmp_obj->tow_ms_fraction = tmp_obj->tow_ms_fraction + modf(delta_rxtime_to_tag * 1000.0, &intpart);
                    tmp_obj->tow_ms = current_tag.tow_ms + static_cast<int>(intpart);
                    tmp_obj->rx_time = static_cast<double>(d_T_rx_TOW_ms);  // new TAG samplestamp in absolute RX time (GPS TOW frame) same as the pseudorange set
                    add_item_tag(0, this->nitems_written(0) + 1, pmt::mp("timetag"), pmt::make_any(tmp_obj));
                }
        }
}


void hybrid_observables_gs::propagate_sensor_data(const std::vector<Gnss_Synchro> &data)
{
    static pmt::pmt_t SAMPLE_STAMP_KEY = pmt::mp(SensorIdentifier::to_string(SensorIdentifier::SAMPLE_STAMP));
    uint64_t current_sample = 0;
    for (const Gnss_Synchro &item : data)
        {
            current_sample = std::max(current_sample, item.Tracking_sample_counter);
        }

    if (d_trq_last_sample == 0)
        {
            d_trq_last_sample = current_sample;
            while (!d_sensor_data_tags.empty())
                {
                    d_sensor_data_tags.pop();
                }
            return;
        }
    while (!d_sensor_data_tags.empty())
        {
            auto &tag = d_sensor_data_tags.front();
            uint64_t tag_sample = pmt::to_uint64(pmt::dict_ref(tag.value, SAMPLE_STAMP_KEY, pmt::from_uint64(0)));

            if (tag_sample <= current_sample)
                {
                    if (tag_sample > d_trq_last_sample)
                        {
                            add_item_tag(0, this->nitems_written(0) + 1, tag.key, tag.value);
                        }
                    d_sensor_data_tags.pop();
                }
            else
                {
                    break;
                }
        }
    d_trq_last_sample = current_sample;
}


void hybrid_observables_gs::add_trk_obs(uint32_t n, const Gnss_Synchro &trk)
{
    // Keep the latest tracking data so that channels without a valid
    // time reference can be reported through the Monitor and to the
    // flowgraph channel status (secondary-frequency acquisition assistance)
    d_last_trk_data[n] = trk;
    // Latch a restarted carrier phase accumulator reported by the
    // tracking block: it is flagged on a single sample, which may
    // not be the one the observation is interpolated from
    if (!trk.Flag_carrier_phase_continuous)
        {
            d_channel_phase_discontinuity_pending[n] = true;
        }
    // Push the valid tracking Gnss_Synchros to their corresponding deque
    if (trk.Flag_valid_word)
        {
            if (std::string(trk.Signal, 2) == std::string("E6"))
                {
                    if (d_conf.enable_E6 == false)
                        {
                            return;
                        }
                }
            if (d_gnss_synchro_history->size(n) > 0)
                {
                    // Check if the last Gnss_Synchro comes from the same satellite as the previous ones
                    if (d_gnss_synchro_history->front(n).PRN != trk.PRN)
                        {
                            d_gnss_synchro_history->clear(n);
                            d_channel_has_previous_observation[n] = false;
                            // LOG(INFO) << "Channel " << d_gnss_synchro_history->front(n).Channel_ID << " changed satellite to PRN " << trk.PRN;
                        }
                }
            d_gnss_synchro_history->push_back(n, trk);
            d_gnss_synchro_history->back(n).RX_time = compute_T_rx_s(trk);
        }
}


void hybrid_observables_gs::prepare_deterministic_epoch(uint64_t rx_clock)
{
    // PVT messages, in the order the PVT sent them
    while (!d_det_pvt_messages.empty() && d_det_pvt_messages.front().first <= rx_clock)
        {
            apply_pvt_message(d_det_pvt_messages.front().second);
            d_det_pvt_messages.pop_front();
        }
    // Channel data up to just after the epoch, so that the interpolation has
    // its samples and history changes take effect at the same epoch every run
    const uint64_t limit = rx_clock + d_det_margin_samples;
    for (uint32_t n = 0; n < d_nchannels_out; n++)
        {
            auto &pending = d_det_pending_trk[n];
            while (!pending.empty() && pending.front().Tracking_sample_counter <= limit)
                {
                    add_trk_obs(n, pending.front());
                    pending.pop_front();
                }
        }
}


uint64_t hybrid_observables_gs::deterministic_pvt_delay_samples() const
{
    // The PVT reads an epoch one epoch age after its clock sample. Leave a
    // lookahead for the stream and another for scheduling and horizon rounding.
    return d_det_epoch_age_samples + 2 * DeterministicClock::instance().lookahead();
}


void hybrid_observables_gs::finish_deterministic_epoch(bool produced)
{
    const uint64_t rx_clock = d_Rx_clock_buffer.empty() ? 0 : d_Rx_clock_buffer.front();
    if (produced)
        {
            // The PVT applies telemetry data and stamps its messages by epoch sample.
            add_item_tag(0, this->nitems_written(0), pmt::mp("deterministic_epoch"), pmt::from_uint64(rx_clock));
        }
    std::lock_guard<std::mutex> lock(d_det_stamps_mutex);
    if (produced)
        {
            d_det_output_stamps.emplace_back(this->nitems_written(0), rx_clock);
        }
    if (d_Rx_clock_buffer.size() == d_Rx_clock_buffer.capacity())
        {
            // Publish the PVT's pending stamp before advancing the next epoch,
            // also advancing when an epoch produces no valid observations.
            d_det_next_epoch = d_Rx_clock_buffer[1];
        }
}


uint64_t hybrid_observables_gs::deterministic_downstream_bound()
{
    const auto state = detail();
    if (!state || state->noutputs() < 1)
        {
            return NO_SAMPLE_STAMP;
        }
    const auto output = state->output(0);
    if (!output)
        {
            return NO_SAMPLE_STAMP;
        }
    uint64_t consumed = NO_SAMPLE_STAMP;
    {
        gr::thread::scoped_lock lock(*output->mutex());
        for (size_t r = 0; r < output->nreaders(); r++)
            {
                consumed = std::min(consumed, output->reader(r)->nitems_read());
            }
    }
    // The oldest epoch that the PVT has not finished, or the next one to
    // compute if this block lags behind: a message that the PVT sends for it
    // takes effect one delay later, so the stream may run up to there
    uint64_t epoch;
    {
        std::lock_guard<std::mutex> lock(d_det_stamps_mutex);
        epoch = d_det_next_epoch;
        while (!d_det_output_stamps.empty() && d_det_output_stamps.front().first < consumed)
            {
                d_det_output_stamps.pop_front();
            }
        if (!d_det_output_stamps.empty())
            {
                epoch = std::min(epoch, d_det_output_stamps.front().second);
            }
    }
    const uint64_t lookahead = DeterministicClock::instance().lookahead();
    const uint64_t reach = epoch + deterministic_pvt_delay_samples();
    return reach > lookahead ? reach - lookahead : 0;
}


void hybrid_observables_gs::deterministic_forecast(gr_vector_int &ninput_items_required)
{
    for (uint32_t n = 0; n < d_nchannels_out; n++)
        {
            ninput_items_required[n] = 0;
        }
    ninput_items_required[d_nchannels_in - 1] = 1;
    const auto state = detail();
    if (!state)
        {
            return;
        }
    int32_t waiting_channel = -1;
    for (uint32_t n = 0; n < d_nchannels_out; n++)
        {
            const auto input = state->input(n);
            gr::thread::scoped_lock lock(*input->mutex());
            if (input->items_available() > 0)
                {
                    // Drain channel backlogs even when the clock is stalled
                    ninput_items_required[d_nchannels_in - 1] = 0;
                    return;
                }
            if (waiting_channel < 0 && !input->done())
                {
                    waiting_channel = static_cast<int32_t>(n);
                }
        }
    const auto clock = state->input(d_nchannels_in - 1);
    bool clock_finished = false;
    {
        gr::thread::scoped_lock lock(*clock->mutex());
        clock_finished = clock->done() && clock->items_available() == 0;
    }
    if (clock_finished && waiting_channel >= 0)
        {
            // Wait for the channels that are still running instead of ending
            // here, so that they process their whole input
            ninput_items_required[d_nchannels_in - 1] = 0;
            ninput_items_required[waiting_channel] = 1;
        }
}


int hybrid_observables_gs::general_work(int noutput_items __attribute__((unused)),
    gr_vector_int &ninput_items, gr_vector_const_void_star &input_items,
    gr_vector_void_star &output_items)
{
    const auto **in = reinterpret_cast<const Gnss_Synchro **>(&input_items[0]);
    auto **out = reinterpret_cast<Gnss_Synchro **>(&output_items[0]);

    if (d_det_producer)
        {
            // GNU Radio dispatches messages only between calls: take the PVT
            // messages queued since then, which may be due at this epoch
            const pmt::pmt_t port = pmt::mp("pvt_to_observables");
            pmt::pmt_t msg;
            while ((msg = delete_head_nowait(port)))
                {
                    msg_handler_pvt_to_observables(msg);
                }
        }

    // Push receiver clock into history buffer (connected to the last of the input channels)
    // The clock buffer gives time to the channels to compute the tracking observables
    if (ninput_items[d_nchannels_in - 1] > 0)
        {
            d_Rx_clock_buffer.push_back(in[d_nchannels_in - 1][0].Tracking_sample_counter);
            if (d_det_producer)
                {
                    // The next epoch to compute, until this call computes it
                    d_det_next_epoch = d_Rx_clock_buffer.front();
                }

            std::vector<gr::tag_t> tags_vec;
            // Propagate sensor data tags
            get_tags_in_range(tags_vec, d_nchannels_in - 1, this->nitems_read(d_nchannels_in - 1), this->nitems_read(d_nchannels_in - 1) + ninput_items[d_nchannels_in - 1], pmt::mp("sensor_data"));
            for (const auto &tag : tags_vec)
                {
                    d_sensor_data_tags.emplace(tag);
                }

            // time tags
            tags_vec.clear();
            this->get_tags_in_range(tags_vec, d_nchannels_in - 1, this->nitems_read(d_nchannels_in - 1), this->nitems_read(d_nchannels_in - 1) + 1, pmt::mp("timetag"));
            for (const auto &it : tags_vec)
                {
                    try
                        {
                            if (pmt::any_ref(it.value).type().hash_code() == typeid(const std::shared_ptr<GnssTime>).hash_code())
                                {
                                    const auto timetag = wht::any_cast<const std::shared_ptr<GnssTime>>(pmt::any_ref(it.value));
                                    // std::cout << "[Time ch ] timetag: " << timetag->rx_time << "\n";
                                    d_TimeChannelTagTimestamps.push(*timetag);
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
                }

            // Consume one item from the clock channel (last of the input channels)
            consume(static_cast<int32_t>(d_nchannels_in) - 1, 1);
        }

    // Push the tracking observables into buffers to allow the observable interpolation at the desired Rx clock
    for (uint32_t n = 0; n < d_nchannels_out; n++)
        {
            // *************** time tags ****************
            //            std::vector<gr::tag_t> tags_vec;
            //            this->get_tags_in_range(tags_vec, n, this->nitems_read(n), this->nitems_read(n) + ninput_items[n]);
            //            for (std::vector<gr::tag_t>::iterator it = tags_vec.begin(); it != tags_vec.end(); ++it)
            //                {
            //                    try
            //                        {
            //                            if (pmt::any_ref(it->value).type().hash_code() == typeid(const std::shared_ptr<GnssTime>).hash_code())
            //                                {
            //                                    const std::shared_ptr<GnssTime> timetag = wht::any_cast<const std::shared_ptr<GnssTime>>(pmt::any_ref(it->value));
            //                                    //std::cout << "[ch " << n << "] timetag: " << timetag->rx_time << "\n";
            //                                    d_SourceTagTimestamps.at(n).push(*timetag);
            //                                }
            //                            else
            //                                {
            //                                    std::cout << "hash code not match\n";
            //                                }
            //                        }
            //                    catch (const wht::bad_any_cast &e)
            //                        {
            //                            std::cout << "msg Bad any_cast: " << e.what();
            //                        }
            //                }

            // ************ end time tags **************
            for (int32_t m = 0; m < ninput_items[n]; m++)
                {
                    if (d_det_producer)
                        {
                            // taken into account when its epoch is computed
                            d_det_pending_trk[n].push_back(in[n][m]);
                        }
                    else
                        {
                            add_trk_obs(n, in[n][m]);
                        }
                }
            consume(n, ninput_items[n]);
        }

    if (ninput_items[d_nchannels_in - 1] == 0)
        {
            return 0;
        }

    if (d_Rx_clock_buffer.size() == d_Rx_clock_buffer.capacity())
        {
            if (d_det_producer)
                {
                    prepare_deterministic_epoch(d_Rx_clock_buffer.front());
                }
            std::vector<Gnss_Synchro> epoch_data(d_nchannels_out);
            std::vector<double> interp_tow_offset_ms(d_nchannels_out, 0.0);
            int32_t n_valid = 0;
            int32_t n_trk_only = 0;
            for (uint32_t n = 0; n < d_nchannels_out; n++)
                {
                    Gnss_Synchro interpolated_gnss_synchro{};
                    if (!interp_trk_obs(interpolated_gnss_synchro, n, d_Rx_clock_buffer.front(), &interp_tow_offset_ms[n]))
                        {
                            // Produce an empty observation
                            interpolated_gnss_synchro = Gnss_Synchro();
                            if ((d_conf.enable_monitor || d_conf.enable_coarse_time) && has_fresh_trk_data(n, d_Rx_clock_buffer.front()))
                                {
                                    // Report the latest tracking data (e.g., C/N0, Doppler) for
                                    // channels lacking a valid time reference, such as Galileo E6
                                    // when no I/NAV or F/NAV channel provides the time of week.
                                    // The PVT block can also compute a position fix from the
                                    // code epochs of channels whose time of week is not decoded yet
                                    interpolated_gnss_synchro = d_last_trk_data[n];
                                    n_trk_only++;
                                }
                            interpolated_gnss_synchro.Flag_valid_pseudorange = false;
                            interpolated_gnss_synchro.Flag_valid_word = false;
                            interpolated_gnss_synchro.Flag_valid_acquisition = false;
                            interpolated_gnss_synchro.Channel_ID = n;
                        }
                    else
                        {
                            n_valid++;
                        }
                    epoch_data[n] = std::move(interpolated_gnss_synchro);
                }
            // counts every produced epoch, including those with no valid
            // observation at all, so that gaps in a channel are always visible
            d_epoch_counter++;

            if (d_T_rx_TOW_set)
                {
                    update_TOW(epoch_data);
                }
            else
                {
                    if (n_valid > 0)
                        {
                            update_TOW(epoch_data);
                        }
                }

            if (n_valid > 0)
                {
                    compute_pranges(epoch_data, interp_tow_offset_ms);
                    set_tag_timestamp_in_sdr_timeframe(epoch_data, d_Rx_clock_buffer.front());
                    propagate_sensor_data(epoch_data);
                }

            // Cycle slip detection runs first: the carrier smoothing filter needs
            // to know whether the carrier phase is continuous before using it
            if (n_valid > 0)
                {
                    detect_cycle_slips(epoch_data, d_Rx_clock_buffer.front());
                }

            // Carrier smoothing (optional)
            if (d_conf.enable_carrier_smoothing == true)
                {
                    smooth_pseudoranges(epoch_data);
                }

            // output the observables set to the PVT block
            for (uint32_t n = 0; n < d_nchannels_out; n++)
                {
                    out[n][0] = epoch_data[n];
                }
            // report the receiver time every 100 ms and the channel status every second
            d_T_time_report_timer_ms += d_T_rx_step_ms;
            d_T_status_report_timer_ms += d_T_rx_step_ms;
            const bool report_channel_status = (d_T_status_report_timer_ms >= 1000);
            if (report_channel_status || (d_T_time_report_timer_ms >= 100))
                {
                    // Advance the flowgraph's clock even with no tracking or PVT fix.
                    // Counting processed epochs also preserves recorded-data timing.
                    this->message_port_pub(pmt::mp("status"), pmt::from_double(static_cast<double>(d_epoch_counter) * d_T_rx_step_s));
                    d_T_time_report_timer_ms = 0;
                }
            if (report_channel_status)
                {
                    for (uint32_t n = 0; n < d_nchannels_out; n++)
                        {
                            std::shared_ptr<Gnss_Synchro> gnss_synchro_sptr = std::make_shared<Gnss_Synchro>(epoch_data[n]);
                            if (!gnss_synchro_sptr->Flag_valid_pseudorange && has_fresh_trk_data(n, d_Rx_clock_buffer.front()))
                                {
                                    // Tracking-only status: the channel is locked but has no
                                    // valid time reference yet. The flowgraph uses its Doppler
                                    // to assist the acquisition of the same satellite on a
                                    // secondary frequency. Never a valid observable.
                                    gnss_synchro_sptr = std::make_shared<Gnss_Synchro>(d_last_trk_data[n]);
                                    gnss_synchro_sptr->Flag_valid_pseudorange = false;
                                    gnss_synchro_sptr->Flag_valid_word = false;
                                    gnss_synchro_sptr->Flag_valid_acquisition = false;
                                    gnss_synchro_sptr->Channel_ID = n;
                                }
                            // publish gnss_synchro to the gnss_flowgraph channel status monitor
                            this->message_port_pub(pmt::mp("status"), pmt::make_any(gnss_synchro_sptr));
                        }
                    d_T_status_report_timer_ms = 0;
                }

            if (d_dump)
                {
                    // MULTIPLEXED FILE RECORDING - Record results to file
                    try
                        {
                            double tmp_double;
                            for (uint32_t i = 0; i < d_nchannels_out; i++)
                                {
                                    tmp_double = out[i][0].RX_time;
                                    d_dump_file.write(reinterpret_cast<char *>(&tmp_double), sizeof(double));
                                    tmp_double = out[i][0].interp_TOW_ms / 1000.0;
                                    d_dump_file.write(reinterpret_cast<char *>(&tmp_double), sizeof(double));
                                    tmp_double = out[i][0].Carrier_Doppler_hz;
                                    d_dump_file.write(reinterpret_cast<char *>(&tmp_double), sizeof(double));
                                    tmp_double = out[i][0].Carrier_phase_rads / TWO_PI;
                                    d_dump_file.write(reinterpret_cast<char *>(&tmp_double), sizeof(double));
                                    tmp_double = out[i][0].Pseudorange_m;
                                    d_dump_file.write(reinterpret_cast<char *>(&tmp_double), sizeof(double));
                                    tmp_double = static_cast<double>(out[i][0].PRN);
                                    d_dump_file.write(reinterpret_cast<char *>(&tmp_double), sizeof(double));
                                    tmp_double = static_cast<double>(out[i][0].Flag_valid_pseudorange);
                                    d_dump_file.write(reinterpret_cast<char *>(&tmp_double), sizeof(double));
                                }
                        }
                    catch (const std::ofstream::failure &e)
                        {
                            LOG(WARNING) << "Exception writing observables dump file " << e.what();
                            d_dump = false;
                        }
                }

            if (n_valid > 0 || n_trk_only > 0)
                {
                    // Without the Monitor, GSV still needs the signal and C/N0
                    // of channels without a time reference. Add them after the
                    // sensor tags and dump so an unaligned tracking sample
                    // cannot advance the observation epoch.
                    if (!d_conf.enable_monitor)
                        {
                            for (uint32_t n = 0; n < d_nchannels_out; n++)
                                {
                                    auto &obs = out[n][0];
                                    if (!obs.Flag_valid_word && has_fresh_trk_data(n, d_Rx_clock_buffer.front()))
                                        {
                                            const auto &trk = d_last_trk_data[n];
                                            obs.System = trk.System;
                                            obs.PRN = trk.PRN;
                                            std::copy_n(trk.Signal, sizeof(trk.Signal), obs.Signal);
                                            obs.tracking_component = trk.tracking_component;
                                            obs.CN0_dB_hz = trk.CN0_dB_hz;
                                        }
                                }
                        }
                    // LOG(INFO) << "OBS: diff time: " << out[0][0].RX_time * 1000.0 - old_time_debug;
                    // old_time_debug = out[0][0].RX_time * 1000.0;
                    if (d_det_producer)
                        {
                            finish_deterministic_epoch(true);
                        }
                    return 1;
                }
        }
    if (d_always_output_gs)
        {
            Gnss_Synchro empty_gs{};
            for (uint32_t n = 0; n < d_nchannels_out; n++)
                {
                    out[n][0] = empty_gs;
                }
            if (d_det_producer)
                {
                    finish_deterministic_epoch(true);
                }
            return 1;
        }
    if (d_det_producer)
        {
            finish_deterministic_epoch(false);
        }
    return 0;
}
