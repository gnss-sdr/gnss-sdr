/*!
 * \file pcps_acquisition.cc
 * \brief This class implements a Parallel Code Phase Search Acquisition
 * \authors <ul>
 *          <li> Javier Arribas, 2011. jarribas(at)cttc.es
 *          <li> Luis Esteve, 2012. luis(at)epsilon-formacion.com
 *          <li> Marc Molina, 2013. marc.molina.pena@gmail.com
 *          <li> Cillian O'Driscoll, 2017. cillian(at)ieee.org
 *          </ul>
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

#include "pcps_acquisition.h"
#include "GLONASS_L1_L2_CA.h"     // for GLONASS_PRN
#include "GNSS_MATH_CONSTANTS.h"  // for TWO_PI
#include "gnss_frequencies.h"
#include "gnss_sdr_create_directory.h"
#include "gnss_sdr_filesystem.h"
#include "gnss_synchro.h"
#include "matlab_writter_helper.h"
#include <boost/math/special_functions/gamma.hpp>
#include <gnuradio/io_signature.h>
#include <pmt/pmt.h>        // for from_long
#include <pmt/pmt_sugar.h>  // for mp
#include <volk/volk.h>
#include <volk_gnsssdr/volk_gnsssdr.h>
#include <algorithm>  // for std::fill_n, std::min, std::copy
#include <array>
#include <cmath>  // for floor, fmod, rint, ceil
#include <exception>
#include <iostream>
#include <limits>
#include <map>
#include <vector>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif


namespace
{
float compute_threshold(float pfa, uint32_t effective_fft_size, uint32_t num_doppler_bins, uint32_t max_dwells)
{
    const int num_bins = effective_fft_size * num_doppler_bins;
    return static_cast<float>(2.0 * boost::math::gamma_p_inv(2.0 * max_dwells, std::pow(1.0 - pfa, 1.0 / static_cast<float>(num_bins))));
}

std::string get_dump_filename(std::string dump_filename)
{
    std::string dump_path;

    // Get path
    if (dump_filename.find_last_of('/') != std::string::npos)
        {
            const auto last_slash_index = dump_filename.find_last_of('/');
            dump_path = dump_filename.substr(0, last_slash_index);
            dump_filename = dump_filename.substr(last_slash_index + 1);
        }
    else
        {
            dump_path = std::string(".");
        }

    if (dump_filename.empty())
        {
            dump_filename = "acquisition";
        }

    // remove extension if any
    if (dump_filename.substr(1).find_last_of('.') != std::string::npos)
        {
            dump_filename = dump_filename.substr(0, dump_filename.find_last_of('.'));
        }

    if (!gnss_sdr_create_directory(dump_path))
        {
            std::cerr << "GNSS-SDR cannot create dump file for the Acquisition block. Wrong permissions?\n";
            return {};
        }

    return dump_path + fs::path::preferred_separator + dump_filename;
}

template <typename T>
uint32_t aligned_row_stride(uint32_t row_size)
{
    const auto alignment = static_cast<size_t>(volk_get_alignment());
    if (alignment == 0)
        {
            return row_size;
        }

    uint32_t stride = row_size;
    while ((static_cast<size_t>(stride) * sizeof(T)) % alignment != 0)
        {
            ++stride;
        }
    return stride;
}

// Offset of a dwell from the start of a window of consecutive dwells. Each
// dwell is samples_per_dwell long, and one more sample is skipped whenever the
// dropped fraction adds up to a full sample, as general_work() does when it
// reads dwells from the stream (DDA/Bresenham).
uint64_t dwell_offset(uint32_t samples_per_dwell, double residual, uint32_t dwell)
{
    uint64_t offset = 0;
    double accum = 0.0;
    for (uint32_t k = 0; k < dwell; k++)
        {
            offset += samples_per_dwell;
            accum += residual;
            if (accum >= 1.0)
                {
                    offset += 1;
                    accum -= 1.0;
                }
        }
    return offset;
}

// Doppler separation between a full-grid winner and the CFAR reference row
// opposite to it, (index + num_bins / 2) % num_bins. The floor is intended:
// that row is num_bins / 2 rows away, or num_bins - num_bins / 2 if it wraps.
float opposite_reference_separation_hz(uint32_t num_bins, uint32_t doppler_step)
{
    const uint32_t separation_bins = num_bins / 2U;
    return static_cast<float>(separation_bins) * static_cast<float>(doppler_step);
}
}  // namespace

pcps_acquisition_sptr pcps_make_acquisition(const Acq_Conf& conf_)
{
    return pcps_acquisition_sptr(new pcps_acquisition(conf_));
}


pcps_acquisition::pcps_acquisition(const Acq_Conf& conf_)
    : acquisition_impl_interface("pcps_acquisition",
          gr::io_signature::make(1, 1, conf_.it_size),
          gr::io_signature::make(0, 1, sizeof(Gnss_Synchro))),
      d_acq_parameters(conf_),
      d_dump_filename(conf_.dump ? get_dump_filename(conf_.dump_filename) : std::string{}),
      d_doppler_max(conf_.doppler_max),
      d_samplesPerChip(conf_.samples_per_chip),
      d_doppler_step(conf_.doppler_step),
      d_samples_to_consume(conf_.GetSamplesPerDwell()),
      d_dwell_residual_samples(conf_.GetDwellResidualSamples()),
      d_fft_size(conf_.sampled_ms == conf_.ms_per_code ? d_samples_to_consume : d_samples_to_consume * 2),
      d_effective_fft_size(conf_.bit_transition_flag ? (d_fft_size / 2) : d_fft_size),
      d_magnitude_grid_stride(aligned_row_stride<float>(d_effective_fft_size)),
      d_doppler_wipeoffs_stride(aligned_row_stride<gr_complex>(d_fft_size)),
      d_num_doppler_bins(static_cast<uint32_t>(std::ceil(static_cast<double>(2 * d_doppler_max) / static_cast<double>(d_doppler_step)))),
      d_num_doppler_bins_step2(conf_.num_doppler_bins_step2),
      d_dump_channel(conf_.dump_channel),
      d_min_reference_separation_hz((static_cast<float>(conf_.reference_bin_min_sidelobes) + 0.5F) / (static_cast<float>(conf_.sampled_ms) / 1000.0F)),
      // Inline, not via needs_extra_reference_row(candidate_bins) -- that
      // helper reads d_use_CFAR_algorithm_flag, declared (so initialized)
      // later in this same list; see its own doc comment in the header.
      d_full_grid_reference_needs_extra_row(conf_.use_CFAR_algorithm_flag && (opposite_reference_separation_hz(d_num_doppler_bins, d_doppler_step) < d_min_reference_separation_hz)),
      // Reserve two reference rows for a full grid that needs them.
      d_num_doppler_bins_full_grid_active(d_num_doppler_bins + (d_full_grid_reference_needs_extra_row ? (d_num_doppler_bins > 1U ? 2U : 1U) : 0U)),
      d_num_doppler_bins_capacity(d_num_doppler_bins + 2U),
      d_threshold_step_two(conf_.pfa2 > 0.0 ? compute_threshold(conf_.pfa2, d_effective_fft_size, d_num_doppler_bins_step2, conf_.bit_transition_flag ? 1 : conf_.max_dwells) : conf_.threshold),
      d_cshort(conf_.it_size != sizeof(gr_complex)),
      d_use_CFAR_algorithm_flag(conf_.use_CFAR_algorithm_flag),
      d_dump(!d_dump_filename.empty()),
      d_refine_doppler(conf_.refine_doppler && !conf_.bit_transition_flag && conf_.sampled_ms == conf_.ms_per_code),
      d_worker(nullptr),
      d_gnss_synchro(nullptr),
      d_state(0),
      d_doppler_center(0),
      d_doppler_bias(0),
      d_num_doppler_bins_active(d_num_doppler_bins_full_grid_active),
      d_num_reference_rows_active(d_full_grid_reference_needs_extra_row ? (d_num_doppler_bins > 1U ? 2U : 1U) : 0U),
      d_threshold_active(conf_.pfa > 0.0 ? compute_threshold(conf_.pfa, d_effective_fft_size, d_num_doppler_bins, conf_.bit_transition_flag ? 1 : conf_.max_dwells) : conf_.threshold),
      d_buffer_sample_count(0),
      d_dwell_residual_accum(0.0),
      d_pending_skip_samples(0),
      d_channel(0),
      d_resampler_latency_samples(conf_.resampler_latency_samples),
      d_sample_count(0),
      d_step_two(false),
      d_active(false),
      d_worker_active(false),
      d_num_noncoherent_integrations_counter(0),
      d_dump_number(0),
      d_input_power(0),
      d_doppler_center_step_two(0),
      d_magnitude_grid(std::max(d_num_doppler_bins_capacity, d_num_doppler_bins_step2) * d_magnitude_grid_stride),
      d_tmp_buffer(d_effective_fft_size),
      d_input_signal(d_fft_size),
      d_refine_dwells(d_refine_doppler ? static_cast<size_t>(std::max(1U, conf_.max_dwells)) * d_samples_to_consume : 0),
      d_refine_wipeoff(d_refine_doppler ? d_samples_to_consume : 0),
      d_grid_doppler_wipeoffs_step_two(d_acq_parameters.make_2_steps ? d_num_doppler_bins_step2 * d_doppler_wipeoffs_stride : 0),
      d_ifft(gnss_fft_rev_make_unique(d_fft_size)),
      d_grid_doppler_wipeoffs(d_num_doppler_bins_capacity * d_doppler_wipeoffs_stride),
      d_fft_codes(d_fft_size),
      d_local_code(d_refine_doppler ? d_samples_to_consume : 0),
      // Allocate the buffer only when we need it. Buffering may be skipped in case of blocking operation
      // or when the number of non-coherent integrations is 1, as samples may be copied directly to d_input_signal
      // The window includes the samples skipped between dwells to stay aligned with the true dwell boundary.
      d_data_buffer_size((d_acq_parameters.blocking || d_acq_parameters.max_dwells <= 1) ? 0 : dwell_offset(d_samples_to_consume, d_dwell_residual_samples, d_acq_parameters.max_dwells - 1) + d_samples_to_consume),
      d_fft_if(gnss_fft_fwd_make_unique(d_fft_size))
{
    this->message_port_register_out(pmt::mp("events"));

    // d_fft_size = next power of two?  ////

    // COD:
    // Experimenting with the overlap/save technique for handling bit trannsitions
    // The problem: Circular correlation is asynchronous with the received code.
    // In effect the first code phase used in the correlation is the current
    // estimate of the code phase at the start of the input buffer. If this is 1/2
    // of the code period a bit transition would move all the signal energy into
    // adjacent frequency bands at +/- 1/T where T is the integration time.
    //
    // We can avoid this by doing linear correlation, effectively doubling the
    // size of the input buffer and padding the code with zeros.
    // if (d_acq_parameters.bit_transition_flag)
    // {
    //  d_fft_size = d_consumed_samples * 2;
    //  d_acq_parameters.max_dwells = 1;  // Activation of d_acq_parameters.bit_transition_flag invalidates the value of d_acq_parameters.max_dwells
    // }

    std::fill(d_magnitude_grid.begin(), d_magnitude_grid.end(), 0.0F);

    if (d_fft_size > d_samples_to_consume)  // It will always contain zero padding, just write it once here
        {
            std::fill_n(d_input_signal.data() + d_samples_to_consume, d_fft_size - d_samples_to_consume, gr_complex(0.0, 0.0));
        }

    update_grid_doppler_wipeoffs();

#if CUDA_GPU_ACCEL
    if (d_acq_parameters.use_cuda)
        {
            init_cuda_engine();
        }
#endif

    // Batch input by one dwell (at least one millisecond at the decimated rate)
    // to reduce scheduler wakeups; idle acquisition produces no output.
    // general_work() relies on each call seeing at least one dwell of new samples.
    // As pcps_acquisition is not inherited from gr::sync_block, This doesn't prevent us
    // from producing exactly 1 sample (or even 0 samples) in the general_work
    this->set_output_multiple(std::max<uint32_t>(1U, d_samples_to_consume));
    if (d_data_buffer_size)
        {
            // Keep the rest of the window as history, so that a search can start
            // from samples that have already arrived. The window buffer itself is
            // allocated when a search starts (see general_work()).
            set_history(d_data_buffer_size - d_samples_to_consume + 1);
        }

    // A search needs its window beyond its progress (GNSS-SDR.deterministic=true).
    // Blocking searches publish progress at every dwell. With the acquisition
    // resampler, sample counts are at the decimated rate, as in update_synchro().
    if (d_acq_parameters.use_automatic_resampler)
        {
            d_det.set_decimation(static_cast<uint64_t>(std::lround(d_acq_parameters.resampler_ratio)));
        }
    d_det.require_span((d_data_buffer_size != 0 ? d_data_buffer_size : d_samples_to_consume) + 1);
}


#if CUDA_GPU_ACCEL
void pcps_acquisition::init_cuda_engine()
{
    const uint32_t max_bins = std::max(d_num_doppler_bins_capacity, d_num_doppler_bins_step2);
    auto engine = std::make_unique<CudaPcpsEngine>(d_fft_size, d_effective_fft_size, max_bins, d_acq_parameters.cuda_device);
    if (!engine->is_valid())
        {
            LOG(WARNING) << "CUDA acquisition engine could not be initialized (" << engine->last_error()
                         << "). Falling back to the CPU implementation.";
            return;
        }
    d_cuda_engine = std::move(engine);
    LOG(INFO) << "PCPS acquisition grid will be computed on CUDA device " << d_cuda_engine->device_name()
              << " (FFT size " << d_fft_size << ", up to " << max_bins << " Doppler bins, "
              << d_cuda_engine->device_bytes() / 1024 << " KiB device memory)";
    cuda_upload_wipeoffs(CudaPcpsEngine::MAIN_GRID);
}


void pcps_acquisition::cuda_upload_wipeoffs(CudaPcpsEngine::GridId grid)
{
    if (!d_cuda_engine)
        {
            return;
        }
    const bool step2 = (grid == CudaPcpsEngine::STEP2_GRID);
    const uint32_t bins = step2 ? d_num_doppler_bins_step2 : d_num_doppler_bins_active;
    if (bins == 0U || (step2 && d_grid_doppler_wipeoffs_step_two.empty()))
        {
            return;
        }
    std::vector<const std::complex<float>*> rows(bins);
    for (uint32_t k = 0; k < bins; k++)
        {
            rows[k] = step2 ? doppler_wipeoff_step_two_data(k) : doppler_wipeoff_data(k);
        }
    if (!d_cuda_engine->set_doppler_wipeoffs(grid, rows.data(), bins))
        {
            LOG(WARNING) << "CUDA acquisition: failed to upload Doppler grid (" << d_cuda_engine->last_error()
                         << "). Falling back to the CPU implementation.";
            d_cuda_engine.reset();
        }
}


bool pcps_acquisition::doppler_grid_cuda(const gr_complex* in)
{
    const auto bin_count = d_step_two ? d_num_doppler_bins_step2 : d_num_doppler_bins_active;
    const auto grid_id = d_step_two ? CudaPcpsEngine::STEP2_GRID : CudaPcpsEngine::MAIN_GRID;
    const uint32_t offset = (d_acq_parameters.bit_transition_flag ? d_effective_fft_size : 0);
    const bool accumulate = (d_num_noncoherent_integrations_counter != 1);

    std::vector<float*> rows(bin_count);
    for (uint32_t k = 0; k < bin_count; k++)
        {
            rows[k] = magnitude_grid_data(k);
        }
    return d_cuda_engine->compute_grid(in, grid_id, bin_count, offset, accumulate, rows.data());
}
#endif


bool pcps_acquisition::stop()
{
    try
        {
            {
                gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
                d_active = false;
                worker_cv.notify_one();
            }
            wait_if_active();
            gr::thread::scoped_lock lock(d_setlock);
            d_state = 0;
            release_data_buffer();
        }
    catch (const std::exception& e)
        {
            LOG(WARNING) << "Exception while waiting for the acquisition worker to terminate: " << e.what();
        }
    catch (...)
        {
            LOG(WARNING) << "Unknown exception while waiting for the acquisition worker to terminate";
        }
    return acquisition_impl_interface::stop();
}


void pcps_acquisition::set_active(bool active)
{
    {
        gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
        d_active = active;
        if (!active)
            {
                worker_cv.notify_one();
            }
        else
            {
                // GNSS-SDR.deterministic=true: a lookahead after the event that caused it
                d_det.activate(d_sample_count, d_channel);
            }
    }

    if (!active)
        {
            wait_if_active();
            // The channel leaves acquisition: drop the search, so that the next
            // activation starts a new one, and give the window buffer back.
            gr::thread::scoped_lock lock(d_setlock);
            d_state = 0;
            release_data_buffer();
        }
}


void pcps_acquisition::release_data_buffer()
{
    // swap() frees the memory; clear() would keep the capacity
    volk_gnsssdr::vector<std::complex<float>>().swap(d_data_buffer);
}


void pcps_acquisition::set_resampler_latency(uint32_t latency_samples)
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
    d_resampler_latency_samples = latency_samples;
}


void pcps_acquisition::set_local_code(std::complex<float>* code)
{
    // This will check if it's fdma, if yes will update the intermediate frequency and the doppler grid
    if (is_fdma())
        {
            update_grid_doppler_wipeoffs();
        }
    // COD
    // Here we want to create a buffer that looks like this:
    // [ 0 0 0 ... 0 c_0 c_1 ... c_L]
    // where c_i is the local code and there are L zeros and L chips
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
    if (d_acq_parameters.bit_transition_flag)
        {
            const int32_t offset = d_fft_size / 2;
            std::fill_n(d_fft_if->get_inbuf(), offset, gr_complex(0.0, 0.0));
            std::copy(code, code + offset, d_fft_if->get_inbuf() + offset);
        }
    else
        {
            if (d_acq_parameters.sampled_ms == d_acq_parameters.ms_per_code)
                {
                    std::copy(code, code + d_samples_to_consume, d_fft_if->get_inbuf());
                    if (d_refine_doppler)
                        {
                            std::copy(code, code + d_samples_to_consume, d_local_code.data());
                        }
                }
            else
                {
                    std::fill_n(d_fft_if->get_inbuf(), d_fft_size - d_samples_to_consume, gr_complex(0.0, 0.0));
                    std::copy(code, code + d_samples_to_consume, d_fft_if->get_inbuf() + d_samples_to_consume);
                }
        }

    d_fft_if->execute();  // We need the FFT of local code
    volk_32fc_conjugate_32fc(d_fft_codes.data(), d_fft_if->get_outbuf(), d_fft_size);
#if CUDA_GPU_ACCEL
    if (d_cuda_engine && !d_cuda_engine->set_fft_codes(d_fft_codes.data()))
        {
            LOG(WARNING) << "CUDA acquisition: failed to upload local code (" << d_cuda_engine->last_error()
                         << "). Falling back to the CPU implementation.";
            d_cuda_engine.reset();
        }
#endif
}


bool pcps_acquisition::is_fdma()
{
    // reset the intermediate frequency
    d_doppler_bias = 0;

    // Dealing with FDMA system
    const auto is_1G = strcmp(d_gnss_synchro->Signal, "1G") == 0;
    const auto is_2G = strcmp(d_gnss_synchro->Signal, "2G") == 0;
    const auto is_glonass = is_1G || is_2G;

    if (is_glonass)
        {
            const auto freq = is_1G ? DFRQ1_GLO : DFRQ2_GLO;
            d_doppler_bias = static_cast<int32_t>(freq * GLONASS_PRN.at(d_gnss_synchro->PRN));
            DLOG(INFO) << "Trying to acquire SV PRN " << d_gnss_synchro->PRN << " with freq " << d_doppler_bias << " in Glonass Channel " << GLONASS_PRN.at(d_gnss_synchro->PRN) << '\n';
        }

    return is_glonass;
}


void pcps_acquisition::update_local_carrier(own::span<gr_complex> carrier_vector, float freq) const
{
    const auto fs_in = d_acq_parameters.use_automatic_resampler ? d_acq_parameters.resampled_fs : d_acq_parameters.fs_in;
    const auto phase_step_rad = static_cast<float>(TWO_PI) * freq / static_cast<float>(fs_in);
    std::array<float, 1> _phase{};
    volk_gnsssdr_s32f_sincos_32fc(carrier_vector.data(), -phase_step_rad, _phase.data(), carrier_vector.size());
}


void pcps_acquisition::update_grid_doppler_wipeoffs()
{
    // Center all candidate grids on d_doppler_center, including single-bin searches.
    const uint32_t candidate_count = d_num_doppler_bins_active - d_num_reference_rows_active;
    const auto half_span = static_cast<int32_t>((candidate_count - 1U) / 2U);
    for (uint32_t doppler_index = 0; doppler_index < candidate_count; doppler_index++)
        {
            const int32_t doppler = d_doppler_center + (static_cast<int32_t>(doppler_index) - half_span) * static_cast<int32_t>(d_doppler_step);
            update_local_carrier(own::span<gr_complex>(doppler_wipeoff_data(doppler_index), d_fft_size), static_cast<float>(d_doppler_bias + doppler));
        }
    if (d_num_reference_rows_active > 0U)
        {
            // Keep references at center +/- doppler_max; extending beyond the validated
            // passband can bias noise estimates. Use both sides for multiple candidates
            // so CFAR can select the reference opposite the winning peak.
            update_local_carrier(own::span<gr_complex>(doppler_wipeoff_data(candidate_count), d_fft_size), static_cast<float>(d_doppler_bias + d_doppler_center + static_cast<int32_t>(d_doppler_max)));
            if (d_num_reference_rows_active > 1U)
                {
                    update_local_carrier(own::span<gr_complex>(doppler_wipeoff_data(candidate_count + 1U), d_fft_size), static_cast<float>(d_doppler_bias + d_doppler_center - static_cast<int32_t>(d_doppler_max)));
                }
        }
#if CUDA_GPU_ACCEL
    cuda_upload_wipeoffs(CudaPcpsEngine::MAIN_GRID);
#endif
}


void pcps_acquisition::update_grid_doppler_wipeoffs_step2()
{
    for (uint32_t doppler_index = 0; doppler_index < d_num_doppler_bins_step2; doppler_index++)
        {
            const float doppler = (static_cast<float>(doppler_index) - static_cast<float>(floor(d_num_doppler_bins_step2 / 2.0))) * d_acq_parameters.doppler_step2;
            // d_doppler_center_step_two holds the unbiased Doppler reported by the coarse
            // stage, so the FDMA frequency offset must be added back to the wipeoff
            update_local_carrier(own::span<gr_complex>(doppler_wipeoff_step_two_data(doppler_index), d_fft_size), static_cast<float>(d_doppler_bias) + d_doppler_center_step_two + doppler);
        }
#if CUDA_GPU_ACCEL
    cuda_upload_wipeoffs(CudaPcpsEngine::STEP2_GRID);
#endif
}


void pcps_acquisition::log_acquisition(const AcquisitionResult& result) const
{
    DLOG(INFO) << (result.positive_acq ? "positive" : "negative") << " acquisition"
               << ", satellite " << d_gnss_synchro->System << " " << d_gnss_synchro->PRN
               << ", sample_stamp " << result.sample_count
               << ", test statistics value " << result.test_statistics
               << ", test statistics threshold " << get_threshold()
               << ", code phase " << d_gnss_synchro->Acq_delay_samples
               << ", doppler " << static_cast<double>(result.doppler)
               << ", input signal power " << d_input_power
               << ", Assist doppler_center " << d_doppler_center;
}


void pcps_acquisition::send_positive_acquisition(const AcquisitionResult& result)
{
    log_acquisition(result);

    if (!d_channel_fsm.expired())
        {
            // the channel FSM is set, so, notify it directly the positive acquisition to minimize delays
            const DeterministicClock::Scope cause(d_det.clock_sample(result.sample_count));
            d_channel_fsm.lock()->Event_valid_acquisition();
        }
    else
        {
            // Declare positive acquisition using a message port
            // 0=STOP_CHANNEL 1=ACQ_SUCCEES 2=ACQ_FAIL
            this->message_port_pub(pmt::mp("events"), pmt::from_long(1));
        }
    LOG(INFO) << "Successful acquisition in channel " << d_channel
              << " for satellite " << d_gnss_synchro->System << " " << d_gnss_synchro->PRN
              << ": Doppler " << d_gnss_synchro->Acq_doppler_hz << " Hz, code phase " << d_gnss_synchro->Acq_delay_samples
              << " samples, test statistic " << result.test_statistics << " (threshold " << get_threshold() << ")";

    // Copy and push current Gnss_Synchro to monitor queue
    if (d_acq_parameters.enable_monitor_output)
        {
            d_monitor_queue.push(*d_gnss_synchro);
        }
}


void pcps_acquisition::send_negative_acquisition(const AcquisitionResult& result)
{
    log_acquisition(result);

    if (d_det.enabled())
        {
            // Applied by dispatch_deterministic_events(), without the lock held
            d_det.raise(DeterministicClock::ACQ_NEGATIVE, result.sample_count);
            return;
        }

    // Declare negative acquisition using a message port
    // 0=STOP_CHANNEL 1=ACQ_SUCCEES 2=ACQ_FAIL
    this->message_port_pub(pmt::mp("events"), pmt::from_long(2));
}


void pcps_acquisition::dump_results(const AcquisitionResult& result)
{
    ensure_dump_grid_allocated();

    d_dump_number++;
    std::string filename = d_dump_filename;
    filename.append("_");
    filename.append(1, d_gnss_synchro->System);
    filename.append("_");
    filename.append(1, d_gnss_synchro->Signal[0]);
    filename.append(1, d_gnss_synchro->Signal[1]);
    filename.append("_ch_");
    filename.append(std::to_string(d_channel));
    filename.append("_");
    filename.append(std::to_string(d_dump_number));
    filename.append("_sat_");
    filename.append(std::to_string(d_gnss_synchro->PRN));
    filename.append(".mat");

    mat_t* matfp = Mat_CreateVer(filename.c_str(), nullptr, MAT_FT_MAT73);
    if (matfp == nullptr)
        {
            std::cout << "Unable to create or open Acquisition dump file\n";
        }
    else
        {
            std::array<size_t, 2> dims_1d{1, 1};
            std::array<size_t, 2> dims_2d{d_effective_fft_size, d_num_doppler_bins_active};

            // Encode candidate k as center + (k - half_span) * step for dump readers.
            // Narrowing describes the candidate count, independently of reference rows.
            const uint32_t dump_candidate_count = d_num_doppler_bins_active - d_num_reference_rows_active;
            const bool dump_narrowed = dump_candidate_count < d_num_doppler_bins;
            const auto dump_half_span = static_cast<int32_t>((dump_candidate_count - 1U) / 2U);
            const int32_t dump_doppler_max = dump_half_span * static_cast<int32_t>(d_doppler_step);
            const auto dump_doppler_step = static_cast<int32_t>(d_doppler_step);

            write_matlab_var<2>("acq_grid", d_grid.memptr(), matfp, dims_2d);
            write_matlab_var<1>("doppler_max", dump_doppler_max, matfp, dims_1d);
            write_matlab_var<1>("doppler_step", dump_doppler_step, matfp, dims_1d);
            write_matlab_var<1>("doppler_center", d_doppler_center, matfp, dims_1d);
            write_matlab_var<1>("doppler_narrowed", static_cast<int32_t>(dump_narrowed ? 1 : 0), matfp, dims_1d);
            // Trailing columns are noise references at center +/- configured doppler_max;
            // readers must exclude them from the linear candidate axis.
            write_matlab_var<1>("doppler_num_candidates", static_cast<int32_t>(dump_candidate_count), matfp, dims_1d);
            write_matlab_var<1>("positive_acq", static_cast<int32_t>(result.positive_acq ? 1 : 0), matfp, dims_1d);
            write_matlab_var<1>("acq_doppler_hz", static_cast<float>(d_gnss_synchro->Acq_doppler_hz), matfp, dims_1d);
            write_matlab_var<1>("acq_delay_samples", static_cast<float>(d_gnss_synchro->Acq_delay_samples), matfp, dims_1d);
            write_matlab_var<1>("test_statistic", result.test_statistics, matfp, dims_1d);
            write_matlab_var<1>("threshold", get_threshold(), matfp, dims_1d);
            write_matlab_var<1>("input_power", d_input_power, matfp, dims_1d);
            write_matlab_var<1>("sample_counter", result.sample_count, matfp, dims_1d);
            write_matlab_var<1>("PRN", d_gnss_synchro->PRN, matfp, dims_1d);
            write_matlab_var<1>("num_dwells", static_cast<int32_t>(d_num_noncoherent_integrations_counter), matfp, dims_1d);

            if (d_acq_parameters.make_2_steps)
                {
                    dims_2d = {d_effective_fft_size, d_num_doppler_bins_step2};

                    const float doppler_step_narrow = d_doppler_center_step_two - static_cast<float>(floor(d_num_doppler_bins_step2 / 2.0)) * d_acq_parameters.doppler_step2;
                    write_matlab_var<2>("acq_grid_narrow", d_narrow_grid.memptr(), matfp, dims_2d);
                    write_matlab_var<1>("doppler_step_narrow", d_acq_parameters.doppler_step2, matfp, dims_1d);
                    write_matlab_var<1>("doppler_grid_narrow_min", doppler_step_narrow, matfp, dims_1d);
                }

            Mat_Close(matfp);
        }
}


void pcps_acquisition::ensure_dump_grid_allocated()
{
    // Resize the dump grid when the active row count changes.
    if ((d_grid.n_rows != d_effective_fft_size) || (d_grid.n_cols != d_num_doppler_bins_active))
        {
            d_grid.zeros(d_effective_fft_size, d_num_doppler_bins_active);
        }

    if (d_acq_parameters.make_2_steps &&
        ((d_narrow_grid.n_rows != d_effective_fft_size) || (d_narrow_grid.n_cols != d_num_doppler_bins_step2)))
        {
            d_narrow_grid.zeros(d_effective_fft_size, d_num_doppler_bins_step2);
        }
}


void pcps_acquisition::copy_magnitude_grid_to_dump_grid()
{
    ensure_dump_grid_allocated();

    const auto bin_count = d_step_two ? d_num_doppler_bins_step2 : d_num_doppler_bins_active;
    auto& grid = d_step_two ? d_narrow_grid : d_grid;

    for (uint32_t doppler_index = 0; doppler_index < bin_count; doppler_index++)
        {
            const auto* magnitude_grid = magnitude_grid_data(doppler_index);
            std::copy(magnitude_grid, magnitude_grid + d_effective_fft_size, grid.colptr(doppler_index));
        }
}


bool pcps_acquisition::should_dump_channel() const
{
    return d_dump && d_channel == d_dump_channel;
}


gr_complex* pcps_acquisition::doppler_wipeoff_data(uint32_t doppler_index)
{
    return d_grid_doppler_wipeoffs.data() + static_cast<size_t>(doppler_index) * d_doppler_wipeoffs_stride;
}


gr_complex* pcps_acquisition::doppler_wipeoff_step_two_data(uint32_t doppler_index)
{
    return d_grid_doppler_wipeoffs_step_two.data() + static_cast<size_t>(doppler_index) * d_doppler_wipeoffs_stride;
}


float* pcps_acquisition::magnitude_grid_data(uint32_t doppler_index)
{
    return d_magnitude_grid.data() + static_cast<size_t>(doppler_index) * d_magnitude_grid_stride;
}


const float* pcps_acquisition::magnitude_grid_data(uint32_t doppler_index) const
{
    return d_magnitude_grid.data() + static_cast<size_t>(doppler_index) * d_magnitude_grid_stride;
}


pcps_acquisition::AcquisitionResult pcps_acquisition::max_to_input_power_statistic(uint32_t num_doppler_bins, uint32_t candidate_count, int32_t doppler_max, int32_t doppler_step)
{
    AcquisitionResult result;
    float grid_maximum = 0.0;
    uint32_t index_doppler = 0U;
    uint32_t tmp_intex_t = 0U;

    // Find the correlation peak and the carrier frequency -- only among the
    // candidate rows (excludes any trailing noise-reference-only rows, e.g. the
    // narrowed-mode reference bin, from ever being selected as the result).
    for (uint32_t i = 0; i < candidate_count; i++)
        {
            const auto* magnitude_grid = magnitude_grid_data(i);
            volk_gnsssdr_32f_index_max_32u(&tmp_intex_t, magnitude_grid, d_effective_fft_size);
            if (magnitude_grid[tmp_intex_t] > grid_maximum)
                {
                    grid_maximum = magnitude_grid[tmp_intex_t];
                    index_doppler = i;
                    result.index_time = tmp_intex_t;
                }
        }

    if (!d_step_two)
        {
            if (d_num_reference_rows_active > 0U)
                {
                    // Use a dedicated noise reference opposite the winning candidate to avoid
                    // its sidelobes. Reference rows follow the candidate rows.
                    uint32_t reference_index = candidate_count;
                    if (d_num_reference_rows_active > 1U)
                        {
                            const int32_t winner_offset = -doppler_max + doppler_step * static_cast<int32_t>(index_doppler);
                            reference_index = (winner_offset >= 0) ? (candidate_count + 1U) : candidate_count;
                        }
                    const auto* magnitude_grid = magnitude_grid_data(reference_index);
                    d_input_power = static_cast<float>(std::accumulate(magnitude_grid, magnitude_grid + d_effective_fft_size, static_cast<float>(0.0)) / d_effective_fft_size / 2.0 / d_num_noncoherent_integrations_counter);
                }
            else
                {
                    // The full-grid wraparound distance satisfies the reference-separation target.
                    const auto index_opp = (index_doppler + num_doppler_bins / 2) % num_doppler_bins;
                    const auto* magnitude_grid = magnitude_grid_data(index_opp);
                    d_input_power = static_cast<float>(std::accumulate(magnitude_grid, magnitude_grid + d_effective_fft_size, static_cast<float>(0.0)) / d_effective_fft_size / 2.0 / d_num_noncoherent_integrations_counter);
                }
            result.doppler = -static_cast<int32_t>(doppler_max) + d_doppler_center + doppler_step * static_cast<int32_t>(index_doppler);
        }
    else
        {
            result.doppler = static_cast<int32_t>(d_doppler_center_step_two + (static_cast<float>(index_doppler) - static_cast<float>(floor(d_num_doppler_bins_step2 / 2.0))) * d_acq_parameters.doppler_step2);
        }

    if (d_input_power < std::numeric_limits<float>::epsilon())
        {
            result.test_statistics = 0;
        }
    else
        {
            result.test_statistics = grid_maximum / d_input_power;
        }

    return result;
}


pcps_acquisition::AcquisitionResult pcps_acquisition::first_vs_second_peak_statistic(uint32_t candidate_count, int32_t doppler_max, int32_t doppler_step)
{
    // Look for correlation peaks in the results
    // Find the highest peak and compare it to the second highest peak
    // The second peak is chosen not closer than 1 chip to the highest peak

    AcquisitionResult result;
    float firstPeak = 0.0;
    uint32_t index_doppler = 0U;
    uint32_t tmp_intex_t = 0U;

    // Find the correlation peak and the carrier frequency -- only among the
    // candidate rows (excludes any trailing noise-reference-only rows, e.g. the
    // narrowed-mode reference bin, from ever being selected as the result).
    for (uint32_t i = 0; i < candidate_count; i++)
        {
            const auto* magnitude_grid = magnitude_grid_data(i);
            volk_gnsssdr_32f_index_max_32u(&tmp_intex_t, magnitude_grid, d_effective_fft_size);
            if (magnitude_grid[tmp_intex_t] > firstPeak)
                {
                    firstPeak = magnitude_grid[tmp_intex_t];
                    index_doppler = i;
                    result.index_time = tmp_intex_t;
                }
        }

    if (!d_step_two)
        {
            result.doppler = -static_cast<int32_t>(doppler_max) + d_doppler_center + doppler_step * static_cast<int32_t>(index_doppler);
        }
    else
        {
            result.doppler = static_cast<int32_t>(d_doppler_center_step_two + (static_cast<float>(index_doppler) - static_cast<float>(floor(d_num_doppler_bins_step2 / 2.0))) * d_acq_parameters.doppler_step2);
        }

    // Find 1 chip wide code phase exclude range around the peak
    int32_t excludeRangeIndex1 = result.index_time - d_samplesPerChip;
    int32_t excludeRangeIndex2 = result.index_time + d_samplesPerChip;

    // Correct code phase exclude range if the range includes array boundaries
    if (excludeRangeIndex1 < 0)
        {
            excludeRangeIndex1 = d_effective_fft_size + excludeRangeIndex1;
        }
    else if (excludeRangeIndex2 >= static_cast<int32_t>(d_effective_fft_size))
        {
            excludeRangeIndex2 = excludeRangeIndex2 - d_effective_fft_size;
        }

    int32_t idx = excludeRangeIndex1;
    const auto* magnitude_grid = magnitude_grid_data(index_doppler);
    std::copy(magnitude_grid, magnitude_grid + d_effective_fft_size, d_tmp_buffer.data());
    do
        {
            d_tmp_buffer[idx] = 0.0;
            idx++;
            if (idx == static_cast<int32_t>(d_effective_fft_size))
                {
                    idx = 0;
                }
        }
    while (idx != excludeRangeIndex2);

    // Find the second highest correlation peak in the same freq. bin ---
    volk_gnsssdr_32f_index_max_32u(&tmp_intex_t, d_tmp_buffer.data(), d_effective_fft_size);
    const float secondPeak = d_tmp_buffer[tmp_intex_t];

    // Compute the test statistics and compare to the threshold
    result.test_statistics = firstPeak / secondPeak;

    return result;
}


void pcps_acquisition::doppler_grid(const gr_complex* in)
{
#if CUDA_GPU_ACCEL
    if (d_cuda_engine)
        {
            if (doppler_grid_cuda(in))
                {
                    ++d_cuda_grid_count;
                    return;
                }
            LOG(WARNING) << "CUDA acquisition failed in channel " << d_channel << " (" << d_cuda_engine->last_error()
                         << "). Falling back to the CPU implementation.";
            d_cuda_engine.reset();
        }
#endif
    doppler_grid_cpu(in);
}


void pcps_acquisition::doppler_grid_cpu(const gr_complex* in)
{
    const auto bin_count = d_step_two ? d_num_doppler_bins_step2 : d_num_doppler_bins_active;
    const auto* grid_doppler_wipeoffs = d_step_two ? d_grid_doppler_wipeoffs_step_two.data() : d_grid_doppler_wipeoffs.data();

    for (uint32_t doppler_index = 0; doppler_index < bin_count; doppler_index++)
        {
            auto* magnitude_grid = magnitude_grid_data(doppler_index);
            const auto* doppler_wipeoff = grid_doppler_wipeoffs + static_cast<size_t>(doppler_index) * d_doppler_wipeoffs_stride;

            // Remove Doppler
            volk_32fc_x2_multiply_32fc(d_fft_if->get_inbuf(), in, doppler_wipeoff, d_fft_size);

            // Perform the FFT-based convolution  (parallel time search)
            // Compute the FFT of the carrier wiped--off incoming signal
            d_fft_if->execute();

            // Multiply carrier wiped--off, Fourier transformed incoming signal with the local FFT'd code reference
            volk_32fc_x2_multiply_32fc(d_ifft->get_inbuf(), d_fft_if->get_outbuf(), d_fft_codes.data(), d_fft_size);

            // Compute the inverse FFT
            d_ifft->execute();

            // Compute squared magnitude (and accumulate in case of non-coherent integration)
            const size_t offset = (d_acq_parameters.bit_transition_flag ? d_effective_fft_size : 0);
            if (d_num_noncoherent_integrations_counter == 1)
                {
                    volk_32fc_magnitude_squared_32f(magnitude_grid, d_ifft->get_outbuf() + offset, d_effective_fft_size);
                }
            else
                {
                    volk_32fc_magnitude_squared_32f(d_tmp_buffer.data(), d_ifft->get_outbuf() + offset, d_effective_fft_size);
                    volk_32f_x2_add_32f(magnitude_grid, magnitude_grid, d_tmp_buffer.data(), d_effective_fft_size);
                }
        }
}


pcps_acquisition::AcquisitionResult pcps_acquisition::compute_statistics()
{
    const auto bin_count = d_step_two ? d_num_doppler_bins_step2 : d_num_doppler_bins_active;
    // Reference rows contribute to statistics but cannot win acquisition.
    const auto candidate_count = d_step_two ? bin_count : (bin_count - d_num_reference_rows_active);
    // Use the centered grid's half-span to decode candidate indices into Doppler.
    const auto half_span = static_cast<int32_t>((candidate_count - 1U) / 2U);
    const auto doppler_step = d_step_two ? d_acq_parameters.doppler_step2 : d_doppler_step;
    const auto doppler_max = d_step_two ? static_cast<int32_t>(d_doppler_center_step_two - (static_cast<float>(bin_count) / 2.0) * doppler_step) : half_span * static_cast<int32_t>(d_doppler_step);

    if (d_use_CFAR_algorithm_flag)
        {
            return max_to_input_power_statistic(bin_count, candidate_count, doppler_max, doppler_step);
        }
    else
        {
            return first_vs_second_peak_statistic(candidate_count, doppler_max, doppler_step);
        }
}


void pcps_acquisition::update_synchro(const AcquisitionResult& result)
{
    d_gnss_synchro->Acq_delay_samples = static_cast<double>(std::fmod(static_cast<float>(result.index_time), d_acq_parameters.samples_per_code));
    d_gnss_synchro->Acq_doppler_hz = static_cast<double>(result.doppler);

    if (d_acq_parameters.use_automatic_resampler)
        {
            // take into account the acquisition resampler ratio
            d_gnss_synchro->Acq_delay_samples = (d_gnss_synchro->Acq_delay_samples * d_acq_parameters.resampler_ratio) - static_cast<double>(d_resampler_latency_samples);
            d_gnss_synchro->Acq_samplestamp_samples = rint(static_cast<double>(result.sample_count) * d_acq_parameters.resampler_ratio);
            d_gnss_synchro->fs = d_acq_parameters.resampled_fs;
        }
    else
        {
            d_gnss_synchro->Acq_samplestamp_samples = result.sample_count;
            d_gnss_synchro->fs = d_acq_parameters.fs_in;
        }

    if (d_step_two)
        {
            d_gnss_synchro->Acq_doppler_step = d_acq_parameters.doppler_step2;
        }
}


void pcps_acquisition::handle_threshold_reached(AcquisitionResult& result)
{
    d_state = 0;

    if (d_acq_parameters.make_2_steps)
        {
            if (d_step_two)
                {
                    result.positive_acq = true;
                    refine_doppler(result);
                    send_positive_acquisition(result);
                    d_active = false;
                    release_data_buffer();  // the channel goes to tracking
                }
            else
                {
                    d_doppler_center_step_two = static_cast<float>(result.doppler);
                    update_grid_doppler_wipeoffs_step2();
                    d_num_noncoherent_integrations_counter = 0;
                }

            d_step_two = !d_step_two;
        }
    else
        {
            result.positive_acq = true;
            refine_doppler(result);
            send_positive_acquisition(result);
            d_active = false;
            release_data_buffer();  // the channel goes to tracking
        }
}


void pcps_acquisition::refine_doppler(AcquisitionResult& result)
{
    // The search window is not aligned with the code epoch, so a secondary-code or data
    // sign transition at the epoch inside it (60 % of the windows for the GPS L5 I5 NH10
    // code) splits the correlation peak away from the true Doppler, up to +-0.74/T for a
    // transition at mid window. The code phase is still right, and each side of the epoch
    // is free of transitions: correlate both sides with the aligned replica, combine them
    // under both sign hypotheses, and add the dwells non-coherently.
    if (!d_refine_doppler)
        {
            return;
        }
    const uint32_t n = d_samples_to_consume;
    const uint32_t k = result.index_time % n;  // code epoch inside the window
    const uint32_t num_dwells = std::min(d_num_noncoherent_integrations_counter, std::max(1U, d_acq_parameters.max_dwells));

    // despread each dwell in place: input[i] * conj(code[(i - k) mod n])
    for (uint32_t dwell = 0; dwell < num_dwells; dwell++)
        {
            auto* window = d_refine_dwells.data() + static_cast<size_t>(dwell) * n;
            volk_32fc_x2_multiply_conjugate_32fc(window, window, d_local_code.data() + (n - k), k);
            volk_32fc_x2_multiply_conjugate_32fc(window + k, window + k, d_local_code.data(), n - k);
        }

    // candidates: half the grid step (at most 1/(4T)), over the main lobe (+-1/T) around the grid peak
    const auto fs = static_cast<float>(d_acq_parameters.use_automatic_resampler ? d_acq_parameters.resampled_fs : d_acq_parameters.fs_in);
    const float inv_t_hz = fs / static_cast<float>(n);
    const float step_hz = std::min((d_step_two ? d_acq_parameters.doppler_step2 : static_cast<float>(d_doppler_step)) / 2.0F, inv_t_hz / 4.0F);
    const auto half_span = static_cast<int32_t>(std::ceil(inv_t_hz / step_hz));
    auto best_doppler = static_cast<float>(result.doppler);
    float best_power = -1.0F;
    for (int32_t i = -half_span; i <= half_span; i++)
        {
            const float doppler = static_cast<float>(result.doppler) + static_cast<float>(i) * step_hz;
            update_local_carrier(own::span<gr_complex>(d_refine_wipeoff.data(), n), static_cast<float>(d_doppler_bias) + doppler);
            float power = 0.0F;
            for (uint32_t dwell = 0; dwell < num_dwells; dwell++)
                {
                    const auto* window = d_refine_dwells.data() + static_cast<size_t>(dwell) * n;
                    gr_complex before{};
                    gr_complex after{};
                    volk_32fc_x2_dot_prod_32fc(&before, window, d_refine_wipeoff.data(), k);
                    volk_32fc_x2_dot_prod_32fc(&after, window + k, d_refine_wipeoff.data() + k, n - k);
                    power += std::max(std::norm(after + before), std::norm(after - before));
                }
            if (power > best_power)
                {
                    best_power = power;
                    best_doppler = doppler;
                }
        }

    if (std::fabs(best_doppler - static_cast<float>(result.doppler)) > static_cast<float>(d_doppler_step))
        {
            LOG(INFO) << "Acquisition Doppler refined from " << result.doppler << " Hz to " << best_doppler
                      << " Hz in channel " << d_channel << " for satellite " << d_gnss_synchro->System << " " << d_gnss_synchro->PRN
                      << " (sign transition at the code epoch, sample " << k << " of " << n << ", " << num_dwells << " dwell(s))";
        }
    result.doppler = static_cast<int32_t>(std::lround(best_doppler));
    d_gnss_synchro->Acq_doppler_hz = static_cast<double>(best_doppler);
}


void pcps_acquisition::handle_integration_done(const AcquisitionResult& result)
{
    // Keep the window buffer: the channel usually searches the next satellite at once
    if (d_state != 0)
        {
            send_negative_acquisition(result);
        }

    d_active = false;
    d_state = 0;
    d_step_two = false;
}


void pcps_acquisition::acquisition_core(uint64_t sample_count)
{
    gr::thread::scoped_lock lk(d_setlock);
    const bool is_buffering = d_data_buffer_size != 0;

    do
        {
            if (is_buffering)
                {
                    const auto offset = dwell_offset(d_samples_to_consume, d_dwell_residual_samples, d_num_noncoherent_integrations_counter);
                    // Wait until general_work() has buffered this dwell
                    while (d_active && offset + d_samples_to_consume > d_buffer_sample_count)
                        {
                            worker_cv.wait(lk);
                        }
                    // Handle termination request. Drop the search, so that the next
                    // activation starts a new one instead of resuming this one.
                    if (!d_active)
                        {
                            d_state = 0;
                            d_worker_active = false;
                            return;
                        }
                    std::copy(d_data_buffer.data() + offset,
                        d_data_buffer.data() + offset + d_samples_to_consume,
                        d_input_signal.data());
                }
            d_num_noncoherent_integrations_counter++;

            DLOG(INFO) << "Channel: " << d_channel
                       << " , doing acquisition of satellite: " << d_gnss_synchro->System << " " << d_gnss_synchro->PRN
                       << " , sample stamp: " << sample_count
                       << ", threshold: " << get_threshold()
                       << ", doppler_max: " << d_doppler_max
                       << ", doppler_step: " << d_doppler_step
                       << ", use_CFAR_algorithm_flag: " << (d_use_CFAR_algorithm_flag ? "true" : "false");

            lk.unlock();

            // Doppler frequency grid loop, only access variables that doesn't need a lock
            doppler_grid(d_input_signal.data());
            if (d_refine_doppler && d_num_noncoherent_integrations_counter <= std::max(1U, d_acq_parameters.max_dwells))
                {
                    // keep this dwell for refine_doppler()
                    std::copy_n(d_input_signal.data(), d_samples_to_consume,
                        d_refine_dwells.data() + static_cast<size_t>(d_num_noncoherent_integrations_counter - 1) * d_samples_to_consume);
                }
            if (should_dump_channel())
                {
                    copy_magnitude_grid_to_dump_grid();
                }
            auto result = compute_statistics();
            result.sample_count = sample_count;

            lk.lock();

            // Handle termination request (see above)
            if (!d_active)
                {
                    d_state = 0;
                    d_worker_active = false;
                    return;
                }

            update_synchro(result);

            if (!d_acq_parameters.bit_transition_flag)
                {
                    if (d_acq_parameters.full_grid_search)
                        {
                            // Accumulate all dwells before thresholding so a later, stronger peak can win.
                            if (d_num_noncoherent_integrations_counter == d_acq_parameters.max_dwells)
                                {
                                    if (result.test_statistics > get_threshold())
                                        {
                                            handle_threshold_reached(result);
                                        }
                                    else
                                        {
                                            handle_integration_done(result);
                                        }
                                }
                            else
                                {
                                    if (d_acq_parameters.blocking)
                                        {
                                            d_buffer_sample_count = 0;
                                            d_state = 1;
                                        }
                                }
                        }
                    else
                        {
                            if (result.test_statistics > get_threshold())
                                {
                                    handle_threshold_reached(result);
                                }
                            else
                                {
                                    if (d_acq_parameters.blocking)
                                        {
                                            d_buffer_sample_count = 0;
                                            d_state = 1;
                                        }
                                }

                            if (d_num_noncoherent_integrations_counter == d_acq_parameters.max_dwells)
                                {
                                    handle_integration_done(result);
                                }
                        }
                }
            else
                {
                    if (result.test_statistics > get_threshold())
                        {
                            handle_threshold_reached(result);
                        }
                    else
                        {
                            handle_integration_done(result);
                        }
                }

            if ((d_num_noncoherent_integrations_counter == d_acq_parameters.max_dwells) || (result.positive_acq) || (d_acq_parameters.bit_transition_flag))
                {
                    // Record results to file if required
                    if (should_dump_channel())
                        {
                            pcps_acquisition::dump_results(result);
                        }
                    break;
                }
        }
    while (d_state && !d_acq_parameters.blocking && d_num_noncoherent_integrations_counter < d_acq_parameters.max_dwells);
    d_worker_active = false;
}


void pcps_acquisition::acquisition_worker(uint64_t sample_count)
{
    acquisition_core(sample_count);
    if (d_det.enabled())
        {
            // GNSS-SDR.deterministic=true: release the progress here, once the
            // result is out. The stream is held back until then, so if
            // general_work() has already consumed all the samples up to the
            // horizon, it does not run again to do it.
            dispatch_deterministic_events();
            gr::thread::scoped_lock lock(d_setlock);
            d_det.publish(d_sample_count, d_active, d_channel);
        }
}


bool pcps_acquisition::align_to_deterministic_start(int available_items)
{
    // The window starts at the oldest item of the input buffer
    int n_consume = 0;
    const int new_items = std::max(available_items - static_cast<int>(history() - 1), 0);
    if (d_det.ready_to_start(d_sample_count, history() - 1, 1, new_items, n_consume, d_channel))
        {
            return false;
        }
    d_sample_count += static_cast<uint64_t>(n_consume);
    consume_each(n_consume);
    // The search starts at a later call, with its first sample in front
    return true;
}


void pcps_acquisition::dispatch_deterministic_events()
{
    // A repeated search restarts this block, which takes the lock
    d_det.dispatch(d_channel, [this](int event) { this->message_port_pub(pmt::mp("events"), pmt::from_long(event)); });
}


float pcps_acquisition::get_threshold() const
{
    return d_step_two ? d_threshold_step_two : d_threshold_active;
}


bool pcps_acquisition::needs_extra_reference_row(uint32_t candidate_bins) const
{
    if (candidate_bins < d_num_doppler_bins)
        {
            // Narrowed grids always retain reference rows, including in peak-ratio mode.
            return true;
        }
    // Full grids need extra references only for CFAR with insufficient wraparound separation.
    return d_use_CFAR_algorithm_flag && (opposite_reference_separation_hz(candidate_bins, d_doppler_step) < d_min_reference_separation_hz);
}


void pcps_acquisition::set_doppler_center(int32_t doppler_center)
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
    if (doppler_center != d_doppler_center)
        {
            DLOG(INFO) << " Doppler assistance for Channel: " << d_channel << " => Doppler: " << doppler_center << "[Hz]";
            d_doppler_center = doppler_center;
            update_grid_doppler_wipeoffs();
        }
}


void pcps_acquisition::set_doppler_num_bins(uint32_t num_doppler_bins)
{
    gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
    // Zero restores the full grid; positive counts request explicit search widths.
    uint32_t candidate_bins = (num_doppler_bins == 0U) ? d_num_doppler_bins : num_doppler_bins;
    candidate_bins = std::min(candidate_bins, d_num_doppler_bins);
    // One reference for a single candidate, otherwise a pair on opposite sides.
    const uint32_t num_reference_rows = needs_extra_reference_row(candidate_bins) ? (candidate_bins > 1U ? 2U : 1U) : 0U;
    const uint32_t num_doppler_bins_active = candidate_bins + num_reference_rows;
    if (num_reference_rows != d_num_reference_rows_active || num_doppler_bins_active != d_num_doppler_bins_active)
        {
            d_num_reference_rows_active = num_reference_rows;
            d_num_doppler_bins_active = num_doppler_bins_active;
            // Recalibrate PFA for candidate bins only, excluding noise references.
            d_threshold_active = d_acq_parameters.pfa > 0.0 ? compute_threshold(d_acq_parameters.pfa, d_effective_fft_size, candidate_bins, d_acq_parameters.bit_transition_flag ? 1 : d_acq_parameters.max_dwells) : d_acq_parameters.threshold;
            update_grid_doppler_wipeoffs();
            DLOG(INFO) << " Doppler bin count for Channel: " << d_channel << " => active Doppler bins: " << d_num_doppler_bins_active << ", Doppler center: " << d_doppler_center;
        }
}


void pcps_acquisition::wait_if_active()
{
    gr::thread::scoped_lock lk(d_wait_mutex);
    std::unique_ptr<gr::thread::thread> worker;

    {
        gr::thread::scoped_lock lk(d_setlock);
        worker = std::move(d_worker);
        d_worker = nullptr;
    }

    if (worker != nullptr)
        {
            if (worker->joinable())
                {
                    worker->join();
                }
        }
}


int pcps_acquisition::general_work(int noutput_items,
    gr_vector_int& ninput_items,
    gr_vector_const_void_star& input_items,
    gr_vector_void_star& output_items)
{
    const int produced = process_input(noutput_items, ninput_items, input_items, output_items);
    if (d_det.enabled())
        {
            dispatch_deterministic_events();
            gr::thread::scoped_lock lock(d_setlock);
            d_det.publish(d_sample_count, d_active, d_channel);
        }
    return produced;
}


int pcps_acquisition::process_input(int noutput_items __attribute__((unused)),
    gr_vector_int& ninput_items,
    gr_vector_const_void_star& input_items,
    gr_vector_void_star& output_items)
{
    /*
     * By J.Arribas, L.Esteve and M.Molina
     * Acquisition strategy (Kay Borre book + CFAR threshold):
     * 1. Compute the input signal power estimation
     * 2. Doppler serial search loop
     * 3. Perform the FFT-based circular convolution (parallel time search)
     * 4. Record the maximum peak and the associated synchronization parameters
     * 5. Compute the test statistics and compare to the threshold
     * 6. Declare positive or negative acquisition using a message port
     */
    gr::thread::scoped_lock lk(d_setlock);
    if (!d_active || d_worker_active)
        {
            // we can consume samples while performing a non-coherent integration as all required data is already buffered
            if (!d_acq_parameters.blocking_on_standby)
                {
                    // Consume all new samples in one call. GNU Radio keeps the last
                    // history() - 1 of them, so the next search can start from them.
                    const auto n_consume = std::max(ninput_items[0] - static_cast<int>(history() - 1), 0);
                    d_sample_count += static_cast<uint64_t>(n_consume);
                    consume_each(n_consume);
                }
            return 0;
        }

    if (d_det.enabled() && d_state == 0 && align_to_deterministic_start(ninput_items[0]))
        {
            return 0;
        }

    // New non-coherent integration started
    if (d_state == 0)
        {
            // Restart acquisition variables
            d_gnss_synchro->Acq_delay_samples = 0.0;
            d_gnss_synchro->Acq_doppler_hz = 0.0;
            d_gnss_synchro->Acq_samplestamp_samples = 0ULL;
            d_gnss_synchro->Acq_doppler_step = 0U;
            d_state = 1;
            d_buffer_sample_count = 0U;
            d_dwell_residual_accum = 0.0;
            d_pending_skip_samples = 0U;
            d_num_noncoherent_integrations_counter = 0U;
            // Allocate the window buffer at the first search after activation. It is
            // kept until the channel leaves acquisition (see release_data_buffer()).
            d_data_buffer.resize(d_data_buffer_size);
        }
    // Sample stamp of the end of the window being searched. Tracking aligns the code
    // phase found in any of its dwells to this stamp.
    uint64_t window_stamp = d_sample_count;
    if (d_state == 1 && d_pending_skip_samples > 0U)
        {
            // Discard (do not buffer) samples to keep consumption
            // aligned with the true dwell boundary; see below.
            const auto skip_now = std::min(d_pending_skip_samples, static_cast<uint32_t>(ninput_items[0]));
            d_sample_count += static_cast<uint64_t>(skip_now);
            consume_each(skip_now);
            d_pending_skip_samples -= skip_now;
        }
    // Initial buffering
    else if (d_state == 1)
        {
            // Check if we are buffering the whole window
            const bool is_buffering = d_data_buffer_size != 0;
            // Expected number of samples to copy
            const auto buffer_size = is_buffering ? d_data_buffer_size : d_samples_to_consume;
            // offset of first valid sample in input buffer
            const uint32_t input_offset = history() - 1 <= d_sample_count ? 0 : history() - 1 - d_sample_count;
            // Samples in buffer
            const uint32_t in_buffer = ninput_items[0] - input_offset;
            // New samples in buffer
            const uint32_t new_samples = ninput_items[0] - history() + 1;
            // Clip to remaining space in a buffer
            const auto fit_in_buffer = (in_buffer + d_buffer_sample_count) <= buffer_size;
            const uint32_t samples_to_copy = fit_in_buffer ? in_buffer : buffer_size - d_buffer_sample_count;
            // copy destination
            gr_complex* buffer_ptr = is_buffering ? d_data_buffer.data() : d_input_signal.data();

            if (d_cshort)
                {
                    const auto* in = reinterpret_cast<const lv_16sc_t*>(input_items[0]);  // Get the input samples pointer
                    volk_gnsssdr_16ic_convert_32fc(buffer_ptr + d_buffer_sample_count, in + input_offset, samples_to_copy);
                }
            else
                {
                    const auto* in = reinterpret_cast<const gr_complex*>(input_items[0]);  // Get the input samples pointer
                    std::copy(in + input_offset, in + input_offset + samples_to_copy, buffer_ptr + d_buffer_sample_count);
                }

            d_buffer_sample_count += samples_to_copy;
            // The window starts at the oldest valid sample in the input buffer: stream
            // index 0 until history() - 1 samples have been consumed. Stamp the end of
            // its last dwell, or of its first one while it starts at index 0, so that the
            // stamp is a dwell boundary and never ahead of the consumed samples.
            const uint64_t window_start = d_sample_count + input_offset - (history() - 1);
            window_stamp = window_start + (input_offset ? d_samples_to_consume : buffer_size);
            d_det.begin_window(window_start);
            // Consume the dwell that completes the window (all new samples while the
            // history is not full yet); later samples are consumed while the worker runs.
            auto n_consume = input_offset ? new_samples : d_samples_to_consume;
            d_sample_count += static_cast<uint64_t>(n_consume);
            consume_each(n_consume);

            if (d_buffer_sample_count >= d_samples_to_consume)  // just enough to start processing
                {
                    d_state = 3;
                    if (!is_buffering)
                        {
                            // d_samples_to_consume samples are always short of a true
                            // dwell by d_dwell_residual_samples; once that drift
                            // reaches a full sample, skip one extra so it never
                            // accumulates across dwells (DDA/Bresenham). Buffered
                            // windows apply the same rule through dwell_offset().
                            d_dwell_residual_accum += d_dwell_residual_samples;
                            if (d_dwell_residual_accum >= 1.0)
                                {
                                    d_pending_skip_samples += 1U;
                                    d_dwell_residual_accum -= 1.0;
                                }
                        }
                }
        }
    // Background buffering
    if (d_state == 2)
        {
            // Expected number of samples to copy
            const auto buffer_size = d_data_buffer_size;
            // offset of first valid sample in input buffer
            const uint32_t input_offset = history() - 1;
            // Samples in buffer
            const uint32_t in_buffer = ninput_items[0] - input_offset;
            // Clip to remaining space in a buffer
            const auto fit_in_buffer = (in_buffer + d_buffer_sample_count) <= buffer_size;
            const uint32_t samples_to_copy = fit_in_buffer ? in_buffer : buffer_size - d_buffer_sample_count;
            // copy destination
            gr_complex* buffer_ptr = d_data_buffer.data();

            if (d_cshort)
                {
                    const auto* in = reinterpret_cast<const lv_16sc_t*>(input_items[0]);  // Get the input samples pointer
                    volk_gnsssdr_16ic_convert_32fc(buffer_ptr + d_buffer_sample_count, in + input_offset, samples_to_copy);
                }
            else
                {
                    const auto* in = reinterpret_cast<const gr_complex*>(input_items[0]);  // Get the input samples pointer
                    std::copy(in + input_offset, in + input_offset + samples_to_copy, buffer_ptr + d_buffer_sample_count);
                }

            d_buffer_sample_count += samples_to_copy;
            // Consume what was copied
            auto n_consume = samples_to_copy;
            d_sample_count += static_cast<uint64_t>(n_consume);
            consume_each(n_consume);
            if (d_buffer_sample_count == d_data_buffer_size)  // finished buffering
                {
                    d_worker_active = true;
                }
            worker_cv.notify_one();
        }
    // Actual acquisition_core call
    if (d_state == 3)
        {
            if (d_acq_parameters.blocking)
                {
                    lk.unlock();
                    acquisition_core(window_stamp);
                }
            else
                {
                    lk.unlock();
                    wait_if_active();
                    lk.lock();
                    // set_active(false) may have dropped this search while we waited
                    if (d_active && d_state == 3)
                        {
                            d_worker = std::make_unique<gr::thread::thread>(&pcps_acquisition::acquisition_worker, this, window_stamp);
                            if (d_buffer_sample_count >= d_data_buffer_size)
                                {
                                    d_worker_active = true;
                                }
                            else
                                {
                                    d_state = 2;
                                }
                        }
                    else
                        {
                            d_state = 0;
                        }
                }
        }

    // Send outputs to the monitor
    if (d_acq_parameters.enable_monitor_output && !d_monitor_queue.empty())
        {
            auto** out = reinterpret_cast<Gnss_Synchro**>(&output_items[0]);
            const int num_gnss_synchro_objects = d_monitor_queue.size();
            for (int i = 0; i < num_gnss_synchro_objects; ++i)
                {
                    Gnss_Synchro current_synchro_data = d_monitor_queue.front();
                    d_monitor_queue.pop();
                    *out[i] = std::move(current_synchro_data);
                }
            return num_gnss_synchro_objects;
        }

    return 0;
}
