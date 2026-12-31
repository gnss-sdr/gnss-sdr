/*!
 * \file pcps_acquisition.h
 * \brief This class implements a Parallel Code Phase Search Acquisition
 *
 *  Acquisition strategy (Kay Borre book + CFAR threshold).
 *  <ol>
 *  <li> Compute the input signal power estimation
 *  <li> Doppler serial search loop
 *  <li> Perform the FFT-based circular convolution (parallel time search)
 *  <li> Record the maximum peak and the associated synchronization parameters
 *  <li> Compute the test statistics and compare to the threshold
 *  <li> Declare positive or negative acquisition using a message queue
 *  </ol>
 *
 * Kay Borre book: K.Borre, D.M.Akos, N.Bertelsen, P.Rinder, and S.H.Jensen,
 * "A Software-Defined GPS and Galileo Receiver. A Single-Frequency
 * Approach", Birkhauser, 2007. pp 81-84
 *
 * \authors <ul>
 *          <li> Javier Arribas, 2011. jarribas(at)cttc.es
 *          <li> Luis Esteve, 2012. luis(at)epsilon-formacion.com
 *          <li> Marc Molina, 2013. marc.molina.pena@gmail.com
 *          <li> Cillian O'Driscoll, 2017. cillian(at)ieee.org
 *          <li> Antonio Ramos, 2017. antonio.ramos@cttc.es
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

#ifndef GNSS_SDR_PCPS_ACQUISITION_H
#define GNSS_SDR_PCPS_ACQUISITION_H

#include "acquisition_impl_interface.h"
#if ARMA_NO_BOUND_CHECKING
#define ARMA_NO_DEBUG 1
#endif

#include "acq_conf.h"
#include "channel_fsm.h"
#include "deterministic_acquisition.h"
#include "gnss_sdr_fft.h"
#if CUDA_GPU_ACCEL
#include "cuda_pcps_engine.h"
#endif
#include <armadillo>
#include <gnuradio/block.h>
#include <gnuradio/gr_complex.h>              // for gr_complex
#include <gnuradio/thread/thread.h>           // for scoped_lock
#include <gnuradio/types.h>                   // for gr_vector_const_void_star
#include <volk/volk_complex.h>                // for lv_16sc_t
#include <volk_gnsssdr/volk_gnsssdr_alloc.h>  // for volk_gnsssdr::vector
#include <complex>
#include <cstdint>
#include <memory>
#include <queue>
#include <string>
#include <utility>


#if HAS_STD_SPAN
#include <span>
namespace own = std;
#else
#include <gsl-lite/gsl-lite.hpp>
namespace own = gsl_lite;
#endif

/** \addtogroup Acquisition
 * Classes for GNSS signal acquisition
 * \{ */
/** \addtogroup Acq_gnuradio_blocks acquisition_gr_blocks
 * GNU Radio processing blocks for GNSS signal acquisition
 * \{ */


class Gnss_Synchro;
class pcps_acquisition;

using pcps_acquisition_sptr = gnss_shared_ptr<pcps_acquisition>;

pcps_acquisition_sptr pcps_make_acquisition(const Acq_Conf& conf_);

/*!
 * \brief This class implements a Parallel Code Phase Search Acquisition.
 *
 * Check \ref Navitec2012 "An Open Source Galileo E1 Software Receiver",
 * Algorithm 1, for a pseudocode description of this implementation.
 */
class pcps_acquisition : public acquisition_impl_interface
{
public:
    bool stop() override;

    /*!
     * \brief Set acquisition/tracking common Gnss_Synchro object pointer
     * to exchange synchronization data between acquisition and tracking blocks.
     * \param p_gnss_synchro Satellite information shared by the processing blocks.
     */
    inline void set_gnss_synchro(Gnss_Synchro* p_gnss_synchro) override
    {
        gr::thread::scoped_lock lock(d_setlock);  // require mutex with work function called by the scheduler
        d_gnss_synchro = p_gnss_synchro;
    }

    /*!
     * \brief Sets local code for PCPS acquisition algorithm.
     * \param code - Pointer to the PRN code.
     */
    void set_local_code(std::complex<float>* code) override;

    void set_resampler_latency(uint32_t latency_samples);

    /*!
     * \brief Returns the maximum peak of grid search.
     */
    inline uint32_t mag() const override
    {
        return 0;  // Not implemented
    }

    /*!
     * \brief Starts acquisition algorithm, turning from standby mode to
     * active mode
     * \param active - bool that activates/deactivates the block.
     */
    void set_active(bool active) override;

    /*!
     * \brief Set acquisition channel unique ID
     * \param channel - receiver channel.
     */
    inline void set_channel(uint32_t channel) override
    {
        d_channel = channel;
    }

    /*!
     * \brief Set channel fsm associated to this acquisition instance
     */
    inline void set_channel_fsm(std::weak_ptr<ChannelFsm> channel_fsm) override
    {
        d_channel_fsm = std::move(channel_fsm);
    }

    /*!
     * \brief Set Doppler center frequency for the grid search. It will refresh the Doppler grid.
     * \param doppler_center - Frequency center of the search grid [Hz].
     */
    void set_doppler_center(int32_t doppler_center) override;

    /*!
     * \brief Sets how many Doppler bins to search, centered on set_doppler_center().
     * Refreshes the Doppler grid and updates the detection threshold when the
     * bin count changes, supporting both unassisted and assisted searches.
     * \param num_doppler_bins - candidate bin count, capped at the full grid size.
     * Use 0 for the full range defined by doppler_max and doppler_step, 1 for
     * a known Doppler, or larger counts for partial uncertainty.
     */
    void set_doppler_num_bins(uint32_t num_doppler_bins) override;

    //! Whether the CUDA engine is available. Inspect only while acquisition is stopped.
    inline bool cuda_ready() const
    {
#if CUDA_GPU_ACCEL
        return d_cuda_engine != nullptr;
#else
        return false;
#endif
    }

    //! Completed CUDA grids over the block's lifetime, excluding warm-up.
    //! Inspect only while acquisition is stopped.
    inline uint64_t cuda_grid_count() const
    {
#if CUDA_GPU_ACCEL
        return d_cuda_grid_count;
#else
        return 0;
#endif
    }

    /*!
     * \brief Parallel Code Phase Search Acquisition signal processing.
     */
    int general_work(int noutput_items, gr_vector_int& ninput_items,
        gr_vector_const_void_star& input_items,
        gr_vector_void_star& output_items) override;

private:
    friend pcps_acquisition_sptr pcps_make_acquisition(const Acq_Conf& conf_);
    explicit pcps_acquisition(const Acq_Conf& conf_);

    struct AcquisitionResult
    {
        int32_t doppler{0};
        uint32_t index_time{0};
        uint64_t sample_count{0};
        float test_statistics{0};
        bool positive_acq{false};
    };

    // Narrowed grids always need reference rows; full grids need them only
    // for CFAR when wraparound separation is insufficient.
    // Call after construction: d_use_CFAR_algorithm_flag is initialized later.
    bool needs_extra_reference_row(uint32_t candidate_bins) const;

    void update_local_carrier(own::span<gr_complex> carrier_vector, float freq) const;
    void update_grid_doppler_wipeoffs();
    void update_grid_doppler_wipeoffs_step2();
    void doppler_grid(const gr_complex* in);
    void doppler_grid_cpu(const gr_complex* in);
#if CUDA_GPU_ACCEL
    void init_cuda_engine();
    void cuda_upload_wipeoffs(CudaPcpsEngine::GridId grid);
    bool doppler_grid_cuda(const gr_complex* in);
#endif
    AcquisitionResult compute_statistics();
    void update_synchro(const AcquisitionResult& result);
    void handle_threshold_reached(AcquisitionResult& result);
    void refine_doppler(AcquisitionResult& result);
    void handle_integration_done(const AcquisitionResult& result);
    void acquisition_core(uint64_t sample_count);
    void acquisition_worker(uint64_t sample_count);
    int process_input(int noutput_items, gr_vector_int& ninput_items,
        gr_vector_const_void_star& input_items, gr_vector_void_star& output_items);
    // GNSS-SDR.deterministic=true: start a search exactly at its stamped sample
    bool align_to_deterministic_start(int available_items);
    void dispatch_deterministic_events();
    void log_acquisition(const AcquisitionResult& result) const;
    void send_negative_acquisition(const AcquisitionResult& result);
    void send_positive_acquisition(const AcquisitionResult& result);
    void dump_results(const AcquisitionResult& result);
    void ensure_dump_grid_allocated();
    void copy_magnitude_grid_to_dump_grid();
    bool should_dump_channel() const;
    std::complex<float>* doppler_wipeoff_data(uint32_t doppler_index);
    std::complex<float>* doppler_wipeoff_step_two_data(uint32_t doppler_index);
    float* magnitude_grid_data(uint32_t doppler_index);
    const float* magnitude_grid_data(uint32_t doppler_index) const;
    bool is_fdma();
    float get_threshold() const;
    // candidate_count excludes trailing noise-reference rows.
    // CFAR also takes the total computed row count for reference lookup.
    AcquisitionResult first_vs_second_peak_statistic(uint32_t candidate_count, int32_t doppler_max, int32_t doppler_step);
    AcquisitionResult max_to_input_power_statistic(uint32_t num_doppler_bins, uint32_t candidate_count, int32_t doppler_max, int32_t doppler_step);
    void wait_if_active();
    // Frees the window buffer. Call with d_setlock held.
    void release_data_buffer();

    const Acq_Conf d_acq_parameters;
    const std::string d_dump_filename;
    const float d_doppler_max;
    const uint32_t d_samplesPerChip;
    const uint32_t d_doppler_step;
    const uint32_t d_samples_to_consume;
    // Exact (true) dwell length minus d_samples_to_consume, in [0, 1) samples.
    const double d_dwell_residual_samples;
    const uint32_t d_fft_size;
    const uint32_t d_effective_fft_size;
    const uint32_t d_magnitude_grid_stride;
    const uint32_t d_doppler_wipeoffs_stride;
    const uint32_t d_num_doppler_bins;
    const uint32_t d_num_doppler_bins_step2;
    const uint32_t d_dump_channel;
    // CFAR reference separation target (Hz): (sidelobes + 0.5) / integration time.
    // Selects extra reference rows; never extends them beyond d_doppler_max.
    const float d_min_reference_separation_hz;
    // Full-grid CFAR wraparound separation is insufficient.
    // Computed from conf_ during construction, before the runtime flag exists.
    const bool d_full_grid_reference_needs_extra_row;
    // Full-grid candidate count plus reference rows; restored by set_doppler_num_bins(0).
    const uint32_t d_num_doppler_bins_full_grid_active;
    // Capacity includes two reference rows, even when only narrowed grids need them.
    const uint32_t d_num_doppler_bins_capacity;
    const float d_threshold_step_two;
    const bool d_cshort;
    const bool d_use_CFAR_algorithm_flag;
    const bool d_dump;
    // refine_doppler requested and applicable: one code period, no bit transition search
    const bool d_refine_doppler;

    // Need lock to access these
    std::weak_ptr<ChannelFsm> d_channel_fsm;
    std::unique_ptr<gr::thread::thread> d_worker;
    Gnss_Synchro* d_gnss_synchro;
    std::queue<Gnss_Synchro> d_monitor_queue;
    int32_t d_state;
    int32_t d_doppler_center;
    int32_t d_doppler_bias;
    // Active candidate and reference rows; bounded by d_num_doppler_bins_capacity.
    uint32_t d_num_doppler_bins_active;
    // Trailing noise-reference rows: 0 if unnecessary, 1 at center + doppler_max
    // for a single candidate, otherwise 2 at center +/- doppler_max.
    // CFAR uses the reference opposite the winning candidate.
    uint32_t d_num_reference_rows_active;
    // CFAR threshold for active candidates, excluding reference rows.
    // Recompute when the candidate count changes to preserve the requested PFA.
    float d_threshold_active;
    uint32_t d_buffer_sample_count;
    // Integration window of a non-blocking search with max_dwells > 1. Allocated
    // while the channel is in acquisition, empty otherwise.
    volk_gnsssdr::vector<std::complex<float>> d_data_buffer;
    // DDA/Bresenham accumulator keeping stream consumption aligned with the
    // true dwell boundary; see general_work() case 0/1.
    double d_dwell_residual_accum;
    uint32_t d_pending_skip_samples;
    uint32_t d_channel;
    uint32_t d_resampler_latency_samples;
    uint64_t d_sample_count;
    bool d_step_two;
    bool d_active;
    bool d_worker_active;
    // GNSS-SDR.deterministic=true
    DeterministicAcquisition d_det;

    // Only access these in acquisition_core and functions strictly called from acquisition_core
    uint32_t d_num_noncoherent_integrations_counter;
    int64_t d_dump_number;
    float d_input_power;
    float d_doppler_center_step_two;
    volk_gnsssdr::vector<float> d_magnitude_grid;
    volk_gnsssdr::vector<float> d_tmp_buffer;
    volk_gnsssdr::vector<std::complex<float>> d_input_signal;
    // Doppler refinement: the windows of the current search, one per dwell, and
    // a carrier scratch (both empty unless d_refine_doppler)
    volk_gnsssdr::vector<std::complex<float>> d_refine_dwells;
    volk_gnsssdr::vector<std::complex<float>> d_refine_wipeoff;
    volk_gnsssdr::vector<std::complex<float>> d_grid_doppler_wipeoffs_step_two;
    std::unique_ptr<gnss_fft_complex_rev> d_ifft;
    arma::fmat d_grid;
    arma::fmat d_narrow_grid;

    // These are never accessed outside acquisition_core while acquisition is active
    volk_gnsssdr::vector<std::complex<float>> d_grid_doppler_wipeoffs;
    volk_gnsssdr::vector<std::complex<float>> d_fft_codes;
    // Time-domain local code, one code period (empty unless d_refine_doppler)
    volk_gnsssdr::vector<std::complex<float>> d_local_code;
    // Window length; nonzero only for non-blocking searches with max_dwells > 1
    const size_t d_data_buffer_size;
    std::unique_ptr<gnss_fft_complex_fwd> d_fft_if;
#if CUDA_GPU_ACCEL
    std::unique_ptr<CudaPcpsEngine> d_cuda_engine;  // null => CPU path
    uint64_t d_cuda_grid_count{0};
#endif
    gr::thread::condition_variable worker_cv;
    gr::thread::mutex d_wait_mutex;
};


/** \} */
/** \} */
#endif  // GNSS_SDR_PCPS_ACQUISITION_H
