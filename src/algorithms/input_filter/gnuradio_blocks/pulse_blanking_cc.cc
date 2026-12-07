/*!
 * \file pulse_blanking_cc.cc
 * \brief Implements a pulse blanking algorithm
 * \author Javier Arribas (jarribas(at)cttc.es)
 *         Antonio Ramos  (antonio.ramosdet(at)gmail.com)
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
 *
 */

#include "pulse_blanking_cc.h"
#include <boost/math/distributions/chi_squared.hpp>
#include <gnuradio/io_signature.h>
#include <volk/volk.h>
#include <algorithm>
#include <cmath>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif


pulse_blanking_cc_sptr make_pulse_blanking_cc(float pfa, int32_t length,
    int32_t n_segments_est, int32_t n_segments_reset, const std::string &role)
{
    return pulse_blanking_cc_sptr(new pulse_blanking_cc(pfa, length, n_segments_est, n_segments_reset, role));
}


pulse_blanking_cc::pulse_blanking_cc(float pfa,
    int32_t length,
    int32_t n_segments_est,
    int32_t n_segments_reset,
    const std::string &role)
    : gr::block("pulse_blanking_cc",
          gr::io_signature::make(1, 1, sizeof(gr_complex)),
          gr::io_signature::make(1, 1, sizeof(gr_complex))),
      role_(role),
      restart_sample_(0),
      n_segments_in_report_(0),
      n_blanked_in_report_(0),
      n_restarts_in_report_(0),
      noise_power_estimation_(0.0),
      noise_power_before_restart_(0.0),
      pfa_(pfa),
      length_(length),
      n_segments_(0),
      n_segments_est_(n_segments_est),
      n_segments_reset_(n_segments_reset),
      n_deg_fred_(2 * length),
      n_segments_in_window_(0),
      n_blanked_in_window_(0),
      n_blanked_before_restart_(0),
      last_filtered_(false),
      restart_pending_report_(false)
{
    const int32_t alignment_multiple = volk_get_alignment() / sizeof(gr_complex);
    set_alignment(std::max(1, alignment_multiple));
    boost::math::chi_squared_distribution<float> my_dist_(n_deg_fred_);
    thres_ = boost::math::quantile(boost::math::complement(my_dist_, pfa_));
    zeros_ = volk_gnsssdr::vector<gr_complex>(length_);
}


float pulse_blanking_cc::noise_power_db() const
{
    // mean power of the input samples taken as noise
    return 10.0F * std::log10(noise_power_estimation_ * static_cast<float>(n_deg_fred_) / static_cast<float>(length_));
}


void pulse_blanking_cc::restart_noise_estimation(uint64_t sample)
{
    noise_power_before_restart_ = noise_power_estimation_;
    n_blanked_before_restart_ = n_blanked_in_window_;
    restart_sample_ = sample;
    restart_pending_report_ = true;
    n_restarts_in_report_++;
    n_segments_ = 0;
    last_filtered_ = false;
}


void pulse_blanking_cc::report_noise_estimation()
{
    restart_pending_report_ = false;
    if (n_restarts_in_report_ > 1)
        {
            // one warning per reporting period, the rest are counted in report_blanking()
            return;
        }
    LOG(WARNING) << "Pulse blanking in " << role_ << ": " << n_blanked_before_restart_
                 << " of the last " << std::max(n_segments_est_, 1)
                 << " segments were blanked at sample " << restart_sample_
                 << ", so the noise floor was estimated again. It changed by "
                 << 10.0F * std::log10(noise_power_estimation_ / noise_power_before_restart_)
                 << " dB, to " << noise_power_db() << " dB";
}


void pulse_blanking_cc::report_blanking()
{
    LOG(INFO) << "Pulse blanking in " << role_ << ": "
              << 100.0 * static_cast<double>(n_blanked_in_report_) / static_cast<double>(n_segments_in_report_)
              << " % of the last " << n_segments_in_report_ * length_
              << " samples blanked, noise floor at " << noise_power_db()
              << " dB, unscheduled noise floor estimations: " << n_restarts_in_report_;
    n_segments_in_report_ = 0;
    n_blanked_in_report_ = 0;
    n_restarts_in_report_ = 0;
}


int pulse_blanking_cc::general_work(int noutput_items, gr_vector_int &ninput_items __attribute__((unused)),
    gr_vector_const_void_star &input_items, gr_vector_void_star &output_items)
{
    const auto *in = reinterpret_cast<const gr_complex *>(input_items[0]);
    auto *out = reinterpret_cast<gr_complex *>(output_items[0]);
    auto magnitude = volk_gnsssdr::vector<float>(noutput_items);
    volk_32fc_magnitude_squared_32f(magnitude.data(), in, noutput_items);
    const int32_t window_length = std::max(n_segments_est_, 1);
    const int64_t report_period = (n_segments_reset_ > 0) ? n_segments_reset_ : 5000000;
    int32_t sample_index = 0;
    float segment_energy;
    while ((sample_index + length_) < noutput_items)
        {
            volk_32f_accumulator_s32f(&segment_energy, (magnitude.data() + sample_index), length_);
            if ((n_segments_ < n_segments_est_) && (last_filtered_ == false))
                {
                    noise_power_estimation_ = (static_cast<float>(n_segments_) * noise_power_estimation_ + segment_energy / static_cast<float>(n_deg_fred_)) / static_cast<float>(n_segments_ + 1);
                    std::copy(in, in + length_, out);
                    if (restart_pending_report_ && (n_segments_ + 1 >= n_segments_est_))
                        {
                            report_noise_estimation();
                        }
                }
            else
                {
                    if ((segment_energy / noise_power_estimation_) > thres_)
                        {
                            std::copy_n(zeros_.data(), length_, out);
                            last_filtered_ = true;
                            n_blanked_in_window_++;
                            n_blanked_in_report_++;
                        }
                    else
                        {
                            std::copy(in, in + length_, out);
                            last_filtered_ = false;
                            if (n_segments_ > n_segments_reset_)
                                {
                                    n_segments_ = 0;
                                    n_segments_in_window_ = 0;
                                    n_blanked_in_window_ = 0;
                                }
                        }
                    n_segments_in_window_++;
                    if (n_segments_in_window_ >= window_length)
                        {
                            // A pulse is short. If more than half of the window was
                            // blanked, the noise floor estimation no longer describes
                            // the input (its power changed, or it was estimated during
                            // a dropout) and waiting for a segment below the threshold
                            // could blank the input for good, so estimate it again now.
                            if (2 * n_blanked_in_window_ > n_segments_in_window_)
                                {
                                    restart_noise_estimation(this->nitems_read(0) + static_cast<uint64_t>(sample_index));
                                }
                            n_segments_in_window_ = 0;
                            n_blanked_in_window_ = 0;
                        }
                }
            in += length_;
            out += length_;
            sample_index += length_;
            n_segments_++;
            n_segments_in_report_++;
            if (n_segments_in_report_ >= report_period)
                {
                    report_blanking();
                }
        }
    consume_each(sample_index);
    return sample_index;
}
