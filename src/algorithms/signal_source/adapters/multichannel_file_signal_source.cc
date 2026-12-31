/*!
 * \file multichannel_file_signal_source.cc
 * \brief Implementation of a class that reads signals samples from files at
 * different frequency band and adapts it to a SignalSourceInterface
 * \author Javier Arribas, 2019 jarribas(at)cttc.es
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

#include "multichannel_file_signal_source.h"
#include "configuration_interface.h"
#include "direct_resampler_conditioner_cb.h"
#include "direct_resampler_conditioner_cc.h"
#include "direct_resampler_conditioner_cs.h"
#include "gnss_sdr_flags.h"
#include "gnss_sdr_string_literals.h"
#include "gnss_sdr_valve.h"
#include <gnuradio/blocks/stream_to_vector.h>
#include <gnuradio/blocks/vector_to_stream.h>
#include <algorithm>
#include <exception>
#include <fstream>
#include <iostream>  // for std::cerr
#include <limits>
#include <stdexcept>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/check.h>
#include <absl/log/log.h>
#endif

using namespace std::string_literals;

MultichannelFileSignalSource::MultichannelFileSignalSource(const ConfigurationInterface* configuration,
    const std::string& role, unsigned int in_streams, unsigned int out_streams,
    Concurrent_Queue<pmt::pmt_t>* queue)
    : SignalSourceBase(configuration, role, "Multichannel_File_Signal_Source"s), in_streams_(in_streams), out_streams_(out_streams)
{
    const std::string default_filename("./example_capture.dat"s);
    const std::string default_item_type("short"s);
    const std::string default_dump_filename("./my_capture.dat"s);

    const double default_seconds_to_skip = 0.0;
    uint64_t samples = configuration->property(role + ".samples"s, static_cast<uint64_t>(0));
    sampling_frequency_ = configuration->property(role + ".sampling_frequency"s, static_cast<int64_t>(0));
    n_channels_ = configuration->property(role + ".total_channels"s, 1);

    std::vector<int64_t> sampling_frequency_vec;
    sampling_frequency_vec.reserve(n_channels_);
    for (int32_t n = 0; n < n_channels_; n++)
        {
            filename_vec_.push_back(configuration->property(role + ".filename" + std::to_string(n), default_filename));
            sampling_frequency_vec.push_back(configuration->property(role + ".sampling_frequency" + std::to_string(n), sampling_frequency_));
        }

    item_type_ = configuration->property(role + ".item_type", default_item_type);
    repeat_ = configuration->property(role + ".repeat", false);
    enable_throttle_control_ = configuration->property(role + ".enable_throttle_control", false);

    const double seconds_to_skip = configuration->property(role + ".seconds_to_skip", default_seconds_to_skip);
    const size_t header_size = configuration->property(role + ".header_size", 0);

    // Note: an "item" is the GNU radio stream unit, a "sample" can occupy one or two "items"
    uint64_t items_per_sample = 1U;

    if (item_type_ == "gr_complex")
        {
            item_size_ = sizeof(gr_complex);
        }
    else if (item_type_ == "float")
        {
            item_size_ = sizeof(float);
        }
    else if (item_type_ == "short")
        {
            item_size_ = sizeof(int16_t);
        }
    else if (item_type_ == "ishort")
        {
            item_size_ = sizeof(int16_t);
            items_per_sample = 2;
        }
    else if (item_type_ == "byte")
        {
            item_size_ = sizeof(int8_t);
        }
    else if (item_type_ == "ibyte")
        {
            item_size_ = sizeof(int8_t);
            items_per_sample = 2;
        }
    else
        {
            LOG(WARNING) << item_type_ << " unrecognized item type. Using gr_complex.";
            item_size_ = sizeof(gr_complex);
        }

    for (int32_t n = 0; n < n_channels_; n++)
        {
            const auto input_sampling_frequency = sampling_frequency_vec.at(n);
            if (input_sampling_frequency <= 0)
                {
                    throw std::invalid_argument("SignalSource.sampling_frequency" + std::to_string(n) + " must be greater than zero.");
                }
            const bool resample_file = input_sampling_frequency != sampling_frequency_;
            resample_file_vec_.push_back(resample_file);
            if (!resample_file)
                {
                    stream_to_vector_vec_.emplace_back();
                    resampler_vec_.emplace_back();
                    vector_to_stream_vec_.emplace_back();
                }
            else if (item_type_ == "gr_complex")
                {
                    stream_to_vector_vec_.emplace_back();
                    resampler_vec_.push_back(direct_resampler_make_conditioner_cc(input_sampling_frequency, sampling_frequency_));
                    vector_to_stream_vec_.emplace_back();
                }
            else if (item_type_ == "ishort")
                {
                    stream_to_vector_vec_.push_back(gr::blocks::stream_to_vector::make(item_size_, 2));
                    resampler_vec_.push_back(direct_resampler_make_conditioner_cs(input_sampling_frequency, sampling_frequency_));
                    vector_to_stream_vec_.push_back(gr::blocks::vector_to_stream::make(item_size_, 2));
                }
            else if (item_type_ == "ibyte")
                {
                    stream_to_vector_vec_.push_back(gr::blocks::stream_to_vector::make(item_size_, 2));
                    resampler_vec_.push_back(direct_resampler_make_conditioner_cb(input_sampling_frequency, sampling_frequency_));
                    vector_to_stream_vec_.push_back(gr::blocks::vector_to_stream::make(item_size_, 2));
                }
            else
                {
                    throw std::invalid_argument("Per-file resampling requires gr_complex, ishort, or ibyte input samples.");
                }
        }

    std::vector<int64_t> items_to_skip_vec;
    items_to_skip_vec.reserve(n_channels_);
    try
        {
            for (int32_t n = 0; n < n_channels_; n++)
                {
                    file_source_vec_.push_back(gr::blocks::file_source::make(item_size_, filename_vec_.at(n).c_str(), repeat_));

                    int64_t samples_to_skip = 0;
                    if (seconds_to_skip > 0)
                        {
                            samples_to_skip = static_cast<int64_t>(seconds_to_skip * sampling_frequency_vec.at(n));
                        }
                    if (header_size > 0)
                        {
                            samples_to_skip += header_size;  // Header size is in number of samples
                        }

                    const int64_t items_to_skip = samples_to_skip * items_per_sample;
                    items_to_skip_vec.push_back(items_to_skip);

                    if (samples_to_skip > 0)
                        {
                            LOG(INFO) << "Skipping " << samples_to_skip << " samples of the input file #" << n;
                            if (!file_source_vec_.back()->seek(items_to_skip, SEEK_SET))
                                {
                                    LOG(ERROR) << "Unable to skip " << items_to_skip << " items in input file #" << n;
                                }
                        }
                }
        }
    catch (const std::exception& e)
        {
            if (filename_vec_.at(0) == default_filename)
                {
                    std::cerr
                        << "The configuration file has not been found.\n"
                        << "Please create a configuration file based on the examples at the 'conf/' folder\n"
                        << "and then generate your own GNSS Software Defined Receiver by doing:\n"
                        << "$ gnss-sdr --config_file=/path/to/my_GNSS_SDR_configuration.conf\n";
                }
            else
                {
                    std::cerr
                        << "The receiver was configured to work with a file signal source\n"
                        << "but the specified file is unreachable by GNSS-SDR.\n"
                        << "Please modify your configuration file\n"
                        << "and point SignalSource.filename to a valid raw data file. Then:\n"
                        << "$ gnss-sdr --config_file=/path/to/my_GNSS_SDR_configuration.conf\n"
                        << "Examples of configuration files available at:\n"
                        << GNSSSDR_INSTALL_DIR "/share/gnss-sdr/conf/\n";
                }

            LOG(INFO) << "file_signal_source: Unable to open the samples file "
                      << filename_vec_.at(0).c_str() << ", exiting the program.";
            throw(e);
        }


    const double items_per_second = static_cast<double>(sampling_frequency_) * static_cast<double>(items_per_sample);

    if (samples > std::numeric_limits<uint64_t>::max() / items_per_sample)
        {
            throw std::invalid_argument(role + ".samples is too large.");
        }
    uint64_t items_to_process = samples * items_per_sample;

    // todo from here.... add mux demux also
    if (samples == 0 || !repeat_)  // read all file, or do not go beyond its end
        {
            /*!
             * BUG workaround: The GNU Radio file source does not stop the receiver after reaching the End of File.
             * A possible solution is to compute the file length in samples using file size, excluding the last 100 milliseconds, and enable always the
             * valve block
             */
            double shortest_duration_s = std::numeric_limits<double>::infinity();
            for (int32_t n = 0; n < n_channels_; n++)
                {
                    std::ifstream file(filename_vec_.at(n).c_str(), std::ios::in | std::ios::binary | std::ios::ate);
                    if (!file.is_open())
                        {
                            throw std::runtime_error("multichannel_file_signal_source: Unable to open the samples file " + filename_vec_.at(n));
                        }

                    const auto file_size = file.tellg();
                    const auto items_in_file = static_cast<int64_t>(file_size) / static_cast<int64_t>(item_size_);
                    const auto items_after_skip = items_in_file - items_to_skip_vec.at(n);
                    if (items_after_skip <= 0)
                        {
                            throw std::runtime_error("File " + filename_vec_.at(n) + " does not contain enough samples to process.");
                        }
                    shortest_duration_s = std::min(shortest_duration_s,
                        static_cast<double>(items_after_skip) / (static_cast<double>(items_per_sample) * static_cast<double>(sampling_frequency_vec.at(n))));
                    std::cout << "Input file #" << n << " contains " << (items_in_file / items_per_sample) << " samples (" << file_size << " bytes).\n";
                }

            const auto output_samples = static_cast<uint64_t>(std::floor(shortest_duration_s * static_cast<double>(sampling_frequency_)));
            const auto safety_margin_samples = static_cast<uint64_t>(std::ceil(0.002 * static_cast<double>(sampling_frequency_)));
            if (output_samples <= safety_margin_samples)
                {
                    throw std::runtime_error("Files do not contain enough samples to process.");
                }
            const auto samples_available_to_process = output_samples - safety_margin_samples;
            const auto items_available_to_process = samples_available_to_process * items_per_sample;
            if (samples == 0)
                {
                    samples = samples_available_to_process;
                    items_to_process = items_available_to_process;
                }
            else if (samples > samples_available_to_process)
                {
                    LOG(WARNING) << role << ".samples=" << samples << " goes beyond the synchronized end of input files. Processing "
                                 << samples_available_to_process << " samples.";
                    samples = samples_available_to_process;
                    items_to_process = items_available_to_process;
                }
        }

    if (samples == 0)
        {
            throw std::runtime_error("File does not contain enough samples to process.");
        }
    const auto signal_duration_s = static_cast<double>(samples) * (1.0 / static_cast<double>(sampling_frequency_));

    DLOG(INFO) << "Total number samples to be processed= " << samples << " GNSS signal duration= " << signal_duration_s << " [s]";
    std::cout << "GNSS signal recorded time to be processed: " << signal_duration_s << " [s]\n";

    valve_ = gnss_sdr_make_valve(item_size_, items_to_process, queue, true, n_channels_);
    DLOG(INFO) << "valve(" << valve_->unique_id() << ")";

    if (enable_throttle_control_)
        {
            for (int32_t n = 0; n < n_channels_; n++)
                {
                    throttle_vec_.push_back(gr::blocks::throttle::make(item_size_, items_per_second));
                }
        }

    for (int32_t n = 0; n < n_channels_; n++)
        {
            LOG(INFO) << "Multichanne File source filename #" << n << filename_vec_.at(n);
        }

    DLOG(INFO) << "Samples " << samples;
    DLOG(INFO) << "Sampling frequency " << sampling_frequency_;
    DLOG(INFO) << "Item type " << item_type_;
    DLOG(INFO) << "Item size " << item_size_;
    DLOG(INFO) << "Repeat " << repeat_;

    if (in_streams_ > 0)
        {
            LOG(ERROR) << "A signal source does not have an input stream";
        }
    if (out_streams_ > 1)
        {
            LOG(ERROR) << "This implementation only supports one output stream";
        }
}


void MultichannelFileSignalSource::connect(gr::top_block_sptr top_block)
{
    const auto connect_file_to_output = [&](int32_t channel, const gr::basic_block_sptr& output_block, int output_port) {
        if (resample_file_vec_.at(channel))
            {
                if (stream_to_vector_vec_.at(channel))
                    {
                        top_block->connect(file_source_vec_.at(channel), 0, stream_to_vector_vec_.at(channel), 0);
                        top_block->connect(stream_to_vector_vec_.at(channel), 0, resampler_vec_.at(channel), 0);
                        top_block->connect(resampler_vec_.at(channel), 0, vector_to_stream_vec_.at(channel), 0);
                        top_block->connect(vector_to_stream_vec_.at(channel), 0, output_block, output_port);
                    }
                else
                    {
                        top_block->connect(file_source_vec_.at(channel), 0, resampler_vec_.at(channel), 0);
                        top_block->connect(resampler_vec_.at(channel), 0, output_block, output_port);
                    }
            }
        else
            {
                top_block->connect(file_source_vec_.at(channel), 0, output_block, output_port);
            }
    };

    if (enable_throttle_control_)
        {
            for (int32_t n = 0; n < n_channels_; n++)
                {
                    connect_file_to_output(n, throttle_vec_.at(n), 0);
                    top_block->connect(throttle_vec_.at(n), 0, valve_, n);
                    DLOG(INFO) << "connected file_source #" << n << " to throttle and valve";
                }
        }
    else
        {
            for (int32_t n = 0; n < n_channels_; n++)
                {
                    connect_file_to_output(n, valve_, n);
                    DLOG(INFO) << "connected file_source #" << n << " to valve";
                }
        }
}


void MultichannelFileSignalSource::disconnect(gr::top_block_sptr top_block)
{
    const auto disconnect_file_from_output = [&](int32_t channel, const gr::basic_block_sptr& output_block, int output_port) {
        if (resample_file_vec_.at(channel))
            {
                if (stream_to_vector_vec_.at(channel))
                    {
                        top_block->disconnect(vector_to_stream_vec_.at(channel), 0, output_block, output_port);
                        top_block->disconnect(resampler_vec_.at(channel), 0, vector_to_stream_vec_.at(channel), 0);
                        top_block->disconnect(stream_to_vector_vec_.at(channel), 0, resampler_vec_.at(channel), 0);
                        top_block->disconnect(file_source_vec_.at(channel), 0, stream_to_vector_vec_.at(channel), 0);
                    }
                else
                    {
                        top_block->disconnect(resampler_vec_.at(channel), 0, output_block, output_port);
                        top_block->disconnect(file_source_vec_.at(channel), 0, resampler_vec_.at(channel), 0);
                    }
            }
        else
            {
                top_block->disconnect(file_source_vec_.at(channel), 0, output_block, output_port);
            }
    };

    if (enable_throttle_control_)
        {
            for (int32_t n = 0; n < n_channels_; n++)
                {
                    top_block->disconnect(throttle_vec_.at(n), 0, valve_, n);
                    disconnect_file_from_output(n, throttle_vec_.at(n), 0);
                    DLOG(INFO) << "disconnected file_source #" << n << " from throttle and valve";
                }
        }
    else
        {
            for (int32_t n = 0; n < n_channels_; n++)
                {
                    disconnect_file_from_output(n, valve_, n);
                    DLOG(INFO) << "disconnected file_source #" << n << " from valve";
                }
        }
}


gr::basic_block_sptr MultichannelFileSignalSource::get_left_block()
{
    LOG(WARNING) << "Left block of a signal source should not be retrieved";
    return gr::blocks::file_source::sptr();
}


gr::basic_block_sptr MultichannelFileSignalSource::get_right_block()
{
    return valve_;
}
