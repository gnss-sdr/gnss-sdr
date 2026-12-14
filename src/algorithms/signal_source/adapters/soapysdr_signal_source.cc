/*!
 * \file soapysdr_signal_source.cc
 * \brief Signal source for the RF front-ends supported by SoapySDR driver
 * modules.
 * \author Carles Fernandez-Prades, 2026. cfernandez(at)cttc.es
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

#include "soapysdr_signal_source.h"
#include "configuration_interface.h"
#include "gnss_frequencies.h"
#include "gnss_sdr_flags.h"
#include "gnss_sdr_string_literals.h"
#include "gnss_sdr_valve.h"
#include <gnuradio/blocks/file_sink.h>
#include <stdexcept>
#include <utility>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

using namespace std::string_literals;

namespace
{
// A parameter name followed by the RF channel number takes precedence
std::string channel_key(const ConfigurationInterface* configuration, const std::string& role, const std::string& name, int rf_channel)
{
    const std::string indexed_key = role + "." + name + std::to_string(rf_channel);
    if (configuration->is_present(indexed_key))
        {
            return indexed_key;
        }
    return role + "." + name;
}


std::string numbered_name(const std::string& name, const std::string& channel_number, const std::string& extension)
{
    return name + channel_number + extension;
}


int automatic_mode(const ConfigurationInterface* configuration, const std::string& key)
{
    if (!configuration->is_present(key))
        {
            return -1;
        }
    return configuration->property(key, false) ? 1 : 0;
}
}  // namespace


SoapysdrSignalSource::SoapysdrSignalSource(const ConfigurationInterface* configuration,
    const std::string& role,
    unsigned int in_stream,
    unsigned int out_stream,
    Concurrent_Queue<pmt::pmt_t>* queue)
    : SignalSourceBase(configuration, role, "SoapySDR_Signal_Source"s),
      item_type_(configuration->property(role + ".item_type", "gr_complex"s)),
      item_size_(sizeof(gr_complex)),
      samples_(configuration->property(role + ".samples", int64_t(0))),
      in_stream_(in_stream),
      out_stream_(out_stream),
      RF_channels_(configuration->property(role + ".RF_channels", 1)),
      dump_(configuration->property(role + ".dump", false))
{
    if (item_type_ == "cshort")
        {
            item_size_ = 2 * sizeof(int16_t);
        }
    else if (item_type_ == "cbyte")
        {
            item_size_ = 2 * sizeof(int8_t);
        }
    else if (item_type_ != "gr_complex")
        {
            throw std::invalid_argument("SoapySDR: item_type '" + item_type_ + "' is not supported, use gr_complex, cshort or cbyte");
        }
    if (RF_channels_ < 1)
        {
            throw std::invalid_argument("SoapySDR: RF_channels must be 1 or more");
        }
    if (samples_ < 0)
        {
            throw std::invalid_argument("SoapySDR: samples must not be negative");
        }

    Soapysdr_Source_Conf conf;
    conf.device_args = configuration->property(role + ".device_args", ""s);
    conf.stream_args = configuration->property(role + ".stream_args", ""s);
    conf.settings = configuration->property(role + ".settings", ""s);
    conf.clock_source = configuration->property(role + ".clock_source", ""s);
    conf.item_type = item_type_;
    conf.sample_rate = configuration->property(role + ".sampling_frequency", 2.0e6);

    for (int i = 0; i < RF_channels_; i++)
        {
            Soapysdr_Channel_Conf channel_conf;
            const std::string channel_number = RF_channels_ > 1 ? std::to_string(i) : ""s;
            channel_conf.channel = configuration->property(numbered_name(role + ".device_channel", channel_number, ""), static_cast<uint64_t>(i));
            channel_conf.freq = configuration->property(channel_key(configuration, role, "freq", i), FREQ1);
            channel_conf.bandwidth = configuration->property(channel_key(configuration, role, "bandwidth", i), 0.0);
            const std::string gain_key = channel_key(configuration, role, "gain", i);
            channel_conf.set_gain = configuration->is_present(gain_key);
            channel_conf.gain = configuration->property(gain_key, 0.0);
            channel_conf.gains = configuration->property(channel_key(configuration, role, "gains", i), ""s);
            channel_conf.agc_enabled = configuration->property(channel_key(configuration, role, "AGC_enabled", i), false);
            channel_conf.antenna = configuration->property(channel_key(configuration, role, "antenna", i), ""s);
            channel_conf.tune_args = configuration->property(channel_key(configuration, role, "tune_args", i), ""s);
            const std::string freq_correction_key = channel_key(configuration, role, "freq_correction", i);
            channel_conf.set_freq_correction = configuration->is_present(freq_correction_key);
            channel_conf.freq_correction = configuration->property(freq_correction_key, 0.0);
            channel_conf.dc_offset_mode = automatic_mode(configuration, channel_key(configuration, role, "auto_dc_offset", i));
            channel_conf.iq_balance_mode = automatic_mode(configuration, channel_key(configuration, role, "auto_iq_balance", i));
            conf.channels.push_back(channel_conf);

            dump_filename_.push_back(resolve_log_dir_path(configuration->property(numbered_name(role + ".dump_filename", channel_number, ""), numbered_name("./data/signal_source", channel_number, ".dat"))));
        }

    soapysdr_source_ = soapysdr_make_source_sptr(conf, queue);

    for (int i = 0; i < RF_channels_; i++)
        {
            // valve_ and file_sink_ hold one entry per RF channel, empty where the channel has none
            gnss_shared_ptr<Gnss_Sdr_Valve> valve;
            gr::blocks::file_sink::sptr file_sink;
            if (samples_ != 0)
                {
                    DLOG(INFO) << "RF channel " << i << ": send STOP signal after " << samples_ << " samples";
                    valve = gnss_sdr_make_valve(item_size_, static_cast<uint64_t>(samples_), queue);
                }
            if (dump_)
                {
                    DLOG(INFO) << "RF channel " << i << ": dumping output into file " << dump_filename_.at(i);
                    if (valve)
                        {
                            // the valve writes the dump, so that it is complete when the receiver stops
                            if (!valve->dump_to_file(dump_filename_.at(i)))
                                {
                                    throw std::runtime_error("can't open file " + dump_filename_.at(i));
                                }
                        }
                    else
                        {
                            file_sink = gr::blocks::file_sink::make(item_size_, dump_filename_.at(i).c_str());
                        }
                }
            valve_.emplace_back(std::move(valve));
            file_sink_.push_back(std::move(file_sink));
        }

    if (in_stream_ > 0)
        {
            LOG(ERROR) << "A signal source does not have an input stream";
        }
    if (out_stream_ > 1)
        {
            LOG(ERROR) << "This implementation only supports one output stream";
        }
}


void SoapysdrSignalSource::connect(gr::top_block_sptr top_block)
{
    for (int i = 0; i < RF_channels_; i++)
        {
            if (valve_.at(i))
                {
                    top_block->connect(soapysdr_source_, i, valve_.at(i), 0);
                    DLOG(INFO) << "connected SoapySDR source to valve, RF channel " << i;
                }
            else if (file_sink_.at(i))
                {
                    top_block->connect(soapysdr_source_, i, file_sink_.at(i), 0);
                    DLOG(INFO) << "connected SoapySDR source to file sink, RF channel " << i;
                }
        }
}


void SoapysdrSignalSource::disconnect(gr::top_block_sptr top_block)
{
    for (int i = 0; i < RF_channels_; i++)
        {
            if (valve_.at(i))
                {
                    top_block->disconnect(soapysdr_source_, i, valve_.at(i), 0);
                }
            else if (file_sink_.at(i))
                {
                    top_block->disconnect(soapysdr_source_, i, file_sink_.at(i), 0);
                }
        }
}


gr::basic_block_sptr SoapysdrSignalSource::get_left_block()
{
    LOG(WARNING) << "Trying to get signal source left block.";
    return {};
}


gr::basic_block_sptr SoapysdrSignalSource::get_right_block()
{
    return get_right_block(0);
}


gr::basic_block_sptr SoapysdrSignalSource::get_right_block(int RF_channel)
{
    if (valve_.at(RF_channel))
        {
            return valve_.at(RF_channel);
        }
    return soapysdr_source_;
}
