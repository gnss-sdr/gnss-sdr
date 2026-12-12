/*!
 * \file soapysdr_source.cc
 * \brief GNU Radio source block for the RF front-ends supported by SoapySDR
 * driver modules.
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

#include "soapysdr_source.h"
#include "command_event.h"
#include <gnuradio/io_signature.h>
#include <algorithm>
#include <cmath>
#include <exception>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>

// SoapySDR <= 0.8.1 includes <ciso646>, which GCC 15 warns about in C++20
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcpp"
#endif
#include <SoapySDR/Device.hpp>
#include <SoapySDR/Errors.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Logger.hpp>
#include <SoapySDR/Types.hpp>
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

namespace
{
const int READ_TIMEOUT_US = 100000;
const int MAX_READ_ATTEMPTS = 8;
const int NO_SAMPLES_LIMIT_S = 10;
const int MIN_OUTPUT_BUFFER_ITEMS = 2097152;


size_t item_size_of(const std::string &item_type)
{
    if (item_type == "gr_complex")
        {
            return sizeof(gr_complex);
        }
    if (item_type == "cshort")
        {
            return 2 * sizeof(int16_t);
        }
    if (item_type == "cbyte")
        {
            return 2 * sizeof(int8_t);
        }
    throw std::invalid_argument("SoapySDR: item_type '" + item_type + "' is not supported, use gr_complex, cshort or cbyte");
}


std::string stream_format_of(const std::string &item_type)
{
    if (item_type == "cshort")
        {
            return SOAPY_SDR_CS16;
        }
    if (item_type == "cbyte")
        {
            return SOAPY_SDR_CS8;
        }
    return SOAPY_SDR_CF32;
}


int number_of_outputs(const Soapysdr_Source_Conf &conf)
{
    if (conf.channels.empty())
        {
            throw std::invalid_argument("SoapySDR: no RX channel configured");
        }
    return static_cast<int>(conf.channels.size());
}


std::string join(const std::vector<std::string> &names)
{
    std::string joined;
    for (const auto &name : names)
        {
            if (!joined.empty())
                {
                    joined += ", ";
                }
            joined += name;
        }
    return joined;
}


bool contains(const std::vector<std::string> &names, const std::string &name)
{
    return std::find(names.begin(), names.end(), name) != names.end();
}


std::string number_to_string(double value)
{
    std::ostringstream oss;
    oss << std::setprecision(12) << value;
    return oss.str();
}


std::string ranges_to_string(const SoapySDR::RangeList &ranges)
{
    std::string text;
    for (const auto &range : ranges)
        {
            if (!text.empty())
                {
                    text += ", ";
                }
            text += number_to_string(range.minimum());
            if (range.maximum() > range.minimum())
                {
                    text += " to " + number_to_string(range.maximum());
                }
        }
    return text;
}


// The streaming status marks of the drivers (as O for an overflow) stay on screen
void soapysdr_log_handler(const SoapySDR::LogLevel level, const char *message)
{
    switch (level)
        {
        case SOAPY_SDR_SSI:
            std::cerr << message << std::flush;
            break;
        case SOAPY_SDR_FATAL:
        case SOAPY_SDR_CRITICAL:
        case SOAPY_SDR_ERROR:
            LOG(ERROR) << "SoapySDR: " << message;
            break;
        case SOAPY_SDR_WARNING:
            LOG(WARNING) << "SoapySDR: " << message;
            break;
        default:
            LOG(INFO) << "SoapySDR: " << message;
            break;
        }
}
}  // namespace


void soapysdr_source::device_deleter::operator()(SoapySDR::Device *device) const
{
    if (device != nullptr)
        {
            try
                {
                    SoapySDR::Device::unmake(device);
                }
            catch (const std::exception &e)
                {
                    LOG(WARNING) << "SoapySDR: unable to close the device: " << e.what();
                }
        }
}


soapysdr_source_sptr soapysdr_make_source_sptr(
    const Soapysdr_Source_Conf &conf,
    Concurrent_Queue<pmt::pmt_t> *queue)
{
    return soapysdr_source_sptr(new soapysdr_source(conf, queue));
}


soapysdr_source::soapysdr_source(const Soapysdr_Source_Conf &conf, Concurrent_Queue<pmt::pmt_t> *queue)
    : gr::sync_block("soapysdr_source",
          gr::io_signature::make(0, 0, 0),
          gr::io_signature::make(number_of_outputs(conf), number_of_outputs(conf), static_cast<int>(item_size_of(conf.item_type)))),
      queue_(queue)
{
    SoapySDR::registerLogHandler(&soapysdr_log_handler);
    open_device(conf);
    try
        {
            configure_device(conf);
            setup_stream(conf);
        }
    catch (...)
        {
            close_stream();
            throw;
        }
    this->set_min_output_buffer(MIN_OUTPUT_BUFFER_ITEMS);
}


soapysdr_source::~soapysdr_source()
{
    close_stream();
}


void soapysdr_source::open_device(const Soapysdr_Source_Conf &conf)
{
    try
        {
            device_.reset(SoapySDR::Device::make(SoapySDR::KwargsFromString(conf.device_args)));
        }
    catch (const std::exception &e)
        {
            throw std::runtime_error("SoapySDR: unable to open a device with device_args '" + conf.device_args + "': " + e.what() +
                                     ". List the devices found in the system with 'SoapySDRUtil --find'");
        }
    if (!device_)
        {
            throw std::runtime_error("SoapySDR: unable to open a device with device_args '" + conf.device_args + "'");
        }
    LOG(INFO) << "SoapySDR: opened device with driver " << device_->getDriverKey()
              << ", hardware " << device_->getHardwareKey()
              << " (" << SoapySDR::KwargsToString(device_->getHardwareInfo()) << ")";
}


void soapysdr_source::configure_device(const Soapysdr_Source_Conf &conf)
{
    const size_t available_channels = device_->getNumChannels(SOAPY_SDR_RX);
    for (const auto &channel_conf : conf.channels)
        {
            if (channel_conf.channel >= available_channels)
                {
                    throw std::invalid_argument("SoapySDR: RX channel " + std::to_string(channel_conf.channel) +
                                                " requested, but the device has " + std::to_string(available_channels) + " RX channel(s)");
                }
        }

    if (!conf.clock_source.empty())
        {
            const std::vector<std::string> clock_sources = device_->listClockSources();
            if (!contains(clock_sources, conf.clock_source))
                {
                    throw std::invalid_argument("SoapySDR: clock_source '" + conf.clock_source + "' is not available" +
                                                (clock_sources.empty() ? std::string(", the driver offers no clock source selection") : ", use one of: " + join(clock_sources)));
                }
            device_->setClockSource(conf.clock_source);
            LOG(INFO) << "SoapySDR: clock source " << device_->getClockSource();
        }

    if (!conf.settings.empty())
        {
            std::vector<std::string> known_settings;
            for (const auto &info : device_->getSettingInfo())
                {
                    known_settings.push_back(info.key);
                }
            for (const auto &setting : SoapySDR::KwargsFromString(conf.settings))
                {
                    if (!contains(known_settings, setting.first))
                        {
                            LOG(WARNING) << "SoapySDR: the driver does not list the setting '" << setting.first
                                         << "'. Settings listed: " << (known_settings.empty() ? std::string("none") : join(known_settings));
                        }
                    device_->writeSetting(setting.first, setting.second);
                    LOG(INFO) << "SoapySDR: setting " << setting.first << "=" << setting.second;
                }
        }

    for (const auto &channel_conf : conf.channels)
        {
            configure_channel(channel_conf, conf.sample_rate);
        }
}


void soapysdr_source::configure_channel(const Soapysdr_Channel_Conf &conf, double sample_rate)
{
    const size_t ch = conf.channel;
    const std::string prefix = "SoapySDR RX channel " + std::to_string(ch) + ": ";

    if (!conf.antenna.empty())
        {
            const std::vector<std::string> antennas = device_->listAntennas(SOAPY_SDR_RX, ch);
            if (!antennas.empty() && !contains(antennas, conf.antenna))
                {
                    throw std::invalid_argument(prefix + "antenna '" + conf.antenna + "' is not available, use one of: " + join(antennas));
                }
            device_->setAntenna(SOAPY_SDR_RX, ch, conf.antenna);
        }
    LOG(INFO) << prefix << "antenna " << device_->getAntenna(SOAPY_SDR_RX, ch);

    device_->setSampleRate(SOAPY_SDR_RX, ch, sample_rate);
    const double actual_sample_rate = device_->getSampleRate(SOAPY_SDR_RX, ch);
    LOG(INFO) << prefix << "sample rate " << number_to_string(actual_sample_rate) << " Sps";
    if (actual_sample_rate > 0.0 && std::fabs(actual_sample_rate - sample_rate) > 1.0e-6 * sample_rate)
        {
            LOG(WARNING) << prefix << "the sample rate of the device is " << number_to_string(actual_sample_rate)
                         << " Sps instead of the " << number_to_string(sample_rate)
                         << " Sps set in sampling_frequency. Sample rates of the device: "
                         << ranges_to_string(device_->getSampleRateRange(SOAPY_SDR_RX, ch));
        }

    device_->setFrequency(SOAPY_SDR_RX, ch, conf.freq, SoapySDR::KwargsFromString(conf.tune_args));
    LOG(INFO) << prefix << "center frequency " << number_to_string(device_->getFrequency(SOAPY_SDR_RX, ch)) << " Hz";

    if (conf.set_freq_correction)
        {
            if (device_->hasFrequencyCorrection(SOAPY_SDR_RX, ch))
                {
                    device_->setFrequencyCorrection(SOAPY_SDR_RX, ch, conf.freq_correction);
                    LOG(INFO) << prefix << "frequency correction " << device_->getFrequencyCorrection(SOAPY_SDR_RX, ch) << " ppm";
                }
            else
                {
                    LOG(WARNING) << prefix << "the driver has no frequency correction, freq_correction is ignored";
                }
        }

    const std::vector<std::string> gain_elements = device_->listGains(SOAPY_SDR_RX, ch);
    if (conf.agc_enabled)
        {
            if (device_->hasGainMode(SOAPY_SDR_RX, ch))
                {
                    device_->setGainMode(SOAPY_SDR_RX, ch, true);
                    LOG(INFO) << prefix << "automatic gain control enabled";
                }
            else
                {
                    LOG(WARNING) << prefix << "the driver has no automatic gain control, AGC_enabled is ignored";
                }
        }
    else
        {
            if (device_->hasGainMode(SOAPY_SDR_RX, ch))
                {
                    device_->setGainMode(SOAPY_SDR_RX, ch, false);
                }
            if (conf.set_gain)
                {
                    device_->setGain(SOAPY_SDR_RX, ch, conf.gain);
                }
            for (const auto &element : SoapySDR::KwargsFromString(conf.gains))
                {
                    if (!contains(gain_elements, element.first))
                        {
                            throw std::invalid_argument(prefix + "gain element '" + element.first + "' is not available" +
                                                        (gain_elements.empty() ? std::string(", the driver has no gain elements") : ", use: " + join(gain_elements)));
                        }
                    double value = 0.0;
                    try
                        {
                            value = std::stod(element.second);
                        }
                    catch (const std::exception &)
                        {
                            throw std::invalid_argument(prefix + "wrong value '" + element.second + "' for the gain element '" + element.first + "'");
                        }
                    device_->setGain(SOAPY_SDR_RX, ch, element.first, value);
                }
        }
    const SoapySDR::Range gain_range = device_->getGainRange(SOAPY_SDR_RX, ch);
    std::string gain_report;
    for (const auto &element : gain_elements)
        {
            gain_report += ", " + element + "=" + number_to_string(device_->getGain(SOAPY_SDR_RX, ch, element));
        }
    LOG(INFO) << prefix << "gain " << device_->getGain(SOAPY_SDR_RX, ch) << " dB (range "
              << gain_range.minimum() << " to " << gain_range.maximum() << " dB)" << gain_report;

    if (conf.bandwidth > 0.0)
        {
            device_->setBandwidth(SOAPY_SDR_RX, ch, conf.bandwidth);
        }
    LOG(INFO) << prefix << "bandwidth " << number_to_string(device_->getBandwidth(SOAPY_SDR_RX, ch)) << " Hz";

    if (conf.dc_offset_mode >= 0)
        {
            if (device_->hasDCOffsetMode(SOAPY_SDR_RX, ch))
                {
                    device_->setDCOffsetMode(SOAPY_SDR_RX, ch, conf.dc_offset_mode != 0);
                    LOG(INFO) << prefix << "automatic DC offset correction " << (conf.dc_offset_mode != 0 ? "enabled" : "disabled");
                }
            else
                {
                    LOG(WARNING) << prefix << "the driver has no automatic DC offset correction, auto_dc_offset is ignored";
                }
        }

    if (conf.iq_balance_mode >= 0)
        {
            if (device_->hasIQBalanceMode(SOAPY_SDR_RX, ch))
                {
                    device_->setIQBalanceMode(SOAPY_SDR_RX, ch, conf.iq_balance_mode != 0);
                    LOG(INFO) << prefix << "automatic IQ balance correction " << (conf.iq_balance_mode != 0 ? "enabled" : "disabled");
                }
            else
                {
                    LOG(WARNING) << prefix << "the driver has no automatic IQ balance correction, auto_iq_balance is ignored";
                }
        }
}


void soapysdr_source::setup_stream(const Soapysdr_Source_Conf &conf)
{
    const std::string format = stream_format_of(conf.item_type);
    std::vector<size_t> channels;
    channels.reserve(conf.channels.size());
    for (const auto &channel_conf : conf.channels)
        {
            channels.push_back(channel_conf.channel);
        }

    const std::vector<std::string> formats = device_->getStreamFormats(SOAPY_SDR_RX, channels.front());
    if (!formats.empty() && !contains(formats, format))
        {
            throw std::invalid_argument("SoapySDR: the device does not deliver item_type " + conf.item_type +
                                        " (stream format " + format + "), its stream formats are: " + join(formats));
        }
    double full_scale = 0.0;
    const std::string native_format = device_->getNativeStreamFormat(SOAPY_SDR_RX, channels.front(), full_scale);
    LOG(INFO) << "SoapySDR: stream format " << format << ", native format of the device "
              << native_format << " with full scale " << full_scale;

    stream_ = device_->setupStream(SOAPY_SDR_RX, format, channels, SoapySDR::KwargsFromString(conf.stream_args));
    if (stream_ == nullptr)
        {
            throw std::runtime_error("SoapySDR: unable to set up the RX stream");
        }
}


void soapysdr_source::close_stream()
{
    if (stream_ == nullptr || !device_)
        {
            return;
        }
    try
        {
            if (streaming_)
                {
                    device_->deactivateStream(stream_);
                    streaming_ = false;
                }
            device_->closeStream(stream_);
        }
    catch (const std::exception &e)
        {
            LOG(WARNING) << "SoapySDR: unable to close the RX stream: " << e.what();
        }
    stream_ = nullptr;
}


void soapysdr_source::request_receiver_stop()
{
    if (queue_ != nullptr)
        {
            queue_->push(pmt::make_any(command_event_make(200, 0)));
        }
}


bool soapysdr_source::start()
{
    std::string error;
    try
        {
            const int status = device_->activateStream(stream_);
            if (status != 0)
                {
                    error = SoapySDR::errToStr(status);
                }
        }
    catch (const std::exception &e)
        {
            error = e.what();
        }
    if (!error.empty())
        {
            LOG(ERROR) << "SoapySDR: unable to start the RX stream: " << error << ". Stopping the receiver.";
            request_receiver_stop();
            return false;
        }
    streaming_ = true;
    idle_ = false;
    return true;
}


bool soapysdr_source::stop()
{
    if (streaming_)
        {
            streaming_ = false;
            try
                {
                    const int status = device_->deactivateStream(stream_);
                    if (status != 0)
                        {
                            LOG(WARNING) << "SoapySDR: unable to stop the RX stream: " << SoapySDR::errToStr(status);
                        }
                }
            catch (const std::exception &e)
                {
                    LOG(WARNING) << "SoapySDR: unable to stop the RX stream: " << e.what();
                }
            if (lost_samples_events_ > 0)
                {
                    LOG(WARNING) << "SoapySDR: samples were lost " << lost_samples_events_ << " time(s) during the run";
                }
        }
    return true;
}


void soapysdr_source::report_lost_samples(int error_code)
{
    const auto now = std::chrono::steady_clock::now();
    if (lost_samples_events_ == 0 || now - last_report_ >= std::chrono::seconds(1))
        {
            last_report_ = now;
            LOG(WARNING) << "SoapySDR: samples lost (" << SoapySDR::errToStr(error_code) << "), "
                         << (lost_samples_events_ + 1) << " time(s) so far";
        }
    lost_samples_events_++;
}


int soapysdr_source::handle_no_samples()
{
    const auto now = std::chrono::steady_clock::now();
    if (!idle_)
        {
            idle_ = true;
            idle_since_ = now;
            return 0;
        }
    if (now - idle_since_ >= std::chrono::seconds(NO_SAMPLES_LIMIT_S))
        {
            LOG(ERROR) << "SoapySDR: no samples from the device in the last " << NO_SAMPLES_LIMIT_S << " s. Stopping the receiver.";
            request_receiver_stop();
            return WORK_DONE;
        }
    return 0;
}


int soapysdr_source::work(int noutput_items,
    gr_vector_const_void_star & /*input_items*/,
    gr_vector_void_star &output_items)
{
    if (!streaming_)
        {
            return WORK_DONE;
        }
    for (int attempt = 0; attempt < MAX_READ_ATTEMPTS; attempt++)
        {
            int flags = 0;
            long long time_ns = 0;  // NOLINT(google-runtime-int)
            int status = SOAPY_SDR_STREAM_ERROR;
            try
                {
                    status = device_->readStream(stream_, output_items.data(), static_cast<size_t>(noutput_items), flags, time_ns, READ_TIMEOUT_US);
                }
            catch (const std::exception &e)
                {
                    LOG(ERROR) << "SoapySDR: exception while reading the RX stream: " << e.what();
                }
            if (status > 0)
                {
                    idle_ = false;
                    return status;
                }
            if (status == SOAPY_SDR_OVERFLOW || status == SOAPY_SDR_CORRUPTION)
                {
                    report_lost_samples(status);
                    continue;
                }
            if (status == 0 || status == SOAPY_SDR_TIMEOUT)
                {
                    return handle_no_samples();
                }
            LOG(ERROR) << "SoapySDR: the RX stream failed (" << SoapySDR::errToStr(status) << "). Stopping the receiver.";
            request_receiver_stop();
            return WORK_DONE;
        }
    // only lost-sample reports in all the attempts
    return handle_no_samples();
}
