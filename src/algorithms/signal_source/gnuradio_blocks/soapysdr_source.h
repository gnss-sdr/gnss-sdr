/*!
 * \file soapysdr_source.h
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

#ifndef GNSS_SDR_SOAPYSDR_SOURCE_H
#define GNSS_SDR_SOAPYSDR_SOURCE_H

#include "concurrent_queue.h"
#include "gnss_block_interface.h"
#include <gnuradio/sync_block.h>
#include <pmt/pmt.h>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

/** \addtogroup Signal_Source
 * \{ */
/** \addtogroup Signal_Source_gnuradio_blocks
 * \{ */


namespace SoapySDR
{
class Device;
class Stream;
}  // namespace SoapySDR

/*!
 * \brief Configuration of one RX channel of a SoapySDR device
 */
struct Soapysdr_Channel_Conf
{
    std::string antenna;    //!< Antenna port, empty for the default of the driver
    std::string gains;      //!< Gain elements, as in "LNA=30,VGA=20"
    std::string tune_args;  //!< Tuning arguments, as in "OFFSET=1e6"
    double freq = 1575420000.0;
    double bandwidth = 0.0;  //!< Filter bandwidth in Hz, 0 for the default of the driver
    double gain = 0.0;
    double freq_correction = 0.0;  //!< In ppm
    size_t channel = 0;            //!< Channel index in the device
    int dc_offset_mode = -1;       //!< 0: off, 1: automatic, -1: default of the driver
    int iq_balance_mode = -1;      //!< 0: off, 1: automatic, -1: default of the driver
    bool set_gain = false;
    bool set_freq_correction = false;
    bool agc_enabled = false;
};


/*!
 * \brief Configuration of a SoapySDR device, with one entry in channels per
 * output of the block
 */
struct Soapysdr_Source_Conf
{
    std::vector<Soapysdr_Channel_Conf> channels;
    std::string device_args;   //!< As in "driver=rtlsdr,serial=00000001"
    std::string stream_args;   //!< Stream arguments of the driver
    std::string settings;      //!< Device settings, as in "biastee=true"
    std::string clock_source;  //!< Empty for the default of the driver
    std::string item_type = "gr_complex";
    double sample_rate = 2000000.0;
};


class soapysdr_source;

using soapysdr_source_sptr = gnss_shared_ptr<soapysdr_source>;

soapysdr_source_sptr soapysdr_make_source_sptr(
    const Soapysdr_Source_Conf &conf,
    Concurrent_Queue<pmt::pmt_t> *queue);

/*!
 * \brief This class implements a GNU Radio source block that delivers the
 * samples of a device opened through SoapySDR, with one output per RX channel.
 * The item type can be gr_complex, cshort or cbyte.
 */
class soapysdr_source : public gr::sync_block
{
public:
    ~soapysdr_source() override;

    bool start() override;
    bool stop() override;

    int work(int noutput_items,
        gr_vector_const_void_star &input_items,
        gr_vector_void_star &output_items) override;

private:
    friend soapysdr_source_sptr soapysdr_make_source_sptr(
        const Soapysdr_Source_Conf &conf,
        Concurrent_Queue<pmt::pmt_t> *queue);

    soapysdr_source(const Soapysdr_Source_Conf &conf, Concurrent_Queue<pmt::pmt_t> *queue);

    struct device_deleter
    {
        void operator()(SoapySDR::Device *device) const;
    };

    void open_device(const Soapysdr_Source_Conf &conf);
    void configure_device(const Soapysdr_Source_Conf &conf);
    void configure_channel(const Soapysdr_Channel_Conf &conf, double sample_rate);
    void setup_stream(const Soapysdr_Source_Conf &conf);
    void close_stream();
    void report_lost_samples(int error_code);
    int handle_no_samples();
    void request_receiver_stop();

    std::unique_ptr<SoapySDR::Device, device_deleter> device_;
    SoapySDR::Stream *stream_{nullptr};
    Concurrent_Queue<pmt::pmt_t> *queue_;
    std::chrono::steady_clock::time_point idle_since_;
    std::chrono::steady_clock::time_point last_report_;
    uint64_t lost_samples_events_{0};
    bool streaming_{false};
    bool idle_{false};
};


/** \} */
/** \} */
#endif  // GNSS_SDR_SOAPYSDR_SOURCE_H
