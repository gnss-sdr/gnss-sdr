/*!
 * \file galileo_e5a_pcps_acquisition_gsoc2014_gensource_test.cc
 * \brief  This class implements an acquisition test for
 * GalileoE5a3msNoncoherentIQAcquisition class.
 * \author Marc Sales, 2014. marcsales92(at)gmail.com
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

#include "GNSS_MATH_CONSTANTS.h"
#include "acquisition_interface.h"
#include "concurrent_queue.h"
#include "fir_filter.h"
#include "galileo_e5_signal_replica.h"
#include "gen_signal_source.h"
#include "gnss_block_factory.h"
#include "gnss_block_interface.h"
#include "gnss_sdr_valve.h"
#include "gnss_synchro.h"
#include "in_memory_configuration.h"
#include "pass_through.h"
#include "signal_generator.h"
#include "signal_generator_c.h"
#include <gnuradio/analog/sig_source_waveform.h>
#include <gnuradio/blocks/file_source.h>
#include <gnuradio/blocks/null_sink.h>
#include <gnuradio/top_block.h>
#include <gtest/gtest.h>
#include <pmt/pmt.h>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <utility>
#include <vector>

#if HAS_GENERIC_LAMBDA
#else
#include <boost/bind/bind.hpp>
#endif

#ifdef GR_GREATER_38
#include <gnuradio/analog/sig_source.h>
#include <gnuradio/blocks/vector_source.h>
#else
#include <gnuradio/analog/sig_source_c.h>
#include <gnuradio/blocks/vector_source_c.h>
#endif

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

#if PMT_USES_BOOST_ANY
namespace wht = boost;
#else
namespace wht = std;
#endif

// ######## GNURADIO BLOCK MESSAGE RECEIVER #########
class GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx;

using GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx_sptr = gnss_shared_ptr<GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx>;

GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx_sptr GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx_make(Concurrent_Queue<int>& queue);


class GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx : public gr::block
{
private:
    friend GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx_sptr GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx_make(Concurrent_Queue<int>& queue);
    void msg_handler_channel_events(const pmt::pmt_t msg);
    explicit GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx(Concurrent_Queue<int>& queue);
    Concurrent_Queue<int>& channel_internal_queue;

public:
    int rx_message;
    ~GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx();  //!< Default destructor
};


GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx_sptr GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx_make(Concurrent_Queue<int>& queue)
{
    return GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx_sptr(new GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx(queue));
}


void GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx::msg_handler_channel_events(const pmt::pmt_t msg)
{
    try
        {
            int64_t message = pmt::to_long(std::move(msg));
            rx_message = message;
            channel_internal_queue.push(rx_message);
        }
    catch (const wht::bad_any_cast& e)
        {
            LOG(WARNING) << "msg_handler_channel_events Bad any_cast: " << e.what();
            rx_message = 0;
        }
}


GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx::GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx(Concurrent_Queue<int>& queue) : gr::block("GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx", gr::io_signature::make(0, 0, 0), gr::io_signature::make(0, 0, 0)), channel_internal_queue(queue)
{
    this->message_port_register_in(pmt::mp("events"));
    this->set_msg_handler(pmt::mp("events"),
#if HAS_GENERIC_LAMBDA
        [this](auto&& PH1) { msg_handler_channel_events(std::forward<decltype(PH1)>(PH1)); });
#else
#if USE_BOOST_BIND_PLACEHOLDERS
        boost::bind(&GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx::msg_handler_channel_events, this, boost::placeholders::_1));
#else
        boost::bind(&GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx::msg_handler_channel_events, this, _1));
#endif
#endif
    rx_message = 0;
}


GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx::~GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx() = default;


class GalileoE5aPcpsAcquisitionGSoC2014GensourceTest : public ::testing::Test
{
protected:
    GalileoE5aPcpsAcquisitionGSoC2014GensourceTest()
    {
        item_size = sizeof(gr_complex);
        stop = false;
        message = 0;
        gnss_synchro = Gnss_Synchro();
        init();
    }

    ~GalileoE5aPcpsAcquisitionGSoC2014GensourceTest() = default;

    void init();
    void config_1();
    void config_2();
    void config_3();
    std::vector<gr_complex> doppler_test_period(unsigned int sample_rate = 4000000);
    void connect_doppler_test(const std::vector<gr_complex>& samples);
    void search(int center, unsigned int bins, int expected_event);
    void start_queue();
    void wait_message();
    void process_message();
    void stop_queue();

    Concurrent_Queue<int> channel_internal_queue;
    std::shared_ptr<Concurrent_Queue<pmt::pmt_t>> queue;
    gr::top_block_sptr top_block;
    std::unique_ptr<AcquisitionInterface> acquisition;

    std::shared_ptr<InMemoryConfiguration> config;
    Gnss_Synchro gnss_synchro;
    size_t item_size;
    bool stop;
    int message;
    std::thread ch_thread;

    unsigned int integration_time_ms = 0;
    unsigned int fs_in = 0;

    double expected_delay_chips = 0.0;
    double expected_delay_sec = 0.0;
    double expected_doppler_hz = 0.0;
    double expected_delay_chips1 = 0.0;
    double expected_delay_sec1 = 0.0;
    double expected_doppler_hz1 = 0.0;
    double expected_delay_chips2 = 0.0;
    double expected_delay_sec2 = 0.0;
    double expected_doppler_hz2 = 0.0;
    double expected_delay_chips3 = 0.0;
    double expected_delay_sec3 = 0.0;
    double expected_doppler_hz3 = 0.0;
    float max_doppler_error_hz = 0.0;
    float max_delay_error_chips = 0.0;
    int CAF_window_hz = 0;
    int Zero_padding = 0;

    unsigned int num_of_realizations = 0;
    unsigned int realization_counter;
    unsigned int detection_counter;
    unsigned int correct_estimation_counter;
    unsigned int acquired_samples;
    unsigned int mean_acq_time_us;

    double mse_doppler;
    double mse_delay;

    double Pd;
    double Pfa_p;
    double Pfa_a;

    int sat = 0;
};


void GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::init()
{
    message = 0;
    realization_counter = 0;
    detection_counter = 0;
    correct_estimation_counter = 0;
    acquired_samples = 0;
    mse_doppler = 0;
    mse_delay = 0;
    mean_acq_time_us = 0;
    Pd = 0;
    Pfa_p = 0;
    Pfa_a = 0;
}


void GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::config_1()
{
    gnss_synchro.Channel_ID = 0;
    gnss_synchro.System = 'E';
    std::string signal = "5X";
    signal.copy(gnss_synchro.Signal, 2, 0);

    integration_time_ms = 1;
    fs_in = 32e6;

    expected_delay_chips = round(14000.0 * 10230000.0 / static_cast<double>(fs_in));
    expected_doppler_hz = 2800;
    expected_delay_sec = 94;
    CAF_window_hz = 0;
    Zero_padding = 0;

    max_doppler_error_hz = 2 / (3 * integration_time_ms * 1e-3);
    max_delay_error_chips = 0.50;

    num_of_realizations = 1;

    config = std::make_shared<InMemoryConfiguration>();

    config->set_property("Channel.signal", std::move(signal));
    config->set_property("GNSS-SDR.internal_fs_sps", std::to_string(fs_in));
    config->set_property("SignalSource.fs_hz", std::to_string(fs_in));
    config->set_property("SignalSource.item_type", "gr_complex");
    config->set_property("SignalSource.num_satellites", "1");
    config->set_property("SignalSource.system_0", "E");
    config->set_property("SignalSource.signal_0", "5X");
    config->set_property("SignalSource.PRN_0", "11");
    config->set_property("SignalSource.CN0_dB_0", "50");
    config->set_property("SignalSource.doppler_Hz_0", std::to_string(expected_doppler_hz));
    config->set_property("SignalSource.delay_chips_0", std::to_string(expected_delay_chips));
    config->set_property("SignalSource.delay_sec_0", std::to_string(expected_delay_sec));

    config->set_property("SignalSource.noise_flag", "false");
    config->set_property("SignalSource.data_flag", "false");
    config->set_property("SignalSource.BW_BB", "0.97");

    config->set_property("SignalSource.dump", "false");
    config->set_property("SignalSource.dump_filename", "./signal_source.dat");

    config->set_property("InputFilter.implementation", "Fir_Filter");
    config->set_property("InputFilter.input_item_type", "gr_complex");
    config->set_property("InputFilter.output_item_type", "gr_complex");
    config->set_property("InputFilter.taps_item_type", "float");
    config->set_property("InputFilter.number_of_taps", "11");
    config->set_property("InputFilter.number_of_bands", "2");
    config->set_property("InputFilter.band1_begin", "0.0");
    config->set_property("InputFilter.band1_end", "0.97");
    config->set_property("InputFilter.band2_begin", "0.98");
    config->set_property("InputFilter.band2_end", "1.0");
    config->set_property("InputFilter.ampl1_begin", "1.0");
    config->set_property("InputFilter.ampl1_end", "1.0");
    config->set_property("InputFilter.ampl2_begin", "0.0");
    config->set_property("InputFilter.ampl2_end", "0.0");
    config->set_property("InputFilter.band1_error", "1.0");
    config->set_property("InputFilter.band2_error", "1.0");
    config->set_property("InputFilter.filter_type", "bandpass");
    config->set_property("InputFilter.grid_density", "16");

    config->set_property("Acquisition_5X.implementation", "Galileo_E5a_Noncoherent_IQ_Acquisition_CAF");
    config->set_property("Acquisition_5X.item_type", "gr_complex");
    config->set_property("Acquisition_5X.coherent_integration_time_ms",
        std::to_string(integration_time_ms));
    config->set_property("Acquisition_5X.max_dwells", "1");
    config->set_property("Acquisition_5X.CAF_window_hz", std::to_string(CAF_window_hz));
    config->set_property("Acquisition_5X.Zero_padding", std::to_string(Zero_padding));
    config->set_property("Acquisition_5X.pfa", "0.003");
    config->set_property("Acquisition_5X.threshold", "0.0001");
    config->set_property("Acquisition_5X.doppler_max", "10000");
    config->set_property("Acquisition_5X.doppler_step", "250");
    config->set_property("Acquisition_5X.bit_transition_flag", "false");
    config->set_property("Acquisition_5X.dump", "false");
    config->set_property("SignalSource.dump_filename", "./acquisition.dat");
}


void GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::config_2()
{
    gnss_synchro.Channel_ID = 0;
    gnss_synchro.System = 'E';
    std::string signal = "5X";
    signal.copy(gnss_synchro.Signal, 2, 0);

    integration_time_ms = 3;

    fs_in = 12e6;

    expected_delay_chips = 1000;
    expected_doppler_hz = 250;
    max_doppler_error_hz = 2 / (3 * integration_time_ms * 1e-3);
    max_delay_error_chips = 0.50;

    num_of_realizations = 1;

    config = std::make_shared<InMemoryConfiguration>();

    config->set_property("GNSS-SDR.internal_fs_sps", std::to_string(fs_in));

    config->set_property("Acquisition_5X.implementation", "Galileo_E5a_PCPS_Acquisition");
    config->set_property("Acquisition_5X.item_type", "gr_complex");
    config->set_property("Acquisition_5X.coherent_integration_time_ms",
        std::to_string(integration_time_ms));
    config->set_property("Acquisition_5X.max_dwells", "1");
    config->set_property("Acquisition_5X.threshold", "0.1");
    config->set_property("Acquisition_5X.doppler_max", "10000");
    config->set_property("Acquisition_5X.doppler_step", "250");
    config->set_property("Acquisition_5X.bit_transition_flag", "false");
    config->set_property("Acquisition_5X.dump", "false");
    config->set_property("SignalSource.dump_filename", "./acquisition.dat");
}


void GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::config_3()
{
    gnss_synchro.Channel_ID = 0;
    gnss_synchro.System = 'E';
    // std::string signal = "5Q";
    std::string signal = "5X";
    signal.copy(gnss_synchro.Signal, 2, 0);

    integration_time_ms = 3;
    fs_in = 12e6;

    expected_delay_chips = 0;
    expected_delay_sec = 0;
    expected_doppler_hz = 0;
    expected_delay_chips1 = 6000;
    expected_delay_sec1 = 10;
    expected_doppler_hz1 = 700;
    expected_delay_chips2 = 9000;
    expected_delay_sec2 = 26;
    expected_doppler_hz2 = -1500;
    expected_delay_chips3 = 2000;
    expected_delay_sec3 = 77;
    expected_doppler_hz3 = 5000;

    max_doppler_error_hz = 2 / (3 * integration_time_ms * 1e-3);
    max_delay_error_chips = 0.50;

    num_of_realizations = 10;

    config = std::make_shared<InMemoryConfiguration>();

    config->set_property("GNSS-SDR.internal_fs_sps", std::to_string(fs_in));

    config->set_property("SignalSource.fs_hz", std::to_string(fs_in));

    config->set_property("SignalSource.item_type", "gr_complex");

    config->set_property("SignalSource.num_satellites", "4");

    config->set_property("SignalSource.system_0", "E");
    config->set_property("SignalSource.signal_0", "5X");
    config->set_property("SignalSource.PRN_0", "11");
    config->set_property("SignalSource.CN0_dB_0", "46");
    config->set_property("SignalSource.doppler_Hz_0", std::to_string(expected_doppler_hz));
    config->set_property("SignalSource.delay_chips_0", std::to_string(expected_delay_chips));
    config->set_property("SignalSource.delay_sec_0", std::to_string(expected_delay_sec));

    config->set_property("SignalSource.system_1", "E");
    config->set_property("SignalSource.signal_1", "5X");
    config->set_property("SignalSource.PRN_1", "12");
    config->set_property("SignalSource.CN0_dB_1", "46");
    config->set_property("SignalSource.doppler_Hz_1", std::to_string(expected_doppler_hz1));
    config->set_property("SignalSource.delay_chips_1", std::to_string(expected_delay_chips1));
    config->set_property("SignalSource.delay_sec_1", std::to_string(expected_delay_sec1));

    config->set_property("SignalSource.system_2", "E");
    config->set_property("SignalSource.signal_2", "5X");
    config->set_property("SignalSource.PRN_2", "19");
    config->set_property("SignalSource.CN0_dB_2", "43");
    config->set_property("SignalSource.doppler_Hz_2", std::to_string(expected_doppler_hz2));
    config->set_property("SignalSource.delay_chips_2", std::to_string(expected_delay_chips2));
    config->set_property("SignalSource.delay_sec_2", std::to_string(expected_delay_sec2));

    config->set_property("SignalSource.system_3", "E");
    config->set_property("SignalSource.signal_3", "5X");
    config->set_property("SignalSource.PRN_3", "20");
    config->set_property("SignalSource.CN0_dB_3", "39");
    config->set_property("SignalSource.doppler_Hz_3", std::to_string(expected_doppler_hz3));
    config->set_property("SignalSource.delay_chips_3", std::to_string(expected_delay_chips3));
    config->set_property("SignalSource.delay_sec_3", std::to_string(expected_delay_sec3));

    config->set_property("SignalSource.noise_flag", "true");
    config->set_property("SignalSource.data_flag", "true");
    config->set_property("SignalSource.BW_BB", "0.97");

    config->set_property("SignalSource.dump", "false");
    config->set_property("SignalSource.dump_filename", "./signal_source.dat");

    config->set_property("InputFilter.implementation", "Fir_Filter");
    config->set_property("InputFilter.input_item_type", "gr_complex");
    config->set_property("InputFilter.output_item_type", "gr_complex");
    config->set_property("InputFilter.taps_item_type", "float");
    config->set_property("InputFilter.number_of_taps", "11");
    config->set_property("InputFilter.number_of_bands", "2");
    config->set_property("InputFilter.band1_begin", "0.0");
    config->set_property("InputFilter.band1_end", "0.97");
    config->set_property("InputFilter.band2_begin", "0.98");
    config->set_property("InputFilter.band2_end", "1.0");
    config->set_property("InputFilter.ampl1_begin", "1.0");
    config->set_property("InputFilter.ampl1_end", "1.0");
    config->set_property("InputFilter.ampl2_begin", "0.0");
    config->set_property("InputFilter.ampl2_end", "0.0");
    config->set_property("InputFilter.band1_error", "1.0");
    config->set_property("InputFilter.band2_error", "1.0");
    config->set_property("InputFilter.filter_type", "bandpass");
    config->set_property("InputFilter.grid_density", "16");

    config->set_property("Acquisition_5X.item_type", "gr_complex");
    config->set_property("Acquisition_5X.coherent_integration_time_ms",
        std::to_string(integration_time_ms));
    config->set_property("Acquisition_5X.max_dwells", "1");
    config->set_property("Acquisition_5X.implementation", "Galileo_E5a_PCPS_Acquisition");
    config->set_property("Acquisition_5X.threshold", "0.5");
    config->set_property("Acquisition_5X.doppler_max", "10000");
    config->set_property("Acquisition_5X.doppler_step", "250");
    config->set_property("Acquisition_5X.bit_transition_flag", "false");
    config->set_property("Acquisition_5X.dump", "false");
    config->set_property("SignalSource.dump_filename", "./acquisition.dat");
}


void GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::start_queue()
{
    stop = false;
    ch_thread = std::thread(&GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::wait_message, this);
}


void GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::wait_message()
{
    std::chrono::time_point<std::chrono::system_clock> start, end;
    std::chrono::duration<double> elapsed_seconds(0);

    while (!stop)
        {
            start = std::chrono::system_clock::now();

            channel_internal_queue.wait_and_pop(message);

            end = std::chrono::system_clock::now();
            elapsed_seconds = end - start;

            mean_acq_time_us += elapsed_seconds.count() * 1e6;

            process_message();

            if (!stop)
                {
                    acquisition->reset();  // arm the next realization
                }
        }
}


void GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::process_message()
{
    if (message == 1)
        {
            double delay_error_chips = 0.0;
            double doppler_error_hz = 0.0;
            switch (sat)
                {
                case 0:
                    delay_error_chips = std::abs(static_cast<double>(expected_delay_chips) - (gnss_synchro.Acq_delay_samples - 5) * 10230.0 / (static_cast<double>(fs_in) * 1e-3));
                    doppler_error_hz = std::abs(expected_doppler_hz - gnss_synchro.Acq_doppler_hz);
                    break;
                case 1:
                    delay_error_chips = std::abs(static_cast<double>(expected_delay_chips1) - (gnss_synchro.Acq_delay_samples - 5) * 10230.0 / (static_cast<double>(fs_in) * 1e-3));
                    doppler_error_hz = std::abs(expected_doppler_hz1 - gnss_synchro.Acq_doppler_hz);
                    break;
                case 2:
                    delay_error_chips = std::abs(static_cast<double>(expected_delay_chips2) - (gnss_synchro.Acq_delay_samples - 5) * 10230.0 / (static_cast<double>(fs_in) * 1e-3));
                    doppler_error_hz = std::abs(expected_doppler_hz2 - gnss_synchro.Acq_doppler_hz);
                    break;
                case 3:
                    delay_error_chips = std::abs(static_cast<double>(expected_delay_chips3) - (gnss_synchro.Acq_delay_samples - 5) * 10230.0 / (static_cast<double>(fs_in) * 1e-3));
                    doppler_error_hz = std::abs(expected_doppler_hz3 - gnss_synchro.Acq_doppler_hz);
                    break;
                default:  // case 3
                    std::cout << "Error: message from unexpected acquisition channel\n";
                    break;
                }
            detection_counter++;

            // The term -5 is here to correct the additional delay introduced by the FIR filter
            /*
            double delay_error_chips = abs((double)expected_delay_chips - (double)(gnss_synchro.Acq_delay_samples-5)*10230.0/((double)fs_in*1e-3));
            double doppler_error_hz = abs(expected_doppler_hz - gnss_synchro.Acq_doppler_hz);
             */
            mse_delay += std::pow(delay_error_chips, 2);
            mse_doppler += std::pow(doppler_error_hz, 2);

            if ((delay_error_chips < max_delay_error_chips) && (doppler_error_hz < max_doppler_error_hz))
                {
                    correct_estimation_counter++;
                }
        }

    realization_counter++;

    // std::cout << correct_estimation_counter << "correct estimation counter\n";
    std::cout << "Progress: " << round(static_cast<float>(realization_counter / num_of_realizations * 100)) << "% \r" << std::flush;
    // std::cout << message << "message'\n'";
    if (realization_counter == num_of_realizations)
        {
            mse_delay /= num_of_realizations;
            mse_doppler /= num_of_realizations;

            Pd = static_cast<double>(correct_estimation_counter) / static_cast<double>(num_of_realizations);
            Pfa_a = static_cast<double>(detection_counter) / static_cast<double>(num_of_realizations);
            Pfa_p = static_cast<double>(detection_counter - correct_estimation_counter) / static_cast<double>(num_of_realizations);

            mean_acq_time_us /= num_of_realizations;

            stop_queue();
            top_block->stop();
        }
}


void GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::stop_queue()
{
    stop = true;
}


TEST_F(GalileoE5aPcpsAcquisitionGSoC2014GensourceTest, Instantiate)
{
    config_1();
    acquisition = block_factory::GetAcqBlock(config.get(), "Acquisition_5X", 1, 0);
}


TEST_F(GalileoE5aPcpsAcquisitionGSoC2014GensourceTest, ConnectAndRun)
{
    config_1();
    // int nsamples = floor(5*fs_in*integration_time_ms*1e-3);
    int nsamples = 21000 * 3;
    std::chrono::time_point<std::chrono::system_clock> start, end;
    std::chrono::duration<double> elapsed_seconds(0);
    acquisition = block_factory::GetAcqBlock(config.get(), "Acquisition_5X", 1, 0);
    auto msg_rx = GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx_make(channel_internal_queue);
    queue = std::make_shared<Concurrent_Queue<pmt::pmt_t>>();
    top_block = gr::make_top_block("Acquisition test");

    ASSERT_NO_THROW({
        acquisition->connect(top_block);
        auto source = gr::analog::sig_source_c::make(fs_in, gr::analog::GR_SIN_WAVE, 1000, 1, gr_complex(0));
        auto valve = gnss_sdr_make_valve(sizeof(gr_complex), nsamples, queue.get());
        top_block->connect(source, 0, valve, 0);
        top_block->connect(valve, 0, acquisition->get_left_block(), 0);
        top_block->msg_connect(acquisition->get_right_block(), pmt::mp("events"), msg_rx, pmt::mp("events"));
    }) << "Failure connecting the blocks of acquisition test.";

    EXPECT_NO_THROW({
        start = std::chrono::system_clock::now();
        top_block->run();  // Start threads and wait
        end = std::chrono::system_clock::now();
        elapsed_seconds = end - start;
    }) << "Failure running the top_block.";

    std::cout << "Processed " << nsamples << " samples in " << elapsed_seconds.count() * 1e6 << " microseconds\n";
}


std::vector<gr_complex> GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::doppler_test_period(unsigned int sample_rate)
{
    config_1();
    fs_in = sample_rate;
    gnss_synchro.PRN = 11;
    config->supersede_property("GNSS-SDR.internal_fs_sps", std::to_string(fs_in));
    config->supersede_property("Acquisition_5X.doppler_max", "2000");
    config->supersede_property("Acquisition_5X.doppler_step", "1000");
    config->supersede_property("Acquisition_5X.pfa", "0");
    config->supersede_property("Acquisition_5X.threshold", "0.4");
    const std::array<char, 3> signal = {{'5', 'X', '\0'}};
    std::vector<gr_complex> period(fs_in / 1000);
    galileo_e5_a_code_gen_complex_sampled(period, gnss_synchro.PRN, signal, fs_in, 0);
    return period;
}


void GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::connect_doppler_test(const std::vector<gr_complex>& samples)
{
    acquisition = block_factory::GetAcqBlock(config.get(), "Acquisition_5X", 1, 0);
    acquisition->set_channel(0);
    acquisition->set_gnss_synchro(&gnss_synchro);
    acquisition->set_local_code();
    auto source = gr::blocks::vector_source_c::make(samples, true);
    auto msg_rx = GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx_make(channel_internal_queue);
    top_block = gr::make_top_block("E5a Doppler assistance");
    acquisition->connect(top_block);
    top_block->connect(source, 0, acquisition->get_left_block(), 0);
    top_block->msg_connect(acquisition->get_right_block(), pmt::mp("events"), msg_rx, pmt::mp("events"));
}


void GalileoE5aPcpsAcquisitionGSoC2014GensourceTest::search(int center, unsigned int bins, int expected_event)
{
    SCOPED_TRACE(center);
    SCOPED_TRACE(bins);
    acquisition->set_doppler_center(center);
    acquisition->set_doppler_num_bins(bins);
    acquisition->reset();
    int event = 0;
    ASSERT_TRUE(channel_internal_queue.timed_wait_and_pop(event, 5000));
    EXPECT_EQ(event, expected_event);
    if (event == 1)
        {
            EXPECT_DOUBLE_EQ(gnss_synchro.Acq_doppler_hz, expected_doppler_hz);
            EXPECT_EQ(gnss_synchro.Acq_doppler_step, config->property("Acquisition_5X.doppler_step", 0U));
        }
}


TEST_F(GalileoE5aPcpsAcquisitionGSoC2014GensourceTest, AssistedDopplerAndFullGridRetry)
{
    // With one millisecond of coherent integration, a 1 kHz error puts
    // the correct code phase at a null. The period repeats without a phase jump.
    for (const int window_hz : {0, 2000})
        {
            SCOPED_TRACE(window_hz);
            auto period = doppler_test_period();
            const int doppler_hz = window_hz == 0 ? 5000 : -2000;
            expected_doppler_hz = doppler_hz;
            for (size_t i = 0; i < period.size(); ++i)
                {
                    const double phase = TWO_PI * doppler_hz * static_cast<double>(i) / fs_in;
                    period[i] *= gr_complex(static_cast<float>(std::cos(phase)), static_cast<float>(std::sin(phase)));
                }

            config->supersede_property("Acquisition_5X.CAF_window_hz", std::to_string(window_hz));
            connect_doppler_test(period);
            top_block->start();
            search(doppler_hz, 1, 1);
            search(doppler_hz + 1000, 1, 2);  // The adjacent bin must not compete.
            search(doppler_hz + 1000, 3, 1);
            search(doppler_hz - 1000, 2, 1);
            search(doppler_hz, 0, 1);              // Full width around the assisted center.
            search(0, 0, window_hz == 0 ? 2 : 1);  // Restore the original +/-2 kHz grid.
            top_block->stop();
            top_block->wait();
        }
}


TEST_F(GalileoE5aPcpsAcquisitionGSoC2014GensourceTest, CafAssistanceUsesTheInputSampleClock)
{
    // At 20 Msps a regular E5a PCPS search can decimate by two. CAF uses
    // the original sample rate for its replicas, wipeoffs and sample stamp.
    auto period = doppler_test_period(20000000);
    config->supersede_property("GNSS-SDR.use_acquisition_resampler", "true");
    const int center = 3000;
    for (size_t i = 0; i < period.size(); ++i)
        {
            period[i] *= std::polar(1.0F, static_cast<float>(TWO_PI * center * i / fs_in));
        }
    connect_doppler_test(period);
    EXPECT_EQ(acquisition->resampler_decimation(), 1U);
    acquisition->set_doppler_center(center);
    acquisition->set_doppler_num_bins(1);
    acquisition->reset();
    top_block->start();
    int event = 0;
    EXPECT_TRUE(channel_internal_queue.timed_wait_and_pop(event, 5000));
    top_block->stop();
    top_block->wait();
    ASSERT_EQ(event, 1);
    EXPECT_EQ(gnss_synchro.Acq_samplestamp_samples, period.size());
    EXPECT_DOUBLE_EQ(gnss_synchro.Acq_doppler_hz, center);
}


TEST_F(GalileoE5aPcpsAcquisitionGSoC2014GensourceTest, CafKeepsThePeakAtZeroDoppler)
{
    const auto period = doppler_test_period();
    expected_doppler_hz = 0.0;
    config->supersede_property("Acquisition_5X.CAF_window_hz", "2000");
    connect_doppler_test(period);
    top_block->start();
    // Move the same peak from the middle to either edge of the grid.
    search(0, 0, 1);
    search(-2000, 0, 1);
    search(2000, 0, 1);
    top_block->stop();
    top_block->wait();
}


TEST_F(GalileoE5aPcpsAcquisitionGSoC2014GensourceTest, CafKeepsPeakOnNarrowGrid)
{
    const auto period = doppler_test_period();
    expected_doppler_hz = 0.0;
    config->supersede_property("Acquisition_5X.doppler_step", "250");
    config->supersede_property("Acquisition_5X.CAF_window_hz", "3000");
    connect_doppler_test(period);
    top_block->start();
    // A truncated window can favor an edge over the true peak one bin away.
    search(0, 5, 1);
    search(250, 5, 1);
    search(-250, 5, 1);
    top_block->stop();
    top_block->wait();
}


TEST_F(GalileoE5aPcpsAcquisitionGSoC2014GensourceTest, CafKeepsDopplerOfWinningDwell)
{
    auto samples = doppler_test_period();
    const auto dwell = samples.size();
    samples.resize(2 * dwell);
    // The first dwell is at 0 Hz. Only half of the second dwell contains
    // the code, at 2 kHz, so its normalized peak is half as strong.
    for (size_t i = 0; i < dwell / 2; ++i)
        {
            samples[dwell + i] = samples[i] * std::polar(1.0F, static_cast<float>(TWO_PI * 2000.0 * i / fs_in));
        }
    config->supersede_property("Acquisition_5X.bit_transition_flag", "true");
    config->supersede_property("Acquisition_5X.max_dwells", "2");
    config->supersede_property("Acquisition_5X.CAF_window_hz", "2000");
    connect_doppler_test(samples);
    // Arm before starting the source to fix the first sample of each dwell.
    acquisition->set_doppler_center(1000);
    acquisition->set_doppler_num_bins(5);
    acquisition->reset();
    top_block->start();
    int event = 0;
    EXPECT_TRUE(channel_internal_queue.timed_wait_and_pop(event, 5000));
    top_block->stop();
    top_block->wait();
    ASSERT_EQ(event, 1);
    EXPECT_EQ(gnss_synchro.Acq_samplestamp_samples, dwell);
    EXPECT_DOUBLE_EQ(gnss_synchro.Acq_doppler_hz, 0.0);
}


TEST_F(GalileoE5aPcpsAcquisitionGSoC2014GensourceTest, AssistedDopplerUsesActiveCellCountForPfa)
{
    auto period = doppler_test_period();
    expected_doppler_hz = 0.0;
    config->supersede_property("Acquisition_5X.pfa", "0.007");

    // Seven samples with identical I and Q signs give a peak statistic
    // of 2 * 7 / 4000, between the one- and five-bin Pfa thresholds.
    int kept = 0;
    for (auto& sample : period)
        {
            if (kept < 7 && sample.real() == sample.imag())
                {
                    ++kept;
                }
            else
                {
                    sample = gr_complex(0.0F, 0.0F);
                }
        }
    ASSERT_EQ(kept, 7);
    connect_doppler_test(period);
    top_block->start();
    search(0, 1, 1);
    search(0, 0, 2);
    top_block->stop();
    top_block->wait();
}


TEST_F(GalileoE5aPcpsAcquisitionGSoC2014GensourceTest, ValidationOfSIM)
{
    config_1();
    queue = std::make_shared<Concurrent_Queue<pmt::pmt_t>>();
    top_block = gr::make_top_block("Acquisition test");
    acquisition = block_factory::GetAcqBlock(config.get(), "Acquisition_5X", 1, 0);
    auto msg_rx = GalileoE5aPcpsAcquisitionGSoC2014GensourceTest_msg_rx_make(channel_internal_queue);

    ASSERT_NO_THROW({
        acquisition->set_channel(0);
    }) << "Failure setting channel.";

    ASSERT_NO_THROW({
        acquisition->set_gnss_synchro(&gnss_synchro);
    }) << "Failure setting gnss_synchro.";

    ASSERT_NO_THROW({
        acquisition->connect(top_block);
    }) << "Failure connecting acquisition to the top_block.";

    // USING THE SIGNAL GENERATOR

    ASSERT_NO_THROW({
        std::shared_ptr<GNSSBlockInterface> signal_generator = std::make_shared<SignalGenerator>(config.get(), "SignalSource", 0, 1, queue.get());
        std::shared_ptr<GNSSBlockInterface> filter = std::make_shared<FirFilter>(config.get(), "InputFilter", 1, 1);
        std::shared_ptr<GNSSBlockInterface> signal_source = std::make_shared<GenSignalSource>(signal_generator, filter, "SignalSource", queue.get());
        filter->connect(top_block);
        signal_source->connect(top_block);
        top_block->connect(signal_source->get_right_block(), 0, acquisition->get_left_block(), 0);
        top_block->msg_connect(acquisition->get_right_block(), pmt::mp("events"), msg_rx, pmt::mp("events"));
    }) << "Failure connecting the blocks of acquisition test.";

    acquisition->reset();

    // i = 0 --> satellite in acquisition is visible
    // i = 1 --> satellite in acquisition is not visible
    for (unsigned int i = 0; i < 1; i++)
        {
            init();

            switch (i)
                {
                case 0:
                    {
                        gnss_synchro.PRN = 11;  // present
                        break;
                    }
                case 1:
                    {
                        gnss_synchro.PRN = 19;  // not present
                        break;
                    }
                }

            acquisition->set_gnss_synchro(&gnss_synchro);
            acquisition->set_local_code();
            acquisition->reset();
            start_queue();

            EXPECT_NO_THROW({
                top_block->run();  // Start threads and wait
            }) << "Failure running the top_block.";

            ch_thread.join();

            if (i == 0)
                {
                    EXPECT_EQ(1, message) << "Acquisition failure. Expected message: 1=ACQ SUCCESS.";
                    if (message == 1)
                        {
                            // std::cout << gnss_synchro.Acq_delay_samples << "acq delay'\n'";
                            // std::cout << gnss_synchro.Acq_doppler_hz << "acq doppler'\n'";
                            EXPECT_EQ(static_cast<unsigned int>(1), correct_estimation_counter) << "Acquisition failure. Incorrect parameters estimation.";
                        }
                }
            else if (i == 1)
                {
                    EXPECT_EQ(2, message) << "Acquisition failure. Expected message: 2=ACQ FAIL.";
                }
        }
}
