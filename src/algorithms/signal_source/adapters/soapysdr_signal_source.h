/*!
 * \file soapysdr_signal_source.h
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

#ifndef GNSS_SDR_SOAPYSDR_SIGNAL_SOURCE_H
#define GNSS_SDR_SOAPYSDR_SIGNAL_SOURCE_H

#include "concurrent_queue.h"
#include "signal_source_base.h"
#include "soapysdr_source.h"
#include <gnuradio/blocks/file_sink.h>
#include <pmt/pmt.h>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

/** \addtogroup Signal_Source
 * \{ */
/** \addtogroup Signal_Source_adapters
 * \{ */


class ConfigurationInterface;

/*!
 * \brief This class instantiates a signal source that reads samples from an
 * RF front-end through SoapySDR, with one output per RF channel.
 */
class SoapysdrSignalSource : public SignalSourceBase
{
public:
    SoapysdrSignalSource(const ConfigurationInterface* configuration,
        const std::string& role, unsigned int in_stream,
        unsigned int out_stream, Concurrent_Queue<pmt::pmt_t>* queue);

    ~SoapysdrSignalSource() = default;

    inline size_t item_size() override
    {
        return item_size_;
    }

    void connect(gr::top_block_sptr top_block) override;
    void disconnect(gr::top_block_sptr top_block) override;
    gr::basic_block_sptr get_left_block() override;
    gr::basic_block_sptr get_right_block() override;
    gr::basic_block_sptr get_right_block(int RF_channel) override;

private:
    soapysdr_source_sptr soapysdr_source_;
    std::vector<gnss_shared_ptr<gr::block>> valve_;
    std::vector<gr::blocks::file_sink::sptr> file_sink_;
    std::vector<std::string> dump_filename_;

    std::string item_type_;

    size_t item_size_;
    int64_t samples_;

    unsigned int in_stream_;
    unsigned int out_stream_;
    int RF_channels_;

    bool dump_;
};


/** \} */
/** \} */
#endif  // GNSS_SDR_SOAPYSDR_SIGNAL_SOURCE_H
