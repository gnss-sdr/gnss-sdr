/*!
 * \file fifo_reader.h
 *
 * \brief Header file to retrieve samples from an existing Unix FIFO
 * \author Malte Lenhart, 2021. malte.lenhart(at)mailbox.org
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

#ifndef GNSS_SDR_FIFO_READER_H_
#define GNSS_SDR_FIFO_READER_H_

#include "concurrent_queue.h"
#include "gnss_block_interface.h"
#include <gnuradio/sync_block.h>
#include <pmt/pmt.h>
#include <cstddef>
#include <string>
#include <vector>

/** \addtogroup Signal_Source
 * \{ */
/** \addtogroup Signal_Source_gnuradio_blocks
 * \{ */
class FifoReader : virtual public gr::sync_block
{
public:
    //! \brief static function to create a class instance
    using sptr = gnss_shared_ptr<FifoReader>;
    static sptr make(const std::string &file_name, const std::string &sample_type, Concurrent_Queue<pmt::pmt_t> *queue);

    ~FifoReader();

    //! opens the FIFO, without waiting for a writer
    bool start();

    //! closes the FIFO
    bool stop();

    // gnu radio work cycle function
    int work(int noutput_items,
        gr_vector_const_void_star &input_items,
        gr_vector_void_star &output_items);

private:
    enum class SampleType
    {
        ISHORT,
        IBYTE,
        GR_COMPLEX
    };

    //! \brief Constructor
    //! private constructor called by function make
    //! (gr handles this with public and private header pair)
    FifoReader(const std::string &file_name, const std::string &sample_type, Concurrent_Queue<pmt::pmt_t> *queue);

    //! writes the error in the log and tells the receiver to stop
    void stop_receiver(const std::string &action, int error_number) const;

    void close_fifo();

    const std::string file_name_;
    std::vector<char> buffer_;             // bytes read from the FIFO and not delivered yet
    Concurrent_Queue<pmt::pmt_t> *queue_;  // control queue of the receiver
    size_t bytes_per_sample_;
    size_t pending_bytes_;  // bytes of an unfinished sample at the start of buffer_
    int fd_;
    SampleType sample_type_;
};

/** \} */
/** \} */
#endif /* GNSS_SDR_FIFO_READER_H_ */
