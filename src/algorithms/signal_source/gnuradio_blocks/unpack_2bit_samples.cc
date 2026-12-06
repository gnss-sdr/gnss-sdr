/*!
 * \file unpack_2bit_samples.cc
 *
 * \brief Unpacks 2 bit samples that have been packed into bytes or shorts
 * \author Cillian O'Driscoll cillian.odriscoll (at) gmail.com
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


#include "unpack_2bit_samples.h"
#include <gnuradio/io_signature.h>
#include <utility>  // for std::swap

namespace
{
// Value of the two bits b1 b0 of a sample: 00 -> +1, 01 -> +3, 10 -> -3, 11 -> -1
const std::array<int8_t, 4> TWO_BIT_VALUES = {{1, 3, -3, -1}};
}  // namespace


unpack_2bit_samples_sptr make_unpack_2bit_samples(bool big_endian_bytes,
    size_t item_size,
    bool big_endian_items,
    bool reverse_interleaving)
{
    return unpack_2bit_samples_sptr(
        new unpack_2bit_samples(big_endian_bytes,
            item_size,
            big_endian_items,
            reverse_interleaving));
}


unpack_2bit_samples::unpack_2bit_samples(bool big_endian_bytes,
    size_t item_size,
    bool big_endian_items,
    bool reverse_interleaving)
    : sync_interpolator("unpack_2bit_samples",
          gr::io_signature::make(1, 1, item_size),
          gr::io_signature::make(1, 1, sizeof(char)),
          4 * item_size),  // we make 4 bytes out for every byte in
      samples_of_byte_(),
      item_size_(item_size),
      // The input is the stream of bytes of the file, whatever the endianness
      // of this machine: the bytes of a big-endian item are taken in reverse
      // order, so that its least significant byte comes first.
      swap_endian_items_((item_size > 1) && big_endian_items)
{
    // Position in the byte of the four samples, in output order. Big endian:
    // the most significant two bits are the first sample.
    std::array<unsigned int, 4> shift = {{0, 2, 4, 6}};
    if (big_endian_bytes)
        {
            shift = {{6, 4, 2, 0}};
        }
    if (reverse_interleaving)
        {
            // the second sample of each pair goes first
            std::swap(shift[0], shift[1]);
            std::swap(shift[2], shift[3]);
        }
    for (size_t byte = 0; byte < samples_of_byte_.size(); ++byte)
        {
            for (size_t k = 0; k < shift.size(); ++k)
                {
                    samples_of_byte_[byte][k] = TWO_BIT_VALUES[(byte >> shift[k]) & 0x03U];
                }
        }
}


int unpack_2bit_samples::work(int noutput_items,
    gr_vector_const_void_star &input_items,
    gr_vector_void_star &output_items)
{
    auto const *in = reinterpret_cast<uint8_t const *>(input_items[0]);
    auto *out = reinterpret_cast<int8_t *>(output_items[0]);

    const size_t ninput_bytes = static_cast<size_t>(noutput_items) / 4;
    size_t n = 0;

    if (swap_endian_items_)
        {
            const size_t ninput_items = ninput_bytes / item_size_;
            for (size_t i = 0; i < ninput_items; ++i)
                {
                    // from the last byte of the item to the first one
                    for (size_t k = item_size_; k > 0; --k)
                        {
                            const auto &samples = samples_of_byte_[in[i * item_size_ + k - 1]];
                            out[n++] = samples[0];
                            out[n++] = samples[1];
                            out[n++] = samples[2];
                            out[n++] = samples[3];
                        }
                }
        }
    else
        {
            for (size_t i = 0; i < ninput_bytes; ++i)
                {
                    // Read packed input sample (1 byte = 4 samples)
                    const auto &samples = samples_of_byte_[in[i]];
                    out[n++] = samples[0];
                    out[n++] = samples[1];
                    out[n++] = samples[2];
                    out[n++] = samples[3];
                }
        }

    return noutput_items;
}
