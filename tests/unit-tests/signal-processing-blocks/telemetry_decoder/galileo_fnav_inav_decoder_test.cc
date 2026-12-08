/*!
 * \file galileo_fnav_inav_decoder_test.cc
 * \brief  This class implements the unit test for the Galileo FNAV and INAV frames
 *  according to the Galileo ICD
 * \author Javier Arribas, 2018. jarribas(at)cttc.es
 *
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * Copyright (C) 2012-2020  (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */

#include "Galileo_CNAV.h"
#include "galileo_fnav_message.h"
#include "galileo_has_page.h"
#include "galileo_inav_message.h"
#include "galileo_telemetry_decoder_gs.h"
#include "gnss_sdr_make_unique.h"  // for std::make_unique in C++11
#include "gnss_synchro.h"
#include "tlm_conf.h"
#include "viterbi_decoder.h"
#include <boost/crc.hpp>
#include <boost/dynamic_bitset.hpp>
#include <gnuradio/io_signature.h>
#include <gnuradio/sync_block.h>
#include <gnuradio/top_block.h>
#include <gtest/gtest.h>
#include <pmt/pmt.h>
#include <algorithm>  // for copy
#include <array>
#include <atomic>
#include <bitset>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iterator>  // for std::back_inserter
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

#if HAS_GENERIC_LAMBDA
#else
#include <boost/bind/bind.hpp>
#endif

#if PMT_USES_BOOST_ANY
#include <boost/any.hpp>
namespace wht = boost;
#else
#include <any>
namespace wht = std;
#endif


namespace
{
constexpr uint64_t FNAV_TEST_SAMPLES_PER_SYMBOL = 20;


class GalileoFnavTestSource : public gr::sync_block
{
public:
    explicit GalileoFnavTestSource(const std::vector<float>& symbols, const std::string& signal = "5X", int64_t fs = 1000)
        : gr::sync_block("galileo_fnav_test_source",
              gr::io_signature::make(0, 0, 0),
              gr::io_signature::make(1, 1, sizeof(Gnss_Synchro))),
          d_symbols(symbols),
          d_signal(signal),
          d_fs(fs)
    {
    }

    int work(int noutput_items, gr_vector_const_void_star&, gr_vector_void_star& output_items) override
    {
        if (d_offset == d_symbols.size())
            {
                return WORK_DONE;
            }
        auto* out = static_cast<Gnss_Synchro*>(output_items[0]);
        const int count = static_cast<int>(std::min(static_cast<size_t>(noutput_items), d_symbols.size() - d_offset));
        for (int i = 0; i < count; ++i)
            {
                out[i] = Gnss_Synchro{};
                out[i].System = 'E';
                out[i].Signal[0] = d_signal[0];
                out[i].Signal[1] = d_signal[1];
                out[i].PRN = 1;
                out[i].Prompt_I = d_symbols[d_offset++];
                out[i].CN0_dB_hz = 50.0;
                out[i].fs = d_fs;
                out[i].Tracking_sample_counter = d_offset * FNAV_TEST_SAMPLES_PER_SYMBOL;
                out[i].Flag_valid_symbol_output = true;
                out[i].correlation_length_ms = d_signal == "1B" ? 4 : (d_signal == "E6" ? 1 : 20);
            }
        return count;
    }

private:
    const std::vector<float> d_symbols;
    const std::string d_signal;
    const int64_t d_fs;
    size_t d_offset{0};
};


// Collects the HAS pages that the E6 telemetry decoder publishes
class GalileoHasPageTestSink : public gr::block
{
public:
    GalileoHasPageTestSink()
        : gr::block("galileo_has_page_test_sink",
              gr::io_signature::make(0, 0, 0),
              gr::io_signature::make(0, 0, 0))
    {
        this->message_port_register_in(pmt::mp("E6_HAS_from_TLM"));
        this->set_msg_handler(pmt::mp("E6_HAS_from_TLM"),
#if HAS_GENERIC_LAMBDA
            [this](auto&& PH1) { msg_handler_has_page(PH1); });
#else
#if USE_BOOST_BIND_PLACEHOLDERS
            boost::bind(&GalileoHasPageTestSink::msg_handler_has_page, this, boost::placeholders::_1));
#else
            boost::bind(&GalileoHasPageTestSink::msg_handler_has_page, this, _1));
#endif
#endif
    }

    std::vector<Galileo_HAS_page> pages() const
    {
        std::lock_guard<std::mutex> lock(d_mutex);
        return d_pages;
    }

private:
    void msg_handler_has_page(const pmt::pmt_t& msg)
    {
        const auto page = wht::any_cast<std::shared_ptr<Galileo_HAS_page>>(pmt::any_ref(msg));
        std::lock_guard<std::mutex> lock(d_mutex);
        d_pages.push_back(*page);
    }

    mutable std::mutex d_mutex;
    std::vector<Galileo_HAS_page> d_pages;
};


class GalileoFnavTestSink : public gr::sync_block
{
public:
    GalileoFnavTestSink()
        : gr::sync_block("galileo_fnav_test_sink",
              gr::io_signature::make(1, 1, sizeof(Gnss_Synchro)),
              gr::io_signature::make(0, 0, 0))
    {
    }

    int work(int noutput_items, gr_vector_const_void_star& input_items, gr_vector_void_star&) override
    {
        const auto* in = static_cast<const Gnss_Synchro*>(input_items[0]);
        // the decoder also forwards the symbols that precede a valid word
        for (int i = 0; i < noutput_items && d_first_symbol == 0; i++)
            {
                if (in[i].Flag_valid_word)
                    {
                        d_first_symbol = in[i].Tracking_sample_counter / FNAV_TEST_SAMPLES_PER_SYMBOL;
                    }
            }
        for (int i = 0; i < noutput_items; i++)
            {
                if (in[i].Flag_valid_word)
                    {
                        d_valid_words++;
                        if (in[i].Flag_PLL_180_deg_phase_locked)
                            {
                                d_inverted_valid_words++;
                                const uint64_t symbol = in[i].Tracking_sample_counter / FNAV_TEST_SAMPLES_PER_SYMBOL;
                                if (d_first_inverted == 0)
                                    {
                                        d_first_inverted = symbol;
                                    }
                                d_last_inverted = symbol;
                            }
                    }
            }
        return noutput_items;
    }

    // 1-based index of the first input symbol for which the decoder delivered
    // a valid word, or 0 if it never did
    uint64_t first_symbol() const
    {
        return d_first_symbol;
    }

    // output symbols with a valid word, and those flagged with a 180 deg carrier phase
    uint64_t valid_words() const
    {
        return d_valid_words;
    }

    uint64_t inverted_valid_words() const
    {
        return d_inverted_valid_words;
    }

    // 1-based indexes of the first and last flagged output symbols, 0 if none
    uint64_t first_inverted() const
    {
        return d_first_inverted;
    }

    uint64_t last_inverted() const
    {
        return d_last_inverted;
    }

private:
    std::atomic<uint64_t> d_first_symbol{0};
    std::atomic<uint64_t> d_valid_words{0};
    std::atomic<uint64_t> d_inverted_valid_words{0};
    std::atomic<uint64_t> d_first_inverted{0};
    std::atomic<uint64_t> d_last_inverted{0};
};


using CRC_Galileo_test_type = boost::crc_optimal<24, 0x1864CFBU, 0x0, 0x0, false, false>;


std::string to_bit_string(uint32_t value, size_t width)
{
    std::string bits(width, '0');
    for (size_t i = 0; i < width; i++)
        {
            if ((value & (uint32_t{1} << (width - i - 1))) != 0)
                {
                    bits[i] = '1';
                }
        }
    return bits;
}


// CRC-24Q of the first frame_bits bits of crc_data, padded with zeros at
// the start to whole bytes as the Galileo decoders do
uint32_t compute_galileo_crc(const std::string& crc_data, size_t frame_bits)
{
    CRC_Galileo_test_type CRC_Galileo;
    const boost::dynamic_bitset<unsigned char> frame(crc_data.substr(0, frame_bits));

    std::vector<unsigned char> bytes;
    boost::to_block_range(frame, std::back_inserter(bytes));
    std::reverse(bytes.begin(), bytes.end());

    CRC_Galileo.process_bytes(bytes.data(), bytes.size());
    return CRC_Galileo.checksum();
}


// Pseudo-random HAS message bits of a C/NAV page
std::string cnav_has_message_bits(uint32_t page_id)
{
    std::string bits;
    uint32_t state = page_id;
    for (int32_t i = 0; i < GALILEO_CNAV_MESSAGE_BITS_PER_PAGE; i++)
        {
            state = state * 1664525U + 1013904223U;
            bits.push_back((state >> 31U) != 0 ? '1' : '0');
        }
    return bits;
}


// Galileo E6-B C/NAV page without its preamble (HAS SIS ICD 1.0 Table 5):
// reserved bits, a HAS page in operational mode (header of Table 7 and
// the message bits of cnav_has_message_bits()), CRC and tail bits
std::string build_cnav_has_page(uint32_t message_id, uint32_t message_size, uint32_t page_id)
{
    std::string bits(GALILEO_CNAV_PAGE_RESERVED_BITS, '0');
    bits += to_bit_string(1U, 2);  // HAS status: operational mode
    bits += to_bit_string(0U, 2);  // reserved
    bits += to_bit_string(1U, 2);  // message type: MT1
    bits += to_bit_string(message_id, 5);
    bits += to_bit_string(message_size - 1U, 5);
    bits += to_bit_string(page_id, 8);
    bits += cnav_has_message_bits(page_id);
    bits += to_bit_string(compute_galileo_crc(bits, GALILEO_CNAV_BITS_FOR_CRC), GALILEO_CNAV_CRC_LENGTH);
    bits.append(6, '0');
    return bits;
}


std::pair<std::string, std::string> build_inav_page_from_data(const std::string& data_jk, char page_type, const std::string& osnma_sis)
{
    std::string even_page;
    even_page.reserve(114);
    even_page.push_back('0');
    even_page.push_back(page_type);
    even_page += data_jk.substr(0, 112);

    std::string odd_page_without_crc;
    odd_page_without_crc.reserve(82);
    odd_page_without_crc.push_back('1');
    odd_page_without_crc.push_back(page_type);
    odd_page_without_crc += data_jk.substr(112, 16);
    odd_page_without_crc += osnma_sis;
    odd_page_without_crc.append(22, '0');  // SAR
    odd_page_without_crc.append(2, '0');   // Spare

    const std::string crc_data = even_page + odd_page_without_crc;
    const uint32_t crc = compute_galileo_crc(crc_data, GALILEO_DATA_FRAME_BITS);

    std::string odd_page = odd_page_without_crc + to_bit_string(crc, 24);
    odd_page.append(8, '0');  // Reserved 2
    odd_page.append(6, '0');  // Tail

    return std::make_pair(even_page, odd_page);
}


std::pair<std::string, std::string> build_inav_page(uint8_t word_type, char page_type, const std::string& osnma_sis)
{
    std::string data_jk = to_bit_string(word_type, 6);
    data_jk.append(122, '0');
    return build_inav_page_from_data(data_jk, page_type, osnma_sis);
}


void set_inav_field(std::string& data_jk, const std::vector<std::pair<int32_t, int32_t>>& field, uint32_t value)
{
    const auto& range = field.front();
    data_jk.replace(static_cast<size_t>(range.first - 1), static_cast<size_t>(range.second), to_bit_string(value, static_cast<size_t>(range.second)));
}


std::string build_ggto_word(uint32_t a0g, uint32_t a1g, uint32_t t0g, uint32_t wn0g)
{
    std::string data_jk(128, '0');
    set_inav_field(data_jk, PAGE_TYPE_BIT, 10U);
    set_inav_field(data_jk, A_0_G_10_BIT, a0g);
    set_inav_field(data_jk, A_1_G_10_BIT, a1g);
    set_inav_field(data_jk, T_0_G_10_BIT, t0g);
    set_inav_field(data_jk, WN_0_G_10_BIT, wn0g);
    return data_jk;
}


std::string build_osnma_sis(uint8_t hkroot, uint32_t mack)
{
    return to_bit_string(hkroot, 8) + to_bit_string(mack, 32);
}


void feed_inav_page(Galileo_Inav_Message& decoder, uint8_t word_type, char page_type, const std::string& osnma_sis)
{
    const auto page = build_inav_page(word_type, page_type, osnma_sis);
    decoder.split_page(page.first, 0);
    decoder.split_page(page.second, 1);
}


void feed_inav_data_page(Galileo_Inav_Message& decoder, const std::string& data_jk)
{
    const auto page = build_inav_page_from_data(data_jk, '0', std::string(40, '0'));
    decoder.split_page(page.first, 0);
    decoder.split_page(page.second, 1);
}


OSNMA_msg decode_osnma_page(uint8_t word_type, char page_type, const std::string& osnma_sis)
{
    Galileo_Inav_Message decoder;
    feed_inav_page(decoder, word_type, page_type, osnma_sis);
    return decoder.get_osnma_msg();
}
}  // namespace


TEST(Galileo_INAV_Message_Test, GgtoAllOnesEncodingIsUnavailable)
{
    Galileo_Inav_Message decoder;
    feed_inav_data_page(decoder, build_ggto_word(0xFFFFU, 0x0FFFU, 0x00FFU, 0x003FU));

    ASSERT_TRUE(decoder.get_flag_CRC_test());
    EXPECT_FALSE(decoder.get_flag_GGTO());
    EXPECT_FALSE(decoder.get_utc_model().flag_GGTO);
}


TEST(Galileo_INAV_Message_Test, GgtoUnavailableRequiresAllFourAllOnesFields)
{
    const std::array<std::array<uint32_t, 4>, 4> available_encodings{{
        {{0xFFFEU, 0x0FFFU, 0x00FFU, 0x003FU}},
        {{0xFFFFU, 0x0FFEU, 0x00FFU, 0x003FU}},
        {{0xFFFFU, 0x0FFFU, 0x00FEU, 0x003FU}},
        {{0xFFFFU, 0x0FFFU, 0x00FFU, 0x003EU}},
    }};

    for (size_t i = 0; i < available_encodings.size(); ++i)
        {
            SCOPED_TRACE(i);
            Galileo_Inav_Message decoder;
            const auto& fields = available_encodings[i];
            feed_inav_data_page(decoder, build_ggto_word(fields[0], fields[1], fields[2], fields[3]));

            ASSERT_TRUE(decoder.get_flag_CRC_test());
            EXPECT_TRUE(decoder.get_flag_GGTO());
            EXPECT_TRUE(decoder.get_utc_model().flag_GGTO);
        }
}


class Galileo_FNAV_INAV_test : public ::testing::Test
{
public:
    Galileo_FNAV_INAV_test()
    {
        viterbi_fnav = std::make_unique<Viterbi_Decoder>(KK, nn, ((488 / nn) - mm), g_encoder);
        viterbi_inav = std::make_unique<Viterbi_Decoder>(KK, nn, ((240 / nn) - mm), g_encoder);
        flag_even_word_arrived = 0;
    }

    ~Galileo_FNAV_INAV_test() = default;

    Galileo_Inav_Message INAV_decoder;
    Galileo_Fnav_Message FNAV_decoder;
    const int32_t nn = 2;  // Coding rate 1/n
    const int32_t KK = 7;  // Constraint Length
    const int32_t mm = KK - 1;
    const std::array<int32_t, 2> g_encoder{{121, 91}};
    std::unique_ptr<Viterbi_Decoder> viterbi_fnav;
    std::unique_ptr<Viterbi_Decoder> viterbi_inav;
    int32_t flag_even_word_arrived;

    void deinterleaver(int32_t rows, int32_t cols, const float* in, float* out)
    {
        for (int32_t r = 0; r < rows; r++)
            {
                for (int32_t c = 0; c < cols; c++)
                    {
                        out[c * rows + r] = in[r * cols + c];
                    }
            }
    }

    bool decode_INAV_word(float* page_part_symbols, int32_t frame_length)
    {
        // 1. De-interleave
        std::vector<float> page_part_symbols_deint = std::vector<float>(frame_length / 2);
        std::copy(&page_part_symbols[0], &page_part_symbols[frame_length / 2], std::back_inserter(page_part_symbols_deint));
        deinterleaver(GALILEO_INAV_INTERLEAVER_ROWS, GALILEO_INAV_INTERLEAVER_COLS, page_part_symbols, page_part_symbols_deint.data());

        // 2. Viterbi decoder
        // 2.1 Take into account the NOT gate in G2 polynomial (Galileo ICD Figure 13, FEC encoder)
        // 2.2 Take into account the possible inversion of the polarity due to PLL lock at 180º
        for (int32_t i = 0; i < frame_length; i++)
            {
                if ((i + 1) % 2 == 0)
                    {
                        page_part_symbols_deint[i] = -page_part_symbols_deint[i];
                    }
            }

        std::vector<int32_t> page_part_bits = std::vector<int32_t>(frame_length / 2);
        viterbi_inav->decode(page_part_bits, page_part_symbols_deint);

        // 3. Call the Galileo page decoder
        std::string page_String;
        for (int32_t i = 0; i < (frame_length / 2); i++)
            {
                if (page_part_bits[i] > 0)
                    {
                        page_String.push_back('1');
                    }
                else
                    {
                        page_String.push_back('0');
                    }
            }

        bool crc_ok = false;
        if (page_part_bits[0] == 1)
            {
                // DECODE COMPLETE WORD (even + odd) and TEST CRC
                INAV_decoder.split_page(std::move(page_String), flag_even_word_arrived);
                if (INAV_decoder.get_flag_CRC_test() == true)
                    {
                        crc_ok = true;
                    }
                flag_even_word_arrived = 0;
            }
        else
            {
                // STORE HALF WORD (even page)
                INAV_decoder.split_page(page_String.c_str(), flag_even_word_arrived);
                flag_even_word_arrived = 1;
            }
        return crc_ok;
    }

    std::vector<float> fnav_frame() const
    {
        // FNAV FULLY ENCODED FRAME
        return {-1, 1, -1, -1, 1, -1, 1, 1, 1, -1, -1, 1, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
            1, -1, -1, 1, -1, -1, 1, 1, 1, -1, 1, -1, 1, 1, -1, 1, -1, -1, -1, -1, 1, -1, -1, 1, -1, -1, -1, -1, 1, 1, 1, 1, 1, 1,
            -1, 1, -1, 1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, -1, 1, 1, -1, 1, -1, 1, -1,
            -1, 1, 1, -1, 1, 1, 1, 1, -1, 1, 1, 1, -1, 1, -1, 1, 1, -1, 1, -1, 1, 1, -1, 1, 1, 1, -1, -1, 1, 1, -1, -1, -1, -1,
            -1, -1, -1, -1, 1, 1, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 1, -1, 1, 1, 1, 1, -1, -1, -1, -1, -1, 1, 1,
            -1, -1, -1, 1, -1, -1, -1, -1, -1, 1, -1, 1, 1, 1, 1, 1, -1, -1, 1, -1, -1, 1, 1, 1, 1, -1, -1, -1, -1, 1, -1, -1, -1,
            -1, 1, -1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, -1, 1, 1, -1, -1, -1, -1, -1, 1, -1, -1, 1, 1, 1, 1, 1, 1, -1,
            -1, 1, -1, 1, -1, -1, 1, -1, 1, -1, -1, -1, -1, 1, -1, 1, 1, -1, 1, -1, -1, -1, 1, -1, 1, 1, -1, -1, -1, -1, -1, -1, -1,
            -1, -1, -1, -1, -1, -1, -1, -1, 1, 1, 1, -1, 1, -1, -1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, -1, -1, 1, -1, 1, -1, 1, 1, -1,
            1, -1, 1, 1, -1, -1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1, -1, 1, -1, -1, -1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, -1,
            -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, -1, 1, 1, -1, -1, 1, 1, 1, 1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, -1, 1, -1, -1, -1, 1,
            1, -1, 1, -1, -1, 1, 1, -1, -1, -1, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 1, -1, 1, 1, 1, -1,
            -1, 1, -1, -1, -1, -1, 1, -1, -1, -1, -1, 1, 1, 1, -1, 1, -1, 1, -1, 1, 1, -1, -1, 1, -1, -1, 1, -1, 1, 1, 1, 1, -1, -1, 1,
            1, -1, -1, -1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, -1, 1, -1, -1, -1, 1, 1, 1, -1, 1, 1, 1, 1, -1, -1, -1, 1, 1, 1, 1, 1,
            1, -1, 1, -1, -1, 1, 1, 1, -1, -1, 1, -1, 1, 1};
    }

    gnss_shared_ptr<GalileoFnavTestSink> run_fnav_decoder(const std::vector<float>& symbols,
        galileo_telemetry_decoder_gs_sptr decoder = {}) const
    {
        if (!decoder)
            {
                Tlm_Conf conf;
                decoder = galileo_make_telemetry_decoder_gs(conf, 2);
                decoder->set_satellite(Gnss_Satellite("Galileo", 1));
            }
        gnss_shared_ptr<GalileoFnavTestSource> source(new GalileoFnavTestSource(symbols));
        gnss_shared_ptr<GalileoFnavTestSink> sink(new GalileoFnavTestSink());
        auto flowgraph = gr::make_top_block("galileo_fnav_sync_test");
        flowgraph->connect(source, 0, decoder, 0);
        flowgraph->connect(decoder, 0, sink, 0);
        flowgraph->run();
        return sink;
    }

    std::vector<float> fnav_symbols(int pages) const
    {
        const auto preamble = fnav_preamble();
        const auto payload = fnav_frame();
        std::vector<float> symbols;
        for (int page = 0; page < pages; ++page)
            {
                symbols.insert(symbols.end(), preamble.begin(), preamble.end());
                symbols.insert(symbols.end(), payload.begin(), payload.end());
            }
        return symbols;
    }

    uint64_t run_fnav(const std::vector<float>& symbols) const
    {
        return run_fnav_decoder(symbols)->nitems_read(0);
    }

    uint64_t first_valid_fnav_symbol(const std::vector<float>& symbols) const
    {
        return run_fnav_decoder(symbols)->first_symbol();
    }

    std::vector<float> inav_preamble() const
    {
        std::vector<float> preamble;
        for (int i = 0; i < GALILEO_INAV_PREAMBLE_LENGTH_BITS; ++i)
            {
                preamble.push_back(GALILEO_INAV_PREAMBLE[i] == '1' ? 1.0F : -1.0F);
            }
        return preamble;
    }

    // FEC-encoded and interleaved symbols of an I/NAV page part (114 bits plus the tail)
    std::vector<float> encode_inav_page_part(const std::string& page_part) const
    {
        return encode_page(page_part.substr(0, 114) + std::string(6, '0'), GALILEO_INAV_INTERLEAVER_ROWS, GALILEO_INAV_INTERLEAVER_COLS);
    }

    // FEC-encoded and interleaved symbols of a page, tail bits included
    std::vector<float> encode_page(const std::string& bits, int32_t rows, int32_t cols) const
    {
        std::vector<int32_t> encoded;
        uint32_t reg = 0;
        for (const char bit : bits)
            {
                reg = ((reg >> 1U) | (bit == '1' ? 0x40U : 0U)) & 0x7FU;
                encoded.push_back(static_cast<int32_t>(std::bitset<7>(reg & static_cast<uint32_t>(g_encoder[0])).count() % 2));
                encoded.push_back(1 - static_cast<int32_t>(std::bitset<7>(reg & static_cast<uint32_t>(g_encoder[1])).count() % 2));
            }
        std::vector<float> symbols(encoded.size());
        for (int32_t r = 0; r < rows; r++)
            {
                for (int32_t c = 0; c < cols; c++)
                    {
                        symbols[r * cols + c] = encoded[c * rows + r] == 1 ? 1.0F : -1.0F;
                    }
            }
        return symbols;
    }

    // C/NAV pages of one HAS message, each with its preamble
    std::vector<float> cnav_symbols(int pages) const
    {
        std::vector<float> symbols;
        for (int page = 0; page < pages; ++page)
            {
                for (int i = 0; i < GALILEO_CNAV_PREAMBLE_LENGTH_BITS; ++i)
                    {
                        symbols.push_back(GALILEO_CNAV_PREAMBLE[i] == '1' ? 1.0F : -1.0F);
                    }
                const auto page_symbols = encode_page(build_cnav_has_page(5U, static_cast<uint32_t>(pages), static_cast<uint32_t>(page + 1)),
                    GALILEO_CNAV_INTERLEAVER_ROWS, GALILEO_CNAV_INTERLEAVER_COLS);
                symbols.insert(symbols.end(), page_symbols.begin(), page_symbols.end());
            }
        return symbols;
    }

    // HAS pages published by an E6 decoder; the time stamp of each page is
    // the 1-based index of the input symbol with which it was decoded
    std::vector<Galileo_HAS_page> run_cnav_decoder(const std::vector<float>& symbols) const
    {
        Tlm_Conf conf;
        conf.there_are_e6_channels = true;
        auto decoder = galileo_make_telemetry_decoder_gs(conf, 3);
        decoder->set_satellite(Gnss_Satellite("Galileo", 1));
        gnss_shared_ptr<GalileoFnavTestSource> source(new GalileoFnavTestSource(symbols, "E6", static_cast<int64_t>(FNAV_TEST_SAMPLES_PER_SYMBOL)));
        gnss_shared_ptr<GalileoFnavTestSink> sink(new GalileoFnavTestSink());
        gnss_shared_ptr<GalileoHasPageTestSink> has_sink(new GalileoHasPageTestSink());
        auto flowgraph = gr::make_top_block("galileo_cnav_sync_test");
        flowgraph->connect(source, 0, decoder, 0);
        flowgraph->connect(decoder, 0, sink, 0);
        flowgraph->msg_connect(decoder, pmt::mp("E6_HAS_from_TLM"), has_sink, pmt::mp("E6_HAS_from_TLM"));
        flowgraph->run();
        return has_sink->pages();
    }

    // Both parts of a nominal I/NAV page carrying word type 0 with a valid GST (Time = 2)
    std::pair<std::vector<float>, std::vector<float>> inav_tow_page_symbols(uint32_t tow) const
    {
        std::string data_jk = to_bit_string(0U, 6);
        data_jk.append(122, '0');
        set_inav_field(data_jk, TIME_0_BIT, 2U);
        set_inav_field(data_jk, WN_0_BIT, 1300U);
        set_inav_field(data_jk, TOW_0_BIT, tow);
        const auto page = build_inav_page_from_data(data_jk, '0', std::string(40, '0'));
        return std::make_pair(encode_inav_page_part(page.first), encode_inav_page_part(page.second));
    }

    std::vector<float> inav_symbols(int pages) const
    {
        const auto preamble = inav_preamble();
        std::vector<float> symbols;
        for (int page = 0; page < pages; ++page)
            {
                const auto parts = inav_tow_page_symbols(static_cast<uint32_t>(100000 + 2 * page));
                for (const auto* part : {&parts.first, &parts.second})
                    {
                        symbols.insert(symbols.end(), preamble.begin(), preamble.end());
                        symbols.insert(symbols.end(), part->begin(), part->end());
                    }
            }
        return symbols;
    }

    gnss_shared_ptr<GalileoFnavTestSink> run_inav_decoder(const std::vector<float>& symbols) const
    {
        Tlm_Conf conf;
        auto decoder = galileo_make_telemetry_decoder_gs(conf, 1);
        decoder->set_satellite(Gnss_Satellite("Galileo", 1));
        gnss_shared_ptr<GalileoFnavTestSource> source(new GalileoFnavTestSource(symbols, "1B"));
        gnss_shared_ptr<GalileoFnavTestSink> sink(new GalileoFnavTestSink());
        auto flowgraph = gr::make_top_block("galileo_inav_sync_test");
        flowgraph->connect(source, 0, decoder, 0);
        flowgraph->connect(decoder, 0, sink, 0);
        flowgraph->run();
        return sink;
    }

    uint64_t first_valid_inav_symbol(const std::vector<float>& symbols) const
    {
        return run_inav_decoder(symbols)->first_symbol();
    }

    std::vector<float> fnav_preamble() const
    {
        std::vector<float> preamble;
        for (int i = 0; i < GALILEO_FNAV_PREAMBLE_LENGTH_BITS; ++i)
            {
                preamble.push_back(GALILEO_FNAV_PREAMBLE[i] == '1' ? 1.0F : -1.0F);
            }
        return preamble;
    }

    bool decode_FNAV_word(float* page_symbols, int32_t frame_length)
    {
        // 1. De-interleave
        std::vector<float> page_symbols_deint = std::vector<float>(frame_length);
        std::copy(&page_symbols[0], &page_symbols[frame_length / 2], std::back_inserter(page_symbols_deint));
        deinterleaver(GALILEO_FNAV_INTERLEAVER_ROWS, GALILEO_FNAV_INTERLEAVER_COLS, page_symbols, page_symbols_deint.data());

        // 2. Viterbi decoder
        // 2.1 Take into account the NOT gate in G2 polynomial (Galileo ICD Figure 13, FEC encoder)
        // 2.2 Take into account the possible inversion of the polarity due to PLL lock at 180
        for (int32_t i = 0; i < frame_length; i++)
            {
                if ((i + 1) % 2 == 0)
                    {
                        page_symbols_deint[i] = -page_symbols_deint[i];
                    }
            }

        std::vector<int32_t> page_bits = std::vector<int32_t>(frame_length);
        viterbi_fnav->decode(page_bits, page_symbols_deint);

        // 3. Call the Galileo page decoder
        std::string page_String;
        for (int32_t i = 0; i < frame_length; i++)
            {
                if (page_bits[i] > 0)
                    {
                        page_String.push_back('1');
                    }
                else
                    {
                        page_String.push_back('0');
                    }
            }

        // DECODE COMPLETE WORD (even + odd) and TEST CRC
        FNAV_decoder.split_page(page_String);
        if (FNAV_decoder.get_flag_CRC_test() == true)
            {
                return true;
            }
        return false;
    }
};


TEST(Galileo_INAV_Message_Test, OsnmaAdmissionAcceptsNominalNonZeroPage)
{
    const auto msg = decode_osnma_page(2, '0', build_osnma_sis(0xA5, 0x12345678));

    EXPECT_TRUE(msg.page_validity_available);
    EXPECT_EQ(msg.page_valid[0], 1);
    EXPECT_EQ(msg.hkroot[0], 0xA5);
    EXPECT_EQ(msg.mack[0], 0x12345678U);
}


TEST(Galileo_INAV_Message_Test, OsnmaAdmissionRejectsZeroAndAlertPages)
{
    const auto zero_osnma_msg = decode_osnma_page(2, '0', build_osnma_sis(0x00, 0x00000000));
    EXPECT_EQ(zero_osnma_msg.page_valid[0], 0);
    EXPECT_EQ(zero_osnma_msg.hkroot[0], 0);
    EXPECT_EQ(zero_osnma_msg.mack[0], 0U);

    const auto alert_page_msg = decode_osnma_page(2, '1', build_osnma_sis(0xA5, 0x12345678));
    EXPECT_EQ(alert_page_msg.page_valid[0], 0);
    EXPECT_EQ(alert_page_msg.hkroot[0], 0);
    EXPECT_EQ(alert_page_msg.mack[0], 0U);
}


TEST(Galileo_INAV_Message_Test, OsnmaAdmissionRejectsDummyPagesInActiveSubframe)
{
    Galileo_Inav_Message decoder;
    feed_inav_page(decoder, 2, '0', build_osnma_sis(0xA5, 0x12345678));
    feed_inav_page(decoder, 63, '0', build_osnma_sis(0x5A, 0x87654321));

    const auto msg = decoder.get_osnma_msg();
    EXPECT_EQ(msg.page_valid[0], 1);
    EXPECT_EQ(msg.hkroot[0], 0xA5);
    EXPECT_EQ(msg.mack[0], 0x12345678U);
    EXPECT_EQ(msg.page_valid[1], 0);
    EXPECT_EQ(msg.hkroot[1], 0);
    EXPECT_EQ(msg.mack[1], 0U);
}


TEST_F(Galileo_FNAV_INAV_test, ValidationOfResults)
{
    std::chrono::time_point<std::chrono::system_clock> start, end;
    std::chrono::duration<double> elapsed_seconds(0);
    start = std::chrono::system_clock::now();
    int repetitions = 10;
    auto FNAV_frame = fnav_frame();

    ASSERT_NO_THROW({
        for (int n = 0; n < repetitions; n++)
            {
                EXPECT_EQ(decode_FNAV_word(&FNAV_frame[0], 488), true);
            }
    }) << "Exception during FNAV frame decoding";


    // INAV FULLY ENCODED FRAME
    float INAV_frame_even[240] = {-1, -1, 1, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
        -1, -1, -1, -1, -1, -1, -1, -1, -1, 1, 1, -1, -1, -1, 1, 1,
        -1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, 1, 1, 1, 1, -1, -1, 1, -1, -1, -1, 1, -1,
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, 1, -1, 1, 1, -1, 1, 1, 1, 1, -1, -1, -1,
        -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
        -1, -1, -1, 1, -1, 1, -1, -1, -1, -1, 1, 1, -1, -1, -1, -1,
        -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
        -1, 1, -1, -1, -1, -1, 1, 1, -1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, -1,
        1, -1, 1, 1, -1, -1, -1, -1, 1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, -1, -1, -1, 1,
        -1, -1, 1, 1, 1, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
        -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 1, 1, -1, 1, 1, 1};

    float INAV_frame_odd[240] = {1, -1, 1, 1, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
        1, 1, 1, 1, -1, 1, -1, -1, 1, -1, 1, -1, -1, 1, -1, 1,
        1, 1, -1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, -1, -1,
        -1, -1, 1, 1, -1, 1, 1, 1, -1, 1, 1, 1, 1, -1, -1, 1,
        1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
        -1, 1, -1, 1, -1, 1, 1, -1, -1, 1, 1, 1, 1, -1, -1, -1,
        1, 1, 1, 1, 1, 1, 1, 1, 1, -1, 1, 1, 1, 1, -1, -1,
        1, -1, 1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, 1, -1, -1,
        -1, -1, -1, -1, -1, -1, 1, -1, 1, 1, 1, 1, -1, 1, -1, 1,
        1, 1, -1, 1, 1, 1, 1, 1, -1, -1, -1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, -1, 1, -1, -1, -1, -1, -1, 1, -1, 1, -1, 1,
        -1, -1, -1, -1, -1, -1, 1, 1, 1, 1, -1, -1, -1, -1, -1, -1,
        -1, -1, 1, -1, -1, -1, -1, -1, -1, 1, -1, 1, 1, 1, 1, 1,
        1, -1, -1, -1, -1, 1, 1, -1, 1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, 1, 1, -1, -1, -1, -1, 1, 1, -1, -1, 1, 1};

    ASSERT_NO_THROW({
        for (int n = 0; n < repetitions; n++)
            {
                decode_INAV_word(&INAV_frame_even[0], 240);
                EXPECT_EQ(decode_INAV_word(&INAV_frame_odd[0], 240), true);
            }
    }) << "Exception during INAV frame decoding";
    end = std::chrono::system_clock::now();
    elapsed_seconds = end - start;
    std::cout << "Galileo INAV/FNAV CRC and Viterbi decoder test completed in " << elapsed_seconds.count() * 1e6 << " microseconds\n";
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncIgnoresPayloadPreambleMatches)
{
    const auto preamble = fnav_preamble();
    auto payload = fnav_frame();
    // Introduce a preamble-like pattern at symbol 100 of every page. The
    // convolutional code still corrects these errors and the CRC must pass.
    std::copy(preamble.begin(), preamble.end(), payload.begin() + 100 - GALILEO_FNAV_PREAMBLE_LENGTH_BITS);
    ASSERT_TRUE(decode_FNAV_word(payload.data(), static_cast<int32_t>(payload.size())));
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            std::vector<float> symbols;
            for (int page = 0; page < 6; ++page)
                {
                    symbols.insert(symbols.end(), preamble.begin(), preamble.end());
                    symbols.insert(symbols.end(), payload.begin(), payload.end());
                }
            for (auto& symbol : symbols)
                {
                    symbol *= polarity;
                }
            EXPECT_GT(run_fnav(symbols), 0U);
        }
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncRecoversFromFalseInitialPreamble)
{
    const auto preamble = fnav_preamble();
    const auto payload = fnav_frame();
    std::vector<float> symbols(200, -1.0F);
    std::copy(preamble.begin(), preamble.end(), symbols.begin());
    for (int page = 0; page < 6; ++page)
        {
            symbols.insert(symbols.end(), preamble.begin(), preamble.end());
            symbols.insert(symbols.end(), payload.begin(), payload.end());
        }
    EXPECT_GT(run_fnav(symbols), 0U);
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncBeatsTelemetryWatchdogAfterFalseCandidate)
{
    // Reception starts mid-page, and a payload pattern matching the preamble
    // arrives before the first genuine preamble. The payload match has no
    // preamble one page later, so it must not delay the synchronization: the
    // first genuine preamble is confirmed by the next one and its page is the
    // first valid word, well before the telemetry watchdog
    // (d_max_symbols_without_valid_frame, five F/NAV pages) asks tracking to
    // restart the channel.
    const int32_t lead_in_symbols = 250;
    const auto preamble = fnav_preamble();
    const auto payload = fnav_frame();
    std::vector<float> lead_in(payload.end() - lead_in_symbols, payload.end());
    std::copy(preamble.begin(), preamble.end(), lead_in.begin());
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            std::vector<float> symbols(lead_in);
            for (int page = 0; page < 6; ++page)
                {
                    symbols.insert(symbols.end(), preamble.begin(), preamble.end());
                    symbols.insert(symbols.end(), payload.begin(), payload.end());
                }
            for (auto& symbol : symbols)
                {
                    symbol *= polarity;
                }
            EXPECT_EQ(first_valid_fnav_symbol(symbols), static_cast<uint64_t>(lead_in_symbols + GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1));
        }
}


TEST_F(Galileo_FNAV_INAV_test, InavEncoderProducesValidPages)
{
    const auto parts = inav_tow_page_symbols(100000U);
    auto even = parts.first;
    auto odd = parts.second;
    decode_INAV_word(even.data(), GALILEO_INAV_PAGE_PART_SYMBOLS - GALILEO_INAV_PREAMBLE_LENGTH_BITS);
    EXPECT_TRUE(decode_INAV_word(odd.data(), GALILEO_INAV_PAGE_PART_SYMBOLS - GALILEO_INAV_PREAMBLE_LENGTH_BITS));
}


TEST_F(Galileo_FNAV_INAV_test, InavFrameSyncDecodesFirstPage)
{
    // The first page part is decoded as soon as its preamble is confirmed by
    // the next one: the time of week of the first page (odd part decoded with
    // the preamble lookahead delay) is the first valid word.
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = inav_symbols(4);
            for (auto& symbol : symbols)
                {
                    symbol *= polarity;
                }
            EXPECT_EQ(first_valid_inav_symbol(symbols), static_cast<uint64_t>(GALILEO_INAV_PREAMBLE_PERIOD_SYMBOLS + GALILEO_INAV_PAGE_SYMBOLS + GALILEO_INAV_PREAMBLE_LENGTH_BITS + 1));
        }
}


TEST_F(Galileo_FNAV_INAV_test, CnavFrameSyncEmitsFirstHasPage)
{
    // E6-B C/NAV has 1000-symbol pages and 16-symbol preambles. The first
    // page is decoded with the symbol that follows the preamble confirming
    // it, so its HAS page is the first one published, and each later page
    // follows one page period later. Each page carries the message bits it
    // was encoded with.
    const int pages = 4;
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = cnav_symbols(pages);
            for (auto& symbol : symbols)
                {
                    symbol *= polarity;
                }
            const auto has_pages = run_cnav_decoder(symbols);
            if (has_pages.empty())
                {
                    ADD_FAILURE() << "no HAS page published";
                    continue;
                }
            EXPECT_EQ(has_pages.front().message_page_id, 1U);
            EXPECT_EQ(has_pages.front().time_stamp, static_cast<uint64_t>(GALILEO_CNAV_SYMBOLS_PER_PAGE + GALILEO_CNAV_PREAMBLE_LENGTH_BITS + 1));
            // the last page has no preamble after it, so it is not decoded
            EXPECT_EQ(has_pages.size(), static_cast<size_t>(pages - 1));
            for (size_t k = 0; k < has_pages.size(); k++)
                {
                    SCOPED_TRACE(k);
                    EXPECT_EQ(has_pages[k].has_status, 1U);
                    EXPECT_EQ(has_pages[k].message_id, 5U);
                    EXPECT_EQ(has_pages[k].message_size, static_cast<uint32_t>(pages));
                    EXPECT_EQ(has_pages[k].message_page_id, k + 1);
                    EXPECT_EQ(has_pages[k].has_message_string, cnav_has_message_bits(static_cast<uint32_t>(k + 1)));
                    EXPECT_EQ(has_pages[k].time_stamp, has_pages.front().time_stamp + k * GALILEO_CNAV_SYMBOLS_PER_PAGE);
                }
        }
}


TEST_F(Galileo_FNAV_INAV_test, InavFrameSyncKeepsGenuinePreambleAfterPayloadMatch)
{
    // Reception starts with a payload pattern that matches the preamble, less
    // than one page part before the first genuine preamble. The genuine
    // preamble must not be hidden by the earlier match: no page is lost.
    const int32_t lead_in_symbols = 100;
    const auto preamble = inav_preamble();
    std::vector<float> lead_in(lead_in_symbols, -1.0F);
    std::copy(preamble.begin(), preamble.end(), lead_in.begin());
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            std::vector<float> symbols(lead_in);
            const auto pages = inav_symbols(4);
            symbols.insert(symbols.end(), pages.begin(), pages.end());
            for (auto& symbol : symbols)
                {
                    symbol *= polarity;
                }
            EXPECT_EQ(first_valid_inav_symbol(symbols), static_cast<uint64_t>(lead_in_symbols + GALILEO_INAV_PREAMBLE_PERIOD_SYMBOLS + GALILEO_INAV_PAGE_SYMBOLS + GALILEO_INAV_PREAMBLE_LENGTH_BITS + 1));
        }
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncDecodesAroundInvertedSecondPage)
{
    // The carrier phase reverses for the second page only. The first page
    // must still be confirmed by the second preamble and decoded.
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = fnav_symbols(6);
            for (size_t i = 0; i < symbols.size(); ++i)
                {
                    const bool second_page = (i >= static_cast<size_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE)) && (i < static_cast<size_t>(2 * GALILEO_FNAV_SYMBOLS_PER_PAGE));
                    symbols[i] *= second_page ? -polarity : polarity;
                }
            EXPECT_EQ(first_valid_fnav_symbol(symbols), static_cast<uint64_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1));
        }
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncKeepsOutputPhaseFlagAcrossInvertedPage)
{
    // Only the second page (input symbols 501-1000) is inverted. The output
    // carrier phase flag follows the newest preamble in the history, which
    // ends one symbol before the output symbol: it is set for the output
    // symbols 513-1012 (from the first valid word until the third preamble
    // ends) and must not be set once tracking is back to normal.
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = fnav_symbols(6);
            for (size_t i = 0; i < symbols.size(); ++i)
                {
                    const bool second_page = (i >= static_cast<size_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE)) && (i < static_cast<size_t>(2 * GALILEO_FNAV_SYMBOLS_PER_PAGE));
                    symbols[i] *= second_page ? -polarity : polarity;
                }
            const auto sink = run_fnav_decoder(symbols);
            const auto first_valid = static_cast<uint64_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1);
            const auto first_normal = static_cast<uint64_t>(2 * GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1);
            ASSERT_EQ(sink->first_symbol(), first_valid);
            ASSERT_EQ(sink->valid_words(), symbols.size() - first_valid + 1);
            if (polarity > 0.0F)
                {
                    EXPECT_EQ(sink->first_inverted(), first_valid);
                    EXPECT_EQ(sink->last_inverted(), first_normal - 1);
                    EXPECT_EQ(sink->inverted_valid_words(), first_normal - first_valid);
                }
            else
                {
                    EXPECT_EQ(sink->first_inverted(), first_normal);
                    EXPECT_EQ(sink->last_inverted(), static_cast<uint64_t>(symbols.size()));
                    EXPECT_EQ(sink->inverted_valid_words(), symbols.size() - first_normal + 1);
                }
        }
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncFlagsOutputPhaseFromConfirmingPreamble)
{
    // Reception is inverted from the second page on (input symbols 501 to the
    // end). The first valid output symbol (513) already follows the
    // confirming, inverted preamble: every valid output symbol is flagged,
    // although the first page is decoded with its own, normal polarity.
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = fnav_symbols(6);
            for (size_t i = 0; i < symbols.size(); ++i)
                {
                    symbols[i] *= (i >= static_cast<size_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE)) ? -polarity : polarity;
                }
            const auto sink = run_fnav_decoder(symbols);
            const auto first_valid = static_cast<uint64_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1);
            ASSERT_EQ(sink->first_symbol(), first_valid);
            ASSERT_EQ(sink->valid_words(), symbols.size() - first_valid + 1);
            EXPECT_EQ(sink->inverted_valid_words(), polarity > 0.0F ? sink->valid_words() : 0U);
            EXPECT_EQ(sink->first_inverted(), polarity > 0.0F ? first_valid : 0U);
        }
}


TEST_F(Galileo_FNAV_INAV_test, InavFrameSyncFlagsOutputPhaseFromConfirmingPreamble)
{
    // Reception is inverted from the second page part on (input symbols 251
    // to the end), and the third and fourth preambles have three wrong
    // symbols each, so the output carrier phase flag cannot be refreshed before the
    // first valid word (output symbol 761): it must come from the confirming
    // preamble. Every valid output symbol is flagged.
    const auto part = static_cast<size_t>(GALILEO_INAV_PAGE_PART_SYMBOLS);
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = inav_symbols(4);
            for (size_t k = 0; k < 3; ++k)
                {
                    symbols[2 * part + k] = -symbols[2 * part + k];
                    symbols[3 * part + k] = -symbols[3 * part + k];
                }
            for (size_t i = 0; i < symbols.size(); ++i)
                {
                    symbols[i] *= (i >= part) ? -polarity : polarity;
                }
            const auto sink = run_inav_decoder(symbols);
            const auto first_valid = static_cast<uint64_t>(GALILEO_INAV_PREAMBLE_PERIOD_SYMBOLS + GALILEO_INAV_PAGE_SYMBOLS + GALILEO_INAV_PREAMBLE_LENGTH_BITS + 1);
            ASSERT_EQ(sink->first_symbol(), first_valid);
            ASSERT_EQ(sink->valid_words(), symbols.size() - first_valid + 1);
            EXPECT_EQ(sink->inverted_valid_words(), polarity > 0.0F ? sink->valid_words() : 0U);
            EXPECT_EQ(sink->first_inverted(), polarity > 0.0F ? first_valid : 0U);
        }
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncFollowsDamagedButClearPreamblePolarity)
{
    // Only the third page (input symbols 1001-1500) is inverted, and the
    // fourth page is back to normal with one wrong preamble symbol
    // (correlation 10 of 12). That preamble must still clear the output
    // carrier phase flag: it is set for the output symbols 1013-1512 only.
    const auto page = static_cast<size_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE);
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = fnav_symbols(6);
            symbols[3 * page] = -symbols[3 * page];
            for (size_t i = 0; i < symbols.size(); ++i)
                {
                    const bool inverted = (i >= 2 * page) && (i < 3 * page);
                    symbols[i] *= inverted ? -polarity : polarity;
                }
            const auto sink = run_fnav_decoder(symbols);
            const auto first_valid = static_cast<uint64_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1);
            const auto first_inverted = static_cast<uint64_t>(2 * GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1);
            const auto first_normal = static_cast<uint64_t>(3 * GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1);
            ASSERT_EQ(sink->first_symbol(), first_valid);
            ASSERT_EQ(sink->valid_words(), symbols.size() - first_valid + 1);
            if (polarity > 0.0F)
                {
                    EXPECT_EQ(sink->first_inverted(), first_inverted);
                    EXPECT_EQ(sink->last_inverted(), first_normal - 1);
                    EXPECT_EQ(sink->inverted_valid_words(), first_normal - first_inverted);
                }
            else
                {
                    EXPECT_EQ(sink->first_inverted(), first_valid);
                    EXPECT_EQ(sink->last_inverted(), static_cast<uint64_t>(symbols.size()));
                    EXPECT_EQ(sink->inverted_valid_words(), sink->valid_words() - (first_normal - first_inverted));
                }
        }
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncDecodesPageWithDamagedButClearPreamble)
{
    // The first two pages cannot be decoded, and only the third page is
    // inverted, with one wrong preamble symbol (correlation -10 of 12). The
    // third page must be decoded with the polarity of its own preamble.
    const auto page = static_cast<size_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE);
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = fnav_symbols(6);
            std::fill(symbols.begin() + GALILEO_FNAV_PREAMBLE_LENGTH_BITS, symbols.begin() + page, -1.0F);
            std::fill(symbols.begin() + page + GALILEO_FNAV_PREAMBLE_LENGTH_BITS, symbols.begin() + 2 * page, -1.0F);
            symbols[2 * page] = -symbols[2 * page];
            for (size_t i = 0; i < symbols.size(); ++i)
                {
                    const bool inverted = (i >= 2 * page) && (i < 3 * page);
                    symbols[i] *= inverted ? -polarity : polarity;
                }
            EXPECT_EQ(first_valid_fnav_symbol(symbols), static_cast<uint64_t>(3 * GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1));
        }
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncIgnoresWeakOpposingPreambleSymbols)
{
    // The carrier is continuous. In the fourth preamble (input symbols
    // 1501-1512), the first three symbols match with magnitude 1 and the
    // other nine oppose with magnitude 0.01: the hard correlation is -6 (the
    // polarity threshold) but the soft correlation is +2.91. The polarity
    // must not change: no output symbol is flagged (all are with the
    // opposite overall polarity).
    const auto page = static_cast<size_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE);
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = fnav_symbols(6);
            for (size_t k = 3; k < static_cast<size_t>(GALILEO_FNAV_PREAMBLE_LENGTH_BITS); ++k)
                {
                    symbols[3 * page + k] *= -0.01F;
                }
            for (auto& symbol : symbols)
                {
                    symbol *= polarity;
                }
            const auto sink = run_fnav_decoder(symbols);
            const auto first_valid = static_cast<uint64_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1);
            ASSERT_EQ(sink->first_symbol(), first_valid);
            ASSERT_EQ(sink->valid_words(), symbols.size() - first_valid + 1);
            EXPECT_EQ(sink->inverted_valid_words(), polarity > 0.0F ? 0U : sink->valid_words());
        }
}


TEST_F(Galileo_FNAV_INAV_test, UnknownFrameTypeNeverSynchronizes)
{
    // An unknown frame type has no preamble: the decoder must pass the
    // symbols through without synchronizing.
    Tlm_Conf conf;
    auto decoder = galileo_make_telemetry_decoder_gs(conf, 4);
    decoder->set_satellite(Gnss_Satellite("Galileo", 1));
    const auto sink = run_fnav_decoder(fnav_symbols(3), decoder);
    EXPECT_EQ(sink->first_symbol(), 0U);
    EXPECT_EQ(sink->nitems_read(0), static_cast<uint64_t>(3 * GALILEO_FNAV_SYMBOLS_PER_PAGE));
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncKeepsPagePolarityAcrossDamagedPreamble)
{
    // The first two pages cannot be decoded, the carrier phase reverses at the
    // second page, the third page stays inverted but seven symbols of its
    // preamble are wrong (correlation of the wrong sign, below the polarity
    // threshold), and the fourth page is back to normal. The third page must
    // be decoded with the polarity of the second preamble, the last one above
    // the threshold.
    const auto page = static_cast<size_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE);
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = fnav_symbols(6);
            std::fill(symbols.begin() + GALILEO_FNAV_PREAMBLE_LENGTH_BITS, symbols.begin() + page, -1.0F);
            std::fill(symbols.begin() + page + GALILEO_FNAV_PREAMBLE_LENGTH_BITS, symbols.begin() + 2 * page, -1.0F);
            for (size_t k = 0; k < 7; ++k)
                {
                    symbols[2 * page + k] = -symbols[2 * page + k];
                }
            for (size_t i = 0; i < symbols.size(); ++i)
                {
                    const bool inverted = (i >= page) && (i < 3 * page);
                    symbols[i] *= inverted ? -polarity : polarity;
                }
            EXPECT_EQ(first_valid_fnav_symbol(symbols), static_cast<uint64_t>(3 * GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1));
        }
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncDecodesInvertedPageWithItsOwnPolarity)
{
    // The first page cannot be decoded and the carrier phase reverses for the
    // second page only: the second page must be decoded with the polarity of
    // its own preamble.
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = fnav_symbols(6);
            std::fill(symbols.begin() + GALILEO_FNAV_PREAMBLE_LENGTH_BITS, symbols.begin() + GALILEO_FNAV_SYMBOLS_PER_PAGE, -1.0F);
            for (size_t i = 0; i < symbols.size(); ++i)
                {
                    const bool second_page = (i >= static_cast<size_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE)) && (i < static_cast<size_t>(2 * GALILEO_FNAV_SYMBOLS_PER_PAGE));
                    symbols[i] *= second_page ? -polarity : polarity;
                }
            EXPECT_EQ(first_valid_fnav_symbol(symbols), static_cast<uint64_t>(2 * GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1));
        }
}


TEST_F(Galileo_FNAV_INAV_test, InavFrameSyncDecodesInvertedPageWithItsOwnPolarity)
{
    // The odd part of the first page cannot be decoded and the carrier phase
    // reverses for the second page only: both parts of the second page must
    // be decoded with the polarity of their own preambles.
    for (const float polarity : {1.0F, -1.0F})
        {
            SCOPED_TRACE(polarity);
            auto symbols = inav_symbols(4);
            const auto part = static_cast<size_t>(GALILEO_INAV_PAGE_PART_SYMBOLS);
            std::fill(symbols.begin() + part + GALILEO_INAV_PREAMBLE_LENGTH_BITS, symbols.begin() + 2 * part, -1.0F);
            for (size_t i = 0; i < symbols.size(); ++i)
                {
                    const bool second_page = (i >= 2 * part) && (i < 4 * part);
                    symbols[i] *= second_page ? -polarity : polarity;
                }
            EXPECT_EQ(first_valid_inav_symbol(symbols), static_cast<uint64_t>(3 * GALILEO_INAV_PREAMBLE_PERIOD_SYMBOLS + GALILEO_INAV_PAGE_SYMBOLS + GALILEO_INAV_PREAMBLE_LENGTH_BITS + 1));
        }
}


TEST_F(Galileo_FNAV_INAV_test, FrameSyncAfterResetIgnoresStaleHistory)
{
    // Stop while searching, with a preamble at the front of the history, and
    // resume with a stream whose first preamble-like pattern lies one period
    // after it, followed by the genuine pages at another phase. Symbols left
    // in the history would pair with that pattern and synchronize on the
    // wrong phase.
    const auto old_symbols = fnav_symbols(6);
    const int32_t lead_in_symbols = 250;
    const int32_t stop_symbol = 300;
    const auto preamble = fnav_preamble();
    std::vector<float> symbols(lead_in_symbols, -1.0F);
    std::copy(preamble.begin(), preamble.end(), symbols.begin() + (GALILEO_FNAV_SYMBOLS_PER_PAGE - stop_symbol));
    const auto pages = fnav_symbols(6);
    symbols.insert(symbols.end(), pages.begin(), pages.end());
    for (const bool change_satellite : {false, true})
        {
            SCOPED_TRACE(change_satellite);
            Tlm_Conf conf;
            auto decoder = galileo_make_telemetry_decoder_gs(conf, 2);
            decoder->set_satellite(Gnss_Satellite("Galileo", 1));
            run_fnav_decoder(std::vector<float>(old_symbols.begin(), old_symbols.begin() + stop_symbol), decoder);
            if (change_satellite)
                {
                    decoder->set_satellite(Gnss_Satellite("Galileo", 2));
                }
            else
                {
                    decoder->reset();
                }
            EXPECT_EQ(run_fnav_decoder(symbols, decoder)->first_symbol(), static_cast<uint64_t>(lead_in_symbols + GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1));
        }
}


TEST_F(Galileo_FNAV_INAV_test, ResetAndSatelliteChangeRestartFrameSearch)
{
    const auto symbols = fnav_symbols(6);
    // Stop while searching (partial history), right after the first decoded
    // page, and after several decoded pages. Both entry points must discard
    // the old history and time before resuming.
    for (const size_t stop_symbol : {300U, 600U, 1700U})
        {
            for (const bool change_satellite : {false, true})
                {
                    SCOPED_TRACE(stop_symbol);
                    SCOPED_TRACE(change_satellite);
                    Tlm_Conf conf;
                    auto decoder = galileo_make_telemetry_decoder_gs(conf, 2);
                    decoder->set_satellite(Gnss_Satellite("Galileo", 1));
                    run_fnav_decoder(std::vector<float>(symbols.begin(), symbols.begin() + stop_symbol), decoder);
                    if (change_satellite)
                        {
                            decoder->set_satellite(Gnss_Satellite("Galileo", 2));
                        }
                    else
                        {
                            decoder->reset();
                        }
                    const auto sink = run_fnav_decoder(symbols, decoder);
                    // Buffer one page, confirm the first preamble with the
                    // second one, and decode the first page, with the preamble
                    // lookahead delay.
                    EXPECT_EQ(sink->first_symbol(), static_cast<uint64_t>(GALILEO_FNAV_SYMBOLS_PER_PAGE + GALILEO_FNAV_PREAMBLE_LENGTH_BITS + 1));
                }
        }
}


TEST_F(Galileo_FNAV_INAV_test, ConcurrentResetAndSatelliteChangeAllowRecovery)
{
    Tlm_Conf conf;
    auto decoder = galileo_make_telemetry_decoder_gs(conf, 2);
    decoder->set_satellite(Gnss_Satellite("Galileo", 1));
    gnss_shared_ptr<GalileoFnavTestSource> source(new GalileoFnavTestSource(fnav_symbols(1000)));
    gnss_shared_ptr<GalileoFnavTestSink> sink(new GalileoFnavTestSink());
    auto flowgraph = gr::make_top_block("galileo_fnav_concurrent_reset_test");
    flowgraph->connect(source, 0, decoder, 0);
    flowgraph->connect(decoder, 0, sink, 0);
    flowgraph->start();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (sink->first_symbol() == 0 && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::yield();
        }
    const bool started_decoding = sink->first_symbol() != 0;
    for (int i = 0; i < 1000; ++i)
        {
            decoder->reset();
            decoder->set_satellite(Gnss_Satellite("Galileo", 1 + i % 2));
            std::this_thread::yield();
        }
    flowgraph->wait();
    flowgraph->disconnect_all();
    EXPECT_TRUE(started_decoding);
    decoder->reset();
    EXPECT_GT(run_fnav_decoder(fnav_symbols(6), decoder)->nitems_read(0), 0U);
}


TEST(ViterbiDecoderTest, IndependentBlocksDoNotReusePathMetrics)
{
    constexpr int32_t nn = 2;
    constexpr int32_t KK = 7;
    constexpr int32_t mm = KK - 1;
    constexpr int32_t LL = 6;
    const std::array<int32_t, 2> g_encoder{{121, 91}};
    const std::vector<float> neutral_symbols((LL + mm) * nn, 0.0F);
    const std::vector<float> soft_symbols{
        -0.166760F, -0.979662F, 0.650413F, -0.402720F,
        -0.263177F, -0.612677F, 0.132016F, -0.676624F,
        -0.751466F, -0.134127F, 0.124157F, -0.651313F,
        0.106442F, -0.290197F, 0.916130F, -0.817412F,
        0.957280F, -0.175761F, 0.007871F, -0.703708F,
        0.437934F, -0.620057F, -0.316879F, -0.952958F};
    const std::vector<int32_t> expected_bits{0, 1, 1, 1, 0, 0};

    Viterbi_Decoder reused_decoder(KK, nn, LL, g_encoder);
    Viterbi_Decoder fresh_decoder(KK, nn, LL, g_encoder);
    std::vector<int32_t> neutral_bits(LL);
    std::vector<int32_t> reused_bits(LL);
    std::vector<int32_t> fresh_bits(LL);

    reused_decoder.decode(neutral_bits, neutral_symbols);
    reused_decoder.decode(reused_bits, soft_symbols);
    fresh_decoder.decode(fresh_bits, soft_symbols);

    EXPECT_EQ(fresh_bits, expected_bits);
    EXPECT_EQ(reused_bits, fresh_bits);
}
