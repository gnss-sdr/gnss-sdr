/*!
 * \file supl_lpp_codec.cc
 * \brief Encoding and decoding of ULP and LPP messages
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

#include "supl_lpp_codec.h"
#include <LPP-Unsupported.h>
#include <ULP-Unsupported.h>
#include <asn_SEQUENCE_OF.h>
#include <asn_SET_OF.h>
#include <constr_CHOICE.h>
#include <constr_SEQUENCE.h>
#include <constr_SEQUENCE_OF.h>
#include <constr_SET_OF.h>
#include <cstring>
#include <uper_decoder.h>
#include <uper_encoder.h>

namespace supl_lpp
{
namespace
{
const void* member_of(const asn_TYPE_member_t& element, const void* sptr)
{
    const char* at = static_cast<const char*>(sptr) + element.memb_offset;
    if ((element.flags & ATF_POINTER) != 0)
        {
            return *reinterpret_cast<const void* const*>(at);
        }
    return at;
}


// Name of a present element whose type is the placeholder of the subset codec
const char* find_placeholder(const asn_TYPE_descriptor_t* td, const void* sptr, const asn_TYPE_descriptor_t* placeholder)
{
    if (sptr == nullptr)
        {
            return nullptr;
        }
    if (td->op == &asn_OP_SEQUENCE)
        {
            for (unsigned i = 0; i < td->elements_count; i++)
                {
                    const asn_TYPE_member_t& element = td->elements[i];
                    const void* member = member_of(element, sptr);
                    if (member == nullptr)
                        {
                            continue;
                        }
                    if (element.type == placeholder)
                        {
                            return element.name;
                        }
                    const char* found = find_placeholder(element.type, member, placeholder);
                    if (found != nullptr)
                        {
                            return found;
                        }
                }
        }
    else if (td->op == &asn_OP_CHOICE)
        {
            const unsigned present = CHOICE_variant_get_presence(td, sptr);
            if (present > 0 && present <= td->elements_count)
                {
                    const asn_TYPE_member_t& element = td->elements[present - 1];
                    const void* member = member_of(element, sptr);
                    if (member == nullptr)
                        {
                            return nullptr;
                        }
                    if (element.type == placeholder)
                        {
                            return element.name;
                        }
                    return find_placeholder(element.type, member, placeholder);
                }
        }
    else if (td->op == &asn_OP_SEQUENCE_OF || td->op == &asn_OP_SET_OF)
        {
            const auto* list = static_cast<const asn_anonymous_set_*>(sptr);
            for (int i = 0; i < list->count; i++)
                {
                    if (td->elements[0].type == placeholder)
                        {
                            return td->elements[0].name;
                        }
                    const char* found = find_placeholder(td->elements[0].type, list->array[i], placeholder);
                    if (found != nullptr)
                        {
                            return found;
                        }
                }
        }
    return nullptr;
}


// Decodes one message. With accepted == nullptr the acceptance rule is enforced
void* decode(asn_TYPE_descriptor_t* td, const asn_TYPE_descriptor_t* placeholder, const uint8_t* buffer, size_t size, bool* accepted, std::string* reason)
{
    void* msg = nullptr;
    bool pass = false;
    bool well_formed = false;
    if (accepted != nullptr)
        {
            *accepted = false;
        }
    if (buffer == nullptr || size == 0)
        {
            *reason = "empty message";
            return nullptr;
        }
    const asn_dec_rval_t rval = uper_decode_complete(nullptr, td, &msg, buffer, size);
    if (rval.code != RC_OK || msg == nullptr)
        {
            *reason = "not decodable";
            if (msg != nullptr)
                {
                    ASN_STRUCT_FREE(*td, msg);
                }
            return nullptr;
        }
    // What follows an element left out of the codec cannot be read
    const char* name = find_placeholder(td, msg, placeholder);
    if (name != nullptr)
        {
            *reason = std::string("element not supported: ") + name;
            well_formed = true;
        }
    else if (rval.consumed != size)
        {
            *reason = "octets left after the message";
        }
    else
        {
            char text[160];
            size_t text_size = sizeof(text);
            if (asn_check_constraints(td, msg, text, &text_size) != 0)
                {
                    *reason = std::string("constraint: ") + text;
                }
            else
                {
                    well_formed = true;
                    pass = true;
                }
        }
    if (accepted != nullptr && well_formed)
        {
            *accepted = pass;
            return msg;
        }
    if (!pass)
        {
            ASN_STRUCT_FREE(*td, msg);
            return nullptr;
        }
    return msg;
}
}  // namespace


void Ulp_Deleter::operator()(ULP_PDU_t* pdu) const
{
    ASN_STRUCT_FREE(asn_DEF_ULP_PDU, pdu);
}


void Lpp_Deleter::operator()(LPP_Message_t* msg) const
{
    ASN_STRUCT_FREE(asn_DEF_LPP_Message, msg);
}


void set_bits(BIT_STRING_t* bs, uint64_t value, int nbits)
{
    const int nbytes = (nbits + 7) / 8;
    bs->buf = static_cast<uint8_t*>(calloc(1, static_cast<size_t>(nbytes)));
    if (bs->buf == nullptr)
        {
            throw std::bad_alloc();
        }
    bs->size = static_cast<size_t>(nbytes);
    bs->bits_unused = nbytes * 8 - nbits;
    for (int i = 0; i < nbits; i++)
        {
            if (((value >> (nbits - 1 - i)) & 1U) != 0)
                {
                    bs->buf[i / 8] = static_cast<uint8_t>(bs->buf[i / 8] | (0x80U >> (i % 8)));
                }
        }
}


bool get_bits(const BIT_STRING_t& bs, int nbits, uint64_t* value)
{
    if (nbits < 1 || nbits > 64 || bs.buf == nullptr ||
        static_cast<int>(bs.size) * 8 - bs.bits_unused != nbits)
        {
            return false;
        }
    uint64_t v = 0;
    for (int i = 0; i < nbits; i++)
        {
            v = (v << 1U) | ((static_cast<unsigned>(bs.buf[i / 8]) >> (7 - (i % 8))) & 1U);
        }
    *value = v;
    return true;
}


void set_octets(OCTET_STRING_t* os, const uint8_t* data, size_t size)
{
    os->buf = static_cast<uint8_t*>(calloc(1, size + 1));
    if (os->buf == nullptr)
        {
            throw std::bad_alloc();
        }
    if (size > 0)
        {
            memcpy(os->buf, data, size);
        }
    os->size = size;
}


void add_to_list(void* list, void* element)
{
    if (ASN_SEQUENCE_ADD(list, element) != 0)
        {
            free(element);
            throw std::bad_alloc();
        }
}


Ulp_Ptr decode_ulp(const uint8_t* buffer, size_t size, std::string* reason)
{
    Ulp_Ptr pdu(static_cast<ULP_PDU_t*>(decode(&asn_DEF_ULP_PDU, &asn_DEF_ULP_Unsupported, buffer, size, nullptr, reason)));
    if (pdu && pdu->length != static_cast<int64_t>(size))
        {
            *reason = "length field does not match";
            pdu.reset();
        }
    return pdu;
}


Lpp_Ptr decode_lpp(const uint8_t* buffer, size_t size, std::string* reason)
{
    return Lpp_Ptr(static_cast<LPP_Message_t*>(decode(&asn_DEF_LPP_Message, &asn_DEF_LPP_Unsupported, buffer, size, nullptr, reason)));
}


Lpp_Ptr decode_lpp_lenient(const uint8_t* buffer, size_t size, bool* accepted, std::string* reason)
{
    return Lpp_Ptr(static_cast<LPP_Message_t*>(decode(&asn_DEF_LPP_Message, &asn_DEF_LPP_Unsupported, buffer, size, accepted, reason)));
}


std::vector<uint8_t> encode_type(const asn_TYPE_descriptor_t* td, const void* sptr)
{
    std::vector<uint8_t> out;
    void* buffer = nullptr;
    const ssize_t n = uper_encode_to_new_buffer(td, nullptr, sptr, &buffer);
    if (n > 0 && buffer != nullptr)
        {
            const auto* first = static_cast<const uint8_t*>(buffer);
            out.assign(first, first + n);
        }
    free(buffer);
    return out;
}


std::vector<uint8_t> encode_ulp(ULP_PDU_t* pdu)
{
    std::vector<uint8_t> out;
    // The length field has a fixed size, so the second pass gives the same size
    pdu->length = 0;
    void* buffer = nullptr;
    ssize_t n = uper_encode_to_new_buffer(&asn_DEF_ULP_PDU, nullptr, pdu, &buffer);
    free(buffer);
    buffer = nullptr;
    if (n < 2 || static_cast<size_t>(n) > MAX_ULP_PDU_SIZE)
        {
            return out;
        }
    pdu->length = n;
    const ssize_t n2 = uper_encode_to_new_buffer(&asn_DEF_ULP_PDU, nullptr, pdu, &buffer);
    if (n2 == n && buffer != nullptr && asn_check_constraints(&asn_DEF_ULP_PDU, pdu, nullptr, nullptr) == 0)
        {
            const auto* first = static_cast<const uint8_t*>(buffer);
            out.assign(first, first + n);
        }
    free(buffer);
    return out;
}


std::vector<uint8_t> encode_lpp(const LPP_Message_t* msg)
{
    std::vector<uint8_t> out;
    if (asn_check_constraints(&asn_DEF_LPP_Message, msg, nullptr, nullptr) != 0)
        {
            return out;
        }
    void* buffer = nullptr;
    const ssize_t n = uper_encode_to_new_buffer(&asn_DEF_LPP_Message, nullptr, msg, &buffer);
    if (n > 0 && buffer != nullptr)
        {
            const auto* first = static_cast<const uint8_t*>(buffer);
            out.assign(first, first + n);
        }
    free(buffer);
    return out;
}
}  // namespace supl_lpp
