/*!
 * \file supl_lpp_codec.h
 * \brief Encoding and decoding of ULP and LPP messages. Internal to the
 * library: this header exposes protocol types.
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

#ifndef GNSS_SDR_SUPL_LPP_CODEC_H
#define GNSS_SDR_SUPL_LPP_CODEC_H

#include <LPP-Message.h>
#include <LPP-MessageBody.h>
#include <ULP-PDU.h>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <new>
#include <string>
#include <vector>

namespace supl_lpp
{
//! Largest ULP message: its length field has 16 bits
const size_t MAX_ULP_PDU_SIZE = 65535;

struct Ulp_Deleter
{
    void operator()(ULP_PDU_t* pdu) const;
};

struct Lpp_Deleter
{
    void operator()(LPP_Message_t* msg) const;
};

using Ulp_Ptr = std::unique_ptr<ULP_PDU_t, Ulp_Deleter>;
using Lpp_Ptr = std::unique_ptr<LPP_Message_t, Lpp_Deleter>;

//! Zero-initialized object owned by the asn1c structure it is linked to
template <class T>
T* znew()
{
    void* p = calloc(1, sizeof(T));
    if (p == nullptr)
        {
            throw std::bad_alloc();
        }
    return static_cast<T*>(p);
}

//! Allocates the object an optional member points to
template <class T>
T* znew_member(T*& member)
{
    member = znew<T>();
    return member;
}

//! Writes the \a nbits low bits of \a value, most significant first
void set_bits(BIT_STRING_t* bs, uint64_t value, int nbits);

//! Reads a bit string of exactly \a nbits bits. Returns false otherwise.
bool get_bits(const BIT_STRING_t& bs, int nbits, uint64_t* value);

void set_octets(OCTET_STRING_t* os, const uint8_t* data, size_t size);

//! Appends to an asn1c SEQUENCE OF
void add_to_list(void* list, void* element);

/*!
 * \brief Decodes a ULP message. A message is accepted only if it decodes,
 * every octet is consumed, its length field matches, the constraints hold
 * and it carries no element left out of the codec.
 */
Ulp_Ptr decode_ulp(const uint8_t* buffer, size_t size, std::string* reason);

//! Decodes an LPP message under the same acceptance rule
Lpp_Ptr decode_lpp(const uint8_t* buffer, size_t size, std::string* reason);

/*!
 * \brief Decodes an LPP message for its header. A well-formed message is
 * returned even if it carries an element left out of the codec; \a accepted
 * tells which.
 */
Lpp_Ptr decode_lpp_lenient(const uint8_t* buffer, size_t size, bool* accepted, std::string* reason);

//! Encodes a ULP message and fills its length field. Empty on failure.
std::vector<uint8_t> encode_ulp(ULP_PDU_t* pdu);

//! Encodes an LPP message. Empty on failure.
std::vector<uint8_t> encode_lpp(const LPP_Message_t* msg);

//! Encodes a value of any type of the codecs. Empty on failure.
std::vector<uint8_t> encode_type(const asn_TYPE_descriptor_t* td, const void* sptr);
}  // namespace supl_lpp

#endif  // GNSS_SDR_SUPL_LPP_CODEC_H
