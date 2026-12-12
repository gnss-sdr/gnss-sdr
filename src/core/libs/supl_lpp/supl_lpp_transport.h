/*!
 * \file supl_lpp_transport.h
 * \brief Byte stream used by the SUPL 2.0 session, and its TLS implementation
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

#ifndef GNSS_SDR_SUPL_LPP_TRANSPORT_H
#define GNSS_SDR_SUPL_LPP_TRANSPORT_H

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

/** \addtogroup Core
 * \{ */
/** \addtogroup Core_Receiver_Library
 * \{ */


/*!
 * \brief Two-call byte stream the SUPL session talks to: a TLS connection, a
 * replay of captured messages or a fuzzer.
 */
class Supl_Lpp_Byte_Stream
{
public:
    virtual ~Supl_Lpp_Byte_Stream() = default;

    //! Reads exactly \a size octets. Returns false on error, end or timeout.
    virtual bool read_exact(uint8_t* buffer, size_t size) = 0;

    //! Writes \a size octets. Returns false on error or timeout.
    virtual bool write_all(const uint8_t* buffer, size_t size) = 0;
};


/*!
 * \brief TLS 1.2-or-newer connection to a SUPL server. The certificate chain
 * and the host name are verified against the system trust store.
 */
class Supl_Lpp_Tls_Stream : public Supl_Lpp_Byte_Stream
{
public:
    Supl_Lpp_Tls_Stream();
    ~Supl_Lpp_Tls_Stream();

    Supl_Lpp_Tls_Stream(const Supl_Lpp_Tls_Stream&) = delete;
    Supl_Lpp_Tls_Stream& operator=(const Supl_Lpp_Tls_Stream&) = delete;

    /*!
     * \brief Connects and completes the TLS handshake.
     * \param timeout_ms Deadline of this call and of each later read or write.
     */
    bool open(const std::string& server, int port, int timeout_ms);

    void close();

    bool read_exact(uint8_t* buffer, size_t size) override;
    bool write_all(const uint8_t* buffer, size_t size) override;

    //! Reason of the last failure
    std::string last_error() const;

private:
    class Impl;
    std::unique_ptr<Impl> d_impl;
};


/** \} */
/** \} */
#endif  // GNSS_SDR_SUPL_LPP_TRANSPORT_H
