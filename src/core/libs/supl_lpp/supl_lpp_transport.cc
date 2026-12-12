/*!
 * \file supl_lpp_transport.cc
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

#include "supl_lpp_transport.h"
#include "rtklib_tls.h"
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

namespace
{
using Clock = std::chrono::steady_clock;

const int WAIT_SLICE_MS = 20;

int remaining_ms(const Clock::time_point& deadline)
{
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
    return left > 0 ? static_cast<int>(std::min<int64_t>(left, INT_MAX)) : 0;
}


// Waits for an event on the socket, for one slice at most
void wait_socket(int fd, int events, const Clock::time_point& deadline)
{
    struct pollfd p;
    p.fd = fd;
    p.events = static_cast<decltype(p.events)>(events);
    p.revents = 0;
    const int wait_ms = std::max(1, std::min(WAIT_SLICE_MS, remaining_ms(deadline)));
    if (poll(&p, 1, wait_ms) < 0 && errno != EINTR)
        {
            usleep(1000);
        }
}


bool set_nonblocking(int fd)
{
    const int flags = fcntl(fd, F_GETFL, 0);
    return flags >= 0 && fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}


// Non-blocking TCP connection to the first address that answers
int tcp_connect(const std::string& server, int port, const Clock::time_point& deadline)
{
    struct addrinfo hint;
    memset(&hint, 0, sizeof(hint));
    hint.ai_family = AF_UNSPEC;
    hint.ai_socktype = SOCK_STREAM;
    struct addrinfo* list = nullptr;
    if (getaddrinfo(server.c_str(), std::to_string(port).c_str(), &hint, &list) != 0)
        {
            return -1;
        }
    int fd = -1;
    for (const struct addrinfo* aip = list; aip != nullptr && fd < 0; aip = aip->ai_next)
        {
            const int s = socket(aip->ai_family, aip->ai_socktype, aip->ai_protocol);
            if (s < 0)
                {
                    continue;
                }
            bool connected = false;
            if (set_nonblocking(s))
                {
                    if (connect(s, aip->ai_addr, aip->ai_addrlen) == 0)
                        {
                            connected = true;
                        }
                    else if (errno == EINPROGRESS)
                        {
                            struct pollfd p;
                            p.fd = s;
                            p.events = POLLOUT;
                            while (!connected && remaining_ms(deadline) > 0)
                                {
                                    p.revents = 0;
                                    const int ready = poll(&p, 1, remaining_ms(deadline));
                                    if (ready < 0 && errno == EINTR)
                                        {
                                            continue;
                                        }
                                    int so_error = 0;
                                    socklen_t len = sizeof(so_error);
                                    if (ready <= 0 || getsockopt(s, SOL_SOCKET, SO_ERROR, &so_error, &len) != 0 || so_error != 0)
                                        {
                                            break;
                                        }
                                    connected = true;
                                }
                        }
                }
            if (connected)
                {
                    fd = s;
                }
            else
                {
                    ::close(s);
                }
        }
    freeaddrinfo(list);
    return fd;
}
}  // namespace


class Supl_Lpp_Tls_Stream::Impl
{
public:
    std::unique_ptr<Rtklib_Tls_Client> tls;
    std::string error;
    int fd = -1;
    int timeout_ms = 10000;
};


Supl_Lpp_Tls_Stream::Supl_Lpp_Tls_Stream() : d_impl(new Impl())
{
}


Supl_Lpp_Tls_Stream::~Supl_Lpp_Tls_Stream()
{
    close();
}


std::string Supl_Lpp_Tls_Stream::last_error() const
{
    return d_impl->error;
}


void Supl_Lpp_Tls_Stream::close()
{
    d_impl->tls.reset();
    if (d_impl->fd >= 0)
        {
            ::close(d_impl->fd);
            d_impl->fd = -1;
        }
}


bool Supl_Lpp_Tls_Stream::open(const std::string& server, int port, int timeout_ms)
{
    close();
    d_impl->error.clear();
    d_impl->timeout_ms = std::max(1, timeout_ms);
    if (server.empty() || port < 1 || port > 65535)
        {
            d_impl->error = "invalid server name or port";
            return false;
        }
    const Clock::time_point deadline = Clock::now() + std::chrono::milliseconds(d_impl->timeout_ms);
    char msg[MAXSTRMSG] = "";

    d_impl->tls.reset(new Rtklib_Tls_Client(server));
    if (!d_impl->tls->initialize(msg))
        {
            d_impl->error = msg;
            close();
            return false;
        }
    d_impl->fd = tcp_connect(server, port, deadline);
    if (d_impl->fd < 0)
        {
            d_impl->error = "TCP connection failed";
            close();
            return false;
        }
    for (;;)
        {
            const int done = d_impl->tls->handshake(d_impl->fd, msg);
            if (done == 1)
                {
                    return true;
                }
            if (done < 0 || remaining_ms(deadline) == 0)
                {
                    d_impl->error = done < 0 ? std::string(msg) : std::string("TLS handshake timed out");
                    close();
                    return false;
                }
            wait_socket(d_impl->fd, POLLIN, deadline);
        }
}


bool Supl_Lpp_Tls_Stream::read_exact(uint8_t* buffer, size_t size)
{
    if (!d_impl->tls || d_impl->fd < 0)
        {
            d_impl->error = "not connected";
            return false;
        }
    const Clock::time_point deadline = Clock::now() + std::chrono::milliseconds(d_impl->timeout_ms);
    char msg[MAXSTRMSG] = "";
    size_t done = 0;
    while (done < size)
        {
            const int chunk = static_cast<int>(std::min<size_t>(size - done, 65536));
            const int n = d_impl->tls->read(buffer + done, chunk, msg);
            if (n < 0)
                {
                    d_impl->error = msg;
                    return false;
                }
            if (n > 0)
                {
                    done += static_cast<size_t>(n);
                    continue;
                }
            if (remaining_ms(deadline) == 0)
                {
                    d_impl->error = "read timed out";
                    return false;
                }
            wait_socket(d_impl->fd, POLLIN, deadline);
        }
    return true;
}


bool Supl_Lpp_Tls_Stream::write_all(const uint8_t* buffer, size_t size)
{
    if (!d_impl->tls || d_impl->fd < 0)
        {
            d_impl->error = "not connected";
            return false;
        }
    const Clock::time_point deadline = Clock::now() + std::chrono::milliseconds(d_impl->timeout_ms);
    char msg[MAXSTRMSG] = "";
    size_t done = 0;
    bool blocked_before = false;
    while (done < size)
        {
            const int chunk = static_cast<int>(std::min<size_t>(size - done, 65536));
            const int n = d_impl->tls->write(buffer + done, chunk, msg);
            if (n < 0)
                {
                    d_impl->error = msg;
                    return false;
                }
            if (n > 0)
                {
                    done += static_cast<size_t>(n);
                    blocked_before = false;
                    continue;
                }
            if (remaining_ms(deadline) == 0)
                {
                    d_impl->error = "write timed out";
                    return false;
                }
            // A write can also be waiting for the peer
            wait_socket(d_impl->fd, blocked_before ? POLLIN : POLLOUT, deadline);
            blocked_before = true;
        }
    return true;
}
