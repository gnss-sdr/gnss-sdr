/*!
 * \file tracking_dump_socket_sink.h
 * \brief Sends the tracking dump records of a channel to a Unix domain stream
 * socket instead of writing them to a file.
 *
 * The sink connects to the socket the first time it has a record and starts
 * the stream with an 8-byte header:
 *
 *   uint8  version, 1
 *   char   system, 'G', 'R', 'E', 'C', 'J' or 'S'
 *   char   signal[2], "1C", "1G", "1B", "B1"...
 *   uint32 channel
 *
 * followed by records, exactly as dll_pll_veml_tracking::log_data() would
 * write them to the dump file (Tracking_XX.dump=true, dump_mat=false), until
 * the sink is destroyed. Integers and floats are in host byte order, like the
 * dump file.
 *
 * A stream socket has back-pressure: a reader that is slower than the
 * tracking makes send() wait instead of losing records. That suits a file
 * replay, where tracking only runs slower. The wait has a limit: a reader
 * that takes no data from a channel for the timeout ends that stream, and no
 * channel waits for that reader again, so that a dead reader costs one
 * timeout in total. Records are sent in batches; flush() sends what is left,
 * and so does the destructor.
 *
 * An example reader is in utils/tracking-dump-reader.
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

#ifndef GNSS_SDR_TRACKING_DUMP_SOCKET_SINK_H
#define GNSS_SDR_TRACKING_DUMP_SOCKET_SINK_H

#include <boost/asio.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <utility>
#include <vector>

/** \addtogroup Tracking
 * \{ */
/** \addtogroup Tracking_libs
 * \{ */

#if USE_BOOST_ASIO_IO_CONTEXT
using b_io_context = boost::asio::io_context;
#else
using b_io_context = boost::asio::io_service;
#endif

class Tracking_Dump_Socket_Sink
{
public:
    static constexpr std::size_t dump_record_size = 112;
    static constexpr std::size_t header_size = 8;
    static constexpr std::size_t records_per_write = 16;

    Tracking_Dump_Socket_Sink(std::string path, char system, const char* signal, uint32_t timeout_ms)
        : socket_(io_context_),
          path_(std::move(path)),
          reader_timed_out_(reader_state(path_)),
          timeout_(timeout_ms),
          system_(system)
    {
        signal_[0] = signal[0];
        signal_[1] = signal[0] != '\0' ? signal[1] : '\0';
        pending_.reserve(header_size + records_per_write * dump_record_size);
    }

    ~Tracking_Dump_Socket_Sink()
    {
        try
            {
                flush();
            }
        catch (const std::exception&)
            {
                // What is left stays unsent
                failed_ = true;
            }
    }

    Tracking_Dump_Socket_Sink(const Tracking_Dump_Socket_Sink&) = delete;
    Tracking_Dump_Socket_Sink& operator=(const Tracking_Dump_Socket_Sink&) = delete;
    Tracking_Dump_Socket_Sink(Tracking_Dump_Socket_Sink&&) = delete;
    Tracking_Dump_Socket_Sink& operator=(Tracking_Dump_Socket_Sink&&) = delete;

    /*!
     * \brief Adds one record. Returns false once the stream is broken (nobody
     * listening, the reader went away or took no data for the timeout);
     * records after that are dropped. Waits when the reader is behind.
     */
    bool send(uint32_t channel, const char* record)
    {
        if (failed_)
            {
                return false;
            }
        if (!connected_ && !connect(channel))
            {
                return false;
            }
        pending_.insert(pending_.end(), record, record + dump_record_size);
        if (pending_.size() >= records_per_write * dump_record_size)
            {
                return flush();
            }
        return true;
    }

    /*! \brief Sends the records collected so far. */
    bool flush()
    {
        if (failed_ || !connected_ || pending_.empty())
            {
                return !failed_;
            }
        std::size_t sent = 0;
        auto deadline = std::chrono::steady_clock::now() + timeout_;
        while (sent < pending_.size() && !failed_)
            {
                boost::system::error_code error;
                const std::size_t n = socket_.write_some(boost::asio::buffer(pending_.data() + sent, pending_.size() - sent), error);
                if (n > 0)
                    {
                        sent += n;
                        deadline = std::chrono::steady_clock::now() + timeout_;
                    }
                else if (error && error != boost::asio::error::would_block && error != boost::asio::error::try_again)
                    {
                        fail(error.message());
                    }
                else
                    {
                        // The socket is full
                        wait_for_reader(deadline);
                    }
            }
        pending_.clear();
        return !failed_;
    }

    //! The error that ended the stream, empty while it is fine.
    const std::string& error_message() const { return error_message_; }

private:
    bool fail(const std::string& reason)
    {
        failed_ = true;
        error_message_ = reason;
        return false;
    }

    static std::string system_error_message()
    {
        return boost::system::error_code(errno, boost::system::system_category()).message();
    }

    // The channels that send to the same socket path share this flag.
    static std::shared_ptr<std::atomic<bool>> reader_state(const std::string& path)
    {
        static std::mutex mutex;
        static std::map<std::string, std::weak_ptr<std::atomic<bool>>> states;
        const std::lock_guard<std::mutex> lock(mutex);
        auto& entry = states[path];
        auto state = entry.lock();
        if (!state)
            {
                state = std::make_shared<std::atomic<bool>>(false);
                entry = state;
            }
        return state;
    }

    // Waits until the socket takes data again; fails at the deadline.
    void wait_for_reader(std::chrono::steady_clock::time_point deadline)
    {
        if (reader_timed_out_->load())
            {
                fail("the reader timed out on another channel");
                return;
            }
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline)
            {
                // No channel waits for this reader again
                reader_timed_out_->store(true);
                fail("the reader took no data for " + std::to_string(timeout_.count()) + " ms");
                return;
            }
        const auto left_ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count() + 1;
        pollfd descriptor = pollfd();
        descriptor.fd = socket_.native_handle();
        descriptor.events = POLLOUT;
        // Short waits, to see the timeout of another channel
        if (::poll(&descriptor, 1, static_cast<int>(std::min<int64_t>(left_ms, 100))) < 0 && errno != EINTR)
            {
                fail(system_error_message());
            }
    }

    bool connect(uint32_t channel)
    {
        boost::system::error_code error;
        boost::asio::local::stream_protocol::endpoint endpoint;
        try
            {
                endpoint = boost::asio::local::stream_protocol::endpoint(path_);
            }
        catch (const boost::system::system_error& e)
            {
                // The path does not fit in a socket address.
                return fail(e.what());
            }
        // The error_code overloads also return void on some Boost versions.
        // NOLINTNEXTLINE(bugprone-unused-return-value)
        socket_.open(endpoint.protocol(), error);
        if (!error)
            {
                // Non-blocking: no call waits longer than the timeout
                // NOLINTNEXTLINE(bugprone-unused-return-value)
                socket_.non_blocking(true, error);
            }
        if (error)
            {
                return fail(error.message());
            }
        // Not the Asio connect(), which waits without a limit
        const auto deadline = std::chrono::steady_clock::now() + timeout_;
        while (::connect(socket_.native_handle(), endpoint.data(), static_cast<socklen_t>(endpoint.size())) != 0)
            {
                if (errno != EAGAIN)
                    {
                        return fail(system_error_message());
                    }
                // The listener has no room for the connection yet
                if (reader_timed_out_->load())
                    {
                        return fail("the reader timed out on another channel");
                    }
                if (std::chrono::steady_clock::now() >= deadline)
                    {
                        reader_timed_out_->store(true);
                        return fail("the listener took no connection for " + std::to_string(timeout_.count()) + " ms");
                    }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        connected_ = true;
        std::array<char, header_size> header{};
        header[0] = 1;
        header[1] = system_;
        header[2] = signal_[0];
        header[3] = signal_[1];
        std::memcpy(&header[4], &channel, sizeof(channel));
        pending_.assign(header.begin(), header.end());
        return true;
    }

    b_io_context io_context_;
    boost::asio::local::stream_protocol::socket socket_;
    std::string path_;
    std::vector<char> pending_;
    std::string error_message_;
    std::shared_ptr<std::atomic<bool>> reader_timed_out_;
    std::chrono::milliseconds timeout_;
    char system_;
    char signal_[2]{};
    bool connected_{false};
    bool failed_{false};
};

/** \} */
/** \} */
#endif  // GNSS_SDR_TRACKING_DUMP_SOCKET_SINK_H
