/*!
 * \file tcp_cmd_interface_test.cc
 * \brief Tests for the telecommand TCP interface
 * \author Miodrag Obradovic, 2026.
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

#include "pvt_interface.h"
#include "tcp_cmd_interface.h"
#include <gtest/gtest.h>
#include <arpa/inet.h>
#include <array>
#include <chrono>
#include <ctime>
#include <map>
#include <memory>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <sys/time.h>
#include <thread>
#include <unistd.h>

class TelecommandTestPvt : public PvtInterface
{
public:
    std::string role() override { return "PVT"; }
    std::string implementation() override { return "TelecommandTestPvt"; }
    size_t item_size() override { return 0; }
    void connect(gr::top_block_sptr /*top_block*/) override {}
    void disconnect(gr::top_block_sptr /*top_block*/) override {}
    gr::basic_block_sptr get_left_block() override { return nullptr; }
    gr::basic_block_sptr get_right_block() override { return nullptr; }
    void reset() override {}
    void clear_ephemeris() override {}
    void clear_ephemeris_keep_almanac() override {}
    std::map<int, Gps_Ephemeris> get_gps_ephemeris() const override { return {}; }
    std::map<int, Galileo_Ephemeris> get_galileo_ephemeris() const override { return {}; }
    std::map<int, Beidou_Dnav_Ephemeris> get_beidou_dnav_ephemeris() const override { return {}; }
    std::map<int, Gps_Almanac> get_gps_almanac() const override { return {}; }
    std::map<int, Galileo_Almanac> get_galileo_almanac() const override { return {}; }
    std::map<int, Beidou_Dnav_Almanac> get_beidou_dnav_almanac() const override { return {}; }
    std::map<int, Gps_CNAV_Ephemeris> get_gps_cnav_ephemeris() const override { return {}; }
    std::map<int, Glonass_Gnav_Ephemeris> get_glonass_ephemeris() const override { return {}; }
    std::map<int, Glonass_Gnav_Almanac> get_glonass_almanac() const override { return {}; }
    Glonass_Gnav_Utc_Model get_glonass_utc_model() const override { return {}; }
    bool get_latest_PVT(double* longitude_deg, double* latitude_deg, double* height_m, double* ground_speed_kmh, double* course_over_ground_deg, time_t* UTC_time) override
    {
        *longitude_deg = 1.98558393;
        *latitude_deg = 41.2750209;
        *height_m = 1234.5;
        *ground_speed_kmh = 87.4;
        *course_over_ground_deg = 187.3;
        *UTC_time = 1491166953;  // 02/04/2017 21:02:33
        return true;
    }
};


class TcpCmdInterfaceTest : public ::testing::Test
{
protected:
    // Sends a command and returns all that the server answers up to last_line
    std::string send_command(const std::string& command, const std::string& last_line) const
    {
        const sockaddr_in address = server_address();
        int fd = -1;
        for (int attempt = 0; attempt < 100 && fd < 0; attempt++)
            {
                fd = socket(AF_INET, SOCK_STREAM, 0);
                if (connect(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0)
                    {
                        close(fd);
                        fd = -1;
                        std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    }
            }
        if (fd < 0)
            {
                return "";
            }
        timeval timeout{};
        timeout.tv_sec = 5;
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

        std::string response;
        const std::string line = command + "\n";
        if (send(fd, line.data(), line.size(), 0) == static_cast<ssize_t>(line.size()))
            {
                std::array<char, 1024> buffer{};
                ssize_t received = 0;
                while ((response.find(last_line) == std::string::npos || response.back() != '\n') &&
                       (received = recv(fd, buffer.data(), buffer.size(), 0)) > 0)
                    {
                        response.append(buffer.data(), static_cast<size_t>(received));
                    }
            }
        close(fd);
        return response;
    }

private:
    // The server has no stop method: one server is started for the whole
    // process and left running until it ends
    static sockaddr_in server_address()
    {
        static const sockaddr_in address = start_server();
        return address;
    }

    static sockaddr_in start_server()
    {
        // Ask the system for a free port
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = 0;
        socklen_t length = sizeof(address);
        const int fd = socket(AF_INET, SOCK_STREAM, 0);
        const bool port_found = fd >= 0 &&
                                bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 &&
                                getsockname(fd, reinterpret_cast<sockaddr*>(&address), &length) == 0;
        if (fd >= 0)
            {
                close(fd);
            }
        if (!port_found)
            {
                address.sin_port = 0;  // the test fails when it cannot connect
                return address;
            }

        auto* cmd_interface = new TcpCmdInterface;  // used by the server thread, never deleted
        cmd_interface->set_pvt(std::make_shared<TelecommandTestPvt>());
        const int port = ntohs(address.sin_port);
        std::thread([cmd_interface, port] { cmd_interface->run_cmd_server(port); }).detach();
        return address;
    }
};


TEST_F(TcpCmdInterfaceTest, StatusReportsPvtWithoutRounding)
{
    EXPECT_EQ(send_command("status", "Course over ground"),
        "- Receiver UTC Time: 02/04/2017 21:02:33\n"
        "- Receiver Position WGS84 [Lat, Long, H]: 41.2750209, 1.98558393, 1234.500\n"
        "- Receiver Speed over Ground [km/h]: 87.4\n"
        "- Receiver Course over ground [deg]: 187.3\n");
}
