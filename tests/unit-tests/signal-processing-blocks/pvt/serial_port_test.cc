/*!
 * \file serial_port_test.cc
 * \brief Unit tests for the serial port settings of the NMEA and RTCM printers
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

#include "an_packet_printer.h"
#include "nmea_printer.h"
#include "rtcm_printer.h"
#include "serial_port.h"
#include "signal_enabled_flags.h"
#include <gtest/gtest.h>
#include <cstdlib>  // for posix_openpt, grantpt, unlockpt, ptsname
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <termios.h>
#include <unistd.h>

#if defined(GTEST_SKIP)
#define GNSSSDR_SERIAL_PORT_TEST_SKIP() GTEST_SKIP()
#else
// GoogleTest < 1.10 has no GTEST_SKIP(); record a success and leave the test
#define GNSSSDR_SERIAL_PORT_TEST_SKIP() return GTEST_SUCCEED() << "Test skipped: "
#endif

namespace serial_port_test
{
class Pseudo_Terminal
{
public:
    Pseudo_Terminal() : d_master(posix_openpt(O_RDWR | O_NOCTTY)), d_slave(-1)
    {
        if (d_master != -1 && grantpt(d_master) == 0 && unlockpt(d_master) == 0)
            {
                const char* name = ptsname(d_master);
                if (name != nullptr)
                    {
                        // held open so that the settings last between users
                        d_slave = open(name, O_RDWR | O_NOCTTY);
                        if (d_slave != -1)
                            {
                                d_slave_name = name;
                            }
                    }
            }
    }

    ~Pseudo_Terminal()
    {
        if (d_slave != -1)
            {
                close(d_slave);
            }
        if (d_master != -1)
            {
                close(d_master);
            }
    }

    Pseudo_Terminal(const Pseudo_Terminal&) = delete;
    Pseudo_Terminal& operator=(const Pseudo_Terminal&) = delete;

    //! Name of the slave device, empty if there is no pseudo-terminal
    const std::string& slave_name() const
    {
        return d_slave_name;
    }

    //! Reads the settings of the slave device
    bool get_settings(termios* settings) const
    {
        return tcgetattr(d_slave, settings) == 0;
    }

    //! Reads what was written to the slave device
    std::string receive() const
    {
        std::string data;
        pollfd master = pollfd();
        master.fd = d_master;
        master.events = POLLIN;
        if (poll(&master, 1, 1000) == 1)
            {
                char buffer[64];
                const ssize_t n = read(d_master, buffer, sizeof(buffer));
                if (n > 0)
                    {
                        data.assign(buffer, static_cast<size_t>(n));
                    }
            }
        return data;
    }

private:
    std::string d_slave_name;
    int d_master;
    int d_slave;
};
}  // namespace serial_port_test


TEST(SerialPortTest, SpeedMapping)
{
    EXPECT_EQ(static_cast<speed_t>(B4800), serial_port_speed(4800));
    EXPECT_EQ(static_cast<speed_t>(B9600), serial_port_speed(9600));
    EXPECT_EQ(static_cast<speed_t>(B19200), serial_port_speed(19200));
    EXPECT_EQ(static_cast<speed_t>(B38400), serial_port_speed(38400));
    EXPECT_EQ(static_cast<speed_t>(B57600), serial_port_speed(57600));
    EXPECT_EQ(static_cast<speed_t>(B115200), serial_port_speed(115200));
    EXPECT_EQ(static_cast<speed_t>(B230400), serial_port_speed(230400));
#ifdef B460800
    EXPECT_EQ(static_cast<speed_t>(B460800), serial_port_speed(460800));
#else
    EXPECT_EQ(static_cast<speed_t>(B9600), serial_port_speed(460800));
#endif
#ifdef B921600
    EXPECT_EQ(static_cast<speed_t>(B921600), serial_port_speed(921600));
#else
    EXPECT_EQ(static_cast<speed_t>(B9600), serial_port_speed(921600));
#endif

    // values out of the table fall back to 9600 baud
    EXPECT_EQ(static_cast<speed_t>(B9600), serial_port_speed(0));
    EXPECT_EQ(static_cast<speed_t>(B9600), serial_port_speed(-115200));
    EXPECT_EQ(static_cast<speed_t>(B9600), serial_port_speed(14400));
    EXPECT_EQ(static_cast<speed_t>(B9600), serial_port_speed(115201));
}


TEST(SerialPortTest, SetsLineSpeed)
{
    const serial_port_test::Pseudo_Terminal pty;
    if (pty.slave_name().empty())
        {
            GNSSSDR_SERIAL_PORT_TEST_SKIP() << "no pseudo-terminal available";
        }

    const int fd = serial_port_open(pty.slave_name(), 115200);
    ASSERT_NE(-1, fd);

    termios settings = termios();
    ASSERT_EQ(0, tcgetattr(fd, &settings));
    EXPECT_EQ(static_cast<speed_t>(B115200), cfgetospeed(&settings));
    EXPECT_EQ(static_cast<speed_t>(B115200), cfgetispeed(&settings));

    // 8 data bits, no parity, one stop bit
    EXPECT_EQ(static_cast<tcflag_t>(CS8), settings.c_cflag & CSIZE);
    EXPECT_EQ(0U, settings.c_cflag & PARENB);
    EXPECT_EQ(0U, settings.c_cflag & CSTOPB);
    EXPECT_NE(0U, settings.c_cflag & CLOCAL);
    EXPECT_NE(0U, settings.c_cflag & CREAD);

    // bytes are sent as written
    EXPECT_EQ(0U, settings.c_oflag & OPOST);
    const std::string sent("\xD3\n\r\n\x55", 5);
    ASSERT_EQ(static_cast<ssize_t>(sent.size()), write(fd, sent.data(), sent.size()));
    EXPECT_EQ(sent, pty.receive());

    // what the device sends is not echoed back
    EXPECT_EQ(0U, settings.c_lflag & ECHO);

    // the descriptor stays in blocking mode
    const int flags = fcntl(fd, F_GETFL);
    ASSERT_NE(-1, flags);
    EXPECT_EQ(0, flags & O_NONBLOCK);

    // an unsupported speed sets 9600 baud
    EXPECT_TRUE(serial_port_configure(fd, 123456));
    ASSERT_EQ(0, tcgetattr(fd, &settings));
    EXPECT_EQ(static_cast<speed_t>(B9600), cfgetospeed(&settings));

    close(fd);
}


TEST(SerialPortTest, NotATerminal)
{
    EXPECT_EQ(-1, serial_port_open("/this/device/does/not/exist", 9600));

    // a device without line settings is still opened
    const int fd = serial_port_open("/dev/null", 9600);
    ASSERT_NE(-1, fd);
    EXPECT_FALSE(serial_port_configure(fd, 9600));
    close(fd);
}


TEST(SerialPortTest, PrintersSetLineSpeed)
{
    const serial_port_test::Pseudo_Terminal pty;
    if (pty.slave_name().empty())
        {
            GNSSSDR_SERIAL_PORT_TEST_SKIP() << "no pseudo-terminal available";
        }
    termios settings = termios();

    {
        const Nmea_Printer nmea_printer("", false, true, pty.slave_name(), ".", 57600);
        ASSERT_TRUE(pty.get_settings(&settings));
        EXPECT_EQ(static_cast<speed_t>(B57600), cfgetospeed(&settings));
    }
    {
        // default speed
        const Nmea_Printer nmea_printer("", false, true, pty.slave_name());
        ASSERT_TRUE(pty.get_settings(&settings));
        EXPECT_EQ(static_cast<speed_t>(B9600), cfgetospeed(&settings));
    }
    {
        const Rtcm_Printer rtcm_printer("", false, false, true, 2101, 1234, pty.slave_name(), GPS_1C, true, ".", 230400);
        ASSERT_TRUE(pty.get_settings(&settings));
        EXPECT_EQ(static_cast<speed_t>(B230400), cfgetospeed(&settings));
    }
    {
        // default speed
        const Rtcm_Printer rtcm_printer("", false, false, true, 2101, 1234, pty.slave_name(), GPS_1C);
        ASSERT_TRUE(pty.get_settings(&settings));
        EXPECT_EQ(static_cast<speed_t>(B9600), cfgetospeed(&settings));
    }
    {
        const An_Packet_Printer an_printer(pty.slave_name());
        ASSERT_TRUE(pty.get_settings(&settings));
        EXPECT_EQ(static_cast<speed_t>(B115200), cfgetospeed(&settings));
    }
}
