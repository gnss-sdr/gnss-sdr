/*!
 * \file serial_port.cc
 * \brief Functions that open a serial device and set its line speed
 * \author Carles Fernandez-Prades, 2026. cfernandez(at)cttc.es
 *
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

#include "serial_port.h"
#include <cerrno>        // for errno
#include <fcntl.h>       // for open, fcntl
#include <system_error>  // for std::generic_category

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif

namespace
{
struct Serial_Speed
{
    int32_t baudrate;
    speed_t speed;
};


const Serial_Speed serial_speeds[] = {
    {4800, B4800},
    {9600, B9600},
    {19200, B19200},
    {38400, B38400},
    {57600, B57600},
    {115200, B115200},
    {230400, B230400},
#ifdef B460800
    {460800, B460800},
#endif
#ifdef B921600
    {921600, B921600},
#endif
};


std::string supported_baudrates()
{
    std::string text;
    for (const auto& entry : serial_speeds)
        {
            if (!text.empty())
                {
                    text += ", ";
                }
            text += std::to_string(entry.baudrate);
        }
    return text;
}
}  // namespace


speed_t serial_port_speed(int32_t baudrate)
{
    for (const auto& entry : serial_speeds)
        {
            if (entry.baudrate == baudrate)
                {
                    return entry.speed;
                }
        }
    LOG(WARNING) << "Serial line speed of " << baudrate << " baud is not supported (accepted values: "
                 << supported_baudrates() << "). Using 9600 baud.";
    return B9600;
}


bool serial_port_configure(int fd, int32_t baudrate)
{
    termios options = termios();
    if (tcgetattr(fd, &options) == -1)
        {
            return false;
        }
    const speed_t speed = serial_port_speed(baudrate);

    // 8 data bits, no parity, one stop bit, enable receiver, ignore control lines
    options.c_cflag = CS8 | CLOCAL | CREAD;
    options.c_iflag = IGNPAR;
    // send the bytes as written, with no newline translation
    options.c_oflag &= ~static_cast<tcflag_t>(OPOST | ONLCR);
    // do not echo back what the device sends
    options.c_lflag = 0;
    if (cfsetispeed(&options, speed) == -1 || cfsetospeed(&options, speed) == -1)
        {
            return false;
        }
    if (tcsetattr(fd, TCSANOW, &options) == -1)
        {
            return false;
        }

    // tcsetattr succeeds if any of the settings was applied
    termios applied = termios();
    if (tcgetattr(fd, &applied) == -1)
        {
            return false;
        }
    return cfgetospeed(&applied) == speed;
}


int serial_port_open(const std::string& serial_device, int32_t baudrate)
{
    const int fd = open(serial_device.c_str(), O_RDWR | O_NOCTTY | O_NDELAY | O_CLOEXEC);
    if (fd == -1)
        {
            const int error = errno;
            LOG(WARNING) << "Could not open the serial device " << serial_device << ": " << std::generic_category().message(error);
            return fd;
        }

    if (fcntl(fd, F_SETFL, 0) == -1)
        {
            LOG(INFO) << "Error enabling direct I/O";  // clear all flags on descriptor, enable direct I/O
        }
    if (!serial_port_configure(fd, baudrate))
        {
            LOG(WARNING) << "Could not set the line speed of " << serial_device;
        }
    return fd;
}
