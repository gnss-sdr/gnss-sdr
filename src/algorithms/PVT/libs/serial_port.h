/*!
 * \file serial_port.h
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

#ifndef GNSS_SDR_SERIAL_PORT_H
#define GNSS_SDR_SERIAL_PORT_H

#include <cstdint>
#include <string>
#include <termios.h>  // for speed_t

/** \addtogroup PVT
 * \{ */
/** \addtogroup PVT_libs
 * \{ */


/*!
 * \brief Returns the termios speed of a line speed in baud. A speed that is
 * not supported is replaced by 9600 baud, with a warning in the log.
 */
speed_t serial_port_speed(int32_t baudrate);

/*!
 * \brief Sets a terminal to 8 data bits, no parity and one stop bit at the
 * given speed, in baud, with no output processing. Returns false if the
 * settings could not be applied.
 */
bool serial_port_configure(int fd, int32_t baudrate);

/*!
 * \brief Opens a serial device in blocking mode and sets its line speed, in
 * baud. Returns the file descriptor, or -1 if the device could not be opened.
 */
int serial_port_open(const std::string& serial_device, int32_t baudrate);


/** \} */
/** \} */
#endif  // GNSS_SDR_SERIAL_PORT_H
