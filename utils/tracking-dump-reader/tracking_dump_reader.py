#!/usr/bin/env python3
"""
 tracking_dump_reader.py

 Example reader for the tracking dump socket (Tracking_XX.dump_socket).

 Listens on a Unix domain socket, takes the stream of every tracking channel
 that connects to it, and prints the latest record of each channel. Start it
 before the receiver:

   tracking_dump_reader.py /tmp/gnss-sdr-trk.sock

 and set the same path in the configuration of the receiver:

   Tracking_1C.dump_socket=/tmp/gnss-sdr-trk.sock

 Each channel sends an 8-byte header and then records with the layout of the
 tracking dump file, in host byte order.

 -----------------------------------------------------------------------------

 GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 This file is part of GNSS-SDR.

 Copyright (C) 2026  (see AUTHORS file for a list of contributors)
 SPDX-License-Identifier: GPL-3.0-or-later

 -----------------------------------------------------------------------------
"""

import argparse
import collections
import contextlib
import os
import selectors
import socket
import stat
import struct
import sys
import time

# Stream header: version, system, signal, channel
HEADER = struct.Struct("=Bc2sI")
STREAM_VERSION = 1

# Fields of a record, in the order of dll_pll_veml_tracking::log_data()
RECORD_FIELDS = (
    ("abs_VE", "f"),  # Very Early correlator, magnitude
    ("abs_E", "f"),  # Early correlator, magnitude
    ("abs_P", "f"),  # Prompt correlator, magnitude
    ("abs_L", "f"),  # Late correlator, magnitude
    ("abs_VL", "f"),  # Very Late correlator, magnitude
    ("Prompt_I", "f"),  # Prompt correlator, in-phase
    ("Prompt_Q", "f"),  # Prompt correlator, quadrature
    ("PRN_start_sample_count", "Q"),  # sample at which the next code period starts
    ("acc_carrier_phase_rad", "d"),  # accumulated carrier phase [rad]
    ("carrier_doppler_hz", "f"),  # Doppler shift [Hz]
    ("carrier_doppler_rate_hz", "f"),  # Doppler rate [Hz/s]
    ("code_freq_chips", "f"),  # code frequency [chips/s]
    ("code_freq_rate_chips", "f"),  # code frequency rate [chips/s^2]
    ("carr_error_hz", "f"),  # PLL discriminator [Hz]
    ("carr_error_filt_hz", "f"),  # PLL filter output [Hz]
    ("code_error_chips", "f"),  # DLL discriminator [chips]
    ("code_error_filt_chips", "f"),  # DLL filter output [chips]
    ("CN0_SNV_dB_Hz", "f"),  # C/N0 estimate [dB-Hz]
    ("carrier_lock_test", "f"),  # carrier lock detector
    ("aux1", "f"),  # remnant code phase [samples], to add to PRN_start_sample_count
    ("aux2", "d"),  # same value as PRN_start_sample_count
    ("PRN", "I"),  # satellite
    ("TOW_ms", "Q"),  # time of week [ms], 0 if not known
    ("WN", "I"),  # week number, 0 if not known
)
# "=": host byte order, no padding. 112 bytes.
RECORD = struct.Struct("=" + "".join(code for _, code in RECORD_FIELDS))
Record = collections.namedtuple("Record", [name for name, _ in RECORD_FIELDS])


class ChannelStream:
    """Stream of one tracking channel: a header, then records."""

    def __init__(self):
        self.buffer = bytearray()
        self.channel = None  # not known until the header arrives
        self.system = ""
        self.signal = ""
        self.records = 0
        self.reported = 0
        self.last = None

    def feed(self, data):
        """Takes received bytes and returns the records that they complete."""
        self.buffer += data
        offset = 0
        if self.channel is None:
            if len(self.buffer) < HEADER.size:
                return []
            version, system, signal, channel = HEADER.unpack_from(self.buffer)
            if version != STREAM_VERSION:
                raise ValueError(f"unknown stream version {version}")
            self.system = system.decode("ascii", "replace")
            self.signal = signal.rstrip(b"\0").decode("ascii", "replace")
            self.channel = channel
            offset = HEADER.size
        records = []
        while len(self.buffer) - offset >= RECORD.size:
            records.append(Record._make(RECORD.unpack_from(self.buffer, offset)))
            offset += RECORD.size
        del self.buffer[:offset]
        if records:
            self.records += len(records)
            self.last = records[-1]
        return records


def open_listener(path):
    """Listens on path. A socket file that nobody listens on is replaced."""
    if os.path.lexists(path):
        if not stat.S_ISSOCK(os.lstat(path).st_mode):
            raise OSError("the path exists and is not a socket")
        probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            probe.connect(path)
        except ConnectionRefusedError:
            os.unlink(path)
        else:
            raise OSError("another reader is listening there")
        finally:
            probe.close()
    listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    listener.bind(path)
    # All channels may connect at once
    listener.listen(socket.SOMAXCONN)
    return listener


def print_status(streams):
    """Prints the latest record of the channels with new records."""
    active = [s for s in streams if s.records > s.reported]
    if not active:
        return
    print(" ch signal PRN  C/N0 [dB-Hz]  Doppler [Hz]  lock test    records")
    for stream in sorted(active, key=lambda s: s.channel):
        last = stream.last
        print(
            f"{stream.channel:3d} {stream.system + ' ' + stream.signal:>6}"
            f" {last.PRN:3d} {last.CN0_SNV_dB_Hz:13.1f}"
            f" {last.carrier_doppler_hz:13.1f} {last.carrier_lock_test:10.2f}"
            f" {stream.records:10d}"
        )
        stream.reported = stream.records
    sys.stdout.flush()


def main():
    parser = argparse.ArgumentParser(
        description="Example reader for Tracking_XX.dump_socket. It prints "
        "the latest tracking dump record of each channel, and ends when "
        "the receiver does. Start it before the receiver."
    )
    parser.add_argument(
        "socket_path",
        help="path of the Unix domain socket, as set in Tracking_XX.dump_socket",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=1.0,
        help="seconds between reports, 0 for none (default: %(default)s)",
    )
    args = parser.parse_args()

    try:
        listener = open_listener(args.socket_path)
    except OSError as error:
        sys.exit(f"Cannot listen on {args.socket_path}: {error}")
    print(f"Listening on {args.socket_path}", flush=True)

    selector = selectors.DefaultSelector()
    selector.register(listener, selectors.EVENT_READ)
    streams = {}  # open connection -> stream
    ended = []  # streams of the closed connections
    next_report = time.monotonic() + args.interval
    try:
        # The receiver closes the connections when it ends
        while streams or not ended:
            timeout = None
            if args.interval > 0:
                timeout = max(0.0, next_report - time.monotonic())
            for key, _ in selector.select(timeout):
                if key.fileobj is listener:
                    # One connection per tracking channel
                    connection, _ = listener.accept()
                    selector.register(connection, selectors.EVENT_READ)
                    streams[connection] = ChannelStream()
                    continue
                connection = key.fileobj
                stream = streams[connection]
                try:
                    data = connection.recv(65536)
                except ConnectionError:
                    data = b""
                try:
                    # feed() returns the new records: use them here
                    stream.feed(data)
                except ValueError as error:
                    print(f"Connection dropped: {error}", file=sys.stderr)
                    data = b""
                if not data:
                    selector.unregister(connection)
                    connection.close()
                    del streams[connection]
                    if stream.channel is not None:
                        ended.append(stream)
            if args.interval > 0 and time.monotonic() >= next_report:
                print_status(streams.values())
                next_report = time.monotonic() + args.interval
    except KeyboardInterrupt:
        pass
    finally:
        selector.close()
        listener.close()
        with contextlib.suppress(OSError):
            os.unlink(args.socket_path)

    received = [s for s in ended + list(streams.values()) if s.channel is not None]
    for stream in sorted(received, key=lambda s: s.channel):
        print(
            f"Channel {stream.channel} ({stream.system} {stream.signal}):"
            f" {stream.records} records"
            + (f", {len(stream.buffer)} bytes of a cut record" if stream.buffer else "")
        )


if __name__ == "__main__":
    main()
