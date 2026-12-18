<!-- prettier-ignore-start -->
[comment]: # (
SPDX-License-Identifier: GPL-3.0-or-later
)

[comment]: # (
SPDX-FileCopyrightText: 2026 Carles Fernandez-Prades <carles.fernandez@cttc.es>
)
<!-- prettier-ignore-end -->

# Tracking dump reader

`tracking_dump_reader.py` is an example reader for the tracking dump socket of
GNSS-SDR. With `Tracking_XX.dump_socket` set, each DLL/PLL tracking channel
sends its dump records to a Unix domain stream socket while the receiver runs.
This script listens on that socket and prints the latest record of each channel.
It is meant as a starting point for your own reader.

It needs Python 3.6 or later, and nothing outside the standard library.

## Usage

Set the path of the socket in the configuration of the receiver:

```
Tracking_1C.dump_socket=/tmp/gnss-sdr-trk.sock
```

Start the reader first, and then the receiver in another terminal:

```
$ ./tracking_dump_reader.py /tmp/gnss-sdr-trk.sock
$ gnss-sdr --config_file=my_receiver.conf
```

Once per second, the reader prints the latest record of the channels that sent
records since the last report:

```
 ch signal PRN  C/N0 [dB-Hz]  Doppler [Hz]  lock test    records
  1   G 1C  30          48.5        3178.9       0.92       7888
  3   G 1C  16          46.4       -2244.2       0.92       8032
  4   G 1C  27          35.0        1969.0       0.90       7856
```

It ends when the receiver does, with the number of records received from each
channel. `--interval` sets the seconds between reports, and `--interval 0`
prints none.

## Stream format

Each tracking channel opens its own connection when it has its first record, so
a channel that never tracks a satellite does not connect. A stream starts with
an 8-byte header:

| Offset | Type      | Content                                    |
| ------ | --------- | ------------------------------------------ |
| 0      | `uint8`   | Version of the stream: 1.                  |
| 1      | `char`    | System: `G`, `E`, `R`, `C`, `J` or `S`.    |
| 2      | `char[2]` | Signal: `1C`, `1B`, `5X`, `L5`, and so on. |
| 4      | `uint32`  | Channel number.                            |

Then come the records, as `Tracking_XX.dump=true` writes them to the dump file.
A record has 112 bytes:

| Offset | Type     | Field                     | Content                                      |
| ------ | -------- | ------------------------- | -------------------------------------------- |
| 0      | `float`  | `abs_VE`                  | Very Early correlator, magnitude.            |
| 4      | `float`  | `abs_E`                   | Early correlator, magnitude.                 |
| 8      | `float`  | `abs_P`                   | Prompt correlator, magnitude.                |
| 12     | `float`  | `abs_L`                   | Late correlator, magnitude.                  |
| 16     | `float`  | `abs_VL`                  | Very Late correlator, magnitude.             |
| 20     | `float`  | `Prompt_I`                | Prompt correlator, in-phase component.       |
| 24     | `float`  | `Prompt_Q`                | Prompt correlator, quadrature component.     |
| 28     | `uint64` | `PRN_start_sample_count`  | Sample at which the next code period starts. |
| 36     | `double` | `acc_carrier_phase_rad`   | Accumulated carrier phase, in rad.           |
| 44     | `float`  | `carrier_doppler_hz`      | Doppler shift, in Hz.                        |
| 48     | `float`  | `carrier_doppler_rate_hz` | Doppler rate, in Hz/s.                       |
| 52     | `float`  | `code_freq_chips`         | Code frequency, in chips/s.                  |
| 56     | `float`  | `code_freq_rate_chips`    | Code frequency rate, in chips/s^2.           |
| 60     | `float`  | `carr_error_hz`           | Output of the PLL discriminator, in Hz.      |
| 64     | `float`  | `carr_error_filt_hz`      | Output of the PLL filter, in Hz.             |
| 68     | `float`  | `code_error_chips`        | Output of the DLL discriminator, in chips.   |
| 72     | `float`  | `code_error_filt_chips`   | Output of the DLL filter, in chips.          |
| 76     | `float`  | `CN0_SNV_dB_Hz`           | C/N0 estimate, in dB-Hz.                     |
| 80     | `float`  | `carrier_lock_test`       | Output of the carrier lock detector.         |
| 84     | `float`  | `aux1`                    | Remnant code phase, in samples.              |
| 88     | `double` | `aux2`                    | Same value as `PRN_start_sample_count`.      |
| 96     | `uint32` | `PRN`                     | Satellite.                                   |
| 100    | `uint64` | `TOW_ms`                  | Time of week, in ms. 0 if not known.         |
| 108    | `uint32` | `WN`                      | Week number. 0 if not known.                 |

All values are in the byte order of the host, with no padding. `TOW_ms` and `WN`
are only filled with `GNSS-SDR.tow_to_trk=true`. `PRN_start_sample_count` is
counted at the input of the tracking block from the start of the receiver, and
`aux1` is the fraction of a sample to add to it to get the start of the next
code period.

## Notes for your own reader

- Listen before the receiver starts. A channel that cannot connect logs a
  warning and does not try again.
- Read without long pauses. The receiver waits for a reader that falls behind,
  so no record is lost. If the reader takes no data from a channel for
  `Tracking_XX.dump_socket_timeout_ms` (default 5000), that channel stops
  sending and no channel waits for that reader again.
- Records arrive in batches. The last ones of a satellite arrive when the
  channel stops tracking it.
- A channel sends the records of all the satellites that it tracks over the same
  connection, one satellite after another.
- The path of the socket must fit in a socket address: about 100 characters.
