<!-- prettier-ignore-start -->
[comment]: # (
SPDX-License-Identifier: GPL-3.0-or-later
)

[comment]: # (
SPDX-FileCopyrightText: 2011-2026 Carles Fernandez-Prades <carles.fernandez@cttc.es>
)
<!-- prettier-ignore-end -->

# Changelog

All notable changes to GNSS-SDR will be documented in this file.

## [Unreleased](https://github.com/gnss-sdr/gnss-sdr/tree/next)

### Improvements in Accuracy:

- Fixed a double frequency-band scaling of the broadcast ionospheric delay for
  single-band measurements outside the L1/E1 band in the single-point solution
  (GPS L2C or L5, QZSS L5, Galileo E5a or E5b, GLONASS L2). The factor
  `(f_L1/f_band)^2` was applied twice, so L2C and L5 corrections were
  over-scaled by 1.65x and 1.79x respectively, biasing the height solution by
  several meters. BeiDou was not affected.
- Fixed the Galileo E5b BGD scaling and the ionospheric scaling of E5b
  measurements in GPS L5 + Galileo E5b receivers, where the factors were
  referenced to the E5a wavelength held in the first slot instead of to E1.
- Fixed the half-cycle ambiguity of the carrier phase measurements for BeiDou
  B1I and B3I and GLONASS L1 and L2 C/A signals, which their telemetry decoders
  left unresolved.
- Fixed the half-cycle ambiguity of the carrier phase measurements for the
  BeiDou B2a signal, which its telemetry decoder left unresolved.
- Fixed the half-cycle ambiguity of the carrier phase measurements for GPS L2C
  and for GPS and QZSS L5 tracked on the data component, which the CNAV
  telemetry decoder resolved wrongly for some satellites.
- Improved the application of Galileo HAS corrections in the PVT
  (`PVT.use_has_corrections=true`). A satellite is corrected only with orbit,
  clock and code bias corrections of the same set and within their validity,
  from the first position fixes, and without gaps when the corrections or the
  broadcast ephemeris are updated. A solution is reported as PPP only if all its
  satellites use precise orbits and clocks, such as HAS corrections, and the PPP
  modes now also work without GPS satellites. In those modes, the satellites
  with HAS corrections are weighted by the accuracy of the corrected orbits and
  clocks, so the carrier phase measurements drive the solution. The corrected
  satellites are reported in the PVT dump (`has_corrected_sats`) and in the PVT
  monitor (`has_corrected`). Also fixed the RTCM SSR messages generated from
  HAS, and the RINEX output of receivers with E6 as their only Galileo signal.
- Fixed `PVT.positioning_mode=PPP_Static` staying tens of meters off for minutes
  after a start with few satellites in poor geometry. The innovation test
  (`PVT.threshold_reject_innovation`) now leaves out the offset common to the
  satellites of a receiver clock, and keeps the satellites that agree with the
  single point solution, so it no longer rejects the satellites that correct the
  position.
- Fixed the PPP positioning modes degrading by meters with front ends whose
  carrier phases are not coherent with the code phases, or among frequency
  bands. With `PVT.iono_model=Iono-Free-LC`, the cycle slips of Galileo
  satellites in the second band of the combination were also missed.
- Added antenna models to the PPP positioning modes. `PVT.antex_file` sets an
  ANTEX file (version 1.4 or 2.0) with the calibrations of the satellite
  antennas: the measurements of GPS and Galileo satellites are then referred to
  the phase center of the signals in use, which differs from the one of the
  broadcast orbits and of the Galileo HAS corrections. ANTEX 2.0 identifies the
  satellites by their SVN, so it also needs the IGS satellite metadata file
  (`PVT.satellite_metadata_file`). `PVT.antenna_type` selects the calibration of
  the receiver antenna in that ANTEX file, or in the one set by
  `PVT.receiver_antex_file`, and `PVT.antenna_delta_east_m`,
  `PVT.antenna_delta_north_m` and `PVT.antenna_delta_up_m` set the position of
  its reference point with respect to the marker.
- Added SSR corrections received from an NTRIP caster to the PPP positioning
  modes. With `PVT.ntrip_client_enabled=true` and
  `PVT.positioning_mode=PPP_Static` or `PPP_Kinematic`, the orbit, clock and
  code bias corrections of GPS and Galileo, in the RTCM SSR (messages 1057 to
  1062 and 1240 to 1245) or IGS SSR (message 4076) formats, are applied to the
  broadcast ephemeris in the same way as the Galileo HAS ones, which they
  replace. `PVT.ssr_reference_point` sets the point of the satellite that the
  corrected orbits refer to, for the antenna models. Orbit, clock, and code
  biases must share the same SSR issue number and each pass
  `PVT.ntrip_max_correction_age_s`; stale or mismatched code biases cause the
  satellite to use its broadcast orbit, clock, and group delays instead.
- Added an uncombined model to the PPP positioning modes, selected by
  `PVT.iono_model=Estimate_STEC`, which until now left the ionosphere
  uncorrected there. The filter estimates the slant ionospheric delay of each
  satellite and a carrier phase ambiguity for each of its signals, so the
  satellites with one, two or three signals all take part in the solution, and
  the carrier phases of the bands of the front end need not be coherent.
  `PVT.sigma_iono` sets the process noise of those delays (0.1 m/sqrt(s) by
  default in this model). Geometry-free cycle-slip detection also covers a
  satellite alone in its constellation or frequency pair, and resets both
  candidate ambiguities when a returning band lacks a previous measurement to
  identify which band slipped.
- Fixed the GLONASS L1 and L2 C/A carrier phase and Doppler measurements when
  the receiver clock correction is applied
  (`PVT.enable_rx_clock_correction=true`), and the GLONASS pseudoranges when the
  carrier smoothing is enabled (`Observables.enable_carrier_smoothing=true`).
  Both used the center frequency of the band instead of the frequency channel of
  each satellite. The carrier phases are now also aligned with their
  pseudoranges, as the RTCM MSM messages require.
- A new input filter parameter `InputFilter.double_precision_mixing` (default
  `false`) makes `Freq_Xlating_Fir_Filter`, with all the input and output item
  types that it takes, and `Pulse_Blanking_Filter` shift the band by the
  intermediate frequency in double precision.

### Improvements in Availability:

- Fixed the GPS L5 I5 and Q5 local code replicas. The XB sequence was wrapped
  modulo the 10230-chip code length instead of its natural 8191-chip period
  (IS-GPS-705J, Section 3.3.2.2), so the last chips of every code (as many as
  its XB code advance) were taken from the wrong XB phase. Depending on the PRN,
  this cost between 0.2 and 13.5 dB (about 5 dB on average) of correlation gain
  in acquisition and tracking, also in FPGA-offloaded receivers. Reported by
  @ObvMamut.
- Fixed a Doppler bias in the PCPS acquisition when a secondary-code or data
  sign transition falls inside the one-code-period search window. The
  correlation peak split up to ±0.74/T away from the true Doppler, so about 40 %
  of the GPS L5 acquisitions (the I5 NH10 code changes sign at 6 of every 10
  code epochs) started tracking 250–900 Hz off. Tracking then either held a
  Costas false lock at ±500 Hz, never achieved secondary-code synchronization
  and dropped the satellite after `bit_synchronization_time_limit_s`, or lost
  lock a few seconds after `pull_in_time_s`. Positive acquisitions now
  re-estimate the Doppler on their own dwells, split at the detected code epoch
  and combined under both sign hypotheses, at negligible cost. This applies to
  all signals acquired over one code period without `bit_transition_flag`.
  Setting the new `Acquisition_XX.refine_doppler` parameter to `false` (default:
  `true`) disables it.
- GPS L2C acquisition (`GPS_L2_M_PCPS_Acquisition`) now correlates with the CM
  code with the CL slots zeroed, the same replica that tracking already uses,
  instead of holding each CM chip across the CL slot. The CL half of the signal
  no longer adds noise to the correlation.
- Fixed the preamble search of the GPS CNAV message decoder used by the GPS L2C
  and L5 telemetry decoders, which could miss the first message after the start
  of tracking. Contributed by @BenGant.
- The GPS CNAV message decoder now follows a half-cycle slip of the carrier
  tracking loop at the next message. Before, it decoded no more messages, and
  the GPS L2C or L5 satellite was dropped one minute later.
- Fixed the tracking of the data component (`track_pilot=false`) of GPS L5,
  Galileo E5a and E5b, and QZSS L5 signals, which did not remove the secondary
  code from the symbols delivered to the telemetry decoder. This weakened them,
  and left the Galileo E5b carrier phase half a cycle off.
- Fixed the BeiDou B1C telemetry decoder when the data component is tracked
  (`Tracking_1D.track_pilot=false`). It never synchronized to the B-CNAV1
  frames, so those channels delivered no navigation data.
- The reference position and time received from a SUPL 2.0 server now reach the
  visibility-aware acquisition search
  (`GNSS-SDR.enable_visibility_aware_search=true`) and its Doppler prediction
  before the first fix (`GNSS-SDR.doppler_prediction_before_fix=true`). Before,
  only `GNSS-SDR.AGNSS_ref_location` and `GNSS-SDR.AGNSS_ref_utc_time` were
  used, and the wall clock stood in for the latter. In this search, configured
  values take precedence, and the server ones fill what is not configured. The
  server time is anchored to the sample time at which it was requested. A server
  position is that of the configured cell (`GNSS-SDR.SUPL_MCC`,
  `GNSS-SDR.SUPL_MNC`, `GNSS-SDR.SUPL_LAC`, `GNSS-SDR.SUPL_CI`): before the
  first fix, it orders the search, but it does not exclude satellites below the
  elevation mask. Those of the XML files of an earlier session are not used.
- The Doppler uncertainty of the prediction before the first fix now includes
  the uncertainty of the reference position: about 1.1 Hz per km in L1. The
  server gives it with its reference position. For a configured position it is
  set with the new `GNSS-SDR.AGNSS_ref_location_uncertainty_m` parameter
  (default: `0`).
- A satellite whose acquisition fails with a Doppler window narrowed by a
  prediction before the first fix is no longer searched in that window forever.
  After `GNSS-SDR.doppler_prediction_max_failures` such failures (default: `2`;
  `0` disables it), it is searched over the full Doppler grid until it is
  acquired. Retries made by the channel itself
  (`Acquisition_XX.repeat_satellite=true`) are not counted and keep their
  window.
- Before the first fix, the receiver now learns the offset of its oscillator
  from the satellites it already tracks. Once two of them, with their navigation
  message synchronized, agree on it, it replaces
  `GNSS-SDR.clock_frequency_offset_ppm` in the predicted Doppler, and their
  spread plus 0.1 ppm replaces `GNSS-SDR.clock_frequency_max_error_ppm` in its
  uncertainty. A receiver with a poor oscillator can declare a generous bound:
  its Doppler window shrinks to a few bins as soon as two satellites are
  tracked. This makes automatic the oscillator calibration proposed in C.
  Fernández-Prades, J. Arribas and P. Closas, "Turning a Television into a GNSS
  Receiver," ION GNSS+ 2013.
- Added `GNSS-SDR.coarse_time_navigation` (default: `false`). When enabled, the
  PVT block computes a position fix from the GPS L1 C/A satellites as soon as
  six of them are synchronized to the data bits, without waiting for their time
  of week, which the telemetry decoder delivers up to 12 s later. It needs
  ephemerides from an assistance server or from XML files, and a rough position
  and time of the receiver: `GNSS-SDR.AGNSS_ref_location` or the reference
  position of the server, and `GNSS-SDR.AGNSS_ref_utc_time`, the reference time
  of the server or, failing both, the clock of the host computer. The time can
  be up to 100 s off. The position can be up to 150 km off, or three times its
  uncertainty plus 1 km if that is less and
  `GNSS-SDR.AGNSS_ref_location_uncertainty_m` or the server gives it. This is
  coarse-time navigation (F. van Diggelen, "A-GPS: Assisted GPS, GNSS, and
  SBAS," Artech House, 2009), in which the error of the time is a fifth unknown.
  The fix is written to the log and to the terminal, with its own time to first
  fix, and no other output uses it: they wait for the usual fix. Satellites
  below `PVT.elevation_mask` are left out, and a fix from only six satellites is
  reported as unverified. Not available in deterministic processing.

### Improvements in Efficiency:

- Improved Signal Conditioner scheduling with portable, configuration-aware
  sample batching and redundant pass-through removal, reducing channel
  scheduling overhead without configuration changes. Preserves samples and
  stream tags, flushes partial batches on deadlines or EOF, and improves
  flowgraph connection cleanup. The new `SignalConditioner.batch_size_ms`,
  `SignalConditioner.max_batch_latency_ms`,
  `SignalConditioner.remove_pass_through` and
  `SignalConditioner.output_buffer_ms` parameters override the automatic
  choices, and the new
  [`Bypass`](https://gnss-sdr.org/docs/sp-blocks/signal-conditioner/#implementation-bypass)
  Signal Conditioner implementation connects the channels directly to the signal
  source. See the
  [Signal Conditioner documentation](https://gnss-sdr.org/docs/sp-blocks/signal-conditioner/#batching-and-buffering).
- `EVK1029_Signal_Source` can now translate, filter, and decimate each band
  inside the source block (`enable_freq_xlating=true`), emitting one baseband
  `gr_complex` output per band and running each band's filter on its own worker
  thread, while decoding the next chunk of the capture in parallel. Combined
  with `Bypass` Signal Conditioners, this removes the per-band
  `Freq_Xlating_Fir_Filter` blocks. Each band is configured with `band<n>_IF`,
  `band<n>_decimation_factor` (the same for all bands), `band<n>_bw`,
  `band<n>_tw`, `band<n>_window`, `band<n>_attenuation_dB`, and
  `band<n>_kaiser_beta`. Bands with filters of different lengths are aligned to
  the same group delay, so they do not bias pseudoranges between bands. When
  built with `-DENABLE_CUDA=ON`, `band<n>_cuda=true` computes that band's filter
  on an NVIDIA GPU, falling back to the CPU if no device is available or a GPU
  call fails. Contributed by @joebre.
- `ION_GSMS_Signal_Source` resolves the decoding parameters of each stream once
  instead of for every chunk, which removes string comparisons and memory
  allocations from the per-sample path, and decodes one-byte chunks through a
  256-entry lookup table. The decoded samples are unchanged. A four-band 2-bit
  capture at 53 Msps now runs about 15 times faster, as fast as with
  `NTLab_File_Signal_Source`. The source also asks the scheduler for room for at
  least one whole chunk cycle. Before, when it was offered less (for instance,
  one item for complex streams, or fewer than the 20 samples of a 5-byte IFEN
  chunk), it produced nothing and GNU Radio polled it again only after 250 ms,
  which could stall a file replay for seconds.
- `GPS_L1_CA_PCPS_OpenCl_Acquisition` now searches the Doppler bins in batches
  on the GPU, with batched FFTs and the search of the maximum done on the
  device, instead of one bin at a time with a blocking read of the whole
  correlation for each.

### Improvements in Interoperability:

- Added the GPS L1C receiver chain (IS-GPS-800J), with signal identifier `1S`:
  PCPS acquisition (`GPS_L1C_PCPS_Ambiguous_Acquisition`), VEML DLL+PLL tracking
  (`GPS_L1C_DLL_PLL_VEML_Tracking`) of the L1CP pilot with synchronization of
  its 1800-chip overlay code, or of the L1CD data component, and CNAV-2
  telemetry decoding (`GPS_L1C_Telemetry_Decoder`). Replicas can use the full
  TMBOC(6,1,4/33) pilot waveform (`Acquisition_1S.tmboc`, `Tracking_1S.tmboc`,
  default `false`). When a satellite is tracked on both L1 C/A and L1C,
  positioning uses L1 C/A. RINEX observation files contain
  `C1S`/`L1S`/`D1S`/`S1S` data or `C1L`/`L1L`/`D1L`/`S1L` pilot observables, and
  RINEX 4.02 navigation files contain CNV2 records. A sample configuration file
  is provided at `conf/File_input/GPS/gnss-sdr_GPS_L1C_file.conf`. Based on
  initial work by @tatjam.
- Fixed `Labsat_Signal_Source` for LabSat 4 (`.LS4`) recordings whose RF
  channels have different bandwidths (different `BW_DIV` values). Hardened the
  parsing of LabSat 4 (`.LS4`) `.ini` files. The source now exits with a
  configuration error, instead of crashing or reading out of bounds, when a
  channel stored in the file lacks its `BW_DIV_x` value, or when a selected
  channel lacks a valid `BUF_SIZE_x` (which, with 12-bit quantization, must be a
  multiple of 24 bytes). Also, `seconds_to_skip` no longer lands in the middle
  of a frame when channels have bandwidth dividers that are not powers of two.
- Fixed the missing Galileo E5a observables in RINEX observation files and RTCM
  MSM messages when E5a and E5b are both enabled. The PVT solution uses E5b and
  I/NAV in that configuration, but since v0.0.22 the E5a observables were
  dropped from those outputs as well, leaving the `C5X`/`L5X`/`D5X`/`S5X` RINEX
  fields blank. They are now reported once the satellite's F/NAV ephemeris
  reports E5a as healthy. The PVT solution does not change.
- Fixed the fine pseudorange, phase-range and phase-range-rate fields of RTCM
  MSM messages (DF400, DF401, DF404, DF405 and DF406). They were computed from a
  rough range and rate rounded from each signal's own measurement, instead of
  those of its satellite (DF397 to DF399). When a satellite had more than one
  signal, decoders occasionally got the other signals 292.77 m (one rough-range
  step) or 1 m/s off. In addition, the phase-range was moved to within one cycle
  of the rough range at every epoch, so its integer ambiguity changed from epoch
  to epoch and MSM carrier phases were unusable for RTK. The phase-range now
  keeps its continuity, and is marked as invalid if it is more than 1171 m away
  from the rough range.
- RTCM lock time indicators (DF013, DF019, DF043 and DF049 in MT1001 to MT1004
  and MT1009 to MT1012, DF402 and DF407 in MSM messages) are now kept per
  signal, and restart after a cycle slip or a half-cycle slip, and whenever the
  receiver realigns a carrier phase with its pseudorange after a loss of lock.
  Before, the signals of a satellite in the same band group shared one lock time
  (GPS L2C with L5, Galileo E5a with E5b), and lock times never restarted, so
  rovers could not detect cycle slips from them.
- Carrier phases are now aligned to the reference signal of the RINEX phase
  alignment: those measured on the pilot component of GPS L5, Galileo E5a and
  E5b, BeiDou B1C and B2a, and QZSS L5 signals to their data component, GPS L1C
  to L1 C/A, and GPS L2C to L2 P(Y). They were a quarter of a cycle off.
- RINEX, RTCM MSM, RTKLIB, and Monitor outputs now identify the effective data
  or pilot tracking component instead of inferring it from the channel routing
  label. RINEX declares the data or pilot columns of each signal as configured
  with `Tracking_XX.track_pilot`, writes the phase-alignment records that
  version 3.02 requires, and promotes BeiDou B1C/B2a selections to 4.02, where
  QZSS L1 C/B is reported as `1E`. RTCM cell masks, splitting, and lock
  histories distinguish both components. GPS L5/L1C and BeiDou B2a inter-signal
  corrections follow the reported component.
- Added the RTCM message type 1046 (Galileo I/NAV ephemeris). Receivers tracking
  only Galileo E1 or E5b sent Galileo observations without their ephemerides.
  The message rate is set with `PVT.rtcm_MT1046_rate_ms`, which defaults to the
  value of `PVT.rtcm_MT1045_rate_ms`.
- Fixed the TCP/IP server of RTCM messages (`PVT.flag_rtcm_server=true`), which
  since v0.0.19 delivered repeated ephemeris messages and no observation
  messages to its clients.
- RINEX observation files now report the receiver clock offset estimate in the
  epoch records, and the `RCV CLOCK OFFS APPL` header record states whether it
  was applied (`PVT.enable_rx_clock_correction=true`). The offset refers to the
  time system of the file (GPS, Galileo, or QZSS time), and it is left blank in
  epochs without satellites of that system and in GLONASS-only and BeiDou-only
  receivers. In receivers with GPS and Galileo, the receiver clock offset, and
  its correction if enabled, now refers to GPS time instead of including the
  Galileo-GPS inter-system offset. With RINEX 2.11 output, the applied offset is
  rounded to the nearest nanosecond, the resolution of that format.
- Fixed the epoch records of RINEX 2.11 observation files
  (`PVT.rinex_version=2`), which since v0.0.21 were written with the RINEX 3
  record identifier and a four-digit year. Epochs with more than 12 satellites
  now use continuation lines.
- Added the output of Galileo HAS corrections in CSV files, in the format of the
  [Galileo HAS Parser](https://github.com/borioda/HAS-decoding), except that all
  the files have a `maskID` column with the Mask ID of the message, and the code
  and phase biases files have no `gnssIOD` column, since the biases do not refer
  to an issue of broadcast navigation data. Receivers with Galileo E6 write them
  with `PVT.has_csv_output_enabled=true` (default: `false`), in the folder set
  by `PVT.has_output_file_path`. Thanks to Jorge García Mateos for his advice
  and feedback on the HAS CSV output.
- Fixed the time tags of the RINEX observation files written by BeiDou-only
  receivers. They are labelled as BeiDou Time (BDT) but were written in GPS
  time, 14 s ahead. The transmission times of the BeiDou ionospheric and time
  offset records of RINEX 4.02 navigation files are now given in BDT as well.
  Note that RTKLIB does not convert the epochs of BDT-labelled observation files
  to GPS time. Contributed by @Doct0rLu.
- The `TIME OF FIRST OBS` record of RINEX observation files now holds the time
  of the first epoch written in the file, instead of the time of the first
  position fix.
- Added a `SoapySDR_Signal_Source` for RF front-ends with a
  [SoapySDR](https://github.com/pothosware/SoapySDR) driver module (RTL-SDR,
  HackRF, LimeSDR, Airspy, SDRplay, PlutoSDR, among others), with one or more RF
  channels. It requires SoapySDR v0.8.1 or newer and the `-DENABLE_SOAPYSDR=ON`
  building flag. A sample configuration file is provided at
  `conf/RealTime_input/gnss-sdr_GPS_L1_SoapySDR.conf`.
- Added an assisted GNSS client based on SUPL 2.0 with LPP, which takes the
  place of the SUPL 1.0 with RRLP one. It retrieves ephemerides and ionospheric
  and UTC models for GPS, Galileo, GLONASS, BeiDou and QZSS, and almanacs for
  GPS, GLONASS and BeiDou. It is enabled with `GNSS-SDR.SUPL_enabled=true` in
  the configuration file. The server is set with `GNSS-SDR.SUPL_server` and
  `GNSS-SDR.SUPL_port`, and the systems with `GNSS-SDR.SUPL_systems` (by
  default, those with configured channels). The cell reported to the server can
  be a GSM, LTE or NR one (`GNSS-SDR.SUPL_cell_type`). The former client, which
  only delivers GPS data, can still be built with the `-DENABLE_SUPL_LPP=OFF`
  building flag.
- The assistance data read from XML files (`GNSS-SDR.AGNSS_XML_enabled=true`)
  now includes BeiDou B1I and B3I ephemerides, ionospheric and UTC models and
  almanacs, GLONASS almanacs and the QZSS UTC model.

### Improvements in Maintainability:

- Replaced the bundled OpenCL 1.2 C++ bindings (`cl.hpp`, deprecated by Khronos)
  with the current Khronos OpenCL C++ bindings (`CL/opencl.hpp`, from
  OpenCL-CLHPP v2026.05.29). A system-wide `CL/opencl.hpp` is used if found, and
  the bundled copy otherwise.
- Added a CI job that builds the CUDA processing blocks and runs their unit
  tests on a simulated GPU. Contributed by @saqibkh.

### Improvements in Portability:

- Fixed the CUDA build (`-DENABLE_CUDA=ON`) from a source tree stored in a
  case-insensitive filesystem. The header `MATH_CONSTANTS.h`, which shadowed
  CUDA's `math_constants.h`, has been renamed to `GNSS_MATH_CONSTANTS.h`.

### Improvements in Reliability:

- Fixed the acquisition of BeiDou B3I signals with
  `GNSS-SDR.use_acquisition_resampler=true`, which found no satellites at
  internal sampling rates of 20 Msps or higher.
- The SUPL client now verifies the server certificate and DNS name or IP address
  with OpenSSL and GnuTLS. It rejects assistance data that exceeds the
  fixed-size acquisition, almanac, or ephemeris arrays, including across
  multiple responses, and discards partial assistance on failure. SUPL framing
  and malformed RRLP payload handling have also been hardened. Reported by Harry
  Burgess of Countersight.
- Fixed a heap buffer overflow in `Galileo_E1_PCPS_8ms_Ambiguous_Acquisition`.
  The block always correlates with two local replicas that span two code
  periods, but its coherent integration time defaulted to one code period (4
  ms), so every local code load read and wrote 4 ms of samples beyond the end of
  its buffers. This corrupted the heap and randomly crashed the receiver at
  startup, during processing, or at exit. The coherent integration time of this
  implementation is now always 8 ms.
- Fixed `GPS_L1_CA_PCPS_OpenCl_Acquisition` with more than one dwell
  (`Acquisition_1C.max_dwells` greater than 1, or
  `Acquisition_1C.bit_transition_flag=true`). The block read its second and
  later dwells from input ports that do not exist, which crashed the receiver
  right after the first search started. Also fixed races between the block and
  the worker thread that processes its dwells: a new search could start while
  the previous one was still being processed, and a stopped search could still
  report a result.
- Fixed the fail-safes of the DLL/PLL VEML (CPU and FPGA) and KF tracking
  implementations that force a loss of lock: the bit or secondary code
  synchronization time limit (`Tracking_XX.bit_synchronization_time_limit_s`)
  and the telemetry fault sent by the telemetry decoders when they stop finding
  valid frames. They no longer dropped the channel when
  `Tracking_XX.max_carrier_lock_fail` was set above 300000 or 200000,
  respectively, so a false lock that the carrier lock test did not drop kept its
  channel until the end of the run.
- Fixed `TelemetryDecoder_XX.dump_crc_stats=true` in the GPS L2C and L5
  telemetry decoders, which never counted a failed CRC check.
- Fixed a crash of the PVT block when more than 64 satellites were available in
  one epoch. The solution now uses the first 64 and a warning is logged.
- Fixed the RTK solution, which ignored base station observations when rover and
  base observations added up to more than 64.
- Fixed the Galileo OSNMA strict mode (`GNSS-SDR.osnma_mode=strict`), which
  accepted any I/NAV ephemeris with the satellite and issue of data of an
  authenticated one. An ephemeris is now used only if it was decoded from the
  very navigation bits that OSNMA verified, and the Galileo ionospheric and UTC
  models are taken from those bits. Also, the authentication of the timing
  parameters of a satellite no longer extends to its ephemeris. Reported by Ugur
  Celik.
- In the Galileo OSNMA strict mode, `PVT.iono_model=Broadcast` no longer uses
  the Klobuchar coefficients broadcast by GPS or QZSS, which OSNMA does not
  authenticate, but default ones.
- Fixed the BeiDou B1C telemetry decoder when it recovers the B-CNAV1 frame
  synchronization after a failed frame. It could then deliver a time of week 18
  s or 1 ms off, or never synchronize again, depending on where the frame
  boundaries fell and on the level of the pilot prompt. The decoder now only
  decodes whole frames, taken from the data correlator.
- Fixed the `Pulse_Blanking_Filter`, which could zero all its output for good
  after a sustained rise of the input power or a signal dropout, leaving the
  receiver without satellites. It now estimates the noise floor again when most
  of the recent samples were blanked, and logs the fraction of blanked samples.
- Fixed the Galileo I/NAV decoder, which could deliver an ephemeris mixing words
  of two satellites after a channel started tracking another satellite or
  recovered from a loss of lock, causing position outages of about 30 s. The
  Reed-Solomon recovery of the ephemeris no longer accepts pages that do not
  belong together.
- Fixed the Galileo I/NAV decoder, which could deliver almanacs combining words
  of two almanac sets, so that a satellite got the mean anomaly, clock
  correction and health status of another one. This happened in about half of
  the tracks, depending on when they started.
- Fixed the GPS L2C and Galileo E5a telemetry decoders, which could deliver an
  ephemeris mixing messages of two satellites after a channel started tracking
  another satellite.
- Fixed the BeiDou B1I / B3I and GLONASS telemetry decoders, which did not
  deliver the ephemeris of a satellite if the channel had already delivered the
  one of another satellite with the same reference time. The BeiDou B1I / B3I
  decoder now also delivers every new ephemeris data set of the satellite in
  track, instead of only the first one in most cases.
- Fixed the GLONASS telemetry decoder, which could deliver an ephemeris mixing
  two data sets, or take the time from the previous frame, when a string was
  lost. An ephemeris now requires strings 1 to 5 of the same frame. It could
  also deliver half-received almanacs, and read a leap second announcement from
  a string that does not carry it.
- Fixed PVT outputs (console, RINEX, NMEA, GPX, monitor) dated one week back or
  ahead for some seconds after the start of a new GPS / Galileo week, and for as
  long as a satellite kept an ephemeris of the previous week.

### Improvements in Reproducibility:

- Added a deterministic processing mode for recorded signals
  (`GNSS-SDR.deterministic=true`, default: `false`). Processing the same file
  twice was not repeatable, even with `Acquisition_XX.blocking=true`: the
  control thread started acquisitions, assigned satellites and applied channel
  events at whatever sample each block had reached, and the observables and PVT
  blocks applied each other's messages (navigation data, receiver clock
  corrections) whenever they arrived. Thread timing then changed the
  satellite-to-channel assignment, the first sample of every search and pull-in,
  the epoch of the first fix, and the end of the outputs. In this mode, events
  and messages carry the sample at which they happened, the control thread
  handles channel events in sample order, and every action they cause takes
  effect at a sample that depends only on those stamps. Channel actions take
  effect a fixed lookahead later (`GNSS-SDR.deterministic_lookahead_ms`,
  default: 100 ms), and a gate at the output of the Signal Conditioner keeps the
  stream from running further ahead. Maintenance tasks run every
  `GNSS-SDR.deterministic_tick_ms` (default: 100 ms) of signal instead of every
  100 ms of wall-clock time, and the receiver stops only when the whole input
  has gone through the PVT. Tracking, telemetry, observables and PVT dumps, and
  RINEX, NMEA, KML, GPX and GeoJSON files, are then bit-identical from run to
  run (except for the creation time written in the RINEX, KML and GPX headers),
  whatever the CPU load, with `Acquisition_XX.blocking` set to either value, as
  long as the machine, its FFTW wisdom (GNU Radio plans its FFTs with
  `FFTW_MEASURE`) and its VOLK configuration do not change. The mode supports
  all the acquisition implementations except the assisted and FPGA ones; the
  DLL/PLL VEML, KF and Gaussian tracking implementations; and the signal sources
  that read files, throttled or not (including LabSat, EVK1029 and ION GNSS SDR
  metadata recordings). It refuses radio front ends and network or named-pipe
  (`Fifo_Signal_Source`) inputs, whose samples could be lost while the stream is
  held back, FPGA offloading, visibility-aware search, GNSS assistance, an
  explicit `GNSS-SDR.assist_dual_frequency_acq=true`,
  `GNSS-SDR.osnma_mode=strict`, Galileo HAS corrections
  (`PVT.use_has_corrections=true`, the default with Galileo E6 channels) and
  NTRIP corrections (`PVT.ntrip_client_enabled=true`), whose effects the PVT
  applies when the messages arrive, `Acquisition_XX.blocking_on_standby=true`, a
  lookahead that is not positive, a control tick below 1 ms, and lookaheads that
  leave the observables block no margin (220 ms with the default
  `GNSS-SDR.observable_interval_ms`). Multiband configurations do not use
  dual-frequency acquisition assistance in this mode, and the receiver does not
  stop channels that track a satellite already tracked in another channel, since
  both decisions depend on the live tracking status. With
  `GNSS-SDR.tow_to_trk=true`, the DLL/PLL VEML tracking blocks do not compute
  the TOW and week number, since the telemetry messages would reach them at a
  timing-dependent sample. The Galileo E6 telemetry decoders take the time of
  week that the E1, E5a or E5b decoders set for the same satellite once the
  stream has gone one lookahead past the symbol that set it.

### Improvements in Usability:

- Fixed the Monitor (`Monitor.enable_monitor=true`) for channels without a valid
  time of week. The GPS L1 C/A, GPS L5, Galileo, BeiDou B1I/B3I, and BeiDou B1C
  telemetry decoders produced no output until they decoded the time of week, so
  Galileo E6-only configurations sent nothing to the Monitor. All telemetry
  decoders now forward every symbol, flagging those without a valid time of
  week, so that channels are reported as soon as tracking locks. This also lets
  the secondary-band acquisition assistance start once the primary-band signal
  is locked, instead of after its time of week is decoded.
- `EVK1029_Signal_Source` can now read directly from a live shared-memory stream
  published by EVK1029_CtrlApp, instead of only a recorded capture file. Set
  `SignalSource.input=shared_memory` and, optionally, `SignalSource.shm_name`
  (default `/evk1029_stream`). The stream ends if EVK1029_CtrlApp publishes
  nothing for `SignalSource.shm_stall_timeout_s` seconds (default 5, 0 waits
  forever) and, with `SignalSource.shm_stop_on_buffer_overflow=true`, when it
  reports a buffer overflow. Linux only. Contributed by @joebre.
- `EVK1029_Signal_Source` now skips the 16 KiB metadata header that
  EVK1029_CtrlApp writes at the start of every recording, instead of decoding it
  as samples. `SignalSource.seconds_to_skip` counts from the end of the header.
- The accumulated carrier phase is now stored as a `double` in the tracking
  dumps (binary and `.mat`) of all tracking implementations, instead of a
  `float` whose resolution drops to 0.0625 rad at 10^6 rad. Each binary record
  is now 4 bytes longer, and the MATLAB and Python readers in `utils/` are
  updated accordingly.
- `PVT.iono_model=Iono-Free-LC` now falls back to the `Broadcast` model, and
  logs a warning, when no enabled constellation provides the two frequency bands
  the combination needs. Examples are Galileo E5a + E5b without E1, or any
  single-band receiver. Before, every satellite was left out of the solution, so
  the receiver computed no position and wrote no RINEX files. When only some
  constellations provide a band pair, the log names those whose satellites are
  left out of the solution.
- Added the option to write the receiver's GNU Radio flow graph to a file in
  Graphviz DOT format. Set `GNSS-SDR.dump_flowgraph=true` and, optionally,
  `GNSS-SDR.flowgraph_dump_filename` (default `flowgraph.dot`). Contributed by
  @edmondj.
- Added a script at `utils/scripts/download-antenna-files.sh` that downloads the
  latest antenna calibration (ANTEX) and satellite metadata (SINEX) files
  published by the International GNSS Service and the European GNSS Service
  Centre, for the antenna models of the PPP positioning modes.
- A new tracking parameter `Tracking_XX.dump_socket` (default empty) sends the
  records of the DLL/PLL tracking dump to a Unix domain stream socket at the
  given path, instead of (or as well as) writing them to the file of
  `Tracking_XX.dump=true`. A reader that is slower than the receiver makes it
  wait instead of losing records. If the reader takes no data for
  `Tracking_XX.dump_socket_timeout_ms` (default 5000), the receiver stops
  waiting for it and tracking goes on. The stream format and an example reader
  are in `utils/tracking-dump-reader`.
- A new tracking parameter `Tracking_XX.keep_phase_at_secondary_lock` (default
  `false`) applies to signals tracked on a pilot with a secondary code. When set
  to `true`, the carrier keeps the phase that it had when the secondary code was
  acquired, instead of moving by half a cycle to the polarity of the pilot, and
  the half-cycle ambiguity is left to the telemetry decoder, as for signals
  without a pilot. The parameter is ignored for BeiDou B1C.
- A new tracking parameter `Tracking_XX.dump_every_code_period` (default
  `false`) makes the tracking dump (`Tracking_XX.dump=true`) keep one record per
  code period once the channel has reached symbol synchronization, instead of
  one record per symbol. This stores the prompt correlator output of the code
  periods inside a symbol (for instance, each of the 20 periods of a GPS L1 C/A
  bit). The record layout does not change.
- Fixed the replay rate of `File_Signal_Source`, `File_Timestamp_Signal_Source`,
  and `Multichannel_File_Signal_Source` with
  `SignalSource.enable_throttle_control=true` for the interleaved item types
  `ishort` and `ibyte`, which were played at half the rate set in
  `SignalSource.sampling_frequency`.
- Fixed several defects in the file, RTL-TCP, UDP, FIFO and ZeroMQ signal
  sources, among them receiver hangs, wrong sample counts and lost samples.
  `Fifo_Signal_Source` now writes its dump to `SignalSource.dump_filename`,
  without the `.bin` suffix.
- The log file now tells which tracked satellites are left out of the PVT
  solution and why (no usable ephemeris, HAS do-not-use flag, elevation mask,
  health, RAIM, and others), each time that set changes.
- The log file now records the Doppler, code phase and test statistic (with its
  threshold) of each successful acquisition, and the receiver clock drift of
  each position fix shown.
- Added the `GNSS-SDR.output_path` configuration parameter and the
  `--output_dir` (or `-o`) command-line flag, which overrides it. Output files
  with a relative path (PVT products, dump files, assistance XML files and the
  files stored by OSNMA) are written under that directory instead of the working
  directory. With `--output_dir`, the log files are also written there unless
  `--log_dir` is set. The directory is created if needed; if it cannot be used,
  the receiver warns and runs with file outputs disabled.
- Added the `PVT.nmea_dump_baudrate` and `PVT.rtcm_dump_baudrate` configuration
  parameters, which set the line speed of the NMEA and RTCM serial devices (9600
  baud by default).
- Fixed the height, speed, and course printed by the telecommand `status`
  command, which were rounded to a few significant digits. For instance, a
  course over ground of 187.3 degrees was reported as `2e+02`.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.22](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.22) - 2026-10-04

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.23182959.svg)](https://doi.org/10.5281/zenodo.23182959)

### Improvements in Accuracy:

- Added real-time kinematic (RTK) positioning using RTCM 3 corrections received
  from NTRIP casters, enabling centimeter-level relative positioning under
  suitable observing conditions.
- Fixed the sign of the group-delay correction applied to GPS and QZSS L1+L2C
  dual-band observations in the SPP solver when a single-frequency ionospheric
  model is used: the L1 C/A pseudorange is now corrected as `P1 - c*TGD`, as
  specified in IS-GPS-200 20.3.3.3.3.2, instead of `P1 + c*TGD`, removing a
  per-satellite bias of twice the broadcast group delay (up to several meters).
- Fixed the GPS L1+L5 dual-frequency ionosphere-free correction in the SPP
  solver: the gamma-weighted L1 term now applies `ISC_L1C/A` as specified in
  IS-GPS-705 20.3.3.3.1.2.2, instead of erroneously reusing `ISC_L5I5` on both
  terms of the combination.
- The variance of the broadcast ionospheric delay estimate is now scaled
  consistently with the delay itself when converting from the GPS L1 frequency
  to the L1/B1 frequency of other constellations (delay scales with f^-2, its
  variance with f^-4).
- Fixed a double-counting of the ionospheric delay in the Single Point
  Positioning (SPP) solver for dual-band satellites processed with a
  single-frequency ionospheric model (e.g., `PVT.iono_model=Broadcast`): the
  ionosphere-free pseudorange combinations formed for GPS/QZSS L1+L5 and
  Galileo/GLONASS/BeiDou dual-band observations no longer get the modeled
  ionospheric delay applied on top, which biased those residuals by the
  (elevation-dependent) modeled delay. The measurement variance of these
  combinations now also receives the same noise-amplification factor already
  used in the ionosphere-free positioning mode, instead of a Klobuchar-based
  variance term that did not correspond to the measurement.
- The modeled ionospheric delay in the SPP solver is now scaled to the observed
  frequency band for single-band measurements outside the L1/E1/B1 band (GPS
  L2C-only or L5-only, Galileo E5a-only or E5b-only, GLONASS L2-only, BeiDou
  B3I-only): the L1 delay is multiplied by (f_L1/f_band)^2 (about 1.65 for L2
  and 1.79 for L5/E5a), and its variance by the square of that factor.
  Previously the unscaled L1 delay was applied to those measurements,
  undercorrecting the ionosphere by the same factor.
- Improved PVT processing of GPS L2C, GPS L5, and QZSS signals using CNAV
  navigation data: satellite positions now include the CNAV semi-major axis and
  mean-motion rate terms, and group-delay / inter-signal corrections follow
  IS-GPS-200 / IS-GPS-705 in both single-band and L1+L5 dual-band
  configurations. Contributed by @vladisslav2011.
- Carrier-phase discontinuities are now detected and flagged: cycle slips after
  a signal reacquisition, and half-cycle jumps caused by a change in the
  telemetry-resolved phase polarity. RINEX observation files report them with
  standard loss-of-lock indicator values, and the optional carrier smoothing
  filter restarts instead of smoothing across the jump.

### Improvements in Availability:

- Added `Acquisition_XX.full_grid_search` (default: `false`) for acquisition
  implementations using the CPU PCPS block. When enabled, each search stage
  accumulates all `max_dwells` non-coherent integrations before accepting or
  rejecting the strongest peak. This also applies to both stages of
  `make_two_steps` and to narrowed Doppler searches. The default preserves early
  acceptance; `max_dwells=1` is unchanged. `bit_transition_flag=true` takes
  precedence and still uses a single double-length dwell. Waiting for all dwells
  increases acquisition latency. Contributed by @joebre.
- Improved TOW rollover handling in Telemetry Decoder blocks.
- Galileo F/NAV and I/NAV ephemerides are now retained independently instead of
  overwriting each other when they have the same PRN. PVT automatically uses the
  ICD-consistent service for the enabled bands (E1/E5a uses F/NAV; E1/E5b uses
  I/NAV, with I/NAV taking priority when E5a and E5b are both enabled), while
  RINEX, RTCM MT1045, monitoring, and assistance-data persistence preserve the
  navigation-message source. XML persistence keeps the legacy
  `gal_ephemeris.xml` view and automatically adds `gal_inav_ephemeris.xml` and
  `gal_fnav_ephemeris.xml`; no configuration change is required.
- Galileo E1 observations can now use the I/NAV ephemeris while F/NAV is still
  being decoded in E1/E5a configurations, with the E1/E5b BGD applied to match
  that clock model, and return to F/NAV once it is available. This removes the
  cold-start delay in which Galileo could not contribute to PVT until F/NAV was
  fully decoded on E5a. E1 can also use Reduced CED in the same situation. E5a,
  E5b and E6 observations always keep the clock reference of their configured
  service. The reverse fallback (E1 using F/NAV when I/NAV is stale) requires
  `use_unhealthy_sats=true`, since F/NAV carries no E1B health information.
- The PVT iono model now decides the pseudorange model for every satellite of a
  system: only `PVT.iono_model=Iono-Free-LC` combines two bands, and any other
  model uses the first band alone with its TGD/BGD (second band alone only when
  the first is missing). Previously a satellite with two bands in the record was
  silently switched to the iono-free combination while single-band satellites of
  the same system kept the single-frequency model, mixing two clock references
  within one solve and folding the receiver's uncalibrated inter-band delay
  (e.g. differing input-filter group delays) into the solution, which could make
  the chi-square test reject every epoch. The ISC-aware GPS L1/L5 combination is
  now applied in `Iono-Free-LC` mode.
- Fixed Galileo single-frequency broadcast group-delay corrections in SPP and
  PPP, selecting the E1/E5a or E1/E5b BGD from the active navigation service and
  applying the ICD frequency scaling to E5a and E5b observations.
- Hardened Galileo I/NAV and F/NAV handling by rejecting alert pages from the
  nominal decoder, validating unavailable GGTO data, and preventing stale Word 5
  data from completing Reduced CED or Reed-Solomon-recovered ephemerides.
- Improved the availability of navigation data by making histogram-based bit
  synchronization more resistant to weak or ambiguous prompt transitions, which
  could select the wrong bit-boundary phase, prevent telemetry frame
  synchronization, and delay TTFF. Candidate edges are now scored with
  normalized coherent prompt averages, require a configurable margin over the
  second-best phase bin, and are validated with fresh matching transition
  events. Histogram stability and tentative-lock validation advance concurrently
  to avoid unnecessary synchronization delay. New configuration parameters are
  `Tracking_1C.bs_runner_up_margin` (default: 0.3),
  `Tracking_1C.bs_transition_window_epochs` (default: 4),
  `Tracking_1C.bs_transition_confidence` (default: 0.6), and
  `Tracking_1C.bs_tentative_events_required` (default: 2).
- Added an optional frequency-refinement scan to help tracking lock onto signals
  whose initial Doppler estimate is displaced by a navigation-bit or
  secondary-code transition during acquisition, particularly Galileo E1. Enable
  it per signal with `Tracking_<Sig>.f_error_step_num` (default: 0, disabled).
  This selects the number of Doppler bins around the acquisition estimate; even
  nonzero values are rounded up to an odd count. `f_error_doppler_step` sets
  their spacing (default: 250 Hz), and `f_error_accumulation` sets the code
  periods accumulated per bin (default: 20; zero is replaced with one, with a
  warning). The scan adds a startup delay of one code period per accumulation
  per bin and supports `high_dyn=true`. The `pull_in_time_s` and
  `bit_synchronization_time_limit_s` budgets start after the scan, allowing the
  tracking loops their full settling time. Contributed by @joebre.
- Added an optional CSV dump of the frequency-refinement scan, enabled with
  `Tracking_<Sig>.f_error_dump=true` (default: `false`). The tested Doppler
  frequencies, their correlation power, and the selected frequency are written
  to `Tracking_<Sig>.f_error_dump_filename` (default: `./f_error_dump.csv`).
  Channels sharing a filename write to the same file, with scan, satellite and
  channel identifiers; the first scan overwrites any previous file, and later
  scans in the same receiver run append their results. The Octave scripts
  `load_f_error_dump.m`, `find_f_error_scans.m` and `plot_f_error_scan.m` (in
  `utils/matlab/libs`) and `plot_all_f_error_scans.m` (in `utils/matlab`) load
  and plot the dumped scans, and `utils/matlab/libs/f_error_sim.m` provides a
  Monte Carlo simulation of the scan for sizing `f_error_step_num`,
  `f_error_accumulation` and `f_error_doppler_step` without a live capture.

### Improvements in Efficiency:

- Optimized CPU DLL/PLL VEML tracking for pilot/data signal pairs by computing
  the pilot correlators and the data prompt in one multicorrelator pass. The
  data prompt now reuses the same carrier wipe-off as the pilot correlators
  instead of invoking a separate one-tap correlator, while non-pilot tracking
  keeps the previous correlation path.
- When dual-frequency assistance provides the Doppler of a satellite already
  tracked in the primary band (`GNSS-SDR.assist_dual_frequency_acq=true`), the
  PCPS acquisition in the secondary band now searches a single Doppler bin
  instead of the full grid, and recalibrates the `pfa`-based threshold to the
  number of bins searched. New parameter
  `Acquisition_XX.reference_bin_min_sidelobes` (default: `4`) sets the Doppler
  separation, in correlation sidelobes, that decides whether a full-grid CFAR
  search needs dedicated noise-reference bins. Acquisition `.mat` dumps include
  `doppler_center`, `doppler_narrowed`, and `doppler_num_candidates`: the first
  `doppler_num_candidates` columns of `acq_grid` are Doppler bins at
  `doppler_center - doppler_max + doppler_step * col`, and any remaining columns
  are noise-reference bins. Contributed by @joebre.
- Added an optional visibility-aware acquisition search, enabled with
  `GNSS-SDR.enable_visibility_aware_search=true` (default `false`, which leaves
  the existing search order untouched). Once a receiver position is available,
  either from a fix or from `GNSS-SDR.AGNSS_ref_location`, satellites are
  continuously classified as visible, excluded (elevation at or below
  `GNSS-SDR.search_elevation_mask`, default 0 degrees, or flagged unhealthy), or
  not yet known, using the freshest ephemeris or almanac decoded for GPS,
  Galileo, BeiDou, GLONASS, and QZSS. Idle channels then favor visible
  satellites over unknown ones, at the ratio given by
  `GNSS-SDR.visible_vs_mayvisible_search_ratio` (default 3), and skip known
  excluded ones, so less CPU is spent acquiring satellites that are below the
  horizon. The classification is refreshed whenever new navigation data arrives,
  when the receiver moves more than
  `GNSS-SDR.visibility_recompute_position_threshold_m` (default 1000 m), every
  `GNSS-SDR.visibility_recompute_interval_s` (default 120 s), and when almanac
  data becomes older than `GNSS-SDR.visibility_almanac_max_age_s` (default 3
  days). A satellite that is already being tracked is never released because of
  this classification, and `PVT.elevation_mask` still decides which observations
  enter the navigation solution. Contributed by @joebre.
- Added opt-in almanac/ephemeris Doppler prediction for secondary signals with
  `Acquisition_<signal>.alm_ephe_assisted_doppler_narrowing=true` (default
  `false`, also supported per channel). To acquire secondary signals without
  waiting for a tracked primary band, set
  `GNSS-SDR.assist_dual_frequency_acq=false`. Pre-fix prediction additionally
  requires `GNSS-SDR.doppler_prediction_before_fix=true`, an
  `AGNSS_ref_location` (and `AGNSS_ref_utc_time` for replay), and explicit,
  finite, nonnegative values for both `GNSS-SDR.clock_frequency_max_error_ppm`
  and `GNSS-SDR.receiver_max_velocity_m_s`. Missing or invalid bounds preserve
  the full Doppler search; explicit zero bounds assert no uncertainty in that
  component. The predicted center uses `GNSS-SDR.clock_frequency_offset_ppm`
  (default 0) and zero receiver velocity before a fix. Search widening honors
  `--doppler_max` and `--doppler_step` overrides, and falls back to the regular
  full search centered at 0 Hz when the uncertainty window is not narrower than
  the configured Doppler grid. Live-fix prediction refreshes its timestamp
  before both idle and channel-event acquisition attempts.
- New CUDA acquisition engine: with `-DENABLE_CUDA=ON`, any PCPS acquisition
  block can evaluate its Doppler x code-phase search grid on the GPU with
  batched cuFFTs by setting `Acquisition_XX.use_cuda=true` (or
  `GNSS-SDR.use_cuda_acquisition=true`). Peak search and detection statistics
  are unchanged, so results match the CPU implementation; the block falls back
  to the CPU if the device cannot be initialized. Added `benchmark_pcps_grid`
  (CPU baseline vs. GPU) and unit tests checking the GPU grid against the CPU
  reference and running the full GPS L1 C/A adapter on a real capture.
  Contributed by @phillipvu.

### Improvements in Interoperability:

- Added the BeiDou B1C receiver chain, with signal identifier `1D`: acquisition
  (`BEIDOU_B1C_PCPS_Ambiguous_Acquisition`, with optional QMBOC local replica),
  tracking (`BEIDOU_B1C_DLL_PLL_VEML_Tracking`, tracking the pilot component by
  default), and B-CNAV1 telemetry decoding (`BEIDOU_B1C_Telemetry_Decoder`,
  including LDPC decoding of subframes 2 and 3 and BCH decoding of subframe 1).
  The PVT engine uses the B-CNAV1 ephemeris, clock, and group-delay corrections
  (TGD_B1Cp / ISC_B1Cd), implements the BDGIM ionospheric model broadcast in
  B-CNAV1, and supports both B1C-only and mixed B1I+B1C configurations, keeping
  DNAV and B-CNAV1 ephemerides isolated and preferring B1C over B1I when both
  signals are available from the same satellite. B-CNAV1 ephemerides are also
  written to RINEX navigation files (native CNV1 records in RINEX 4.02, D1-style
  stand-in records in RINEX 3.02) and to the XML assistance-data storage. A
  sample configuration file is provided at
  `conf/File_input/Beidou/gnss-sdr_BDS_B1C_geb_if20k_fs18m_ibyte.conf`.
  Contributed by @OuWenhao16.
- Added the BeiDou B2a RNSS receiver chain (B2a_I data / B-CNAV2), with signal
  identifier `5D`: PCPS acquisition (`BEIDOU_B2A_PCPS_Acquisition`), DLL+PLL
  tracking (`BEIDOU_B2A_DLL_PLL_Tracking`; BPSK(10), 1 ms primary code, data
  component only), and B-CNAV2 telemetry decoding
  (`BEIDOU_B2A_Telemetry_Decoder`), including soft-decision 64-ary LDPC(96,48)
  decoding of the 576 coded bits into 288 information bits before CRC-24Q and
  PRN validation. The decoder reuses the B1C GF(64) arithmetic and fixed-path
  decoder, with a full-alphabet sum-product fallback for B2a. Carrier polarity
  and tracking gain are normalized before decoding. The PVT engine uses B-CNAV2
  ephemeris, clock, and group-delay corrections (TGD_B2ap / ISC_B2ad), and RINEX
  4.02 navigation files contain native CNV2 records. GEO and BDS-2 satellites
  (PRN 1-18 and 59-63) are not assigned B2a channels and are not used in PVT.
  Sample configuration files are provided at
  `conf/File_input/Beidou/gnss-sdr_BDS_B2a_file.conf` and
  `conf/File_input/Beidou/gnss-sdr_BDS_B2a_cu_l5_if20k_fs18m.conf`. Contributed
  by @huangchuhan.
- Added support for the QZSS L1 C/B signal (PRNs 203-206), broadcast by
  satellites configured to transmit it in place of L1 C/A. Observables and
  ephemerides from L1 C/B PRNs are attributed to the PRN of the satellite's
  nominal PNT signals in PVT and output products, following the RINEX 4.00
  convention. Contributed by @vladisslav2011.
- Added reception of SBAS L1 signals (EGNOS and WAAS, PRN 120-138), with signal
  identifier `S1`: PCPS acquisition (`SBAS_L1_PCPS_Acquisition`), DLL+PLL
  tracking (`SBAS_L1_DLL_PLL_Tracking`), and telemetry decoding
  (`SBAS_L1_Telemetry_Decoder`) with Viterbi FEC decoding, CRC-24Q verification,
  and message-type reporting. Decoded frames carry traceback-corrected reception
  timestamps and can be dumped to per-PRN text files in an EMS-like layout with
  `TelemetryDecoder_S1.dump=true`. SBAS satellites are not used as ranging
  sources yet. A sample configuration file is provided at
  `conf/File_input/SBAS/gnss-sdr_SBAS_EGNOS_rx.conf`. Contributed by
  @kalmancito.
- Added support for RINEX 4.02 output, activated by setting
  `PVT.rinex_version=4` in the configuration file (or with the
  `-RINEX_version=4.02` command-line flag). Observation files are generated in
  the 4.02 version format, and navigation files make use of the data record
  structure introduced in RINEX 4.00. The default behavior when
  `PVT.rinex_version` is not set remains unchanged (RINEX 3.02).
- Added an opt-in RTK path fed by NTRIP corrections. The PVT block can now
  connect to an NTRIP caster, decode the RTCM 3 base position and base
  observations, and feed time-aligned reference data to its RTKLIB
  relative-positioning solver. Supported receiver configurations, per
  constellation and freely combined: GPS L1 C/A alone or together with L2C or
  L5, Galileo E1 alone or together with E5a, and BeiDou B1C (single-frequency).
  Single-band sets run single-frequency RTK, viable on the short effective
  baselines of VRS services. GPS L5 and Galileo E5a share the same center
  frequency, and BeiDou B1C shares the GPS L1 / Galileo E1 center, so the
  combined GPS L1+L5 / Galileo E1+E5a / BeiDou B1C dual-frequency receiver needs
  only two RF channels, and a single-frequency GPS+Galileo+BeiDou receiver needs
  one. The RTCM 3 MSM decoder gained the BeiDou B1C signal identifiers and
  prefers B1C over B1I when a base station broadcasts both in the shared first
  frequency slot. The client prefers NTRIP v2 and, after a fully-sent v2
  exchange closes or times out before receiving response bytes, or returns HTTP
  400, 501, or 505, retries on a fresh NTRIP v1 connection
  (`PVT.ntrip_version=1` forces the legacy protocol). It supports TLS 1.2 or
  newer with system-CA certificate and hostname verification
  (`PVT.ntrip_tls_enabled=true`). It reconnects without blocking the GNU Radio
  work function, filters station changes and stale corrections, redacts
  credentials from RTKLIB traces, and retains an explicitly labeled single-point
  fallback when configured. VRS and nearest-station mountpoints are supported:
  the client periodically reports the rover position upstream as an NMEA GGA
  sentence (`PVT.ntrip_send_gga`, enabled by default, with the cadence set by
  `PVT.ntrip_gga_period_ms`, 10 s by default), starting as soon as the receiver
  produces its first position solution.
- The ionospheric Klobuchar coefficients and the UTC(NICT) offset parameters
  broadcast by QZSS satellites, both in the L1 C/A LNAV message and in the L5
  CNAV message, are now stored separately from the GPS ones instead of
  overwriting them. This enables the QZUT / QZSS ION RINEX 4 data records (with
  the compulsory `WIDE` subtype for the CNVX Klobuchar set, broadcast in CNAV
  Message Type 30), prevents QZSS-sourced parameters from being mislabeled as
  GPS corrections in mixed GPS + QZSS configurations, feeds the QZSS slots of
  the RTKLIB navigation structure, and adds `qzss_utc_model.xml`,
  `qzss_iono.xml`, `qzss_cnav_utc_model.xml`, and `qzss_cnav_iono.xml` to the
  XML storage output.
- QZSS ambiguities are now resolved in their own group instead of jointly with
  GPS, avoiding integer fixes across the GPS-QZSS inter-system bias, and the
  RTCM 3 decoder accepts the final RTCM 3.3 BeiDou ephemeris message type 1042
  (in addition to the draft type 63), with the a2 clock drift rate term now
  scaled per the BeiDou ICD (2^-66 instead of 2^-55).
- Cycle-slip detection by phase-doppler difference is now available: the
  detector removes the common receiver clock error as the median range-rate
  residual over all satellites before thresholding. It is enabled by setting
  `PVT.slip_threshold_doppler` (in m/s; 0, the default, disables it). The
  innovation rejection threshold in relative positioning and PPP is now split
  between carrier-phase and code observables:
  `PVT.threshold_reject_innovation_phase` complements the existing
  `PVT.threshold_reject_innovation` (which now applies to code) and defaults to
  the same value, so existing configurations behave identically; a value of 5.0
  m for the phase threshold is recommended in RTK modes.
- The double-difference ambiguity transformation now uses the index-based
  formulation, and integer ambiguity resolution is driven by a new management
  layer that can skip AR while the float position variance is still high
  (`PVT.ar_max_position_variance`, default 0.25 m^2; 0 disables the gate),
  reject newly-risen satellites and retry when the AR ratio degrades
  (`PVT.ar_filter`, default true), cycle a single satellite out of AR when no
  fix is achieved with many satellites in view (`PVT.min_drop_sats`, default 10;
  0 disables), scale the AR ratio threshold with the number of ambiguity pairs
  (`PVT.ar_ratio_min`/`PVT.ar_ratio_max`; equal values keep the fixed
  `PVT.min_ratio_to_fix_ambiguity`), and gate fixing and holding on minimum
  satellite counts (`PVT.min_fix_sats`, default 4; `PVT.min_hold_sats`,
  default 5) with a configurable fix-and-hold pseudo-measurement variance
  (`PVT.var_holdamb`, default 0.1 cycle^2). The reference satellite for double
  differencing is now selected by lowest measurement variance instead of highest
  elevation, excluding slipped satellites, which behaves better in urban
  conditions where SNR is a better quality proxy than elevation. Also fixed an
  out-of-bounds risk in the double-difference bias bookkeeping when five
  constellation groups are active.
- Added SNR-dependent and receiver-reported-stdev terms to the observation
  weighting model of the single-point and RTK solvers: `PVT.error_factor_snr`
  (m; a recomended value is 0.005) adds a term driven by the C/N0 of rover and
  base observations relative to `PVT.error_snr_max` (default 52 dB-Hz), and
  `PVT.error_factor_rcv_std` weights observations by receiver-reported
  pseudorange/carrier-phase standard deviations (new `Pstd`/`Lstd` fields in the
  observation structure, ready to be populated from the tracking-loop variance
  estimates). Both terms default to 0.0 (disabled), preserving the
  elevation-only error model.
- The single-point solver can now estimate a separate QZS-GPS inter-system bias
  instead of assuming QZSS shares the GPS receiver clock. The estimated offset
  is reported in `sol.dtr[4]`. It is opt-in via `PVT.estimate_qzss_isb=true`
  (default `false`) because the extra unknown requires one more satellite in
  mixed GPS+QZSS epochs, which degrades availability under limited sky
  visibility; enable it only in open-sky scenarios with six or more satellites
  in view.
- Added a `Bladerf_Signal_Source` for interoperability with Nuand's bladeRF
  front-ends (bladeRF x40, x115, and bladeRF 2.0 Micro xA4/xA9), streaming RX
  samples directly through `libbladeRF` (requires the `-DENABLE_BLADERF=ON`
  building flag) instead of going through `gr-osmosdr`. Supports single-channel
  (SISO) reception, an optional RX bias tee for powering an active antenna on
  the 2.0 Micro, and exposes a single overall RX gain (unlike the `if_gain` /
  `rf_gain` split used by `Osmosdr_Signal_Source`). A sample configuration file
  is provided at `conf/RealTime_input/gnss-sdr_GPS_L1_bladeRF_native.conf`.
  Contributed by @MrCry0.
- Added a new Signal Source implementation `Pocket_SDR_Signal_Source`, which
  supports
  [Pocket SDR FE](https://www.datagnss.com/products/pocketsdr-gnss-receiver)
  2CH/4CH/8CH GNSS RF front-ends through the
  [`gr-pocketsdr`](https://github.com/minhaj6/gr-pocketsdr) GNU Radio
  out-of-tree module. It requires the `-DENABLE_POCKETSDR=ON` building flag.
  Check the
  [Signal Source documentation](https://gnss-sdr.org/docs/sp-blocks/signal-source/#implementation-pocket_sdr_signal_source).
  Contributed by @minhaj6.
- Improved support for Keysight (formerly Spirent) GSS6450/GSS6425 format sample
  files. The Signal Source implementation is now named
  [`GSS6450_File_Signal_Source`](https://gnss-sdr.org/docs/sp-blocks/signal-source/#implementation-gss6450_file_signal_source),
  while retaining `Spir_GSS6450_File_Signal_Source` as a backward-compatible
  alias. It can auto-detect `.gns` file layout information, unpack 2-, 4-, 8-,
  and 16-bit samples, and expose multi-channel recordings as independent RF
  output streams.
- Reworked
  [`ION_GSMS_Signal_Source`](https://gnss-sdr.org/docs/sp-blocks/signal-source/#implementation-ion_gsms_signal_source)
  support for ION GNSS SDR metadata files. The source now validates and
  deduplicates requested streams, honors file offsets, block headers/footers,
  and omitted cycle counts, and stops finite captures cleanly with a guarded
  valve tail. Chunk unpacking now handles word endianness, padding, shifts,
  repeated lump patterns, repeated stream IDs, standard integer encodings, and
  FP32 streams as `float` or `gr_complex` outputs.
- Improved `Labsat_Signal_Source` support for LabSat 2, LabSat 3, and LabSat 3
  Wideband recordings, including more robust header parsing, corrected 2-bit
  sample decoding, multi-channel output handling, and unit-test coverage for the
  supported layouts.
- Added an opt-in `EVK1029_Signal_Source` for the SAPHYRION EVK1029, a dual-band
  (E1/E5a) or triple-band (E1/E5a/E6) GNSS evaluation kit built around the
  SY1009 RF front-end and SY1019 ADC/DSP space-grade ASICs. Reads the EVK1029
  host application's raw capture files directly (a continuous, header-less
  stream of OBA-encoded 4-bit samples, two per byte, 16 samples per
  little-endian 64-bit word), without going through the generic
  XML-metadata-driven `ION_GSMS_Signal_Source` path. Disabled by default; build
  with `-DENABLE_EVK1029=ON` to enable it.
- Improved Galileo HAS robustness and ICD compliance, including stricter MT1
  validation, correct cache/Do-Not-Use handling, TOW fallback for E6 HAS pages,
  preserved mask/IOD correction context, and corrected HAS application in
  RTKLIB/PVT.
- Fixed bugs in the generation of RTCM MSM messages.
- Fixed identification of GLONASS satellites.
- Fixed bug in the generation of the spreading code for QZSS L5 PRN 196.
- Improved validation of GPS/QZSS CNAV Clock, Ephemeris, Integrity (CEI)
  dataset.
- Implemented QZSS LNAV almanac/auxiliary pages decoding.
- Hardened BeiDou DNAV and Glonass GNAV decoding.
- Completed BeiDou D1/D2 DNAV decoding, including almanac, time, integrity,
  differential-correction, and ionospheric-grid data, with BeiDou almanacs wired
  into RTKLIB-assisted satellite visibility.
- Corrected RINEX 3/4 navigation and observation output for GPS, QZSS, Galileo,
  and BeiDou, including DNAV metadata and refreshable RINEX 4 ION/STO/EOP
  records. CNAV-only GPS/QZSS configurations now automatically use RINEX 4.02
  for both files, avoiding lossy RINEX 3 navigation records.
- Improved performance of Galileo's Viterbi decoder.
- Fixed edge cases in the retrieving of GPS L1 C/A navigation data.
- Fixed Glonass carrier phase and time annotations in RINEX files.
- Implemented handling of the GLONASS notification of a forthcoming leap second
  event (KP word in the GNAV message), improving timekeeping across leap second
  transitions.
- The NMEA printer now generates QZGSA and QZGSV sentences, reporting the QZSS
  satellites used in the PVT solution and in view (with elevation, azimuth, and
  C/N0), using the QZSS system and signal identifiers defined in NMEA 0183.
  Contributed by @vladisslav2011
- Fixed NMEA GSV C/N0 reporting for non-L1 configurations, including GPS L2 and
  L5: RTKLIB now preserves per-frequency signal strength and observation-code
  metadata in satellite status, and the NMEA printer emits the strongest
  available C/N0 with the corresponding NMEA signal identifier. Contributed by
  @vladisslav2011.
- The custom output stream defined by `monitor_pvt.proto` now includes a
  `tracked_satellites` list. Each entry reports one tracked signal (`system`,
  `prn`, `signal`), its `azimuth_deg` and `elevation_deg`, whether it was
  `combined` with another signal of the same satellite (e.g., the Galileo E1+E5a
  ionosphere-free combination), and a `used` flag telling whether it contributed
  to the reported fix. Satellites that were tracked but left out of the solution
  (below `PVT.elevation_mask`, or excluded by RAIM) are listed with
  `used = false`. Unhealthy satellites are listed with `healthy = false`.
  Contributed by @joebre.

### Improvements in Maintainability:

- Refactored main Acquisition, Tracking, and Telemetry Decoder adapters,
  simplifying interfaces and improving consistency across processing chains.
  This reduces code duplication, enhances maintainability, and eases the
  integration of new GNSS signals. Contributed by @MathieuFavreau.
- Merged the GLONASS L1 and L2 C/A telemetry decoder blocks, as well as the
  BeiDou B1I and B3I ones, which were almost identical since each pair of
  signals broadcasts the same navigation message (GNAV and DNAV, respectively),
  into single blocks parameterized by the frequency band, following the approach
  already used for the Galileo telemetry decoder. No changes are required in
  configuration files.

### Improvements in Portability:

- Refactored Python interpreter detection and improved CMake portability and
  robustness across dependency discovery, distro detection, and
  cross-compilation handling.
- The CUDA build (`-DENABLE_CUDA=ON`) works again with current toolkits and on
  NVIDIA Jetson: removed the hardcoded `sm_30` (Kepler) architecture, which
  CUDA >= 11 rejects; `CMAKE_CUDA_ARCHITECTURES` is now honored and detected
  automatically on Jetson (Orin -> 87, Xavier -> 72, TX2 -> 62, Nano -> 53) or
  set to `native` with CMake >= 3.24; the CUDA language standard follows the
  host C++ standard (C++17); imported `CUDA::cudart`/`CUDA::cufft` targets are
  linked explicitly; `-Wno-psabi` is no longer passed to `nvcc`. Contributed by
  @phillipvu.
- Added `docs/JETSON.md`, a build/verify/benchmark guide for NVIDIA Jetson.
  Contributed by @phillipvu.

### Improvements in Reliability:

- Hardened the Galileo OSNMA protocol implementation, adding support for Chain
  Renewal, Chain Revocation, Public Key Renewal, Public Key Revocation, Merkle
  Tree Renewal, and OSNMA Alert Message events. Improved the management of OSNMA
  cryptographic material and added unit tests to ensure compliance with the
  OSNMA Receiver Guidelines v1.3, including edge-case handling. Added the new
  configuration value `GNSS-SDR.osnma_mode=replay`, which disables the receiver
  wall-clock GST alignment check for OSNMA tag processing, enabling replay of
  previously captured Galileo signals while keeping all other OSNMA verification
  steps active.
- Fixed the decimation logic of the `Monitor`, `AcquisitionMonitor` and
  `TrackingMonitor` blocks: `decimation_factor` now selects every N-th epoch and
  always consumes all the input items, instead of grouping `Gnss_Synchro`
  objects into bursts and skipping others, and empty datagrams are no longer
  sent. Fixed a use-after-free memory corruption caused by
  `google::protobuf::ShutdownProtobufLibrary()` being called from the destructor
  of `Serdes_Gnss_Synchro`, before the protobuf library was actually used; the
  library is now shut down only once, at program exit. Added a unit test for the
  monitor decimation. Contributed by @vladisslav2011.
- `GPS_L1_CA_DLL_PLL_Tracking_GPU`: fixed a cross-block data race in the CUDA
  multi-correlator kernel (the carrier wipe-off and the correlation were in the
  same launch, synchronized only with `__syncthreads()`), fixed the
  `cudaHostAlloc` flags (`cudaHostAllocMapped || cudaHostAllocWriteCombined`
  evaluated to `cudaHostAllocPortable`), stopped calling `cudaDeviceReset()`
  from a per-channel destructor (it tore down the context under the other
  channels), and stopped `cudaFree()`-ing device aliases of host-mapped buffers.

### Improvements in Usability:

- The PVT Monitor now reports per-signal details for satellites used in the
  position solution, including PRN, constellation, signal, azimuth, elevation,
  and whether multiple signals were combined. Contributed by @joebre.
- The Monitor (`Monitor.enable_monitor=true`) now also reports channels that are
  tracking a signal but do not have a valid time reference yet, filling their
  entries with the latest raw tracking data (C/N0, Doppler, carrier phase) while
  keeping their observable validity flags unset. This makes the Monitor usable
  in Galileo E6-only configurations, where the time of week cannot be obtained
  from HAS pages, as well as during the initial seconds of operation, before the
  telemetry decoders attain synchronization.
- Added Galileo System Time (GST) annotations to HAS outputs when GST is decoded
  from an I/NAV channel, enabling the HAS Time of Hour (TOH) to be associated
  with an absolute UTC timestamp.
- Galileo E6 observables are now generated by default, making them available in
  RINEX files and other receiver outputs when E6 channels are configured. Since
  Galileo E6 HAS pages do not broadcast the time of week, the receiver
  configuration must also include other Galileo channels providing the time
  reference for the E6 observables, either E1 or E5b (I/NAV), or E5a (F/NAV).
  Their generation can be disabled by setting `Observables.enable_E6=false`.
  This setting is now independent of `PVT.use_e6_for_pvt`, which keeps
  controlling whether E6 observables are used in the PVT solution.
- The console now reports the RTKLIB solution status. The `First position fix`
  and periodic `Position at` lines are tagged with `[RTK FIXED]`, `[RTK FLOAT]`,
  `[DGNSS]`, `[SBAS]` or `[PPP]` (color-coded), and status transitions are
  announced once when they happen, including the LAMBDA ambiguity-resolution
  ratio and its threshold when an RTK fix is acquired or lost. The `[PPP]` label
  is only shown when precise ephemeris and clock products are actually loaded;
  PPP-mode processing on broadcast products is not labeled as PPP. Plain
  single-point operation keeps the classic, unmodified console output. The
  underlying outputs (PVT dump, Monitor, NMEA) keep reporting the raw RTKLIB
  solution status.
- A new global parameter `GNSS-SDR.observation_date` allows specifying the
  approximate date of the signal capture, in `YYYY-MM-DD` or `YYYY` format
  (e.g., `GNSS-SDR.observation_date=2014-12-20`), when post-processing recorded
  signal files. It is used to resolve the GPS mod-1024 week-number rollover:
  each broadcast week number is expanded to the 1024-week era closest to the
  given date. This works for recordings from any era, including files captured
  after the April 2019 rollover replayed far in the future, and also fixes the
  applied leap-second offset, which is derived from the resolved date. If the
  parameter is not set, the era is derived from the system clock, as before,
  which is the right choice for live operation. The `GNSS-SDR.pre_2009_file`
  flag, which could only select the August 1999 - April 2019 era, is now
  deprecated: it keeps working exactly as before, but the receiver prints a
  notice suggesting `GNSS-SDR.observation_date` instead, and it is ignored if
  the new parameter is also set.
- Reworked the Python plotting utilities under `utils/python` (acquisition,
  tracking, telemetry, observables, and PVT diagnostics). Each script now
  exposes a command-line interface (run with `--help`) and can be executed from
  any directory with configurable input and output locations, instead of
  requiring edits to the source to change file paths. The `--file-prefix` option
  takes the value of the corresponding block's `dump_filename` configuration
  parameter directly, reconstructing the dump file names the same way the
  receiver does. A new `utils/python/README.md` documents all the utilities and
  their options. Includes fixes to the acquisition grid and tracking dump
  readers and plotters contributed by @minhaj6.
- Fixed the time tags of position solutions reported in the terminal and in
  NMEA, KML, GPX, and GeoJSON outputs for configurations without GPS channels
  (e.g., Galileo-only receivers): the reported epoch was shifted by the residual
  receiver clock offset, which in the absence of GPS satellites is absorbed by
  an inter-system bias state instead of the receiver clock state. Reported
  epochs now fall on the same integer-millisecond grid as the observables, as
  they already did in configurations including GPS. RINEX files were not
  affected.
- Abseil logging now creates a unique timestamp/PID logfile for each run,
  preserving previous logs across the receiver, calibration tool, and test
  runners. On POSIX systems, an atomically updated relative symlink points to
  the latest logfile.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.21](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.21) - 2026-04-14

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.19564827.svg)](https://doi.org/10.5281/zenodo.19564827)

### Improvements in Availability:

- Introduced a histogram-based navigation data bit synchronizer used by tracking
  loops to robustly detect navigation-bit transitions in signals without
  secondary code. Lock is declared when the histogram exhibits a clearly
  dominant phase bin, verified using a configurable dominance ratio and
  stability criterion. Once synchronized, the tracking loop can safely switch to
  extended coherent integration, improving tracking sensitivity and TTFF. New
  configuration parameters are `Tracking_1C.bs_dominance_ratio` (ratio between
  the count of the dominant histogram bin and the total number of detected
  transition events, default: 0.6), `Tracking_1C.bs_stable_best_required`
  (required number of consecutive evaluations with the same dominant histogram
  bin, default: 3), and `Tracking_1C.bs_min_events_for_lock` (minimum number of
  detected transition events before lock evaluation, default: 10).

### Improvements in Interoperability:

- Enabled multi-band processing off-loading to the FPGA when using the MAX2771
  RF front-end.
- Added a new Signal Source implementation `NTLab_File_Signal_Source`, which is
  able to read files grabbed from [NTLab](https://ntlab.lt/) RF front-ends.
- Improved `Labsat_Signal_Source` by fixing multi-channel file reading from
  LabSat 3 recordings and adding initial support for LabSat 4.
- Improvements in Glonass L1/L2 C/A signal tracking and decoding of the GNAV
  message.
- Added a cycle-slip detector, with events reported in internal logging and
  RINEX observation files. This introduces a new field in `Gnss_Synchro` and in
  the corresponding `.proto` definition.
- Improved tracking of GPS L2C(M) signals.
- Fixed GPS L1 decoding failure when `pull_in_time_s` is too short.
- Improved processing chain for BeiDou B1I and B3I signals.
- Added processing chains for the Quasi-Zenith Satellite System (QZSS), Japan’s
  regional navigation satellite system, supporting L1 C/A and L5 signals.

### Improvements in Maintainability:

- Added a CI job to detect lines longer than 512 characters (avoid this
  [lintian tag](https://lintian.debian.org/tags/very-long-line-length-in-source-file.html)
  warning).
- Added formatting of `.proto` files with clang-format. Added check in CI job.
- Major refactoring of the `GNSSFlowgraph` and `GNSSBlockFactory` class
  implementations, greatly improving maintainability, simplifying the addition
  of new signals, and eliminating a lot of duplicated code. Awesome contribution
  by @MathieuFavreau.
- Major refactoring of the acquisition adapters and GNU Radio blocks, improving
  maintainability and extensibility. Another excellent contribution by
  @MathieuFavreau.
- Refactoring of Telemetry Decoder adapters for better maintainability.
- Refactored the internal handling of multi-signal configurations in the PVT
  block for improved maintainability and extensibility. Another excellent
  contribution by @MathieuFavreau.
- Major refactoring of the RINEX printer, significantly improving
  maintainability and correcting several bugs. The printer now consistently
  populates all observable fields when multiple signals exist for the same
  constellation, writing zeros for missing observables as needed to strictly
  match the observables header format. Another excellent contribution by
  @MathieuFavreau.
- Integration of Glonass L1/L2 C/A signal tracking into the main tracking
  engine. Removed `GLONASS_L1_CA_DLL_PLL_C_Aid_Tracking` and
  `GLONASS_L1_CA_DLL_PLL_C_Aid_Tracking` Tracking block implementations,
  replaced by `GLONASS_L1_CA_DLL_PLL_Tracking` and
  `GLONASS_L1_CA_DLL_PLL_Tracking`.

### Improvements in Portability:

- Fixed building option `-DENABLE_ION=ON` when using CMake >= 4.0.
- Updated `gsl-lite` to v1.0.1. See the
  [gsl-lite release](https://github.com/gsl-lite/gsl-lite/releases/tag/v1.0.1).
- Updated local `cpu_features` library to v0.10.1.
- Allow linking against Boost 1.89.0.
- Added implementations of several `volk_gnsssdr` kernels for the RISC‑V Vector
  (RVV) instruction set. Awesome contribution by @BigTurtle8 (Marcus Alagar) as
  part of Google Summer of Code 2025.

### Improvements in Usability:

- Added a Python-based GNSS skyplot visualization utility at
  `utils/skyplot/skyplot.py`, which generates a skyplot from a RINEX navigation
  file and saves the image in usual image formats. It requires `numpy` and
  `matplotlib`.
- Added a Python-based OSNMA timeline viewer visualization utility at
  `utils/osnma-log-viewer/osnma_log_viewer.py`, which generates a plot from a
  GNSS-SDR log file containing OSNMA messages. It requires `matplotlib` and
  `pandas`.
- `File_Signal_Source` fixed file length and sample skip calculations on 32-bit
  systems.
- Fixed tracking the same PRN in multiple channels. Previously, this could
  happen when the number of acquisition channels was close to the number of
  available PRNs for a given signal.
- Added a new global configuration parameter, `GNSS-SDR.tow_to_trk`. When set to
  `true`, Telemetry blocks send asynchronous messages back to the Tracking
  blocks containing the information required to compute the TOW and week number
  at the tracking stage. The default value is `false`.
- Fixed a long-standing issue in which acquisition blocks still blocked
  execution even when `blocking=false` was specified in the configuration.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.20](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.20) - 2025-04-01

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.15126929.svg)](https://doi.org/10.5281/zenodo.15126929)

### Improvements in Interoperability:

- Improved error handling in UDP connections.
- Make it possible to receive multiple constellations using a single channel
  wideband device (HackRF/LimeSDR/USRP). Demonstration:
  https://www.youtube.com/watch?v=ZQs2sFchJ6w
  https://www.youtube.com/watch?v=HnZkKj9a-QM
- Add the following signal sources for use when GNSS-SDR is operating on SoC
  FPGA boards (`-DENABLE_FPGA=ON`):
  - `ADRV9361_Z7035_Signal_Source_FPGA`: Analog Devices ADRV9361-Z7035 board.
  - `FMCOMMS5_Signal_Source_FPGA`: FMCOMMS5 analog front-end.
  - `MAX2771_EVKIT_Signal_Source_FPGA`: MAX2771 evaluation kit analog front-end.
  - `DMA_Signal_Source_FPGA`: FPGA DMA working in post-processing mode.

  When building GNSS-SDR for the SoC FPGA, the following options can be passed
  to CMake with possible values of `ON` or `OFF`, and their default value is
  `OFF`:
  - `-DENABLE_AD9361`: Checks if the IIO driver is installed and builds the
    `ADRV9361_Z7035_Signal_Source_FPGA` and the `FMCOMMS5_Signal_Source_FPGA`
    sources.
  - `-DENABLE_MAX2771`: Checks if the SPIdev driver is installed and builds the
    `MAX2771_EVKIT_Signal_Source_FPGA` source.
  - `-DENABLE_DMA_PROXY`: Checks if the DMA proxy driver is installed for
    controlling the DMA in the FPGA and enables its usage.

- Add the `ION_GSMS_Signal_Source`, which is able to process raw data files
  described with the
  [ION GNSS Software Defined Receiver Metadata Standard](https://sdr.ion.org/).
  It requires the `-DENABLE_ION=ON` building configuration option.
- The `Monitor` and `PVT` blocks are now able to send data to multiple UDP
  ports.
- Add experimental decoding of Galileo's I/NAV ARAIM Integrity Support Message
  (ISM) as defined in the OS SIS ICD v2.1. Values, if received, are only logged
  but not used.
- Added new
  [`Cshort_To_Gr_Complex`](https://gnss-sdr.org/docs/sp-blocks/data-type-adapter/#implementation-cshort_to_gr_complex)
  Data Type Adapter implementation.
- The
  [Osmosdr_Signal_Source](https://gnss-sdr.org/docs/sp-blocks/signal-source/#implementation-osmosdr_signal_source)
  has gained two new optional configuration parameters: `iq_balance_mode` and
  `dc_offset_mode`, both of which are set to Automatic by default.
- Implemented missing GPS almanac decoding.

### Improvements in Maintainability:

- Updated GSL implementation to v0.42.0. See the
  [gsl-lite release](https://github.com/gsl-lite/gsl-lite/releases/tag/v0.42.0).
- Code formatting now based on clang-format 19.

### Improvements in Portability:

- Fix building against google-glog 0.7.x.
- Find dependencies in the loongarch64 architecture.
- Soft transition from [GFlags](https://github.com/gflags/gflags) and
  [Google Logging (glog)](https://github.com/google/glog) to Abseil
  [Logging](https://abseil.io/docs/cpp/guides/logging) and
  [Flags](https://abseil.io/docs/cpp/guides/flags) libraries. While gflags and
  glog have dutifully served GNSS-SDR for over a decade, they are now showing
  signs of aging. The latest version of gflags dates back six years now,
  although the master branch seems to be maintained. Glog remains well
  maintained, with its latest version v0.7.1 released in June 2024, but with no
  active development of new features and stuck at C++14. Abseil, on the other
  hand, represents a contemporary evolution in software development, supports
  C++17 and C++20, and has absorbed the functionalities of flags and logging
  from its predecessors. Furthermore, as Abseil has become a prerequisite for
  the latest versions of Protocol Buffers, its eventual inclusion in GNSS-SDR's
  indirect dependencies is inevitable. Leveraging Abseil allows for eliminating
  the need for gflags and glog, thereby reducing the number of mandatory
  dependencies for GNSS-SDR in forthcoming GNU/Linux distributions. For seamless
  integration, GNSS-SDR requires a quite recent minimum version of Abseil,
  v20240116. If an older version is detected, the library will not be utilized,
  and GNSS-SDR will fall back to using gflags and glog, which still can be used
  and are fully supported. A new CMake configuration option
  `-DENABLE_GLOG_AND_GFLAGS=ON` is available to force the usage of glog and
  gflags instead of Abseil, even if a valid version of that library is present.
  If the Abseil version installed in your system is too old but you still want
  to try it, you can also force the downloading and building of a recent version
  with the new CMake configuration flag `-DENABLE_OWN_ABSEIL=ON` (requires
  CMake >= 3.24, otherwise it has no effect). This change has a downside in
  maintainability, since the source code becomes plagued with preprocessor
  directives required to maintain compatibility both with gflags and glog, and
  with Abseil.
- Historically, GNSS-SDR linked against the GnuTLS library for cryptographic
  functions. If GnuTLS was not found, then the building system looked for and
  linked against OpenSSL as a fallback. This was due to the OpenSSL 1.x dual
  license scheme, which was incompatible with GPL v3.0 license, preventing it
  from being a mandatory dependency for GNSS-SDR in most GNU/Linux
  distributions. This issue was solved with the release of OpenSSL 3.0.0, which
  transitioned to the Apache License 2.0, fully compatible with GPL v3.0.
  Accordingly, the GNSS-SDR building system now looks for OpenSSL in the first
  place and, if not found, then it looks for GnuTLS as a fallback. The new CMake
  configuration option `-DENABLE_GNUTLS=ON` allows linking against GnuTLS
  instead of OpenSSL.
- Allow linking against Boost 1.87.0.
- Replace the System V queues by boost::interprocess, improving portability.
- Improve detection of Homebrew or Macports in macOS.

### Improvements in Reliability

- Implementation of the Galileo Open Service Navigation Message Authentication
  (OSNMA), a data authentication function for the Galileo Open Service worldwide
  users, freely accessible to all. OSNMA provides receivers with the assurance
  that the received Galileo navigation message is coming from the system itself
  and has not been modified. OSNMA is enabled by default if the receiver
  configuration defines Galileo E1 OS channels. More details can be found in
  [Introducing GNSS Navigation Message Authentication](https://gnss-sdr.org/osnma).

### Improvements in Usability:

- Tidy up the `conf/` folder.
- Add `install` and `uninstall` targets to the `nav_msg_listener` utility.
- **Potential Breaking Change**: The source tree has been refactored to follow a
  more conventional folder structure. This may disrupt user pipelines that
  relied on the previous structure and could break development branches that
  were branched off from `next` before this change. The key changes are:
  - The `tests` and `utils` directories have been moved from the `src` folder to
    the root of the source tree.
  - The empty `build` and `data` folders have been removed. Users can create a
    building folder using `mkdir build` or by having CMake handle it:
    `cmake -S . -B build`.
  - All default names for dump or input files starting with `../data/<filename>`
    have been changed to `./<filename>`.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.19.1](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.19.1) - 2024-01-26

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.10579595.svg)](https://doi.org/10.5281/zenodo.10579595)

- Fix formatting of the `CITATION.cff` file.

## [GNSS-SDR v0.0.19](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.19) - 2024-01-23

### Improvements in Efficiency:

- Fixed some performance inefficiencies detected by Coverity Scan.

### Improvements in Interoperability:

- Added a new PVT configuration boolean flag (`flag_geohash_log_out`) that
  enables or disables the Position Geohash tag output in INFO log files. Set to
  `false` by default.
- New fields have been added to the custom output stream defined by
  `monitor_pvt.proto`:
  - `utc_time` (a [RFC 3339](https://www.rfc-editor.org/rfc/rfc3339) datetime
    string),
  - velocity in the local ENU frame (`vel_e`, `vel_n`, and `vel_u`), in m/s,
  - the course over ground, `cog`, in degrees,
  - the status of the Galileo's High Accuracy Service, `galhas_status`:
    - 0: HAS data not available
    - 1: HAS Corrections applied
  - `geohash`, an
    [encoded geographic location](https://en.wikipedia.org/wiki/Geohash).

### Improvements in Maintainability

- Removed useless casts and shadowed variables, improving source code
  readability.

### Improvements in Portability:

- Updated local `cpu_features` library to v0.9.0.
- `volk_gnsssdr`: fix syntax for Python 3.12 without breaking backward
  compatibility with Python 2.7.
- Fixed linking against GNU Radio v3.10.9.1.
- Make use of new API if linking against VOLK >= 3.1.
- Fixed undefined behaviour in `volk_gnsssdr` arising from incompatibility
  between complex numbers in C and C++.
- Now build system paths are not leaked when cross-compiling.
- Enabled building using macOS Sonoma and `arm64` processor architecture.

### Improvements in Repeatability:

- A Kalman filter is now available in the PVT block, smoothing the outputs of a
  simple Least Squares solution and improving the precision of delivered fixes.
  It can be enabled by setting `PVT.enable_pvt_kf=true` in the configuration
  file. The user can set values for the measurement and process noise
  covariances with the following optional parameters (here with their default
  values): `PVT.kf_measures_ecef_pos_sd_m=1.0`, in [m];
  `PVT.kf_measures_ecef_vel_sd_ms=0.1`, in [m/s];
  `PVT.kf_system_ecef_pos_sd_m=2.0`, in [m]; and
  `PVT.kf_system_ecef_vel_sd_ms=0.5`, in [m/s].

### Improvements in Scalability:

- Fixed some potential data race conditions detected by Coverity Scan.

### Improvements in Usability:

- The Galileo E1B Reduced CED parameters usage has been set to `false` by
  default. You can activate its usage with
  `TelemetryDecoder_1B.use_reduced_ced=true` in your configuration file.
- The generation of Galileo E6B observables has been disabled if the user sets
  `PVT.use_e6_for_pvt=false`, fixing the PVT computation in some multi-band
  configurations.
- Fix bug in the custom binary output (`PVT.enable_monitor=true`) output rate.
  Before this fix, it was outputting data every 20 ms, instead of observing the
  `PVT.output_rate_ms` setting.
- Now the program exits properly if a SIGINT signal is received (_e.g._, the
  user pressing Ctrl+C, or another user application sending an interruption
  signal).
- The estimated CN0 value is now printed in the terminal when navigation data is
  successfully decoded.
- Fixed GPS navigation message satellite validation.
- Latitude and longitude are now reported in the terminal with six decimal
  places (the sixth decimal place worths up to 0.11 m), instead of the
  overkilling nine (the ninth decimal place worths up to 110 microns).
  Similarly, height in meters is now reported with two decimal places instead of
  three, and velocity in m/s also with two decimal places instead of three.
- Fixed the rate at which KML, GPX, GeoJSON, and NMEA annotations are made. The
  rate is now set by `PVT.output_rate_ms` (`500` ms by default), and can be
  particularized by `PVT.kml_rate_ms`, `PVT.gpx_rate_ms`, `PVT.geojson_rate_ms`,
  and `PVT.nmea_rate_ms`. Those values should be multiples of
  `PVT.output_rate_ms`, or the least common multiple will be taken.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.18](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.18) - 2023-04-06

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.7805514.svg)](https://doi.org/10.5281/zenodo.7805514)

### Improvements in Accuracy:

- Processing and application of the corrections provided by the Galileo High
  Accuracy Service (HAS) to the PVT solution. It requires at least a Galileo E1
  (or E5a) + Galileo E6B configuration. A new configuration parameter
  `PVT.use_has_corrections`, set to `true` by default, can be used to deactivate
  the application of HAS corrections but still retrieve the HAS data if set to
  `false`.

### Improvements in Availability:

- Fixed bug that made the PVT block to not resolve position anymore after a loss
  of samples event.
- Improved non-coherent acquisition when `Acquisition_XX.blocking=false`.
- Implemented processing of BeiDou PRN 34 up to PRN 63 signals.
- Implemented Hamming code correction for Glonass navigation message.
- Now the first iteration of the PVT computation is initialized by the Bancroft
  method. This allows to get PVT fixes in some unusual geometries (_e.g._,
  GNSS-like signals transmitted by LEO satellites). This initialization is
  performed by default. You can opt-out by setting `PVT.bancroft_init=false` in
  your configuration file.

### Improvements in Interoperability:

- Enabled PVT computation in the Galileo E5a + E5b receiver. Observables
  reported in the RINEX file.
- Fixed PVT computation in the Galileo E5b-only receiver.
- Get E6B observables and PVT solutions in the Galileo E1B + E6B receiver.
  Decoding of HAS messages as described in the
  [HAS SIS ICD v1.0](https://www.gsc-europa.eu/sites/default/files/sites/all/files/Galileo_HAS_SIS_ICD_v1.0.pdf).
  Generation of RTCM 3.2 messages from the received HAS messages in the
  [IGS State Space Representation (SSR) Format](https://files.igs.org/pub/data/format/igs_ssr_v1.pdf).
  Specifically, it generates messages of type IGM01 (SSR Orbit Correction),
  IGM02 (SSR Clock Correction), IGM03 (SSR Combined Orbit and Clock Correction),
  and IGM05 (SSR Code Bias).
- Added a `ZMQ_Signal_Source` for working with streams of samples published via
  [ZeroMQ](https://zeromq.org/).
- Fixed register unpacking for Labsat3W files in `Labsat_Signal_Source`. This
  fix is only available if gnss-sdr is linked against Boost >= 1.58.0.

### Improvements in Maintainability:

- The now archived [GPSTk toolkit](https://github.com/SGL-UT/GPSTk), used in
  some optional tests and applications, has been replaced by the new
  [GNSSTk](https://github.com/SGL-UT/gnsstk) C++ Library. Compatibility with the
  former GPSTk toolkit is maintained.

### Improvements in Portability:

- Improved detection of the BLAS library under macOS / Macports (the `lapack`
  port dependency installed with the `+openblas` variant does not install `blas`
  but `openblas`, which is used as a replacement if `blas` is not found).
- Removed duplicated files in the Secure User Plane Location implementation,
  which caused issues when linking with some compilers.
- Added support for Xilinx's Zynq UltraScale+ devices (requires the
  `-DENABLE_FPGA=ON` building option).
- Fixed running time error if the `gnss-sdr` binary and/or the GNU Radio
  libraries were built with the `-D_GLIBCXX_ASSERTIONS` compiler option. This is
  added by default in some GNU/Linux distributions (e.g., ArchLinux and Fedora).
- Fixed linking against libunwind when the glog library is built locally.
- The configuration options at building time `-DENABLE_OWN_GLOG`,
  `-DENABLE_OWN_ARMADILLO`, and `-DENABLE_OWN_GNSSTK` can now be switched `ON`
  and `OFF` without the need to start from an empty building folder.
- Improved CMake handling of the spdlog library used by GNU Radio >= 3.10.
- Make use of the C++20 standard if the environment allows for it.
- Improved passing of compiler flags to `volk_gnsssdr` if the corresponding
  environment variables are defined. This fixes warnings in some packaging
  systems.
- Improved support for the RISC-V architecture.
- Test files are now downloaded at configuration time instead of being included
  in the source tree. This allows for a smaller package and fixes Lintian
  `very-long-line-length-in-source-file` warnings since those files were not
  recognized as binaries. The configuration flag `-DENABLE_PACKAGING=ON` passed
  to CMake deactivates file downloading.
- The `ENABLE_GENERIC_ARCH` building option was removed, simplifying the process
  of building the software in non-x86 processor architectures.
- If the Protocol Buffers dependency is not found, it is downloaded, built and
  statically linked at building time. If CMake >= 3.13 and the
  [Abseil C++ libraries](https://github.com/abseil/abseil-cpp) >= 20230117 are
  installed on your system, Protocol Buffers v22.2 will be used. If those
  requirements are not met, Protocol Buffers v21.4 will be used instead
  (requires autotools).
- Since Debian 8 "Jessie", which enjoyed Long Term Support until the end of June
  2020, is not anymore in the Debian official repositories, we drop its support.
- Fixes for GCC 13 and Clang 16.

### Improvements in Usability:

- Fixed large GLONASS velocity errors and the extended correlator when using the
  `GLONASS_L1_CA_DLL_PLL_C_Aid_Tracking` and
  `GLONASS_L2_CA_DLL_PLL_C_Aid_Tracking` implementations.
- The `UHD_Signal_Source` learned a new parameter `otw_format` for setting the
  [over-the-wire data format](https://files.ettus.com/manual/page_configuration.html#config_stream_args_otw_format)
  (that is, the format used between the device and the UHD) in some devices,
  thus allowing to select the `sc8` format instead of the default `sc16`. This
  would reduce the dynamic range and increase quantization noise, but also
  reduce the load on the data link and thus allow more bandwidth.
- The `UHD_Signal_Source` learned another two optional parameters:
  `device_recv_frame_size` and `device_num_recv_frames` for overriding
  [transport layer defaults](https://files.ettus.com/manual/page_transport.html).
- Added gain setting and reading for the XTRX board when using the
  `Osmosdr_Signal_Source` implementation of a `SignalSource`.
- The `Osmosdr_Signal_Source` implementation learned a new parameter `if_bw` to
  manually set the bandwidth of the bandpass filter on the radio frontend.
- The new configuration parameter `Channels_XX.RF_channel_ID` allows to specify
  the signal source per channel group.
- New configuration parameter `PVT.use_unhealthy_sats`, set by default to
  `false`, allows processing observables of satellites that report an unhealthy
  status in the navigation message if set to `true`.
- Added the [Geohash](https://en.wikipedia.org/wiki/Geohash) of the PVT solution
  in the internal logs.
- Allowed the CMake project to be a sub-project.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.17](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.17) - 2022-04-20

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.6473244.svg)](https://doi.org/10.5281/zenodo.6473244)

### Improvements in Availability:

- Compute PVT solutions when using GPS L5 signals even if the satellite is
  reported as not healthy in the CNAV message.

### Improvements in Portability:

- Updated `cpu_features` library to v0.7.0. The building option
  `ENABLE_OWN_CPUFEATURES` has been replaced by `ENABLE_CPUFEATURES`, defaulting
  to `ON`.
- Fixed building against GNU Radio v3.10.2.0.

### Improvements in Reliability:

- Fix some defects detected by Coverity Scan 2021.12.1.

### Improvements in Usability:

- Added a script at `src/utils/scripts/download-galileo-almanac.sh` that
  downloads an XML file with the latest Galileo almanac published by the
  European GNSS Service Centre at https://www.gsc-europa.eu/gsc-products/almanac

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.16](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.16) - 2022-02-15

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.6090349.svg)](https://doi.org/10.5281/zenodo.6090349)

### Improvements in Availability:

- Added the Galileo E5b receiving chain. The software is now able to compute PVT
  solutions as a standalone Galileo E5b receiver.
- Improved Time-To-First-Fix when using GPS L1 C/A signals, fixing a bug that
  was making the receiver to drop the satellite if the PLL got locked at 180
  degrees, and making some optimizations on bit transition detection.
- Fixed a bug that prevented from obtaining PVT fixes with Galileo E1 OS signals
  if the I/NAV subframe type 0 was the first decoded subframe.

### Improvements in Interoperability:

- Fixed setting of the signal source gain if the AGC is enabled when using the
  AD9361 front-end.
- Fixed the regeneration of Galileo ephemeris from the reduced clock and
  ephemeris data (CED) defined in the Galileo E1B INAV message introduced in
  Galileo OS SIS ICD Issue 2.0.
- Added a `Limesdr_Signal_Source` for interoperability with LimeSDR (requires
  [gr-limesdr](https://github.com/myriadrf/gr-limesdr) and the
  `-DENABLE_LIMESDR=ON` building flag).

### Improvements in Maintainability:

- Rewritten Viterbi decoder for Galileo navigation messages. Encapsulated in a
  class instead of being implemented as free inline functions. This improves
  memory management and source code readability.
- Prefer initialization to assignment in constructors. This improves the
  readability of the code, could potentially increase performance, and allows
  for easier detection of unused data members (see the
  [CppCoreGuidelines](https://github.com/isocpp/CppCoreGuidelines/blob/master/CppCoreGuidelines.md/#Rc-initialize)).
  Added the `cppcoreguidelines-prefer-member-initializer` clang-tidy check to
  enforce this policy.
- Non-functional change: Fixed formatting defects detected by clang-format 13.0.
- Non-functional change: Simplified flow graph disconnection.
- Updated GSL implementation to v0.40.0. See the
  [gsl-lite release](https://github.com/gsl-lite/gsl-lite/releases/tag/v0.40.0).
- CI - `cpplint` job on GitHub: Added the `build/include_what_you_use` filter
  for early detection of missing includes.
- CI - `clang-tidy` job on GitHub: More robust detection of LLVM paths installed
  by homebrew.

### Improvements in Portability:

- Fixed building against the new API in the gr-iio component present in GNU
  Radio v3.10.X.Y.
- Fixed building against GNU Radio v3.10.X.Y, which does not support the C++20
  standard.
- Fixed building against GNU Radio v3.10.X.Y, which replaced
  [log4cpp](https://log4cpp.sourceforge.net/) by the
  [spdlog](https://github.com/gabime/spdlog) and
  [fmt](https://github.com/fmtlib/fmt) libraries.
- Updated `cpu_features` library for improved processor detection.

### Improvements in Reliability:

- Fixed some potential buffer overflows.
- Avoid source code lines longer than 512 characters. This was a warning raised
  by Lintian (very-long-line-length-in-source-file). Long lines in source code
  could be used to obfuscate the source code and to hide stuff like backdoors or
  security problems.

### Improvements in Usability:

- Added a new monitor to extract the decoded data bits of the navigation
  messages and send them elsewhere via UDP. Activated by setting
  `NavDataMonitor.enable_monitor=true`,
  `NavDataMonitor.client_addresses=127.0.0.1` and `NavDataMonitor.port=1237` in
  the configuration file. Format described in the `nav_message.proto` file. A
  simple listener application written in C++ is included in
  `src/utils/nav-listener` as an example.
- Extract successful rate of the CRC check in the decoding of navigation
  messages. This can be enabled by setting
  `TelemetryDecoder_XX.dump_crc_stats=true` and, optionally,
  `TelemetryDecoder_XX.dump_crc_stats_filename=./crc_stats` in the configuration
  file. At the end of the processing (or exiting with `q` + `[Enter]`), the CRC
  check success rate will be reported in a file.
- The `UHD_Signal_Source` learned to dump data in folders that do not exist,
  _e.g._, if `SignalSource.dump=true`,
  `SignalSource.dump_filename=./non-existing/data.dat`, and the `non-existing`
  folder does not exist, it will be created if the running user has writing
  permissions. This also works for absolute paths.
- Added a new configuration parameter `PVT.rtk_trace_level` that sets the
  logging verbosity level of the RTKLIB library.
- Added a new output parameter `Flag_PLL_180_deg_phase_locked` in the monitor
  output that indicates if the PLL got locked at 180 degrees, so the symbol sign
  is reversed.
- Fixed a bug in the satellite selection algorithm for configurations with a
  large number of channels. The maximum number of channels per signal is now
  limited to the number of available satellites per system minus one. The number
  of channels performing concurrent acquisition, `Channels.in_acquisition`,
  cannot be larger than the total number of channels. The program will stop if
  those requirements are not met in the configuration file.
- Fixed program termination when using `File_Signal_Source` and extended
  integration times.
- The `Fifo_Signal_Source` Signal Source implementation learned to handle the
  `ibyte` type.
- Added a `CITATION.cff` file.
- Updated version of the Contributor Covenant to version 2.1.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.15](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.15) - 2021-08-23

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.5242839.svg)](https://doi.org/10.5281/zenodo.5242839)

### Improvements in Availability:

- Added the reading of reduced clock and ephemeris data (CED) in the Galileo E1B
  INAV message introduced in Galileo OS SIS ICD Issue 2.0. If the reduced CED is
  available before the full ephemeris set, it is used for PVT computation until
  the full set has not yet been received. This can contribute to shortening the
  Time-To-First-Fix. Still experimental.
- Added the exploitation of the FEC2 Erasure Correction in the Galileo E1B INAV
  message introduced in Galileo OS SIS ICD Issue 2.0. This can contribute to
  shortening the Time-To-First-Fix. Since the added computational cost could
  break some real-time configurations, this feature is disabled by default. It
  can be activated from the configuration file by adding
  `TelemetryDecoder_1B.enable_reed_solomon=true`.
- Reduction of the TTFF in GPS L1 and Galileo E1 by improving the frame
  synchronization mechanism.

### Improvements in Maintainability:

- The Contributor License Agreement (CLA) signing for new contributors has been
  replaced by a
  [Developer's Certificate of Origin (DCO)](https://github.com/gnss-sdr/gnss-sdr/blob/next/.github/DCO.txt),
  which implies that contributed commits in a pull request need to be signed as
  a manifestation that contributors have the right to submit their work under
  the open source license indicated in the contributed file(s) (instead of
  asking them to sign the CLA document).
- Improved handling of changes in GNU Radio 3.9 FFT API.
- Improved handling of the filesystem library.
- Added an abstract class `SignalSourceInterface` and a common base class
  `SignalSourceBase`, which allow removing a lot of duplicated code in Signal
  Source blocks, and further abstract file-based interfaces behind them.
- Do not apply clang-tidy fixes to protobuf-generated headers.
- Refactored private implementation of flow graph connection and disconnection
  for improved source code readability.
- Added a base class for GNSS ephemeris, saving some duplicated code and
  providing a common nomenclature for ephemeris' parameters. New generated XML
  files make use of the new parameters' names.
- Update GSL implementation to 0.38.1. See
  https://github.com/gsl-lite/gsl-lite/releases/tag/v0.38.1
- Update references to the latest GPS ICDs (IS-GPS-200M, IS-GPS-800H,
  IS-GPS-705H) published in May, 2021.

### Improvements in Portability:

- Avoid collision of the `cpu_features` library when installing the
  `volk_gnsssdr` library on its own, and VOLK has already installed its version.
  Added a new building option `ENABLE_OWN_CPUFEATURES`, defaulting to `ON` when
  building `gnss-sdr` but defaulting to `OFF` when building a stand-alone
  version of `volk_gnsssdr`. When this building option is set to `ON`, it forces
  the building of the local version of the `cpu_features` library, regardless of
  whether it is already installed or not.
- CMake's `<policy_max>` version bumped to 3.21. The minimum CMake version is
  2.8.12.
- Fix building when using the Xcode generator, Xcode >= 12 and CMake >= 3.19.
- Fix building of FPGA blocks when linking against GNU Radio >= 3.9 and/or
  Boost >= 1.74.
- Fix linking of the `<filesystem>` library when using GCC 8.x and GNU Radio >=
  3.8.
- If the Matio library is not found, now it is configured and built by CMake
  instead of using autotools.
- Added support for Apple M1 AArch64 architecture processor and for FreeBSD on
  x86, improved AMD microarchitecture detection.
- CMake now selects the C++23 standard if the environment allows for it.
- Improved detection of Gnuplot and `gnss_sim` when cross-compiling.
- NEON kernel implementations of the `volk_gnsssdr` library are now enabled in
  aarch64 architectures.

### Improvements in Reliability

- Bug fix in the Galileo E1/E5 telemetry decoder that produced incorrect timing
  information if a satellite is lost and then readquired.
- Check satellites' health status. If a satellite is marked as not healthy in
  its navigation message, the corresponding observables are not used for
  navigation.

### Improvements in Usability:

- Added a new `Fifo_Signal_Source` implementation that allows using a
  [Unix FIFO](https://en.wikipedia.org/wiki/Named_pipe) as a signal source, thus
  allowing to multiplex signal streams outside of `gnss-sdr`, letting another
  program hold access to the receiver, or allowing signal sources that are not
  supported by `gnss-sdr` but can dump the signal to a FIFO.
- Avoid segmentation faults in the flow graph connection and/or starting due to
  some common inconsistencies in the configuration file.
- Provide hints to the user in case of failed flow graph connection due to
  inconsistencies in the configuration file.
- Fix segmentation fault if the RINEX output was disabled.
- Added a feature that optionally enables the remote monitoring of GPS and
  Galileo ephemeris using UDP and [Protocol Buffers](https://protobuf.dev/).
- Now building the software passing the `-DENABLE_FPGA=ON` to CMake does not
  make the receiver unusable when running on non-FPGA-enabled platforms. On
  FPGA-enabled platforms, now it is possible to run non-FPGA-enabled
  configurations.
- Fix bug that made the Monitor block to always set to 0 the
  `carrier_phase_rads` parameter value.
- The `Labsat_Signal_Source` implementation of the `SignalSource` block now can
  read files in the LabSat 3 Wideband format (`.LS3W`). When using this format,
  this source block can provide multiple RF chain outputs.
- Replace `Receiver.sources_count` configuration parameter name by
  `GNSS-SDR.num_sources`. The former parameter name is still read to ensure
  backward compatibility with configuration files using that nomenclature.
- Fix bug in searching for gr-iio when CMake was re-run several times with
  different settings for the `-DENABLE_FMCOMMS2` or `-DENABLE_PLUTOSDR` building
  options.
- Fix building when using UHD >= v4.0.0.0.
- Fix building for `-DENABLE_FMCOMMS2=ON` and/or `-DENABLE_PLUTOSDR=ON` when the
  built-in gr-iio module introduced in GNU Radio 3.10 is found. This in-tree GNU
  Radio module takes precedence over the gr-iio package provided at
  https://github.com/analogdevicesinc/gr-iio. If the GNU Radio module is found,
  the other one is ignored.
- File `changelog.md` renamed to the more usual `CHANGELOG.md` uppercase name.
- New global configuration parameter `GNSS-SDR.observable_interval_ms`, set by
  default to 20 [ms], allows to control the internal rate at which computed
  observables sets are processed (50 observables sets per second by default).
- Fix bug in the `Monitor.decimation_factor` parameter, which was not working
  properly for other values than 1.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.14](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.14) - 2021-01-08

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.4428100.svg)](https://doi.org/10.5281/zenodo.4428100)

### Improvements in Availability:

- Fixed bug in acquisition detection when the configuration parameter
  `Acquisition_XX.threshold` was set but `Acquisition_XX.pfa` was not, causing
  false locks.
- Fixed anti-jamming filters: `Pulse_Blanking_Filter`, `Notch_Filter`, and
  `Notch_Filter_Lite`.

### Improvements in Efficiency:

- Faster `SignalConditioner` block when its implementation is set to
  `Pass_Through`.

### Improvements in Interoperability:

- Added the Galileo E6 B/C signal structure based on E6-B/C Codes Technical
  Note, Issue 1, January 2019, including Acquisition and Tracking blocks. The
  Telemetry Decoder is still empty (only the CRC is checked, based on Galileo
  High Accuracy Service E6-B Signal-In-Space Message Specification v1.2, April
  2020).

### Improvements in Maintainability:

- Added a common shared pointer definition `gnss_shared_ptr`, which allows
  handling the `boost::shared_ptr` to `std::shared_ptr` transition in GNU Radio
  3.9 API more nicely.
- Support new FFT and firdes blocks' API in GNU Radio 3.9.
- Added detection of inconsistent function prototypes in `volk_gnsssdr` library
  kernels at compile time.
- Fixed defects detected by clang-tidy check `bugprone-reserved-identifier`, and
  added to the checks list. This check corresponds to CERT C Coding Standard
  rule
  [DCL37-C](https://wiki.sei.cmu.edu/confluence/display/c/DCL37-C.+Do+not+declare+or+define+a+reserved+identifier)
  as well as its C++ counterpart,
  [DCL51-CPP](https://wiki.sei.cmu.edu/confluence/display/cplusplus/DCL51-CPP.+Do+not+declare+or+define+a+reserved+identifier).
- Applied and added more clang-tidy checks related to readability:
  `readability-make-member-function-const` and `readability-qualified-auto`.

### Improvements in Portability:

- Fixed `-DENABLE_OWN_GLOG=ON` building option when gflags is installed and it
  is older than v2.1.2 (_e.g._, in CentOS 7).
- Improved handling of old gflags versions, minimum version set to 2.1.2.
  Replaced `google::` by `gflags::` namespace when using functions of the gflags
  library.
- Replaced `git://` by `https://` as the used protocol when downloading Gflags,
  so it can work through firewalls requiring authentication.
- Fixed static linking of the matio library when downloaded and built by CMake.
- Improved CPU feature detection by switching to Google's
  [cpu_features](https://github.com/google/cpu_features) library: The
  `volk_gnsssdr` library had its own CPU feature detection methods, which were
  not totally reliable and difficult to implement across compilers and OSes.
  This is now handled by the `cpu_features` library, thus building upon that
  expertise. Since that library has higher dependency version requirements than
  GNSS-SDR, the old method is still used in old development environments. No
  extra dependency is needed. This change is transparent to the user, since
  everything is managed by the CMake scripts.
- The `volk_gnsssdr` library can be built on Microsoft Windows and can execute
  SIMD instructions on that OS.
- Removed all instances of `_mm256_zeroupper()` in the `volk_gnsssdr` library,
  since they are not required and lead to miscompilation with GCC 10.2 and
  optimization level `-O3`.
- Fixed building with `-DENABLE_CUDA=ON` for blocks implemented with CUDA.
- Fixed linking against the ORC library if it is present in the system.
- Fixed a bug introduced in v0.0.13 that prevented getting Galileo-only PVT
  fixes in some environments.
- Fixed duplication of protobuf build tree if it was locally built and then
  installed with `DESTDIR` variable set.

### Improvements in Usability:

- Fixed a bug when enabling pseudorange carrier smoothing in other bands than
  L1.
- If `SignalConditioner.implementation=Pass_Through`, then all the configuration
  parameters for the `DataTypeAdapter`, `InputFilter` and `Resampler` blocks are
  ignored. This was the default behavior in GNSS-SDR v0.0.12, but it changed in
  v0.0.13. This change recovers the old behavior.
- Fixed occasional segmentation fault when exiting with `q` + `[Enter]` keys if
  `Acquisition_XX.blocking=false`.
- Fixed the termination of the receiver with `q` + `[Enter]` keys when using the
  `Osmosdr_Signal_Source` implementation of the `SignalSource` block.
- The `Labsat_Signal_Source` implementation of the `SignalSource` block now can
  be throttled with the new parameters `SignalSource.enable_throttle_control`
  and `SignalSource.throttle_frequency_sps`, thus allowing the emulation of
  real-time operation.
- Improved General Block diagram, both in content and in image resolution.
- The `Custom_UDP_Signal_Source` implementation now accepts
  `SignalSource.sample_type=cfloat`, in addition to the existing 4 and 8-bit
  length sample types.
- Fixed the `obsdiff` and `rinex2assist` utilities when installed if they were
  built with a locally downloaded version of GPSTk.
- The generated HTML documentation now makes use of the Doxygen grouping
  feature.
- Improved rendering of equations in HTML documentation generated by Doxygen.
  Make use of MathJax for equation rendering. Added new building option
  `ENABLE_EXTERNAL_MATHJAX`, set to `ON` by default. If set to `OFF`, it allows
  using a local installation of MathJax 2.
- Improved dumps in Telemetry Decoding blocks. Now they include the raw
  navigation message bits. If `TelemetryDecoder_XX.dump=true`, the resulting
  `.dat` binary file is also delivered in `.mat` format, which is readable from
  Matlab and Python.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.13](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.13) - 2020-07-29

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.3965566.svg)](https://doi.org/10.5281/zenodo.3965566)

### Improvements in Efficiency:

- Faster internal handling of `Gnss_Synchro` objects by reducing the amount of
  copying via adding `noexcept` move constructor and move assignment operators,
  so the move semantics are also used in STL containers.
- All `std::endl` have been replaced by the `'\n'` character, since there is no
  need to always flush the stream.
- Performed a stack reordering of class members that seems to offer
  statistically better performance in some processor architectures and/or
  compilers.
- Add building option `ENABLE_STRIP` to generate stripped binaries (that is,
  without debugging symbols), smaller in size and potentially providing better
  performance than non-stripped counterparts. Only for GCC in Release build
  mode. Set to `OFF` by default.

### Improvements in Maintainability:

- Improved usage of smart pointers to better express ownership of resources.
- Add definition of `std::make_unique` for buildings with C++11, and make use of
  it through the source code.
- Private members in headers have been sorted by type and size, minimizing
  padding space in the stack and making the files more readable for humans.
- Simpler, less error-prone design of the `GNSSBlockFactory` class public API
  and internal implementation.
- Simpler API for the `Pvt_Solution` class.
- Improved system constant definition headers, numerical values are only written
  once.
- Improved `const` correctness.
- The software can now be built against the GNU Radio 3.9 API that uses standard
  library's smart pointers instead of Boost's. Minimum GNU Radio required
  version still remains at 3.7.3.
- The software can now be built against Boost <= 1.73 (minimum version: 1.53).
- Fixed building with GCC 10 (gcc-10 and above flipped a default from `-fcommon`
  to `-fno-common`, causing an error due to multiple defined lambda functions).
- Fixed warnings raised by GCC 10 and Clang 10.
- Various improvements in the CMake scripts: better decision on the C++ standard
  to use; simplifications for various API dependency and environment versions
  requirements, with more intuitive naming for variables; fixed the
  `ENABLE_CLANG_TIDY` option; better GFORTRAN module; and broader adoption of
  the modern per-target approach.

### Improvements in Portability:

- The software can now be cross-compiled on Petalinux environments.
- Removed python six module as a dependency if using Python 3.x.
- Make use of `std::span` if the compiler supports it, and use `gsl-lite` as a
  fallback. The latter has been updated to version
  [0.37.0](https://github.com/gsl-lite/gsl-lite/releases/tag/0.37.0).
- Improved finding of `libgfortran` in openSUSE and Fedora distributions.
- Improved interface for FPGA off-loading.
- Allow a random name for the build type. If not recognized, it is set to
  `None`. This allows packaging in some distributions that pass an arbitrary
  name as the build type (e.g., Gentoo) to avoid unexpected compiler flags. The
  building option `ENABLE_PACKAGING` must be set to `ON` when packaging.
- Do not stop the receiver if SysV message queues cannot be created.

### Improvements in Reliability:

- Fixed a bug in GLONASS GNAV CRC computation.
- Fixed a bug in GLONASS time year.
- Fixed a possible buffer overflow in the generation of RTCM messages.
- Fixed bugs which could cause a random crash on receiver stopping.

### Improvements in Reproducibility:

- Improved reproducibility of the `volk_gnsssdr` library: Drop compile-time CPU
  detection.

### Improvements in Testability:

- Add building option `ENABLE_BENCHMARKS`, which activates the building of
  benchmarks for some code snippets, making it easier to developers to benchmark
  different implementations for the same purpose. Set to `OFF` by default.

### Improvements in Usability:

- Do not pollute the source directory if the software is built from an
  out-of-source-tree directory. Downloaded external sources and test raw files
  are now stored in a `./thirdparty` folder under the building directory. In the
  case of an out-of-source-tree build, the generated binaries are stored in an
  `./install` folder, also under the building directory. The old behavior for
  generated binaries is maintained if the building is done from any source tree
  subfolder (for instance, `gnss-sdr/build`): in that case, binaries are stored
  in the source tree (under `gnss-sdr/install`).
- Defined new `GNSS-SDR.GPS_banned_prns`, `GNSS-SDR.Galileo_banned_prns`,
  `GNSS-SDR.Glonass_banned_prns` and `GNSS-SDR.Beidou_banned_prns` configuration
  parameters. The user can specify lists of satellites that will not be
  processed (e.g., `GNSS-SDR.Galileo_banned_prns=14,18` since Galileo E14 and
  E18 satellites are not usable for PVT). Satellites on those lists will never
  be assigned to a processing channel.
- Added acquisition and tracking monitors, with configuration examples.
- Added a Matlab script to quantize the input signal with a given number of bits
  per sample.
- Fixed the building option `-DENABLE_LOG=OFF`, which strips internal logging
  from the binary and can help to reduce its size and ultimately to speed up the
  receiver. In binaries with enabled logging, it still can be disabled by
  passing the command line flag `--minloglevel=3` to `gnss-sdr`. This can be
  relevant in embedded devices with scarce storage capabilities.
- Fixed a bug in the Signal Sources configuration that made the number of
  samples parameter ignored when too large (that is, when set larger than
  2^31-1). Now the `samples` parameter accepts values up to 2^64-1, that is,
  18,446,744,073,709,551,615 samples.
- Fixed a bug in the forwarding of NMEA messages to a serial port (configuration
  of the `PVT.nmea_dump_devname` parameter was ignored).
- Updated version of the Contributor Covenant to version 2.0. Added badge in the
  README.md file.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.12](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.12) - 2020-03-13

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.3709089.svg)](https://doi.org/10.5281/zenodo.3709089)

### Improvements in Accuracy:

- Improved accuracy of the C/N0 estimator.

### Improvements in Availability:

- Fixed computation of acquisition threshold when using the `Acquisition_XX.pfa`
  configuration parameter, including non-coherent accumulation
  (`Acquisition_XX.max_dwells` > 1).

### Improvements in Efficiency:

- Faster implementation of the Viterbi decoder for Galileo navigation messages.
- The `-O3` flag is now passed to GCC in `Release` and `RelWithDebInfo` build
  types (instead of `-O2`), thus enabling tree vectorization. Disabled if
  building for Fedora or Gentoo.

### Improvements in Flexibility:

- New Tracking parameters allow the configuration of the C/N0 and lock detector
  smoothers, as well as the activation of the FLL in pull-in and steady-state
  stages.
- Added new Tracking parameter `Tracking_XX.carrier_aiding`, allowing
  enabling/disabling of carrier aiding to the code tracking loop.
- New PVT parameter `PVT.enable_rx_clock_correction` allows to enable or disable
  the continuous application of the Time solution correction (clock steering) to
  the computation of Observables. By default is set to `false` (that is,
  disabled).
- New PVT parameter `PVT.max_clock_offset_ms`: if
  `PVT.enable_rx_clock_correction` is set to `false`, this parameter sets the
  maximum allowed local clock offset with respect to the Time solution. If the
  estimated offset exceeds this parameter, a clock correction is applied to the
  computation of Observables.
- Fixed L5 and E5a receiver chains when tracking the data component.
- Added new PVT configuration parameter `PVT.rinex_name` to specify a custom
  name of the generated RINEX files. A commandline flag `--RINEX_name` is also
  available, and overrides the configuration.

### Improvements in Interoperability:

- Fixed PVT solution in receivers processing L1 plus L2C and/or L5 signals.
- Fixed the initialization of the carrier phase accumulator. Carrier phase
  measurements are now usable to compute integer ambiguity resolution.
- Added carrier phase observable initialization to match the pseudorange length.
- Added RINEX files generation for triple-band configurations (L1 + L2C + L5 and
  L1 + E1 + L2C + L5 + E5a).
- Fixed bugs in the decoding of BeiDou navigation messages.
- Fixed bugs in the generation of RTCM messages.
- Fixed a bug in feeding Galileo channels' observations to RTKLIB, which was
  causing wrong date of PVT fixes in Galileo-only receivers and not considering
  Galileo observations in multi-constellation receivers when using signals after
  the GPS rollover on April 6, 2019.
- Improved management of devices with the AD9361 RF transceiver.
- Fixed bugs in FPGA off-loading.

### Improvements in Maintainability:

- Rewriting of acquisition and tracking adapters, thus avoiding a lot of code
  duplication.
- New CMake option `-DENABLE_ARMA_NO_DEBUG` defines the macro `ARMA_NO_DEBUG`,
  which disables all run-time checks, such as bounds checking, in the Armadillo
  library. This will result in faster code. This option is disabled by default
  during development, but automatically set to `ON` if the option
  `ENABLE_PACKAGING` is set to `ON`.
- All shadowed variables detected by passing `-Wshadow` to the compiler have
  been fixed (see https://rules.sonarsource.com/cpp/RSPEC-1117?search=shadow and
  MISRA C++:2008, 2-10-2 - Identifiers declared in an inner scope shall not hide
  an identifier declared in an outer scope).
- Apply more clang-tidy checks related to readability:
  `readability-avoid-const-params-in-decls`,
  `readability-braces-around-statements`, `readability-isolate-declaration`,
  `readability-redundant-control-flow`, and
  `readability-uppercase-literal-suffix`. Fixed raised warnings.
- Fixed a number of defects detected by `cpplint.py`. Filters applied:
  `+build/class`, `+build/c++14`, `+build/deprecated`,
  `+build/explicit_make_pair`, `+build/include_what_you_use`,
  `+build/printf_format`, `+build/storage_class`, `+readability/constructors`,
  `+readability/namespace`, `+readability/newline`, `+readability/utf8`,
  `+runtime/casting`, `+runtime/explicit`, `+runtime/indentation_namespace`,
  `+runtime/init`, `+runtime/invalid_increment`,
  `+runtime/member_string_references`, `+runtime/memset`, `+runtime/operator`,
  `+runtime/printf`, `+runtime/printf_format`, and `+whitespace/blank_line`.
- `clang-format` can now be applied to the whole code tree without breaking
  compilation.
- Added more check options to `.clang-tidy` file.
- Default Python version is now >= 3.4. Python 2.7 still can be used in systems
  where Python 3 is not available (e.g., CentOS 7, Debian 8, Ubuntu 10.04).
- CMake now passes the `-DCMAKE_BUILD_TYPE` (or configuration in
  multi-configuration generators like Xcode) to modules built along with
  `gnss-sdr` (e.g, the `volk_gnsssdr` library and googletest). Build types
  available: `None`, `Release` (by default), `Debug`, `RelWithDebInfo`,
  `MinSizeRel`, `Coverage`, `NoOptWithASM`, `O2WithASM`, `O3WithASM`, `ASAN`.
- Fix runtime errors when compiling in `Debug` mode on macOS.
- Updated links in comments through the source code and in CMake scripts.
- Update GSL implementation to 0.36.0. See
  https://github.com/gsl-lite/gsl-lite/releases/tag/v0.36.0
- Create a CI job on GitHub to ensure that `clang-tidy` has been applied in most
  of the source code (some optional blocks and tests are left apart).
- Create a CI job on GitHub to ensure that `clang-format` has been applied.
- Create a CI job on GitHub to ensure that `cpplint` filters have been applied.
- Create a CI job on GitHub to ensure compliance with REUSE Specification (see
  https://reuse.software)
- Create a CI job on GitHub using `prettier` (https://prettier.io/) to check
  markdown files formatting.
- Create a CI job on GitHub to check the formatting of CMake scripts using
  `cmakelint` (see https://github.com/richq/cmake-lint).

### Improvements in Openness:

- Make software compliant with REUSE Specification – Version 3.0 (see
  https://reuse.software/spec/).

### Improvements in Portability:

- The CMake scripts now find dependencies in Debian's riscv64 architecture.
- Enable AVX2 kernels of the `volk_gnsssdr` library when using the Clang
  compiler.
- Fixed building in some ARM-based devices. Now Clang and ARMClang can be used
  for native building.
- Added toolchain files for building gnss-sdr and the `volk_gnsssdr` library in
  several ARM processor architectures, including those in Raspberry Pi 3 and 4.
- The software can now be built using Xcode (passing `-GXcode` to CMake) without
  previous manual installation of `volk_gnsssdr`.
- The software can now be built using Xcode (passing `-GXcode` to CMake) without
  gflags, glog, matio, PugiXML, Protocol Buffers or googletest previously
  installed.
- Now the `volk_gnsssdr` library can be built on Microsoft Windows.
- Now the `volk_gnsssdr` library makes use of C11 `aligned_alloc` where
  available.
- Improved CMake script for cross-compilation and for the detection of AVX, AVX2
  and NEON (v7 and v8) instructions.
- Fixed warnings raised by CMake 3.17.
- Fixed warnings raised by `cmake --warn-uninitialized ..`
- Fixed the receiver's availability in systems in which the Sys V message queue
  mechanism is not available.

### Improvements in Reliability:

- Decoding of navigation messages no longer rely on implementation defined
  behavior for shifting left a signed integer.
- Removed usage of functions with insecure API (e.g., `strcpy`, `sprintf`).
- New type alias `volk_gnsssdr::vector` allows both aligned memory allocation
  and automatic deallocation.
- Fixed a memory leak in the generation of Galileo PRN codes.
- Added clang-tidy checks `clang-analyzer-security.*`,
  `clang-analyzer-optin.portability.UnixAPI` clang-tidy checks. Fixed raised
  warnings.
- Fixed `cpplint.py` `runtime/printf` and `runtime/explicit` errors.
- All constructors callable with one argument are marked with the keyword
  explicit. See MISRA C++:2008, 12-1-3 - All constructors that are callable with
  a single argument of fundamental type shall be declared explicit.

### Improvements in Repeatability:

- Added the option to apply carrier smoothing of code pseudoranges with new
  Observables parameter `Observables.enable_carrier_smoothing`.
- Fixed normalization of DLL discriminator in BPSK modulations when the spacing
  between correlators was not 0.5.

### Improvements in Testability:

- Add receiver runtime to `position_test` report.
- Improvements in FPGA unit tests.
- Add new utility tool `obsdiff` to perform single and double differences
  computations from observation RINEX files. Requires GPSTk and Armadillo >=
  9.800.

### Improvements in Usability:

- A new global parameter `GNSS-SDR.pre_2009_file` allows to process raw sample
  files containing GPS L1 C/A signals dated before July 14, 2009.
- Improved DLL-PLL binary dump MATLAB/Octave plot script. Old versions removed.
- Simplified RTKLIB error log.
- Added a Python 3 plotting script to show relative performance of generic
  `volk_gnsssdr` kernels wrt. SIMD fastest versions.
- Added reporting of velocity in the terminal.
- Added reporting of user clock drift estimation, in ppm, in the `Pvt_Monitor`
  and in internal logging (`Debug` mode).
- Updated documentation generated by Doxygen, now the `pdfmanual` target works
  when using ninja.
- CMake now generates an improved summary of required/optional dependency
  packages found and enabled/disabled features, including the building system
  and GNSS-SDR, CMake and compiler versions. This info is also stored in a file
  called `features.log` in the building directory.
- Markdown files have been wrapped to 80 characters line length to make it
  easier to read them from the terminal.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.11](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.11) - 2019-08-04

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.3359989.svg)](https://doi.org/10.5281/zenodo.3359989)

This release has several improvements in different dimensions, addition of new
features and bug fixes:

### Improvements in Accuracy:

- Local clock correction based on PVT solution, allowing the delivery of
  continuous observables.
- Fix a bug in broadcast ionospheric parameters usage.

### Improvements in Availability:

- Improved mechanism for false lock detection in the Tracking loops.
- Fixed bug in Galileo INAV/FNAV message decoding when PLL is locked at 180
  degrees, which prevented from correct navigation message decoding in some
  situations.
- Fixed bug that caused a random deadlock in the Observables block, preventing
  the computation of PVT fixes.
- Fixed PVT computation continuity through the TOW rollover.
- Improved signal acquisition and tracking mechanisms in high dynamic scenarios.

### Improvements in Efficiency:

- Added mechanism for assisted acquisition of signals on a secondary band when
  the primary has already been acquired. This allows a great reduction of the
  computational load in multi-frequency configurations.
- Tracking loops now perform bit synchronization, simplifying the decoding
  process in Telemetry blocks and FPGA-offloading.
- Improved preamble detection implementation in the decoding of navigation
  messages (acceleration by x1.6 on average per channel).
- Shortened Acquisition to Tracking transition time.
- Applied clang-tidy checks and fixes related to performance:
  `performance-faster-string-find`, `performance-for-range-copy`,
  `performance-implicit-conversion-in-loop`,
  `performance-inefficient-algorithm`,
  `performance-inefficient-string-concatenation`,
  `performance-inefficient-vector-operation`, `performance-move-const-arg`,
  `performance-move-constructor-init`, `performance-noexcept-move-constructor`,
  `performance-type-promotion-in-math-fn`,
  `performance-unnecessary-copy-initialization`,
  `performance-unnecessary-value-param`, `readability-string-compare`.

### Improvements in Flexibility:

- Rewritten Control Thread and GNSS flow graph for increased control of
  channels' status and smarter assignation of satellites in multi-band
  configurations.
- New Tracking parameters allow the configuration of PLL and DLL filters order.
- Added parameter to enable FLL during pull-in time.
- Configurable pull-in time in the Tracking loops.

### Improvements in Interoperability:

- Added the BeiDou B1I and B3I receiver chains.
- Fix bug in GLONASS dual frequency receiver.
- Added a custom UDP/IP output for PVT data streaming.
- Improved Monitor block with UDP/IP output for internal receiver's data
  streaming.
- Custom output formats described with `.proto` files, making easier to other
  applications reading them in a forward and backward-compatible fashion upon
  future format changes. New dependency: Protocol Buffers >= 3.0.0
- Fixes in RINEX generation: week rollover, annotations are not repeated anymore
  in navigation files. Parameter `PVT.rinexnav_rate_ms` has been removed,
  annotations are made as new ephemeris arrive.
- Fixes in RTCM messages generation: week rollover.

### Improvements in Maintainability:

- The internal communication mechanism based on `gr::msg_queue` has been
  replaced by a thread-safe, built-in asynchronous message passing system based
  on GNU Radio's Polymorphic Types. This change is backwards-compatible and
  prevents from a failure in case of a possible future deprecation or removal of
  the `gr::msg_queue` API.
- Deprecated `boost::asio::io_service` replaced by `boost::asio::io_context` if
  Boost > 1.65
- CMake turns all policies to ON according to the running version up to version
  3.15.
- Usage of clang-tidy integrated into CMake scripts. New option
  `-DENABLE_CLANG_TIDY=ON` executes clang-tidy along with compilation. Requires
  clang compiler.
- Applied clang-tidy checks and fixes related to readability:
  `readability-container-size-empty`, `readability-identifier-naming`,
  `readability-inconsistent-declaration-parameter-name`,
  `readability-named-parameter`, `readability-non-const-parameter`,
  `readability-string-compare`.
- Improved includes selection following suggestions by `include-what-you-use`
  (see https://include-what-you-use.org/), allowing faster compiles, fewer
  recompiles and making refactoring easier.
- Massive reduction of warnings triggered by clang-tidy checks.
- Throughout code cleaning and formatting performed with automated tools in
  order to reduce future commit noise.

### Improvements in Portability:

- Added interfaces for FPGA off-loading in GPS L1 C/A, Galileo E1b/c, GPS L2C,
  GPS L5 and Galileo E5a receiver chains.
- CMake scripts now follow a modern approach (targets and properties) but still
  work with 2.8.12.
- Improvements for macOS users using Homebrew.
- The software builds against GNU Radio >= 3.7.3, including 3.8.0. Automatically
  detected, no user intervention is required.
- The `volk_gnsssdr` library can now be built without requiring Boost if the
  compiler supports C++17 or higher.
- The Boost Filesystem library is not anymore a required dependency in cases
  where it can be replaced by `std::filesystem`. Automatically detected, no user
  intervention is required.
- CMake scripts automatically select among C++11, C++14, C++17, or C++20
  standards, the most recent as possible, depending on compiler and dependencies
  versions.
- Drawback in portability: Protocol Buffers >= 3.0.0 is a new required
  dependency.

### Improvements in Reliability:

- Included the Guidelines Support Library. General improvement of memory
  management, replacement of raw pointers by containers or smart pointers.
- Applied clang-tidy checks and fixes related to High Integrity C++:
  `performance-move-const-arg`, `modernize-use-auto`,
  `modernize-use-equals-default`, `modernize-use-equals-delete`,
  `modernize-use-noexcept`, `modernize-use-nullptr`, `cert-dcl21-cpp`,
  `misc-new-delete-overloads`, `cert-dcl58-cpp`, `cert-err52-cpp`,
  `cert-err60-cpp`, `hicpp-exception-baseclass`, `hicpp-explicit-conversions`.
- Fixed a number of defects detected by Coverity Scan (version June 2019).

### Improvements in Usability:

- The receiver now admits FPGA off-loading, allowing for real time operation in
  embedded systems at high sampling rates and high number of signals and
  channels per signal in multiple bands.
- Fixed program termination (avoiding hangs and segfaults in some
  platforms/configurations).
- The `Labsat_Signal_Source` now terminates the receiver's execution when the
  end of file(s) is reached. It now accepts LabSat 2 filenames and series of
  LabSat 3 files.
- Added configuration parameters to set the annotation rate in KML, GPX, GeoJSON
  and NMEA outputs, set by default to 1 s.
- New parameter `PVT.show_local_time_zone` displays time in the local time zone.
  Subject to the proper system configuration of the machine running the software
  receiver. This feature is not available in old compilers.
- CMake now generates a summary of required/optional dependency packages found
  and enabled/disabled features. This info is also stored in a file called
  features.log in the building directory.
- Improved information provided to the user in case of building configuration
  and runtime failures.
- Remove abandoned building option `-DENABLE_GN3S` and `Gn3s_Signal_Source`
  implementation.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.10](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.10) - 2018-12-14

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.2279988.svg)](https://doi.org/10.5281/zenodo.2279988)

This release has several improvements in different dimensions, addition of new
features and bug fixes:

### Improvements in Accuracy:

- Part of the RTKLIB core library has been integrated into GNSS-SDR. There is
  now a single PVT block implementation which makes use of RTKLIB to deliver PVT
  solutions, including Single and PPP navigation modes.
- Fixed CN0 estimation for other correlation times than 1 ms.
- Improved computation of tracking parameters and GNSS observables.
- Other minor bug fixes.

### Improvements in Availability:

- Internal Finite State Machines rewritten for improved continuity in delivering
  position fixes. This fixes a bug that was stalling the receiver after about
  six hours of continuous operation.
- Redesign of the time counter for enhanced continuity.
- Improved flow graph in multi-system configurations: the receiver does not get
  stalled anymore if no signal is found from the first system.
- Improved acquisition and tracking sensitivity.
- Added mechanisms for Assisted GNSS, thus shortening the Time-To-First-Fix.
  Provision of data via XML files or via SUPL v1.0. Documented at
  https://gnss-sdr.org/docs/sp-blocks/global-parameters/
- Other minor bug fixes.

### Improvements in Efficiency:

- Added the possibility of non-blocking acquisition, which works well when using
  real-time data from an RF front-end.
- Improved flow graph in multi-band configurations: satellites acquired in one
  band are immediately searched in others.
- Complex local codes have been replaced by real codes, alleviating the
  computational burden.
- New `volk_gnsssdr` kernels: `volk_gnsssdr_16i_xn_resampler_16i_xn.h`,
  `volk_gnsssdr_16ic_16i_rotator_dot_prod_16ic_xn.h`,
  `volk_gnsssdr_32f_xn_resampler_32f_xn.h`, and
  `volk_gnsssdr_32fc_32f_rotator_dot_prod_32fc_xn.h`.
- Some AVX2 implementations added to the `volk_gnsssdr` library.
- Improvement in C++ usage: Use of const container calls when result is
  immediately converted to a const iterator. Using these members removes an
  implicit conversion from iterator to const_iterator.
- Output printers can be shut down, with some savings in memory and storage
  requirements.
- A number of code optimizations here and there.

### Improvements in Flexibility:

- A number of new parameters have been exposed to the configuration system.
- Possibility to choose Pilot or Data component for tracking of GPS L5 and
  Galileo E5a signals.
- Enabled extended coherent integration times for signal tracking.
- Configurable coherent and/or non-coherent signal acquisition.
- Some configuration parameters can now be overridden by commandline flags for
  easier use in scripts.

### Improvements in Interoperability:

- Added the GPS L5 receiver chain.
- Added the GLONASS L1 SP receiver chain.
- Added the GLONASS L2 SP receiver chain.
- Improvements in the Galileo E5a and GPS L2C receiver chains.
- Updated list of available GNSS satellites.
- Added five more signal sources: `Fmcomms2_Signal_Source` (requires gr-iio),
  `Plutosdr_Signal Source` (requires gr-iio), `Spir_GSS6450_File_Signal_Source`,
  `Labsat_Signal_Source` and `Custom_UDP_Signal_Source` (requires libpcap).
  Documented in https://gnss-sdr.org/docs/sp-blocks/signal-source/
- Improved support for BladeRF, HackRF and RTL-SDR front-ends.
- Added tools for the interaction with front-ends based on the AD9361 chipset.
- Intermediate results are now saved in MAT-file format (`.mat`), readable from
  Matlab/Octave and from Python via h5py.
- Added the GPX output format.
- Improvements in the generation of KML files.
- Improvements in the NMEA output. The receiver can produce GPGGA, GPRMC, GPGSA,
  GPGSV, GAGSA and GAGSV sentences.
- Improvements in the RTCM server stability.
- Improvements in the correctness of generated RINEX files.
- The receiver can read and make use of Galileo almanac XML files published by
  the European GNSS Service Centre at
  https://www.gsc-europa.eu/gsc-products/almanac
- Own-defined XML schemas for navigation data published at
  https://github.com/gnss-sdr/gnss-sdr/tree/next/docs/xml-schemas
- Added program `rinex2assist` to convert RINEX navigation files into XML files
  usable for Assisted GNSS. Only available building from source. See
  https://github.com/gnss-sdr/gnss-sdr/tree/next/src/utils/rinex2assist

### Improvements in Maintainability:

- Setup of a Continuous Integration system that checks building and runs QA code
  in a wide range of GNU/Linux distributions (Arch Linux, CentOS, Debian,
  Fedora, OpenSUSE, Ubuntu) and releases. See
  https://gitlab.com/gnss-sdr/gnss-sdr
- Creation of multi-system processing blocks, drastically reducing code
  duplication and maintainability time.
- Automated code formatting with clang-format. This tool is widely available and
  easy to integrate into many code editors, and it also can be used from the
  command line. It cuts time spent on adhering to the project's code formatting
  style.
- Improvement in C++ usage: C-style casts have been replaced by C++ casts.
  C-style casts are difficult to search for. C++ casts provide compile time
  checking ability and express programmers' intent better, so they are safer and
  clearer.
- Improvement in C++ usage: The override special identifier is now used when
  overriding a virtual function. This helps the compiler to check for type
  changes in the base class, making the detection of errors easier.
- Improvement in C++ usage: A number of unused includes have been removed. Order
  of includes set to: local (in-source) headers, then library headers, then
  system headers. This helps to detect missing includes.
- Improvement in C++ usage: Enhanced const correctness. Misuses of those
  variables are detected by the compiler.
- Improved code with clang-tidy and generation of a `compile_commands.json` file
  containing the exact compiler calls for all translation units of the project
  in machine-readable form if clang-tidy is detected.
- Applied some style rules to CMake scripts.
- Minimal versions of dependencies identified and detected.

### Improvements in Portability:

- Several CMake scripts improvements, more verbose outputs in case of errors.
  Building configuration has been documented in
  https://gnss-sdr.org/docs/tutorials/configuration-options-building-time/
- Improved SDK for cross-compilation in embedded devices. Documented in
  https://gnss-sdr.org/docs/tutorials/cross-compiling/
- Improved control over minimum required versions for core dependencies.
- The software builds with C++11, C++14 and C++17 standards.
- The software can now be built using GCC >= 4.7.2 or LLVM/Clang >= 3.4.0
  compilers on GNU/Linux, and with Clang/AppleClang on macOS.
- The Ninja build system can be used in replacement of make.
- The `volk_gnsssdr` library can be built using Python 2.7+ or Python 3.6+.
- The `volk_gnsssdr` library is now ready for AArch64 NEON instructions.
- Improved detection of required and optional dependencies in many GNU/Linux
  distributions and processor architectures.
- Improvement in C++ usage: The `<ctime>` library has been replaced by the more
  modern and portable `<chrono>` (except for the interaction with RTKLIB).
- Improvement in C++ usage: The `<stdio.h>` library has been replaced by the
  more modern and portable `<fstream>` for file handling.
- Improvement in C++ usage: C++ libraries preferred over C libraries (e.g.,
  `<cctype>` instead of `<ctype.h>`, `<cmath>` instead of `<math.h>`).
- Fix compatibility with Boost 1.67 (closes Debian bug #911882
  https://bugs.debian.org/cgi-bin/bugreport.cgi?bug=911882)
- Fixes required by Debian packaging.
- Fixes required by Macports packaging.
- A downside in portability: BLAS and LAPACK libraries are now required even in
  ARM devices.
- A downside in portability: the matio library >= 1.5.3 is a new required
  dependency. If not found, it is downloaded and built automatically at building
  time, but this requires libtool, automake and hdf5 already installed in the
  system.
- A downside in portability: the PugiXML library is a new required dependency.
  If not found, it is downloaded and built automatically at building time.

### Improvements in Reliability:

- Introduced 3 new Input Filter implementations for pulsed and narrowband
  interference mitigation: `Pulse_Blanking_Filter`, `Notch_Filter` and
  `Notch_Filter_Lite`. Documented in
  https://gnss-sdr.org/docs/sp-blocks/input-filter/
- Improved flow graph stability.
- Introduction of high-integrity C++ practices into the source code and included
  in the coding style guide. See https://gnss-sdr.org/coding-style/
- Fixed a number of defects detected by Coverity Scan.
- Improvement of QA code and addition of a number of new tests. Documented at
  https://gnss-sdr.org/docs/tutorials/testing-software-receiver-2/
- Improvement in C++ usage: `rand()` function replaced by `<random>` library.
- Improvement in C++ usage: `strlen` and `strncpy` have been replaced by safer
  C++ counterparts.
- Improvement in C++ usage: Some destructors have been fixed, avoiding
  segmentation faults when exiting the program.
- Website switched from http to https. Links in the source tree switched when
  available.

### Improvements in Reproducibility:

- Setup of a Continuous Reproducibility system at GitLab for the automatic
  reproduction of experiments. The concept was introduced in
  https://ieeexplore.ieee.org/document/8331069/ Example added in the
  `src/utils/reproducibility/ieee-access18/` folder.
- Fixes of Lintian warnings related to build reproducibility.

### Improvements in Scalability:

- Improvements in multi-system, multi-band receiver configurations. The receiver
  now accepts any number of channels and systems in the three available bands.
- All possible combinations of signals and integration times are now accepted by
  the Observables block.

### Improvements in Testability:

- Several Unit Tests added. Documentation of testing concepts and available
  tests at https://gnss-sdr.org/docs/tutorials/testing-software-receiver/
- New extra unit test `AcquisitionPerformanceTest` checks the performance of
  Acquisition blocks.
- New extra unit test `TrackingPullInTest` checks acquisition to tracking
  transition.
- New extra unit test `HybridObservablesTest` checks the generation of
  observables.
- Improved system testing: position_test accepts a wide list of parameters and
  can be used with external files.
- Receiver channels can now be fixed to a given satellite.
- Testing integrated in a Continuous Reproducibility system (see above).
- Improved CTest support in `volk_gnsssdr`.

### Improvements in Usability:

- All Observables block implementations have been merged into a single
  implementation for all kinds of GNSS signals, making it easier to configure.
- All PVT block implementations have been merged into a single implementation
  for all kinds of GNSS signals, making it easier to configure.
- Misleading parameter name `GNSS-SDR.internal_fs_hz` has been replaced by
  `GNSS-SDR.internal_fs_sps`. The old parameter name is still read. If found, a
  warning is provided to the user. The old name will be removed in future
  releases.
- Updated and improved online documentation of processing blocks at
  https://gnss-sdr.org/docs/sp-blocks/
- Improved documentation of required dependency packages in several GNU/Linux
  distributions.
- Dump and output files can now be stored anywhere.
- Parameter names with the same role have been harmonized within different block
  implementations.
- Added a changelog, a code of conduct, a contributing guide and a pull-request
  template in the source tree.
- Added colors to the commandline user interface.
- Updated manfiles.
- Updated examples of configuration files under the `conf/` folder.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.9](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.9) - 2017-02-13

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.291371.svg)](https://doi.org/10.5281/zenodo.291371)

This release has several improvements, addition of new features and bug fixes in
many dimensions:

### Improvements in Accuracy:

- Major rewriting in the generation of pseudoranges.
- Fixed bug in Galileo E5a/I codes.
- Fixed bug in Galileo E1 correlator spacing.
- Fixed bug that was causing errors in receivers above the troposphere.
- Fixed 16-bit complex resampler.
- Improved time tracking algorithm.
- Added Bancroft's algorithm implementation for PVT initialization.

### Improvements in Availability:

- Improved numerical stability of the PVT solution. The infamous bug that was
  causing apparently random error peaks has finally been fixed.

### Improvements in Efficiency:

- VOLK_GNSSSDR: Added NEON,AVX and unaligned protokernels for
  `volk_gnsssdr_32f_index_max_32` kernel.
- VOLK_GNSSSDR: Added `volk_gnsssdr-config-info` to the list of generated
  executables.

### Improvements in Flexibility:

- Added maximum number of dwells in the Tong algorithm.

### Improvements in Interoperability:

- Added six new Galileo satellites: FM7, FM10, FM11, FM12, FM13, FM14.
- The Hybrid_Observables and Hybrid_PVT implementations can now handle more
  types of GNSS signals.
- The RINEX printer can now print L2C and E5a observables and navigation files,
  including multiband configurations.
- Added RTCM 3.2 output to more receiver configurations.

### Improvements in Maintainability:

- The VOLK_GNSSSDR library can now be built with Python 3. Switched dependencies
  for VOLK_GNSSDR: from (old, python2.7-only) python-cheetah templates to
  Python3 friendly python-mako and python-six. So, Python-cheetah dependency has
  been dropped, and python-mako and python-six have been added.
- If suitable versions of gflags, glog, armadillo or googletest are not found in
  the system, they will be downloaded and built at compile time (versions 2.2.0,
  0.3.4, 7.600.2 and 1.8.0, respectively).
- Fixed more than 30 defects detected by Coverity Scan.
- Added CMake Python finder and module checker.
- Deleted files related to CPack.
- Fixes, updates and improvements in the documentation.
- Improvements in CMake scripts: General code cleaning and addition of comments.
  Improved user information in case of failure. Improved detection of
  dependencies in more processor architectures (e.g. aarch64).

### Improvements in Marketability:

- Reduced time from a commit to deployment (see virtualization mechanisms in
  Portability).

### Improvements in Portability:

- Now GNSS-SDR can be run in virtual environments through snap packages (see
  https://github.com/carlesfernandez/snapcraft-sandbox) and docker images (see
  https://github.com/carlesfernandez/docker-gnsssdr).
- Now GNSS-SDR is adapted to cross-compiling environments for embedded devices
  (see https://github.com/carlesfernandez/oe-gnss-sdr-manifest).
- BLAS and LAPACK libraries are no longer mandatory on ARM devices.

### Improvements in Scalability:

- Fixed bug in acquisition with rata rates higher than 16 Msps in 4ms code
  periods.

### Improvements in Testability:

- Major QA source code refactoring: they has been split into
  `src/tests/unit-tests` and `src/tests/system-tests` folders. They are
  optionally built with the `ENABLE_UNIT_TESTING=ON` (unit testing QA code),
  `ENABLE_UNIT_TESTING_EXTRA=ON` (unit tests that require extra files downloaded
  at configure time), `ENABLE_SYSTEM_TESTING=ON` (system tests, such as
  measurement of Time-To-First-Fix) and `ENABLE_SYSTEM_TESTING_EXTRA=ON` (extra
  system test requiring external tools, automatically downloaded and built at
  building time) configuration flags. The EXTRA options also download and build
  a custom software-defined signal generator and version 2.9 of GPSTk, if not
  already found on the system. Download and local link of version 2.9 can be
  forced by `ENABLE_OWN_GPSTK=ON` building configuration flag. Only
  `ENABLE_UNIT_TESTING` is set to ON by default.
- Unit tests added: `CPU_multicorrelator_test` and `GPU_multicorrelator_test`
  measure computer performance in multicorrelator setups.
- Unit tests added: `GpsL1CADllPllTracking` and `GpsL1CATelemetryDecoderTest`.
- System test added: `ttff_gps_l1` performs a set of cold / assisted runs of the
  software receiver and computes statistics about the obtained Time To First
  Fix.
- System test added: `obs_gps_l1_system_test` uses an external software-defined
  signal generator to produce raw digital GNSS signal from a RINEX navigation
  file and a position (static or dynamic), processes it with GNSS-SDR, and then
  compares the RINEX observation file produced by the software receiver to that
  produced by the signal generator.
- Software Development Kit provided for embedded devices (see
  https://gnss-sdr.org/docs/tutorials/cross-compiling/).

### Improvements in Usability:

- Now the block factory automatically detects Channel input data type, so it is
  no longer required to specify Channel.input_type in the configuration. An
  error raises if Acquisition and Tracking Blocks are not configured with the
  same input data type.
- Block names changed from L2_M to L2C.
- Documentation available at https://gnss-sdr.org/docs/
- Improved tools for compilation, execution and testing in embedded devices.

See the definitions of concepts and metrics at
https://gnss-sdr.org/design-forces/

&nbsp;

## [GNSS-SDR v0.0.8](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.8) - 2016-07-04

[![DOI](https://zenodo.org/badge/doi/10.5281/zenodo.57022.svg)](http://dx.doi.org/10.5281/zenodo.57022)

This is a maintenance and bug fix release with no relevant new features with
respect to v0.0.7. The main changes are:

- Fixed a bug that broke building when using latest VOLK release
- Updated PYBOMBS instructions
- Added Tests for FFT length
- Added Tests for CUDA-based tracking
- Added Tests for SIMD-based tracking
- Improved CUDA-based correlation.
- Updated documentation
- Fixed building in mips and powerpc architectures.
- `gr-gn3s` and `gr-dbfcttc` moved to its own repository.
- Improved package reproducibility
- VOLK_GNSSSDR: Fixed a bug in AVX2 puppet
- VOLK_GNSSSDR: can now be built using the C98 standard
- VOLK_GNSSSDR: Fixed a bug that broke building when linking to Boost in some
  configurations.
- VOLK_GNSSSDR: Added an option to trigger profiling at building time.
- VOLK_GNSSSDR: Fix the CMake-based check for posix_memalign.

&nbsp;

## [GNSS-SDR v0.0.7](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.7) - 2016-05-15

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.51521.svg)](https://doi.org/10.5281/zenodo.51521)

This release has several improvements, addition of new features and bug fixes:

- Improvements in receiver design: Internal block communication has been
  redesigned to accommodate the addition of new signals, and now upstream and
  downstream communication within blocks is implemented through the GNU Radio
  block’s asynchronous message passing system, leading to a more scalable, more
  robust and cleaner design.
- Improvements in receiver design: Correlators have been rewritten to take full
  advantage of VOLK and VOLK_GNSSSDR, and they are of general use for any
  tracking block. Their API now admit an arbitrary number of correlators, spaced
  in an arbitrary manner, in 16ic and 32fc versions.
- Improvements in receiver design: Block adapters are now all managed by smart
  pointers, ensuring better memory management.
- Improvements in processing speed: The VOLK_GNSSSDR library has been rewritten,
  following current VOLK standards and adding a number of new kernels. This
  approach addresses both efficiency and portability. Now the library provides
  the key kernels for GNSS signal processing in 16ic and 32fc versions,
  including SSE2, SSE3, SSE4.1, AVX, AV2 and NEON implementations. Please
  execute `volk_gnsssdr_profile` and `volk_profile` to use the fastest
  implementation for your host machine.
- New source block: `Two_Bit_Packed_File_Signal_Source`. This block takes 2 bit
  samples that have been packed into bytes or shorts as input and generates a
  byte for each sample.
- Fixes in SUPL assistance (supl.nokia.com removed).
- Improvements in acquisition: Added a non CFAR PCPS acquisition algorithm based
  on the estimation of the post correlation noise floor. If enabled as an option
  in the acquisition configuration, it allows setting more stable thresholds in
  the presence of non-gaussian front-end noise (which is the usual behavior of
  front-ends.)
- Fixes in acquisition: Fixed mismatch between the config files and the
  acquisition code in the specification of the IF. Fixed a bug in the length of
  the FFT of local codes.
- Improvements in tracking sensitivity: Added configuration option to customize
  the extension of the GPS L1 CA correlation length after bit synchronization
  (options are: [1,2,4,5,10,20] ms). Only available in the
  `GPS_L1_CA_DLL_PLL_C_Aid_Tracking` implementation.
- New tracking block introduced: `GPS_L1_CA_DLL_PLL_C_Aid_Tracking` is a GPS L1
  C/A carrier PLL and code DLL with optional carrier-aid feedback. It is
  available in both 32 bits `gr_complex` input samples and in 16 bits short int
  complex samples. The `gr_complex` version has also the capability to extend
  the coherent correlation period from 1 ms to 20 ms using telemetry symbol
  synchronization.
- Increased resolution in CN0 estimator internal variables.
- Fixed a bug in computation of GPS L1 C/A carrier phase observable.
- Fixed a bug in the internal state machine that was blocking the receiver after
  a few hours of usage. Now the receiver can work continually (tested for more
  than one week, no known limit).
- New tracking block introduced: `GPS_L1_CA_DLL_PLL_Tracking_GPU` is a GPS L1
  C/A carrier PLL and code DLL that uses the CUDA-compatible GPU to compute
  carrier wipe off and correlation operations, alleviating the CPU load.
- Obsolete/buggy blocks removed: `GPS_L1_CA_DLL_FLL_PLL_Tracking`,
  `GPS_L1_CA_DLL_PLL_Optim_Tracking`.
- Added a RTCM printer and TCP server in PVT blocks (still experimental). The
  receiver is now able to stream data in real time, serving RTCM 3.2 messages to
  multiple clients. For instance, it can act as a Ntrip Source feeding a Ntrip
  Server, or to be used as data input in RTKLIB, obtaining Precise Point
  Positioning fixes in real-time. The TCP port, Station ID, and rate of
  MT1019/MT1045 and MSM can be configured. `GPS_L1_CA_PVT` serves MT1019 (GPS
  Ephemeris) and MSM7 (MT1077, full GPS pseudoranges, phase ranges, phase range
  rates and CNR - high resolution) messages, while `GALILEO_E1_PVT` serves
  MT1045 (Galileo ephemeris) and MSM7 (MT1097, full Galileo pseudoranges, phase
  ranges, phase range rates and CNR - high resolution).
- Added a GeoJSON printer. Basic (least-squares) position fixes can be now also
  stored in this format, in addition to KML.
- Obsolete block removed: output filter.
- QA code migrated to the new asynchronous message passing system.
- Improvements in documentation: update of `README.md` file, addition of
  documentation for the VOLK_GNSSSDR library, updated links to new ICDs.
- Improvements in documentation: Satellite identification updated to current
  constellation status.
- Updated and cleaner console output. Now Galileo satellites have the ‘E’
  identifier in their PRN number.
- Several improvements in CMake scripts allow to build GNSS-SDR in Linux Debian
  (Jessie, Stretch and Sid), Ubuntu (from 12.04 to 16.04), including amd64,
  i386, armhf and arm64 architectures, and possibly in other GNU/Linux
  distributions, as well as in Mac OS X 10.9 to 10.11. It also works well with
  CMake 3.5 (some problems solved with VOLK_GNSSSDR as a sub-project).
- The software can link either against OpenSSL or against GnuTLS with openssl
  extensions, whatever it is available. This allows buildings in distributions
  such as Fedora or ArchLinux, while being compatible with binary distribution
  through Debian packages.
- Fixed a number of defects detected by Coverity Scan.
- Some fixes required by Debian licensing and packaging system.
- Added a CGRAN (https://www.cgran.org/) manifest
- Lots of code cleaning and fixes of typos and small bugs.

&nbsp;

## [GNSS-SDR v0.0.6](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.6) - 2015-09-02

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.30104.svg)](https://doi.org/10.5281/zenodo.30104)

This release has several improvements and bug fixes:

- Added initial support to multi-band, multi-source configurations (multiple
  signal sources and signal conditioners).
- Updated configuration files to new notation. Old and new configuration
  notations still compatible.
- Added skeleton for mixed (multi-frequency and multi-system) observables block.
- Faster local carrier update (25% of improvement).
- Added initial support to GPS L2C real time tracking and decoding of CNAV
  message with NSL STEREO v2, Fraunhofer’s Flexiband, and USRPx front-ends (the
  latter requiring external clock).
- Added initial support to select the frontend clock reference source in UHD
  signal source (i.e. internal or external clock reference).
- Added 2 bits complex file source for GNSS-SDR GSoC 2015 signal sampler
  designed by Ajith Peter.
- Added a new rtl_tcp signal source, remote access to RTL2832U-based dongles via
  TCP.
- Always build front-end-cal, a calibration tool for some DVB-T receivers based
  on the Realtek's RTL2832U chipset.
- Fixed bug in UTC time computation for GPS signals.
- Updated satellite identification for GPS and Galileo.
- Defined `cbyte` as a new input data type (`std::complex<signed char>`).
- Adding a new data_type_adapter, from interleaved short to
  `std::complex<short>`.
- Adding a filter for complex short streams.
- Adding a fir_filter for `std::complex<signed char>` (aka `cbyte`). It converts
  the data type to floats, filters, and converts back to cbyte.
- Added a resampler for `cbyte`s and `cshort`s.
- First working version of a GPS tracking block implementation using CUDA with
  multi-GPU device support.
- Updating RINEX obs header when leap second is available.
- Updating RINEX nav file when IONO and UTC data are available.
- Include Signal Strength Indicator in RINEX observable files.
- Tests fixed.
- Fixed more than 200 code defects detected by Coverity Scan.
- Updated documentation.
- Updated documentation and CMake scripts for the GN3S v2 driver (Linux-only)
- Armadillo version automatically downloaded and built if it is not present in
  the system is now 5.400.3.
- Updated old links from googlecode to new links at GitHub for Google Test,
  gflags, glog and gperftools.
- gfortran is no longer a required package, but it is used if available.
- Added an option to remove logging.
- Enabled cross-compilation for ARM devices.
- Lots of code cleaning.

&nbsp;

## [GNSS-SDR v0.0.5](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.5) - 2015-01-13

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.13920.svg)](https://doi.org/10.5281/zenodo.13920)

This release has several improvements and bug fixes:

- Now GNSS-SDR can be installed on the system with the usual
  `cmake ../ && make && sudo make install`.
- Added `volk_gnsssdr` library, a volk-like library implementing some specific
  kernels and ensuring portable executables. It comes with a
  `volk_gnsssdr_profile` executable, in the fashion of `volk_profile`. Volk and
  `volk_gnsssdr` are compatible and can be mixed together. This is expected to
  enable faster execution of the software receiver in upcoming versions.
- The former `rtlsdr_signal_source` has been replaced by a more general
  `osmosdr_signal_source` compatible with all those front-ends accessible by the
  OsmoSDR driver (bladeRF, hackRF, etc.) in addition to RTL-based dongles.
- Added manpages when binaries `gnss-sdr`, `volk_gnsssdr_profile` and
  `front-end-cal` are installed.
- Now GNSS-SDR can be built on i386, amd64, armhf, armel and arm64
  architectures.
- Now GNSS-SDR builds on Ubuntu 14.04 and 14.10, Debian jessie/sid and Mac OS X
  10.9 and 10.10.
- Improved detection of dependencies, specially when installed as .deb packages.
- Added a `check` target with some minimal tests.
- Added support for interleaved I/Q byte-size sample files.
- Minor bug fixes, updated documentation and code cleaning.

&nbsp;

## [GNSS-SDR v0.0.4](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.4) - 2014-09-08

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.11628.svg)](https://doi.org/10.5281/zenodo.11628)

This release has several improvements and bug fixes:

- Added hybrid processing GPS L1 C/A and Galileo E1B, providing position fixes
  make use of observables for both constellations.
- Added implementations of the QuickSync algorithm for GPS L1 C/A and Galileo E1
  acquisition.
- Added processing blocks for Galileo E5a: Acquisition, Tracking,
  Telemetry_Decoder (experimental)
- New configuration files allow to configure GPS and Galileo channels in the
  same receiver.
- Added tropospheric corrections to GPS and Galileo PVT solution.
- Improved precision obtained by changing some variables from float to double.
- New building options: `ENABLE_GN3S`, `ENABLE_RTLSDR`, `ENABLE_ARRAY`, and
  `ENABLE_OPENCL`.
- Improved documentation on how to enable optional drivers.
- Fixed bug in memory alignment that caused problems with high data rates.
- Added `ENABLE_GENERIC_ARCH`, an option to build the binary without detecting
  the SIMD instruction set present in the compiling machine, so it can be
  executed in other machines without those specific sets.
- Added `ENABLE_GPERFTOOLS`, which links the executable to tcmalloc and profiler
  if Gperftools is available on the system.
- Added carrier phase, Doppler shift and signal strength observables to the
  RINEX files. Static PPP solutions are available for GPS with RTKLIB via RINEX
  files.
- The executable now produces RINEX files version 3.02 of Galileo Observables,
  Navigation data, and mixed (GPS/Galileo) observables and nav data. RINEX 3.02
  is the default version of RINEX files.
- Armadillo version updated to 4.400.2
- Armadillo now uses OpenBLAS instead of BLAS if the former is available on the
  system.
- Some raw pointers have been changed to smart pointers.
- Minor bug fixes and code cleaning.

&nbsp;

## [GNSS-SDR v0.0.3](https://github.com/gnss-sdr/gnss-sdr/releases/tag/v0.0.3) - 2014-06-30

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.10708.svg)](https://doi.org/10.5281/zenodo.10708)

This release has several improvements and bug fixes, completing the transition
from Subversion to Git. The main changes are:

- Created some missing directories lost in the SVN to Git transition.
- New C++11-ized block factory, flow graph and tests, resulting in better memory
  management and fewer segmentation faults. Several raw pointers converted to
  smart pointers.
- Reorganization of assistance data input and output.
- Fixed memory leak when talking to SUPL servers.
- Improved retrieval of assistance data.
- Fixing an error in a constant value related to Galileo.
- Inform users if the temporal folder is not /tmp.
- Fixes and additions to the documentation.
- README in markdown language so it looks better in Git repositories.
- Fixed a bug that prevented the update of all shared map structures (ephemeris,
  iono parameters, etc…).
- The configuration script now throws error if GCC is older than 4.7 or Boost is
  older than 1.45
- Improved detection / downloading & building if missing of Gflags and Glog.
- Improved detection / downloading & building if missing of Armadillo and
  related dependencies.
- Fixes many warnings that appeared when using CMake 3.0.
- Improved detection of GTEST_DIR variable.
- Include header files in libraries so IDEs such as Xcode can display them.

Enjoy it!
