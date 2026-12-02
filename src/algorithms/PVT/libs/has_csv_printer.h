/*!
 * \file has_csv_printer.h
 * \brief Interface of a class that prints the Galileo HAS corrections in CSV
 * files.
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

#ifndef GNSS_SDR_HAS_CSV_PRINTER_H
#define GNSS_SDR_HAS_CSV_PRINTER_H

#include <fstream>  // for std::ofstream
#include <mutex>    // for std::mutex
#include <string>   // for std::string

/** \addtogroup PVT
 * \{ */
/** \addtogroup PVT_libs
 * \{ */

class Galileo_HAS_data;

/*!
 * \brief Prints the corrections of Galileo HAS Message Type 1 in four CSV
 * files, with the columns of the ones written by the Galileo HAS Parser
 * (GHASP, https://github.com/borioda/HAS-decoding) plus a maskID column, and
 * except for the gnssIOD column of the biases files (see below), so that the
 * tools reading the columns of GHASP files by their name can read these ones:
 *
 * - <base>_has_orb.csv: orbit corrections, one row per satellite.
 * - <base>_has_clk.csv: clock full-set and subset corrections, one row per
 *   satellite.
 * - <base>_has_cb.csv: code biases, one row per satellite and signal.
 * - <base>_has_cp.csv: phase biases, one row per satellite and signal.
 *
 * The rows of the orbit and clock corrections files start with the columns
 * ToW,WN,ToH,IOD,maskID,gnssIOD,validity,gnssID,PRN:
 * - ToW: time of week [s] at which the message was received.
 * - WN: GPS week number (the Galileo week plus 1024).
 * - ToH: Time of Hour [s] of the MT1 header.
 * - IOD: IOD Set ID of the MT1 header.
 * - maskID: Mask ID of the MT1 header. GHASP files do not have this column.
 * - gnssIOD: Reference IOD of the satellite (IODnav for Galileo, IODE for GPS).
 * - validity: validity interval [s] of the corrections block.
 * - gnssID: GNSS ID (0: GPS, 2: Galileo).
 * - PRN: satellite PRN.
 * Unknown values are written as -1.
 *
 * The rows of the code and phase biases files start with the same columns
 * but gnssIOD, that is, ToW,WN,ToH,IOD,maskID,validity,gnssID,PRN. The biases
 * do not refer to an issue of broadcast navigation data: the Code Biases and
 * Phase Biases blocks carry no Reference IOD, and the code biases replace the
 * broadcast group delays (HAS SIS ICD 1.0 Section 7.4). GHASP writes there
 * the Reference IOD of the last decoded orbit corrections.
 *
 * Then, the orbit corrections file adds delta_radial,delta_in_track,
 * delta_cross_track [m], written as nan when not available. The clock
 * corrections file adds multiplier,delta_clock_c0,status, where delta_clock_c0
 * [m] is not multiplied by the Delta Clock Multiplier, and status is 0 if the
 * correction is valid, 1 if it is not available, and 2 if the satellite shall
 * not be used (delta_clock_c0 is 0 in the last two cases). The code biases
 * file adds signal,code_bias,av_flag, and the phase biases file adds
 * signal,phase_bias,av_flag,phase_discontinuity_ind, where signal is the index
 * of the signal in the Signal Mask (HAS SIS ICD 1.0 Table 20), code biases are
 * in [m], phase biases are in [cycles], and av_flag is 0 when the bias is not
 * available (the bias is then written as 0). Biases of the signals excluded by
 * the Cell Mask are not written.
 *
 * Files with no corrections are removed when the printer is destroyed.
 */
class Has_Csv_Printer
{
public:
    /*!
     * \brief Opens the four CSV files in base_path, named
     * <filename>[_<YYMMDD_HHMMSS>]_has_<type>.csv, with the time tag
     * included if time_tag_name is true.
     */
    explicit Has_Csv_Printer(const std::string& base_path = std::string("."),
        const std::string& filename = std::string("HAS_Messages"),
        bool time_tag_name = true);

    ~Has_Csv_Printer() noexcept;

    Has_Csv_Printer(const Has_Csv_Printer&) = delete;
    Has_Csv_Printer& operator=(const Has_Csv_Printer&) = delete;
    Has_Csv_Printer(Has_Csv_Printer&&) = delete;
    Has_Csv_Printer& operator=(Has_Csv_Printer&&) = delete;

    /*!
     * \brief Writes the corrections of a HAS message in the CSV files.
     * Returns true if the message was written.
     */
    bool print_message(const Galileo_HAS_data* const has_data);

    std::string get_orbit_filename() const;       //!< Path of the orbit corrections file
    std::string get_clock_filename() const;       //!< Path of the clock corrections file
    std::string get_code_bias_filename() const;   //!< Path of the code biases file
    std::string get_phase_bias_filename() const;  //!< Path of the phase biases file

private:
    struct Csv_File
    {
        std::ofstream stream;
        std::string name;
        bool data_printed{false};
    };

    static void open_file(Csv_File& file, const std::string& name, const std::string& header);
    static void close_file(Csv_File& file);

    // Each one writes the rows of a corrections block, returning true if any
    bool print_orbit_corrections(const Galileo_HAS_data& has_data);
    bool print_clock_fullset_corrections(const Galileo_HAS_data& has_data);
    bool print_clock_subset_corrections(const Galileo_HAS_data& has_data);
    bool print_code_biases(const Galileo_HAS_data& has_data);
    bool print_phase_biases(const Galileo_HAS_data& has_data);

    std::mutex d_mutex;
    Csv_File d_orbit_file;
    Csv_File d_clock_file;
    Csv_File d_code_bias_file;
    Csv_File d_phase_bias_file;
};

/** \} */
/** \} */
#endif  // GNSS_SDR_HAS_CSV_PRINTER_H
