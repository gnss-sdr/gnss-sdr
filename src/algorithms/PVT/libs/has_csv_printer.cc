/*!
 * \file has_csv_printer.cc
 * \brief Implementation of a class that prints the Galileo HAS corrections in
 * CSV files.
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

#include "has_csv_printer.h"
#include "Galileo_CNAV.h"
#include "galileo_has_data.h"
#include "gnss_sdr_filesystem.h"
#include <boost/date_time/posix_time/posix_time.hpp>
#include <algorithm>  // for std::find
#include <cstddef>    // for size_t
#include <cstdint>    // for int16_t, int64_t, uint8_t
#include <ctime>      // for tm
#include <exception>  // for std::exception
#include <iomanip>    // for std::setfill, std::setprecision, std::setw
#include <ios>        // for std::fixed
#include <iostream>   // for std::cout
#include <locale>     // for std::locale
#include <sstream>    // for std::ostringstream
#include <string>     // for std::string, std::to_string
#include <vector>     // for std::vector

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif


namespace
{
// Weeks between the GPS and the Galileo System Time epochs. The files carry GPS
// week numbers.
constexpr int GPS_GST_WEEK_OFFSET = 1024;

// Values of the status column of the clock corrections file
constexpr int CLOCK_STATUS_OK = 0;
constexpr int CLOCK_STATUS_UNAVAILABLE = 1;
constexpr int CLOCK_STATUS_DO_NOT_USE = 2;

// Decimal places that represent the resolution of each correction exactly
constexpr int RADIAL_DECIMALS = 4;          // 0.0025 m
constexpr int IN_CROSS_TRACK_DECIMALS = 3;  // 0.008 m
constexpr int CLOCK_DECIMALS = 4;           // 0.0025 m
constexpr int BIAS_DECIMALS = 2;            // 0.02 m and 0.01 cycles

// First columns of the rows. The code and phase biases do not refer to an issue
// of broadcast navigation data, so their files have no gnssIOD column.
const std::string ORBIT_CLOCK_HEADER("ToW,WN,ToH,IOD,maskID,gnssIOD,validity,gnssID,PRN");
const std::string BIAS_HEADER("ToW,WN,ToH,IOD,maskID,validity,gnssID,PRN");


std::string to_fixed(double value, int decimals)
{
    std::ostringstream ss;
    ss.imbue(std::locale::classic());
    ss << std::fixed << std::setprecision(decimals) << value;
    return ss.str();
}


std::string scaled(int16_t raw, float scale_factor, int decimals)
{
    return to_fixed(static_cast<double>(raw) * static_cast<double>(scale_factor), decimals);
}


// Local time as YYMMDD_HHMMSS
std::string time_tag()
{
    const boost::posix_time::ptime pt = boost::posix_time::second_clock::local_time();
    const tm timeinfo = boost::posix_time::to_tm(pt);
    std::ostringstream ss;
    ss.imbue(std::locale::classic());
    ss << std::setfill('0')
       << std::setw(2) << timeinfo.tm_year % 100
       << std::setw(2) << timeinfo.tm_mon + 1
       << std::setw(2) << timeinfo.tm_mday
       << '_'
       << std::setw(2) << timeinfo.tm_hour
       << std::setw(2) << timeinfo.tm_min
       << std::setw(2) << timeinfo.tm_sec;
    return ss.str();
}


std::string prepare_base_path(const std::string& base_path)
{
    std::string path = base_path.empty() ? std::string(".") : base_path;
    errorlib::error_code ec;
    if (!fs::exists(fs::path(path), ec))
        {
            if (!fs::create_directories(fs::path(path), ec))
                {
                    LOG(WARNING) << "Could not create the " << path << " folder for the HAS CSV files.";
                    path = fs::current_path().string();
                }
        }
    if (path != ".")
        {
            std::cout << "HAS CSV files will be stored at " << path << '\n';
        }
    return path + fs::path::preferred_separator;
}


// Index of the first satellite of system nsys in the vectors of Nsat elements
size_t first_satellite_index(const Galileo_HAS_data& has_data, uint8_t nsys)
{
    size_t index = 0;
    for (uint8_t sys = 0; sys < nsys; sys++)
        {
            index += has_data.get_PRNs_in_mask(sys).size();
        }
    return index;
}


int gnss_iod_at(const Galileo_HAS_data& has_data, size_t sat)
{
    return sat < has_data.gnss_iod.size() ? static_cast<int>(has_data.gnss_iod[sat]) : -1;
}


// Indexes in the Signal Mask (0 for its most significant bit) of the signals of system nsys
std::vector<int> signal_indexes_in_mask(const Galileo_HAS_data& has_data, uint8_t nsys)
{
    std::vector<int> signals;
    if (nsys < has_data.signal_mask.size())
        {
            for (int k = 0; k < HAS_MSG_NUMBER_SIGNAL_MASKS; k++)
                {
                    if ((has_data.signal_mask[nsys] >> (HAS_MSG_NUMBER_SIGNAL_MASKS - 1 - k)) & 1U)
                        {
                            signals.push_back(k);
                        }
                }
        }
    return signals;
}


// True if the bias of signal c of satellite s of system nsys is transmitted
bool is_cell_in_mask(const Galileo_HAS_data& has_data, uint8_t nsys, size_t s, size_t c)
{
    if (nsys >= has_data.cell_mask_availability_flag.size() || !has_data.cell_mask_availability_flag[nsys])
        {
            return true;
        }
    return nsys < has_data.cell_mask.size() &&
           s < has_data.cell_mask[nsys].size() &&
           c < has_data.cell_mask[nsys][s].size() &&
           has_data.cell_mask[nsys][s][c];
}


int clock_status(int16_t delta_clock_correction)
{
    if (delta_clock_correction == HAS_MSG_DELTA_CLOCK_UNAVAILABLE_RAW)
        {
            return CLOCK_STATUS_UNAVAILABLE;
        }
    if (delta_clock_correction == HAS_MSG_DELTA_CLOCK_DO_NOT_USE_RAW)
        {
            return CLOCK_STATUS_DO_NOT_USE;
        }
    return CLOCK_STATUS_OK;
}


// multiplier,delta_clock_c0,status columns. The correction is written as 0 if it is not valid.
std::string clock_columns(uint8_t multiplier, int16_t delta_clock_correction)
{
    const int status = clock_status(delta_clock_correction);
    const int16_t value = (status == CLOCK_STATUS_OK) ? delta_clock_correction : int16_t{0};
    return std::to_string(multiplier) + ',' +
           scaled(value, HAS_MSG_DELTA_CLOCK_SCALE_FACTOR, CLOCK_DECIMALS) + ',' +
           std::to_string(status);
}


// <bias>,av_flag columns. The bias is written as 0 if it is not available.
std::string bias_columns(int16_t bias, int16_t unavailable_raw, float scale_factor)
{
    const bool available = (bias != unavailable_raw);
    return scaled(available ? bias : int16_t{0}, scale_factor, BIAS_DECIMALS) + ',' + (available ? "1" : "0");
}


std::string orbit_value(int16_t raw, int16_t unavailable_raw, float scale_factor, int decimals)
{
    return (raw == unavailable_raw) ? std::string("nan") : scaled(raw, scale_factor, decimals);
}


// ToW,WN,ToH,IOD,maskID columns
std::string message_columns(const Galileo_HAS_data& has_data)
{
    const int64_t tow = (has_data.tow < GALILEO_HAS_SECONDS_PER_WEEK) ? static_cast<int64_t>(has_data.tow) : -1;
    const int64_t week = (has_data.week != GALILEO_HAS_INVALID_WEEK) ? static_cast<int64_t>(has_data.week) + GPS_GST_WEEK_OFFSET : -1;

    return std::to_string(tow) + ',' +
           std::to_string(week) + ',' +
           std::to_string(has_data.header.toh) + ',' +
           std::to_string(has_data.header.iod_set_id) + ',' +
           std::to_string(has_data.header.mask_id);
}


// validity,gnssID,PRN columns
std::string satellite_columns(const Galileo_HAS_data& has_data, uint8_t validity_index, uint8_t gnss_id, int prn)
{
    const uint16_t validity_s = has_data.get_validity_interval_s(validity_index);
    const int validity = (validity_s > 0) ? static_cast<int>(validity_s) : -1;  // -1 for the reserved index

    return std::to_string(validity) + ',' +
           std::to_string(gnss_id) + ',' +
           std::to_string(prn);
}


// ToW,WN,ToH,IOD,maskID,gnssIOD,validity,gnssID,PRN columns of the orbit and
// clock corrections files
std::string row_prefix(const Galileo_HAS_data& has_data, uint8_t validity_index, uint8_t gnss_id, int prn, int gnss_iod)
{
    return message_columns(has_data) + ',' +
           std::to_string(gnss_iod) + ',' +
           satellite_columns(has_data, validity_index, gnss_id, prn);
}


// ToW,WN,ToH,IOD,maskID,validity,gnssID,PRN columns of the code and phase
// biases files
std::string bias_row_prefix(const Galileo_HAS_data& has_data, uint8_t validity_index, uint8_t gnss_id, int prn)
{
    return message_columns(has_data) + ',' +
           satellite_columns(has_data, validity_index, gnss_id, prn);
}
}  // namespace


Has_Csv_Printer::Has_Csv_Printer(const std::string& base_path,
    const std::string& filename,
    bool time_tag_name)
{
    std::string base_name = prepare_base_path(base_path) + filename;
    if (time_tag_name)
        {
            base_name += "_" + time_tag();
        }
    open_file(d_orbit_file, base_name + "_has_orb.csv", ORBIT_CLOCK_HEADER + ",delta_radial,delta_in_track,delta_cross_track");
    open_file(d_clock_file, base_name + "_has_clk.csv", ORBIT_CLOCK_HEADER + ",multiplier,delta_clock_c0,status");
    open_file(d_code_bias_file, base_name + "_has_cb.csv", BIAS_HEADER + ",signal,code_bias,av_flag");
    open_file(d_phase_bias_file, base_name + "_has_cp.csv", BIAS_HEADER + ",signal,phase_bias,av_flag,phase_discontinuity_ind");
}


Has_Csv_Printer::~Has_Csv_Printer() noexcept
{
    DLOG(INFO) << "HAS CSV printer destructor called.";
    close_file(d_orbit_file);
    close_file(d_clock_file);
    close_file(d_code_bias_file);
    close_file(d_phase_bias_file);
}


std::string Has_Csv_Printer::get_orbit_filename() const
{
    return d_orbit_file.name;
}


std::string Has_Csv_Printer::get_clock_filename() const
{
    return d_clock_file.name;
}


std::string Has_Csv_Printer::get_code_bias_filename() const
{
    return d_code_bias_file.name;
}


std::string Has_Csv_Printer::get_phase_bias_filename() const
{
    return d_phase_bias_file.name;
}


void Has_Csv_Printer::open_file(Csv_File& file, const std::string& name, const std::string& header)
{
    file.name = name;
    file.stream.open(name, std::ios::out | std::ios::trunc);
    if (file.stream.is_open())
        {
            file.stream.imbue(std::locale::classic());
            file.stream << header << '\n';
        }
    else
        {
            LOG(WARNING) << "Could not open the HAS CSV file " << name;
        }
}


void Has_Csv_Printer::close_file(Csv_File& file)
{
    try
        {
            if (!file.stream.is_open())
                {
                    return;  // never opened, so there is nothing to close or remove
                }
            file.stream.close();
            if (!file.data_printed)
                {
                    errorlib::error_code ec;
                    if (!fs::remove(fs::path(file.name), ec))
                        {
                            LOG(INFO) << "Error deleting the empty HAS CSV file " << file.name;
                        }
                }
        }
    catch (const std::exception& e)
        {
            LOG(INFO) << "Exception closing the HAS CSV file " << file.name << ": " << e.what();
        }
    catch (...)
        {
            LOG(INFO) << "Unknown exception closing the HAS CSV file " << file.name;
        }
}


bool Has_Csv_Printer::print_orbit_corrections(const Galileo_HAS_data& has_data)
{
    bool printed = false;
    size_t sat = 0;
    for (uint8_t sys = 0; sys < has_data.Nsys && sys < has_data.gnss_id_mask.size(); sys++)
        {
            for (const int prn : has_data.get_PRNs_in_mask(sys))
                {
                    if (sat >= has_data.delta_radial.size() ||
                        sat >= has_data.delta_in_track.size() ||
                        sat >= has_data.delta_cross_track.size())
                        {
                            return printed;
                        }
                    d_orbit_file.stream << row_prefix(has_data, has_data.validity_interval_index_orbit_corrections, has_data.gnss_id_mask[sys], prn, gnss_iod_at(has_data, sat)) << ','
                                        << orbit_value(has_data.delta_radial[sat], HAS_MSG_DELTA_RADIAL_UNAVAILABLE_RAW, HAS_MSG_DELTA_RADIAL_SCALE_FACTOR, RADIAL_DECIMALS) << ','
                                        << orbit_value(has_data.delta_in_track[sat], HAS_MSG_DELTA_IN_TRACK_UNAVAILABLE_RAW, HAS_MSG_DELTA_IN_TRACK_SCALE_FACTOR, IN_CROSS_TRACK_DECIMALS) << ','
                                        << orbit_value(has_data.delta_cross_track[sat], HAS_MSG_DELTA_CROSS_TRACK_UNAVAILABLE_RAW, HAS_MSG_DELTA_CROSS_TRACK_SCALE_FACTOR, IN_CROSS_TRACK_DECIMALS) << '\n';
                    printed = true;
                    sat++;
                }
        }
    return printed;
}


bool Has_Csv_Printer::print_clock_fullset_corrections(const Galileo_HAS_data& has_data)
{
    bool printed = false;
    size_t sat = 0;
    for (uint8_t sys = 0; sys < has_data.Nsys && sys < has_data.gnss_id_mask.size() && sys < has_data.delta_clock_multiplier.size(); sys++)
        {
            for (const int prn : has_data.get_PRNs_in_mask(sys))
                {
                    if (sat >= has_data.delta_clock_correction.size())
                        {
                            return printed;
                        }
                    d_clock_file.stream << row_prefix(has_data, has_data.validity_interval_index_clock_fullset_corrections, has_data.gnss_id_mask[sys], prn, gnss_iod_at(has_data, sat)) << ','
                                        << clock_columns(has_data.delta_clock_multiplier[sys], has_data.delta_clock_correction[sat]) << '\n';
                    printed = true;
                    sat++;
                }
        }
    return printed;
}


bool Has_Csv_Printer::print_clock_subset_corrections(const Galileo_HAS_data& has_data)
{
    bool printed = false;
    for (uint8_t sub = 0; sub < has_data.Nsys_sub; sub++)
        {
            if (sub >= has_data.gnss_id_clock_subset.size() ||
                sub >= has_data.delta_clock_multiplier_clock_subset.size() ||
                sub >= has_data.satellite_submask.size() ||
                sub >= has_data.delta_clock_correction_clock_subset.size())
                {
                    return printed;
                }
            const uint8_t gnss_id = has_data.gnss_id_clock_subset[sub];
            const auto it = std::find(has_data.gnss_id_mask.begin(), has_data.gnss_id_mask.end(), gnss_id);
            if (it == has_data.gnss_id_mask.end())
                {
                    continue;
                }
            const auto sys = static_cast<uint8_t>(it - has_data.gnss_id_mask.begin());
            const size_t first_sat = first_satellite_index(has_data, sys);
            const std::vector<int> prns = has_data.get_PRNs_in_mask(sys);
            const std::vector<int16_t>& corrections = has_data.delta_clock_correction_clock_subset[sub];
            const size_t nsat = prns.size();
            size_t n = 0;
            for (size_t k = 0; k < nsat && n < corrections.size(); k++)
                {
                    // The Satellite Subset Mask has a bit for each satellite in the Satellite Mask, the first one in its most significant bit
                    if (((has_data.satellite_submask[sub] >> (nsat - 1 - k)) & 1U) == 0)
                        {
                            continue;
                        }
                    d_clock_file.stream << row_prefix(has_data, has_data.validity_interval_index_clock_subset_corrections, gnss_id, prns[k], gnss_iod_at(has_data, first_sat + k)) << ','
                                        << clock_columns(has_data.delta_clock_multiplier_clock_subset[sub], corrections[n]) << '\n';
                    printed = true;
                    n++;
                }
        }
    return printed;
}


bool Has_Csv_Printer::print_code_biases(const Galileo_HAS_data& has_data)
{
    bool printed = false;
    size_t sat = 0;
    for (uint8_t sys = 0; sys < has_data.Nsys && sys < has_data.gnss_id_mask.size(); sys++)
        {
            const std::vector<int> signals = signal_indexes_in_mask(has_data, sys);
            const std::vector<int> prns = has_data.get_PRNs_in_mask(sys);
            for (size_t s = 0; s < prns.size(); s++, sat++)
                {
                    if (sat >= has_data.code_bias.size())
                        {
                            return printed;
                        }
                    const std::string prefix = bias_row_prefix(has_data, has_data.validity_interval_index_code_bias_corrections, has_data.gnss_id_mask[sys], prns[s]);
                    for (size_t c = 0; c < signals.size() && c < has_data.code_bias[sat].size(); c++)
                        {
                            if (!is_cell_in_mask(has_data, sys, s, c))
                                {
                                    continue;  // biases excluded by the Cell Mask are not written
                                }
                            d_code_bias_file.stream << prefix << ',' << signals[c] << ','
                                                    << bias_columns(has_data.code_bias[sat][c], HAS_MSG_CODE_BIAS_UNAVAILABLE_RAW, HAS_MSG_CODE_BIAS_SCALE_FACTOR) << '\n';
                            printed = true;
                        }
                }
        }
    return printed;
}


bool Has_Csv_Printer::print_phase_biases(const Galileo_HAS_data& has_data)
{
    bool printed = false;
    size_t sat = 0;
    for (uint8_t sys = 0; sys < has_data.Nsys && sys < has_data.gnss_id_mask.size(); sys++)
        {
            const std::vector<int> signals = signal_indexes_in_mask(has_data, sys);
            const std::vector<int> prns = has_data.get_PRNs_in_mask(sys);
            for (size_t s = 0; s < prns.size(); s++, sat++)
                {
                    if (sat >= has_data.phase_bias.size() || sat >= has_data.phase_discontinuity_indicator.size())
                        {
                            return printed;
                        }
                    const std::string prefix = bias_row_prefix(has_data, has_data.validity_interval_index_phase_bias_corrections, has_data.gnss_id_mask[sys], prns[s]);
                    for (size_t p = 0; p < signals.size() && p < has_data.phase_bias[sat].size() && p < has_data.phase_discontinuity_indicator[sat].size(); p++)
                        {
                            if (!is_cell_in_mask(has_data, sys, s, p))
                                {
                                    continue;  // biases excluded by the Cell Mask are not written
                                }
                            d_phase_bias_file.stream << prefix << ',' << signals[p] << ','
                                                     << bias_columns(has_data.phase_bias[sat][p], HAS_MSG_PHASE_BIAS_UNAVAILABLE_RAW, HAS_MSG_PHASE_BIAS_SCALE_FACTOR) << ','
                                                     << static_cast<int>(has_data.phase_discontinuity_indicator[sat][p]) << '\n';
                            printed = true;
                        }
                }
        }
    return printed;
}


bool Has_Csv_Printer::print_message(const Galileo_HAS_data* const has_data)
{
    if (has_data == nullptr)
        {
            return false;
        }

    std::lock_guard<std::mutex> guard(d_mutex);

    // Clock full-set rows go before the clock subset ones
    std::vector<Csv_File*> written_files;
    if (has_data->header.orbit_correction_flag && d_orbit_file.stream.is_open() && print_orbit_corrections(*has_data))
        {
            written_files.push_back(&d_orbit_file);
        }
    bool clock_printed = false;
    if (has_data->header.clock_fullset_flag && d_clock_file.stream.is_open())
        {
            clock_printed = print_clock_fullset_corrections(*has_data);
        }
    if (has_data->header.clock_subset_flag && d_clock_file.stream.is_open())
        {
            clock_printed = print_clock_subset_corrections(*has_data) || clock_printed;
        }
    if (clock_printed)
        {
            written_files.push_back(&d_clock_file);
        }
    if (has_data->header.code_bias_flag && d_code_bias_file.stream.is_open() && print_code_biases(*has_data))
        {
            written_files.push_back(&d_code_bias_file);
        }
    if (has_data->header.phase_bias_flag && d_phase_bias_file.stream.is_open() && print_phase_biases(*has_data))
        {
            written_files.push_back(&d_phase_bias_file);
        }

    bool message_printed = !written_files.empty();
    for (Csv_File* file : written_files)
        {
            file->stream.flush();
            file->data_printed = true;
            message_printed = message_printed && file->stream.good();
        }
    return message_printed;
}
