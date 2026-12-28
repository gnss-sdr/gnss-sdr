/*!
 * \file nmea_printer.cc
 * \brief Implementation of a NMEA 2.1 printer for GNSS-SDR
 * This class provides a implementation of a subset of the NMEA-0183 standard for interfacing
 * marine electronic devices as defined by the National Marine Electronics Association (NMEA).
 * See https://www.nmea.org/ for the NMEA 183 standard
 *
 * \author Javier Arribas, 2012. jarribas(at)cttc.es
 *
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * Copyright (C) 2010-2020  (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */

#include "nmea_printer.h"
#include "gnss_sdr_filesystem.h"
#include "qzss.h"
#include "rtklib_conversions.h"
#include "rtklib_ephemeris.h"
#include "rtklib_rtkcmn.h"
#include "rtklib_solution.h"
#include "rtklib_solver.h"
#include "serial_port.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <iostream>  // for cout, cerr
#include <limits>
#include <unistd.h>  // for close, write
#include <utility>

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/log.h>
#endif


namespace
{
int gsv_satellite_number(const Gnss_Synchro& channel)
{
    const int prn = static_cast<int>(channel.PRN);
    switch (channel.System)
        {
        case 'G':
            return satno(SYS_GPS, prn);
        case 'R':
            return satno(SYS_GLO, prn);
        case 'E':
            return satno(SYS_GAL, prn);
        case 'C':
            return satno(SYS_BDS, prn);
        case 'J':
            return satno(SYS_QZS, static_cast<int>(qzss_l1cb_prn_to_nominal_prn(channel.PRN)));
        case 'S':
            return satno(SYS_SBS, prn);
        default:
            return 0;
        }
}


// Fill in missing directions at the fix epoch. Health and elevation masks
// restrict the position solution, but do not change which satellites are in view.
void predict_gsv_angles(const Rtklib_Solver& solver, std::vector<ssat_t>& satellites)
{
    const auto& sol = solver.pvt_sol;
    const double radius = norm_rtk(sol.rr, 3);
    if (sol.type != 0 || sol.time.time == 0 || !std::isfinite(sol.time.sec) || !std::isfinite(radius) || radius == 0.0)
        {
            return;
        }
    int week;
    time2gpst(sol.time, &week);
    std::array<double, 3> pos{{}};
    ecef2pos(sol.rr, pos.data());

    // Prefer the directions from the solver, then the closest fresh
    // ephemeris, then an almanac. Keep below-horizon results as well so
    // that an older orbit cannot put the same satellite back in view.
    std::array<double, MAXSAT> best_age{{}};
    for (int i = 0; i < MAXSAT; i++)
        {
            const auto& sat = satellites[i];
            if (!sat.vs && ((sat.azel[0] == 0.0 && sat.azel[1] == 0.0) ||
                               !std::isfinite(sat.azel[0]) || !std::isfinite(sat.azel[1])))
                {
                    best_age[i] = std::numeric_limits<double>::infinity();
                }
        }

    const auto set_angles = [&](int sat, double age, const std::array<double, 3>& position) {
        std::array<double, 3> direction{{}};
        const double range = geodist(position.data(), sol.rr, direction.data());
        if (std::isfinite(range) && range > 0.0)
            {
                satazel(pos.data(), direction.data(), satellites[sat - 1].azel);
                best_age[sat - 1] = age;
            }
    };
    const auto add_ephemeris = [&](const eph_t& eph, int system, double max_age) {
        const double age = std::abs(timediff(sol.time, eph.toe));
        if (satsys(eph.sat, nullptr) != system || !std::isfinite(age) || age > max_age || age >= best_age[eph.sat - 1] ||
            !std::isfinite(eph.A) || eph.A <= 0.0 || !std::isfinite(eph.e) || eph.e < 0.0 || eph.e >= 1.0)
            {
                return;
            }
        std::array<double, 3> position{{}};
        double clock_bias;
        double variance;
        eph2pos(sol.time, &eph, position.data(), &clock_bias, &variance);
        set_angles(eph.sat, age, position);
    };
    const auto add_gps_ephemeris = [&](const eph_t& eph) {
        const bool qzss = satsys(eph.sat, nullptr) == SYS_QZS;
        add_ephemeris(eph, qzss ? SYS_QZS : SYS_GPS, qzss ? MAXDTOE_QZS : MAXDTOE);
    };
    for (const auto& entry : solver.gps_ephemeris_map)
        {
            add_gps_ephemeris(eph_to_rtklib(entry.second, week));
        }
    // A new issue may be unusable while the preceding one is still fresh.
    for (const auto& entry : solver.gps_previous_ephemeris_map)
        {
            add_gps_ephemeris(eph_to_rtklib(entry.second, week));
        }
    for (const auto& entry : solver.gps_cnav_ephemeris_map)
        {
            add_gps_ephemeris(eph_to_rtklib(entry.second));
        }
    for (const auto& entry : solver.gps_cnav2_ephemeris_map)
        {
            add_ephemeris(eph_to_rtklib(entry.second), SYS_GPS, MAXDTOE);
        }
    const auto& galileo = solver.galileo_ephemeris_store;
    for (const auto* orbits : {&galileo.inav(), &galileo.fnav(), &solver.galileo_ephemeris_map, &galileo.previous_inav()})
        {
            for (const auto& entry : *orbits)
                {
                    add_ephemeris(eph_to_rtklib(entry.second), SYS_GAL, MAXDTOE_GAL);
                }
        }
    // Reduced CED is a short-lived fallback for a missing full orbit.
    int gst_week;
    const double gst_tow = time2gst(sol.time, &gst_week);
    for (const auto& entry : solver.galileo_reduced_ced_map)
        {
            const auto& ced = entry.second;
            const int sat = satno(SYS_GAL, static_cast<int>(ced.PRN));
            if (sat > 0 && std::isinf(best_age[sat - 1]) && gst_week >= 0 && gst_tow >= 0.0 && gst_tow < 604800.0 &&
                ced.is_valid_at(static_cast<uint32_t>(gst_week), static_cast<uint32_t>(gst_tow)))
                {
                    add_ephemeris(eph_to_rtklib(ced.compute_eph()), SYS_GAL, Galileo_Reduced_CED::CED_VALIDITY_SECONDS);
                }
        }
    for (const auto& entry : solver.beidou_dnav_ephemeris_map)
        {
            add_ephemeris(eph_to_rtklib(entry.second), SYS_BDS, MAXDTOE_BDS);
        }
    for (const auto* orbits : {&solver.beidou_cnav1_ephemeris_map, &solver.beidou_cnav2_ephemeris_map})
        {
            for (const auto& entry : *orbits)
                {
                    // The B-CNAV orbit model supports IGSO and MEO satellites.
                    if (entry.second.sat_type == 2 || entry.second.sat_type == 3)
                        {
                            add_ephemeris(eph_to_rtklib(entry.second), SYS_BDS, MAXDTOE_BDS);
                        }
                }
        }
    for (const auto& entry : solver.glonass_gnav_ephemeris_map)
        {
            if (entry.second.d_N_T < 1.0 || entry.second.d_N_T > 1461.0 || entry.second.d_yr < 1996.0)
                {
                    continue;
                }
            const auto eph = eph_to_rtklib(entry.second, solver.glonass_gnav_utc_model);
            const double age = std::abs(timediff(sol.time, eph.toe));
            if (eph.sat > 0 && age <= MAXDTOE_GLO && age < best_age[eph.sat - 1])
                {
                    std::array<double, 3> position{{}};
                    double clock_bias;
                    double variance;
                    geph2pos(sol.time, &eph, position.data(), &clock_bias, &variance);
                    set_angles(eph.sat, age, position);
                }
        }

    // The SBAS correction stream can describe a GEO not used for ranging.
    for (const auto& eph : solver.sbas_ephemerides())
        {
            if (eph.sat == 0 || satsys(eph.sat, nullptr) != SYS_SBS)
                {
                    continue;
                }
            const double age = std::abs(timediff(sol.time, eph.t0));
            if (age <= MAXDTOE_SBS && age < best_age[eph.sat - 1])
                {
                    std::array<double, 3> position{{}};
                    double clock_bias;
                    double variance;
                    seph2pos(sol.time, &eph, position.data(), &clock_bias, &variance);
                    set_angles(eph.sat, age, position);
                }
        }

    // Use the same three-day almanac lifetime as the default acquisition search.
    const double max_almanac_age_s = 3.0 * 86400.0;
    const auto add_almanac = [&](const alm_t& alm, int system) {
        const double age = std::abs(timediff(sol.time, alm.toa));
        if (satsys(alm.sat, nullptr) != system || !std::isinf(best_age[alm.sat - 1]) ||
            !std::isfinite(age) || age > max_almanac_age_s ||
            !std::isfinite(alm.A) || alm.A <= 0.0 || !std::isfinite(alm.e) || alm.e < 0.0 || alm.e >= 1.0)
            {
                return;
            }
        std::array<double, 3> position{{}};
        double clock_bias;
        alm2pos(sol.time, &alm, position.data(), &clock_bias);
        set_angles(alm.sat, age, position);
    };
    for (const auto& entry : solver.gps_almanac_map)
        {
            const auto alm = alm_to_rtklib(entry.second, week);
            add_almanac(alm, satsys(alm.sat, nullptr) == SYS_QZS ? SYS_QZS : SYS_GPS);
        }
    for (const auto& entry : solver.galileo_almanac_map)
        {
            add_almanac(alm_to_rtklib(entry.second, week), SYS_GAL);
        }
    for (const auto& entry : solver.beidou_dnav_almanac_map)
        {
            add_almanac(alm_to_rtklib(entry.second), SYS_BDS);
        }
    for (const auto& entry : solver.glonass_gnav_almanac_map)
        {
            const auto& alm = entry.second;
            const int sat = satno(SYS_GLO, static_cast<int>(alm.PRN));
            const auto toa = glonass_almanac_epoch(alm);
            const double age = std::abs(timediff(sol.time, toa));
            std::array<double, 3> position{{}};
            if (sat > 0 && std::isinf(best_age[sat - 1]) && toa.time != 0 && age <= max_almanac_age_s &&
                alm.satellite_position(timediff(gpst2utc(sol.time), gpst2utc(toa)), position))
                {
                    set_angles(sat, age, position);
                }
        }
}
}  // namespace


Nmea_Printer::Nmea_Printer(const std::string& filename,
    bool flag_nmea_output_file,
    bool flag_nmea_tty_port,
    std::string nmea_dump_devname,
    const std::string& base_path,
    int32_t nmea_dump_baudrate) : nmea_base_path(base_path),
                                  d_flag_nmea_output_file(flag_nmea_output_file)
{
    if (d_flag_nmea_output_file == true)
        {
            // An absolute file name sets its own folder
            std::string nmea_name(filename);
            const fs::path nmea_file(filename);
            if (nmea_file.is_absolute())
                {
                    nmea_base_path = nmea_file.parent_path().string();
                    nmea_name = nmea_file.filename().string();
                }
            fs::path full_path(fs::current_path());
            const fs::path p(nmea_base_path);
            if (!fs::exists(p))
                {
                    std::string new_folder;
                    for (const auto& folder : fs::path(nmea_base_path))
                        {
                            new_folder += folder.string();
                            errorlib::error_code ec;
                            if (!fs::exists(new_folder))
                                {
                                    if (!fs::create_directory(new_folder, ec))
                                        {
                                            std::cout << "Could not create the " << new_folder << " folder." << std::endl;
                                            nmea_base_path = full_path.string();
                                        }
                                }
                            new_folder += fs::path::preferred_separator;
                        }
                }
            else
                {
                    nmea_base_path = p.string();
                }

            if ((nmea_base_path != ".") && (d_flag_nmea_output_file == true))
                {
                    std::cout << "NMEA files will be stored at " << nmea_base_path << std::endl;
                }

            nmea_base_path = nmea_base_path + fs::path::preferred_separator;

            nmea_filename = nmea_base_path + nmea_name;

            nmea_file_descriptor.open(nmea_filename.c_str(), std::ios::out);
            if (nmea_file_descriptor.is_open())
                {
                    DLOG(INFO) << "NMEA printer writing on " << nmea_filename.c_str();
                }
            else
                {
                    std::cout << "File " << nmea_filename << " cannot be saved. Wrong permissions?" << std::endl;
                }
        }

    nmea_devname = std::move(nmea_dump_devname);
    if (flag_nmea_tty_port == true)
        {
            nmea_dev_descriptor = serial_port_open(nmea_devname, nmea_dump_baudrate);
            if (nmea_dev_descriptor != -1)
                {
                    DLOG(INFO) << "NMEA printer writing on " << nmea_devname.c_str();
                }
        }
    else
        {
            nmea_dev_descriptor = -1;
        }

    d_PVT_data = nullptr;
}


Nmea_Printer::~Nmea_Printer() noexcept
{
    DLOG(INFO) << "NMEA printer destructor called.";
    std::ofstream::pos_type pos = -1;
    try
        {
            if (nmea_file_descriptor.is_open())
                {
                    pos = nmea_file_descriptor.tellp();
                    nmea_file_descriptor.close();
                }
        }
    catch (const std::ofstream::failure& e)
        {
            std::cerr << "Problem closing NMEA dump file: " << nmea_filename << std::endl;
        }
    catch (const std::exception& e)
        {
            std::cerr << e.what() << std::endl;
        }
    if (pos == 0)
        {
            try
                {
                    errorlib::error_code ec;
                    if (!fs::remove(fs::path(nmea_filename), ec))
                        {
                            std::cerr << "Problem removing NMEA temporary file: " << nmea_filename << std::endl;
                        }
                }
            catch (const std::exception& e)
                {
                    std::cerr << e.what() << std::endl;
                }
        }
    try
        {
            close_serial();
        }
    catch (const std::exception& e)
        {
            std::cerr << e.what() << std::endl;
        }
    catch (...)
        {
            std::cerr << "Unknown exception while closing NMEA serial port." << std::endl;
        }
}


void Nmea_Printer::close_serial() const
{
    if (nmea_dev_descriptor != -1)
        {
            close(nmea_dev_descriptor);
        }
}


bool Nmea_Printer::Print_Nmea_Line(const Rtklib_Solver* const pvt_data, const std::vector<Gnss_Synchro>& channels)
{
    // set the new PVT data
    d_PVT_data = pvt_data;

    // generate the NMEA sentences

    // GPRMC
    const std::string GPRMC = get_GPRMC();
    // GPGGA (Global Positioning System Fixed Data)
    const std::string GPGGA = get_GPGGA();
    // GPGSA
    const std::string GPGSA = get_GPGSA();
    // GPGSV
    const std::string GPGSV = get_GPGSV(pvt_data, channels);

    // write to log file
    if (d_flag_nmea_output_file)
        {
            try
                {
                    nmea_file_descriptor
                        << GPRMC
                        << GPGGA  // GPGGA (Global Positioning System Fixed Data)
                        << GPGSA
                        << GPGSV
                        << std::flush;
                }
            catch (const std::exception& ex)
                {
                    DLOG(INFO) << "NMEA printer can not write on output file" << nmea_filename.c_str();
                }
        }

    // write to serial device
    if (nmea_dev_descriptor != -1)
        {
            if (write(nmea_dev_descriptor, GPRMC.c_str(), GPRMC.length()) == -1)
                {
                    DLOG(INFO) << "NMEA printer cannot write on serial device" << nmea_devname.c_str();
                    return false;
                }
            if (write(nmea_dev_descriptor, GPGGA.c_str(), GPGGA.length()) == -1)
                {
                    DLOG(INFO) << "NMEA printer cannot write on serial device" << nmea_devname.c_str();
                    return false;
                }
            if (write(nmea_dev_descriptor, GPGSA.c_str(), GPGSA.length()) == -1)
                {
                    DLOG(INFO) << "NMEA printer cannot write on serial device" << nmea_devname.c_str();
                    return false;
                }
            if (write(nmea_dev_descriptor, GPGSV.c_str(), GPGSV.length()) == -1)
                {
                    DLOG(INFO) << "NMEA printer cannot write on serial device" << nmea_devname.c_str();
                    return false;
                }
        }
    return true;
}


char Nmea_Printer::checkSum(const std::string& sentence) const
{
    char check = 0;
    // iterate over the string, XOR each byte with the total sum:
    for (char c : sentence)
        {
            check = static_cast<char>(check ^ c);
        }
    // return the result
    return check;
}


std::string Nmea_Printer::latitude_to_hm(double lat) const
{
    bool north;
    if (lat < 0.0)
        {
            north = false;
            lat = -lat;
        }
    else
        {
            north = true;
        }

    const int deg = static_cast<int>(lat);
    double mins = lat - static_cast<double>(deg);
    mins *= 60.0;
    std::ostringstream out_string;
    out_string.setf(std::ios::fixed, std::ios::floatfield);
    out_string.fill('0');
    out_string.width(2);
    out_string << deg;
    out_string.width(2);
    out_string << static_cast<int>(mins) << ".";
    out_string.width(4);
    out_string << static_cast<int>((mins - static_cast<double>(static_cast<int>(mins))) * 1e4);

    if (north == true)
        {
            out_string << ",N";
        }
    else
        {
            out_string << ",S";
        }
    return out_string.str();
}


std::string Nmea_Printer::longitude_to_hm(double longitude) const
{
    bool east;
    if (longitude < 0.0)
        {
            east = false;
            longitude = -longitude;
        }
    else
        {
            east = true;
        }
    const int deg = static_cast<int>(longitude);
    double mins = longitude - static_cast<double>(deg);
    mins *= 60.0;
    std::ostringstream out_string;
    out_string.setf(std::ios::fixed, std::ios::floatfield);
    out_string.width(3);
    out_string.fill('0');
    out_string << deg;
    out_string.width(2);
    out_string << static_cast<int>(mins) << ".";
    out_string.width(4);
    out_string << static_cast<int>((mins - static_cast<double>(static_cast<int>(mins))) * 1e4);

    if (east == true)
        {
            out_string << ",E";
        }
    else
        {
            out_string << ",W";
        }
    return out_string.str();
}


std::string Nmea_Printer::get_UTC_NMEA_time(const boost::posix_time::ptime d_position_UTC_time) const
{
    // UTC Time: hhmmss.sss
    std::stringstream sentence_str;

    const boost::posix_time::time_duration td = d_position_UTC_time.time_of_day();
    const int utc_hours = td.hours();
    const int utc_mins = td.minutes();
    const int utc_seconds = td.seconds();
    const auto utc_milliseconds = static_cast<int>(td.total_milliseconds() - td.total_seconds() * 1000);

    if (utc_hours < 10)
        {
            sentence_str << "0";  //  two digits for hours
        }
    sentence_str << utc_hours;

    if (utc_mins < 10)
        {
            sentence_str << "0";  //  two digits for minutes
        }
    sentence_str << utc_mins;

    if (utc_seconds < 10)
        {
            sentence_str << "0";  //  two digits for seconds
        }
    sentence_str << utc_seconds;

    if (utc_milliseconds < 10)
        {
            sentence_str << ".00";  //  three digits for ms
            sentence_str << utc_milliseconds;
        }
    else if (utc_milliseconds < 100)
        {
            sentence_str << ".0";  //   three digits for ms
            sentence_str << utc_milliseconds;
        }
    else
        {
            sentence_str << ".";  //   three digits for ms
            sentence_str << utc_milliseconds;
        }
    return sentence_str.str();
}


std::string Nmea_Printer::get_GPRMC() const
{
    // Sample -> $GPRMC,161229.487,A,3723.2475,N,12158.3416,W,0.13,309.62,120598,*10
    std::stringstream sentence_str;
    std::array<unsigned char, 1024> buff{{}};
    outnmea_rmc(buff.data(), &d_PVT_data->pvt_sol);
    sentence_str << buff.data();
    return sentence_str.str();
}


std::string Nmea_Printer::get_GPGSA() const
{
    // $GPGSA,A,3,07,02,26,27,09,04,15, , , , , ,1.8,1.0,1.5*33
    // GSA-GNSS DOP and Active Satellites
    std::stringstream sentence_str;
    std::array<unsigned char, 1024> buff{{}};
    outnmea_gsa(buff.data(), &d_PVT_data->pvt_sol, d_PVT_data->pvt_ssat.data());
    sentence_str << buff.data();
    return sentence_str.str();
}


std::string Nmea_Printer::get_GPGSV(const Rtklib_Solver* const pvt_data, const std::vector<Gnss_Synchro>& channels) const
{
    if (pvt_data->pvt_sol.stat == SOLQ_NONE)
        {
            return outnmea_gsv(&pvt_data->pvt_sol, pvt_data->pvt_ssat.data());
        }

    // Only GSV needs the channels rejected before pntpos(). Leave the
    // solver's satellite status, used by GSA, unchanged.
    std::vector<ssat_t> satellites(pvt_data->pvt_ssat.begin(), pvt_data->pvt_ssat.end());
    predict_gsv_angles(*pvt_data, satellites);
    for (const auto& channel : channels)
        {
            const int sat = gsv_satellite_number(channel);
            if (sat == 0 || !std::isfinite(channel.CN0_dB_hz) || channel.CN0_dB_hz <= 0.0)
                {
                    continue;
                }
            auto& status = satellites[sat - 1];
            const auto snr = static_cast<unsigned char>(std::round(std::min(channel.CN0_dB_hz, 63.75) * 4.0));
            if (snr > *std::max_element(status.snr, status.snr + NFREQ))
                {
                    status.snr[0] = snr;
                    status.code[0] = obs2code(channel.observation_code(), nullptr);
                }
        }
    return outnmea_gsv(&pvt_data->pvt_sol, satellites.data());
}


std::string Nmea_Printer::get_GPGGA() const
{
    std::stringstream sentence_str;
    std::array<unsigned char, 1024> buff{{}};
    outnmea_gga(buff.data(), &d_PVT_data->pvt_sol);
    sentence_str << buff.data();
    return sentence_str.str();
    // $GPGGA,104427.591,5920.7009,N,01803.2938,E,1,05,3.3,78.2,M,23.2,M,0.0,0000*4A
}


std::string Nmea_Printer::get_GPGGA(const Rtklib_Solver* const pvt_data) const
{
    std::stringstream sentence_str;
    std::array<unsigned char, 1024> buff{{}};
    outnmea_gga(buff.data(), &pvt_data->pvt_sol);
    sentence_str << buff.data();
    return sentence_str.str();
}


std::string Nmea_Printer::get_GPGSA(const Rtklib_Solver* const pvt_data) const
{
    std::stringstream sentence_str;
    std::array<unsigned char, 1024> buff{{}};
    outnmea_gsa(buff.data(), &pvt_data->pvt_sol, pvt_data->pvt_ssat.data());
    sentence_str << buff.data();
    return sentence_str.str();
}
