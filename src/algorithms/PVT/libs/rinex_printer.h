/*!
 * \file rinex_printer.h
 * \brief Interface of a RINEX 2.11 / 3.02 / 4.02 printer
 * See https://files.igs.org/pub/data/format/rinex_4.02.pdf
 *
 * Receiver Independent EXchange Format (RINEX):
 * The first proposal for the Receiver Independent Exchange Format RINEX
 * was developed by the Astronomical Institute of the University of Berne
 * for the easy exchange of the GPS data to be collected during the large
 * European GPS campaign EUREF 89, which involved more than 60 GPS receivers
 * of 4 different manufacturers.
 * The governing aspect during the development was the fact that most geodetic
 * processing software for GPS data use a well-defined set of observables:
 * 1) The carrier-phase measurement at one or both carriers (actually being a
 * measurement on the beat frequency between the received carrier of the
 * satellite signal and a receiver-generated reference frequency).
 * 2) The pseudorange (code) measurement , equivalent to the difference
 * of the time of reception (expressed in the time frame of the receiver)
 * and the time of transmission (expressed in the time frame of the satellite)
 * of a distinct satellite signal.
 * 3) The observation time being the reading of the receiver clock at the
 * instant of validity of the carrier-phase and/or the code measurements.
 * Note: A collection of the formats currently used by the IGS can be found
 * here: https://igs.org/formats-and-standards/
 * \author Carles Fernandez Prades, 2011-2026. cfernandez(at)cttc.es
 * \author Mathieu Favreau, 2025-2026. favreau.mathieu(at)hotmail.com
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

#ifndef GNSS_SDR_RINEX_PRINTER_H
#define GNSS_SDR_RINEX_PRINTER_H

#include "signal_enabled_flags.h"
#include <boost/date_time/posix_time/posix_time.hpp>
#include <cstdint>  // for int32_t
#include <cstdlib>  // for strtol, strtod
#include <fstream>  // for fstream
#include <limits>
#include <map>     // for map
#include <set>     // for set
#include <string>  // for string
#include <vector>  // for vector


/** \addtogroup PVT
 * \{ */
/** \addtogroup PVT_libs
 * \{ */


struct Bds3_B1c_PageData;
class Beidou_Cnav1_Ephemeris;
class Beidou_Dnav_Ephemeris;
class Beidou_Dnav_Iono;
class Beidou_Dnav_Utc_Model;
class Galileo_Ephemeris;
class Galileo_Iono;
class Galileo_Utc_Model;
class Glonass_Gnav_Almanac;
class Glonass_Gnav_Ephemeris;
class Glonass_Gnav_Utc_Model;
class Gnss_Synchro;
class Gps_CNAV2_Ephemeris;
class Gps_CNAV_Ephemeris;
class Gps_CNAV_Iono;
class Gps_CNAV_Utc_Model;
class Gps_Ephemeris;
class Gps_Iono;
class Gps_Navigation_Message;
class Gps_Utc_Model;
class Rtklib_Solver;


/*!
 * \brief Class that handles the generation of Receiver
 * INdependent EXchange format (RINEX) files
 */
class Rinex_Printer
{
public:
    /*!
     * \brief Constructor. Creates GNSS Navigation and Observables RINEX files.
     */
    explicit Rinex_Printer(uint32_t signal_enabled_flags,
        int version = 3,
        const std::string& base_path = ".",
        const std::string& base_name = "-",
        int32_t ref_gps_week = 0);

    /*!
     * \brief Destructor. Removes created files if empty.
     */
    ~Rinex_Printer() noexcept;

    /*!
     * \brief Sets the signals (signal_flag) whose channels track the data
     * component and those whose channels track the pilot one. The observation
     * file header then declares only those observation types, plus any other
     * found in the measurements when the header is written. Both components are
     * declared by default, and for a signal that is in neither set.
     */
    void set_tracked_components(uint32_t data_signals, uint32_t pilot_signals);

    /*!
     * \brief Print RINEX annotation. If it is the first annotation, it also
     * prints the RINEX headers for navigation and observation files. If it is
     * not the first annotation, it only annotates the observation, and updates
     * the navigation header if UTC data was not available when writing it for
     * the first time.
     *
     * receiver_clock_offset_s is the estimated receiver clock offset in
     * seconds. Set receiver_clock_offset_applied when that same offset was
     * applied to the epoch, pseudoranges and carrier phases. A non-finite
     * offset leaves the optional epoch field blank.
     */
    void print_rinex_annotation(const Rtklib_Solver* pvt_solver,
        const std::map<int, Gnss_Synchro>& gnss_observables_map,
        double rx_time,
        bool flag_write_RINEX_obs_output,
        double receiver_clock_offset_s = std::numeric_limits<double>::quiet_NaN(),
        bool receiver_clock_offset_applied = false);

    /*!
     * \brief Print RINEX annotation for GPS NAV message
     */
    void log_rinex_nav_gps_nav(const std::map<int32_t, Gps_Ephemeris>& new_eph);

    /*!
     * \brief Print RINEX 4 annotation for GPS/QZSS CNAV message
     */
    void log_rinex_nav_gps_cnav(const std::map<int32_t, Gps_CNAV_Ephemeris>& new_cnav_eph);

    /*!
     * \brief Print RINEX 4 annotation for GPS CNAV-2 message (CNV2 records, Table A11).
     *
     * RINEX 2 and 3 have no CNAV-2 representation; records are omitted.
     */
    void log_rinex_nav_gps_cnav2(const std::map<int32_t, Gps_CNAV2_Ephemeris>& new_cnav2_eph);

    /*!
     * \brief Print RINEX annotation for Galileo NAV message
     */
    void log_rinex_nav_gal_nav(const std::map<int32_t, Galileo_Ephemeris>& new_gal_eph);

    /*!
     * \brief Print RINEX annotation for Glonass GNAV message
     */
    void log_rinex_nav_glo_gnav(const std::map<int32_t, Glonass_Gnav_Ephemeris>& new_glo_eph);

    /*!
     * \brief Print RINEX annotation for BeiDou DNAV message
     */
    void log_rinex_nav_bds_dnav(const std::map<int32_t, Beidou_Dnav_Ephemeris>& new_bds_eph);

    /*!
     * \brief Print RINEX navigation records for BeiDou B-CNAV1 ephemerides.
     *
     * RINEX 4 writes proper CNV1 records (Table A24), taking SISAI/SISMAI/
     * integrity and t_op from the last decoded SF3 page when it carries them.
     * RINEX 3 has no CNAV1 representation, so records are written as D1-style
     * stand-ins: sqrt(A0) in the sqrtA field with the Adot term dropped,
     * IODE/IODC in AODE/AODC, and TGD_B1Cp/TGD_B2ap mapped into TGD1/TGD2.
     */
    void log_rinex_nav_bds_cnav1(const std::map<int32_t, Beidou_Cnav1_Ephemeris>& new_bds_eph,
        const std::map<int32_t, Bds3_B1c_PageData>& bds_page_data);

    /*!
     * \brief Print RINEX navigation records for BeiDou B-CNAV2 ephemerides.
     *
     * RINEX 4 writes CNV2 records (Table A25) with ISC_B2ad in the second field of orbit line 7.
     * RINEX 3 has no CNV2 representation; records are omitted rather than
     * written as CNV1 or D1 stand-ins.
     */
    void log_rinex_nav_bds_cnav2(const std::map<int32_t, Beidou_Cnav1_Ephemeris>& new_bds_eph);

    /*!
     * \brief Returns true is the RINEX file headers are already written
     */
    inline bool is_rinex_header_written() const
    {
        return d_rinex_header_written;
    }

    /*!
     * \brief Returns name of RINEX navigation file(s)
     */
    inline std::vector<std::string> get_navfilename() const
    {
        return output_navfilename;
    }

    /*!
     * \brief Returns name of RINEX observation file
     */
    inline std::string get_obsfilename() const
    {
        return obsfilename;
    }

    /*!
     * \brief Returns the RINEX version of the files (2 for 2.11, 3 for 3.02,
     * 4 for 4.02). It is higher than the requested one when the enabled
     * signals require it
     */
    inline int get_rinex_version() const
    {
        return d_version;
    }


private:
    // Not the best, but reorder params to select the correct constructor
    explicit Rinex_Printer(uint32_t signal_enabled_flags,
        const std::string& base_name,
        const std::string& base_rinex_path,
        int version,
        int32_t ref_gps_week);

    /*
     * Generates the GPS Observation data header
     */
    void rinex_obs_header(std::fstream& out,
        const std::string& time_constellation,
        const boost::posix_time::ptime& system_time,
        double seconds,
        bool receiver_clock_offset_applied);

    /*
     * Generates the Navigation Data header
     */
    void rinex_nav_header(std::fstream& out,
        const std::vector<std::string>& iono_lines,
        const std::vector<std::string>& time_corr_lines,
        const std::string& leap_second_line) const;

    /*
     * Logs RINEX 4 auxiliary data records for the enabled constellations as
     * soon as they become available, and updates the LEAP SECONDS header line
     * of the observation and navigation files
     */
    void log_rinex_nav_v4_aux_records(const Rtklib_Solver* pvt_solver,
        double rx_time,
        const std::string& system_time_str);

    /*
     * Computes the BDS Time and returns a boost::posix_time::ptime object
     *  \details Function used to convert the observation time into BDT time which is used
     *  as the default time for RINEX files
     *  \param eph BeiDou DNAV Ephemeris object
     *  \param obs_time Observation time in BDT seconds of week
     */
    boost::posix_time::ptime compute_BDS_time(const Beidou_Dnav_Ephemeris& eph, double obs_time) const;
    boost::posix_time::ptime compute_BDS_time(const Beidou_Cnav1_Ephemeris& eph, double obs_time) const;

    /*
     * Computes the UTC time and returns a boost::posix_time::ptime object
     */
    boost::posix_time::ptime compute_UTC_time(const Gps_Navigation_Message& nav_msg) const;

    /*
     * Computes the GPS time and returns a boost::posix_time::ptime object
     */
    boost::posix_time::ptime compute_GPS_time(const Gps_Ephemeris& eph, double obs_time) const;

    /*
     * Computes the GPS time and returns a boost::posix_time::ptime object
     */
    boost::posix_time::ptime compute_GPS_time(const Gps_CNAV_Ephemeris& eph, double obs_time) const;

    /*
     * Computes the Galileo time and returns a boost::posix_time::ptime object
     */
    boost::posix_time::ptime compute_Galileo_time(const Galileo_Ephemeris& eph, double obs_time) const;

    /*
     * Computes the UTC Time and returns a boost::posix_time::ptime object
     *  \details Function used as a method to convert the observation time into UTC time which is used
     *  as the default time for RINEX files
     *  \param eph GLONASS GNAV Ephemeris object
     *  \param obs_time Observation time in GPS seconds of week
     */
    boost::posix_time::ptime compute_UTC_time(const Glonass_Gnav_Ephemeris& eph, double obs_time) const;

    /*
     * Represents GPS time in the date time format. Leap years are considered, but leap seconds are not.
     */
    void to_date_time(int gps_week,
        int gps_tow,
        int& year,
        int& month,
        int& day,
        int& hour,
        int& minute,
        int& second) const;

    void update_obs_header(std::fstream& out, const std::string& record, const std::string& label = "LEAP SECONDS") const;

    void add_measured_components(const std::map<int, Gnss_Synchro>& gnss_observables_map);

    const std::map<std::string, std::string> observationType;  // PSEUDORANGE, CARRIER_PHASE, DOPPLER, SIGNAL_STRENGTH
    const std::map<std::string, std::string> observationCode;  // GNSS observation descriptors

    const Signal_Enabled_Flags d_flags;

    const int d_version;                // RINEX version (2 for 2.11, 3 for 3.02, 4 for 4.02)
    const std::string d_stringVersion;  // RINEX version (2.11, 3.02 or 4.02)

    std::set<std::string> d_undeclared_codes_reported;  // observation codes left out of the file, already logged
    uint32_t d_data_component_signals;                  // signals whose data component gets observation types
    uint32_t d_pilot_component_signals;                 // signals whose pilot component gets observation types

    std::string d_last_gps_lnav_iono_signature;
    std::string d_last_gps_lnav_sto_signature;
    std::string d_last_gps_cnav_eop_signature;
    std::string d_last_gps_cnav_iono_signature;
    std::string d_last_gps_cnav_sto_signature;
    std::string d_last_qzss_lnav_iono_signature;
    std::string d_last_qzss_lnav_sto_signature;
    std::string d_last_qzss_cnav_eop_signature;
    std::string d_last_qzss_cnav_iono_signature;
    std::string d_last_qzss_cnav_sto_signature;
    std::string d_last_galileo_iono_signature;
    std::string d_last_galileo_sto_signature;
    std::string d_last_glonass_sto_signature;
    std::string d_last_beidou_iono_signature;
    std::string d_last_beidou_sto_signature;
    std::string d_last_bds_cnav1_iono_signature;
    std::string d_last_bds_cnav1_sto_signature;
    std::string d_last_leap_second_line;
    const int32_t d_ref_gps_week;

    const std::string navfilename;                // Name of RINEX navigation file
    const std::string obsfilename;                // Name of RINEX observation file
    const std::string navGlofilename;             // Name of RINEX navigation file for Glonass
    std::vector<std::string> output_navfilename;  // Name of output RINEX navigation file(s)

    std::fstream obsFile;     // Output file stream for RINEX observation file
    std::fstream navFile;     // Output file stream for RINEX navigation data file
    std::fstream navGloFile;  // Output file stream for RINEX GLONASS navigation data file

    bool d_rinex_header_updated;
    bool d_rinex_header_gps_updated;
    bool d_rinex_header_galileo_updated;
    bool d_rinex_header_glonass_updated;
    bool d_rinex_header_beidou_iono_updated;
    bool d_rinex_header_beidou_time_updated;
    bool d_rinex_header_written;
    bool d_first_obs_time_pending{false};
};


/** \} */
/** \} */
#endif  // GNSS_SDR_RINEX_PRINTER_H
