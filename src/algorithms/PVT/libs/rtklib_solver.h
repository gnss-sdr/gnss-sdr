/*!
 * \file rtklib_solver.h
 * \brief PVT solver based on rtklib library functions adapted to the GNSS-SDR
 *  data flow and structures
 * \authors <ul>
 *          <li> 2017, Javier Arribas
 *          <li> 2017-2026, Carles Fernandez
 *          <li> 2007-2013, T. Takasu
 *          </ul>
 *
 * This is a derived work from RTKLIB http://www.rtklib.com/
 * The original source code at https://github.com/tomojitakasu/RTKLIB is
 * released under the BSD 2-clause license with an additional exclusive clause
 * that does not apply here. This additional clause is reproduced below:
 *
 * " The software package includes some companion executive binaries or shared
 * libraries necessary to execute APs on Windows. These licenses succeed to the
 * original ones of these software. "
 *
 * Neither the executive binaries nor the shared libraries are required by, used
 * or included in GNSS-SDR.
 *
 * -----------------------------------------------------------------------------
 * Copyright (C) 2007-2013, T. Takasu
 * Copyright (C) 2017-2019, Javier Arribas
 * Copyright (C) 2017-2026, Carles Fernandez
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * -----------------------------------------------------------------------------
 */

#ifndef GNSS_SDR_RTKLIB_SOLVER_H
#define GNSS_SDR_RTKLIB_SOLVER_H


#include "antex_reader.h"
#include "beidou_cnav1_ephemeris.h"
#include "beidou_cnav1_iono.h"
#include "beidou_cnav1_navigation_message.h"
#include "beidou_cnav1_utc_model.h"
#include "beidou_dnav_almanac.h"
#include "beidou_dnav_ephemeris.h"
#include "beidou_dnav_iono.h"
#include "beidou_dnav_utc_model.h"
#include "galileo_almanac.h"
#include "galileo_ephemeris.h"
#include "galileo_ephemeris_store.h"
#include "galileo_has_data.h"
#include "galileo_iono.h"
#include "galileo_reduced_ced.h"
#include "galileo_utc_model.h"
#include "glonass_gnav_almanac.h"
#include "glonass_gnav_ephemeris.h"
#include "glonass_gnav_utc_model.h"
#include "gnss_synchro.h"
#include "gps_almanac.h"
#include "gps_cnav2_ephemeris.h"
#include "gps_cnav_eop.h"
#include "gps_cnav_ephemeris.h"
#include "gps_cnav_iono.h"
#include "gps_cnav_utc_model.h"
#include "gps_ephemeris.h"
#include "gps_iono.h"
#include "gps_utc_model.h"
#include "monitor_pvt.h"
#include "pvt_conf.h"
#include "pvt_kf.h"
#include "pvt_solution.h"
#include "qzss_cnav_eop.h"
#include "qzss_cnav_iono.h"
#include "qzss_cnav_utc_model.h"
#include "qzss_iono.h"
#include "qzss_utc_model.h"
#include "rtklib.h"
#include "rtklib_conversions.h"
#include "sbas_raw_message.h"
#include "sbas_rtklib_corrections.h"
#include "sensor_data/sensor_data_aggregator.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

/** \addtogroup PVT
 * \{ */
/** \addtogroup PVT_libs pvt_libs
 * Library for the computation of PVT solutions.
 * \{ */

struct Ntrip_Rtcm_Snapshot;

enum class Rtklib_Fixed_Base_Status
{
    NOT_REQUESTED,
    MISSING_OBSERVATIONS,
    MISSING_POSITION,
    STALE,
    INVALID_POSITION,
    INSUFFICIENT_COMMON_SATELLITES,
    APPLIED,
    SOLVER_FALLBACK,
    SOLVER_FAILURE
};


/*!
 * \brief This class implements a PVT solution based on RTKLIB
 */
class Rtklib_Solver : public Pvt_Solution
{
public:
    //! Minimum satellites common to rover and base (any constellation) for
    //! the fixed-base merge; the solver-owned policy the display layer quotes
    static constexpr int NTRIP_MIN_COMMON_SATELLITES = 4;

    Rtklib_Solver(const rtk_t& rtk,
        const Pvt_Conf& conf,
        const std::string& dump_filename,
        uint32_t signal_enabled_flags,
        bool flag_dump_to_file,
        bool flag_dump_to_mat);

    ~Rtklib_Solver() noexcept override;

    Rtklib_Solver(const Rtklib_Solver&) = delete;
    Rtklib_Solver& operator=(const Rtklib_Solver&) = delete;
    Rtklib_Solver(Rtklib_Solver&&) = delete;
    Rtklib_Solver& operator=(Rtklib_Solver&&) = delete;

    bool get_PVT(const std::map<int, Gnss_Synchro>& gnss_observables_map,
        double kf_update_interval_s,
        const SensorDataAggregator& sensor_data_aggregator,
        bool dump_this_epoch = true,
        const Ntrip_Rtcm_Snapshot* fixed_base = nullptr);

    double get_hdop() const override;
    double get_vdop() const override;
    double get_pdop() const override;
    double get_gdop() const override;
    Monitor_Pvt get_monitor_pvt() const;
    Rtklib_Fixed_Base_Status get_fixed_base_status() const;
    double get_fixed_base_age_s() const;
    std::size_t get_fixed_base_common_satellites() const;

    //! true only if precise ephemeris and clock products are loaded; used to
    //! distinguish real PPP from PPP-mode processing with broadcast products
    inline bool has_precise_ephemeris() const
    {
        return d_nav_data.ne > 0 && d_nav_data.nc > 0;
    }

    //! Number of satellites in the last solution whose orbit and clock carry
    //! Galileo HAS corrections (0 if the last call to get_PVT() gave no solution)
    inline uint8_t get_num_has_corrected_satellites() const
    {
        return d_has_corrected_satellites_used;
    }

    //! true if the receiver clock offset can be referenced to the time system
    //! of the RINEX observation files: GPS time if GPS signals are enabled,
    //! Galileo time if RINEX files use it, or QZSS time for QZSS-only receivers
    //! sharing the GPS clock state. Not yet for GLONASS and BeiDou time
    inline bool time_offset_referenceable() const
    {
        return d_time_offset_ref_gps_clock || d_time_offset_ref_galileo;
    }

    //! true if the last solution used a satellite of that reference time
    //! system, so that get_time_offset_s() is the receiver clock offset with
    //! respect to it. Otherwise RTKLIB absorbs the receiver clock into an
    //! inter-system bias state, and the offset is referenced to another
    //! system (or is about zero)
    inline bool time_offset_referenced() const
    {
        return d_time_offset_referenced;
    }

    /*!
     * \brief true if a solution rests on precise orbits and clocks: precise
     * products are loaded, or every satellite in the solution carries Galileo
     * HAS orbit and clock corrections
     * \param precise_products_loaded precise ephemeris and clock products are loaded
     * \param satellites_used number of satellites in the solution
     * \param has_corrected_satellites_used number of those whose orbit and clock carry HAS corrections
     */
    static bool uses_precise_orbits_and_clocks(bool precise_products_loaded,
        unsigned int satellites_used,
        unsigned int has_corrected_satellites_used);

    //! true if the last call to get_PVT() had what it takes to compute a
    //! solution, whether it succeeded or not; false if it returned without
    //! trying (fewer than four satellites with ephemeris, or no fixed-base data
    //! with the fallback to single-point positioning disabled)
    inline bool solution_attempted() const
    {
        return d_solution_attempted;
    }

    //! Ionosphere option (IONOOPT_XXX) in use. Iono-Free-LC falls back to the
    //! Broadcast model if no enabled constellation provides the two bands
    //! the combination needs
    inline int ionosphere_option() const
    {
        return d_rtk.opt.ionoopt;
    }

    void store_has_data(const Galileo_HAS_data& new_has_data);
    void clear_has_corrections();
    void update_has_corrections(const std::map<int, Gnss_Synchro>& obs_map);

    /*!
     * \brief Selects, for the satellites of the observations, the State Space
     * Representation (SSR) corrections received from an NTRIP stream: orbit,
     * clock and code biases. They are applied in place of the Galileo HAS
     * ones, and in the same way.
     */
    void update_ssr_corrections(const std::map<int, Gnss_Synchro>& obs_map, const Ntrip_Rtcm_Snapshot& corrections);

    //! true if the last call to update_has_corrections() selected the HAS
    //! orbit, clock and code bias corrections for the satellite ("GPS" or
    //! "Galileo"): they are all valid in the same Mask ID and IOD Set ID, and
    //! every signal of the satellite used in the PVT solution has a code bias
    bool has_corrections_applied(const std::string& system, int prn) const;

    //! true if a HAS clock correction block flagged the satellite ("GPS" or
    //! "Galileo") as not to be used (HAS SIS ICD 1.0 Table 31), and the
    //! validity interval of the flag includes tow_obs
    bool has_active_has_do_not_use(const std::string& system, int prn, uint32_t tow_obs) const;
    void store_sbas_message(const Sbas_Raw_Message& message);
    //! Current and previous GEO ephemerides decoded from SBAS message type 9.
    const std::array<seph_t, NSATSBS * 2>& sbas_ephemerides() const { return d_sbas_corrections.ephemerides(); }
    void store_gps_ephemeris(const Gps_Ephemeris& ephemeris);
    void clear_gps_ephemerides();
    bool store_galileo_ephemeris(const Galileo_Ephemeris& ephemeris);
    Galileo_Nav_Message_Type galileo_nav_message_type_for_pvt() const;
    bool is_galileo_signal_used_in_pvt(const std::string& signal) const;
    bool get_galileo_signal_health(uint32_t prn, const std::string& signal, uint32_t observation_tow, bool& healthy) const;

    /*!
     * \brief Whether an observable of a Galileo signal left out of the solver
     * (E5a when E5a and E5b are both enabled, see is_galileo_signal_used_in_pvt())
     * is still valid for the observable outputs (RINEX, RTCM MSM). This requires
     * a usable ephemeris from the signal's own navigation message reporting it
     * healthy, or just that ephemeris if PVT.use_unhealthy_sats is set.
     */
    bool is_galileo_observable_valid_outside_pvt(uint32_t prn, const std::string& signal, uint32_t observation_tow) const;

    /*!
     * \brief Broadcast health of one tracked signal, as reported by the navigation
     * message that carries it: GPS/QZSS L1 C/A from the LNAV SV health (almanac
     * when no ephemeris has been decoded yet), GPS L2C and QZSS L5 from the CNAV
     * per-signal health bits, GPS L5 from the LNAV SV health of the same satellite
     * (the CNAV L5 bit is broadcast as unhealthy while GPS L5 is pre-operational),
     * Galileo per signal (see get_galileo_signal_health(),
     * the almanac health status of the same signal when no ephemeris is available),
     * GLONASS from the GNAV ln/Bn
     * flags, BeiDou B1I/B3I from the DNAV SV health and B1C/B2a from the
     * B-CNAV1/B-CNAV2 health status. Independent of PVT.use_unhealthy_sats.
     * \return true if health information is available for that signal (healthy is then set)
     */
    bool get_broadcast_signal_health(char system, uint32_t prn, const std::string& signal, uint32_t observation_tow, bool& healthy) const;

    std::map<int, Galileo_Ephemeris> get_galileo_ephemeris_map_for_pvt() const;
    bool select_galileo_ephemeris(uint32_t prn, const std::string& signal, uint32_t observation_tow,
        Galileo_Ephemeris& ephemeris, bool& from_reduced_ced) const;

    /*!
     * \brief I/NAV ephemeris of a satellite with HAS corrections in the current
     * epoch (see has_corrections_applied()). HAS only corrects the I/NAV orbit
     * and clock (HAS SIS ICD 1.0 Table 21), and its code biases make every
     * signal consistent with the refined clock, so the PVT solution uses this
     * ephemeris for all the signals of the satellite, whatever the primary
     * Galileo navigation service.
     * \return false if the satellite has no HAS corrections, or no usable
     * I/NAV ephemeris with the issue of data they correct. In the Galileo OSNMA
     * strict mode, also if that ephemeris does not pass the test set with
     * set_galileo_osnma_test()
     */
    bool select_galileo_has_ephemeris(uint32_t prn, uint32_t observation_tow, Galileo_Ephemeris& ephemeris) const;

    /*!
     * \brief Sets the test that tells whether a Galileo I/NAV ephemeris was
     * decoded from navigation bits verified by OSNMA. In the Galileo OSNMA
     * strict mode, the corrections of a satellite can refer to an ephemeris
     * other than the current one, and it is used only if it passes this test.
     * No ephemeris passes if the test is not set.
     */
    void set_galileo_osnma_test(std::function<bool(const Galileo_Ephemeris&)> is_verified_by_osnma);

    /*!
     * \brief Logs the satellites left out of the solution only in the epochs
     * without one. For a solver whose solutions another solver computes again.
     */
    void set_log_exclusions_only_without_solution(bool enable);

    sol_t pvt_sol{};
    std::array<ssat_t, MAXSAT> pvt_ssat{};

    Galileo_Ephemeris_Store galileo_ephemeris_store;                   //!< Source-aware Galileo ephemeris storage
    std::map<int, Galileo_Ephemeris> galileo_ephemeris_map;            //!< Compatibility PVT view; source-aware storage is authoritative
    std::map<int, Galileo_Reduced_CED> galileo_reduced_ced_map;        //!< Map storing provisional Galileo Reduced CED
    std::map<int, Gps_Ephemeris> gps_ephemeris_map;                    //!< Map storing new GPS_Ephemeris
    std::map<int, Gps_Ephemeris> gps_previous_ephemeris_map;           //!< Previous GPS/QZSS issue retained for the SBAS and HAS IODE handover
    std::map<int, Gps_CNAV_Ephemeris> gps_cnav_ephemeris_map;          //!< Map storing new GPS_CNAV_Ephemeris
    std::map<int, Gps_CNAV2_Ephemeris> gps_cnav2_ephemeris_map;        //!< Map storing GPS L1C CNAV-2 ephemeris
    std::map<int, Glonass_Gnav_Ephemeris> glonass_gnav_ephemeris_map;  //!< Map storing new GLONASS GNAV Ephemeris
    std::map<int, Beidou_Dnav_Ephemeris> beidou_dnav_ephemeris_map;    //!< Map storing new BeiDou DNAV Ephmeris
    std::map<int, Beidou_Cnav1_Ephemeris> beidou_cnav1_ephemeris_map;  //!< Map storing BeiDou B-CNAV1 ephemeris
    std::map<int, Beidou_Cnav1_Ephemeris> beidou_cnav2_ephemeris_map;  //!< Map storing BeiDou B-CNAV2 ephemeris

    Galileo_Utc_Model galileo_utc_model;
    Galileo_Iono galileo_iono;
    std::map<int, Galileo_Almanac> galileo_almanac_map;

    Gps_Utc_Model gps_utc_model;
    Gps_Iono gps_iono;
    std::map<int, Gps_Almanac> gps_almanac_map;

    Gps_CNAV_Eop gps_cnav_eop;
    Gps_CNAV_Iono gps_cnav_iono;
    Gps_CNAV_Utc_Model gps_cnav_utc_model;

    Qzss_Utc_Model qzss_utc_model;
    Qzss_Iono qzss_iono;

    Qzss_CNAV_Eop qzss_cnav_eop;
    Qzss_CNAV_Iono qzss_cnav_iono;
    Qzss_CNAV_Utc_Model qzss_cnav_utc_model;

    Glonass_Gnav_Utc_Model glonass_gnav_utc_model;  //!< Map storing GLONASS GNAV UTC Model
    std::map<int, Glonass_Gnav_Almanac> glonass_gnav_almanac_map;
    Glonass_Gnav_Almanac glonass_gnav_almanac;  //!< Map storing GLONASS GNAV Almanac Model

    Beidou_Dnav_Utc_Model beidou_dnav_utc_model;
    Beidou_Dnav_Iono beidou_dnav_iono;
    Beidou_Cnav1_Iono beidou_cnav1_iono;
    Beidou_Cnav1_Utc_Model beidou_cnav1_utc_model;
    std::map<int, Beidou_Dnav_Almanac> beidou_dnav_almanac_map;
    std::map<int, Bds3_B1c_PageData> beidou_cnav1_page_data_map;

private:
    void check_iono_free_band_pairs(prcopt_t& options) const;
    void update_beidou_observation_wavelengths(const obsd_t& observation);
    bool save_matfile() const;
    bool prepare_fixed_base_observations(const Ntrip_Rtcm_Snapshot& fixed_base,
        int& rover_observation_count,
        int& base_observation_count);
    int merge_duplicated_rover_observations(int rover_observation_count);
    // Logs which tracked satellites the solution leaves out, and why, each
    // time that set changes
    void log_excluded_satellites(const std::map<int, Gnss_Synchro>& gnss_observables_map,
        const std::vector<int>& merged_satellites,
        int rover_observation_count,
        bool solution_attempted,
        bool solved);
    bool galileo_ephemeris_is_usable(const Galileo_Ephemeris& ephemeris, uint32_t observation_tow) const;
    void update_galileo_observation_wavelengths(const obsd_t& observation);

    // Antenna models of the PPP modes. RTKLIB has a phase center offset and
    // variation per frequency slot: they are those of the signal that each
    // slot holds, for each satellite and, in the receiver antenna, for each
    // system
    struct Satellite_Antenna
    {
        const Antex_Antenna* calibration;       // antenna of the satellite at the time of the observations
        pcv_t model;                            // offsets (x, y, z) and variations of the signal in each slot
        std::array<double, 3> reference;        // offset (x, y, z) of the reference point of the orbit
        std::array<unsigned char, NFREQ> code;  // observation code that each slot of the model was set for
        int64_t next_search_s;                  // time of the next search of a calibration
        bool has_reference;
        bool ssr_orbit;  // the reference point is the one of the SSR corrections
        bool fnav;       // the selected Galileo ephemeris uses the E1/E5a reference
    };
    struct Receiver_Antenna
    {
        pcv_t model;                            // offsets (east, north, up) and variations of the signal in each slot
        std::array<unsigned char, NFREQ> code;  // observation code that each slot of the model was set for
    };
    void load_antenna_calibrations(prcopt_t& options);
    void update_antenna_models(const obsd_t* observations, int number_of_observations);
    void update_satellite_antenna(const obsd_t& observation, int sys, int prn, const eph_t& ephemeris);
    void update_receiver_antenna(const obsd_t& observation, int sys);
    bool satellite_antenna_reference(const Antex_Antenna& calibration, int sys, bool ssr_orbit, bool fnav, std::array<double, 3>& reference) const;
    void log_antenna_message_once(const std::string& message, bool warning);

    void check_has_orbit_clock_validity(const std::map<int, Gnss_Synchro>& obs_map);

    /*!
     * Records the satellites of a system that a HAS clock full-set or subset
     * block flags as not to be used, until the end of its validity interval,
     * and lifts the flag of those with a clock correction.
     */
    void update_has_do_not_use(const Galileo_HAS_data& new_has_data, const std::string& system, bool clock_subset, uint32_t valid_until);

    /*!
     * Stores the orbit corrections of a HAS message for the satellites of a
     * system ("GPS" or "Galileo") in its mask.
     */
    void store_has_orbit_corrections(const Galileo_HAS_data& new_has_data, const std::string& system);

    /*!
     * Stores the clock full-set or subset corrections of a HAS message for
     * the satellites of a system with orbit corrections of the same Mask ID
     * and IOD Set ID.
     */
    void store_has_clock_corrections(const Galileo_HAS_data& new_has_data, const std::string& system, bool clock_subset, uint32_t valid_until);

    /*!
     * Selects the satellites that get HAS corrections in this epoch and their
     * code and phase biases. The broadcast group delays are replaced by the
     * HAS code biases, and the HAS-refined clock is only consistent with
     * bias-corrected pseudoranges (HAS SIS ICD 1.0 Sections 7.3 and 7.4), so
     * a satellite keeps its broadcast orbit, clock and group delays unless
     * every signal it contributes to the PVT solution has a code bias.
     */
    void get_has_biases(const std::map<int, Gnss_Synchro>& obs_map);

    // Signals of a satellite that get_PVT() inserts next to its corrected ephemeris
    struct Corrected_Satellite_Signals
    {
        double tow_s{};  // time of week of the observations
        uint32_t tow{};  // the same, in whole seconds
        std::vector<std::string> signals;
    };
    std::map<std::pair<char, int>, Corrected_Satellite_Signals> corrected_satellite_signals(const std::map<int, Gnss_Synchro>& obs_map) const;
    void erase_obs_corrections(char system_id, const std::vector<std::string>& signals, int prn);
    void get_current_has_obs_correction(const std::string& signal, uint32_t tow_obs, int prn, uint8_t mask_id, uint8_t iod_set_id);
    void clear_applied_has_phase_bias_discontinuity(const HAS_obs_corrections* has_correction, int prn);

    /*!
     * Inserts a GPS, QZSS or Galileo observation into its RTKLIB record. With
     * a HAS-corrected ephemeris, it also gets its HAS code and phase biases.
     * A change in the HAS corrections applied to its carrier phase since the
     * previous epoch is flagged as a cycle slip.
     */
    obsd_t insert_obs_with_has_corrections(obsd_t& rtklib_obs,
        const Gnss_Synchro& gnss_synchro,
        int week,
        int band,
        int ref_week,
        bool has_corrected_ephemeris);

    /*!
     * Substitutes a base-stream broadcast ephemeris for a satellite whose
     * navigation message the rover has not decoded yet, inserting both the
     * ephemeris and the observation. Owns the per-system week derivation.
     * The substituted ephemeris carries no HAS orbit and clock corrections,
     * so, as on the rover-decoded path, the observation gets no HAS biases.
     * Returns false when the base stream has no ephemeris for the satellite.
     */
    bool substitute_base_ephemeris(const Ntrip_Rtcm_Snapshot* fixed_base,
        int sat,
        const Gnss_Synchro& gnss_synchro,
        const std::string& band_key,
        std::vector<eph_t>& eph_data,
        int& valid_obs,
        int glo_valid_obs);
    bool has_active_has_orbit_clock(const std::string& system, int prn, uint32_t tow_obs) const;

    /*!
     * Gets the Mask ID and IOD Set ID of the HAS corrections to apply to a
     * satellite: those of its stored clock correction, if the orbit correction
     * of the same set is stored, both are valid for the observation time, and
     * the receiver has the broadcast ephemeris they refer to.
     */
    bool get_active_has_context(const std::string& system, int prn, uint32_t tow_obs, uint8_t& mask_id, uint8_t& iod_set_id) const;

    /*!
     * true if the receiver has the broadcast ephemeris (GPS LNAV, Galileo
     * I/NAV) with the issue of data that HAS corrections refer to. HAS
     * follows an update of the broadcast ephemeris with some delay, so it is
     * either the current ephemeris of the satellite or the one it replaced.
     */
    bool has_reference_ephemeris_stored(const std::string& system, int prn, uint16_t iod) const;

    /*!
     * GPS LNAV ephemeris of a satellite with a given IODE: the current one or
     * the one it replaced. Returns nullptr if there is none.
     */
    const Gps_Ephemeris* find_gps_ephemeris_issue(int prn, uint16_t iode) const;

    /*!
     * LNAV ephemeris that the HAS corrections applied to a GPS satellite in
     * the current epoch refer to. Returns nullptr if the satellite has no HAS
     * corrections, or that ephemeris is too old for the observation time.
     */
    const Gps_Ephemeris* select_gps_has_ephemeris(int prn, uint32_t observation_tow) const;

    /*!
     * Stored orbit correction of a satellite for a Mask ID and IOD Set ID,
     * either the latest received or the one it superseded. Returns nullptr
     * if there is none.
     */
    const HAS_orbit_corrections* find_has_orbit_correction(const std::string& system, int prn, uint8_t mask_id, uint8_t iod_set_id) const;

    void reset_relative_filter();

    std::vector<obsd_t> d_obs_data = std::vector<obsd_t>(MAXOBS * 2);
    // per-epoch scratch of prepare_fixed_base_observations(); members so
    // their capacity is reused across epochs
    std::vector<obsd_t> d_fixed_base_rover_scratch;
    std::vector<obsd_t> d_fixed_base_base_scratch;
    std::array<double, 4> d_dop{};
    std::map<int, int> d_rtklib_freq_index;
    // NTRIP fixed-base second-band slots, resolved once from the signal
    // table and the construction-time channel set (the table scan is not
    // for the per-observation path)
    int d_ntrip_second_band_slot_gps = 1;
    int d_ntrip_second_band_slot_gal = 2;
    int d_ntrip_second_band_slot_bds = 2;
    std::map<std::string, int> d_rtklib_band_index;

    std::map<std::string, std::map<int, HAS_orbit_corrections>> d_has_orbit_corrections_store_map;  // first key is system, second key is PRN
    std::map<std::string, std::map<int, HAS_clock_corrections>> d_has_clock_corrections_store_map;  // first key is system, second key is PRN
    // Orbit corrections and biases superseded by those of another Mask ID or
    // IOD Set ID. The clock corrections of a new set come in a later message
    // than its orbit corrections and biases, and corrections can be related
    // only within the same set (HAS SIS ICD 1.0 Section 7.6.1), so the
    // superseded set stays in use, within its validity intervals, until then.
    std::map<std::string, std::map<int, HAS_orbit_corrections>> d_has_orbit_corrections_previous_store_map;  // first key is system, second key is PRN
    std::map<std::string, std::map<int, HAS_bias_corrections>> d_has_code_bias_previous_store_map;           // first key is signal, second key is PRN
    std::map<std::string, std::map<int, HAS_bias_corrections>> d_has_phase_bias_previous_store_map;          // first key is signal, second key is PRN
    struct Has_Do_Not_Use_Interval
    {
        uint32_t valid_from{};
        uint32_t valid_until{};
    };
    // Validity intervals of the messages that flagged each satellite as not to be
    // used. Observations can precede the latest message, so each message keeps
    // its own interval until the observations have passed it. First key is
    // system, second key is PRN.
    std::map<std::string, std::map<int, std::vector<Has_Do_Not_Use_Interval>>> d_has_satellite_do_not_use_intervals;
    static void prune_has_do_not_use_intervals(std::vector<Has_Do_Not_Use_Interval>& intervals, uint32_t tow_obs);

    std::map<std::string, std::map<int, HAS_bias_corrections>> d_has_code_bias_store_map;         // first key is signal, second key is PRN
    std::map<std::string, std::map<int, HAS_bias_corrections>> d_has_phase_bias_store_map;        // first key is signal, second key is PRN
    std::map<std::string, std::map<int, uint8_t>> d_has_phase_discontinuity_indicator_store_map;  // first key is signal, second key is PRN
    std::map<std::string, std::map<int, bool>> d_has_phase_bias_discontinuity_map;                // first key is signal, second key is PRN

    std::map<std::string, std::map<int, HAS_obs_corrections>> d_has_obs_corr_map;  // first key is signal, second key is PRN

    // HAS corrections applied to each carrier phase in the previous epoch. Kept
    // across clear_has_corrections(), since dropping them is also a step
    HAS_carrier_continuity d_has_carrier_continuity;

    // Orbit and clock corrections of the satellites selected by get_has_biases() in the current epoch
    std::map<std::string, std::map<int, HAS_orbit_corrections>> d_has_orbit_corrections_applied_map;  // first key is system, second key is PRN
    std::map<std::string, std::map<int, HAS_clock_corrections>> d_has_clock_corrections_applied_map;  // first key is system, second key is PRN

    // Whether a Galileo I/NAV ephemeris was decoded from bits verified by OSNMA
    std::function<bool(const Galileo_Ephemeris&)> d_is_verified_by_osnma;

    std::string d_dump_filename;
    std::string d_excluded_satellites_logged;
    std::ofstream d_dump_file;
    rtk_t d_rtk{};
    Sbas_Rtklib_Corrections d_sbas_corrections;
    nav_t d_nav_data{};
    Monitor_Pvt d_monitor_pvt{};
    Pvt_Conf d_conf;
    Pvt_Kf d_pvt_kf;
    Antex_Reader d_antex;
    Antex_Reader d_receiver_antex;
    std::vector<Satellite_Antenna> d_satellite_antennas;
    std::vector<Receiver_Antenna> d_receiver_antennas;
    std::set<std::string> d_antenna_messages;
    const Antex_Antenna* d_receiver_calibration = nullptr;
    uint32_t d_signal_enabled_flags;
    std::array<double, 3> d_fixed_base_position_ecef_m{};
    gtime_t d_fixed_base_last_observation_time{0, 0.0};
    double d_fixed_base_age_s = 0.0;
    double d_excluded_satellites_log_rx_time_s = -1.0e12;
    std::size_t d_fixed_base_common_satellites = 0;
    int d_fixed_base_station_id = -1;
    Galileo_Nav_Message_Type d_galileo_nav_message_type_for_pvt{Galileo_Nav_Message_Type::INAV};
    Rtklib_Fixed_Base_Status d_fixed_base_status = Rtklib_Fixed_Base_Status::NOT_REQUESTED;
    bool d_fixed_base_initialized = false;
    bool d_fixed_base_was_applied = false;
    bool d_duplicated_rover_observations_logged = false;
    bool d_observation_limit_logged = false;
    bool d_solution_attempted = false;
    bool d_log_exclusions_only_without_solution = false;
    // Satellites (RTKLIB satellite number - 1) whose orbit and clock carry HAS
    // corrections in the last solution, and how many of them it used
    std::array<bool, MAXSAT> d_has_corrected_satellite{};
    uint8_t d_has_corrected_satellites_used{};
    bool d_time_offset_referenced{};
    bool d_time_offset_ref_gps_clock{};  // reference: the GPS clock state (dtr[0])
    bool d_time_offset_ref_galileo{};    // reference: the Galileo clock (dtr[0] + dtr[2])
    bool d_flag_dump_enabled;
    bool d_flag_dump_mat_enabled;
};


/** \} */
/** \} */
#endif  // GNSS_SDR_RTKLIB_SOLVER_H
