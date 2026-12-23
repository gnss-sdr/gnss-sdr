/*!
 * \file rtklib_pntpos.cc
 * \brief standard code-based positioning
 * \authors <ul>
 *          <li> 2007-2013, T. Takasu
 *          <li> 2017, Javier Arribas
 *          <li> 2017, Carles Fernandez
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
 * Copyright (C) 2017, Javier Arribas
 * Copyright (C) 2017-2023, Carles Fernandez
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-2-Clause
 * -----------------------------------------------------------------------------
 */

#if ARMA_NO_BOUND_CHECKING
#define ARMA_NO_DEBUG 1
#endif

#include "rtklib_pntpos.h"
#include "Beidou_CNAV1.h"
#include "Beidou_CNAV2.h"
#include "beidou_bdgim.h"
#include "gnss_frequencies.h"
#include "rtklib_ephemeris.h"
#include "rtklib_ionex.h"
#include "rtklib_sbas.h"
#include <armadillo>
#include <cmath>
#include <cstring>
#include <vector>

namespace
{
/* Caller buffer in rtkpos()/pntpos() is char msg[128]; not MAXSOLBUF/MAXSOLMSG. */
constexpr int PNTPOS_MSG_LEN = 128;
}  // namespace

int galileo_bgd_index(unsigned char observation_code, int sat, const nav_t *nav)
{
    int frequency = 0;
    code2obs(observation_code, &frequency);

    switch (frequency)
        {
        case 3:  // E5a
            return 0;
        case 5:  // E5b
            return 1;
        case 1:  // E1: select the BGD belonging to the ephemeris clock model.
            for (int i = 0; i < nav->n; ++i)
                {
                    if (nav->eph[i].sat == sat)
                        {
                            return nav->eph[i].code == 2 ? 0 : 1;
                        }
                }
            return -1;
        default:
            return -1;
        }
}

/* pseudorange measurement error variance ------------------------------------
 * var = fact^2*eratio^2*(a^2 + b^2/sin(el) + c^2*10^(0.1*(snr_max-snr))) +
 *       (d*rcv_std)^2   (demo5 form)                                         */
/* first frequency slot carrying a pseudorange. GNSS-SDR places single-band
   L2C/L5/E5a/B3I observations in slots 1/2 with slot 0 empty, unlike the
   upstream receivers demo5 was written for, so the SNR and receiver-stdev
   weighting terms must follow the measurement instead of hardcoding slot 0
   (an empty slot reads as SNR 0 and inflates the variance by orders of
   magnitude) */
/* rescode()'s per-system i/j band selection walks the same slots for the
   iono/TGD pairing — a change to either scan's notion of "the measured
   slot" must be mirrored there */
static int used_frequency_slot(const obsd_t *obs)
{
    for (int f = 0; f < NFREQ + NEXOBS; f++)
        {
            if (obs->P[f] != 0.0)
                {
                    return f;
                }
        }
    return 0;
}


double varerr(const prcopt_t *opt, const obsd_t *obs, double el, int sys)
{
    double fact = sysefact(sys);
    double varr;

    if (el < VARERR_MIN_EL)
        {
            el = VARERR_MIN_EL;
        }
    const int slot = used_frequency_slot(obs);
    varr = std::pow(opt->err[1], 2.0) + std::pow(opt->err[2], 2.0) / sin(el);
    if (opt->err[6] > 0.0)
        { /* SNR-dependent term */
            varr += std::pow(opt->err[6], 2.0) *
                    std::pow(10.0, 0.1 * std::max(opt->err[5] - obs->SNR[slot] * 0.25, 0.0));
        }
    varr *= std::pow(opt->eratio[0], 2.0);
    if (opt->err[7] > 0.0)
        { /* receiver-reported stdev term */
            varr += std::pow(opt->err[7] * obs->Pstd[slot], 2.0);
        }
    if (opt->ionoopt == IONOOPT_IFLC)
        {
            varr *= std::pow(3.0, 2.0); /* iono-free */
        }
    return std::pow(fact, 2.0) * varr;
}


/* get tgd parameter (m) -----------------------------------------------------*/
double gettgd(int sat, const nav_t *nav, int tgd_index)
{
    if (tgd_index < 0 || tgd_index >= 4)
        {
            return 0.0;
        }

    int i;
    for (i = 0; i < nav->n; i++)
        {
            if (nav->eph[i].sat != sat)
                {
                    continue;
                }
            return SPEED_OF_LIGHT_M_S * nav->eph[i].tgd[tgd_index];
        }
    return 0.0;
}


double gettgd(int sat, const nav_t *nav)
{
    return gettgd(sat, nav, static_cast<int>(0));
}


/* get tgd parameter (m) -----------------------------------------------------
 * GPS/QZS/GAL: return c·tgd[0] from the first matching ephemeris (classic RTKLIB).
 * BDS DNAV (eph.code!=BDS_EPH_SOURCE_CNAV1): tgd[0]=TGD1 (B1I vs B3I timing reference)
 * BDS CNAV1 (eph.code==BDS_EPH_SOURCE_CNAV1), stored by eph_to_rtklib(Beidou_Cnav1_Ephemeris):
 *   tgd[0]=TGD_B1Cp, tgd[1]=TGD_B2ap, tgd[2]=ISC_B1Cd  (ICD B1C §7.6)
 * BDS CNAV2 (eph.code==BDS_EPH_SOURCE_CNAV2):
 *   tgd[1]=TGD_B2ap, tgd[2]=ISC_B2ad  (ICD B2a). B2a data: TGD_B2ap+ISC_B2ad.
 * BDS user algorithm (applied in prange as PC = P - c·Δt_TGD):
 *   B1C pilot/combined CODE_L1P/L1X: (Δtsv)_B1Cp = Δtsv - TGD_B1Cp → (7-4)
 *   B1C data CODE_L1D: (Δtsv)_B1Cd = Δtsv - TGD_B1Cp - ISC_B1Cd   → (7-5)
 *   B1I (CODE_L2I/L1I): use DNAV TGD1; B3I skips TGD in prange.
 * CODE_L1P is also GPS/GLO L1P — CNAV1 matching is SYS_BDS only.
 * No DNAV↔CNAV1 TGD fallback (TGD1 vs TGD_B1Cp).
 *-----------------------------------------------------------------------------*/
double gettgd_bds_by_obs_code(int sat, const nav_t *nav, unsigned char obs_code)
{
    int i;
    int prn = 0;
    const int sys = satsys(sat, &prn);
    const int is_b1c_obs = is_bds_b1c_code(obs_code) ? 1 : 0;
    if (sys == SYS_BDS && (obs_code == CODE_L6I || obs_code == CODE_L6Q))
        {
            return 0.0;  // B3I is the broadcast clock reference.
        }

    for (i = 0; i < nav->n; i++)
        {
            if (nav->eph[i].sat != sat)
                {
                    continue;
                }

            if (sys == SYS_BDS)
                {
                    const int is_cnav1 = (nav->eph[i].code == BDS_EPH_SOURCE_CNAV1) ? 1 : 0;
                    const int is_cnav2 = (nav->eph[i].code == BDS_EPH_SOURCE_CNAV2) ? 1 : 0;
                    const int is_b2a_obs = is_bds_b2a_code(obs_code) ? 1 : 0;
                    /* B1C obs ↔ CNAV1 eph; B2a obs ↔ CNAV2 eph; B1I/other ↔ DNAV eph */
                    if (is_b1c_obs)
                        {
                            if (!is_cnav1)
                                {
                                    continue;
                                }
                        }
                    else if (is_b2a_obs)
                        {
                            if (!is_cnav2)
                                {
                                    continue;
                                }
                        }
                    else if (is_cnav1 || is_cnav2)
                        {
                            continue;
                        }
                    double tgd_s = nav->eph[i].tgd[0];
                    if (is_cnav1 && obs_code == CODE_L1D)
                        {
                            tgd_s += nav->eph[i].tgd[2];
                        }
                    if (is_cnav2 && is_b2a_obs)
                        {
                            tgd_s = nav->eph[i].tgd[1]; /* TGD_B2ap */
                            if (obs_code == CODE_L5D)
                                {
                                    tgd_s += nav->eph[i].tgd[2]; /* ISC_B2ad */
                                }
                        }
                    return SPEED_OF_LIGHT_M_S * tgd_s;
                }

            /* GPS/GAL/QZS/... : first ephemeris for this sat */
            return SPEED_OF_LIGHT_M_S * nav->eph[i].tgd[0];
        }
    return 0.0;
}

/* get isc parameter (m) -----------------------------------------------------*/
double getiscl1(int sat, const nav_t *nav)
{
    for (int i = 0; i < nav->n; i++)
        {
            if (nav->eph[i].sat != sat)
                {
                    continue;
                }
            return SPEED_OF_LIGHT_M_S * nav->eph[i].isc[0];
        }
    return 0.0;
}

double getiscl2(int sat, const nav_t *nav)
{
    for (int i = 0; i < nav->n; i++)
        {
            if (nav->eph[i].sat != sat)
                {
                    continue;
                }
            return SPEED_OF_LIGHT_M_S * nav->eph[i].isc[1];
        }
    return 0.0;
}

double getiscl5i(int sat, const nav_t *nav)
{
    for (int i = 0; i < nav->n; i++)
        {
            if (nav->eph[i].sat != sat)
                {
                    continue;
                }
            return SPEED_OF_LIGHT_M_S * nav->eph[i].isc[2];
        }
    return 0.0;
}

double getiscl5q(int sat, const nav_t *nav)
{
    for (int i = 0; i < nav->n; i++)
        {
            if (nav->eph[i].sat != sat)
                {
                    continue;
                }
            return SPEED_OF_LIGHT_M_S * nav->eph[i].isc[3];
        }
    return 0.0;
}

/* band pair read by prange() for a satellite --------------------------------*/
void prange_band_pair(const obsd_t *obs, int *i, int *j)
{
    *i = 0;
    *j = 1;
    const int sys = satsys(obs->sat, nullptr);

    /* L1-L2 for GPS/GLO/QZS, L1-L5 for GAL/SBS;
     * BDS: select from the measured bands, preferring B2a as the IF partner. */
    if (sys == SYS_GAL || sys == SYS_SBS)
        {
            *j = 2;
        }
    else if (sys == SYS_BDS)
        {
            bds_observation_slots(obs, i, j);
        }
    else if (sys == SYS_GPS || sys == SYS_GLO || sys == SYS_QZS)
        {
            if (obs->code[1] != CODE_NONE)
                {
                    *j = 1;
                }
            else if (obs->code[2] != CODE_NONE)
                {
                    *j = 2;
                }
        }
}

/* psendorange with code bias correction -------------------------------------
 * iono_scale (O) is the multiplier the caller must apply to the ionospheric
 * delay expressed at the first band of prange_band_pair() so that it is
 * consistent with the returned pseudorange: 1.0 when that band is measured,
 * (f_first/f_second)^2 when only the second band is, 0.0 for ionosphere-free
 * combinations  */
double prange(const obsd_t *obs, const nav_t *nav, const double *azel,
    int iter, const prcopt_t *opt, double *var, double *iono_scale)
{
    const double *lam = nav->lam[obs->sat - 1];
    double PC = 0.0;
    double P1 = 0.0;
    double P2 = 0.0;
    double P1_P2 = 0.0;
    double P1_C1 = 0.0;
    double P2_C2 = 0.0;
    bool uses_galileo_bgd = false;
    // Intersignal corrections (m). See GPS IS-200 CNAV message
    double ISCl1 = 0.0;
    double ISCl2 = 0.0;
    double ISCl5i = 0.0;
    double ISCl5q = 0.0;
    double gamma_ = 0.0;
    int i = 0;
    int j = 1;
    int sys = satsys(obs->sat, nullptr);
    *var = 0.0;
    *iono_scale = 1.0;

    if (sys == SYS_NONE)
        {
            trace(4, "prange: satsys NULL\n");
            return 0.0;
        }

    prange_band_pair(obs, &i, &j);

    if (lam[i] == 0.0 || lam[j] == 0.0)
        {
            trace(4, "prange: NFREQ<2||lam[i]==0.0||lam[j]==0.0\n");
            printf("i: %d j:%d, lam[i]: %f lam[j] %f\n", i, j, lam[i], lam[j]);
            return 0.0;
        }

    /* test snr mask on the band that actually carries a measurement: for the
       single-band second-slot cases (GPS L2C/L5-only, Galileo E5a-only, BDS
       B3I-only) the first band is empty and obs->SNR[i] reads 0, which would
       mask the satellite out at any nonzero threshold */
    const int snr_slot = obs->code[i] != CODE_NONE ? i : j;
    if (iter > 0)
        {
            if (testsnr(0, snr_slot, azel[1], obs->SNR[snr_slot] * 0.25, &opt->snrmask))
                {
                    trace(4, "snr mask: %s sat=%2d el=%.1f snr=%.1f\n",
                        time_str(obs->time, 0), obs->sat, azel[1] * R2D, obs->SNR[snr_slot] * 0.25);
                    return 0.0;
                }
            if (opt->ionoopt == IONOOPT_IFLC && i != j)
                {
                    if (testsnr(0, j, azel[1], obs->SNR[j] * 0.25, &opt->snrmask))
                        {
                            trace(4, "prange: testsnr error\n");
                            return 0.0;
                        }
                }
        }
    /* fL1^2 / fL2(orL5)^2 . See IS-GPS-200, p. 103 and Galileo ICD p. 48 */
    if (sys == SYS_GPS || sys == SYS_GAL || sys == SYS_GLO || sys == SYS_BDS || sys == SYS_QZS)
        {
            gamma_ = (i == j) ? 1.0 : (std::pow(lam[j], 2.0) / std::pow(lam[i], 2.0));
        }
    P1 = obs->P[i];
    P2 = (i == j) ? 0.0 : obs->P[j];
    P1_P2 = nav->cbias[obs->sat - 1][0];
    P1_C1 = nav->cbias[obs->sat - 1][1];
    P2_C2 = nav->cbias[obs->sat - 1][2];

    /* a P1-P2 DCB from an external file (readdcb/IONEX) is a raw
       c*(t_L1P - t_L2P); convert it to the c*TGD convention assumed by every
       form below: TGD = DCB / (1 - gamma12), gamma12 = (f_L1/f_L2)^2, always
       from the L1/L2 pair regardless of the observed bands. P1-P2 DCB
       products cover GPS, GLONASS and QZSS; other systems keep the
       broadcast-ephemeris path */
    if (P1_P2 != 0.0 && (sys == SYS_GPS || sys == SYS_QZS || sys == SYS_GLO))
        {
            if (lam[0] > 0.0 && lam[1] > 0.0 && lam[0] != lam[1])
                {
                    const double gamma12 = std::pow(lam[1], 2.0) / std::pow(lam[0], 2.0);
                    P1_P2 /= (1.0 - gamma12);
                }
            else
                {
                    /* cannot convert: ignore the DCB, fall back to broadcast TGD */
                    P1_P2 = 0.0;
                }
        }

    /* if no P1-P2 DCB, use TGD instead */
    if (P1_P2 == 0.0)
        {
            if (sys == SYS_BDS)
                {
                    P1_P2 = gettgd_bds_by_obs_code(obs->sat, nav, obs->code[i]);
                }
            else
                {
                    int tgd_index = 0;
                    if (sys == SYS_GAL)
                        {
                            /* the BGD belongs to the band the returned range is
                               referenced to: the first band whenever it carries a
                               measurement, the second band only when it is alone */
                            const unsigned char observation_code = obs->code[i] != CODE_NONE ? obs->code[i] : obs->code[j];
                            tgd_index = galileo_bgd_index(observation_code, obs->sat, nav);
                            uses_galileo_bgd = tgd_index >= 0;
                        }
                    P1_P2 = gettgd(obs->sat, nav, tgd_index);
                }
        }

    if (sys == SYS_GPS || sys == SYS_QZS)
        {
            ISCl1 = getiscl1(obs->sat, nav);
            ISCl2 = getiscl2(obs->sat, nav);
            ISCl5i = getiscl5i(obs->sat, nav);
            ISCl5q = getiscl5q(obs->sat, nav);
        }

    // CHECK IF IT IS STILL NEEDED
    if (opt->ionoopt == IONOOPT_IFLC)
        {
            /* dual-frequency */
            if (P1 == 0.0 || P2 == 0.0 || i == j)
                {
                    return 0.0;
                }
            if (obs->code[i] == CODE_L1C)
                {
                    P1 += P1_C1;
                } /* C1->P1 */
            if (obs->code[j] == CODE_L2C)
                {
                    P2 += P2_C2;
                } /* C2->P2 */

            /* iono-free combination */
            if (sys == SYS_BDS)
                {
                    /* DNAV/B-CNAV clocks use B3I as their delay reference.
                       Correct each signal with its own navigation-message bias
                       before combining (BDS B2a SIS ICD, section 7.6). */
                    P1 -= P1_P2;
                    P2 -= gettgd_bds_by_obs_code(obs->sat, nav, obs->code[j]);
                    PC = (gamma_ * P1 - P2) / (gamma_ - 1.0);
                }
            else if (sys == SYS_GPS &&
                     (obs->code[i] == CODE_L1L || obs->code[i] == CODE_L1S || obs->code[i] == CODE_L1X) &&
                     (obs->code[j] == CODE_L2S || obs->code[j] == CODE_L2L || obs->code[j] == CODE_L2X))
                {
                    /* L1C + L2C, IS-GPS-800J 3.5.3.9.2: isc[0] carries the
                       tracked L1C component's ISC. Apply both ISCs before
                       combining, then remove the common TGD correction. */
                    PC = (P2 + ISCl2 - gamma_ * (P1 + ISCl1)) / (1.0 - gamma_) - P1_P2;
                }
            else if ((sys == SYS_GPS || sys == SYS_QZS) && (obs->code[j] == CODE_L5I || obs->code[j] == CODE_L5Q || obs->code[j] == CODE_L5X))
                {
                    /* L1 C/A + L5 dual-frequency correction, IS-GPS-705 20.3.3.3.1.2.2:
                       the gamma-weighted L1 term carries ISC_L1CA, not ISC_L5I5 */
                    PC = (P2 + (obs->code[j] == CODE_L5Q ? ISCl5q : ISCl5i) - gamma_ * (P1 + ISCl1)) / (1.0 - gamma_) - P1_P2;
                }
            else
                {
                    PC = (gamma_ * P1 - P2) / (gamma_ - 1.0);
                }
            *iono_scale = 0.0;
        }
    else
        {
            /* single-frequency: the iono model selected by the user applies to
            every satellite of a system, so a second band present in the
            record is never combined here (that is IONOOPT_IFLC's job). The
            first band is used alone whenever it carries a measurement; the
            second band is used alone only when the first one is missing.
            Combining per satellite would mix two clock references within
            one system as soon as any satellite lacks the second band, and
            would also fold the receiver's uncalibrated inter-band delay
            into the solution. */
            if (obs->code[i] == CODE_NONE && (i == j || obs->code[j] == CODE_NONE))
                {
                    return 0.0;
                }

            if (obs->code[i] != CODE_NONE)
                {
                    if (sys == SYS_BDS && (obs->code[i] == CODE_L6I || obs->code[i] == CODE_L6Q))
                        {
                            /* B3I is the DNAV timing reference; no TGD1 applied */
                            PC = P1;
                        }
                    else if ((sys == SYS_GPS || sys == SYS_QZS) &&
                             (obs->code[i] == CODE_L1L || obs->code[i] == CODE_L1S || obs->code[i] == CODE_L1X))
                        {
                            /* L1C single frequency, IS-GPS-800J 3.5.3.9.1:
                               (dt_SV)L1CP = dt_SV - TGD + ISC_L1CP */
                            PC = P1 - P1_P2 + ISCl1;
                        }
                    else
                        {
                            P1 += P1_C1; /* C1->P1 */
                            PC = P1 - P1_P2;
                        }
                }
            else if (obs->code[i] == CODE_NONE && obs->code[j] != CODE_NONE)
                {
                    /* single-band measurement on the second band: the iono
                       delay at the first band must be scaled by
                       (f_first/f_second)^2 */
                    if (gamma_ > 0.0)
                        {
                            *iono_scale = gamma_;
                        }
                    if (sys == SYS_GPS || sys == SYS_QZS)
                        {
                            P2 += P2_C2;                   // C2->P2
                            if (obs->code[j] == CODE_L2S)  // L2 single freq.
                                {
                                    PC = P2 - P1_P2 + ISCl2;
                                }
                            else if ((obs->code[j] == CODE_L5I || obs->code[j] == CODE_L5Q || obs->code[j] == CODE_L5X))  // L5 single freq.
                                {
                                    PC = P2 - P1_P2 + (obs->code[j] == CODE_L5Q ? ISCl5q : ISCl5i);
                                }
                        }
                    if (sys == SYS_BDS)
                        {
                            P2 += P2_C2; /* C2->P2 */
                            PC = P2;     // no tgd corrections for B3I
                        }
                    else if (sys == SYS_GAL)
                        {
                            P2 += P2_C2; /* C2->P2 */
                            // Galileo OS SIS ICD, Eq. 19: E5a/E5b uses
                            // (f_E1/f_E5)^2 times its corresponding BGD. Slot 0
                            // does not hold E1 in GPS L5 + Galileo E5b receivers,
                            // so gamma_ cannot be used here.
                            const double gamma_e1 = std::pow(lam[j] / LAM_CARR[0], 2.0);
                            PC = uses_galileo_bgd ? P2 - gamma_e1 * P1_P2 : P2 - gamma_e1 * P1_P2 / (1.0 - gamma_e1);
                        }
                    else if (sys == SYS_GLO)
                        {
                            P2 += P2_C2; /* C2->P2 */
                            /* P1_P2 was normalized to its TGD-equivalent value
                               above, so apply the GLONASS L2 frequency factor
                               without dividing by (1.0 - gamma_) again. */
                            PC = P2 - gamma_ * P1_P2;
                        }
                }
        }
    if (opt->sateph == EPHOPT_SBAS)
        {
            PC -= P1_C1;
        } /* sbas clock based C1 */
    *var = std::pow(ERR_CBIAS, 2.0);
    return PC;
}


/* pseudorange of a frequency slot with code bias correction -------------------
 * The pseudorange of one frequency slot of an observation record, with the group
 * delay corrections that prange() applies to a satellite observed in that slot
 * alone. A slot that prange() does not read (the second one of Galileo) has no
 * correction in the navigation message and is returned as measured.
 * return : pseudorange (m) (0.0: no measurement)
 *-----------------------------------------------------------------------------*/
double prange_slot(const obsd_t *obs, int slot, const nav_t *nav, const prcopt_t *opt)
{
    if (slot < 0 || slot >= NFREQ || obs->P[slot] == 0.0 || obs->code[slot] == CODE_NONE)
        {
            return 0.0;
        }
    obsd_t single = *obs;
    for (int f = 0; f < NFREQ + NEXOBS; f++)
        {
            if (f != slot)
                {
                    single.code[f] = CODE_NONE;
                    single.P[f] = 0.0;
                    single.L[f] = 0.0;
                }
        }
    int i = 0;
    int j = 1;
    prange_band_pair(&single, &i, &j);
    if (i != slot && j != slot)
        {
            return obs->P[slot];
        }
    /* prange() gives the single-frequency corrections with any option but the
       iono-free combination, and needs the wavelengths of its two bands */
    if (opt->ionoopt == IONOOPT_IFLC || nav->lam[obs->sat - 1][i] == 0.0 || nav->lam[obs->sat - 1][j] == 0.0)
        {
            return 0.0;
        }
    const double azel[2] = {0.0, 0.0};
    double var = 0.0;
    double iono_scale = 1.0;
    return prange(&single, nav, azel, 0, opt, &var, &iono_scale);
}


/* ionospheric correction ------------------------------------------------------
 * compute ionospheric correction
 * args   : gtime_t time     I   time
 *          nav_t  *nav      I   navigation data
 *          int    sat       I   satellite number
 *          double *pos      I   receiver position {lat,lon,h} (rad|m)
 *          double *azel     I   azimuth/elevation angle {az,el} (rad)
 *          int    ionoopt   I   ionospheric correction option (IONOOPT_???)
 *          double *ion      O   ionospheric delay (L1) (m)
 *          double *var      O   ionospheric delay (L1) variance (m^2)
 * return : status(1:ok,0:error)
 *-----------------------------------------------------------------------------*/
int ionocorr(gtime_t time, const nav_t *nav, int sat, const double *pos,
    const double *azel, int ionoopt, double *ion, double *var, unsigned char obs_code)
{
    trace(4, "ionocorr: time=%s opt=%d sat=%2d pos=%.3f %.3f azel=%.3f %.3f\n",
        time_str(time, 3), ionoopt, sat, pos[0] * R2D, pos[1] * R2D, azel[0] * R2D,
        azel[1] * R2D);

    /* broadcast model */
    if (ionoopt == IONOOPT_BRDC)
        {
            const int sys = satsys(sat, nullptr);
            if (sys == SYS_BDS)
                {
                    /* B1C (CODE_L1D/L1P/L1X) uses BDGIM at FREQ1; B1I/B3I use DNAV Klobuchar */
                    const bool is_b1c = is_bds_b1c_code(obs_code);
                    if (is_b1c && nav->ion_bdgim_valid)
                        {
                            const double ep0[] = {2000, 1, 1, 12, 0, 0};
                            const double mjd = 51544.5 + timediff(gpst2utc(time), epoch2time(ep0)) / 86400.0;
                            *ion = beidou_bdgim_delay_m(mjd, pos[0], pos[1], azel[0], azel[1],
                                nav->ion_bdgim, FREQ1);
                            *var = std::pow(*ion * ERR_BRDCI, 2.0);
                            return 1;
                        }
                    if (norm_rtk(nav->ion_cmp, 8) > 0.0)
                        {
                            /* BDS Klobuchar coefficients are referenced to B1I.
                               Express the result at GPS L1 because rescode()
                               rescales the delay to the observed carrier. */
                            const double ref_freq_scale = std::pow(FREQ1_BDS / FREQ1, 2.0);
                            *ion = ionmodel(time, nav->ion_cmp, pos, azel) * ref_freq_scale;
                            *var = std::pow(*ion * ERR_BRDCI, 2.0);
                            return 1;
                        }
                }
            *ion = ionmodel(time, nav->ion_gps, pos, azel);
            *var = std::pow(*ion * ERR_BRDCI, 2.0);
            return 1;
        }
    /* sbas ionosphere model */
    if (ionoopt == IONOOPT_SBAS)
        {
            return sbsioncorr(time, nav, pos, azel, ion, var);
        }
    /* ionex tec model */
    if (ionoopt == IONOOPT_TEC)
        {
            return iontec(time, nav, pos, azel, 1, ion, var);
        }
    /* qzss broadcast model */
    if (ionoopt == IONOOPT_QZS && norm_rtk(nav->ion_qzs, 8) > 0.0)
        {
            *ion = ionmodel(time, nav->ion_qzs, pos, azel);
            *var = std::pow(*ion * ERR_BRDCI, 2.0);
            return 1;
        }
    /* lex ionosphere model */
    // if (ionoopt == IONOOPT_LEX) {
    //    return lexioncorr(time, nav, pos, azel, ion, var);
    // }
    *ion = 0.0;
    *var = ionoopt == IONOOPT_OFF ? std::pow(ERR_ION, 2.0) : 0.0;
    return 1;
}


/* tropospheric correction -----------------------------------------------------
 * compute tropospheric correction
 * args   : gtime_t time     I   time
 *          nav_t  *nav      I   navigation data
 *          double *pos      I   receiver position {lat,lon,h} (rad|m)
 *          double *azel     I   azimuth/elevation angle {az,el} (rad)
 *          int    tropopt   I   tropospheric correction option (TROPOPT_???)
 *          double *trp      O   tropospheric delay (m)
 *          double *var      O   tropospheric delay variance (m^2)
 * return : status(1:ok,0:error)
 *-----------------------------------------------------------------------------*/
int tropcorr(gtime_t time, const nav_t *nav __attribute__((unused)), const double *pos,
    const double *azel, int tropopt, double *trp, double *var)
{
    trace(4, "tropcorr: time=%s opt=%d pos=%.3f %.3f azel=%.3f %.3f\n",
        time_str(time, 3), tropopt, pos[0] * R2D, pos[1] * R2D, azel[0] * R2D,
        azel[1] * R2D);

    /* saastamoinen model */
    if (tropopt == TROPOPT_SAAS || tropopt == TROPOPT_EST || tropopt == TROPOPT_ESTG)
        {
            *trp = tropmodel(time, pos, azel, REL_HUMI);
            *var = std::pow(ERR_SAAS / (sin(azel[1]) + 0.1), 2.0);
            return 1;
        }
    /* sbas troposphere model */
    if (tropopt == TROPOPT_SBAS)
        {
            *trp = sbstropcorr(time, pos, azel, var);
            return 1;
        }
    /* no correction */
    *trp = 0.0;
    *var = tropopt == TROPOPT_OFF ? std::pow(ERR_TROP, 2.0) : 0.0;
    return 1;
}


/* why rescode() leaves an observation out (EXCL_???) -------------------------*/
static void set_excl(int *excl, int i, int reason)
{
    if (excl)
        {
            excl[i] = reason;
        }
}


/* pseudorange residuals -----------------------------------------------------*/
int rescode(int iter, const obsd_t *obs, int n, const double *rs,
    const double *dts, const double *vare, const int *svh,
    const nav_t *nav, const double *x, const prcopt_t *opt,
    double *v, double *H, double *var, double *azel, int *vsat,
    double *resp, int *ns, int *excl)
{
    double r;
    double dion;
    double dtrp;
    double vmeas;
    double vion;
    double vtrp;
    double rr[3];
    double pos[3];
    double dtr;
    double e[3];
    double P;
    double lam_L1;
    int i;
    int j;
    int nv = 0;
    int sys;
    int mask[5] = {0};

    trace(3, "resprng : n=%d\n", n);

    for (i = 0; i < 3; i++)
        {
            rr[i] = x[i];
        }
    dtr = x[3];

    ecef2pos(rr, pos);

    for (i = *ns = 0; i < n && i < MAXOBS; i++)
        {
            vsat[i] = 0;
            azel[i * 2] = azel[1 + i * 2] = resp[i] = 0.0;
            set_excl(excl, i, EXCL_NONE);

            if (!(sys = satsys(obs[i].sat, nullptr)))
                {
                    set_excl(excl, i, EXCL_SYS);
                    continue;
                }

            /* reject duplicated observation data */
            if (i < n - 1 && i < MAXOBS - 1 && obs[i].sat == obs[i + 1].sat)
                {
                    trace(2, "duplicated observation data %s sat=%2d\n",
                        time_str(obs[i].time, 3), obs[i].sat);
                    set_excl(excl, i, EXCL_DUP);
                    i++;
                    set_excl(excl, i, EXCL_DUP);
                    continue;
                }
            /* geometric distance/azimuth/elevation angle */
            if ((r = geodist(rs + i * 6, rr, e)) <= 0.0)
                {
                    trace(4, "geodist error\n");
                    set_excl(excl, i, EXCL_NOPOS);
                    continue;
                }
            double elaux = satazel(pos, e, azel + i * 2);
            /* Reject NaN explicitly: every comparison with NaN is false, so a NaN
             * elevation (corrupt ephemeris/almanac) would otherwise pass the
             * mask. azel is left as computed for callers that report it. */
            if (elaux < opt->elmin || !std::isfinite(elaux))
                {
                    trace(4, "satazel error. el = %lf , elmin = %lf\n", elaux, opt->elmin);
                    set_excl(excl, i, EXCL_ELEV);
                    continue;
                }
            /* psudorange with code bias correction */
            double iono_scale = 1.0;
            P = prange(obs + i, nav, azel + i * 2, iter, opt, &vmeas, &iono_scale);
            /* 0.0 is prange()'s "no valid pseudorange" sentinel; it does not
             * catch a NaN from the iono/tropo/code-bias corrections. */
            if (P == 0.0 || !std::isfinite(P))
                {
                    trace(4, "prange error\n");
                    set_excl(excl, i, EXCL_PRANGE);
                    continue;
                }

            /* excluded satellite? */
            if (satexclude(obs[i].sat, svh[i], opt))
                {
                    trace(4, "satexclude error\n");
                    /* as satexclude(): the LEX health of QZSS does not count */
                    set_excl(excl, i, (sys == SYS_QZS ? svh[i] & 0xFE : svh[i]) ? EXCL_SVH : EXCL_OPT);
                    continue;
                }

            /* ionospheric corrections — use first available observation code */
            unsigned char iono_code = CODE_NONE;
            for (j = 0; j < NFREQ; j++)
                {
                    if (obs[i].code[j] != CODE_NONE && obs[i].P[j] != 0.0)
                        {
                            iono_code = obs[i].code[j];
                            break;
                        }
                }
            if (!ionocorr(obs[i].time, nav, obs[i].sat, pos, azel + i * 2,
                    iter > 0 ? opt->ionoopt : IONOOPT_BRDC, &dion, &vion, iono_code))
                {
                    trace(4, "ionocorr error\n");
                    set_excl(excl, i, EXCL_IONO);
                    continue;
                }

            /* The modeled delay is referenced to GPS L1. Express it at the first
               band of the pair read by prange(); iono_scale then carries it to
               the band actually measured, so the two factors compose to
               (f_L1/f_measured)^2 whatever wavelength slot 0 holds. */
            int first_band = 0;
            int second_band = 0;
            prange_band_pair(obs + i, &first_band, &second_band);
            if ((lam_L1 = nav->lam[obs[i].sat - 1][first_band]) > 0.0)
                {
                    /* iono delay scales with f^-2, its variance with f^-4 */
                    const double freq_factor = std::pow(lam_L1 / LAM_CARR[0], 2.0);
                    dion *= freq_factor;
                    vion *= freq_factor * freq_factor;
                }
            /* scale the modeled iono to the measurement: band factor for
               single-band measurements, 0 for iono-free combinations */
            dion *= iono_scale;
            vion *= iono_scale * iono_scale;
            /* tropospheric corrections */
            if (!tropcorr(obs[i].time, nav, pos, azel + i * 2,
                    iter > 0 ? opt->tropopt : TROPOPT_SAAS, &dtrp, &vtrp))
                {
                    trace(4, "tropocorr error\n");
                    set_excl(excl, i, EXCL_TROPO);
                    continue;
                }
            /* pseudorange residual */
            v[nv] = P - (r + dtr - SPEED_OF_LIGHT_M_S * dts[i * 2] + dion + dtrp);

            /* design matrix */
            for (j = 0; j < NX; j++)
                {
                    H[j + nv * NX] = j < 3 ? -e[j] : (j == 3 ? 1.0 : 0.0);
                }

            /* time system and receiver bias offset correction */
            if (sys == SYS_GLO)
                {
                    v[nv] -= x[4];
                    H[4 + nv * NX] = 1.0;
                    mask[1] = 1;
                }
            else if (sys == SYS_GAL)
                {
                    v[nv] -= x[5];
                    H[5 + nv * NX] = 1.0;
                    mask[2] = 1;
                }
            else if (sys == SYS_BDS)
                {
                    v[nv] -= x[6];
                    H[6 + nv * NX] = 1.0;
                    mask[3] = 1;
                }
            else if (sys == SYS_QZS && opt->estqzsisb)
                {
                    v[nv] -= x[7];
                    H[7 + nv * NX] = 1.0;
                    mask[4] = 1;
                }
            else
                {
                    /* GPS and SBS; also QZS sharing the GPS clock unless
                       PVT.estimate_qzss_isb is enabled */
                    mask[0] = 1;
                }

            vsat[i] = 1;
            resp[i] = v[nv];
            (*ns)++;

            /* error variance */
            const double vmeasure = varerr(opt, &obs[i], azel[1 + i * 2], sys);
            var[nv++] = vmeasure + vare[i] + vmeas + vion + vtrp;

            trace(4, "sat=%2d azel=%5.1f %4.1f res=%7.3f sig=%5.3f\n", obs[i].sat,
                azel[i * 2] * R2D, azel[1 + i * 2] * R2D, resp[i], sqrt(var[nv - 1]));
        }
    /* constraint to avoid rank-deficient */
    for (i = 0; i < 5; i++)
        {
            if (mask[i])
                {
                    continue;
                }
            v[nv] = 0.0;
            for (j = 0; j < NX; j++)
                {
                    H[j + nv * NX] = j == i + 3 ? 1.0 : 0.0;
                }
            var[nv++] = 0.01;
        }
    return nv;
}


/* chi-square threshold (alpha=0.001) ------------------------------------------
 * tabulated up to 100 degrees of freedom, Wilson-Hilferty approximation beyond
 * (within 0.06 of the exact quantile) */
static double chisqr_threshold(int dof)
{
    const int table_size = static_cast<int>(sizeof(CHISQR) / sizeof(CHISQR[0]));
    if (dof <= table_size)
        {
            return CHISQR[dof - 1];
        }
    const double z = 3.090232306167813; /* standard normal quantile for 1 - alpha */
    const double a = 2.0 / (9.0 * dof);
    const double t = 1.0 - a + z * std::sqrt(a);
    return dof * t * t * t;
}


/* validate solution ---------------------------------------------------------*/
int valsol(const double *azel, const int *vsat, int n,
    const prcopt_t *opt, const double *v, int nv, int nx,
    char *msg)
{
    double azels[MAXOBS * 2] = {0};
    double dop[4];
    double vv;
    int i;
    int ns;

    trace(3, "valsol  : n=%d nv=%d\n", n, nv);

    /* chi-square validation of residuals */
    vv = dot(v, v, nv);
    if (nv > nx)
        {
            const double cs = chisqr_threshold(nv - nx);
            if (vv > cs)
                {
                    std::snprintf(msg, PNTPOS_MSG_LEN, "chi-square error nv=%d vv=%.1f cs=%.1f", nv, vv, cs);
                    return 0;
                }
        }
    /* large gdop check. rescode() flags the first MAXOBS observations only,
       which is also what azels[] holds */
    for (i = ns = 0; i < n && i < MAXOBS; i++)
        {
            if (!vsat[i])
                {
                    continue;
                }
            azels[ns * 2] = azel[i * 2];
            azels[1 + ns * 2] = azel[1 + i * 2];
            ns++;
        }
    dops(ns, azels, opt->elmin, dop);
    if (dop[0] <= 0.0 || dop[0] > opt->maxgdop)
        {
            std::snprintf(msg, PNTPOS_MSG_LEN, "gdop error nv=%d gdop=%.1f", nv, dop[0]);
            return 0;
        }
    return 1;
}


// Lorentz inner product
double lorentz(const arma::vec &x, const arma::vec &y)
{
    double p = x(0) * y(0) + x(1) * y(1) + x(2) * y(2) - x(3) * y(3);
    return p;
}


// Bancroft method (see https://gssc.esa.int/navipedia/index.php/Bancroft_Method)
// without travel time rotation
arma::vec rough_bancroft(const arma::mat &B_pass)
{
    const int m = B_pass.n_rows;
    arma::vec pos = arma::zeros<arma::vec>(4);
    arma::mat BBB;
    bool success;
    if (m > 4)
        {
            success = arma::pinv(BBB, B_pass);
        }
    else
        {
            success = arma::inv(BBB, B_pass);
        }
    if (!success)
        {
            return pos;
        }
    const arma::vec e = arma::ones<arma::vec>(m);
    arma::vec alpha = arma::zeros<arma::vec>(m);
    for (int i = 0; i < m; i++)
        {
            arma::vec Bi = B_pass.row(i).t();
            alpha(i) = lorentz(Bi, Bi) / 2.0;
        }
    const arma::vec BBBe = BBB * e;
    const arma::vec BBBalpha = BBB * alpha;
    const double a = lorentz(BBBe, BBBe);
    const double b = lorentz(BBBe, BBBalpha) - 1.0;
    const double c = lorentz(BBBalpha, BBBalpha);
    const double root = std::sqrt(b * b - a * c);
    arma::vec r(2);
    r(0) = (-b - root) / a;
    r(1) = (-b + root) / a;
    arma::mat possible_pos = arma::zeros<arma::mat>(4, 2);
    for (int i = 0; i < 2; i++)
        {
            possible_pos.col(i) = r(i) * BBBe + BBBalpha;
            possible_pos(3, i) = -possible_pos(3, i);
        }
    arma::vec abs_omc = arma::zeros<arma::vec>(2);
    for (int j = 0; j < m; j++)
        {
            for (int i = 0; i < 2; i++)
                {
                    const double c_dt = possible_pos(3, i);
                    const double calc = arma::norm(B_pass.row(j).head(3).t() - possible_pos.head_rows(3).col(i)) + c_dt;
                    const double omc = B_pass(j, 3) - calc;
                    abs_omc(i) += std::abs(omc);
                }
        }

    if (abs_omc(0) > abs_omc(1))
        {
            pos = possible_pos.col(1);
        }
    else
        {
            pos = possible_pos.col(0);
        }

    return pos;
}


/* estimate receiver position ------------------------------------------------*/
int estpos(const obsd_t *obs, int n, const double *rs, const double *dts,
    const double *vare, const int *svh, const nav_t *nav,
    const prcopt_t *opt, sol_t *sol, double *azel, int *vsat,
    double *resp, char *msg, int *excl)
{
    double x[NX] = {0};
    double dx[NX];
    double Q[NX * NX];
    double *v;
    double *H;
    double *var;
    double sig;
    int i;
    int j;
    int k;
    int info;
    int stat;
    int nv;
    int ns;
    char msg_aux[PNTPOS_MSG_LEN]{};

    trace(3, "estpos  : n=%d\n", n);

    v = mat(n + 5, 1);
    H = mat(NX, n + 5);
    var = mat(n + 5, 1);

    for (i = 0; i < 3; i++)
        {
            x[i] = sol->rr[i];
        }

    // Rough first estimation to initialize the algorithm
    if (opt->bancroft_init && (std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) < 0.1))
        {
            // Only satellites with a valid position, usable ephemeris and a
            // pseudorange enter the solution. satposs() leaves the position of
            // the others at zero. Pseudoranges are corrected for the satellite
            // clock offset, which is worth up to hundreds of kilometers.
            arma::mat B = arma::mat(n, 4, arma::fill::zeros);
            arma::uword nb = 0;
            for (i = 0; i < n; i++)
                {
                    if (!satsys(obs[i].sat, nullptr) || satexclude(obs[i].sat, svh[i], opt) || norm_rtk(rs + i * 6, 3) < RE_WGS84)
                        {
                            continue;
                        }
                    double pr = 0.0;
                    for (j = 0; j < NFREQ; j++)
                        {
                            if (obs[i].code[j] != CODE_NONE && obs[i].P[j] != 0.0)
                                {
                                    pr = obs[i].P[j];
                                    break;
                                }
                        }
                    if (pr == 0.0 || !std::isfinite(pr))
                        {
                            continue;
                        }
                    B(nb, 0) = rs[0 + i * 6];
                    B(nb, 1) = rs[1 + i * 6];
                    B(nb, 2) = rs[2 + i * 6];
                    B(nb, 3) = pr + SPEED_OF_LIGHT_M_S * dts[i * 2];
                    nb++;
                }
            if (nb >= 4)
                {
                    const arma::mat B_valid = B.head_rows(nb);
                    const arma::vec pos = rough_bancroft(B_valid);
                    if (pos.is_finite())
                        {
                            x[0] = pos(0);
                            x[1] = pos(1);
                            x[2] = pos(2);
                        }
                }
        }

    for (i = 0; i < MAXITR; i++)
        {
            /* pseudorange residuals */
            nv = rescode(i, obs, n, rs, dts, vare, svh, nav, x, opt, v, H, var, azel, vsat, resp, &ns, excl);

            if (nv < NX)
                {
                    std::snprintf(msg_aux, sizeof(msg_aux), "lack of valid sats ns=%d", nv);
                    break;
                }
            /* weight by variance */
            for (j = 0; j < nv; j++)
                {
                    sig = sqrt(var[j]);
                    v[j] /= sig;
                    for (k = 0; k < NX; k++)
                        {
                            H[k + j * NX] /= sig;
                        }
                }
            /* least square estimation */
            if ((info = lsq(H, v, NX, nv, dx, Q)))
                {
                    std::snprintf(msg_aux, sizeof(msg_aux), "lsq error info=%d", info);
                    break;
                }
            for (j = 0; j < NX; j++)
                {
                    x[j] += dx[j];
                }

            if (norm_rtk(dx, NX) < 1e-4)
                {
                    sol->type = 0;
                    sol->time = timeadd(obs[0].time, -x[3] / SPEED_OF_LIGHT_M_S);
                    sol->dtr[0] = x[3] / SPEED_OF_LIGHT_M_S; /* receiver clock bias (s) */
                    sol->dtr[1] = x[4] / SPEED_OF_LIGHT_M_S; /* glo-gps time offset (s) */
                    sol->dtr[2] = x[5] / SPEED_OF_LIGHT_M_S; /* gal-gps time offset (s) */
                    sol->dtr[3] = x[6] / SPEED_OF_LIGHT_M_S; /* bds-gps time offset (s) */
                    sol->dtr[4] = x[7] / SPEED_OF_LIGHT_M_S; /* qzs-gps time offset (s) */
                    for (j = 0; j < 6; j++)
                        {
                            sol->rr[j] = j < 3 ? x[j] : 0.0;
                        }
                    for (j = 0; j < 3; j++)
                        {
                            sol->qr[j] = static_cast<float>(Q[j + j * NX]);
                        }
                    sol->qr[3] = static_cast<float>(Q[1]);      /* cov xy */
                    sol->qr[4] = static_cast<float>(Q[2 + NX]); /* cov yz */
                    sol->qr[5] = static_cast<float>(Q[2]);      /* cov zx */
                    sol->ns = static_cast<unsigned char>(ns);
                    sol->age = sol->ratio = 0.0;

                    /* validate solution */
                    if ((stat = valsol(azel, vsat, n, opt, v, nv, NX, msg)))
                        {
                            sol->stat = opt->sateph == EPHOPT_SBAS ? SOLQ_SBAS : SOLQ_SINGLE;
                        }
                    free(v);
                    free(H);
                    free(var);
                    return stat;
                }
        }
    if (i >= MAXITR)
        {
            std::snprintf(msg_aux, sizeof(msg_aux), "iteration divergent i=%d", i);
        }

    free(v);
    free(H);
    free(var);
    /* Copy into caller's buffer: "msg = msg_aux" only rebinds the local pointer. */
    if (msg_aux[0] != '\0')
        {
            std::snprintf(msg, sizeof(msg_aux), "%s", msg_aux);
        }

    return 0;
}


/* raim fde (failure detection and exclution) -------------------------------*/
int raim_fde(const obsd_t *obs, int n, const double *rs,
    const double *dts, const double *vare, const int *svh,
    const nav_t *nav, const prcopt_t *opt, sol_t *sol,
    double *azel, int *vsat, double *resp, char *msg, int *excl)
{
    obsd_t *obs_e;
    sol_t sol_e = {{0, 0}, {}, {}, {}, '0', '0', '0', 0.0, 0.0, 0.0, 0.0, 0.0};
    char tstr[32];
    char msg_e[PNTPOS_MSG_LEN]{};
    double *rs_e;
    double *dts_e;
    double *vare_e;
    double *azel_e;
    double *resp_e;
    double rms_e;
    double rms = 100.0;
    int i;
    int j;
    int k;
    int nvsat;
    int stat = 0;
    int *svh_e;
    int *vsat_e;
    int *excl_e;
    int sat = 0;
    int isat = 0; /* index of the excluded observation */

    trace(3, "raim_fde: %s n=%2d\n", time_str(obs[0].time, 0), n);

    if (!(obs_e = static_cast<obsd_t *>(malloc(sizeof(obsd_t) * n))))
        {
            return 0;
        }
    rs_e = mat(6, n);
    dts_e = mat(2, n);
    vare_e = mat(1, n);
    azel_e = zeros(2, n);
    svh_e = imat(1, n);
    vsat_e = imat(1, n);
    excl_e = imat(1, n);
    resp_e = mat(1, n);

    for (i = 0; i < n; i++)
        {
            /* satellite exclution */
            for (j = k = 0; j < n; j++)
                {
                    if (j == i)
                        {
                            continue;
                        }
                    obs_e[k] = obs[j];
                    matcpy(rs_e + 6 * k, rs + 6 * j, 6, 1);
                    matcpy(dts_e + 2 * k, dts + 2 * j, 2, 1);
                    vare_e[k] = vare[j];
                    svh_e[k++] = svh[j];
                }
            /* estimate receiver position without a satellite */
            if (!estpos(obs_e, n - 1, rs_e, dts_e, vare_e, svh_e, nav, opt, &sol_e, azel_e,
                    vsat_e, resp_e, msg_e, excl_e))
                {
                    trace(3, "raim_fde: exsat=%2d (%s)\n", obs[i].sat, msg);
                    continue;
                }
            for (j = nvsat = 0, rms_e = 0.0; j < n - 1; j++)
                {
                    if (!vsat_e[j])
                        {
                            continue;
                        }
                    rms_e += std::pow(resp_e[j], 2.0);
                    nvsat++;
                }
            if (nvsat < 5)
                {
                    trace(3, "raim_fde: exsat=%2d lack of satellites nvsat=%2d\n",
                        obs[i].sat, nvsat);
                    continue;
                }
            rms_e = sqrt(rms_e / nvsat);

            trace(3, "raim_fde: exsat=%2d rms=%8.3f\n", obs[i].sat, rms_e);

            if (rms_e > rms)
                {
                    continue;
                }

            /* save result */
            for (j = k = 0; j < n; j++)
                {
                    if (j == i)
                        {
                            continue;
                        }
                    matcpy(azel + 2 * j, azel_e + 2 * k, 2, 1);
                    vsat[j] = vsat_e[k];
                    set_excl(excl, j, excl_e[k]);
                    resp[j] = resp_e[k++];
                }
            stat = 1;
            *sol = sol_e;
            sat = obs[i].sat;
            isat = i;
            rms = rms_e;
            vsat[i] = 0;
            set_excl(excl, i, EXCL_RAIM);
            std::snprintf(msg, sizeof(msg_e), "%s", msg_e);
        }
    if (stat)
        {
            /* The excluded satellite took no part in the accepted solution, so
               its azimuth and elevation still refer to a position computed
               with the faulty observation. Refer them to the accepted one. */
            double pos[3];
            double e[3];
            ecef2pos(sol->rr, pos);
            if (geodist(rs + 6 * isat, sol->rr, e) > 0.0)
                {
                    satazel(pos, e, azel + 2 * isat);
                }
            time2str(obs[0].time, tstr, 2);
            auto name = satno2id(sat);
            trace(2, "%s: %s excluded by raim\n", tstr + 11, name.data());
        }
    free(obs_e);
    free(rs_e);
    free(dts_e);
    free(vare_e);
    free(azel_e);
    free(svh_e);
    free(vsat_e);
    free(excl_e);
    free(resp_e);

    return stat;
}


/* doppler residuals ---------------------------------------------------------*/
int resdop(const obsd_t *obs, int n, const double *rs, const double *dts,
    const nav_t *nav, const double *rr, const double *x,
    const double *azel, const int *vsat, double *v, double *H)
{
    double lam;
    double rate;
    double pos[3];
    double E[9];
    double a[3];
    double e[3];
    double vs[3];
    double cosel;
    int i;
    int j;
    int nv = 0;
    int band = 0;

    trace(3, "resdop  : n=%d\n", n);

    ecef2pos(rr, pos);
    xyz2enu(pos, E);

    for (i = 0; i < n && i < MAXOBS; i++)
        {
            if (obs[i].code[0] != CODE_NONE)
                {
                    band = 0;
                }
            if (obs[i].code[1] != CODE_NONE)
                {
                    band = 1;
                }
            if (obs[i].code[2] != CODE_NONE)
                {
                    band = 2;
                }
            lam = nav->lam[obs[i].sat - 1][band];

            if (obs[i].D[band] == 0.0 || lam == 0.0 || !vsat[i] || norm_rtk(rs + 3 + i * 6, 3) <= 0.0)
                {
                    continue;
                }
            /* line-of-sight vector in ecef */
            cosel = cos(azel[1 + i * 2]);
            a[0] = sin(azel[i * 2]) * cosel;
            a[1] = cos(azel[i * 2]) * cosel;
            a[2] = sin(azel[1 + i * 2]);
            matmul("TN", 3, 1, 3, 1.0, E, a, 0.0, e);

            /* satellite velocity relative to receiver in ecef */
            for (j = 0; j < 3; j++)
                {
                    vs[j] = rs[j + 3 + i * 6] - x[j];
                }

            /* range rate with earth rotation correction */
            rate = dot(vs, e, 3) + GNSS_OMEGA_EARTH_DOT / SPEED_OF_LIGHT_M_S * (rs[4 + i * 6] * rr[0] + rs[1 + i * 6] * x[0] - rs[3 + i * 6] * rr[1] - rs[i * 6] * x[1]);

            /* doppler residual */
            v[nv] = -lam * obs[i].D[band] - (rate + x[3] - SPEED_OF_LIGHT_M_S * dts[1 + i * 2]);

            /* design matrix */
            for (j = 0; j < 4; j++)
                {
                    H[j + nv * 4] = j < 3 ? -e[j] : 1.0;
                }

            nv++;
        }
    return nv;
}


/* estimate receiver velocity ------------------------------------------------*/
void estvel(const obsd_t *obs, int n, const double *rs, const double *dts,
    const nav_t *nav, const prcopt_t *opt __attribute__((unused)), sol_t *sol,
    const double *azel, const int *vsat)
{
    double x[4] = {0};
    double dx[4];
    double Q[16];
    double *v;
    double *H;
    int i;
    int j;
    int nv;

    trace(3, "estvel  : n=%d\n", n);

    v = mat(n, 1);
    H = mat(4, n);

    for (i = 0; i < MAXITR; i++)
        {
            /* doppler residuals */
            if ((nv = resdop(obs, n, rs, dts, nav, sol->rr, x, azel, vsat, v, H)) < 4)
                {
                    break;
                }
            /* least square estimation */
            if (lsq(H, v, 4, nv, dx, Q))
                {
                    break;
                }

            for (j = 0; j < 4; j++)
                {
                    x[j] += dx[j];
                }

            if (norm_rtk(dx, 4) < 1e-6)
                {
                    for (i = 0; i < 3; i++)
                        {
                            sol->rr[i + 3] = x[i];
                        }
                    sol->dtr[5] = x[3];
                    break;
                }
        }
    free(v);
    free(H);
}


/* single-point positioning ----------------------------------------------------
 * compute receiver position, velocity, clock bias by single-point positioning
 * with pseudorange and doppler observables
 * args   : obsd_t *obs      I   observation data
 *          int    n         I   number of observation data
 *          nav_t  *nav      I   navigation data
 *          prcopt_t *opt    I   processing options
 *          sol_t  *sol      IO  solution
 *          double *azel     IO  azimuth/elevation angle (rad) (NULL: no output)
 *          ssat_t *ssat     IO  satellite status              (NULL: no output)
 *          char   *msg      O   error message for error exit
 * return : status(1:ok,0:error)
 * notes  : assuming sbas-gps, galileo-gps, qzss-gps, compass-gps time offset and
 *          receiver bias are negligible (only involving glonass-gps time offset
 *          and receiver bias)
 *-----------------------------------------------------------------------------*/
int pntpos(const obsd_t *obs, int n, const nav_t *nav,
    const prcopt_t *opt, sol_t *sol, double *azel, ssat_t *ssat,
    char *msg)
{
    prcopt_t opt_ = *opt;
    double *rs;
    double *dts;
    double *var;
    double *azel_;
    double *resp;
    int i;
    int stat;
    std::vector<int> vsat(MAXOBS, 0);
    std::vector<int> svh(MAXOBS, 0);
    std::vector<int> excl(MAXOBS, EXCL_NONE);

    sol->stat = SOLQ_NONE;

    if (n <= 0)
        {
            std::snprintf(msg, PNTPOS_MSG_LEN, "no observation data");
            return 0;
        }
    if (n > MAXOBS)
        {
            /* the satellite status arrays (vsat, svh, and azels in valsol())
               hold MAXOBS entries, and rescode() and resdop() stop there: the
               observations beyond that limit are not used */
            trace(2, "pntpos  : n=%d, only the first %d observations are used\n", n, MAXOBS);
            n = MAXOBS;
        }

    trace(3, "pntpos  : tobs=%s n=%d\n", time_str(obs[0].time, 3), n);

    sol->time = obs[0].time;
    msg[0] = '\0';

    rs = mat(6, n);
    dts = mat(2, n);
    var = mat(1, n);
    azel_ = zeros(2, n);
    resp = mat(1, n);

    if (opt_.mode != PMODE_SINGLE)
        { /* for precise positioning */
#if 0
            opt_.sateph  = EPHOPT_BRDC;
#endif
            opt_.ionoopt = IONOOPT_BRDC;
            opt_.tropopt = TROPOPT_SAAS;
        }
    /* satellite positions, velocities and clocks */
    satposs(sol->time, obs, n, nav, opt_.sateph, rs, dts, var, svh.data());

    /* estimate receiver position with pseudorange */
    stat = estpos(obs, n, rs, dts, var, svh.data(), nav, &opt_, sol, azel_, vsat.data(), resp, msg, excl.data());

    /* raim fde */
    if (!stat && n >= 6 && opt->posopt[4])
        {
            stat = raim_fde(obs, n, rs, dts, var, svh.data(), nav, &opt_, sol, azel_, vsat.data(), resp, msg, excl.data());
        }
    /* estimate receiver velocity with doppler */
    if (stat)
        {
            estvel(obs, n, rs, dts, nav, &opt_, sol, azel_, vsat.data());
        }

    if (azel)
        {
            for (i = 0; i < n * 2; i++)
                {
                    azel[i] = azel_[i];
                }
        }
    if (ssat)
        {
            for (i = 0; i < MAXSAT; i++)
                {
                    ssat[i].vs = 0;
                    ssat[i].excl = EXCL_NONE;
                    ssat[i].azel[0] = ssat[i].azel[1] = 0.0;
                    ssat[i].resp[0] = ssat[i].resc[0] = 0.0;
                    for (int j = 0; j < NFREQ; j++)
                        {
                            ssat[i].snr[j] = ssat[i].code[j] = 0;
                        }
                }
            for (i = 0; i < n; i++)
                {
                    ssat[obs[i].sat - 1].azel[0] = azel_[i * 2];
                    ssat[obs[i].sat - 1].azel[1] = azel_[1 + i * 2];
                    for (int j = 0; j < NFREQ; j++)
                        {
                            ssat[obs[i].sat - 1].snr[j] = obs[i].SNR[j];
                            ssat[obs[i].sat - 1].code[j] = obs[i].code[j];
                        }
                    if (!vsat[i])
                        {
                            ssat[obs[i].sat - 1].excl = static_cast<unsigned char>(excl[i]);
                            continue;
                        }
                    ssat[obs[i].sat - 1].vs = 1;
                    ssat[obs[i].sat - 1].resp[0] = resp[i];
                }
        }
    free(rs);
    free(dts);
    free(var);
    free(azel_);
    free(resp);
    return stat;
}
