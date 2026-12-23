/*!
 * \file rtklib_pntpos_test.cc
 * \brief Unit tests for the RTKLIB single point positioning with many observations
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

#include "rtklib.h"
#include "rtklib_pntpos.h"
#include "rtklib_rtkcmn.h"
#include <gtest/gtest.h>
#include <cmath>
#include <vector>


TEST(RtklibPntposTest, ValsolChiSquareThresholdCoversManyDegreesOfFreedom)
{
    // The chi-square table has 300 entries, the threshold is approximated
    // beyond it. The exact thresholds (alpha=0.001) for 120, 200 and 400
    // degrees of freedom are 173.6, 267.5 and 493.1.
    constexpr int NS = 10;
    constexpr int NX = 8;
    std::vector<double> azel(2 * NS);
    std::vector<int> vsat(NS, 1);
    for (int i = 0; i < NS; i++)
        {
            azel[2 * i] = 2.0 * M_PI * i / NS;
            azel[2 * i + 1] = (i % 2 == 0 ? 0.6 : 1.2);
        }
    prcopt_t opt{};
    opt.elmin = 5.0 * M_PI / 180.0;
    opt.maxgdop = 30.0;

    const int dofs[] = {120, 200, 400};
    const double thresholds[] = {173.6, 267.5, 493.1};
    for (int k = 0; k < 3; k++)
        {
            SCOPED_TRACE(dofs[k]);
            const int nv = dofs[k] + NX;
            std::vector<double> v(nv, 0.0);
            char msg[128] = {0};

            v[0] = std::sqrt(0.97 * thresholds[k]);
            EXPECT_EQ(valsol(azel.data(), vsat.data(), NS, &opt, v.data(), nv, NX, msg), 1) << msg;
            v[0] = std::sqrt(1.03 * thresholds[k]);
            EXPECT_EQ(valsol(azel.data(), vsat.data(), NS, &opt, v.data(), nv, NX, msg), 0);
        }
}


TEST(RtklibPntposTest, ValsolAcceptsMoreThanMaxobsSatellites)
{
    // More satellites than MAXOBS, as with all constellations tracked at once.
    // The azimuth/elevation scratch array of valsol() used to hold MAXOBS entries.
    constexpr int N = 2 * MAXOBS + 8;
    std::vector<double> azel(2 * N);
    std::vector<int> vsat(N, 1);
    for (int i = 0; i < N; i++)
        {
            azel[2 * i] = 2.0 * M_PI * i / N;
            azel[2 * i + 1] = (i % 2 == 0 ? 0.6 : 1.2);
        }
    prcopt_t opt{};
    opt.elmin = 5.0 * M_PI / 180.0;
    opt.maxgdop = 30.0;
    const std::vector<double> v(N, 0.0);
    char msg[128] = {0};

    EXPECT_EQ(valsol(azel.data(), vsat.data(), N, &opt, v.data(), N, 8, msg), 1) << msg;
}


TEST(RtklibPntposTest, PntposHandlesMoreThanMaxobsObservations)
{
    // Without navigation data no satellite is usable: the call must fail
    // gracefully and must not touch memory beyond its per-observation arrays.
    constexpr int N = 2 * MAXOBS + 8;
    std::vector<obsd_t> obs(N);
    for (int i = 0; i < N; i++)
        {
            obs[i] = obsd_t{};
            obs[i].sat = 1 + (i % 30);
            obs[i].code[0] = CODE_L1C;
            obs[i].P[0] = 22000000.0 + 1000.0 * i;
        }
    nav_t nav{};
    prcopt_t opt{};
    sol_t sol{};
    std::vector<double> azel(2 * N, 0.0);
    char msg[128] = {0};

    EXPECT_EQ(pntpos(obs.data(), N, &nav, &opt, &sol, azel.data(), nullptr, msg), 0);
}


TEST(RtklibPntposTest, RaimFdeRefersExcludedSatelliteToFinalPosition)
{
    // Eight GPS satellites seen from a known position. One pseudorange is
    // 300 km too long, so the solution with every satellite is rejected and
    // RAIM FDE leaves that satellite out.
    const int N = 8;
    const int FAULTY = 2;
    const double az_deg[N] = {10.0, 55.0, 100.0, 145.0, 190.0, 235.0, 280.0, 325.0};
    const double el_deg[N] = {60.0, 20.0, 45.0, 15.0, 70.0, 30.0, 50.0, 25.0};
    const double orbit_radius = 26560000.0;

    const double pos[3] = {41.275 * D2R, 1.987 * D2R, 80.0};
    double rr[3];
    pos2ecef(pos, rr);

    std::vector<obsd_t> obs(N);
    std::vector<double> rs(6 * N, 0.0);
    const std::vector<double> dts(2 * N, 0.0);
    const std::vector<double> vare(N, 0.0);
    const std::vector<int> svh(N, 0);
    nav_t nav = nav_t();
    for (int i = 0; i < N; i++)
        {
            // Line of sight to the satellite, and the range at which it meets
            // the orbit.
            const double az = az_deg[i] * D2R;
            const double el = el_deg[i] * D2R;
            const double enu[3] = {std::sin(az) * std::cos(el), std::cos(az) * std::cos(el), std::sin(el)};
            double e[3];
            enu2ecef(pos, enu, e);
            const double b = dot(rr, e, 3);
            const double range = -b + std::sqrt(b * b - dot(rr, rr, 3) + orbit_radius * orbit_radius);
            for (int k = 0; k < 3; k++)
                {
                    rs[6 * i + k] = rr[k] + range * e[k];
                }
            obs[i].sat = satno(SYS_GPS, i + 1);
            obs[i].code[0] = CODE_L1C;
            obs[i].P[0] = geodist(&rs[6 * i], rr, e);
            nav.lam[obs[i].sat - 1][0] = LAM_CARR[0];
            nav.lam[obs[i].sat - 1][1] = LAM_CARR[1];
        }
    obs[FAULTY].P[0] += 300000.0;

    prcopt_t opt = prcopt_t();
    opt.navsys = SYS_GPS;
    opt.elmin = 5.0 * D2R;
    opt.maxgdop = 30.0;
    opt.ionoopt = IONOOPT_OFF;
    opt.tropopt = TROPOPT_OFF;

    sol_t sol = sol_t();
    std::vector<double> azel(2 * N, 0.0);
    std::vector<int> vsat(N, 0);
    std::vector<int> excl(N, EXCL_NONE);
    std::vector<double> resp(N, 0.0);
    char msg[128] = {0};

    // As in pntpos(): the solution with every satellite comes first. It is
    // rejected, and it is far enough from the receiver to move the faulty
    // satellite in the sky by more than half a degree.
    ASSERT_EQ(estpos(obs.data(), N, rs.data(), dts.data(), vare.data(), svh.data(), &nav, &opt, &sol,
                  azel.data(), vsat.data(), resp.data(), msg, excl.data()),
        0);
    EXPECT_GT(std::abs(azel[2 * FAULTY + 1] - el_deg[FAULTY] * D2R), 0.5 * D2R);

    ASSERT_EQ(raim_fde(obs.data(), N, rs.data(), dts.data(), vare.data(), svh.data(), &nav, &opt, &sol,
                  azel.data(), vsat.data(), resp.data(), msg, excl.data()),
        1)
        << msg;

    EXPECT_EQ(excl[FAULTY], EXCL_RAIM);
    EXPECT_EQ(vsat[FAULTY], 0);
    for (int k = 0; k < 3; k++)
        {
            EXPECT_NEAR(sol.rr[k], rr[k], 1e-3);
        }
    // Every satellite is reported as seen from the accepted position,
    // including the one that RAIM left out.
    for (int i = 0; i < N; i++)
        {
            SCOPED_TRACE(i);
            EXPECT_NEAR(azel[2 * i], az_deg[i] * D2R, 1e-8);
            EXPECT_NEAR(azel[2 * i + 1], el_deg[i] * D2R, 1e-8);
        }
}
