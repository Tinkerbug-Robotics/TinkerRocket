// Host tests for the Doppler change check (exp/v9-dvcheck): its arithmetic
// (TR_RawGnssEKF/DopplerChange.h), the EKF's rows (RawGnssEKF::dopplerChange)
// and the shadow's use of them (RawGnssShadow's dv_check) -- each satellite's
// Doppler change between epochs against the IMU's velocity change along its
// line of sight, the receiver's whole change fitted out; the epoch's change
// against the IMU's with its allowances.
//
// The sky is test_raw_gnss_ekf.cpp's: ten satellites fixed in place with an
// orbit's speed, their range rates made with the Earth-rotation model the
// filter predicts with, and a receiver clock whose drift can step.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <utility>
#include <vector>

#include "DopplerChange.h"
#include "RawGnssShadow.h"
#include "RawMeas.h"
#include "ReceiverProfileApply.h"
#include "TR_RawGnssEKF.h"
#include "gnss/atmo.h"
#include "gnss/types.h"

using gnss_raw::DopplerChangeImu;
using gnss_raw::DopplerRef;
using gnss_raw::RawGnssEKF;
using gnss_raw::RawGnssEKFParams;
using gnss_raw::RawGnssShadow;
using gnss_raw::RawMeas;
using gnss_raw::RawEpoch;
namespace dvc = gnss_raw::dvc;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kC = 299792458.0;
constexpr double kOmegaE = 7.2921151467e-5;
constexpr double kG = 9.807;

struct Sat
{
    int sys, prn;
    double pos[3], vel[3], acc[3];
};

void enuToEcef(double lat, double lon, const double enu[3], double out[3])
{
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    out[0] = -so * enu[0] - sl * co * enu[1] + cl * co * enu[2];
    out[1] = co * enu[0] - sl * so * enu[1] + cl * so * enu[2];
    out[2] = cl * enu[1] + sl * enu[2];
}

void nedToEcef(double lat, double lon, const double ned[3], double out[3])
{
    const double enu[3] = {ned[1], ned[0], -ned[2]};
    enuToEcef(lat, lon, enu, out);
}

// east: every line of sight's east part times this (under 1: the sky drawn into the north-south plane)
std::vector<Sat> makeSky(const double lla[3], double east = 1.0)
{
    struct AzEl { int sys, prn; double az, el; };
    const AzEl dirs[] = {{GNSS_SYS_GPS, 3, 0, 70},   {GNSS_SYS_GPS, 8, 60, 35},   {GNSS_SYS_GPS, 14, 130, 20},
                         {GNSS_SYS_GPS, 22, 200, 50}, {GNSS_SYS_GPS, 31, 290, 25}, {GNSS_SYS_GAL, 4, 30, 15},
                         {GNSS_SYS_GAL, 11, 170, 60}, {GNSS_SYS_GAL, 26, 250, 40}, {GNSS_SYS_BDS, 23, 100, 45},
                         {GNSS_SYS_BDS, 37, 320, 55}};
    double r[3];
    geo_to_ecef(lla[0], lla[1], lla[2], r);
    std::vector<Sat> sky;
    for (const AzEl& d : dirs)
    {
        const double az = d.az * kPi / 180.0, el = d.el * kPi / 180.0;
        double enu[3] = {std::cos(el) * std::sin(az), std::cos(el) * std::cos(az), std::sin(el)};
        if (east != 1.0)
        {
            enu[0] *= east;
            const double m = std::sqrt(enu[0] * enu[0] + enu[1] * enu[1] + enu[2] * enu[2]);
            for (double& e : enu)
                e /= m;
        }
        double u[3];
        enuToEcef(lla[0], lla[1], enu, u);
        const double R = 26.56e6, ru = r[0] * u[0] + r[1] * u[1] + r[2] * u[2];
        const double rr = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
        const double rho = -ru + std::sqrt(ru * ru - rr + R * R);
        Sat s{d.sys, d.prn, {}, {}, {}};
        for (int k = 0; k < 3; ++k)
            s.pos[k] = r[k] + rho * u[k];
        const double z[3] = {0.3, -0.2, 1.0};
        double v[3] = {s.pos[1] * z[2] - s.pos[2] * z[1], s.pos[2] * z[0] - s.pos[0] * z[2],
                       s.pos[0] * z[1] - s.pos[1] * z[0]};
        const double vn = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        for (int k = 0; k < 3; ++k)
        {
            s.vel[k] = 3870.0 * v[k] / vn;
            s.acc[k] = -3.986004418e14 * s.pos[k] / (R * R * R);
        }
        sky.push_back(s);
    }
    return sky;
}

void rangeAndRate(const double rs[3], const double vs[3], const double r[3], const double v[3], double& rho,
                  double& rate)
{
    rho = std::sqrt((rs[0] - r[0]) * (rs[0] - r[0]) + (rs[1] - r[1]) * (rs[1] - r[1])
                    + (rs[2] - r[2]) * (rs[2] - r[2]));
    double c = 1.0, s = 0.0, x[3] = {rs[0], rs[1], rs[2]};
    for (int it = 0; it < 2; ++it)
    {
        const double th = kOmegaE * rho / kC;
        c = std::cos(th);
        s = std::sin(th);
        x[0] = c * rs[0] + s * rs[1];
        x[1] = -s * rs[0] + c * rs[1];
        rho = std::sqrt((x[0] - r[0]) * (x[0] - r[0]) + (x[1] - r[1]) * (x[1] - r[1]) + (x[2] - r[2]) * (x[2] - r[2]));
    }
    const double vr[3] = {c * vs[0] + s * vs[1], -s * vs[0] + c * vs[1], vs[2]};
    rate = 0.0;
    for (int k = 0; k < 3; ++k)
        rate += (x[k] - r[k]) / rho * (vr[k] - v[k]);
}

// The receiver at r (ECEF) measures the sky. Each satellite's range rate is
// at v_rr[k] (ECEF; a stale satellite's own), or v; the clock's bias and drift.
std::vector<RawMeas> measure(const std::vector<Sat>& sky, const double r[3], const double v[3], double bias,
                             double drift, const std::vector<const double*>& v_rr = {})
{
    std::vector<RawMeas> out;
    for (size_t i = 0; i < sky.size(); ++i)
    {
        const Sat& s = sky[i];
        RawMeas m{};
        m.sys = static_cast<uint8_t>(s.sys);
        m.prn = static_cast<uint8_t>(s.prn);
        for (int k = 0; k < 3; ++k)
        {
            m.sat_pos[k] = s.pos[k];
            m.sat_vel[k] = s.vel[k];
            m.sat_acc[k] = s.acc[k];
        }
        double rho, rate;
        rangeAndRate(s.pos, s.vel, r, i < v_rr.size() && v_rr[i] ? v_rr[i] : v, rho, rate);
        m.has_pr = m.has_rr = true;
        m.pr = rho + bias;
        m.rr = rate + drift;
        m.sigma_pr = 1.0f;
        m.tau_pr = 15.0f;
        m.sigma_rr = 0.05f;
        out.push_back(m);
    }
    return out;
}

const double kLla0[3] = {32.99 * kPi / 180.0, -106.97 * kPi / 180.0, 1400.0};

// ------------------------------------------------------------------ the arithmetic

// unit vectors spread over the sky (NED, receiver to satellite: up is -down)
std::vector<std::array<double, 3>> losSet(int n)
{
    std::vector<std::array<double, 3>> u;
    for (int i = 0; i < n; ++i)
    {
        const double az = (137.5 * i + 17.0) * kPi / 180.0, el = (15.0 + 15.0 * (i % 5)) * kPi / 180.0;
        u.push_back({std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), -std::sin(el)});
    }
    return u;
}

std::vector<dvc::Row> rowsFor(const double w[3], double c, int n, double s = 0.05)
{
    std::vector<dvc::Row> r(static_cast<size_t>(n));
    const auto u = losSet(n);
    for (int i = 0; i < n; ++i)
    {
        dvc::Row& x = r[static_cast<size_t>(i)];
        for (int a = 0; a < 3; ++a)
            x.u[a] = u[static_cast<size_t>(i)][a];
        x.z = -(x.u[0] * w[0] + x.u[1] * w[1] + x.u[2] * w[2]) + c;
        x.s = s;
        x.im = x.iref = x.iout = i;
    }
    return r;
}

}  // namespace

TEST(DopplerChange, TheFitFindsTheReceiversChangeAndTheClocks)
{
    const double w[3] = {0.3, -0.2, 1.1}, c = 0.7;
    auto r = rowsFor(w, c, 10);
    const dvc::Fit f = dvc::fit(r.data(), 10, 5.0);
    ASSERT_TRUE(f.ok);
    EXPECT_EQ(f.nin, 10);
    EXPECT_EQ(f.nout, 0);
    for (int a = 0; a < 3; ++a)
        EXPECT_NEAR(f.x[a], w[a], 1e-9);
    EXPECT_NEAR(f.x[3], c, 1e-9);
    EXPECT_NEAR(f.chi2, 0.0, 1e-12);
    for (const dvc::Row& x : r)
        EXPECT_NEAR(x.e, 0.0, 1e-9);
    // its covariance: symmetric, and the vertical (sky on one side) worse than the horizontal
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            EXPECT_NEAR(f.C[i][j], f.C[j][i], 1e-15);
    EXPECT_GT(f.C[2][2], f.C[0][0]);
    EXPECT_GT(f.C[0][0], 0.0);
}

TEST(DopplerChange, OneSatelliteOnItsOwnIsLeftOutAndFails)
{
    const double w[3] = {0.0, 0.0, 0.0};
    auto r = rowsFor(w, 0.2, 10);
    r[4].z += 1.0;                        // 20 of its sigmas
    const dvc::Fit f = dvc::fit(r.data(), 10, 5.0);
    ASSERT_TRUE(f.ok);
    EXPECT_EQ(f.nout, 1);
    EXPECT_FALSE(r[4].in);
    EXPECT_GT(std::fabs(r[4].e), 15.0);
    for (int i = 0; i < 10; ++i)
        if (i != 4)
            EXPECT_LT(std::fabs(r[static_cast<size_t>(i)].e), 1e-6);
    // the receiver's change is the rest's
    for (int a = 0; a < 3; ++a)
        EXPECT_NEAR(f.x[a], 0.0, 1e-9);
    // a common change on every satellite is the clock's, not a fault
    auto r2 = rowsFor(w, 3.0, 10);
    const dvc::Fit f2 = dvc::fit(r2.data(), 10, 5.0);
    EXPECT_EQ(f2.nout, 0);
    EXPECT_NEAR(f2.x[3], 3.0, 1e-9);
}

TEST(DopplerChange, SixStayInTheFit)
{
    // three of seven off on their own: the fit stops leaving out at six
    const double w[3] = {0.0, 0.0, 0.0};
    auto r = rowsFor(w, 0.0, 7);
    r[0].z += 2.0;
    r[3].z -= 3.0;
    r[5].z += 4.0;
    const dvc::Fit f = dvc::fit(r.data(), 7, 5.0);
    ASSERT_TRUE(f.ok);
    EXPECT_EQ(f.nin, 6);
    EXPECT_EQ(f.nout, 1);
}

TEST(DopplerChange, ASatelliteAlreadyOutStaysOutOfTheFit)
{
    // a satellite on hold drifting 0.3 m/s an epoch (6 sigmas): kept out, the receiver's change is the rest's
    const double w[3] = {0.0, 0.0, 0.0};
    auto r = rowsFor(w, 0.0, 10);
    for (dvc::Row& x : r)
        x.in = true;
    r[2].z += 0.3;
    r[2].in = false;
    const dvc::Fit f = dvc::fit(r.data(), 10, 5.0, 6, true);
    ASSERT_TRUE(f.ok);
    EXPECT_FALSE(r[2].in);
    EXPECT_EQ(f.nin, 9);
    for (int a = 0; a < 3; ++a)
        EXPECT_NEAR(f.x[a], 0.0, 1e-9);
    EXPECT_NEAR(r[2].e, 6.0, 1e-6);      // judged against the rest
    // taken back in, it pulls the fit and its own residual shrinks
    auto r2 = rowsFor(w, 0.0, 10);
    r2[2].z += 0.3;
    const dvc::Fit f2 = dvc::fit(r2.data(), 10, 5.0);
    EXPECT_TRUE(r2[2].in);
    EXPECT_LT(std::fabs(r2[2].e), 6.0);
    // with under five left in, every row goes back in
    auto r3 = rowsFor(w, 0.0, 6);
    for (dvc::Row& x : r3)
        x.in = false;
    r3[0].in = r3[1].in = r3[2].in = r3[3].in = true;
    const dvc::Fit f3 = dvc::fit(r3.data(), 6, 5.0, 6, true);
    EXPECT_EQ(f3.nin, 6);
}

TEST(DopplerChange, UnderFourRowsOrNoVelocityIsNoFit)
{
    const double w[3] = {0.1, 0.2, 0.3};
    auto r = rowsFor(w, 0.0, 3);
    EXPECT_FALSE(dvc::fit(r.data(), 3, 5.0).ok);
    // every line of sight the same: no velocity in the geometry
    auto same = rowsFor(w, 0.0, 6);
    for (dvc::Row& x : same)
    {
        x.u[0] = 0.0;
        x.u[1] = 0.6;
        x.u[2] = -0.8;
    }
    EXPECT_FALSE(dvc::fit(same.data(), 6, 5.0).ok);
}

// ---- fit's agree_k (RawGnssShadow's stuck_sat_guard)

TEST(DopplerChange, ARowsOwnResidualUndoesWhatTheFitTookOfItsError)
{
    // one row off by d and the rest exact: the fit takes (1 - spare) d of it, so the row reads spare d / s and
    // spare is what its residual varies by; against that it reads sqrt(spare) d / s, the most of any row
    const double w[3] = {0.4, -0.3, 0.2};
    for (int b = 0; b < 7; ++b)
    {
        auto r = rowsFor(w, 0.5, 7);
        r[static_cast<size_t>(b)].z += 1.0;                     // 20 of its sigmas
        double x[4], C[4][4];
        for (dvc::Row& q : r)
            q.in = true;
        ASSERT_TRUE(dvc::solve(r.data(), 7, x, C));
        dvc::residuals(r.data(), 7, x);
        double own[7];
        for (int i = 0; i < 7; ++i)
        {
            const dvc::Row& q = r[static_cast<size_t>(i)];
            const double h[4] = {-q.u[0], -q.u[1], -q.u[2], 1.0};
            own[i] = dvc::ownResidual(q.e, h, q.s, C);
        }
        const double spare = r[static_cast<size_t>(b)].e / 20.0;
        EXPECT_GT(spare, 0.0);
        EXPECT_LT(spare, 1.0);
        EXPECT_NEAR(own[b], 20.0 * std::sqrt(spare), 1e-6) << b;
        for (int i = 0; i < 7; ++i)
            if (i != b)
                EXPECT_LT(own[i], own[b] + 1e-9) << b << " " << i;
    }
    // four rows for four unknowns: none checks another, and each reads 0 whatever its error
    auto r = rowsFor(w, 0.5, 4);
    r[1].z += 5.0;
    double x[4], C[4][4];
    for (dvc::Row& q : r)
        q.in = true;
    ASSERT_TRUE(dvc::solve(r.data(), 4, x, C));
    dvc::residuals(r.data(), 4, x);
    for (const dvc::Row& q : r)
    {
        const double h[4] = {-q.u[0], -q.u[1], -q.u[2], 1.0};
        EXPECT_EQ(dvc::ownResidual(q.e, h, q.s, C), 0.0);
    }
}

TEST(DopplerChange, TheGuardsFitLeavesOutTheSatelliteTheFitLeansOn)
{
    // seven satellites, the fourth 9.5 m/s off where the fit leans on it: its own residual is under a good
    // one's, which goes in its place, and the six kept read 15 m/s of vertical that is not there
    const double w[3] = {0.0, 0.0, 0.0};
    auto a = rowsFor(w, 0.0, 7);
    a[3].z += 9.5;
    auto b = a;
    const dvc::Fit fa = dvc::fit(a.data(), 7, 5.0, 6, true);
    ASSERT_TRUE(fa.ok);
    EXPECT_TRUE(a[3].in);
    EXPECT_FALSE(a[4].in);
    EXPECT_GT(std::fabs(fa.x[2]), 10.0);
    // the guard's leaves out the bad one and keeps the rest
    const dvc::Fit fb = dvc::fit(b.data(), 7, 5.0, 6, true, 3.0);
    ASSERT_TRUE(fb.ok);
    EXPECT_EQ(fb.nin, 6);
    EXPECT_EQ(fb.nout, 1);
    for (int i = 0; i < 7; ++i)
        EXPECT_EQ(b[static_cast<size_t>(i)].in, i != 3) << i;
    for (int i = 0; i < 4; ++i)
        EXPECT_NEAR(fb.x[i], 0.0, 1e-9);
    EXPECT_NEAR(b[3].e, 9.5 / 0.05, 1e-6);
}

TEST(DopplerChange, TheGuardsFitTakesOneOfTheLastSixOutOnlyWhereTheFiveAgree)
{
    const double w[3] = {0.2, 0.1, -0.3};
    // whichever of six is off, the five others say which
    for (int bad = 0; bad < 6; ++bad)
    {
        auto r = rowsFor(w, 0.4, 6);
        r[static_cast<size_t>(bad)].z += 9.5;
        const dvc::Fit f = dvc::fit(r.data(), 6, 5.0, 6, true, 3.0);
        ASSERT_TRUE(f.ok);
        EXPECT_EQ(f.nin, 5) << bad;
        EXPECT_EQ(f.nout, 1) << bad;
        for (int i = 0; i < 6; ++i)
            EXPECT_EQ(r[static_cast<size_t>(i)].in, i != bad) << bad << " " << i;
        for (int i = 0; i < 3; ++i)
            EXPECT_NEAR(f.x[i], w[i], 1e-9) << bad;
        EXPECT_NEAR(f.chi2, 0.0, 1e-9);
        // agreeing is a chi-square within agree_k^2, 9 here: with one of the five off a little more or less
        for (const bool agree : {true, false})
        {
            auto s = rowsFor(w, 0.4, 6), five = s;
            const size_t other = bad == 0 ? 1 : 0;
            for (size_t i = 0; i < 6; ++i)
                five[i].in = static_cast<int>(i) != bad;
            five[other].z += 1.0;
            const double c1 = dvc::fit(five.data(), 6, 5.0, 6, true).chi2;     // it goes with the square
            const double off = std::sqrt((agree ? 7.0 : 11.0) / c1);
            s[static_cast<size_t>(bad)].z += 95.0;     // far past what the other's share can look like
            s[other].z += off;
            const dvc::Fit h = dvc::fit(s.data(), 6, 5.0, 6, true, 3.0);
            EXPECT_EQ(h.nin == 5 && !s[static_cast<size_t>(bad)].in, agree) << bad;
            if (agree)
                EXPECT_NEAR(h.chi2, 7.0, 1e-6) << bad;
        }
        // without agree_k all six stay, the bad one with them, and their chi-square shows it
        auto q = rowsFor(w, 0.4, 6);
        q[static_cast<size_t>(bad)].z += 9.5;
        const dvc::Fit g = dvc::fit(q.data(), 6, 5.0, 6, true);
        EXPECT_EQ(g.nin, 6);
        EXPECT_GT(g.chi2, 100.0);
    }
    // two off, unlike: no five agree, and all six stay, the fit and the residuals the plain one's to the bit
    auto r = rowsFor(w, 0.4, 6);
    r[0].z += 9.5;
    r[2].z -= 6.0;
    auto q = r;
    const dvc::Fit f = dvc::fit(r.data(), 6, 5.0, 6, true, 3.0);
    const dvc::Fit g = dvc::fit(q.data(), 6, 5.0, 6, true);
    ASSERT_TRUE(f.ok);
    EXPECT_EQ(f.nin, 6);
    EXPECT_EQ(f.nout, 0);
    EXPECT_EQ(f.chi2, g.chi2);
    for (int i = 0; i < 6; ++i)
    {
        EXPECT_TRUE(r[static_cast<size_t>(i)].in);
        EXPECT_EQ(r[static_cast<size_t>(i)].e, q[static_cast<size_t>(i)].e);
    }
    // five in to start with (one already held): none goes, however far off
    auto h = rowsFor(w, 0.4, 6);
    for (dvc::Row& x : h)
        x.in = true;
    h[1].in = false;
    h[4].z += 9.5;
    const dvc::Fit k = dvc::fit(h.data(), 6, 5.0, 6, true, 3.0);
    EXPECT_EQ(k.nin, 5);
    EXPECT_TRUE(h[4].in);
}

TEST(DopplerChange, TheGuardsFitWithNothingOffIsThePlainOnesBits)
{
    const double w[3] = {0.3, -0.2, 1.1};
    for (int n = 5; n <= 12; ++n)
    {
        auto a = rowsFor(w, 0.7, n);
        for (int i = 0; i < n; ++i)
            a[static_cast<size_t>(i)].z += 0.03 * std::sin(1.7 * i);   // under a sigma
        auto b = a;
        const dvc::Fit fa = dvc::fit(a.data(), n, 5.0, 6, true), fb = dvc::fit(b.data(), n, 5.0, 6, true, 3.0);
        ASSERT_TRUE(fa.ok && fb.ok);
        EXPECT_EQ(fa.nin, n);
        EXPECT_EQ(fb.nin, n);
        EXPECT_EQ(fa.chi2, fb.chi2);
        for (int i = 0; i < 4; ++i)
            EXPECT_EQ(fa.x[i], fb.x[i]);
    }
}

TEST(DopplerChange, ARowThatIsNoNumberLeavesNothingAgreed)
{
    // no comparison with it is true: nobody is left out for it, and the chi-square, no number either, is under no
    // limit (RawGnssShadow's latch stays on)
    const double w[3] = {0.0, 0.0, 0.0};
    auto r = rowsFor(w, 0.0, 6);
    r[2].z = std::nan("");
    const dvc::Fit f = dvc::fit(r.data(), 6, 5.0, 6, true, 3.0);
    EXPECT_EQ(f.nin, 6);
    EXPECT_FALSE(f.chi2 <= 1.0e30);
}

TEST(DopplerChange, TheAttitudeAllowanceLeavesTheChangeAlongTheSpecificForce)
{
    // a boost epoch's specific force: 10 m/s up in 0.1 s; the fit's covariance 5 cm/s each way
    const double sf[3] = {0.0, 0.0, -10.0};
    double Cw[3][3] = {};
    for (int i = 0; i < 3; ++i)
        Cw[i][i] = 0.05 * 0.05;
    dvc::Allow a;
    a.att_rad = 30.0 * kPi / 180.0;
    // a 5 deg attitude error turns the change 0.87 m/s across it: well inside the allowance
    const double across[3] = {0.87, 0.0, 0.0};
    EXPECT_LT(dvc::epochChi2(across, Cw, sf, a), 1.0);
    // a receiver reporting 10 % less of the change: 1 m/s along it
    const double along[3] = {0.0, 0.0, 1.0};
    EXPECT_GT(dvc::epochChi2(along, Cw, sf, a), 300.0);
    EXPECT_NEAR(dvc::alongSf(along, sf), -1.0, 1e-12);
    // with no specific force (free fall) the attitude allows nothing: the whole change is judged
    const double none[3] = {0.0, 0.0, 0.0};
    EXPECT_NEAR(dvc::epochChi2(across, Cw, none, a), 0.87 * 0.87 / (0.05 * 0.05), 1e-6);
    EXPECT_EQ(dvc::alongSf(along, none), 0.0);
}

TEST(DopplerChange, WithNoAllowanceTheChiSquareIsThePlainOne)
{
    double Cw[3][3] = {{0.04, 0.01, 0.0}, {0.01, 0.09, 0.0}, {0.0, 0.0, 0.25}};
    const double sf[3] = {0.0, 0.0, 0.0};
    const double w[3] = {0.2, -0.3, 0.5};
    // w' C^-1 w by hand
    const double det2 = 0.04 * 0.09 - 0.01 * 0.01;
    const double q2 = (0.09 * 0.2 * 0.2 - 2 * 0.01 * 0.2 * -0.3 + 0.04 * 0.3 * 0.3) / det2;
    EXPECT_NEAR(dvc::epochChi2(w, Cw, sf, dvc::Allow()), q2 + 0.5 * 0.5 / 0.25, 1e-9);
    // the bias and the lever arm add on every axis
    dvc::Allow b;
    b.bias_mps = 0.3;
    b.lever_mps = 0.4;
    double S[3][3];
    dvc::allowCov(Cw, sf, b, S);
    EXPECT_NEAR(S[2][2], 0.25 + 0.09 + 0.16, 1e-12);
    EXPECT_NEAR(S[0][1], 0.01, 1e-12);
    // a singular covariance says so
    double Z[3][3] = {};
    EXPECT_LT(dvc::epochChi2(w, Z, sf, dvc::Allow()), 0.0);
}

TEST(DopplerChange, TheHeadingAllowanceTakesAnyTurnAboutTheVertical)
{
    // a coast epoch's change on a tilted trajectory, the drag 0.7 m/s across the ground and 0.9 m/s up; the
    // fit's covariance 5 cm/s each way
    const double sf[3] = {0.6, 0.35, -0.9};
    double Cw[3][3] = {};
    for (int i = 0; i < 3; ++i)
        Cw[i][i] = 0.05 * 0.05;
    dvc::Allow a;
    a.att_rad = 10.0 * kPi / 180.0;
    a.scale = 0.01;
    // the IMU's change in a frame whose heading is psi off: w = (R(psi) - I) sf, horizontal only
    auto turned = [&](double psi_deg, double w[3]) {
        const double c = std::cos(psi_deg * kPi / 180.0), s = std::sin(psi_deg * kPi / 180.0);
        w[0] = c * sf[0] - s * sf[1] - sf[0];
        w[1] = s * sf[0] + c * sf[1] - sf[1];
        w[2] = 0.0;
    };
    EXPECT_DOUBLE_EQ(dvc::headingChord(kPi), 2.0);
    EXPECT_NEAR(dvc::headingChord(kPi / 3.0), 1.0, 1e-12);
    dvc::Allow any = a;
    any.hdg_rad = kPi;
    for (double psi : {30.0, 90.0, 120.0, -150.0, 180.0})
    {
        double w[3];
        turned(psi, w);
        // the attitude's small-angle allowance takes none of a heading far off: the epoch would fail
        if (std::fabs(psi) >= 90.0)
            EXPECT_GT(dvc::epochChi2(w, Cw, sf, a), 16.0) << psi;
        // any heading: well inside 4 sigmas, whatever the turn
        EXPECT_LT(dvc::epochChi2(w, Cw, sf, any), 2.0) << psi;
    }
    // In a boost near vertical (0.4 m/s across the ground, 3 m/s up) the vertical is judged as before: a
    // receiver reporting a sixth less of the climb still fails. (On the tilted coast above the attitude
    // allowance tilts the change, so with the heading free the vertical alone is judged more loosely: the part
    // along the change no longer ties it to the horizontal.)
    const double boost[3] = {0.35, 0.2, -3.0};
    const double lag[3] = {0.0, 0.0, 0.5};
    EXPECT_GT(dvc::epochChi2(lag, Cw, boost, any), 16.0);
    double S0[3][3], S1[3][3];
    dvc::allowCov(Cw, sf, a, S0);
    dvc::allowCov(Cw, sf, any, S1);
    EXPECT_EQ(S1[2][2], S0[2][2]);
    EXPECT_EQ(S1[0][2], S0[0][2]);
    EXPECT_NEAR(S1[0][0] - S0[0][0], 4.0 * (0.6 * 0.6 + 0.35 * 0.35), 1e-12);
    EXPECT_NEAR(S1[1][1] - S0[1][1], 4.0 * (0.6 * 0.6 + 0.35 * 0.35), 1e-12);
    EXPECT_EQ(S1[0][1], S0[0][1]);
    // and 0 is no heading allowance at all, bit for bit
    dvc::Allow zero = a;
    zero.hdg_rad = 0.0;
    double Sz[3][3];
    dvc::allowCov(Cw, sf, zero, Sz);
    EXPECT_EQ(0, std::memcmp(Sz, S0, sizeof(Sz)));
}

// ------------------------------------------------------------------ the EKF's rows

TEST(DopplerChange, TheLevelTestTakesTheFiltersOwnVelocityUncertainty)
{
    // a receiver 1 m/s off the filter's velocity, down: against a tight fit alone it is far off; against a
    // filter 1 m/s unsure it is one sigma; the floor adds the same way
    const double off[3] = {0.0, 0.0, 1.0};
    double Cw[3][3] = {}, P0[3][3] = {}, P1[3][3] = {};
    for (int i = 0; i < 3; ++i)
    {
        Cw[i][i] = 0.02 * 0.02;
        P1[i][i] = 1.0;
    }
    EXPECT_NEAR(dvc::levelChi2(off, Cw, P0, 0.0), 1.0 / (0.02 * 0.02), 1e-6);
    EXPECT_NEAR(dvc::levelChi2(off, Cw, P1, 0.0), 1.0 / (1.0 + 0.02 * 0.02), 1e-9);
    EXPECT_NEAR(dvc::levelChi2(off, Cw, P0, 0.25), 1.0 / (0.25 + 0.02 * 0.02), 1e-9);
    // only the down variance matters for a down offset
    double Ph[3][3] = {};
    Ph[0][0] = Ph[1][1] = 100.0;
    EXPECT_NEAR(dvc::levelChi2(off, Cw, Ph, 0.0), 1.0 / (0.02 * 0.02), 1e-6);
    // singular: no answer
    const double Z[3][3] = {};
    EXPECT_LT(dvc::levelChi2(off, Z, Z, 0.0), 0.0);
}

namespace
{

struct TwoEpochs
{
    int nr = 0;
    DopplerChangeImu imu;
    dvc::Fit fit;
    std::vector<dvc::Row> rows;
    DopplerRef ref0, ref1;
};

// A level body (body = NED) whose filter starts v_err off the truth, still;
// epoch 0, then 0.1 s of a_ned (s of IMU steps, 5 ms), then epoch 1 -- its
// Dopplers at v_rep (NED; the truth's if null) and its clock drift stepped
// by d_drift. Bad: that satellite's Doppler moved off by this much more.
TwoEpochs twoEpochs(const double a_ned[3], const double v_err[3], const double* v_rep, double d_drift,
                    int bad = -1, double bad_mps = 0.0)
{
    RawGnssEKFParams p;
    p.rr_lag_s = 0.0;
    RawGnssEKF<double> f(p);
    const double q[4] = {1, 0, 0, 0};
    f.init(kLla0, v_err, q, 0.0);
    f.setQuaternion(q);
    const auto sky = makeSky(kLla0);
    double r0[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r0);
    const double v0[3] = {0.0, 0.0, 0.0};
    TwoEpochs out;
    auto m0 = measure(sky, r0, v0, 100.0, -3.0);
    // a short pad, so the history covers the interval
    const double still[3] = {0.0, 0.0, -kG}, w0[3] = {0, 0, 0};
    for (int i = 0; i < 40; ++i)
        f.propagate(still, w0, 0.005);
    std::vector<dvc::Row> rows(RawEpoch::kMaxObs);
    DopplerRef none;
    EXPECT_EQ(f.dopplerChange(m0.data(), static_cast<int>(m0.size()), 0.0, none, out.ref0, rows.data(), out.imu), 0);
    EXPECT_FALSE(out.imu.ok);
    EXPECT_TRUE(out.ref0.valid);
    EXPECT_EQ(out.ref0.n, 10);
    const double acc[3] = {a_ned[0], a_ned[1], a_ned[2] - kG};
    for (int i = 0; i < 20; ++i)
        f.propagate(acc, w0, 0.005);
    double v1n[3], v1[3], p1n[3], dr[3], r1[3], vrep[3];
    for (int k = 0; k < 3; ++k)
    {
        v1n[k] = a_ned[k] * 0.1;
        p1n[k] = 0.5 * a_ned[k] * 0.01;
    }
    nedToEcef(kLla0[0], kLla0[1], v1n, v1);
    nedToEcef(kLla0[0], kLla0[1], p1n, dr);
    for (int k = 0; k < 3; ++k)
        r1[k] = r0[k] + dr[k];
    if (v_rep)
        nedToEcef(kLla0[0], kLla0[1], v_rep, vrep);
    auto m1 = measure(sky, r1, v_rep ? vrep : v1, 100.0 - 0.3, -3.0 + d_drift);
    if (bad >= 0)
        m1[static_cast<size_t>(bad)].rr += bad_mps;
    out.nr = f.dopplerChange(m1.data(), static_cast<int>(m1.size()), 0.0, out.ref0, out.ref1, rows.data(), out.imu);
    rows.resize(static_cast<size_t>(out.nr));
    out.fit = dvc::fit(rows.data(), out.nr, 5.0);
    out.rows = rows;
    return out;
}

}  // namespace

TEST(DopplerChange, AnEpochThatChangedAsTheImuSaysLeavesOnlyTheClock)
{
    // 3 g up and a little sideways for 0.1 s; the filter's own velocity 3.7 m/s wrong: it drops out
    const double a[3] = {1.0, 2.0, -30.0}, v_err[3] = {2.0, -1.0, 3.0};
    const TwoEpochs e = twoEpochs(a, v_err, nullptr, 0.4);
    ASSERT_EQ(e.nr, 10);
    ASSERT_TRUE(e.imu.ok);
    EXPECT_NEAR(e.imu.dt, 0.1, 1e-9);
    for (int k = 0; k < 3; ++k)
        EXPECT_NEAR(e.imu.dv[k], a[k] * 0.1, 1e-4);
    EXPECT_NEAR(e.imu.dv_sf[2], (a[2] - kG) * 0.1, 1e-4);
    ASSERT_TRUE(e.fit.ok);
    for (int k = 0; k < 3; ++k)
        EXPECT_NEAR(e.fit.x[k], 0.0, 2e-3) << k;
    EXPECT_NEAR(e.fit.x[3], 0.4, 2e-3);       // the clock drift's step, every satellite's
    EXPECT_EQ(e.fit.nout, 0);
    for (const dvc::Row& x : e.rows)
    {
        EXPECT_LT(std::fabs(x.e), 0.1);
        EXPECT_NEAR(x.s, std::sqrt(2.0) * 0.05, 1e-6);   // both ends' sigmas
    }
}

TEST(DopplerChange, AStaleReceiverReportsLessOfTheChange)
{
    // the receiver's velocity moves 60 % of the way: its change 40 % short, along the specific force
    const double a[3] = {1.0, 2.0, -30.0}, v_err[3] = {0.0, 0.0, 0.0};
    const double v_rep[3] = {0.6 * a[0] * 0.1, 0.6 * a[1] * 0.1, 0.6 * a[2] * 0.1};
    const TwoEpochs e = twoEpochs(a, v_err, v_rep, 0.0);
    ASSERT_TRUE(e.fit.ok);
    for (int k = 0; k < 3; ++k)
        EXPECT_NEAR(e.fit.x[k], -0.4 * a[k] * 0.1, 3e-3) << k;
    const double w[3] = {e.fit.x[0], e.fit.x[1], e.fit.x[2]};
    const double sf[3] = {e.imu.dv_sf[0], e.imu.dv_sf[1], e.imu.dv_sf[2]};
    EXPECT_LT(dvc::alongSf(w, sf), -1.0);
    double Cw[3][3];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            Cw[i][j] = e.fit.C[i][j];
    dvc::Allow al;
    al.att_rad = 30.0 * kPi / 180.0;
    al.scale = 0.01;
    al.bias_mps = 0.01;
    EXPECT_GT(dvc::epochChi2(w, Cw, sf, al), 25.0);
    // no satellite on its own: the change is the receiver's
    EXPECT_EQ(e.fit.nout, 0);
}

TEST(DopplerChange, OneSatellitesStaleDopplerIsItsAlone)
{
    const double a[3] = {0.0, 0.0, -30.0}, v_err[3] = {0.0, 0.0, 0.0};
    const TwoEpochs e = twoEpochs(a, v_err, nullptr, 0.0, 6, -0.8);
    ASSERT_TRUE(e.fit.ok);
    EXPECT_EQ(e.fit.nout, 1);
    for (const dvc::Row& x : e.rows)
    {
        if (x.im == 6)
            EXPECT_GT(std::fabs(x.e), 5.0);
        else
            EXPECT_LT(std::fabs(x.e), 0.2);
    }
    for (int k = 0; k < 3; ++k)
        EXPECT_NEAR(e.fit.x[k], 0.0, 3e-3);
}

TEST(DopplerChange, NoReferenceOrNoHistoryAcrossGivesNoRows)
{
    RawGnssEKFParams p;
    p.rr_lag_s = 0.0;
    RawGnssEKF<double> f(p);
    const double q[4] = {1, 0, 0, 0}, v0[3] = {0, 0, 0};
    f.init(kLla0, v0, q, 0.0);
    const double still[3] = {0.0, 0.0, -kG}, w0[3] = {0, 0, 0};
    for (int i = 0; i < 400; ++i)
        f.propagate(still, w0, 0.005);
    const auto sky = makeSky(kLla0);
    double r0[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r0);
    auto m = measure(sky, r0, v0, 0.0, 0.0);
    std::vector<dvc::Row> rows(RawEpoch::kMaxObs);
    DopplerRef ref, out;
    DopplerChangeImu imu;
    ref.valid = true;
    ref.n = 1;
    ref.sys[0] = GNSS_SYS_GPS;
    ref.prn[0] = 3;
    ref.t = 0.5;                          // 1.5 s back: the history (128 x 5 ms) does not reach it
    EXPECT_EQ(f.dopplerChange(m.data(), static_cast<int>(m.size()), 0.0, ref, out, rows.data(), imu), 0);
    EXPECT_FALSE(imu.ok);
    EXPECT_EQ(out.n, 10);                 // this epoch is still the next one's start
}

// ------------------------------------------------------------------ the shadow

namespace
{

// A level body (its nose is no matter here) on a pad 3 s, then 1.5 s at
// 30 m/s^2 up and 2 north, then 6.5 s decelerating at 1 m/s^2 past gravity:
// raw epochs at 10 Hz from the truth, built (external_build) and handed over
// 30 ms after their instant. Faults after the boost (the sim's stale
// patterns, sim_events.py): the satellites in stale (indices) report the
// velocity v - L v, L = exp(-(t - burnout) / stale_tau) -- 1 through the
// boost; drift_mps2: satellite drift_sat's Doppler moves this much a second
// more from burnout on.
struct DvFlight
{
    RawGnssShadow::Config cfg;
    std::vector<int> stale;
    double stale_tau = 1.0;
    int drift_sat = -1;
    double drift_mps2 = 0.0;
    // a coherent fault (sim_events.py's coherent and slow patterns): every Doppler at the receiver's velocity
    // plus coh_rate m/s a second down from coh_from s, held at coh_max (coh_from < 0: none)
    double coh_from = -1.0;
    double coh_rate = 0.0;
    double coh_max = 0.0;
    double coh_to = 1.0e9;                //   and right again from here on, s
    double coh2_from = 1.0e9;             //   and wrong by coh_max once more from here on, s
    // the pad's heading guess this far off the truth, about the vertical (no magnetometer here: the start's)
    double seed_hdg_deg = 0.0;
    // a short common jump (the V10's 11-21 boost: the board's loops pushed off together for 0.3 s): every
    // Doppler at the receiver's velocity plus burst_mps down from burst_from for burst_s, then right again
    // (burst_from < 0: none)
    double burst_from = -1.0;
    double burst_s = 0.0;
    double burst_mps = 0.0;
    double burst_back_s = 0.0;            // then back to the truth linearly over this long (0: at once)
    // the satellites in view (indices; empty: all ten), and one of them off by off_mps from off_from to off_to
    // s, flight time (off_sat < 0: none)
    std::vector<int> view;
    int off_sat = -1;
    double off_mps = 0.0;
    double off_from = 0.0;
    double off_to = 1.0e9;
    double scatter_mps = 0.0;             // and from off_from every satellite this much off, one up, the next down
    // the span whose largest velocity error v_err_span_max reports (s, flight time; span_to <= span_from: none)
    double span_from = 0.0;
    double span_to = 0.0;
    // the IMU's vertical this much off (m/s, down) by 1.5 s after the ignition, put on evenly from it
    double imu_down_mps = 0.0;
    double t_burn = 4.5;                  // burnout, s
    double jitter_east_mps = 0.0;         // the receiver's velocity this far east and west, an epoch each, all along
    int n_sats = 0;                       // only the sky's first this many (0: all)
    double sky_east = 1.0;                // makeSky's east
    double disagree_mps = 0.0;            // each satellite's Doppler this much off, + and - in turn, all along
    double pr_sigma_m = 0.0;              // the pseudoranges' 1-sigma, m (0: the sky's, 1 m)
    double baro_hz = 0.0;                 // the barometer, this often (0: none), with the height the IMU's vertical
                                          //   gives: on the filter's side
    double t_end = 11.0;                  // the flight's length, s
    double clk_mps = 2.0;                 // the receiver clock's rate, m/s
    double turn_radps = 0.0;              // a flat turn from burnout on, the antenna arm_m ahead of the IMU
    double arm_m = 0.0;
    double baro_from = 0.0;               // baro_hz: none before this, s
    double gone_from = 0.0;               // no epochs from here to gone_to, s
    double gone_to = 0.0;
    std::vector<std::pair<int, double>> stuck;   // these satellites' Dopplers off by this much (m/s), all along
};

struct DvRun
{
    RawGnssShadow::Stats st;
    gnss_raw::ShadowNav nav{};
    double v_err_coast_max = 0.0;         // |filter - truth| velocity, the largest from 1 s after burnout
    double v_err_end = 0.0;               //   at the end
    uint32_t held_last = 0;               // Dopplers held in the last second
    double v_err_span_max = 0.0;          // |filter - truth| velocity, the largest over span_from .. span_to
    double v_err_released_max = 0.0;      // |filter - truth| velocity, the largest from the coast release's own step on
    double v_err_released_first = 0.0;    //   and at that step
    double clk_err_released_max = 0.0;    //   and the clock rate's
    double down_err_end = 0.0;            // |filter - truth| height at the end, m
    double hdg_share_end = 1.0;           // the last epoch's heading share (hdg_obs_mode; 1 with it off)
    uint32_t releases_at_burn = 0;        // the change check's latches let go by burnout
    double release_t = -1.0;              //   and the first one's flight time, s (< 0: none)
    uint32_t held_after_release = 0;      //   and the Dopplers held in the second after it
};

RawGnssShadow::Config dvCfg(uint8_t mode)
{
    RawGnssShadow::Config c;
    c.primary = true;
    c.min_step_s = 0.01;
    c.external_build = true;
    c.ekf.rr_lag_s = 0.0;                 // this sky's Dopplers are on time (a lag the filter assumes and the
                                          //   receiver has not shows at a thrust step: the boost's end here)
    c.dv_check = mode;
    return c;
}

DvRun flyDv(const DvFlight& o)
{
    RawGnssShadow sh(o.cfg);
    auto sky = makeSky(kLla0, o.sky_east);
    if (o.n_sats > 0)
        sky.resize(static_cast<size_t>(o.n_sats));
    double r0[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r0);
    const int64_t t0 = 50000000;
    gnss_raw::ShadowSeed seed{};
    seed.time_us = static_cast<uint32_t>(t0);
    seed.lla[0] = kLla0[0];
    seed.lla[1] = kLla0[1];
    seed.lla[2] = kLla0[2];
    seed.quat[0] = static_cast<float>(std::cos(0.5 * o.seed_hdg_deg * kPi / 180.0));
    seed.quat[3] = static_cast<float>(std::sin(0.5 * o.seed_hdg_deg * kPi / 180.0));
    seed.on_pad = 1;
    sh.onSeed(seed);
    const double t_ign = 3.0, t_burn = o.t_burn, t_end = o.t_end, dt = 0.001;
    double p[3] = {}, v[3] = {};
    std::vector<gnss_raw::BuiltEpoch> due;
    int next_ms = 100;
    DvRun run;
    uint32_t held_at_last_s = 0, held_at_release = 0;
    for (int k = 1; k <= static_cast<int>(t_end / dt); ++k)
    {
        const double t = k * dt;
        double a[3] = {0.0, 0.0, 0.0};
        if (t > t_ign && t <= t_burn)
        {
            a[0] = 2.0;
            a[2] = -30.0;
        }
        else if (t > t_burn)
        {
            a[2] = kG + 1.0;
        }
        for (int i = 0; i < 3; ++i)
        {
            p[i] += v[i] * dt + 0.5 * a[i] * dt * dt;
            v[i] += a[i] * dt;
        }
        const int64_t t64 = t0 + static_cast<int64_t>(std::llround(t * 1e6));
        if (k % 4 == 0)                   // the flight filter's ticks, 250 Hz
        {
            gnss_raw::ShadowImu s{};
            s.time_us = static_cast<uint32_t>(t64);
            s.acc[0] = float(a[0]);
            s.acc[1] = float(a[1]);
            s.acc[2] = float(a[2] - kG);
            if (t > t_ign && t <= t_ign + 1.5)
                s.acc[2] += float(o.imu_down_mps / 1.5);
            if (t > t_burn)
                s.gyro[2] = float(o.turn_radps);
            s.flags = t < t_ign ? gnss_raw::kShadowLevel : gnss_raw::kShadowInFlight;
            if (o.baro_hz > 0.0 && t >= o.baro_from && k % static_cast<int>(1.0 / (o.baro_hz * dt)) == 0)
            {
                gnss_raw::ShadowBaro bb{};
                bb.time_us = static_cast<uint32_t>(t64);
                const double te = t - t_ign;      // the error's own fall: a ramp for 1.5 s, then its whole
                bb.height_m = static_cast<float>(-p[2] - (te <= 0.0   ? 0.0
                                                          : te <= 1.5 ? o.imu_down_mps * te * te / 3.0
                                                                      : o.imu_down_mps * (te - 0.75)));
                sh.onBaro(bb);
            }
            const uint32_t ef0 = sh.stats().dv_epoch_fails, sf0 = sh.stats().dv_sat_fails;
            const uint32_t le0 = sh.stats().dv_latch_epochs;
            sh.onImu(s, t64);
            if (t <= t_burn)
                run.releases_at_burn = sh.stats().dv_latch_releases;
            if (run.release_t < 0.0 && sh.stats().dv_latch_releases > 0)
            {
                run.release_t = t;
                held_at_release = sh.stats().dv_held_rr;
            }
            if (run.release_t >= 0.0 && t < run.release_t + 1.05)
                run.held_after_release = sh.stats().dv_held_rr - held_at_release;
            // DV_TRACE=1: each check that failed something; 2: every tick
            const char* trace = std::getenv("DV_TRACE");
            if (trace && (sh.stats().dv_epoch_fails != ef0 || sh.stats().dv_sat_fails != sf0 || std::atoi(trace) > 1
                          || sh.stats().dv_latch_epochs != le0))
                std::printf("t %.3f checks %u epoch fails %u sat fails %u chi2 %.1f along %.3f max_e %.1f latch %u/%u "
                            "level %.1f vz %.3f\n",
                            t, sh.stats().dv_checks, sh.stats().dv_epoch_fails, sh.stats().dv_sat_fails,
                            static_cast<double>(sh.stats().dv_last_chi2),
                            static_cast<double>(sh.stats().dv_last_along), static_cast<double>(sh.stats().dv_max_e),
                            sh.stats().dv_latches, sh.stats().dv_latch_releases,
                            static_cast<double>(sh.stats().dv_last_level_chi2),
                            sh.running() ? static_cast<double>(sh.filter().velNed()[2]) - v[2] : 0.0);
            while (!due.empty() && t64 >= due.front().mcu_us + 30000)
            {
                sh.onBuilt(due.front());
                due.erase(due.begin());
            }
            if (t > t_burn + 1.0 && sh.running())
            {
                const float* fv = sh.filter().velNed();
                const double e = std::sqrt((fv[0] - v[0]) * (fv[0] - v[0]) + (fv[1] - v[1]) * (fv[1] - v[1])
                                           + (fv[2] - v[2]) * (fv[2] - v[2]));
                run.v_err_coast_max = std::max(run.v_err_coast_max, e);
                run.v_err_end = e;
            }
            if (sh.stats().dv_coast_releases > 0)
            {
                run.clk_err_released_max = std::max(
                    run.clk_err_released_max, std::fabs(static_cast<double>(sh.filter().clockDrift()) - o.clk_mps));
                const float* fv = sh.filter().velNed();
                const double e = std::sqrt((fv[0] - v[0]) * (fv[0] - v[0]) + (fv[1] - v[1]) * (fv[1] - v[1])
                                           + (fv[2] - v[2]) * (fv[2] - v[2]));
                if (run.v_err_released_max == 0.0)
                    run.v_err_released_first = e;
                run.v_err_released_max = std::max(run.v_err_released_max, e);
            }
            if (t >= o.span_from && t < o.span_to && sh.running())
            {
                const float* fv = sh.filter().velNed();
                const double e = std::sqrt((fv[0] - v[0]) * (fv[0] - v[0]) + (fv[1] - v[1]) * (fv[1] - v[1])
                                           + (fv[2] - v[2]) * (fv[2] - v[2]));
                run.v_err_span_max = std::max(run.v_err_span_max, e);
            }
            if (std::fabs(t - (t_end - 1.0)) < 0.5 * dt * 4)
                held_at_last_s = sh.stats().dv_held_rr;
        }
        if (k == next_ms)
        {
            next_ms += 100;
            double dr[3], r[3], ve[3];
            nedToEcef(kLla0[0], kLla0[1], p, dr);
            nedToEcef(kLla0[0], kLla0[1], v, ve);
            for (int i = 0; i < 3; ++i)
                r[i] = r0[i] + dr[i];
            const double L = t <= t_ign ? 0.0 : (t <= t_burn ? 1.0 : std::exp(-(t - t_burn) / o.stale_tau));
            double vs_n[3] = {(1.0 - L) * v[0], (1.0 - L) * v[1], (1.0 - L) * v[2]}, vs[3];
            nedToEcef(kLla0[0], kLla0[1], vs_n, vs);
            std::vector<const double*> vrr(sky.size(), nullptr);
            double vb[3];
            const bool coh_on = o.coh_from >= 0.0 && t > o.coh_from && (t < o.coh_to || t >= o.coh2_from);
            const double burst_end = o.burst_from + o.burst_s;
            const bool burst_on = o.burst_from >= 0.0 && t > o.burst_from && t <= burst_end + o.burst_back_s;
            const double burst_b = !burst_on ? 0.0
                                   : t <= burst_end ? o.burst_mps
                                                    : o.burst_mps * (1.0 - (t - burst_end) / o.burst_back_s);
            if (coh_on || burst_on)
            {
                const double b = (coh_on ? std::min(o.coh_rate * (t - o.coh_from), o.coh_max) : 0.0)
                                 + burst_b;
                const double vb_n[3] = {v[0], v[1], v[2] + b};
                nedToEcef(kLla0[0], kLla0[1], vb_n, vb);
                for (size_t i = 0; i < sky.size(); ++i)
                    vrr[i] = vb;
            }
            if (o.jitter_east_mps != 0.0)
            {
                const double vj_n[3] = {v[0], v[1] + (next_ms % 200 ? o.jitter_east_mps : -o.jitter_east_mps), v[2]};
                nedToEcef(kLla0[0], kLla0[1], vj_n, vb);
                for (size_t i = 0; i < sky.size(); ++i)
                    vrr[i] = vb;
            }
            if (o.turn_radps != 0.0 && t > t_burn)
            {
                const double h = o.turn_radps * (t - t_burn), s = o.arm_m * o.turn_radps;
                const double vt_n[3] = {v[0] - s * std::sin(h), v[1] + s * std::cos(h), v[2]};
                nedToEcef(kLla0[0], kLla0[1], vt_n, vb);
                for (size_t i = 0; i < sky.size(); ++i)
                    vrr[i] = vb;
            }
            for (int i : o.stale)
                vrr[static_cast<size_t>(i)] = vs;
            auto m = measure(sky, r, ve, 1000.0 + o.clk_mps * t, o.clk_mps, vrr);
            if (o.drift_sat >= 0 && t > t_burn)
                m[static_cast<size_t>(o.drift_sat)].rr += o.drift_mps2 * (t - t_burn);
            for (const auto& st : o.stuck)
                m[static_cast<size_t>(st.first)].rr += st.second;
            for (size_t i = 0; o.disagree_mps != 0.0 && i < m.size(); ++i)
                m[i].rr += i % 2 ? -o.disagree_mps : o.disagree_mps;
            if (o.off_sat >= 0 && t > o.off_from && t <= o.off_to)
                m[static_cast<size_t>(o.off_sat)].rr += o.off_mps;
            for (size_t i = 0; i < m.size() && t > o.off_from; ++i)
                m[i].rr += i % 2 ? o.scatter_mps : -o.scatter_mps;
            if (!o.view.empty())
            {
                std::vector<RawMeas> seen;
                for (int i : o.view)
                    seen.push_back(m[static_cast<size_t>(i)]);
                m = seen;
            }
            gnss_raw::BuiltEpoch b;
            b.mcu_us = t64;
            b.tow_s = 300000.0 + t;
            b.gps_week = 2441;
            b.n = static_cast<int>(m.size());
            for (int i = 0; i < b.n; ++i)
            {
                b.meas[i] = m[static_cast<size_t>(i)];
                if (o.pr_sigma_m > 0.0)
                    b.meas[i].sigma_pr = static_cast<float>(o.pr_sigma_m);
                b.lock_age_s[i] = 100.0;
            }
            for (int i = 0; i < 3; ++i)
                b.r_approx[i] = r[i];
            if (t < o.gone_from || t >= o.gone_to)
                due.push_back(b);
        }
    }
    run.st = sh.stats();
    run.held_last = run.st.dv_held_rr - held_at_last_s;
    run.hdg_share_end = static_cast<double>(sh.filter().hdgObsScale());
    sh.navState(run.nav);
    run.down_err_end = std::fabs(sh.filter().lla()[2] - (kLla0[2] - p[2]));
    return run;
}

}  // namespace

TEST(DopplerChange, TheChecksDefaultIsOff)
{
    const RawGnssShadow::Config c;
    EXPECT_EQ(c.dv_check, RawGnssShadow::kDvOff);
    EXPECT_EQ(c.dv_window_s, 0.0);
    EXPECT_FALSE(c.dv_window_restart);
    EXPECT_EQ(c.dv_noise_tau_s, 0.0);
    EXPECT_FALSE(c.dv_deweight);
    EXPECT_FALSE(c.dv_ground);
    EXPECT_EQ(c.dv_latch_k, 0.0);
    EXPECT_EQ(c.dv_coast_release_s, 0.0);
}

TEST(DopplerChange, ObserveLeavesTheFilterAsOff)
{
    DvFlight o;
    o.stale = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};   // the whole receiver
    o.cfg = dvCfg(RawGnssShadow::kDvOff);
    const DvRun off = flyDv(o);
    o.cfg = dvCfg(RawGnssShadow::kDvObserve);
    o.cfg.dv_window_s = 1.0;
    const DvRun obs = flyDv(o);
    EXPECT_EQ(off.st.dv_checks, 0u);
    EXPECT_GT(obs.st.dv_checks, 50u);
    EXPECT_GT(obs.st.dv_epoch_fails, 0u);
    EXPECT_EQ(obs.st.dv_held_rr, 0u);
    // bit for bit
    EXPECT_EQ(0, std::memcmp(off.nav.lla, obs.nav.lla, sizeof(off.nav.lla)));
    EXPECT_EQ(0, std::memcmp(off.nav.vel_ned, obs.nav.vel_ned, sizeof(off.nav.vel_ned)));
    EXPECT_EQ(0, std::memcmp(off.nav.quat, obs.nav.quat, sizeof(off.nav.quat)));
    EXPECT_EQ(off.st.epochs_applied, obs.st.epochs_applied);
}

TEST(DopplerChange, WithNoFaultActingHoldsNothingInFlight)
{
    DvFlight o;
    o.cfg = dvCfg(RawGnssShadow::kDvOff);
    const DvRun off = flyDv(o);
    o.cfg = dvCfg(RawGnssShadow::kDvAct);
    o.cfg.dv_window_s = 1.0;
    const DvRun act = flyDv(o);
    EXPECT_GT(act.st.dv_checks, 50u);
    EXPECT_EQ(act.st.dv_sat_fails, 0u);
    EXPECT_EQ(act.st.dv_epoch_fails, 0u);
    EXPECT_EQ(act.st.dv_held_rr, 0u);
    EXPECT_EQ(0, std::memcmp(off.nav.vel_ned, act.nav.vel_ned, sizeof(off.nav.vel_ned)));
    EXPECT_EQ(0, std::memcmp(off.nav.quat, act.nav.quat, sizeof(off.nav.quat)));
}

TEST(DopplerChange, ActingHoldsOutAStaleReceiversClosingTail)
{
    // the whole receiver at the pad's velocity through the boost, closing with tau 1 s: the vertical check
    // drops the far epochs and its latch the tail to 5 m/s; the tail under that is fused -- or, acting,
    // held out while its change disagrees with the IMU's
    DvFlight o;
    o.stale = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
    o.cfg = dvCfg(RawGnssShadow::kDvOff);
    const DvRun off = flyDv(o);
    o.cfg = dvCfg(RawGnssShadow::kDvAct);
    const DvRun act = flyDv(o);
    EXPECT_GT(act.st.dv_epoch_fails, 0u);
    EXPECT_GT(act.st.dv_held_epochs, 0u);
    EXPECT_GT(off.v_err_coast_max, 0.5);
    EXPECT_LT(act.v_err_coast_max, 0.5 * off.v_err_coast_max)
        << "off " << off.v_err_coast_max << ", act " << act.v_err_coast_max;
}

TEST(DopplerChange, ActingHoldsOutAStaleSatellite)
{
    DvFlight o;
    o.stale = {3};
    o.stale_tau = 2.0;
    o.cfg = dvCfg(RawGnssShadow::kDvAct);
    const DvRun act = flyDv(o);
    EXPECT_GT(act.st.dv_sat_fails, 0u);
    EXPECT_GT(act.st.dv_held_rr, 0u);
    EXPECT_EQ(act.st.dv_epoch_fails, 0u);   // the rest of the sky agrees with the IMU
    EXPECT_LT(act.v_err_coast_max, 0.3);
}

TEST(DopplerChange, TheWindowSeesASlowDriftNoEpochDoes)
{
    // 0.6 m/s a second on one Doppler: 6 cm/s an epoch, under one epoch's noise (7.7 cm/s), 60 cm/s a second
    DvFlight o;
    o.drift_sat = 7;
    o.drift_mps2 = 0.6;
    o.cfg = dvCfg(RawGnssShadow::kDvObserve);
    const DvRun epoch = flyDv(o);
    EXPECT_EQ(epoch.st.dv_sat_fails, 0u);
    o.cfg.dv_window_s = 1.0;
    const DvRun win = flyDv(o);
    EXPECT_GT(win.st.dv_sat_win_fails, 0u);
    EXPECT_EQ(win.st.dv_sat_fails, win.st.dv_sat_win_fails);
}

TEST(DopplerChange, MostOfAnEpochHeldHoldsAllOfIt)
{
    // six of ten satellites stale: each holds out on its own, and then the four left are held too
    DvFlight o;
    o.stale = {0, 2, 4, 6, 8, 9};
    o.cfg = dvCfg(RawGnssShadow::kDvAct);
    const DvRun all = flyDv(o);
    EXPECT_GT(all.st.dv_all_held + all.st.dv_epoch_fails, 0u);
    o.cfg.dv_hold_all_frac = 1.0;
    const DvRun some = flyDv(o);
    EXPECT_EQ(some.st.dv_all_held, 0u);
}

TEST(DopplerChange, TheLatchKeepsOutAReceiverThatRampedAwayAndStays)
{
    // every Doppler 3 m/s a second further down from just after burnout, held at 6 m/s: the window holds them
    // while the ramp runs; once it stops, their change agrees with the IMU's again and without the latch they
    // come back 6 m/s off. With it they stay out: their level never comes back to the filter's velocity.
    DvFlight o;
    o.coh_from = 4.7;
    o.coh_rate = 3.0;
    o.coh_max = 6.0;
    o.cfg = dvCfg(RawGnssShadow::kDvAct);
    o.cfg.dv_window_s = 1.0;
    const DvRun win = flyDv(o);
    o.cfg.dv_latch_k = 5.0;
    const DvRun latch = flyDv(o);
    EXPECT_GT(win.st.dv_epoch_fails, 0u);
    EXPECT_EQ(win.held_last, 0u) << "the window lets the biased Dopplers back";
    EXPECT_GT(win.v_err_end, 2.0);
    EXPECT_GE(latch.st.dv_latches, 1u);
    EXPECT_EQ(latch.st.dv_latch_releases, 0u);
    EXPECT_GT(latch.held_last, 50u);
    EXPECT_LT(latch.v_err_end, 1.0) << "window " << win.v_err_end << ", latch " << latch.v_err_end;
}

TEST(DopplerChange, TheLatchLetsGoWhenTheReceiverIsBackWithTheFilter)
{
    // the whole receiver at the pad's velocity through the boost, closing with tau 1 s: the latch holds from
    // the boost's first epoch and lets go once the tail is within what the IMU can have carried the filter off
    // by since; the last second is fused
    DvFlight o;
    o.stale = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
    o.cfg = dvCfg(RawGnssShadow::kDvAct);
    o.cfg.dv_latch_k = 5.0;
    const DvRun latch = flyDv(o);
    EXPECT_GE(latch.st.dv_latches, 1u);
    EXPECT_GE(latch.st.dv_latch_releases, 1u);
    EXPECT_GT(latch.st.dv_latch_epochs, 30u);
    EXPECT_EQ(latch.held_last, 0u);
    EXPECT_LT(latch.v_err_end, 0.3);
}

TEST(DopplerChange, ObservedTheLatchIsCountedAndNothingHeld)
{
    DvFlight o;
    o.coh_from = 4.7;
    o.coh_rate = 3.0;
    o.coh_max = 6.0;
    o.cfg = dvCfg(RawGnssShadow::kDvOff);
    const DvRun off = flyDv(o);
    o.cfg = dvCfg(RawGnssShadow::kDvObserve);
    o.cfg.dv_window_s = 1.0;
    o.cfg.dv_latch_k = 5.0;
    const DvRun obs = flyDv(o);
    EXPECT_GE(obs.st.dv_latches, 1u);
    EXPECT_EQ(obs.st.dv_held_rr, 0u);
    EXPECT_EQ(0, std::memcmp(off.nav.vel_ned, obs.nav.vel_ned, sizeof(off.nav.vel_ned)));
    EXPECT_EQ(0, std::memcmp(off.nav.quat, obs.nav.quat, sizeof(off.nav.quat)));
}

// ------------------------------------------------------- the mosaic image's flight safeguards

TEST(DopplerChange, TheMosaicFlightSafeguardsHoldNothingWithNoFault)
{
    // gnss_raw::applyMosaicFlightSafeguards as the mosaic-only image flies
    // them (ReceiverProfileApply.h): a clean flight is checked every epoch in
    // flight, and nothing is held or latched
    DvFlight o;
    o.cfg = dvCfg(RawGnssShadow::kDvOff);
    const DvRun off = flyDv(o);
    gnss_raw::applyMosaicFlightSafeguards(o.cfg);
    const DvRun fl = flyDv(o);
    EXPECT_GT(fl.st.dv_checks, 50u);
    EXPECT_EQ(fl.st.dv_sat_fails, 0u);
    EXPECT_EQ(fl.st.dv_epoch_fails, 0u);
    EXPECT_EQ(fl.st.dv_held_rr, 0u);
    EXPECT_EQ(fl.st.dv_latches, 0u);
    EXPECT_LT(fl.v_err_coast_max, off.v_err_coast_max + 0.05)
        << "off " << off.v_err_coast_max << ", safeguards " << fl.v_err_coast_max;
    // the coast pushes nothing sideways: GNSS's heading gain is closed
    EXPECT_EQ(off.hdg_share_end, 1.0);
    EXPECT_LT(fl.hdg_share_end, 0.05);
    // and a body that never turns takes no rotation allowance
    EXPECT_EQ(fl.st.rot_max_sigma_mps, 0.0f);
}

TEST(DopplerChange, TheMosaicFlightSafeguardsHoldOutAStaleReceiverAndLetItBack)
{
    // the whole receiver at the pad's velocity through the boost, closing
    // with tau 1 s (Grid B's stale receiver): held out while its change
    // disagrees with the IMU's, and let back once it agrees with the filter
    DvFlight o;
    o.stale = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
    o.cfg = dvCfg(RawGnssShadow::kDvOff);
    const DvRun off = flyDv(o);
    gnss_raw::applyMosaicFlightSafeguards(o.cfg);
    const DvRun fl = flyDv(o);
    EXPECT_GT(fl.st.dv_epoch_fails, 0u);
    EXPECT_GT(fl.st.dv_held_epochs, 0u);
    EXPECT_GT(off.v_err_coast_max, 0.5);
    EXPECT_LT(fl.v_err_coast_max, 0.5 * off.v_err_coast_max)
        << "off " << off.v_err_coast_max << ", safeguards " << fl.v_err_coast_max;
    EXPECT_EQ(fl.st.dv_latches, fl.st.dv_latch_releases);
    EXPECT_EQ(fl.held_last, 0u);
}

TEST(DopplerChange, TheMosaicFlightSafeguardsTakeAnyHeadingWithNoMagnetometerHeading)
{
    // No magnetometer on the pad (the V9's today): the heading is the start's
    // guess, any distance off. With only the 10 deg attitude allowance, a
    // guess 120-180 deg off fails the boost's epochs -- the IMU's push across
    // the ground turned the wrong way -- and the latch holds the Dopplers out.
    // With any heading allowed about the vertical nothing is held, and the
    // filter is the one without the check, bit for bit.
    for (double hdg : {120.0, -150.0, 180.0})
    {
        SCOPED_TRACE(hdg);
        DvFlight o;
        o.seed_hdg_deg = hdg;
        o.cfg = dvCfg(RawGnssShadow::kDvOff);
        gnss_raw::applyMosaicFlightSafeguards(o.cfg);
        RawGnssShadow::Config fl_cfg = o.cfg;
        o.cfg.dv_check = RawGnssShadow::kDvOff;
        const DvRun off = flyDv(o);
        o.cfg = fl_cfg;
        const DvRun fl = flyDv(o);
        EXPECT_EQ(fl.st.dv_hdg_unset, 1);
        EXPECT_GT(fl.st.dv_checks, 50u);
        EXPECT_EQ(fl.st.dv_epoch_fails, 0u);
        EXPECT_EQ(fl.st.dv_latches, 0u);
        EXPECT_EQ(fl.st.dv_held_rr, 0u);
        EXPECT_EQ(0, std::memcmp(off.nav.vel_ned, fl.nav.vel_ned, sizeof(off.nav.vel_ned)));
        EXPECT_EQ(0, std::memcmp(off.nav.quat, fl.nav.quat, sizeof(off.nav.quat)));
        // without it (RC1, 357e7021) the boost's epochs fail and the latch holds the Dopplers out. RC1's filter:
        // its accelerometer bias free to 0.1 g (p0_abias to 2026-12-14), which on this pad of 3 s takes the wrong
        // heading's push (from 120 deg, 0.98 m/s^2 of bias and 5.6 deg of tilt by burnout, the heading turned 21)
        o.cfg.dv_hdg_unset_deg = 0.0;
        const DvRun now = flyDv(o);
        o.cfg.ekf.p0_abias = 0.981;
        const DvRun rc1 = flyDv(o);
        EXPECT_EQ(rc1.st.dv_hdg_unset, 0);
        EXPECT_GT(rc1.st.dv_epoch_fails, 0u);
        EXPECT_GE(rc1.st.dv_latches, 1u);
        EXPECT_GT(rc1.st.dv_held_rr, 0u);
        // with p0_abias's 0.1 m/s^2 the filter turns the heading itself (76 deg of the 120 by burnout, its tilt
        // 2.8 deg off for 5.6): no epoch fails from 120 or -150, and from 180, where the filter's own update
        // cannot start, 10 do for RC1's 34
        EXPECT_EQ(now.st.dv_hdg_unset, 0);
        EXPECT_LT(now.st.dv_epoch_fails, rc1.st.dv_epoch_fails);
        EXPECT_LT(now.st.dv_held_rr, rc1.st.dv_held_rr);
        if (std::fabs(hdg) < 170.0)
            EXPECT_LE(now.st.dv_epoch_fails, rc1.st.dv_epoch_fails / 4);
    }
    // a stale receiver is still held out with the heading that far off: its
    // closing tail is a change along the climb, the vertical's
    DvFlight o;
    o.seed_hdg_deg = 150.0;
    o.stale = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
    o.cfg = dvCfg(RawGnssShadow::kDvOff);
    gnss_raw::applyMosaicFlightSafeguards(o.cfg);
    const RawGnssShadow::Config fl_cfg = o.cfg;
    o.cfg.dv_check = RawGnssShadow::kDvOff;
    const DvRun off = flyDv(o);
    o.cfg = fl_cfg;
    const DvRun fl = flyDv(o);
    EXPECT_GT(fl.st.dv_epoch_fails, 0u);
    EXPECT_GT(fl.st.dv_held_epochs, 0u);
    EXPECT_LT(fl.v_err_coast_max, 0.5 * off.v_err_coast_max)
        << "off " << off.v_err_coast_max << ", safeguards " << fl.v_err_coast_max;
}

namespace
{

// q (scalar first, body -> NED) turned by the body rate w (rad/s) over dt
void turnQuat(double q[4], const double w[3], double dt)
{
    const double wn = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    if (!(wn > 0.0))
        return;
    const double s = std::sin(0.5 * wn * dt) / wn;
    const double d[4] = {std::cos(0.5 * wn * dt), s * w[0], s * w[1], s * w[2]};
    const double r[4] = {q[0] * d[0] - q[1] * d[1] - q[2] * d[2] - q[3] * d[3],
                         q[0] * d[1] + q[1] * d[0] + q[2] * d[3] - q[3] * d[2],
                         q[0] * d[2] - q[1] * d[3] + q[2] * d[0] + q[3] * d[1],
                         q[0] * d[3] + q[1] * d[2] - q[2] * d[1] + q[3] * d[0]};
    for (int i = 0; i < 4; ++i)
        q[i] = r[i];
}

}  // namespace

TEST(DopplerChange, TheNosesTurnInFloatIsTheDoublesWithinTenPpm)
{
    // dv_lever_mode 1 tracks the nose's own turn in float (NoseTurn<float>, as the shadow flies it). Against the
    // same in double, from the same float attitude and rate, 100 steps a second for 3 s: a coast weathercocking
    // (a 2 Hz sine of 0.6 rad/s about body y) under a roll of 0, 1, 5 and 15 rev/s. Each 0.1 s check's allowance,
    // the arm (0.3 m) times |dn'| + 2 age |n''|max (age 60 ms), within 1e-5 of the double's. A pure roll has none
    // in either.
    for (double rev : {0.0, 1.0, 5.0, 15.0})
    {
        SCOPED_TRACE(rev);
        for (bool weathercock : {true, false})
        {
            dvc::NoseTurn<float> nf;
            dvc::NoseTurn<double> nd;
            double q[4] = {0.69, 0.08, -0.71, 0.12};      // the nose a few degrees off vertical
            const double qn = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
            for (double& c : q)
                c /= qn;
            double worst = 0.0, smallest = 1e9;
            int checks = 0;
            for (int k = 1; k <= 300; ++k)
            {
                const double t = 0.01 * k;
                const double w[3] = {rev * 2.0 * kPi, weathercock ? 0.6 * std::sin(2.0 * kPi * 2.0 * t) : 0.0, 0.0};
                turnQuat(q, w, 0.01);
                const float qf[4] = {float(q[0]), float(q[1]), float(q[2]), float(q[3])};
                const float wf[3] = {float(w[0]), float(w[1]), float(w[2])};
                nf.step(qf, wf, 0.01f);
                nd.step(qf, wf, 0.01);
                if (k % 10 != 0)
                    continue;
                const double af = 0.3 * (double(nf.change()) + 2.0 * 0.06 * double(nf.ndd_peak));
                const double ad = 0.3 * (nd.change() + 2.0 * 0.06 * nd.ndd_peak);
                if (!weathercock)
                {
                    EXPECT_EQ(af, 0.0) << t;
                    EXPECT_EQ(ad, 0.0) << t;
                }
                else if (k > 10)                          // the first check's interval starts before the first step
                {
                    worst = std::max(worst, std::fabs(af - ad) / ad);
                    smallest = std::min(smallest, ad);
                    checks++;
                }
                nf.rebase();
                nd.rebase();
            }
            if (weathercock)
            {
                EXPECT_EQ(checks, 29);
                EXPECT_GT(smallest, 0.01);                 // every check's allowance is a real one
                EXPECT_LT(worst, 1e-5);
            }
        }
    }
}

TEST(DopplerChange, ThePitchOverUnderARollIsTheNosesOwnTurnInNed)
{
    // The nose pitching over at a steady 0.5 rad/s about an axis fixed in NED, the body rolling about the nose at 0
    // and 5 rev/s (the gyro's rate: the pitch-over's turned into the body, plus the roll). n' = C (w x x) turns with
    // the nose at 0.5 rad/s, roll or none: over each 0.1 s check it changes by 2 x 0.5 sin(0.025) = 0.025 rad/s, and
    // |n''| is 0.5^2 = 0.25 rad/s^2 a step. Taken in the body (w x x not turned) or turned the wrong way (NED ->
    // body), n' would turn with the roll as well: about 1.0 rad/s over a check at 5 rev/s, half a turn. So the
    // allowance, the arm (0.3 m) times |dn'| + 2 age |n''|max (age 60 ms), is 0.0165 m/s at either roll.
    const double W = 0.5, dt = 0.01, T = 0.1;
    auto qmul = [](const double a[4], const double b[4], double r[4]) {
        r[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
        r[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
        r[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
        r[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
    };
    // v turned by q (scalar first): q v q*, or with conj q* v q
    auto turn = [&](const double q[4], const double v[3], bool conj, double o[3]) {
        const double qq[4] = {q[0], conj ? -q[1] : q[1], conj ? -q[2] : q[2], conj ? -q[3] : q[3]};
        const double qc[4] = {qq[0], -qq[1], -qq[2], -qq[3]};
        const double vq[4] = {0.0, v[0], v[1], v[2]};
        double a[4], b[4];
        qmul(qq, vq, a);
        qmul(a, qc, b);
        for (int i = 0; i < 3; ++i)
            o[i] = b[i + 1];
    };
    double q0[4] = {0.69, 0.08, -0.71, 0.12};             // the nose a few degrees off vertical
    const double qn = std::sqrt(q0[0] * q0[0] + q0[1] * q0[1] + q0[2] * q0[2] + q0[3] * q0[3]);
    for (double& c : q0)
        c /= qn;
    const double x[3] = {1.0, 0.0, 0.0};
    double n0[3];
    turn(q0, x, false, n0);
    // the pitch-over's axis: across the nose, fixed in NED
    double ax[3] = {n0[1] * x[2] - n0[2] * x[1], n0[2] * x[0] - n0[0] * x[2], n0[0] * x[1] - n0[1] * x[0]};
    const double an = std::sqrt(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
    for (double& c : ax)
        c /= an;
    const double want_dn = 2.0 * W * std::sin(0.5 * W * T);           // 0.0249974
    const double want_ndd = 2.0 * W * std::sin(0.5 * W * dt) / dt;    // 0.2499997
    double allow[2] = {};
    int r = 0;
    for (double rev : {0.0, 5.0})
    {
        SCOPED_TRACE(rev);
        const double p = rev * 2.0 * kPi;
        dvc::NoseTurn<float> nf;
        int checks = 0;
        for (int k = 1; k <= 200; ++k)
        {
            // q(t) = (the pitch-over by W t about ax, in NED) q0 (the roll by p t about the nose, in the body)
            const double t = dt * k;
            const double qw[4] = {std::cos(0.5 * W * t), ax[0] * std::sin(0.5 * W * t), ax[1] * std::sin(0.5 * W * t),
                                  ax[2] * std::sin(0.5 * W * t)};
            const double qr[4] = {std::cos(0.5 * p * t), std::sin(0.5 * p * t), 0.0, 0.0};
            double a[4], q[4];
            qmul(qw, q0, a);
            qmul(a, qr, q);
            // the body's rate: W ax turned into the body, and the roll
            const double wn[3] = {W * ax[0], W * ax[1], W * ax[2]};
            double wb[3];
            turn(q, wn, true, wb);
            wb[0] += p;
            const float qf[4] = {float(q[0]), float(q[1]), float(q[2]), float(q[3])};
            const float wf[3] = {float(wb[0]), float(wb[1]), float(wb[2])};
            nf.step(qf, wf, float(dt));
            if (k % 10 != 0)
                continue;
            if (k > 10)                                   // the first check's interval starts before the first step
            {
                EXPECT_NEAR(nf.change(), want_dn, 2e-4) << t;
                EXPECT_NEAR(nf.ndd_peak, want_ndd, 2e-3) << t;
                allow[r] = 0.3 * (double(nf.change()) + 2.0 * 0.06 * double(nf.ndd_peak));
                checks++;
            }
            nf.rebase();
        }
        EXPECT_EQ(checks, 19);
        r++;
    }
    EXPECT_NEAR(allow[0], 0.3 * (want_dn + 0.12 * want_ndd), 1e-4);
    EXPECT_NEAR(allow[1], allow[0], 1e-4);
}

// ------------------------------------------------------- the window started over as a step's latch lets go

namespace
{

// a step the epoch's own test catches, coming back over burst_back_s (the V10's 11-21 boost: the board's loops
// pushed off together, then right): the check as the mosaic, PX1105R and gnss-sdr-dev images fly it, the window
// restart on or off
DvRun flyStep(double amp, double back_s, bool restart)
{
    DvFlight o;
    o.burst_from = 3.6;
    o.burst_s = 0.1;
    o.burst_mps = amp;
    o.burst_back_s = back_s;
    o.seed_hdg_deg = 20.0;
    o.span_from = 3.6;
    o.span_to = 6.0;
    o.cfg = dvCfg(RawGnssShadow::kDvAct);
    o.cfg.dv_window_s = 1.0;
    o.cfg.dv_latch_k = 5.0;
    o.cfg.dv_window_restart = restart;
    return flyDv(o);
}

}  // namespace

// ---- one satellite steadily wrong (stuck_sat_guard) as the latch lets go

// Six satellites, one of them (bad) 9.5 m/s off from from_s to the end, the
// receiver's velocity 6 m/s off with it for the first 0.3 s: the latch comes
// on, and what lets it go is a fit with the bad one in it.
DvFlight stuckFlight(bool guard, int bad, double from_s)
{
    DvFlight o;
    o.cfg = dvCfg(RawGnssShadow::kDvOff);
    gnss_raw::applyPx1105rFlightSafeguards(o.cfg);
    o.cfg.ekf.rr_lag_s = 0.0;            // this sky's Dopplers are on time
    o.cfg.stuck_sat_guard = guard;
    o.view = {0, 3, 4, 6, 8, 9};
    o.off_sat = bad;
    o.off_mps = 9.5;
    o.off_from = from_s;
    o.burst_from = from_s;
    o.burst_s = 0.3;
    o.burst_mps = 6.0;
    return o;
}

TEST(DopplerChange, AStuckSatelliteDoesNotHoldTheOthersOut)
{
    // without the guard the fit keeps all six, reads a velocity that is the bad one's, and holds them all out to
    // the end of the run; with it five agree, the latch lets go in the coast's first second, and the bad one stays
    // out of the update
    for (const int bad : {0, 3, 4, 8})
    {
        const DvRun b = flyDv(stuckFlight(false, bad, 4.0)), a = flyDv(stuckFlight(true, bad, 4.0));
        EXPECT_EQ(b.st.dv_latches, 1u) << bad;
        EXPECT_EQ(b.st.dv_latch_releases, 0u) << bad;
        EXPECT_EQ(b.held_last, 60u) << bad;
        EXPECT_EQ(b.st.dv_release_holds + b.st.dv_release_frees, 0u) << bad;
        EXPECT_EQ(a.st.dv_latches, 1u) << bad;
        EXPECT_EQ(a.st.dv_latch_releases, 1u) << bad;
        EXPECT_LT(a.release_t, 5.5) << bad;
        EXPECT_EQ(a.st.dv_release_holds, 1u) << bad;
        EXPECT_GE(a.held_after_release, 9u) << bad;       // for dv_hold_s, ten epochs, and no other one
        EXPECT_LE(a.held_after_release, 10u) << bad;
        EXPECT_EQ(a.held_last, 0u) << bad;
        EXPECT_LT(a.v_err_coast_max, 0.6) << bad;
    }
}

TEST(DopplerChange, ASatelliteHeldForAnothersFaultIsLetBackAsTheLatchGoes)
{
    // the step had the check's own fit put a good one on hold with the bad: it is within the release's fit, and
    // goes back in with the latch, for good: only the bad one is held after it (its window's sum, still charged
    // with the step, held the good one again from the next epoch)
    for (const int bad : {0, 3, 6, 9})
    {
        const DvRun a = flyDv(stuckFlight(true, bad, 4.0));
        EXPECT_EQ(a.st.dv_latch_releases, 1u) << bad;
        EXPECT_GE(a.st.dv_release_frees, 1u) << bad;
        EXPECT_GE(a.held_after_release, 9u) << bad;
        EXPECT_LE(a.held_after_release, 10u) << bad;
        EXPECT_LT(a.v_err_coast_max, 0.6) << bad;
    }
    // where the ones the fit kept do not agree with one another -- each 0.135 m/s off, one up and the next down,
    // the held one right again just before -- being near their fit clears nobody
    for (const int bad : {0, 3})
    {
        DvFlight o = stuckFlight(true, bad, 4.0);
        o.off_to = 4.45;
        o.scatter_mps = 0.135;
        const DvRun a = flyDv(o);
        EXPECT_EQ(a.st.dv_latch_releases, 1u) << bad;
        EXPECT_EQ(a.st.dv_release_frees, 0u) << bad;
        o.scatter_mps = 0.0;
        const DvRun b = flyDv(o);
        EXPECT_EQ(b.st.dv_latch_releases, 1u) << bad;
        EXPECT_GE(b.st.dv_release_frees, 1u) << bad;
    }
}

TEST(DopplerChange, UnderThrustTheLatchLetsGoAsBefore)
{
    // the same, over 0.8 s before burnout: the five agree from 3.7 s on, but under thrust the Dopplers' own lag
    // and stress can look like one satellite's fault, and the guard waits for the motor to end
    for (const int bad : {0, 3, 4, 6, 8, 9})
    {
        const DvRun a = flyDv(stuckFlight(true, bad, 3.4));
        EXPECT_EQ(a.releases_at_burn, 0u) << bad;
        EXPECT_EQ(a.st.dv_latch_releases, 1u) << bad;
        EXPECT_GT(a.release_t, 4.5 + 0.05) << bad;
        EXPECT_LT(a.release_t, 5.5) << bad;
    }
    // with no boost level set there is no telling, and the latch is as without the guard
    DvFlight o = stuckFlight(true, 0, 4.0);
    o.cfg.boost_screen_g = 0.0;
    const DvRun n = flyDv(o);
    EXPECT_EQ(n.st.dv_latch_releases, 0u);
    EXPECT_EQ(n.st.dv_release_holds, 0u);
}

TEST(DopplerChange, TheGuardLeavesAReceiversFaultToTheLatch)
{
    // every satellite off together for 0.3 s, and none on its own: the latch and its release are to the bit what
    // they are without the guard
    for (const double from : {3.4, 4.0, 5.5})
    {
        DvFlight o = stuckFlight(false, -1, from);
        const DvRun b = flyDv(o);
        o.cfg.stuck_sat_guard = true;
        const DvRun a = flyDv(o);
        EXPECT_EQ(a.st.dv_latches, 1u) << from;
        EXPECT_EQ(a.st.dv_latch_releases, 1u) << from;
        EXPECT_EQ(a.st.dv_release_holds, 0u) << from;
        EXPECT_EQ(a.release_t, b.release_t) << from;
        EXPECT_EQ(a.st.dv_held_rr, b.st.dv_held_rr) << from;
        EXPECT_EQ(a.v_err_coast_max, b.v_err_coast_max) << from;
        EXPECT_EQ(a.v_err_end, b.v_err_end) << from;
    }
}

TEST(DopplerChange, WhatTheGuardAsksOfTheVerticalChecksFit)
{
    // a filter v_err off the truth's velocity, the screen's fit on this sky's ten Dopplers
    const auto screened = [](const double v_err[3], const std::vector<int>& view, int bad, double mps) {
        RawGnssEKFParams p;
        p.rr_lag_s = 0.0;
        auto f = std::make_unique<RawGnssEKF<double>>(p);
        const double q[4] = {1, 0, 0, 0}, still[3] = {0.0, 0.0, -kG}, w0[3] = {0, 0, 0}, v0[3] = {0, 0, 0};
        f->init(kLla0, v_err, q, 0.0);
        f->setQuaternion(q);
        for (int i = 0; i < 40; ++i)
            f->propagate(still, w0, 0.005);
        double r0[3];
        geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r0);
        const auto all = measure(makeSky(kLla0), r0, v0, 100.0, -3.0);
        std::vector<RawMeas> m;
        for (int i : view)
        {
            m.push_back(all[static_cast<size_t>(i)]);
            if (i == bad)
                m.back().rr += mps;
        }
        gnss_raw::RawGnssStats st{};
        f->screenRangeRates(m.data(), static_cast<int>(m.size()), 0.0, st, true);
        return std::make_pair(std::move(f), st);
    };
    const std::vector<int> ten = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
    const double right[3] = {0.0, 0.0, 0.0}, off[3] = {40.0, 0.0, 0.0};
    // the filter right: all ten agree with it, or all but the bad one
    {
        const auto r = screened(right, ten, -1, 0.0);
        EXPECT_EQ(r.second.screen_fit_n, 10);
        EXPECT_EQ(r.first->dopplersWithFilter(3.0), 10);
        const auto b = screened(right, ten, 3, 30.0);
        EXPECT_EQ(b.second.screen_fit_n, 9);
        EXPECT_EQ(b.second.screen_fit_out, 1);
        EXPECT_EQ(b.first->dopplersWithFilter(3.0), 9);
        // counted whether the fit kept it or not: at 31 m/s it is with the rest
        EXPECT_EQ(b.first->dopplersWithFilter(15.5), 10);
    }
    // 40 m/s off to the north: the most within 3 m/s either side of one offset, counted here from the sky
    {
        const auto r = screened(off, ten, -1, 0.0);
        EXPECT_EQ(r.second.screen_fit_n, 10);
        const double az[10] = {0, 60, 130, 200, 290, 30, 170, 250, 100, 320};
        const double el[10] = {70, 35, 20, 50, 25, 15, 60, 40, 45, 55};
        std::vector<double> d;
        for (int i = 0; i < 10; ++i)
            d.push_back(40.0 * std::cos(el[i] * kPi / 180.0) * std::cos(az[i] * kPi / 180.0));
        std::sort(d.begin(), d.end());
        int most = 0;
        for (size_t i = 0; i < d.size(); ++i)
            most = std::max(most, static_cast<int>(std::upper_bound(d.begin(), d.end(), d[i] + 6.0) - d.begin())
                                      - static_cast<int>(i));
        EXPECT_LT(most, 6);
        EXPECT_EQ(r.first->dopplersWithFilter(3.0), most);
    }
    // the spread: the velocity's error for each m/s of the Dopplers', whatever their sigmas; five close together
    // are the worse
    {
        const auto r = screened(right, ten, -1, 0.0);
        const auto five = screened(right, {0, 3, 6, 8, 9}, -1, 0.0);
        const double wide = r.first->velocityFitSpread(), close = five.first->velocityFitSpread();
        std::vector<dvc::Row> rows(10);
        const double az[10] = {0, 60, 130, 200, 290, 30, 170, 250, 100, 320};
        const double el[10] = {70, 35, 20, 50, 25, 15, 60, 40, 45, 55};
        for (int i = 0; i < 10; ++i)
        {
            dvc::Row& q = rows[static_cast<size_t>(i)];
            const double e = el[i] * kPi / 180.0, a = az[i] * kPi / 180.0;
            q.u[0] = std::cos(e) * std::cos(a);
            q.u[1] = std::cos(e) * std::sin(a);
            q.u[2] = -std::sin(e);
            q.z = 0.0;
            q.s = 1.0;
            q.in = true;
        }
        double x[4], C[4][4];
        ASSERT_TRUE(dvc::solve(rows.data(), 10, x, C));
        EXPECT_NEAR(wide, std::sqrt(C[0][0] + C[1][1] + C[2][2]), 0.02 * wide);
        for (int i : {1, 2, 4, 5, 7})
            rows[static_cast<size_t>(i)].in = false;
        ASSERT_TRUE(dvc::solve(rows.data(), 10, x, C));
        EXPECT_NEAR(close, std::sqrt(C[0][0] + C[1][1] + C[2][2]), 0.02 * close);
        EXPECT_GT(close, 2.0 * wide);
    }
    // with no fit there is no velocity to take
    RawGnssEKF<double> none{RawGnssEKFParams()};
    EXPECT_GE(none.velocityFitSpread(), 1.0e9);
    EXPECT_EQ(none.dopplersWithFilter(3.0), 0);
}

TEST(DopplerChange, AStepsLatchLetsGoAndTheWindowStartsOver)
{
    // 15 m/s in one epoch mid-boost, back over 1 s: the epoch's own test catches the step and latches; without
    // the restart the window, carrying the step, fails the epochs after it for most of its memory and the latch
    // cannot let go; with it the latch lets go once the Dopplers agree with the filter again, the window starts
    // over then, and the filter is no worse off for the Dopplers it gets back
    const DvRun flown = flyStep(15.0, 1.0, false);
    const DvRun rs = flyStep(15.0, 1.0, true);
    EXPECT_GE(flown.st.dv_latches, 1u);
    EXPECT_GE(rs.st.dv_latches, 1u);
    EXPECT_EQ(flown.st.dv_window_restarts, 0u);
    EXPECT_GE(rs.st.dv_window_restarts, 1u);
    EXPECT_GT(flown.st.dv_epoch_win_fails, 10u);
    EXPECT_LT(rs.st.dv_held_rr, flown.st.dv_held_rr / 2) << "flown " << flown.st.dv_held_rr << ", restart "
                                                           << rs.st.dv_held_rr;
    EXPECT_LE(rs.v_err_span_max, flown.v_err_span_max + 0.05);
    EXPECT_LE(rs.v_err_coast_max, flown.v_err_coast_max + 0.05);
}

TEST(DopplerChange, AStepsLatchIsNeverHeldLongerForTheRestart)
{
    // the restart at the latch's release, not at the failed epoch: zeroed there, the window would see a step's
    // gradual return alone, as a drift, and hold it longer than the step and its return cancelling (8 m/s back
    // over 0.6 s held 50 Dopplers as flown, 240 so)
    for (double amp : {8.0, 15.0})
        for (double back : {0.0, 0.6, 1.0, 1.5})
        {
            const DvRun flown = flyStep(amp, back, false);
            const DvRun rs = flyStep(amp, back, true);
            EXPECT_LE(rs.st.dv_held_rr, flown.st.dv_held_rr) << amp << " m/s back over " << back << " s";
        }
}

TEST(DopplerChange, TheRestartLeavesTheWindowsOwnWorkAlone)
{
    // a slow drift no epoch shows is still the window's (no latch, nothing to restart) ...
    DvFlight o;
    o.drift_sat = 7;
    o.drift_mps2 = 0.6;
    o.cfg = dvCfg(RawGnssShadow::kDvObserve);
    o.cfg.dv_window_s = 1.0;
    const DvRun win = flyDv(o);
    o.cfg.dv_window_restart = true;
    const DvRun win_rs = flyDv(o);
    EXPECT_GT(win_rs.st.dv_sat_win_fails, 0u);
    EXPECT_EQ(win_rs.st.dv_sat_win_fails, win.st.dv_sat_win_fails);
    EXPECT_EQ(win_rs.st.dv_window_restarts, 0u);
    // ... and a receiver that ramped away and stays there stays latched out
    DvFlight r;
    r.coh_from = 4.7;
    r.coh_rate = 3.0;
    r.coh_max = 6.0;
    r.cfg = dvCfg(RawGnssShadow::kDvAct);
    r.cfg.dv_window_s = 1.0;
    r.cfg.dv_latch_k = 5.0;
    r.cfg.dv_window_restart = true;
    const DvRun latch = flyDv(r);
    EXPECT_GE(latch.st.dv_latches, 1u);
    EXPECT_GT(latch.held_last, 50u);
    EXPECT_LT(latch.v_err_end, 1.0);
}

// -------------------------------------------- the latch's coast release (dv_coast_release_s)

TEST(DopplerChange, TheLargestPullIsEachSatelliteLeftOutInTurn)
{
    // largestPull, off the fit alone, against the fit done again without each satellite
    const double w[3] = {0.3, -0.2, 1.1};
    auto r = rowsFor(w, 0.7, 10);
    for (int i = 0; i < 10; ++i)
    {
        r[static_cast<size_t>(i)].z += 0.08 * std::sin(3.1 * i + 0.4);
        r[static_cast<size_t>(i)].in = true;
    }
    r[3].in = false;                      // one kept out at the start: no part of it
    const dvc::Fit f = dvc::fit(r.data(), 10, 5.0, 6, true);
    ASSERT_TRUE(f.ok);
    ASSERT_EQ(f.nin, 9);
    double most = 0.0;
    for (size_t i = 0; i < 10; ++i)
    {
        if (!r[i].in)
            continue;
        auto q = r;
        q[i].in = false;
        double x[4], C[4][4];
        ASSERT_TRUE(dvc::solve(q.data(), 10, x, C));
        most = std::max(most, std::sqrt((x[0] - f.x[0]) * (x[0] - f.x[0]) + (x[1] - f.x[1]) * (x[1] - f.x[1])
                                        + (x[2] - f.x[2]) * (x[2] - f.x[2])));
    }
    EXPECT_GT(most, 0.01);
    EXPECT_NEAR(dvc::largestPull(r.data(), 10, f), most, 1e-9);
    // four satellites fit anything: each is the whole of its part, and the pull is past any bound
    auto r4 = rowsFor(w, 0.7, 4);
    const dvc::Fit f4 = dvc::fit(r4.data(), 4, 5.0);
    ASSERT_TRUE(f4.ok);
    r4[0].e = 1.0e-3;
    EXPECT_GT(dvc::largestPull(r4.data(), 4, f4), 1.0e3);
}

namespace
{

// The IMU's vertical 12 m/s off by burnout (4.5 s), the receiver right throughout, no barometer: the boost's epochs fail
// (their change is not the IMU's) and latch, and from then on right Dopplers stand 12 m/s off the filter. The
// pseudoranges once a second and 10 m, as a receiver's are taken: this sky's, exact, 1 m and ten a second, would
// carry the velocity back on their own
DvFlight wrongImu(double release_s)
{
    DvFlight o;
    o.imu_down_mps = 12.0;
    o.t_end = 14.0;
    o.cfg = dvCfg(RawGnssShadow::kDvAct);
    o.cfg.dv_window_s = 1.0;
    o.cfg.dv_window_restart = true;
    o.cfg.dv_latch_k = 5.0;
    o.cfg.dv_coast_release_s = release_s;
    o.cfg.pr_period_s = 1.0;
    o.pr_sigma_m = 10.0;
    return o;
}

}  // namespace

TEST(DopplerChange, RightDopplersHeldForAWrongImuComeBackInTheCoast)
{
    const DvRun off = flyDv(wrongImu(0.0));
    EXPECT_EQ(off.st.dv_latches, 1u);
    EXPECT_EQ(off.st.dv_latch_releases, 0u);
    EXPECT_GT(off.held_last, 50u) << "held to the end";
    EXPECT_GT(off.v_err_end, 5.0);
    DvFlight o = wrongImu(1.0);
    o.clk_mps = 150.0;                    // half a part in a million, a receiver's own: the release takes its rate too
    const DvRun on = flyDv(o);
    EXPECT_LT(on.v_err_released_max, 0.3) << "right from the release's own step on";
    EXPECT_LT(on.clk_err_released_max, 0.3);
    EXPECT_EQ(on.st.dv_latches, 1u) << "and none after the release: the velocity's jump is no change of the IMU's";
    EXPECT_EQ(on.st.dv_coast_releases, 1u);
    EXPECT_EQ(on.st.dv_latch_releases, 1u);
    EXPECT_EQ(on.held_last, 0u);
    EXPECT_LT(on.v_err_end, 0.3) << "without it " << off.v_err_end;
    // and the height the wrong velocity had carried off (43 m at the release) comes back with the codes, the position
    // opened with it: 21 m off at the end, 30 with it not
    EXPECT_GT(off.down_err_end, 60.0);
    EXPECT_LT(on.down_err_end, 25.0);
}

TEST(DopplerChange, TheGuardsHoldsGoWithTheCoastReleaseToo)
{
    // one of the ten steadily off, all along: the release takes the nine's velocity, and with stuck_sat_guard the
    // tenth is held out for dv_hold_s from there, ten epochs, as when the latch lets go by itself
    for (const int bad : {0, 3, 7})
        for (const double mps : {-6.0, 4.0})
        {
            DvFlight o = wrongImu(1.0);
            o.stuck = {{bad, mps}};
            const DvRun b = flyDv(o);
            o.cfg.stuck_sat_guard = true;
            const DvRun a = flyDv(o);
            for (const DvRun* r : {&a, &b})
            {
                EXPECT_EQ(r->st.dv_coast_releases, 1u) << bad << " " << mps;
                EXPECT_LT(r->v_err_released_max, 0.3) << bad << " " << mps;
            }
            EXPECT_EQ(b.st.dv_release_holds, 0u) << bad << " " << mps;
            EXPECT_EQ(b.held_after_release, 0u) << bad << " " << mps;
            EXPECT_EQ(a.st.dv_release_holds, 1u) << bad << " " << mps;
            EXPECT_EQ(a.st.dv_release_frees, 0u) << bad << " " << mps;
            EXPECT_GE(a.held_after_release, 9u) << bad << " " << mps;
            EXPECT_LE(a.held_after_release, 10u) << bad << " " << mps;
        }
    // and one held for a step of its own, right again as the release comes, goes back in with the rest
    for (const int bad : {0, 3, 7})
    {
        DvFlight o = wrongImu(1.0);
        o.off_sat = bad;
        o.off_mps = 6.0;
        o.off_from = 7.6;
        o.off_to = 7.8;
        const DvRun b = flyDv(o);
        o.cfg.stuck_sat_guard = true;
        const DvRun a = flyDv(o);
        EXPECT_EQ(b.st.dv_coast_releases, 1u) << bad;
        EXPECT_GE(b.held_after_release, 3u) << bad;
        EXPECT_EQ(a.st.dv_coast_releases, 1u) << bad;
        EXPECT_EQ(a.st.dv_release_frees, 1u) << bad;
        EXPECT_EQ(a.held_after_release, 0u) << bad;
        EXPECT_LT(a.v_err_released_max, 0.3) << bad;
    }
}

TEST(DopplerChange, TheCoastReleasesHoldIsTheDopplersNotTheClocks)
{
    // latched in the boost, no epochs at all from 6 to 9 s: 5.7 s after the latch the Dopplers are back, and have
    // their own five seconds to wait -- what a loss leaves can be wrong for a while, and none was seen meanwhile
    DvFlight o = wrongImu(1.0);
    o.gone_from = 6.0;
    o.gone_to = 9.0;
    o.t_end = 13.9;
    const DvRun waiting = flyDv(o);
    EXPECT_GE(waiting.st.dv_latches, 1u);
    EXPECT_EQ(waiting.st.dv_coast_releases, 0u);
    o.t_end = 14.6;
    EXPECT_EQ(flyDv(o).st.dv_coast_releases, 1u);
    // a gap of a few epochs is none
    o.gone_to = 6.4;
    o.t_end = 9.0;
    EXPECT_EQ(flyDv(o).st.dv_coast_releases, 1u);
}

TEST(DopplerChange, TheCoastReleaseWantsMostOfTheSky)
{
    // ten satellites: two stuck and eight that agree is enough; three stuck and seven that agree is not -- with so
    // much of the sky left out, which part is right is not so sure
    DvFlight o = wrongImu(1.0);
    o.stuck = {{0, 20.0}, {1, -30.0}};
    EXPECT_EQ(flyDv(o).st.dv_coast_releases, 1u);
    o.stuck = {{0, 20.0}, {1, -30.0}, {3, 40.0}};
    const DvRun on = flyDv(o);
    EXPECT_GE(on.st.dv_latches, 1u);
    EXPECT_EQ(on.st.dv_coast_releases, 0u);
}

TEST(DopplerChange, TheCoastReleaseWaitsItsFiveSecondsPastTheBoost)
{
    // latched in the boost (after 3.0 s): still held a little under 5 s later, let go soon after it
    DvFlight o = wrongImu(1.0);
    o.t_end = 7.9;
    EXPECT_EQ(flyDv(o).st.dv_coast_releases, 0u);
    o.t_end = 9.0;
    EXPECT_EQ(flyDv(o).st.dv_coast_releases, 1u);
    // and never under thrust, however long it has held: a burn to 10 s, let go 1.5 s after it
    o.t_burn = 10.0;
    o.t_end = 11.4;
    EXPECT_EQ(flyDv(o).st.dv_coast_releases, 0u);
    o.t_end = 12.0;
    EXPECT_EQ(flyDv(o).st.dv_coast_releases, 1u);
}

TEST(DopplerChange, TheCoastReleaseLeavesAReceiverThatWentWrongInTheCoastOut)
{
    // the filter right, and the whole receiver 6 m/s off from 4.9 s on, steady and agreed (as
    // TheLatchKeepsOutAReceiverThatRampedAwayAndStays): the coast's Dopplers were fused before it went, so the
    // fault is the receiver's and it stays out, however long, the filter as it is without the release
    DvFlight o = wrongImu(1.0);
    o.imu_down_mps = 0.0;
    o.coh_from = 4.9;
    o.coh_rate = 3.0;
    o.coh_max = 6.0;
    const DvRun on = flyDv(o);
    EXPECT_GE(on.st.dv_latches, 1u);
    EXPECT_EQ(on.st.dv_latch_releases, 0u);
    EXPECT_GT(on.held_last, 50u);
    o.cfg.dv_coast_release_s = 0.0;
    const DvRun off = flyDv(o);
    EXPECT_EQ(on.v_err_end, off.v_err_end);
    EXPECT_LT(on.v_err_end, 2.0) << "what it took of the ramp before the latch, not the 6 m/s";
}

TEST(DopplerChange, ACoastReleaseThatTookAWrongReceiverIsUndone)
{
    // the cost of the release and its cure: the IMU right and the whole receiver 12 m/s off from the boost to 11 s,
    // following every change: taken after the five seconds. Right again, it is latched out for the jump, and comes
    // back at once: it stands where the IMU alone had the filter
    DvFlight o = wrongImu(1.0);
    o.imu_down_mps = 0.0;
    o.coh_from = 3.5;
    o.coh_rate = 1.0e3;
    o.coh_max = 12.0;
    o.coh_to = 11.0;
    o.t_end = 10.9;
    const DvRun taken = flyDv(o);
    EXPECT_EQ(taken.st.dv_coast_releases, 1u);
    EXPECT_GT(taken.v_err_end, 10.0);
    o.t_end = 12.0;
    const DvRun undone = flyDv(o);
    EXPECT_EQ(undone.st.dv_coast_releases, 2u);
    EXPECT_LT(undone.v_err_end, 0.5);
    // a barometer back by then sees the vertical alone, and does not stand in its way
    o.baro_hz = 25.0;
    o.baro_from = 10.5;
    const DvRun baro = flyDv(o);
    EXPECT_EQ(baro.st.dv_coast_releases, 2u);
    EXPECT_LT(baro.v_err_end, 0.5);
    o.baro_hz = 0.0;
    // once: wrong by the same again it stays out, and the filter right
    o.coh2_from = 13.0;
    o.t_end = 20.0;
    const DvRun again = flyDv(o);
    EXPECT_EQ(again.st.dv_coast_releases, 2u);
    EXPECT_GT(again.held_last, 50u);
    EXPECT_LT(again.v_err_end, 2.0);
}

TEST(DopplerChange, ACoastReleaseThatWasRightStays)
{
    // the IMU wrong and taken off right; then the receiver goes wrong, by other than what was taken: it stays out
    DvFlight o = wrongImu(1.0);
    o.coh_from = 10.0;
    o.coh_rate = 1.0e3;
    o.coh_max = 9.0;                      // the release took -12
    o.t_end = 20.0;
    const DvRun on = flyDv(o);
    EXPECT_EQ(on.st.dv_coast_releases, 1u);
    EXPECT_GT(on.held_last, 50u);
    EXPECT_LT(on.v_err_end, 2.0);
}

TEST(DopplerChange, TheCoastReleaseLeavesItToALiveBarometer)
{
    // the barometer fused all along and on the filter's side: it judges, and the Dopplers against them both stay out
    DvFlight o = wrongImu(1.0);
    o.baro_hz = 50.0;
    const DvRun on = flyDv(o);
    EXPECT_GE(on.st.dv_latches, 1u);
    EXPECT_EQ(on.st.dv_coast_releases, 0u);
}

TEST(DopplerChange, TheCoastReleaseTakesNoLeverVelocityFromAnUnsetHeading)
{
    // the antenna a metre out and a slow turn, 2 m/s at the antenna, the heading unknown and the other way about:
    // what the filter predicts for the antenna points the wrong way, so it has no part in the velocity taken. After
    // the step's own update, which has it in, 3.5 m/s off; 3.9 with it in the release as well
    DvFlight o = wrongImu(1.0);
    o.seed_hdg_deg = 180.0;
    o.turn_radps = 2.0;
    o.arm_m = 1.0;
    o.cfg.ekf.lever_on = true;
    o.cfg.ekf.lever_b_m[0] = 1.0;
    o.cfg.dv_hdg_unset_deg = 180.0;
    o.t_end = 9.0;
    const DvRun on = flyDv(o);
    EXPECT_EQ(on.st.dv_hdg_unset, 1);
    EXPECT_EQ(on.st.dv_coast_releases, 1u);
    EXPECT_LT(on.v_err_released_first, 3.7);
}

TEST(DopplerChange, TheCoastReleaseWantsSevenSatellites)
{
    DvFlight o = wrongImu(1.0);
    o.n_sats = 6;
    EXPECT_EQ(flyDv(o).st.dv_coast_releases, 0u);
    o.n_sats = 7;
    EXPECT_EQ(flyDv(o).st.dv_coast_releases, 1u);
}

TEST(DopplerChange, TheCoastReleaseWantsTheSatellitesToAgree)
{
    // 0.08 m/s apart, about their noise: taken. 0.22: no one of them far enough off to be left out of the fit, but
    // together four times what their noise allows
    DvFlight o = wrongImu(1.0);
    o.disagree_mps = 0.08;
    EXPECT_EQ(flyDv(o).st.dv_coast_releases, 1u);
    o.disagree_mps = 0.22;
    const DvRun on = flyDv(o);
    EXPECT_GE(on.st.dv_latches, 1u);
    EXPECT_EQ(on.st.dv_coast_releases, 0u);
}

TEST(DopplerChange, TheCoastReleaseWantsNoOneSatelliteToCarryTheVelocity)
{
    // the same 0.08 m/s under a sky drawn into the north-south plane: they agree as well, but the east velocity
    // hangs on any one of them
    DvFlight o = wrongImu(1.0);
    o.disagree_mps = 0.08;
    o.sky_east = 0.01;
    const DvRun on = flyDv(o);
    EXPECT_GE(on.st.dv_latches, 1u);
    EXPECT_EQ(on.st.dv_coast_releases, 0u);
    EXPECT_EQ(on.st.dv_latch_releases, 0u);
}

TEST(DopplerChange, TheCoastReleaseWantsAnOffsetThatStandsStill)
{
    // the receiver running away from the filter's velocity at 1.5 m/s a second: no epoch's own change shows it, the
    // window's sum does, and while it fails nothing is taken
    DvFlight o = wrongImu(1.0);
    o.imu_down_mps = 30.0;                // a step in the boost begins the latch, so it goes on the step test and the level
    o.coh_from = 5.0;
    o.coh_rate = 1.5;
    o.coh_max = 1.0e3;
    const DvRun ramp = flyDv(o);
    EXPECT_GE(ramp.st.dv_latches, 1u);
    EXPECT_EQ(ramp.st.dv_coast_releases, 0u);
    // and one going 0.7 m/s to and fro where the sky hardly sees it (the north-south plane): the change passes, the
    // satellites agree, but one epoch's offset is 1.4 m/s from the next's
    DvFlight j = wrongImu(1.0);
    j.sky_east = 0.02;
    EXPECT_EQ(flyDv(j).st.dv_coast_releases, 1u);
    j.jitter_east_mps = 0.7;
    const DvRun moving = flyDv(j);
    EXPECT_GE(moving.st.dv_latches, 1u);
    EXPECT_EQ(moving.st.dv_coast_releases, 0u);
}

TEST(DopplerChange, ObservedTheCoastReleaseTouchesNothing)
{
    // 40 m/s off, so the vertical check drops every epoch and the filter stays wrong with nothing held: the latch,
    // only counted, must not take the velocity
    DvFlight o = wrongImu(1.0);
    o.imu_down_mps = -40.0;
    o.cfg.dv_check = RawGnssShadow::kDvOff;
    const DvRun off = flyDv(o);
    EXPECT_GT(off.v_err_end, 20.0);
    o.cfg.dv_check = RawGnssShadow::kDvObserve;
    const DvRun obs = flyDv(o);
    EXPECT_EQ(obs.st.dv_coast_releases, 0u);
    EXPECT_EQ(obs.st.dv_held_rr, 0u);
    EXPECT_EQ(0, std::memcmp(off.nav.vel_ned, obs.nav.vel_ned, sizeof(off.nav.vel_ned)));
    EXPECT_EQ(0, std::memcmp(off.nav.quat, obs.nav.quat, sizeof(off.nav.quat)));
}

TEST(DopplerChange, OnlyThePx1105rsImageHasTheCoastRelease)
{
    // the same wrong IMU on each image's safeguards: the mosaic's and the gnss-sdr-dev's fly on as they did
    void (*const sets[3])(RawGnssShadow::Config&) = {gnss_raw::applyMosaicFlightSafeguards,
                                                     gnss_raw::applySdrFlightSafeguards,
                                                     gnss_raw::applyPx1105rFlightSafeguards};
    for (int i = 0; i < 3; ++i)
    {
        DvFlight o = wrongImu(0.0);
        o.cfg = dvCfg(RawGnssShadow::kDvOff);
        sets[i](o.cfg);
        o.cfg.pr_period_s = 1.0;
        o.cfg.ekf.rr_dyn_lag_s = 0.0;     // this sky's Dopplers are on time
        const DvRun run = flyDv(o);
        EXPECT_GE(run.st.dv_latches, 1u) << i;
        EXPECT_EQ(run.st.dv_coast_releases, i == 2 ? 1u : 0u) << i;
        if (i == 2)
            EXPECT_LT(run.v_err_end, 0.5);
        else
            EXPECT_GT(run.v_err_end, 5.0) << i;
    }
}

// #1626 K3: the change's rows a satellite a unit (dopplerChangeBegin, then
// dopplerChangeOne each), as the shadow's job takes them, are the whole
// check's bit for bit -- with the filter stepping between the satellites, and
// with the lines of sight shared (share_los) or each its own.
TEST(DopplerChange, TakenASatelliteAtATimeTheRowsAreTheSameBits)
{
    for (int share = 0; share < 2; ++share)
    {
        RawGnssEKFParams p;
        p.rr_lag_s = 0.0;
        p.share_los = share != 0;
        RawGnssEKF<double> whole(p), part(p);
        const double q[4] = {1, 0, 0, 0}, v_err[3] = {2.0, -1.0, 3.0};
        const auto sky = makeSky(kLla0);
        double r0[3];
        geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r0);
        const double v0[3] = {0.0, 0.0, 0.0}, still[3] = {0.0, 0.0, -kG}, w0[3] = {0, 0, 0};
        const double a_ned[3] = {1.0, 2.0, -30.0}, acc[3] = {a_ned[0], a_ned[1], a_ned[2] - kG};
        const double w1[3] = {0.3, -0.2, 0.5};
        auto m0 = measure(sky, r0, v0, 100.0, -3.0);
        std::vector<dvc::Row> rows_w(RawEpoch::kMaxObs), rows_p(RawEpoch::kMaxObs);
        DopplerRef none, ref0_w, ref0_p, ref1_w, ref1_p;
        DopplerChangeImu imu_w, imu_p;
        for (RawGnssEKF<double>* f : {&whole, &part})
        {
            f->init(kLla0, v_err, q, 0.0);
            f->setQuaternion(q);
            for (int i = 0; i < 40; ++i)
                f->propagate(still, w0, 0.005);
        }
        whole.dopplerChange(m0.data(), static_cast<int>(m0.size()), 0.0, none, ref0_w, rows_w.data(), imu_w);
        part.dopplerChange(m0.data(), static_cast<int>(m0.size()), 0.0, none, ref0_p, rows_p.data(), imu_p);
        for (RawGnssEKF<double>* f : {&whole, &part})
            for (int i = 0; i < 20; ++i)
                f->propagate(acc, w1, 0.005);
        double v1n[3], v1[3], p1n[3], dr[3], r1[3];
        for (int k = 0; k < 3; ++k)
        {
            v1n[k] = a_ned[k] * 0.1;
            p1n[k] = 0.5 * a_ned[k] * 0.01;
        }
        nedToEcef(kLla0[0], kLla0[1], v1n, v1);
        nedToEcef(kLla0[0], kLla0[1], p1n, dr);
        for (int k = 0; k < 3; ++k)
            r1[k] = r0[k] + dr[k];
        auto m1 = measure(sky, r1, v1, 100.0 - 0.3, -2.6);
        const int n = static_cast<int>(m1.size());
        const int nr = whole.dopplerChange(m1.data(), n, 0.0, ref0_w, ref1_w, rows_w.data(), imu_w);
        part.dopplerChangeBegin(0.0, ref0_p, ref1_p, imu_p);
        for (int i = 0; i < n; ++i)
        {
            part.dopplerChangeOne(m1.data(), n, i, ref0_p, ref1_p, rows_p.data(), imu_p);
            part.propagate(acc, w1, 0.005);   // the filter steps between the units
        }
        ASSERT_EQ(nr, 10) << share;
        ASSERT_EQ(part.dopplerChangeRows(), nr) << share;
        EXPECT_TRUE(imu_w.ok);
        EXPECT_EQ(imu_p.ok, imu_w.ok);
        EXPECT_EQ(imu_p.dt, imu_w.dt);
        EXPECT_EQ(std::memcmp(imu_p.dv, imu_w.dv, sizeof imu_w.dv), 0) << share;
        EXPECT_EQ(std::memcmp(imu_p.dv_sf, imu_w.dv_sf, sizeof imu_w.dv_sf), 0) << share;
        EXPECT_EQ(std::memcmp(imu_p.v_lev, imu_w.v_lev, sizeof imu_w.v_lev), 0) << share;
        for (int k = 0; k < nr; ++k)
        {
            const dvc::Row &a = rows_p[static_cast<size_t>(k)], &b = rows_w[static_cast<size_t>(k)];
            EXPECT_EQ(a.z, b.z) << share << " row " << k;
            EXPECT_EQ(a.s, b.s) << k;
            for (int c = 0; c < 3; ++c)
                EXPECT_EQ(a.u[c], b.u[c]) << k;
            EXPECT_EQ(a.im, b.im) << k;
            EXPECT_EQ(a.iref, b.iref) << k;
            EXPECT_EQ(a.iout, b.iout) << k;
        }
        ASSERT_EQ(ref1_p.n, ref1_w.n);
        EXPECT_EQ(ref1_p.valid, ref1_w.valid);
        EXPECT_EQ(ref1_p.t, ref1_w.t);
        for (int k = 0; k < ref1_w.n; ++k)
        {
            EXPECT_EQ(ref1_p.y[k], ref1_w.y[k]) << share << " ref " << k;
            EXPECT_EQ(ref1_p.s[k], ref1_w.s[k]) << k;
            EXPECT_EQ(std::memcmp(ref1_p.u[k], ref1_w.u[k], sizeof ref1_w.u[k]), 0) << k;
        }
        EXPECT_EQ(std::memcmp(ref1_p.v_ned, ref1_w.v_ned, sizeof ref1_w.v_ned), 0);
        // the filter moved on meanwhile: its state is no longer the whole's
        EXPECT_NE(part.velNed()[2], whole.velNed()[2]);
    }
}
