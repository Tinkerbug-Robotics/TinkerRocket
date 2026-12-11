// Host tests for the roll through a railed gyro (RollThrough.h; the raw
// filter's RawGnssEKF::enterRollThrough and its roll measurements;
// RawGnssShadow's Config::roll): a rocket rolling past the gyro's rail turns
// its roll at an estimated rate instead of holding all three axes, so the
// specific force of an IMU off the spin axis averages out over each turn
// instead of being integrated one way.
//
// The flights here are synthetic: a nose-up coast in free fall, the IMU
// 9.65 mm off the spin axis (Roly Poly II's fit, the study's section 3), the
// roll at 20 rev/s (its 22.6 rev/s peak, rounded down), a field of 50 uT
// dipping 60 deg. The thresholds carry margin for CI's numerics (Linux GCC
// 15): each is at least 2x what this Mac's run gives.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "RawGnssShadow.h"
#include "RollThrough.h"
#include "ShadowLink.h"
#include "TR_RawGnssEKF.h"

using gnss_raw::CentripetalFit;
using gnss_raw::GfStep;
using gnss_raw::GfTrack;
using gnss_raw::RawGnssEKF;
using gnss_raw::RawGnssEKFParams;
using gnss_raw::RawGnssShadow;
using gnss_raw::RollThroughProfile;
using gnss_raw::RollTurnCounter;
using gnss_raw::ShadowImu;
using gnss_raw::ShadowMag;
using gnss_raw::ShadowSeed;
using gnss_raw::TimedRawEpoch;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kG = 9.807;
constexpr double kDeg = kPi / 180.0;
constexpr double kR = 0.00965;               // the IMU's offset from the spin axis, m (body y)
constexpr double kRail = 5657.0 * kDeg;      // what a railed roll reads on body x (4000 dps x sqrt 2), rad/s
const double kLla0[3] = {32.99 * kDeg, -106.97 * kDeg, 1400.0};
constexpr double kF = 50.0, kDip = 60.0 * kDeg, kDecl = 8.0 * kDeg;
const double kBned[3] = {kF * std::cos(kDip) * std::cos(kDecl), kF * std::cos(kDip) * std::sin(kDecl),
                         kF * std::sin(kDip)};

void qmul(const double a[4], const double b[4], double o[4])
{
    o[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    o[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    o[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    o[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

// body FRD -> NED: the nose up (pitched 90 deg), rolled phi about it
void truthQuat(double phi, double q[4])
{
    const double qp[4] = {std::cos(kPi / 4), 0.0, std::sin(kPi / 4), 0.0};
    const double qr[4] = {std::cos(phi / 2), std::sin(phi / 2), 0.0, 0.0};
    qmul(qp, qr, q);
}

// v (NED) into the body by q (body -> NED): q* v q
void nedToBody(const double q[4], const double v[3], double out[3])
{
    const double qc[4] = {q[0], -q[1], -q[2], -q[3]};
    const double vq[4] = {0.0, v[0], v[1], v[2]};
    double t[4], r[4];
    qmul(qc, vq, t);
    qmul(t, q, r);
    out[0] = r[1];
    out[1] = r[2];
    out[2] = r[3];
}

// the field the body sees at roll phi
void magAt(double phi, float m[3])
{
    double q[4], b[3];
    truthQuat(phi, q);
    nedToBody(q, kBned, b);
    for (int i = 0; i < 3; ++i)
        m[i] = static_cast<float>(b[i]);
}

// the rotation between the filter's attitude and the truth's, deg
double attErrDeg(const float qf[4], double phi)
{
    double qt[4];
    truthQuat(phi, qt);
    const double d = std::fabs(qt[0] * qf[0] + qt[1] * qf[1] + qt[2] * qf[2] + qt[3] * qf[3]);
    return 2.0 * std::acos(std::fmin(1.0, d)) / kDeg;
}

RawGnssEKFParams beetleParams()
{
    RawGnssEKFParams p;
    p.att_exact = true;   // the Beetle's (applyMosaicFlightSafeguards)
    return p;
}

void initAt(RawGnssEKF<float>& f, double phi)
{
    double q[4];
    truthQuat(phi, q);
    const float qf[4] = {float(q[0]), float(q[1]), float(q[2]), float(q[3])};
    const float v[3] = {0.0f, 0.0f, 0.0f};
    f.init(kLla0, v, qf, 0.0);
    f.setQuaternion(qf);
}

float magR(double rate)
{
    const RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    const double sm = p.mag_sigma_deg * kDeg, hi = p.mag_hard_iron_ut / (kF * std::cos(kDip)),
                 dr = p.mag_delay_sigma_s * rate;
    return static_cast<float>(sm * sm + hi * hi + dr * dr);
}

// A railed stretch at a constant rate, 10 ms steps, the filter's mode on
// (roll) or the full hold (!roll); mag: the magnetometer every 50 ms, 5 ms
// old. Returns the horizontal velocity's error (m/s) at the end; att: the
// attitude's (deg).
double railedStretch(bool roll, double rate, double seed, bool mag, double secs, double* att = nullptr,
                     double* rate_out = nullptr)
{
    RawGnssEKF<float> f(beetleParams());
    initAt(f, 0.0);
    if (roll)
        f.enterRollThrough(float(seed), float(0.3 * kTwoPi), float(kTwoPi), float(10.0 * kTwoPi));
    const float acc[3] = {0.0f, float(-rate * rate * kR), 0.0f};   // free fall: the centripetal alone
    const float gyro[3] = {float(kRail), 0.0f, 0.0f};
    const int n = static_cast<int>(std::lround(secs / 0.01));
    for (int k = 1; k <= n; ++k)
    {
        if (roll)
        {
            f.setRollStep(0x02, float(3.0 * kDeg), false);
            f.propagate(acc, gyro, 0.01f, false);
        }
        else
            f.propagate(acc, gyro, 0.01f, true);
        if (roll && mag && k % 5 == 0)
        {
            float m[3], nis = 0.0f;
            magAt(rate * (k * 0.01 - 0.005), m);
            const float b[3] = {float(kBned[0]), float(kBned[1]), float(kBned[2])};
            f.updateRollMag(b, m, 0.005f, magR(rate), 10.83f, 15.0f, 7.5f, &nis);
        }
    }
    if (att)
        *att = attErrDeg(f.quat(), rate * secs);
    if (rate_out)
        *rate_out = f.rollRate();
    return std::hypot(double(f.velNed()[0]), double(f.velNed()[1]));
}

}  // namespace

// ---------------------------------------------------------------- the filter

TEST(RollThroughEkf, TheRollRunsThroughTheRailWhereTheHoldPushedTheVelocity)
{
    // 2 s railed at 20 rev/s: held, the IMU's 152 m/s^2 across the nose is
    // integrated one way (300 m/s); turned at its rate, it averages out over
    // each turn (bounded by its circle, p r = 1.2 m/s, and what the roll is off)
    const double rate = 20.0 * kTwoPi;
    double att_roll = 0.0;
    const double held = railedStretch(false, rate, rate, false, 2.0);
    const double rolled = railedStretch(true, rate, rate, true, 2.0, &att_roll);
    EXPECT_GT(held, 150.0);
    EXPECT_LT(rolled, 5.0);
    EXPECT_LT(att_roll, 30.0);
}

TEST(RollThroughEkf, TheMagnetometerBringsBackARollStartedOffRate)
{
    // seeded 0.3 rev/s slow: alone, 0.6 of a turn off after 2 s; with the
    // field across the nose every 50 ms, the roll and its rate are kept
    const double rate = 20.0 * kTwoPi, seed = 19.7 * kTwoPi;
    double att_alone = 0.0, att_mag = 0.0, rate_mag = 0.0;
    railedStretch(true, rate, seed, false, 2.0, &att_alone);
    railedStretch(true, rate, seed, true, 2.0, &att_mag, &rate_mag);
    EXPECT_GT(att_alone, 90.0);
    EXPECT_LT(att_mag, 30.0);
    EXPECT_NEAR(rate_mag / kTwoPi, 20.0, 0.5);
}

TEST(RollThroughEkf, TheFieldsAngleTurnsTheRollTheRightWay)
{
    // the filter 40 deg ahead of the truth in roll, nothing else off: one
    // sample, the roll's variance wide, takes most of it out
    RawGnssEKF<float> f(beetleParams());
    initAt(f, 40.0 * kDeg);
    f.enterRollThrough(0.0f, 0.1f, 0.1f, 60.0f);
    f.widenRoll(float((kPi / 2) * (kPi / 2)), 0.0f);
    EXPECT_NEAR(attErrDeg(f.quat(), 0.0), 40.0, 0.01);
    float m[3], nis = 0.0f;
    magAt(0.0, m);
    const float b[3] = {float(kBned[0]), float(kBned[1]), float(kBned[2])};
    ASSERT_EQ(f.updateRollMag(b, m, 0.0f, float(std::pow(2.0 * kDeg, 2)), 10.83f, 15.0f, 7.5f, &nis), 1);
    EXPECT_LT(attErrDeg(f.quat(), 0.0), 4.0);
}

TEST(RollThroughEkf, TheFieldsGatesRefuseWhatIsNoRoll)
{
    RawGnssEKF<float> f(beetleParams());
    initAt(f, 0.0);
    float m[3], nis = 0.0f;
    magAt(0.0, m);
    const float b[3] = {float(kBned[0]), float(kBned[1]), float(kBned[2])};
    // no mode, no measurement
    EXPECT_EQ(f.updateRollMag(b, m, 0.0f, 0.01f, 10.83f, 15.0f, 7.5f, &nis), -1);
    f.enterRollThrough(0.0f, 0.1f, 0.1f, 60.0f);
    // the model's field across the nose under the floor (25 uT here)
    EXPECT_EQ(f.updateRollMag(b, m, 0.0f, 0.01f, 10.83f, 30.0f, 7.5f, &nis), -1);
    // the sample's under it
    const float weak[3] = {m[0], m[1] * 0.4f, m[2] * 0.4f};
    EXPECT_EQ(f.updateRollMag(b, weak, 0.0f, 0.01f, 10.83f, 15.0f, 7.5f, &nis), -2);
    // the field along the nose 10 uT off (a hard iron, a current)
    const float bent[3] = {m[0] + 10.0f, m[1], m[2]};
    EXPECT_EQ(f.updateRollMag(b, bent, 0.0f, 0.01f, 10.83f, 15.0f, 7.5f, &nis), -3);
    // 120 deg off with the roll's variance small: the gate
    float turned[3];
    magAt(120.0 * kDeg, turned);
    EXPECT_EQ(f.updateRollMag(b, turned, 0.0f, 0.001f, 10.83f, 15.0f, 7.5f, &nis), 0);
    EXPECT_GT(nis, 10.83f);
}

TEST(RollThroughEkf, TheCentripetalRateCorrectsTheRate)
{
    RawGnssEKF<float> f(beetleParams());
    initAt(f, 0.0);
    const double rate = 20.0 * kTwoPi;
    f.enterRollThrough(float(17.0 * kTwoPi), float(0.3 * kTwoPi), float(kTwoPi), float(10.0 * kTwoPi));
    const float acc[3] = {0.0f, float(-rate * rate * kR), 0.0f};
    const float gyro[3] = {float(kRail), 0.0f, 0.0f};
    const float R = float(std::pow(0.4 * kTwoPi, 2) + kTwoPi * kTwoPi * 0.2 / 3.0);
    int applied = 0, widened = 0, rej = 0;
    for (int k = 1; k <= 100; ++k)
    {
        f.setRollStep(0x02, float(3.0 * kDeg), false);
        f.propagate(acc, gyro, 0.01f, false);
        if (k % 20 == 0)
        {
            float nis = 0.0f;
            int r = f.updateRollRate(float(rate), R, 10.83f, &nis);
            if (r == 0 && ++rej >= 3)
            {
                f.widenRoll(0.0f, float(std::pow(10.0 * kTwoPi, 2)));
                widened++;
                r = f.updateRollRate(float(rate), R, 10.83f, &nis);
            }
            if (r == 1)
            {
                applied++;
                rej = 0;
            }
        }
    }
    EXPECT_GE(applied, 3);
    EXPECT_NEAR(f.rollRate() / kTwoPi, 20.0, 0.6);
}

TEST(RollThroughEkf, TheTurnCountersRollCorrectsTheRoll)
{
    // the roll at 10 Hz, 0.3 s old, from a seed 0.4 rev/s slow
    RawGnssEKF<float> f(beetleParams());
    initAt(f, 0.0);
    const double rate = 20.0 * kTwoPi;
    f.enterRollThrough(float(19.6 * kTwoPi), float(0.3 * kTwoPi), float(kTwoPi), float(10.0 * kTwoPi));
    const float acc[3] = {0.0f, float(-rate * rate * kR), 0.0f};
    const float gyro[3] = {float(kRail), 0.0f, 0.0f};
    for (int k = 1; k <= 300; ++k)
    {
        f.setRollStep(0x02, float(3.0 * kDeg), false);
        f.propagate(acc, gyro, 0.01f, false);
        if (k % 10 == 0 && k >= 30)
        {
            float nis = 0.0f;
            const double then = rate * (k * 0.01 - 0.3);
            EXPECT_EQ(f.updateRollAngle(then, 0.3f, float(std::pow(10.0 * kDeg, 2)), 0.0f, &nis), 1);
        }
    }
    // the roll and the rate the counter's roll implied
    EXPECT_LT(attErrDeg(f.quat(), rate * 3.0), 10.0);
    EXPECT_NEAR(f.rollRate() / kTwoPi, 20.0, 0.25);
}

TEST(RollThroughEkf, LeavingPutsTheGyroBiasBack)
{
    RawGnssEKF<float> f(beetleParams());
    initAt(f, 0.0);
    const float wb[3] = {0.01f, -0.02f, 0.03f};
    f.seedGyroBias(wb);
    const float p12 = f.P(12, 12);
    f.enterRollThrough(float(16.0 * kTwoPi), 1.0f, 1.0f, 60.0f);
    EXPECT_TRUE(f.rollThrough());
    EXPECT_NEAR(f.rollRate(), float(16.0 * kTwoPi), 1e-3f);
    float imu[3];
    f.gyroBiasImu(imu);
    EXPECT_EQ(imu[0], 0.01f);   // the IMU's, kept aside
    EXPECT_EQ(imu[1], -0.02f);
    EXPECT_EQ(f.gyroBias()[0], float(-16.0 * kTwoPi));   // the state carries -p
    const float acc[3] = {0.0f, 0.0f, 0.0f}, gyro[3] = {float(kRail), 0.0f, 0.0f};
    f.setRollStep(0x02, 0.05f, false);
    f.propagate(acc, gyro, 0.01f, false);
    EXPECT_GT(f.P(12, 12) - 1.0f, 0.005f);               // the walk on the rate: 1 x 0.01 s
    f.exitRollThrough();
    EXPECT_FALSE(f.rollThrough());
    EXPECT_EQ(f.gyroBias()[0], 0.01f);
    EXPECT_EQ(f.P(12, 12), p12);
    for (int j = 0; j < 19; ++j)
        if (j != 12)
            EXPECT_EQ(f.P(12, j), 0.0f) << j;
}

TEST(RollThroughEkf, TheRollTurnsTheAttitudeAtTheRateWithTheGyroIgnored)
{
    // rate known exactly, nothing else: the attitude follows the truth through
    // 30 turns whatever the railed gyro reads on body x; a lost body y's rate
    // is 0, and its angle's variance grows as (sigma T / 2)^2 (the roll turns
    // it between body y and z, so the two together)
    RawGnssEKF<float> f(beetleParams());
    initAt(f, 0.0);
    const double rate = 20.0 * kTwoPi;
    f.enterRollThrough(float(rate), 0.0001f, 0.0f, 60.0f);
    const float p78 = f.P(7, 7) + f.P(8, 8);
    const float acc[3] = {0.0f, 0.0f, 0.0f}, gyro[3] = {float(kRail), 5.0f, 0.0f};
    for (int k = 1; k <= 150; ++k)
    {
        f.setRollStep(0x02, float(3.0 * kDeg), false);
        f.propagate(acc, gyro, 0.01f, false);
    }
    EXPECT_LT(attErrDeg(f.quat(), rate * 1.5), 1.0);
    EXPECT_NEAR(f.rollAngle(), rate * 1.5, 0.02);
    const double grow = std::pow(0.5 * 3.0 * kDeg * 1.5, 2);
    EXPECT_GT(f.P(7, 7) + f.P(8, 8) - p78, 0.5 * grow);
}

TEST(RollThroughEkf, NoseOnlyLeavesTheForceAcrossTheNoseOut)
{
    RawGnssEKF<float> f(beetleParams());
    initAt(f, 0.0);
    f.enterRollThrough(0.0f, 0.1f, 0.1f, 60.0f);
    const float acc[3] = {0.0f, 100.0f, 0.0f}, gyro[3] = {0.0f, 0.0f, 0.0f};
    for (int k = 0; k < 100; ++k)
    {
        f.setRollStep(0x02, 0.05f, true);
        f.propagate(acc, gyro, 0.01f, false);
    }
    EXPECT_LT(std::hypot(f.velNed()[0], f.velNed()[1]), 1e-3);
}

// ---------------------------------------------------------- the profile's parts

TEST(RollThroughProfile, TheBeetleV2sProfileIsTheStudysDesign)
{
    const RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    EXPECT_TRUE(p.on);
    EXPECT_TRUE(p.mag_on);
    EXPECT_TRUE(p.cen_on);
    EXPECT_TRUE(p.tc_on);    // the wind-up: on, untested on a spin rig
    EXPECT_EQ(p.tc_zero_tol_m, 0.040);
    EXPECT_EQ(p.tc_anchor_tau_s, 1.0);
    EXPECT_EQ(p.tc_iono_tau_s, 20.0);
    EXPECT_EQ(p.tc_check_votes, 2);
    EXPECT_EQ(p.tc_k_tol, 0.15);
    EXPECT_EQ(p.tc_k_sigma_max, 0.05);
    EXPECT_EQ(p.tc_mag_tau_s, 1.0);
    EXPECT_EQ(p.tc_mag_min_s, 0.5);
    EXPECT_EQ(p.tc_mag_z, 1.0);
    EXPECT_EQ(p.lost_rate_dps, 3.0);
    EXPECT_EQ(p.mag_sigma_deg, 10.0);
    EXPECT_EQ(p.mag_min_cross_ut, 15.0);
    EXPECT_EQ(p.cen_sigma_revs, 0.4);
    EXPECT_EQ(p.cen_period_s, 0.2);
    EXPECT_EQ(p.no_meas_s, 0.5);
    EXPECT_EQ(p.rate_walk_revs, 5.0);
    EXPECT_EQ(p.roll_walk_deg, 30.0);
    const RollThroughProfile off;
    EXPECT_FALSE(off.on);
}

TEST(RollThroughProfile, TheCentripetalFitFindsTheOffset)
{
    const RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    CentripetalFit fit;
    for (int k = 0; k < 60; ++k)
    {
        const double w = (3.0 + 0.2 * k) * kTwoPi;
        const double noise = ((k * 7919) % 11 - 5) * 0.3;   // +-1.5 m/s^2, fixed
        fit.add(w, kR * w * w + 0.8 + noise);
    }
    ASSERT_TRUE(fit.solve(p));
    EXPECT_NEAR(fit.r, kR, 0.0003);
    EXPECT_NEAR(fit.c, 0.8, 1.0);
    EXPECT_LT(fit.res_rms, 2.0);
    const double w = 20.0 * kTwoPi;
    EXPECT_NEAR(fit.rate(kR * w * w + 0.8) / kTwoPi, 20.0, 0.3);
    EXPECT_EQ(fit.rate(-5.0), 0.0);
}

TEST(RollThroughProfile, TheFitRefusesWhatCannotGiveARate)
{
    const RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    CentripetalFit few, flat, tiny;
    for (int k = 0; k < 10; ++k)
        few.add((3.0 + k) * kTwoPi, kR * std::pow((3.0 + k) * kTwoPi, 2));
    EXPECT_FALSE(few.solve(p));                  // under cen_fit_min_n
    for (int k = 0; k < 60; ++k)
        flat.add((10.0 + 0.001 * k) * kTwoPi, 5.0);
    EXPECT_FALSE(flat.solve(p));                 // no spread of w^2
    for (int k = 0; k < 60; ++k)
    {
        const double w = (3.0 + 0.2 * k) * kTwoPi;
        tiny.add(w, 0.0002 * w * w);
    }
    EXPECT_FALSE(tiny.solve(p));                 // r under 1 mm
    EXPECT_NEAR(tiny.r, 0.0002, 1e-6);
}

// -------------------------------------------------------- the turn counter

namespace
{
RollTurnCounter::In tcIn(double gf_d, double cos_alpha, uint8_t prn = 7, double dt = 1.0)
{
    RollTurnCounter::In in;
    in.sys = GNSS_SYS_GPS;
    in.prn = prn;
    in.gf_d_m = gf_d;
    in.dt_s = dt;
    in.cos_alpha = cos_alpha;
    return in;
}

// A fixed sequence of unit normals (an LCG, Box-Muller): the same on every host
struct Normals
{
    uint64_t s = 0x2545F4914F6CDD1DULL;
    double u()
    {
        s = s * 6364136223846793005ULL + 1442695040888963407ULL;
        return (static_cast<double>(s >> 11) + 0.5) / 9007199254740992.0;
    }
    double operator()() { return std::sqrt(-2.0 * std::log(u())) * std::cos(kTwoPi * u()); }
};
}  // namespace

TEST(RollTurnCounter, ItCountsTheTurnsOnASatelliteNearTheAxis)
{
    RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    RollTurnCounter tc;
    const double g = RollTurnCounter::perTurn(p, GNSS_SYS_GPS, 0.95);
    EXPECT_NEAR(g, 0.0645, 0.0002);                           // lambda5 - lambda1, 64.5 mm a turn on GPS
    // new in the mode: anchored on the filter's roll at the first epoch
    EXPECT_EQ(tc.step(p, tcIn(0.0, 0.95), 0.0, 1.0, 0.0, 10.0).kind, RollTurnCounter::Out::kAnchored);
    // 20.3 turns in the next second; the filter thought 20.0
    const double turns = 20.3;
    const RollTurnCounter::Out o = tc.step(p, tcIn(g * turns, 0.95), 20.0 * kTwoPi, 1.0 + 20.0 * kTwoPi, 0.0, 11.0);
    ASSERT_EQ(o.kind, RollTurnCounter::Out::kRoll);
    EXPECT_FALSE(o.learned);
    EXPECT_NEAR(o.roll_rad, 1.0 + turns * kTwoPi, 1e-6);
    EXPECT_GT(o.sigma_rad, 0.0);
    EXPECT_LT(o.sigma_rad, 1.5);
    // the far end of the nose counts the other way
    EXPECT_LT(RollTurnCounter::perTurn(p, GNSS_SYS_GPS, -0.95), 0.0);
    // 40 deg off the axis: not followed
    EXPECT_EQ(tc.step(p, tcIn(0.0, std::cos(40.0 * kDeg), 9), 0.0, 0.0, 0.0, 11.0).kind, RollTurnCounter::Out::kNone);
}

TEST(RollTurnCounter, ASingleBandsSlipIsRepairedAndAnythingElseAnchorsAgain)
{
    RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    RollTurnCounter tc;
    const double g = RollTurnCounter::perTurn(p, GNSS_SYS_GPS, 0.95);
    const double l1 = RollTurnCounter::lambda1(GNSS_SYS_GPS);
    tc.step(p, tcIn(0.0, 0.95), 0.0, 0.0, 0.0, 10.0);
    // ten turns and an L1-band half cycle
    RollTurnCounter::Out o = tc.step(p, tcIn(g * 10.0 + 0.5 * l1, 0.95), 10.0 * kTwoPi, 10.0 * kTwoPi, 0.0, 11.0);
    ASSERT_EQ(o.kind, RollTurnCounter::Out::kRoll);
    EXPECT_TRUE(o.repaired);
    EXPECT_NEAR(o.roll_rad, 10.0 * kTwoPi, 1e-6);
    // a jump that is no band's slip: anchored again on the filter's roll
    o = tc.step(p, tcIn(g * 10.0 + 0.06, 0.95), 10.0 * kTwoPi, 20.0 * kTwoPi, 0.0, 12.0);
    EXPECT_EQ(o.kind, RollTurnCounter::Out::kAnchored);
    EXPECT_TRUE(o.slip);
    // a gap (an epoch missed): anchored again
    o = tc.step(p, tcIn(g * 10.0, 0.95), 10.0 * kTwoPi, 40.0 * kTwoPi, 0.0, 14.0);
    EXPECT_EQ(o.kind, RollTurnCounter::Out::kAnchored);
    EXPECT_FALSE(o.slip);
}

TEST(RollTurnCounter, TheZeroToleranceHoldsTheCarriersOwnNoise)
{
    // 200 intervals at 10 Hz and 20 rev/s with the profile's 9 mm an epoch:
    // the count runs through all of them (at the old 25 mm, 2 sigma of an
    // interval's noise, about one in twenty anchored again)
    RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    RollTurnCounter tc;
    Normals nz;
    const double g = RollTurnCounter::perTurn(p, GNSS_SYS_GPS, 0.95);
    double e_prev = p.tc_gf_sigma_m * nz();
    tc.step(p, tcIn(0.0, 0.95, 7, 0.1), 0.0, 0.0, 0.0, 0.0);
    int anchors = 0;
    double worst = 0.0;
    for (int k = 1; k <= 200; ++k)
    {
        const double e = p.tc_gf_sigma_m * nz();
        const double roll = 2.0 * kTwoPi * k;   // two turns an interval
        const RollTurnCounter::Out o =
            tc.step(p, tcIn(g * 2.0 + e - e_prev, 0.95, 7, 0.1), 2.0 * kTwoPi, roll, 0.0, 0.1 * k);
        e_prev = e;
        if (o.kind == RollTurnCounter::Out::kAnchored)
            anchors++;
        else
            worst = std::fmax(worst, std::fabs(o.roll_rad - roll));
    }
    EXPECT_LE(anchors, 1);
    EXPECT_LT(worst / kDeg, 4.0 * 2.0 * 360.0 * p.tc_gf_sigma_m / g);   // 4 sigma of both ends' noise
}

TEST(RollTurnCounter, TheCountStartsFromTheGyrosRollAveragedBeforeTheRail)
{
    // ten epochs at 10 Hz with the gyro good, then the rail: the first epoch
    // in the mode is already a roll, on the gyro's anchor, and that anchor's
    // noise is the average's -- not one epoch's 50 deg
    RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    RollTurnCounter tc;
    Normals nz;
    const double g = RollTurnCounter::perTurn(p, GNSS_SYS_GPS, 0.95);
    const double rate = 12.0 * kTwoPi;   // rad/s
    const double gf0 = 0.3;              // the carrier's own offset, m
    double prev = 0.0;
    for (int k = 0; k <= 10; ++k)
    {
        const double roll = rate * 0.1 * k;
        const double gfk = gf0 + g * roll / kTwoPi + p.tc_gf_sigma_m * nz();
        tc.learn(p, tcIn(gfk - prev, 0.95, 7, 0.1), k > 0, rate * 0.1, roll, 1e-6, 0.1 * k);
        prev = gfk;
    }
    EXPECT_EQ(tc.learnedSats(1.0, 0.5), 1);
    EXPECT_EQ(tc.check().agree, 10u);   // 1.2 turns an interval: 77 mm, each told apart
    EXPECT_EQ(tc.check().against, 0u);
    // the rail: the filter's roll 30 deg off, which the count does not take
    const double roll = rate * 1.1;
    const RollTurnCounter::Out o =
        tc.step(p, tcIn(g * rate * 0.1 / kTwoPi, 0.95, 7, 0.1), rate * 0.1, roll + 30.0 * kDeg, 0.3, 1.1);
    ASSERT_EQ(o.kind, RollTurnCounter::Out::kRoll);
    EXPECT_TRUE(o.learned);
    EXPECT_LT(std::fabs(o.roll_rad - roll) / kDeg, 40.0);   // the anchor's average: ~16 deg 1-sigma
    // its 1-sigma: this end's noise and the averaged anchor's, under two single ends'
    const double one = 360.0 * std::sqrt(RollTurnCounter::distortion(p, 18.0) * RollTurnCounter::distortion(p, 18.0)
                                             * g * g
                                         + p.tc_gf_sigma_m * p.tc_gf_sigma_m)
                       / g;
    EXPECT_LT(o.sigma_rad / kDeg, 1.15 * one);
    EXPECT_GT(o.sigma_rad / kDeg, one);
}

TEST(RollTurnCounter, TheIonospheresDriftIsLearnedBeforeTheRail)
{
    RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    RollTurnCounter tc;
    const double g = RollTurnCounter::perTurn(p, GNSS_SYS_GPS, 0.95);
    const double drift = 0.004;   // m/s of the geometry-free carrier, as the ionosphere moves it
    // 200 s on the pad (no roll), then a second spun up to 5 turns a second
    for (int k = 0; k <= 200; ++k)
        tc.learn(p, tcIn(drift, 0.95), true, 0.0, 0.0, 0.0, k);
    tc.learn(p, tcIn(g * 5.0 + drift, 0.95), true, 5.0 * kTwoPi, 5.0 * kTwoPi, 0.0, 201);
    double roll = 0.0;
    for (int k = 202; k <= 204; ++k)
    {
        const RollTurnCounter::Out o = tc.step(p, tcIn(g * 5.0 + drift, 0.95), 5.0 * kTwoPi, 0.0, 0.0, k);
        ASSERT_EQ(o.kind, RollTurnCounter::Out::kRoll);
        roll = o.roll_rad;
    }
    EXPECT_NEAR(roll, 5.0 * 4 * kTwoPi, 0.05);   // 3 x 4 mm unlearned would be 1.2 rad
}

TEST(RollTurnCounter, TheSpinUpTakesOutASatelliteWindingTheOtherWay)
{
    RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    RollTurnCounter tc;
    const double g = RollTurnCounter::perTurn(p, GNSS_SYS_GPS, 0.95);
    // one turn an interval (64.5 mm): its carrier runs against the gyro's turns
    for (int k = 0; k <= 4; ++k)
        tc.learn(p, tcIn(-g, 0.95, 3, 0.1), true, kTwoPi, kTwoPi * k, 0.0, 0.1 * k);
    EXPECT_EQ(tc.check().against, 4u);
    EXPECT_EQ(tc.check().excluded, 1u);
    EXPECT_EQ(tc.learnedSats(0.4, 0.5), 0);
    EXPECT_EQ(tc.step(p, tcIn(-g, 0.95, 3, 0.1), kTwoPi, 5.0 * kTwoPi, 0.0, 0.5).kind,
              RollTurnCounter::Out::kExcluded);
}

TEST(RollTurnCounter, TheSpinUpTakesOutASatelliteWithoutWholeTurns)
{
    // 0.6 of a turn's carrier a turn (a pattern that unwinds part of each
    // turn): too few turns to tell from 1 at first, then the fit says so
    RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    RollTurnCounter tc;
    const double g = RollTurnCounter::perTurn(p, GNSS_SYS_GPS, 0.95);
    double k_fit = 0.0, sk = 0.0;
    for (int k = 0; k <= 20; ++k)
        tc.learn(p, tcIn(0.6 * 1.5 * g, 0.95, 4, 0.1), true, 1.5 * kTwoPi, 1.5 * kTwoPi * k, 0.0, 0.1 * k);
    EXPECT_EQ(tc.check().excluded, 1u);
    ASSERT_TRUE(RollTurnCounter::kFit(p, tc.check().sxx, tc.check().sxy, k_fit, sk));
    EXPECT_NEAR(k_fit, 0.6, 0.01);
    // and one at 1 (with 1 mm of noise) stays in
    RollTurnCounter ok;
    for (int k = 0; k <= 20; ++k)
        ok.learn(p, tcIn(1.5 * g + ((k % 3) - 1) * 0.001, 0.95, 5, 0.1), true, 1.5 * kTwoPi, 1.5 * kTwoPi * k, 0.0,
                 0.1 * k);
    EXPECT_EQ(ok.check().excluded, 0u);
    ASSERT_TRUE(RollTurnCounter::kFit(p, ok.check().sxx, ok.check().sxy, k_fit, sk));
    EXPECT_NEAR(k_fit, 1.0, 0.01);
    EXPECT_LT(sk, p.tc_k_sigma_max);
}

TEST(RollTurnCounter, ASatelliteTheGateKeepsRefusingIsAnchoredAgain)
{
    RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    RollTurnCounter tc;
    tc.step(p, tcIn(0.0, 0.95, 6), 0.0, 0.0, 0.0, 10.0);
    ASSERT_EQ(tc.step(p, tcIn(0.0, 0.95, 6), 0.0, 0.0, 0.0, 11.0).kind, RollTurnCounter::Out::kRoll);
    EXPECT_FALSE(tc.refused(p, GNSS_SYS_GPS, 6));
    tc.accepted(GNSS_SYS_GPS, 6);   // the count starts over
    EXPECT_FALSE(tc.refused(p, GNSS_SYS_GPS, 6));
    EXPECT_FALSE(tc.refused(p, GNSS_SYS_GPS, 6));
    EXPECT_TRUE(tc.refused(p, GNSS_SYS_GPS, 6));    // the profile's reject_persist, 3
    EXPECT_EQ(tc.step(p, tcIn(0.0, 0.95, 6), 0.0, 0.0, 0.0, 12.0).kind, RollTurnCounter::Out::kAnchored);
    EXPECT_FALSE(tc.refused(p, GNSS_SYS_GPS, 99));   // one it does not follow
}

TEST(RollTurnCounter, MoreSatellitesThanSlotsTakeTheOldestsPlace)
{
    RollThroughProfile p = gnss_raw::rollThroughBeetleV2();
    RollTurnCounter tc;
    for (int k = 0; k < 2 * RollTurnCounter::kSlots; ++k)
        EXPECT_EQ(tc.step(p, tcIn(0.0, 0.95, static_cast<uint8_t>(k + 1)), 0.0, 0.0, 0.0, 10.0).kind,
                  RollTurnCounter::Out::kAnchored);
    // the last kSlots are still there
    EXPECT_EQ(tc.step(p, tcIn(0.0, 0.95, static_cast<uint8_t>(2 * RollTurnCounter::kSlots)), 0.0, 0.0, 0.0, 11.0).kind,
              RollTurnCounter::Out::kRoll);
    // the first was given way
    EXPECT_EQ(tc.step(p, tcIn(0.0, 0.95, 1), 0.0, 0.0, 0.0, 11.0).kind, RollTurnCounter::Out::kAnchored);
}

TEST(GfTrack, TheGeometryFreeCarriersChangeOverAHeldLock)
{
    GfTrack tr;
    TimedRawEpoch e{};
    e.epoch.n = 1;
    gnss_raw::RawObs& o = e.epoch.obs[0];
    o.sys = GNSS_SYS_GPS;
    o.prn = 5;
    o.band = gnss_raw::kBandL1;
    o.has_phase = true;
    o.lock_ms = 1000;
    o.phase_m = 2.0e7;
    e.n_l5 = 1;
    e.l5[0].sys = GNSS_SYS_GPS;
    e.l5[0].prn = 5;
    e.l5[0].lock_ms = 1000;
    e.l5[0].phase_m = 2.0e7 - 3.0;
    e.epoch.tow_s = 100.0;
    GfStep out[TimedRawEpoch::kMaxL5];
    EXPECT_EQ(tr.step(e, out, TimedRawEpoch::kMaxL5), 0);   // the first: nothing to change from
    e.epoch.tow_s = 101.0;
    o.phase_m += 100.0;
    o.lock_ms = 2000;
    e.l5[0].phase_m += 100.0 - 0.0645;   // a turn
    e.l5[0].lock_ms = 2000;
    ASSERT_EQ(tr.step(e, out, TimedRawEpoch::kMaxL5), 1);
    EXPECT_EQ(out[0].prn, 5);
    EXPECT_NEAR(out[0].gf_d_m, 0.0645, 1e-6);
    EXPECT_NEAR(out[0].dt_s, 1.0f, 1e-6f);
    // a slip on the L5 band: no change over it
    e.epoch.tow_s = 102.0;
    e.l5[0].slip = 1;
    e.l5[0].lock_ms = 3000;
    o.lock_ms = 3000;
    EXPECT_EQ(tr.step(e, out, TimedRawEpoch::kMaxL5), 0);
    // a lock that started over: none either
    e.epoch.tow_s = 103.0;
    e.l5[0].slip = 0;
    e.l5[0].lock_ms = 100;
    EXPECT_EQ(tr.step(e, out, TimedRawEpoch::kMaxL5), 0);
    // held again: back
    e.epoch.tow_s = 104.0;
    e.l5[0].lock_ms = 1100;
    o.lock_ms = 4000;
    EXPECT_EQ(tr.step(e, out, TimedRawEpoch::kMaxL5), 1);
    // no L1-band phase: nothing
    e.epoch.tow_s = 105.0;
    o.has_phase = false;
    EXPECT_EQ(tr.step(e, out, TimedRawEpoch::kMaxL5), 0);
}

// ------------------------------------------------------------- the shadow

namespace
{

constexpr int64_t kT0 = 5000000000LL;

// The flight: the pad nose up for 0.5 s; then in flight, free fall, the roll
// spun up from 3 rev/s at 10 rev/s^2 to 20, past the rail (15.7 rev/s), held
// at 20 to T+3.0 s, and down at 20 rev/s^2 to 12 at T+3.4.
double rateAt(double tf)
{
    if (tf < 1.7)
        return (3.0 + 10.0 * tf) * kTwoPi;
    if (tf < 3.0)
        return 20.0 * kTwoPi;
    if (tf < 3.4)
        return (20.0 - 20.0 * (tf - 3.0)) * kTwoPi;
    return 12.0 * kTwoPi;
}
double accelAt(double tf)
{
    if (tf < 1.7)
        return 10.0 * kTwoPi;
    if (tf >= 3.0 && tf < 3.4)
        return -20.0 * kTwoPi;
    return 0.0;
}

struct FlightResult
{
    double vh = 0.0;        // the horizontal velocity at the end, m/s
    double vh_peak = 0.0;   //   its largest through the flight
    double att = 0.0;       // the attitude's error at the end, deg
    double att_rail = 0.0;  //   its rms over the railed stretch
    double att_rail_max = 0.0;   // and its largest there
    RawGnssShadow::Stats st;
};

// The turn counter's carriers, fed to the shadow as each epoch's job does
// (RawGnssShadow::rollTurnsOn): satellites near the nose, each's
// geometry-free carrier wound by the truth's roll, at 10 Hz, epoch_age old
struct TcSky
{
    int    sats = 0;              // how many (cos alpha 0.95, -0.92, 0.9, ...)
    double gf_sigma_m = 0.009;    // each epoch's carrier noise (the profile's)
    double k = 1.0;               // the carriers' turns per turn
    double k_sat0 = 1.0;          //   the first satellite's (-1: it winds the other way)
    double jump_at = -1.0;        // a jump no band's slip is, on the first satellite, s after launch
    double jump_m = 0.06;
    double epoch_age = 0.1;       // s
    double mag_delay_s = 0.005;   // the magnetometer's true delay (the profile says 5 ms)
    bool   mag = true;            // the magnetometer fed at all
    uint64_t seed = 0x9E3779B97F4A7C15ULL;   // the carriers' noise draw
    double pad_s = 0.5;           // the pad's still time before the launch
    bool   pad_mag = false;       //   the magnetometer fed there too (the heading's, as a flight's pad)
};

// A flight's pad: 2.5 s, the magnetometer setting the heading (the roll about
// the nose, up) as it does before a launch, and sats satellites near the nose
TcSky flightSky(int sats)
{
    TcSky s;
    s.sats = sats;
    s.pad_s = 2.5;
    s.pad_mag = true;
    return s;
}

FlightResult flyRolling(const RawGnssShadow::Config& cfg, double secs = 3.6, const TcSky& sky = TcSky())
{
    RawGnssShadow sh(cfg);
    ShadowSeed seed{};
    seed.time_us = static_cast<uint32_t>(kT0);
    for (int i = 0; i < 3; ++i)
        seed.lla[i] = kLla0[i];
    double q0[4];
    truthQuat(0.0, q0);
    for (int i = 0; i < 4; ++i)
        seed.quat[i] = static_cast<float>(q0[i]);
    seed.on_pad = 1;
    seed.declination_rad = static_cast<float>(kDecl);
    seed.field_ut = static_cast<float>(kF);
    seed.dip_rad = static_cast<float>(kDip);
    seed.have_declination = 1;
    seed.have_dip = 1;
    sh.onSeed(seed);
    // the turn counter's sky: the truth's roll at each tick, the carriers' noise
    std::vector<double> phis;
    std::vector<double> gf_prev(static_cast<size_t>(sky.sats), 0.0);
    const double cos_a[6] = {0.95, -0.92, 0.9, -0.88, 0.97, 0.89};
    uint64_t lcg = sky.seed;
    const auto normal = [&]() {
        double u[2];
        for (double& x : u)
        {
            lcg = lcg * 6364136223846793005ULL + 1442695040888963407ULL;
            x = (static_cast<double>(lcg >> 11) + 0.5) / 9007199254740992.0;
        }
        return std::sqrt(-2.0 * std::log(u[0])) * std::cos(kTwoPi * u[1]);
    };
    // each satellite's carrier at roll phi_e (its noise drawn fresh)
    const auto carriers = [&](double phi_e, double te, gnss_raw::RollTurnCounter::In* ins) {
        for (int i = 0; i < sky.sats; ++i)
        {
            const double k = i == 0 ? sky.k_sat0 * sky.k : sky.k;
            const double g = k * (cos_a[i] >= 0.0 ? 1.0 : -1.0)
                             * (RollTurnCounter::lambda5() - RollTurnCounter::lambda1(GNSS_SYS_GPS));
            double gf = 0.2 * i + g * phi_e / kTwoPi + sky.gf_sigma_m * normal();
            if (i == 0 && sky.jump_at >= 0.0 && te >= sky.jump_at)
                gf += sky.jump_m;
            ins[i] = {static_cast<uint8_t>(GNSS_SYS_GPS), static_cast<uint8_t>(10 + i), gf - gf_prev[i], 0.1,
                      cos_a[i]};
            gf_prev[i] = gf;
        }
    };
    // the pad: still, nose up (the specific force up the nose); with a sky,
    // the counter's drifts and anchors started there (its satellites the
    // zenith's, the nose up)
    const int64_t pad_us = static_cast<int64_t>(std::lround(sky.pad_s * 1e6));
    for (int64_t t = kT0; t < kT0 + pad_us; t += 5000)
    {
        if (sky.pad_mag && sky.mag)
        {
            ShadowMag m{};
            m.time_us = static_cast<uint32_t>(t);
            magAt(0.0, m.mag);
            m.flags = gnss_raw::kShadowMagCalibrated;
            sh.onMag(m);
        }
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t);
        s.acc[0] = static_cast<float>(kG);
        s.flags = gnss_raw::kShadowLevel;
        sh.onImu(s, t);
        if (sky.sats > 0 && (t - kT0) % 100000 == 0 && sh.running())
        {
            gnss_raw::RollTurnCounter::In ins[6];
            carriers(0.0, -1.0, ins);
            // its age: the filter's time less the epoch's (the filter steps every 10 ms)
            if (t > kT0)
                sh.rollTurnsOn(ins, sky.sats, sh.filter().time() - t * 1e-6, sh.filter().time());
        }
    }
    EXPECT_TRUE(sh.running());
    FlightResult r;
    double phi = 0.0;
    const int64_t tl = kT0 + pad_us;
    const int age_ticks = static_cast<int>(std::lround(sky.epoch_age / 0.005));
    int n_rail = 0;
    double rail_ss = 0.0;
    int tick = 0;
    for (int64_t t = tl; t < tl + static_cast<int64_t>(secs * 1e6); t += 5000, ++tick)
    {
        const double tf = (t - tl) * 1e-6;
        const double p = rateAt(tf);
        phi += p * 0.005;
        phis.push_back(phi);
        // the magnetometer (200 Hz), behind its stamp, calibrated
        ShadowMag m{};
        m.time_us = static_cast<uint32_t>(t);
        magAt(phi - p * sky.mag_delay_s, m.mag);
        m.flags = gnss_raw::kShadowMagCalibrated;
        if (sky.mag)
            sh.onMag(m);
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t);
        s.acc[1] = static_cast<float>(-p * p * kR);
        s.acc[2] = static_cast<float>(accelAt(tf) * kR);
        s.flags = gnss_raw::kShadowInFlight;
        if (p / std::sqrt(2.0) >= 4000.0 * kDeg)
        {
            s.gyro[0] = static_cast<float>(kRail);
            s.flags |= gnss_raw::kShadowGyroRailed;
            s.gyro_lost = 0x03;
        }
        else
            s.gyro[0] = static_cast<float>(p);
        sh.onImu(s, t);
        const double vh = std::hypot(double(sh.filter().velNed()[0]), double(sh.filter().velNed()[1]));
        r.vh_peak = std::fmax(r.vh_peak, vh);
        // an epoch every 100 ms, epoch_age old: each satellite's carrier at
        // its time, wound by the truth's roll then
        if (sky.sats > 0 && tick % 20 == 0 && tick >= age_ticks)
        {
            gnss_raw::RollTurnCounter::In ins[6];
            carriers(phis[static_cast<size_t>(tick - age_ticks)], tf - sky.epoch_age, ins);
            const double te = (t - age_ticks * 5000) * 1e-6;
            sh.rollTurnsOn(ins, sky.sats, sh.filter().time() - te, sh.filter().time());
        }
        if (sh.filter().rollThrough())
        {
            const double e = attErrDeg(sh.filter().quat(), phi);
            rail_ss += e * e;
            n_rail++;
            r.att_rail_max = std::fmax(r.att_rail_max, e);
        }
    }
    r.att_rail = n_rail > 0 ? std::sqrt(rail_ss / n_rail) : 0.0;
    r.vh = std::hypot(double(sh.filter().velNed()[0]), double(sh.filter().velNed()[1]));
    r.att = attErrDeg(sh.filter().quat(), phi);
    r.st = sh.stats();
    gnss_raw::ShadowNav nav;
    sh.navState(nav);
    EXPECT_EQ(nav.roll_through, 0);   // the rail is over
    return r;
}

RawGnssShadow::Config beetleShadow(bool roll)
{
    RawGnssShadow::Config c;
    c.primary = true;
    c.min_step_s = 0.01;
    c.ekf.att_exact = true;
    if (roll)
        c.roll = gnss_raw::rollThroughBeetleV2();
    return c;
}

}  // namespace

TEST(RollThroughShadow, AFlightRollsThroughTheRailWhereTheHoldDrifted)
{
    const FlightResult held = flyRolling(beetleShadow(false));
    const FlightResult rolled = flyRolling(beetleShadow(true));
    // the hold: the centripetal integrated one way for the railed 1.7 s
    EXPECT_GT(held.vh, 100.0);
    EXPECT_EQ(held.st.roll_entries, 0u);
    EXPECT_GT(held.st.shock_held, 150u);
    // the roll through: one entry, the magnetometer and the centripetal in it
    EXPECT_EQ(rolled.st.roll_entries, 1u);
    EXPECT_GT(rolled.st.roll_steps, 150u);
    EXPECT_EQ(rolled.st.shock_held, 0u);
    EXPECT_GT(rolled.st.roll_mag, 15u);
    EXPECT_GT(rolled.st.roll_cen, 3u);
    EXPECT_NEAR(rolled.st.roll_fit_r_mm, kR * 1000.0, 0.5);
    EXPECT_NEAR(rolled.st.roll_seed_revs, 15.7f, 0.3f);   // the last rate under the rail
    EXPECT_LT(rolled.vh_peak, 10.0);
    EXPECT_LT(rolled.vh, 10.0);    // 4.9 m/s and 13 deg on the host (12-05)
    EXPECT_LT(rolled.att, 30.0);
    // no carriers fed: nothing from the turn counter
    EXPECT_EQ(rolled.st.roll_tc, 0u);
}

// ------------------------------------------- the turn counter in the shadow
// The same flight with a sky of satellites near the nose fed to the counter
// (RawGnssShadow::rollTurnsOn, as each epoch's job does), their carriers
// wound by the truth's roll with the profile's 9 mm an epoch of noise.

namespace
{
void printFlight(const char* name, const FlightResult& r)
{
    std::printf("  %-34s att end %5.1f rail rms %5.1f max %5.1f deg; vh %4.1f; tc %u (%u gyro) rej %u anch %u "
                "slips %u reanch %u excl %u; mag %u rej %u nowiden %u off %+.1f; widen %u; ready %u agree %u "
                "against %u k %.3f+-%.3f; off sigma %.1f\n",
                name, r.att, r.att_rail, r.att_rail_max, r.vh, r.st.roll_tc, r.st.roll_tc_learned, r.st.roll_tc_rej,
                r.st.roll_tc_anchors, r.st.roll_tc_slips, r.st.roll_tc_reanchors, r.st.roll_tc_excluded,
                r.st.roll_mag, r.st.roll_mag_rej, r.st.roll_mag_no_widen, double(r.st.roll_mag_off_deg),
                r.st.roll_widen, unsigned(r.st.roll_tc_ready), r.st.roll_tc_agree, r.st.roll_tc_against,
                double(r.st.roll_tc_k), double(r.st.roll_tc_k_sigma), double(r.st.roll_mag_off_sigma_deg));
}
}  // namespace

TEST(RollThroughShadow, TheWindUpAndTheMagnetometerCarryTheRollTogether)
{
    const FlightResult mag = flyRolling(beetleShadow(true), 3.6, flightSky(0));
    const FlightResult both = flyRolling(beetleShadow(true), 3.6, flightSky(2));
    printFlight("magnetometer", mag);
    printFlight("magnetometer + wind-up", both);
    EXPECT_EQ(both.st.roll_entries, 1u);
    EXPECT_EQ(both.st.roll_tc_ready, 2u);          // both anchored on the gyro before the rail
    EXPECT_EQ(both.st.roll_tc_against, 0u);
    EXPECT_EQ(both.st.roll_tc_bad, 0u);
    EXPECT_GT(both.st.roll_tc_agree, 10u);
    EXPECT_NEAR(both.st.roll_tc_k, 1.0f, 0.1f);
    EXPECT_GT(both.st.roll_tc_learned, 20u);
    // a good magnetometer handed nothing: its offset against the counter
    // stays inside the counter's own noise (17.6 deg), and the roll is no
    // worse for the counter (host 12-07: end 7.4 vs 12.9 deg, the rail's rms
    // 27.1 vs 27.7; 20 draws of the carriers' noise: 11.4 vs 12.9, 28.4 vs 27.7)
    EXPECT_LT(std::fabs(both.st.roll_mag_off_deg), 10.0f);
    EXPECT_LT(both.att, 15.0);
    EXPECT_LT(both.att_rail, mag.att_rail + 5.0);
    EXPECT_LT(both.vh, 15.0);
}

TEST(RollThroughShadow, AMagnetometerLateByTenMsIsReferredToTheWindUp)
{
    // the magnetometer 15 ms behind its stamp where the profile says 5: 72
    // deg at 20 rev/s, which the gate lets by
    TcSky late = flightSky(0);
    late.mag_delay_s = 0.015;
    TcSky late_sky = late;
    late_sky.sats = 2;
    const FlightResult mag = flyRolling(beetleShadow(true), 3.6, late);
    const FlightResult both = flyRolling(beetleShadow(true), 3.6, late_sky);
    printFlight("late magnetometer", mag);
    printFlight("late magnetometer + wind-up", both);
    // alone, the roll leaves the rail 45 deg off; referred to the counter
    // (the magnetometer's roll behind the counter's, so its offset taken off
    // is negative), 4.5 (host 12-07; 20 draws: 12.5 mean, 35 at most)
    EXPECT_GT(mag.att, 30.0);
    EXPECT_LT(both.st.roll_mag_off_deg, -30.0f);
    EXPECT_LT(both.att, 20.0);
    EXPECT_LT(both.att_rail, 0.8 * mag.att_rail);
    EXPECT_EQ(both.st.roll_tc_rej, 0u);
}

TEST(RollThroughShadow, TheWindUpAloneCarriesTheRoll)
{
    TcSky none = flightSky(0);
    none.mag = false;
    TcSky sky = none;
    sky.sats = 2;
    const FlightResult cen = flyRolling(beetleShadow(true), 3.6, none);
    const FlightResult tc = flyRolling(beetleShadow(true), 3.6, sky);
    printFlight("centripetal only", cen);
    printFlight("centripetal + wind-up", tc);
    // no magnetometer, even on the pad (the counter's anchors carry the
    // pad's unknown heading): the centripetal rate alone loses the roll
    // (153 deg); the counter holds it to 74 (host 12-07; 20 draws: 48 mean)
    EXPECT_GT(cen.att, 120.0);
    EXPECT_LT(tc.att, 110.0);
    EXPECT_LT(tc.att_rail, cen.att_rail);
    EXPECT_GT(tc.st.roll_tc, 30u);
}

TEST(RollThroughShadow, ASatelliteWindingTheOtherWayIsLeftOut)
{
    TcSky sky = flightSky(3);
    sky.k_sat0 = -1.0;
    const FlightResult r = flyRolling(beetleShadow(true), 3.6, sky);
    printFlight("one satellite reversed", r);
    // the spin-up's check takes it out (8 intervals against the gyro's
    // turns, 20 draws all the same) before the rail; the two left carry on
    EXPECT_EQ(r.st.roll_tc_bad, 1u);
    EXPECT_GE(r.st.roll_tc_against, 4u);
    EXPECT_GT(r.st.roll_tc_excluded, 10u);
    EXPECT_EQ(r.st.roll_tc_ready, 2u);
    EXPECT_LT(r.att, 30.0);   // 17.5 (host 12-07)
}

TEST(RollThroughShadow, AJumpNoBandHasAnchorsThatSatelliteAgain)
{
    TcSky sky = flightSky(2);
    sky.jump_at = 2.0;
    const FlightResult r = flyRolling(beetleShadow(true), 3.6, sky);
    printFlight("a 60 mm jump at T+2", r);
    // no single band's slip: that satellite anchored again on the filter's
    // roll, not counted against it; the roll carries on (8.9 deg, host 12-07)
    EXPECT_EQ(r.st.roll_tc_slips, 1u);
    EXPECT_EQ(r.st.roll_tc_anchors, 1u);
    EXPECT_EQ(r.st.roll_tc_rej, 0u);
    EXPECT_LT(r.att, 20.0);
}

TEST(RollThroughShadow, ARailWithNoGoodRateBeforeItIsHeld)
{
    // railed from the first in-flight tick: no gyro rate to start from
    RawGnssShadow sh(beetleShadow(true));
    ShadowSeed seed{};
    seed.time_us = static_cast<uint32_t>(kT0);
    for (int i = 0; i < 3; ++i)
        seed.lla[i] = kLla0[i];
    seed.quat[0] = 1.0f;
    seed.on_pad = 1;
    sh.onSeed(seed);
    for (int64_t t = kT0; t < kT0 + 500000; t += 5000)
    {
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t);
        s.acc[2] = static_cast<float>(-kG);
        s.flags = gnss_raw::kShadowLevel;
        sh.onImu(s, t);
    }
    for (int64_t t = kT0 + 500000; t < kT0 + 700000; t += 5000)
    {
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t);
        s.gyro[0] = static_cast<float>(kRail);
        s.flags = gnss_raw::kShadowInFlight | gnss_raw::kShadowGyroRailed;
        s.gyro_lost = 0x03;
        sh.onImu(s, t);
    }
    EXPECT_EQ(sh.stats().roll_entries, 0u);
    EXPECT_GT(sh.stats().roll_no_rate, 10u);
    EXPECT_GT(sh.stats().shock_held, 10u);
}

TEST(RollThroughShadow, AShockOrATumbleIsStillHeld)
{
    // an accelerometer's rail, or chip z's (body z lost): the full hold, the
    // mode never entered
    for (const uint8_t lost : {uint8_t(0x03), uint8_t(0x07), uint8_t(0x00)})
    {
        RawGnssShadow sh(beetleShadow(true));
        ShadowSeed seed{};
        seed.time_us = static_cast<uint32_t>(kT0);
        for (int i = 0; i < 3; ++i)
            seed.lla[i] = kLla0[i];
        seed.quat[0] = 1.0f;
        seed.on_pad = 1;
        sh.onSeed(seed);
        for (int64_t t = kT0; t < kT0 + 500000; t += 5000)
        {
            ShadowImu s{};
            s.time_us = static_cast<uint32_t>(t);
            s.acc[2] = static_cast<float>(-kG);
            s.flags = gnss_raw::kShadowLevel;
            sh.onImu(s, t);
        }
        for (int64_t t = kT0 + 500000; t < kT0 + 600000; t += 5000)
        {
            ShadowImu s{};
            s.time_us = static_cast<uint32_t>(t);
            s.gyro[0] = 10.0f;
            s.flags = gnss_raw::kShadowInFlight;
            sh.onImu(s, t);
        }
        for (int64_t t = kT0 + 600000; t < kT0 + 700000; t += 5000)
        {
            ShadowImu s{};
            s.time_us = static_cast<uint32_t>(t);
            s.gyro[0] = static_cast<float>(kRail);
            s.flags = gnss_raw::kShadowInFlight | gnss_raw::kShadowGyroRailed
                      | (lost == 0x03 ? gnss_raw::kShadowAccelRailed : 0);
            s.gyro_lost = lost;
            sh.onImu(s, t);
        }
        EXPECT_EQ(sh.stats().roll_entries, 0u) << int(lost);
        EXPECT_GT(sh.stats().shock_held, 8u) << int(lost);
    }
}

TEST(RollThroughShadow, APyroCurrentsSampleIsNoRoll)
{
    // the same flight with every sample flagged as a pyro current's: none taken
    RawGnssShadow::Config c = beetleShadow(true);
    RawGnssShadow sh(c);
    ShadowSeed seed{};
    seed.time_us = static_cast<uint32_t>(kT0);
    for (int i = 0; i < 3; ++i)
        seed.lla[i] = kLla0[i];
    double q0[4];
    truthQuat(0.0, q0);
    for (int i = 0; i < 4; ++i)
        seed.quat[i] = static_cast<float>(q0[i]);
    seed.on_pad = 1;
    seed.declination_rad = static_cast<float>(kDecl);
    seed.field_ut = static_cast<float>(kF);
    seed.dip_rad = static_cast<float>(kDip);
    seed.have_declination = 1;
    seed.have_dip = 1;
    sh.onSeed(seed);
    for (int64_t t = kT0; t < kT0 + 500000; t += 5000)
    {
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t);
        s.acc[0] = static_cast<float>(kG);
        s.flags = gnss_raw::kShadowLevel;
        sh.onImu(s, t);
    }
    double phi = 0.0;
    for (int64_t t = kT0 + 500000; t < kT0 + 1500000; t += 5000)
    {
        const double p = 16.0 * kTwoPi;
        phi += p * 0.005;
        ShadowMag m{};
        m.time_us = static_cast<uint32_t>(t);
        magAt(phi - p * 0.005, m.mag);
        m.flags = gnss_raw::kShadowMagCalibrated | gnss_raw::kShadowMagCurrent;
        sh.onMag(m);
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t);
        const bool railed = t >= kT0 + 600000;
        s.gyro[0] = static_cast<float>(railed ? kRail : p);
        s.flags = gnss_raw::kShadowInFlight | (railed ? gnss_raw::kShadowGyroRailed : 0);
        s.gyro_lost = railed ? 0x03 : 0;
        sh.onImu(s, t);
    }
    EXPECT_EQ(sh.stats().roll_entries, 1u);
    EXPECT_EQ(sh.stats().roll_mag, 0u);
    EXPECT_GT(sh.stats().roll_mag_skip, 10u);
    // and with no measurement for no_meas_s, the force along the nose only
    EXPECT_GT(sh.stats().roll_nose_only, 30u);
    gnss_raw::ShadowNav nav;
    sh.navState(nav);
    EXPECT_EQ(nav.roll_through, gnss_raw::kNavRollThrough | gnss_raw::kNavRollNoseOnly);
    EXPECT_NEAR(nav.roll_rate / kTwoPi, 16.0, 0.5);
    EXPECT_EQ(nav.gyro_bias[0], 0.0f);   // the IMU's, not the rate the state carries
}

