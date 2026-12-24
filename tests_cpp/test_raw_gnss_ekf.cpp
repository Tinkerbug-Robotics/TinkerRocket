// Host tests for TR_RawGnssEKF, the tightly coupled GNSS/INS filter (#1600),
// on a synthetic sky: ten satellites (five GPS, three Galileo, two BeiDou)
// around a receiver near Spaceport America, their pseudoranges and range
// rates made with the same Earth-rotation model the filter predicts with, a
// receiver clock with a bias, a drift and Galileo and BeiDou offsets. (That
// the port reproduces the bench prototype on the bench flights is shown by the
// gnss repo's tc_ekf_cocom.py, mode ins-cpp, through tinkerrocket_sim._rawgnss.)
#include <gtest/gtest.h>
#include <limits>

#include <array>

#include <cmath>
#include <vector>

#include "RawMeas.h"
#include "TR_RawGnssEKF.h"
#include "gnss/atmo.h"
#include "gnss/types.h"

using gnss_raw::RawGnssEKF;
using gnss_raw::RawGnssEKFParams;
using gnss_raw::RawGnssStats;
using gnss_raw::RawMeas;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kC = 299792458.0;
constexpr double kOmegaE = 7.2921151467e-5;
constexpr double kG = 9.807;
constexpr double kDt = 0.005;     // a 200 Hz IMU

struct Sat
{
    int sys, prn;
    double pos[3], vel[3], acc[3];
};

// The receiver clock: its bias runs at its drift.
struct Clock
{
    double bias = 1234.5, drift = -2.5, isb_gal = 12.0, isb_bds = -25.0;
    void tick(double dt) { bias += drift * dt; }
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

std::vector<Sat> makeSky(const double lla[3])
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
        const double enu[3] = {std::cos(el) * std::sin(az), std::cos(el) * std::cos(az), std::sin(el)};
        double u[3];
        enuToEcef(lla[0], lla[1], enu, u);
        const double R = 26.56e6, ru = r[0] * u[0] + r[1] * u[1] + r[2] * u[2];
        const double rr = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
        const double rho = -ru + std::sqrt(ru * ru - rr + R * R);
        Sat s{d.sys, d.prn, {}, {}, {}};
        for (int k = 0; k < 3; ++k)
            s.pos[k] = r[k] + rho * u[k];
        // a circular orbit's speed, at right angles to the radius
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

// Range and range rate, the satellite turned by the Earth's rotation over the travel time.
void rangeAndRate(const double rs[3], const double vs[3], const double r[3], const double v[3],
                  double& rho, double& rate)
{
    rho = std::sqrt((rs[0] - r[0]) * (rs[0] - r[0]) + (rs[1] - r[1]) * (rs[1] - r[1]) + (rs[2] - r[2]) * (rs[2] - r[2]));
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

// The receiver at r, v (ECEF) measures the sky. rr_lag: its range rates are
// those of rr_lag seconds before (the receiver and the satellites then).
std::vector<RawMeas> measure(const std::vector<Sat>& sky, const double r[3], const double v[3], const Clock& clk,
                             double a_ecef[3] = nullptr, double rr_lag = 0.0)
{
    std::vector<RawMeas> out;
    for (const Sat& s : sky)
    {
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
        rangeAndRate(s.pos, s.vel, r, v, rho, rate);
        if (rr_lag > 0.0)
        {
            const double T = rr_lag;
            double rs[3], vs[3], rl[3], vl[3];
            for (int k = 0; k < 3; ++k)
            {
                rs[k] = s.pos[k] - s.vel[k] * T + 0.5 * s.acc[k] * T * T;
                vs[k] = s.vel[k] - s.acc[k] * T;
                const double a = a_ecef ? a_ecef[k] : 0.0;
                rl[k] = r[k] - v[k] * T + 0.5 * a * T * T;
                vl[k] = v[k] - a * T;
            }
            double rho_l;
            rangeAndRate(rs, vs, rl, vl, rho_l, rate);
        }
        const double isb = s.sys == GNSS_SYS_GAL ? clk.isb_gal : (s.sys == GNSS_SYS_BDS ? clk.isb_bds : 0.0);
        m.has_pr = m.has_rr = true;
        m.pr = rho + clk.bias + isb;
        m.rr = rate + clk.drift;
        m.sigma_pr = 1.0f;
        m.sigma_pr_corr = 0.0f;
        m.tau_pr = 15.0f;
        m.sigma_rr = 0.05f;
        m.tau_rr = 0.1f;
        out.push_back(m);
    }
    return out;
}

const double kLla0[3] = {32.99 * kPi / 180.0, -106.97 * kPi / 180.0, 1400.0};

RawGnssEKFParams quietParams()
{
    RawGnssEKFParams p;
    p.rr_lag_s = 0.0;          // this sky reports the range rate on time
    p.clk_drift_psd = 0.036;   // a free-running TCXO, not the LC86G's steered clock
    return p;
}

template <typename T>
void initLevel(RawGnssEKF<T>& f, const double lla[3], const double v_ned[3])
{
    const T v[3] = {T(v_ned[0]), T(v_ned[1]), T(v_ned[2])};
    const T q[4] = {T(1), T(0), T(0), T(0)};          // body = NED
    f.init(lla, v, q, 0.0);
    f.setQuaternion(q);
}

// IMU steps up to the next whole second: a level body that feels only its acceleration (NED) and gravity.
template <typename T>
void imuSecond(RawGnssEKF<T>& f, const double a_ned[3] = nullptr, int steps = 200)
{
    const T acc[3] = {T(a_ned ? a_ned[0] : 0.0), T(a_ned ? a_ned[1] : 0.0), T((a_ned ? a_ned[2] : 0.0) - kG)};
    const T gyro[3] = {T(0), T(0), T(0)};
    for (int i = 0; i < steps; ++i)
        f.propagate(acc, gyro, T(kDt));
}

template <typename T>
void ecefOf(const RawGnssEKF<T>& f, double r[3])
{
    double v[3];
    f.receiverEcef(r, v);
}

double dist(const double a[3], const double b[3])
{
    return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}

template <typename T>
void expectCovarianceHealthy(const RawGnssEKF<T>& f)
{
    for (int i = 0; i < RawGnssEKF<T>::N; ++i)
    {
        EXPECT_TRUE(std::isfinite(f.P(i, i)));
        EXPECT_GT(f.P(i, i), T(0));
        for (int j = 0; j < i; ++j)
        {
            EXPECT_EQ(f.P(i, j), f.P(j, i));
            EXPECT_LE(f.P(i, j) * f.P(i, j), T(1.0001) * f.P(i, i) * f.P(j, j));
        }
    }
}

// A filter started off the truth (static receiver) and given n epochs.
template <typename T>
RawGnssEKF<T> converged(int epochs, Clock& clk, RawGnssEKFParams p = quietParams())
{
    p.p0_pos = 30.0;
    RawGnssEKF<T> f(p);
    double lla[3] = {kLla0[0] + 20.0 / 6.37e6, kLla0[1] - 10.0 / 5.35e6, kLla0[2] - 15.0};
    const double v0[3] = {0.0, 0.0, 0.0};
    initLevel(f, lla, v0);
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};
    for (int e = 0; e < epochs; ++e)
    {
        imuSecond(f);
        clk.tick(1.0);
        const auto m = measure(sky, r, v, clk);
        f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
    }
    return f;
}

}  // namespace

TEST(RawGnssEKF, StaysPutOnThePad)
{
    RawGnssEKF<float> f(quietParams());
    const double v0[3] = {0.0, 0.0, 0.0};
    initLevel(f, kLla0, v0);
    const float acc[3] = {0.0f, 0.0f, float(-kG)};
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i < 2000; ++i)          // 10 s, levelled every step as the flight computer does
    {
        f.propagate(acc, gyro, float(kDt));
        f.updateAccelLevel(acc);
    }
    EXPECT_NEAR(f.time(), 10.0, 1e-6);
    EXPECT_NEAR(f.lla()[0], kLla0[0], 1e-12);
    EXPECT_NEAR(f.lla()[2], kLla0[2], 1e-6);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(f.velNed()[i], 0.0f, 1e-6f);
    EXPECT_NEAR(f.quat()[0], 1.0f, 1e-6f);
    EXPECT_GT(f.sigma(0), 10.0f);           // nothing has seen the position
    expectCovarianceHealthy(f);
}

TEST(RawGnssEKF, TheFirstEpochSetsTheClockAndTheSystemOffsets)
{
    RawGnssEKF<double> f(quietParams());
    const double v0[3] = {0.0, 0.0, 0.0};
    initLevel(f, kLla0, v0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const Clock clk;
    const auto m = measure(makeSky(kLla0), r, v0, clk);
    EXPECT_FALSE(f.clockReady());
    ASSERT_TRUE(f.initClockFrom(m.data(), static_cast<int>(m.size())));
    EXPECT_TRUE(f.clockReady());
    EXPECT_NEAR(f.clockBias(), clk.bias, 1e-3);
    EXPECT_NEAR(f.clockDrift(), clk.drift, 1e-6);
    EXPECT_NEAR(f.isb(GNSS_SYS_GAL), clk.isb_gal, 1e-3);
    EXPECT_NEAR(f.isb(GNSS_SYS_BDS), clk.isb_bds, 1e-3);
    EXPECT_NEAR(f.sigma(RawGnssEKF<double>::kClkBias), std::sqrt(30.0 * 30.0 + 10.0 * 10.0), 1e-9);
    // no pseudorange at all: nothing to start from
    std::vector<RawMeas> none = m;
    for (auto& x : none)
        x.has_pr = false;
    RawGnssEKF<double> g(quietParams());
    initLevel(g, kLla0, v0);
    EXPECT_FALSE(g.initClockFrom(none.data(), static_cast<int>(none.size())));
}

TEST(RawGnssEKF, PullsAWrongStartToTheSatellites)
{
    Clock clk;
    RawGnssEKF<double> f = converged<double>(20, clk);
    double r[3], r0[3];
    ecefOf(f, r);
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r0);
    EXPECT_LT(dist(r, r0), 0.3);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(f.velNed()[i], 0.0, 0.02);
    EXPECT_NEAR(f.clockBias(), clk.bias, 0.5);
    EXPECT_NEAR(f.isb(GNSS_SYS_GAL), clk.isb_gal, 0.5);
    EXPECT_NEAR(f.isb(GNSS_SYS_BDS), clk.isb_bds, 0.5);
    EXPECT_LT(f.sigma(0), 2.0);
    expectCovarianceHealthy(f);
}

TEST(RawGnssEKF, AnUpdateLeavesTheKalmanCovariance)
{
    // One pseudorange, h = [-u_ned, 0..., 1 (clock bias), 0...]: the Joseph
    // form with the optimal gain must leave P - (P h)(P h)' / (h' P h + R).
    Clock clk;
    RawGnssEKF<double> f = converged<double>(5, clk);
    constexpr int N = RawGnssEKF<double>::N;
    imuSecond(f);
    clk.tick(1.0);
    double P0[N][N];
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j)
            P0[i][j] = f.P(i, j);
    double r[3], v[3], r0[3];
    f.receiverEcef(r, v);
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r0);
    const double still[3] = {0.0, 0.0, 0.0};
    auto m = measure(makeSky(kLla0), r0, still, clk);
    m.resize(1);                              // GPS PRN 3 alone
    m[0].has_rr = false;
    // its line of sight from where the filter is, turned by the Earth's rotation
    const double* rs = m[0].sat_pos;
    double rho = dist(rs, r), x[3] = {rs[0], rs[1], rs[2]};
    for (int it = 0; it < 2; ++it)
    {
        const double th = kOmegaE * rho / kC;
        x[0] = std::cos(th) * rs[0] + std::sin(th) * rs[1];
        x[1] = -std::sin(th) * rs[0] + std::cos(th) * rs[1];
        rho = dist(x, r);
    }
    const double lat = f.lla()[0], lon = f.lla()[1];
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    const double u[3] = {(x[0] - r[0]) / rho, (x[1] - r[1]) / rho, (x[2] - r[2]) / rho};
    double h[N] = {};
    h[0] = -(-sl * co * u[0] - sl * so * u[1] + cl * u[2]);
    h[1] = -(-so * u[0] + co * u[1]);
    h[2] = -(-cl * co * u[0] - cl * so * u[1] - sl * u[2]);
    h[RawGnssEKF<double>::kClkBias] = 1.0;
    const RawGnssStats st = f.updateGnssRaw(m.data(), 1);
    ASSERT_EQ(st.used_pr, 1);
    double Ph[N], hPh = 0.0;
    for (int i = 0; i < N; ++i)
    {
        Ph[i] = 0.0;
        for (int j = 0; j < N; ++j)
            Ph[i] += P0[i][j] * h[j];
        hPh += h[i] * Ph[i];
    }
    const double S = hPh + 1.0;               // R = sigma_pr^2
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j)
        {
            const double expect = P0[i][j] - Ph[i] * Ph[j] / S;
            EXPECT_NEAR(f.P(i, j), expect, 1e-9 * (std::fabs(P0[i][i] * P0[j][j]) > 0 ? std::sqrt(P0[i][i] * P0[j][j]) : 1.0))
                << "P(" << i << ", " << j << ")";
        }
}

TEST(RawGnssEKF, FloatTracksDouble)
{
    Clock cd, cs;
    RawGnssEKF<double> d = converged<double>(20, cd);
    RawGnssEKF<float> s = converged<float>(20, cs);
    double rd[3], rs[3];
    ecefOf(d, rd);
    ecefOf(s, rs);
    EXPECT_LT(dist(rd, rs), 0.01);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(double(s.velNed()[i]), d.velNed()[i], 1e-3);
    EXPECT_NEAR(s.clockBias(), d.clockBias(), 0.01);
    EXPECT_NEAR(double(s.clockDrift()), d.clockDrift(), 1e-3);
    expectCovarianceHealthy(s);
}

TEST(RawGnssEKF, TakesAClockStepEverySatelliteAgreesOn)
{
    Clock clk;
    RawGnssEKF<double> f = converged<double>(10, clk);
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};

    imuSecond(f);
    clk.tick(1.0);
    clk.bias += 5000.0;                       // the LC86G steering its clock to its first fix
    auto m = measure(sky, r, v, clk);
    RawGnssStats st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
    EXPECT_NEAR(st.clock_step_m, 5000.0, 1.0);
    EXPECT_EQ(st.clock_jump_ms, 0);
    EXPECT_EQ(st.used_pr, 10);
    EXPECT_EQ(st.rejected_pr, 0);

    imuSecond(f);
    clk.tick(1.0);
    clk.bias += 2.0 * kC * 1e-3;              // a receiver that steps whole milliseconds
    clk.drift += 30.0;                        // and its frequency
    m = measure(sky, r, v, clk);
    st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
    EXPECT_EQ(st.clock_jump_ms, 2);
    EXPECT_NEAR(st.drift_step_mps, 30.0, 0.2);
    EXPECT_EQ(st.used_pr + st.used_rr, 20);
    EXPECT_NEAR(f.clockBias(), clk.bias, 1.0);
    EXPECT_NEAR(f.clockDrift(), clk.drift, 0.05);
}

TEST(RawGnssEKF, ADriftStepLeavesTheBiasAtTheEpoch)
{
    // #1626 E4: an epoch 0.2 s old (the clock unit runs after the build, as
    // slicing has it), and the receiver's frequency stepping 100 m/s at it.
    // The bias at the epoch did not move; only the drift was measured. Before
    // the fix the step moved it by -100 * 0.2 = -20 m, common to every
    // pseudorange.
    Clock clk;
    RawGnssEKF<double> f = converged<double>(10, clk);
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};
    const double age = 0.2;

    imuSecond(f);                             // the filter's time: a second on
    clk.tick(1.0 - age);                      // the epoch's: 0.2 s before it
    clk.drift += 100.0;
    auto m = measure(sky, r, v, clk);
    const RawGnssStats st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()), age);
    EXPECT_NEAR(st.drift_step_mps, 100.0, 0.5);
    EXPECT_EQ(st.clock_step_m, 0.0) << "no bias step was measured";
    EXPECT_EQ(st.rejected_pr, 0);
    EXPECT_EQ(st.used_pr, 10);
    EXPECT_NEAR(f.clockBias() - double(f.clockDrift()) * age, clk.bias, 1.0) << "the bias at the epoch";
    EXPECT_NEAR(double(f.clockDrift()), clk.drift, 0.5);
}

namespace
{
// #1626 E3: a filter converged on the still sky, then a common clock error
// under clock_step_m at the next epoch (age_s old), and `limit` epochs in all.
// psd, sigma_pr: the clock's drift noise and the pseudoranges' sigma (the
// quiet sky's by default).
struct Recenter
{
    RawGnssStats first;
    int refused_epochs = 0;               // epochs with a pseudorange refused
    int refused_pr = 0;                   // and the pseudoranges
    int last_off_epoch = -1;              // the last epoch the bias was more than 1 m off after
    double bias_err_m = 0.0;              // the bias at the epoch against the truth, after the first
};

Recenter commonClockError(bool recenter, double err_m, double age_s = 0.0, int limit = 60, double psd = -1.0,
                          float sigma_pr = 1.0f)
{
    RawGnssEKFParams p = quietParams();
    p.clock_recenter = recenter;
    if (psd > 0.0)
        p.clk_drift_psd = psd;
    Clock clk;
    RawGnssEKF<double> f = converged<double>(10, clk, p);
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};
    Recenter out;
    for (int e = 0; e < limit; ++e)
    {
        imuSecond(f);
        clk.tick(e == 0 ? 1.0 - age_s : 1.0);
        if (e == 0)
            clk.bias += err_m;
        auto m = measure(sky, r, v, clk);
        for (RawMeas& x : m)
            x.sigma_pr = sigma_pr;
        const RawGnssStats st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()), e == 0 ? age_s : 0.0);
        if (e == 0)
        {
            out.first = st;
            out.bias_err_m = f.clockBias() - double(f.clockDrift()) * age_s - clk.bias;
            clk.tick(age_s);              // the filter's time, for the epochs on
        }
        if (st.rejected_pr > 0)
            out.refused_epochs++;
        out.refused_pr += st.rejected_pr;
        const double be = f.clockBias() - (e == 0 ? double(f.clockDrift()) * age_s : 0.0) - clk.bias;
        if (std::fabs(be) > 1.0)
            out.last_off_epoch = e;
    }
    return out;
}
}  // namespace

TEST(RawGnssEKF, ACommonClockErrorUnderTheStepIsRecenteredNotRefused)
{
    // #1626 E3: 50, 100 and 300 m common to every pseudorange, under
    // clock_step_m's 1000 m and past the gate, on the issue's numbers: the
    // clock's drift noise 100 m^2/s^3 and sigma_pr 8 m. The bias is
    // re-centered on the epoch's median and every pseudorange fuses. Before,
    // each was refused, let in at reject_persist with its variance inflated,
    // moved the bias some and the counts restarted: 3, 6 and 15 epochs
    // refused, the bias more than 1 m off for 5, 9 and 21 s.
    struct Case { double err; int refused_epochs, off_s; };
    for (const Case c : {Case{50.0, 3, 5}, Case{100.0, 6, 9}, Case{300.0, 15, 21}, Case{-150.0, 0, 0}})
    {
        const Recenter on = commonClockError(true, c.err, 0.0, 60, 100.0, 8.0f);
        EXPECT_NEAR(on.first.clock_step_m, c.err, 1.0) << c.err;
        EXPECT_EQ(on.first.clock_jump_ms, 0) << c.err;
        EXPECT_EQ(on.first.used_pr, 10) << c.err;
        EXPECT_EQ(on.refused_pr, 0) << c.err;
        EXPECT_EQ(on.last_off_epoch, -1) << c.err;
        EXPECT_LT(std::fabs(on.bias_err_m), 1.0) << c.err;

        const Recenter off = commonClockError(false, c.err, 0.0, 60, 100.0, 8.0f);
        EXPECT_EQ(off.first.clock_step_m, 0.0) << c.err;
        EXPECT_EQ(off.first.rejected_pr, 10) << c.err;
        if (c.refused_epochs > 0)
        {
            EXPECT_EQ(off.refused_epochs, c.refused_epochs) << c.err;
            EXPECT_EQ(off.last_off_epoch + 1, c.off_s) << c.err;
        }
        else
            EXPECT_GE(off.refused_epochs, 3) << c.err;
    }
    // The quiet sky's clock (drift noise 0.036, sigma_pr 1 m): the let-ins
    // barely move it, still 88 m off a minute after a 100 m error
    const Recenter quiet_off = commonClockError(false, 100.0);
    EXPECT_GE(quiet_off.refused_epochs, 40);
    EXPECT_EQ(quiet_off.last_off_epoch, 59);
    const Recenter quiet_on = commonClockError(true, 100.0);
    EXPECT_EQ(quiet_on.refused_pr, 0);
    // an epoch 0.2 s old: the bias at the epoch is what is re-centered
    const Recenter late = commonClockError(true, 100.0, 0.2);
    EXPECT_NEAR(late.first.clock_step_m, 100.0, 1.0);
    EXPECT_EQ(late.first.rejected_pr, 0);
    EXPECT_LT(std::fabs(late.bias_err_m), 1.0);
}

TEST(RawGnssEKF, TheRecenterLeavesAPositionErrorAndNoiseToTheUpdate)
{
    // #1626 E3: the re-center takes a common error only. The receiver 50 m
    // above where the filter has it moves every pseudorange by its
    // elevation's sine (0.26-0.94 here): spread, not common, so no step. And
    // thirty epochs of noise at sigma_pr never step it.
    Clock clk;
    RawGnssEKF<double> f = converged<double>(10, clk);
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2] + 50.0, r);
    const double v[3] = {0.0, 0.0, 0.0};
    imuSecond(f);
    clk.tick(1.0);
    auto m = measure(sky, r, v, clk);
    RawGnssStats st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
    EXPECT_EQ(st.clock_step_m, 0.0);
    EXPECT_GT(st.rejected_pr, 0) << "past the gate: the case the re-center is not for";

    Clock c2;
    RawGnssEKF<double> g = converged<double>(10, c2);
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    uint32_t seed = 12345u;
    auto gauss = [&seed]() {
        double s = 0.0;
        for (int k = 0; k < 12; ++k)
        {
            seed = seed * 1664525u + 1013904223u;
            s += (seed >> 8) / 16777216.0;
        }
        return s - 6.0;                   // about N(0, 1)
    };
    for (int e = 0; e < 30; ++e)
    {
        imuSecond(g);
        c2.tick(1.0);
        m = measure(sky, r, v, c2);
        for (RawMeas& x : m)
            x.pr += gauss() * x.sigma_pr;
        st = g.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        EXPECT_EQ(st.clock_step_m, 0.0) << e;
    }
}

TEST(RawGnssEKF, AWholeMillisecondTakesTwoPseudorangesThatAgree)
{
    // #1626 E3: the whole-millisecond branch had no count or spread check: one
    // pseudorange alone a millisecond off (its own ambiguity) stepped the
    // clock. It needs two now, agreeing.
    const double ms = kC * 1e-3;
    {
        Clock clk;
        RawGnssEKF<double> f = converged<double>(10, clk);
        const auto sky = makeSky(kLla0);
        double r[3];
        geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
        const double v[3] = {0.0, 0.0, 0.0};
        imuSecond(f);
        clk.tick(1.0);
        auto m = measure(sky, r, v, clk);
        for (size_t i = 1; i < m.size(); ++i)
            m[i].has_pr = false;          // one pseudorange this epoch
        m[0].pr += ms;
        const RawGnssStats st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        EXPECT_EQ(st.clock_jump_ms, 0);
        EXPECT_NEAR(f.clockBias(), clk.bias, 1.0);
    }
    {
        Clock clk;
        RawGnssEKF<double> f = converged<double>(10, clk);
        const auto sky = makeSky(kLla0);
        double r[3];
        geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
        const double v[3] = {0.0, 0.0, 0.0};
        imuSecond(f);
        clk.tick(1.0);
        clk.bias += ms;                   // the receiver's clock this time
        auto m = measure(sky, r, v, clk);
        for (size_t i = 2; i < m.size(); ++i)
            m[i].has_pr = false;          // two pseudoranges
        const RawGnssStats st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        EXPECT_EQ(st.clock_jump_ms, 1);
        EXPECT_EQ(st.used_pr, 2);
        EXPECT_NEAR(f.clockBias(), clk.bias, 1.0);
    }
}

TEST(RawGnssEKF, ADriftStepUnderThrustIsMeasuredAtTheDopplersInstant)
{
    // #1626 E3: 15 g up, the Doppler 55.5 ms before the tag (the LC86G's), and
    // the receiver's frequency stepping 30 m/s at the fifth epoch. Its median
    // was formed at the epoch's velocity, 8.2 m/s along the vertical off the
    // Doppler's: the step came out ~5.5 m/s large here (the sky's median
    // elevation sine is 0.68) and its Dopplers were refused after it.
    const double a_ned[3] = {0.0, 0.0, -15.0 * kG};
    const double lag = 0.0555;
    RawGnssEKFParams p = quietParams();
    p.rr_lag_s = lag;
    RawGnssEKF<double> truth(p), f(p);
    const double v0[3] = {0.0, 0.0, 0.0};
    initLevel(truth, kLla0, v0);
    initLevel(f, kLla0, v0);
    const auto sky = makeSky(kLla0);
    Clock clk;
    const double still[3] = {0.0, 0.0, 0.0};
    RawGnssStats st{};
    for (int e = 0; e < 5; ++e)
    {
        const double* acc = e == 0 ? still : a_ned;
        imuSecond(truth, acc);
        imuSecond(f, acc);
        clk.tick(1.0);
        if (e == 4)
            clk.drift += 30.0;
        double r[3], v[3], a[3];
        truth.receiverEcef(r, v);
        nedToEcef(truth.lla()[0], truth.lla()[1], acc, a);
        const auto m = measure(sky, r, v, clk, a, lag);
        st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
    }
    EXPECT_NEAR(st.drift_step_mps, 30.0, 0.2);
    EXPECT_EQ(st.used_rr, 10);
    EXPECT_EQ(st.rejected_rr, 0);
    EXPECT_NEAR(double(f.clockDrift()), clk.drift, 0.05);
}

TEST(RawGnssEKF, ADriftStepOnTheL5BandAloneIsMeasuredAtItsDopplersInstants)
{
    // The same step seen by the L5 band alone, 15 g up: its Dopplers settled
    // (RawMeas::rr_settled) at the L1 band's instant, or not yet, 40 ms
    // further back, or all but the last two settled. Taken at the other's
    // instant, the step comes out ~4 m/s off.
    const double a_ned[3] = {0.0, 0.0, -15.0 * kG};
    const double still[3] = {0.0, 0.0, 0.0};
    const double v0[3] = {0.0, 0.0, 0.0};
    const double lag = 0.025, lag5 = 0.040;
    for (size_t n_settled : {0u, 8u, 10u})
    {
        SCOPED_TRACE(testing::Message() << n_settled << " settled");
        RawGnssEKFParams p = quietParams();
        p.rr_lag_s = lag;
        p.rr_lag_l5_s = lag5;
        RawGnssEKF<double> truth(p), f(p);
        initLevel(truth, kLla0, v0);
        initLevel(f, kLla0, v0);
        const auto sky = makeSky(kLla0);
        Clock clk;
        RawGnssStats st{};
        for (int e = 0; e < 5; ++e)
        {
            const double* acc = e == 0 ? still : a_ned;
            imuSecond(truth, acc);
            imuSecond(f, acc);
            clk.tick(1.0);
            if (e == 4)
                clk.drift += 30.0;
            double r[3], v[3], a[3];
            truth.receiverEcef(r, v);
            nedToEcef(truth.lla()[0], truth.lla()[1], acc, a);
            auto m = measure(sky, r, v, clk, a, lag);
            const auto young = measure(sky, r, v, clk, a, lag + lag5);
            ASSERT_EQ(m.size(), 10u);
            for (size_t i = 0; i < m.size(); ++i)
            {
                if (i >= n_settled)
                    m[i] = young[i];
                m[i].band = gnss_raw::kBandL5;
                m[i].rr_settled = i < n_settled;
            }
            st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        }
        EXPECT_NEAR(st.drift_step_mps, 30.0, 0.2);
        EXPECT_EQ(st.used_rr, 10);
        EXPECT_EQ(st.rejected_rr, 0);
        EXPECT_NEAR(double(f.clockDrift()), clk.drift, 0.05);
    }
}

TEST(RawGnssEKF, ANanInnovationIsRefusedNotFused)
{
    // #1626 E7: a NaN innovation failed `y^2 / S > gate` and so passed; the
    // state went NaN and the filter stopped for the flight. (The parser
    // guards pr and rr with isfinite; this is the update's own guard.)
    Clock clk;
    RawGnssEKF<double> f = converged<double>(10, clk);
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};
    imuSecond(f);
    clk.tick(1.0);
    auto m = measure(sky, r, v, clk);
    m[3].pr = std::numeric_limits<double>::quiet_NaN();
    m[5].rr = std::numeric_limits<double>::quiet_NaN();
    const RawGnssStats st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
    EXPECT_GE(st.rejected_pr, 1);
    EXPECT_GE(st.rejected_rr, 1);
    EXPECT_EQ(st.used_pr, 9);
    EXPECT_EQ(st.used_rr, 9);
    double e[3];
    ecefOf(f, e);
    for (int a = 0; a < 3; ++a) EXPECT_TRUE(std::isfinite(e[a])) << a;
    EXPECT_TRUE(std::isfinite(f.clockBias()));
    EXPECT_TRUE(std::isfinite(double(f.clockDrift())));
    EXPECT_LT(dist(e, r), 5.0);
}

TEST(RawGnssEKF, RefusesOneBadSatelliteThenLetsItBackIn)
{
    Clock clk;
    RawGnssEKF<double> f = converged<double>(10, clk);
    const auto sky = makeSky(kLla0);
    double r[3], r0[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};
    for (int e = 0; e < 4; ++e)
    {
        imuSecond(f);
        clk.tick(1.0);
        auto m = measure(sky, r, v, clk);
        m[3].pr += 200.0;                     // multipath gone wild on one satellite
        const RawGnssStats st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        if (e < 3)
        {
            EXPECT_EQ(st.rejected_pr, 1) << "epoch " << e;
            EXPECT_EQ(st.used_pr, 9);
        }
        else
        {
            // refused three epochs running: let in, its variance inflated
            // until it would have just passed the gate on R alone
            EXPECT_EQ(st.rejected_pr, 0);
            EXPECT_EQ(st.used_pr, 10);
            EXPECT_GE(st.nis_max, 10.83f);
            EXPECT_LT(st.nis_max, 20.0f);
        }
        EXPECT_EQ(st.used_rr, 10);
    }
    ecefOf(f, r0);
    EXPECT_LT(dist(r0, r), 5.0);              // let in once, inflated: metres, not 200
}

TEST(RawGnssEKF, OneBadFirstDopplerNoLongerSetsTheDriftForTheRest)
{
    // #1626 E2. At the flight's clk_drift_psd (100 m^2/s^3) the drift's
    // variance is back near 100 (m/s)^2 at each 1 Hz epoch, so the first
    // Doppler fused sets the drift with a gain near 1. Satellite 0 -- first in
    // the receiver's order -- 1 m/s off: fused first, it takes the drift, half
    // the others are refused against it and the rest pull the velocity (1.0-
    // 1.5 m/s off here, three epochs running). Fused nearest the epoch's
    // median first (screenRangeRates, then orderRangeRates, as the shadow's
    // screen does), it is fused last and refused, the nine used, the velocity
    // and drift what they were. Three epochs (the fourth would let it in:
    // reject_persist).
    RawGnssEKFParams p = quietParams();
    p.clk_drift_psd = 100.0;
    Clock clk;
    RawGnssEKF<double> fit = converged<double>(10, clk, p);
    RawGnssEKF<double> rx = fit;
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};
    for (int e = 0; e < 3; ++e)
    {
        imuSecond(fit);
        imuSecond(rx);
        clk.tick(1.0);
        auto m = measure(sky, r, v, clk);
        m[0].rr += 1.0;
        const int n = static_cast<int>(m.size());
        RawGnssStats sf;
        ASSERT_TRUE(fit.beginGnssRaw(m.data(), n, 0.0, sf));
        fit.screenRangeRates(m.data(), n, 0.0, sf);
        fit.orderRangeRates(n);
        EXPECT_EQ(fit.fuseIndex(n - 1), 0) << "epoch " << e;   // furthest from the median: fused last
        fit.updateGnssRawPart(m.data(), 0, n, 0.0, sf);
        EXPECT_EQ(sf.rejected_rr, 1) << "epoch " << e;
        EXPECT_EQ(sf.used_rr, 9) << "epoch " << e;
        EXPECT_NEAR(double(fit.clockDrift()), clk.drift, 0.05) << "epoch " << e;
        for (int a = 0; a < 3; ++a)
            EXPECT_NEAR(double(fit.velNed()[a]), 0.0, 0.05) << "epoch " << e << ", axis " << a;
        // the receiver's order (updateGnssRaw keeps it): E2 as it was (5
        // refused, the velocity 1.0-1.5 m/s off)
        const RawGnssStats sr = rx.updateGnssRaw(m.data(), n);
        EXPECT_GE(sr.rejected_rr, 3) << "epoch " << e;
        const double vrx = std::sqrt(double(rx.velNed()[0]) * double(rx.velNed()[0])
                                     + double(rx.velNed()[1]) * double(rx.velNed()[1])
                                     + double(rx.velNed()[2]) * double(rx.velNed()[2]));
        EXPECT_GT(vrx, 0.5) << "epoch " << e;
    }
}

TEST(RawGnssEKF, TheMediansOrderHoldsWithHalfTheEpochBad)
{
    // Ten Dopplers, four of them 20 m/s off, two each way: the median is the
    // good six's, and they are fused first; the four are refused.
    RawGnssEKFParams p = quietParams();
    p.clk_drift_psd = 100.0;
    Clock clk;
    RawGnssEKF<double> f = converged<double>(10, clk, p);
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};
    imuSecond(f);
    clk.tick(1.0);
    auto m = measure(sky, r, v, clk);
    const double offs[4] = {20.0, -20.0, 20.0, -20.0};
    for (int i = 0; i < 4; ++i)
        m[static_cast<size_t>(i)].rr += offs[i];
    const int n = static_cast<int>(m.size());
    RawGnssStats st;
    ASSERT_TRUE(f.beginGnssRaw(m.data(), n, 0.0, st));
    f.screenRangeRates(m.data(), n, 0.0, st);
    f.orderRangeRates(n);
    for (int k = 0; k < 6; ++k)
        EXPECT_GE(f.fuseIndex(k), 4) << k;
    f.updateGnssRawPart(m.data(), 0, n, 0.0, st);
    EXPECT_EQ(st.rejected_rr, 4);
    EXPECT_EQ(st.used_rr, 6);
    EXPECT_NEAR(double(f.clockDrift()), clk.drift, 0.05);
}

TEST(RawGnssEKF, TheMediansOrderIsTheReceiversUnderThreeDopplersOrWithTheOptionOff)
{
    // Two Dopplers: no median to rank by, the receiver's order. Off
    // (rr_median_order false), the same. And beginGnssRaw sets it back.
    Clock clk;
    RawGnssEKF<double> f = converged<double>(5, clk);
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};
    imuSecond(f);
    clk.tick(1.0);
    auto m = measure(sky, r, v, clk);
    m[0].rr += 1.0;
    const int n = static_cast<int>(m.size());
    RawGnssStats st;
    {
        RawGnssEKF<double> a = f;
        ASSERT_TRUE(a.beginGnssRaw(m.data(), n, 0.0, st));
        a.screenRangeRates(m.data(), n, 0.0, st);
        a.orderRangeRates(n);
        EXPECT_NE(a.fuseIndex(0), 0);
        EXPECT_EQ(a.fuseIndex(n - 1), 0);
        ASSERT_TRUE(a.beginGnssRaw(m.data(), n, 0.0, st));
        for (int k = 0; k < n; ++k)
            EXPECT_EQ(a.fuseIndex(k), k);
    }
    {
        RawGnssEKF<double> a = f;
        auto m2 = m;
        for (int i = 2; i < n; ++i)
            m2[static_cast<size_t>(i)].has_rr = false;
        ASSERT_TRUE(a.beginGnssRaw(m2.data(), n, 0.0, st));
        a.screenRangeRates(m2.data(), n, 0.0, st);
        a.orderRangeRates(n);
        for (int k = 0; k < n; ++k)
            EXPECT_EQ(a.fuseIndex(k), k);
    }
    {
        RawGnssEKF<double> a = f;
        RawGnssEKFParams p = f.params();
        p.rr_median_order = false;
        a.setParams(p);
        ASSERT_TRUE(a.beginGnssRaw(m.data(), n, 0.0, st));
        a.screenRangeRates(m.data(), n, 0.0, st);
        a.orderRangeRates(n);
        for (int k = 0; k < n; ++k)
            EXPECT_EQ(a.fuseIndex(k), k);
    }
}

TEST(RawGnssEKF, AppliesALateEpochAtItsOwnTime)
{
    // A receiver climbing at constant velocity; its epochs reach the filter
    // 0.2 s late. Truth comes from a filter given perfect IMU and no updates.
    const double vel[3] = {30.0, -20.0, -50.0};
    RawGnssEKFParams p = quietParams();
    RawGnssEKF<double> truth(p), on_time(p), late(p), naive(p);
    initLevel(truth, kLla0, vel);
    const double v_err[3] = {vel[0] + 0.5, vel[1] - 0.5, vel[2] + 0.5};
    double lla_err[3] = {kLla0[0] + 8.0 / 6.37e6, kLla0[1], kLla0[2] + 5.0};
    initLevel(on_time, lla_err, v_err);
    initLevel(late, lla_err, v_err);
    initLevel(naive, lla_err, v_err);
    const auto sky = makeSky(kLla0);
    Clock clk;
    imuSecond(truth);
    imuSecond(on_time);
    imuSecond(late);
    imuSecond(naive);
    clk.tick(1.0);
    for (int e = 0; e < 12; ++e)
    {
        double r[3], v[3];
        truth.receiverEcef(r, v);
        const auto m = measure(sky, r, v, clk);
        on_time.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        imuSecond(late, nullptr, 40);         // 0.2 s on
        late.updateGnssRaw(m.data(), static_cast<int>(m.size()), 0.2);
        imuSecond(naive, nullptr, 40);
        naive.updateGnssRaw(m.data(), static_cast<int>(m.size()));   // as if it were now
        imuSecond(truth, nullptr, 40);
        imuSecond(on_time, nullptr, 40);
        imuSecond(truth, nullptr, 160);       // to the next whole second
        imuSecond(on_time, nullptr, 160);
        imuSecond(late, nullptr, 160);
        imuSecond(naive, nullptr, 160);
        clk.tick(1.0);
    }
    double rt[3], ro[3], rl[3], rn[3];
    ecefOf(truth, rt);
    ecefOf(on_time, ro);
    ecefOf(late, rl);
    ecefOf(naive, rn);
    EXPECT_LT(dist(ro, rt), 0.5);
    EXPECT_LT(dist(rl, rt), 0.5);
    EXPECT_LT(dist(rl, ro), 0.3);
    EXPECT_GT(dist(rn, rt), 3.0);             // taking it as now costs v * 0.2 s
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(late.velNed()[i], truth.velNed()[i], 0.05);
}

TEST(RawGnssEKF, AnEpochInPartsAtOneAgeIsTheEpochAtOnce)
{
    // beginGnssRaw, then updateGnssRawPart over the satellites in two parts,
    // all at one age: updateGnssRaw, to rounding (each part takes the epoch
    // back with the velocity the parts before it left, and gates the attitude
    // with cos^4 pitch at the attitude they left: a velocity error now tilts
    // the attitude, 0.6 deg here, and the gate moves at its square, so the
    // velocity differs by ~1e-8 m/s)
    const double vel[3] = {30.0, -20.0, -50.0};
    RawGnssEKFParams p = quietParams();
    RawGnssEKF<double> truth(p), whole(p), parts(p);
    initLevel(truth, kLla0, vel);
    const double v_err[3] = {vel[0] + 0.5, vel[1] - 0.5, vel[2] + 0.5};
    double lla_err[3] = {kLla0[0] + 8.0 / 6.37e6, kLla0[1], kLla0[2] + 5.0};
    initLevel(whole, lla_err, v_err);
    initLevel(parts, lla_err, v_err);
    const auto sky = makeSky(kLla0);
    Clock clk;
    imuSecond(truth);
    imuSecond(whole);
    imuSecond(parts);
    clk.tick(1.0);
    for (int e = 0; e < 4; ++e)
    {
        double r[3], v[3];
        truth.receiverEcef(r, v);
        const auto m = measure(sky, r, v, clk);
        const int n = static_cast<int>(m.size());
        const RawGnssStats sw = whole.updateGnssRaw(m.data(), n, 0.1);
        RawGnssStats sp;
        ASSERT_TRUE(parts.beginGnssRaw(m.data(), n, 0.1, sp));
        parts.updateGnssRawPart(m.data(), 0, n / 2, 0.1, sp);
        parts.updateGnssRawPart(m.data(), n / 2, n, 0.1, sp);
        EXPECT_EQ(sp.used_pr, sw.used_pr);
        EXPECT_EQ(sp.used_rr, sw.used_rr);
        double rp[3], rw[3];
        ecefOf(parts, rp);
        ecefOf(whole, rw);
        EXPECT_LT(dist(rp, rw), 1e-6);
        for (int i = 0; i < 3; ++i)
            EXPECT_NEAR(parts.velNed()[i], whole.velNed()[i], 1e-7);
        imuSecond(truth);
        imuSecond(whole);
        imuSecond(parts);
        clk.tick(1.0);
    }
}

TEST(RawGnssEKF, AnEpochFusedInPartsBetweenStepsLandsAtItsOwnTime)
{
    // The navigation filter fuses a sky a few satellites at a time between its
    // steps (RawGnssShadow's epoch job), each part at the age the epoch has by
    // then. On the climbing receiver above it lands at the truth, and where
    // the epoch fused at once lands.
    const double vel[3] = {30.0, -20.0, -50.0};
    RawGnssEKFParams p = quietParams();
    RawGnssEKF<double> truth(p), whole(p), parts(p);
    initLevel(truth, kLla0, vel);
    const double v_err[3] = {vel[0] + 0.5, vel[1] - 0.5, vel[2] + 0.5};
    double lla_err[3] = {kLla0[0] + 8.0 / 6.37e6, kLla0[1], kLla0[2] + 5.0};
    initLevel(whole, lla_err, v_err);
    initLevel(parts, lla_err, v_err);
    const auto sky = makeSky(kLla0);
    Clock clk;
    imuSecond(truth);
    imuSecond(whole);
    imuSecond(parts);
    clk.tick(1.0);
    for (int e = 0; e < 12; ++e)
    {
        double r[3], v[3];
        truth.receiverEcef(r, v);
        const auto m = measure(sky, r, v, clk);
        const int n = static_cast<int>(m.size());
        imuSecond(whole, nullptr, 4);         // 20 ms on
        whole.updateGnssRaw(m.data(), n, 0.02);
        imuSecond(parts, nullptr, 4);
        double age = 0.02;
        RawGnssStats st;
        ASSERT_TRUE(parts.beginGnssRaw(m.data(), n, age, st));
        int samples = 4;
        for (int i = 0; i < n; i += 2)
        {
            imuSecond(parts, nullptr, 2);     // a step (10 ms) between parts
            samples += 2;
            age += 0.01;
            parts.updateGnssRawPart(m.data(), i, std::min(i + 2, n), age, st);
        }
        EXPECT_GE(st.used_pr, n - 1);
        imuSecond(truth, nullptr, 200);       // to the next whole second
        imuSecond(whole, nullptr, 196);
        imuSecond(parts, nullptr, 200 - samples);
        clk.tick(1.0);
    }
    double rt[3], rw[3], rp[3];
    ecefOf(truth, rt);
    ecefOf(whole, rw);
    ecefOf(parts, rp);
    EXPECT_LT(dist(rw, rt), 0.5);
    EXPECT_LT(dist(rp, rt), 0.5);
    EXPECT_LT(dist(rp, rw), 0.3);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(parts.velNed()[i], truth.velNed()[i], 0.05);
}

TEST(RawGnssEKF, AVelocityCorrectionMovesTheEpochItBackDatesTo)
{
    // #1626 E5: the pseudorange row has the epoch's receiver move by
    // dp - age dv when the state moves by dp, dv. The back-dated receiver
    // (receiverEcefAt) does too, so the satellites after a correction see it
    // where the row put it. It took the filter's past velocities, which no
    // correction moves: it moved by dp alone, age x dv off.
    for (const bool share : {false, true})
    {
        const double vel[3] = {30.0, -20.0, -50.0};
        RawGnssEKFParams p = quietParams();
        p.share_los = share;
        RawGnssEKF<double> truth(p), f(p);
        initLevel(truth, kLla0, vel);
        const double v_err[3] = {vel[0] + 2.0, vel[1] - 2.0, vel[2] + 2.0};
        initLevel(f, kLla0, v_err);
        const auto sky = makeSky(kLla0);
        Clock clk;
        imuSecond(truth);
        imuSecond(f);
        clk.tick(1.0);
        double r[3], v[3];
        truth.receiverEcef(r, v);
        const auto m = measure(sky, r, v, clk);
        const int n = static_cast<int>(m.size());
        const double age = 0.5;
        imuSecond(f, nullptr, 100);           // the epoch reaches it 0.5 s late
        RawGnssStats st;
        ASSERT_TRUE(f.beginGnssRaw(m.data(), n, age, st));
        double r0[3], v0[3], re0[3], ve0[3];
        f.receiverEcef(r0, v0);
        f.receiverEcefAt(age, re0, ve0);
        f.updateGnssRawPart(m.data(), 0, 2, age, st);
        ASSERT_EQ(st.used_rr, 2);
        double r1[3], v1[3], re1[3], ve1[3];
        f.receiverEcef(r1, v1);
        f.receiverEcefAt(age, re1, ve1);
        double dv = 0.0, want[3];
        for (int a = 0; a < 3; ++a)
        {
            dv += (v1[a] - v0[a]) * (v1[a] - v0[a]);
            want[a] = re0[a] + (r1[a] - r0[a]) - age * (v1[a] - v0[a]);
        }
        // the two Dopplers move it 0.69 m/s; the old back-dating 0.34 m off
        EXPECT_GT(std::sqrt(dv), 0.3) << "share_los " << share;
        EXPECT_LT(dist(re1, want), 1e-6) << "share_los " << share;
    }
}

TEST(RawGnssEKF, ALateEpochWithAVelocityErrorLandsWhereItWouldOnTime)
{
    // One epoch, 2 m/s of velocity error on each axis: fused on time, or
    // 0.5 s late at its own age. Each satellite's Doppler corrects the
    // velocity; the later satellites take the epoch's receiver back by the
    // velocity as corrected (#1626 E5), so the late epoch lands where the
    // one on time does, carried 0.5 s by the IMU.
    const double vel[3] = {30.0, -20.0, -50.0};
    RawGnssEKFParams p = quietParams();
    // the attitude and the IMU biases known: no correction to them for the
    // half second to carry differently (a tilt the epoch put right on time
    // turns the velocity over it, at g)
    p.p0_att = p.p0_hdg = 1e-6;
    p.p0_abias = p.p0_wbias = 1e-6;
    RawGnssEKF<double> truth(p), on_time(p), late(p);
    initLevel(truth, kLla0, vel);
    const double v_err[3] = {vel[0] + 2.0, vel[1] - 2.0, vel[2] + 2.0};
    double lla_err[3] = {kLla0[0] + 8.0 / 6.37e6, kLla0[1], kLla0[2] + 5.0};
    initLevel(on_time, lla_err, v_err);
    initLevel(late, lla_err, v_err);
    const auto sky = makeSky(kLla0);
    Clock clk;
    imuSecond(truth);
    imuSecond(on_time);
    imuSecond(late);
    clk.tick(1.0);
    double r[3], v[3];
    truth.receiverEcef(r, v);
    const auto m = measure(sky, r, v, clk);
    const int n = static_cast<int>(m.size());
    const RawGnssStats so = on_time.updateGnssRaw(m.data(), n);
    imuSecond(on_time, nullptr, 100);
    imuSecond(late, nullptr, 100);
    const RawGnssStats sl = late.updateGnssRaw(m.data(), n, 0.5);
    imuSecond(truth, nullptr, 100);
    EXPECT_EQ(so.used_pr, n);
    EXPECT_EQ(sl.used_pr, n);
    double rt[3], ro[3], rl[3];
    ecefOf(truth, rt);
    ecefOf(on_time, ro);
    ecefOf(late, rl);
    EXPECT_EQ(so.used_rr, n);
    EXPECT_EQ(sl.used_rr, n);
    // measured: 2.3 mm apart; 1.38 m with the epoch back-dated by the past
    // velocities (1.28 m from the truth, the one on time 0.17 m)
    EXPECT_LT(dist(rl, ro), 0.02);
    EXPECT_LT(dist(rl, rt), 0.3);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(late.velNed()[i], on_time.velNed()[i], 0.005);
}

TEST(RawGnssEKF, TheSpecificForceTurnsAtTheStepsMiddle)
{
    // #1626 E6: 15 g along the nose, pitching over at 0.2 rad/s, for 2 s in
    // 10 ms steps (the navigation filter's), against 0.1 ms steps (the same
    // integration, its error 100 x smaller). The force is the step's mean, so
    // it turns to NED at the step's middle; at the start's attitude it ran
    // th x f / 2 off each step, 0.15 m/s^2 across the nose.
    RawGnssEKF<double> coarse(quietParams()), fine(quietParams());
    const double v0[3] = {0.0, 0.0, -50.0};
    initLevel(coarse, kLla0, v0);
    initLevel(fine, kLla0, v0);
    const double acc[3] = {147.1, 0.0, 0.0};
    const double gyro[3] = {0.0, 0.2, 0.0};
    for (int i = 0; i < 200; ++i)
        coarse.propagate(acc, gyro, 0.01);
    for (int i = 0; i < 20000; ++i)
        fine.propagate(acc, gyro, 0.0001);
    double dv = 0.0;
    for (int i = 0; i < 3; ++i)
        dv += (coarse.velNed()[i] - fine.velNed()[i]) * (coarse.velNed()[i] - fine.velNed()[i]);
    // measured: 0.0002 m/s; 0.29 m/s at the start's attitude
    EXPECT_LT(std::sqrt(dv), 0.005);
}

TEST(RawGnssEKF, AShockHoldTurnsNeitherTheAttitudeNorTheForce)
{
    // #1190, #1626 N9: 100 ms of a railed gyro (4500 dps on two axes, as the
    // 2026-08-29 nose burst) under 15 g, held: the state is the one a still
    // gyro gives, and only the attitude's variance differs, by the hold's
    // (sigma T / 2)^2. The rate checks that widen still see the gyro.
    RawGnssEKF<double> held(quietParams()), still(quietParams()), turned(quietParams());
    const double v0[3] = {0.0, 0.0, -50.0};
    initLevel(held, kLla0, v0);
    initLevel(still, kLla0, v0);
    initLevel(turned, kLla0, v0);
    held.setTrackRate(true);
    const double acc[3] = {147.1, 3.0, -2.0};
    const double railed[3] = {78.5, -78.5, 10.0};
    const double none[3] = {0.0, 0.0, 0.0};
    const int n = 20;
    const double dt = 0.005;
    for (int i = 0; i < n; ++i)
    {
        held.propagate(acc, railed, dt, true);
        still.propagate(acc, none, dt);
        turned.propagate(acc, railed, dt);
    }
    double dq = 0.0;
    for (int i = 0; i < 4; ++i)
        dq += held.quat()[i] * still.quat()[i];
    EXPECT_GT(std::fabs(dq), 1.0 - 1e-12);                       // the same attitude
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(held.velNed()[i], still.velNed()[i], 1e-9) << i;
        EXPECT_NEAR(held.lla()[i], still.lla()[i], i < 2 ? 1e-15 : 1e-9) << i;
    }
    const double s = 0.5 * RawGnssEKF<double>::kShockHoldRateSigma * n * dt;
    for (int i = 6; i < 9; ++i)
        EXPECT_NEAR(held.P(i, i) - still.P(i, i), s * s, 1e-9 * s * s) << i;
    double all = 0.0, across = 0.0;
    held.takeRatePeak(all, across);
    EXPECT_NEAR(all, std::sqrt(2.0 * 78.5 * 78.5 + 100.0), 1e-9);
    // and unheld the same gyro turns it: 11.2 rad about one axis, 81 deg from
    // where it started
    double dt_q = 0.0;
    for (int i = 0; i < 4; ++i)
        dt_q += turned.quat()[i] * still.quat()[i];
    EXPECT_LT(std::fabs(dt_q), std::cos(0.5 * 60.0 * kPi / 180.0));
    // a step without the hold starts its clock over
    held.propagate(acc, none, dt);
    held.propagate(acc, railed, dt, true);
    still.propagate(acc, none, dt);
    still.propagate(acc, none, dt);
    const double s1 = 0.5 * RawGnssEKF<double>::kShockHoldRateSigma * dt;
    EXPECT_NEAR(held.P(6, 6) - still.P(6, 6), s * s + s1 * s1, 1e-9 * s * s);
}

TEST(RawGnssEKF, PredictsADopplerThatLagsItsTag)
{
    // 2 g of upward acceleration; the receiver reports the range rate 55.5 ms
    // before each epoch's tag, as the LC86G does.
    const double a_ned[3] = {0.0, 0.0, -20.0};
    const double lag = 0.0555;
    RawGnssEKFParams with_lag = quietParams(), without = quietParams();
    with_lag.rr_lag_s = lag;
    RawGnssEKF<double> truth(with_lag), f(with_lag), g(without);
    const double v0[3] = {0.0, 0.0, 0.0};
    initLevel(truth, kLla0, v0);
    initLevel(f, kLla0, v0);
    initLevel(g, kLla0, v0);
    const auto sky = makeSky(kLla0);
    Clock clk;
    double worst_f = 0.0, worst_g = 0.0;
    const double still[3] = {0.0, 0.0, 0.0};
    for (int e = 0; e < 8; ++e)
    {
        const double* acc = e == 0 ? still : a_ned;   // the first epoch at rest: the clock starts exact
        imuSecond(truth, acc);
        imuSecond(f, acc);
        imuSecond(g, acc);
        clk.tick(1.0);
        double r[3], v[3], a[3];
        truth.receiverEcef(r, v);
        nedToEcef(truth.lla()[0], truth.lla()[1], acc, a);
        const auto m = measure(sky, r, v, clk, a, lag);
        f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        g.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        if (e >= 2)
        {
            worst_f = std::fmax(worst_f, std::fabs(f.velNed()[2] - truth.velNed()[2]));
            worst_g = std::fmax(worst_g, std::fabs(g.velNed()[2] - truth.velNed()[2]));
        }
    }
    EXPECT_LT(worst_f, 0.05);                 // the lag modelled
    EXPECT_GT(worst_g, 0.3);                  // ignored: the Doppler drags the velocity back 20 * 0.0555 m/s
}

TEST(RawGnssEKF, AnL5BandDopplerIsTakenAtItsOwnLag)
{
    // 2 g up. Each satellite's L1-band Doppler 25 ms before the tag, its
    // L5-band one (RawMeas band 1, a Doppler only) 40 ms further back, as the
    // PX1105R's on the RF rig (ReceiverProfile.h px1105rProfile, rr_lag_l5_s).
    // A filter that knows the L5 band's extra lag takes every L5 row and holds
    // the velocity; one that takes both bands at the L1 band's instant sees
    // each L5 row up to 0.8 m/s off, and once its gate's persistence lets them
    // in its vertical velocity is dragged.
    const double a_ned[3] = {0.0, 0.0, -20.0};
    const double lag = 0.025, lag5 = 0.040;
    RawGnssEKFParams own = quietParams(), same = quietParams();
    own.rr_lag_s = same.rr_lag_s = lag;
    own.rr_lag_l5_s = lag5;
    same.rr_lag_l5_s = 0.0;
    RawGnssEKF<double> truth(own), f(own), g(same);
    const double v0[3] = {0.0, 0.0, 0.0};
    initLevel(truth, kLla0, v0);
    initLevel(f, kLla0, v0);
    initLevel(g, kLla0, v0);
    const auto sky = makeSky(kLla0);
    Clock clk;
    double worst_f = 0.0, worst_g = 0.0;
    const double still[3] = {0.0, 0.0, 0.0};
    for (int e = 0; e < 8; ++e)
    {
        const double* acc = e == 0 ? still : a_ned;
        imuSecond(truth, acc);
        imuSecond(f, acc);
        imuSecond(g, acc);
        clk.tick(1.0);
        double r[3], v[3], a[3];
        truth.receiverEcef(r, v);
        nedToEcef(truth.lla()[0], truth.lla()[1], acc, a);
        auto m = measure(sky, r, v, clk, a, lag);
        auto m5 = measure(sky, r, v, clk, a, lag + lag5);
        for (RawMeas& x : m5)
        {
            x.band = gnss_raw::kBandL5;
            x.has_pr = false;             // its code never fused as it came (CodeBridge.h)
            m.push_back(x);
        }
        const RawGnssStats sf = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        const RawGnssStats sg = g.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        if (e >= 2)
        {
            worst_f = std::fmax(worst_f, std::fabs(f.velNed()[2] - truth.velNed()[2]));
            worst_g = std::fmax(worst_g, std::fabs(g.velNed()[2] - truth.velNed()[2]));
            EXPECT_EQ(sf.used_rr, static_cast<int>(m.size())) << e;   // both bands' Dopplers
            EXPECT_EQ(sf.rejected_rr, 0) << e;
            (void)sg;
        }
    }
    EXPECT_LT(worst_f, 0.01);                 // the lags modelled: the truth's own Dopplers
    EXPECT_GT(worst_g, 0.05);                 // ignored: the gate lets the L5 rows back in, dragging (0.09 m/s)
}

TEST(RawGnssEKF, ASettledL5BandDopplerIsTakenAtTheL1BandsInstant)
{
    // 2 g up again. Half the sky's L5-band Dopplers are settled
    // (RawMeas::rr_settled: their channels have held their carrier) and come at
    // the L1 band's instant, the other half 40 ms further back. A filter told
    // which is which takes every row and holds the velocity, the whole epoch at
    // once or in parts, with the shared geometry too, and in an epoch of pairs,
    // where both instants are rr_pair_lag_s further back; the same rows with the
    // mark off, or on every one, pull it off.
    const double a_ned[3] = {0.0, 0.0, -20.0};
    const double still[3] = {0.0, 0.0, 0.0};
    const double v0[3] = {0.0, 0.0, 0.0};
    const double lag0 = 0.025, lag5 = 0.040, pair_lag = 0.025;
    enum Mark { kTold, kNone, kAll };
    for (int c = 0; c < 8; ++c)
    {
        const bool share = c & 1, parts = c & 2, paired = c & 4;
        const double lag = lag0 + (paired ? pair_lag : 0.0);
        SCOPED_TRACE(testing::Message() << "shared geometry " << share << ", in parts " << parts << ", in pairs "
                                        << paired);
        double worst[3] = {};
        for (Mark mark : {kTold, kNone, kAll})
        {
            RawGnssEKFParams p = quietParams();
            p.rr_lag_s = lag0;
            p.rr_pair_lag_s = pair_lag;
            p.rr_lag_l5_s = lag5;
            p.share_los = share;
            RawGnssEKF<double> truth(p), f(p);
            initLevel(truth, kLla0, v0);
            initLevel(f, kLla0, v0);
            f.setRrPaired(paired);
            const auto sky = makeSky(kLla0);
            Clock clk;
            for (int e = 0; e < 8; ++e)
            {
                const double* acc = e == 0 ? still : a_ned;
                imuSecond(truth, acc);
                imuSecond(f, acc);
                clk.tick(1.0);
                double r[3], v[3], a[3];
                truth.receiverEcef(r, v);
                nedToEcef(truth.lla()[0], truth.lla()[1], acc, a);
                auto m = measure(sky, r, v, clk, a, lag);
                const auto young = measure(sky, r, v, clk, a, lag + lag5);
                const size_t n1 = m.size();
                for (size_t i = 0; i < n1; ++i)
                {
                    const bool settled = i % 2 == 0;
                    RawMeas x = settled ? m[i] : young[i];
                    x.band = gnss_raw::kBandL5;
                    x.has_pr = false;
                    x.rr_settled = mark == kAll || (mark == kTold && settled);
                    m.push_back(x);
                }
                const int n = static_cast<int>(m.size());
                RawGnssStats st;
                if (parts)
                {
                    ASSERT_TRUE(f.beginGnssRaw(m.data(), n, 0.0, st));
                    for (int i = 0; i < n; i += 3)
                        f.updateGnssRawPart(m.data(), i, std::min(i + 3, n), 0.0, st);
                }
                else
                    st = f.updateGnssRaw(m.data(), n);
                if (e < 2)
                    continue;
                worst[mark] = std::fmax(worst[mark], std::fabs(f.velNed()[2] - truth.velNed()[2]));
                if (mark == kTold)
                {
                    EXPECT_EQ(st.used_rr, n) << e;
                    EXPECT_EQ(st.rejected_rr, 0) << e;
                }
            }
        }
        EXPECT_LT(worst[kTold], 0.01);
        EXPECT_GT(worst[kNone], 0.03);
        EXPECT_GT(worst[kAll], 0.03);
    }
}

TEST(RawGnssEKF, AnL5BandRowsRefusalsAreItsOwn)
{
    // An L5-band row that keeps failing the gate is let back in after
    // reject_persist of its own refusals, not its satellite's L1-band row's:
    // the L1 rows of a clean sky keep passing while one satellite's L5 Doppler
    // is 30 m/s off, and every L1 Doppler is used every epoch.
    RawGnssEKFParams p = quietParams();
    p.reject_persist_rr = 100;            // never let back in over this run
    RawGnssEKF<double> truth(p), f(p);
    const double v0[3] = {0.0, 0.0, 0.0};
    initLevel(truth, kLla0, v0);
    initLevel(f, kLla0, v0);
    const auto sky = makeSky(kLla0);
    Clock clk;
    for (int e = 0; e < 6; ++e)
    {
        imuSecond(truth);
        imuSecond(f);
        clk.tick(1.0);
        double r[3], v[3];
        truth.receiverEcef(r, v);
        auto m = measure(sky, r, v, clk);
        const int n1 = static_cast<int>(m.size());
        RawMeas bad = m[0];
        bad.band = gnss_raw::kBandL5;
        bad.has_pr = false;
        bad.rr += 30.0;
        m.push_back(bad);
        const RawGnssStats st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        if (e >= 1)
        {
            EXPECT_EQ(st.used_rr, n1) << e;   // every L1 Doppler, none of the bad L5 one
            EXPECT_EQ(st.rejected_rr, 1) << e;
        }
    }
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(f.velNed()[i], 0.0, 0.05);
}

TEST(RawGnssEKF, AnEpochInPairsTakesItsDopplersAtThePairsLag)
{
    // The Dopplers in pairs (rr_pair_lag_s, setRrPaired): an epoch in pairs is
    // taken rr_pair_lag_s further back, bit for bit as a filter whose every
    // epoch lags that much (its one consumer here, the update, takes the
    // satellite's range acceleration first, as that filter does); one as it
    // came at rr_lag_s, bit for bit as a filter with no pair lag. With no pair
    // lag in the params an epoch cannot be in pairs.
    const double a_ned[3] = {0.0, 0.0, -20.0};
    const double lag = 0.025;
    RawGnssEKFParams all_lag = quietParams(), none = quietParams(), pairs = quietParams();
    all_lag.rr_lag_s = lag;
    none.rr_lag_s = 0.0;
    pairs.rr_lag_s = 0.0;
    pairs.rr_pair_lag_s = lag;
    {
        RawGnssEKF<double> f(none);
        f.setRrPaired(true);
        EXPECT_FALSE(f.rrPaired());
        EXPECT_EQ(f.rrLag(), 0.0);
        EXPECT_EQ(f.rrPairLag(), 0.0);
        RawGnssEKF<double> g(pairs);
        EXPECT_FALSE(g.rrPaired());
        EXPECT_EQ(g.rrLag(), 0.0);
        g.setRrPaired(true);
        EXPECT_TRUE(g.rrPaired());
        EXPECT_EQ(g.rrLag(), lag);
        EXPECT_EQ(g.rrPairLag(), lag);
    }
    for (bool in_pairs : {true, false})
    {
        SCOPED_TRACE(in_pairs ? "in pairs" : "as it came");
        RawGnssEKF<double> truth(all_lag), ref(in_pairs ? all_lag : none), f(pairs);
        const double v0[3] = {0.0, 0.0, 0.0};
        initLevel(truth, kLla0, v0);
        initLevel(ref, kLla0, v0);
        initLevel(f, kLla0, v0);
        const auto sky = makeSky(kLla0);
        Clock clk;
        const double still[3] = {0.0, 0.0, 0.0};
        double worst = 0.0;
        for (int e = 0; e < 8; ++e)
        {
            const double* acc = e == 0 ? still : a_ned;
            imuSecond(truth, acc);
            imuSecond(ref, acc);
            imuSecond(f, acc);
            clk.tick(1.0);
            double r[3], v[3], a[3];
            truth.receiverEcef(r, v);
            nedToEcef(truth.lla()[0], truth.lla()[1], acc, a);
            const auto m = measure(sky, r, v, clk, a, in_pairs ? lag : 0.0);
            f.setRrPaired(in_pairs);
            ref.updateGnssRaw(m.data(), static_cast<int>(m.size()));
            f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
            for (int i = 0; i < 3; ++i)
            {
                EXPECT_EQ(f.velNed()[i], ref.velNed()[i]);
                EXPECT_EQ(f.lla()[i], ref.lla()[i]);
            }
            if (in_pairs && e >= 2)
                worst = std::fmax(worst, std::fabs(f.velNed()[2] - truth.velNed()[2]));
        }
        if (in_pairs)
            EXPECT_LT(worst, 0.05);
    }
}

TEST(RawGnssEKF, AnEpochInPairsTakesEachSatellitesRangeAccelerationOnce)
{
    // The boost screen first, then the update: on an epoch in pairs the update
    // reuses each satellite's range acceleration as the screen took it, at the
    // state before any of the epoch's updates moved it -- against a filter that
    // takes it again at each, a difference of the term's change with the
    // receiver's velocity (~4e-4 m/s^2 for each m/s) over 25 ms: nothing
    // against the Doppler's noise
    const double a_ned[3] = {0.0, 0.0, -20.0};
    const double lag = 0.025;
    RawGnssEKFParams all_lag = quietParams(), pairs = quietParams();
    all_lag.rr_lag_s = lag;
    pairs.rr_lag_s = 0.0;
    pairs.rr_pair_lag_s = lag;
    RawGnssEKF<double> truth(all_lag), ref(all_lag), f(pairs);
    const double v0[3] = {0.0, 0.0, 0.0};
    const double v_err[3] = {1.0, -1.0, 2.0};   // velocity errors the epoch's updates correct
    initLevel(truth, kLla0, v0);
    initLevel(ref, kLla0, v_err);
    initLevel(f, kLla0, v_err);
    const auto sky = makeSky(kLla0);
    Clock clk;
    const double still[3] = {0.0, 0.0, 0.0};
    double worst = 0.0, moved = 0.0;
    for (int e = 0; e < 6; ++e)
    {
        const double* acc = e == 0 ? still : a_ned;
        imuSecond(truth, acc);
        imuSecond(ref, acc);
        imuSecond(f, acc);
        clk.tick(1.0);
        double r[3], v[3], a[3];
        truth.receiverEcef(r, v);
        nedToEcef(truth.lla()[0], truth.lla()[1], acc, a);
        const auto m = measure(sky, r, v, clk, a, lag);
        const int n = static_cast<int>(m.size());
        f.setRrPaired(true);
        RawGnssStats sr, sf;
        ASSERT_TRUE(ref.beginGnssRaw(m.data(), n, 0.0, sr));
        ASSERT_TRUE(f.beginGnssRaw(m.data(), n, 0.0, sf));
        ref.screenRangeRates(m.data(), n, 0.0, sr);
        f.screenRangeRates(m.data(), n, 0.0, sf);
        EXPECT_EQ(sf.screen_refused, sr.screen_refused);
        const float v_before = f.velNed()[2];
        ref.updateGnssRawPart(m.data(), 0, n, 0.0, sr);
        f.updateGnssRawPart(m.data(), 0, n, 0.0, sf);
        moved = std::fmax(moved, std::fabs(double(f.velNed()[2]) - double(v_before)));
        for (int i = 0; i < 3; ++i)
            worst = std::fmax(worst, std::fabs(double(f.velNed()[i]) - double(ref.velNed()[i])));
    }
    EXPECT_GT(moved, 0.5);       // the updates moved the velocity the screen saw
    EXPECT_LT(worst, 1.0e-4);    // and the term taken once is the same to a tenth of a millimetre a second
                                 //   (1.3e-5 here, with the velocity 1-2 m/s off at the screen)
    EXPECT_GT(worst, 0.0);       // (not the same bits: the reuse is there)
}

// ---- the barometer and zero velocity (#1600: the shadow's aiding without satellites)

TEST(RawGnssEKF, AnEpochUnderThrustTakesItsDopplersAtTheThrustsLag)
{
    // The Doppler's lag under thrust (rr_dyn_lag_s, setRrDynLag): an epoch
    // given it is taken that much further back, bit for bit as a filter whose
    // every epoch lags that much; given none, as one with none. dynLagFor: the
    // lag by the specific force, none below rr_dyn_lag_g0, all of it above
    // rr_dyn_lag_g1, linear between; nothing without rr_dyn_lag_s. The
    // specific force it goes by is the IMU's, low-passed, and only kept with
    // rr_dyn_lag_s on.
    const double a_ned[3] = {0.0, 0.0, -20.0};
    const double lag = 0.060;
    RawGnssEKFParams all_lag = quietParams(), none = quietParams(), dyn = quietParams();
    all_lag.rr_lag_s = lag;
    none.rr_lag_s = 0.0;
    dyn.rr_lag_s = 0.0;
    dyn.rr_dyn_lag_s = lag;
    {
        RawGnssEKF<double> f(none), g(dyn);
        EXPECT_EQ(f.dynLagFor(30.0), 0.0);
        EXPECT_EQ(g.dynLagFor(11.0), 0.0);
        EXPECT_EQ(g.dynLagFor(11.5), 0.0);
        EXPECT_DOUBLE_EQ(g.dynLagFor(12.0), 0.5 * lag);
        EXPECT_EQ(g.dynLagFor(12.5), lag);
        EXPECT_EQ(g.dynLagFor(30.0), lag);
        EXPECT_EQ(g.rrLag(), 0.0);
        g.setRrDynLag(lag);
        EXPECT_EQ(g.rrLag(), lag);
        g.setRrDynLag(0.0);
        EXPECT_EQ(g.rrLag(), 0.0);
        // the low-passed specific force: 1 g from the start, 15 g a second
        // into a 15 g push, a tenth of a second's time constant; not kept
        // without the lag
        const double v0[3] = {0.0, 0.0, 0.0};
        initLevel(f, kLla0, v0);
        initLevel(g, kLla0, v0);
        EXPECT_EQ(g.specificForceLpG(), 1.0);
        const double push[3] = {0.0, 0.0, -14.0 * kG};
        imuSecond(f, push);
        imuSecond(g, push);
        EXPECT_EQ(f.specificForceLpG(), 1.0);
        EXPECT_NEAR(g.specificForceLpG(), 15.0, 1e-2);
        EXPECT_EQ(g.dynLagFor(g.specificForceLpG()), lag);
    }
    for (bool thrust : {true, false})
    {
        SCOPED_TRACE(thrust ? "under thrust" : "without");
        RawGnssEKF<double> truth(all_lag), ref(thrust ? all_lag : none), f(dyn);
        const double v0[3] = {0.0, 0.0, 0.0};
        initLevel(truth, kLla0, v0);
        initLevel(ref, kLla0, v0);
        initLevel(f, kLla0, v0);
        const auto sky = makeSky(kLla0);
        Clock clk;
        const double still[3] = {0.0, 0.0, 0.0};
        double worst = 0.0;
        for (int e = 0; e < 8; ++e)
        {
            const double* acc = e == 0 ? still : a_ned;
            imuSecond(truth, acc);
            imuSecond(ref, acc);
            imuSecond(f, acc);
            clk.tick(1.0);
            double r[3], v[3], a[3];
            truth.receiverEcef(r, v);
            nedToEcef(truth.lla()[0], truth.lla()[1], acc, a);
            const auto m = measure(sky, r, v, clk, a, thrust ? lag : 0.0);
            f.setRrDynLag(thrust ? lag : 0.0);
            ref.updateGnssRaw(m.data(), static_cast<int>(m.size()));
            f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
            for (int i = 0; i < 3; ++i)
            {
                EXPECT_EQ(f.velNed()[i], ref.velNed()[i]);
                EXPECT_EQ(f.lla()[i], ref.lla()[i]);
            }
            if (thrust && e >= 2)
                worst = std::fmax(worst, std::fabs(f.velNed()[2] - truth.velNed()[2]));
        }
        if (thrust)
            EXPECT_LT(worst, 0.05);
    }
}

TEST(RawGnssEKF, TheAccelerometersNoiseGrowsPastOneGOnly)
{
    // a_noise_per_g: the velocity's variance grows by (a_noise_per_g times
    // the specific force past 1 g)^2 a second more than a_noise alone gives;
    // at 1 g and under (the pad, a coast) it is that filter bit for bit
    RawGnssEKFParams plain = quietParams(), grows = quietParams();
    grows.a_noise_per_g = 0.01;
    RawGnssEKF<double> f(plain), g(grows);
    const double v0[3] = {0.0, 0.0, 0.0};
    initLevel(f, kLla0, v0);
    initLevel(g, kLla0, v0);
    imuSecond(f);
    imuSecond(g);
    const double coast[3] = {0.0, 0.0, kG};     // free fall: no specific force
    imuSecond(f, coast);
    imuSecond(g, coast);
    for (int i = 0; i < 19; ++i)
        for (int j = 0; j < 19; ++j)
            EXPECT_EQ(g.P(i, j), f.P(i, j)) << i << "," << j;
    const double push[3] = {0.0, 0.0, -9.0 * kG};   // 10 g of specific force: 9 past 1
    imuSecond(f, push);
    imuSecond(g, push);
    const double extra = (0.01 * 9.0 * kG) * (0.01 * 9.0 * kG);   // a second of it
    for (int i = 3; i < 6; ++i)
        EXPECT_NEAR(g.P(i, i) - f.P(i, i), extra, 0.01 * extra) << i;
}

TEST(RawGnssEKF, AHeightHoldsTheVerticalAnIMUWouldLose)
{
    // An accelerometer 0.3 m/s^2 strong in the vertical for 20 s: alone it
    // climbs 60 m; a height at the true one every 0.1 s (2 m sigma) holds it
    // within a couple of metres (0.7 m, the velocity 0.64 m/s). That error is
    // three of p0_abias's 0.1 m/s^2: the height moves the velocity as far as
    // the bias's doubt says the IMU may be off, and with the 0.981 before
    // 2026-12-14 it held 0.15 m and 0.30 m/s.
    for (bool with_height : {false, true})
    {
        RawGnssEKF<float> f(quietParams());
        const double v0[3] = {0.0, 0.0, 0.0};
        initLevel(f, kLla0, v0);
        const double a_up[3] = {0.0, 0.0, -0.3};   // NED: up
        for (int s = 0; s < 200; ++s)
        {
            imuSecond(f, a_up, 20);                 // 0.1 s
            if (with_height)
                f.updateHeight(kLla0[2], 4.0f);
        }
        if (with_height)
        {
            EXPECT_NEAR(f.lla()[2], kLla0[2], 3.0);
            EXPECT_NEAR(f.velNed()[2], 0.0f, 0.8f);
        }
        else
        {
            EXPECT_GT(f.lla()[2] - kLla0[2], 55.0);
        }
        expectCovarianceHealthy(f);
    }
}

TEST(RawGnssEKF, ZeroVelocityMovesOnlyPositionAndVelocity)
{
    RawGnssEKF<float> f(quietParams());
    const double v0[3] = {3.0, -2.0, 1.0};
    initLevel(f, kLla0, v0);
    imuSecond(f);                                    // 1 s at that velocity: the attitude and biases correlate
    const float q0[4] = {f.quat()[0], f.quat()[1], f.quat()[2], f.quat()[3]};
    const float ab0[3] = {f.accelBias()[0], f.accelBias()[1], f.accelBias()[2]};
    const float wb0[3] = {f.gyroBias()[0], f.gyroBias()[1], f.gyroBias()[2]};
    for (int k = 0; k < 30; ++k)                     // 3 s at 10 Hz, still
    {
        imuSecond(f, nullptr, 20);
        f.updateZeroVelocity(0.5f);
    }
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(f.velNed()[i], 0.0f, 0.1f);
        EXPECT_FLOAT_EQ(f.accelBias()[i], ab0[i]);
        EXPECT_FLOAT_EQ(f.gyroBias()[i], wb0[i]);
    }
    for (int i = 0; i < 4; ++i)
        EXPECT_FLOAT_EQ(f.quat()[i], q0[i]);
    expectCovarianceHealthy(f);
}

// ---- a tilt's velocity: the specific force's Jacobian (#1626 E1)

namespace
{

// A level filter at rest whose tilt has the 1-sigma s (the half-angle state:
// a rotation of 2 s) about north and east, nothing shared with the rest.
RawGnssEKF<double> tiltSigma(double s)
{
    RawGnssEKFParams p = quietParams();
    p.p0_att = s;
    RawGnssEKF<double> f(p);
    const double v0[3] = {0.0, 0.0, 0.0}, q[4] = {1.0, 0.0, 0.0, 0.0};
    f.init(kLla0, v0, q, 0.0);
    return f;
}

void stepBoth(RawGnssEKF<double>& a, RawGnssEKF<double>& b, const double acc[3], int steps)
{
    const double gyro[3] = {0.0, 0.0, 0.0};
    for (int i = 0; i < steps; ++i)
    {
        a.propagate(acc, gyro, kDt);
        b.propagate(acc, gyro, kDt);
    }
}

}  // namespace

TEST(RawGnssEKF, OnThePadATiltDrivesTheHorizontalVelocity)
{
    // Still and level, the accelerometer reads g up: a tilt theta turns g theta
    // of it into a horizontal acceleration, v' = Tb2n f + g. So against a filter
    // whose tilt is known, a tilt sigma s gives the velocity a cross-covariance
    // F_va s^2 t with it and F_va s^2 F_va' t^2 more variance, F_va = -2 Tb2n
    // [f x]: -2 g between the turn about y and north, 2 g between the turn
    // about x and east, nothing to the vertical. (Built from the kinematic
    // acceleration, 0 here, the filter saw none of it.)
    using F = RawGnssEKF<double>;
    const double s = 0.02;                               // 2.3 deg of tilt
    F known = tiltSigma(1.0e-3), tilted = tiltSigma(s);
    const double acc[3] = {0.0, 0.0, -kG};
    stepBoth(known, tilted, acc, 200);                   // 1 s
    const double t = 1.0, ds2 = s * s - 1.0e-6, g2 = 2.0 * kG;
    auto d = [&](int i, int j) { return tilted.P(i, j) - known.P(i, j); };
    EXPECT_NEAR(d(F::kVel, F::kAtt + 1), -g2 * ds2 * t, 1.0e-9);
    EXPECT_NEAR(d(F::kVel + 1, F::kAtt), g2 * ds2 * t, 1.0e-9);
    EXPECT_NEAR(d(F::kVel, F::kAtt), 0.0, 1.0e-12);
    EXPECT_NEAR(d(F::kVel + 1, F::kAtt + 1), 0.0, 1.0e-12);
    for (int k = 0; k < 3; ++k)
        EXPECT_NEAR(d(F::kVel + 2, F::kAtt + k), 0.0, 1.0e-12) << k;
    EXPECT_NEAR(d(F::kVel, F::kVel), g2 * g2 * ds2 * t * t, 1.0e-9);     // 0.15 (m/s)^2
    EXPECT_NEAR(d(F::kVel + 1, F::kVel + 1), g2 * g2 * ds2 * t * t, 1.0e-9);
    EXPECT_NEAR(d(F::kVel + 2, F::kVel + 2), 0.0, 1.0e-12);
    EXPECT_GT(d(F::kVel, F::kVel), 0.1);
    expectCovarianceHealthy(tilted);
}

TEST(RawGnssEKF, InFreeFallATiltDrivesNoVelocity)
{
    // Falling with nothing pushing (a drag-free coast), the accelerometer reads
    // 0: whatever the tilt, the velocity is gravity's alone. A tilt sigma builds
    // no velocity-attitude cross-covariance, and the velocity's variance grows
    // as a known tilt's does. (The kinematic acceleration's block, -2 Tb2n
    // [(f + Tn2b g) x], built 2 g of it here.)
    using F = RawGnssEKF<double>;
    F known = tiltSigma(1.0e-3), tilted = tiltSigma(0.02);
    const double acc[3] = {0.0, 0.0, 0.0};
    stepBoth(known, tilted, acc, 200);
    for (int i = 0; i < 3; ++i)
    {
        for (int k = 0; k < 3; ++k)
            EXPECT_NEAR(tilted.P(F::kVel + i, F::kAtt + k), 0.0, 1.0e-15) << i << k;
        EXPECT_NEAR(tilted.P(F::kVel + i, F::kVel + i), known.P(F::kVel + i, F::kVel + i), 1.0e-12) << i;
    }
    EXPECT_NEAR(tilted.velNed()[2], kG, 1.0e-9);         // and the state falls as before
    expectCovarianceHealthy(tilted);
}

TEST(RawGnssEKF, TheTiltToVelocityIsWhatATiltDoesToTheState)
{
    // At any attitude and specific force, the covariance's tilt-to-velocity
    // block is what a tilt does to the state's own velocity over a step: the
    // propagation from q (x) [1, +-eps e_k] (the error state's own injection),
    // differenced. That pins F_va's frame and sign, -2 Tb2n [f x].
    using F = RawGnssEKF<double>;
    const double yaw = 30.0 * kPi / 180.0, pitch = 60.0 * kPi / 180.0, roll = 20.0 * kPi / 180.0;
    const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2), cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
    const double qyp[4] = {cy * cp, -sy * sp, cy * sp, sy * cp};
    const double qr[4] = {std::cos(roll / 2), std::sin(roll / 2), 0.0, 0.0};
    auto mul = [](const double a[4], const double b[4], double o[4]) {
        o[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
        o[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
        o[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
        o[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
    };
    double q[4];
    mul(qyp, qr, q);
    const double acc[3] = {4.0, -1.5, -11.0}, gyro[3] = {0.0, 0.0, 0.0}, v0[3] = {0.0, 0.0, 0.0};
    const double dt = 1.0e-3, s = 0.01, eps = 1.0e-6;
    RawGnssEKFParams p = quietParams();
    p.p0_att = p.p0_hdg = s;                             // the attitude's variance s^2 on every axis
    F f(p);
    f.init(kLla0, v0, q, 0.0);
    f.propagate(acc, gyro, dt);
    for (int k = 0; k < 3; ++k)
    {
        double vk[2][3];
        for (int sgn = 0; sgn < 2; ++sgn)
        {
            double d[4] = {1.0, 0.0, 0.0, 0.0}, qp[4];
            d[1 + k] = sgn == 0 ? eps : -eps;
            mul(q, d, qp);
            F g(p);
            g.init(kLla0, v0, qp, 0.0);
            g.propagate(acc, gyro, dt);
            for (int i = 0; i < 3; ++i)
                vk[sgn][i] = g.velNed()[i];
        }
        for (int i = 0; i < 3; ++i)
        {
            const double fd = (vk[0][i] - vk[1][i]) / (2.0 * eps * dt);      // F_va[i][k], from the state
            const double cov = f.P(F::kVel + i, F::kAtt + k) / (s * s * dt);  // and from the covariance
            EXPECT_NEAR(cov, fd, 1.0e-3) << "velocity " << i << ", attitude " << k;   // of up to 2 |f|, 24
        }
    }
}

// ---- the magnetometer as a heading (#1578's measurement, for a raw filter that starts itself)

namespace
{

// yaw then pitch (no roll), body -> NED, scalar first: Quat2DCM of it is NED -> body
void quatYawPitch(double yaw, double pitch, float q[4])
{
    const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2), cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
    q[0] = float(cy * cp);
    q[1] = float(-sy * sp);
    q[2] = float(cy * sp);
    q[3] = float(sy * cp);
}

void nedToBody(const float q[4], const double v[3], float out[3])
{
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double M[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)},
                            {2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)},
                            {2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)}};
    for (int i = 0; i < 3; ++i)
        out[i] = float(M[i][0] * v[0] + M[i][1] * v[1] + M[i][2] * v[2]);
}

// the angle between two attitudes, deg
double attitudeErrorDeg(const float a[4], const float b[4])
{
    const double dot = std::fabs(double(a[0]) * b[0] + double(a[1]) * b[1] + double(a[2]) * b[2] + double(a[3]) * b[3]);
    return 2.0 * std::acos(std::min(1.0, dot)) * 180.0 / kPi;
}

}  // namespace

TEST(RawGnssEKF, TheMagnetometerSetsTheHeadingLevelOrOnAVerticalRail)
{
    // the pad of rp5_0829: its field (TR_GeoMag), magnetic north 11.6 deg west
    const double b_ned[3] = {21.0, -4.3, 45.5};
    const float decl = float(std::atan2(b_ned[1], b_ned[0]));
    for (double pitch_deg : {0.0, 83.6, 90.0})
    {
        float q_true[4], q_wrong[4];
        quatYawPitch(44.7 * kPi / 180.0, pitch_deg * kPi / 180.0, q_true);
        quatYawPitch((44.7 + 30.0) * kPi / 180.0, pitch_deg * kPi / 180.0, q_wrong);   // 30 deg off
        RawGnssEKF<float> f(quietParams());
        const float v0[3] = {0, 0, 0};
        f.init(kLla0, v0, q_wrong, 0.0);
        const double g_ned[3] = {0.0, 0.0, -kG};    // the specific force at rest: up
        float acc[3], mag[3];
        nedToBody(q_true, g_ned, acc);
        nedToBody(q_true, b_ned, mag);
        const float gyro[3] = {0, 0, 0};
        int fused = 0;
        for (int k = 0; k < 100; ++k)                // 2 s at 50 Hz
        {
            f.propagate(acc, gyro, 0.02f);
            f.updateAccelLevel(acc);
            fused += f.updateMagHeading(acc, mag, true, decl, 0.0f) ? 1 : 0;
        }
        EXPECT_EQ(fused, 100) << pitch_deg;
        EXPECT_LT(attitudeErrorDeg(f.quat(), q_true), 1.0) << "pitch " << pitch_deg;
        expectCovarianceHealthy(f);
    }
}

TEST(RawGnssEKF, AFieldWithNoHorizontalPartSaysNothing)
{
    RawGnssEKF<float> f(quietParams());
    const double v0[3] = {0, 0, 0};
    initLevel(f, kLla0, v0);
    const float acc[3] = {0, 0, float(-kG)};
    const float down_only[3] = {0.5f, 0.0f, 48.0f};  // 0.5 uT across: at a magnetic pole
    EXPECT_FALSE(f.updateMagHeading(acc, down_only, true, 0.0f, -1.0f));
    EXPECT_FLOAT_EQ(f.quat()[0], 1.0f);
}

// ---- the attitude's 1-sigma about north, east and down (RAW_GNSS_ATT_MSG)

TEST(RawGnssEKF, TheAttitudeSigmaIsAboutNorthEastAndDown)
{
    // A known attitude (setQuaternion: 1e-6 on each half-angle) is 2 mrad of
    // angle about every axis, at any attitude.
    {
        float q[4];
        quatYawPitch(30.0 * kPi / 180.0, 90.0 * kPi / 180.0, q);
        RawGnssEKF<float> f(quietParams());
        const float v0[3] = {0, 0, 0};
        f.init(kLla0, v0, q, 0.0);
        f.setQuaternion(q);
        float s[3];
        f.attSigmaNed(s);
        for (int i = 0; i < 3; ++i)
            EXPECT_NEAR(s[i], 2.0e-3f, 1.0e-5f) << i;
    }
    // Levelling on gravity learns the tilt and never the heading: at any pitch,
    // up the rail included, north and east lose their sigma and down keeps it.
    // From the default start: its heading sigma is about the vertical at any
    // attitude (#1626 N10). (It was body z's, which tipped over shared down
    // with the tilt, and this took an isotropic start, p0_att = p0_hdg = 0.5.)
    for (double pitch_deg : {0.0, 45.0, 90.0})
    {
        float q[4];
        quatYawPitch(30.0 * kPi / 180.0, pitch_deg * kPi / 180.0, q);
        RawGnssEKF<float> f(quietParams());
        const float v0[3] = {0, 0, 0};
        f.init(kLla0, v0, q, 0.0);
        float s0[3];
        f.attSigmaNed(s0);
        const double g_ned[3] = {0.0, 0.0, -kG};    // the specific force at rest: up
        float acc[3];
        nedToBody(q, g_ned, acc);
        const float gyro[3] = {0, 0, 0};
        for (int k = 0; k < 100; ++k)                // 2 s at 50 Hz
        {
            f.propagate(acc, gyro, 0.02f);
            f.updateAccelLevel(acc);
        }
        float s[3];
        f.attSigmaNed(s);
        EXPECT_LT(s[0], 0.2f * s0[0]) << "north, pitch " << pitch_deg;
        EXPECT_LT(s[1], 0.2f * s0[1]) << "east, pitch " << pitch_deg;
        EXPECT_GT(s[2], 0.8f * s0[2]) << "down (the heading), pitch " << pitch_deg;
    }
}

// ---- the start's heading sigma about the vertical (#1626 N10)

TEST(RawGnssEKF, TheStartLeavesTheHeadingFreeAboutTheVertical)
{
    // init's attitude covariance: p0_hdg about NED down in the body frame and
    // p0_att about north and east, at any attitude -- up a nose-up rocket's
    // rail the heading's is about the nose, not across it -- and nothing shared
    // between the vertical and the tilt. (The state is the half-angle: a
    // rotation's 1-sigma is twice it, as attSigmaNed reports.)
    const RawGnssEKFParams p = quietParams();
    const double a2 = p.p0_att * p.p0_att, h2 = p.p0_hdg * p.p0_hdg;
    ASSERT_GT(p.p0_hdg, 1.4 * p.p0_att);
    using F = RawGnssEKF<double>;
    for (double pitch_deg : {0.0, 45.0, 83.6, 90.0})
    {
        float qf[4];
        quatYawPitch(30.0 * kPi / 180.0, pitch_deg * kPi / 180.0, qf);
        const double q[4] = {qf[0], qf[1], qf[2], qf[3]};
        F f(p);
        const double v0[3] = {0.0, 0.0, 0.0};
        f.init(kLla0, v0, q, 0.0);
        double s[3];
        f.attSigmaNed(s);
        EXPECT_NEAR(s[0], 2.0 * p.p0_att, 1.0e-9) << pitch_deg;
        EXPECT_NEAR(s[1], 2.0 * p.p0_att, 1.0e-9) << pitch_deg;
        EXPECT_NEAR(s[2], 2.0 * p.p0_hdg, 1.0e-9) << pitch_deg;
        // NED down in the body: an eigenvector of the block, with p0_hdg^2
        const double* qn = f.quat();
        const double w = qn[0], x = qn[1], y = qn[2], z = qn[3];
        const double e[3] = {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)};
        for (int a = 0; a < 3; ++a)
        {
            double pe = 0.0;
            for (int b = 0; b < 3; ++b)
                pe += f.P(F::kAtt + a, F::kAtt + b) * e[b];
            EXPECT_NEAR(pe, h2 * e[a], 1.0e-9) << "pitch " << pitch_deg << ", axis " << a;
        }
    }
    // nose up, heading north: the vertical is body -x, so the heading's
    // variance is on x, and z (east, a tilt) has the tilt's
    {
        float qf[4];
        quatYawPitch(0.0, 90.0 * kPi / 180.0, qf);
        const double q[4] = {qf[0], qf[1], qf[2], qf[3]};
        F f(p);
        const double v0[3] = {0.0, 0.0, 0.0};
        f.init(kLla0, v0, q, 0.0);
        EXPECT_NEAR(f.P(F::kAtt, F::kAtt), h2, 1.0e-6);
        EXPECT_NEAR(f.P(F::kAtt + 1, F::kAtt + 1), a2, 1.0e-12);
        EXPECT_NEAR(f.P(F::kAtt + 2, F::kAtt + 2), a2, 1.0e-6);
    }
    // level (q = 1): the diagonal it always was
    {
        F f(p);
        const double v0[3] = {0.0, 0.0, 0.0}, q[4] = {1.0, 0.0, 0.0, 0.0};
        f.init(kLla0, v0, q, 0.0);
        for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b)
                EXPECT_EQ(f.P(F::kAtt + a, F::kAtt + b), a == b ? (a == 2 ? h2 : a2) : 0.0) << a << b;
    }
}

TEST(RawGnssEKF, UpTheRailTheLevelledStartKeepsItsHeadingFreeInFloat)
{
    // The navigation filter's pad (RawGnssShadow::start): started from the
    // accelerometer's tilt on rp5_0829's rail, and levelled 3 minutes at
    // 100 Hz with no magnetometer. North and east are learned; the heading is
    // not, and keeps p0_hdg's 57 deg (more, as the vertical gyro bias walks)
    // -- in float, as the flight computer runs it, within 1% of double. With
    // p0_hdg at pi, float lost it after 60 s here: the attitude block holding
    // pi^2 about a tilted axis beside what the levelling pins (the tilt with
    // the accelerometer bias, to 4e-6) is past float's precision; it went
    // indefinite, and its rows restarted, the heading at 0.2 deg. (With the
    // levelling's heading row left in, a seed degrees off the tilt gave some
    // of the heading's variance to the levelling as the linearization moved,
    // 3 deg off: 41 deg after 10 s. Heading-free, the default, it keeps it:
    // test_raw_gnss_shadow.cpp, WithNoMagnetometerThePadLevellingKeepsTheHeadingUnknown.)
    float q[4];
    quatYawPitch(44.7 * kPi / 180.0, 83.6 * kPi / 180.0, q);
    const double qd[4] = {q[0], q[1], q[2], q[3]};
    RawGnssEKF<float> f(quietParams());
    RawGnssEKF<double> d(quietParams());
    const float v0[3] = {0, 0, 0};
    const double v0d[3] = {0, 0, 0};
    f.init(kLla0, v0, q, 0.0);
    d.init(kLla0, v0d, qd, 0.0);
    float s0[3];
    f.attSigmaNed(s0);
    const double g_ned[3] = {0.0, 0.0, -kG};
    float acc[3];
    nedToBody(q, g_ned, acc);
    const double accd[3] = {acc[0], acc[1], acc[2]};
    const float gyro[3] = {0, 0, 0};
    const double gyrod[3] = {0, 0, 0};
    double worst = 0.0;
    for (int k = 1; k <= 18000; ++k)
    {
        f.propagate(acc, gyro, 0.01f);
        f.updateAccelLevel(acc);
        d.propagate(accd, gyrod, 0.01);
        d.updateAccelLevel(accd);
        if (k % 100 == 0)
        {
            float s[3];
            double sd[3];
            f.attSigmaNed(s);
            d.attSigmaNed(sd);
            for (int i = 0; i < 3; ++i)
                worst = std::max(worst, std::fabs(double(s[i]) / sd[i] - 1.0));
            ASSERT_GT(s[2], 0.95f * s0[2]) << "t " << k * 0.01 << " s";
        }
    }
    float s[3];
    f.attSigmaNed(s);
    EXPECT_NEAR(s0[2], 2.0f * float(quietParams().p0_hdg), 1.0e-5f);
    EXPECT_LT(s[0], 0.05f * s0[0]);
    EXPECT_LT(s[1], 0.05f * s0[1]);
    EXPECT_LT(worst, 0.01);
    expectCovarianceHealthy(f);
}

// ---- learning the heading in flight (the heading fit's hand-off, RawGnssShadow)

namespace
{

// The rotation about NED down that takes attitude b to attitude a (a = Rz b
// when they differ only in heading), deg, and the tilt left over, deg.
template <typename T>
void headingTilt(const T a[4], const T b[4], double& hdg_deg, double& tilt_deg)
{
    const double a0 = a[0], a1 = a[1], a2 = a[2], a3 = a[3];
    const double b0 = b[0], b1 = -b[1], b2 = -b[2], b3 = -b[3];   // conj(b)
    const double r0 = a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3;
    const double r3 = a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0;
    const double n = std::sqrt(r0 * r0 + r3 * r3);
    hdg_deg = 2.0 * std::atan2(r3, r0) * 180.0 / kPi;
    hdg_deg = std::fmod(hdg_deg + 540.0, 360.0) - 180.0;
    tilt_deg = 2.0 * std::acos(std::min(1.0, n)) * 180.0 / kPi;    // the swing's angle
}

// A level body from rest, accelerating each second at a[s] (NED, m/s^2):
// the filter on its IMU and, each second, the sky measured where the body
// truly is. A heading error is told from an accelerometer bias only once the
// push turns.
template <typename T>
void flyLevel(RawGnssEKF<T>& f, const std::vector<std::array<double, 3>>& a, Clock& clk)
{
    const auto sky = makeSky(kLla0);
    double r0[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r0);
    double p_ned[3] = {}, v_ned[3] = {};
    for (const auto& as : a)
    {
        imuSecond(f, as.data());
        clk.tick(1.0);
        double dp[3], dv[3], r[3], v[3];
        for (int k = 0; k < 3; ++k)
        {
            p_ned[k] += v_ned[k] + 0.5 * as[k];
            v_ned[k] += as[k];
        }
        nedToEcef(kLla0[0], kLla0[1], p_ned, dp);
        nedToEcef(kLla0[0], kLla0[1], v_ned, dv);
        for (int k = 0; k < 3; ++k)
        {
            r[k] = r0[k] + dp[k];
            v[k] = dv[k];
        }
        const auto m = measure(sky, r, v, clk);
        f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
    }
}

}  // namespace

TEST(RawGnssEKF, TheVerticalGateLearnsTheHeadingAndLeavesTheTilt)
{
    // A level body pushed north-east, its filter 20 deg off in heading and
    // handed that heading with a 30 deg sigma: GNSS turns the heading in and,
    // through the vertical gate, nothing else of the attitude -- the tilt the
    // pad levelled stays exactly, and the gyro bias moves only along the vertical.
    // The pad levels for 6 s first, as flyBoost's (test_raw_gnss_shadow.cpp):
    // that learns the gyro bias across the vertical (1.7e-3 rad/s left of the
    // start's 1.7e-2), which GNSS through the gate cannot. Without it the
    // tilt's sigma grows to 11 deg in the 12 s, and with a tilt's velocity
    // modelled (#1626 E1) the heading is learned only to 2.3 deg (its own
    // sigma 12).
    for (bool gate : {true, false})
    {
        RawGnssEKFParams p = quietParams();
        p.att_gate_vertical = gate;
        RawGnssEKF<double> f(p);
        float qf[4];
        quatYawPitch(20.0 * kPi / 180.0, 0.0, qf);
        const double q[4] = {qf[0], qf[1], qf[2], qf[3]};
        const double v0[3] = {0.0, 0.0, 0.0};
        f.init(kLla0, v0, q, 0.0);
        f.setQuaternion(q);
        const double still[3] = {0.0, 0.0, -kG}, no_rate[3] = {0.0, 0.0, 0.0};
        for (int k = 0; k < 300; ++k)                       // 6 s at 50 Hz
        {
            f.propagate(still, no_rate, 0.02);
            f.updateAccelLevel(still);
        }
        f.setHeadingSigma(30.0 * kPi / 180.0);
        Clock clk;
        std::vector<std::array<double, 3>> a(12, std::array<double, 3>{2.0, 0.0, 0.0});
        for (int s = 4; s < 8; ++s)
            a[s] = {0.0, 2.0, 0.0};
        for (int s = 8; s < 12; ++s)
            a[s] = {-2.0, 1.0, 0.0};
        flyLevel(f, a, clk);
        // in double: a float copy is a unit quaternion to 6e-8 only, which
        // reads as up to 0.03 deg of tilt
        const double level[4] = {1.0, 0.0, 0.0, 0.0};
        double hdg, tilt;
        headingTilt(f.quat(), level, hdg, tilt);
        EXPECT_LT(std::fabs(hdg), 1.0) << "gate " << gate;
        if (gate)
        {
            EXPECT_LT(tilt, 1.0e-4);
            // a level body's vertical is its z: the gyro bias moved along it alone
            EXPECT_LT(std::fabs(f.gyroBias()[0]), 1.0e-9);
            EXPECT_LT(std::fabs(f.gyroBias()[1]), 1.0e-9);
        }
        expectCovarianceHealthy(f);
    }
}

TEST(RawGnssEKF, AHeadingSigmaFreesTheHeadingAndKeepsTheTilt)
{
    // Up a rail or level: after setQuaternion (the pad: a degree's tenth on
    // every axis) a heading sigma frees the rotation about the vertical alone,
    // and drops what it shared with every other state.
    for (double pitch_deg : {0.0, 60.0, 85.0, 90.0})
    {
        Clock clk;
        RawGnssEKF<double> f = converged<double>(5, clk);   // correlated states
        float qf[4];
        quatYawPitch(30.0 * kPi / 180.0, pitch_deg * kPi / 180.0, qf);
        const double q[4] = {qf[0], qf[1], qf[2], qf[3]};
        f.setQuaternion(q);
        imuSecond(f);                                       // the attitude correlates again
        double s0[3];
        f.attSigmaNed(s0);
        f.setHeadingSigma(30.0 * kPi / 180.0);
        double s[3];
        f.attSigmaNed(s);
        EXPECT_NEAR(s[0], s0[0], 1.0e-9 * s0[0]) << pitch_deg;   // the tilt as it was
        EXPECT_NEAR(s[1], s0[1], 1.0e-9 * s0[1]) << pitch_deg;
        EXPECT_NEAR(s[2], 30.0 * kPi / 180.0, 1.0e-6) << pitch_deg;
        // the vertical's part of the attitude shares nothing with the rest
        double M[3][3];
        const double* qn = f.quat();
        const double w = qn[0], x = qn[1], y = qn[2], z = qn[3];
        M[0][2] = 2 * (x * z - w * y);
        M[1][2] = 2 * (y * z + w * x);
        M[2][2] = 1 - 2 * (x * x + y * y);
        for (int j = 0; j < RawGnssEKF<double>::N; ++j)
        {
            if (j >= RawGnssEKF<double>::kAtt && j < RawGnssEKF<double>::kAtt + 3)
                continue;
            double c = 0.0;
            for (int a = 0; a < 3; ++a)
                c += M[a][2] * f.P(RawGnssEKF<double>::kAtt + a, j);
            EXPECT_NEAR(c, 0.0, 1.0e-12 * (1.0 + std::sqrt(f.P(j, j)))) << "state " << j << ", pitch " << pitch_deg;
        }
        expectCovarianceHealthy(f);
    }
}

TEST(RawGnssEKF, ATiltFloorRaisesTheTiltAndKeepsTheVertical)
{
    // setTiltSigmaFloor: the tilt's 1-sigma about north and about east at
    // least the floor -- each one's deficit added along it -- the attitude's
    // part about the vertical, the north-east covariance and every other
    // state's covariance as they were; a tilt already past the floor is left
    // as it is. After GNSS and a second's drift the tilt is under a degree,
    // and tipped over its north and east differ (0.74 and 0.56 deg at 60 deg
    // of pitch), so a floor between them raises the one and leaves the other.
    using F = RawGnssEKF<double>;
    constexpr int N = F::N;
    // the variances about north and east (half-angle^2), their covariance, and the vertical's row
    auto block = [](const F& f, double& nn, double& ee, double& ne, double vrow[N]) {
        const double* qn = f.quat();
        const double w = qn[0], x = qn[1], y = qn[2], z = qn[3];
        const double u[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},   // north,
                                {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},   // east,
                                {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};  // down, in the body
        double B[2][2];
        for (int i = 0; i < 2; ++i)
            for (int j = 0; j < 2; ++j)
            {
                B[i][j] = 0.0;
                for (int a = 0; a < 3; ++a)
                    for (int b = 0; b < 3; ++b)
                        B[i][j] += u[i][a] * f.P(F::kAtt + a, F::kAtt + b) * u[j][b];
            }
        nn = B[0][0];
        ee = B[1][1];
        ne = B[0][1];
        for (int j = 0; j < N; ++j)
        {
            vrow[j] = 0.0;
            for (int a = 0; a < 3; ++a)
                vrow[j] += u[2][a] * f.P(F::kAtt + a, j);
        }
    };
    auto outsideKept = [](const F& f, const F& f0) {
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < N; ++j)
                if (!(i >= F::kAtt && i < F::kAtt + 3 && j >= F::kAtt && j < F::kAtt + 3))
                    EXPECT_EQ(f.P(i, j), f0.P(i, j)) << i << ", " << j;
    };
    for (double pitch_deg : {0.0, 60.0, 83.6, 90.0})
    {
        SCOPED_TRACE(pitch_deg);
        Clock clk;
        F f0 = converged<double>(5, clk);
        float qf[4];
        quatYawPitch(30.0 * kPi / 180.0, pitch_deg * kPi / 180.0, qf);
        const double q[4] = {qf[0], qf[1], qf[2], qf[3]};
        f0.setQuaternion(q);
        imuSecond(f0);
        f0.setHeadingSigma(30.0 * kPi / 180.0);
        double nn0, ee0, ne0, v0[N], s0[3];
        block(f0, nn0, ee0, ne0, v0);
        f0.attSigmaNed(s0);
        ASSERT_LT(std::max(s0[0], s0[1]), 1.0 * kPi / 180.0);
        // under the tilt: nothing moves
        {
            F f = f0;
            f.setTiltSigmaFloor(0.01 * kPi / 180.0);
            for (int i = 0; i < N; ++i)
                for (int j = 0; j < N; ++j)
                    EXPECT_EQ(f.P(i, j), f0.P(i, j)) << i << ", " << j;
        }
        // between north's and east's (tipped over): the smaller raised, the larger kept
        if (std::max(nn0, ee0) > 1.5 * std::min(nn0, ee0))
        {
            F f = f0;
            const double fl2 = std::sqrt(nn0 * ee0);                      // a variance between them
            f.setTiltSigmaFloor(2.0 * std::sqrt(fl2));                    // as a rotation's 1-sigma
            double nn, ee, ne, v[N];
            block(f, nn, ee, ne, v);
            EXPECT_NEAR(nn, std::max(nn0, fl2), 1.0e-15);
            EXPECT_NEAR(ee, std::max(ee0, fl2), 1.0e-15);
            EXPECT_NEAR(ne, ne0, 1.0e-15);
            for (int j = 0; j < N; ++j)
                EXPECT_NEAR(v[j], v0[j], 1.0e-15) << "the vertical's row, state " << j;
            outsideKept(f, f0);
            expectCovarianceHealthy(f);
        }
        // past both: north and east at the floor, their covariance kept
        {
            F f = f0;
            const double floor_rad = 3.0 * kPi / 180.0;
            f.setTiltSigmaFloor(floor_rad);
            double nn, ee, ne, v[N], s[3];
            block(f, nn, ee, ne, v);
            EXPECT_NEAR(nn, 0.25 * floor_rad * floor_rad, 1.0e-15);
            EXPECT_NEAR(ee, 0.25 * floor_rad * floor_rad, 1.0e-15);
            EXPECT_NEAR(ne, ne0, 1.0e-15);
            f.attSigmaNed(s);
            EXPECT_NEAR(s[0], floor_rad, 1.0e-9);
            EXPECT_NEAR(s[1], floor_rad, 1.0e-9);
            EXPECT_NEAR(s[2], s0[2], 1.0e-12);
            for (int j = 0; j < N; ++j)
                EXPECT_NEAR(v[j], v0[j], 1.0e-15) << "the vertical's row, state " << j;
            outsideKept(f, f0);
            expectCovarianceHealthy(f);
        }
    }
    // not a floor: nothing
    {
        Clock clk;
        F f0 = converged<double>(5, clk);
        for (double bad : {0.0, -3.0 * kPi / 180.0})
        {
            F f = f0;
            f.setTiltSigmaFloor(bad);
            for (int i = 0; i < N; ++i)
                for (int j = 0; j < N; ++j)
                    EXPECT_EQ(f.P(i, j), f0.P(i, j)) << bad << ": " << i << ", " << j;
        }
    }
}

TEST(RawGnssEKF, TurningTheHeadingKeepsTheTilt)
{
    // yaw then pitch, body -> NED (quatYawPitch, in double)
    auto yawPitch = [](double yaw, double pitch, double q[4]) {
        const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2), cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
        q[0] = cy * cp;
        q[1] = -sy * sp;
        q[2] = cy * sp;
        q[3] = sy * cp;
    };
    double q0[4], want[4];
    yawPitch(10.0 * kPi / 180.0, 80.0 * kPi / 180.0, q0);
    yawPitch(35.0 * kPi / 180.0, 80.0 * kPi / 180.0, want);
    RawGnssEKF<double> f(quietParams());
    const double v0[3] = {0, 0, 0};
    f.init(kLla0, v0, q0, 0.0);
    f.turnHeading(25.0 * kPi / 180.0);
    const double sgn = f.quat()[0] * want[0] >= 0.0 ? 1.0 : -1.0;
    for (int i = 0; i < 4; ++i)
        EXPECT_NEAR(sgn * f.quat()[i], want[i], 1.0e-12) << i;
}

TEST(RawGnssEKF, AHandOffPutsTheBiasesBackAndLetsTheVelocityGo)
{
    Clock clk;
    RawGnssEKF<double> f = converged<double>(8, clk);
    const double ab[3] = {0.02, -0.03, 0.05}, wb[3] = {1e-4, -2e-4, 3e-4};
    double Pb[6][6] = {};
    for (int i = 0; i < 6; ++i)
        Pb[i][i] = (i < 3 ? 0.01 : 1e-6) * (1 + i);
    Pb[0][1] = Pb[1][0] = 1e-3;
    const double v_before[3] = {f.velNed()[0], f.velNed()[1], f.velNed()[2]};
    f.setBiases(ab, wb, Pb);
    f.releaseVelocity(3.0);
    double got[6][6];
    f.biasCovariance(got);
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_EQ(f.accelBias()[i], ab[i]);
        EXPECT_EQ(f.gyroBias()[i], wb[i]);
        EXPECT_EQ(f.velNed()[i], v_before[i]);
        EXPECT_GE(f.P(RawGnssEKF<double>::kVel + i, RawGnssEKF<double>::kVel + i), 9.0);
    }
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j)
            EXPECT_EQ(got[i][j], Pb[i][j]);
    for (int j = 0; j < RawGnssEKF<double>::N; ++j)
    {
        const bool bias = j >= RawGnssEKF<double>::kAccBias && j < RawGnssEKF<double>::kAccBias + 6;
        const bool vel = j >= RawGnssEKF<double>::kVel && j < RawGnssEKF<double>::kVel + 3;
        for (int i = 0; i < 3; ++i)
        {
            if (!bias)
                EXPECT_EQ(f.P(RawGnssEKF<double>::kAccBias + i, j), 0.0) << j;
            if (!vel)
                EXPECT_EQ(f.P(RawGnssEKF<double>::kVel + i, j), 0.0) << j;
        }
    }
    expectCovarianceHealthy(f);
}

TEST(RawGnssEKF, AHandOffUnderTheLatchLetsTheHorizontalGo)
{
    // RawGnssShadow's hand-off under the change check's latch: north's and
    // east's velocity and position let go -- each to at least its sigma, its
    // cross-covariances dropped, its value kept -- and the vertical's left as
    // the filter has it, for the latch to judge as before. A sigma under the
    // filter's own leaves that variance as it was.
    using E = RawGnssEKF<double>;
    Clock clk;
    const E f0 = converged<double>(8, clk);
    E f = f0;
    f.releaseHorizontal(25.0, 60.0);
    for (int a = 0; a < 2; ++a)
    {
        EXPECT_DOUBLE_EQ(f.P(E::kVel + a, E::kVel + a), 625.0);
        EXPECT_DOUBLE_EQ(f.P(E::kPos + a, E::kPos + a), 3600.0);
    }
    EXPECT_EQ(f.P(E::kVel + 2, E::kVel + 2), f0.P(E::kVel + 2, E::kVel + 2));
    EXPECT_EQ(f.P(E::kPos + 2, E::kPos + 2), f0.P(E::kPos + 2, E::kPos + 2));
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_EQ(f.velNed()[i], f0.velNed()[i]);
        EXPECT_EQ(f.lla()[i], f0.lla()[i]);
    }
    const int ne[4] = {E::kPos, E::kPos + 1, E::kVel, E::kVel + 1};
    for (int i : ne)
        for (int j = 0; j < E::N; ++j)
            if (j != i)
                EXPECT_EQ(f.P(i, j), 0.0) << i << " " << j;
    // the vertical's own cross-covariances, but for north and east, kept
    for (int j = 0; j < E::N; ++j)
    {
        const bool horiz = j == ne[0] || j == ne[1] || j == ne[2] || j == ne[3];
        if (!horiz)
            EXPECT_EQ(f.P(E::kVel + 2, j), f0.P(E::kVel + 2, j)) << j;
    }
    expectCovarianceHealthy(f);

    // sigmas under the filter's own: the variances as they were
    E p = f0;
    p.releaseHorizontal(1e-4, 1e-3);
    for (int i : ne)
        EXPECT_EQ(p.P(i, i), f0.P(i, i)) << i;
    expectCovarianceHealthy(p);
}

TEST(RawGnssEKF, ClearingTheRefusalsForgetsThem)
{
    // Refused twice, forgotten, then refused anew: the third refusal in a row
    // since the clear lets it in, not the third overall.
    Clock clk;
    RawGnssEKF<double> f = converged<double>(10, clk);
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};
    for (int e = 0; e < 6; ++e)
    {
        if (e == 2)
            f.clearRejects();
        imuSecond(f);
        clk.tick(1.0);
        auto m = measure(sky, r, v, clk);
        m[3].pr += 200.0;
        const RawGnssStats st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        EXPECT_EQ(st.rejected_pr, e < 5 ? 1 : 0) << "epoch " << e;
    }
}

TEST(RawGnssEKF, AStillReceiversRangeRateIsTheSkysDoppler)
{
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};
    Clock clk;
    clk.drift = 0.0;
    const auto m = measure(sky, r, v, clk);
    for (const RawMeas& mi : m)
    {
        double u[3];
        const double rate = stillRangeRate(mi, r, u);
        EXPECT_NEAR(rate, mi.rr, 1.0e-9);
        EXPECT_NEAR(u[0] * u[0] + u[1] * u[1] + u[2] * u[2], 1.0, 1.0e-12);
        // toward the satellite
        EXPECT_GT(u[0] * (mi.sat_pos[0] - r[0]) + u[1] * (mi.sat_pos[1] - r[1]) + u[2] * (mi.sat_pos[2] - r[2]), 0.0);
    }
}

// ---- gravity carries no heading (level_heading_free)

namespace
{

// P's Cholesky factor exists: positive definite.
template <typename T>
bool positiveDefinite(const RawGnssEKF<T>& f)
{
    constexpr int N = RawGnssEKF<T>::N;
    double L[N][N] = {};
    for (int i = 0; i < N; ++i)
        for (int j = 0; j <= i; ++j)
        {
            double s = static_cast<double>(f.P(i, j));
            for (int k = 0; k < j; ++k)
                s -= L[i][k] * L[j][k];
            if (i == j)
            {
                if (!(s > 0.0))
                    return false;
                L[i][i] = std::sqrt(s);
            }
            else
            {
                L[i][j] = s / L[j][j];
            }
        }
    return true;
}

// The heading's correlation (the attitude error about NED down) with the tilt
// about north and with the accelerometer bias (its largest), from P: the
// attitude rows taken into NED by the attitude.
template <typename T>
void headingCorrelations(const RawGnssEKF<T>& f, double& c_tilt_n, double& c_bias)
{
    using F = RawGnssEKF<T>;
    const T* q = f.quat();
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    // NED -> body: its columns are north, east and down in the body
    const double M[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)},
                            {2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)},
                            {2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)}};
    auto cov = [&](int i, int j) {
        double s = 0.0;
        for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b)
                s += M[a][i] * static_cast<double>(f.P(F::kAtt + a, F::kAtt + b)) * M[b][j];
        return s;
    };
    const double hh = cov(2, 2);
    c_tilt_n = cov(2, 0) / std::sqrt(hh * cov(0, 0));
    c_bias = 0.0;
    for (int k = 0; k < 3; ++k)
    {
        double s = 0.0;
        for (int a = 0; a < 3; ++a)
            s += M[a][2] * static_cast<double>(f.P(F::kAtt + a, F::kAccBias + k));
        const double c = s / std::sqrt(hh * static_cast<double>(f.P(F::kAccBias + k, F::kAccBias + k)));
        if (std::fabs(c) > std::fabs(c_bias))
            c_bias = c;
    }
}

// The angle between the filter's down in the body and the one a still
// accelerometer reading acc gives, deg.
template <typename T>
double tiltOffDeg(const RawGnssEKF<T>& f, const T acc[3])
{
    const T* q = f.quat();
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double d[3] = {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)};
    const double an = std::sqrt(double(acc[0]) * acc[0] + double(acc[1]) * acc[1] + double(acc[2]) * acc[2]);
    const double c = -(d[0] * acc[0] + d[1] * acc[1] + d[2] * acc[2]) / an;
    return std::acos(std::min(1.0, std::max(-1.0, c))) * 180.0 / kPi;
}

// Act's launch, then GNSS while the body is pushed north (RawGnssShadow
// opens the heading at the launch edge): a heading error and a tilt about
// north both put the east velocity off, and the accelerometer bias with
// them, so the Dopplers tie the heading to the tilt and the bias.
template <typename T>
RawGnssEKF<T> actPushed(bool heading_free)
{
    RawGnssEKFParams p = quietParams();
    p.level_heading_free = heading_free;
    RawGnssEKF<T> f(p);
    float qf[4];
    quatYawPitch(20.0 * kPi / 180.0, 0.0, qf);           // 20 deg off a level truth (body = NED)
    const T q0[4] = {T(qf[0]), T(qf[1]), T(qf[2]), T(qf[3])};
    const T v0[3] = {T(0), T(0), T(0)};
    f.init(kLla0, v0, q0, 0.0);
    f.setQuaternion(q0);
    const T still[3] = {T(0), T(0), T(-kG)}, no_rate[3] = {T(0), T(0), T(0)};
    for (int k = 0; k < 300; ++k)                        // the pad: 6 s at 50 Hz
    {
        f.propagate(still, no_rate, T(0.02));
        f.updateAccelLevel(still);
    }
    f.setHeadingSigma(T(30.0 * kPi / 180.0));            // the launch edge: act's prior
    f.setTiltSigmaFloor(T(1.0 * kPi / 180.0));           //   and a tilt floor
    Clock clk;
    const std::vector<std::array<double, 3>> push(4, std::array<double, 3>{3.0, 0.0, 0.0});
    flyLevel(f, push, clk);
    return f;
}

// The heading's part of the state about the body-frame vertical e (unit):
// the attitude's variance about it, the gyro bias's along it and their
// covariance (state units), and the gyro bias along it.
template <typename T>
void verticalBlock(const RawGnssEKF<T>& f, const double e[3], double out[4])
{
    using F = RawGnssEKF<T>;
    out[0] = out[1] = out[2] = out[3] = 0.0;
    for (int a = 0; a < 3; ++a)
    {
        out[3] += e[a] * static_cast<double>(f.gyroBias()[a]);
        for (int b = 0; b < 3; ++b)
        {
            out[0] += e[a] * static_cast<double>(f.P(F::kAtt + a, F::kAtt + b)) * e[b];
            out[1] += e[a] * static_cast<double>(f.P(F::kGyroBias + a, F::kGyroBias + b)) * e[b];
            out[2] += e[a] * static_cast<double>(f.P(F::kAtt + a, F::kGyroBias + b)) * e[b];
        }
    }
}

// NED down in the body frame at attitude q
template <typename T>
void downInBody(const T q[4], double e[3])
{
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    e[0] = 2 * (x * z - w * y);
    e[1] = 2 * (y * z + w * x);
    e[2] = 1 - 2 * (x * x + y * y);
}

}  // namespace

TEST(RawGnssEKF, LevellingLeavesACorrelatedHeadingAloneAndStillLevels)
{
    // After act's launch and 4 s of GNSS in a push (actPushed) the body hangs
    // still, rolled 2 deg off the filter's tilt, and is levelled 50 times.
    // Each update leaves the heading where it was, and the heading's part of
    // the state -- its variance about the update's vertical, the gyro bias
    // along it, their variance and covariance -- to double's last bits; the
    // tilt comes back to the accelerometer's, and P stays symmetric and
    // positive definite. (Measured about the vertical after the update, the
    // heading's 1-sigma moves at the second order only: the tilt corrected
    // turns the body-frame vertical it is taken about.) The same levelling
    // with its heading rows left in turns the heading through those ties, as
    // under the rig's chute (f3c with every epoch from T+0.5 s cut: -8.8 deg,
    // its 1-sigma 31.4 -> 13.5).
    double turned[2] = {}, sig_drop[2] = {};
    for (bool free : {true, false})
    {
        SCOPED_TRACE(free ? "heading-free" : "the heading rows left in");
        RawGnssEKF<double> f = actPushed<double>(free);
        double c_tilt, c_bias;
        headingCorrelations(f, c_tilt, c_bias);
        EXPECT_GT(std::max(std::fabs(c_tilt), std::fabs(c_bias)), 0.3) << c_tilt << " " << c_bias;
        double s0[3];
        f.attSigmaNed(s0);
        EXPECT_GT(s0[2], 2.0 * kPi / 180.0);              // GNSS has not pinned it in 4 s
        // the body rolled 2 deg about its nose from where the filter has it
        const double* q = f.quat();
        const float qf[4] = {float(q[0]), float(q[1]), float(q[2]), float(q[3])};
        float down_b[3];
        const double down_ned[3] = {0.0, 0.0, 1.0};
        nedToBody(qf, down_ned, down_b);
        const double r = 2.0 * kPi / 180.0;
        const double acc[3] = {-kG * down_b[0], -kG * (std::cos(r) * down_b[1] - std::sin(r) * down_b[2]),
                               -kG * (std::sin(r) * down_b[1] + std::cos(r) * down_b[2])};
        EXPECT_NEAR(tiltOffDeg(f, acc), 2.0, 0.01);
        const double q_start[4] = {q[0], q[1], q[2], q[3]};
        for (int k = 0; k < 50; ++k)
        {
            const double qb[4] = {f.quat()[0], f.quat()[1], f.quat()[2], f.quat()[3]};
            double e[3], vb[4], sb[3];
            downInBody(qb, e);
            verticalBlock(f, e, vb);
            f.attSigmaNed(sb);
            f.updateAccelLevel(acc);
            double hdg, tilt, va[4], sa[3];
            headingTilt(f.quat(), qb, hdg, tilt);
            verticalBlock(f, e, va);
            f.attSigmaNed(sa);
            if (free)
            {
                ASSERT_LT(std::fabs(hdg), 1.0e-9) << "update " << k;
                ASSERT_NEAR(va[0], vb[0], 1.0e-12 * vb[0]) << "update " << k;
                ASSERT_NEAR(va[1], vb[1], 1.0e-12 * vb[1]) << "update " << k;
                ASSERT_NEAR(va[2], vb[2], 1.0e-12 * std::sqrt(vb[0] * vb[1])) << "update " << k;
                ASSERT_NEAR(va[3], vb[3], 1.0e-15) << "update " << k;
                ASSERT_NEAR(sa[2], sb[2], 1.0e-4 * sb[2]) << "update " << k;
            }
        }
        double hdg, tilt, s[3];
        headingTilt(f.quat(), q_start, hdg, tilt);
        f.attSigmaNed(s);
        turned[free ? 0 : 1] = hdg;
        sig_drop[free ? 0 : 1] = (s0[2] - s[2]) * 180.0 / kPi;
        EXPECT_LT(tiltOffDeg(f, acc), 0.2);              // levelled either way
        expectCovarianceHealthy(f);
        EXPECT_TRUE(positiveDefinite(f));
    }
    // (each update about a horizontal axis; their composition, the axes a hair
    // apart, twists by their product: the second order's thousandth of a degree)
    EXPECT_LT(std::fabs(turned[0]), 1.0e-3);
    EXPECT_LT(std::fabs(sig_drop[0]), 0.01);
    EXPECT_GT(std::fabs(turned[1]), 3.0);                // the ties turned it (5.2 deg)
    EXPECT_GT(sig_drop[1], 1.0);                         //   and shrank its sigma (1.3 deg)
}

TEST(RawGnssEKF, LevellingLeavesTheHeadingAloneInFloat)
{
    // The flight computer's float: each update's turn a float's rounding at
    // most and P positive definite throughout; then 5 s at 100 Hz, stepping
    // between updates, against a twin that only steps: the levelled filter's
    // heading has turned as the twin's and its 1-sigma grown as the twin's --
    // the levelling took nothing from the gyro bias along the vertical.
    RawGnssEKF<float> f = actPushed<float>(true);
    const float* q = f.quat();
    float down_b[3];
    const double down_ned[3] = {0.0, 0.0, 1.0};
    nedToBody(q, down_ned, down_b);
    const double r = 2.0 * kPi / 180.0;
    const float acc[3] = {float(-kG * down_b[0]), float(-kG * (std::cos(r) * down_b[1] - std::sin(r) * down_b[2])),
                          float(-kG * (std::sin(r) * down_b[1] + std::cos(r) * down_b[2]))};
    for (int k = 0; k < 50; ++k)
    {
        const float qb[4] = {f.quat()[0], f.quat()[1], f.quat()[2], f.quat()[3]};
        float sb[3], s[3];
        f.attSigmaNed(sb);
        f.updateAccelLevel(acc);
        f.attSigmaNed(s);
        double hdg, tilt;
        headingTilt(f.quat(), qb, hdg, tilt);
        ASSERT_LT(std::fabs(hdg), 1.0e-3) << "update " << k;
        ASSERT_NEAR(s[2], sb[2], 1.0e-4f * sb[2]) << "update " << k;
        ASSERT_TRUE(positiveDefinite(f)) << "update " << k;
    }
    EXPECT_LT(tiltOffDeg(f, acc), 0.2);
    RawGnssEKF<float> twin = f;
    const float gyro[3] = {0, 0, 0};
    for (int k = 0; k < 500; ++k)
    {
        f.propagate(acc, gyro, 0.01f);
        f.updateAccelLevel(acc);
        twin.propagate(acc, gyro, 0.01f);
        ASSERT_TRUE(positiveDefinite(f)) << "step " << k;
    }
    double hdg, tilt;
    headingTilt(f.quat(), twin.quat(), hdg, tilt);
    EXPECT_LT(std::fabs(hdg), 0.01) << "levelling's turn over 5 s, beside the stepping's own";
    float s[3], st[3];
    f.attSigmaNed(s);
    twin.attSigmaNed(st);
    EXPECT_NEAR(s[2], st[2], 1.0e-3f * st[2]);
    expectCovarianceHealthy(f);
}

// ---- the boost screen's gate (screenRangeRates)

TEST(RawGnssEKF, TheScreenGatesEachDopplerAsItsUpdateWouldFirstAndChangesNothing)
{
    // A converged filter and an epoch of Dopplers alone, eight of them off by
    // amounts around the gate (and the rest true): each one screened on its
    // own is refused exactly when updateGnssRawPart, given it as the epoch's
    // first update, refuses it -- the same innovation, variance and
    // chi-square; and the whole epoch screened counts them so, leaving the
    // state and P as they were. A satellite refused reject_persist epochs
    // running passes, as the update lets it in.
    Clock clk;
    RawGnssEKF<double> f = converged<double>(10, clk);
    const auto sky = makeSky(kLla0);
    double r[3];
    geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
    const double v[3] = {0.0, 0.0, 0.0};
    imuSecond(f);
    clk.tick(1.0);
    auto m = measure(sky, r, v, clk);
    // m/s: the gate (chi-square 10.83) is about 1.02 m/s here -- the clock
    // drift's second of walk (0.036 m^2/s^3) beside the Doppler's 0.05 --
    // so a few fall within a few percent of it either side
    const double offs[10] = {0.0, 0.5, 0.95, 1.0, 1.05, 1.1, 1.5, -1.05, -3.0, 0.0};
    for (size_t i = 0; i < m.size(); ++i)
    {
        m[i].has_pr = false;
        m[i].rr += offs[i];
    }
    const int n = static_cast<int>(m.size());
    RawGnssStats st0;
    ASSERT_TRUE(f.beginGnssRaw(m.data(), n, 0.0, st0));
    int refused_one_by_one = 0;
    for (int i = 0; i < n; ++i)
    {
        RawGnssEKF<double> a = f;
        RawGnssStats sc, su;
        a.screenRangeRates(&m[i], 1, 0.0, sc);
        a.updateGnssRawPart(m.data(), i, i + 1, 0.0, su);
        EXPECT_EQ(sc.screen_rr, 1) << i;
        EXPECT_EQ(sc.screen_refused, su.rejected_rr) << "satellite " << i << ", off " << offs[i];
        EXPECT_EQ(su.used_rr + su.rejected_rr, 1) << i;
        refused_one_by_one += sc.screen_refused;
    }
    EXPECT_GE(refused_one_by_one, 3);                    // the gate falls between the offsets (6 here)
    EXPECT_LE(refused_one_by_one, 7);
    const RawGnssEKF<double> before = f;
    RawGnssStats all;
    f.screenRangeRates(m.data(), n, 0.0, all);
    EXPECT_EQ(all.screen_rr, n);
    EXPECT_EQ(all.screen_refused, refused_one_by_one);
    for (int i = 0; i < RawGnssEKF<double>::N; ++i)
        for (int j = 0; j < RawGnssEKF<double>::N; ++j)
            ASSERT_EQ(f.P(i, j), before.P(i, j)) << i << ", " << j;
    for (int i = 0; i < 4; ++i)
        EXPECT_EQ(f.quat()[i], before.quat()[i]);
    for (int i = 0; i < 3; ++i)
        EXPECT_EQ(f.velNed()[i], before.velNed()[i]);
    EXPECT_EQ(f.clockDrift(), before.clockDrift());
    // refused reject_persist epochs running, the update lets satellite 8 in:
    // so does the screen
    for (int e = 0; e < f.params().reject_persist; ++e)
    {
        RawGnssStats s;
        f.updateGnssRawPart(m.data(), 8, 9, 0.0, s);
        ASSERT_EQ(s.rejected_rr, 1) << e;
    }
    RawGnssStats sp;
    f.screenRangeRates(&m[8], 1, 0.0, sp);
    EXPECT_EQ(sp.screen_rr, 1);
    EXPECT_EQ(sp.screen_refused, 0);
}

// ---------------------------------------------- the IMU-free mode (setImuFree)

TEST(RawGnssEKF, EnteringTheImuFreeModeSeparatesTheNavigationStatesAndFloorsTheirSigmas)
{
    Clock clk;
    RawGnssEKF<double> f = converged<double>(20, clk);
    using F = RawGnssEKF<double>;
    ASSERT_LT(f.sigma(F::kVel), 0.5);
    ASSERT_LT(f.sigma(F::kPos), 2.0);
    const double sigma_d = f.sigma(F::kPos + 2);
    f.setImuFree(true);
    EXPECT_TRUE(f.imuFree());
    for (int i = 0; i < F::N; ++i)
    {
        const bool nav_i = i < F::kAtt || i >= F::kClkBias;
        for (int j = F::kAtt; j < F::kClkBias; ++j)
            if (nav_i)
            {
                EXPECT_EQ(f.P(i, j), 0.0) << i << ", " << j;
                EXPECT_EQ(f.P(j, i), 0.0) << j << ", " << i;
            }
    }
    for (int a = 0; a < 3; ++a)
        EXPECT_NEAR(f.sigma(F::kVel + a), f.params().imu_free_vel_sigma, 1e-9);
    EXPECT_NEAR(f.sigma(F::kPos), f.params().imu_free_pos_sigma, 1e-9);
    EXPECT_NEAR(f.sigma(F::kPos + 1), f.params().imu_free_pos_sigma, 1e-9);
    EXPECT_EQ(f.sigma(F::kPos + 2), sigma_d);                // the vertical: the barometer's
    expectCovarianceHealthy(f);
    // once on, on: a second call floors nothing again
    for (int e = 0; e < 3; ++e)
    {
        imuSecond(f);
        clk.tick(1.0);
        double r[3];
        geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
        const double v[3] = {0.0, 0.0, 0.0};
        const auto m = measure(makeSky(kLla0), r, v, clk);
        f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
    }
    const double sv = f.sigma(F::kVel);
    ASSERT_LT(sv, 1.0);
    f.setImuFree(true);
    EXPECT_EQ(f.sigma(F::kVel), sv);
    // init turns it off
    const double v0[3] = {0.0, 0.0, 0.0};
    initLevel(f, kLla0, v0);
    EXPECT_FALSE(f.imuFree());
}

TEST(RawGnssEKF, TheImuFreeModeHoldsTheVelocityWhateverTheAccelerometerSays)
{
    // A shock or a tilt the filter lost: 30 m/s^2 across and 2 g along, which
    // the IMU-coupled filter integrates and the IMU-free one does not
    Clock clk;
    const RawGnssEKF<double> f0 = converged<double>(10, clk);
    const double a_ned[3] = {30.0, -20.0, -19.6};
    RawGnssEKF<double> coupled = f0, free = f0;
    free.setImuFree(true);
    const double h0 = free.lla()[2];
    imuSecond(coupled, a_ned);
    imuSecond(free, a_ned);
    EXPECT_GT(std::fabs(coupled.velNed()[0]), 25.0);
    for (int i = 0; i < 3; ++i)
        EXPECT_EQ(free.velNed()[i], f0.velNed()[i]) << i;
    // the position carries the held velocity, and the attitude still turns on the gyro
    EXPECT_NEAR(free.lla()[2], h0 - f0.velNed()[2] * 1.0, 1e-6);
    const double gyro[3] = {0.0, 0.0, 0.5};                  // 0.5 rad/s about down for 1 s
    const double acc[3] = {0.0, 0.0, -kG};
    const double yaw0 = 2.0 * std::atan2(free.quat()[3], free.quat()[0]);
    for (int i = 0; i < 200; ++i)
        free.propagate(acc, gyro, kDt);
    EXPECT_NEAR(2.0 * std::atan2(free.quat()[3], free.quat()[0]) - yaw0, 0.5, 1e-3);
    expectCovarianceHealthy(free);
}

TEST(RawGnssEKF, TheImuFreeModeKeepsGnssOffTheAttitudeAndTheBiasesAndFollowsTheDopplers)
{
    // In the mode the receiver moves 6 m/s north, then turns to 6 m/s east,
    // while the IMU feels nothing at all: the Dopplers and pseudoranges alone
    // carry the position and velocity, and nothing of theirs reaches the
    // attitude, the accelerometer bias or the gyro bias
    Clock clk;
    RawGnssEKF<double> f = converged<double>(15, clk);
    f.setImuFree(true);
    // its twin has the same IMU and no GNSS: the attitude turns on the gyro
    // less its bias in both, and GNSS may change nothing of it
    RawGnssEKF<double> twin = f;
    double ab0[3], wb0[3];
    for (int i = 0; i < 3; ++i)
    {
        ab0[i] = f.accelBias()[i];
        wb0[i] = f.gyroBias()[i];
    }
    const auto sky = makeSky(kLla0);
    double ned[3] = {0.0, 0.0, 0.0};
    for (int e = 0; e < 20; ++e)
    {
        const double v_ned[3] = {e < 10 ? 6.0 : 0.0, e < 10 ? 0.0 : 6.0, 0.0};
        imuSecond(f);
        imuSecond(twin);
        clk.tick(1.0);
        for (int k = 0; k < 3; ++k)
            ned[k] += v_ned[k];
        double lla[3] = {kLla0[0] + ned[0] / 6.3567e6, kLla0[1] + ned[1] / (6.3787e6 * std::cos(kLla0[0])), kLla0[2]};
        double r[3], v[3];
        geo_to_ecef(lla[0], lla[1], lla[2], r);
        nedToEcef(lla[0], lla[1], v_ned, v);
        const auto m = measure(sky, r, v, clk);
        const RawGnssStats st = f.updateGnssRaw(m.data(), static_cast<int>(m.size()));
        EXPECT_EQ(st.rejected_rr, 0) << e;
        if (e == 9 || e == 19)
        {
            // the epoch after each leg's start: on the leg's velocity
            for (int k = 0; k < 2; ++k)
                EXPECT_NEAR(f.velNed()[k], v_ned[k], 0.3) << e << " " << k;
            double rf[3];
            ecefOf(f, rf);
            EXPECT_LT(dist(rf, r), 5.0) << e;
        }
    }
    for (int i = 0; i < 4; ++i)
        EXPECT_EQ(f.quat()[i], twin.quat()[i]) << i;
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_EQ(f.accelBias()[i], ab0[i]) << i;
        EXPECT_EQ(f.gyroBias()[i], wb0[i]) << i;
    }
    using F = RawGnssEKF<double>;
    for (int i = 0; i < F::kAtt; ++i)
        for (int j = F::kAtt; j < F::kClkBias; ++j)
            EXPECT_EQ(f.P(i, j), 0.0) << i << ", " << j;
    expectCovarianceHealthy(f);
}

// ---- the let-in in the IMU-free mode, the other satellites asked first (rr_let_in_vote_s)

namespace
{
// A receiver standing still, its filter in the IMU-free mode, an epoch a second
// of Dopplers alone (a Doppler refused three epochs running is let in), each
// worked as RawGnssShadow works one: the screen's fit, then the update. No
// noise anywhere.
struct LetInScene
{
    Clock clk;
    RawGnssEKF<double> f;
    double off[20] = {};                 // each Doppler off by this, m/s: the ten satellites' L1 band's, then their L5's
    std::vector<int> view;               // the rows given (10 and up: the L5 band's)
    bool own_resid = true;
    explicit LetInScene(double vote_s, bool imu_free = true)
        : f(converged<double>(15, clk, with(vote_s))), view{0, 1, 2, 3, 4, 5, 6, 7, 8, 9}
    {
        f.setImuFree(imu_free);
    }
    static RawGnssEKFParams with(double vote_s)
    {
        RawGnssEKFParams p = quietParams();
        p.rr_let_in_vote_s = vote_s;
        return p;
    }
    // one second and its epoch; how each row fared (1 fused, 0 refused), in view's order
    std::vector<int> epoch()
    {
        static const double v[3] = {0.0, 0.0, 0.0};
        double r[3];
        geo_to_ecef(kLla0[0], kLla0[1], kLla0[2], r);
        imuSecond(f);
        clk.tick(1.0);
        const std::vector<RawMeas> sky = measure(makeSky(kLla0), r, v, clk);
        std::vector<RawMeas> m;
        for (int k : view)
        {
            RawMeas x = sky[k % 10];
            x.has_pr = false;
            x.rr += off[k];
            if (k >= 10)
                x.band = gnss_raw::kBandL5;
            m.push_back(x);
        }
        const int n = static_cast<int>(m.size());
        std::vector<int> fused(m.size(), 0);
        RawGnssStats st;
        EXPECT_TRUE(f.beginGnssRaw(m.data(), n, 0.0, st));
        f.screenRangeRates(m.data(), n, 0.0, st, own_resid);
        f.orderRangeRates(n);
        for (int k = 0; k < n; ++k)
        {
            RawGnssStats u;
            f.updateGnssRawPart(m.data(), k, k + 1, 0.0, u);
            fused[f.fuseIndex(k)] = u.used_rr;
        }
        return fused;
    }
    double speed() const
    {
        const double* v = f.velNed();
        return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    }
    // the filter's velocity put off the truth and sure of it: every Doppler refused
    void putOff(double north, double east, double down)
    {
        const double dv[3] = {north, east, down};
        f.reanchorVelocity(dv, 0.0, 1.0, 1.0);
    }
};

int countOf(const std::vector<int>& fused)
{
    int n = 0;
    for (int x : fused)
        n += x;
    return n;
}
}  // namespace

TEST(RawGnssEKF, InTheImuFreeModeTheOthersKeepAStuckDopplerOut)
{
    // one of ten 40 m/s off for 20 s, let in every fourth epoch: asked, the
    // nine that agree keep it out
    int let_in[2] = {};
    for (int on = 0; on < 2; ++on)
    {
        LetInScene s(on ? 3.0 : 0.0);
        s.off[4] = 40.0;
        for (int e = 0; e < 20; ++e)
        {
            const std::vector<int> f = s.epoch();
            EXPECT_GE(countOf(f), 9) << on << ", " << e;
            let_in[on] += f[4];
            EXPECT_LT(s.speed(), 0.05) << on << ", " << e;
        }
    }
    EXPECT_EQ(let_in[0], 5);
    EXPECT_EQ(let_in[1], 0);
}

TEST(RawGnssEKF, InTheImuFreeModeAStuckDopplerComesBackOnceItIsRight)
{
    LetInScene s(3.0);
    s.off[4] = 40.0;
    for (int e = 0; e < 12; ++e)
        EXPECT_EQ(s.epoch()[4], 0) << e;
    s.off[4] = 0.0;
    EXPECT_EQ(s.epoch()[4], 1);
    EXPECT_LT(s.speed(), 0.05);
}

TEST(RawGnssEKF, InTheImuFreeModeAWrongFilterStillTakesTheSatellites)
{
    // the filter 40 m/s off and sure of it, every satellite right: refused, then
    // let in as without the vote -- ten, whose fit agrees with itself, one of
    // them wrong besides, and five, which have no such fit and are all refused
    for (const std::vector<int>& view : {std::vector<int>{0, 1, 2, 3, 4, 5, 6, 7, 8, 9}, std::vector<int>{0, 1, 3, 6, 8}})
        for (double bad : {0.0, 30.0})
        {
            if (bad != 0.0 && view.size() < 10)
                continue;
            LetInScene s(3.0), b(0.0);
            for (LetInScene* x : {&s, &b})
            {
                x->view = view;
                x->epoch();
                x->putOff(25.0, -25.0, 20.0);
                x->off[4] = bad;
            }
            std::vector<int> fs;
            for (int e = 0; e < 5; ++e)
            {
                fs = s.epoch();
                b.epoch();
            }
            EXPECT_GE(countOf(fs), static_cast<int>(view.size()) - 1) << view.size() << ", " << bad;
            EXPECT_LT(s.speed(), 1.0) << view.size() << ", " << bad;
            EXPECT_LE(s.speed(), b.speed() + 0.05) << view.size() << ", " << bad;
            if (bad != 0.0)
                EXPECT_EQ(fs[4], 0);
        }
}

TEST(RawGnssEKF, InTheImuFreeModeAnL5BandDopplerIsAskedOfTheL1BandsFit)
{
    // the L5 band's Dopplers are never in the fit: one that is right is let in
    // by it though the filter refuses it, one that is wrong is not
    LetInScene s(3.0);
    s.view.push_back(12);                                    // satellite 2's L5 band, 30 m/s off
    s.off[12] = 30.0;
    for (int e = 0; e < 8; ++e)
        EXPECT_EQ(s.epoch()[10], 0) << e;
    LetInScene g(3.0);
    g.view.push_back(12);
    g.epoch();
    g.putOff(25.0, -25.0, 20.0);
    for (int e = 0; e < 3; ++e)
        g.epoch();
    EXPECT_EQ(g.epoch()[10], 1);
    EXPECT_LT(g.speed(), 1.0);
}

TEST(RawGnssEKF, WithFewSatellitesTheOnesFusedInTheSameSecondsKeepAStuckDopplerOut)
{
    // where the let-in does its harm: ten in view, one of them off, then only
    // it and two good ones. Three cannot hold a velocity and a clock, and the
    // wrong one let in took the filter hundreds of m/s off. No fit of six to
    // ask: two fused against one refused
    for (double bad : {20.0, 40.0, -40.0})
    {
        LetInScene s(3.0), b(0.0);
        for (LetInScene* x : {&s, &b})
        {
            x->off[3] = bad;
            for (int e = 0; e < 3; ++e)
                x->epoch();
            x->view = {1, 3, 6};
            for (int e = 0; e < 14; ++e)
                x->epoch();
        }
        EXPECT_GT(b.speed(), 100.0) << bad;
        EXPECT_LT(s.speed(), 0.05) << bad;
    }
    // the good ones gone: the one left, refused all along, is alone, and one
    // alone is not let in
    LetInScene a(3.0);
    a.off[3] = 40.0;
    for (int e = 0; e < 5; ++e)
        a.epoch();
    a.view = {3};
    for (int e = 0; e < 3; ++e)
        EXPECT_EQ(a.epoch()[0], 0) << e;
    // two wrong of five, and the good three refused for an epoch: fused within
    // the same seconds, those still outnumber them
    LetInScene t(3.5);
    t.view = {0, 1, 3, 6, 8};
    t.off[3] = 40.0;
    t.off[8] = -35.0;
    for (int e = 0; e < 5; ++e)
        EXPECT_EQ(countOf(t.epoch()), 3) << e;
    t.off[0] = 60.0;
    t.off[1] = -60.0;
    t.off[6] = 90.0;
    EXPECT_EQ(countOf(t.epoch()), 0);
    EXPECT_LT(t.speed(), 0.05);
}

TEST(RawGnssEKF, TheLetInAsksNobodyOutOfTheImuFreeModeNorWithNoVoteSet)
{
    // off the mode the vote changes nothing, to the last bit; and in it, 0 is
    // the let-in as it was
    LetInScene a(3.0, false), b(0.0, false);
    for (LetInScene* x : {&a, &b})
        x->off[4] = 40.0;
    int let_in = 0;
    for (int e = 0; e < 12; ++e)
    {
        const std::vector<int> fa = a.epoch(), fb = b.epoch();
        EXPECT_EQ(fa, fb) << e;
        let_in += fa[4];
        for (int i = 0; i < 3; ++i)
            EXPECT_EQ(a.f.velNed()[i], b.f.velNed()[i]) << e;
        for (int i = 0; i < RawGnssEKF<double>::N; ++i)
            for (int j = 0; j < RawGnssEKF<double>::N; ++j)
                ASSERT_EQ(a.f.P(i, j), b.f.P(i, j)) << e << ": " << i << ", " << j;
    }
    EXPECT_GE(let_in, 1);
    EXPECT_EQ(RawGnssEKFParams().rr_let_in_vote_s, 0.0);
}

// ---- WGS84 normal gravity (RawGnssEKFParams::gravity_wgs84; the gnss-sdr-dev image's) ----

namespace
{

// Somigliana with the second-order height term, worked out in full (the
// filter caches its latitude part)
double normalGravityDown(double lat, double h)
{
    const double s2 = std::sin(lat) * std::sin(lat);
    const double g0 = 9.7803253359 * (1.0 + 0.00193185265241 * s2) / std::sqrt(1.0 - 0.0066943799901 * s2);
    const double f = 1.0 / 298.257223563, m = 0.00344978650684, a = 6378137.0;
    return g0 * (1.0 - 2.0 / a * (1.0 + f + m - 2.0 * f * s2) * h + 3.0 / (a * a) * h * h);
}

// A free fall of dt from rest at lla: the velocity gained down over dt, a
// filter with the given gravity (float, as the flight computer's)
double freeFallG(RawGnssEKF<float>& f, const double lla[3], double dt = 0.01)
{
    const double v0[3] = {0.0, 0.0, 0.0};
    initLevel(f, lla, v0);
    const float acc[3] = {0.0f, 0.0f, 0.0f};   // nothing felt: in free fall
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    f.propagate(acc, gyro, static_cast<float>(dt));
    return static_cast<double>(f.velNed()[2]) / dt;
}

}  // namespace

TEST(RawGnssEKF, NormalGravityIsSomiglianasWithItsHeightAndTheConstantOtherwise)
{
    // gravity_wgs84: Somigliana and the height term, from the pad to 80 km and
    // across latitudes, its latitude part cached while the latitude stays
    // within 1e-4 rad (the error then 5e-6 m/s^2 at most) and worked out
    // again past it; off, the flight filter's constant 9.807
    RawGnssEKFParams p = quietParams();
    p.gravity_wgs84 = true;
    RawGnssEKF<float> f(p);
    for (double lat_deg : {0.0, 33.0, 60.0})
        for (double h : {0.0, 1400.0, 10000.0, 26000.0, 80000.0})
        {
            SCOPED_TRACE(testing::Message() << "lat " << lat_deg << " h " << h);
            const double lla[3] = {lat_deg * kPi / 180.0, 0.3, h};
            EXPECT_NEAR(freeFallG(f, lla), normalGravityDown(lla[0], h), 2e-4);
        }
    // weaker by 0.08 m/s^2 at 26 km than on the ground
    const double ground[3] = {0.6, 0.3, 0.0}, high[3] = {0.6, 0.3, 26000.0};
    EXPECT_NEAR(freeFallG(f, ground) - freeFallG(f, high), 0.080, 0.002);
    // the cache: a latitude moved under its step keeps it, past it takes the new one
    RawGnssEKF<float> c(p);
    const double a[3] = {0.0, 0.3, 0.0}, near[3] = {0.5e-4, 0.3, 0.0}, far[3] = {1.0, 0.3, 0.0};
    freeFallG(c, a);
    EXPECT_NEAR(freeFallG(c, near), normalGravityDown(near[0], 0.0), 1e-5);
    EXPECT_NEAR(freeFallG(c, far), normalGravityDown(far[0], 0.0), 2e-4);
    // off: the constant
    RawGnssEKF<float> k(quietParams());
    EXPECT_NEAR(freeFallG(k, high), 9.807, 2e-4);
}

// ---- The Earth's rotation (RawGnssEKFParams::earth_rate, #1529) ----
// The two cases of tinkerrocket-sim's tests/test_tc_ekf_raw.py (TcEkf's
// earth_rate), unaided: a still IMU at 38 deg N for 5 minutes, and a climb
// straight up the equator at 1 km/s for a minute.

namespace
{

constexpr double kOmegaEarth = 7.2921151467e-5;   // rad/s, WGS84

// q (body -> NED, scalar first) of a heading, pitch and roll (rad, ZYX)
void quatOfEuler(double yaw, double pitch, double roll, double q[4])
{
    const double cy = std::cos(0.5 * yaw), sy = std::sin(0.5 * yaw);
    const double cp = std::cos(0.5 * pitch), sp = std::sin(0.5 * pitch);
    const double cr = std::cos(0.5 * roll), sr = std::sin(0.5 * roll);
    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
}

// What the IMU of a body reads that holds attitude q relative to NED at
// latitude lat, height h, moving at v_ned and accelerating at a_ned relative
// to the Earth: the specific force a + (2 W_ie + W_en) x v - g, and the
// rate W_ie + W_en, both in the body. g is the filter's constant (gravity_wgs84 off).
void earthImu(const double q[4], double lat, double h, const double v[3], const double a_ned[3], float acc[3],
              float gyro[3])
{
    const double s = std::sin(lat), c = std::cos(lat);
    const double d = 1.0 - 0.0066943799901 * s * s;
    const double rew = 6378137.0 / std::sqrt(d), rns = 6378137.0 * (1.0 - 0.0066943799901) / (d * std::sqrt(d));
    const double wie[3] = {kOmegaEarth * c, 0.0, -kOmegaEarth * s};
    const double wen[3] = {v[1] / (rew + h), -v[0] / (rns + h), -v[1] * s / (c * (rew + h))};
    const double k[3] = {2.0 * wie[0] + wen[0], 2.0 * wie[1] + wen[1], 2.0 * wie[2] + wen[2]};
    const double f[3] = {a_ned[0] + k[1] * v[2] - k[2] * v[1], a_ned[1] + k[2] * v[0] - k[0] * v[2],
                         a_ned[2] + k[0] * v[1] - k[1] * v[0] - kG};
    const double w[3] = {wie[0] + wen[0], wie[1] + wen[1], wie[2] + wen[2]};
    const double qw = q[0], x = q[1], y = q[2], z = q[3];
    const double M[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y + qw * z), 2 * (x * z - qw * y)},
                            {2 * (x * y - qw * z), 1 - 2 * (x * x + z * z), 2 * (y * z + qw * x)},
                            {2 * (x * z + qw * y), 2 * (y * z - qw * x), 1 - 2 * (x * x + y * y)}};   // NED -> body
    for (int i = 0; i < 3; ++i)
    {
        acc[i] = static_cast<float>(M[i][0] * f[0] + M[i][1] * f[1] + M[i][2] * f[2]);
        gyro[i] = static_cast<float>(M[i][0] * w[0] + M[i][1] * w[1] + M[i][2] * w[2]);
    }
}

void initAt(RawGnssEKF<float>& f, const double lla[3], const double v_ned[3], const double q[4])
{
    const float v[3] = {float(v_ned[0]), float(v_ned[1]), float(v_ned[2])};
    const float qf[4] = {float(q[0]), float(q[1]), float(q[2]), float(q[3])};
    f.init(lla, v, qf, 0.0);
    f.setQuaternion(qf);
}

// A still IMU's 5 minutes, unaided, at 100 Hz: the horizontal speed it ends at
double stillDrift(RawGnssEKF<float>& f, const float acc[3], const float gyro[3])
{
    for (int i = 0; i < 30000; ++i)
        f.propagate(acc, gyro, 0.01f);
    const float* v = f.velNed();
    return std::hypot(static_cast<double>(v[0]), static_cast<double>(v[1]));
}

}  // namespace

TEST(RawGnssEKF, TheEarthsRateIsNotAGyroBiasWhenModelled)
{
    // On the rail at 38 deg N (5 deg off vertical, heading 30 deg), still: the
    // gyro reads the Earth's rate and nothing else (no bias). Unaided for 5
    // minutes.
    const double lat = 38.0 * kPi / 180.0, lla[3] = {lat, -1.9, 1400.0}, v0[3] = {0.0, 0.0, 0.0};
    double q[4];
    quatOfEuler(30.0 * kPi / 180.0, 85.0 * kPi / 180.0, 0.0, q);
    const double zero[3] = {0.0, 0.0, 0.0};
    float acc[3], gyro[3];
    earthImu(q, lat, lla[2], v0, zero, acc, gyro);
    RawGnssEKFParams off = quietParams(), on = quietParams();
    on.earth_rate = true;

    // not modelled, the bias the gyro's true one (0): the Earth's rate turns
    // the attitude 15 deg/h and the tilt drives the velocity
    RawGnssEKF<float> a(off);
    initAt(a, lla, v0, q);
    EXPECT_GT(stillDrift(a, acc, gyro), 5.0);
    // modelled: the attitude holds
    RawGnssEKF<float> b(on);
    initAt(b, lla, v0, q);
    EXPECT_LT(stillDrift(b, acc, gyro), 0.05);
    // modelled, seeded from the still gyro's mean (the pad start): the rate
    // comes out of the seed, which is the gyro's true bias, 0
    RawGnssEKF<float> c(on);
    initAt(c, lla, v0, q);
    c.seedGyroBias(gyro, true);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(c.gyroBias()[i], 0.0f, 1e-9f) << i;
    EXPECT_LT(stillDrift(c, acc, gyro), 0.05);
    // modelled, the mean taken as a filter's own bias: the rate counted twice
    RawGnssEKF<float> d(on);
    initAt(d, lla, v0, q);
    d.seedGyroBias(gyro, false);
    EXPECT_GT(stillDrift(d, acc, gyro), 5.0);
    // not modelled, seeded from the mean (the flight filter until #1529): the
    // bias carries the rate, right for a body that does not turn
    RawGnssEKF<float> e(off);
    initAt(e, lla, v0, q);
    e.seedGyroBias(gyro, true);   // nothing to take out with the model off
    for (int i = 0; i < 3; ++i)
        EXPECT_EQ(e.gyroBias()[i], gyro[i]) << i;
    EXPECT_LT(stillDrift(e, acc, gyro), 0.05);
    // the Earth's rate in the body at that attitude, as the seed takes it out
    float er[3];
    const float qf[4] = {float(q[0]), float(q[1]), float(q[2]), float(q[3])};
    b.earthRateBody(qf, lat, er);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(er[i], gyro[i], 1e-11f) << i;
    a.earthRateBody(qf, lat, er);
    for (int i = 0; i < 3; ++i)
        EXPECT_EQ(er[i], 0.0f) << i;
}

TEST(RawGnssEKF, CoriolisIsInTheMechanizationWhenModelled)
{
    // Straight up the equator at 1 km/s, nose up, for a minute, unaided. The
    // body pushes east 2 Omega v = 0.146 m/s^2 to keep its ground track
    // vertical, and the gyro reads the Earth's rate.
    const double lla[3] = {0.0, 0.5, 0.0}, v0[3] = {0.0, 0.0, -1000.0}, zero[3] = {0.0, 0.0, 0.0};
    double q[4];
    quatOfEuler(0.0, 0.5 * kPi, 0.0, q);
    float acc[3], gyro[3];
    earthImu(q, 0.0, 0.0, v0, zero, acc, gyro);   // the same all the way up: W_en is 0 and g constant
    RawGnssEKFParams off = quietParams(), on = quietParams();
    on.earth_rate = true;
    auto fly = [&](const RawGnssEKFParams& p, float out[3]) {
        RawGnssEKF<float> f(p);
        initAt(f, lla, v0, q);
        for (int i = 0; i < 6000; ++i)
            f.propagate(acc, gyro, 0.01f);
        for (int i = 0; i < 3; ++i)
            out[i] = f.velNed()[i];
    };
    // not modelled: 10.0 m/s east (8.75 of it the push, 1.3 the Earth's rate
    // tilting the attitude: g Omega t^2 / 2)
    float v[3];
    fly(off, v);
    EXPECT_NEAR(v[1], 8.75 + 9.807 * kOmegaEarth * 1800.0, 0.05);
    EXPECT_NEAR(v[0], 0.0, 0.05);
    // modelled: none
    fly(on, v);
    EXPECT_NEAR(v[0], 0.0, 0.05);
    EXPECT_NEAR(v[1], 0.0, 0.05);
    EXPECT_NEAR(v[2], -1000.0, 0.05);
}

TEST(RawGnssEKF, WithTheEarthsRateOffAStepIsTheSpecificForceAndGravityAlone)
{
    // earth_rate off: a still mean seeds the bias as it is, and a fast-moving
    // body's step takes no Coriolis (the filter before #1529; the replays
    // with --earth-rate 0 match main's byte for byte)
    const double lla[3] = {0.6, -1.9, 1400.0}, v0[3] = {300.0, -200.0, -900.0}, a_ned[3] = {0.5, -0.2, -40.0};
    double q[4];
    quatOfEuler(0.4, 1.3, 0.2, q);
    float acc[3], gyro[3];
    earthImu(q, lla[0], lla[2], v0, a_ned, acc, gyro);
    RawGnssEKF<float> f(quietParams());
    initAt(f, lla, v0, q);
    f.seedGyroBias(gyro, true);
    for (int i = 0; i < 3; ++i)
        EXPECT_EQ(f.gyroBias()[i], gyro[i]) << i;
    const float w0[3] = {0.0f, 0.0f, 0.0f};
    f.seedGyroBias(w0);
    const float* qf = f.quat();
    const float w = qf[0], x = qf[1], y = qf[2], z = qf[3];
    const float M[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)},
                           {2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)},
                           {2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)}};   // NED -> body
    float dv[3];
    for (int i = 0; i < 3; ++i)
        dv[i] = (M[0][i] * acc[0] + M[1][i] * acc[1] + M[2][i] * acc[2] + (i == 2 ? float(kG) : 0.0f)) * 0.01f;
    const float vb[3] = {f.velNed()[0], f.velNed()[1], f.velNed()[2]};
    f.propagate(acc, w0, 0.01f);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(f.velNed()[i] - vb[i], dv[i], 1e-4f) << i;   // a float velocity near 900 m/s: 6e-5 a step
    // the same step modelled takes the push off: the change is the body's
    // own acceleration (the push, (2 W_ie + W_en) x v, is 0.069 m/s^2 here:
    // 6.9e-4 m/s over the step, 7 of the tolerance)
    RawGnssEKFParams on = quietParams();
    on.earth_rate = true;
    RawGnssEKF<float> g(on);
    initAt(g, lla, v0, q);
    g.propagate(acc, w0, 0.01f);
    double push = 0.0;
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(g.velNed()[i] - vb[i], a_ned[i] * 0.01, 1e-4) << i;
        push += (dv[i] - a_ned[i] * 0.01) * (dv[i] - a_ned[i] * 0.01);
    }
    EXPECT_NEAR(std::sqrt(push), 6.9e-4, 0.3e-4);
}

TEST(RawGnssEKF, AHeadingTurnMovesTheEarthsRateAcrossTheBody)
{
    // What the heading hand-off adds to the pad's gyro bias (#1529): the
    // Earth's rate the pad's heading took out, less the turned heading's.
    // Level, nose north at 38 deg N: Omega cos(lat) along the nose, Omega
    // sin(lat) up (-z). Turned 90 deg east the north rate is across the body
    // (-y, the left wing points north); the vertical part stays.
    const double lat = 38.0 * kPi / 180.0;
    const double h = kOmegaEarth * std::cos(lat);
    RawGnssEKFParams on = quietParams();
    on.earth_rate = true;
    RawGnssEKF<float> f(on), off(quietParams());
    const float level[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float d[3];
    f.earthRateTurnChange(level, lat, float(0.5 * kPi), d);
    EXPECT_NEAR(d[0], h, 1e-10);          // e(q) = [h, 0, -v]
    EXPECT_NEAR(d[1], h, 1e-10);          // e(turned) = [0, -h, -v]
    EXPECT_NEAR(d[2], 0.0, 1e-10);
    // no turn, nothing; a half turn, twice the north rate
    f.earthRateTurnChange(level, lat, 0.0f, d);
    for (int i = 0; i < 3; ++i)
        EXPECT_EQ(d[i], 0.0f) << i;
    f.earthRateTurnChange(level, lat, float(kPi), d);
    EXPECT_NEAR(d[0], 2.0 * h, 1e-10);
    EXPECT_NEAR(d[1], 0.0, 1e-10);
    // on the rail (nose up, 5 deg off, heading 30): the size is 2 h sin(turn / 2), and the part along the
    // vertical (in the body) is none
    double q[4];
    quatOfEuler(30.0 * kPi / 180.0, 85.0 * kPi / 180.0, 0.0, q);
    const float qf[4] = {float(q[0]), float(q[1]), float(q[2]), float(q[3])};
    const double turn = 60.0 * kPi / 180.0;
    f.earthRateTurnChange(qf, lat, float(turn), d);
    EXPECT_NEAR(std::sqrt(double(d[0]) * d[0] + double(d[1]) * d[1] + double(d[2]) * d[2]),
                2.0 * h * std::sin(0.5 * turn), 1e-10);
    const double qw = q[0], x = q[1], y = q[2], z = q[3];
    const double down_b[3] = {2 * (x * z - qw * y), 2 * (y * z + qw * x), 1 - 2 * (x * x + y * y)};
    EXPECT_NEAR(down_b[0] * d[0] + down_b[1] * d[1] + down_b[2] * d[2], 0.0, 1e-11);
    // off: nothing
    off.earthRateTurnChange(qf, lat, float(turn), d);
    for (int i = 0; i < 3; ++i)
        EXPECT_EQ(d[i], 0.0f) << i;
}
