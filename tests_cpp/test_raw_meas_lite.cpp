// Host tests for the raw-GNSS builder's cheaper build (RawMeasBuilder.h,
// Config::lite; the receiver profile's build_lite): the Beetle's two MSM7
// epochs on the COCOM rig (fixtures/raw_meas_golden.h) stepped at 10 Hz,
// built with and without it, and the fixture's orbits through two hours.
// Off, beginWith/nextWith are begin/next. On, the epoch the atmosphere is
// worked out on gives the full build's corrections, the period's other
// epochs keep them (the Doppler and the satellites as the full build's) with
// the troposphere's mapping carried on to the low satellites too, each
// satellite's 5 s orbit solve falls on its own epoch, after a gap the solves
// are spread over the first epochs (GPS first) and the cap holds the picks
// that wait, the noise is the full model's, and the GNSS task's stage builds
// the same picks.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <vector>

#include "EphemerisStore.h"
#include "Lc86Parser.h"
#include "Lc86RawEpoch.h"
#include "Rtcm3Msm.h"
#include "RtcmEphemeris.h"
#include "fixtures/raw_meas_golden.h"
#include "gnss/atmo.h"
#include "gnss/types.h"

// the builder's orbit cache, read to count its solves
#define private public
#include "RawMeasBuilder.h"
#include "RawGnssMeasStage.h"
#undef private

using gnss_raw::EphemerisStore;
using gnss_raw::RawEpoch;
using gnss_raw::RawMeas;
using gnss_raw::RawMeasBuilder;

namespace
{

constexpr int kNearWeek = 2440;
// #1792: the golden capture's own GPS week, its ephemerides' and so its
// epochs': the stage checks a copy's week against the epochs' (2440 here made
// every one of them a copy seven weeks old)
constexpr uint16_t kGoldenWeek = 2433;

std::vector<uint8_t> frame(const GoldenPayload& p)
{
    std::vector<uint8_t> f(static_cast<size_t>(p.len) + rtcm3::kFrameOverhead);
    f[0] = rtcm3::kPreamble;
    f[1] = static_cast<uint8_t>((p.len >> 8) & 0x03);
    f[2] = static_cast<uint8_t>(p.len & 0xFF);
    for (int i = 0; i < p.len; ++i)
        f[3 + i] = p.bytes[i];
    const uint32_t crc = rtcm3::crc24q(f.data(), static_cast<size_t>(p.len) + 3);
    f[p.len + 3] = static_cast<uint8_t>(crc >> 16);
    f[p.len + 4] = static_cast<uint8_t>(crc >> 8);
    f[p.len + 5] = static_cast<uint8_t>(crc);
    return f;
}

std::vector<RawEpoch> parseEpochs()
{
    lc86::Lc86Parser parser;
    std::vector<RawEpoch> out;
    for (int i = 0; i < kGoldenRmMsmN; ++i)
        for (uint8_t b : frame(kGoldenRmMsm[i]))
            if (parser.feed(b) == lc86::Event::MSM_EPOCH)
            {
                rtcm3::MsmEpoch me;
                EXPECT_TRUE(parser.takeMsmEpoch(me));
                RawEpoch ep;
                EXPECT_TRUE(lc86::rawEpochFromMsm(me, ep));
                out.push_back(ep);
            }
    return out;
}

EphemerisStore storeAll()
{
    EphemerisStore s;
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        gps_eph_t e;
        EXPECT_TRUE(gnss_raw::decodeEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len),
                                              kNearWeek, e));
        s.add(e);
    }
    return s;
}

gps_iono_t goldenIono()
{
    gps_iono_t io{};
    io.valid = 1;
    for (int k = 0; k < 4; ++k)
    {
        io.alpha[k] = kGoldenRmIon[k];
        io.beta[k] = kGoldenRmIon[4 + k];
    }
    return io;
}

// The second golden epoch k tenths of a second on (the receiver's code and
// Doppler as they were: only the geometry and the times move).
RawEpoch epochAt(const RawEpoch& base, int k)
{
    RawEpoch e = base;
    e.tow_s = base.tow_s + 0.1 * k;
    return e;
}

// The receiver k tenths of a second on, climbing at vz m/s along the radius.
void receiverAt(int k, double vz, double r[3], double lla[3])
{
    const double R = std::sqrt(kGoldenRmRx[0] * kGoldenRmRx[0] + kGoldenRmRx[1] * kGoldenRmRx[1] +
                               kGoldenRmRx[2] * kGoldenRmRx[2]);
    for (int j = 0; j < 3; ++j)
        r[j] = kGoldenRmRx[j] * (1.0 + vz * 0.1 * k / R);
    ecef_to_geo(r, &lla[0], &lla[1], &lla[2]);
}

// The mosaic's build: no carrier, its noise model, the atmosphere once a second.
RawMeasBuilder::Config mosaicLike(bool lite)
{
    RawMeasBuilder::Config c;
    c.carrier = false;
    c.pr_white_a = 0.10;
    c.pr_white_b = 0.30;
    c.rr_white_a = 0.01;
    c.rr_white_b = 0.075;
    c.rr_scale = 1.5;
    c.relock_gap_s = 0.5;
    c.epoch_period_s = 0.1;
    c.lite = lite;
    c.atmo_period_s = lite ? 1.0 : 0.0;
    return c;
}

int build(RawMeasBuilder& b, const RawEpoch& ep, const EphemerisStore& store, const double r[3], const double lla[3],
          RawMeas* out, bool spread = false)
{
    std::memset(out, 0, sizeof(RawMeas) * RawEpoch::kMaxObs);
    b.beginWith(ep, r, lla, 0.0, false, spread);
    return b.nextWith(ep, store, nullptr, out, 0, RawEpoch::kMaxObs, RawEpoch::kMaxObs);
}

// The fixture's ephemerides, one a satellite (the first of each).
std::vector<gps_eph_t> orbits()
{
    std::vector<gps_eph_t> v;
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        gps_eph_t e;
        EXPECT_TRUE(gnss_raw::decodeEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len),
                                              kNearWeek, e));
        bool dup = false;
        for (const gps_eph_t& f : v)
            dup = dup || (f.sys == e.sys && f.prn == e.prn);
        if (!dup)
            v.push_back(e);
    }
    return v;
}

// An epoch at tow of every satellite in eph at or above min_el_deg from the
// receiver r (lla its own): its code the geometric range, no Doppler. el, if
// given, gets each one's elevation at [sys * 64 + PRN].
RawEpoch skyAt(const std::vector<gps_eph_t>& eph, double tow, const double r[3], const double lla[3],
               double min_el_deg, double* el_by_prn = nullptr, float cn0 = 45.0f)
{
    RawEpoch ep;
    ep.tow_s = tow;
    ep.n = 0;
    for (const gps_eph_t& e : eph)
    {
        double p[3], ck;
        gps_sat_pos(&e, tow - 0.075, p, nullptr, &ck);
        const double d[3] = {p[0] - r[0], p[1] - r[1], p[2] - r[2]};
        double az, el;
        gnss_az_el(lla[0], lla[1], d, &az, &el);
        if (el < min_el_deg * M_PI / 180.0 || ep.n >= RawEpoch::kMaxObs)
            continue;
        gnss_raw::RawObs& o = ep.obs[ep.n++];
        std::memset(&o, 0, sizeof(o));
        o.sys = e.sys;
        o.prn = static_cast<uint8_t>(e.prn);
        o.has_pr = true;
        o.has_rate = true;
        o.cn0_dbhz = cn0;
        o.pr_m = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        if (el_by_prn != nullptr)
            el_by_prn[e.sys * 64 + e.prn] = el;
    }
    return ep;
}

void expectSameBut(const RawMeas& a, const RawMeas& b, bool pr_too, bool sigmas_exact)
{
    EXPECT_EQ(a.sys, b.sys);
    EXPECT_EQ(a.prn, b.prn);
    EXPECT_EQ(a.has_pr, b.has_pr);
    EXPECT_EQ(a.has_rr, b.has_rr);
    for (int k = 0; k < 3; ++k)
    {
        EXPECT_EQ(a.sat_pos[k], b.sat_pos[k]);
        EXPECT_EQ(a.sat_vel[k], b.sat_vel[k]);
        EXPECT_EQ(a.sat_acc[k], b.sat_acc[k]);
    }
    if (pr_too)
        EXPECT_EQ(a.pr, b.pr);
    EXPECT_EQ(a.rr, b.rr);
    if (sigmas_exact)
    {
        EXPECT_EQ(a.sigma_pr, b.sigma_pr);
        EXPECT_EQ(a.sigma_pr_corr, b.sigma_pr_corr);
        EXPECT_EQ(a.sigma_rr, b.sigma_rr);
    }
    else
    {
        EXPECT_FLOAT_EQ(a.sigma_pr, b.sigma_pr);
        EXPECT_FLOAT_EQ(a.sigma_pr_corr, b.sigma_pr_corr);
        EXPECT_FLOAT_EQ(a.sigma_rr, b.sigma_rr);
    }
    EXPECT_EQ(a.tau_pr, b.tau_pr);
    EXPECT_EQ(a.tau_rr, b.tau_rr);
    EXPECT_EQ(a.has_cr, b.has_cr);
    if (pr_too)
        EXPECT_EQ(a.cr_dphi_m, b.cr_dphi_m);
    else
        EXPECT_NEAR(a.cr_dphi_m, b.cr_dphi_m, 1e-6);
}

}  // namespace

TEST(RawMeasLite, OffBeginWithAndNextWithAreBeginAndNext)
{
    const std::vector<RawEpoch> eps = parseEpochs();
    ASSERT_EQ(eps.size(), 2u);
    const EphemerisStore store = storeAll();
    for (bool carrier : {true, false})
    {
        RawMeasBuilder::Config c;             // the LC86G's, lite off
        c.carrier = carrier;
        RawMeasBuilder a(c), b(c);
        a.setIono(goldenIono());
        b.setIono(goldenIono());
        RawMeas ma[RawEpoch::kMaxObs], mb[RawEpoch::kMaxObs];
        for (int k = 0; k < 30; ++k)
        {
            const RawEpoch ep = epochAt(eps[1], k);
            double r[3], lla[3];
            receiverAt(k, 300.0, r, lla);
            std::memset(ma, 0, sizeof(ma));
            const int na = a.build(ep, store, r, 2.0, ma, RawEpoch::kMaxObs);
            std::memset(mb, 0, sizeof(mb));
            b.beginWith(ep, r, lla, 2.0, true, true);   // lla, noted and spread ignored with lite off
            const int nb = b.nextWith(ep, store, nullptr, mb, 0, RawEpoch::kMaxObs, RawEpoch::kMaxObs);
            ASSERT_EQ(na, nb);
            for (int i = 0; i < na; ++i)
                expectSameBut(ma[i], mb[i], true, true);
        }
    }
}

TEST(RawMeasLite, TheSigmasAreTheFullModels)
{
    // the full build's noise (RawMeasBuilder::next), on the mosaic's model and the LC86G's
    for (const RawMeasBuilder::Config& c : {mosaicLike(true), RawMeasBuilder::Config()})
        for (double cn0 = 15.0; cn0 <= 56.0; cn0 += 0.25)
            for (double age : {0.0, 0.3, 2.0, 9.9, 60.0, 399.0, 401.0, 3600.0})
                for (double g : {0.0, 0.5, 3.0})
                {
                    auto sig = [](double a, double b, double x) {
                        return std::sqrt(a * a + b * b * std::pow(10.0, -(x - 35.0) / 10.0));
                    };
                    const double s_rr = std::hypot(sig(c.rr_white_a, c.rr_white_b, cn0), 0.0);
                    double s_corr = sig(c.pr_corr_a, c.pr_corr_b, cn0) * c.pr_corr_scale;
                    const double fresh = std::exp(-age / c.relock_tau_s);
                    s_corr = std::hypot(s_corr, c.relock_sigma_m * fresh);
                    const double s_dyn = c.rr_dyn_sigma * g, s_rel = c.rr_relock_sigma * fresh;
                    const double s_rr2 = s_rr * c.rr_scale;
                    float pr, corr, rr;
                    RawMeasBuilder::liteSigmas(c, cn0, age, GNSS_FREQ_L1_HZ, g, pr, corr, rr);
                    SCOPED_TRACE(testing::Message() << "cn0 " << cn0 << " age " << age << " g " << g);
                    EXPECT_FLOAT_EQ(pr, static_cast<float>(sig(c.pr_white_a, c.pr_white_b, cn0)));
                    EXPECT_FLOAT_EQ(corr, static_cast<float>(s_corr));
                    EXPECT_FLOAT_EQ(rr, static_cast<float>(std::sqrt(s_rr2 * s_rr2 + s_dyn * s_dyn + s_rel * s_rel)));
                }
}

TEST(RawMeasLite, TheAtmosphereEpochIsTheFullBuilds)
{
    // each second's first epoch: the full build's code to the bit, given the
    // same geodetic position (here the full build's own, from ECEF)
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    RawMeasBuilder full(mosaicLike(false)), lite(mosaicLike(true));
    full.setIono(goldenIono());
    lite.setIono(goldenIono());
    RawMeas mf[RawEpoch::kMaxObs], ml[RawEpoch::kMaxObs];
    for (int k = 0; k < 30; ++k)
    {
        const RawEpoch ep = epochAt(eps[1], k);
        double r[3], lla[3];
        receiverAt(k, 0.0, r, lla);
        std::memset(mf, 0, sizeof(mf));
        const int nf = full.build(ep, store, r, 0.0, mf, RawEpoch::kMaxObs);
        const int nl = build(lite, ep, store, r, lla, ml);
        ASSERT_EQ(nf, nl);
        ASSERT_GT(nf, 8);
        if (k % 10 != 0)
            continue;
        SCOPED_TRACE(testing::Message() << "epoch " << k);
        for (int i = 0; i < nf; ++i)
        {
            // the orbit: both solved at the first epoch, and the 5 s phases
            // differ after it -- the satellite within millimetres
            if (k == 0)
                expectSameBut(mf[i], ml[i], false, false);   // the code: its ionosphere to parts in 10^16
            for (int j = 0; j < 3; ++j)
                EXPECT_NEAR(mf[i].sat_pos[j], ml[i].sat_pos[j], 0.01);
            EXPECT_NEAR(mf[i].pr, ml[i].pr, k == 0 ? 1e-6 : 0.01);
        }
    }
}

TEST(RawMeasLite, ThePeriodsOtherEpochsKeepItsAtmosphere)
{
    // A receiver climbing at 300 m/s through three seconds of 10 Hz epochs,
    // the orbits solved at every epoch in both builds: the Doppler, the
    // satellites and the noise are the full build's on every epoch; the code
    // the full build's on each second's first epoch, and on the others off
    // it only by what the satellites' own motion changes in a second (the
    // troposphere is the climbing receiver's: its mapping is kept)
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    RawMeasBuilder::Config cf = mosaicLike(false), cl = mosaicLike(true);
    cf.sat_refresh_s = cl.sat_refresh_s = 0.0;
    RawMeasBuilder full(cf), lite(cl);
    full.setIono(goldenIono());
    lite.setIono(goldenIono());
    RawMeas mf[RawEpoch::kMaxObs], ml[RawEpoch::kMaxObs];
    double worst = 0.0;
    for (int k = 0; k < 30; ++k)
    {
        const RawEpoch ep = epochAt(eps[1], k);
        double r[3], lla[3];
        receiverAt(k, 300.0, r, lla);
        std::memset(mf, 0, sizeof(mf));
        const int nf = full.build(ep, store, r, 0.0, mf, RawEpoch::kMaxObs);
        const int nl = build(lite, ep, store, r, lla, ml);
        ASSERT_EQ(nf, nl);
        SCOPED_TRACE(testing::Message() << "epoch " << k);
        for (int i = 0; i < nf; ++i)
        {
            expectSameBut(mf[i], ml[i], false, false);
            const double d = std::fabs(ml[i].pr - mf[i].pr);
            if (k % 10 == 0)
                EXPECT_LT(d, 1e-6);   // each second's first epoch: the full build's code
            worst = d > worst ? d : worst;
            EXPECT_LT(d, 0.05);
        }
    }
    EXPECT_GT(worst, 0.0);                // it does keep it
    std::printf("the code's worst difference off a second's first epoch, climbing at 300 m/s: %.3f m\n", worst);
}

TEST(RawMeasLite, ANewIonosphereIsTakenAtOnce)
{
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    RawMeasBuilder::Config cf = mosaicLike(false), cl = mosaicLike(true);
    cf.sat_refresh_s = cl.sat_refresh_s = 0.0;
    RawMeasBuilder full(cf), lite(cl);
    RawMeas mf[RawEpoch::kMaxObs], ml[RawEpoch::kMaxObs];
    double r[3], lla[3];
    receiverAt(0, 0.0, r, lla);
    for (int k = 0; k < 5; ++k)
    {
        if (k == 3)
        {
            full.setIono(goldenIono());       // mid-period: the pad's choice
            lite.setIono(goldenIono());
        }
        const RawEpoch ep = epochAt(eps[1], k);
        std::memset(mf, 0, sizeof(mf));
        const int nf = full.build(ep, store, r, 0.0, mf, RawEpoch::kMaxObs);
        ASSERT_EQ(build(lite, ep, store, r, lla, ml), nf);
        if (k == 3)
            for (int i = 0; i < nf; ++i)
                EXPECT_NEAR(ml[i].pr, mf[i].pr, 1e-6);
    }
}

TEST(RawMeasLite, ACarrierPhaseTakesItsAtmosphereEveryEpoch)
{
    // the LC86G's carrier on: a satellite with a phase is worked out every
    // epoch, so its carrier rates are the full build's
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    RawMeasBuilder::Config cf, cl;
    cf.sat_refresh_s = cl.sat_refresh_s = 0.0;
    cf.epoch_period_s = cl.epoch_period_s = 0.1;
    cl.lite = true;
    cl.atmo_period_s = 1.0;
    RawMeasBuilder full(cf), lite(cl);
    full.setIono(goldenIono());
    lite.setIono(goldenIono());
    RawMeas mf[RawEpoch::kMaxObs], ml[RawEpoch::kMaxObs];
    int rates = 0;
    for (int k = 0; k < 12; ++k)
    {
        const RawEpoch ep = epochAt(eps[1], k);
        double r[3], lla[3];
        receiverAt(k, 300.0, r, lla);
        std::memset(mf, 0, sizeof(mf));
        const int nf = full.build(ep, store, r, 0.0, mf, RawEpoch::kMaxObs);
        ASSERT_EQ(build(lite, ep, store, r, lla, ml), nf);
        for (int i = 0; i < nf; ++i)
        {
            SCOPED_TRACE(testing::Message() << "epoch " << k << " meas " << i);
            bool phase = false;
            for (int j = 0; j < ep.n; ++j)
                if (ep.obs[j].sys == mf[i].sys && ep.obs[j].prn == mf[i].prn)
                    phase = ep.obs[j].has_phase;
            expectSameBut(mf[i], ml[i], false, false);
            if (phase || k % 10 == 0)
                EXPECT_NEAR(mf[i].pr, ml[i].pr, 1e-6);
            EXPECT_NEAR(mf[i].cr_dphi_m, ml[i].cr_dphi_m, 1e-6);
            EXPECT_EQ(mf[i].sigma_cr, ml[i].sigma_cr);
            EXPECT_EQ(mf[i].cr_dt, ml[i].cr_dt);
            rates += ml[i].has_cr ? 1 : 0;
        }
    }
    EXPECT_GT(rates, 0);
}

TEST(RawMeasLite, EachSatellitesOrbitIsSolvedOnItsOwnEpoch)
{
    // 20 s of 10 Hz epochs: the full build solves every satellite again on
    // one epoch each 5 s; the cheaper build, after the first epoch's (a cold
    // start's), at most two on any epoch, and each still at least every 5 s
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    int worst[2] = {0, 0};
    double oldest[2] = {0.0, 0.0};
    for (int lite = 0; lite < 2; ++lite)
    {
        RawMeasBuilder b(mosaicLike(lite != 0));
        b.setIono(goldenIono());
        RawMeas m[RawEpoch::kMaxObs];
        double t_ref[RawMeasBuilder::kSatCache];
        for (int k = 0; k < 200; ++k)
        {
            for (int s = 0; s < RawMeasBuilder::kSatCache; ++s)
                t_ref[s] = b.cache_[s].valid ? b.cache_[s].t_ref : -1.0;
            const RawEpoch ep = epochAt(eps[1], k);
            double r[3], lla[3];
            receiverAt(0, 0.0, r, lla);
            const int n = build(b, ep, store, r, lla, m);
            ASSERT_GT(n, 8);
            int solved = 0;
            for (int s = 0; s < RawMeasBuilder::kSatCache; ++s)
            {
                if (!b.cache_[s].valid)
                    continue;
                solved += b.cache_[s].t_ref != t_ref[s] ? 1 : 0;
                const double age = ep.tow_s - b.cache_[s].t_ref;
                oldest[lite] = age > oldest[lite] ? age : oldest[lite];
            }
            if (k > 0 && solved > worst[lite])
                worst[lite] = solved;
        }
    }
    std::printf("the most satellites solved on one epoch after the first: full %d, cheaper %d; oldest %.2f / %.2f s\n",
                worst[0], worst[1], oldest[0], oldest[1]);
    EXPECT_GE(worst[0], 5);               // the sky's, on two neighbouring epochs (their transmit times)
    EXPECT_LE(worst[1], 2);
    EXPECT_LT(oldest[1], 5.2);            // the age at its use (the transmit time ~0.07 s back)
}

TEST(RawMeasLite, TheStageBuildsTheSamePicks)
{
    // The GNSS task's stage, the cap on and off: the cheaper build builds the
    // same satellites from the same picks in the same order, at the same
    // counts, with the code within millimetres (each second's first epoch)
    const std::vector<RawEpoch> eps = parseEpochs();
    for (int cap : {0, 6})
    {
        gnss_raw::RawGnssMeasStage::Config cf, cl;
        cf.meas = mosaicLike(false);
        cl.meas = mosaicLike(true);
        cf.sat_cap = cl.sat_cap = cap;
        gnss_raw::RawGnssMeasStage full(cf), lite(cl);
        for (int i = 0; i < kGoldenRmEphN; ++i)
        {
            ASSERT_TRUE(full.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len)));
            ASSERT_TRUE(lite.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len)));
        }
        gnss_raw::ShadowNav nav = {};
        nav.running = 1;
        double r[3];
        receiverAt(0, 0.0, r, nav.lla);
        static gnss_raw::BuiltEpoch bf, bl;
        for (int k = 0; k < 40; ++k)
        {
            gnss_raw::TimedRawEpoch te;
            te.epoch = epochAt(eps[1], k);
            te.mcu_us = 1000000 + 100000 * k;
            te.gps_week = kGoldenWeek;
            // a satellite drops out for a while: the cap's picks move
            if (k >= 12 && k < 20 && te.epoch.n > 2)
                te.epoch.obs[1].has_pr = false;
            ASSERT_TRUE(full.offer(te, nav, bf));
            ASSERT_TRUE(lite.offer(te, nav, bl));
            SCOPED_TRACE(testing::Message() << "cap " << cap << " epoch " << k);
            ASSERT_EQ(bf.n, bl.n);
            ASSERT_GT(bf.n, cap > 0 ? cap - 1 : 8);
            for (int i = 0; i < bf.n; ++i)
            {
                EXPECT_EQ(bf.meas[i].sys, bl.meas[i].sys);
                EXPECT_EQ(bf.meas[i].prn, bl.meas[i].prn);
                EXPECT_EQ(bf.lock_age_s[i], bl.lock_age_s[i]);
                EXPECT_NEAR(bf.meas[i].rr, bl.meas[i].rr, 1e-4);   // the clock's rate, solved at other epochs
                if (k % 10 == 0)
                    EXPECT_NEAR(bf.meas[i].pr, bl.meas[i].pr, 0.005);
            }
            EXPECT_EQ(full.stats().tracked, lite.stats().tracked);
            EXPECT_EQ(full.stats().tracked_no_eph, lite.stats().tracked_no_eph);
            EXPECT_EQ(full.stats().capped_out, lite.stats().capped_out);
        }
    }
}

// The stage with the L5 band's codes fused as their own (ReceiverProfile.h enableL5Ranges), in the full build and
// the cheaper one: every GPS satellite's L5-band twin, 50 m short of its L1-band code by the receiver's delay
// between the bands, leaves the stage unfused until L5CodeBias has its mean, then fused on the L1 band's clock,
// the delay gone to millimetres. The L1-band rows are the ones a stage without the switch builds.
TEST(RawMeasLite, TheStageFusesAnL5BandCodeOnceItsDelayIsKnown)
{
    const std::vector<RawEpoch> eps = parseEpochs();
    for (bool lite_build : {false, true})
    {
        SCOPED_TRACE(lite_build ? "the cheaper build" : "the full build");
        gnss_raw::RawGnssMeasStage::Config c0, c1;
        c0.meas = mosaicLike(lite_build);
        c0.meas.own_code_without_iono = true;      // (the stage is handed no ionosphere here)
        c1 = c0;
        gnss_raw::enableL5Ranges(c1.meas.sig_l5);
        gnss_raw::RawGnssMeasStage off(c0), on(c1);
        for (int i = 0; i < kGoldenRmEphN; ++i)
        {
            ASSERT_TRUE(off.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len)));
            ASSERT_TRUE(on.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len)));
        }
        gnss_raw::ShadowNav nav = {};
        nav.running = 1;
        double r[3];
        receiverAt(0, 0.0, r, nav.lla);
        static gnss_raw::BuiltEpoch b0, b1;
        const uint32_t min_n = c1.l5_bias.min_n;
        int twins = 0;
        for (uint32_t k = 0; k < min_n + 10; ++k)
        {
            gnss_raw::TimedRawEpoch te;
            te.epoch = epochAt(eps[1], static_cast<int>(k));
            const int n1 = te.epoch.n;
            twins = 0;
            for (int i = 0; i < n1 && te.epoch.n < RawEpoch::kMaxObs; ++i)
                if (te.epoch.obs[i].sys == GNSS_SYS_GPS && te.epoch.obs[i].has_pr)
                {
                    gnss_raw::RawObs l5 = te.epoch.obs[i];
                    l5.band = gnss_raw::kBandL5;
                    l5.has_phase = false;
                    l5.pr_m -= 50.0;
                    te.epoch.obs[te.epoch.n++] = l5;
                    twins++;
                }
            ASSERT_GE(twins, 4);
            te.mcu_us = 1000000 + 100000 * k;
            te.gps_week = kGoldenWeek;
            ASSERT_TRUE(off.offer(te, nav, b0));
            ASSERT_TRUE(on.offer(te, nav, b1));
            SCOPED_TRACE(testing::Message() << "epoch " << k);
            ASSERT_EQ(b0.n, b1.n);
            int fused = 0;
            for (int i = 0; i < b1.n; ++i)
            {
                const RawMeas& m = b1.meas[i];
                ASSERT_EQ(m.sys, b0.meas[i].sys);
                ASSERT_EQ(m.prn, b0.meas[i].prn);
                ASSERT_EQ(m.band, b0.meas[i].band);
                EXPECT_EQ(m.rr, b0.meas[i].rr);
                if (m.band == gnss_raw::kBandL1)
                {
                    EXPECT_EQ(m.pr, b0.meas[i].pr);
                    EXPECT_EQ(m.has_pr, b0.meas[i].has_pr);
                    EXPECT_FALSE(m.pr_own);
                    continue;
                }
                EXPECT_FALSE(b0.meas[i].has_pr);
                if (!m.has_pr)
                    continue;
                fused++;
                EXPECT_TRUE(m.pr_own);
                for (int j = 0; j < b1.n; ++j)
                    if (b1.meas[j].band == gnss_raw::kBandL1 && b1.meas[j].sys == m.sys && b1.meas[j].prn == m.prn)
                        EXPECT_NEAR(m.pr, b1.meas[j].pr, 0.01);
            }
            EXPECT_EQ(fused, k + 1 >= min_n ? twins : 0);
        }
        double off_m = 0.0;
        uint32_t n = 0;
        ASSERT_TRUE(on.l5Bias().biasOf(gnss_raw::L5CodeBias::kGroupGps, off_m, n));
        EXPECT_NEAR(off_m, -50.0, 0.01);
        EXPECT_EQ(n, min_n + 10);
        EXPECT_EQ(on.l5Bias().stats().fused, 11u * static_cast<uint32_t>(twins));   // from the min_n-th epoch on
        EXPECT_EQ(off.l5Bias().stats().epochs, 0u);
    }
}

TEST(RawMeasLite, TheTroposphereFollowsALowSatellite)
{
    // The fixture's orbits for two hours, a second every 30 s, ten 10 Hz
    // epochs each: the satellite's own elevation change moves the mapped
    // troposphere by up to 8 cm in 0.9 s at 3-5 deg, carried on at its rate
    // (a static receiver: within 5 mm at every elevation); the receiver's
    // own motion, not carried, adds the rest (300 m/s straight up: within
    // 1.5 cm; 45 deg off the vertical: within 4 cm)
    const std::vector<gps_eph_t> eph = orbits();
    EphemerisStore store;
    for (const gps_eph_t& e : eph)
        store.add(e);
    double lla0[3];
    ecef_to_geo(kGoldenRmRx, &lla0[0], &lla0[1], &lla0[2]);
    const double up[3] = {std::cos(lla0[0]) * std::cos(lla0[1]), std::cos(lla0[0]) * std::sin(lla0[1]),
                          std::sin(lla0[0])};
    const double east[3] = {-std::sin(lla0[1]), std::cos(lla0[1]), 0.0};
    RawMeasBuilder::Config cf = mosaicLike(false), cl = mosaicLike(true);
    const double limit_low[3] = {0.005, 0.015, 0.04};   // 3-5 deg
    for (int mode = 0; mode < 3; ++mode)
    {
        const double vu = mode == 0 ? 0.0 : (mode == 1 ? 300.0 : 300.0 * std::sqrt(0.5));
        const double ve = mode == 2 ? 300.0 * std::sqrt(0.5) : 0.0;
        double worst_low = 0.0, worst = 0.0;
        int low = 0;
        for (double t0 = std::floor(eph[0].toe - 3600.0); t0 < eph[0].toe + 3600.0; t0 += 30.0)
        {
            RawMeasBuilder full(cf), lite(cl);
            full.setIono(goldenIono());
            lite.setIono(goldenIono());
            double el0[3 * 64] = {};
            RawMeas mf[RawEpoch::kMaxObs], ml[RawEpoch::kMaxObs];
            for (int k = 0; k < 10; ++k)
            {
                double r[3], lla[3];
                for (int j = 0; j < 3; ++j)
                    r[j] = kGoldenRmRx[j] + (vu * up[j] + ve * east[j]) * 0.1 * k;
                ecef_to_geo(r, &lla[0], &lla[1], &lla[2]);
                double el[3 * 64] = {};
                RawEpoch ep = skyAt(eph, t0 + 0.1 * k, r, lla, 3.02, el);
                if (k == 0)
                    std::memcpy(el0, el, sizeof(el0));
                // the second's satellites as its first epoch had them (the mask goes by the kept elevation)
                int m = 0;
                for (int i = 0; i < ep.n; ++i)
                    if (el0[ep.obs[i].sys * 64 + ep.obs[i].prn] > 0.0)
                        ep.obs[m++] = ep.obs[i];
                ep.n = m;
                std::memset(mf, 0, sizeof(mf));
                const int nf = full.build(ep, store, r, 0.0, mf, RawEpoch::kMaxObs);
                ASSERT_EQ(build(lite, ep, store, r, lla, ml), nf);
                for (int i = 0; i < nf; ++i)
                {
                    const double d = std::fabs(ml[i].pr - mf[i].pr);
                    if (el0[mf[i].sys * 64 + mf[i].prn] < 5.0 * M_PI / 180.0)
                    {
                        worst_low = d > worst_low ? d : worst_low;
                        low++;
                    }
                    else
                    {
                        worst = d > worst ? d : worst;
                    }
                }
            }
        }
        SCOPED_TRACE(testing::Message() << "receiver " << mode);
        std::printf("the code off the full build's, %s: at most %.1f mm at 3-5 deg (%d codes), %.1f mm above\n",
                    mode == 0 ? "static" : (mode == 1 ? "300 m/s straight up" : "300 m/s 45 deg off the vertical"),
                    worst_low * 1e3, low, worst * 1e3);
        EXPECT_GT(low, 100);
        EXPECT_LT(worst_low, limit_low[mode]);
        EXPECT_LT(worst, 0.015);
    }
}

namespace
{

// The fixture's orbits with every other GPS satellite named a Galileo one
// (its orbit the same arithmetic) where no Galileo one has its PRN, so a sky
// has GPS, Galileo and the fixture's BeiDou.
std::vector<gps_eph_t> twoSystems()
{
    std::vector<gps_eph_t> v = orbits();
    for (size_t i = 1; i < v.size(); i += 2)
    {
        bool taken = false;
        for (const gps_eph_t& f : v)
            taken = taken || (f.sys == GNSS_SYS_GAL && f.prn == v[i].prn);
        if (v[i].sys == GNSS_SYS_GPS && !taken)
            v[i].sys = GNSS_SYS_GAL;
    }
    return v;
}

int popcount(uint64_t x)
{
    int n = 0;
    for (; x != 0; x &= x - 1)
        n++;
    return n;
}

}  // namespace

TEST(RawMeasLite, AfterAGapTheSolvesAreSpread)
{
    // 60 s of 10 Hz epochs, 6 s with none built (more than sat_refresh_s), 20 s
    // more. Spread off (the filter's clock not yet taken): every returning
    // satellite solved on the first epoch after the gap, as before. On: at
    // most lite_solves an epoch, GPS first though Galileo's are stronger, the
    // epoch built from those, the rest waiting(); the whole sky back by the
    // third epoch, and the steady state's solves one an epoch, all built
    const std::vector<gps_eph_t> eph = twoSystems();
    EphemerisStore store;
    for (const gps_eph_t& e : eph)
        store.add(e);
    double lla[3];
    ecef_to_geo(kGoldenRmRx, &lla[0], &lla[1], &lla[2]);
    // the minute around the ephemerides' toe with the most satellites up
    double t_best = eph[0].toe;
    int n_best = 0;
    for (double t = eph[0].toe - 3600.0; t < eph[0].toe + 3600.0; t += 60.0)
    {
        const int n = skyAt(eph, t, kGoldenRmRx, lla, 5.0).n;
        if (n > n_best)
        {
            n_best = n;
            t_best = std::floor(t);
        }
    }
    ASSERT_GE(n_best, 9);
    for (int spread = 0; spread < 2; ++spread)
    {
        RawMeasBuilder::Config c = mosaicLike(true);
        RawMeasBuilder b(c);
        b.setIono(goldenIono());
        RawMeas m[RawEpoch::kMaxObs];
        int steady_most = 0, after[4] = {}, built_after[4] = {}, waiting_after[4] = {}, gps_first = 0, sky = 0;
        for (int k = 0; k < 860; ++k)
        {
            if (k >= 600 && k < 660)
                continue;                 // the gap
            RawEpoch ep = skyAt(eph, t_best + 0.1 * k, kGoldenRmRx, lla, 5.0);
            for (int i = 0; i < ep.n; ++i)   // Galileo's the stronger
                ep.obs[i].cn0_dbhz = ep.obs[i].sys == GNSS_SYS_GAL ? 50.0f : 40.0f + 0.25f * ep.obs[i].prn;
            double t_ref[RawMeasBuilder::kSatCache];
            for (int s = 0; s < RawMeasBuilder::kSatCache; ++s)
                t_ref[s] = b.cache_[s].valid ? b.cache_[s].t_ref : -1.0;
            const int n = build(b, ep, store, kGoldenRmRx, lla, m, spread != 0 && k > 0);
            int solved = 0;
            for (int s = 0; s < RawMeasBuilder::kSatCache; ++s)
                solved += b.cache_[s].valid && b.cache_[s].t_ref != t_ref[s] ? 1 : 0;
            const int waiting = popcount(b.waiting(GNSS_SYS_GPS)) + popcount(b.waiting(GNSS_SYS_GAL))
                                + popcount(b.waiting(GNSS_SYS_BDS));
            if (k >= 100 && k < 600)
            {
                steady_most = solved > steady_most ? solved : steady_most;
                EXPECT_EQ(waiting, 0);
                sky = n;
            }
            if (k >= 660 && k < 664)
            {
                after[k - 660] = solved;
                built_after[k - 660] = n;
                waiting_after[k - 660] = waiting;
                EXPECT_EQ(n + waiting, ep.n);
            }
            if (k == 660 && spread)
            {
                // the first epoch's four: GPS while there are any
                int gps_sky = 0, gps_built = 0;
                for (int i = 0; i < ep.n; ++i)
                    gps_sky += ep.obs[i].sys == GNSS_SYS_GPS ? 1 : 0;
                for (int i = 0; i < n; ++i)
                    gps_built += m[i].sys == GNSS_SYS_GPS ? 1 : 0;
                gps_first = gps_built == (gps_sky < c.lite_solves ? gps_sky : c.lite_solves) ? 1 : 0;
            }
        }
        SCOPED_TRACE(testing::Message() << "spread " << spread);
        std::printf("spread %s: solves on the first epochs after the gap %d %d %d %d, built %d %d %d %d of %d\n",
                    spread ? "on" : "off", after[0], after[1], after[2], after[3], built_after[0], built_after[1],
                    built_after[2], built_after[3], sky);
        EXPECT_LE(steady_most, 2);
        if (!spread)
        {
            EXPECT_EQ(after[0], sky);     // all at once, as before
            EXPECT_EQ(built_after[0], sky);
            EXPECT_EQ(waiting_after[0], 0);
        }
        else
        {
            for (int i = 0; i < 4; ++i)
                EXPECT_LE(after[i], c.lite_solves);
            EXPECT_EQ(built_after[0], c.lite_solves);
            EXPECT_EQ(waiting_after[0], sky - c.lite_solves);
            EXPECT_EQ(gps_first, 1);
            const int back = (sky + c.lite_solves - 1) / c.lite_solves - 1;   // the epoch the last are solved on
            EXPECT_EQ(built_after[back], sky);
            EXPECT_EQ(waiting_after[back], 0);
        }
    }
}

TEST(RawMeasLite, TheCapHoldsAPickWaitingForItsSolve)
{
    // The stage with the cap, the filter's clock taken (nav.clock): after a
    // gap the first epoch builds lite_solves of the picks, the rest wait; the
    // picks are the same as before the gap throughout (none taken for under
    // the mask), and all are built again on the second epoch. With the clock
    // not taken (a filter's first epoch), all at once.
    const std::vector<RawEpoch> eps = parseEpochs();
    for (int clock = 0; clock < 2; ++clock)
    {
        gnss_raw::RawGnssMeasStage::Config cl;
        cl.meas = mosaicLike(true);
        cl.sat_cap = 6;
        gnss_raw::RawGnssMeasStage lite(cl);
        for (int i = 0; i < kGoldenRmEphN; ++i)
            ASSERT_TRUE(lite.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len)));
        gnss_raw::ShadowNav nav = {};
        nav.running = 1;
        nav.clock = static_cast<uint8_t>(clock);
        nav.epochs = 100;                 // applied epochs alone do not spread them (a restart keeps the count)
        double r[3];
        receiverAt(0, 0.0, r, nav.lla);
        static gnss_raw::BuiltEpoch bl;
        uint64_t before[3] = {};
        for (int k = 0; k < 100; ++k)
        {
            if (k >= 20 && k < 80)
                continue;                 // the gap: 6 s
            gnss_raw::TimedRawEpoch te;
            te.epoch = epochAt(eps[1], k);
            te.mcu_us = 1000000 + 100000 * k;
            te.gps_week = kGoldenWeek;
            ASSERT_TRUE(lite.offer(te, nav, bl));
            SCOPED_TRACE(testing::Message() << "clock " << clock << " epoch " << k);
            uint64_t built[3] = {};
            for (int i = 0; i < bl.n; ++i)
                built[bl.meas[i].sys] |= uint64_t{1} << bl.meas[i].prn;
            uint64_t held[3] = {};
            for (int s = 0; s < 3; ++s)
            {
                held[s] = built[s] | lite.builder().waiting(s);
                EXPECT_EQ(lite.masked_[s], 0u);
            }
            if (k == 19)
                std::memcpy(before, built, sizeof(before));
            if (k >= 80)
                for (int s = 0; s < 3; ++s)
                    EXPECT_EQ(held[s], before[s]);
            if (k == 80)
                EXPECT_EQ(bl.n, clock ? cl.meas.lite_solves : cl.sat_cap);
            if (k == 81)
                EXPECT_EQ(bl.n, cl.sat_cap);
        }
    }
}

// ---- The troposphere's rate off each Doppler (Config::tropo_rate; the
// gnss-sdr-dev and Tinker-Beetle V3 flight profiles' rr_tropo_rate) ----

namespace
{

constexpr double kClimb = 850.0;   // m/s up: the hotshot's coast through 3-10 km

// Each satellite's slant tropospheric delay as the builder takes it off the
// code: its code with the troposphere off less with it on, same epoch.
std::vector<double> slantDelays(RawMeasBuilder::Config c, const RawEpoch& ep, const EphemerisStore& store,
                                const double r[3], const double lla[3], bool lite)
{
    RawMeas with[RawEpoch::kMaxObs], without[RawEpoch::kMaxObs];
    c.lite = lite;
    c.atmo_period_s = lite ? 1.0 : 0.0;
    c.troposphere = true;
    RawMeasBuilder a(c);
    c.troposphere = false;
    RawMeasBuilder b(c);
    a.setIono(goldenIono());
    b.setIono(goldenIono());
    const int n = build(a, ep, store, r, lla, with);
    EXPECT_EQ(n, build(b, ep, store, r, lla, without));
    std::vector<double> d(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
        d[static_cast<size_t>(i)] = without[i].pr - with[i].pr;
    return d;
}

}  // namespace

TEST(RawMeasTropoRate, TheZenithGradientIsTheModelsSlope)
{
    // tropo_zenith_gradient: the zenith delay's slope with height, negative
    // and thinning upward, through the stratosphere's switch at 11 km, and
    // none above 40 km (nor below 0 m, where the model holds sea level's: a
    // pad below the ellipsoid takes no rate for its first ten metres up)
    const double lat = 0.6;
    auto zen = [&](double h) { return tropo_saastamoinen(lat, h, M_PI / 2.0); };
    double last = -1.0;
    for (double h : {50.0, 1200.0, 3000.0, 6000.0, 10000.0, 10990.0, 11010.0, 15000.0, 25000.0, 39000.0})
    {
        SCOPED_TRACE(testing::Message() << "h " << h);
        const double g = tropo_zenith_gradient(lat, h);
        EXPECT_NEAR(g, (zen(h + 0.5) - zen(h - 0.5)) / 1.0, 2e-7);
        EXPECT_LT(g, 0.0);
        EXPECT_GT(g, last);   // its size shrinks upward
        last = g;
    }
    EXPECT_NEAR(tropo_zenith_gradient(lat, 50.0), -3.2e-4, 0.3e-4);   // dry -2.7e-4 (2.3 m over ~8 km), wet -0.5e-4
    EXPECT_EQ(tropo_zenith_gradient(lat, 41000.0), 0.0);
    // the whole way down to low ground: a floor at -100 m once made it +0.12
    // from -110 to -90 m, some 380 times too large and the wrong way
    for (double h : {-11.0, -50.0, -89.0, -95.0, -100.0, -105.0, -111.0, -430.0, -900.0})
        EXPECT_EQ(tropo_zenith_gradient(lat, h), 0.0) << "h " << h;
}

TEST(RawMeasTroposphere, LowGroundsCodesLoseTheSameDelayAsSeaLevels)
{
    // a receiver 130 m under the ellipsoid: the full build and the cheaper one
    // take the slant delays off its codes that they take at 50 m under it
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    double r[3], lla[3];
    receiverAt(0, 0.0, r, lla);
    const double R = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]), h0 = lla[2];
    auto delaysAt = [&](double h, bool lite)
    {
        double q[3], at[3];
        for (int k = 0; k < 3; ++k)
            q[k] = r[k] * (1.0 + (h - h0) / R);
        ecef_to_geo(q, &at[0], &at[1], &at[2]);
        EXPECT_NEAR(at[2], h, 0.01);
        return slantDelays(mosaicLike(lite), eps[1], store, q, at, lite);
    };
    for (bool lite : {false, true})
    {
        SCOPED_TRACE(lite ? "lite" : "full");
        const std::vector<double> low = delaysAt(-130.0, lite), under = delaysAt(-50.0, lite);
        ASSERT_GT(low.size(), 8u);
        ASSERT_EQ(low.size(), under.size());
        for (size_t i = 0; i < low.size(); ++i)
        {
            EXPECT_GT(low[i], 2.3);
            EXPECT_NEAR(low[i], under[i], 0.01);
        }
    }
}

TEST(RawMeasTropoRate, OffTheClimbChangesNothing)
{
    // the default (every flight profile but the gnss-sdr-dev image's and the
    // Tinker-Beetle V3's): a climb rate given is kept and not used -- the
    // Doppler and the code to the bit, the full build and the cheaper one alike
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    for (bool lite : {false, true})
    {
        RawMeasBuilder a(mosaicLike(lite)), b(mosaicLike(lite));
        a.setIono(goldenIono());
        b.setIono(goldenIono());
        a.setClimbRate(kClimb);
        RawMeas ma[RawEpoch::kMaxObs], mb[RawEpoch::kMaxObs];
        for (int k = 0; k < 12; ++k)
        {
            double r[3], lla[3];
            receiverAt(k, kClimb, r, lla);
            const RawEpoch ep = epochAt(eps[1], k);
            const int n = build(a, ep, store, r, lla, ma);
            ASSERT_EQ(n, build(b, ep, store, r, lla, mb));
            ASSERT_GT(n, 8);
            for (int i = 0; i < n; ++i)
            {
                EXPECT_EQ(ma[i].rr, mb[i].rr);
                EXPECT_EQ(ma[i].pr, mb[i].pr);
            }
        }
    }
}

TEST(RawMeasTropoRate, EachDopplerLosesItsSlantDelaysRate)
{
    // On: each Doppler loses the rate its slant delay changes at as the
    // receiver climbs -- the zenith's (the model's gradient times the climb)
    // mapped as the code's delay is, so the rate over the delay is the same
    // for every satellite; up, the delay thins and the Doppler rises. The
    // full build and the cheaper one alike, the code untouched, and at no
    // climb nothing.
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    double r[3], lla[3];
    receiverAt(0, 0.0, r, lla);
    const RawEpoch ep = eps[1];
    const double zen = tropo_saastamoinen(lla[0], lla[2], M_PI / 2.0);
    const double rate_z = tropo_zenith_gradient(lla[0], lla[2]) * kClimb;   // m/s at the zenith, negative
    ASSERT_LT(rate_z, -0.15);
    for (bool lite : {false, true})
    {
        SCOPED_TRACE(lite ? "lite" : "full");
        const std::vector<double> slant = slantDelays(mosaicLike(lite), ep, store, r, lla, lite);
        RawMeasBuilder::Config c = mosaicLike(lite);
        RawMeasBuilder off(c);
        c.tropo_rate = true;
        RawMeasBuilder on(c), still(c);
        for (RawMeasBuilder* b : {&off, &on, &still})
            b->setIono(goldenIono());
        on.setClimbRate(kClimb);
        still.setClimbRate(0.0);
        RawMeas m0[RawEpoch::kMaxObs], m1[RawEpoch::kMaxObs], m2[RawEpoch::kMaxObs];
        const int n = build(off, ep, store, r, lla, m0);
        ASSERT_EQ(n, build(on, ep, store, r, lla, m1));
        ASSERT_EQ(n, build(still, ep, store, r, lla, m2));
        ASSERT_EQ(static_cast<size_t>(n), slant.size());
        ASSERT_GT(n, 8);
        for (int i = 0; i < n; ++i)
        {
            SCOPED_TRACE(testing::Message() << "sat " << int(m0[i].sys) << ":" << int(m0[i].prn));
            ASSERT_TRUE(m0[i].has_rr);
            const double expect = -slant[static_cast<size_t>(i)] * rate_z / zen;   // the rate off: up, positive
            EXPECT_NEAR(m1[i].rr - m0[i].rr, expect, 1e-9 + 1e-9 * std::fabs(expect));
            EXPECT_GT(m1[i].rr - m0[i].rr, 0.15);
            EXPECT_EQ(m1[i].pr, m0[i].pr);
            EXPECT_EQ(m2[i].rr, m0[i].rr);
        }
    }
}

TEST(RawMeasTropoRate, TheStageTakesTheClimbFromTheNavigationState)
{
    // The GNSS task's stage (the V10's path: the cheaper build with the cap):
    // offer() gives the builder the filter's vertical velocity, so a climbing
    // filter's Dopplers lose the troposphere's rate and a still one's do not
    const std::vector<RawEpoch> eps = parseEpochs();
    gnss_raw::RawGnssMeasStage::Config cfg;
    cfg.meas = mosaicLike(true);
    cfg.meas.tropo_rate = true;
    cfg.sat_cap = 16;
    gnss_raw::RawGnssMeasStage climbing(cfg), still(cfg);
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        ASSERT_TRUE(climbing.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len)));
        ASSERT_TRUE(still.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len)));
    }
    gnss_raw::ShadowNav up = {}, rest = {};
    up.running = rest.running = 1;
    double r[3];
    receiverAt(0, 0.0, r, up.lla);
    receiverAt(0, 0.0, r, rest.lla);
    up.vel_ned[2] = -static_cast<float>(kClimb);
    gnss_raw::TimedRawEpoch te;
    te.epoch = eps[1];
    te.mcu_us = 1000000;
    te.gps_week = kGoldenWeek;
    static gnss_raw::BuiltEpoch bu, bs;
    ASSERT_TRUE(climbing.offer(te, up, bu));
    ASSERT_TRUE(still.offer(te, rest, bs));
    ASSERT_EQ(bu.n, bs.n);
    ASSERT_GT(bu.n, 8);
    for (int i = 0; i < bu.n; ++i)
    {
        EXPECT_GT(bu.meas[i].rr - bs.meas[i].rr, 0.15);
        EXPECT_LT(bu.meas[i].rr - bs.meas[i].rr, 0.35 / std::sin(3.0 * M_PI / 180.0));
        EXPECT_EQ(bu.meas[i].pr, bs.meas[i].pr);
    }
}
