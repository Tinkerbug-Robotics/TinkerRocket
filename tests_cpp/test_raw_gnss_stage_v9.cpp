// Host tests for the raw-GNSS measurement stage's mosaic-G5 additions
// (RawGnssMeasStage.h; registered in v9raw/stage_v9.cmake): an ephemeris a
// driver decoded itself (addEphemeris) and what it refuses, whether a
// satellite has one (hasEphemeris), and the satellite cap in offer(), a pick
// the elevation mask drops among it -- with the cap off, today's build
// exactly. And the ephemeris store's default size, the Beetle's. The store
// at the mosaic build's 128 is test_eph_store_pad_wait.cpp's, a target of
// its own.
//
// The cap's skies are synthetic: Keplerian MEO shells over a receiver on the
// equator at the prime meridian, no real place. The LC86G's golden epochs
// (fixtures/raw_meas_golden.h) check that a cap above the sky changes nothing.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include "Lc86Parser.h"
#include "Lc86RawEpoch.h"
#include "RawGnssMeasStage.h"
#include "ReceiverProfile.h"
#include "Rtcm3Msm.h"
#include "RtcmEphemeris.h"
#include "fixtures/raw_meas_golden.h"
#include "gnss/atmo.h"
#include "gnss/types.h"

// A default build sets no TR_EPH_CAPACITY, and the headers must not either:
// a build that does not set it sees no macro it did not see before.
#ifdef TR_EPH_CAPACITY
#error "TR_EPH_CAPACITY is defined on a default build: EphemerisStore.h must not #define it"
#endif

using gnss_raw::BuiltEpoch;
using gnss_raw::EphemerisStore;
using gnss_raw::RawGnssMeasStage;
using gnss_raw::RawEpoch;
using gnss_raw::RawObs;
using gnss_raw::TimedRawEpoch;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr int64_t kT0 = 5000000000LL;    // MCU time of the first epoch, us
constexpr uint16_t kGoldenWeek = 2433;   // the golden capture's GPS week
constexpr double kTow0 = 302400.0;       // the synthetic skies' first epoch: midweek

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

// The golden capture's two MSM7 epochs through the flight parser, a second
// apart on the MCU clock.
std::vector<TimedRawEpoch> goldenEpochs()
{
    lc86::Lc86Parser parser;
    std::vector<TimedRawEpoch> epochs;
    for (int i = 0; i < kGoldenRmMsmN; ++i)
        for (uint8_t b : frame(kGoldenRmMsm[i]))
            if (parser.feed(b) == lc86::Event::MSM_EPOCH)
            {
                TimedRawEpoch e;
                EXPECT_TRUE(lc86::rawEpochFromMsm(parser.msmEpoch(), e.epoch));
                e.mcu_us = kT0 + static_cast<int64_t>(epochs.size()) * 1000000;
                e.gps_week = kGoldenWeek;
                epochs.push_back(e);
            }
    return epochs;
}

gnss_raw::ShadowNav navAt(const double lla[3])
{
    gnss_raw::ShadowNav nav{};
    for (int k = 0; k < 3; ++k)
        nav.lla[k] = lla[k];
    nav.running = 1;
    return nav;
}

gnss_raw::ShadowNav goldenNav()
{
    double lla[3];
    ecef_to_geo(kGoldenRmRx, &lla[0], &lla[1], &lla[2]);
    return navAt(lla);
}

// A satellite of a MEO shell (GPS's 6 planes, Galileo's 3, BeiDou's 3), its
// ephemeris's toe the GPS time of week tow (BeiDou's in its own time).
gps_eph_t orbit(int sys, int prn, double tow)
{
    gps_eph_t e;
    std::memset(&e, 0, sizeof(e));
    e.valid = 1;
    e.sys = sys;
    e.prn = prn;
    e.week = 2440;
    e.iode = 7;
    e.toe = e.toc = tow + (sys == GNSS_SYS_BDS ? BDT_MINUS_GPST : 0.0);
    e.sqrt_a = sys == GNSS_SYS_GPS ? 5153.7 : (sys == GNSS_SYS_GAL ? 5440.6 : 5282.6);
    e.e = 0.005;
    e.i0 = (sys == GNSS_SYS_GAL ? 56.0 : 55.0) * kPi / 180.0;
    const int planes = sys == GNSS_SYS_GPS ? 6 : 3;
    e.omega0 = (prn % planes) * 2.0 * kPi / planes;
    e.m0 = (prn / planes) * 2.0 * kPi / (sys == GNSS_SYS_GPS ? 5.4 : 9.0) + (prn % planes) * 0.7;
    return e;
}

const double kRxLla[3] = {0.0, 0.0, 0.0};   // the synthetic receiver

// A synthetic sky at tow: every satellite of the three shells above 15 deg
// from the receiver, at most n of them (GPS, then Galileo, then BeiDou), each
// with its ephemeris (toe at kTow0), a pseudorange (its range: the receiver
// clock at 0), a range rate and C/N0 40 dB-Hz.
struct Sky
{
    std::vector<gps_eph_t> eph;
    TimedRawEpoch e;
};

Sky sky(int n_max, double tow = kTow0)
{
    double rr[3];
    geo_to_ecef(kRxLla[0], kRxLla[1], kRxLla[2], rr);
    Sky s;
    s.e.epoch.tow_s = tow;
    s.e.mcu_us = kT0;
    s.e.gps_week = 2440;
    const int sys_order[3] = {GNSS_SYS_GPS, GNSS_SYS_GAL, GNSS_SYS_BDS};
    for (int sys : sys_order)
    {
        const int prn0 = sys == GNSS_SYS_BDS ? 19 : 1;   // BeiDou's MEO (its GEOs are not placed)
        const int prn1 = sys == GNSS_SYS_GPS ? 32 : (sys == GNSS_SYS_GAL ? 36 : 46);
        for (int prn = prn0; prn <= prn1 && s.e.epoch.n < n_max; ++prn)
        {
            const gps_eph_t e = orbit(sys, prn, kTow0);
            double rs[3], clk;
            gps_sat_pos(&e, tow + (sys == GNSS_SYS_BDS ? BDT_MINUS_GPST : 0.0), rs, nullptr, &clk);
            const double d[3] = {rs[0] - rr[0], rs[1] - rr[1], rs[2] - rr[2]};
            double az, el;
            gnss_az_el(kRxLla[0], kRxLla[1], d, &az, &el);
            if (el < 15.0 * kPi / 180.0)
                continue;
            RawObs& o = s.e.epoch.obs[s.e.epoch.n++];
            o = RawObs{};
            o.sys = static_cast<uint8_t>(sys);
            o.prn = static_cast<uint8_t>(prn);
            o.has_pr = true;
            o.has_rate = true;
            o.cn0_dbhz = 40.0f;
            o.pr_m = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            o.rate_mps = 100.0;
            o.lock_ms = 60000;
            s.eph.push_back(e);
        }
    }
    return s;
}

// A stage with the mosaic's C/N0 floors (25 dB-Hz) and the cap, holding sky's ephemerides.
RawGnssMeasStage::Config capCfg(int cap)
{
    RawGnssMeasStage::Config c;
    for (int s = 0; s < 3; ++s)
        c.meas.sig[s].cn0_min_pr = c.meas.sig[s].cn0_min_rr = 25.0f;
    c.sat_cap = cap;
    return c;
}

void addAll(RawGnssMeasStage& st, const Sky& s)
{
    for (const gps_eph_t& e : s.eph)
        ASSERT_TRUE(st.addEphemeris(e));
}

RawObs* find(TimedRawEpoch& e, int sys, int prn)
{
    for (int i = 0; i < e.epoch.n; ++i)
        if (e.epoch.obs[i].sys == sys && e.epoch.obs[i].prn == prn)
            return &e.epoch.obs[i];
    return nullptr;
}

std::set<std::pair<int, int>> sats(const BuiltEpoch& b)
{
    std::set<std::pair<int, int>> out;
    for (int i = 0; i < b.n; ++i)
        out.insert({b.meas[i].sys, b.meas[i].prn});
    return out;
}

int count(const BuiltEpoch& b, int sys)
{
    int n = 0;
    for (int i = 0; i < b.n; ++i)
        n += b.meas[i].sys == sys ? 1 : 0;
    return n;
}

double elevationDeg(const gps_eph_t& e, double tow)
{
    double rr[3], rs[3], clk, az, el;
    geo_to_ecef(kRxLla[0], kRxLla[1], kRxLla[2], rr);
    gps_sat_pos(&e, tow + (e.sys == GNSS_SYS_BDS ? BDT_MINUS_GPST : 0.0), rs, nullptr, &clk);
    const double d[3] = {rs[0] - rr[0], rs[1] - rr[1], rs[2] - rr[2]};
    gnss_az_el(kRxLla[0], kRxLla[1], d, &az, &el);
    return el * 180.0 / kPi;
}

// A GPS satellite of the shell under the builder's 3 deg mask at kTow0 (sky()
// leaves it out), with its ephemeris and an observation of it at C/N0 cn0;
// and a later ephemeris of it (toe kTow0 + risen_toe_dt) that puts it where
// a satellite 15 deg up or more is -- the test's way of having it rise.
struct LowSat
{
    gps_eph_t eph, risen;
    RawObs    obs;
};

bool lowGps(float cn0, double risen_toe_dt, LowSat& out)
{
    int low = 0, high = 0;
    for (int prn = 1; prn <= 32; ++prn)
    {
        const double el = elevationDeg(orbit(GNSS_SYS_GPS, prn, kTow0), kTow0);
        if (low == 0 && el > -10.0 && el < 2.0)
            low = prn;
        if (high == 0 && el >= 15.0)
            high = prn;
    }
    if (low == 0 || high == 0)
        return false;
    out.eph = orbit(GNSS_SYS_GPS, low, kTow0);
    out.risen = orbit(GNSS_SYS_GPS, high, kTow0 + risen_toe_dt);
    out.risen.prn = low;
    out.risen.iode = out.eph.iode + 1;
    out.obs = RawObs{};
    out.obs.sys = GNSS_SYS_GPS;
    out.obs.prn = static_cast<uint8_t>(low);
    out.obs.has_pr = true;
    out.obs.has_rate = true;
    out.obs.cn0_dbhz = cn0;
    out.obs.pr_m = 2.4e7;
    out.obs.rate_mps = 100.0;
    out.obs.lock_ms = 60000;
    return true;
}

}  // namespace

// ------------------------------------------------- addEphemeris, hasEphemeris

TEST(RawGnssMeasStageV9, AnEphemerisDecodedByItsDriverIsFiledAsAnRtcmOneIs)
{
    // The mosaic's driver decodes its SBF navigation blocks itself; the
    // store and the counts must come out as the LC86G's RTCM ones do.
    RawGnssMeasStage rtcm, own;
    auto expectSame = [&]() {
        EXPECT_EQ(own.stats().eph_added, rtcm.stats().eph_added);
        EXPECT_EQ(own.stats().eph_bad, rtcm.stats().eph_bad);
        EXPECT_EQ(own.stats().eph_sats, rtcm.stats().eph_sats);
        EXPECT_EQ(own.ephemerides().size(), rtcm.ephemerides().size());
    };
    std::vector<gps_eph_t> decoded;
    for (int pass = 0; pass < 2; ++pass)   // the second: every one a repeat
        for (int i = 0; i < kGoldenRmEphN; ++i)
        {
            const GoldenPayload& p = kGoldenRmEph[i];
            gps_eph_t e;
            // as onEphemeris decodes it: no epoch yet, so the default week
            ASSERT_TRUE(gnss_raw::decodeEphemeris(p.bytes, static_cast<size_t>(p.len),
                                                  RawGnssMeasStage::Config{}.default_week, e));
            EXPECT_TRUE(rtcm.onEphemeris(p.bytes, static_cast<size_t>(p.len)));
            EXPECT_TRUE(own.addEphemeris(e));
            expectSame();
            if (pass == 0)
                decoded.push_back(e);
        }
    EXPECT_EQ(own.stats().eph_added, static_cast<uint32_t>(kGoldenRmEphN));
    EXPECT_EQ(own.ephemerisSatellites(), kGoldenRmEphN);
    for (const gps_eph_t& e : decoded)
    {
        const gps_eph_t* a = rtcm.ephemerides().select(e.sys, e.prn, e.toe);
        const gps_eph_t* b = own.ephemerides().select(e.sys, e.prn, e.toe);
        ASSERT_NE(a, nullptr);
        ASSERT_NE(b, nullptr);
        EXPECT_EQ(std::memcmp(a, b, sizeof(gps_eph_t)), 0);
        EXPECT_TRUE(own.hasEphemeris(e.sys, e.prn, e.toe - (e.sys == GNSS_SYS_BDS ? BDT_MINUS_GPST : 0.0)));
    }

    // what did not decode is counted bad either way
    EXPECT_FALSE(rtcm.onEphemeris(kGoldenRmEph[0].bytes, 10));
    gps_eph_t none;
    std::memset(&none, 0, sizeof(none));
    EXPECT_FALSE(own.addEphemeris(none));
    expectSame();
    EXPECT_EQ(own.stats().eph_bad, 1u);
}

TEST(RawGnssMeasStageV9, AHealthChangeWithinAnIssueIsTakenFromThen)
{
    // #1791: a driver re-sends an issue whose only change is its health (the
    // PX1105R decodes Galileo's word type 5 on each completion; the mosaic's
    // GALNav, its health the latest received, at a resend). It counts as
    // added, and the satellite is refused, or taken again, from then on.
    RawGnssMeasStage st;
    gps_eph_t e = orbit(GNSS_SYS_GAL, 11, 0.0);
    e.toe = e.toc = 100000.0;
    ASSERT_TRUE(st.addEphemeris(e));
    ASSERT_TRUE(st.hasEphemeris(GNSS_SYS_GAL, 11, 100000.0));
    EXPECT_EQ(st.stats().eph_added, 1u);

    gps_eph_t flagged = e;
    flagged.health = 1;                             // E1-B data validity: working without guarantee
    EXPECT_TRUE(st.addEphemeris(flagged));
    EXPECT_EQ(st.stats().eph_added, 2u);
    EXPECT_FALSE(st.hasEphemeris(GNSS_SYS_GAL, 11, 100000.0));
    EXPECT_TRUE(st.addEphemeris(flagged));          // the same again: filed, not counted
    EXPECT_EQ(st.stats().eph_added, 2u);

    EXPECT_TRUE(st.addEphemeris(e));
    EXPECT_EQ(st.stats().eph_added, 3u);
    EXPECT_TRUE(st.hasEphemeris(GNSS_SYS_GAL, 11, 100000.0));
    EXPECT_EQ(st.ephemerisSatellites(), 1);
}

TEST(RawGnssMeasStageV9, HasEphemerisTakesBeiDouInItsOwnTime)
{
    // BeiDou's ephemerides keep BeiDou time, 14 s behind GPS: asked at a GPS
    // time, the stage looks 14 s earlier, as the builder does.
    RawGnssMeasStage st;
    gps_eph_t bds = orbit(GNSS_SYS_BDS, 23, 0.0);
    bds.toe = bds.toc = 100000.0;                   // BDT
    gps_eph_t gps = orbit(GNSS_SYS_GPS, 5, 0.0);
    gps.toe = gps.toc = 100000.0;                   // GPS time
    ASSERT_TRUE(st.addEphemeris(bds));
    ASSERT_TRUE(st.addEphemeris(gps));
    const double edge = EphemerisStore::kMaxAgeS;
    // 7207 s of GPS time after toe is 7193 s of BeiDou time: still within 2 h
    EXPECT_TRUE(st.hasEphemeris(GNSS_SYS_BDS, 23, 100000.0 + edge + 7.0));
    EXPECT_FALSE(st.hasEphemeris(GNSS_SYS_GPS, 5, 100000.0 + edge + 7.0));
    // and 7190 s before is 7204 s before in BeiDou time: not
    EXPECT_FALSE(st.hasEphemeris(GNSS_SYS_BDS, 23, 100000.0 - edge + 10.0));
    EXPECT_TRUE(st.hasEphemeris(GNSS_SYS_GPS, 5, 100000.0 - edge + 10.0));
    EXPECT_FALSE(st.hasEphemeris(GNSS_SYS_BDS, 24, 100000.0));   // never filed
    EXPECT_FALSE(st.hasEphemeris(GNSS_SYS_GAL, 23, 100000.0));   // the PRN under another system
}

TEST(RawGnssMeasStageV9, HasEphemerisIsWhatTheTrackedCountGoesBy)
{
    // The golden epochs seen with none of the capture's ephemerides, about
    // half of them, and all: the satellites hasEphemeris says have none are
    // the ones see() counts.
    RawGnssMeasStage st;
    const std::vector<TimedRawEpoch> epochs = goldenEpochs();
    int filed = 0;
    bool some = false;
    for (int upto : {0, kGoldenRmEphN / 2, kGoldenRmEphN})
    {
        for (; filed < upto; ++filed)
            ASSERT_TRUE(st.onEphemeris(kGoldenRmEph[filed].bytes, static_cast<size_t>(kGoldenRmEph[filed].len)));
        for (const TimedRawEpoch& e : epochs)
        {
            st.see(e);
            int tracked = 0, no_eph = 0;
            for (int i = 0; i < e.epoch.n; ++i)
            {
                const RawObs& o = e.epoch.obs[i];
                if (!o.has_pr || o.sys > GNSS_SYS_BDS)
                    continue;
                tracked++;
                no_eph += st.hasEphemeris(o.sys, o.prn, e.epoch.tow_s) ? 0 : 1;
            }
            EXPECT_GT(tracked, 0);
            EXPECT_EQ(st.stats().tracked, tracked);
            EXPECT_EQ(st.stats().tracked_no_eph, no_eph) << upto << " filed";
            if (upto == 0)
                EXPECT_EQ(no_eph, tracked);
            some = some || (no_eph > 0 && no_eph < tracked);
        }
    }
    EXPECT_TRUE(some);   // half the ephemerides: some satellites with one, some without
}

// --------------------------------------------------------------- the cap

TEST(RawGnssMeasStageV9, ThirtySatellitesAreBuiltAsSixteenWithFourGpsFirst)
{
    Sky s = sky(30);
    ASSERT_EQ(s.e.epoch.n, 30);
    int n_gps = 0;
    for (int i = 0; i < s.e.epoch.n; ++i)
        n_gps += s.e.epoch.obs[i].sys == GNSS_SYS_GPS ? 1 : 0;
    ASSERT_GE(n_gps, 6);
    // the GPS satellites the weakest: the cap still takes four of them, the
    // strongest four, and fills the rest from the strongest of the others
    for (int i = 0; i < s.e.epoch.n; ++i)
    {
        RawObs& o = s.e.epoch.obs[i];
        o.cn0_dbhz = o.sys == GNSS_SYS_GPS ? 30.0f + i : 40.0f + i * 0.25f;
    }
    RawGnssMeasStage st(capCfg(16));
    addAll(st, s);
    BuiltEpoch b;
    ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
    ASSERT_EQ(b.n, 16);
    EXPECT_EQ(count(b, GNSS_SYS_GPS), 4);
    EXPECT_EQ(st.stats().tracked, 30);               // seen whole
    EXPECT_EQ(st.stats().tracked_no_eph, 0);
    EXPECT_EQ(st.stats().capped_out, 14u);
    // which: the last four GPS (the strongest) and the last twelve others
    std::set<std::pair<int, int>> want;
    for (int i = n_gps - 4; i < n_gps; ++i)
        want.insert({s.e.epoch.obs[i].sys, s.e.epoch.obs[i].prn});
    for (int i = s.e.epoch.n - 12; i < s.e.epoch.n; ++i)
        want.insert({s.e.epoch.obs[i].sys, s.e.epoch.obs[i].prn});
    EXPECT_EQ(sats(b), want);
    // in the epoch's own order
    int last = -1;
    for (int i = 0; i < b.n; ++i)
    {
        int at = -1;
        for (int j = 0; j < s.e.epoch.n; ++j)
            if (s.e.epoch.obs[j].sys == b.meas[i].sys && s.e.epoch.obs[j].prn == b.meas[i].prn)
                at = j;
        EXPECT_GT(at, last);
        last = at;
    }

    // with two GPS satellites, both; with a cap under four, GPS only
    Sky two = sky(30);
    int kept = 0;
    for (int i = 0; i < two.e.epoch.n; ++i)
    {
        RawObs& o = two.e.epoch.obs[i];
        if (o.sys == GNSS_SYS_GPS && kept++ >= 2)
            o.sys = GNSS_SYS_QZS;                    // not a system the filter builds
        o.cn0_dbhz = o.sys == GNSS_SYS_GPS ? 26.0f : 45.0f;
    }
    RawGnssMeasStage st2(capCfg(16));
    addAll(st2, two);
    ASSERT_TRUE(st2.offer(two.e, navAt(kRxLla), b));
    EXPECT_EQ(b.n, 16);
    EXPECT_EQ(count(b, GNSS_SYS_GPS), 2);
    RawGnssMeasStage st3(capCfg(3));
    addAll(st3, s);
    ASSERT_TRUE(st3.offer(s.e, navAt(kRxLla), b));
    EXPECT_EQ(b.n, 3);
    EXPECT_EQ(count(b, GNSS_SYS_GPS), 3);
}

TEST(RawGnssMeasStageV9, TheCapPicksOnlySatellitesTheBuilderWouldBuild)
{
    // A satellite under the C/N0 floor, with no ephemeris or with no
    // pseudorange never takes a place, however strong: the cap's twelve are
    // all built. The tracked count is the whole sky's.
    Sky s = sky(30);
    ASSERT_EQ(s.e.epoch.n, 30);
    RawGnssMeasStage st(capCfg(12));
    for (size_t i = 0; i < s.eph.size(); ++i)
        if (i % 6 != 1)                               // five without an ephemeris
            ASSERT_TRUE(st.addEphemeris(s.eph[i]));
    std::set<std::pair<int, int>> bad;
    for (int i = 0; i < s.e.epoch.n; ++i)
    {
        RawObs& o = s.e.epoch.obs[i];
        o.cn0_dbhz = 50.0f;                           // the strongest, these, unless built
        if (i % 6 == 1)
            bad.insert({o.sys, o.prn});
        else if (i % 6 == 2)
            o.cn0_dbhz = 24.5f;                       // under the floor
        else if (i % 6 == 3)
            o.has_pr = false;
        else
            o.cn0_dbhz = 30.0f + 0.5f * i;
        if (i % 6 == 2 || i % 6 == 3)
            bad.insert({o.sys, o.prn});
    }
    BuiltEpoch b;
    ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
    EXPECT_EQ(b.n, 12);
    for (const auto& k : sats(b))
        EXPECT_EQ(bad.count(k), 0u) << "sys " << k.first << " prn " << k.second;
    EXPECT_EQ(st.stats().tracked, 25);                // with a pseudorange
    EXPECT_EQ(st.stats().tracked_no_eph, 5);          //   and no ephemeris, while capped
    EXPECT_EQ(st.stats().capped_out, 3u);                    // the candidates: 30 less 15; twelve taken
}

TEST(RawGnssMeasStageV9, AnEpochsDopplersInPairsMarkReachesTheBuiltEpoch)
{
    // The mosaic's Dopplers in pairs (TimedRawEpoch::rr_paired): the built
    // epoch carries the mark to the filter, through the cap's picks or not,
    // and an epoch as it came after one in pairs is unmarked again
    for (int cap : {0, 12})
    {
        SCOPED_TRACE(testing::Message() << "cap " << cap);
        Sky s = sky(30);
        RawGnssMeasStage st(capCfg(cap));
        addAll(st, s);
        BuiltEpoch b;
        s.e.rr_paired = 1;
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        EXPECT_EQ(b.rr_paired, 1);
        EXPECT_GT(b.n, 0);
        s.e.rr_paired = 0;
        s.e.epoch.tow_s += 0.1;
        s.e.mcu_us += 100000;
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        EXPECT_EQ(b.rr_paired, 0);
    }
    // and the mark sits in padding: neither struct grew for it (2026-12-05:
    // TimedRawEpoch grew by 200 B for the turn counter's L5-band carriers,
    // n_l5 and l5[12], RollThrough.h; 1960 before)
    static_assert(sizeof(void*) != 8 || sizeof(gnss_raw::TimedRawEpoch) == 2160,
                  "TimedRawEpoch grew: rr_paired was to fit its padding");
}

TEST(RawGnssMeasStageV9, AnUnroundedEpochsDopplersTakeNoStepThroughTheCapOrNot)
{
    // The PX1105R's e5weak frames (RawEpoch::rr_unrounded): the profile's 1 Hz
    // Doppler step joins the sigma of a truncated frame's Dopplers alone. The
    // stage builds the epoch itself or the cap's picks -- a second epoch it
    // fills cell by cell, which has to keep the first's mark -- in the full
    // build and the cheaper one. The PX1105R profile's Doppler numbers, every
    // satellite at 40 dB-Hz: 0.065 m/s as sent, 0.105 rounded to whole hertz.
    const gnss_raw::GnssReceiverProfile p = gnss_raw::px1105rProfile();
    ASSERT_EQ(p.doppler_step_hz, 1.0);
    const double w = std::sqrt(p.rr_white_a * p.rr_white_a + p.rr_white_b * p.rr_white_b * std::pow(10.0, -0.5));
    for (bool lite : {false, true})
        for (int cap : {0, 12, 16})
        {
            SCOPED_TRACE(testing::Message() << (lite ? "the cheaper build" : "the full build") << ", cap " << cap);
            Sky s = sky(30);
            RawGnssMeasStage::Config c = capCfg(cap);
            c.meas.lite = lite;
            c.meas.rr_white_a = p.rr_white_a;
            c.meas.rr_white_b = p.rr_white_b;
            c.meas.rr_scale = p.rr_scale;
            c.meas.doppler_step_hz = p.doppler_step_hz;
            c.meas.rr_relock_sigma = 0.0;      // every signal new here: no relock term in the sigma
            RawGnssMeasStage st(c);
            addAll(st, s);
            // a stock frame's epoch, two e5weak ones, a stock one again: each its own sigma
            const bool marks[4] = {false, true, true, false};
            for (int k = 0; k < 4; ++k)
            {
                SCOPED_TRACE(testing::Message() << "epoch " << k << (marks[k] ? ", unrounded" : ", rounded"));
                s.e.epoch.rr_unrounded = marks[k];
                BuiltEpoch b;
                ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
                ASSERT_EQ(b.n, cap > 0 ? cap : s.e.epoch.n);
                for (int i = 0; i < b.n; ++i)
                {
                    ASSERT_TRUE(b.meas[i].has_rr);
                    const double lam = GNSS_C / (b.meas[i].sys == GNSS_SYS_BDS ? 1561.098e6 : GNSS_FREQ_L1_HZ);
                    const double want = (marks[k] ? w : std::hypot(w, lam / std::sqrt(12.0))) * p.rr_scale;
                    EXPECT_NEAR(b.meas[i].sigma_rr, want, 1e-6) << "sys " << int(b.meas[i].sys);
                }
                s.e.epoch.tow_s += 0.1;
                s.e.mcu_us += 100000;
            }
        }
    // the 40 dB-Hz numbers above, so a change of the profile's shows here
    EXPECT_NEAR(w * p.rr_scale, 0.0650, 5e-4);
    EXPECT_NEAR(std::hypot(w, GNSS_C / GNSS_FREQ_L1_HZ / std::sqrt(12.0)) * p.rr_scale, 0.1050, 5e-4);
}

TEST(RawGnssMeasStageV9, EachIonosphereChoiceIsCountedOnEveryBuiltEpoch)
{
    // The count the FC's height datum watches (pad_datum_iono_policy.h): on
    // the epochs both builds make (the lite one is the receiver profiles'
    // build_lite, offerLite), carried on each so an epoch dropped on its way
    // loses no choice, and not moved in flight, where nothing is chosen
    for (bool lite : {false, true})
    {
        SCOPED_TRACE(testing::Message() << "lite " << lite);
        Sky s = sky(12);
        RawGnssMeasStage::Config c = capCfg(0);
        c.meas.lite = lite;
        RawGnssMeasStage st(c);
        addAll(st, s);
        auto next = [&s]() {
            s.e.epoch.tow_s += 0.1;
            s.e.mcu_us += 100000;
        };
        BuiltEpoch b;
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        EXPECT_EQ(b.iono_choices, 1) << "the first epoch's choice";
        EXPECT_EQ(b.iono_changed, 1);
        next();
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        EXPECT_EQ(b.iono_choices, 1) << "carried";
        EXPECT_EQ(b.iono_changed, 0);
        gnss_raw::ShadowIono io = {};
        io.raw[0] = 14;
        io.gps_day = 9000;
        st.setIono(io);
        next();
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        EXPECT_EQ(b.iono_choices, 2);
        EXPECT_EQ(b.iono_changed, 1);
        gnss_raw::ShadowNav flying = navAt(kRxLla);
        flying.in_flight = 1;
        io.raw[0] = 15;
        st.setIono(io);
        next();
        ASSERT_TRUE(st.offer(s.e, flying, b));
        EXPECT_EQ(b.iono_choices, 2) << "nothing chosen in flight";
        EXPECT_EQ(b.iono_changed, 0);
    }
    // the count sits in padding: the built epoch did not grow for it
    // (2026-12-05: it grew by 200 B for the turn counter's geometry-free
    // carrier, n_gf and gf[12], RollThrough.h; 8128 before)
    static_assert(sizeof(void*) != 8 || sizeof(BuiltEpoch) == 8328,
                  "BuiltEpoch grew: iono_choices was to fit its padding");
}

TEST(RawGnssMeasStageV9, ASatelliteBuiltLastEpochKeepsItsPlaceWithinThreeDb)
{
    Sky s = sky(30);
    ASSERT_EQ(s.e.epoch.n, 30);
    // four GPS satellites well above the rest (the GPS four never change),
    // the other GPS ones below, and the rest spread 0.5 dB apart
    for (int i = 0; i < s.e.epoch.n; ++i)
    {
        RawObs& o = s.e.epoch.obs[i];
        o.cn0_dbhz = o.sys == GNSS_SYS_GPS ? (i < 4 ? 49.0f : 26.0f) : 30.0f + 0.5f * i;
    }
    RawGnssMeasStage st(capCfg(8));
    addAll(st, s);
    BuiltEpoch b;
    ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
    ASSERT_EQ(b.n, 8);
    // the weakest of the four non-GPS picks, and the strongest left out
    const RawObs& in_last = s.e.epoch.obs[s.e.epoch.n - 4];
    const RawObs& out_first = s.e.epoch.obs[s.e.epoch.n - 5];
    const std::pair<int, int> held{in_last.sys, in_last.prn}, waiting{out_first.sys, out_first.prn};
    ASSERT_EQ(sats(b).count(held), 1u);
    ASSERT_EQ(sats(b).count(waiting), 0u);

    // the waiting one 2.5 dB stronger than the held one: not enough
    TimedRawEpoch e = s.e;
    e.epoch.tow_s += 0.1;
    e.mcu_us += 100000;
    find(e, waiting.first, waiting.second)->cn0_dbhz = in_last.cn0_dbhz + 2.5f;
    ASSERT_TRUE(st.offer(e, navAt(kRxLla), b));
    EXPECT_EQ(sats(b).count(held), 1u);
    EXPECT_EQ(sats(b).count(waiting), 0u);
    // 3.5 dB: it takes the place
    e.epoch.tow_s += 0.1;
    e.mcu_us += 100000;
    find(e, waiting.first, waiting.second)->cn0_dbhz = in_last.cn0_dbhz + 3.5f;
    ASSERT_TRUE(st.offer(e, navAt(kRxLla), b));
    EXPECT_EQ(sats(b).count(held), 0u);
    EXPECT_EQ(sats(b).count(waiting), 1u);
    // and now it is the one held: 2.5 dB under the one it replaced, it stays
    e.epoch.tow_s += 0.1;
    e.mcu_us += 100000;
    find(e, waiting.first, waiting.second)->cn0_dbhz = in_last.cn0_dbhz - 2.5f;
    ASSERT_TRUE(st.offer(e, navAt(kRxLla), b));
    EXPECT_EQ(sats(b).count(waiting), 1u);
    EXPECT_EQ(sats(b).count(held), 0u);
}

TEST(RawGnssMeasStageV9, TiesGoToTheLowerSystemThenTheLowerPrnInAnyOrder)
{
    // Every satellite at the same C/N0: four GPS by PRN, then GPS, Galileo,
    // BeiDou by PRN -- whatever order the receiver lists them in.
    Sky s = sky(30);
    ASSERT_EQ(s.e.epoch.n, 30);
    std::vector<std::pair<int, int>> all;
    for (int i = 0; i < s.e.epoch.n; ++i)
        all.push_back({s.e.epoch.obs[i].sys, s.e.epoch.obs[i].prn});   // already by system, then PRN
    const std::set<std::pair<int, int>> want(all.begin(), all.begin() + 12);
    for (int order = 0; order < 3; ++order)
    {
        TimedRawEpoch e = s.e;
        if (order == 1)
            for (int i = 0; i < e.epoch.n / 2; ++i)
                std::swap(e.epoch.obs[i], e.epoch.obs[e.epoch.n - 1 - i]);   // reversed
        if (order == 2)
            for (int i = 0; i + 7 < e.epoch.n; i += 3)
                std::swap(e.epoch.obs[i], e.epoch.obs[i + 7]);               // shuffled
        RawGnssMeasStage st(capCfg(12));
        addAll(st, s);
        BuiltEpoch b;
        ASSERT_TRUE(st.offer(e, navAt(kRxLla), b));
        EXPECT_EQ(sats(b), want) << "order " << order;
        // the epoch's own order kept
        int k = 0;
        for (int i = 0; i < e.epoch.n && k < b.n; ++i)
            if (e.epoch.obs[i].sys == b.meas[k].sys && e.epoch.obs[i].prn == b.meas[k].prn)
                ++k;
        EXPECT_EQ(k, b.n) << "order " << order;
    }
}

TEST(RawGnssMeasStageV9, ACapAboveTheSkyBuildsWhatNoCapBuilds)
{
    // The LC86G's golden epochs and a synthetic sky: a cap of 48 leaves
    // nothing out, and the built epochs are today's, field for field.
    auto expectSame = [](const BuiltEpoch& a, const BuiltEpoch& b) {
        ASSERT_EQ(a.n, b.n);
        EXPECT_EQ(a.mcu_us, b.mcu_us);
        EXPECT_EQ(a.tow_s, b.tow_s);
        EXPECT_EQ(a.gps_week, b.gps_week);
        EXPECT_EQ(a.use_broadcast, b.use_broadcast);
        EXPECT_EQ(a.iono_changed, b.iono_changed);
        for (int k = 0; k < 3; ++k)
            EXPECT_EQ(a.r_approx[k], b.r_approx[k]);
        for (int i = 0; i < a.n; ++i)
        {
            EXPECT_EQ(std::memcmp(&a.meas[i], &b.meas[i], sizeof(a.meas[i])), 0) << "meas " << i;
            EXPECT_EQ(a.lock_age_s[i], b.lock_age_s[i]);
        }
    };
    {
        RawGnssMeasStage off, cap{[] {
            RawGnssMeasStage::Config c;
            c.sat_cap = 48;
            return c;
        }()};
        for (int i = 0; i < kGoldenRmEphN; ++i)
        {
            off.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
            cap.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        }
        std::vector<TimedRawEpoch> epochs = goldenEpochs();
        ASSERT_EQ(epochs.size(), 2u);
        for (const TimedRawEpoch& e : epochs)
        {
            BuiltEpoch a, b;
            ASSERT_TRUE(off.offer(e, goldenNav(), a));
            ASSERT_TRUE(cap.offer(e, goldenNav(), b));
            EXPECT_GE(a.n, 7);
            expectSame(a, b);
        }
        EXPECT_EQ(cap.stats().capped_out, 0u);
        const gnss_raw::ShadowMeasStats& x = off.stats();
        const gnss_raw::ShadowMeasStats& y = cap.stats();
        EXPECT_EQ(x.epochs, y.epochs);
        EXPECT_EQ(x.built, y.built);
        EXPECT_EQ(x.eph_added, y.eph_added);
        EXPECT_EQ(x.eph_sats, y.eph_sats);
        EXPECT_EQ(x.tracked, y.tracked);
        EXPECT_EQ(x.tracked_no_eph, y.tracked_no_eph);
    }
    {
        RawGnssMeasStage off(capCfg(0)), cap(capCfg(48));
        for (int k = 0; k < 20; ++k)                  // two seconds at 10 Hz
        {
            Sky s = sky(40, kTow0 + 0.1 * k);
            s.e.mcu_us = kT0 + 100000LL * k;
            if (k == 0)
            {
                addAll(off, s);
                addAll(cap, s);
            }
            BuiltEpoch a, b;
            ASSERT_TRUE(off.offer(s.e, navAt(kRxLla), a));
            ASSERT_TRUE(cap.offer(s.e, navAt(kRxLla), b));
            EXPECT_EQ(a.n, s.e.epoch.n);
            expectSame(a, b);
        }
    }
}

TEST(RawGnssMeasStageV9, ASatelliteLeftOutKeepsItsLockAge)
{
    // Four seconds at 10 Hz with the mosaic's 0.5 s relock gap and a cap of
    // 16 over 30 satellites: the GPS four always in, and the other two
    // groups' strengths swapped every second, so each of them is left out a
    // second at a time -- twice the relock gap. Every satellite's lock age
    // runs on from the first epoch all the same: it is the uncapped stage's,
    // and nothing is built as a relock.
    RawGnssMeasStage::Config c = capCfg(16);
    c.meas.relock_gap_s = 0.5;
    RawGnssMeasStage::Config c0 = c;
    c0.sat_cap = 0;
    RawGnssMeasStage st(c), ref(c0), naive(c0);
    Sky s0 = sky(30);
    ASSERT_EQ(s0.e.epoch.n, 30);
    addAll(st, s0);
    addAll(ref, s0);
    addAll(naive, s0);
    std::vector<std::pair<int, int>> others;
    for (int i = 0; i < s0.e.epoch.n; ++i)
        if (s0.e.epoch.obs[i].sys != GNSS_SYS_GPS)
            others.push_back({s0.e.epoch.obs[i].sys, s0.e.epoch.obs[i].prn});
    std::set<std::pair<int, int>> ever_out_and_back;
    std::set<std::pair<int, int>> was_out;
    bool naive_relocked = false;
    for (int k = 0; k <= 40; ++k)
    {
        const double tow = kTow0 + 0.1 * k;
        Sky s = sky(30, tow);
        s.e.mcu_us = kT0 + 100000LL * k;
        const bool even = (k / 10) % 2 == 0;
        int g = 0;
        for (int i = 0; i < s.e.epoch.n; ++i)
        {
            RawObs& o = s.e.epoch.obs[i];
            if (o.sys == GNSS_SYS_GPS)
                o.cn0_dbhz = i < 4 ? 48.0f : 30.0f;
            else
                o.cn0_dbhz = ((g++ % 2 == 0) == even) ? 46.0f : 36.0f;
        }
        BuiltEpoch b, r, nb;
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        ASSERT_TRUE(ref.offer(s.e, navAt(kRxLla), r));
        ASSERT_EQ(b.n, 16);
        EXPECT_EQ(count(b, GNSS_SYS_GPS), 4);
        const std::set<std::pair<int, int>> picked = sats(b);
        for (const auto& sat : others)
        {
            if (picked.count(sat) == 0)
                was_out.insert(sat);
            else if (was_out.count(sat) != 0)
                ever_out_and_back.insert(sat);
        }
        for (int i = 0; i < b.n; ++i)
        {
            EXPECT_NEAR(b.lock_age_s[i], tow - kTow0, 1e-9);
            int j = 0;
            while (j < r.n && !(r.meas[j].sys == b.meas[i].sys && r.meas[j].prn == b.meas[i].prn))
                ++j;
            ASSERT_LT(j, r.n);
            EXPECT_EQ(b.lock_age_s[i], r.lock_age_s[j]);
            EXPECT_EQ(b.meas[i].sigma_pr_corr, r.meas[j].sigma_pr_corr);   // the relock term decays as the reference's
            EXPECT_EQ(b.meas[i].sigma_rr, r.meas[j].sigma_rr);
        }
        // what a stage shown only the picks would make of it: relocks
        TimedRawEpoch only = s.e;
        only.epoch.n = 0;
        for (int i = 0; i < s.e.epoch.n; ++i)
            if (picked.count({s.e.epoch.obs[i].sys, s.e.epoch.obs[i].prn}) != 0)
                only.epoch.obs[only.epoch.n++] = s.e.epoch.obs[i];
        ASSERT_TRUE(naive.offer(only, navAt(kRxLla), nb));
        for (int i = 0; i < nb.n; ++i)
            naive_relocked = naive_relocked || nb.lock_age_s[i] < tow - kTow0 - 0.5;
    }
    EXPECT_GE(ever_out_and_back.size(), 10u);   // left out a second and back, more than once over
    EXPECT_TRUE(naive_relocked);                // the test can tell
    EXPECT_EQ(st.stats().tracked, 30);
}

TEST(RawGnssMeasStageV9, AStrongPickUnderTheMaskGivesUpItsPlace)
{
    // The cap cannot tell elevations; the build drops a satellite under the
    // 3 deg mask. One there, the strongest in the sky and a GPS one, is
    // picked once, dropped, and from then on picked last -- not among the
    // GPS ones either -- so every epoch after builds the cap's eight. It is
    // tried again kCapMaskRetryS later, and once it has risen it is built
    // and keeps its place.
    static_assert(RawGnssMeasStage::kCapMaskRetryS == 10.0, "the epochs below are 10 s apart");
    LowSat low;
    ASSERT_TRUE(lowGps(50.0f, 20.0, low));
    const std::pair<int, int> lo{GNSS_SYS_GPS, low.obs.prn};
    RawGnssMeasStage st(capCfg(8));
    int held = 0;
    for (int k = 0; k <= 210; ++k)
    {
        const double tow = kTow0 + k / 10.0;
        Sky s = sky(30, tow);
        ASSERT_EQ(s.e.epoch.n, 30);
        s.e.mcu_us = kT0 + 100000LL * k;
        // three GPS satellites besides it: GPS-first then has only those
        int g = 0;
        for (int i = 0; i < s.e.epoch.n; ++i)
            if (s.e.epoch.obs[i].sys == GNSS_SYS_GPS && g++ >= 3)
                s.e.epoch.obs[i].sys = GNSS_SYS_QZS;
        s.e.epoch.obs[s.e.epoch.n++] = low.obs;
        if (k == 0)
        {
            addAll(st, s);
            ASSERT_TRUE(st.addEphemeris(low.eph));
        }
        if (k == 151)
            ASSERT_TRUE(st.addEphemeris(low.risen));   // from 15 s it is placed up
        int cand = 0;                                  // with an ephemeris, not QZSS: all 40 dB-Hz but it
        for (int i = 0; i < s.e.epoch.n; ++i)
            cand += s.e.epoch.obs[i].sys <= GNSS_SYS_BDS
                        && st.hasEphemeris(s.e.epoch.obs[i].sys, s.e.epoch.obs[i].prn, tow)
                        ? 1
                        : 0;
        ASSERT_GT(cand, 20);
        const uint32_t out0 = st.stats().capped_out;
        BuiltEpoch b;
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        const bool in = sats(b).count(lo) != 0;
        const int left = static_cast<int>(st.stats().capped_out - out0);
        if (k == 0 || k == 100)
        {
            // picked (the first time, and tried again 10 s on), not built
            EXPECT_EQ(b.n, 7) << "epoch " << k;
            EXPECT_EQ(count(b, GNSS_SYS_GPS), 3) << "epoch " << k;
            EXPECT_EQ(left, cand - 8) << "epoch " << k;
        }
        else if (k < 200)
        {
            EXPECT_EQ(b.n, 8) << "epoch " << k;
            EXPECT_FALSE(in) << "epoch " << k;
            EXPECT_EQ(count(b, GNSS_SYS_GPS), 3) << "epoch " << k;
            EXPECT_EQ(left, cand - 1 - 8) << "epoch " << k;   // it is not counted: not buildable
        }
        else
        {
            // risen: picked when tried again at 20 s, built, and held
            EXPECT_EQ(b.n, 8) << "epoch " << k;
            EXPECT_TRUE(in) << "epoch " << k;
            EXPECT_EQ(count(b, GNSS_SYS_GPS), 4) << "epoch " << k;
            held += in ? 1 : 0;
        }
    }
    EXPECT_EQ(held, 11);
}

TEST(RawGnssMeasStageV9, APickUnderTheMaskIsTakenLastWhereThereIsRoom)
{
    // Picked last, not left out: with fewer satellites than the cap, the one
    // under the mask still takes a place no other wants, every epoch, and is
    // built the first epoch it has risen -- not kCapMaskRetryS later. No
    // satellite that could be built is ever left out.
    LowSat low;
    ASSERT_TRUE(lowGps(50.0f, 0.25, low));
    const std::pair<int, int> lo{GNSS_SYS_GPS, low.obs.prn};
    RawGnssMeasStage st(capCfg(16));
    for (int k = 0; k < 6; ++k)
    {
        Sky s = sky(10, kTow0 + k / 10.0);
        ASSERT_EQ(s.e.epoch.n, 10);
        s.e.mcu_us = kT0 + 100000LL * k;
        s.e.epoch.obs[s.e.epoch.n++] = low.obs;
        if (k == 0)
        {
            addAll(st, s);
            ASSERT_TRUE(st.addEphemeris(low.eph));
        }
        if (k == 3)
            ASSERT_TRUE(st.addEphemeris(low.risen));   // from 0.3 s it is placed up
        BuiltEpoch b;
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        EXPECT_EQ(b.n, k >= 3 ? 11 : 10) << "epoch " << k;
        EXPECT_EQ(sats(b).count(lo), k >= 3 ? 1u : 0u) << "epoch " << k;
    }
    EXPECT_EQ(st.stats().capped_out, 0u);
}

// ------------------------------------------------------------ the row budget
// Config::row_cap, the Beetle V3's: the L1 band's rows picked as with no L5
// band at all, the L5 band's filling what is left of the budget.

namespace
{

RawGnssMeasStage::Config budgetCfg(int cap, int rows, bool lite = false)
{
    RawGnssMeasStage::Config c = capCfg(cap);
    for (int s = 0; s < 3; ++s)
        c.meas.sig_l5[s].cn0_min_pr = c.meas.sig_l5[s].cn0_min_rr = 25.0f;
    c.row_cap = rows;
    c.meas.lite = lite;
    return c;
}

// e with an L5-band observation behind it for each of its L1-band ones, as
// the PX1105R's epochs carry them
void addL5(TimedRawEpoch& e, float cn0)
{
    const int n = e.epoch.n;
    for (int i = 0; i < n && e.epoch.n < RawEpoch::kMaxObs; ++i)
    {
        RawObs o = e.epoch.obs[i];
        o.band = gnss_raw::kBandL5;
        o.cn0_dbhz = cn0;
        o.rate_mps += 0.25;                 // not its L1-band row's
        e.epoch.obs[e.epoch.n++] = o;
    }
}

RawObs* findBand(TimedRawEpoch& e, int sys, int prn, int band)
{
    for (int i = 0; i < e.epoch.n; ++i)
        if (e.epoch.obs[i].sys == sys && e.epoch.obs[i].prn == prn && e.epoch.obs[i].band == band)
            return &e.epoch.obs[i];
    return nullptr;
}

void drop(TimedRawEpoch& e, int i)
{
    for (int k = i + 1; k < e.epoch.n; ++k)
        e.epoch.obs[k - 1] = e.epoch.obs[k];
    e.epoch.n--;
}

std::vector<gnss_raw::RawMeas> rowsOf(const BuiltEpoch& b, int band)
{
    std::vector<gnss_raw::RawMeas> out;
    for (int i = 0; i < b.n; ++i)
        if (b.meas[i].band == band)
            out.push_back(b.meas[i]);
    return out;
}

void expectSameRow(const gnss_raw::RawMeas& a, const gnss_raw::RawMeas& b)
{
    EXPECT_EQ(a.sys, b.sys);
    EXPECT_EQ(a.prn, b.prn);
    EXPECT_EQ(a.has_pr, b.has_pr);
    EXPECT_EQ(a.has_rr, b.has_rr);
    EXPECT_EQ(a.sigma_pr, b.sigma_pr);
    EXPECT_EQ(a.sigma_rr, b.sigma_rr);
    EXPECT_EQ(a.pr, b.pr);
    EXPECT_EQ(a.rr, b.rr);
    for (int k = 0; k < 3; ++k)
    {
        EXPECT_EQ(a.sat_pos[k], b.sat_pos[k]);
        EXPECT_EQ(a.sat_vel[k], b.sat_vel[k]);
    }
}

}  // namespace

TEST(RawGnssRowBudget, TheL1BandsRowsAreThoseOfAReceiverWithNoL5Band)
{
    // 500 epochs, six ways, of a sky whose C/N0s wander and whose satellites come and
    // go on either band, one of them under the mask and risen half way: the
    // budget's stage builds, epoch by epoch, the L1-band rows a stage given
    // the L1 band alone does, and fills to its budget wherever the L5 band
    // has a row to fill with.
    LowSat low;
    ASSERT_TRUE(lowGps(44.0f, 150.0, low));
    for (const bool lite : {false, true})
        for (const int rows : {12, 16, 24})
        {
            SCOPED_TRACE(rows + (lite ? 1000 : 0));
            std::mt19937 rng(7);
            std::normal_distribution<float> walk(0.0f, 0.7f);
            std::uniform_real_distribution<float> u(0.0f, 1.0f);
            // each satellite's orbit solved every epoch: kept over a few
            // seconds, as flown, an L5-band row could have it solved at
            // another moment, a millimetre's difference. (The flown build's
            // solves a few an epoch after a gap: AfterAGapTheL1Bands... below)
            RawGnssMeasStage::Config cb = budgetCfg(12, rows, lite), c1 = budgetCfg(12, 0, lite);
            cb.meas.sat_refresh_s = c1.meas.sat_refresh_s = 0.0;
            RawGnssMeasStage both(cb), l1(c1);
            float cn0[2][GNSS_SYS_COUNT][64];
            for (auto& band : cn0)
                for (auto& sys : band)
                    for (float& c : sys)
                        c = 32.0f + 14.0f * u(rng);
            int filled = 0, short_l1 = 0, l5_only = 0, over = 0;
            for (int k = 0; k < 500; ++k)
            {
                const double tow = kTow0 + 0.6 * k;
                Sky s = sky(18, tow);
                s.e.mcu_us = kT0 + 600000LL * k;
                s.e.epoch.obs[s.e.epoch.n++] = low.obs;
                addL5(s.e, 40.0f);
                if (k == 0)
                {
                    addAll(both, s);
                    addAll(l1, s);
                    ASSERT_TRUE(both.addEphemeris(low.eph));
                    ASSERT_TRUE(l1.addEphemeris(low.eph));
                }
                if (k == 250)
                {
                    ASSERT_TRUE(both.addEphemeris(low.risen));
                    ASSERT_TRUE(l1.addEphemeris(low.risen));
                }
                // every third stretch the L1 band is nearly gone, as in a boost
                const float lost_l1 = (k / 40) % 3 == 2 ? 0.7f : 0.1f;
                for (int i = s.e.epoch.n - 1; i >= 0; --i)
                {
                    RawObs& o = s.e.epoch.obs[i];
                    const bool on_l5 = o.band == gnss_raw::kBandL5;
                    float& c = cn0[on_l5 ? 1 : 0][o.sys][o.prn];
                    c = std::min(50.0f, std::max(20.0f, c + walk(rng)));
                    o.cn0_dbhz = c;
                    if (u(rng) < (on_l5 ? 0.2f : lost_l1))
                        drop(s.e, i);
                }
                TimedRawEpoch alone = s.e;
                for (int i = alone.epoch.n - 1; i >= 0; --i)
                    if (alone.epoch.obs[i].band == gnss_raw::kBandL5)
                        drop(alone, i);
                BuiltEpoch b, a;
                const uint32_t left0 = both.stats().l5_left_out;
                const bool ok = both.offer(s.e, navAt(kRxLla), b), ok1 = l1.offer(alone, navAt(kRxLla), a);
                if (!ok1)
                    a.n = 0;
                if (!ok)
                    b.n = 0;
                const auto got = rowsOf(b, gnss_raw::kBandL1), want = rowsOf(a, gnss_raw::kBandL1);
                ASSERT_EQ(got.size(), want.size()) << "epoch " << k;
                for (size_t i = 0; i < got.size(); ++i)
                    expectSameRow(got[i], want[i]);
                const auto fill = rowsOf(b, gnss_raw::kBandL5);
                // one more in the epoch the low satellite is found risen: taken for one the build would drop
                ASSERT_LE(b.n, rows + 1) << "epoch " << k;
                over += b.n > rows ? 1 : 0;
                if (both.stats().l5_left_out > left0 && k > 0 && !fill.empty())
                    // left some out: the budget was reached (but for a pick tried again under the mask, and dropped)
                    EXPECT_GE(b.n, rows - 2) << "epoch " << k;
                filled += static_cast<int>(fill.size());
                short_l1 += got.size() < 12 && !fill.empty() ? 1 : 0;
                for (const gnss_raw::RawMeas& m : fill)
                {
                    // of a satellite built on the L1 band too, or with no L1-band row to build
                    const RawObs* o1 = findBand(s.e, m.sys, m.prn, gnss_raw::kBandL1);
                    l5_only += o1 == nullptr ? 1 : 0;
                    bool built = false;
                    for (const gnss_raw::RawMeas& g : got)
                        built = built || (g.sys == m.sys && g.prn == m.prn);
                    EXPECT_TRUE(built || o1 == nullptr || o1->cn0_dbhz < 25.0f) << "epoch " << k;
                }
                ASSERT_FALSE(HasFailure()) << "epoch " << k;
            }
            EXPECT_LE(over, 1);
            EXPECT_GT(filled, 500);
            EXPECT_GT(short_l1, 100);
            EXPECT_GT(l5_only, 100);
            EXPECT_GT(both.stats().l5_left_out, 100u);
        }
}

TEST(RawGnssRowBudget, SatellitesLostOnTheL1BandComeFirstThenThePickedOnesSecondBand)
{
    // eight satellites on both bands, the L1 band of three of them gone: a
    // budget of 9 takes the five L1-band rows, the three satellites' L5-band
    // rows though they are the weakest, then the strongest second band
    Sky s = sky(8);
    ASSERT_EQ(s.e.epoch.n, 8);
    addL5(s.e, 40.0f);
    std::vector<std::pair<int, int>> id;
    for (int i = 0; i < 8; ++i)
        id.push_back({s.e.epoch.obs[i].sys, s.e.epoch.obs[i].prn});
    for (int i = 0; i < 3; ++i)
        findBand(s.e, id[i].first, id[i].second, gnss_raw::kBandL5)->cn0_dbhz = 28.0f;
    findBand(s.e, id[6].first, id[6].second, gnss_raw::kBandL5)->cn0_dbhz = 45.0f;
    for (int i = 2; i >= 0; --i)
        drop(s.e, i);
    RawGnssMeasStage st(budgetCfg(12, 9));
    addAll(st, s);
    BuiltEpoch b;
    ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
    EXPECT_EQ(b.n, 9);
    EXPECT_EQ(rowsOf(b, gnss_raw::kBandL1).size(), 5u);
    std::set<std::pair<int, int>> l5;
    for (const gnss_raw::RawMeas& m : rowsOf(b, gnss_raw::kBandL5))
        l5.insert({m.sys, m.prn});
    EXPECT_EQ(l5, (std::set<std::pair<int, int>>{id[0], id[1], id[2], id[6]}));
    EXPECT_EQ(st.stats().l5_rows, 4u);
    EXPECT_EQ(st.stats().l5_left_out, 4u);   // the other four picked satellites' second band
    EXPECT_EQ(st.stats().capped_out, 0u);    // and no satellite left out
}

TEST(RawGnssRowBudget, AFullL1BandLeavesTheL5BandNoRow)
{
    // more satellites on the L1 band than the cap, the L5 band's rows the
    // stronger, those of the satellites the cap leaves out (the last eight:
    // a tie goes to the lower system, then the lower PRN) the strongest of
    // all: none of them takes a place, and none is in the build of a
    // satellite the cap left out
    Sky s = sky(20);
    ASSERT_EQ(s.e.epoch.n, 20);
    addL5(s.e, 46.0f);
    for (int i = 32; i < 40; ++i)
        s.e.epoch.obs[i].cn0_dbhz = 52.0f;
    for (const int rows : {12, 14})
    {
        RawGnssMeasStage st(budgetCfg(12, rows));
        addAll(st, s);
        BuiltEpoch b;
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        EXPECT_EQ(b.n, rows);
        const auto l1 = rowsOf(b, gnss_raw::kBandL1), l5 = rowsOf(b, gnss_raw::kBandL5);
        EXPECT_EQ(l1.size(), 12u);
        EXPECT_EQ(l5.size(), static_cast<size_t>(rows - 12));
        for (const gnss_raw::RawMeas& m : l5)
        {
            bool picked = false;
            for (const gnss_raw::RawMeas& o : l1)
                picked = picked || (o.sys == m.sys && o.prn == m.prn);
            EXPECT_TRUE(picked);
        }
        EXPECT_EQ(st.stats().capped_out, 8u);
        EXPECT_EQ(st.stats().tracked, 20);
    }
}

TEST(RawGnssRowBudget, APlaceIsNotForARowWithNothingToFuse)
{
    // Ten L1-band rows and four places. The strongest L5-band row has lost
    // its Doppler (its pair's other half slipped) and has at most its own
    // code; the next one's code was moved onto the L1 band's (CodeBridge.h);
    // the third has a Doppler; the rest have one under the Doppler's C/N0
    // floor. The second and the third go in, and none is counted left out.
    Sky s = sky(10);
    ASSERT_EQ(s.e.epoch.n, 10);
    addL5(s.e, 40.0f);
    RawObs* o = s.e.epoch.obs + 10;
    o[0].cn0_dbhz = 50.0f;
    o[0].has_rate = false;
    o[2].cn0_dbhz = 49.0f;
    o[2].has_rate = false;
    o[2].pr_l1 = true;
    o[5].cn0_dbhz = 48.0f;
    RawGnssMeasStage::Config c = budgetCfg(12, 14);
    for (auto& sig : c.meas.sig_l5)
        sig.cn0_min_rr = 45.0f;
    RawGnssMeasStage st(c);
    addAll(st, s);
    BuiltEpoch b;
    ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
    EXPECT_EQ(rowsOf(b, gnss_raw::kBandL1).size(), 10u);
    std::set<std::pair<int, int>> l5;
    for (const gnss_raw::RawMeas& m : rowsOf(b, gnss_raw::kBandL5))
        l5.insert({m.sys, m.prn});
    EXPECT_EQ(l5, (std::set<std::pair<int, int>>{{o[2].sys, o[2].prn}, {o[5].sys, o[5].prn}}));
    EXPECT_EQ(st.stats().l5_rows, 2u);
    EXPECT_EQ(st.stats().l5_left_out, 0u);
}

TEST(RawGnssRowBudget, BothBandsDopplersLoseTheTropospheresRateInAClimb)
{
    // the Beetle V3's stage (12 satellites, 12 rows, the cheaper build) with
    // the troposphere's rate on (Config::tropo_rate): up or down, every row's
    // Doppler, the L5 band's as the L1 band's, loses the zenith delay's rate
    // over the sine of its own satellite's elevation, and no code moves. Off,
    // the same climb changes nothing.
    Sky s = sky(6);
    ASSERT_EQ(s.e.epoch.n, 6);
    addL5(s.e, 40.0f);
    const double lla[3] = {kRxLla[0], kRxLla[1], 300.0};
    double r[3];
    geo_to_ecef(lla[0], lla[1], lla[2], r);
    for (const bool on : {true, false})
        for (const float up : {600.0f, 100.0f, -30.0f})
        {
            SCOPED_TRACE(testing::Message() << (on ? "on, " : "off, ") << up << " m/s up");
            RawGnssMeasStage::Config c = budgetCfg(12, 12, true);
            c.meas.tropo_rate = on;
            RawGnssMeasStage climbing(c), still(c);
            addAll(climbing, s);
            addAll(still, s);
            gnss_raw::ShadowNav nav = navAt(lla);
            nav.vel_ned[2] = -up;
            BuiltEpoch a, b;
            ASSERT_TRUE(climbing.offer(s.e, nav, a));
            ASSERT_TRUE(still.offer(s.e, navAt(lla), b));
            ASSERT_EQ(a.n, 12);
            ASSERT_EQ(b.n, 12);
            EXPECT_EQ(rowsOf(a, gnss_raw::kBandL1).size(), 6u);
            EXPECT_EQ(rowsOf(a, gnss_raw::kBandL5).size(), 6u);
            const double rate_z = tropo_zenith_gradient(lla[0], lla[2]) * up;   // up, the delay thins
            for (int i = 0; i < a.n; ++i)
            {
                const gnss_raw::RawMeas& m = a.meas[i];
                SCOPED_TRACE(testing::Message() << "sat " << int(m.sys) << ":" << int(m.prn) << " band " << int(m.band));
                double los[3], az = 0.0, el = 0.0;
                for (int k = 0; k < 3; ++k)
                    los[k] = m.sat_pos[k] - r[k];
                gnss_az_el(lla[0], lla[1], los, &az, &el);
                const double want = on ? -rate_z / std::sin(el) : 0.0;
                ASSERT_TRUE(m.has_rr);
                EXPECT_NEAR(m.rr - b.meas[i].rr, want, 1e-3 * std::fabs(want) + 1e-9);
                EXPECT_EQ(m.pr, b.meas[i].pr);
            }
        }
}

TEST(RawGnssRowBudget, AfterAGapTheL1BandsOrbitsAreSolvedFirst)
{
    // the flown build: orbits kept 5 s, four solved an epoch once the filter
    // has its clock. Six seconds with no sky, then four GPS satellites back
    // on the L5 band alone beside eight others on the L1 band: the solves go
    // to the L1 band's, epoch by epoch as with no L5 band.
    RawGnssMeasStage both(budgetCfg(12, 12, true)), l1(budgetCfg(12, 0, true));
    gnss_raw::ShadowNav nav = navAt(kRxLla);
    nav.clock = 1;
    for (int k = 0; k < 40; ++k)
    {
        const bool back = k >= 20;
        const double tow = kTow0 + 0.1 * k + (back ? 6.0 : 0.0);
        Sky s = sky(40, tow);
        int gps = 0, other = 0;
        for (int i = 0; i < s.e.epoch.n;)
        {
            const bool g = s.e.epoch.obs[i].sys == GNSS_SYS_GPS;
            if (++(g ? gps : other) > (g ? 4 : 8))
                drop(s.e, i);
            else
                ++i;
        }
        ASSERT_EQ(s.e.epoch.n, 12);
        s.e.mcu_us = kT0 + static_cast<int64_t>(std::llround((tow - kTow0) * 1.0e6));
        if (k == 0)
        {
            addAll(both, s);
            addAll(l1, s);
        }
        TimedRawEpoch alone = s.e;
        if (back)
            for (int i = 11; i >= 0; --i)
                if (s.e.epoch.obs[i].sys == GNSS_SYS_GPS)
                {
                    s.e.epoch.obs[i].band = gnss_raw::kBandL5;
                    s.e.epoch.obs[i].cn0_dbhz = 45.0f;
                    drop(alone, i);
                }
        BuiltEpoch b, a;
        ASSERT_TRUE(both.offer(s.e, nav, b));
        ASSERT_TRUE(l1.offer(alone, nav, a));
        const auto got = rowsOf(b, gnss_raw::kBandL1);
        ASSERT_EQ(got.size(), static_cast<size_t>(a.n)) << "epoch " << k;
        for (int i = 0; i < a.n; ++i)
        {
            EXPECT_EQ(got[i].sys, a.meas[i].sys);
            EXPECT_EQ(got[i].prn, a.meas[i].prn);
        }
        if (k == 20)
            EXPECT_EQ(got.size(), 4u);      // held to four solves, or the test shows nothing
        if (k == 39)
            EXPECT_EQ(b.n, 12);
    }
}

TEST(RawGnssRowBudget, TheDelayBetweenTheBandsIsNotTakenFromTwoOrThreeSatellites)
{
    // Own-band L5 codes (enableL5Ranges) 30 m behind the L1 band's, one
    // satellite's 14 m further off. Two or three pairs fit beside ten or nine
    // L1-band rows: the middle of two would be 7 m wrong and let the bad one
    // through, so no epoch adds to the delay and no such code is fused. With
    // four pairs beside eight rows it is measured, and the bad one refused.
    const double kDelay = 30.0;
    for (const int n_l1 : {10, 9, 8})
    {
        SCOPED_TRACE(n_l1);
        RawGnssMeasStage::Config c = budgetCfg(12, 12);
        gnss_raw::enableL5Ranges(c.meas.sig_l5);
        c.meas.own_code_without_iono = true;
        RawGnssMeasStage st(c);
        int fused = 0;
        double worst = 0.0;
        for (int k = 0; k < 120; ++k)
        {
            Sky s = sky(40, kTow0 + 0.1 * k);
            int gps = 0;
            for (int i = 0; i < s.e.epoch.n;)
            {
                gps += s.e.epoch.obs[i].sys == GNSS_SYS_GPS ? 1 : 0;
                if (i >= n_l1)
                    drop(s.e, i);
                else
                    ++i;
            }
            ASSERT_GE(gps, 4);
            s.e.mcu_us = kT0 + 100000LL * k;
            if (k == 0)
                addAll(st, s);
            for (int i = 0; i < 4; ++i)
            {
                RawObs o = s.e.epoch.obs[i];
                ASSERT_EQ(o.sys, GNSS_SYS_GPS);
                o.band = gnss_raw::kBandL5;
                o.pr_m += kDelay + (i == 0 ? 14.0 : 0.0);
                s.e.epoch.obs[s.e.epoch.n++] = o;
            }
            BuiltEpoch b;
            ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
            ASSERT_EQ(rowsOf(b, gnss_raw::kBandL1).size(), static_cast<size_t>(n_l1));
            for (const gnss_raw::RawMeas& m : rowsOf(b, gnss_raw::kBandL5))
                for (const gnss_raw::RawMeas& g : rowsOf(b, gnss_raw::kBandL1))
                    if (m.has_pr && m.sys == g.sys && m.prn == g.prn)
                    {
                        fused++;
                        worst = std::max(worst, std::fabs(m.pr - g.pr));
                    }
        }
        if (n_l1 > 8)
            EXPECT_EQ(fused, 0);
        else
            EXPECT_GT(fused, 100);
        EXPECT_LT(worst, 1.0);
    }
}

TEST(RawGnssRowBudget, WhatItChangesBesideTheRowsIsItsOwn)
{
    // the order of the orbits' solves and the L5 codes' rules go with a
    // budget, and with nothing else: every other image keeps its own
    for (const auto& caps : {std::pair<int, int>{12, 12}, {12, 0}, {0, 12}, {0, 0}})
    {
        SCOPED_TRACE(caps.first * 100 + caps.second);
        const bool on = caps.first > 0 && caps.second > 0;
        const RawGnssMeasStage st(budgetCfg(caps.first, caps.second, true));
        EXPECT_EQ(st.builder().config().lite_l1_first, on);
        EXPECT_EQ(st.l5Bias().config().min_pairs, on ? 4 : 2);
        EXPECT_EQ(st.l5Bias().config().alone, !on);
    }
}

TEST(RawGnssRowBudget, WithoutOneTheOrbitsAreSolvedInTheCapsOrderWhateverTheBand)
{
    // The sky of AfterAGapTheL1BandsOrbitsAreSolvedFirst with no budget, every
    // other image's: after the gap the four solves of the first epoch go to
    // the GPS satellites, though those are back on the L5 band alone.
    RawGnssMeasStage st(budgetCfg(12, 0, true));
    gnss_raw::ShadowNav nav = navAt(kRxLla);
    nav.clock = 1;
    for (int k = 0; k <= 20; ++k)
    {
        const bool back = k == 20;
        const double tow = kTow0 + 0.1 * k + (back ? 6.0 : 0.0);
        Sky s = sky(40, tow);
        int gps = 0, other = 0;
        for (int i = 0; i < s.e.epoch.n;)
        {
            const bool g = s.e.epoch.obs[i].sys == GNSS_SYS_GPS;
            if (++(g ? gps : other) > (g ? 4 : 8))
            {
                drop(s.e, i);
                continue;
            }
            if (g && back)
                s.e.epoch.obs[i].band = gnss_raw::kBandL5;
            ++i;
        }
        ASSERT_EQ(s.e.epoch.n, 12);
        s.e.mcu_us = kT0 + static_cast<int64_t>(std::llround((tow - kTow0) * 1.0e6));
        if (k == 0)
            addAll(st, s);
        BuiltEpoch b;
        ASSERT_TRUE(st.offer(s.e, nav, b));
        if (back)
        {
            EXPECT_EQ(b.n, 4);
            EXPECT_EQ(rowsOf(b, gnss_raw::kBandL5).size(), 4u);
            EXPECT_EQ(count(b, GNSS_SYS_GPS), 4);
        }
    }
}

TEST(RawGnssRowBudget, AnL5BandRowKeepsItsPlaceWithinThreeDbAndTheOneLeftOutIsCounted)
{
    // eleven satellites on the L1 band and two on the L5 band alone, for one
    // place: the stronger has it, holds it against one 2 dB better, and gives
    // it to one 4 dB better. The satellite left out is one the cap left out.
    RawGnssMeasStage st(budgetCfg(12, 12));
    const float cn0[3][2] = {{40.0f, 38.0f}, {39.0f, 41.0f}, {39.0f, 43.0f}};
    const int in[3] = {0, 0, 1};
    for (int k = 0; k < 3; ++k)
    {
        Sky s = sky(13, kTow0 + 0.1 * k);
        ASSERT_EQ(s.e.epoch.n, 13);
        s.e.mcu_us = kT0 + 100000LL * k;
        if (k == 0)
            addAll(st, s);
        RawObs* o = s.e.epoch.obs;
        for (int i = 0; i < 2; ++i)
        {
            o[i].band = gnss_raw::kBandL5;
            o[i].cn0_dbhz = cn0[k][i];
        }
        BuiltEpoch b;
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        EXPECT_EQ(rowsOf(b, gnss_raw::kBandL1).size(), 11u) << "epoch " << k;
        const auto l5 = rowsOf(b, gnss_raw::kBandL5);
        ASSERT_EQ(l5.size(), 1u) << "epoch " << k;
        EXPECT_EQ(l5[0].sys, o[in[k]].sys) << "epoch " << k;
        EXPECT_EQ(l5[0].prn, o[in[k]].prn) << "epoch " << k;
        EXPECT_EQ(st.stats().capped_out, static_cast<uint32_t>(k + 1));
        EXPECT_EQ(st.stats().l5_left_out, static_cast<uint32_t>(k + 1));
    }
}

TEST(RawGnssRowBudget, ASatelliteKnownUnderTheMaskTakesNoRowOfTheBudget)
{
    // Eleven satellites on both bands and one under the elevation mask on
    // both, its L5-band row the strongest. The first epoch finds it there: it
    // is picked, the build drops it, its place stands empty. From the next on
    // the L1 band still picks it, there being room, but it counts for no row,
    // and the place goes to another satellite's L5-band row, not to its own.
    LowSat low;
    ASSERT_TRUE(lowGps(45.0f, 20.0, low));
    RawGnssMeasStage st(budgetCfg(12, 12));
    for (int k = 0; k < 20; ++k)
    {
        Sky s = sky(11, kTow0 + 0.1 * k);
        ASSERT_EQ(s.e.epoch.n, 11);
        s.e.mcu_us = kT0 + 100000LL * k;
        s.e.epoch.obs[s.e.epoch.n++] = low.obs;
        addL5(s.e, 40.0f);
        findBand(s.e, GNSS_SYS_GPS, low.obs.prn, gnss_raw::kBandL5)->cn0_dbhz = 50.0f;
        if (k == 0)
        {
            addAll(st, s);
            ASSERT_TRUE(st.addEphemeris(low.eph));
        }
        BuiltEpoch b;
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        EXPECT_EQ(rowsOf(b, gnss_raw::kBandL1).size(), 11u) << "epoch " << k;
        EXPECT_EQ(rowsOf(b, gnss_raw::kBandL5).size(), k == 0 ? 0u : 1u) << "epoch " << k;
    }
}

TEST(RawGnssRowBudget, AnL5BandRowWaitingForItsOrbitHoldsNoPlaceOnTheL1Band)
{
    // The flown build after a gap: eleven satellites on the L1 band and W on
    // the L5 band alone, every orbit stale, W's the last to be solved. In the
    // next epoch W is back on the L1 band beside N, new and 2 dB stronger, for
    // the twelfth place. W had none there, so it has no 3 dB for it: N's.
    RawGnssMeasStage st(budgetCfg(12, 12, true));
    gnss_raw::ShadowNav nav = navAt(kRxLla);
    nav.clock = 1;
    std::pair<int, int> w{0, 0}, n{0, 0};
    for (int k = 0; k < 30; ++k)
    {
        const double tow = kTow0 + 0.1 * k + (k >= 20 ? 6.0 : 0.0);
        Sky s = sky(40, tow);
        s.e.mcu_us = kT0 + static_cast<int64_t>(std::llround((tow - kTow0) * 1.0e6));
        int gps = 0, other = 0;
        for (int i = 0; i < s.e.epoch.n;)
        {
            RawObs& o = s.e.epoch.obs[i];
            const bool g = o.sys == GNSS_SYS_GPS;
            const int m = ++(g ? gps : other);
            if (m > (g ? 4 : 9) || (!g && m == 9 && k <= 20))
            {
                if (!g && m == 9)
                    n = {o.sys, o.prn};          // not there yet
                drop(s.e, i);
                continue;
            }
            o.cn0_dbhz = 46.0f;
            if (!g && m == 8)
            {
                w = {o.sys, o.prn};
                o.band = k <= 20 ? gnss_raw::kBandL5 : gnss_raw::kBandL1;
                o.cn0_dbhz = 40.0f;
            }
            if (!g && m == 9)
                o.cn0_dbhz = 42.0f;
            ++i;
        }
        ASSERT_EQ(s.e.epoch.n, k <= 20 ? 12 : 13);
        if (k == 0)
            addAll(st, s);
        BuiltEpoch b;
        ASSERT_TRUE(st.offer(s.e, nav, b));
        const auto in = sats(b);
        if (k == 19)
            EXPECT_EQ(in.count(w), 1u);
        if (k == 20)
        {
            EXPECT_EQ(b.n, 4);                   // held to four solves, and W's not among them,
            EXPECT_EQ(in.count(w), 0u);          //   or the test shows nothing
        }
        if (k > 20)
            EXPECT_EQ(in.count(w), 0u) << "epoch " << k;
        if (k == 29)
        {
            EXPECT_EQ(b.n, 12);
            EXPECT_EQ(in.count(n), 1u);
        }
    }
}

TEST(RawGnssRowBudget, WithoutOneAPickBringsBothItsBands)
{
    // row_cap 0, every other image's: the cap counts satellites, and each
    // comes with every row it has, as before the budget
    Sky s = sky(20);
    addL5(s.e, 30.0f);
    RawGnssMeasStage st(budgetCfg(12, 0));
    addAll(st, s);
    BuiltEpoch b;
    ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
    EXPECT_EQ(b.n, 24);
    EXPECT_EQ(sats(b).size(), 12u);
    EXPECT_EQ(st.stats().l5_rows, 0u);
    EXPECT_EQ(st.stats().l5_left_out, 0u);
}

TEST(RawGnssRowBudget, ASatelliteUnderTheMaskOnTheL5BandAloneIsTriedOnceIn10s)
{
    // Lost on the L1 band and under the elevation mask: its L5-band row is
    // picked, the build drops it, and the place goes to another from the next
    // epoch on until it is tried again.
    LowSat low;
    ASSERT_TRUE(lowGps(50.0f, 20.0, low));
    RawGnssMeasStage st(budgetCfg(12, 12));
    int short_epochs = 0;
    for (int k = 0; k <= 210; ++k)
    {
        Sky s = sky(11, kTow0 + k / 10.0);
        ASSERT_EQ(s.e.epoch.n, 11);
        s.e.mcu_us = kT0 + 100000LL * k;
        addL5(s.e, 40.0f);
        RawObs o = low.obs;
        o.band = gnss_raw::kBandL5;
        s.e.epoch.obs[s.e.epoch.n++] = o;
        if (k == 0)
        {
            addAll(st, s);
            ASSERT_TRUE(st.addEphemeris(low.eph));
        }
        BuiltEpoch b;
        ASSERT_TRUE(st.offer(s.e, navAt(kRxLla), b));
        EXPECT_EQ(rowsOf(b, gnss_raw::kBandL1).size(), 11u) << "epoch " << k;
        EXPECT_EQ(b.n, k % 100 == 0 ? 11 : 12) << "epoch " << k;
        short_epochs += b.n == 11 ? 1 : 0;
    }
    EXPECT_EQ(short_epochs, 3);
}

// ------------------------------------------------------- addEphemeris refuses

TEST(RawGnssMeasStageV9, AnEphemerisTheBuilderCannotPlaceIsRefused)
{
    // The RTCM decode never files these; a driver's are held to the same.
    RawGnssMeasStage st;
    auto eph = [](int sys, int prn) {
        gps_eph_t e = orbit(sys == GNSS_SYS_QZS ? GNSS_SYS_GPS : sys, prn, kTow0);
        e.sys = sys;
        return e;
    };
    EXPECT_FALSE(st.addEphemeris(eph(GNSS_SYS_QZS, 1)));    // a system the builder does not take
    EXPECT_FALSE(st.addEphemeris(eph(-1, 1)));
    EXPECT_FALSE(st.addEphemeris(eph(GNSS_SYS_GPS, 0)));    // no PRN 0
    EXPECT_FALSE(st.addEphemeris(eph(GNSS_SYS_GAL, 64)));   // past the builder's PRNs (a raw SBF SVID)
    EXPECT_FALSE(st.addEphemeris(eph(GNSS_SYS_GAL, 71)));
    for (int prn : {1, 5, 59, 63})                          // BeiDou's GEOs: no orbit for them
        EXPECT_FALSE(st.addEphemeris(eph(GNSS_SYS_BDS, prn))) << prn;
    EXPECT_EQ(st.stats().eph_bad, 9u);
    EXPECT_EQ(st.stats().eph_added, 0u);
    EXPECT_EQ(st.ephemerides().size(), 0u);
    // the edges that are placed
    for (int prn : {6, 58})
        EXPECT_TRUE(st.addEphemeris(eph(GNSS_SYS_BDS, prn))) << prn;
    EXPECT_TRUE(st.addEphemeris(eph(GNSS_SYS_GPS, 1)));
    EXPECT_TRUE(st.addEphemeris(eph(GNSS_SYS_GAL, 63)));
    EXPECT_EQ(st.stats().eph_added, 4u);
    EXPECT_EQ(st.stats().eph_bad, 9u);
    EXPECT_EQ(st.ephemerisSatellites(), 4);
}

TEST(RawGnssMeasStageV9, AnEphemerisFarFromTheReceiversTimeIsRefused)
{
    // The store goes by second of week: an ephemeris a week old with
    // today's toe would be today's. Where the last epoch named its week, a
    // toe more than 4 h from its time is refused (BeiDou's 14 s behind
    // GPS's); otherwise nothing is checked.
    auto at = [](int sys, int prn, int week, double toe) {
        gps_eph_t e = orbit(sys, prn, kTow0);
        e.week = week;
        e.toe = e.toc = toe;
        return e;
    };
    auto epochAt = [](uint16_t week, double tow) {
        TimedRawEpoch e;
        e.epoch.tow_s = tow;
        e.gps_week = week;
        return e;
    };
    const double lim = RawGnssMeasStage::kEphMaxOffsetS;
    {
        RawGnssMeasStage st;
        EXPECT_TRUE(st.addEphemeris(at(GNSS_SYS_GPS, 1, 2439, kTow0)));   // no week yet: filed
        st.see(epochAt(2440, kTow0));
        EXPECT_FALSE(st.addEphemeris(at(GNSS_SYS_GPS, 2, 2439, kTow0)));  // a week old
        EXPECT_FALSE(st.addEphemeris(at(GNSS_SYS_GAL, 2, 2441, kTow0)));  // a week ahead
        EXPECT_TRUE(st.addEphemeris(at(GNSS_SYS_GPS, 3, 2440, kTow0 + 7200.0)));   // GPS, 2 h ahead
        EXPECT_TRUE(st.addEphemeris(at(GNSS_SYS_GPS, 4, 2440, kTow0 - lim)));
        EXPECT_FALSE(st.addEphemeris(at(GNSS_SYS_GPS, 5, 2440, kTow0 - lim - 1.0)));
        EXPECT_TRUE(st.addEphemeris(at(GNSS_SYS_GAL, 6, 2440, kTow0 + lim)));
        EXPECT_FALSE(st.addEphemeris(at(GNSS_SYS_GAL, 7, 2440, kTow0 + lim + 1.0)));
        // BeiDou: its toe in BeiDou time, 14 s less for the same instant
        EXPECT_TRUE(st.addEphemeris(at(GNSS_SYS_BDS, 20, 2440, kTow0 - lim - 10.0)));
        EXPECT_FALSE(st.addEphemeris(at(GNSS_SYS_BDS, 21, 2440, kTow0 + lim - 10.0)));
        EXPECT_TRUE(st.addEphemeris(at(GNSS_SYS_GPS, 8, 0, kTow0)));   // no week from its decoder: not checked
        // #1792: and the one filed before the week was named, a week old,
        // went at that epoch
        EXPECT_FALSE(st.hasEphemeris(GNSS_SYS_GPS, 1, kTow0));
        EXPECT_EQ(st.stats().eph_bad, 6u);
        EXPECT_EQ(st.stats().eph_added, 6u);
    }
    {
        // across the week's turn: an epoch 10 s before it, a toe 2 h into the next week
        RawGnssMeasStage st;
        st.see(epochAt(2440, 604790.0));
        EXPECT_TRUE(st.addEphemeris(at(GNSS_SYS_GPS, 1, 2441, 7200.0)));
        EXPECT_TRUE(st.addEphemeris(at(GNSS_SYS_BDS, 22, 2440, 604800.0 - 14.0 - 600.0)));
        EXPECT_FALSE(st.addEphemeris(at(GNSS_SYS_GPS, 2, 2440, 7200.0)));   // the same toe, a week early
        EXPECT_EQ(st.stats().eph_bad, 1u);
        // past the turn, an epoch that does not name its week: its time of
        // week is the new week's, the week last named the old one's, so
        // nothing is checked rather than a new ephemeris refused
        st.see(epochAt(0, 30.0));
        EXPECT_TRUE(st.addEphemeris(at(GNSS_SYS_GPS, 3, 2441, 7200.0)));
        st.see(epochAt(2441, 30.1));
        EXPECT_TRUE(st.addEphemeris(at(GNSS_SYS_GPS, 4, 2441, 7200.0)));
        EXPECT_FALSE(st.addEphemeris(at(GNSS_SYS_GPS, 5, 2440, 7200.0)));
        EXPECT_EQ(st.stats().eph_bad, 2u);
    }
    {
        // #1792: the RTCM path takes the same check now. The golden
        // capture's ephemerides (week 2433) with the receiver at week 2440:
        // refused either way (they were filed from RTCM)
        RawGnssMeasStage rtcm, own;
        rtcm.see(epochAt(2440, kTow0));
        own.see(epochAt(2440, kTow0));
        for (int i = 0; i < kGoldenRmEphN; ++i)
        {
            const GoldenPayload& p = kGoldenRmEph[i];
            gps_eph_t e;
            ASSERT_TRUE(gnss_raw::decodeEphemeris(p.bytes, static_cast<size_t>(p.len), 2440, e));
            EXPECT_EQ(e.week, kGoldenWeek);
            EXPECT_FALSE(rtcm.onEphemeris(p.bytes, static_cast<size_t>(p.len)));
            EXPECT_FALSE(own.addEphemeris(e));
        }
        EXPECT_EQ(rtcm.stats().eph_bad, static_cast<uint32_t>(kGoldenRmEphN));
        EXPECT_EQ(rtcm.ephemerisSatellites(), 0);
        EXPECT_EQ(own.stats().eph_bad, static_cast<uint32_t>(kGoldenRmEphN));
    }
}

// ------------------------------------------- #1792: RTCM's week, checked

namespace
{

// A golden RTCM ephemeris with its week, toe and issue set, the fields at
// their bits (1019: DF076 at 18, DF071 at 48, DF093 at 288; 1046: DF289 at
// 18, DF290 at 30, DF304 at 294; 1042: DF489 at 18, DF492 at 49, DF505 at
// 299), checked by decoding it. A BeiDou toe is in BeiDou time.
struct Rtcm
{
    std::vector<uint8_t> bytes;
    gps_eph_t            e{};
};

void putBits(std::vector<uint8_t>& b, int pos, int len, uint32_t v)
{
    for (int k = 0; k < len; ++k)
    {
        const int bit = pos + k;
        const uint8_t mask = static_cast<uint8_t>(0x80u >> (bit % 8));
        if ((v >> (len - 1 - k)) & 1u)
            b[bit / 8] |= mask;
        else
            b[bit / 8] &= static_cast<uint8_t>(~mask);
    }
}

Rtcm rtcmAt(int msg_type, int gps_week, double toe, int iode)
{
    const GoldenPayload* g = nullptr;
    for (int i = 0; i < kGoldenRmEphN && g == nullptr; ++i)
        if (gnss_raw::rtcmMessageType(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len)) == msg_type)
            g = &kGoldenRmEph[i];
    Rtcm r;
    if (g == nullptr)
    {
        ADD_FAILURE() << "no golden " << msg_type;
        return r;
    }
    r.bytes.assign(g->bytes, g->bytes + g->len);
    if (msg_type == 1019)
    {
        putBits(r.bytes, 18, 10, static_cast<uint32_t>(gps_week % 1024));
        putBits(r.bytes, 48, 8, static_cast<uint32_t>(iode));
        putBits(r.bytes, 288, 16, static_cast<uint32_t>(toe / 16.0));
    }
    else if (msg_type == 1046)
    {
        putBits(r.bytes, 18, 12, static_cast<uint32_t>(gps_week - 1024));   // GST week
        putBits(r.bytes, 30, 10, static_cast<uint32_t>(iode));
        putBits(r.bytes, 294, 14, static_cast<uint32_t>(toe / 60.0));
    }
    else
    {
        putBits(r.bytes, 18, 13, static_cast<uint32_t>(gps_week - 1356));   // BDT week
        putBits(r.bytes, 49, 5, static_cast<uint32_t>(iode));
        putBits(r.bytes, 299, 17, static_cast<uint32_t>(toe / 8.0));
    }
    EXPECT_TRUE(gnss_raw::decodeEphemeris(r.bytes.data(), r.bytes.size(), gps_week, r.e));
    EXPECT_EQ(r.e.week, gps_week);
    EXPECT_EQ(r.e.toe, toe);
    EXPECT_EQ(r.e.iode, iode);
    return r;
}

bool send(RawGnssMeasStage& st, const Rtcm& r) { return st.onEphemeris(r.bytes.data(), r.bytes.size()); }

TimedRawEpoch epochOf(uint16_t week, double tow)
{
    TimedRawEpoch e;
    e.epoch.tow_s = tow;
    e.gps_week = week;
    return e;
}

}  // namespace

TEST(RawGnssMeasStageV9, AWeekOldRtcmEphemerisIsRefusedBeforeOrAfterTodays)
{
    // #1792: the RTCM path (the GNSS board, the LC86G) filed a copy a week
    // old as today's, the store goes by second of week alone. Before, both
    // were kept at the same toe, and the stale copy filed first was the one
    // selected.
    for (int type : {1019, 1046, 1042})
        for (bool stale_first : {true, false})
        {
            const Rtcm today = rtcmAt(type, 2440, kTow0, 20);
            const Rtcm stale = rtcmAt(type, 2439, kTow0, 21);
            RawGnssMeasStage st;
            st.see(epochOf(2440, kTow0));
            if (stale_first)
            {
                EXPECT_FALSE(send(st, stale)) << type;
                EXPECT_TRUE(send(st, today)) << type;
            }
            else
            {
                EXPECT_TRUE(send(st, today)) << type;
                EXPECT_FALSE(send(st, stale)) << type;
            }
            EXPECT_EQ(st.stats().eph_bad, 1u) << type;
            const gps_eph_t* sel = st.ephemerides().select(today.e.sys, today.e.prn, kTow0);
            ASSERT_NE(sel, nullptr) << type;
            EXPECT_EQ(sel->week, 2440) << type;
            EXPECT_EQ(st.ephemerides().size(), 1u) << type;
        }
}

TEST(RawGnssMeasStageV9, RtcmCopiesSentBeforeTheWeekIsKnownAreCheckedAtTheFirstEpoch)
{
    // #1792: a receiver sends its stored copies at its start, before an
    // epoch names the week. They are filed with nothing to check by; the
    // first epoch to name it drops the ones weeks old before it picks by them.
    RawGnssMeasStage st;
    const Rtcm stale = rtcmAt(1019, 2438, kTow0, 40);   // two weeks old
    Rtcm stale2 = rtcmAt(1046, 2439, kTow0, 43);        // and another, a week old
    const Rtcm today = rtcmAt(1046, 2440, kTow0 + 600.0, 41);
    putBits(stale2.bytes, 12, 6, static_cast<uint32_t>(today.e.prn % 36 + 1));   // DF252: another satellite
    ASSERT_TRUE(gnss_raw::decodeEphemeris(stale2.bytes.data(), stale2.bytes.size(), 2440, stale2.e));
    ASSERT_NE(stale2.e.prn, today.e.prn);
    // filed so that the first to go leaves its slot to the last, stale too
    EXPECT_TRUE(send(st, stale));
    EXPECT_TRUE(send(st, today));
    EXPECT_TRUE(send(st, stale2));
    EXPECT_EQ(st.ephemerisSatellites(), 3);
    st.see(epochOf(2440, kTow0));
    EXPECT_FALSE(st.hasEphemeris(stale.e.sys, stale.e.prn, kTow0)) << "a stale copy, gone";
    EXPECT_FALSE(st.hasEphemeris(stale2.e.sys, stale2.e.prn, kTow0)) << "and the one beside it";
    EXPECT_TRUE(st.hasEphemeris(today.e.sys, today.e.prn, kTow0));
    EXPECT_EQ(st.stats().eph_bad, 2u);
    EXPECT_EQ(st.ephemerisSatellites(), 1);
    // and today's copy of the first satellite is filed as it comes
    EXPECT_TRUE(send(st, rtcmAt(1019, 2440, kTow0, 42)));
    EXPECT_TRUE(st.hasEphemeris(stale.e.sys, stale.e.prn, kTow0));
    st.see(epochOf(2440, kTow0 + 1.0));   // the same week: nothing checked again
    EXPECT_EQ(st.stats().eph_bad, 2u);

    // checked by RTCM's week rule: a copy sent late on Saturday, filed with
    // no week yet, is kept by a first epoch just past the turn
    RawGnssMeasStage turn;
    const Rtcm sent_saturday = rtcmAt(1019, 2440, 0.0, 44);   // for Sunday 00:00
    EXPECT_TRUE(send(turn, sent_saturday));
    turn.see(epochOf(2441, 30.0));
    EXPECT_TRUE(turn.hasEphemeris(sent_saturday.e.sys, sent_saturday.e.prn, 30.0));
    EXPECT_EQ(turn.stats().eph_bad, 0u);
}

TEST(RawGnssMeasStageV9, RtcmsWeekIsTheWeekOfTransmission)
{
    // DF076, DF289 and DF489 are taken as the week a copy was sent in. A
    // driver's copy gives the toe's own week, and the same fields from one
    // are a week off.
    {
        // GPS: sent up to 2 h before its toe. The one sent late on Saturday
        // for Sunday 00:00 carries the old week: today's, before the turn and
        // after it
        const Rtcm gps = rtcmAt(1019, 2440, 0.0, 40);
        RawGnssMeasStage before, after, driver, mid;
        before.see(epochOf(2440, 604790.0));
        EXPECT_TRUE(send(before, gps));
        after.see(epochOf(2441, 30.0));
        EXPECT_TRUE(send(after, gps));
        driver.see(epochOf(2440, 604790.0));
        EXPECT_FALSE(driver.addEphemeris(gps.e));
        // a toe past the week's first 2 h is no such copy: a week old
        mid.see(epochOf(2441, 30.0));
        EXPECT_FALSE(send(mid, rtcmAt(1019, 2440, 7216.0, 41)));
    }
    {
        // Galileo and BeiDou: sent after their toe (#1792's review). One with
        // a toe late on Saturday, sent after the turn, carries the new week
        RawGnssMeasStage gal, bds, driver;
        gal.see(epochOf(2441, 65.0));
        const Rtcm late_gal = rtcmAt(1046, 2441, 604200.0, 42);
        EXPECT_TRUE(send(gal, late_gal));
        bds.see(epochOf(2441, 20.0));
        EXPECT_TRUE(send(bds, rtcmAt(1042, 2441, 604784.0, 13)));   // BDT, 2 s before the GPS turn
        driver.see(epochOf(2441, 65.0));
        EXPECT_FALSE(driver.addEphemeris(late_gal.e));
        // and not a toe in Sunday's first hours under the old week
        EXPECT_FALSE(send(gal, rtcmAt(1046, 2440, 600.0, 43)));
    }
}

TEST(RawGnssMeasStageV9, AnEpochNamingAnotherWeekChecksWhatWasFiledUnderTheLast)
{
    // #1792: a receiver that names a wrong week and then corrects it (a
    // cold start's stale time): what was filed against the wrong one, a week
    // off, goes at the epoch that names the right one
    RawGnssMeasStage st;
    st.see(epochOf(2439, kTow0));
    const Rtcm stale = rtcmAt(1019, 2439, kTow0, 40);
    EXPECT_TRUE(send(st, stale));   // today's, by the week the receiver gave
    st.see(epochOf(2440, kTow0 + 1.0));
    EXPECT_FALSE(st.hasEphemeris(stale.e.sys, stale.e.prn, kTow0));
    EXPECT_EQ(st.stats().eph_bad, 1u);

    // a copy merely hours old at an ordinary week turn is no stale copy: the
    // store's to replace, kept and not counted
    RawGnssMeasStage turn;
    turn.see(epochOf(2440, 604000.0));
    const Rtcm old = rtcmAt(1046, 2440, 590400.0, 44);   // 3.8 h before the receiver
    EXPECT_TRUE(send(turn, old));
    turn.see(epochOf(2441, 3600.0));                      // 5 h after it by now: past 4 h, short of a day
    EXPECT_EQ(turn.stats().eph_bad, 0u);
    EXPECT_EQ(turn.ephemerides().size(), 1u);
}

// ------------------------------------------------------- the store's size

TEST(RawGnssMeasStageV9, TheStoreKeepsTheBeetlesSizeByDefault)
{
    // TR_EPH_CAPACITY is the mosaic build's alone (128); every other build,
    // the Beetle's among them, keeps the pool it had.
    // Beside it only the BeiDou rates that wait for their ephemeris
    // (addBdsRates: kPendingRates of them, under a kilobyte).
    struct Before
    {
        gps_eph_t pool[64];
        size_t    used;
    };
    static_assert(EphemerisStore::kCapacity == 64, "the default store holds 64");
    static_assert(sizeof(EphemerisStore) >= sizeof(Before)
                      && sizeof(EphemerisStore) - sizeof(Before) <= 64u * EphemerisStore::kPendingRates,
                  "the default store's pool is unchanged");
    EphemerisStore store;
    EXPECT_EQ(store.size(), 0u);
}

// ------------------------------------------- the cap governor's cap (nav)

TEST(RawGnssMeasStageV9, TheNavigationStatesCapIsTheOneBuiltWith)
{
    // The filter's cap governor (CapGovernor.h) sends its cap with the
    // navigation state; the stage builds with it where it caps at all, with
    // its own where the state carries none (0)
    Sky s = sky(30);
    ASSERT_EQ(s.e.epoch.n, 30);
    for (int i = 0; i < s.e.epoch.n; ++i)
        s.e.epoch.obs[i].cn0_dbhz = 30.0f + 0.5f * i;
    RawGnssMeasStage st(capCfg(16));
    addAll(st, s);
    BuiltEpoch b;
    gnss_raw::ShadowNav nav = navAt(kRxLla);
    ASSERT_EQ(nav.sat_cap, 0);
    ASSERT_TRUE(st.offer(s.e, nav, b));
    EXPECT_EQ(b.n, 16);
    EXPECT_EQ(st.satCap(), 16);
    EXPECT_EQ(st.stats().sat_cap, 16);
    nav.sat_cap = 24;
    s.e.epoch.tow_s += 0.1;
    s.e.mcu_us += 100000;
    ASSERT_TRUE(st.offer(s.e, nav, b));
    EXPECT_EQ(b.n, 24);
    EXPECT_EQ(st.stats().sat_cap, 24);
    // past the epoch's room it is the room
    nav.sat_cap = 255;
    s.e.epoch.tow_s += 0.1;
    s.e.mcu_us += 100000;
    ASSERT_TRUE(st.offer(s.e, nav, b));
    EXPECT_EQ(b.n, 30);
    EXPECT_EQ(st.satCap(), gnss_raw::RawEpoch::kMaxObs);
    // and back to the stage's own when the state carries none
    nav.sat_cap = 0;
    s.e.epoch.tow_s += 0.1;
    s.e.mcu_us += 100000;
    ASSERT_TRUE(st.offer(s.e, nav, b));
    EXPECT_EQ(b.n, 16);

    // A stage with no cap (the Beetle's) never takes one: every satellite
    RawGnssMeasStage none(capCfg(0));
    addAll(none, s);
    nav.sat_cap = 12;
    ASSERT_TRUE(none.offer(s.e, nav, b));
    EXPECT_EQ(b.n, 30);
    EXPECT_EQ(none.satCap(), 0);
    EXPECT_EQ(none.stats().sat_cap, 0);
}

TEST(RawGnssMeasStageV9, ARaiseAddsTheStrongestLeftOutAndACutDropsTheWeakestPicked)
{
    // The governor changes the count, never the set: each epoch the picks
    // keep their 3 dB hold, so from one epoch to the next the satellites in
    // both are the smaller cap's picks -- the Doppler change check keeps all
    // of them -- and a raise adds the strongest satellites left out, a cut
    // drops the weakest picked. C/N0s from 30 to 44.5 dB-Hz, a quarter of
    // them wandering 2.5 dB from epoch to epoch (inside the hold).
    Sky s = sky(30);
    ASSERT_EQ(s.e.epoch.n, 30);
    std::vector<float> base(static_cast<size_t>(s.e.epoch.n));
    for (int i = 0; i < s.e.epoch.n; ++i)
        base[static_cast<size_t>(i)] = 30.0f + 0.5f * static_cast<float>((i * 7) % 30);
    RawGnssMeasStage st(capCfg(16));
    addAll(st, s);
    gnss_raw::ShadowNav nav = navAt(kRxLla);
    const int caps[] = {16, 16, 17, 18, 24, 24, 22, 20, 16, 16, 24, 16, 19, 19};
    std::set<std::pair<int, int>> prev;
    int prev_cap = 0;
    for (int k = 0; k < static_cast<int>(sizeof(caps) / sizeof(caps[0])); ++k)
    {
        for (int i = 0; i < s.e.epoch.n; ++i)
            s.e.epoch.obs[i].cn0_dbhz = base[static_cast<size_t>(i)] + ((i % 4 == 0 && k % 2 == 1) ? 2.5f : 0.0f);
        s.e.epoch.tow_s = kTow0 + 0.1 * k;
        s.e.mcu_us = kT0 + 100000 * k;
        nav.sat_cap = static_cast<uint8_t>(caps[k]);
        BuiltEpoch b;
        ASSERT_TRUE(st.offer(s.e, nav, b));
        ASSERT_EQ(b.n, caps[k]) << k;
        const std::set<std::pair<int, int>> now = sats(b);
        if (k > 0)
        {
            // the smaller set is inside the larger: nothing swapped
            const auto& small = caps[k] <= prev_cap ? now : prev;
            const auto& large = caps[k] <= prev_cap ? prev : now;
            for (const auto& x : small)
                EXPECT_EQ(large.count(x), 1u) << "epoch " << k << " sys " << x.first << " prn " << x.second;
            // what a cut dropped is the weakest of the last picks (by the
            // score it had there: C/N0, every pick holding the same 3 dB)
            if (caps[k] < prev_cap)
            {
                float kept_min = 99.0f, dropped_max = 0.0f;
                for (int i = 0; i < s.e.epoch.n; ++i)
                {
                    const std::pair<int, int> id{s.e.epoch.obs[i].sys, s.e.epoch.obs[i].prn};
                    if (prev.count(id) == 0 || s.e.epoch.obs[i].sys == GNSS_SYS_GPS)
                        continue;             // the GPS four are picked first, whatever their C/N0
                    const float c = s.e.epoch.obs[i].cn0_dbhz;
                    if (now.count(id))
                        kept_min = std::min(kept_min, c);
                    else
                        dropped_max = std::max(dropped_max, c);
                }
                EXPECT_LE(dropped_max, kept_min) << "epoch " << k;
            }
        }
        prev = now;
        prev_cap = caps[k];
    }
}

TEST(RawGnssMeasStageV9, AnEpochBuiltAboveTheFloorSaysWhatABuildAtTheFloorWouldHaveMade)
{
    // The filter cuts an epoch built at the governor's cap to the floor's
    // when its job starts in the boost (RawGnssShadow::trimToFloor), by
    // floor_keep: the cap's first sat_cap picks. Two stages see the same
    // epochs, built at the floor (16); on the last, one is told 24. What it
    // marks is the other's build, measurement for measurement -- the four GPS
    // first however weak, the 3 dB hold of the epochs before, the order.
    Sky s = sky(30);
    ASSERT_EQ(s.e.epoch.n, 30);
    RawGnssMeasStage at_floor(capCfg(16)), above(capCfg(16));
    addAll(at_floor, s);
    addAll(above, s);
    gnss_raw::ShadowNav nav = navAt(kRxLla);
    BuiltEpoch bf, ba;
    for (int k = 0; k < 6; ++k)
    {
        for (int i = 0; i < s.e.epoch.n; ++i)
        {
            // the GPS ones weakest; the others 30-44.5 dB-Hz, a third of them
            // wandering 2 dB (inside the hold) from epoch to epoch
            const bool gps = s.e.epoch.obs[i].sys == GNSS_SYS_GPS;
            s.e.epoch.obs[i].cn0_dbhz = gps ? 28.0f + 0.25f * static_cast<float>(i % 8)
                                            : 30.0f + 0.5f * static_cast<float>((i * 7) % 30)
                                                  + ((i % 3 == 0 && k % 2 == 1) ? 2.0f : 0.0f);
        }
        s.e.epoch.tow_s = kTow0 + 0.1 * k;
        s.e.mcu_us = kT0 + 100000 * k;
        const bool last = k == 5;
        nav.sat_cap = 0;
        ASSERT_TRUE(at_floor.offer(s.e, nav, bf));
        nav.sat_cap = last ? 24 : 0;
        ASSERT_TRUE(above.offer(s.e, nav, ba));
        if (!last)
        {
            ASSERT_EQ(ba.n, 16);
            EXPECT_EQ(ba.floor_trim, 0);  // built at the floor: nothing to cut
            continue;
        }
        ASSERT_EQ(bf.n, 16);
        ASSERT_EQ(ba.n, 24);
        ASSERT_EQ(ba.floor_trim, 1);
        int k_f = 0;
        for (int i = 0; i < ba.n; ++i)
        {
            if (((ba.floor_keep >> i) & 1u) == 0)
                continue;
            ASSERT_LT(k_f, bf.n);
            EXPECT_EQ(ba.meas[i].sys, bf.meas[k_f].sys) << i;
            EXPECT_EQ(ba.meas[i].prn, bf.meas[k_f].prn) << i;
            EXPECT_EQ(ba.meas[i].pr, bf.meas[k_f].pr) << i;
            EXPECT_EQ(ba.meas[i].rr, bf.meas[k_f].rr) << i;
            EXPECT_EQ(ba.meas[i].sigma_pr, bf.meas[k_f].sigma_pr) << i;
            EXPECT_EQ(ba.meas[i].sigma_rr, bf.meas[k_f].sigma_rr) << i;
            EXPECT_EQ(ba.lock_age_s[i], bf.lock_age_s[k_f]) << i;
            k_f++;
        }
        EXPECT_EQ(k_f, bf.n);
        int gps = 0;
        for (int i = 0; i < bf.n; ++i)
            gps += bf.meas[i].sys == GNSS_SYS_GPS ? 1 : 0;
        EXPECT_EQ(gps, 4);                // the weak GPS four are in it
    }
    // the buffer's next epoch built at the floor says nothing is to cut
    nav.sat_cap = 0;
    s.e.epoch.tow_s += 0.1;
    s.e.mcu_us += 100000;
    ASSERT_TRUE(above.offer(s.e, nav, ba));
    EXPECT_EQ(ba.n, 16);
    EXPECT_EQ(ba.floor_trim, 0);
    EXPECT_EQ(ba.floor_keep, 0u);

    // A sky no larger than the floor built at a cap above it: nothing to cut
    Sky few = sky(12);
    RawGnssMeasStage small(capCfg(16));
    addAll(small, few);
    nav.sat_cap = 24;
    ASSERT_TRUE(small.offer(few.e, nav, ba));
    EXPECT_EQ(ba.n, few.e.epoch.n);
    EXPECT_EQ(ba.floor_trim, 0);
}

// ---- the gnss-sdr-dev board's BeiDou rates (4001 sub-type 9), behind each 1042 on the ephemeris path

namespace
{

// The board's message for a decoded 1042's ephemeris (RtcmEphemeris.h decodeBdsRates' layout), as a payload.
std::vector<uint8_t> bdsRatesPayload(const gps_eph_t& e, int iode_high, int32_t adot_lsb, int32_t dndot_lsb)
{
    std::vector<uint8_t> p(14, 0);
    size_t pos = 0;
    auto put = [&](uint32_t v, int bits) {
        for (int k = bits - 1; k >= 0; --k, ++pos)
            if ((v >> k) & 1u)
                p[pos >> 3] |= static_cast<uint8_t>(0x80u >> (pos & 7));
    };
    put(4001, 12);
    put(9, 4);
    put(static_cast<uint32_t>(e.prn), 6);
    put(static_cast<uint32_t>(e.week - 1356), 13);
    put(static_cast<uint32_t>(e.toe / 8.0), 17);
    put(static_cast<uint32_t>(e.iode | (iode_high << 5)), 8);
    put(static_cast<uint32_t>(adot_lsb) & 0x1FFFFFFu, 25);
    put(static_cast<uint32_t>(dndot_lsb) & 0x7FFFFFu, 23);
    return p;
}

}  // namespace

TEST(RawGnssStageV9, ABeidouEphemerissRatesReachItThroughTheEphemerisPath)
{
    RawGnssMeasStage st;
    std::vector<gps_eph_t> bds;
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        const GoldenPayload& p = kGoldenRmEph[i];
        gps_eph_t e;
        ASSERT_TRUE(gnss_raw::decodeEphemeris(p.bytes, static_cast<size_t>(p.len),
                                              RawGnssMeasStage::Config{}.default_week, e));
        ASSERT_TRUE(st.onEphemeris(p.bytes, static_cast<size_t>(p.len)));
        if (e.sys == GNSS_SYS_BDS)
            bds.push_back(e);
    }
    ASSERT_GE(bds.size(), 1u);
    const uint32_t added = st.stats().eph_added;
    EXPECT_EQ(st.stats().eph_rates, 0u);
    for (const gps_eph_t& e : bds)
        EXPECT_EQ(st.ephemerides().select(GNSS_SYS_BDS, e.prn, e.toe)->rates, 0);

    // another satellite's, and another issue's of this one: taken (they wait for theirs), and not this one's
    gps_eph_t other = bds[0];
    other.prn += 1;
    const auto po = bdsRatesPayload(other, 5, 77, 77);
    ASSERT_TRUE(st.onEphemeris(po.data(), po.size()));
    other = bds[0];
    other.toe += 3600.0;
    const auto pn = bdsRatesPayload(other, 5, 77, 77);
    ASSERT_TRUE(st.onEphemeris(pn.data(), pn.size()));
    EXPECT_EQ(st.stats().eph_rates, 0u);
    EXPECT_EQ(st.ephemerides().select(GNSS_SYS_BDS, bds[0].prn, bds[0].toe)->rates, 0);
    // its own: its ephemeris has them, and nothing else is counted
    const auto p0 = bdsRatesPayload(bds[0], 5, -5243, 500);
    ASSERT_TRUE(st.onEphemeris(p0.data(), p0.size()));
    EXPECT_EQ(st.stats().eph_rates, 1u);
    EXPECT_EQ(st.stats().eph_added, added);
    EXPECT_EQ(st.stats().eph_bad, 0u);
    const gps_eph_t* h = st.ephemerides().select(GNSS_SYS_BDS, bds[0].prn, bds[0].toe);
    ASSERT_NE(h, nullptr);
    EXPECT_EQ(h->rates, 1);
    EXPECT_EQ(h->adot, -5243 * 0x1p-21);
    EXPECT_EQ(h->delta_n_dot, 500 * GPS_PI_ICD * 0x1p-57);
    // its repeat (every 30 s) is taken and counts nothing
    ASSERT_TRUE(st.onEphemeris(p0.data(), p0.size()));
    EXPECT_EQ(st.stats().eph_rates, 1u);
    // one cut short is not its message, nor an ephemeris: bad, as any payload that does not decode
    EXPECT_FALSE(st.onEphemeris(p0.data(), p0.size() - 1));
    EXPECT_EQ(st.stats().eph_bad, 1u);
    EXPECT_EQ(st.ephemerides().size(), static_cast<size_t>(kGoldenRmEphN));
}
