// Host tests for a subframe receiver's ephemerides on their way to the flight
// log's pad context (registered in v9raw/pad_eph_relay.cmake). The PX1105R
// sends navigation subframes and no RTCM, so the GNSS task encodes each set
// its driver decoded as the RTCM3 message of its system:
//
//   - RtcmEphemeris.h encodeEphemeris: the nine ephemerides the PX1105R
//     completed on the 09-26 outdoor capture (fixtures/skytraq_nav_frames.h,
//     through the driver's own assembler) come back from their 1019 / 1046 /
//     1042 messages field for field, bit for bit, and place the satellite at
//     the same position and velocity with the same clock; the LC86G's own
//     messages (fixtures/raw_meas_golden.h), decoded and encoded again, are
//     the receiver's bytes but for the fields a decode does not keep; what it
//     refuses; the week at a week's turn.
//   - EphemerisStore::standIn: a store that holds it alone answers select()
//     as the whole store does.
//   - PadEphRelay.h: a burst larger than the ring loses nothing and counts no
//     drop; nothing goes before the stage has a time to pick by; the set that
//     goes is the one the stage places the satellite by.
//   - The whole path, as main.cpp wires it for the PX1105R: subframes ->
//     NavAssembler -> the GNSS task's stage -> PadEphRelay -> the ring ->
//     RawGnssShadow -> the launch -> PAD_CONTEXT_MSG records -> a replay's
//     stage: the same ephemerides, the same orbits.
//
// Real broadcast data throughout (the satellites' own messages); no receiver
// position and no measurement.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include "EphemerisFrames.h"
#include "EphemerisStore.h"
#include "PadEphRelay.h"
#include "RawGnssMeasStage.h"
#include "RawGnssShadow.h"
#include "RocketComputerTypes.h"
#include "RtcmEphemeris.h"
#include "ShadowLink.h"
#include "SkyTraqNav.h"
#include "fixtures/raw_meas_golden.h"
#include "fixtures/skytraq_nav_frames.h"
#include "gnss/eph.h"
#include "gnss/types.h"

using gnss_raw::decodeEphemeris;
using gnss_raw::encodeEphemeris;
using gnss_raw::EphemerisStore;
using gnss_raw::PadEphRelay;
using gnss_raw::RawGnssMeasStage;
using gnss_raw::RawGnssShadow;
using gnss_raw::ShadowEphFrame;
using gnss_raw::SpscRing;
using gnss_raw::TimedRawEpoch;
namespace fx = skytraq_nav_fixture;

namespace
{

constexpr double kWeekS = 604800.0;
// A GPS time of week inside the 09-26 capture (it ran from 569303 s for
// 20 minutes): every fixture ephemeris is within 2 h of it.
constexpr double kTow = 570000.0;
constexpr int64_t kT0 = 5000000000LL;      // MCU time, us: past a 32-bit wrap
constexpr uint16_t kLc86Week = 2433;       // the LC86G fixture's GPS week (raw_meas_golden.h)

std::vector<uint8_t> hex(const char* s)
{
    std::vector<uint8_t> v;
    for (size_t i = 0; s[i] && s[i + 1]; i += 2)
    {
        const char b[3] = {s[i], s[i + 1], 0};
        v.push_back(static_cast<uint8_t>(std::strtoul(b, nullptr, 16)));
    }
    return v;
}

// One fixture satellite's frames through an assembler of its own: the
// ephemeris the PX1105R's driver hands the GNSS task.
gps_eph_t assembled(const fx::Golden& g)
{
    skytraq::NavAssembler nav;
    gps_eph_t e{};
    int8_t iono[8];
    skytraq::NavStatus st = skytraq::NavStatus::NOT_NAV;
    for (int k = 0; k < g.n_frames; ++k)
    {
        const std::vector<uint8_t> b = hex(g.frames[k]);
        st = nav.add(b.data(), b.size(), fx::kWeek, e, iono);
    }
    EXPECT_EQ(st, skytraq::NavStatus::EPHEMERIS) << g.label;
    return e;
}

std::vector<gps_eph_t> fixtureSets()
{
    std::vector<gps_eph_t> out;
    for (const auto& g : fx::kGoldens)
        out.push_back(assembled(g));
    return out;
}

// Every field, bit for bit: a decode's doubles are its integers times their
// units, so two decodes of the same integers are the same doubles.
void expectSameEph(const gps_eph_t& want, const gps_eph_t& got)
{
    EXPECT_EQ(got.valid, want.valid);
    EXPECT_EQ(got.sys, want.sys);
    EXPECT_EQ(got.prn, want.prn);
    EXPECT_EQ(got.week, want.week);
    EXPECT_EQ(got.iodc, want.iodc);
    EXPECT_EQ(got.iode, want.iode);
    EXPECT_EQ(got.health, want.health);
    EXPECT_EQ(got.ura, want.ura);
    EXPECT_EQ(got.toe, want.toe);
    EXPECT_EQ(got.toc, want.toc);
    EXPECT_EQ(got.sqrt_a, want.sqrt_a);
    EXPECT_EQ(got.e, want.e);
    EXPECT_EQ(got.i0, want.i0);
    EXPECT_EQ(got.omega0, want.omega0);
    EXPECT_EQ(got.omega, want.omega);
    EXPECT_EQ(got.m0, want.m0);
    EXPECT_EQ(got.delta_n, want.delta_n);
    EXPECT_EQ(got.idot, want.idot);
    EXPECT_EQ(got.omega_dot, want.omega_dot);
    EXPECT_EQ(got.cuc, want.cuc);
    EXPECT_EQ(got.cus, want.cus);
    EXPECT_EQ(got.crc, want.crc);
    EXPECT_EQ(got.crs, want.crs);
    EXPECT_EQ(got.cic, want.cic);
    EXPECT_EQ(got.cis, want.cis);
    EXPECT_EQ(got.af0, want.af0);
    EXPECT_EQ(got.af1, want.af1);
    EXPECT_EQ(got.af2, want.af2);
    EXPECT_EQ(got.tgd, want.tgd);
    // the L5 band's delay, and what a range on that band takes of it
    EXPECT_EQ(got.has_tgd5, want.has_tgd5);
    EXPECT_EQ(got.tgd5, want.tgd5);
    double gd_got = 0.0, gd_want = 0.0;
    EXPECT_EQ(gps_eph_gd5(&got, &gd_got), gps_eph_gd5(&want, &gd_want));
    EXPECT_EQ(gd_got, gd_want);
    EXPECT_EQ(got.rates, want.rates);
    EXPECT_EQ(got.adot, want.adot);
    EXPECT_EQ(got.delta_n_dot, want.delta_n_dot);
}

// The satellite's position, velocity and clock from both, through the span
// an ephemeris is used over (2 h either side of its toe): the same numbers.
void expectSameOrbit(const gps_eph_t& want, const gps_eph_t& got)
{
    for (double dt : {-7200.0, -3600.0, -900.0, 0.0, 1.0, 600.0, 3600.0, 7200.0})
    {
        double pa[3], va[3], ca = 0.0, pb[3], vb[3], cb = 0.0;
        gps_sat_pos(&want, want.toe + dt, pa, va, &ca);
        gps_sat_pos(&got, got.toe + dt, pb, vb, &cb);
        for (int i = 0; i < 3; ++i)
        {
            EXPECT_EQ(pb[i], pa[i]) << "position axis " << i << " at toe " << dt;
            EXPECT_EQ(vb[i], va[i]) << "velocity axis " << i << " at toe " << dt;
        }
        EXPECT_EQ(cb, ca) << "clock at toe " << dt;
        // and it is an orbit: 20,000 km or more from the Earth's centre, moving
        const double r = std::sqrt(pa[0] * pa[0] + pa[1] * pa[1] + pa[2] * pa[2]);
        const double v = std::sqrt(va[0] * va[0] + va[1] * va[1] + va[2] * va[2]);
        EXPECT_GT(r, 2.0e7);
        EXPECT_GT(v, 1.0e3);
    }
}

size_t payloadLen(int sys)
{
    return sys == GNSS_SYS_GPS ? 61u : (sys == GNSS_SYS_GAL ? 63u : 64u);
}

uint16_t messageOf(int sys)
{
    return sys == GNSS_SYS_GPS ? 1019 : (sys == GNSS_SYS_GAL ? 1046 : 1042);
}

void clearBits(std::vector<uint8_t>& b, size_t pos, int len)
{
    for (int i = 0; i < len; ++i, ++pos)
        b[pos >> 3] = static_cast<uint8_t>(b[pos >> 3] & ~(0x80u >> (pos & 7)));
}

// An epoch that only tells the stage the receiver's week and time of week.
TimedRawEpoch epochAt(double tow, uint16_t week = static_cast<uint16_t>(fx::kWeek))
{
    TimedRawEpoch e;
    e.epoch.tow_s = tow;
    e.gps_week = week;
    e.mcu_us = kT0;
    return e;
}

// A fixture set as another satellite's (the same real message, another PRN).
gps_eph_t as(gps_eph_t e, int prn)
{
    e.prn = prn;
    return e;
}

// The frame's ephemeris, as a replay reads it.
gps_eph_t decoded(const ShadowEphFrame& f, int near_week = fx::kWeek)
{
    gps_eph_t e{};
    EXPECT_TRUE(decodeEphemeris(f.data, f.len, near_week, e));
    return e;
}

double towWrap(double t)
{
    t = std::fmod(t, kWeekS);
    return t < 0.0 ? t + kWeekS : t;
}

gnss_raw::ShadowImu still(int64_t t_us, uint8_t flags)
{
    gnss_raw::ShadowImu s{};
    s.time_us = static_cast<uint32_t>(t_us);
    s.acc[2] = -9.807f;
    s.flags = flags;
    return s;
}

}  // namespace

// ------------------------------------------------------- encodeEphemeris

TEST(RtcmEphemerisEncode, APx1105rEphemerisComesBackBitForBitWithItsOrbit)
{
    int n_sys[3] = {};
    int n_delay5 = 0;
    for (const auto& g : fx::kGoldens)
    {
        SCOPED_TRACE(g.label);
        const gps_eph_t e = assembled(g);
        n_delay5 += e.sys == GNSS_SYS_GAL && e.has_tgd5 != 0 ? 1 : 0;
        uint8_t msg[gnss_raw::kEphemerisPayloadMax];
        const size_t n = encodeEphemeris(e, msg, sizeof(msg));
        ASSERT_EQ(n, payloadLen(e.sys));
        EXPECT_EQ(gnss_raw::rtcmMessageType(msg, n), messageOf(e.sys));
        gps_eph_t back{};
        ASSERT_TRUE(decodeEphemeris(msg, n, fx::kWeek, back));
        expectSameEph(e, back);
        expectSameOrbit(e, back);
        // and the same bytes again from what came back: one message a set
        uint8_t again[gnss_raw::kEphemerisPayloadMax];
        ASSERT_EQ(encodeEphemeris(back, again, sizeof(again)), n);
        EXPECT_EQ(std::memcmp(msg, again, n), 0);
        n_sys[e.sys]++;
    }
    EXPECT_EQ(n_sys[GNSS_SYS_GPS], 3);
    EXPECT_EQ(n_sys[GNSS_SYS_GAL], 3);
    EXPECT_EQ(n_sys[GNSS_SYS_BDS], 3);
    // the real Galileo sets have the L5 band's delay to lose
    EXPECT_EQ(n_delay5, 3);
}

TEST(RtcmEphemerisEncode, AReceiversOwnMessageComesBackAsItsBytes)
{
    // The LC86G's messages from the rig, GPS, Galileo and BeiDou: decoded and
    // encoded again each is the receiver's own bytes, but for the fields a
    // decode does not keep, which are zero (RtcmEphemeris.h). So the layout
    // written is the one a receiver sends, not only the one decoded here.
    int n_sys[3] = {};
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        SCOPED_TRACE(i);
        const GoldenPayload& p = kGoldenRmEph[i];
        gps_eph_t e{};
        ASSERT_TRUE(decodeEphemeris(p.bytes, static_cast<size_t>(p.len), kLc86Week, e));
        uint8_t msg[gnss_raw::kEphemerisPayloadMax];
        const size_t n = encodeEphemeris(e, msg, sizeof(msg));
        ASSERT_EQ(n, static_cast<size_t>(p.len));
        std::vector<uint8_t> want(p.bytes, p.bytes + p.len);
        switch (e.sys)
        {
            case GNSS_SYS_GPS:
                clearBits(want, 32, 2);     // DF078 code on L2
                clearBits(want, 486, 2);    // DF103 L2 P data flag, DF137 fit interval
                break;
            case GNSS_SYS_GAL:
                clearBits(want, 496, 3);    // DF316 E5b signal health, DF317 E5b data validity
                clearBits(want, 502, 2);    // reserved
                break;
            default:
                break;                      // 1042: every field
        }
        EXPECT_EQ(std::vector<uint8_t>(msg, msg + n), want);
        n_sys[e.sys]++;
    }
    EXPECT_GT(n_sys[GNSS_SYS_GPS], 0);
    EXPECT_GT(n_sys[GNSS_SYS_GAL], 0);
    EXPECT_GT(n_sys[GNSS_SYS_BDS], 0);
}

TEST(RtcmEphemerisEncode, AnyMessageAReceiverCouldSendComesBackAsItsBytes)
{
    // Every field at any value its bits allow, each end of its range among
    // them: a message of random bits (and of all ones, and all zeros),
    // decoded and encoded again, is the same message but for the fields a
    // decode does not keep. So each field is written where a decode reads it,
    // with its sign and its full width.
    std::mt19937 rng(20261213u);
    const auto setBits = [](std::vector<uint8_t>& b, size_t pos, int len, uint32_t v) {
        for (int i = len - 1; i >= 0; --i, ++pos)
        {
            const uint8_t m = static_cast<uint8_t>(0x80u >> (pos & 7));
            b[pos >> 3] = ((v >> i) & 1u) ? static_cast<uint8_t>(b[pos >> 3] | m) : static_cast<uint8_t>(b[pos >> 3] & ~m);
        }
    };
    const auto getBits = [](const std::vector<uint8_t>& b, size_t pos, int len) {
        uint32_t v = 0;
        for (int i = 0; i < len; ++i, ++pos)
            v = (v << 1) | ((b[pos >> 3] >> (7 - (pos & 7))) & 1u);
        return v;
    };
    struct Kind
    {
        int sys;
        uint16_t msg;
        size_t len;
    };
    int n_done[3] = {};
    for (const Kind k : {Kind{GNSS_SYS_GPS, 1019, 61}, Kind{GNSS_SYS_GAL, 1046, 63}, Kind{GNSS_SYS_BDS, 1042, 64}})
    {
        for (int trial = 0; trial < 2000; ++trial)
        {
            SCOPED_TRACE(testing::Message() << "message " << k.msg << " trial " << trial);
            std::vector<uint8_t> msg(k.len);
            for (uint8_t& b : msg)
                b = trial == 0 ? 0xFF : (trial == 1 ? 0x00 : static_cast<uint8_t>(rng()));
            setBits(msg, 0, 12, k.msg);
            // a PRN the decode takes: 1-63, a BeiDou MEO or IGSO's 6-58
            uint32_t prn = getBits(msg, 12, 6);
            if (k.sys == GNSS_SYS_BDS)
                prn = 6 + prn % 53;
            else if (prn == 0)
                prn = 1 + static_cast<uint32_t>(trial % 63);
            setBits(msg, 12, 6, prn);
            if (k.sys == GNSS_SYS_GPS && getBits(msg, 472, 8) == 0x80)
                setBits(msg, 472, 8, 0x7F);          // DF101's "not available" has its own test
            if (k.sys == GNSS_SYS_BDS)
                setBits(msg, 511, 1, 0);             // past the message's 511 bits: padding
            gps_eph_t e{};
            ASSERT_TRUE(decodeEphemeris(msg.data(), msg.size(), 2440, e));
            uint8_t out[gnss_raw::kEphemerisPayloadMax];
            const size_t n = encodeEphemeris(e, out, sizeof(out));
            ASSERT_EQ(n, k.len);
            std::vector<uint8_t> want = msg;
            switch (k.sys)
            {
                case GNSS_SYS_GPS:
                    clearBits(want, 32, 2);          // DF078
                    clearBits(want, 486, 2);         // DF103, DF137
                    break;
                case GNSS_SYS_GAL:
                    clearBits(want, 496, 3);         // DF316, DF317
                    clearBits(want, 502, 2);         // reserved
                    break;
                default:
                    break;                           // every field
            }
            ASSERT_EQ(std::vector<uint8_t>(out, out + n), want);
            // and what the message says comes back, every field
            gps_eph_t back{};
            ASSERT_TRUE(decodeEphemeris(out, n, 2440, back));
            expectSameEph(e, back);
            n_done[k.sys]++;
        }
    }
    EXPECT_EQ(n_done[GNSS_SYS_GPS], 2000);
    EXPECT_EQ(n_done[GNSS_SYS_GAL], 2000);
    EXPECT_EQ(n_done[GNSS_SYS_BDS], 2000);
}

TEST(RtcmEphemerisEncode, ExactOrNothing)
{
    const std::vector<gps_eph_t> sets = fixtureSets();
    const gps_eph_t gps = sets[0], gal = sets[3], bds = sets[6];
    ASSERT_EQ(gps.sys, GNSS_SYS_GPS);
    ASSERT_EQ(gal.sys, GNSS_SYS_GAL);
    ASSERT_EQ(bds.sys, GNSS_SYS_BDS);
    uint8_t msg[gnss_raw::kEphemerisPayloadMax];
    const auto refused = [&msg](const gps_eph_t& e, size_t cap = sizeof(msg)) {
        std::memset(msg, 0xA5, sizeof(msg));
        const size_t n = encodeEphemeris(e, msg, cap);
        for (uint8_t b : msg)
            if (b != 0xA5)
                return false;                       // it wrote something
        return n == 0;
    };
    // as they are, they encode
    EXPECT_FALSE(refused(gps));
    EXPECT_FALSE(refused(gal));
    EXPECT_FALSE(refused(bds));
    EXPECT_EQ(encodeEphemeris(gps, nullptr, 64), 0u);

    gps_eph_t e = gps;
    e.valid = 0;
    EXPECT_TRUE(refused(e));
    e = gps;
    e.week = 0;                                     // no week: a replay could not check it
    EXPECT_TRUE(refused(e));
    e = gps;
    e.prn = 0;
    EXPECT_TRUE(refused(e));
    e.prn = 64;
    EXPECT_TRUE(refused(e));
    // a room one byte short
    EXPECT_TRUE(refused(gps, 60));
    EXPECT_TRUE(refused(gal, 62));
    EXPECT_TRUE(refused(bds, 63));
    // other systems: no message here that a replay reads back
    e = gps;
    e.sys = GNSS_SYS_GLO;
    EXPECT_TRUE(refused(e));
    e.sys = GNSS_SYS_QZS;
    EXPECT_TRUE(refused(e));
    // a BeiDou GEO: the decode refuses it, so nothing is written for one
    EXPECT_TRUE(refused(as(bds, 5)));
    EXPECT_TRUE(refused(as(bds, 59)));
    EXPECT_FALSE(refused(as(bds, 6)));
    EXPECT_FALSE(refused(as(bds, 58)));
    // a field that is not a whole number of its message's units
    e = gps;
    e.sqrt_a += 1.0e-7;                             // a twentieth of 2^-19
    EXPECT_TRUE(refused(e));
    e = gal;
    e.toe += 1.0;                                   // Galileo's toe counts minutes
    EXPECT_TRUE(refused(e));
    e = bds;
    e.af0 *= 1.0 + 1.0e-9;
    e.af0 += 3.0e-11;                               // a quarter of 2^-33
    EXPECT_TRUE(refused(e));
    // ... or does not fit its bits
    e = gps;
    e.crs = 1024.0;                                 // 2^15 of its 2^-5 m: one past the 16 bits
    EXPECT_TRUE(refused(e));
    e.crs = -1024.0;                                // the most negative: fits
    EXPECT_FALSE(refused(e));
    e = gps;
    e.toe = kWeekS + 16.0 * 65536.0;                // past the 16 bits of 16 s
    EXPECT_TRUE(refused(e));
    e = gps;
    e.health = 64;
    EXPECT_TRUE(refused(e));
    e = gps;
    e.iodc = 1024;
    EXPECT_TRUE(refused(e));
    e = gps;
    e.tgd = -128.0 * std::ldexp(1.0, -31);          // RTCM's "not available": would come back as 0
    EXPECT_TRUE(refused(e));
    e = gal;
    e.health = 8;                                   // beyond E1-B's two bits and one
    EXPECT_TRUE(refused(e));
    e = gal;
    e.iodc = e.iode + 1;                            // one IODnav in the message
    EXPECT_TRUE(refused(e));
    e = bds;
    e.health = 2;
    EXPECT_TRUE(refused(e));
    e = bds;
    e.week = 1355;                                  // before BeiDou time began
    EXPECT_TRUE(refused(e));
    // the L5 band's delay: a decode reads 0 as none, so a set that says it has
    // one of 0, or has one and says not, would come back as another
    for (const gps_eph_t& set : {gal, bds})
    {
        const double unit = set.sys == GNSS_SYS_GAL ? std::ldexp(1.0, -32) : 1e-10;
        e = set;
        e.has_tgd5 = 1;
        e.tgd5 = -512.0 * unit;
        EXPECT_FALSE(refused(e));
        e.tgd5 = 512.0 * unit;                      // one past the 10 bits
        EXPECT_TRUE(refused(e));
        e.tgd5 = 20.5 * unit;
        EXPECT_TRUE(refused(e));
        e.tgd5 = 0.0;
        EXPECT_TRUE(refused(e));
        e.has_tgd5 = 0;
        EXPECT_FALSE(refused(e));
        e.tgd5 = 20.0 * unit;
        EXPECT_TRUE(refused(e));
    }
    // a B-CNAV1 set with its rates: 1042 has no field for them, and without
    // them its orbit is metres off
    e = bds;
    e.rates = 1;
    EXPECT_TRUE(refused(e));
    // not a number
    e = gps;
    e.af1 = std::numeric_limits<double>::quiet_NaN();
    EXPECT_TRUE(refused(e));
    e = gps;
    e.m0 = std::numeric_limits<double>::infinity();
    EXPECT_TRUE(refused(e));
}

TEST(RtcmEphemerisEncode, ASetAcrossTheWeeksTurnKeepsItsToesWeekAndAReplayTakesIt)
{
    // A driver's week is the toe's own (SkyTraqNav.h); a receiver's message
    // carries the week it was sent in. They differ only across the week's
    // turn, and the stage a replay files the message with (its RTCM rule,
    // eph_week_check.h) takes the toe's own week there too.
    const std::vector<gps_eph_t> sets = fixtureSets();
    {
        // GPS: sent late on Saturday for a toe an hour into the next week
        gps_eph_t e = sets[0];
        e.toe = e.toc = 3600.0;
        e.week = fx::kWeek + 1;
        const TimedRawEpoch now = epochAt(kWeekS - 1800.0);
        RawGnssMeasStage flight, replay;
        flight.see(now);
        replay.see(now);
        ASSERT_TRUE(flight.addEphemeris(e));
        uint8_t msg[gnss_raw::kEphemerisPayloadMax];
        const size_t n = encodeEphemeris(e, msg, sizeof(msg));
        ASSERT_EQ(n, 61u);
        gps_eph_t back{};
        ASSERT_TRUE(decodeEphemeris(msg, n, fx::kWeek, back));
        EXPECT_EQ(back.week, fx::kWeek + 1);
        expectSameEph(e, back);
        EXPECT_TRUE(replay.onEphemeris(msg, n));
        EXPECT_EQ(replay.stats().eph_bad, 0u);
        EXPECT_NE(replay.ephemerides().select(GNSS_SYS_GPS, e.prn, 600.0), nullptr);
    }
    {
        // Galileo: a toe ten minutes before the turn, the receiver just past it
        gps_eph_t e = sets[3];
        e.toe = e.toc = kWeekS - 600.0;
        e.week = fx::kWeek;
        const TimedRawEpoch now = epochAt(300.0, static_cast<uint16_t>(fx::kWeek + 1));
        RawGnssMeasStage flight, replay;
        flight.see(now);
        replay.see(now);
        ASSERT_TRUE(flight.addEphemeris(e));
        uint8_t msg[gnss_raw::kEphemerisPayloadMax];
        const size_t n = encodeEphemeris(e, msg, sizeof(msg));
        ASSERT_EQ(n, 63u);
        gps_eph_t back{};
        ASSERT_TRUE(decodeEphemeris(msg, n, fx::kWeek + 1, back));
        EXPECT_EQ(back.week, fx::kWeek);
        expectSameEph(e, back);
        EXPECT_TRUE(replay.onEphemeris(msg, n));
        EXPECT_EQ(replay.stats().eph_bad, 0u);
    }
    {
        // and a copy a week old is still refused by a replay, as in flight
        gps_eph_t e = sets[0];
        e.week = fx::kWeek - 1;
        RawGnssMeasStage flight, replay;
        flight.see(epochAt(kTow));
        replay.see(epochAt(kTow));
        EXPECT_FALSE(flight.addEphemeris(e));
        uint8_t msg[gnss_raw::kEphemerisPayloadMax];
        const size_t n = encodeEphemeris(e, msg, sizeof(msg));
        ASSERT_EQ(n, 61u);
        EXPECT_FALSE(replay.onEphemeris(msg, n));
    }
}

// --------------------------------------------------- EphemerisStore::standIn

TEST(EphemerisStoreStandIn, HeldAloneItAnswersAsTheWholeStore)
{
    // One satellite's two issues, each healthy or flagged, the time swept
    // from 3 h before the first toe to 3 h past the second: the pad context
    // keeps one frame a satellite, and a replay's store filled from it must
    // place or refuse the satellite as the flight's store did.
    const gps_eph_t base = assembled(fx::kGoldens[0]);
    const int sys = base.sys, prn = base.prn;
    int placed = 0, refused = 0, older_kept = 0;
    for (double toe0 : {302400.0, kWeekS - 3600.0})      // midweek; across the week's turn
        for (double gap : {7200.0, 600.0, 14400.0})      // GPS's 2 h, a Galileo batch, an issue missed
            for (int h0 : {0, 1})
                for (int h1 : {0, 1})
                {
                    gps_eph_t a = base, b = base;
                    a.toe = a.toc = towWrap(toe0);
                    a.iode = 10;
                    a.health = h0;
                    b.toe = b.toc = towWrap(toe0 + gap);
                    b.iode = 11;
                    b.health = h1;
                    EphemerisStore whole;
                    ASSERT_TRUE(whole.add(a));
                    ASSERT_TRUE(whole.add(b));
                    for (double dt = -10800.0; dt <= gap + 10800.0; dt += 150.0)
                    {
                        const double t = towWrap(toe0 + dt);
                        const gps_eph_t* want = whole.select(sys, prn, t);
                        const gps_eph_t* one = whole.standIn(sys, prn, t);
                        ASSERT_NE(one, nullptr);
                        EphemerisStore alone;
                        ASSERT_TRUE(alone.add(*one));
                        const gps_eph_t* got = alone.select(sys, prn, t);
                        ASSERT_EQ(got != nullptr, want != nullptr)
                            << "toe0 " << toe0 << " gap " << gap << " health " << h0 << h1 << " dt " << dt;
                        if (want != nullptr)
                        {
                            EXPECT_EQ(got->iode, want->iode);
                            EXPECT_EQ(got->toe, want->toe);
                            placed++;
                            older_kept += want->iode == 10 ? 1 : 0;
                        }
                        else
                        {
                            refused++;
                        }
                    }
                }
    EXPECT_GT(placed, 100);
    EXPECT_GT(refused, 100);
    EXPECT_GT(older_kept, 50);          // the issue before the latest, while it is the nearer
    // none held for the satellite: none
    EphemerisStore s;
    EXPECT_EQ(s.standIn(sys, prn, kTow), nullptr);
    ASSERT_TRUE(s.add(base));
    EXPECT_EQ(s.standIn(sys, prn + 1, kTow), nullptr);
    EXPECT_EQ(s.standIn(GNSS_SYS_GAL, prn, kTow), nullptr);
    // one held, a day from its toe: still it (select refuses it by its age, and so does a store of it alone)
    EXPECT_EQ(s.select(sys, prn, towWrap(base.toe + 86400.0)), nullptr);
    ASSERT_NE(s.standIn(sys, prn, towWrap(base.toe + 86400.0)), nullptr);
    EXPECT_EQ(s.standIn(sys, prn, towWrap(base.toe + 86400.0))->iode, base.iode);
}

// --------------------------------------------------------------- PadEphRelay

TEST(PadEphRelay, ABurstLargerThanTheRingLosesNothing)
{
    // The driver's sets come many at once (every satellite's subframes end
    // together) and the ring to the filter's task holds 8: 30 satellites'
    // sets, the filter's task taking three a turn.
    std::vector<gps_eph_t> sets = fixtureSets();
    for (int prn = 1; prn <= 9; ++prn)
        sets.push_back(as(sets[0], prn));            // GPS 1-9 (10, 23 and 32 are the fixture's)
    for (int prn = 20; prn <= 25; ++prn)
        sets.push_back(as(sets[3], prn));            // Galileo 20-25
    for (int prn = 30; prn <= 35; ++prn)
        sets.push_back(as(sets[6], prn));            // BeiDou 30-35
    ASSERT_EQ(sets.size(), 30u);

    RawGnssMeasStage stage;
    stage.see(epochAt(kTow));
    PadEphRelay relay;
    SpscRing<ShadowEphFrame, 8> ring;
    for (const gps_eph_t& e : sets)
    {
        ASSERT_TRUE(stage.addEphemeris(e));
        relay.note(e.sys, e.prn);
    }
    EXPECT_EQ(relay.due(), 30);

    std::vector<ShadowEphFrame> got;
    int turns = 0, most = 0;
    while (relay.due() > 0)
    {
        const int n = relay.pump(stage, ring);
        most = n > most ? n : most;
        ShadowEphFrame f;
        for (int k = 0; k < 3 && ring.pop(f); ++k)
            got.push_back(f);
        ASSERT_LT(++turns, 100);
    }
    ShadowEphFrame f;
    while (ring.pop(f))
        got.push_back(f);
    EXPECT_EQ(most, 8);                              // the ring filled
    EXPECT_GT(turns, 5);                             // and the rest waited for room
    EXPECT_EQ(ring.dropped(), 0u);                   // a wait, never a drop
    EXPECT_EQ(relay.sent(), 30u);
    EXPECT_EQ(relay.refused(), 0u);
    EXPECT_EQ(relay.pump(stage, ring), 0);           // nothing due: nothing more

    // every satellite's frame once, and each its own set
    ASSERT_EQ(got.size(), sets.size());
    std::set<std::pair<int, int>> seen;
    for (const ShadowEphFrame& fr : got)
    {
        EXPECT_EQ(fr.len, payloadLen(decoded(fr).sys));
        const gps_eph_t back = decoded(fr);
        ASSERT_TRUE(seen.insert({back.sys, back.prn}).second) << "sys " << back.sys << " prn " << back.prn;
        bool found = false;
        for (const gps_eph_t& e : sets)
            if (e.sys == back.sys && e.prn == back.prn)
            {
                found = true;
                expectSameEph(e, back);
            }
        EXPECT_TRUE(found);
    }
}

TEST(PadEphRelay, NothingGoesUntilTheStageHasATimeToPickBy)
{
    // Sets a receiver sends before its first epoch (its stored copies) wait:
    // the pick among a satellite's two is by the receiver's time.
    const std::vector<gps_eph_t> sets = fixtureSets();
    RawGnssMeasStage stage;
    PadEphRelay relay;
    SpscRing<ShadowEphFrame, 8> ring;
    for (const gps_eph_t& e : sets)
    {
        ASSERT_TRUE(stage.addEphemeris(e));
        relay.note(e.sys, e.prn);
    }
    ASSERT_FALSE(stage.timeKnown());
    EXPECT_EQ(stage.padEphemeris(sets[0].sys, sets[0].prn), nullptr);
    EXPECT_EQ(relay.pump(stage, ring), 0);
    ShadowEphFrame f;
    EXPECT_FALSE(relay.take(stage, f));
    EXPECT_EQ(relay.due(), 9);                       // still due
    EXPECT_EQ(relay.sent(), 0u);

    stage.see(epochAt(kTow));
    ASSERT_TRUE(stage.timeKnown());
    EXPECT_EQ(relay.pump(stage, ring), 8);           // the ring's worth
    EXPECT_EQ(relay.due(), 1);
    ASSERT_TRUE(ring.pop(f));
    EXPECT_EQ(relay.pump(stage, ring), 1);
    EXPECT_EQ(relay.due(), 0);
    EXPECT_EQ(relay.sent(), 9u);
    EXPECT_EQ(ring.dropped(), 0u);
}

TEST(PadEphRelay, TheSetThatGoesIsTheOneTheStagePlacesTheSatelliteBy)
{
    // GPS uploads a new issue about 2 h before its toe: for its first hour
    // the issue before it is the nearer, and the one the stage places the
    // satellite by. That one is the pad context's, not the one just handed
    // over; once the new one is the nearer it takes its place, the driver
    // handing each set over again every 30 s.
    const gps_eph_t base = assembled(fx::kGoldens[0]);
    gps_eph_t older = base, newer = base;
    older.toe = older.toc = base.toe - 7200.0;
    older.iode = 31;
    older.iodc = 31;
    newer.iode = 32;
    newer.iodc = 32;
    const double t_upload = older.toe + 300.0;       // the newer issue's first minutes
    RawGnssMeasStage stage;
    stage.see(epochAt(t_upload));
    PadEphRelay relay;
    SpscRing<ShadowEphFrame, 8> ring;
    gnss_raw::EphemerisFrames frames;                // the filter task's, for the pad context
    ShadowEphFrame f;
    const auto pumpInto = [&]() {
        int n = relay.pump(stage, ring);
        while (ring.pop(f))
            EXPECT_TRUE(frames.add(f.data, f.len));
        return n;
    };

    ASSERT_TRUE(stage.addEphemeris(older));
    relay.note(older.sys, older.prn);
    EXPECT_EQ(pumpInto(), 1);
    EXPECT_EQ(decoded(f).iode, 31);
    ASSERT_TRUE(stage.addEphemeris(newer));
    relay.note(newer.sys, newer.prn);
    EXPECT_EQ(pumpInto(), 1);
    EXPECT_EQ(decoded(f).iode, 31);                  // still the one in use
    EXPECT_EQ(decoded(f).toe, older.toe);
    EXPECT_EQ(frames.count(), 1);                    // one frame a satellite
    {
        // a replay's store, from that one frame, places the satellite as the flight's did
        RawGnssMeasStage replay;
        replay.see(epochAt(t_upload));
        ASSERT_TRUE(replay.onEphemeris(f.data, f.len));
        const gps_eph_t* in_flight = stage.ephemerides().select(base.sys, base.prn, t_upload);
        const gps_eph_t* in_replay = replay.ephemerides().select(base.sys, base.prn, t_upload);
        ASSERT_NE(in_flight, nullptr);
        ASSERT_NE(in_replay, nullptr);
        expectSameEph(*in_flight, *in_replay);
    }

    // an hour on, the newer is the nearer: the driver's next handing over brings it
    stage.see(epochAt(older.toe + 3700.0));
    ASSERT_TRUE(stage.addEphemeris(newer));          // a repeat: taken, nothing new filed
    relay.note(newer.sys, newer.prn);
    EXPECT_EQ(pumpInto(), 1);
    EXPECT_EQ(decoded(f).iode, 32);
    EXPECT_EQ(frames.count(), 1);                    // in the older one's place
    uint8_t framed[PCX_EPH_MAX_FRAME];
    const size_t n = frames.frame(0, framed, sizeof(framed));
    ASSERT_EQ(n, 61u + 6u);
    gps_eph_t kept{};
    ASSERT_TRUE(decodeEphemeris(framed + 3, n - 6, fx::kWeek, kept));
    EXPECT_EQ(kept.iode, 32);

    // a later issue that is flagged refuses the satellite: it is the one that goes
    gps_eph_t flagged = newer;
    flagged.health = 1;
    ASSERT_TRUE(stage.addEphemeris(flagged));        // the same issue, its health changed
    stage.see(epochAt(t_upload));                    // back where the older issue is the nearer
    EXPECT_EQ(stage.ephemerides().select(base.sys, base.prn, t_upload), nullptr);
    relay.note(flagged.sys, flagged.prn);
    EXPECT_EQ(pumpInto(), 1);
    EXPECT_EQ(decoded(f).iode, 32);
    EXPECT_EQ(decoded(f).health, 1);
}

TEST(PadEphRelay, ABeiDouSatellitesIsPickedInBeiDousTime)
{
    // Two issues an hour apart and the receiver's time within 14 s of their
    // midpoint, the seconds between GPS time and BeiDou's: the pick is the
    // builder's, made in BeiDou time, so it changes 14 s of GPS time after
    // the toes' own midpoint.
    const gps_eph_t base = assembled(fx::kGoldens[6]);
    ASSERT_EQ(base.sys, GNSS_SYS_BDS);
    gps_eph_t older = base, newer = base;
    older.toe = older.toc = base.toe - 3600.0;
    older.iode = older.iodc = 3;
    newer.iode = newer.iodc = 4;
    const double mid = older.toe + 1800.0;           // s of BeiDou's week
    RawGnssMeasStage stage;
    stage.see(epochAt(mid));
    ASSERT_TRUE(stage.addEphemeris(older));
    ASSERT_TRUE(stage.addEphemeris(newer));
    EphemerisStore store;
    ASSERT_TRUE(store.add(older));
    ASSERT_TRUE(store.add(newer));
    for (const double gps : {-7.0, 1.0, 7.0, 13.0, 15.0, 21.0})
    {
        SCOPED_TRACE(gps);
        stage.see(epochAt(mid + gps));
        const gps_eph_t* pad = stage.padEphemeris(GNSS_SYS_BDS, base.prn);
        const gps_eph_t* flown = store.select(GNSS_SYS_BDS, base.prn, mid + gps + BDT_MINUS_GPST);
        ASSERT_NE(pad, nullptr);
        ASSERT_NE(flown, nullptr);
        EXPECT_EQ(pad->iode, flown->iode);
        EXPECT_EQ(pad->iode, gps < 14.0 ? 3 : 4);
    }
}

TEST(PadEphRelay, OnlyWhatAReplayCanReadBackIsMarkedOrSent)
{
    const std::vector<gps_eph_t> sets = fixtureSets();
    RawGnssMeasStage stage;
    stage.see(epochAt(kTow));
    PadEphRelay relay;
    SpscRing<ShadowEphFrame, 8> ring;
    // GLONASS (no 1020 here), QZSS, and no PRN of the three: not marked
    relay.note(GNSS_SYS_GLO, 3);
    relay.note(GNSS_SYS_QZS, 1);
    relay.note(-1, 5);
    relay.note(GNSS_SYS_GPS, 0);
    relay.note(GNSS_SYS_GPS, 64);
    relay.note(GNSS_SYS_BDS, -3);
    EXPECT_EQ(relay.due(), 0);
    EXPECT_EQ(relay.pump(stage, ring), 0);
    // a satellite marked that the store does not hold: passed over
    relay.note(GNSS_SYS_GPS, 7);
    EXPECT_EQ(relay.due(), 1);
    EXPECT_EQ(relay.pump(stage, ring), 0);
    EXPECT_EQ(relay.due(), 0);
    EXPECT_EQ(relay.refused(), 0u);
    // a set that does not encode exactly (none of a subframe decode's): counted, not sent
    gps_eph_t odd = as(sets[0], 8);
    odd.sqrt_a += 1.0e-7;
    ASSERT_TRUE(stage.addEphemeris(odd));
    relay.note(odd.sys, odd.prn);
    relay.note(sets[1].sys, sets[1].prn);
    ASSERT_TRUE(stage.addEphemeris(sets[1]));
    EXPECT_EQ(relay.pump(stage, ring), 1);           // the good one behind it still goes
    EXPECT_EQ(relay.refused(), 1u);
    EXPECT_EQ(relay.sent(), 1u);
    EXPECT_EQ(relay.due(), 0);
    ShadowEphFrame f;
    ASSERT_TRUE(ring.pop(f));
    EXPECT_EQ(decoded(f).prn, sets[1].prn);
    EXPECT_FALSE(ring.pop(f));
}

// ------------------------------------- the whole path, as main.cpp wires it

TEST(Px1105rPadContext, ItsEphemeridesRoundTripThroughTheFlightLogsRecords)
{
    // The GNSS task's side (main.cpp rawGnssMeasTask, the PX1105R's branch):
    // the driver's assembler, the stage, the relay, the ring.
    skytraq::NavAssembler driver;
    RawGnssMeasStage stage;
    PadEphRelay relay;
    SpscRing<ShadowEphFrame, 8> ring;
    // The filter task's side: the navigation filter, its epochs built by the
    // GNSS task (so it decodes no ephemeris itself: it keeps the frames).
    RawGnssShadow::Config cfg;
    cfg.primary = true;
    cfg.external_build = true;
    RawGnssShadow sh(cfg);

    stage.see(epochAt(kTow));
    int64_t t = kT0;
    const auto tick = [&](uint8_t flags) {
        // each 5 ms: the GNSS task hands on what the ring has room for, the
        // filter's task takes what came, then steps
        (void)relay.pump(stage, ring);
        ShadowEphFrame f;
        while (ring.pop(f))
            sh.onEphemeris(f.data, f.len);
        sh.onImu(still(t, flags), t);
        t += 5000;
    };
    // every fixture satellite's subframes, as the receiver sent them; each
    // set the assembler completes goes to the stage and marks its satellite
    int completed = 0;
    for (const auto& g : fx::kGoldens)
        for (int k = 0; k < g.n_frames; ++k)
        {
            const std::vector<uint8_t> b = hex(g.frames[k]);
            gps_eph_t e{};
            int8_t iono[8];
            if (driver.add(b.data(), b.size(), fx::kWeek, e, iono) == skytraq::NavStatus::EPHEMERIS)
            {
                completed++;
                if (stage.addEphemeris(e))
                    relay.note(e.sys, e.prn);
            }
        }
    ASSERT_EQ(completed, 9);
    for (int k = 0; k < 40; ++k)
        tick(gnss_raw::kShadowLevel);
    EXPECT_EQ(relay.due(), 0);
    EXPECT_EQ(relay.sent(), 9u);
    EXPECT_EQ(ring.dropped(), 0u);
    ASSERT_EQ(sh.ephemerisFrames().count(), 9);

    // the launch, and from 6 s after it the pad context's records
    uint8_t buf[MAX_PAYLOAD];
    size_t len = 0;
    EXPECT_FALSE(sh.takePadContext(buf, sizeof(buf), len, static_cast<uint32_t>(t + 10000000)));
    const int64_t t_launch = t;
    for (int k = 0; k < 1300; ++k)                   // 6.5 s of flight
        tick(gnss_raw::kShadowInFlight);
    ASSERT_EQ(sh.stats().pad_contexts, 1u);
    EXPECT_FALSE(sh.takePadContext(buf, sizeof(buf), len, static_cast<uint32_t>(t_launch + 5999000)));
    std::vector<std::vector<uint8_t>> eph_frames;
    int records = 0;
    while (sh.takePadContext(buf, sizeof(buf), len, static_cast<uint32_t>(t)))
    {
        ASSERT_LT(++records, 100);
        ASSERT_GE(len, sizeof(PadContextHeader));
        ASSERT_LE(len, static_cast<size_t>(MAX_PAYLOAD));
        PadContextHeader h;
        std::memcpy(&h, buf, sizeof(h));
        if (h.kind != PCX_EPH)
            continue;
        EXPECT_EQ(h.part, eph_frames.size());
        EXPECT_EQ(h.parts, 9);
        eph_frames.emplace_back(buf + sizeof(h), buf + len);
    }
    ASSERT_EQ(eph_frames.size(), 9u);

    // each a whole RTCM3 frame within the record's room, as any receiver's
    for (const auto& fr : eph_frames)
    {
        ASSERT_LE(fr.size(), static_cast<size_t>(PCX_EPH_MAX_FRAME));
        ASSERT_GE(fr.size(), 6u);
        EXPECT_EQ(fr[0], 0xD3);
        const size_t n = (static_cast<size_t>(fr[1] & 0x03) << 8) | fr[2];
        ASSERT_EQ(fr.size(), n + 6);
        const uint32_t crc = gnss_raw::EphemerisFrames::crc24q(fr.data(), n + 3);
        EXPECT_EQ(fr[n + 3], static_cast<uint8_t>(crc >> 16));
        EXPECT_EQ(fr[n + 4], static_cast<uint8_t>(crc >> 8));
        EXPECT_EQ(fr[n + 5], static_cast<uint8_t>(crc));
    }

    // A replay's side (tools/raw_replay: each PEPH frame's payload to its
    // stage): the same ephemerides as the flight's stage held, and as the
    // subframes gave -- the same orbits.
    RawGnssMeasStage replay;
    replay.see(epochAt(kTow));
    for (const auto& fr : eph_frames)
        ASSERT_TRUE(replay.onEphemeris(fr.data() + 3, fr.size() - 6));
    EXPECT_EQ(replay.stats().eph_bad, 0u);
    EXPECT_EQ(replay.ephemerisSatellites(), 9);
    EXPECT_EQ(replay.ephemerisSatellites(), stage.ephemerisSatellites());
    int n_sys[3] = {};
    for (const auto& g : fx::kGoldens)
    {
        SCOPED_TRACE(g.label);
        const gps_eph_t e = assembled(g);
        const double t_sys = kTow + (e.sys == GNSS_SYS_BDS ? BDT_MINUS_GPST : 0.0);
        ASSERT_TRUE(replay.hasEphemeris(e.sys, e.prn, kTow));
        const gps_eph_t* flown = stage.ephemerides().select(e.sys, e.prn, t_sys);
        const gps_eph_t* replayed = replay.ephemerides().select(e.sys, e.prn, t_sys);
        ASSERT_NE(flown, nullptr);
        ASSERT_NE(replayed, nullptr);
        expectSameEph(*flown, *replayed);
        expectSameEph(e, *replayed);
        expectSameOrbit(e, *replayed);
        n_sys[e.sys]++;
    }
    EXPECT_EQ(n_sys[GNSS_SYS_GPS], 3);
    EXPECT_EQ(n_sys[GNSS_SYS_GAL], 3);
    EXPECT_EQ(n_sys[GNSS_SYS_BDS], 3);
}
