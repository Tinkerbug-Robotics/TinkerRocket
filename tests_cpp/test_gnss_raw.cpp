// Host tests for TR_GNSSRaw: the LC86G's RTCM broadcast ephemeris decoded,
// satellites placed, and the atmosphere modelled exactly as the bench
// prototype that scored the raw-measurement filter does (gnss repo
// sim/tinkerrocket_gnss). The reference values in fixtures/gnss_raw_golden.h
// come from that prototype, run on ephemeris payloads the Beetle's own LC86G
// sent on the COCOM rig.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "EphemerisStore.h"
#include "RtcmEphemeris.h"
#include "fixtures/gnss_raw_golden.h"
#include "gnss/atmo.h"
#include "gnss/eph.h"
#include "gnss/types.h"

using gnss_raw::EphemerisStore;
using gnss_raw::decodeEphemeris;
using gnss_raw::fullGpsWeek;
using gnss_raw::rtcmMessageType;

namespace
{

constexpr int kNearWeek = 2440;   // GPS week of 2026-10-12; the captures' sky (2026-08-29) is 2433

gps_eph_t decodeGolden(const GoldenEph& g)
{
    gps_eph_t e;
    EXPECT_TRUE(decodeEphemeris(g.payload, static_cast<size_t>(g.len), kNearWeek, e))
        << "sys " << g.sys << " prn " << g.prn;
    return e;
}

}  // namespace

TEST(GnssRawEphemeris, DecodesEveryCapturedPayloadAsThePrototypeDoes)
{
    ASSERT_EQ(kGoldenEphN, 9);
    for (int i = 0; i < kGoldenEphN; ++i)
    {
        const GoldenEph& g = kGoldenEph[i];
        SCOPED_TRACE(testing::Message() << "msg " << g.msg_type << " prn " << g.prn);
        EXPECT_EQ(rtcmMessageType(g.payload, g.len), g.msg_type);
        const gps_eph_t e = decodeGolden(g);
        EXPECT_EQ(e.valid, 1);
        EXPECT_EQ(e.sys, g.sys);
        EXPECT_EQ(e.prn, g.prn);
        EXPECT_EQ(e.iode, g.iode);
        EXPECT_EQ(e.health, g.health);
        // the same integers times the same powers of two: exact, but for sqrt(A),
        // which the prototype keeps squared
        EXPECT_EQ(e.toe, g.toe);
        EXPECT_EQ(e.toc, g.toc);
        EXPECT_NEAR(e.sqrt_a, g.sqrt_a, 1e-12 * g.sqrt_a);
        EXPECT_EQ(e.e, g.e);
        EXPECT_EQ(e.i0, g.i0);
        EXPECT_EQ(e.omega0, g.omega0);
        EXPECT_EQ(e.omega, g.omega);
        EXPECT_EQ(e.m0, g.m0);
        EXPECT_EQ(e.delta_n, g.delta_n);
        EXPECT_EQ(e.idot, g.idot);
        EXPECT_EQ(e.omega_dot, g.omega_dot);
        EXPECT_EQ(e.cuc, g.cuc);
        EXPECT_EQ(e.cus, g.cus);
        EXPECT_EQ(e.crc, g.crc);
        EXPECT_EQ(e.crs, g.crs);
        EXPECT_EQ(e.cic, g.cic);
        EXPECT_EQ(e.cis, g.cis);
        EXPECT_EQ(e.af0, g.af0);
        EXPECT_EQ(e.af1, g.af1);
        EXPECT_EQ(e.af2, g.af2);
        EXPECT_EQ(e.tgd, g.tgd);
    }
}

TEST(GnssRawEphemeris, WeeksAreWholeGpsWeeks)
{
    for (int i = 0; i < kGoldenEphN; ++i)
    {
        const gps_eph_t e = decodeGolden(kGoldenEph[i]);
        // 2026-08-29 is in GPS week 2433; toe may sit on either side of a week edge
        EXPECT_GE(e.week, 2432) << "sys " << e.sys << " prn " << e.prn;
        EXPECT_LE(e.week, 2434) << "sys " << e.sys << " prn " << e.prn;
    }
    EXPECT_EQ(fullGpsWeek(391, 2439), 2439);
    EXPECT_EQ(fullGpsWeek(391, 2100), 2439);     // within half a rollover
    EXPECT_EQ(fullGpsWeek(1023, 2048), 2047);    // the nearest, across a rollover
    EXPECT_EQ(fullGpsWeek(0, 2047), 2048);
    EXPECT_EQ(fullGpsWeek(391, 0), 391);         // no reference: as sent
}

TEST(GnssRawEphemeris, PlacesSatellitesAndClocksAsThePrototypeDoes)
{
    for (int i = 0; i < kGoldenEphN; ++i)
    {
        const GoldenEph& g = kGoldenEph[i];
        const gps_eph_t e = decodeGolden(g);
        for (int k = 0; k < 3; ++k)
        {
            SCOPED_TRACE(testing::Message() << "sys " << g.sys << " prn " << g.prn << " t " << g.t[k]);
            double pos[3], vel[3], clk = 0.0;
            gps_sat_pos(&e, g.t[k], pos, vel, &clk);
            for (int a = 0; a < 3; ++a)
                EXPECT_NEAR(pos[a], g.pos[k][a], 1e-3);        // 1 mm
            EXPECT_NEAR(clk, g.clk[k], 1e-12);                 // 0.3 mm of range
            const double speed = std::sqrt(vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2]);
            EXPECT_GT(speed, 2000.0);                           // ECEF speed of a MEO/IGSO satellite
            EXPECT_LT(speed, 4500.0);
        }
    }
}

TEST(GnssRawEphemeris, RefusesWhatItCannotPlace)
{
    const GoldenEph* gps = nullptr;
    const GoldenEph* bds = nullptr;
    for (int i = 0; i < kGoldenEphN; ++i)
    {
        if (kGoldenEph[i].msg_type == 1019 && gps == nullptr) gps = &kGoldenEph[i];
        if (kGoldenEph[i].msg_type == 1042 && bds == nullptr) bds = &kGoldenEph[i];
    }
    ASSERT_NE(gps, nullptr);
    ASSERT_NE(bds, nullptr);
    gps_eph_t e;
    // one byte short of the 488 bits
    EXPECT_FALSE(decodeEphemeris(gps->payload, 60, kNearWeek, e));
    // a BeiDou GEO (PRN 3): its D2 orbit is not the Keplerian set gnss/eph.h places
    uint8_t geo[64];
    std::memcpy(geo, bds->payload, sizeof(geo));
    geo[1] = static_cast<uint8_t>((geo[1] & 0xF0) | (3 >> 2));     // DF488 spans bits 12..17
    geo[2] = static_cast<uint8_t>((geo[2] & 0x3F) | ((3 & 0x3) << 6));
    EXPECT_FALSE(decodeEphemeris(geo, static_cast<size_t>(bds->len), kNearWeek, e));
    // an MSM7 (1077) header is not an ephemeris
    const uint8_t msm[] = {0x43, 0x50, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    EXPECT_EQ(rtcmMessageType(msm, sizeof(msm)), 1077);
    EXPECT_FALSE(decodeEphemeris(msm, sizeof(msm), kNearWeek, e));
    EXPECT_FALSE(decodeEphemeris(nullptr, 0, kNearWeek, e));
}

TEST(GnssRawAtmosphere, KlobucharMatchesThePrototype)
{
    gps_iono_t io;
    for (int k = 0; k < 4; ++k)
    {
        io.alpha[k] = kGoldenIon[k];
        io.beta[k] = kGoldenIon[4 + k];
    }
    io.valid = 1;
    for (int i = 0; i < kGoldenAtmoN; ++i)
    {
        const GoldenAtmo& a = kGoldenAtmo[i];
        EXPECT_NEAR(iono_klobuchar(&io, a.lat, a.lon, a.az, a.el, a.tod), a.iono, 1e-6) << "point " << i;
    }
}

TEST(GnssRawAtmosphere, SaastamoinenMatchesThePrototypeToAMillimetre)
{
    // The prototype carries SignalSim's dry constant (0.0022767, what the rig's
    // files were made with); the receiver keeps Saastamoinen's 0.0022768. That
    // is 1 mm at 5 degrees, nothing at the zenith.
    for (int i = 0; i < kGoldenAtmoN; ++i)
    {
        const GoldenAtmo& a = kGoldenAtmo[i];
        EXPECT_NEAR(tropo_saastamoinen(a.lat, a.h, a.el), a.tropo, 2e-3) << "point " << i;
    }
    EXPECT_EQ(tropo_saastamoinen(0.7, 41000.0, 0.5), 0.0);    // above the troposphere's 40 km
    EXPECT_EQ(tropo_saastamoinen(0.7, 100.0, -0.1), 0.0);     // below the horizon
}

TEST(GnssRawAtmosphere, LowGroundHasSeaLevelsDelay)
{
    // Ground under the ellipsoid, to the Dead Sea's shore and past it, has sea
    // level's delay, with no step on the way down to it: at -100 m it once
    // ended, 2.4 m at the zenith and 28 m at 5 degrees. Only a height no place
    // has gets none.
    for (const double el : {5.0 * M_PI / 180.0, 0.5, M_PI / 2.0})
    {
        const double sea = tropo_saastamoinen(0.55, 0.0, el);
        EXPECT_GT(sea, 2.3);
        for (const double h : {-1.0, -50.0, -99.0, -101.0, -130.0, -430.0, -900.0})
            EXPECT_EQ(tropo_saastamoinen(0.55, h, el), sea) << "h " << h << " el " << el;
        EXPECT_EQ(tropo_saastamoinen(0.55, -6.3e6, el), 0.0);
    }
}

TEST(GnssRawGeodesy, Wgs84MatchesThePrototype)
{
    for (int i = 0; i < kGoldenGeoN; ++i)
    {
        const GoldenGeo& g = kGoldenGeo[i];
        double x[3];
        geo_to_ecef(g.lat, g.lon, g.h, x);
        EXPECT_NEAR(x[0], g.x, 1e-6);
        EXPECT_NEAR(x[1], g.y, 1e-6);
        EXPECT_NEAR(x[2], g.z, 1e-6);
        double lat, lon, h;
        ecef_to_geo(x, &lat, &lon, &h);
        EXPECT_NEAR(lat, g.lat, 1e-11);
        EXPECT_NEAR(lon, g.lon, 1e-11);
        EXPECT_NEAR(h, g.h, 1e-4);
    }
    // straight up from the pad is elevation 90 degrees
    double x[3], up[3], az, el;
    geo_to_ecef(0.6888, -1.3141, 0.0, x);
    up[0] = std::cos(0.6888) * std::cos(-1.3141);
    up[1] = std::cos(0.6888) * std::sin(-1.3141);
    up[2] = std::sin(0.6888);
    gnss_az_el(0.6888, -1.3141, up, &az, &el);
    EXPECT_NEAR(el, M_PI / 2.0, 1e-9);
}

TEST(GnssRawEphemerisStore, SelectsTheNearestHealthyEphemeris)
{
    EphemerisStore store;
    for (int i = 0; i < kGoldenEphN; ++i)
        EXPECT_TRUE(store.add(decodeGolden(kGoldenEph[i])));
    EXPECT_EQ(store.size(), static_cast<size_t>(kGoldenEphN));
    EXPECT_EQ(store.satellites(GNSS_SYS_GPS), 3);
    EXPECT_EQ(store.satellites(GNSS_SYS_GAL), 3);
    EXPECT_EQ(store.satellites(GNSS_SYS_BDS), 3);

    const GoldenEph& g = kGoldenEph[0];
    gps_eph_t e = decodeGolden(g);
    EXPECT_FALSE(store.add(e));                               // a repeat is ignored
    ASSERT_NE(store.select(g.sys, g.prn, g.toe + 600.0), nullptr);
    EXPECT_EQ(store.select(g.sys, g.prn, g.toe + 600.0)->toe, g.toe);
    EXPECT_EQ(store.select(g.sys, g.prn, g.toe + 7300.0), nullptr);     // past 2 h
    EXPECT_EQ(store.select(g.sys, 31, g.toe), nullptr);                // a satellite never filed
    EXPECT_EQ(store.select(GNSS_SYS_GAL, g.prn, g.toe), nullptr);      // the PRN under another system

    // the next upload: selected for times nearer it, the old one kept for the epochs before
    gps_eph_t next = e;
    next.toe = e.toe + 7200.0;
    next.iode = (e.iode + 1) & 0xFF;
    EXPECT_TRUE(store.add(next));
    EXPECT_EQ(store.select(g.sys, g.prn, e.toe + 3000.0)->toe, e.toe);
    EXPECT_EQ(store.select(g.sys, g.prn, e.toe + 4000.0)->toe, next.toe);

    // a third replaces the oldest; one older than both is refused
    gps_eph_t third = next;
    third.toe = next.toe + 7200.0;
    third.iode = (next.iode + 1) & 0xFF;
    EXPECT_TRUE(store.add(third));
    EXPECT_EQ(store.select(g.sys, g.prn, e.toe), nullptr);
    gps_eph_t stale = e;
    stale.toe = e.toe - 7200.0;
    stale.iode = (e.iode + 7) & 0xFF;
    EXPECT_FALSE(store.add(stale));

    // an unhealthy one is never selected
    gps_eph_t sick = decodeGolden(kGoldenEph[1]);
    sick.toe += 7200.0;
    sick.iode = (sick.iode + 1) & 0xFF;
    sick.health = 1;
    EXPECT_TRUE(store.add(sick));
    EXPECT_EQ(store.select(sick.sys, sick.prn, sick.toe), nullptr);
}

// #1791: a copy of a held issue (same IODE and toe) whose only change is its
// health. A Galileo satellite's E1-B status travels in word type 5, apart
// from the IODnav in words 1-4, so a receiver re-sends the issue with the new
// health. The store dropped it as a repeat: a satellite flagged unhealthy was
// fused until its next issue (about 10 min for Galileo, up to 2 h for GPS),
// and one cleared stayed refused as long.
namespace
{

const GoldenEph& goldenOf(int msg_type)
{
    for (int i = 0; i < kGoldenEphN; ++i)
        if (kGoldenEph[i].msg_type == msg_type)
            return kGoldenEph[i];
    ADD_FAILURE() << "no golden " << msg_type;
    return kGoldenEph[0];
}

// the golden payload with `len` bits at bit `pos` set to v, MSB first, decoded
gps_eph_t decodeWithBits(const GoldenEph& g, int pos, int len, uint32_t v)
{
    uint8_t b[96];
    std::memcpy(b, g.payload, static_cast<size_t>(g.len));
    for (int k = 0; k < len; ++k)
    {
        const int bit = pos + k;
        const uint8_t mask = static_cast<uint8_t>(0x80u >> (bit % 8));
        if ((v >> (len - 1 - k)) & 1u)
            b[bit / 8] |= mask;
        else
            b[bit / 8] &= static_cast<uint8_t>(~mask);
    }
    gps_eph_t e;
    EXPECT_TRUE(decodeEphemeris(b, static_cast<size_t>(g.len), kNearWeek, e));
    return e;
}

}  // namespace

TEST(GnssRawEphemerisStore, ACopyOfAHeldIssueGivesItsHealth)
{
    // Galileo through RTCM 1046: DF287 E1-B signal health (2 bits at 499),
    // DF288 E1-B data validity (bit 501), the rest of the issue unchanged
    const GoldenEph& g = goldenOf(1046);
    const gps_eph_t healthy = decodeGolden(g);
    ASSERT_EQ(healthy.health, 0);
    const gps_eph_t flagged = decodeWithBits(g, 499, 3, 0x2);   // HS 1: out of service
    ASSERT_EQ(flagged.health, 2);
    ASSERT_EQ(flagged.iode, healthy.iode);
    ASSERT_EQ(flagged.toe, healthy.toe);

    EphemerisStore store;
    ASSERT_TRUE(store.add(healthy));
    ASSERT_NE(store.select(g.sys, g.prn, g.toe), nullptr);
    EXPECT_TRUE(store.add(flagged)) << "a change, not a repeat";
    EXPECT_EQ(store.select(g.sys, g.prn, g.toe), nullptr) << "flagged: refused from its next epoch";
    EXPECT_FALSE(store.add(flagged)) << "the same again: a repeat";
    EXPECT_EQ(store.size(), 1u);

    // and back: cleared within the issue, taken again
    EXPECT_TRUE(store.add(healthy));
    ASSERT_NE(store.select(g.sys, g.prn, g.toe), nullptr);

    // the reverse from the start: filed flagged, then cleared
    EphemerisStore other;
    ASSERT_TRUE(other.add(flagged));
    EXPECT_EQ(other.select(g.sys, g.prn, g.toe), nullptr);
    EXPECT_TRUE(other.add(healthy));
    EXPECT_NE(other.select(g.sys, g.prn, g.toe), nullptr);
}

TEST(GnssRawEphemerisStore, AGpsHealthFlipWithinAnIssueIsTakenToo)
{
    // GPS through RTCM 1019: DF102, the 6-bit SV health, at bit 480
    const GoldenEph& g = goldenOf(1019);
    const gps_eph_t healthy = decodeGolden(g);
    ASSERT_EQ(healthy.health, 0);
    const gps_eph_t sick = decodeWithBits(g, 480, 6, 63);
    ASSERT_EQ(sick.health, 63);
    EphemerisStore store;
    ASSERT_TRUE(store.add(healthy));
    EXPECT_TRUE(store.add(sick));
    EXPECT_EQ(store.select(g.sys, g.prn, g.toe), nullptr);
}

TEST(GnssRawEphemerisStore, ACopyGivesItsAccuracyButNotItsOrbitOrClock)
{
    // The first copy's orbit and clock are kept: a Galileo F/NAV copy repeats
    // the I/NAV issue with the (E1,E5a) clock (SbfNav.h refuses it at decode).
    const GoldenEph& g = goldenOf(1046);
    const gps_eph_t first = decodeGolden(g);
    EphemerisStore store;
    ASSERT_TRUE(store.add(first));

    gps_eph_t other_clock = first;
    other_clock.af0 += 1e-6;
    other_clock.tgd = 0.0;
    EXPECT_FALSE(store.add(other_clock)) << "the same health and accuracy: a repeat";
    const gps_eph_t* held = store.select(g.sys, g.prn, g.toe);
    ASSERT_NE(held, nullptr);
    EXPECT_EQ(held->af0, first.af0);
    EXPECT_EQ(held->tgd, first.tgd);

    gps_eph_t sisa = other_clock;
    sisa.ura = first.ura + 3;
    EXPECT_TRUE(store.add(sisa));
    held = store.select(g.sys, g.prn, g.toe);
    ASSERT_NE(held, nullptr);
    EXPECT_EQ(held->ura, first.ura + 3);
    EXPECT_EQ(held->af0, first.af0) << "its clock still the first copy's";
}

TEST(GnssRawEphemerisStore, ALaterIssueFlaggedRefusesTheSatelliteNow)
{
    // #1791's review: a GPS issue is broadcast about 2 h before its toe, so
    // for its first hour the issue before it is still the nearest. That one's
    // health froze when its broadcast ended; the new one's is the
    // satellite's now. Before, its flag stood unheeded for up to an hour.
    const GoldenEph& g = goldenOf(1019);
    const gps_eph_t a = decodeGolden(g);
    gps_eph_t b = a;
    b.toe = a.toe + 7200.0;
    b.toc = b.toe;
    b.iode = (a.iode + 1) & 0xFF;
    b.health = 63;
    EphemerisStore store;
    ASSERT_TRUE(store.add(a));
    ASSERT_NE(store.select(g.sys, g.prn, a.toe + 1000.0), nullptr);
    ASSERT_TRUE(store.add(b));   // first broadcast about toe_b - 2 h: a still the nearest
    EXPECT_EQ(store.select(g.sys, g.prn, a.toe + 1000.0), nullptr) << "the new issue's flag, now";
    EXPECT_EQ(store.select(g.sys, g.prn, b.toe), nullptr);
    // the new issue healthy: the old one places the satellite as before
    gps_eph_t b_ok = b;
    b_ok.health = 0;
    ASSERT_TRUE(store.add(b_ok));
    // and another satellite's later issue flagged is no matter of this one's
    gps_eph_t neighbor = b;
    neighbor.prn = g.prn % 32 + 1;
    ASSERT_TRUE(store.add(neighbor));
    const gps_eph_t* sel = store.select(g.sys, g.prn, a.toe + 1000.0);
    ASSERT_NE(sel, nullptr);
    EXPECT_EQ(sel->toe, a.toe);
    // an earlier issue flagged does not refuse the later one's times
    EphemerisStore other;
    gps_eph_t a_sick = a;
    a_sick.health = 63;
    ASSERT_TRUE(other.add(a_sick));
    ASSERT_TRUE(other.add(b_ok));
    EXPECT_EQ(other.select(g.sys, g.prn, a.toe + 1000.0), nullptr) << "its own flag, still";
    EXPECT_NE(other.select(g.sys, g.prn, b.toe), nullptr);
}

TEST(GnssRawEphemerisStore, AHealthChangeReachesOnlyTheIssueItBelongsTo)
{
    // two issues held: a flagged copy of the older leaves the newer as it was
    const GoldenEph& g = goldenOf(1046);
    const gps_eph_t older = decodeGolden(g);
    gps_eph_t newer = older;
    newer.toe = older.toe + 600.0;
    newer.iode = (older.iode + 1) & 0x3FF;
    EphemerisStore store;
    ASSERT_TRUE(store.add(older));
    ASSERT_TRUE(store.add(newer));
    gps_eph_t older_flagged = older;
    older_flagged.health = 1;
    EXPECT_TRUE(store.add(older_flagged));
    EXPECT_EQ(store.select(g.sys, g.prn, older.toe), nullptr);
    const gps_eph_t* n = store.select(g.sys, g.prn, newer.toe);
    ASSERT_NE(n, nullptr);
    EXPECT_EQ(n->health, 0);
    EXPECT_EQ(store.size(), 2u);
}

TEST(GnssRawEphemerisStore, AFullPoolDropsTheEphemerisFurthestInTime)
{
    EphemerisStore store;
    gps_eph_t e = decodeGolden(kGoldenEph[0]);
    for (size_t i = 0; i < EphemerisStore::kCapacity; ++i)
    {
        e.prn = static_cast<int>(i % 32) + 1;
        e.sys = i < 32 ? GNSS_SYS_GPS : GNSS_SYS_GAL;
        e.toe = 7200.0 * (i % 5);
        EXPECT_TRUE(store.add(e));
    }
    EXPECT_EQ(store.size(), EphemerisStore::kCapacity);
    gps_eph_t late = e;
    late.sys = GNSS_SYS_BDS;
    late.prn = 20;
    late.toe = 30000.0;
    EXPECT_TRUE(store.add(late));
    EXPECT_EQ(store.size(), EphemerisStore::kCapacity);
    EXPECT_NE(store.select(GNSS_SYS_BDS, 20, 30000.0), nullptr);
    // the dropped one had toe 0, the furthest from 30000
    int with_toe0 = 0;
    for (int prn = 1; prn <= 32; ++prn)
        with_toe0 += store.select(GNSS_SYS_GPS, prn, 0.0) != nullptr ? 1 : 0;
    EXPECT_EQ(with_toe0, 6);
}

// ---- BeiDou B-CNAV1's rates (the gnss-sdr-dev board's 4001 sub-type 9) ------------------------------------

namespace
{

// The board's own encoder's frames (the gnss repo's rtcm_tr_bds_rates_encode, pinned there too:
// receiver/tests/test_rtcm_msm.cpp B1 and B2), CRC-24Q included: a set mid-range, and one at the fields' ends.
const uint8_t kBdsRatesB1[] = {0xD3, 0x00, 0x0E, 0xFA, 0x19, 0x6C, 0x87, 0xAA, 0x8C, 0x0A,
                               0x7F, 0xF0, 0xEE, 0x00, 0x0D, 0x43, 0x10, 0x3D, 0xC9, 0xB5};
const uint8_t kBdsRatesB2[] = {0xD3, 0x00, 0x0E, 0xFA, 0x19, 0xBB, 0xFF, 0xF2, 0x74, 0xFF,
                               0xF8, 0x00, 0x00, 0x0B, 0xFF, 0xFF, 0xF0, 0x1F, 0xA8, 0xD4};
// The frame since 2026-12-21, with the B2a pilot's group delay (the gnss repo's C0 to C2): B1's set without the
// delay, with it (977 steps of 2^-34 s), and B2's with the delay at its field's end.
const uint8_t kBdsRatesC0[] = {0xD3, 0x00, 0x10, 0xFA, 0x19, 0x6C, 0x87, 0xAA, 0x8C, 0x0A, 0x7F,
                               0xF0, 0xEE, 0x00, 0x0D, 0x43, 0x10, 0x00, 0x00, 0x3C, 0xC5, 0x0A};
const uint8_t kBdsRatesC1[] = {0xD3, 0x00, 0x10, 0xFA, 0x19, 0x6C, 0x87, 0xAA, 0x8C, 0x0A, 0x7F,
                               0xF0, 0xEE, 0x00, 0x0D, 0x43, 0x18, 0x3D, 0x10, 0xA2, 0x77, 0x4B};
const uint8_t kBdsRatesC2[] = {0xD3, 0x00, 0x10, 0xFA, 0x19, 0xBB, 0xFF, 0xF2, 0x74, 0xFF, 0xF8,
                               0x00, 0x00, 0x0B, 0xFF, 0xFF, 0xF8, 0x80, 0x10, 0x2C, 0x2F, 0xC4};
constexpr double kAdotLsb = 0x1p-21, kDnDotLsb = GPS_PI_ICD * 0x1p-57, kTgdLsb = 0x1p-34;

// `bits` bits of v (two's complement) into a payload at bit `pos`, MSB first.
void putBits(uint8_t* p, int pos, int bits, int32_t v)
{
    for (int k = 0; k < bits; ++k)
    {
        const int at = pos + k;
        const uint8_t mask = static_cast<uint8_t>(0x80u >> (at & 7));
        if ((static_cast<uint32_t>(v) >> (bits - 1 - k)) & 1u)
            p[at >> 3] |= mask;
        else
            p[at >> 3] &= static_cast<uint8_t>(~mask);
    }
}

// A B-CNAV1 set as the board decodes one (a BeiDou-3 MEO's shape, C27), its rates the size the broadcast's
// are: Adot some mm/s, delta-n dot some 1e-14 rad/s^2.
gps_eph_t cnav1Set()
{
    gps_eph_t e{};
    e.valid = 1;
    e.sys = GNSS_SYS_BDS;
    e.prn = 27;
    e.week = 1085 + 1356;
    e.toe = e.toc = 345600.0;
    e.iode = 167;
    e.iodc = 423;
    e.sqrt_a = std::sqrt(27906100.0 + 3412.25);
    e.e = 6.9e-4;
    e.i0 = 0.9642;
    e.omega0 = 2.4031;
    e.omega = -0.6127;
    e.m0 = 1.1093;
    e.delta_n = 3.92e-9;
    e.idot = -2.1e-10;
    e.omega_dot = -6.71e-9;
    e.cuc = 2.3e-6, e.cus = 8.1e-6, e.crc = 187.4, e.crs = 46.9, e.cic = -3.1e-8, e.cis = 5.2e-8;
    e.af0 = -3.1e-4, e.af1 = 2.2e-11;
    e.adot = -5243 * kAdotLsb;          // -2.5 mm/s
    e.delta_n_dot = 500 * kDnDotLsb;    // 1.09e-14 rad/s^2
    e.rates = 1;
    return e;
}

// The BeiDou user algorithm for a B1C ephemeris, written out from the ICD's own table (BDS-SIS-ICD-B1C 1.0,
// table 7-8) apart from gnss/eph.c, in long double: the reference the orbit is held to.
void icdPositionB1c(const gps_eph_t& e, double t, long double pos[3])
{
    const long double mu = 3.986004418e14L, we = 7.2921150e-5L;
    const long double tk = gps_time_diff(t, e.toe);
    const long double a0 = static_cast<long double>(e.sqrt_a) * e.sqrt_a;
    const long double ak = a0 + static_cast<long double>(e.adot) * tk;
    const long double n0 = sqrtl(mu / (a0 * a0 * a0));
    const long double dna = e.delta_n + 0.5L * e.delta_n_dot * tk;
    const long double mk = e.m0 + (n0 + dna) * tk;
    long double ek = mk;
    for (int i = 0; i < 40; ++i)
        ek = mk + e.e * sinl(ek);
    const long double vk = 2.0L * atanl(sqrtl((1.0L + e.e) / (1.0L - e.e)) * tanl(ek / 2.0L));
    const long double phi = vk + e.omega;
    const long double du = e.cus * sinl(2 * phi) + e.cuc * cosl(2 * phi);
    const long double dr = e.crs * sinl(2 * phi) + e.crc * cosl(2 * phi);
    const long double di = e.cis * sinl(2 * phi) + e.cic * cosl(2 * phi);
    const long double uk = phi + du, rk = ak * (1.0L - e.e * cosl(ek)) + dr, ik = e.i0 + e.idot * tk + di;
    const long double xk = rk * cosl(uk), yk = rk * sinl(uk);
    const long double om = e.omega0 + (e.omega_dot - we) * tk - we * e.toe;
    pos[0] = xk * cosl(om) - yk * cosl(ik) * sinl(om);
    pos[1] = xk * sinl(om) + yk * cosl(ik) * cosl(om);
    pos[2] = yk * sinl(ik);
}

double offBy(const double p[3], const long double ref[3])
{
    long double s = 0.0L;
    for (int k = 0; k < 3; ++k)
        s += (p[k] - ref[k]) * (p[k] - ref[k]);
    return static_cast<double>(sqrtl(s));
}

}  // namespace

TEST(GnssRawBdsRates, DecodesTheBoardsFrames)
{
    gnss_raw::BdsRates b;
    ASSERT_TRUE(gnss_raw::decodeBdsRates(kBdsRatesB1 + 3, sizeof(kBdsRatesB1) - 6, b));
    EXPECT_EQ(b.prn, 27);
    EXPECT_EQ(b.week, 1085 + 1356);          // a full GPS week, as decodeEphemeris gives a 1042's
    EXPECT_EQ(b.toe, 345600.0);
    EXPECT_EQ(b.iode, 167);
    EXPECT_EQ(b.adot, -123456 * kAdotLsb);   // the broadcast's own integers: exact
    EXPECT_EQ(b.delta_n_dot, 54321 * kDnDotLsb);
    ASSERT_TRUE(gnss_raw::decodeBdsRates(kBdsRatesB2 + 3, sizeof(kBdsRatesB2) - 6, b));
    EXPECT_EQ(b.prn, 46);
    EXPECT_EQ(b.week, 8191 + 1356);
    EXPECT_EQ(b.toe, 604792.0);
    EXPECT_EQ(b.iode, 255);
    EXPECT_EQ(b.adot, -16777215 * kAdotLsb);
    EXPECT_EQ(b.delta_n_dot, 4194303 * kDnDotLsb);

    // not its message: a byte short, another sub-type, an ephemeris, a GEO's PRN
    gnss_raw::BdsRates keep = b;
    EXPECT_FALSE(gnss_raw::decodeBdsRates(kBdsRatesB1 + 3, sizeof(kBdsRatesB1) - 7, b));
    uint8_t other[14];
    std::memcpy(other, kBdsRatesB1 + 3, sizeof(other));
    other[1] = static_cast<uint8_t>((other[1] & 0xF0) | 4);    // sub-type 4, the ionosphere's
    EXPECT_FALSE(gnss_raw::decodeBdsRates(other, sizeof(other), b));
    std::memcpy(other, kBdsRatesB1 + 3, sizeof(other));
    other[2] = static_cast<uint8_t>((3 << 2) | (other[2] & 0x03));   // C03
    EXPECT_FALSE(gnss_raw::decodeBdsRates(other, sizeof(other), b));
    EXPECT_FALSE(gnss_raw::decodeBdsRates(kGoldenEph[0].payload, static_cast<size_t>(kGoldenEph[0].len), b));
    EXPECT_FALSE(gnss_raw::decodeBdsRates(nullptr, 0, b));
    EXPECT_EQ(b.prn, keep.prn);              // left as it was
    // and the ephemeris decoder leaves the rates' message alone
    gps_eph_t e;
    EXPECT_FALSE(decodeEphemeris(kBdsRatesB1 + 3, sizeof(kBdsRatesB1) - 6, kNearWeek, e));
}

// The frame's second half: the B2a pilot's group delay at B-CNAV1's own width. The frame before it reads as one
// without the delay.
TEST(GnssRawBdsRates, DecodesTheFramesGroupDelay)
{
    gnss_raw::BdsRates b;
    ASSERT_TRUE(gnss_raw::decodeBdsRates(kBdsRatesC0 + 3, sizeof(kBdsRatesC0) - 6, b));
    EXPECT_EQ(b.prn, 27);
    EXPECT_EQ(b.adot, -123456 * kAdotLsb);
    EXPECT_FALSE(b.has_tgd5);
    EXPECT_EQ(b.tgd5, 0.0);
    ASSERT_TRUE(gnss_raw::decodeBdsRates(kBdsRatesC1 + 3, sizeof(kBdsRatesC1) - 6, b));
    EXPECT_EQ(b.prn, 27);
    EXPECT_EQ(b.toe, 345600.0);
    EXPECT_EQ(b.delta_n_dot, 54321 * kDnDotLsb);
    EXPECT_TRUE(b.has_tgd5);
    EXPECT_EQ(b.tgd5, 977 * kTgdLsb);        // 56.9 ns: past a 1042's 51.1
    ASSERT_TRUE(gnss_raw::decodeBdsRates(kBdsRatesC2 + 3, sizeof(kBdsRatesC2) - 6, b));
    EXPECT_EQ(b.prn, 46);
    EXPECT_EQ(b.delta_n_dot, 4194303 * kDnDotLsb);
    EXPECT_TRUE(b.has_tgd5);
    EXPECT_EQ(b.tgd5, -2047 * kTgdLsb);
    // the frame before: no delay, whatever its reserved bits' place holds
    ASSERT_TRUE(gnss_raw::decodeBdsRates(kBdsRatesB1 + 3, sizeof(kBdsRatesB1) - 6, b));
    EXPECT_FALSE(b.has_tgd5);
    EXPECT_EQ(b.tgd5, 0.0);
    // the flag alone is not the delay: a 112-bit frame with that bit set has none to read
    uint8_t v0[14];
    std::memcpy(v0, kBdsRatesB1 + 3, sizeof(v0));
    putBits(v0, 108, 1, 1);
    ASSERT_TRUE(gnss_raw::decodeBdsRates(v0, sizeof(v0), b));
    EXPECT_FALSE(b.has_tgd5);
}

// The L5 band pilot's group delay out of the ephemeris messages (a 1046's BGD(E1,E5a), the board's 1042's second
// delay), and what a range on that band takes of it. 0 in either field is none.
TEST(GnssRawL5GroupDelay, ReadFromTheEphemerisMessages)
{
    const GoldenEph* gal = nullptr;
    const GoldenEph* bds = nullptr;
    const GoldenEph* gps = nullptr;
    for (int i = 0; i < kGoldenEphN; ++i)
    {
        if (kGoldenEph[i].msg_type == 1046 && gal == nullptr) gal = &kGoldenEph[i];
        if (kGoldenEph[i].msg_type == 1042 && bds == nullptr) bds = &kGoldenEph[i];
        if (kGoldenEph[i].msg_type == 1019 && gps == nullptr) gps = &kGoldenEph[i];
    }
    ASSERT_NE(gal, nullptr);
    ASSERT_NE(bds, nullptr);
    ASSERT_NE(gps, nullptr);
    const double gamma = (GNSS_FREQ_L1_HZ / GNSS_FREQ_L5_HZ) * (GNSS_FREQ_L1_HZ / GNSS_FREQ_L5_HZ);
    uint8_t m[80];
    gps_eph_t e;
    double gd = 99.0;

    // Galileo: DF312 at bit 476, 2^-32 s; the E5a range is ((f1/f5)^2 - 1) BGD(E1,E5a) longer than E1's
    ASSERT_LE(static_cast<size_t>(gal->len), sizeof(m));
    std::memcpy(m, gal->payload, static_cast<size_t>(gal->len));
    putBits(m, 476, 10, -37);
    ASSERT_TRUE(decodeEphemeris(m, static_cast<size_t>(gal->len), kNearWeek, e));
    EXPECT_EQ(e.has_tgd5, 1);
    EXPECT_EQ(e.tgd5, -37 * 0x1p-32);
    EXPECT_EQ(e.tgd, decodeGolden(*gal).tgd);            // the field beside it is where it was
    ASSERT_EQ(gps_eph_gd5(&e, &gd), 1);
    EXPECT_DOUBLE_EQ(gd, (gamma - 1.0) * -37 * 0x1p-32);
    EXPECT_NEAR(gd * 299792458.0, -2.05, 0.01);          // metres
    putBits(m, 476, 10, 0);
    ASSERT_TRUE(decodeEphemeris(m, static_cast<size_t>(gal->len), kNearWeek, e));
    EXPECT_EQ(e.has_tgd5, 0);
    EXPECT_EQ(gps_eph_gd5(&e, &gd), 0);

    // BeiDou, the board's 1042: T_GDB1Cp at bit 490 and T_GDB2ap at 500, 0.1 ns; the B2a range is their
    // difference longer than B1C's
    ASSERT_LE(static_cast<size_t>(bds->len), sizeof(m));
    std::memcpy(m, bds->payload, static_cast<size_t>(bds->len));
    putBits(m, 490, 10, 70);
    putBits(m, 500, 10, -180);
    ASSERT_TRUE(decodeEphemeris(m, static_cast<size_t>(bds->len), kNearWeek, e));
    EXPECT_EQ(e.has_tgd5, 1);
    EXPECT_DOUBLE_EQ(e.tgd, 70e-10);
    EXPECT_DOUBLE_EQ(e.tgd5, -180e-10);
    ASSERT_EQ(gps_eph_gd5(&e, &gd), 1);
    EXPECT_DOUBLE_EQ(gd, -250e-10);
    putBits(m, 500, 10, 0);
    ASSERT_TRUE(decodeEphemeris(m, static_cast<size_t>(bds->len), kNearWeek, e));
    EXPECT_EQ(e.has_tgd5, 0);
    EXPECT_EQ(gps_eph_gd5(&e, &gd), 0);

    // GPS: LNAV has no L5 term
    e = decodeGolden(*gps);
    EXPECT_EQ(e.has_tgd5, 0);
    EXPECT_EQ(gps_eph_gd5(&e, &gd), 0);
    e.has_tgd5 = 1;
    e.tgd5 = 1e-9;
    EXPECT_EQ(gps_eph_gd5(&e, &gd), 0);
    // and an ephemeris not valid gives none
    gps_eph_t off{};
    off.sys = GNSS_SYS_GAL;
    off.has_tgd5 = 1;
    EXPECT_EQ(gps_eph_gd5(&off, &gd), 0);
}

// The delay that comes with the rates goes onto the ephemeris with them: at its full range where the 1042's field
// could not hold it (C12 on 2026-12-19), and a frame without it leaves what the 1042 gave.
TEST(GnssRawL5GroupDelay, TheRatesFrameBringsItToTheStore)
{
    const gps_eph_t full = cnav1Set();
    gps_eph_t e1042 = full;
    e1042.adot = e1042.delta_n_dot = 0.0;
    e1042.rates = 0;
    e1042.iode = full.iode & 31;
    e1042.tgd = 70e-10;
    const double t = full.toe + 1800.0;
    const double big = 977 * kTgdLsb;                    // 56.9 ns
    {
        EphemerisStore s;
        ASSERT_TRUE(s.add(e1042));                       // the 1042 sent none: past its field
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, t)->has_tgd5, 0);
        ASSERT_TRUE(s.addBdsRates(27, full.week, full.toe, full.iode, full.adot, full.delta_n_dot, true, big));
        const gps_eph_t* h = s.select(GNSS_SYS_BDS, 27, t);
        ASSERT_NE(h, nullptr);
        EXPECT_EQ(h->has_tgd5, 1);
        EXPECT_EQ(h->tgd5, big);
        double gd = 0.0;
        ASSERT_EQ(gps_eph_gd5(h, &gd), 1);
        EXPECT_DOUBLE_EQ(gd, big - 70e-10);
    }
    {
        // the delay first, the ephemeris after: it waits with the rates
        EphemerisStore s;
        EXPECT_FALSE(s.addBdsRates(27, full.week, full.toe, full.iode, full.adot, full.delta_n_dot, true, big));
        ASSERT_TRUE(s.add(e1042));
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, t)->has_tgd5, 1);
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, t)->tgd5, big);
    }
    {
        // a frame without it (a board before 2026-12-21): the 1042's own stays
        EphemerisStore s;
        gps_eph_t with = e1042;
        with.has_tgd5 = 1;
        with.tgd5 = -180e-10;
        ASSERT_TRUE(s.add(with));
        ASSERT_TRUE(s.addBdsRates(27, full.week, full.toe, full.iode, full.adot, full.delta_n_dot));
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, t)->has_tgd5, 1);
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, t)->tgd5, -180e-10);
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, t)->rates, 1);
    }
}

TEST(GnssRawBdsRates, TheOrbitWithItsRatesIsTheIcds)
{
    // Against the ICD's algorithm over the set's two hours either side of toe: a millimetre.
    const gps_eph_t e = cnav1Set();
    for (double tk = -7200.0; tk <= 7200.0; tk += 450.0)
    {
        double pos[3], vel[3], clk;
        long double ref[3], ref0[3], ref1[3];
        gps_sat_pos(&e, e.toe + tk, pos, vel, &clk);
        icdPositionB1c(e, e.toe + tk, ref);
        EXPECT_LT(offBy(pos, ref), 1e-3) << "tk " << tk;
        // the velocity is the orbit's with them too (the Doppler's side)
        icdPositionB1c(e, e.toe + tk - 0.5, ref0);
        icdPositionB1c(e, e.toe + tk + 0.5, ref1);
        for (int k = 0; k < 3; ++k)
            EXPECT_NEAR(vel[k], static_cast<double>(ref1[k] - ref0[k]), 1e-4) << "tk " << tk;
    }
}

TEST(GnssRawBdsRates, WithoutThemTheOrbitIsMetresOffAndWithThemItIsNot)
{
    // What RTCM 1042 leaves of a B-CNAV1 set: the same elements, no rates. Against the ICD's orbit (with
    // them) the satellite is off by Adot x tk along its radius and half delta-n dot x tk^2 x A along its
    // track -- metres within the set's hours, most of it in the range from the ground under it. The set
    // with its rates back is the ICD's again.
    const gps_eph_t e = cnav1Set();
    gps_eph_t bare = e;
    bare.adot = bare.delta_n_dot = 0.0;
    bare.rates = 0;
    const double a0 = e.sqrt_a * e.sqrt_a;
    double worst_bare = 0.0, worst_range = 0.0;
    for (double tk = -7200.0; tk <= 7200.0; tk += 600.0)
    {
        double p_bare[3], p_full[3];
        long double ref[3];
        icdPositionB1c(e, e.toe + tk, ref);
        gps_sat_pos(&bare, e.toe + tk, p_bare, nullptr, nullptr);
        gps_sat_pos(&e, e.toe + tk, p_full, nullptr, nullptr);
        const double radial = std::fabs(e.adot * tk), along = 0.5 * std::fabs(e.delta_n_dot) * tk * tk * a0;
        const double expect = std::sqrt(radial * radial + along * along);
        EXPECT_NEAR(offBy(p_bare, ref), expect, 0.02 * expect + 1e-3) << "tk " << tk;
        EXPECT_LT(offBy(p_full, ref), 1e-3) << "tk " << tk;
        worst_bare = std::max(worst_bare, offBy(p_bare, ref));
        // the range from the point of the Earth under the satellite: the radial part whole
        long double rn = sqrtl(ref[0] * ref[0] + ref[1] * ref[1] + ref[2] * ref[2]);
        long double rb = 0.0L, rf = 0.0L, rr = 0.0L;
        for (int k = 0; k < 3; ++k)
        {
            const long double g = ref[k] / rn * 6371000.0L;
            rb += (p_bare[k] - g) * (p_bare[k] - g);
            rf += (p_full[k] - g) * (p_full[k] - g);
            rr += (ref[k] - g) * (ref[k] - g);
        }
        const double range_err = std::fabs(static_cast<double>(sqrtl(rb) - sqrtl(rr)));
        EXPECT_NEAR(range_err, radial, 0.05 * radial + 0.02) << "tk " << tk;
        EXPECT_LT(std::fabs(static_cast<double>(sqrtl(rf) - sqrtl(rr))), 1e-3) << "tk " << tk;
        worst_range = std::max(worst_range, range_err);
    }
    EXPECT_GT(worst_bare, 15.0);     // 18 m of radius at two hours, and the track's
    EXPECT_GT(worst_range, 15.0);
    // a set with no rates (every LNAV-shaped one, D1's among them) is placed as it always was
    double p0[3], p1[3];
    gps_eph_t d1 = bare;
    d1.rates = 1;                    // the flag alone moves nothing
    gps_sat_pos(&bare, e.toe + 3000.0, p0, nullptr, nullptr);
    gps_sat_pos(&d1, e.toe + 3000.0, p1, nullptr, nullptr);
    for (int k = 0; k < 3; ++k)
        EXPECT_EQ(p0[k], p1[k]);
}

TEST(GnssRawBdsRates, TheStorePairsThemWithTheirEphemerisInEitherOrder)
{
    // As the board's stream has them: the 1042's ephemeris (no rates, the IODE's low 5 bits), then its rates.
    const gps_eph_t full = cnav1Set();
    gps_eph_t e1042 = full;
    e1042.adot = e1042.delta_n_dot = 0.0;
    e1042.rates = 0;
    e1042.iode = full.iode & 31;
    e1042.iodc = full.iodc & 31;
    const double t = full.toe + 1800.0;
    {
        EphemerisStore s;
        ASSERT_TRUE(s.add(e1042));
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, t)->rates, 0);
        // another satellite's, another issue's (its toe, its IODE), a week two off: not this one's
        EXPECT_FALSE(s.addBdsRates(28, full.week, full.toe, full.iode, full.adot, full.delta_n_dot));
        EXPECT_FALSE(s.addBdsRates(27, full.week, full.toe + 3600.0, full.iode, full.adot, full.delta_n_dot));
        EXPECT_FALSE(s.addBdsRates(27, full.week, full.toe, full.iode + 1, full.adot, full.delta_n_dot));
        EXPECT_FALSE(s.addBdsRates(27, full.week + 2, full.toe, full.iode, full.adot, full.delta_n_dot));
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, t)->rates, 0);
        ASSERT_TRUE(s.addBdsRates(27, full.week, full.toe, full.iode, full.adot, full.delta_n_dot));
        const gps_eph_t* h = s.select(GNSS_SYS_BDS, 27, t);
        ASSERT_NE(h, nullptr);
        EXPECT_EQ(h->rates, 1);
        EXPECT_EQ(h->adot, full.adot);
        EXPECT_EQ(h->delta_n_dot, full.delta_n_dot);
        // the board repeats both every 30 s: nothing new, and the 1042's copy does not take the rates away
        EXPECT_FALSE(s.addBdsRates(27, full.week, full.toe, full.iode, full.adot, full.delta_n_dot));
        EXPECT_FALSE(s.add(e1042));
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, t)->rates, 1);
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, t)->adot, full.adot);
        // the next issue comes without them until its own arrive
        gps_eph_t next = e1042;
        next.toe += 3600.0;
        next.iode = (next.iode + 1) & 31;
        ASSERT_TRUE(s.add(next));
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, next.toe)->rates, 0);
        EXPECT_EQ(s.select(GNSS_SYS_BDS, 27, full.toe)->rates, 1);
        EXPECT_EQ(s.size(), 2u);
    }
    {
        // the rates first (a pad context's frames, or a 1042 the queue dropped): they wait for it
        EphemerisStore s;
        EXPECT_FALSE(s.addBdsRates(27, full.week, full.toe, full.iode, full.adot, full.delta_n_dot));
        EXPECT_EQ(s.size(), 0u);
        ASSERT_TRUE(s.add(e1042));
        const gps_eph_t* h = s.select(GNSS_SYS_BDS, 27, t);
        ASSERT_NE(h, nullptr);
        EXPECT_EQ(h->rates, 1);
        EXPECT_EQ(h->adot, full.adot);
        // ... and only so many wait: the oldest gives way, the latest of a satellite's issue stays
        EphemerisStore w;
        for (int k = 0; k < EphemerisStore::kPendingRates + 1; ++k)
            EXPECT_FALSE(w.addBdsRates(19 + k, full.week, full.toe, full.iode, 1e-3, 0.0));
        EXPECT_FALSE(w.addBdsRates(19 + 5, full.week, full.toe, full.iode, 2e-3, 0.0));
        gps_eph_t c = e1042;
        c.prn = 19;
        ASSERT_TRUE(w.add(c));
        EXPECT_EQ(w.select(GNSS_SYS_BDS, 19, t)->rates, 0);       // its rates were the oldest waiting
        c.prn = 19 + 5;
        ASSERT_TRUE(w.add(c));
        EXPECT_EQ(w.select(GNSS_SYS_BDS, 19 + 5, t)->adot, 2e-3);
        w.clear();
        c.prn = 19 + 6;
        ASSERT_TRUE(w.add(c));
        EXPECT_EQ(w.select(GNSS_SYS_BDS, 19 + 6, t)->rates, 0);   // cleared with the store
    }
    {
        // a week sent one off across the turn (toe's against the transmission's) still pairs; GPS never does
        EphemerisStore s;
        ASSERT_TRUE(s.add(e1042));
        ASSERT_TRUE(s.addBdsRates(27, full.week + 1, full.toe, full.iode, full.adot, full.delta_n_dot));
        gps_eph_t g = e1042;
        g.sys = GNSS_SYS_GPS;
        EphemerisStore sg;
        ASSERT_TRUE(sg.add(g));
        EXPECT_FALSE(sg.addBdsRates(27, full.week, full.toe, full.iode, full.adot, full.delta_n_dot));
        EXPECT_EQ(sg.select(GNSS_SYS_GPS, 27, t)->rates, 0);
    }
}
