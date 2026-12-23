// The per-satellite record from a raw epoch (flight_computer/main/
// gnss_sat_from_raw.h), and the record as the out computer forwards it to the
// app behind 0xD3 (RocketComputerTypes.h gnssSatForApp).

#include <gtest/gtest.h>

#include <math.h>
#include <string.h>

#include "gnss_sat_from_raw.h"

namespace
{

// The Earth's equatorial radius: a receiver on the equator at 0 E sits on +X.
constexpr double kRe = 6378137.0;
constexpr double kGpsAlt = 20200e3;

gnss_raw::RawObs obs(uint8_t sys, uint8_t prn, float cn0, uint8_t band = gnss_raw::kBandL1)
{
    gnss_raw::RawObs o{};
    o.sys = sys;
    o.prn = prn;
    o.cn0_dbhz = cn0;
    o.band = band;
    o.has_pr = true;
    return o;
}

gnss_raw::RawMeas meas(uint8_t sys, uint8_t prn, double x, double y, double z)
{
    gnss_raw::RawMeas m{};
    m.sys = sys;
    m.prn = prn;
    m.sat_pos[0] = x;
    m.sat_pos[1] = y;
    m.sat_pos[2] = z;
    return m;
}

const GNSSSatBlock* find(const GNSSSatData& d, uint8_t gnss_id, uint8_t sv)
{
    for (int i = 0; i < d.num_blocks; i++)
        if (d.sat[i].gnss_id == gnss_id && d.sat[i].sv_id == sv) return &d.sat[i];
    return nullptr;
}

}  // namespace

TEST(GnssSatFromRaw, ElevationAndAzimuthFromTheReceiver)
{
    const double r[3] = {kRe, 0.0, 0.0};
    int8_t el = 0;
    uint8_t az = 0;
    // straight up
    const double up[3] = {kRe + kGpsAlt, 0.0, 0.0};
    ASSERT_TRUE(gnss_sat_raw::elevAzim(r, up, el, az));
    EXPECT_EQ(el, 90);
    // far to the north, a little above the horizon: azimuth 0
    const double north[3] = {kRe + 1000.0, 0.0, 1.0e7};
    ASSERT_TRUE(gnss_sat_raw::elevAzim(r, north, el, az));
    EXPECT_EQ(el, 0);
    EXPECT_EQ(az, 0);
    // far to the east: azimuth 90, 45 in 2-degree steps
    const double east[3] = {kRe + 1000.0, 1.0e7, 0.0};
    ASSERT_TRUE(gnss_sat_raw::elevAzim(r, east, el, az));
    EXPECT_EQ(az, 45);
    // to the south-west: 225 deg
    const double sw[3] = {kRe + 1000.0, -1.0e7, -1.0e7};
    ASSERT_TRUE(gnss_sat_raw::elevAzim(r, sw, el, az));
    EXPECT_EQ(az, 113);   // 225 / 2 = 112.5, rounded away from zero
    // a receiver at the Earth's centre has no up
    const double zero[3] = {0.0, 0.0, 0.0};
    EXPECT_FALSE(gnss_sat_raw::elevAzim(zero, up, el, az));
}

TEST(GnssSatFromRaw, EachBandItsOwnRecordOneEntryASatellite)
{
    gnss_raw::RawEpoch ep{};
    ep.tow_s = 345600.25;
    ep.obs[ep.n++] = obs(GNSS_SYS_GPS, 12, 33.4f, gnss_raw::kBandL5);
    ep.obs[ep.n++] = obs(GNSS_SYS_GPS, 12, 41.6f);
    ep.obs[ep.n++] = obs(GNSS_SYS_GAL, 7, 38.0f, gnss_raw::kBandL5);    // L5 only
    ep.obs[ep.n++] = obs(GNSS_SYS_BDS, 23, 0.0f);                       // searched for, no signal
    ep.obs[ep.n++] = obs(GNSS_SYS_GLO, 5, 29.5f);
    ep.obs[ep.n++] = obs(GNSS_SYS_QZS, 194, 31.0f);
    ep.obs[ep.n++] = obs(GNSS_SYS_BDS, 30, 35.0f);
    ep.obs[ep.n++] = obs(GNSS_SYS_BDS, 30, 39.0f);                      // B1I and B1C: the stronger

    gnss_sat_raw::Scratch scratch;
    GNSSSatData d{};
    gnss_sat_raw::build(ep, nullptr, 0, nullptr, 123456u, gnss_raw::kBandL1, scratch, d);
    EXPECT_EQ(d.time_us, 123456u);
    EXPECT_EQ(d.itow_ms, 345600250u);
    EXPECT_EQ(d.num_svs, 5);
    ASSERT_EQ(d.num_blocks, 5);
    // the tracked first, in the epoch's order; the one with no signal last
    EXPECT_EQ(d.sat[4].gnss_id, 3);
    EXPECT_EQ(d.sat[4].cno_dbhz, 0);
    const GNSSSatBlock* g12 = find(d, 0, 12);
    ASSERT_NE(g12, nullptr);
    EXPECT_EQ(g12->cno_dbhz, 42);   // 41.6, its L1 signal's
    EXPECT_EQ(g12->elev_deg, GNSS_SAT_ELEV_UNKNOWN);
    EXPECT_EQ(g12->azim_2deg, GNSS_SAT_AZIM_UNKNOWN);
    EXPECT_EQ(g12->flags, 0);
    EXPECT_EQ(find(d, 2, 7), nullptr);         // no L1 signal: not in the L1 record
    ASSERT_NE(find(d, 6, 5), nullptr);
    EXPECT_EQ(find(d, 6, 5)->cno_dbhz, 30);    // 29.5 rounds up
    ASSERT_NE(find(d, 5, 2), nullptr);         // QZSS PRN 194 is svId 2
    ASSERT_NE(find(d, 3, 30), nullptr);
    EXPECT_EQ(find(d, 3, 30)->cno_dbhz, 39);

    gnss_sat_raw::build(ep, nullptr, 0, nullptr, 123456u, gnss_raw::kBandL5, scratch, d);
    EXPECT_EQ(d.itow_ms, 345600250u);
    EXPECT_EQ(d.num_svs, 2);
    ASSERT_EQ(d.num_blocks, 2);
    ASSERT_NE(find(d, 0, 12), nullptr);
    EXPECT_EQ(find(d, 0, 12)->cno_dbhz, 33);   // its L5 signal's
    ASSERT_NE(find(d, 2, 7), nullptr);
    EXPECT_EQ(find(d, 2, 7)->cno_dbhz, 38);
}

TEST(GnssSatFromRaw, ABandWithNoSignalMakesAnEmptyRecord)
{
    gnss_raw::RawEpoch ep{};
    ep.tow_s = 10.0;
    ep.obs[ep.n++] = obs(GNSS_SYS_GPS, 4, 44.0f);
    gnss_sat_raw::Scratch scratch;
    GNSSSatData d{};
    gnss_sat_raw::build(ep, nullptr, 0, nullptr, 0u, gnss_raw::kBandL5, scratch, d);
    EXPECT_EQ(d.num_svs, 0);
    EXPECT_EQ(d.num_blocks, 0);
    EXPECT_EQ(d.itow_ms, 10000u);
    EXPECT_EQ(gnssSatWireSize(d.num_blocks), GNSS_SAT_HEADER_BYTES);
}

TEST(GnssSatFromRaw, ABuiltMeasurementPlacesItsSatellite)
{
    gnss_raw::RawEpoch ep{};
    ep.tow_s = 100.0;
    ep.obs[ep.n++] = obs(GNSS_SYS_GPS, 3, 45.0f);
    ep.obs[ep.n++] = obs(GNSS_SYS_GPS, 9, 36.0f);   // no ephemeris yet: no measurement
    const gnss_raw::RawMeas m[1] = {meas(GNSS_SYS_GPS, 3, kRe + kGpsAlt, 0.0, 0.0)};
    const double r[3] = {kRe, 0.0, 0.0};

    gnss_sat_raw::Scratch scratch;
    GNSSSatData d{};
    gnss_sat_raw::build(ep, m, 1, r, 0u, gnss_raw::kBandL1, scratch, d);
    const GNSSSatBlock* g3 = find(d, 0, 3);
    ASSERT_NE(g3, nullptr);
    EXPECT_EQ(g3->elev_deg, 90);
    EXPECT_EQ(g3->flags, GNSS_SAT_F_EPH);
    const GNSSSatBlock* g9 = find(d, 0, 9);
    ASSERT_NE(g9, nullptr);
    EXPECT_EQ(g9->elev_deg, GNSS_SAT_ELEV_UNKNOWN);
    EXPECT_EQ(g9->flags, 0);

    // built, but with no receiver position: the ephemeris, and no place
    const double none[3] = {0.0, 0.0, 0.0};
    gnss_sat_raw::build(ep, m, 1, none, 0u, gnss_raw::kBandL1, scratch, d);
    EXPECT_EQ(find(d, 0, 3)->flags, GNSS_SAT_F_EPH);
    EXPECT_EQ(find(d, 0, 3)->elev_deg, GNSS_SAT_ELEV_UNKNOWN);
}

TEST(GnssSatFromRaw, ASignalWithItsCn0AloneStillMakesAnEntry)
{
    // The gnss-sdr-dev board's L5-band rows carry a C/N0 and nothing measured
    // (SdrRawEpoch.h): the L5 record still lists them, each placed by the
    // measurement its satellite's L1-band signal gave
    gnss_raw::RawEpoch ep;
    ep.tow_s = 1000.0;
    ep.obs[ep.n++] = obs(GNSS_SYS_GPS, 7, 44.0f);
    ep.obs[ep.n++] = obs(GNSS_SYS_GAL, 11, 41.0f);
    gnss_raw::RawObs l5 = obs(GNSS_SYS_GPS, 7, 38.0f, gnss_raw::kBandL5);
    l5.has_pr = false;
    ep.obs[ep.n++] = l5;
    const double r[3] = {kRe, 0.0, 0.0};
    const gnss_raw::RawMeas m[1] = {meas(GNSS_SYS_GPS, 7, kRe + kGpsAlt, 0.0, 0.0)};   // straight up
    gnss_sat_raw::Scratch all;
    GNSSSatData l1_rec{}, l5_rec{};
    gnss_sat_raw::build(ep, m, 1, r, 5, gnss_raw::kBandL1, all, l1_rec);
    gnss_sat_raw::build(ep, m, 1, r, 5, gnss_raw::kBandL5, all, l5_rec);
    EXPECT_EQ(l1_rec.num_svs, 2);
    ASSERT_EQ(l5_rec.num_svs, 1);
    const GNSSSatBlock* g7 = find(l5_rec, 0, 7);
    ASSERT_NE(g7, nullptr);
    EXPECT_EQ(g7->cno_dbhz, 38);
    EXPECT_EQ(g7->elev_deg, 90);
    EXPECT_TRUE(g7->flags & GNSS_SAT_F_EPH);
}

TEST(GnssSatFromRaw, AFullSkyKeepsTheTrackedWithinTheRecord)
{
    gnss_raw::RawEpoch ep{};
    // 40 satellites, every third with no signal: 27 tracked, 13 not
    for (int i = 0; i < 40; i++)
        ep.obs[ep.n++] = obs(i < 20 ? GNSS_SYS_GPS : GNSS_SYS_GAL, (uint8_t)(1 + i % 20),
                             (i % 3 == 2) ? 0.0f : 30.0f + (float)(i % 15));
    gnss_sat_raw::Scratch scratch;
    GNSSSatData d{};
    gnss_sat_raw::build(ep, nullptr, 0, nullptr, 0u, gnss_raw::kBandL1, scratch, d);
    EXPECT_EQ(d.num_svs, 40);
    ASSERT_EQ(d.num_blocks, GNSS_SAT_MAX_BLOCKS);
    int tracked = 0;
    for (int i = 0; i < d.num_blocks; i++)
        if (d.sat[i].cno_dbhz > 0) tracked++;
    EXPECT_EQ(tracked, 27);
}

TEST(GnssSatFromRaw, OnceASecondAndOnlyOnTheGround)
{
    gnss_sat_raw::Pacer p;
    EXPECT_FALSE(p.due(5000, false));   // in flight
    EXPECT_TRUE(p.due(5000, true));
    EXPECT_FALSE(p.due(5999, true));
    EXPECT_TRUE(p.due(6000, true));
    EXPECT_FALSE(p.due(9000, false));
    EXPECT_TRUE(p.due(9001, true));
}

namespace
{

// A record as the flight computer sends it: `n` entries, every third with no
// signal.
size_t record(uint8_t n, uint8_t* out)
{
    GNSSSatData d{};
    d.time_us = 0x89ABCDEFu;
    d.itow_ms = 0x01234567u;
    d.num_svs = (uint8_t)(n + 3);
    d.num_blocks = n;
    for (uint8_t i = 0; i < n; i++)
    {
        d.sat[i].gnss_id = (uint8_t)(i % 4);
        d.sat[i].sv_id = (uint8_t)(i + 1);
        d.sat[i].cno_dbhz = (i % 3 == 2) ? 0 : (uint8_t)(30 + i);
        d.sat[i].elev_deg = (int8_t)(-10 + i);
        d.sat[i].azim_2deg = (uint8_t)(i * 5);
        d.sat[i].flags = GNSS_SAT_F_USED;
    }
    const size_t len = gnssSatWireSize(n);
    memcpy(out, &d, len);
    return len;
}

}  // namespace

TEST(GnssSatForApp, KeepsTheEntriesWithASignal)
{
    uint8_t in[sizeof(GNSSSatData)];
    const size_t len = record(12, in);   // 8 with a signal
    uint8_t out[sizeof(GNSSSatData)];
    const size_t n = gnssSatForApp(in, len, out, sizeof(out));
    ASSERT_EQ(n, gnssSatWireSize(8));
    EXPECT_EQ(memcmp(out, in, 9), 0);   // time_us, itow_ms, num_svs as sent
    EXPECT_EQ(out[offsetof(GNSSSatData, num_blocks)], 8);
    // the first kept entries are the record's 0 and 1, then its 3
    const GNSSSatBlock* b = reinterpret_cast<const GNSSSatBlock*>(out + GNSS_SAT_HEADER_BYTES);
    EXPECT_EQ(b[0].sv_id, 1);
    EXPECT_EQ(b[1].sv_id, 2);
    EXPECT_EQ(b[2].sv_id, 4);
    for (int i = 0; i < 8; i++) EXPECT_GT(b[i].cno_dbhz, 0);
}

TEST(GnssSatForApp, AsManyAsTheNotificationHolds)
{
    uint8_t in[sizeof(GNSSSatData)];
    const size_t len = record(32, in);   // 22 with a signal
    uint8_t out[sizeof(GNSSSatData)];
    // 185-byte MTU: 182 bytes a notification, less the 0xD3 marker
    const size_t n = gnssSatForApp(in, len, out, 181);
    EXPECT_EQ(n, gnssSatWireSize(22));
    // a tight one: the header and 5 entries
    const size_t m = gnssSatForApp(in, len, out, GNSS_SAT_HEADER_BYTES + 5 * sizeof(GNSSSatBlock) + 3);
    EXPECT_EQ(m, gnssSatWireSize(5));
    EXPECT_EQ(out[offsetof(GNSSSatData, num_blocks)], 5);
    // before the MTU exchange (20 bytes, 19 after the marker): one entry
    EXPECT_EQ(gnssSatForApp(in, len, out, 19), gnssSatWireSize(1));
    EXPECT_EQ(out[offsetof(GNSSSatData, num_blocks)], 1);
    // room for the header alone
    EXPECT_EQ(gnssSatForApp(in, len, out, 15), GNSS_SAT_HEADER_BYTES);
    EXPECT_EQ(out[offsetof(GNSSSatData, num_blocks)], 0);
}

TEST(GnssSatForApp, RefusesWhatIsNotAWholeRecord)
{
    uint8_t in[sizeof(GNSSSatData)];
    const size_t len = record(6, in);
    uint8_t out[sizeof(GNSSSatData)];
    EXPECT_EQ(gnssSatForApp(in, len - 1, out, sizeof(out)), 0u);   // its last entry cut
    EXPECT_EQ(gnssSatForApp(in, 9, out, sizeof(out)), 0u);         // not even the header
    EXPECT_EQ(gnssSatForApp(in, len, out, 9), 0u);                 // no room for the header
    EXPECT_EQ(gnssSatForApp(nullptr, len, out, sizeof(out)), 0u);
    in[offsetof(GNSSSatData, num_blocks)] = 33;                    // more than a record holds
    EXPECT_EQ(gnssSatForApp(in, sizeof(in), out, sizeof(out)), 0u);
}
