// What the receiver tracks, fix or no fix: the word the flight computer sends
// in FC_STATUS_MSG v5 and the out computer passes to the apps as "gt" while
// there is no fix.
//
// The fix record's num_sats is the satellites in the fix, 0 until the first
// one. A PX100 on a new antenna (2026-12-12) tracked seven satellites, the
// strongest at 42 dB-Hz, 73 s after its start with no fix yet, and the apps
// showed 0 satellites: the same as a receiver that hears nothing.
//
//  - skytraq::decodeSvChStatus (the PX1105R and PX100's 0xE7, once a second
//    with or without a fix): satellites tracked and the strongest signal, on
//    that receiver's own frame and on one with a fix;
//  - gnssTrackWord and its readers, gnssSatTrackWord (a u-blox's NAV-SAT
//    table), gnssTrackForApps (RocketComputerTypes.h);
//  - gnss_track::SatTable and pick (flight_computer/main/gnss_track_policy.h).

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <vector>

#include "RocketComputerTypes.h"
#include "SkyTraqBinary.h"
#include "gnss_track_policy.h"

namespace {

// The PX100 on the Mantis V9, 2026-12-12, 72 s after the flight computer's
// start, as the flight log kept it (GNSS_RTCM_MSG, verbatim): 12 channels,
// no fix. BeiDou C29 37, C21 40, C30 42, C11 39 dB-Hz on the L1
// band (C21 35, C30 26, C29 16 on the L5 band), GPS G04 33, G08 38, G07 33
// (G08 33 on the L5 band; G04's L5 channel at 0).
const uint8_t kNoFixYet[] = {
    0xE7, 0x01, 0x62, 0x0C, 0x02, 0x05, 0x1D, 0x00, 0x7F, 0x25, 0x07, 0x03, 0x05, 0x15,
    0x00, 0xDA, 0x28, 0x07, 0x05, 0x05, 0x1E, 0x00, 0xFF, 0x2A, 0x07, 0x06, 0x45, 0x15,
    0x00, 0xDA, 0x23, 0x03, 0x08, 0x05, 0x0B, 0x00, 0xA8, 0x27, 0x07, 0x09, 0x45, 0x1E,
    0x00, 0xFF, 0x1A, 0x03, 0x0A, 0x40, 0x04, 0x00, 0xFF, 0x00, 0x03, 0x0B, 0x45, 0x1D,
    0x00, 0x7F, 0x10, 0x03, 0x0C, 0x00, 0x04, 0x00, 0xFF, 0x21, 0x03, 0x0D, 0x00, 0x08,
    0x00, 0xFF, 0x26, 0x03, 0x0E, 0x00, 0x07, 0x00, 0xFF, 0x21, 0x03, 0x0F, 0x40, 0x08,
    0x00, 0xFF, 0x21, 0x03,
};

// A PX100 on a Mantis V10 outdoors, 2026-12-10, 8 s after its first fix: 18
// channels on 14 satellites, 8 of them in the fix, the strongest (G21) at 44.
const uint8_t kWithFix[] = {
    0xE7, 0x01, 0xCA, 0x12, 0x01, 0x00, 0x11, 0x07, 0x00, 0x29, 0x1F, 0x02, 0x00, 0x13,
    0x07, 0x00, 0x2B, 0x1F, 0x03, 0x00, 0x15, 0x07, 0x00, 0x2C, 0x1F, 0x04, 0x00, 0x0C,
    0x00, 0xFF, 0x2A, 0x07, 0x05, 0x00, 0x06, 0x07, 0x00, 0x29, 0x1F, 0x06, 0x40, 0x06,
    0x07, 0x00, 0x21, 0x1F, 0x07, 0x02, 0x14, 0x06, 0x05, 0x28, 0x1F, 0x08, 0x00, 0x0D,
    0x00, 0xFF, 0x25, 0x07, 0x09, 0x02, 0x05, 0x07, 0x03, 0x27, 0x1F, 0x0A, 0x02, 0x06,
    0x07, 0x00, 0x25, 0x1F, 0x0B, 0x02, 0x15, 0x06, 0x03, 0x27, 0x1F, 0x0C, 0x43, 0x1B,
    0x00, 0x0F, 0x27, 0x07, 0x0D, 0x43, 0x1E, 0x00, 0x00, 0x27, 0x07, 0x0E, 0x43, 0x22,
    0x00, 0x0F, 0x28, 0x07, 0x0F, 0x00, 0x0B, 0x00, 0xFF, 0x26, 0x03, 0x31, 0x03, 0x1B,
    0x00, 0x0F, 0x2A, 0x07, 0x32, 0x03, 0x1E, 0x00, 0x00, 0x2B, 0x07, 0x33, 0x03, 0x22,
    0x00, 0x0F, 0x28, 0x07,
};

// A channel-status body of our own: {gnss | signal << 4, svid, C/N0, status}.
struct Ch { uint8_t sys_sig, svid; int8_t cn0; uint8_t status; };
std::vector<uint8_t> e7(const std::vector<Ch>& chs)
{
    std::vector<uint8_t> b = {0xE7, 0x01, 0x00, static_cast<uint8_t>(chs.size())};
    for (size_t i = 0; i < chs.size(); ++i)
    {
        const uint8_t r[7] = {static_cast<uint8_t>(i + 1), chs[i].sys_sig, chs[i].svid, 0x00, 0xFF,
                              static_cast<uint8_t>(chs[i].cn0), chs[i].status};
        b.insert(b.end(), r, r + 7);
    }
    return b;
}

GNSSSatBlock blk(uint8_t gnss, uint8_t sv, uint8_t cno)
{
    GNSSSatBlock b{};
    b.gnss_id = gnss;
    b.sv_id = sv;
    b.cno_dbhz = cno;
    return b;
}

}  // namespace

// The frame the apps read as "0 satellites": seven tracked, the strongest at
// 42 dB-Hz, none in a fix.
TEST(GnssTracking, AReceiverWithNoFixYetStillSaysWhatItTracks)
{
    skytraq::ChannelSummary s;
    ASSERT_TRUE(skytraq::decodeSvChStatus(kNoFixYet, sizeof kNoFixYet, s));
    EXPECT_EQ(s.channels, 12u);
    EXPECT_EQ(s.used, 0u);        // what the fix record's num_sats is: 0
    EXPECT_EQ(s.tracked, 7u);     // C11 C21 C29 C30 G04 G07 G08: a satellite's two bands count once
    EXPECT_EQ(s.cn0_max, 42u);    // C30 on the L1 band

    const uint16_t w = gnssTrackWord(s.tracked, s.cn0_max);
    EXPECT_TRUE(gnssTrackKnown(w));
    EXPECT_EQ(gnssTrackSats(w), 7u);
    EXPECT_EQ(gnssTrackCn0(w), 42u);
    EXPECT_EQ(w, 10759u);         // the "gt" the apps get: 7 + 42 * 256
    EXPECT_EQ(gnssTrackForApps(w, false), w);
}

// With a fix the summary still counts both, and the strongest signal is the
// strongest listed whether or not its satellite is in the fix.
TEST(GnssTracking, WithAFixTheCountsAreTheFixsAndTheTracked)
{
    skytraq::ChannelSummary s;
    ASSERT_TRUE(skytraq::decodeSvChStatus(kWithFix, sizeof kWithFix, s));
    EXPECT_EQ(s.channels, 18u);
    EXPECT_EQ(s.used, 8u);
    EXPECT_EQ(s.tracked, 14u);
    EXPECT_EQ(s.cn0_max, 44u);
    // once there is a fix the out computer sends the apps nothing: the count of
    // satellites in the fix says the receiver hears, and that frame has no room
    EXPECT_EQ(gnssTrackForApps(gnssTrackWord(s.tracked, s.cn0_max), true), GNSS_TRACK_UNKNOWN);
}

TEST(GnssTracking, TheStrongestSignalIsOfASatelliteCounted)
{
    skytraq::ChannelSummary s;
    s.cn0_max = 99;   // a summary reused: every field is set again
    // nothing listed
    auto b = e7({});
    ASSERT_TRUE(skytraq::decodeSvChStatus(b.data(), b.size(), s));
    EXPECT_EQ(s.tracked, 0u);
    EXPECT_EQ(s.cn0_max, 0u);
    // channels listed with no signal (searching): tracking nothing
    b = e7({{0x00, 4, 0, 0x03}, {0x40, 4, 0, 0x03}, {0x05, 21, 0, 0x00}});
    ASSERT_TRUE(skytraq::decodeSvChStatus(b.data(), b.size(), s));
    EXPECT_EQ(s.tracked, 0u);
    EXPECT_EQ(s.cn0_max, 0u);
    // a satellite's stronger band is the L5 one: still one satellite, its best signal
    b = e7({{0x03, 27, 39, 0x07}, {0x43, 27, 41, 0x07}});
    ASSERT_TRUE(skytraq::decodeSvChStatus(b.data(), b.size(), s));
    EXPECT_EQ(s.tracked, 1u);
    EXPECT_EQ(s.cn0_max, 41u);
    // a negative C/N0 byte (the field is signed) is no signal
    b = e7({{0x00, 7, -3, 0x03}, {0x00, 8, 20, 0x03}});
    ASSERT_TRUE(skytraq::decodeSvChStatus(b.data(), b.size(), s));
    EXPECT_EQ(s.tracked, 1u);
    EXPECT_EQ(s.cn0_max, 20u);
    // a satellite number the count leaves out (64 and above) does not set the strongest either
    b = e7({{0x04, 193, 45, 0x07}, {0x00, 9, 30, 0x07}});
    ASSERT_TRUE(skytraq::decodeSvChStatus(b.data(), b.size(), s));
    EXPECT_EQ(s.tracked, 1u);
    EXPECT_EQ(s.cn0_max, 30u);
    // a cut frame changes nothing and says so
    b = e7({{0x00, 9, 30, 0x07}});
    b.pop_back();
    EXPECT_FALSE(skytraq::decodeSvChStatus(b.data(), b.size(), s));
}

TEST(GnssTracking, TheWordNeverReadsAsUnknown)
{
    // every count and signal a receiver can report is a known word
    for (unsigned sats = 0; sats <= 300; sats += 3)
        for (unsigned cn0 = 0; cn0 <= 300; cn0 += 5)
        {
            const uint16_t w = gnssTrackWord(sats, cn0);
            ASSERT_NE(w, GNSS_TRACK_UNKNOWN) << sats << " " << cn0;
            ASSERT_TRUE(gnssTrackKnown(w));
            ASSERT_EQ(gnssTrackSats(w), sats > 254u ? 254u : sats);
            ASSERT_EQ(gnssTrackCn0(w), cn0 > 255u ? 255u : cn0);
        }
    EXPECT_FALSE(gnssTrackKnown(GNSS_TRACK_UNKNOWN));
    EXPECT_FALSE(gnssTrackKnown(0x28FFu));          // a count of 255 with any signal byte
    EXPECT_TRUE(gnssTrackKnown(0));                 // tracking nothing is a count
    EXPECT_EQ(GNSS_TRACK_UNKNOWN, 0xFFFFu);         // the wire's: the status record's two bytes, the apps' absent key
    EXPECT_EQ(GNSS_TRACK_SATS_MAX, 254u);
}

TEST(GnssTracking, TheOutComputerSendsItOnlyWithoutAFix)
{
    const uint16_t w = gnssTrackWord(11, 42);
    EXPECT_EQ(gnssTrackForApps(w, false), w);
    EXPECT_EQ(gnssTrackForApps(w, true), GNSS_TRACK_UNKNOWN);
    // tracking nothing is sent: it is the answer the operator needs most
    EXPECT_EQ(gnssTrackForApps(gnssTrackWord(0, 0), false), 0u);
    // nothing known is nothing sent, fix or no fix
    EXPECT_EQ(gnssTrackForApps(GNSS_TRACK_UNKNOWN, false), GNSS_TRACK_UNKNOWN);
    EXPECT_EQ(gnssTrackForApps(GNSS_TRACK_UNKNOWN, true), GNSS_TRACK_UNKNOWN);
    EXPECT_EQ(gnssTrackForApps(0x28FFu, false), GNSS_TRACK_UNKNOWN);
}

// Which fix records count as a fix: the drivers' fix_mode, 2-D to GNSS with
// dead reckoning. A prediction (the PX1105R's 1) and a time-only fix (a
// u-blox's 5) are none.
TEST(GnssTracking, AFixIsAPositionFix)
{
    EXPECT_FALSE(gnssTrackHaveFix(0));
    EXPECT_FALSE(gnssTrackHaveFix(1));
    EXPECT_TRUE(gnssTrackHaveFix(2));
    EXPECT_TRUE(gnssTrackHaveFix(3));
    EXPECT_TRUE(gnssTrackHaveFix(4));
    EXPECT_FALSE(gnssTrackHaveFix(5));
    EXPECT_FALSE(gnssTrackHaveFix(255));
}

// A u-blox's NAV-SAT table: its entries with a signal, each satellite once,
// and the strongest entry.
TEST(GnssTracking, APerSatelliteTableSumsToTheSameWord)
{
    GNSSSatData sat{};
    // an empty table: tracking nothing
    EXPECT_EQ(gnssSatTrackWord(sat), 0u);

    sat.sat[0] = blk(0, 4, 33);
    sat.sat[1] = blk(0, 7, 0);      // listed, searching: no signal
    sat.sat[2] = blk(0, 8, 38);
    sat.sat[3] = blk(3, 30, 42);
    sat.sat[4] = blk(3, 8, 25);     // BeiDou 8 is not GPS 8
    sat.sat[5] = blk(0, 8, 31);     // GPS 8 a second time (a table listing each band): one satellite
    sat.num_blocks = 6;
    sat.num_svs = 6;
    uint16_t w = gnssSatTrackWord(sat);
    EXPECT_EQ(gnssTrackSats(w), 4u);
    EXPECT_EQ(gnssTrackCn0(w), 42u);

    // only the entries the record carries count
    sat.num_blocks = 2;
    w = gnssSatTrackWord(sat);
    EXPECT_EQ(gnssTrackSats(w), 1u);
    EXPECT_EQ(gnssTrackCn0(w), 33u);

    // a full record, and a count past it (never read past the array)
    for (uint8_t i = 0; i < GNSS_SAT_MAX_BLOCKS; i++) sat.sat[i] = blk(0, static_cast<uint8_t>(i + 1), static_cast<uint8_t>(20 + i));
    sat.num_blocks = GNSS_SAT_MAX_BLOCKS;
    w = gnssSatTrackWord(sat);
    EXPECT_EQ(gnssTrackSats(w), GNSS_SAT_MAX_BLOCKS);
    EXPECT_EQ(gnssTrackCn0(w), 20u + GNSS_SAT_MAX_BLOCKS - 1u);
    sat.num_blocks = 200;
    EXPECT_EQ(gnssSatTrackWord(sat), w);
}

// The flight computer's side: the table's word only while it is fresh, and the
// driver's own word ahead of it.
TEST(GnssTracking, TheFlightComputersWordIsTheDriversOrAFreshTables)
{
    gnss_track::SatTable t;
    // nothing taken yet: unknown, at any time
    EXPECT_EQ(t.now(0), GNSS_TRACK_UNKNOWN);
    EXPECT_EQ(t.now(10'000'000), GNSS_TRACK_UNKNOWN);

    GNSSSatData sat{};
    sat.sat[0] = blk(0, 4, 33);
    sat.sat[1] = blk(2, 11, 40);
    sat.num_blocks = 2;
    t.note(sat, 5'000'000);
    const uint16_t w = gnssTrackWord(2, 40);
    EXPECT_EQ(t.now(5'000'000), w);
    EXPECT_EQ(t.now(5'000'000 + gnss_track::SatTable::kStaleUs), w);
    // a table older than that says nothing about now
    EXPECT_EQ(t.now(5'000'000 + gnss_track::SatTable::kStaleUs + 1), GNSS_TRACK_UNKNOWN);
    // and a new one is taken as it comes: here, tracking nothing
    GNSSSatData none{};
    t.note(none, 9'000'000);
    EXPECT_EQ(t.now(9'100'000), 0u);

    // one source or the other: the driver's word where it has one
    EXPECT_EQ(gnss_track::pick(gnssTrackWord(7, 42), GNSS_TRACK_UNKNOWN), gnssTrackWord(7, 42));
    EXPECT_EQ(gnss_track::pick(GNSS_TRACK_UNKNOWN, w), w);
    EXPECT_EQ(gnss_track::pick(gnssTrackWord(0, 0), w), 0u);   // the driver's "nothing" is its answer
    EXPECT_EQ(gnss_track::pick(GNSS_TRACK_UNKNOWN, GNSS_TRACK_UNKNOWN), GNSS_TRACK_UNKNOWN);
}

// End to end as the firmware chains it: the receiver's frame, the status
// record's two bytes, the out computer's reader, the apps' key.
TEST(GnssTracking, FromTheReceiversFrameToTheAppsKey)
{
    skytraq::ChannelSummary s;
    ASSERT_TRUE(skytraq::decodeSvChStatus(kNoFixYet, sizeof kNoFixYet, s));
    const uint16_t driver = gnssTrackWord(s.tracked, s.cn0_max);

    FcStatusData fcs{};
    const uint16_t sent = gnss_track::pick(driver, GNSS_TRACK_UNKNOWN);
    fcs.gnss_tracked = gnssTrackSats(sent);
    fcs.gnss_cn0_max = gnssTrackCn0(sent);
    uint8_t wire[sizeof(FcStatusData)];
    std::memcpy(wire, &fcs, sizeof wire);

    const uint16_t at_oc = fcStatusGnssTrack(wire, sizeof wire);
    EXPECT_EQ(at_oc, driver);
    EXPECT_EQ(gnssTrackForApps(at_oc, false), 10759u);                 // no fix: "gt":10759
    EXPECT_EQ(gnssTrackForApps(at_oc, true), GNSS_TRACK_UNKNOWN);      // a fix: no key

    // a receiver with neither source (the mosaic-G5, the gnss-sdr-dev board): no key, fix or not
    const uint16_t none = gnss_track::pick(GNSS_TRACK_UNKNOWN, GNSS_TRACK_UNKNOWN);
    fcs.gnss_tracked = gnssTrackSats(none);
    fcs.gnss_cn0_max = gnssTrackCn0(none);
    std::memcpy(wire, &fcs, sizeof wire);
    EXPECT_EQ(gnssTrackForApps(fcStatusGnssTrack(wire, sizeof wire), false), GNSS_TRACK_UNKNOWN);
}
