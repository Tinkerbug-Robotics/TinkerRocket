// The telemetry JSON packer (TR_BLE_To_APP/TelemetryJsonPacker.h, #282 / #283):
// fields at the width they really print, the frame never past the link's
// payload window, "tr" whenever anything was left out (1 when Tier 1 lost a
// field, 2 when only Tiers 2 and 3 did), and the Tier 1 floor.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "TelemetryJsonPacker.h"

using tr_ble::TelemetryJsonPacker;

namespace {

bool has(const std::string& s, const char* frag) { return s.find(frag) != std::string::npos; }

// The V10's direct-link frame outside with a fix, field for field as the OC
// built it (TR_BLE_To_APP::buildTelemetryJSON, Tier 1 to Tier 3): the frame
// captured over BLE on 2026-11-22 (board 2 on 8b2e11f5, 435 B with no fix yet)
// with the position, the accuracy and a live attitude that a fix adds, and
// (#1755) the AUTO mounting's pad confirmation a later image adds beside "h".
// Its empty "af" is that image's: the OC now leaves "af" out with no log file
// open (8 B less; V10ReadyFrameWithTheGnssImuReasonFitsWhole).
void packV10WithFix(TelemetryJsonPacker& pk)
{
    pk.addString("st", "READY");
    pk.addInt("fs", 16);
    pk.addInt("h", 1091445);
    pk.addUint("mo", 1);
    pk.addDouble("lat", 34.12345, 5);
    pk.addDouble("lon", -117.12345, 5);
    pk.addInt("nsat", 15);
    pk.addInt("hacc", 2);
    pk.addFloat("palt", 0.3f, 1);
    pk.addFloat("arate", 0.0f, 1);
    pk.addFloat("galt", 412.6f, 1);
    pk.addFloat("ve", -0.0f, 1);
    pk.addFloat("vn", 0.1f, 1);
    pk.addFloat("vu", -0.1f, 1);
    pk.addFloat("malt", 0.0f, 1);
    pk.addFloat("mspd", 0.0f, 1);
    pk.addFloat("soc", 79.3f, 1);
    pk.addFloat("cur", -285.0f, 1);
    pk.addFloat("vol", 7.90f, 2);
    pk.endTier1();
    pk.addFloat("rcmd", 0.0f, 1);
    pk.addFloat("q0", 0.707f, 3);
    pk.addFloat("q1", -0.012f, 3);
    pk.addFloat("q2", 0.004f, 3);
    pk.addFloat("q3", -0.707f, 3);
    pk.addFloat("gx", 0.0f, 1);
    pk.addFloat("gy", 0.0f, 1);
    pk.addFloat("gz", 0.1f, 1);
    pk.addFloat("lx", -0.6f, 1);
    pk.addFloat("ly", -0.4f, 1);
    pk.addFloat("lz", 9.8f, 1);
    pk.addFloat("ccur", 0.0f, 2);
    pk.addFloat("scur", 0.0f, 2);
    pk.addFloat("scap", 2.50f, 2);
    pk.addUint("hu", 2);
    pk.addUint("gi", 1);
    pk.addUint("mst", 1);
    pk.addString("mfw", "8b2e11f5+20261122-1217");
    pk.addFloat("rxk", 0.0f, 1);
    pk.addFloat("wrk", 0.0f, 1);
    pk.addUint("frx", 0);
    pk.addUint("fdr", 0);
    pk.addFloat("hx", -0.5f, 1);
    pk.addFloat("hy", -1.9f, 1);
    pk.addFloat("hz", 10.3f, 1);
    pk.addString("af", "");
}

}  // namespace

// The V10's direct frame with a fix: ~490 B of a 509 B window (MTU 512), all of
// it in (at 24 B a number its last one had ~5 B to spare).
TEST(TelemetryJsonPacker, V10FrameWithFixFitsMtu512Whole)
{
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), 512 - 3);
    packV10WithFix(pk);
    const size_t n = pk.finish();
    const std::string s(buf);
    EXPECT_EQ(n, s.size());
    EXPECT_FALSE(pk.dropped());
    EXPECT_FALSE(has(s, "\"tr\""));
    EXPECT_LE(s.size(), 509u);
    EXPECT_TRUE(has(s, "\"h\":1091445,\"mo\":1,"));
    EXPECT_TRUE(has(s, ",\"hx\":-0.5,\"hy\":-1.9,\"hz\":10.3,\"af\":\"\"}"));
    EXPECT_EQ(s.front(), '{');
    EXPECT_EQ(s.back(), '}');
}

// A number is charged what it prints: a window with room for exactly
// ,"hz":10.3 plus the held-back tail takes it (24 B a number would not have).
TEST(TelemetryJsonPacker, NumberFitsAtItsPrintedWidth)
{
    const size_t first = std::strlen("{\"a\":1");
    const size_t field = std::strlen(",\"hz\":10.3");
    char buf[64];
    TelemetryJsonPacker pk(buf, sizeof(buf), first + field + TelemetryJsonPacker::kReserve - 1);
    pk.addInt("a", 1);
    pk.addFloat("hz", 10.3f, 1);
    pk.finish();
    EXPECT_STREQ(buf, "{\"a\":1,\"hz\":10.3}");
    EXPECT_FALSE(pk.dropped());
}

// One byte short of that and it is left out, the frame flagged, and still
// inside the window. The frame never marked where Tier 1 ends, so the flag
// cannot say only the tail went: it is 1, the value the apps speak up for.
TEST(TelemetryJsonPacker, OneByteShortDropsAndFlags)
{
    const size_t first = std::strlen("{\"a\":1");
    const size_t field = std::strlen(",\"hz\":10.3");
    const size_t window = first + field + TelemetryJsonPacker::kReserve - 2;
    char buf[64];
    TelemetryJsonPacker pk(buf, sizeof(buf), window);
    pk.addInt("a", 1);
    pk.addFloat("hz", 10.3f, 1);
    pk.finish();
    EXPECT_STREQ(buf, "{\"a\":1,\"tr\":1}");
    EXPECT_TRUE(pk.dropped());
    EXPECT_TRUE(pk.tier1Dropped());
    EXPECT_LE(std::strlen(buf), window);
}

// Within Tiers 2 and 3 it is best-fit: a bulky field that does not fit is
// skipped and a smaller one after it still goes in. Tier 1 went in whole, so
// the flag is 2.
TEST(TelemetryJsonPacker, BestFitPastTier1)
{
    char buf[64];
    TelemetryJsonPacker pk(buf, sizeof(buf), 30);
    pk.addString("st", "READY");
    pk.endTier1();
    pk.addString("mfw", "8b2e11f5+20261122-1217");
    pk.addInt("n", 7);
    pk.finish();
    EXPECT_STREQ(buf, "{\"st\":\"READY\",\"n\":7,\"tr\":2}");
    EXPECT_TRUE(pk.dropped());
    EXPECT_FALSE(pk.tier1Dropped());
}

// The Tier 1 floor: once anything in Tier 1 was left out, nothing below it
// goes in, however small, though "af" and "n" would fit here (bench
// 2026-08-03: {"af":"","tr":1} at MTU 23, the vital fields all gone).
TEST(TelemetryJsonPacker, Tier1FloorStopsTheRest)
{
    char buf[64];
    TelemetryJsonPacker pk(buf, sizeof(buf), 30);
    pk.addString("st", "READY");
    pk.addDouble("lat", 34.12345, 5);   // does not fit
    pk.endTier1();
    pk.addString("af", "");
    pk.addInt("n", 7);
    pk.finish();
    EXPECT_STREQ(buf, "{\"st\":\"READY\",\"tr\":1}");
    EXPECT_TRUE(pk.tier1Dropped());
}

// NaN says "no value" and costs nothing; an infinity would print "inf", which
// is not JSON and would cost the app the whole frame. Neither flags the frame.
TEST(TelemetryJsonPacker, NonFiniteLeftOutUnflagged)
{
    char buf[64];
    TelemetryJsonPacker pk(buf, sizeof(buf), 509);
    pk.addFloat("a", std::numeric_limits<float>::quiet_NaN(), 1);
    pk.addFloat("b", std::numeric_limits<float>::infinity(), 1);
    pk.addDouble("c", -std::numeric_limits<double>::infinity(), 5);
    pk.addInt("d", 3);
    pk.finish();
    EXPECT_STREQ(buf, "{\"d\":3}");
    EXPECT_FALSE(pk.dropped());
}

// An absurd value too long for the scratch buffer is left out and flagged,
// never written past it.
TEST(TelemetryJsonPacker, AbsurdNumberDroppedNotOverrun)
{
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), 509);
    pk.addDouble("lat", 1e300, 5);
    pk.addFloat("x", 3.4e38f, 1);
    pk.addInt("d", 3);
    pk.finish();
    EXPECT_STREQ(buf, "{\"d\":3,\"tr\":1}");
}

// The widest int and uint still print whole.
TEST(TelemetryJsonPacker, IntegerExtremes)
{
    char buf[64];
    TelemetryJsonPacker pk(buf, sizeof(buf), 509);
    pk.addInt("i", std::numeric_limits<int32_t>::min());
    pk.addUint("u", std::numeric_limits<uint32_t>::max());
    pk.finish();
    EXPECT_STREQ(buf, "{\"i\":-2147483648,\"u\":4294967295}");
}

// A buffer smaller than the window caps the frame at the buffer.
TEST(TelemetryJsonPacker, BufferSmallerThanWindow)
{
    char buf[24];
    std::memset(buf, 'X', sizeof(buf));
    TelemetryJsonPacker pk(buf, sizeof(buf), 509);
    for (int i = 0; i < 10; i++) pk.addInt("k", 1234);
    pk.finish();
    EXPECT_LT(std::strlen(buf), sizeof(buf));
    EXPECT_TRUE(has(buf, "\"tr\":1}"));
}

// Every window from the 23-B default to MTU 512, every frame: never past the
// window, always closed, "tr" exactly when something was left out, 1 exactly
// when that was before the Tier 1 mark.
TEST(TelemetryJsonPacker, NeverPastTheWindow)
{
    uint32_t r = 0x1234567u;
    auto rnd = [&r]() { r = r * 1664525u + 1013904223u; return r >> 8; };
    for (size_t window = 20; window <= 509; window++)
    {
        for (int rep = 0; rep < 4; rep++)
        {
            char buf[640];
            TelemetryJsonPacker pk(buf, sizeof(buf), window);
            const int nfields = 10 + (int)(rnd() % 60);
            bool tier1_dropped = false;
            for (int i = 0; i < nfields; i++)
            {
                const char* keys[] = {"st", "lat", "q0", "frx", "mfw", "af", "h"};
                const char* key = keys[rnd() % 7];
                switch (rnd() % 5)
                {
                    case 0: pk.addInt(key, (int)(rnd() % 2000000) - 1000000); break;
                    case 1: pk.addUint(key, rnd()); break;
                    case 2: pk.addFloat(key, (float)((int)(rnd() % 200000) - 100000) / 7.0f, 1 + (int)(rnd() % 3)); break;
                    case 3: pk.addDouble(key, ((double)rnd() - 8e6) / 3.0, 5); break;
                    default: pk.addString(key, (rnd() % 2) ? "8b2e11f5+20261122-1217" : ""); break;
                }
                if (i == 8)
                {
                    tier1_dropped = pk.dropped();
                    pk.endTier1();
                }
            }
            const size_t n = pk.finish();
            const std::string s(buf);
            ASSERT_EQ(n, s.size());
            ASSERT_LE(s.size(), window) << "window " << window;
            ASSERT_EQ(s.front(), '{');
            ASSERT_EQ(s.back(), '}');
            ASSERT_EQ(has(s, "\"tr\":1}"), tier1_dropped) << s;
            ASSERT_EQ(has(s, "\"tr\":2}"), pk.dropped() && !tier1_dropped) << s;
            ASSERT_EQ(pk.tier1Dropped(), tier1_dropped) << s;
        }
    }
}

// A base station's relay of a V10 with a fix: ~545 B, so it must trim. At real
// widths the dropped-frame count and the high-g X still go in (at 24 B a number
// fdr, hx, hy, hz and af all went); the lowest of Tier 3 is what falls off.
// Tier 1 is whole, so the flag is 2 and the apps stay quiet: this is the frame
// that kept their trim advisory up on every relayed rocket with a fix.
TEST(TelemetryJsonPacker, RelayWithFixKeepsMoreOfTier3)
{
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), 512 - 3);
    pk.addInt("rid", 7);
    pk.addString("st", "READY");
    pk.addInt("fs", 16);
    pk.addInt("h", 1091445);
    pk.addDouble("lat", 34.12345, 5);
    pk.addDouble("lon", -117.12345, 5);
    pk.addInt("nsat", 15);
    pk.addInt("hacc", 2);
    pk.addFloat("palt", 0.3f, 1);
    pk.addFloat("arate", 0.0f, 1);
    pk.addFloat("galt", 412.6f, 1);
    pk.addFloat("ve", -0.0f, 1);
    pk.addFloat("vn", 0.1f, 1);
    pk.addFloat("vu", -0.1f, 1);
    pk.addFloat("malt", 0.0f, 1);
    pk.addFloat("mspd", 0.0f, 1);
    pk.addFloat("soc", 79.3f, 1);
    pk.addFloat("cur", -285.0f, 1);
    pk.addFloat("vol", 7.90f, 2);
    pk.endTier1();
    pk.addFloat("rcmd", 0.0f, 1);
    pk.addFloat("q0", 0.707f, 3);
    pk.addFloat("q1", -0.012f, 3);
    pk.addFloat("q2", 0.004f, 3);
    pk.addFloat("q3", -0.707f, 3);
    pk.addFloat("gx", 0.0f, 1);
    pk.addFloat("gy", 0.0f, 1);
    pk.addFloat("gz", 0.1f, 1);
    pk.addFloat("lx", -0.6f, 1);
    pk.addFloat("ly", -0.4f, 1);
    pk.addFloat("lz", 9.8f, 1);
    pk.addFloat("ccur", 0.0f, 2);
    pk.addFloat("scur", 0.0f, 2);
    pk.addUint("gi", 1);
    pk.addFloat("rssi", -62.0f, 0);
    pk.addFloat("snr", 9.8f, 1);
    pk.addFloat("bsoc", 88.1f, 1);
    pk.addFloat("bvol", 4.05f, 2);
    pk.addFloat("bcur", -120.0f, 0);
    pk.addFloat("pvol", 8.11f, 2);
    pk.addFloat("pc1", 4.06f, 2);
    pk.addFloat("pc2", 4.05f, 2);
    pk.addFloat("rxk", 0.0f, 1);
    pk.addFloat("wrk", 0.0f, 1);
    pk.addUint("frx", 0);
    pk.addUint("fdr", 0);
    pk.addFloat("hx", -0.5f, 1);
    pk.addFloat("hy", -1.9f, 1);
    pk.addFloat("hz", 10.3f, 1);
    pk.addString("run", "Mantis V10.2");
    pk.addString("af", "");
    pk.finish();
    const std::string s(buf);
    EXPECT_TRUE(pk.dropped());
    EXPECT_LE(s.size(), 509u);
    EXPECT_TRUE(has(s, "\"rid\":7,\"st\":\"READY\""));
    EXPECT_TRUE(has(s, ",\"frx\":0,\"fdr\":0,\"hx\":-0.5,\"tr\":2}"));
    EXPECT_FALSE(pk.tier1Dropped());
    EXPECT_FALSE(has(s, "\"hy\""));
    EXPECT_FALSE(has(s, "\"run\""));
}

// ── Which board a relayed rocket is ("rui", 2026-12-24) ──
// The base station relays the unit ID from the rocket's name beacon so the
// apps find the board in My Devices by it. Tier 1, right after "rid": the name
// ("run") is at the tail of Tier 3 and is left out of exactly this frame.

namespace {

// RelayWithFixKeepsMoreOfTier3's frame as TR_BLE_To_APP builds it now. rui:
// the ID, "" (not known now), or nullptr (an older rocket: no key). flight:
// the wider numbers a flight prints. pr: the fired report, or -1 (not
// reported: no key). fid: the flight ID (#2210), or 0 (none, or not this
// frame's turn: no key).
void packRelay(TelemetryJsonPacker& pk, const char* rui, bool flight, int pr, uint32_t fid = 0)
{
    pk.addInt("rid", 7);
    if (rui != nullptr) pk.addString("rui", rui);
    pk.addString("st", flight ? "INFLIGHT" : "READY");
    pk.addInt("fs", 16);
    if (pr >= 0) pk.addUint("pr", (uint32_t)pr);
    pk.addInt("h", 1091445);
    pk.addDouble("lat", 34.12345, 5);
    pk.addDouble("lon", -117.12345, 5);
    pk.addInt("nsat", 15);
    pk.addInt("hacc", 2);
    pk.addFloat("palt", flight ? 1234.5f : 0.3f, 1);
    pk.addFloat("arate", flight ? -123.4f : 0.0f, 1);
    pk.addFloat("galt", flight ? 1646.6f : 412.6f, 1);
    pk.addFloat("ve", flight ? -12.3f : -0.0f, 1);
    pk.addFloat("vn", flight ? 10.1f : 0.1f, 1);
    pk.addFloat("vu", flight ? -123.1f : -0.1f, 1);
    pk.addFloat("malt", flight ? 1300.0f : 0.0f, 1);
    pk.addFloat("mspd", flight ? 250.0f : 0.0f, 1);
    pk.addFloat("soc", 79.3f, 1);
    pk.addFloat("cur", -285.0f, 1);
    pk.addFloat("vol", 7.90f, 2);
    pk.endTier1();
    if (fid != 0) pk.addUint("fid", fid);
    pk.addFloat("rcmd", 0.0f, 1);
    pk.addFloat("q0", 0.707f, 3);
    pk.addFloat("q1", -0.012f, 3);
    pk.addFloat("q2", 0.004f, 3);
    pk.addFloat("q3", -0.707f, 3);
    pk.addFloat("gx", 0.0f, 1);
    pk.addFloat("gy", 0.0f, 1);
    pk.addFloat("gz", 0.1f, 1);
    pk.addFloat("lx", -0.6f, 1);
    pk.addFloat("ly", -0.4f, 1);
    pk.addFloat("lz", 9.8f, 1);
    pk.addFloat("ccur", 0.0f, 2);
    pk.addFloat("scur", 0.0f, 2);
    pk.addUint("gi", 1);
    pk.addFloat("rssi", -62.0f, 0);
    pk.addFloat("snr", 9.8f, 1);
    pk.addFloat("bsoc", 88.1f, 1);
    pk.addFloat("bvol", 4.05f, 2);
    pk.addFloat("bcur", -120.0f, 0);
    pk.addFloat("pvol", 8.11f, 2);
    pk.addFloat("pc1", 4.06f, 2);
    pk.addFloat("pc2", 4.05f, 2);
    pk.addFloat("rxk", 0.0f, 1);
    pk.addFloat("wrk", 0.0f, 1);
    pk.addUint("frx", 0);
    pk.addUint("fdr", 0);
    pk.addFloat("hx", -0.5f, 1);
    pk.addFloat("hy", -1.9f, 1);
    pk.addFloat("hz", 10.3f, 1);
    pk.addString("run", "Mantis V10.2");
    pk.addString("af", "");
    pk.finish();
}

std::string relayFrame(size_t window, const char* rui, bool flight, bool* tier1_cut = nullptr,
                       int pr = -1, uint32_t fid = 0)
{
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), window);
    packRelay(pk, rui, flight, pr, fid);
    if (tier1_cut != nullptr) *tier1_cut = pk.tier1Dropped();
    return std::string(buf);
}

}  // namespace

// MTU 512: the ID is on the frame that has no room for the name, Tier 1 is
// whole, and the flag stays 2 (no advisory). Its 17 B come out of the bottom
// of Tier 3: the dropped-frame count and the high-g X in READY.
TEST(TelemetryJsonPacker, RelayedBoardIdRidesTier1WhereTheNameDoesNot)
{
    bool tier1_cut = true;
    const std::string s = relayFrame(509, "a1b2c3d4", false, &tier1_cut);
    EXPECT_LE(s.size(), 509u);
    EXPECT_TRUE(has(s, "{\"rid\":7,\"rui\":\"a1b2c3d4\",\"st\":\"READY\""));
    EXPECT_FALSE(has(s, "\"run\""));
    EXPECT_FALSE(tier1_cut);
    EXPECT_TRUE(has(s, ",\"vol\":7.90,"));
    EXPECT_TRUE(has(s, ",\"frx\":0,\"tr\":2}"));
    EXPECT_FALSE(has(s, "\"fdr\""));
    EXPECT_FALSE(has(s, "\"hx\""));

    // In flight, with wider numbers: still whole above the Tier 1 mark.
    const std::string f = relayFrame(509, "a1b2c3d4", true, &tier1_cut);
    EXPECT_LE(f.size(), 509u);
    EXPECT_TRUE(has(f, "{\"rid\":7,\"rui\":\"a1b2c3d4\",\"st\":\"INFLIGHT\""));
    EXPECT_FALSE(tier1_cut);
    EXPECT_TRUE(has(f, ",\"vol\":7.90,"));
    EXPECT_TRUE(has(f, ",\"rxk\":0.0,\"tr\":2}"));
}

// "Not known now" is a value of its own, 9 B: the apps tell it from a base
// station that sends no "rui" at all.
TEST(TelemetryJsonPacker, RelayedBoardNotKnownIsAnEmptyString)
{
    const std::string s = relayFrame(509, "", false);
    EXPECT_TRUE(has(s, "{\"rid\":7,\"rui\":\"\",\"st\":\"READY\""));
    const std::string none = relayFrame(509, nullptr, false);
    EXPECT_FALSE(has(none, "\"rui\""));
    EXPECT_TRUE(has(none, "{\"rid\":7,\"st\":\"READY\""));
}

// An older rocket (no ID in its beacon) costs nothing: the frame is byte for
// byte the one RelayWithFixKeepsMoreOfTier3 pins.
TEST(TelemetryJsonPacker, ARelayWithoutABoardIdIsTheFrameItWas)
{
    const std::string s = relayFrame(509, nullptr, false);
    EXPECT_TRUE(has(s, "\"rid\":7,\"st\":\"READY\""));
    EXPECT_TRUE(has(s, ",\"frx\":0,\"fdr\":0,\"hx\":-0.5,\"tr\":2}"));
}

// MTU 185 (an older iPhone): a relayed frame with a fix was already cut inside
// Tier 1 there, and says so. The ID stays (it is the second field) and the cut
// comes one field earlier in READY, two in flight.
TEST(TelemetryJsonPacker, RelayedBoardIdAtMtu185MovesTheTier1CutUp)
{
    bool cut = false;
    const std::string was = relayFrame(182, nullptr, false, &cut);
    EXPECT_TRUE(cut);
    EXPECT_TRUE(has(was, ",\"malt\":0.0,\"tr\":1}"));
    const std::string now = relayFrame(182, "a1b2c3d4", false, &cut);
    EXPECT_TRUE(cut);
    EXPECT_LE(now.size(), 182u);
    EXPECT_TRUE(has(now, "\"rui\":\"a1b2c3d4\""));
    EXPECT_TRUE(has(now, ",\"vu\":-0.1,\"tr\":1}"));

    const std::string was_f = relayFrame(182, nullptr, true, &cut);
    EXPECT_TRUE(has(was_f, ",\"vu\":-123.1,\"tr\":1}"));
    const std::string now_f = relayFrame(182, "a1b2c3d4", true, &cut);
    EXPECT_TRUE(has(now_f, "\"rui\":\"a1b2c3d4\""));
    EXPECT_TRUE(has(now_f, ",\"ve\":-12.3,\"tr\":1}"));
}

// The 23-B window before the MTU exchange: only "rid" fits, with or without
// an ID to send, and the frame says Tier 1 was cut. The apps read a frame
// without "rui" as a base station that sends none, and go by the number.
TEST(TelemetryJsonPacker, RelayedBoardIdHasNoRoomAtTheDefaultMtu)
{
    bool cut = false;
    const std::string s = relayFrame(20, "a1b2c3d4", false, &cut);
    EXPECT_LE(s.size(), 20u);
    EXPECT_TRUE(cut);
    EXPECT_EQ(s, "{\"rid\":7,\"tr\":1}");
    EXPECT_EQ(s, relayFrame(20, nullptr, false));
}

// ── Which charges a relayed rocket fired ("pr", #2157) ──
// Tier 1 right after "fs", where a direct frame has "ps": at most 9 B, out of
// the bottom of Tier 3. The widest value is every bit of the rocket's byte in a
// LANDED frame (0x1FF).
TEST(TelemetryJsonPacker, RelayedFiredReportRidesTier1)
{
    for (bool flight : {false, true})
    {
        bool tier1_cut = true;
        const std::string s = relayFrame(509, "a1b2c3d4", flight, &tier1_cut, 0x1FF);
        EXPECT_LE(s.size(), 509u);
        EXPECT_FALSE(tier1_cut);
        EXPECT_TRUE(has(s, "\"fs\":16,\"pr\":511,\"h\":"));
        EXPECT_TRUE(has(s, ",\"vol\":7.90,"));
        EXPECT_TRUE(has(s, ",\"rssi\":-62,"));
        EXPECT_TRUE(has(s, ",\"bsoc\":88.1,"));
    }
    // An older iPhone (MTU 185): the report is on the frame there too.
    EXPECT_TRUE(has(relayFrame(182, "a1b2c3d4", true, nullptr, 0x113), "\"pr\":275,"));
}

// 0 is a report ("nothing known to have fired, the flight computer is silent"),
// and no key is none: the two must not look alike.
TEST(TelemetryJsonPacker, AFiredReportOfZeroIsSentAndNoneIsNot)
{
    EXPECT_TRUE(has(relayFrame(509, "a1b2c3d4", false, nullptr, 0), "\"pr\":0,"));
    EXPECT_FALSE(has(relayFrame(509, "a1b2c3d4", false), "\"pr\""));
}

// ── The flight ID of a relayed rocket ("fid", #2210) ──
// The number that joins the rocket's log to the base station's. First in Tier
// 2, and the base station sets it on one frame in a few (bsRelayFlightId).

namespace {

// The keys of a frame, in order.
std::vector<std::string> keysOf(const std::string& frame)
{
    std::vector<std::string> keys;
    for (size_t at = 0; (at = frame.find('"', at)) != std::string::npos;)
    {
        const size_t end = frame.find('"', at + 1);
        if (end == std::string::npos) break;
        if (end + 1 < frame.size() && frame[end + 1] == ':') keys.push_back(frame.substr(at + 1, end - at - 1));
        at = end + 1;
    }
    return keys;
}

}  // namespace

// MTU 512: it is on the frame, right behind Tier 1 and with Tier 1 whole, at
// its widest and with the widest fired report beside it. What it costs comes
// off the bottom of Tier 3: two keys at most, and never one above the base
// station's battery.
TEST(TelemetryJsonPacker, RelayedFlightIdLeadsTier2AndCostsTheTailOnly)
{
    for (bool flight : {false, true})
    {
        bool cut_without = true, cut_with = true;
        const std::string without = relayFrame(509, "a1b2c3d4", flight, &cut_without, 0x1FF);
        const std::string with = relayFrame(509, "a1b2c3d4", flight, &cut_with, 0x1FF, 65535);
        EXPECT_LE(with.size(), 509u);
        EXPECT_FALSE(cut_without);
        EXPECT_FALSE(cut_with);
        EXPECT_TRUE(has(with, ",\"vol\":7.90,\"fid\":65535,\"rcmd\":")) << with;
        EXPECT_TRUE(has(with, ",\"bcur\":-120,")) << with;
        EXPECT_TRUE(has(with, "\"tr\":2}")) << with;     // as without it: no advisory

        const std::vector<std::string> a = keysOf(without), b = keysOf(with);
        std::vector<std::string> lost;
        for (const std::string& k : a)
            if (std::find(b.begin(), b.end(), k) == b.end()) lost.push_back(k);
        EXPECT_LE(lost.size(), 2u) << with;
        for (const std::string& k : lost)
            EXPECT_TRUE(k == "pvol" || k == "pc1" || k == "pc2" || k == "rxk" || k == "wrk" ||
                        k == "frx" || k == "fdr" || k == "hx" || k == "hy" || k == "hz")
                << "lost " << k << ": " << with;
        // And nothing came in that the frame without it did not have.
        for (const std::string& k : b)
            if (k != "fid") EXPECT_NE(std::find(a.begin(), a.end(), k), a.end()) << k;
    }
}

// Not its turn, or none to report: the frame is the one from before the key.
TEST(TelemetryJsonPacker, ARelayedFrameWithoutAFlightIdIsUnchanged)
{
    for (size_t window : {20u, 182u, 244u, 509u})
        for (bool flight : {false, true})
            EXPECT_EQ(relayFrame(window, "a1b2c3d4", flight, nullptr, 0x113, 0),
                      relayFrame(window, "a1b2c3d4", flight, nullptr, 0x113)) << window;
    EXPECT_FALSE(has(relayFrame(509, "a1b2c3d4", false), "\"fid\""));
}

// An older iPhone (MTU 185): Tier 1 itself does not fit there, so nothing below
// it goes in and the frame is the one without the key, byte for byte. That
// phone reads the flight ID from the base station's log instead.
TEST(TelemetryJsonPacker, ANarrowLinkCarriesNoFlightIdAndLosesNothingForIt)
{
    for (bool flight : {false, true})
    {
        bool cut = false;
        const std::string with = relayFrame(182, "a1b2c3d4", flight, &cut, 0x113, 65535);
        EXPECT_TRUE(cut);
        EXPECT_FALSE(has(with, "\"fid\""));
        EXPECT_EQ(with, relayFrame(182, "a1b2c3d4", flight, nullptr, 0x113));
    }
}

// The GNSS IMU dot's reason ("gw", FC_STATUS v4) on the pad: a V10's READY frame
// with a fix, pyro continuity ("ps") and an amber or red dot. TR_BLE_To_APP
// sends "gw" right after "gi" and leaves out an empty "af", so this frame stays
// whole (no "tr":1), if only by 3 B: a few more minus signs or digits (sign
// noise, soc 100.0) still trim a READY frame, as they did before "gw", now
// dropping "hz" where they dropped the empty "af". PRELAUNCH and flight frames
// trim already, and "gw" can cost them a high-g axis or two.
TEST(TelemetryJsonPacker, V10ReadyFrameWithTheGnssImuReasonFitsWhole)
{
    for (uint32_t gw : {1u, 12u})
    {
        char buf[640];
        TelemetryJsonPacker pk(buf, sizeof(buf), 512 - 3);
        pk.addString("st", "READY");
        pk.addInt("fs", 16);
        pk.addInt("ps", 0x0AA);   // all four channels' continuity, not armed: 3 digits, as wide as "ps" gets
        pk.addInt("h", 1091445);
        pk.addUint("mo", 1);
        pk.addDouble("lat", 34.12345, 5);
        pk.addDouble("lon", -117.12345, 5);
        pk.addInt("nsat", 15);
        pk.addInt("hacc", 2);
        pk.addFloat("palt", 0.3f, 1);
        pk.addFloat("arate", 0.0f, 1);
        pk.addFloat("galt", 412.6f, 1);
        pk.addFloat("ve", -0.0f, 1);
        pk.addFloat("vn", 0.1f, 1);
        pk.addFloat("vu", -0.1f, 1);
        pk.addFloat("malt", 0.0f, 1);
        pk.addFloat("mspd", 0.0f, 1);
        pk.addFloat("soc", 79.3f, 1);
        pk.addFloat("cur", -285.0f, 1);
        pk.addFloat("vol", 7.90f, 2);
        pk.endTier1();
        pk.addFloat("rcmd", 0.0f, 1);
        pk.addFloat("q0", 0.707f, 3);
        pk.addFloat("q1", -0.012f, 3);
        pk.addFloat("q2", 0.004f, 3);
        pk.addFloat("q3", -0.707f, 3);
        pk.addFloat("gx", 0.0f, 1);
        pk.addFloat("gy", 0.0f, 1);
        pk.addFloat("gz", 0.1f, 1);
        pk.addFloat("lx", -0.6f, 1);
        pk.addFloat("ly", -0.4f, 1);
        pk.addFloat("lz", 9.8f, 1);
        pk.addFloat("ccur", 0.0f, 2);
        pk.addFloat("scur", 0.0f, 2);
        pk.addFloat("scap", 2.50f, 2);
        pk.addUint("hu", 2);
        pk.addUint("gi", 3);
        pk.addUint("gw", gw);
        pk.addUint("mst", 1);
        pk.addString("mfw", "8b2e11f5+20261122-1217");
        pk.addFloat("rxk", 0.0f, 1);
        pk.addFloat("wrk", 0.0f, 1);
        pk.addUint("frx", 0);
        pk.addUint("fdr", 0);
        pk.addFloat("hx", -0.5f, 1);
        pk.addFloat("hy", -1.9f, 1);
        pk.addFloat("hz", 10.3f, 1);
        // (no "af": the OC has no log file open)
        pk.finish();
        const std::string s(buf);
        EXPECT_FALSE(pk.dropped()) << gw;
        EXPECT_FALSE(has(s, "\"tr\"")) << gw;
        EXPECT_LE(s.size(), 509u);
        EXPECT_TRUE(has(s, ",\"gi\":3,\"gw\":")) << s;
        EXPECT_TRUE(has(s, ",\"hz\":10.3}")) << s;
    }
}

// ── A field the frame does not owe ("gt", what the receiver tracks while it
// has no fix): in when it fits after everything owed, left out unflagged when
// it does not, so a frame that was whole without it never trims for it.

namespace {

// A V10's frame on the pad as the OC builds it, with all four pyro channels'
// continuity ("ps"). `fix`: the position, its accuracy and the satellites in
// it (a PX1105R's record without one: the position 0, no accuracy, none).
// `gnss_imu`: the gnss-sdr-dev board's IMU dot red with its reason ("gi",
// "gw"); a V10 flying a PX100 or a u-blox sends neither. `region`: the LoRa
// region ("lrg"), known from the last session before any fix. `af`: the log
// file open, none in READY. `fs`: the flight-status bits, 16 the power alone.
struct V10Frame
{
    bool        fix;
    bool        gnss_imu;
    bool        region;
    const char* af;
    int         fs = 16;
};

// V10ReadyFrameWithTheGnssImuReasonFitsWhole's frame, whole by 3 B.
constexpr V10Frame kTightWithFix = {true, true, false, nullptr};
// A V10 with a PX100 waiting for its first fix: the frame "gt" is for.
constexpr V10Frame kPx100NoFix = {false, false, true, nullptr};
// The same once a log file is open (PRELAUNCH on), named without a date.
constexpr V10Frame kPx100NoFixLogging = {false, false, true, "/flight_001.bin"};
// The reason for a start without GNSS in "fs" bits 11-12, at its widest: each
// code prints four digits (2048, 4096, 6144) beside the two of a frame without.
constexpr int kNoFixReason = 2 << 11;

void packV10(TelemetryJsonPacker& pk, const V10Frame& f)
{
    pk.addString("st", "READY");
    pk.addInt("fs", f.fs);
    pk.addInt("ps", 0x0AA);
    pk.addInt("h", 1091445);
    pk.addUint("mo", 1);
    if (f.region) pk.addUint("lrg", 1);
    pk.addDouble("lat", f.fix ? 34.12345 : 0.0, 5);
    pk.addDouble("lon", f.fix ? -117.12345 : 0.0, 5);
    pk.addInt("nsat", f.fix ? 15 : 0);
    if (f.fix) pk.addInt("hacc", 2);
    pk.addFloat("palt", 0.3f, 1);
    pk.addFloat("arate", 0.0f, 1);
    pk.addFloat("galt", f.fix ? 412.6f : 0.0f, 1);
    pk.addFloat("ve", -0.0f, 1);
    pk.addFloat("vn", 0.1f, 1);
    pk.addFloat("vu", -0.1f, 1);
    pk.addFloat("malt", 0.0f, 1);
    pk.addFloat("mspd", 0.0f, 1);
    pk.addFloat("soc", 79.3f, 1);
    pk.addFloat("cur", -285.0f, 1);
    pk.addFloat("vol", 7.90f, 2);
    pk.endTier1();
    pk.addFloat("rcmd", 0.0f, 1);
    pk.addFloat("q0", 0.707f, 3);
    pk.addFloat("q1", -0.012f, 3);
    pk.addFloat("q2", 0.004f, 3);
    pk.addFloat("q3", -0.707f, 3);
    pk.addFloat("gx", 0.0f, 1);
    pk.addFloat("gy", 0.0f, 1);
    pk.addFloat("gz", 0.1f, 1);
    pk.addFloat("lx", -0.6f, 1);
    pk.addFloat("ly", -0.4f, 1);
    pk.addFloat("lz", 9.8f, 1);
    pk.addFloat("ccur", 0.0f, 2);
    pk.addFloat("scur", 0.0f, 2);
    pk.addFloat("scap", 2.50f, 2);
    pk.addUint("hu", 2);
    if (f.gnss_imu)
    {
        pk.addUint("gi", 3);
        pk.addUint("gw", 12);
    }
    pk.addUint("mst", 1);
    pk.addString("mfw", "8b2e11f5+20261122-1217");
    pk.addFloat("rxk", 0.0f, 1);
    pk.addFloat("wrk", 0.0f, 1);
    pk.addUint("frx", 0);
    pk.addUint("fdr", 0);
    pk.addFloat("hx", -0.5f, 1);
    pk.addFloat("hy", -1.9f, 1);
    pk.addFloat("hz", 10.3f, 1);
    if (f.af) pk.addString("af", f.af);
}

// As wide as "gt" prints: 254 satellites, the strongest at 254 dB-Hz.
constexpr uint32_t kWidestGt = 254u | (254u << 8);

}  // namespace

TEST(TelemetryJsonPacker, AnExtraGoesInWhereThereIsRoom)
{
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), 509);
    pk.addString("st", "READY");
    pk.addInt("nsat", 0);
    EXPECT_TRUE(pk.addUintIfRoom("gt", 10759));
    pk.finish();
    EXPECT_STREQ(buf, "{\"st\":\"READY\",\"nsat\":0,\"gt\":10759}");
    EXPECT_FALSE(pk.dropped());
}

// One byte short it is left out and the frame says nothing: no "tr":1.
TEST(TelemetryJsonPacker, AnExtraWithNoRoomIsLeftOutUnflagged)
{
    const int first = (int)std::strlen("{\"st\":\"READY\"");
    const int field = (int)std::strlen(",\"gt\":10759");
    // the smallest window the field fits: its bytes, and the reserve less the NUL's place
    const int smallest = first + field + (int)TelemetryJsonPacker::kReserve - 1;
    for (int spare : {-1, 0, 1})
    {
        char buf[640];
        const size_t window = (size_t)(smallest + spare);
        TelemetryJsonPacker pk(buf, sizeof(buf), window);
        pk.addString("st", "READY");
        const bool in = pk.addUintIfRoom("gt", 10759);
        const size_t n = pk.finish();
        const std::string s(buf);
        EXPECT_EQ(in, spare >= 0) << spare;
        EXPECT_EQ(has(s, "\"gt\":10759}"), spare >= 0) << s;
        EXPECT_FALSE(pk.dropped()) << spare;
        EXPECT_FALSE(has(s, "\"tr\"")) << s;
        EXPECT_LE(n, window);
        EXPECT_EQ(s.back(), '}');
    }
    // an owed field one byte short is flagged, as it always was: the difference is the extra's alone
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), (size_t)(smallest - 1));
    pk.addString("st", "READY");
    pk.addUint("gt", 10759);
    pk.finish();
    EXPECT_TRUE(pk.dropped());
    EXPECT_TRUE(has(std::string(buf), "\"tr\":1}"));
}

// A frame that already left an owed field out carries no extra: its room is
// the owed fields'.
TEST(TelemetryJsonPacker, AnExtraNeverRidesATrimmedFrame)
{
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), 40);
    pk.addString("st", "READY");
    pk.endTier1();
    pk.addString("mfw", "8b2e11f5+20261122-1217");   // does not fit: the frame is trimmed
    ASSERT_TRUE(pk.dropped());
    EXPECT_FALSE(pk.addUintIfRoom("gt", 7));          // would fit, and stays out
    pk.finish();
    const std::string s(buf);
    EXPECT_FALSE(has(s, "\"gt\""));
    EXPECT_TRUE(has(s, "\"tr\":2}"));
}

// And nothing past the Tier 1 floor, as any field.
TEST(TelemetryJsonPacker, AnExtraStaysBelowTheTier1Floor)
{
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), 30);
    pk.addString("st", "READY");
    pk.addDouble("lat", 34.12345, 5);     // does not fit: Tier 1 incomplete
    pk.endTier1();
    EXPECT_FALSE(pk.addUintIfRoom("gt", 7));
    pk.finish();
    EXPECT_FALSE(has(std::string(buf), "\"gt\""));
}

// Every window, every frame above: offering "gt" last never changes whether
// the frame is whole, never moves it past the window, and where "gt" is in,
// the frame is the one without it, byte for byte, with "gt" before its brace.
TEST(TelemetryJsonPacker, AnExtraNeverCostsAnOwedField)
{
    for (const V10Frame& f : {kTightWithFix, kPx100NoFix, kPx100NoFixLogging})
        for (size_t window = 20; window <= 560; window++)
        {
            char a[640], b[640];
            TelemetryJsonPacker without(a, sizeof(a), window);
            packV10(without, f);
            const bool dropped = without.dropped();
            without.finish();

            TelemetryJsonPacker with(b, sizeof(b), window);
            packV10(with, f);
            const bool in = with.addUintIfRoom("gt", kWidestGt);
            const size_t n = with.finish();
            const std::string sa(a), sb(b);
            ASSERT_EQ(with.dropped(), dropped) << window;
            ASSERT_LE(n, window) << window;
            ASSERT_EQ(has(sb, "\"tr\":"), dropped) << window;
            if (in)
            {
                ASSERT_FALSE(dropped) << window;
                ASSERT_EQ(sb, sa.substr(0, sa.size() - 1) + ",\"gt\":65278}") << window;
            }
            else
            {
                ASSERT_EQ(sb, sa) << window;
            }
        }
}

// The tight frame at MTU 512: a V10's READY frame with a fix is whole by 3 B.
// The out computer sends no "gt" with a fix; were one offered, the frame
// stays whole and does not carry it.
TEST(TelemetryJsonPacker, AnExtraDoesNotTrimTheTightV10ReadyFrame)
{
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), 512 - 3);
    packV10(pk, kTightWithFix);
    ASSERT_FALSE(pk.dropped());
    const bool in = pk.addUintIfRoom("gt", kWidestGt);
    pk.finish();
    const std::string s(buf);
    EXPECT_FALSE(in);
    EXPECT_FALSE(pk.dropped());
    EXPECT_FALSE(has(s, "\"tr\""));
    EXPECT_FALSE(has(s, "\"gt\""));
    EXPECT_TRUE(has(s, ",\"hz\":10.3}")) << s;
    EXPECT_LE(s.size(), 509u);
}

// The case "gt" is for: a V10 with a PX100 in READY, waiting for its first
// fix. The frame carries "gt" at its widest, whole, with 14 B left for sign
// and digit noise.
TEST(TelemetryJsonPacker, V10ReadyFrameWithNoFixCarriesWhatTheReceiverTracks)
{
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), 512 - 3);
    packV10(pk, kPx100NoFix);
    ASSERT_FALSE(pk.dropped());
    EXPECT_TRUE(pk.addUintIfRoom("gt", kWidestGt));
    const size_t n = pk.finish();
    const std::string s(buf);
    EXPECT_FALSE(pk.dropped());
    EXPECT_FALSE(has(s, "\"tr\""));
    EXPECT_TRUE(has(s, "\"lrg\":1,\"lat\":0.00000,\"lon\":0.00000,\"nsat\":0,\"palt\"")) << s;
    EXPECT_TRUE(has(s, ",\"hz\":10.3,\"gt\":65278}")) << s;
    // the widest frame the window takes whole is 501 B (509 less the 8 B "tr":1 would need)
    EXPECT_EQ(n, 487u) << s;
}

// Where it does not show: a V10 with a log file open (PRELAUNCH on). The file
// name leaves the frame 2 B of the 501 a whole one may have, so "gt" stays out
// and the frame is what it was, with no "tr":1: the apps show the satellites
// in the fix alone, as before.
TEST(TelemetryJsonPacker, AV10FrameWithALogOpenHasNoRoomForIt)
{
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), 512 - 3);
    packV10(pk, kPx100NoFixLogging);
    ASSERT_FALSE(pk.dropped());
    EXPECT_FALSE(pk.addUintIfRoom("gt", 10759));
    const size_t n = pk.finish();
    const std::string s(buf);
    EXPECT_FALSE(pk.dropped());
    EXPECT_FALSE(has(s, "\"tr\""));
    EXPECT_FALSE(has(s, "\"gt\""));
    EXPECT_TRUE(has(s, ",\"hz\":10.3,\"af\":\"/flight_001.bin\"}")) << s;
    EXPECT_EQ(n, 499u) << s;
}

// Why the navigation filter started without GNSS goes in "fs" bits 11-12, in the
// frames of a receiver with no fix: 2 B more, and both stay whole. The one with
// a log open then has none left, which is why the reason has no key of its own.
TEST(TelemetryJsonPacker, V10FramesWithNoFixCarryWhyWhole)
{
    for (const char* af : {(const char*)nullptr, "/flight_001.bin"})
    {
        V10Frame f = kPx100NoFix;
        f.af = af;
        f.fs = 16 | (af ? 0x40 : 0) | kNoFixReason;
        char buf[640];
        TelemetryJsonPacker pk(buf, sizeof(buf), 512 - 3);
        packV10(pk, f);
        ASSERT_FALSE(pk.dropped());
        EXPECT_EQ(pk.addUintIfRoom("gt", kWidestGt), af == nullptr);   // "gt" as before it
        const size_t n = pk.finish();
        const std::string s(buf);
        EXPECT_FALSE(pk.dropped());
        EXPECT_FALSE(has(s, "\"tr\"")) << s;
        EXPECT_TRUE(has(s, af ? ",\"fs\":4176," : ",\"fs\":4112,")) << s;
        EXPECT_EQ(n, af ? 501u : 489u) << s;   // 501: one byte short of what the window takes whole
    }
}

// "fs" bits 13 and 14, a board that switched itself on after a flight that never
// ended cleanly, are a fifth digit: both frames still go in whole, the one with
// a log open with no byte left.
TEST(TelemetryJsonPacker, ASelfPoweredV10FrameWithNoFixFitsWhole)
{
    for (const char* af : {(const char*)nullptr, "/flight_001.bin"})
    {
        V10Frame f = kPx100NoFix;
        f.af = af;
        f.fs = 16 | (af ? 0x40 : 0) | kNoFixReason | 0x2000 | 0x4000;
        char buf[640];
        TelemetryJsonPacker pk(buf, sizeof(buf), 512 - 3);
        packV10(pk, f);
        const size_t n = pk.finish();
        const std::string s(buf);
        EXPECT_FALSE(pk.dropped()) << s;
        EXPECT_FALSE(has(s, "\"tr\"")) << s;
        EXPECT_TRUE(has(s, af ? ",\"fs\":28752," : ",\"fs\":28688,")) << s;
        EXPECT_EQ(n, af ? 502u : 479u) << s;   // 502: the widest the window takes whole
    }
}

// ── What "tr" says: 1 when the frame lost a Tier 1 field, 2 when Tier 1 went
// in whole and only the fields below it were left out. The apps show their
// "Blanks are not sensor failures" line for 1 alone.

namespace {

// packV10's Tier 1 keys for one frame, in its order.
std::vector<std::string> tier1Keys(const V10Frame& f)
{
    std::vector<std::string> k = {"st", "fs", "ps", "h", "mo"};
    if (f.region) k.push_back("lrg");
    for (const char* key : {"lat", "lon", "nsat"}) k.push_back(key);
    if (f.fix) k.push_back("hacc");
    for (const char* key : {"palt", "arate", "galt", "ve", "vn", "vu", "malt", "mspd", "soc", "cur", "vol"})
        k.push_back(key);
    return k;
}

}  // namespace

// Every window from the 23-B default past MTU 512, every frame above: "tr":1
// exactly when one of the frame's Tier 1 keys is missing, "tr":2 exactly when
// they are all there and something else was left out.
TEST(TelemetryJsonPacker, TheFlagSaysWhetherTier1IsWhole)
{
    for (const V10Frame& f : {kTightWithFix, kPx100NoFix, kPx100NoFixLogging})
    {
        bool saw1 = false, saw2 = false;
        for (size_t window = 20; window <= 560; window++)
        {
            char buf[640];
            TelemetryJsonPacker pk(buf, sizeof(buf), window);
            packV10(pk, f);
            pk.finish();
            const std::string s(buf);
            bool whole = true;
            for (const std::string& key : tier1Keys(f))
                if (!has(s, ("\"" + key + "\":").c_str())) whole = false;
            ASSERT_EQ(has(s, "\"tr\":1}"), !whole) << s;
            ASSERT_EQ(has(s, "\"tr\":2}"), whole && pk.dropped()) << s;
            saw1 |= !whole;
            saw2 |= whole && pk.dropped();
        }
        EXPECT_TRUE(saw1);   // the sweep reaches both values for every frame
        EXPECT_TRUE(saw2);
    }
}

// Before the MTU exchange the window is the 23-B default: only the top of
// Tier 1 fits, and the frame says so with the value the apps speak up for.
TEST(TelemetryJsonPacker, TheDefaultMtuWindowSaysTier1WasCut)
{
    char buf[640];
    TelemetryJsonPacker pk(buf, sizeof(buf), 23 - 3);
    packV10(pk, kTightWithFix);
    const size_t n = pk.finish();
    const std::string s(buf);
    EXPECT_LE(n, 20u);
    EXPECT_TRUE(has(s, ",\"tr\":1}")) << s;
    EXPECT_TRUE(pk.tier1Dropped());
}

// "tr":2 is as wide as "tr":1, so the bytes held back for the flag still cover
// it: a frame that fills the window to the byte below Tier 1 stays inside it.
TEST(TelemetryJsonPacker, TheTailOnlyFlagFitsTheSameReserve)
{
    const size_t first = std::strlen("{\"st\":\"READY\"");
    const size_t window = first + TelemetryJsonPacker::kReserve - 1;
    char buf[64];
    TelemetryJsonPacker pk(buf, sizeof(buf), window);
    pk.addString("st", "READY");
    pk.endTier1();
    pk.addInt("n", 7);   // no room
    const size_t n = pk.finish();
    EXPECT_STREQ(buf, "{\"st\":\"READY\",\"tr\":2}");
    EXPECT_EQ(n, window);
}
