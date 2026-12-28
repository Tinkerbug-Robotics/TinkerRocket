// #2157 E5 — a launch while the phone is being served must still be heard.
//
// The OC drops the FC's whole stream for the length of a download, and its half
// of the pyro arm goes up only when it hears INFLIGHT. These run the real frame
// layout and CRC through the tap the DMA callback uses on the buffers it drops,
// and through the rule that turns what it finds into "give the transfer up".
//
// What they cannot show is the ISR, the tasks and the pin. That is the bench
// check in tests/bench/2157_e5_launch_during_download.txt.
#include <gtest/gtest.h>

#include <cstring>
#include <vector>

#include "RocketComputerTypes.h"
#include "arm_consent_policy.h"
#include "blind_window_policy.h"
#include "crc16_fast.h"
#include "phone_io_launch_watch.h"

using PhoneIoLaunchWatch::AbortNotice;
using PhoneIoLaunchWatch::Frame;
using PhoneIoLaunchWatch::FrameTap;
using PhoneIoLaunchWatch::kFrames;
using PhoneIoLaunchWatch::kMaxPayload;
using PhoneIoLaunchWatch::kSlots;
using PhoneIoLaunchWatch::missedMs;
using PhoneIoLaunchWatch::Watch;

namespace {

constexpr size_t kBufBytes = 1024;   // out_computer kI2sRxDmaFrameNum * 4 at 88200
constexpr size_t kMinPayload = sizeof(NonSensorData);

std::vector<uint8_t> packFrame(uint8_t type, const std::vector<uint8_t>& payload)
{
    std::vector<uint8_t> f = {0xAA, 0x55, 0xAA, 0x55, type, (uint8_t)payload.size()};
    f.insert(f.end(), payload.begin(), payload.end());
    const uint16_t crc = crc16Frame(f.data() + 4, f.size() - 4);
    f.push_back((uint8_t)(crc >> 8));
    f.push_back((uint8_t)(crc & 0xFF));
    return f;
}

std::vector<uint8_t> nonSensor(uint32_t time_us, RocketState state, size_t extra = 0)
{
    NonSensorData d = {};
    d.time_us      = time_us;
    d.rocket_state = (uint8_t)state;
    std::vector<uint8_t> p(sizeof d + extra, 0x5A);
    std::memcpy(p.data(), &d, sizeof d);
    return packFrame(NON_SENSOR_MSG, p);
}

bool crcOk(const Frame& f)
{
    const uint16_t want = (uint16_t)((f.bytes[f.len - 2] << 8) | f.bytes[f.len - 1]);
    return crc16Frame(f.bytes + 4, f.len - 6u) == want;
}

bool scan(FrameTap& t, const std::vector<uint8_t>& b)
{
    return t.scan(b.data(), b.size(), NON_SENSOR_MSG, kMinPayload);
}

bool feed(Watch& w, uint32_t time_us, bool inflight, uint32_t now_ms)
{
    return w.fresh(time_us, now_ms) && w.step(inflight, now_ms);
}

// What main.cpp's parser task does with the tap.
bool drain(FrameTap& tap, Watch& w, uint32_t now_ms)
{
    bool launched = false;
    Frame f;
    while (tap.pop(f))
    {
        if (!crcOk(f)) continue;
        NonSensorData d;
        std::memcpy(&d, f.bytes + 6, sizeof d);
        launched |= feed(w, d.time_us, d.rocket_state == INFLIGHT, now_ms);
    }
    return launched;
}

}  // namespace

// ---- The tap -----------------------------------------------------------------

TEST(PhoneIoLaunchWatchTap, TakesAWholeFrameOutOfABufferOfOtherTraffic)
{
    std::vector<uint8_t> buf(100, 0x00);                       // idle fill
    const auto imu = packFrame(ISM6HG256_MSG, std::vector<uint8_t>(22, 0x11));
    const auto ns  = nonSensor(1234, INFLIGHT);
    buf.insert(buf.end(), imu.begin(), imu.end());
    buf.insert(buf.end(), ns.begin(), ns.end());
    buf.insert(buf.end(), imu.begin(), imu.end());

    FrameTap tap;
    ASSERT_TRUE(scan(tap, buf));
    Frame f;
    ASSERT_TRUE(tap.pop(f));
    ASSERT_EQ(f.len, ns.size());
    EXPECT_EQ(0, std::memcmp(f.bytes, ns.data(), ns.size()));
    EXPECT_TRUE(crcOk(f));
    EXPECT_FALSE(tap.pop(f)) << "the IMU frames are none of the tap's business";
}

TEST(PhoneIoLaunchWatchTap, AFrameCutByTheBufferEndIsLeftAndNothingIsReadPastIt)
{
    const auto ns = nonSensor(1, INFLIGHT);
    for (size_t keep = 0; keep < ns.size(); ++keep)
    {
        // Exactly `keep` bytes on the heap, so a build with AddressSanitizer
        // catches a read past the end.
        const std::vector<uint8_t> cut(ns.begin(), ns.begin() + (long)keep);
        FrameTap tap;
        EXPECT_FALSE(scan(tap, cut)) << "kept " << keep << " of " << ns.size();
    }
}

TEST(PhoneIoLaunchWatchTap, ANewerFcsLongerFrameIsStillHeard)
{
    // processFrame accepts payload_len >= sizeof(NonSensorData); the tap must too,
    // or an FC one release ahead makes the OC deaf again.
    FrameTap tap;
    ASSERT_TRUE(scan(tap, nonSensor(7, INFLIGHT, /*extra=*/8)));
    Watch w;
    w.begin(false, 0);
    Frame f;
    ASSERT_TRUE(tap.pop(f));
    EXPECT_TRUE(crcOk(f));
    NonSensorData d;
    std::memcpy(&d, f.bytes + 6, sizeof d);
    EXPECT_EQ(d.time_us, 7u);
    EXPECT_EQ(d.rocket_state, INFLIGHT);
}

TEST(PhoneIoLaunchWatchTap, ALengthThatCannotBeOneOfOursIsPassedOver)
{
    FrameTap tap;
    EXPECT_FALSE(scan(tap, packFrame(NON_SENSOR_MSG, std::vector<uint8_t>(kMinPayload - 1))));
    EXPECT_FALSE(scan(tap, packFrame(NON_SENSOR_MSG, std::vector<uint8_t>(kMaxPayload + 1))));

    // A start sequence inside junk must not hide the real frame behind it.
    std::vector<uint8_t> buf = {0xAA, 0x55, 0xAA, 0x55, NON_SENSOR_MSG, 0xFF};
    const auto ns = nonSensor(9, PRELAUNCH);
    buf.insert(buf.end(), ns.begin(), ns.end());
    EXPECT_TRUE(scan(tap, buf));
}

TEST(PhoneIoLaunchWatchTap, AFullTapKeepsTheOldFramesAndRecovers)
{
    FrameTap tap;
    for (uint32_t i = 0; i < kSlots + 3; ++i) (void)scan(tap, nonSensor(i, INFLIGHT));
    Frame f;
    uint32_t n = 0;
    while (tap.pop(f))
    {
        NonSensorData d;
        std::memcpy(&d, f.bytes + 6, sizeof d);
        EXPECT_EQ(d.time_us, n) << "in arrival order, none overwritten";
        ++n;
    }
    EXPECT_EQ(n, kSlots - 1);
    EXPECT_TRUE(scan(tap, nonSensor(99, INFLIGHT)));
    EXPECT_TRUE(tap.pop(f));
}

// ---- The rule ----------------------------------------------------------------

TEST(PhoneIoLaunchWatch, ThreeInflightFramesInARowAreALaunch)
{
    Watch w;
    w.begin(false, 0);
    EXPECT_FALSE(feed(w, 2000, false, 100));
    EXPECT_FALSE(feed(w, 4000, true, 102));
    EXPECT_FALSE(feed(w, 6000, true, 104));
    EXPECT_FALSE(w.heard());
    EXPECT_TRUE(feed(w, 8000, true, 106));
    EXPECT_TRUE(w.heard());
    EXPECT_EQ(w.firstInflightMs(), 102u) << "the launch is the run's FIRST frame";
    EXPECT_FALSE(feed(w, 10000, true, 108)) << "reported once";
    EXPECT_TRUE(w.heard()) << "and it stays heard";
}

TEST(PhoneIoLaunchWatch, OneCorruptFrameDoesNotEndATransfer)
{
    Watch w;
    w.begin(false, 0);
    for (uint32_t i = 1; i < 2000; ++i)
        EXPECT_FALSE(feed(w, i * 2000, i % 50 == 0, i * 2)) << "a lone INFLIGHT frame";
    EXPECT_FALSE(w.heard());
}

TEST(PhoneIoLaunchWatch, TheSameFrameSentAgainCountsOnce)
{
    Watch w;
    w.begin(false, 0);
    for (int i = 0; i < 20; ++i) EXPECT_FALSE(feed(w, 5000, true, 10));
    EXPECT_FALSE(w.heard());
}

// The FC's link can send old frames again: one descriptor of them in every turn of
// the DMA ring (#468), or the whole ring once (#69). processFrame drops those by
// their time. It does not see the frames of a pause, so the watch has to.
TEST(PhoneIoLaunchWatch, OldFramesSentAgainAreDroppedAndCostNothing)
{
    Watch w;
    w.begin(false, 0);
    EXPECT_TRUE(w.fresh(20000000, 0));
    for (uint32_t i = 0; i < 35; ++i)
        EXPECT_FALSE(w.fresh(5000000 + i * 2000, 1)) << "a ring of old frames, in their own order";
    EXPECT_TRUE(w.fresh(20002000, 2)) << "the live stream goes on";

    // An old pad frame between the live ones does not break a launch's run.
    EXPECT_FALSE(feed(w, 20004000, true, 4));
    EXPECT_FALSE(feed(w, 5000000, false, 5));
    EXPECT_FALSE(feed(w, 20006000, true, 6));
    EXPECT_FALSE(feed(w, 20006000, true, 7));
    EXPECT_TRUE(feed(w, 20008000, true, 8));
}

TEST(PhoneIoLaunchWatch, AFrameFromBeforeThePauseIsNotNewInIt)
{
    Watch w;
    w.begin(true, 700000);
    EXPECT_FALSE(w.fresh(698000, 0));
    EXPECT_FALSE(w.fresh(700000, 0));
    EXPECT_TRUE(w.fresh(702000, 1));
}

TEST(PhoneIoLaunchWatch, AnFcResetDuringThePauseDoesNotDeafenIt)
{
    // The FC's clock starts again from zero and stays there. Believed after the
    // same 100 ms as in processFrame, and the launch is heard then.
    Watch w;
    w.begin(true, 900000000);
    uint32_t heard_ms = 0;
    for (uint32_t ms = 0; ms < 400 && heard_ms == 0; ms += 2)
        if (feed(w, 1000 + ms * 1000, true, ms)) heard_ms = ms;
    EXPECT_GE(heard_ms, 100u);
    EXPECT_LE(heard_ms, 110u);
}

TEST(PhoneIoLaunchWatch, TheClocksWrapIsNotAReplay)
{
    // 71.6 minutes after the FC booted (#1719), in the middle of a launch.
    Watch w;
    w.begin(false, 0);
    EXPECT_FALSE(feed(w, 0xFFFFFFFFu - 1500u, true, 0));
    EXPECT_FALSE(feed(w, 500, true, 2));
    EXPECT_TRUE(feed(w, 2500, true, 4));
}

TEST(PhoneIoLaunchWatch, OrdinaryDownloadsAreLeftAlone)
{
    // Every state a flight is normally fetched in, for a ten-minute transfer.
    // LANDED matters most: a rule on the launch flag, which stays latched after
    // landing, would refuse every post-flight download.
    Watch w;
    w.begin(false, 0);
    for (uint32_t i = 1; i < 300000; ++i) ASSERT_FALSE(feed(w, i * 2000, false, i * 2));
    EXPECT_FALSE(w.heard());
}

TEST(PhoneIoLaunchWatch, ALaunchJustBeforeThePauseEndsTheTransferToo)
{
    // The refusal of a download in flight ran a moment too early: every frame
    // of this pause says INFLIGHT, from the first one on.
    Watch w;
    w.begin(false, 0);
    EXPECT_FALSE(feed(w, 2000, true, 0));
    EXPECT_FALSE(feed(w, 4000, true, 2));
    EXPECT_TRUE(feed(w, 6000, true, 4));
}

TEST(PhoneIoLaunchWatch, EachPauseStartsFresh)
{
    Watch w;
    w.begin(false, 0);
    for (uint32_t i = 1; i <= kFrames; ++i) (void)feed(w, i, true, i);
    ASSERT_TRUE(w.heard());
    w.begin(false, 0);
    EXPECT_FALSE(w.heard());
    // Two frames from before must not carry into this pause's run.
    EXPECT_FALSE(feed(w, 100, true, 100));
    EXPECT_FALSE(feed(w, 101, true, 101));
    EXPECT_TRUE(feed(w, 102, true, 102));
}

// ---- Both, against a stream --------------------------------------------------

// The FC's link as the DMA cuts it: a NonSensorData frame every 2 ms among other
// frames, 352.8 kB/s, in 1024-byte buffers. Launch, at every phase of the frame
// against the buffer, must be heard within a few buffers.
TEST(PhoneIoLaunchWatch, ALaunchIsHeardAtEveryPhaseOfTheStream)
{
    constexpr size_t kBytesPer2ms = 706;      // 352.8 kB/s
    constexpr int    kPadFrames = 6, kFlightFrames = 14;
    uint32_t worst_ms = 0;

    for (size_t phase = 0; phase < kBufBytes; ++phase)
    {
        std::vector<uint8_t> s(phase, 0x00);
        size_t launch_at = 0;
        for (int i = 0; i < kPadFrames + kFlightFrames; ++i)
        {
            const size_t start = s.size();
            if (i == kPadFrames) launch_at = start;
            const auto ns = nonSensor((uint32_t)i * 2000u + 1u,
                                      i < kPadFrames ? PRELAUNCH : INFLIGHT);
            s.insert(s.end(), ns.begin(), ns.end());
            while (s.size() + 30 <= start + kBytesPer2ms)
            {
                const auto imu = packFrame(ISM6HG256_MSG, std::vector<uint8_t>(22, (uint8_t)i));
                s.insert(s.end(), imu.begin(), imu.end());
            }
            s.resize(start + kBytesPer2ms, 0x00);
        }

        FrameTap tap;
        Watch w;
        w.begin(false, 0);
        size_t heard_at = 0;
        for (size_t off = 0; off + kBufBytes <= s.size() && heard_at == 0; off += kBufBytes)
        {
            const std::vector<uint8_t> buf(s.begin() + (long)off,
                                           s.begin() + (long)(off + kBufBytes));
            (void)scan(tap, buf);
            if (drain(tap, w, (uint32_t)(off / 353)))
                heard_at = off + kBufBytes;
        }
        ASSERT_NE(heard_at, 0u) << "never heard at phase " << phase;
        ASSERT_GT(heard_at, launch_at);
        worst_ms = std::max(worst_ms, (uint32_t)((heard_at - launch_at) / 353));
    }
    EXPECT_LE(worst_ms, 15u) << "the bench criterion is 100 ms from launch to consent";
}

// ---- A simulation --------------------------------------------------------------

// Arm consent must not go up for a simulation (arm_consent_policy.h). One whose
// start reached the FC just before a download is INFLIGHT, with the flag, before
// processFrame has seen ten flagged frames in a row. The parser task therefore
// steps the same latch with the frames of the pause.
TEST(PhoneIoLaunchWatch, ASimulationStartedAsThePauseBeganGetsNoConsentAfterIt)
{
    ArmConsentPolicy::SimFlightLatch paused, deaf;
    Watch w;
    w.begin(false, 0);
    uint32_t t = 0;
    for (int i = 0; i < 2500; ++i, t += 2000)   // the sim's 5 s on the pad
        if (w.fresh(t, t / 1000)) (void)ArmConsentPolicy::step(paused, false, true);
    while (!w.heard())
    {
        t += 2000;
        if (w.fresh(t, t / 1000)) (void)ArmConsentPolicy::step(paused, true, true);
        (void)w.step(true, t / 1000);
    }
    // The first frame processFrame sees.
    EXPECT_TRUE(ArmConsentPolicy::step(paused, true, true));
    EXPECT_FALSE(ArmConsentPolicy::step(deaf, true, true))
        << "without the pause's frames this would have been consent for 18 ms";

    // And a real launch out of the same pause is no simulation.
    ArmConsentPolicy::SimFlightLatch real;
    for (int i = 0; i < 2500; ++i) (void)ArmConsentPolicy::step(real, false, false);
    for (int i = 0; i < 100; ++i) EXPECT_FALSE(ArmConsentPolicy::step(real, true, false));
}

// #1774's rule with the pause's frames: the latch must not be filled by frames that
// were sent again. A simulation ran before this pause and was stopped; the rocket
// then launches for real, and the link repeats a ring of the simulation's frames.
TEST(PhoneIoLaunchWatch, ASimulationsFramesSentAgainDoNotTakeARealLaunchsConsent)
{
    ArmConsentPolicy::SimFlightLatch latch, unfiltered;
    Watch w;
    w.begin(true, 60000000);
    uint32_t t = 60002000;
    auto frame = [&](uint32_t time_us, bool inflight, bool sim) {
        (void)ArmConsentPolicy::step(unfiltered, inflight, sim);
        if (w.fresh(time_us, t / 1000)) (void)ArmConsentPolicy::step(latch, inflight, sim);
    };
    for (int i = 0; i < 50; ++i, t += 2000) frame(t, false, false);
    frame(t, true, false);
    for (uint32_t i = 0; i < 2 * SimFlagRun::kFrames; ++i) frame(30000000 + i * 2000, true, true);
    t += 2000;
    frame(t, true, false);
    EXPECT_FALSE(latch.sim) << "consent for a real flight";
    EXPECT_TRUE(unfiltered.sim) << "this test would not see the fault";
}

// ---- Telling the app ---------------------------------------------------------

TEST(PhoneIoLaunchWatchNotice, GoesOutTwiceAndRetriesWhatTheStackHadNoRoomFor)
{
    AbortNotice n;
    EXPECT_FALSE(n.due(0)) << "nothing is owed before a transfer is given up";
    n.begin(4096, 1000);
    ASSERT_TRUE(n.due(1000)) << "the next loop pass, not a wait later";
    n.tried(false, 1000);
    EXPECT_FALSE(n.due(1049)) << "a full queue drains per connection event";
    ASSERT_TRUE(n.due(1050));
    EXPECT_EQ(n.offset(), 4096u);
    n.tried(true, 1050);
    ASSERT_TRUE(n.due(1100));
    n.tried(true, 1100);
    EXPECT_FALSE(n.due(1150)) << "two copies, then done";
    EXPECT_FALSE(n.due(100000));
}

TEST(PhoneIoLaunchWatchNotice, APhoneThatIsGoneIsNotChased)
{
    AbortNotice n;
    n.begin(0, 0xFFFFFF00u);   // across the wrap of millis()
    uint32_t tries = 0, t = 0xFFFFFF00u;
    for (int i = 0; i < 1000; ++i, t += 10)
        if (n.due(t)) { n.tried(false, t); ++tries; }
    EXPECT_GT(tries, 50u);
    EXPECT_LE(tries, AbortNotice::kGiveUpMs / AbortNotice::kEveryMs);
    n.begin(0, 5);
    n.clear();                 // a new download starts
    EXPECT_FALSE(n.due(5));
}

// ---- What it does to the warning ---------------------------------------------

TEST(PhoneIoLaunchWatch, AHeardLaunchIsClippedHoweverLongTheDownloadHadRun)
{
    using BlindWindowPolicy::classify;
    using BlindWindowPolicy::Verdict;
    // Nine minutes into a download, heard, and back in 60 ms: the log exists
    // and consent was up. Before E5 the nine minutes were the verdict.
    const uint32_t started = 1000, launch = started + 540000, resumed = launch + 60;
    EXPECT_EQ(classify(true, false, false, missedMs(true, launch, started, resumed)),
              Verdict::LaunchClipped);
    // Not heard (the link broken for the whole pause): still a lost launch.
    EXPECT_EQ(classify(true, false, false, missedMs(false, 0, started, resumed)),
              Verdict::LaunchLost);
    // Heard, but the transfer took over a second to stop: that is lost too.
    EXPECT_EQ(classify(true, false, false, missedMs(true, launch, started, launch + 1000)),
              Verdict::LaunchLost);
    // Across the 49.7-day wrap of millis().
    EXPECT_EQ(missedMs(true, 0xFFFFFFF0u, 0, 0x10u), 0x20u);
}
