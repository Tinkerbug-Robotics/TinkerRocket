// #2157: the blue heartbeat light. Two flashes a beat while the board waits for
// launch, one in every other state, and never none (#1137 item 1). The tests
// run the light the way the loop does, with config.h's timing.

#include <gtest/gtest.h>

#include <utility>
#include <vector>

#include "config.h"
#include "heartbeat_policy.h"

using HeartbeatPolicy::Flasher;
using HeartbeatPolicy::flashesFor;

namespace {

constexpr uint32_t kFlash = config::BLUE_LED_FLASH_MS;
constexpr uint32_t kGap   = config::BLUE_LED_GAP_MS;
constexpr uint32_t kBeat  = config::HEARTBEAT_INTERVAL_MS;

// (on at, off at), in ms from the start of the beat.
using Flashes = std::vector<std::pair<uint32_t, uint32_t>>;

// One beat from t0, with a loop pass every `pass_ms`.
Flashes beat(uint32_t t0, uint8_t flashes, uint32_t pass_ms)
{
    Flasher f;
    Flashes out;
    f.start(t0, flashes);
    if (f.lit()) out.push_back({0, 0});
    for (uint32_t t = pass_ms; t < kBeat; t += pass_ms)
    {
        if (!f.step(t0 + t, kFlash, kGap)) continue;
        if (f.lit()) out.push_back({t, 0});
        else         out.back().second = t;
    }
    EXPECT_FALSE(f.lit()) << "the light stays on after the beat";
    return out;
}

}  // namespace

TEST(HeartbeatPolicy, TwoFlashesOnlyWhileWaitingForLaunch) {
    EXPECT_EQ(flashesFor(PRELAUNCH), 2);
    EXPECT_EQ(flashesFor(INITIALIZATION), 1);
    EXPECT_EQ(flashesFor(READY), 1);
    EXPECT_EQ(flashesFor(INFLIGHT), 1);
    EXPECT_EQ(flashesFor(LANDED), 1);
    EXPECT_EQ(flashesFor(MAG_CALIBRATION), 1);
}

TEST(HeartbeatPolicy, OneFlashIsTheOldHeartbeat) {
    EXPECT_EQ(beat(5000, 1, 1), (Flashes{{0, kFlash}}));
}

TEST(HeartbeatPolicy, TwoFlashesHaveTheGapBetweenThem) {
    EXPECT_EQ(beat(5000, 2, 1),
              (Flashes{{0, kFlash}, {kFlash + kGap, kFlash + kGap + kFlash}}));
}

TEST(HeartbeatPolicy, TheDarkBetweenBeatsIsLongerThanTheGap) {
    // Otherwise pairs run together into an even blink, which is what the
    // self-powered boot cue looks like.
    const uint32_t dark = kBeat - (kFlash + kGap + kFlash);
    EXPECT_GE(dark, 3 * kGap);
}

TEST(HeartbeatPolicy, ASlowLoopStillShowsTwoFlashes) {
    for (uint32_t pass : {7u, 45u, 90u, 170u, 210u})
    {
        const Flashes f = beat(5000, 2, pass);
        ASSERT_EQ(f.size(), 2u) << "pass " << pass;
        EXPECT_GE(f[1].first - f[0].second, kGap) << "pass " << pass;
        EXPECT_GE(f[0].second - f[0].first, kFlash) << "pass " << pass;
        EXPECT_GE(f[1].second - f[1].first, kFlash) << "pass " << pass;
    }
}

TEST(HeartbeatPolicy, TheClockWrapsInsideABeat) {
    EXPECT_EQ(beat(UINT32_MAX - 60, 2, 1), beat(5000, 2, 1));
}

TEST(HeartbeatPolicy, StopEndsTheBeat) {
    // A boot cue has handed the light back: nothing of the old beat may show.
    Flasher f;
    f.start(0, 2);
    f.stop();
    EXPECT_FALSE(f.lit());
    for (uint32_t t = 1; t < kBeat; ++t)
        ASSERT_FALSE(f.step(t, kFlash, kGap)) << t;
}

TEST(HeartbeatPolicy, AnIdleLightNeverChanges) {
    Flasher f;
    for (uint32_t t = 0; t < kBeat; ++t)
        ASSERT_FALSE(f.step(t, kFlash, kGap)) << t;
}
