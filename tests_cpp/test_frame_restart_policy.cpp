// #1784: after a frame change on the pad, the navigation filter starts again
// at once from the held fix (flight_computer/main/frame_restart_policy.h),
// not on the next slow one.
//
// A re-snap (or an orientation set from the app) clears the filter, which
// then started only on the next fix that passed gate 3 (a receiver speed under
// 2 m/s among them). A re-snap from the last still window just before
// ignition could fly the rocket with no navigation filter, or, on the
// raw-filter images, with the raw filter in its old frame.
//
// These tests run the rule, and a model of main.cpp's pass (800 Hz, a fix
// every 50 ms) with the real nav_start::RestWatch judging rest from the IMU.

#include <gtest/gtest.h>

#include <cstdint>

#include "frame_restart_policy.h"
#include "nav_start_policy.h"

using FrameRestart::kMaxFixAgeMs;
using FrameRestart::kWindowMs;

namespace {

constexpr uint16_t kRing = 16;   // main.cpp kInitGyroWin

TEST(FrameRestart, nothingWithoutAFrameChange)
{
    FrameRestart::State s;
    for (int i = 0; i < 100; ++i) FrameRestart::sampleTaken(s);
    EXPECT_FALSE(FrameRestart::startNow(s, 1000, true, 990, true, true, kRing));
}

TEST(FrameRestart, startsOnceTheRingHasRefilledInTheNewFrame)
{
    FrameRestart::State s;
    FrameRestart::frameChanged(s, 1000);
    FrameRestart::sampleTaken(s);   // the change's own pass: the old frame's
    for (int i = 0; i < kRing - 1; ++i)
    {
        FrameRestart::sampleTaken(s);
        ASSERT_FALSE(FrameRestart::startNow(s, 1010, true, 990, true, true, kRing)) << i;
    }
    FrameRestart::sampleTaken(s);
    EXPECT_TRUE(FrameRestart::startNow(s, 1020, true, 990, true, true, kRing));
    FrameRestart::started(s);
    EXPECT_FALSE(s.pending);
    EXPECT_FALSE(FrameRestart::startNow(s, 1021, true, 990, true, true, kRing)) << "once";
}

TEST(FrameRestart, eachConditionHolds)
{
    FrameRestart::State s;
    FrameRestart::frameChanged(s, 1000);
    for (int i = 0; i <= kRing; ++i) FrameRestart::sampleTaken(s);
    ASSERT_TRUE(FrameRestart::startNow(s, 1020, true, 990, true, true, kRing));
    EXPECT_FALSE(FrameRestart::startNow(s, 1020, false, 990, true, true, kRing)) << "a fix that failed gate 3";
    EXPECT_FALSE(FrameRestart::startNow(s, 1020, true, 990, false, true, kRing)) << "not at rest";
    EXPECT_FALSE(FrameRestart::startNow(s, 1020, true, 990, true, false, kRing)) << "not on the pad";
    EXPECT_TRUE(FrameRestart::startNow(s, 990 + kMaxFixAgeMs, true, 990, true, true, kRing));
    EXPECT_FALSE(FrameRestart::startNow(s, 990 + kMaxFixAgeMs + 1, true, 990, true, true, kRing)) << "a stale fix";
    EXPECT_TRUE(FrameRestart::startNow(s, 1000 + kWindowMs, true, 1000 + kWindowMs - 10, true, true, kRing));
    EXPECT_FALSE(FrameRestart::startNow(s, 1000 + kWindowMs + 1, true, 1000 + kWindowMs - 10, true, true, kRing))
        << "past the window: the next slow fix, as before";
}

TEST(FrameRestart, everyStartWaitsWhileTheRingRefills)
{
    FrameRestart::State s;
    EXPECT_FALSE(FrameRestart::holdsStart(s, kRing)) << "no change, no hold";
    FrameRestart::frameChanged(s, 1000);
    for (int i = 0; i < kRing; ++i)
    {
        EXPECT_TRUE(FrameRestart::holdsStart(s, kRing)) << i;
        FrameRestart::sampleTaken(s);
    }
    EXPECT_TRUE(FrameRestart::holdsStart(s, kRing)) << "the change's own sample did not count";
    FrameRestart::sampleTaken(s);
    EXPECT_FALSE(FrameRestart::holdsStart(s, kRing));
}

TEST(FrameRestart, aChangeWhileOnePendsMarksItAgain)
{
    FrameRestart::State s;
    EXPECT_TRUE(FrameRestart::marks(s, true)) << "a running filter";
    EXPECT_FALSE(FrameRestart::marks(s, false)) << "an unstarted filter, nothing pending";
    FrameRestart::frameChanged(s, 1000);
    EXPECT_TRUE(FrameRestart::marks(s, false)) << "the filter cleared, the restart pending";
    FrameRestart::started(s);
    EXPECT_FALSE(FrameRestart::marks(s, false));
}

TEST(FrameRestart, theMillisecondWrap)
{
    FrameRestart::State s;
    FrameRestart::frameChanged(s, 0xFFFFFFF0u);
    for (int i = 0; i <= kRing; ++i) FrameRestart::sampleTaken(s);
    EXPECT_TRUE(FrameRestart::startNow(s, 0x10u, true, 0xFFFFFFE0u, true, true, kRing));
    EXPECT_FALSE(FrameRestart::startNow(s, 0x10u, true, 0xFFFFF000u, true, true, kRing))
        << "a fix 4 s before the wrap is stale";
}

TEST(FrameRestart, aSecondChangeStartsTheRefillOver)
{
    FrameRestart::State s;
    FrameRestart::frameChanged(s, 1000);
    for (int i = 0; i < 10; ++i) FrameRestart::sampleTaken(s);
    FrameRestart::frameChanged(s, 1010);
    for (int i = 0; i < kRing; ++i) FrameRestart::sampleTaken(s);
    EXPECT_FALSE(FrameRestart::startNow(s, 1030, true, 1005, true, true, kRing)) << "its own pass skipped again";
    FrameRestart::sampleTaken(s);
    EXPECT_TRUE(FrameRestart::startNow(s, 1031, true, 1005, true, true, kRing));
}

// main.cpp's pass: the IMU at 800 Hz, a fix every 50 ms, the rule, and the
// filter's two ways to start (the rule's, or a new fix that passes gate 3).
struct Pad
{
    nav_start::RestWatch rest;
    FrameRestart::State  rule;
    bool     fixed = true;
    bool     filter = true;
    uint32_t started_at = 0;
    bool     held_gate3 = false;
    uint32_t held_ms = 0;
    double   t_ms = 0.0;

    bool     old_frame_start = false;   // a start before the ring had refilled in the new frame
    uint16_t new_frame_samples = 0;     // the model's own count, to judge that by

    // one pass, in main.cpp's order: the estimator (a re-snap at `snap`), the
    // ring's sample, the fix and its gate 3, the start. `thrust` m/s^2 along
    // the nose, the receiver's speed `speed`
    void pass(double thrust, float speed, bool snap = false)
    {
        t_ms += 1.25;
        const uint32_t now = static_cast<uint32_t>(t_ms);
        rest.feed(now, 9.80665 + thrust, 0.0, 0.0, 0.1, -0.1, 0.05);
        if (snap) reSnap();
        if (!filter)
        {
            FrameRestart::sampleTaken(rule);
            if (!snap) new_frame_samples++;
        }
        const bool new_fix = (static_cast<uint32_t>(t_ms / 1.25) % 40) == 0;   // 20 Hz
        const bool gate3 = new_fix && speed < 2.0f;
        if (new_fix)
        {
            held_gate3 = gate3;
            held_ms = now;
        }
        if (!filter)
        {
            const bool now_start = fixed && FrameRestart::startNow(rule, now, held_gate3, held_ms, rest.atRest(), true, kRing);
            const bool hold = fixed && FrameRestart::holdsStart(rule, kRing);
            if (!hold && (gate3 || now_start))
            {
                filter = true;
                started_at = now;
                old_frame_start = new_frame_samples < kRing;
                FrameRestart::started(rule);
            }
        }
    }
    void reSnap()
    {
        filter = false;   // handleOrientationEstimate clears ekf_initialized
        new_frame_samples = 0;
        FrameRestart::frameChanged(rule, static_cast<uint32_t>(t_ms));
    }
};

TEST(FrameRestart, aReSnapJustBeforeIgnitionStillLaunchesWithTheFilter)
{
    for (bool fixed : {false, true})
    {
        Pad pad;
        pad.fixed = fixed;
        for (int i = 0; i < 4000; ++i) pad.pass(0.0, 0.1f);   // 5 s still on the rail
        ASSERT_TRUE(pad.rest.atRest());
        const uint32_t t_snap = static_cast<uint32_t>(pad.t_ms);
        pad.reSnap();
        for (int i = 0; i < 24; ++i) pad.pass(0.0, 0.1f);     // 30 ms more on the pad
        // ignition: 5 g, and every fix from here reports the boost's speed
        for (int i = 0; i < 400; ++i) pad.pass(49.0, 20.0f);
        if (fixed)
        {
            EXPECT_TRUE(pad.filter) << "started from the held fix";
            EXPECT_LE(pad.started_at - t_snap, 25u) << "the ring's refill, ~20 ms";
        }
        else
        {
            EXPECT_FALSE(pad.filter) << "before: no navigation filter for the flight";
        }
    }
}

TEST(FrameRestart, aSlowFixOnTheChangesOwnPassWaitsForTheNewFrame)
{
    // #1784's review: the re-snap's pass brings a fix that passes gate 3.
    // Before, the filter started on it from the old frame's gravity and ring.
    for (bool fixed : {false, true})
    {
        Pad pad;
        pad.fixed = fixed;
        for (int i = 0; i < 3999; ++i) pad.pass(0.0, 0.1f);
        pad.pass(0.0, 0.1f, /*snap=*/true);   // pass 4000: a fix pass
        for (int i = 0; i < 100; ++i) pad.pass(0.0, 0.1f);
        ASSERT_TRUE(pad.filter);
        if (fixed)
            EXPECT_FALSE(pad.old_frame_start) << "from the held fix, once the ring had refilled";
        else
            EXPECT_TRUE(pad.old_frame_start) << "before: from the old frame";
    }
}

TEST(FrameRestart, ignitionBeforeTheRingRefillsFallsBackAsBefore)
{
    // a motor lit 10 ms after the re-snap: no start in the thrust, the next
    // slow fix (none in boost) as before
    Pad pad;
    for (int i = 0; i < 4000; ++i) pad.pass(0.0, 0.1f);
    pad.reSnap();
    for (int i = 0; i < 8; ++i) pad.pass(0.0, 0.1f);
    for (int i = 0; i < 400; ++i) pad.pass(49.0, 20.0f);
    EXPECT_FALSE(pad.filter) << "never started from a thrust-loaded attitude";
}

TEST(FrameRestart, aCalmPadStartsTheSameWayEitherRule)
{
    // no launch: the rule starts at ~20 ms, the next slow fix at ~50 ms;
    // either way the filter runs
    for (bool fixed : {false, true})
    {
        Pad pad;
        pad.fixed = fixed;
        for (int i = 0; i < 4000; ++i) pad.pass(0.0, 0.1f);
        pad.reSnap();
        for (int i = 0; i < 200; ++i) pad.pass(0.0, 0.1f);
        EXPECT_TRUE(pad.filter);
    }
}

}  // namespace
