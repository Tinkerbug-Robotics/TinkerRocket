// #1730: the FC starts no Out Computer poll while a launch detector is
// counting, and polls again after a hold of OcPollHold::kMaxHoldMs with no
// launch (flight_computer/main/oc_poll_hold.h). The last test runs the real
// TR_KinematicChecks over the as-flown 2026-05-17 boost.
#include <gtest/gtest.h>
#include <cstdint>
#include "oc_poll_hold.h"
#include "TR_KinematicChecks.h"
#include "fixtures/boost_20260517_rp54.h"

using OcPollHold::Action;

TEST(OcPollHold, NoDetectorCountingPolls) {
    OcPollHold::State s;
    for (uint32_t t = 0; t < 5000; t += 7) EXPECT_EQ(OcPollHold::step(s, false, t), Action::Poll);
}

TEST(OcPollHold, ACountingDetectorHoldsThePoll) {
    OcPollHold::State s;
    EXPECT_EQ(OcPollHold::step(s, true, 100), Action::Hold);
    EXPECT_EQ(OcPollHold::step(s, true, 160), Action::Hold);
    EXPECT_EQ(OcPollHold::step(s, false, 161), Action::Poll);
}

TEST(OcPollHold, AHoldEndsAtTheCapWithNoLaunch) {
    OcPollHold::State s;
    const uint32_t t0 = 5000;
    EXPECT_EQ(OcPollHold::step(s, true, t0), Action::Hold);
    EXPECT_EQ(OcPollHold::step(s, true, t0 + OcPollHold::kMaxHoldMs - 1), Action::Hold);
    EXPECT_EQ(OcPollHold::step(s, true, t0 + OcPollHold::kMaxHoldMs), Action::PollPastCap);
    // a counter that sticks never holds the poll again
    EXPECT_EQ(OcPollHold::step(s, true, t0 + 60000), Action::PollPastCap);
}

TEST(OcPollHold, TheCapIsReportedOncePerHold) {
    OcPollHold::State s;
    (void)OcPollHold::step(s, true, 0);
    (void)OcPollHold::step(s, true, OcPollHold::kMaxHoldMs);
    EXPECT_TRUE(OcPollHold::reportCap(s));
    EXPECT_FALSE(OcPollHold::reportCap(s));
    // the count ends; a later run that reaches the cap is reported again
    (void)OcPollHold::step(s, false, 2000);
    EXPECT_EQ(OcPollHold::step(s, true, 3000), Action::Hold);
    EXPECT_EQ(OcPollHold::step(s, true, 3000 + OcPollHold::kMaxHoldMs), Action::PollPastCap);
    EXPECT_TRUE(OcPollHold::reportCap(s));
}

TEST(OcPollHold, ANewCountStartsItsOwnHold) {
    OcPollHold::State s;
    (void)OcPollHold::step(s, true, 0);
    (void)OcPollHold::step(s, true, 900);
    (void)OcPollHold::step(s, false, 901);
    // 900 ms of an earlier bump does not shorten the next hold
    EXPECT_EQ(OcPollHold::step(s, true, 950), Action::Hold);
    EXPECT_EQ(OcPollHold::step(s, true, 950 + OcPollHold::kMaxHoldMs - 1), Action::Hold);
}

TEST(OcPollHold, TheHoldSpansTheMillisWrap) {
    OcPollHold::State s;
    const uint32_t t0 = UINT32_MAX - 200u;
    EXPECT_EQ(OcPollHold::step(s, true, t0), Action::Hold);
    EXPECT_EQ(OcPollHold::step(s, true, t0 + 500u), Action::Hold);   // wrapped
    EXPECT_EQ(OcPollHold::step(s, true, t0 + OcPollHold::kMaxHoldMs), Action::PollPastCap);
}

// The as-flown boost through the real detector, one kinematicChecks() a
// sample as the flight loop runs it: from the pass after ignition to the
// latch, every pass holds the poll (so none can start there, whenever the
// 250 ms cadence falls), and the hold ends at the latch.
TEST(OcPollHold, RealBoost_HeldFromIgnitionToTheLatch) {
    setMockMillis(0);
    TR_KinematicChecks kc;
    kc.reset();
    OcPollHold::State s;
    int latched_at = -1, held_passes = 0;
    for (int i = 0; i < kBoost20260517Rp54_n && latched_at < 0; i++) {
        const uint32_t t = kBoost20260517Rp54_t_ms[i];
        setMockMillis(t);
        // the loop's order: the poll first, on the last pass's counters
        const Action a = OcPollHold::step(s, kc.launchCounting(), t);
        if (i > kBoost20260517Rp54_boost0) {
            EXPECT_EQ(a, Action::Hold) << "sample " << i;
            held_passes++;
        }
        float pos[3] = {0, 0, 0}, vel[3] = {0, 0, 0};
        kc.kinematicChecks(kBoost20260517Rp54_palt[i], kBoost20260517Rp54_accel[i], pos, vel, 0.0f,
                           kBoost20260517Rp54_baro_new[i] != 0);
        if (kc.launch_flag) latched_at = i;
    }
    ASSERT_GE(latched_at, 0);
    EXPECT_GT(held_passes, 0);
    EXPECT_EQ(OcPollHold::step(s, kc.launchCounting(), kBoost20260517Rp54_t_ms[latched_at] + 1), Action::Poll);
}
