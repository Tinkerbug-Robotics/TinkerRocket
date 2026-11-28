// #1781: a sim that ends without LANDED retires the OC's flight token.
//
// A sim's launch writes the token INFLIGHT, as a real launch does. A sim
// stopped from the app, or given up by the 90 s landing hold, drops the FC
// straight to READY, and nothing retired the token. On a bench with no fix the
// FC stayed in READY, so a pack pulled then made the next connect power the FC
// on by itself.
//
// The load-bearing rows:
//   - a sim that ends in READY owes the clear, and the next connect stays off;
//   - a real flight, a sim flown out to LANDED, and a pack cut during a sim
//     (the #1215 bench check) keep what they had;
//   - an FC reset during a sim waits for READY, and a restored bench sim keeps
//     its token;
//   - the clear waits for the launch-edge INFLIGHT write on the flush task, so
//     a sim stopped before that write ran does not end on it;
//   - the next PRELAUNCH drops a clear still owed, and a failed clear is tried
//     once.

#include <gtest/gtest.h>

#include <vector>

#include "flight_token_policy.h"
#include "sim_token_retire_policy.h"

using FlightTokenPolicy::kTokArmed;
using FlightTokenPolicy::kTokInflight;
using FlightTokenPolicy::kTokNone;
using FlightTokenPolicy::shouldAutoRestore;
using SimTokenRetire::Outcome;
using SimTokenRetire::service;
using SimTokenRetire::State;
using SimTokenRetire::step;

namespace {

const auto kSettled = [] { return true; };

// ---- the rule -----------------------------------------------------------------

TEST(SimTokenRetire, aSimThatEndsInReadyOwesTheClear)
{
    State s;
    EXPECT_FALSE(step(s, PRELAUNCH, false));
    EXPECT_FALSE(step(s, INFLIGHT, true));
    EXPECT_FALSE(step(s, INFLIGHT, true));
    EXPECT_TRUE(step(s, READY, false)) << "a Stop or the give-up";
    EXPECT_TRUE(s.owed);
    EXPECT_FALSE(step(s, READY, false)) << "owed once, not on every READY pass";
}

TEST(SimTokenRetire, aRealFlightIsNeverCleared)
{
    State s;
    step(s, PRELAUNCH, false);
    for (int i = 0; i < 50; ++i) step(s, INFLIGHT, false);
    step(s, INITIALIZATION, false);   // an FC reset in flight
    EXPECT_FALSE(step(s, READY, false)) << "a restore the FC declined";
    EXPECT_FALSE(s.owed);
}

TEST(SimTokenRetire, aSimFlownOutIsLeftToTheLandedClear)
{
    State s;
    step(s, PRELAUNCH, false);
    step(s, INFLIGHT, true);
    step(s, LANDED, false);
    EXPECT_FALSE(step(s, READY, false)) << "the Stop of a flown-out sim's held LANDED";
    EXPECT_FALSE(s.owed);
}

TEST(SimTokenRetire, oneSimFrameInThePhaseMakesItASim)
{
    // An OC that joins a sim's flight in progress reads it as real for its first
    // nine frames (#1774), and a pass can pair INFLIGHT with the next frame's
    // false verdict. Either way the phase stays a sim once it read as one.
    State s;
    step(s, INFLIGHT, false);
    step(s, INFLIGHT, true);
    step(s, INFLIGHT, false);
    EXPECT_TRUE(step(s, READY, false));
}

TEST(SimTokenRetire, anFcResetDuringASimWaitsForReady)
{
    State s;
    step(s, PRELAUNCH, false);
    step(s, INFLIGHT, true);
    for (int i = 0; i < 20; ++i) EXPECT_FALSE(step(s, INITIALIZATION, false));
    EXPECT_FALSE(step(s, MAG_CALIBRATION, false));
    EXPECT_TRUE(step(s, READY, false)) << "the FC refused the sim's frame";
}

TEST(SimTokenRetire, aRestoredBenchSimKeepsItsToken)
{
    // TR_BENCH_RESTORE_SIM: the FC restores the sim in setup and flies it out,
    // with or without INITIALIZATION frames first.
    for (int boot_frames : {0, 5})
    {
        State s;
        step(s, PRELAUNCH, false);
        step(s, INFLIGHT, true);
        for (int i = 0; i < boot_frames; ++i) step(s, INITIALIZATION, false);
        step(s, INFLIGHT, true);
        EXPECT_FALSE(s.owed) << "back in flight with no PRELAUNCH to write the token again";
        step(s, LANDED, false);
        EXPECT_FALSE(step(s, READY, false)) << boot_frames;
    }
}

TEST(SimTokenRetire, thePrelaunchAndLandedEndWhatIsRemembered)
{
    for (RocketState ender : {PRELAUNCH, LANDED})
    {
        State s;
        step(s, INFLIGHT, true);
        step(s, ender, false);
        EXPECT_FALSE(step(s, READY, false)) << (int)ender;
    }
}

TEST(SimTokenRetire, thePrelaunchDropsAClearStillOwed)
{
    State s;
    step(s, INFLIGHT, true);
    step(s, READY, false);
    ASSERT_TRUE(s.owed);
    step(s, PRELAUNCH, false);   // its ARMED write replaces the token
    EXPECT_FALSE(s.owed);
    int clears = 0;
    EXPECT_EQ(service(s, kSettled, [&] { ++clears; return true; }), Outcome::None);
    EXPECT_EQ(clears, 0);
}

TEST(SimTokenRetire, aNewFlightDropsAClearStillOwed)
{
    // A launch straight from READY (a degraded promotion) with the last sim's
    // clear still waiting: not written in this flight's boost.
    for (bool next_is_sim : {false, true})
    {
        State s;
        step(s, INFLIGHT, true);
        step(s, READY, false);
        ASSERT_TRUE(s.owed);
        step(s, INFLIGHT, next_is_sim);
        EXPECT_FALSE(s.owed);
        int clears = 0;
        EXPECT_EQ(service(s, kSettled, [&] { ++clears; return true; }), Outcome::None);
        EXPECT_EQ(clears, 0);
        EXPECT_EQ(step(s, READY, false), next_is_sim) << "a sim owes its own at its own READY";
    }
}

// ---- the service ------------------------------------------------------------

TEST(SimTokenRetire, theClearWaitsForTheLaunchEdgeWrite)
{
    State s;
    step(s, INFLIGHT, true);
    step(s, READY, false);
    int clears = 0;
    const auto clear = [&] { ++clears; return true; };
    bool settled = false;
    for (int i = 0; i < 5; ++i)
        EXPECT_EQ(service(s, [&] { return settled; }, clear), Outcome::None);
    EXPECT_EQ(clears, 0);
    EXPECT_TRUE(s.owed);
    settled = true;
    EXPECT_EQ(service(s, [&] { return settled; }, clear), Outcome::Cleared);
    EXPECT_EQ(service(s, [&] { return settled; }, clear), Outcome::None);
    EXPECT_EQ(clears, 1);
}

TEST(SimTokenRetire, nothingOwedWritesNothing)
{
    State s;
    int clears = 0;
    EXPECT_EQ(service(s, kSettled, [&] { ++clears; return true; }), Outcome::None);
    EXPECT_EQ(clears, 0);
}

TEST(SimTokenRetire, aFailedClearIsTriedOnce)
{
    State s;
    step(s, INFLIGHT, true);
    step(s, READY, false);
    int clears = 0;
    const auto clear = [&] { ++clears; return false; };
    EXPECT_EQ(service(s, kSettled, clear), Outcome::Failed);
    EXPECT_EQ(service(s, kSettled, clear), Outcome::None);
    EXPECT_EQ(clears, 1);
}

// ---- the issue's sequence, with the OC's token writes -------------------------

// The OC's token store and the writes main.cpp makes, by the FC's state on
// loop_oc and the flush task's turn: W1 ARMED at PRELAUNCH, W2 INFLIGHT staged
// at the launch edge and written by the flush task, W4 none at LANDED.
struct Bench
{
    uint8_t     token    = kTokNone;
    uint8_t     attempts = 0;
    bool        staged   = false;   // W2 staged, the flush task not yet run
    RocketState prev     = INITIALIZATION;
    State       retire;
    bool        fixed = true;

    void pass(RocketState rs, bool is_sim)
    {
        if (rs == PRELAUNCH && prev != PRELAUNCH) token = kTokArmed;
        if (rs == INFLIGHT && prev == PRELAUNCH) staged = true;
        if (rs == LANDED && prev != LANDED) { token = kTokNone; attempts = 0; }
        if (fixed)
        {
            step(retire, rs, is_sim);
            service(retire, [&] { return !staged; },
                    [&] { token = kTokNone; attempts = 0; return true; });
        }
        prev = rs;
    }
    void flush()
    {
        if (!staged) return;
        staged   = false;
        token    = kTokInflight;
        attempts = 0;
    }
    void passes(RocketState rs, bool is_sim, int n)
    {
        for (int i = 0; i < n; ++i) { pass(rs, is_sim); flush(); }
    }
    // The pack is pulled and connected again: the tier-2 boot's verdict.
    bool nextConnectPowersTheFc() const
    {
        return shouldAutoRestore(true, true, token, attempts, false, false, true);
    }
};

// A sim launched from the pad, its flag set from the Start (#1766).
void simLaunch(Bench& b)
{
    b.passes(READY, false, 3);
    b.passes(PRELAUNCH, false, 5);
    b.passes(INFLIGHT, true, 40);
    ASSERT_EQ(b.token, kTokInflight);
}

TEST(SimTokenRetireBench, aStoppedSimLeavesTheNextConnectOff)
{
    Bench b;
    simLaunch(b);
    b.passes(READY, false, 20);   // Stopped or given up; no fix, so it stays in READY
    EXPECT_EQ(b.token, kTokNone);
    EXPECT_FALSE(b.nextConnectPowersTheFc());
}

TEST(SimTokenRetireBench, beforeTheFixTheNextConnectPoweredTheFcOn)
{
    Bench b;
    b.fixed = false;
    simLaunch(b);
    b.passes(READY, false, 20);
    EXPECT_EQ(b.token, kTokInflight);
    EXPECT_TRUE(b.nextConnectPowersTheFc());
}

TEST(SimTokenRetireBench, aPackCutDuringASimStillPowersTheNextConnect)
{
    // The #1215 bench check: the token-driven boot and its cue.
    Bench b;
    simLaunch(b);
    EXPECT_TRUE(b.nextConnectPowersTheFc());
}

TEST(SimTokenRetireBench, aSimStoppedBeforeTheLaunchEdgeWriteDoesNotEndOnIt)
{
    Bench b;
    b.passes(READY, false, 3);
    b.passes(PRELAUNCH, false, 5);
    b.pass(INFLIGHT, true);         // W2 staged, the flush task has not run
    b.pass(READY, false);           // Stopped at once
    EXPECT_TRUE(b.retire.owed) << "waits for the write";
    b.flush();
    EXPECT_EQ(b.token, kTokInflight);
    b.pass(READY, false);
    EXPECT_EQ(b.token, kTokNone);
    EXPECT_FALSE(b.nextConnectPowersTheFc());
}

TEST(SimTokenRetireBench, theNextSimOrFlightGetsItsOwnToken)
{
    Bench b;
    simLaunch(b);
    b.passes(READY, false, 5);
    b.passes(PRELAUNCH, false, 5);
    EXPECT_EQ(b.token, kTokArmed);
    b.passes(INFLIGHT, false, 40);
    EXPECT_EQ(b.token, kTokInflight) << "a real flight's token is kept";
    EXPECT_TRUE(b.nextConnectPowersTheFc());
}

}  // namespace
