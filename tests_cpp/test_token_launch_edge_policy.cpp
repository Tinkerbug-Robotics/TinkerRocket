// #1714: every launch writes the flight token INFLIGHT, not only one from
// PRELAUNCH, and a restored flight still never refills its own restore budget.

#include <gtest/gtest.h>

#include "token_launch_edge_policy.h"

using FlightTokenPolicy::kTokArmed;
using FlightTokenPolicy::kTokInflight;
using FlightTokenPolicy::kTokNone;
using FlightTokenPolicy::kMaxPoweronRestores;
using FlightTokenPolicy::shouldAutoRestore;
using TokenLaunchEdge::Stamp;
using TokenLaunchEdge::onEdge;
using TokenLaunchEdge::shouldWrite;

namespace {
const RocketState kAll[] = {INITIALIZATION, READY, PRELAUNCH, INFLIGHT, LANDED, MAG_CALIBRATION};
}  // namespace

TEST(TokenLaunchEdge, ThePadLaunchIsWrittenAsBefore)
{
    EXPECT_EQ(onEdge(PRELAUNCH, INFLIGHT, false), Stamp::Always);
}

TEST(TokenLaunchEdge, TheDegradedLaunchesAreWritten)
{
    // #382: a launch from READY (fewer than 4 satellites, or the OC not ready)
    EXPECT_EQ(onEdge(READY, INFLIGHT, false), Stamp::Always);
    // the launch failsafe out of a mag-cal session
    EXPECT_EQ(onEdge(MAG_CALIBRATION, INFLIGHT, false), Stamp::Always);
    // a barometer dead at power-up: the FC never left INITIALIZATION
    EXPECT_EQ(onEdge(INITIALIZATION, INFLIGHT, false), Stamp::UnlessInflight);
}

TEST(TokenLaunchEdge, OnlyAnEdgeIntoInflightWrites)
{
    for (RocketState prev : kAll)
        for (RocketState state : kAll)
        {
            if (state == INFLIGHT && prev != INFLIGHT && prev != LANDED) continue;
            for (bool powered : {false, true})
                EXPECT_EQ(onEdge(prev, state, powered), Stamp::None)
                    << "prev " << (int)prev << " state " << (int)state;
        }
}

TEST(TokenLaunchEdge, ALaunchAlwaysWritesWhateverTheTokenSays)
{
    // a stale INFLIGHT token from an older flight with its budget spent gets
    // replaced: this flight is new and earns its own budget
    for (bool valid : {false, true})
        for (uint8_t st : {kTokNone, kTokArmed, kTokInflight})
            EXPECT_TRUE(shouldWrite(Stamp::Always, valid, st));
}

TEST(TokenLaunchEdge, TheInitializationEdgeLeavesAnInflightTokenAlone)
{
    // a restore: tier 2 raised the rail on this token, or tier 1 restored a
    // flight that was stamped at its launch
    EXPECT_FALSE(shouldWrite(Stamp::UnlessInflight, true, kTokInflight));
    // a launch with a dead barometer, or an OC reset before the launch's own
    // write landed
    EXPECT_TRUE(shouldWrite(Stamp::UnlessInflight, true, kTokArmed));
    EXPECT_TRUE(shouldWrite(Stamp::UnlessInflight, true, kTokNone));
    // unreadable: tier 2 would not restore on it either
    EXPECT_TRUE(shouldWrite(Stamp::UnlessInflight, false, kTokInflight));
    EXPECT_TRUE(shouldWrite(Stamp::UnlessInflight, false, kTokNone));
}

TEST(TokenLaunchEdge, NoneNeverWrites)
{
    for (bool valid : {false, true})
        for (uint8_t st : {kTokNone, kTokArmed, kTokInflight})
            EXPECT_FALSE(shouldWrite(Stamp::None, valid, st));
}

// ---- the issue's sequence, through the tier-2 verdict --------------------------

namespace {
// The stored token, as the OC's W2 write and tier-2 restore move it.
struct Token
{
    uint8_t state    = kTokNone;
    uint8_t attempts = 0;
};

// One edge as main.cpp handles it: stage on the edge, write on the flush task.
void edge(Token& t, RocketState prev, RocketState state, bool token_powered_boot = false)
{
    const Stamp s = onEdge(prev, state, token_powered_boot);
    if (shouldWrite(s, true, t.state))
    {
        t.state    = kTokInflight;
        t.attempts = 0;
    }
}

// An OC reset that reads as a power-on: tier 1 refuses, so tier 2 decides.
bool powerOnReset(Token& t)
{
    if (!shouldAutoRestore(true, true, t.state, t.attempts, false, false, true)) return false;
    ++t.attempts;
    return true;
}
}  // namespace

TEST(TokenLaunchEdge, AReadyLaunchSurvivesAPowerOnReset)
{
    // the issue's case: no fresh 4-satellite fix on the pad, so the FC stays
    // READY and launches from there; the deployment's dip resets the OC
    Token t;
    edge(t, INITIALIZATION, READY);
    edge(t, READY, INFLIGHT);
    EXPECT_TRUE(powerOnReset(t)) << "pre-#1714 the token was NONE and the OC booted idle";
}

TEST(TokenLaunchEdge, ADeadBarometerLaunchSurvivesAPowerOnReset)
{
    Token t;
    edge(t, INITIALIZATION, INFLIGHT);
    EXPECT_TRUE(powerOnReset(t));
}

TEST(TokenLaunchEdge, ARestoredFlightNeverRefillsItsBudget)
{
    // a chattering connector: each OC reset reads as a power-on, and each boot
    // sees the FC (on its own hold, or restored) as INITIALIZATION -> INFLIGHT
    Token t;
    t.state = kTokArmed;              // W1 at PRELAUNCH
    edge(t, PRELAUNCH, INFLIGHT);
    int restores = 0;
    for (int i = 0; i < 20; ++i)
    {
        if (!powerOnReset(t)) break;
        ++restores;
        edge(t, INITIALIZATION, INFLIGHT, true);   // the restored boot's first INFLIGHT frame
    }
    EXPECT_EQ(restores, (int)kMaxPoweronRestores);
    EXPECT_EQ(t.attempts, kMaxPoweronRestores);
}

TEST(TokenLaunchEdge, ADegradedLaunchIsBoundedTheSameWay)
{
    Token t;
    edge(t, READY, INFLIGHT);
    int restores = 0;
    for (int i = 0; i < 20; ++i)
    {
        if (!powerOnReset(t)) break;
        ++restores;
        edge(t, INITIALIZATION, INFLIGHT, true);
    }
    EXPECT_EQ(restores, (int)kMaxPoweronRestores);
}

TEST(TokenLaunchEdge, TheLaunchEdgesWriteOnATokenPoweredBootToo)
{
    // a launch in this OC session, whatever powered it
    EXPECT_EQ(onEdge(PRELAUNCH, INFLIGHT, true), Stamp::Always);
    EXPECT_EQ(onEdge(READY, INFLIGHT, true), Stamp::Always);
    EXPECT_EQ(onEdge(MAG_CALIBRATION, INFLIGHT, true), Stamp::Always);
}

TEST(TokenLaunchEdge, ATokenPoweredBootNeverStampsItsRestoreEvenOnceTheGuardRetiredTheToken)
{
    // tier 2 restores; the FC takes longer than the split-brain guard's 10 s
    // floor to report INFLIGHT, so the guard writes the token NONE; then the
    // FC comes back INFLIGHT. Stamping then would hand every power-on reset a
    // fresh budget.
    Token t;
    t.state = kTokArmed;
    edge(t, PRELAUNCH, INFLIGHT);
    int restores = 0;
    for (int i = 0; i < 20; ++i)
    {
        if (!powerOnReset(t)) break;
        ++restores;
        t.state = kTokNone;                        // the guard retired it
        edge(t, INITIALIZATION, INFLIGHT, true);   // the FC comes back late
    }
    EXPECT_EQ(restores, 1) << "the retired token restores nothing further";
    EXPECT_EQ(t.state, kTokNone);
}

TEST(TokenLaunchEdge, ATierOneRestoreBeforeTheLaunchWriteLandedStampsIt)
{
    // an OC fault reset inside the launch's tens of milliseconds: tier 1
    // restores the rail (not a token-powered boot) and the token is still ARMED
    Token t;
    t.state = kTokArmed;
    edge(t, INITIALIZATION, INFLIGHT, false);
    EXPECT_EQ(t.state, kTokInflight);
    EXPECT_TRUE(powerOnReset(t));
}
