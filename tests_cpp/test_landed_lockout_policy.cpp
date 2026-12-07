// #317 / #1235 item 5 — the OC's post-LANDED flight-log lockout.
//
// Two things are pinned here.  The lockout has to HOLD through an FC-only
// reset after a real landing: the FC's post_flight_lockout is plain RAM, so a
// reset walks it INITIALIZATION -> READY -> PRELAUNCH with the OC still up,
// and the old rule ("any departure from LANDED is a sim re-arm") cleared on
// exactly that.  And it has to CLEAR on the two departures that genuinely are
// the FC's sim reset — a frame carrying NSF_SIM_ACTIVE, and the end of a
// LANDED phase that was itself a sim flight — or a real flight after a bench
// sim goes unlogged until an OC reboot, which the old rule never did.
//
// The frame shapes below follow the FC (flight_computer main.cpp): a flown-out
// sim holds LANDED with the flag up through the sim's landed hold, the sim
// then gives up and the FC keeps holding LANDED with the flag DOWN
// (resetFlightStateForSim is deliberately not called on natural completion),
// and the operator's sim Stop resets it to READY with the flag still down.
//
// #1774: the flag counts only on SimFlagRun::kFrames frames in a row, so a
// flagged stretch below is {state, true, kRun}: a run of that many frames. The
// FC sets the flag from a sim's Start on the pad, seconds of frames, so every
// stretch a sim makes is at least that long. One flagged frame is a link
// error the CRC missed, and changes nothing.

#include <gtest/gtest.h>
#include <vector>

#include "landed_lockout_policy.h"

using LandedLockout::State;
using LandedLockout::step;

namespace {

struct Frame { RocketState state; bool sim; int n = 1; };   // n frames of it

constexpr int kRun = SimFlagRun::kFrames;

// Feed a frame sequence; returns the lockout after the last one.
bool feed(State& s, std::initializer_list<Frame> frames)
{
    bool locked = s.locked;
    for (const Frame& f : frames)
        for (int i = 0; i < f.n; ++i) locked = step(s, f.state, f.sim);
    return locked;
}

// A real flight up to and including touchdown.
constexpr std::initializer_list<Frame> kRealFlightToLanded = {
    {INITIALIZATION, false}, {READY, false}, {PRELAUNCH, false},
    {INFLIGHT, false}, {LANDED, false, kRun}, {LANDED, false, kRun},
};

}  // namespace

// ── latching ────────────────────────────────────────────────────────────────

TEST(LandedLockoutPolicy, NothingLocksBeforeALanding)
{
    State s;
    EXPECT_FALSE(feed(s, {{INITIALIZATION, false}, {READY, false},
                          {PRELAUNCH, false}, {INFLIGHT, false}}));
    // A sim that starts and is stopped on the pad never touches it either.
    EXPECT_FALSE(feed(s, {{READY, true, kRun}, {PRELAUNCH, true, kRun}, {READY, false}}));
}

TEST(LandedLockoutPolicy, ARealLandingLatches)
{
    State s;
    EXPECT_TRUE(feed(s, kRealFlightToLanded));
    EXPECT_FALSE(s.landed_was_sim);
    EXPECT_TRUE(feed(s, {{LANDED, false, kRun}, {LANDED, false, kRun}}));
}

TEST(LandedLockoutPolicy, AnOcThatBootsIntoALandedRocketLatchesToo)
{
    // The OC rebooted (or first heard the FC) with the vehicle already down:
    // its first frame is LANDED.  Same latch, same hold.
    State s;
    EXPECT_TRUE(feed(s, {{LANDED, false, kRun}}));
    EXPECT_TRUE(feed(s, {{INITIALIZATION, false}, {READY, false}, {PRELAUNCH, false}}));
}

// ── item 5: the hold ────────────────────────────────────────────────────────

TEST(LandedLockoutPolicy, AnFcResetAfterARealLandingDoesNotClearIt)
{
    // THE regression.  The FC reboots with the OC up; its RAM lockout is
    // gone and it walks back to PRELAUNCH.  The old rule cleared on the
    // LANDED -> INITIALIZATION edge and the PRELAUNCH hook opened a session.
    State s;
    feed(s, kRealFlightToLanded);
    EXPECT_TRUE(feed(s, {{INITIALIZATION, false}}));
    EXPECT_TRUE(feed(s, {{READY, false}}));
    EXPECT_TRUE(feed(s, {{PRELAUNCH, false}}));
    // ...and a re-tripped launch detect after that is still refused.
    EXPECT_TRUE(feed(s, {{INFLIGHT, false}}));
}

TEST(LandedLockoutPolicy, AnFcThatResetsStraightToReadyIsHeldToo)
{
    // The OC may miss the boot-time INITIALIZATION frames (no I2S traffic
    // while the FC is in setup); the first frame it sees is READY.
    State s;
    feed(s, kRealFlightToLanded);
    EXPECT_TRUE(feed(s, {{READY, false}, {PRELAUNCH, false}}));
}

TEST(LandedLockoutPolicy, ASimStopThatReachesARealLandingChangesNothing)
{
    // #1113: the FC ignores it and stays LANDED.  Nothing to clear on.
    State s;
    feed(s, kRealFlightToLanded);
    EXPECT_TRUE(feed(s, {{LANDED, false, kRun}, {LANDED, false, kRun}}));
}

// ── item 5: the two demonstrable sim re-arms ────────────────────────────────

TEST(LandedLockoutPolicy, ASimStartAfterARealLandingClearsIt)
{
    // (a) The FC accepted a sim START post-landing: resetFlightStateForSim
    // ran and the next frames carry NSF_SIM_ACTIVE.  A deliberate operator
    // action, and the sim flight should log.
    State s;
    feed(s, kRealFlightToLanded);
    EXPECT_FALSE(feed(s, {{READY, true, kRun}}));
    EXPECT_FALSE(feed(s, {{PRELAUNCH, true, kRun}, {INFLIGHT, true, kRun}}));
}

TEST(LandedLockoutPolicy, AFlownOutSimThenStopClearsIt)
{
    // (b) A sim flight lands and is later stopped.  The departure frame has
    // the flag DOWN — the sim gave up during the LANDED hold — so only the
    // memory that this LANDED phase was a sim can clear it.  Without that a
    // real flight after a bench sim is unlogged until an OC reboot.
    State s;
    EXPECT_TRUE(feed(s, {{READY, true, kRun}, {PRELAUNCH, true, kRun}, {INFLIGHT, true, kRun},
                         {LANDED, true, kRun}, {LANDED, true, kRun},      // the sim's landed hold
                         {LANDED, false, kRun}, {LANDED, false, kRun}})); // the sim gave up; FC holds
    EXPECT_TRUE(s.landed_was_sim);
    EXPECT_FALSE(feed(s, {{READY, false}}));                  // sim Stop: FC resets
    // ...and the real flight that follows is logged.
    EXPECT_FALSE(feed(s, {{PRELAUNCH, false}, {INFLIGHT, false}}));
}

TEST(LandedLockoutPolicy, AFlownOutSimThenANewSimStartClearsIt)
{
    State s;
    feed(s, {{READY, true, kRun}, {INFLIGHT, true, kRun}, {LANDED, true, kRun}, {LANDED, false, kRun}});
    EXPECT_FALSE(feed(s, {{READY, true, kRun}}));
}

TEST(LandedLockoutPolicy, AnFcResetAfterASimLandingClearsIt)
{
    // The bench, not the field: the vehicle that landed was simulated, so a
    // fresh session on the next PRELAUNCH is an ordinary pad session.  This is
    // what the old rule did too.
    State s;
    feed(s, {{READY, true, kRun}, {INFLIGHT, true, kRun}, {LANDED, true, kRun}, {LANDED, false, kRun}});
    EXPECT_FALSE(feed(s, {{INITIALIZATION, false}}));
}

// #1766: the FC now reports the flag through the whole of a flown-out sim's
// held LANDED (sim_flight::reportsSim) and drops it at the Stop's reset.
// The stream the OC sees then: every LANDED frame flagged, the READY after
// the Stop not.  Leaving that LANDED clears the lockout, and the real flight
// that follows is logged and its own landing held.
TEST(LandedLockoutPolicy, AFlownOutSimWhoseHeldLandedCarriesTheFlagThenStopClearsIt)
{
    State s;
    std::vector<Frame> held;
    for (int i = 0; i < 500; i++) held.push_back({LANDED, true});   // one frame each
    EXPECT_FALSE(feed(s, {{READY, true, kRun}, {PRELAUNCH, true, kRun}, {INFLIGHT, true, kRun}}));
    // #1729: LANDED latches on its run's last frame
    for (size_t i = 0; i < held.size(); ++i)
        EXPECT_EQ(LandedLockout::step(s, held[i].state, held[i].sim), (int)i + 1 >= kRun) << i;
    EXPECT_TRUE(s.landed_was_sim);
    EXPECT_FALSE(feed(s, {{READY, false}}));                          // the Stop: FC resets
    EXPECT_FALSE(feed(s, {{PRELAUNCH, false}, {INFLIGHT, false}}));   // the real flight logs
    EXPECT_TRUE(feed(s, {{LANDED, false, kRun}}));                          // and its landing holds
    EXPECT_TRUE(feed(s, {{INITIALIZATION, false}, {READY, false}}));  // through an FC reset
}

// #1766: what the flag in the held LANDED newly fixes on the OC. An OC that
// rebooted during a flown-out sim's held LANDED never saw its INFLIGHT frames:
// it sees only the flagged LANDED frames, then the Stop's READY. That now
// clears the lockout, so the real flight after it is logged; with the flag
// down in the hold (before), it held, and that flight went unlogged.
TEST(LandedLockoutPolicy, AnOcRebootedDuringASimsHeldLandedIsClearedByItsStop)
{
    State s;   // fresh: the OC's boot
    for (int i = 0; i < 200; i++) EXPECT_EQ(step(s, LANDED, true), i + 1 >= kRun) << i;   // #1729
    EXPECT_FALSE(feed(s, {{READY, false}}));                          // the Stop: FC resets
    EXPECT_FALSE(feed(s, {{PRELAUNCH, false}, {INFLIGHT, false}}));   // the real flight logs
    // the same boot with the old stream (flag down in the hold) held it
    State old;
    for (int i = 0; i < 200; i++) step(old, LANDED, false);
    EXPECT_TRUE(feed(old, {{READY, false}}));
}

TEST(LandedLockoutPolicy, AFlownOutSimWithNoFlaggedLandedFrameThenStopClearsIt)
{
    // V10 pre-flight review (2026-11-18): since #971 the sim ends on the pass
    // after the FC's LANDED, so at most one LANDED frame carries the flag, and
    // the 500 Hz NonSensorData frame misses it about half the time.  The
    // flight's own INFLIGHT frames, flagged throughout, decide it then.
    State s;
    EXPECT_TRUE(feed(s, {{READY, true, kRun}, {PRELAUNCH, true, kRun}, {INFLIGHT, true, kRun},
                         {INFLIGHT, true, kRun}, {LANDED, false, kRun}, {LANDED, false, kRun}}));
    EXPECT_TRUE(s.landed_was_sim);
    EXPECT_FALSE(feed(s, {{READY, false}}));                  // sim Stop: FC resets
    EXPECT_FALSE(feed(s, {{PRELAUNCH, false}, {INFLIGHT, false}}));   // the real flight logs
}

TEST(LandedLockoutPolicy, ARealFlightAfterASimIsJudgedByItsOwnFrames)
{
    // The sim's flight memory ends with it: a later real landing, even one
    // whose INFLIGHT frames the OC never saw (a paused ingest), holds.
    State s;
    feed(s, {{READY, true, kRun}, {INFLIGHT, true, kRun}, {LANDED, false, kRun}});
    EXPECT_FALSE(feed(s, {{READY, false}}));                  // sim Stop
    EXPECT_TRUE(feed(s, {{PRELAUNCH, false}, {LANDED, false, kRun}}));
    EXPECT_FALSE(s.landed_was_sim);
    EXPECT_TRUE(feed(s, {{INITIALIZATION, false}, {READY, false}, {PRELAUNCH, false}}));
}

// ── phase bookkeeping ───────────────────────────────────────────────────────

TEST(LandedLockoutPolicy, ARealLandingAfterASimIsHeldLikeAnyRealLanding)
{
    // The sim memory belongs to ITS LANDED phase.  A later real flight's
    // LANDED starts a fresh phase, and an FC reset after it must hold.
    State s;
    feed(s, {{READY, true, kRun}, {INFLIGHT, true, kRun}, {LANDED, true, kRun}, {LANDED, false, kRun}});
    EXPECT_FALSE(feed(s, {{READY, false}}));                  // sim Stop
    EXPECT_TRUE(feed(s, {{PRELAUNCH, false}, {INFLIGHT, false}, {LANDED, false, kRun}}));
    EXPECT_FALSE(s.landed_was_sim);
    EXPECT_TRUE(feed(s, {{INITIALIZATION, false}, {READY, false}, {PRELAUNCH, false}}));
}

TEST(LandedLockoutPolicy, ItRelatchesOnTheNextLanding)
{
    State s;
    feed(s, kRealFlightToLanded);
    EXPECT_FALSE(feed(s, {{READY, true, kRun}}));                   // sim re-arm
    EXPECT_TRUE(feed(s, {{INFLIGHT, true, kRun}, {LANDED, true, kRun}}));
}

TEST(LandedLockoutPolicy, StepReturnsTheStoredVerdict)
{
    State s;
    for (int i = 0; i < kRun; ++i) EXPECT_EQ(step(s, LANDED, false), s.locked);   // #1729: a run
    EXPECT_TRUE(s.locked);
    for (int i = 0; i < kRun; ++i) EXPECT_EQ(step(s, READY, true), s.locked);
    EXPECT_FALSE(s.locked);
}

// ── #1774: one flagged frame is a link error ────────────────────────────────

TEST(LandedLockoutPolicy, OneFlaggedFrameInARealFlightDoesNotMakeItsLandingASims)
{
    // The CRC misses flags bit 7 with payload byte 6 bit 6. That frame in the
    // flight would make the landing a sim's, and the FC reset after it would
    // clear the lockout: the PRELAUNCH pre-create would open a junk session and
    // could evict the oldest stored flight.
    State s;
    feed(s, {{INITIALIZATION, false}, {READY, false}, {PRELAUNCH, false, 2500},
             {INFLIGHT, false, 3000}, {INFLIGHT, true}, {INFLIGHT, false, 30000}});
    EXPECT_FALSE(s.flight_was_sim);
    EXPECT_TRUE(feed(s, {{LANDED, false, 500}}));
    EXPECT_FALSE(s.landed_was_sim);
    EXPECT_TRUE(feed(s, {{INITIALIZATION, false}, {READY, false}, {PRELAUNCH, false}}));
}

TEST(LandedLockoutPolicy, OneFlaggedFrameInARealLandingOrAfterItsResetDoesNotClearIt)
{
    State s;
    feed(s, kRealFlightToLanded);
    EXPECT_TRUE(feed(s, {{LANDED, false, 100}, {LANDED, true}, {LANDED, false, 100}}));
    EXPECT_FALSE(s.landed_was_sim);
    // the FC resets: one flagged frame off LANDED is not a sim's start (a)
    EXPECT_TRUE(feed(s, {{INITIALIZATION, false}, {READY, false, 50}, {READY, true},
                         {READY, false, 50}, {PRELAUNCH, true}, {PRELAUNCH, false}}));
    // nine in a row are not either; ten are
    EXPECT_TRUE(feed(s, {{PRELAUNCH, true, kRun - 1}, {PRELAUNCH, false}}));
    EXPECT_FALSE(feed(s, {{READY, true, kRun}}));
}

// ── #1729: LANDED counts only after a run of frames ─────────────────────────

TEST(LandedLockoutPolicy, OneCorruptLandedFrameOnThePadDoesNotLock)
{
    // A pad frame whose state byte a link error the CRC missed turned into
    // LANDED, with no sim flag. Acted on, it latched the lockout, and only a
    // sim clears that: the launch's auto-start would then be refused.
    State s;
    feed(s, {{INITIALIZATION, false}, {READY, false}, {PRELAUNCH, false, 50}});
    EXPECT_FALSE(feed(s, {{LANDED, false}})) << "one frame";
    EXPECT_FALSE(feed(s, {{PRELAUNCH, false, 50}, {INFLIGHT, false, 50}}));
    // Even kRun - 1 of them in a row is not a landing.
    EXPECT_FALSE(feed(s, {{LANDED, false, kRun - 1}, {INFLIGHT, false}}));
}

TEST(LandedLockoutPolicy, ARealLandingLocksOnItsRunsLastFrame)
{
    State s;
    feed(s, {{READY, false}, {PRELAUNCH, false}, {INFLIGHT, false, 100}});
    for (int i = 1; i < kRun; ++i) EXPECT_FALSE(step(s, LANDED, false)) << i;
    EXPECT_TRUE(step(s, LANDED, false));
    // And an FC reset after it still holds the lockout.
    EXPECT_TRUE(feed(s, {{INITIALIZATION, false}, {READY, false}, {PRELAUNCH, false}}));
}

TEST(LandedLockoutPolicy, ACorruptLandedFrameInFlightDoesNotMakeTheLandingLookLikeASim)
{
    // A sim flight, then a real one: the real one's LANDED must not inherit
    // the sim's memory through a stray LANDED frame between them.
    State s;
    feed(s, {{READY, true, kRun}, {INFLIGHT, true, kRun}, {LANDED, true, kRun}, {READY, false, 5}});
    ASSERT_FALSE(s.locked) << "the sim's Stop cleared it";
    feed(s, {{PRELAUNCH, false, 10}, {INFLIGHT, false, 100}, {LANDED, false}, {INFLIGHT, false, 10}});
    EXPECT_FALSE(s.locked);
    EXPECT_TRUE(feed(s, {{LANDED, false, kRun}}));
    EXPECT_TRUE(feed(s, {{INITIALIZATION, false}, {READY, false}})) << "a real landing holds";
}
