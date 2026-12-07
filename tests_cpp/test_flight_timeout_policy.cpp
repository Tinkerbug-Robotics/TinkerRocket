// #1753 — the INFLIGHT safety timeout and a main due after T+600 s.
//
// #1706 let the 600 s timeout run to the 1800 s ceiling while a deployment
// channel was owed after apogee, but "owed" counted only Idle channels. On the
// pass a late main triggered, servicePyroChannels() had already moved it to
// ArmSettle, so the timeout at the end of that pass saw nothing owed, safed the
// main and declared LANDED. The main never fired.
//
// The first block tests the policy's table. The second walks the flight loop's
// pass order (servicePyroChannels, then the timeout, on the same now_ms) with
// main.cpp's channel transitions and constants, which is where the defect was.

#include <gtest/gtest.h>

#include <cstdint>

#include "flight_timeout_policy.h"

using FlightTimeoutPolicy::Channel;
using FlightTimeoutPolicy::expired;
using FlightTimeoutPolicy::In;
using FlightTimeoutPolicy::kAfterFireMs;
using FlightTimeoutPolicy::kBaseMs;
using FlightTimeoutPolicy::kCeilingMs;
using FlightTimeoutPolicy::limitMs;
using FlightTimeoutPolicy::owed;

namespace {
constexpr uint32_t kSec = 1000U;
}

// ---- the policy's table ------------------------------------------------------

TEST(FlightTimeoutOwed, AChannelIsOwedUntilItsPulseIsDone) {
    EXPECT_TRUE(owed(/*enabled=*/true, Channel::Idle));
    EXPECT_TRUE(owed(true, Channel::Pulsing));   // #1753: ArmSettle and Firing are still owed
    EXPECT_FALSE(owed(true, Channel::Done));
}

TEST(FlightTimeoutOwed, ADisabledChannelIsOwedOnlyMidPulse) {
    EXPECT_FALSE(owed(/*enabled=*/false, Channel::Idle));
    EXPECT_TRUE(owed(false, Channel::Pulsing));  // never cut a pulse that has begun
    EXPECT_FALSE(owed(false, Channel::Done));
}

TEST(FlightTimeoutLimit, TheBoundsAreTheOnesTheOcAndTheRestoreGateMatch) {
    EXPECT_EQ(kBaseMs, 600U * kSec);
    EXPECT_EQ(kCeilingMs, 1800U * kSec);   // = RecoveryArmGate max_flight_ms, OC kMaxFlightTimeMs
    EXPECT_EQ(kAfterFireMs, 300U * kSec);
}

TEST(FlightTimeoutLimit, BeforeApogeeTheBaseHolds) {
    // Nothing can fire before apogee, so nothing extends the bound.
    EXPECT_EQ(limitMs({false, true, false, 0}), kBaseMs);
    EXPECT_EQ(limitMs({false, false, false, 0}), kBaseMs);
}

TEST(FlightTimeoutLimit, AnOwedChannelAfterApogeeTakesTheCeiling) {
    EXPECT_EQ(limitMs({true, /*owed=*/true, false, 0}), kCeilingMs);
    // Even with an earlier channel already fired.
    EXPECT_EQ(limitMs({true, true, true, 100U * kSec}), kCeilingMs);
}

TEST(FlightTimeoutLimit, NothingOwedAndNothingFiredIsTheBase) {
    EXPECT_EQ(limitMs({true, false, false, 0}), kBaseMs);
}

TEST(FlightTimeoutLimit, AnEarlyLastFireLeavesTheBaseUnchanged) {
    // The normal flight: drogue at apogee, main well before T+300 s. The bound is
    // the 600 s it always was.
    EXPECT_EQ(limitMs({true, false, true, 20U * kSec}), kBaseMs);
    EXPECT_EQ(limitMs({true, false, true, 300U * kSec}), kBaseMs);
}

TEST(FlightTimeoutLimit, ALateLastFireHoldsTheFlightOpenAfterIt) {
    EXPECT_EQ(limitMs({true, false, true, 590U * kSec}), 890U * kSec);
    EXPECT_EQ(limitMs({true, false, true, 650U * kSec}), 950U * kSec);
}

TEST(FlightTimeoutLimit, TheHoldNeverPassesTheCeiling) {
    EXPECT_EQ(limitMs({true, false, true, 1600U * kSec}), kCeilingMs);
    EXPECT_EQ(limitMs({true, false, true, 0xFFFFFFFFU}), kCeilingMs);   // no wrap
}

TEST(FlightTimeoutExpired, StrictlyPastTheLimit) {
    const In in{true, false, false, 0};
    EXPECT_FALSE(expired(kBaseMs, in));
    EXPECT_TRUE(expired(kBaseMs + 1, in));
}

// ---- the flight loop's pass order ---------------------------------------------
//
// main.cpp, case INFLIGHT: servicePyroChannels(now_ms) runs first, then (with
// nothing else between them on a normal pass) the timeout on the same now_ms.
// A channel goes Idle -> ArmSettle on its trigger, ArmSettle -> Firing once
// PYRO_ARM_SETTLE_MS has passed, Firing -> Done after PYRO_FIRE_DURATION_MS. A
// pulse ending sets the last-fire time. The timeout, once expired, safes every
// channel that is not Done back to Idle and the flight is LANDED for good.

namespace {

constexpr uint32_t kArmSettleMs = 10;    // config.h PYRO_ARM_SETTLE_MS
constexpr uint32_t kFireMs      = 200;   // config.h PYRO_FIRE_DURATION_MS

enum class St { Idle, ArmSettle, Firing, Done };

struct Ch {
    bool     enabled  = false;
    uint32_t due_ms   = 0;     // when its trigger is met, ms after launch (0: never)
    St       st       = St::Idle;
    uint32_t phase_ms = 0;
    bool     fired    = false; // FIRE went high at some point
};

struct Flight {
    Ch       ch[4];
    uint32_t apogee_ms        = 0;   // ms after launch
    bool     fired_any        = false;
    uint32_t last_fire_ms     = 0;   // ms after launch
    bool     landed           = false;
    uint32_t landed_at_ms     = 0;
    uint32_t landing_detect_ms = 0;  // when landing detection would fire (0: never)

    static Channel toPolicy(St s) {
        return s == St::Idle ? Channel::Idle : s == St::Done ? Channel::Done : Channel::Pulsing;
    }

    void pass(uint32_t t) {
        if (landed) return;
        if (landing_detect_ms && t >= landing_detect_ms) {
            landed = true; landed_at_ms = t; return;
        }
        // servicePyroChannels
        for (Ch& c : ch) {
            if (c.st == St::Idle && c.enabled && t >= apogee_ms && c.due_ms && t >= c.due_ms) {
                c.st = St::ArmSettle; c.phase_ms = t;
            }
            if (c.st == St::ArmSettle && t - c.phase_ms >= kArmSettleMs) {
                c.st = St::Firing; c.phase_ms = t; c.fired = true;
            }
            if (c.st == St::Firing && t - c.phase_ms >= kFireMs) {
                c.st = St::Done; c.phase_ms = 0;
                fired_any = true; last_fire_ms = t;
            }
        }
        // the timeout, same pass
        bool any_owed = false;
        for (const Ch& c : ch) any_owed = any_owed || owed(c.enabled, toPolicy(c.st));
        const In in{t >= apogee_ms, any_owed, fired_any, last_fire_ms};
        if (expired(t, in)) {
            for (Ch& c : ch) if (c.st != St::Done) { c.st = St::Idle; c.phase_ms = 0; }
            landed = true; landed_at_ms = t;
        }
    }

    void fly(uint32_t until_ms, uint32_t step_ms = 1) {
        for (uint32_t t = 0; t <= until_ms && !landed; t += step_ms) pass(t);
    }
};

Flight dualDeploy(uint32_t apogee_s, uint32_t main_due_ms) {
    Flight f;
    f.apogee_ms = apogee_s * kSec;
    f.ch[0].enabled = true; f.ch[0].due_ms = f.apogee_ms;   // drogue at apogee
    f.ch[1].enabled = true; f.ch[1].due_ms = main_due_ms;   // main on descent
    return f;
}

} // namespace

TEST(FlightTimeoutPassOrder, AMainDueAfterT600FiresAndTheFlightStaysOpenAfterIt) {
    // The issue's case: 6 km apogee under a 10 m/s drogue, main due ~T+615 s.
    // Landing detection never fires here, so only the timeout can end the flight.
    for (uint32_t step : {1U, 2U, 5U}) {
        Flight f = dualDeploy(60, 615U * kSec);
        f.fly(1900U * kSec, step);
        EXPECT_TRUE(f.ch[1].fired) << "step " << step;
        EXPECT_EQ(f.ch[1].st, St::Done) << "step " << step;
        // Held kAfterFireMs past the main's pulse, not LANDED in the air.
        EXPECT_GT(f.landed_at_ms, f.last_fire_ms + kAfterFireMs - 1) << "step " << step;
        EXPECT_LE(f.landed_at_ms, f.last_fire_ms + kAfterFireMs + step) << "step " << step;
    }
}

TEST(FlightTimeoutPassOrder, TheIssueTableMainsAllFire) {
    // #1753's harness table: due at T+601, T+650 and T+1200 s never fired.
    for (uint32_t due_s : {601U, 650U, 1200U, 1795U}) {
        Flight f = dualDeploy(60, due_s * kSec);
        f.fly(1900U * kSec);
        EXPECT_TRUE(f.ch[1].fired) << "main due at T+" << due_s << " s";
    }
}

TEST(FlightTimeoutPassOrder, AMainDueBeforeT600StillFires) {
    Flight f = dualDeploy(60, 590U * kSec);
    f.fly(1900U * kSec);
    EXPECT_TRUE(f.ch[1].fired);
    // And the flight is not cut at T+600 s right after it.
    EXPECT_GE(f.landed_at_ms, 590U * kSec + kFireMs + kAfterFireMs);
}

TEST(FlightTimeoutPassOrder, ABackupDueLaterThanTheMainFiresToo) {
    // The issue: a third channel kept the limit at the ceiling for the primary
    // main, then was itself cut on its own trigger pass. Due more than
    // kAfterFireMs after the main's pulse, so only the owed rule, not the
    // after-fire hold, keeps it.
    Flight f = dualDeploy(60, 650U * kSec);
    f.ch[2].enabled = true; f.ch[2].due_ms = 1000U * kSec;
    f.fly(1900U * kSec);
    EXPECT_TRUE(f.ch[1].fired);
    EXPECT_TRUE(f.ch[2].fired);
}

TEST(FlightTimeoutPassOrder, ANormalFlightIsUnchanged) {
    // Apogee T+15 s, main T+60 s, landing detected at T+90 s: landing ends it.
    Flight f = dualDeploy(15, 60U * kSec);
    f.landing_detect_ms = 90U * kSec;
    f.fly(1900U * kSec);
    EXPECT_TRUE(f.ch[0].fired);
    EXPECT_TRUE(f.ch[1].fired);
    EXPECT_EQ(f.landed_at_ms, 90U * kSec);
}

TEST(FlightTimeoutPassOrder, ALandingDetectionFailureStillEndsAtT600) {
    // Everything fired early and landing detection never comes: the 600 s base,
    // as before #1706.
    Flight f = dualDeploy(15, 60U * kSec);
    f.fly(1900U * kSec);
    EXPECT_EQ(f.landed_at_ms, kBaseMs + 1);
}

TEST(FlightTimeoutPassOrder, AMainThatNeverTriggersEndsAtTheCeiling) {
    // An enabled main whose trigger never comes (a failed altitude source) keeps
    // the flight open to the ceiling, as #1706 intended, and no longer.
    Flight f = dualDeploy(60, 0);
    f.fly(1900U * kSec);
    EXPECT_FALSE(f.ch[1].fired);
    EXPECT_EQ(f.landed_at_ms, kCeilingMs + 1);
}

// ---- the descent hold (2026-11-30, the Traveller benchmark) -------------------
//
// After apogee, a rocket still coming down holds the flight open
// kDescentHoldMs past the last reading that says so. Traveller (Traveler IV's
// profile: drogue only, fired at apogee T+153 s, touchdown T+658 s) has
// nothing owed after its one pulse, so the 600 s base declared it LANDED 2.1
// km up and the log ended there.

using FlightTimeoutPolicy::Descent;
using FlightTimeoutPolicy::descending;
using FlightTimeoutPolicy::kDescentFloorM;
using FlightTimeoutPolicy::kDescentHoldMs;
using FlightTimeoutPolicy::kDescentRateMps;

TEST(FlightTimeoutDescent, TheConstants) {
    EXPECT_EQ(kDescentHoldMs, 10U * kSec);
    EXPECT_FLOAT_EQ(kDescentFloorM, 30.0f);
    EXPECT_FLOAT_EQ(kDescentRateMps, 1.0f);
}

TEST(FlightTimeoutDescent, AFusableBarometerFallingAboveThePadIsADescent) {
    EXPECT_TRUE(descending({true, 2123.0f, -37.8f, false, 0.0f, 0.0f}));   // Traveller at T+600 s
    EXPECT_TRUE(descending({true, 300.0f, -5.0f, false, 0.0f, 0.0f}));     // under a main
}

TEST(FlightTimeoutDescent, NearThePadOrBarelyFallingOrClimbingIsNot) {
    EXPECT_FALSE(descending({true, 25.0f, -5.0f, false, 0.0f, 0.0f}));    // under the floor
    EXPECT_FALSE(descending({true, 500.0f, -0.5f, false, 0.0f, 0.0f}));   // not falling enough
    EXPECT_FALSE(descending({true, 500.0f, 3.0f, false, 0.0f, 0.0f}));    // climbing
    EXPECT_FALSE(descending({true, 51.0f, 0.0f, false, 0.0f, 0.0f}));     // landed 51 m above the pad
}

TEST(FlightTimeoutDescent, AnUnfusableBarometerSaysNothing) {
    // Stale, out of range, judged stuck, or in the transonic lockout. The
    // altitude filter's prediction between samples would still show a fall.
    EXPECT_FALSE(descending({false, 2000.0f, -40.0f, false, 0.0f, 0.0f}));
}

TEST(FlightTimeoutDescent, ACheckedGnssFixAloneIsADescent) {
    // Above the barometer's range (its 25 kPa floor, ~10 km).
    EXPECT_TRUE(descending({false, 0.0f, 0.0f, true, 15000.0f, -60.0f}));
    EXPECT_FALSE(descending({false, 0.0f, 0.0f, false, 15000.0f, -60.0f}));   // stale or unchecked
    EXPECT_FALSE(descending({false, 0.0f, 0.0f, true, 20.0f, -5.0f}));        // under the floor
}

TEST(FlightTimeoutDescentLimit, BeforeApogeeADescentChangesNothing) {
    EXPECT_EQ(limitMs({false, false, false, 0, true, 700U * kSec}), kBaseMs);
}

TEST(FlightTimeoutDescentLimit, ARecentDescentHoldsTheFlightOpen) {
    EXPECT_EQ(limitMs({true, false, true, 153U * kSec, true, 640U * kSec}), 650U * kSec);
    EXPECT_EQ(limitMs({true, false, false, 0, true, 640U * kSec}), 650U * kSec);   // nothing fired
}

TEST(FlightTimeoutDescentLimit, AnEarlyDescentLeavesTheBase) {
    EXPECT_EQ(limitMs({true, false, true, 153U * kSec, true, 400U * kSec}), kBaseMs);
}

TEST(FlightTimeoutDescentLimit, TheLaterHoldWins) {
    EXPECT_EQ(limitMs({true, false, true, 650U * kSec, true, 700U * kSec}), 950U * kSec);   // after the pulse
    EXPECT_EQ(limitMs({true, false, true, 650U * kSec, true, 945U * kSec}), 955U * kSec);   // still descending
}

TEST(FlightTimeoutDescentLimit, AnOwedChannelStillTakesTheCeiling) {
    EXPECT_EQ(limitMs({true, true, false, 0, true, 640U * kSec}), kCeilingMs);
}

TEST(FlightTimeoutDescentLimit, TheHoldNeverPassesTheCeiling) {
    EXPECT_EQ(limitMs({true, false, false, 0, true, 1795U * kSec}), kCeilingMs);
    EXPECT_EQ(limitMs({true, false, false, 0, true, 0xFFFFFFFFU}), kCeilingMs);   // no wrap
}

namespace {

// gnss-c8/scenarios/traveler.csv: metres above the ellipsoid during the drogue
// descent, the pad at 1200 m. Touchdown at T+657.9 s on ground 51 m above the
// pad. Before T+440 s the rocket is above 10.7 km, out of the barometer's range.
struct Pt { double t_s; double alt_m; };
constexpr Pt kTraveller[] = {
    {440, 10689}, {460, 9572}, {480, 8528}, {500, 7547}, {520, 6619}, {540, 5737}, {560, 4897},
    {580, 4093},  {600, 3323}, {620, 2582}, {640, 1869}, {650, 1521}, {657.9, 1251},
};
constexpr double kPadAltM         = 1200.0;
constexpr double kBaroCeilingAltM = 10400.0;   // 25 kPa: baroPressureInRange's floor
constexpr uint32_t kDrogueDoneMs  = 153U * kSec + kArmSettleMs + kFireMs;   // drogue at apogee

// Altitude and its rate at t, linear between the truth points.
void traveller(double t_s, double* alt_m, double* rate_mps)
{
    constexpr size_t n = sizeof(kTraveller) / sizeof(kTraveller[0]);
    if (t_s >= kTraveller[n - 1].t_s) { *alt_m = kTraveller[n - 1].alt_m; *rate_mps = 0.0; return; }
    if (t_s < kTraveller[0].t_s) { *alt_m = 20000.0; *rate_mps = -60.0; return; }
    for (size_t i = 1; i < n; ++i) {
        if (t_s < kTraveller[i].t_s) {
            const Pt a = kTraveller[i - 1], b = kTraveller[i];
            *rate_mps = (b.alt_m - a.alt_m) / (b.t_s - a.t_s);
            *alt_m = a.alt_m + *rate_mps * (t_s - a.t_s);
            return;
        }
    }
}

struct Walk {
    bool   track_descent     = true;    // false: the rule before 2026-11-30
    double baro_stale_from_s = 1e9;     // the barometer stops reading from here on
};

// The flight loop from the drogue's pulse on, every 100 ms, with landing
// detection never firing (the case the timeout exists for): when does the
// timeout declare LANDED, and how high is the rocket then?
uint32_t travellerTimeoutMs(const Walk& w, double* agl_m)
{
    bool seen = false;
    uint32_t last = 0;
    for (uint32_t t = kDrogueDoneMs; t <= kCeilingMs + kSec; t += 100) {
        double alt = 0.0, rate = 0.0;
        traveller((double)t * 1e-3, &alt, &rate);
        const bool baro_ok = alt < kBaroCeilingAltM && (double)t * 1e-3 < w.baro_stale_from_s;
        if (w.track_descent &&
            descending({baro_ok, (float)(alt - kPadAltM), (float)rate, false, 0.0f, 0.0f})) {
            seen = true;
            last = t;
        }
        const In in{true, false, true, kDrogueDoneMs, seen, last};
        if (expired(t, in)) {
            *agl_m = alt - kPadAltM;
            return t;
        }
    }
    *agl_m = 0.0;
    return 0;
}

} // namespace

TEST(FlightTimeoutDescentTraveller, WithoutTheHoldItEndedTwoKilometresUp) {
    double agl = 0.0;
    const uint32_t t = travellerTimeoutMs({false, 1e9}, &agl);
    EXPECT_GT(t, kBaseMs);
    EXPECT_LE(t, kBaseMs + 100U);
    EXPECT_GT(agl, 2000.0);
}

TEST(FlightTimeoutDescentTraveller, WithTheHoldItEndsJustAfterTouchdown) {
    double agl = 0.0;
    const uint32_t t = travellerTimeoutMs({}, &agl);
    const uint32_t touchdown_ms = 657900U;
    EXPECT_GT(t, touchdown_ms);                                // never in the air
    EXPECT_LE(t, touchdown_ms + kDescentHoldMs + 100U);         // and soon after landing
    EXPECT_NEAR(agl, 51.0, 1.0);                                // on the ground, 51 m above the pad
}

TEST(FlightTimeoutDescentTraveller, AStaleBarometerFallsBackAfterTheHold) {
    // The barometer stops at T+620 s and nothing else reads: the flight ends
    // kDescentHoldMs after its last reading, not at the ceiling.
    double agl = 0.0;
    const uint32_t t = travellerTimeoutMs({true, 620.0}, &agl);
    EXPECT_GT(t, 620U * kSec - 100U + kDescentHoldMs);
    EXPECT_LE(t, 620U * kSec + kDescentHoldMs + 100U);
}
