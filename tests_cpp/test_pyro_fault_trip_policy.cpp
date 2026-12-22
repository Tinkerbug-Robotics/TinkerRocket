// #1553: the OC drops arm consent when the pack current says an e-match or its
// harness shorted mid-pulse, then re-arms so a later channel can still fire.
//
// The load-bearing rows:
//   - a hard short (60-115 A, which clips the INA230 at 40.96 A) always trips
//     at once, and one or two channels firing together never reach 30 A;
//   - a sustained short under 30 A (U9 self-biased, or a partial short) trips
//     on 18 A for 2 polls or 11 A for 5, and one e-match on the bench's worst
//     draw never does (design-review-2026-12-01, items 1 and 21);
//   - the hold-off outlasts the FC's settle + pulse on the shorted channel,
//     wherever in it the trip landed, and is pinned to the FC's own config.h;
//   - after the hold-off consent comes back (the main still fires), unless the
//     pack still reads over the 11 A floor; a dead INA230 never holds it low;
//   - the FC's gap between pulses outlasts the hold-off, pinned to its config.h;
//   - while consent is up SOL owns the INA230's alert pin; #1409's function
//     only gets it while consent is down;
//   - where ALERT drives the hardware arm trip (Beetle V3, Mantis V11) no
//     Mask/Enable word the OC writes carries CNVR, at boot, in the guard or
//     outside it, and SOL is still armed in the guard;
//   - no config is flagged any more: the FC fires deployment channels one at a
//     time and an air start's together;
//   - while the FC's snapshot records an ascent channel (air start, staging)
//     as started, the sustained tiers stand down, once per channel per flight
//     and 400 ms at most; the 30 A limit stays;
//   - after a stuck reading's release the poll leaves the pin alone, so consent
//     is not chopped at the loop rate (#1757). OcPin below drives the pin the
//     way main.cpp's poll task, loop_oc and the INA_ALERT ISR do.

#include <gtest/gtest.h>

#include "arm_consent_policy.h"
#include "pyro_fault_trip_policy.h"

uint32_t fcPyroArmSettleMs();      // pyro_timing_fc.cpp
uint32_t fcPyroFireDurationMs();
uint32_t fcPyroPulseGapMs();
uint32_t fcPyroMaxPulseWaitMs();
uint8_t  fcSnapNotStarted();
uint8_t  fcSnapStarted();

using namespace PyroFaultTrip;

namespace {
constexpr uint8_t kFlight   = (uint8_t)ArmConsentPolicy::Reason::Flight;
constexpr uint8_t kFireTest = (uint8_t)ArmConsentPolicy::Reason::FireTest;

int16_t amps(float a)
{
    const float c = a * (float)kCountsPerAmp;
    return c >= 32767.0f ? (int16_t)32767 : (int16_t)c;   // the register clips
}

Reading reading(float a) { Reading r; r.valid = true; r.counts = amps(a); return r; }
Reading noReading() { return Reading{}; }

ChannelCfg ch(bool en, uint8_t mode, float v)
{
    ChannelCfg c; c.enabled = en; c.mode = mode; c.value = v; return c;
}
}  // namespace

// ---------------------------------------------------------------------------
// Threshold
// ---------------------------------------------------------------------------

TEST(PyroFaultTripThreshold, HardShortTripsEvenWhereTheRegisterClips) {
    EXPECT_TRUE(overLimit(amps(60.0f)));
    EXPECT_TRUE(overLimit(amps(115.0f)));
    EXPECT_TRUE(overLimit(32767));
    EXPECT_TRUE(overLimit(amps(30.0f)));
}

TEST(PyroFaultTripThreshold, OneOrTwoChannelsFiringNeverTrip) {
    const float board = kBoardDrawMilliA / 1000.0f;
    const float match = kChannelDrawMilliA / 1000.0f;
    EXPECT_FALSE(overLimit(amps(board + match)));
    EXPECT_FALSE(overLimit(amps(board + 2.0f * match)));
    EXPECT_FALSE(overLimit(amps(29.9f)));
    // Reverse current (charging, or a negative offset) is never a fault.
    EXPECT_FALSE(overLimit(-32768));
}

TEST(PyroFaultTripThreshold, ThreeChannelsWouldReachTheInstantLimit) {
    const float board = kBoardDrawMilliA / 1000.0f;
    const float match = kChannelDrawMilliA / 1000.0f;
    EXPECT_TRUE(overLimit(amps(board + 3.0f * match)));
    EXPECT_EQ(kMaxConcurrentChannels, 2);
}

TEST(PyroFaultTripThreshold, ScaleIsR72AtTheInaLsb) {
    EXPECT_EQ(kCountsPerAmp, 800);
    EXPECT_EQ(kTripLimitCounts, 24000);
    EXPECT_EQ(kSolAlertLimit, 24000u);
    EXPECT_EQ(countsToDeciAmps(24000), 300);
    EXPECT_EQ(countsToDeciAmps(32767), 409);   // the clip, 40.9 A
    EXPECT_EQ(countsToDeciAmps(0), 0);
}

// ---------------------------------------------------------------------------
// Timing, against the FC
// ---------------------------------------------------------------------------

TEST(PyroFaultTripTiming, MirrorsTheFlightComputersFireTiming) {
    EXPECT_EQ(kFcArmSettleMs, fcPyroArmSettleMs())
        << "flight_computer config.h PYRO_ARM_SETTLE_MS changed: update kFcArmSettleMs";
    EXPECT_EQ(kFcFireMs, fcPyroFireDurationMs())
        << "flight_computer config.h PYRO_FIRE_DURATION_MS changed: update kFcFireMs "
           "(the hold-off must outlast the pulse)";
    EXPECT_EQ(kFcPulseGapMs, fcPyroPulseGapMs())
        << "flight_computer config.h PYRO_PULSE_GAP_MS changed: update kFcPulseGapMs "
           "(the gap must outlast the hold-off)";
}

TEST(PyroFaultTripTiming, TheAscentLiftReadsTheFlightComputersSnapshot) {
    EXPECT_EQ(kFcMaxPulseWaitMs, fcPyroMaxPulseWaitMs())
        << "pyro_restore_policy.h kMaxPulseWaitMs changed: update kFcMaxPulseWaitMs "
           "(the lift must outlast the settle's wait and the pulse)";
    EXPECT_EQ(kSnapNotStarted, fcSnapNotStarted());
    EXPECT_EQ(kSnapStarted, fcSnapStarted())
        << "pyro_restore_policy.h kStarted changed: the OC would never see an ascent pulse";
    EXPECT_GE(kAscentLiftMs, kFcMaxPulseWaitMs + kFcFireMs);
}

TEST(PyroFaultTripTiming, TheNextPulseStartsAfterATripsHoldOff) {
    // A trip lands during a pulse (a short draws only while FIRE is high), so
    // at the latest as the pulse ends. Its hold-off is over before the FC
    // starts the next channel's settle, so that channel finds consent up.
    EXPECT_GT(kFcPulseGapMs, kHoldOffMs);
}

TEST(PyroFaultTripTiming, HoldOffOutlastsTheWholePulseWhereverTheTripLands) {
    // The earliest a short can draw current is the start of the pulse (FIRE
    // high after the settle); the trip lands then at the earliest, so the rest
    // of the pulse is at most kFcFireMs. A trip during the settle itself
    // (a short that U9 alone closes) leaves settle + pulse.
    EXPECT_GT(kHoldOffMs, kFcArmSettleMs + kFcFireMs);
    EXPECT_GE(kHoldOffMs - (kFcArmSettleMs + kFcFireMs), 20u) << "margin for both loops";
}

// ---------------------------------------------------------------------------
// The trip
// ---------------------------------------------------------------------------

TEST(PyroFaultTrip, TripDropsConsentAndRecordsTheEvent) {
    State s;
    EXPECT_TRUE(pinHigh(true, s.holding));
    EXPECT_TRUE(onOverLimit(s, 1000, amps(40.0f), kFlight, Source::Poll));
    EXPECT_TRUE(s.holding);
    EXPECT_FALSE(pinHigh(true, s.holding));
    EXPECT_EQ(s.trips, 1u);
    EXPECT_EQ(s.last.at_ms, 1000u);
    EXPECT_EQ(s.last.reason, kFlight);
    EXPECT_EQ(s.last.source, (uint8_t)Source::Poll);
    EXPECT_EQ(s.last.peak_counts, amps(40.0f));
}

TEST(PyroFaultTrip, ConsentWantedLowStaysLowWhateverTheTrip) {
    State s;
    EXPECT_FALSE(pinHigh(false, s.holding));
    onOverLimit(s, 0, 32767, kFireTest, Source::Alert);
    EXPECT_FALSE(pinHigh(false, s.holding));
}

TEST(PyroFaultTrip, OverLimitWhileHoldingIsOneTripWithAHigherPeak) {
    State s;
    EXPECT_TRUE(onOverLimit(s, 1000, kTripLimitCounts, kFlight, Source::Alert));
    EXPECT_FALSE(onOverLimit(s, 1001, 32767, kFlight, Source::Poll));
    notePeak(s, amps(35.0f));   // lower: ignored
    EXPECT_EQ(s.trips, 1u);
    EXPECT_EQ(s.current.peak_counts, 32767);
    EXPECT_EQ(s.current.source, (uint8_t)Source::Alert) << "the first sighting names the source";
    EXPECT_EQ(s.current.at_ms, 1000u) << "the hold-off runs from the first sighting";
}

TEST(PyroFaultTrip, NotePeakRaisesTheLastEventToo) {
    State s;
    onOverLimit(s, 0, kTripLimitCounts, kFlight, Source::Alert);
    notePeak(s, 32000);
    EXPECT_EQ(s.last.peak_counts, 32000);
    EXPECT_EQ(s.current.peak_counts, 32000);
}

TEST(PyroFaultTrip, NotePeakOutsideATripChangesNothing) {
    State s;
    notePeak(s, 32767);
    EXPECT_FALSE(s.holding);
    EXPECT_EQ(s.trips, 0u);
    EXPECT_EQ(s.last.peak_counts, 0);
}

// ---------------------------------------------------------------------------
// Hold-off and re-arm
// ---------------------------------------------------------------------------

TEST(PyroFaultTripRearm, HeldForTheHoldOffThenReleased) {
    State s;
    onOverLimit(s, 5000, 32767, kFlight, Source::Poll);
    EXPECT_TRUE(stillHolding(s, 5000, reading(0.1f)));
    EXPECT_TRUE(stillHolding(s, 5000 + kHoldOffMs - 1, reading(0.1f)));
    EXPECT_FALSE(stillHolding(s, 5000 + kHoldOffMs, reading(0.1f)));
    EXPECT_FALSE(s.holding);
    EXPECT_TRUE(pinHigh(true, s.holding)) << "the main must still be able to fire";
}

TEST(PyroFaultTripRearm, DoesNotReArmWhileThePackStillReadsOverTheFloor) {
    State s;
    onOverLimit(s, 0, 32767, kFlight, Source::Poll);
    EXPECT_TRUE(stillHolding(s, kHoldOffMs, reading(35.0f)));
    EXPECT_TRUE(stillHolding(s, kMaxHoldMs - 1, reading(41.0f)));
    EXPECT_TRUE(stillHolding(s, kMaxHoldMs - 1, reading(29.0f)))
        << "under the instant limit but over the sustained floor: still holds";
    EXPECT_TRUE(stillHolding(s, kMaxHoldMs - 1, reading(11.0f)));
    EXPECT_FALSE(stillHolding(s, kMaxHoldMs - 1, reading(10.9f)));
    EXPECT_FALSE(s.implausible) << "it came back under the floor: a real trip";
}

// A reading stuck between the floor and the limit is no more the fire loop
// than one stuck over the limit: let go at kMaxHoldMs, and the poll's tiers
// stand down on it, or they would start a fresh trip a few polls later.
TEST(PyroFaultTripRearm, AReadingStuckUnderTheLimitButOverTheFloorLetsGoToo) {
    State s;
    ASSERT_TRUE(onOverLimit(s, 0, amps(15.0f), kFlight, Source::Sustained));
    EXPECT_TRUE(stillHolding(s, kMaxHoldMs - 1, reading(15.0f)));
    EXPECT_FALSE(stillHolding(s, kMaxHoldMs, reading(15.0f)));
    EXPECT_TRUE(s.implausible);
    EXPECT_FALSE(onOverLimit(s, kMaxHoldMs + 5, amps(15.0f), kFlight, Source::Sustained));
    EXPECT_EQ(s.trips, 1u);
}

// V10 pre-flight review (2026-11-18): past the hold-off U9 is open, so a
// reading still over the limit is not the fire loop (a bad shunt, its traces,
// the INA230). It used to hold consent low for the rest of the flight and veto
// every later deployment; now it lets go at kMaxHoldMs and the poll stops
// tripping on it until a reading under the limit.
TEST(PyroFaultTripRearm, AReadingStuckOverTheLimitLetsGoAtTheMaximumHold) {
    State s;
    ASSERT_TRUE(onOverLimit(s, 0, amps(41.0f), kFlight, Source::Poll));
    EXPECT_TRUE(stillHolding(s, kMaxHoldMs - 1, reading(41.0f)));
    EXPECT_FALSE(stillHolding(s, kMaxHoldMs, reading(41.0f)));
    EXPECT_TRUE(s.implausible);
    EXPECT_FALSE(onOverLimit(s, kMaxHoldMs + 1, amps(41.0f), kFlight, Source::Poll))
        << "the poll does not re-trip on the stuck reading";
    EXPECT_FALSE(stillHolding(s, kMaxHoldMs + 2, reading(41.0f)));
    EXPECT_TRUE(pinHigh(true, s.holding)) << "consent follows the arm rule again";
    EXPECT_EQ(s.trips, 1u);

    noteUnderLimit(s);   // the measurement is the pack's again
    EXPECT_FALSE(s.implausible);
    EXPECT_TRUE(onOverLimit(s, kMaxHoldMs + 10, amps(41.0f), kFlight, Source::Poll))
        << "a real over-limit after that trips as before";
}

TEST(PyroFaultTripRearm, AnAlertEdgeStillTripsWhileThePollIsSuspended) {
    State s;
    onOverLimit(s, 0, amps(41.0f), kFlight, Source::Poll);
    stillHolding(s, kMaxHoldMs, reading(41.0f));
    ASSERT_TRUE(s.implausible);
    EXPECT_TRUE(onOverLimit(s, kMaxHoldMs + 5, kTripLimitCounts, kFlight, Source::Alert));
}

TEST(PyroFaultTripRearm, ADeadInaNeverHoldsConsentLow) {
    State s;
    onOverLimit(s, 0, 32767, kFlight, Source::Poll);
    EXPECT_TRUE(stillHolding(s, kHoldOffMs - 1, noReading())) << "the hold-off itself still runs";
    EXPECT_FALSE(stillHolding(s, kHoldOffMs, noReading()));
}

TEST(PyroFaultTripRearm, WrapSafeAcrossTheMillisRollover) {
    State s;
    const uint32_t t0 = 0xFFFFFFFFu - 100u;
    onOverLimit(s, t0, 32767, kFlight, Source::Poll);
    EXPECT_TRUE(stillHolding(s, t0 + 100u, reading(0.0f)));        // wrapped to ~0
    EXPECT_FALSE(stillHolding(s, t0 + kHoldOffMs, reading(0.0f)));
}

TEST(PyroFaultTripRearm, ReleasedTripIsNotResurrectedByTime) {
    State s;
    onOverLimit(s, 0, 32767, kFlight, Source::Poll);
    EXPECT_FALSE(stillHolding(s, kHoldOffMs, reading(0.0f)));
    // 2^31 ms later a stale deadline compared by signed difference would read
    // as live again; `holding` is cleared, so it cannot.
    EXPECT_FALSE(stillHolding(s, 0x80000000u, reading(0.0f)));
}

TEST(PyroFaultTripRearm, ASecondShortTripsAgainAndCounts) {
    // Drogue harness shorted, then the main's: both trip, both are logged,
    // and consent comes back after each.
    State s;
    EXPECT_TRUE(onOverLimit(s, 1000, 32767, kFlight, Source::Poll));
    EXPECT_FALSE(stillHolding(s, 1000 + kHoldOffMs, reading(0.0f)));
    EXPECT_TRUE(onOverLimit(s, 60000, 32767, kFlight, Source::Poll));
    EXPECT_EQ(s.trips, 2u);
    EXPECT_EQ(s.last.at_ms, 60000u);
    EXPECT_FALSE(stillHolding(s, 60000 + kHoldOffMs, reading(0.0f)));
}

TEST(PyroFaultTripRearm, TripCountSaturates) {
    State s;
    s.trips = 0xFFFF;
    onOverLimit(s, 0, 32767, kFlight, Source::Poll);
    EXPECT_EQ(s.trips, 0xFFFFu);
}

// ---------------------------------------------------------------------------
// The poll's side of the pin (#1757)
// ---------------------------------------------------------------------------

namespace {
// A trip released at kMaxHoldMs on a reading still over the limit.
State releasedImplausible()
{
    State s;
    onOverLimit(s, 0, 32767, kFlight, Source::Poll);
    stillHolding(s, kMaxHoldMs, reading(41.0f));
    return s;
}
}  // namespace

TEST(PyroFaultTripPoll, AnOverLimitReadingTripsAndDropsThePin) {
    State s; Reading latest; bool edge = false;
    const OverLimit r = pollShunt(s, latest, edge, true, amps(41.0f), 1000, kFlight);
    EXPECT_TRUE(r.started);
    EXPECT_TRUE(r.drop_pin);
    EXPECT_TRUE(s.holding);
    EXPECT_EQ(s.last.source, (uint8_t)Source::Poll);
}

TEST(PyroFaultTripPoll, WhileATripHoldsThePinStaysDropped) {
    State s; Reading latest; bool edge = false;
    pollShunt(s, latest, edge, true, 32767, 1000, kFlight);
    const OverLimit r = pollShunt(s, latest, edge, true, 32767, 1001, kFlight);
    EXPECT_FALSE(r.started) << "one trip";
    EXPECT_TRUE(r.drop_pin);
}

TEST(PyroFaultTripPoll, AnImplausibleReadingLeavesThePinAlone) {
    State s = releasedImplausible();
    ASSERT_TRUE(s.implausible);
    ASSERT_FALSE(s.holding);
    Reading latest; bool edge = false;
    const OverLimit r = pollShunt(s, latest, edge, true, 32767, kMaxHoldMs + 1, kFlight);
    EXPECT_FALSE(r.started);
    EXPECT_FALSE(r.drop_pin) << "nothing holds the pin, so dropping it only chops consent";
    EXPECT_FALSE(s.holding);
    EXPECT_EQ(s.trips, 1u);
}

TEST(PyroFaultTripPoll, OverLimitSeenDropsExactlyWhileATripHolds) {
    // Every state the poll or an edge can meet: the pin drops iff a trip holds after it.
    for (int implausible = 0; implausible < 2; ++implausible)
        for (int holding = 0; holding < 2; ++holding)
            for (Source src : {Source::Poll, Source::Alert, Source::Sustained})
            {
                State s;
                s.implausible = implausible != 0;
                if (holding) { s.holding = true; s.current.at_ms = 0; }
                const OverLimit r = overLimitSeen(s, 10, 32767, kFlight, src);
                EXPECT_EQ(r.drop_pin, s.holding);
                EXPECT_EQ(r.drop_pin, holding || !(implausible && src != Source::Alert))
                    << "implausible=" << implausible << " holding=" << holding
                    << " src=" << (int)src;
                EXPECT_EQ(r.started, !holding && !(implausible && src != Source::Alert));
            }
}

TEST(PyroFaultTripPoll, AnAlertEdgeTripsEvenOnAnImplausibleReading) {
    State s = releasedImplausible();
    Reading latest; bool edge = true;
    const OverLimit r = pollShunt(s, latest, edge, true, 32767, kMaxHoldMs + 5, kFlight);
    EXPECT_FALSE(edge) << "the edge is consumed";
    EXPECT_TRUE(r.started);
    EXPECT_TRUE(r.drop_pin);
    EXPECT_EQ(s.current.source, (uint8_t)Source::Alert);
    EXPECT_EQ(s.trips, 2u);
}

TEST(PyroFaultTripPoll, AnAlertEdgeRecordsAtLeastTheLimit) {
    State s; Reading latest; bool edge = true;
    const OverLimit r = pollShunt(s, latest, edge, true, amps(8.0f), 1000, kFlight);
    EXPECT_TRUE(r.started);
    EXPECT_TRUE(r.drop_pin);
    EXPECT_EQ(s.current.peak_counts, kTripLimitCounts);
    EXPECT_FALSE(s.implausible);
}

TEST(PyroFaultTripPoll, AFailedReadTripsNothingAndIsStoredAsMissing) {
    State s; Reading latest; bool edge = false;
    const OverLimit r = pollShunt(s, latest, edge, false, 32767, 1000, kFlight);
    EXPECT_FALSE(r.started);
    EXPECT_FALSE(r.drop_pin);
    EXPECT_FALSE(latest.valid);
    EXPECT_EQ(latest.counts, 0);
}

TEST(PyroFaultTripPoll, TheReadingIsStoredForTheReArm) {
    State s; Reading latest; bool edge = false;
    pollShunt(s, latest, edge, true, amps(3.0f), 1000, kFlight);
    EXPECT_TRUE(latest.valid);
    EXPECT_EQ(latest.counts, amps(3.0f));
}

TEST(PyroFaultTripPoll, AReadingUnderTheLimitMakesThePollTripAgain) {
    State s = releasedImplausible();
    Reading latest; bool edge = false;
    pollShunt(s, latest, edge, true, amps(2.0f), kMaxHoldMs + 1, kFlight);
    EXPECT_FALSE(s.implausible);
    const OverLimit r = pollShunt(s, latest, edge, true, 32767, kMaxHoldMs + 2, kFlight);
    EXPECT_TRUE(r.started);
    EXPECT_TRUE(r.drop_pin);
}

// ---------------------------------------------------------------------------
// Sustained current (design-review-2026-12-01, items 1 and 21)
// ---------------------------------------------------------------------------
//
// Most shorts on a real 2S pack settle at 11-30 A (U9 self-biased, or a
// partial short with U9 fully on) and never reach the 30 A limit. The poll
// cuts them on 18 A for 2 consecutive polls or 11 A for 5.

namespace {
// n polls of `a` amps from t0, 1 ms apart; what the last one returned.
OverLimit pollRun(State& s, Reading& latest, float a, int n, uint32_t t0)
{
    bool edge = false;
    OverLimit r;
    for (int i = 0; i < n; ++i)
        r = pollShunt(s, latest, edge, true, amps(a), t0 + (uint32_t)i, kFlight);
    return r;
}
}  // namespace

TEST(PyroFaultTripSustained, EighteenAmpsHeldTwoMsTrips) {
    State s; Reading latest;
    EXPECT_FALSE(pollRun(s, latest, 18.0f, 1, 1000).started);
    EXPECT_EQ(s.trips, 0u);
    const OverLimit r = pollRun(s, latest, 18.0f, 1, 1001);
    EXPECT_TRUE(r.started);
    EXPECT_TRUE(r.drop_pin);
    EXPECT_EQ(s.last.source, (uint8_t)Source::Sustained);
    EXPECT_EQ(s.last.at_ms, 1001u);
    EXPECT_EQ(s.last.peak_counts, amps(18.0f));
}

TEST(PyroFaultTripSustained, ElevenAmpsHeldFiveMsTrips) {
    State s; Reading latest;
    EXPECT_FALSE(pollRun(s, latest, 11.0f, 4, 1000).started);
    EXPECT_EQ(s.trips, 0u);
    const OverLimit r = pollRun(s, latest, 11.0f, 1, 1004);
    EXPECT_TRUE(r.started);
    EXPECT_TRUE(r.drop_pin);
    EXPECT_EQ(s.last.source, (uint8_t)Source::Sustained);
    EXPECT_EQ(s.last.at_ms, 1004u);
}

TEST(PyroFaultTripSustained, JustUnderTheHighTierWaitsForTheFifthPoll) {
    State s; Reading latest;
    EXPECT_FALSE(pollRun(s, latest, 17.9f, 4, 1000).started);
    EXPECT_TRUE(pollRun(s, latest, 17.9f, 1, 1004).started);
}

TEST(PyroFaultTripSustained, JustUnderTheFloorNeverTrips) {
    State s; Reading latest;
    pollRun(s, latest, 10.9f, 10000, 1000);
    EXPECT_EQ(s.trips, 0u);
    EXPECT_FALSE(s.holding);
}

TEST(PyroFaultTripSustained, ASampleUnderTheFloorRestartsTheRun) {
    State s; Reading latest;
    pollRun(s, latest, 12.0f, 4, 1000);
    pollRun(s, latest, 5.0f, 1, 1004);
    EXPECT_FALSE(pollRun(s, latest, 12.0f, 4, 1005).started) << "the run restarted at 1005";
    EXPECT_TRUE(pollRun(s, latest, 12.0f, 1, 1009).started);
}

TEST(PyroFaultTripSustained, AFailedReadRestartsTheRun) {
    // A missing measurement never counts toward holding consent low.
    State s; Reading latest; bool edge = false;
    pollRun(s, latest, 12.0f, 4, 1000);
    EXPECT_FALSE(pollShunt(s, latest, edge, false, 0, 1004, kFlight).started);
    EXPECT_FALSE(pollRun(s, latest, 12.0f, 4, 1005).started);
    EXPECT_TRUE(pollRun(s, latest, 12.0f, 1, 1009).started);
}

TEST(PyroFaultTripSustained, ADipUnderTheHighTierRestartsOnlyThatRun) {
    // 18, 12, 18, 12, 18: never two 18 A polls in a row, but five over 11 A.
    State s; Reading latest;
    EXPECT_FALSE(pollRun(s, latest, 18.0f, 1, 1000).started);
    EXPECT_FALSE(pollRun(s, latest, 12.0f, 1, 1001).started);
    EXPECT_FALSE(pollRun(s, latest, 18.0f, 1, 1002).started);
    EXPECT_FALSE(pollRun(s, latest, 12.0f, 1, 1003).started);
    EXPECT_TRUE(pollRun(s, latest, 18.0f, 1, 1004).started);
}

TEST(PyroFaultTripSustained, ARunDoesNotCarryOverATrip) {
    // Four polls at 12 A, then a hard short: one instant trip. After the
    // release a 12 A poll starts a new run; it is not the fifth.
    State s; Reading latest;
    pollRun(s, latest, 12.0f, 4, 1000);
    ASSERT_TRUE(pollRun(s, latest, 41.0f, 1, 1004).started);
    EXPECT_EQ(s.last.source, (uint8_t)Source::Poll);
    pollRun(s, latest, 0.5f, 1, 1005);
    ASSERT_FALSE(stillHolding(s, 1004 + kHoldOffMs, latest));
    EXPECT_FALSE(pollRun(s, latest, 12.0f, 4, 1004 + kHoldOffMs + 1).started);
    EXPECT_EQ(s.trips, 1u);
}

TEST(PyroFaultTripSustained, NoRunCountsWhileATripHolds) {
    // Readings over the floor inside the hold-off raise the event's peak and
    // nothing else; a run starts only once the trip has let go.
    State s; Reading latest;
    ASSERT_TRUE(pollRun(s, latest, 41.0f, 1, 1000).started);
    pollRun(s, latest, 20.0f, 100, 1001);
    EXPECT_EQ(s.run_high, 0);
    EXPECT_EQ(s.run_low, 0);
    EXPECT_EQ(s.trips, 1u);
}

TEST(PyroFaultTripSustained, ResetRunsStartsBothAfresh) {
    State s; Reading latest;
    pollRun(s, latest, 18.5f, 1, 1000);
    EXPECT_EQ(s.run_high, 1);
    EXPECT_EQ(s.run_low, 1);
    resetRuns(s);   // main.cpp's pyroFaultGuard, whenever the guard changes
    EXPECT_EQ(s.run_high, 0);
    EXPECT_EQ(s.run_low, 0);
    EXPECT_FALSE(pollRun(s, latest, 18.5f, 1, 1001).started);
}

TEST(PyroFaultTripSustained, AnImplausibleReadingStandsTheTiersDownToo) {
    // After a stuck reading's release (#1757) a reading over the floor trips
    // nothing and leaves the pin alone, however long it lasts; the runs
    // saturate rather than wrap. A reading under the floor makes the
    // measurement the pack's again, and the tiers count afresh.
    State s = releasedImplausible();
    Reading latest; bool edge = false;
    for (uint32_t t = 0; t < 1000; ++t)
    {
        const OverLimit r =
            pollShunt(s, latest, edge, true, amps(15.0f), kMaxHoldMs + 1 + t, kFlight);
        EXPECT_FALSE(r.started);
        EXPECT_FALSE(r.drop_pin);
    }
    EXPECT_EQ(s.run_low, 0xFF);
    EXPECT_EQ(s.trips, 1u);
    pollRun(s, latest, 1.0f, 1, kMaxHoldMs + 2000);
    EXPECT_FALSE(s.implausible);
    EXPECT_FALSE(pollRun(s, latest, 12.0f, 4, kMaxHoldMs + 2001).started);
    EXPECT_TRUE(pollRun(s, latest, 12.0f, 1, kMaxHoldMs + 2005).started);
}

// ---------------------------------------------------------------------------
// The pin through main.cpp's tasks (#1757)
// ---------------------------------------------------------------------------
//
// main.cpp's three writers of OC_ARM_EN, in its order: the poll task every
// 1 ms tick (pollShunt, then pyroFaultApplyLocked's drop), loop_oc every pass
// (servicePyroFaultTrip's stillHolding, then armConsentApplyPin's pinHigh),
// and on the V10 board the INA_ALERT ISR (pin low, then the edge flag).

namespace {
struct OcPin
{
    State   s;
    Reading latest;
    bool    edge  = false;
    bool    level = false;
    int     drops = 0, raises = 0;
    bool    old_wiring = false;   // main.cpp before #1757: the poll dropped the pin first

    void drop()
    {
        if (level) { level = false; drops++; }
    }
    void poll(bool ok, int16_t raw, uint32_t now)
    {
        if (old_wiring)
        {
            latest.valid  = ok;
            latest.counts = ok ? raw : 0;
            if (edge)
            {
                edge = false;
                drop();
                onOverLimit(s, now, (ok && raw > kTripLimitCounts) ? raw : kTripLimitCounts,
                            kFlight, Source::Alert);
            }
            if (ok && overLimit(raw)) { drop(); onOverLimit(s, now, raw, kFlight, Source::Poll); }
            else if (ok) { notePeak(s, raw); noteUnderLimit(s); }
            return;
        }
        const OverLimit r = pollShunt(s, latest, edge, ok, raw, now, kFlight);
        if (r.drop_pin) drop();
    }
    void loopPass(bool wanted, uint32_t now)
    {
        if (s.holding) stillHolding(s, now, latest);
        const bool high = pinHigh(wanted, s.holding || edge);
        if (high != level)
        {
            level = high;
            if (high) raises++; else drops++;
        }
    }
    void alertEdge()
    {
        drop();
        edge = true;
    }
};

// What the pin did over a run.
struct PinRun
{
    int      drops_after_release  = 0;   // pin drops once the first trip let go
    int      low_ms_after_release = 0;   // ticks the pin sat low after that
    int      high_ms_while_held   = 0;   // ticks the pin sat high while a trip held
    uint32_t released_at          = 0;   // first release; 0 = never
};

// 1 ms ticks from 0 to end_ms with consent wanted throughout. `counts(t)`
// is the INA230's reading at t (INT16_MIN: the read fails); `edges` are the
// ticks an INA_ALERT edge lands on. The loop runs every loop_ms, at `phase`
// in it, before or after the poll on a shared tick.
template <class Counts>
PinRun drive(OcPin& oc, uint32_t end_ms, uint32_t loop_ms, uint32_t phase, bool loop_first,
        Counts counts, std::initializer_list<uint32_t> edges = {})
{
    PinRun out;
    for (uint32_t t = 0; t <= end_ms; ++t)
    {
        for (uint32_t e : edges)
            if (e == t) oc.alertEdge();
        const int32_t c   = counts(t);
        const bool    ok  = c != INT16_MIN;
        const bool    due = t % loop_ms == phase;
        const bool    was_holding = oc.s.holding;
        const int     drops_before = oc.drops;
        if (due && loop_first) oc.loopPass(true, t);
        oc.poll(ok, ok ? (int16_t)c : 0, t);
        if (due && !loop_first) oc.loopPass(true, t);
        if (was_holding && !oc.s.holding && out.released_at == 0) out.released_at = t;
        if (out.released_at != 0 && t > out.released_at)
        {
            out.drops_after_release += oc.drops - drops_before;
            // a loop pass due on the release tick may come before it: give it one period
            if (!oc.level && t > out.released_at + loop_ms) out.low_ms_after_release++;
        }
        if (oc.s.holding && oc.level) out.high_ms_while_held++;
    }
    return out;
}
}  // namespace

TEST(PyroFaultTripPin, AStuckReadingNoLongerChopsConsent) {
    // A failed INA230 or an open sense joint reads 41 A from t = 1 s on, and
    // keeps reading it. One trip, held to kMaxHoldMs, then consent stays up.
    for (uint32_t loop_ms : {1u, 2u, 5u, 10u})
        for (uint32_t phase = 0; phase < loop_ms; ++phase)
            for (bool loop_first : {true, false})
            {
                OcPin oc;
                const PinRun r = drive(oc, 4000, loop_ms, phase, loop_first,
                                  [](uint32_t t) { return t >= 1000 ? 32767 : amps(0.5f); });
                SCOPED_TRACE(::testing::Message() << "loop " << loop_ms << " ms, phase " << phase
                                                  << (loop_first ? ", loop first" : ", poll first"));
                EXPECT_EQ(oc.s.trips, 1u);
                EXPECT_TRUE(oc.s.implausible);
                EXPECT_GE(r.released_at, 1000u + kMaxHoldMs);
                EXPECT_LT(r.released_at, 1000u + kMaxHoldMs + loop_ms);
                EXPECT_EQ(r.high_ms_while_held, 0) << "the trip held the pin low";
                EXPECT_EQ(r.drops_after_release, 0) << "consent chopped after the release";
                EXPECT_EQ(r.low_ms_after_release, 0);
                EXPECT_EQ(oc.drops, 1);
                EXPECT_EQ(oc.raises, 2) << "up at boot, and back up at the release";
                EXPECT_TRUE(oc.level);
            }
}

TEST(PyroFaultTripPin, BeforeThisFixTheStuckReadingChoppedConsent) {
    // The model reproduces #1757 with main.cpp's old order: drop, then ask.
    OcPin oc;
    oc.old_wiring = true;
    const PinRun r = drive(oc, 4000, 1, 0, true,
                      [](uint32_t t) { return t >= 1000 ? 32767 : amps(0.5f); });
    EXPECT_EQ(oc.s.trips, 1u);
    EXPECT_GT(r.drops_after_release, 2000) << "one drop per poll from the release on";
}

TEST(PyroFaultTripPin, ARealShortStillTripsHoldsAndReArms) {
    // The drogue's harness shorts for its 150 ms of pulse left, then the main's
    // fires clean at t = 3 s, then the main's harness shorts at t = 5 s.
    for (uint32_t loop_ms : {1u, 5u})
        for (bool loop_first : {true, false})
        {
            OcPin oc;
            const PinRun r = drive(oc, 6000, loop_ms, 0, loop_first, [](uint32_t t) -> int32_t {
                if (t >= 1000 && t < 1150) return 32767;
                if (t >= 3000 && t < 3200) return amps(8.0f);
                if (t >= 5000 && t < 5100) return 32767;
                return amps(0.5f);
            });
            SCOPED_TRACE(::testing::Message() << "loop " << loop_ms << " ms"
                                              << (loop_first ? ", loop first" : ", poll first"));
            EXPECT_EQ(oc.s.trips, 2u);
            EXPECT_FALSE(oc.s.implausible);
            EXPECT_GE(r.released_at, 1000u + kHoldOffMs);
            EXPECT_LT(r.released_at, 1000u + kHoldOffMs + loop_ms);
            EXPECT_EQ(r.high_ms_while_held, 0);
            EXPECT_EQ(oc.drops, 2) << "one per short";
            EXPECT_TRUE(oc.level);
        }
}

TEST(PyroFaultTripPin, AStuckReadingThatClearsThenOverAgainTripsAgain) {
    // Stuck for 2 s, under the limit for 50 ms, then over again: the poll trusts
    // the measurement again and trips once more, then lets go at kMaxHoldMs.
    OcPin oc;
    drive(oc, 6000, 2, 1, true, [](uint32_t t) -> int32_t {
        if (t >= 1000 && t < 3000) return 32767;
        if (t >= 3000 && t < 3050) return amps(1.0f);
        if (t >= 3050) return 32767;
        return amps(0.5f);
    });
    EXPECT_EQ(oc.s.trips, 2u);
    EXPECT_EQ(oc.drops, 2);
    EXPECT_TRUE(oc.level);
}

TEST(PyroFaultTripPin, OnTheV10AnAlertEdgeOnAStuckReadingHoldsThenLetsGo) {
    // The INA230's alert is transparent: a reading that stays over the limit
    // keeps ALERT low and makes one edge. A later edge (a conversion under the
    // limit the poll never saw, then over again) trips again.
    OcPin oc;
    const PinRun r = drive(oc, 5000, 1, 0, true,
                      [](uint32_t t) { return t >= 1000 ? 32767 : amps(0.5f); },
                      {1000u, 3000u});
    EXPECT_EQ(oc.s.trips, 2u);
    EXPECT_EQ(oc.s.last.source, (uint8_t)Source::Alert);
    EXPECT_EQ(r.high_ms_while_held, 0);
    EXPECT_GE(r.released_at, 1000u + kMaxHoldMs);
    EXPECT_EQ(oc.drops, 2) << "one per edge, none from the poll";
    EXPECT_TRUE(oc.level) << "the second trip let go at kMaxHoldMs too";
}

TEST(PyroFaultTripPin, AFailedInaNeverTouchesThePin) {
    OcPin oc;
    drive(oc, 3000, 1, 0, false, [](uint32_t) { return (int32_t)INT16_MIN; });
    EXPECT_EQ(oc.drops, 0);
    EXPECT_EQ(oc.s.trips, 0u);
    EXPECT_TRUE(oc.level);
}

TEST(PyroFaultTripPin, OneEmatchAtTheBenchsWorstDrawNeverTrips) {
    // The bench's worst e-match (9.6 A) over the V10's measured median board
    // draw (1.3 A, 11-21 flight), for the whole 200 ms pulse.
    const float legit = kChannelDrawMilliA / 1000.0f + 1.3f;
    ASSERT_LT(amps(legit), kSustainLowCounts);
    for (uint32_t loop_ms : {1u, 5u})
        for (bool loop_first : {true, false})
        {
            OcPin oc;
            drive(oc, 3000, loop_ms, 0, loop_first, [legit](uint32_t t) -> int32_t {
                return (t >= 1000 && t < 1200) ? amps(legit) : amps(1.3f);
            });
            EXPECT_EQ(oc.s.trips, 0u);
            EXPECT_EQ(oc.drops, 0);
            EXPECT_TRUE(oc.level);
        }
}

TEST(PyroFaultTripPin, AShortUnderThirtyAmpsIsCutAndTheMainStillFires) {
    // The drogue's harness shorts and U9 holds it at 14 A (the V10,
    // which has no desat latch); it draws only while consent is
    // up. Cut on the fifth poll, consent back after the hold-off, and the
    // main's e-match then fires clean at the bench's worst draw.
    for (uint32_t loop_ms : {1u, 5u})
        for (bool loop_first : {true, false})
        {
            OcPin oc;
            const PinRun r = drive(oc, 3000, loop_ms, 0, loop_first, [&oc](uint32_t t) -> int32_t {
                if (t >= 1000 && t < 1200) return oc.level ? amps(14.0f) : amps(1.3f);
                if (t >= 2000 && t < 2200) return amps(10.9f);
                return amps(1.3f);
            });
            SCOPED_TRACE(::testing::Message() << "loop " << loop_ms << " ms"
                                              << (loop_first ? ", loop first" : ", poll first"));
            EXPECT_EQ(oc.s.trips, 1u);
            EXPECT_EQ(oc.s.last.source, (uint8_t)Source::Sustained);
            EXPECT_EQ(oc.s.last.at_ms, 1004u) << "5 ms of 14 A";
            EXPECT_FALSE(oc.s.implausible);
            EXPECT_GE(r.released_at, 1004u + kHoldOffMs);
            EXPECT_LT(r.released_at, 1004u + kHoldOffMs + loop_ms);
            EXPECT_EQ(r.high_ms_while_held, 0);
            EXPECT_EQ(oc.drops, 1);
            EXPECT_TRUE(oc.level);
        }
}

TEST(PyroFaultTripPin, AReadingStuckUnderTheLimitNoLongerChopsConsentEither) {
    // A failed INA230 or sense joint that reads 15 A from t = 1 s on: one
    // sustained trip, held to kMaxHoldMs, then consent stays up.
    for (uint32_t loop_ms : {1u, 2u, 5u, 10u})
        for (uint32_t phase = 0; phase < loop_ms; ++phase)
            for (bool loop_first : {true, false})
            {
                OcPin oc;
                const PinRun r = drive(oc, 4000, loop_ms, phase, loop_first,
                                  [](uint32_t t) -> int32_t { return t >= 1000 ? amps(15.0f) : amps(0.5f); });
                SCOPED_TRACE(::testing::Message() << "loop " << loop_ms << " ms, phase " << phase
                                                  << (loop_first ? ", loop first" : ", poll first"));
                EXPECT_EQ(oc.s.trips, 1u);
                EXPECT_TRUE(oc.s.implausible);
                EXPECT_GE(r.released_at, 1004u + kMaxHoldMs);
                EXPECT_LT(r.released_at, 1004u + kMaxHoldMs + loop_ms);
                EXPECT_EQ(r.high_ms_while_held, 0);
                EXPECT_EQ(r.drops_after_release, 0) << "consent chopped after the release";
                EXPECT_EQ(r.low_ms_after_release, 0);
                EXPECT_EQ(oc.drops, 1);
                EXPECT_TRUE(oc.level);
            }
}

// ---------------------------------------------------------------------------
// INA230 configuration
// ---------------------------------------------------------------------------

TEST(PyroFaultTripIna, GuardWheneverConsentIsUpWhateverTheRail) {
    EXPECT_EQ(inaConfig(true, true), InaConfig::Guard);
    EXPECT_EQ(inaConfig(true, false), InaConfig::Guard);
    EXPECT_EQ(inaConfig(false, true), InaConfig::RailOn);
    EXPECT_EQ(inaConfig(false, false), InaConfig::LowPower);
}

TEST(PyroFaultTripIna, ConfigWordsMatchTheDatasheetFields) {
    // AVG_1, 140 us bus, 140 us shunt, shunt+bus continuous.
    EXPECT_EQ(configWord(InaConfig::Guard), 0x0007u);
    // AVG_1, 332 us, 332 us, continuous: what ina230ConfigureForRailOn wrote.
    EXPECT_EQ(configWord(InaConfig::RailOn), 0x0097u);
    // AVG_1024, 332 us, 332 us, continuous: the low-power branch.
    EXPECT_EQ(configWord(InaConfig::LowPower), 0x0E97u);
}

// ---------------------------------------------------------------------------
// The alert pin, shared with #1409
// ---------------------------------------------------------------------------

TEST(PyroFaultTripAlert, SolOwnsThePinWhileConsentIsUp) {
    EXPECT_EQ(alertOwner(true, false), AlertOwner::Sol);
    EXPECT_EQ(alertOwner(true, true), AlertOwner::Sol) << "#1409's brownout waits for consent down";
}

TEST(PyroFaultTripAlert, BrownoutGetsThePinOnlyWhileConsentIsDown) {
    EXPECT_EQ(alertOwner(false, true), AlertOwner::Brownout);
    EXPECT_EQ(alertOwner(false, false), AlertOwner::None);
}

TEST(PyroFaultTripAlert, ConversionReadyStaysOffAWiredAlertPin) {
    // With CNVR on, ALERT asserts once per conversion: on a wired pin that is
    // a trip every 280 us. The Mantis V10: wired, no hardware trip.
    EXPECT_EQ(solMaskEnable(true, false), kMeSol);
    EXPECT_EQ(solMaskEnable(true, false) & kMeCnvr, 0u);
    // Unwired, no hardware trip: keep the CNVR bit the rail-on path has always run with.
    EXPECT_EQ(solMaskEnable(false, false), (uint16_t)(kMeSol | kMeCnvr));
    // Transparent, active low: LEN (bit 0) and APOL (bit 1) clear either way.
    EXPECT_EQ(solMaskEnable(true, false) & 0x3u, 0u);
    EXPECT_EQ(solMaskEnable(false, false) & 0x3u, 0u);
}

// ---------------------------------------------------------------------------
// ALERT driving the hardware arm trip (Beetle V3, Mantis V11)
// ---------------------------------------------------------------------------
// On these boards low on ALERT turns on Q15, and Q16 pulls U9's gate low. CNVR
// in the guard would hold U9 off while consent is up, so the board could not
// fire; no word the OC writes may carry it, in any state.

namespace {
// A model of the INA230's Mask/Enable register through the writes main.cpp
// makes: the boot path (setup_oc) and pyroFaultGuard(on / off).
struct MaskEnableReg
{
    uint16_t value   = 0;      // 0 at the part's power-on
    bool     read_ok = true;   // false: the boot path's read fails

    void boot(bool wired, bool trips)
    {
        const uint16_t now = read_ok ? value : 0;
        if (bootWritesMaskEnable(read_ok, trips)) value = bootMaskEnable(now, wired, trips);
    }
    void guard(bool on, bool wired, bool trips)
    {
        value = on ? solMaskEnable(wired, trips) : idleMaskEnable(wired, trips);
    }
};

// Register contents an earlier image or an earlier boot can leave behind: the
// INA230 is on the always-on rail and no boot resets it.
constexpr uint16_t kLeftovers[] = {
    0x0000,
    kMeCnvr,                          // any image's boot or idle word
    (uint16_t)(kMeSol | kMeCnvr),     // an image without the trip rule (out computer reset mid-guard)
    kMeSol,                           // a V10 image's guard
    0xFC03,                           // every function bit, LEN and APOL
    0xFFFF,
};
}   // namespace

TEST(PyroFaultTripArmTrip, NoWordCarriesCnvrWhereAlertDrivesTheTrip) {
    for (bool wired : {false, true})   // Beetle V3: not to an S3; Mantis V11: also to GPIO18
    {
        SCOPED_TRACE(wired ? "ALERT also on an S3 pin" : "ALERT on no S3 pin");
        for (bool guard : {false, true})
            EXPECT_FALSE(cnvrAllowed(guard, wired, true));
        EXPECT_EQ(solMaskEnable(wired, true) & kMeCnvr, 0u);
        EXPECT_EQ(idleMaskEnable(wired, true) & kMeCnvr, 0u);
        for (uint16_t now : kLeftovers)
            EXPECT_EQ(bootMaskEnable(now, wired, true) & kMeCnvr, 0u) << "register held 0x"
                                                                        << std::hex << now;
    }
}

TEST(PyroFaultTripArmTrip, TheGuardStillArmsSolAndNothingElse) {
    // The hardware trip is SOL on the pin; it must stay armed while consent is up.
    EXPECT_EQ(solMaskEnable(false, true), kMeSol);
    EXPECT_EQ(solMaskEnable(true, true), kMeSol);
    // Transparent, active low: the trip releases on its own once the current
    // has gone, and a low pin is what turns Q15 on.
    EXPECT_EQ(solMaskEnable(false, true) & 0x3u, 0u);
    EXPECT_EQ(solMaskEnable(true, true) & 0x3u, 0u);
}

TEST(PyroFaultTripArmTrip, OutsideTheGuardNothingIsOnThePin) {
    EXPECT_EQ(idleMaskEnable(false, true), 0u);
    EXPECT_EQ(idleMaskEnable(true, true), 0u);
}

TEST(PyroFaultTripArmTrip, BootClearsWhateverTheRegisterHeld) {
    // An older image's CNVR, or the SOL of a guard an out computer reset
    // interrupted: the whole word is written, and it is empty.
    for (bool wired : {false, true})
        for (uint16_t now : kLeftovers)
            EXPECT_EQ(bootMaskEnable(now, wired, true), 0u);
    // Even when the read before it fails: the word does not depend on it.
    EXPECT_TRUE(bootWritesMaskEnable(false, true));
    EXPECT_TRUE(bootWritesMaskEnable(true, true));
}

TEST(PyroFaultTripArmTrip, NoStateOfTheRegisterEverHoldsCnvr) {
    // Boot, arm, stand down, arm again, an out computer reset mid-guard, and a
    // boot whose read fails: the register never holds CNVR.
    for (bool wired : {false, true})
        for (uint16_t left : kLeftovers)
            for (bool read_ok : {true, false})
            {
                SCOPED_TRACE(::testing::Message() << "wired " << wired << ", left 0x" << std::hex
                                                  << left << ", read_ok " << read_ok);
                MaskEnableReg reg;
                reg.value   = left;
                reg.read_ok = read_ok;
                reg.boot(wired, true);
                EXPECT_EQ(reg.value & kMeCnvr, 0u);
                for (bool on : {true, false, true})
                {
                    reg.guard(on, wired, true);
                    EXPECT_EQ(reg.value & kMeCnvr, 0u);
                    EXPECT_EQ((reg.value & kMeSol) != 0, on) << "SOL armed exactly while consent is up";
                }
                reg.read_ok = true;
                reg.boot(wired, true);   // the out computer resets with the guard up
                EXPECT_EQ(reg.value, 0u);
            }
}

TEST(PyroFaultTripArmTrip, BoardsWithoutTheTripWriteWhatTheyAlwaysHave) {
    // The Mantis V10 (ALERT on GPIO18, no hardware trip), and an open ALERT,
    // which no board with a consent stage has any more: the words main.cpp wrote before the flag existed.
    for (bool wired : {false, true})
    {
        SCOPED_TRACE(wired ? "Mantis V10" : "open ALERT");
        // Guard down: kMeCnvr, as pyroFaultGuard(false) always wrote.
        EXPECT_EQ(idleMaskEnable(wired, false), kMeCnvr);
        // Boot: TR_INA230::enableConversionReadyAlert(true) — CNVR OR'd into
        // what was read, and no write when the read fails.
        for (uint16_t now : kLeftovers)
            EXPECT_EQ(bootMaskEnable(now, wired, false), (uint16_t)(now | kMeCnvr));
        EXPECT_FALSE(bootWritesMaskEnable(false, false));
        EXPECT_TRUE(bootWritesMaskEnable(true, false));
    }
    EXPECT_EQ(solMaskEnable(false, false), (uint16_t)(kMeSol | kMeCnvr));   // open ALERT
    EXPECT_EQ(solMaskEnable(true, false), kMeSol);                          // V10

    // The open ALERT's whole sequence, from power-on.
    MaskEnableReg open;
    open.boot(false, false);
    EXPECT_EQ(open.value, kMeCnvr);
    open.guard(true, false, false);
    EXPECT_EQ(open.value, (uint16_t)(kMeSol | kMeCnvr));
    open.guard(false, false, false);
    EXPECT_EQ(open.value, kMeCnvr);
}

// ---------------------------------------------------------------------------
// Air start and staging: the tiers stand down (owner rule 2026-12-02)
// ---------------------------------------------------------------------------
//
// An air start's igniters light together. Two J-Tek e-matches and the board
// draw 11-25 A (modeled), inside both tiers, so while the FC's snapshot
// records an ascent channel as started the tiers do not count. The 30 A limit
// does.

namespace {
// n polls of `a` amps from t0, 1 ms apart, with the lift's verdict each poll.
OverLimit pollLifted(State& s, Reading& latest, AscentLift& l, float a, int n, uint32_t t0)
{
    bool edge = false;
    OverLimit r;
    for (int i = 0; i < n; ++i)
    {
        const uint32_t t = t0 + (uint32_t)i;
        r = pollShunt(s, latest, edge, true, amps(a), t, kFlight, !tiersLifted(l, t));
    }
    return r;
}
constexpr uint8_t kCh1 = 1u << 0, kCh2 = 1u << 1, kCh3 = 1u << 2, kCh4 = 1u << 3;
}  // namespace

TEST(PyroFaultTripAscentLift, AnAirStartPairFiresThroughWithTheTiersDown) {
    // Channels 1 and 2 started (the #1760 snapshot, before the FETs turn on):
    // 10 ms settle, then 200 ms of a pair at 14 A plus 5.5 A of board.
    State s; Reading latest; AscentLift l;
    EXPECT_EQ(ascentSnapshot(l, kCh1 | kCh2, kCh3 | kCh4, 1000), kCh1 | kCh2);
    pollLifted(s, latest, l, 1.5f, 10, 1000);
    pollLifted(s, latest, l, 19.5f, 200, 1010);
    EXPECT_EQ(s.trips, 0u) << "the tiers would have cut it at 1011";
    EXPECT_FALSE(s.holding);
}

TEST(PyroFaultTripAscentLift, WithoutTheLiftThePairIsCut) {
    State s; Reading latest; AscentLift l;
    pollLifted(s, latest, l, 19.5f, 200, 1010);
    EXPECT_EQ(s.trips, 1u);
    EXPECT_EQ(s.last.source, (uint8_t)Source::Sustained);
    EXPECT_EQ(s.last.at_ms, 1011u);
}

TEST(PyroFaultTripAscentLift, TheLimitStillTripsAHardShort) {
    State s; Reading latest; AscentLift l;
    ascentSnapshot(l, kCh1, 0, 1000);
    const OverLimit r = pollLifted(s, latest, l, 35.0f, 1, 1012);
    EXPECT_TRUE(r.started);
    EXPECT_TRUE(r.drop_pin);
    EXPECT_EQ(s.last.source, (uint8_t)Source::Poll);
}

TEST(PyroFaultTripAscentLift, TheLiftEndsAfterItsWindow) {
    // An FC that reports the channel started for ever, or a lost snapshot:
    // the tiers are back kAscentLiftMs after the lift began.
    State s; Reading latest; AscentLift l;
    ascentSnapshot(l, kCh1, 0, 1000);
    AscentLift probe = l;   // tiersLifted() clears a lift past its window
    EXPECT_TRUE(tiersLifted(probe, 1000 + kAscentLiftMs - 1));
    EXPECT_FALSE(tiersLifted(probe, 1000 + kAscentLiftMs));
    pollLifted(s, latest, l, 14.0f, (int)kAscentLiftMs, 1000);
    EXPECT_EQ(s.trips, 0u);
    pollLifted(s, latest, l, 14.0f, 5, 1000 + kAscentLiftMs);
    EXPECT_EQ(s.trips, 1u) << "a 14 A short past the window is cut on the 5th poll";
    EXPECT_EQ(s.last.at_ms, 1000 + kAscentLiftMs + 4);
}

TEST(PyroFaultTripAscentLift, LaterSnapshotsOfTheSameChannelDoNotExtendIt) {
    AscentLift l;
    EXPECT_EQ(ascentSnapshot(l, kCh1, kCh2 | kCh3 | kCh4, 1000), kCh1);
    for (uint32_t t = 1100; t < 2000; t += 100)
        EXPECT_EQ(ascentSnapshot(l, kCh1, kCh2 | kCh3 | kCh4, t), 0u);
    EXPECT_FALSE(tiersLifted(l, 1000 + kAscentLiftMs));
}

TEST(PyroFaultTripAscentLift, ItEndsOnTheFirstSnapshotWithNoAscentChannelStarted) {
    AscentLift l;
    ascentSnapshot(l, kCh1 | kCh2, 0, 1000);
    EXPECT_TRUE(tiersLifted(l, 1100));
    ascentSnapshot(l, 0, 0, 1230);   // the pair reads fired
    EXPECT_FALSE(tiersLifted(l, 1231));
}

TEST(PyroFaultTripAscentLift, TheNextGroupGetsItsOwnLift) {
    // Opposing pairs: channels 1+3, then 2+4 470 ms later.
    AscentLift l;
    ascentSnapshot(l, kCh1 | kCh3, kCh2 | kCh4, 1000);
    ascentSnapshot(l, 0, kCh2 | kCh4, 1300);
    EXPECT_FALSE(tiersLifted(l, 1301));
    EXPECT_EQ(ascentSnapshot(l, kCh2 | kCh4, 0, 1470), kCh2 | kCh4);
    EXPECT_TRUE(tiersLifted(l, 1471));
}

TEST(PyroFaultTripAscentLift, AChannelGetsItsLiftBackOnlyWhenItReadsNotStarted) {
    // The next flight (or the bench's sim before it) starts every channel at 0.
    AscentLift l;
    ascentSnapshot(l, kCh1, 0, 1000);
    ascentSnapshot(l, 0, 0, 1300);                      // fired
    EXPECT_EQ(ascentSnapshot(l, kCh1, 0, 1400), 0u);    // started again, same flight: no
    EXPECT_FALSE(tiersLifted(l, 1401));
    ascentSnapshot(l, 0, kCh1, 60000);                  // a new flight
    EXPECT_EQ(ascentSnapshot(l, kCh1, 0, 61000), kCh1);
    EXPECT_TRUE(tiersLifted(l, 61001));
}

TEST(PyroFaultTripAscentLift, NoRunCountsThroughTheLift) {
    // Four polls at 12 A before the lift, then the lift: the run does not
    // resume after it, so one 12 A poll past the window trips nothing.
    State s; Reading latest; AscentLift l;
    pollLifted(s, latest, l, 12.0f, 4, 1000);
    ascentSnapshot(l, kCh1, 0, 1004);
    pollLifted(s, latest, l, 12.0f, 10, 1004);
    ascentSnapshot(l, 0, 0, 1014);
    EXPECT_FALSE(pollLifted(s, latest, l, 12.0f, 1, 1015).started);
    EXPECT_EQ(s.trips, 0u);
}

TEST(PyroFaultTripAscentLift, ItIsWrapSafe) {
    AscentLift l;
    ascentSnapshot(l, kCh1, 0, 0xFFFFFFFFu - 100u);
    EXPECT_TRUE(tiersLifted(l, 200u));                  // 301 ms on
    EXPECT_FALSE(tiersLifted(l, kAscentLiftMs - 101u)); // 400 ms on
}

TEST(PyroFaultTripAscentLift, ARecoverySnapshotNeverLifts) {
    // started holds ascent channels only; a drogue in its pulse is not one.
    AscentLift l;
    EXPECT_EQ(ascentSnapshot(l, 0, kCh2 | kCh3 | kCh4, 1000), 0u);
    EXPECT_FALSE(tiersLifted(l, 1001));
}

// ---------------------------------------------------------------------------
// Coinciding triggers (the concurrency warning until 2026-12-02)
// ---------------------------------------------------------------------------

TEST(PyroFaultTripConcurrency, NothingEnabledIsZero) {
    const ChannelCfg c[4] = {};
    EXPECT_EQ(maxConcurrentChannels(c), 0u);
}

TEST(PyroFaultTripConcurrency, DrogueAndMainAreOne) {
    const ChannelCfg c[4] = { ch(true, kModeTime, 1.0f), ch(true, kModeAltitude, 150.0f),
                              ch(false, 0, 0.0f), ch(false, 0, 0.0f) };
    EXPECT_EQ(maxConcurrentChannels(c), 1u);
    EXPECT_FALSE(concurrencyWarning(maxConcurrentChannels(c)));
}

TEST(PyroFaultTripConcurrency, RedundantPairIsTwoAndCleared) {
    const ChannelCfg c[4] = { ch(true, kModeTime, 1.0f), ch(true, kModeTime, 1.0f),
                              ch(true, kModeAltitude, 150.0f), ch(true, kModeAltitude, 150.0f) };
    EXPECT_EQ(maxConcurrentChannels(c), 2u);
    EXPECT_FALSE(concurrencyWarning(maxConcurrentChannels(c)));
}

TEST(PyroFaultTripConcurrency, ThreeOnOneTriggerAreCountedButNoLongerWarned) {
    // Until 2026-12-02 this was the warning's case. The FC now fires the three
    // recovery channels in turn, so nothing is ever in Firing with another:
    // telemetry's "pfo" reads 0 and the console only notes the delay.
    const ChannelCfg c[4] = { ch(true, kModeTime, 2.0f), ch(true, kModeTime, 2.0f),
                              ch(true, kModeTime, 2.0f), ch(true, kModeAltitude, 150.0f) };
    EXPECT_EQ(maxConcurrentChannels(c), 3u);
    EXPECT_FALSE(concurrencyWarning(maxConcurrentChannels(c)));
    for (uint8_t n = 0; n <= 4; ++n) EXPECT_FALSE(concurrencyWarning(n));
}

TEST(PyroFaultTripConcurrency, QueuedChannelsFireSettlePulseAndGapApart) {
    EXPECT_EQ(queuedDelayMs(0), 0u);
    EXPECT_EQ(queuedDelayMs(1), 0u);
    EXPECT_EQ(queuedDelayMs(2), kFcArmSettleMs + kFcFireMs + kFcPulseGapMs);
    EXPECT_EQ(queuedDelayMs(2), 470u);
    EXPECT_EQ(queuedDelayMs(4), 3u * 470u);
}

TEST(PyroFaultTripConcurrency, AllFourOnOneAltitudeIsFour) {
    const ChannelCfg c[4] = { ch(true, kModeAltitude, 200.0f), ch(true, kModeAltitude, 200.0f),
                              ch(true, kModeAltitude, 200.0f), ch(true, kModeAltitude, 200.0f) };
    EXPECT_EQ(maxConcurrentChannels(c), 4u);
}

TEST(PyroFaultTripConcurrency, NearbyTimesOverlapButSpreadOnesDoNot) {
    // Starts 0.1 s apart: the first pulse is still on when the next begins.
    const ChannelCfg near[4] = { ch(true, kModeTime, 1.0f), ch(true, kModeTime, 1.1f),
                                 ch(true, kModeTime, 1.2f), ch(false, 0, 0.0f) };
    EXPECT_EQ(maxConcurrentChannels(near), 3u);
    // 0.25 s apart: each pulse (0.21 s) is over before the next starts.
    const ChannelCfg spread[4] = { ch(true, kModeTime, 1.0f), ch(true, kModeTime, 1.25f),
                                   ch(true, kModeTime, 1.5f), ch(false, 0, 0.0f) };
    EXPECT_EQ(maxConcurrentChannels(spread), 1u);
}

TEST(PyroFaultTripConcurrency, WindowIsCountedFromEachStartNotPairwiseChained) {
    // 1.0, 1.2, 1.4: neighbours overlap, but 1.0 and 1.4 do not, so at most
    // two pulses are on at once.
    const ChannelCfg c[4] = { ch(true, kModeTime, 1.0f), ch(true, kModeTime, 1.2f),
                              ch(true, kModeTime, 1.4f), ch(false, 0, 0.0f) };
    EXPECT_EQ(maxConcurrentChannels(c), 2u);
}

TEST(PyroFaultTripConcurrency, MixedModesAreNotCounted) {
    const ChannelCfg c[4] = { ch(true, kModeTime, 1.0f), ch(true, kModeTime, 1.0f),
                              ch(true, kModeAltitude, 1.0f), ch(false, 0, 0.0f) };
    EXPECT_EQ(maxConcurrentChannels(c), 2u);
}

TEST(PyroFaultTripConcurrency, AscentChannelsAreNotCountedAsRecoveryCoincidences) {
    const ChannelCfg c[4] = { ch(true, kModeLaunch, 1.0f), ch(true, kModeLaunch, 1.0f),
                              ch(true, kModeBurnout, 1.0f), ch(true, kModeTime, 1.0f) };
    EXPECT_EQ(maxConcurrentChannels(c), 1u);
}

TEST(PyroFaultTripConcurrency, AscentChannelsOnOneTriggerAreCounted) {
    const ChannelCfg pair[4] = { ch(true, kModeLaunch, 1.5f), ch(true, kModeLaunch, 1.5f),
                                 ch(true, kModeTime, 1.0f), ch(true, kModeAltitude, 150.0f) };
    EXPECT_EQ(maxAscentTogether(pair), 2u);
    const ChannelCfg three[4] = { ch(true, kModeBurnout, 0.5f), ch(true, kModeBurnout, 0.5f),
                                  ch(true, kModeBurnout, 0.5f), ch(true, kModeTime, 1.0f) };
    EXPECT_EQ(maxAscentTogether(three), 3u);
    const ChannelCfg mixed[4] = { ch(true, kModeLaunch, 1.5f), ch(true, kModeBurnout, 1.5f),
                                  ch(false, kModeLaunch, 1.5f), ch(true, kModeTime, 1.5f) };
    EXPECT_EQ(maxAscentTogether(mixed), 1u) << "another mode, a disabled channel, a recovery one";
    const ChannelCfg none[4] = {};
    EXPECT_EQ(maxAscentTogether(none), 0u);
}

TEST(PyroFaultTripConcurrency, AscentGroupsSetCloserThanTheSpacingAreNoted) {
    EXPECT_FLOAT_EQ(kGroupSpacingS, 0.47f);
    const ChannelCfg close[4] = { ch(true, kModeBurnout, 1.0f), ch(true, kModeBurnout, 1.2f),
                                  ch(true, kModeBurnout, 1.0f), ch(true, kModeBurnout, 1.2f) };
    EXPECT_TRUE(ascentGroupsTooClose(close));
    const ChannelCfg nearly[4] = { ch(true, kModeLaunch, 2.0f), ch(true, kModeLaunch, 2.01f),
                                   ch(false, 0, 0.0f), ch(false, 0, 0.0f) };
    EXPECT_TRUE(ascentGroupsTooClose(nearly)) << "10 ms apart is two groups, 470 ms apart";
    const ChannelCfg apart[4] = { ch(true, kModeBurnout, 1.0f), ch(true, kModeBurnout, 1.5f),
                                  ch(true, kModeBurnout, 1.0f), ch(true, kModeBurnout, 1.5f) };
    EXPECT_FALSE(ascentGroupsTooClose(apart));
    const ChannelCfg one[4] = { ch(true, kModeLaunch, 2.0f), ch(true, kModeLaunch, 2.0f),
                                ch(true, kModeBurnout, 2.1f), ch(true, kModeTime, 2.1f) };
    EXPECT_FALSE(ascentGroupsTooClose(one)) << "one trigger; another mode; a recovery channel";
}

TEST(PyroFaultTripConcurrency, DisabledChannelsAreNotCounted) {
    const ChannelCfg c[4] = { ch(true, kModeTime, 1.0f), ch(false, kModeTime, 1.0f),
                              ch(false, kModeTime, 1.0f), ch(true, kModeTime, 1.0f) };
    EXPECT_EQ(maxConcurrentChannels(c), 2u);
}
