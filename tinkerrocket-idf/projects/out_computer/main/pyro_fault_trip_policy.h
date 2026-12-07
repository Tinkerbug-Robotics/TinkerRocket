#pragma once

#include <stdint.h>

// #1553: drop arm consent when the pack current says an e-match or its harness
// has shorted mid-pulse.
//
// Both the Tinker-Mantis V10 and the Tinker-Beetle fire straight from the
// pack, and nothing in the fire loop limits current: J8 -> Q11 -> R72 (the
// 2 mOhm INA230 shunt) -> VBAT_CON -> channel FET -> J2 -> e-match -> PYRO_GND
// -> U9 -> GND. On a stiff pack a short during the 200 ms pulse is roughly
// 73-130 mOhm of loop, 60-115 A, against a 6.5-9.6 A normal fire. That is past
// the single-pulse IDM of Q11 (-66 A) and the channel FET (-70 A), and Q11 and
// R72 carry the whole board's supply: if either fails open, every later
// channel, the main included, is lost (layout review 2026-09-29, item D1). A
// shorted harness reads like a good e-match on the continuity sense, so
// nothing warns beforehand. The fuse is hardware (#1554); this is the firmware
// half, and it works on the boards as drawn.
//
// On a real 2S pack most shorts do NOT reach 30 A (Beetle V3 review,
// hardware/tinker-beetle/design-review-2026-12-01.md, items 1 and 21;
// modeled). U9's gate is fed from VBAT_CON, so in a short its drive sags with
// the pack and U9 limits the current itself: 76-82 of 108 modeled hard shorts
// settle at 11-30 A for the whole pulse, and the Mantis V10's 11-21 flight
// log puts its pack (about 0.19 Ohm) in that band. Partial shorts of
// 0.1-0.6 Ohm run 7.5-29 A with U9 fully on. Neither reaches the 30 A limit,
// and Q11 then cooks for 200 ms. So the poll also trips on SUSTAINED current
// (the sustained tiers below): 18 A on 2 consecutive polls, or 11 A on 5.
// On the Beetle V3 a hardware desaturation latch (R151) turns U9 off within
// microseconds once U9 leaves full enhancement; the tiers are the half it
// cannot see, the shorts U9 carries fully on. The Mantis V11 has the same
// latch (#1882). On the V10, which has no latch, the tiers are all there is
// below 30 A.
//
// The OC already owns both ends. It reads the INA230 on R72, and U9 conducts
// only while OC_ARM_EN is high (arm_consent_policy.h), so dropping consent
// opens the fire loop whatever the FC is doing. While consent is up the INA230
// runs its fastest configuration with the shunt over-limit (SOL) alert armed:
//
//   - Mantis V10: INA_ALERT drives an S3 pin, and its falling edge drops
//     OC_ARM_EN from the ISR. Latency is one or two 140 us conversions plus
//     the ISR, then U9's gate discharge through R22 (100 k, 0.2-0.5 ms in its
//     linear region; a smaller R22 is part of #1554).
//   - Beetle V2: U23's ALERT pin is not connected, so a task polls the shunt
//     register every tick (1 ms) while consent is up. Slower; the next Beetle
//     revision routes ALERT (#1554).
//   - Beetle V3 and Mantis V11 (-DTR_BEETLE_V3, -DTR_MANTIS_V11; the V11's
//     hardware is #1882): ALERT also trips the arm in hardware. Low on
//     INA_ALERT turns on Q15, and Q16 pulls U9's gate low, whatever either
//     processor is doing. The Beetle V3's ALERT reaches no S3 pin (R150 pulls
//     it up), so its firmware half is still the poll; the Mantis V11's still
//     reaches GPIO18, so its ISR stays as on the V10. On these boards anything
//     the INA230 puts on ALERT holds U9 off: see "Mask/Enable" below, and
//     INA_ALERT_DRIVES_ARM_TRIP in the board headers.
//
// After a trip consent stays low for kHoldOffMs, which outlasts the FC's
// settle + pulse on the shorted channel. The FC then marks that channel Done
// and never retries it, so re-arming cannot fire into the same short; it can
// only let a later channel (the main) fire. The trip does not re-arm while
// the pack still reads at or over the sustained floor (kSustainLowA) -- for
// kMaxHoldMs at most (V10 pre-flight review, 2026-11-18). Past the hold-off U9
// has been open for longer than any fire loop could carry current through it,
// so such a reading is not the fire loop: a bad shunt, its sense traces or the
// INA230, or a fault consent cannot open. Holding consent low against it
// protects nothing and vetoes every later deployment, the main's included. So
// the trip lets go, and the poll stops tripping on such a reading until one
// under the floor says the measurement is the pack's again
// (State::implausible). The floor, not the 30 A limit: a reading of 11-30 A
// left alone at release would only start a sustained trip a few polls later,
// chopping consent through every later deployment (#1757's failure again).
//
// ### The threshold, and what it costs (owner decision, 2026-10-04) ###
// 30 A, below the INA230's 40.96 A clip at R72 = 2 mOhm, so a short that
// clips always trips. Worst-case legitimate draw is N x 9.6 A + ~5 A of servo,
// camera and logic: 2 channels ~24 A clears 30 A, 3 channels ~34 A does NOT.
//
// ### One group at a time; air starts together (2026-12-02) ###
// Until 2026-12-02 the FC moved every channel whose trigger was met on the
// same pass to Firing together, so two channels with the same apogee delay
// fired as a pair, and the OC warned when a config could put 3 or more in
// Firing at once. The sustained tiers make most deployment pairs a fault (two
// e-matches and the board usually draw 11 A or more), and on the Beetle V3 a
// short the latch cuts takes any channel that overlaps it. So the FC now fires
// its channels in groups, one at a time, the next group's settle at least
// kFcPulseGapMs after the last pulse ended (flight_computer
// pyro_sequence_policy.h; config.h PYRO_PULSE_GAP_MS, pinned by the tests). A
// recovery channel is a group of its own. Ascent channels (staging, air start)
// met on one pass are one group and fire together, because an air start is
// never staggered (owner rule, 2026-12-02); for their pulse the sustained
// tiers stand down ("Air start and staging" below). The warning has nothing
// left to warn about: concurrencyWarning() is false for every config, so
// telemetry's "pfo" reads 0. The console notes what the config implies
// (maxConcurrentChannels(), maxAscentTogether(), ascentGroupsTooClose()).
//
// ### A missing measurement never holds consent low ###
// The trip is protection layered on the arm, not part of it. An INA230 that is
// absent, or stops answering, leaves consent exactly where
// arm_consent_policy.h puts it: losing a deployment to a dead current monitor
// is worse than the fault this guards against. For the same reason a trip
// re-arms on time when the reading after it is unavailable.
//
// ### The alert pin is shared with #1409 ###
// The INA230 runs one alert function at a time. #1409 plans a brownout warning
// on the same INA_ALERT pin; while consent is up SOL owns it, and #1409's
// function may run only while consent is down (alertOwner()). Where the pin
// drives the arm trip that rule is also what makes #1409 harmless: its alert
// holds U9 off, which only matters with consent up.
//
// Pure so the decision table is host-testable (test_pyro_fault_trip_policy).
// main.cpp owns the pin, the INA230 and the task that polls it; what the poll
// does to the pin is pollShunt() below, so that is host-tested too.

namespace PyroFaultTrip {

// ---- Scale ------------------------------------------------------------------

// INA230 shunt-voltage register: 2.5 uV per count, +/-32767 counts
// (+/-81.92 mV). R72 = 2 mOhm, so 800 counts per amp and +/-40.96 A full scale.
inline constexpr uint32_t kShuntMicroOhm     = 2000;
inline constexpr uint32_t kShuntNanoVPerLsb  = 2500;
inline constexpr int32_t  kCountsPerAmp      =
    (int32_t)(kShuntMicroOhm * 1000U / kShuntNanoVPerLsb);
static_assert(kCountsPerAmp == 800, "R72 = 2 mOhm at 2.5 uV/count is 800 counts/A");

inline constexpr int32_t  kTripThresholdA    = 30;
inline constexpr int16_t  kTripLimitCounts   = (int16_t)(kTripThresholdA * kCountsPerAmp);
static_assert(kTripLimitCounts == 24000, "30 A at 800 counts/A");
static_assert(kTripLimitCounts < 32767,
              "the limit must sit below the clip, or a hard short (which clips) never trips");

// What a legitimate pulse can draw: the bench's worst e-match (6.5-9.6 A at
// 8.4 V) and the rest of the board with consent up.
inline constexpr int32_t  kChannelDrawMilliA = 9600;
inline constexpr int32_t  kBoardDrawMilliA   = 5000;
// The most channels the 30 A limit alone would cover firing at once (the FC
// no longer fires two at once; the sustained tiers would cut a pair).
inline constexpr uint8_t  kMaxConcurrentChannels = 2;
static_assert(kMaxConcurrentChannels * kChannelDrawMilliA + kBoardDrawMilliA
                  < kTripThresholdA * 1000,
              "the threshold must clear kMaxConcurrentChannels firing together");
static_assert((kMaxConcurrentChannels + 1) * kChannelDrawMilliA + kBoardDrawMilliA
                  >= kTripThresholdA * 1000,
              "kMaxConcurrentChannels is understated: the threshold clears one more");

// ---- Sustained current (design-review-2026-12-01, items 1 and 21) -------------
//
// Drop consent when the shunt reads kSustainHighA or more on kSustainHighPolls
// consecutive polls, or kSustainLowA or more on kSustainLowPolls. Absolute
// current, not a rise over the board's draw: a rule over a pre-fire baseline
// left 15-21 modeled faults uncut at 5 A of board draw, with Q11 at 175-215 C.
// The 11 A tier alone leaves Q11 at 153-156 C from an 85 C start; the 18 A
// tier cuts the hotter faults sooner. Modeled with the Beetle V3's latch:
// U9 at or below 119 C, Q11 at or below 143 C, the channel FET at or below
// 107 C over 756 shorts, 648 welded e-matches and a mistaken 3S pack.
//
// What it costs a legitimate fire (one recovery channel at a time, see the
// header; an ascent pulse has the tiers down, "Air start and staging"). A J-Tek
// e-match is 1.0 Ohm mean, SD 0.09 Ohm, all-fire energy 4 mJ (datasheet). On a
// 2S pack the model never lost a single e-match of 0.6 Ohm or more; the tiers
// cut loads of 0.4-0.6 Ohm at about 4.6 ms (51 of 252 legit loads at 1.5 A of
// board draw), and a single 0.4-0.5 Ohm igniter on a soft pack (0.30-0.35 Ohm)
// can be lost (modeled: 1 to 6 of 72 cases). Low-resistance motor igniters, and
// two e-matches in parallel on one channel, are the loads at risk on a
// DEPLOYMENT channel, so the manual has to forbid parallel e-matches there. An
// ascent channel's pulse has the tiers down (below), so an air start may put
// two igniters on one channel. The Mantis V10 drew 1.3 A median and
// 5.5 A at most through the 11-21 flight, servos included (measured, 10 ms
// samples), so the board alone stays well under 11 A. A failed read breaks a
// run, like a reading under the tier: a missing measurement never holds
// consent low.
inline constexpr int32_t  kSustainHighA      = 18;
inline constexpr uint8_t  kSustainHighPolls  = 2;
inline constexpr int32_t  kSustainLowA       = 11;
inline constexpr uint8_t  kSustainLowPolls   = 5;
inline constexpr int16_t  kSustainHighCounts = (int16_t)(kSustainHighA * kCountsPerAmp);
inline constexpr int16_t  kSustainLowCounts  = (int16_t)(kSustainLowA * kCountsPerAmp);
static_assert(kSustainHighCounts == 14400 && kSustainLowCounts == 8800, "800 counts/A");
static_assert(kSustainLowA < kSustainHighA && kSustainHighA < kTripThresholdA,
              "the tiers sit under the instant limit, the high tier the quicker");
static_assert(kSustainHighPolls < kSustainLowPolls, "the higher current is cut sooner");
static_assert(kChannelDrawMilliA < kSustainLowA * 1000,
              "one e-match at the bench's worst draw must sit under the low tier on its own");

// ---- Timing -----------------------------------------------------------------

// The FC's fire timing (flight_computer/main/config.h). test_pyro_fault_trip_
// policy pins these against that header, so a change there fails the build of
// the tests rather than shortening the hold-off silently.
inline constexpr uint32_t kFcArmSettleMs = 10;    // PYRO_ARM_SETTLE_MS
inline constexpr uint32_t kFcFireMs      = 200;   // PYRO_FIRE_DURATION_MS
// Consent stays low this long after a trip: the shorted channel's whole
// settle + pulse, wherever in it the trip landed, plus margin for the FC's
// loop and the OC's.
inline constexpr uint32_t kHoldOffMs     = kFcArmSettleMs + kFcFireMs + 40;
static_assert(kHoldOffMs == 250, "the issue's ~250 ms");
// The longest a reading still over the floor keeps consent low (file header).
inline constexpr uint32_t kMaxHoldMs     = 2 * kHoldOffMs;
// The FC starts no pulse sooner than this after the last one ended
// (PYRO_PULSE_GAP_MS; pinned by test_pyro_fault_trip_policy). A trip lands
// during a pulse at the latest, so its hold-off is over before the next pulse:
// trip at the pulse's end at the latest, + kHoldOffMs, is under the gap.
inline constexpr uint32_t kFcPulseGapMs  = 260;
static_assert(kFcPulseGapMs > kHoldOffMs,
              "a pulse starting inside a trip's hold-off finds consent down and is lost");

// ---- Air start and staging: the tiers stand down (2026-12-02) -----------------
//
// An air start is never staggered (owner rule, 2026-12-02): its igniters light
// together, as ascent channels the FC fires as one group (flight_computer
// pyro_sequence_policy.h) or as two igniters on one channel. Two J-Tek
// e-matches at 8.4 V draw about 10.8-13.9 A, a pair at the low end of the
// spread about 19 A (modeled), and the board up to 5.5 A more (measured, V10
// 11-21 flight): inside both sustained tiers, which would cut the pair a few
// ms in. So while the FC's snapshot records an enabled ascent channel (time
// after launch or after burnout) as started, the sustained tiers do not
// count. The 30 A limit still trips, and on the Beetle V3 the latch still
// cuts a short that pulls U9 out of full enhancement; a short of 11-30 A that
// U9 carries fully on runs the pulse's 200 ms. That is the price of lighting
// the pair together; two igniters at once is the tested limit, and the manual
// says so (the firmware cannot count igniters).
//
// The FC sends that snapshot before the channel's FET turns on (#1760), so the
// tiers are down before its current flows. Each channel gets one lift of
// kAscentLiftMs at most, given back only when a snapshot records it as not
// started (the next flight): a snapshot stuck on "started", or an FC that
// keeps reporting one, cannot keep the tiers down. The lift ends early on the
// first snapshot with no enabled ascent channel started. If the snapshot never
// comes (a stalled link: the FC fires anyway kFcMaxPulseWaitMs into its
// settle) the tiers stay up and can cut the pair.

// FlightSnapshotData pyroN_fired: the channel is in its settle or pulse
// (flight_computer pyro_restore_policy.h kStarted; 0 = not started, 1 = fired).
inline constexpr uint8_t  kSnapNotStarted   = 0;
inline constexpr uint8_t  kSnapStarted      = 2;
// The longest the FC's settle waits for that snapshot (pyro_restore_policy.h
// kMaxPulseWaitMs). Both pinned by test_pyro_fault_trip_policy.
inline constexpr uint32_t kFcMaxPulseWaitMs = 150;
// From the snapshot to the pulse's end at the latest: the settle's longest
// wait, the pulse, and 50 ms for the two loops.
inline constexpr uint32_t kAscentLiftMs     = kFcMaxPulseWaitMs + kFcFireMs + 50;
static_assert(kAscentLiftMs == 400, "150 ms settle wait + 200 ms pulse + 50 ms");
static_assert(kAscentLiftMs < kFcArmSettleMs + kFcFireMs + kFcPulseGapMs,
              "a lift ends before the next group can start its pulse");

struct AscentLift
{
    uint8_t  given    = 0;       // channels whose lift has been used (bit i = channel i)
    bool     active   = false;   // the tiers are down
    uint32_t since_ms = 0;
};

// One snapshot from the FC. `started`: the enabled ascent channels it records
// as started; `not_started`: every channel it records as not started. Returns
// the channels whose lift starts with it, for the log.
inline uint8_t ascentSnapshot(AscentLift& l, uint8_t started, uint8_t not_started,
                              uint32_t now_ms)
{
    l.given &= (uint8_t)~not_started;
    const uint8_t fresh = (uint8_t)(started & ~l.given);
    if (fresh != 0)
    {
        l.given   |= fresh;
        l.active   = true;
        l.since_ms = now_ms;
    }
    else if (started == 0)
    {
        l.active = false;
    }
    return fresh;
}

// Are the sustained tiers down at now_ms? Wrap-safe: the window ends
// kAscentLiftMs after it began, and a lift past it is cleared.
inline bool tiersLifted(AscentLift& l, uint32_t now_ms)
{
    if (l.active && (uint32_t)(now_ms - l.since_ms) >= kAscentLiftMs) l.active = false;
    return l.active;
}

// ---- INA230 configuration -----------------------------------------------------

// Configuration register words (datasheet Table 7-4): AVG [11:9],
// VBUSCT [8:6], VSHCT [5:3], MODE [2:0]. Written whole with writeRegister.
//
//   Guard    — consent up: 1 sample, 140 us shunt + 140 us bus, continuous.
//              A fresh shunt sample every 280 us; the bus keeps converting so
//              telemetry keeps its pack voltage through a flight.
//   RailOn   — the #1485 rail-on config: 1 sample, 332 us + 332 us.
//   LowPower — rail off: 1024-sample averaging at 332 us + 332 us.
enum class InaConfig : uint8_t
{
    LowPower = 0,
    RailOn   = 1,
    Guard    = 2,
};

inline constexpr uint16_t kCfgGuard    = (0u << 9) | (0u << 6) | (0u << 3) | 0x7u;
inline constexpr uint16_t kCfgRailOn   = (0u << 9) | (2u << 6) | (2u << 3) | 0x7u;
inline constexpr uint16_t kCfgLowPower = (7u << 9) | (2u << 6) | (2u << 3) | 0x7u;

inline InaConfig inaConfig(bool consent_up, bool rail_on)
{
    if (consent_up) return InaConfig::Guard;   // whatever the rail is doing
    return rail_on ? InaConfig::RailOn : InaConfig::LowPower;
}

inline uint16_t configWord(InaConfig c)
{
    switch (c)
    {
    case InaConfig::Guard:  return kCfgGuard;
    case InaConfig::RailOn: return kCfgRailOn;
    default:                return kCfgLowPower;
    }
}

// ---- Alert pin ownership (shared with #1409) ----------------------------------

enum class AlertOwner : uint8_t
{
    None     = 0,
    Sol      = 1,   // this file: shunt over-limit, while consent is up
    Brownout = 2,   // #1409: its function, only while consent is down
};

inline AlertOwner alertOwner(bool consent_up, bool brownout_wanted)
{
    if (consent_up)      return AlertOwner::Sol;
    if (brownout_wanted) return AlertOwner::Brownout;
    return AlertOwner::None;
}

// Mask/Enable bits (datasheet Table 7-9).
inline constexpr uint16_t kMeSol  = 1u << 15;   // shunt over-limit
inline constexpr uint16_t kMeCnvr = 1u << 10;   // conversion ready on the ALERT pin

// ---- Mask/Enable --------------------------------------------------------------
//
// Two board facts decide what may go on the ALERT pin:
//   alert_pin_wired  — ALERT reaches an S3 input (INA_ALERT_PIN >= 0)
//   drives_arm_trip  — ALERT pulls U9's gate low in hardware
//                      (INA_ALERT_DRIVES_ARM_TRIP; Beetle V3, Mantis V11)
//
// CNVR also drives the ALERT pin, once per conversion: it asserts with CVRF
// and holds until the next Mask/Enable read (the 100 Hz CVRF read), so the pin
// sits low most of the time. Where the pin reaches an S3 it must be off while
// the guard runs, or every conversion reads as a trip. Where the pin drives the
// arm trip it must be off ALWAYS: in the guard it would hold U9 off while
// consent is up, so the board could not fire, and outside it there is nothing
// to gain from it. Every other board keeps CNVR where it has always run, at
// boot and outside the guard on all of them, and in the guard on the Beetle V2.
//
// The CVRF flag (bit 3) that readINA230Power polls does not depend on CNVR
// (datasheet: CVRF is set after every conversion; CNVR only routes it to the
// pin). The V10's guard already reads it at 100 Hz with CNVR off.
//
// Transparent alert (LEN = 0): the pin follows each conversion, so it releases
// on its own once consent is down and the current has gone, and the 100 Hz
// Mask/Enable read for CVRF cannot clear a trip by reading it.

// May CNVR go on the pin? In the guard (consent up) or outside it.
inline bool cnvrAllowed(bool guard, bool alert_pin_wired, bool drives_arm_trip)
{
    if (drives_arm_trip) return false;   // never: the pin holds U9 off
    return guard ? !alert_pin_wired : true;
}

// The word the guard writes as it arms: SOL, plus CNVR where allowed.
inline uint16_t solMaskEnable(bool alert_pin_wired, bool drives_arm_trip)
{
    return cnvrAllowed(true, alert_pin_wired, drives_arm_trip)
               ? (uint16_t)(kMeSol | kMeCnvr) : kMeSol;
}

// The word the guard writes as it stands down: CNVR where allowed, else nothing
// on the pin. #1409's function, when it exists, takes the pin from here.
inline uint16_t idleMaskEnable(bool alert_pin_wired, bool drives_arm_trip)
{
    return cnvrAllowed(false, alert_pin_wired, drives_arm_trip) ? kMeCnvr : (uint16_t)0;
}

// The word the boot path writes, from the register as read (`now`; 0 when the
// read failed). The INA230 sits on the always-on rail and no boot resets it,
// so the register holds whatever the last image left. A board whose pin drives
// the arm trip gets the whole word, written even when the read failed: nothing
// on the pin until the guard arms SOL, so a CNVR an older image left, or a SOL
// an out computer reset mid-guard left, is cleared. Every other board adds
// CNVR to what is there, which is what TR_INA230::enableConversionReadyAlert
// has always done.
inline uint16_t bootMaskEnable(uint16_t now, bool alert_pin_wired, bool drives_arm_trip)
{
    if (drives_arm_trip) return idleMaskEnable(alert_pin_wired, true);
    return (uint16_t)(now | kMeCnvr);
}

// Does the boot path write at all? Only on a successful read, as before, except
// where the pin drives the trip: that word does not depend on the read.
inline bool bootWritesMaskEnable(bool read_ok, bool drives_arm_trip)
{
    return read_ok || drives_arm_trip;
}

inline constexpr uint16_t kSolAlertLimit = (uint16_t)kTripLimitCounts;

// ---- The trip -----------------------------------------------------------------

// Where the over-limit was seen.
enum class Source : uint8_t
{
    Poll      = 1,   // the shunt-register poll (every board with consent)
    Alert     = 2,   // the INA_ALERT edge (boards with the pin wired)
    Sustained = 3,   // the poll, on a sustained tier (under the 30 A limit)
};

inline bool overLimit(int16_t shunt_counts)
{
    return shunt_counts >= kTripLimitCounts;
}

// At or over the low sustained tier: a reading the fire loop cannot explain
// once U9 has been open through a hold-off.
inline bool overFloor(int16_t shunt_counts)
{
    return shunt_counts >= kSustainLowCounts;
}

// One trip, as it is logged and reported.
struct Event
{
    uint32_t at_ms       = 0;
    int16_t  peak_counts = 0;   // highest shunt reading seen during the hold-off
    uint8_t  reason      = 0;   // ArmConsentPolicy::Reason that was up
    uint8_t  source      = 0;   // Source
};

struct State
{
    bool     holding = false;   // consent forced low
    Event    current;           // the trip being held, valid while holding
    Event    last;              // the most recent trip, valid once trips > 0
    uint16_t trips   = 0;       // this boot
    bool     implausible = false;   // a reading stayed over the floor through kMaxHoldMs:
                                    // the poll does not trip on it until one is under
    uint8_t  run_high = 0;      // consecutive valid polls at or over kSustainHighCounts
    uint8_t  run_low  = 0;      // ... and at or over kSustainLowCounts
};

// The sustained runs start again: a failed read, a trip, or the guard coming
// up or going down.
inline void resetRuns(State& s)
{
    s.run_high = 0;
    s.run_low  = 0;
}

// One valid reading into the sustained runs. True once either run reaches its
// tier.
inline bool sustainedOver(State& s, int16_t counts)
{
    s.run_high = counts >= kSustainHighCounts ? (uint8_t)(s.run_high < 0xFF ? s.run_high + 1 : 0xFF) : 0;
    s.run_low  = counts >= kSustainLowCounts  ? (uint8_t)(s.run_low  < 0xFF ? s.run_low  + 1 : 0xFF) : 0;
    return s.run_high >= kSustainHighPolls || s.run_low >= kSustainLowPolls;
}

// An over-limit was seen at now_ms with consent up for `reason`. Returns true
// when it starts a trip; an over-limit seen while already holding only raises
// the recorded peak.
inline bool onOverLimit(State& s, uint32_t now_ms, int16_t counts,
                        uint8_t reason, Source src)
{
    if (s.holding)
    {
        if (counts > s.current.peak_counts) s.current.peak_counts = counts;
        return false;
    }
    if (s.implausible && src != Source::Alert) return false;   // the poll's own reading
    s.holding             = true;
    s.current.at_ms       = now_ms;
    s.current.peak_counts = counts;
    s.current.reason      = reason;
    s.current.source      = (uint8_t)src;
    if (s.trips < 0xFFFF) s.trips++;
    s.last = s.current;
    return true;
}

// A shunt reading taken while holding: keeps the logged peak honest (an
// alert-pin trip starts from the limit, not from the reading).
inline void notePeak(State& s, int16_t counts)
{
    if (s.holding && counts > s.current.peak_counts)
    {
        s.current.peak_counts = counts;
        s.last.peak_counts    = counts;
    }
}

// A reading under the floor: the measurement is the pack's again, so the poll
// trips on the next one over the limit or a tier.
inline void noteUnderLimit(State& s)
{
    s.implausible = false;
}

// The latest shunt reading, as the re-arm sees it.
struct Reading
{
    bool    valid  = false;   // false = the INA230 did not answer
    int16_t counts = 0;
};

// Does the trip still hold consent low at now_ms? Releases once kHoldOffMs has
// passed AND the latest reading is under the floor; an unavailable reading
// does not hold it (see the file header), and nor does one still over the
// floor at kMaxHoldMs, which marks the measurement implausible. Releasing
// clears `holding`, which is also what keeps the deadline wrap-safe.
inline bool stillHolding(State& s, uint32_t now_ms, Reading latest)
{
    if (!s.holding) return false;
    const uint32_t held_ms = now_ms - s.current.at_ms;
    if (held_ms < kHoldOffMs) return true;
    if (latest.valid && overFloor(latest.counts))
    {
        if (held_ms < kMaxHoldMs) return true;
        s.implausible = true;
    }
    s.holding = false;
    return false;
}

// The consent pin: arm_consent_policy.h's verdict, vetoed while a trip holds.
inline bool pinHigh(bool consent_wanted, bool holding)
{
    return consent_wanted && !holding;
}

// ---- The poll's side of the pin (#1757) ---------------------------------------
//
// main.cpp's poll task runs pollShunt() under its lock and applies the result
// to OC_ARM_EN; loop_oc then runs stillHolding() and pinHigh() above. The pin
// drops only while a trip holds it. A reading the policy refuses as implausible
// starts no trip, so nothing would hold the pin low: the next loop pass would
// raise it and the next poll drop it again, chopping consent at the loop rate
// through every later deployment, the main's included. Such a reading leaves
// the pin where the arm rule puts it.

// What one over-limit sighting does.
struct OverLimit
{
    bool started  = false;   // a new trip: log it
    bool drop_pin = false;   // OC_ARM_EN must be low now
};

// An over-limit seen at now_ms: recorded (onOverLimit), and the pin dropped
// only while a trip holds.
inline OverLimit overLimitSeen(State& s, uint32_t now_ms, int16_t counts,
                               uint8_t reason, Source src)
{
    OverLimit r;
    r.started  = onOverLimit(s, now_ms, counts, reason, src);
    r.drop_pin = s.holding;
    return r;
}

// One pass of the shunt poll: `ok` and `raw` are its INA230 read, `alert_edge`
// the flag the INA_ALERT ISR leaves (it has already dropped the pin itself).
// Stores the reading for the re-arm, turns an edge into a trip, then judges
// the reading: over the limit at once, or a sustained tier over consecutive
// polls. Runs count only while no trip holds, so each trip starts them again.
// `tiers` false (an ascent pulse, tiersLifted()) leaves the limit alone and
// stands the sustained tiers down: no run counts through it.
inline OverLimit pollShunt(State& s, Reading& latest, bool& alert_edge,
                           bool ok, int16_t raw, uint32_t now_ms, uint8_t reason,
                           bool tiers = true)
{
    latest.valid  = ok;
    latest.counts = ok ? raw : 0;
    OverLimit r;
    auto merge = [&r](const OverLimit& p) {
        r.started  = r.started || p.started;
        r.drop_pin = r.drop_pin || p.drop_pin;
    };
    if (alert_edge)
    {
        // The edge says the limit was crossed; the reading may already be
        // falling with U9 open, so record at least the limit.
        alert_edge = false;
        r = overLimitSeen(s, now_ms, (ok && raw > kTripLimitCounts) ? raw : kTripLimitCounts,
                          reason, Source::Alert);
    }
    if (!ok)
    {
        resetRuns(s);
        return r;
    }
    if (overLimit(raw))
    {
        merge(overLimitSeen(s, now_ms, raw, reason, Source::Poll));
    }
    else if (tiers && !s.holding && sustainedOver(s, raw))
    {
        merge(overLimitSeen(s, now_ms, raw, reason, Source::Sustained));
    }
    else
    {
        notePeak(s, raw);
    }
    if (s.holding || !tiers) resetRuns(s);
    if (!overFloor(raw)) noteUnderLimit(s);
    return r;
}

// Shunt counts as amps x10, for the log record and telemetry.
inline int16_t countsToDeciAmps(int16_t counts)
{
    return (int16_t)(((int32_t)counts * 10) / kCountsPerAmp);
}

// ---- Coinciding triggers ------------------------------------------------------

struct ChannelCfg
{
    bool    enabled = false;
    uint8_t mode    = 0;      // PyroTriggerMode
    float   value   = 0.0f;   // s after apogee, or m AGL on descent
};

// How far apart two recovery triggers of the same mode can be and still have
// put both channels in Firing together before the FC fired one group at a
// time; the console now notes such channels as fired in turn. Time after
// apogee: the pulses overlap when the starts are under settle + pulse apart.
// Altitude on descent: settle + pulse at up to ~100 m/s of ballistic descent
// is ~21 m; 25 m covers it. Mixed modes can coincide too, but only by the
// flight's luck, not by the config, so they are not counted.
inline constexpr float kTimeOverlapS   = (float)(kFcArmSettleMs + kFcFireMs) / 1000.0f;
inline constexpr float kAltOverlapM    = 25.0f;
inline constexpr uint8_t kModeTime     = 0;   // PYRO_TRIGGER_TIME_AFTER_APOGEE
inline constexpr uint8_t kModeAltitude = 1;   // PYRO_TRIGGER_ALTITUDE_ON_DESCENT
inline constexpr uint8_t kModeLaunch   = 2;   // PYRO_TRIGGER_TIME_AFTER_LAUNCH
inline constexpr uint8_t kModeBurnout  = 3;   // PYRO_TRIGGER_TIME_AFTER_BURNOUT

inline bool ascentMode(uint8_t mode)
{
    return mode == kModeLaunch || mode == kModeBurnout;
}

inline float overlapWindow(uint8_t mode)
{
    return mode == kModeAltitude ? kAltOverlapM : kTimeOverlapS;
}

// The largest number of enabled RECOVERY channels whose triggers coincide:
// for each, the same-mode channels whose trigger falls in [value, value +
// window). The FC fires them in turn. Ascent channels are counted by
// maxAscentTogether(). 0 when none is enabled.
inline uint8_t maxConcurrentChannels(const ChannelCfg ch[4])
{
    uint8_t best = 0;
    for (int i = 0; i < 4; ++i)
    {
        if (!ch[i].enabled || ascentMode(ch[i].mode)) continue;
        const float w = overlapWindow(ch[i].mode);
        uint8_t n = 0;
        for (int j = 0; j < 4; ++j)
        {
            if (!ch[j].enabled || ch[j].mode != ch[i].mode) continue;
            const float d = ch[j].value - ch[i].value;
            if (d >= 0.0f && d < w) n++;
        }
        if (n > best) best = n;
    }
    return best;
}

// The largest number of enabled ascent channels set to one trigger (the same
// mode and delay): the FC fires them together. More than two is past the
// two-igniter limit even with one igniter each.
inline uint8_t maxAscentTogether(const ChannelCfg ch[4])
{
    uint8_t best = 0;
    for (int i = 0; i < 4; ++i)
    {
        if (!ch[i].enabled || !ascentMode(ch[i].mode)) continue;
        uint8_t n = 0;
        for (int j = 0; j < 4; ++j)
            if (ch[j].enabled && ch[j].mode == ch[i].mode && ch[j].value == ch[i].value) n++;
        if (n > best) best = n;
    }
    return best;
}

// The least time between two groups' FIRE (settle + pulse + gap): two ascent
// groups set closer fire this far apart, the later one late.
inline constexpr float kGroupSpacingS =
    (float)(kFcArmSettleMs + kFcFireMs + kFcPulseGapMs) / 1000.0f;

// Two enabled ascent channels of one mode set to different delays closer than
// kGroupSpacingS: the later one fires late, by up to that much. Different is
// any difference: the FC groups channels met on the same pass, and delays a
// few ms apart are met a few passes apart.
inline bool ascentGroupsTooClose(const ChannelCfg ch[4])
{
    for (int i = 0; i < 4; ++i)
    {
        if (!ch[i].enabled || !ascentMode(ch[i].mode)) continue;
        for (int j = i + 1; j < 4; ++j)
        {
            if (!ch[j].enabled || ch[j].mode != ch[i].mode) continue;
            const float d = ch[j].value > ch[i].value ? ch[j].value - ch[i].value
                                                      : ch[i].value - ch[j].value;
            if (d > 0.0f && d < kGroupSpacingS) return true;
        }
    }
    return false;
}

// The FC fires recovery channels one at a time and an air start's channels
// together with the tiers down (file header), so no config is left to warn
// about. Kept, and false for every count, so telemetry's "pfo" keeps its
// meaning for the apps: 0 is "nothing to warn about".
inline bool concurrencyWarning(uint8_t /*max_concurrent*/)
{
    return false;
}

// How late the last of n recovery channels whose triggers coincide fires, in
// ms: each one before it takes its settle, its pulse and the gap.
inline uint32_t queuedDelayMs(uint8_t n)
{
    return n > 1 ? (uint32_t)(n - 1) * (kFcArmSettleMs + kFcFireMs + kFcPulseGapMs) : 0;
}

}  // namespace PyroFaultTrip
