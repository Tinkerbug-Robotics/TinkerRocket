#pragma once

// The INFLIGHT safety timeout: how long a flight may stay INFLIGHT before the
// FC safes every channel and declares LANDED on its own (landing detection
// failed, stuck at altitude, a diverged filter).
//
// The base is 600 s. #1706 (V10 pre-flight review, 2026-11-18) let it run to
// the 1800 s ceiling while a deployment channel is still owed after apogee, so
// that a main due at its altitude under a slow drogue from 10 km or more can
// still fire (10.5 km under a 15 m/s drogue reaches 300 m at T+592 s).
//
// #1753: that extension did not hold. "Owed" counted only channels in Idle.
// On the pass where a late main's trigger is met, servicePyroChannels() moves
// it Idle -> ArmSettle, and the main cannot reach Firing until the 10 ms
// settle has passed. The timeout at the end of the same pass then saw nothing
// owed, fell back to 600 s, safed the main and declared LANDED. A main due
// after T+600 s never fired, the exact case #1706 was written for.
//
// Two rules fix it:
// - A channel is owed until its pulse is done: enabled and Idle, or in
//   ArmSettle or Firing. ArmSettle and Firing count whether or not the channel
//   is still enabled, so the base never cuts a pulse that has begun. The
//   ceiling is absolute: a pulse begun in its last 210 ms is still cut there.
// - After the last pulse of the flight ends, the flight stays open for
//   kAfterFireMs, never less than the base and never more than the ceiling.
//   A main that fires past T+600 s then gets its descent before the timeout,
//   rather than LANDED (log end, snapshot clear, power-hold release) on the
//   pass after the pulse while it is still under the canopy. Before #1706 the
//   timeout also ended such a flight in the air.
//
// A third rule keeps a long descent with nothing owed open (2026-11-30, the
// Traveller benchmark: Traveler IV's profile, drogue only, fired at apogee
// T+153 s, touchdown T+658 s). Its one pulse ends at T+153, so the after-fire
// hold reaches only T+453 and the 600 s base declared LANDED at T+600 s, 2.1
// km up and falling at ~38 m/s: the log ended there and the last minute and
// the touchdown went unrecorded.
// - After apogee, each reading that says the rocket is still coming down --
//   a fusable barometer, or a checked GNSS fix, more than kDescentFloorM over
//   the pad and falling faster than kDescentRateMps -- holds the flight open
//   for kDescentHoldMs, never past the ceiling. The caller records the last
//   such reading (descending() below).
// - A barometer judged stale, out of its range or stuck, and a GNSS fix that
//   is stale or unchecked, say nothing, so a frozen sensor cannot hold a
//   flight open: kDescentHoldMs after the last real descent the bound falls
//   back to the rules above. The altitude filter's own prediction between
//   samples is not a reading -- the caller passes a barometer verdict that
//   includes its freshness.
// - Before apogee nothing changes: the base still bounds a false INFLIGHT on
//   the pad, where nothing descends anyway.
// - Nothing about the pyro channels changes: the hold applies only when no
//   channel is owed, so every channel is Done or disabled while it runs.
//
// A normal flight is unchanged: with every channel done well before T+300 s,
// the limit stays at the 600 s base, and landing detection ends the flight
// long before either bound.
//
// Pure so the table is host-testable (tests_cpp/test_flight_timeout_policy.cpp),
// in the style of test_mode_gate_policy.h.
#include <cstdint>

namespace FlightTimeoutPolicy {

inline constexpr uint32_t kBaseMs      = 600000U;   // 10 min
// = RecoveryArmGate::Config::max_flight_ms and the OC's
// InflightRefusalPolicy::kMaxFlightTimeMs / kSnapshotServeTtlMs; main.cpp
// asserts the first.
inline constexpr uint32_t kCeilingMs   = 1800000U;  // 30 min
// After the last pulse: a main at 1500 m under a 5 m/s canopy lands in 300 s.
inline constexpr uint32_t kAfterFireMs = 300000U;   // 5 min

// Still coming down: falling faster than this ...
inline constexpr float    kDescentRateMps = 1.0f;
// ... more than this over the pad (a landing site a few tens of metres above
// the pad, or ground-pressure drift after touchdown, is not a descent) ...
inline constexpr float    kDescentFloorM  = 30.0f;
// ... holds the flight open this long after the last such reading: long
// enough to ride over a few rejected or missing samples, short enough that a
// flight whose landing detection fails ends soon after it stops descending.
inline constexpr uint32_t kDescentHoldMs  = 10000U;  // 10 s

static_assert(kBaseMs < kCeilingMs, "the extension must extend");
static_assert(kDescentHoldMs < kBaseMs, "the descent hold is a hold, not a new bound");

// A channel as the timeout sees it.
enum class Channel : uint8_t {
    Idle,     // not yet triggered
    Pulsing,  // ArmSettle or Firing: the pulse has begun and must finish
    Done,     // fired; latched for the flight
};

// Is this channel a charge still to come?
inline constexpr bool owed(bool enabled, Channel state)
{
    return state == Channel::Pulsing || (enabled && state == Channel::Idle);
}

// One pass's evidence that the rocket is still coming down. The heights are
// over the pad; the rates are + up.
struct Descent {
    bool  baro_fusable;     // healthy (finite, in range, fresh) and not judged stuck
    float baro_agl_m;       // the kinematics' filtered barometric altitude
    float baro_rate_mps;    // and its rate
    bool  gnss_ok;          // a fresh, checked 3D fix against a converged pad datum
    float gnss_agl_m;
    float gnss_vel_u_mps;
};

inline constexpr bool descending(const Descent& d)
{
    return (d.baro_fusable && d.baro_agl_m > kDescentFloorM && d.baro_rate_mps < -kDescentRateMps) ||
           (d.gnss_ok && d.gnss_agl_m > kDescentFloorM && d.gnss_vel_u_mps < -kDescentRateMps);
}

struct In {
    bool     apogee_detected;       // pyro_apogee_detected
    bool     channel_owed;          // owed() for any of the four channels
    bool     fired_this_flight;     // a pulse ended in this flight (or a restore found one Done)
    uint32_t last_fire_elapsed_ms;  // when the last pulse ended, ms after launch
    bool     descent_seen;          // descending() was true on a pass of this flight
    uint32_t last_descent_elapsed_ms;  // the last such pass, ms after launch
};

// The bound on time since launch for this pass.
inline constexpr uint32_t limitMs(const In& in)
{
    if (!in.apogee_detected) return kBaseMs;
    if (in.channel_owed) return kCeilingMs;
    uint32_t limit = kBaseMs;
    if (in.fired_this_flight) {
        // 64-bit so a late fire cannot wrap past the ceiling.
        const uint64_t after = static_cast<uint64_t>(in.last_fire_elapsed_ms) + kAfterFireMs;
        if (after > kCeilingMs) return kCeilingMs;
        if (after > limit) limit = static_cast<uint32_t>(after);
    }
    if (in.descent_seen) {
        const uint64_t held = static_cast<uint64_t>(in.last_descent_elapsed_ms) + kDescentHoldMs;
        if (held > kCeilingMs) return kCeilingMs;
        if (held > limit) limit = static_cast<uint32_t>(held);
    }
    return limit;
}

// Should the timeout safe every channel and declare LANDED on this pass?
inline constexpr bool expired(uint32_t elapsed_ms, const In& in)
{
    return elapsed_ms > limitMs(in);
}

} // namespace FlightTimeoutPolicy
