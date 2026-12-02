#pragma once

#include <stdint.h>

// One pyro channel at a time (Beetle V3 review, hardware/tinker-beetle/
// design-review-2026-12-01.md, items 1 and 21).
//
// Until 2026-12-02 every channel whose trigger was met on the same pass went
// to its arm settle together, so two channels with the same apogee delay fired
// as a pair. Two things made that a fault:
//
//   - The out computer cuts arm consent on sustained pack current: 18 A for
//     2 polls or 11 A for 5 (out_computer pyro_fault_trip_policy.h). Two
//     e-matches and the board usually draw 11 A or more, so a pair is cut a
//     few ms in, both channels with it.
//   - On the Beetle V3 the U9 desaturation latch (R151) turns U9 off once it
//     leaves full enhancement and holds it off until every FIRE line is low.
//     A channel the latch holds off blocks any channel that overlaps it.
//
// So a channel whose trigger is met is Queued, and the bus takes one at a
// time: a Queued channel starts its arm settle only when no channel is in its
// settle or pulse, and at least PYRO_PULSE_GAP_MS after the last pulse ended.
// The gap outlasts the out computer's 250 ms fault-trip hold-off (pinned by
// test_pyro_fault_trip_policy), so a channel queued behind a shorted one finds
// consent back up, and the V3's latch has long released. The earliest-queued
// channel goes first; channels queued on the same pass go in channel order.
// A lone channel starts on the pass its trigger is met, as before.
//
// ARM still follows the channels: up while one is in its settle or pulse, so
// it rises on the pass a settle starts (at least PYRO_ARM_SETTLE_MS before
// FIRE) and drops on the pass the pulse ends, after FIRE has gone low. Between
// two queued channels it is down for the gap.
//
// The cost is time: a second channel on the same trigger fires settle + pulse
// + gap = 470 ms after the first, a third 940 ms after it. A queued channel's
// trigger was judged when it was met, not again when its settle starts.
//
// Pure so the sequence is host-testable (test_pyro_sequence_policy); main.cpp
// owns the channels and the pins.

namespace PyroSequence {

// The channel's state (main.cpp's PyroChState). Queued is last so the other
// values keep the numbers they always had.
enum class ChState : uint8_t
{
    Idle,       // no fire requested
    ArmSettle,  // ARM raised by this channel; waiting PYRO_ARM_SETTLE_MS
    Firing,     // FIRE pin HIGH; waiting PYRO_FIRE_DURATION_MS
    Done,       // fired; latched, prevents re-fire this flight
    Queued,     // trigger met; waiting for the bus (one channel at a time)
};

// When this flight's last pulse ended (its FIRE went low).
struct Bus
{
    bool     pulsed      = false;
    uint32_t last_end_ms = 0;
};

// A channel holds the bus, and wants ARM up, from its settle to its pulse's end.
inline bool holdsBus(ChState s)
{
    return s == ChState::ArmSettle || s == ChState::Firing;
}

inline bool armDemand(const ChState st[4])
{
    for (int i = 0; i < 4; ++i)
        if (holdsBus(st[i])) return true;
    return false;
}

// Nothing holds the bus, and the gap since the last pulse has run.
inline bool busFree(const ChState st[4], const Bus& b, uint32_t now_ms, uint32_t gap_ms)
{
    if (armDemand(st)) return false;
    return !b.pulsed || (uint32_t)(now_ms - b.last_end_ms) >= gap_ms;
}

// The Queued channel to start next, or -1: the one queued longest ago, the
// lowest channel among those queued on the same pass. Wrap-safe: ages, not
// timestamps, are compared.
inline int nextQueued(const ChState st[4], const uint32_t queued_ms[4], uint32_t now_ms)
{
    int      best     = -1;
    uint32_t best_age = 0;
    for (int i = 0; i < 4; ++i)
    {
        if (st[i] != ChState::Queued) continue;
        const uint32_t age = now_ms - queued_ms[i];
        if (best < 0 || age > best_age)
        {
            best     = i;
            best_age = age;
        }
    }
    return best;
}

// The channel that starts its settle this pass, or -1.
inline int dispatch(const ChState st[4], const uint32_t queued_ms[4], const Bus& b,
                    uint32_t now_ms, uint32_t gap_ms)
{
    return busFree(st, b, now_ms, gap_ms) ? nextQueued(st, queued_ms, now_ms) : -1;
}

inline void pulseEnded(Bus& b, uint32_t now_ms)
{
    b.pulsed      = true;
    b.last_end_ms = now_ms;
}

}  // namespace PyroSequence
