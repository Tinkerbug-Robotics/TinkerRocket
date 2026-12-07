#pragma once

#include <stdint.h>

// Who fires when (Beetle V3 review, hardware/tinker-beetle/
// design-review-2026-12-01.md, items 1 and 21).
//
// Until 2026-12-02 every channel whose trigger was met on the same pass went
// to its arm settle together, so two channels with the same apogee delay fired
// as a pair. Two things made that a fault for deployments:
//
//   - The out computer cuts arm consent on sustained pack current: 18 A for
//     2 polls or 11 A for 5 (out_computer pyro_fault_trip_policy.h). Two
//     e-matches and the board usually draw 11 A or more, so a pair is cut a
//     few ms in, both channels with it.
//   - On the Beetle V3 the U9 desaturation latch (R151) turns U9 off once it
//     leaves full enhancement and holds it off until every FIRE line is low.
//     A shorted channel the latch cuts takes any channel that overlaps it.
//
// So the channels take the bus in GROUPS, one group at a time:
//
//   - A recovery channel (time after apogee, altitude on descent) is a group
//     of its own. A drogue and its backup on one trigger fire in turn, so a
//     short on the first cannot take the second.
//   - Ascent channels (staging, air start: time after launch or after
//     burnout) whose triggers are met on the same pass are ONE group. An air
//     start is never staggered (owner rule, 2026-12-02): igniters lit at
//     different times give asymmetric thrust. Channels set to the same mode
//     and delay are met on the same pass, so they arm, fire and end together.
//     The out computer stands its sustained tiers down for an ascent pulse
//     (its "Air start and staging"), so the pair is not cut; the 30 A limit,
//     and on the V3 the latch, still cut a hard short. Two igniters at once
//     is the tested limit (two channels with one each, or one channel with
//     two); the firmware does not count igniters, so the manual says it.
//
// A Queued group starts its arm settle only when no channel is in its settle
// or pulse, and at least PYRO_PULSE_GAP_MS after the last pulse ended. The gap
// outlasts the out computer's 250 ms fault-trip hold-off (pinned by
// test_pyro_fault_trip_policy), so a group queued behind a shorted one finds
// consent back up, and the V3's latch has long released. The earliest-queued
// group goes first; among those queued on the same pass, the lowest channel's.
// A lone group starts on the pass its trigger is met, as before.
//
// A group's channels go from settle to pulse on the same pass: the pass on
// which every one of them may (groupMayFire). Only one group holds the bus,
// so the channels in their settle are the group.
//
// ARM still follows the channels: up while one is in its settle or pulse, so
// it rises on the pass a settle starts (at least PYRO_ARM_SETTLE_MS before
// FIRE) and drops on the pass the pulse ends, after FIRE has gone low. Between
// two groups it is down for the gap.
//
// The cost is time: a second group fires settle + pulse + gap = 470 ms after
// the first at the soonest, a third 940 ms after it. Two air-start groups (an
// opposing pair, say) set closer than that fire 470 ms apart, each pair
// together. A queued group's trigger was judged when it was met, not again
// when its settle starts; an ascent channel's tilt, attitude and apogee
// lockouts still apply while it waits (PyroAscent::queued).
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
    Queued,     // trigger met; waiting for the bus (one group at a time)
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

// The Queued channel that heads the next group, or -1: the one queued longest
// ago, the lowest channel among those queued on the same pass. Wrap-safe:
// ages, not timestamps, are compared.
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

// The head's group, as a mask of channels (bit i = channel i): the head, and
// if it is an ascent channel every other Queued ascent channel queued on the
// same pass. A recovery channel is a group of its own.
inline uint8_t groupOf(int head, const ChState st[4], const uint32_t queued_ms[4],
                       const bool ascent[4])
{
    if (head < 0 || head > 3) return 0;
    uint8_t mask = (uint8_t)(1u << head);
    if (!ascent[head]) return mask;
    for (int i = 0; i < 4; ++i)
    {
        if (i != head && st[i] == ChState::Queued && ascent[i] &&
            queued_ms[i] == queued_ms[head])
        {
            mask |= (uint8_t)(1u << i);
        }
    }
    return mask;
}

// The channels that start their settle this pass, as a mask; 0 for none.
inline uint8_t dispatch(const ChState st[4], const uint32_t queued_ms[4], const bool ascent[4],
                        const Bus& b, uint32_t now_ms, uint32_t gap_ms)
{
    if (!busFree(st, b, now_ms, gap_ms)) return 0;
    return groupOf(nextQueued(st, queued_ms, now_ms), st, queued_ms, ascent);
}

// Do the channels in their settle go to their pulse this pass? `may[i]` is
// channel i's own verdict (its settle and #1760 snapshot wait,
// PyroRestorePolicy::pulseMayStart), read only for a channel in its settle.
// Only one group holds the bus, so the channels in their settle are one
// group, and it goes together: on the pass every one of them may. False with
// none in its settle.
inline bool groupMayFire(const ChState st[4], const bool may[4])
{
    bool any = false;
    for (int i = 0; i < 4; ++i)
    {
        if (st[i] != ChState::ArmSettle) continue;
        if (!may[i]) return false;
        any = true;
    }
    return any;
}

inline void pulseEnded(Bus& b, uint32_t now_ms)
{
    b.pulsed      = true;
    b.last_end_ms = now_ms;
}

}  // namespace PyroSequence
