#pragma once

#include <stdint.h>

#include "RocketComputerTypes.h"

// #1716: the FC reads the four continuity pins once a second on the pad.
//
// Before this the FC read them on two occasions outside a fire: the
// READY -> PRELAUNCH edge (pyroPrelaunchContTest) and the app's Test
// Continuity (PYRO_CONT_TEST). pyro_status and the per-channel health bits
// reported that one reading for the whole pad wait, which can run past an
// hour. A lead pulled out while the rocket went onto the rail kept showing
// continuity; an e-match connected after the GNSS fix (the edge comes on the
// fix) showed open until someone tapped Test Continuity.
//
// On every board but V5 the continuity divider runs from the FC's own supply,
// so a read is a bare pin read with the arm down. main.cpp reads the pins
// every kPeriodMs in READY and PRELAUNCH, and a reading replaces the reported
// one only after kAgree reads in a row agree on it, so one spike on a pin
// (the 2026-08-05 pre-fab review flagged buzzer and SPI lines routed beside
// the continuity traces; not measured) cannot flip a channel. With kAgree 2 a
// change shows within 1 to 2 s.
//
// The reads compare against the reported value (pyro_ch[i].cont and
// cont_known), so the two one-shot reads still land at once, and the pad
// reader carries on from whatever they found.
//
// Not read:
//   - outside READY and PRELAUNCH. In flight the ArmSettle read refreshes a
//     channel as it fires; after landing the reading stays as it was.
//   - on a board whose continuity reads only with the arm up (V5,
//     PYRO_CONT_NEEDS_ARM): the reader would raise the arm once a second.
//     That board keeps the PRELAUNCH read and Test Continuity.
//   - after the post-flight lockout (#317).
//   - while the arm is up or a channel has left Idle: a channel mid-pulse
//     reads open whether or not its e-match is there (#1154 item 5).
//
// Pure, so tests_cpp/test_pad_cont_policy.cpp can run it.

namespace PadCont {

constexpr uint32_t kPeriodMs = 1000;   // owner 2026-12-07: continuity rarely changes
constexpr uint8_t  kAgree    = 2;      // reads in a row that a change needs

// May the reader read the pins on this pass?
inline bool active(RocketState state, bool needs_arm, bool post_flight_lockout,
                   bool arm_up, bool all_idle)
{
    if (needs_arm || post_flight_lockout || arm_up || !all_idle) return false;
    return state == READY || state == PRELAUNCH;
}

// Is a read due? The first pass after the reader starts reads at once.
inline bool due(bool have_read, uint32_t now_ms, uint32_t last_ms)
{
    return !have_read || (uint32_t)(now_ms - last_ms) >= kPeriodMs;
}

// One channel's reads that disagree with the reported value.
struct Channel
{
    bool    pending = false;   // the reading they agree on
    uint8_t run     = 0;       // how many in a row
};

// The reader stopped: a read from before the pause never counts toward a
// change after it.
inline void reset(Channel& ch)
{
    ch.run = 0;
}

// Feed one read of one channel (closed = continuity) against the reported
// value. Returns true when the read changes the reported value, which it then
// holds in known/cont.
inline bool feed(Channel& ch, bool closed, bool& known, bool& cont)
{
    if (known && cont == closed)
    {
        ch.run = 0;
        return false;
    }
    if (ch.run > 0 && ch.pending == closed)
    {
        ++ch.run;   // never past kAgree: reaching it ends the run
    }
    else
    {
        ch.pending = closed;
        ch.run     = 1;
    }
    if (ch.run < kAgree) return false;
    known  = true;
    cont   = closed;
    ch.run = 0;
    return true;
}

}  // namespace PadCont
