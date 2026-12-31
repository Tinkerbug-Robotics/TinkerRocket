#pragma once

#include <stdint.h>

#include "RocketComputerTypes.h"
#include "pyro_sequence_policy.h"

// #1716: the FC reads the four continuity pins once a second on the pad, and
// again after landing (#2157).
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
// every kPeriodMs in READY, PRELAUNCH and LANDED, and a reading replaces the
// reported one only after kAgree reads in a row agree, so one spike on a pin
// (the 2026-08-05 pre-fab review flagged buzzer and SPI lines routed beside
// the continuity traces; not measured) cannot flip a channel. With kAgree 2 a
// change shows within 1 to 2 s.
//
// The reads compare against the reported value (pyro_ch[i].cont and
// cont_known), so the two one-shot reads still land at once, and the pad
// reader carries on from whatever they found.
//
// After a channel has fired (#2157, owner 2026-12-28). A ground test leaves its
// channel Done until the next launch or a restart, and a simulated flight
// leaves every channel it stepped through Done. The reader used to stop for
// ALL four channels as soon as one had left Idle, so a lead pulled out after a
// ground test kept showing continuity. A Done channel's pulse is over and its
// pins are at rest, so it reads like an Idle one: open once its e-match has
// burned, closed again when a new one goes in. The first read can come within
// milliseconds of the pulse, on a sense node still settling. A change needs a
// second read that agrees, and the test fire ends by resetting the runs
// (main.cpp), so that second read is never one from before the pulse. It comes
// about 0.8 s after the pulse at the soonest: a period, less the settle and
// pulse the loop spent on the fire.
//
// After landing (#2157). A charge that did not fire is what the person walking
// up needs to know about, and the reading used to stay as it was in flight.
// The post-flight lockout (#317) holds the arm down. A bare read never raises
// it, so the lockout is no reason not to read.
//
// Not read:
//   - outside READY, PRELAUNCH and LANDED. In flight the ArmSettle read
//     refreshes a channel as it fires.
//   - on a board whose continuity reads only with the arm up (V5,
//     PYRO_CONT_NEEDS_ARM): the reader would raise the arm once a second.
//     That board keeps the PRELAUNCH read and Test Continuity.
//   - while the arm is up or a channel is on its way to a pulse or in one
//     (atRest): a channel mid-pulse reads open whether or not its e-match is
//     there (#1154 item 5).
//
// Pure, so tests_cpp/test_pad_cont_policy.cpp can run it.

namespace PadCont {

constexpr uint32_t kPeriodMs = 1000;   // owner 2026-12-07: continuity rarely changes
constexpr uint8_t  kAgree    = 2;      // reads in a row that a change needs

// Nothing is driving this channel or about to. Any state added later pauses
// the reader until it is listed here.
inline bool atRest(PyroSequence::ChState s)
{
    return s == PyroSequence::ChState::Idle || s == PyroSequence::ChState::Done;
}

// May the reader read the pins on this pass?
inline bool active(RocketState state, bool needs_arm, bool arm_up, bool all_at_rest)
{
    if (needs_arm || arm_up || !all_at_rest) return false;
    return state == READY || state == PRELAUNCH || state == LANDED;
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

// The reader stopped, or a test fire ran between two of its reads: a read from
// before that never counts toward a change after it.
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
