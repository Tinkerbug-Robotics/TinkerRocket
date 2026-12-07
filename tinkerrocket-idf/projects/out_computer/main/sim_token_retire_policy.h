#pragma once

#include <stdint.h>

#include "RocketComputerTypes.h"

// #1781: a sim that ends without LANDED retires the flight token.
//
// The OC writes the #1176 flight token INFLIGHT on every launch edge (main.cpp's
// W2, token_launch_edge_policy.h), a sim's too: the sim's synthetic pad phase
// passes through PRELAUNCH. That write is kept, because the #1215 bench check
// cuts the pack during a sim to see the token-driven boot and its cue. The token is
// cleared at LANDED (W4), by the power-off command and by the split-brain
// guard after a token-driven boot, and the next PRELAUNCH writes ARMED over it.
// A sim that the operator stops, or that the 90 s landing hold gives up (#971),
// never reaches LANDED: the FC's sim reset drops it straight to READY. The
// token stayed INFLIGHT while the board sat in READY. On a bench with no fix
// the FC never got back to PRELAUNCH, so a pack pulled then made the next
// connect a tier-2 boot (flight_token_policy.h) that raised the FC rail by
// itself.
//
// So the OC remembers whether the INFLIGHT phase was a sim, by the arm-consent
// latch (arm_consent_policy.h, which counts NSF_SIM_ACTIVE only once ten frames
// in a row carry it, #1774), and clears the token when the FC next reports
// READY with no PRELAUNCH or LANDED in between.
//   - READY, not the first frame after INFLIGHT. An FC reset during a sim can
//     report INITIALIZATION, which keeps what is remembered. A bench build that
//     restores sims (TR_BENCH_RESTORE_SIM) goes back to INFLIGHT, with no
//     PRELAUNCH to write the token again, and keeps it. An FC that refuses the
//     sim's frame reports READY, and the token is cleared.
//   - PRELAUNCH writes ARMED (W1) and LANDED clears the token (W4), so either
//     ends what is remembered, and drops a clear still owed. W1 does not wait
//     for a launch-edge write still out, which it never did; that write would
//     have to be still out when the FC gets back to PRELAUNCH after the Stop.
//   - A new INFLIGHT phase drops a clear still owed too: the phase decides for
//     itself, and a sim owes its own at its own READY. A clear owed by the last
//     phase must not be written in this one's boost, where an NVS write can be
//     the sector erase #1659 keeps off it.
//   - A real flight is never remembered: no frame of its INFLIGHT phase carries
//     the counted flag, so its token is left to LANDED as before.
//   - The two reads that feed step() need no order. The latch is false on every
//     frame that is not INFLIGHT. Two INFLIGHT phases are separated by seconds
//     of such frames, or by an FC reset whose restore the latch takes as the
//     same phase. So a pass can only pair an INFLIGHT state with its own
//     phase's verdict or with false.
//   - The clear waits until the launch-edge INFLIGHT write, which runs on the
//     flush task, is neither staged nor running, so it can never land ahead of
//     it. A sim stopped in its first few milliseconds would otherwise leave the
//     INFLIGHT write as the last word.
//   - One try, as the LANDED clear: a failed write is logged and not repeated.
//
// Pure so tests_cpp/test_sim_token_retire_policy.cpp can run the issue's
// sequence through it.

namespace SimTokenRetire {

struct State
{
    bool sim_phase = false;   // the last INFLIGHT phase was a sim, not yet ended
    bool owed      = false;   // the token's clear is owed
};

// Feed the FC's latest state and the latch's verdict, once per loop_oc pass.
// Returns whether the clear became owed on this pass.
inline bool step(State& s, RocketState state, bool inflight_is_sim)
{
    switch (state)
    {
    case INFLIGHT:
        if (inflight_is_sim) s.sim_phase = true;
        s.owed = false;
        return false;
    case PRELAUNCH:
    case LANDED:
        s.sim_phase = false;
        s.owed      = false;
        return false;
    case READY:
        if (!s.sim_phase) return false;
        s.sim_phase = false;
        s.owed      = true;
        return true;
    default:   // INITIALIZATION (an FC reset, decided later) or a mag cal
        return false;
    }
}

enum class Outcome : uint8_t
{
    None    = 0,   // nothing owed, or the launch-edge write is still out
    Cleared = 1,
    Failed  = 2,
};

// Try the owed clear once the launch-edge write is out of the way.
// settled(): the flush task's INFLIGHT write is neither staged nor running.
// clear():   writes the token as none and says whether it took.
template <typename Settled, typename Clear>
inline Outcome service(State& s, Settled&& settled, Clear&& clear)
{
    if (!s.owed || !settled()) return Outcome::None;
    s.owed = false;
    return clear() ? Outcome::Cleared : Outcome::Failed;
}

}  // namespace SimTokenRetire
