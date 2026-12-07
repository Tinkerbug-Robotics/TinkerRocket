#pragma once

#include <stdint.h>

#include "RocketComputerTypes.h"
#include "flight_token_policy.h"

// #1714: which of the FC's edges into INFLIGHT write the #1176 flight token
// INFLIGHT (main.cpp's W2)?
//
// W2 used to run on the PRELAUNCH -> INFLIGHT edge alone. The FC has three
// more ways into INFLIGHT, and none passes through PRELAUNCH: a launch
// detected in READY (#382: fewer than 4 satellites, or the OC not ready), in
// INITIALIZATION (a barometer dead at power-up), and in MAG_CALIBRATION. After
// any of them the token still read ARMED or NONE. An OC reset that reads as a
// power-on (the S3 reports a chip brownout as one) then found nothing to
// restore: tier 1 (rail_restore_policy.h) refuses a power-on and tier 2
// (flight_token_policy.h) refuses any token that is not INFLIGHT. The OC
// booted idle for the rest of the flight: no log, no telemetry, and on a
// board with an arm-consent pin (the V10 board, the Beetle) no consent for the
// FC, which flies on under its own power hold and fires into an arm path that
// cannot close.
//
// WHY THE EDGE WAS PRELAUNCH-ONLY. The flush task writes W2 with the attempt
// count at zero: a new flight gets a full restore budget. A restored flight
// also enters INFLIGHT with no PRELAUNCH behind it, and a W2 on that edge would
// refill the budget that bounds repeated restores (kMaxPoweronRestores). So the
// rule keys on what each edge can be:
//   - PRELAUNCH, READY, MAG_CALIBRATION -> INFLIGHT: always a launch. A
//     restored FC goes straight to INFLIGHT from its setup and never reports
//     READY first (the FC's READY case says so), and READY -> MAG_CALIBRATION
//     is a ground-only excursion. Written as before: state, frame, zero
//     attempts.
//   - INITIALIZATION -> INFLIGHT: the dead-barometer launch, or a restore. An
//     FC restoring a flight reports INITIALIZATION while it decides, and the
//     OC's own boot starts its previous-state tracker at INITIALIZATION, so the
//     first INFLIGHT frame after an OC reset in flight reads as this edge too.
//     Written only when the stored token is not INFLIGHT already. A restore
//     always finds it INFLIGHT (tier 2 restores nothing else, and a tier-1
//     restore of a stamped flight finds its own), so a restored flight never
//     refills its budget. A token that is not INFLIGHT has no budget to
//     refill: no tier-2 restore has used any of it. An OC fault reset that
//     tier 1 restored before the launch's own write landed writes it here.
//     Except on a boot the token itself powered (tier 2): that boot restores
//     the token's own flight, and its split-brain guard retires the token when
//     the FC reports anything but INFLIGHT for kTokenClearFloorMs (10 s). An FC
//     that took longer than that to come back INFLIGHT would otherwise find
//     the token gone and stamp a fresh one, a full budget on every power-on
//     reset. That boot writes nothing on this edge.
//   - Anything else into INFLIGHT (the FC never goes from LANDED to INFLIGHT):
//     no write.
//
// What it still leaves: an OC reset between the launch and the flush task's
// write (tens of milliseconds) still finds no INFLIGHT token; and a
// dead-barometer launch while an older flight's token sits INFLIGHT with its
// budget spent flies with that spent budget.
//
// Pure, so tests_cpp/test_token_launch_edge_policy.cpp can run the table.

namespace TokenLaunchEdge {

enum class Stamp : uint8_t
{
    None           = 0,   // not an edge into INFLIGHT, or not one W2 covers
    Always         = 1,   // a launch: write the token INFLIGHT
    UnlessInflight = 2,   // a launch or a restore: write it only if it is not INFLIGHT already
};

// The OC's previous view of the FC's state and the one it just read.
// token_powered_boot: tier 2 raised the FC rail on this boot (main.cpp's
// boot_token_powered, latched for the session).
inline Stamp onEdge(RocketState prev, RocketState state, bool token_powered_boot)
{
    if (state != INFLIGHT || prev == INFLIGHT) return Stamp::None;
    switch (prev)
    {
    case PRELAUNCH:
    case READY:
    case MAG_CALIBRATION:
        return Stamp::Always;
    case INITIALIZATION:
        return token_powered_boot ? Stamp::None : Stamp::UnlessInflight;
    default:
        return Stamp::None;
    }
}

// The flush task's verdict on a staged write, once it has read the stored
// token. A token that cannot be read (absent, corrupt, CRC bad) is not
// INFLIGHT as far as tier 2 can tell, so it is written.
inline bool shouldWrite(Stamp stamp, bool token_valid, uint8_t token_state)
{
    switch (stamp)
    {
    case Stamp::Always:
        return true;
    case Stamp::UnlessInflight:
        return !(token_valid && token_state == FlightTokenPolicy::kTokInflight);
    default:
        return false;
    }
}

}  // namespace TokenLaunchEdge
