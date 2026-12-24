#pragma once

#include <stdint.h>

#include "TR_Orientation.h"   // ORIENT_MODE_*

// #1785: on AUTO, what one still pad window does to the board-to-rocket frame.
//
// On AUTO (the default) the FC re-derives the board-to-rocket rotation from
// pad gravity in READY and PRELAUNCH, and launch latches the frame. Each still
// window gives pad "up" in the rocket frame:
//   - within kAcceptDeg of rocket +X: the frame stands (rail tilt, noise);
//   - otherwise, within kSnapDeg of a board axis: the board is mounted along
//     that axis, on a tilted rail, and the frame snaps to it;
//   - further: the exact shortest-arc rotation that turns pad "up" into +X,
//     for a board mounted off-axis.
// An exact frame gives way to the axis as soon as pad "up" is within kSnapDeg
// of it, even when it is within kAcceptDeg of the exact frame's own +X: a rail
// paused steep while being raised, then set at a legal angle, would otherwise
// keep the steep rail's frame for the flight.
// Gravity alone cannot tell a board mounted off-axis from one mounted along an
// axis on a tilted rail. With the snap at 15 deg, a correctly mounted board on
// a rail of 15-20 deg was taken for an off-axis mount, and the FC built a
// rocket +X that pointed straight up on the pad, the rail angle off the
// airframe. Launch latched it. The flight stabilization tilt latch then read low by up to
// the rail angle, the apogee pitch voter's pitch was offset, and the roll rate
// took in sin(rail angle) of a transverse rate.
//
// The snap is now 20 deg: the steepest launch angle these rockets fly, and the
// high-power safety codes' limit (within 20 deg of vertical). A board mounted
// along an axis keeps that axis on any rail up to it, whatever the rail did
// before. The cost is a board mounted 15-20 deg off an axis (5-15 already
// snapped): it now snaps to the axis, and the frame is that far off the
// airframe, with flight stabilization trusting it. No manual code describes such a mount
// either (the 24 are axis-aligned): a board meant to fly flight stabilization has to be
// mounted along an axis.
//
// A rail steeper than 20 deg (the model-rocket code allows 30) still gives the
// exact rotation on AUTO, and so does a mount further than 20 deg off an axis.
// Flight stabilization does not steer in that frame (flightStabilizationTrustsFrame), since its tilt
// latch reads the airframe's tilt wrong there; roll control still runs in it.
//
// Pure so tests_cpp/test_orient_auto_policy.cpp can run it with the real
// TR_Orientation.
namespace OrientAuto {

inline constexpr float kAcceptDeg = 5.0f;   // pad "up" this close to rocket +X: the frame stands
inline constexpr float kSnapDeg = 20.0f;    // this close to a board axis: that axis (was 15)

enum class Decision : uint8_t {
    Keep,    // the frame stands
    Snap,    // to the nearest board axis (ORIENT_MODE_AUTO_SNAP)
    Exact,   // the exact rotation (ORIENT_MODE_AUTO_EXACT)
};

// One still window on AUTO. off_deg: pad "up" from rocket +X in the active
// frame; residual_deg: from the nearest board axis; same_axis: that axis is
// the active frame's, and the frame is snapped, not exact; exact: the active
// frame is the exact rotation.
inline constexpr Decision decide(float off_deg, float residual_deg, bool same_axis, bool exact)
{
    return (exact && residual_deg <= kSnapDeg) ? Decision::Snap   // the axis, as soon as it is within reach
         : off_deg <= kAcceptDeg               ? Decision::Keep
         : residual_deg <= kSnapDeg            ? (same_axis ? Decision::Keep : Decision::Snap)
                                               : Decision::Exact;
}

// Whether flight stabilization may steer in the frame launch latched: not AUTO's exact
// rotation, which a rail steeper than kSnapDeg gives as well as an off-axis
// mount.
inline constexpr bool flightStabilizationTrustsFrame(uint8_t b2r_mode)
{
    return b2r_mode != ORIENT_MODE_AUTO_EXACT;
}

}  // namespace OrientAuto
