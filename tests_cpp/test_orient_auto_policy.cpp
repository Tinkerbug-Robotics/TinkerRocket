// #1785: on AUTO, a board mounted along an axis keeps that axis on a rail up
// to 20 deg from vertical (flight_computer/main/orient_auto_policy.h), and
// flight stabilization does not steer in the exact rotation a steeper rail or an off-axis
// mount gives.
//
// With the snap at 15 deg, a correctly mounted board on a rail of 15-20 deg
// was taken for an off-axis mount: the FC built a rocket +X straight up on the
// pad, the rail angle off the airframe, and the flight stabilization tilt latch read low
// by that angle for the flight.
//
// These tests run the decision with the real TR_Orientation (the nearest-axis
// residual, the axis codes, the exact rotation), as main.cpp's
// handleOrientationEstimate does, at the rails the issue names, leaning every
// way.

#include <gtest/gtest.h>

#include <cmath>

#include "TR_Orientation.h"
#include "flight_stabilization_gate_policy.h"
#include "orient_auto_policy.h"

using OrientAuto::Decision;

namespace {

constexpr float kDeg = 3.14159265f / 180.0f;

// Pad "up" in a board's frame: its nose (`nose`, a unit board axis or any
// unit vector) tilted `tilt_deg` from vertical, leaning toward `lean_deg`
// about it.
void upInBoard(const float nose[3], float tilt_deg, float lean_deg, float up[3])
{
    // two unit vectors at right angles to the nose
    float a[3] = {0.0f, 0.0f, 0.0f};
    const int k = std::fabs(nose[0]) < 0.9f ? 0 : 1;
    a[k] = 1.0f;
    const float d = a[0] * nose[0] + a[1] * nose[1] + a[2] * nose[2];
    for (int i = 0; i < 3; ++i) a[i] -= d * nose[i];
    const float na = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    for (int i = 0; i < 3; ++i) a[i] /= na;
    const float b[3] = {nose[1] * a[2] - nose[2] * a[1], nose[2] * a[0] - nose[0] * a[2], nose[0] * a[1] - nose[1] * a[0]};
    const float t = tilt_deg * kDeg, l = lean_deg * kDeg;
    for (int i = 0; i < 3; ++i)
        up[i] = std::cos(t) * nose[i] + std::sin(t) * (std::cos(l) * a[i] + std::sin(l) * b[i]);
}

// main.cpp's handleOrientationEstimate on AUTO, its decision only: the
// measurement in the active frame `R` (board to rocket), un-rotated into the
// board's, against the nearest axis.
Decision window(const float R[9], uint8_t active_code, uint8_t active_mode, const float up_board[3],
                uint8_t* code_out = nullptr)
{
    float up_rocket[3];
    for (int r = 0; r < 3; ++r)
        up_rocket[r] = R[3 * r] * up_board[0] + R[3 * r + 1] * up_board[1] + R[3 * r + 2] * up_board[2];
    float cx = up_rocket[0];
    if (cx > 1.0f) cx = 1.0f;
    if (cx < -1.0f) cx = -1.0f;
    const float off_deg = std::acos(cx) / kDeg;
    float n_board[3];
    for (int c = 0; c < 3; ++c)
        n_board[c] = R[c] * up_rocket[0] + R[3 + c] * up_rocket[1] + R[6 + c] * up_rocket[2];
    float residual = 0.0f;
    const uint8_t code = orientNearestNoseCode(n_board, &residual);
    if (code_out) *code_out = code;
    const bool exact = active_mode == ORIENT_MODE_AUTO_EXACT;
    return OrientAuto::decide(off_deg, residual, code == active_code && !exact, exact);
}

const float kNoseX[3] = {1.0f, 0.0f, 0.0f};

TEST(OrientAuto, aBoardAlongItsAxisKeepsItOnAnyRailUpTo20Degrees)
{
    float I[9];
    orientCodeToMatrix(ORIENT_CODE_IDENTITY, I);
    for (float rail : {0.0f, 4.9f, 10.0f, 15.1f, 16.0f, 18.0f, 19.9f})
        for (float lean : {0.0f, 45.0f, 90.0f, 135.0f, 180.0f, 270.0f})
        {
            float up[3];
            upInBoard(kNoseX, rail, lean, up);
            EXPECT_EQ(window(I, ORIENT_CODE_IDENTITY, ORIENT_MODE_AUTO_SNAP, up), Decision::Keep)
                << "rail " << rail << " lean " << lean;
        }
}

TEST(OrientAuto, aRailSteeperThan20DegreesGivesTheExactRotation)
{
    float I[9];
    orientCodeToMatrix(ORIENT_CODE_IDENTITY, I);
    for (float rail : {20.5f, 25.0f, 30.0f})
        for (float lean : {0.0f, 45.0f, 90.0f, 180.0f})
        {
            float up[3];
            upInBoard(kNoseX, rail, lean, up);
            EXPECT_EQ(window(I, ORIENT_CODE_IDENTITY, ORIENT_MODE_AUTO_SNAP, up), Decision::Exact)
                << "rail " << rail << " lean " << lean;
        }
}

TEST(OrientAuto, beforeTheFixARailPast15DegreesGaveTheExactRotation)
{
    // the old tolerance, by the same decision
    float up[3];
    upInBoard(kNoseX, 16.0f, 30.0f, up);
    float cx = up[0];
    const float off = std::acos(cx) / kDeg;
    float residual = 0.0f;
    orientNearestNoseCode(up, &residual);
    EXPECT_GT(residual, 15.0f);
    EXPECT_LE(residual, OrientAuto::kSnapDeg);
    const bool old_snap = residual <= 15.0f;
    EXPECT_FALSE(old_snap) << "before: exact at 16 deg";
    EXPECT_EQ(OrientAuto::decide(off, residual, false, false), Decision::Snap) << "now: the axis";
}

TEST(OrientAuto, aBoardMountedAlongAnotherAxisSnapsToItOnASteepRail)
{
    // the boot frame identity, the board's nose its -Z, an 18 deg rail
    float I[9];
    orientCodeToMatrix(ORIENT_CODE_IDENTITY, I);
    const float nose[3] = {0.0f, 0.0f, -1.0f};
    float up[3];
    upInBoard(nose, 18.0f, 60.0f, up);
    uint8_t code = 0;
    ASSERT_EQ(window(I, ORIENT_CODE_IDENTITY, ORIENT_MODE_DEFAULT, up, &code), Decision::Snap);
    // that code takes the board's -Z to rocket +X
    float R[9];
    orientCodeToMatrix(code, R);
    EXPECT_NEAR(R[0] * nose[0] + R[1] * nose[1] + R[2] * nose[2], 1.0f, 1e-5f);
    // and the next window, in that frame, keeps it
    EXPECT_EQ(window(R, code, ORIENT_MODE_AUTO_SNAP, up), Decision::Keep);
}

TEST(OrientAuto, anOffAxisMountPast20DegreesIsExactAndOneWithinItKeepsTheAxis)
{
    float I[9];
    orientCodeToMatrix(ORIENT_CODE_IDENTITY, I);
    // the nose 25 deg off +X, on a vertical rail
    float nose25[3], nose18[3];
    upInBoard(kNoseX, 25.0f, 0.0f, nose25);
    upInBoard(kNoseX, 18.0f, 0.0f, nose18);
    EXPECT_EQ(window(I, ORIENT_CODE_IDENTITY, ORIENT_MODE_AUTO_SNAP, nose25), Decision::Exact);
    float R[9];
    ASSERT_TRUE(orientMatrixFromNoseVector(nose25, R));
    EXPECT_EQ(window(R, ORIENT_CODE_IDENTITY, ORIENT_MODE_AUTO_EXACT, nose25), Decision::Keep)
        << "the exact frame stands once applied";
    // 18 deg off-axis: the cost of the wider snap, taken for the axis
    EXPECT_EQ(window(I, ORIENT_CODE_IDENTITY, ORIENT_MODE_AUTO_SNAP, nose18), Decision::Keep);
}

TEST(OrientAuto, anExactFrameSnapsBackOnceTheRailIsWithin20Degrees)
{
    // the rail paused steep while raised (exact), then upright: the axis again
    float I[9];
    orientCodeToMatrix(ORIENT_CODE_IDENTITY, I);
    float steep[3];
    upInBoard(kNoseX, 30.0f, 90.0f, steep);
    float R[9];
    ASSERT_TRUE(orientMatrixFromNoseVector(steep, R));
    float upright[3];
    upInBoard(kNoseX, 8.0f, 90.0f, upright);
    EXPECT_EQ(window(R, ORIENT_CODE_IDENTITY, ORIENT_MODE_AUTO_EXACT, upright), Decision::Snap);
}

TEST(OrientAuto, aSteepRailThenALegalOneGivesTheAxisBack)
{
    // #1785's review: the rail paused at 22 deg (exact), then set at 18 deg in
    // the same lean, 4 deg from the exact frame's +X. The axis, not the 22 deg
    // frame, is the one launch latches.
    float I[9];
    orientCodeToMatrix(ORIENT_CODE_IDENTITY, I);
    float steep[3], legal[3];
    upInBoard(kNoseX, 22.0f, 40.0f, steep);
    upInBoard(kNoseX, 18.0f, 40.0f, legal);
    ASSERT_EQ(window(I, ORIENT_CODE_IDENTITY, ORIENT_MODE_AUTO_SNAP, steep), Decision::Exact);
    float R[9];
    ASSERT_TRUE(orientMatrixFromNoseVector(steep, R));
    EXPECT_EQ(window(R, ORIENT_CODE_IDENTITY, ORIENT_MODE_AUTO_EXACT, legal), Decision::Snap);
    // a 25 deg mount moved 4 deg on the rail stays exact: still past 20
    float mount25[3], moved[3];
    upInBoard(kNoseX, 25.0f, 0.0f, mount25);
    upInBoard(kNoseX, 29.0f, 0.0f, moved);
    ASSERT_TRUE(orientMatrixFromNoseVector(mount25, R));
    EXPECT_EQ(window(R, ORIENT_CODE_IDENTITY, ORIENT_MODE_AUTO_EXACT, moved), Decision::Keep);
}

TEST(OrientAuto, theDecisionAtItsEdges)
{
    EXPECT_EQ(OrientAuto::decide(5.0f, 5.0f, false, false), Decision::Keep) << "within the accept angle";
    EXPECT_EQ(OrientAuto::decide(5.01f, 20.0f, false, false), Decision::Snap);
    EXPECT_EQ(OrientAuto::decide(5.01f, 20.0f, true, false), Decision::Keep);
    EXPECT_EQ(OrientAuto::decide(5.01f, 20.01f, true, false), Decision::Exact);
    // an exact frame: the axis within 20 deg, before the accept angle
    EXPECT_EQ(OrientAuto::decide(3.0f, 20.0f, false, true), Decision::Snap);
    EXPECT_EQ(OrientAuto::decide(3.0f, 20.01f, false, true), Decision::Keep);
    EXPECT_EQ(OrientAuto::decide(10.0f, 20.01f, false, true), Decision::Exact);
    EXPECT_EQ(OrientAuto::decide(NAN, NAN, true, false), Decision::Exact) << "as before: no snap on a bad window";
}

TEST(OrientAuto, flightStabilizationDoesNotSteerInTheExactFrame)
{
    EXPECT_FALSE(OrientAuto::flightStabilizationTrustsFrame(ORIENT_MODE_AUTO_EXACT));
    for (uint8_t m : {ORIENT_MODE_DEFAULT, ORIENT_MODE_MANUAL, ORIENT_MODE_AUTO_SNAP})
        EXPECT_TRUE(OrientAuto::flightStabilizationTrustsFrame(m)) << int(m);

    FlightStabilizationGatePolicy::Inputs in;
    in.ekf_initialized = in.ekf_healthy = in.have_ref_pos = in.origin_valid = true;
    in.heading_trusted = true;
    in.tilt_latched = false;
    in.speed_mps = 50.0f;
    in.min_speed_mps = 15.0f;
    EXPECT_EQ(FlightStabilizationGatePolicy::inhibitFlags(in), 0u) << "the frame trusted by default";
    in.frame_trusted = OrientAuto::flightStabilizationTrustsFrame(ORIENT_MODE_AUTO_EXACT);
    EXPECT_EQ(FlightStabilizationGatePolicy::inhibitFlags(in), FlightStabilizationGatePolicy::GF_NO_HEADING);
}

}  // namespace
