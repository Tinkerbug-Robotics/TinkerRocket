"""#1785: on AUTO, a board mounted along an axis keeps it on a rail up to 20 deg, and flight stabilization refuses the exact frame.

With the snap at 15 deg, a correctly mounted board on a rail of 15-20 deg was taken for an off-axis mount: the FC built a
rocket +X straight up on the pad, the rail angle off the airframe, and the flight stabilization tilt latch read low by that angle. The
decision and the frame check are orient_auto_policy.h's (host-tested in tests_cpp/test_orient_auto_policy.cpp, with the
real TR_Orientation). These tests check that main.cpp's handleOrientationEstimate decides through it, that the MANUAL
warning uses the same angle, and that flight stabilization's gate takes the frame's trust, latched at launch and cleared by a sim's
reset. main.cpp is not host-built, so they read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")


def code():
    """main.cpp without its comments, each whitespace run collapsed to one space."""
    with open(MAIN_CPP) as fh:
        src = fh.read()
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//[^\n]*", "", src)
    return re.sub(r"\s+", " ", src)


def block_after(src, head):
    i = src.index(head)
    j = src.index("{", i + len(head) - 1)
    depth, k = 0, j
    while True:
        depth += (src[k] == "{") - (src[k] == "}")
        k += 1
        if depth == 0:
            return src[j:k]


def test_the_old_angles_are_gone():
    src = code()
    assert '#include "orient_auto_policy.h"' in src
    assert "ORIENT_SNAP_TOL_DEG" not in src and "ORIENT_ACCEPT_TOL_DEG" not in src


def test_the_window_decides_through_the_policy():
    body = block_after(code(), "static bool handleOrientationEstimate(const float up_rocket[3]) {")
    assert "if (off_deg > OrientAuto::kSnapDeg && (now_ms - last_warn_ms) > 10000U)" in body, "the MANUAL warning"
    decide = ("const bool active_exact = b2r_active_mode == ORIENT_MODE_AUTO_EXACT; "
              "const OrientAuto::Decision decision = OrientAuto::decide( off_deg, residual_deg, "
              "code == b2r_active_code && !active_exact, active_exact); "
              "if (decision == OrientAuto::Decision::Keep) return false;")
    assert body.count(decide) == 1
    assert ("if (decision == OrientAuto::Decision::Snap) { orientCodeToMatrix(code, R); mode = ORIENT_MODE_AUTO_SNAP; } "
            "else { if (!orientMatrixFromNoseVector(n_board, R)) return false; mode = ORIENT_MODE_AUTO_EXACT;") in body
    # no angle decided here on its own
    assert not re.search(r"(off_deg|residual_deg) <=", body)
    # the residual is taken before the decision, from the board frame
    assert body.index("orientNearestNoseCode(n_board, &residual_deg)") < body.index(decide)


def test_flight_stabilization_takes_the_frames_trust_latched_at_launch():
    src = code()
    assert "static bool flight_stabilization_frame_trusted = false;" in src
    launch = block_after(src, "static void enterInflight(uint32_t now_ms, const char* from_state) {")
    latch = "flight_stabilization_frame_trusted = OrientAuto::flightStabilizationTrustsFrame(b2r_active_mode);"
    assert launch.count(latch) == 1
    assert launch.index("flight_stabilization_heading_trusted = FlightStabilizationGatePolicy::launchHeadingTrusted(") < launch.index(latch)
    assert src.count("gate_in.frame_trusted = flight_stabilization_frame_trusted;") == 1
    gate = src.index("gate_in.frame_trusted = flight_stabilization_frame_trusted;")
    assert gate < src.index("flight_stabilization_inhibit_flags = FlightStabilizationGatePolicy::inhibitFlags(gate_in);", gate)
    reset = block_after(src, "static void resetFlightStateForSim(const char* edge) {")
    assert "flight_stabilization_heading_trusted = false; flight_stabilization_frame_trusted = false;" in reset
    assert src.count("flight_stabilization_frame_trusted =") == 3, "the declaration, the launch, a sim's reset"
