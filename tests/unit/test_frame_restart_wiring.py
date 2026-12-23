"""#1784: after a frame change on the pad the navigation filter starts again at once from the held fix.

A re-snap (or an orientation set from the app) cleared the filter, which then started only on the next fix that passed
gate 3; a re-snap just before ignition could fly the rocket with no navigation filter, or on the raw-filter images with
the raw filter in its old frame (its seed went out at most once a second). The rule is frame_restart_policy.h's
(host-tested in tests_cpp/test_frame_restart_policy.cpp). These tests check that main.cpp marks every frame change
that clears a running filter, records whether the held fix passed gate 3, counts the gyro ring's refill, starts the
filter through the rule from the held fix, and sends the raw filter its seed on the next tick at every start.
main.cpp is not host-built, so they read the source.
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


MARK = "FrameRestart::frameChanged(frame_restart, millis());"


def test_every_frame_change_that_clears_a_running_filter_is_marked():
    src = code()
    assert '#include "frame_restart_policy.h"' in src
    snap = block_after(src, "static bool handleOrientationEstimate(const float up_rocket[3]) {")
    # a running filter, or a restart still pending: marked again
    WHEN = "FrameRestart::marks(frame_restart, ekf_initialized)"
    assert ("if (" + WHEN + ") { ekf_initialized = false; " + MARK) in snap
    # the app's orientation commands: back to AUTO from MANUAL, and a manual code
    assert ("if (" + WHEN + ") { ekf_initialized = false; " + MARK + " } "
            'ESP_LOGI(TAG, "[CFG] IMU orientation: AUTO (pad-gravity detect)");') in src
    assert ("if (changed && " + WHEN + ") { ekf_initialized = false; " + MARK + " } "
            "persistOrientSetting(setting);") in src
    assert src.count(WHEN) == 3
    assert src.count(MARK) == 3
    # every other clear of a running filter is not a frame change
    assert not re.search(r"if \(ekf_initialized\) ekf_initialized = false;", src)


def test_the_held_fix_and_the_rings_refill_are_tracked():
    src = code()
    assert "static FrameRestart::State frame_restart; static bool held_fix_gate3 = false; static uint32_t held_fix_ms = 0;" in src
    gate3 = src.index("const bool gnss_gate3_init =")
    rec = "if (gnss_gate1) { held_fix_gate3 = gnss_gate3_init; held_fix_ms = millis(); }"
    assert src.count(rec) == 1 and gate3 < src.index(rec)
    ring = ("initGyroHead = (initGyroHead + 1) % kInitGyroWin; if (initGyroN < kInitGyroWin) initGyroN++; "
            "FrameRestart::sampleTaken(frame_restart);")
    assert src.count(ring) == 1
    # the ring's sample is taken before the start decides, after the estimator
    assert src.index("if (handleOrientationEstimate(up_rocket)) AutoPadCal::breakRun(auto_pad_cal);") < src.index(ring) < src.index("const bool frame_init =")


def test_the_filter_starts_through_the_rule_from_the_held_fix():
    src = code()
    frame_init = ("const bool frame_init = have_ref_pos && FrameRestart::startNow(frame_restart, millis(), held_fix_gate3, "
                  "held_fix_ms, nav_rest.atRest(), nav_start::onThePad(rocket_state), (uint16_t)kInitGyroWin); "
                  "const bool normal_init = (have_ref_pos && gnss_gate3_init) || frame_init;")
    assert src.count(frame_init) == 1
    start = block_after(src, "if (!frame_hold && (normal_init || degraded_init)) {")
    assert start.startswith("{ EkfGNSSDataLLA init_gnss = ekf_gnss;"), "the held fix"
    assert src.count("FrameRestart::startNow(") == 1


def test_no_start_of_any_kind_while_the_ring_refills():
    """A slow fix on the change's own pass, or a degraded start then, would start from the old frame's gravity."""
    src = code()
    hold = "const bool frame_hold = FrameRestart::holdsStart(frame_restart, (uint16_t)kInitGyroWin);"
    assert src.count(hold) == 1
    assert src.index("const bool degraded_init = nav_start::degradedStartDue(") < src.index(hold) < src.index(
        "if (!frame_hold && (normal_init || degraded_init)) {")
    assert "if (normal_init || degraded_init) {" not in src


def test_every_start_sends_the_seed_on_the_next_tick():
    src = code()
    start = block_after(src, "if (!frame_hold && (normal_init || degraded_init)) {")
    after = start[start.index("ekf.init(ekf_imu, init_gnss, ekf_mag);"):]
    assert after.index("FrameRestart::started(frame_restart);") < after.index(
        "#if TR_RAW_GNSS_SHADOW raw_shadow_seed_ms = 0; #endif")
    assert after.index("#if TR_RAW_GNSS_SHADOW raw_shadow_seed_ms = 0; #endif") < 600, "right after the start"


def test_a_sims_reset_drops_a_pending_restart():
    reset = block_after(code(), "static void resetFlightStateForSim(const char* edge) {")
    assert "ekf_initialized = false; FrameRestart::started(frame_restart); held_fix_gate3 = false;" in reset
