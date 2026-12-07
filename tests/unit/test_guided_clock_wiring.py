"""#1786: when guidance comes back after a drop-out, the guided branch's step starts over.

The guided branch of the INFLIGHT servo block took the guidance law's step from the time since its last pass, and its
roll PID took its own from the time since its last call, so the first guided pass after a drop-out stepped by the whole
outage. The rule is guided_clock_policy.h's (host-tested in tests_cpp/test_guided_clock_policy.cpp). These tests check
that main.cpp gives the guidance law and the roll PID the rule's one step, restarts the PID's derivative on the return,
and clears guidance_active on every pass without guidance, which is what the rule reads as "the last pass was not
guided". main.cpp is not host-built, so they read the source.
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


def block_after(src, head, start=0):
    i = src.index(head, start)
    j = src.index("{", i + len(head) - 1)
    depth, k = 0, j
    while True:
        depth += (src[k] == "{") - (src[k] == "}")
        k += 1
        if depth == 0:
            return src[j:k], k


def guided_branch(src):
    return block_after(src, "if (coast_guidance_active) {")[0]


def test_the_guidance_law_and_the_roll_pid_share_the_rules_step():
    src = code()
    assert '#include "guided_clock_policy.h"' in src
    guided = guided_branch(src)
    clock = ("static uint32_t prev_guidance_us = 0; const bool guid_resumed = !guidance_active; "
             "uint32_t now_us_guid = (uint32_t)esp_timer_get_time(); const float guid_dt = GuidedClock::stepS( "
             "guidance_active, now_us_guid, prev_guidance_us, (float)flight_loop_period * 1e-6f); "
             "prev_guidance_us = now_us_guid;")
    assert guided.count(clock) == 1
    update = "guidance.update(guid_pos, vel_ned_guid, guid_dt);"
    roll = ("if (guid_resumed) { roll_rate_pid_standalone.restartDerivative(-roll_rate_dps); } "
            "float roll_fin_cmd = roll_rate_pid_standalone.computePID( config::ROLL_RATE_SET_POINT, "
            "-roll_rate_dps, guid_dt);")
    assert guided.count(update) == 1 and guided.count(roll) == 1
    # read before this pass sets it: guidance_active is still the last pass's
    assert guided.index(clock) < guided.index(update) < guided.index(roll) < guided.index("guidance_active = true;")
    # the clock is the guided branch's alone, and the guided branch's PID never takes its own clock
    assert src.count("prev_guidance_us") == guided.count("prev_guidance_us")
    assert "roll_rate_pid_standalone.computePID( config::ROLL_RATE_SET_POINT, -roll_rate_dps);" not in src
    assert src.count("GuidedClock::stepS(") == 1


def test_only_the_guided_branch_sets_guidance_active():
    src = code()
    assert src.count("guidance_active = true;") == 1
    assert guided_branch(src).count("guidance_active = true;") == 1


def test_every_inflight_pass_without_guidance_clears_it():
    """Each of these is a pass with no guided step; the next guided one is a return."""
    src = code()
    inflight = src.index("case INFLIGHT: {")
    servo, end = block_after(src, "if (servo_enabled) {", inflight)
    # the servo block's chain, whole: the eject's cut, the hold (restore, delay, speed gate, a disproved frame),
    # a fresh IMU, a stale one; nothing after it
    HOLD = ("else if (reboot_recovery || t_since_launch_ms < roll_delay_ms || !roll_speed_gate_open || "
            "orient_frame_disproved) {")
    cut, e1 = block_after(servo, "if (FinEjectPolicy::cut(fin_eject)) {")
    assert servo[e1:].startswith(" " + HOLD)
    hold, e2 = block_after(servo, HOLD, e1)
    assert servo[e2:].startswith(" else if (ism6_fresh) {")
    fresh, e3 = block_after(servo, "else if (ism6_fresh) {", e2)
    assert servo[e3:].startswith(" else {")
    stale, e4 = block_after(servo, "else {", e3)
    assert servo[e4:] == " }"
    for name, branch in (("the eject's cut", cut), ("the hold", hold), ("a stale IMU", stale)):
        assert "guidance_active = false;" in branch, name
    # a fresh IMU: the guided branch, or the roll-only branch, and nothing after them
    guided, g_end = block_after(fresh, "if (coast_guidance_active) {")
    assert fresh[g_end:].startswith(" else {")
    roll_only, r_end = block_after(fresh, "else {", g_end)
    assert fresh[r_end:] == " }"
    assert "guidance_active = false;" in roll_only
    assert servo.count("guidance_active = false;") == 4
    # servo control off from the app (a sim, or a restored flight's command window): no servo pass at all, and the
    # roll-only controller starts clean when it comes back
    assert src[end:].startswith(" else { servo_control.resetPID(); guidance_active = false; }")


def test_turning_guidance_off_keeps_the_handbacks_reset():
    """#568 resets the roll-only controller when guidance hands back; the command clears the flag that reset reads."""
    disable = block_after(code(), "else if (out_pending_command == GUIDANCE_DISABLE) {")[0]
    assert disable.startswith("{ guidance_enabled = false; if (guidance_active) { servo_control.resetPID(); } "
                              "guidance_active = false;")


def test_a_new_flight_starts_its_guided_clock_over():
    src = code()
    for head in ("static void resetFlightStateForSim(const char* edge) {",
                 "static void enterInflight(uint32_t now_ms, const char* from_state) {"):
        assert "guidance_active = false;" in block_after(src, head)[0], head
