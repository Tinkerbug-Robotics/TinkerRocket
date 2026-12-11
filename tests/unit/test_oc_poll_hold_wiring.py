"""#1730: the FC starts no Out Computer poll while a launch detector is counting.

The poll, and the app command it carries, run on the flight loop ahead of launch detection; a config command whose
reads time out holds the loop about 0.3 s. loop_fc() now holds the poll while TR_KinematicChecks::launchCounting()
is true (oc_poll_hold.h, host-tested in tests_cpp/test_oc_poll_hold.cpp), polls again after OcPollHold::kMaxHoldMs
with no launch, and logs a command pass that holds the loop past OcPollHold::kSlowPassLogUs. main.cpp is not
host-built, so these tests read its source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")


def code():
    with open(MAIN_CPP) as fh:
        text = fh.read()
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    return re.sub(r"\s+", " ", text)


POLL_IF = ("if ((rocket_state != INFLIGHT || sensor_collector.isSimActive() || recovery_poll_window) "
           "&& oc_poll_action != OcPollHold::Action::Hold "
           "&& (now_ms - out_ready_request_time_ms) > 250U")


def test_main_includes_the_policy():
    assert '#include "oc_poll_hold.h"' in code()


def test_the_poll_waits_while_a_launch_detector_counts():
    src = code()
    assert POLL_IF in src
    step = src.index("const OcPollHold::Action oc_poll_action = "
                     "OcPollHold::step(oc_poll_hold, kinematics.launchCounting(), now_ms);")
    assert step < src.index(POLL_IF)
    assert "static OcPollHold::State oc_poll_hold;" in src


def test_a_hold_past_the_cap_is_logged_once():
    src = code()
    assert re.search(r"if \(oc_poll_action == OcPollHold::Action::PollPastCap && "
                     r"OcPollHold::reportCap\(oc_poll_hold\)\) \{ ESP_LOGW\(", src)


def test_a_slow_command_pass_is_logged_after_the_bus_is_released():
    src = code()
    give = src.index("if (oc_polled) { xSemaphoreGive(i2c_bus_mutex);")
    tail = src[give:give + 600]
    assert "const uint32_t oc_pass_us = time_us() - oc_poll_t0_us;" in tail
    assert "if (oc_cmd_dispatched && oc_pass_us > OcPollHold::kSlowPassLogUs)" in tail
    poll = src.index(POLL_IF)
    assert "oc_poll_t0_us = time_us();" in src[poll:poll + 400]


def test_only_a_dispatched_command_marks_the_pass():
    src = code()
    take = src.index("if (oc_cmd_dedup.take(oc_polled, out_pending_command, out_pending_epoch) != 0U) {")
    assert src.count("oc_cmd_dispatched = true;") == 1
    assert take < src.index("oc_cmd_dispatched = true;") < take + 200
