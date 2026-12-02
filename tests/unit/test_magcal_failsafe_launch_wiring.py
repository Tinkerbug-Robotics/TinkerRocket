"""#1731: the mag-cal launch failsafe latches launch_flag before it enters INFLIGHT.

The detector is skipped for all of MAG_CALIBRATION (and MAG_CAL_START resets the kinematics), so when the failsafe
fires on a short burn with a gentle coast, nothing latches launch_flag afterwards: no apogee vote, no backstop, no
drogue, no main. What that costs is host-tested in tests_cpp/test_kinematic_checks.cpp
(Launch_LatchedByTheCaller_GentleCoast_StillCallsApogee); the FC's main.cpp is not host-built, so this reads it.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
FC_MAIN = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")


def code(path):
    with open(path) as fh:
        text = fh.read()
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    return re.sub(r"\s+", " ", text)


FC = code(FC_MAIN)


def test_the_failsafe_latches_launch_before_entering_inflight():
    assert FC.count('magCalEndSession("launch during calibration");') == 1
    tail = FC[FC.index('magCalEndSession("launch during calibration");'):]
    tail = tail[:tail.index("break;")]
    assert tail.index("kinematics.launch_flag = true;") < tail.index('enterInflight(now_ms, "MAG_CALIBRATION");')


def test_enter_inflight_does_not_clear_the_latch():
    start = FC.index("static void enterInflight(uint32_t now_ms, const char* from_state) {")
    body = FC[start:FC.index("static void ", start + 10)]
    assert "launch_flag = false" not in body
    assert "kinematics.reset()" not in body
