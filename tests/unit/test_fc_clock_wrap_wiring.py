"""#1719: the out computer resets its dedup baselines at once when the FC's 32-bit microsecond clock wraps.

DedupRebootPolicy::isWrap and the three-argument onFrame are host-tested in tests_cpp/test_dedup_reboot_policy.cpp
(a flight through the wrap loses no frames). The OC's main.cpp is not host-built, so this reads the call site.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
OC_MAIN = os.path.join(ROOT, "tinkerrocket-idf", "projects", "out_computer", "main", "main.cpp")


def code(path):
    with open(path) as fh:
        text = fh.read()
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    text = re.sub(r"\s+", " ", text)
    return re.sub(r"\s+\)", ")", re.sub(r"\(\s+", "(", text))


OC = code(OC_MAIN)


def test_the_frame_check_recognises_the_wrap():
    assert "const bool wrapped = DedupRebootPolicy::isWrap(time_us, max_time_us, REBOOT_BACKSTEP_US);" in OC
    assert "switch (reboot_policy.onFrame(far_backstep, wrapped, millis()))" in OC
    assert OC.count("reboot_policy.onFrame(") == 1
