"""#1726: rescue mode needs the OC's definitive "no flight", not just an answered status query.

mayEnterRescue (fc_rescue_policy.h) is host-tested in tests_cpp/test_fc_rescue_policy.cpp; the FC's main.cpp is not
host-built, so this reads the call site: the snapshot ask's answered_no_flight reaches OcCheck.said_no_flight, and
nothing else sets it.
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


def test_the_rescue_ask_carries_the_definitive_no_flight():
    start = FC.index("static bool fcRescueTryEnter() {")
    body = FC[start:FC.index("if (!mayEnterRescue(fc_rescue_boot, oc))", start)]
    assert "OcCheck oc = {};" in body
    assert "const OcSnapshotAnswer ask = fcAskOcForFlightSnapshot();" in body
    assert "oc.flight_to_resume = ask.valid;" in body
    assert "oc.said_no_flight = ask.answered_no_flight;" in body
    assert FC.count("said_no_flight") == 1
