"""#1732: the barometric pad datum follows slowly in PRELAUNCH instead of freezing at its entry.

GroundRefFreeze::trackedDatum is host-tested in tests_cpp/test_ground_ref_freeze.cpp (an hour of weather, a carry to
the pad, a launch from PRELAUNCH); the FC's main.cpp is not host-built, so this reads the datum block: PRELAUNCH is a
tracking state, and a Track verdict (trackedDatum) and a hold's edge (heldDatum) take follow off only in PRELAUNCH.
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
    text = re.sub(r"\s+", " ", text)
    return re.sub(r"\s+\)", ")", re.sub(r"\(\s+", "(", text))


FC = code(FC_MAIN)


def test_prelaunch_tracks_the_datum():
    assert ("if (bmp_latest_si.pressure > 0.0f && (rocket_state == INITIALIZATION || rocket_state == READY || "
            "rocket_state == MAG_CALIBRATION || rocket_state == PRELAUNCH)) {") in FC


def test_a_track_verdict_follows_slowly_only_in_prelaunch():
    track = FC[FC.index("case GroundRefFreeze::Verdict::Track:"):]
    track = track[:track.index("break;")]
    assert ("ground_pressure_pa = GroundRefFreeze::trackedDatum(ground_ref_freeze, ground_pressure_pa, "
            "bmp_latest_si.time_us, bmp_latest_si.pressure, rocket_state != PRELAUNCH);") in track


def test_the_hold_rolls_back_outside_prelaunch_and_nothing_else_writes_the_datum():
    assert ("case GroundRefFreeze::Verdict::FreezeEdge: { ground_pressure_pa = GroundRefFreeze::heldDatum("
            "ground_ref_freeze, ground_pressure_pa, rocket_state != PRELAUNCH);") in FC
    writes = re.findall(r"(?<![\w.>])(?<!float )ground_pressure_pa = ", FC)
    assert len(writes) == 3   # the Track follower, the hold's edge, the snapshot restore
