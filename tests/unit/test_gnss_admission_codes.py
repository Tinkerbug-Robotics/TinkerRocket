"""The flight snapshot's gnss_admission byte: every code GnssAscentGate.h writes has a name in
the log decoder (Data_Analysis/plot_flight_data_mini.py), so a new admission reason never
reads as "unknown" in the flight report (#1707 added 7 and 8)."""

from __future__ import annotations

import re
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))

import plot_flight_data_mini as pfd  # noqa: E402

GATE_H = REPO_ROOT / "tinkerrocket-idf" / "components" / "TR_KinematicChecks" / "GnssAscentGate.h"


def gate_codes():
    src = GATE_H.read_text()
    codes = {m.group(1): int(m.group(2), 0)
             for m in re.finditer(r"static constexpr uint8_t (CODE_\w+)\s*=\s*(0x[0-9A-Fa-f]+|\d+);", src)}
    return {k: v for k, v in codes.items() if not k.endswith("_BIT")}


def test_every_code_the_gate_writes_has_a_name():
    codes = gate_codes()
    assert len(codes) == 8, codes
    for name, value in codes.items():
        assert value in pfd.SNAPSHOT_GNSS_ADMISSION, (name, value)


def test_the_low_nibble_holds_them_all():
    assert max(gate_codes().values()) <= 0x0F


def test_the_imu_and_no_reference_names():
    codes = gate_codes()
    assert pfd.SNAPSHOT_GNSS_ADMISSION[codes["CODE_IMU_AGREED"]] == "admitted_imu_agreed"
    assert pfd.SNAPSHOT_GNSS_ADMISSION[codes["CODE_NO_REFERENCE"]] == "admitted_no_reference"
    # every admission reads as admitted (replays test != "held_out")
    for v in codes.values():
        n = pfd.SNAPSHOT_GNSS_ADMISSION[v]
        assert n in ("pad", "held_out") or n.startswith("admitted_"), n
