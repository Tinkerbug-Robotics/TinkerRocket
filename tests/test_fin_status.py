"""The low-rate actuator record and the flight-stabilization frame's active saturation bits."""
from __future__ import annotations

import struct
import sys

import pytest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))

from plot_flight_data_mini import (  # noqa: E402
    GUID_FLAG_ACTIVE,
    GUID_FLAG_REASONS,
    MSG_FIN_STATUS,
    MSG_FLIGHT_STABILIZATION_ID,
    MSG_FLIGHT_STABILIZATION_TELEM,
    crc16,
    parse_binary_file,
)

SYNC = b"\xAA\x55\xAA\x55"


def _frame(msg_type: int, payload: bytes) -> bytes:
    head = bytes([msg_type, len(payload)]) + payload
    return SYNC + head + struct.pack(">H", crc16(head))


def _parse(tmp_path: Path, frames: bytes):
    path = tmp_path / "synthetic.bin"
    path.write_bytes(frames)
    return parse_binary_file(str(path))


def test_fin_status_frame_decodes_final_command_and_pulse(tmp_path: Path):
    payload = struct.pack(
        "<I4h4HBB",
        1_000_000,
        100, -200, 300, -400,
        1100, 1200, 1300, 1400,
        0x5B,  # flight-stabilization|servo|physical-sat + mixer mask 0x5
        1,
    )
    _records, stats, _config = _parse(tmp_path, _frame(MSG_FIN_STATUS, payload))
    assert stats["good_crc"] == 1
    recs = _records["FinStatus"]
    assert len(recs) == 1
    r = recs[0]
    assert r["fin_cmd"] == [1.0, -2.0, 3.0, -4.0]
    assert r["fin_pulse_us"] == [1100, 1200, 1300, 1400]
    assert r["flight_stabilization_active"] and r["servo_enabled"] and r["phys_sat"]
    assert not r["outputs_locked"]
    assert r["mixer_sat_mask"] == 5
    assert r["version"] == 1


def test_flight_stabilization_saturation_bits_do_not_decode_as_status_reasons(tmp_path: Path):
    active_flags = GUID_FLAG_ACTIVE | (0b0011 << 2) | (1 << 6) | (1 << 7)
    active = struct.pack(
        "<IhhhhhhhB",
        2_000_000, 100, -100, 50, 10, 200, 300, -300, active_flags,
    )
    status_flags = GUID_FLAG_REASONS["too_slow"]
    status = struct.pack(
        "<IhhhhhhhB",
        2_100_000, 0, 0, 50, 0, 0, 0, 0, status_flags,
    )
    records, _stats, _config = _parse(
        tmp_path, _frame(MSG_FLIGHT_STABILIZATION_TELEM, active) + _frame(MSG_FLIGHT_STABILIZATION_TELEM, status)
    )
    g = records["FlightStabilization"]
    assert len(g) == 2

    a = g[0]
    assert a["active"]
    assert a["fin_sat_mask"] == 0b0011
    assert a["accel_sat"] and a["phys_sat"]
    assert not any(a[k] for k in GUID_FLAG_REASONS)

    s = g[1]
    assert not s["active"]
    assert s["too_slow"]
    assert not s["fin_sat_mask"] and not s["accel_sat"] and not s["phys_sat"]


def test_flight_stabilization_id_frame_decodes_high_rate_fields(tmp_path: Path):
    payload = struct.pack(
        "<IHhhhhhh4h4HHhhBHB",
        3_000_000,   # time
        1350,        # qbar Pa
        2500,        # v_total cm/s
        -300, 120,   # alpha/beta cdeg
        150, -250, 30,  # p/q/r deci-dps
        -400, 350, -200, 450,  # fin commands cdeg
        1200, 1300, 1400, 1500,  # pulses us
        4000,        # accel->fin x1000
        -150, 200,   # aim point cm
        1,           # station-keep
        0x01C1,      # active | accel_sat | mixer mask 0b1100 <<4
        1,
    )
    records, stats, _config = _parse(tmp_path, _frame(MSG_FLIGHT_STABILIZATION_ID, payload))
    assert stats["good_crc"] == 1
    r = records["FlightStabilizationID"][0]
    assert r["qbar_pa"] == 1350
    assert r["v_total"] == pytest.approx(25.0)
    assert r["alpha"] == pytest.approx(-3.0)
    assert r["beta"] == pytest.approx(1.2)
    assert r["p"] == pytest.approx(15.0)
    assert r["q"] == pytest.approx(-25.0)
    assert r["r"] == pytest.approx(3.0)
    assert r["fin_cmd"] == [-4.0, 3.5, -2.0, 4.5]
    assert r["fin_pulse_us"] == [1200, 1300, 1400, 1500]
    assert r["accel_to_fin"] == pytest.approx(4.0)
    assert r["target_e"] == pytest.approx(-1.5)
    assert r["target_n"] == pytest.approx(2.0)
    assert r["law"] == 1
    assert r["active"] and r["accel_sat"] and not r["phys_sat"]
    assert r["mixer_sat_mask"] == 0b1100
    assert r["version"] == 1
