"""The launch ConfigReportData snapshot: decoder, parser, and settings rows."""

from __future__ import annotations

import struct
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))

from flight_report import config_report  # noqa: E402
from flight_report.modules import settings  # noqa: E402
from plot_flight_data_mini import crc16, parse_binary_file  # noqa: E402


def _config_report_payload() -> bytes:
    head = struct.pack("<IBBBB", 12345, 6, 0xFF, 0, 0)
    servo = struct.pack("<4h3h2f", 1, 2, 3, 4, 333, 1000, 2000, -60.0, 60.0)
    fin = struct.pack("<4fBB", 0, 90, 180, 270, 0x05, 0x02)
    flight_stabilization = struct.pack(
        "<8fHBB2fB",
        5.0, 20.0, 4.0, 15.0, 15.0, 0.0, 0.0, 600.0,
        0, 1, 0, 0.8, 1.5, 1,
    )
    # g1..201 is roll profile/pyro/camera/antenna (not decoded here); then
    # flight_stabilization_tilt at 201, pyro_ascent at 209, roll_ctrl at 213.
    payload = (
        head + servo + fin + flight_stabilization
        + bytes(201 - (8 + len(servo) + len(fin) + len(flight_stabilization)))
        + struct.pack("<2f", 15.0, 20.0)
        + bytes(4)
        + bytes([0x03])
    )
    assert len(payload) == 214
    return payload


def test_decodes_the_fin_layout_and_flight_stabilization_config() -> None:
    d = config_report.decode(_config_report_payload())
    assert d["version"] == 6
    assert d["fin"]["azimuth_deg"] == [0.0, 90.0, 180.0, 270.0]
    assert d["fin"]["reverse_mask"] == 0x05
    assert d["fin"]["roll_reverse_mask"] == 0x02
    assert d["flight_stabilization"]["nav_gain"] == 5.0
    assert d["flight_stabilization"]["accel_to_fin_deg"] == 4.0
    assert d["flight_stabilization"]["max_fin_deg"] == 15.0
    assert d["flight_stabilization"]["min_speed_mps"] == 15.0
    assert d["flight_stabilization"]["flight_stabilization_law"] == 1
    assert d["flight_stabilization"]["flight_stabilization_law_name"] == "Station-Keep"
    assert d["flight_stabilization_tilt"] == {
        "tilt_limit_boost_deg": 15.0,
        "tilt_limit_coast_deg": 20.0,
    }
    assert d["roll_ctrl"] == {"servo_enabled": True, "gain_schedule_enabled": True}
    assert d["servo"]["fin_min_deg"] == -60.0
    assert d["servo"]["fin_max_deg"] == 60.0


def test_parser_keeps_the_snapshot_in_config(tmp_path: Path) -> None:
    payload = _config_report_payload()
    sync = b"\xAA\x55\xAA\x55"
    frame = (
        sync + bytes([0xFB, len(payload)]) + payload
        + struct.pack(">H", crc16(bytes([0xFB, len(payload)]) + payload))
    )
    path = tmp_path / "flight_20261206_180657.bin"
    path.write_bytes(frame)
    _records, stats, config = parse_binary_file(str(path))
    assert stats["good_crc"] == 1
    assert len(config["config_report_frames"]) == 1
    d = config_report.decode(config["config_report_frames"][0])
    assert d["flight_stabilization"]["kp_pos_per_s2"] == pytest.approx(0.8)


def test_settings_uses_flight_stabilization_min_speed_not_the_roll_gate() -> None:
    fs = {
        "flight_stabilization_station_keep": True,
        "roll_delay_ms": 250,
        "roll_min_speed_mps": 25.0,
        "guid_tgt_src": None,
    }
    cfg = config_report.decode(_config_report_payload())
    rows = dict(settings._flight_stabilization_rows(fs, cfg))
    assert rows["Min Speed"] == "15 m/s"
    assert rows["Accel → Fin"] == "4 deg per m/s²"
    assert rows["Flight Stabilization Law"] == "Station-Keep"

    # An older log has no config snapshot: the roll speed gate must not be
    # silently presented as the flight stabilization floor (the 2026-12-06 bug).
    old = dict(settings._flight_stabilization_rows(fs, None))
    assert old["Min Speed"] == "not logged by this firmware"
    assert settings._fin_layout_rows(cfg) == [
        ("Fin azimuths", "fin 1: 0°, fin 2: 90°, fin 3: 180°, fin 4: 270°"),
        ("Tilt reverse", "1, 3"),
        ("Roll reverse", "2"),
    ]


def test_decodes_the_rate_and_tilt_terms_and_shows_zero_as_off() -> None:
    older = config_report.decode(_config_report_payload())
    assert older["flight_stabilization_rate_tilt"] is None

    payload = _config_report_payload() + struct.pack("<4H", 800, 455, 600, 0)
    assert len(payload) == 222
    d = config_report.decode(payload)
    assert d["roll_ctrl"] == {"servo_enabled": True, "gain_schedule_enabled": True}
    assert d["flight_stabilization_rate_tilt"] == {
        "gain_fall_speed_mps": 80.0,
        "rate_damp_deg_per_rps": 45.5,
        "boost_tilt_deg_per_rad": 60.0,
        "fin_pulse_deg": 0.0,
    }

    fs = {"flight_stabilization_station_keep": True, "roll_delay_ms": 250, "roll_min_speed_mps": 25.0,
          "guid_tgt_src": None}
    rows = dict(settings._flight_stabilization_rows(fs, d))
    assert rows["Gain Falls Above"] == "80 m/s"
    assert rows["Rate Damping"] == "45.5 deg per rad/s at 35 m/s"
    assert rows["Boost Tilt Hold"] == "60 deg per rad"
    assert rows["Fin Pulses"] == "off"
    assert "Rate Damping" not in dict(settings._flight_stabilization_rows(fs, older))
