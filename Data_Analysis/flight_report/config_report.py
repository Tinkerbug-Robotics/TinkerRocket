"""Decode the launch ConfigReportData snapshot (message 0xFB).

The FC's normal CONFIG_REPORT_MSG is a pre-flight readback pushed to the app and
is deliberately not logged.  Since the launch-snapshot change, the out computer
logs one copy when the flight log opens at launch, so a flight carries the fin
layout and the full FlightStabilizationConfigData (gains, accel_to_fin, max_fin, tilt
limits, ...) that FlightSettingsData does not.

The struct is prefix-versioned: each version appends fields and never moves a
prefix.  Length, not the version byte, gates the tails (see
ConfigReportData::VERSION in RocketComputerTypes.h).
"""

from __future__ import annotations

import struct
from pathlib import Path
from typing import Any, Optional

# Header: time_us, version, imu_orient_setting, flags, _pad
_HEAD = struct.Struct("<IBBBB")
# ServoConfigData: bias_us[4], hz, min_us, max_us, fin_min_deg, fin_max_deg
_SERVO = struct.Struct("<4h3h2f")
# FinConfigData: azimuth_deg[4], reverse_mask, roll_reverse_mask
_FIN = struct.Struct("<4fBB")
# FlightStabilizationConfigData: 8 floats, u16, 2 u8, 2 floats, u8
_FLIGHT_STABILIZATION = struct.Struct("<8fHBB2fB")
# FlightStabilizationTiltLimitData
_TILT = struct.Struct("<2f")
# FlightStabilizationRateTiltReport: four values in tenths
_RATE_TILT = struct.Struct("<4H")

# ConfigReportData offsets, asserted by static_assert in the firmware header.
_AREA_START = 8
_SERVO_AT = 8
_FIN_AT = 30
_FLIGHT_STABILIZATION_AT = 48
_TILT_AT = 201
_ROLL_CTRL_AT = 213
_RATE_TILT_AT = 214

# Version 6 tail lengths seen in the wild.
_LENGTHS = (169, 193, 194, 201, 209, 213, 214, 222)

# ConfigReportData::flags bits.
_F_ORIENT_FROM_NVS = 1
_F_PYRO_FROM_NVS = 2
_F_CAMERA_FROM_NVS = 3
_F_ANTENNA_FROM_NVS = 4

# roll_ctrl bits.
_RC_SERVO_ENABLED = 0
_RC_GAIN_SCHED = 1

FLIGHT_STABILIZATION_LAWS = {0: "Proportional Nav", 1: "Station-Keep"}
TARGET_MODES = {0: "Overhead / overhead aim point", 1: "Point"}

# The static field names in the packed C order.
_FLIGHT_STABILIZATION_FIELDS = (
    "nav_gain", "max_accel_mps2", "accel_to_fin_deg", "max_fin_deg",
    "min_speed_mps", "target_e_m", "target_n_m", "target_alt_m",
)


def decode(payload: bytes) -> dict[str, Any]:
    """One ConfigReportData payload as a nested dict."""
    if len(payload) < _LENGTHS[0]:
        raise ValueError(f"ConfigReportData is {len(payload)} bytes; needs at least {_LENGTHS[0]}")
    if len(payload) not in _LENGTHS:
        # The prefix layout is still readable for the groups we decode; keep
        # the frame rather than refusing a future append-only version.
        pass

    time_us, version, imu_orient_setting, flags, pad = _HEAD.unpack_from(payload, 0)
    sb = _SERVO.unpack_from(payload, _SERVO_AT)
    fb = _FIN.unpack_from(payload, _FIN_AT)
    gb = _FLIGHT_STABILIZATION.unpack_from(payload, _FLIGHT_STABILIZATION_AT)

    servo = {
        "bias_us": list(sb[0:4]),
        "hz": sb[4],
        "min_us": sb[5],
        "max_us": sb[6],
        "fin_min_deg": sb[7],
        "fin_max_deg": sb[8],
    }
    fin = {
        "azimuth_deg": list(fb[0:4]),
        "reverse_mask": fb[4],
        "roll_reverse_mask": fb[5],
        "reverse": [bool(fb[4] & (1 << i)) for i in range(4)],
        "roll_reverse": [bool(fb[5] & (1 << i)) for i in range(4)],
    }
    flight_stabilization = dict(zip(_FLIGHT_STABILIZATION_FIELDS, gb[0:8]))
    flight_stabilization.update({
        "coast_delay_ms": gb[8],
        "enable": bool(gb[9]),
        "target_mode": gb[10],
        "kp_pos_per_s2": gb[11],
        "kd_vel_per_s": gb[12],
        "flight_stabilization_law": gb[13],
        "flight_stabilization_law_name": FLIGHT_STABILIZATION_LAWS.get(gb[13], f"?{gb[13]}"),
        "target_mode_name": TARGET_MODES.get(gb[10], f"?{gb[10]}"),
    })

    out: dict[str, Any] = {
        "time_us": time_us,
        "version": version,
        "imu_orient_setting": imu_orient_setting,
        "flags": flags,
        "orient_from_nvs": bool(flags & (1 << _F_ORIENT_FROM_NVS)),
        "servo": servo,
        "fin": fin,
        "flight_stabilization": flight_stabilization,
        "length": len(payload),
    }

    if len(payload) >= 209:
        tb = _TILT.unpack_from(payload, _TILT_AT)
        out["flight_stabilization_tilt"] = {
            "tilt_limit_boost_deg": tb[0],
            "tilt_limit_coast_deg": tb[1],
        }
    else:
        out["flight_stabilization_tilt"] = None

    if len(payload) >= 214:
        rc = payload[_ROLL_CTRL_AT]
        out["roll_ctrl"] = {
            "servo_enabled": bool(rc & (1 << _RC_SERVO_ENABLED)),
            "gain_schedule_enabled": bool(rc & (1 << _RC_GAIN_SCHED)),
        }
    else:
        out["roll_ctrl"] = None

    # The additions to the guided fin command, each off at 0.
    if len(payload) >= _RATE_TILT_AT + _RATE_TILT.size:
        rt = _RATE_TILT.unpack_from(payload, _RATE_TILT_AT)
        out["flight_stabilization_rate_tilt"] = {
            "gain_fall_speed_mps": rt[0] / 10,
            "rate_damp_deg_per_rps": rt[1] / 10,
            "boost_tilt_deg_per_rad": rt[2] / 10,
            "fin_pulse_deg": rt[3] / 10,
        }
    else:
        out["flight_stabilization_rate_tilt"] = None

    return out


def from_flight(flight) -> tuple[Optional[dict[str, Any]], list[str]]:
    """The launch config snapshot, or None on a log that predates it.

    The out computer logs one snapshot at the launch-logging edge.  If the log
    carries more than one (e.g. a later logger session), the last is the one
    that matches the current code's snapshot timing; all should be identical
    for a normal flight.
    """
    frames = (flight.config or {}).get("config_report_frames") or []
    if not frames:
        return None, []
    warnings: list[str] = []
    decoded = []
    for i, raw in enumerate(frames):
        try:
            decoded.append(decode(bytes(raw)))
        except (ValueError, struct.error) as exc:
            warnings.append(f"Config snapshot {i + 1} could not be decoded: {exc}")
    if not decoded:
        return None, warnings
    return decoded[-1], warnings
