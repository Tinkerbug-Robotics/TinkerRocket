"""Reconstruct post-mix fin commands from the flight log.

The flight log carries pre-mix pitch and yaw fin commands (FlightStabilizationTelemData),
the guided roll command in NonSensorData.roll_cmd (#1948), and — since the
launch config snapshot — the fin layout and max_fin.  Re-applying the firmware's
TR_ControlMixer::mixToFins to those channels gives the full-rate per-fin command
that was sent to the servos and the exact clamp state.  A separate 5 Hz
FinStatusData record (FIN_STATUS_MSG) now logs the final physical-clamped
command and servo pulse as an explicit actuator snapshot.  Actual measured fin
position still does not exist in the log.

The mixer math is a straight port of TR_ControlMixer::setFinLayout/mixToFins:
    pitch_mix[i] = tilt_sign * sin(az_i)
    yaw_mix[i]   = -tilt_sign * cos(az_i)
    roll_mix[i]  = roll_sign
    d[i] = pitch_mix[i]*pitch + yaw_mix[i]*yaw + roll_mix[i]*roll
    clamped[i] = clip(d[i], -max_fin, max_fin)
"""
from __future__ import annotations

from typing import Any, Optional

import numpy as np

from . import config_report as crd


def _mix_terms(azimuth_deg, reverse_mask: int, roll_reverse_mask: int):
    az = np.asarray(azimuth_deg, dtype=float)
    c = np.cos(np.deg2rad(az))
    s = np.sin(np.deg2rad(az))
    c[np.abs(c) < 1e-6] = 0.0
    s[np.abs(s) < 1e-6] = 0.0
    tilt = np.where(np.array([(reverse_mask >> i) & 1 for i in range(4)], dtype=bool), -1.0, 1.0)
    roll = np.where(np.array([(roll_reverse_mask >> i) & 1 for i in range(4)], dtype=bool), -1.0, 1.0)
    return tilt * s, -tilt * c, roll


def mix(pitch, yaw, roll, max_fin: float, azimuth_deg, reverse_mask: int,
        roll_reverse_mask: int) -> tuple[np.ndarray, np.ndarray]:
    """Return (raw, clamped) per-fin commands, shape (4, N), degrees.

    Scalars or equal-length arrays for pitch/yaw/roll are accepted.  The
    returned arrays are float64; clamp limits are applied with the firmware's
    inclusive bounds.
    """
    pitch = np.atleast_1d(np.asarray(pitch, dtype=float))
    yaw = np.atleast_1d(np.asarray(yaw, dtype=float))
    roll = np.atleast_1d(np.asarray(roll, dtype=float))
    n = max(pitch.size, yaw.size, roll.size)
    if n > 1 and not (pitch.size in (1, n) and yaw.size in (1, n) and roll.size in (1, n)):
        raise ValueError("pitch, yaw and roll must be scalars or the same length")
    pitch = np.broadcast_to(pitch, (n,))
    yaw = np.broadcast_to(yaw, (n,))
    roll = np.broadcast_to(roll, (n,))
    pm, ym, rm = _mix_terms(azimuth_deg, reverse_mask, roll_reverse_mask)
    raw = pm[:, None] * pitch[None, :] + ym[:, None] * yaw[None, :] + rm[:, None] * roll[None, :]
    clamped = np.clip(raw, -max_fin, max_fin)
    return raw, clamped


def reconstruct_from_frames(cfg: dict[str, Any], flight_stabilization: list[dict[str, Any]],
                            nonsensor: list[dict[str, Any]]) -> Optional[dict[str, Any]]:
    """Reconstruct from a decoded config report and the two record lists.

    Flight-stabilization frames without the pitch/yaw fields (15-byte legacy frames) return
    None.  The roll command is linearly interpolated at flight-stabilization frame times;
    it is a 500 Hz channel while flight-stabilization frames are 250 Hz.
    """
    if not flight_stabilization or not nonsensor:
        return None
    frames = [f for f in flight_stabilization]
    frames.sort(key=lambda f: f.get("time_us", 0))
    if any(f.get("pitch_fin_cmd") is None or f.get("yaw_fin_cmd") is None for f in frames):
        return None

    ns = sorted((r for r in nonsensor if r.get("roll_cmd") is not None),
                key=lambda r: r.get("time_us", 0))
    if not ns:
        return None
    g_t = np.array([f["time_us"] for f in frames], dtype=float)
    ns_t = np.array([r["time_us"] for r in ns], dtype=float)
    roll = np.interp(g_t, ns_t, np.array([r["roll_cmd"] for r in ns], dtype=float))
    pitch = np.array([f["pitch_fin_cmd"] for f in frames], dtype=float)
    yaw = np.array([f["yaw_fin_cmd"] for f in frames], dtype=float)
    g = cfg["flight_stabilization"]
    f = cfg["fin"]
    max_fin = float(g["max_fin_deg"])
    if max_fin <= 0:
        return None
    raw, clamped = mix(pitch, yaw, roll, max_fin,
                       f["azimuth_deg"], int(f["reverse_mask"]), int(f["roll_reverse_mask"]))
    return {
        "time_us": g_t,
        "active": np.array([bool(fr.get("active", True)) for fr in frames]),
        "pitch": pitch,
        "yaw": yaw,
        "roll": roll,
        "raw_deg": raw,
        "clamped_deg": clamped,
        "saturated": np.abs(raw) > max_fin + 1e-9,
        "any_saturated": np.any(np.abs(raw) > max_fin + 1e-9, axis=0),
        "max_fin_deg": max_fin,
        "fin_azimuth_deg": [float(x) for x in f["azimuth_deg"]],
        "reverse_mask": int(f["reverse_mask"]),
        "roll_reverse_mask": int(f["roll_reverse_mask"]),
    }


def reconstruct(flight) -> Optional[dict[str, Any]]:
    """Reconstruct from a Flight; None when the layout/commands are absent."""
    cfg, _warnings = crd.from_flight(flight)
    if cfg is None:
        return None
    return reconstruct_from_frames(cfg, flight.records.get("FlightStabilization") or [],
                                   flight.records.get("NonSensor") or [])
