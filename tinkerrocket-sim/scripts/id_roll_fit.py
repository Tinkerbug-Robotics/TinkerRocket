#!/usr/bin/env python3
"""Open-loop roll plant fit from a flight log's high-rate data.

Model (all in the firmware/body signs, p = roll rate in deg/s,
roll_cmd = the pre-mix roll command in deg, qbar in Pa, V in m/s):

    p_dot = a * qbar * roll_cmd + b * V * p + c * qbar + d

This is the open-loop plant, not the closed-loop controller: b is the
aero/radius-of-gyration damping term (the talk's C_MRf^2 with a V factor), and
a is the control authority (deg/s^2 per Pa per deg).  c*qbar is the constant
tab/misalignment torque expressed as an equivalent command, c/a.  The flight
must contain roll-command variation; a pure hold gives no information and the
script says so rather than publishing a spurious fit.

Uses FLIGHT_STABILIZATION_ID_MSG when present (500 Hz, 4k-dynamic), else falls back to the
ISM6 gyro + NonSensor roll command.  Time is seconds from launch.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.signal import savgol_filter

sys.path.insert(0, str(Path(__file__).resolve().parent))
from id_flight import load_id_channels  # noqa: E402


def fit_roll(data, t0=None, t1=None, min_qbar=20.0, roll_only=False,
             include_bias=True, dt=1.0 / 500.0):
    t = np.asarray(data["time"], dtype=float)
    if t.size < 50:
        raise ValueError("not enough samples")
    lo = t[0] if t0 is None else float(t0)
    hi = t[-1] if t1 is None else float(t1)
    if hi <= lo:
        raise ValueError("empty window")
    grid = np.arange(lo, hi, dt)
    p = np.interp(grid, t, data["p"])
    cmd = np.interp(grid, t, data["roll_cmd"])
    qbar = np.interp(grid, t, data["qbar"])
    speed = np.interp(grid, t, data["speed"])
    mask = np.isfinite(p) & np.isfinite(cmd) & np.isfinite(qbar) & (qbar > min_qbar)
    roll_only_arr = data.get("roll_only")
    if roll_only and roll_only_arr is not None and np.any(roll_only_arr):
        mask &= np.interp(grid, t, roll_only_arr.astype(float)) > 0.5
    # Savitzky-Golay derivative on a uniform grid; window 21 = 42 ms at 500 Hz.
    win = min(21, (mask.sum() // 2) * 2 - 1)
    if win < 5:
        raise ValueError("not enough valid samples for derivative")
    p_dot = savgol_filter(p, win, 3, deriv=1, delta=dt)
    # Keep the valid mask away from the window ends; the filter is defined there.
    # Center the command: with a nonzero command mean, authority (qbar*cmd)
    # and the qbar bias term are collinear.  Centering identifies authority
    # from the command variation; c*qbar then absorbs the mean-command torque
    # as well as any true misalignment, so c/a is not a pure trim angle.
    cmd_mean = float(np.mean(cmd[mask]))
    cmd_centered = cmd - cmd_mean
    cols = [qbar * cmd_centered, speed * p, qbar]
    if include_bias:
        cols.append(np.ones_like(qbar))
    X = np.column_stack(cols)[mask]
    y = p_dot[mask]
    if X.shape[0] < 50 or np.std(cmd[mask]) < 1e-3:
        raise ValueError("no roll-command excitation in the selected window")
    coef, *_ = np.linalg.lstsq(X, y, rcond=None)
    pred = X @ coef
    sse = float(np.sum((y - pred) ** 2))
    sst = float(np.sum((y - np.mean(y)) ** 2))
    r2 = 1.0 - sse / sst if sst > 0 else float("nan")
    warnings = []
    if np.std(cmd[mask]) < 0.2:
        warnings.append("low roll-command excitation; authority is weakly identified")
    if r2 < 0.2:
        warnings.append("low fit R2; the selected window is not a clean roll-ID maneuver")
    out = {
        "model": "p_dot = a*qbar*(roll_cmd - mean) + b*V*p + c*qbar + d",
        "a": float(coef[0]),
        "b": float(coef[1]),
        "c": float(coef[2]),
        "d": float(coef[3]) if include_bias else 0.0,
        "roll_cmd_mean_deg": cmd_mean,
        "bias_equiv_deg": (float(coef[2] / coef[0]) if coef[0] != 0 else None),
        "r2": float(r2),
        "n": int(X.shape[0]),
        "window_s": [lo, hi],
        "qbar_range_pa": [float(qbar[mask].min()), float(qbar[mask].max())],
        "speed_range_mps": [float(speed[mask].min()), float(speed[mask].max())],
        "roll_cmd_std_deg": float(np.std(cmd[mask])),
        "source": data.get("source"),
        "warnings": warnings,
        "sign_note": "a and b carry the firmware/body sign; a positive a means increasing roll_cmd raises p_dot. bias_equiv_deg includes the mean command, not only tab misalignment.",
    }
    return out


def _profile_authority(result, profile_path, motor):
    try:
        prof = json.loads(Path(profile_path).read_text())
        vref = float((prof.get("aerodynamics") or {}).get("reference", {}).get("velocity_mps", 95.0))
        tabs = None
        for f in (prof.get("airframe") or {}).get("fin_sets") or []:
            if f.get("surface_kind") == "fin_tab":
                tabs = int(f.get("count", 0))
                break
        case = next(c for c in prof.get("mass_cases") or [] if c.get("motor") == motor)
        iroll = float(case["launch"]["I_roll_kg_m2"])
        qref = 0.5 * 1.225 * vref * vref
        kt_total = iroll * result["a"] * np.pi / 180.0 * qref  # N*m/deg at qref
        result["profile_authority"] = {
            "profile": str(profile_path), "motor": motor, "I_roll_kg_m2": iroll,
            "v_ref_mps": vref, "qbar_ref_pa": qref,
            "kt_total_nm_per_deg_at_qbar_ref": float(kt_total),
            "kt_per_tab_nm_per_deg_at_qbar_ref": float(kt_total / tabs) if tabs else None,
            "n_tabs": tabs,
            "note": "derived from the fitted a; the roll command is the common-mode command",
        }
    except Exception as e:
        result["profile_authority_error"] = str(e)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("flight", help="flight .bin")
    ap.add_argument("--t0", type=float, help="start of fit window, s from launch")
    ap.add_argument("--t1", type=float, help="end of fit window, s from launch")
    ap.add_argument("--min-qbar", type=float, default=20.0)
    ap.add_argument("--roll-only", action="store_true", help="use only ID-flagged roll-only samples")
    ap.add_argument("--no-bias", action="store_true")
    ap.add_argument("--profile", help="vehicle profile JSON (for Kt conversion)")
    ap.add_argument("--motor", help="motor designation in the profile")
    ap.add_argument("--out", help="write result JSON")
    args = ap.parse_args()
    data = load_id_channels(args.flight)
    result = fit_roll(data, args.t0, args.t1, args.min_qbar, args.roll_only, not args.no_bias)
    result["flight"] = str(args.flight)
    if args.profile and args.motor:
        _profile_authority(result, args.profile, args.motor)
    text = json.dumps(result, indent=2)
    if args.out:
        Path(args.out).write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
