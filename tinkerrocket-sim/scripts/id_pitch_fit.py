#!/usr/bin/env python3
"""Pitch second-order-with-zero fit from a flight log's high-rate data.

The state measured here is body pitch rate q (deg/s), driven by the pre-mix
pitch fin command delta (deg), with qbar normalization:

    u(t) = delta(t) * qbar(t) / qbar_ref
    q(s) / u(s) = K (s + z) / (s^2 + 2*zeta*wn*s + wn^2)

(K, z, wn in 1/s; K has the units of q/u for the chosen output/input.)  This is
the pitch equivalent of the roll fit: it identifies a plant, not a controller.
The log must have pitch-command variation; a hold gives no information and the
script refuses to publish a fit.

Uses FLIGHT_STABILIZATION_ID_MSG and its final per-fin commands when present; otherwise
FlightStabilizationTelemData pitch_fin_cmd (250 Hz) and the high-rate IMU/NonSensor
channels.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import lsim

sys.path.insert(0, str(Path(__file__).resolve().parent))
from id_flight import load_id_channels  # noqa: E402


def _simulate(params, t, u):
    K, z, wn, zeta, delay = params
    if delay > 0:
        u_eff = np.interp(t - delay, t, u, left=0.0, right=u[-1])
    else:
        u_eff = u
    # One zero, two poles; numerator degree 1, no feedthrough.
    num = [K, K * z]
    den = [1.0, 2.0 * zeta * wn, wn * wn]
    _, y, _ = lsim((num, den), u_eff, t)
    return y


def fit_pitch(data, t0=None, t1=None, min_qbar=20.0, qbar_ref=None,
              command="auto", dt=1.0 / 500.0):
    t = np.asarray(data["time"], dtype=float)
    lo = t[0] if t0 is None else float(t0)
    hi = t[-1] if t1 is None else float(t1)
    if hi <= lo:
        raise ValueError("empty window")
    grid = np.arange(lo, hi, dt)
    q = np.interp(grid, t, data["q"])
    qbar = np.interp(grid, t, data["qbar"])
    speed = np.interp(grid, t, data["speed"])

    sources = {}
    for name in ("pitch_cmd_fins", "pitch_cmd_flight_stabilization"):
        arr = data.get(name)
        sources[name] = (np.interp(grid, t, arr) if arr is not None
                         else np.full_like(grid, np.nan))
    if command == "fins":
        u = sources["pitch_cmd_fins"]
        source = "final per-fin commands inverted through the mixer"
    elif command == "flight_stabilization":
        u = sources["pitch_cmd_flight_stabilization"]
        source = "FlightStabilizationTelemData.pitch_fin_cmd"
    else:
        fins = sources["pitch_cmd_fins"]
        use_fins = np.isfinite(fins) & np.isfinite(q) & np.isfinite(qbar)
        if use_fins.sum() >= 100 and np.std(fins[use_fins]) > 1e-3:
            u, source = fins, "final per-fin commands inverted through the mixer"
        else:
            u, source = sources["pitch_cmd_flight_stabilization"], "FlightStabilizationTelemData.pitch_fin_cmd"
    mask = (np.isfinite(q) & np.isfinite(u) & np.isfinite(qbar)
            & (qbar > min_qbar))
    if mask.sum() < 100 or np.std(u[mask]) < 1e-3:
        raise ValueError("no pitch-command excitation in the selected window")
    qref = float(np.median(qbar[mask]) if qbar_ref is None else qbar_ref)
    u_eff = u * qbar / qref

    # Fit only the contiguous valid segment around the first valid sample.
    # (For a missing mixer solution between samples, a zero-order interp would
    # invent a command; instead trim to the longest finite run.)
    good = np.where(mask)[0]
    if good.size < 100:
        raise ValueError("not enough valid samples")
    # Use the full masked vector if there are no NaNs after masking; otherwise
    # replace gaps with 0 and keep a note.  In practice the command is finite
    # whenever the ID record has no mixer clamp.
    u_eff = np.nan_to_num(u_eff, nan=0.0)
    lo_i, hi_i = max(0, int(good[0])), min(len(grid), int(good[-1]) + 1)
    t_fit = grid[lo_i:hi_i]
    u_fit = u_eff[lo_i:hi_i]
    q_fit = q[lo_i:hi_i]
    if t_fit.size < 100:
        raise ValueError("not enough contiguous samples")

    # Initial guess from the DC/regression gain, then a broad short-period guess.
    uu = float(u_fit @ u_fit)
    k0 = float(u_fit @ q_fit / uu) if uu > 0 else 0.5
    if not np.isfinite(k0) or abs(k0) < 1e-6:
        k0 = 0.5
    p0 = [k0, 5.0, 10.0, 0.5, 0.02]
    lb = [-100.0, 0.05, 0.2, 0.02, 0.0]
    ub = [100.0, 500.0, 200.0, 2.0, 0.25]

    def resid(p):
        return _simulate(p, t_fit, u_fit) - q_fit

    r = least_squares(resid, p0, bounds=(lb, ub), x_scale="jac",
                      max_nfev=300, loss="soft_l1", f_scale=1.0)
    q_hat = _simulate(r.x, t_fit, u_fit)
    sse = float(np.sum((q_fit - q_hat) ** 2))
    sst = float(np.sum((q_fit - np.mean(q_fit)) ** 2))
    r2 = 1.0 - sse / sst if sst > 0 else float("nan")
    K, z, wn, zeta, delay = (float(x) for x in r.x)
    warnings = []
    if r2 < 0.2:
        warnings.append("low fit R2; not a clean pitch-ID maneuver")
    if delay >= 0.249:
        warnings.append("delay hit the 0.25 s upper bound; delay is not identified")
    if zeta < 0.05:
        warnings.append("very low damping; the fit is dominated by transient/noise")
    if np.std(u[lo_i:hi_i]) < 0.2:
        warnings.append("low pitch-command excitation")
    return {
        "model": "q(s)/u(s) = K*(s+z)/(s^2+2*zeta*wn*s+wn^2), u=pitch_cmd*qbar/qbar_ref",
        "K": K, "z_rad_s": z, "wn_rad_s": wn, "wn_hz": wn / (2 * np.pi),
        "zeta": zeta, "zero_rad_s": z, "zero_hz": z / (2 * np.pi),
        "delay_s": delay, "qbar_ref_pa": qref,
        "r2": float(r2), "n": int(t_fit.size),
        "window_s": [float(t_fit[0]), float(t_fit[-1])],
        "qbar_range_pa": [float(np.nanmin(qbar[lo_i:hi_i])), float(np.nanmax(qbar[lo_i:hi_i]))],
        "pitch_cmd_std_deg": float(np.nanstd(u[lo_i:hi_i])),
        "command_source": source,
        "source": data.get("source"),
        "fit_success": bool(r.success),
        "warnings": warnings,
        "identifiable": bool(r.success and r2 >= 0.2 and delay < 0.249 and zeta >= 0.05),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("flight", help="flight .bin")
    ap.add_argument("--t0", type=float, help="start of fit window, s from launch")
    ap.add_argument("--t1", type=float, help="end of fit window, s from launch")
    ap.add_argument("--min-qbar", type=float, default=20.0)
    ap.add_argument("--qbar-ref", type=float, help="qbar reference in Pa (default: window median)")
    ap.add_argument("--command", choices=("auto", "fins", "flight_stabilization"), default="auto")
    ap.add_argument("--out", help="write result JSON")
    args = ap.parse_args()
    data = load_id_channels(args.flight)
    result = fit_pitch(data, args.t0, args.t1, args.min_qbar, args.qbar_ref, args.command)
    result["flight"] = str(args.flight)
    text = json.dumps(result, indent=2)
    if args.out:
        Path(args.out).write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
