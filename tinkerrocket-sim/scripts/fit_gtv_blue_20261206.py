#!/usr/bin/env python3
"""Fit the 67 mm plant and the wind to the 2026-12-06 GTV Blue F67 flight.

    python3 scripts/fit_gtv_blue_20261206.py            # fit, print, write calibration.json
    python3 scripts/fit_gtv_blue_20261206.py --dry-run  # fit and print only
    python3 scripts/fit_gtv_blue_20261206.py --dry-run --free control_scale
                                                        # let the flight set the control force

Output-error fit: the flight's logged pitch/yaw fin commands (and its roll
rate) are flown open loop through the 6-DOF plant from the pad attitude, and
the parameters below are adjusted until the simulated attitude, body rates and
velocity follow the flight's from rail exit to the end of steering.

The plant is the estimate of the vehicle flown (``airframe_asflown.json``: the
Fusion / CFD geometry with estimated masses) carrying the whole-vehicle CFD
control force.  ``--airframe profile`` fits the vehicle profile's shorter
OpenRocket model instead.

Held (``--free NAME`` releases one, ``--fix NAME=VALUE`` holds any other):

* ``control_scale = 1``  pitch/yaw control force and moment, as a factor on the
  CFD value.  The attitude alone cannot tell a stronger control force in a
  stronger wind from a weaker one in a lighter wind - the fit cost is nearly
  flat along that trade - so the CFD sets it and the wind this leaves is
  checked against the wind measured under the parachute.  ``--free
  control_scale`` is the cross-check the other way round.
* ``control_arm_scale = 1``  the arm from the centre of gravity to the control
  force.  Freed, the moment stays put and the force is not determined.
* ``induced_drag_scale = 0``  the 6-DOF's extra axial drag at angle of attack.
  It stood in for the tab drag before that was modelled; left free it goes to
  zero.
* ``body_lift_K = 0``  lift of the body tube at angle of attack, which Barrowman
  leaves out; about 1.1 by the textbook (``--fix body_lift_K=1.1``).

Fitted:

* ``cna_scale``      normal-force slope
* ``cp_shift_m``     centre of pressure (static margin)
* ``damp_scale``     pitch/yaw aerodynamic damping
* ``cd_scale``       axial drag at zero deflection, against the coast's axial
  accelerometer
* ``tab_drag_per_deg2``  axial drag added by each deflected tab
* ``thrust_offset_y/z_mm``  thrust line offset from the CG (a body-fixed moment
  during the burn; the flight's attitude steps at burnout)
* wind east/north components at fixed heights

The CFD runs are all at zero angle of attack, so they say nothing about the
normal force, centre of pressure or damping: those are Barrowman's, corrected
by the flight.

The climb rate is deliberately not a fit channel.  The flight EKF's climb rate
is biased by up to 2 m/s in mid coast, and the vertical motion is already
pinned by the as-flown thrust and the coast drag.

The wind is not measured during the ascent, so it is fitted rather than set:
in the coast a stable rocket's nose sits on the relative wind, so the attitude
history is a wind measurement once the control terms are right.  A weak
smoothness penalty keeps the profile from chasing attitude noise.  The wind the
flight did measure - the vehicle's drift under the parachute through 10-75 m,
a few seconds after the ascent (``PARACHUTE_DRIFT``) - is not given to the fit:
it is the independent check printed at the end.  ``--use-parachute-drift``
makes it a fit channel, which is what pins ``control_scale`` when that is freed.
"""
from __future__ import annotations

import argparse
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src"))

from tinkerrocket_sim.simulation import gtv_blue_f67_20261206 as sc  # noqa: E402

# Free wind nodes.  The vehicle leaves the rail at 2 m and is at 7 m by 0.5 s,
# so a free node at the ground is set by 0.2 s of rail-exit transient and
# nothing else; it is tied to the 10 m node by a neutral log-law ratio instead.
WIND_ALT_M = [10.0, 30.0, 60.0, 90.0, 125.0]
NW = len(WIND_ALT_M)
GROUND_ALT_M, GROUND_RATIO = 2.0, 0.72     # ln(2/0.03)/ln(10/0.03)
# --free-ground-wind lets that node go, as a stand-in for a gust at rail exit.
# It then trades against a thrust-line offset, which is kept to this 1-sigma.
GROUND_TRIAL_OFFSET_SIGMA_MM = 1.0
FIT_T0, FIT_T1, FIT_DT = 0.3, 4.0, 0.01
# 1-sigma used to weight each channel.
SIGMA = {
    "tilt_e_deg": 1.0, "tilt_n_deg": 1.0,
    "q_dps": 15.0, "r_dps": 15.0,
    "e_vel": 0.3, "n_vel": 0.3,
    "e_m": 0.6, "n_m": 0.6,
}
FX_SIGMA, FX_T0 = 0.1, 0.95   # coast axial specific force, m/s^2
WIND_SMOOTH_SIGMA = 1.5   # m/s on the second difference between wind nodes
# The wind measured in this flight: the vehicle's GNSS velocity under the
# parachute, 7 to 12 s after the ascent passed the same heights (band mid-height
# AGL, east, north, 1-sigma, m/s).  Above 75 m the parachute was still opening.
# A check by default; a fit channel with --use-parachute-drift.
PARACHUTE_DRIFT = [
    (20.0, -7.08, 1.63, 1.0),
    (40.0, -7.74, 1.77, 1.0),
    (62.0, -7.41, 1.15, 1.5),
]

NP = 11   # scalar plant parameters ahead of the wind nodes
NAMES = (["control_scale", "cna_scale", "cp_shift_m", "damp_scale", "cd_scale",
          "thrust_offset_y_mm", "thrust_offset_z_mm",
          "induced_drag_scale", "tab_drag_per_deg2", "control_arm_scale",
          "body_lift_K"]
         + [f"wind_e_{int(h)}m" for h in WIND_ALT_M]
         + [f"wind_n_{int(h)}m" for h in WIND_ALT_M]
         + ["wind_e_ground", "wind_n_ground"])      # used with --free-ground-wind only
X0 = np.array([1.0, 1.0, 0.0, 1.0, 0.45, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0]
              + [-5.0, -6.0, -7.0, -8.0, -8.5] + [0.0] * NW + [-4.0, 0.0])
LO = np.array([0.2, 0.4, -0.10, 0.1, 0.15, -15.0, -15.0, 0.0, 0.0, 0.2, 0.0]
              + [-16.0] * NW + [-10.0] * NW + [-20.0] * 2)
HI = np.array([4.0, 2.5, 0.15, 12.0, 1.5, 15.0, 15.0, 2.0, 2e-3, 4.0, 4.0]
              + [6.0] * NW + [10.0] * NW + [20.0] * 2)
STEP = np.array([0.02, 0.02, 0.003, 0.05, 0.01, 0.1, 0.1, 0.05, 2e-5, 0.02, 0.05] + [0.1] * (2 * NW + 2))

# Held unless released with --free.
HELD = {"control_scale": 1.0, "control_arm_scale": 1.0, "induced_drag_scale": 0.0,
        "body_lift_K": 0.0}

_STATES = None
USE_DRIFT = False
AIRFRAME = "asflown"
FREE_GROUND = False


def calibration_from(x: np.ndarray) -> sc.Calibration:
    ground = (x[-2:] if FREE_GROUND
              else GROUND_RATIO * np.array([x[NP], x[NP + NW]]))
    return sc.Calibration(
        airframe=AIRFRAME,
        control_scale=float(x[0]), cna_scale=float(x[1]), cp_shift_m=float(x[2]),
        damp_scale=float(x[3]), cd_scale=float(x[4]),
        thrust_offset_y_mm=float(x[5]), thrust_offset_z_mm=float(x[6]),
        induced_drag_scale=float(x[7]), tab_drag_per_deg2=float(x[8]),
        control_arm_scale=float(x[9]), body_lift_K=float(x[10]),
        wind_alt_m=[GROUND_ALT_M] + list(WIND_ALT_M),
        wind_east_mps=[float(ground[0])] + [float(v) for v in x[NP:NP + NW]],
        wind_north_mps=[float(ground[1])] + [float(v) for v in x[NP + NW:NP + 2 * NW]],
        source="scripts/fit_gtv_blue_20261206.py (open-loop output-error fit to the flight log)",
    )


def x_from(cal: sc.Calibration) -> np.ndarray:
    """The parameter vector of a calibration written by this script."""
    wind_e = np.interp(WIND_ALT_M, cal.wind_alt_m, cal.wind_east_mps)
    wind_n = np.interp(WIND_ALT_M, cal.wind_alt_m, cal.wind_north_mps)
    return np.array([cal.control_scale, cal.cna_scale, cal.cp_shift_m, cal.damp_scale,
                     cal.cd_scale, cal.thrust_offset_y_mm, cal.thrust_offset_z_mm,
                     cal.induced_drag_scale, cal.tab_drag_per_deg2, cal.control_arm_scale,
                     cal.body_lift_K,
                     *wind_e, *wind_n, *cal.wind_enu(GROUND_ALT_M)[:2]], dtype=float)


def residuals(x: np.ndarray) -> np.ndarray:
    global _STATES
    if _STATES is None:
        _STATES = sc.load_flight_states()
    fs = _STATES
    sim = sc.replay_open_loop(duration=FIT_T1 + 0.02, calibration=calibration_from(x), states=fs)
    tt = np.arange(FIT_T0, FIT_T1 + 1e-9, FIT_DT)
    parts = []
    for col, sig in SIGMA.items():
        parts.append((np.interp(tt, sim.t, sim[col]) - np.interp(tt, fs.t, fs[col])) / sig)
    tc = tt[tt >= FX_T0]
    parts.append((np.interp(tc, sim.t, sim.fx)
                  - (np.interp(tc, fs.t, fs.fx) - sc.ACCEL_X_BIAS_MPS2)) / FX_SIGMA)
    # The two wind terms are scaled as if 20 consecutive trajectory samples
    # were one independent measurement, so they weigh like data, not like noise.
    weight = np.sqrt(len(tt) / 20.0)
    for w in (x[NP:NP + NW], x[NP + NW:NP + 2 * NW]):
        parts.append(np.diff(w, 2) / WIND_SMOOTH_SIGMA * weight)
    if USE_DRIFT:
        for h, east, north, sig in PARACHUTE_DRIFT:
            parts.append(np.array([np.interp(h, WIND_ALT_M, x[NP:NP + NW]) - east,
                                   np.interp(h, WIND_ALT_M, x[NP + NW:NP + 2 * NW]) - north])
                         / sig * weight)
    if FREE_GROUND:
        parts.append(x[5:7] / GROUND_TRIAL_OFFSET_SIGMA_MM * weight)
    r = np.concatenate(parts)
    return np.where(np.isfinite(r), r, 1e3)


def _column(args):
    global USE_DRIFT, AIRFRAME, FREE_GROUND
    x, i, r0, USE_DRIFT, AIRFRAME, FREE_GROUND = args
    xp = x.copy()
    h = STEP[i] if xp[i] + STEP[i] <= HI[i] else -STEP[i]
    xp[i] += h
    return (residuals(xp) - r0) / h


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true", help="do not write calibration.json")
    ap.add_argument("--workers", type=int, default=max(1, min(8, (mp.cpu_count() or 2) - 1)))
    ap.add_argument("--max-nfev", type=int, default=40)
    ap.add_argument("--fix", action="append", default=[], metavar="NAME=VALUE",
                    help="hold a parameter at a value and fit the rest (repeatable); "
                         f"names: {', '.join(NAMES[:NP])}, wind_e_<h>m, wind_n_<h>m")
    ap.add_argument("--free", action="append", default=[], metavar="NAME",
                    help=f"fit a parameter that is held by default ({', '.join(HELD)})")
    ap.add_argument("--use-parachute-drift", action="store_true",
                    help="add the wind measured under the parachute (PARACHUTE_DRIFT) as a fit "
                         "channel; by default it is only the check printed at the end")
    ap.add_argument("--free-ground-wind", action="store_true",
                    help="trial: free the wind at 2 m (a gust at rail exit) and hold the thrust "
                         "offset near zero; needs --out or --dry-run")
    ap.add_argument("--airframe", choices=("asflown", "profile"), default="asflown",
                    help="fit the estimate of the vehicle flown (default) or the vehicle "
                         "profile's shorter OpenRocket model")
    ap.add_argument("--start", choices=("nominal", "calibration"), default="nominal",
                    help="start from the nominal values or from the current calibration.json")
    ap.add_argument("--out", type=Path, default=None,
                    help="write the calibration here instead of the scenario's calibration.json")
    args = ap.parse_args()
    if args.free_ground_wind and not (args.dry_run or args.out):
        ap.error("--free-ground-wind is a trial: give --out or --dry-run")
    global USE_DRIFT, AIRFRAME, FREE_GROUND
    FREE_GROUND = args.free_ground_wind
    USE_DRIFT = args.use_parachute_drift
    AIRFRAME = args.airframe

    x_full = X0.copy()
    if args.start == "calibration":
        x_full = np.clip(x_from(sc.load_calibration()), LO, HI)
    held = dict(HELD)
    for name in args.free:
        if name not in held:
            ap.error(f"--free takes one of {sorted(held)}")
        del held[name]
    for item in args.fix:
        name, _, value = item.partition("=")
        if name not in NAMES or not value:
            ap.error(f"--fix wants NAME=VALUE with NAME one of {NAMES}")
        held[name] = float(value)
    fixed = {NAMES.index(name): value for name, value in held.items()}
    for i, v in fixed.items():
        x_full[i] = v
    unused = () if FREE_GROUND else (len(X0) - 2, len(X0) - 1)
    free = np.array([i for i in range(len(X0)) if i not in fixed and i not in unused])

    def full(xf):
        x = x_full.copy()
        x[free] = xf
        return x

    pool = mp.get_context("spawn").Pool(args.workers) if args.workers > 1 else None

    def res(xf):
        return residuals(full(xf))

    def jac(xf):
        x = full(xf)
        r0 = residuals(x)
        jobs = [(x, int(i), r0, USE_DRIFT, AIRFRAME, FREE_GROUND) for i in free]
        cols = pool.map(_column, jobs) if pool else [_column(j) for j in jobs]
        return np.column_stack(cols)

    r_start = residuals(x_full)
    print(f"start cost {0.5 * float(r_start @ r_start):.1f}", flush=True)
    sol = least_squares(res, x_full[free], jac=jac, bounds=(LO[free], HI[free]),
                        x_scale=STEP[free] * 20.0, max_nfev=args.max_nfev, verbose=1)
    if pool:
        pool.close()

    x = full(sol.x)
    # Parameter spread from the Gauss-Newton covariance, scaled by the fit's
    # own residual variance (the channel sigmas are nominal).
    J = sol.jac
    dof = max(1, len(sol.fun) - len(free))
    cov = np.linalg.pinv(J.T @ J) * float(sol.fun @ sol.fun) / dof
    sd = np.zeros(len(x))
    sd[free] = np.sqrt(np.clip(np.diag(cov), 0.0, None))
    print(f"\nfinal cost {sol.cost:.1f}  ({sol.message})")
    for i, (name, v, s, lo, hi) in enumerate(zip(NAMES, x, sd, LO, HI)):
        if i in unused:
            continue
        flag = "  (held)" if i in fixed else (
            "  <-- at bound" if (v - lo < 1e-6 or hi - v < 1e-6) else "")
        print(f"  {name:16s} {v:9.4f} +/- {s:.4f}{flag}")

    cal = calibration_from(x)
    fs = sc.load_flight_states()
    sim = sc.replay_open_loop(duration=FIT_T1 + 0.02, calibration=cal, states=fs)
    cmp_ = sc.compare_to_flight(sim, fs, FIT_T0, FIT_T1)
    print("\nopen-loop replay vs flight (rms):")
    for k, v in cmp_.items():
        if k.endswith("_rms") and "cmd" not in k:
            print(f"  {k:18s} {v:7.3f}")
    print("\nfitted wind (from, speed):")
    for h, spd, frm in cal.wind_profile():
        print(f"  {h:6.0f} m   {spd:5.1f} m/s from {frm:5.0f} deg")
    print("wind measured under the parachute (height, east, north):")
    for h, east, north, _ in PARACHUTE_DRIFT:
        w = cal.wind_enu(h)
        print(f"  {h:6.0f} m   {east:5.1f} {north:5.1f} m/s   fitted {w[0]:5.1f} {w[1]:5.1f}")

    if not args.dry_run:
        extra = dict(
            fit_window_s=[FIT_T0, FIT_T1],
            fit_cost=round(float(sol.cost), 1),
            open_loop_rms={k: round(v, 4) for k, v in cmp_.items() if k.endswith("_rms") and "cmd" not in k},
            one_sigma={n: round(float(s), 4) for i, (n, s) in enumerate(zip(NAMES, sd))
                       if i not in fixed and i not in unused},
        )
        if fixed:
            extra["held"] = {NAMES[i]: v for i, v in fixed.items()}
        extra["parachute_drift"] = {
            "used_in_fit": bool(USE_DRIFT),
            "rows": [{"alt_m": h, "east_mps": east, "north_mps": north,
                      "fitted_east_mps": round(float(cal.wind_enu(h)[0]), 2),
                      "fitted_north_mps": round(float(cal.wind_enu(h)[1]), 2)}
                     for h, east, north, _ in PARACHUTE_DRIFT],
        }
        sc.save_calibration(cal, args.out, **extra)
        print(f"\nwrote {args.out or sc.CALIBRATION_PATH}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
