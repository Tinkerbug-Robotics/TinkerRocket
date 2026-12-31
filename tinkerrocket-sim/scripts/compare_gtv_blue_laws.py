#!/usr/bin/env python3
"""Fly the flown law and the rate-damping + boost-tilt-hold law through the same cases.

    python3 scripts/compare_gtv_blue_laws.py                      # tables on stdout
    python3 scripts/compare_gtv_blue_laws.py --out laws.json      # and every run's numbers
    python3 scripts/compare_gtv_blue_laws.py --seeds 8 --jobs 6
    python3 scripts/compare_gtv_blue_laws.py --max-fin-deg 15     # the flight's fin limit

The test bed is the 2026-12-06 F67 flight match; only the case's own change is
made to it.  Every case but "no servo lag" gives the guided fins the PTK 7308's
data-sheet lag (32.5 ms) and a 20 ms command delay, which is an assumption: the
servo has not been measured.
"""
from __future__ import annotations

import argparse
import contextlib
import dataclasses
import io
import json
import math
import multiprocessing as mp
import os
import sys
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import numpy as np  # noqa: E402

from tinkerrocket_sim.control.rate_tilt import RateTiltGains  # noqa: E402
from tinkerrocket_sim.simulation import gtv_blue_f67_20261206 as sc  # noqa: E402
from tinkerrocket_sim.simulation.closed_loop_sim import run_closed_loop  # noqa: E402

LAWS = ("flown", "rate_tilt")
TAU, DELAY = sc.PTK7308_TAU_S, 0.020
BARROWMAN = 1.0         # damp_scale; the calibration's is 2.3

# name -> what changes from the Dec 6 match
CASES = {
    "Dec 6": {},
    "Calm air": dict(wind="none"),
    "Wind x1.5": dict(wind_mult=1.5),
    "Ground gust (6 m/s from N, 0-25 m)": dict(gust=(0.0, 25.0, 0.0, -6.0)),
    "Light turbulence": dict(turbulence=7.7),
    "Control force x0.5": dict(force=0.5),
    "Control force x1.7": dict(force=1.7),
    "Damping x1.0 Barrowman": dict(damp=BARROWMAN),
    "Force x1.7, damping x1.0": dict(force=1.7, damp=BARROWMAN),
    "Force x0.5, damping x1.0": dict(force=0.5, damp=BARROWMAN),
    "No servo lag": dict(tau=0.0, delay=0.0),
    "Servo delay 50 ms": dict(delay=0.050),
}


def _fly(job):
    case, law, seed, kw, limit = job
    cal = sc.load_calibration()
    if "damp" in kw:
        cal = dataclasses.replace(cal, damp_scale=kw["damp"])
    mult = kw.get("wind_mult", 1.0)
    if mult != 1.0:
        cal = dataclasses.replace(cal, wind_east_mps=[mult * w for w in cal.wind_east_mps],
                                  wind_north_mps=[mult * w for w in cal.wind_north_mps])
    if "gust" in kw:
        # A 1-cosine gust in height on top of the fitted wind.
        lo, hi, east, north = kw["gust"]
        alts = sorted(set(np.arange(lo, hi + 1e-9, 1.25)) | set(cal.wind_alt_m))
        shape = [0.5 * (1.0 - math.cos(2.0 * math.pi * (h - lo) / (hi - lo))) if lo <= h <= hi else 0.0
                 for h in alts]
        base = [cal.wind_enu(h) for h in alts]
        cal = dataclasses.replace(cal, wind_alt_m=[float(h) for h in alts],
                                  wind_east_mps=[float(b[0] + s * east) for b, s in zip(base, shape)],
                                  wind_north_mps=[float(b[1] + s * north) for b, s in zip(base, shape)])
    cfg = sc.make_config(calibration=cal, sensor_seed=seed, law=law, wind=kw.get("wind", "flight"),
                         servo_tau_s=kw.get("tau", TAU), servo_delay_s=kw.get("delay", DELAY),
                         max_fin_deg=limit)
    cfg.gust_w20_mps = kw.get("turbulence", 0.0)
    cfg.physics_dt = 4e-4       # both laws give the same numbers at the default 1e-4
    with contextlib.redirect_stdout(io.StringIO()):
        result = run_closed_loop(sc.build_rocket(kw.get("force", 1.0), calibration=cal), cfg)
    return (case, law, seed), metrics(result, limit)


def metrics(result, limit) -> dict:
    fr, d = sc.closed_loop_frame(result), result.df
    win = ((fr.t >= sc.COMPARE_T0) & (fr.t <= sc.COMPARE_T1)).to_numpy()
    on = fr.guid_active.to_numpy(bool)
    fins = d.loc[on, [f"fin{i}_actual" for i in range(1, 5)]].to_numpy(float)
    cmds = d.loc[on, [f"fin{i}_cmd" for i in range(1, 5)]].to_numpy(float)
    off = np.hypot(fr.e_m, fr.n_m).to_numpy(float)
    return {
        "offset_max_m": float(off[win].max()),
        "offset_apogee_m": float(off[int(np.argmax(fr.u_m.to_numpy(float)))]),
        "tilt_max_deg": float(fr.tilt_deg.to_numpy(float)[win].max()),
        "apogee_m": float(result.apogee_m),
        "fin_rms_deg": float(np.sqrt(np.mean(fins ** 2))),
        "fin_travel_deg": float(np.abs(np.diff(fins, axis=0)).sum(axis=0).mean()),
        "saturated_pct": float(100.0 * np.mean(np.any(np.abs(cmds) >= limit - 0.01, axis=1))),
        "steering_end_s": float(fr.t[on].max()),
    }


# --------------------------------------------------------------------------
# Linear margins: one plane, frozen speed, states [offset, velocity, tilt, rate]
# --------------------------------------------------------------------------
def _plant(rd, speed, burning, force, damp_ratio):
    t = 0.6 if burning else 2.0
    m, inertia = rd.mass_at(t), rd.I_transverse_at(t)
    thrust = rd.motor.thrust_at(t)
    qs = 0.5 * 1.21 * speed ** 2 * rd.reference_area
    normal, arm = rd.CNa_total * qs, rd.cp_from_nose - rd.cg_at(t)
    fins = rd.cruciform_fins
    push = 2.0 * force * fins.Kf_pitch * (speed / fins.V_ref) ** 2
    turn = 2.0 * force * fins.Kt_pitch * (speed / fins.V_ref) ** 2
    A = np.array([[0, 1, 0, 0], [0, -normal / speed / m, (normal + thrust) / m, 0], [0, 0, 0, 1],
                  [0, normal * arm / speed / inertia, -normal * arm / inertia,
                   -damp_ratio * rd.C_pitch_damp * qs / speed / inertia]])
    return A, np.array([0.0, -push / m, 0.0, turn / inertia])


def _feedback(law, speed, burning):
    k = np.array([4.0 * 0.8, 4.0 * 1.5, 0.0, 0.0])
    if law == "rate_tilt":
        g = RateTiltGains()
        k[3] = g.rate_deg_per_rps * min(g.max_scale, (g.v_ref_mps / max(speed, g.v_min_mps)) ** 2)
        k[2] = g.boost_tilt_deg_per_rad if burning else 0.0
    return k


def margins(law, force=1.0, damp=None) -> dict:
    """Worst case over the steered speeds: extra loop gain and extra delay to instability."""
    cal = sc.load_calibration()
    rd = sc.build_rocket()
    ratio = 1.0 if damp is None else damp / cal.damp_scale
    w = np.logspace(-1.5, 2.5, 4000)
    gain, delay = 12.0, math.inf
    for burning, speeds in ((True, (25.0, 35.0, 45.0)), (False, (47.0, 40.0, 30.0, 20.0))):
        for v in speeds:
            A, B = _plant(rd, v, burning, force, ratio)
            k = _feedback(law, v, burning)

            def unstable(g):
                M = np.block([[A, B[:, None]], [-g * k[None, :] / TAU, np.array([[-1.0 / TAU]])]])
                return np.linalg.eigvals(M).real.max() > 0.0
            if unstable(1.0):
                return {"stable": False}
            gain = min(gain, next((g for g in np.arange(1.0, 12.0, 0.1) if unstable(g)), 12.0))
            loop = np.array([k @ np.linalg.solve(1j * wi * np.eye(4) - A, B) for wi in w]) / (1 + 1j * w * TAU)
            for i in np.flatnonzero(np.diff(np.sign(np.abs(loop) - 1.0))):
                delay = min(delay, ((np.angle(loop[i]) + np.pi) % (2.0 * np.pi)) / w[i])
    return {"stable": True, "gain": float(gain), "delay_ms": 1e3 * float(delay)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=4, help="sensor seeds per case (Dec 6 itself gets twice as many)")
    ap.add_argument("--jobs", type=int, default=max(1, min(8, (os.cpu_count() or 2) - 2)))
    ap.add_argument("--max-fin-deg", type=float, default=sc.NEXT_MAX_FIN_DEG, help="fin limit, both laws")
    ap.add_argument("--out", default=None, help="write every run's numbers to this JSON file")
    args = ap.parse_args()

    jobs = [(case, law, seed, kw, args.max_fin_deg) for case, kw in CASES.items() for law in LAWS
            for seed in range(1, 1 + args.seeds * (2 if not kw else 1))]
    with mp.get_context("spawn").Pool(args.jobs) as pool:
        runs = dict(pool.map(_fly, jobs, chunksize=1))

    print(f"Fin limit {args.max_fin_deg:g} deg.  Median over the seeds "
          "(worst seed in brackets for offset and tilt)\n")
    print("| Case | Law | Largest offset, m | Offset at apogee, m | Largest tilt, deg | Apogee, m "
          "| Fin RMS, deg | Fin travel, deg | Saturated, % | Steering ends, s |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for case in CASES:
        for law in LAWS:
            ms = [m for (c, l, _), m in runs.items() if (c, l) == (case, law)]
            med = {k: float(np.median([m[k] for m in ms])) for k in ms[0]}
            top = {k: max(m[k] for m in ms) for k in ms[0]}
            print(f"| {case} | {law} | {med['offset_max_m']:.2f} ({top['offset_max_m']:.2f}) "
                  f"| {med['offset_apogee_m']:.2f} | {med['tilt_max_deg']:.1f} ({top['tilt_max_deg']:.1f}) "
                  f"| {med['apogee_m']:.1f} | {med['fin_rms_deg']:.1f} | {med['fin_travel_deg']:.0f} "
                  f"| {med['saturated_pct']:.0f} | {med['steering_end_s']:.2f} |")

    print("\nLinear margins with the servo lag, worst over the steered speeds\n")
    print("| Plant | Law | Extra gain to instability | Extra delay to instability |")
    print("|---|---|---|---|")
    linear = {}
    for name, kw in (("As calibrated", {}), ("Damping x1.0 Barrowman", dict(damp=BARROWMAN)),
                     ("Force x1.7", dict(force=1.7)), ("Force x1.7, damping x1.0", dict(force=1.7, damp=BARROWMAN)),
                     ("Force x0.5, damping x1.0", dict(force=0.5, damp=BARROWMAN))):
        for law in LAWS:
            m = linear[f"{name} / {law}"] = margins(law, **kw)
            print(f"| {name} | {law} | " + (f"x{m['gain']:.1f} | {m['delay_ms']:.0f} ms |" if m["stable"]
                                          else "already unstable | - |"))
    if args.out:
        rows = [dict(case=c, law=l, seed=s, **m) for (c, l, s), m in runs.items()]
        Path(args.out).write_text(json.dumps({"max_fin_deg": args.max_fin_deg, "runs": rows, "margins": linear}, indent=1) + "\n")
        print(f"\nsaved {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
