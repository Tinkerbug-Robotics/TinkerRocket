#!/usr/bin/env python3
"""Stability margins of the 3 in testbed against speed, servo lag and gains (one plane, frozen speed).

    python3 scripts/margins_3in_testbed.py               # tables on stdout
    python3 scripts/margins_3in_testbed.py --out m.json

The vehicle is the estimate in scenarios/testbed_3in/vehicle_estimate.json; rerun
when it changes.  "Lag" is time constant plus delay of tab and servo together,
three quarters of it as a first-order lag and one quarter as a pure delay.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from tinkerrocket_sim.simulation import testbed_3in as tb  # noqa: E402

LAGS_MS = (10, 20, 35, 50, 75, 100, 150)
# speed, time after ignition, motor burning: along each flight, the last moment of the burn included (the tilt hold
# still works there, at top speed and with the lightest rocket: the worst point of the H242)
POINTS = {"H242": ((30, 0.45, True), (50, 0.75, True), (70, 1.1, True), (81, 1.45, True), (78, 1.7, False), (60, 3.0, False), (40, 5.0, False), (25, 6.8, False)),
          "J350": ((50, 0.25, True), (100, 0.5, True), (150, 0.85, True), (190, 1.2, True), (208, 1.55, True), (203, 1.7, False), (150, 3.5, False), (100, 6.0, False), (50, 10.0, False))}
# Plants the margins have to survive.  Factors on the estimate.
PLANTS = {"estimate": {}, "tabs x1.5": dict(tab=1.5), "tabs x0.8": dict(tab=0.8), "tabs x1.5, damping x2.3": dict(tab=1.5, damping=2.3),
          "tabs x1.5, CG 20 mm aft, CP 25 mm forward": dict(tab=1.5, cg_shift_m=0.02, cp_shift_m=-0.025),
          "tabs x0.8, CG 20 mm forward, CP 25 mm aft": dict(tab=0.8, cg_shift_m=-0.02, cp_shift_m=0.025)}
LAWS = {"flown law": dict(rate_gain=0.0, tilt_gain=0.0), "flown law, scheduled": dict(rate_gain=0.0, tilt_gain=0.0, schedule_map=True),
        "new law as is": {}, "new law, scheduled": dict(schedule_map=True, map_v_ref=80.0),
        # The plan's choice: docs/analysis/3in-testbed-characterization.
        "proposed": tb.PROPOSED,
        # Chosen before the CFD showed the tabs to be 1.8 times stronger.
        "proposed before the CFD, H242": dict(schedule_map=True, map_v_ref=80.0, rate_gain=45.0, tilt_gain=60.0),
        "proposed before the CFD, J350": dict(schedule_map=True, map_v_ref=80.0, rate_gain=45.0, tilt_gain=15.0),
        # What today's flight code can do with its settings alone.
        **{f"flown law, gain {g:g}": dict(rate_gain=0.0, tilt_gain=0.0, accel_map=g) for g in (1.5, 1.0, 0.5)}}


def slopes() -> dict:
    """Tab force per degree between neighbouring angles of the CFD's curves, as a factor on that of small movements.

    The plants above take the same factor at every angle.  A rocket that holds its tabs at 15 to 20 deg against the
    wind feels the slope there.
    """
    angles, rows, speeds = tb.build_rocket("J350").tab_force_curve
    steps = zip(angles[:-1], angles[1:])
    at = {f"{a:.0f} to {b:.0f} deg at {v:.0f} m/s": float((row[i + 1] - row[i]) / (b - a))
          for i, (a, b) in enumerate(steps) for v, row in ((speeds[0], rows[0]), (speeds[-1], rows[-1]))}
    return {**dict(sorted(at.items(), key=lambda kv: kv[1])), "twice the slope of small movements": 2.0}


def split(lag_s):
    return 0.75 * lag_s, 0.25 * lag_s


def airframe(rd, v, t):
    A, B = tb.linear_plant(rd, v, t)
    w = float(np.sqrt(-A[3, 2]))
    e = np.linalg.eigvals(A[1:, 1:])
    osc = e[e.imag > 0]
    return A, B, w, float(-osc[0].real / abs(osc[0])) if len(osc) else 1.0


def point(rd, v, t, burning, lag_s, law):
    """Damping ratio of the fast swing, the extra loop gain that brings it to zero, and the growth of the slowest root."""
    A, B, w, z0 = airframe(rd, v, t)
    k = tb.feedback(v, burning, **law)
    tau, d = split(lag_s)
    _, z, grow = tb.swing(tb.closed_loop(A, B, k, tau, d), w)
    gain = 0.0
    if z > 0:
        gain = next((float(g) for g in np.arange(1.0, 8.01, 0.1) if tb.swing(tb.closed_loop(A, B, k, tau, d, g), w)[1] <= 0), 8.0)
    return dict(airframe_hz=w / 2 / np.pi, airframe_zeta=z0, zeta=z, growth=grow, gain_margin=gain)


def worst(motor, lag_s, law, plants=PLANTS):
    out = dict(zeta=9.0, gain_margin=9.0, share=9.0)
    for name, kw in plants.items():
        rd = tb.build_rocket(motor, **kw)
        for v, t, burning in POINTS[motor]:
            p = point(rd, v, t, burning, lag_s, law)
            if p["zeta"] < out["zeta"]:
                out.update(zeta=p["zeta"], where=f"{v} m/s, {name}")
            out["gain_margin"] = min(out["gain_margin"], p["gain_margin"])
            out["share"] = min(out["share"], p["zeta"] / p["airframe_zeta"])      # of the airframe's own damping
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    res = {}
    for motor in tb.MOTORS:
        rd = tb.build_rocket(motor)
        print(f"\n## {motor}: damping ratio of the swing, estimate plant, new law as is\n")
        print("| Speed m/s | Motor | Swing Hz | Airframe alone | " + " | ".join(f"{x} ms" for x in LAGS_MS) + " |")
        print("|" + "---|" * (4 + len(LAGS_MS)))
        for v, t, b in POINTS[motor]:
            r = [point(rd, v, t, b, x / 1e3, LAWS["new law as is"]) for x in LAGS_MS]
            print(f"| {v} | {'on' if b else 'off'} | {r[0]['airframe_hz']:.1f} | {r[0]['airframe_zeta']:.2f} | " + " | ".join(f"{q['zeta']:.2f}" for q in r) + " |")
        print(f"\n### {motor}: worst over speeds and {len(PLANTS)} plants: damping ratio / extra gain until the swing grows\n")
        print("| Law | " + " | ".join(f"{x} ms" for x in LAGS_MS) + " |")
        print("|" + "---|" * (1 + len(LAGS_MS)))
        for name, law in LAWS.items():
            r = [worst(motor, x / 1e3, law) for x in LAGS_MS]
            res[f"{motor} / {name}"] = dict(zip(map(str, LAGS_MS), r))
            print(f"| {name} | " + " | ".join(f"{q['zeta']:.2f} / x{q['gain_margin']:.1f}" for q in r) + " |")
    print("\n### The proposed law on each stretch of the CFD's tab force curves: damping ratio / extra gain until the swing grows\n")
    print("| Stretch | Slope | " + " | ".join(f"{motor}, {x} ms" for motor in tb.MOTORS for x in (75, 100)) + " |")
    print("|" + "---|" * (2 + 2 * len(tb.MOTORS)))
    for name, f in slopes().items():
        plants = {name: dict(tab=f), **{f"{name}, CG and CP {s:+d}": dict(tab=f, cg_shift_m=0.02 * s, cp_shift_m=-0.025 * s) for s in (1, -1)}}
        r = [worst(motor, x / 1e3, tb.PROPOSED, plants) for motor in tb.MOTORS for x in (75, 100)]
        res[f"slope / {name}"] = dict(slope=f, H242=r[0], J350=r[2])
        print(f"| {name} | x{f:.2f} | " + " | ".join(f"{q['zeta']:.2f} / x{q['gain_margin']:.1f}" for q in r) + " |")
    if args.out:
        args.out.write_text(json.dumps(res, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
