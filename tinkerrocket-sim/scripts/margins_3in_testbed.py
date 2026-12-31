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
# speed, time after ignition, motor burning: along each flight
POINTS = {"H242": ((30, 0.45, True), (50, 0.75, True), (70, 1.1, True), (78, 1.7, False), (60, 3.0, False), (40, 5.0, False), (25, 6.8, False)),
          "J350": ((50, 0.25, True), (100, 0.5, True), (150, 0.85, True), (190, 1.2, True), (203, 1.7, False), (150, 3.5, False), (100, 6.0, False), (50, 10.0, False))}
# Plants the margins have to survive.  Factors on the estimate.
PLANTS = {"estimate": {}, "tabs x1.5": dict(tab=1.5), "tabs x0.8": dict(tab=0.8), "tabs x1.5, damping x2.3": dict(tab=1.5, damping=2.3),
          "tabs x1.5, CG 20 mm aft, CP 25 mm forward": dict(tab=1.5, cg_shift_m=0.02, cp_shift_m=-0.025),
          "tabs x0.8, CG 20 mm forward, CP 25 mm aft": dict(tab=0.8, cg_shift_m=-0.02, cp_shift_m=0.025)}
LAWS = {"flown law": dict(rate_gain=0.0, tilt_gain=0.0), "flown law, scheduled": dict(rate_gain=0.0, tilt_gain=0.0, schedule_map=True),
        "new law as is": {}, "new law, command gain scheduled": dict(schedule_map=True),
        "new law, command gain and tilt hold scheduled": dict(schedule_map=True, tilt_fade_mps=80.0),
        "the same, 3 x rate gain": dict(schedule_map=True, tilt_fade_mps=80.0, rate_gain=30.0),
        # The plan's choice: docs/analysis/3in-testbed-characterization.
        **{f"proposed for the {motor}": law for motor, law in tb.PROPOSED.items()},
        # Chosen before the CFD showed the tabs to be 1.8 times stronger.
        "proposed before the CFD, H242": dict(schedule_map=True, map_v_ref=80.0, rate_gain=45.0, tilt_gain=60.0),
        "proposed before the CFD, J350": dict(schedule_map=True, map_v_ref=80.0, rate_gain=45.0, tilt_gain=15.0),
        # What today's flight code can do with its settings alone.
        **{f"flown law, gain {g:g}": dict(rate_gain=0.0, tilt_gain=0.0, accel_map=g) for g in (1.5, 1.0, 0.5)}}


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


def worst(motor, lag_s, law):
    out = dict(zeta=9.0, gain_margin=9.0, share=9.0)
    for name, kw in PLANTS.items():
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
    if args.out:
        args.out.write_text(json.dumps(res, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
