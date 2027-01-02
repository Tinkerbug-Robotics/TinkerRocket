#!/usr/bin/env python3
"""Fly the estimated 3 in testbed closed loop, one uncertain number changed at a time.

    python3 scripts/sensitivity_3in_testbed.py --jobs 2                    # H242, table on stdout
    python3 scripts/sensitivity_3in_testbed.py --motor J350 --jobs 2
    python3 scripts/sensitivity_3in_testbed.py --set accel_map=4 rate_gain=45   # other gains
    python3 scripts/sensitivity_3in_testbed.py --part 1/2 --out a.json     # half of the cases
    python3 scripts/sensitivity_3in_testbed.py --join a.json b.json        # the table from saved parts

Flown in half the Dec 6 wind (3.5 to 4.3 m/s above 10 m) from its pad attitude,
with the plan's gains (testbed_3in.PROPOSED).  Low and high values are those of
vehicle_estimate.json.  Offset and tilt are the largest from 0.3 s
to the end of steering (15 m/s).
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import multiprocessing as mp
import os
import sys
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import numpy as np  # noqa: E402

from tinkerrocket_sim.simulation import testbed_3in as tb  # noqa: E402
from tinkerrocket_sim.simulation.closed_loop_sim import run_closed_loop  # noqa: E402

BASE_ROCKET = dict(thrust_offset_mm=(1.4, 1.4))
BASE_CONFIG = dict(wind_mult=0.5)
# 20 deg of tab is more than the servo can hold at the J350's top speed.
MOTOR_CONFIG = {"H242": dict(duration=9.5, **tb.PROPOSED), "J350": dict(duration=14.0, max_fin_deg=15.0, **tb.PROPOSED)}


def _range(block, key):
    """Low and high of a number in vehicle_estimate.json, as factors on its value."""
    x = tb.load_vehicle()[block][key]
    return x["low"] / x["value"], x["high"] / x["value"]


def _pct(f):
    return f"{100 * (f - 1):+.0f} %"


_tab, _cna, _drag = _range("tab", "force_N_per_deg"), _range("aero", "CNa_per_rad"), _range("aero", "CA_80mps")
_tab20, _loss = (tb.load_vehicle()["tab"][k] for k in ("force_N_at_20deg", "speed_loss_factor"))
_cp, _lift, _damp = (tb.load_vehicle()["aero"][k] for k in ("cp_from_nose_m", "body_lift_K", "damping_scale"))
_cp_fwd, _cp_aft = _cp["low"] - _cp["value"], _cp["high"] - _cp["value"]

CASES = {   # name: (rocket changes, configuration changes)
    "Estimate": ({}, {}),
    f"Tab force x{_tab[0]:.1f}": (dict(tab=_tab[0]), {}),
    f"Tab force x{_tab[1]:.1f}": (dict(tab=_tab[1]), {}),
    **{f"Tab force at 20 deg {_tab20[k]:g} N": (dict(tab_20deg_N=_tab20[k]), {}) for k in ("low", "high")},
    "No tab force lost at speed": (dict(tab_speed_loss=0.0), {}),
    **{f"Tab force lost at speed x{_loss[k]:g}": (dict(tab_speed_loss=_loss[k]), {}) for k in ("low", "high")},
    f"Fin force {_pct(_cna[0])}": (dict(cna=_cna[0]), {}),
    f"Fin force {_pct(_cna[1])}": (dict(cna=_cna[1]), {}),
    f"Centre of pressure {-1e3 * _cp_fwd:.0f} mm forward": (dict(cp_shift_m=_cp_fwd), {}),
    f"Centre of pressure {1e3 * _cp_aft:.0f} mm aft": (dict(cp_shift_m=_cp_aft), {}),
    "Balance point 20 mm forward": (dict(cg_shift_m=-0.02), {}),
    "Balance point 20 mm aft": (dict(cg_shift_m=0.02), {}),
    f"Damping x{_damp['high']:g}": (dict(damping=_damp["high"]), {}),
    "Inertia -12 %": (dict(inertia=0.88), {}),
    "Inertia +12 %": (dict(inertia=1.12), {}),
    "Mass -5 %": (dict(mass=0.95), {}),
    "Mass +5 %": (dict(mass=1.05), {}),
    f"Body lift {_lift['low']:g}": (dict(body_lift_K=_lift["low"]), {}),
    f"Body lift {_lift['high']:g}": (dict(body_lift_K=_lift["high"]), {}),
    f"Drag {_pct(_drag[0])}": (dict(drag=_drag[0]), {}),
    f"Drag {_pct(_drag[1])}": (dict(drag=_drag[1]), {}),
    "Servo 25 ms": ({}, dict(servo_tau_s=0.019, servo_delay_s=0.006)),
    "Servo 110 ms": ({}, dict(servo_tau_s=0.08, servo_delay_s=0.03)),
    "Servo speed 150 deg/s": ({}, dict(servo_rate_dps=150.0)),
    "Hinge play 0": ({}, dict(play_deg=0.0)),
    "Hinge play 2 deg": ({}, dict(play_deg=2.0)),
    "Thrust off centre 0": (dict(thrust_offset_mm=(0.0, 0.0)), {}),
    "Thrust off centre 3.5 mm": (dict(thrust_offset_mm=(2.5, 2.5)), {}),
    "One-sided fins, 0.5 deg roll": (dict(roll_misalign_deg=0.5), {}),
    "Wind half as strong": ({}, dict(wind_mult=0.25)),
    "Wind twice as strong (Dec 6)": ({}, dict(wind_mult=1.0)),
    "Tab limit 15 deg": ({}, dict(max_fin_deg=15.0)),
    "Tab limit 20 deg": ({}, dict(max_fin_deg=20.0)),
    "Hardest: wind twice, tabs x0.8, thrust off centre 3.5 mm": (dict(tab=0.8, thrust_offset_mm=(2.5, 2.5)), dict(wind_mult=1.0)),
    "Command gain not scheduled": ({}, dict(schedule_map=False)),
    **{f"Flown law, gain {g:g}": ({}, dict(schedule_map=False, law="flown", accel_map=g)) for g in (4.0, 1.5, 1.0, 0.5)},
    "Command gain falls from 35 m/s": ({}, dict(map_v_ref=35.0)),
    "Rate gain 10": ({}, dict(rate_gain=10.0)),
    "Tabs held straight": ({}, dict(rate_gain=0.0, tilt_gain=0.0, max_fin_deg=0.001)),
}


def fly(job):
    motor, case, seed, extra, build = job
    rocket, config = CASES[case]
    rd = tb.build_rocket(motor, **{**BASE_ROCKET, **build, **rocket})
    cfg = tb.make_config(seed=seed, **{**BASE_CONFIG, **MOTOR_CONFIG[motor], **extra, **config})
    cfg.log_interval = 0.004
    with contextlib.redirect_stdout(io.StringIO()):
        res = run_closed_loop(rd, cfg)
    return [motor, case, seed, metrics(res, cfg.pn_max_fin_deg)]


def metrics(res, limit) -> dict:
    fr, d = tb.gtv.closed_loop_frame(res), res.df
    t, on = fr.t.to_numpy(float), fr.guid_active.to_numpy(bool)
    end = t[on].max() if on.any() else 0.0
    win = (t >= 0.3) & (t <= max(end, 0.31))
    off = np.hypot(fr.e_m, fr.n_m).to_numpy(float)
    fins = d.loc[on, [f"fin{i}_actual" for i in range(1, 5)]].to_numpy(float)
    cmds = d.loc[on, [f"fin{i}_cmd" for i in range(1, 5)]].to_numpy(float)
    torque = tb.hinge_torque_kgcm(np.abs(fins).max(axis=1), d.loc[on, "speed"].to_numpy(float)) if on.any() else np.zeros(1)
    pitch = np.hypot(fr.q_dps, fr.r_dps).to_numpy(float)
    return dict(offset_m=float(off[win].max()), offset_apogee_m=float(off[int(np.argmax(fr.u_m.to_numpy(float)))]),
                tilt_deg=float(fr.tilt_deg.to_numpy(float)[win].max()), apogee_m=float(res.apogee_m), speed_mps=float(res.max_speed_mps),
                fin_rms_deg=float(np.sqrt(np.mean(fins ** 2))) if on.any() else 0.0, fin_max_deg=float(np.abs(fins).max()) if on.any() else 0.0,
                saturated_pct=float(100 * np.mean(np.any(np.abs(cmds) >= limit - 0.01, axis=1))) if on.any() else 0.0,
                rate_rms_dps=float(np.sqrt(np.mean(pitch[win] ** 2))), steer_end_s=float(end),
                hinge_kgcm=float(np.max(torque)))


def table(rows) -> None:
    print("| Case | Largest offset, m | Offset at apogee, m | Largest tilt, deg | Turn rate RMS, deg/s | Tab RMS / max, deg | At the limit, % | Hinge torque, kg cm | Apogee, m |")
    print("|---|---|---|---|---|---|---|---|---|")
    for case in CASES:
        ms = [r[3] for r in rows if r[1] == case]
        if ms:
            q = {k: float(np.median([m[k] for m in ms])) for k in ms[0]}
            print(f"| {case} | {q['offset_m']:.1f} | {q['offset_apogee_m']:.1f} | {q['tilt_deg']:.1f} | {q['rate_rms_dps']:.0f} "
                  f"| {q['fin_rms_deg']:.1f} / {q['fin_max_deg']:.1f} | {q['saturated_pct']:.0f} | {q['hinge_kgcm']:.1f} | {q['apogee_m']:.0f} |")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--motor", choices=tb.MOTORS, default="H242")
    ap.add_argument("--seeds", type=int, default=1)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--cases", nargs="*", help="only cases whose name contains one of these")
    ap.add_argument("--set", nargs="*", default=[], metavar="NAME=VALUE",
                    help="controller settings for every case, e.g. map_v_ref=80 rate_gain=30")
    ap.add_argument("--rocket", nargs="*", default=[], metavar="NAME=VALUE",
                    help="rocket changes for every case, e.g. cg_shift_m=0.05")
    ap.add_argument("--part", default="1/1", help="I/N: every N-th case, starting at the I-th")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--join", type=Path, nargs="*")
    args = ap.parse_args()
    if args.join:
        table([r for p in args.join for r in json.loads(p.read_text())])
        return 0
    i, n = (int(x) for x in args.part.split("/"))
    names = [c for c in CASES if not args.cases or any(k.lower() in c.lower() for k in args.cases)][i - 1::n]
    extra, build = ({k: float(v) for k, v in (a.split("=") for a in given)} for given in (args.set, args.rocket))
    jobs = [(args.motor, c, s, extra, build) for c in names for s in range(1, 1 + args.seeds)]
    if args.jobs > 1:
        with mp.get_context("spawn").Pool(args.jobs) as pool:
            rows = pool.map(fly, jobs, chunksize=1)
    else:
        rows = [fly(j) for j in jobs]
    table(rows)
    if args.out:
        args.out.write_text(json.dumps(rows) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
