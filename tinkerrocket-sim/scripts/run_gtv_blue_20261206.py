#!/usr/bin/env python3
"""Run the 67 mm GTV Blue 2026-12-06 (F67W) flight-match scenario.

Examples
--------
    python3 scripts/run_gtv_blue_20261206.py
    python3 scripts/run_gtv_blue_20261206.py --mode closed-loop --plot dec6.png
    python3 scripts/run_gtv_blue_20261206.py --out-dir output
    python3 scripts/run_gtv_blue_20261206.py --wind none            # calm air
    python3 scripts/run_gtv_blue_20261206.py --no-control           # fins neutral
    python3 scripts/run_gtv_blue_20261206.py --plant-control-scale 0.5
    python3 scripts/run_gtv_blue_20261206.py --law rate_tilt --servo-tau-ms 32.5

The default is the flight as flown: pad attitude, 2.0 m rail, as-flown thrust,
the fitted east wind profile and airframe calibration, and the flown
station-keep / roll settings.  The closed loop runs the controller against the
plant; the open-loop replay flies the logged fin commands through the same
plant.  Both are compared with the flight log (``vs_flight``: sim minus flight,
0.3-4.0 s after launch).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SIM_ROOT = HERE.parent
sys.path.insert(0, str(SIM_ROOT / "src"))

from tinkerrocket_sim.simulation import gtv_blue_f67_20261206 as sc  # noqa: E402
from tinkerrocket_sim.simulation.closed_loop_sim import run_closed_loop  # noqa: E402

# Chart inks: the flight is the reference (text ink); the two simulations take
# the first two categorical slots.
INK_FLIGHT, INK_CLOSED, INK_OPEN = "#191919", "#257de0", "#f47230"
INK_TEXT, INK_MUTED, INK_GRID = "#191919", "#666666", "#e6e6e6"


def _clean(value):
    if isinstance(value, dict):
        return {k: _clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_clean(v) for v in value]
    if isinstance(value, (float, np.floating)):
        return float(value) if np.isfinite(value) else None
    if isinstance(value, np.integer):
        return int(value)
    return value


def plot_comparison(path: Path, states, closed=None, replay=None, title_note: str = "") -> None:
    """Small multiples: flight vs closed-loop sim vs open-loop replay."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    panels = [
        ("tilt_e_deg", "Nose tilt toward east (deg)"),
        ("tilt_n_deg", "Nose tilt toward north (deg)"),
        ("e_m", "East of the pad (m)"),
        ("n_m", "North of the pad (m)"),
        ("e_vel", "East velocity (m/s)"),
        ("n_vel", "North velocity (m/s)"),
        ("u_m", "Height above the pad (m)"),
        ("u_vel", "Climb rate (m/s)"),
        ("accel_cmd_e", "Commanded acceleration, east (m/s²)"),
        ("accel_cmd_n", "Commanded acceleration, north (m/s²)"),
    ]
    t_end = 5.6
    t_tilt = 4.3     # tilt panels are scaled to this; the arc-over at apogee runs off the top
    plt.rcParams.update({"font.size": 9, "font.family": "DejaVu Sans"})
    fig, axes = plt.subplots(5, 2, figsize=(11.0, 12.5), sharex=True)
    fs = states[(states.t >= 0.0) & (states.t <= t_end)]
    steer = states.t[states.guid_active.to_numpy(bool)]
    handles = {}
    for ax, (col, label) in zip(axes.ravel(), panels):
        fcol = sc.FLIGHT_COLUMN.get(col, col)
        ax.axvspan(float(steer.min()), float(steer.max()), color="#f3f3f3", lw=0, zorder=0)
        ax.axhline(0.0, color=INK_GRID, lw=1.0, zorder=1)
        if replay is not None and col in replay:
            m = replay.t <= t_end
            handles["Open-loop replay of the flight's fin commands"], = ax.plot(
                replay.t[m], replay[col][m], color=INK_OPEN, lw=2.0, zorder=2)
        if closed is not None and col in closed:
            m = closed.t <= t_end
            handles["Closed-loop simulation"], = ax.plot(
                closed.t[m], closed[col][m], color=INK_CLOSED, lw=2.0, zorder=3)
        handles["Flight log"], = ax.plot(fs.t, fs[fcol], color=INK_FLIGHT, lw=2.0, zorder=4)
        if col.startswith("tilt_"):
            seen = [fs[fcol][fs.t <= t_tilt]]
            seen += [d[col][(d.t >= 0.0) & (d.t <= t_tilt)] for d in (closed, replay)
                     if d is not None and col in d]
            lo = min(float(v.min()) for v in seen)
            hi = max(float(v.max()) for v in seen)
            pad = 0.08 * (hi - lo)
            ax.set_ylim(lo - pad, hi + pad)
        ax.set_title(label, loc="left", fontsize=9.5, color=INK_TEXT, pad=4)
        ax.grid(True, color=INK_GRID, lw=0.6)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color("#bdbdbd")
        ax.tick_params(colors=INK_MUTED, length=3)
        ax.set_xlim(0.0, t_end)
    for ax in axes[-1]:
        ax.set_xlabel("Time after launch (s)", color=INK_MUTED)
    order = [k for k in ("Flight log", "Closed-loop simulation",
                         "Open-loop replay of the flight's fin commands") if k in handles]
    fig.legend([handles[k] for k in order], order, loc="upper left", bbox_to_anchor=(0.06, 0.957),
               ncol=3, frameon=False, fontsize=9.5, handlelength=2.2, columnspacing=2.0)
    fig.suptitle("67 mm GTV Blue, F67W, 2026-12-06: simulation against the flight" + title_note,
                 x=0.065, y=0.985, ha="left", fontsize=12.5, color=INK_TEXT, fontweight="bold")
    fig.text(0.065, 0.012,
             "Shaded: flight stabilization steering in the flight.  Flight height and climb rate are the "
             "accelerometer-integrated channel; the rest is the flight EKF.\n"
             f"Tilt panels are scaled to the first {t_tilt:.1f} s; the arc-over at apogee runs off the top.",
             fontsize=8.5, color=INK_MUTED, ha="left")
    fig.tight_layout(rect=(0.03, 0.035, 0.99, 0.94))
    fig.savefig(path, dpi=150, facecolor="white")
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=("closed-loop", "open-loop", "both"), default="both")
    ap.add_argument("--wind", choices=("flight", "none"), default="flight",
                    help="'flight' = fitted height profile (east, 5-9 m/s); 'none' = calm")
    ap.add_argument("--wind-speed", type=float, default=None,
                    help="constant wind speed, m/s (overrides --wind)")
    ap.add_argument("--wind-from-deg", type=float, default=sc.DEFAULT_WIND_FROM_DEG,
                    help="direction a constant wind comes FROM, degrees (0=N, 90=E)")
    ap.add_argument("--plant-control-scale", type=float, default=1.0,
                    help="extra factor on pitch/yaw control moment and force, on top of the calibration")
    ap.add_argument("--thrust", choices=("asflown", "catalog"), default="asflown")
    ap.add_argument("--calibration", type=Path, default=None,
                    help="fly this calibration file instead of the scenario's calibration.json")
    ap.add_argument("--no-calibration", action="store_true",
                    help="fly the as-flown vehicle with no fitted corrections (and a rough east wind)")
    ap.add_argument("--no-control", action="store_true", help="closed loop with the fins held neutral")
    ap.add_argument("--law", choices=sorted(sc.LAWS), default="flown",
                    help="closed-loop pitch/yaw law: 'flown', or 'rate_tilt' = flown + rate damping "
                         "+ tilt hold in the boost")
    ap.add_argument("--servo-tau-ms", type=float, default=0.0,
                    help="guided-fin servo lag; the flight match uses 0, a PTK 7308 is about 32.5")
    ap.add_argument("--servo-delay-ms", type=float, default=0.0, help="guided-fin command delay")
    ap.add_argument("--max-fin-deg", type=float, default=None,
                    help=f"closed-loop fin limit (default: {sc.MAX_FIN_DEG:.0f} as flown, "
                         f"{sc.NEXT_MAX_FIN_DEG:.0f} with --law rate_tilt)")
    ap.add_argument("--duration", type=float, default=sc.DEFAULT_DURATION_S)
    ap.add_argument("--seed", type=int, default=sc.SENSOR_SEED)
    ap.add_argument("--tilt-limit", type=float, default=45.0,
                    help="flight-stabilization tilt latch, degrees (the flight's was not logged)")
    ap.add_argument("--pad-time", type=float, default=sc.PAD_TIME_S,
                    help="seconds on the pad before ignition, for the simulated EKF to settle")
    ap.add_argument("--out-dir", default=None, help="save CSVs and summary.json here")
    ap.add_argument("--plot", default=None, help="save a flight-vs-sim comparison figure (PNG) here")
    args = ap.parse_args()
    if args.calibration and not args.calibration.is_file():
        ap.error(f"no such calibration file: {args.calibration}")

    out_dir = Path(args.out_dir) if args.out_dir else None
    if out_dir:
        out_dir.mkdir(parents=True, exist_ok=True)
    cal = sc.Calibration() if args.no_calibration else sc.load_calibration(args.calibration)
    states = sc.load_flight_states()
    summary: dict = {
        "scenario": "gtv-blue-f67-20261206",
        "mode": args.mode,
        "calibration": cal.source,
        "calibration_file": None if args.no_calibration else (args.calibration or sc.CALIBRATION_PATH).name,
        "wind": ("constant" if args.wind_speed is not None else args.wind),
        "wind_profile_alt_speed_from": (
            sc._resolve_wind(cal, args.wind, args.wind_speed, args.wind_from_deg)[1]),
        "plant_control_scale": args.plant_control_scale,
        "thrust": args.thrust,
        "control": not args.no_control,
        "law": args.law,
        "servo_tau_ms": args.servo_tau_ms,
        "servo_delay_ms": args.servo_delay_ms,
        "seed": args.seed,
        "flight": sc.flight_summary(states),
    }
    wind_kw = dict(wind=args.wind, wind_speed=args.wind_speed, wind_from_deg=args.wind_from_deg)

    closed = replay = None
    if args.mode in ("closed-loop", "both"):
        print("running closed-loop...", flush=True)
        rocket = sc.build_rocket(args.plant_control_scale, calibration=cal, thrust=args.thrust)
        cfg = sc.make_config(
            duration=args.duration, sensor_seed=args.seed, calibration=cal,
            flight_stabilization_tilt_limit_deg=args.tilt_limit,
            control_enabled=not args.no_control, pad_time=args.pad_time, law=args.law,
            servo_tau_s=args.servo_tau_ms * 1e-3, servo_delay_s=args.servo_delay_ms * 1e-3,
            max_fin_deg=args.max_fin_deg, **wind_kw)
        summary["max_fin_deg"] = cfg.pn_max_fin_deg
        result = run_closed_loop(rocket, cfg)
        closed = sc.closed_loop_frame(result)
        summary["closed_loop"] = sc.closed_loop_summary(result, states)
        if out_dir:
            result.df.to_csv(out_dir / "closed_loop.csv", index=False)
            closed.to_csv(out_dir / "closed_loop_compare.csv", index=False)

    if args.mode in ("open-loop", "both"):
        print("running open-loop replay...", flush=True)
        replay = sc.replay_open_loop(
            plant_control_scale=args.plant_control_scale, calibration=cal, thrust=args.thrust,
            duration=min(args.duration, sc.COMPARE_T1 + 0.02), states=states, **wind_kw)
        summary["open_loop"] = sc.open_loop_summary(replay, states)
        if out_dir:
            replay.to_csv(out_dir / "open_loop.csv", index=False)

    summary = _clean(summary)
    print(json.dumps(summary, indent=2))
    if out_dir:
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(f"saved outputs in {out_dir}")
    if args.plot:
        note = ""
        if args.no_control:
            note = "  (fins neutral)"
        elif args.wind == "none" and args.wind_speed is None:
            note = "  (calm air)"
        if args.law != "flown":
            note += f"  (law: {args.law})"
        plot_comparison(Path(args.plot), states, closed, replay, note)
        print(f"saved figure {args.plot}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
