#!/usr/bin/env python3
"""Run the self-contained 67 mm GTV Blue 2026-12-06 scenario.

Examples
--------
    python3 scripts/run_gtv_blue_20261206.py
    python3 scripts/run_gtv_blue_20261206.py --mode closed-loop
    python3 scripts/run_gtv_blue_20261206.py --mode open-loop --out-dir output
    python3 scripts/run_gtv_blue_20261206.py --mode both \
        --plant-control-scale 0.2 --wind-speed 4.0 --wind-from-deg 270

The default is the current nominal plant with no wind: the same controller
settings used by the Dec 6 calibration audit.  The last command above is the
2x-reduced-authority / west-wind stress case from the report.  This is a
calibration/regression scenario, not a flight-validated controller.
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

from tinkerrocket_sim.simulation.closed_loop_sim import run_closed_loop  # noqa: E402
from tinkerrocket_sim.simulation.gtv_blue_f67_20261206 import (  # noqa: E402
    DEFAULT_DURATION_S,
    DEFAULT_WIND_FROM_DEG,
    SENSOR_SEED,
    build_rocket,
    closed_loop_summary,
    load_commands,
    load_reference,
    make_config,
    open_loop_summary,
    replay_open_loop,
)


def _clean(value):
    if isinstance(value, dict):
        return {k: _clean(v) for k, v in value.items()}
    if isinstance(value, float) and not np.isfinite(value):
        return None
    return value


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=("closed-loop", "open-loop", "both"), default="both")
    ap.add_argument(
        "--plant-control-scale",
        type=float,
        default=1.0,
        help="scale for pitch/yaw control moment and direct force (nominal 1.0; report stress case 0.2)",
    )
    ap.add_argument("--wind-speed", type=float, default=0.0, help="steady wind speed, m/s")
    ap.add_argument(
        "--wind-from-deg",
        type=float,
        default=DEFAULT_WIND_FROM_DEG,
        help="direction the wind comes FROM, degrees (0=N, 90=E; default west)",
    )
    ap.add_argument("--duration", type=float, default=DEFAULT_DURATION_S)
    ap.add_argument("--seed", type=int, default=SENSOR_SEED)
    ap.add_argument(
        "--tilt-limit",
        type=float,
        default=45.0,
        help="boost/coast flight-stabilization tilt latch limit in this scenario, degrees",
    )
    ap.add_argument("--out-dir", default=None, help="if set, save CSVs and summary.json here")
    args = ap.parse_args()

    out_dir = Path(args.out_dir) if args.out_dir else None
    if out_dir:
        out_dir.mkdir(parents=True, exist_ok=True)
    reference = load_reference()
    summary: dict = {
        "scenario": "gtv-blue-f67-20261206",
        "mode": args.mode,
        "plant_control_scale": args.plant_control_scale,
        "wind_speed_mps": args.wind_speed,
        "wind_from_deg": args.wind_from_deg,
        "seed": args.seed,
        "note": "calibration/regression scenario; not a flight-validated plant or controller",
    }

    if args.mode in ("closed-loop", "both"):
        print("running closed-loop...", flush=True)
        rocket = build_rocket(args.plant_control_scale)
        cfg = make_config(
            duration=args.duration,
            wind_speed=args.wind_speed,
            wind_from_deg=args.wind_from_deg,
            sensor_seed=args.seed,
            flight_stabilization_tilt_limit_deg=args.tilt_limit,
        )
        result = run_closed_loop(rocket, cfg)
        summary["closed_loop"] = _clean(closed_loop_summary(result, reference))
        if out_dir:
            result.df.to_csv(out_dir / "closed_loop.csv", index=False)

    if args.mode in ("open-loop", "both"):
        print("running open-loop replay...", flush=True)
        commands = load_commands()
        replay_duration = min(args.duration, float(commands["t"].max()))
        replay = replay_open_loop(
            plant_control_scale=args.plant_control_scale,
            duration=replay_duration,
            wind_speed=args.wind_speed,
            wind_from_deg=args.wind_from_deg,
            commands=commands,
        )
        summary["open_loop"] = _clean(open_loop_summary(replay, reference))
        if out_dir:
            replay.to_csv(out_dir / "open_loop.csv", index=False)

    print(json.dumps(summary, indent=2))
    if out_dir:
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(f"saved outputs in {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
