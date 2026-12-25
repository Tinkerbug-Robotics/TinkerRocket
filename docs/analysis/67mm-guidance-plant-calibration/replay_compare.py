#!/usr/bin/env python3
"""Reproduce the 67 mm Dec 6 open-loop replay calibration metrics.

Inputs are the logged pitch/yaw fin commands (before the FC mixer) and the
flight-derived quantities in this directory.  The comparison deliberately uses
the same acceleration definition as the flight analysis:

    flight:  horizontal GNSS velocity derivative, 50 ms smoothed, projected on
             the current body right/down axes;
    sim:     horizontal translational acceleration from the 6-DOF state,
             projected on the same body axes.

Earlier runs compared that flight reference with the sim's *full* body
acceleration, including gravity/vertical.  That is not the same quantity.
This script is the clean baseline comparison.

Usage:
    PYTHONPATH=... python3 replay_compare.py [--out replay_metrics.csv]

The selected grid is small enough to run in a few minutes (1 kHz physics).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[2]
SIM_SRC = WORKSPACE / "tinkerrocket-sim/src"
sys.path.insert(0, str(SIM_SRC))

from tinkerrocket_sim.rocket.vehicle_profile import load_profile, to_rocket_definition  # noqa: E402
from tinkerrocket_sim.physics.sixdof import SixDOF, quat_to_dcm, quat_normalize  # noqa: E402

PROFILE = WORKSPACE / "vehicles/67mm-guidance-testbed.json"
LAUNCH_ANGLE_DEG = 86.5
DT = 0.001
DURATION = 4.0
WINDOW = (0.5, 3.5)
TILT_WINDOW = (0.5, 4.0)


def load_inputs():
    cmd = pd.read_csv(HERE / "openloop_sim.csv")
    flight = pd.read_csv(HERE / "openloop_flight.csv")
    tilt = pd.read_csv(HERE / "flight_tilt.csv")
    pos = pd.read_csv(HERE / "flight_position.csv")
    profile = load_profile(PROFILE)
    return cmd, flight, tilt, pos, profile


def make_rocket(profile, kt_scale: float, kf_scale: float):
    """Build the 67 mm definition with the flight-consistent yaw sign and fit
    scales on the control-fin moment (Kt) and direct normal force (Kf)."""
    rd = to_rocket_definition(profile, "F67W", use_control_aero=True)
    # Flight yaw: +yaw command -> +body-right acceleration.  The simulator's
    # default yaw plant is inverted; this is the verified correction.
    rd.cruciform_fins.Kf_yaw = -rd.cruciform_fins.Kf_yaw
    rd.cruciform_fins.Kt_yaw = -rd.cruciform_fins.Kt_yaw
    for name in ("Kt_pitch", "Kt_yaw"):
        setattr(rd.cruciform_fins, name, getattr(rd.cruciform_fins, name) * kt_scale)
    for name in ("Kf_pitch", "Kf_yaw"):
        setattr(rd.cruciform_fins, name, getattr(rd.cruciform_fins, name) * kf_scale)
    return rd


def replay(profile, commands, kt_scale: float, kf_scale: float, wind_mps: float = 0.0):
    rd = make_rocket(profile, kt_scale, kf_scale)
    sim = SixDOF(rd)
    state = sim.initial_state(LAUNCH_ANGLE_DEG, 0.0).to_array()
    tcmd = commands.t.values
    pcmd = commands.pitch_cmd.values
    ycmd = commands.yaw_cmd.values
    wind = np.array([wind_mps, 0.0, 0.0]) if wind_mps else None  # from west -> +east
    n = int(round(DURATION / DT))
    rows = []
    for i in range(n):
        t = i * DT
        pc = np.interp(t, tcmd, pcmd, left=0.0, right=pcmd[-1])
        yc = np.interp(t, tcmd, ycmd, left=0.0, right=ycmd[-1])
        fins = np.array([-yc, pc, yc, -pc], dtype=float)
        d = sim.derivatives(state, t, fin_deflections=fins, wind_enu=wind)
        R = quat_to_dcm(quat_normalize(state[6:10]))
        # Horizontal-only, body-axis projection (matches the flight reference).
        a_right = float((R.T @ np.array([d[0], d[1], 0.0]))[1])
        a_down = float((R.T @ np.array([d[0], d[1], 0.0]))[2])
        tilt = float(np.degrees(np.arccos(np.clip(R[2, 0], -1.0, 1.0))))
        rows.append((t, a_right, a_down, tilt, state[0], state[1]))
        state = sim.step_rk4(state, t, DT, fin_deflections=fins, wind_enu=wind)
    return pd.DataFrame(rows, columns=["t", "sim_right", "sim_down", "sim_tilt_deg", "sim_e_m", "sim_n_m"])


def metrics(simdf, flight, tilt, pos, kt_scale, kf_scale, wind):
    m = (flight.t >= WINDOW[0]) & (flight.t <= WINDOW[1])
    sr = np.interp(flight.t[m], simdf.t, simdf.sim_right)
    sd = np.interp(flight.t[m], simdf.t, simdf.sim_down)
    fr = flight.flight_right.values[m]
    fd = flight.flight_down.values[m]
    ft = tilt[tilt.t <= DURATION].tilt_deg.values
    # tilt comparison uses the simulation's own time range
    ft = np.interp(simdf.t, tilt.t, tilt.tilt_deg)
    both = (simdf.t >= TILT_WINDOW[0]) & (simdf.t <= TILT_WINDOW[1])
    ip = np.argmin(abs(simdf.t - 3.5))
    fp = np.argmin(abs(pos.t - 3.5))
    return {
        "kt_scale": kt_scale,
        "kf_scale": kf_scale,
        "wind_from_west_mps": wind,
        "flight_right_rms": float(np.sqrt(np.mean(fr**2))),
        "sim_right_rms": float(np.sqrt(np.mean(sr**2))),
        "right_corr": float(np.corrcoef(fr, sr)[0, 1]),
        "flight_down_rms": float(np.sqrt(np.mean(fd**2))),
        "sim_down_rms": float(np.sqrt(np.mean(sd**2))),
        "down_corr": float(np.corrcoef(fd, sd)[0, 1]),
        "tilt_rmse_deg": float(np.sqrt(np.mean((simdf.sim_tilt_deg[both] - ft[both])**2))),
        "tilt_corr": float(np.corrcoef(simdf.sim_tilt_deg[both], ft[both])[0, 1]),
        "sim_tilt_max_deg": float(simdf.sim_tilt_deg.max()),
        "flight_tilt_max_deg": float(tilt[tilt.t <= 4.0].tilt_deg.max()),
        "sim_tilt_at_3p5_deg": float(simdf.sim_tilt_deg.iloc[ip]),
        "flight_tilt_at_3p5_deg": float(np.interp(3.5, tilt.t, tilt.tilt_deg)),
        "sim_horizontal_offset_3p5_m": float(np.hypot(simdf.sim_e_m.iloc[ip], simdf.sim_n_m.iloc[ip])),
        "flight_horizontal_offset_3p5_m": float(np.hypot(pos.e_m.iloc[fp], pos.n_m.iloc[fp])),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(HERE / "replay_metrics.csv"))
    args = ap.parse_args()
    cmd, flight, tilt, pos, profile = load_inputs()

    rows = []
    # The flight's body axes are nominally + cruciform; these runs separate
    # control-fin moment (Kt) from direct normal force (Kf) and test the
    # west-wind hypothesis.
    for kt in (1.0, 1.2, 1.5, 2.0):
        sim = replay(profile, cmd, kt, 1.0, 0.0)
        rows.append(metrics(sim, flight, tilt, pos, kt, 1.0, 0.0))
    for kf in (0.0, 0.1, 0.2):
        sim = replay(profile, cmd, 1.0, kf, 0.0)
        rows.append(metrics(sim, flight, tilt, pos, 1.0, kf, 0.0))
    for wind in (2.0, 4.0):
        sim = replay(profile, cmd, 1.0, 1.0, wind)
        rows.append(metrics(sim, flight, tilt, pos, 1.0, 1.0, wind))
    out = pd.DataFrame(rows)
    out.to_csv(args.out, index=False)
    print(out.to_string(index=False))


if __name__ == "__main__":
    main()
