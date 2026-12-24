#!/usr/bin/env python3
"""Rebuild the vendored 2026-12-06 GTV Blue F67 scenario inputs from the flight log.

    python3 scripts/build_gtv_blue_20261206_inputs.py /path/to/flight_20261206_180657__9e28ab5c.bin

Writes, into ``scenarios/gtv_blue_f67_20261206/``:

``flight_states.csv``
    200 Hz launch-relative flight state, -0.2 .. 6.0 s:

    * ``q0..q3``      EKF attitude, body FRD -> NED, scalar first
    * ``tilt_deg``, ``tilt_e_deg``, ``tilt_n_deg``  nose off vertical and its
      east / north components (positive = nose leaning east / north)
    * ``p_dps q_dps r_dps``  body rates in the EKF's FRD frame
    * ``fx fy fz``    body specific force, FRD, m/s^2 (low-g accelerometer)
    * ``e_m n_m u_m`` / ``e_vel n_vel u_vel``  EKF position (launch-relative)
      and velocity, ENU
    * ``u_vel_ins u_m_ins``  climb rate and height integrated from rest from
      the accelerometer (less its axial offset, ``ACCEL_X_BIAS_MPS2``) and the
      EKF attitude.  This is the vertical reference: it tracks the raw GNSS
      Doppler to a constant ~0.1 s latency, while the EKF's own climb rate
      sits up to 2 m/s high in mid coast and its apogee ~4 m high.  The
      barometer cannot settle the last metre or two: its apogee is 126 m for
      5 C air and 130 m for 15 C, and the air temperature was not recorded.
    * ``pitch_cmd yaw_cmd roll_cmd``  fin commands, deg (pitch/yaw are the
      pre-mixer flight-stabilization commands, 0 while it is not steering)
    * ``accel_cmd_e accel_cmd_n``  station-keep acceleration command, m/s^2
    * ``guid_active``  1 while flight stabilization is steering

``thrust_asflown.csv``
    The boost's axial specific force ``fx_mps2`` with the speed and height it
    was measured at, plus ``thrust_n = m*fx + drag`` for the uncalibrated
    profile.  The scenario rebuilds the thrust from ``fx_mps2`` with its own
    drag calibration, so the simulated boost reproduces the flown axial
    acceleration whatever mass and drag are assumed.

The raw IMU record is logged in a frame with y and z NEGATED relative to the
EKF body frame: regressing the body rates implied by the EKF quaternion on the
logged gyro gives diag(+1, -1, -1) to within 2 % (and the pad accelerometer
agrees).  ``p q r`` and ``fx fy fz`` here are already converted to FRD.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.signal import butter, filtfilt

HERE = Path(__file__).resolve().parent
SIM_ROOT = HERE.parent
REPO_ROOT = SIM_ROOT.parent
sys.path.insert(0, str(SIM_ROOT / "src"))
sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))

from tinkerrocket_sim.physics import atmosphere as atm  # noqa: E402
from tinkerrocket_sim.physics.drag import compute_Cd  # noqa: E402
from tinkerrocket_sim.rocket.vehicle_profile import load_profile, to_rocket_definition  # noqa: E402
from tinkerrocket_sim.simulation.gtv_blue_f67_20261206 import ACCEL_X_BIAS_MPS2  # noqa: E402

OUT_DIR = SIM_ROOT / "scenarios" / "gtv_blue_f67_20261206"
PROFILE_PATH = REPO_ROOT / "vehicles" / "67mm-guidance-testbed.json"

# Launch event, seconds after the first IMU record (ignition onset on the
# axial accelerometer; the same zero the existing commands.csv uses).
LAUNCH_S = 2.386
STATE_RATE_HZ = 200.0
T_START, T_END = -0.2, 6.0
G0 = 9.80665


def _frame(records: list[dict]) -> pd.DataFrame:
    return pd.DataFrame(
        [{k: v for k, v in r.items() if not isinstance(v, (list, dict, bytes))} for r in records]
    )


def _lowpass(x: np.ndarray, t: np.ndarray, cutoff_hz: float) -> np.ndarray:
    fs = 1.0 / np.median(np.diff(t))
    b, a = butter(2, cutoff_hz / (fs / 2.0))
    return filtfilt(b, a, x)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("flight_bin", type=Path)
    ap.add_argument("--out-dir", type=Path, default=OUT_DIR)
    args = ap.parse_args()

    from flight_report.flight import Flight  # noqa: E402  (Data_Analysis)

    rec = Flight.from_bin(args.flight_bin).records
    imu, ns, fsb = _frame(rec["ISM6HG256"]), _frame(rec["NonSensor"]), _frame(rec["FlightStabilization"])
    t0_us = imu.time_us.iloc[0] + int(round(LAUNCH_S * 1e6))
    for d in (imu, ns, fsb):
        d["t"] = (d.time_us - t0_us) / 1e6

    t = np.round(np.arange(T_START, T_END + 1e-9, 1.0 / STATE_RATE_HZ), 6)
    out = pd.DataFrame({"t": t})

    # --- attitude -----------------------------------------------------------
    q = ns[["q0", "q1", "q2", "q3"]].to_numpy(float)
    for i in range(1, len(q)):
        if np.dot(q[i], q[i - 1]) < 0.0:
            q[i] = -q[i]
    qi = np.column_stack([np.interp(t, ns.t, q[:, k]) for k in range(4)])
    qi /= np.linalg.norm(qi, axis=1, keepdims=True)
    for k in range(4):
        out[f"q{k}"] = qi[:, k]
    q0, q1, q2, q3 = qi.T
    nose_n = 1.0 - 2.0 * (q2 * q2 + q3 * q3)
    nose_e = 2.0 * (q1 * q2 + q0 * q3)
    nose_u = -2.0 * (q1 * q3 - q0 * q2)
    out["tilt_deg"] = np.degrees(np.arccos(np.clip(nose_u, -1.0, 1.0)))
    out["tilt_e_deg"] = np.degrees(np.arctan2(nose_e, nose_u))
    out["tilt_n_deg"] = np.degrees(np.arctan2(nose_n, nose_u))

    # --- IMU: logged frame -> EKF FRD body frame is diag(+1, -1, -1) --------
    ti = imu.t.to_numpy(float)
    for name, col, sign in (
        ("p_dps", "gyro_x", 1.0), ("q_dps", "gyro_y", -1.0), ("r_dps", "gyro_z", -1.0),
        ("fx", "low_acc_x", 1.0), ("fy", "low_acc_y", -1.0), ("fz", "low_acc_z", -1.0),
    ):
        out[name] = sign * np.interp(t, ti, _lowpass(imu[col].to_numpy(float), ti, 25.0))

    # --- EKF position / velocity, launch-relative ---------------------------
    pad = ns[(ns.t > -1.0) & (ns.t < -0.05)]
    for name, col in (("e_m", "e_pos"), ("n_m", "n_pos"), ("u_m", "u_pos")):
        out[name] = np.interp(t, ns.t, ns[col]) - float(pad[col].mean())
    for name, col in (("e_vel", "e_vel"), ("n_vel", "n_vel"), ("u_vel", "u_vel")):
        out[name] = np.interp(t, ns.t, ns[col])

    # --- inertial vertical channel, from rest --------------------------------
    r20 = 2.0 * (q1 * q3 - q0 * q2)
    r21 = 2.0 * (q2 * q3 + q0 * q1)
    r22 = 1.0 - 2.0 * (q1 * q1 + q2 * q2)
    a_up = -(r20 * (out.fx.to_numpy(float) - ACCEL_X_BIAS_MPS2)
             + r21 * out.fy.to_numpy(float) + r22 * out.fz.to_numpy(float)) - G0
    a_up[t < 0.0] = 0.0
    a_up[(t >= 0.0) & (a_up < 0.0) & (t < 0.05)] = 0.0     # held down until thrust > weight
    dt_s = 1.0 / STATE_RATE_HZ
    v_ins = np.concatenate([[0.0], np.cumsum(0.5 * (a_up[1:] + a_up[:-1]) * dt_s)])
    out["u_vel_ins"] = v_ins
    out["u_m_ins"] = np.concatenate([[0.0], np.cumsum(0.5 * (v_ins[1:] + v_ins[:-1]) * dt_s)])

    # --- commands -----------------------------------------------------------
    act = fsb.active.astype(float).to_numpy()
    out["guid_active"] = (np.interp(t, fsb.t, act, left=0.0, right=0.0) > 0.5).astype(int)
    for name, col in (("pitch_cmd", "pitch_fin_cmd"), ("yaw_cmd", "yaw_fin_cmd"),
                      ("accel_cmd_e", "accel_cmd_e"), ("accel_cmd_n", "accel_cmd_n")):
        out[name] = np.interp(t, fsb.t, fsb[col].to_numpy(float) * act, left=0.0, right=0.0)
    out["roll_cmd"] = np.interp(t, ns.t, ns.roll_cmd.to_numpy(float))

    args.out_dir.mkdir(parents=True, exist_ok=True)
    out.round(5).to_csv(args.out_dir / "flight_states.csv", index=False)

    # --- as-flown thrust ----------------------------------------------------
    rd = to_rocket_definition(load_profile(PROFILE_PATH), "F67W", use_control_aero=True)
    tt = np.round(np.arange(0.0, 1.0 + 1e-9, 0.005), 4)
    fx = np.interp(tt, ti, _lowpass(imu.low_acc_x.to_numpy(float), ti, 40.0))
    vu = np.interp(tt, ns.t, ns.u_vel)
    alt = np.interp(tt, ns.t, ns.u_pos) - float(pad.u_pos.mean())
    thrust = np.zeros_like(tt)
    for i, ti_ in enumerate(tt):
        v = max(float(vu[i]), 0.0)
        drag = 0.0
        if v > 0.1:
            qdyn = 0.5 * atm.air_density(max(float(alt[i]), 0.0)) * v * v
            drag = qdyn * rd.reference_area * compute_Cd(rd, v, max(float(alt[i]), 0.0))
        thrust[i] = rd.mass_at(float(ti_)) * fx[i] + drag
    # Before first motion the accelerometer reads the rail's support, not
    # thrust; after burnout m*fx + drag is noise about zero.
    done = (tt > 0.5) & (thrust < 3.0)
    end = int(np.argmax(done)) if np.any(done) else len(tt) - 1
    thrust[end:] = 0.0
    thrust = np.clip(thrust, 0.0, None)
    keep = slice(0, end + 1)
    pd.DataFrame({"t": tt[keep], "fx_mps2": fx[keep], "speed_mps": np.clip(vu[keep], 0.0, None),
                  "alt_m": np.clip(alt[keep], 0.0, None), "thrust_n": thrust[keep]}).round(4).to_csv(
        args.out_dir / "thrust_asflown.csv", index=False)

    impulse = float(np.trapezoid(thrust[keep], tt[keep]))
    print(f"flight_states.csv: {len(out)} rows, {t[0]:.2f}..{t[-1]:.2f} s")
    print(f"thrust_asflown.csv: burn {tt[end]:.3f} s, peak {thrust.max():.1f} N, impulse {impulse:.1f} N*s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
