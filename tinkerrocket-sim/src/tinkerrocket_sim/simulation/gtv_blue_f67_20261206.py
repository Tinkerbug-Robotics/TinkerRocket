"""Runnable 67 mm GTV Blue 2026-12-06 scenario.

This module pins the scenario used by the 2026-12-24 plant-calibration audit:

* the 67 mm guidance testbed profile and F67W motor;
* the flight's 86.5 deg launch and 2026-12-06 sensor seed;
* the flight controller's launch-origin, station-keep and roll settings;
* the optional per-axis control-aero scale and west-wind stress case; and
* the logged pre-mixer pitch/yaw commands and derived flight reference.

It is a calibration/regression scenario, not a flight-validated plant.  The
current outputs are documented in ``docs/analysis/67mm-guidance-plant-calibration``.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pandas as pd

from ..physics.sixdof import SixDOF, quat_normalize, quat_to_dcm
from ..rocket.vehicle_profile import load_profile, to_rocket_definition
from .closed_loop_sim import SimConfig

SIM_ROOT = Path(__file__).resolve().parents[3]
REPO_ROOT = SIM_ROOT.parent
PROFILE_PATH = REPO_ROOT / "vehicles" / "67mm-guidance-testbed.json"
SCENARIO_DIR = SIM_ROOT / "scenarios" / "gtv_blue_f67_20261206"
COMMANDS_PATH = SCENARIO_DIR / "commands.csv"
REFERENCE_PATH = SCENARIO_DIR / "flight_reference.csv"

MOTOR = "F67W"
LAUNCH_ANGLE_DEG = 86.5
HEADING_DEG = 0.0
SENSOR_SEED = 20261206
DEFAULT_DURATION_S = 4.5
DEFAULT_WIND_FROM_DEG = 270.0  # west, i.e. wind blows east
PHYSICS_DT = 0.001


def load_commands() -> pd.DataFrame:
    """Logged Dec 6 pre-mixer pitch/yaw commands (flight time, degrees)."""
    return pd.read_csv(COMMANDS_PATH)


def load_reference() -> pd.DataFrame:
    """Launch-relative flight state and GNSS-derived lateral acceleration."""
    return pd.read_csv(REFERENCE_PATH)


def build_rocket(plant_control_scale: float = 1.0):
    """Build the 67 mm vehicle, with the flight-consistent yaw sign.

    ``plant_control_scale`` scales pitch/yaw control moment and direct control
    force together.  The nominal model is 1.0; the report's stress case used
    0.2 with 4 m/s west wind.  Roll authority is not scaled.
    """
    if not PROFILE_PATH.is_file():
        raise FileNotFoundError(f"vehicle profile not found: {PROFILE_PATH}")
    rd = to_rocket_definition(load_profile(PROFILE_PATH), MOTOR, use_control_aero=True)

    # Dec 6 flight yaw is +body-right for +yaw command.  The packaged plant's
    # default yaw sign is opposite, so apply the verified correction.
    rd.cruciform_fins.Kf_yaw = -rd.cruciform_fins.Kf_yaw
    rd.cruciform_fins.Kt_yaw = -rd.cruciform_fins.Kt_yaw

    scale = float(plant_control_scale)
    if not np.isfinite(scale) or scale < 0.0:
        raise ValueError("plant_control_scale must be finite and non-negative")
    for name in ("Kt_pitch", "Kt_yaw", "Kf_pitch", "Kf_yaw"):
        setattr(rd.cruciform_fins, name, getattr(rd.cruciform_fins, name) * scale)
    return rd


def make_config(
    *,
    duration: float = DEFAULT_DURATION_S,
    wind_speed: float = 0.0,
    wind_from_deg: float = DEFAULT_WIND_FROM_DEG,
    sensor_seed: int = SENSOR_SEED,
    flight_stabilization_tilt_limit_deg: float = 45.0,
) -> SimConfig:
    """Return the Dec 6 station-keep/roll configuration used by the audit.

    Defaults are the current nominal plant with no wind.  For the report's
    stress case pass ``wind_speed=4.0`` and ``build_rocket(0.2)``.
    """
    return SimConfig(
        flight_stabilization_enabled=True,
        flight_stabilization_use_launch_origin=True,
        flight_stabilization_mode="station_keep",
        pn_kp_pos=0.8,
        pn_kd_vel=1.5,
        pn_max_accel_mps2=20.0,
        pn_max_fin_deg=15.0,
        pn_min_speed_mps=15.0,
        flight_stabilization_tilt_limit_boost_deg=flight_stabilization_tilt_limit_deg,
        flight_stabilization_tilt_limit_coast_deg=flight_stabilization_tilt_limit_deg,
        pn_target_alt_m=600.0,
        pn_target_e_m=0.0,
        pn_target_n_m=0.0,
        pn_accel_to_fin_deg=4.0,
        pn_accel_to_fin_qbar=False,
        pn_kp_pitch_angle=4.0,
        pn_kp_yaw_angle=4.0,
        pn_inner_mode="direct",
        pn_gain_V_ref=50.0,
        pn_gain_V_min=25.0,
        gain_V_ref=50.0,
        gain_V_min=25.0,
        gain_max_scale=3.0,
        roll_delay_s=0.25,
        roll_min_speed_mps=25.0,
        roll_setpoint_dps=0.0,
        roll_gain_schedule_enabled=True,
        use_firmware_roll_controller=False,
        kp_angle=2.0,
        rate_cap_dps=60.0,
        d_lpf_hz=10.0,
        pid_kp=0.02,
        pid_ki=0.002,
        pid_kd=0.0,
        control_enabled=True,
        launch_angle_deg=LAUNCH_ANGLE_DEG,
        heading_deg=HEADING_DEG,
        duration=duration,
        sensor_seed=sensor_seed,
        wind_speed=wind_speed,
        wind_direction_deg=wind_from_deg,
    )


def _wind_enu(speed: float, from_deg: float) -> np.ndarray | None:
    if speed == 0.0:
        return None
    rad = np.radians(from_deg)
    # Meteorological convention: direction the wind comes FROM.
    return np.array([-speed * np.sin(rad), -speed * np.cos(rad), 0.0])


def replay_open_loop(
    *,
    plant_control_scale: float = 1.0,
    duration: float = 4.0,
    wind_speed: float = 0.0,
    wind_from_deg: float = DEFAULT_WIND_FROM_DEG,
    commands: pd.DataFrame | None = None,
) -> pd.DataFrame:
    """Replay logged pitch/yaw commands through the 6-DOF plant.

    The logged commands are the FC's pre-mixer pitch/yaw commands, so roll is
    not included.  The output uses the same horizontal-acceleration definition
    as the flight reference: body projection of horizontal translational
    acceleration only (no gravity/vertical component).
    """
    if commands is None:
        commands = load_commands()
    rd = build_rocket(plant_control_scale)
    sim = SixDOF(rd)
    state = sim.initial_state(LAUNCH_ANGLE_DEG, HEADING_DEG).to_array()
    tcmd = commands["t"].to_numpy(float)
    pcmd = commands["pitch_cmd"].to_numpy(float)
    ycmd = commands["yaw_cmd"].to_numpy(float)
    wind = _wind_enu(float(wind_speed), float(wind_from_deg))
    rows = []
    for i in range(int(round(duration / PHYSICS_DT))):
        t = i * PHYSICS_DT
        pc = float(np.interp(t, tcmd, pcmd, left=0.0, right=pcmd[-1]))
        yc = float(np.interp(t, tcmd, ycmd, left=0.0, right=ycmd[-1]))
        fins = np.array([-yc, pc, yc, -pc], dtype=float)
        deriv = sim.derivatives(state, t, fin_deflections=fins, wind_enu=wind)
        R = quat_to_dcm(quat_normalize(state[6:10]))
        a_h = R.T @ np.array([deriv[0], deriv[1], 0.0])
        rows.append(
            (
                t,
                pc,
                yc,
                float(a_h[1]),
                float(a_h[2]),
                float(np.degrees(np.arccos(np.clip(R[2, 0], -1.0, 1.0)))),
                float(state[0]),
                float(state[1]),
                float(state[3]),
            )
        )
        state = sim.step_rk4(state, t, PHYSICS_DT, fin_deflections=fins, wind_enu=wind)
    return pd.DataFrame(
        rows,
        columns=[
            "t",
            "pitch_cmd",
            "yaw_cmd",
            "sim_right",
            "sim_down",
            "sim_tilt_deg",
            "sim_e_m",
            "sim_n_m",
            "sim_e_vel",
        ],
    )


def open_loop_summary(
    replay: pd.DataFrame,
    reference: pd.DataFrame | None = None,
) -> dict:
    """Attitude/translation metrics against the flight reference (if present)."""
    out = {
        "tilt_max_deg": float(replay["sim_tilt_deg"].max()),
        "duration_s": float(replay["t"].max()),
    }
    if reference is None:
        return out
    m = (reference["t"] >= 0.5) & (reference["t"] <= 3.5)
    if not m.any() or replay["t"].max() < 3.5:
        return out
    sr = np.interp(reference.t[m], replay.t, replay.sim_right)
    sd = np.interp(reference.t[m], replay.t, replay.sim_down)
    out.update(
        {
            "right_rms_flight": float(np.sqrt(np.mean(reference.right_accel[m] ** 2))),
            "right_rms_sim": float(np.sqrt(np.mean(sr**2))),
            "right_corr": float(np.corrcoef(reference.right_accel[m], sr)[0, 1]),
            "down_rms_flight": float(np.sqrt(np.mean(reference.down_accel[m] ** 2))),
            "down_rms_sim": float(np.sqrt(np.mean(sd**2))),
            "down_corr": float(np.corrcoef(reference.down_accel[m], sd)[0, 1]),
            "tilt_rmse_deg": _tilt_rmse(replay, reference),
        }
    )
    i = int(replay["t"].sub(3.5).abs().idxmin())
    j = int(reference["t"].sub(3.5).abs().idxmin())
    out["sim_offset_3p5_m"] = float(np.hypot(replay.sim_e_m.iloc[i], replay.sim_n_m.iloc[i]))
    out["flight_offset_3p5_m"] = float(
        np.hypot(reference.e_m.iloc[j], reference.n_m.iloc[j])
    )
    return out


def _tilt_rmse(replay: pd.DataFrame, reference: pd.DataFrame) -> float:
    tmax = min(float(replay["t"].max()), float(reference["t"].max()))
    t = replay.loc[replay.t <= tmax, "t"].to_numpy(float)
    sim_tilt = replay.loc[replay.t <= tmax, "sim_tilt_deg"].to_numpy(float)
    ref_tilt = np.interp(t, reference.t, reference.tilt_deg)
    win = (t >= 0.5) & (t <= min(4.0, tmax))
    return float(np.sqrt(np.mean((sim_tilt[win] - ref_tilt[win]) ** 2)))


def _closed_loop_tilt(df: pd.DataFrame) -> np.ndarray:
    q = df[["true_q0_ned", "true_q1_ned", "true_q2_ned", "true_q3_ned"]].to_numpy(float)
    R = np.array([quat_to_dcm(quat_normalize(row)) for row in q])
    # NED body-x down component; tilt from vertical is arccos(-down).
    return np.degrees(np.arccos(np.clip(-R[:, 2, 0], -1.0, 1.0)))


def closed_loop_summary(result, reference: pd.DataFrame | None = None) -> dict:
    """Summarize a Dec 6 closed-loop run, including whether flight stabilization latched."""
    df = result.df
    t = df["time"].to_numpy(float)
    active = df["flight_stabilization_active"].fillna(False).astype(bool).to_numpy()
    out: dict = {
        "rows": int(len(df)),
        "flight_stabilization_active_seconds": float(active.sum() * (t[1] - t[0])) if len(t) > 1 else 0.0,
        "first_flight_stabilization_s": float(t[active].min()) if active.any() else None,
        "latched_at_s": None,
        "apogee_m": float(result.apogee_m),
        "max_speed_mps": float(result.max_speed_mps),
    }
    tilt = _closed_loop_tilt(df)
    if active.any():
        first = t[active].min()
        later_off = (~active) & (t > first)
        if later_off.any():
            latch_t = float(t[later_off].min())
            out["latched_at_s"] = latch_t
            out["tilt_at_latch_deg"] = float(np.interp(latch_t, t, tilt))
            out["tilt_max_before_latch_deg"] = float(tilt[t <= latch_t].max())
    off = df["guid_lateral_offset_m"].to_numpy(float)
    finite = np.isfinite(off)
    out["max_lateral_offset_m"] = float(off[finite].max()) if finite.any() else None
    out["last_lateral_offset_m"] = float(off[finite][-1]) if finite.any() else None
    for name in ("pn_pitch_cmd_deg", "pn_yaw_cmd_deg"):
        if name in df:
            v = df[name].to_numpy(float)
            v = v[np.isfinite(v)]
            out[f"max_{name}"] = float(np.max(np.abs(v))) if len(v) else None
    out["tilt_max_deg"] = float(np.max(tilt))
    if reference is not None:
        tmax = min(float(t.max()), float(reference.t.max()))
        tt = t[t <= tmax]
        win = (tt >= 0.5) & (tt <= min(4.0, tmax))
        if win.any():
            ref_tilt = np.interp(tt[win], reference.t, reference.tilt_deg)
            out["tilt_rmse_vs_flight_deg"] = float(
                np.sqrt(np.mean((tilt[t <= tmax][win] - ref_tilt) ** 2))
            )
    return out
