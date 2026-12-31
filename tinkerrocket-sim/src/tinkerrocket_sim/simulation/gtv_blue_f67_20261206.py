"""Runnable 67 mm GTV Blue 2026-12-06 (F67W, CENJARS) flight-match scenario.

What the flight was, as read from its log:

* station-keep flight stabilization (kp_pos 0.8, kd_vel 1.5, 4 deg/(m/s^2)),
  steering from 0.42 s (25 m/s speed gate) to 4.0 s (below 15 m/s);
* a 2.0 m guided rail run, leaving at ~15.5 m/s, 3.5 deg off vertical;
* **wind from the east at roughly 5-9 m/s** - the vehicle drifts west at
  6-10 m/s under the parachute, and in the coast its nose follows
  ``atan(wind / climb speed)`` into that wind (22 deg at 3.5 s, 34 deg at
  4.35 s) while it stays within 2.5 m of the pad.

The scenario therefore pins, besides the controller settings, the things a
calm-air nominal run does not have: the pad attitude, the rail, the as-flown
thrust, a height-varying wind and a flight-fitted airframe calibration
(``calibration.json``, written by ``scripts/fit_gtv_blue_20261206.py``).

Frames.  The simulator body frame is FLU and the flight computer's is FRD; the
fin commands, body rates and specific forces in ``flight_states.csv`` and in
the frames this module returns are all FRD (y right, z down).  In that frame
the flight shows ``+pitch_cmd`` turning the nose toward +z and ``+yaw_cmd``
toward +y, which is what the vehicle profile's positive ``Kt_pitch`` /
``Kt_yaw`` produce through the ``[-yaw, +pitch, +yaw, -pitch]`` fin mapping -
no sign correction is applied.
"""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np
import pandas as pd

from ..physics import atmosphere as atm
from ..physics.aero import body_planform
from ..physics.drag import compute_Cd
from ..physics.sixdof import (
    SixDOF,
    quat_enu_flu_to_ned_frd,
    quat_ned_frd_to_enu_flu,
    quat_normalize,
    quat_to_dcm,
)
from ..rocket.definition import MotorConfig
from ..rocket.vehicle_profile import load_profile, to_rocket_definition
from .closed_loop_sim import SimConfig

SIM_ROOT = Path(__file__).resolve().parents[3]
REPO_ROOT = SIM_ROOT.parent
PROFILE_PATH = REPO_ROOT / "vehicles" / "67mm-guidance-testbed.json"
SCENARIO_DIR = SIM_ROOT / "scenarios" / "gtv_blue_f67_20261206"
COMMANDS_PATH = SCENARIO_DIR / "commands.csv"
REFERENCE_PATH = SCENARIO_DIR / "flight_reference.csv"
STATES_PATH = SCENARIO_DIR / "flight_states.csv"
THRUST_PATH = SCENARIO_DIR / "thrust_asflown.csv"
CALIBRATION_PATH = SCENARIO_DIR / "calibration.json"
CFD_PATH = SCENARIO_DIR / "cfd_full_stack.json"
AIRFRAME_PATH = SCENARIO_DIR / "airframe_asflown.json"

MOTOR = "F67W"
LAUNCH_ANGLE_DEG = 86.5
HEADING_DEG = 0.0
RAIL_LENGTH_M = 2.0            # lateral rates start 2.0 m / 15.5 m/s into the flight
SENSOR_SEED = 20261206
DEFAULT_DURATION_S = 6.0       # flight apogee is at 5.5 s
DEFAULT_WIND_FROM_DEG = 90.0   # east
PAD_TIME_S = 5.0               # EKF settles on the pad before ignition, as in the flight
PHYSICS_DT = 0.001
REPLAY_DT = 0.002
SERVO_TAU_S = 0.03
MAX_FIN_DEG = 15.0             # per-fin mixer clamp flown (pn_max_fin_deg)
NEXT_MAX_FIN_DEG = 20.0        # limit chosen for the next flights; the CFD force still rises from 15 to 20 deg, by 32 % in the time-accurate runs
# Axial accelerometer offset in flight, from the raw GNSS Doppler climb rate
# against the integrated accelerometer over the coast (1.0-5.4 s, receiver
# latency fitted): -0.03 +/- 0.03 m/s^2.  On the pad it reads gravity to 0.01.
ACCEL_X_BIAS_MPS2 = -0.03
# Pitch/yaw laws this scenario can fly -> SimConfig.pn_inner_mode.
LAWS = {"flown": "direct", "rate_tilt": "rate_tilt"}
# The flight's servos were PTK 7308s.  Lag from the data-sheet speed (0.065 s
# per 60 deg at 8.2 V, half of it as a time constant), not a measurement.
PTK7308_TAU_S = 0.0325
# Comparison window: rail exit to the end of steering.
COMPARE_T0, COMPARE_T1 = 0.3, 4.0


# --------------------------------------------------------------------------
# Inputs
# --------------------------------------------------------------------------
def load_commands() -> pd.DataFrame:
    """Logged Dec 6 pre-mixer pitch/yaw commands (flight time, degrees), 1 kHz."""
    return pd.read_csv(COMMANDS_PATH)


def load_reference() -> pd.DataFrame:
    """Legacy 100 Hz reference (tilt, E/N state, GNSS-derived acceleration)."""
    return pd.read_csv(REFERENCE_PATH)


def load_flight_states() -> pd.DataFrame:
    """200 Hz flight state, FRD body frame, launch-relative (see the builder script)."""
    return pd.read_csv(STATES_PATH)


def pad_quat_ned_frd(states: pd.DataFrame | None = None) -> np.ndarray:
    """The flight computer's attitude on the pad (body FRD -> NED, scalar first)."""
    fs = load_flight_states() if states is None else states
    q = fs.loc[(fs.t > -0.2) & (fs.t < -0.02), ["q0", "q1", "q2", "q3"]].to_numpy(float).mean(axis=0)
    return q / np.linalg.norm(q)


# --------------------------------------------------------------------------
# Calibration
# --------------------------------------------------------------------------
@dataclass
class Calibration:
    """Flight-fitted corrections to the vehicle profile, and the flight's wind.

    The defaults are "no correction" plus a rough east wind read straight off
    the log; ``calibration.json`` replaces them with the fitted values.
    """

    # Which airframe the corrections below apply to: "asflown" is the estimate
    # of the vehicle flown (airframe_asflown.json: the Fusion / CFD geometry,
    # 1.1465 m), "profile" the vehicle profile's OpenRocket model (0.835 m).
    airframe: str = "asflown"
    control_scale: float = 1.0   # pitch/yaw control moment and direct force
    # Pitch/yaw control moment alone, on top of control_scale: the arm from
    # the centre of gravity to where the control force acts.
    control_arm_scale: float = 1.0
    cna_scale: float = 1.0       # normal-force slope CNa
    cp_shift_m: float = 0.0      # centre of pressure, + = further aft
    damp_scale: float = 1.0      # pitch/yaw aerodynamic damping
    # Lift of the body tube at angle of attack, CN = K (planform/Aref) sin^2(alpha)
    # at the planform's centroid; about 1.1 by the textbook, 0 leaves it out.
    body_lift_K: float = 0.0
    cd_scale: float = 1.0        # axial drag at zero angle of attack and deflection
    induced_drag_scale: float = 1.0   # the 6-DOF's CNa*sin^2(alpha) axial term
    tab_drag_per_deg2: float = 0.0    # dCA per deg^2 of each tab's deflection
    # Thrust line offset from the CG, mm, in the flight computer's FRD body
    # axes (+y right, +z down): a body-fixed moment while the motor burns.
    thrust_offset_y_mm: float = 0.0
    thrust_offset_z_mm: float = 0.0
    # Wind velocity (the way the air moves), ENU m/s, against height AGL.
    wind_alt_m: list = field(default_factory=lambda: [0.0, 25.0, 60.0, 100.0, 140.0])
    wind_east_mps: list = field(default_factory=lambda: [-4.0, -6.0, -7.5, -9.0, -9.0])
    wind_north_mps: list = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0, 0.0])
    source: str = "defaults (not fitted)"

    def wind_enu(self, alt_m: float) -> np.ndarray:
        return np.array([
            np.interp(alt_m, self.wind_alt_m, self.wind_east_mps),
            np.interp(alt_m, self.wind_alt_m, self.wind_north_mps),
            0.0,
        ])

    def wind_profile(self) -> list:
        """Rows of (altitude_m, speed_mps, from_deg) for ``SimConfig.wind_profile``."""
        rows = []
        for h, e, n in zip(self.wind_alt_m, self.wind_east_mps, self.wind_north_mps):
            rows.append((float(h), float(np.hypot(e, n)),
                         float(np.degrees(np.arctan2(-e, -n)) % 360.0)))
        return rows


def load_calibration(path: Path | None = None) -> Calibration:
    """The fitted calibration if ``calibration.json`` exists, else the defaults."""
    path = CALIBRATION_PATH if path is None else Path(path)
    if not path.is_file():
        return Calibration()
    data = json.loads(path.read_text())
    known = {k: v for k, v in data.items() if k in Calibration.__dataclass_fields__}
    return Calibration(**known)


def load_cfd_summary(path: Path | None = None) -> dict:
    """The whole-vehicle CFD summary written by ``scripts/build_gtv_blue_cfd_summary.py``."""
    return json.loads((CFD_PATH if path is None else Path(path)).read_text())


def load_asflown_airframe(path: Path | None = None) -> dict:
    """The as-flown airframe estimate written by ``scripts/build_gtv_blue_asflown_airframe.py``."""
    return json.loads((AIRFRAME_PATH if path is None else Path(path)).read_text())


def save_calibration(cal: Calibration, path: Path | None = None, **extra) -> None:
    path = CALIBRATION_PATH if path is None else Path(path)
    data = asdict(cal)
    data.update(extra)
    path.write_text(json.dumps(data, indent=2) + "\n")


def _constant_wind(speed: float, from_deg: float) -> Calibration:
    rad = np.radians(from_deg)
    return Calibration(
        wind_alt_m=[0.0, 1000.0],
        wind_east_mps=[-speed * np.sin(rad)] * 2,
        wind_north_mps=[-speed * np.cos(rad)] * 2,
    )


def _resolve_wind(calibration: Calibration, wind, wind_speed, wind_from_deg):
    """Return a callable alt -> wind ENU (or None) and the SimConfig rows."""
    if wind_speed is not None:
        c = _constant_wind(float(wind_speed), float(wind_from_deg))
        return (c.wind_enu if wind_speed else None), (c.wind_profile() if wind_speed else None)
    if wind == "none":
        return None, None
    if wind == "flight":
        return calibration.wind_enu, calibration.wind_profile()
    raise ValueError("wind must be 'flight' or 'none'")


# --------------------------------------------------------------------------
# Vehicle
# --------------------------------------------------------------------------
def apply_asflown_airframe(rd, airframe: dict | None = None, cfd: dict | None = None):
    """Give ``rd`` the shape and mass of the vehicle flown, in place of the profile's.

    The vehicle profile is the 0.835 m OpenRocket model.  The vehicle flown was
    the Fusion "Full Stack" assembly, 1.1465 m, which is also what the CFD
    meshed.  This sets its length, nose, boat-tail and fin station, the
    estimated mass, centre of gravity and inertias, recomputes the Barrowman
    normal force, centre of pressure and damping for that shape, and takes the
    control moment as the CFD's whole-vehicle tab force acting where the CFD
    puts it, about the estimated centre of gravity.
    """
    af = load_asflown_airframe() if airframe is None else airframe
    cfd = load_cfd_summary() if cfd is None else cfd
    geo, fin = af["geometry"], af["geometry"]["fin"]
    launch, burnout = af["mass"]["launch"], af["mass"]["burnout"]

    rd.body_length = float(geo["body_length_m"])
    rd.nose_length = float(geo["nose_length_m"])
    rd.nose_shape = geo["nose_shape"]
    tail = geo["boat_tail"]
    rd._transitions = [{
        "length": float(tail["length_m"]),
        "fore_diameter": float(rd.body_diameter),
        "aft_diameter": float(tail["aft_diameter_m"]),
        "position_from_nose": float(tail["position_from_nose_m"]),
    }]
    rd.fin_root_chord = float(fin["root_chord_m"])
    rd.fin_tip_chord = float(fin["tip_chord_m"])
    rd.fin_span = float(fin["semi_span_m"])
    rd.fin_sweep = float(fin["sweep_m"])
    rd.fin_position_from_nose = float(fin["root_le_from_nose_m"])

    rd.dry_mass = float(burnout["total_mass_kg"])
    rd.cg_from_nose = float(burnout["cg_from_nose_m"])
    rd.I_roll_launch = float(launch["I_roll_kg_m2"])
    rd.I_roll_burnout = float(burnout["I_roll_kg_m2"])
    rd.I_transverse_launch = float(launch["I_transverse_kg_m2"])
    rd.I_transverse_burnout = float(burnout["I_transverse_kg_m2"])
    rd._compute_aero()

    arm = control_arm_asflown(af, cfd)
    rd.cruciform_fins.Kt_pitch = rd.cruciform_fins.Kf_pitch * arm
    rd.cruciform_fins.Kt_yaw = rd.cruciform_fins.Kf_yaw * arm
    return rd


def control_arm_asflown(airframe: dict | None = None, cfd: dict | None = None) -> float:
    """Centre of gravity to the CFD's whole-vehicle control force, metres."""
    af = load_asflown_airframe() if airframe is None else airframe
    cfd = load_cfd_summary() if cfd is None else cfd
    station = float(cfd["whole_vehicle_per_tab"]["cp_from_nose_m"])
    cg = 0.5 * (af["mass"]["launch"]["cg_from_nose_m"] + af["mass"]["burnout"]["cg_from_nose_m"])
    return station - cg


def build_rocket(plant_control_scale: float = 1.0, *, calibration: Calibration | None = None,
                 thrust: str = "asflown"):
    """Build the 67 mm vehicle for this flight.

    ``calibration`` (default: ``load_calibration()``) names the airframe
    (``"asflown"``: the estimate of the vehicle flown; ``"profile"``: the
    vehicle profile's OpenRocket model) and applies the flight-fitted aero
    corrections to it.  ``plant_control_scale`` is an extra what-if factor on
    the pitch/yaw control moment and direct force, on top of the calibration.
    ``thrust`` is ``"asflown"`` (reconstructed from the axial accelerometer) or
    ``"catalog"`` (the F67W curve in the profile).
    """
    if not PROFILE_PATH.is_file():
        raise FileNotFoundError(f"vehicle profile not found: {PROFILE_PATH}")
    cal = load_calibration() if calibration is None else calibration
    rd = to_rocket_definition(load_profile(PROFILE_PATH), MOTOR, use_control_aero=True)
    if cal.airframe == "asflown":
        apply_asflown_airframe(rd)
    elif cal.airframe != "profile":
        raise ValueError("calibration.airframe must be 'asflown' or 'profile'")

    scale = float(plant_control_scale)
    if not np.isfinite(scale) or scale < 0.0:
        raise ValueError("plant_control_scale must be finite and non-negative")
    for name in ("Kt_pitch", "Kt_yaw", "Kf_pitch", "Kf_yaw"):
        arm = cal.control_arm_scale if name.startswith("Kt") else 1.0
        setattr(rd.cruciform_fins, name,
                getattr(rd.cruciform_fins, name) * scale * cal.control_scale * arm)
    rd.CNa_total *= cal.cna_scale
    rd.cp_from_nose += cal.cp_shift_m
    rd.C_pitch_damp *= cal.damp_scale
    rd.body_lift_K = cal.body_lift_K
    rd.body_planform = body_planform(rd)
    rd.Cd_scale = cal.cd_scale
    rd.induced_drag_scale = cal.induced_drag_scale
    rd.tab_drag_per_deg2 = cal.tab_drag_per_deg2
    # FRD (flight computer) -> the simulator's FLU body axes.
    rd.thrust_offset_m = (-cal.thrust_offset_y_mm * 1e-3, -cal.thrust_offset_z_mm * 1e-3)

    if thrust == "asflown":
        # T = m * fx + drag, with THIS vehicle's drag, so the simulated axial
        # acceleration in the boost is the flown one for any cd_scale.
        th = pd.read_csv(THRUST_PATH)
        tt = th.t.to_numpy(float)
        forces = np.zeros(len(tt))
        for i in range(len(tt) - 1):         # last row is the burnout zero
            v, h = float(th.speed_mps[i]), float(th.alt_m[i])
            drag = 0.0
            if v > 0.1:
                drag = (0.5 * atm.air_density(h) * v * v * rd.reference_area
                        * compute_Cd(rd, v, h) * cal.cd_scale)
            forces[i] = max(0.0, rd.mass_at(float(tt[i])) * (float(th.fx_mps2[i]) - ACCEL_X_BIAS_MPS2) + drag)
        rd.motor = MotorConfig(
            thrust_times=tt,
            thrust_forces=forces,
            total_mass=rd.motor.total_mass,
            propellant_mass=rd.motor.propellant_mass,
            designation=f"{MOTOR} (as flown 2026-12-06)",
        )
    elif thrust != "catalog":
        raise ValueError("thrust must be 'asflown' or 'catalog'")
    return rd


def make_config(
    *,
    duration: float = DEFAULT_DURATION_S,
    wind: str = "flight",
    wind_speed: float | None = None,
    wind_from_deg: float = DEFAULT_WIND_FROM_DEG,
    sensor_seed: int = SENSOR_SEED,
    flight_stabilization_tilt_limit_deg: float = 45.0,
    calibration: Calibration | None = None,
    control_enabled: bool = True,
    pad_time: float = PAD_TIME_S,
    law: str = "flown",
    servo_tau_s: float = 0.0,
    servo_delay_s: float = 0.0,
    max_fin_deg: float | None = None,
) -> SimConfig:
    """The Dec 6 configuration: flown controller settings, pad attitude, rail, wind.

    ``wind`` is ``"flight"`` (the fitted height profile) or ``"none"``; giving
    ``wind_speed`` instead selects a constant wind from ``wind_from_deg``.
    The flight's tilt limits were not logged (it steered through 27 deg, so
    they were above the 15/20 deg defaults); 45 deg is used for both phases.
    ``pad_time`` lets the simulated EKF converge on the pad first: without it
    the navigation solution starts from one noisy GNSS sample and the
    station-keep law steers against a velocity error that is not there.

    ``law`` is ``"flown"`` or ``"rate_tilt"`` (the flown law plus body-rate
    damping and a tilt hold while the motor burns, ``control/rate_tilt.py``).
    ``servo_tau_s`` / ``servo_delay_s`` give the guided fins a first-order lag
    and a command delay.  They are 0 for the flight match, which was made
    without them; use ``PTK7308_TAU_S`` to compare laws.
    ``max_fin_deg`` is the per-fin limit; by default the flight's 15 deg for
    ``"flown"`` and the next flights' 20 deg for ``"rate_tilt"``.
    """
    if law not in LAWS:
        raise ValueError(f"law must be one of {sorted(LAWS)}")
    if max_fin_deg is None:
        max_fin_deg = MAX_FIN_DEG if law == "flown" else NEXT_MAX_FIN_DEG
    cal = load_calibration() if calibration is None else calibration
    _, wind_rows = _resolve_wind(cal, wind, wind_speed, wind_from_deg)
    return SimConfig(
        flight_stabilization_enabled=control_enabled,
        flight_stabilization_use_launch_origin=True,
        flight_stabilization_mode="station_keep",
        pn_kp_pos=0.8,
        pn_kd_vel=1.5,
        pn_max_accel_mps2=20.0,
        pn_max_fin_deg=float(max_fin_deg),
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
        pn_inner_mode=LAWS[law],
        guided_servo_tau_s=servo_tau_s,
        guided_servo_cmd_delay_s=servo_delay_s,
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
        control_enabled=control_enabled,
        launch_angle_deg=LAUNCH_ANGLE_DEG,
        heading_deg=HEADING_DEG,
        initial_quat_ned_frd=tuple(pad_quat_ned_frd()),
        rail_length_m=RAIL_LENGTH_M,
        duration=duration,
        pad_time=pad_time,
        sensor_seed=sensor_seed,
        wind_profile=wind_rows,
    )


# --------------------------------------------------------------------------
# Open-loop replay of the logged commands
# --------------------------------------------------------------------------
def _tilt_components(nose_e, nose_n, nose_u):
    return (np.degrees(np.arctan2(nose_e, nose_u)),
            np.degrees(np.arctan2(nose_n, nose_u)),
            np.degrees(np.arccos(np.clip(nose_u, -1.0, 1.0))))


def replay_open_loop(
    *,
    plant_control_scale: float = 1.0,
    duration: float = 4.0,
    wind: str = "flight",
    wind_speed: float | None = None,
    wind_from_deg: float = DEFAULT_WIND_FROM_DEG,
    calibration: Calibration | None = None,
    thrust: str = "asflown",
    states: pd.DataFrame | None = None,
    prescribe_roll: bool = True,
    dt: float = REPLAY_DT,
    servo_tau_s: float = SERVO_TAU_S,
    rocket=None,
) -> pd.DataFrame:
    """Fly the logged pitch/yaw fin commands through the 6-DOF plant.

    The run starts from the flight's pad attitude on the rail.  The commands
    are body-frame, so by default the simulated roll rate is forced to the
    flight's gyro roll rate: without that the simulated airframe rolls
    differently from the real one and the same command pushes somewhere else.
    Outputs are in the flight computer's FRD frame, with the same column names
    as ``flight_states.csv``.
    """
    fs = load_flight_states() if states is None else states
    cal = load_calibration() if calibration is None else calibration
    rd = rocket if rocket is not None else build_rocket(
        plant_control_scale, calibration=cal, thrust=thrust)
    wind_fn, _ = _resolve_wind(cal, wind, wind_speed, wind_from_deg)

    sim = SixDOF(rd)
    state = sim.initial_state(LAUNCH_ANGLE_DEG, HEADING_DEG).to_array()
    state[6:10] = quat_ned_frd_to_enu_flu(pad_quat_ned_frd(fs))
    sim.set_launch_rail(RAIL_LENGTH_M, axis_enu=quat_to_dcm(state[6:10])[:, 0])

    tf = fs.t.to_numpy(float)
    pcmd = fs.pitch_cmd.to_numpy(float)
    ycmd = fs.yaw_cmd.to_numpy(float)
    rcmd = fs.roll_cmd.to_numpy(float) if "roll_cmd" in fs else np.zeros(len(tf))
    p_rad = np.radians(fs.p_dps.to_numpy(float))
    n = int(round(duration / dt))
    fins = np.zeros(4)
    lag = 1.0 if servo_tau_s <= dt else dt / servo_tau_s
    g_up = np.array([0.0, 0.0, SixDOF.G])
    rows = np.empty((n, 19))
    for i in range(n):
        t = i * dt
        pc = float(np.interp(t, tf, pcmd))
        yc = float(np.interp(t, tf, ycmd))
        rc = float(np.interp(t, tf, rcmd))
        # The flight mixer: [top, right, bottom, left], clamped per fin.
        target = np.clip(np.array([-yc + rc, pc + rc, yc + rc, -pc + rc]),
                         -MAX_FIN_DEG, MAX_FIN_DEG)
        fins += lag * (target - fins)
        on_rail = sim.on_rail(state)
        if prescribe_roll and not on_rail:
            state[10] = float(np.interp(t, tf, p_rad))
        w = wind_fn(max(state[2], 0.0)) if wind_fn is not None else None
        deriv = sim.derivatives(state, t, fin_deflections=fins, wind_enu=w)
        R = quat_to_dcm(quat_normalize(state[6:10]))
        sf = R.T @ (deriv[3:6] + g_up)            # body specific force, FLU
        te, tn, tilt = _tilt_components(R[0, 0], R[1, 0], R[2, 0])
        rows[i] = (
            t, tilt, te, tn,
            np.degrees(state[10]), -np.degrees(state[11]), -np.degrees(state[12]),
            sf[0], -sf[1], -sf[2],
            state[0], state[1], state[2], state[3], state[4], state[5],
            pc, yc, float(on_rail),
        )
        state = sim.step_rk4(state, t, dt, fin_deflections=fins, wind_enu=w)
    return pd.DataFrame(rows, columns=[
        "t", "tilt_deg", "tilt_e_deg", "tilt_n_deg", "p_dps", "q_dps", "r_dps",
        "fx", "fy", "fz", "e_m", "n_m", "u_m", "e_vel", "n_vel", "u_vel",
        "pitch_cmd", "yaw_cmd", "on_rail",
    ])


# --------------------------------------------------------------------------
# Comparison against the flight
# --------------------------------------------------------------------------
COMPARE_COLUMNS = ("tilt_e_deg", "tilt_n_deg", "e_m", "n_m", "u_m",
                   "e_vel", "n_vel", "u_vel", "pitch_cmd", "yaw_cmd")
# The flight's vertical reference is the accelerometer-integrated channel, not
# the EKF's (see scripts/build_gtv_blue_20261206_inputs.py).
FLIGHT_COLUMN = {"u_m": "u_m_ins", "u_vel": "u_vel_ins"}


def compare_to_flight(sim: pd.DataFrame, states: pd.DataFrame | None = None,
                      t0: float = COMPARE_T0, t1: float = COMPARE_T1) -> dict:
    """RMS and worst differences, sim minus flight, over ``t0..t1`` s after launch."""
    fs = load_flight_states() if states is None else states
    t1 = min(t1, float(sim.t.max()), float(fs.t.max()))
    tt = np.arange(t0, t1 + 1e-9, 0.01)
    out: dict = {"window_s": [float(t0), float(t1)]}
    for col in COMPARE_COLUMNS:
        fcol = FLIGHT_COLUMN.get(col, col)
        if col not in sim or fcol not in fs:
            continue
        m = np.isfinite(sim[col].to_numpy(float))
        if m.sum() < 2:
            continue
        d = (np.interp(tt, sim.t.to_numpy(float)[m], sim[col].to_numpy(float)[m])
             - np.interp(tt, fs.t, fs[fcol]))
        out[f"{col}_rms"] = float(np.sqrt(np.mean(d * d)))
        out[f"{col}_max"] = float(np.max(np.abs(d)))
    return out


def open_loop_summary(replay: pd.DataFrame, states: pd.DataFrame | None = None) -> dict:
    out = {
        "duration_s": float(replay.t.max()),
        "tilt_max_deg": float(replay.tilt_deg.max()),
        "rail_exit_s": float(replay.t[replay.on_rail < 0.5].min()) if (replay.on_rail < 0.5).any() else None,
    }
    out["vs_flight"] = compare_to_flight(replay, states)
    return out


def closed_loop_frame(result) -> pd.DataFrame:
    """A closed-loop result in the layout of ``flight_states.csv`` (truth states)."""
    df = result.df
    q0, q1, q2, q3 = (df[f"true_q{i}_ned"].to_numpy(float) for i in range(4))
    te, tn, tilt = _tilt_components(2.0 * (q1 * q2 + q0 * q3),
                                    1.0 - 2.0 * (q2 * q2 + q3 * q3),
                                    -2.0 * (q1 * q3 - q0 * q2))
    out = pd.DataFrame({
        "t": df["time"].to_numpy(float),
        "tilt_deg": tilt, "tilt_e_deg": te, "tilt_n_deg": tn,
        "p_dps": df["roll_rate_dps"], "q_dps": -df["pitch_rate_dps"], "r_dps": -df["yaw_rate_dps"],
        "e_m": df["x"], "n_m": df["y"], "u_m": df["z"],
        "e_vel": df["vx"], "n_vel": df["vy"], "u_vel": df["vz"],
        "speed": df["speed"], "alpha_deg": df["alpha_deg"],
        "wind_e": df["wind_e"], "wind_n": df["wind_n"],
        "guid_active": df["flight_stabilization_active"].fillna(False).astype(bool).astype(int),
    })
    for name, col in (("pitch_cmd", "pn_pitch_cmd_deg"), ("yaw_cmd", "pn_yaw_cmd_deg"),
                      ("accel_cmd_e", "guid_accel_e"), ("accel_cmd_n", "guid_accel_n")):
        out[name] = df[col].to_numpy(float) if col in df else np.nan
        out.loc[out.guid_active == 0, name] = 0.0
    return out


def closed_loop_summary(result, states: pd.DataFrame | None = None) -> dict:
    """Summarize a Dec 6 closed-loop run and its differences from the flight."""
    fr = closed_loop_frame(result)
    t = fr.t.to_numpy(float)
    active = fr.guid_active.to_numpy(bool)
    out: dict = {
        "rows": int(len(fr)),
        "apogee_m": float(result.apogee_m),
        "apogee_time_s": float(t[int(np.argmax(fr.u_m.to_numpy(float)))]),
        "max_speed_mps": float(result.max_speed_mps),
        "first_flight_stabilization_s": float(t[active].min()) if active.any() else None,
        "last_flight_stabilization_s": float(t[active].max()) if active.any() else None,
        # Median step: the first log interval is not exactly the log period.
        "flight_stabilization_active_seconds": (
            float(active.sum() * np.median(np.diff(t))) if len(t) > 1 else 0.0),
    }
    win = (t >= COMPARE_T0) & (t <= COMPARE_T1)
    if win.any():
        off = np.hypot(fr.e_m.to_numpy(float), fr.n_m.to_numpy(float))
        out["max_lateral_offset_m"] = float(off[win].max())
        out["tilt_max_deg"] = float(fr.tilt_deg.to_numpy(float)[win].max())
        out["max_pitch_cmd_deg"] = float(np.nanmax(np.abs(fr.pitch_cmd.to_numpy(float)[win])))
        out["max_yaw_cmd_deg"] = float(np.nanmax(np.abs(fr.yaw_cmd.to_numpy(float)[win])))
    out["vs_flight"] = compare_to_flight(fr, states)
    return out


def flight_summary(states: pd.DataFrame | None = None) -> dict:
    """The flight's own numbers for the quantities the summaries report."""
    fs = load_flight_states() if states is None else states
    win = (fs.t >= COMPARE_T0) & (fs.t <= COMPARE_T1)
    active = fs.guid_active.to_numpy(bool)
    return {
        "apogee_m": float(fs.u_m_ins.max()),
        "apogee_time_s": float(fs.t[int(fs.u_m_ins.idxmax())]),
        "max_speed_mps": float(np.sqrt(fs.e_vel**2 + fs.n_vel**2 + fs.u_vel_ins**2).max()),
        "first_flight_stabilization_s": float(fs.t[active].min()),
        "last_flight_stabilization_s": float(fs.t[active].max()),
        "max_lateral_offset_m": float(np.hypot(fs.e_m, fs.n_m)[win].max()),
        "tilt_max_deg": float(fs.tilt_deg[win].max()),
        "max_pitch_cmd_deg": float(fs.pitch_cmd[win].abs().max()),
        "max_yaw_cmd_deg": float(fs.yaw_cmd[win].abs().max()),
    }
