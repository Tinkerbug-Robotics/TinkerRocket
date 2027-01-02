"""3 in Blue Tube Guidance Testbed: first simulator model, built from CFD at 80 m/s and estimates.

Every number is in ``scenarios/testbed_3in/vehicle_estimate.json`` with its low
and high value, where it comes from, and which CFD case or test replaces it.
Change the file, not this module, when a result arrives.

``build_rocket`` gives the 6-DOF's rocket for the H242 or the J350, with
what-if factors on each quantity.  ``linear_plant`` / ``feedback`` /
``closed_loop`` / ``swing`` are the one-plane model used for stability margins.
Nothing here is validated by a flight; the controller settings and the pad
attitude are those of ``gtv_blue_f67_20261206``.
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..control.rate_tilt import RateTiltGains
from ..physics.aero import CNa_nose, body_planform, cp_nose
from ..physics.drag import compute_Cd
from ..rocket.definition import CruciformFinConfig, FinTabConfig, MotorConfig, RocketDefinition
from . import gtv_blue_f67_20261206 as gtv

SCENARIO_DIR = Path(__file__).resolve().parents[3] / "scenarios" / "testbed_3in"
VEHICLE_PATH = SCENARIO_DIR / "vehicle_estimate.json"
MOTORS = ("H242", "J350")
# The plan's gains, one set for both motors: what control/airframe_gains.py works out from this file's numbers
# (scripts/airframe_gains.py; a test compares them).  Command gain in deg per m/s2 and tilt hold in deg per rad, both
# falling with speed squared above map_v_ref (m/s); rate damping in deg per rad/s at 35 m/s.
PROPOSED = dict(accel_map=2.5, schedule_map=True, map_v_ref=79.0, rate_gain=34.0, tilt_gain=34.0)
# Top speeds of the 6-DOF, m/s.
TOP_SPEED_MPS = {"H242": 80.0, "J350": 208.0}
# The tab angle whose hinge torque goes on the app's Airframe page: the Max Fin of the faster motor.
PAGE_HINGE_DEG = 15.0


def load_vehicle(path: Path | None = None) -> dict:
    return json.loads((VEHICLE_PATH if path is None else Path(path)).read_text())


@dataclass
class TestbedRocket(RocketDefinition):
    """RocketDefinition with the balance point given at launch and at burnout."""

    __test__ = False      # not a pytest class
    cg_launch: float = 0.0

    def cg_at(self, t: float) -> float:
        burn = self.motor.burn_time
        burnt = min(1.0, max(0.0, t / burn)) if burn > 0 else 1.0
        return self.cg_launch + burnt * (self.cg_from_nose - self.cg_launch)


def build_rocket(motor: str = "H242", *, vehicle: dict | None = None, tab: float = 1.0, cna: float = 1.0,
                 cp_shift_m: float = 0.0, cg_shift_m: float = 0.0, damping: float | None = None,
                 inertia: float = 1.0, mass: float = 1.0, body_lift_K: float | None = None, drag: float = 1.0,
                 thrust_offset_mm: tuple = (0.0, 0.0), roll_misalign_deg: float = 0.0,
                 tab_20deg_N: float | None = None, tab_speed_loss: float | None = None) -> TestbedRocket:
    """The rocket on ``motor``.

    ``tab``, ``cna``, ``inertia``, ``mass`` and ``drag`` are factors, the shifts
    are in metres (+ = aft), ``damping`` and ``body_lift_K`` replace the file's
    values, ``thrust_offset_mm`` is in the simulator's left / up body axes.
    ``tab_20deg_N`` replaces the force of one tab at 20 deg and 80 m/s.
    ``tab_speed_loss`` is how much of the force lost at 200 m/s in the CFD is
    lost: 0 = the force grows with speed squared, 1 = as computed.
    """
    v = load_vehicle() if vehicle is None else vehicle

    def val(block: str, key: str) -> float:
        return float(v[block][key]["value"])

    g, fin, tail, mo = v["geometry"], v["geometry"]["fin"], v["geometry"]["tail"], v["motors"][motor]
    th = np.array(mo["thrust"], dtype=float)
    cg0, cg1 = mo["cg_launch_m"] + cg_shift_m, mo["cg_burnout_m"] + cg_shift_m
    cg = 0.5 * (cg0 + cg1)
    v_ref = float(v["tab"]["V_ref_mps"])
    # For the differential command d1 - d3 the moment is Kt * 2 delta: Kf is one tab's force per degree,
    # for small angles.  tab_force_curve bends it, and more so at high speed.
    kf = val("tab", "force_N_per_deg") * tab
    kt = kf * (val("tab", "station_from_nose_m") - cg)
    kr = kf * val("tab", "roll_radius_m")
    i_roll = val("roll", "I_roll_kg_m2")
    rd = TestbedRocket(
        name=f"{v['name']} ({motor})",
        body_diameter=g["body_diameter_m"], body_length=g["length_m"],
        nose_length=g["nose_length_m"], nose_shape="ogive",
        fin_count=fin["count"], fin_root_chord=fin["root_chord_m"], fin_tip_chord=fin["tip_chord_m"],
        fin_span=fin["semi_span_m"], fin_sweep=fin["sweep_m"], fin_thickness=fin["thickness_m"],
        fin_position_from_nose=fin["root_le_from_nose_m"],
        dry_mass=mo["mass_burnout_kg"] * mass, cg_from_nose=cg1, cg_launch=cg0,
        I_transverse_launch=mo["I_launch"] * inertia, I_transverse_burnout=mo["I_burnout"] * inertia,
        I_roll_launch=i_roll, I_roll_burnout=i_roll,
        roll_damping_K=val("roll", "damping_K"), roll_misalign_deg=roll_misalign_deg,
        _transitions=[dict(length=tail["length_m"], fore_diameter=g["body_diameter_m"],
                           aft_diameter=tail["aft_diameter_m"], position_from_nose=tail["position_from_nose_m"])],
        motor=MotorConfig(thrust_times=th[:, 0], thrust_forces=th[:, 1], total_mass=mo["total_kg"],
                          propellant_mass=mo["propellant_kg"], designation=mo["designation"]),
        fin_tabs=FinTabConfig(Kt_ref=kr, V_ref=v_ref, n_tabs=4),
        cruciform_fins=CruciformFinConfig(Kt_roll=4.0 * kr, Kt_pitch=kt, Kt_yaw=kt, Kf_pitch=kf, Kf_yaw=kf,
                                          V_ref=v_ref),
    )
    rd.barrowman = (rd.CNa_total, rd.cp_from_nose)      # for comparison only
    rd.CNa_total = val("aero", "CNa_per_rad") * cna
    rd.cp_from_nose = val("aero", "cp_from_nose_m") + cp_shift_m
    # Damping: the nose's normal force at the nose, the rest where it puts the
    # total at the centre of pressure.
    nose, x_nose = CNa_nose(), cp_nose("ogive", g["nose_length_m"])
    fins = rd.CNa_total - nose
    x_fins = (rd.CNa_total * rd.cp_from_nose - nose * x_nose) / fins
    rd.C_pitch_damp = (nose * (x_nose - cg) ** 2 + fins * (x_fins - cg) ** 2) * (
        val("aero", "damping_scale") if damping is None else damping)
    rd.body_lift_K = val("aero", "body_lift_K") if body_lift_K is None else body_lift_K
    rd.body_planform = body_planform(rd)
    rd.Cd_scale = val("aero", "CA_80mps") * drag / compute_Cd(rd, 80.0, 0.0)
    rd.induced_drag_scale = 0.0
    rd.tab_drag_per_deg2 = val("aero", "tab_drag_per_deg2")
    rd.tab_force_curve = tab_force_curve(v, tab_20deg_N, tab_speed_loss)
    rd.thrust_offset_m = (thrust_offset_mm[0] * 1e-3, thrust_offset_mm[1] * 1e-3)
    return rd


def tab_force_curve(vehicle: dict, tab_20deg_N: float | None = None, speed_loss: float | None = None):
    """(tab angles, equivalent angles per speed, speeds) for the 6-DOF: the CFD at 80 and 200 m/s, and between them."""
    t = vehicle["tab"]
    slow, fast = (np.array(t[c]["force_N"], dtype=float) for c in ("curve_80mps", "curve_200mps"))
    fast = fast * (t["V_ref_mps"] / t["curve_200mps"]["speed_mps"]) ** 2
    if tab_20deg_N is not None:
        slow[-1], fast[-1] = tab_20deg_N, fast[-1] * tab_20deg_N / slow[-1]
    factor = float(t["speed_loss_factor"]["value"] if speed_loss is None else speed_loss)
    share = factor * np.array(t["speed_loss"]["share"], dtype=float)[:, None]
    rows = (slow + share * (fast - slow)) / float(t["force_N_per_deg"]["value"])
    return np.array(t["curve_80mps"]["tab_deg"], dtype=float), rows, np.array(t["speed_loss"]["speed_mps"], dtype=float)


def airframe_numbers(vehicle: dict | None = None, motors=MOTORS) -> dict:
    """What the app's airframe page asks for, from this file: the input of ``control/airframe_gains.py``."""
    v = load_vehicle() if vehicle is None else vehicle
    g, tab, aero, lag = v["geometry"], v["tab"], v["aero"], v["servo"]
    speed, tilt = float(tab["V_ref_mps"]), 5.0
    area, x_lift = body_planform(build_rocket(motors[0], vehicle=v))
    q, a = 0.5 * 1.225 * speed ** 2, np.radians(tilt)
    normal = aero["CNa_per_rad"]["value"] * q * np.pi / 4 * g["body_diameter_m"] ** 2 * a
    lift = aero["body_lift_K"]["value"] * area * np.sin(a) ** 2 * q
    rows = []
    for name in motors:
        m = v["motors"][name]
        th = np.array(m["thrust"], dtype=float)
        impulse = float(np.sum(0.5 * (th[1:, 1] + th[:-1, 1]) * np.diff(th[:, 0])))
        rows.append(dict(name=name, massLaunchG=round(m["mass_launch_kg"] * 1e3, 1), massBurnoutG=round(m["mass_burnout_kg"] * 1e3, 1),
                         balanceLaunchMm=round(m["cg_launch_m"] * 1e3, 1), balanceBurnoutMm=round(m["cg_burnout_m"] * 1e3, 1),
                         inertiaLaunch=m["I_launch"], inertiaBurnout=m["I_burnout"],
                         thrustN=float(round(impulse / (th[-1, 0] - th[0, 0]))), topSpeed=TOP_SPEED_MPS[name]))
    curve = tab["curve_80mps"]
    return dict(cfdSpeed=speed, bodyDiameterMm=round(g["body_diameter_m"] * 1e3, 1), noseLengthMm=round(g["nose_length_m"] * 1e3, 1),
                tabAngleDeg=float(curve["tab_deg"][1]), tabForceN=float(curve["force_N"][1]),
                tabStationMm=round(tab["station_from_nose_m"]["value"] * 1e3, 1),
                tiltAngleDeg=tilt, tiltForceN=round(float(normal + lift), 1),
                tiltStationMm=round(float((normal * aero["cp_from_nose_m"]["value"] + lift * x_lift) / (normal + lift)) * 1e3, 1),
                servoLagMs=round((lag["tau_s"]["value"] + lag["delay_s"]["value"]) * 1e3, 1),
                hingeAngleDeg=PAGE_HINGE_DEG, hingeTorqueKgcm=float(np.interp(PAGE_HINGE_DEG, curve["tab_deg"], curve["hinge_torque_kgcm"])),
                servoStallKgcm=float(lag["stall_kgcm"]["value"]), motors=rows)


def hinge_torque_kgcm(tab_deg, speed, rho: float = 1.21, vehicle: dict | None = None):
    """Torque the air puts on one tab's hinge: the CFD's curve at 80 m/s, grown with speed squared.

    The CFD at 200 m/s (``curve_200mps``) is 10 % above this at 5 deg and within 2 % at 20 deg, lower between them.
    """
    v = load_vehicle() if vehicle is None else vehicle
    c = v["tab"]["curve_80mps"]
    q = rho / 1.225 * (np.asarray(speed, dtype=float) / v["tab"]["V_ref_mps"]) ** 2
    return np.interp(np.abs(tab_deg), c["tab_deg"], c["hinge_torque_kgcm"]) * q


def make_config(*, vehicle: dict | None = None, wind_mult: float = 1.0, servo_tau_s: float | None = None,
                servo_delay_s: float | None = None, servo_rate_dps: float | None = None,
                play_deg: float | None = None, seed: int = 1, duration: float = 10.0, law: str = "rate_tilt",
                accel_map: float | None = None, schedule_map: bool = False, map_v_ref: float = 35.0,
                rate_gain: float | None = None, tilt_gain: float | None = None,
                max_fin_deg: float | None = None, **kw):
    """The Dec 6 controller settings and pad attitude, with this rocket's servos.

    The wind is ``wind_mult`` times the Dec 6 wind (7 to 8.5 m/s above 10 m).
    ``accel_map`` replaces the flown acceleration-to-tab gain of 4 deg per m/s2, and
    ``schedule_map`` lets it and the tilt hold fall with speed squared above ``map_v_ref``.
    """
    v = load_vehicle() if vehicle is None else vehicle

    def servo(key: str, given):
        return float(v["servo"][key]["value"]) if given is None else float(given)

    cfg = gtv.make_config(duration=duration, law=law, sensor_seed=seed, **kw)
    cfg.pn_max_fin_deg = float(v["tab"]["max_deg"] if max_fin_deg is None else max_fin_deg)
    cfg.wind_profile = [(h, w * wind_mult, d) for h, w, d in cfg.wind_profile] if wind_mult else None
    cfg.guided_servo_tau_s = cfg.servo_tau_s = servo("tau_s", servo_tau_s)
    cfg.guided_servo_cmd_delay_s = cfg.servo_cmd_delay_s = servo("delay_s", servo_delay_s)
    cfg.servo_rate_limit = servo("rate_dps", servo_rate_dps)
    cfg.servo_backlash_deg = servo("play_deg", play_deg)
    cfg.pn_accel_to_fin_qbar = bool(schedule_map)
    cfg.pn_accel_to_fin_max_scale = 1.0        # only ever reduce the flown gain
    cfg.pn_accel_to_fin_v_ref = float(map_v_ref)
    cfg.pn_boost_tilt_fall_speed = float(map_v_ref) if schedule_map else 0.0    # one setting in the flight computer
    if accel_map is not None:
        cfg.pn_accel_to_fin_deg = float(accel_map)
    if rate_gain is not None:
        cfg.pn_rate_damp_deg_per_rps = float(rate_gain)
    if tilt_gain is not None:
        cfg.pn_boost_tilt_deg_per_rad = float(tilt_gain)
    cfg.physics_dt = 4e-4
    return cfg


# --------------------------------------------------------------------------
# One plane, frozen speed.  States: offset, sideways speed, tilt, tilt rate,
# then the servo and its delay.
# --------------------------------------------------------------------------
def linear_plant(rd, speed: float, t: float, rho: float = 1.21):
    """A and B of [offset, velocity, tilt, tilt rate] for one tab pair's angle in degrees."""
    m, inertia, thrust = rd.mass_at(t), rd.I_transverse_at(t), rd.motor.thrust_at(t)
    qs = 0.5 * rho * speed ** 2 * rd.reference_area
    normal, arm = rd.CNa_total * qs, rd.cp_from_nose - rd.cg_at(t)
    f = rd.cruciform_fins
    push, turn = (2.0 * k * (speed / f.V_ref) ** 2 for k in (f.Kf_pitch, f.Kt_pitch))
    A = np.array([[0, 1, 0, 0],
                  [0, -normal / speed / m, (normal + thrust) / m, 0],
                  [0, 0, 0, 1],
                  [0, normal * arm / speed / inertia, -normal * arm / inertia,
                   -rd.C_pitch_damp * qs / speed / inertia]])
    return A, np.array([0.0, -push / m, 0.0, turn / inertia])


def feedback(speed: float, burning: bool, *, rate_gain: float = 10.0, tilt_gain: float = 60.0,
             accel_map: float = 4.0, schedule_map: bool = False, map_v_ref: float = 35.0,
             kp: float = 0.8, kd: float = 1.5) -> np.ndarray:
    """Tab degrees per unit of each state: the flown command, rate damping, and the tilt hold in the boost.

    ``schedule_map``: the command's gain and the tilt hold fall with speed squared above ``map_v_ref``.
    """
    g = RateTiltGains()
    scale = (g.v_ref_mps / max(speed, g.v_min_mps)) ** 2
    fall = min(1.0, (map_v_ref / speed) ** 2) if schedule_map else 1.0
    k_map, k_tilt = accel_map * fall, tilt_gain * fall if burning else 0.0
    return np.array([k_map * kp, k_map * kd, k_tilt, rate_gain * min(g.max_scale, scale)])


def closed_loop(A, B, k, tau: float, delay: float, gain: float = 1.0) -> np.ndarray:
    """System matrix with a first-order servo lag and a pure delay (third-order Pade)."""
    tau = max(tau, 1e-4)
    if delay <= 1e-5:
        M = np.zeros((5, 5))
        M[:4, :4], M[:4, 4] = A, B
        M[4, :4], M[4, 4] = -gain * k / tau, -1.0 / tau
        return M
    den = np.array([1.0, 12.0 / delay, 60.0 / delay ** 2, 120.0 / delay ** 3])
    num = den * np.array([-1.0, 1.0, -1.0, 1.0])
    c = num[1:] - num[0] * den[1:]
    M = np.zeros((8, 8))
    M[:4, :4], M[:4, 4] = A, B
    M[4, :4], M[4, 4], M[4, 5:] = -gain * num[0] * k / tau, -1.0 / tau, c / tau
    M[5, 5:], M[5, :4] = -den[1:], -gain * k
    M[6, 5] = M[7, 6] = 1.0
    return M


def swing(M: np.ndarray, w_airframe: float) -> tuple[float, float, float]:
    """Of the oscillating modes within a factor 2 of the airframe's own swing, the least damped one's frequency
    (rad/s) and damping ratio; and the growth rate (1/s) of the least stable root of all."""
    e = np.linalg.eigvals(M)
    osc = e[(e.imag > 0.1 * w_airframe) & (np.abs(e) > 0.5 * w_airframe) & (np.abs(e) < 2.0 * w_airframe)]
    if not len(osc):
        return float("nan"), 1.0, float(e.real.max())
    zeta = -osc.real / np.abs(osc)
    i = int(np.argmin(zeta))
    return float(np.abs(osc[i])), float(zeta[i]), float(e.real.max())
