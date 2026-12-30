"""Crossflow lift of the body tube: optional, at the planform centroid, ~alpha^2."""
import numpy as np
import pytest

from tinkerrocket_sim.physics import atmosphere as atm
from tinkerrocket_sim.physics.aero import body_planform
from tinkerrocket_sim.physics.sixdof import SixDOF, quat_to_dcm
from tinkerrocket_sim.rocket.definition import MotorConfig, RocketDefinition
from tinkerrocket_sim.simulation import gtv_blue_f67_20261206 as sc


def _bare_body():
    """A coasting body with no other lateral force on it."""
    rd = RocketDefinition()
    rd.dry_mass = 1.0
    rd.body_diameter = 0.067
    rd.reference_area = 0.0035
    rd.body_length = 1.0
    rd.nose_length = 0.2
    rd.CNa_total = 0.0
    rd.C_pitch_damp = 0.0
    rd.Cd_scale = 0.0
    rd.cg_from_nose = 0.7
    rd.I_roll_launch = rd.I_roll_burnout = 0.002
    rd.I_transverse_launch = rd.I_transverse_burnout = 0.05
    rd.motor = MotorConfig()
    rd.body_planform = body_planform(rd)
    return rd


def _lateral(rd, alpha_deg, direction=(0.0, 1.0), speed=40.0):
    """(body force, body moment) with the air at ``alpha_deg`` to the nose axis."""
    state = np.zeros(13)
    state[2], state[6] = 100.0, 1.0
    a = np.radians(alpha_deg)
    v_body = speed * np.array([np.cos(a), np.sin(a) * direction[0], np.sin(a) * direction[1]])
    state[3:6] = quat_to_dcm(state[6:10]) @ v_body
    d = SixDOF(rd).derivatives(state, 0.0)
    force = quat_to_dcm(state[6:10]).T @ (d[3:6] + np.array([0.0, 0.0, SixDOF.G])) * rd.dry_mass
    return force, d[10:13] * np.array([0.002, 0.05, 0.05]), v_body


def test_planform_of_simple_shapes():
    rd = RocketDefinition()
    rd.body_diameter, rd.body_length, rd.nose_length = 0.1, 1.0, 0.0
    assert body_planform(rd) == pytest.approx((0.1, 0.5))
    rd.nose_shape, rd.body_length, rd.nose_length = "conical", 0.3, 0.3
    assert body_planform(rd) == pytest.approx((0.015, 0.2))
    # A boat tail to a point is the mirror image of the cone.
    rd.nose_length, rd.body_length = 0.0, 0.3
    rd._transitions = [{"length": 0.3, "fore_diameter": 0.1, "aft_diameter": 0.0,
                        "position_from_nose": 0.0}]
    assert body_planform(rd) == pytest.approx((0.015, 0.1))


def test_body_lift_is_off_unless_asked_for():
    rd = _bare_body()
    base, _, _ = _lateral(rd, 8.0)
    rd.body_lift_K = 0.0
    off, _, _ = _lateral(rd, 8.0)
    assert np.array_equal(base, off)
    assert np.abs(base[1:]).max() < 1e-9
    assert sc.Calibration().body_lift_K == 0.0
    assert sc.load_calibration().body_lift_K == 0.0


@pytest.mark.parametrize("direction", [(1.0, 0.0), (0.0, 1.0), (-0.6, 0.8)])
def test_body_lift_force_and_moment(direction):
    rd = _bare_body()
    rd.body_lift_K = 1.1
    alpha = 8.0
    force, moment, v_body = _lateral(rd, alpha, direction)
    area, x_centroid = rd.body_planform
    q = 0.5 * atm.air_density(100.0) * 40.0**2
    size = 1.1 * area * np.sin(np.radians(alpha)) ** 2 * q
    # Against the crossflow, square to the body axis.
    assert force[0] == pytest.approx(0.0, abs=1e-9)
    assert force[1:] == pytest.approx(-size * np.array(direction), rel=1e-9, abs=1e-9)
    # The moment is that force acting at the planform's centroid.
    arm = np.array([rd.cg_from_nose - x_centroid, 0.0, 0.0])
    assert arm[0] > 0.0                 # centroid ahead of the CG
    assert moment == pytest.approx(np.cross(arm, force), rel=1e-9, abs=1e-9)
    # Ahead of the CG it turns the nose further from the airflow.
    turn = np.cross(moment, [1.0, 0.0, 0.0])
    assert np.dot(turn[1:], v_body[1:]) < 0.0


def test_body_lift_goes_as_alpha_squared():
    rd = _bare_body()
    rd.body_lift_K = 1.1
    small = np.linalg.norm(_lateral(rd, 2.0)[0][1:])
    large = np.linalg.norm(_lateral(rd, 8.0)[0][1:])
    assert large / small == pytest.approx((np.sin(np.radians(8.0)) / np.sin(np.radians(2.0))) ** 2)


def test_body_lift_on_the_flown_airframe():
    """On the Dec 6 vehicle it matters: about a fifth of the fin lift, well forward."""
    rd = sc.build_rocket(calibration=sc.Calibration(body_lift_K=1.1))
    area, x_centroid = rd.body_planform
    assert area / rd.reference_area == pytest.approx(20.0, abs=1.0)
    assert 0.55 < x_centroid < 0.65
    assert x_centroid < rd.cg_from_nose < rd.cp_from_nose


def test_open_gap_trial_is_separate_and_follows_the_flight():
    """The open-hinge-gap trial is its own file, and its replay tracks the flight."""
    path = sc.SCENARIO_DIR / "calibration_trial_open_gap.json"
    trial, adopted = sc.load_calibration(path), sc.load_calibration()
    assert (trial.control_scale, trial.body_lift_K) == (0.58, 1.1)
    assert (adopted.control_scale, adopted.body_lift_K) == (1.0, 0.0)
    diff = sc.compare_to_flight(sc.replay_open_loop(duration=sc.COMPARE_T1 + 0.02, calibration=trial))
    assert diff["tilt_e_deg_rms"] < 2.5 and diff["tilt_n_deg_rms"] < 4.0
    assert diff["e_m_rms"] < 0.5 and diff["n_m_rms"] < 0.7
