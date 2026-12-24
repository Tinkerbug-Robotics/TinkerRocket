"""The control-fin normal force and geometry roll damping are in the equations."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from tinkerrocket_sim.physics.sixdof import SixDOF, quat_to_dcm  # noqa: E402
from tinkerrocket_sim.rocket.definition import MotorConfig, RocketDefinition  # noqa: E402


def _coasting_rocket():
    rd = RocketDefinition()
    rd.dry_mass = 1.0
    rd.body_diameter = 0.067
    rd.reference_area = 0.0035
    rd.body_length = 0.8
    rd.nose_length = 0.18
    rd.CNa_total = 0.0
    rd.Cd = 0.0
    rd.cg_from_nose = 0.55
    rd.cp_from_nose = 0.75
    rd.I_roll_launch = 0.002
    rd.I_roll_burnout = 0.002
    rd.I_transverse_launch = 0.05
    rd.I_transverse_burnout = 0.05
    rd.motor = MotorConfig()
    return rd


def test_fin_normal_force_enters_translation():
    state = np.zeros(13)
    state[2] = 100.0
    state[5] = 50.0  # ENU up; body x is up for the vertical initial state
    state[6] = 1.0
    rd0 = _coasting_rocket()
    rd1 = _coasting_rocket()
    rd0.cruciform_fins.Kt_pitch = rd0.cruciform_fins.Kt_yaw = 0.0
    rd1.cruciform_fins.Kt_pitch = rd1.cruciform_fins.Kt_yaw = 0.0
    rd0.cruciform_fins.Kf_pitch = rd0.cruciform_fins.Kf_yaw = 0.0
    rd1.cruciform_fins.Kf_pitch = rd1.cruciform_fins.Kf_yaw = 0.1
    # pitch difference d1-d3 = 2 degrees; no yaw.
    fins = np.array([0.0, 1.0, 0.0, -1.0])
    d0 = SixDOF(rd0).derivatives(state, 0.0, fin_deflections=fins)
    d1 = SixDOF(rd1).derivatives(state, 0.0, fin_deflections=fins)
    a_diff = d1[3:6] - d0[3:6]
    expected = 0.1 * (50.0 / 95.0) ** 2 * 2.0 / 1.0
    assert np.linalg.norm(a_diff) == pytest.approx(expected, rel=1e-5)


def test_geometry_roll_damping_is_selected():
    state = np.zeros(13)
    state[2] = 100.0
    state[5] = 50.0
    state[6] = 1.0
    state[10] = 1.0  # 1 rad/s roll
    rd_fit = _coasting_rocket()
    rd_geo = _coasting_rocket()
    rd_fit.cruciform_fins.Kt_roll = 0.0
    rd_geo.cruciform_fins.Kt_roll = 0.0
    rd_fit.roll_damping_K = 0.0
    rd_fit.roll_damping_source = "fitted"
    rd_geo.roll_damping_K = 0.0
    rd_geo.roll_damping_K_geom = 0.001
    rd_geo.roll_damping_source = "geometry"
    d_fit = SixDOF(rd_fit).derivatives(state, 0.0)
    d_geo = SixDOF(rd_geo).derivatives(state, 0.0)
    # The geometry term is the only difference in the roll equation.
    assert d_geo[10] - d_fit[10] < -1.0
    assert np.isfinite(d_geo).all()


def _fin_only_rocket():
    rd = _coasting_rocket()
    cf = rd.cruciform_fins
    cf.Kt_roll = 0.0
    cf.Kt_pitch = cf.Kt_yaw = 0.1
    cf.Kf_pitch = cf.Kf_yaw = 0.4
    return rd


def _flying_nose_first(sim, speed=50.0):
    """Vertical, 100 m up, moving along the nose: zero angle of attack."""
    state = sim.initial_state(90.0, 0.0).to_array()
    state[2] = 100.0
    state[3:6] = speed * quat_to_dcm(state[6:10])[:, 0]
    return state


@pytest.mark.parametrize("fins, axis", [
    (np.array([0.0, 2.0, 0.0, -2.0]), "pitch"),
    (np.array([-2.0, 0.0, 2.0, 0.0]), "yaw"),
])
def test_control_force_and_moment_are_one_tail_force(fins, axis):
    """The fins sit behind the CG, so the moment is r x F with r = [-L, 0, 0].

    That makes the lateral force push the tail one way while the nose swings
    the other: the body translates away from the side it turns toward, in both
    axes.  (The yaw force used to have the opposite sign, like a canard.)
    """
    rd = _fin_only_rocket()
    sim = SixDOF(rd)
    state = _flying_nose_first(sim)
    d = sim.derivatives(state, 0.0, fin_deflections=fins)
    R = quat_to_dcm(state[6:10])
    force_body = rd.mass_at(0.0) * (R.T @ (d[3:6] + np.array([0.0, 0.0, SixDOF.G])))
    moment_body = np.array([rd.I_roll_at(0.0), rd.I_transverse_at(0.0),
                            rd.I_transverse_at(0.0)]) * d[10:13]
    lateral = force_body.copy()
    lateral[0] = 0.0
    assert np.linalg.norm(lateral) > 1e-3
    assert np.linalg.norm(moment_body) > 1e-3
    # M = [-L, 0, 0] x F  for one arm L > 0 behind the CG.
    arm = np.array([-1.0, 0.0, 0.0])
    implied = np.cross(arm, lateral)
    L = float(implied @ moment_body) / float(implied @ implied)
    assert L > 0.0, f"{axis}: force and moment disagree on where the fins are"
    assert L == pytest.approx(0.1 / 0.4, rel=1e-6)     # Kt / Kf
    assert moment_body == pytest.approx(L * implied, abs=1e-9)


def test_pitch_and_yaw_control_have_the_same_force_to_moment_ratio():
    sim = SixDOF(_fin_only_rocket())
    state = _flying_nose_first(sim)
    dp = sim.derivatives(state, 0.0, fin_deflections=np.array([0.0, 2.0, 0.0, -2.0]))
    dy = sim.derivatives(state, 0.0, fin_deflections=np.array([-2.0, 0.0, 2.0, 0.0]))
    acc_p = np.linalg.norm(dp[3:5])      # horizontal: the rocket is vertical
    acc_y = np.linalg.norm(dy[3:5])
    assert acc_p > 0.1
    assert acc_p == pytest.approx(acc_y, rel=1e-9)
    assert np.linalg.norm(dp[10:13]) == pytest.approx(np.linalg.norm(dy[10:13]), rel=1e-9)


def _axial_force(sim, rd, state, **kw):
    d = sim.derivatives(state, 0.0, **kw)
    R = quat_to_dcm(state[6:10])
    return float((rd.mass_at(0.0) * (R.T @ (d[3:6] + np.array([0.0, 0.0, SixDOF.G]))))[0])


def test_tab_drag_is_off_by_default_and_scales_with_deflection_squared():
    """``tab_drag_per_deg2`` adds dCA = k * sum(deflection^2) along -x and nothing else."""
    rd = _fin_only_rocket()
    sim = SixDOF(rd)
    state = _flying_nose_first(sim)
    fins = np.array([3.0, -4.0, 0.0, 5.0])
    base = _axial_force(sim, rd, state, fin_deflections=np.zeros(4))
    assert _axial_force(sim, rd, state, fin_deflections=fins) == pytest.approx(base)

    rd.tab_drag_per_deg2 = 3e-4
    q_s = 0.5 * 1.225 * 50.0 ** 2 * rd.reference_area
    added = base - _axial_force(sim, rd, state, fin_deflections=fins)
    assert added == pytest.approx(3e-4 * 50.0 * q_s, rel=0.02)      # 9 + 16 + 25 deg^2
    added_2x = base - _axial_force(sim, rd, state, fin_deflections=2.0 * fins)
    assert added_2x == pytest.approx(4.0 * added, rel=1e-9)
    # Lateral force and moments are untouched.
    rd.tab_drag_per_deg2 = 0.0
    d0 = sim.derivatives(state, 0.0, fin_deflections=fins)
    rd.tab_drag_per_deg2 = 3e-4
    d1 = sim.derivatives(state, 0.0, fin_deflections=fins)
    assert d1[10:13] == pytest.approx(d0[10:13], abs=1e-12)


def test_induced_drag_scale_only_acts_at_angle_of_attack():
    rd = _coasting_rocket()
    sim = SixDOF(rd)
    state = _flying_nose_first(sim)
    straight = _axial_force(sim, rd, state)
    rd.induced_drag_scale = 0.0
    assert _axial_force(sim, rd, state) == pytest.approx(straight)

    # Ten degrees of angle of attack: tip the velocity off the nose.
    R = quat_to_dcm(state[6:10])
    state[3:6] = 50.0 * (np.cos(np.radians(10.0)) * R[:, 0] + np.sin(np.radians(10.0)) * R[:, 1])
    without = _axial_force(sim, rd, state)
    rd.induced_drag_scale = 1.0
    with_term = _axial_force(sim, rd, state)
    q_s = 0.5 * 1.225 * 50.0 ** 2 * rd.reference_area
    expected = rd.CNa_total * np.sin(np.radians(10.0)) ** 2 * q_s * np.cos(np.radians(10.0))
    assert without - with_term == pytest.approx(expected, rel=0.02)


def test_launch_rail_holds_attitude_and_lateral_position():
    rd = _coasting_rocket()
    rd.CNa_total = 12.0
    rd.motor = MotorConfig(
        thrust_times=np.array([0.0, 0.05, 1.0, 1.05]),
        thrust_forces=np.array([0.0, 60.0, 60.0, 0.0]),
        total_mass=0.08, propellant_mass=0.03)
    sim = SixDOF(rd)
    state = sim.initial_state(85.0, 0.0).to_array()
    axis = quat_to_dcm(state[6:10])[:, 0]
    sim.set_launch_rail(1.5, axis_enu=axis)
    wind = np.array([-8.0, 0.0, 0.0])    # a crosswind that would weathercock a free rocket
    q0 = state[6:10].copy()
    t, dt = 0.0, 0.001
    while sim.on_rail(state) and t < 2.0:
        state = sim.step_rk4(state, t, dt, wind_enu=wind)
        t += dt
        if sim.on_rail(state):
            travel = state[0:3] @ axis
            assert np.linalg.norm(state[0:3] - travel * axis) < 1e-9
            assert state[6:10] == pytest.approx(q0, abs=1e-12)
            assert np.abs(state[10:13]).max() < 1e-12
    assert 0.1 < t < 1.0, "the rocket should leave a 1.5 m rail during the burn"
    assert state[0:3] @ axis >= 1.5
    # Off the rail the crosswind is free to turn it.
    for _ in range(200):
        state = sim.step_rk4(state, t, dt, wind_enu=wind)
        t += dt
    assert np.abs(state[10:13]).max() > 1e-3

