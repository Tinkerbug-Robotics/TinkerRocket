"""First simulator model of the 3 in testbed (simulation/testbed_3in.py): the numbers it is built from and its margins."""
import numpy as np
import pytest

from tinkerrocket_sim.physics.sixdof import SixDOF, tab_curve_at
from tinkerrocket_sim.simulation import testbed_3in as tb


def _leaves(d, path=""):
    for key, x in d.items():
        if isinstance(x, dict):
            if "value" in x:
                yield path + key, x
            else:
                yield from _leaves(x, path + key + ".")


def test_every_estimate_lies_in_its_range_and_says_where_it_comes_from():
    leaves = list(_leaves(tb.load_vehicle()))
    assert len(leaves) >= 15
    for name, x in leaves:
        assert x["low"] <= x["value"] <= x["high"], name
        assert x["basis"] and x["replace_with"], name


@pytest.mark.parametrize("motor", tb.MOTORS)
def test_rocket_carries_the_files_mass_and_balance(motor):
    rd, m = tb.build_rocket(motor), tb.load_vehicle()["motors"][motor]
    burn = rd.motor.burn_time
    assert rd.mass_at(0.0) == pytest.approx(m["mass_launch_kg"], abs=0.005)
    assert rd.mass_at(burn + 1) == pytest.approx(m["mass_burnout_kg"], abs=0.005)
    assert rd.cg_at(0.0) == pytest.approx(m["cg_launch_m"])
    assert rd.cg_at(burn + 1) == pytest.approx(m["cg_burnout_m"])


def test_tab_moment_turns_the_rocket_as_the_file_says():
    """One pair at 10 deg and 80 m/s in the 6-DOF: force times arm over inertia."""
    v, rd = tb.load_vehicle(), tb.build_rocket("H242", body_lift_K=0.0)
    sim, t = SixDOF(rd), 5.0
    s = sim.initial_state(90.0, 0.0).to_array()
    s[2], s[3:6] = 100.0, (0.0, 0.0, 80.0)
    base = sim.derivatives(s, t, fin_deflections=np.zeros(4))
    turned = sim.derivatives(s, t, fin_deflections=np.array([0.0, 10.0, 0.0, -10.0]))
    got = np.abs(turned[10:13] - base[10:13]).max()
    force = 2 * v["tab"]["curve_80mps"]["force_N"][v["tab"]["curve_80mps"]["tab_deg"].index(10)]
    want = force * (v["tab"]["station_from_nose_m"]["value"] - rd.cg_at(t)) / rd.I_transverse_at(t)
    assert got == pytest.approx(want, rel=0.06)     # the balance point the file's moment is taken about moves a little


@pytest.mark.parametrize("speed,deg,force", [
    (80.0, 5.0, 3.304), (80.0, -10.0, -6.161), (80.0, 15.0, 8.842), (80.0, 20.0, 14.33),
    (200.0, 5.0, 19.88), (200.0, 10.0, 20.36), (200.0, -15.0, -35.38), (200.0, 20.0, 63.78)])
def test_one_tab_pushes_as_hard_as_in_the_cfd(speed, deg, force):
    """Cases gap_A5, A10, A15 and open_A20_V80, and comp_A5 to A20_V200, straight case taken off: the 6-DOF in air of the CFD's density."""
    rd = tb.build_rocket("H242", body_lift_K=0.0)
    sim, t = SixDOF(rd), 5.0
    s = sim.initial_state(90.0, 0.0).to_array()
    s[2], s[3:6] = 0.0, (0.0, 0.0, speed)
    a = [sim.derivatives(s, t, fin_deflections=np.array([0.0, d, 0.0, 0.0]))[3:6] for d in (0.0, deg)]
    side = (a[1] - a[0])[:2]
    assert np.hypot(*side) * rd.mass_at(t) == pytest.approx(abs(force), rel=0.01)
    other = sim.derivatives(s, t, fin_deflections=np.array([0.0, -deg, 0.0, 0.0]))[3:5] - a[0][:2]
    assert np.allclose(other, -side)


def test_small_movements_and_20_deg_follow_the_file():
    v = tb.load_vehicle()["tab"]
    deg, equal = tab_curve_at(tb.build_rocket("H242").tab_force_curve, 80.0)
    assert np.interp(2.0, deg, equal) == pytest.approx(2.0, rel=0.002)       # Kf is the slope of small movements
    assert v["force_N_at_20deg"]["value"] == v["curve_80mps"]["force_N"][-1]
    closed = tab_curve_at(tb.build_rocket("H242", tab_20deg_N=14.7).tab_force_curve, 80.0)[1]
    assert closed[-1] * v["force_N_per_deg"]["value"] == pytest.approx(14.7) and np.allclose(closed[:-1], equal[:-1])


def test_the_tabs_lose_force_with_speed_as_in_the_cfd():
    """One tab at 10 deg on one mesh and solver: 5.85, 5.41 and 3.45 N at 80, 140 and 200 m/s, brought to 80 m/s."""
    at = lambda v, **kw: np.interp(10.0, *tab_curve_at(tb.build_rocket("J350", **kw).tab_force_curve, v))
    slow, mid, fast = (at(v) for v in (80.0, 140.0, 200.0))
    assert (slow - mid) / (slow - fast) == pytest.approx((5.85 - 5.41) / (5.85 - 3.45), abs=0.01)
    assert at(20.0) == slow and at(220.0) == fast                            # held outside the speeds of the CFD
    assert slow > at(110.0) > mid > at(170.0) > fast
    assert at(200.0, tab_speed_loss=0.0) == pytest.approx(slow)              # speed squared alone
    assert slow - at(200.0, tab_speed_loss=0.5) == pytest.approx(0.5 * (slow - fast))


def test_a_curve_without_speeds_is_the_same_at_every_speed():
    pair = (np.array([0.0, 20.0]), np.array([0.0, 15.0]))
    assert tab_curve_at(pair, 50.0) is pair


def test_hinge_torque_is_the_cfd_curve_and_grows_with_speed_squared():
    v = tb.load_vehicle()["tab"]
    assert tb.hinge_torque_kgcm(15.0, 80.0, rho=1.225) == pytest.approx(v["hinge_torque_kgcm_15deg_80mps"]["value"])
    assert tb.hinge_torque_kgcm(-10.0, 200.0, rho=1.225) == pytest.approx(0.231 * 6.25)
    fast = v["curve_200mps"]
    got = tb.hinge_torque_kgcm(np.array(fast["tab_deg"][1:], dtype=float), fast["speed_mps"], rho=1.225)
    assert got == pytest.approx(np.array(fast["hinge_torque_kgcm"][1:]), rel=0.2)


def test_the_model_gives_back_the_cfd_at_5_deg_angle_of_attack():
    """Case tilt5_A0_V80, straight case taken off: 34.2 N at 1.143 m from the nose tip, 80 m/s, 1.225 kg/m3."""
    rd, a, q = tb.build_rocket("H242"), np.radians(5.0), 0.5 * 1.225 * 80.0 ** 2
    area, x_lift = rd.body_planform
    normal, lift = rd.CNa_total * q * rd.reference_area * a, rd.body_lift_K * area * np.sin(a) ** 2 * q
    assert normal + lift == pytest.approx(34.22, rel=0.01)
    assert (normal * rd.cp_from_nose + lift * x_lift) / (normal + lift) == pytest.approx(1.143, abs=0.002)


def test_the_model_is_close_to_the_cfd_at_10_deg_angle_of_attack():
    """Case tilt10_A0_V80: 69.2 N at 1.128 m.  The model was set at 5 deg."""
    rd, a, q = tb.build_rocket("H242"), np.radians(10.0), 0.5 * 1.225 * 80.0 ** 2
    area, x_lift = rd.body_planform
    normal, lift = rd.CNa_total * q * rd.reference_area * a, rd.body_lift_K * area * np.sin(a) ** 2 * q
    x = (normal * rd.cp_from_nose + lift * x_lift) / (normal + lift)
    assert normal + lift == pytest.approx(69.2, rel=0.05) and x == pytest.approx(1.128, abs=0.006)


def test_what_if_factors_move_the_right_quantity():
    base, strong = tb.build_rocket("H242"), tb.build_rocket("H242", tab=1.5)
    assert strong.cruciform_fins.Kt_pitch == pytest.approx(1.5 * base.cruciform_fins.Kt_pitch)
    aft = tb.build_rocket("H242", cp_shift_m=0.025, cg_shift_m=0.02)
    assert aft.cp_from_nose - base.cp_from_nose == pytest.approx(0.025)
    assert aft.cg_at(1.0) - base.cg_at(1.0) == pytest.approx(0.02)


def test_swing_frequency_grows_in_proportion_to_speed():
    rd = tb.build_rocket("J350")
    w = [np.sqrt(-tb.linear_plant(rd, v, 9.0)[0][3, 2]) for v in (60.0, 120.0)]
    assert w[1] / w[0] == pytest.approx(2.0)


def test_command_gain_schedule():
    fixed, sched = (tb.feedback(160.0, True, schedule_map=s, map_v_ref=80.0) for s in (False, True))
    assert sched[:3] == pytest.approx(fixed[:3] / 4)          # position, speed and, while the motor burns, tilt
    assert sched[3] == pytest.approx(fixed[3])
    slow = [tb.feedback(40.0, True, schedule_map=s, map_v_ref=80.0) for s in (False, True)]
    assert np.allclose(*slow)


@pytest.mark.parametrize("lag_s", [0.02, 0.05, 0.075])
@pytest.mark.parametrize("motor,speed,t", [("H242", 78.0, 3.0), ("J350", 100.0, 9.0), ("J350", 203.0, 2.0)])
def test_recommended_law_keeps_the_swing_damped(motor, speed, t, lag_s):
    rd = tb.build_rocket(motor)
    A, B = tb.linear_plant(rd, speed, t)
    k = tb.feedback(speed, False, **tb.PROPOSED)
    _, zeta, growth = tb.swing(tb.closed_loop(A, B, k, 0.75 * lag_s, 0.25 * lag_s), np.sqrt(-A[3, 2]))
    assert zeta > 0.08 and growth < 0.0


@pytest.mark.parametrize("motor,speed,t", [("H242", 81.0, 1.45), ("J350", 208.0, 1.55)])
def test_the_gains_keep_twice_the_tab_force_in_reserve_at_burnout(motor, speed, t):
    """The worst moment: top speed, the lightest rocket, and the tilt hold still on.  Tabs 1.5 x the estimate."""
    A, B = tb.linear_plant(tb.build_rocket(motor, tab=1.5), speed, t)
    k, w = tb.feedback(speed, True, **tb.PROPOSED), np.sqrt(-A[3, 2])
    assert tb.swing(tb.closed_loop(A, B, k, 0.75 * 0.075, 0.25 * 0.075), w)[1] > 0.09
    assert tb.swing(tb.closed_loop(A, B, k, 0.75 * 0.075, 0.25 * 0.075, 2.5), w)[1] > 0.0


@pytest.mark.parametrize("motor,speed,t", [("H242", 81.0, 1.45), ("J350", 208.0, 1.55)])
def test_the_gains_hold_where_the_tab_force_climbs_fastest(motor, speed, t):
    """From 15 to 20 deg the force grows by 1.10 N per degree at 80 m/s, more than the 1.5 x of the check above."""
    deg, equal = tab_curve_at(tb.build_rocket(motor).tab_force_curve, 80.0)
    steepest = float(np.max(np.diff(equal) / np.diff(deg)))
    assert 1.6 < steepest < 1.7
    A, B = tb.linear_plant(tb.build_rocket(motor, tab=steepest), speed, t)
    k, w = tb.feedback(speed, True, **tb.PROPOSED), np.sqrt(-A[3, 2])
    assert tb.swing(tb.closed_loop(A, B, k, 0.75 * 0.075, 0.25 * 0.075), w)[1] > 0.09
    assert tb.swing(tb.closed_loop(A, B, k, 0.75 * 0.075, 0.25 * 0.075, 3.0), w)[1] > 0.0


def test_the_simulator_flies_the_proposed_gains():
    cfg, p = tb.make_config(**tb.PROPOSED), tb.PROPOSED
    assert (cfg.pn_accel_to_fin_deg, cfg.pn_accel_to_fin_v_ref) == (p["accel_map"], p["map_v_ref"])
    assert cfg.pn_boost_tilt_fall_speed == p["map_v_ref"] and tb.make_config().pn_boost_tilt_fall_speed == 0.0
    assert (cfg.pn_rate_damp_deg_per_rps, cfg.pn_boost_tilt_deg_per_rad) == (p["rate_gain"], p["tilt_gain"])
    assert cfg.pn_accel_to_fin_qbar and tb.make_config().pn_accel_to_fin_deg == 4.0


def test_closed_loop_matrix_without_delay_has_the_servo_pole():
    A, B = tb.linear_plant(tb.build_rocket("H242"), 60.0, 3.0)
    M = tb.closed_loop(A, B, np.zeros(4), 0.05, 0.0)
    assert np.min(np.abs(np.linalg.eigvals(M) + 20.0)) < 1e-6
