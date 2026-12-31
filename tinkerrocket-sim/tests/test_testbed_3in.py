"""First simulator model of the 3 in testbed (simulation/testbed_3in.py): the numbers it is built from and its margins."""
import numpy as np
import pytest

from tinkerrocket_sim.physics.sixdof import SixDOF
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
    force = 2 * 10 * v["tab"]["force_N_per_deg"]["value"]
    want = force * (v["tab"]["station_from_nose_m"]["value"] - rd.cg_at(t)) / rd.I_transverse_at(t)
    assert got == pytest.approx(want, rel=0.06)     # the balance point the file's moment is taken about moves a little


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
    fixed, sched = (tb.feedback(160.0, False, schedule_map=s, map_v_ref=80.0) for s in (False, True))
    assert sched[0] == pytest.approx(fixed[0] / 4) and sched[1] == pytest.approx(fixed[1] / 4)
    assert sched[3] == pytest.approx(fixed[3])
    slow = [tb.feedback(40.0, False, schedule_map=s, map_v_ref=80.0) for s in (False, True)]
    assert np.allclose(*slow)


@pytest.mark.parametrize("lag_s", [0.02, 0.05, 0.075])
@pytest.mark.parametrize("motor,speed,t", [("H242", 78.0, 3.0), ("J350", 100.0, 9.0), ("J350", 203.0, 2.0)])
def test_recommended_law_keeps_the_swing_damped(motor, speed, t, lag_s):
    rd = tb.build_rocket(motor)
    A, B = tb.linear_plant(rd, speed, t)
    k = tb.feedback(speed, False, rate_gain=45.0, tilt_gain=15.0, schedule_map=True, map_v_ref=80.0)
    _, zeta, growth = tb.swing(tb.closed_loop(A, B, k, 0.75 * lag_s, 0.25 * lag_s), np.sqrt(-A[3, 2]))
    assert zeta > 0.08 and growth < 0.0


def test_closed_loop_matrix_without_delay_has_the_servo_pole():
    A, B = tb.linear_plant(tb.build_rocket("H242"), 60.0, 3.0)
    M = tb.closed_loop(A, B, np.zeros(4), 0.05, 0.0)
    assert np.min(np.abs(np.linalg.eigvals(M) + 20.0)) < 1e-6
