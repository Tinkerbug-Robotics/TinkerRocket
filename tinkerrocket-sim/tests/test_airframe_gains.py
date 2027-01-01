"""The gains worked out from an airframe's numbers (control/airframe_gains.py), and the cases the apps are tested with."""
import copy
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

from tinkerrocket_sim.control import airframe_gains as ag
from tinkerrocket_sim.simulation import testbed_3in as tb

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import airframe_gains as tool  # noqa: E402


@pytest.fixture(scope="module")
def three():
    return tb.airframe_numbers()


def test_the_3in_plan_flies_what_the_calculation_gives(three):
    r = ag.work_out(three, tool.FLIGHT)
    g, p = r["gains"], tb.PROPOSED
    assert r["ok"] and r["factor"] == 1.0
    assert (g["accelToFin"], g["gainFallSpeed"], g["rateDamp"], g["boostTilt"]) == (
        p["accel_map"], p["map_v_ref"], p["rate_gain"], p["tilt_gain"])


def test_the_shared_cases_are_this_codes():
    """After a change to the calculation: scripts/airframe_gains.py --write-cases, then the apps."""
    kept = json.loads(tool.CASES.read_text())
    assert kept["texts"] == ag.TEXTS
    now = json.loads(json.dumps(tool.cases()))
    assert [c["name"] for c in kept["cases"]] == [c["name"] for c in now]
    for a, b in zip(kept["cases"], now):
        assert (a["airframe"], a["flight"]) == (b["airframe"], b["flight"])
        ea, eb = a["expect"], b["expect"]
        assert {k: v for k, v in ea.items() if k != "motors"} == {k: v for k, v in eb.items() if k != "motors"}, a["name"]
        for ma, mb in zip(ea.get("motors", []), eb.get("motors", [])):
            assert ma["ok"] == mb["ok"]
            for key in ("damping", "damping_speed", "reserve", "reserve_speed"):
                assert ma[key] == pytest.approx(mb[key], abs=2e-3), a["name"]


@pytest.mark.parametrize("motor,speed,t,burning", [("H242", 80.0, 9.0, False), ("J350", 150.0, 9.0, False), ("J350", 60.0, 9.0, False)])
def test_the_check_agrees_with_the_model_made_from_the_vehicle_file(three, motor, speed, t, burning):
    """The same point by the plan's eigenvalue model, which takes the body's lift and the tab's force separately."""
    m = next(x for x in three["motors"] if x["name"] == motor)
    gains = dict(accelToFin=2.5, gainFallSpeed=79.0, rateDamp=34.0, boostTilt=34.0)
    got = ag.point(three, m, gains, tool.FLIGHT, speed, 1.0, 0.0, 1.0, 0.0)
    A, B = tb.linear_plant(tb.build_rocket(motor), speed, t, rho=1.225)
    lag = three["servoLagMs"] / 1e3
    M = tb.closed_loop(A, B, tb.feedback(speed, burning, **tb.PROPOSED), ag.LAG_SHARE * lag, (1 - ag.LAG_SHARE) * lag)
    assert got["damping"] == pytest.approx(tb.swing(M, math.sqrt(-A[3, 2]))[1], abs=0.02)


def test_the_reserve_is_where_the_swing_starts_to_grow(three):
    m, gains = three["motors"][0], dict(accelToFin=2.5, gainFallSpeed=79.0, rateDamp=34.0, boostTilt=34.0)
    at = lambda tab: ag.point(three, m, gains, tool.FLIGHT, 80.0, 1.0, 153.0, tab, 0.0)
    r = at(1.5)["reserve"]
    assert 2.0 < r < ag.RESERVE_CAP
    assert at(1.5 * r * 0.98)["damping"] > 0.0 > at(1.5 * r * 1.02)["damping"]


def test_the_law_that_must_not_fly_fails(three):
    today = dict(accelToFin=4.0, gainFallSpeed=400.0, rateDamp=0.0, boostTilt=0.0)
    assert not any(m["ok"] for m in ag.check(three, today, tool.FLIGHT))


def test_stronger_tabs_get_smaller_gains_and_a_slower_servo_never_larger_ones(three):
    strong = ag.rule_gains(dict(three, tabForceN=2 * three["tabForceN"]))
    usual = ag.rule_gains(three)
    assert strong["rateDamp"] == pytest.approx(usual["rateDamp"] / 2, abs=0.6)
    assert strong["boostTilt"] == pytest.approx(usual["boostTilt"] / 2, abs=0.6)
    assert strong["gainFallSpeed"] == pytest.approx(usual["gainFallSpeed"] / math.sqrt(2), abs=1.0)
    last = 1.1
    for lag in (25.0, 75.0, 150.0, 250.0):
        factor = ag.work_out(dict(three, servoLagMs=lag), tool.FLIGHT)["factor"]
        assert factor <= last
        last = factor


def test_the_cfd_speed_and_angles_only_say_where_the_forces_were_taken(three):
    """The same rocket, its CFD run at 40 m/s and 10 deg."""
    other = dict(three, cfdSpeed=40.0, tabAngleDeg=10.0, tabForceN=three["tabForceN"] / 2, tiltAngleDeg=10.0,
                 tiltForceN=three["tiltForceN"] / 2, hingeTorqueKgcm=three["hingeTorqueKgcm"] / 4)
    a, b = ag.work_out(three, tool.FLIGHT), ag.work_out(other, tool.FLIGHT)
    assert a["gains"] == b["gains"] and a["maxFin"] == b["maxFin"]


def test_max_fin_takes_no_more_than_its_share_of_the_servo(three):
    deg = ag.max_fin(three)
    top = max(m["topSpeed"] for m in three["motors"])
    assert tb.hinge_torque_kgcm(deg, top, rho=1.225) < 0.85 * three["servoStallKgcm"]
    assert ag.max_fin(dict(three, hingeTorqueKgcm=0.0)) is None
    assert ag.max_fin(dict(three, servoStallKgcm=40.0)) == three["hingeAngleDeg"]


def test_not_a_number_is_a_number_missing(three):
    for bad in (float("nan"), float("inf"), -1.0, 0.0):
        assert ag.problem(dict(three, tabForceN=bad)) == "missing"
        m = copy.deepcopy(three)
        m["motors"][1]["topSpeed"] = bad
        assert ag.problem(m) == "motor_missing"


def test_gains_stay_within_what_the_flight_computer_accepts(three):
    weak = ag.rule_gains(dict(three, tabForceN=0.05, tabStationMm=1144.0))
    strong = ag.rule_gains(dict(three, tabForceN=500.0))
    for g in (weak, strong):
        assert 0.0 <= g["accelToFin"] <= 100.0 and 20.0 <= g["gainFallSpeed"] <= 400.0
        assert 0.0 <= g["rateDamp"] <= 200.0 and 0.0 <= g["boostTilt"] <= 200.0


def test_servo_delay_polynomials_match_the_state_space_model(three):
    """The loop's own roots, both ways, at one point."""
    m = three["motors"][0]
    p = ag._plant(three, m, 1.0, 60.0, 0.0, 1.0, 0.0)
    k = np.array([2.0, 3.75, 0.0, 11.6])
    P, Q, _ = ag._polys(p, *k, 0.075)
    A = np.array([[0, 1, 0, 0], [0, -p["a"], p["b"], 0], [0, 0, 0, 1], [0, p["c"], -p["k"], -p["D"]]])
    B = np.array([0, -p["e"], 0, p["h"]])
    want = np.linalg.eigvals(tb.closed_loop(A, B, k, 0.05625, 0.01875))
    got = np.roots(np.polyadd(P, Q))
    assert np.allclose(np.sort_complex(got), np.sort_complex(want), atol=1e-5)
