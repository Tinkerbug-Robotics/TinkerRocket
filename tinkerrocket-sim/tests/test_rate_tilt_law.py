"""Rate damping + boost tilt hold (control/rate_tilt.py) and the guided-fin servo lag."""
import math

import numpy as np
import pytest

from tinkerrocket_sim.control.rate_tilt import (
    BurnoutLatch, RateTiltGains, body_tilt_rad, rate_tilt_fins)
from tinkerrocket_sim.physics.sixdof import (
    SixDOF, quat_enu_flu_to_ned_frd, quat_to_dcm)
from tinkerrocket_sim.simulation import gtv_blue_f67_20261206 as sc
from tinkerrocket_sim.simulation.closed_loop_sim import SimConfig, run_closed_loop

SPEED, RHO, T_COAST = 35.0, 1.21, 1.9
AXES = {"pitch": (2, np.array([0.0, 1.0, 0.0, -1.0])),    # FRD z, unit pitch command on the fins
        "yaw": (1, np.array([-1.0, 0.0, 1.0, 0.0]))}      # FRD y


def _vertical_state():
    s = SixDOF(sc.build_rocket()).initial_state(90.0, 0.0).to_array()
    s[2], s[5] = 60.0, SPEED
    return s


def _after_fin(axis, fin_deg, steps=60):
    """Fly a constant fin command briefly on the real plant; return the state."""
    sim, s = SixDOF(sc.build_rocket()), _vertical_state()
    for _ in range(steps):
        s = sim.step_rk4(s, T_COAST, 1e-3, fin_deflections=fin_deg * AXES[axis][1])
    return s


def _frd_rate(state):
    return np.array([state[10], -state[11], -state[12]])


@pytest.mark.parametrize("axis", ["pitch", "yaw"])
def test_both_terms_oppose_the_motion_the_fins_make(axis):
    """The check that matters: a fin command turns the nose, and each term pushes back.

    Uses the 6-DOF plant for the direction, so a flipped sign in the law, the
    frame conversion or the fin mapping fails here.
    """
    s = _after_fin(axis, +10.0)
    quat, rate = quat_enu_flu_to_ned_frd(s[6:10]), _frd_rate(s)
    i = 0 if axis == "pitch" else 1
    assert body_tilt_rad(quat)[i] > math.radians(0.5)

    level = quat_enu_flu_to_ned_frd(_vertical_state()[6:10])
    damping = rate_tilt_fins(0.0, 0.0, level, rate, SPEED, RHO, False)
    hold = rate_tilt_fins(0.0, 0.0, quat, np.zeros(3), SPEED, RHO, True)
    for out in (damping, hold):
        assert out[i] < -0.1
        assert abs(out[1 - i]) < 0.02 * abs(out[i])     # no cross-coupling


def test_body_tilt_matches_the_nose_direction():
    s = _after_fin("yaw", 12.0)
    R = quat_to_dcm(s[6:10])
    tilt_z, tilt_y = body_tilt_rad(quat_enu_flu_to_ned_frd(s[6:10]))
    total = math.degrees(math.acos(R[2, 0]))
    assert math.degrees(math.hypot(tilt_z, tilt_y)) == pytest.approx(total, rel=0.01)


def test_gains_schedule_and_boost_only_hold():
    g = RateTiltGains()
    level = quat_enu_flu_to_ned_frd(_vertical_state()[6:10])
    leaning = quat_enu_flu_to_ned_frd(_after_fin("yaw", 12.0)[6:10])
    yaw_rate = np.array([0.0, 0.0, 1.0])

    def damp(v):
        return -rate_tilt_fins(0.0, 0.0, level, yaw_rate, v, 1.225, False, g)[1]
    assert damp(35.0) == pytest.approx(10.0)
    assert damp(70.0) == pytest.approx(2.5)                         # 1/q
    assert damp(20.0) == pytest.approx(10.0 * (35.0 / 20.0) ** 2)
    assert damp(5.0) == pytest.approx(40.0)                         # capped

    still = np.zeros(3)
    assert rate_tilt_fins(3.0, -4.0, leaning, still, SPEED, RHO, False, g) == pytest.approx((3.0, -4.0))
    held = rate_tilt_fins(3.0, -4.0, leaning, still, SPEED, RHO, True, g)
    assert held[1] == pytest.approx(-4.0 - 60.0 * body_tilt_rad(leaning)[1])
    # Above its set speed the hold falls with 1/q, and below it is as set.
    falling = RateTiltGains(rate_deg_per_rps=0.0, tilt_fall_speed_mps=80.0)
    lean = body_tilt_rad(leaning)[1]
    for v, share in ((40.0, 1.0), (80.0, 1.0), (160.0, 0.25)):
        got = rate_tilt_fins(0.0, 0.0, leaning, still, v, 1.225, True, falling)[1]
        assert got == pytest.approx(-60.0 * share * lean)
    # Zero gains are the flown law.
    off = RateTiltGains(rate_deg_per_rps=0.0, boost_tilt_deg_per_rad=0.0)
    assert rate_tilt_fins(3.0, -4.0, leaning, yaw_rate, SPEED, RHO, True, off) == pytest.approx((3.0, -4.0))


def test_burnout_latch_needs_a_sustained_deceleration():
    latch = BurnoutLatch()
    for _ in range(40):
        latch.update(-5.0, 1e-3)
    assert not latch.burnout
    latch.update(+1.0, 1e-3)                     # a spike shorter than 50 ms resets it
    for _ in range(45):
        latch.update(-5.0, 1e-3)
    assert not latch.burnout
    for _ in range(10):
        latch.update(-5.0, 1e-3)
    assert latch.burnout
    assert latch.update(+80.0, 1e-3)             # latched for the flight


def test_the_flown_law_stays_the_default():
    assert SimConfig().pn_inner_mode == "direct"
    cfg = sc.make_config()
    assert cfg.pn_inner_mode == "direct"
    assert cfg.guided_servo_tau_s == 0.0 and cfg.guided_servo_cmd_delay_s == 0.0
    new = sc.make_config(law="rate_tilt", servo_tau_s=sc.PTK7308_TAU_S)
    assert new.pn_inner_mode == "rate_tilt" and new.guided_servo_tau_s == sc.PTK7308_TAU_S
    # Everything the flight pinned is shared by the two laws.
    for name in ("pn_kp_pos", "pn_kd_vel", "pn_accel_to_fin_deg", "roll_min_speed_mps"):
        assert getattr(new, name) == getattr(cfg, name)
    # The flight match keeps the flown 15 deg fin limit; the next flights use 20.
    assert cfg.pn_max_fin_deg == 15.0 and new.pn_max_fin_deg == 20.0
    assert sc.make_config(law="rate_tilt", max_fin_deg=15.0).pn_max_fin_deg == 15.0


def test_unknown_laws_are_refused():
    with pytest.raises(ValueError):
        sc.make_config(law="lqr")
    with pytest.raises(ValueError):
        run_closed_loop(sc.build_rocket(), SimConfig(pn_inner_mode="Direct"))


def _fly(duration=6.0, plant=1.0, damp_scale=None, **kw):
    cal = sc.load_calibration()
    if damp_scale is not None:
        cal.damp_scale = damp_scale
    cfg = sc.make_config(duration=duration, calibration=cal, **kw)
    cfg.physics_dt = 4e-4                        # same answer as 1e-4 here, 3x faster
    return run_closed_loop(sc.build_rocket(plant, calibration=cal), cfg)


def _active(result):
    d = result.df
    return d[d.flight_stabilization_active.fillna(False).astype(bool)]


def test_zero_gains_reproduce_the_flown_law_closed_loop():
    cfg = sc.make_config(duration=1.2, law="rate_tilt", max_fin_deg=sc.MAX_FIN_DEG)   # same limit as ref
    cfg.pn_rate_damp_deg_per_rps = cfg.pn_boost_tilt_deg_per_rad = 0.0
    ref = sc.make_config(duration=1.2)
    cfg.physics_dt = ref.physics_dt = 4e-4
    a = run_closed_loop(sc.build_rocket(), cfg).df
    b = run_closed_loop(sc.build_rocket(), ref).df
    pd_cols = [c for c in b.columns if c != "flight_phase"]
    assert np.array_equal(a[pd_cols].to_numpy(float), b[pd_cols].to_numpy(float), equal_nan=True)


def test_guided_servo_lag_and_delay():
    d = _active(_fly(duration=0.8, servo_tau_s=0.03, servo_delay_s=0.02))
    t0 = d.time.iloc[0]
    moved = d.time[d.fin3_actual.abs() > 1e-9]
    assert moved.min() - t0 == pytest.approx(0.02, abs=0.004)       # still until the delay has passed
    ideal = _active(_fly(duration=0.8))
    assert ideal.time[ideal.fin3_actual.abs() > 1e-9].min() - t0 < 0.004


def test_tilt_hold_ends_with_the_motor():
    d = _active(_fly(duration=1.4, law="rate_tilt"))
    burn = sc.build_rocket().motor.burn_time
    release = d.time[~d.guid_tilt_hold.astype(bool)].min()
    assert burn - 0.05 < release < burn + 0.12


def test_new_law_holds_the_pad_axis_better_and_keeps_its_margin():
    """Dec 6 wind, PTK 7308 lag: smaller offset without more tilt or fin travel limits.

    And on the plant that breaks the flown law (1.7 x control force, Barrowman
    damping) it keeps steering to the speed gate instead of tripping the latch.
    """
    lag = dict(servo_tau_s=sc.PTK7308_TAU_S, servo_delay_s=0.02)
    old, new = (sc.closed_loop_summary(_fly(law=law, **lag)) for law in ("flown", "rate_tilt"))
    assert new["max_lateral_offset_m"] < 0.6 * old["max_lateral_offset_m"]
    assert new["tilt_max_deg"] < old["tilt_max_deg"] + 0.5
    assert new["apogee_m"] > old["apogee_m"]
    assert max(new["max_pitch_cmd_deg"], new["max_yaw_cmd_deg"]) < sc.MAX_FIN_DEG

    hard = sc.closed_loop_summary(_fly(law="rate_tilt", plant=1.7, damp_scale=1.0, **lag))
    assert hard["last_flight_stabilization_s"] > 3.7
    assert hard["max_lateral_offset_m"] < 1.5 and hard["tilt_max_deg"] < 32.0
