import numpy as np
import pytest

from tinkerrocket_sim.rocket.vehicle_profile import load_profile, to_rocket_definition
from tinkerrocket_sim.simulation.gtv_blue_f67_20261206 import (
    COMMANDS_PATH,
    PROFILE_PATH,
    REFERENCE_PATH,
    build_rocket,
    load_commands,
    load_reference,
    make_config,
    replay_open_loop,
)


def test_scenario_inputs_are_in_place():
    assert PROFILE_PATH.is_file()
    assert COMMANDS_PATH.is_file()
    assert REFERENCE_PATH.is_file()
    cmd = load_commands()
    ref = load_reference()
    assert list(cmd.columns) == ["t", "pitch_cmd", "yaw_cmd"]
    assert len(cmd) == 4000
    assert cmd.t.iloc[0] == 0.0
    assert cmd.t.iloc[-1] == pytest.approx(3.999)
    assert {"tilt_deg", "east_tilt_deg", "right_accel", "e_m", "e_vel"} <= set(ref.columns)
    assert len(ref) == 421


def test_config_pins_the_flight_control_settings():
    cfg = make_config()
    assert cfg.flight_stabilization_enabled is True
    assert cfg.flight_stabilization_mode == "station_keep"
    assert cfg.flight_stabilization_use_launch_origin is True
    assert cfg.launch_angle_deg == pytest.approx(86.5)
    assert cfg.pn_kp_pos == pytest.approx(0.8)
    assert cfg.pn_kd_vel == pytest.approx(1.5)
    assert cfg.pn_max_fin_deg == pytest.approx(15.0)
    assert cfg.pn_accel_to_fin_deg == pytest.approx(4.0)
    assert cfg.pn_inner_mode == "direct"
    assert cfg.roll_delay_s == pytest.approx(0.25)
    assert cfg.roll_min_speed_mps == pytest.approx(25.0)
    assert cfg.pid_kp == pytest.approx(0.02)
    assert cfg.pid_ki == pytest.approx(0.002)
    assert cfg.pid_kd == pytest.approx(0.0)
    assert cfg.sensor_seed == 20261206
    assert cfg.duration == pytest.approx(4.5)
    assert cfg.wind_speed == pytest.approx(0.0)


def test_build_rocket_yaw_fix_and_control_scale():
    base = to_rocket_definition(load_profile(PROFILE_PATH), "F67W", use_control_aero=True)
    nominal = build_rocket(1.0)
    assert nominal.cruciform_fins.Kf_yaw == pytest.approx(-base.cruciform_fins.Kf_yaw)
    assert nominal.cruciform_fins.Kt_yaw == pytest.approx(-base.cruciform_fins.Kt_yaw)
    assert nominal.cruciform_fins.Kf_pitch == pytest.approx(base.cruciform_fins.Kf_pitch)
    assert nominal.cruciform_fins.Kt_pitch == pytest.approx(base.cruciform_fins.Kt_pitch)

    half = build_rocket(0.5)
    assert half.cruciform_fins.Kf_pitch == pytest.approx(0.5 * nominal.cruciform_fins.Kf_pitch)
    assert half.cruciform_fins.Kt_yaw == pytest.approx(0.5 * nominal.cruciform_fins.Kt_yaw)


def test_open_loop_replay_is_runnable_without_external_data():
    replay = replay_open_loop(duration=0.05)
    assert len(replay) == 50
    assert {"sim_right", "sim_down", "sim_tilt_deg", "sim_e_m", "sim_n_m"} <= set(replay.columns)
    assert np.isfinite(replay[["sim_right", "sim_down", "sim_tilt_deg"]].to_numpy()).all()
