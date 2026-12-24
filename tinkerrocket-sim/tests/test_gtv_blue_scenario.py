import json

import numpy as np
import pytest

from tinkerrocket_sim.physics.sixdof import quat_ned_frd_to_enu_flu, quat_to_dcm
from tinkerrocket_sim.rocket.vehicle_profile import load_profile, to_rocket_definition
from tinkerrocket_sim.simulation import gtv_blue_f67_20261206 as sc
from tinkerrocket_sim.simulation.gtv_blue_f67_20261206 import (
    AIRFRAME_PATH,
    CALIBRATION_PATH,
    CFD_PATH,
    COMMANDS_PATH,
    PROFILE_PATH,
    REFERENCE_PATH,
    STATES_PATH,
    THRUST_PATH,
    Calibration,
    build_rocket,
    compare_to_flight,
    flight_summary,
    load_calibration,
    load_commands,
    load_flight_states,
    load_reference,
    make_config,
    pad_quat_ned_frd,
    replay_open_loop,
)


def test_scenario_inputs_are_in_place():
    for path in (PROFILE_PATH, COMMANDS_PATH, REFERENCE_PATH, STATES_PATH, THRUST_PATH,
                 CALIBRATION_PATH, CFD_PATH, AIRFRAME_PATH):
        assert path.is_file(), path
    cmd = load_commands()
    ref = load_reference()
    assert list(cmd.columns) == ["t", "pitch_cmd", "yaw_cmd"]
    assert len(cmd) == 4000
    assert {"tilt_deg", "east_tilt_deg", "right_accel", "e_m", "e_vel"} <= set(ref.columns)

    fs = load_flight_states()
    assert {"t", "q0", "tilt_e_deg", "tilt_n_deg", "p_dps", "fx", "e_m", "n_m", "u_m_ins",
            "e_vel", "n_vel", "u_vel_ins", "guid_active", "pitch_cmd", "yaw_cmd",
            "roll_cmd"} <= set(fs.columns)
    assert fs.t.iloc[0] < 0.0 and fs.t.iloc[-1] >= 5.9
    assert np.isfinite(fs.to_numpy(float)).all()


def test_flight_summary_matches_the_log():
    flight = flight_summary()
    assert flight["apogee_m"] == pytest.approx(125.9, abs=0.2)
    assert flight["max_lateral_offset_m"] == pytest.approx(2.31, abs=0.02)
    assert flight["tilt_max_deg"] == pytest.approx(27.3, abs=0.1)
    assert flight["first_flight_stabilization_s"] == pytest.approx(0.41, abs=0.02)
    assert flight["last_flight_stabilization_s"] == pytest.approx(4.01, abs=0.02)


def test_flight_reference_uses_a_pad_consistent_accelerometer_offset():
    """The vertical reference and the drag both rest on the axial accelerometer.

    On the pad it reads gravity along the nose, and the raw GNSS Doppler puts
    its offset in the coast at -0.03 +/- 0.03 m/s^2.  An earlier -0.12 raised
    the reference apogee by 1.4 m and hid a sixth of the drag.
    """
    fs = load_flight_states()
    pad = fs[fs.t < -0.03]
    nose_up = quat_to_dcm(quat_ned_frd_to_enu_flu(pad_quat_ned_frd()))[2, 0]
    assert pad.fx.mean() == pytest.approx(9.80 * nose_up, abs=0.02)
    assert -0.06 <= sc.ACCEL_X_BIAS_MPS2 <= 0.0


def test_pad_attitude_is_the_logged_one():
    # 86.5 deg elevation, leaning north; body x is the nose in both frames.
    nose_enu = quat_to_dcm(quat_ned_frd_to_enu_flu(pad_quat_ned_frd()))[:, 0]
    assert np.degrees(np.arcsin(nose_enu[2])) == pytest.approx(86.5, abs=0.3)
    assert nose_enu[1] > 0.05          # north
    assert abs(nose_enu[0]) < 0.02     # hardly any east


def test_config_pins_the_flight_control_settings():
    cfg = make_config()
    assert cfg.flight_stabilization_enabled is True
    assert cfg.flight_stabilization_mode == "station_keep"
    assert cfg.flight_stabilization_use_launch_origin is True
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
    assert cfg.duration == pytest.approx(6.0)
    # As flown: the logged pad attitude, the rail, and a settled EKF at ignition.
    assert cfg.initial_quat_ned_frd == pytest.approx(tuple(pad_quat_ned_frd()))
    assert cfg.rail_length_m == pytest.approx(2.0)
    assert cfg.pad_time == pytest.approx(5.0)


def test_flight_wind_is_from_the_east():
    cfg = make_config()
    assert cfg.wind_profile is not None
    for alt, speed, from_deg in cfg.wind_profile:
        assert 4.0 < speed < 11.0, (alt, speed)
        assert 70.0 < from_deg < 110.0, (alt, from_deg)
    # Blowing toward the west at every height the flight reached.
    cal = load_calibration()
    for alt in (5.0, 40.0, 120.0):
        assert cal.wind_enu(alt)[0] < -4.0

    assert make_config(wind="none").wind_profile is None
    const = make_config(wind_speed=6.0, wind_from_deg=270.0).wind_profile
    assert all(row[1] == pytest.approx(6.0) and row[2] == pytest.approx(270.0) for row in const)


def test_build_rocket_keeps_the_profile_control_signs():
    """The profile's positive Kt/Kf are the flown sign convention.

    Flight gyro: a positive yaw command turned the nose toward +y (FRD) and a
    positive pitch command toward +z, which is what the unflipped profile
    does through the simulator's fin mapping.  An earlier version of this
    scenario negated the yaw terms; that closed the yaw loop with positive
    feedback.
    """
    base = to_rocket_definition(load_profile(PROFILE_PATH), "F67W", use_control_aero=True)
    cal = load_calibration()
    nominal = build_rocket(1.0)
    arm = sc.control_arm_asflown()
    for axis in ("pitch", "yaw"):
        force = getattr(base.cruciform_fins, f"Kf_{axis}")
        assert force > 0.0 and getattr(base.cruciform_fins, f"Kt_{axis}") > 0.0
        # The force is the profile's (the CFD's); the moment is that force at
        # the CFD's station about the centre of gravity of the vehicle flown.
        assert getattr(nominal.cruciform_fins, f"Kf_{axis}") == pytest.approx(
            cal.control_scale * force)
        assert getattr(nominal.cruciform_fins, f"Kt_{axis}") == pytest.approx(
            cal.control_scale * cal.control_arm_scale * force * arm)

    half = build_rocket(0.5)
    assert half.cruciform_fins.Kf_pitch == pytest.approx(0.5 * nominal.cruciform_fins.Kf_pitch)
    assert half.cruciform_fins.Kt_yaw == pytest.approx(0.5 * nominal.cruciform_fins.Kt_yaw)

    # On the profile's own airframe, uncalibrated, nothing is changed.
    raw = build_rocket(1.0, calibration=Calibration(airframe="profile"), thrust="catalog")
    assert raw.cruciform_fins.Kt_yaw == pytest.approx(base.cruciform_fins.Kt_yaw)
    assert raw.CNa_total == pytest.approx(base.CNa_total)
    assert raw.body_length == pytest.approx(base.body_length)
    assert _impulse(raw.motor) == pytest.approx(_impulse(base.motor))
    with pytest.raises(ValueError):
        build_rocket(calibration=Calibration(airframe="openrocket"))


def test_profile_control_aero_is_the_whole_vehicle_cfd():
    """The profile's tab coefficients are the CFD force on the WHOLE vehicle.

    A deflected tab is a flap: most of the force it makes is on the fin ahead
    of it, not on the tab.  The profile used to carry the tab surface's force
    alone, which is under half of it.
    """
    cfd = sc.load_cfd_summary()
    profile = load_profile(PROFILE_PATH)
    lin = profile["aerodynamics"]["computed"]["linearized"]
    fins = to_rocket_definition(profile, "F67W", use_control_aero=True).cruciform_fins
    assert fins.V_ref == pytest.approx(cfd["sim"]["V_ref_mps"])
    assert fins.Kf_pitch == pytest.approx(cfd["sim"]["Kf_N_per_deg"], rel=1e-5)
    assert fins.Kt_pitch == pytest.approx(cfd["sim"]["profile_Kt_Nm_per_deg"], rel=1e-5)
    assert fins.Kt_roll == pytest.approx(cfd["sim"]["Kt_roll_Nm_per_deg"], rel=1e-5)

    assert cfd["whole_over_tab_only_force"] > 2.0
    assert (lin["tail.tab_surface_only"]["C3c_N_per_rad"]
            < 0.6 * lin["tail.tab"]["C3c_N_per_rad"])
    # The whole-vehicle force acts on the fin can, ahead of the tab's own.
    geo, whole, tab = cfd["geometry_cfd"], cfd["whole_vehicle_per_tab"], cfd["tab_surface_only"]
    assert geo["fin_z_m"][0] < whole["cp_z_cfd_m"] < tab["cp_z_cfd_m"] < geo["tab_z_m"][1]
    assert whole["profile_arm_m"] == pytest.approx(fins.Kt_pitch / fins.Kf_pitch, rel=1e-4)
    assert whole["cp_from_nose_m"] == pytest.approx(whole["cp_z_cfd_m"] - geo["nose_tip_z_m"])
    # A healthy zero-deflection run has next to no side force of its own.
    assert np.abs(cfd["zero_deflection_asymmetry"]["side_force_N"]).max() < 0.1 * 10.0 * whole["force_N_per_deg"]


def test_asflown_airframe_is_the_fusion_stack():
    """The scenario flies the vehicle that flew, not the shorter OpenRocket model."""
    af = sc.load_asflown_airframe()
    cfd = sc.load_cfd_summary()
    geo = af["geometry"]
    cfd_geo = cfd["geometry_cfd"]
    # Same model as the CFD mesh: overall length and where the tabs are.
    assert geo["body_length_m"] == pytest.approx(
        cfd_geo["tail_end_z_m"] - cfd_geo["nose_tip_z_m"], abs=0.002)
    assert geo["tab_le_from_nose_m"] == pytest.approx(
        cfd_geo["tab_z_m"][0] - cfd_geo["nose_tip_z_m"], abs=0.002)

    # The stored totals are the component table's.
    for when, propellant in (("launch", af["motor"]["propellant_kg"]), ("burnout", 0.0)):
        rows = [(r["mass_kg"], r["cg_from_nose_m"], r["k2_transverse_m2"]) for r in af["components"]]
        mid = af["motor"]["cg_from_nose_m"]
        case = af["motor"]["total_kg"] - af["motor"]["propellant_kg"]
        k2 = (af["motor"]["length_cm"] / 100.0) ** 2 / 12.0
        rows += [(case, mid, k2), (propellant, mid, 0.6 * k2)]
        mass = sum(m for m, _, _ in rows)
        cg = sum(m * x for m, x, _ in rows) / mass
        inertia = sum(m * (k + (x - cg) ** 2) for m, x, k in rows)
        stored = af["mass"][when]
        assert stored["total_mass_kg"] == pytest.approx(mass, abs=1e-4)
        assert stored["cg_from_nose_m"] == pytest.approx(cg, abs=1e-4)
        assert stored["I_transverse_kg_m2"] == pytest.approx(inertia, abs=1e-4)

    rd = build_rocket(calibration=Calibration())
    short = build_rocket(calibration=Calibration(airframe="profile"))
    assert rd.body_length == pytest.approx(1.1465, abs=0.001)
    assert short.body_length == pytest.approx(0.835, abs=0.001)
    assert rd.total_mass_launch == pytest.approx(af["mass"]["launch"]["total_mass_kg"])
    assert rd.I_transverse_launch == pytest.approx(af["mass"]["launch"]["I_transverse_kg_m2"])
    assert rd.I_transverse_launch > 1.8 * short.I_transverse_launch
    # Barrowman on this shape: the same fins and nose, a longer lever.
    assert rd.CNa_total == pytest.approx(short.CNa_total, rel=0.05)
    margin = (rd.cp_from_nose - rd.cg_from_nose) / rd.body_diameter
    assert 3.0 < margin < 4.5
    assert rd.C_pitch_damp > 2.0 * short.C_pitch_damp
    # The control moment is the CFD force at the CFD's station about this CG.
    arm = sc.control_arm_asflown(af, cfd)
    assert arm == pytest.approx(
        cfd["whole_vehicle_per_tab"]["cp_from_nose_m"]
        - 0.5 * (af["mass"]["launch"]["cg_from_nose_m"] + af["mass"]["burnout"]["cg_from_nose_m"]))
    assert 0.30 < arm < 0.42
    assert rd.cruciform_fins.Kf_pitch == pytest.approx(short.cruciform_fins.Kf_pitch)
    assert rd.cruciform_fins.Kt_pitch == pytest.approx(rd.cruciform_fins.Kf_pitch * arm)
    assert rd.cruciform_fins.Kt_roll == pytest.approx(short.cruciform_fins.Kt_roll)


def test_calibration_holds_the_cfd_control_and_finds_the_measured_wind():
    """Nothing about the control force is fitted, and the wind checks it.

    The attitude history alone cannot separate control force from wind.  With
    the control force held at the CFD's, the wind the fit needs - which it is
    not given - is the wind the flight measured under its parachute a few
    seconds later, and Barrowman's normal force needs little correction.
    """
    cal = load_calibration()
    data = json.loads(CALIBRATION_PATH.read_text())
    assert cal.airframe == "asflown"
    assert cal.control_scale == 1.0 and cal.control_arm_scale == 1.0
    assert data["held"]["control_scale"] == 1.0
    assert cal.cna_scale == pytest.approx(1.0, abs=0.15)
    assert abs(cal.cp_shift_m) < 0.02

    drift = data["parachute_drift"]
    assert drift["used_in_fit"] is False
    assert len(drift["rows"]) == 3
    for row in drift["rows"]:
        assert cal.wind_enu(row["alt_m"])[0] == pytest.approx(row["east_mps"], abs=1.0)

    # Drag: none from angle of attack, some from each deflected tab.
    assert cal.induced_drag_scale == 0.0
    assert 1e-4 < cal.tab_drag_per_deg2 < 6e-4
    rd = build_rocket()
    assert rd.tab_drag_per_deg2 == pytest.approx(cal.tab_drag_per_deg2)
    assert rd.induced_drag_scale == 0.0
    # An uncalibrated build keeps the 6-DOF's defaults.
    raw = build_rocket(calibration=Calibration())
    assert raw.tab_drag_per_deg2 == 0.0 and raw.induced_drag_scale == 1.0


def _impulse(motor) -> float:
    t = np.asarray(motor.thrust_times, float)
    f = np.asarray(motor.thrust_forces, float)
    return float(np.sum(0.5 * (f[1:] + f[:-1]) * np.diff(t)))


def test_asflown_thrust_is_close_to_the_catalog_motor():
    asflown = build_rocket(1.0).motor
    catalog = build_rocket(1.0, thrust="catalog").motor
    assert asflown.burn_time == pytest.approx(0.88, abs=0.03)
    # Thrust is the boost's axial accelerometer times the estimated mass; that
    # it comes out as an F67W's impulse is the check on the mass.
    assert _impulse(asflown) == pytest.approx(_impulse(catalog), rel=0.04)
    short = build_rocket(1.0, calibration=Calibration(airframe="profile", cd_scale=0.37)).motor
    assert _impulse(short) < 0.96 * _impulse(catalog)


def test_open_loop_replay_leaves_the_rail_like_the_flight():
    replay = replay_open_loop(duration=0.6)
    assert len(replay) == 300
    assert {"tilt_e_deg", "tilt_n_deg", "q_dps", "r_dps", "fx", "e_m", "n_m", "u_m",
            "e_vel", "n_vel", "u_vel", "on_rail"} <= set(replay.columns)
    assert np.isfinite(replay.to_numpy(float)).all()

    on_rail = replay[replay.on_rail > 0.5]
    exit_t = float(replay.t[replay.on_rail < 0.5].min())
    assert exit_t == pytest.approx(0.29, abs=0.03)       # flight: ~0.29 s
    # No rotation and no sideways motion until the buttons are off the rail.
    assert on_rail.tilt_deg.max() - on_rail.tilt_deg.min() < 1e-6
    assert np.abs(on_rail[["q_dps", "r_dps"]].to_numpy()).max() < 1e-9
    # The east wind then weathercocks the nose toward the east.
    assert replay.tilt_e_deg.iloc[-1] > 5.0


def test_open_loop_replay_tracks_the_flight():
    diff = compare_to_flight(replay_open_loop(duration=sc.COMPARE_T1 + 0.02))
    assert diff["tilt_e_deg_rms"] < 2.5
    assert diff["tilt_n_deg_rms"] < 4.0
    assert diff["e_m_rms"] < 0.5
    assert diff["n_m_rms"] < 0.7
    assert diff["u_m_rms"] < 1.0
    assert diff["e_vel_rms"] < 0.5
    assert diff["n_vel_rms"] < 0.6


def test_closed_loop_reproduces_the_flight():
    """Control on: the simulated flight steers through the whole climb like the real one."""
    from tinkerrocket_sim.simulation.closed_loop_sim import run_closed_loop

    result = run_closed_loop(build_rocket(1.0), make_config())
    summary = sc.closed_loop_summary(result)
    flight = flight_summary()

    assert summary["apogee_m"] == pytest.approx(flight["apogee_m"], abs=3.0)
    assert summary["max_speed_mps"] == pytest.approx(flight["max_speed_mps"], abs=1.5)
    # Steering starts and stops on the same speed gates, and never trips the tilt latch.
    assert summary["first_flight_stabilization_s"] == pytest.approx(0.41, abs=0.08)
    assert summary["last_flight_stabilization_s"] == pytest.approx(4.01, abs=0.25)
    assert summary["max_lateral_offset_m"] == pytest.approx(flight["max_lateral_offset_m"], abs=0.6)
    assert summary["tilt_max_deg"] == pytest.approx(flight["tilt_max_deg"], abs=4.0)

    diff = summary["vs_flight"]
    assert diff["tilt_e_deg_rms"] < 2.5
    assert diff["tilt_n_deg_rms"] < 4.5
    assert diff["e_m_rms"] < 0.7
    assert diff["n_m_rms"] < 0.9
    assert diff["e_vel_rms"] < 0.6
    assert diff["n_vel_rms"] < 0.8
