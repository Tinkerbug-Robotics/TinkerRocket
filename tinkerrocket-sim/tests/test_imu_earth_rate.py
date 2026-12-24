"""The Earth's rotation on the simulated IMU (#1529).

The 6-DOF integrates its trajectory in the launch site's ENU frame as if that
frame did not turn. A real IMU on the same trajectory also reads the Earth's
turning: the gyro the Earth's rate, the accelerometer the Coriolis force that
holds the path straight over the turning ground. The flight computer's raw
filter takes both off (TR_RawGnssEKF earth_rate), so a sim IMU without them
reads 15 deg/h and 0.146 m/s^2 per km/s less than the filter expects.
"""
import math

import numpy as np
import pytest

from tinkerrocket_sim.physics.sixdof import quat_to_dcm
from tinkerrocket_sim.sensors.imu_model import IMUModel, OMEGA_EARTH, earth_rate_enu
from tinkerrocket_sim.simulation.closed_loop_sim import SimConfig, run_closed_loop
from tinkerrocket_sim.simulation.scenarios import build_rollypolly_iii

Q_LEVEL = np.array([1.0, 0.0, 0.0, 0.0])   # body = ENU
G = 9.807


def _clean_imu(**kw):
    return IMUModel(accel_noise_sigma=0.0, gyro_noise_sigma=0.0,
                    accel_bias_sigma=0.0, gyro_bias_sigma=0.0, seed=0, **kw)


def _read(m):
    return (np.array([m['acc_x'], m['acc_y'], m['acc_z']]),
            np.radians([m['gyro_x'], m['gyro_y'], m['gyro_z']]))


def test_off_unless_a_latitude_is_given():
    acc, gyr = _read(_clean_imu().measure(np.zeros(3), np.zeros(3), Q_LEVEL, dt=1e-3,
                                          vel_enu=np.array([0.0, 0.0, 1000.0])))
    assert np.allclose(gyr, 0.0, atol=1e-12)
    assert np.allclose(acc, [0.0, 0.0, G], atol=1e-12)


def test_a_still_imu_reads_the_earths_rate():
    # level at 38 deg N: north Omega cos(lat), up Omega sin(lat), 11.85 and 9.26 deg/h
    acc, gyr = _read(_clean_imu(earth_rate_lat_deg=38.0).measure(np.zeros(3), np.zeros(3), Q_LEVEL, dt=1e-3))
    lat = math.radians(38.0)
    assert gyr == pytest.approx([0.0, OMEGA_EARTH * math.cos(lat), OMEGA_EARTH * math.sin(lat)], abs=1e-12)
    assert acc == pytest.approx([0.0, 0.0, G], abs=1e-12)        # at rest: no Coriolis


def test_the_earths_rate_turns_with_the_body():
    # any attitude: the gyro reads the ENU rate turned into the body, its length Omega
    q = np.array([0.6, -0.3, 0.5, 0.4])
    q /= np.linalg.norm(q)
    _, gyr = _read(_clean_imu(earth_rate_lat_deg=-45.0).measure(np.zeros(3), np.zeros(3), q, dt=1e-3))
    assert gyr == pytest.approx(quat_to_dcm(q).T @ earth_rate_enu(-45.0), abs=1e-12)
    assert np.linalg.norm(gyr) == pytest.approx(OMEGA_EARTH, rel=1e-9)


def test_a_climb_reads_the_coriolis_force():
    # 1 km/s straight up on the equator: the path held over the turning ground takes
    # 2 Omega v = 0.146 m/s^2 east
    acc, _ = _read(_clean_imu(earth_rate_lat_deg=0.0).measure(np.zeros(3), np.zeros(3), Q_LEVEL, dt=1e-3,
                                                              vel_enu=np.array([0.0, 0.0, 1000.0])))
    assert acc == pytest.approx([2.0 * OMEGA_EARTH * 1000.0, 0.0, G], abs=1e-9)
    assert acc[0] == pytest.approx(0.14584, abs=1e-5)


def test_the_earths_rate_goes_through_the_mounting_rotation():
    # the sensor's axes, rotated 90 deg about z: the Earth's rate is a true body rate, so it turns with them
    a = _clean_imu(earth_rate_lat_deg=38.0)
    b = _clean_imu(earth_rate_lat_deg=38.0, mounting_rotation_deg=(0.0, 0.0, 90.0))
    _, ga = _read(a.measure(np.zeros(3), np.zeros(3), Q_LEVEL, dt=1e-3))
    _, gb = _read(b.measure(np.zeros(3), np.zeros(3), Q_LEVEL, dt=1e-3))
    assert gb == pytest.approx(b.R_mount @ ga, abs=1e-12)


def _pad(**overrides):
    cfg = dict(pad_time=2.0, duration=0.5, physics_dt=1e-3, control_enabled=False, flight_stabilization_enabled=False,
               enable_mag_updates=False, pad_heading_deg=0.0, perfect_imu=True, sensor_seed=0)
    cfg.update(overrides)
    df = run_closed_loop(build_rollypolly_iii(), SimConfig(**cfg)).df
    return df[df["time"] < -0.1]


def test_the_closed_loop_sim_has_it_by_default():
    assert SimConfig().imu_earth_rate
    on, off = _pad(), _pad(imu_earth_rate=False)
    w_on = np.radians(on[["imu_gyro_x", "imu_gyro_y", "imu_gyro_z"]].to_numpy(float))
    w_off = np.radians(off[["imu_gyro_x", "imu_gyro_y", "imu_gyro_z"]].to_numpy(float))
    assert np.abs(w_off).max() < 1e-12
    # a perfect IMU on the pad reads the Earth's rate alone
    assert np.linalg.norm(w_on, axis=1) == pytest.approx(OMEGA_EARTH, rel=1e-6)
