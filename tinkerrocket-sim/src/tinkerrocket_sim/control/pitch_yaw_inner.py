"""Simulation-only pitch/yaw inner law (3-state attitude/rate/lateral-velocity).

This is a design/validation helper, not flight-controller code. It maps an
inertial lateral acceleration command to a desired body tilt and feeds a
3-state inner loop. It is used by closed_loop_sim only when
SimConfig.pn_inner_mode == "3state".
"""
from __future__ import annotations
import math
import numpy as np

from ..physics.sixdof import quat_to_dcm


# LQR gains for the full-stack thrusting plant, same Q/R at each speed.
# Used to schedule the 3-state inner loop with airspeed.
_YAW_GAIN_TABLE = (
    (15.0, 20.487, 219.163, 57.430),
    (20.0, 14.055, 110.358, 29.131),
    (25.0, 10.155, 60.842, 16.430),
    (30.0, 7.572, 36.283, 10.053),
    (35.0, 5.786, 23.236, 6.614),
    (50.0, 2.962, 8.551, 2.799),
    (70.0, 1.696, 3.727, 1.801),
    (95.0, 1.243, 2.239, 1.666),
)


_GAIN_TABLE = (
    (15.0, -23.97220265337666, 256.38879870492957, 67.19280187364339),
    (20.0, -17.39217258047106, 136.43516935435153, 36.01890236954218),
    (25.0, -13.361439859074764, 79.86730999803149, 21.552929183796014),
    (30.0, -10.615776733046058, 50.65841703968035, 13.978367758022355),
    (35.0, -8.62136151337122, 34.459308187470405, 9.67812018256199),
    (50.0, -5.018351843150009, 14.837617140488558, 4.3452295204955504),
    (70.0, -2.818904406854382, 7.453481900753484, 2.457705428438716),
    (95.0, -1.7233422310690085, 4.621421022185145, 1.907770513955372),
)


def gains_at_speed(v: float):
    """Linear schedule, clamped at the table ends."""
    v = max(_GAIN_TABLE[0][0], min(_GAIN_TABLE[-1][0], float(v)))
    for (v0, *k0), (v1, *k1) in zip(_GAIN_TABLE, _GAIN_TABLE[1:]):
        if v <= v1:
            f = (v - v0) / (v1 - v0) if v1 > v0 else 0.0
            return tuple(a + f * (b - a) for a, b in zip(k0, k1))
    return _GAIN_TABLE[-1][1:]



def yaw_gains_at_speed(v: float):
    """Yaw-specific LQR schedule (same Q/R, corrected yaw plant)."""
    v = max(_YAW_GAIN_TABLE[0][0], min(_YAW_GAIN_TABLE[-1][0], float(v)))
    for (v0, *k0), (v1, *k1) in zip(_YAW_GAIN_TABLE, _YAW_GAIN_TABLE[1:]):
        if v <= v1:
            f = (v - v0) / (v1 - v0) if v1 > v0 else 0.0
            return tuple(a + f * (b - a) for a, b in zip(k0, k1))
    return _YAW_GAIN_TABLE[-1][1:]


def inner_3state(a_cmd_body, quat_ned, vel_ned, omega_body, thrust, mass,
                 qbar, cna_total, ref_area, kf_per_deg_vref, v_ref,
                 trim_gain_deg_per_rad, k_v, k_theta, k_q,
                 k_v_yaw=None, k_phi_yaw=None, k_r_yaw=None):
    """Return (pitch_fin_deg, yaw_fin_deg, debug dict).

    a_cmd_body is FRD [fwd, right, down] inertial acceleration command.
    quat_ned is body-to-NED scalar-first. vel_ned is NED. omega_body is FRD
    rad/s. The inner-loop gains are the LQR gains K3=[k_v,k_theta,k_q] at the
    design point.
    """
    R = quat_to_dcm(np.asarray(quat_ned, float))
    # World-up vector in body FRD. At vertical: [1,0,0].
    up_body = R.T @ np.array([0.0, 0.0, -1.0])
    theta = -math.asin(max(-1.0, min(1.0, float(up_body[2]))))
    phi = -math.asin(max(-1.0, min(1.0, float(up_body[1]))))
    v_body = R.T @ np.asarray(vel_ned, float)
    v_down, v_right = float(v_body[2]), float(v_body[1])
    q, r = float(omega_body[1]), float(omega_body[2])

    t_over_m = thrust / mass if mass > 0 else 0.0
    c3_over_m = qbar * ref_area * cna_total / mass if mass > 0 else 0.0
    # Direct control normal force per degree at the current speed.
    speed = math.sqrt(float(np.dot(vel_ned, vel_ned)))
    d_per_deg = kf_per_deg_vref * (speed / v_ref) ** 2 / mass if mass > 0 else 0.0
    # Static aero + thrust attitude effect minus the trim fin's own force.
    effective = (thrust + qbar * ref_area * cna_total) / mass - d_per_deg * trim_gain_deg_per_rad if mass > 0 else 0.0
    if not math.isfinite(effective) or abs(effective) < 1e-3:
        effective = 1.0 if effective >= 0 else -1.0

    theta_cmd = max(-0.5, min(0.5, -float(a_cmd_body[2]) / effective))
    phi_cmd = max(-0.5, min(0.5, -float(a_cmd_body[1]) / effective))

    pitch_fin = (trim_gain_deg_per_rad * theta_cmd
                 + k_theta * (theta_cmd - theta) - k_q * q - k_v * v_down)
    kv_y = k_v if k_v_yaw is None else k_v_yaw
    kp_y = k_theta if k_phi_yaw is None else k_phi_yaw
    kr_y = k_q if k_r_yaw is None else k_r_yaw
    yaw_fin = (trim_gain_deg_per_rad * phi_cmd
               + kp_y * (phi_cmd - phi) - kr_y * r - kv_y * v_right)
    return (pitch_fin, yaw_fin,
            dict(theta=theta, phi=phi, theta_cmd=theta_cmd, phi_cmd=phi_cmd,
                 v_down=v_down, v_right=v_right, q=q, r=r,
                 effective=effective, d_per_deg=d_per_deg))
