"""Common loader for high-rate system-ID work from a flight log.

Uses FLIGHT_STABILIZATION_ID_MSG (0x77, 500 Hz on the normal 4k-dynamic configuration) when
present; otherwise reconstructs the same channels from the existing high-rate
streams (ISM6 gyro at 3840 Hz, NonSensor at 500 Hz, FlightStabilization at 250 Hz).  The
fallback is deliberately ground-relative: the vehicle has no air-data sensor or
wind estimate, so alpha/beta and qbar use the EKF ground velocity.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_REPO = _HERE.parent.parent
sys.path.insert(0, str(_REPO / "Data_Analysis"))
sys.path.insert(0, str(_REPO / "tinkerrocket-sim" / "src"))

from plot_flight_data_mini import parse_binary_file  # noqa: E402
from flight_report import config_report as crd  # noqa: E402
from flight_report.fin_mixer import _mix_terms  # noqa: E402


def quat_dcm(q0, q1, q2, q3):
    """Body-FRD to NED DCM terms, same convention as the FC."""
    return np.array([
        1 - 2 * (q2 * q2 + q3 * q3), 2 * (q1 * q2 + q0 * q3), 2 * (q1 * q3 - q0 * q2),
        2 * (q1 * q2 - q0 * q3), 1 - 2 * (q1 * q1 + q3 * q3), 2 * (q2 * q3 + q0 * q1),
        2 * (q1 * q3 + q0 * q2), 2 * (q2 * q3 - q0 * q1), 1 - 2 * (q1 * q1 + q2 * q2),
    ], dtype=float)


def _vec(records, key):
    return np.array([r[key] for r in records], dtype=float)


def _interp(t_src, y_src, t):
    if len(t_src) == 0:
        return np.zeros_like(t)
    return np.interp(t, t_src, y_src)


def _launch_time(ns):
    for r in ns:
        if r.get("launch"):
            return float(r["time_us"]) / 1e6
    return float(ns[0]["time_us"]) / 1e6 if ns else 0.0


def _solve_pitch_yaw_roll(fin_cmd, azimuth, reverse_mask, roll_reverse_mask):
    """Invert the 4-fin mixer from final per-fin commands, skipping clamps.

    Returns (pitch, yaw, roll) arrays in degrees, NaN where the mix is
    underdetermined by a clamped sample (the caller can drop those rows).
    """
    pm, ym, rm = _mix_terms(azimuth, reverse_mask, roll_reverse_mask)
    A = np.column_stack([pm, ym, rm])  # 4 x 3
    d = np.asarray(fin_cmd, dtype=float)  # N x 4
    if d.ndim != 2 or d.shape[1] != 4 or d.shape[0] == 0:
        return None
    # A @ x = d.T, one least-squares solve for all rows at once.
    sol, *_ = np.linalg.lstsq(A, d.T, rcond=None)  # 3 x N
    return sol[0], sol[1], sol[2]


def load_id_channels(bin_path):
    """Return a dict of time-aligned high-rate channels from one .bin flight.

    Time is seconds relative to launch.  The returned arrays include qbar, V,
    alpha/beta, body rates p/q/r, roll and pitch/yaw commands, final per-fin
    command and pulse when the ID record exists, plus the ID flags when present.
    """
    recs, _stats, config = parse_binary_file(str(bin_path))
    ns = recs.get("NonSensor") or []
    imu = recs.get("ISM6HG256") or []
    flight_stabilization = recs.get("FlightStabilization") or []
    id_recs = recs.get("FlightStabilizationID") or []
    if not ns:
        raise ValueError("flight has no NonSensor records")

    t_abs_launch = _launch_time(ns)
    ns_t = _vec(ns, "time_us") / 1e6
    e_vel, n_vel, u_vel = (_vec(ns, k) for k in ("e_vel", "n_vel", "u_vel"))
    speed = np.sqrt(e_vel ** 2 + n_vel ** 2 + u_vel ** 2)
    alt = _vec(ns, "u_pos")
    q0, q1, q2, q3 = (_vec(ns, k) for k in ("q0", "q1", "q2", "q3"))
    roll_cmd = _vec(ns, "roll_cmd")
    u_pos = _vec(ns, "u_pos")
    # EKF body velocity / ground-relative alpha and beta.
    R = quat_dcm(q0, q1, q2, q3)  # 9 x N
    vn, ve, vd = n_vel, e_vel, -u_vel
    v_fwd = R[0] * vn + R[1] * ve + R[2] * vd
    v_right = R[3] * vn + R[4] * ve + R[5] * vd
    v_down = R[6] * vn + R[7] * ve + R[8] * vd
    alpha_ns = np.degrees(np.arctan2(v_down, v_fwd))
    beta_ns = np.degrees(np.arctan2(v_right, np.sqrt(v_fwd ** 2 + v_down ** 2)))

    if imu:
        imu_t = _vec(imu, "time_us") / 1e6
        # SensorConverter outputs robot FLU; the EKF flips Y/Z to FRD.
        p_imu = _vec(imu, "gyro_x")
        q_imu = -_vec(imu, "gyro_y")
        r_imu = -_vec(imu, "gyro_z")
    else:
        imu_t = np.array([])
        p_imu = q_imu = r_imu = np.array([])

    if id_recs:
        t_abs = _vec(id_recs, "time_us") / 1e6
        t = t_abs - t_abs_launch
        qbar = _vec(id_recs, "qbar_pa")
        v_total = _vec(id_recs, "v_total")
        alpha = _vec(id_recs, "alpha")
        beta = _vec(id_recs, "beta")
        p, q, r = (_vec(id_recs, k) for k in ("p", "q", "r"))
        roll_only = _vec(id_recs, "roll_only").astype(bool)
        active = _vec(id_recs, "active").astype(bool)
        flags = _vec(id_recs, "flags")
        fin_cmd = np.array([r["fin_cmd"] for r in id_recs], dtype=float)
        fin_pulse = np.array([r["fin_pulse_us"] for r in id_recs], dtype=float)
        accel_to_fin = _vec(id_recs, "accel_to_fin")
        law = _vec(id_recs, "law")
        target_e = _vec(id_recs, "target_e")
        target_n = _vec(id_recs, "target_n")
        # Pre-mix commands: use FlightStabilization where present; also retain final-command inversion.
        g_t = _vec(flight_stabilization, "time_us") / 1e6 if flight_stabilization else np.array([])
        pitch_g = _interp(g_t, _vec(flight_stabilization, "pitch_fin_cmd"), t_abs) if flight_stabilization else np.full_like(t, np.nan)
        yaw_g = _interp(g_t, _vec(flight_stabilization, "yaw_fin_cmd"), t_abs) if flight_stabilization else np.full_like(t, np.nan)
        # NonSensor roll command is the 500 Hz pre-mix roll channel.
        roll_g = _interp(ns_t, roll_cmd, t_abs)
        # Solve final commands when the launch layout snapshot is present.
        pitch_fins = yaw_fins = None
        frames = (config or {}).get("config_report_frames") or []
        if frames:
            try:
                cfg = crd.decode(frames[-1])
                azimuth = cfg["fin"]["azimuth_deg"]
                rev = int(cfg["fin"]["reverse_mask"])
                rrev = int(cfg["fin"]["roll_reverse_mask"])
                solved = _solve_pitch_yaw_roll(fin_cmd, azimuth, rev, rrev)
                if solved is not None:
                    pitch_fins, yaw_fins, _roll_fins = solved
                    # Mixer-clamped records cannot be inverted; mark them NaN.
                    # flags bits 4-7 are the mix clamp mask.
                    clamped = ((flags.astype(np.uint16) >> 4) & 0xF) != 0
                    pitch_fins[clamped] = np.nan
                    yaw_fins[clamped] = np.nan
            except Exception:
                pitch_fins = yaw_fins = None
        pitch_cmd = pitch_fins if pitch_fins is not None else pitch_g
        yaw_cmd = yaw_fins if yaw_fins is not None else yaw_g
        out = dict(
            time=t, time_abs=t_abs, qbar=qbar, speed=v_total, alpha=alpha, beta=beta,
            p=p, q=q, r=r, roll_cmd=roll_g, pitch_cmd=pitch_cmd, yaw_cmd=yaw_cmd,
            pitch_cmd_flight_stabilization=pitch_g, yaw_cmd_flight_stabilization=yaw_g,
            pitch_cmd_fins=pitch_fins, yaw_cmd_fins=yaw_fins,
            fin_cmd=fin_cmd, fin_pulse=fin_pulse, accel_to_fin=accel_to_fin,
            law=law, target_e=target_e, target_n=target_n,
            active=active, roll_only=roll_only, flags=flags, source="id",
        )
        return out

    # Fallback for logs before the ID record: use the existing high-rate streams.
    t = ns_t - t_abs_launch
    qbar = 0.5 * (1.225 * np.exp(-np.maximum(u_pos, 0.0) / 8500.0)) * speed ** 2
    p = _interp(imu_t, p_imu, ns_t)
    q = _interp(imu_t, q_imu, ns_t)
    r = _interp(imu_t, r_imu, ns_t)
    g_t = _vec(flight_stabilization, "time_us") / 1e6 if flight_stabilization else np.array([])
    pitch_g = _interp(g_t, _vec(flight_stabilization, "pitch_fin_cmd"), ns_t) if flight_stabilization else np.full_like(t, np.nan)
    yaw_g = _interp(g_t, _vec(flight_stabilization, "yaw_fin_cmd"), ns_t) if flight_stabilization else np.full_like(t, np.nan)
    if flight_stabilization:
        active = _interp(g_t, np.array([1.0 if x.get("active") else 0.0 for x in flight_stabilization]), ns_t) > 0.5
    else:
        active = np.zeros_like(t, dtype=bool)
    return dict(
        time=t, time_abs=ns_t, qbar=qbar, speed=speed, alpha=alpha_ns, beta=beta_ns,
        p=p, q=q, r=r, roll_cmd=roll_cmd, pitch_cmd=pitch_g, yaw_cmd=yaw_g,
        pitch_cmd_flight_stabilization=pitch_g, yaw_cmd_flight_stabilization=yaw_g,
        pitch_cmd_fins=None, yaw_cmd_fins=None,
        fin_cmd=None, fin_pulse=None, accel_to_fin=None,
        law=None, target_e=None, target_n=None,
        active=active, roll_only=np.zeros_like(active), flags=None, source="fallback",
    )
