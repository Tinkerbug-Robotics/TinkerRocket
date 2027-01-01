"""Rate damping and boost tilt hold for the guided pitch/yaw fins.

Simulation-only.  Selected with ``SimConfig.pn_inner_mode = "rate_tilt"``; the
flown law is ``"direct"``.

The flown station-keep law maps the commanded lateral acceleration straight to
a fin angle, so it sees position and velocity but neither attitude nor body
rate.  This law keeps that command and adds two terms per axis:

    fin = direct map  -  k_rate * (q_ref / q) * tilt rate  -  k_tilt * tilt

* **Rate damping** acts for as long as the vehicle steers.  Fin moment grows
  with dynamic pressure, so the gain is scaled by ``q_ref / q`` to add about
  the same damping at every speed.
* **Tilt hold** acts only while the motor burns, when a few degrees of tilt
  into the wind turn thrust into sideways velocity.  In the coast it is off: a
  stable vehicle has to lean into the wind to fly straight up, and holding it
  to vertical would make it drift.  Above ``tilt_fall_speed_mps`` its gain
  falls with dynamic pressure, as the direct map's does when scheduled.

Signs, body FRD.  Tilt and tilt rate are positive when the nose leans or turns
toward +z (pitch axis) or +y (yaw axis), which is where a positive pitch or yaw
fin command turns it.  A positive FRD pitch rate q turns the nose toward -z, so
the pitch tilt rate is -q; the yaw tilt rate is +r.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from ..physics.qbar_schedule import qbar_accel_to_fin_scale


@dataclass(frozen=True)
class RateTiltGains:
    rate_deg_per_rps: float = 10.0        # fin deg per rad/s, at v_ref
    boost_tilt_deg_per_rad: float = 60.0  # fin deg per rad, motor burning
    v_ref_mps: float = 35.0
    v_min_mps: float = 15.0
    max_scale: float = 4.0
    tilt_fall_speed_mps: float = 0.0      # the tilt hold falls with 1/q above this speed; 0 = fixed


class BurnoutLatch:
    """The flight computer's burnout test: axial accelerometer negative for 50 ms.

    Before launch it is not armed, so the pad cannot latch it (there the
    accelerometer reads +1 g anyway).
    """

    def __init__(self, hold_s: float = 0.05):
        self.hold_s = float(hold_s)
        self._negative_s = 0.0
        self.burnout = False

    def update(self, axial_accel_mps2: float, dt: float) -> bool:
        if not self.burnout:
            self._negative_s = self._negative_s + dt if axial_accel_mps2 < 0.0 else 0.0
            self.burnout = self._negative_s >= self.hold_s
        return self.burnout


def body_tilt_rad(quat_ned) -> tuple[float, float]:
    """Nose tilt from vertical toward body +z and +y (rad), body FRD -> NED quaternion."""
    q0, q1, q2, q3 = (float(v) for v in quat_ned)
    # World down expressed in the body frame: its y and z components are the
    # sines of the lean toward +y and +z when the nose is up.
    down_y = 2.0 * (q2 * q3 + q0 * q1)
    down_z = 1.0 - 2.0 * (q1 * q1 + q2 * q2)
    return (math.asin(max(-1.0, min(1.0, down_z))),
            math.asin(max(-1.0, min(1.0, down_y))))


def rate_tilt_fins(pitch_fin_deg: float, yaw_fin_deg: float, quat_ned, omega_frd,
                   speed_mps: float, air_density_kg_m3: float, thrusting: bool,
                   gains: RateTiltGains = RateTiltGains()) -> tuple[float, float]:
    """Add rate damping and the boost tilt hold to the direct map's fin commands.

    ``omega_frd`` is the body rate (p, q, r) in rad/s.  The result is not
    clamped; the mixer's per-fin limit applies as for the flown law.
    """
    k_rate = gains.rate_deg_per_rps * qbar_accel_to_fin_scale(
        speed_mps, air_density_kg_m3, gains.v_ref_mps,
        v_min_mps=gains.v_min_mps, max_scale=gains.max_scale)
    k_tilt = gains.boost_tilt_deg_per_rad if thrusting else 0.0
    if gains.tilt_fall_speed_mps > 0.0:
        k_tilt *= qbar_accel_to_fin_scale(speed_mps, air_density_kg_m3,
                                          gains.tilt_fall_speed_mps, max_scale=1.0)
    tilt_z, tilt_y = body_tilt_rad(quat_ned)
    pitch_rate, yaw_rate = -float(omega_frd[1]), float(omega_frd[2])
    return (pitch_fin_deg - k_rate * pitch_rate - k_tilt * tilt_z,
            yaw_fin_deg - k_rate * yaw_rate - k_tilt * tilt_y)
