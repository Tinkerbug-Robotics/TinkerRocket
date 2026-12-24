"""Dynamic-pressure (qbar) scaling for the guided acceleration->fin map.

The control fins make normal force proportional to dynamic pressure, so a
constant acceleration command needs a fin deflection proportional to 1/qbar.
The guided path's current map is a fixed deg/(m/s^2).  This helper gives the
scaling factor to apply to a reference map:

    scale = q_ref / q = (rho_ref / rho) * (V_ref / V)^2

using the local air density so altitude is included.  It is deliberately a
pure function and is only used when the simulator's qbar option is enabled.
"""
from __future__ import annotations


RHO_REF = 1.225


def qbar_accel_to_fin_scale(speed_mps: float, air_density_kg_m3: float,
                            v_ref_mps: float, *,
                            v_min_mps: float = 0.0,
                            max_scale: float = 4.0,
                            rho_ref: float = RHO_REF) -> float:
    """Return q_ref/q, clamped to [0, max_scale].

    ``v_min_mps`` floors the speed used in q (a low-speed gain cap); a
    non-positive air density or speed returns max_scale.  ``max_scale`` caps
    the low-speed increase; the caller may still need to clamp the resulting
    fin deflection against max_fin.
    """
    v = max(float(speed_mps), float(v_min_mps))
    if v <= 0.0 or air_density_kg_m3 <= 0.0 or v_ref_mps <= 0.0:
        return float(max_scale)
    q = 0.5 * float(air_density_kg_m3) * v * v
    q_ref = 0.5 * float(rho_ref) * float(v_ref_mps) ** 2
    if q <= 0.0:
        return float(max_scale)
    return float(min(max_scale, q_ref / q))


def effective_accel_limit_mps2(max_accel_mps2: float,
                               max_fin_deg: float,
                               accel_to_fin_deg: float) -> float:
    """Acceleration command ceiling from the current fin authority.

    With an accel->fin map ``k`` (deg per m/s^2), the largest acceleration the
    fin travel can represent is ``max_fin / k``.  The flight-stabilization command is
    additionally capped by the configured ``max_accel``.  Both the map k and
    this ceiling are qbar-dependent when the 1/qbar schedule is enabled; the
    physical fin limit itself stays fixed.
    """
    if accel_to_fin_deg <= 0.0:
        return float(max_accel_mps2)
    return float(min(float(max_accel_mps2), float(max_fin_deg) / float(accel_to_fin_deg)))
