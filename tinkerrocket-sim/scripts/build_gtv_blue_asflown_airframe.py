#!/usr/bin/env python3
"""Best estimate of the 67 mm GTV Blue as it flew on 2026-12-06.

    python3 scripts/build_gtv_blue_asflown_airframe.py            # write airframe_asflown.json
    python3 scripts/build_gtv_blue_asflown_airframe.py --dry-run  # print only

The vehicle did not survive the flight, so nothing here was weighed or
balanced.  What exists:

* **Shape and layout** - the Fusion assembly "Full Stack" (read 2026-12-24),
  which is also the geometry the full-stack CFD was meshed from: 1.1465 m nose
  tip to motor retainer, with a 0.60 m body tube.  The launch video, scaled by
  the logged climb, gives 1.07-1.20 m.  The vehicle profile's OpenRocket model
  is 0.835 m (a 0.30 m tube and a shorter nose) and is not the vehicle flown.
* **Where each part sits and how its mass is spread** - the Fusion bodies:
  volume, centroid and radius of gyration of each group (``CAD`` below).  The
  model's materials are placeholders (nearly everything is "Steel", 7.3 kg in
  all), so its masses are not used.
* **Masses** - the OpenRocket file's component masses where a component is the
  same part (nose, avionics section, fin can with fins), and volume x a
  realistic density for the parts in the tube, which the OpenRocket model
  lumps into a tube half as long.
* **A cross-check on the total** - the boost's axial accelerometer times this
  mass is the motor's thrust; its impulse should be an F67W's.

``airframe_asflown.json`` is what the Dec 6 scenario flies.  The ``range``
block shows how far the centre of gravity and pitch inertia move for lighter
and heavier ends; the flight fit absorbs the difference (see FLIGHT_MATCH.md).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src"))

from tinkerrocket_sim.simulation import gtv_blue_f67_20261206 as sc  # noqa: E402

# Fusion "Full Stack", 2026-12-24.  z runs from the tail (motor retainer face
# at 0.71 cm) to the nose tip.  Per group of bodies, as uniform solids:
# volume cm^3, centroid z cm, radius of gyration squared about the group's own
# centroid (transverse, axial) cm^2, z extent cm.
NOSE_TIP_Z_CM = 115.36
TAIL_Z_CM = 0.71
CAD = {
    "nose":                 (125.34, 97.86,  44.13,  6.76, 90.36, 115.36),
    "avionics_printed":     (217.26, 80.64,  37.78,  8.04, 72.70,  92.92),
    "avionics_battery":     (14.59,  80.82,   2.49,  0.48, 78.22,  83.42),
    "avionics_electronics": (22.03,  84.70,   7.29,  3.19, 79.39,  90.51),
    "tube":                 (149.74, 47.70, 305.48, 10.96, 17.70,  77.70),
    "rail_button_holder":   (43.70,  50.90,  28.96,  9.18, 41.90,  59.90),   # 27 mm off the axis
    "piston":               (138.60, 67.68,  30.11,  8.70, 60.02,  78.20),
    "fin_can_body":         (340.51,  9.78,  33.34, 39.43,  1.50,  17.70),
    "fin_can_coupler":      (71.58,  18.38,   4.77,  6.75, 15.70,  20.20),
    "fin_tabs":             (76.34,   5.97,  40.38, 78.29,  3.00,   7.74),
    "servos":               (13.71,   8.02,  12.66, 24.37,  6.49,   9.44),
    "fin_can_small_parts":  (12.96,   4.22,  17.95, 11.85,  0.71,   9.45),
}
# The same model as the CFD mesh sees it (geometry/fullstack_0deg.stl, whose
# nose tip is at z = 0.0194 m), from the nose tip, metres.
GEOMETRY = {
    "body_length_m": (NOSE_TIP_Z_CM - TAIL_Z_CM) / 100.0,
    "nose_length_m": 0.250,
    "nose_shape": "parabolic",
    "body_tube_m": [0.3766, 0.9766],
    "boat_tail": {"position_from_nose_m": 1.040, "length_m": 0.1065, "aft_diameter_m": 0.042},
    "fin": {"root_le_from_nose_m": 1.0255, "root_chord_m": 0.0981, "tip_chord_m": 0.0707,
            "semi_span_m": 0.0963, "sweep_m": 0.0274},
    "tab_le_from_nose_m": 1.0762,
    "cfd_nose_tip_z_m": 0.0194,
}
# OpenRocket "67mm Guidance Testbed.ork" as saved 2026-12-07 (component mass
# overrides, kg).  Its fin can, transition and fin set are one printed part.
ORK = {"nose": 0.050, "avionics": 0.250, "fin_can": 0.100, "transition": 0.050, "fins": 0.200,
       "shock_cord": 0.050, "rail_buttons": 0.015}
PRINTED_DENSITY = 0.60     # g/cm^3: the OpenRocket masses over the CAD volumes give 0.4-0.8
TUBE_DENSITY = 1.10        # g/cm^3, wound paper / fibre tube, 1.2 mm wall
BATTERY_KG, ELECTRONICS_KG, SERVO_KG, PARACHUTE_KG = 0.038, 0.040, 0.009, 0.025
RECOVERY_Z_CM = (40.0, 15.0)     # parachute and cord packed below the piston: centre, half-length
# AeroTech F67W: 81 g, 30 g of it propellant, 83 mm long, seated on the retainer.
MOTOR = {"total_kg": 0.081, "propellant_kg": 0.030, "length_cm": 8.3, "aft_z_cm": 2.08,
         "radius_cm": 1.45}


def _from_nose(z_cm: float) -> float:
    return (NOSE_TIP_Z_CM - z_cm) / 100.0


def components(nose_kg: float = ORK["nose"],
               fin_can_kg: float = ORK["fin_can"] + ORK["transition"] + ORK["fins"],
               printed_density: float = PRINTED_DENSITY) -> list[dict]:
    """The stack as point-like parts: mass, station, radii of gyration, basis."""
    rows: list[dict] = []

    def add(name, mass, group=None, *, z_cm=None, k2t_cm2=None, k2a_cm2=None, basis=""):
        if group is not None:
            _, z, k2t, k2a, _, _ = CAD[group]
            z_cm = z if z_cm is None else z_cm
            k2t_cm2 = k2t if k2t_cm2 is None else k2t_cm2
            k2a_cm2 = k2a if k2a_cm2 is None else k2a_cm2
        rows.append({"name": name, "mass_kg": round(float(mass), 5),
                     "cg_from_nose_m": round(_from_nose(z_cm), 5),
                     "k2_transverse_m2": round(k2t_cm2 * 1e-4, 7),
                     "k2_axial_m2": round(k2a_cm2 * 1e-4, 7), "basis": basis})

    add("nose cone", nose_kg, "nose", basis="OpenRocket component mass")
    printed = ORK["avionics"] - BATTERY_KG - ELECTRONICS_KG
    add("avionics section, printed", printed, "avionics_printed",
        basis="OpenRocket 'Top Coupler' 0.250 kg less battery and electronics")
    add("battery, 600 mAh 2S", BATTERY_KG, "avionics_battery", basis="typical pack")
    add("flight computer, GNSS, radio, camera", ELECTRONICS_KG, "avionics_electronics",
        basis="estimate")
    add("body tube, 0.60 m", CAD["tube"][0] * TUBE_DENSITY * 1e-3, "tube",
        basis=f"CAD wall volume x {TUBE_DENSITY} g/cm^3")
    add("parachute piston and sleeve", CAD["piston"][0] * printed_density * 1e-3, "piston",
        basis=f"CAD volume x {printed_density} g/cm^3 (printed)")
    add("rail button holder and buttons",
        CAD["rail_button_holder"][0] * printed_density * 1e-3 + ORK["rail_buttons"],
        "rail_button_holder", basis="CAD volume x printed density + OpenRocket buttons")
    z, half = RECOVERY_Z_CM
    add("parachute and shock cord", PARACHUTE_KG + ORK["shock_cord"], z_cm=z,
        k2t_cm2=(2 * half) ** 2 / 12.0, k2a_cm2=3.0 ** 2 / 2.0,
        basis="18 in nylon parachute + OpenRocket cord, packed below the piston")
    # The printed fin can (can, coupler, tabs, small parts) shares what is left
    # of the OpenRocket fin can + transition + fins after the four servos.
    groups = ("fin_can_body", "fin_can_coupler", "fin_tabs", "fin_can_small_parts")
    volume = sum(CAD[g][0] for g in groups)
    for g in groups:
        add(g.replace("_", " "), (fin_can_kg - 4 * SERVO_KG) * CAD[g][0] / volume, g,
            basis="share by volume of the OpenRocket fin can + transition + fins")
    add("tab servos (4)", 4 * SERVO_KG, "servos", basis="estimate, 9 g each")
    return rows


def motor_rows(propellant_fraction: float) -> list[dict]:
    """The F67W as case and propellant (``propellant_fraction`` of it left)."""
    z_mid = MOTOR["aft_z_cm"] + 0.5 * MOTOR["length_cm"]
    k2t = MOTOR["length_cm"] ** 2 / 12.0
    k2a = MOTOR["radius_cm"] ** 2 / 2.0
    case = MOTOR["total_kg"] - MOTOR["propellant_kg"]
    return [
        {"name": "motor case", "mass_kg": case, "cg_from_nose_m": _from_nose(z_mid),
         "k2_transverse_m2": k2t * 1e-4, "k2_axial_m2": k2a * 1e-4},
        {"name": "propellant", "mass_kg": MOTOR["propellant_kg"] * propellant_fraction,
         "cg_from_nose_m": _from_nose(z_mid), "k2_transverse_m2": 0.6 * k2t * 1e-4,
         "k2_axial_m2": 0.5 * k2a * 1e-4},
    ]


def mass_properties(rows: list[dict]) -> dict:
    """Total mass, CG from the nose tip, and inertias about the CG."""
    mass = sum(r["mass_kg"] for r in rows)
    cg = sum(r["mass_kg"] * r["cg_from_nose_m"] for r in rows) / mass
    i_t = sum(r["mass_kg"] * (r["k2_transverse_m2"] + (r["cg_from_nose_m"] - cg) ** 2)
              for r in rows)
    i_roll = sum(r["mass_kg"] * r["k2_axial_m2"] for r in rows)
    return {"total_mass_kg": mass, "cg_from_nose_m": cg,
            "I_transverse_kg_m2": i_t, "I_roll_kg_m2": i_roll}


def build(**assumptions) -> dict:
    """The airframe file; ``assumptions`` go to ``components`` (for what-ifs)."""
    rows = components(**assumptions)
    launch = mass_properties(rows + motor_rows(1.0))
    burnout = mass_properties(rows + motor_rows(0.0))

    def variant(**kw):
        p = mass_properties(components(**kw) + motor_rows(1.0))
        return {k: round(v, 4) for k, v in p.items()}

    return {
        "source": ("Fusion assembly 'Full Stack' (shape, stations, radii of gyration; read "
                   "2026-12-24) with the OpenRocket component masses of 2026-12-07 and density "
                   "estimates for the parts in the 0.60 m tube.  The vehicle was lost in the "
                   "flight: nothing here was weighed or balanced."),
        "built_by": "scripts/build_gtv_blue_asflown_airframe.py",
        "geometry": GEOMETRY,
        "components": rows,
        "motor": {"designation": "F67W", **MOTOR,
                  "cg_from_nose_m": round(_from_nose(MOTOR["aft_z_cm"] + 0.5 * MOTOR["length_cm"]), 5)},
        "mass": {"launch": {k: round(v, 5) for k, v in launch.items()},
                 "burnout": {k: round(v, 5) for k, v in burnout.items()}},
        "range": {
            "note": ("launch values for lighter and heavier ends: nose 0.050 or 0.105 kg (the "
                     "'Testbed B' file's value), printed fin can 0.30 to 0.40 kg"),
            "light_ends": variant(nose_kg=0.050, fin_can_kg=0.30),
            "heavy_ends": variant(nose_kg=0.105, fin_can_kg=0.40),
        },
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=sc.AIRFRAME_PATH)
    ap.add_argument("--dry-run", action="store_true", help="print, write nothing")
    args = ap.parse_args()
    data = build()
    for r in data["components"]:
        print(f"  {r['name']:38s} {r['mass_kg']:6.3f} kg  at {r['cg_from_nose_m']:6.3f} m   {r['basis']}")
    for when in ("launch", "burnout"):
        m = data["mass"][when]
        print(f"{when:8s} {m['total_mass_kg']:.3f} kg  CG {m['cg_from_nose_m']:.3f} m from the nose tip  "
              f"I_transverse {m['I_transverse_kg_m2']:.4f}  I_roll {m['I_roll_kg_m2']:.5f} kg m^2")
    for name in ("light_ends", "heavy_ends"):
        v = data["range"][name]
        print(f"{name:10s} {v['total_mass_kg']:.3f} kg  CG {v['cg_from_nose_m']:.3f} m  "
              f"I_transverse {v['I_transverse_kg_m2']:.4f}")
    if not args.dry_run:
        args.out.write_text(json.dumps(data, indent=2) + "\n")
        print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
