#!/usr/bin/env python3
"""Turn the 67 mm full-stack CFD force histories into the numbers the sim uses.

    python3 scripts/build_gtv_blue_cfd_summary.py --cases-dir <copy of .../67mm-fullstack/cases_resume> \
        --case-0deg V95_full_0deg_fresh --case-10deg V95_full_10deg_limited --window 300

``--cases-dir`` holds the OpenFOAM case folders for the tab at 0 and at
+10 deg (only their ``postProcessing/forces_*`` are read).  Written next to
the Dec 6 scenario:

* ``cfd_full_stack_history.csv``  the force/moment histories, every 10th iteration
* ``cfd_full_stack.json``         averages over the last iterations and what is
                                  derived from them (see ``derive``)

The runs (OpenFOAM 2412 simpleFoam, k-omega SST, 95 m/s along the body axis,
1.225 kg/m^3, zero angle of attack) are the whole vehicle - nose, tube, camera
pod, rail buttons, four fins and tabs - with the +X tab at 0 and at +10 deg.
``forces_all`` integrates every surface and ``forces_finTab`` the deflected
tab alone; moments are about the CFD origin.

What the pair of runs gives:

* the control force of one tab ON THE WHOLE VEHICLE (10 deg minus 0 deg, all
  surfaces) and where it acts.  Most of it is not on the tab: a deflected tab
  is a flap, and it loads the fin ahead of it;
* the roll moment of one tab, the same way;
* the axial force with no deflection, and how much one deflected tab adds.

What it does not give: anything at angle of attack (normal-force slope, centre
of pressure, damping), so those stay flight-fitted.

The CFD body is the vehicle flown (the Fusion "Full Stack" assembly, 1.1465 m).
The vehicle profile's OpenRocket model is shorter (0.835 m, the same fin can),
so the control force is given two ways: where it acts on the vehicle flown
(``cp_from_nose_m``, which the Dec 6 scenario uses with its as-flown centre of
gravity), and as a moment about the profile's own CG with the tab leading
edges lined up (the ``profile_*`` values).

``--update-profile`` makes the whole-vehicle result the profile's active
control aero (``linearized["tail.tab"]``), keeps the previous entry as
``tail.tab_surface_only`` and re-seals the profile.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src"))

from tinkerrocket_sim.rocket.vehicle_profile import write_profile  # noqa: E402
from tinkerrocket_sim.simulation import gtv_blue_f67_20261206 as sc  # noqa: E402

U_MPS, RHO = 95.0, 1.225
DEFLECTION_DEG = 10.0
CASES = {"0deg": "V95_full_0deg", "10deg": "V95_full_10deg"}   # default case folders
# Read off geometry/fullstack_0deg.stl (metres, body axis +z, nose toward -z).
GEOMETRY = {
    "nose_tip_z_m": 0.0194,
    "tail_end_z_m": 1.1659,
    "fin_z_m": [1.0488, 1.1430],
    "tab_z_m": [1.0956, 1.1430],          # leading edge (hinge side), trailing edge
    "tab_radius_m": [0.0587, 0.1147],
    "body_radius_m": 0.0337,
    "camera_pod": "z 0.30-0.40 m, 16 mm proud, azimuth 45 deg",
    "rail_buttons": "z 0.56-0.60 m and 0.72-0.76 m, azimuth 135 deg",
}


def read_openfoam(path: Path) -> np.ndarray:
    rows = [line.replace("(", " ").replace(")", " ").split()
            for line in path.read_text().splitlines()
            if line.strip() and not line.startswith("#")]
    return np.array(rows, dtype=float)


def history(case_dir: Path, func: str) -> dict:
    """Iteration, total F and M, and the pressure/viscous split of F.

    A restarted run writes one folder per start time; later folders win.
    """
    merged: dict[int, tuple] = {}
    starts = sorted((p for p in (case_dir / "postProcessing" / func).iterdir() if p.is_dir()),
                    key=lambda p: float(p.name))
    if not starts:
        raise FileNotFoundError(f"no {func} output under {case_dir}")
    for start in starts:
        f = read_openfoam(start / "force.dat")
        m = read_openfoam(start / "moment.dat")
        for fr, mr in zip(f, m):
            merged[int(round(fr[0]))] = (fr[1:4], mr[1:4], fr[4:7], fr[7:10])
    it = np.array(sorted(merged))
    return {
        "it": it,
        "F": np.array([merged[i][0] for i in it]),
        "M": np.array([merged[i][1] for i in it]),
        "F_pressure": np.array([merged[i][2] for i in it]),
        "F_viscous": np.array([merged[i][3] for i in it]),
    }


def window_mean(h: dict, window: int) -> dict:
    last = int(h["it"][-1])
    keep = h["it"] > last - window
    half = h["it"] > last - window // 2
    early = keep & ~half

    def stat(key):
        v = h[key][keep]
        return v.mean(axis=0), v.std(axis=0), h[key][half].mean(axis=0) - h[key][early].mean(axis=0)

    f, f_sd, f_drift = stat("F")
    m, m_sd, m_drift = stat("M")
    return {
        "iterations": [int(h["it"][keep][0]), last], "samples": int(keep.sum()),
        "F_N": f, "F_sd_N": f_sd, "F_drift_N": f_drift,
        "M_Nm": m, "M_sd_Nm": m_sd, "M_drift_Nm": m_drift,
        "F_pressure_N": h["F_pressure"][keep].mean(axis=0),
        "F_viscous_N": h["F_viscous"][keep].mean(axis=0),
    }


def derive(avg: dict, profile: dict) -> dict:
    """Sim coefficients from the windowed averages (one +X tab, 10 deg minus 0 deg)."""
    area = float(profile["aerodynamics"]["reference"]["area_m2"])
    q_s = 0.5 * RHO * U_MPS ** 2 * area
    tab = next(f for f in profile["airframe"]["fin_sets"] if f["id"] == "tail.tab")
    mass = next(m for m in profile["mass_cases"] if m["motor"] == sc.MOTOR)
    cg = 0.5 * (mass["launch"]["cg_from_nose_m"] + mass["burnout"]["cg_from_nose_m"])

    def control(which):
        d_f = avg["10deg"][which]["F_N"] - avg["0deg"][which]["F_N"]
        d_m = avg["10deg"][which]["M_Nm"] - avg["0deg"][which]["M_Nm"]
        # The +X tab's lift is along y.  M = r x F about the origin:
        #   Mx = y*Fz - z*Fy,  Mz = x*Fy - y*Fx,  with y ~ 0 for this tab.
        z_cp = -d_m[0] / d_f[1]
        r_cp = d_m[2] / d_f[1]
        # On the shorter profile model the same point, with the tab leading
        # edges lined up, and the moment it makes about that model's CG.
        station = float(tab["root_le_from_nose_m"]) + (z_cp - GEOMETRY["tab_z_m"][0])
        arm = station - cg
        force = abs(d_f[1]) / DEFLECTION_DEG
        return {
            "delta_F_N": d_f, "delta_M_Nm": d_m,
            "force_N_per_deg": force,
            "cp_z_cfd_m": z_cp, "cp_radius_m": r_cp,
            "cp_from_nose_m": z_cp - GEOMETRY["nose_tip_z_m"],
            "roll_moment_Nm_per_deg": abs(d_m[2]) / DEFLECTION_DEG,
            "axial_force_added_N": d_f[2],
            "profile_station_m": station,
            "profile_arm_m": arm,
            "profile_moment_Nm_per_deg": force * arm,
        }

    whole, patch = control("all"), control("tab")
    ca0 = avg["0deg"]["all"]["F_N"][2] / q_s
    out = {
        "reference": {"velocity_mps": U_MPS, "rho_kg_m3": RHO, "area_m2": area, "qS_N": q_s,
                      "profile_cg_from_nose_m": cg,
                      "profile_tab_le_from_nose_m": float(tab["root_le_from_nose_m"])},
        "whole_vehicle_per_tab": whole,
        "tab_surface_only": patch,
        "whole_over_tab_only_force": whole["force_N_per_deg"] / patch["force_N_per_deg"],
        "axial": {
            "CA_zero_deflection": ca0,
            "CA_pressure": avg["0deg"]["all"]["F_pressure_N"][2] / q_s,
            "CA_viscous": avg["0deg"]["all"]["F_viscous_N"][2] / q_s,
            "CA_added_one_tab_10deg": whole["axial_force_added_N"] / q_s,
            "tab_drag_per_deg2": whole["axial_force_added_N"] / q_s / DEFLECTION_DEG ** 2,
        },
        "zero_deflection_asymmetry": {
            "side_force_N": avg["0deg"]["all"]["F_N"][:2],
            "moment_Nm": avg["0deg"]["all"]["M_Nm"],
        },
        # What the 6-DOF and the vehicle profile take.  Kt/Kf are per degree of
        # one tab (SixDOF multiplies them by the pair's differential, 2 x the
        # deflection); C1c/C3c are the profile's pair coefficients per radian
        # and C1z the four-tab roll coefficient.
        "sim": {
            "V_ref_mps": U_MPS,
            "Kf_N_per_deg": whole["force_N_per_deg"],
            "control_cp_from_nose_m": whole["cp_from_nose_m"],
            "Kt_roll_Nm_per_deg": 4.0 * whole["roll_moment_Nm_per_deg"],
            "profile_Kt_Nm_per_deg": whole["profile_moment_Nm_per_deg"],
            "tab_drag_per_deg2": whole["axial_force_added_N"] / q_s / DEFLECTION_DEG ** 2,
        },
        "profile_linearized": {
            "moment_arm_m": whole["profile_arm_m"],
            "C3c_N_per_rad": 2.0 * math.degrees(whole["force_N_per_deg"]),
            "C1c_Nm_per_rad": 2.0 * math.degrees(whole["profile_moment_Nm_per_deg"]),
            "C1z_Nm_per_rad": 4.0 * math.degrees(whole["roll_moment_Nm_per_deg"]),
        },
    }
    return out


SURFACE_ONLY_KEY = "tail.tab_surface_only"
NOTE_MARK = " 2026-12-24: "
PROFILE_NOTE = (
    NOTE_MARK + "the 2026-12-23 full-stack runs had stopped at 134/174 of 300 iterations with "
    "the forces still moving, and the zero-deflection run's turbulence field had diverged. The "
    "zero-deflection run was repeated from the start to 800 iterations with limited diffusion "
    "schemes, and the +10 deg run resumed to 800 and continued to 1100 with the same schemes "
    "(cases_resume). The active control aero is now the force and moment on "
    "the WHOLE vehicle per tab (all surfaces, +10 deg minus 0 deg), not the force on the tab "
    "surface: a deflected tab loads the fin ahead of it, which is most of the control force. "
    "The previous active entry (tab-surface force, scaled by a ratio taken between runs at "
    "different iteration counts) is retained as tail.tab_surface_only. The Dec 6 flight agrees "
    "with the whole-vehicle value (scenarios/gtv_blue_f67_20261206)."
)
LENGTH_MARK = "Airframe length: "
LENGTH_WARNING = (
    LENGTH_MARK + "this profile's OpenRocket model is 0.835 m long. The vehicle flown on "
    "2026-12-06 was the Fusion 'Full Stack' assembly, 1.1465 m (a 0.60 m body tube and a 0.25 m "
    "nose); the full-stack CFD was meshed from it and the launch video gives 1.07-1.20 m. Mass, "
    "CG, inertia, Barrowman CNa/CP and the control moment arm here are the shorter model's. The "
    "Dec 6 scenario does not use them: it flies the as-flown estimate in "
    "tinkerrocket-sim/scenarios/gtv_blue_f67_20261206/airframe_asflown.json."
)


def update_profile(profile: dict, summary: dict, path: Path) -> None:
    """Make the whole-vehicle CFD the profile's active control aero and re-seal it."""
    lin = profile["aerodynamics"]["computed"]["linearized"]
    current = lin["tail.tab"]
    first_time = SURFACE_ONLY_KEY not in lin
    if first_time:
        retired = dict(current)
        retired["source"] = (str(current.get("source", "")) + " -- retired 2026-12-24: force on "
                             "the tab surface only, not on the whole vehicle")
        lin[SURFACE_ONLY_KEY] = retired
    new = summary["profile_linearized"]
    whole, runs = summary["whole_vehicle_per_tab"], summary["averages"]
    entry = {k: None for k in current}
    entry.update({
        "rho_kg_m3": RHO, "velocity_mps": U_MPS,
        "cg_from_nose_m": summary["reference"]["profile_cg_from_nose_m"],
        "moment_arm_m": new["moment_arm_m"],
        "C1c_Nm_per_rad": new["C1c_Nm_per_rad"],
        "C3c_N_per_rad": new["C3c_N_per_rad"],
        "C1z_Nm_per_rad": new["C1z_Nm_per_rad"],
        "source": ("full-stack CFD with camera pod, whole-vehicle force and moment per tab "
                   "(all surfaces, +10 deg minus 0 deg), averaged over iterations "
                   f"{runs['10deg']['all']['iterations'][0]}-{runs['10deg']['all']['iterations'][1]}"),
        "provenance": {
            "built_by": "tinkerrocket-sim/scripts/build_gtv_blue_cfd_summary.py",
            "summary": "tinkerrocket-sim/scenarios/gtv_blue_f67_20261206/cfd_full_stack.json",
            "force_N_per_deg_per_tab": whole["force_N_per_deg"],
            "moment_Nm_per_deg_per_tab": whole["profile_moment_Nm_per_deg"],
            "force_station_from_nose_flown_vehicle_m": whole["cp_from_nose_m"],
            "roll_moment_Nm_per_deg_per_tab": whole["roll_moment_Nm_per_deg"],
            "tab_surface_only_force_N_per_deg": summary["tab_surface_only"]["force_N_per_deg"],
            "note": ("moment_arm_m is to this profile's CG, which is the 0.835 m OpenRocket "
                     "model's, with the tab leading edges lined up; see the airframe-length "
                     "warning."),
        },
    })
    lin["tail.tab"] = entry
    profile["aerodynamics"]["computed"]["full_stack_camera_pod_20261224"] = {
        "geometry": "Full Stack CAD export: nose, continuous 67 mm tube, camera pod, rail buttons, "
                    "four fins and tabs; +X tab at 0 and +10 deg",
        "iterations_averaged": {k: v["all"]["iterations"] for k, v in runs.items()},
        "whole_vehicle_force_N": {k: v["all"]["F_N"] for k, v in runs.items()},
        "tab_surface_force_N": {k: v["tab"]["F_N"] for k, v in runs.items()},
        "CA_zero_deflection": summary["axial"]["CA_zero_deflection"],
        "tab_drag_per_deg2": summary["axial"]["tab_drag_per_deg2"],
        "note": "Supersedes full_stack_camera_pod_20261223, whose runs were not converged.",
    }
    # The note and the warning are rewritten in place, so a re-run with newer
    # CFD numbers or wording does not stack copies.
    notes = str(profile.get("notes", ""))
    if NOTE_MARK in notes:
        notes = notes[:notes.index(NOTE_MARK)]
    profile["notes"] = notes + PROFILE_NOTE
    if first_time:
        profile["revision"] = int(profile.get("revision", 1)) + 1
    profile["warnings"] = [w for w in profile.get("warnings", [])
                           if not str(w).startswith(LENGTH_MARK)] + [LENGTH_WARNING]
    write_profile(profile, path)


def _plain(obj):
    if isinstance(obj, dict):
        return {k: _plain(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, np.ndarray)):
        return [_plain(v) for v in obj]
    if isinstance(obj, (float, np.floating)):
        return float(f"{float(obj):.6g}")
    if isinstance(obj, np.integer):
        return int(obj)
    return obj


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cases-dir", type=Path, required=True)
    ap.add_argument("--case-0deg", default=CASES["0deg"], help="case folder, tab at 0 deg")
    ap.add_argument("--case-10deg", default=CASES["10deg"], help="case folder, tab at +10 deg")
    ap.add_argument("--window", type=int, default=200,
                    help="iterations at the end of each run to average (default 200)")
    ap.add_argument("--out-dir", type=Path, default=sc.SCENARIO_DIR)
    ap.add_argument("--dry-run", action="store_true", help="print, write nothing")
    ap.add_argument("--update-profile", action="store_true",
                    help="also make this the vehicle profile's active control aero and re-seal it")
    args = ap.parse_args()

    profile = json.loads(sc.PROFILE_PATH.read_text())
    cases = {"0deg": args.case_0deg, "10deg": args.case_10deg}
    hist, avg = {}, {}
    for key, name in cases.items():
        hist[key] = {"all": history(args.cases_dir / name, "forces_all"),
                     "tab": history(args.cases_dir / name, "forces_finTab")}
        avg[key] = {k: window_mean(h, args.window) for k, h in hist[key].items()}

    derived = derive(avg, profile)
    summary = {
        "source": ("OpenFOAM 2412 simpleFoam, k-omega SST, 95 m/s along the body axis (zero angle "
                   "of attack), 1.225 kg/m^3; whole vehicle with camera pod, +X tab at 0 and +10 deg; "
                   "~/cfd/67mm-fullstack/cases_resume on the CFD machine"),
        "built_by": "scripts/build_gtv_blue_cfd_summary.py",
        "cases": cases,
        "geometry_cfd": GEOMETRY,
        "averages": avg,
        **derived,
    }

    w, p, ax = derived["whole_vehicle_per_tab"], derived["tab_surface_only"], derived["axial"]
    for key in cases:
        a = avg[key]["all"]
        print(f"{cases[key]}: iterations {a['iterations'][0]}-{a['iterations'][1]}  "
              f"F {np.round(a['F_N'], 3)} N  drift over the window {np.round(a['F_drift_N'], 3)} N")
    print(f"one tab, whole vehicle : {w['force_N_per_deg']:.4f} N/deg acting {w['cp_from_nose_m']:.4f} m "
          f"from the nose tip, {w['cp_radius_m']:.4f} m off the axis; "
          f"roll {w['roll_moment_Nm_per_deg']:.4f} N*m/deg")
    print(f"   on the profile model: arm {w['profile_arm_m']:.4f} m to its CG -> "
          f"{w['profile_moment_Nm_per_deg']:.4f} N*m/deg")
    print(f"one tab, tab surface   : {p['force_N_per_deg']:.4f} N/deg   "
          f"(whole/tab {derived['whole_over_tab_only_force']:.2f})")
    print(f"axial: CA {ax['CA_zero_deflection']:.3f} (pressure {ax['CA_pressure']:.3f}, viscous "
          f"{ax['CA_viscous']:.3f}); one tab at 10 deg adds {ax['CA_added_one_tab_10deg']:.4f} "
          f"-> {ax['tab_drag_per_deg2']:.2e} per deg^2")
    print("profile pair coefficients:", {k: round(v, 4) for k, v in derived["profile_linearized"].items()})

    if not args.dry_run:
        args.out_dir.mkdir(parents=True, exist_ok=True)
        (args.out_dir / "cfd_full_stack.json").write_text(json.dumps(_plain(summary), indent=2) + "\n")
        lines = ["case,surfaces,iteration,Fx_N,Fy_N,Fz_N,Mx_Nm,My_Nm,Mz_Nm,Fz_pressure_N,Fz_viscous_N"]
        for key, name in cases.items():
            for which in ("all", "tab"):
                h = hist[key][which]
                for i in np.nonzero(h["it"] % 10 == 0)[0]:
                    vals = [*h["F"][i], *h["M"][i], h["F_pressure"][i][2], h["F_viscous"][i][2]]
                    lines.append(f"{name},{which},{int(h['it'][i])}," + ",".join(f"{v:.5g}" for v in vals))
        (args.out_dir / "cfd_full_stack_history.csv").write_text("\n".join(lines) + "\n")
        print(f"wrote {args.out_dir / 'cfd_full_stack.json'} and cfd_full_stack_history.csv")
        if args.update_profile:
            update_profile(profile, _plain(summary), sc.PROFILE_PATH)
            print(f"updated and sealed {sc.PROFILE_PATH}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
