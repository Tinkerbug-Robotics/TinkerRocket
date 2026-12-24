"""Build a per-vehicle profile from an OpenRocket .ork model.

The profile is the airframe/aero/mass/motor part of the per-rocket config.  It
is deliberately separate from the board's RocketProfile (servo trim, fin
mapping, calibrations, actual tuned gains) and controls.

Generated values carry provenance; values the model cannot supply (measured
inertia, servo dynamics, control tuning) stay null rather than being invented.
The talk's control-fin formulas are used for the geometry coefficients:

    A_f = (c_r + c_t)/2 * s
    AR  = (2s)^2 / A_f                 (full-span aspect ratio)
    C_Naf1 = 2*pi*AR*(A_f/A_r) /
             (2 + sqrt(4 + (AR/cos(cant))^2))
    C_NaTf = (N/2)*C_Naf1, C_NaRf = N*C_Naf1
    K_TBf = 1 + r_f/(s + r_f)
    L_CPf = sweep/3*(c_r+2c_t)/(c_r+c_t)
            + (c_r+c_t-c_r*c_t/(c_r+c_t))/6 + L_f
    C_ARf = (s/3)*(2c_t+c_r)/(c_t+c_r) + r_f
    C_MRf^2 = ((3c_t+c_r)s^2 + (8c_t+4c_r)r_f*s
               + (6c_t+6c_r)r_f^2) / (6(c_t+c_r))

See the 2026-12-06 flight review and the control-data audit for the context.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Iterable, Optional

import numpy as np

from .definition import RocketDefinition, from_ork
from .motor_db import find_motor, parse_eng
from .ork_parser import OrkData, parse_ork
from .ork_simulation import read_ork_simulations
from ..physics.aero import CNa_fins, cp_fins

SCHEMA_VERSION = 1
RHO_REF = 1.225
V_REF = 95.0
SPEED_OF_SOUND = 340.3
REPO_ROOT = Path(__file__).resolve().parents[4]


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _source(path: Optional[str | Path], *, label: Optional[str] = None,
            note: Optional[str] = None, include_hash: bool = True) -> Optional[dict[str, Any]]:
    if not path:
        return None
    p = Path(path)
    if not p.exists():
        return {"path": None, "label": label or p.name, "sha256": None,
                "note": note or "file not found at generation time"}
    try:
        out_path: Optional[str] = str(p.resolve().relative_to(REPO_ROOT))
    except ValueError:
        out_path = None  # external/optional artifact; keep the label + hash
    out: dict[str, Any] = {
        "path": out_path,
        "label": label or p.name,
        "sha256": _sha256(p) if include_hash and p.is_file() else None,
    }
    if note:
        out["note"] = note
    return out


def profile_sha256(profile: dict[str, Any]) -> str:
    """Canonical SHA-256 of a profile, excluding its own profile_sha256 field.

    The profile is hashed as sorted-key, compact UTF-8 JSON (not as pretty-
    printed file bytes), so the same content hashes the same on any platform
    and through a JSON round-trip.  This is the value future app/FC linkage
    should carry; notes/source edits do change it, so bump revision when
    changing a flying profile.
    """
    body = {k: v for k, v in profile.items() if k != "profile_sha256"}
    blob = json.dumps(body, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha256(blob.encode("utf-8")).hexdigest()


def seal_profile(profile: dict[str, Any]) -> dict[str, Any]:
    """Return a copy with profile_sha256 set to the current canonical hash."""
    sealed = dict(profile)
    sealed["profile_sha256"] = profile_sha256(profile)
    return sealed


def _body_radius_at(ork: OrkData, station_m: float) -> float:
    """Outer body radius at an axial station (m from the nose tip)."""
    # Body tubes first.  The parser's stations are from the nose tip.
    for bt in ork.body_tubes:
        if bt.position_from_nose <= station_m <= bt.position_from_nose + bt.length + 1e-9:
            return bt.outer_diameter / 2.0
    # Nose cone: the base is the body diameter; use that for a fin mounted at
    # the cone/tube joint.
    if ork.nose_cone is not None and station_m <= ork.nose_cone.length + 1e-9:
        return ork.nose_cone.base_diameter / 2.0 or ork.reference_diameter / 2.0
    # A transition: interpolate linearly along its length.
    for tr in ork.transitions:
        if tr.position_from_nose <= station_m <= tr.position_from_nose + tr.length + 1e-9:
            frac = (station_m - tr.position_from_nose) / tr.length if tr.length > 0 else 0.0
            return (tr.fore_diameter + (tr.aft_diameter - tr.fore_diameter) * frac) / 2.0
    return ork.reference_diameter / 2.0


def _fin_area(fs) -> float:
    return 0.5 * (fs.root_chord + fs.tip_chord) * fs.span


def _talk_fin_set(fs, body_radius_m: float, ref_area_m2: float,
                  cant_deg: float = 0.0) -> dict[str, Any]:
    body_diameter_m = 2.0 * body_radius_m
    """The talk's geometry coefficients for one fin set (per radian)."""
    af = _fin_area(fs)
    if af <= 0 or fs.span <= 0:
        return {"error": "fin area/span is zero"}
    ar = (2.0 * fs.span) ** 2 / af  # full-span aspect ratio
    cant = math.radians(cant_deg)
    cnaf1 = (2.0 * math.pi * ar * (af / ref_area_m2)
             / (2.0 + math.sqrt(4.0 + (ar / math.cos(cant)) ** 2)))
    n = fs.fin_count
    k_tbf = 1.0 + body_radius_m / (fs.span + body_radius_m)
    l_cpf = (fs.sweep_length / 3.0 * (fs.root_chord + 2.0 * fs.tip_chord)
             / (fs.root_chord + fs.tip_chord)
             + (fs.root_chord + fs.tip_chord
                - fs.root_chord * fs.tip_chord / (fs.root_chord + fs.tip_chord)) / 6.0
             + fs.position_from_nose)
    c_arf = ((fs.span / 3.0) * (2.0 * fs.tip_chord + fs.root_chord)
             / (fs.tip_chord + fs.root_chord) + body_radius_m)
    cm2 = (((3.0 * fs.tip_chord + fs.root_chord) * fs.span ** 2
            + (8.0 * fs.tip_chord + 4.0 * fs.root_chord) * body_radius_m * fs.span
            + (6.0 * fs.tip_chord + 6.0 * fs.root_chord) * body_radius_m ** 2)
           / (6.0 * (fs.tip_chord + fs.root_chord)))
    return {
        "fin_area_m2": af,
        "aspect_ratio_full_span": ar,
        "root_radius_m": body_radius_m,
        "cant_deg": cant_deg,
        "C_Naf1_per_rad": cnaf1,
        "C_NaTf_per_rad": (n / 2.0) * cnaf1,
        "C_NaRf_per_rad": n * cnaf1,
        "K_TBf": k_tbf,
        "k_TBf": 1.0,
        "L_CPf_m": l_cpf,
        "C_ARf_m": c_arf,
        "C_MRf_m": math.sqrt(cm2),
        "C_MRf_sq_m2": cm2,
        "barrowman_CNa_fins_per_rad": float(CNa_fins(
            n, fs.root_chord, fs.tip_chord, fs.span, fs.sweep_length,
            body_diameter_m),
        ) if body_diameter_m > 0 else None,
        "barrowman_cp_from_nose_m": float(cp_fins(
            fs.root_chord, fs.tip_chord, fs.span, fs.sweep_length,
            fs.position_from_nose,
        )),
    }


def _fin_linearized(a: dict[str, Any], cg_m: float,
                    rho: float = RHO_REF, v: float = V_REF,
                    ref_area_m2: float = 0.0) -> dict[str, Any]:
    """The talk's linearized pitch/roll grouping at one flight condition.

    Values are positive magnitudes.  Sign conventions of the talk's equations
    (e.g. -C1c*alpha_c in the pitch equation) must be applied when a control
    law is built; the simulator/firmware sign convention is separate.
    """
    if "C_Naf1_per_rad" not in a:
        return {}
    q = 0.5 * rho * v * v
    arm = a["L_CPf_m"] - cg_m
    c1 = q * ref_area_m2 * arm * a["C_NaTf_per_rad"] * a["K_TBf"]
    c1c = q * ref_area_m2 * arm * a["C_NaTf_per_rad"] * a["k_TBf"]
    c2 = 0.5 * rho * ref_area_m2 * abs(v) * arm * arm * a["C_NaTf_per_rad"]
    c3 = q * ref_area_m2 * a["C_NaTf_per_rad"] * a["K_TBf"]
    c3c = q * ref_area_m2 * a["C_NaTf_per_rad"] * a["k_TBf"]
    c1z = q * ref_area_m2 * a["C_ARf_m"] * a["C_NaRf_per_rad"] * a["k_TBf"]
    c2z = 0.5 * rho * ref_area_m2 * abs(v) * a["C_MRf_sq_m2"] * a["C_NaRf_per_rad"]
    return {
        "rho_kg_m3": rho,
        "velocity_mps": v,
        "cg_from_nose_m": cg_m,
        "moment_arm_m": arm,
        "C1_Nm_per_rad": c1,
        "C2_Nm_s_per_rad": c2,
        "C3_N": c3,
        "C1c_Nm_per_rad": c1c,
        "C3c_N_per_rad": c3c,
        "C1z_Nm_per_rad": c1z,
        "C2z_Nm_s_per_rad": c2z,
    }


def _motor_file(designation: str, motors_dir: Optional[Path] = None) -> Optional[Path]:
    """Find the .eng file that defines a designation."""
    if motors_dir is None:
        motors_dir = Path(__file__).resolve().parents[3] / "motors"
    if not motors_dir.exists():
        return None
    for eng_file in sorted(motors_dir.glob("*.eng")):
        try:
            for m in parse_eng(eng_file):
                if m.designation.upper() == designation.upper():
                    return eng_file
        except Exception:
            continue
    return None


def _motor_entry(designation: str) -> Optional[Any]:
    """Resolve from the simulator motor DB, returning (EngMotor, file)."""
    eng = find_motor(designation)
    if eng is None:
        return None
    return eng


def build_profile(ork_path: str | Path,
                  profile_id: str,
                  name: Optional[str] = None,
                  motors: Optional[Iterable[str]] = None,
                  cad_path: Optional[str | Path] = None,
                  cfd_report: Optional[str | Path] = None,
                  cfd_note: Optional[str] = None,
                  notes: Optional[str] = None,
                  revision: int = 1,
                  status: str = "draft",
                  control_tabs: Optional[dict[str, Any]] = None,
                  control_defaults: Optional[dict[str, Any]] = None) -> dict[str, Any]:
    """Return a vehicle profile dict from an OpenRocket model.

    For every requested motor in the simulator's motor database, a mass case is
    generated.  Requested motors the database cannot supply are listed as
    unresolved rather than given invented masses.  Inertia is the simulator's
    provisional default (the OpenRocket parser does not derive it); replace it
    with a measurement or CAD value.

    ``control_tabs`` describes the actual actuated trailing-edge tabs, when
    known.  The OpenRocket fin set is the stabilizing surface, not the control
    surface: a tab is added as a second fin set with ``role=control`` and
    ``surface_kind=fin_tab``.  Its span/chord/thickness come from CAD; if
    ``root_le_from_nose_m`` is omitted, a trailing-edge-aligned placement with
    the parent fin is assumed and the assumption is warned about.
    """
    ork_path = Path(ork_path)
    ork = parse_ork(ork_path)
    rd = from_ork(ork_path)
    ref_area = math.pi * (ork.reference_diameter / 2.0) ** 2

    fins = []
    fin_aero: dict[str, Any] = {}
    for i, fs in enumerate(ork.fin_sets):
        fin_id = "tail" if len(ork.fin_sets) == 1 else f"fin_set_{i + 1}"
        r_body = _body_radius_at(ork, fs.position_from_nose)
        a = _talk_fin_set(fs, r_body, ref_area)
        fins.append({
            "id": fin_id,
            "role": "stabilizing",
            "surface_kind": "full_fin",
            "count": fs.fin_count,
            "root_chord_m": fs.root_chord,
            "tip_chord_m": fs.tip_chord,
            "semi_span_m": fs.span,
            "sweep_m": fs.sweep_length,
            "thickness_m": fs.thickness,
            "cant_deg": 0.0,
            "root_le_from_nose_m": fs.position_from_nose,
            "root_radius_m": r_body,
            "fin_area_m2": a.get("fin_area_m2"),
            "aspect_ratio": a.get("aspect_ratio_full_span"),
            "actuated": False,
        })
        fin_aero[fin_id] = a

    tab_fin = None
    control_geometry_estimate: dict[str, Any] = {}
    if control_tabs:
        parent = fins[0]
        tab_count = int(control_tabs.get("count") or parent["count"])
        tab_span = control_tabs.get("span_m")
        tab_chord = control_tabs.get("chord_m")
        tab_thickness = control_tabs.get("thickness_m")
        tab_root_radius = control_tabs.get("root_radius_m", parent["root_radius_m"])
        tab_root_le = control_tabs.get("root_le_from_nose_m")
        placement_assumed = False
        if (tab_root_le is None and parent.get("root_le_from_nose_m") is not None
                and parent.get("root_chord_m") is not None and tab_chord is not None):
            # The tab's trailing edge is assumed to align with the parent fin's
            # trailing edge; this is the smallest assumption until the Fusion
            # assembly transform is read into the profile.
            tab_root_le = parent["root_le_from_nose_m"] + parent["root_chord_m"] - tab_chord
            placement_assumed = True
        if tab_span is not None and tab_chord is not None and tab_root_le is not None:
            tab_area = tab_span * tab_chord
            tab_aspect = (2.0 * tab_span) ** 2 / tab_area if tab_area > 0 else None
            tab_fin = {
                "id": "tail.tab",
                "parent_fin_id": parent["id"],
                "role": "control",
                "surface_kind": "fin_tab",
                "count": tab_count,
                "root_chord_m": tab_chord,
                "tip_chord_m": tab_chord,
                "semi_span_m": tab_span,
                "sweep_m": 0.0,
                "thickness_m": tab_thickness,
                "cant_deg": 0.0,
                "root_le_from_nose_m": tab_root_le,
                "root_radius_m": tab_root_radius,
                "fin_area_m2": tab_area,
                "aspect_ratio": tab_aspect,
                "actuated": True,
                "geometry_source": control_tabs.get("source", "CAD"),
                "placement_note": ("trailing edge assumed aligned with the parent fin; "
                                    "confirm the hinge station from CAD/assembly") if placement_assumed else None,
            }
            fins.append(tab_fin)
            # Do NOT put the tab into fin_aero/linearized.  The talk's
            # full-fin formula treats the whole tab as an isolated control fin;
            # applied to a trailing-edge tab it over-predicts authority by an
            # order of magnitude (diagnostic Dec 6 run: Kt_pitch~0.50 N-m/deg
            # drove 30 deg tilt at 0.92 s and an 83 m apogee).  Keep the
            # geometry estimate separately, explicitly unusable for control,
            # until a 4-fin CFD or flight identification supplies the tab
            # coefficients.
            fs_tab = SimpleNamespace(
                root_chord=tab_chord, tip_chord=tab_chord, span=tab_span,
                sweep_length=0.0, position_from_nose=tab_root_le,
                fin_count=tab_count,
            )
            a_tab = _talk_fin_set(fs_tab, tab_root_radius, ref_area)
            a_tab["source"] = ("isolated full-fin talk estimate; parent-fin "
                               "interference and hinge moment not applied")
            control_geometry_estimate["tail.tab"] = a_tab
        else:
            warnings.append(
                "Control tabs were requested but span/chord/placement are incomplete; "
                "the tab fin set was not added.")
            tab_fin = None

    # --- mass cases from the simulator motor DB -----------------------------
    requested = list(motors) if motors else None
    default_designation = None
    if ork.default_motor_configid:
        for m in ork.motors:
            if m.configid == ork.default_motor_configid:
                default_designation = m.designation
                break
    if default_designation is None and ork.motors:
        default_designation = ork.motors[0].designation
    if requested is None:
        requested = [default_designation] if default_designation else []

    airframe_dry_components = sum([
        ork.nose_cone.mass if ork.nose_cone else 0.0,
        *[b.mass for b in ork.body_tubes],
        *[f.mass for f in ork.fin_sets],
        *[t.mass for t in ork.transitions],
        *[c.mass for c in ork.mass_components],
    ])
    simulations = read_ork_simulations(ork_path, motors=requested)
    state_keys = ("mass_kg", "cg_from_nose_m",
                  "longitudinal_inertia_kg_m2", "rotational_inertia_kg_m2")
    sim_by_motor = {}
    for s in simulations:
        launch, burnout = s.get("launch") or {}, s.get("burnout") or {}
        if (s.get("status") == "loaded"
                and all(launch.get(k) is not None and burnout.get(k) is not None
                        for k in state_keys)):
            sim_by_motor[str(s.get("motor") or "").upper()] = s

    mass_cases = []
    unresolved = []
    for designation in requested:
        eng = _motor_entry(designation)
        if eng is None:
            unresolved.append(designation)
            continue
        case_rd = rd
        if designation.upper() != rd.motor.designation.upper():
            case_rd = copy.deepcopy(rd)
            old_casing = rd.motor.casing_mass
            new_casing = eng.total_mass - eng.propellant_mass
            case_rd.dry_mass = rd.dry_mass - old_casing + new_casing
            case_rd.motor.thrust_times = np.array(eng.thrust_times, dtype=float)
            case_rd.motor.thrust_forces = np.array(eng.thrust_forces, dtype=float)
            case_rd.motor.total_mass = eng.total_mass
            case_rd.motor.propellant_mass = eng.propellant_mass
            case_rd.motor.designation = eng.designation
        burn = eng.thrust_times[-1] if eng.thrust_times else 0.0
        motor_file = _motor_file(designation)
        case = {
            "motor": designation,
            "component_airframe_dry_mass_kg": airframe_dry_components,
            "airframe_dry_mass_kg": airframe_dry_components,
            "launch": {
                "total_mass_kg": float(case_rd.total_mass_launch),
                "cg_from_nose_m": float(case_rd.cg_at(0.0)),
                "I_roll_kg_m2": float(case_rd.I_roll_at(0.0)),
                "I_transverse_kg_m2": float(case_rd.I_transverse_at(0.0)),
            },
            "burnout": {
                "total_mass_kg": float(case_rd.total_mass_burnout),
                "cg_from_nose_m": float(case_rd.cg_at(burn)),
                "I_roll_kg_m2": float(case_rd.I_roll_at(burn)),
                "I_transverse_kg_m2": float(case_rd.I_transverse_at(burn)),
            },
            "motor_data": {
                "designation": eng.designation,
                "total_mass_kg": eng.total_mass,
                "propellant_mass_kg": eng.propellant_mass,
                "burn_time_s": burn,
                "thrust_curve_ref": (str(motor_file.relative_to(REPO_ROOT))
                                     if motor_file else None),
            },
            "simulation": None,
            "source": "openrocket component sum + simulator motor DB; "
                      "inertia is the simulator default (provisional)",
        }
        sim = sim_by_motor.get(designation.upper())
        if sim is not None:
            sl, sb = sim["launch"], sim["burnout"]
            case["airframe_dry_mass_kg"] = float(sl["mass_kg"]) - eng.total_mass
            case["launch"] = {
                "total_mass_kg": float(sl["mass_kg"]),
                "cg_from_nose_m": sl["cg_from_nose_m"],
                "I_roll_kg_m2": sl["rotational_inertia_kg_m2"],
                "I_transverse_kg_m2": sl["longitudinal_inertia_kg_m2"],
            }
            case["burnout"] = {
                "total_mass_kg": float(sb["mass_kg"]),
                "cg_from_nose_m": sb["cg_from_nose_m"],
                "I_roll_kg_m2": sb["rotational_inertia_kg_m2"],
                "I_transverse_kg_m2": sb["longitudinal_inertia_kg_m2"],
            }
            case["simulation"] = sim["name"]
            case["source"] = ("OpenRocket stored simulation (loaded) + simulator motor DB; "
                              "mass/CG/inertia from its launch/burnout datapoints; "
                              "component sum omits subcomponent/fillet mass")
        mass_cases.append(case)

    # --- OpenRocket stored-simulation references -----------------------------
    openrocket_reference = []
    warnings = []
    for s in simulations:
        launch = s.get("launch") or {}
        motor = s.get("motor")
        eng = _motor_entry(motor) if motor else None
        motor_mass = eng.total_mass if eng is not None else launch.get("motor_mass_kg")
        component_launch = (airframe_dry_components + motor_mass
                            if motor_mass is not None else None)
        sim_launch = launch.get("mass_kg")
        delta = (float(sim_launch) - component_launch
                 if sim_launch is not None and component_launch is not None else None)
        openrocket_reference.append({
            "simulation": s.get("name"),
            "status": s.get("status"),
            "motor": motor,
            "config_id": s.get("config_id"),
            "flightdata": s.get("flightdata"),
            "conditions": s.get("conditions"),
            "events_s": s.get("events_s"),
            "launch": s.get("launch"),
            "burnout": s.get("burnout"),
            "component_launch_mass_kg": component_launch,
            "simulation_launch_mass_kg": sim_launch,
            "mass_delta_kg": delta,
        })
        if s.get("status") == "loaded" and delta is not None and abs(delta) > 0.005:
            warnings.append(
                f"OpenRocket {s.get('name')} ({motor}) launch mass {float(sim_launch):.3f} kg "
                f"differs from the component-model launch mass {component_launch:.3f} kg by "
                f"{delta:+.3f} kg; the mass cases use the simulation values. The delta is "
                "consistent with unparsed subcomponent/fillet mass; inspect before flight.")
    if unresolved:
        warnings.append("No simulator .eng data for: " + ", ".join(unresolved))
    if tab_fin is not None:
        warnings.append(
            "Control surface is the trailing-edge tab, not the full stabilizing fin: "
            f"{tab_fin['count']} tabs, geometry {tab_fin['semi_span_m']*1000:.1f} mm span x "
            f"{tab_fin['root_chord_m']*1000:.1f} mm chord x "
            f"{(tab_fin['thickness_m'] or 0)*1000:.1f} mm thick from {tab_fin['geometry_source']}. "
            "Placement is trailing-edge aligned unless noted; the provided 3-fin CFD is not "
            "applied. Identified 4-fin CFD/flight coefficients go in linearized.tail.tab; the "
            "isolated-talk geometry estimate is retained in control_surface_geometry_estimate "
            "for comparison and is not used when the identified block is present.")

    # --- aerodynamics -------------------------------------------------------
    # Choose a reference mass case for the linearized grouping (first case).
    ref_case = mass_cases[0] if mass_cases else None
    ref_cg = ref_case["launch"]["cg_from_nose_m"] if ref_case else None
    linearized = {}
    if ref_cg is not None:
        for fin_id, a in fin_aero.items():
            linearized[fin_id] = _fin_linearized(a, ref_cg, ref_area_m2=ref_area)
        # The geometry-only tab estimate needs the same C1c/C3c grouping for
        # the optional geometry-control path (it is not a validated plant).
        for fin_id, a in control_geometry_estimate.items():
            a.update(_fin_linearized(a, ref_cg, ref_area_m2=ref_area))

    aero = {
        "reference": {
            "rho_kg_m3": RHO_REF,
            "velocity_mps": V_REF,
            "mach": V_REF / SPEED_OF_SOUND,
            "area_m2": ref_area,
            "linearization_mass_case": ref_case["motor"] if ref_case else None,
            "linearization_cg_from_nose_m": ref_cg,
        },
        "computed": {
            "model": "talk_control_fin_barrowman_v1",
            "fin_sets": fin_aero,
            "barrowman": {
                "CNa_total_per_rad": rd.CNa_total,
                "cp_from_nose_m": rd.cp_from_nose,
                "C_pitch_damp_m2": rd.C_pitch_damp,
            },
            "linearized": linearized,
            "control_surface_geometry_estimate": control_geometry_estimate,
        },
        "overrides": {},
        "canard_downwash": None,
    }

    profile = {
        "schema_version": SCHEMA_VERSION,
        "id": profile_id,
        "name": name or ork.name or profile_id,
        "revision": revision,
        "status": status,
        "notes": notes or "",
        "sources": {
            "openrocket": _source(ork_path),
            "cad": _source(cad_path, note="optional; not parsed by this tool"),
            "cfd": _source(cfd_report, note=cfd_note or "optional; not applied automatically"),
        },
        "airframe": {
            "body": {
                "diameter_m": ork.reference_diameter,
                "length_m": ork.total_length,
                "nose": {
                    "shape": ork.nose_cone.shape if ork.nose_cone else None,
                    "length_m": ork.nose_cone.length if ork.nose_cone else None,
                },
                "transitions": [
                    {
                        "name": t.name,
                        "position_from_nose_m": t.position_from_nose,
                        "length_m": t.length,
                        "fore_diameter_m": t.fore_diameter,
                        "aft_diameter_m": t.aft_diameter,
                    }
                    for t in ork.transitions
                ],
            },
            "fin_sets": fins,
        },
        "mass_cases": mass_cases,
        "aerodynamics": aero,
        "actuators": [
            {
                "servo": i,
                "surface_id": f"{(tab_fin or fins[0])['id']}.surface_{i}" if fins else f"surface_{i}",
                "mechanical": {"min_deg": None, "max_deg": None},
                "dynamics": {
                    "tau_s": None, "delay_s": None, "slew_deg_s": None,
                    "backlash_deg": None, "deadband_deg": None, "bandwidth_hz": None,
                },
                "source": None,
            }
            for i in range((tab_fin or {"count": ork.fin_sets[0].fin_count if ork.fin_sets else 0})["count"])
        ],
        "control_defaults": control_defaults or {},
        "identification": {"bench": {}, "flights": []},
        "openrocket_reference": openrocket_reference,
        "warnings": warnings,
        "unresolved_motors": unresolved,
    }
    return seal_profile(profile)


def write_profile(profile: dict[str, Any], path: str | Path) -> Path:
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(seal_profile(profile), indent=2) + "\n", encoding="utf-8")
    return out


def load_profile(path: str | Path) -> dict[str, Any]:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def to_rocket_definition(profile: dict[str, Any], motor: Optional[str] = None, *,
                         use_control_aero: bool = False,
                         use_geometry_control: bool = False) -> RocketDefinition:
    """Build the simulator's RocketDefinition from a generated profile.

    Geometry comes from the first fin set/body in the profile; mass, CG and
    inertia come from the named motor's mass case (or the first case).  The
    stabilizing full-fin coefficients are never silently used as control: when
    ``use_control_aero`` is true the profile must carry a control surface
    (``role=control`` / ``surface_kind=fin_tab``) with computed coefficients.
    """
    cases = profile.get("mass_cases") or []
    if not cases:
        raise ValueError("profile has no mass cases")
    case = next((c for c in cases if motor and c.get("motor", "").upper() == motor.upper()),
                cases[0])
    designation = case["motor"]
    eng = find_motor(designation)
    if eng is None:
        raise ValueError(f"motor {designation!r} not found in motors/*.eng")

    rd = RocketDefinition()
    rd.name = profile.get("name") or profile.get("id") or rd.name
    body = (profile.get("airframe") or {}).get("body") or {}
    rd.body_diameter = float(body.get("diameter_m", rd.body_diameter))
    rd.body_length = float(body.get("length_m", rd.body_length))
    nose = body.get("nose") or {}
    if nose.get("length_m") is not None:
        rd.nose_length = float(nose["length_m"])
    if nose.get("shape"):
        rd.nose_shape = nose["shape"]
    rd._transitions = [
        {
            "length": float(t.get("length_m") or 0.0),
            "fore_diameter": float(t.get("fore_diameter_m") or 0.0),
            "aft_diameter": float(t.get("aft_diameter_m") or 0.0),
            "position_from_nose": float(t.get("position_from_nose_m") or 0.0),
        }
        for t in (body.get("transitions") or [])
    ]
    fin_sets = (profile.get("airframe") or {}).get("fin_sets") or []
    if fin_sets:
        f = fin_sets[0]
        rd.fin_count = int(f.get("count", rd.fin_count))
        rd.fin_root_chord = float(f.get("root_chord_m", rd.fin_root_chord))
        rd.fin_tip_chord = float(f.get("tip_chord_m", rd.fin_tip_chord))
        rd.fin_span = float(f.get("semi_span_m", rd.fin_span))
        rd.fin_sweep = float(f.get("sweep_m", rd.fin_sweep))
        rd.fin_thickness = float(f.get("thickness_m", rd.fin_thickness))
        rd.fin_position_from_nose = float(f.get("root_le_from_nose_m", rd.fin_position_from_nose))

    rd.dry_mass = float(case["burnout"]["total_mass_kg"])
    rd.cg_from_nose = float(case["burnout"]["cg_from_nose_m"])
    rd.I_roll_launch = float(case["launch"]["I_roll_kg_m2"])
    rd.I_roll_burnout = float(case["burnout"]["I_roll_kg_m2"])
    rd.I_transverse_launch = float(case["launch"]["I_transverse_kg_m2"])
    rd.I_transverse_burnout = float(case["burnout"]["I_transverse_kg_m2"])
    rd.reference_area = math.pi * (rd.body_diameter / 2.0) ** 2

    rd.motor.thrust_times = np.array(eng.thrust_times, dtype=float)
    rd.motor.thrust_forces = np.array(eng.thrust_forces, dtype=float)
    rd.motor.total_mass = eng.total_mass
    rd.motor.propellant_mass = eng.propellant_mass
    rd.motor.designation = eng.designation

    rd._compute_aero()

    # Geometry/radius-of-gyration roll damping from the stabilizers, replacing
    # the fitted Cl_p when the profile carries the talk's C_MRf^2 terms.
    aero = profile.get("aerodynamics") or {}
    computed = aero.get("computed") or {}
    fin_aero = computed.get("fin_sets") or {}
    S_ref = rd.reference_area
    k_geom = 0.0
    for fs in fin_sets:
        if fs.get("role") == "control" or fs.get("surface_kind") == "fin_tab":
            continue
        a = fin_aero.get(fs.get("id")) or {}
        if a.get("C_MRf_sq_m2") and a.get("C_NaRf_per_rad"):
            k_geom += 0.5 * 1.225 * S_ref * float(a["C_MRf_sq_m2"]) * float(a["C_NaRf_per_rad"])
    if k_geom > 0.0:
        rd.roll_damping_K_geom = k_geom
        rd.roll_damping_source = "geometry"

    if use_control_aero:
        ref = aero.get("reference") or {}
        linearized = computed.get("linearized") or {}
        v_ref = float(ref.get("velocity_mps") or 95.0)
        control_sets = [f for f in fin_sets
                        if f.get("role") == "control" or f.get("surface_kind") == "fin_tab"]
        if not control_sets:
            raise ValueError(
                "profile has no control surface; use_control_aero cannot use the "
                "stabilizing full fin")
        control_id = control_sets[0].get("id")
        lin = linearized.get(control_id)
        if use_geometry_control:
            # Explicit comparison/experiment path: prefer the geometry-only
            # estimate even when identified CFD coefficients are present.
            geo = computed.get("control_surface_geometry_estimate") or {}
            glin = geo.get(control_id)
            if glin is not None:
                lin = dict(glin)
                lin["source"] = lin.get("source", "geometry estimate")
        if lin is None or lin.get("C1c_Nm_per_rad") is None:
            raise ValueError(
                f"profile control surface {control_id!r} has no computed control aero; "
                "populate tab geometry/CFD or use a flight identification")
        rd.cruciform_fins.V_ref = v_ref
        # C1c/C3c are the pair coefficients for a common fin deflection alpha.
        # SixDOF feeds the differential (d1-d3), which is 2*alpha, so the
        # per-differential slope is half the pair coefficient.
        rd.cruciform_fins.Kt_pitch = float(lin["C1c_Nm_per_rad"]) * math.pi / 360.0
        rd.cruciform_fins.Kt_yaw = rd.cruciform_fins.Kt_pitch
        rd.cruciform_fins.Kt_roll = float(lin["C1z_Nm_per_rad"]) * math.pi / 180.0
        if lin.get("C3c_N_per_rad") is not None:
            rd.cruciform_fins.Kf_pitch = float(lin["C3c_N_per_rad"]) * math.pi / 360.0
            rd.cruciform_fins.Kf_yaw = rd.cruciform_fins.Kf_pitch
        rd.fin_tabs.V_ref = v_ref
        rd.fin_tabs.n_tabs = max(int(control_sets[0].get("count") or 1), 1)
        rd.fin_tabs.Kt_ref = (float(lin["C1z_Nm_per_rad"]) * math.pi / 180.0
                              / max(rd.fin_tabs.n_tabs, 1))
    return rd
