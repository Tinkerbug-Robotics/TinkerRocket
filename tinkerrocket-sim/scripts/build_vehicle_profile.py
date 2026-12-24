#!/usr/bin/env python3
"""Generate a per-vehicle profile JSON from an OpenRocket model.

Examples:
    python tinkerrocket-sim/scripts/build_vehicle_profile.py \
        --ork "vehicles/models/67mm Guidance Testbed.ork" \
        --id 67mm-guidance-testbed \
        --motor G74W --motor F52C --motor G80T --motor F67W \
        --out vehicles/67mm-guidance-testbed.json

Missing measured/model data stays null.  Inertia in the generated mass cases is
the simulator's provisional default, not an OpenRocket-derived measurement.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_REPO = _HERE.parent.parent
sys.path.insert(0, str(_REPO / "tinkerrocket-sim" / "src"))

from tinkerrocket_sim.rocket.vehicle_profile import build_profile, write_profile  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ork", required=True, help="OpenRocket .ork model")
    ap.add_argument("--id", required=True, help="stable vehicle id (file name stem)")
    ap.add_argument("--name", help="display name (default: ORK name or id)")
    ap.add_argument("--motor", action="append", default=None,
                    help="motor designation to include; repeatable (default: ORK default motor)")
    ap.add_argument("--out", help="output JSON (default: vehicles/<id>.json)")
    ap.add_argument("--revision", type=int, default=1)
    ap.add_argument("--status", default="draft",
                    help="draft | sim_validated | flight_validated")
    ap.add_argument("--cad", help="optional Fusion/CAD model (recorded, not parsed)")
    ap.add_argument("--cfd-report", help="optional CFD report (recorded, not parsed)")
    ap.add_argument("--cfd-note", help="why the CFD source was or was not applied")
    ap.add_argument("--notes", help="free-form profile notes")
    ap.add_argument("--control-tab-count", type=int, default=0,
                    help="number of trailing-edge control tabs (0 = none modeled)")
    ap.add_argument("--control-tab-span-m", type=float,
                    help="tab radial span, m")
    ap.add_argument("--control-tab-chord-m", type=float,
                    help="tab chord, m")
    ap.add_argument("--control-tab-thickness-m", type=float,
                    help="tab thickness, m")
    ap.add_argument("--control-tab-root-radius-m", type=float,
                    help="body radius at the tab root, m (default: parent fin root radius)")
    ap.add_argument("--control-tab-root-le-from-nose-m", type=float,
                    help="tab hinge/leading-edge station from nose, m (default: trailing-edge aligned with parent)")
    ap.add_argument("--control-tab-source", default="CAD",
                    help="provenance of the tab geometry")
    ap.add_argument("--control-defaults-json",
                    help="JSON file with curated control_defaults for the profile")
    args = ap.parse_args()

    out = Path(args.out) if args.out else _REPO / "vehicles" / f"{args.id}.json"
    control_tabs = None
    if args.control_tab_count:
        control_tabs = {
            "count": args.control_tab_count,
            "span_m": args.control_tab_span_m,
            "chord_m": args.control_tab_chord_m,
            "thickness_m": args.control_tab_thickness_m,
            "root_radius_m": args.control_tab_root_radius_m,
            "root_le_from_nose_m": args.control_tab_root_le_from_nose_m,
            "source": args.control_tab_source,
        }
    control_defaults = None
    if args.control_defaults_json:
        control_defaults = json.loads(Path(args.control_defaults_json).read_text(encoding="utf-8"))
    profile = build_profile(
        args.ork,
        args.id,
        name=args.name,
        motors=args.motor,
        cad_path=args.cad,
        cfd_report=args.cfd_report,
        cfd_note=args.cfd_note,
        notes=args.notes,
        revision=args.revision,
        status=args.status,
        control_tabs=control_tabs,
        control_defaults=control_defaults,
    )
    write_profile(profile, out)

    print(f"wrote {out}")
    print(f"  profile_sha256: {profile['profile_sha256']}")
    print(f"  fin sets: {len(profile['airframe']['fin_sets'])}")
    print(f"  mass cases: {[c['motor'] for c in profile['mass_cases']]}")
    if profile.get("unresolved_motors"):
        print(f"  unresolved motors (no simulator .eng data): {profile['unresolved_motors']}")
    for warning in profile.get("warnings", []):
        print(f"  warning: {warning}")
    print("  note: mass/CG/inertia use a loaded OpenRocket stored simulation where available;"
          " otherwise the simulator defaults are provisional")
    print("  note: actuator dynamics, control defaults and identification are left for measurement/flight")
    print("  note: linearized coefficients are positive magnitudes at the reference condition;"
          " apply the talk's sign convention in the controller")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
