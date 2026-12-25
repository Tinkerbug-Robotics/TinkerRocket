#!/usr/bin/env python3
"""Recompute a vehicle profile's canonical profile_sha256.

Use after hand-editing a profile (measured inertia, actuator dynamics, control
defaults, identification) so the file's hash stays valid:

    python tinkerrocket-sim/scripts/seal_vehicle_profile.py vehicles/<id>.json
    python tinkerrocket-sim/scripts/seal_vehicle_profile.py --check vehicles/<id>.json
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_REPO = _HERE.parent.parent
sys.path.insert(0, str(_REPO / "tinkerrocket-sim" / "src"))

from tinkerrocket_sim.rocket.vehicle_profile import (  # noqa: E402
    profile_sha256,
    write_profile,
)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("profile", help="vehicle profile JSON")
    ap.add_argument("--check", action="store_true",
                    help="verify the stored hash instead of rewriting it")
    args = ap.parse_args()
    path = Path(args.profile)
    data = json.loads(path.read_text(encoding="utf-8"))
    expected = profile_sha256(data)
    if args.check:
        actual = data.get("profile_sha256")
        if actual != expected:
            print(f"stale profile_sha256: {actual} (expected {expected})")
            return 1
        print(f"ok profile_sha256 {expected}")
        return 0
    write_profile(data, path)
    print(f"sealed {path}: {expected}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
