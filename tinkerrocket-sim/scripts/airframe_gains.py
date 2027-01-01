#!/usr/bin/env python3
"""Work out an airframe's steering gains for the app, and check them for swinging, from CFD and bench numbers.

    python3 scripts/airframe_gains.py my_rocket.json      # the numbers of the app's Airframe page
    python3 scripts/airframe_gains.py --testbed-3in       # from scenarios/testbed_3in/vehicle_estimate.json
    python3 scripts/airframe_gains.py --template          # an airframe file to fill in
    python3 scripts/airframe_gains.py --write-cases       # the cases both apps are tested against

The calculation is control/airframe_gains.py; the apps have the same one.
"""
from __future__ import annotations

import argparse
import copy
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tinkerrocket-sim" / "src"))
from tinkerrocket_sim.control import airframe_gains as ag  # noqa: E402

CASES = ROOT / "tests_cpp" / "fixtures" / "app_behavior" / "airframe_gains.json"
# The other settings the check needs, as flown on Dec 6: Pos Gain, Vel Gain, Activation Delay (s) and Speed, Min Speed.
FLIGHT = dict(posGain=0.8, velGain=1.5, startDelay=0.25, startSpeed=25.0, minSpeed=15.0)
LABELS = dict(
    cfdSpeed="CFD speed, m/s", bodyDiameterMm="body diameter, mm", noseLengthMm="nose cone length, mm",
    tabAngleDeg="tab angle of the CFD run, deg", tabForceN="sideways force of one tab at that angle, N",
    tabStationMm="where it acts, mm from the nose tip", tiltAngleDeg="tilt angle of the CFD run, deg",
    tiltForceN="sideways force on the whole rocket at that tilt, N", tiltStationMm="where it acts, mm from the nose tip",
    servoLagMs="servo lag, ms", hingeAngleDeg="tab angle of the hinge torque, deg", hingeTorqueKgcm="hinge torque of one tab, kg cm",
    servoStallKgcm="servo stall torque, kg cm", massLaunchG="mass at launch, g", massBurnoutG="mass at burnout, g",
    balanceLaunchMm="balance point at launch, mm from the nose tip", balanceBurnoutMm="balance point at burnout, mm",
    inertiaLaunch="turning inertia at launch, kg m2", inertiaBurnout="turning inertia at burnout, kg m2",
    thrustN="average thrust, N", topSpeed="top speed, m/s")


def report(a: dict, flight: dict) -> int:
    for key in (*ag.AIRFRAME_FIELDS, *ag.SERVO_FIELDS):
        print(f"{LABELS[key]:54s} {a.get(key, 0):g}")
    for m in a["motors"]:
        print(f"motor {m.get('name', '')}")
        for key in ag.MOTOR_FIELDS:
            print(f"  {LABELS[key]:52s} {m.get(key, 0):g}")
    r = ag.work_out(a, flight)
    if "problem" in r:
        print(f"\nNo gains. {ag.TEXTS[r['problem']]}")
        return 1
    g = r["gains"]
    print(f"\nApp, Flight Stabilization{'' if r['ok'] else ' (DO NOT FLY: the check fails)'}")
    for name, value in (("Accel->Fin", g["accelToFin"]), ("Gain Falls Above", g["gainFallSpeed"]), ("Rate Damping", g["rateDamp"]),
                        ("Boost Tilt Hold", g["boostTilt"]), ("Max Fin", r["maxFin"])):
        print(f"  {name:18s} {'keep yours (no torque numbers)' if value is None else format(value, 'g')}")
    if r["factor"] < 1.0:
        print(f"  {ag.TEXTS['reduced' if r['ok'] else 'none_pass']}")
    print(f"\nStability {r['calibers']:.1f} body diameters.  Worst over every speed and the numbers being wrong:")
    for m in r["motors"]:
        print(f"  {m['name']:10s} damping ratio {m['damping']:.2f} at {m['damping_speed']:.0f} m/s, reserve x{m['reserve']:.1f} "
              f"at {m['reserve_speed']:.0f} m/s: {'passes' if m['ok'] else 'FAILS'}")
    return 0 if r["ok"] else 1


def testbed() -> dict:
    from tinkerrocket_sim.simulation.testbed_3in import airframe_numbers
    return airframe_numbers()


def cases() -> list[dict]:
    """Real and made-up airframes that reach every branch.  None is close to a pass/fail limit."""
    three = testbed()
    small = dict(cfdSpeed=35.0, bodyDiameterMm=66.8, noseLengthMm=250.0, tabAngleDeg=10.0, tabForceN=1.33, tabStationMm=1066.0,
                 tiltAngleDeg=5.0, tiltForceN=4.13, tiltStationMm=948.0, servoLagMs=52.0, hingeAngleDeg=0.0, hingeTorqueKgcm=0.0,
                 servoStallKgcm=0.0,
                 motors=[dict(name="F67", massLaunchG=1095.0, massBurnoutG=1065.0, balanceLaunchMm=714.0, balanceBurnoutMm=706.0,
                              inertiaLaunch=0.115, inertiaBurnout=0.110, thrustN=60.0, topSpeed=57.0)])
    big = dict(cfdSpeed=100.0, bodyDiameterMm=157.0, noseLengthMm=600.0, tabAngleDeg=10.0, tabForceN=38.0, tabStationMm=2900.0,
               tiltAngleDeg=5.0, tiltForceN=160.0, tiltStationMm=2350.0, servoLagMs=60.0, hingeAngleDeg=15.0, hingeTorqueKgcm=9.0,
               servoStallKgcm=35.0,
               motors=[dict(name="L1000", massLaunchG=19000.0, massBurnoutG=16800.0, balanceLaunchMm=1950.0, balanceBurnoutMm=1780.0,
                            inertiaLaunch=9.5, inertiaBurnout=8.1, thrustN=1000.0, topSpeed=230.0)])

    def change(a, motor=None, **kw):
        out = copy.deepcopy(a)
        out.update(kw)
        if motor:
            out["motors"][0].update(motor)
        return out

    rows = [
        ("3 in testbed, both motors", three, {}), ("slow servo: all three gains come down", change(three, servoLagMs=150.0), {}),
        ("servo far too slow: nothing passes", change(three, servoLagMs=400.0), {}),
        ("67 mm rocket, no torque numbers", small, {}), ("big rocket", big, {}),
        ("strong tabs: the gain would fall below 20 m/s", change(small, tabForceN=12.0, servoLagMs=25.0), {}),
        ("tabs just behind the centre of pressure: the gain never falls", change(three, tabStationMm=1150.0), {}),
        ("a motor without a name", change(small, motor=dict(name="")), {}),
        ("other steering settings", three, dict(posGain=0.4, velGain=1.0, startDelay=0.5, startSpeed=40.0, minSpeed=30.0)),
        ("a new rocket's settings: no activation delay or speed", three, dict(startDelay=0.0, startSpeed=0.0)),
        ("no speed limits at all", small, dict(startDelay=0.0, startSpeed=0.0, minSpeed=0.0)),
        ("one motor slower than the activation speed", change(small, motor=dict(topSpeed=22.0)), {}),
        ("torque at a wide angle: Max Fin stays within the settings", change(small, hingeAngleDeg=80.0, hingeTorqueKgcm=0.5, servoStallKgcm=20.0), {}),
        ("a number missing", change(three, tabForceN=0.0), {}), ("no motor", change(three, motors=[]), {}),
        ("a motor's number missing", change(three, motor=dict(thrustN=0.0)), {}),
        ("masses the wrong way round", change(three, motor=dict(massBurnoutG=2600.0)), {}),
        ("not stable", change(three, motor=dict(balanceLaunchMm=1150.0)), {}),
        ("tabs in front of the centre of pressure", change(three, tabStationMm=1100.0), {}),
    ]
    out = []
    for name, a, flight in rows:
        f = {**FLIGHT, **flight}
        r = ag.work_out(a, f)
        if "motors" in r:
            r["calibers"] = round(r["calibers"], 4)
            r["motorLines"] = [ag.motor_line(m, i) for i, m in enumerate(r["motors"], 1)]
            r["motors"] = [dict(name=m["name"], ok=m["ok"], **{k: round(m[k], 4) for k in ("damping", "damping_speed", "reserve", "reserve_speed")})
                           for m in r["motors"]]
        out.append(dict(name=name, airframe=a, flight=f, expect=r))
    return out


def write_cases(path: Path = CASES) -> str:
    text = json.dumps(dict(about="Airframe numbers in, steering gains and swing check out. Written by tinkerrocket-sim/scripts/"
                                 "airframe_gains.py --write-cases; read by both apps' tests.", texts=ag.TEXTS, cases=cases()),
                      indent=1, ensure_ascii=False) + "\n"
    path.write_text(text)
    return text


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    what = ap.add_mutually_exclusive_group(required=True)
    what.add_argument("file", nargs="?", type=Path)
    what.add_argument("--testbed-3in", action="store_true")
    what.add_argument("--template", action="store_true")
    what.add_argument("--write-cases", action="store_true")
    args = ap.parse_args()
    if args.write_cases:
        write_cases()
        return 0
    if args.template:
        print(json.dumps({**{k: 0 for k in (*ag.AIRFRAME_FIELDS, *ag.SERVO_FIELDS)}, "motors": [{"name": "", **{k: 0 for k in ag.MOTOR_FIELDS}}]}, indent=1))
        return 0
    a = testbed() if args.testbed_3in else json.loads(args.file.read_text())
    return report(a, {**FLIGHT, **a.get("flight", {})})


if __name__ == "__main__":
    raise SystemExit(main())
