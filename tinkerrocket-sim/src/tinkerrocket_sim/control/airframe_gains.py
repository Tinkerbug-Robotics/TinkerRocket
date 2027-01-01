"""The steering gains of an airframe, worked out from its CFD and bench numbers, with the swing check.

One gain set per airframe, for every motor it flies.  The same calculation is in
both apps (iOS ``AirframeGains.swift``, Android ``AirframeGains.kt``); the cases
in ``tests_cpp/fixtures/app_behavior/airframe_gains.json`` are written by
``scripts/airframe_gains.py --write-cases`` and checked in all three places.

The rules are normalised, so that they carry from one airframe to the next:

* Accel->Fin is ``ACCEL_TO_FIN``.  It and the tilt hold fall with speed squared
  above the speed where the tabs deliver ``COMMAND_SHARE`` of the sideways
  acceleration asked for (settled, no thrust).
* Rate Damping slows a turn at ``RATE_PER_S``.
* Boost Tilt Hold is ``TILT_SHARE`` of the airframe's own pull into the airflow.

The check flies the gains on the numbers as entered and with them wrong
(``SPREAD``), over every speed each motor reaches: one plane, frozen speed, with
the servo lag.  If a motor fails, all three gains come down together.
"""
from __future__ import annotations

import math

import numpy as np

RHO = 1.225
G = 9.81
ACCEL_TO_FIN = 2.5          # tab deg per m/s2
COMMAND_SHARE = 0.6
RATE_PER_S = 9.6
TILT_SHARE = 0.17
RATE_REF_MPS, RATE_MIN_MPS, RATE_MAX_SCALE = 35.0, 15.0, 4.0     # rate_tilt_policy.h
FALL_RANGE = (20.0, 400.0)  # what the flight computer accepts
GAIN_MAX = 200.0
MAX_FIN_MAX = 60.0
# Passing: the tabs could be RESERVE times stronger before a swing grows, and a swing keeps DAMPING_SHARE of the
# airframe's own damping ratio (or DAMPING_ENOUGH, if that is less).
RESERVE, RESERVE_CAP = 2.0, 8.0
DAMPING_SHARE, DAMPING_ENOUGH = 0.75, 0.3
REDUCTIONS = (1.0, 0.85, 0.7, 0.5, 0.35, 0.25)
# Tab force factor, and how much closer together balance point and centre of pressure are than entered, in body diameters.
SPREAD = ((1.0, 0.0), (1.5, 0.0), (0.8, 0.0), (1.5, 0.5), (0.8, -0.5))
STALL_SHARE = 0.8           # of the servo's stall torque, at most, at Max Fin and top speed
SPEEDS = 13                 # per motor, burning and again coasting
SLOWEST_MPS = 5.0           # with a Min Speed of 0
SCAN = 240                  # steps of the frequency scan
LAG_SHARE = 0.75            # of the lag is a first-order lag, the rest a pure delay
NOSE_CNA, NOSE_CP = 2.0, 0.466      # Barrowman, ogive

AIRFRAME_FIELDS = ("cfdSpeed", "bodyDiameterMm", "noseLengthMm", "tabAngleDeg", "tabForceN", "tabStationMm",
                   "tiltAngleDeg", "tiltForceN", "tiltStationMm", "servoLagMs")
SERVO_FIELDS = ("hingeAngleDeg", "hingeTorqueKgcm", "servoStallKgcm")      # all three or none
MOTOR_FIELDS = ("massLaunchG", "massBurnoutG", "balanceLaunchMm", "balanceBurnoutMm", "inertiaLaunch",
                "inertiaBurnout", "thrustN", "topSpeed")


TEXTS = dict(
    missing="Fill in every number above, and the gains show here.",
    no_motor="Add a motor, and the gains show here.",
    motor_missing="Fill in every number of each motor, and the gains show here.",
    mass_order="A motor's mass at burnout is more than its mass at launch.",
    unstable="The balance point is behind the centre of pressure. This rocket is not stable.",
    tab_forward="The tabs push in front of the centre of pressure, so they would steer the wrong way.",
    none_pass="No gains pass the check, so there are none to use. The servo is too slow for how fast this rocket swings, "
              "or the rocket is barely stable.",
    reduced="Lower than usual, because more would make this rocket swing with this servo lag.",
)


def motor_line(m: dict, number: int) -> str:
    """One motor's result as the apps show it; ``number`` counts from 1 and names a motor without a name."""
    return (f"{m['name'] or f'Motor {number}'}: {'passes' if m['ok'] else 'fails'}. "
            f"Damping {m['damping']:.2f}, reserve {m['reserve']:.1f}\u00d7.")


def problem(a: dict) -> str | None:
    """Why the numbers cannot be used yet, or None."""
    if any(not (math.isfinite(a.get(k, 0)) and a.get(k, 0) > 0) for k in AIRFRAME_FIELDS):
        return "missing"
    if not a["motors"]:
        return "no_motor"
    for m in a["motors"]:
        if any(not (math.isfinite(m.get(k, 0)) and m.get(k, 0) > 0) for k in MOTOR_FIELDS):
            return "motor_missing"
        if m["massBurnoutG"] > m["massLaunchG"]:
            return "mass_order"
        if max(m["balanceLaunchMm"], m["balanceBurnoutMm"]) >= a["tiltStationMm"]:
            return "unstable"
    return "tab_forward" if a["tabStationMm"] <= a["tiltStationMm"] else None


def _plant(a: dict, m: dict, burnt: float, v: float, thrust: float, tab: float, closer: float):
    """Coefficients of the one-plane motion: sideways speed u and lean th for a tab pair's angle d in degrees.

    u' = -a u + b th - e d,   th'' = c u - k th - D th' + h d
    """
    mix = lambda key: m[key + "Launch" + unit[key]] + burnt * (m[key + "Burnout" + unit[key]] - m[key + "Launch" + unit[key]])
    unit = {"mass": "G", "balance": "Mm", "inertia": ""}
    mass, x, inertia = mix("mass") / 1e3, mix("balance") / 1e3, mix("inertia")
    area = math.pi / 4.0 * (a["bodyDiameterMm"] / 1e3) ** 2
    q_cfd = 0.5 * RHO * a["cfdSpeed"] ** 2
    qs = 0.5 * RHO * v * v * area
    cna = a["tiltForceN"] / (q_cfd * area * math.radians(a["tiltAngleDeg"]))
    cp = a["tiltStationMm"] / 1e3
    x_nose = NOSE_CP * a["noseLengthMm"] / 1e3
    x_fins = (cna * cp - NOSE_CNA * x_nose) / (cna - NOSE_CNA) if cna > NOSE_CNA else cp
    damp = NOSE_CNA * (x_nose - x) ** 2 + max(0.0, cna - NOSE_CNA) * (x_fins - x) ** 2
    arm = cp - x - closer * a["bodyDiameterMm"] / 1e3
    pair = 2.0 * tab * a["tabForceN"] / a["tabAngleDeg"] * (v / a["cfdSpeed"]) ** 2
    normal = cna * qs
    return dict(a=normal / (v * mass), b=(normal + thrust) / mass, e=pair / mass, c=normal * arm / (v * inertia),
                k=normal * arm / inertia, D=damp * qs / (v * inertia), h=pair * (a["tabStationMm"] / 1e3 - x) / inertia)


def _polys(p: dict, kp: float, kd: float, kt: float, kr: float, lag_s: float):
    """P and Q of the loop, highest power first: the roots at tab strength g solve P + g Q = 0 (degree 8)."""
    tau, d = LAG_SHARE * lag_s, (1.0 - LAG_SHARE) * lag_s
    body = np.array([1.0, p["a"] + p["D"], p["a"] * p["D"] + p["k"], p["a"] * p["k"] - p["b"] * p["c"]])
    den = np.array([1.0, 12.0 / d, 60.0 / d ** 2, 120.0 / d ** 3])             # Pade, third order
    num = den * np.array([-1.0, 1.0, -1.0, 1.0])
    P = np.polymul(np.polymul(np.polymul(body, [1.0, 0.0]), [tau, 1.0]), den)
    speed = np.array([-p["e"], -p["e"] * p["D"], p["b"] * p["h"] - p["e"] * p["k"]])
    lean = np.array([p["h"], p["a"] * p["h"] - p["c"] * p["e"]])
    Q = np.polyadd(np.polymul([kd, kp], speed), np.polymul([kr, kt, 0.0], lean))
    return P, np.polymul(Q, num), body


def _reserve(P, Q, w0: float) -> float:
    """The smallest tab strength above 1 that puts a swing on the imaginary axis, at most RESERVE_CAP.

    From half the airframe's own swing frequency up: below that is the slow drift off the launch axis, not a swing.
    """
    def value(w):
        s = 1j * w
        p, q = np.polyval(P, s), np.polyval(Q, s)
        x = -p * np.conj(q)
        return x.imag, x.real / max(abs(q) ** 2, 1e-300)
    w = w0 * 0.5 * (30.0 / 0.5) ** (np.arange(SCAN + 1) / SCAN)
    im = np.imag(-np.polyval(P, 1j * w) * np.conj(np.polyval(Q, 1j * w)))
    best = RESERVE_CAP
    for i in np.flatnonzero((im[1:] > 0) != (im[:-1] > 0)):
        lo, hi, positive = w[i], w[i + 1], im[i] > 0
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            if (value(mid)[0] > 0) == positive:
                lo = mid
            else:
                hi = mid
        g = value(0.5 * (lo + hi))[1]
        if 1.0 < g < best:
            best = float(g)
    return best


def _own_damping(body) -> float:
    r = np.roots(body)
    r = r[r.imag > 0]
    return float(-r[0].real / abs(r[0])) if len(r) else 1.0


def point(a, m, gains, flight, v, burnt, thrust, tab, closer) -> dict:
    """Damping ratio of the least damped swing, the airframe's own, and the reserve."""
    p = _plant(a, m, burnt, v, thrust, tab, closer)
    if p["k"] <= 0.0:
        return dict(damping=-1.0, own=1.0, reserve=0.0)
    fall = min(1.0, (gains["gainFallSpeed"] / v) ** 2)
    command = gains["accelToFin"] * fall
    rate = gains["rateDamp"] * min(RATE_MAX_SCALE, (RATE_REF_MPS / max(v, RATE_MIN_MPS)) ** 2)
    tilt = gains["boostTilt"] * fall if thrust > 0 else 0.0
    P, Q, body = _polys(p, command * flight["posGain"], command * flight["velGain"], tilt, rate, a["servoLagMs"] / 1e3)
    w0 = math.sqrt(p["k"])
    roots = np.roots(np.polyadd(P, Q))
    osc = roots[(roots.imag > 0.1 * w0) & (np.abs(roots) > 0.5 * w0)]
    damping = float(np.min(-osc.real / np.abs(osc))) if len(osc) else 1.0
    return dict(damping=damping, own=_own_damping(body), reserve=_reserve(P, Q, w0) if damping > 0 else 0.0)


def _min_speed(flight: dict) -> float:
    """The flight computer does not steer at or below Min Speed."""
    return max(flight["minSpeed"], SLOWEST_MPS)


def start_speed(m: dict, flight: dict) -> float:
    """Speed where the steering may begin: above Min Speed, at its set speed, or at the one reached by its set delay."""
    return min(m["topSpeed"], max(_min_speed(flight), flight["startSpeed"], (m["thrustN"] / (m["massLaunchG"] / 1e3) - G) * flight["startDelay"]))


def check(a: dict, gains: dict, flight: dict) -> list[dict]:
    """The worst of each motor over its speeds and the SPREAD."""
    out = []
    for m in a["motors"]:
        worst = dict(name=m.get("name", ""), damping=1.0, reserve=RESERVE_CAP, ok=True, damping_speed=m["topSpeed"],
                     reserve_speed=m["topSpeed"])
        v0, v1 = start_speed(m, flight), m["topSpeed"]
        low = min(v1, _min_speed(flight))
        points = [(v0 * (v1 / v0) ** (i / (SPEEDS - 1)), True) for i in range(SPEEDS)]
        points += [(v1 * (low / v1) ** (i / (SPEEDS - 1)), False) for i in range(SPEEDS)]
        for tab, closer in SPREAD:
            for v, burning in points:
                burnt = 1.0 if not burning or v1 <= v0 else (v - v0) / (v1 - v0)
                p = point(a, m, gains, flight, v, burnt, m["thrustN"] if burning else 0.0, tab, closer)
                if p["damping"] < worst["damping"]:
                    worst.update(damping=p["damping"], damping_speed=v)
                if p["reserve"] < worst["reserve"]:
                    worst.update(reserve=p["reserve"], reserve_speed=v)
                # Not a number fails too.
                if not (p["damping"] >= min(DAMPING_SHARE * p["own"], DAMPING_ENOUGH) and p["reserve"] >= RESERVE):
                    worst["ok"] = False
        out.append(worst)
    return out


def max_fin(a: dict) -> float | None:
    """The tab angle that takes STALL_SHARE of the servo's torque at the highest speed; None without the torque numbers.

    The hinge torque grows with about the square of the angle (CFD of the 3 in testbed, 10 to 20 deg).
    """
    if any(not a.get(k, 0) > 0 for k in SERVO_FIELDS):
        return None
    top = max(m["topSpeed"] for m in a["motors"])
    torque = a["hingeTorqueKgcm"] * (top / a["cfdSpeed"]) ** 2
    angle = a["hingeAngleDeg"] * min(1.0, math.sqrt(STALL_SHARE * a["servoStallKgcm"] / torque))
    return min(MAX_FIN_MAX, max(1.0, float(math.floor(angle + 1e-9))))


def _nice(x: float) -> float:
    return math.floor(x + 0.5) if x >= 10.0 else math.floor(x * 10.0 + 0.5) / 10.0


def rule_gains(a: dict, factor: float = 1.0) -> dict:
    """The gains by rule, times ``factor``: from the motor whose burnt-out rocket answers the tabs most."""
    side = turn = lean = 0.0
    for m in a["motors"]:
        p = _plant(a, m, 1.0, RATE_REF_MPS, 0.0, 1.0, 0.0)
        side = max(side, p["b"] * p["h"] / p["k"] - p["e"])
        turn = max(turn, p["h"])
        lean = max(lean, p["h"] / p["k"])
    accel, fall = ACCEL_TO_FIN, RATE_REF_MPS * math.sqrt(COMMAND_SHARE / (ACCEL_TO_FIN * side))
    if fall < FALL_RANGE[0]:
        accel, fall = ACCEL_TO_FIN * (fall / FALL_RANGE[0]) ** 2, FALL_RANGE[0]
    return dict(accelToFin=max(0.1, math.floor(accel * factor * 10.0 + 0.5) / 10.0),
                gainFallSpeed=min(FALL_RANGE[1], math.floor(fall + 0.5)),
                rateDamp=min(GAIN_MAX, _nice(factor * RATE_PER_S / turn)),
                boostTilt=min(GAIN_MAX, _nice(factor * TILT_SHARE / lean)))


def work_out(a: dict, flight: dict) -> dict:
    """Gains, Max Fin, and the check of each motor.  ``ok`` False: no reduction passed, and the gains are the smallest tried."""
    why = problem(a)
    if why:
        return dict(problem=why)
    for factor in REDUCTIONS:
        gains = rule_gains(a, factor)
        motors = check(a, gains, flight)
        if all(m["ok"] for m in motors):
            break
    return dict(gains=gains, factor=factor, maxFin=max_fin(a), motors=motors, ok=all(m["ok"] for m in motors),
                calibers=min((a["tiltStationMm"] - max(m["balanceLaunchMm"], m["balanceBurnoutMm"])) / a["bodyDiameterMm"]
                             for m in a["motors"]))
