#!/usr/bin/env python3
"""Are small deliberate tab movements in the H242 flight worth it?

    python3 scripts/pulse_study_3in_testbed.py                 # table on stdout, about a minute
    python3 scripts/pulse_study_3in_testbed.py --flights 60 --wind 5

One plane of the estimated 3 in testbed is flown many times with the steering
law, a steady wind that changes with height, random gusts and sensor noise.
Each make-believe flight is then fitted the way the Dec 6 flight was: the logged
tab commands are flown open loop, and tab force, centre of pressure, normal
force, damping, servo lag, thrust offset and the wind at a few heights are
adjusted until attitude, turn rate, sideways speed and sideways acceleration
agree.  The gusts are not known to the fit.  The table gives the scatter of the
fitted values about the truth, which is what one flight can be trusted to.

A pulse replaces the steering command by +A then -A degrees, each for half of
``--width`` seconds.  The truth of every flight is drawn from the same ranges
the fit starts from, so a scatter as large as the starting range means the
flight taught nothing.
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "2")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import numpy as np  # noqa: E402

from tinkerrocket_sim.physics.dryden import dryden_scales  # noqa: E402
from tinkerrocket_sim.simulation import testbed_3in as tb  # noqa: E402

DT = 0.004
D2R = np.pi / 180.0
NODES = np.array([0.0, 40.0, 90.0, 150.0, 220.0, 310.0])     # heights of the wind values, m
NAMES = ["tab", "cp", "cna", "damp", "tau", "thrust"] + [f"w{int(h)}" for h in NODES]
# Starting ranges (one standard deviation): factor, metres, factor, ln factor, factor, metres.
PRIOR = np.array([0.25, 0.020, 0.07, 0.40, 0.25, 0.002])
# What the fit takes as the size of the mismatch: tilt rad, rate rad/s, speed m/s, acceleration m/s2.
WEIGHT = np.array([1.0 * D2R, 4.0 * D2R, 0.5, 1.5])
NOISE = np.array([0.3 * D2R, 1.0 * D2R, 0.2, 0.7])


def nominal(motor: str):
    """Speed and height against time of the straight-up flight, and the plant's coefficients along it."""
    rd = tb.build_rocket(motor)
    n, t, v, h = int(9.0 / DT), 0.0, 0.0, 0.0
    out = []
    for _ in range(n):
        m, th = rd.mass_at(t), rd.motor.thrust_at(t)
        drag = 0.5 * 1.21 * v * v * rd.reference_area * 0.45
        out.append((t, v, h, m, rd.I_transverse_at(t), rd.cg_at(t), th))
        v = max(0.0, v + DT * ((th - drag) / m - (9.81 if h > 0 or th > m * 9.81 else 0.0)))
        h += DT * v
        t += DT
        if v < 15.0 and t > 1.0:
            break
    return rd, np.array(out)


def simulate(rd, nom, x, wind_true=None, cmd=None, law=None, pulses=None, gust=None):
    """Fly every row of ``x``.  With ``cmd`` the logged commands are used, else the law plus the pulses.

    Returns outputs [flight, step, (tilt, rate, speed, accel)], commands and the final offset.
    """
    k = len(x)
    f, S, CNA = rd.cruciform_fins, rd.reference_area, rd.CNa_total
    tab, cp, cna, damp, tau, thr = (x[:, i] for i in range(6))
    w_nodes = x[:, 6:]
    off, vel, th, q = (np.zeros(k) for _ in range(4))
    act = np.zeros(k)
    n_delay = max(1, int(round(0.010 / DT)))
    line = [np.zeros(k) for _ in range(n_delay)]
    Y, U, OFF = np.empty((k, len(nom), 4)), np.empty((k, len(nom))), np.empty((k, len(nom)))
    x_tab = rd.cruciform_fins.Kt_pitch / rd.cruciform_fins.Kf_pitch + rd.cg_from_nose * 0.5 + rd.cg_launch * 0.5
    for i, (t, V, h, m, I, cg, T) in enumerate(nom):
        Vs = max(V, 5.0)
        qs = 0.5 * 1.21 * V * V * S
        j = min(len(NODES) - 2, int(np.searchsorted(NODES, h, side="right")) - 1)
        s = min(1.0, (h - NODES[j]) / (NODES[j + 1] - NODES[j]))
        w = w_nodes[:, j] * (1 - s) + w_nodes[:, j + 1] * s
        if gust is not None:
            w = w + gust[:, i]
        if cmd is None:
            burning = T > 1.0
            c = np.zeros(k)
            if V > 15.0 and t > 0.3:
                g = tb.feedback(V, burning, **law)
                c = -np.clip(g[0] * off + g[1] * vel, -20, 20) - g[2] * th - g[3] * q
                for (t0, amp, width) in pulses or ():
                    if t0 <= t < t0 + width:
                        c = np.full(k, amp if t < t0 + width / 2 else -amp)
            c = np.clip(c, -20, 20)
        else:
            c = cmd[:, i]
        U[:, i] = c
        line.append(c)
        act = act + DT / np.maximum(tau, DT) * (line.pop(0) - act)
        alpha = th - (vel - w) / Vs                          # small angles; + = nose to the + side of the airflow
        normal = CNA * cna * qs * alpha
        push = 2 * f.Kf_pitch * tab * (V / f.V_ref) ** 2 * act
        arm = rd.cp_from_nose + cp - cg
        qd = (-normal * arm + push * (x_tab - cg) + T * thr - rd.C_pitch_damp * np.exp(damp) * qs / Vs * q) / I
        a_side = (normal - push) / m                         # what the sideways accelerometer reads
        if h < 2.0:                                          # still on the rail
            qd, a_side = qd * 0.0, a_side * 0.0
        Y[:, i] = np.stack([th, q, vel, a_side], axis=1)
        OFF[:, i] = off
        q = q + DT * qd
        th = th + DT * q
        vel = vel + DT * (a_side + T / m * th) * (h >= 2.0)
        off = off + DT * vel
    return Y, U, OFF


def make_gust(nom, k, w20, rng):
    """The horizontal part of the Dryden model along the flight, one row per flight."""
    out, g = np.zeros((k, len(nom))), None
    for i, (t, V, h, *_rest) in enumerate(nom):
        Lu, _, su, _ = dryden_scales(max(h, 10.0), w20)
        if g is None:
            g = su * rng.standard_normal(k)
        a = np.exp(-max(V, 5.0) * DT / Lu)
        g = a * g + su * np.sqrt(1 - a * a) * rng.standard_normal(k)
        out[:, i] = g
    return out


def fit(rd, nom, Ym, U, steps=5):
    """Gauss-Newton output-error fit of every flight at once."""
    k, p = len(Ym), len(NAMES)
    lo = int(np.argmax(nom[:, 2] >= 2.0))
    prior_mean = np.concatenate([[1.0, 0.0, 1.0, np.log(1.5), 0.065, 0.0], np.zeros(len(NODES))])
    P = np.concatenate([PRIOR * np.array([1, 1, 1, 1, 0.065, 1]), np.full(len(NODES), 6.0)])
    x = np.tile(prior_mean, (k, 1))
    eps = np.array([0.02, 0.001, 0.02, 0.03, 0.002, 0.0002] + [0.1] * len(NODES))
    sel = slice(lo, None, 5)                                 # 50 samples a second
    D = np.zeros((len(NODES) - 1, p))                        # neighbouring wind values differ by about 1.5 m/s
    for i in range(len(NODES) - 1):
        D[i, 6 + i], D[i, 7 + i] = -1 / 1.5, 1 / 1.5
    for _ in range(steps):
        batch = np.concatenate([x] + [x + np.eye(p)[j] * eps[j] for j in range(p)])
        Y, _, _ = simulate(rd, nom, batch, cmd=np.tile(U, (p + 1, 1)))
        Y = (Y[:, sel] / WEIGHT).reshape(p + 1, k, -1)
        r = (Ym[:, sel] / WEIGHT).reshape(k, -1) - Y[0]
        J = (Y[1:] - Y[0]) / eps[:, None, None]              # [p, k, samples]
        for f in range(k):
            Jf = J[:, f].T
            H = Jf.T @ Jf / 12.0 + np.diag(1 / P ** 2) + D.T @ D     # 12: neighbouring samples are not independent
            g = Jf.T @ r[f] / 12.0 - (x[f] - prior_mean) / P ** 2 - D.T @ (D @ x[f])
            x[f] += np.linalg.solve(H, g)
        x[:, 0], x[:, 4] = np.clip(x[:, 0], 0.2, 3.0), np.clip(x[:, 4], 0.008, 0.3)
    return x


PLANS = {   # name: pulses as (start s, amplitude deg)
    "No pulses": (),
    "One of 8 deg": ((2.9, 8.0),),
    "Three of 4 deg": ((2.9, 4.0), (3.9, 4.0), (4.9, 4.0)),
    "Three of 8 deg": ((2.9, 8.0), (3.9, 8.0), (4.9, 8.0)),
    "Three of 12 deg": ((2.9, 12.0), (3.9, 12.0), (4.9, 12.0)),
}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--flights", type=int, default=30)
    ap.add_argument("--wind", type=float, default=4.0, help="typical steady wind, m/s; also sets the gusts")
    ap.add_argument("--width", type=float, default=0.5, help="length of one pulse pair, s")
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()
    rd, nom = nominal("H242")
    law = dict(rate_gain=45.0, tilt_gain=60.0, schedule_map=True, map_v_ref=80.0)
    k = args.flights
    rng = np.random.default_rng(args.seed)
    truth = np.zeros((k, len(NAMES)))
    truth[:, 0] = np.clip(1 + PRIOR[0] * rng.standard_normal(k), 0.5, 1.6)
    truth[:, 1] = PRIOR[1] * rng.standard_normal(k)
    truth[:, 2] = 1 + PRIOR[2] * rng.standard_normal(k)
    truth[:, 3] = np.log(1.5) + PRIOR[3] * rng.standard_normal(k)
    truth[:, 4] = 0.065 * np.clip(1 + PRIOR[4] * rng.standard_normal(k), 0.4, 1.8)
    truth[:, 5] = PRIOR[5] * rng.standard_normal(k)
    truth[:, 6] = 0.6 * args.wind * rng.choice([-1, 1], k)
    for j in range(1, len(NODES)):
        truth[:, 6 + j] = truth[:, 5 + j] + 0.8 * rng.standard_normal(k) + (0.4 * args.wind if j == 1 else 0) * np.sign(truth[:, 6])
    gust = make_gust(nom, k, args.wind, rng)
    noise = rng.standard_normal((k, len(nom), 4)) * NOISE
    print(f"{k} flights, wind {args.wind:g} m/s, pulse pair {args.width:g} s, steering ends at {nom[-1, 0]:.1f} s")
    print("| Pulses | Tab force, % | Centre of pressure, mm | Normal force, % | Damping, % | Servo lag, ms | Wind, m/s | Tab turning effect, % | Offset, m |")
    print("|---|---|---|---|---|---|---|---|---|")
    s = lambda e: float(np.sqrt(np.mean(np.asarray(e) ** 2)))      # noqa: E731
    print(f"| Before the flight | {100 * s(truth[:, 0] - 1):.0f} | {1e3 * s(truth[:, 1]):.0f} | {100 * s(truth[:, 2] - 1):.0f} "
          f"| {100 * s(np.exp(truth[:, 3] - np.log(1.5)) - 1):.0f} | {1e3 * s(truth[:, 4] - 0.065):.0f} | - | - | - |")
    for name, plan in PLANS.items():
        Y, U, OFF = simulate(rd, nom, truth, law=law, pulses=[(t, a, args.width) for t, a in plan], gust=gust)
        x = fit(rd, nom, Y + noise, U)
        e = x - truth
        # tab moment over the moment that turns the nose into the wind: degrees of airflow held per degree of tab
        arm = rd.cp_from_nose - 0.765
        hold = (x[:, 0] / truth[:, 0]) / ((x[:, 2] * (arm + x[:, 1])) / (truth[:, 2] * (arm + truth[:, 1]))) - 1
        print(f"| {name} | {100 * s(e[:, 0] / truth[:, 0]):.0f} | {1e3 * s(e[:, 1]):.0f} | {100 * s(e[:, 2]):.0f} | {100 * s(np.exp(e[:, 3]) - 1):.0f} "
              f"| {1e3 * s(e[:, 4]):.0f} | {s(e[:, 7:]):.1f} | {100 * s(hold):.0f} | {np.median(np.abs(OFF).max(axis=1)):.1f} |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
