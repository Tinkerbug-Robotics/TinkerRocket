# 67 mm GTV Blue: rate damping and boost tilt hold against the flown law

**Date:** 2026-12-24<br>
**Test bed:** the closed-loop match of the 2026-12-06 F67 flight ([FLIGHT_MATCH.md](FLIGHT_MATCH.md))<br>
**Scope:** simulator only.  No flight-computer code changed.

## Recommendation

Fly the station-keep law as it is, plus two terms per axis:

    fin = flown command - k_rate * (q_ref/q) * tilt rate - k_tilt * tilt   (k_tilt while the motor burns)

with `k_rate` 10 deg per rad/s at 35 m/s and `k_tilt` 60 deg per rad (1 deg of fin per degree of tilt).
In the simulated Dec 6 flight the largest offset from the pad axis falls from 2.6 m to 1.0 m, the
fins no longer saturate, and tilt does not rise.  More important for the next vehicle, it keeps
working on plants where the flown law goes unstable.

Before it flies: measure the servo's lag, and check the gains again on the next airframe's own model.

## What limits the flown law

`a = -0.8 * position - 1.5 * velocity`, clamped at 20 m/s2, rotated into the body, times 4 deg per
m/s2, clamped at 15 deg per fin.  It steers above 25 m/s after 0.25 s, until the speed falls below
15 m/s.  It uses neither attitude nor body rate.

- **Authority.**  At full deflection the trimmed vehicle can pull 3.3 m/s2 at 47 m/s, 1.8 at 35 and
  0.6 at 20, so the 20 m/s2 clamp never acts.  The fixed 4 deg per m/s2 delivers 87 % of the
  commanded acceleration at 47 m/s and 16 % at 20 m/s.
- **The offset starts in the boost.**  The nose turns 11 deg into the wind and thrust turns that into
  3.6 m/s of sideways velocity.  The law sees the velocity only once it is there, then saturates the
  fins from 0.71 to 1.35 s removing it.
- **Little damping.**  The airframe's damping ratio is 0.2 with the fitted damping and 0.09 with
  Barrowman's, and the law takes some of it away.  With the servo's lag, 1.2 times the loop gain
  makes the late boost unstable.

## Comparison

`python3 scripts/compare_gtv_blue_laws.py --max-fin-deg 15` from `tinkerrocket-sim/`: both laws with the
flight's 15 deg fin limit.  Medians, worst seed in
brackets; 8 sensor seeds for Dec 6, 4 for the others.  "Offset" and "tilt" are the largest between
0.3 and 4 s.

| Case | Offset, m: flown | new | Tilt, deg: flown | new | Apogee, m: flown | new | Fin RMS, deg: flown | new | Saturated: flown | new |
|---|---|---|---|---|---|---|---|---|---|---|
| Dec 6 | 2.63 (2.74) | **0.97** (1.45) | 27.6 | 26.0 | 124.8 | 128.6 | 7.4 | 4.3 | 26 % | 0 % |
| Calm air | **0.97** (1.46) | 1.21 (1.69) | 7.0 | 3.6 | 127.8 | 128.8 | 3.5 | 2.9 | 0 % | 0 % |
| Wind x1.5 | 6.28 (6.44) | **2.30** (2.44) | 34.6 | 34.7 | 123.3 | 127.1 | 10.6 | 7.3 | 87 % | 27 % |
| Ground gust, 6 m/s from north below 25 m | 2.93 (3.30) | **1.77** (2.05) | 27.3 | 25.4 | 124.4 | 127.6 | 8.2 | 5.9 | 12 % | 10 % |
| Light turbulence | 1.93 (2.53) | **1.42** (1.62) | 27.8 | 25.5 | 125.6 | 128.6 | 6.5 | 4.4 | 12 % | 3 % |
| Control force x0.5 | 4.73 (4.83) | **2.35** (2.58) | 26.3 | 24.7 | 125.3 | 126.8 | 10.7 | 8.5 | 88 % | 10 % |
| Control force x1.7 | 1.89 (1.99) | **1.29** (1.72) | 30.7 | 26.2 | 117.6 | 128.8 | 6.6 | 2.8 | 17 % | 0 % |
| Damping at 1.0 x Barrowman | 3.37 (3.50) | **1.01** (1.33) | 27.4 | 25.3 | 122.2 | 128.3 | 8.6 | 4.5 | 40 % | 0 % |
| Force x1.7, damping x1.0 | 2.45 (3.03), latched | **1.09** (1.62) | 49.1 | 26.0 | 99.1 | 128.7 | 9.7 | 2.8 | 38 % | 0 % |
| Force x0.5, damping x1.0 | 6.89 (6.99) | **3.03** (3.29) | 29.7 | 25.4 | 124.2 | 125.7 | 10.7 | 10.3 | 92 % | 35 % |
| No servo lag | 2.09 (2.17) | **0.93** (1.45) | 27.6 | 25.0 | 125.4 | 128.9 | 6.7 | 4.0 | 19 % | 0 % |
| Servo delay 50 ms | 2.88 (2.97) | **1.05** (1.45) | 26.4 | 25.3 | 124.7 | 128.4 | 7.8 | 4.5 | 31 % | 0 % |

"Latched": the flown law trips the 45 deg tilt latch and steering ends at 2.6 s.

Linear margins with the servo lag, worst over the steered speeds:

| Plant | Flown: gain / delay | New: gain / delay |
|---|---|---|
| As calibrated | x1.2 / 109 ms | x7.9 / 158 ms |
| Damping at 1.0 x Barrowman | unstable | x9.9 / 81 ms |
| Control force x1.7 | unstable | x4.7 / 86 ms |
| Force x1.7, damping x1.0 | unstable | x5.9 / 39 ms |
| Force x0.5, damping x1.0 | unstable | unstable, slowly |

The last one is a slow divergence in the boost (about 0.5 per second, against half a second of
powered steering): fins that weak cannot stop thrust from amplifying a lean.  The flights above
include it.

### Fin limit: 20 deg for the next flights

Chosen on 2026-12-25.  **A 20 deg fin makes 13.5 N in the CFD, 16.4 N on a finer mesh, and only 11.8 N there with
the hinge gap open as drawn, not the simulator's 19.6 N.  Going from 15 to 20 deg adds 32 % in the time-accurate runs
(gap closed).**  Full-vehicle CFD, 95 m/s, zero angle of attack, one tab
deflected, average side force (2026-12-28):

| Solver | 10 deg | 15 deg | 20 deg | Gain, 15 to 20 |
|---|---|---|---|---|
| Incompressible, SIMPLEC: swings, at 20 deg between 16 and 21 N | 10.4 N | 13.9 N | 19.0 N | 37 % |
| Compressible, SIMPLE | 8.1 N | 10.9 N | 13.6 N | 26 % |
| Incompressible, SIMPLE | 9.9 N | 12.8 N | 13.5 N | 6 % |
| **Incompressible, time-accurate** | **9.5 N** | **10.2 N** | **13.5 N** | **32 %** |
| Incompressible, SIMPLE, finer mesh | | 12.7 N | 16.4 N | 30 % |
| Incompressible, time-accurate, finer mesh | | | 16.4 N | |
| Incompressible, SIMPLE, third mesh | | | 16.0 N | |
| Incompressible, SIMPLE, finer mesh, hinge gap open | | | 11.8 N | |
| The simulator, 0.98 N per degree | 9.8 N | 14.7 N | 19.6 N | 33 % |

- **On the first mesh, use the time-accurate row.**  The steady solvers agree at 20 deg but not at 10 and 15: a steady run can
  look settled and hold the wrong level.  The time-accurate runs start from the first row, and their last 10 ms are
  averaged; there the 1 ms averages stay within 9.1-9.8 N at 10 deg and 9.8-10.4 N at 15 deg.
- **The finer mesh is fine enough for side force.**  Cells 1.26 times smaller in each direction raise 20 deg from 13.5 to 16.4 N, but leave the
  steady 15 deg force where it was (12.8 and 12.7 N).  The time-accurate run at 20 deg on that finer mesh gives
  16.4 N too (16.2-16.6 N over its last 10 ms).  A third mesh, another 1.21 times smaller, gives 16.0 N at 20 deg (2 % lower;
  it wanders between 15.8 and 16.2 N per 100 iterations and was at the low end when it stopped).  Its drag is 7 % lower and
  its force at the servo arm 8 % lower, so the finer mesh reads those two somewhat high.  Checked at 20 deg with the hinge
  gap closed only.  The other angles follow with the gap open and will replace this table.
- **The hinge gap matters.**  Every other row has the gap between tab and fin closed, because its cells are too large for it.
  With the gap open as drawn (0.2-0.4 mm past the tab nose at 20 deg), air runs through it at about 70 m/s and the
  suction ahead of the hinge falls by more than half: 28 % less side force, almost all of it lost on the fixed fin.
  Drag is 2 % higher and the force at the servo arm 2 % lower.  One steady run at 20 deg so far.

The flight cannot choose between the rows: the wind under the parachute favours the simulator's value, while the fit
that allows a ground gust wants 0.80 x.

New law, largest offset in m at a 15 / 20 deg limit, median of three seeds, with the force following each row:

| Force | Dec 6 | Wind x1.5 | Force x0.5, damping x1.0 |
|---|---|---|---|
| Simulator, linear | 0.96 / 0.96 | 2.28 / 1.38 | 2.99 / 2.49 |
| Incompressible, SIMPLEC | 0.98 / 0.98 | 2.48 / 1.45 | 3.18 / 2.55 |
| Compressible, SIMPLE | 1.24 / 1.24 | 3.90 / 2.65 | 4.89 / 3.81 |
| Incompressible, SIMPLE | 0.98 / 0.98 | 2.87 / 2.46 | 3.65 / 3.37 |
| The same with 13.4 N at 15 deg, its last 100 iterations (1 % gain) | 0.97 / 0.97 | 2.66 / 2.42 | 3.40 / 3.28 |
| Incompressible, time-accurate | 1.09 / 1.09 | 4.15 / 2.64 | 5.09 / 3.78 |

So 20 deg is never worse than 15 deg here, and in strong wind it is 0.2-1.5 m better.  The table below uses the
simulator's linear force.  The same script without the option flies both laws at 20 deg:

| Case | Offset, m: flown, 15 | 20 | new, 15 | 20 | Tilt, deg: flown, 15 | 20 | new, 15 | 20 |
|---|---|---|---|---|---|---|---|---|
| Dec 6 | 2.63 | 2.26 | 0.97 | 0.97 | 27.6 | 28.3 | 26.0 | 26.0 |
| Wind x1.5 | 6.28 | 4.76 | 2.30 | **1.42** | 34.6 | 38.4 | 34.7 | 36.0 |
| Ground gust | 2.93 | 2.75 | 1.77 | 1.69 | 27.3 | 27.9 | 25.4 | 25.4 |
| Light turbulence | 1.93 | 1.77 | 1.42 | 1.34 | 27.8 | 28.0 | 25.5 | 25.5 |
| Control force x0.5 | 4.73 | 3.85 | 2.35 | 2.23 | 26.3 | 27.0 | 24.7 | 24.8 |
| Force x0.5, damping x1.0 | 6.89 | 5.21 | 3.03 | 2.57 | 29.7 | 29.0 | 25.4 | 25.7 |
| Force x1.7, damping x1.0 | 2.45 (3.03) | 2.70 (4.31) | 1.09 | 1.09 | 49.1 | 47.7 | 26.0 | 26.0 |

With the linear force, the new law gains where it saturated and is unchanged elsewhere.  The flown law gains too, but the limit does not
help its stability: on the plant that breaks it, the worst seed goes from 3.0 to 4.3 m.

Not covered: the limit is reached near 45 m/s with the vehicle 8-11 deg off the airflow, where the tab could stall
at a different deflection than in the CFD.  As drawn, the tab clears the fin by only 0.2 mm at 20 deg, so check a real one by hand.

`make_config` uses 20 deg for `rate_tilt` and keeps 15 deg for `flown`, so the flight match is unchanged.

### Where the new law is worse

- **Calm air:** 1.21 m against 0.97 m.  Damping slows the correction of the lean at the rail exit.
- **Offset at apogee:** 2.6 m against 1.2 m on Dec 6, and larger in most windy cases.  Both laws are
  carried downwind at 1.0-1.2 m/s late in the coast, when the fins have almost no authority.  The
  flown law starts that drift from its 2.5 m overshoot upwind, so the two cancel; the new law starts
  it from about 0.5 m.
- **Servo activity:** with no servo lag the fins travel 136 deg against 49, from gyro noise through
  the rate gain.  With the lag they travel less than the flown law's (36 against 45).

## What this rests on

- **The servo.**  The flight's servos were PTK 7308s, and one of the next two airframes will use
  them.  The model is a 32.5 ms lag taken from the data-sheet speed (0.065 s per 60 deg) plus an
  assumed 20 ms delay.  Neither is measured.  The law tolerates 50 ms of delay here; with strong
  fins and low damping its reserve is 39 ms beyond the lag, so a slower servo needs a new check.
- **The flight match uses no servo lag,** and its fitted damping may hide some.  With the lag the
  flown law gives 2.6 m where the flight had 2.3 m; without it, 2.1 m.
- One flight, estimated masses, no angle-of-attack CFD: see FLIGHT_MATCH.md.  The gains were chosen on
  this vehicle and motor.

## Other laws tried

Scratch versions, same test bed, 3 seeds, 30 ms lag and 20 ms delay.

| Law | Offset, m | Tilt, deg | Saturated | |
|---|---|---|---|---|
| Flown, fin gain scaled by 1/q | 3.4 | 30 | 57 % | more gain with no damping: unstable |
| Flown + rate damping only | 1.3 | 25 | 0 % | the tilt hold takes this to 0.9 |
| `pitch_yaw_inner.py` as written | 23 | 56 | 96 % | diverges, see below |
| `pitch_yaw_inner.py`, signs and gains redone | 1.2 | 38 | 27 % | up to 47 deg in wind x1.5 |
| Full state feedback (LQR), tilt term in the boost only | 0.8 | 32 | 9 % | twice the fin travel, 44 deg in wind x1.5 |

`control/pitch_yaw_inner.py` was tuned on the earlier plant, whose yaw was inverted.  On the
corrected one four of its eight terms push the wrong way: the acceleration command on both axes, and
velocity and body rate in pitch.  It is unchanged; do not use `pn_inner_mode="3state"` as it is.

## What the flight code would need

All in the flight computer; `TR_FlightStabilization` (the submodule) does not change.

1. `main.cpp`, right after `pitch_fin` / `yaw_fin` are computed from `accel_to_fin_deg` and before
   they are stashed for the log: add the two terms.  The inputs are already there: `quat`, `speed`,
   `burnout_detected`, and `ekf.getRotRateEst()` for the body rates.  `control/rate_tilt.py` is the
   reference, signs included (the pitch tilt rate is **minus** q).
2. Two settings with an NVS key, a range check and a config default, next to `pn_accel_to_fin`.
   Zero for both is the flown law, so that should be the default until the bench check is done.
3. The settings in the app's flight-stabilization message and in the log, so a flight records what it
   flew.  That changes a message layout, so app and flight computer have to move together.
4. Skip the damping term if the rate is not finite; the existing EKF-health and stale-IMU gates cover
   the rest.
5. A host test that checks each term's sign for a tilt and a rate on both axes, and a bench check with
   the vehicle in hand: turn the nose, and the fins must push it back.

Air density can be left at the sea-level value: at these heights it moves the damping gain by 1 %.
