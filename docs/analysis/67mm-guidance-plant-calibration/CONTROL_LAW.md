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

`python3 scripts/compare_gtv_blue_laws.py` from `tinkerrocket-sim/`.  Medians, worst seed in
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
