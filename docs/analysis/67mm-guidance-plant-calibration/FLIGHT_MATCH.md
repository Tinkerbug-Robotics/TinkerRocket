# 67 mm GTV Blue, 2026-12-06 F67: the simulation now flies the flight

**Date:** 2026-12-24<br>
**Flight:** `flight_20261206_180657__9e28ab5c.bin`<br>
**Scope:** simulator and scenario only.  No flight-computer code changed.

This supersedes the conclusions in `README.md` and `STATUS.md` in this
directory.  Those are kept as the record of the earlier audit.

## Result

With the controller on, the simulated flight follows the real one from rail
exit to the end of steering.  The simulated vehicle is the one that flew (the
CAD full stack), its control force is the full-body CFD's with nothing scaled,
and the wind the match needs is the wind the flight measured under its
parachute.

| | Flight | Closed-loop simulation (median and spread, 8 sensor seeds) |
|---|---|---|
| Apogee | 125.9 m at 5.42 s | 125.3 m (124.9-125.9) at 5.44 s |
| Top speed | 47.5 m/s | 47.5 m/s (47.4-47.6) |
| Largest distance from the pad axis, 0.3-4 s | 2.31 m | 2.10 m (1.98-2.21) |
| Largest tilt, 0.3-4 s | 27.3° | 28.0° (26.3-29.9) |
| Steering active | 0.41-4.01 s | 0.43-3.89 s |

| RMS difference from the flight, 0.3-4 s | Closed loop (median) | Open-loop replay |
|---|---|---|
| Tilt toward east / north | 1.3° / 3.3° | 1.1° / 2.8° |
| Position east / north / up | 0.26 / 0.42 / 0.31 m | 0.24 / 0.37 / 0.14 m |
| Velocity east / north / up | 0.32 / 0.49 / 0.16 m/s | 0.31 / 0.33 / 0.09 m/s |

![Flight against the closed-loop simulation and the open-loop replay](dec6_flight_match.png)

Run it from `tinkerrocket-sim/`:

```bash
python3 scripts/run_gtv_blue_20261206.py --plot dec6.png
```

Details of the scenario are in
`tinkerrocket-sim/scenarios/gtv_blue_f67_20261206/README.md`.

## How much of the match is prediction

The match is not a blind prediction.  Some inputs were measured or computed
independently of the trajectory, and some were fitted to it:

| Input | Where it comes from |
|---|---|
| Airframe shape, lengths, fin planform | CAD full stack |
| Control force of a tab, and where it acts | full-body CFD, held at 1.0 × |
| Normal force and centre of pressure | Barrowman on the CAD shape; the fit moves them by 4 % and 0 mm |
| Thrust | boost accelerometer × estimated mass; 61.8 N·s against 62.0 for a catalog F67W |
| Mass, CG, inertia | **estimated**: CAD volumes with OpenRocket part masses.  Nothing was weighed and the vehicle did not survive |
| Wind | fitted; checked against the parachute drift |
| Pitch/yaw damping | **fitted**, 2.3 × Barrowman |
| Drag | **fitted** to the coast accelerometer, 0.45 × the component build-up |
| Thrust line offset | **fitted**, 1.7 / 2.9 mm |

Taking the fitted parts away one at a time (closed loop, default seed):

| | Apogee | Largest offset | Tilt RMS east / north |
|---|---|---|---|
| Flight | 125.9 m | 2.31 m | |
| As calibrated | 125.5 m | 2.03 m | 1.3° / 3.3° |
| Damping at 1.0 × | 122.6 m | 2.55 m | 1.4° / 4.8° |
| No thrust offset | 124.5 m | 2.93 m | 1.1° / 2.9° |
| Parachute wind instead of the fitted wind | 125.2 m | 2.28 m | 2.2° / 4.4° |
| All three, and Barrowman uncorrected | 120.9 m | 4.02 m | 3.5° / 5.2° |

The last row is what the simulator would have said with only drag and thrust
taken from the flight: the right behaviour, 4 % low in apogee and 1.7 m more
offset.  That is the better guide to what it can predict for a new vehicle.

## The control force

A deflected tab is a flap.  Most of the force it makes is on the fin ahead of
it, not on the tab itself: 0.31 N per degree on the tab surface, **0.98 N per
degree on the whole vehicle** (95 m/s, one tab).  The vehicle profile carried a
tab-surface value (0.46 N per degree), under half of the real one.

The flight can tell the two apart.  Attitude alone trades control force against
wind, but the wind was measured: the GNSS velocity under the parachute, 7 to
12 s after the ascent passed the same heights.  Refitting everything else with
the control force held at different values:

| Control force | East wind needed at 20 / 40 / 62 m | Fit cost |
|---|---|---|
| **Measured under the parachute** | **7.1 / 7.7 / 7.4 m/s** | |
| CFD, whole vehicle (used) | 7.2 / 7.5 / 7.2 m/s | 3210 |
| Old tab-surface value, 0.47 × | 4.7 / 5.0 / 5.5 m/s | 3608 |
| Left free: goes to 1.68 × | 10.3 / 10.3 / 9.1 m/s | 3083 |

The parachute wind was not given to these fits.

These runs have the hinge gap closed.  Later CFD with the gap open gives about
0.58 x this force; see the next section.

### The CFD runs

Full stack at 95 m/s and zero angle of attack, one tab at 0° and at +10°
(OpenFOAM simpleFoam, k-omega SST).  As first left, both had stopped early (134
and 174 of 300 iterations) with the forces still moving, and the 0° run's
turbulence field had diverged (omega above 1e32), so its forces were not
usable.  The +10° run was resumed to 800 iterations; the 0° run was repeated
from the start to 800 with limited diffusion schemes and its turbulence field
stayed bounded.  The +10° run was then continued to 1100 with the same schemes.
The original case folders were not changed.

The numbers here average the last 300 iterations of each, with matching schemes.
The 0° forces are flat to 0.04 N over the last 400 iterations.  The +10° run
keeps a slow oscillation of about ±0.5 N in side force, so the control force is
an average: 0.97-0.99 N per degree over the last 100, 200 or 300 iterations,
with either set of schemes for the +10° run.

What the CFD does not cover: there are no angle-of-attack cases, so normal
force, centre of pressure and damping are still Barrowman's.  Its drag is not
used either.  It gives a zero-deflection axial coefficient of 0.60 where the
coast accelerometer gives about 0.35, and 5.0e-4 per deg² for a deflected tab
where the flight gives 2.9e-4.

## Trial, 2026-12-30: open hinge gap and body lift

**Not adopted.**  `calibration.json` and every result above are unchanged; the
trial is `calibration_trial_open_gap.json`, flown with
`run_gtv_blue_20261206.py --calibration`.

**Why.**  Steady CFD on a finer mesh with the gap between tab and fin open as
drawn gives -0.4, 3.0, 5.5, 8.2 and 11.8 N at 0, 5, 10, 15 and 20 deg (95 m/s).
The slope from 0 to 15 deg is 0.57 N per degree, 0.58 x the value used here.  A
time-accurate check at 15 deg was still running when this was written.  The
trial assumes the force acts at the same station as with the gap closed.

**Body lift.**  Barrowman gives the body tube no lift.  The simulator now has the
usual crossflow term, CN = K (planform / reference area) sin^2(alpha) at the
planform's centroid (`body_lift_K`, 0 by default, 1.1 by the textbook).  On this
airframe the planform is 20 reference areas, centred ahead of the CG.

Everything else re-fitted in each row.  "Gust" frees the wind at 2 m:

| Control force | Body lift | Gust | Fit cost | CNa | CP shift | East wind at 20 / 40 / 62 m |
|---|---|---|---|---|---|---|
| **Measured under the parachute** | | | | | | **7.1 / 7.7 / 7.4 m/s** |
| 1.0 x (adopted) | no | no | 3210 | 1.04 x | -1 mm | 7.2 / 7.5 / 7.2 |
| 1.0 x | yes | no | 3342 | 0.94 x | +54 mm | 7.1 / 7.3 / 7.1 |
| 0.58 x | no | no | 3488 | 1.27 x | -51 mm | 5.2 / 5.5 / 5.9 |
| 0.58 x (the trial file) | yes | no | 3542 | 1.21 x | -28 mm | 5.1 / 5.4 / 5.8 |
| 1.0 x | no | yes | 2512 | 1.24 x | -5 mm | 6.2 / 6.6 / 6.6 |
| 1.0 x | yes | yes | 2463 | 1.13 x | +38 mm | 6.4 / 6.6 / 6.6 |
| 0.58 x | no | yes | 2515 | 1.53 x | -53 mm | 4.9 / 5.0 / 5.5 |
| 0.58 x | yes | yes | 2399 | 1.44 x | -33 mm | 5.0 / 5.0 / 5.4 |

With Barrowman's CNa and CP held and the control force free, the flight picks
1.05 x without body lift and 0.69 x with it (0.99 x and 0.65 x with the gust).

Closed loop, median and spread over the same 8 sensor seeds:

| | Flight | Adopted | Trial |
|---|---|---|---|
| Apogee | 125.9 m | 125.4 m (124.8-125.7) | 126.1 m (125.8-126.3) |
| Largest offset | 2.31 m | 2.00 m (1.73-2.35) | 2.07 m (1.83-2.28) |
| Largest tilt | 27.3 deg | 27.4 deg (25.8-30.4) | 27.8 deg (26.6-29.3) |
| Tilt RMS east / north | | 1.4 / 3.1 deg | 1.4 / 3.0 deg |

**What it says.**

- The flown path does not separate the two forces: both reproduce it.
- The fit cost does not either.  The full force is 9-10 % better without the
  gust, the open-gap force 3 % better with the gust and body lift.
- The wind is the one clear mark against the open-gap force: it needs about
  2 m/s less than the parachute drift showed.  That drift was measured 7 to 12 s
  after the ascent, so a lull is possible but nothing supports one.
- Body lift explains only part of what the open-gap fit asks for: the CP shift
  falls from -51 to -28 mm.  The rest could be an error in the estimated CG.

An angle-of-attack CFD case with the tabs straight would settle the normal force
and the CP, and leave the control force as the only unknown.

## What was wrong

In order of effect on the control-on run.

### 1. The yaw flip closed the loop with positive feedback

The earlier audit negated `Kt_yaw` and `Kf_yaw` because the simulated yaw plant
looked inverted against the flight.  It was not.  The simulator's body axes are
forward-left-up (its docstrings said forward-right-down), so a positive
simulated yaw rate is nose-left while the flight computer's positive yaw rate is
nose-right.  Pitch happens to read the same way in both, which is why only yaw
looked wrong.

Checked directly against the gyro: in the flight a positive yaw command turns
the nose toward body-right and a positive pitch command toward body-down, and
the unflipped profile does the same through the simulator's fin mapping.  With
the flip the simulated yaw loop pushed away from its target, and the run ended
at the 45° latch.

The raw IMU records are a second trap: their y and z are negated relative to
the EKF body frame (the body rates implied by the EKF quaternion regress on the
logged gyro as diag(+1.006, -0.991, -0.995)).  That is the likely source of the
GNSS-against-IMU lateral acceleration disagreement noted in `README.md`.

### 2. The yaw control force pointed the wrong way

In `sixdof.py` the tab's direct side force in yaw had the same sign as the yaw
moment, as if the tabs were ahead of the CG.  The fins are behind it, so the
force and the moment have to come from one tail force: pushing the tail left
turns the nose right.  Pitch was already consistent.  Fixed, with a test
(`tests/test_fin_forces.py`).

The flight agrees with the fix.  Refitting it with the old sign (done with the
earlier airframe and control force) fitted worse and needed a 4-5 m/s wind at
10-30 m, where the parachute drift shows over 7 m/s.

This fix is in the shared physics, so it reaches every vehicle.  One existing
regression was tuned to the old force,
`tests/test_scenarios.py::test_scenario_a3_station_keep_offset_target`
(RollyPolly III steering to an aim point 15 m off the pad).  With a consistent
tail force that vehicle has about half the yaw authority the test assumed; the
test has been re-baselined for the corrected plant.

### 3. The wind was from the east, 7-8.5 m/s

The earlier work used no wind or 4 m/s from the west.  The rocket leaned east
because it weathercocked into an east wind, not because it was blown east:

- under parachute it drifted west at 6-10 m/s;
- in the coast the tilt follows atan(wind / climb rate) for an east wind of
  that size;
- fitted to the ascent alone, the wind comes out at 6.9-8.5 m/s from 80-99°
  between 10 and 125 m.

In calm air the same simulated flight tilts 6°, not 27°.

### 4. No rail, and a nominal launch attitude

The simulation released the rocket at zero speed.  The flight left a 2.0 m rail
at 15.5 m/s, 0.29 s after first motion, from a logged pad attitude of 86.5°
leaning north.  `SixDOF.set_launch_rail` now holds attitude and lateral
position until the rocket has travelled the rail, and the scenario starts from
the logged pad quaternion.

### 5. The simulated navigation started cold

Two things in `closed_loop_sim.py` made the simulated station-keep law steer
against errors the flight did not have:

- the station-keep origin was taken when the EKF initialised, not at launch, so
  with a pad warm-up it was whatever the estimate was seconds earlier;
- with no warm-up the EKF's velocity started from one noisy GNSS sample.

The origin is now taken at launch and the scenario gives the EKF 5 s on the pad.
Also, the simulated accelerometer did not feel the control-fin force while
flight stabilization was steering; it does now.

### 6. The wrong airframe

The vehicle profile is an OpenRocket model 0.835 m long.  The vehicle that flew
is 1.1465 m: a 0.60 m body tube and a 0.25 m nose on the same fin can.  The CFD
was meshed from that CAD, and the launch video scaled by the flight log gives
1.07-1.20 m.  The longer vehicle has twice the pitch inertia, nearly twice the
static margin and 1.6 times the control arm:

| | Profile (OpenRocket) | As flown (CAD, estimated masses) |
|---|---|---|
| Length | 0.835 m | 1.1465 m |
| Lift-off mass | 1.03 kg | 1.095 kg (1.05-1.20) |
| CG from the nose tip, lift-off | 0.555 m | 0.717 m |
| Pitch inertia, lift-off | 0.054 kg m² | 0.115 kg m² (0.109-0.137) |
| Barrowman CNα / CP | 16.96 / 0.680 m | 17.34 / 0.949 m |
| Static margin, burnout | 2.0 calibres | 3.6 calibres |
| Control arm | 0.22 m | 0.36 m |

With the profile's airframe the same fit needs the normal force cut to 0.81 ×,
the centre of pressure moved 22 mm and 0.8-1.7 m/s more wind than was measured.

The scenario builds this vehicle from `airframe_asflown.json`.  The profile
keeps its OpenRocket model, with a warning.

### 7. Thrust, drag and the height reference

The catalog F67W curve and the component drag build-up do not reproduce this
flight's climb.  The scenario rebuilds the thrust from the boost's axial
accelerometer, takes drag from the coast (0.45 × the build-up, plus a drag term
for deflected tabs), and has no drag from angle of attack.

The height reference is the accelerometer integrated through the EKF attitude.
Its axial offset is -0.03 ± 0.03 m/s² from the raw GNSS Doppler, and the
accelerometer reads gravity on the pad to 0.01.  An earlier version of this
note used -0.12, which put the apogee 1.4 m too high (127.2 m) and hid a sixth
of the drag; the pad and the GNSS both rule it out.  The barometer cannot settle
the last metre or two, because the air temperature was not recorded: it gives
126 m for 5 °C air and 130 m for 15 °C.

## Still open

- **The first north swing after rail exit** (+9° at 0.5 s, -11° at 0.75 s) is
  only partly reproduced, and it is most of the north tilt error.  It starts at
  0.29 s, before steering does, so the controller did not cause it.  The likely
  cause is a gust near the ground: freeing the wind at 2 m gives about 6 m/s
  from the north-east there and cuts the fit cost from 3210 to about 2500, while
  a kick at rail exit does much less.  It is not in the calibration, because
  nothing measured the wind at that height and it does not improve the
  closed-loop match (apogee falls 5 m low).  Reproduce with
  `fit_gtv_blue_20261206.py --free-ground-wind --dry-run`.
- With that gust allowed, the flight no longer asks for more control force than
  the CFD: 0.80 ± 0.04 × instead of 1.68 ×.
- **Damping at 2.3 ×** has no independent support.  Inertia errors, unmodelled
  servo behaviour and the missing gust could all hide in it.
- **The north wind** disagrees with the parachute drift: about 1 m/s toward the
  south against 1-2 m/s toward the north.
- Masses are estimates.  Over the plausible range the normal-force factor moves
  between about 0.87 and 1.22 and the wind by about 1 m/s (trial fits made before
  the final CFD numbers).
- The flight's tilt-latch limits were not logged; 45° is assumed.
- One flight.  Another guided flight, of a vehicle that has been weighed and
  balanced, is the real test.

## For the next vehicle

What would have removed most of the uncertainty here: lift-off mass and CG
measured on the day, pitch inertia from a swing test, air temperature and
surface wind at the pad, and CFD cases at a few degrees angle of attack.

## What the flight says about the controller

- With the fins neutral the simulated rocket ends 11.3 m from the pad axis by
  4 s; steering held it to 2.3 m.  The station-keep law was working against an
  8 m/s crosswind.
- The 27° of tilt was not a control problem.  It is the angle a stable rocket
  takes in that wind as it slows, and the controller cannot remove it with the
  authority it has.
- Steering ended at 4.0 s on the 15 m/s speed gate, not on a tilt latch.
