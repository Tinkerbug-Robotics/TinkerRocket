# 67 mm GTV Blue, 2026-12-06 F67: the simulation now flies the flight

**Date:** 2026-12-24<br>
**Flight:** `flight_20261206_180657__9e28ab5c.bin`<br>
**Scope:** simulator and scenario only.  No flight-computer code changed.

This supersedes the conclusions in `README.md` and `STATUS.md` in this
directory.  Those are kept as the record of the earlier audit.

> **Being updated (2026-12-24).**  The numbers below are from before the
> whole-vehicle CFD control force, the as-flown airframe and the corrected
> accelerometer offset went in (the flight's apogee is 125.9 m, not 127.2 m).
> `calibration.json` and `cfd_full_stack.json` are interim until the CFD runs
> finish.

## Result

With the controller on, the simulated flight follows the real one from rail
exit to the end of steering.

| | Flight | Closed-loop simulation | Before |
|---|---|---|---|
| Largest distance from the pad axis, 0.3-4 s | 2.31 m | 2.30 m | 30.8 m |
| Largest tilt, 0.3-4 s | 27.3° | 26.3° | 70° (latched off at 3.46 s) |
| Tilt RMS difference, east / north | | 1.5° / 3.3° | 16.8° total |
| Position RMS difference, east / north | | 0.31 m / 0.28 m | |
| Apogee | 127.2 m | 126.7 m | |
| Steering active | 0.41-4.01 s | 0.43-3.93 s | 0.35-3.46 s |

Over eight sensor seeds the largest offset is 2.25-2.43 m and the largest tilt
25.9-29.0°.  The open-loop replay of the logged fin commands matches to 1.4° /
2.8° in tilt and 0.21 m / 0.37 m in position.

![Flight against the closed-loop simulation and the open-loop replay](dec6_flight_match.png)

Run it from `tinkerrocket-sim/`:

```bash
python3 scripts/run_gtv_blue_20261206.py --plot dec6.png
```

Details of the scenario are in
`tinkerrocket-sim/scenarios/gtv_blue_f67_20261206/README.md`.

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

The term matters: on this vehicle the fin arm is about 1.8 static margins, so
the net sideways force per degree of tab is roughly 0.8 of the tab force with
the right sign and 2.8 with the wrong one.  The flight agrees with the fix.
Refitting the same flight with the old sign fits worse (cost 4490 against 3650)
and only by asking for 0.34 × the CFD control authority and a 4-5 m/s wind at
10-30 m, where the parachute drift shows 7.5 m/s.  With the fix the fit lands on
1.17 × CFD and 7.6-7.7 m/s.

This fix is in the shared physics, so it reaches every vehicle.  One existing
regression is tuned to the old force and now fails:
`tests/test_scenarios.py::test_scenario_a3_station_keep_offset_target`
(RollyPolly III steering to an aim point 15 m off the pad).  With a consistent
tail force that vehicle has about half the yaw authority the test assumed, and
it ends 17.6 m from the aim point instead of under 7.5 m.  The test is left as
written; it needs re-baselining for the corrected plant.

### 3. The wind was from the east, 7.5-9 m/s

The earlier work used no wind or 4 m/s from the west.  The rocket leaned east
because it weathercocked into an east wind, not because it was blown east:

- under parachute it drifted west at 6-10 m/s;
- in the coast the tilt follows atan(wind / climb rate) for an east wind of
  that size;
- fitted to the ascent alone, the wind comes out at 7.6-9.1 m/s from 80-93°
  between 10 and 125 m.

In calm air the same simulated flight tilts 5°, not 27°.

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

### 6. Thrust and drag

The catalog F67W curve takes the simulated rocket to 147 m; the flight reached
127 m.  The component drag build-up gives Cd 0.82, the coast accelerometer
0.26-0.46.  The scenario now rebuilds the thrust from the boost's axial
accelerometer and scales drag to the coast (0.31).

For height the reference is the accelerometer integrated through the EKF
attitude.  It reaches 127.2 m, the barometer 128.5 m, and it tracks the raw
GNSS Doppler; the flight EKF's own climb rate sits up to 2 m/s high in mid
coast and its apogee about 3.5 m high.

## Plant corrections fitted to the flight

Open-loop output-error fit (`tinkerrocket-sim/scripts/fit_gtv_blue_20261206.py`)
of the logged-command replay to attitude, body rates, horizontal velocity and
position, and coast axial acceleration, with the wind profile estimated in the
same fit.

| Parameter | Fitted | Against |
|---|---|---|
| Pitch/yaw tab moment and force | 1.17 × | the profile's CFD-derived `Kt`, `Kf` |
| Normal-force slope | 0.65 × | `CNa` 16.96 |
| Centre of pressure | +2 mm | not significant |
| Pitch/yaw damping | 5.0 × | |
| Axial drag | 0.31 × | component build-up |
| Thrust line offset | 2.0 mm | body-fixed moment during the burn |

The uncalibrated profile with the fixes above and a rough 4-9 m/s east wind
(`--no-calibration`) already keeps the rocket within 3.0 m and 35° of tilt, so
the structural fixes do most of the work; the calibration closes the rest.  These are one flight's
numbers and the wind shares the fit with normal force and damping, so they are
kept in the scenario's `calibration.json` and the vehicle profile is unchanged.
The earlier search over control authority down to 0.2 × was compensating for
the yaw-force sign: with that sign the flight does ask for about a third of the
CFD authority.  With it corrected, the flight supports authority slightly above
the CFD value.

## What the flight says about the controller

- With the fins neutral the simulated rocket ends 10.2 m from the pad axis by
  4 s; steering held it to 2.3 m.  The station-keep law was working against an
  8 m/s crosswind.
- The 27° of tilt was not a control problem.  It is the angle a stable rocket
  takes in that wind as it slows, and the controller cannot remove it with the
  authority it has.
- Steering ended at 4.0 s on the 15 m/s speed gate, not on a tilt latch.

## Still open

- The first north swing after rail exit (+9° at 0.5 s, -11° at 0.8 s) is about
  half reproduced.  Candidates: rail tip-off, a gust at rail exit, thrust
  misalignment larger than the fitted offset.
- The flight's tilt-latch limits were not logged; 45° is assumed.
- Lift-off mass is the profile's 1.03 kg.  The as-flown impulse comes out at
  57.9 N·s against the catalog's 62.0; a heavier rocket with a nominal motor
  fits the accelerometer equally well.
- One flight.  The corrections should be checked against another guided flight
  before they go into the vehicle profile.
