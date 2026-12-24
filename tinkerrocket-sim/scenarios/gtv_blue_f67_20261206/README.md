# GTV Blue 67 mm — 2026-12-06 F67 flight-match scenario

The 2026-12-06 CENJARS flight of the 67 mm GTV Blue on an F67W, set up so the
simulator flies it as it was flown and can be compared with the log sample by
sample.  It needs no files outside this repository.

> **Being updated (2026-12-24).**  The numbers below are from before the
> whole-vehicle CFD control force, the as-flown airframe and the corrected
> accelerometer offset went in (the flight's apogee is 125.9 m, not 127.2 m).
> `calibration.json` and `cfd_full_stack.json` are interim until the CFD runs
> finish.

The simulator C++ extensions must be built first, from the repository root:

```bash
git submodule update --init --checkout tinkerrocket-idf/components/TR_FlightStabilization
cd tinkerrocket-sim
python3 setup.py build_ext --inplace
```

## Run

From `tinkerrocket-sim/`:

```bash
python3 scripts/run_gtv_blue_20261206.py
```

That runs two cases against the flight and prints a JSON summary:

- **closed loop** — the flight controller (station-keep, direct map, roll rate
  PID) steering the simulated rocket through the simulated sensors and EKF;
- **open-loop replay** — the flight's logged fin commands flown through the same
  plant, with the roll rate forced to the flight's.

`vs_flight` in the summary is simulation minus flight over 0.3-4.0 s after
launch (rail exit to the end of steering): RMS and worst difference per channel.

```bash
# comparison figure (flight, closed loop, open-loop replay)
python3 scripts/run_gtv_blue_20261206.py --plot dec6.png

# one case only
python3 scripts/run_gtv_blue_20261206.py --mode closed-loop
python3 scripts/run_gtv_blue_20261206.py --mode open-loop

# what-ifs
python3 scripts/run_gtv_blue_20261206.py --wind none          # calm air
python3 scripts/run_gtv_blue_20261206.py --no-control         # fins neutral
python3 scripts/run_gtv_blue_20261206.py --wind-speed 4 --wind-from-deg 270
python3 scripts/run_gtv_blue_20261206.py --plant-control-scale 0.5
python3 scripts/run_gtv_blue_20261206.py --thrust catalog     # catalog F67W curve
python3 scripts/run_gtv_blue_20261206.py --no-calibration     # raw profile, rough east wind
python3 scripts/run_gtv_blue_20261206.py --seed 7             # other sensor noise

# full simulator log, comparison frames and summary.json
python3 scripts/run_gtv_blue_20261206.py --out-dir output/gtv-blue-dec6
```

`--wind-from-deg` is the direction the wind comes from (0 = north, 90 = east).
`--plant-control-scale` multiplies the pitch/yaw control moment and direct
force on top of the calibration; roll authority is unchanged.

## Result

Default run (seed 20261206); the spread is over eight sensor seeds.

| | Flight | Closed loop | Seed spread |
|---|---|---|---|
| Largest distance from the pad axis, 0.3-4 s | 2.31 m | 2.30 m | 2.25-2.43 m |
| Largest tilt, 0.3-4 s | 27.3° | 26.3° | 25.9-29.0° |
| Apogee | 127.2 m at 5.47 s | 126.7 m at 5.48 s | 126.1-126.8 m |
| Top speed | 47.6 m/s | 47.5 m/s | |
| Steering active | 0.41-4.01 s | 0.43-3.93 s | |

| RMS difference from the flight, 0.3-4 s | Closed loop | Open-loop replay |
|---|---|---|
| Tilt toward east | 1.5° | 1.4° |
| Tilt toward north | 3.3° | 2.8° |
| East position | 0.31 m | 0.21 m |
| North position | 0.28 m | 0.37 m |
| East velocity | 0.32 m/s | 0.26 m/s |
| North velocity | 0.39 m/s | 0.32 m/s |
| Height | 0.36 m | 0.33 m |

For scale, the same closed loop with the fins held neutral drifts 10.2 m from
the pad axis, and in calm air it tilts 5° instead of 27°: the tilt history of
this flight is the east wind, and the controller held the rocket within about
2 m against it.

Known differences:

- The first north swing after rail exit (+9° at 0.5 s, -11° at 0.8 s in the
  flight) is only about half reproduced.
- The north channel is sub-metre and the north wind component is weakly
  determined, so north position differs in shape late in the climb.
- The simulated steering stops 0.08 s early (speed gate).

## What the scenario sets

- **Vehicle:** `vehicles/67mm-guidance-testbed.json`, motor F67W, with the
  corrections in `calibration.json` (below).  Control signs are the profile's:
  no yaw flip.
- **Pad and rail:** the logged pad attitude (86.5° elevation, leaning north) and
  a 2.0 m rail.  On the rail the rocket only moves along it; in the flight the
  first lateral rate appears 2.0 m and 0.29 s after first motion, at 15.5 m/s.
- **Thrust:** rebuilt from the boost's axial accelerometer
  (`thrust_asflown.csv`), so the simulated boost has the flown axial
  acceleration.  Burn 0.88 s, 57.9 N·s at the profile's 1.03 kg lift-off mass
  (catalog 62.0 N·s; the catalog curve reaches 147 m).
- **Wind:** a height profile from the east, 5.5 m/s at 2 m rising to 7.6-9.1 m/s
  between 10 and 125 m, from 80-93°.  It is fitted to the ascent and agrees
  with the drift under parachute (6-10 m/s toward the west).
- **Controller, as flown:** station-keep about the launch point, `kp_pos` 0.8,
  `kd_vel` 1.5, 4 deg per m/s², per-fin limit 15°, steering from 25 m/s after a
  250 ms delay until speed falls below 15 m/s; roll rate PID kp 0.02 / ki 0.002.
- **Tilt latch:** 45° in both phases.  The flight's limits were not logged; it
  steered through 27°, so they were above the 15/20° defaults.
- **EKF:** 5 s on the pad before ignition, and the station-keep origin taken at
  launch.

## Calibration

`calibration.json` is written by `scripts/fit_gtv_blue_20261206.py`: an
output-error fit of the open-loop replay to the flight's attitude, body rates,
horizontal velocity and position, and coast axial acceleration.

| Parameter | Value | Meaning |
|---|---|---|
| `control_scale` | 1.17 | pitch/yaw tab moment and force, against the profile's CFD-derived values |
| `cna_scale` | 0.65 | normal-force slope |
| `cp_shift_m` | +0.002 | centre of pressure (no significant change) |
| `damp_scale` | 5.0 | pitch/yaw aerodynamic damping |
| `cd_scale` | 0.31 | axial drag against the component build-up (flight Cd about 0.26-0.46, model 0.82) |
| `thrust_offset_y/z_mm` | -0.44 / +1.96 | thrust line off the CG, body FRD |

These are one flight's numbers with the wind estimated in the same fit, so
wind, normal force and damping lean on each other.  They belong to this
scenario; the vehicle profile is unchanged.

## Files

- `flight_states.csv` — 200 Hz launch-relative flight state, -0.2 to 6.0 s:
  attitude, body rates and specific force (FRD), position and velocity (ENU),
  fin commands, station-keep acceleration command, steering flag.  The height
  and climb-rate reference is the accelerometer-integrated channel
  (`u_m_ins`, `u_vel_ins`): the flight EKF's climb rate sits up to 2 m/s high in
  mid coast.
- `thrust_asflown.csv` — boost axial specific force with speed and height.
- `calibration.json` — fitted corrections and wind profile.
- `commands.csv`, `flight_reference.csv` — inputs of the earlier audit, kept
  for reference; the scenario no longer reads them for its runs.

To rebuild the first two from the flight log, and to refit:

```bash
python3 scripts/build_gtv_blue_20261206_inputs.py /path/to/flight_20261206_180657__9e28ab5c.bin
python3 scripts/fit_gtv_blue_20261206.py          # --dry-run prints without writing
```

## Frames

- Simulator body axes are forward-left-up; the flight computer's are
  forward-right-down.  Everything in `flight_states.csv` and in the comparison
  frames is in the flight computer's convention (FRD body, ENU position).
- The raw IMU records in the flight log have y and z negated relative to the
  EKF body frame.  `flight_states.csv` is already converted.
- Fins are `[top, right, bottom, left]`; the mixer is
  `[-yaw, +pitch, +yaw, -pitch] + roll`, clamped per fin.

Background and the findings that led here:
`docs/analysis/67mm-guidance-plant-calibration/FLIGHT_MATCH.md`.

## Provenance

Flight `flight_20261206_180657__9e28ab5c.bin` (2026-12-06 CENJARS, GTV Blue
F67).  The launch event is 2.386 s into the log; all times here are after it.
