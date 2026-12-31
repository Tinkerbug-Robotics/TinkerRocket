# GTV Blue 67 mm — 2026-12-06 F67 flight-match scenario

The 2026-12-06 CENJARS flight of the 67 mm GTV Blue on an F67W, set up so the
simulator flies it as it was flown and can be compared with the log sample by
sample.  It needs no files outside this repository.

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
python3 scripts/run_gtv_blue_20261206.py --no-calibration     # as-flown vehicle uncorrected, rough east wind
python3 scripts/run_gtv_blue_20261206.py --seed 7             # other sensor noise
python3 scripts/run_gtv_blue_20261206.py --law rate_tilt --servo-tau-ms 32.5 --servo-delay-ms 20

# full simulator log, comparison frames and summary.json
python3 scripts/run_gtv_blue_20261206.py --out-dir output/gtv-blue-dec6
```

`--law rate_tilt` flies the flown law plus body-rate damping and a tilt hold in
the boost; the default, `flown`, is the law of the flight.  The guided fins have
no servo lag unless `--servo-tau-ms` / `--servo-delay-ms` give them one (32.5 ms
is a PTK 7308 by its data sheet).  The fin limit is the flight's 15 deg for `flown`
and the next flights' 20 deg for `rate_tilt`; `--max-fin-deg` overrides it.  `scripts/compare_gtv_blue_laws.py` flies both
laws through a set of winds and off-nominal plants, in 1-2 minutes; the results are in
`docs/analysis/67mm-guidance-plant-calibration/CONTROL_LAW.md`.

`--wind-from-deg` is the direction the wind comes from (0 = north, 90 = east).
`--plant-control-scale` multiplies the pitch/yaw control moment and direct
force on top of the calibration; roll authority is unchanged.

## Result

Median and spread over eight sensor seeds.

| | Flight | Closed loop |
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

For scale, the same closed loop with the fins held neutral drifts 11.3 m from
the pad axis, and in calm air it tilts 6° instead of 27°.

Known differences:

- The first north swing after rail exit (+9° at 0.5 s, -11° at 0.75 s in the
  flight) is only partly reproduced; a gust near the ground is the likely cause.
- The north channel is sub-metre and the north wind component is weakly
  determined, so north position differs in shape late in the climb.
- The simulated steering stops 0.1 s early (speed gate).

## What the scenario sets

- **Vehicle:** the airframe that flew, from `airframe_asflown.json`: the CAD full
  stack, 1.1465 m long, with **estimated** masses (1.095 kg at lift-off; nothing
  was weighed).  It replaces the geometry, mass, inertia and Barrowman
  aerodynamics of `vehicles/67mm-guidance-testbed.json`, whose OpenRocket model
  is 0.835 m long.  Motor F67W.
- **Control:** the full-body CFD's force on the whole vehicle per tab, 0.98 N per
  degree at 95 m/s, from the profile (`cfd_full_stack.json` is the source).  It
  acts 1.07 m from the nose tip, 0.36 m behind the CG.  Control signs are the
  profile's: no yaw flip.
- **Pad and rail:** the logged pad attitude (86.5° elevation, leaning north) and
  a 2.0 m rail.  On the rail the rocket only moves along it; in the flight the
  first lateral rate appears 2.0 m and 0.29 s after first motion, at 15.5 m/s.
- **Thrust:** rebuilt from the boost's axial accelerometer
  (`thrust_asflown.csv`), so the simulated boost has the flown axial
  acceleration.  Burn 0.88 s, 61.8 N·s (catalog 62.0).
- **Wind:** a height profile from the east, 5 m/s at 2 m and 6.9-8.5 m/s between
  10 and 125 m, from 80-99°.  It is fitted to the ascent; its east component
  agrees with the drift under parachute to 0.3 m/s.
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
| `airframe` | `asflown` | `profile` flies the OpenRocket model instead |
| `control_scale`, `control_arm_scale` | 1.0, held | pitch/yaw control force and its arm, against the CFD |
| `induced_drag_scale` | 0, held | drag from angle of attack |
| `cna_scale` | 1.04 ± 0.02 | normal-force slope, against Barrowman |
| `cp_shift_m` | -0.001 ± 0.002 | centre of pressure |
| `body_lift_K` | 0 (not in the file) | lift of the body tube at angle of attack; about 1.1 by the textbook |
| `damp_scale` | 2.3 ± 0.1 | pitch/yaw aerodynamic damping, against Barrowman |
| `cd_scale` | 0.445 ± 0.008 | axial drag, against the component build-up |
| `tab_drag_per_deg2` | 2.9e-4 | axial coefficient added per tab per degree² |
| `thrust_offset_y/z_mm` | +1.7 / +2.9 | thrust line off the CG, body FRD |

Control force and wind trade against each other in the attitude data, so the
control force is held at the CFD's value and the fitted wind is compared with
the wind measured under the parachute (`parachute_drift` in the file).  To test
other assumptions:

```bash
python3 scripts/fit_gtv_blue_20261206.py --free control_scale --dry-run
python3 scripts/fit_gtv_blue_20261206.py --fix control_scale=0.466 --dry-run   # old tab-surface value
python3 scripts/fit_gtv_blue_20261206.py --airframe profile --dry-run
python3 scripts/fit_gtv_blue_20261206.py --use-parachute-drift --dry-run       # wind as a fit channel
python3 scripts/fit_gtv_blue_20261206.py --free-ground-wind --dry-run          # gust at rail exit
python3 scripts/fit_gtv_blue_20261206.py --fix control_scale=0.58 --fix body_lift_K=1.1 --dry-run  # open hinge gap, body lift
```

These are one flight's numbers.  They belong to this scenario; only the CFD
control force is in the vehicle profile.

## Files

- `flight_states.csv` — 200 Hz launch-relative flight state, -0.2 to 6.0 s:
  attitude, body rates and specific force (FRD), position and velocity (ENU),
  fin commands, station-keep acceleration command, steering flag.  The height
  and climb-rate reference is the accelerometer-integrated channel
  (`u_m_ins`, `u_vel_ins`): the flight EKF's climb rate sits up to 2 m/s high in
  mid coast.
- `thrust_asflown.csv` — boost axial specific force with speed and height.
- `airframe_asflown.json` — the vehicle flown: geometry, component masses and
  positions, mass properties and their plausible range.
- `cfd_full_stack.json`, `cfd_full_stack_history.csv` — control force and moment
  from the full-body CFD, and the force histories they are averaged from.
- `calibration.json` — fitted corrections and wind profile.
- `calibration_trial_open_gap.json` — a trial, not used unless asked for: the
  control force of the open-hinge-gap CFD (0.58 ×) with body lift, everything
  else re-fitted.  Fly it with `run_gtv_blue_20261206.py --calibration <file>`;
  what it shows is in `FLIGHT_MATCH.md`.
- `commands.csv`, `flight_reference.csv` — inputs of the earlier audit, kept
  for reference; the scenario no longer reads them for its runs.

To rebuild them, and to refit:

```bash
python3 scripts/build_gtv_blue_20261206_inputs.py /path/to/flight_20261206_180657__9e28ab5c.bin
python3 scripts/build_gtv_blue_asflown_airframe.py
python3 scripts/build_gtv_blue_cfd_summary.py --cases-dir /path/to/cases_resume \
    --case-0deg V95_full_0deg_fresh --case-10deg V95_full_10deg_limited \
    --window 300 --update-profile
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
