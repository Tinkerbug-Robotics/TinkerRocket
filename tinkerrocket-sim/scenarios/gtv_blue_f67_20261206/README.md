# GTV Blue 67 mm — 2026-12-06 F67 scenario

This is the self-contained Dec 6 flight-stabilization scenario used by the 2026-12-24
plant-calibration audit.  It needs no files outside this repository.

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

Default: nominal 67 mm plant, no wind, current station-keep/direct controller,
4.5 s, deterministic `sensor_seed=20261206`.  Both the closed loop and the
logged-command open-loop replay run.

Options:

```bash
# only the current closed loop
python3 scripts/run_gtv_blue_20261206.py --mode closed-loop

# open-loop replay only
python3 scripts/run_gtv_blue_20261206.py --mode open-loop

# report stress case: control authority 0.2x + 4 m/s wind from the west
python3 scripts/run_gtv_blue_20261206.py \
  --mode both --plant-control-scale 0.2 \
  --wind-speed 4.0 --wind-from-deg 270

# save full simulator output / replay / summary
python3 scripts/run_gtv_blue_20261206.py --out-dir /tmp/gtv-blue-dec6
```

`--plant-control-scale` scales pitch/yaw control moment and direct normal force
together; roll authority is unchanged.  `--wind-from-deg` uses the simulator's
meteorological convention (direction the wind comes from; 270 = west).

## Files

- `commands.csv` — 1 kHz logged pre-mixer pitch/yaw fin commands from the
  2026-12-06 F67 flight, 0-4 s after launch.
- `flight_reference.csv` — 100 Hz launch-relative flight state (tilt, east/north
  position and velocity) and the GNSS-derived horizontal acceleration.
- `src/tinkerrocket_sim/simulation/gtv_blue_f67_20261206.py` — reusable
  scenario builder and summary functions.

## Plant and settings

- Vehicle profile: `vehicles/67mm-guidance-testbed.json`; motor `F67W`.
- Launch: 86.5 deg, heading 0 (north); launch-origin subtraction enabled.
- Station-keep: `kp_pos=0.8`, `kd_vel=1.5`, max accel 20 m/s², max fin 15 deg,
  min speed 15 m/s, accel-to-fin 4 deg/(m/s²), qbar schedule off.
- Roll: rate mode, kp 0.02 / ki 0.002 / kd 0, 250 ms delay, min speed 25 m/s,
  gain schedule on, setpoint 0.
- Flight-stabilization tilt latch: 45 deg for this calibration scenario.
- Yaw control sign: negated to match the flight (`+yaw` = body-right positive).
- The current profile's 4-fin/full-stack tab coefficients are kept; the plant is
  not a validated flight model.

The exact current plant/controller result is:

- closed loop: flight stabilization active from 0.353 s, latches off at 3.455 s (45 deg limit,
  sampled tilt 46.7 deg); lateral offset 30.83 m; max tilt after latch 70.48 deg.
- open loop (flight commands): tilt max 26.26 deg, tilt RMSE 4.96 deg;
  body-right RMS 5.73 vs flight 1.07 m/s² (correlation -0.20); body-down 1.35
  vs 0.76 m/s² (correlation +0.05); horizontal offset at 3.5 s 16.32 m vs
  1.21 m.  This is the current unresolved calibration gap.

These are calibration results, not controller validation.  See
`docs/analysis/67mm-guidance-plant-calibration/README.md` for the full audit,
plots, and the data-quality caveat on GNSS vs IMU lateral acceleration.

## Provenance

- Flight: `flight_20261206_180657__9e28ab5c.bin` (2026-12-06 CENJARS, GTV Blue
  F67).  Launch event is 2.386 s into the log; command and reference times here
  are after that launch.
- Commands are the FC's logged `pitch_fin_cmd` / `yaw_fin_cmd` (pre-mixer).
  The Dec 6 roll command is effectively zero (max 0.52 deg, zero after 0.5 s),
  and the 15 deg per-servo clamp affects only 51 of 886 samples.
- The flight reference accelerations are 50 ms-smoothed derivatives of the GNSS
  horizontal velocity.  The high-rate IMU-derived lateral acceleration disagrees
  with that reference, so treat the acceleration comparison as an audit target,
  not as a fitted truth.
