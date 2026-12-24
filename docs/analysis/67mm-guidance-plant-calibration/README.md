# 67 mm GTV Blue flight stabilization — plant-calibration status

**Date:** 2026-12-24<br>
**Flight:** 2026-12-06 F67, `flight_20261206_180657__9e28ab5c.bin`<br>
**Profile:** `vehicles/67mm-guidance-testbed.json` (4 fins, trailing-edge tabs, full-stack camera-pod control aero)<br>
**Scope:** simulator/plant identification and flight-computer telemetry/logging instrumentation only. No flight-computer control-law change and no controller redesign in this pass.

> **Superseded (2026-12-24).**  The translation gap described below is closed:
> see [FLIGHT_MATCH.md](FLIGHT_MATCH.md).  Three conclusions on this page were
> wrong and should not be reused: the yaw channel did not need negating (the
> simulator's body axes are forward-left-up, so only its yaw *reads* inverted),
> the wind was 7-8.5 m/s from the **east**, not from the west, and the
> closed-loop "failure" at 3.46 s came from that yaw flip.  The rest of this
> page is the record of the earlier audit.

## Bottom line

The Dec 6 run is not yet a plant-validation dataset.  The simulator and the
flight now agree on the fin ordering, the sign of the yaw channel, and (at
nominal tab coefficients) the overall attitude envelope.  They do not agree on
the translational response.  With the logged flight commands replayed open loop,
the simulated rocket remains eastbound and travels ~16 m east while the real
rocket reverses its east velocity and returns to ~1.2 m east.

That residual is not explained by:

- fin order or pitch/yaw sign;
- the direct control-fin normal force (`Kf`);
- static normal-force coefficient (`CNa`) or centre-of-pressure shift;
- control-moment scale (`Kt`) in the tested range;
- pre-mixer roll or the 15° per-servo clamp; or
- 2-4 m/s wind from the west.

A separate flight-data audit found that the GNSS-derived horizontal acceleration
and the high-rate IMU-derived horizontal acceleration disagree under the current
axis/time mapping.  Because the current fit target is the GNSS-derived signal,
that disagreement has to be resolved before further point-by-point plant
fitting.

## What is established

1. **Fin layout.** Tabs are indexed in servo order: 0 top, 1 right, 2 bottom,
   3 left.  Pitch is `d1 - d3`, yaw is `d0 - d2`, roll is common mode.  The
   pitch/yaw pairs do not induce roll in the fixed-fin test.
2. **Yaw sign.** Flight `+yaw` is body-right positive.  The simulator's yaw
   plant is inverted relative to that and is corrected in these runs by
   negating `Kf_yaw` and `Kt_yaw`.
3. **Launch origin and activation.** The flight controller computes flight stabilization
   from `EKF position - launch origin`; the simulator now does the same.
   Flight stabilization starts near 0.43 s after launch.
4. **Attitude at nominal tab coefficients.** Replaying the logged pre-mixer
   pitch/yaw commands at nominal `Kt` and `Kf` gives a tilt history of the right
   envelope: max 26.28° vs 27.32° flight, 20.96° vs 21.95° at 3.5 s, RMSE 4.96°,
   correlation 0.71.  The early oscillation is not reproduced, so this is not a
   finished attitude fit, but the moment direction and order of magnitude are
   plausible.  The yaw (east) component is the dominant one and `Kt_yaw = 1`
   reproduces it.
5. **Control force and roll.** The direct fin force `Kf` has little effect on
   lateral acceleration.  Lowering `Kf` eventually reduces tilt because the
   force–angle coupling weakens.  The flight roll command is effectively zero
   and mixer clipping is small, so neither explains the acceleration gap.

## Corrected acceleration comparison

Earlier replays compared the simulator's full body acceleration (specific force,
including gravity and vertical) with a flight reference built from the *horizontal*
GNSS velocity derivative.  Those are different quantities.  The corrected
comparison uses:

- flight: 50 ms-smoothed GNSS horizontal acceleration, projected on the current
  body right/down axes;
- simulator: `R.T @ [a_east, a_north, 0]`, projected on the same axes.

At nominal `Kt`/`Kf` and no wind, 0.5-3.5 s:

| channel | flight RMS | sim RMS | correlation |
|---|---:|---:|---:|
| body-right | 1.07 m/s² | 5.74 m/s² | -0.20 |
| body-down | 0.76 m/s² | 1.35 m/s² | +0.05 |

Smoothing the simulator with the same 50 ms window leaves the result essentially
unchanged.  Changing only yaw authority to 0.1-0.2x can match the right RMS but
does not recover correlation; changing pitch authority or direct force likewise
leaves the phase/translation mismatch.  The right channel is not just a gain
error.

## Attitude fits, translation does not

This is the key isolation result.  At nominal coefficients the tilt and even the
east tilt at 3.5 s agree closely, yet the east state does not:

| quantity at 3.5 s | flight | sim |
|---|---:|---:|
| tilt | 21.95° | 20.96° |
| east tilt component | 21.9° | 20.9° |
| east velocity | -1.04 m/s | +7.1 m/s |
| east position | +1.21 m | +15.8 m |

The real vehicle has already reversed from an eastward excursion and is moving
back west while still tilted east.  The simulated vehicle is still accelerating
east.  Any parameter that fixes the velocity by scaling the moment also damages
the tilt; any parameter that fixes tilt leaves the velocity wrong.  This points
to phase/damping or translational dynamics, not the steady fin mapping.

## Sweeps that did not close the gap

- `Kt` 1.0, 1.2, 1.5, 2.0 with `Kf` 1.0: `Kt=1.0` gives the best overall attitude
  match; higher values overshoot the final tilt and worsen the translation.
- `Kf` 0, 0.1, 0.2 with `Kt` 1.0: lower direct force reduces tilt and right RMS
  but does not fix phase.
- `CNa` 0.2-1.25 and CP shift -30 to +30 mm: no combination matches both tilt and
  translation.  Lower `CNa` reduces lateral force but destabilises/changes the
  attitude; the east velocity sign remains wrong in the low-authority cases.
- `Kt_yaw` 0.05-1.0: the east tilt follows `Kt_yaw`; `Kt_yaw=1.0` is the only
  value that reproduces the final east tilt, and it still leaves the east
  velocity wrong.
- Wind from west 2-4 m/s: at nominal moment, 4 m/s drops the tilt maximum to
  17.0° and worsens the attitude RMSE; the earlier wind match required reducing
  the control moment to 0.2x as well.  Wind is not the missing term.
- Closed-loop current direct controller at authority scales 0.1x, 0.2x, 0.4x
  with 4 m/s west wind: flight stabilization still latches off at 3.4-4.2 s and lateral
  offset reaches 33-36 m.  The controller is not validated by this flight.

## Flight-data inconsistency

Both lateral-acceleration references come from the same flight, but they use
different measurements:

- GNSS velocity derivative (`openloop_flight.csv`; 50 ms smoothing);
- high-rate ISM6HG256 `low_acc_*` projected through the NonSensor quaternion
  into the body axes (50 ms smoothing, configured `+X` mount).

Under that mapping, 0.5-3.5 s:

| channel | GNSS RMS | IMU RMS | correlation |
|---|---:|---:|---:|
| body-right | 1.07 m/s² | 4.58 m/s² | -0.21 |
| body-down | 0.76 m/s² | 3.76 m/s² | -0.02 |

During the coast window 1.0-2.5 s the right disagreement remains (0.20 vs
2.49 m/s², correlation +0.09).  This does not establish which instrument is
right; it means the GNSS-derived acceleration cannot be treated as a validated
fitting reference.  The likely causes to check are sensor-to-body axis
orientation, the IMU-to-NonSensor timebase, and the EKF velocity's effective
bandwidth.  The full-rate IMU is the more appropriate source for a dedicated
system-identification flight, but its mapping must be validated first.

## Current status

- Simulator/controller path: sign and fin layout consistent; launch-origin and
  yaw fixes retained.
- Plant: attitude envelope approximately right at nominal coefficients;
  translational response not validated.
- Controller: the direct-map loop still diverges in this simulation; no claim of
  flight validation.
- Roll: separate 7/5 and G74 checks remain the independent roll constraint; no
  roll changes in this pass.
- Flight computer: control law unchanged; telemetry/logging instrumentation added for flight-stabilization fin commands, post-mix fin states, and the high-rate identifier (ID) record.

## Recommended next work

1. **Validate the IMU path before fitting.** Check pad gravity direction, mount
   orientation (`+X`), and the timestamp relationship between ISM6HG256 records
   and NonSensor quaternions.  Reproduce a known bench rotation.  Then make the
   IMU-derived lateral acceleration the primary reference.
2. **Get a clean excitation flight.** The Dec 6 commands are feedback commands,
   so open-loop replay is only valid while the plant is close.  A flight with
   deliberate roll/pitch/yaw steps (or a non-guided flight with clean fin
   excitation) is needed to identify moment, damping, and force separately.
3. **Fit in two stages.** Attitude first (yaw and pitch moment + damping +
   transverse inertia), then translation (normal force, drag, wind).  The 7/5
   roll-only flight stays as the independent roll check.
4. **Return to closed loop after the attitude phase is right.** Only then can the
   current direct law be judged without the plant's own divergence masking the
   result.


## Figures

![Open-loop acceleration comparison](openloop_nominal_compare.png)

*The same horizontal-acceleration metric still leaves the simulator's body-right
acceleration several times too large during the middle of the flight.*

![Attitude comparison](attitude_compare.png)

*The nominal moment reproduces the final tilt envelope but misses the early
oscillation.*

![East translation comparison](east_translation_compare.png)

*The integrated east velocity and position disagree even where the tilt is
similar; this is the residual to solve.*

![IMU/GNSS acceleration cross-check](imu_gnss_crosscheck.png)

*The two flight measurements of lateral acceleration disagree; the GNSS-derived
reference cannot be used for pointwise fitting until this is resolved.*


## Runnable scenario

The Dec 6 calibration case is now checked in as a self-contained scenario:

- scenario data and notes:
  `tinkerrocket-sim/scenarios/gtv_blue_f67_20261206/README.md`;
- runner: `tinkerrocket-sim/scripts/run_gtv_blue_20261206.py`; and
- reusable builder/summary module:
  `tinkerrocket-sim/src/tinkerrocket_sim/simulation/gtv_blue_f67_20261206.py`.

From `tinkerrocket-sim/`:

```bash
python3 scripts/run_gtv_blue_20261206.py
```

The default is the current nominal plant, no wind, current station-keep/direct
controller; it runs both the closed loop and the logged-command open-loop replay.
The report's stress case is:

```bash
python3 scripts/run_gtv_blue_20261206.py --mode both \
  --plant-control-scale 0.2 --wind-speed 4.0 --wind-from-deg 270
```

The scenario vendors the flight commands (`commands.csv`) and the derived flight
reference (`flight_reference.csv`); it does not need the original `.bin` or any
path outside the repository. Its default nominal closed-loop run reproduces the
current failure: flight stabilization latches off at 3.455 s with a 30.83 m lateral offset
(the reported 45 deg latch limit; sampled tilt at latch 46.7 deg).

## Artifacts

All in this directory:

- `STATUS.md` — running investigation log with earlier steps.
- `fin_layout.md` — verified fin index and command map.
- `flight_reference.csv` — compact Dec 6 reference: tilt components, east/north
  velocity and position, horizontal acceleration.
- `flight_tilt.csv`, `flight_position.csv` — split reference inputs used by the
  supplied replay script.
- `openloop_sim.csv`, `openloop_flight.csv` — original replay inputs and
  flight-derived acceleration.
- `imu_gnss_accel.csv` — IMU-vs-GNSS acceleration cross-check.
- `replay_metrics.csv` — parameter sweep results.
- `replay_nominal.csv` — nominal open-loop replay time series.
- `replay_compare.py` — reproducible sweep; rebuilds `replay_metrics.csv`.
- `tinkerrocket-sim/scenarios/gtv_blue_f67_20261206/` — self-contained commands,
  flight reference, and runnable scenario (see "Runnable scenario" above).
- Plots: `openloop_nominal_compare.png`, `attitude_compare.png`,
  `east_translation_compare.png`, `imu_gnss_crosscheck.png`,
  `openloop_replay_compare.png`, `current_controller_flight_compare.png`,
  `shadow_command_compare.png`.
- `STATUS.md` — chronological log including the earlier yaw/layout analysis.

The sweep is reproducible from this directory with:

```bash
PYTHONPATH=../../../tinkerrocket-sim/src \
  python3 replay_compare.py --out replay_metrics.csv
```
