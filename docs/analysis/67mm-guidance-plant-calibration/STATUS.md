# Full 6-DOF validation status (Dec 6 F67)

> **Superseded (2026-12-24).**  The Dec 6 flight is now reproduced closed loop:
> see [FLIGHT_MATCH.md](FLIGHT_MATCH.md).  Two entries in this log are wrong:
> "Yaw-sign confirmation and flip" (the flip made the yaw loop positive
> feedback; the profile's signs were already the flown ones) and "Wind
> direction/magnitude" (the wind was from the east: the rocket leaned east by
> weathercocking into it).  The log below is otherwise left as written.

## Baseline / direct map

- Simulated with the active full-stack profile, F67W, Dec 6 settings, launch 85°,
  station-keep 0.8/1.5, 4 deg/(m/s²), roll kp 0.02/ki 0.002.
- The direct map drifts to the 45° tilt latch at t=5.63 s; lateral offset reaches
  ~18 m. This is a stress result for the linear model, not the flown Dec 6
  behavior (which stayed near 27° and ~0.7 m offset); the model still
  under-predicts the flown response.
- The current direct loop's stability in the flown nonlinear vehicle is not
  reproduced by this full-stack simulation. The known full-stack fixed-response
  comparison was 0.64 vs flight 0.81.

## First 3-state port

- Added `simulation-only` 3-state inner law in
  `tinkerrocket-sim/src/tinkerrocket_sim/control/pitch_yaw_inner.py` and a
  `pn_inner_mode='3state'` branch in `closed_loop_sim.py`.
- First run: flight stabilization active 3.47 s, then the 45° latch at t=5.15 s; lateral
  offset ~10.4 m; command output grew (peak pn_yaw_cmd ~462°, achieved
  ~82 m/s²). Fin deflection is clipped at 15°, so this is a divergent inner/
  outer command chain, not a finished result.
- At engagement the inner-loop signs look plausible (theta_cmd ≈ 0.0056 rad,
  theta ≈ 0.006 rad, effective acceleration gain ≈ 100 m/s²/rad, pitch/yaw fin
  ≈ -1.2°/-1.0°). The growth happens later, at low speed / low qbar where the
  effective attitude-to-acceleration gain collapses and the current fixed
  gains/trim are not scheduled.
- Full 6-DOF validation is therefore **not yet successful**. The linear
  comparison remains the only evidence that the 3-state structure stabilizes
  the thrust mode.

## Next debugging steps

1. Add speed/qbar scheduling of the 3-state gains, trim, and effective-gain
   conversion; enforce the same acceleration/fin limits as the flight code.
2. Check the body-v/attitude sign conventions against the truth state at the
   low-speed growth point.
3. Re-run the direct, 2-state, and 3-state cases with the Dec 6 EKF/flight-stabilization
   path; compare to flight after the response is stable.

No flight-computer control-law code changed. Regression tests: 23 passed after the sim-only
addition.


## Second run: speed-scheduled 3-state gains

The inner LQR gains were extended to 15/20/25 m/s and scheduled with airspeed
(`pitch_gain_schedule.json`; `gains_at_speed` in the sim-only module). Attitude
commands were clamped to ±0.5 rad.

- The flight stabilization still runs 3.49 s, then latches at 45° at t=5.13 s.
- Peak pitch/yaw commands fell from ~387°/462° to ~267°/107°, but they are still
  far beyond the 15° fin limit; lateral offset reaches ~18.4 m.
- The full 6-DOF 3-state port is therefore still **not validated**. The
  low-speed growth is reduced but not removed.
- Remaining suspects: the body-v/attitude sign convention at low speed, the
  acceleration outer/attitude conversion, or the full-stack model itself being
  more unstable than the flown vehicle. The direct baseline reaches the same
  45° latch, so this is not specific to the 3-state code.

No FC control-law changes.


## Launch-origin fix (found and corrected)

The flight controller uses `guid_pos = imu_pos - flight_stabilization_origin`, where the
origin is the EKF position captured at launch. The simulation was feeding
absolute EKF position to station-keep.

- Sim turn on at T+0: EKF was at -2.4 m (one run) and -6.8 m (another) from the
  pad while truth was at the origin. That produced a false flight-stabilization offset of
  2.25-6.9 m at T+0.4; the flight's offset was 0.23 m.
- Added `SimConfig.flight_stabilization_use_launch_origin` (default off; on for this run):
  capture the EKF position at the first control tick and subtract it from the
  flight-stabilization E/N position.
- With the fix, T+0.4 flight-stabilization offset is 0.25 m direct / 0.16 m 3-state, matching
  the flight (0.23 m). This was a real simulation bug.

It is not the only issue. With the origin fixed:

- direct: still reaches the 45° latch at 5.63 s; offset peaks ~14.8 m; command
  peak ~70°;
- 3-state: reaches the 45° latch at 4.83 s; offset peaks ~14.4 m; command peak
  ~246°.

So the early flight-stabilization history is now right, but the later divergence remains.
The next step is to isolate whether the later growth comes from the full-stack
plant model (the model is more unstable than the flown vehicle), the 3-state
sign/attitude conversion, or the remaining flight-stabilization/actuator differences.


## Yaw-sign confirmation and flip

Flight data check (Dec 6): achieved body-right acceleration vs yaw command
gives a positive slope (~4.37 deg/(m/s^2)) and r~0.955 at 0.14 s lag. The flight
yaw channel is therefore positive-right.

The simulation yaw plant was inverted: positive yaw_fin produced negative
body-right acceleration and yaw moment. Moving the yaw sign to match the flight
(negating Kf_yaw and Kt_yaw in the sim run) did not resolve the later divergence:

- direct: 45 deg latch at 5.07 s, offset peak 17.3 m, command peak ~56/62 deg;
- 3-state: 45 deg latch at 6.00 s, offset peak 10.0 m, command peak ~219/225 deg.

So the yaw sign is a confirmed, fixed simulator bug, but it is not the only
remaining cause. The later divergence is still dominated by the pitch/full-stack
response (or a separate 3-state/attitude issue).


## Yaw-specific 3-state gains

The corrected yaw plant is not just a sign-flipped pitch plant. At 35 m/s its
attitude/velocity coupling has opposite signs (`A[0,1]` +124.7, `A[2,0]` +3.09 vs
pitch -124.7/-3.09), while the fin input after the yaw sign fix is positive.
Pitch-derived gains are therefore wrong for yaw.

Computed yaw-specific LQR gains (same Q/R) and scheduled them separately. At
35 m/s: pitch K = [-8.62, 34.46, 9.68], yaw K = [+5.79, 23.24, 6.61].

With yaw-specific gains and the corrected yaw plant:
- no 45 deg latch within 6 s,
- but commands still reached ~307 deg pitch / ~220 deg yaw and offset peaked
  ~24 m.

So the yaw gain/plant issue is now separated and partially addressed; the
remaining large motion is in the pitch/full-stack channel (or its coupling),
not the yaw sign or the pitch-derived yaw gains.


## Current controller with verified fin layout

Re-ran the current direct-map controller with the verified "+" fin layout,
yaw-consistent plant, launch-origin correction, measured launch tilt and a
fixed sensor seed. It still does not match the Dec 6 flight:

- sim latches at 3.46 s, offset peak 30.8 m, command peak 35/70 deg;
- flight does not latch, offset max 2.3 m, command peak about 16 deg.

The fixed-fin tests show the pitch/yaw differential pairs and roll common mode
are mapped correctly, so this is no longer a fin-order/sign problem. The
remaining mismatch is in the full-stack plant and/or outer flight stabilization.


## Open-loop flight fin-command replay

Applied the Dec 6 flight pitch/yaw fin commands directly to the full-stack plant
(no outer flight stabilization), with the verified fin map and yaw-consistent plant.

- The simulated yaw response follows the sign of the flight fin command; the
  opposite yaw commands seen in closed loop are because the sim trajectory
  diverges to the other side, not a remaining yaw-sign inversion.
- The plant response is still much too large: body-right RMS 5.87 vs 1.07 m/s²,
  body-down RMS 1.54 vs 0.76 m/s², and correlation with the flight response is
  near zero (0.10 and -0.05).

So the sign mapping is now consistent; the remaining problem is plant response
magnitude/phase, not fin order or command sign.


## Shadow run: flight open-loop commands in charge, closed-loop commands logged

Added shadow mode: the flight's open-loop pitch/yaw fin commands drive the
plant, while the current flight-stabilization/EKF runs and logs its would-be commands.

Comparison over 0.4-4.0 s:
- pitch: open-loop RMS 5.63 deg, shadow closed-loop RMS 22.9 deg, correlation -0.87;
- yaw: open-loop RMS 7.67 deg, shadow closed-loop RMS 57.6 deg, correlation -0.38.

The shadow closed-loop commands are much larger and largely opposite the
flight commands. The open-loop plant departs (tilt reaches ~89 deg), so the
flight stabilization is reacting to a trajectory the flight never had. This is dominated by
the plant response mismatch established by the open-loop replay, not by a fresh
command-sign error.


## Plant calibration sweeps

Dec 6 open-loop flight-command replay, common pitch/yaw control-aero scale:

| scale | pitch RMS (sim/flight) | yaw RMS (sim/flight) |
|---:|---:|---:|
| 1.0 | 1.54 / 0.76 | 5.87 / 1.07 |
| 0.2 | 0.80 / 0.76 | 1.20 / 1.07 |

A common control authority near 0.2x matches the RMS magnitudes, but the
response correlation stays near 0.1, so the phase/stability is still wrong.

7/5 roll-only check: scaling roll aero 1-3x did not change the simulated roll
(max 71 deg vs flight ~100 deg). The roll mismatch is therefore not a simple
roll-authority scale; it is in the roll controller/profile or a separate plant
path. This is a useful independent check so the pitch/yaw fit is not tied only
to Dec 6.


## CP/inertia calibration sweep (control authority 0.2x)

At 0.2x control authority, swept CP shift -20 to +40 mm and transverse inertia
0.5-4x. Response correlation stayed near 0.1 (pitch about -0.1). Sim tilt
stayed ~9-10 deg vs flight ~27 deg; sim offset ~10-11 m vs flight ~2.3 m.
Neither static margin nor transverse inertia explains the remaining phase /
trajectory mismatch. This leaves wind, thrust/mass, drag/aero, or a still-wrong
control parameter as candidates. The 7/5 roll case remains an independent check.


## Wind direction/magnitude

Passive wind frame test: wind_direction=90 (from east) moves the rocket east in the
sim (ENU confirmed). Dec 6 flight tilts east and offsets east, so the flight wind
is from the WEST, not east.

Open-loop replay with wind from west (control-aero 0.2x):
- 4 m/s gives tilt max 26.5 deg vs flight ~27 deg (good magnitude/direction);
- but the open-loop trajectory at 3.5 s is e=9.8, n=-17.2 m vs flight e=1.2, n=0.
So ~4 m/s from west is a plausible wind, but the open-loop flight-command replay
still does not reproduce the lateral trajectory; the plant/response mismatch
dominates. Wind alone is not the remaining fix.

## Same-frame acceleration comparison and the residual (2026-12-24)

The earlier open-loop replay compared the simulator's **full** body acceleration
(including gravity/vertical) against the flight's **horizontal** GNSS-derived
acceleration.  Those are not the same quantity.  The corrected comparison uses
`R.T @ [a_east, a_north, 0]` for the simulator and the existing 50 ms-smoothed
GNSS horizontal acceleration for the flight.  At the nominal control
parameters (`Kt` and `Kf` at 1.0x), over 0.5-3.5 s:

| channel | flight RMS | sim RMS | correlation |
|---|---:|---:|---:|
| body-right | 1.07 m/s² | 5.74 m/s² | -0.20 |
| body-down | 0.76 m/s² | 1.35 m/s² | +0.05 |

Smoothing the simulator accelerations with the same 50 ms window does not change
the result.  Yaw authority near 0.1-0.2x can match the right-acceleration RMS,
but the correlation stays at about -0.21; pitch/force changes at 0.2x, 0.5x,
1.0x and 2.0x likewise do not recover phase.  Direct control force `Kf` has only
a small effect on the lateral acceleration, while the yaw moment `Kt` controls
the tilt envelope.

The flight's pitch/yaw logs are pre-mixer commands.  Its roll command is
effectively zero (`RMS 0.017°`, zero after 0.5 s), and the 15° per-servo clamp
changes only 51 of 886 samples, by <0.1° RMS.  Mixer clipping is therefore not
the explanation for the factor-of-five acceleration mismatch.

### Attitude is close, translation is not

At nominal `Kt`/`Kf` the open-loop attitude history is in the right envelope:

- tilt max 26.28° vs flight 27.32°;
- tilt at 3.5 s 20.96° vs 21.95°;
- tilt RMSE 4.96°, correlation 0.71.

The early oscillation is still missed, so this is not a complete attitude fit.
The east component is the yaw channel, and `Kt_yaw=1.0` reproduces it (20.9° vs
21.9° at 3.5 s); lowering `Kt_yaw` lowers the predicted tilt.  Despite that, the
integrated east state diverges:

- east velocity at 3.5 s: sim +7.1 m/s, flight -1.0 m/s;
- east position at 3.5 s: sim +15.8 m, flight +1.2 m.

So the fin mapping, sign, and control-moment envelope are plausible, but the
**translational response/phase** is not.  Sweeps of `Kt`, `Kf`, `CNa`, CP shift,
and yaw-only authority do not produce a parameter set that matches both tilt and
translation.  Adding 4 m/s wind from the west makes the nominal-moment attitude
worse (max 17.0°, RMSE 8.8°), so the earlier apparent wind match was a byproduct
of also scaling the control moment down.  Wind is not the remaining fix.

The current direct loop with common authority scales 0.1x, 0.2x and 0.4x and
4 m/s wind from the west still latches off at 3.4-4.2 s, with 33-36 m offsets.
It is not validated by the Dec 6 run.

### Flight-data cross-check

A separate audit compares the horizontal acceleration from the GNSS velocity
derivative with the horizontal specific-force projection from the high-rate
ISM6HG256 IMU (`low_acc_*`) and the NonSensor quaternion, using the configured
`+X` mount and the same 50 ms smoothing.  Under that mapping they disagree:

- 0.5-3.5 s: right RMS 1.07 (GNSS) vs 4.58 m/s² (IMU), correlation -0.21;
- body-down RMS 0.76 vs 3.76 m/s², correlation -0.02;
- coast 1.0-2.5 s: right 0.20 vs 2.49 m/s², correlation +0.09.

This does not prove which instrument is right.  It does show that the
GNSS-derived acceleration is not a validated point-by-point fitting target.  The
most useful next check is the raw IMU: confirm the sensor-to-body axes and the
field-to-`NonSensor` timebase, then use IMU specific force for identification.
The full-rate IMU is the right input for a dedicated excitation flight; the
EKF/GNSS velocity path is too filtered for fin/bank timing.

### Next step

1. Validate the IMU axis/time mapping against known pad gravity and a bench
   rotation, then build the flight reference from IMU specific force.
2. Run a dedicated pitch and yaw excitation flight (or use an existing non-guided
   flight with clean excitation) so the open-loop input is identifiable.
3. Fit yaw/pitch moment and damping first (attitude), then translational aero
   and wind; keep the 7/5 roll case as the independent roll check.
4. Re-test the current controller in closed loop only after the attitude model
   has the correct phase/damping and the translational model is self-consistent.

No flight-computer code was changed in this pass.  The simulator-only fields and
the replay comparison are the reproducible artifacts.


## Checked-in runnable scenario (2026-12-24)

The Dec 6 case is now a self-contained scenario under
`tinkerrocket-sim/scenarios/gtv_blue_f67_20261206/`, with
`scripts/run_gtv_blue_20261206.py` as the entry point.  It builds the 67 mm
profile, applies the verified yaw sign, runs the current controller, and also
replays the logged pre-mixer commands; all needed input data are vendored.  The
default nominal/no-wind run reproduces the known latch at 3.455 s (30.83 m
offset).  The report's 0.2x-authority/4 m/s-west-wind case is available with
`--plant-control-scale 0.2 --wind-speed 4.0 --wind-from-deg 270`.



## Final instrumentation state

The flight-computer control law is unchanged.  The later instrumentation work
added:

- `FlightStabilizationTelemData` active-frame saturation flags and status reason
  bits;
- 5 Hz `FinStatusData` (0x76) with the final per-fin command and servo pulse;
- 500 Hz `FlightStabilizationIdData` (0x77) for system identification, gated at
  IMU log rates <= 3840 Hz.

The flight report reads the launch `ConfigReportData` snapshot and reconstructs
the post-mix fin commands.  No controller redesign is included.
