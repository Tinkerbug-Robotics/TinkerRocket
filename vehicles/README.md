# Vehicle profiles

These JSON files are the airframe side of a per-rocket configuration: geometry,
fin sets, mass cases, motor, generated aerodynamic coefficients, and the
placeholder slots for measured actuator/identification data. They are separate
from the board's `RocketProfile` (servo trim, fin channel mapping, sensor
calibration, and the actual tuned gains).

**A profile is a record, not a promise.** `status: draft` means missing fields
are expected. The tool never invents **measured** inertia, servo dynamics, or
control gains. Where the OpenRocket file contains a loaded stored simulation it
uses that run's mass/CG/inertia, recording the summary under
`openrocket_reference`; otherwise those inertia fields stay the simulator's
provisional defaults.

## Generate one from an OpenRocket model

```bash
python tinkerrocket-sim/scripts/build_vehicle_profile.py \
  --ork "vehicles/models/67mm Guidance Testbed.ork" \
  --id 67mm-guidance-testbed \
  --motor G74W --motor F52C --motor G80T --motor F67W \
  --cad "/path/to/model.f3z" \
  --cfd-report "/path/to/CFD_Report.html" \
  --notes "..." \
  --out vehicles/67mm-guidance-testbed.json
```

The script:

- parses body/nose/transitions/fins from the `.ork`;
- computes the talk's geometry coefficients (`C_Naf`, `C_NaRf`, `L_CPf`,
  `K_TBf`, `C_ARf`, `C_MRf`, and the pitch/roll linearized grouping at
  `V_ref = 95 m/s`, `rho = 1.225`) — **all available**. Aspect ratio is the
  full-span `(2s)²/A_f`; the linearized values are positive magnitudes, so
  apply the talk's sign convention in the controller;
- computes the simulator's Barrowman `CNa/CP` and pitch damping for comparison;
- takes each requested motor's mass/thrust from `tinkerrocket-sim/motors/*.eng`
  and builds a mass case per motor. Requested motors absent from that database
  are listed under `unresolved_motors` rather than given invented masses;
- reads the file's saved OpenRocket simulations. Where a loaded simulation
  matches the motor, its launch/burnout mass, CG, and inertia become the mass
  case; the component sum is kept as `component_airframe_dry_mass_kg` and any
  discrepancy is a profile warning. The simulation summary, conditions and
  states are retained under `openrocket_reference`;
- records hashes/labels for optional CAD and CFD sources. It does **not**
  parse them or apply their coefficients;
- leaves actuator dynamics, control defaults, and identification for
  measurement/flight.

## Profile fingerprint

Every profile carries `profile_sha256`, the SHA-256 of the sorted-key compact
UTF-8 JSON with the `profile_sha256` field removed. It identifies the profile
revision for a future app/flight-log link without transmitting the file. The
generator seals it; after hand-editing a profile, re-seal or verify it:

```bash
python tinkerrocket-sim/scripts/seal_vehicle_profile.py vehicles/67mm-guidance-testbed.json
python tinkerrocket-sim/scripts/seal_vehicle_profile.py --check vehicles/67mm-guidance-testbed.json
```

Notes and source edits change the hash, so bump `revision` when changing a
flying profile. No flight-log field carries this hash yet — that still needs the
app/FC linkage described in the design doc.

## What is generated vs what must be supplied

**Generated (from the ORK/motor DB):**
- `airframe` geometry and fin planform, plus an optional separate `fin_tab`
  control surface (`role: control`) when its geometry is supplied
- `aerodynamics.computed.fin_sets` and `.linearized` for the stabilizing full
  fins (the talk's coefficients)
- `aerodynamics.computed.control_surface_geometry_estimate` for a tab: an
  isolated full-fin talk estimate kept for reference only; it is not valid
  control authority and is never selected by `use_control_aero`
- `aerodynamics.computed.barrowman` (static stability/damping)
- `mass_cases` launch/burnout mass, CG and inertia from a loaded OpenRocket
  stored simulation when one matches the motor, otherwise from the component
  sum plus the simulator's provisional inertia defaults
- `openrocket_reference` summary/conditions/states and per-motor component-sum
  deltas
- motor mass/thrust reference

**Provisional (replace with measurement or a verified model):**
- `mass_cases[].launch/burnout.I_roll_kg_m2` and `I_transverse_kg_m2` for motors
  with **no** loaded OpenRocket simulation (the tool labels the source).
- Stored simulation mass/inertia can still be stale if the .ork was edited after
  the run; the launch-mass delta warning is the check.

**Must be supplied (currently null unless noted):**
- `actuators[].mechanical` limits and `dynamics` (`tau_s`, `delay_s`,
  `slew_deg_s`, `backlash_deg`, `deadband_deg`, `bandwidth_hz`)
- control-surface (tab) aero coefficients, from a 4-fin CFD rerun or flight
  identification; the current profile has tab geometry but no usable control aero
- `control_defaults` for new profiles (flight-stabilization gains/limits, accel-to-fin
  schedule, roll and pitch/yaw loop gains); the 67mm example now carries the
  firmware factory flight-stabilization/pitch-yaw fields and the 2026-12-06 roll settings
- `identification` (bench and flight fits); the 67mm example records the
  2026-12-06 flight as a validation datum and marks its missing settings

## Config layers

| Layer | Where | Owner |
|---|---|---|
| Vehicle profile (this file) | `vehicles/<id>.json` | airframe; shared by app/sim/tools |
| Board/installation profile | app `RocketProfile` + FC NVS | board + airframe calibration and flown gains |
| Controller profile | resolved subset pushed to FC | what the flight computer executes |

Put the motor designation(s) you intend to fly in the profile. A new rocket
adds one JSON profile and its source model; the simulator and app should resolve
the same id rather than repeating per-vehicle constants in `scenarios.py` or
`config.h`.

The simulator can load a profile directly:

```python
from tinkerrocket_sim.rocket.vehicle_profile import load_profile, to_rocket_definition
rd = to_rocket_definition(load_profile("vehicles/67mm-guidance-testbed.json"), "F67W")
```

Control-fin authority is **opt-in** (`use_control_aero=True`): a full-fin
profile's coefficients are not automatically the trailing-edge-tab authority a
given flight used. The simulator's direct accel→fin map also has an opt-in
qbar/V² schedule (`SimConfig.pn_accel_to_fin_qbar`, with `..._v_ref`, `..._v_min`
and `..._max_scale`); it is off by default so the existing flown path is
unchanged.

## Current example: 67mm Guidance Testbed

`67mm-guidance-testbed.json` was generated from the provided
`vehicles/models/67mm Guidance Testbed.ork` (4 freeform fins, body 0.835 m).
Important open points are recorded in its `notes` and `sources`:

- the model has **4 full fins**; the user confirmed that the trailing-edge tab
  on the back edge of the Fusion model is the actuated fin surface. The
  Fusion OGS display mesh contains a separate tab body measuring **56.0 mm
  span x 47.4 mm chord x 13.0 mm thick**; it is modeled as the `tail.tab`
  `fin_tab` control surface. The full stabilizer is `tail` (`role:
  stabilizing`, not actuated);
- the OpenRocket model has no separate tab geometry, so the full-fin
  `surface_kind` is `full_fin`; the provided CFD is for a **3-fin** design
  and is out of date for the current 4-fin/tab geometry, so it is not applied
  and needs a 4-fin rerun (or flight identification). Tab placement is
  trailing-edge aligned with the parent fin pending the Fusion assembly
  transform;
- the isolated-talk tab estimate is kept only for reference; it is not used for
  control. A profile-based Dec 6 diagnostic with it over-drove (30 deg tilt by
  0.92 s, 83 m apogee), so authoritative 4-fin tab coefficients are required
  before `use_control_aero` will build a control plant;
- the flight motor `F67W` was added to `tinkerrocket-sim/motors` from the
  ThrustCurve RASP data (0.9 s burn, 81 g total, 30 g propellant);
- the loaded OpenRocket F67W simulation gives 147.6 m / 52.0 m/s (vertical,
  launch-rod condition) versus the 2026-12-06 flight's 130.7 m / 47.7 m/s with
  the log already ~7.8° off vertical at flight-stabilization engage; this is a plausible
  match, not proof, because the flight's actuated tab geometry is not in this
  ORK;
- mass/CG/inertia come from the stored simulations, whose launch masses are
  ~0.035 kg above the component sum (consistent with fin-fillet/subcomponent
  mass the parser does not read); the profile records both and warns;
- control defaults are populated: flight-stabilization factory values, roll from the
  2026-12-06 flight settings, pitch/yaw factory values, and an opt-in qbar
  schedule. The 2026-12-06 flight record is a validation datum, not a plant
  identification; it marks the unlogged flight-stabilization tilt/gain overrides. Actuator
  dynamics and a fitted plant identification are still placeholders.

Resolve those before using the profile to size gains or fly.
