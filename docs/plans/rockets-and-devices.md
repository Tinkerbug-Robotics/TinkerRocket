# Rockets and devices

**Status:** in work on `app/rockets-and-devices`, both apps (iOS and Android), same rules.

The front page gets two separate lists:

- **Rockets:** every rocket set up. A rocket holds its own settings and one settings set per board flown in it.
- **My Devices:** the physical boards that have been set up (linked), including base stations.

A rocket can fly one or more boards, and a board can fly in more than one rocket. A board itself holds one
settings set (its NVS), so at any time it belongs to **one** rocket: the last one it was in.

## Decisions (user, 2026-11-27)

1. **Which settings a board uses when it connects:** the first time a board is set up, the user picks its
   rocket. After that, the board uses the **last rocket it was in**, until the user moves it to another rocket.
2. **Offline editing:** a board's settings inside a rocket can be edited with nothing connected. The edits are
   saved and sent the next time that board connects while it is in that rocket. The edited groups win over the
   board's copy; every other group is still read from the board, as today (#915).
3. **New boards:** the setup sheet asks which rocket the board is in: an existing rocket, or a new one (the
   default when there are no rockets, named after the board). Only boards set up this way are in My Devices.
4. **Old profiles:** each existing profile becomes a rocket. A profile bound to a board becomes that rocket
   with that board in it. A profile bound to no board becomes a rocket with no boards whose settings are kept
   as **starting settings** for the first board added to it.

## Data model

### Rocket (new)

| Field | Type | Notes |
|---|---|---|
| `id` | UUID | Migrated rockets reuse the old profile's id, so pre-flight checklists keyed by it carry over. |
| `name`, `notes` | String | |
| `createdAt`, `updatedAt` | Date | Apple reference-date seconds in JSON on both platforms, as for profiles. |
| `drogueRateFps`, `mainRateFps`, `mainDeployAltAglFt`, `ballisticDragK` | Float | Recovery. App-only, never sent to a board. Moved here from the profile. |
| `apogeeAglFt` | Double, default 3000 | Expected apogee, ft AGL. Drift Prediction input (see below). App-only. |
| `drogueDeployAltAglFt` | Double?, absent by default | Where the drogue opens, ft AGL. Absent = at apogee. App-only. |

Stored one file per rocket, like profiles: iOS `Application Support/Rockets/<UUID>.json`; Android
`filesDir/rockets/<UUID>.json`. Uppercase UUIDs.

### Board settings in a rocket (the existing `RocketProfile`)

`RocketProfile` stays the record that holds everything sent to a board (servo, PID, roll, guidance, fin layout,
camera, IMU mounting and rate, GNSS log, antenna offset, pyro) plus the board's calibrations. It gains:

| Field | Type | Notes |
|---|---|---|
| `rocketId` | UUID? | The rocket it belongs to. nil only before migration. |
| `lastUsedUnitID` | String? | Same JSON key; now means **the board this settings set is for**. nil = the rocket's starting settings. No longer exclusive: one board can have a settings set in each of several rockets, but at most one per rocket. |
| `pendingGroups` | [String] | Config groups edited offline (or owed after a move), to send at the board's next connection in this rocket. Raw names below. Default empty. |
| `boardReadAt` | Date? | When settings were last read from or sent to the board. nil = never; such a set has only defaults, so a move into this rocket reads the board rather than overwriting it. |

The profile's `name` and recovery fields are a **copy** of its rocket's, kept in step by the store
(`updateRocket` writes them to every settings set of the rocket). Readers of the active settings (voice
callouts, landing predictor, Drift Cast, flight records) therefore see the rocket's values unchanged; writers
(settings' recovery section, Drift Cast write-back, the rocket page) write the rocket. (iOS does it this way; a
platform may instead read the active rocket directly. The behavior is the same.)

### Config groups

One group per configuration command, the same names on both platforms (Android's existing `ConfigGroup`):

| Raw name | Command | Fields |
|---|---|---|
| `SERVO` | 12 | `servoBias1-4`, `servoHz`, `servoMinUs`, `servoMaxUs`, `finTravelDeg` |
| `PID` | 13 | `pidKp`, `pidKi`, `pidKd`, `pidMinCmd`, `pidMaxCmd` |
| `SERVO_ENABLE` | 14 | `servoControlEnabled` |
| `GAIN_SCHEDULE` | 22 | `gainScheduleEnabled` |
| `ROLL_CONTROL` | 31 | `useAngleControl`, `rollDelayMs`, `rateCapDps`, `kpAngle`, `integralSepThreshold`, `rollMinSpeedMps` |
| `ROLL_PROFILE` | 26 | `rollWaypoints` |
| `GUIDANCE` | 32 + 65 | `guidanceEnabled`, every `pn*` field |
| `FIN_LAYOUT` | 66 | `finRingMode`, `finServoAtSlot`, `finReverse`, `finRollReverse` |
| `CAMERA` | 33 | `cameraType` |
| `IMU_ORIENT` | 64 | `imuOrientSetting` |
| `IMU_RATE` | 67 | `imuRateHz` |
| `GNSS_LOG` | 79 | `gnssLogSetting` |
| `ANTENNA_OFFSET` | 81 | `antennaOffsetKnown`, `antennaXMm`, `antennaYMm`, `antennaZMm` |
| `PYRO` | 34 | `pyro1-4Enabled`, `pyro1-4TriggerMode`, `pyro1-4TriggerValue` |

Each platform has, per group: compare two profiles, copy the group's fields from one profile to another, and
send the group to a connected board. Calibrations are not a group: they keep today's rule (pushed when tagged
with this board, advisory otherwise).

### The board's rocket

A map **unitID → rocket id** ("the last rocket it was in"): iOS UserDefaults `rocketOfBoard.v1`
(`[String: String]`); Android SharedPreferences `rocket_profiles` / `rocket_of_board` (JSON object).

## Store API (RocketProfileStore on both platforms)

- `rockets` (sorted by name), `rocket(id)`, `addRocket(name)`, `renameRocket`, `updateRocket(id) { … }`,
  `deleteRocket(id)` (also its board settings, map entries pointing at it, and its pre-flight config),
  `duplicateRocket(id)` (new id, "<name> copy", recovery and notes copied; the source's starting settings, or
  else its first board's settings, become the copy's starting settings with calibrations and board cleared; no
  boards).
- `boardSettings(rocketId)` (with a board), `startingSettings(rocketId)`, `settings(rocketId, unitID)`,
  `rockets(containing: unitID)`.
- `rocketOfBoard(unitID)`; `addBoard(unitID, to: rocketId)` returns the settings set, creating it if missing:
  from the rocket's starting settings when there are some (they become this board's, with `pendingGroups` =
  every group), otherwise factory defaults with `boardReadAt` nil.
- `moveBoard(unitID, to: rocketId)`: adds the board if needed and sets the map. If the board's set in that
  rocket has `boardReadAt` set, every group becomes pending (the board still holds the old rocket's settings).
- `removeBoard(unitID, from: rocketId)`: deletes that settings set; clears the map entry if it named this rocket.
- `updateOffline(id) { … }`: like `update`, and adds every group whose fields changed to `pendingGroups`.
- `profile(boundToUnitID:)` now returns the settings set of the board's current rocket (falling back to the
  newest set for that board). Relay lookups by (network ID, rocket ID) go through it unchanged.
- `activeRocket`: the rocket of the active settings set.

### Migration (once; iOS key `rocketsMigratedV2`, Android `rockets_migrated_v2`)

For every profile with no `rocketId`:
1. Create a rocket with the profile's id, name, notes, recovery fields and dates (unless a rocket file with that
   id already exists).
2. Set the profile's `rocketId` to it, and `boardReadAt` to its `updatedAt` when it has a board.
3. A profile with a board sets the map for that board; when several profiles claim one board, the most
   recently updated one wins (today's rule).

Pre-flight configs keyed by the old profile id now name the rocket with the same id: no change on disk.

## When a board connects (ActiveRocketSyncer)

1. Wait for the config readback and the unit ID, as today.
2. Find the board's rocket: the map; else the newest settings set naming this board (and set the map).
3. **No rocket:** state `needsRocket`; nothing is read or sent. The dashboard shows the setup sheet (first
   time) or a "Which rocket is <board> in?" sheet (a set-up board with no rocket, e.g. after its rocket was
   deleted). Choosing calls `moveBoard`, and the syncer continues from step 2.
4. Get or create the board's settings set in that rocket (`addBoard`) and make it active (no push, as today's
   self-selected bind).
5. Read the board: adopt as today (rocket wins), **except** the groups in `pendingGroups`, whose fields keep the
   app's values. Then send the pending groups, clear them, and set `boardReadAt`. A set with `boardReadAt` nil
   and no pending groups is simply read (it is new). Groups sent this connection are protected from the late
   one-shot adopts (orientation, extras, camera, antenna) for the rest of the attach.
6. State: `synced`, `adopted(groups read from the board)`, and a separate list of the groups just sent
   ("Sent changes made offline: Pyro, PID"). A settings set never read before reports one line ("Read this
   board's settings into <rocket>") instead of every group.
7. The map changing for the attached board (the user moved it while connected) re-runs from step 2.
8. The old "last flown as <profile> — Switch" suggestion is off: a board now has settings in every rocket it
   flies in, so that is the normal case. The board's rocket changes from the rocket page.

Editing a board's settings while that board is connected and in that rocket sends at once, as today. Editing
any other set (another rocket's, or with the board away) goes through `updateOffline`.

## Screens

- **Front page:** **Rockets** at the top, then **My Devices**, then the existing buttons.
- **Rockets:** list of rockets (name; boards in it). Add, rename, duplicate, delete. Reachable from the front
  page and from the connected dashboard's rocket button; when a rocket is connected directly, today's sync
  section (status, created note, calibration advisories, unverified groups, Send all) sits at the top.
- **Rocket:** name and notes; Recovery (apogee, drogue deploy, descent rates, main deploy altitude, drag; see Drift Prediction); Pre-flight checklist (opens
  the rocket's checklist editor); **Boards:** each board in the rocket with its type, "Flying in this rocket" or
  "Now in <other rocket>", queued-change count; tap opens that board's settings; "Move here" for a board whose
  current rocket is another one (confirm when connected: its settings are sent now); swipe to remove; **Add
  board** picks from My Devices' flight computers not in this rocket. Starting settings, when present, show as a
  row of their own.
- **Board settings in a rocket:** the existing settings screen, opened for a given settings set. When that board
  is connected and in this rocket it is live, as today. Otherwise offline: device-state sections (radio,
  network, firmware, calibration actions, test fire) are hidden with a note, and edits are queued.
- **My Devices:** only set-up (provisioned) devices. A flight computer's detail adds a **Rockets** section: the
  rockets it is in, with the one it flies in now.
- **Setup sheet:** adds **Rocket**: a picker of rockets plus "New rocket" with a name (default: the board's
  name). New rocket is the default when no rockets exist. Skip keeps today's meaning and puts the board in a new
  rocket named after it.

## Other readers

- Recovery (voice callouts, landing predictor, Drift Cast seed and write-back, settings' recovery section):
  the active rocket.
- Pre-flight: keyed by rocket id; the master editor lists rockets; the run screen uses the active rocket.
- Saved flights: `rocket_profile` (JSON key unchanged) now holds the board's current rocket's name.
- Docs: `docs/design-language.md`'s "one settings screen per connected device" rule is replaced by this page.

## Tests (both platforms)

Store: migration (bound, unbound, two claimants, idempotent), add/move/remove board, starting settings consumed
once, delete cascades, `updateOffline` marks only changed groups, group compare/copy covers every field. Syncer:
board with no rocket waits; first connect reads; pending groups sent and kept against the readback; protected
groups survive late adopts; moving while attached re-binds.

## Pre-flight checklists: the Step Menu (user, 2026-11-27; revised the same day)

The front page's **Preflight Checklist** page has two parts:

- **Step Menu** (was "Master Checklist"). Under its header, in small type: "Steps available for use on any
  checklist. Add and reorganize steps here for inclusion on rocket specific checklists. Steps marked “auto” are
  verified by the app." The user adds (custom step, or one of the auto checks, each auto kind once), edits
  (tap), removes (with a confirm: it leaves every rocket's checklist too) and reorders steps by **holding and
  dragging** a step (no arrows).
- **Rockets**, with "Assign and order steps for each rocket." in small type under the header: each rocket's
  checklist, also reachable from the rocket's own page.

A **rocket's checklist** is an ordered list of steps **assigned from the Step Menu**. Its editor lists the
assigned steps in run order (hold and drag to reorder, remove to take one off), and below them the Step Menu
steps not assigned to this rocket, each with an add button (appends to the end). Steps are edited only in the
Step Menu, so an edit shows on every rocket using the step.

### Model

`PreflightRocketConfig.assignedIds` (ordered UUIDs of Step Menu steps; JSON key `assignedIds`) is the rocket's
checklist. Ids no longer in the menu are skipped. **A rocket with no `assignedIds` (no config, or checked state
only) has no steps**: a new rocket starts empty. `PreflightMaster.stepMenuMigrated` (JSON key, bool, default
false) records that the one-time migration below ran; before it has, an untouched rocket still reads as the
whole menu and an old-shape config the old way.

Removing a step from the Step Menu removes it from every rocket's `assignedIds` and checked state. `checked`
(the run state) is unchanged.

### Migration (once, at app start, with every rocket's id: `migrateToStepMenu(rocketIds)`; skipped when
`stepMenuMigrated` is true)

A config is *pending* when `assignedIds` is absent and any old field (`disabledMasterIds`, `extraItems`,
`orderedIds`) is set.

1. The **original menu** is the current menu minus every id in any pending config's `extraItems`.
2. Every pending rocket's order is its old effective list computed against the original menu.
3. Every other rocket (in `rocketIds` or with a config) that has no `assignedIds` gets the original menu ids:
   exactly what it showed, so nothing changes for it.
4. The extras (de-duplicated by id) are appended to the menu **with their ids**, so their checked state still
   matches; then each pending config gets its order as `assignedIds`, old fields cleared.
5. `stepMenuMigrated` = true is written last.

A second run does nothing.

### Tests (both platforms)

A new rocket has no steps; assign appends; reorder (drag: move from offsets to offset); remove from a rocket;
delete from the menu cascades; migration keeps a customized rocket's order and ticks, gives untouched rockets
(no config, checked-only) exactly the menu they showed, never gives one rocket another's extras, sets the marker,
and a rocket created after it (no config) stays empty on the next launch.

## Drift Prediction (user, 2026-11-27)

The front page's **Reverse Drift Cast** button becomes **Drift Prediction**: where a rocket lands if it flies at a
given day and time, from the forecast winds (what the original DriftCast did). Reverse Drift Cast (where to aim
so the rocket lands on a target) is a guidance tool, so it moves into the **Guidance** section of a board's
Control settings (shown only where the board has fin control): a "Reverse Drift Cast" row with the caption "Aim
point for a landing target, from forecast winds." It replaces the line "Aim point is currently the pad
(overhead)…". It opens today's screen, seeded from that board's rocket; Send to Unit works there when the board is
connected.

### Rocket fields

`apogeeAglFt` (default 3000) and `drogueDeployAltAglFt` (absent = at apogee), in the table above. Tolerant
decode: a missing key reads as its default. They are not copied into board settings sets: nothing on a board
reads them. The live landing prediction reads the drogue deploy from the active board's rocket (below).

### Descent model (forward: apogee to the ground)

- Apogee is straight over the pad (no weathercocking or boost drift).
- Layers 1000 ft thick from the ground up, split at the drogue-deploy and main-deploy altitudes.
- A layer's fall time, by its middle altitude: below main deploy, main rate; else above drogue deploy, free fall
  (below); else drogue rate. So a drogue set below the main deploy altitude means no drogue phase.
- Free fall starts from rest at apogee, with quadratic drag k = `ballisticDragK` (1/m): the fall distance is
  s(t) = ln(cosh(t*sqrt(g*k)))/k, so t(s) = acosh(exp(k*s))/sqrt(g*k); with k = 0, t(s) = sqrt(2*s/g). A layer
  [lo, hi] (ft) takes t(apogee - lo) - t(apogee - hi), in meters, g = 9.80665.
- The drogue deploy altitude is clamped to [0, apogee].
- Drift: with the wind at the layer's middle altitude, all the way down (as today).
- Winds: the Open-Meteo forecast at the launch site for the launch hour in UTC (as today). When the API answers
  with an error, its `reason` is shown.
- Reverse Drift Cast uses the same layer times, with the rocket's drogue deploy and drag k.

`predictLanding(launchLat, launchLon, apogee, drogueDeploy, drogueRate, mainRate, mainDeploy, dragK,
launchTimeUTC)` returns the landing point, the track (apogee first), the wind profile, distance (m) and bearing
(deg) from the pad, and the descent time (s). The descent itself is a pure function, for tests.

### Live landing prediction (user, 2026-11-27)

The in-flight prediction uses the rocket's drogue deploy and drag k as well (absent drogue deploy = today's
behavior exactly).

- `simulateDescent` takes an optional free-fall origin, `freeFallFromAglFt` (default: the start altitude): the
  altitude from which the rocket would have fallen from rest. Free-fall layer times use it in place of the
  apogee: t(origin - lo) - t(origin - hi).
- The descent wrapper (`simulateDescentForLanding`) takes `drogueDeployAglFt` and `dragK`. The rocket is
  **falling free** when its altitude is above both the drogue deploy and the main deploy. Then:
  - the observed fall rate is NOT used as the drogue rate (it is free-fall speed); the profile rates apply below;
  - the free-fall origin is the current altitude plus the distance a fall from rest takes to reach the observed
    fall speed v0 (m/s): s0 = -ln(1 - k*v0^2/g)/(2k), with k*v0^2/g capped at 0.999 (a reading at or above
    terminal speed); with k = 0, s0 = v0^2/(2g). v0 below 0 counts as 0.
  Otherwise (drogue or main open) the observed-rate override is as today.
- Coast (ascent then descent): the descent from the predicted apogee passes the drogue deploy and the same drag k
  the ascent uses (so the k ± 50% spread covers the free fall too), observed rate 0, so the free fall starts from
  rest at apogee.
- Which rocket: the active board's (`rocketId` of the active settings set). The prediction never guesses a
  deployment from telemetry: altitude alone decides.

Tests (both platforms): no drogue deploy gives exactly today's tracks (descent and coast); above a late drogue the
descent time is the free fall from the equivalent origin plus drogue and main; a faster observed fall lands
sooner than one from rest; below the drogue deploy the observed rate still replaces the drogue rate; the
equivalent distance round-trips (the speed reached after s0 from rest is v0) and is capped at terminal speed;
coast with a late drogue has a shorter descent than with the drogue at apogee.

### Screen

- Title **Drift Prediction**. Toolbar: Use GPS, Done.
- Map: the pad (red), the predicted landing (green flag, "Predicted Landing") and the descent track. A tap sets the
  pad. Map source menu as today. No 3D.
- **Rocket:** a picker of rockets (the last one used here, else the active one, else the first). Fields: Apogee,
  Drogue at Apogee (switch), Drogue Deploy (only when the switch is off; turning it off starts at half the apogee,
  rounded to 100 ft), Drogue Rate, Main Deploy, Main Rate, Drag k. Edits save to the rocket. With no rockets the
  fields stand alone, unsaved, with the line "Add a rocket to save these."
- **Launch:** latitude and longitude (from GPS on open), date and time (default: the next whole hour). Caption:
  "Forecast winds, up to 16 days ahead."
- **Predict** button.
- **Landing:** position, distance from the pad, bearing (degrees and 16-point compass, e.g. "62° ENE"), descent
  time, winds for (the forecast hour, UTC), ground elevation. Then the wind table.

### Rocket page

Recovery, in this order: Apogee, Drogue at Apogee switch, Drogue Deploy (when the switch is off), Drogue Rate,
Main Deploy, Main Rate, Drag k. Footer: "For landing predictions; kept in the app. Before the drogue opens the
rocket falls with Drag k (about 0.0005 for 54 to 65 mm; 0 = no drag)."

### Tests (both platforms)

Free-fall time against the closed form (k = 0 and k > 0); drogue at apogee gives exactly the old forward track;
with a uniform wind the drift is wind speed times descent time, and a late drogue lands nearer the pad (less time
up); a drogue below the main deploy altitude has no drogue phase; drogue deploy above apogee is clamped; an old
rocket file decodes with the defaults; the bearing compass labels.
