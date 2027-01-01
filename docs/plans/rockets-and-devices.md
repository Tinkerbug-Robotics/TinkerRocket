# Rockets and devices

**Status:** the 2026-12-22 rework (boards and rockets) is built in both apps (iOS and Android), same rules. It has not
been tried on a board yet: see *Bench checks*. It replaces the 2026-11-27 model, in which every board kept a settings
set of its own inside each rocket it flew in.

Two things, kept apart everywhere in the apps:

- A **board** is a physical flight computer (a **Beetle** or a **Mantis**) or a base station. Boards are what
  Bluetooth discovers and what **My Devices** lists. A board has a name, a hardware ID, a **Board ID** (its 1 to
  254 radio ID), a network ID, firmware and calibrations.
- A **rocket** is an airframe. **Rockets** lists them. A rocket owns its settings: everything a board is sent
  (pyro, IMU mounting and logging, GNSS logging, antenna offset, fin control, camera), plus its recovery numbers,
  notes and pre-flight checklist.

A board flies in one rocket at a time, its **current rocket**, or in none (**Unassigned**). A rocket can be flown
by different boards. The board's rocket is picked on the board's page in My Devices (also at first setup, and from
the connected dashboard). A rocket's settings are edited on the rocket's page, with or without a board.

## Decisions

User, 2026-12-22:

1. **One settings set per rocket.** Settings belong to the rocket. Any board assigned to it is sent the rocket's
   settings at its next connect (pyro included, after the confirm shown when the board is assigned), and an edit
   made anywhere (the rocket page, or a connected board flying in it) is the rocket's. Calibration, Board ID, name
   and network stay with the board.
2. **My Devices is about boards.** Devices are added there. A flight computer's row is labelled Beetle or Mantis with
   a board icon, shows its identifiers, and says "Current Rocket: <name>" or "Current Rocket: Unassigned". Its page
   picks the rocket it flies in now. "Rocket ID" is called **Board ID**. Base stations stay as they were.
3. **The rocket page edits the rocket.** Every rocket setting can be changed there with nothing connected. It does
   not assign boards, and it has no calibration (calibration needs a board).
4. **Discovery shows boards.** A discovered flight computer is listed as a board (Beetle or Mantis when known)
   with its current rocket, and the connected screen names the board's current rocket at the top.

Three rules added while working decision 1 out (2026-12-22):

- **The app never sends a board a value nobody chose.** A rocket *owns* a config group once a person set it or a
  board vouched for it. A board assigned to the rocket is sent the groups the rocket owns and is read for the rest,
  and what is read becomes the rocket's. So a rocket flown only with a Beetle does not reset a Mantis's fins,
  camera or antenna offset to factory defaults, and setting only the pyro channels on a new rocket's page does not
  replace a board's IMU mounting.
- **Nothing counts as sent until the flight computer has it.** The flight computer is normally off when the phone
  connects, and a setting written then waits in the out computer's memory, where a pulled battery loses it. So
  settings go out only while the flight computer runs, and a board stays *owed* a setting until the flight computer has
  had time to take it (about a second each) or, for the pyro channels, reports it itself.
- **Updating the app sends nothing new by itself.** Where boards in one rocket held different settings under the
  old model, one of them sets the rocket and the others are asked which rocket they fly in (*Stores from an older
  build*).

Kept from 2026-11-27:

- **New boards:** the setup sheet asks which rocket the board is in: an existing rocket, or a new one (the default
  when there are no rockets, named after the board). Only boards set up this way are in My Devices, and any other
  that is in a rocket.
- **Connecting is not a command** (#915): where the board is owed nothing, it is read, not written.

## Data model

### Rocket

| Field | Type | Notes |
|---|---|---|
| `id` | UUID | Migrated rockets reuse the old profile's id, so pre-flight checklists kept under it carry over. |
| `name`, `notes` | String | |
| `createdAt`, `updatedAt` | Date | Apple reference-date seconds in JSON on both platforms, as for profiles. |
| `drogueRateFps`, `mainRateFps`, `mainDeployAltAglFt` | Float | Recovery. App-only, never sent to a board. (`ballisticDragK` was dropped 2026-11-27; see Drift Prediction.) |
| `apogeeAglFt` | Double, default 3000 | Expected apogee, ft AGL. Drift Prediction input (see below). App-only. |
| `hasDrogue` | Bool, default true | Off for a rocket with one descent rate (see "No drogue" below). App-only. |
| `airframe` | object, missing until entered | The airframe's CFD, weight, servo and motor numbers (see *Airframe numbers* below). App-only. |

Unchanged, one file per rocket: iOS `Application Support/Rockets/<UUID>.json`; Android `filesDir/rockets/<UUID>.json`.
Uppercase UUIDs.

### A rocket's settings (`RocketProfile`)

**One record per rocket**, with the rocket's id: every config-group value, plus `ownedGroups` ([String], raw names in
the order of the table below; a missing key reads as empty). One file per rocket in a new folder, values and
ownership in one write: iOS `Application Support/RocketSettings/<UUID>.json`, Android
`filesDir/rocket_settings/<UUID>.json`. Every rocket has one, from the moment it is added (factory defaults, owning
nothing).

The type keeps its name, and its copy of the rocket's name and recovery numbers, which `updateRocket` keeps in step
(screens, flight records, the voice callouts, the landing predictor and Drift Cast read them there; which rocket's
is in *Other readers*). These fields leave it: `rocketId`, `lastUsedUnitID`, `pendingGroups`, `boardReadAt` / `boardReadAtMs`,
`magCal`, `sensorCal`. There are no starting settings any more: the rocket's settings are always there.

### A board (`BoardRecord`)

One small record per flight computer, keyed by hardware ID (`unitID`):

| Field | Notes |
|---|---|
| `rocketId` | The rocket it flies in now. nil = Unassigned. |
| `lastRocketId` | The rocket it was last in, for an Unassigned board. Shown, never used to send anything. |
| `owed` | Raw names of the config groups the board is not known to hold yet. Only owned groups of its current rocket. |
| `tooOldFor` | Raw names of the groups it was sent whose newest settings its firmware does not have (*Firmware updates*). Left out when there are none. |
| `pyroOver` | What the board may be sent the rocket's pyro settings over without a question (*Pyro settings the phone has not seen*): `any` (a person said to send them), or `held`, up to eight sets of four channels the board can hold as far as this phone knows. Left out when the board is owed no pyro settings and has been read since it was put in its rocket. |
| `magCal`, `sensorCal` | The board's saved calibrations (tagged with its hardware ID, as before). `magCal` also keeps `rocketId`, the rocket the board was in when it was calibrated (missing: not known). |

All records are in **one file**, a JSON object keyed by hardware ID, written atomically (one write per change): iOS
`Application Support/Boards.json`, Android `filesDir/boards.json`. (Not UserDefaults or SharedPreferences: the order
of this write and the settings file matters, below.) **It is the only thing that says which rocket a board is in.**
A record is made the first time something has to be kept for the board, and Forget keeps it (Unassigned), for its
calibrations.

On load: a board naming a rocket that does not exist is Unassigned, and `owed` is cut to groups its rocket owns.
`pyroOver` goes with a board that is in no rocket. A board that is owed `PYRO` and has none (its record is from a build
before 2026-12-29) gets `any`: that change is sent once more as the build that kept it would have sent it. Of a board
that is owed no `PYRO`, only `any` is kept.

### Config groups

One group per configuration command, the same names on both platforms:

| Raw name | Command | Fields | Beetle |
|---|---|---|---|
| `SERVO` | 12 | `servoBias1-4`, `servoHz`, `servoMinUs`, `servoMaxUs`, `finTravelDeg` | no |
| `PID` | 13 | `pidKp`, `pidKi`, `pidKd`, `pidMinCmd`, `pidMaxCmd` | no |
| `SERVO_ENABLE` | 14 | `servoControlEnabled` | no |
| `GAIN_SCHEDULE` | 22 | `gainScheduleEnabled` | no |
| `ROLL_CONTROL` | 31 | `useAngleControl`, `rollDelayMs`, `rateCapDps`, `kpAngle`, `integralSepThreshold`, `rollMinSpeedMps` | no |
| `ROLL_PROFILE` | 26 | `rollWaypoints` | no |
| `FLIGHT_STABILIZATION` (stored as `GUIDANCE`) | 65 | `flightStabilizationEnabled`, every `pn*` field | no |
| `FIN_LAYOUT` | 66 | `finRingMode`, `finServoAtSlot`, `finReverse`, `finRollReverse` | no |
| `CAMERA` | 33 | `cameraType` | no |
| `IMU_ORIENT` | 64 | `imuOrientSetting` | yes |
| `IMU_RATE` | 67 | `imuRateHz` | yes |
| `GNSS_LOG` | 79 | `gnssLogSetting` | yes |
| `ANTENNA_OFFSET` | 81 | `antennaOffsetKnown`, `antennaXMm`, `antennaYMm`, `antennaZMm` | no |
| `BATTERY` | 88 | `batteryType` (0 LiPo or Li-ion, 1 LiFePO4) | yes |
| `PYRO` | 34 | every `pyro1-4*` field | yes |

Sent in this order. Android takes iOS's visible names (Servo, PID gains, Servo control, Gain schedule, Roll control,
Roll profile, Flight stabilization, Fin layout, Camera, IMU mounting, IMU rate, GNSS log, GNSS antenna offset, Battery
type, Pyro).

Two ways to compare a group in two records, both pure, both ignoring roll waypoint ids and the legacy waypoint mode:
**the same** (exactly equal; what an edit changed) and **the same on the wire** (equal at the precision the board
reports it back, the rule `adopt` always used; what a report changed). In the limits of a channel that fires on the
way up, a flight computer takes a 0 for one that was not given, and reports what it goes by instead: for the tilt since
launch the tilt when it fires, for the least height and climb 15, and a delay until a predicted tilt of 0 as off. On the
wire a 0 is the same as that, and so is a least height or climb under 0.05, which is reported as 0.0. (Only a channel
that is off can be sent one: with the channel on it is refused.)

Three groups come back from the board in **two parts**, in different reports, and either may be missing: `SERVO`
(`servoBias1`, `servoHz`, `servoMinUs`, `servoMaxUs` in the main `config` report; `servoBias2-4`, `finTravelDeg` in
the servo report), `ROLL_CONTROL` (the switch, delay and minimum speed; the three gains, which can be "firmware
default") and `FLIGHT_STABILIZATION` (`flightStabilizationEnabled`; everything else). Every other group comes back
whole or not at all. What only the main `config` report carries (`SERVO`'s first part, `PID`, `ROLL_CONTROL`, and the
groups that are nil without it) is *reported* only once that report has arrived on this connection: a readback made by
another report holds the app's defaults there.

**Which groups apply to a board** (iOS `ConfigGroup.applies(to: BoardFamily?)`, Android
`ConfigGroup.appliesTo(family)`; pure, independent of the app edition): a **Beetle** has no servos, no camera port and
a built-in antenna, so only the groups marked "yes" apply to it. Every group applies to a **Mantis** and to a board
whose family is **unknown** (how every board was treated before this rule). A group that does not apply to a board is
never read from it and never sent to it. (A Beetle's firmware stores and reports servo, fin, flight stabilization and
camera values like any other board's; they mean nothing there and must not become a rocket's.) Below, `A` is the set
of groups that apply to the board at hand.

### Owned groups

`ownedGroups` is the set of groups the rocket has a chosen value for. A group the rocket does not own still has a
value in its record (a factory default, or what a board reported without vouching for it); it is shown, as "not set
yet", and never sent. The set only grows. A rocket comes to own a group in exactly these ways:

- **a person sets it**: an edit on the rocket's page, on a connected board's settings screen or in the dashboard's
  pyro sheet changed it, or the person confirmed the pyro channels as shown (*Rocket Settings*);
- **a board vouched for it**: the board reported the whole group (table below);
- **a person sent it**: Send All, for every group in `A` (but `PYRO` only when it is owned or a channel is on);
- a duplicated rocket starts with its source's; *Stores from an older build* works it out for old rockets.

**When a board vouches for a group** (iOS `RocketConfig.vouches(for:)`, Android an extension in core/session; pure,
twins). Never before the flight computer has *answered* on this connection (*When a board connects*). Then:

| Group | Vouched for when |
|---|---|
| `SERVO` | the main `config` frame has arrived on this connection, and the servo report (`servoExtras`) |
| `PID` | the main `config` frame has arrived on this connection |
| `SERVO_ENABLE`, `GAIN_SCHEDULE` | the value is the flight computer's own (`sensrc` / `gssrc` = `fc`) |
| `ROLL_CONTROL` | the gains are real, not the "firmware default" sentinels (`rollGainsReported`) |
| `ROLL_PROFILE` | the waypoint list is there (an empty list counts) |
| `FLIGHT_STABILIZATION` | the flight stabilization report and the flight computer's on/off are there |
| `FIN_LAYOUT` | the servo report is there, with azimuths that decode to ring slots |
| `CAMERA` | the flight computer's own camera type |
| `IMU_ORIENT`, `IMU_RATE`, `GNSS_LOG` | a value is there |
| `ANTENNA_OFFSET` | the flight computer's own offset |
| `BATTERY` | `bty` is there (in the `config_region` report). -1, nobody has set it on this board, counts as LiPo |
| `PYRO` | `src` is `fc` and the flight computer has it stored (`fnv` true); with a channel that fires on the way up, its limits have come too (`config_pyro_lim`, `src` `fc`) or the wait for them is over (*The waits*). On firmware that names no source: at least one channel on. Never the out computer's copy, and never "nothing stored" (four channels off is then only the default) |

### What a rocket would refuse

The flight computer keeps the setting it has when it is sent one outside its limits, and says so nowhere the app can
rely on. A person can type such a value, and a file can hold one. So the app asks first, with the firmware's limits:
`SettingsLimits.refusal(group, settings)`, pure, twins, gives nil or the reason in the words of the settings screen
("Frequency must be 40 to 400 Hz"). It covers `SERVO`, `PID`, `ROLL_CONTROL`, `ROLL_PROFILE`, `FLIGHT_STABILIZATION` and
`ANTENNA_OFFSET`; the other groups are switches and choices from a list. A number that is not finite is refused.
`PYRO` keeps its own rule (`PyroTriggerRule`, #1775).

What is refused is stored as typed, so the field and the rocket agree. It is not sent, stays owed, and the sync line
says why; every other group is sent. (The three antenna fields store nothing until all three are within the limits, as
before. Activation Speed and the two flight stabilization tilt limits are cut to their range as they are typed.)

`SettingsLimits.notSent(groups, settings)` gives the refused ones of some groups, each with the sync line's text,
`PYRO` first and then in table order. Every text that names what is sent, or waits to be, takes them from there, leaves
them out of its list and gives their reasons instead.

The limits are written down once, in `tests_cpp/fixtures/app_behavior/settings_limits.json` (142 values with the
reason for each). Both apps are tested against it, and a firmware host test (`tests_cpp/test_settings_limits.cpp`)
puts the same values to the firmware's own checks.

### Board family and its name

`BoardFamily` (Beetle = the M boards, Mantis = the V boards) already exists in `AppEdition` on both platforms. It
gains a display name: "Beetle", "Mantis". A My Devices record gets its family from what the board last reported
(`fcBoard`, `ocBoard`, `fcFirmware`, `ocFirmware`), only when the record is a flight computer (a base station's
firmware carries a board suffix too, and must not be read as a Mantis). A connected board's family comes from its own
identity report, then from its record, else it is unknown. Where the family is not known the board is called
**"Flight computer"**: a record never read since those fields existed (2026-10-22, before the Beetles in use), or a
scan result that matches no record. The label is the same in both app editions.

## Store API (RocketProfileStore on both platforms)

iOS names; Android's in the same style. Group sets are `Set<ConfigGroup>`.

- **Rockets:** `rockets` (by name), `rocket(id)`, `addRocket(name)`, `renameRocket`, `updateRocket(id) { … }`,
  `duplicateRocket(id)` (new id, "<name> copy", notes, recovery, settings values and owned groups; no boards),
  a second "Atlas", added, renamed or copied, is "Atlas 2" (only its name tells a rocket from the others where one is
  picked),
  `deleteRocket(id)` (its boards become Unassigned first, in one write; then the rocket's file, then its settings: the
  other way round, an app killed in between would find a rocket without settings and take it for an older build's.
  Android also deletes its checklists, on iOS the caller does).
- **Settings:** `settings(of: rocketId)` (never nil for a rocket that exists), `owned(by: rocketId)`,
  `profiles` (all of them, for observers).
- **Boards:** `boards` (the records), `rocketOfBoard(unitID)` (nil = Unassigned), `boards(in: rocketId)` (sorted
  hardware IDs), `lastRocket(of: unitID)` (nil once that rocket is deleted), `owed(to: unitID)`,
  `calibrations(of: unitID)`.
- **The one way a rocket's settings change** (private):
  `write(rocketId, values, changed, own, except: unitID?)`. `newly` = `own` not owned yet; `owe` = the groups that are
  owned now and are in `changed` or `newly`. Nothing changed and nothing newly owned: nothing is written. Otherwise,
  in this order: **add `owe` to `owed` of every board in the rocket but `except`, one write; then the rocket's values
  and owned groups, one write.** The order matters: killed in between, the app owes a board something it already
  has, which is harmless; the other way round an edit would be undone by the board's next report. A newly owned
  group is owed even where the values already match: the other boards were never known to hold it. A board that is
  newly owed `PYRO` notes the rocket's pyro settings from before the change in `pyroOver.held`: until then they were
  what it held. When the first
  write fails (a full disk), the second is not made: the change stays in memory, and both are tried again at the next
  one, when a board connects, and when the app goes to the background or comes back. At the last two, Android writes the
  list of My Devices again, too: a board that is missing in it leaves its rocket at the next start (*Stores from an
  older build*).
  Until the boards file is written no board is sent anything, and the sync line says so (*States*): closed then, the app
  would not remember what it owes. No failed write stops the app. The first settings of a *new* rocket are the exception
  to the order: they are written before the boards file, so that no board is ever in a rocket without settings, and a
  rocket's own file after it. `changesUnsaved` says that a settings file or a rocket's own file is still to be written;
  it only changes what the screens say (*Screens*) and holds nothing back.
- `edit(rocketId, own: extra = []) { … }`: **a person's edit, from any screen.** Changed = every group that is not the
  same as before; owned = changed and `extra`; owed by every board in the rocket, the connected one included. An
  edit that changes nothing (and owns nothing new) does nothing.
- `take(values, changed, vouched, from: unitID)`: the syncer's read: the same write, `except` that board.
- `moveBoard(unitID, to: rocketId)`: nothing if it is already there. Otherwise one write: `rocketId`, `lastRocketId`
  nil, `owed` = every group the rocket owns (the board holds other settings, whether or not it was here before),
  `pyroOver` = `any` (the question before the move said what the board is sent).
- `unassignBoard(unitID, reason)`: `rocketId` nil, `lastRocketId` = the rocket it left, `owed` empty, no `pyroOver`. The reason
  (`erased`, `differed`, none) is kept in memory only, for the prompt.
- `delivered(groups, to: unitID, tooOldFor: groups)`, `owe(groups, to: unitID, pyroHeld:)`: the syncer's; `tooOldFor`
  is kept with the board until the group is delivered again, or the board leaves the rocket. A delivered `PYRO` drops
  `pyroOver`; `pyroHeld` is what the board is known to hold when `PYRO` is newly owed. `sendAll(to: unitID)`: owns
  every group in `A` as in *Owned groups* and owes the board every owned group in `A`, with `pyroOver` = `any` when
  `PYRO` is among them.
- **Pyro settings the phone has not seen** (below): `pyroOver(of: unitID)`; `pyroHeld(settings, on: unitID)` adds to
  `held`, only while `PYRO` is owed and `any` is not set (the same settings are kept once, and the oldest go past
  eight); `pyroAgreed(unitID)`: the board was read while it is owed no `PYRO`, so `pyroOver` goes;
  `keepPyro(ofBoard: unitID)`: `PYRO` is no longer owed, and `pyroOver` goes.
- `saveMagCal(cal, for: unitID)`, `saveSensorCal(cal, for: unitID)`: works for an Unassigned board too. A calibration
  with a number that is not finite is not stored (it could not be written, and nothing in the boards file with it).
- **The active rocket:** `activeId` is a rocket's id: the rocket of the board whose settings are synced, or were last
  (new key: iOS `activeRocketId`, Android `active_rocket`; when it is missing, the old active profile's rocket).
  `activeRocket`, `activeProfile` (its settings). `suspendActive()` / `restoreActive()`: no active rocket, in memory
  only, while an Unassigned board is the attached one; the saved choice comes back when it disconnects. Changing the
  active rocket never sends anything.
- **What a move does** (pure, for the prompts): with `E` the rocket's owned groups, the move **sends** `E ∩ A` and
  **reads** `A` without `E`.
- `profile(boundToUnitID:)` / `profileBoundTo`, `profile(ofBoardFollowedBy:knownDevices:)` / `profileFor`: the
  settings of the board's **current** rocket, or nil. A caller that shows them as what the board holds must also
  check that the group is owned and not owed (*Other readers*). Naming a downloaded flight: the current rocket's
  name, else the last rocket's.
- **Removed:** `add(name:)`, `duplicate`, `rename`, `delete` (of a profile), `bind`, `update`, `updateOffline`,
  `addBoard`, `removeBoard`, `markSyncedWithBoard` / `markBoardRead`, `noteRocketOfBoard`, `startingSettings`,
  `boardSettings(in:)`, `rockets(containing:)`, `rocketOfBoardMap`, `deleteFallbackActiveId` and its marker.

### Stores from an older build

**A rocket with no settings file is from an older build** (or was added by one since). At load, each such rocket is
converted once from its old records (`RocketProfiles/*.json`, `rocket_profiles/*.json`: `RocketProfile` with the
fields listed above as removed, read through a small legacy type). The profile-to-rocket migration of 2026-11-27
(`rocketsMigratedV2`, `rockets_migrated_v2`) runs first, on the legacy records, unchanged. A board with no record yet
is taken from the old board map (iOS `rocketOfBoard.v1`, Android `rocket_of_board`): "the boards in the rocket"
below.

A legacy record is *read* (a board, and `boardReadAt`), *never read* (a board, no `boardReadAt`), or *starting
settings* (no board). Its **queue** is `pendingGroups`. For one rocket:

1. **Order its records.** First: read records of boards in the rocket; then never-read records of boards in the
   rocket; then starting settings; then other read records; then other never-read ones. Inside each kind: a record
   with a pyro channel on first; then the one last seen (the later of `boardReadAt` and, for a record with a queue or
   never read, `updatedAt`) first; then the smallest id. (`updatedAt` alone will not do: renaming a rocket touched
   every record's.)
2. **The rocket's value for each group** is the first record's that *has a value* for it: a read record, when the
   group applies to its board; a never-read one, when the group is in its queue and is not the factory default;
   starting settings, when it is not the factory default. None: the factory default. For `PYRO`, "not the factory
   default" means a channel is on.
3. **Owned:** the groups whose value is not the factory default, and those a read record (of a board the group applies
   to) had in its queue with that same value.
4. **Each board in the rocket stays, or becomes Unassigned.** It stays when: its record was read, and every group in
   `A` is the same on the wire as the rocket's; or it was never read, its queue names every owned group in `A` and
   those values are the same; or it has no record and the rocket owns nothing. A board that stays is owed its old
   queue, without what the rocket does not own, plus every owned group in `A` whose value a rocket would refuse (it was
   never on the board, and the app says why). Any other board becomes Unassigned, with this rocket as its last and the
   reason `differed`.

So updating the app never adds a setting to what a board that stays will be sent. A board that becomes Unassigned
still holds its own settings: put in a new rocket, it is read; put back in the old one, the confirm says what it
will be sent.

Then, for every board the old records or the old map name: a record with its **newest** calibrations (`calibratedAt`;
only those tagged with its hardware ID, whichever board's record they were in), the magnetometer's with the rocket of
that record. A board the old map puts in a rocket that already has a settings file is Unassigned, with that rocket as
its last. So is a board this build had in another rocket, when an older build that was run in between moved it: that
build then wrote a record for it in the new rocket, and the board may hold that rocket's settings by now. (An old map
that was merely left behind comes with no such record, and changes nothing.)

**A board that was forgotten is in no rocket.** Until 2026-12-22 Forget in My Devices left the board in the old map,
and an older build that is run in between still does. No screen lists such a board, so nobody could take it out again:
what the rocket's boards are yet to be sent would wait for it, and its old settings, with a pyro channel on the first in
the order above, could put the board in use out of the rocket. So a board My Devices has **no record of** is not one of
"the boards in the rocket". Its settings still count, last, and it becomes Unassigned, with that rocket as its last and
no reason. At every later start a board without a record leaves its rocket in the same way. My Devices is read as stored
for this, with the list of hardware IDs from before it (iOS `KnownDeviceStore.storedUnitIDs`, Android `isForgotten`);
when there is none, or it cannot be read, no board leaves, and My Devices starts again with the boards that are in a
rocket, each as a flight computer that was set up (`KnownDeviceStore.keep`). Otherwise the list written next, with only
the first board that connects, would take the others out at the following start. What else a record says comes back when
its board connects.

The new files are written before anything old is touched (settings files, then `Boards.json`); then the legacy record
files are moved to a subfolder, `Before 2026-12-22`. Only the records of rockets that were converted are moved: one
whose rocket is not there (its file could not be read) stays, for the day it can. An older build run afterwards finds
its rockets and no records, so it reads each board and sends nothing. Families come from the My Devices registry as
stored; a board it does not know counts as unknown. Loading a store that is already converted changes nothing on disk,
unless a board was forgotten since.

## When a board connects (ActiveRocketSyncer)

These steps are for the flight computer connected directly, **whatever device the dashboard's tools are on**: a base
station that is active does not stop them. The syncer attaches to the active device when that is a flight computer, else
to the one already attached while it is connected, else to the flight computer connected first. (Android used to attach
it to the active device only.) With two flight computers connected directly, only the attached one is read and sent;
opening the settings, the tools or the rocket picker of the other makes that one the active device, and until then every
text about the other says that it is not synced (`otherBoard`, *States*). The setup sheet asks
about the attached board first, then about the active device; the "Which rocket" prompt about the attached one.

The syncer is **one function, `run()`, called again after anything it depends on changes**, and calling it once too
often changes nothing. It replaces the connect-time pass, the late one-shot reads, the push on a profile switch and the
sends from the settings screens. It runs, on the next main-queue turn, after: a change of the store (`boards`,
`profiles`, or whether the boards could be saved; compare nothing, drop nothing), a new readback, a write acknowledged
or failed, **every telemetry frame of the board** (also one equal to the last), the start and the end of a firmware
hold, of a file download and of a file the board still sends. It has no timers of its own (*Board time*). What it
publishes, it publishes only when that changed.

### What it knows about the connection

Kept with the Bluetooth link (the device object), not with the syncer's attach, so it survives opening another
device's tools, the board being Unassigned and its rocket being deleted. It is dropped when the link drops, but for
what the last point says.

- **Answered:** the flight computer itself has reported on this connection: the first `config_pyro` with `src` `fc`
  has arrived. What *that first one* said about `fnv` is kept. Firmware that names no source counts as answered once
  the board can take settings and `config_pyro` (or the wait for the answer) has come.
- **Can take settings:** telemetry has arrived, `SettingsAccess` is full (the flight computer runs, no firmware
  update is holding), the state is not `INFLIGHT` (the flight computer refuses settings in flight, but the out
  computer acknowledges them), and no file is being downloaded from the board (the out computer hands nothing on
  meanwhile, but acknowledges). **A file the app gave up on counts too, while the board still sends it:** there is no
  command to stop it. It is over with its last piece, or with two telemetry frames in a row without a piece between
  them. (A download whose request failed is over at once, and one of which no piece has come after 30 s.) Until then
  another download, deleting files, the servo test and the fin jog wait as well: "The board is still sending a file.
  Wait until it is done." A test of a pyro channel is refused, as during a download: "The board is sending a file".
- **Board time:** how long the board has been *heard* able to take settings. Each telemetry frame that says so, with
  live data (`ds` absent or 0), adds the time since the frame before it, 1.25 s at most. Any other frame adds nothing
  and breaks the count: the next good frame starts it again. A phone's timer would go on counting for the 2 to 4 s in
  which Bluetooth still shows a board whose battery was just pulled, or while the flight computer hangs. Both clocks
  can be replaced in tests.
- **Taken:** the out computer acknowledges a write at once, keeps it in memory, and hands the flight computer about one
  command a second. So the writes it hands on are numbered (`writes`), and counted once they are acknowledged
  (`acknowledged`) and once the flight computer has had time to take them (`taken`): one more for every 1.25 s of board
  time while an acknowledged one is left. *All* of them count, not only the settings, since they share that memory. The
  commands that stay in the out computer do not: 2, 3, 8 to 11, 17, 18, 20, 23, 40 to 42, 45, 46, 60, 68, 82 and 85 to
  87 (one list, a twin constant; a command nobody listed counts). A write that failed uses up its number. Three things
  do not go in the order written:
  - *The servo test* (24): new angles replace those that wait in the out computer, so they count only while fewer than
    two of them are not taken. The sliders send twenty a second: counted one by one, they would hold every setting for
    minutes.
  - *The tests of a pyro channel* (35, 36) go before the settings that wait. Every write not taken yet is taken one
    place later; the number its acknowledgement has stays.
  - *A simulated flight* takes the settings that wait, and the flight computer refuses them in flight. What was written
    and not taken when it begins (`INFLIGHT`, with bit 0x100 of the flight status for a simulation) is written again
    after it. In a real flight the flight computer asks for nothing, and what waits is still there afterwards.
- **Sent:** for each group, the value last sent on this connection, the number of its last write, whether that write
  failed, and whether the value is **confirmed**. After a write that failed, the value sent before it stands, with its
  own number, as if the later one had not been tried; but it is owed again (below), because only the acknowledgement
  may have been lost:
  - every group but `PYRO`: its write has been taken (and did not fail);
  - `PYRO`: the flight computer's own report shows it: `src` `fc`, `fnv` true, the channels the same on the wire, in a
    `config_pyro` that arrived **after the write was taken**. When a channel fires on the way up, its limits must be
    reported too (`config_pyro_lim`, the frame that follows): `src` `fc`, equal to the rocket's, arrived after the
    write was taken. A flight computer too old to report them is noticed by the wait for the limits, and the channels
    are then enough. Firmware that names no source: as every other group.
  - A device without a peripheral (tests, the Virtual Rocket) acknowledges at once; time still passes by its telemetry.
- **What the last connection left open.** When the link drops, the number of writes not taken yet (21 at most: the out
  computer's queue has 20 places, two of them kept for the end of a firmware update, and one more command may be on its
  way to the flight computer) and the values sent but not confirmed (of a failed write, the value sent before it) are
  kept by hardware ID, in memory, until the app closes. The next connection with that board starts from them, as soon as
  its hardware ID is known: that many writes are acknowledged and not taken, and those values were sent, with no write
  of this connection. The board may still take them, minutes later and after a move to another rocket.

### The waits

All on board time. A wait begins at the end of a run in which its condition holds, and a run in which it does not
drops it. Nothing is ever given up: a wait only changes what is known.

| Wait | While | How long | Then |
|---|---|---|---|
| for the answer | the board can take settings and has not answered | 3 s | An old flight computer behind a newer out computer never answers. Owed groups may be sent, but nothing is vouched for. |
| for the limits | the board can take settings, the flight computer reports a channel that fires on the way up, no `config_pyro_lim` with `src` `fc` has come on this connection, and `PYRO` is not owed, its channels are confirmed, or the pyro question waits for them (*Pyro settings the phone has not seen*) | 3 s | The channels are enough. The rocket keeps the limits it has. |
| for a write to be taken | the board can take settings, and a write is acknowledged and not taken | 1.25 s each | `taken` goes up by one. |
| for a late pyro config | the same as for asking again, and since the write was taken the flight computer has itself reported a config that is not the one sent | 30 s | It never got there (the out computer has room for 18 commands, and acknowledges and drops the next one): `PYRO` is written again. |
| to ask again | `PYRO` is owed, written on this connection, taken and not failed, still the rocket's value, the flight computer has answered, and the board can take settings | 5 s, over and over | The app asks for the readback (command 20). The first time is at once when the write is taken. |

### `run()`

For the attached board `b`; steps 1 to 3 again until nothing changes:

```
no config readback, or no hardware ID yet:  state reading; stop
0. The waits that are over (above) take effect.
R = the board's rocket
none:                                       state needsRocket(reason); no active rocket (in memory); stop
the active rocket is R;  A = the groups that apply to b

1. ERASED OR REPLACED?  (only when the first answer said fnv = false)
     for g in A, owned by R, not owed, not sent (above):
        g is PYRO, or b vouches for g and one of its parts comes back at the factory default where R's is not
        (but no g that b's firmware was too old for: it never held it)
     any such g:  unassignBoard(b, erased); stop          -- asked about, not read

   NEWER FIRMWARE?  g in A, owned by R, not owed, that b's firmware was too old for, and b reports all of it now:
        owe it to b, as if it had not been sent          -- sent again, not read (*Firmware updates*)

   NEVER GIVEN?  BATTERY in A, owned by R, not LiPo, not sent on this connection, and b says nobody has set it (-1):
        owe it to b                                      -- sent, not read

2. READ
     PYRO confirmed, and a later report of the flight computer's differs from it: no longer confirmed or written
     for g in A, not owed:
        sent (a value that did not fail)?
                                   got = the value sent; vouched.  Not confirmed yet: stays owed (owe it to b)
        otherwise                  got = what b reports (SERVO_ENABLE, GAIN_SCHEDULE, CAMERA and ANTENNA_OFFSET only
                                   from the flight computer itself; a pyro channel's limits only from where the
                                   channels came from); nothing reported: skip
                                   R owns g and b does not vouch for it: skip
        vouched, and the last write of g failed: owe it to b, also when the values are equal
        parts b does not report keep R's.  The same on the wire: keep R's own value, no change
     take(values, changed, vouched, from b)               -- owe first, then this
     b is matched and not owed PYRO: pyroAgreed(b)        -- it and R agree on the pyro settings
     for g in PID, SERVO, ROLL_CONTROL, IMU_RATE and GNSS_LOG (only the out computer's copy is ever reported),
     owned: a value the flight computer would refuse was never taken: owe it to b

3. SEND
     b can't take settings, or has neither answered nor used up the wait, or the boards could not be saved: stop here
     for g in owed ∩ A, in table order:
        PYRO confirmed by the flight computer's report (above): delivered; next
        the rocket would refuse it: stays owed, the reason is the state; next
        written on this connection, with the same value: confirmed? delivered.  Otherwise wait; next
        g is PYRO, and b holds pyro settings this phone has not seen (below): not written; next
        g is PYRO: pyroHeld(what b reports as stored, and R's)
        write g; note the value and the write's number; not confirmed, not failed

4. The waits begin or are dropped.  PYRO is due for asking, and this write was not asked about: ask (command 20)
```

**Firmware updates.** Firmware from before a setting came acknowledges it like any other and does nothing with it. After
an update the board reports that setting for the first time, at its default, and step 2 would read that as a change
made on the board: the rocket's setting would be gone, on its other boards too. So `delivered` keeps with the board the
groups its firmware does not have all of, going by its report (`tooOldFor`: roll control without the activation speed,
flight stabilization without the tilt limits, the GNSS log, the antenna offset, and pyro without the limits when a
channel fires on the way up). Once it reports them, they are owed and sent again; after that they are read like any
other. It does not matter how the firmware was updated: by the app, with a cable or from another phone. A setting that
comes later has to join the list in both apps: `hasAllOf` on Android, `hasAll(of:in:)` on iOS.

A group whose confirmed value is the rocket's is `delivered`. **An owed `PYRO` is always written**, also when the
board already reports the rocket's channels: a report in hand can be older than a write still on its way. The one
thing that holds it back is a board with pyro settings this phone has not seen (below). A write that
fails is not sent again on this connection until its value changes or Send All is pressed; it stays owed, and the
state says so.

**Send All** (`sendAll(to:)`) can be pressed whenever there is a readback and a rocket; what the board can't take yet is
owed and goes out when it can. Every group is written again, whatever is known of its last write, `PYRO` too when the
board already reports the rocket's channels (it is what the app offers for settings a board cannot report).

**Calibrations: the board's own counts** (2026-12-29, #2157 `T09-S3`; the phone's copy used to be pushed at every
connect). When the board is first matched to a rocket on a connection and can take settings, and after Send All, it is
asked for its magnetometer (61) and its gyro and high-g calibration (63). What it answers decides, each on its own
(`CalibrationSync`, shared cases `calibration_sync.json`):

- It has one: the board's record takes it, without a question. One with the magnetometer offset, or the gyro and high-g
  numbers, that the record has already changes nothing there, so its date and `rocketId` stay.
- It has none, and the record has a copy: the copy is sent, once, and Settings says "This board had no <kind>
  calibration. The one saved on this phone was sent."
- Neither has one: "No <kind> calibration saved. Run calibration in Settings." <Kind> is "magnetometer" or "gyro", as the
  screens are called.
- No answer: nothing is sent, and the copy stays. An answer that comes when the board can take no settings (a rocket
  update holds them, a file is on its way) sends nothing either: the board is asked again when it can. So is one that was
  let go of before it answered.
- Anything but "applied" and "idle" from the magnetometer means that one is being made. Its screen saves it, with the
  rocket; the sync keeps out.
- One frame reports the gyro's and the high-g's part, and a part the flight computer has not stored reads as zeros in it.
  Zeros are filled in from the phone's copy, and the whole is sent once: the flight computer takes only the part it lacks.
- Nothing goes over a base station's link.

The calibration screens and the high-g correction write the board's record as before, whether or not it is in a rocket.
(A calibration tagged with another board can no longer be stored, so that advisory goes.)

A calibration goes with its board into another rocket. The magnetometer's also depends on what is mounted around the
board, so it should be repeated there: the app keeps the rocket it was made in (`magCal.rocketId`: the board's rocket
when the calibration screen saved it; an offset that was read from the board has none), the question before a move says
so (*Move message*), and so does the Magnetometer row in Settings and on the board's page, in orange (`magNote`:
"Made Dec 19, 2026, in Atlas. Calibrate it again in Comet."). In its own rocket the row says when and where, in gray. An
offset with no rocket gets no such line: its date is the day this phone read it. The saved one keeps its date when the
board reports it again (2026-12-30; opening the calibration screen used to make it today's). The Gyro row says "Made this
power-up." or "Made at an earlier power-up.", from the board's own `cal_state`. The summary line on iOS's rocket card goes
by what the board has reported, not by the phone's copy: "Mag Calibrated", "Mag Calibrated in Another Rocket", "Mag Not
Calibrated", and nothing before it has (#2157 `T09-S8`). What the board is sent does not change.

Why the odd-looking conditions are there. Each was taken out of a simulation of these rules (boards with both their
computers, dropped links, pulled batteries, slow and hanging flight computers, failed writes, app kills), and without
it a board or a rocket ended up with wrong settings:

- *Not before the answer:* the out computer's copy is not what the flight computer will fly.
- *Owed until taken, and only sent to a running flight computer:* a pulled battery empties the out computer's memory,
  acknowledged or not.
- *Time counted by the board's own frames:* a phone's clock counts a setting as taken by a board that is already dead.
- *An owned group only by a vouched report:* an erased out computer reports defaults.
- *The value sent stands for the readback:* the out computer does not report again after a PID, servo, roll control or
  IMU rate write, so the readback in hand is older.
- *An unconfirmed send stays owed after a move,* and *what the last connection left open:* the new rocket took a value
  the board may never get, or the old rocket's arrives after the new one's.
- *A pyro report must come after the write was taken:* the one in hand can match by chance.
- *The limits of a channel that fires on the way up:* they come in a frame of their own; channels that match say nothing
  about the tilt a stage may light at.
- *The battery type is the out computer's own setting,* so it says nothing of an erased flight computer and step 1
  leaves it out. A board nobody has set judges its pack as a LiPo and says so with -1: a rocket with no battery type
  takes that, and one that has LiFePO4 keeps it and sends it.
- *Erased is asked about:* otherwise four channels off would be read into the rocket and sent to its other boards.
- *A value the flight computer would refuse is owed, not read as held:* the out computer reports its copy unchecked.
- *What is read after a failed write is owed:* the write may have got there with only its acknowledgement lost, and the
  report in hand is older. Otherwise the board keeps the value of one rocket while the app shows it in step with
  another.
- *A test of a pyro channel goes first,* and *what a simulated flight cut off is written again:* without the first a
  setting is counted while it still waits, without the second one that was refused is counted as taken.

### Pyro settings the phone has not seen (2026-12-29, #2157 `GAP-B3`)

Each phone keeps its own rockets. A pyro change made on one phone waits there for the board (`owed`), and by the rule
above it would be written at the next connect whatever the board holds by then: also over channels that a second phone
set in between, with no question and nothing to compare. So before an owed `PYRO` is written, the syncer decides whether
it may go out over what the board holds. It **sends** when one of these holds, tried in this order:

1. Pyro settings were already written on this connection (a question, if there was one, is answered).
2. A person said to send them, whatever the board holds (`pyroOver.any`): the board was put in the rocket (the question
   before the move named the channels), Send All, a board that came into its rocket from an older build's files, or a
   change that waited when a build from before this rule was last run.
3. The flight computer reports no pyro settings of its own that are stored (`src` is not `fc`, or `fnv` is false):
   there is nothing to replace, or nothing to go by.
4. Its report is the rocket's pyro settings, the same on the wire.
5. Its report is one of the settings the board can hold as far as this phone knows (`pyroOver.held`).

`held` is, oldest first: the rocket's pyro settings from before the change that made `PYRO` owed (kept whether or not
the rocket owned them: a board is read at every connect, so until the change they were the board's too); what the board
reported as stored each time a write of the rocket's went out, and each value written; what the board is known to hold
when the syncer itself owes it `PYRO` again (newer firmware, or a send that was not confirmed); and the settings a person
was shown and said to send over. Limits the flight computer does not report are no difference.

It **waits** while the report has a channel that fires on the way up, that report's limits have not come, and the 3 s
for them are not over (*The waits*): the limits are part of what the board holds. The state is `reading` meanwhile.

Otherwise it **asks**. Nothing of `PYRO` is written, the state is `asksPyro`, and the syncer publishes the question
(`pyroQuestion`: the rocket, the four channels the board reports, and the rocket's four). Every other owed group is sent
as usual. `answerPyro(keepBoards:)`:

- **Send the rocket's.** The settings that were shown join `held`, so the next run sends. Should the board report yet
  other settings by the time it is written (at the next connect, say, after a link that dropped), it is asked about
  again.
- **Keep the board's.** `keepPyro(ofBoard:)`, and the link forgets what it sent of `PYRO`. The board is no longer owed
  `PYRO`, so the next run reads its pyro settings into the rocket like any change made elsewhere (step 2), and the
  rocket's other boards are owed them. The change that waited is gone.

With no answer nothing of `PYRO` is sent, on this connection or the next, and the state stays. Changing the rocket's
pyro settings to the board's, on any screen, ends the question by point 4.

`pyroOver` goes when `PYRO` is delivered, when the board leaves its rocket, when a person keeps the board's, and when
the board is read while it is matched and owed no `PYRO` (`pyroAgreed`): it and the rocket agree then, and a move made
long ago no longer says to send.

Nothing is decided before the board is matched and can take settings, nor while the boards could not be saved. A `PYRO`
the rocket would refuse is not asked about: its state says why it is not sent.

### States

One state at a time: **the first row that applies, from the top.** `O` is what the board is owed in `A`.

| State | When | Text (both platforms) |
|---|---|---|
| `idle` | no flight computer attached, a base station | none |
| `otherBoard(name)` | connected directly, while another flight computer is the attached one | "Not synced while <that board> is. Tap this board's rocket on the dashboard to sync it." |
| `reading` | no readback, or no hardware ID yet | "Reading this board's settings..." |
| `needsRocket(reason)` | the board is in no rocket | "Not in a rocket. Choose the rocket this board flies in" |
| `failed(reason)` | `O` has a value the rocket would refuse (`PYRO` first, then in table order) | the reason, below |
| `failed(reason)` | a firmware update is holding, and `O` is not empty | `heldText`, unchanged |
| `failed(reason)` | the last change of the boards could not be saved | "Settings not sent: the last change could not be saved on this phone. Check its free storage." |
| `reading` | no telemetry yet | as above |
| `waiting(power, O)` | the flight computer is off or starting, and `O` is not empty or the board is not matched | "Power on the rocket to send: <groups>." or, nothing owed, "Power on the rocket to check its settings." |
| `waiting(flight, O)` | in flight, and `O` is not empty | "Not sent in flight: <groups>." |
| `waiting(download, O)` | a file is being downloaded or still being sent, and `O` is not empty | "Not sent during a file download: <groups>." |
| `reading` | not answered, and the wait for the answer is not used up | as above |
| `reading` | `PYRO` is owed, and the limits of the pyro settings the board holds are still to come (*Pyro settings the phone has not seen*) | as above |
| `asksPyro` | `PYRO` is owed, and the board holds pyro settings this phone has not seen | "Pyro settings not sent: this board has other pyro settings than its rocket. Choose which to keep." |
| `failed(reason)` | a write of a group in `O` failed on this connection | the reason, below |
| `confirming` | `O` is only `PYRO`, its write is acknowledged, and the firmware names its sources | "Waiting for the flight computer to confirm: Pyro." |
| `sending(O)` | `O` is not empty | "Sending the rocket's settings to this board: <groups>..." |
| `synced` | otherwise | "This board has the rocket's settings" |

The reasons, never just "failed":

- Pyro: "Pyro settings not sent: channel <n>'s trigger is outside what the rocket accepts. Change it in the rocket's
  settings." (It ended "so it kept its own. Everything else was sent.", which is not so while the rocket is off.)
- Every other group: "<Group> not sent: <reason>. Change it in the rocket's settings.", with the reason from *What a
  rocket would refuse*, e.g. "Servo not sent: Frequency must be 40 to 400 Hz. Change it in the rocket's settings."
- A failed write: "The board did not take: <groups>. They are sent again at the next connect, or with Send All
  Settings to Board."
- Android only, when a run ends in an error of the app's own (a file it can't write, say): "The settings sync failed:
  <message>". It stays until a run gets through. Without it such an error would end the coroutine every board shares.

With them, for the length of the connection: the groups **read** ("Rocket updated from this board: <groups>"; when the
rocket owned nothing in `A` before, one line instead, "Read this board's settings into <rocket>"), the groups **sent**
and confirmed ("Sent the rocket's settings to this board: <groups>.", without a group the rocket would refuse now: the
state says of it that it is not sent), and the settings the board does not report ("This board doesn't report them:
<names>", with "Send All Settings to Board"). That button also stands beside a failed write, and only once the board is
matched. Pre-flight's settings step goes by the state of the checklist's own board (*Board settings
confirmed*, below). While the state is `asksPyro` the board counts as not having its rocket's pyro settings wherever
that is shown: the dashboard's verdict (red), the pyro editor's line, and pre-flight's settings step. The old names `noProfile`, `adopted`, `awaitingSync` and `syncing` go.

A board is **matched** once it is in a rocket and has answered or used up the wait for the answer. Until then its live
settings screen shows no flight computer settings, only "Reading this board's settings..." (with the flight computer
off, the "Rocket is off" view, as before). The pyro sheet also waits for the limits of a channel that fires on the way
up, or for their wait to be over.

## Screens

Wording is the same on both platforms; where the apps already differ in button casing (iOS "Fly Here", Android
"Fly here") each keeps its own. No screen says "profile" any more, and none calls a board "rocket".

**Every settings screen writes through `edit`.** None sends a config group itself: the syncer does, when the board
can take it. Commands that are not settings (test fire, fin jog, calibration, radio, network, name, firmware) go to
the board directly, as before. While a change is still to be written (`changesUnsaved`), the rocket's page, Rocket
Settings and a connected board's settings say so at the top, in red: "The last change is not saved on this phone. Check its free storage." The note "Saved to <rocket>.
…" is not shown meanwhile. While the boards file can't be written nothing is sent, so a connected board counts as one
that can't take settings in every text below that says when they are sent, and iOS's section headers do not say "Sent".

- **Front page:** **Rockets** at the top, then **My Devices**, then the existing buttons. Unchanged, but for one line
  per board that became Unassigned in *Stores from an older build*, until the app is closed: "<board> is no longer in
  <rocket>: a rocket now has one set of settings, and this board's were different. Pick its rocket in My Devices."
- **Board icon and label.** A flight computer is drawn with a board icon (iOS SF Symbol `cpu`, sized like the other
  row icons; Android `Icons.Filled.Memory`, no content description, since the label is beside it), blue as before,
  wherever a row stands for the physical board: My Devices, the scan list, the setup sheet, a rocket's Boards list.
  It is a kind of its own in `DeviceTypeIcon`. The rocket glyph stays where the thing is a rocket (the Rockets button
  and rows, the dashboard's rocket card, saved flights). The board's label is "Beetle", "Mantis" or "Flight computer".
  Base stations are unchanged.
- **My Devices list.** A flight computer's row: the board icon; its name; then "<label> · Board ID <n> · <hardware
  ID>" (the Board ID part is left out when it is not set); then "Current Rocket: <name>" or "Current Rocket:
  Unassigned"; then the calibration line and "Same Board ID as <names>" as before. The network ID at the right reads
  "Network <n>" (it said "ID <n>") on every row. Base station and unknown-type rows are otherwise unchanged. A device is
  listed once it was set up, and a board also without that while it is in a rocket: here it can be taken out. A record
  that was started again (*Stores from an older build*) says nothing of its board's network, so until the board connects
  it is not counted among those "on a different network ID". Empty text: "No devices yet." Below the rows, **Add
  Device** (Android "Add device") opens the scan list the connected dashboard's Add has, and starts a scan. Picking one
  there connects to it and goes back to the front page, which shows how the connection is getting on; the setup sheet
  follows once a new one is connected. Footer: "Connect to a board or base station and set it up to add it here."
- **The network, and its page (user, 2026-12-27).** The app's network is a name and an ID from 1 to 255: the boards
  use the ID, and the name is the app's label for it. First launch takes the ID from the name, as before. My Devices'
  Network section shows "Name" and "ID", the row **Change Network**, and, while a listed device differs, "Move all
  devices to ID <n>" over "<n> device(s) … on a different network ID and can't hear the others. Connected ones move
  now; the rest at their next connect." Settings ▸ Network shows "Your Network" with the name
  and ID, the ID of each connected board ("Rocket", "Base Station"; one page for both since 2026-12-28), "Set Rocket
  to …" and "Set Base Station to …" while one differs, and **Change Network** always. Its footer: "Devices only hear each other on the same network ID. If another flyer at the field uses the
  same ID, pick another under Change Network." A device's page in My Devices says "Your Network" where it said "App
  network". Both rows open the **Network** page (iOS `NetworkView`, pushed; Android `NetworkPage`, in place of My
  Devices, and as a full-screen dialog over Settings, which keeps its place):
  - **Name** and **ID**, and "Change name or ID…": a name field, an ID field for numbers, "Pick another ID" (a random
    one that is neither the saved one nor the one shown), Save and Cancel. Save needs a name and an ID from 1 to 255
    ("The ID is a number from 1 to 255."). A rename keeps the ID: it no longer follows the name. Saving changes the
    app only, and while another ID is typed the footer says so: "Saving changes this app only: your devices keep
    the ID they have until you move them below."
  - **Devices**: every device My Devices lists, with where it stands against the app's ID (iOS `AppNetwork.state`,
    Android `AppNetwork.stateOf`): "On this network"; "On ID <n>" in orange, or "Not on a network yet" for one read
    at 0; "On ID <n> until its next Bluetooth connection" once its move is queued; "Set to move to ID <n> at its next
    Bluetooth connection" in orange for one on the app's ID with an older move still queued; "Not read yet". "Move
    all devices to ID <n>" is there while a device needs it (`needsMove`: the devices `isOffNetwork` marks). It tells
    the connected ones now (command 41) and queues the rest, as My Devices' button does. Footer: the count that
    differs, then "<n> device(s) move(s) at its/their next Bluetooth connection. A base station can't pass a new
    network ID on to a rocket, so connect each one once.", or "All your devices are on this network."
    A device that is not listed (it connected, and was never set up) is not counted or moved, here or by My Devices'
    button (iOS moved those too until 2026-12-27).

  Not changed: a base station does not pass a new ID on to its rockets (each board is told over its own Bluetooth
  link), and neither app sees another flyer on the same ID, only frames from other IDs. Another phone that was set
  up with the same name keeps the old ID until it is changed there too.
- **A flight computer's page in My Devices.**
  - **Board ID** (was "Rocket ID"), same control and footers.
  - **Current Rocket** (replaces "Rockets"): the current rocket's name or "Unassigned", with a way to change it: every
    rocket (a check on the current one), "Unassigned", and a new rocket. iOS: a menu on the row and a "New Rocket" name
    prompt. Android: "Change rocket…" opens the existing rocket dialog, which is itself the confirm: a list that
    scrolls, below it, always in view, the text for the selected choice, and the button "Fly here" or "Unassign". A
    row opens the current rocket's page ("Open <rocket>"). Caption, in a rocket: "The rocket this board flies in now.
    Its settings come from the rocket and are edited on the rocket's page." Unassigned: "Pick the rocket this board
    flies in. Until then it keeps the settings it has now." When it is owed something in `A`: "Waiting to send:
    <groups>.", then the reason of each group the rocket would refuse, which is not among those.
  - Picking another rocket asks "Fly <board> in <rocket>?" with the **move message** and "Fly Here" / "Cancel".
    Picking Unassigned asks "Take <board> out of <rocket>?" with "The board keeps the settings it has now, pyro
    channels included. No settings are read or sent until it is in a rocket again. <rocket> keeps its settings." and
    "Unassign" / "Cancel".
  - An Unassigned board that was in a rocket that still exists says: "Last in <rocket>. Put it back to use <rocket>'s
    settings, or in a new rocket to keep the ones on the board." When it is in none because its flight computer was
    erased or replaced, that is what the page says instead, and the board's settings too, also after Not Now (the text
    is with the "Which rocket" prompt, below).
  - **Info** gains "Type": the board's label. "Hardware ID" keeps its name.
  - **Forget This Device**, and the list's swipe, both ask first and unassign the board: "It leaves <rocket>, which
    keeps its settings. The board is set up as new at its next connect."
- **Move message** (one pure function per platform, twin literals; every prompt that puts a board in a rocket uses it).
  From *What a move does*. `<when>` is " now" when the board is connected and can take settings, " the next time it is
  connected and powered on" otherwise.
  - Sends nothing: "The board's settings, pyro channels included, are read into <rocket><when>."
  - Sends something: "<rocket>'s settings are sent to the board<when>: <groups>." Then, when `PYRO` is one of them, a
    line that says what each channel will be, in order: "Pyro: CH1 1.0s after apogee, CH2 150m AGL on descent, CH3 off, CH4
    off." or "Pyro: all channels off." (the words of the dashboard's pyro tiles; a delay after apogee has one decimal,
    and a second when the value has one: "0.25s". A connected board reports one, so its tile has no more than that once
    it has reported). Then, when something is read: "Pyro channels, and anything else not set on <rocket>, are read from
    the board." or, with `PYRO` sent, "Anything not set on <rocket> is read from the board."
  - What the rocket would refuse is not sent (*What a rocket would refuse*). It is left out of the groups, `PYRO` with
    the line about the channels; the reasons come after them, then "Until then the board keeps its own." or, with `PYRO`
    among them, "Until then the board keeps its own, pyro channels included." When nothing is left to send, the first
    sentence goes too, and the one about what is read ends in <when> ("now" is said there as well).
  - When something is read, the board is not connected, and another board is already in the rocket: "<rocket> already
    has a board. The first one to connect sets what is not set yet, and the others are sent it." ("…not set yet,
    pyro channels included, and…" when `PYRO` is among it.)
  - Last, when the board has a saved magnetometer calibration that is not known to be from this rocket: "The board's
    magnetometer was calibrated in <rocket>: calibrate it again in <rocket>." or, when its rocket is not known or is
    deleted, "Calibrate the board's magnetometer again in <rocket>."
  - The rocket the board is already in: "<board> flies in this rocket now.", never a move message.
- **Setup sheet.** "Rocket ID" is **Board ID**; "Another board on this network uses ID <n>"; "1–254, unique within
  your network." iOS heads a flight computer's sheet "New
  Beetle", "New Mantis" or "New Flight Computer" with the board icon (was "New Rocket" with an airplane). The rocket
  choice's caption is "The rocket this board flies in." followed by the move message for the choice (a new rocket only
  reads). Skip is unchanged (a new rocket named after the board).
  A board on another network than the app's is asked about: "Stay on ID <n>" or "Move to <name> · <n>" (2026-12-29,
  #2157 T10-S2).
- **"Which rocket is <board> in?"** for a known board in no rocket: the choice as in the setup sheet, "Fly Here" and
  "Not Now". It says why, when it knows: "Last in <rocket>. …" as above, or for a flight computer that lost its
  settings "This board's flight computer has no stored settings: it was erased or replaced. Put it back in <rocket>
  to send it <rocket>'s settings." Neither it nor the setup sheet offers Unassigned.
- **Only the setup sheet opens by itself** (user, 2026-12-30: "we should not make the user accept popups. we don't have
  a strong reason and people assume popups are advertising pushes"), once per connection: Skip or closing it holds until
  that board disconnects. "Which rocket is <board> in?" opens for a tap on the top of the board's dashboard, which reads
  "Unassigned" and "Choose the rocket this board flies in." while it is in none. What there is about owner codes is a
  line with buttons on the front page and at the top of the dashboard (`2157-owner-code.md`). Until 2026-12-30 each came
  up over whatever screen was open.
- **What the phone asks (user, 2026-12-30).** Nothing as the app opens. The first tap on Scan or Add asks about Bluetooth
  (Android: Nearby devices), and once that is allowed about location, because a base station that has no region yet does
  not transmit and gets its region from the phone. The maps and the drift pages ask about location as they are opened, if
  nobody has answered yet. After a no, the front page says that Bluetooth is not allowed, and the Signal card "Allow
  location to show direction and distance to the rocket.", each with the button that asks again or opens the phone's
  settings. Android's question about notifications is gone: the app's only one says that it is connected, and the
  connection is kept without it. Whoever allowed it before, or allows it in the phone's settings, still gets it.
- **"<Board> has other pyro settings"** (the question of *Pyro settings the phone has not seen*; a sheet on iOS, a
  dialog on Android; the words are `BoardText`'s on both). Under the title: "This phone did not send them or read them,
  so another phone may have set them. <Rocket> has a pyro change waiting for this board. Nothing is sent until you
  choose." Then CH1 to CH4, each with "On the board" and the rocket's name beside what that side has: "Off", or the
  trigger as the pyro tiles say it, and for a channel that fires on the way up its limits too ("1.25s after burnout,
  max tilt 25° (45° since launch), min height 49ft AGL, min climb 49ft/s, delay until tilt 12° or 15.5s"). A channel
  that is the same on both takes one quiet line ("CH3  Off on both"), so the ones that differ stand out and the buttons
  stay in sight. When no channel reads differently, the difference is in what those words leave out: then a
  channel that is off shows its trigger ("Off (1.0s after apogee)"), and heights and rates have one decimal. Buttons:
  "Send <Rocket>'s", "Keep the Board's" and "Not Now", over the note "Keeping the board's puts them in <Rocket>, and
  drops the change that was waiting." **It never opens by itself** either. The sync line says that the
  pyro settings were not sent, the verdict is red, and "Choose Pyro Settings" under the sync line opens it (iOS: the
  dashboard's rocket card and the board's rocket page; Android: the dashboard, the board's details and its settings).
- **Rockets:** list of rockets (name; the boards flying in it now, or "No boards"). Add, rename, duplicate, delete.
  Footer: "Each rocket keeps its settings, recovery numbers and checklists." Delete asks with: "Deletes its settings and
  its checklists. Its boards become unassigned; nothing on them changes. This can't be undone." With a board connected
  directly it is the picker ("Choose Rocket": the rockets with a check on the board's, New Rocket, Edit Rockets),
  unchanged except that its confirm uses the move message and its footer says "Its settings are in Settings once it is
  in a rocket."
- **Rocket page:** name and notes; **Rocket Settings**, one row that opens them (caption: "What a board in this rocket
  is sent." plus "Not set yet: <groups>." when there are any; when it owns nothing: "Not set yet. They are read from
  the next board that connects in this rocket."); **Airframe**, where the edition and its boards have fin control (*Airframe numbers*); Recovery; the pre-flight checklists, a row for each board in it; **Boards**: the boards flying in
  this rocket now, each with the board icon, its name and label, "Connected" when it is, and "Waiting to send:
  <groups>" (with the reasons, as on the board's page) when it is owed something in `A`, and with that, when it is
  connected and not the synced one, the text of `otherBoard`. The rows open nothing. Footer: "A board's rocket is
  picked on its page in My Devices, or from the dashboard while it is connected." Empty: "No boards fly in this rocket
  yet." No Add Board, Move Here or Remove, and no starting settings row: the rocket page does not assign boards.
- **Rocket Settings** (the existing settings screen, opened for a rocket). **It always edits the rocket, whatever is
  connected**, and never looks at a connected board's power or state. A board's live settings stay behind the
  dashboard's gear. It hides the sync section, Calibration, Radio, Network and Firmware, and turns off test fire and
  fin jog. At the top:
  - one of: no boards, "No board flies in this rocket yet. Changes are saved to the rocket and sent to the board you
    put in it."; none connected, "Changes are saved to the rocket and sent to its boards the next time each one is
    connected and powered on."; one connected that can take settings, "<board> is connected: changes are sent to it
    now."; one connected that can't, "<board> is connected but can't take changes yet. They are sent as soon as it
    can."; and for each that is connected while another flight computer is the synced one, "<board> is connected but not
    synced: changes are sent to it once you tap its rocket on the dashboard.";
  - "Not set yet: <groups>. They are read from the next board that connects in this rocket." (only groups the screen
    shows);
  - "Calibration, radio, network ID and firmware belong to a board. Connect the board to change them.";
  - per board owed something: "<board>: waiting to send <groups>.", then once for all of them the reason of each group
    the rocket would refuse.

  A section whose values the rocket would refuse says so in red under them: "<reason>. Not sent until it is changed."
  The field to change is always there and can be changed: the section stays open while Servo Control is off, and a
  field that only another control mode or flight stabilization law uses is shown.

  While the rocket does not own `PYRO`, the pyro section says "Not set yet: the next board keeps its own channels.
  Changing one channel sets all four as shown." with one button, "Use These Pyro Settings" (`edit` with `PYRO` as
  extra), because nothing else can say "all off" for a rocket.

  Which sections show follows the boards in the rocket: when there is at least one and all are Beetles, the Beetle
  set; otherwise what the edition shows for an unknown board. Opening the screen creates and changes nothing.

  **IMU Mounting**, in Manual mode, shows the board's axes above the Nose axis row (user, 2026-12-27), here and in a
  connected board's settings: the picture of the Beetle's axes from the six-face accelerometer screen where that
  screen shows it (`beetleAxesDiagram`: always in the store edition, for a Beetle in the dev edition), otherwise the
  axes in the same line of text. Pad auto-detect has no axis to pick, so it shows neither.
- **A connected board's settings** (the dashboard's gear) edit the board's rocket, as before, once the board is
  matched (*States*). "Active rocket" there reads "Current Rocket". After an edit, when other boards fly in the
  rocket: "Saved to <rocket>. Also sent to <boards> when they next connect.", and for one that is connected now, "Also
  sent to <board> once you tap its rocket on the dashboard." A number that is being typed when the link drops is not
  lost: it is saved as when its field is left. With an Unassigned board it shows the prompt "No settings are read from
  or sent to this board until it is in a rocket. It keeps the ones it has now, pyro channels included." and, below it,
  what belongs to the board: Calibration, Radio, Network, Firmware. While the rocket does not own `PYRO` and the flight
  computer has said that it has no pyro settings stored, the pyro section has the button "Use These Pyro Settings" too,
  under "Not set yet: the flight computer has none stored. Changing one channel sets all four as shown."
- **A base station's settings** show whether or not a rocket is active, and name none (user, 2026-12-28; before that
  they began with "Current Rocket" and a Summary of that rocket's settings). At the end: "Settings are saved per
  rocket. To change them, disconnect and open the rocket under Rockets." Android had the active rocket's Recovery and
  Notes above that; the one Settings page for both boards (2026-12-28) has them only with a rocket's own settings.
- **The dashboard's pyro sheet** (iOS) starts from the rocket's pyro settings and saves with `edit`, `PYRO` as extra
  (saving states all four channels). It and the fin test do not open for an Unassigned board, and wait like the
  settings screen until the board is matched.
- **Scan list** (front page and Add Device). When exactly one record has the advertised name: that record's type, with
  the board icon and its label for a flight computer, and, when it is one, a third line "Current Rocket: <name>" or
  "Current Rocket: Unassigned". Several records, all flight computers: "Flight computer", no third line. Otherwise
  the name's prefix, as before ("Flight computer" for a TR-R- name). Nothing but the advertised name ties a scan result
  to a board before it connects.
- **Connected dashboard, top.** The direct link's rocket card leads with the board's rocket, taken from the board's
  record (not from the app-wide active rocket): "Current Rocket" and the rocket's name, or "Unassigned" with "Choose
  the rocket this board flies in."; under it the board: "<board name> · <label>". Its summary and flight stabilization
  lines are about the board's own rocket, too. Before the board's identity arrives it says "Identifying board…". It
  still opens the picker. Android puts the same two lines at the top of the direct link's header ("Current Rocket:
  <name> ›", then the board, then "Network <n> · Board ID <n> · fw …"). The header of a collapsed section says
  "Current Rocket: <name>" too, as for a board heard through a base station. A section that was collapsed beside
  another, of whatever kind, opens once it is the only one: nothing on it would open it any more. The gear is that
  of the rocket on screen (2026-12-28, #2157; before, iOS's was the base station's, with a row "Board Settings" for the
  board's own); the base station's settings open from its name in its line.
- **A board heard through a base station** is called by the name it sends; until that has come, by its record's name
  in My Devices, and where there is no record, or two that fit, "Board ID <n>". Its section's header says, under the
  name, "Current Rocket: <name>" or "Current Rocket: Unassigned": the rocket of the board that the one lookup finds
  (*The board the base station names*), as for the pyro tiles, the relayed fin test's limits, and the header's
  calibration and firmware lines. With no such board there is no line, and none while the Board ID looks shared and two
  or more boards of this phone have it: what is relayed then alternates between them, and the line would flip between
  two rockets. The tiles say "Trigger unknown" then. The base station's strip says the same under
  the board its radio follows, because the followed one has no header when it is the only one on the screen. It is
  text only: the rocket is picked on the board's page, or on the card once the board is connected directly.
- **Sync line:** the texts in *States*. Flight stabilization, when the two differ: "Flight stabilization is OFF on
  this board, ON in the rocket's settings", and the reverse. Calibration: the two lines under
  *Calibrations*, with nothing to tap.
- **Other wording that named the Board ID:** "Two boards may be using board ID <n>, so pyro testing is blocked.
  Disconnect, then give one a different ID in My Devices." and the pyro test screen's twin of it; "Each board (Board
  IDs 1-3) gets its own time slot…"; Android's sensor calibration: "the board's hardware ID hasn't arrived yet". The
  stored and wire names (`rocketID`, `rid`) are unchanged, and so is "Rocket <n>" for a saved landing without a name
  and in the title of a downloaded file.

## Known limits

- **Two boards that must hold different settings in one airframe need a rocket each** (a backup computer with later
  charges, two boards mounted differently). In one rocket they share every group that applies to both. The user on two
  boards in one airframe, 2026-12-30 (#2157 `GAP-B4`): each needs a rocket of its own in the app, "we don't want to
  confuse people as to which board controls which". So there is no warning about shared pyro settings, and a rocket has
  no channels per board.
- Of two flight computers connected directly, one is synced at a time. The other one says so, and how to change it.
- A board moved to another rocket keeps its magnetometer offset until it is calibrated again. The app asks for that when the board is moved; it does not keep an offset per board and rocket.
- A value one board cannot hold (an IMU rate above its limit, say) comes back changed from that board and becomes
  the rocket's.
- What only the out computer reports (PID gains, servo pulse range, roll control, IMU rate, GNSS log) cannot be
  checked against the flight computer. An erased out computer reports its defaults for them, and they are read. When
  only one of a board's two computers was erased, the other's copy can hide it. So can it hide a write that was lost
  in the out computer's memory, when the app was closed and the board put in another rocket before it was read again.
- What the last connection left open is forgotten when the app closes. If settings still wait in the out computer then,
  and the board is put in another rocket before they are through, the board takes the old rocket's all the same: the new
  rocket's are counted a little early, and what it has not set is read from them.
- *Taken* is worked out from time: a flight computer that takes longer than 1.25 s for a command, for many in a row,
  can lose the last of them to a pulled battery after the app counted them. The pyro channels are not affected: they
  wait for the flight computer's report. (Firmware that reported how many commands it has taken would settle this.)
- *Firmware updates* go by what the app noted when it sent the settings. A phone that was not used with the older
  firmware, or only with an older build of the app, has no such note: it reads the new settings' defaults, and they
  become the rocket's. When another phone set them after the update, this one sends its own over them once.
- The GNSS log and the activation speed are among what only the out computer reports. Sent while the out computer is
  already updated and the flight computer not yet, they count as held and never reach the flight computer; the app sends
  nothing while it is updating a board, so this takes a connect between two updates made one at a time. Send All helps.
- **Only pyro settings are asked about.** A change of any other group that waited on one phone is still sent over what
  another phone set since, with no question. One phone at a time is still the safe way to change a board's settings.
- The pyro question goes by what this phone knows the board to have held. Another phone that set the board back to
  settings this phone left on it earlier is not noticed, and a change that waited is sent over them. Firmware that names
  no source for its pyro settings, and a flight computer with none stored, give nothing to go by: the change is sent. So
  is a change that waited when a build from before 2026-12-29 was last run, once. A board that is put in a rocket, and
  Send All, send whatever the board holds: they say so before.
- A flight computer erased while it is connected is noticed at the next connect. One that restarts by itself while
  connected is counted as taking settings for up to 5 s more, until its telemetry says otherwise.
- A board with no pyro settings stored, whose other settings another phone set back to the factory's, looks like one
  that was erased: it is asked about, once.
- Each phone keeps its own list of which board is in which rocket. A flight computer that was erased and then set up
  again from another phone is not noticed: it is read, as any board changed elsewhere is.
- Firmware that names no source for its pyro settings cannot be checked: they count as sent once the flight computer has
  had time to take them. A flight computer too old to report them behind a newer out computer, and a board that never
  reports them at all, keep "Waiting for the flight computer to confirm: Pyro." until they are updated.
- Two boards assigned to a rocket that owns nothing, before either connects: the first to connect is read, and the
  second is sent what that made the rocket's. The prompt for the second says so.
- A board heard through a base station is looked up by the hardware ID the base station relays. Where none is relayed
  (older firmware on the board or the base station, or no beacon heard yet) its network and Board ID stand in, for its
  current rocket as for its pyro tiles: one that another phone set up with the same two as a board of this phone's then
  shows that board's rocket. What is left of this is under *Whose telemetry*, "Not covered".
- Three of the checklist's, as they were before this change. A ticked "Board settings confirmed" stays "Verified" in a
  flown list when a setting was changed after the tick with nothing connected, neither the list nor the dashboard was
  opened again, and the first thing the app then hears is the flight. A board that is put in another rocket while it
  still says LANDED marks the list it takes over there, or has there from before, as flown when that one was begun;
  Reset ends it. With nothing connected, a pyro step that was
  recorded as "No pyro channels enabled" says so until the next connect, though a channel was switched on since.
- From older builds: an edit that an older build kept waiting is lost with its record's place in the rocket, when the
  board becomes Unassigned and when that build was run in between (the record itself is kept in `Before 2026-12-22`).
  Servo trims 2 to 4 and fin travel that the older build stored without the flight computer running are factory
  defaults, and may be sent as the rocket's if that record's servo settings were changed.

## Other readers

- Recovery (Drift Cast seed and write-back): the active rocket. With an Unassigned
  board connected there is none; the saved one is back when it disconnects. The recovery section of a settings screen,
  and a Reverse Drift Cast opened from its Flight stabilization section, are about the rocket whose settings are open.
  The voice callouts, the Flight card and the live landing prediction go by the rocket of the board they are about
  (2026-12-29); with none, or when it is not known which board it is, a parachute is only "Chute" and gets no grade,
  and the prediction is a rough one: from the measured descent rate, once it is falling, with no radius.
- Pre-flight: a list per board in a rocket, kept under both ids; the Preflight Checklist page lists them by rocket; a
  checklist reads the link that hears its board, never the active rocket's (*Whose telemetry*, below).
- A board heard through a base station: its pyro tiles use its rocket's settings only when the rocket owns `PYRO` and
  the board is not owed it. Otherwise they say "Trigger unknown", and the line under them what helps: when the board is
  owed it and the rocket would refuse it, the reason (*States*), else "Trigger settings unknown. Connect to this rocket
  over Bluetooth once to load them, or set them in its settings." (A board with no pyro settings stored gives its rocket
  none, however often it is connected.) The fin test over a base station, which only iOS has, takes its limits by the
  same rule from `SERVO`: else the reason, or "Connect to this rocket over Bluetooth once to load its fin limits".
- Saved flights: `rocket_profile` (JSON key unchanged) holds the name of the board's current rocket, else its last.

## Tests (both platforms)

Store: a new rocket has a settings file and owns nothing; `edit` (owns and owes exactly the changed groups, to every
board in the rocket, the connected one included; an edit that changes nothing writes nothing; new waypoint ids are
no change; `own:` alone owns and owes); `take` owes only the other boards, and a newly owned group is owed to them
even when the values match; the board write comes before the settings write (a store reloaded after only the first
one is whole, `owed` cut to owned groups); `moveBoard` (owes every owned group, whether or not the board was here
before; the same rocket: nothing); `unassignBoard` and `deleteRocket` hold across a reload; `duplicateRocket`;
calibrations follow the board through moves, and the newest wins; `suspendActive` / `restoreActive`, and the saved
choice across a reload; `sendAll` leaves out an unowned `PYRO` with every channel off; `applies`; `vouches` case by
case; both group comparisons cover every field; what a move does; `pyroOver` (what a pyro change notes for each board,
the latest eight, keeping the board's, Send All, a record from an older build, its round trip under the same field
names on both, and settings that cannot be read).

Older stores: one read record (its non-default groups owned, nothing owed); its queue kept; a queued factory default
is owned; two boards with the same settings (roll profiles with different waypoint ids included) both stay; different
settings: the one with a pyro channel on, else the one last seen, sets the rocket, and the other is Unassigned with
its last rocket; renaming the rocket does not change the order; a Beetle and a Mantis; a partly queued never-read
record; never-read factory defaults never supply a value; starting settings (only what differs from the defaults is
owned); a refused pyro config stays owed, and so does every other refused owned group; newest calibration, and one
tagged with another board goes to that board; a store from before rockets; a record whose rocket is not there stays in
place; the old active profile becomes its rocket; the legacy files are moved and a second load changes nothing on
disk; a rocket added by an older build later is converted, and a board it put in a converted rocket is Unassigned,
whether or not this build had it in another one before; an old map without a record changes nothing; a forgotten board
leaves, at the conversion and at a later start, the rocket keeps its settings, and its pyro channels do not put out the
board in use; a list of devices that cannot be read takes no board out, at that start or the next.

Limits: every case of `settings_limits.json`; numbers that are not finite.

Syncer (each with the flight computer's answer, telemetry, acknowledgements and time played in order):

1. An Unassigned board: nothing read or sent, no active rocket; put in a rocket, it goes on; disconnected, the saved
   active rocket is back.
2. A rocket that owns nothing reads the board and owns what is vouched for; with the flight computer off it owns
   nothing yet, and owns it once it answers.
3. Owned groups are sent to a new board and the rest is read; nothing goes out before telemetry, with the flight
   computer off or starting, in flight, during a firmware hold or a file download, and it goes out when that ends.
4. Acknowledged is not delivered: it is once 1.25 s of the board's telemetry have passed for each write before it and
   itself. A link that drops, or a board that falls silent, before that: still owed, sent again at the next connect.
5. `PYRO`: a report already in hand does not confirm it, one after the write was taken does; it is written also when the
   board already reports the rocket's channels; the app asks for the report, at once and every 5 s; a flight computer
   that goes on reporting another config for 30 s is sent it again; a channel that
   fires on the way up waits for its limits, or for the 3 s without them; a later report that differs owes it again; a
   refused config stays owed, the rest is sent, and correcting it sends it. The same for a refused servo, PID, roll
   control, roll profile and flight stabilization setting.
6. The first answer says nothing is stored: with `PYRO` owned, Unassigned (`erased`), nothing read; with `PYRO` owed
   and other groups back at defaults, the same; with nothing owned, no change and `PYRO` is not owned.
7. An out computer's copy never replaces an owned group, whatever it says (pyro, servo, camera, antenna, on/offs).
8. A live edit is sent once, is not undone by an older or late report, and is owed until confirmed; an edit made as
   the link drops is sent at the next connect.
9. An edit on the rocket's page reaches the connected board at once.
10. What one board's read changes or adds is owed to the rocket's other board; equal on the wire is no change and
    keeps the rocket's own digits.
11. A Beetle is neither read nor sent what does not apply, by a connect, an edit or Send All; a Mantis put in its rocket
    afterwards is read for those.
12. A move while connected: the new rocket's owned groups are sent, the rest is read, with what was sent on this
    connection standing for the readback; not confirmed yet, it stays owed. The same with an Unassigned step or a
    deleted rocket in between, and (Android) after another device's tools were open.
13. Unassigning, and deleting the rocket of, the connected board, attached before its hardware ID had arrived.
14. Firmware that names no source; an old flight computer behind a new out computer (3 s, sent, `PYRO` waits); the
    `config` frame missing: `PID` and `SERVO` not vouched for.
15. Send All, also with the power off; a failed write, with and without a value sent before it, and a move after it; the
    servo test and the tests of a pyro channel among the settings; settings cut off by a simulated and by a real
    flight; a file given up on that the board still sends; boards that can't be saved; calibrations asked for once per
    connection, and what is answered.
    What the last connection left open: a write acknowledged but not taken, a move, and a new connection. A rocket
    update that starts with the power off and a board that is owed something.
16. (Android) a base station active first: the flight computer that connects beside it is read and sent.
    Newer firmware: what the older one did not have is sent again once, not read, then read like any other; also a
    staging channel's limits, and the tilt limits of a flight computer that was updated behind the same connection; no
    sign of an erased one. A part that is not reported is not read as 0 (the activation speed).
17. States and their texts, one by one; pre-flight's settings step only in `synced`.
18. Pyro settings the phone has not seen (shared cases only): a change that waited and a board another phone set since
    (asked, nothing sent before the answer, also after 5 s; sent after "send", read into the rocket after "keep", and
    then owed to the rocket's other board, which is sent them without a question); two changes while away, and a send
    that was never confirmed followed by another change (no question); the answer holds across a dropped link and a
    restart; other settings again by the next connect (asked again); a staging channel on the board (waits for its
    limits, or 3 s without them, and the rocket takes them with the channel); Send All; firmware that names no source.

Screens: board label and family of a registry record (base stations excluded); the My Devices row text; every form of
the move message; the scan row's label and current-rocket line; the dashboard card for an assigned, an unassigned and an
unidentified board; Rocket Settings' notes; the relay tiles for a board that is owed `PYRO`, and the line under them;
the current-rocket line of a board heard through a base station (in a rocket, in none, one this phone never had, two
with one Board ID), and its name before it has sent one; prompts asked again after a reconnect; a board that is
connected and not the synced one; a group the rocket would refuse in every text that lists groups; a flight computer
that was erased, on its page and in its settings; a base station's settings; a change that is not saved, and what is
said of sending and saving meanwhile; a number that is being typed when the link drops (iOS).

Tests that set `lastUsedUnitID`, `pendingGroups`, `boardReadAt` or starting settings are rewritten to the calls above.
What they assert about frames and texts stays unless this page says otherwise: a test that changes meaning says so
in its comment.

**Shared cases.** `tests_cpp/fixtures/app_behavior/rocket_settings_sync.json` holds 104 named situations as steps
(connect, a report or a telemetry frame arrives, an edit, another command, a write acknowledged or failed, time passes,
a move, a restart, an older build's files, an answer to the pyro question) with what each step must send, ask for, own, owe and show; its `_comment`
describes the format. Both apps play it against their real store, syncer and Bluetooth device, so the twins cannot drift
apart. The expected results were worked out by the simulation the rules were tested in, not by either app; those of the
five about older firmware and the last eleven, about the pyro question, by hand from their rules (*Firmware updates*,
*Pyro settings the phone has not seen*). The same harness runs any other file in
that format (environment variable `ROCKET_SETTINGS_CASES`), which is how the long random runs are done.

`tests_cpp/fixtures/app_behavior/board_and_rocket_texts.json` holds 103 cases of the words both apps put together from
a board, a rocket and its settings (`BoardText`: the label, the row, the move message, the scan row, the dashboard
card, the notes on Rocket Settings, the pyro question). Both apps must build each one letter by letter.

### Bench checks (none run yet)

The rules were tested in a simulation and against both apps, never against a board. With a Mantis, a Beetle and a phone
that still has rockets from an older build, and **no charges on the pyro channels** (LEDs or nothing):

1. **The update.** Note each rocket's pyro channels and which board flies in it, then update the app. The rockets keep
   their names, settings, recovery numbers and checklists, and each board's row in My Devices names its rocket. A board
   that held other settings than its rocket is Unassigned, and the front page says so.
2. **A board that has everything.** Connect it, powered on: "This board has the rocket's settings", and the serial log
   shows no setting arriving.
3. **A rocket set up without a board.** On a rocket's page set channel 1 to 1 s after apogee. Put a board in it from My
   Devices: the question names the settings and the four channels. Connect with the rocket's power off: "Power on the
   rocket to send: …". Power on: one setting a second, then "Waiting for the flight computer to confirm: Pyro.", then
   in step. Restart the board: the flight computer still has them.
4. **A pulled battery.** The same, but pull the battery two seconds after the first setting. Nothing said the board had
   them; at the next connect the rest is sent.
5. **A new rocket for the board.** Nothing is sent, and the rocket's page then shows what the board holds.
6. **Two boards in one rocket.** Change a setting with one connected, then connect the other: it is sent.
7. **A flight computer that was erased and flashed.** The app asks which rocket the board is in and sends nothing before
   the answer; put back in its rocket, it is sent everything.
8. **During a download**, also one that was cancelled, and **in a simulated flight**: a change waits, says why, and goes
   out when it is over.
9. **Beside a base station.** With the base station connected first, connect the flight computer too: it is read and
   sent as usual. Disconnect the flight computer: the base station's strip still says its current rocket.
10. **Two phones** (2026-12-29, #2157 `GAP-B3`). Both phones have the board in a rocket and in step. On phone A, with
    nothing connected, change channel 1 to 2 s after apogee. On phone B connect, set channel 1 to 3 s and channel 2 to
    150 m on descent, wait for "This board has the rocket's settings", and disconnect. Connect phone A: nothing opens
    over the page. The sync line says "Pyro settings not sent: …", the verdict is red, and the serial log shows no pyro
    setting arriving. "Choose Pyro Settings": "<Board> has other pyro settings" shows 3 s against 2 s and 150 m against
    Off. Not Now: it closes, and the button is still there. Keep the Board's: the rocket's page on phone A shows 3 s and
    150 m, and nothing is sent. Repeat with Send <Rocket>'s: the board takes 2 s and Off, then "This board has the
    rocket's settings". Last, with one phone only: change a channel with nothing connected, connect, and it is sent
    without a question.

## Pre-flight checklists: the Step Menu (user, 2026-11-27; one screen, runs and headings 2026-12-23; a list per board 2026-12-25)

The front page's **Preflight Checklist** page has two parts:

- **Step Menu** (was "Master Checklist"). Under its header, in small type: "Steps available for use on any
  checklist. Add and reorganize steps here for inclusion on the checklists below. Steps marked “auto” are
  verified by the app. A heading groups the steps under it." The user adds (custom step, heading, or one of the
  auto checks, each auto kind once), edits (tap), removes (with a confirm: "It leaves every checklist
  too.") and reorders steps by **holding and dragging** a step (no arrows).
- **Rockets**, with "Each board in a rocket has its own checklist: tick it through, or tap Edit to assign and order its
  steps." in small type under the header: a row for each checklist with its rocket, its board and how many steps it
  has. The rocket's own page has the same rows.

A **checklist** is an ordered list of steps **assigned from the Step Menu**. A step's text is the same on every
checklist using it: an edit, made in the Step Menu or from a checklist, shows on all of them.

### A list per board (user, 2026-12-25)

Two boards in one physical rocket each have a checklist: own steps, own order, own ticks, built and edited separately.
(Before, the rocket had one list, and of two boards in it only one was read.)

- **A list belongs to a board in a particular rocket** (iOS `ChecklistID`, Android `ChecklistId`: rocket id and
  hardware ID). A board moved to another rocket has its list there; the one it left waits in the first rocket and is
  back when the board is. Deleting the rocket deletes them all.
- **A rocket with no board in it has a list of its own**, so that one can be prepared before its board is in it. It goes
  to every board in the rocket that has no steps yet, and is then gone (`giveListsToBoards`, at app start and whenever
  a board's record changes). That is also how the lists from before 2026-12-25 reached the boards. A board alone in the
  rocket takes the ticks along, but for "Pyro continuity good": no link reads a rocket's own list, so that tick is an
  older app's, which gave it on USB power too. With two or more, nobody knows which one the app had seen good, so each gets the hand
  ticks and none of the app's; a list that has flown goes whole. Known limit: when the phone's storage is full at that
  moment, the rocket's file is kept, and its old list can come back at the next start as a "(no board)" row beside the
  boards' own.
- **A second board put in a rocket later starts with no steps.** It says so on the dashboard and on the rocket's page,
  and *Copy Another Checklist* fills it from the first one's, or the starter list does.
- **On screen a list is named** by its rocket, with its board under it. In a sentence or a menu the board is added only
  where the rocket has another list: "Atlas · Main FC", and "Atlas (no board)" for a rocket's own list beside a board's
  (`BoardText.checklistName`; the shared cases are in `tests_cpp/fixtures/app_behavior/board_and_rocket_texts.json`).

**The dashboard shows a line for every board it hears**, connected directly or heard by the base station on screen,
followed or not. With one line it stands in that board's section, under the state banner ("Preflight 3/12"). With more
than one they stand together in a card at the top, above the sections, which then leave theirs out: each section is
several screens tall, and the second board's line would be far below the first. In the card a line is the rocket and the
board, and "3/12", "Complete" or "No steps yet". A board given another Board ID stays on the base station's list under
the old one too: it then has two sections, and its line is in the first.

The app records what it sees for every line shown, so both lists tick while the dashboard is open, and go on while a
checklist opened from it is up. On iOS that is a sheet, with the lines under it; on Android it stands in the dashboard's
place, and `DashboardChecklistScreen` records the other boards heard.

### One screen per checklist (user, 2026-12-23)

A checklist is one screen (iOS `PreflightChecklistView`, Android `PreflightChecklistScreen`), opened
from the rocket's page, the Preflight Checklist page's Rockets list and the dashboard's line, **with or
without a board connected**: the prep-table steps are ticked before the rocket is powered. (Before: an editor on
the rocket's page, and a run screen that only a connected board's dashboard could open.)

Opened from the dashboard it is still **the board's, not the link's**: the line hands up its
list (iOS `DashboardSheet.preflight` carries it; Android `DashboardChecklist`, held above the active
device). It stays that list when a base station follows another board, and stays open when the
link it was opened on drops, until the person goes back; its rows then read from what the run holds, and hand
ticks still work. The dashboard's tools (servo test, pyro test, the calibrations) talk to one board and close
with its link.

- **Running** (how it opens): the rocket's name and the board's, progress ("3 of 12 steps done"), when the run started or flew,
  then the steps under their headings. A manual step is ticked by tapping it and shows the time it was ticked.
  An auto step can't be tapped. **Reset** and **Edit** are in the top bar.
- **A list with no steps** offers the **starter list** (user, 2026-12-30, #2157 `T01-S7`; `PreflightStarter`), beside Add
  Steps and Copy Another Checklist. Nothing adds it unasked. "At the table": Charges wired, battery unplugged; Parachutes
  packed; Battery charged and plugged in. "On the pad": Board powered on & connected, Board settings confirmed, LoRa
  region set, Pyro continuity good, Flight log ready, Ready to fly (all auto); then Motor igniter in, last. No GNSS step:
  "Ready to fly" waits for the fix. The steps join the Step Menu, but for those it has already, which are used as they
  are: an auto check whatever it is called, a hand step or a heading by its words. After that they are steps like any
  other.
- **Edit**: the same list in run order (drag to reorder, remove to take a step off this checklist only, tap a step
  to change its text); **New Step** (custom step, heading, or an auto check the Step Menu doesn't have yet: made
  here, it joins the Step Menu and the end of this list); **Add from Step Menu** (the steps not on this
  list, each with an add button); and **Copy Another Checklist** (any other list with steps, the rocket's other
  board's too: this one gets its steps in its order; it asks first when this one already has steps). Done returns to running. On Android, Back
  leaves Edit before it leaves the screen.

The auto steps read **the one connected link that hears this list's board**, whichever screen the checklist was
opened from; with none, the screen shows what the run holds. See "Whose telemetry" below.

**Duplicating a rocket** copies one checklist, steps and order and no ticks, as the copy's own: it has no board yet. It
is the first with steps of the rocket's own, its boards' (by hardware ID) and those of boards that have left it.

### A checklist's run (user, 2026-12-23)

A checklist's ticks are its **run**. **Only Reset clears a run, and only the user resets** (the confirm: "Starts a
new flight: every tick comes off, the ones you made and the ones the app verified. Nothing else resets this
list."). No timer, liftoff, landing, lost link or app restart takes a tick off.

- **Manual steps** hold their tick and its time (`checked`).
- **Auto steps are held too** (user: "Hold, flag real problems"). The first time the app sees one good, the run
  records it with the time (`verified`), and from then it stays ticked. Not being able to look takes nothing
  off: no link, no telemetry yet, settings not read back, a base-station link that can't check it. The row then
  reads "Held, verified 10:42 AM · Not connected", and its tick is an outline, where one that is good now is filled.
  On a list that has flown every tick is filled: nothing there is waited for.
- **The rocket reporting a held step bad while it is on the pad** takes its tick off and says so: the entry
  moves from `verified` to `lapsed`, keeping the time it had been good, and the row reads in red "<what is
  wrong>. Was good 10:42 AM." When the rocket reports it good again it is ticked again, with the new time.
- **From liftoff the list stands as it was.** The first look that shows a flight (`showsFlight`: connected,
  live telemetry, not a simulation, and state INFLIGHT or LANDED or the launch flag) stamps `launchedAt`, and
  until Reset no live reading changes a row: the camera stopping at landing, or continuity gone once the
  charges have fired, takes nothing off. The header reads "Flown 10:57 AM. The list stands as it was at liftoff.
  Reset to start the next flight." A step never seen good reads "Not seen good before liftoff"; a lapsed one,
  "Not good at liftoff".
- A run reset while the rocket still reports its last flight is not frozen again (only a run that saw the
  rocket on the pad has a liftoff to record). Its auto steps read "The rocket still reports its last flight"
  until the rocket is back in a pad state. This holds because a tick is only written with the rocket known not
  to be flying (see "When a tick is written" below).

A time from another day carries its date ("Dec 19, 10:42 AM"), so last week's ticks never pass for today's.

#### What counts as the rocket's word (2026-12-23)

A step read from the telemetry frame is judged only by **a live frame from this rocket, and only by a value
that was in it**. None of these is one, and each reads as "can't judge" (`waiting`), which changes nothing:

- a frame a base station replays from memory (`data_status` STALE), or its placeholder before any rocket is
  heard (SYNCING). A frame with no status is live (older firmware);
- the out computer's frame while the flight computer is switched off (state `OFF`, every flag clear): the row
  reads "Rocket power is off". "Board powered on & connected" is not met by an out computer alone;
- on a frame cut short to fit the link (`"tr":1`), a value whose key did not fit: it reads as a clear flag or a
  zero. **The frame as a whole still counts**, key by key: the flags when `"fs"` came (`flags_received`), the
  state when `"st"` came, and a set flag or a non-zero value always (a cut frame can lose a value, not invent
  one). "No fix" is read when `"nsat"` came and is under 4 (a base station sends no position at all while the
  count is 0, so the count alone must be able to say it), or when it came with both `"lat"` and `"lon"`; with 4
  or more satellites and a position key missing, the step waits. Firmware from before `"tr":2` (2026-12-17)
  marks every trim 1, and a base station running it relays a rocket with a fix that way on every frame with
  all of these keys in it, so judging the whole frame as empty would stop every auto step there;
- over a base station, the zeros it sends for logging, satellites, "simulated" and the health word until the
  first full LoRa frame from the rocket is heard (`relayHalfHeard`: health word 0). A set flag in that window
  still counts; a clear one or a zero does not. This can last a minute or more on the pad where airtime is
  limited;
- a frame in a flight state (INFLIGHT, LANDED or the launch flag) that cannot say whether the flight is
  simulated, because the flags did not fit or the base station has not heard them yet: it is neither a pad to
  judge nor a liftoff, so every step read from the frame waits for the next one;
- a direct link that has gone quiet for 3 s (a file download holds telemetry back);
- what a base station holds of a board more than 3 s after that board's last LoRa frame (each board it hears is read
  from its own frames, whichever one it follows). The 3 s rule is the pyro gates' rule, not the dashboard's: where
  pad frames are spaced out to keep within an airtime limit (India, China, Israel: 32 to 81 s apart), the
  dashboard shows the rocket as live between frames and the checklist judges only for the few seconds after
  each one.

None of them is a liftoff either (`showsFlight`).

**Two steps are not read from the frame.** "Board settings confirmed" reads the settings sync (see below), and on a
direct link "LoRa region set" reads the settings the board sent back. Both answer before the first frame and
whatever state the rocket is in, so their rows can show good, or a failed send, with no frame at all.

**When a tick is written** (`mayRecord`). A tick is put into the run only while a live frame is in hand that
is the rocket's word about a pad (none of the cases above), or that says its power is off. The steps read from
the frame wait without one anyway; the two settings steps show their live answer and are written with the next
such frame, normally within a second of connecting. Without this, a run reset beside a landed rocket picked up
a settings tick in the moment between connecting and the first frame, and the LANDED frame that followed froze
the new run. So every tick a run holds was put there with the rocket known not to be flying, which is what
makes it a sighting of the pad.

A tick is **taken off at once**, frame or no frame. Only a tick the run already holds can come off, so it adds
no sighting of the pad, and a failed settings send that waited for a frame was lost if the link dropped first:
the row went back to "Verified".

**Putting one back needs the frame**, like any tick. A step that was off at liftoff reads good again on the
reconnect beside the landed rocket (the settings exchange answers before the first frame); put back then, the
LANDED frame that followed froze the list with it "Verified".

Both rules lean the cautious way, and each has a cost:

- a send that fails after a flight the app never saw, before the landed rocket's first frame, is written as
  not good, and the list is then frozen with it. So is a change of the rocket's settings made after such a flight;
- a send put right while no frame is in hand (telemetry held back by a file download) shows good at once but
  is written with the next pad frame; if the link drops first the row reads "Not good when last seen. Was good
  10:42 AM" until the rocket is read again.

Android only: a session marks telemetry as received a moment before it publishes its first frame, and a screen
collects the two apart. `preflightFrame` therefore never counts the frame a session starts with as heard.

**Pyro continuity** is read the way the pyro cards read it, on either link: the measured bits in the health
word, which do ride LoRa. A channel that was not read yet is "Ch 2 not read" (`waiting`), not open; only a
measured open takes a tick off, and it is read from set bits alone, so a cut frame cannot invent one.

**It is ticked only on the flight battery** (user, 2026-12-25). With USB power alone the hardware shows continuity on
every channel, wired or not. Below 7.0 V, or with no battery reading, a good reading is "Needs the flight battery (7.0 V
or more)" (`waiting`). It goes by the voltage and not by the health word's battery state, which reads the same with no
battery at all. A tick made on the battery stays when the board goes back on USB, and an open channel takes it off on
either supply.

**There is no "Pyro channels armed" step** (user, 2026-12-25). Current boards raise the arm only during a fire pulse, so
it could never be met. It leaves the Step Menu and every list when the app starts (`pyroArmed` in
`PreflightItemKind.retired`, Android `RETIRED`).

**"Ready to fly"** (2026-12-30) is the verdict of the board's pinned row (`PadVerdict`), by the same rule and from the same
facts (`padKnown`): ticked on "Ready to fly" alone, otherwise the row's headline is its reason, orange, and red for "Do not
fly". "In flight" and "Flight computer off" only wait.

**No camera step for a board without a camera port** (#2157 `T12-S5`). No menu offers "Camera recording" for a Beetle's
list, or in the store edition (`PreflightItemKind.isOffered`); the Step Menu goes by all the boards there are. One that is
on a list already stays, reads "No camera on this board" and counts as done.

**A main set above the expected apogee** (#2157 `T09-S7`; `AboveApogee`). The flight computer fires a channel that is set
to an altitude on the way down as soon as it has seen apogee, so one set higher than the rocket flies comes out at the top.
An orange line says so under the height on the channel's page and at the top of the checklist, with the expected apogee and
where to change it. It goes by the rocket's own numbers, so it needs no link, and only for channels that are enabled and
set by this phone. It is advice: it holds up no Save and is no part of the verdict.

**A step the link can't check** (`cannotCheck`: "Board settings confirmed" over a
base station, whose LoRa link does not carry them) reads "Can't be checked over a base station". It counts as done
when the run holds nothing for it, never takes a tick off, and never hides a lapse.

**A step that does not apply or can't be checked** (no pyro channels enabled, no camera on this board, a base station
that cannot check it) is recorded in the run with its reason (`notApplicable`), so it still counts with the link gone
and in a list that has flown. The record is dropped as soon as it is out of date: the rocket reports the step as not
met, or a link that can check the step waits on it (a pyro channel enabled since and not read yet; a direct link
where there was a base station). The row then reads what it is waiting for and no longer counts. Two waits are the
exception, since they say nothing about whether the step applies: the LoRa region's, which comes before the board's
settings are read, and the pyro steps' while the rocket's pyro settings are not known ("Pyro settings not known yet":
nobody set them, and no board that has any was read. "No pyro channels enabled" is for a rocket whose settings say
so). Reset clears the record too, and is offered when it is all the run holds. Not applying beats a lapse: a channel
turned off is no longer a problem.

**The pyro steps of a rocket that nobody gave pyro settings.** When the flight computer on the direct link has said that
it has none stored either, nothing will come by itself, and the steps wait with "Pyro channels not set. Set them in the
rocket's settings." There, "Use These Pyro Settings" says that all four are off on purpose; from then on the steps do
not apply. They do not count before that: four channels that are off because nobody chose anything do not show that the
rocket has no charges.

**A step that came off** reads what is wrong while the rocket says so ("Not logging. Was good 10:42 AM."). On a
look that can't judge it (no link, waiting, a base station that can't check it) it reads "Not good when last
seen. Was good 10:42 AM."

#### Board settings confirmed

The rocket has one set of settings, and it can be changed with nothing connected, so this step also goes by what the
app still has to send. Decided in this order; the state is the sync state (*States*) of the checklist's board:

1. Over a direct link, the flight computer has another flight stabilization setting than the rocket: not met, with
   that line.
2. Over a direct link, the state says the board lacks something (`waiting` with groups, `sending`, `confirming`,
   `failed`): not met, with the state's text.
3. **The board is still owed something that applies to it: not met,** "Waiting to send: Pyro." This holds while it is
   connected too (its state may still be `reading`, and of two boards connected directly only one is synced), through a
   base station and with no link at all. What the rocket's other board is owed is on that one's list.
4. No link: it can't be judged. A base station: it can't be checked.
5. Over a direct link: met in `synced`. In any other state it can't be judged, and the row has the state's text, or
   "Board settings not read yet".

A board that is moved is in its next rocket a moment before the sync gets to it. What the state says until then is about
the rocket it left, so the next one's row reads "Reading this board's settings..." and nothing comes off its list (iOS
`state(of:in:)`, Android `rememberSyncState` with the rocket).

"Not met" takes a tick off, as everywhere. Without rule 3 the row went on saying "Verified 10:42 AM" after an edit on
the rocket's page that no board had got. Taking this tick off is the one thing a look with no link writes down; the
tick comes back like any other, with a live frame in hand, once the board has the settings. The
note under a checklist's steps says it: "“Board settings confirmed” also comes off when the board still has to be sent a
setting." A board that has left the rocket is owed nothing of it, and neither is a rocket's own list.

#### Whose telemetry (2026-12-23)

The run is per board, so every screen first asks which board in which rocket is heard (iOS
`RocketProfileStore.flownRocket(by:in:)`, Android `flownRocket`, for a link and, through a base station, a Board ID on
it: `BoardLink`). It is **never "the active rocket"**, which is
only the one of the board whose settings are synced, or were last.

| The link | Speaks for |
|---|---|
| A board connected directly | itself, in its current rocket |
| A base station, for each Board ID it hears | that board in its current rocket, once it has been heard on this connection, followed or not. The board is found in My Devices by the hardware ID the base station relays for it (`"rui"`, *The board the base station names*); without one, by network and Board ID (and the relayed name when two boards share an ID) |
| Identity not read yet, a board in no rocket, a base station that has heard nothing on the Board ID or a board My Devices can't name | none |
| A base station that names a board My Devices does not have (the relayed hardware ID is none of its boards': another flyer's board on the same network and Board ID, or one this phone has never connected to) | none, whatever board My Devices has on that Board ID |
| A base station hearing a Board ID that two boards in My Devices have, when nothing picks one: it relays hardware IDs and has none for the Board ID right now; or it relays none and the relayed name picks neither (neither has it, or both do: two boards set up with Skip are both "TinkerRocket" on network 0, Board ID 1; or none has been relayed yet on this connection) | none |
| A base station hearing a Board ID that two boards in range seem to share (the frame's `"dup"` flag, or the relayed name alternating) | none: it folds both into one, so a frame may be the other board's or a blend. The pyro commands refuse on the same flag |
| The Virtual Rocket (Android: the demo fleet) | none: its scripted flights carry no "simulated" flag and its numbers can match a real board's |

The board's record is the only authority: a rocket the board was in before does not count.

In the three rows before the Virtual Rocket's a base station is connected and hears the board, yet no link reads it,
so the rows of the checklist say "Not connected". The screens say why. All go by the boards My Devices has on that
ID, never by the relayed name or hardware ID alone (iOS `BLEFleet.checklistPause` and `checklistCannotTell`, Android
`checklistPause` and `checklistCannotTell`):

- **A Board ID that looks shared.** The checklist of every board on the ID reads in its header, in orange,
  "Auto steps are paused over the base station: two boards may be using board ID 1. Connect to this rocket’s board
  directly, or give one a different ID in My Devices." Nothing is read or recorded meanwhile; hand ticks work.
  - With **one** of this phone's boards on the ID, the link still names it and its rocket (iOS
    `rocketNamed(by:in:)`, Android `rocketNamed`), so the dashboard keeps the "Preflight n/m" line, on what the
    run holds, and the checklist opens from it. It goes by the Board ID alone there: the relayed hardware ID
    alternates with the two boards' beacons, and the line would come and go.
  - With **two or more** on it (the usual way a person's own ID gets flagged: both switched on), the link
    names none: the relayed name alternates between them about once a second, and a line that went by it
    flipped between two boards' checklists. The dashboard's slot then reads "Two boards may be using board
    ID 1, so the base station can’t tell which of your boards this is. Open the checklist from the rocket’s
    page, or give one a different ID in My Devices." It speaks of the missing line, not of auto steps: those
    lists may have none, or be flown already. The "Current Rocket" line of that board goes for the same reason
    (*Screens*).
- **Two boards the base station can't tell apart** (no flag). There is no rocket to show a line for, so the
  dashboard's slot itself reads "The base station can’t tell which of your boards with board ID 1 this is, so no
  checklist is read. Connect to the board directly, or give one a different ID or name in My Devices." Before
  any name has been relayed on this connection (the roster starts empty each time, and a full frame can leave
  the name out) it reads "The base station hasn’t said yet which of your boards with board ID 1 this is, so no
  checklist is read. Connect to the board directly to read it now." A base station that relays hardware IDs gets
  that second sentence while it has none for the Board ID (`"rui":""`), whatever name it relays. Each of those
  boards' checklists shows the same sentence in its header when opened another way.
- **A board that is not in My Devices** (the relayed hardware ID is none of this phone's boards'). The slot, and
  the header of the checklist of every board on that Board ID, read "The base station is hearing a board
  with board ID 1 that is not in My Devices, so no checklist is read. Connect to your board directly, or give it a
  different ID in My Devices." One board on the Board ID is enough for it. With none of this phone's boards on it nothing
  is said: nobody's checklist is missing a line.

The dashboard's slot shows a sentence only where a checklist line is missing: one of the boards has a checklist in the
rocket it is in. A base station that is not connected explains nothing.

A frozen run's header shows no such line, and neither does a list with no auto step: nothing in them is
paused. A change made in My Devices reaches a board the next time it connects by Bluetooth, and the checklist
goes by what the board last reported, so the sentence can outlast the edit until then; connecting to the board
directly always reads it.

##### The board the base station names (2026-12-25)

A board's name beacon carries its **hardware ID** behind the name (the four bytes My Devices keys the board by), and
the base station relays it with every frame of that Board ID as `"rui"`, in Tier 1 right after `"rid"` and `"dup"`,
where the name (`"run"`, the tail of Tier 3) is left out of a full frame. The telemetry frames and the LoRa protocol
version (7) are unchanged; the beacon format is in docs/architecture/base-station.md, "Receiving". Both apps go by it
before the Board ID and the name:

| The frame says | The base station means | The board is |
|---|---|---|
| `"rui":"a1b2c3d4"` | a beacon with that ID was heard on this contact, and nothing since says the board changed | the board with that hardware ID, whatever network, Board ID or name My Devices last read from it; none when My Devices has no such board |
| `"rui":""` | it cannot say right now: no beacon yet since it took the Board ID up (a name remembered across its restart is no beacon), or the board's frame counter started over since the last one (the board restarted, or another was switched on in its place) | the one board on the Board ID, as before; with two, none. The name is not asked: it is the last board's |
| no `"rui"` | the last beacon carried no ID (board firmware from before this), or the base station's firmware is from before this | by Board ID, and by the relayed name when two boards share it, as before |

The value is the last frame's, never held over (iOS `RemoteRocket.relayedUnitID`, Android
`RelayedRocket.relayedUnitId`): `""` is the base station taking its word back.

While the Board ID looks shared by two boards in range neither the hardware ID nor the name is asked, since both
alternate: the board is the one of this phone's on that Board ID, and none with two or more.

**One lookup answers which board of My Devices a relayed one is**, for the checklist, the title of a board that has
sent no name yet, the "Current Rocket" lines, the pyro tiles, the relayed fin test's limits (iOS), and the calibration and firmware lines, so no two of them can mean
different boards: iOS `KnownDeviceStore.heardBoard(boardID:by:now:)`, with `heardBoard(_:now:)` for one of the
dashboard's rockets and `followedBoard(of:now:)` for the followed board; Android `KnownDeviceStore.heardBoard(devices,
networkID, boardID, remote, shared)`, with `FirmwareStamp.record` and `rememberFollowedBoard`. The rule itself is
`KnownDeviceStore.rocket(…)` (Android `rocketIn`).

The base station's own check for two boards on one Board ID (`"dup"`) compares the same IDs, beacon with beacon
(`bs_board_id.h`, `bs_dup_detect.h`): two boards with one name are flagged where their names never differed, and one
board renamed is not a change.

Old and new together, in any order of flashing:

| Board | Base station | App | |
|---|---|---|---|
| old | old | new | no `"rui"`: by Board ID and name, as before |
| new | old | any | the base station reads the name it always did (the ID sits behind a NUL, where every build stops reading) and relays no ID; the beacon is 6 bytes longer (50 to 56 ms at SF8/BW250 for a 12-character name) |
| old | new | new | `"rui":""` until the first beacon of a contact, then no `"rui"`: by Board ID and name |
| new | new | old | the app ignores `"rui"`; a full relayed frame carries two fewer Tier 3 diagnostics (`"fdr"` and `"hx"` on the pad, `"wrk"` and `"frx"` in flight) |
| new | new | new | by hardware ID |

The 17 bytes come out of Tier 3 at MTU 512 (the flag stays `"tr":2`). At MTU 185 a relayed frame with a fix
already cut Tier 1, and now cuts it one or two fields earlier (`"vu"` on the pad, `"ve"` in flight). A pad frame
without a fix just fitted there (about 175 of 182 bytes) and no longer does: it loses the battery voltage (`"vol"`) and
says `"tr":1`, which the apps report as a cut frame. MTU 185 is what an older iPhone gets.

**One link per board.** Of the connected links that hear a board, its checklist reads and records through
one (iOS `BLEFleet.link(to:in:)`, Android `rememberLinkTo`): its own direct link before a base station, and of several
base stations the one that heard it last. So the rocket's page, the Preflight Checklist page and every dashboard section
show the same reading, and two sections cannot write a run against each other. Nothing another board says is read for
it, the rocket's other board's least of all.

A line on the dashboard is the checklist of the board **its own section** names (iOS `BLEFleet.checklistLine`, Android
`checklistLine`). There is none when no board in a rocket is named (apart from the sentence above), nor when no board
of that rocket has any step.

Of two boards connected directly, only one is synced (*When a board connects*). Opening a checklist from the dashboard
makes its board the one, as opening its settings or a tool does, so that "Board settings confirmed" can be
read. Opened from the rocket's page or from the Preflight Checklist page it changes nothing, and the row of a board that
is not the synced one says so (`otherBoard`).

**What the board has** (a camera port) is the board's own word on its link. Through a base station it is the
heard board's family as it last reported over Bluetooth (My Devices: `fcBoard`, `ocBoard`, firmware
suffix), never the base station's own. So a Beetle's "Camera recording" step reads "No camera on this board" on
both links.

Not covered, all through a base station. The hardware ID comes from the board's beacons only (the telemetry frames have
no room for it without a new LoRa protocol version, which a base station already flashed would not hear), so it is as
fresh as the last beacon: every 2 s on the ground, none in flight and none while the board's hop schedule runs.

Closed where the board and the base station both send the ID, once a beacon has been heard:

- Two boards with one name on one Board ID (two set up with Skip) could not be told apart at all. They are now.
- A board given another ID from another phone was looked up by the ID My Devices still had for it, so the board now
  on that ID was read as the old one. Each is now found by its hardware ID, whatever Board ID My Devices holds.
- Another flyer's board with the same network and Board ID as one of this phone's was read as this phone's. Its
  hardware ID is in nobody's My Devices here, so it is read as nobody's, and the screens say so.
- A base station whose network is changed while it follows a board: its last frame from the old network (about 3 s)
  was read as the board with the same ID on the new one. That frame now names its own board.

Narrowed:

- Two of this phone's boards on one Board ID, flown one at a time. The second board's frame counter starts at 0, the
  base station sees it start over and says `"rui":""` until that board's first beacon, so its first frames are read as
  nobody's (the checklist says the base station hasn't said yet) and no longer as the first rocket's. It misses only
  when the second board's count is one the first could have reached by then: in practice, when the first had been on for
  less time than the second by its first heard frame. Then, as before, the frames up to the next beacon (2 s; longer
  where pad frames are spaced out) are read as the first rocket's. No flag follows, since only one board is on the air.
- The same two boards both switched on: until the base station raises the flag (a few seconds: it needs the beacon's ID
  to change twice, or three sequence gaps), a frame is read as the board of the last beacon heard, so a tick can be put
  on or taken off the other's run. Two counters that differ make most frames in between read `"rui":""`, which is read
  as nobody's; a frame that happens to continue the count is not caught. The flag then pauses reading, and what was
  written stays until the rocket is read again.

Still open:

- Before the first beacon of a contact (`"rui":""`) one board on the Board ID is still read by the Board ID alone. So
  another flyer's board on it is read as this phone's until its beacon is heard: about 2 s on the ground, and for as
  long as it flies or hops when the base station first hears it then (switched on late, or restarted).
- The same start, with two of this phone's boards on the Board ID: neither is read until the board is back in a state
  where it beacons, where the name used to pick one from the first named frame on.
- A board whose firmware sends no hardware ID, and any base station from before this: every limit above stands as it
  was, since the Board ID and the name are all there is.
- A frame between two beacons is the board of the last beacon, not its own: the base station cannot tell one frame's
  sender from the next.
- A hardware ID that is relayed but belongs to a board not in My Devices is said on the checklist and in the
  dashboard's slot only. The section's header has no "Current Rocket" line then, and does not say why.
- While nothing can be said of the board (two on one Board ID), the note under the relayed pyro tiles still advises
  connecting to the rocket once to load its settings, though they may be loaded.

What the app can see of an auto step right now is `PreflightAutoStatus`: `satisfied`, `pending` (the rocket reports it
bad; also settings a board does not have yet), `waiting` (the app can't judge), `notApplicable` or `cannotCheck` (this
link never carries it). `PreflightChecklist.autoState` joins it with the run's record into what the row shows: `good`,
`held`, `lapsed`, `pending` or `notApplicable`; `good`, `held` and `notApplicable` count as done.
`PreflightChecklist.observe` returns what one look at the live rocket adds to the record (newly good, newly bad, does
not apply, applies after all, liftoff) and `PreflightStore.record` writes it. It is empty on nearly every frame, so
the file is written only when something changed. The checklist screen and the dashboard's lines both record,
so the record keeps up while either is on screen (*A list per board*). It is looked at with every frame of the board: on
iOS a relayed frame of a board that is not followed republishes its base station for this (`BLEDevice`).

Taking a step off a list, or out of the Step Menu, drops its tick and its `verified`, `lapsed` or
`notApplicable` entry.

### Headings (user, 2026-12-23)

A **heading** (`PreflightItemKind.heading`, JSON `"heading"`) is made in the Step Menu, or with a checklist's New
Step, and dragged into place like a step. On a checklist it titles the steps under it, up to the next
heading, with their count ("Prep table 2/5"). It can't be ticked and doesn't count toward progress; a list
with only headings is none as far as the dashboard's line goes. Steps above the first heading come
first, under none. An app from before headings reads one as a manual step.

### Model

A `PreflightRocketConfig` is one checklist: `profileId` is its rocket's id and `unitID` its board's hardware ID, absent
for a rocket's own list. A board's is in the file `<rocket id>_<hardware ID>.json`, a rocket's own in `<rocket id>.json`
as before, so files from before 2026-12-25 load as the rockets' own lists.

`assignedIds` (ordered UUIDs of Step Menu steps) is the checklist. Ids no longer in the menu are skipped. **A list with
no `assignedIds` (no config, or checked state only) has no steps**: a new rocket's starts empty. `PreflightMaster.stepMenuMigrated` (JSON key, bool, default
false) records that the one-time migration below ran; before it has, an untouched rocket still reads as the
whole menu and an old-shape config the old way.

A step keeps the words it was added with. An auto step whose title or detail is exactly what an older app called it or
said of it is read in today's words (the steps about the board used to say "rocket"; iOS `PreflightItem.init(from:)`,
Android `PreflightCodec`). What a person typed stays, and so do ids and ticks.

Removing a step from the Step Menu removes it from every list's `assignedIds` and run.

`hasRunState` (Reset is offered) is true when any of these holds an entry. The run is five fields of
`PreflightRocketConfig`: `checked` (step id → when ticked by hand), `verified` (auto step id → when first seen good),
`lapsed` (auto step id → when it had last been good), `notApplicable` (auto step id → why it does not apply; a step is
in at most one of the three) and `launchedAt` (absent until liftoff). The JSON keys have the same names, with dates in
seconds since 2001 as elsewhere in the file. A file from before them reads as nothing recorded, and a malformed
`notApplicable` entry is skipped, not fatal.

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

The hand-over to the boards (`giveListsToBoards`) runs right after it, and does nothing before `stepMenuMigrated`. An app
from before 2026-12-25 put back on the phone reads a board's file as the rocket's: of two boards' it shows one, and what
it changes goes into the rocket's own file, which the newer app then hands to the boards only where they have no
steps.

### Tests (both platforms)

A list per board: two boards of one rocket have own steps, order and ticks; a list waits in the rocket its board left;
a rocket's own list goes to the boards with no steps, with its ticks to a board alone, with the hand ticks to two, whole
when flown, and stays while no board takes it; deleting a rocket takes all of them; the card on the dashboard has the
lines of all the boards heard and one line alone stays in its section; a rocket's page and the checklist page have a row
each (iOS `PreflightStoreTests`, `BoardScreensTests`; Android `PreflightStoreTest`, `RocketsAndDevicesTest`,
`PreflightLinkScreenTest`, `PreflightChecklistScreenTest`, `RocketScreensTest`).

A new rocket has no steps; assign appends; reorder (drag: move from offsets to offset); remove from a rocket;
delete from the menu cascades; migration keeps a customized rocket's order and ticks, gives untouched rockets
(no config, checked-only) exactly the menu they showed, never gives one rocket another's extras, sets the marker,
and a rocket created after it (no config) stays empty on the next launch.

The run: a step seen good is recorded once and kept across launches of the app until Reset; a lost link takes
nothing off; the rocket reporting it bad on the pad moves it to lapsed; from liftoff nothing changes; a reset
while the rocket still says LANDED is not frozen; an empty observation writes nothing; taking a step off a
rocket drops what the app saw of it. Headings: not counted, not auto, split the list into sections, don't use
up an auto check. A step made on a list joins the menu and that list only. Copying a checklist takes steps
and order, not ticks. A file from before the run record reads as nothing recorded. An older app's own words for a step
are read in today's, typed ones as they are.

The rocket's word: for a step read from the frame, a stale, syncing, powered-off or half-heard frame ticks nothing,
takes nothing off and is no liftoff; the two settings steps are ticked only with a live pad or power-off frame in
hand, come off without one, and go back on only with one (a step off at liftoff is not put back by the reconnect
beside the landed rocket); a cut-short frame is judged key by key (an older base station's frames tick, lapse and show
liftoff; a flag whose key did not fit does neither); a flight state that cannot say "simulated" judges nothing; pyro
continuity over a base station (from the health word, untested is not open) and on USB power (waits for the battery,
and a tick made on it stays); a step that
does not apply is kept, and dropped when it applies after all or a link that can check it waits; a lapse stands over a
link that can't check. Whose telemetry (iOS `PreflightLinkTests`, Android `RocketFlownByTest` and
`PreflightLinkScreenTest`): a board speaks for the rocket it is in and never for the active one; no identity, no
rocket, a shared Board ID or the Virtual Rocket speak for none; the relayed name picks between two boards on an ID,
and with none that picks (or none relayed yet) the screens say why; the relayed hardware ID comes before both (two boards
with one name are told apart, a board renumbered elsewhere is found, a board My Devices does not have is read as nobody's
and the screens say so, `""` reads one board on the ID and neither of two, a frame without it falls back to the name, and
a shared ID reads none whatever is relayed; also iOS `MultiRocketRegistryTests`, `TelemetryDataTests`, Android
`BoardCalibrationTest`, `RocketsAndDevicesTest`, `FleetDashboardTest`, `TelemetryDataTest`, `DeviceSessionTest`; host
`test_bs_board_id`, `test_rocket_computer_types` `LoraBeaconUid.*`, `test_telemetry_json_packer`); a shared ID names its board only when one
is on it, and when two are both checklists and the dashboard's slot hold their sentence whatever name is relayed; the
dashboard's slot is empty where no checklist is missing; a base station speaks for each board it hears,
followed or not, each is read from its own frames and only a fresh one; a board's own link is read before a
base station; a quiet direct link's last frame is not live; the sync state is that of the list's board,
and of two boards of one rocket each is read for its own list, whichever is synced; a Beetle heard has no camera; the
dashboard's checklist stays the one it opened, has its board synced, and stays open when its link drops or the
dashboard moves to another board, where a tool closes (iOS `DashboardSheetLiveDeviceTests`, Android
`PreflightLinkScreenTest` and `TinkerRocketAppTest`).

Board settings confirmed: every sync state, and the order of the five rules; a board that is owed something, with no
link, through a base station and while another board is the synced one, and nothing of what the rocket's other board is
owed; the tick
comes off with no link, nothing else is written then, a flown list keeps it, and it comes back once the board has the
settings. A rocket whose pyro settings are not known: the pyro steps wait and drop no record, and say what to do once
the board has said that it has none. A duplicated rocket has a checklist and no ticks. The "Current Rocket" line of
a board heard through a base station goes while its Board ID looks shared and two boards of this phone are on it.

## Airframe numbers (user, 2026-12-31)

A new rocket flies on the same firmware and the same app: what differs is entered. The steering gains depend on how
hard the tabs push, how heavy the rocket is and how fast its servos are, so the rocket's page has an **Airframe** page
for those numbers, and the app works the gains out from them. The flight computer still gets only settings: it holds no
mass, balance point or fin force.

- **Entered:** the CFD speed; one tab's angle, side force and where it acts; the tilted rocket's angle, side force and
  where it acts; body diameter and nose cone length; servo lag; hinge torque at a tab angle and the servo's stall torque
  (optional); and for each motor its name, mass, balance point and inertia at launch and at burnout, average thrust and
  top speed. Stored as the rocket's `airframe`: an object of numbers with a `motors` list, 0 for what is not entered yet.
  App-only, like the recovery numbers: editing it changes no config group and owes a board nothing.
- **Worked out:** Accel→Fin, Gain Falls Above, Rate Damping, Boost Tilt Hold, and Max Fin when the torques are entered. **One set for
  every motor** in the list, since each gain follows the tab force over speed. The rules are written down with the code.
- **Checked:** every speed of every motor, with the tabs 20 % weaker to 50 % stronger than entered and the balance point half a
  body diameter off. Where a motor fails, all three gains come down together. When nothing passes, the page says so and
  offers no gains.
- **Used** only when a person presses **Use These Gains**, which is an edit of the rocket's settings like any other: the rocket
  owns Flight Stabilization from then on, and its boards are sent it. It does not switch flight stabilization on.

The calculation is `tinkerrocket-sim/src/tinkerrocket_sim/control/airframe_gains.py`, with a copy in each app
(`AirframeGains.swift`, `AirframeGains.kt`). `tests_cpp/fixtures/app_behavior/airframe_gains.json` has the cases and texts all three are tested
with; `tinkerrocket-sim/scripts/airframe_gains.py --write-cases` writes it, and the same script works the gains out on a computer. It
is for the Station-Keep law, takes forces to grow with speed squared, and has not been compared with a flight.

## Drift Prediction (user, 2026-11-27)

The front page's **Reverse Drift Cast** button becomes **Drift Prediction**: where a rocket lands if it flies at a
given day and time, from the forecast winds (what the original DriftCast did). Since 2026-12-27 it also opens from
a connected rocket's or base station's toolbar ("From a connected page", below). Reverse Drift Cast (where to aim so the
rocket lands on a target) is a flight stabilization tool, so it moves into the **Flight stabilization** section of a
rocket's Control settings (shown only where the board has fin control): a "Reverse Drift Cast" row with the caption
"Aim point for a landing target, from forecast winds." It replaces the line "Aim point is currently the pad
(overhead)…". It opens today's screen, seeded from that rocket; Send to Unit works there when the board is connected.

### Drogue at apogee (user, 2026-11-27)

Drogues always open at apogee: there is no drogue deploy setting and no free fall. (A drogue deploy altitude with a
free fall above it was built and then dropped the same day.)

### No drogue (user, 2026-12-27)

Some rockets have one descent rate: one chute out at apogee, all the way down. The rocket's Recovery has a
**Drogue** switch for that (`hasDrogue`, on by default, so every rocket saved before it has a drogue). Off:

- The Drogue Rate and Main Deploy rows are hidden; their values are kept for when the switch goes back on. The
  Main Rate row is labelled **Descent Rate** (Android: "Descent ft/s").
- Every reader uses the main rate from apogee to the ground (`rateAboveMainFps` is the main rate) and ignores the
  main deploy altitude: Drift Prediction, the live landing prediction (where the observed fall rate replaces the one
  rate at any altitude), and Reverse Drift Cast, whose Flight Parameters show the one "Descent rate" field.
- The voice callout for the first canopy is "Main out.", at any altitude; there is no "Drogue out."

Like the other recovery numbers it is copied into the rocket's settings (the callouts and the live prediction read
that copy) and never sent to a board. Tolerant decode: a missing key reads as true.

### Rocket fields

`apogeeAglFt` (default 3000), in the table above. Tolerant decode: a missing key reads as its default, and the
dropped `drogueDeployAltAglFt` key in files from in-between builds is ignored. Not copied into the rocket's
settings: nothing on a board reads it, and the live landing predictor uses the flight itself.

### Descent model (forward: apogee to the ground)

The original DriftCast model, unchanged:
- Apogee is straight over the pad (no weathercocking or boost drift).
- Layers 1000 ft thick from the ground up, split at the main deploy altitude.
- Drogue rate above the main deploy altitude, main rate below it. With no drogue, the main rate all the way.
- Drift: with the wind at the layer's middle altitude, all the way down.
- Winds: the Open-Meteo forecast at the launch site for the launch hour. When the API answers with an error,
  its `reason` is shown. The forecast is kept on the phone ("Kept for the field", below).

`predictLanding(launchLat, launchLon, apogee, drogueRate, mainRate, mainDeploy, launchTimeUTC)` returns the
landing point, the track (apogee first), the wind profile, distance (m) and bearing (deg) from the pad, and the
descent time (s). The descent itself is a pure function, for tests.

### Drag k is fixed (user, 2026-11-27)

There is no Drag k setting. `ballisticDragK` is removed from the rocket and from its settings; files that
still have the key decode with it ignored. The one remaining user, the live prediction's coast to apogee (and its
k ± 50% spread), uses a fixed k = 0.0005 1/m (`coastDragK`), right for 54 to 65 mm airframes.

### Screen

- Title **Drift Prediction**. Toolbar: Use GPS, Done.
- Map: the pad (red), the predicted landing (green flag, "Predicted Landing") and the descent track. A tap sets the
  pad. Map source menu as today. No 3D.
- **Rocket:** a picker of rockets (the one it was opened on from a connected page, below; else the last one used
  here, else the active one, else the first). Fields: Apogee,
  the Drogue switch, Drogue Rate, Main Deploy, Main Rate (as on the rocket page, below). Edits save to the rocket. With no rockets the fields stand alone, unsaved,
  with the line "Add a rocket to save these."
- **Launch:** latitude and longitude, date and time, as they were left (#2157 `GAP-U11`). Only the first pad comes
  from the phone's GPS; Use GPS moves it there. More than 1 km away it says "The pad is 42.25 mi from this phone." A
  time that passed over an hour ago is replaced by the next whole hour. Caption: "Forecast winds, up to 16 days ahead."
- **Predict** button.
- **Landing:** position, distance from the pad, bearing (degrees and 16-point compass, e.g. "62° ENE"), descent
  time, winds for (the forecast hour, in the phone's time zone), forecast from (when the phone got it), ground
  elevation, **Share**. Then the wind table, in the flier's units: heights in ft or m, speeds in mph or m/s.

### Kept for the field (2026-12-28, #2157 `GAP-U9`, C6)

A field often has no signal, and a prediction made at home was gone there. What is kept is the forecast, not the
result (iOS and Android `WindForecasts`):

- Each fetch asks for the hourly winds of the whole launch day at the field (one or two UTC days) and keeps the
  answer: the newest 12, each until the day after its last day. Where a new forecast cannot be had, the newest kept one
  for that day within 25 km is used, and "Forecast from" says how old it is. So offline it predicts for any hour of that
  day, with another apogee or rate too.
- The screen opens on the prediction made before, cast again from the kept winds, while its launch time stands.
- Reverse Drift Cast and the live landing prediction get their winds the same way. The live one goes on asking for a
  new forecast every 45 s while its winds are over an hour old.
- **Share** sends the landing, the pad, the launch time and the age of the winds as text, for the recovery crew.

On the map, the live prediction reads "Predicted landing, within about 820 ft", "Updated 12 s ago", and without
winds "No wind data: drift is not counted" (`T06-S3`). Words and rules of both apps:
`tests_cpp/fixtures/app_behavior/drift_prediction.json`.

Not built: a wind typed in by hand (the rest of C6).

### From a connected page (user, 2026-12-27)

The front page and its button are out of reach while a board is connected, so the connected toolbar has Drift
Prediction too: a **wind** icon after the map, on a rocket's own link and on a base station's. The front page's
button stays.

- It opens the same screen **on the rocket that page is about** ("the rocket that is active"): the rocket the
  connected board flies in, and for a base station the rocket of the board it follows (the same lookup as the
  strip's rocket line and the checklist line: iOS `RocketProfileStore.rocketNamed`, Android `rocketNamed`). Where
  the app cannot name that rocket (the board is in none; the base station has heard no board, or one My Devices
  does not have; the Virtual Rocket) it is the active rocket, and with none active the screen picks as it does from
  the front page. iOS `BLEFleet.driftPredictionRocket`, Android `driftPredictionRocket`.
- That rocket becomes "the last one used here", so the front page opens on it next time. The picker still changes
  it.
- iOS: a sheet over the dashboard, as from the front page (`DashboardSheet.driftCast(rocket:)`). Android: a tab of
  the connected bar (`DRIFT_PREDICTION_TAB`); Done and Back return to the dashboard, still connected.
- **The toolbar has to hold one more icon.** iOS folds navigation bar icons that do not fit into one "…" button, all
  of them at once, the gear too, and that "…" opened nothing (user, 2026-12-28). When they fit depends on the
  page's width, the iOS version and the phone's text size: a spacing measured on iOS 26 at the usual text size
  folded on iOS 27 one text size up, on the widest phone. So since 2026-12-28 the connected dashboard has a bar of
  its own (`DashboardBar`) and hides the navigation bar: up to eight icons, 48 pt each where there is room, else an
  equal share. Android: seven 48 dp buttons need 344 dp; on a narrower screen each takes an equal share
  (`connectedTopBarSlot`), or Settings would be squeezed out.

Tests: iOS `DashboardTests` (the icon opens the screen on the board's rocket and on the rocket a base station
follows; the fall-backs; every icon of the bar is out at 375 to 440 pt and up to the largest text), Android
`TinkerRocketAppTest` (the same three, on a 320 dp screen).

### Rocket page and settings

Recovery, in this order: Apogee, the Drogue switch, Drogue Rate, Main Deploy, Main Rate. With the switch off:
Apogee, the switch, Descent Rate. Footer: "For landing predictions and voice callouts. Never sent to the rocket."

**One main deploy height** (decided 2026-12-28, #2157 `T09-S5`). When a pyro channel of the rocket fires on altitude,
Main Deploy is that channel's height, and it cannot be typed: under it stands "From CH2, which fires at this height.
Change it there." With more than one, the highest is the main and the others are its backup. Without one it is free to
set, for a chute release, and starts from the height it had. The store keeps the number in step
(`RocketProfileStore`, `PyroMain`), so the landing predictions and the voice callouts read one number. A rocket saved
before this takes the channel's height when the app opens. The same row is in Settings, on the rocket page, in Drift
Prediction and in Reverse Drift Cast.

### Tests (both platforms)

The forward track equals the old one (drogue rate above the main deploy, main rate below); with a uniform wind the
drift is wind speed times descent time; an old rocket file decodes with the defaults and a file with the dropped
drogue key still decodes; duplicating a rocket copies the apogee; the bearing compass labels; a rocket and a
settings file with `ballisticDragK` still decode; the live coast uses k = 0.0005.

No drogue: the track falls at the main rate from apogee, whatever the drogue rate and main deploy altitude say; the
switch round-trips, an old file has a drogue, and the switch reaches the rocket's settings copy; the live prediction
falls at one rate; the first canopy is announced as the main; the Recovery rows with the switch off are Apogee, the
switch and Descent Rate.
