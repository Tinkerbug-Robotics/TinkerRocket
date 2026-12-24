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
  when there are no rockets, named after the board). Only boards set up this way are in My Devices.
- **Connecting is not a command** (#915): where the board is owed nothing, it is read, not written.

## Data model

### Rocket

| Field | Type | Notes |
|---|---|---|
| `id` | UUID | Migrated rockets reuse the old profile's id, so pre-flight checklists keyed by it carry over. |
| `name`, `notes` | String | |
| `createdAt`, `updatedAt` | Date | Apple reference-date seconds in JSON on both platforms, as for profiles. |
| `drogueRateFps`, `mainRateFps`, `mainDeployAltAglFt` | Float | Recovery. App-only, never sent to a board. (`ballisticDragK` was dropped 2026-11-27; see Drift Prediction.) |
| `apogeeAglFt` | Double, default 3000 | Expected apogee, ft AGL. Drift Prediction input (see below). App-only. |

Unchanged, one file per rocket: iOS `Application Support/Rockets/<UUID>.json`; Android `filesDir/rockets/<UUID>.json`.
Uppercase UUIDs.

### A rocket's settings (`RocketProfile`)

**One record per rocket**, with the rocket's id: every config-group value, plus `ownedGroups` ([String], raw names in
the order of the table below; a missing key reads as empty). One file per rocket in a new folder, values and
ownership in one write: iOS `Application Support/RocketSettings/<UUID>.json`, Android
`filesDir/rocket_settings/<UUID>.json`. Every rocket has one, from the moment it is added (factory defaults, owning
nothing).

The type keeps its name, and its copy of the rocket's name and recovery numbers, which `updateRocket` keeps in step
(screens, flight records, the voice callouts, the landing predictor and Drift Cast read them off the active
settings). These fields leave it: `rocketId`, `lastUsedUnitID`, `pendingGroups`, `boardReadAt` / `boardReadAtMs`,
`magCal`, `sensorCal`. There are no starting settings any more: the rocket's settings are always there.

### A board (`BoardRecord`)

One small record per flight computer, keyed by hardware ID (`unitID`):

| Field | Notes |
|---|---|
| `rocketId` | The rocket it flies in now. nil = Unassigned. |
| `lastRocketId` | The rocket it was last in, for an Unassigned board. Shown, never used to send anything. |
| `owed` | Raw names of the config groups the board is not known to hold yet. Only owned groups of its current rocket. |
| `magCal`, `sensorCal` | The board's saved calibrations (tagged with its hardware ID, as before). |

All records are in **one file**, a JSON object keyed by hardware ID, written atomically (one write per change): iOS
`Application Support/Boards.json`, Android `filesDir/boards.json`. (Not UserDefaults or SharedPreferences: the order
of this write and the settings file matters, below.) **It is the only thing that says which rocket a board is in.**
A record is made the first time something has to be kept for the board, and Forget keeps it (Unassigned), for its
calibrations.

On load: a board naming a rocket that does not exist is Unassigned, and `owed` is cut to groups its rocket owns.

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
| `GUIDANCE` | 65 | `guidanceEnabled`, every `pn*` field | no |
| `FIN_LAYOUT` | 66 | `finRingMode`, `finServoAtSlot`, `finReverse`, `finRollReverse` | no |
| `CAMERA` | 33 | `cameraType` | no |
| `IMU_ORIENT` | 64 | `imuOrientSetting` | yes |
| `IMU_RATE` | 67 | `imuRateHz` | yes |
| `GNSS_LOG` | 79 | `gnssLogSetting` | yes |
| `ANTENNA_OFFSET` | 81 | `antennaOffsetKnown`, `antennaXMm`, `antennaYMm`, `antennaZMm` | no |
| `PYRO` | 34 | every `pyro1-4*` field | yes |

Sent in this order. Android takes iOS's visible names (Servo, PID gains, Servo control, Gain schedule, Roll control,
Roll profile, Guidance, Fin layout, Camera, IMU mounting, IMU rate, GNSS log, GNSS antenna offset, Pyro).

Two ways to compare a group in two records, both pure, both ignoring roll waypoint ids and the legacy waypoint mode:
**the same** (exactly equal; what an edit changed) and **the same on the wire** (equal at the precision the board
reports it back, the rule `adopt` always used; what a report changed).

Three groups come back from the board in **two parts**, in different reports, and either may be missing: `SERVO`
(`servoBias1`, `servoHz`, `servoMinUs`, `servoMaxUs` in the main `config` report; `servoBias2-4`, `finTravelDeg` in the
servo report), `ROLL_CONTROL` (the switch, delay and minimum speed; the three gains, which can be "firmware default")
and `GUIDANCE` (`guidanceEnabled`; everything else). Every other group comes back whole or not at all. What only the
main `config` report carries (`SERVO`'s first part, `PID`, `ROLL_CONTROL`, and the groups that are nil without it) is
*reported* only once that report has arrived on this connection: a readback made by another report holds the app's
defaults there.

**Which groups apply to a board** (iOS `ConfigGroup.applies(to: BoardFamily?)`, Android
`ConfigGroup.appliesTo(family)`; pure, independent of the app edition): a **Beetle** has no servos, no camera port
and a built-in antenna, so only the groups marked "yes" apply to it. Every group applies to a **Mantis** and to a
board whose family is **unknown** (how every board was treated before this rule). A group that does not apply to a
board is never read from it and never sent to it. (A Beetle's firmware stores and reports servo, fin, guidance and
camera values like any other board's; they mean nothing there and must not become a rocket's.) Below, `A` is the
set of groups that apply to the board at hand.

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
| `GUIDANCE` | the guidance report and the flight computer's on/off are there |
| `FIN_LAYOUT` | the servo report is there, with azimuths that decode to ring slots |
| `CAMERA` | the flight computer's own camera type |
| `IMU_ORIENT`, `IMU_RATE`, `GNSS_LOG` | a value is there |
| `ANTENNA_OFFSET` | the flight computer's own offset |
| `PYRO` | `src` is `fc` and the flight computer has it stored (`fnv` true); with a channel that fires on the way up, its limits have come too (`config_pyro_lim`, `src` `fc`) or the wait for them is over (*The waits*). On firmware that names no source: at least one channel on. Never the out computer's copy, and never "nothing stored" (four channels off is then only the default) |

### What a rocket would refuse

The flight computer keeps the setting it has when it is sent one outside its limits, and says so nowhere the app can
rely on. A person can type such a value, and a file can hold one. So the app asks first, with the firmware's limits:
`SettingsLimits.refusal(group, settings)`, pure, twins, gives nil or the reason in the words of the settings screen
("Frequency must be 40 to 400 Hz"). It covers `SERVO`, `PID`, `ROLL_CONTROL`, `ROLL_PROFILE`, `GUIDANCE` and
`ANTENNA_OFFSET`; the other groups are switches and choices from a list. A number that is not finite is refused.
`PYRO` keeps its own rule (`PyroTriggerRule`, #1775).

What is refused is stored as typed, so the field and the rocket agree. It is not sent, stays owed, and the sync line
says why; every other group is sent. (The three antenna fields store nothing until all three are within the limits, as
before.)

The limits are written down once, in `tests_cpp/fixtures/app_behavior/settings_limits.json` (142 values with the reason
for each). Both apps are tested against it, and a firmware host test (`tests_cpp/test_settings_limits.cpp`) puts the same
values to the firmware's own checks.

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
  `deleteRocket(id)` (its boards become Unassigned first, in one write; then the rocket's file, then its settings: the
  other way round, an app killed in between would find a rocket without settings and take it for an older build's.
  Android also deletes its pre-flight config, on iOS the caller does).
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
  group is owed even where the values already match: the other boards were never known to hold it. When the first
  write fails (a full disk), the second is not made: the change stays in memory, and both are tried again at the next
  one, when a board connects, and when the app goes to the background or comes back. Until the boards file is written
  no board is sent anything, and the sync line says so (*States*): closed then, the app would not remember what it
  owes. No failed write stops the app.
- `edit(rocketId, own: extra = []) { … }`: **a person's edit, from any screen.** Changed = every group that is not the
  same as before; owned = changed and `extra`; owed by every board in the rocket, the connected one included. An
  edit that changes nothing (and owns nothing new) does nothing.
- `take(values, changed, vouched, from: unitID)`: the syncer's read: the same write, `except` that board.
- `moveBoard(unitID, to: rocketId)`: nothing if it is already there. Otherwise one write: `rocketId`, `lastRocketId`
  nil, `owed` = every group the rocket owns (the board holds other settings, whether or not it was here before).
- `unassignBoard(unitID, reason)`: `rocketId` nil, `lastRocketId` = the rocket it left, `owed` empty. The reason
  (`erased`, `differed`, none) is kept in memory only, for the prompt.
- `delivered(groups, to: unitID)`, `owe(groups, to: unitID)`: the syncer's. `sendAll(to: unitID)`: owns every group in
  `A` as in *Owned groups* and owes the board every owned group in `A`.
- `saveMagCal(cal, for: unitID)`, `saveSensorCal(cal, for: unitID)`: works for an Unassigned board too. A calibration
  with a number that is not finite is not stored (it could not be written, and nothing in the boards file with it).
- **The active rocket:** `activeId` is a rocket's id: the rocket of the board connected last (new key: iOS
  `activeRocketId`, Android `active_rocket`; when it is missing, the old active profile's rocket). `activeRocket`,
  `activeProfile` (its settings). `suspendActive()` / `restoreActive()`: no active rocket, in memory only, while an
  Unassigned board is the attached one; the saved choice comes back when it disconnects. Changing the active
  rocket never sends anything.
- **What a move does** (pure, for the prompts): with `E` the rocket's owned groups, the move **sends** `E ∩ A` and
  **reads** `A` without `E`.
- `profile(boundToUnitID:)` / `profileBoundTo`, `profile(networkID:rocketID:name:knownDevices:)` / `profileFor`: the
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

Then, for every board the old records or the old map name: a record with its **newest** calibrations
(`calibratedAt`; only those tagged with its hardware ID, whichever board's record they were in). A board the old map
puts in a rocket that already has a settings file is Unassigned, with that rocket as its last.

The new files are written before anything old is touched (settings files, then `Boards.json`); then the legacy record
files are moved to a subfolder, `Before 2026-12-22`. Only the records of rockets that were converted are moved: one
whose rocket is not there (its file could not be read) stays, for the day it can. An older build run afterwards finds
its rockets and no records, so it reads each board and sends nothing. Families come from the My Devices registry as
stored; a board it does not know counts as unknown. Loading a store that is already converted changes nothing on disk.

## When a board connects (ActiveRocketSyncer)

These steps are for the flight computer connected directly, **whatever device the dashboard's tools are on**: a base
station that is active does not stop them. The syncer attaches to the active device when that is a flight computer, else
to the one already attached while it is connected, else to the flight computer connected first. (Android used to attach
it to the active device only.) With two flight computers connected directly, only the attached one is read and sent;
opening the settings, the tools or the rocket picker of the other makes that one the active device. The setup sheet asks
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
  another download, deleting files, the servo test and Android's fin jog wait as well: "The board is still sending a
  file. Wait until it is done."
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
- **What the last connection left open.** When the link drops, the number of writes not taken yet and the values sent
  but not confirmed (of a failed write, the value sent before it) are kept by hardware ID, in memory, until the app
  closes. The next connection with that board starts from them, as soon as its hardware ID is known: that many writes
  are acknowledged and not taken, and those values were sent, with no write of this connection. The board may still take
  them, minutes later and after a move to another rocket.

### The waits

All on board time. A wait begins at the end of a run in which its condition holds, and a run in which it does not
drops it. Nothing is ever given up: a wait only changes what is known.

| Wait | While | How long | Then |
|---|---|---|---|
| for the answer | the board can take settings and has not answered | 3 s | An old flight computer behind a newer out computer never answers. Owed groups may be sent, but nothing is vouched for. |
| for the limits | the board can take settings, the flight computer reports a channel that fires on the way up, no `config_pyro_lim` with `src` `fc` has come on this connection, and `PYRO` is not owed or its channels are confirmed | 3 s | The channels are enough. The rocket keeps the limits it has. |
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
     any such g:  unassignBoard(b, erased); stop          -- asked about, not read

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
     for g in PID, SERVO, ROLL_CONTROL, IMU_RATE and GNSS_LOG (only the out computer's copy is ever reported),
     owned: a value the flight computer would refuse was never taken: owe it to b

3. SEND
     b can't take settings, or has neither answered nor used up the wait, or the boards could not be saved: stop here
     for g in owed ∩ A, in table order:
        PYRO confirmed by the flight computer's report (above): delivered; next
        the rocket would refuse it: stays owed, the reason is the state; next
        written on this connection, with the same value: confirmed? delivered.  Otherwise wait; next
        write g; note the value and the write's number; not confirmed, not failed

4. The waits begin or are dropped.  PYRO is due for asking, and this write was not asked about: ask (command 20)
```

A group whose confirmed value is the rocket's is `delivered`. **An owed `PYRO` is always written**, also when the board
already reports the rocket's channels: a report in hand can be older than a write still on its way. A write that fails is
not sent again on this connection until its value changes or Send All is pressed; it stays owed, and the state says so.

**Send All** (`sendAll(to:)`) can be pressed whenever there is a readback and a rocket; what the board can't take yet is
owed and goes out when it can. Every group is written again, whatever is known of its last write, `PYRO` too when the
board already reports the rocket's channels (it is what the app offers for settings a board cannot report).

**Calibrations** keep their rule: when the board is first matched to a rocket on a connection and can take settings, and
after Send All, the board's own saved calibration is pushed; when none is saved, the board is asked, and the advisories
are as before. Saving, importing and the high-g correction write the board's record, whether or not it is in a rocket.
(A calibration tagged with another board can no longer be stored, so that advisory goes.)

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
- *Erased is asked about:* otherwise four channels off would be read into the rocket and sent to its other boards.
- *A value the flight computer would refuse is owed, not read as held:* the out computer reports its copy unchecked.
- *What is read after a failed write is owed:* the write may have got there with only its acknowledgement lost, and the
  report in hand is older. Otherwise the board keeps the value of one rocket while the app shows it in step with
  another.
- *A test of a pyro channel goes first,* and *what a simulated flight cut off is written again:* without the first a
  setting is counted while it still waits, without the second one that was refused is counted as taken.

### States

One state at a time: **the first row that applies, from the top.** `O` is what the board is owed in `A`.

| State | When | Text (both platforms) |
|---|---|---|
| `idle` | not attached, a base station | none |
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
and confirmed ("Sent the rocket's settings to this board: <groups>."), and the settings the board does not report ("This
board doesn't report them: <names>", with "Send All Settings to Board"). That button also stands beside a failed write,
and only once the board is matched. Pre-flight's settings step is done only in `synced`, and only by the state of the
board that is on that screen; its rocket is that board's (beside a base station, the active rocket). The old names
`noProfile`, `adopted`, `awaitingSync` and `syncing` go.

A board is **matched** once it is in a rocket and has answered or used up the wait for the answer. Until then its live
settings screen shows no flight computer settings, only "Reading this board's settings..." (with the flight computer
off, the "Rocket is off" view, as before). The pyro sheet also waits for the limits of a channel that fires on the way
up, or for their wait to be over.

## Screens

Wording is the same on both platforms; where the apps already differ in button casing (iOS "Fly Here", Android
"Fly here") each keeps its own. No screen says "profile" any more, and none calls a board "rocket".

**Every settings screen writes through `edit`.** None sends a config group itself: the syncer does, when the board
can take it. Commands that are not settings (test fire, fin jog, calibration, radio, network, name, firmware) go to
the board directly, as before.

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
  "Network <n>" (it said "ID <n>") on every row. Base station and unknown-type rows are otherwise unchanged. Empty
  text: "No devices yet." Below the rows, **Add Device** (Android "Add device") opens the scan list the connected
  dashboard's Add has, and starts a scan. Picking one there connects to it and goes back to the front page, which
  shows how the connection is getting on; the setup sheet follows once a new one is connected. Footer: "Connect to a
  board or base station and set it up to add it here."
- **A flight computer's page in My Devices.**
  - **Board ID** (was "Rocket ID"), same control and footers.
  - **Current Rocket** (replaces "Rockets"): the current rocket's name or "Unassigned", with a way to change it: every
    rocket (a check on the current one), "Unassigned", and a new rocket. iOS: a menu on the row and a "New Rocket" name
    prompt. Android: "Change rocket…" opens the existing rocket dialog, which is itself the confirm: a list that
    scrolls, below it, always in view, the text for the selected choice, and the button "Fly here" or "Unassign". A
    row opens the current rocket's page ("Open <rocket>"). Caption, in a rocket: "The rocket this board flies in now.
    Its settings come from the rocket and are edited on the rocket's page." Unassigned: "Pick the rocket this board
    flies in. Until then it keeps the settings it has now." When it is owed something in `A`: "Waiting to send:
    <groups>."
  - Picking another rocket asks "Fly <board> in <rocket>?" with the **move message** and "Fly Here" / "Cancel".
    Picking Unassigned asks "Take <board> out of <rocket>?" with "The board keeps the settings it has now, pyro
    channels included. No settings are read or sent until it is in a rocket again. <rocket> keeps its settings." and
    "Unassign" / "Cancel".
  - An Unassigned board that was in a rocket that still exists says: "Last in <rocket>. Put it back to use <rocket>'s
    settings, or in a new rocket to keep the ones on the board."
  - **Info** gains "Type": the board's label. "Hardware ID" keeps its name.
  - **Forget This Device**, and the list's swipe, both ask first and unassign the board: "It leaves <rocket>, which
    keeps its settings. The board is set up as new at its next connect."
- **Move message** (one pure function per platform, twin literals; every prompt that puts a board in a rocket uses it).
  From *What a move does*. `<when>` is " now" when the board is connected and can take settings, " the next time it is
  connected and powered on" otherwise.
  - Sends nothing: "The board's settings, pyro channels included, are read into <rocket><when>."
  - Sends something: "<rocket>'s settings are sent to the board<when>: <groups>." Then, when `PYRO` is one of them, a
    line that says what each channel will be, in order: "Pyro: CH1 1.0s after apogee, CH2 150m on descent, CH3 off, CH4
    off." or "Pyro: all channels off." (the words of the dashboard's pyro tiles). Then, when something is read: "Pyro
    channels, and anything else not set on <rocket>, are read from the board." or, with `PYRO` sent, "Anything not set
    on <rocket> is read from the board."
  - When something is read, the board is not connected, and another board is already in the rocket: "<rocket> already
    has a board. The first one to connect sets what is not set yet, and the others are sent it." ("…not set yet,
    pyro channels included, and…" when `PYRO` is among it.)
  - The rocket the board is already in: "<board> flies in this rocket now.", never a move message.
- **Setup sheet.** "Rocket ID" is **Board ID**; "Another board on this network uses ID <n>"; "1–254, unique within
  your network. With transmit slots on, each board gets its own slot." iOS heads a flight computer's sheet "New
  Beetle", "New Mantis" or "New Flight Computer" with the board icon (was "New Rocket" with an airplane). The rocket
  choice's caption is "The rocket this board flies in." followed by the move message for the choice (a new rocket only
  reads). Skip is unchanged (a new rocket named after the board).
- **"Which rocket is <board> in?"** for a known board in no rocket: the choice as in the setup sheet, "Fly Here" and
  "Not Now". It says why, when it knows: "Last in <rocket>. …" as above, or for a flight computer that lost its
  settings "This board's flight computer has no stored settings: it was erased or replaced. Put it back in <rocket>
  to send it <rocket>'s settings." Neither it nor the setup sheet offers Unassigned. **Each is asked once per
  connection:** Skip, Not Now or closing it holds until that board disconnects, or until it is put in a rocket: a
  board that was given a rocket and loses it again (the rocket is deleted) is asked about again.
- **Rockets:** list of rockets (name; the boards flying in it now, or "No boards"). Add, rename, duplicate, delete.
  Footer: "Each rocket keeps its settings, recovery numbers and checklist." Delete asks with: "Deletes its settings and
  its checklist. Its boards become unassigned; nothing on them changes. This can't be undone." With a board connected
  directly it is the picker ("Choose Rocket": the rockets with a check on the board's, New Rocket, Edit Rockets),
  unchanged except that its confirm uses the move message and its footer says "Its settings are in Settings once it is
  in a rocket."
- **Rocket page:** name and notes; **Rocket Settings**, one row that opens them (caption: "What a board in this rocket
  is sent." plus "Not set yet: <groups>." when there are any; when it owns nothing: "Not set yet. They are read from
  the next board that connects in this rocket."); Recovery; Pre-flight checklist; **Boards**: the boards flying in this
  rocket now, each with the board icon, its name and label, "Connected" when it is, and "Waiting to send: <groups>"
  when it is owed something in `A`. The rows open nothing. Footer: "A board's rocket is picked on its page in My
  Devices, or from the dashboard while it is connected." Empty: "No boards fly in this rocket yet." No Add Board, Move
  Here or Remove, and no starting settings row: the rocket page does not assign boards.
- **Rocket Settings** (the existing settings screen, opened for a rocket). **It always edits the rocket, whatever is
  connected**, and never looks at a connected board's power or state. A board's live settings stay behind the
  dashboard's gear. It hides the sync section, Calibration, Radio, Network and Firmware, and turns off test fire and
  fin jog. At the top:
  - one of: no boards, "No board flies in this rocket yet. Changes are saved to the rocket and sent to the board you
    put in it."; none connected, "Changes are saved to the rocket and sent to its boards the next time each one is
    connected and powered on."; one connected that can take settings, "<board> is connected: changes are sent to it
    now."; one connected that can't, "<board> is connected but can't take changes yet. They are sent as soon as it
    can.";
  - "Not set yet: <groups>. They are read from the next board that connects in this rocket." (only groups the screen
    shows);
  - "Calibration, radio, network ID and firmware belong to a board. Connect the board to change them.";
  - per board owed something: "<board>: waiting to send <groups>."

  A section whose values the rocket would refuse says so in red under them: "<reason>. Not sent until it is changed."
  The field to change is always there and can be changed: the section stays open while Servo Control is off, and a
  field that only another control mode or guidance law uses is shown.

  While the rocket does not own `PYRO`, the pyro section says "Not set yet: the next board keeps its own channels.
  Changing one channel sets all four as shown." with one button, "Use These Pyro Settings" (`edit` with `PYRO` as
  extra), because nothing else can say "all off" for a rocket.

  Which sections show follows the boards in the rocket: when there is at least one and all are Beetles, the Beetle
  set; otherwise what the edition shows for an unknown board. Opening the screen creates and changes nothing.
- **A connected board's settings** (the dashboard's gear) edit the board's rocket, as before, once the board is
  matched (*States*). "Active rocket" there reads "Current Rocket". After an edit, when other boards fly in the
  rocket: "Saved to <rocket>. Also sent to <boards> when they next connect." With an Unassigned board it shows the
  prompt "No settings are read from or sent to this board until it is in a rocket. It keeps the ones it has now, pyro
  channels included." and, below it, what belongs to the board: Calibration, Radio, Network, Firmware. A base
  station's settings show whether or not a rocket is active.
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
  the rocket this board flies in."; under it the board: "<board name> · <label>". Its summary and guidance lines are
  about the board's own rocket, too. Before the board's identity arrives it says "Identifying board…". It
  still opens the picker. Android puts the same two lines at the top of the direct link's header ("Current Rocket:
  <name> ›", then the board, then "Network <n> · Board ID <n> · fw …").
- **A board heard through a base station.** Its section's header says, under the name, "Current Rocket: <name>" or
  "Current Rocket: Unassigned": the rocket of the one board in the registry with its network and Board ID (of two, the
  one with its name), as the pyro tiles look it up. With no such board there is no line. The base station's strip says
  the same under the board its radio follows, because the followed one has no header when it is the only one on the
  screen. It is text only: the rocket is picked on the board's page, or on the card once the board is connected
  directly.
- **Sync line:** the texts in *States*. Guidance, when the two differ: "Guidance is OFF on this board, ON in the
  rocket's settings", and the reverse. Calibration: "Save <Kind> Calibration".
- **Other wording that named the Board ID:** "Two boards may be using board ID <n>, so pyro testing is blocked.
  Disconnect, then give one a different ID in My Devices." and the pyro test screen's twin of it; "Each board (Board
  IDs 1-3) gets its own time slot…"; Android's sensor calibration: "the board's hardware ID hasn't arrived yet". The
  stored and wire names (`rocketID`, `rid`) and the "Rocket <n>" fallback names of unnamed relayed rockets are
  unchanged.

## Known limits

- **Two boards that must hold different settings in one airframe need a rocket each** (a backup computer with later
  charges, two boards mounted differently). In one rocket they share every group that applies to both.
- A value one board cannot hold (an IMU rate above its limit, say) comes back changed from that board and becomes
  the rocket's.
- What only the out computer reports (PID gains, servo pulse range, roll control, IMU rate, GNSS log) cannot be
  checked against the flight computer. An erased out computer reports its defaults for them, and they are read. When
  only one of a board's two computers was erased, the other's copy can hide it. So can it hide a write that was lost
  in the out computer's memory, when the app was closed and the board put in another rocket before it was read again.
- What the last connection left open is forgotten when the app closes. If settings still wait in the out computer then,
  and the board is put in another rocket before they are through, the board takes the old rocket's all the same: the new
  rocket's are counted a little early, and what it has not set is read from them.
- *Taken* is worked out from time: a flight computer that takes longer than 1.25 s for a command, for many in a row, can
  lose the last of them to a pulled battery after the app counted them. The pyro channels are not affected: they wait for
  the flight computer's report. (Firmware that reported how many commands it has taken would settle this.)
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
- A board heard through a base station is looked up by its network and Board ID, for its current rocket as for its pyro
  tiles. One that another phone set up with the same two as a board of this phone's shows that board's rocket, until
  this phone has connected to it once.
- From older builds: an edit waiting for a board that becomes Unassigned is lost with its record's place in the
  rocket (the record itself is kept in `Before 2026-12-22`). Servo trims 2 to 4 and fin travel that the older
  build stored without the flight computer running are factory defaults, and may be sent as the rocket's if that
  record's servo settings were changed.

## Other readers

- Recovery (voice callouts, landing predictor, Drift Cast seed and write-back, settings' recovery section): the
  active rocket. With an Unassigned board connected there is none; the saved one is back when it disconnects.
- Pre-flight: keyed by rocket id; the master editor lists rockets; the run screen uses the active rocket.
- A rocket heard through a base station: its pyro tiles and the fin test's limits use its board's rocket's settings
  only when the rocket owns `PYRO` (or `SERVO`) and the board is not owed it. Otherwise the existing "Trigger settings
  unknown. Connect to this rocket over Bluetooth once to load them." (Android "Trigger unknown" and its note).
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
case; both group comparisons cover every field; what a move does.

Older stores: one read record (its non-default groups owned, nothing owed); its queue kept; a queued factory default
is owned; two boards with the same settings (roll profiles with different waypoint ids included) both stay; different
settings: the one with a pyro channel on, else the one last seen, sets the rocket, and the other is Unassigned with
its last rocket; renaming the rocket does not change the order; a Beetle and a Mantis; a partly queued never-read
record; never-read factory defaults never supply a value; starting settings (only what differs from the defaults is
owned); a refused pyro config stays owed, and so does every other refused owned group; newest calibration, and one
tagged with another board goes to that board; a store from before rockets; a record whose rocket is not there stays in
place; the old active profile becomes its rocket; the legacy files are moved and a second load changes nothing on
disk; a rocket added by an older build later is converted, and a board it put in a converted rocket is Unassigned.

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
   control, roll profile and guidance setting.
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
    flight; a file given up on that the board still sends; boards that can't be saved; calibration pushed once per
    connection, from the board's record.
    What the last connection left open: a write acknowledged but not taken, a move, and a new connection. A rocket
    update that starts with the power off and a board that is owed something.
16. (Android) a base station active first: the flight computer that connects beside it is read and sent.
17. States and their texts, one by one; pre-flight's settings step only in `synced`.

Screens: board label and family of a registry record (base stations excluded); the My Devices row text; every form of
the move message; the scan row's label and current-rocket line; the dashboard card for an assigned, an unassigned and an
unidentified board; Rocket Settings' notes; the relay tiles for a board that is owed `PYRO`; the current-rocket line
of a board heard through a base station (in a rocket, in none, one this phone never had, two with one Board ID);
prompts asked again after a reconnect.

Tests that set `lastUsedUnitID`, `pendingGroups`, `boardReadAt` or starting settings are rewritten to the calls above.
What they assert about frames and texts stays unless this page says otherwise: a test that changes meaning says so
in its comment.

**Shared cases.** `tests_cpp/fixtures/app_behavior/rocket_settings_sync.json` holds 84 named situations as steps
(connect, a report or a telemetry frame arrives, an edit, another command, a write acknowledged or failed, time passes,
a move, a restart, an older build's files) with what each step must send, ask for, own, owe and show; its `_comment`
describes the format. Both apps play it against their real store, syncer and Bluetooth device, so the twins cannot drift
apart. The expected results were worked out by the simulation the rules were tested in, not by either app. The same
harness runs any other file in that format (environment variable `ROCKET_SETTINGS_CASES`), which is how the long random
runs are done.

`tests_cpp/fixtures/app_behavior/board_and_rocket_texts.json` holds 70 cases of the words both apps put together from a
board, a rocket and its settings (`BoardText`: the label, the row, the move message, the scan row, the dashboard card, the
notes on Rocket Settings). Both apps must build each one letter by letter.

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
9. **Beside a base station.** With the base station connected first, connect the flight computer too: it is read and sent
   as usual. Disconnect the flight computer: the base station's strip still says its current rocket.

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

### Drogue at apogee (user, 2026-11-27)

Drogues always open at apogee: there is no drogue deploy setting and no free fall. (A drogue deploy altitude with a
free fall above it was built and then dropped the same day.)

### Rocket fields

`apogeeAglFt` (default 3000), in the table above. Tolerant decode: a missing key reads as its default, and the
dropped `drogueDeployAltAglFt` key in files from in-between builds is ignored. Not copied into board settings
sets: nothing on a board reads it, and the live landing predictor uses the flight itself.

### Descent model (forward: apogee to the ground)

The original DriftCast model, unchanged:
- Apogee is straight over the pad (no weathercocking or boost drift).
- Layers 1000 ft thick from the ground up, split at the main deploy altitude.
- Drogue rate above the main deploy altitude, main rate below it.
- Drift: with the wind at the layer's middle altitude, all the way down.
- Winds: the Open-Meteo forecast at the launch site for the launch hour in UTC. When the API answers with an error,
  its `reason` is shown.

`predictLanding(launchLat, launchLon, apogee, drogueRate, mainRate, mainDeploy, launchTimeUTC)` returns the
landing point, the track (apogee first), the wind profile, distance (m) and bearing (deg) from the pad, and the
descent time (s). The descent itself is a pure function, for tests.

### Drag k is fixed (user, 2026-11-27)

There is no Drag k setting. `ballisticDragK` is removed from the rocket and from board settings sets; files that
still have the key decode with it ignored. The one remaining user, the live prediction's coast to apogee (and its
k ± 50% spread), uses a fixed k = 0.0005 1/m (`coastDragK`), right for 54 to 65 mm airframes.

### Screen

- Title **Drift Prediction**. Toolbar: Use GPS, Done.
- Map: the pad (red), the predicted landing (green flag, "Predicted Landing") and the descent track. A tap sets the
  pad. Map source menu as today. No 3D.
- **Rocket:** a picker of rockets (the last one used here, else the active one, else the first). Fields: Apogee,
  Drogue Rate, Main Deploy, Main Rate. Edits save to the rocket. With no rockets the fields stand alone, unsaved,
  with the line "Add a rocket to save these."
- **Launch:** latitude and longitude (from GPS on open), date and time (default: the next whole hour). Caption:
  "Forecast winds, up to 16 days ahead."
- **Predict** button.
- **Landing:** position, distance from the pad, bearing (degrees and 16-point compass, e.g. "62° ENE"), descent
  time, winds for (the forecast hour, UTC), ground elevation. Then the wind table.

### Rocket page and board settings

Recovery, in this order: Apogee, Drogue Rate, Main Deploy, Main Rate. Footer: "For landing predictions; kept in
the app."

### Tests (both platforms)

The forward track equals the old one (drogue rate above the main deploy, main rate below); with a uniform wind the
drift is wind speed times descent time; an old rocket file decodes with the defaults and a file with the dropped
drogue key still decodes; duplicating a rocket copies the apogee; the bearing compass labels; a rocket and a
settings file with `ballisticDragK` still decode; the live coast uses k = 0.0005.
