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
| `drogueRateFps`, `mainRateFps`, `mainDeployAltAglFt` | Float | Recovery. App-only, never sent to a board. Moved here from the profile. (`ballisticDragK` was dropped 2026-11-27; see Drift Prediction.) |
| `apogeeAglFt` | Double, default 3000 | Expected apogee, ft AGL. Drift Prediction input (see below). App-only. |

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
  page and from the connected dashboard's rocket button. **With a board connected directly it is only a picker**
  (user, 2026-12-05: "just let me pick the rocket I want to fly this board in this time. calibration and other
  settings can be done once it is picked"): "Choose Rocket", the rockets with a check on the board's, New Rocket
  and Edit Rockets (which opens the list). Tapping another rocket asks "Fly <board> in <rocket>?" in Move here's
  words, moves the board and goes back. The sync section (status, created note, calibration advisories,
  unverified groups) is at the top of the board's Settings (iOS: the General tab). **Send all** shows only beside
  the unverified groups and only with the flight computer up (user, 2026-12-05: "can we only have it appear when
  needed?"): connect reads the board, edits send as made, offline edits send on connect and a move sends the
  rocket's set, so a setting the app can't check is all that is left for it.
- **Rocket:** name and notes; Recovery (apogee, descent rates, main deploy altitude; see Drift Prediction); Pre-flight checklist (opens
  the rocket's checklist); **Boards:** each board in the rocket with its type, "Flying in this rocket" or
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
- Pre-flight: keyed by rocket id; the master editor lists rockets; a rocket's checklist reads the link that
  speaks for that rocket, never the active rocket ("Whose telemetry" below).
- Saved flights: `rocket_profile` (JSON key unchanged) now holds the board's current rocket's name.
- Docs: `docs/design-language.md`'s "one settings screen per connected device" rule is replaced by this page.

## Tests (both platforms)

Store: migration (bound, unbound, two claimants, idempotent), add/move/remove board, starting settings consumed
once, delete cascades, `updateOffline` marks only changed groups, group compare/copy covers every field. Syncer:
board with no rocket waits; first connect reads; pending groups sent and kept against the readback; protected
groups survive late adopts; moving while attached re-binds.

## Pre-flight checklists: the Step Menu (user, 2026-11-27; revised the same day; one screen, runs and headings 2026-12-23)

The front page's **Preflight Checklist** page has two parts:

- **Step Menu** (was "Master Checklist"). Under its header, in small type: "Steps available for use on any
  checklist. Add and reorganize steps here for inclusion on rocket specific checklists. Steps marked “auto” are
  verified by the app. A heading groups the steps under it." The user adds (custom step, heading, or one of the
  auto checks, each auto kind once), edits (tap), removes (with a confirm: it leaves every rocket's checklist
  too) and reorders steps by **holding and dragging** a step (no arrows).
- **Rockets**, with "Each rocket’s checklist: tick it through, or tap Edit to assign and order its steps." in
  small type under the header: each rocket's checklist, also reachable from the rocket's own page.

A **rocket's checklist** is an ordered list of steps **assigned from the Step Menu**. A step's text is the same
on every rocket using it: an edit, made in the Step Menu or from a rocket's checklist, shows on all of them.

### One screen per rocket (user, 2026-12-23)

A rocket's checklist is one screen (iOS `PreflightChecklistView`, Android `PreflightChecklistScreen`), opened
from the rocket's page, the Preflight Checklist page's Rockets list and the dashboard's advisory line, **with or
without a board connected**: the prep-table steps are ticked before the rocket is powered. (Before: an editor on
the rocket's page, and a run screen that only a connected board's dashboard could open.)

- **Running** (how it opens): the rocket's name, progress ("3 of 12 steps done"), when the run started or flew,
  then the steps under their headings. A manual step is ticked by tapping it and shows the time it was ticked.
  An auto step can't be tapped. **Reset** and **Edit** are in the top bar.
- **Edit**: the same list in run order (drag to reorder, remove to take a step off this rocket only, tap a step
  to change its text); **New Step** (custom step, heading, or an auto check the Step Menu doesn't have yet: made
  here, it joins the Step Menu and the end of this rocket's list); **Add from Step Menu** (the steps not on this
  rocket, each with an add button); and **Copy Another Rocket's Checklist** (this rocket gets the other's steps
  in its order; it asks first when this rocket already has steps). Done returns to running. On Android, Back
  leaves Edit before it leaves the screen.

The auto steps read **the one connected link that speaks for this rocket**, whichever screen the checklist was
opened from; with none, the screen shows what the run holds. See "Whose telemetry" below.

**Duplicating a rocket** copies its checklist: steps and order, no ticks.

### A checklist's run (user, 2026-12-23)

A rocket's ticks are its **run**. **Only Reset clears a run, and only the user resets** (the confirm: "Starts a
new flight: every tick comes off, the ones you made and the ones the app verified. Nothing else resets this
list."). No timer, liftoff, landing, lost link or app restart takes a tick off.

- **Manual steps** hold their tick and its time (`checked`).
- **Auto steps are held too** (user: "Hold, flag real problems"). The first time the app sees one good, the run
  records it with the time (`verified`), and from then it stays ticked. Not being able to look takes nothing
  off: no link, no telemetry yet, settings not read back, a base-station link that can't check it. The row then
  reads "Verified 10:42 AM · Not connected".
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
  reads "Rocket power is off". "Powered on & connected" is not met by an out computer alone;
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
- a base station's last frame when it names another rocket than the one being followed, and its frame more
  than 3 s after the rocket's last LoRa frame. The 3 s rule is the pyro gates' rule, not the dashboard's: where
  pad frames are spaced out to keep within an airtime limit (India, China, Israel: 32 to 81 s apart), the
  dashboard shows the rocket as live between frames and the checklist judges only for the few seconds after
  each one.

None of them is a liftoff either (`showsFlight`).

**Two steps are not read from the frame.** "Rocket settings confirmed" reads the settings sync, and on a direct
link "LoRa region set" reads the settings the rocket sent back. Both answer before the first frame and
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
  not good, and the list is then frozen with it;
- a send put right while no frame is in hand (telemetry held back by a file download) shows good at once but
  is written with the next pad frame; if the link drops first the row reads "Not good when last seen. Was good
  10:42 AM" until the rocket is read again.

Android only: a session marks telemetry as received a moment before it publishes its first frame, and a screen
collects the two apart. `preflightFrame` therefore never counts the frame a session starts with as heard.

**Pyro continuity** is read the way the pyro cards read it, on either link: the measured bits in the health
word, which do ride LoRa. A channel nobody has tested is "Ch 2 not tested" (`waiting`), not open; only a
measured open takes a tick off, and it is read from set bits alone, so a cut frame cannot invent one.

**A step the link can't check** (`cannotCheck`: "Rocket settings confirmed" and "Pyro channels armed" over a
base station, whose LoRa link carries neither) reads "Can't be checked over a base station". It counts as done
when the run holds nothing for it, never takes a tick off, and never hides a lapse.

**A step that does not apply or can't be checked** (no pyro channels enabled, no camera on this board, a base
station that cannot check it) is recorded in the run with its reason (`notApplicable`), so it still counts with
the link gone and in a list that has flown. The record is dropped as soon as it is out of date: the rocket
reports the step as not met, or a link that can check the step waits on it (a pyro channel enabled since and
not tested yet; a direct link where there was a base station). The row then reads what it is waiting for and
no longer counts. The LoRa region is the exception, since its wait comes before the rocket's settings are
read. Reset clears the record too, and is offered when it is all the run holds. Not applying beats a lapse: a
channel turned off is no longer a problem.

**A step that came off** reads what is wrong while the rocket says so ("Not logging. Was good 10:42 AM."). On a
look that can't judge it (no link, waiting, a base station that can't check it) it reads "Not good when last
seen. Was good 10:42 AM."

#### Whose telemetry (2026-12-23)

The run is per rocket, so every screen first asks which rocket a link speaks for (iOS
`RocketProfileStore.flownRocket(by:in:)`, Android `flownRocket`). It is **never "the active rocket"**, which is
only the last board settings were bound to.

| The link | Speaks for |
|---|---|
| A board connected directly | the rocket the board-to-rocket map puts it in |
| A base station | the rocket of the board it is following, once that rocket has been heard on this connection. The board is found in My Devices by the unit ID the base station relays for it (`"rui"`, "The board the base station names" below); without one, by network and rocket number (and the relayed name when two boards share a number) |
| Identity not read yet, a board in no rocket, a base station following nothing or a board My Devices can't name | none |
| A base station that names a board My Devices does not have (the relayed unit ID is none of its boards': another flyer's rocket on the same network and number, or a board this phone has never connected to) | none, whatever board My Devices has on that number |
| A base station following a rocket number that two boards in My Devices are on, when nothing picks one: it relays unit IDs and has none for the number right now; or it relays none and the relayed name picks neither (neither has it, or both do: two boards set up with Skip are both "TinkerRocket" on network 0, rocket 1; or none has been relayed yet on this connection) | none |
| A base station following a rocket number that two rockets in range seem to share (the frame's `"dup"` flag, or the relayed name alternating) | none: it folds both into one, so a frame may be the other rocket's or a blend. The pyro commands refuse on the same flag |
| The Virtual Rocket (Android: the demo fleet) | none: its scripted flights carry no "simulated" flag and its numbers can match a real board's |

The map is the only authority: settings a board once flew with do not put it in a rocket.

In those last three base-station rows a base station is connected and following the rocket, yet no link reads
it, so the rows say "Not connected". The screens say why. All go by the boards My Devices has on the followed
number, never by the relayed name or ID alone (iOS `BLEFleet.checklistPause` and `checklistCannotTell`, Android
`checklistPause` and `checklistCannotTell`):

- **A rocket number that looks shared.** Every rocket with a board on the number reads in its checklist's
  header, in orange, "Auto steps are paused over the base station: two rockets may be using rocket ID 1.
  Connect to this rocket directly, or give one a different ID in My Devices." Nothing is read or recorded
  meanwhile; hand ticks work.
  - With **one** of this phone's boards on the number, the link still names its rocket (iOS
    `rocketNamed(by:in:)`, Android `rocketNamed`), so the dashboard keeps the "Preflight n/m" line, on what the
    run holds, and the checklist opens from it. It goes by the number alone there, not by the relayed unit ID:
    on a shared number that alternates with the two rockets' beacons, and the line would come and go.
  - With **two or more** on it (the usual way a person's own number gets flagged: both switched on), the link
    names none: the relayed name alternates between them about once a second, and a line that went by it
    flipped between two rockets' checklists. The dashboard's slot then reads "Two rockets may be using rocket
    ID 1, so the base station can't tell which of your boards this is. Open the checklist from the rocket's
    page, or give one a different ID in My Devices." It speaks of the missing line, not of auto steps: those
    lists may have none, or be flown already.
- **Two boards the base station can't tell apart** (no flag). There is no rocket to show a line for, so the
  dashboard's slot itself reads "The base station can't tell which of your boards on rocket ID 1 this is, so no
  checklist is read. Connect to the rocket directly, or give one a different ID or name in My Devices." Before
  any name has been relayed on this connection (the roster starts empty each time, and a full frame can leave
  the name out) it reads "The base station hasn't said yet which of your boards on rocket ID 1 this is, so no
  checklist is read. Connect to the rocket directly to read it now." A base station that relays unit IDs shows
  that second sentence while it has none for the number (`"rui":""`), whatever name it relays. Each of those
  rockets' checklists shows the same sentence in its header when opened another way.
- **A board that is not in My Devices** (the relayed unit ID is none of this phone's boards'). The slot, and
  the header of every rocket with a board on that number, read "The base station is hearing a board on rocket
  ID 1 that is not in My Devices, so no checklist is read. Connect to your rocket directly, or give it a
  different ID in My Devices." One board on the number is enough for it. With none of this phone's boards on
  the number nothing is said: nobody's checklist is missing a line.

The dashboard's slot shows a sentence only where a checklist line is missing: one of the boards is in a rocket
that has a checklist. A base station that is not connected explains nothing.

A frozen run's header shows no such line, and neither does a list with no auto step: nothing in them is
paused. A change made in My Devices reaches a board the next time it connects by Bluetooth, and the checklist
goes by what the board last reported, so the sentence can outlast the edit until then; connecting to the rocket
directly always reads it.

The relayed name is the last one the base station heard for the number. From a base station or a rocket that
sends no unit ID, for the first seconds after one of two such boards is switched off and the other on, it is
still the first board's, so the second rocket's first frames are read as the first rocket's (as they are by the
dashboard, the pyro cards and, on iOS, the relayed servo test's fin limits, which pick by the same name). See
"Not covered".

##### The board the base station names (2026-12-24)

A rocket's name beacon now carries the board's **unit ID** behind the name (the four bytes My Devices keys the
board by: `"uid"` in the identity readback), and the base station relays it with every frame of that rocket
number as `"rui"`, in Tier 1 right after `"rid"` and `"dup"`, where the name (`"run"`, the tail of Tier 3) is
left out of a full frame. The telemetry frames and the LoRa protocol version (7) are unchanged; the beacon
format is in docs/architecture/base-station.md, "Receiving". Both apps go by it before the number and the name
(iOS `KnownDeviceStore.rocket(networkID:rocketID:name:relayedID:)`, Android `KnownDeviceStore.rocketIn`):

| The frame says | The base station means | The board is |
|---|---|---|
| `"rui":"a1b2c3d4"` | a beacon with that ID was heard on this contact, and nothing since says the board changed | the board with that unit ID, whatever network, number or name My Devices last read from it; none when My Devices has no such board |
| `"rui":""` | it cannot say right now: no beacon yet since it took the number up (a name remembered across its restart is no beacon), or the rocket's frame counter started over since the last one (the board restarted, or another was switched on in its place) | the one board on the number, as before; with two, none. The name is not asked: it is the last board's |
| no `"rui"` | the last beacon carried no ID (rocket firmware from before this), or the base station's firmware is from before this | by number, and by the relayed name when two boards share it, as before |

The value is the last frame's, never held over (iOS `RemoteRocket.relayedUnitID`, Android
`RelayedRocket.relayedUnitId`): `""` is the base station taking its word back. The same lookup picks the
relayed rocket's settings (pyro cards, the relayed servo test's fin limits), its calibration line and its
board and firmware line.

The base station's own check for two rockets on one number (`"dup"`) compares the same IDs, beacon with beacon
(`bs_board_id.h`, `bs_dup_detect.h`): two boards with one name are flagged where their names never differed,
and one board renamed is not a change.

Old and new together, in any order of flashing:

| Rocket | Base station | App | |
|---|---|---|---|
| old | old | new | no `"rui"`: by number and name, as before |
| new | old | any | the base station reads the name it always did (the ID sits behind a NUL, where every build stops reading) and relays no ID; the beacon is 6 bytes longer (50 to 56 ms at SF8/BW250 for a 12-character name) |
| old | new | new | `"rui":""` until the first beacon of a contact, then no `"rui"`: by number and name |
| new | new | old | the app ignores `"rui"`; a full relayed frame carries two fewer Tier 3 diagnostics (`"fdr"` and `"hx"` on the pad, `"wrk"` and `"frx"` in flight) |
| new | new | new | by unit ID |

The 17 bytes come out of Tier 3 at MTU 512 (the flag stays `"tr":2`). At MTU 185 a relayed frame with a fix
already cut Tier 1, and now cuts it one or two fields earlier (`"vu"` on the pad, `"ve"` in flight).

**One link per rocket.** Of the connected links that speak for a rocket, the checklist reads and records through
one (iOS `BLEFleet.link(flying:in:)`, Android `rememberLinkFlying`): the rocket's own board before a base
station following it, and the first connected of several. So the rocket's page, the Preflight Checklist page
and every dashboard section show the same reading, and two sections cannot write a run against each other. A
rocket with several boards is judged by the first one connected.

The dashboard's advisory line shows the checklist of the rocket **its own link** names, and nothing when that
is none (apart from the sentence above). The checklist it opens is fixed on that rocket: a base station moving
on to another rocket does not change the list on screen.

"Rocket settings confirmed" reads the syncer's state only on the board the syncer is bound to; on any other
direct link it waits ("Rocket settings not read yet"). iOS binds the first directly connected rocket; Android
binds the active device, which a rocket's board becomes when its checklist or any tool is opened from its
dashboard section.

**What the board has** (a camera port) is the board's own word on its link. Through a base station it is the
followed board's family as it last reported over Bluetooth (My Devices: `fcBoard`, `ocBoard`, firmware
suffix), never the base station's own. So a Beetle's "Camera recording" step reads "No camera on this board" on
both links.

Not covered, all through a base station. The unit ID comes from the rocket's beacons only (the telemetry
frames have no room for it without a new LoRa protocol version, which a base station already flashed would not
hear), so it is as fresh as the last beacon: every 2 s on the ground, none in flight and none while the
rocket's hop schedule runs.

Closed where the rocket and the base station both send the ID (2026-12-24), once a beacon has been heard:

- Two boards with one name on one rocket number (two boards set up with Skip) could not be told apart at all.
  They are now.
- A board renumbered from another phone was read as the board My Devices still had on its old number. It is
  now found by its ID, whatever number My Devices holds.
- Another flyer's rocket with the same network and rocket number as one of this phone's boards was read as this
  phone's rocket. Its ID is in nobody's My Devices here, so it is read as nobody's, and the screens say so.
- A base station whose network is changed while it follows a rocket: its last frame from the old network (about
  3 s) was read as the rocket with the same number on the new one. That frame now names its own board.

Narrowed:

- Two of this phone's boards on one rocket number, flown one at a time. The second board's frame counter
  starts at 0, the base station sees it start over and says `"rui":""` until that board's first beacon, so its
  first frames are read as nobody's (the checklist says the base station hasn't said yet) and no longer as the
  first rocket's. It misses only when the second board's count is one the first could have reached by then: in
  practice, when the first had been on for less time than the second by its first heard frame. Then, as
  before, the frames up to the next beacon (2 s; longer where pad frames are spaced out) are read as the first
  rocket's. No flag follows, since only one board is on the air.
- The same two boards both switched on: until the base station raises the flag (a few seconds: it needs the
  beacon's ID to change twice, or three sequence gaps), a frame is read as the board of the last beacon heard,
  so a tick can be put on or taken off the other's run. Two counters that differ make most frames in between
  read `"rui":""`, which is read as nobody's; a frame that happens to continue the count is not caught. Two
  boards with one name now raise the flag as well. The flag then pauses reading, and what was written stays
  until the rocket is read again.

Still open:

- Before the first beacon of a contact (`"rui":""`) one board on the number is still read by the number alone.
  So another flyer's rocket on that number is read as this phone's until its beacon is heard: about 2 s on the
  ground, and for as long as it flies or hops when the base station first hears it then (switched on late, or
  restarted).
- The same start, with two of this phone's boards on the number: neither is read until the rocket is back in a
  state where it beacons, where the name used to pick one from the first named frame on.
- A rocket whose firmware sends no ID (and any base station from before this): every limit of the old list
  stands as it was, since the number and the name are all there is.
- A frame between two beacons is the board of the last beacon, not its own: the base station cannot tell one
  frame's sender from the next.

What the app can see of an auto step right now is `PreflightAutoStatus`: `satisfied`, `pending` (the rocket
reports it bad; also a failed sync and a guidance mismatch), `waiting` (the app can't judge), `notApplicable`
or `cannotCheck` (this link never carries it).
`PreflightChecklist.autoState` joins it with the run's record into what the row shows: `good`, `held`, `lapsed`,
`pending` or `notApplicable`; `good`, `held` and `notApplicable` count as done. `PreflightChecklist.observe`
returns what one look at the live rocket adds to the record (newly good, newly bad, does not apply, applies
after all, liftoff) and `PreflightStore.record` writes it. It is empty on nearly every frame, so the file is written only when
something changed. The checklist screen and the dashboard's advisory line both record, so the record keeps up
while either is on screen.

Taking a step off a rocket's list, or out of the Step Menu, drops its tick and its `verified`, `lapsed` or
`notApplicable` entry.

### Headings (user, 2026-12-23)

A **heading** (`PreflightItemKind.heading`, JSON `"heading"`) is made in the Step Menu, or with a rocket's New
Step, and dragged into place like a step. On a rocket's checklist it titles the steps under it, up to the next
heading, with their count ("Prep table 2/5"). It can't be ticked and doesn't count toward progress; a rocket
with only headings has no checklist as far as the dashboard's line goes. Steps above the first heading come
first, under none. An app from before headings reads one as a manual step.

### Model

`PreflightRocketConfig.assignedIds` (ordered UUIDs of Step Menu steps; JSON key `assignedIds`) is the rocket's
checklist. Ids no longer in the menu are skipped. **A rocket with no `assignedIds` (no config, or checked state
only) has no steps**: a new rocket starts empty. `PreflightMaster.stepMenuMigrated` (JSON key, bool, default
false) records that the one-time migration below ran; before it has, an untouched rocket still reads as the
whole menu and an old-shape config the old way.

Removing a step from the Step Menu removes it from every rocket's `assignedIds` and run.

`hasRunState` (Reset is offered) is true when any of these holds an entry. The run is five fields of `PreflightRocketConfig`: `checked` (step id → when ticked by hand), `verified` (auto
step id → when first seen good), `lapsed` (auto step id → when it had last been good), `notApplicable` (auto
step id → why it does not apply; a step is in at most one of the three) and `launchedAt` (absent until
liftoff). The JSON keys have the same names, with dates in seconds since 2001 as elsewhere in the file. A file
from before them reads as nothing recorded, and a malformed `notApplicable` entry is skipped, not fatal.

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

The run: a step seen good is recorded once and kept across launches of the app until Reset; a lost link takes
nothing off; the rocket reporting it bad on the pad moves it to lapsed; from liftoff nothing changes; a reset
while the rocket still says LANDED is not frozen; an empty observation writes nothing; taking a step off a
rocket drops what the app saw of it. Headings: not counted, not auto, split the list into sections, don't use
up an auto check. A step made on a rocket joins the menu and that rocket only. Copying a checklist takes steps
and order, not ticks. A file from before the run record reads as nothing recorded.

The rocket's word: for a step read from the frame, a stale, syncing, powered-off or half-heard frame ticks
nothing, takes nothing off and is no liftoff; the two settings steps are ticked only with a live pad or
power-off frame in hand, come off without one, and go back on only with one (a step off at liftoff is not put
back by the reconnect beside the landed rocket); a cut-short frame is judged key by key (an older base station's frames tick, lapse and show
liftoff; a flag whose key did not fit does neither); a flight state that cannot say "simulated" judges
nothing; pyro steps over a base station (armed can't be checked, continuity from the health word, untested is
not open); a step that does not apply is kept, and dropped when it applies after all or a link that can check
it waits; a lapse stands over a link that can't check. Whose telemetry (iOS `PreflightLinkTests`, Android
`RocketFlownByTest` and `PreflightLinkScreenTest`): a board speaks for the rocket it is in and never for the
active one; no identity, no rocket, a shared rocket number or the Virtual Rocket speak for none; the relayed
name picks between two boards on a number, and with none that picks (or none relayed yet) the screens say
why; the relayed unit ID comes before both (two boards with one name are told apart, a board renumbered
elsewhere is found, a board My Devices does not have is read as nobody's and the screens say so, `""` reads
one board on the number and neither of two, a frame without it falls back to the name, and a shared number
reads none whatever ID is relayed; also iOS `MultiRocketRegistryTests`, `TelemetryDataTests`, Android
`BoardCalibrationTest`, `RocketsAndDevicesTest`, `TelemetryDataTest`, `DeviceSessionTest`; host
`test_bs_board_id`, `test_rocket_computer_types` `LoraBeaconUid.*`, `test_telemetry_json_packer`); a shared number names its rocket only when one board is on it, and when two are both checklists and the
dashboard's slot hold their sentence whatever name is relayed; the dashboard's slot is empty where no checklist is missing; a base
station speaks for the rocket it follows once heard, and its frame is read only when it names that rocket and
is fresh; the rocket's own board is read before a base station; a quiet direct link's last frame is not live;
the syncer's state is read only on its own board; a followed Beetle has no camera; the dashboard's checklist
stays on the rocket it opened on.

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
