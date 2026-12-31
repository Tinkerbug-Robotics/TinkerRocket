# iOS App

The app is the ground crew's interface to everything else. It connects over Bluetooth
to a rocket on the pad or to a Base Station on the field, shows live telemetry, holds
the settings each airframe flies with, downloads flight logs, calls out altitude and
apogee aloud during flight, and points you at where the rocket came down.

> **New here?** Read [Overview](README.md) first. The three firmware pages —
> [Flight Computer](flight-computer.md), [Out Computer](out-computer.md),
> [Base Station](base-station.md) — cover what is on the other end of the link.

---

## Settings belong to the rocket

This is the design decision everything else follows from, and it has changed direction twice — which is worth
knowing, because the code still carries the issue numbers.

**A rocket (an airframe) has one set of settings, and a board (a physical flight computer, a Beetle or a Mantis)
flies in one rocket at a time.** `RocketProfile` is the rocket's settings — gains, servo biases, roll profile, camera,
pyro, IMU and GNSS logging. `BoardRecord` is the board: which rocket it is in, what it is still owed, and its
calibrations. A rocket *owns* a group of settings once a person set it or a board vouched for it. When a board
connects, the app sends it the groups its rocket owns and the board is not known to hold, and reads it for the rest,
which become the rocket's. A board in no rocket is neither read nor sent. The rules, and what goes wrong without each
of them, are in [Rockets and devices](../plans/rockets-and-devices.md).

Originally (#132) the app pushed the whole active profile on connect, so the rocket flew the phone's settings whatever
was in its NVS. That aimed at a real failure — swapping the flight computer between airframes and flying the previous
airframe's tuning — but it created a worse one (#915): connecting to *check telemetry* while the phone held a
different airframe's profile silently reconfigured the vehicle. After that the board won at every connect, and each
board kept a set of its own inside each rocket, so one airframe had as many settings as boards that had flown in it.
Since 2026-12-22 they are the rocket's. #915 stays closed: a board is only ever sent the settings of the rocket the
user put it in, and never a value nobody chose.

What follows from it:

- **Connecting is not a command.** A board that is owed nothing is read, not written.
- **A setting counts as sent when the flight computer has it, not when Bluetooth says so.** The out computer
  acknowledges a write at once and hands it on about a second later, out of memory that a pulled battery empties. A
  board stays owed a setting until the flight computer has had time to take it; for the pyro channels, until it
  reports them itself.
- **An edit made with nothing connected waits.** It is owed to every board in the rocket, and goes out the next time
  each one is connected with its flight computer running.
- **What the app can verify is firmware-dependent.** *(Corrected 2026-09-12, #1101.)* Since `dd659b6` the readback
  carries the servo, flight stabilization and roll groups, so nothing is unreported by current firmware.
  `RocketConfig.unreportedGroups` computes the list from whichever optional groups came back nil, so an older board
  still names what its firmware omits, and those fields are labelled unverifiable rather than quietly presented as
  confirmed.

## At a glance

| | |
|---|---|
| **Platform** | SwiftUI, iOS |
| **Entry point** | [`TinkerRocketAppApp.swift`](../../TinkerRocketApp/TinkerRocketApp/TinkerRocketAppApp.swift) — onboarding on first launch, then the dashboard |
| **Source** | ~29,900 lines across 76 Swift files |
| **Navigation** | [module map](generated/ios-app-map.md) — every file, what it declares, and its sections |
| **Transport** | BLE GATT: one service, four characteristics |
| **Telemetry** | JSON over notify |
| **Persistence** | in Application Support: one JSON file per rocket, one per rocket's settings, one for all boards; CSV cache in Documents |
| **Tests** | 467, across 47 test files |

Unlike the firmware, this codebase is not a monolith — the files are the structure, and
they already carry Swift's `// MARK: -` markers. The module map is generated from those
and from the type declarations, so nothing in the Swift sources needed changing to
produce it.

## The object graph

```mermaid
flowchart TB
    FLEET["<b>BLEFleet</b><br/>owns CBCentralManager<br/>scanning, connection routing"]
    DEV1["<b>BLEDevice</b> (rocket)<br/>CBPeripheralDelegate"]
    DEV2["<b>BLEDevice</b> (base station)"]
    REM["<b>RemoteRocket</b><br/>seen via LoRa relay"]
    ROSTER["<b>RocketRoster</b><br/>RocketSubject per logical rocket<br/>merged across links"]
    STORE["<b>RocketProfileStore</b><br/>rockets, their settings,<br/>which rocket each board is in"]
    SYNC["<b>ActiveRocketSyncer</b><br/>reads a board into its rocket,<br/>sends it what it is owed"]
    VIEW["Dashboard and views"]

    FLEET --> DEV1
    FLEET --> DEV2
    DEV2 --> REM
    DEV1 --> ROSTER
    REM --> ROSTER
    ROSTER --> VIEW
    STORE --> SYNC
    SYNC --> DEV1
```

**`BLEFleet`** owns the single `CBCentralManager` and routes connection events to
individual devices. **`BLEDevice`** is one connected peripheral — rocket or Base Station
— and implements `CBPeripheralDelegate`. **`RemoteRocket`** is a rocket the app has
never talked to directly, seen only through a Base Station's LoRa relay.

**`RocketRoster`** sits on top and answers the question the user actually has: *what
rockets can I reach right now?* A `RocketSubject` is one logical rocket merged across
every link that currently reaches it — a direct BLE connection, one or more relaying
Base Stations, or both at once. The roster holds references rather than copies, so views
observe the leaf objects for per-frame updates and only re-derive the roster when the
set of links changes.

**Rocket identity is the pair `(networkID, rocketID)`.** Rocket IDs are unique only
within a network, so two Base Station/rocket pairs on different networks may legitimately
use the same rocket ID. Every per-rocket cache and selection keys on the pair.

## Two ways to reach a rocket

| | Direct BLE | Via Base Station |
|---|---|---|
| Connected to | the rocket's Out Computer | a Base Station on the field |
| Range | metres — on the pad | kilometres — in flight |
| Telemetry | richer, full field set | trimmed to fit the LoRa frame and BLE MTU |
| Commands | sent straight to the device | wrapped in a relay command, forwarded over LoRa |

The app does not make you choose. A rocket reachable both ways appears once in the
roster, with the links merged behind it.

## Transport

One GATT service with four characteristics:

| Characteristic | Carries |
|---|---|
| Telemetry | JSON notifications — live state, and config readback (`"type":"config"`) |
| Command | command byte plus payload, app → device |
| File ops | listings, delete, download requests |
| File transfer | binary chunks with a 7-byte header |

Telemetry and config both arrive as JSON on the same characteristic, distinguished by a
`type` field. Field names are heavily abbreviated (`sb1`, `kp`, `rdly`) because the frame
is budgeted against the negotiated BLE MTU.

A board with an owner (#2157) answers only once this phone has proved the owner's code, which
`BLEFleetOwner` does when the board says hello on file ops. Until then
`BLEDevice.sendRawCommand` drops every other command, and `startAfterProof` sends again what a
connection starts with. A new command that is sent once per connection belongs there, too.
The codes are in the Keychain (`OwnerCodeStore`), never in a log or an export.

That budget matters for reading the UI correctly: when a worst-case frame does not fit,
the firmware drops low-priority tail fields and sets `"tr"`: `1` when a Tier 1 field
(state, flags, position, altitude, battery) was among them, `2` when Tier 1 arrived whole.
The app decodes any non-zero value as `fields_trimmed` and `1` (or older firmware, which
sends only `1`) as `tier1_trimmed`; the dashboard's "Blanks are not sensor failures" line
follows `tier1_trimmed` alone — see Gotchas.

## Flight logs

Downloads come over the file-transfer characteristic as offset-tagged binary chunks,
which the app reassembles, parses with `MessageParser`, converts to engineering units
with `SensorConverter`, and writes out as CSV through `CSVGenerator`. `FileCache` keeps
the results in Documents so a flight can be reopened, charted, and shared without
re-downloading it.

A board lists and sends its flights only while its flight computer is on. What the Files
page says of that, of a download on its way or failed, and before a delete is in `FilesText`,
with cases shared with Android (`files_text.json`). Why a download failed is kept by the
flight's name in `DownloadFailures`, apart from `BLEDevice`, which goes when the link drops.

On the way, a file sits in the temporary folder, where every download, conversion and
share has a folder of its own (`TemporaryFlightFiles`). Saving moves it from there, and the
copies a share sheet hands out go when the sheet closes (those of an AirDrop stay: it may
still be sending). At its start the app removes what earlier launches left, but only a file
whose exact bytes are among the saved ones, or an unfinished CSV of a saved flight. Anything
else may be the only copy of a flight, and stays.

Beside each flight's CSV is a summary (`.json`): max altitude and speed, and since 2026-12-28
max acceleration, descent rates, flight time, landing position and pyro times
(`FlightNumbers`, by the flight report's rules), with the settings it flew with and where it
came from. The altitude leaves out the pressure pulse of each deployment charge (`BaroApogee`),
also of a motor's own, which only shows in the accelerometer (`MotorEjection`). What a log
can't give is left out. `summary_version` says how much of this a file has: opening the page of
a flight with an older one works the numbers out again from the saved log and leaves the CSV
alone (`FileCache.refreshSummary`). A base station's log has a summary too, with one entry for
each flight heard in it (`RadioFlights`). `FlightFigures` reads both, and what the
app says of them is in `SavedFlightText`. Android writes and reads the same files.

### One flight, both logs (#2210)

A flight leaves two logs: the rocket's own, and the base station's log of what it heard. In
Saved Flights they are one entry. The base station's log is on the flight's page, under
"Base Station Log", and is shared and deleted with the flight. A log with no flight of a rocket
on the phone stays an entry of its own.

A log that heard several rockets has one CSV per rocket beside the whole one. Each rocket's goes
with that rocket's flight: the flight's page opens it, and it is shared and deleted with the
flight. The log itself is on every one of those flights and is deleted with the last of them. A
rocket in it with no flight on the phone keeps its CSV as an entry of its own, and the log stays
on the phone for as long as there is one (`CachedFlight.goes(with:)`).

**What makes two logs one flight** is worked out from the two summary files each time the list
is read (`FileCache.putLogsOnFlights`, by the rules of `FlightPairing`), and is not stored. So
flights and logs that were on the phone before are put together too, in whatever order they
arrive, and a log taken off the phone leaves nothing behind. The rules, in order:

1. Another Board ID, or another network where both logs know theirs: not the same flight.
2. **The frames.** The rocket's log has every radio frame it sent (`0xF1`) and the base
   station's every frame it heard. Each summary keeps a mark (CRC-32) of every frame sent or
   heard in the air, up to 5000 (`FlightRadio`, `RadioFrames`). Three marks in common: the same
   flight. Twenty or more on each side and none in common: not the same, unless a summary is
   full, since the marks it left out may be the ones in common.
3. The time. A rocket names its flight at the landing, and a base station's log says when it
   heard the flight. A flight that ended before the log heard it, or long after, is not in it.
4. The highest altitude, where they differ by more than 30 m and by more than 35 %.
5. Where it came down, where both saw the landing and they are more than 1 km apart.
6. **The flight ID**, where both have one: the same ID with nothing above against it is the
   same flight, another ID is not.
7. With no ID and no frames to go by (logs from before #2210), the time alone, and only where
   no other flight on the phone fits the same part of the log.

A log that has a flight's ID and Board ID and was still not put with it is named on the flight's
page with the reason and "Add Anyway". "Add a Base Station Log" and "Remove from This Flight"
are always there, and only what is decided by hand is stored, in the flight's summary
(`base_logs`, `FileCache.setBaseLog`). It outlives a new download and a summary that is read
again: both take what the file says at the moment they write, since reading a rocket's log
takes seconds and a log may be taken off meanwhile. A base station's log that an old base station kept as text has no summary, and can only
be added by hand.

`summary_version` is 4. A flight's summary has `radio` (network, Board ID, the flight IDs and
the marks), `source.network_id` and `source.flight_id`; each flight in a base station log's
summary has `network_id`, `flight_ids`, `frames`, and `from_s`, `to_s` and `landed` (when it was
heard, in seconds from the start of the log). A base station log's older summary is written
again when Saved Flights opens, a flight's when its page opens. Android writes and reads the
same files and plays the same cases (`tests_cpp/fixtures/app_behavior/flight_pairing.json`).

**One download for both** (`JointDownload`, `BaseLogFetch`). With a rocket and a base station
both connected, Download on a rocket's flight first asks the base station for its list and gets
the log that was open when the rocket landed: the newest one begun no later than 2 minutes after
the time in the flight's name and no earlier than 12 hours before it. That takes seconds. Then
the flight comes, which takes minutes. The page says so before, and to keep the phone near both.
With no such log, a base station that is busy or does not answer within 5 seconds, or a flight
whose name has no time, the flight comes anyway and its row says what happened. A base station
on another network is not asked. With only one of the two connected, that one is downloaded, and
the two are put together when the other is. Shared cases: `joint_download.json`.

**One flight file** (`FlightFile`, #2210). Sharing a rocket's flight sends one file,
`flight_….trflight`: the log, its summary and the logs of the base stations on the flight, with a
manifest that says which is which, whose flight it is on the radio, and how each log came to be
on it (`CachedFlight.flightFile`). The analysis page takes it as it is. The format and why its
bytes are the same on both phones are in [protocols.md](protocols.md), "One flight file".

- `ShareHelper.share(flights:)` writes the file into the share's own temporary folder, one log
  at a time through the file system, so a long flight's log is never held in memory. A flight
  file left there by an AirDrop goes at the app's next start if its flight is still saved
  (`TemporaryFlightFiles.removeLeftovers`): it is made from the saved logs, so it is the copy of
  no saved file.
- The tables are not in it. "Share CSV", under "Share Flight Data" on the flight's page, sends
  the flight's CSV and the CSV of each base station log on it (`CachedFlight.tables`).
- A base station's log with no flight, and a flight saved by an app from before it kept the
  log, go as the files they are. So does a flight whose file could not be written.
- The app does not open flight files. The type is declared in Info.plist
  (`com.tinkerbug.tinkerrocket.trflight`) so that iOS names it and keeps its extension.

`CSVParser` reads them back for the chart and trajectory views, and is one of the more
heavily tested pieces in the app.
`FlightTimeline` finds in a parsed log what the chart marks (launch, burnout, apogee, pyro
fires, landing) and the launch its time counts from.

## What runs during a flight

- **`FlightAnnouncer`** speaks liftoff, burnout, top speed, altitude, apogee, drogue and main
  deployment, descent rate and distance, and landing with how far and which way from the
  pad, through `AVSpeechSynthesizer` — so
  you can watch the sky instead of the screen. The dispatch logic is behind a protocol so
  tests can substitute a spy without instantiating an audio session. It grades a parachute by
  the recovery settings of the rocket it calls out (`BLEFleet.voiceRecovery`), which need not
  be the active one. It hears a flight through the base station (`BLEFleet.voiceDevice`), since
  the rocket's own Bluetooth is out of range soon after launch. With no base station connected
  it holds the direct rocket instead (`calloutLink`), for simulated flights and nothing else.
  "Burnout" is the board's own flag, which every radio frame carries; the top speed is in every
  sixth frame, so by radio it is said by itself when it arrives, up to 4 s later.
- **`DeploymentWatcher`** is what makes the deployment callouts possible: it reads drogue
  and main out of the descent-rate curve alone, because that is the only recovery signal
  carried on *both* the direct BLE link and the base-station relay. The flight computer
  knows far more (it sees the ejection shock) but has no spare wire bit to tell anyone.
- **`TouchdownPredictor`** is what makes the landing call when the link dies first, which
  is what usually happens at touchdown: the antenna reaches the ground before the landed
  frame gets through. It predicts touchdown from the last live descent frames (height over
  recent rate, plus a main leg when the profile's pyro channels fire a main on descent),
  and the announcer says "Predicted landing" once that time has passed and the link has
  been quiet for 1.5 s. Scored against the flight logs by
  `Data_Analysis/touchdown_call_eval.py`.
- **`FleetAlerts`** is what the app says of a rocket with no screen asking. Every
  second it hands the dashboard's rows to `RocketCallouts`, which has two things to say: a
  rocket that was Ready to fly and turned red, and the radio link to a rocket lost or back.
  A Bluetooth link is never called out. The words are in `VoiceWords`, and both apps play
  the cases in `tests_cpp/fixtures/app_behavior/voice_alerts.json`.
- **`FlightWatch`** puts on the Flight card what the voice says of a flight: the clock from
  launch, the parachutes, the touchdown. The fleet holds one for each rocket and feeds it
  every frame, with the voice off too. It runs its own `DeploymentWatcher` and
  `TouchdownPredictor`, so the recovery callouts depend on nothing the screen does, and a
  test holds the two to the same answer packet by packet.
- **`LandingPredictor`** classifies flight phase and runs a forward drift simulation from
  the current state. The point is the failure case: if LoRa drops mid-flight, the last
  published prediction stays pinned on the map so the recovery walk still has a target.
  Its descent rates are those of the rocket the frame is about (`BLEFleet.settingsOf`);
  when that is not known, it is a rough one from the measured rate, with no radius.
  The algorithm mirrors the Python validation tool in `Data_Analysis/`.
- **`DriftCastEngine`** is the reverse problem, run before the flight: given where you
  want to land, fetch a wind profile, walk upwind from the target to find the apogee
  flight stabilization point, check the steering angle is feasible, then forward-verify.
- **Offline maps** (`Maps/Offline/`) cache map tiles for regions you select ahead of time,
  because launch sites tend not to have cell service.

## Testing

270 tests across 29 files, and they are aimed at the logic that is expensive to test any
other way: roster merging, profile migration, CSV round-trips, landing prediction, MTU
trimming, focus pinning, unit formatting, and the announcer's dispatch.

The pattern to follow when adding to this codebase: **make the logic injectable and test
it off-device.** `RocketProfileStore` takes its directory and `UserDefaults` as
parameters so it can run against a temp dir; `FlightAnnouncer` hides behind a protocol so
no audio session is needed. Neither of those seams exists for elegance — they exist so
the behaviour has tests.

---

## Gotchas

Things that have cost real bench time.

**Settings apply on change. There is no Apply button (#144).** Every rocket-config
control writes through as soon as it changes. If you add a setting, wire it the same way
— a control that waits for a confirmation step is inconsistent with every other control
on the screen, and the user will assume it took effect.

Two exceptions, by the owner's decision of 2026-12-28 (#2157), change only on Save: **a
pyro channel**, Enabled included (`PyroChannelView`, a page with Cancel and Save), and
**the Board ID** (`BoardIDBox` in `DeviceManagerView`). Both keep what is typed in a draft
that never reaches the store (`PyroChannelDraft`, `BoardIDDraft`), and the pyro page asks
before a change is lost. Do not add a third without a decision of the same kind.

**Never read live telemetry inside a `Form` section that holds a focused `TextField`
(#361).** The section re-renders on every telemetry frame, which drops the keyboard
mid-entry and makes the field feel frozen. Keep live readback and text entry in separate
sections.

**Use `lastValidRocketFix` for the map marker, not `telemetry.latitude` (#140).** The
Base Station keeps streaming to the phone even when its LoRa link goes quiet or a packet
carries no fresh GPS. Those arrive as a `TelemetryData` with `lat`/`lon` nil, which blanks
the marker. The latched fix only advances on a usable solution, so the marker stays parked
on the last known position — which is exactly what you want when you are walking toward it.

**A rocket that sends a file hears nothing.** The Out Computer streams a flight in one pass of
its loop. It takes no command and sends no telemetry until the file is out, and nothing stops
the stream, not even an app that gave up on it. On a direct link `pyroCommandPathReady` is
therefore false while this app downloads and once the last frame is more than 3 s old
(`BLEDevice.pyroPathBlock`). FIRE, Test Pyro Channel… and Test This Channel… show the reason, and
nothing is sent.

**The app has to say why a pyro test cannot run.** The rocket refuses one in flight, after
landing and while its magnetometer is calibrated, and over the radio its refusal does not come
back. `PyroTestBlock` holds the reasons, for the buttons, for FIRE and for the last look at zero.
A test belongs to the rocket it was opened for (`PyroTestTarget`), not to whichever the base
station follows by then.

**`"tr"` means the frame was trimmed, not that a sensor died.** The firmware drops
low-priority tail fields when a worst-case frame will not fit the BLE MTU (#282). `"tr":2`
(Tier 1 whole) is routine: a Base Station's relay of a rocket with a fix trims like that
on every frame, so the advisory stays quiet for it. Any new telemetry field needs a
considered position in the priority order, or it becomes the field that silently
disappears when it matters most.

**The scanner filters on service UUID only — never on the advertised name.** The firmware
advertises the raw user-set unit name, and only factory defaults carry the `TR-R-` /
`TR-B-` prefix. A belt-and-suspenders name guard silently dropped every device that had
ever been renamed through My Devices. The name is still used *after* discovery, to
recover a renamed device's type from the registry, but it must never gate the scan.

**Config export mirrors the rocket's whole `RocketProfile`, not the flight snapshot (#297).** The
two are non-overlapping supersets on purpose: app-only recovery fields (descent rates,
main deploy altitude, ballistic drag, notes, waypoint metadata) never reach the firmware
at all. An export built from `FlightSettingsData` would silently lose them.

**`nonisolated deinit {}` is load-bearing, not clutter.** A class that is released while
the app runs needs it, unless it has a `deinit` of its own. Under
`SWIFT_DEFAULT_ACTOR_ISOLATION = MainActor`, the implicit isolated deinit routes through a
runtime back-deploy shim. On iOS 26.2 and older the shim aborts with "pointer being freed
was not allocated" when a task-local value is bound on the main thread, and XCTest binds
one around every test (swiftlang/swift#87316). None of these classes have deinit-time
logic, so skipping the executor hop is free. Deleting it looks harmless and breaks the
test suite. An `NSObject` subclass is released without the shim, so there it is only a
precaution. CI checks every class, `NSObject` subclasses included: after the tests,
`ios-tests.yml` runs
[`tools/check_ios_deinit_guard.py`](../../tools/check_ios_deinit_guard.py) on the app it
built, and the job fails with the name of each class that has neither the guard nor a
`deinit` of its own. The script lists the few that may go without, because nothing
releases them while the app runs.

---

## Where to look next

- [Module map](generated/ios-app-map.md) — every file with its declared types and
  sections, regenerated from the sources
- [Out Computer](out-computer.md) — the BLE peer when connected directly to a rocket
- [Base Station](base-station.md) — the BLE peer when connected on the field
- [Flight Computer](flight-computer.md) — what ultimately uses the settings sent
- [Protocols](protocols.md) — the BLE command spaces and the shared wire contract
- Tests: [`TinkerRocketAppTests/`](../../TinkerRocketApp/TinkerRocketAppTests/)
- Wire-code guard: [`tools/check_ble_command_ids.py`](../../tools/check_ble_command_ids.py)
  reports the app's command numbers for information — the firmware dispatch is the
  authority
