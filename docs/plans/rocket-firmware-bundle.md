# One update for the whole rocket: the flight and out computers together

**Status:** Phase 1 (the app, for hand-picked pairs) in PR #1985. Phase 2
(release pairs and the `.trfw` file) built on `app/rocket-bundle-releases`,
stacked on it. Phase 3 (the "confirmed" flag) built on `fw/rocket-ota-confirmed`,
stacked on Phase 2. None run on a rocket yet. No issue yet.
**Written:** 2026-12-11, against main ba33b04a.
**Products:** Tinker-Mantis and Tinker-Beetle. Both run `flight_computer` +
`out_computer` and update the flight computer through the out computer in the
same way, so one design covers both.

## Goal

An owner updates a rocket with **one action**, not two. The app takes one
package and updates both the out computer (OC) and the flight computer (FC), in
the right order, and confirms that both are on the new build.

Simpler beats faster: it is fine to rewrite a computer that already runs the
image, and fine for the update to take a few minutes longer.

## How it works today

- The firmware screen (`FirmwareUpdateView`) flashes **one chip per run**. The
  user picks **Out Computer** or **Flight Computer**, then a `.bin` from Files or
  a release image from the catalog (`FirmwareCatalogSession`). Android's
  `FirmwareUpdateScreen` is the same.
- `OTASession` runs one transfer: begin, chunks, finish, reboot, then a check
  that the board reports the image's own version (#1337).
- An FC image goes phone → BLE → OC → I2C/I2S → FC (#8 Phase 4, design in
  `08-ota-firmware-update.md` §7). The OC refuses to start it while the FC rail
  is off (#1161, `out_computer/main/main.cpp`, "OTA_BEGIN REFUSED").
- **The order matters, and only people who read a README know it.**
  - The OC goes first on an upgrade. A new FC refuses the pyro and flight stabilization
    settings an old OC sends. The OC is built to tolerate an older FC behind it
    (its `CONFIG_REPORT_MSG` parser accepts every older report version, because
    "an OC updated ahead of its FC is the normal OTA order").
  - The OC's restart turns the FC off. The user has to power the rocket on
    again before the FC step.
  - No pyro settings may be sent between the two steps. The new OC would save
    the new pyro frame and the old FC would refuse it. A new OC with an old FC
    must never fly.
  - A rollback goes the other way round: the FC first, then the OC
    (`firmware-ota/flightset-20261212/README.md` on the bench Mac).
- Releases (`firmware-release.yml`) publish separate FC and OC images and a
  `manifest.json`. Only the Mantis V9 pair is released. The V10, V11 and the
  Beetle V3 are flashed over USB or from hand-built files until each
  passes bring-up.

## Options considered

### A. The app runs both updates in a row (chosen)

The app already has every piece: the transfer (`OTASession`), the FC power-on
(`BLEDevice.sendPowerState(railOn:)`, cmd 8), the FC's relayed version
(`fcFirmwareVersion`) and the commit comparison between units
(`FirmwareStamp.gitSha`). A new session calls the existing transfer twice with
the waits in between. **No change to the firmware is needed to ship it.**

### B. The OC stores the FC image and updates the FC itself (rejected)

The phone would send both images once. The OC would keep the FC's image and
install it after its own restart. Rejected:

- **No room on the Beetle.** Its OC boots from the 4 MB inside the ESP32-S3FH4R2:
  two 1.875 MB app slots, a core dump and the flight token leave 112 KB free
  (`out_computer/partitions_4mb.csv`). The FC image would have to sit on the
  NAND next to the flight logs.
- It adds a boot-time path to the OC that rewrites the FC, in the code that
  guards pyro and flight state. It would need its own rollback rules for when
  the OC rolls back with a staged FC image for the build it just left.
- It barely saves time. The slow part is the OC → FC leg, and that stays.

### C. A package file alone (not enough)

One file with both images, still flashed in two manual steps. Easier to hand
out, but the user still has to know the order, power the FC on and avoid
sending settings in between. It is part of A (below), not a plan by itself.

## The package

### Pairs, written out

A package is an FC image and an OC image from the same commit, for one board.
The pairs are **listed, not inferred from board suffixes**, because two boards
run a different board's FC image:

| Product and board | OC image (suffix) | FC image (suffix) |
|---|---|---|
| Tinker-Mantis V9 | `out_computer` (`v9`) | `flight_computer` (`v9`) |
| Tinker-Mantis V10 | `out_computer` (`v10`) | `flight_computer` (`v10`) |
| Tinker-Mantis V11 | `out_computer` (`v11`) | `flight_computer` (`v10`) |
| Tinker-Beetle V3 | `out_computer` (`m3`) | `flight_computer` (`m2`) |

The app looks a pair up by the **OC's board**: the OC is the unit it is
connected to, and its provisioned board (or its running version's suffix) is
what the catalog already ranks on (`FirmwareCatalogSession.check`).

### In a release

`manifest.json` gains a `bundles` list beside `images`. **`manifest_version`
stays 1.** Both apps refuse any other version (`FirmwareManifest.supportedVersion`
on iOS, the same check on Android), so bumping it would empty the catalog of
every app in the field. An extra key is safe: iOS reads the JSON as a
dictionary, and Android's parser sets `ignoreUnknownKeys = true`.

```json
{
  "manifest_version": 1,
  "tag": "fw-v1.4.0",
  "images": [ "... unchanged ..." ],
  "bundles": [
    {
      "product": "tinker-mantis",
      "board": "v9",
      "oc": "tinker-mantis-out_computer-V9.bin",
      "fc": "tinker-mantis-flight_computer-V9.bin"
    }
  ]
}
```

Each entry names files already in `images`, so the size and SHA-256 checks stay
where they are. `image_info.py --manifest --bundles` takes the pairs from
`tinkerrocket-idf/tools/bundles.json` (the table above). A pair is listed when
its out computer image is in the release; its flight computer image must then
be there too, from the same commit (`FirmwareStamp.gitSha` rule: the version up
to the first `-` or `+`), or the manifest is not written at all.
`firmware-release.yml` checks the bundle count (1, the Mantis V9) the way it
checks the image count. The legacy release writes no bundles.

The apps drop a bundle entry they cannot trust (a file not in `images`, the
wrong project on either side, two commits) rather than show it, as they drop
an image with no SHA-256.

### Hand-built (sideloaded)

For builds that are not released (every V10, V11 and Beetle today), the app
accepts either:

1. **Both `.bin` files picked together.** The file picker allows more than one
   file. The app tells them apart by the project name inside each image
   (`EspImage.parse`), so no new format is needed. This works on day one.
2. **A `.trfw` file:** a zip with no compression holding `manifest.json` (the
   same schema, with one bundle) and the two images. One file to AirDrop or
   email. A script, `tinkerrocket-idf/tools/make_trfw.py`, builds it from two
   images, for example a `firmware-ota/<set>/phone/` folder.

Neither app uses a zip library. With no compression, reading the archive takes
a small reader (`StoredZip`, through the central directory, in each app), and
the SHA-256 in the manifest catches any reading error. Android has
`java.util.zip` but uses the same reader, so both apps accept and refuse the
same files. A file re-zipped with compression (a Mac's "Compress") is refused
with a message saying to send the original.

A `.trfw` opened from another app (AirDrop, Mail, Files) is read at once and
waits in the app; a notice says to connect to the rocket and open the firmware
screen, where the rocket update card takes it and checks it like a picked file.

Either way, the images then go through the same `EspImage.check` as a single
file today: right project, chip and board, or no flash.

## The update flow

A new `RocketUpdateSession` (iOS) / `RocketUpdateSession.kt` (Android,
`core/session`) owns the run. It calls the fleet's own `OTASession` for that
peripheral for each transfer (the fleet's reboot reconnect keys on it) and adds
the waits between them. The rules it applies are pure functions in
`RocketUpdatePlan`, and the run's record and images live in
`RocketUpdateStore`. The current per-chip screen stays, folded under **One
computer at a time** for bench work.

**Both computers are always flashed**, even one that already runs the image.
That keeps the logic simple and repairs a run that was left half done.

| Step | What happens | Ends when | Limit |
|---|---|---|---|
| 0. Check | Images checked (`EspImage.check` for each). Rocket connected over BLE, not in flight, pyro not armed, battery above the threshold. The user confirms on one sheet that says how long it takes and that no charges should be connected. | The user taps Update | none |
| 1. Hold settings | Settings sends are paused for this rocket (see the rules below). | at once | none |
| 2. First computer | The OC on an upgrade, the FC on a downgrade (see the rules below). Before an FC transfer, step 3 runs first. For the OC: transfer, restart, reconnect, new version reported. | `OTASession` reports verified | existing limits; reconnect 60 s |
| 2a. Confirm | Wait while the new image confirms itself (see "Knowing it is done"). Nothing may restart that computer before then: in a downgrade the OC's restart cuts the FC's power, and an FC image that had not confirmed itself would roll back at its next boot. | The computer reports its image confirmed. Firmware that does not report it: OC, its first telemetry, then 5 s; FC, 20 s | OC: 30 s for the telemetry, then 30 s. FC: 60 s |
| 3. Power the FC on | The OC's restart turned the FC off. The app sends cmd 8 with the rail on, again every 10 s while the rail still reads off. | The FC can take an image (its flight loop runs, or it waits in rescue mode) and reports a version, or has taken updates for 15 s without one: an image that never reports (a bench image with a built-in replay flight built before #2095) still gets the new one, which reports its own | 90 s (a healthy boot is about 25 s; the rescue plan's longest normal boot is about 50 s) |
| 4. Second computer | The FC through the relay (or the OC on a downgrade), then its confirm wait as in 2a. | verified | existing limits |
| 5. Check | Power the FC on again if the last step was the OC's (a downgrade). Read both versions. | Both report the versions sent | 90 s for the FC to start |
| 6. Release settings | Put the rail back off if it was off when the run started. Settings sends resume, and anything queued is sent now, to the new pair. | at once | none |

The screen names the step ("Step 1 of 2: updating the out computer",
"Starting the flight computer…", "Waiting for the flight computer to confirm
its new firmware…") and shows the transfer's progress bar under it.

### Rules the flow keeps

- **The OC is never older than the FC while both run.** An upgrade flashes the
  OC first and a downgrade flashes the FC first: the same order the flight-set
  README gives for an update and for a rollback. The app decides which by
  comparing the build stamp (`+yyyymmdd-hhmm`) of each image with the version
  the board runs. When the FC's version is unknown (FC silent, rescue mode), the
  OC goes first.
- **No settings reach the rocket between the two steps.** Today they can,
  without the user doing anything: at each connection `ActiveRocketSyncer`
  sends the groups the board is owed (edits made while it was away, a move to
  another rocket), and the pyro group is one of them. The reconnect after the
  OC's restart is such a connection. So while a run is open:
  - the syncer still reads the board's settings, but sends nothing; the board
    stays owed what it is owed;
  - the settings screens for that rocket show "Firmware update not finished"
    and the FC's settings are locked (`SettingsAccess.firmwareUpdating`), the
    same way they are while the FC is not running;
  - step 6 lifts the hold. If the run fails, the hold stays until the rocket's
    two computers agree again or the user ends it by hand (see "Interrupted
    runs").
- **An unfinished update says so.** While the hold is on, the syncer's state
  is "Settings not sent: the firmware update has not finished", so the
  preflight checklist's existing "settings synced" step stays open and the
  checklist cannot complete. Settings shows the notice above, and the firmware
  screen offers **Finish update**. (Phase 1 does this through the existing
  step. A dedicated `firmwareMatched` step for any OC/FC mismatch, and a Finish
  update button on the dashboard, wait for Phase 2: a new auto step is off
  until the user adds it from the step menu, so it would reach fewer rockets
  than the existing one.) *Since 2026-12-30 (#2157 `GAP-U6`) the existing step
  stays open for any OC/FC mismatch, on any phone connected to the board, and
  also when no setting is owed; the verdict reads "Not ready — firmware does
  not match" (`BoardFirmware`). There is no `firmwareMatched` step. The
  dashboard's line opens Settings; Finish update stays on the firmware
  screen.*
- **Not in flight, not armed.** The firmware already refuses an update in
  flight (#1106). The app also refuses to start one with the pyro FET armed.
- **Battery.** The run refuses to start below a state of charge to be set on
  the bench (start with 30 %), and warns when the pack reading is missing.

### Interrupted runs

The run's state lives on the rocket, not in the phone: the two computers'
versions say how far it got. If the app is closed, the phone walks away or the
link drops:

- At the next connection, if the OC runs the bundle's commit and the FC does
  not (or the other way round after a downgrade), the app offers **Finish
  update**, which runs only the missing step. It needs the image, so the app
  keeps the run's record and both images on the phone (`RocketUpdateStore`,
  `Application Support/RocketUpdates/<board>/`), checked against their SHA-256
  before use. **Discard** drops the record and lifts the hold; what was held
  is sent at once.
- If neither computer moved, nothing is offered beyond the normal update.
- A computer that rolled back (`OTASession` reports `rollbackDetected`) ends the
  run with that message and leaves Finish update in place: the user can retry
  or flash the old pair.
- A computer that took the image but reported no version (`OTASession` reports
  `versionNotReported`; "unknown" is no answer, never a version) ends the run
  the same way, with a message that says the update could not be checked. It
  is not called a rollback.

### Knowing it is done

`OTASession`'s "verified" means the board runs the image. It does not mean the
image has confirmed itself, and until it does, a reset sends the board back to
its previous image:

- the OC confirms itself at its first telemetry to a connected phone
  (`maybeMarkOtaValid`, `out_computer/main/main.cpp`), so within a second or two
  of the reconnect;
- the FC confirms itself after 10 s of flight loop with the OC link proven
  (#1123).

Since Phase 3 each says so. The FC adds a fourth field to its `FC_IDENTITY`
push, `'1'` or `'0'` (`BoardIdentity.h`), and the OC's `fc_identity` message
carries `"oc_ok"` (its own image) and `"fc_ok"` (the FC's, relayed). A
computer is confirmed while no rollback is pending. A key is absent when that
computer's firmware does not report it; an absent key never reads as
confirmed.

Step 2a waits for the flag:

- the OC: its first telemetry, then `"oc_ok":1` on the new link, within 30 s;
- the FC: `"fc_ok":0` and then `"fc_ok":1`, within 60 s. A same-build flash is
  verified before the FC restarts (#1337), while the phone may still hold the
  old image's 1. So the OC sets `"fc_ok"` back to 0 when the FC reports
  ready_to_boot, and the app counts a 1 only after it has seen that 0.

Where a key is absent the run waits as before Phase 3: for the OC, its first
telemetry and 5 s more; for the FC, 20 s with its power on. An image that
reports 0 past the limit stops the run. It goes back to its previous image at
its next restart, which brings Finish update back.

### How long it takes (estimate, not measured)

- OC: an 815,696 B image took 34.6 s to arrive, after a 3.2 s erase
  (bench 2026-09-10, quoted in `OTASession.awaitFinish`); a 1.0 MB V10 OC image
  would take about 45 s. Then the restart and reconnect, up to 60 s.
- FC power-on: about 25 s for a healthy boot.
- FC: the slot erase (the app allows 20 s, more for an image over 1.5 MB:
  8 s plus 0.5 s for each 64 KB, 32 s for a full 3 MB slot;
  `OTATimeouts.beginSeconds`), then the relay, capped at 20 kB/s
  (`OTATimeouts.fcRelayMaxBytesPerSec`): about 65 s for a 1.3 MB Mantis FC
  image. Then a restart and about 8 s until it reports in.
- Confirm waits: about 5 s for the OC, 20 s for the FC.

About **3 to 5 minutes** in all: the same steps a careful user does by hand
today, plus the confirm waits. Measure it in the bench run below.

## Work, in order

### Phase 1: the app, for hand-built pairs

Useful at once, because every board but the Mantis V9 is on hand-built
firmware.

Built:

- iOS: `RocketUpdatePlan`, `RocketUpdateStore`, `RocketUpdateSession`, the
  "Update the board" section of the firmware screen (`RocketUpdateSection`), the
  settings hold in `ActiveRocketSyncer` (`settingsHold`) and
  `SettingsAccess.firmwareUpdating`, wired in `DashboardView`.
- Android: the same in `core/session`, `FirmwareUpdateScreen` and
  `SettingsScreen`.
- Tests: `tests_cpp/fixtures/app_behavior/rocket_update.json` (order, finish,
  hold, start refusals, pairing), run by both suites; four new cases in
  `settings_access.json`; the run against a simulated rocket at 1/200 speed
  (`RocketUpdateSessionFlowTests`: upgrade, downgrade, same build, rail off at
  the start, FC rollback, FC never starting, cancel, finish, the store on
  disk); the syncer hold (`RocketsAndDevicesTests`).

Not yet: the bench check below.

### Phase 2: releases

Built:

- `bundles.json`, `image_info.py --bundles` writing `bundles`, the count check
  in `firmware-release.yml`.
- `RocketReleaseSession`: the rocket update card's "Check for a published
  release…" finds the pair for the rocket's board (provisioned, or from its
  running version; never guessed), "Use this release" downloads both images
  (the phone's copies first, re-hashed), and "Download for offline use" keeps
  both. The images then go through the same checks as picked files.
- The `.trfw` file: `make_trfw.py`, `RocketPackage` in both apps, the file type
  registered (iOS exported type identifier and document type, Android intent
  filter).
- Tests: `tests/unit/test_image_info.py` and `test_make_trfw.py`; the shared
  case table `tests_cpp/fixtures/app_behavior/rocket_package.json` over ten
  `.trfw` files written by `rocket_package/make_fixtures.py`, run by both
  apps; the release session against a fake network and a temporary cache.

### Phase 3: firmware (optional, small)

- A "confirmed" flag in the identity each computer already sends. Step 2a
  then waits for the flags rather than a fixed time.
- ~~Decide whether the OC should refuse arm consent while its commit and the
  FC's differ (open question 2).~~ Decided 2026-12-11: it does not.

Built:

- `BoardIdentity.h`: `encodePayload` takes the flag as a fourth field, and
  `decodeOtaState` reads it. Readers of three fields see the same bytes as
  before (`test_board_identity`).
- FC: `fc_ota_confirmed` is false from a PENDING_VERIFY boot until
  `fcMaybeMarkOtaValid` succeeds, and rides both identity pushes. Rescue mode
  never confirms a new image, so it reports 0 there.
- OC: `g_ota_confirmed` for its own image; `fc_ota_state` for the FC's,
  set back to pending at ready_to_boot; both in `fc_identity`, which is
  re-sent when either changes.
- Both apps: `ocImageConfirmed` / `fcImageConfirmed` from `fc_identity`, and
  the wait in `RocketUpdateSession.confirm`. Tests: the flags waited for past
  the fixed waits, a same-build flash waiting for the new image's flag, each
  computer never confirming, and the parse.

## Bench check before release

On a Mantis V10 and a Beetle V3, with no charges connected:

1. A normal upgrade. Time each step.
2. The same bundle again on the same board: both flashed, verified, no false
   rollback (#1337).
3. A downgrade to the previous pair: the FC goes first.
4. Close the app between the OC and FC steps. Reopen it: Finish update is
   offered and completes.
5. Walk the phone out of range during the FC transfer. Come back: Finish
   update.
6. Edit a pyro channel offline before the update. It is not sent during the
   run and is sent after step 6.
7. An FC image that never proves the OC link (a test build): the FC rolls back,
   the app reports it and offers Finish update.
8. Battery below the threshold, and the pyro armed: the run does not start.
9. Phase 3 firmware on both, then a run to it and step 2 again: each confirm
   wait ends when the computer reports, about 1 s for the OC and 15 to 20 s
   for the FC. Time both.

## Open questions

1. ~~**The `.trfw` container.**~~ Decided in Phase 2: a zip with no
   compression and a small reader in each app.
2. ~~**Should the OC refuse to arm with a mismatched FC?**~~ Decided
   2026-12-11: no. Different firmware on the two computers never blocks
   arming. Bench builds sometimes pair different commits on purpose, and the
   commit comparison cannot see `-dirty` builds from the same commit with
   different changes.
3. **More boards in the package.** The LoRa daughterboard (`radio_board`) and
   the GNSS board update separately today. Add them later as optional members
   of a bundle?
4. **The battery threshold** and whether the pack reading is good enough to
   decide on.
