# App editions: store and dev

The iOS and Android apps build as two editions from the same `main`:

| | Store edition | Dev edition |
|---|---|---|
| Who it is for | Customers | Development, bench and flight testing |
| Boards | Beetle only | Every board |
| Name on the phone | Tinker Rocket | Tinker Rocket Dev |
| Icon | The rocket-bug | The rocket-bug with a green **D** badge in the bottom-right corner |
| iOS bundle ID | `TinkerbugRobotics.TinkerRocket` | `TinkerbugRobotics.TinkerRocketApp` |
| Android application ID | `com.tinkerbug.rocket` | `com.tinkerbug.tinkerrocket` |
| iOS build | `Store` configuration, scheme **TinkerRocketApp Store** | `Debug` / `Release`, scheme **TinkerRocketApp** |
| Android build | `store` flavor (`:app:bundleStoreRelease`) | `dev` flavor (`:app:assembleDevDebug`, `:app:assembleDevRelease`) |
| Ships through | App Store; Google Play | Xcode / TestFlight internal testing; GitHub release APK |
| iOS devices | iPhone only | iPhone only |

The dev edition keeps the IDs the apps always had. Every phone that already has the
app updates in place and keeps its flights, rockets and offline map tiles.
The store edition is a new app with its own IDs.

## The dev icon

The dev icon is the store icon with a white disc and a green D, drawn by
`tools/make_dev_icons.py` into `AppIconDev.appiconset` (iOS; the Debug and
Release configurations use it, Store keeps `AppIcon`) and `app/src/dev/res/`
(Android; the dev flavor's icons override main's, themed icon included).
Re-run the script whenever the store icon changes.

## Both on one phone

The two editions have different IDs, so they install side by side, each under its
own name. They do not share anything: each has its own flights, rockets,
offline maps and list of known boards. Use one at a time near the boards. Both
reconnect to boards they already know, and both would announce the flight.

## What differs

The code sees one switch: `TR_STORE` (Swift compilation condition on iOS,
`BuildConfig.TR_STORE` on Android). Every rule that reads it lives in one file per
app, **AppEdition.swift** and **AppEdition.kt**, which are kept in step case for case.

A feature follows what the board has, not just the edition. The board files say it:
`board_m2.h` (Beetle) has no servo outputs and no camera port, while `board_v10.h`
(Mantis) has three servo outputs and a GoPro/RunCam port.

| Feature | Store edition | Dev edition |
|---|---|---|
| Servo control, PID gains, servo calibration, control mode, roll control, roll profile, flight stabilization, fin layout | Hidden | Shown, except for a Beetle |
| A rocket's Airframe page, which works its steering gains out | Hidden | Shown, unless only Beetles fly in the rocket |
| Servo Test, Ground Test, Drift Cast's "Send to Unit" (the flight stabilization aim point; iOS only so far) | Hidden | Shown, except for a Beetle |
| Camera settings, the Start Camera control, the Camera status badge, camera in the rocket summary, pre-flight "camera recording" check | Hidden | Shown, except for a Beetle |
| The GNSS board (gnss-sdr-dev): its IMU mounting and accelerometer calibration on the six-face accelerometer screen | Hidden (the Beetle has its own receiver, the PX100) | Shown while the board reports, except for a Beetle |
| Columns of a flight's chart: the roll command, flight stabilization, and the navigation filter's counters | Hidden | Shown, except for a flight off a Beetle |
| Firmware catalog: flight and out computer images | Beetle images, plus images built for every board | All |
| Firmware catalog: base station images | The one for the base station's own board | The one for the base station's own board |
| A connected rocket that is not a Beetle | Connects; a notice says the board is not supported, and its board-specific screens stay hidden | Fully supported |
| "Update available" on the front page: a newer app on GitHub (Android only) | Never checked and never shown. Google Play updates the app | Checked once a day; **Get** opens the release page |
| Everything else: telemetry, maps, Drift Cast, flight logs, pyro, recovery, calibration, radio, simulation, Virtual Rocket | Same | Same |

The app works out which board it is talking to from, in order: the flight computer's
provisioned revision (`fc_board`), the out computer's (`oc_board`), the board suffix of
the running firmware (`-m2`, `-v10`), then the board's record in My Devices, which is
what it last reported. The letter decides: **M** is the Beetle (M2 = V2, M3 = V3) and
**V** is the Mantis and the V boards before it.
Nothing connected, a base-station relay, or a board that names no family counts as
unknown. The dev edition shows everything for an unknown board. The store edition
shows the Beetle set and no warning, because a Beetle reads as unknown until its
identity arrives.

A rocket's settings, opened from its page, go by the rocket's boards, whatever is
connected: the Beetle set when it has boards and My Devices has every one of them as a
Beetle, otherwise the set for an unknown board.

A saved flight's chart goes by the board that flew, from the flight's own summary or
log, whatever is connected.

The Android app on GitHub is the dev edition's APK. To a phone with the store edition it
is another app, which would install beside it without the rockets and flights. So only
the dev edition looks for it (`AppFeatures.offersAppUpdate`, `UpdateChecker`). iOS has no
such check in either edition.

## Building

iOS, from `TinkerRocketApp/`:

```bash
xcodebuild archive -project TinkerRocketApp.xcodeproj -scheme "TinkerRocketApp Store" -archivePath build/TinkerRocket-Store.xcarchive -allowProvisioningUpdates
```

In Xcode, pick the **TinkerRocketApp Store** scheme and use Product › Archive. Running
that scheme installs the store edition on a phone or simulator. The
**TinkerRocketApp** scheme runs, tests and archives the dev edition, as before.

Android, from `TinkerRocketAndroid/`:

```bash
./gradlew :app:bundleStoreRelease
```

`./gradlew test` runs the whole unit suite once per variant, store variants included.
`TR_ANDROID_APP_ID_SUFFIX` still adds a suffix to debug builds of either flavor.

CI: iOS tests run the dev edition, and a second step builds the store edition. Android
tests run every variant. The Android release workflow builds and publishes the dev
edition APK, as before. The store edition's Play upload is not wired into CI yet
(see `docs/android-release-signing.md`).

## Before the first store upload

- **App Store Connect:** create the app record for `TinkerbugRobotics.TinkerRocket`.
  Automatic signing registers the bundle ID on the first archive.
  The app is iPhone only (`TARGETED_DEVICE_FAMILY = 1`), so the listing needs iPhone
  screenshots only. An iPad can still run it in iPhone mode.
- **Privacy manifest:** `TinkerRocketApp/TinkerRocketApp/PrivacyInfo.xcprivacy` says no
  tracking and no collected data, and gives the reasons for the two required-reason APIs
  the app calls: UserDefaults (`CA92.1`, its own settings) and file timestamps (`C617.1`,
  its own cached files; `3B52.1`, a firmware file the user picks). `PrivacyManifestTests`
  fails when the source starts or stops using an API in a category. In App Store Connect,
  answer the App Privacy questions to match: no data collected. The app has no account,
  analytics or crash reporter. Its web requests (the wind forecast, which sends the
  launch site's coordinates to Open-Meteo; map tiles; firmware releases; broadcast
  ephemeris) are answered at once, and nothing is sent to Tinkerbug.
- **Export compliance:** `Info.plist` sets `ITSAppUsesNonExemptEncryption` to false. The
  app hashes firmware with SHA-256 and uses the system's HTTPS and Bluetooth, which are
  all exempt, so an upload asks no encryption question. Set it to true and file the
  export paperwork if the app ever adds its own encryption.
- **Google Play:** create the app for `com.tinkerbug.rocket`. It is a new package that no
  phone has sideloaded, so Play may generate its signing key.
- **App Review needs to see the app work.** Reviewers have no Beetle. The Virtual Rocket
  runs a full flight with no hardware, so point to it in the review notes and attach a
  short video of the app running a real Beetle.

## Adding a board-specific feature

1. Add a property to `AppFeatures` in both AppEdition files, with its rule for each
   edition.
2. Gate the screen on it (`device.features` on iOS, `rememberFeatures(session)` on
   Android). The settings screen also opens for a rocket, whatever is connected, so a
   section there goes by the `features` that screen works out. The settings group of
   such a section belongs in `shownGroups`, which the texts about a rocket's settings
   go by (iOS `AppFeatures`, a case per group; Android `BoardText`, where every group a
   Beetle does not have goes with the fins).
3. Add the case to `AppEditionTests.swift` and `AppEditionTest.kt`.

When the Mantis is released, the store rules change in those two files: the store
edition then follows the board, as the dev edition does.
