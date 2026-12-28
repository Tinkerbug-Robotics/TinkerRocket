# TinkerRocket Cross-Platform Design Language

*Started 2026-07-27, during the Android Phase 3 build-out.*

Both apps stay native (SwiftUI / Compose).  **iOS is the design reference**
(decision 2026-07-30, superseding the earlier idiom-first stance): Android
aligns closely with the existing iOS app in content AND look-and-feel —
same hierarchy, same semantic colors, same component shapes — except where
platform differences make that difficult or unnatural.  What stays native:
navigation mechanics (back gesture/bar vs swipe-back), touch feedback
(ripple vs highlight), system dialogs and permission sheets, and fonts
(SF Pro is Apple-licensed; Roboto renders the same sizes/weights).

## Design tokens (the mechanism)

`design/tokens.json` is the single source of truth: the Apple system-color
values the iOS app has always rendered, lifted into semantic roles
(savedFlights, driftCast, scan, statusScanning…), plus the surface family
(systemGray6 cards), the TinkerRocket radius (10), and the spacing scale.
`tools/gen_design_tokens.py` generates `DesignTokens.swift` and
`DesignTokens.kt`; CI (`docs` job) fails if the generated files drift from
the JSON.  **Android screens reach for roles — never raw palette colors.**

**iOS does the opposite, on purpose (decision 2026-08-12).**  It keeps calling
SwiftUI's `.green`/`.red`/… directly and never reads a color token.  Those
literals ARE the system colors, so iOS tracks Apple's retunes and Increase
Contrast for free; a frozen hex tracks neither.  The tokens are a
*transcription of iOS for Android's benefit*, not an independent brand
palette — so pointing iOS at them would make the reference implementation
read back its own copy, and a stale one.  It does go stale: iOS 26 retuned
seven of the nine entries (purple `#AF52DE` → `#CB30E0`).  Re-run
`tools/capture_ios_palette.swift` after each major iOS release.

The split is by *kind*, not by file: colors have a live system value, so iOS
takes them from the OS; shapes and spacing do not, so iOS shares those
(`TRShape.radiusButton`) and only Android's colors come from the JSON.

Android composes the shared component vocabulary in `app/theme/DesignSystem.kt`
(TrActionButton, TrCompactButton, TrStatusPill, TrCard, TrSignalBars),
which are Compose renderings of the shapes the iOS app is built from.

## When alignment happens

- **Android screens align as they are built** (now) — each new screen follows
  this doc, which is cheaper than reworking later.
- **iOS back-ports** happen as small standalone changes when Android
  introduces something better (the reverse of the port's usual direction).
  Each is tracked in `docs/android-parity-ledger.md` under **UI parity** so
  neither platform silently drifts.
- A full side-by-side pass (screenshots of every screen pair) happens at
  Android v1.0 — divergences either get fixed or get a documented rationale.

## Dashboard conventions (settled)

| Element | Rule |
|---|---|
| Pinned rows (user decision 2026-12-27) | A row for every rocket stays at the top of the page; under them one rocket's cards. The rocket on screen has three lines: name, board, phase and age; the verdict (in flight altitude and climb rate, down or lost over the radio the way to it); Pyro, Battery, GNSS, Log. The others have one line, and the base station a thin one with the hidden rockets and "+ Add". With no base station connected that line says so and keeps "+ Add", which is how a second board is connected while the first stays connected. The rows grow with the phone's text size only up to the first accessibility size on iOS; Android wraps them. The rows take at most 40 % of the page and then scroll. Which words and colours a row shows is `PinnedRow` / `PadVerdict` on both platforms, held together by `tests_cpp/fixtures/app_behavior/pinned_rows.json` |
| The base station's line hears it | While the rocket on screen has its own Bluetooth link and a base station is connected too, the line says whether its radio has the rocket: "Connected" in green, "Last Heard 20 s Ago" or "Not Connected" in orange (user, 2026-12-28, who found "hears it" too colloquial; `heardSlot`). What it says goes on in a second line where the first is too narrow for the whole name beside it. Both links stay up until the phone walks away, and the same rocket then goes on through the base station, so this is the check to make before leaving the pad. Not said of a rocket that is off: it sends no telemetry |
| Two logs, two buttons | The rocket's log and the base station's are always named: "Start Rocket Log", "Start Base Stn Log" (user, 2026-12-28; Android in its own sentence case). The Recording card is about the rocket on screen; it has the base station's button too when the rocket comes through that base station. Beside a rocket on its own Bluetooth link the base station's log is started and stopped from the menu under the base station's name, next to its settings and LoRa logs. The buttons are full width, under each other |
| Disconnect | On the dashboard a **✕ at the top left, which asks first** (user, 2026-12-28; `DisconnectPrompt`): one board is named in the title, two or more have a button each and "Disconnect all". It is no arrow, because an arrow reads as "back" and a board disconnected with it stays disconnected. Android's bar shows the arrow only on the other tabs and in a tool, where it does go back |
| A dropped link | The dashboard stays (owner, 2026-12-28; `LinkLoss`, `LostLink`): the last values faded, their true age in the row, "Last Values" on the Flight card, and every button that would send something greyed, with Files and Settings. What needs no link still works: the map, and Copy, Share and Open map on a position. The board's own line says "Lost 8 s" in red with **Reconnect**, which looks until it finds the board or **Stop** is tapped. A rocket that a connected base station hears goes on through that base station instead. A rocket stays down until the flier taps Reconnect. Two exceptions look by themselves ("Looking…" with Stop): the restart that a confirmed Power Off causes (30 s from the drop, once), and the base station of the page (2 minutes from the drop, not after its third drop in 5 minutes). Neither takes the screen from another board. With every link gone the ✕ closes the page without asking |
| After Power Off | The board restarts, so the link drops before the app has seen the flight computer off. Until it has, the bar says "Power Off Sent" and the pyro card "Pyro NOT KNOWN" and "Treat as armed."; "Pyro SAFE" comes from live Bluetooth data only (docs/glossary.md) |
| Top bar | The connected dashboard's icons are all on screen, on every phone and at every text size: units beside the ✕, then rocket, files, map, wind, voice and settings (user, 2026-12-28). Files are those of the **rocket on screen**, whatever else is connected (user, 2026-12-28; `barDevice`). While that rocket is only on the radio they ask to connect it (`RadioOnlyPrompt`), and never open another board's in its place. The base station's own open from its name in its line, which has a small arrow. Settings are **one page for both** (see "Settings conventions"), open while either board is connected (`settingsDevice`), and the same from the base station's line. iOS draws them in a bar of its own (`DashboardBar`), because the navigation bar folds icons that do not fit into a "…" |
| A tap on a row | On the rocket already on screen, **opens every reason of its verdict right under the bar**, and the next tap closes them: the arrow on the bar points down, and up while they are open (user, 2026-12-28; `PinnedRow.opensReasons`). The page does not move, and the rows may take 60% of it meanwhile, 40% otherwise. The reasons are nowhere else: Readiness does not repeat them (user, 2026-12-28). On another one it **switches the whole rocket** (user decision 2026-12-27): the cards, the arrow, voice, the pyro test and the rocket the base station follows. It asks first only while the followed rocket is in the air and the radio setting lets the base station follow just one (`RowTap`) |
| Card order | By phase, the same on both platforms (`DashboardCard.order`). Attention notes first, when there are any. On pad: Readiness, **Signal**, Pyro, Position, Battery, Recording, Flight, Tools, power, Details. Boost and coast: Flight, **Signal**, Pyro, … Descent and landed: Recovery, **Signal**, Pyro & Safing, Flight, … The Signal card is always directly above Pyro, and all of it is on the first screen (user, 2026-12-27). It has the LoRa bar and the arrow to the rocket whenever a base station is connected, also while the rocket is on screen by its own Bluetooth link (user, 2026-12-28): empty while the base station does not hear it (`RocketSubject.radioFrame`). Figures nobody needs at the pad (attitude, IMU, radio, currents, link diagnostics, firmware) are on the Details page. Storage bar lives on the FILES screen |
| Flight-event flag chips | LAUNCH · BURNOUT · APOGEE · LANDED as chips that **illuminate green** as each event latches (born on Android 2026-07-27; on both platforms since 2026-07-30, same lit green #2E7D32). NO LOG chip on either platform since 2026-07-30 — the Status card owns logging on both |
| Phase words | OFF, STARTING, ON PAD, BOOST, COAST, DESCENT, LANDED on the dashboard (user decision 2026-12-27; `DisplayPhase`). Voice and logic keep the firmware's words |
| Verdict | One headline in the rocket's row, and the reasons under it with a tap. Readiness has the dots, the checklist and the settings, and a sentence only where the row has none, such as what to do after a failed start-up. Reasons and health dots have one order, what is most often wrong first: Pyro, Battery, Storage, GNSS, Mag, EKF, Mounting, GNSS IMU, IMU, Baro (user, 2026-12-28); a red reason still comes before an orange one, and what makes the readings doubtful (a simulation, two boards on one ID, an unfinished update) before the other orange ones. **What the colours mean** (user, 2026-12-28, #2157): red "Do not fly", a charge may not fire or the flight computer cannot fly the rocket, and waiting will not fix it; orange "Not ready", still coming, weak, or up to the flier; green only on live data in PRELAUNCH with neither. Red are a pyro fault trip, a channel that is open or has a trigger the board refuses, **a charge wired to a channel that is not enabled** (only with a battery reading: on USB power every channel reads as connected), pyro settings that never reached the board of a rocket that uses charges, or a board that still has a channel enabled which its rocket no longer uses, a battery under the limit of its type (7.0 V, a LiFePO4 pack 6.4 V) or too high, LiFePO4 set on a board that does not start on one ("wrong battery type"), a failed IMU or barometer, a state the app does not know, **a start-up that failed for good** (Bluetooth only), and after landing a charge that did not fire. Orange are landed (with a lock), starting, calibrating, **finishing checks** (READY, said only when nothing else stands), **won't be recorded** (a full or failed log no longer stops a flight), a running simulation, two boards on one ID (through the base station), a firmware update this phone left unfinished (Bluetooth only), LiFePO4 set for a pack that is none ("check battery type"), and whatever is weak or still missing. Through the base station, while the verdict has no reasons, Readiness ends with what nobody can check there: "Not checked over the radio: pyro fault protection, hold-up backup, calibration." **No pyro channel enabled is no reason** (user, 2026-12-28, which replaces the orange "no pyro enabled" of 2026-12-27): many rockets fly that way. The row says "None Enabled" in the plain colour, and one gray "Pyro" dot stands where the channels' dots would. **A pyro dot is never better than the verdict** (user, 2026-12-28): green says only that a charge is connected, so while the board does not have its rocket's pyro settings the pyro dots are red, and orange while they are being sent (`PadVerdict.healthRows`). **Without a fix it is always "no GNSS fix"**, never a missing module (user, 2026-12-28): the flight computer's "GNSS absent" bit is up for a dead module and, since #1762, for a working one that gave no usable fix within 2 minutes of the start. Which it is, the board says since #2164 (`noGnssReason`): a module that answers reads "no GNSS fix"; one that does not, "GNSS not answering"; one left out of a start after a crash, "GNSS off". All three are orange. The row says "No Fix", "No Answer" or "Off". Only firmware from before that, on a board that does not say what its receiver tracks either, still gets the sentence that the module may be faulty. LoRa off and Not calibrated are notes, not reasons (user decisions 2026-12-27) |
| A tap on a dot | A health dot that is **not green opens a page** (user, 2026-12-28; `DotDetail`): Why, What to Do, and If You Fly Anyway, which says what the flight computer does without it. Why and What to Do are the verdict's own reason where it has one; the Mag and GNSS IMU dots, which never hold the rocket back, have words of their own. The page follows the dot, so it shows when what was done about it helped. A small arrow beside the name marks the dots that open; a green one has nothing to say. The gray "Pyro" dot opens too, and warns of nothing. **An orange Mag on a calibrated board** means the field it measures does not have the strength of Earth's field at this place: metal or a magnet nearby, or something added to the rocket since. What a flight needs steering for is said only on a rocket with fin servos |
| Battery in the rows | **Percent** (user, 2026-12-28), whole and rounded down, for the rocket and the base station. The volts stay where a percentage would mislead: firmware that sends none, a LiFePO4 pack (it has none; the Battery card says OK, Low, Empty or Check Type), a pack too high for the board (it would read 100%), no pack at all (0%). The verdict and its reasons keep the volts, because the limits are in volts |
| After landing | **Written for the radio** (user, 2026-12-28): the rocket is found through the base station, so nothing on that page may need or suggest a Bluetooth link. Which charges fired is not sent over LoRa: the row's Pyro says "Treat as Live" in orange and Pyro & Safing the whole sentence, unless no channel was enabled |
| Capitals | Short readings are written like titles: "None Enabled", "Starts at Launch", "Connected", "Log On", "12 s Old", "Max 1840 ft" (user, 2026-12-28). Small words inside one stay small ("Treat as Live"), units and "CONT", "OPEN", "FIRED" stay as they are. Whole sentences, and the verdict's headline, are written like sentences |
| Staleness | **The same on both platforms** since 2026-12-27 (this replaces the 2026-08-12 and 2026-09-13 rules, under which they differed): the row's age turns **orange** when the values are old and **red** when nothing was heard for 60 s, and the cards fade with it. Old values are never shown as live. SYNCING is a normal startup state, not old data |
| Pyro tiles | iOS tile form on both platforms (2026-08-09): systemGray5 tile, "CH n" + badge ladder — FIRED beats CONT/NO CONT, which renders only while armed or for 5 s after that tile's Test Continuity tap (single-reveal state), with a TESTING spinner during the 2.5 s cmd-35 round trip; continuity trusted **only** from a LIVE frame (#297 — stale fails safe to NO CONT); per-channel trigger text ("%.1fs after apogee", with a second decimal when the delay has one / "%.0f‹unit› on descent") or "Disabled" from the cmd-20 readback; Test Continuity hidden while armed/fired/INFLIGHT. Android keeps "ARMED" in the section title (deliberate addition atop the iOS form); iOS keeps tap-tile-to-configure (Android edits pyro in Settings) |
| Sensor health | one dot per subsystem, green/**orange**/red/gray = OK/DEGRADED/BAD/NA, **wrapped** into balanced lines of at most six — never a horizontal scroll (iOS 2026-08-22, Android 2026-09-09 #1070: the row count is six core sensors + Storage + one per configured pyro channel, or one gray "Pyro" when none is enabled, so a two-pyro flight makes nine dots and the trailing ones sat off-screen with nothing to say they existed — on the row that explains a "Do not fly" verdict) |
| Power section | power state text + single action button; **hidden behind the #377 gate** until telemetry confirms state |
| Power Off | **Asks every time**, the same on both (user, 2026-12-28; decision 6 of the UX review, #2157; `PowerOffPrompt`). The title names the rocket, the first line says what it is doing (on the pad with which charges connected, landed with which charge not fired, sending a file, or how old the last word is), the second what stops with the power. The button is greyed only while live data says "in flight", with the reason under it, because the board refuses it then; on old data it still asks. After a yes it reads "Powering off…"; a board that is still sending when it should be off says "did not power off" (`PowerOffWatch`). The words are held together by `powerOff` and `powerOffWatch` in `tests_cpp/fixtures/app_behavior/pinned_rows.json` |
| Color semantics | green = good/latched, **orange = degraded/caution**, red = bad/stale-alert, **blue = focused/selected and in-progress**, yellow = marginal (aging but usable), gray = inactive/unknown. Amended 2026-08-12: "amber" was ambiguous once the palette carried both orange and yellow — iOS settles it as orange for the caution rung (`DashboardView.swift:1025`), leaving yellow for genuinely marginal states (prediction 5–30 s old, partial mag-cal coverage). "purple = focused" was Android's own invention recorded a week after iOS had already shipped a blue chip; iOS wins per the design-reference rule |
| Rocket on screen | Its row is the first with three lines and is "selected" to TalkBack and VoiceOver. There is no Follow button and no "focused" chip: on a base station's link the rocket on screen is the one it follows |

## Map conventions (settled 2026-08-10)

| Element | Rule |
|---|---|
| Floating controls | **Nothing renders directly on tile imagery.** Every badge, button, and label over a map sits on a plate — iOS `.ultraThinMaterial`, Android the systemGray6 token fill (`TrMapPlate`; Compose has no live-blur, and opaque is the stronger choice over imagery anyway). Contrast over imagery is a coin flip you lose: a blue-on-imagery source chip was unreadable over pale desert satellite while the plated attribution bar two corners away was perfect (Pixel 8, 2026-08-10) |
| Basemap selection | A **menu** listing every source, the active one checked, one glyph per source — never a cycling button. A control that reveals one of five options per tap is how a shipped basemap reads as missing |
| Offline distinction | `TileSource.pickerLabel` on both platforms: "(online)" appended to any source a saved offline area cannot cover (provider terms). Shown on every source row AND on the active-source plate — it is what "will this still draw at the launch site" depends on. "Manage offline maps…" is the last item of the same menu, where it reads as the answer to those markers |
| Active basemap | Named on the **bottom-leading attribution plate** (source name bold, provider attribution under it), not on the control that changes it — which is a bare 44pt/44dp glyph |
| Control column | Top-trailing, source picker above recenter, 44pt/44dp square plates, 12pt/dp gutter. Divergence: Android hides recenter while follow is live (it would be a no-op); iOS always shows it |

## Settings conventions (settled 2026-09-12)

The parity ledger carried a "parked structural decision" here from 2026-08-09
that described iOS as unifying device + profile settings while Android split
them. **That was a misreading and it blocked work for a month.** Both apps have
the same shape: a per-connected-device settings screen, plus a separate global
device registry ("My Devices") that is reachable only while disconnected on
*both* platforms. Identity — device name, Board ID, network ID — is registry
data on both; iOS's in-settings network row is a shortcut that still writes
through the registry, which is the single writer either way.

| Element | Rule |
|---|---|
| Ownership | **Registry owns identity; the rocket owns tuning.** Device name, Board ID (the radio ID, `rocketID` on the wire) and network ID are written only through the known-device store (iOS `KnownDeviceStore`, Android `KnownDeviceStore`), whatever surface the user touched. The rocket's settings (PID, servo, flight stabilization, roll, fin, pyro, IMU, GNSS log, camera) are app-local, one set per rocket, and written only through the store's `edit`; the syncer sends each board what it is owed. Calibrations belong to the board. A handful of settings are device NVS state and never profile fields: LoRa mute, link mode, TX power |
| Screen shape | **One Settings page for both boards (user, 2026-12-28: "have one settings menu and what is available depends on what is connected").** From the top: **Network** (the app's, and each connected board's ID), **Radio Link**, **Rocket**, **Firmware** (a row per connected board, which opens its update). What is not connected is not greyed out in full: with only the base station the Rocket group says "Heard over the radio. Its settings change only over Bluetooth."; with only the rocket the link's values are shown grey over "Connect the base station to change these.". A board that connects or drops while the page is open comes and goes on it. **Since rockets and devices (2026-11-27, `docs/plans/rockets-and-devices.md`)** a rocket's settings also open from the rocket's page, whatever is connected: that edits the rocket, hides what belongs to a board (calibration, radio, network, firmware), and the edits go to the rocket's boards the next time each is connected and powered on |
| Rockets and My Devices | Front page: **Rockets** (every rocket: its settings, recovery, notes, checklist) above **My Devices** (set-up boards, and any other that is in a rocket). A row that stands for a flight computer has the board icon and says Beetle or Mantis; the rocket glyph is for rockets. A board's rocket is picked on the board's page in My Devices or from the dashboard while it is connected, never on the rocket's page |
| Radio Link | Region ›, Link Mode, Frequency ›, Frequency Scan ›, Power, and LoRa Telemetry with the rocket's board connected. The region's page has the pick, the limits of the region in use, where IREC starts, and the airtime. Changes move the base station and the rocket together. Link mode, frequency and power are **base-station-only on both platforms**: cmd 17 is refused by rocket-side firmware, and the whole auto-apply path gates on `notBaseStation` |
| Rocket's settings | Rows that open pages, the same on both and in this order (`RocketSettingsGroup`): Pyro Channels, Recovery (with the notes), Calibration, Battery, Sensors and Logging, then Control and Camera on a board that has them. This ends the divergence of 2026-09-12 (iOS four tabs, Android one long scroll). While the flight computer is off or starting the rows that need it are grey, under the notice that says why; Recovery opens always |
| Network mismatch | Fixable **in place while connected** on both (decision 2026-09-12): show the device's network ID against the app's, flag a mismatch, offer a one-tap fix. Android previously detected mismatches only in Device Manager, which is unreachable while connected, so the only route was to disconnect first |
| Commit discipline | No Apply buttons (#144). Toggles and pickers commit on change; text fields commit on focus loss, and also flush on tab switch and on dismissal. A "Sent" badge appears only when actually connected |

## Terminology (both platforms)

The words are fixed in [glossary.md](glossary.md): one word and one exact
meaning per idea, for both apps, the voice and the guides. Look a word up
there before writing a string, and add a line there before inventing one. It
replaces the rules that stood here ("Rocket power", "Rockets via base
station", "focused").

Code, logs and files keep the state strings verbatim from firmware (READY,
PRELAUNCH, INFLIGHT, LANDED… — there is no DESCENT state; descent is
INFLIGHT + the apogee flag, a lesson the virtual rocket's announcer outage
taught on 2026-07-30).

## Back-port queue (Android → iOS)

| Item | Status |
|---|---|
| Flight-event flag chips on the dashboard | **done 2026-07-30** — `FlightEventFlagsView` |
| Sensor-health dot row (one dot per subsystem, green/amber/red/gray = OK/DEGRADED/BAD/NA, name under each dot) | **done 2026-07-30** — `HealthDotRow` replaced the labeled grid inside HealthCardView; the go/no-go banner stays (iOS-only, on the Android queue) |
