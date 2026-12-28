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
| Section order | **iOS layout is canon** (user decision 2026-07-31), one deliberate exception: the power section stays near the top with the full dashboard visible in the OFF state (Android behavior — power on without leaving the screen; iOS still swaps to a battery+PowerOn-only view when off). Order: identity header → staleness banner → state banner → **power** → flight summary (Current/Max) → battery/GNSS/link row → bearing + roster (BS links) → status → flight-event flags → sensor health → pyro → controls → tools. Storage bar lives on the FILES screen (iOS placement), not the dashboard |
| Flight-event flag chips | LAUNCH · BURNOUT · APOGEE · LANDED as chips that **illuminate green** as each event latches (born on Android 2026-07-27; on both platforms since 2026-07-30, same lit green #2E7D32). NO LOG chip on either platform since 2026-07-30 — the Status card owns logging on both |
| State banner | one big colored label; #382 mapping (READY renders as PRELAUNCH); the COLOR alone carries acquiring-vs-ready (orange/green). No text badge under the label (removed 2026-07-31 — "EKF Ready" beside an amber EKF dot read as a contradiction; the sensor dots are the authority on live quality) |
| Staleness: how it is SIGNALLED | **The two platforms mark it differently, and that is settled (2026-09-13), not drift.** Each marks staleness exactly once, so neither silently renders stale data as live — they just pick a different instrument. iOS fades the whole dashboard to 0.5 (`staleOpacity`) and shows its banner **only on base-station links**; Android shows the red banner on **every** link type and fades nothing but the health card (`ReadinessHold.HELD_OPACITY`, #1039). Neither is being converged onto the other: giving Android the global fade would change the appearance of every card on the busiest screen for no information the banner is not already carrying. Recorded because it was re-discovered as a suspected bug during the #624 parity walk and the row below only ever described the banner half |
| Staleness: the banner | worsen-only overlay; **red** banner wording "STALE DATA — link degraded"; never silently show stale values as live. Red is a deliberate divergence from iOS, which renders this orange — reaffirmed 2026-08-12 as a launch-safety signal that should shout. SYNCING is **not** part of it: it is a normal startup state, rendered blue, and used to share the same red as a dead link |
| Pyro tiles | iOS tile form on both platforms (2026-08-09): systemGray5 tile, "CH n" + badge ladder — FIRED beats CONT/NO CONT, which renders only while armed or for 5 s after that tile's Test Continuity tap (single-reveal state), with a TESTING spinner during the 2.5 s cmd-35 round trip; continuity trusted **only** from a LIVE frame (#297 — stale fails safe to NO CONT); per-channel trigger text ("%.1fs after apogee", with a second decimal when the delay has one / "%.0f‹unit› on descent") or "Disabled" from the cmd-20 readback; Test Continuity hidden while armed/fired/INFLIGHT. Android keeps "ARMED" in the section title (deliberate addition atop the iOS form); iOS keeps tap-tile-to-configure (Android edits pyro in Settings) |
| Sensor health | one dot per subsystem, green/**orange**/red/gray = OK/DEGRADED/BAD/NA, **wrapped** into balanced lines of at most six — never a horizontal scroll (iOS 2026-08-22, Android 2026-09-09 #1070: the row count is six core sensors + Storage + one per configured pyro channel, so a two-pyro flight makes nine dots and the trailing ones sat off-screen with nothing to say they existed — on the row that explains a "Do not fly" verdict) |
| Power section | power state text + single action button; **hidden behind the #377 gate** until telemetry confirms state |
| Color semantics | green = good/latched, **orange = degraded/caution**, red = bad/stale-alert, **blue = focused/selected and in-progress**, yellow = marginal (aging but usable), gray = inactive/unknown. Amended 2026-08-12: "amber" was ambiguous once the palette carried both orange and yellow — iOS settles it as orange for the caution rung (`DashboardView.swift:1025`), leaving yellow for genuinely marginal states (prediction 5–30 s old, partial mag-cal coverage). "purple = focused" was Android's own invention recorded a week after iOS had already shipped a blue chip; iOS wins per the design-reference rule |
| Focused rocket | **blue-filled chip** with white content, labeled "focused" (amended 2026-08-12 — was purple; iOS has filled it `Color.blue` since 2026-07-20, `FleetDashboardComponents.swift:144`); unfocused chips sit on the systemGray5 surface and show their live state text |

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
| Screen shape | One settings screen per connected device, branching on device type and power state. **Since rockets and devices (2026-11-27, `docs/plans/rockets-and-devices.md`)** the same screen also opens for a rocket, from the rocket's page, whatever is connected: it edits the rocket, hides what belongs to a board (calibration, radio, network, firmware), and the edits go to the rocket's boards the next time each is connected and powered on. iOS branches four ways (base station / no rocket / rocket off / rocket); Android applies the same guards in the same order |
| Rockets and My Devices | Front page: **Rockets** (every rocket: its settings, recovery, notes, checklist) above **My Devices** (set-up boards, and any other that is in a rocket). A row that stands for a flight computer has the board icon and says Beetle or Mantis; the rocket glyph is for rockets. A board's rocket is picked on the board's page in My Devices or from the dashboard while it is connected, never on the rocket's page |
| Base-station branch | Read-only Current Rocket + Summary, then **Link Mode, LoRa Frequency (read-only), LoRa TX Power**, then Network, then Firmware. iOS is canon for this order. These three radio settings are **base-station-only on both platforms**: cmd 17 is refused by rocket-side firmware, and the whole auto-apply path gates on `notBaseStation` |
| Rocket branch layout | **Deliberate divergence (decision 2026-09-12):** iOS uses a four-way segmented picker (General / Control / Camera / Pyro); Android uses one long scroll. A scrolling settings page is idiomatic on Android and the shipped screen works — this is the "difficult or unnatural" exemption, not drift. Content and order within the scroll still follow iOS |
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
