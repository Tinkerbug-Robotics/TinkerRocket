//
//  SettingsView.swift
//  TinkerRocketApp
//
//  A rocket's settings (issues #132, #915): those of the rocket the connected
//  board flies in, or of a rocket opened from its page.  An edit here is an
//  explicit user act: it is saved to the rocket (`RocketProfileStore.edit`),
//  and the syncer sends it to the rocket's boards, the connected one at once.
//  Nothing here sends a setting itself.
//
//  LoRa frequency / TX power stay device/BS-side (not a rocket's) and are
//  shown here read-only / BS-only.
//

import SwiftUI
import Combine

struct SettingsView: View {
    /// The device Settings was opened on. Only its peripheral is used; the
    /// screen itself runs on the fleet's live instance (see body).
    let device: BLEDevice
    /// Edit THIS rocket's settings (docs/plans/rockets-and-devices.md), opened
    /// from its page. `device` is then a stand-in that is never connected.
    /// nil: the settings of the rocket the connected board flies in.
    var rocketId: UUID? = nil
    @EnvironmentObject var fleet: BLEFleet   // injected by DashboardView

    /// BLEFleet replaces the BLEDevice on every disconnect/reconnect, and an
    /// out-computer flash ends in the OC's reboot. Held directly, the opened
    /// instance went dead: the Version row kept the old firmware, "Update
    /// firmware…" stayed disabled, and no edit reached the board until Settings
    /// was reopened (2026-10-16). Resolved here, like FirmwareUpdateView does,
    /// so that it holds for whoever presents this.
    var body: some View {
        SettingsContent(device: rocketId == nil ? fleet.liveDevice(for: device) : device,
                        openedRocketId: rocketId)
    }
}

private struct SettingsContent: View {
    /// The fleet's live instance, swapped in by SettingsView after a
    /// reconnect. The @State below (tab, the LoRa switches) survives the swap;
    /// only what is read off the device changes. The fields go until the board
    /// is read again, and the one being typed in is saved then, as when it is
    /// left.
    @ObservedObject var device: BLEDevice
    /// See SettingsView.rocketId.
    let openedRocketId: UUID?
    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var syncer: ActiveRocketSyncer
    @EnvironmentObject var fleet: BLEFleet
    @Environment(\.dismiss) var dismiss
    /// Whole-rocket updates started on this phone: an unfinished one locks
    /// the flight computer's settings (SettingsAccess.firmwareUpdating).
    @ObservedObject private var rocketUpdates = RocketUpdateStore.shared

    /// Opened from a rocket's page: device-state sections hide.
    private var offline: Bool { openedRocketId != nil }

    /// The rocket whose settings these are. nil: the connected board is in
    /// none (or a base station).
    private var rocketId: UUID? { openedRocketId ?? store.rocketOfBoard(unitID) }

    /// The connected board. After a reconnect the rebuilt device says only a
    /// moment later which one it is: the same one.
    private var unitID: String { device.unitID.isEmpty ? lastUnitID : device.unitID }
    @State private var lastUnitID = ""

    /// The boards these settings are for: the connected one, or all that fly
    /// in the rocket.
    private var boards: [String] { openedRocketId.map(store.boards(in:)) ?? [unitID] }

    /// What the board has, or the boards of a rocket opened from its page
    /// (AppEdition.swift). After a reconnect, what My Devices has of the board
    /// until it says which one it is.
    private var features: AppFeatures {
        offline || device.unitID.isEmpty
            ? AppFeatures(families: fleet.knownDevices.families(boards)) : device.features
    }

    // App-wide display-unit preference (#160).  The picker lives on the
    // dashboard (front screen); this is read here only to show/edit the pyro
    // "altitude on descent" field in the chosen unit.  Display-layer only —
    // logs, exports, and the wire protocol stay SI.
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    /// The settings the text fields were filled from (`fill`): what is still
    /// on screen as it was filled in was not typed.
    @State private var filled = RocketProfile.makeDefault(name: "")

    // Editable string fields — parsed on focus loss, not per keystroke.
    @State private var sBias1 = ""
    @State private var sBias2 = ""
    @State private var sBias3 = ""
    @State private var sBias4 = ""
    @State private var sServoHz = ""
    @State private var sServoMinUs = ""
    @State private var sServoMaxUs = ""
    @State private var sFinTravelDeg = ""
    @State private var sPidKp = ""
    @State private var sPidKi = ""
    @State private var sPidKd = ""
    @State private var sPidMinCmd = ""
    @State private var sPidMaxCmd = ""
    @State private var sRollDelayMs = ""
    @State private var sRollMinSpeed = ""
    @State private var savedRollUsesAngle: Bool? = nil
    @State private var savedOrientCode: UInt8? = nil
    @State private var sRateCapDps = ""
    @State private var sKpAngle = ""
    @State private var sIntegralSep = ""
    @State private var sPnTargetAlt = ""
    @State private var sPnNavGain = ""
    @State private var sPnMaxAccel = ""
    @State private var sPnAccelToFin = ""
    @State private var sPnMaxFin = ""
    @State private var sPnMinSpeed = ""
    @State private var sPnKpPos = ""
    @State private var sPnKdVel = ""
    @State private var sPnTiltBoost = ""
    @State private var sPnTiltCoast = ""

    /// Flight stabilization's Reverse Drift Cast sheet (docs/plans/rockets-and-devices.md).
    @State private var showReverseDriftCast = false

    // Roll waypoints edited as strings; committed to the rocket on change.
    @State private var rollWaypoints: [WaypointFields] = []

    /// A roll waypoint's two fields.
    private struct WaypointFields: Equatable {
        var time: String
        var angle: String
        /// What they were filled from.
        private let filled: RollWaypoint

        init(_ w: RollWaypoint) {
            time = trimFloat(w.timeSeconds)
            angle = trimFloat(w.angleDeg)
            filled = w
        }

        /// The waypoint they say. A field that is no number keeps the one it
        /// was filled from.
        var waypoint: RollWaypoint {
            var w = filled
            w.timeSeconds = Self.number(time) ?? w.timeSeconds
            w.angleDeg = Self.number(angle) ?? w.angleDeg
            return w
        }

        /// A comma is read as the decimal point, as in the pyro fields: the
        /// decimal pad has one in many countries.
        private static func number(_ text: String) -> Float? {
            Float(text.trimmingCharacters(in: .whitespaces).replacingOccurrences(of: ",", with: "."))
                .flatMap { $0.isFinite ? $0 : nil }
        }
    }

    // Pyro trigger values edited as strings (seconds or meters by mode).
    @State private var sPyroValue: [String] = ["", "", "", ""]
    // Each channel's max tilt when it fires, whole degrees (shown for an
    // ascent mode).
    @State private var sPyroTilt: [String] = ["", "", "", ""]
    // Each channel's max tilt since launch, whole degrees (shown for an
    // ascent mode).
    @State private var sPyroTiltEver: [String] = ["", "", "", ""]
    // Each channel's min height above the pad and min climb rate, whole
    // units of the display unit (shown for an ascent mode).
    @State private var sPyroMinHeight: [String] = ["", "", "", ""]
    @State private var sPyroMinClimb: [String] = ["", "", "", ""]
    // Each channel's delay until: the predicted tilt, whole degrees, and the
    // max delay, seconds (shown for an ascent mode with it on).
    @State private var sPyroUntilTilt: [String] = ["", "", "", ""]
    @State private var sPyroUntilMax: [String] = ["", "", "", ""]

    // Recovery descent profile edited as strings (#191).  App-only fields:
    // consumed by the live landing predictor and Drift Cast, never sent to
    // the flight computer.
    @State private var sDrogueRate = ""
    @State private var sMainRate = ""
    @State private var sMainDeployAlt = ""
    @State private var sApogee = ""

    // GNSS antenna offset (cmd 81), in the board's own axes, edited as
    // strings and sent when the three fields lose focus. `antennaDraft`: the
    // picker says Measured but nothing is sent yet — zeros would tell the
    // filter the antenna sits on the IMU, so the numbers come first, and the
    // fields start empty. `antennaTyped`: typing not yet sent; until the user
    // types, an empty field is no error.
    @State private var sAntX = ""
    @State private var sAntY = ""
    @State private var sAntZ = ""
    @State private var antennaDraft = false
    @State private var antennaTyped = false

    // Drives the full-screen pyro test-fire cover.  (The per-channel continuity
    // readout state lives in the PyroChannelTestControls child view.)
    @State private var pyroTest: PyroTestRun?

    /// A test fire, held on the link it was started on. The screen follows
    /// the fleet's live instance, but a test must not: if its link drops
    /// before T-0, PyroTestView aborts ("Link lost before fire", #292), and
    /// following would send the fire over the rebuilt link instead — after a
    /// continuity check and a focus latch made on the old one. Closing the
    /// test and opening it again starts one on the live link.
    private struct PyroTestRun: Identifiable {
        let channel: Int
        let device: BLEDevice
        var id: Int { channel }
    }

    /// Screens pushed by value rather than by destination (see body).
    private enum Screen: Hashable {
        case firmwareUpdate
        case network
    }

    /// What was changed here since the rocket's settings were opened, for the
    /// note about its other boards.
    @State private var changedHere: Set<ConfigGroup> = []

    // "Sent" feedback in section headers.
    @State private var servoApplied = false
    @State private var pidApplied = false
    @State private var rollControlApplied = false
    @State private var flightStabilizationApplied = false
    @State private var finApplied = false
    @State private var pyroApplied = false

    // LoRa TX power (BS only) — hydrated from rocketConfig, debounced send.
    @State private var txPowerDbm: Int = 12
    @State private var txPowerSendWork: DispatchWorkItem?

    // #150: link mode (BS only) — device state, NOT a rocket's setting.  The
    // picker pushes cmd 17 on change; hydration from the lhd readback
    // snaps it back if the firmware refuses (e.g. lhdw == 0).
    @State private var linkModeHopping = false
    // A hop DISABLE commits ~1.5 s after the tap (the BS drains its uplink
    // retries on the hop channel first) — readbacks arriving inside that
    // window still say "hopping" and would flip the picker back against
    // the user's tap.  Hold hydration briefly after a tap; the commit
    // readback lands after the hold and settles the true state.
    @State private var linkModeTouchedAt: Date?
    private static let linkModeHydrationHoldS: TimeInterval = 3.0

    // "LoRa off" — device state (rocket NVS), NOT a rocket's setting, so it
    // hydrates from the ltxd readback exactly like link mode above.  Same
    // tap-hold trick for the same reason: the firmware answers with a full
    // config readback, and one already in flight when the toggle is tapped
    // would flip it back under the user's finger.
    @State private var loraTxOff = false
    @State private var loraTxTouchedAt: Date?
    private static let loraTxHydrationHoldS: TimeInterval = 3.0

    // Transmit slots (BS only, three rockets on one base station) — device
    // state on the base station, hydrated from its "lts" readback with the
    // same tap-hold as link mode. Defaults on, like the firmware.
    @State private var txSlotsOn = true
    @State private var txSlotsTouchedAt: Date?
    private static let txSlotsHydrationHoldS: TimeInterval = 3.0

    @FocusState private var focusedField: EditField?
    @State private var lastFocusedField: EditField?

    // Settings are grouped into tabs (one panel at a time) on phone screens
    // (#132 / #147).  Switching a tab flushes the leaving tab's pending edit.
    // General is first + the default landing tab — it's where active rocket
    // info and calibration live, which most users want on entry.
    @State private var tab: SettingsTab = .general
    private enum SettingsTab: String, CaseIterable {
        case general = "General"
        case control = "Control"
        case camera = "Camera"
        case pyro = "Pyro"
    }

    /// The tabs this rocket has (AppEdition.swift): no Control tab without
    /// fin servos, no Camera tab without a camera port — the Beetle has
    /// neither, and the store edition shows neither.
    private func tabShown(_ t: SettingsTab) -> Bool {
        switch t {
        case .control: return features.finControl
        case .camera:  return features.camera
        case .general, .pyro: return true
        }
    }
    private var visibleTabs: [SettingsTab] { SettingsTab.allCases.filter(tabShown) }
    /// The tab on screen. A rocket's identity arrives after the sheet opens,
    /// so a tab picked before it can turn out to be one this board lacks:
    /// that lands on General rather than on a tab with no button.
    private var shownTab: SettingsTab { tabShown(tab) ? tab : .general }
    private var shownTabBinding: Binding<SettingsTab> {
        Binding(get: { shownTab }, set: { tab = $0 })
    }

    private var currentFreqMHz: Float { device.rocketConfig?.loraFreqMHz ?? 915.0 }

    /// What this sheet may offer right now (SettingsAccess.swift has the rule
    /// and why).  The flight computer's settings need it running: with its rail
    /// off or its boot unfinished, the OC's #366 queue HOLDS the writes and
    /// drains them much later, out of order, or not at all.  The out computer's
    /// own settings and the firmware update never go through the flight
    /// computer, so they stay — above all the update, which is how a flight
    /// computer that cannot finish booting gets a working image.
    private var access: SettingsAccess {
        SettingsAccess.evaluate(isConnected: device.isConnected,
                                isBaseStation: device.isBaseStation,
                                hasReceivedTelemetry: device.hasReceivedTelemetry,
                                pwrPinOn: device.telemetry.pwr_pin_on,
                                state: device.telemetry.state,
                                bootStepReported: device.telemetry.fc_boot_step != nil,
                                firmwareUpdateHeld: rocketUpdates.holdsSettings(
                                    unitID: device.unitID,
                                    runningOC: device.firmwareVersion,
                                    runningFC: device.fcFirmwareVersion))
    }

    /// Convenience: the rocket's settings, or a throwaway default so getters
    /// have something to read while there is no rocket.  Writes always go
    /// through `edit`, which then does nothing.
    private var profile: RocketProfile { store.settings(of: rocketId) ?? RocketProfile.makeDefault(name: "") }

    /// The rocket these settings belong to (recovery lives on it).
    private var rocket: Rocket? { store.rocket(rocketId) }

    /// Editing a rocket shows its name as the title; otherwise generic.
    private var navTitle: String { rocket?.name ?? (device.isBaseStation ? "Base Station Settings" : "Settings") }

    /// Whether the rocket's settings can be shown as the connected board's.
    /// Until it is matched they may still change to what it reports. With the
    /// link gone they are the rocket's to edit, sent when a board is back.
    private var settingsReady: Bool {
        rocketId != nil && access.allowsFlightComputerSettings
            && (!device.isConnected || syncer.isMatched(device))
    }

    /// The same for the pyro channels: the limits of one that fires on the way
    /// up may come after the rest.
    private var pyroReady: Bool { offline || !device.isConnected || syncer.isPyroMatched(device) }

    // MARK: - Focus-driven self-apply (#144)

    private enum EditField: Hashable {
        case bias1, bias2, bias3, bias4, servoHz, servoMin, servoMax, finTravel
        case pidKp, pidKi, pidKd, pidMin, pidMax
        case rollDelay
        case rollMinSpeed
        case rateCap
        case kpAngle
        case integralSep
        case guidTargetAlt, guidNavGain, guidMaxAccel, guidAccelToFin, guidMaxFin, guidMinSpeed
        case guidKpPos, guidKdVel
        case guidTiltBoost, guidTiltCoast
        case wpTime(Int), wpAngle(Int)
        case pyroValue(Int)   // ch index 0..3
        case pyroTilt(Int)    // ch index 0..3: max tilt when it fires
        case pyroTiltEver(Int) // ch index 0..3: max tilt since launch
        case pyroMinHeight(Int) // ch index 0..3: min height above the pad
        case pyroMinClimb(Int)  // ch index 0..3: min climb rate
        case pyroUntilTilt(Int) // ch index 0..3: delay until's predicted tilt
        case pyroUntilMax(Int)  // ch index 0..3: delay until's max delay
        case drogueRate, mainRate, mainDeployAlt, apogee
        case antennaX, antennaY, antennaZ
    }

    /// Fin-angle range implied by the pulse + travel fields as they are being
    /// edited. The endpoint angles are derived, never typed (#449); showing them
    /// live is what makes narrowing the pulse range visibly narrow the fins —
    /// the mismatch this used to silently allow flew as a 2× calibration error.
    @ViewBuilder private var finCalibrationReadout: some View {
        let mn = parseDouble(sServoMinUs, fallback: Double(profile.servoMinUs))
        let mx = parseDouble(sServoMaxUs, fallback: Double(profile.servoMaxUs))
        let travel = parseDouble(sFinTravelDeg, fallback: Double(profile.finTravelDeg))
        let span = mx - mn
        HStack {
            Text("Fin Range")
            Spacer()
            if span <= 0 {
                Text("Max Pulse must exceed Min Pulse")
                    .foregroundColor(.red)
            } else {
                Text(String(format: "%+.1f\u{00B0} \u{2026} %+.1f\u{00B0}   (%.3f\u{00B0}/\u{00B5}s)",
                            -travel / 2.0, travel / 2.0, travel / span))
                    .foregroundColor(.secondary)
                    .monospacedDigit()
            }
        }
        .font(.subheadline)
    }

    private enum EditGroup: CaseIterable {
        case servo, pid, rollControl, flightStabilization, rollWaypoints, pyro, recovery, antennaOffset
    }

    private func group(of field: EditField?) -> EditGroup? {
        switch field {
        case .bias1, .bias2, .bias3, .bias4, .servoHz, .servoMin, .servoMax, .finTravel: return .servo
        case .pidKp, .pidKi, .pidKd, .pidMin, .pidMax: return .pid
        case .rollDelay, .rollMinSpeed, .rateCap, .kpAngle, .integralSep: return .rollControl
        case .guidTargetAlt, .guidNavGain, .guidMaxAccel, .guidAccelToFin, .guidMaxFin, .guidMinSpeed,
             .guidKpPos, .guidKdVel, .guidTiltBoost, .guidTiltCoast: return .flightStabilization
        case .wpTime, .wpAngle: return .rollWaypoints
        case .pyroValue, .pyroTilt, .pyroTiltEver, .pyroMinHeight, .pyroMinClimb,
             .pyroUntilTilt, .pyroUntilMax: return .pyro
        case .drogueRate, .mainRate, .mainDeployAlt, .apogee: return .recovery
        case .antennaX, .antennaY, .antennaZ: return .antennaOffset
        case nil: return nil
        }
    }

    private func applyGroup(_ g: EditGroup) {
        switch g {
        case .servo: applyServoConfig()
        case .pid: applyPIDConfig()
        case .rollControl: applyRollControlConfig()
        case .flightStabilization: applyFlightStabilizationConfig()
        case .rollWaypoints: applyRollProfile()
        case .pyro: applyPyroConfig()
        case .recovery: applyRecoveryConfig()
        case .antennaOffset: applyAntennaOffset()
        }
    }

    private func handleFocusChange(_ newField: EditField?) {
        let previous = lastFocusedField
        lastFocusedField = newField
        if let leftGroup = group(of: previous), leftGroup != group(of: newField) {
            applyGroup(leftGroup)
        }
    }

    private func flushPendingEdits() {
        if let g = group(of: lastFocusedField) { applyGroup(g) }
        lastFocusedField = nil
    }

    var body: some View {
        // A NavigationStack, with the firmware screen pushed by value. The
        // Form below picks its layout from the device, and that changes while
        // the firmware screen is up: a reconnect hands Settings a rebuilt
        // BLEDevice, which may read `.unknown` until its identity readback or
        // report the rail off in its first frame, and a flight computer flash
        // reboots the FC, whose settings are swapped out until it runs again.
        // A destination link is popped when its row moves to another branch of
        // the Form (seen in the simulator, 2026-10-16); a value on the stack
        // is not. The firmware flow always meets one of these: every flash
        // ends in a reboot.
        NavigationStack {
            Form {
                if !device.isBaseStation { ChangesUnsavedSection() }
                // Firmware update is the device's. A base station and a board
                // in no rocket have no tab bar, so they each carry a
                // single firmwareSection here. With a rocket's settings it
                // lives inside generalSections so it shows on the General tab
                // only, not duplicated across every tab (#314).
                if offline && rocket == nil {
                    Text("This rocket was deleted.").foregroundColor(.secondary)
                } else if let openedRocketId {
                    Section { OpenedRocketNotes(rocketId: openedRocketId, boards: boards, owned: profile.owned) }
                    rocketSettingsSections
                } else if device.isBaseStation {
                    baseStationSections
                    firmwareSection
                } else if rocketId == nil && !device.unitID.isEmpty {
                    WhichRocketSection(device: device)
                    // What is the board's own, whichever rocket it goes in.
                    switch access {
                    case .full, .rocketOff: calibrationSection
                    case .firmwareUpdating: FirmwareUpdateHeldSection()
                    case .flightComputerNotRunning: FlightComputerNotRunningSection(device: device)
                    }
                    radioSection
                    firmwareSection
                } else if settingsReady {
                    rocketSettingsSections
                } else {
                    // Swap the flight computer's sections out rather than
                    // covering the sheet: firmwareSection lives inside
                    // rocketSettingsSections (#314), and the full-sheet
                    // "Initializing…" overlay this replaces took Firmware Update
                    // down with it, so an FC stuck in its boot locked out its
                    // own fix. What the out computer answers by itself stays.
                    RocketSyncSection(device: device)
                    switch access {
                    case .firmwareUpdating: FirmwareUpdateHeldSection()
                    case .rocketOff: rocketOffSection
                    case .flightComputerNotRunning: FlightComputerNotRunningSection(device: device)
                    // Not matched yet: the sync section says it is being read.
                    case .full: EmptyView()
                    }
                    // Nothing below goes through the flight computer: the out
                    // computer's own radio and network ID (radioSection carries
                    // both), the firmware update, and the descent profile,
                    // which never leaves the app.
                    radioSection
                    firmwareSection
                    if rocket != nil { recoverySection }
                }
            }
            .navigationTitle(navTitle)
            .navigationDestination(for: Screen.self) { screen in
                switch screen {
                case .firmwareUpdate: FirmwareUpdateView(device: device)
                case .network: NetworkView(fleet: fleet)
                }
            }
            .toolbar {
                ToolbarItem(placement: .navigationBarTrailing) {
                    Button("Done") { dismiss() }
                }
                ToolbarItemGroup(placement: .keyboard) {
                    Spacer()
                    Button("Done") {
                        UIApplication.shared.sendAction(
                            #selector(UIResponder.resignFirstResponder),
                            to: nil, from: nil, for: nil)
                    }
                }
            }
            // In view on every tab, under the field that was just left.
            .safeAreaInset(edge: .bottom, spacing: 0) {
                if let savedNote, focusedField == nil {
                    Text(savedNote)
                        .font(.caption).foregroundColor(.secondary)
                        .frame(maxWidth: .infinity, alignment: .leading)
                        .padding(.horizontal).padding(.vertical, 10)
                        .background(.bar)
                }
            }
            .onChange(of: savedNote) {
                if let note = $0 { UIAccessibility.post(notification: .announcement, argument: note) }
            }
            .onAppear { fillAll() }
            .onReceive(device.$unitID) { if !$0.isEmpty { lastUnitID = $0 } }
            // Test Pyro Channel (from the Pyro tab) presents the same full-screen
            // test-fire flow the dashboard uses.
            .fullScreenCover(item: $pyroTest) { run in
                PyroTestView(device: run.device, channel: run.channel)
            }
            // Another rocket: what is half typed was for the one before.
            .onChange(of: rocketId) { _ in
                lastFocusedField = nil
                focusedField = nil
                changedHere = []
                fillAll()
            }
            // The board was read, an edit saved, or Drift Cast changed the
            // recovery: the fields follow, but for the group being typed in.
            .onChange(of: store.settings(of: rocketId)) { _ in fillUntouched() }
            .onChange(of: rocket) { _ in fillUntouched() }
            // Leaving a tab commits its pending text edit; refilling then snaps
            // any unparseable input back to the last saved (valid) value.
            .onChange(of: tab) { _ in
                flushPendingEdits()
                fillAll()
            }
            .onChange(of: focusedField) { handleFocusChange($0) }
            // Flipping the unit picker reformats the altitude pyro field from
            // the canonical (metres) stored value into the new unit.  Refill
            // (not flush) so a mid-edit value isn't re-parsed in the wrong unit.
            .onChange(of: unitSystem) { _ in fill(.pyro) }
            .onDisappear { flushPendingEdits() }
            .onReceive(device.$rocketConfig.compactMap { $0 }) { cfg in
                // Only device-owned LoRa state is hydrated from readback here:
                // every other setting is the rocket's, which the syncer reads.
                // #150: skip lhd hydration inside the post-tap hold window
                // (see linkModeTouchedAt) so mid-drain readbacks can't flip
                // the picker against the user's tap.
                if let hd = cfg.loraHopDisabled,
                   linkModeTouchedAt.map({ Date().timeIntervalSince($0) > Self.linkModeHydrationHoldS }) ?? true {
                    linkModeHopping = !hd
                }
                // The power of the link mode on screen (hopping: "lhp").
                if let pwr = reportedTxPowerDbm(cfg) { txPowerDbm = pwr }
                // Same hold rule for the "LoRa off" switch.  nil (firmware
                // without the setting) leaves the switch showing ON rather
                // than inventing an OFF the rocket never reported.
                if let txd = cfg.loraTxDisabled,
                   loraTxTouchedAt.map({ Date().timeIntervalSince($0) > Self.loraTxHydrationHoldS }) ?? true {
                    loraTxOff = txd
                }
                if let lts = cfg.loraTxSlots,
                   txSlotsTouchedAt.map({ Date().timeIntervalSince($0) > Self.txSlotsHydrationHoldS }) ?? true {
                    txSlotsOn = lts
                }
            }
        }
    }

    // MARK: - Base station (read-only display)

    @ViewBuilder
    private var baseStationSections: some View {
        FollowedRocketSections(station: device, known: fleet.knownDevices)

        // The network ID rides inside, right after the region.
        loRaSections
    }

    // #150: Network (restored from #136, with the drift bug fixed).  The
    // app stores the human-friendly name; the DEVICE's readback nid
    // (config_identity) is the truth about what's on the air.  The old UI
    // displayed only the app-local @AppStorage copy, which is exactly what
    // made the #133 nid drift undebuggable — hence the mismatch badge and
    // one-tap sync against the readback.
    @ViewBuilder
    private var networkSection: some View {
        Section(header: Text("Network"), footer: Text(networkFooter)) {
            HStack {
                Text(NetworkCopy.yourNetwork)
                Spacer()
                Text(appNetworkName.isEmpty ? NetworkCopy.notSet : appNetworkName)
                    .foregroundColor(.secondary)
                    .multilineTextAlignment(.trailing)
                Text("ID: \(appNetworkID)")
                    .foregroundColor(.secondary)
                    .font(.system(.body, design: .monospaced))
            }
            HStack {
                Text(NetworkCopy.thisDevice)
                Spacer()
                if deviceNidMismatch {
                    Image(systemName: "exclamationmark.triangle.fill")
                        .foregroundColor(.orange)
                }
                Text("ID: \(device.networkID)")
                    .foregroundColor(deviceNidMismatch ? .orange : .secondary)
                    .font(.system(.body, design: .monospaced))
            }
            if deviceNidMismatch {
                Button("Set device to \"\(appNetworkName)\" (ID \(appNetworkID))") {
                    // Route through the known-device registry (the single
                    // writer for identity edits) so the My Devices record
                    // updates immediately, not only via the readback echo.
                    if let store = device.fleet?.knownDevices {
                        store.setNetworkID(UInt8(clamping: appNetworkID),
                                           for: device.unitID, pusher: device)
                    } else {
                        device.sendSetNetworkID(UInt8(clamping: appNetworkID))
                    }
                }
                .disabled(!device.isConnected)
            }
            // The page where the name and the ID are changed and every board
            // is listed (NetworkView). Always here, so the screen that shows a
            // network problem leads to the fix. By value: see `Screen`.
            NavigationLink(value: Screen.network) {
                Label(NetworkCopy.changeNetwork, systemImage: "pencil")
            }
        }
    }

    // Firmware update entry. Shown for any connected device (#8): Phase 2
    // shipped it BS-only; Phase 3 added the Out Computer firmware side, so the
    // entry is no longer gated on isBaseStation. (The connected device is
    // always a BS or OC — the FC has no BLE radio. Phase 4 will add an
    // FC-relay target picker when connected to an OC.)
    @ViewBuilder
    private var firmwareSection: some View {
        Section(header: Text("Firmware")) {
            HStack {
                Text("Version")
                Spacer()
                Text(device.firmwareVersion.isEmpty ? "(not reported)" : device.firmwareVersion)
                    .font(.body.monospaced())
                    .foregroundColor(.secondary)
                    .lineLimit(1)
                    .truncationMode(.middle)
            }
            // By value, so a reconnect that changes the Form's layout can't
            // pop the screen mid-update (see body).
            NavigationLink(value: Screen.firmwareUpdate) {
                Label("Update firmware…", systemImage: "arrow.up.circle")
            }
            .disabled(!device.isConnected)

            // #974: the firmware version above traces a board to its source;
            // this does the same for the app.  Sits beside it deliberately —
            // when a flight looks wrong, "which builds produced this?" is one
            // question, not two.
            HStack {
                Text("App build")
                Spacer()
                Text(AppBuildStamp.description)
                    .font(.body.monospaced())
                    .foregroundColor(.secondary)
                    .lineLimit(1)
                    .truncationMode(.middle)
            }
        }
    }

    @ViewBuilder
    private var loRaSections: some View {
        // The region decides the band, the power limit and whether the
        // transmitter runs at all, so it comes first.
        LoraRegionSection(device: device)

        // The network ID decides whether two boards hear each other at all,
        // so it sits with the radio settings, not under them (2026-12-11: a
        // rocket on 153 and a base station on 240, and the user found the
        // fix only by scrolling past every LoRa section).
        networkSection

        // #150: Fixed vs Hopping link-mode picker.  Applies on change (no
        // Apply button, #144); non-focusable control keeps this section
        // safe next to live readback (#361).
        Section(header: Text("Link Mode"), footer: Text(linkModeFooter)) {
            Picker("Link Mode", selection: linkModeBinding) {
                Text("Fixed Channel").tag(false)
                Text("Frequency Hopping").tag(true)
            }
            .pickerStyle(.segmented)
            .disabled(device.autoApplyRefusalReason() != nil ||
                      (hopUnavailable && !linkModeHopping))
        }

        // Three rockets, one base station: each rocket transmits in its own
        // third of the 500 ms period. Next to link mode because it only
        // applies in one of them: hidden while hopping, where the base station
        // never assigns slots and the rocket refuses them. The setting is kept
        // and shows again on Fixed Channel.
        if device.isBaseStation && !linkModeHopping {
            Section(header: Text("Transmit Slots"), footer: Text(txSlotsFooter)) {
                Toggle("Transmit Slots", isOn: txSlotsBinding)
                    .disabled(!txSlotsSupported || !device.isConnected)
            }
        }

        Section(header: Text("LoRa Frequency"),
                footer: Text("Both devices start on the factory channel and should report the same frequency.")) {
            HStack {
                Text("Current")
                Spacer()
                Text(String(format: "%.2f MHz", currentFreqMHz))
                    .foregroundColor(.secondary)
                    .font(.system(.body, design: .monospaced))
            }
        }

        Section(header: Text("LoRa TX Power"), footer: txPowerFooter) {
            Stepper(value: $txPowerDbm, in: -9...22) {
                HStack {
                    Text("Power")
                    Spacer()
                    Text("\(txPowerDbm) dBm")
                        .foregroundColor(.secondary)
                        .font(.system(.body, design: .monospaced))
                }
            }
            // While hopping a change goes as cmd 18 (decided 2026-12-11),
            // which works mid-hop; base station firmware from before it
            // reports no "lhp" and keeps power locked while hopping (cmd 10 is
            // refused mid-hop and would snap back).
            .disabled(device.autoApplyRefusalReason() != nil || (linkModeHopping && !hopPowerSupported))
            .onChange(of: txPowerDbm) { scheduleTxPowerSend($0) }
            // A tap on Link Mode shows that mode's power at once: every
            // readback carries both ("lpw" and "lhp").
            .onChange(of: linkModeHopping) { _ in
                if let cfg = device.rocketConfig, let pwr = reportedTxPowerDbm(cfg) { txPowerDbm = pwr }
            }
        }
    }

    // MARK: - Rocket settings

    @ViewBuilder
    private var rocketSettingsSections: some View {
        Section {
            Picker("Group", selection: shownTabBinding) {
                ForEach(visibleTabs, id: \.self) { Text($0.rawValue).tag($0) }
            }
            .pickerStyle(.segmented)
        }

        // Each tab's content behind its own AnyView. Without that, this
        // property's type holds every tab's whole view tree, and on an iPhone
        // the Swift runtime overflowed the main thread's stack working out
        // that type: the app crashed on opening Settings once #1938 added the
        // pyro channels' ascent rows. The simulator's main thread has a
        // bigger stack, so it didn't show there.
        switch shownTab {
        case .control:  AnyView(controlSections)
        case .camera:   AnyView(cameraSections)
        case .pyro:     AnyView(pyroSections)
        case .general:  AnyView(generalTab)
        }
    }

    @ViewBuilder
    private var generalTab: some View {
        // The sync section (status, calibration prompts, Send All): here
        // since the Rockets screen became only the picker (2026-12-05).
        // General is where the landing tab and the calibrations are.
        if !offline { RocketSyncSection(device: device) }
        // #150: the network surface must exist on ROCKETS too — the
        // cmd-41 sync only reaches the device the app is connected
        // to, so a drifted rocket nid would otherwise be visible only
        // as the BS's rising drop counter, with no in-app fix. It is in
        // radioSection, beside the region (generalSections, connected).
        generalSections
    }

    @ViewBuilder
    private var controlSections: some View {
        servoEnableSection
        gated(pidGainsSection, .pid)
        gated(servoSection, .servo)
        gated(controlModeSection)
        // The mode's own, and what the rocket would refuse of the other's:
        // that is not sent either until it is changed.
        if profile.flightStabilizationEnabled || refused(.flightStabilization) {
            // Roll Control's Activation Speed is in it, too.
            gated(flightStabilizationSection, .flightStabilization, .rollControl)
        }
        if !profile.flightStabilizationEnabled || refused(.rollControl) || refused(.rollProfile) {
            gated(rollControlSection, .rollControl, .rollProfile)
        }
        gated(finLayoutSection)
    }

    /// A section of what only ever reaches the fins through the servo driver:
    /// with servo control off it is all inert — the bench jog included, since
    /// it cannot move a servo the FC never writes to. Dimmed and locked rather
    /// than removed: the values stay readable for a preflight check, and a tab
    /// that collapses to a single row reads as broken rather than as switched
    /// off. Open all the same while the rocket would refuse one of its
    /// `groups`: the red line under them asks for a change.
    private func gated<Content: View>(_ section: Content, _ groups: ConfigGroup...) -> some View {
        let locked = !profile.servoControlEnabled && !groups.contains { refused($0) }
        return section.disabled(locked).opacity(locked ? 0.5 : 1)
    }

    /// The master switch for everything else on this tab, so it sits alone at
    /// the top of it rather than buried mid-way down the Servo section.  Plain
    /// header, no "Sent" badge: borrowing `servoApplied` would flash "Sent"
    /// here every time the servo CALIBRATION group applied.
    private var servoEnableSection: some View {
        Section(header: Text("Servo Control")) {
            Toggle("Enable Servo Control", isOn: bind(\.servoControlEnabled))
            Text(profile.servoControlEnabled
                ? "The flight computer drives the fin servos and uses the settings below."
                : "The fins never move: no roll control, flight stabilization or bench jog. The settings below are kept but do nothing.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    private var pidGainsSection: some View {
        Section(header: configHeader("PID Gains", applied: pidApplied)) {
            stringRow("Kp", text: $sPidKp, field: .pidKp, decimal: true)
            stringRow("Ki", text: $sPidKi, field: .pidKi, decimal: true)
            stringRow("Kd", text: $sPidKd, field: .pidKd, decimal: true)
            Text("Roll-rate PID, in fin degrees per \u{00B0}/s of roll-rate error. Kp sets authority, Ki trims out a steady spin, Kd is usually 0.")
                .font(.caption).foregroundColor(.secondary)
            stringRow("Min Deflection", text: $sPidMinCmd, field: .pidMin, unit: "deg")
            stringRow("Max Deflection", text: $sPidMaxCmd, field: .pidMax, unit: "deg")
            Text("Limits commanded fin deflection. Keep it within the fin range set under Servo.")
                .font(.caption).foregroundColor(.secondary)
            refusedRow(.pid)
            Toggle("Velocity Gain Scheduling", isOn: bind(\.gainScheduleEnabled))
            Text("Scales the gains by (V_ref/V)\u{00B2} to keep fin authority steady as speed changes. Off uses fixed gains.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    private var servoSection: some View {
        Section(header: configHeader("Servo", applied: servoApplied)) {
            stringRow("Servo 1", text: $sBias1, field: .bias1)
            stringRow("Servo 2", text: $sBias2, field: .bias2)
            stringRow("Servo 3", text: $sBias3, field: .bias3)
            stringRow("Servo 4", text: $sBias4, field: .bias4)
            Text("Pulse trim (\u{00B5}s) per servo, so a zero command holds each fin straight.")
                .font(.caption).foregroundColor(.secondary)
            stringRow("Frequency", text: $sServoHz, field: .servoHz, unit: "Hz")
            stringRow("Min Pulse", text: $sServoMinUs, field: .servoMin, unit: "\u{00B5}s")
            stringRow("Max Pulse", text: $sServoMaxUs, field: .servoMax, unit: "\u{00B5}s")
            stringRow("Fin Travel", text: $sFinTravelDeg, field: .finTravel, unit: "deg")
            finCalibrationReadout
            Text("From the servo datasheet: the pulse endpoints and the total fin travel between them (servo travel \u{00D7} linkage ratio). Narrowing the pulse range narrows the fins.")
                .font(.caption).foregroundColor(.secondary)
            refusedRow(.servo)
        }
    }

    /// Under a section's values, when the rocket would refuse them.
    @ViewBuilder
    private func refusedRow(_ group: ConfigGroup) -> some View {
        if let text = SettingsLimits.refusedText(group, profile) {
            Text(text).font(.caption).foregroundColor(.red)
        }
    }

    private func refused(_ group: ConfigGroup) -> Bool { SettingsLimits.refuses(group, profile) }

    @ViewBuilder
    private var cameraSections: some View {
        Section("Camera") {
            Picker("Camera Type", selection: cameraBinding) {
                Text("None").tag(0)
                Text("GoPro").tag(1)
                Text("RunCam").tag(2)
            }
            .pickerStyle(.segmented)
            Text(cameraHint(Int(profile.cameraType)))
                .font(.caption).foregroundColor(.secondary)
        }
    }

    /// Over the pyro channels while the rocket has none set. Of a connected
    /// board not before its flight computer has said that it has none stored:
    /// they are read from it otherwise.
    private var pyroNotSetNote: String? {
        guard !profile.owned.contains(.pyro) else { return nil }
        if offline {
            return "Not set yet: the next board keeps its own channels. Changing one channel sets all four as shown."
        }
        guard device.rocketConfig?.pyroStoredOnFlightComputer == false else { return nil }
        return "Not set yet: the flight computer has none stored. Changing one channel sets all four as shown."
    }

    @ViewBuilder
    private var pyroSections: some View {
        if pyroReady {
            // Four channels off that nobody set are only the default, and
            // nothing else here can say that they are what the rocket's boards
            // are to have.
            if let note = pyroNotSetNote {
                Section {
                    Text(note)
                        .font(.caption).foregroundColor(.secondary)
                    Button("Use These Pyro Settings") {
                        if let rocketId { store.edit(rocketId, own: [.pyro]) { _ in } }
                    }
                }
            }
            // One AnyView per channel, for the reason in rocketSettingsSections.
            AnyView(pyroChannelSection(1))
            AnyView(pyroChannelSection(2))
            AnyView(pyroChannelSection(3))
            AnyView(pyroChannelSection(4))
            Section {
                Text("One shared arm switch closes briefly for each fire pulse. Test continuity and test-fire before flight.")
                    .font(.caption).foregroundColor(.secondary)
            }
        } else {
            Section { Text(syncer.waitingText(for: device)).foregroundColor(.secondary) }
        }
    }

    // Recovery descent profile (#191).  These fields live only in the app
    // (landing-prediction + drift-cast inputs) and are never sent to the
    // rocket — hence no "Sent" badge.  The static header also keeps this
    // section free of telemetry-driven re-renders next to a focused TextField
    // (#361).
    // The rows are RecoveryFields' (the rocket page): with the Drogue switch
    // off the rocket has one rate, so the drogue's rate and the main deploy
    // altitude are hidden and keep what they held.
    @ViewBuilder
    private var recoverySection: some View {
        let hasDrogue = rocket?.hasDrogue ?? true
        Section(header: Text("Recovery"), footer: Text(RecoveryFields.footer)) {
            stringRow("Apogee", text: $sApogee, field: .apogee, unit: "ft", decimal: true)
            Toggle(RecoveryFields.drogueLabel, isOn: Binding(
                get: { hasDrogue },
                set: { on in
                    guard let r = rocket else { return }
                    store.updateRocket(r.id) { $0.hasDrogue = on }
                }))
            if hasDrogue {
                stringRow("Drogue Rate", text: $sDrogueRate, field: .drogueRate, unit: "fps", decimal: true)
                stringRow("Main Deploy", text: $sMainDeployAlt, field: .mainDeployAlt, unit: "ft", decimal: true)
            }
            stringRow(RecoveryFields.mainRateLabel(hasDrogue: hasDrogue), text: $sMainRate,
                      field: .mainRate, unit: "fps", decimal: true)
        }
    }

    private func pyroChannelSection(_ ch: Int) -> some View {
        let enabled = pyroChannelEnabled(ch)
        let mode = Int(pyroChannelTriggerMode(ch))
        let wireMode = UInt8(clamping: mode)
        let ascent = PyroTriggerRule.isAscent(wireMode)
        let altitude = PyroTriggerRule.isAltitude(wireMode)
        let idx = ch - 1
        return Section(header: configHeader("Pyro Channel \(ch)", applied: pyroApplied)) {
            Toggle("Enabled", isOn: pyroEnabledBinding(ch))
            if enabled {
                // Four triggers since staging / air start: a menu, as four
                // segments of this length do not fit a phone's width.
                Picker("Trigger", selection: pyroModeBinding(ch)) {
                    Text("Time after apogee").tag(0)
                    Text("Altitude on descent").tag(1)
                    Text("Time after launch").tag(2)
                    Text("Time after burnout").tag(3)
                }
                .pickerStyle(.menu)
                HStack {
                    Text(PyroTriggerRule.valueLabel(mode: wireMode, untilOn: pyroChannelUntilOn(ch)))
                    Spacer()
                    TextField(altitude ? "0" : "0.0", text: $sPyroValue[idx])
                        .keyboardType(.decimalPad)
                        .multilineTextAlignment(.trailing)
                        .frame(width: 80)
                        .focused($focusedField, equals: .pyroValue(idx))
                    Text(pyroValueUnit(wireMode))
                        .foregroundColor(.secondary)
                }
                // One row for the help and the range (owner, 2026-12-06: no
                // divider between them).
                VStack(alignment: .leading, spacing: 4) {
                    Text(PyroTriggerRule.triggerHelp(mode: wireMode, untilOn: pyroChannelUntilOn(ch)))
                        .foregroundColor(.secondary)
                    pyroRange(PyroTriggerRule.rangeText(mode: wireMode, unitSystem: unitSystem),
                              accepted: PyroTriggerRule.acceptsValue(mode: wireMode, value: pyroChannelTriggerValue(ch)))
                }
                .font(.caption)
                // Staging / air start: the channel's ascent limits (owner's
                // decision 2026-12-06): the max tilt since launch, latched,
                // the max tilt when it fires, the min height above the pad
                // and min climb rate when the delay runs out, and delay
                // until (its predicted tilt and max delay).
                if ascent {
                    // Its own type, behind an AnyView: see rocketSettingsSections.
                    AnyView(pyroAscentRows(ch, wireMode: wireMode))
                }
            }
            // Telemetry-driven controls live in a child view so this Section's
            // child list stays structurally stable and telemetry-independent.
            // Inlining them read device.telemetry in SettingsView's body, so the
            // continuity dot and buttons appeared/disappeared as siblings of the
            // focused Delay TextField on every live frame — which disrupted
            // keyboard layout on first focus (negative TUIKeyplane width → hang).
            PyroChannelTestControls(device: device, channel: ch) {
                pyroTest = PyroTestRun(channel: $0, device: device)
            }
        }
    }

    /// A staging / air-start channel's ascent limits: the max tilt since
    /// launch, latched, the max tilt when it fires, the min height above the
    /// pad and min climb rate when the delay runs out, and delay until (its
    /// predicted tilt and max delay).
    @ViewBuilder
    private func pyroAscentRows(_ ch: Int, wireMode: UInt8) -> some View {
        let idx = ch - 1
        HStack {
            Text("Max tilt since launch")
            Spacer()
            TextField("\(PyroTriggerRule.defaultMaxTiltEverDeg)", text: $sPyroTiltEver[idx])
                .keyboardType(.numberPad)
                .multilineTextAlignment(.trailing)
                .frame(width: 80)
                .focused($focusedField, equals: .pyroTiltEver(idx))
            Text("\u{00B0}").foregroundColor(.secondary)
        }
        // From the tilt when it fires as typed, so the floor
        // follows that field before it is applied.
        pyroRange(PyroTriggerRule.tiltEverRangeText(whenItFires: PyroTriggerRule.tiltToSend(text: sPyroTilt[idx])),
                  accepted: PyroTriggerRule.acceptsTiltEver(pyroChannelMaxTiltEver(ch),
                                                            whenItFires: pyroChannelMaxTilt(ch)))
            .font(.caption)
        HStack {
            Text("Max tilt when it fires")
            Spacer()
            TextField("\(PyroTriggerRule.defaultMaxTiltDeg)", text: $sPyroTilt[idx])
                .keyboardType(.numberPad)
                .multilineTextAlignment(.trailing)
                .frame(width: 80)
                .focused($focusedField, equals: .pyroTilt(idx))
            Text("\u{00B0}").foregroundColor(.secondary)
        }
        pyroRange(PyroTriggerRule.tiltRangeText, accepted: PyroTriggerRule.acceptsTilt(pyroChannelMaxTilt(ch)))
            .font(.caption)
        HStack {
            Text("Min height above pad")
            Spacer()
            TextField(PyroTriggerRule.minHeightText(PyroTriggerRule.defaultAscentMinHeightM,
                                                    unitSystem: unitSystem),
                      text: $sPyroMinHeight[idx])
                .keyboardType(.decimalPad)
                .multilineTextAlignment(.trailing)
                .frame(width: 80)
                .focused($focusedField, equals: .pyroMinHeight(idx))
            Text(UnitFormatter.altitudeUnit(unitSystem)).foregroundColor(.secondary)
        }
        pyroRange(PyroTriggerRule.minHeightRangeText(unitSystem: unitSystem),
                  accepted: PyroTriggerRule.acceptsMinHeight(pyroChannelMinHeight(ch)))
            .font(.caption)
        HStack {
            Text("Min climb rate")
            Spacer()
            TextField(PyroTriggerRule.minClimbText(PyroTriggerRule.defaultAscentMinClimbMps,
                                                   unitSystem: unitSystem),
                      text: $sPyroMinClimb[idx])
                .keyboardType(.decimalPad)
                .multilineTextAlignment(.trailing)
                .frame(width: 80)
                .focused($focusedField, equals: .pyroMinClimb(idx))
            Text(UnitFormatter.speedUnit(unitSystem)).foregroundColor(.secondary)
        }
        pyroRange(PyroTriggerRule.minClimbRangeText(unitSystem: unitSystem),
                  accepted: PyroTriggerRule.acceptsMinClimb(pyroChannelMinClimb(ch)))
            .font(.caption)
        // Delay until (owner, 2026-12-06): applies on the switch,
        // like Enabled; its two fields commit on focus loss.
        Toggle("Delay until predicted tilt", isOn: pyroUntilOnBinding(ch))
        if pyroChannelUntilOn(ch) {
            HStack {
                Text("Predicted tilt")
                Spacer()
                TextField("\(PyroTriggerRule.defaultUntilTiltDeg)", text: $sPyroUntilTilt[idx])
                    .keyboardType(.numberPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 80)
                    .focused($focusedField, equals: .pyroUntilTilt(idx))
                Text("\u{00B0}").foregroundColor(.secondary)
            }
            // One row for the help and the range (owner,
            // 2026-12-06: no divider between them).
            VStack(alignment: .leading, spacing: 4) {
                Text(PyroTriggerRule.untilTiltHelpText)
                    .foregroundColor(.secondary)
                // Up to the tilt when it fires as typed, as the
                // since-launch floor follows it.
                pyroRange(PyroTriggerRule.untilTiltRangeText(
                    whenItFires: PyroTriggerRule.tiltToSend(text: sPyroTilt[idx])),
                          accepted: PyroTriggerRule.acceptsUntilTilt(pyroChannelUntilTilt(ch),
                                                                     whenItFires: pyroChannelMaxTilt(ch)))
            }
            .font(.caption)
            HStack {
                Text("Max delay")
                Spacer()
                TextField(PyroTriggerRule.untilMaxDelayText(PyroTriggerRule.defaultUntilMaxDelaySeconds),
                          text: $sPyroUntilMax[idx])
                    .keyboardType(.decimalPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 80)
                    .focused($focusedField, equals: .pyroUntilMax(idx))
                Text(pyroValueUnit(wireMode))
                    .foregroundColor(.secondary)
            }
            VStack(alignment: .leading, spacing: 4) {
                Text(PyroTriggerRule.untilMaxDelayHelpText)
                    .foregroundColor(.secondary)
                // From the delay as typed.
                pyroRange(PyroTriggerRule.untilMaxDelayRangeText(
                    delay: PyroTriggerRule.valueToSend(
                        text: sPyroValue[idx], mode: wireMode, unitSystem: unitSystem,
                        loadedText: formatPyro(pyroChannelTriggerValue(ch), mode: wireMode),
                        loadedMode: wireMode, loadedValue: pyroChannelTriggerValue(ch))),
                          accepted: PyroTriggerRule.acceptsUntilMaxDelay(pyroChannelUntilMax(ch),
                                                                         delay: pyroChannelTriggerValue(ch)))
            }
            .font(.caption)
        }
        Text(PyroTriggerRule.ascentHelpText)
            .font(.caption).foregroundColor(.secondary)
    }

    /// #1775: the range under a channel's field, red while the rocket refuses
    /// the stored value, which holds the pyro config back (the syncer).
    private func pyroRange(_ range: String, accepted: Bool) -> Text {
        accepted ? Text(range).foregroundColor(.secondary)
            : Text("\(range) Not sent until it is changed.").foregroundColor(.red)
    }

    /// The unit beside a channel's value field.
    private func pyroValueUnit(_ mode: UInt8) -> String {
        switch mode {
        case PyroTriggerRule.modeAltitudeOnDescent: return "\(UnitFormatter.altitudeUnit(unitSystem)) on descent"
        case PyroTriggerRule.modeTimeAfterLaunch: return "s after launch"
        case PyroTriggerRule.modeTimeAfterBurnout: return "s after burnout"
        default: return "s after apogee"
        }
    }

    // MARK: - Per-channel accessors (centralise the 4-channel switch)

    private func pyroChannelEnabled(_ ch: Int) -> Bool {
        switch ch {
        case 1: return profile.pyro1Enabled
        case 2: return profile.pyro2Enabled
        case 3: return profile.pyro3Enabled
        case 4: return profile.pyro4Enabled
        default: return false
        }
    }

    private func pyroChannelTriggerMode(_ ch: Int) -> UInt8 {
        switch ch {
        case 1: return profile.pyro1TriggerMode
        case 2: return profile.pyro2TriggerMode
        case 3: return profile.pyro3TriggerMode
        case 4: return profile.pyro4TriggerMode
        default: return 0
        }
    }

    private func pyroChannelTriggerValue(_ ch: Int) -> Float {
        switch ch {
        case 1: return profile.pyro1TriggerValue
        case 2: return profile.pyro2TriggerValue
        case 3: return profile.pyro3TriggerValue
        case 4: return profile.pyro4TriggerValue
        default: return 0
        }
    }

    private func setPyroEnabled(_ ch: Int, in p: inout RocketProfile, _ value: Bool) {
        switch ch {
        case 1: p.pyro1Enabled = value
        case 2: p.pyro2Enabled = value
        case 3: p.pyro3Enabled = value
        case 4: p.pyro4Enabled = value
        default: break
        }
    }

    private func setPyroMode(_ ch: Int, in p: inout RocketProfile, _ value: UInt8) {
        switch ch {
        case 1: p.pyro1TriggerMode = value
        case 2: p.pyro2TriggerMode = value
        case 3: p.pyro3TriggerMode = value
        case 4: p.pyro4TriggerMode = value
        default: break
        }
    }

    private func pyroChannelMaxTilt(_ ch: Int) -> UInt8 {
        switch ch {
        case 1: return profile.pyro1MaxTiltDeg
        case 2: return profile.pyro2MaxTiltDeg
        case 3: return profile.pyro3MaxTiltDeg
        case 4: return profile.pyro4MaxTiltDeg
        default: return PyroTriggerRule.defaultMaxTiltDeg
        }
    }

    private func pyroChannelMaxTiltEver(_ ch: Int) -> UInt8 {
        switch ch {
        case 1: return profile.pyro1MaxTiltEverDeg
        case 2: return profile.pyro2MaxTiltEverDeg
        case 3: return profile.pyro3MaxTiltEverDeg
        case 4: return profile.pyro4MaxTiltEverDeg
        default: return PyroTriggerRule.defaultMaxTiltEverDeg
        }
    }

    private func pyroChannelMinHeight(_ ch: Int) -> Float {
        switch ch {
        case 1: return profile.pyro1AscentMinHeightM
        case 2: return profile.pyro2AscentMinHeightM
        case 3: return profile.pyro3AscentMinHeightM
        case 4: return profile.pyro4AscentMinHeightM
        default: return PyroTriggerRule.defaultAscentMinHeightM
        }
    }

    private func pyroChannelMinClimb(_ ch: Int) -> Float {
        switch ch {
        case 1: return profile.pyro1AscentMinClimbMps
        case 2: return profile.pyro2AscentMinClimbMps
        case 3: return profile.pyro3AscentMinClimbMps
        case 4: return profile.pyro4AscentMinClimbMps
        default: return PyroTriggerRule.defaultAscentMinClimbMps
        }
    }

    private func pyroChannelUntilOn(_ ch: Int) -> Bool {
        switch ch {
        case 1: return profile.pyro1UntilOn
        case 2: return profile.pyro2UntilOn
        case 3: return profile.pyro3UntilOn
        case 4: return profile.pyro4UntilOn
        default: return false
        }
    }

    private func setPyroUntilOn(_ ch: Int, in p: inout RocketProfile, _ value: Bool) {
        switch ch {
        case 1: p.pyro1UntilOn = value
        case 2: p.pyro2UntilOn = value
        case 3: p.pyro3UntilOn = value
        case 4: p.pyro4UntilOn = value
        default: break
        }
    }

    private func pyroChannelUntilTilt(_ ch: Int) -> UInt8 {
        switch ch {
        case 1: return profile.pyro1UntilTiltDeg
        case 2: return profile.pyro2UntilTiltDeg
        case 3: return profile.pyro3UntilTiltDeg
        case 4: return profile.pyro4UntilTiltDeg
        default: return PyroTriggerRule.defaultUntilTiltDeg
        }
    }

    private func pyroChannelUntilMax(_ ch: Int) -> Float {
        switch ch {
        case 1: return profile.pyro1UntilMaxDelayS
        case 2: return profile.pyro2UntilMaxDelayS
        case 3: return profile.pyro3UntilMaxDelayS
        case 4: return profile.pyro4UntilMaxDelayS
        default: return PyroTriggerRule.defaultUntilMaxDelaySeconds
        }
    }

    private func setPyroUntilMax(_ ch: Int, in p: inout RocketProfile, _ value: Float) {
        switch ch {
        case 1: p.pyro1UntilMaxDelayS = value
        case 2: p.pyro2UntilMaxDelayS = value
        case 3: p.pyro3UntilMaxDelayS = value
        case 4: p.pyro4UntilMaxDelayS = value
        default: break
        }
    }

    @ViewBuilder
    private var generalSections: some View {
        Section("Rocket") {
            summaryRow(offline ? "Rocket" : "Current Rocket", profile.name)
            if !boards.isEmpty {
                summaryRow(boards.count == 1 ? "Board" : "Boards",
                           boards.map(fleet.knownDevices.boardName).joined(separator: ", "))
            }
        }

        // The rocket's own values (user 2026-11-30: moved here from the Pyro
        // tab), under the rocket they belong to.
        recoverySection

        // Calibration acts on the connected board itself: not offline.
        if !offline { calibrationSection }

        Section("IMU Mounting") {
            Picker("Mode", selection: orientModeBinding) {
                Text("Manual").tag(0)
                Text("Pad auto-detect").tag(1)
            }
            .pickerStyle(.segmented)

            if profile.imuOrientSetting != 0xFF {
                // The axes the nose axis is one of, as the six-face screen
                // shows them (user 2026-12-27).
                BoardAxesView(features: features)
                Picker("Nose axis", selection: noseAxisBinding) {
                    ForEach(0..<6, id: \.self) { i in
                        Text(["+X", "-X", "+Y", "-Y", "+Z", "-Z"][i]).tag(i)
                    }
                }
                // Fins only (AppFeatures.finControl): with none, the clocking
                // lines nothing up; the stored value is left as it is.
                if features.finControl {
                    Picker("Fin clocking", selection: clockingBinding) {
                        ForEach(0..<4, id: \.self) { i in
                            Text(["0\u{00B0}", "90\u{00B0}", "180\u{00B0}", "270\u{00B0}"][i]).tag(i)
                        }
                    }
                }
                Text(MountingCopy.caption(manual: true, finControl: features.finControl))
                    .font(.caption).foregroundColor(.secondary)
            } else {
                Text(MountingCopy.caption(manual: false, finControl: features.finControl))
                    .font(.caption).foregroundColor(.secondary)
            }

            if !device.imuOrientationName.isEmpty {
                HStack {
                    Text("Active on this board")
                    Spacer()
                    Text("\(device.imuOrientationName) (\(device.imuOrientationMode.label))")
                        .foregroundColor(.secondary)
                }
            }
        }

        Section("IMU Logging Rate") {
            // Six choices no longer fit a segmented row, so a menu (#1485).
            Picker("Rate", selection: imuRateBinding) {
                ForEach(imuRateChoicesShown, id: \.setting) { choice in
                    Text(choice.label).tag(choice.setting)
                }
            }
            .pickerStyle(.menu)
            Text(imuRateFooter)
                .font(.caption).foregroundColor(.secondary)
        }

        batteryTypeSection

        // Not for a u-blox: it sends no raw data, so the setting does nothing.
        if GnssLogCopy.showsSection(receiver: device.isConnected ? device.fcGnss : nil) {
            gnssLogSection
        }

        // Not on the Beetle: its antenna offset is built in (AppFeatures).
        if features.antennaOffsetSetting {
            antennaOffsetSection
        }

        // The radio and the firmware are the connected board's own state.
        if !offline {
            radioSection

            // Device-level firmware update lives on the General tab only (#314).
            firmwareSection
        }
    }

    /// #1629: what THIS flight computer holds, read from the board (never the
    /// app's copy). Each status row opens its calibration.
    private var calibrationSection: some View {
        Section("Calibration") { BoardCalibrationRows(device: device) }
    }

    /// "LoRa off": hold the rocket's transmitter silent.  Lives on General
    /// (not in loRaSections, which is the base station's read-only view of
    /// frequency and power) because this one is a per-rocket operating
    /// decision the user makes at the pad.
    @ViewBuilder
    private var radioSection: some View {
        Section(header: Text("Radio"), footer: Text(radioFooter)) {
            Toggle("LoRa Telemetry", isOn: loraTxBinding)
                .disabled(!device.isConnected || !radioSettingSupported ||
                          device.telemetry.state == "INFLIGHT")
        }
        // The out computer's own setting, like the switch above, so it works
        // with the flight computer off.
        LoraRegionSection(device: device)
        // The out computer's own network ID, beside the region: both decide
        // whether the base station hears this rocket at all.
        networkSection
    }

    /// True once a config readback has arrived AND it carried `ltxd`.  The two
    /// halves are distinct: no readback yet means "don't know", a readback
    /// without the key means "this firmware can't do it".  Both leave the
    /// switch inert, but only the second is worth telling the user about.
    private var radioSettingSupported: Bool {
        device.rocketConfig?.loraTxDisabled != nil
    }

    private var radioFooter: String {
        if device.telemetry.state == "INFLIGHT" {
            return "Locked while the rocket is flying, so you don\u{2019}t lose tracking."
        }
        if device.isConnected, device.rocketConfig != nil, !radioSettingSupported {
            return "Update this board\u{2019}s firmware to turn the radio off."
        }
        return loraTxOff
            ? "The rocket transmits nothing, so there is no tracking in flight. It still listens, so the base station can turn it back on."
            : "Sends telemetry to the base station at 2 Hz. Turn it off to stay silent."
    }

    private var loraTxBinding: Binding<Bool> {
        Binding(
            // Inverted: the switch reads "LoRa Telemetry", the wire says
            // "disabled".  Presented the positive way round so ON always
            // means "the radio is doing something", never the reverse.
            get: { !loraTxOff },
            set: { newValue in
                let wantOff = !newValue
                guard wantOff != loraTxOff else { return }
                loraTxOff = wantOff
                loraTxTouchedAt = Date()
                if device.isConnected {
                    device.sendLoRaTxDisabled(wantOff)
                }
            }
        )
    }

    // Board→rocket orientation: 0xFF = pad auto-detect, else code = axis*4 + clock.
    private var orientModeBinding: Binding<Int> {
        Binding(
            get: { profile.imuOrientSetting == 0xFF ? 1 : 0 },
            set: { newValue in
                let v: UInt8
                if newValue == 1 {
                    if profile.imuOrientSetting != 0xFF { savedOrientCode = profile.imuOrientSetting }
                    v = 0xFF
                } else {
                    v = savedOrientCode ?? 0
                }
                edit { $0.imuOrientSetting = v }
            })
    }
    private var noseAxisBinding: Binding<Int> {
        Binding(
            get: { profile.imuOrientSetting == 0xFF ? 0 : Int(profile.imuOrientSetting) / 4 },
            set: { axis in
                let clock = profile.imuOrientSetting == 0xFF ? 0 : Int(profile.imuOrientSetting) % 4
                setOrientCode(axis: axis, clock: clock)
            })
    }
    private var clockingBinding: Binding<Int> {
        Binding(
            get: { profile.imuOrientSetting == 0xFF ? 0 : Int(profile.imuOrientSetting) % 4 },
            set: { clock in
                let axis = profile.imuOrientSetting == 0xFF ? 0 : Int(profile.imuOrientSetting) / 4
                setOrientCode(axis: axis, clock: clock)
            })
    }
    private func setOrientCode(axis: Int, clock: Int) {
        let v = UInt8(clamping: axis * 4 + clock)
        edit { $0.imuOrientSetting = v }
    }

    // #1485: the fastest IMU rate the connected rocket flies. nil when there
    // is nothing to go on yet (not connected, or no readback so far), so any
    // rate can still be set; a readback without "irmax" is firmware from
    // before the 8k rates.
    private var imuRateMaxHz: UInt16? {
        guard device.isConnected, let cfg = device.rocketConfig else { return nil }
        return cfg.imuRateMaxHz ?? RocketProfile.imuRateBaselineMaxHz
    }

    // The choices this rocket can fly, plus whatever its settings already hold
    // so the picker never shows a blank selection.
    private var imuRateChoicesShown: [RocketProfile.ImuRateChoice] {
        RocketProfile.imuRateChoices.filter { choice in
            choice.setting == profile.imuRateHz
                || imuRateMaxHz.map { choice.peakHz <= $0 } ?? true
        }
    }

    private var imuRateFooter: String {
        let rate = profile.imuRateHz
        let peak = RocketProfile.imuRateChoices.first { $0.setting == rate }?.peakHz ?? 0
        // The mosaic-G5's or PX100's detailed GNSS log is what holds this board at 4k.
        let gnssHint = gnssLogHoldsImuAt4k
            ? " The 8k rates need GNSS Logging set to Reduced." : ""
        if let maxHz = imuRateMaxHz, peak > maxHz {
            return "This board logs at up to \(maxHz) Hz. It keeps its current rate until you pick a supported one." + gnssHint
        }
        if !gnssHint.isEmpty {
            return "With detailed GNSS logging, this board logs at up to 4k." + gnssHint
        }
        switch rate {
        case RocketProfile.imuRateDynamic:
            return "Logs at 4k (3840 Hz) through boost and coast, then 1k (960 Hz) once recovery deploys, so the log doesn\u{2019}t fill under canopy."
        case RocketProfile.imuRateDynamic8k:
            return "Logs at 8k (7680 Hz) through boost and coast, then 1k (960 Hz) once recovery deploys. Fills the log twice as fast as 4k Dynamic until recovery deployment."
        default:
            return "IMU samples logged per second (960, 1920, 3840 or 7680 Hz). Higher rates catch more shock and vibration and fill the log faster; control is unaffected. Applies on the pad, never mid-flight."
        }
    }

    // IMU logging rate: whitelisted ISM6HG256 ODR steps and the dynamic modes.
    private var imuRateBinding: Binding<UInt16> {
        Binding(
            get: { profile.imuRateHz },
            set: { hz in edit { $0.imuRateHz = hz } })
    }

    // MARK: Battery type (cmd 88)

    /// What the rocket's 2S pack is: the board judges it by this.
    @ViewBuilder
    private var batteryTypeSection: some View {
        Section(header: Text("Battery"), footer: Text(batteryTypeFooter)) {
            Picker("Battery Type", selection: batteryTypeBinding) {
                ForEach(BatteryType.allCases, id: \.rawValue) { Text($0.name).tag($0.rawValue) }
            }
            .pickerStyle(.menu)
            .disabled(device.isConnected
                      && (!batteryTypeSupported || device.telemetry.state == "INFLIGHT"))
        }
    }

    /// True once a readback carried "bty": without it the firmware has no such
    /// setting, and takes every pack for a LiPo.
    private var batteryTypeSupported: Bool { device.rocketConfig?.batteryType != nil }

    private var batteryTypeFooter: String {
        if device.isConnected {
            if device.telemetry.state == "INFLIGHT" { return "Locked while the rocket is flying." }
            if device.rocketConfig != nil, !batteryTypeSupported {
                return "Update this board\u{2019}s firmware to use this setting."
            }
        }
        return BatteryText.settingFooter(BatteryType(rawValue: profile.batteryType) ?? .lipo,
                                         code: device.isConnected ? device.telemetry.batteryCode : .percent,
                                         family: features.board)
    }

    private var batteryTypeBinding: Binding<UInt8> {
        Binding(
            get: { profile.batteryType },
            set: { type in edit { $0.batteryType = type } })
    }

    // MARK: GNSS log (cmd 79)

    /// What the rocket logs of a Septentrio mosaic-G5's data: all of it with
    /// the IMU at most 4k, or its position and once-a-second raw measurements
    /// with the 8k rates open. Beside the rate because it moves the rate's
    /// limit; the rate menu follows the rocket's `irmax`.
    @ViewBuilder
    private var gnssLogSection: some View {
        Section(header: Text("GNSS Logging"), footer: Text(gnssLogFooter)) {
            Picker("GNSS data", selection: gnssLogBinding) {
                Text("Detailed").tag(RocketProfile.gnssLogDetailed)
                Text("Reduced").tag(RocketProfile.gnssLogReduced)
            }
            .pickerStyle(.segmented)
            .disabled(device.isConnected
                      && (!gnssLogSettingSupported || device.telemetry.state == "INFLIGHT"))
        }
    }

    /// True once a readback has arrived and carried `glog`; a readback
    /// without it is firmware that has no such setting.
    private var gnssLogSettingSupported: Bool {
        device.rocketConfig?.gnssLogSetting != nil
    }

    /// The connected rocket's mosaic-G5 or PX100 is logging its detailed
    /// data, and that is what holds the IMU at 4k.
    private var gnssLogHoldsImuAt4k: Bool {
        guard device.isConnected, device.fcGnss == "mosaic-G5" || device.fcGnss == "PX1105R",
              let cfg = device.rocketConfig, cfg.gnssLogSetting == RocketProfile.gnssLogDetailed
        else { return false }
        return (cfg.imuRateMaxHz ?? RocketProfile.imuRateBaselineMaxHz) <= RocketProfile.imuRateBaselineMaxHz
    }

    private var gnssLogFooter: String {
        if device.isConnected {
            if device.telemetry.state == "INFLIGHT" {
                return "Locked while the rocket is flying."
            }
            if device.rocketConfig != nil, !gnssLogSettingSupported {
                return "Update this board\u{2019}s firmware to use this setting."
            }
        }
        // A Beetle's receiver is always its PX100, connected or not.
        let receiver = device.isConnected ? device.fcGnss : (features.board == .beetle ? "PX1105R" : nil)
        let reaches8k = device.isConnected
            ? (device.rocketConfig?.imuRateMaxHz ?? 0) >= 7680
            : features.board == .beetle
        return GnssLogCopy.caption(receiver: receiver, setting: profile.gnssLogSetting, reaches8k: reaches8k)
    }

    private var gnssLogBinding: Binding<UInt8> {
        Binding(
            get: { profile.gnssLogSetting },
            set: { setting in edit { $0.gnssLogSetting = setting } })
    }

    // MARK: GNSS antenna offset (cmd 81)

    /// Where the GNSS antenna sits relative to the flight computer's IMU, in
    /// the board's own axes, for the raw-GNSS navigation filter (a mosaic-G5,
    /// a PX1105R / PX100 or the GNSS board). Unknown (the default) lets the
    /// filter allow for an antenna up to 30 cm away.
    /// Locked while flying, and until the rocket says it has the setting —
    /// the GNSS log rule.
    @ViewBuilder
    private var antennaOffsetSection: some View {
        Section(header: Text("GNSS Antenna Offset"), footer: Text(antennaOffsetFooter)) {
            Group {
                Picker("Antenna offset", selection: antennaMeasuredBinding) {
                    Text("Unknown").tag(false)
                    Text("Measured").tag(true)
                }
                .pickerStyle(.segmented)
                if antennaMeasuredShown {
                    // No placeholder: the Measured draft starts empty, and a
                    // grey "0" there would look like a zero already entered.
                    stringRow("Board X", text: antennaText($sAntX), field: .antennaX, unit: "mm",
                              placeholder: "")
                    stringRow("Board Y", text: antennaText($sAntY), field: .antennaY, unit: "mm",
                              placeholder: "")
                    stringRow("Board Z", text: antennaText($sAntZ), field: .antennaZ, unit: "mm",
                              placeholder: "")
                    if let error = antennaInputError ?? SettingsLimits.refusedText(.antennaOffset, profile) {
                        Text(error)
                            .font(.caption).foregroundColor(.red)
                    }
                }
            }
            .disabled(antennaOffsetLocked)
        }
    }

    /// The picker reads Measured for a measured offset, and for one the user
    /// has just switched to Measured but not yet entered.
    private var antennaMeasuredShown: Bool {
        profile.antennaOffsetKnown || antennaDraft
    }

    /// True once a readback has arrived and carried all four `ant*` keys; a
    /// readback without them is firmware that has no such setting.
    private var antennaOffsetSupported: Bool {
        device.rocketConfig?.antennaOffset != nil
    }

    private var antennaOffsetLocked: Bool {
        device.isConnected
            && (!antennaOffsetSupported || device.telemetry.state == "INFLIGHT")
    }

    /// Which typed fields the firmware would refuse; nil when all three are
    /// fine, and before the user has typed: a fresh draft's empty fields are
    /// no mistake yet.
    private var antennaInputError: String? {
        guard antennaTyped else { return nil }
        let bad = [("X", sAntX), ("Y", sAntY), ("Z", sAntZ)]
            .filter { AntennaOffset.parseMm($0.1) == nil }
            .map { $0.0 }
        guard !bad.isEmpty else { return nil }
        let which = bad.count == 1 ? "Board \(bad[0])" : "Board " + bad.joined(separator: ", ")
        return "\(which): enter whole millimeters from -2000 to 2000. Nothing is sent until all three are."
    }

    private var antennaOffsetFooter: String {
        var text = antennaMeasuredShown
            ? "From the flight computer\u{2019}s IMU chip to the center of the GNSS antenna, in mm along the board\u{2019}s axes: +X forward, +Y left, +Z out of the component side. Within 2\u{2013}3 cm is enough."
            : "Unknown (the default): the flight computer allows for a GNSS antenna up to 30 cm from its IMU. Measuring it sharpens attitude while the rocket turns fast, as when the drogue opens."
        guard device.isConnected else { return text }
        if device.telemetry.state == "INFLIGHT" {
            return text + " Locked while the rocket is flying."
        }
        guard let cfg = device.rocketConfig else { return text }
        guard let reported = cfg.antennaOffset else {
            return text + " Update this board\u{2019}s firmware to use this setting."
        }
        // "antsrc": the flight computer's own report, or the out computer's
        // copy of what it last relayed (and the app's mirror of a send).
        let fromFc = cfg.antennaOffsetFromFlightComputer
        let note = AntennaOffsetCopy.receiverNote(receiver: device.fcGnss)
        if antennaDraft && !profile.antennaOffsetKnown {
            text += " Not sent yet: enter all three, then tap Done."
        } else if reported == profile.antennaOffset && fromFc {
            text += note == nil ? " In use by the flight computer." : " Held by the flight computer."
        } else if reported == profile.antennaOffset {
            text += " Sent to the board; the flight computer has not reported it yet."
        } else if fromFc {
            text += " The flight computer reports \(reported.label)."
        } else {
            text += " The out computer holds \(reported.label); the flight computer has not reported it yet."
        }
        if let note = note {
            text += note
        }
        return text
    }

    /// Unknown is sent at once (known 0 and zeros). Measured only opens the
    /// three fields, empty: the offset goes out when they are committed.
    private var antennaMeasuredBinding: Binding<Bool> {
        Binding(
            get: { antennaMeasuredShown },
            set: { measured in
                if measured {
                    guard !profile.antennaOffsetKnown else { return }
                    antennaDraft = true
                    loadAntennaFields(.unknown)
                } else {
                    antennaDraft = false
                    edit { $0.antennaOffset = .unknown }
                    loadAntennaFields(.unknown)
                }
            })
    }

    /// A field's text, marking the draft typed when the user changes it.
    private func antennaText(_ text: Binding<String>) -> Binding<String> {
        Binding(
            get: { text.wrappedValue },
            set: { typed in
                if typed != text.wrappedValue { antennaTyped = true }
                text.wrappedValue = typed
            })
    }

    /// The three fields for `offset`: its millimeters when measured, empty
    /// when unknown — an Unknown offset's zeros are no measurement.
    private func loadAntennaFields(_ offset: AntennaOffset) {
        sAntX = offset.known ? String(offset.xMm) : ""
        sAntY = offset.known ? String(offset.yMm) : ""
        sAntZ = offset.known ? String(offset.zMm) : ""
        antennaTyped = false
    }

    /// Commit the three fields: all three valid, or nothing is stored or sent
    /// (the inline error stays up). A no-op when nothing was typed, and once
    /// the picker is back on Unknown, so a field that loses focus after that
    /// cannot undo it.
    private func applyAntennaOffset() {
        guard antennaMeasuredShown, antennaTyped,
              let x = AntennaOffset.parseMm(sAntX),
              let y = AntennaOffset.parseMm(sAntY),
              let z = AntennaOffset.parseMm(sAntZ)
        else { return }
        let offset = AntennaOffset(known: true, xMm: x, yMm: y, zMm: z)
        antennaDraft = false
        loadAntennaFields(offset)
        edit { $0.antennaOffset = offset }
    }

    @ViewBuilder
    private var controlModeSection: some View {
        Section(header: Text("Control Mode")) {
            Picker("Mode", selection: controlModeBinding) {
                Text("Roll Control").tag(0)
                Text("Flight Stabilization").tag(1)
            }
            .pickerStyle(.segmented)
            Text(profile.flightStabilizationEnabled
                ? "Flight stabilization steers pitch and yaw. Roll is held at zero spin; the roll profile is ignored."
                : "The fins hold zero roll or track a roll profile. No flight stabilization.")
                .font(.caption).foregroundColor(.secondary)
            // The picker is the rocket's setting; this is what the flight
            // computer holds.
            if !offline {
                FlightStabilizationStateLine(check: FlightStabilizationStateCheck.evaluate(
                    profile: profile, config: device.rocketConfig,
                    isConnected: device.isConnected,
                    isBaseStation: device.isBaseStation))
            }
        }
    }

    private var rollControlSection: some View {
        Section(header: configHeader("Roll Control", applied: rollControlApplied)) {
            if !profile.flightStabilizationEnabled { rollModeFields }
            if !profile.flightStabilizationEnabled || refused(.rollControl) { rollGainFields }

            if profile.useAngleControl || refused(.rollProfile) {
                rollWaypointEditor
            }

            if !store.changesUnsaved {
                Text("Saved to this rocket and kept across reboots.")
                    .font(.caption).foregroundColor(.secondary)
            }
        }
    }

    /// Not beside the Flight stabilization section, which has the last two as well.
    @ViewBuilder private var rollModeFields: some View {
        Group {
            Picker("Mode", selection: angleControlBinding) {
                Text("Null Roll").tag(false)
                Text("Track Profile").tag(true)
            }
            .pickerStyle(.segmented)
            Text(profile.useAngleControl
                ? "Fins track the roll profile below."
                : "Fins hold zero roll rate.")
                .font(.caption).foregroundColor(.secondary)

            HStack {
                Text("Activation Delay")
                Spacer()
                TextField("0", text: $sRollDelayMs)
                    .keyboardType(.numberPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 80)
                    .focused($focusedField, equals: .rollDelay)
                Text("ms").foregroundColor(.secondary)
            }
            Text("Time after launch before control starts. Fins stay neutral until then.")
                .font(.caption).foregroundColor(.secondary)

            HStack {
                Text("Activation Speed")
                Spacer()
                TextField("0", text: $sRollMinSpeed)
                    .keyboardType(.decimalPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 80)
                    .focused($focusedField, equals: .rollMinSpeed)
                Text("m/s").foregroundColor(.secondary)
            }
            Text("Airspeed needed before control starts, since fins have little authority at low speed. Both this and the Activation Delay must be met. 0 turns it off.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    @ViewBuilder private var rollGainFields: some View {
        Group {
            HStack {
                Text("Rate Cap")
                Spacer()
                TextField("60", text: $sRateCapDps)
                    .keyboardType(.decimalPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 80)
                    .focused($focusedField, equals: .rateCap)
                Text("\u{00B0}/s").foregroundColor(.secondary)
            }
            Text("Fastest roll rate used to turn to a profile angle. Higher turns faster.")
                .font(.caption).foregroundColor(.secondary)

            HStack {
                Text("Angle Gain (Kp)")
                Spacer()
                TextField("2.0", text: $sKpAngle)
                    .keyboardType(.decimalPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 80)
                    .focused($focusedField, equals: .kpAngle)
            }
            Text("How hard the fins chase the profile angle. Lower is smoother; higher is faster but can oscillate.")
                .font(.caption).foregroundColor(.secondary)

            HStack {
                Text("Anti-Windup")
                Spacer()
                TextField("200", text: $sIntegralSep)
                    .keyboardType(.decimalPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 80)
                    .focused($focusedField, equals: .integralSep)
                Text("\u{00B0}/s").foregroundColor(.secondary)
            }
            Text("The PID\u{2019}s integral term pauses while roll-rate error is above this, to avoid windup at launch. 0 turns it off.")
                .font(.caption).foregroundColor(.secondary)
            refusedRow(.rollControl)
        }
    }

    private var finLayoutSection: some View {
        Section(header: configHeader("Fin Layout", applied: finApplied)) {
            FinLayoutView(
                device: offline ? nil : device,
                ringMode: profile.finRingMode,
                servoAtSlot: profile.finServoAtSlot,
                reverse: profile.finReverse,
                rollReverse: profile.finRollReverse,
                canJog: device.isConnected && !device.isBaseStation && device.telemetry.pwr_pin_on,
                jogHold: device.servoTestHold,
                finMinDeg: Double(profile.finMinDeg),
                finMaxDeg: Double(profile.finMaxDeg),
                onSetRingMode: { m in edit($finApplied) { $0.finRingMode = m } },
                onSetServoAtSlot: { s in edit($finApplied) { $0.finServoAtSlot = s } },
                onSetReverse: { r in edit($finApplied) { $0.finReverse = r } },
                onSetRollReverse: { r in edit($finApplied) { $0.finRollReverse = r } }
            )
            // The jog is a servo test, for a connected board.
            if !offline, let refusal = device.startRefusal, refusal.test == .servoTest {
                Text(refusal.text)
                    .font(.caption).foregroundColor(.orange)
            }
            Text("Map each servo to its fin and set the ring (+ or \u{00D7} at 45\u{00B0}). If the rocket rolls the wrong way in ground test, flip Reverse roll direction. The per-fin toggles fix a single wrong fin."
                 + (offline ? "" : " Jog each servo to check its direction."))
                .font(.caption).foregroundColor(.secondary)
        }
    }

    // The section body is split into @ViewBuilder pieces purely to stay
    // under SwiftUI's 10-subview ViewBuilder limit now that the law picker and
    // the per-law field set live here.
    private var flightStabilizationSection: some View {
        // Activation Delay and Activation Speed below are Roll Control
        // settings (they go out with the roll config), so either apply marks
        // this header — Roll Control's own header is hidden in this mode.
        Section(header: configHeader("Flight Stabilization", applied: flightStabilizationApplied || rollControlApplied)) {
            flightStabilizationIntroCopy
            flightStabilizationLawFields
            flightStabilizationSharedFields
            // Roll Control's, which shows them itself without Flight stabilization.
            if profile.flightStabilizationEnabled { flightStabilizationActivationFields }
            flightStabilizationSpeedCopy
            flightStabilizationTiltFields
            refusedRow(.flightStabilization)
        }
    }

    @ViewBuilder private var flightStabilizationIntroCopy: some View {
        Group {
            Text("In Flight Stabilization mode, roll is held at zero spin.")
                .font(.caption).foregroundColor(.secondary)
            Text("Starts once the Activation Delay and Activation Speed are both met, not at burnout.")
                .font(.caption).foregroundColor(.secondary)

            Picker("Flight Stabilization Law", selection: flightStabilizationLawBinding) {
                Text("Proportional Nav").tag(UInt8(0))
                Text("Station-Keep").tag(UInt8(1))
            }
            .pickerStyle(.segmented)
            Text("Station-Keep holds the rocket over the aim point. Proportional Nav steers toward a target altitude.")
                .font(.caption).foregroundColor(.secondary)
            Button { showReverseDriftCast = true } label: {
                Label("Reverse Drift Cast", systemImage: "wind")
            }
            .sheet(isPresented: $showReverseDriftCast) {
                DriftCastView(device: offline ? nil : device, rocketId: rocketId)
            }
            Text("Aim point for a landing target, from forecast winds.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    /// Per-law tuning. The other law's values stay in the settings and keep
    /// going out on the wire, so switching laws never zeroes its tune. They
    /// show, too, while the rocket would refuse them.
    @ViewBuilder private var flightStabilizationLawFields: some View {
        if profile.pnFlightStabilizationLaw == 0 || refusesFlightStabilization(\.pnTargetAltM, \.pnNavGain) {
            HStack {
                Text("Target Altitude")
                Spacer()
                TextField("600", text: $sPnTargetAlt)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .guidTargetAlt)
                Text("m").foregroundColor(.secondary)
            }
            Text("Aim-point height above the pad. Set it near or just above expected apogee; much higher weakens flight stabilization.")
                .font(.caption).foregroundColor(.secondary)

            HStack {
                Text("Nav Gain (N)")
                Spacer()
                TextField("5", text: $sPnNavGain)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .guidNavGain)
            }
        }
        if profile.pnFlightStabilizationLaw != 0 || refusesFlightStabilization(\.pnKpPos, \.pnKdVel) {
            HStack {
                Text("Pos Gain (kp)")
                Spacer()
                TextField("0.8", text: $sPnKpPos)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .guidKpPos)
                Text("1/s\u{00B2}").foregroundColor(.secondary)
            }
            HStack {
                Text("Vel Gain (kd)")
                Spacer()
                TextField("1.5", text: $sPnKdVel)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .guidKdVel)
                Text("1/s").foregroundColor(.secondary)
            }
            Text("Lateral accel = \u{2212}kp\u{00D7}offset \u{2212} kd\u{00D7}velocity. Both must be above 0 and at most 10, or the board keeps its previous values.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    /// Whether the rocket would refuse flight stabilization for these values alone.
    private func refusesFlightStabilization(_ values: WritableKeyPath<RocketProfile, Float>...) -> Bool {
        var settings = RocketProfile.makeDefault(name: "")
        for value in values { settings[keyPath: value] = profile[keyPath: value] }
        return SettingsLimits.refuses(.flightStabilization, settings)
    }

    /// Shared by both laws.
    @ViewBuilder private var flightStabilizationSharedFields: some View {
        Group {
            HStack {
                Text("Max Accel")
                Spacer()
                TextField("20", text: $sPnMaxAccel)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .guidMaxAccel)
                Text("m/s\u{00B2}").foregroundColor(.secondary)
            }
            HStack {
                Text("Accel\u{2192}Fin")
                Spacer()
                TextField("4", text: $sPnAccelToFin)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .guidAccelToFin)
            }
            HStack {
                Text("Max Fin")
                Spacer()
                TextField("15", text: $sPnMaxFin)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .guidMaxFin)
                Text("deg").foregroundColor(.secondary)
            }
            HStack {
                Text("Min Speed")
                Spacer()
                TextField("15", text: $sPnMinSpeed)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .guidMinSpeed)
                Text("m/s").foregroundColor(.secondary)
            }
        }
    }

    @ViewBuilder private var flightStabilizationActivationFields: some View {
        Group {
            HStack {
                Text("Activation Delay")
                Spacer()
                TextField("0", text: $sRollDelayMs)
                    .keyboardType(.numberPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .rollDelay)
                Text("ms").foregroundColor(.secondary)
            }
            Text("Time after launch before control starts. Fins stay neutral until then.")
                .font(.caption).foregroundColor(.secondary)
            // The same control-authority gate as Roll Control's field (one
            // setting, sent with the roll config): until the EKF speed first
            // reaches it every fin stays neutral, flight stabilization included.
            HStack {
                Text("Activation Speed")
                Spacer()
                TextField("0", text: $sRollMinSpeed)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .rollMinSpeed)
                Text("m/s").foregroundColor(.secondary)
            }
            Text("Airspeed needed before any fin moves, shared with Roll Control. Once reached, it stays open for the flight. 0 turns it off.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    private var flightStabilizationSpeedCopy: some View {
        Text(profile.pnFlightStabilizationLaw == 0
             ? "Nav gain sets how hard it steers (3\u{2013}5). Below Min Speed, steering stops but roll is still held."
             : "Below Min Speed, steering stops but roll is still held.")
            .font(.caption).foregroundColor(.secondary)
    }

    /// The tilt-limit safety latch, shared by both laws.
    @ViewBuilder private var flightStabilizationTiltFields: some View {
        Group {
            HStack {
                Text("Tilt limit, boost")
                Spacer()
                TextField("15", text: $sPnTiltBoost)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .guidTiltBoost)
                Text("deg").foregroundColor(.secondary)
            }
            HStack {
                Text("Tilt limit, coast")
                Spacer()
                TextField("20", text: $sPnTiltCoast)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .guidTiltCoast)
                Text("deg").foregroundColor(.secondary)
            }
            Text("Flight stabilization shuts off for the rest of the flight if the rocket tilts past this from vertical. Boost is before burnout, coast after. 1\u{2013}60\u{00B0}.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    @ViewBuilder
    private var rollWaypointEditor: some View {
        Text("The roll angle ramps between waypoints. Before the first, roll rate is held at zero; after the last, its angle is held. To hold an angle, give two waypoints in a row the same angle.")
            .font(.caption).foregroundColor(.secondary)

        ForEach(rollWaypoints.indices, id: \.self) { i in
            HStack(spacing: 8) {
                Text("WP \(i + 1)")
                    .font(.caption).foregroundColor(.secondary).frame(width: 40)
                TextField("Time", text: Binding(
                    get: { rollWaypoints[i].time },
                    set: { rollWaypoints[i].time = $0 }))
                    .keyboardType(.decimalPad)
                    .multilineTextAlignment(.trailing).frame(width: 60)
                    .focused($focusedField, equals: .wpTime(i))
                Text("s").foregroundColor(.secondary).frame(width: 15)
                TextField("Angle", text: Binding(
                    get: { rollWaypoints[i].angle },
                    set: { rollWaypoints[i].angle = $0 }))
                    .keyboardType(.numbersAndPunctuation)
                    .multilineTextAlignment(.trailing).frame(width: 60)
                    .focused($focusedField, equals: .wpAngle(i))
                Text("\u{00B0}").foregroundColor(.secondary).frame(width: 15)
                Button(role: .destructive) {
                    rollWaypoints.remove(at: i)
                    applyRollProfile()
                } label: {
                    Image(systemName: "minus.circle.fill").foregroundColor(.red)
                }
                .buttonStyle(.borderless)
            }
        }

        refusedRow(.rollProfile)

        if rollWaypoints.count < 8 {
            Button {
                let time = rollWaypoints.last.map { $0.waypoint.timeSeconds + 1 } ?? 0
                rollWaypoints.append(WaypointFields(RollWaypoint(timeSeconds: time, angleDeg: 0)))
                applyRollProfile()
            } label: {
                HStack { Image(systemName: "plus.circle.fill"); Text("Add Waypoint") }
            }
        }

        Button(role: .destructive) {
            rollWaypoints.removeAll()
            applyRollProfile()
        } label: {
            HStack { Image(systemName: "trash"); Text("Clear Roll Profile") }
                .frame(maxWidth: .infinity)
        }
    }

    private var rocketOffSection: some View {
        Section {
            VStack(spacing: 12) {
                Image(systemName: "power")
                    .font(.system(size: 40)).foregroundColor(.secondary)
                Text("Rocket is off").font(.title3.bold())
                Text("Most settings are on the flight computer, which is off. Power on the rocket to change them. The radio, network ID and firmware below still work.")
                    .font(.subheadline).foregroundColor(.secondary)
                    .multilineTextAlignment(.center)
            }
            .frame(maxWidth: .infinity)
            .padding(.vertical, 12)
        }
    }

    // MARK: - Edits

    /// Save an edit to the rocket: the syncer sends it to the rocket's boards.
    /// `badge` flashes "Sent" when it changed something and the connected board
    /// takes it now. A value the rocket would refuse is saved, so that the
    /// fields and the rocket agree, but not sent (SettingsLimits; #1775: a pyro
    /// channel's range caption is red then).
    private func edit(_ badge: Binding<Bool>? = nil, _ mutate: (inout RocketProfile) -> Void) {
        guard let rocketId else { return }
        let before = profile
        store.edit(rocketId, mutate)
        let changed = ConfigGroup.changed(from: before, to: profile)
        changedHere.formUnion(changed)
        guard let badge, !changed.isEmpty, syncer.canTakeSettings(device),
              !changed.contains(where: { SettingsLimits.refuses($0, profile) }) else { return }
        badge.wrappedValue = true
        DispatchQueue.main.asyncAfter(deadline: .now() + 2.0) { badge.wrappedValue = false }
    }

    /// What a connected board's screen says after a change: the rocket's other
    /// boards are to have it, too. Not of one that could not be saved: the top
    /// of the screen says that.
    private var savedNote: String? {
        guard !offline, !store.changesUnsaved, let rocket else { return nil }
        let sent = changedHere.filter { !refused($0) }
        let others = store.boards(in: rocket.id).filter { unit in
            unit != unitID
                && !sent.isDisjoint(with: ConfigGroup.applying(to: fleet.knownDevices.device(for: unit)?.boardFamily))
        }
        func names(connected: Bool) -> [String] {
            others.filter { (fleet.connectedDevice(unitID: $0) != nil) == connected }.map(fleet.knownDevices.boardName)
        }
        return BoardText.savedNote(rocket: rocket.name, others: names(connected: false),
                                   othersConnected: names(connected: true))
    }

    /// Binding into a setting.
    private func bind<T>(_ kp: WritableKeyPath<RocketProfile, T>) -> Binding<T> {
        Binding(get: { profile[keyPath: kp] },
                set: { newValue in edit { $0[keyPath: kp] = newValue } })
    }

    private var cameraBinding: Binding<Int> {
        Binding(
            get: { Int(profile.cameraType) },
            set: { newValue in edit { $0.cameraType = UInt8(clamping: newValue) } })
    }

    private var angleControlBinding: Binding<Bool> {
        Binding(
            get: { profile.useAngleControl },
            set: { newValue in
                edit($rollControlApplied) { $0.useAngleControl = newValue }
                applyRollControlConfig()
            })
    }

    /// Top-level control mode: 0 = Roll Control, 1 = Flight Stabilization.  Derived from
    /// flightStabilizationEnabled.  Flight stabilization forces useAngleControl=false so roll is rate-nulled
    /// in every phase (the profile is never followed); switching back to Roll Control
    /// restores the prior roll sub-mode (Null Roll / Track Profile).
    private var controlModeBinding: Binding<Int> {
        Binding(
            get: { profile.flightStabilizationEnabled ? 1 : 0 },
            set: { newValue in
                if newValue == 1 {
                    savedRollUsesAngle = profile.useAngleControl
                    edit($flightStabilizationApplied) { $0.flightStabilizationEnabled = true; $0.useAngleControl = false }
                } else {
                    edit($rollControlApplied) {
                        $0.flightStabilizationEnabled = false
                        if let prev = savedRollUsesAngle { $0.useAngleControl = prev }
                    }
                }
                applyFlightStabilizationConfig()
                applyRollControlConfig()
            })
    }

    /// Flight stabilization law: 0 = proportional navigation, 1 = station-keep.  Applies on
    /// change (#144) — no Apply button.  Both laws' parameters ride in every
    /// frame, so flipping the picker never drops the other law's tune.
    private var flightStabilizationLawBinding: Binding<UInt8> {
        Binding(
            get: { profile.pnFlightStabilizationLaw },
            set: { newValue in
                edit($flightStabilizationApplied) { $0.pnFlightStabilizationLaw = newValue }
                applyFlightStabilizationConfig()
            })
    }

    // Pyro enable / mode apply immediately (like toggles), after what is typed;
    // the trigger value commits on focus loss via the .pyro EditGroup.
    private func pyroEnabledBinding(_ ch: Int) -> Binding<Bool> {
        Binding(
            get: { pyroChannelEnabled(ch) },
            set: { newValue in
                applyPyroConfig()
                edit($pyroApplied) { setPyroEnabled(ch, in: &$0, newValue) }
                fill(.pyro)
            })
    }

    private func pyroModeBinding(_ ch: Int) -> Binding<Int> {
        Binding(
            get: { Int(pyroChannelTriggerMode(ch)) },
            set: { newValue in
                applyPyroConfig()
                edit($pyroApplied) { setPyroMode(ch, in: &$0, UInt8(newValue)) }
                fill(.pyro)   // reformat for the new unit (s vs m, 1.0 vs 1.00 s)
            })
    }

    /// Delay until applies on the switch, like Enabled. Switched on, the max
    /// delay starts at the one held (10 s unless changed), or at the delay when
    /// that is later.
    private func pyroUntilOnBinding(_ ch: Int) -> Binding<Bool> {
        Binding(
            get: { pyroChannelUntilOn(ch) },
            set: { newValue in
                applyPyroConfig()
                let start = PyroTriggerRule.untilMaxDelayStart(pyroChannelUntilMax(ch),
                                                               delay: pyroChannelTriggerValue(ch))
                edit($pyroApplied) {
                    setPyroUntilOn(ch, in: &$0, newValue)
                    if newValue { setPyroUntilMax(ch, in: &$0, start) }
                }
                fill(.pyro)
            })
    }

    // MARK: - String ↔ settings sync

    private func fillAll() {
        for g in EditGroup.allCases { fill(g) }
    }

    /// All but the group being typed in, and an antenna offset being entered:
    /// that stays on screen until all three numbers are valid.
    private func fillUntouched() {
        for g in EditGroup.allCases where g != group(of: focusedField) {
            if g == .antennaOffset && (antennaDraft || antennaTyped) { continue }
            fill(g)
        }
    }

    /// Show the rocket's settings in a group's text fields.
    private func fill(_ g: EditGroup) {
        let p = profile
        switch g {
        case .servo:
            sBias1 = formatInt(Double(p.servoBias1))
            sBias2 = formatInt(Double(p.servoBias2))
            sBias3 = formatInt(Double(p.servoBias3))
            sBias4 = formatInt(Double(p.servoBias4))
            sServoHz = formatInt(Double(p.servoHz))
            sServoMinUs = formatInt(Double(p.servoMinUs))
            sServoMaxUs = formatInt(Double(p.servoMaxUs))
            sFinTravelDeg = formatDecimal(Double(p.finTravelDeg))
            ConfigGroup.servo.copy(from: p, into: &filled)
        case .pid:
            sPidKp = formatDecimal(Double(p.pidKp))
            sPidKi = formatDecimal(Double(p.pidKi))
            sPidKd = formatDecimal(Double(p.pidKd))
            sPidMinCmd = formatDecimal(Double(p.pidMinCmd))
            sPidMaxCmd = formatDecimal(Double(p.pidMaxCmd))
            ConfigGroup.pid.copy(from: p, into: &filled)
        case .rollControl:
            sRollDelayMs = formatInt(Double(p.rollDelayMs))
            sRollMinSpeed = formatDecimal(Double(p.rollMinSpeedMps))
            sRateCapDps = formatInt(Double(p.rateCapDps))
            sKpAngle = formatDecimal(Double(p.kpAngle))
            sIntegralSep = formatInt(Double(p.integralSepThreshold))
            ConfigGroup.rollControl.copy(from: p, into: &filled)
        case .flightStabilization:
            sPnTargetAlt = formatInt(Double(p.pnTargetAltM))
            sPnNavGain = formatDecimal(Double(p.pnNavGain))
            sPnMaxAccel = formatDecimal(Double(p.pnMaxAccel))
            sPnAccelToFin = formatDecimal(Double(p.pnAccelToFin))
            sPnMaxFin = formatDecimal(Double(p.pnMaxFinDeg))
            sPnMinSpeed = formatDecimal(Double(p.pnMinSpeed))
            sPnKpPos = formatDecimal(Double(p.pnKpPos))
            sPnKdVel = formatDecimal(Double(p.pnKdVel))
            sPnTiltBoost = formatDecimal(Double(p.pnTiltLimitBoostDeg))
            sPnTiltCoast = formatDecimal(Double(p.pnTiltLimitCoastDeg))
            ConfigGroup.flightStabilization.copy(from: p, into: &filled)
        case .rollWaypoints:
            rollWaypoints = p.rollWaypoints.map { WaypointFields($0) }
            ConfigGroup.rollProfile.copy(from: p, into: &filled)
        case .pyro:
            for (i, c) in ActiveRocketSyncer.pyroChannels(p).enumerated() {
                sPyroValue[i] = formatPyro(c.value, mode: c.mode)
                sPyroTilt[i] = String(c.maxTiltDeg)
                sPyroTiltEver[i] = String(c.maxTiltEverDeg)
                sPyroMinHeight[i] = PyroTriggerRule.minHeightText(c.minHeightM, unitSystem: unitSystem)
                sPyroMinClimb[i] = PyroTriggerRule.minClimbText(c.minClimbMps, unitSystem: unitSystem)
                sPyroUntilTilt[i] = String(c.untilTiltDeg)
                sPyroUntilMax[i] = PyroTriggerRule.untilMaxDelayText(c.untilMaxDelayS)
            }
            ConfigGroup.pyro.copy(from: p, into: &filled)
        case .recovery:
            // The rocket's own, not one of its settings.
            let r = rocket ?? Rocket(name: "")
            sDrogueRate = formatInt(r.drogueRateFps)
            sMainRate = formatInt(r.mainRateFps)
            sMainDeployAlt = formatInt(r.mainDeployAltAglFt)
            sApogee = formatInt(r.apogeeAglFt)
        case .antennaOffset:
            antennaDraft = false
            loadAntennaFields(p.antennaOffset)
        }
    }

    /// Time after apogee is `PyroTriggerRule.delayText` (seconds); an ascent
    /// delay shows two decimals, as the rocket reads it back; altitude is stored
    /// in metres but shown in the display unit, whole numbers (#160).
    private func formatPyro(_ v: Float, mode: UInt8) -> String {
        if PyroTriggerRule.isAscent(mode) { return String(format: "%.2f", v) }
        if !PyroTriggerRule.isAltitude(mode) { return PyroTriggerRule.delayText(v) }
        return String(format: "%.0f", UnitFormatter.metersToDisplay(Double(v), system: unitSystem))
    }

    /// The four pyro channels with what is typed in their fields, back in
    /// canonical units (seconds; meters and m/s, entered in the display unit).
    ///
    /// #1775 (PyroTriggerRule's `...ToSend`): text left as `fill` showed it
    /// keeps the stored value (heights and climb rates are shown rounded, so
    /// re-parsing one would move it), and an entry that is not a finite number
    /// keeps it too (`Float("nan")` parses, so a bare guard would let NaN
    /// through). A finite entry the rocket would refuse is stored, so the field
    /// and the rocket agree: that caption turns red, and nothing is sent until
    /// it passes.
    private func typedPyroChannels() -> [PyroChannelConfig] {
        let shown = ActiveRocketSyncer.pyroChannels(filled)
        var channels = ActiveRocketSyncer.pyroChannels(profile)
        for i in channels.indices {
            let was = shown[i], now = channels[i]
            channels[i].value = PyroTriggerRule.valueToSend(
                text: sPyroValue[i], mode: now.mode, unitSystem: unitSystem,
                loadedText: formatPyro(was.value, mode: was.mode), loadedMode: now.mode,
                loadedValue: now.value) ?? now.value
            if sPyroTilt[i] != String(was.maxTiltDeg) {
                channels[i].maxTiltDeg = PyroTriggerRule.tiltToSend(text: sPyroTilt[i]) ?? now.maxTiltDeg
            }
            if sPyroTiltEver[i] != String(was.maxTiltEverDeg) {
                channels[i].maxTiltEverDeg = PyroTriggerRule.tiltToSend(text: sPyroTiltEver[i]) ?? now.maxTiltEverDeg
            }
            channels[i].minHeightM = PyroTriggerRule.minHeightToSend(
                text: sPyroMinHeight[i], unitSystem: unitSystem,
                loadedText: PyroTriggerRule.minHeightText(was.minHeightM, unitSystem: unitSystem),
                loadedValue: now.minHeightM) ?? now.minHeightM
            channels[i].minClimbMps = PyroTriggerRule.minClimbToSend(
                text: sPyroMinClimb[i], unitSystem: unitSystem,
                loadedText: PyroTriggerRule.minClimbText(was.minClimbMps, unitSystem: unitSystem),
                loadedValue: now.minClimbMps) ?? now.minClimbMps
            if sPyroUntilTilt[i] != String(was.untilTiltDeg) {
                channels[i].untilTiltDeg = PyroTriggerRule.tiltToSend(text: sPyroUntilTilt[i]) ?? now.untilTiltDeg
            }
            channels[i].untilMaxDelayS = PyroTriggerRule.untilMaxDelayToSend(
                text: sPyroUntilMax[i], loadedText: PyroTriggerRule.untilMaxDelayText(was.untilMaxDelayS),
                loadedValue: now.untilMaxDelayS) ?? now.untilMaxDelayS
        }
        return channels
    }

    // Int(...) traps on a number it can't hold, and any number can be typed.
    private func formatInt(_ v: Double) -> String {
        v == v.rounded() && abs(v) < 1e15 ? String(Int(v)) : String(v)
    }

    private func formatDecimal(_ v: Double) -> String {
        let s = String(format: "%.6f", v)
        var trimmed = s
        while trimmed.hasSuffix("0") && !trimmed.hasSuffix(".0") { trimmed.removeLast() }
        return trimmed
    }

    private static func trimFloat(_ v: Float) -> String {
        v == v.rounded() && abs(v) < 1e15 ? String(Int(v)) : String(v)
    }

    /// #1079: `Double(String)` accepts "inf"/"infinity"/"nan" case-insensitively
    /// and returns infinity for any literal that overflows — a plain run of
    /// digits does it. Narrowing one with `Int(...)` TRAPS and kills the app,
    /// so every numeric settings field goes through here or `typed`; a rejected
    /// entry falls back, which is what Android's `toIntOrNull()` already did.
    private func parseDouble(_ s: String, fallback: Double) -> Double {
        guard let d = Double(s), d.isFinite else { return fallback }
        return d
    }

    /// A number field back to its setting. Text still as `fill` showed it
    /// keeps the setting, which has digits the field does not show and may have
    /// changed since; so does an entry that is not a number.
    private func typed(_ s: String, _ field: KeyPath<RocketProfile, Float>,
                       in range: ClosedRange<Float> = -.greatestFiniteMagnitude ... .greatestFiniteMagnitude) -> Float {
        let was = Double(filled[keyPath: field])
        guard s != formatInt(was), s != formatDecimal(was),
              let v = Float(s), v.isFinite else { return profile[keyPath: field] }
        return min(max(v, range.lowerBound), range.upperBound)
    }

    private func typed<T: FixedWidthInteger>(_ s: String, _ field: KeyPath<RocketProfile, T>) -> T {
        guard s != String(filled[keyPath: field]),
              let v = Double(s), v.isFinite else { return profile[keyPath: field] }
        return T(min(max(v.rounded(), Double(T.min)), Double(T.max)))
    }

    // MARK: - Helpers

    /// `placeholder` nil shows a grey "0" ("0.0" in a decimal field).
    private func stringRow(_ label: String, text: Binding<String>, field: EditField,
                           unit: String? = nil, decimal: Bool = false,
                           placeholder: String? = nil) -> some View {
        HStack {
            Text(label)
            Spacer()
            TextField(placeholder ?? (decimal ? "0.0" : "0"), text: text)
                .keyboardType(decimal ? .decimalPad : .numbersAndPunctuation)
                .multilineTextAlignment(.trailing)
                .frame(width: 80)
                .focused($focusedField, equals: field)
            if let unit = unit {
                Text(unit).foregroundColor(.secondary).fixedSize().frame(minWidth: 30, alignment: .leading)
            }
        }
    }

    private func configHeader(_ title: String, applied: Bool) -> some View {
        HStack {
            Text(title)
            if applied {
                Spacer()
                Label("Sent", systemImage: "checkmark.circle.fill")
                    .font(.caption).foregroundColor(.green)
            }
        }
    }

    private func summaryRow(_ label: String, _ value: String) -> some View {
        SideBySide { Text(label) } trailing: { Text(value).foregroundColor(.secondary) }
    }

    private func cameraHint(_ t: Int) -> String {
        switch t {
        case 1: return "Triggers the GoPro through its shutter pin."
        case 2: return "Controls the RunCam over its serial port."
        default: return "No camera connected."
        }
    }

    // MARK: - Apply actions (save what is typed in a group)

    private func applyServoConfig() {
        edit($servoApplied) {
            $0.servoBias1 = typed(sBias1, \.servoBias1)
            $0.servoBias2 = typed(sBias2, \.servoBias2)
            $0.servoBias3 = typed(sBias3, \.servoBias3)
            $0.servoBias4 = typed(sBias4, \.servoBias4)
            $0.servoHz = typed(sServoHz, \.servoHz)
            $0.servoMinUs = typed(sServoMinUs, \.servoMinUs)
            $0.servoMaxUs = typed(sServoMaxUs, \.servoMaxUs)
            $0.finTravelDeg = typed(sFinTravelDeg, \.finTravelDeg)
        }
        fill(.servo)
    }

    private func applyPyroConfig() {
        let channels = typedPyroChannels()
        edit($pyroApplied) { $0.setPyroChannels(channels) }
        // #1775: every field shows what is now stored, so an entry that did
        // not parse snaps back instead of staying on screen as if it were set.
        fill(.pyro)
    }

    // Recovery fields are app-only (#191): "apply" is just parse + persist —
    // nothing to send, no "Sent" badge.  Non-positive rates/altitudes are
    // rejected: simulateDescent degrades a rate ≤ 0.1 fps to a one-point
    // track, which the live predictor would render as "lands where it is".
    private func applyRecoveryConfig() {
        // The rocket's: one descent profile for the airframe, whichever board
        // is flying in it (docs/plans/rockets-and-devices.md).
        guard let r = rocket else { return }
        let dr = parseDouble(sDrogueRate, fallback: r.drogueRateFps)
        let mr = parseDouble(sMainRate, fallback: r.mainRateFps)
        let md = parseDouble(sMainDeployAlt, fallback: r.mainDeployAltAglFt)
        let apo = parseDouble(sApogee, fallback: r.apogeeAglFt)
        store.updateRocket(r.id) {
            if apo > 0 { $0.apogeeAglFt = apo }
            if dr > 0 { $0.drogueRateFps = dr }
            if mr > 0 { $0.mainRateFps = mr }
            if md > 0 { $0.mainDeployAltAglFt = md }
        }
        fill(.recovery)
    }

    private func applyPIDConfig() {
        edit($pidApplied) {
            $0.pidKp = typed(sPidKp, \.pidKp)
            $0.pidKi = typed(sPidKi, \.pidKi)
            $0.pidKd = typed(sPidKd, \.pidKd)
            $0.pidMinCmd = typed(sPidMinCmd, \.pidMinCmd)
            $0.pidMaxCmd = typed(sPidMaxCmd, \.pidMaxCmd)
        }
        fill(.pid)
    }

    private func applyRollControlConfig() {
        let floor0 = Float(0) ... .greatestFiniteMagnitude
        edit($rollControlApplied) {
            $0.rollDelayMs = typed(sRollDelayMs, \.rollDelayMs)
            // Clamped to the firmware's accepted range: the FC rejects anything
            // above it outright, and a gate that never opens means no roll
            // control for the whole flight.
            $0.rollMinSpeedMps = typed(sRollMinSpeed, \.rollMinSpeedMps, in: 0...300)
            $0.rateCapDps = typed(sRateCapDps, \.rateCapDps, in: floor0)
            $0.kpAngle = typed(sKpAngle, \.kpAngle, in: floor0)
            $0.integralSepThreshold = typed(sIntegralSep, \.integralSepThreshold, in: floor0)
        }
        fill(.rollControl)
    }

    private func applyFlightStabilizationConfig() {
        let floor0 = Float(0) ... .greatestFiniteMagnitude
        edit($flightStabilizationApplied) {
            $0.pnNavGain = typed(sPnNavGain, \.pnNavGain, in: floor0)
            $0.pnMaxAccel = typed(sPnMaxAccel, \.pnMaxAccel, in: floor0)
            $0.pnAccelToFin = typed(sPnAccelToFin, \.pnAccelToFin, in: floor0)
            $0.pnMaxFinDeg = typed(sPnMaxFin, \.pnMaxFinDeg, in: floor0)
            $0.pnMinSpeed = typed(sPnMinSpeed, \.pnMinSpeed, in: floor0)
            $0.pnTargetAltM = typed(sPnTargetAlt, \.pnTargetAltM, in: floor0)
            // Station-keep gains (#534): the FC's (0, 10] gates are the real
            // guard and they log on rejection.
            $0.pnKpPos = typed(sPnKpPos, \.pnKpPos, in: floor0)
            $0.pnKdVel = typed(sPnKdVel, \.pnKdVel, in: floor0)
            // Tilt limits: the FC takes (0, 60] and keeps its previous value for
            // anything else, so clamp to what it will fly.
            $0.pnTiltLimitBoostDeg = typed(sPnTiltBoost, \.pnTiltLimitBoostDeg, in: 1...60)
            $0.pnTiltLimitCoastDeg = typed(sPnTiltCoast, \.pnTiltLimitCoastDeg, in: 1...60)
        }
        fill(.flightStabilization)
    }

    private func applyRollProfile() {
        // Rows as they were filled in: nothing typed, added or removed.
        guard rollWaypoints != filled.rollWaypoints.map({ WaypointFields($0) }) else { return }
        // In the order they are shown in: the rocket is sent none that are out
        // of order, and the sync state says so (SettingsLimits).
        edit($rollControlApplied) { $0.rollWaypoints = rollWaypoints.map(\.waypoint) }
        fill(.rollWaypoints)
    }

    // MARK: - LoRa TX power (base station only)

    // #150: network identity (app side; onboarding writes these).
    @AppStorage("networkName") private var appNetworkName: String = ""
    @AppStorage("networkID") private var appNetworkID: Int = 0

    private var deviceNidMismatch: Bool {
        // unitID empty = no config_identity readback yet — don't render
        // "identity unknown" as a confident mismatch at ID 0.
        appNetworkID > 0 && !device.unitID.isEmpty &&
        device.networkID != UInt8(clamping: appNetworkID)
    }

    private var networkFooter: String {
        NetworkCopy.settingsFooter(mismatch: deviceNidMismatch)
    }

    // #150: hopping is unavailable when the firmware reports dwell 0 for
    // the current modulation (a packet wouldn't fit the FCC occupancy
    // window).  nil (pre-#150 firmware) is treated as available.
    private var hopUnavailable: Bool {
        (device.rocketConfig?.loraHopDwell ?? 1) == 0
    }

    private var linkModeFooter: String {
        // Surface WHY the picker is locked (same pattern as txPowerFooter)
        // instead of greying silently.
        if let refusal = device.autoApplyRefusalReason() {
            return refusal.rawValue
        }
        if hopUnavailable {
            // #2024: say which setting to change, or that the region never hops.
            let p = device.rocketConfig?.loraRegion.flatMap(LoraRegion.profile)
            let bw = device.rocketConfig?.loraBwKHz.map(Double.init)
            return LoraRegionText.hopUnavailable(LoraRegion.hopUnavailable(p, bwKHz: bw), regionName: p?.name)
        }
        return linkModeHopping
            ? "Hopping across the LoRa region's channel set. Rocket follows the switching automatically. This is the default."
            : "Stays on one channel."
    }

    /// The base station reported "lts", so its firmware takes the command.
    /// Older firmware never gets it sent.
    private var txSlotsSupported: Bool { device.rocketConfig?.loraTxSlots != nil }

    private var txSlotsFooter: String {
        if device.isConnected, device.rocketConfig != nil, !txSlotsSupported {
            return "Update this base station\u{2019}s firmware to use transmit slots."
        }
        let when = "Works only on a fixed channel at SF8."
        if txSlotsOn, let sf = device.rocketConfig?.loraSF, sf != 8 {
            return "On, but inactive at SF\(sf). " + when
        }
        return txSlotsOn
            ? "Each board (Board IDs 1-3) gets its own time slot, so up to three share the channel without colliding. " + when
            : "Rockets transmit on their own timing. Fine for one; with several, packets collide. " + when
    }

    private var txSlotsBinding: Binding<Bool> {
        Binding(
            get: { txSlotsOn },
            set: { newValue in
                guard newValue != txSlotsOn else { return }
                txSlotsOn = newValue
                txSlotsTouchedAt = Date()   // hold off hydration (see onReceive)
                if device.isConnected, txSlotsSupported {
                    device.sendLoRaTxSlots(newValue)
                }
            }
        )
    }

    private var linkModeBinding: Binding<Bool> {
        Binding(
            get: { linkModeHopping },
            set: { newValue in
                guard newValue != linkModeHopping else { return }
                linkModeHopping = newValue
                linkModeTouchedAt = Date()   // #150: hold off hydration (see onReceive)
                if device.isConnected {
                    device.sendLoRaHopDisabled(!newValue)
                }
            }
        )
    }

    private func scheduleTxPowerSend(_ newValue: Int) {
        txPowerSendWork?.cancel()
        let work = DispatchWorkItem {
            let current = device.rocketConfig.flatMap(reportedTxPowerDbm) ?? Int.min
            guard newValue != current else { return }
            // Hopping: the hopping power (cmd 18). Fixed Channel: cmd 10, the
            // base station's transaction.
            if linkModeHopping {
                device.autoApplyHopTxPower(Int8(newValue))
            } else {
                device.autoApplyTxPower(Int8(newValue))
            }
        }
        txPowerSendWork = work
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.5, execute: work)
    }

    /// The power the board reports for the link mode on screen.
    private func reportedTxPowerDbm(_ cfg: RocketConfig) -> Int? {
        LoraRegion.reportedPowerDbm(txPowerDbm: cfg.loraTxPower.map(Int.init),
                                    hopTxPowerDbm: cfg.loraHopTxPower, hopping: linkModeHopping)
    }

    /// The base station takes the hopping power (it reports "lhp").
    private var hopPowerSupported: Bool { device.rocketConfig?.loraHopTxPower != nil }

    @ViewBuilder
    private var txPowerFooter: some View {
        VStack(alignment: .leading, spacing: 4) {
            if let refusal = device.autoApplyRefusalReason() {
                Text(refusal.rawValue).foregroundColor(.orange)
            } else if linkModeHopping && !hopPowerSupported {
                Text(LoraRegionText.powerHoppingNeedsUpdate).foregroundColor(.orange)
            } else {
                Text(txPowerFooterText)
            }
            // LoRa region: a warning, never a block. The user can still go above.
            if let warn = txPowerRegionWarning {
                Text(warn).foregroundColor(.orange)
            }
            if let warn = oneChannelWarning {
                Text(warn).foregroundColor(.orange)
            }
        }
    }

    /// #2025: hopping in a region whose one-channel limit is under this
    /// radio's lowest setting (Mexico, Argentina). In place of `powerHopping`.
    private var oneChannelWarning: String? {
        guard linkModeHopping, let code = device.rocketConfig?.loraRegion,
              let p = LoraRegion.profile(code), LoraRegion.oneChannelAboveLimit(p, hopping: true) else { return nil }
        return LoraRegionText.oneChannelAboveLimit(regionName: p.name,
                                                   oneChannelDbm: LoraRegion.startDbm(p, hopping: false),
                                                   limitDbm: p.fixedLimitDbm)
    }

    /// Where the power starts, and for hopping what stays on one channel and
    /// where a change goes (decided 2026-12-11). Android: the same words.
    private var txPowerFooterText: String {
        var lines: [String] = []
        if !linkModeHopping { lines.append(LoraRegionText.powerFixed) }
        if let code = device.rocketConfig?.loraRegion, let p = LoraRegion.profile(code),
           let limit = LoraRegion.limitDbm(p, hopping: linkModeHopping) {
            lines.append(LoraRegionText.powerStart(regionName: p.name, hopping: linkModeHopping,
                                                   startDbm: LoraRegion.startDbm(p, hopping: linkModeHopping),
                                                   limitDbm: limit))
            if linkModeHopping && !LoraRegion.oneChannelAboveLimit(p, hopping: true) {
                lines.append(LoraRegionText.powerHopping(oneChannelDbm: LoraRegion.startDbm(p, hopping: false)))
            }
        }
        if linkModeHopping { lines.append(LoraRegionText.powerHopChange) }
        return lines.joined(separator: " ")
    }

    /// The pick (or the power in use) against the region's limit for the link
    /// mode in use. nil with no region, or under the limit. The device's own
    /// figures count only while it reports the mode on screen (a tap on Link
    /// Mode shows the other mode before the readback).
    private var txPowerRegionWarning: String? {
        guard let cfg = device.rocketConfig, let code = cfg.loraRegion,
              let p = LoraRegion.profile(code) else { return nil }
        let sameMode = cfg.loraHopDisabled.map { $0 != linkModeHopping } ?? true
        guard let limit = (sameMode ? cfg.loraPowerLimitDbm : nil)
                ?? LoraRegion.limitDbm(p, hopping: linkModeHopping) else { return nil }
        guard LoraRegion.powerAboveLimit(pickDbm: txPowerDbm,
                                         reportedDbm: reportedTxPowerDbm(cfg),
                                         reportedAbove: sameMode ? cfg.loraPowerAboveLimit : nil,
                                         limitDbm: limit) else { return nil }
        // #2021: where hopping needs another bandwidth first (Argentina at
        // 250 kHz), the advice says so.
        let bw = cfg.loraBwKHz.map(Double.init)
        return LoraRegionText.aboveLimit(regionName: p.name, limitDbm: limit,
                                         hopHelps: LoraRegion.hoppingRaisesLimit(p, hopping: linkModeHopping, bwKHz: bw),
                                         hopBandwidthKHz: bw.flatMap { LoraRegion.hopBandwidthNeeded(p, bwKHz: $0) })
    }

}

// MARK: - A rocket opened from its page

/// At the top of its settings: where a change goes, what is not set yet, what is
/// a board's own, and what each of its boards waits for. Whether a change goes
/// out now follows a connected board's telemetry, which is why this is a view of
/// its own (#361).
private struct OpenedRocketNotes: View {
    let rocketId: UUID
    let boards: [String]
    let owned: Set<ConfigGroup>
    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var syncer: ActiveRocketSyncer
    @EnvironmentObject var fleet: BLEFleet

    var body: some View {
        let known = fleet.knownDevices
        VStack(alignment: .leading, spacing: 6) {
            Text(BoardText.settingsNote(boards: boards.map { board in
                let link = fleet.connectedDevice(unitID: board)
                return BoardText.RocketBoard(name: known.boardName(board), connected: link != nil,
                                             synced: link.map(syncer.isAttached) ?? false,
                                             canTake: link.map(syncer.canTakeSettings) ?? false)
            }))
            if let text = BoardText.notSetNote(owned: owned, families: known.families(boards)) { Text(text) }
            Text("Calibration, radio, network ID and firmware belong to a board. Connect the board to change them.")
            ForEach(Array(known.boardsWaiting(in: rocketId, rockets: store).enumerated()), id: \.offset) {
                Text($0.element).foregroundColor(.orange)
            }
        }
        .font(.caption).foregroundColor(.secondary)
        .padding(.vertical, 2)
    }
}

// MARK: - Over a base station

/// The rocket of the board that the base station's radio follows, looked up as
/// for the dashboard's strip (`KnownDeviceStore.followedBoard`), with no name
/// where that has no line, and what the rocket has set of what that board has.
/// Nothing here can be changed: no setting rides LoRa. What the base station
/// hears redraws this view, not the fields below it. Android twin:
/// SettingsScreen's FollowedRocketSections.
private struct FollowedRocketSections: View {
    @ObservedObject var station: BLEDevice
    @ObservedObject var known: KnownDeviceStore
    @EnvironmentObject var store: RocketProfileStore

    var body: some View {
        let board = known.followedBoard(of: station)
        let rocket = board.flatMap { store.rocket(store.rocketOfBoard($0.unitID)) }
        Section(header: Text("Current Rocket")) {
            if board != nil {
                HStack {
                    Image("RocketIcon")
                        .resizable().renderingMode(.template)
                        .aspectRatio(contentMode: .fit)
                        .frame(width: 20, height: 20)
                        .foregroundColor(.accentColor)
                    Text(rocket?.name ?? BoardText.unassigned)
                        .fontWeight(.semibold)
                }
            }
            Text("Settings are saved per rocket. To change them, disconnect and open the rocket under Rockets.")
                .font(.caption)
                .foregroundColor(.secondary)
        }

        let rows = summary(of: store.settings(of: rocket?.id), on: board)
        if !rows.isEmpty {
            Section(header: Text("Summary")) {
                ForEach(rows, id: \.label) { row in
                    SideBySide { Text(row.label) } trailing: { Text(row.value).foregroundColor(.secondary) }
                }
            }
        }
    }

    /// Only what the rocket has: the rest is a default that nobody set.
    private func summary(of p: RocketProfile?, on board: KnownDevice?) -> [(label: String, value: String)] {
        guard let p, let board else { return [] }
        let shown = p.owned.intersection(AppFeatures(families: [board.boardFamily]).shownGroups)
        var rows: [(label: String, value: String)] = []
        if shown.isSuperset(of: [.flightStabilization, .rollControl]) { rows.append(("Control mode", p.controlModeLabel)) }
        if shown.contains(.camera) { rows.append(("Camera", cameraLabel(p.cameraType))) }
        if shown.contains(.imuOrient) {
            rows.append(("IMU mounting", p.imuOrientSetting == 0xFF
                ? "Auto" : "Nose \(FlightSettingsData.b2rName(code: p.imuOrientSetting))"))
        }
        if shown.contains(.gainSchedule) { rows.append(("Gain scheduling", p.gainScheduleEnabled ? "On" : "Off")) }
        return rows
    }

    private func cameraLabel(_ t: UInt8) -> String {
        switch t { case 1: return "GoPro"; case 2: return "RunCam"; default: return "None" }
    }
}

// MARK: - Pyro live controls

/// #1629: what this flight computer holds for calibration, one row per sensor,
/// as the board said it (never the app's copy). Each row is also the link to the
/// screen that calibrates it, so the status sits beside the way to change it.
/// A child view, like PyroChannelTestControls below, so live device changes
/// (the status, the power gate, the gyro's progress) stay out of SettingsView's
/// own sections. Android twin: SettingsScreen's BoardCalibrationRows.
private struct BoardCalibrationRows: View {
    @ObservedObject var device: BLEDevice

    /// Calibrations run on the rocket, so they need it connected AND powered
    /// on (its sensors aren't running otherwise). Other settings stay editable
    /// offline: only these rows are gated.
    private var canCalibrate: Bool {
        device.isConnected && !device.isBaseStation && device.telemetry.pwr_pin_on
    }

    private func color(_ value: Bool?) -> Color {
        switch value {
        case true?:  return .green
        case false?: return .orange
        case nil:    return .secondary
        }
    }

    /// One status row that opens its calibration screen. Each screen reads the
    /// board again on the way out, so the row says what was just stored.
    private func row<Destination: View>(_ label: String, icon: String,
                                        _ value: Bool?, _ text: String,
                                        @ViewBuilder to destination: () -> Destination) -> some View {
        NavigationLink {
            destination()
                .onDisappear { device.requestCalibrationStatus() }
        } label: {
            Label {
                SideBySide { Text(label) } trailing: { Text(text).foregroundColor(color(value)) }
            } icon: {
                Image(systemName: icon)
            }
        }
    }

    var body: some View {
        let cal = device.calibration
        // Magnetometer: the full tumble flow.
        row("Magnetometer", icon: "location.north.line", cal.mag, BoardCalibration.rowText(cal.mag)) {
            MagCalView(device: device)
        }
        .disabled(!canCalibrate)
        // Six-face accelerometer calibration (#1629): an offset stored on the
        // flight computer itself, which only this screen writes -- it is none
        // of the rocket's settings and never synced.
        row("Accelerometer", icon: "cube", cal.accel, BoardCalibration.rowText(cal.accel)) {
            AccelCalibrationView(device: device)
        }
        .disabled(!canCalibrate)
        // Gyro: the firmware's pad calibration (#1600 phase 5, command 75), a
        // screen of its own because the rocket reports progress once a second.
        // Its window also measures the high-g's bias against the low-g. Never
        // gated, as before: the screen itself says why it can't start.
        row("Gyro", icon: "gyroscope", cal.gyro, gyroText(cal.gyro)) {
            PadCalibrationView(device: device)
        }
        // No row for the high-g alignment ("hg_cal"): the six faces store it
        // with the accelerometer's offset, so the Accelerometer row is its way
        // in, and that screen's Stored Offset says whether it is in use.

        if !canCalibrate {
            Label("Power on the board to run calibrations.", systemImage: "bolt.slash")
                .font(.caption).foregroundColor(.orange)
        }
    }

    /// The gyro row's status, or the pad calibration's progress while it runs.
    private func gyroText(_ value: Bool?) -> String {
        if let s = device.padCalStatus, s.state == .running { return "\(s.calProgress)%" }
        return BoardCalibration.rowText(value)
    }
}

/// Continuity readout + Test Continuity / Test Pyro Channel for one channel,
/// factored out of SettingsView's pyro Section so the section that holds the
/// focused Delay TextField stays telemetry-independent and structurally stable.
/// Inlined, these read live telemetry in SettingsView's body, so the continuity
/// dot and buttons appeared/disappeared *in the same Section as the focused
/// TextField* on every frame — which disrupted keyboard layout on the first
/// Delay focus (negative TUIKeyplane width → hang).  Isolating them in a child
/// keeps that telemetry churn out of the config Section entirely.
///
/// Mirrors the dashboard pyro tile: continuity shows only while the shared ARM
/// FET is engaged (after a Test Continuity pulse or when armed), and is read
/// through device.pyroContinuity + PyroContinuityBadge so both surfaces render
/// the same four states from the same source. #297 fail-safe on a stale frame
/// is .noData — a hollow grey "NO DATA" — not a red "NO CONT"; red is reserved
/// for a MEASURED open. The actuating buttons hide once armed / fired /
/// in flight.
private struct PyroChannelTestControls: View {
    @ObservedObject var device: BLEDevice
    let channel: Int
    /// Open the full-screen test-fire cover for this channel (parent state).
    let onTestFire: (Int) -> Void

    @State private var contTestActive = false

    var body: some View {
        if device.isConnected && !device.isBaseStation {
            if device.telemetry.pyro_armed || contTestActive {
                HStack {
                    Text("Continuity")
                    Spacer()
                    if device.contTestPending(channel: UInt8(channel)) {
                        ProgressView().controlSize(.mini)
                        Text("TESTING")
                            .font(.subheadline.weight(.semibold))
                            .foregroundColor(.secondary)
                    } else {
                        // #828: was a two-state Bool (pyroCont && live) drawn
                        // as green/red. That is the collapse pyroContinuity
                        // exists to prevent — it showed a confident red
                        // "NO CONT" for a channel that had never been
                        // measured, which reads as a dead igniter or a spent
                        // charge on a channel that is in fact live. Same
                        // source and same badge as the dashboard tile now, so
                        // the two cannot disagree on one frame.
                        PyroContinuityBadge(
                            state: device.pyroContinuity(channel: channel),
                            font: .subheadline.weight(.semibold))
                    }
                }
            }

            let blocked = device.telemetry.pyro_armed
                || device.telemetry.pyroFired(channel: channel)
                || device.telemetry.state == "INFLIGHT"
            if !blocked {
                // Rail gate: with the FC powered off the OC refuses cmd 35/36
                // outright (a queued test would deliver its fire/ARM pulse at
                // the next power-on), so don't offer buttons that can only be
                // refused. #377: pwr_pin_on reads false until the first
                // telemetry frame, which fails safe to disabled here.
                let railOn = device.telemetry.pwr_pin_on
                // Nor while the rocket sends a file, or nothing at all: a test
                // would wait there and run later.
                let pathBlock = device.pyroPathBlock
                let canTest = railOn && pathBlock == nil
                Button("Test Continuity") {
                    device.sendPyroContTest(channel: UInt8(channel))
                    contTestActive = true
                    // Auto-hide the readout after 5s, matching the dashboard.
                    DispatchQueue.main.asyncAfter(deadline: .now() + 5) {
                        contTestActive = false
                    }
                }
                .disabled(!canTest)
                Button("Test Pyro Channel") { onTestFire(channel) }
                    .foregroundColor(canTest ? .orange : .secondary)
                    .disabled(!canTest)
                if let pathBlock {
                    Label(pathBlock.text, systemImage: pathBlock.symbolName)
                        .font(.caption).foregroundColor(.orange)
                } else if !railOn {
                    Label("Power on the rocket to test.", systemImage: "bolt.slash")
                        .font(.caption).foregroundColor(.orange)
                }
            }
        }
    }
}

// MARK: - Flight computer not running

/// The flight computer's settings while a whole-rocket firmware update is
/// running or unfinished (SettingsAccess.firmwareUpdating).
struct FirmwareUpdateHeldSection: View {
    var body: some View {
        Section {
            VStack(spacing: 12) {
                Image(systemName: "arrow.triangle.2.circlepath")
                    .font(.system(size: 40))
                    .foregroundColor(.orange)
                Text("Firmware update not finished").font(.title3.bold())
                    .multilineTextAlignment(.center)
                Text("The out computer and the flight computer may be on different firmware. "
                     + "Their settings unlock once both are updated: open Firmware below "
                     + "and finish the update. Don't fly the rocket like this.")
                    .font(.subheadline).foregroundColor(.secondary)
                    .multilineTextAlignment(.center)
            }
            .frame(maxWidth: .infinity)
            .padding(.vertical, 12)
        }
    }
}

/// Stands in for the flight computer's settings while its rail is on but it is
/// not running its flight software: still starting, stuck partway through, not
/// reporting at all, in rescue mode, or with no flight loop.  A child view for the same reason as
/// PyroChannelTestControls: the boot line comes from live telemetry, and that
/// churn belongs out of SettingsView's body (#361).
///
/// What it says matters more than usual, because the operator reading it may
/// be looking at a rocket that will not boot.  It names what the flight
/// computer is doing, says what still works, and points at the one way out
/// that does not involve opening the airframe: a flight computer update, which
/// says for itself whether the flight computer answered.
struct FlightComputerNotRunningSection: View {
    @ObservedObject var device: BLEDevice

    var body: some View {
        let boot = device.telemetry.fcBootProgress
        let rescue = boot?.isRescue == true
        let noFlightLoop = boot?.isNoFlightLoop == true
        Section {
            VStack(spacing: 12) {
                Image(systemName: noFlightLoop ? "exclamationmark.triangle"
                                  : rescue ? "lifepreserver" : "hourglass")
                    .font(.system(size: 40))
                    .foregroundColor(rescue || noFlightLoop ? .orange : .secondary)
                Text(Self.title(boot)).font(.title3.bold())
                    .multilineTextAlignment(.center)
                if let boot, !rescue, !noFlightLoop {
                    // The step it is on (and anything that finished degraded).
                    // The dashboard carries the stall timing; this just names it.
                    Text(boot.line())
                        .font(.subheadline)
                        .foregroundColor(boot.degradedSubsystems.isEmpty ? .secondary : .orange)
                        .multilineTextAlignment(.center)
                }
                Text(Self.explanation(boot))
                    .font(.subheadline).foregroundColor(.secondary)
                    .multilineTextAlignment(.center)
            }
            .frame(maxWidth: .infinity)
            .padding(.vertical, 12)
        }
    }

    static func title(_ boot: TelemetryData.FcBootProgress?) -> String {
        guard let boot else { return "Waiting for flight computer" }
        if boot.isNoFlightLoop { return "Flight computer not running" }
        return boot.isRescue ? "Flight computer in rescue mode" : "Flight computer starting"
    }

    static func explanation(_ boot: TelemetryData.FcBootProgress?) -> String {
        guard let boot else {
            return "The flight computer hasn't reported yet. Its settings unlock once it's running. The radio, network ID and firmware below still work."
        }
        if boot.isNoFlightLoop {
            return "Its flight loop didn't start: this firmware leaves it too little memory. A power cycle won't help, and the app's update can't reach it. Flash a different image over USB. The radio and network ID below still work."
        }
        if boot.isRescue {
            return "Its last boots failed, so it started only what a firmware update needs. Update the flight computer from Firmware below, or power-cycle the rocket to try a normal boot."
        }
        return "Its settings unlock once it finishes starting. The radio, network ID and firmware below still work. If it's stuck, try a flight computer update; it shows whether the flight computer answered."
    }
}

/// GNSS Logging's caption: for a receiver whose raw data the setting thins
/// (the mosaic-G5, and the PX1105R / the Beetle's PX100), the IMU limit the
/// selected setting gives first (user 2026-11-30: Detailed holds the IMU at
/// 4k, Reduced allows the board's 8k), then what Detailed and Reduced mean.
/// The GNSS board holds the IMU at 4k whatever the setting (firmware
/// imuRateMaxForGnss, gnss_log_policy.h). Android twin:
/// SettingsScreen.gnssLogModesCaption.
enum GnssLogCopy {
    /// The section is hidden for a u-blox (user 2026-11-30): it sends no raw
    /// data, so the setting changes nothing. An unknown receiver shows it.
    static func showsSection(receiver: String?) -> Bool {
        receiver != "u-blox"
    }

    static let modes = "Detailed logs all of the receiver\u{2019}s data. Reduced logs its raw measurements once a second."

    /// - receiver: the flight computer's receiver ("mosaic-G5", "PX1105R",
    ///   ...), nil when unknown.
    /// - reaches8k: Reduced gives this board the 8k rates.
    static func caption(receiver: String?, setting: UInt8, reaches8k: Bool) -> String {
        switch receiver {
        case "mosaic-G5", "PX1105R":
            if setting == RocketProfile.gnssLogReduced {
                return (reaches8k ? "Reduced GNSS logging allows IMU logging rate up to 8k. " : "") + modes
            }
            return "Detailed GNSS logging limits IMU logging rate to 4k. " + modes
        case "gnss-sdr-dev":
            return "This receiver limits IMU logging rate to 4k. " + modes + " It logs the same either way."
        case let r? where !r.isEmpty:
            return modes + " This receiver logs the same either way."
        default:
            return modes + " With a mosaic-G5 or PX100, Detailed limits IMU logging rate to 4k."
        }
    }
}

/// GNSS Antenna Offset's note on the receiver: the raw-GNSS navigation filter
/// takes the offset, and it flies with a mosaic-G5, a PX1105R / PX100 or the
/// GNSS board; the filter that flies with a u-blox (GpsInsEKF) or the retired
/// Beetle V1's LC86G ignores it. It said only the mosaic-G5's used it, and the
/// V10 board's out computer now names a PX1105R carrier (#1797). A name this
/// app does not know gets no note: never a guess that the offset is unused.
/// The name cannot tell an image built without the raw filter (the plain auto
/// image, which flies GpsInsEKF on a mosaic-G5 and nothing on the GNSS board):
/// there the offset is kept but not used, and no note says so. Android twin:
/// SettingsScreen.antennaOffsetReceiverNote.
enum AntennaOffsetCopy {
    static let unusedReceivers: Set<String> = ["u-blox", "LC86G"]

    /// - receiver: the flight computer's receiver ("mosaic-G5", "PX1105R",
    ///   ...), nil when unknown. Nil back where the offset is used or the
    ///   receiver is not known.
    static func receiverNote(receiver: String?) -> String? {
        guard let receiver = receiver, unusedReceivers.contains(receiver) else { return nil }
        return " This receiver\u{2019}s navigation filter does not use it; the rocket keeps it for a mosaic-G5, PX100 or GNSS board."
    }
}

/// IMU Mounting's captions. Fin clocking only matters where there are fins to
/// line up (AppFeatures.finControl); the Beetle has none (user 2026-11-30), so
/// it sets the nose axis alone. Android twin: SettingsScreen.mountingCaption.
enum MountingCopy {
    static func caption(manual: Bool, finControl: Bool) -> String {
        switch (manual, finControl) {
        case (true, true):
            return "Set the board axis that points to the nose and the fin clocking. Required for roll control or flight stabilization."
        case (true, false):
            return "Set the board axis that points to the nose."
        case (false, true):
            return "Finds the nose axis from gravity on the pad. It can\u{2019}t find fin clocking, so don\u{2019}t use it for roll control or flight stabilization."
        case (false, false):
            return "Finds the nose axis from gravity on the pad."
        }
    }
}
