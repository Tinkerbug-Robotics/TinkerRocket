//
//  SettingsView.swift
//  TinkerRocketApp
//
//  Per-rocket settings, edited against the ACTIVE rocket profile (issues
//  #132, #915).  An edit here is an explicit user act: it is written to the
//  profile and, when a rocket is connected, pushed live so there's no
//  disconnect/reconnect needed to apply.  Connecting is NOT such an act —
//  since #915 the next connect adopts the rocket's own settings into the
//  profile rather than re-pushing the profile over them.
//
//  LoRa frequency / TX power stay device/BS-side (not part of a profile) and
//  are shown here read-only / BS-only as before.
//

import SwiftUI
import Combine

struct SettingsView: View {
    /// The device Settings was opened on. Only its peripheral is used; the
    /// screen itself runs on the fleet's live instance (see body).
    let device: BLEDevice
    /// Edit THIS settings set offline (docs/plans/rockets-and-devices.md): a
    /// board's settings in a rocket, opened from the rocket page while that
    /// board is not connected in that rocket. `device` is then a stand-in that
    /// is never connected, so nothing is sent; edits queue for the board's
    /// next connection. nil: the connected board's active settings, as before.
    var settingsID: UUID? = nil
    @EnvironmentObject var fleet: BLEFleet   // injected by DashboardView

    /// BLEFleet replaces the BLEDevice on every disconnect/reconnect, and an
    /// out-computer flash ends in the OC's reboot. Held directly, the opened
    /// instance went dead: the Version row kept the old firmware, "Update
    /// firmware…" stayed disabled, and every config push (all guarded on
    /// `isConnected`) went nowhere until Settings was reopened (2026-10-16).
    /// Resolved here, like FirmwareUpdateView does, rather than left to the
    /// presenter: the dashboard resolves its sheets (DashboardSheet.live(in:)),
    /// but RocketProfileView presents Settings too.
    var body: some View {
        SettingsContent(device: settingsID == nil ? fleet.liveDevice(for: device) : device,
                        settingsID: settingsID)
    }
}

private struct SettingsContent: View {
    /// The fleet's live instance, swapped in by SettingsView after a
    /// reconnect. The @State below (tab, edits in progress, the LoRa
    /// switches) survives the swap; only what is read off the device changes.
    @ObservedObject var device: BLEDevice
    /// See SettingsView.settingsID.
    let settingsID: UUID?
    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var fleet: BLEFleet
    @Environment(\.dismiss) var dismiss
    /// Whole-rocket updates started on this phone: an unfinished one locks
    /// the flight computer's settings (SettingsAccess.firmwareUpdating).
    @ObservedObject private var rocketUpdates = RocketUpdateStore.shared

    /// Editing a board's settings in a rocket without that board connected
    /// there: device-state sections hide, and edits queue.
    private var offline: Bool { settingsID != nil }

    /// The board these settings are for, from My Devices.
    private var boardRecord: KnownDevice? {
        guard let unit = profile.lastUsedUnitID else { return nil }
        return fleet.knownDevices.devices.first { $0.unitID == unit }
    }

    /// What this board has (AppEdition.swift). Offline there is no live
    /// identity, so the board's family comes from what it last reported.
    private var features: AppFeatures {
        guard offline else { return device.features }
        let rec = boardRecord
        return AppFeatures(board: BoardFamily.of(fcBoard: rec?.fcBoard, ocBoard: rec?.ocBoard,
                                                 fcFirmware: rec?.fcFirmware,
                                                 ocFirmware: rec?.ocFirmware))
    }

    // App-wide display-unit preference (#160).  The picker lives on the
    // dashboard (front screen); this is read here only to show/edit the pyro
    // "altitude on descent" field in the chosen unit.  Display-layer only —
    // logs, exports, and the wire protocol stay SI.
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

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

    // Roll waypoints edited as strings; committed to the profile on change.
    @State private var rollWaypoints: [(time: String, angle: String)] = []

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
    }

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

    // #150: link mode (BS only) — device state, NOT a profile field.  The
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

    // "LoRa off" — device state (rocket NVS), NOT a profile field, so it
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

    /// Convenience: the active profile, or a throwaway default so getters have
    /// something to read before a profile is selected.  Writes always go
    /// through `updateProfile`, which no-ops when there's no active id.
    private var profile: RocketProfile {
        if let id = settingsID, let p = store.profiles.first(where: { $0.id == id }) { return p }
        return store.activeProfile ?? RocketProfile.makeDefault(name: "")
    }

    /// The rocket these settings belong to (recovery lives on it).
    private var rocket: Rocket? { store.rocket(profile.rocketId) }

    /// Editing a rocket shows its name as the title; otherwise generic.
    private var navTitle: String {
        if offline { return profile.name }
        if !device.isBaseStation, let active = store.activeProfile { return active.name }
        return "Settings"
    }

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

    private enum EditGroup { case servo, pid, rollControl, flightStabilization, rollWaypoints, pyro, recovery, antennaOffset }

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
                // Firmware update is device-level (not profile-level). BS and
                // no-profile devices have no tab bar, so they each carry a
                // single firmwareSection here. For rocket profiles it lives
                // inside generalSections so it shows on the General tab only,
                // not duplicated across every rocket tab (#314).
                if offline {
                    offlineSection
                    rocketSettingsSections
                } else if device.isBaseStation {
                    baseStationSections
                    firmwareSection
                } else if store.activeProfile == nil {
                    noProfileSection
                    firmwareSection
                } else if access.allowsFlightComputerSettings {
                    rocketSettingsSections
                } else {
                    // Swap the flight computer's sections out rather than
                    // covering the sheet: firmwareSection lives inside
                    // rocketSettingsSections (#314), and the full-sheet
                    // "Initializing…" overlay this replaces took Firmware Update
                    // down with it, so an FC stuck in its boot locked out its
                    // own fix. What the out computer answers by itself stays.
                    // Send All writes only the flight computer's settings.
                    RocketSyncSection(flightComputerUp: false)
                    if access == .firmwareUpdating {
                        FirmwareUpdateHeldSection()
                    } else if access == .rocketOff {
                        rocketOffSection
                    } else {
                        FlightComputerNotRunningSection(device: device)
                    }
                    // Nothing below goes through the flight computer: the out
                    // computer's own radio and network ID (radioSection carries
                    // both), the firmware update, and the descent profile,
                    // which never leaves the app.
                    radioSection
                    firmwareSection
                    recoverySection
                }
            }
            .navigationTitle(navTitle)
            .navigationDestination(for: Screen.self) { screen in
                switch screen {
                case .firmwareUpdate: FirmwareUpdateView(device: device)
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
            .onAppear { loadFromProfile() }
            // Test Pyro Channel (from the Pyro tab) presents the same full-screen
            // test-fire flow the dashboard uses.
            .fullScreenCover(item: $pyroTest) { run in
                PyroTestView(device: run.device, channel: run.channel)
            }
            .onChange(of: store.activeId) { _ in loadFromProfile() }
            // Leaving a tab commits its pending text edit; reloading then snaps
            // any unparseable input back to the last saved (valid) value.
            .onChange(of: tab) { _ in
                flushPendingEdits()
                loadFromProfile()
            }
            .onChange(of: focusedField) { handleFocusChange($0) }
            // Flipping the unit picker reformats the altitude pyro field from
            // the canonical (metres) profile value into the new unit.  Reload
            // (not flush) so a mid-edit value isn't re-parsed in the wrong unit.
            .onChange(of: unitSystem) { _ in reloadPyroValueStrings() }
            .onDisappear { flushPendingEdits() }
            .onReceive(device.$rocketConfig.compactMap { $0 }) { cfg in
                // Only device-owned LoRa state is hydrated from readback —
                // every other setting is owned by the profile (app is source
                // of truth) so we no longer pull config back into local state.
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
        Section(header: Text("Active Rocket")) {
            HStack {
                Image("RocketIcon")
                    .resizable().renderingMode(.template)
                    .aspectRatio(contentMode: .fit)
                    .frame(width: 20, height: 20)
                    .foregroundColor(.accentColor)
                Text(store.activeProfile?.name ?? "None selected")
                    .fontWeight(.semibold)
            }
            Text("Settings are saved per rocket. Connect to the rocket directly to change them.")
                .font(.caption)
                .foregroundColor(.secondary)
        }

        if let p = store.activeProfile {
            Section(header: Text("Summary")) {
                summaryRow("Control mode", p.controlModeLabel)
                summaryRow("Camera", cameraLabel(p.cameraType))
                summaryRow("IMU mounting", p.imuOrientSetting == 0xFF
                    ? "Auto" : "Nose \(FlightSettingsData.b2rName(code: p.imuOrientSetting))")
                summaryRow("Gain scheduling", p.gainScheduleEnabled ? "On" : "Off")
                // The profile's saved copies; what the board holds is under
                // Calibration (#1629).
                summaryRow("Mag cal in profile", p.magCal == nil ? "Not saved" : "Saved")
                summaryRow("Gyro cal in profile", p.sensorCal == nil ? "Not saved" : "Saved")
            }
        }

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
                Text(appNetworkName.isEmpty ? "Not set" : appNetworkName)
                Spacer()
                Text("ID: \(appNetworkID)")
                    .foregroundColor(.secondary)
                    .font(.system(.body, design: .monospaced))
            }
            HStack {
                Text("This device")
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

    // MARK: - No active profile

    /// Offline: what these settings are and what happens to an edit.
    private var offlineSection: some View {
        Section {
            VStack(alignment: .leading, spacing: 6) {
                Label("\(boardRecord?.effectiveName ?? "This board") is not connected in \(profile.name)",
                      systemImage: "antenna.radiowaves.left.and.right.slash")
                    .font(.subheadline)
                Text("Changes are saved and sent when it next connects in this rocket. Radio, network ID, firmware and calibration need the board connected.")
                    .font(.caption).foregroundColor(.secondary)
                let queued = ConfigGroup.parse(profile.pendingGroups)
                if !queued.isEmpty {
                    Text("Waiting to send: \(queued.map(\.label).joined(separator: ", "))")
                        .font(.caption).foregroundColor(.orange)
                }
            }
            .padding(.vertical, 2)
        }
    }

    /// A connected board in no rocket: pick one (its settings are then read).
    private var noProfileSection: some View {
        WhichRocketSection(device: device)
    }

    // MARK: - Rocket settings (profile-backed)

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
        // The connect-time sync section (status, calibration prompts,
        // Send All): here since the Rockets screen became only the
        // picker (2026-12-05). General is where the landing tab and the
        // calibrations are.
        if !offline { RocketSyncSection() }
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
        // Everything below only ever reaches the fins through the servo
        // driver, so with servo control off it is all inert — the bench jog
        // included, since it cannot move a servo the FC never writes to.
        // Dimmed and locked rather than removed: the values stay readable for
        // a preflight check, and a tab that collapses to a single row reads as
        // broken rather than as switched off.
        Group {
            pidGainsSection
            servoSection
            controlModeSection
            if profile.flightStabilizationEnabled {
                flightStabilizationSection
            } else {
                rollControlSection
            }
            finLayoutSection
        }
        .disabled(!profile.servoControlEnabled)
        .opacity(profile.servoControlEnabled ? 1.0 : 0.5)
    }

    /// The master switch for everything else on this tab, so it sits alone at
    /// the top of it rather than buried mid-way down the Servo section.  Plain
    /// header, no "Sent" badge: it pushes on tap through `bind`, and borrowing
    /// `servoApplied` would flash "Sent" here every time the servo CALIBRATION
    /// group applied.
    private var servoEnableSection: some View {
        Section(header: Text("Servo Control")) {
            Toggle("Enable Servo Control", isOn: bind(\.servoControlEnabled) {
                device.sendServoControlConfig(enabled: $0)
            })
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
            Toggle("Velocity Gain Scheduling", isOn: bind(\.gainScheduleEnabled) {
                device.sendGainScheduleConfig(enabled: $0)
            })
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
        }
    }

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

    @ViewBuilder
    private var pyroSections: some View {
        // One AnyView per channel, for the reason in rocketSettingsSections.
        AnyView(pyroChannelSection(1))
        AnyView(pyroChannelSection(2))
        AnyView(pyroChannelSection(3))
        AnyView(pyroChannelSection(4))
        Section {
            Text("One shared arm switch closes briefly for each fire pulse. Test continuity and test-fire before flight.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    // Recovery descent profile (#191).  These fields live only in the app
    // profile (landing-prediction + drift-cast inputs) and are never sent to
    // the rocket — hence no "Sent" badge and no BLE push on apply.  The
    // static header also keeps this section free of telemetry-driven
    // re-renders next to a focused TextField (#361).
    @ViewBuilder
    private var recoverySection: some View {
        Section(header: Text("Recovery"), footer: Text(RecoveryFields.footer)) {
            stringRow("Apogee", text: $sApogee, field: .apogee, unit: "ft", decimal: true)
            stringRow("Drogue Rate", text: $sDrogueRate, field: .drogueRate, unit: "fps", decimal: true)
            stringRow("Main Deploy", text: $sMainDeployAlt, field: .mainDeployAlt, unit: "ft", decimal: true)
            stringRow("Main Rate", text: $sMainRate, field: .mainRate, unit: "fps", decimal: true)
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
                    // #1775: red, and the pyro config held back (applyPyroConfig),
                    // while this channel's saved trigger is one the rocket refuses.
                    Text(PyroTriggerRule.rangeText(mode: wireMode, unitSystem: unitSystem))
                        .foregroundColor(PyroTriggerRule.acceptsValue(mode: wireMode,
                                                                      value: pyroChannelTriggerValue(ch))
                                         ? .secondary : .red)
                }
                .font(.caption)
                // Staging / air start: the channel's ascent limits (owner's
                // decision 2026-12-06): the max tilt since launch, latched,
                // the max tilt when it fires, the min height above the pad
                // and min climb rate when the delay runs out, and delay
                // until (its predicted tilt and max delay). Each
                // caption is red, and the pyro config held back
                // (applyPyroConfig), while the stored value is one the rocket
                // refuses.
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
    /// predicted tilt and max delay). Each caption is red, and the pyro config
    /// held back (applyPyroConfig), while the stored value is one the rocket
    /// refuses.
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
        Text(PyroTriggerRule.tiltEverRangeText(
            whenItFires: PyroTriggerRule.tiltToSend(text: sPyroTilt[idx])))
            .font(.caption)
            .foregroundColor(PyroTriggerRule.acceptsTiltEver(pyroChannelMaxTiltEver(ch),
                                                             whenItFires: pyroChannelMaxTilt(ch))
                             ? .secondary : .red)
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
        Text(PyroTriggerRule.tiltRangeText)
            .font(.caption)
            .foregroundColor(PyroTriggerRule.acceptsTilt(pyroChannelMaxTilt(ch))
                             ? .secondary : .red)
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
        Text(PyroTriggerRule.minHeightRangeText(unitSystem: unitSystem))
            .font(.caption)
            .foregroundColor(PyroTriggerRule.acceptsMinHeight(pyroChannelMinHeight(ch))
                             ? .secondary : .red)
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
        Text(PyroTriggerRule.minClimbRangeText(unitSystem: unitSystem))
            .font(.caption)
            .foregroundColor(PyroTriggerRule.acceptsMinClimb(pyroChannelMinClimb(ch))
                             ? .secondary : .red)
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
                Text(PyroTriggerRule.untilTiltRangeText(
                    whenItFires: PyroTriggerRule.tiltToSend(text: sPyroTilt[idx])))
                    .foregroundColor(PyroTriggerRule.acceptsUntilTilt(pyroChannelUntilTilt(ch),
                                                                      whenItFires: pyroChannelMaxTilt(ch))
                                     ? .secondary : .red)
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
                Text(PyroTriggerRule.untilMaxDelayRangeText(
                    delay: PyroTriggerRule.valueToSend(
                        text: sPyroValue[idx], mode: wireMode, unitSystem: unitSystem,
                        loadedText: formatPyro(pyroChannelTriggerValue(ch), mode: wireMode),
                        loadedMode: wireMode, loadedValue: pyroChannelTriggerValue(ch))))
                    .foregroundColor(PyroTriggerRule.acceptsUntilMaxDelay(pyroChannelUntilMax(ch),
                                                                          delay: pyroChannelTriggerValue(ch))
                                     ? .secondary : .red)
            }
            .font(.caption)
        }
        Text(PyroTriggerRule.ascentHelpText)
            .font(.caption).foregroundColor(.secondary)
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

    // MARK: - Per-channel profile accessors (centralise the 4-channel switch)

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

    private func setPyroValue(_ ch: Int, in p: inout RocketProfile, _ value: Float) {
        switch ch {
        case 1: p.pyro1TriggerValue = value
        case 2: p.pyro2TriggerValue = value
        case 3: p.pyro3TriggerValue = value
        case 4: p.pyro4TriggerValue = value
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

    private func setPyroMaxTilt(_ ch: Int, in p: inout RocketProfile, _ value: UInt8) {
        switch ch {
        case 1: p.pyro1MaxTiltDeg = value
        case 2: p.pyro2MaxTiltDeg = value
        case 3: p.pyro3MaxTiltDeg = value
        case 4: p.pyro4MaxTiltDeg = value
        default: break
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

    private func setPyroMaxTiltEver(_ ch: Int, in p: inout RocketProfile, _ value: UInt8) {
        switch ch {
        case 1: p.pyro1MaxTiltEverDeg = value
        case 2: p.pyro2MaxTiltEverDeg = value
        case 3: p.pyro3MaxTiltEverDeg = value
        case 4: p.pyro4MaxTiltEverDeg = value
        default: break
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

    private func setPyroMinHeight(_ ch: Int, in p: inout RocketProfile, _ value: Float) {
        switch ch {
        case 1: p.pyro1AscentMinHeightM = value
        case 2: p.pyro2AscentMinHeightM = value
        case 3: p.pyro3AscentMinHeightM = value
        case 4: p.pyro4AscentMinHeightM = value
        default: break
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

    private func setPyroMinClimb(_ ch: Int, in p: inout RocketProfile, _ value: Float) {
        switch ch {
        case 1: p.pyro1AscentMinClimbMps = value
        case 2: p.pyro2AscentMinClimbMps = value
        case 3: p.pyro3AscentMinClimbMps = value
        case 4: p.pyro4AscentMinClimbMps = value
        default: break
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

    private func setPyroUntilTilt(_ ch: Int, in p: inout RocketProfile, _ value: UInt8) {
        switch ch {
        case 1: p.pyro1UntilTiltDeg = value
        case 2: p.pyro2UntilTiltDeg = value
        case 3: p.pyro3UntilTiltDeg = value
        case 4: p.pyro4UntilTiltDeg = value
        default: break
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
            HStack {
                Text(offline ? "Rocket" : "Active rocket")
                Spacer()
                Text(profile.name).foregroundColor(.secondary)
            }
            if let board = boardRecord {
                HStack {
                    Text("Board")
                    Spacer()
                    Text(board.effectiveName).foregroundColor(.secondary)
                }
            }
        }

        // The rocket's own values (user 2026-11-30: moved here from the Pyro
        // tab), under the rocket they belong to.
        recoverySection

        // Calibration acts on the connected board itself: not offline.
        if !offline {
            Section("Calibration") {
                // #1629: what THIS flight computer holds, read from the board
                // (never the profile). Each status row opens its calibration.
                BoardCalibrationRows(device: device)
            }
        }

        Section("IMU Mounting") {
            Picker("Mode", selection: orientModeBinding) {
                Text("Manual").tag(0)
                Text("Pad auto-detect").tag(1)
            }
            .pickerStyle(.segmented)

            if profile.imuOrientSetting != 0xFF {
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
                    Text("Active on rocket")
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
            return "Update this rocket\u{2019}s firmware to turn the radio off."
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
                updateProfile { $0.imuOrientSetting = v }
                if device.isConnected { device.sendImuOrientationConfig(v) }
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
        updateProfile { $0.imuOrientSetting = v }
        if device.isConnected { device.sendImuOrientationConfig(v) }
    }

    // #1485: the fastest IMU rate the connected rocket flies. nil when there
    // is nothing to go on yet (not connected, or no readback so far), so the
    // profile can still be set up for the rocket it belongs to; a readback
    // without "irmax" is firmware from before the 8k rates.
    private var imuRateMaxHz: UInt16? {
        guard device.isConnected, let cfg = device.rocketConfig else { return nil }
        return cfg.imuRateMaxHz ?? RocketProfile.imuRateBaselineMaxHz
    }

    // The choices this rocket can fly, plus whatever the profile already holds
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
        // The mosaic-G5's or PX100's detailed GNSS log is what holds this rocket at 4k.
        let gnssHint = gnssLogHoldsImuAt4k
            ? " The 8k rates need GNSS Logging set to Reduced." : ""
        if let maxHz = imuRateMaxHz, peak > maxHz {
            return "This rocket logs at up to \(maxHz) Hz. It keeps its current rate until you pick a supported one." + gnssHint
        }
        if !gnssHint.isEmpty {
            return "With detailed GNSS logging, this rocket logs at up to 4k." + gnssHint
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
            set: { hz in
                updateProfile { $0.imuRateHz = hz }
                if device.isConnected { device.sendImuRateConfig(hz) }
            })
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
                return "Update this rocket\u{2019}s firmware to use this setting."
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
            set: { setting in
                updateProfile { $0.gnssLogSetting = setting }
                if device.isConnected { device.sendGnssLogConfig(setting) }
            })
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
                    if let error = antennaInputError {
                        Text(error)
                            .font(.caption).foregroundColor(.red)
                    }
                }
            }
            .disabled(antennaOffsetLocked)
        }
    }

    /// The picker reads Measured for a measured profile, and for one the user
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
            return text + " Update this rocket\u{2019}s firmware to use this setting."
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
            text += " Sent to the rocket; the flight computer has not reported it yet."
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
                    updateProfile { $0.antennaOffset = .unknown }
                    loadAntennaFields(.unknown)
                    if device.isConnected { device.sendAntennaOffsetConfig(.unknown) }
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
    /// when unknown — an Unknown profile's zeros are no measurement.
    private func loadAntennaFields(_ offset: AntennaOffset) {
        sAntX = offset.known ? String(offset.xMm) : ""
        sAntY = offset.known ? String(offset.yMm) : ""
        sAntZ = offset.known ? String(offset.zMm) : ""
        antennaTyped = false
    }

    /// Commit the three fields: all three valid, or nothing is stored or sent
    /// (the inline error stays up). A no-op once the picker is back on
    /// Unknown, so a field that loses focus after that cannot undo it.
    private func applyAntennaOffset() {
        guard antennaMeasuredShown,
              let x = AntennaOffset.parseMm(sAntX),
              let y = AntennaOffset.parseMm(sAntY),
              let z = AntennaOffset.parseMm(sAntZ)
        else { return }
        let offset = AntennaOffset(known: true, xMm: x, yMm: y, zMm: z)
        antennaDraft = false
        loadAntennaFields(offset)
        updateProfile { $0.antennaOffset = offset }
        if device.isConnected, !antennaOffsetLocked { device.sendAntennaOffsetConfig(offset) }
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
            // The picker is the profile; this is what the flight computer holds.
            FlightStabilizationStateLine(check: FlightStabilizationStateCheck.evaluate(
                profile: profile, config: device.rocketConfig,
                isConnected: device.isConnected,
                isBaseStation: device.isBaseStation))
        }
    }

    private var rollControlSection: some View {
        Section(header: configHeader("Roll Control", applied: rollControlApplied)) {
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

            if profile.useAngleControl {
                rollWaypointEditor
            }

            Text("Saved to this rocket and kept across reboots.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    private var finLayoutSection: some View {
        Section(header: configHeader("Fin Layout", applied: finApplied)) {
            FinLayoutView(
                device: device,
                ringMode: profile.finRingMode,
                servoAtSlot: profile.finServoAtSlot,
                reverse: profile.finReverse,
                rollReverse: profile.finRollReverse,
                canJog: device.isConnected && !device.isBaseStation && device.telemetry.pwr_pin_on,
                finMinDeg: Double(profile.finMinDeg),
                finMaxDeg: Double(profile.finMaxDeg),
                onSetRingMode: { m in updateProfile { $0.finRingMode = m }; applyFinConfig() },
                onSetServoAtSlot: { s in updateProfile { $0.finServoAtSlot = s }; applyFinConfig() },
                onSetReverse: { r in updateProfile { $0.finReverse = r }; applyFinConfig() },
                onSetRollReverse: { r in updateProfile { $0.finRollReverse = r }; applyFinConfig() }
            )
            // The jog is a servo test.
            if let refusal = device.startRefusal, refusal.test == .servoTest {
                Text(refusal.text)
                    .font(.caption).foregroundColor(.orange)
            }
            Text("Map each servo to its fin and set the ring (+ or \u{00D7} at 45\u{00B0}). If the rocket rolls the wrong way in ground test, flip Reverse roll direction. The per-fin toggles fix a single wrong fin. Jog each servo to check its direction.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    // The section body is split into three @ViewBuilder pieces purely to stay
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
            flightStabilizationTiltFields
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
                DriftCastView(device: offline ? nil : device, rocketId: profile.rocketId)
            }
            Text("Aim point for a landing target, from forecast winds.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    /// Per-law tuning. The other law's values stay in the profile and keep
    /// going out on the wire, so switching laws never zeroes its tune.
    @ViewBuilder private var flightStabilizationLawFields: some View {
        if profile.pnFlightStabilizationLaw == 0 {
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
        } else {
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
            Text("Lateral accel = \u{2212}kp\u{00D7}offset \u{2212} kd\u{00D7}velocity. Both must be above 0 and at most 10, or the rocket keeps its previous values.")
                .font(.caption).foregroundColor(.secondary)
        }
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
            Text(profile.pnFlightStabilizationLaw == 0
                 ? "Nav gain sets how hard it steers (3\u{2013}5). Below Min Speed, steering stops but roll is still held."
                 : "Below Min Speed, steering stops but roll is still held.")
                .font(.caption).foregroundColor(.secondary)
        }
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

        if rollWaypoints.count < 8 {
            Button {
                let defaultTime = rollWaypoints.isEmpty ? "0.0" :
                    String(format: "%.1f", (Double(rollWaypoints.last?.time ?? "0") ?? 0) + 1.0)
                rollWaypoints.append((time: defaultTime, angle: "0"))
                applyRollProfile()
            } label: {
                HStack { Image(systemName: "plus.circle.fill"); Text("Add Waypoint") }
            }
        }

        Button(role: .destructive) {
            rollWaypoints.removeAll()
            updateProfile { $0.rollWaypoints = [] }
            if device.isConnected { device.sendRollProfileClear() }
            showApplied($rollControlApplied)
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

    // MARK: - Profile bindings

    private func updateProfile(_ mutate: (inout RocketProfile) -> Void) {
        if let id = settingsID {
            store.updateOffline(id, mutate)
            return
        }
        guard let id = store.activeId else { return }
        store.update(id, mutate)
    }

    /// Binding into a profile field that persists the edit and, when a rocket
    /// is connected, pushes it live via `push`.
    private func bind<T>(_ kp: WritableKeyPath<RocketProfile, T>,
                         push: @escaping (T) -> Void) -> Binding<T> {
        Binding(
            get: { profile[keyPath: kp] },
            set: { newValue in
                updateProfile { $0[keyPath: kp] = newValue }
                if device.isConnected { push(newValue) }
            })
    }

    private var cameraBinding: Binding<Int> {
        Binding(
            get: { Int(profile.cameraType) },
            set: { newValue in
                updateProfile { $0.cameraType = UInt8(clamping: newValue) }
                if device.isConnected { device.sendCameraConfig(cameraType: UInt8(clamping: newValue)) }
            })
    }

    private var angleControlBinding: Binding<Bool> {
        Binding(
            get: { profile.useAngleControl },
            set: { newValue in
                updateProfile { $0.useAngleControl = newValue }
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
                    updateProfile { $0.flightStabilizationEnabled = true; $0.useAngleControl = false }
                } else {
                    updateProfile {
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
                updateProfile { $0.pnFlightStabilizationLaw = newValue }
                applyFlightStabilizationConfig()
            })
    }

    // Pyro enable / mode apply immediately (like toggles); the trigger value
    // commits on focus loss via the .pyro EditGroup.
    private func pyroEnabledBinding(_ ch: Int) -> Binding<Bool> {
        Binding(
            get: { pyroChannelEnabled(ch) },
            set: { newValue in
                updateProfile { setPyroEnabled(ch, in: &$0, newValue) }
                applyPyroConfig()
            })
    }

    private func pyroModeBinding(_ ch: Int) -> Binding<Int> {
        Binding(
            get: { Int(pyroChannelTriggerMode(ch)) },
            set: { newValue in
                updateProfile { setPyroMode(ch, in: &$0, UInt8(newValue)) }
                reloadPyroValueStrings()   // reformat for the new unit (s vs m, 0.1 vs 0.01 s)
                applyPyroConfig()
            })
    }

    /// Delay until applies on the switch, like Enabled. Switched on, the max
    /// delay starts at the one held (10 s unless changed), or at the delay on
    /// screen when that is later; the field shows it before applyPyroConfig
    /// reads the fields back.
    private func pyroUntilOnBinding(_ ch: Int) -> Binding<Bool> {
        Binding(
            get: { pyroChannelUntilOn(ch) },
            set: { newValue in
                let idx = ch - 1
                var start: Float?
                if newValue {
                    let delay = parsePyroValue(sPyroValue[idx], mode: pyroChannelTriggerMode(ch),
                                               fallback: pyroChannelTriggerValue(ch))
                    let held = parsePyroUntilMax(sPyroUntilMax[idx], fallback: pyroChannelUntilMax(ch))
                    start = PyroTriggerRule.untilMaxDelayStart(held, delay: delay)
                }
                updateProfile {
                    setPyroUntilOn(ch, in: &$0, newValue)
                    if let start { setPyroUntilMax(ch, in: &$0, start) }
                }
                if let start { sPyroUntilMax[idx] = PyroTriggerRule.untilMaxDelayText(start) }
                applyPyroConfig()
            })
    }

    // MARK: - String ↔ profile sync

    private func loadFromProfile() {
        let p = profile
        sBias1 = formatInt(Double(p.servoBias1))
        sBias2 = formatInt(Double(p.servoBias2))
        sBias3 = formatInt(Double(p.servoBias3))
        sBias4 = formatInt(Double(p.servoBias4))
        sServoHz = formatInt(Double(p.servoHz))
        sServoMinUs = formatInt(Double(p.servoMinUs))
        sServoMaxUs = formatInt(Double(p.servoMaxUs))
        sFinTravelDeg = formatDecimal(Double(p.finTravelDeg))
        sPidKp = formatDecimal(Double(p.pidKp))
        sPidKi = formatDecimal(Double(p.pidKi))
        sPidKd = formatDecimal(Double(p.pidKd))
        sPidMinCmd = formatDecimal(Double(p.pidMinCmd))
        sPidMaxCmd = formatDecimal(Double(p.pidMaxCmd))
        sRollDelayMs = formatInt(Double(p.rollDelayMs))
        sRollMinSpeed = formatDecimal(Double(p.rollMinSpeedMps))
        sRateCapDps = formatInt(Double(p.rateCapDps))
        sKpAngle = formatDecimal(Double(p.kpAngle))
        sIntegralSep = formatInt(Double(p.integralSepThreshold))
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
        rollWaypoints = p.rollWaypoints.map {
            (time: trimFloat($0.timeSeconds), angle: trimFloat($0.angleDeg))
        }
        // Recovery is the rocket's, not the board's.
        let r = store.rocket(p.rocketId)
        sDrogueRate = formatInt(r?.drogueRateFps ?? p.drogueRateFps)
        sMainRate = formatInt(r?.mainRateFps ?? p.mainRateFps)
        sMainDeployAlt = formatInt(r?.mainDeployAltAglFt ?? p.mainDeployAltAglFt)
        sApogee = formatInt(r?.apogeeAglFt ?? Rocket(name: "").apogeeAglFt)
        loadAntennaFields(p.antennaOffset)
        antennaDraft = false
        reloadPyroValueStrings()
    }

    private func reloadPyroValueStrings() {
        for ch in 1...4 {
            sPyroValue[ch - 1] = formatPyro(pyroChannelTriggerValue(ch),
                                             mode: pyroChannelTriggerMode(ch))
            sPyroTilt[ch - 1] = String(pyroChannelMaxTilt(ch))
            sPyroTiltEver[ch - 1] = String(pyroChannelMaxTiltEver(ch))
            sPyroMinHeight[ch - 1] = PyroTriggerRule.minHeightText(pyroChannelMinHeight(ch), unitSystem: unitSystem)
            sPyroMinClimb[ch - 1] = PyroTriggerRule.minClimbText(pyroChannelMinClimb(ch), unitSystem: unitSystem)
            sPyroUntilTilt[ch - 1] = String(pyroChannelUntilTilt(ch))
            sPyroUntilMax[ch - 1] = PyroTriggerRule.untilMaxDelayText(pyroChannelUntilMax(ch))
        }
    }

    /// Time-after-apogee shows one decimal (seconds); an ascent delay two, as
    /// the rocket reads it back (a staging delay of 0.75 s is not 0.8);
    /// altitude is stored in metres but shown in the display unit, whole
    /// numbers (#160).
    private func formatPyro(_ v: Float, mode: UInt8) -> String {
        if PyroTriggerRule.isAscent(mode) { return String(format: "%.2f", v) }
        if !PyroTriggerRule.isAltitude(mode) { return String(format: "%.1f", v) }
        return String(format: "%.0f", UnitFormatter.metersToDisplay(Double(v), system: unitSystem))
    }

    /// Inverse of `formatPyro`: parse an entered value back to canonical units
    /// — seconds for time mode, metres for altitude mode (entered in the
    /// display unit).
    ///
    /// #1775 (PyroTriggerRule.valueToSend): text left as `formatPyro` showed it
    /// keeps the stored value (an altitude is shown rounded, so re-parsing it
    /// would move it), and an entry that is not a finite number keeps it too,
    /// as an unparseable one always did (`Float("nan")` parses, so the old
    /// guard let NaN through). A finite entry the rocket would refuse is
    /// stored, so the field and the profile agree: the channel's range caption
    /// turns red, and applyPyroConfig sends nothing until it passes.
    private func parsePyroValue(_ s: String, mode: UInt8, fallback: Float) -> Float {
        PyroTriggerRule.valueToSend(text: s, mode: mode, unitSystem: unitSystem,
                                    loadedText: formatPyro(fallback, mode: mode),
                                    loadedMode: mode, loadedValue: fallback) ?? fallback
    }

    /// A tilt field (when it fires, or since launch) back to whole degrees
    /// (PyroTriggerRule.tiltToSend). Not a number keeps the stored one; one
    /// outside the range the rocket accepts is stored, so the field and the
    /// profile agree: that tilt's caption turns red and applyPyroConfig sends
    /// nothing until it passes (#1775's rule).
    private func parsePyroTilt(_ s: String, fallback: UInt8) -> UInt8 {
        PyroTriggerRule.tiltToSend(text: s) ?? fallback
    }

    /// The min height field back to meters (PyroTriggerRule.minHeightToSend):
    /// text left as reloadPyroValueStrings showed it keeps the stored value
    /// (shown in whole units, so re-parsing it would move it); not a number
    /// keeps it too; one outside the range is stored, and its caption turns
    /// red, as for the tilts.
    private func parsePyroMinHeight(_ s: String, fallback: Float) -> Float {
        PyroTriggerRule.minHeightToSend(text: s, unitSystem: unitSystem,
                                        loadedText: PyroTriggerRule.minHeightText(fallback, unitSystem: unitSystem),
                                        loadedValue: fallback) ?? fallback
    }

    /// The min climb rate field back to m/s, by the height's rule.
    private func parsePyroMinClimb(_ s: String, fallback: Float) -> Float {
        PyroTriggerRule.minClimbToSend(text: s, unitSystem: unitSystem,
                                       loadedText: PyroTriggerRule.minClimbText(fallback, unitSystem: unitSystem),
                                       loadedValue: fallback) ?? fallback
    }

    /// Delay until's max delay field back to seconds
    /// (PyroTriggerRule.untilMaxDelayToSend), by the height's rule: text left
    /// as shown keeps the stored value, not a number keeps it too, and one
    /// outside the range is stored with its caption red.
    private func parsePyroUntilMax(_ s: String, fallback: Float) -> Float {
        PyroTriggerRule.untilMaxDelayToSend(text: s, loadedText: PyroTriggerRule.untilMaxDelayText(fallback),
                                            loadedValue: fallback) ?? fallback
    }

    private func formatInt(_ v: Double) -> String {
        v == v.rounded() ? String(Int(v)) : String(v)
    }

    private func formatDecimal(_ v: Double) -> String {
        let s = String(format: "%.6f", v)
        var trimmed = s
        while trimmed.hasSuffix("0") && !trimmed.hasSuffix(".0") { trimmed.removeLast() }
        return trimmed
    }

    private func trimFloat(_ v: Float) -> String {
        v == v.rounded() ? String(Int(v)) : String(v)
    }

    /// #1079: `Double(String)` accepts "inf"/"infinity"/"nan" case-insensitively
    /// and returns infinity for any literal that overflows — a plain run of
    /// digits does it. The servo and roll apply paths then narrow with
    /// `Int(...)`, which TRAPS on a non-finite Double and kills the app. Every
    /// numeric settings field goes through here, so one guard covers them all;
    /// a rejected entry falls back, which is what Android's `toIntOrNull()`
    /// already did.
    private func parseDouble(_ s: String, fallback: Double) -> Double {
        guard let d = Double(s), d.isFinite else { return fallback }
        return d
    }

    /// Float twin of `parseDouble` — same non-finite guard (#1079).
    private func parseFloat(_ s: String, fallback: Float) -> Float {
        guard let f = Float(s), f.isFinite else { return fallback }
        return f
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
        HStack { Text(label); Spacer(); Text(value).foregroundColor(.secondary) }
    }

    private func cameraLabel(_ t: UInt8) -> String {
        switch t { case 1: return "GoPro"; case 2: return "RunCam"; default: return "None" }
    }

    private func cameraHint(_ t: Int) -> String {
        switch t {
        case 1: return "Triggers the GoPro through its shutter pin."
        case 2: return "Controls the RunCam over its serial port."
        default: return "No camera connected."
        }
    }

    // MARK: - Apply actions (write profile + push when connected)

    private func applyServoConfig() {
        let b1 = Int16(clamping: Int(parseDouble(sBias1, fallback: Double(profile.servoBias1)).rounded()))
        let b2 = Int16(clamping: Int(parseDouble(sBias2, fallback: Double(profile.servoBias2)).rounded()))
        let b3 = Int16(clamping: Int(parseDouble(sBias3, fallback: Double(profile.servoBias3)).rounded()))
        let b4 = Int16(clamping: Int(parseDouble(sBias4, fallback: Double(profile.servoBias4)).rounded()))
        let hz = Int16(clamping: Int(parseDouble(sServoHz, fallback: Double(profile.servoHz)).rounded()))
        let mn = Int16(clamping: Int(parseDouble(sServoMinUs, fallback: Double(profile.servoMinUs)).rounded()))
        let mx = Int16(clamping: Int(parseDouble(sServoMaxUs, fallback: Double(profile.servoMaxUs)).rounded()))
        let travel = Float(parseDouble(sFinTravelDeg, fallback: Double(profile.finTravelDeg)))

        updateProfile {
            $0.servoBias1 = b1; $0.servoBias2 = b2; $0.servoBias3 = b3; $0.servoBias4 = b4
            $0.servoHz = hz; $0.servoMinUs = mn; $0.servoMaxUs = mx
            $0.finTravelDeg = travel
        }
        // #449: the endpoint angles the FC calibrates against are derived from the
        // travel, never typed — so the pair it receives always describes a real servo.
        let fmn = -travel / 2, fmx = travel / 2
        if device.isConnected {
            device.sendServoConfig(biases: [b1, b2, b3, b4], hz: hz, minUs: mn, maxUs: mx,
                                   finMinDeg: fmn, finMaxDeg: fmx)
        }
        showApplied($servoApplied)
    }

    private func applyPyroConfig() {
        // Parse all four text fields back to canonical units, then push.
        var parsed: [Float] = [0, 0, 0, 0]
        var tilts: [UInt8] = [0, 0, 0, 0]
        var tiltsEver: [UInt8] = [0, 0, 0, 0]
        var heights: [Float] = [0, 0, 0, 0]
        var climbs: [Float] = [0, 0, 0, 0]
        var untilTilts: [UInt8] = [0, 0, 0, 0]
        var untilMaxes: [Float] = [0, 0, 0, 0]
        for ch in 1...4 {
            parsed[ch - 1] = parsePyroValue(
                sPyroValue[ch - 1],
                mode: pyroChannelTriggerMode(ch),
                fallback: pyroChannelTriggerValue(ch))
            tilts[ch - 1] = parsePyroTilt(sPyroTilt[ch - 1], fallback: pyroChannelMaxTilt(ch))
            tiltsEver[ch - 1] = parsePyroTilt(sPyroTiltEver[ch - 1], fallback: pyroChannelMaxTiltEver(ch))
            heights[ch - 1] = parsePyroMinHeight(sPyroMinHeight[ch - 1], fallback: pyroChannelMinHeight(ch))
            climbs[ch - 1] = parsePyroMinClimb(sPyroMinClimb[ch - 1], fallback: pyroChannelMinClimb(ch))
            untilTilts[ch - 1] = parsePyroTilt(sPyroUntilTilt[ch - 1], fallback: pyroChannelUntilTilt(ch))
            untilMaxes[ch - 1] = parsePyroUntilMax(sPyroUntilMax[ch - 1], fallback: pyroChannelUntilMax(ch))
        }
        updateProfile {
            for ch in 1...4 {
                setPyroValue(ch, in: &$0, parsed[ch - 1])
                setPyroMaxTilt(ch, in: &$0, tilts[ch - 1])
                setPyroMaxTiltEver(ch, in: &$0, tiltsEver[ch - 1])
                setPyroMinHeight(ch, in: &$0, heights[ch - 1])
                setPyroMinClimb(ch, in: &$0, climbs[ch - 1])
                setPyroUntilTilt(ch, in: &$0, untilTilts[ch - 1])
                setPyroUntilMax(ch, in: &$0, untilMaxes[ch - 1])
            }
        }
        // #1775: every field shows what is now stored, so an entry that did
        // not parse snaps back instead of staying on screen as if it were set.
        reloadPyroValueStrings()
        let channels = ActiveRocketSyncer.pyroChannels(profile)
        // #1775: this view sends on every toggle, so an edit part-way (a
        // channel switched to altitude, or to an ascent mode, before its value
        // is typed), or a value or tilt typed outside the range, holds a
        // trigger the rocket refuses.
        // sendPyroConfig holds such a config back; here it also gets no "Sent"
        // badge, and the channel's range caption is red until it passes.
        guard !PyroTriggerRule.anyRefused(channels) else { return }
        if device.isConnected {
            device.sendPyroConfig(channels: channels)
            // #1078: the mirror now lives inside sendPyroConfig, so every
            // caller gets it — including the whole-profile push, which is where
            // it was missing.
        }
        showApplied($pyroApplied)
    }

    // Recovery fields are app-only (#191): "apply" is just parse + persist —
    // no BLE push, no "Sent" badge.  Non-positive rates/altitudes are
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
    }

    private func applyPIDConfig() {
        let kp = Float(parseDouble(sPidKp, fallback: Double(profile.pidKp)))
        let ki = Float(parseDouble(sPidKi, fallback: Double(profile.pidKi)))
        let kd = Float(parseDouble(sPidKd, fallback: Double(profile.pidKd)))
        let mn = Float(parseDouble(sPidMinCmd, fallback: Double(profile.pidMinCmd)))
        let mx = Float(parseDouble(sPidMaxCmd, fallback: Double(profile.pidMaxCmd)))

        updateProfile {
            $0.pidKp = kp; $0.pidKi = ki; $0.pidKd = kd; $0.pidMinCmd = mn; $0.pidMaxCmd = mx
        }
        if device.isConnected {
            device.sendPIDConfig(kp: kp, ki: ki, kd: kd, minCmd: mn, maxCmd: mx)
        }
        showApplied($pidApplied)
    }

    private func applyRollControlConfig() {
        // #1079: parseDouble/parseFloat, never the bare initialisers — an
        // "inf" here reached `Int(...)` and trapped.
        let delayMs = UInt16(clamping: Int(parseDouble(sRollDelayMs, fallback: Double(profile.rollDelayMs))))
        let rateCap = max(0, parseFloat(sRateCapDps, fallback: profile.rateCapDps))
        let kpAngle = max(0, parseFloat(sKpAngle, fallback: profile.kpAngle))
        let iwind   = max(0, parseFloat(sIntegralSep, fallback: profile.integralSepThreshold))
        // Clamped to the firmware's accepted range: the FC rejects anything
        // above it outright, and a gate that never opens means no roll control
        // for the whole flight.
        let minSpeed = min(300, max(0, parseFloat(sRollMinSpeed, fallback: profile.rollMinSpeedMps)))
        let useAngle = profile.useAngleControl
        updateProfile {
            $0.rollDelayMs = delayMs
            $0.rollMinSpeedMps = minSpeed
            $0.rateCapDps = rateCap
            $0.kpAngle = kpAngle
            $0.integralSepThreshold = iwind
        }
        if device.isConnected {
            device.sendRollControlConfig(useAngleControl: useAngle, rollDelayMs: delayMs, rateCapDps: rateCap,
                                         kpAngle: kpAngle, integralSepThreshold: iwind,
                                         rollMinSpeedMps: minSpeed)
        }
        showApplied($rollControlApplied)
    }

    private func applyFinConfig() {
        if device.isConnected {
            device.sendFinConfig(ringMode: profile.finRingMode,
                                 servoAtSlot: profile.finServoAtSlot,
                                 reverse: profile.finReverse,
                                 rollReverse: profile.finRollReverse)
        }
        showApplied($finApplied)
    }

    private func applyFlightStabilizationConfig() {
        let navGain    = max(0, parseFloat(sPnNavGain,    fallback: profile.pnNavGain))
        let maxAccel   = max(0, parseFloat(sPnMaxAccel,   fallback: profile.pnMaxAccel))
        let accelToFin = max(0, parseFloat(sPnAccelToFin, fallback: profile.pnAccelToFin))
        let maxFin     = max(0, parseFloat(sPnMaxFin,     fallback: profile.pnMaxFinDeg))
        let minSpeed   = max(0, parseFloat(sPnMinSpeed,   fallback: profile.pnMinSpeed))
        let coastDelay = profile.pnCoastDelayMs  // inert in FW; flight stabilization activation = rollDelayMs (Activation Delay)
        let targetAlt  = max(0, parseFloat(sPnTargetAlt,  fallback: profile.pnTargetAltM))
        // Station-keep gains (#534).  Same floor-of-0 idiom as the rest — note
        // Float("nan") survives it; the FC's (0, 10] gates are the real guard and
        // they log on rejection.  Both laws' values are sent every time.
        let kpPos      = max(0, parseFloat(sPnKpPos,      fallback: profile.pnKpPos))
        let kdVel      = max(0, parseFloat(sPnKdVel,      fallback: profile.pnKdVel))
        // Tilt limits: the FC takes (0, 60] and keeps its previous value for
        // anything else, so clamp to what it will fly.
        let tiltBoost  = min(60, max(1, parseFloat(sPnTiltBoost, fallback: profile.pnTiltLimitBoostDeg)))
        let tiltCoast  = min(60, max(1, parseFloat(sPnTiltCoast, fallback: profile.pnTiltLimitCoastDeg)))
        updateProfile {
            $0.pnNavGain = navGain; $0.pnMaxAccel = maxAccel; $0.pnAccelToFin = accelToFin
            $0.pnMaxFinDeg = maxFin; $0.pnMinSpeed = minSpeed; $0.pnCoastDelayMs = coastDelay
            $0.pnTargetAltM = targetAlt
            $0.pnKpPos = kpPos; $0.pnKdVel = kdVel
            $0.pnTiltLimitBoostDeg = tiltBoost; $0.pnTiltLimitCoastDeg = tiltCoast
        }
        if device.isConnected {
            device.sendFlightStabilizationConfig(enabled: profile.flightStabilizationEnabled,
                                      navGain: navGain, maxAccel: maxAccel, accelToFin: accelToFin,
                                      maxFinDeg: maxFin, minSpeed: minSpeed, coastDelayMs: coastDelay,
                                      targetMode: profile.pnTargetMode,
                                      targetE: profile.pnTargetE, targetN: profile.pnTargetN,
                                      targetAlt: targetAlt,
                                      kpPos: kpPos, kdVel: kdVel,
                                      flightStabilizationLaw: profile.pnFlightStabilizationLaw,
                                      tiltLimitBoostDeg: tiltBoost, tiltLimitCoastDeg: tiltCoast)
        }
        showApplied($flightStabilizationApplied)
    }

    private func applyRollProfile() {
        let waypoints: [RollWaypoint] = rollWaypoints.map {
            RollWaypoint(timeSeconds: Float($0.time) ?? 0,
                         angleDeg: Float($0.angle) ?? 0)
        }.sorted { $0.timeSeconds < $1.timeSeconds }

        updateProfile { $0.rollWaypoints = waypoints }
        if device.isConnected {
            // mode byte is a legacy wire field (pre-v4); always send .angle
            device.sendRollProfile(waypoints: waypoints.map {
                (time: $0.timeSeconds, angle: $0.angleDeg, mode: RollSegmentMode.angle.rawValue)
            })
        }
        showApplied($rollControlApplied)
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
            ? "Each rocket (IDs 1\u{2013}3) gets its own time slot, so up to three share the channel without colliding. " + when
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

    private func showApplied(_ flag: Binding<Bool>) {
        guard device.isConnected else { return }
        flag.wrappedValue = true
        DispatchQueue.main.asyncAfter(deadline: .now() + 2.0) { flag.wrappedValue = false }
    }
}

// MARK: - Pyro live controls

/// #1629: what this flight computer holds for calibration, one row per sensor,
/// as the board said it (never the profile). Each row is also the link to the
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
            HStack {
                Label(label, systemImage: icon)
                Spacer()
                Text(text).foregroundColor(color(value))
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
        // flight computer itself, which only this screen writes -- it is in no
        // rocket profile and no connect-time sync.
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
            Label("Power on the rocket to run calibrations.", systemImage: "bolt.slash")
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
