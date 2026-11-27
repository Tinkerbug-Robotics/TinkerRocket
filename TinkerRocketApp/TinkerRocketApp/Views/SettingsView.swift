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
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .metric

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

    /// Guidance's Reverse Drift Cast sheet (docs/plans/rockets-and-devices.md).
    @State private var showReverseDriftCast = false

    // Roll waypoints edited as strings; committed to the profile on change.
    @State private var rollWaypoints: [(time: String, angle: String)] = []

    // Pyro trigger values edited as strings (seconds or meters by mode).
    @State private var sPyroValue: [String] = ["", "", "", ""]

    // Recovery descent profile edited as strings (#191).  App-only fields:
    // consumed by the live landing predictor and Drift Cast, never sent to
    // the flight computer.
    @State private var sDrogueRate = ""
    @State private var sMainRate = ""
    @State private var sMainDeployAlt = ""
    @State private var sDragK = ""
    @State private var sApogee = ""
    @State private var sDrogueDeploy = ""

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
    @State private var guidanceApplied = false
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
                                bootStepReported: device.telemetry.fc_boot_step != nil)
    }

    /// Calibrations run on the rocket, so they need it connected AND powered
    /// on (its sensors aren't running otherwise).  Other settings stay
    /// editable offline — only the cal rows are gated.
    private var canCalibrate: Bool {
        device.isConnected && !device.isBaseStation && device.telemetry.pwr_pin_on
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
        case drogueRate, mainRate, mainDeployAlt, dragK, apogee, drogueDeploy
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

    private enum EditGroup { case servo, pid, rollControl, guidance, rollWaypoints, pyro, recovery, antennaOffset }

    private func group(of field: EditField?) -> EditGroup? {
        switch field {
        case .bias1, .bias2, .bias3, .bias4, .servoHz, .servoMin, .servoMax, .finTravel: return .servo
        case .pidKp, .pidKi, .pidKd, .pidMin, .pidMax: return .pid
        case .rollDelay, .rollMinSpeed, .rateCap, .kpAngle, .integralSep: return .rollControl
        case .guidTargetAlt, .guidNavGain, .guidMaxAccel, .guidAccelToFin, .guidMaxFin, .guidMinSpeed,
             .guidKpPos, .guidKdVel, .guidTiltBoost, .guidTiltCoast: return .guidance
        case .wpTime, .wpAngle: return .rollWaypoints
        case .pyroValue: return .pyro
        case .drogueRate, .mainRate, .mainDeployAlt, .dragK, .apogee, .drogueDeploy: return .recovery
        case .antennaX, .antennaY, .antennaZ: return .antennaOffset
        case nil: return nil
        }
    }

    private func applyGroup(_ g: EditGroup) {
        switch g {
        case .servo: applyServoConfig()
        case .pid: applyPIDConfig()
        case .rollControl: applyRollControlConfig()
        case .guidance: applyGuidanceConfig()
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
                    if access == .rocketOff {
                        rocketOffSection
                    } else {
                        FlightComputerNotRunningSection(device: device)
                    }
                    // Nothing below goes through the flight computer: the out
                    // computer's own radio and network ID, the firmware update,
                    // and the descent profile, which never leaves the app.
                    radioSection
                    networkSection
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
                if let pwr = cfg.loraTxPower { txPowerDbm = Int(pwr) }
                // #150: skip lhd hydration inside the post-tap hold window
                // (see linkModeTouchedAt) so mid-drain readbacks can't flip
                // the picker against the user's tap.
                if let hd = cfg.loraHopDisabled,
                   linkModeTouchedAt.map({ Date().timeIntervalSince($0) > Self.linkModeHydrationHoldS }) ?? true {
                    linkModeHopping = !hd
                }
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
            Text("Settings are stored per rocket in the app. To change them, connect directly to the rocket computer over Bluetooth.")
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
                summaryRow("Sensor cal in profile", p.sensorCal == nil ? "Not saved" : "Saved")
            }
        }

        loRaSections
        networkSection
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
                Text("Device reports")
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
                Text(device.firmwareVersion.isEmpty ? "(pre-#8)" : device.firmwareVersion)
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
        // applies in one of them.
        if device.isBaseStation {
            Section(header: Text("Transmit Slots"), footer: Text(txSlotsFooter)) {
                Toggle("Transmit Slots", isOn: txSlotsBinding)
                    .disabled(!txSlotsSupported || !device.isConnected)
            }
        }

        Section(header: Text("LoRa Frequency"),
                footer: Text("Both devices meet on the factory channel at boot. Both should report the same frequency.")) {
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
            // #150: also locked while hopping — TX power rides cmd 10,
            // which the firmware refuses mid-hop (a change would silently
            // snap back).  Switch to Fixed first.
            .disabled(device.autoApplyRefusalReason() != nil || linkModeHopping)
            .onChange(of: txPowerDbm) { scheduleTxPowerSend($0) }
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
                Text("Changes are saved now and sent the next time it connects while it's in this rocket. Radio, network, firmware and calibration need the board connected.")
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

        switch shownTab {
        case .control:  controlSections
        case .camera:   cameraSections
        case .pyro:     pyroSections
        case .general:
            generalSections
            // #150: the network surface must exist on ROCKETS too — the
            // cmd-41 sync only reaches the device the app is connected
            // to, so a drifted rocket nid would otherwise be visible only
            // as the BS's rising drop counter, with no in-app fix.
            if !offline { networkSection }
        }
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
            if profile.guidanceEnabled {
                guidanceSection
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
                ? "The flight computer drives the fin servos. Everything below \u{2014} gains, servo calibration, control mode, fin layout \u{2014} applies."
                : "Off \u{2014} the fins never move: no roll control, no guidance, no bench jog. The settings below stay saved, and do nothing until this is on.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    private var pidGainsSection: some View {
        Section(header: configHeader("PID Gains", applied: pidApplied)) {
            stringRow("Kp", text: $sPidKp, field: .pidKp, decimal: true)
            stringRow("Ki", text: $sPidKi, field: .pidKi, decimal: true)
            stringRow("Kd", text: $sPidKd, field: .pidKd, decimal: true)
            Text("Roll-rate-null PID, in fin-degrees per deg/s of roll-rate error. Kp sets roll authority, Ki slowly cancels a steady fin-misalignment spin, Kd is normally 0.")
                .font(.caption).foregroundColor(.secondary)
            stringRow("Min Deflection", text: $sPidMinCmd, field: .pidMin, unit: "deg")
            stringRow("Max Deflection", text: $sPidMaxCmd, field: .pidMax, unit: "deg")
            Text("Hard clamp on commanded fin deflection (\u{00B1} max deflection). Stay inside the servo's mechanical fin-angle range set in the Servo section below.")
                .font(.caption).foregroundColor(.secondary)
            Toggle("Velocity Gain Scheduling", isOn: bind(\.gainScheduleEnabled) {
                device.sendGainScheduleConfig(enabled: $0)
            })
            Text("Scales the gains by (V_ref/V)\u{00B2} so fin authority stays roughly constant as speed changes. Disable for fixed gains at all speeds.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    private var servoSection: some View {
        Section(header: configHeader("Servo", applied: servoApplied)) {
            stringRow("Servo 1", text: $sBias1, field: .bias1)
            stringRow("Servo 2", text: $sBias2, field: .bias2)
            stringRow("Servo 3", text: $sBias3, field: .bias3)
            stringRow("Servo 4", text: $sBias4, field: .bias4)
            Text("Per-servo pulse offset (\u{00B5}s) to trim mechanical misalignment so a zero command holds the fin straight.")
                .font(.caption).foregroundColor(.secondary)
            stringRow("Frequency", text: $sServoHz, field: .servoHz, unit: "Hz")
            stringRow("Min Pulse", text: $sServoMinUs, field: .servoMin, unit: "\u{00B5}s")
            stringRow("Max Pulse", text: $sServoMaxUs, field: .servoMax, unit: "\u{00B5}s")
            stringRow("Fin Travel", text: $sFinTravelDeg, field: .finTravel, unit: "deg")
            finCalibrationReadout
            Text("Servo datasheet values: the pulse endpoints and the TOTAL fin deflection swept between them (servo travel \u{00D7} linkage ratio; 1:1 for a fin bolted straight to the arm). The controller maps a commanded fin angle onto the pulse that produces it, so these three numbers set the real authority \u{2014} narrowing the pulse range narrows the fins.")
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
        pyroChannelSection(1)
        pyroChannelSection(2)
        pyroChannelSection(3)
        pyroChannelSection(4)
        Section {
            Text("Single shared arm FET arms momentarily for each fire pulse. Test continuity and test-fire from the rocket dashboard before flight.")
                .font(.caption).foregroundColor(.secondary)
        }
        recoverySection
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
            if let r = rocket {
                Toggle("Drogue at Apogee", isOn: Binding(
                    get: { r.drogueDeployAltAglFt == nil },
                    set: { atApogee in
                        let start = RecoveryFields.lateDrogueStart(apogeeFt: r.apogeeAglFt)
                        store.updateRocket(r.id) { $0.drogueDeployAltAglFt = atApogee ? nil : start }
                        sDrogueDeploy = atApogee ? "" : formatInt(start)
                    }))
                if r.drogueDeployAltAglFt != nil {
                    stringRow("Drogue Deploy", text: $sDrogueDeploy, field: .drogueDeploy, unit: "ft", decimal: true)
                }
            }
            stringRow("Drogue Rate", text: $sDrogueRate, field: .drogueRate, unit: "fps", decimal: true)
            stringRow("Main Deploy", text: $sMainDeployAlt, field: .mainDeployAlt, unit: "ft", decimal: true)
            stringRow("Main Rate", text: $sMainRate, field: .mainRate, unit: "fps", decimal: true)
            stringRow("Drag k", text: $sDragK, field: .dragK, unit: "1/m", decimal: true)
        }
    }

    private func pyroChannelSection(_ ch: Int) -> some View {
        let enabled = pyroChannelEnabled(ch)
        let mode = Int(pyroChannelTriggerMode(ch))
        let idx = ch - 1
        return Section(header: configHeader("Pyro Channel \(ch)", applied: pyroApplied)) {
            Toggle("Enabled", isOn: pyroEnabledBinding(ch))
            if enabled {
                Picker("Trigger", selection: pyroModeBinding(ch)) {
                    Text("Time after apogee").tag(0)
                    Text("Altitude on descent").tag(1)
                }
                .pickerStyle(.segmented)
                HStack {
                    Text(mode == 0 ? "Delay" : "Altitude")
                    Spacer()
                    TextField(mode == 0 ? "0.0" : "0", text: $sPyroValue[idx])
                        .keyboardType(.decimalPad)
                        .multilineTextAlignment(.trailing)
                        .frame(width: 80)
                        .focused($focusedField, equals: .pyroValue(idx))
                    Text(mode == 0 ? "s after apogee" : "\(UnitFormatter.altitudeUnit(unitSystem)) on descent")
                        .foregroundColor(.secondary)
                }
                Text(mode == 0
                    ? "Fires this many seconds after apogee is detected."
                    : "Fires when the rocket descends through this altitude (AGL).")
                    .font(.caption).foregroundColor(.secondary)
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

        // Calibration acts on the connected board itself: not offline.
        if !offline {
            Section("Calibration") {
                // #1629: what THIS flight computer holds, read from the board
                // (never the profile).
                BoardCalibrationRows(device: device)

                // Magnetometer: navigates to MagCalView for the full tumble flow.
                // Each calibration screen reads the board again on the way out,
                // so the rows above say what was just stored.
                NavigationLink {
                    MagCalView(device: device)
                        .onDisappear { device.requestCalibrationStatus() }
                } label: {
                    Label("Magnetometer Calibration", systemImage: "location.north.line")
                }
                .disabled(!canCalibrate)
                Text("Solves for the rocket's static magnetic offset by tumbling. Saved to the active profile and re-applied on connect.")
                    .font(.caption).foregroundColor(.secondary)

                // Pad calibration (#1600 phase 5): the gyro/accel window plus the
                // GNSS pad survey and the broadcast ionosphere. A screen of its
                // own because the rocket reports progress once a second; it opens
                // without a rocket too, to show the ionosphere the phone holds.
                NavigationLink {
                    PadCalibrationView(device: device)
                        .onDisappear { device.requestCalibrationStatus() }
                } label: {
                    HStack {
                        Label("Pad Calibration", systemImage: "gyroscope")
                        Spacer()
                        if let s = device.padCalStatus, s.state == .running {
                            Text("\(s.calProgress)%").foregroundColor(.secondary)
                        }
                    }
                }
                Text("Place the rocket on its pad and keep it still. The gyro & accel calibration takes about 10 s; the GNSS survey keeps going until launch.")
                    .font(.caption).foregroundColor(.secondary)

                // Six-face accelerometer calibration (#1629): an offset stored on
                // the flight computer itself, which only this screen writes -- it
                // is in no rocket profile and no connect-time sync. Gated like
                // the magnetometer's: it needs the rocket connected and powered.
                NavigationLink {
                    AccelCalibrationView(device: device)
                        .onDisappear { device.requestCalibrationStatus() }
                } label: {
                    Label("Accelerometer Calibration (Six Faces)", systemImage: "cube")
                }
                .disabled(!canCalibrate)
                Text("Measures the accelerometer's offset with the board on each of its six faces. Once per flight computer; stored on the board.")
                    .font(.caption).foregroundColor(.secondary)

                if !canCalibrate {
                    Label("Power on the rocket to run calibrations.", systemImage: "bolt.slash")
                        .font(.caption).foregroundColor(.orange)
                }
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
                Picker("Fin clocking", selection: clockingBinding) {
                    ForEach(0..<4, id: \.self) { i in
                        Text(["0\u{00B0}", "90\u{00B0}", "180\u{00B0}", "270\u{00B0}"][i]).tag(i)
                    }
                }
                Text("Which board axis points at the nose (up on the pad). Manual also fixes the fin clocking (quarter-turns about the nose) \u{2014} required for roll-controlled or guided flight.")
                    .font(.caption).foregroundColor(.secondary)
            } else {
                Text("Detects the nose axis from gravity on the pad. It can\u{2019}t observe fin clocking, so this is fine only for non-controlled flights \u{2014} not roll or guidance.")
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

        gnssLogSection

        antennaOffsetSection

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
            return "Locked while the rocket is flying \u{2014} muting it now would drop the only link telling you where it is."
        }
        if device.isConnected, device.rocketConfig != nil, !radioSettingSupported {
            return "This rocket\u{2019}s firmware doesn\u{2019}t support turning the radio off. Update it to use this."
        }
        return loraTxOff
            ? "OFF \u{2014} the rocket transmits nothing: no telemetry, no beacon. It still listens, so the base station can turn it back on. You will have no tracking during flight."
            : "ON \u{2014} the rocket downlinks telemetry to the base station at 2 Hz. Turn it off to fly silent (bench work, a busy band, or a site where you would rather not transmit)."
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
        // The mosaic-G5's detailed GNSS log is what holds this rocket at 4k.
        let gnssHint = gnssLogHoldsImuAt4k
            ? " The 8k rates need GNSS Logging set to Reduced (below)." : ""
        if let maxHz = imuRateMaxHz, peak > maxHz {
            return "This rocket logs at up to \(maxHz) Hz. It keeps its current rate until you pick one it can fly." + gnssHint
        }
        if !gnssHint.isEmpty {
            return "With the mosaic-G5 logging its detailed GNSS data, this rocket logs at up to 4k." + gnssHint
        }
        switch rate {
        case RocketProfile.imuRateDynamic:
            return "Logs at 4k (3840 Hz) from the pad through boost and coast, then drops to 1k (960 Hz) once the rocket detects its recovery deployment \u{2014} full shock and vibration detail where it matters, without filling the log under canopy."
        case RocketProfile.imuRateDynamic8k:
            return "Logs at 8k (7680 Hz) from the pad through boost and coast, then drops to 1k (960 Hz) once the rocket detects its recovery deployment. Twice the detail of 4k Dynamic through boost, and twice the log it fills until deployment."
        default:
            return "Samples logged per second from the IMU (actual: 960 / 1920 / 3840 / 7680 Hz). Higher rates capture faster shock and vibration detail; the control loop is unaffected. 8k fills the log twice as fast as 4k. Applies on the pad \u{2014} never mid-flight."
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

    /// The connected rocket's mosaic-G5 is logging its detailed data, and
    /// that is what holds the IMU at 4k.
    private var gnssLogHoldsImuAt4k: Bool {
        guard device.isConnected, device.fcGnss == "mosaic-G5",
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
                return "This rocket\u{2019}s firmware doesn\u{2019}t have this setting. Update it to use this."
            }
        }
        var text = profile.gnssLogSetting == RocketProfile.gnssLogReduced
            ? "Reduced: logs the mosaic-G5\u{2019}s position 20 times a second and its raw measurements once a second, which leaves room for the 8k IMU rates."
            : "Detailed: logs all of the mosaic-G5\u{2019}s data, raw measurements included, 20 times a second. That fills the log about as fast as the IMU at 4k, so the IMU logs at up to 4k."
        text += " The receiver\u{2019}s own microSD card keeps all of its data either way."
        if device.isConnected, let receiver = device.fcGnss, receiver != "mosaic-G5" {
            text = "This rocket\u{2019}s receiver is the \(receiver), not a Septentrio mosaic-G5, so this changes nothing on it. " + text
        }
        return text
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
    /// the board's own axes, for the mosaic-G5's navigation filter. Unknown
    /// (the default) lets the filter allow for an antenna up to 30 cm away.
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
            ? "From the flight computer\u{2019}s IMU chip to the center of the GNSS antenna, along the board\u{2019}s own X, Y and Z axes (Z out of the component side), in millimeters. Within 2 to 3 cm is enough. Board axes: +X points forward (to the nose when the board is mounted nose-forward), +Y to the left, +Z up out of the component side."
            : "Unknown (the default): the flight computer allows for a GNSS antenna up to 30 cm from its IMU. If you have measured where the antenna sits, choose Measured: the navigation filter then models it, which sharpens the attitude while the rocket turns fast, as when the drogue opens."
        guard device.isConnected else { return text }
        if device.telemetry.state == "INFLIGHT" {
            return text + " Locked while the rocket is flying."
        }
        guard let cfg = device.rocketConfig else { return text }
        guard let reported = cfg.antennaOffset else {
            return text + " This rocket\u{2019}s firmware has no antenna offset setting."
        }
        // "antsrc": the flight computer's own report, or the out computer's
        // copy of what it last relayed (and the app's mirror of a send).
        let fromFc = cfg.antennaOffsetFromFlightComputer
        if antennaDraft && !profile.antennaOffsetKnown {
            text += " Not sent yet: enter all three, then tap Done."
        } else if reported == profile.antennaOffset && fromFc {
            text += " In use by the flight computer."
        } else if reported == profile.antennaOffset {
            text += " Sent to the rocket; the flight computer has not reported it yet."
        } else if fromFc {
            text += " The flight computer reports \(reported.label)."
        } else {
            text += " The out computer holds \(reported.label); the flight computer has not reported it yet."
        }
        if let receiver = device.fcGnss, receiver != "mosaic-G5" {
            text += " Only the mosaic-G5\u{2019}s navigation filter uses it; the rocket keeps it for when one does."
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
                Text("Guidance").tag(1)
            }
            .pickerStyle(.segmented)
            Text(profile.guidanceEnabled
                ? "PN guidance steers pitch/yaw toward the target. Roll is rate-nulled \u{2014} the profile is ignored."
                : "The roll controller holds the airframe (null roll, or track a roll-angle profile). No guidance.")
                .font(.caption).foregroundColor(.secondary)
            // The picker is the profile; this is what the flight computer holds.
            GuidanceStateLine(check: GuidanceStateCheck.evaluate(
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
                ? "Cascaded angle control \u{2014} fins track the roll profile waypoints below."
                : "Rate-only control \u{2014} fins hold zero roll rate. No profile followed.")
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
            Text("Milliseconds after launch before control activates \u{2014} roll-rate-null and PN guidance both engage at this delay, keeping fins neutral through initial boost.")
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
            Text("Airspeed the rocket must reach before control activates \u{2014} fin authority scales with speed squared, so a loop that starts on the rail commands full deflection the fins cannot deliver and departs when authority arrives. Applied on top of the Activation Delay: both must be satisfied. 0 disables the speed gate.")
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
            Text("Max roll rate the angle controller commands while slewing toward a profile angle (Track Profile mode). Higher = faster turns.")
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
            Text("Outer angle-loop proportional gain (Track Profile mode). Lower = gentler, better-damped return to target; higher returns faster but rings.")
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
            Text("Integral-separation threshold: the roll-rate PID integrator freezes while the rate error exceeds this, preventing windup during the launch transient. 0 disables.")
                .font(.caption).foregroundColor(.secondary)

            if profile.useAngleControl {
                rollWaypointEditor
            }

            Text("Stored in the rocket profile. Persists across reboots.")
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
            Text("Map each servo to its fin and set the ring orientation (+ on axes or \u{00D7} at 45\u{00B0}). If the rocket rolls the wrong way in ground test, flip Reverse roll direction \u{2014} that is the whole-airframe control. The per-fin toggles are for one wrong fin: Reverse pitch/yaw for backwards tilt, Reverse roll (this fin only) for a mis-linked servo. Jog each servo on the bench to confirm direction.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    // The section body is split into three @ViewBuilder pieces purely to stay
    // under SwiftUI's 10-subview ViewBuilder limit now that the law picker and
    // the per-law field set live here.
    private var guidanceSection: some View {
        // Activation Delay and Activation Speed below are Roll Control
        // settings (they go out with the roll config), so either apply marks
        // this header — Roll Control's own header is hidden in this mode.
        Section(header: configHeader("Guidance", applied: guidanceApplied || rollControlApplied)) {
            guidanceIntroCopy
            guidanceLawFields
            guidanceSharedFields
            guidanceTiltFields
        }
    }

    @ViewBuilder private var guidanceIntroCopy: some View {
        Group {
            Text("Roll axis is rate-nulled (held at zero spin) \u{2014} the roll profile is not followed in Guidance mode.")
                .font(.caption).foregroundColor(.secondary)
            Text("Engages once the Activation Delay and Activation Speed are both met (shared with roll control), not after burnout.")
                .font(.caption).foregroundColor(.secondary)

            Picker("Guidance Law", selection: guidanceLawBinding) {
                Text("Proportional Nav").tag(UInt8(0))
                Text("Station-Keep").tag(UInt8(1))
            }
            .pickerStyle(.segmented)
            Text("Station-keep is a PD regulator that flies straight up over the aim point \u{2014} no closest-approach singularity. PN steers toward a target altitude and is the legacy law.")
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
    @ViewBuilder private var guidanceLawFields: some View {
        if profile.pnGuidanceLaw == 0 {
            HStack {
                Text("Target Altitude")
                Spacer()
                TextField("600", text: $sPnTargetAlt)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .guidTargetAlt)
                Text("m").foregroundColor(.secondary)
            }
            Text("Aim-point altitude above the pad. Set near (or modestly above) expected apogee \u{2014} aiming far above weakens guidance (it reaches closest-approach early).")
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
            Text("Lateral accel = \u{2212}kp\u{00D7}offset \u{2212} kd\u{00D7}velocity. Both must be in (0, 10]; the rocket rejects anything outside and keeps its previous tune.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    /// Shared by both laws.
    @ViewBuilder private var guidanceSharedFields: some View {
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
            Text("Milliseconds after launch before control activates \u{2014} roll-rate-null and guidance both engage at this delay, keeping fins neutral through initial boost.")
                .font(.caption).foregroundColor(.secondary)
            // The same control-authority gate as Roll Control's field (one
            // setting, sent with the roll config): until the EKF speed first
            // reaches it every fin stays neutral, guidance included.
            HStack {
                Text("Activation Speed")
                Spacer()
                TextField("0", text: $sRollMinSpeed)
                    .keyboardType(.decimalPad).multilineTextAlignment(.trailing).frame(width: 80)
                    .focused($focusedField, equals: .rollMinSpeed)
                Text("m/s").foregroundColor(.secondary)
            }
            Text("Airspeed the rocket must reach before any fin moves \u{2014} the same gate as Roll Control, applied on top of the Activation Delay. Once reached it stays open for the flight. 0 disables the speed gate.")
                .font(.caption).foregroundColor(.secondary)
            Text(profile.pnGuidanceLaw == 0
                 ? "Nav gain = PN aggressiveness (3\u{2013}5). Min speed turns steering off below useful fin authority, checked all flight; roll is still rate-nulled below it. Stored in the rocket profile."
                 : "Min speed turns steering off below useful fin authority, checked all flight; roll is still rate-nulled below it. Stored in the rocket profile.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    /// The tilt-limit safety latch, shared by both laws.
    @ViewBuilder private var guidanceTiltFields: some View {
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
            Text("Guidance switches off for the rest of the flight if the rocket tilts more than this from vertical. Boost is before burnout, coast after. 1\u{2013}60\u{00B0}.")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    @ViewBuilder
    private var rollWaypointEditor: some View {
        Text("The target roll angle ramps linearly between waypoints. Before the first waypoint the controller nulls roll rate (fins keep zero roll through boost); after the last waypoint the final angle is held. To hold an angle, give two consecutive waypoints the same angle.")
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
                Text("Most settings live on the flight computer, which isn't powered. Power on the rocket to change them. The radio, network ID and firmware below are on the out computer and work now.")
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

    /// Top-level control mode: 0 = Roll Control, 1 = Guidance.  Derived from
    /// guidanceEnabled.  Guidance forces useAngleControl=false so roll is rate-nulled
    /// in every phase (the profile is never followed); switching back to Roll Control
    /// restores the prior roll sub-mode (Null Roll / Track Profile).
    private var controlModeBinding: Binding<Int> {
        Binding(
            get: { profile.guidanceEnabled ? 1 : 0 },
            set: { newValue in
                if newValue == 1 {
                    savedRollUsesAngle = profile.useAngleControl
                    updateProfile { $0.guidanceEnabled = true; $0.useAngleControl = false }
                } else {
                    updateProfile {
                        $0.guidanceEnabled = false
                        if let prev = savedRollUsesAngle { $0.useAngleControl = prev }
                    }
                }
                applyGuidanceConfig()
                applyRollControlConfig()
            })
    }

    /// Guidance law: 0 = proportional navigation, 1 = station-keep.  Applies on
    /// change (#144) — no Apply button.  Both laws' parameters ride in every
    /// frame, so flipping the picker never drops the other law's tune.
    private var guidanceLawBinding: Binding<UInt8> {
        Binding(
            get: { profile.pnGuidanceLaw },
            set: { newValue in
                updateProfile { $0.pnGuidanceLaw = newValue }
                applyGuidanceConfig()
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
                reloadPyroValueStrings()   // reformat for the new unit (s vs m)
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
        sDragK = formatDecimal(r?.ballisticDragK ?? p.ballisticDragK)
        sApogee = formatInt(r?.apogeeAglFt ?? Rocket(name: "").apogeeAglFt)
        sDrogueDeploy = r?.drogueDeployAltAglFt.map { formatInt($0) } ?? ""
        loadAntennaFields(p.antennaOffset)
        antennaDraft = false
        reloadPyroValueStrings()
    }

    private func reloadPyroValueStrings() {
        for ch in 1...4 {
            sPyroValue[ch - 1] = formatPyro(pyroChannelTriggerValue(ch),
                                             mode: pyroChannelTriggerMode(ch))
        }
    }

    /// Time-after-apogee shows one decimal (seconds); altitude is stored in
    /// metres but shown in the display unit, whole numbers (#160).
    private func formatPyro(_ v: Float, mode: UInt8) -> String {
        if mode == 0 { return String(format: "%.1f", v) }
        return String(format: "%.0f", UnitFormatter.metersToDisplay(Double(v), system: unitSystem))
    }

    /// Inverse of `formatPyro`: parse an entered value back to canonical units
    /// — seconds for time mode, metres for altitude mode (entered in the
    /// display unit).
    private func parsePyroValue(_ s: String, mode: UInt8, fallback: Float) -> Float {
        guard let entered = Float(s) else { return fallback }
        if mode == 0 { return entered }
        return Float(UnitFormatter.displayToMeters(Double(entered), system: unitSystem))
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
        case 1: return "GoPro: controlled via GPIO pulse on shutter pin."
        case 2: return "RunCam: controlled via UART serial command."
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
        for ch in 1...4 {
            parsed[ch - 1] = parsePyroValue(
                sPyroValue[ch - 1],
                mode: pyroChannelTriggerMode(ch),
                fallback: pyroChannelTriggerValue(ch))
        }
        updateProfile {
            for ch in 1...4 { setPyroValue(ch, in: &$0, parsed[ch - 1]) }
        }
        let p = profile
        if device.isConnected {
            device.sendPyroConfig(channels: [
                (p.pyro1Enabled, p.pyro1TriggerMode, p.pyro1TriggerValue),
                (p.pyro2Enabled, p.pyro2TriggerMode, p.pyro2TriggerValue),
                (p.pyro3Enabled, p.pyro3TriggerMode, p.pyro3TriggerValue),
                (p.pyro4Enabled, p.pyro4TriggerMode, p.pyro4TriggerValue),
            ])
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
    // Drag k legitimately accepts 0 (= gravity-only ballistic).
    private func applyRecoveryConfig() {
        // The rocket's: one descent profile for the airframe, whichever board
        // is flying in it (docs/plans/rockets-and-devices.md).
        guard let r = rocket else { return }
        let dr = parseDouble(sDrogueRate, fallback: r.drogueRateFps)
        let mr = parseDouble(sMainRate, fallback: r.mainRateFps)
        let md = parseDouble(sMainDeployAlt, fallback: r.mainDeployAltAglFt)
        let k = parseDouble(sDragK, fallback: r.ballisticDragK)
        let apo = parseDouble(sApogee, fallback: r.apogeeAglFt)
        let dd = r.drogueDeployAltAglFt.map { parseDouble(sDrogueDeploy, fallback: $0) }
        store.updateRocket(r.id) {
            if apo > 0 { $0.apogeeAglFt = apo }
            if let dd, dd >= 0, $0.drogueDeployAltAglFt != nil { $0.drogueDeployAltAglFt = dd }
            if dr > 0 { $0.drogueRateFps = dr }
            if mr > 0 { $0.mainRateFps = mr }
            if md > 0 { $0.mainDeployAltAglFt = md }
            if k >= 0 { $0.ballisticDragK = k }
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

    private func applyGuidanceConfig() {
        let navGain    = max(0, parseFloat(sPnNavGain,    fallback: profile.pnNavGain))
        let maxAccel   = max(0, parseFloat(sPnMaxAccel,   fallback: profile.pnMaxAccel))
        let accelToFin = max(0, parseFloat(sPnAccelToFin, fallback: profile.pnAccelToFin))
        let maxFin     = max(0, parseFloat(sPnMaxFin,     fallback: profile.pnMaxFinDeg))
        let minSpeed   = max(0, parseFloat(sPnMinSpeed,   fallback: profile.pnMinSpeed))
        let coastDelay = profile.pnCoastDelayMs  // inert in FW; guidance activation = rollDelayMs (Activation Delay)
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
            device.sendGuidanceConfig(enabled: profile.guidanceEnabled,
                                      navGain: navGain, maxAccel: maxAccel, accelToFin: accelToFin,
                                      maxFinDeg: maxFin, minSpeed: minSpeed, coastDelayMs: coastDelay,
                                      targetMode: profile.pnTargetMode,
                                      targetE: profile.pnTargetE, targetN: profile.pnTargetN,
                                      targetAlt: targetAlt,
                                      kpPos: kpPos, kdVel: kdVel,
                                      guidanceLaw: profile.pnGuidanceLaw,
                                      tiltLimitBoostDeg: tiltBoost, tiltLimitCoastDeg: tiltCoast)
        }
        showApplied($guidanceApplied)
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
        if deviceNidMismatch {
            return NetworkCopy.deviceMismatchWarning
                + " Tap to sync it (a rising NetID Drops count on the dashboard is the same problem seen from the other side)."
        }
        return NetworkCopy.sameNetworkExplainer
            + " Set during onboarding; pushed to each device when provisioned."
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
            return "Frequency hopping isn't available at the current radio settings — a packet wouldn't fit the FCC dwell window."
        }
        return linkModeHopping
            ? "FCC-compliant hopping across the channel set. The rocket follows automatically; switching modes takes a few seconds."
            : "Single fixed channel — the default."
    }

    /// The base station reported "lts", so its firmware takes the command.
    /// Older firmware never gets it sent.
    private var txSlotsSupported: Bool { device.rocketConfig?.loraTxSlots != nil }

    private var txSlotsFooter: String {
        if device.isConnected, device.rocketConfig != nil, !txSlotsSupported {
            return "This base station\u{2019}s firmware doesn\u{2019}t support transmit slots. Update it to use this."
        }
        let when = "Slots only apply in fixed-frequency mode at SF8."
        if txSlotsOn && linkModeHopping {
            return "On, but not in effect while hopping. " + when
        }
        if txSlotsOn, let sf = device.rocketConfig?.loraSF, sf != 8 {
            return "On, but not in effect at SF\(sf). " + when
        }
        return txSlotsOn
            ? "ON \u{2014} the base station gives each rocket its own third of the 500 ms period (by rocket ID, IDs 1, 2 and 3 one each), so up to three rockets share the channel without colliding. " + when
            : "OFF \u{2014} every rocket transmits on its own timing. Fine for one rocket; with several, packets collide. " + when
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
            let current = device.rocketConfig?.loraTxPower.map(Int.init) ?? Int.min
            if newValue != current { device.autoApplyTxPower(Int8(newValue)) }
        }
        txPowerSendWork = work
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.5, execute: work)
    }

    @ViewBuilder
    private var txPowerFooter: some View {
        if let refusal = device.autoApplyRefusalReason() {
            Text(refusal.rawValue).foregroundColor(.orange)
        } else if linkModeHopping {
            Text("TX power changes are locked while hopping — switch Link Mode to Fixed Channel first.")
                .foregroundColor(.orange)
        } else {
            Text("Sets transmit power on both the base station and the rocket. The base station relays the change over LoRa, verifies the rocket joined the new setting, and rolls both sides back if it can't be reached.")
        }
    }

    private func showApplied(_ flag: Binding<Bool>) {
        guard device.isConnected else { return }
        flag.wrappedValue = true
        DispatchQueue.main.asyncAfter(deadline: .now() + 2.0) { flag.wrappedValue = false }
    }
}

// MARK: - Pyro live controls

/// #1629: what this flight computer holds for calibration, one row per sensor,
/// as the board said it (never the profile). A child view, like
/// PyroChannelTestControls below, so live device changes stay out of
/// SettingsView's own sections. Android twin: SettingsScreen's
/// BoardCalibrationRows.
private struct BoardCalibrationRows: View {
    @ObservedObject var device: BLEDevice

    private func color(_ value: Bool?) -> Color {
        switch value {
        case true?:  return .green
        case false?: return .orange
        case nil:    return .secondary
        }
    }

    private func row(_ label: String, _ value: Bool?, _ text: String) -> some View {
        HStack {
            Text(label)
            Spacer()
            Text(text).foregroundColor(color(value))
        }
    }

    var body: some View {
        let cal = device.calibration
        row("Magnetometer", cal.mag, BoardCalibration.rowText(cal.mag))
        row("Accelerometer (six faces)", cal.accel, BoardCalibration.rowText(cal.accel))
        row("Gyro (pad calibration)", cal.gyro, BoardCalibration.rowText(cal.gyro))
        // A refinement, not a need: never orange.
        row("High-g alignment", cal.highGAligned == true ? true : nil,
            BoardCalibration.highGRowText(cal.highGAligned))
        Text("Read from this flight computer. Each board keeps its own calibration; a rocket profile does not carry it to another board.")
            .font(.caption).foregroundColor(.secondary)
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
                Button("Test Continuity") {
                    device.sendPyroContTest(channel: UInt8(channel))
                    contTestActive = true
                    // Auto-hide the readout after 5s, matching the dashboard.
                    DispatchQueue.main.asyncAfter(deadline: .now() + 5) {
                        contTestActive = false
                    }
                }
                .disabled(!railOn)
                Button("Test Pyro Channel") { onTestFire(channel) }
                    .foregroundColor(railOn ? .orange : .secondary)
                    .disabled(!railOn)
                if !railOn {
                    Label("Power on the rocket to test.", systemImage: "bolt.slash")
                        .font(.caption).foregroundColor(.orange)
                }
            }
        }
    }
}

// MARK: - Flight computer not running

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
            return "The flight computer hasn't reported in yet. Its settings unlock once it is running. The radio, network ID and firmware below are on the out computer and work now."
        }
        if boot.isNoFlightLoop {
            return "It finished starting, but its flight loop did not start: this firmware image leaves it too little memory. It sends no data and answers no settings, a power cycle boots the same way, and a flight computer update from the app can't reach it. Flash a different image to the flight computer over USB. The radio and network ID below are on the out computer and work now."
        }
        if boot.isRescue {
            return "Its last boots did not finish, so it started only what a firmware update needs. Update the flight computer from Firmware below, or power-cycle the rocket to try a normal boot. Its settings come back once it boots normally."
        }
        return "The settings stored on the flight computer unlock once it finishes starting. The radio, network ID and firmware below are on the out computer and work now. If it is stuck, you can still try a flight computer update: the update tells you whether the flight computer answered."
    }
}
