//
//  DashboardView.swift
//  TinkerRocketApp
//
//  Main telemetry dashboard
//

import SwiftUI
import Combine
import CoreBluetooth
import CoreLocation

struct IdentifiableInt: Identifiable {
    let value: Int
    var id: Int { value }
}

/// Which modal sheet is currently presented from the dashboard.
/// #390: sheets carry their target device — with one section per rocket
/// on screen, "the active device" no longer identifies which unit a
/// sheet should talk to.
enum DashboardSheet: Identifiable {
    case simulator(BLEDevice)
    case settings(BLEDevice)
    /// A base station's logs, from its line: the bar's Files are the rocket's.
    case files(BLEDevice)
    case servoTest(BLEDevice)
    /// Drift Prediction. `rocket` is the one it opens on: nil from the front
    /// page (the rocket last used there), and from a connected page the
    /// rocket that page is about (`BLEFleet.driftPredictionRocket`).
    case driftCast(rocket: UUID?)
    case frequencyScan(BLEDevice)   // #150: restored (removed in #136)
    case preflight(ChecklistID)     // a board's pre-flight checklist in its rocket

    var id: String {
        switch self {
        case .simulator(let d):     return "simulator-\(d.peripheralID?.uuidString ?? "")"
        case .settings(let d):      return "settings-\(d.peripheralID?.uuidString ?? "")"
        case .files(let d):         return "files-\(d.peripheralID?.uuidString ?? "")"
        case .servoTest(let d):     return "servoTest-\(d.peripheralID?.uuidString ?? "")"
        case .driftCast:            return "driftCast"
        case .frequencyScan(let d): return "frequencyScan-\(d.peripheralID?.uuidString ?? "")"
        case .preflight(let list):  return "preflight-\(list.rocketId.uuidString)-\(list.unitID ?? "")"
        }
    }

    static func page(_ page: BoardPage, of device: BLEDevice) -> DashboardSheet {
        page == .files ? .files(device) : .settings(device)
    }

    /// The link it works on, nil with none: its device's, or for a checklist
    /// the one that speaks for its board now.
    func link(in fleet: BLEFleet, store: RocketProfileStore) -> UUID? {
        switch self {
        case .simulator(let d), .settings(let d), .files(let d), .servoTest(let d), .frequencyScan(let d):
            return d.peripheralID
        case .preflight(let list):
            return fleet.link(to: list, in: store)?.device.peripheralID
        case .driftCast:
            return nil
        }
    }

    /// The same sheet, on the instance the fleet holds NOW for its device.
    ///
    /// A case keeps the BLEDevice the sheet was opened with, and BLEFleet
    /// replaces that object on every disconnect/reconnect. Read straight off
    /// the case, an open sheet went dead after any reconnect: after an
    /// out-computer flash (the OC reboots) Settings showed the old firmware
    /// version with "Update firmware…" disabled, and everything gated on
    /// `isConnected` — config pushes, Launch Simulation, Apply frequency —
    /// stayed off until the sheet was closed and opened again. Worse, Servo
    /// Test's stop on dismiss went to the dead copy, which dropped it, leaving
    /// the flight computer in servo test mode. The dashboard resolves the case
    /// on every render, so each sheet follows its link through the swap; `id`
    /// keys on the peripheral, so the swap leaves the same sheet up.
    func live(in fleet: BLEFleet) -> DashboardSheet {
        switch self {
        case .simulator(let d):     return .simulator(fleet.liveDevice(for: d))
        case .settings(let d):      return .settings(fleet.liveDevice(for: d))
        case .files(let d):         return .files(fleet.liveDevice(for: d))
        case .servoTest(let d):     return .servoTest(fleet.liveDevice(for: d))
        case .driftCast:            return self      // a rocket, not a link
        case .frequencyScan(let d): return .frequencyScan(fleet.liveDevice(for: d))
        case .preflight:            return self      // a rocket, not a link
        }
    }
}

extension BLEFleet {
    /// The rocket Drift Prediction opens on from a connected page (user,
    /// 2026-12-27, "the rocket that is active"): the one whose cards are on
    /// screen (`shownRocket`), else the one the board on the map's link
    /// flies in (`RocketProfileStore.rocketNamed`). Where the app cannot name that
    /// rocket (the board is in none, or a base station hears a board My
    /// Devices does not have), the active rocket. nil with neither: the
    /// screen then picks as it does from the front page.
    func driftPredictionRocket(in store: RocketProfileStore) -> UUID? {
        (shownRocket?.direct ?? mapDevice).flatMap { store.rocketNamed(by: BoardLink($0), in: self)?.rocketId }
            ?? store.activeRocket?.id
    }
}

/// What a dashboard row is allowed to draw for a given telemetry `DataStatus`.
///
/// SYNCING carries TWO different meanings on the wire, and that is the whole
/// reason this policy exists as one named place rather than an inline `!=`:
///
///  * base-station path (#95) — "no rocket caught yet".  The telemetry struct
///    is zero-initialised, so every VALUE is a lie: 0 m altitude, 0 continuity,
///    a fabricated state.  Those must be hidden.
///  * direct path (#831) — "connected to the FC, but it has not sent its first
///    NonSensorData frame yet", i.e. it is still inside setup_fc().  Here the
///    state and the boot-progress line are the ONLY real information we have,
///    and they are exactly what the operator is waiting on.
///
/// One gate for both meanings hid the state banner for the whole ~25 s FC boot.
enum DashboardVisibility {

    /// Altitude, GNSS, continuity, sensor health — anything whose number would
    /// be fabricated when the stream has not synced.  Hidden while syncing.
    static func showValueViews(_ status: TelemetryData.DataStatus) -> Bool {
        status != .syncing
    }

    /// The state banner and its FC boot-progress line.
    ///
    /// Shown whenever the state is REPORTED rather than fabricated, which is
    /// what separates the two meanings of SYNCING:
    ///
    ///  * direct — always show.  SYNCING means the FC has not spoken yet, and
    ///    the banner plus its boot line is the only news there is.  This is the
    ///    case that regressed: the entire ~25 s FC boot rendered nothing.
    ///  * base station, syncing — hide.  No rocket has ever been caught, so the
    ///    BS pushes a zero-init LoRaDataSI whose state field is 0, and 0 is
    ///    INITIALIZATION (RocketComputerTypes.h).  Rendering that would invent
    ///    a rocket sitting on the pad, which is the exact thing #95 and the
    ///    firmware's own comment (base_station/main/main.cpp) set out to avoid.
    ///
    /// Android twin: `showStateBanner` in core/protocol/DashboardVisibility.kt.
    /// It had drawn RocketStateBanner unconditionally, so it never hid the boot
    /// — but for the same reason it DID render the phantom pad rocket; both
    /// sides now share this rule.
    static func showStateBanner(_ status: TelemetryData.DataStatus,
                                isBaseStation: Bool) -> Bool {
        !(isBaseStation && status == .syncing)
    }
}

/// Where the connected page scrolls to by itself.
enum DashboardAnchor: Hashable { case top }

/// Scrolls a page to its top when `value` changes.
private struct ScrollToTopOnChange<Value: Equatable>: ViewModifier {
    let value: Value

    func body(content: Content) -> some View {
        ScrollViewReader { page in
            content.onChange(of: value) { _ in page.scrollTo(DashboardAnchor.top, anchor: .top) }
        }
    }
}

struct DashboardView: View {
    @StateObject private var fleet: BLEFleet
    @StateObject private var flightAnnouncer = FlightAnnouncer()
    @StateObject private var locationManager = LocationManager()
    @EnvironmentObject private var profileStore: RocketProfileStore
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    @State private var activeSheet: DashboardSheet?
    /// For how much of the page the pinned rows may take. Zero until measured.
    @State private var pageHeight: CGFloat = 0
    @State private var askingToDisconnect = false

    /// `fleet` is a seam for tests, which connect boards that are not there and
    /// must not write the real registry. The app's own is made here, once for
    /// as long as the view is on screen.
    init(fleet: @autoclosure @escaping () -> BLEFleet = BLEFleet()) {
        _fleet = StateObject(wrappedValue: fleet())
    }

    var body: some View {
        NavigationView {
            ScrollView {
                VStack(spacing: fleet.showsDashboard ? 12 : 20) {
                    if fleet.showsDashboard {
                        ConnectedFleetView(
                            fleet: fleet,
                            locationManager: locationManager,
                            activeSheet: $activeSheet
                        )
                        // The phone's LoRa region (cmd 86) to every board.
                        .phoneRegionReportAll(fleet, locationManager)
                    } else {
                        // --- Not connected ---
                        LeftRocketLines(devices: fleet.knownDevices)

                        // Rockets: every rocket and its settings, editable
                        // with nothing connected
                        // (docs/plans/rockets-and-devices.md).
                        NavigationLink(destination: RocketProfileView(device: nil)) {
                            HStack {
                                Image("RocketIcon")
                                    .resizable().renderingMode(.template)
                                    .aspectRatio(contentMode: .fit)
                                    .frame(width: 20, height: 20)
                                Text("Rockets")
                            }
                            .frame(maxWidth: .infinity)
                            .padding()
                            .background(.orange)
                            .foregroundColor(.white)
                            .cornerRadius(TRShape.radiusButton)
                        }

                        // The boards that have been set up — rocket and base
                        // station hardware — to rename and manage network IDs,
                        // including while they're offline (edits queue and
                        // apply on the next connect).
                        NavigationLink(destination: DeviceManagerView(fleet: fleet)) {
                            HStack {
                                Image(systemName: "list.bullet.rectangle")
                                Text("My Devices")
                            }
                            .frame(maxWidth: .infinity)
                            .padding()
                            .background(.indigo)
                            .foregroundColor(.white)
                            .cornerRadius(TRShape.radiusButton)
                        }

                        NavigationLink(destination: FlightLogsView()) {
                            HStack {
                                Image(systemName: "archivebox.fill")
                                Text("Saved Flights")
                            }
                            .frame(maxWidth: .infinity)
                            .padding()
                            .background(.blue)
                            .foregroundColor(.white)
                            .cornerRadius(TRShape.radiusButton)
                        }

                        // The last three flights' landings on a map, with no
                        // board and no signal needed: for a flyer whose app
                        // closed before they reached the rocket.
                        NavigationLink(destination: SavedLandingsMapView(landingLog: fleet.landingLog,
                                                                         locationManager: locationManager)) {
                            HStack {
                                Image(systemName: "mappin.and.ellipse")
                                Text("Saved Landings")
                            }
                            .frame(maxWidth: .infinity)
                            .padding()
                            .background(TRColor.savedLanding)
                            .foregroundColor(.white)
                            .cornerRadius(TRShape.radiusButton)
                        }

                        // Pre-flight checklists: the Step Menu and every
                        // rocket's checklist, built and ticked with no device
                        // connected (prep at the table, finish at the pad
                        // from the dashboard advisory).
                        NavigationLink(destination: PreflightMasterView()) {
                            HStack {
                                Image(systemName: "checklist")
                                Text("Preflight Checklist")
                            }
                            .frame(maxWidth: .infinity)
                            .padding()
                            .background(.teal)
                            .foregroundColor(.white)
                            .cornerRadius(TRShape.radiusButton)
                        }

                        Button {
                            activeSheet = .driftCast(rocket: nil)
                        } label: {
                            HStack {
                                Image(systemName: "wind")
                                Text("Drift Prediction")
                            }
                            .frame(maxWidth: .infinity)
                            .padding()
                            .background(.red)
                            .foregroundColor(.white)
                            .cornerRadius(TRShape.radiusButton)
                        }

                        ScanControls(fleet: fleet)

                        DevicePickerView(fleet: fleet)
                    }
                }
                .padding(.horizontal)
                .padding(.vertical, fleet.showsDashboard ? 12 : nil)
                .id(DashboardAnchor.top)
            }
            // Another rocket's cards start at their top.
            .modifier(ScrollToTopOnChange(value: fleet.shownRocket?.id))
            // The rows that stay while the cards scroll.
            .safeAreaInset(edge: .top, spacing: 0) {
                if fleet.showsDashboard {
                    VStack(spacing: 0) {
                        DashboardBar(fleet: fleet, flightAnnouncer: flightAnnouncer, locationManager: locationManager,
                                     activeSheet: $activeSheet, askingToDisconnect: $askingToDisconnect)
                            .zIndex(1)   // its shadow lies over the rows
                        PinnedRowsView(fleet: fleet, locationManager: locationManager, pageHeight: pageHeight,
                                       onBaseStation: { activeSheet = .page($0, of: $1) })
                            // Marks the rocket the callouts follow while voice is on.
                            .environment(\.voiceCalloutsOn, flightAnnouncer.isEnabled)
                    }
                    .background(Color(.systemBackground))
                }
            }
            .onGeometryChange(for: CGFloat.self) { $0.size.height } action: { pageHeight = $0 }
            .navigationTitle(fleet.showsDashboard ? "" : "TinkerRocket")
            // The dashboard has a bar of its own (`DashboardBar`).
            .toolbar(fleet.showsDashboard ? .hidden : .automatic, for: .navigationBar)
            .toolbar {
                ToolbarItem(placement: .navigationBarLeading) { UnitsMenu() }
                ToolbarItem(placement: .navigationBarTrailing) {
                    Image("Small Tinkerbug Robotics Logo Vertical")
                        .resizable()
                        .aspectRatio(contentMode: .fit)
                        .frame(height: 30)
                }
            }
        }
        .navigationViewStyle(.stack)
        .modifier(DisconnectQuestion(isAsking: $askingToDisconnect, fleet: fleet))
        // The pushed screens need the fleet too, not only the dashboard sheet
        // (attached outside this modifier, it injects its own below).
        // RocketProfileView, reached from the rocket icon and the rocket card,
        // presents Settings, which resolves its live device off the fleet —
        // and FirmwareUpdateView, behind Settings' "Update firmware…", read it
        // there with nothing injected.
        .environmentObject(fleet)
        .onAppear {
            attachActiveDevice()
        }
        .onChange(of: fleet.isConnected) { connected in
            attachActiveDevice()
            if !connected { askingToDisconnect = false }
            // Phone-location lifecycle is driven from ConnectedDashboardView,
            // which observes the device — fleet.isConnected flips before the
            // device's type resolves, so it's the wrong signal to gate on here.
        }
        // The front page looks for boards by itself. Not after a drop: the
        // dashboard is still there, with what the board said last.
        .onChange(of: fleet.showsDashboard) { shows in
            if !shows && !fleet.isScanning { fleet.startScanning() }
        }
        // #375: the syncer/announcer used to attach only on the fleet's 0→1
        // connection edge, but the real lifecycle is per-BLEDevice — every
        // reconnect creates a NEW device object (BLEFleet.didConnect), and a
        // rocket connecting while the base station is already up never flips
        // isConnected. Re-attach whenever the device list changes (reconnect,
        // second device, removal) or the operator switches the active chip.
        // Redundant calls are safe: syncer.attach is idempotent for the same
        // device object, and the announcer assignment is too.
        .onChange(of: fleet.devices) { _ in
            attachActiveDevice()
        }
        .onChange(of: fleet.activeDeviceID) { _ in
            attachActiveDevice()
        }
        // A renamed device can mis-parse its role from the BLE name until
        // config_identity lands; the syncer re-evaluates on a role flip
        // (attachedAsBaseStation), but only if attach is called again —
        // this edge is what calls it.
        .onChange(of: fleet.activeDevice?.deviceType) { _ in
            attachActiveDevice()
        }
        .onChange(of: fleet.foregroundBSID) { _ in
            attachActiveDevice()   // #390: voice follows the foreground pair
        }
        // A whole-rocket update has begun, and holds every settings send: the
        // sync line says so. (Its end comes through the fleet, below.)
        .onReceive(RocketUpdateStore.shared.$running) { _ in syncer.refresh() }
        .sheet(item: $activeSheet) { sheet in
            Group {
                // Resolved here, not when the sheet opened: this closure runs
                // on every fleet change, so a reconnect hands the open sheet
                // the rebuilt BLEDevice (see DashboardSheet.live(in:)).
                switch sheet.live(in: fleet) {
                // Drift Prediction: where a rocket lands, from forecast winds;
                // no device needed. Reverse Drift Cast (the aim point) is in a
                // rocket's Flight stabilization settings (docs/plans/rockets-and-devices.md).
                case .driftCast(let rocket):
                    DriftPredictionView(opening: rocket)
                case .simulator(let device):
                    SimulationView(device: device)
                case .settings(let device):
                    SettingsView(device: device)
                case .files(let device):
                    NavigationView {
                        FileManagerView(device: device).toolbar {
                            ToolbarItem(placement: .navigationBarTrailing) { Button("Done") { activeSheet = nil } }
                        }
                    }
                    .navigationViewStyle(.stack)
                case .servoTest(let device):
                    ServoTestSheet(device: device)
                case .frequencyScan(let device):
                    // #150: restored — the scan pipeline (cmd 60 → 0xAA
                    // blob → scanSamples) survived #136 intact; while
                    // hopping, the BS runs it as a coordinated scan and
                    // pushes the resulting skip-mask via cmd 15.
                    NavigationView { FrequencyScanView(device: device) }
                case .preflight(let list):
                    PreflightChecklistSheet(list: list)
                }
            }
            // SwiftUI sheets get a fresh environment by default — re-inject
            // fleet: SettingsView resolves its live device off it, its
            // FirmwareUpdateView the OTASession (#15 second pass), and
            // ServoTestSheet the board of a relayed rocket.
            .environmentObject(fleet)
        }
        // Of two flight computers connected directly, the one whose settings or
        // tools are open is synced, and for an open checklist its board.
        // Looked up on every render: that one can come up, or come back, while
        // the checklist is open.
        .onChange(of: activeSheet?.link(in: fleet, store: profileStore)) { fleet.openedLink = $0 }
        .modifier(BoardPrompts(fleet: fleet))
        .sheet(isPresented: Binding(
            // #394: only present the "Add Device" sheet for an explicit user
            // scan, not for a background reconnect/auto-scan that happens to
            // land while connected (which popped the sheet unsolicited).
            get: { fleet.userInitiatedScan && fleet.showsDashboard },
            set: { if !$0 { fleet.stopScanning() } }
        )) {
            NavigationView {
                VStack {
                    DevicePickerView(fleet: fleet)
                    Spacer()
                }
                .padding()
                .navigationTitle("Add Device")
                .navigationBarTitleDisplayMode(.inline)
                .toolbar {
                    ToolbarItem(placement: .cancellationAction) {
                        Button("Done") { fleet.stopScanning() }
                    }
                }
            }
        }
    }

    /// Point the settings syncer and the flight announcer at the right links
    /// (#375, #390). Called from every lifecycle edge that can change which
    /// BLEDevice objects exist or matter: appear, connect/disconnect, device
    /// list changes (reconnects create a new object), pair switches.
    ///
    /// Hand the fleet the things it routes, and nothing more.
    ///
    /// Both used to be DECIDED here, and must not be: these are view
    /// callbacks, and SwiftUI does not run them while the app is backgrounded,
    /// so a reconnect behind the operator's back left voice and settings sync
    /// wired to a dead BLEDevice for the rest of the flight.  `BLEFleet` owns
    /// both bindings now (see `BLEFleet.flightAnnouncer` and
    /// `onDirectRocketChange`).  What is left is idempotent: the announcer,
    /// syncer and store are all app-scoped objects that never change identity,
    /// so re-running this is a no-op.
    private func attachActiveDevice() {
        // Before the first board connects: a list of My Devices that could not
        // be read would be written with that board alone.
        fleet.knownDevices.keep(profileStore.boards.filter { $0.value.rocketId != nil }.map(\.key))

        // Before the announcer: setting it re-routes, and that routing pass
        // writes the links' first line in the audio record (#2052).
        fleet.audioEvents = .shared
        fleet.flightAnnouncer = flightAnnouncer
        // #813: lets a deployment be graded against this rocket's own
        // expected descent rates.  Weak on the announcer's side.
        flightAnnouncer.profileStore = profileStore
        // #1939: the landing predictor is the fleet's and runs with the map
        // closed; it reads the active rocket's recovery settings from here.
        fleet.landingPredictor.profileStore = profileStore

        // Settings only go over a direct rocket link; the base station is a
        // read-only display and never receives any.
        fleet.onDirectRocketChange = { [syncer, profileStore] rocket in
            if let rocket {
                syncer.attach(device: rocket, store: profileStore)
            } else {
                syncer.detach()
            }
        }

        // A whole-rocket firmware update holds every settings send while the
        // two computers may disagree, and hands back once it has finished
        // (docs/plans/rocket-firmware-bundle.md).
        syncer.settingsHold = { rocket in
            RocketUpdateStore.shared.holdsSettings(unitID: rocket.unitID,
                                                   runningOC: rocket.firmwareVersion,
                                                   runningFC: rocket.fcFirmwareVersion)
        }
        fleet.onRocketUpdateFinished = { [syncer] _ in syncer.refresh() }
    }
}

/// The question of the dashboard's ✕ (`DisconnectPrompt`).
struct DisconnectQuestion: ViewModifier {
    @Binding var isAsking: Bool
    @ObservedObject var fleet: BLEFleet

    func body(content: Content) -> some View {
        let boards = fleet.devices
        let prompt = DisconnectPrompt(names: boards.map(\.displayName))
        content.alert(prompt.title, isPresented: $isAsking) {
            ForEach(Array(zip(boards, prompt.buttons)), id: \.0.id) { board, label in
                Button(label, role: .destructive) {
                    // The last one: the page closes, so nothing goes on looking
                    // for a board that dropped, either.
                    if boards.count == 1 { fleet.forgetLostLinks() }
                    // It may have dropped while the question stood.
                    if fleet.devices.contains(where: { $0 === board }) || fleet.lostLink(of: board) != nil {
                        fleet.disconnect(board)
                    }
                }
            }
            if let all = prompt.all {
                Button(all, role: .destructive) { fleet.disconnectAll() }
            }
            Button("Cancel", role: .cancel) {}
        } message: {
            Text(DisconnectPrompt.message)
        }
    }
}

/// The question of Power Off (`PowerOffPrompt`).
struct PowerOffQuestion: ViewModifier {
    /// The board it was asked of, whatever is on screen by the time of the
    /// answer, and the words as they were then.
    struct Asked {
        let device: BLEDevice
        let prompt: PowerOffPrompt
        var isUp = true
    }
    @Binding var asked: Asked?

    func body(content: Content) -> some View {
        content.alert(asked?.prompt.title ?? "", isPresented: Binding { asked?.isUp ?? false } set: { asked?.isUp = $0 },
                      presenting: asked) { asked in
            Button("Power Off", role: .destructive) {
                asked.device.beginPowerOff()
            }
            Button("Cancel", role: .cancel) {}
        } message: { asked in
            Text(asked.prompt.message)
        }
    }
}

// MARK: - The connected dashboard

/// Under the pinned rows: the cards of the one rocket on screen
/// (`BLEFleet.shownRocket`), or the base station's while it has yet to hear the
/// rocket it follows.
struct ConnectedFleetView: View {
    @ObservedObject var fleet: BLEFleet
    @ObservedObject var locationManager: LocationManager
    @Binding var activeSheet: DashboardSheet?
    @EnvironmentObject private var profileStore: RocketProfileStore

    /// A Board ID that looks like two boards. Said of every rocket with a row:
    /// it blocks that one's pyro test, whichever is on screen.
    private var warnings: [AttentionNote] {
        fleet.dashboardRockets.compactMap { RocketLink.duplicateIDWarning(for: $0) }.map {
            AttentionNote(text: $0, icon: "exclamationmark.triangle.fill", level: .stop)
        }
    }

    var body: some View {
        if fleet.pairs.count > 1 {
            PairSwitcherView(fleet: fleet)
        }

        AttentionCard(notes: warnings)

        if let shown = fleet.shownRocket {
            if let lost = shown.lost {
                ConnectedDashboardView(device: lost, fleet: fleet, locationManager: locationManager,
                                       activeSheet: $activeSheet)
                    .id(shown.id)
            } else if let direct = shown.direct {
                ConnectedDashboardView(device: direct, fleet: fleet, locationManager: locationManager,
                                       activeSheet: $activeSheet)
                    .id(shown.id)
                    // The phone's LoRa region (cmd 86) to a rocket on its own
                    // link; only with location already allowed.
                    .phoneRegionReport(direct, locationManager)
            } else if let bs = fleet.shownBaseStation {
                // It is the followed one: its frames are the base station
                // link's own telemetry.
                ConnectedDashboardView(device: bs, fleet: fleet, locationManager: locationManager,
                                       activeSheet: $activeSheet)
                    .id(shown.id)
            }
        } else if let bs = fleet.shownBaseStation {
            ConnectedDashboardView(device: bs, fleet: fleet, locationManager: locationManager,
                                   activeSheet: $activeSheet)
        }
    }
}

/// Which boards are in no rocket any more, since a rocket has one set of
/// settings and theirs were different, until the app is closed.
struct LeftRocketLines: View {
    @ObservedObject var devices: KnownDeviceStore
    @EnvironmentObject private var store: RocketProfileStore

    private var lines: [String] {
        // Of the boards in My Devices, where the line says to go.
        devices.devices.filter(\.provisioned).compactMap { record in
            guard store.rocketOfBoard(record.unitID) == nil,
                  store.unassignReason(of: record.unitID) == .differed,
                  let last = store.rocket(store.lastRocket(of: record.unitID)) else { return nil }
            return BoardText.leftRocket(board: record.listName, rocket: last.name)
        }
    }

    var body: some View {
        ForEach(lines, id: \.self) { line in
            Label(line, systemImage: "exclamationmark.triangle")
                .font(.subheadline).foregroundColor(.orange)
                .frame(maxWidth: .infinity, alignment: .leading)
        }
    }
}

// MARK: - One rocket's cards (observes the BLEDevice for live updates)

/// The cards of one rocket, in the order of the part of the flight it is in
/// (`DashboardCard.order`): on its own link, or through the base station that
/// follows it.
struct ConnectedDashboardView: View {
    @ObservedObject var device: BLEDevice
    @ObservedObject var fleet: BLEFleet
    @ObservedObject var locationManager: LocationManager
    @Binding var activeSheet: DashboardSheet?
    /// Base-station pyro cards: the BS sends no config_pyro readback, so the
    /// trigger text comes from the settings of the focused rocket's board.
    @EnvironmentObject private var profileStore: RocketProfileStore
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    /// Channel whose stand-back LoRa test cover is up (BS links only).
    @State private var pyroTestChannel: Int?
    /// The last question of Power Off.
    @State private var asksPowerOff: PowerOffQuestion.Asked?

    private var telemetry: TelemetryData { device.telemetry }
    private var relayed: Bool { device.isBaseStation }
    private var subject: RocketSubject? { fleet.rocket(on: device) }
    /// The link of `device` dropped by itself: these are its last values, and
    /// nothing can be sent.
    private var lost: LostLink? { fleet.lostLink(of: device) }
    /// The board's hardware ID: a relayed one's from My Devices, "" while that
    /// has none for sure.
    private var unitID: String {
        relayed ? fleet.knownDevices.followedBoard(of: device)?.unitID ?? "" : device.unitID
    }

    var body: some View {
        if lost != nil && (device.deviceType == .unknown || (!relayed && device.lastTelemetryAt == nil)) {
            // Dropped before it said anything: there is nothing to show.
            EmptyView()
        } else if device.deviceType == .unknown {
            // --- Role not yet known (#330): neutral "identifying" state.
            //     The connected-device view used to fail *open* to the rocket
            //     Power-On screen for anything not positively a base station,
            //     so `.unknown` (name parse miss, or the window before
            //     config_identity "dt" resolves) wrongly showed a rocket UI.
            //     Drive the screen off a *positive* role instead, with an
            //     explicit identifying state for the unresolved case.
            IdentifyingDeviceView(deviceName: device.displayName)
        } else if !relayed && !device.hasReceivedTelemetry && lost == nil {
            // --- Power state unknown (#377): same fail-to-positive principle
            //     as #330 above, applied to power. A fresh/reconnected
            //     BLEDevice's zeroed TelemetryData reads pwr_pin_on == false,
            //     so this screen used to show "Power On" for an already-on
            //     rocket in the reconnect→first-frame window — and cmd 8 is a
            //     blind toggle, so one tap killed the FC rail (and the 180 s
            //     poweringOn spinner then masked it). Hold a neutral waiting
            //     state until the first frame confirms the actual state; a
            //     genuinely-off rocket still sends OC telemetry, so this
            //     resolves within ~a second either way.
            VStack(spacing: 12) {
                ProgressView()
                Text("Waiting for telemetry…")
                    .font(.headline)
                Text("Power state unknown until telemetry arrives.")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            .frame(maxWidth: .infinity)
            .padding(.vertical, 24)
        } else if (relayed && subject == nil)
                    || !DashboardVisibility.showStateBanner(dataStatus, isBaseStation: relayed) {
            searching
        } else {
            // 1 Hz, for the ages and the held verdict: a link that has gone
            // quiet publishes nothing.
            TimelineView(.periodic(from: .now, by: 1)) { context in
                VStack(spacing: 12) { cards(now: context.date) }
            }
            .modifier(PowerOffQuestion(asked: $asksPowerOff))
        }
    }

    // MARK: How old the frame is

    /// #95/#390: a base station's link says its followed rocket is stale by its
    /// own clock, too (`effectiveDataStatus`).  A followed rocket that spaces
    /// its frames out on the ground (an hourly airtime limit, `LoraPadPacing`)
    /// is NOT stale between them.  Display only: the pyro gates read
    /// effectiveDataStatus themselves and keep the 3 s rule.
    private var dataStatus: TelemetryData.DataStatus {
        device.focusedPadPacing != nil ? .live : device.effectiveDataStatus
    }

    /// What the board is; a relayed one's from My Devices.
    private var family: BoardFamily? {
        relayed ? fleet.knownDevices.device(for: unitID)?.boardFamily : device.boardFamily
    }

    /// Whether the board has a magnetometer calibration: this phone's own copy
    /// of it, or the board's answer when asked; nil while neither has said.
    private var magCalibrated: Bool? {
        if profileStore.calibrations(of: unitID).mag != nil { return true }
        guard !relayed, lost == nil else { return nil }
        if device.magCalStatus?.subType == .applied { return true }
        return syncer.isAttached(device) && syncer.magCalAdvisory == .missing ? false : nil
    }

    /// The values fade with their age.
    private func opacity(now: Date) -> Double {
        min(dataStatus == .stale ? 0.5 : 1, subject?.shownFreshness(now: now).cardOpacity ?? 1)
    }

    private var pacing: String? {
        device.focusedPadPacing.map {
            LoraPadPacing.bannerTitle(gapMs: $0.gapMs) + ". "
                + LoraPadPacing.bannerDetail(ageMs: $0.ageMs, gapMs: $0.gapMs, regionName: $0.regionName)
        }
    }

    // MARK: Nothing heard yet

    /// A base station that has yet to hear the rocket it follows.
    @ViewBuilder
    private var searching: some View {
        if lost != nil {
            EmptyView()
        } else if let scanDetail = BaseScanCopy.detail(secondsLeft: telemetry.bs_scan_s) {
            BaseScanBanner(detail: scanDetail)
        } else {
            SearchingBanner()
        }
        signal(fix: device.lastValidRocketFix, now: Date())
        // Keep the base station's own battery: a live indicator.
        BSOnlyBatteryView(telemetry: telemetry).opacity(lost == nil ? 1 : 0.5)
        RecordingCard(device: device).greyed(lost != nil)
        TestingControlsView(device: device, activeSheet: $activeSheet).greyed(lost != nil)
    }

    // MARK: The cards

    @ViewBuilder
    private func cards(now: Date) -> some View {
        let phase = lost?.poweringOff == true ? .powerOffSent : DisplayPhase.of(telemetry, relayed: relayed)
        let gone = lost != nil
        let fix = subject?.key.flatMap { fleet.lastValidRocketFixes[$0] } ?? device.lastValidRocketFix
        let pyroSettings = profileStore.pyroSettings(of: unitID, frame: telemetry,
                                                     state: relayed || gone ? nil : syncer.state(of: device))
        let known = PadVerdict.Known(
            pyroSettings: pyroSettings,
            sharesID: subject.map { RocketLink.sharesID($0, now: now) } ?? false,
            updateUnfinished: syncer.settingsHold(device),
            magCalibrated: magCalibrated,
            steers: device.features.finControl,
            family: family)
        let verdict = PadVerdict.of(
            telemetry, relayed: relayed, staleAgeSec: subject?.shownFreshness(now: now).staleAgeSec(now: now),
            known: known)

        let fade = opacity(now: now)
        if phase != .powerOffSent { attention(phase).disabled(gone) }
        ForEach(DashboardCard.order(in: phase), id: \.self) { card in
            switch card {
            case .rocket:
                ActiveRocketHeader(device: device).greyed(gone)
            case .readiness:
                ReadinessCard(telemetry: telemetry, verdict: verdict, relayed: relayed, known: known,
                              showsDots: DashboardVisibility.showValueViews(dataStatus),
                              pacing: pacing) {
                    checklist
                } settings: {
                    settingsLine
                }
                .opacity(fade)
            case .flight:
                FlightCard(telemetry: telemetry).opacity(fade)
                    .overlay(alignment: .topTrailing) {
                        if gone {
                            Text("Last Values").font(.footnote.weight(.semibold)).foregroundColor(TRColor.rowCaution)
                                .padding(.horizontal, 16).padding(.vertical, 14)
                        }
                    }
            case .recovery:
                if let fix {
                    RecoveryCard(fix: fix, away: relayed || gone ? locationManager.userLocation.map {
                        PinnedRow.Away(from: $0, to: fix.coordinate)
                    } : nil, now: now) { mapLink }
                }
            case .signal:
                signal(fix: fix, now: now)
            case .pyro:
                if phase == .powerOffSent {
                    PyroNotKnownCard()
                } else {
                    pyro(phase, verdict: verdict,
                         isLive: !gone && subject?.shownFreshness(now: now).staleAgeSec(now: now) == nil).greyed(gone)
                }
            case .position:
                if DashboardVisibility.showValueViews(dataStatus) {
                    PositionCard(telemetry: telemetry, fix: fix, receiver: relayed ? nil : device.fcGnss, fade: fade)
                }
            case .battery:
                BatteryView(telemetry: telemetry, isBaseStation: relayed).opacity(fade)
                // #850: rail currents sit with the rest of the live telemetry,
                // not only on the pre-power-on screen — a stalling servo is a
                // thing you watch WHILE it is running.
                if device.features.railCurrent, telemetry.cam_current != nil || telemetry.servo_current != nil {
                    RailPowerView(telemetry: telemetry).opacity(fade)
                }
            case .recording:
                RecordingCard(device: device).greyed(gone)
            case .summary:
                if DashboardVisibility.showValueViews(dataStatus) {
                    FlightSummaryView(telemetry: telemetry).opacity(fade)
                }
            case .tools:
                TestingControlsView(device: device, activeSheet: $activeSheet,
                                    isLocked: phase == .off || phase.inFlight)
                    .greyed(gone)
            case .power:
                if !relayed { power(phase, now: now).greyed(gone) }
            case .details:
                NavigationLink(destination: RocketDetailsView(device: device, fleet: fleet)) {
                    HStack {
                        VStack(alignment: .leading, spacing: 2) {
                            Text("Details").font(.headline)
                            Text("Motion, radio, data rates, currents and firmware")
                                .font(.caption).foregroundColor(.secondary)
                        }
                        Spacer()
                        Image(systemName: "chevron.right").font(.caption).foregroundColor(.secondary)
                    }
                }
                .buttonStyle(.plain)
                .dashboardCard()
            }
        }
    }

    // MARK: Warnings

    /// What must be seen before the cards.
    @ViewBuilder
    private func attention(_ phase: DisplayPhase) -> some View {
        // A base station scanning for noise hears no rocket until it ends.
        if relayed, let scanDetail = BaseScanCopy.detail(secondsLeft: telemetry.bs_scan_s) {
            BaseScanBanner(detail: scanDetail)
        }

        // Store edition (AppEdition.swift): it supports the Beetle only.
        // Anything else still connects and shows its telemetry, but its
        // board-specific screens are hidden, so say why.
        if !device.features.boardSupported {
            UnsupportedBoardBannerView()
        }

        // #393: gate on the rocket's REPORTED sim state (fs bit 8) OR the
        // local launch latch.  The latch alone dies on BLE reconnect
        // (BLEDevice is recreated), which made the Stop-sim control vanish
        // mid-sim; telemetry keeps the banner up as long as the sim runs.
        if phase != .off, device.simLaunched || telemetry.sim_active {
            SimModeBannerView {
                // #390: stop the sim on the focused rocket only when the
                // link is a BS relay (broadcast stop would also hit a
                // neighboring rocket mid-sim).
                if relayed, let rid = device.focusRocketID {
                    device.sendRelayCommand(targetRocketID: rid, innerCommand: 7)
                } else {
                    device.sendCommand(7)
                }
                device.clearSimBanner()
            }
        }

        if device.groundTestActive {
            GroundTestBannerView {
                device.sendCommand(16)
                device.groundTestActive = false
            }
        }

        if let refusal = device.startRefusal {
            StartRefusedBannerView(text: refusal.text) { device.clearStartRefusal() }
        }

        // The board is in no rocket: what to do about it comes before the rest.
        if !relayed, phase != .off, needsRocket {
            ActiveRocketHeader(device: device)
        }

        // #557: the FC started its navigation without GNSS, on a baro+IMU-only
        // degraded path — no absolute position/track, flight stabilization off
        // (recovery is unaffected).  Shown on the pad too, so the operator sees
        // it before launching.  Rides sensor_health, so it appears on both the
        // direct-BLE and base-station-relay links.
        if phase != .off, DashboardVisibility.showValueViews(dataStatus), telemetry.gnssAbsentMode {
            GnssAbsentBannerView(reason: telemetry.noGnssReason)
        }

        AttentionCard(notes: notes(phase))
    }

    private var needsRocket: Bool {
        !device.unitID.isEmpty && profileStore.rocketOfBoard(device.unitID) == nil
    }

    /// The quiet lines. On the pad the Readiness card gives the reasons of the
    /// verdict, so what is one of them is not said twice.
    private func notes(_ phase: DisplayPhase) -> [AttentionNote] {
        var notes: [AttentionNote] = []
        let reasonsShown = DashboardCard.order(in: phase).contains(.readiness) && telemetry.hasSensorHealth

        // #1553: the pyro fault-current trip fired this boot — the OC dropped
        // arm consent for 250 ms on > 30 A: a channel likely did not fire.
        // The LoRa relay does not carry the direct link's keys.
        if !relayed, !reasonsShown, let text = telemetry.pyroFaultAdvisoryText {
            notes.append(AttentionNote(text: text, icon: "bolt.trianglebadge.exclamationmark", level: .stop))
        }
        // What the battery's color does not say. The best time for it: before
        // the rocket is powered on, when nothing judges the pack. That the board
        // had switched itself off is no reason of the verdict.
        if let text = reasonsShown ? (telemetry.battery_slept ? BatteryText.slept : nil)
            : telemetry.batteryAdvisoryText(family: family) {
            notes.append(AttentionNote(text: text, level: .stop))
        }
        if !relayed {
            let settings = { activeSheet = .settings(device) }
            // A muted rocket looks exactly like a working one from a directly
            // connected phone, right up until it flies and there is no downlink
            // to follow it with.  A base station hears nothing from it at all.
            if phase != .off, device.rocketConfig?.loraTxDisabled == true {
                notes.append(AttentionNote(text: "LoRa off — no telemetry downlink",
                                           icon: "antenna.radiowaves.left.and.right.slash", open: settings))
            }
            // #1166: the hold-up supercap never charged.  It looks exactly like
            // one that did, right up until the pack bounces.
            if let text = telemetry.holdupAdvisoryText {
                notes.append(AttentionNote(text: text, icon: "bolt.slash"))
            }
            if let text = telemetry.pyroOverlapAdvisoryText {
                notes.append(AttentionNote(text: text, icon: "bolt.horizontal"))
            }
            // #412: the LoRa daughterboard is absent or its firmware does not
            // match.
            if let text = telemetry.modemAdvisoryText {
                notes.append(AttentionNote(text: text, icon: "antenna.radiowaves.left.and.right.slash"))
            }
            // #1629: what this board's flight computer lacks for calibration,
            // as the board said it.  Settings lists each sensor.
            if phase != .off, let text = device.calibration.notCalibratedLine {
                notes.append(AttentionNote(text: text, open: settings))
            }
        } else if let subject, let text = RegistryCalibration.text(for: subject, in: fleet.knownDevices) {
            notes.append(AttentionNote(text: text))
        }
        // Readiness says it on the pad.
        if !DashboardCard.order(in: phase).contains(.readiness), let pacing {
            notes.append(AttentionNote(text: pacing, icon: "timer", level: .neutral))
        }
        // #1085: the frame was cut short to fit the link: most values are
        // missing, and it must not look like a dead rocket.
        if device.showTrimAdvisory {
            notes.append(AttentionNote(text: BLEDevice.trimAdvisoryText, icon: "chart.bar.doc.horizontal"))
        }
        if let text = FirmwareStamp.mismatchLine(
            FirmwareMismatch.units(baseStation: fleet.foregroundBaseStation, rockets: fleet.dashboardRockets,
                                   knownDevices: fleet.knownDevices)) {
            notes.append(AttentionNote(text: text))
        }
        return notes
    }

    // MARK: Parts of the cards

    private var checklist: some View {
        PreflightAdvisoryRow(device: device) { list in
            // Of a rocket's boards the settings of the active one are synced.
            fleet.makeActive(device)
            activeSheet = .preflight(list)
        }
    }

    /// Whether the board has its rocket's settings, and the way to them.
    @ViewBuilder
    private var settingsLine: some View {
        if lost != nil {
            EmptyView()
        } else if !relayed {
            if !needsRocket {
                NavigationLink(destination: RocketProfileView(device: device)) {
                    row { SyncStatusRow(state: syncer.state(of: device)) }
                }
                .buttonStyle(.plain)
                // The flight computer's own word on flight stabilization, when
                // it and the rocket's setting disagree or it has given none.
                if let settings = profileStore.settings(of: profileStore.rocketOfBoard(device.unitID)),
                   device.features.finControl, settings.owned.contains(.flightStabilization) {
                    FlightStabilizationStateLine(check: FlightStabilizationStateCheck.evaluate(
                        profile: settings, config: device.rocketConfig, isConnected: device.isConnected,
                        isBaseStation: false))
                }
            }
        } else if let rocket = profileStore.rocketOfBoard(unitID),
                  let owed = fleet.knownDevices.waitingToSend(unitID, rockets: profileStore) {
            // Nothing while none is waiting: a base station can only say what
            // was last confirmed over Bluetooth.
            NavigationLink(destination: RocketDetailView(rocketId: rocket)) {
                row { Label(owed, systemImage: "clock").font(.caption).foregroundColor(.orange) }
            }
            .buttonStyle(.plain)
        }
    }

    private func row<Content: View>(@ViewBuilder _ content: () -> Content) -> some View {
        HStack {
            content()
            Spacer(minLength: 8)
            Image(systemName: "chevron.right").font(.caption2).foregroundColor(.secondary)
        }
        .contentShape(Rectangle())
    }

    /// With a base station connected the radio and the way to the rocket are in
    /// it on its own link too (user, 2026-12-28): they are what is left of it
    /// once the phone is out of Bluetooth range.
    private func signal(fix: LastValidRocketFix?, now: Date) -> some View {
        let station = relayed ? nil : fleet.foregroundBaseStation
        return SignalStrengthView(
            telemetry: telemetry,
            radio: relayed ? telemetry : station.flatMap { subject?.radioFrame(by: $0, now: now) },
            bleRSSI: device.connectedRSSI,
            isBaseStation: relayed,
            locationManager: relayed || station != nil ? locationManager : nil,
            rocketFix: fix,
            trackingHealthy: dataStatus == .live,
            baseNetworkID: device.unitID.isEmpty ? 0 : Int(device.networkID),
            gnssDetail: relayed ? nil : device,
            isLost: lost != nil
        )
    }

    private var mapLink: some View {
        NavigationLink("Open map") {
            MapView(device: device, locationManager: locationManager, landingPredictor: fleet.landingPredictor,
                    fleet: fleet, landingLog: fleet.landingLog)
        }
    }

    @ViewBuilder
    private func power(_ phase: DisplayPhase, now: Date) -> some View {
        if phase == .off {
            Button {
                device.beginPowerOn()
            } label: {
                HStack {
                    if device.poweringOn {
                        ProgressView()
                            .progressViewStyle(CircularProgressViewStyle(tint: .white))
                        Text("Powering on…")
                    } else {
                        Image(systemName: "bolt.fill")
                        Text("Power On")
                    }
                }
                .font(.system(.title2, design: .default).weight(.semibold))
                .frame(maxWidth: .infinity)
                .padding()
                .background(device.poweringOn ? Color.gray : Color.green)
                .foregroundColor(.white)
                .cornerRadius(10)
            }
            .disabled(device.poweringOn)
        } else {
            let age = subject?.shownFreshness(now: now).staleAgeSec(now: now)
            let greyed = PowerOffPrompt.greyed(telemetry, staleAgeSec: age)
            let state = device.powerOff.state(at: now, transferring: device.isBusyWithFile)
            VStack(alignment: .leading, spacing: 8) {
                Button {
                    asksPowerOff = PowerOffQuestion.Asked(device: device, prompt: PowerOffPrompt(
                        name: shownName(now: now), telemetry, staleAgeSec: age, transferring: device.isBusyWithFile))
                } label: {
                    HStack {
                        if state == .waiting {
                            ProgressView()
                                .progressViewStyle(CircularProgressViewStyle(tint: .white))
                            Text(device.isBusyWithFile ? "Powers off after the download" : "Powering off…")
                        } else {
                            Image(systemName: "bolt.slash.fill")
                            Text("Power Off")
                        }
                    }
                    .font(.system(.body, design: .default).weight(.semibold))
                    .frame(maxWidth: .infinity)
                    .padding()
                    .background(state == .waiting ? Color.gray : greyed == nil ? Color.red : Color.red.opacity(0.4))
                    .foregroundColor(.white)
                    .cornerRadius(10)
                }
                .disabled(greyed != nil || state == .waiting)
                if let greyed {
                    ForEach(greyed, id: \.self) { Text($0).foregroundColor(.secondary) }
                } else if state == .refused {
                    Label(PowerOffPrompt.refused(telemetry, staleAgeSec: age), systemImage: "exclamationmark.triangle.fill")
                        .foregroundColor(.orange)
                }
            }
            .font(.footnote)
            .fixedSize(horizontal: false, vertical: true)
        }
    }

    /// What the rocket's row calls it, where there is room for one name.
    private func shownName(now: Date) -> String {
        fleet.namedRows(store: profileStore, syncer: syncer, phone: nil, now: now)
            .first { $0.rocket.id == subject?.id }?.shortName ?? device.displayName
    }

    /// Coming down and on the ground: what to know before anyone touches it.
    private func safing(_ phase: DisplayPhase, _ verdict: PadVerdict) -> String? {
        guard phase == .descent || phase == .landed, !telemetry.sim_active else { return nil }
        if PadVerdict.firedUnknown(telemetry, relayed: relayed) {
            return "Cannot tell which charges fired. Treat all as live."
        }
        return verdict.reasons.first?.long
    }

    @ViewBuilder
    private func pyro(_ phase: DisplayPhase, verdict: PadVerdict, isLive: Bool) -> some View {
        let title = phase == .descent || phase == .landed ? "Pyro & Safing" : nil
        if !relayed {
            // Said only of live Bluetooth data (docs/glossary.md).
            let safe = phase == .off && isLive
            PyroChannelsView(device: device, title: safe ? "Pyro SAFE" : title, note: safe ? LinkLoss.safe : nil,
                             safing: safing(phase, verdict))
        } else {
            // Same cards on a base-station link, driven by the relay: no
            // armed/fired bits exist on this path, continuity comes from
            // the health scorecard, and a tile tap opens the stand-back
            // LoRa test rather than the config sheet.
            // The FOCUSED rocket's own settings — the active rocket is
            // whichever was last connected over Bluetooth, which with three
            // rockets on one base station is usually another one. Its board
            // not known to hold them (never on a direct link, or owed an
            // edit): the triggers are unknown, and the line under the tiles
            // says what to do. Connecting to the board does not help while
            // the rocket would refuse them.
            let settings = { (group: ConfigGroup?) in
                profileStore.profile(ofBoardFollowedBy: device, knownDevices: fleet.knownDevices, holding: group)
            }
            let focusedSettings = settings(.pyro)
            let notSent = settings(nil).flatMap {
                $0.owned.contains(.pyro) ? SettingsLimits.notSentText(.pyro, $0) : nil
            }
            PyroChannelsView(
                device: device,
                relayMode: true,
                title: title,
                safing: safing(phase, verdict),
                configProvider: { ch in
                    let p = focusedSettings
                    switch ch {
                    case 1: return (p?.pyro1Enabled ?? false, p?.pyro1TriggerMode ?? 0, p?.pyro1TriggerValue ?? 0)
                    case 2: return (p?.pyro2Enabled ?? false, p?.pyro2TriggerMode ?? 0, p?.pyro2TriggerValue ?? 0)
                    case 3: return (p?.pyro3Enabled ?? false, p?.pyro3TriggerMode ?? 0, p?.pyro3TriggerValue ?? 0)
                    default: return (p?.pyro4Enabled ?? false, p?.pyro4TriggerMode ?? 0, p?.pyro4TriggerValue ?? 0)
                    }
                },
                onTest: { pyroTestChannel = $0 },
                unknownConfigNote: focusedSettings == nil ? notSent ?? PyroChannelsView.unboundRelayPyroNote : nil)
            // Stand-back pyro test over LoRa.
            .fullScreenCover(item: Binding<IdentifiableInt?>(
                get: { pyroTestChannel.map { IdentifiableInt(value: $0) } },
                set: { pyroTestChannel = $0?.value }
            )) { item in
                PyroTestView(device: device, channel: item.value)
            }
        }
    }
}

// MARK: - Component Views

/// Neutral placeholder shown while a connected device's role is still
/// `.unknown` (#330) — i.e. its advertised name didn't parse to a role and
/// the `config_identity` "dt" readback hasn't arrived yet.  This replaces the
/// old fail-open behaviour where any non-base-station device (including the
/// not-yet-identified state) landed on the rocket "Power On" screen.  As soon
/// as the role resolves to .rocket or .baseStation the parent re-renders into
/// the appropriate screen, so this is normally only visible for a beat.
struct IdentifyingDeviceView: View {
    let deviceName: String

    var body: some View {
        VStack(spacing: 12) {
            ProgressView()
                .progressViewStyle(CircularProgressViewStyle())
            Text("Identifying device…")
                .font(.headline)
            if !deviceName.isEmpty {
                Text(deviceName)
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
        }
        .frame(maxWidth: .infinity)
        .padding(.vertical, 32)
        .background(Color(.secondarySystemBackground))
        .cornerRadius(10)
    }
}

/// Scan and Stop, and beside it how the scan or the connection is getting on:
/// above the scan list where nothing is connected, on the front page and
/// behind My Devices' Add Device.
struct ScanControls: View {
    @ObservedObject var fleet: BLEFleet
    @Environment(\.dynamicTypeSize) private var textSize

    var body: some View {
        // One below the other when the text is too large for both in a row.
        let layout = textSize.isAccessibilitySize
            ? AnyLayout(VStackLayout(alignment: .leading, spacing: 12)) : AnyLayout(HStackLayout(spacing: 12))
        layout {
            // #1413: a scan that cannot run should not offer itself. Stop
            // stays live so an in-flight scan can always be cancelled.
            let canScan = fleet.bluetoothAvailability.canScan
            Button {
                if fleet.isScanning {
                    fleet.stopScanning()
                } else {
                    fleet.startScanning()
                }
            } label: {
                Text(fleet.isScanning ? "Stop" : "Scan")
                    .fontWeight(.semibold)
                    .padding(.horizontal, 20)
                    .padding(.vertical, 12)
                    .background(fleet.isScanning ? .red
                                : (canScan ? .green : Color(.systemGray3)))
                    .foregroundColor(.white)
                    .cornerRadius(TRShape.radiusButton)
            }
            .disabled(!fleet.isScanning && !canScan)

            ConnectionStatusView(
                isScanning: fleet.isScanning,
                statusMessage: fleet.statusMessage,
                availability: fleet.bluetoothAvailability
            )
        }
    }
}

struct ConnectionStatusView: View {
    let isScanning: Bool
    let statusMessage: String
    /// #1413: lets it say what to do about it.
    let availability: BluetoothAvailability

    var body: some View {
        HStack {
            Circle()
                .fill(isScanning ? Color.orange : Color.gray)
                .frame(width: 12, height: 12)
            // #1413: the headline, and under it one quiet line saying what to
            // do — no recoloured dot, no banner. `advice` is nil whenever
            // Bluetooth is fine, so this collapses to the old single line in
            // the ordinary case.
            VStack(alignment: .leading, spacing: 2) {
                Text(statusMessage)
                    .font(.headline)
                if let advice = availability.advice {
                    Text(advice)
                        .font(.caption)
                        .foregroundColor(.secondary)
                        .fixedSize(horizontal: false, vertical: true)
                    if availability.offersAppSettings,
                       let url = URL(string: UIApplication.openSettingsURLString) {
                        Button("Open Settings") {
                            UIApplication.shared.open(url)
                        }
                        .font(.caption)
                    }
                }
            }
            Spacer()
            if isScanning {
                ProgressView()
                    .scaleEffect(0.8)
            }
        }
        .padding()
        .frame(maxWidth: .infinity)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

// #150: the three honest hop states the tile can report.  Derived from the
// mode readback (lhd), the live-following signal (hch — only present while
// the BS is actually walking the schedule), and the rocket state:
//   armed    = mode on, rocket in READY/INIT — hopping starts at wire-state
//              PRELAUNCH by design, nothing is wrong (this wait is usually
//              GPS).  The label says "pad-ready" rather than "PRELAUNCH":
//              #382 renders wire READY as "PRELAUNCH" on screen too, so
//              naming the wire state here read as a contradiction ("in
//              PRELAUNCH, starts at PRELAUNCH, not hopping") while the
//              rocket was still acquiring GNSS.
//   engaging = mode on, rocket in a hop state, schedule not followed yet —
//              the handoff is in flight (normally 1-3 s; a missed bootstrap
//              self-heals within ~60 s)
//   active   = the BS is following the schedule and this rocket is in a
//              hop state.  "hch" is the BS's own state: with two rockets it
//              rides every relayed frame while the BS hops for either one,
//              so a rocket still at READY on the session channel reads
//              "armed", not "Frequency Hopping" (2026-12-11 bench: the V9 at
//              READY carried hch while the BS followed the V10).
enum HopBadge {
    case armed, engaging, active
}

func hopBadge(isBaseStation: Bool, hopModeOn: Bool,
              hopChannel: Int?, state: String) -> HopBadge? {
    guard isBaseStation, hopModeOn else { return nil }
    switch state {
    case "PRELAUNCH", "INFLIGHT", "LANDED": return hopChannel != nil ? .active : .engaging
    default: return .armed
    }
}

/// The Readiness card's compact row: one dot per subsystem, green, amber, red
/// or gray, with its name under it.  A separate view so the render test can draw
/// it directly.
struct HealthDotRow: View {
    let rows: [TelemetryData.SensorHealthRow]
    /// A tap on a dot that is not green, by the row's name: why (`DotDetail`).
    var onTap: ((String) -> Void)?

    static func color(for state: TelemetryData.SensorHealth) -> Color {
        switch state {
        case .ok:       return .green
        case .degraded: return .orange
        case .bad:      return .red
        case .na:       return .gray
        }
    }

    /// Most dots on one line.  Found on the bench 2026-08-22: a rocket with
    /// two configured pyros produces nine dots, and the ninth sat off the
    /// right edge of an iPhone 17 inside a `showsIndicators: false`
    /// ScrollView — visible only if you happened to swipe a row that gave no
    /// hint it could scroll.  That is bad here specifically because this row
    /// answers "WHY does the banner say Do not fly": the verdict was on
    /// screen while the red dot explaining it was not.  Six keeps a line
    /// legible on the narrowest supported phone.
    private static let maxPerLine = 6

    /// Split into balanced lines rather than filling the first and orphaning
    /// a remainder — 9 dots read better as 5+4 than 6+3.
    private var lines: [[TelemetryData.SensorHealthRow]] {
        guard rows.count > Self.maxPerLine else { return [rows] }
        let lineCount = Int(ceil(Double(rows.count) / Double(Self.maxPerLine)))
        let perLine = Int(ceil(Double(rows.count) / Double(lineCount)))
        return stride(from: 0, to: rows.count, by: perLine).map {
            Array(rows[$0 ..< min($0 + perLine, rows.count)])
        }
    }

    private func dot(_ row: TelemetryData.SensorHealthRow, opens: Bool) -> some View {
        VStack(spacing: 3) {
            Circle()
                .fill(Self.color(for: row.state))
                .frame(width: 12, height: 12)
            HStack(spacing: 2) {
                Text(row.name)
                    .font(.caption2)
                    .lineLimit(1)
                    // "GNSS IMU" is the longest name; at six to a
                    // line on a narrow phone it would truncate to
                    // "GNSS…" beside the GNSS dot.  Shrink first.
                    .minimumScaleFactor(0.7)
                // As on the Signal card's GNSS bar: a tap opens more.
                if opens {
                    Image(systemName: "chevron.right")
                        .font(.system(size: 8, weight: .semibold))
                        .foregroundColor(.secondary)
                }
            }
        }
        .frame(maxWidth: .infinity)
        // A finger's height, without moving the lines apart.
        .contentShape(Rectangle().inset(by: -5))
    }

    var body: some View {
        // Deliberately NOT lazy and no longer inside a ScrollView: both make
        // ImageRenderer draw this empty, which is what left the clipping
        // above untested — the render test targets this view directly and so
        // never saw the container that was hiding a dot.
        VStack(alignment: .leading, spacing: 10) {
            ForEach(Array(lines.enumerated()), id: \.offset) { _, line in
                HStack(alignment: .top, spacing: 14) {
                    ForEach(line) { row in
                        if let onTap, DotDetail.opens(row) {
                            Button(action: { onTap(row.name) }) { dot(row, opens: true) }
                                .buttonStyle(.plain)
                                .accessibilityLabel(row.name)
                                .accessibilityValue(DotDetail.word(row.state))
                                .accessibilityHint("Shows why, and what it means for the flight")
                        } else {
                            dot(row, opens: false)
                                .accessibilityElement(children: .combine)
                                .accessibilityHint(row.detail ?? "")
                        }
                    }
                }
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
    }
}

/// Banner shown while the base station runs a noise scan ("bscn"): it hears
/// no rocket until the scan ends, then carries on.  Calm, not a warning.
/// Words: `BaseScanCopy`.
struct BaseScanBanner: View {
    let detail: String

    var body: some View {
        HStack(alignment: .center, spacing: 12) {
            Image(systemName: "waveform.path.ecg")
                .font(.title2)
                .foregroundColor(.blue)
            VStack(alignment: .leading, spacing: 2) {
                Text(BaseScanCopy.title).font(.headline)
                Text(detail)
                    .font(.caption).foregroundColor(.secondary)
                    .fixedSize(horizontal: false, vertical: true)
            }
            Spacer()
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color.blue.opacity(0.1))
        .cornerRadius(10)
        .accessibilityElement(children: .combine)
    }
}

/// While the base station has yet to catch the rocket it follows (#95): there
/// are no values to show, and the cards would make some up.
struct SearchingBanner: View {
    var body: some View {
        HStack(alignment: .center, spacing: 12) {
            Image(systemName: "antenna.radiowaves.left.and.right.slash")
                .font(.title2)
                .foregroundColor(.blue)
            VStack(alignment: .leading, spacing: 2) {
                Text("Searching for rocket…").font(.headline)
                Text("No telemetry yet. Power on the rocket and wait for the link.")
                    .font(.caption).foregroundColor(.secondary)
            }
            Spacer()
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color.blue.opacity(0.1))
        .cornerRadius(10)
    }
}

struct SimModeBannerView: View {
    var onStop: () -> Void

    var body: some View {
        HStack {
            VStack(spacing: 4) {
                Text("SIM MODE")
                    .font(.system(size: 36, weight: .bold, design: .monospaced))
                    .foregroundColor(.orange)
                Text("Simulated flight. The rocket is not moving.")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            .frame(maxWidth: .infinity)

            Button(action: onStop) {
                VStack(spacing: 4) {
                    Image(systemName: "stop.fill")
                        .font(.title2)
                    Text("Stop")
                        .font(.caption.bold())
                }
                .foregroundColor(.white)
                .frame(width: 70, height: 70)
                .background(Color.red)
                .cornerRadius(10)
            }
        }
        .padding()
        .frame(maxWidth: .infinity)
        .background(Color.orange.opacity(0.1))
        .cornerRadius(10)
    }
}

// #557: GNSS-absent degraded-flight warning.  Passive/informational (no control
// — it reflects a hardware condition the operator can't toggle), modeled on
// SimModeBannerView.  Driven by the FC's SH_GNSS_ABSENT verdict in sensor_health.
struct GnssAbsentBannerView: View {
    /// Why, where the rocket says: in the air the verdict gives no reasons.
    var reason: TelemetryData.NoGnssReason?

    var body: some View {
        VStack(spacing: 6) {
            HStack(spacing: 8) {
                Image(systemName: "location.slash.fill")
                    .font(.title2)
                Text("NO GNSS — DEGRADED FLIGHT")
                    .font(.system(size: 20, weight: .bold, design: .monospaced))
            }
            .foregroundColor(.orange)
            Text((reason.map { $0.text + ". " } ?? "")
                 + "No position, landing prediction or flight stabilization. "
                 + "Apogee, deployment and landing detection still work.")
                .font(.caption)
                .foregroundColor(.secondary)
                .multilineTextAlignment(.center)
        }
        .padding()
        .frame(maxWidth: .infinity)
        .background(Color.orange.opacity(0.12))
        .cornerRadius(10)
        .overlay(
            RoundedRectangle(cornerRadius: 10)
                .stroke(Color.orange.opacity(0.5), lineWidth: 1)
        )
    }
}

/// Store edition only: the connected rocket is not a Beetle. It still
/// connects and shows its telemetry; its board-specific screens are hidden.
struct UnsupportedBoardBannerView: View {
    var body: some View {
        HStack(alignment: .top, spacing: 10) {
            Image(systemName: "exclamationmark.triangle.fill")
                .foregroundColor(.orange)
            VStack(alignment: .leading, spacing: 4) {
                Text("Flight computer not supported")
                    .font(.subheadline.weight(.semibold))
                Text("This app supports the Beetle only. "
                     + "Settings and tools for this flight computer are hidden.")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color.orange.opacity(0.12))
        .cornerRadius(10)
    }
}

struct GroundTestBannerView: View {
    var onStop: () -> Void

    var body: some View {
        HStack {
            VStack(spacing: 4) {
                Text("GROUND TEST")
                    .font(.system(size: 36, weight: .bold, design: .monospaced))
                    .foregroundColor(.blue)
                Text("Fins move with live sensors. Keep clear.")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            .frame(maxWidth: .infinity)

            Button(action: onStop) {
                VStack(spacing: 4) {
                    Image(systemName: "stop.fill")
                        .font(.title2)
                    Text("Stop")
                        .font(.caption.bold())
                }
                .foregroundColor(.white)
                .frame(width: 70, height: 70)
                .background(Color.red)
                .cornerRadius(10)
            }
        }
        .padding()
        .frame(maxWidth: .infinity)
        .background(Color.blue.opacity(0.1))
        .cornerRadius(10)
    }
}

/// The rocket did not start a test it was asked for. In the place of that test's
/// banner, until the user closes it or asks for another test. Android twin:
/// `StartRefusedBanner`.
struct StartRefusedBannerView: View {
    let text: String
    var onClose: () -> Void

    var body: some View {
        HStack(spacing: 10) {
            Image(systemName: "exclamationmark.triangle.fill")
                .foregroundColor(.orange)
            Text(text)
                .font(.subheadline)
                .fixedSize(horizontal: false, vertical: true)
                .frame(maxWidth: .infinity, alignment: .leading)
            Button(action: onClose) {
                Image(systemName: "xmark")
                    .foregroundColor(.secondary)
                    .frame(width: 44, height: 44)
            }
            .accessibilityLabel("Close")
        }
        .padding(.leading)
        .padding(.trailing, 4)
        .padding(.vertical, 6)
        .background(Color.orange.opacity(0.12))
        .cornerRadius(10)
    }
}

struct BatteryView: View {
    let telemetry: TelemetryData
    var isBaseStation: Bool = false
    /// The currents are on the Details page.
    var showsCurrent: Bool = false

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("Battery")
                .font(.headline)

            // Column headers
            HStack(spacing: 0) {
                Text("")
                    .frame(width: 70, alignment: .leading)
                Text("Charge")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
                Text("Voltage")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
                if showsCurrent {
                    Text("Current")
                        .font(.caption)
                        .foregroundColor(.secondary)
                        .frame(maxWidth: .infinity)
                }
            }

            // Rocket battery row (always shown)
            BatteryRow(label: "Rocket",
                       charge: telemetry.socDisplay,
                       voltage: telemetry.voltageDisplay,
                       current: showsCurrent ? telemetry.currentDisplay : nil)

            // Base station row (only when connected via base station)
            if isBaseStation {
                BatteryRow(label: "Base Stn",
                           charge: telemetry.bsSocDisplay,
                           voltage: telemetry.bsVoltageDisplay,
                           current: showsCurrent ? telemetry.bsCurrentDisplay : nil)
                // #714: the flight pack on the charger jack — one quiet line,
                // never a recoloured row (Android draws the same string).
                if let pack = telemetry.packDisplay {
                    Text(pack).font(.caption).foregroundColor(.secondary)
                }
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

/// #850: camera / servo high-side-switch load currents.
///
/// Its own card rather than a sub-row of Battery: these are LOAD rails, not the
/// pack, and the operator reads them for a different question — is the camera
/// actually drawing, is a servo stalling. Burying them under the battery rows
/// put them below the fold on the live rocket screen, which is where they
/// matter most.
///
/// Rendered ONLY when the board actually reports them. A V7/V8 rocket, the mini,
/// or any pre-#850 firmware omits both JSON keys, and an absent key means "no
/// monitor fitted" — which must not appear as 0.00 A. Showing nothing is the
/// honest render; showing zero would claim a measurement we do not have.
///
/// One caveat the UI cannot fix: over a BASE-STATION relay the LoRa slow frame
/// has no way to encode "absent", so a monitor-less rocket relays a literal 0
/// and this card shows 0.00 A for it. On a direct link the two stay distinct.
///
/// Android twin: DashboardScreen.kt RailPowerCard.
struct RailPowerView: View {
    let telemetry: TelemetryData

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("Rail Current")
                .font(.headline)

            HStack(spacing: 0) {
                Text("")
                    .frame(width: 70, alignment: .leading)
                Text("Camera")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
                Text("Servo")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
            }

            HStack(spacing: 0) {
                Text("Load")
                    .font(.caption)
                    .frame(width: 70, alignment: .leading)
                Text(telemetry.camCurrentDisplay)
                    .font(.caption.monospaced())
                    .frame(maxWidth: .infinity)
                Text(telemetry.servoCurrentDisplay)
                    .font(.caption.monospaced())
                    .frame(maxWidth: .infinity)
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

// Flash-space card: a segmented used / reserved / free bar for the connected
// device — the board's NAND on a direct link, base-station FS on a BS link
// (v1: each device reports its own; no rocket-over-LoRa plumbing).
struct StorageBarView: View {
    @ObservedObject var device: BLEDevice

    var body: some View {
        Group {
            if device.isBaseStation {
                // #1083: admit the UNMOUNTED frame too. The firmware reports
                // totalBytes == 0 in exactly the state where the mounted bit is
                // clear — bsQueryStorage() zeroes total and returns false on
                // both mount-failure paths, and its return value IS the mounted
                // bit — so !mounted and total == 0 always arrive on the same
                // frame. Gating on total > 0 alone therefore skipped this card
                // in precisely the state its "not mounted" warning exists for:
                // the operator saw no card, read it as "stats not in yet", and
                // flew a session that logged nothing at all. A NAND failure
                // that demotes to SPIFFS is unaffected — SPIFFS mounts and
                // reports a nonzero total, so that warning already fired.
                if let s = device.bsStorage, s.totalBytes > 0 || !s.mounted {
                    // #761 / #760 (Android): the base station demotes to the
                    // ~2 MB internal SPIFFS partition for the whole boot if any
                    // step of its NAND bring-up fails — then keeps logging, into
                    // 2 MB instead of 512. Rendered as a plain backend name that
                    // read as a statement of fact, and the only other clue was a
                    // small number ("Free 0.4 MB") that looks like a full disk
                    // rather than the wrong disk.
                    card(title: "Base Station Storage",
                         subtitle: s.mounted ? s.backendName : "Not mounted",
                         used: s.usedBytes, reserved: s.reservedBytes, free: s.freeBytes,
                         total: s.totalBytes,
                         fallback: s.fallback, unmounted: !s.mounted)
                }
            } else if let s = device.rocketStorage, s.initialized {
                card(title: "Board Storage",
                     subtitle: "\(s.flightCount) flight\(s.flightCount == 1 ? "" : "s")",
                     used: s.usedBytes, reserved: s.reservedBytes, free: s.freeBytes,
                     total: s.totalBytes,
                     autoEvicted: s.autoEvicted)
            }

            // #1271: OUTSIDE the `initialized` gate above, deliberately. This
            // says a past flight's data was lost, which is independent of
            // whether the log surface is up right now — and if the log failed
            // to initialise, the whole card disappears, which is exactly the
            // state in which the operator most needs to be told.
            if let s = device.rocketStorage, s.blindLaunch {
                blindLaunchAdvisory()
            }
        }
    }

    // #1271: a launch was lost to a phone-IO blind window. An advisory line,
    // NOT a go/no-go input: the vehicle is fine, a past dataset is missing —
    // and per the house rule a new status line sits below the state, it never
    // recolors the state banner.
    //
    // We deliberately do NOT locally clear `blindLaunch` on tap. If the write
    // failed, echoing success here would hide it — the exact silence this
    // feature exists to remove. The next storage frame (~3 s) is the
    // confirmation, and the out computer refuses the clear outright if a
    // further loss landed after the frame this tap was based on.
    @ViewBuilder
    private func blindLaunchAdvisory() -> some View {
        HStack(alignment: .top, spacing: 8) {
            Image(systemName: "exclamationmark.triangle")
                .foregroundColor(.orange)
            VStack(alignment: .leading, spacing: 2) {
                Text("A launch was not recorded")
                    .font(.subheadline).fontWeight(.medium)
                Text(TransferLaunchRisk.missedLaunchText(armNeedsConsent: device.armNeedsConsent))
                    .font(.caption).foregroundColor(.secondary)
                Button("Acknowledge") {
                    device.sendRawCommand(73)
                }
                .font(.caption)
                .padding(.top, 2)
            }
            Spacer()
        }
        .padding(12)
    }

    private func card(title: String, subtitle: String,
                      used: Int, reserved: Int, free: Int, total: Int,
                      autoEvicted: Bool = false,
                      fallback: Bool = false, unmounted: Bool = false) -> some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Text(title).font(.headline)
                Spacer()
                Text(subtitle).font(.caption)
                    .foregroundColor(fallback || unmounted ? .orange : .secondary)
            }
            // The base station sets flags bit0 when its filesystem query
            // succeeded. It had been decoded and never once read, so an
            // unmounted volume drew a normal-looking bar out of whatever
            // total/used happened to be in the frame — numbers that mean
            // nothing. Nothing is being logged in this state.
            if unmounted {
                warning("Storage not mounted, so nothing is logged. "
                        + "Power-cycle the base station.")
            } else if fallback {
                // A reboot usually clears it, which is worth saying out loud
                // because the alternative is deciding not to fly.
                warning("External NAND not mounted. Logging to internal flash "
                        + "(~2 MB, not 512 MB). Power-cycle the base station before flying.")
            }
            // #1083: an unmounted volume reports all zeros, so the bar renders
            // empty and the legend reads "Free 0 B" — a precise description of
            // nothing, sitting under a warning that says nothing is being
            // logged. The card keeps its title, the "Not mounted" subtitle and
            // the warning; the numbers go away.
            if !unmounted {
                StorageSegmentBar(used: used, reserved: reserved, free: free, total: total)
                HStack(spacing: 14) {
                    legend(.orange, "Used", used)
                    if reserved > 0 { legend(Color(.systemGray2), "Reserved", reserved) }
                    legend(.green, "Free", free)
                    Spacer()
                }
            }
            // #315: rolling-buffer note. When the card fills, the OC auto-deletes
            // the oldest flight(s) at arm time to make room — surface it so the
            // operator knows data rolled off rather than being silently dropped.
            if autoEvicted {
                HStack(spacing: 5) {
                    Image(systemName: "arrow.triangle.2.circlepath")
                    Text("Auto-reclaimed oldest flight(s) this session")
                }
                .font(.caption2)
                .foregroundColor(.secondary)
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }

    private func warning(_ text: String) -> some View {
        Text(text)
            .font(.caption)
            .foregroundColor(.orange)
            .fixedSize(horizontal: false, vertical: true)
    }

    private func legend(_ color: Color, _ label: String, _ bytes: Int) -> some View {
        HStack(spacing: 5) {
            RoundedRectangle(cornerRadius: 2).fill(color).frame(width: 10, height: 10)
            Text("\(label) \(StorageBarView.fmt(bytes))")
                .font(.caption).foregroundColor(.secondary)
        }
    }

    static func fmt(_ bytes: Int) -> String {
        let f = ByteCountFormatter()
        f.allowedUnits = [.useMB, .useGB]
        f.countStyle = .binary
        return f.string(fromByteCount: Int64(bytes))
    }
}

struct StorageSegmentBar: View {
    let used: Int
    let reserved: Int
    let free: Int
    let total: Int

    var body: some View {
        GeometryReader { geo in
            let w = geo.size.width
            let t = CGFloat(max(total, 1))
            HStack(spacing: 0) {
                Color.orange.frame(width: w * CGFloat(used) / t)
                Color(.systemGray2).frame(width: w * CGFloat(reserved) / t)
                Color.green.frame(width: w * CGFloat(free) / t)
                Spacer(minLength: 0)
            }
        }
        .frame(height: 14)
        .clipShape(Capsule())
        .overlay(Capsule().stroke(Color(.systemGray4), lineWidth: 0.5))
    }
}

/// Stripped-down BatteryView used while the BS hasn't caught the rocket yet
/// (#95).  Hides the rocket row entirely (its values would be empty/cached)
/// and shows only the live BS battery row, so the operator still has a
/// useful battery indicator without the misleading rocket data.
struct BSOnlyBatteryView: View {
    let telemetry: TelemetryData

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("Battery")
                .font(.headline)

            HStack(spacing: 0) {
                Text("")
                    .frame(width: 70, alignment: .leading)
                Text("Charge").font(.caption).foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
                Text("Voltage").font(.caption).foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
                Text("Current").font(.caption).foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
            }

            BatteryRow(label: "Base Stn",
                       charge: telemetry.bsSocDisplay,
                       voltage: telemetry.bsVoltageDisplay,
                       current: telemetry.bsCurrentDisplay)
            if let pack = telemetry.packDisplay {   // #714
                Text(pack).font(.caption).foregroundColor(.secondary)
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

struct BatteryRow: View {
    let label: String
    let charge: String
    let voltage: String
    /// nil: no column for it.
    var current: String?

    var body: some View {
        HStack(spacing: 0) {
            Text(label)
                .font(.caption)
                .frame(width: 70, alignment: .leading)
            Text(charge)
                .font(.system(.caption, design: .monospaced))
                .frame(maxWidth: .infinity)
            Text(voltage)
                .font(.system(.caption, design: .monospaced))
                .frame(maxWidth: .infinity)
            if let current {
                Text(current)
                    .font(.system(.caption, design: .monospaced))
                    .frame(maxWidth: .infinity)
            }
        }
    }
}

struct GPSView: View {
    let telemetry: TelemetryData
    var compact: Bool = false
    /// The receiver the flight computer found ("u-blox", "mosaic-G5"), under
    /// the title: a V9 finds its receiver at boot, and this is how the pad
    /// sees which. nil shows nothing.
    var receiver: String? = nil

    var body: some View {
        if compact {
            VStack(alignment: .leading, spacing: 6) {
                HStack(spacing: 12) {
                    VStack(alignment: .leading, spacing: 0) {
                        Text("GPS")
                            .font(.headline)
                        if let receiver {
                            Text(receiver)
                                .font(.caption2)
                                .foregroundColor(.secondary)
                        }
                    }
                    Text(telemetry.coordinatesDisplay)
                        .font(.system(.caption, design: .monospaced))
                    Spacer()
                    Text("\(telemetry.num_sats) sats")
                        .font(.system(.caption, design: .monospaced))
                        .foregroundColor(.secondary)
                }
                // Before the first fix "0 sats" is the satellites in the fix,
                // not what the receiver hears: where the rocket says what it
                // tracks ("gt"), one line under the row says so.
                if let line = telemetry.gnssTrackingLine {
                    Text(line)
                        .font(.caption)
                        .foregroundColor(.secondary)
                        .fixedSize(horizontal: false, vertical: true)
                }
            }
            .padding()
            .frame(maxWidth: .infinity)
            .background(Color(.systemGray6))
            .cornerRadius(10)
        } else {
            VStack(alignment: .leading, spacing: 10) {
                Text("GPS")
                    .font(.headline)

                DataItem(label: "Coordinates", value: telemetry.coordinatesDisplay)

                HStack(spacing: 20) {
                    DataItem(label: "Satellites", value: "\(telemetry.num_sats)")
                    DataItem(label: "GDOP", value: telemetry.gdop.map { String(format: "%.1f", $0) } ?? "N/A")
                    if let receiver {
                        DataItem(label: "Receiver", value: receiver)
                    }
                }
                if let line = telemetry.gnssTrackingLine {
                    Text(line)
                        .font(.caption)
                        .foregroundColor(.secondary)
                        .fixedSize(horizontal: false, vertical: true)
                }
            }
            .padding()
            .frame(maxWidth: .infinity, alignment: .leading)
            .background(Color(.systemGray6))
            .cornerRadius(10)
        }
    }
}

struct PerformanceView: View {
    let telemetry: TelemetryData

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("Performance")
                .font(.headline)

            HStack(spacing: 20) {
                DataItem(label: "Max Altitude", value: telemetry.maxAltDisplay)
                DataItem(label: "Max Speed", value: telemetry.maxSpeedDisplay)
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

struct AltitudeView: View {
    let telemetry: TelemetryData

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("Altitude")
                .font(.headline)

            HStack(spacing: 20) {
                DataItem(label: "Pressure Alt", value: telemetry.pressureAltDisplay)
                DataItem(label: "Vert Rate", value: telemetry.altitudeRateDisplay)
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

struct IMUView: View {
    let telemetry: TelemetryData
    var isBaseStation: Bool = false
    // Board→rocket mounting orientation (direct rocket connection only).
    // Empty until the FC reports it; shown so the flyer can confirm the
    // auto-detected mounting before arming.
    var orientationName: String = ""
    var orientationMode: IMUOrientationMode = .unknown

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            HStack {
                Text("IMU")
                    .font(.headline)
                Spacer()
                if !orientationName.isEmpty {
                    Text("Nose: \(orientationName) (\(orientationMode.label))")
                        .font(.caption)
                        .foregroundColor(orientationMode == .autoExact ? .orange : .secondary)
                }
            }

            HStack(spacing: 0) {
                Text("")
                    .frame(width: 60, alignment: .leading)
                Text("X")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
                Text("Y")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
                Text("Z")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
            }

            IMURow(label: "Low-G", unit: "m/s\u{00B2}",
                   x: telemetry.low_g_x, y: telemetry.low_g_y, z: telemetry.low_g_z,
                   decimals: 2, isAcceleration: true)

            // High-G only available on direct rocket connection (not via LoRa)
            if !isBaseStation {
                IMURow(label: "High-G", unit: "m/s\u{00B2}",
                       x: telemetry.high_g_x, y: telemetry.high_g_y, z: telemetry.high_g_z,
                       decimals: 1, isAcceleration: true)
            }

            IMURow(label: "Gyro", unit: "\u{00B0}/s",
                   x: telemetry.gyro_x, y: telemetry.gyro_y, z: telemetry.gyro_z,
                   decimals: 1)
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

struct IMURow: View {
    let label: String
    let unit: String
    let x: Float?
    let y: Float?
    let z: Float?
    let decimals: Int
    // Acceleration rows convert to g in imperial; gyro (°/s) stays as-is.
    var isAcceleration: Bool = false
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    private var displayUnit: String {
        isAcceleration ? UnitFormatter.accelerationUnit(unitSystem) : unit
    }

    private func fmt(_ val: Float?) -> String {
        guard let v = val else { return "—" }
        let value = isAcceleration
            ? UnitFormatter.accelerationValue(Double(v), system: unitSystem)
            : Double(v)
        return String(format: "%.\(decimals)f", value)
    }

    var body: some View {
        HStack(spacing: 0) {
            VStack(alignment: .leading, spacing: 2) {
                Text(label)
                    .font(.caption)
                Text(displayUnit)
                    .font(.caption2)
                    .foregroundColor(.secondary)
            }
            .frame(width: 60, alignment: .leading)

            Text(fmt(x))
                .font(.system(.caption, design: .monospaced))
                .frame(maxWidth: .infinity)
            Text(fmt(y))
                .font(.system(.caption, design: .monospaced))
                .frame(maxWidth: .infinity)
            Text(fmt(z))
                .font(.system(.caption, design: .monospaced))
                .frame(maxWidth: .infinity)
        }
    }
}

struct DataRatesView: View {
    let telemetry: TelemetryData

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("Data Rates")
                .font(.headline)

            HStack(spacing: 20) {
                DataItem(label: "RX", value: telemetry.rx_kbs.map { String(format: "%.1f kB/s", $0) } ?? "N/A")
                DataItem(label: "Write", value: telemetry.wr_kbs.map { String(format: "%.1f kB/s", $0) } ?? "N/A")
            }

            HStack(spacing: 20) {
                DataItem(label: "Frames RX", value: "\(telemetry.frames_rx)")
                DataItem(label: "Frames Dropped", value: "\(telemetry.frames_drop)")
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

/// Flight-event flag chips: LAUNCH · BURNOUT · APOGEE · LANDED,
/// illuminating green as each event latches in the fs bitfield.  Born on
/// Android 2026-07-27; back-ported per docs/design-language.md.  The lit
/// green matches Android's (Material 800) so the two dashboards read alike.
/// No LOG chip on EITHER platform since 2026-07-30: the Status card directly
/// above already carries the Logging badge + active-file line, so it would be
/// pure duplication.  (This comment used to say Android still kept its LOG
/// chip; Android dropped it the same day this view landed —
/// `DashboardScreen.kt` "re-converged with iOS 2026-07-30", and
/// docs/design-language.md:58 settles it.)
struct FlightEventFlagsView: View {
    let telemetry: TelemetryData

    private static let litGreen = Color(red: 46 / 255, green: 125 / 255, blue: 50 / 255)

    private var chips: [(label: String, on: Bool)] {
        [("LAUNCH", telemetry.launch_flag),
         ("BURNOUT", telemetry.burnout_flag),
         ("APOGEE", telemetry.past_apogee),
         ("LANDED", telemetry.landed_flag)]
    }

    var body: some View {
        HStack(spacing: 6) {
            ForEach(chips, id: \.label) { chip in
                Text(chip.label)
                    .font(.caption.weight(.semibold))
                    .foregroundColor(chip.on ? .white : .secondary)
                    .padding(.horizontal, 8)
                    .padding(.vertical, 5)
                    .background(chip.on ? Self.litGreen : Color.gray.opacity(0.2))
                    .cornerRadius(6)
            }
            Spacer(minLength: 0)
        }
    }
}

/// The scan list: on the front page, behind the dashboard's Add and behind My
/// Devices' Add Device.
struct DevicePickerView: View {
    @ObservedObject var fleet: BLEFleet
    /// A device was tapped, and connects.
    var onPick: () -> Void = {}
    @EnvironmentObject private var rockets: RocketProfileStore

    var body: some View {
        VStack(alignment: .leading, spacing: 12) {
            Text("Available Devices")
                .font(.headline)

            if fleet.discoveredDevices.isEmpty && fleet.isScanning {
                HStack {
                    Spacer()
                    VStack(spacing: 8) {
                        ProgressView()
                        Text("Searching...")
                            .font(.caption)
                            .foregroundColor(.secondary)
                    }
                    Spacer()
                }
                .padding(.vertical, 20)
            } else if fleet.discoveredDevices.isEmpty {
                Text("No devices found. Tap Scan to search.")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .padding(.vertical, 10)
            }

            ForEach(fleet.discoveredDevices) { device in
                let alreadyConnected = fleet.devices.contains { $0.peripheral?.identifier == device.id }
                Button(action: {
                    if !alreadyConnected {
                        fleet.connect(to: device)
                        onPick()
                    }
                }) {
                    // Asked at each redraw: a record, or its rocket, can change
                    // while the list is up.
                    ScanRowView(name: device.name,
                                row: fleet.knownDevices.scanRow(name: device.name, rockets: rockets),
                                rssi: device.rssi, alreadyConnected: alreadyConnected)
                }
                .buttonStyle(PlainButtonStyle())
                .disabled(alreadyConnected)
            }

            // Virtual Rocket (2026-07-30): the no-hardware world, matching
            // Android's secondary-row placement in the design language.  A
            // scripted fleet through the real stack — READY idle, one flight
            // per Simulation-sheet launch.  Names the THING (a virtual
            // rocket); "Simulate" flies the real one.
            Button {
                fleet.startVirtualRocket()
                onPick()
            } label: {
                HStack {
                    Image(systemName: "sparkles")
                        .frame(minWidth: 36)
                        .accessibilityHidden(true)
                    Text(fleet.virtualRocketActive ? "Virtual Rocket connected"
                                                   : "Virtual Rocket")
                        .font(.subheadline)
                    Spacer()
                    if fleet.virtualRocketActive {
                        Image(systemName: "checkmark.circle.fill")
                            .foregroundColor(.green)
                            .accessibilityHidden(true)
                    }
                }
                .padding(.vertical, 8)
                .padding(.horizontal, 12)
                .frame(minHeight: 44)
                .background(Color(.systemGray5).opacity(0.6))
                .cornerRadius(10)
            }
            .buttonStyle(PlainButtonStyle())
            .disabled(fleet.virtualRocketActive)
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

extension KnownDeviceStore {
    /// What the scan list says of a device that advertises `name`.
    func scanRow(name: String, rockets: RocketProfileStore) -> BoardText.ScanRow {
        BoardText.scanRow(name: name, records: devices.map { rec in
            BoardText.ScanRecord(name: rec.name, type: rec.deviceType, family: rec.boardFamily,
                                 rocket: rockets.rocket(rockets.rocketOfBoard(rec.unitID))?.name)
        })
    }
}

/// One device in the scan list: what it is, and the rocket a flight computer
/// flies in when the app is sure which one it is.
struct ScanRowView: View {
    let name: String
    let row: BoardText.ScanRow
    let rssi: Int
    let alreadyConnected: Bool

    var body: some View {
        HStack {
            DeviceTypeIcon(kind: .init(row.type), symbolFont: .title2)
                .frame(minWidth: 36)
                .accessibilityHidden(true)

            VStack(alignment: .leading, spacing: 2) {
                Text(name)
                    .font(.body)
                    .fontWeight(.medium)
                Text(row.label)
                    .font(.caption)
                    .foregroundColor(.secondary)
                if let rocketLine = row.rocketLine {
                    Text(rocketLine)
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
            }

            Spacer()

            // BLE signal strength or connected badge
            if alreadyConnected {
                Image(systemName: "checkmark.circle.fill")
                    .foregroundColor(.green)
                    .accessibilityLabel("Connected")
            } else {
                BLESignalIndicator(rssi: rssi)
            }
        }
        .padding(.vertical, 8)
        .padding(.horizontal, 12)
        .background(alreadyConnected ? Color.green.opacity(0.1) : Color(.systemGray5))
        .cornerRadius(10)
    }
}

struct BLESignalIndicator: View {
    let rssi: Int

    // RSSI ranges: > -50 excellent, > -70 good, > -85 fair, < -85 weak
    var bars: Int {
        if rssi > -50 { return 4 }
        if rssi > -65 { return 3 }
        if rssi > -80 { return 2 }
        return 1
    }

    var body: some View {
        HStack(spacing: 2) {
            ForEach(0..<4) { i in
                RoundedRectangle(cornerRadius: 1)
                    .fill(i < bars ? Color.green : Color(.systemGray4))
                    .frame(width: 4, height: CGFloat(6 + i * 4))
            }
        }
        .accessibilityElement()
        .accessibilityLabel("Signal \(bars) of 4")
    }
}

struct FlightSummaryView: View {
    let telemetry: TelemetryData
    /// Roll, pitch and yaw are on the Details page.
    var showsAttitude = false

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("Flight").font(.headline)
            // Column headers
            HStack(spacing: 0) {
                Text("")
                    .frame(width: 70, alignment: .leading)
                Text("Current")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
                Text("Max")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .frame(maxWidth: .infinity)
            }

            HStack(spacing: 0) {
                Text("Altitude")
                    .font(.caption)
                    .frame(width: 70, alignment: .leading)
                Text(telemetry.pressureAltDisplay)
                    .font(.system(.caption, design: .monospaced))
                    .frame(maxWidth: .infinity)
                Text(telemetry.maxAltDisplay)
                    .font(.system(.caption, design: .monospaced))
                    .frame(maxWidth: .infinity)
            }

            HStack(spacing: 0) {
                Text("Speed")
                    .font(.caption)
                    .frame(width: 70, alignment: .leading)
                Text(telemetry.altitudeRateDisplay)
                    .font(.system(.caption, design: .monospaced))
                    .frame(maxWidth: .infinity)
                Text(telemetry.maxSpeedDisplay)
                    .font(.system(.caption, design: .monospaced))
                    .frame(maxWidth: .infinity)
            }

            if showsAttitude {
                Divider()

                // Attitude header row
                HStack(spacing: 0) {
                    Text("")
                        .frame(width: 70, alignment: .leading)
                    Text("Roll")
                        .font(.caption)
                        .foregroundColor(.secondary)
                        .frame(maxWidth: .infinity)
                    Text("Pitch")
                        .font(.caption)
                        .foregroundColor(.secondary)
                        .frame(maxWidth: .infinity)
                    Text("Yaw")
                        .font(.caption)
                        .foregroundColor(.secondary)
                        .frame(maxWidth: .infinity)
                }

                // Attitude values row
                HStack(spacing: 0) {
                    Text("Attitude")
                        .font(.caption)
                        .frame(width: 70, alignment: .leading)
                    Text(telemetry.rollDisplay)
                        .font(.system(.caption, design: .monospaced))
                        .frame(maxWidth: .infinity)
                    Text(telemetry.pitchDisplay)
                        .font(.system(.caption, design: .monospaced))
                        .frame(maxWidth: .infinity)
                    Text(telemetry.yawDisplay)
                        .font(.system(.caption, design: .monospaced))
                        .frame(maxWidth: .infinity)
                }
            } else {
                FlightEventFlagsView(telemetry: telemetry)
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

struct LoRaSignalView: View {
    let telemetry: TelemetryData

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("LoRa Signal")
                .font(.headline)

            HStack(spacing: 20) {
                DataItem(label: "RSSI", value: telemetry.rssiDisplay)
                DataItem(label: "SNR", value: telemetry.snrDisplay)
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

struct DataItem: View {
    let label: String
    let value: String

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            Text(label)
                .font(.caption)
                .foregroundColor(.secondary)
            Text(value)
                .font(.system(.body, design: .monospaced))
        }
    }
}

struct StatusBadge: View {
    let label: String
    let active: Bool

    var body: some View {
        HStack {
            Circle()
                .fill(active ? Color.green : Color.gray)
                .frame(width: 8, height: 8)
            Text(label)
                .font(.caption)
        }
        .padding(.horizontal, 12)
        .padding(.vertical, 6)
        .background(active ? Color.green.opacity(0.2) : Color(.systemGray5))
        .cornerRadius(8)
    }
}

// MARK: - Pyro Channels

struct PyroChannelsView: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject private var store: RocketProfileStore
    /// Base-station relay mode. The LoRa downlink carries no pyro_status, so
    /// the armed/fired bits simply do not exist on this path, and the BS sends
    /// no config_pyro — hence the caller supplies the trigger config and a
    /// tile tap opens the LoRa test instead of the (impossible) config sheet.
    var relayMode: Bool = false
    /// In place of "Pyro Channels", once the charges have had their chance.
    var title: String? = nil
    /// What that title means.
    var note: String? = nil
    /// What to know before anyone touches the rocket.
    var safing: String? = nil
    /// Trigger config source for relay mode; nil = read the device readback.
    var configProvider: ((Int) -> (enabled: Bool, mode: UInt8, value: Float))? = nil
    /// Relay mode: open the stand-back LoRa test for this channel.
    var onTest: ((Int) -> Void)? = nil
    /// Relay mode when the rocket's trigger settings are not known: the tiles
    /// say so instead of "Disabled" and this line says why. The stand-back
    /// test still works — it needs none.
    var unknownConfigNote: String? = nil

    /// A board that has none stored gives its rocket none, however often it is
    /// connected: they must be set there.
    static let unboundRelayPyroNote =
        "Trigger settings unknown. Connect to this rocket over Bluetooth once to load them, "
        + "or set them in its settings."

    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial
    @State private var showPyroSheet = false
    @State private var editingChannel: Int = 1
    @State private var contTestChannel: Int = 0   // 0 = none, 1 = CH1, 2 = CH2

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text(title ?? (relayMode ? "Pyro Channels (via LoRa)" : "Pyro Channels"))
                .font(.headline)
            if let note {
                Text(note).font(.footnote).foregroundColor(.secondary).fixedSize(horizontal: false, vertical: true)
            }
            if let safing {
                Text(safing)
                    .font(.subheadline.weight(.semibold))
                    .foregroundColor(TRColor.rowStop)
                    .fixedSize(horizontal: false, vertical: true)
            }

            // 2x2 grid for the 4 channels. The global "armed" bit (single
            // shared ARM FET) drives the cont badge visibility for every tile.
            VStack(spacing: 10) {
                HStack(spacing: 10) {
                    pyroTileForChannel(1)
                    pyroTileForChannel(2)
                }
                HStack(spacing: 10) {
                    pyroTileForChannel(3)
                    pyroTileForChannel(4)
                }
            }

            // #1231: one quiet line, only when the tiles are NOT showing what
            // the flight computer will fire on — or it holds nothing at all.
            // Never on a relay: those tiles are the app's own settings.
            if !relayMode, let note = pyroProvenanceNote {
                Text(note)
                    .font(.caption2)
                    .foregroundColor(.secondary)
            }
            // Not once the charges have had their chance (`title`): nobody
            // goes back to Bluetooth for a trigger then (owner, 2026-12-28).
            if relayMode, title == nil, let unknownConfigNote {
                Text(unknownConfigNote)
                    .font(.caption2)
                    .foregroundColor(.secondary)
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
        .sheet(isPresented: $showPyroSheet) {
            PyroConfigSheet(device: device, channel: editingChannel)
        }
    }

    /// The board's own, also once its link has dropped.
    private var config: RocketConfig? { device.rocketConfig ?? device.configBeforeDrop }

    /// #1231 provenance advisory.  nil = the tiles are the flight computer's
    /// own stored configuration, which needs no caption.
    private var pyroProvenanceNote: String? {
        guard let cfg = config else { return nil }
        switch cfg.pyroSource {
        case .flightComputer:
            // It is the rocket's channels that are set: a board in none has no
            // sheet for them.
            guard cfg.pyroStoredOnFlightComputer == false, store.rocketOfBoard(device.unitID) != nil else { return nil }
            return "Flight computer has no deployment settings. Set a channel to store them."
        case .outComputerCache:
            return device.telemetry.pwr_pin_on
                ? "Not confirmed by the flight computer."
                : "Flight computer is off. Showing the last settings it reported."
        case .unknown:
            return "Not confirmed by the flight computer."
        }
    }

    /// Pull the right enabled/mode/value for the channel from rocketConfig —
    /// or from the caller in relay mode, where the base station sends no
    /// config_pyro readback and every channel would otherwise read "Disabled".
    private func pyroChannelConfig(_ ch: Int) -> (enabled: Bool, mode: UInt8, value: Float) {
        if let provider = configProvider { return provider(ch) }
        guard let cfg = config else { return (false, 0, 0) }
        switch ch {
        case 1: return (cfg.pyro1Enabled, cfg.pyro1TriggerMode, cfg.pyro1TriggerValue)
        case 2: return (cfg.pyro2Enabled, cfg.pyro2TriggerMode, cfg.pyro2TriggerValue)
        case 3: return (cfg.pyro3Enabled, cfg.pyro3TriggerMode, cfg.pyro3TriggerValue)
        case 4: return (cfg.pyro4Enabled, cfg.pyro4TriggerMode, cfg.pyro4TriggerValue)
        default: return (false, 0, 0)
        }
    }

    private func pyroTileForChannel(_ ch: Int) -> some View {
        let cfg = pyroChannelConfig(ch)
        return pyroTile(
            channel: ch,
            enabled: cfg.enabled,
            // No ps bits exist on a relay link — the BS never populates them,
            // so armed/fired are structurally false there rather than "off".
            armed: relayMode ? false : device.telemetry.pyro_armed,
            // #297 fail-safe lives inside pyroContinuity: a non-live frame is
            // .noData, never a held-over green. Four-state so an untested
            // channel can't render as a measured open circuit.
            continuity: device.pyroContinuity(channel: ch),
            fired: relayMode ? false : device.telemetry.pyroFired(channel: ch),
            mode: cfg.mode,
            value: cfg.value)
    }

    func pyroTile(channel: Int, enabled: Bool, armed: Bool,
                  continuity: BLEDevice.PyroContinuity, fired: Bool,
                  mode: UInt8, value: Float) -> some View {
        VStack(alignment: .leading, spacing: 6) {
            // Tap to configure — or, on a relay link, to open the stand-back
            // LoRa test. Configuring is not possible there: cmd 34 would go to
            // the base station, which has no pyro config to set. Nor is it for
            // a board in no rocket: it is the rocket's channels that are set.
            Button {
                if relayMode {
                    onTest?(channel)
                } else {
                    editingChannel = channel
                    showPyroSheet = true
                }
            } label: {
                VStack(alignment: .leading, spacing: 6) {
                    HStack {
                        Text("CH \(channel)")
                            .font(.subheadline.weight(.bold))
                            .foregroundColor(.primary)
                        Spacer()
                        if fired {
                            Text("FIRED")
                                .font(.caption2.weight(.bold))
                                .foregroundColor(.white)
                                .padding(.horizontal, 6)
                                .padding(.vertical, 2)
                                .background(Color.orange)
                                .cornerRadius(4)
                        // Relay mode has no ARM bit to gate on, and the
                        // four-state badge says "NOT TESTED" for itself, so
                        // it is always shown there.
                        } else if relayMode || armed || contTestChannel == channel {
                            if device.contTestPending(channel: UInt8(channel)) {
                                HStack(spacing: 4) {
                                    ProgressView().controlSize(.mini)
                                    Text("TESTING")
                                        .font(.caption2.weight(.bold))
                                        .foregroundColor(.secondary)
                                }
                            } else {
                                PyroContinuityBadge(state: continuity)
                            }
                        }
                    }
                    Text((relayMode && unknownConfigNote != nil) || (device.droppedAt != nil && !relayMode && config == nil)
                         ? "Trigger unknown"
                         : (enabled ? triggerDescription(mode: mode, value: value) : "Disabled"))
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
            }
            .buttonStyle(.plain)
            .disabled(!relayMode && store.rocketOfBoard(device.unitID) == nil)

            // Test continuity button (only when not in flight, and only with
            // the FC rail up — the OC refuses cmd 35 rail-off, since a queued
            // test would deliver its ARM pulse at the next power-on — and not
            // while the rocket sends a file or nothing (`pyroPathBlock`). The
            // Settings twin shows the disabled state with a caption; this
            // compact tile just hides the button until then.)
            // Relay mode has no rail signal (pwr_pin_on never crosses LoRa) and
            // no armed/fired bits, so it gates on the relay path being live
            // instead; the rocket's own rail-off refusal is the backstop.
            let canTest = relayMode
                ? device.pyroCommandPathReady
                : (!armed && !fired && device.telemetry.state != "INFLIGHT"
                   && device.telemetry.pwr_pin_on && device.pyroPathBlock == nil)
            if canTest {
                Button {
                    device.sendPyroContTest(channel: UInt8(channel))
                    contTestChannel = channel
                    // Auto-hide result after the round trip (longer on relay).
                    let hide = relayMode ? BLEDevice.contTestPendingWindowRelay + 1 : 5
                    DispatchQueue.main.asyncAfter(deadline: .now() + hide) {
                        if contTestChannel == channel { contTestChannel = 0 }
                    }
                } label: {
                    Text("Test Continuity")
                        .font(.caption2)
                        .foregroundColor(.blue)
                }
                .buttonStyle(.plain)
                // Test-fire lives behind the tile tap in relay mode (opens the
                // slow-mo LoRa test); on a direct link it stays on the Pyro
                // settings screen only, off the dashboard tile.
            }
        }
        .padding(10)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray5))
        .cornerRadius(8)
    }

    /// An ascent channel (staging, air start) shows its own trigger
    /// ("1.25s after burnout"): it is not a deployment.
    func triggerDescription(mode: UInt8, value: Float) -> String {
        PyroTriggerRule.triggerDescription(mode: mode, value: value, unitSystem: unitSystem)
    }
}

/// Edits one pyro channel of the rocket the connected board is in. Nothing is
/// sent from here: the syncer sends the board what it is then owed.
struct PyroConfigSheet: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var syncer: ActiveRocketSyncer
    let channel: Int
    @Environment(\.dismiss) var dismiss
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    /// The rocket whose channel the fields hold; nil until they are loaded.
    @State private var rocketId: UUID?

    @State private var enabled: Bool = false
    // 0 = time after apogee, 1 = altitude on descent, 2 = time after launch,
    // 3 = time after burnout (PyroTriggerRule).
    @State private var triggerMode: Int = 0
    @State private var triggerValue: String = ""
    // Staging / air start: the channel's max tilt when it fires and max tilt
    // since launch, whole degrees, and its min height above the pad and min
    // climb rate, in the display unit.
    @State private var tiltText: String = ""
    @State private var tiltEverText: String = ""
    @State private var minHeightText: String = ""
    @State private var minClimbText: String = ""
    // Delay until: on or off, its predicted tilt, whole degrees, and its max
    // delay, seconds.
    @State private var untilOn: Bool = false
    @State private var untilTiltText: String = ""
    @State private var untilMaxText: String = ""
    // #1775: the trigger as it was loaded, so text left unchanged sends the
    // stored value rather than a re-parse of its rounded display.
    @State private var loadedMode: Int = 0
    @State private var loadedValue: Float = 0
    @State private var loadedText: String = ""
    @State private var loadedTilt: UInt8 = PyroTriggerRule.defaultMaxTiltDeg
    @State private var loadedTiltEver: UInt8 = PyroTriggerRule.defaultMaxTiltEverDeg
    @State private var loadedMinHeight: Float = PyroTriggerRule.defaultAscentMinHeightM
    @State private var loadedMinClimb: Float = PyroTriggerRule.defaultAscentMinClimbMps
    @State private var loadedMinHeightText: String = ""
    @State private var loadedMinClimbText: String = ""
    @State private var loadedUntilTilt: UInt8 = PyroTriggerRule.defaultUntilTiltDeg
    // The max delay the field's text stands for while unchanged: as loaded,
    // or where switching delay until on started it.
    @State private var loadedUntilMax: Float = PyroTriggerRule.defaultUntilMaxDelaySeconds
    @State private var loadedUntilMaxText: String = ""

    /// #1775: what Save would send for the value, nil when it cannot be sent.
    private var pendingValue: Float? {
        PyroTriggerRule.valueToSend(text: triggerValue, mode: UInt8(clamping: triggerMode),
                                    unitSystem: unitSystem, loadedText: loadedText,
                                    loadedMode: UInt8(clamping: loadedMode),
                                    loadedValue: loadedValue)
    }

    /// What Save would send for the max tilt when it fires, nil when it is
    /// not a number.
    private var pendingTilt: UInt8? {
        PyroTriggerRule.tiltToSend(text: tiltText)
    }

    /// What Save would send for the max tilt since launch, nil when it is not
    /// a number.
    private var pendingTiltEver: UInt8? {
        PyroTriggerRule.tiltToSend(text: tiltEverText)
    }

    /// What Save would send for the min height, meters, nil when it is not a
    /// number. Text left as loaded keeps the stored value.
    private var pendingMinHeight: Float? {
        PyroTriggerRule.minHeightToSend(text: minHeightText, unitSystem: unitSystem,
                                        loadedText: loadedMinHeightText, loadedValue: loadedMinHeight)
    }

    /// What Save would send for the min climb rate, m/s, by the height's rule.
    private var pendingMinClimb: Float? {
        PyroTriggerRule.minClimbToSend(text: minClimbText, unitSystem: unitSystem,
                                       loadedText: loadedMinClimbText, loadedValue: loadedMinClimb)
    }

    /// What Save would send for delay until's predicted tilt, nil when it is
    /// not a number.
    private var pendingUntilTilt: UInt8? {
        PyroTriggerRule.tiltToSend(text: untilTiltText)
    }

    /// What Save would send for delay until's max delay, seconds, nil when it
    /// is not a number. Text left as loaded keeps the stored value.
    private var pendingUntilMax: Float? {
        PyroTriggerRule.untilMaxDelayToSend(text: untilMaxText, loadedText: loadedUntilMaxText,
                                            loadedValue: loadedUntilMax)
    }

    /// Switched on, the max delay starts at the one held (10 s unless
    /// changed), or at the delay entered when that is later.
    private var untilOnBinding: Binding<Bool> {
        Binding(
            get: { untilOn },
            set: { newValue in
                untilOn = newValue
                guard newValue, let delay = pendingValue else { return }
                let held = pendingUntilMax ?? loadedUntilMax
                let start = PyroTriggerRule.untilMaxDelayStart(held, delay: delay)
                guard start != held else { return }
                loadedUntilMax = start
                loadedUntilMaxText = PyroTriggerRule.untilMaxDelayText(start)
                untilMaxText = loadedUntilMaxText
            })
    }

    private var isAscent: Bool { PyroTriggerRule.isAscent(UInt8(clamping: triggerMode)) }

    /// The rocket's four channels as saved, once the fields are loaded.
    private var savedChannels: [PyroChannelConfig]? {
        store.settings(of: rocketId).map { ActiveRocketSyncer.pyroChannels($0) }
    }

    /// #1775: another enabled channel of the rocket with a trigger the board
    /// refuses (a config saved before the check). Save sends all four, and the
    /// rocket refuses the whole frame, so that one must be set first.
    private var otherRefusedChannel: Int? {
        guard let saved = savedChannels else { return nil }
        return (1...4).first { ch in
            ch != channel && PyroTriggerRule.anyRefused([saved[ch - 1]])
        }
    }

    /// #1775: Save takes only a config the rocket accepts; it would refuse any
    /// other and keep the one it holds.
    private var canSave: Bool {
        if !isLoaded || otherRefusedChannel != nil { return false }
        guard enabled else { return true }
        guard let v = pendingValue else { return false }
        guard isAscent else {
            return PyroTriggerRule.accepts(mode: UInt8(clamping: triggerMode), value: v)
        }
        guard let tilt = pendingTilt, let ever = pendingTiltEver,
              let height = pendingMinHeight, let climb = pendingMinClimb else { return false }
        // Delay until's two fields are read only with it on.
        var untilTilt: UInt8 = 0
        var untilMax: Float = 0
        if untilOn {
            guard let t = pendingUntilTilt, let m = pendingUntilMax else { return false }
            untilTilt = t
            untilMax = m
        }
        return PyroTriggerRule.accepts(mode: UInt8(clamping: triggerMode), value: v,
                                       maxTiltDeg: tilt, maxTiltEverDeg: ever,
                                       minHeightM: height, minClimbMps: climb,
                                       untilOn: untilOn, untilTiltDeg: untilTilt, untilMaxDelayS: untilMax)
    }

    private var captionText: String {
        if let other = otherRefusedChannel {
            // Two such channels would each wait on the other here; Settings
            // edits all four before it sends.
            return "Channel \(other) holds a trigger the rocket refuses, so it would refuse this save "
                + "too. Set channel \(other) first, or all four in Settings."
        }
        let range = PyroTriggerRule.rangeText(mode: UInt8(clamping: triggerMode), unitSystem: unitSystem)
        return (enabled && pendingValue == nil) ? "Enter a number. " + range : range
    }

    /// The max tilt when it fires caption, red while it holds Save off.
    private var tiltCaptionOK: Bool {
        guard enabled else { return true }
        guard let tilt = pendingTilt else { return false }
        return PyroTriggerRule.acceptsTilt(tilt)
    }

    /// The max tilt since launch caption, red while it holds Save off. Its
    /// floor is the tilt when it fires as entered (1 while that is not a
    /// number).
    private var tiltEverCaptionOK: Bool {
        guard enabled else { return true }
        guard let ever = pendingTiltEver else { return false }
        return PyroTriggerRule.acceptsTiltEver(ever,
                                               whenItFires: pendingTilt ?? PyroTriggerRule.minTiltDegrees)
    }

    /// The min height caption, red while it holds Save off.
    private var minHeightCaptionOK: Bool {
        guard enabled else { return true }
        guard let height = pendingMinHeight else { return false }
        return PyroTriggerRule.acceptsMinHeight(height)
    }

    /// The min climb rate caption, red while it holds Save off.
    private var minClimbCaptionOK: Bool {
        guard enabled else { return true }
        guard let climb = pendingMinClimb else { return false }
        return PyroTriggerRule.acceptsMinClimb(climb)
    }

    /// The predicted tilt caption, red while it holds Save off. Its ceiling
    /// is the tilt when it fires as entered (45 while that is not a number).
    private var untilTiltCaptionOK: Bool {
        guard enabled, untilOn else { return true }
        guard let t = pendingUntilTilt else { return false }
        return PyroTriggerRule.acceptsUntilTilt(t, whenItFires: pendingTilt ?? PyroTriggerRule.maxTiltDegrees)
    }

    /// The max delay caption, red while it holds Save off. Its floor is the
    /// delay as entered (the stored delay while that is not a number, as
    /// `save` falls back).
    private var untilMaxCaptionOK: Bool {
        guard enabled, untilOn else { return true }
        guard let m = pendingUntilMax else { return false }
        return PyroTriggerRule.acceptsUntilMaxDelay(m, delay: pendingValue ?? loadedValue)
    }

    /// The fields hold the channel of the rocket the board is in.
    private var isLoaded: Bool {
        rocketId != nil && rocketId == store.rocketOfBoard(device.unitID)
    }

    var body: some View {
        NavigationView {
            Form {
                // Until the channels are matched they may still change to the
                // ones the board reports, and their limits with them.
                if isLoaded {
                    channelFields
                } else {
                    Text(syncer.waitingText(for: device)).foregroundColor(.secondary)
                }
            }
            .navigationTitle("Pyro Channel \(channel)")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Cancel") { dismiss() }
                }
                ToolbarItem(placement: .confirmationAction) {
                    Button("Save") { save(); dismiss() }
                        .disabled(!canSave)
                }
            }
            // Of two flight computers, the one whose channel is open is synced.
            .onAppear {
                device.fleet?.makeActive(device)
                loadOnceMatched()
            }
            .onChange(of: syncer.isPyroMatched(device)) { _ in loadOnceMatched() }
        }
    }

    private func loadOnceMatched() {
        guard !isLoaded, syncer.isPyroMatched(device) else { return }
        rocketId = store.rocketOfBoard(device.unitID)
        loadCurrent()
    }

    @ViewBuilder
    private var channelFields: some View {
        Toggle("Enabled", isOn: $enabled)

        Picker("Trigger", selection: $triggerMode) {
            Text("Time after apogee").tag(0)
            Text("Altitude on descent").tag(1)
            Text("Time after launch").tag(2)
            Text("Time after burnout").tag(3)
        }

        HStack {
            Text(PyroTriggerRule.isAltitude(UInt8(clamping: triggerMode))
                 ? "Altitude (\(UnitFormatter.altitudeUnit(unitSystem)))"
                 : "\(PyroTriggerRule.valueLabel(mode: UInt8(clamping: triggerMode), untilOn: untilOn)) (s)")
            Spacer()
            TextField("Value", text: $triggerValue)
                .keyboardType(.decimalPad)
                .multilineTextAlignment(.trailing)
                .frame(width: 100)
        }

        // Always present, so the Form's rows do not change while the
        // value field has focus; red while Save is held off.
        Text(captionText)
            .font(.caption)
            .foregroundColor(canSave ? .secondary : .red)

        // Staging / air start: the two tilt limits. These rows change
        // with the trigger picker only, never while a field is typed in.
        if isAscent {
            HStack {
                Text("Max tilt since launch (\u{00B0})")
                Spacer()
                TextField("\(PyroTriggerRule.defaultMaxTiltEverDeg)", text: $tiltEverText)
                    .keyboardType(.numberPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 100)
            }
            Text(PyroTriggerRule.tiltEverRangeText(whenItFires: pendingTilt))
                .font(.caption)
                .foregroundColor(tiltEverCaptionOK ? .secondary : .red)
            HStack {
                Text("Max tilt when it fires (\u{00B0})")
                Spacer()
                TextField("\(PyroTriggerRule.defaultMaxTiltDeg)", text: $tiltText)
                    .keyboardType(.numberPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 100)
            }
            Text(PyroTriggerRule.tiltRangeText)
                .font(.caption)
                .foregroundColor(tiltCaptionOK ? .secondary : .red)
            HStack {
                Text("Min height above pad (\(UnitFormatter.altitudeUnit(unitSystem)))")
                Spacer()
                TextField(PyroTriggerRule.minHeightText(PyroTriggerRule.defaultAscentMinHeightM,
                                                        unitSystem: unitSystem),
                          text: $minHeightText)
                    .keyboardType(.decimalPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 100)
            }
            Text(PyroTriggerRule.minHeightRangeText(unitSystem: unitSystem))
                .font(.caption)
                .foregroundColor(minHeightCaptionOK ? .secondary : .red)
            HStack {
                Text("Min climb rate (\(UnitFormatter.speedUnit(unitSystem)))")
                Spacer()
                TextField(PyroTriggerRule.minClimbText(PyroTriggerRule.defaultAscentMinClimbMps,
                                                       unitSystem: unitSystem),
                          text: $minClimbText)
                    .keyboardType(.decimalPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 100)
            }
            Text(PyroTriggerRule.minClimbRangeText(unitSystem: unitSystem))
                .font(.caption)
                .foregroundColor(minClimbCaptionOK ? .secondary : .red)
            // Delay until: its two rows change with the switch only.
            Toggle("Delay until predicted tilt", isOn: untilOnBinding)
            if untilOn {
                HStack {
                    Text("Predicted tilt (\u{00B0})")
                    Spacer()
                    TextField("\(PyroTriggerRule.defaultUntilTiltDeg)", text: $untilTiltText)
                        .keyboardType(.numberPad)
                        .multilineTextAlignment(.trailing)
                        .frame(width: 100)
                }
                // One row for the help and the range, as in Settings.
                VStack(alignment: .leading, spacing: 4) {
                    Text(PyroTriggerRule.untilTiltHelpText)
                        .foregroundColor(.secondary)
                    Text(PyroTriggerRule.untilTiltRangeText(whenItFires: pendingTilt))
                        .foregroundColor(untilTiltCaptionOK ? .secondary : .red)
                }
                .font(.caption)
                HStack {
                    Text("Max delay (s)")
                    Spacer()
                    TextField(PyroTriggerRule.untilMaxDelayText(PyroTriggerRule.defaultUntilMaxDelaySeconds),
                              text: $untilMaxText)
                        .keyboardType(.decimalPad)
                        .multilineTextAlignment(.trailing)
                        .frame(width: 100)
                }
                VStack(alignment: .leading, spacing: 4) {
                    Text(PyroTriggerRule.untilMaxDelayHelpText)
                        .foregroundColor(.secondary)
                    Text(PyroTriggerRule.untilMaxDelayRangeText(delay: pendingValue))
                        .foregroundColor(untilMaxCaptionOK ? .secondary : .red)
                }
                .font(.caption)
            }
            Text(PyroTriggerRule.ascentHelpText)
                .font(.caption)
                .foregroundColor(.secondary)
        }
    }

    private func loadCurrent() {
        guard let saved = savedChannels?[channel - 1] else { return }
        enabled = saved.enabled
        triggerMode = Int(saved.mode)
        loadedMode = triggerMode
        loadedValue = saved.value
        loadedText = formatTriggerValue(saved.value, mode: triggerMode)
        triggerValue = loadedText
        loadedTilt = saved.maxTiltDeg
        loadedTiltEver = saved.maxTiltEverDeg
        loadedMinHeight = saved.minHeightM
        loadedMinClimb = saved.minClimbMps
        untilOn = saved.untilOn
        loadedUntilTilt = saved.untilTiltDeg
        loadedUntilMax = saved.untilMaxDelayS
        tiltText = String(loadedTilt)
        tiltEverText = String(loadedTiltEver)
        loadedMinHeightText = PyroTriggerRule.minHeightText(loadedMinHeight, unitSystem: unitSystem)
        loadedMinClimbText = PyroTriggerRule.minClimbText(loadedMinClimb, unitSystem: unitSystem)
        minHeightText = loadedMinHeightText
        minClimbText = loadedMinClimbText
        untilTiltText = String(loadedUntilTilt)
        loadedUntilMaxText = PyroTriggerRule.untilMaxDelayText(loadedUntilMax)
        untilMaxText = loadedUntilMaxText
    }

    /// Time stays in seconds (two decimals for an ascent delay, as the rocket
    /// reads it back); altitude is stored in meters but shown/edited in the
    /// display unit.
    private func formatTriggerValue(_ v: Float, mode: Int) -> String {
        let m = UInt8(clamping: mode)
        if PyroTriggerRule.isAscent(m) { return String(format: "%.2f", v) }
        if !PyroTriggerRule.isAltitude(m) { return PyroTriggerRule.delayText(v) }
        return String(format: "%.0f", UnitFormatter.metersToDisplay(Double(v), system: unitSystem))
    }

    private func save() {
        // #1775: Save is disabled unless canSave; this guards a call that
        // bypasses the button.
        guard canSave, let rocketId, var channels = savedChannels else { return }
        let saved = channels[channel - 1]
        // A disabled channel's text that does not parse keeps its stored
        // value: it is never read, and never sent as 0. The same for a
        // disabled or a recovery channel's ascent limits, and for delay
        // until's two values with it off.
        channels[channel - 1] = (enabled: enabled, mode: UInt8(clamping: triggerMode),
                                 value: pendingValue ?? saved.value,
                                 maxTiltDeg: pendingTilt ?? saved.maxTiltDeg,
                                 maxTiltEverDeg: pendingTiltEver ?? saved.maxTiltEverDeg,
                                 minHeightM: pendingMinHeight ?? saved.minHeightM,
                                 minClimbMps: pendingMinClimb ?? saved.minClimbMps,
                                 untilOn: untilOn,
                                 untilTiltDeg: untilOn ? pendingUntilTilt ?? saved.untilTiltDeg : saved.untilTiltDeg,
                                 untilMaxDelayS: untilOn ? pendingUntilMax ?? saved.untilMaxDelayS
                                     : saved.untilMaxDelayS)
        // Saving states all four channels, so they become the rocket's own.
        store.edit(rocketId, own: [.pyro]) { $0.setPyroChannels(channels) }
    }
}

// MARK: - Controls

// MARK: - Recording

/// The camera, the rocket's own log and the base station's: what runs, and the
/// buttons for each.
struct RecordingCard: View {
    @ObservedObject var device: BLEDevice

    private var telemetry: TelemetryData { device.telemetry }
    private var relayed: Bool { device.isBaseStation }

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("Recording")
                .font(.headline)

            HStack(spacing: 20) {
                if device.features.camera {
                    StatusBadge(
                        label: "Camera",
                        active: telemetry.camera_recording
                    )
                }
                StatusBadge(
                    label: "Rocket Log",
                    active: telemetry.rocketLoggingActive
                )
                // Pre-#390 layout, restored by phone-test feedback: the BS
                // log badge + countdown live HERE with the other recording
                // state, not only on the detail screen — during a flight
                // the operator watches this card, and an imminent BS log
                // close is exactly what they need to catch.
                if relayed {
                    StatusBadge(
                        label: "Base Stn Log",
                        active: telemetry.bs_logging_active
                    )
                }
            }

            if !telemetry.active_file.isEmpty {
                Text("File: \(telemetry.active_file)")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }

            // BS silence-close countdown.  Only rendered when the base
            // station reports a remaining-seconds value, which the BS only
            // sends while bs_logging_active=true (see TR_BLE_To_APP.cpp).
            // Color tracks urgency: > 60 s green, 11..60 s orange, ≤ 10 s
            // red so the operator can spot an imminent close at a glance.
            if relayed,
               telemetry.bs_logging_active,
               let remaining = telemetry.bs_log_silence_remaining_s {
                let secs = Int(remaining)
                let color: Color = secs > 60 ? .green : (secs > 10 ? .orange : .red)
                HStack(spacing: 6) {
                    Image(systemName: "timer")
                        .foregroundColor(color)
                    Text("Auto-close in \(formatElapsed(seconds: secs))")
                        .font(.caption)
                        .foregroundColor(color)
                }
            }

            // Boards with a camera port only (AppFeatures.camera).
            if device.features.camera {
                Button(action: {
                    // #390: on a BS link, target the focused rocket explicitly
                    // (cmd 50 relay) with the desired state computed from ITS
                    // telemetry — the legacy BS camera toggle broadcast to every
                    // rocket in range and keyed its on/off decision off whichever
                    // rocket was heard last.
                    if relayed, let rid = device.focusRocketID {
                        let desired: UInt8 = telemetry.camera_recording ? 0 : 1
                        device.sendRelayCommand(targetRocketID: rid,
                                                innerCommand: 1,
                                                innerPayload: Data([desired]))
                    } else {
                        // Direct link: send the desired state too.  A bare toggle
                        // inverts whenever the app and the OC disagree about the
                        // current state (a "start" tap stopping the camera —
                        // bench 2026-08-16); firmware still accepts the bare form.
                        let desired: UInt8 = telemetry.camera_recording ? 0 : 1
                        device.sendRawCommand(1, payload: Data([desired]))
                    }
                }) {
                    HStack {
                        Image(systemName: telemetry.camera_recording ? "video.fill" : "video")
                        Text(telemetry.camera_recording ? "Stop Camera" : "Start Camera")
                    }
                    .frame(maxWidth: .infinity)
                    .padding()
                    .background(telemetry.camera_recording ? Color.red : Color.blue)
                    .foregroundColor(.white)
                    .cornerRadius(10)
                }
                // #1089: on a base-station link with nothing focused, a bare cmd 1
                // makes the BS recompute the target from its own guessed state and
                // broadcast the toggle to every rocket in range. Disable it, the
                // same guard the rocket-log button below already carries. Android
                // greys both.
                .disabled(relayed && device.focusRocketID == nil)
            }

            // Rocket flash recording and the BS CSV are separate controls
            // (phone-tested): the rocket starts NOT logging while the BS
            // auto-starts on first contact, so the old coupled cmd-23
            // toggle was always fighting one side's state.
            Button(action: {
                if relayed, let rid = device.focusRocketID {
                    // Same targeted-relay pattern as the camera button.
                    let desired: UInt8 = telemetry.rocketLoggingActive ? 0 : 1
                    device.sendRelayCommand(targetRocketID: rid,
                                            innerCommand: 23,
                                            innerPayload: Data([desired]))
                } else {
                    // Direct link: desired state, same reason as the camera
                    // button above.
                    let desired: UInt8 = telemetry.rocketLoggingActive ? 0 : 1
                    device.sendRawCommand(23, payload: Data([desired]))
                }
            }) {
                let active = telemetry.rocketLoggingActive
                HStack {
                    Image(systemName: active ? "stop.circle.fill" : "record.circle")
                    // Which of the two, also where the base station's has no
                    // button here (user, 2026-12-28).
                    Text(active ? "Stop Rocket Log" : "Start Rocket Log")
                }
                .frame(maxWidth: .infinity)
                .padding()
                .background(active ? Color.red : Color.orange)
                .foregroundColor(.white)
                .cornerRadius(10)
            }
            .disabled(relayed && device.focusRocketID == nil)

            // BS-only CSV logging (cmd 46) — never uplinks to the rocket.
            // Beside a rocket on its own link it is in the menu of the base
            // station's line (BaseLineView).
            if relayed {
                Button(action: {
                    device.sendSetBSLogging(!telemetry.bs_logging_active)
                }) {
                    let active = telemetry.bs_logging_active
                    HStack {
                        Image(systemName: active ? "stop.circle.fill" : "record.circle")
                        Text(active ? "Stop Base Stn Log" : "Start Base Stn Log")
                    }
                    .frame(maxWidth: .infinity)
                    .padding()
                    .background(active ? Color.red : Color.orange)
                    .foregroundColor(.white)
                    .cornerRadius(10)
                }
            }
        }
        .dashboardCard()
    }
}

struct TestingControlsView: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject private var store: RocketProfileStore
    @Binding var activeSheet: DashboardSheet?
    /// In the air, or with the flight computer off: nothing here can start.
    var isLocked = false
    @State private var showSimWarning = false

    // Sim config (shared with SimulationView via @AppStorage)
    @AppStorage("simMassGrams") private var massGrams: String = "500"
    @AppStorage("simThrustNewtons") private var thrustNewtons: String = "40"
    @AppStorage("simBurnTimeSeconds") private var burnTimeSeconds: String = "1.5"
    @AppStorage("simDescentRateMps") private var descentRateMps: String = "5.0"

    private var isOnPadState: Bool {
        if isLocked { return false }
        let s = device.telemetry.state
        return s == "READY" || s == "PRELAUNCH"
    }

    private var canLaunchSim: Bool {
        guard let m = Float(massGrams), m > 0,
              let t = Float(thrustNewtons), t > 0,
              let b = Float(burnTimeSeconds), b > 0,
              let d = Float(descentRateMps), d > 0 else { return false }
        return isOnPadState
            && !device.simLaunched
            && !device.groundTestActive
    }

    private var canStartGroundTest: Bool {
        return isOnPadState
            && !device.simLaunched
            && !device.groundTestActive
    }

    /// The base station hears no rocket while it scans, so not in the air.
    private var canScan: Bool { device.isConnected && !isLocked }

    /// A direct board's fin limits are its rocket's, so one in no rocket has
    /// no fin test.
    private var canStartServoTest: Bool {
        canStartGroundTest && (device.isBaseStation || store.rocketOfBoard(device.unitID) != nil)
    }

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("Testing")
                .font(.headline)

            VStack(spacing: 10) {
                // Flight Simulation button + settings gear
                HStack(spacing: 0) {
                    Button { showSimWarning = true } label: {
                        HStack {
                            Image(systemName: "airplane")
                            Text("Simulate")
                        }
                        .font(.system(.body, weight: .semibold))
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 14)
                    }
                    .disabled(!canLaunchSim)

                    Divider()
                        .frame(height: 30)
                        .background(Color.white.opacity(0.3))

                    Button {
                        activeSheet = .simulator(device)
                    } label: {
                        Image(systemName: "gearshape")
                            .font(.body)
                            .padding(.horizontal, 14)
                            .padding(.vertical, 14)
                    }
                }
                .foregroundColor(.white)
                .background(canLaunchSim ? Color.orange : Color.orange.opacity(0.4))
                .cornerRadius(10)

                // Ground Test button — direct links only (#390): the BS has
                // no dispatch for cmds 15/16, so on a relay link this was a
                // dead button that silently dropped the tap. It drives the
                // fins from live sensors, so only where there are fin servos
                // (AppFeatures.finControl).
                if !device.isBaseStation && device.features.finControl {
                    Button(action: toggleGroundTest) {
                        HStack {
                            Image(systemName: device.groundTestActive ? "stop.fill" : "gyroscope")
                            Text(device.groundTestActive ? "Stop Test" : "Ground Test")
                        }
                        .font(.system(.body, weight: .semibold))
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 14)
                        .foregroundColor(.white)
                        .background(device.groundTestActive ? Color.red : (canStartGroundTest ? Color.blue : Color.blue.opacity(0.4)))
                        .cornerRadius(10)
                    }
                    .disabled(!canStartGroundTest && !device.groundTestActive)
                }

                // GPS status hint when ground test is active but no attitude data
                if device.groundTestActive && device.telemetry.num_sats < 4 {
                    HStack(spacing: 6) {
                        ProgressView()
                            .scaleEffect(0.8)
                        Text("Waiting for a GPS fix (\(device.telemetry.satsNoFixText)). Ground test needs it for attitude.")
                            .font(.caption)
                            .foregroundColor(.orange)
                    }
                    .padding(.horizontal, 8)
                }

                // Servo Test button — fin boards only (AppFeatures.finControl).
                if device.features.finControl {
                    Button {
                        activeSheet = .servoTest(device)
                    } label: {
                        HStack {
                            Image(systemName: "slider.horizontal.3")
                            Text("Servo Test")
                        }
                        .font(.system(.body, weight: .semibold))
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 14)
                        .foregroundColor(.white)
                        .background(canStartServoTest ? Color.teal : Color.teal.opacity(0.4))
                        .cornerRadius(10)
                    }
                    .disabled(!canStartServoTest)
                }

                // Its banner is at the top of the page, out of sight from here.
                if let refusal = device.startRefusal {
                    Text(refusal.text)
                        .font(.caption)
                        .foregroundColor(.orange)
                }

                // #150: Frequency Scan (the #390 detail screen it briefly moved
                // to was cut).  BS-only: the scan runs on the base
                // station's radio; in hopping mode the firmware coordinates
                // a hop pause and pushes the channel mask to the rocket.
                if device.isBaseStation {
                    Button {
                        activeSheet = .frequencyScan(device)
                    } label: {
                        HStack {
                            Image(systemName: "waveform.badge.magnifyingglass")
                            Text("Frequency Scan")
                        }
                        .font(.system(.body, weight: .semibold))
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 14)
                        .foregroundColor(.white)
                        .background(canScan ? Color.purple : Color.purple.opacity(0.4))
                        .cornerRadius(10)
                    }
                    .disabled(!canScan)
                }
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
        // Sim pyros DRY-FIRE as of the 2026-07-30 firmware: channels
        // sequence and report, the squib rail never energizes.  The old
        // destructive "charges will fire" warning was the only protection
        // before the firmware gate existed.
        .alert("Simulated flight", isPresented: $showSimWarning) {
            Button("Launch") {
                launchSim()
            }
            Button("Cancel", role: .cancel) { }
        } message: {
            Text("The rocket flies on synthetic sensors. Pyro channels don't fire.")
        }
    }

    private func launchSim() {
        guard let massG = Float(massGrams),
              let thrustN = Float(thrustNewtons),
              let burnS = Float(burnTimeSeconds),
              let descentR = Float(descentRateMps) else { return }

        var payload = Data()
        var m = massG, t = thrustN, b = burnS, d = descentR
        payload.append(Data(bytes: &m, count: 4))
        payload.append(Data(bytes: &t, count: 4))
        payload.append(Data(bytes: &b, count: 4))
        payload.append(Data(bytes: &d, count: 4))

        device.sendTimeSync()  // Fresh phone time for unique sim filenames
        // #390: on a BS link, target the focused rocket (cmd 50) instead of
        // the legacy broadcast — a second powered rocket must not launch a
        // sim because its neighbor did.
        if device.isBaseStation, let rid = device.focusRocketID {
            device.sendRelayCommand(targetRocketID: rid, innerCommand: 5,
                                    innerPayload: payload)
            DispatchQueue.main.asyncAfter(deadline: .now() + 0.3) {
                device.markSimLaunched()
                device.sendRelayCommand(targetRocketID: rid, innerCommand: 6)
            }
        } else {
            device.sendRawCommand(5, payload: payload)
            DispatchQueue.main.asyncAfter(deadline: .now() + 0.3) {
                device.markSimLaunched()
                device.sendCommand(6)
            }
        }
    }

    private func toggleGroundTest() {
        if device.groundTestActive {
            device.sendCommand(16)
            device.groundTestActive = false
        } else {
            device.sendCommand(15)
            device.groundTestActive = true
            device.clearStartRefusal()
        }
    }
}

// MARK: - Branded Toolbar

struct BrandedToolbar: ViewModifier {
    func body(content: Content) -> some View {
        content
            .toolbar {
                ToolbarItem(placement: .navigationBarTrailing) {
                    Image("Small Tinkerbug Robotics Logo Vertical")
                        .resizable()
                        .aspectRatio(contentMode: .fit)
                        .frame(height: 30)
                }
            }
    }
}

extension View {
    func brandedToolbar() -> some View {
        modifier(BrandedToolbar())
    }
}

// MARK: - Signal Strength Tile

struct SignalStrengthView: View {
    let telemetry: TelemetryData
    /// The rocket's newest frame over the radio, for the LoRa bar: `telemetry`
    /// itself through a base station, nil while none hears the rocket.
    let radio: TelemetryData?
    let bleRSSI: Int?
    /// The frames are a base station's.
    let isBaseStation: Bool
    /// Set while a base station is connected: the arrow, and the LoRa bar.
    var locationManager: LocationManager? = nil
    var rocketFix: LastValidRocketFix? = nil
    /// #390: true while the BS is live-tracking its focused rocket — the
    /// netid-drops line renders as info instead of a warning then.
    var trackingHealthy: Bool = false
    /// The base station's own network ID (0 before its identity readback),
    /// for the netid-drops line.
    var baseNetworkID: Int = 0
    /// When set (a direct link), the GNSS bar opens this rocket's GNSS page.
    var gnssDetail: BLEDevice? = nil
    /// The link dropped: the bars are of before. The arrow still points.
    var isLost = false
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial
    /// The app's network (onboarding / My Devices): which side the netid-drops
    /// line tells the user to move.
    @AppStorage("networkID") private var appNetworkID: Int = 0

    var body: some View {
        VStack(spacing: 8) {
            Text("Signal")
                .font(.headline)

            HStack(spacing: 30) {
                // Direction arrow (with a base station). Uses the latched
                // lastValidRocketFix (same source as MapView) rather than
                // telemetry.latitude — relay frames frequently arrive with
                // lat/lon = nil (#140), so reading the live frame left the
                // arrow blank on almost every render.
                if let locMgr = locationManager,
                   let fix = rocketFix,
                   let phoneLoc = locMgr.userLocation {

                    let dist = LocationManager.haversineDistance(
                        lat1: phoneLoc.latitude, lon1: phoneLoc.longitude,
                        lat2: fix.latitude, lon2: fix.longitude
                    )
                    let bear = LocationManager.bearing(
                        lat1: phoneLoc.latitude, lon1: phoneLoc.longitude,
                        lat2: fix.latitude, lon2: fix.longitude
                    )
                    let arrowAngle = bear - locMgr.heading

                    VStack(spacing: 6) {
                        Image(systemName: "location.north.fill")
                            .font(.system(size: 48))
                            .foregroundColor(.blue)
                            .rotationEffect(.degrees(arrowAngle))
                            .animation(.easeOut(duration: 0.3), value: arrowAngle)

                        if let phoneAlt = locMgr.userAltitude,
                           let rocketAlt = telemetry.gnss_alt ?? telemetry.pressure_alt {
                            let altDiff = Double(rocketAlt) - phoneAlt
                            Text("\(UnitFormatter.altitude(abs(altDiff), system: unitSystem)) \(altDiff >= 0 ? "Up" : "Down")")
                                .font(.system(.caption, design: .monospaced))
                                .foregroundColor(.primary)
                        }

                        Text("\(UnitFormatter.distance(dist, system: unitSystem)) Away")
                            .font(.system(.caption, design: .monospaced))
                            .foregroundColor(.primary)

                        Text("Rocket")
                            .font(.caption2)
                            .foregroundColor(.secondary)
                    }
                } else if let locMgr = locationManager {
                    // Say why the arrow is hidden instead of showing nothing.
                    // "phone" = app hasn't received a phone location yet (NOT a
                    // signal-quality problem); "rocket" = no GNSS fix latched yet.
                    VStack(spacing: 6) {
                        Image(systemName: "location.slash")
                            .font(.system(size: 44))
                            .foregroundColor(.secondary)
                        Text(locMgr.userLocation == nil ? "Getting phone\nlocation…" : "Waiting for\nrocket GNSS")
                            .font(.caption2)
                            .multilineTextAlignment(.center)
                            .foregroundColor(.secondary)
                    }
                }

                Group {
                    // LoRa RSSI (with a base station — continuous RX from rocket)
                    if locationManager != nil {
                        ThermometerIndicator(
                            fillFraction: loraFill,
                            fillColor: loraColor,
                            label: "LoRa",
                            valueText: loraText,
                            minWidthText: Self.loraMinWidthText(hopping: radio?.hop_channel != nil)
                        )
                    }

                    // GNSS Satellites: on a direct link, a tap opens the GNSS page
                    if let gnssDetail {
                        NavigationLink {
                            GnssStatusView(device: gnssDetail)
                        } label: {
                            gnssIndicator(opensDetail: true)
                        }
                        .buttonStyle(.plain)
                        .accessibilityHint("Opens the GNSS page")
                    } else {
                        gnssIndicator(opensDetail: false)
                    }

                    // BLE RSSI
                    ThermometerIndicator(
                        fillFraction: bleFill,
                        fillColor: bleColor,
                        label: "BLE",
                        valueText: bleText
                    )
                }
                .opacity(isLost ? 0.5 : 1)
            }

            // #150: network-id mismatch drops — the failure that used to be
            // a silent "Searching for rocket…".  Only rendered once the BS
            // reports a non-zero count.
            // #390: while the BS is successfully tracking its rocket, other-
            // network packets are expected traffic (a second BS/rocket pair
            // on its own network id at the same site), not a fault — render
            // as info. The loud warning stays for the diagnostic case the
            // counter exists for: drops while hearing NO rocket.
            // Words: NetworkCopy.dropLine, which names the ID heard ("nidh")
            // and which device to move.
            if isBaseStation,
               let line = NetworkCopy.dropLine(drops: telemetry.netid_drops,
                                               heard: telemetry.netid_heard,
                                               baseID: baseNetworkID,
                                               appID: appNetworkID,
                                               trackingHealthy: trackingHealthy) {
                if line.warn {
                    Label(line.text, systemImage: "exclamationmark.triangle.fill")
                        .font(.caption)
                        .foregroundColor(.orange)
                } else {
                    Label(line.text, systemImage: "info.circle")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
            }

            // "szd" — the sibling counter, and unlike nidd it has no benign
            // reading: these are OUR rocket's frames, unreadable because the
            // two ends were flashed from different builds.  Not gated on
            // trackingHealthy for that reason.  The base station has emitted
            // this since #570 and neither app decoded it, so the blackout it
            // exists to explain stayed silent (#838 item 4).
            if isBaseStation, let drops = telemetry.size_drops, drops > 0 {
                Label("Protocol mismatch: \(drops) packets dropped. Flash the rocket and base station from the same build.",
                      systemImage: "exclamationmark.triangle.fill")
                    .font(.caption)
                    .foregroundColor(.orange)
            }
        }
        .padding(.horizontal, 16)
        .padding(.vertical, 12)
        .frame(maxWidth: .infinity)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }

    // MARK: - LoRa RSSI mapping (-130 to -30 dBm)

    private var loraText: String {
        Self.loraValueText(rssi: radio?.rssi, hopChannel: radio?.hop_channel)
    }

    static func loraValueText(rssi: Float?, hopChannel: Int?) -> String {
        guard let rssi else { return "--" }
        // #150: while hopping, show the live channel index next to the
        // signal so the operator can see both ends walking the schedule.
        if let hopChannel {
            return String(format: "%.0f ch%d", rssi, hopChannel)
        }
        return String(format: "%.0f", rssi)
    }

    /// The narrowest the LoRa value may be drawn: a four-character RSSI
    /// ("-100") and, while hopping, a two-digit channel.  The channel changes
    /// with every hop and crosses 9 to 10 all the time, and the card's row is
    /// centred, so each extra digit shifted every bar sideways.  Held to this
    /// width, neither a channel going from 9 to 10 nor a reading going from
    /// -99 to -100 dBm moves anything.  Only a three-digit channel (past 99,
    /// at 125 kHz) heard at -100 dBm or below is wider, and widens it.  Android
    /// twin: loraMinWidthText in DashboardScreen.kt.
    static func loraMinWidthText(hopping: Bool) -> String {
        hopping ? "-888 ch88" : "-888"
    }

    private var loraFill: Double {
        guard let rssi = radio?.rssi else { return 0 }
        return max(0, min(1, (Double(rssi) + 130) / 100.0))
    }

    private var loraColor: Color {
        guard let rssi = radio?.rssi else { return .gray }
        if rssi > -70 { return .green }
        if rssi > -90 { return .yellow }
        if rssi > -110 { return .orange }
        return .red
    }

    // MARK: - GNSS Satellites (0 to 30)

    private func gnssIndicator(opensDetail: Bool) -> some View {
        ThermometerIndicator(
            fillFraction: gnssFill,
            fillColor: gnssColor,
            label: "GNSS",
            valueText: gnssText,
            opensDetail: opensDetail
        )
    }

    private var gnssText: String {
        return "\(telemetry.num_sats)"
    }

    private var gnssFill: Double {
        let sats = Double(telemetry.num_sats)
        return max(0, min(1, sats / 30.0))
    }

    private var gnssColor: Color {
        let sats = telemetry.num_sats
        if sats > 15 { return .blue }
        if sats >= 11 { return .green }
        if sats >= 6 { return .yellow }
        return .red
    }

    // MARK: - BLE RSSI mapping (-100 to -30 dBm)

    private var bleText: String {
        guard let rssi = bleRSSI else { return "--" }
        return "\(rssi)"
    }

    private var bleFill: Double {
        guard let rssi = bleRSSI else { return 0 }
        return max(0, min(1, (Double(rssi) + 100) / 70.0))
    }

    private var bleColor: Color {
        guard let rssi = bleRSSI else { return .gray }
        if rssi > -50 { return .green }
        if rssi > -65 { return .yellow }
        if rssi > -80 { return .orange }
        return .red
    }
}

struct ThermometerIndicator: View {
    let fillFraction: Double
    let fillColor: Color
    let label: String
    let valueText: String
    /// When set, the value is never drawn narrower than this text would be,
    /// so a value that gains a digit doesn't widen the column (and, the row
    /// being centred, move the bars beside it).
    var minWidthText: String? = nil
    /// A tap opens a page with more (the GNSS bar on a direct link): a small
    /// chevron beside the label says so.
    var opensDetail: Bool = false

    private let barWidth: CGFloat = 22
    private let barHeight: CGFloat = 100

    var body: some View {
        VStack(spacing: 6) {
            // Thermometer bar
            ZStack(alignment: .bottom) {
                // Outer track
                RoundedRectangle(cornerRadius: barWidth / 2)
                    .stroke(Color(.systemGray4), lineWidth: 1.5)
                    .frame(width: barWidth, height: barHeight)

                // Fill (from bottom)
                RoundedRectangle(cornerRadius: barWidth / 2)
                    .fill(fillColor)
                    .frame(
                        width: barWidth - 4,
                        height: max(0, (barHeight - 4) * CGFloat(fillFraction))
                    )
                    .padding(.bottom, 2)
            }
            .frame(width: barWidth, height: barHeight)

            // Value, over a hidden copy of minWidthText that holds the width
            ZStack {
                if let minWidthText {
                    Text(minWidthText)
                        .hidden()
                        .accessibilityHidden(true)
                }
                Text(valueText)
                    .foregroundColor(.primary)
            }
            .font(.system(.caption, design: .monospaced))

            // Label
            HStack(spacing: 2) {
                Text(label)
                if opensDetail {
                    Image(systemName: "chevron.right")
                        .imageScale(.small)
                        .accessibilityHidden(true)
                }
            }
            .font(.caption2)
            .foregroundColor(.secondary)
        }
    }
}

// MARK: - Preview

struct DashboardView_Previews: PreviewProvider {
    static var previews: some View {
        DashboardView()
    }
}
