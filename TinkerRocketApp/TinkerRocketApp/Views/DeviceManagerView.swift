//
//  DeviceManagerView.swift
//  TinkerRocketApp
//
//  "My Devices" — one place to see and manage every board and base station
//  that is set up, and any other board that is in a rocket: add and rename
//  them, pick the rocket a board flies in, fix board IDs, and keep the whole
//  fleet on the app's network ID (docs/plans/rockets-and-devices.md).
//  Reachable from the first screen, with nothing connected: edits queue in the
//  registry and are pushed automatically on that device's next connect.
//

import SwiftUI

struct DeviceManagerView: View {
    @ObservedObject var fleet: BLEFleet
    @ObservedObject var store: KnownDeviceStore
    @EnvironmentObject private var rockets: RocketProfileStore
    @Environment(\.dismiss) private var dismiss

    init(fleet: BLEFleet) {
        _fleet = ObservedObject(initialValue: fleet)
        _store = ObservedObject(initialValue: fleet.knownDevices)
    }

    // #150: network identity (app side; onboarding writes these).
    @AppStorage("networkName") private var networkName: String = ""
    @AppStorage("networkID") private var networkID: Int = 0

    @State private var addingDevice = false
    /// A device was picked behind Add Device, and connects.
    @State private var pickedDevice = false
    /// The device swiped to forget, and whether that is being asked. (Two, so
    /// the question keeps its words while it closes.)
    @State private var toForget: KnownDevice?
    @State private var askingToForget = false

    private var appNid: UInt8 { UInt8(clamping: networkID) }

    /// The devices listed here. Only the boards that have been set up
    /// (linked): a board the app merely heard report its identity is not one
    /// of yours until its setup sheet is saved
    /// (docs/plans/rockets-and-devices.md). But any that is in a rocket: here
    /// it can be taken out again.
    private var linked: [KnownDevice] {
        store.devices.filter { $0.provisioned || rockets.rocketOfBoard($0.unitID) != nil }
    }

    /// Listed devices whose target network ID differs from the app's: the
    /// ones the list marks, and the ones the Network page lists (NetworkView).
    private var mismatchedDevices: [KnownDevice] { linked.filter(isMismatched) }

    /// A board of another owner's is not marked: it is where its owner has it.
    private func isMismatched(_ rec: KnownDevice) -> Bool {
        networkID > 0 && rec.isOffNetwork(appNid) && !fleet.owners.isAnothers(rec.unitID)
    }

    var body: some View {
        List {
            networkSection
            Section(OwnerCopy.ownerCode) {
                NavigationLink(OwnerCopy.shareAccess) { ShareAccessView(fleet: fleet) }
            }
            devicesSection
        }
        .navigationTitle("My Devices")
        .navigationBarTitleDisplayMode(.inline)
        .sheet(isPresented: $addingDevice, onDismiss: {
            fleet.stopScanning()
            if pickedDevice { dismiss() }
        }) {
            AddDeviceSheet(fleet: fleet) {
                pickedDevice = true
                addingDevice = false
            }
        }
        // On the List: an alert on a row dies when the swipe closes (#1262).
        .alert(toForget?.forgetTitle ?? "", isPresented: $askingToForget) {
            Button("Cancel", role: .cancel) {}
            Button("Forget Device", role: .destructive) {
                if let toForget { store.forget(toForget.unitID, rockets: rockets) }
            }
        } message: {
            if let text = toForget?.forgetMessage(rockets: rockets) { Text(text) }
        }
    }

    // MARK: - Network

    /// The app's network, and the way to the page where it is changed
    /// (NetworkView). "Move all devices" is here too: this is where the list
    /// shows which ones differ.
    private var networkSection: some View {
        Section(header: Text("Network"), footer: Text(networkFooter)) {
            SideBySide { Text(NetworkCopy.rowName) } trailing: {
                Text(networkName.isEmpty ? NetworkCopy.notSet : networkName)
                    .foregroundColor(.secondary)
            }
            .accessibilityElement(children: .combine)
            SideBySide { Text(NetworkCopy.rowID) } trailing: {
                Text(networkID > 0 ? "\(networkID)" : NetworkCopy.notSet)
                    .foregroundColor(.secondary)
                    .font(.system(.body, design: .monospaced))
            }
            .accessibilityElement(children: .combine)
            NavigationLink {
                NetworkView(fleet: fleet)
            } label: {
                Label(NetworkCopy.changeNetwork, systemImage: "pencil")
            }

            if !mismatchedDevices.isEmpty {
                Button {
                    syncAllToAppNetwork()
                } label: {
                    Label(NetworkCopy.moveAll(appID: networkID),
                          systemImage: "arrow.triangle.2.circlepath")
                }
            }
        }
    }

    private func syncAllToAppNetwork() {
        guard networkID > 0 else { return }
        for rec in mismatchedDevices {
            store.setNetworkID(appNid, for: rec.unitID,
                               pusher: fleet.connectedDevice(unitID: rec.unitID))
        }
    }

    private var networkFooter: String {
        if !mismatchedDevices.isEmpty {
            return NetworkCopy.mismatchCount(mismatchedDevices.count)
        }
        return NetworkCopy.sameNetworkExplainer
            + " Edits to offline devices apply when they next connect."
    }

    // MARK: - Devices

    private var devicesSection: some View {
        Section(header: Text("Devices"),
                footer: Text("Connect to a board or base station and set it up to add it here.")) {
            if linked.isEmpty {
                Text("No devices yet.")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            ForEach(linked) { rec in
                NavigationLink {
                    KnownDeviceDetailView(unitID: rec.unitID, fleet: fleet)
                } label: {
                    deviceRow(rec)
                }
                .swipeActions(edge: .trailing) {
                    Button(role: .destructive) {
                        toForget = rec
                        askingToForget = true
                    } label: {
                        Label("Forget", systemImage: "trash")
                    }
                }
            }
            Button {
                fleet.startScanning()
                addingDevice = true
            } label: {
                Label("Add Device", systemImage: "plus")
            }
        }
    }

    private func deviceRow(_ rec: KnownDevice) -> some View {
        HStack(spacing: 12) {
            DeviceTypeIcon(kind: .init(rec.deviceType))
                .frame(minWidth: 32)
                .accessibilityHidden(true)

            VStack(alignment: .leading, spacing: 2) {
                SideBySide {
                    Text(rec.listName.isEmpty ? "Unnamed" : rec.listName)
                        .fontWeight(.medium)
                        .foregroundColor(rec.effectiveName.isEmpty ? .secondary : .primary)
                } trailing: {
                    networkLabel(rec)
                }
                let subtitle = Text(Self.subtitle(rec))
                    .font(.caption)
                    .foregroundColor(.secondary)
                if rec.hasPendingChanges {
                    SideBySide { subtitle } trailing: {
                        smallLabel("queued", systemImage: "clock")
                            .font(.caption2)
                            .foregroundColor(.blue)
                    }
                } else {
                    subtitle
                }
                if rec.deviceType == .rocket {
                    Text(BoardText.currentRocket(rocket: rockets.rocket(rockets.rocketOfBoard(rec.unitID))?.name))
                        .font(.caption)
                        .foregroundColor(.secondary)
                    // #1629: what this board's flight computer holds, as last read.
                    let cal = rec.calibration ?? BoardCalibration()
                    Text(cal.summary)
                        .font(.caption)
                        .foregroundColor(!cal.missing.isEmpty ? .orange
                                         : cal.fullyCalibrated ? .green : .secondary)
                }
                ForEach(Self.conflictBadges(store.rocketIDConflicts(for: rec.unitID)), id: \.text) { badge in
                    smallLabel(badge.text, systemImage: badge.severe
                               ? "exclamationmark.triangle.fill" : "clock.arrow.2.circlepath")
                        .font(.caption2.weight(badge.severe ? .semibold : .regular))
                        .foregroundColor(badge.severe ? .red : .orange)
                }
            }
        }
        .padding(.vertical, 2)
    }

    /// Not a Label: in a List that keeps the icon column of the full-size rows,
    /// and the row's separator starts at its text.
    private func smallLabel(_ text: String, systemImage: String) -> some View {
        HStack(alignment: .firstTextBaseline, spacing: 4) {
            Image(systemName: systemImage)
                .accessibilityHidden(true)
            Text(text)
        }
    }

    private func networkLabel(_ rec: KnownDevice) -> some View {
        let connected = fleet.connectedDevice(unitID: rec.unitID) != nil
        let mismatch = isMismatched(rec)
        return HStack(spacing: 6) {
            if connected {
                Circle().fill(Color.green).frame(width: 8, height: 8)
                    .accessibilityElement()
                    .accessibilityLabel("Connected")
            }
            if mismatch {
                Image(systemName: "exclamationmark.triangle.fill")
                    .font(.caption)
                    .foregroundColor(.orange)
                    .accessibilityLabel("Different network ID")
            }
            Text("Network \(rec.effectiveNetworkID)")
                .font(.system(.caption, design: .monospaced))
                .foregroundColor(mismatch ? .orange : .secondary)
                // Too wide, it wraps: the number is never cut off.
                .fixedSize(horizontal: false, vertical: true)
        }
    }

    struct ConflictBadge: Equatable {
        let text: String
        /// Same board ID: the base station cannot tell the two apart and pyro
        /// testing is blocked.
        let severe: Bool
    }

    /// "Same Board ID as <name>", naming every board involved.
    static func conflictBadges(_ c: KnownDeviceStore.RocketIDConflicts) -> [ConflictBadge] {
        func names(_ recs: [KnownDevice]) -> String {
            recs.map { $0.listName.isEmpty ? $0.unitID : $0.listName }
                .joined(separator: ", ")
        }
        var out: [ConflictBadge] = []
        if !c.sameID.isEmpty {
            out.append(ConflictBadge(text: "Same Board ID as \(names(c.sameID))", severe: true))
        }
        return out
    }

    /// What it is, under its name.
    static func subtitle(_ rec: KnownDevice) -> String {
        switch rec.deviceType {
        case .rocket:
            return BoardText.boardLine(family: rec.boardFamily, boardID: rec.effectiveRocketID,
                                       hardwareID: rec.unitID)
        case .baseStation:
            return "Base Station · \(rec.unitID)"
        case .unknown:
            return "Unknown type · \(rec.unitID)"
        }
    }
}

/// Two things at the two ends of a row, or one below the other where one of
/// them would have to wrap.
struct SideBySide<Leading: View, Trailing: View>: View {
    @ViewBuilder let leading: Leading
    @ViewBuilder let trailing: Trailing

    var body: some View {
        ViewThatFits(in: .horizontal) {
            HStack(alignment: .firstTextBaseline) {
                leading.fixedSize()
                Spacer(minLength: 8)
                trailing.fixedSize()
            }
            VStack(alignment: .leading, spacing: 2) {
                leading
                trailing
            }
        }
    }
}

extension KnownDevice {
    /// Its name on every screen. Empty for a base station that has none.
    var listName: String {
        deviceType == .rocket ? BoardText.boardName(name: effectiveName, hardwareID: unitID) : effectiveName
    }

    /// The question before it is forgotten, from the list's swipe and from its
    /// page.
    var forgetTitle: String { "Forget \u{201C}\(listName.isEmpty ? unitID : listName)\u{201D}?" }

    /// nil: nothing but the device's record goes.
    func forgetMessage(rockets: RocketProfileStore) -> String? {
        guard deviceType == .rocket else { return nil }
        return BoardText.forgetMessage(rocket: rockets.rocket(rockets.rocketOfBoard(unitID))?.name)
    }
}

extension BLEDevice {
    /// A connected flight computer's name as My Devices shows it. Before it has
    /// said which board it is, the one its link shows.
    var boardName: String {
        guard !unitID.isEmpty else { return displayName }
        return fleet?.knownDevices.boardName(unitID) ?? BoardText.boardName(name: unitName, hardwareID: unitID)
    }
}

extension KnownDeviceStore {
    /// A flight computer's name on every screen, also of one it has no record
    /// of, or a record that doesn't say what it is (one an older version of the
    /// app kept).
    func boardName(_ unitID: String) -> String {
        BoardText.boardName(name: device(for: unitID)?.effectiveName ?? "", hardwareID: unitID)
    }

    /// What the boards of a rocket are, for the settings it has (AppFeatures).
    func families(_ boards: [String]) -> [BoardFamily?] { boards.map { device(for: $0)?.boardFamily } }

    /// What a board is yet to be sent, of the settings it has.
    func waiting(_ unitID: String, rockets: RocketProfileStore) -> Set<ConfigGroup> {
        rockets.owed(to: unitID).intersection(ConfigGroup.applying(to: device(for: unitID)?.boardFamily))
    }

    /// The same in words, for the board's line on its own page and on its
    /// rocket's. nil: nothing.
    func waitingToSend(_ unitID: String, rockets: RocketProfileStore) -> String? {
        let groups = waiting(unitID, rockets: rockets)
        guard !groups.isEmpty, let settings = rockets.settings(of: rockets.rocketOfBoard(unitID)) else { return nil }
        return BoardText.waitingToSend(groups, notSent: SettingsLimits.notSent(groups, settings))
    }

    /// What the boards of a rocket are yet to be sent, in lines
    /// (`BoardText.boardsWaiting`), in the order of the rocket's page.
    func boardsWaiting(in rocketId: UUID, rockets: RocketProfileStore) -> [String] {
        guard let settings = rockets.settings(of: rocketId) else { return [] }
        let owed = rockets.boards(in: rocketId).map {
            BoardText.Owed(board: boardName($0), groups: waiting($0, rockets: rockets))
        }
        let groups = owed.reduce(into: Set<ConfigGroup>()) { $0.formUnion($1.groups) }
        return BoardText.boardsWaiting(owed, notSent: SettingsLimits.notSent(groups, settings))
    }

    /// Forget a device, and take a board out of its rocket.
    func forget(_ unitID: String, rockets: RocketProfileStore) {
        forget(unitID)
        rockets.unassignBoard(unitID)
    }
}

// MARK: - Add Device

/// The scan list behind My Devices' Add Device. Nothing is connected here, so
/// it has the front page's Scan button, which also says when Bluetooth is off.
private struct AddDeviceSheet: View {
    @ObservedObject var fleet: BLEFleet
    /// A device was tapped: it connects, or its code is asked for.
    let onPick: () -> Void
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            ScrollView {
                VStack(spacing: 20) {
                    ScanControls(fleet: fleet)
                    DevicePickerView(fleet: fleet, onPick: onPick)
                }
                .padding()
            }
            .navigationTitle("Add Device")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Done") { dismiss() }
                }
            }
        }
    }
}

// MARK: - Detail / editor

struct KnownDeviceDetailView: View {
    let unitID: String
    /// Opened from Settings, which has the board's rocket and its network
    /// itself. No Forget there: the board is connected, and would be set up as
    /// new at once.
    let isInSettings: Bool
    @ObservedObject var fleet: BLEFleet
    @ObservedObject var store: KnownDeviceStore
    @Environment(\.dismiss) private var dismiss

    init(unitID: String, fleet: BLEFleet, isInSettings: Bool = false) {
        self.unitID = unitID
        self.isInSettings = isInSettings
        _fleet = ObservedObject(initialValue: fleet)
        _store = ObservedObject(initialValue: fleet.knownDevices)
    }

    @AppStorage("networkName") private var networkName: String = ""
    @AppStorage("networkID") private var networkID: Int = 0

    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial
    @EnvironmentObject private var rockets: RocketProfileStore
    @EnvironmentObject private var syncer: ActiveRocketSyncer

    /// What the page's one alert is for: what is named there, or asked before
    /// it is done.
    private enum Prompt {
        case rename
        case newRocket
        /// `text`: the move message it shows.
        case fly(UUID, text: String)
        /// The rocket picked is the one it is in.
        case alreadyIn
        case unassign
        case forget
    }
    @State private var prompt: Prompt = .rename
    @State private var prompting = false
    @State private var nameText = ""
    @State private var changingBoardID = false
    @State private var boardIDDraft = BoardIDDraft(current: 0, free: 1)

    /// The rocket this flight computer flies in, and the way to change it
    /// (docs/plans/rockets-and-devices.md).
    private func currentRocketSection(_ rec: KnownDevice) -> some View {
        let current = rockets.rocket(rockets.rocketOfBoard(unitID))
        return Section {
            rocketMenu(rec, current: current)
            if let current {
                NavigationLink("Open \(current.name)") { RocketDetailView(rocketId: current.id) }
            }
        } header: {
            Text("Current Rocket")
        } footer: {
            VStack(alignment: .leading, spacing: 6) {
                let last = rockets.rocket(rockets.lastRocket(of: unitID))?.name
                // It has no settings of its own to keep, nor any for a new
                // rocket.
                if current == nil, rockets.unassignReason(of: unitID) == .erased {
                    Text(BoardText.erased(rocket: last))
                } else {
                    Text(BoardText.rocketCaption(rocket: current?.name))
                    if let last { Text(BoardText.lastIn(rocket: last)) }
                }
                if let waiting = store.waitingToSend(unitID, rockets: rockets) {
                    Text(waiting).foregroundColor(.orange)
                }
            }
        }
    }

    /// Toggles, so that the current one has the menu's own check and a tap on
    /// it is heard, too.
    private func rocketMenu(_ rec: KnownDevice, current: Rocket?) -> some View {
        Menu {
            ForEach(rockets.rockets) { rocket in
                Toggle(rocket.name, isOn: Binding(
                    get: { rocket.id == current?.id },
                    set: { _ in
                        ask(rocket.id == current?.id
                            ? .alreadyIn : .fly(rocket.id, text: moveText(.existing(rocket.id), rec)))
                    }))
            }
            Toggle(BoardText.unassigned, isOn: Binding(
                get: { current == nil },
                set: { _ in if current != nil { ask(.unassign) } }))
            Divider()
            Button {
                nameText = board(rec).rocketName
                ask(.newRocket)
            } label: {
                Label("New Rocket", systemImage: "plus")
            }
        } label: {
            HStack {
                Text(current?.name ?? BoardText.unassigned)
                    .foregroundColor(current == nil ? .secondary : .primary)
                    .multilineTextAlignment(.leading)
                Spacer()
                Image(systemName: "chevron.up.chevron.down")
                    .font(.footnote)
                    .foregroundColor(.secondary)
            }
            // A menu is as high as its label, not as its row: the label takes
            // the row's own space above and below, for 44 points to tap.
            .padding(.vertical, 11)
            .frame(minHeight: 44)
            .contentShape(Rectangle())
        }
        .padding(.vertical, -11)
        .menuOrder(.fixed)
        .accessibilityLabel("Current Rocket")
        .accessibilityValue(current?.name ?? BoardText.unassigned)
    }

    private func board(_ rec: KnownDevice) -> BoardToMove { BoardToMove(rec, link: live) }

    private func ask(_ what: Prompt) {
        prompt = what
        prompting = true
    }

    private func title(_ rec: KnownDevice) -> String {
        let current = rockets.rocket(rockets.rocketOfBoard(unitID))?.name ?? ""
        switch prompt {
        case .rename: return "Rename Device"
        case .newRocket: return "New Rocket"
        case .fly(let id, _):
            return BoardText.moveTitle(board: rec.listName, rocket: rockets.rocket(id)?.name ?? "")
        case .alreadyIn: return BoardText.alreadyIn(board: rec.listName)
        case .unassign: return BoardText.unassignTitle(board: rec.listName, rocket: current)
        case .forget: return rec.forgetTitle
        }
    }

    private func message(_ rec: KnownDevice) -> String? {
        switch prompt {
        case .rename:
            return live != nil
                ? "The name is sent to the device now."
                : "The device is offline. The name applies at its next connect."
        case .newRocket:
            return "Name the rocket \(rec.listName) flies in. \(moveText(.new, rec))"
        case .fly(_, let text):
            return text
        case .alreadyIn:
            return nil
        case .unassign:
            return rockets.rocket(rockets.rocketOfBoard(unitID)).map { BoardText.unassignMessage(rocket: $0.name) }
        case .forget:
            return rec.forgetMessage(rockets: rockets)
        }
    }

    @ViewBuilder
    private func actions(_ rec: KnownDevice) -> some View {
        switch prompt {
        case .rename:
            TextField("Name (max 20 chars)", text: $nameText)
            Button("Cancel", role: .cancel) {}
            Button("Save") { store.setName(nameText, for: unitID, pusher: live) }
        case .newRocket:
            TextField("Name", text: $nameText)
            Button("Cancel", role: .cancel) {}
            Button("Fly Here") {
                RocketChoice.new.apply(unitID: unitID, newName: nameText, store: rockets)
            }
            .disabled(!RocketChoice.new.isMade(newName: nameText, store: rockets))
        case .fly(let id, _):
            Button("Cancel", role: .cancel) {}
            Button("Fly Here") { if holds(rec) { rockets.moveBoard(unitID, to: id) } }
        case .alreadyIn:
            Button("OK", role: .cancel) {}
        case .unassign:
            Button("Cancel", role: .cancel) {}
            Button("Unassign") { rockets.unassignBoard(unitID) }
        case .forget:
            Button("Cancel", role: .cancel) {}
            Button("Forget Device", role: .destructive) {
                store.forget(unitID, rockets: rockets)
                dismiss()
            }
        }
    }

    private func moveText(_ choice: RocketChoice, _ rec: KnownDevice) -> String {
        choice.text(for: board(rec), store: rockets, syncer: syncer, units: unitSystem) ?? ""
    }

    /// Whether the move would still do what the confirm says, as in the picker
    /// (RocketPicker).
    private func holds(_ rec: KnownDevice) -> Bool {
        guard case .fly(let id, let text) = prompt else { return true }
        return moveText(.existing(id), rec) == text
    }

    private func infoRow(_ label: String, _ text: String) -> some View {
        SideBySide { Text(label) } trailing: { Text(text).foregroundColor(.secondary) }
    }

    /// When the device last said something.
    private func timeRow(_ label: String, _ date: Date, connected: Bool) -> some View {
        SideBySide { Text(label) } trailing: {
            HStack {
                if connected {
                    Text("Now")
                } else {
                    Text(date, style: .relative)
                    Text("ago")
                }
            }
            .foregroundColor(.secondary)
        }
    }

    /// Live BLE handle when this device is currently connected — nil means
    /// edits queue for the next connect.
    private var live: BLEDevice? { fleet.connectedDevice(unitID: unitID) }

    var body: some View {
        Group {
            if let rec = store.device(for: unitID) {
                detail(rec)
            } else {
                // Forgotten while open — nothing left to show.
                Text("Device removed.")
                    .foregroundColor(.secondary)
            }
        }
        .navigationTitle(store.device(for: unitID)?.listName ?? "Device")
        .navigationBarTitleDisplayMode(.inline)
    }

    private func detail(_ rec: KnownDevice) -> some View {
        let connected = live != nil
        let mismatch = networkID > 0 && rec.isOffNetwork(appNid)

        return List {
            Section(footer: rec.pendingName != nil
                    ? Text("Rename to \u{201C}\(rec.pendingName!)\u{201D} queued for the next connect.")
                    : Text("")) {
                HStack(spacing: 12) {
                    DeviceTypeIcon(kind: .init(rec.deviceType))
                        .frame(minWidth: 32)
                        .accessibilityLabel(typeName(rec))
                    VStack(alignment: .leading, spacing: 2) {
                        Text(rec.listName.isEmpty ? "Unnamed" : rec.listName)
                            .font(.headline)
                            .foregroundColor(rec.effectiveName.isEmpty ? .secondary : .primary)
                        HStack(spacing: 6) {
                            Circle()
                                .fill(connected ? Color.green : Color(.systemGray4))
                                .frame(width: 8, height: 8)
                            Text(connected ? "Connected" : "Not connected")
                                .font(.caption)
                                .foregroundColor(.secondary)
                        }
                    }
                    Spacer()
                }
                Button {
                    nameText = rec.effectiveName
                    ask(.rename)
                } label: {
                    Label("Rename…", systemImage: "pencil")
                }
            }

            // Positively-identified flight computers only: a legacy-migrated
            // record is .unknown until its next readback and may really be a
            // base station, which has no board ID to edit and flies in nothing.
            if rec.deviceType == .rocket {
                boardIDSection(rec, connected: connected)
                if !isInSettings { currentRocketSection(rec) }
            }

            if !isInSettings { networkSection(rec, mismatch: mismatch, connected: connected) }

            Section(header: Text("Info")) {
                if rec.deviceType == .rocket { infoRow("Type", typeName(rec)) }
                SideBySide { Text("Hardware ID") } trailing: {
                    Text(rec.unitID)
                        .font(.system(.body, design: .monospaced))
                        .foregroundColor(.secondary)
                }
                if rec.deviceType == .rocket {
                    // #1629: the board's calibration, one row per sensor, and
                    // when it was read. A board never read says so rather
                    // than "not calibrated".
                    let cal = rec.calibration ?? BoardCalibration()
                    VStack(alignment: .leading, spacing: 2) {
                        infoRow("Magnetometer", BoardCalibration.rowText(cal.mag))
                        if let note = rockets.magCalNote(unitID, cal.mag) {
                            Text(note.text).font(.caption).foregroundColor(note.isElsewhere ? .orange : .secondary)
                        }
                    }
                    infoRow("Accelerometer", BoardCalibration.rowText(cal.accel))
                    infoRow("Gyro", BoardCalibration.rowText(cal.gyro))
                    infoRow("High-g alignment", BoardCalibration.highGRowText(cal.highGAligned))
                    if let read = cal.readAt { timeRow("Calibration read", read, connected: connected) }
                }
                if let seen = rec.lastSeen { timeRow("Last seen", seen, connected: connected) }
            }

            if rec.hasPendingChanges {
                Section(footer: Text("Queued changes are sent when this device next connects.")) {
                    Button {
                        store.clearPending(for: unitID)
                    } label: {
                        Label("Cancel queued changes", systemImage: "clock.badge.xmark")
                    }
                }
            }

            if !isInSettings {
                Section(footer: Text("Removes it from this app only. The device keeps its name and IDs and is set up as new at its next connect.")) {
                    Button(role: .destructive) {
                        ask(.forget)
                    } label: {
                        Label("Forget This Device", systemImage: "trash")
                    }
                }
            }
        }
        .sheet(isPresented: $changingBoardID) {
            BoardIDBox(draft: $boardIDDraft, board: rec.listName.isEmpty ? unitID : rec.listName, connected: connected,
                       others: store.boardIDs(networkID: rec.effectiveNetworkID, excluding: unitID)) { id in
                store.setRocketID(id, for: unitID, pusher: live)
            }
        }
        .alert(title(rec), isPresented: $prompting) {
            actions(rec)
        } message: {
            if let text = message(rec) { Text(text) }
        }
        // An alert on screen keeps its words.
        .onChange(of: holds(rec)) { if !$0 { prompting = false } }
    }

    /// In words what the icon shows.
    private func typeName(_ rec: KnownDevice) -> String {
        switch rec.deviceType {
        case .rocket: return BoardText.boardLabel(family: rec.boardFamily)
        case .baseStation: return "Base Station"
        case .unknown: return "Unknown type"
        }
    }

    private var appNid: UInt8 { UInt8(clamping: networkID) }

    private func boardIDSection(_ rec: KnownDevice, connected: Bool) -> some View {
        Section(header: Text(BoardIDText.title),
                footer: Text(connected ? BoardIDText.unique : "\(BoardIDText.unique) \(BoardIDText.later)")) {
            SideBySide {
                Text(BoardIDText.label(rec.effectiveRocketID, queued: rec.pendingRocketID != nil))
            } trailing: {
                Button(BoardIDText.change) {
                    boardIDDraft = BoardIDDraft(current: rec.effectiveRocketID,
                                                free: store.nextFreeRocketID(networkID: rec.effectiveNetworkID,
                                                                             excluding: unitID))
                    changingBoardID = true
                }
                .buttonStyle(.borderless)
            }
        }
    }

    private func networkSection(_ rec: KnownDevice, mismatch: Bool, connected: Bool) -> some View {
        Section(header: Text("Network"), footer: Text(networkSectionFooter(rec, mismatch: mismatch, connected: connected))) {
            SideBySide { Text(NetworkCopy.yourNetwork) } trailing: {
                HStack {
                    Text(networkName.isEmpty ? NetworkCopy.notSet : networkName)
                        .foregroundColor(.secondary)
                    Text("ID: \(networkID)")
                        .foregroundColor(.secondary)
                        .font(.system(.body, design: .monospaced))
                }
            }
            SideBySide { Text(NetworkCopy.thisDevice) } trailing: {
                HStack {
                    if mismatch {
                        Image(systemName: "exclamationmark.triangle.fill")
                            .foregroundColor(.orange)
                    }
                    Text("ID: \(rec.effectiveNetworkID)\(rec.pendingNetworkID != nil ? "  (queued)" : "")")
                        .foregroundColor(mismatch ? .orange : .secondary)
                        .font(.system(.body, design: .monospaced))
                }
            }
            if mismatch && networkID > 0 {
                Button("Set to \u{201C}\(networkName)\u{201D} (ID \(networkID))") {
                    store.setNetworkID(appNid, for: unitID, pusher: live)
                }
            }
        }
    }

    private func networkSectionFooter(_ rec: KnownDevice, mismatch: Bool, connected: Bool) -> String {
        if mismatch {
            return NetworkCopy.deviceMismatchWarning + (connected
                ? " Tap to sync it now."
                : " Syncing applies at its next connect.")
        }
        return NetworkCopy.sameNetworkExplainer
    }
}

// MARK: - The Board ID

/// The "Change…" box: a number, and Save. A sheet, not an alert: an alert's
/// words stay as they were when it opened, and these follow what is typed.
private struct BoardIDBox: View {
    @Binding var draft: BoardIDDraft
    let board: String
    let connected: Bool
    let others: [(id: UInt8, name: String)]
    let save: (UInt8) -> Void
    @Environment(\.dismiss) private var dismiss
    @FocusState private var typing: Bool

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    LabeledContent(board) {
                        TextField(BoardIDText.title, text: $draft.text)
                            .keyboardType(.numberPad)
                            .multilineTextAlignment(.trailing)
                            .focused($typing)
                    }
                } footer: {
                    VStack(alignment: .leading, spacing: 6) {
                        let caption = draft.caption(connected: connected)
                        Text(caption.text).foregroundColor(caption.refused ? .red : .secondary)
                        if let taken = draft.taken(by: others) {
                            Label(taken, systemImage: "exclamationmark.triangle.fill").foregroundColor(.orange)
                        }
                    }
                }
            }
            .navigationTitle(BoardIDText.title)
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) { Button("Cancel") { dismiss() } }
                ToolbarItem(placement: .confirmationAction) {
                    Button("Save") {
                        guard let id = draft.value else { return }
                        save(id)
                        dismiss()
                    }
                    .disabled(!draft.canSave)
                }
            }
        }
        .presentationDetents([.medium, .large])
        .onAppear { typing = true }
    }
}
