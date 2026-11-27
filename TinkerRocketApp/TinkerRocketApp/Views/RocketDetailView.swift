//
//  RocketDetailView.swift
//  TinkerRocketApp
//
//  A rocket's page: its own settings (name, notes, recovery, pre-flight
//  checklist) and the boards flown in it, each with its own settings, all
//  reachable with nothing connected. Design: docs/plans/rockets-and-devices.md.
//  Android twin: RocketScreens.kt.
//

import SwiftUI

// MARK: - Choosing a board's rocket

/// Which rocket a board goes in, as picked in the setup sheet or the
/// "which rocket" prompt.
enum RocketChoice: Hashable {
    case unchosen
    case new
    case existing(UUID)

    /// Put the board in the chosen rocket, creating it first for `.new`.
    /// Returns false when nothing was chosen.
    @discardableResult
    func apply(unitID: String, newName: String, store: RocketProfileStore) -> Bool {
        switch self {
        case .unchosen:
            return false
        case .new:
            let rocket = store.addRocket(name: newName)
            store.moveBoard(unitID, to: rocket.id)
        case .existing(let id):
            store.moveBoard(unitID, to: id)
        }
        return true
    }
}

/// The "Rocket" section: an existing rocket or a new one with a name.
struct RocketChoiceSection: View {
    @Binding var choice: RocketChoice
    @Binding var newName: String
    var footer: String = "The rocket this board flies in. Its settings for this board are read from the board now; you can move the board to another rocket later from the rocket's page."
    @EnvironmentObject var store: RocketProfileStore

    var body: some View {
        Section(header: Text("Rocket"), footer: Text(footer)) {
            Picker("Rocket", selection: $choice) {
                if !store.rockets.isEmpty {
                    Text("Choose…").tag(RocketChoice.unchosen)
                }
                ForEach(store.rockets) { r in
                    Text(r.name).tag(RocketChoice.existing(r.id))
                }
                Text("New rocket").tag(RocketChoice.new)
            }
            if choice == .new {
                TextField("New rocket name", text: $newName)
                    .autocapitalization(.words)
            }
        }
    }
}

/// For a connected, set-up board that is in no rocket (its rocket was
/// deleted, or it was set up before rockets with no profile): pick one.
struct WhichRocketSection: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject var store: RocketProfileStore
    @State private var choice: RocketChoice = .unchosen
    @State private var newName = ""

    var body: some View {
        Group {
            Section {
                Label("Which rocket is \(boardName) in?", systemImage: "questionmark.circle")
                    .font(.headline)
                Text("Nothing is read from or sent to this board until it is in a rocket.")
                    .font(.caption).foregroundColor(.secondary)
            }
            RocketChoiceSection(choice: $choice, newName: $newName)
            Section {
                Button("Use This Rocket") {
                    choice.apply(unitID: device.unitID, newName: newName, store: store)
                }
                .disabled(choice == .unchosen || (choice == .new && trimmedName.isEmpty))
            }
        }
        .onAppear {
            if newName.isEmpty { newName = boardName }
            if store.rockets.isEmpty { choice = .new }
        }
    }

    private var boardName: String {
        device.unitName.isEmpty ? "this board" : device.unitName
    }
    private var trimmedName: String { newName.trimmingCharacters(in: .whitespacesAndNewlines) }
}

// MARK: - Rocket page

struct RocketDetailView: View {
    let rocketId: UUID

    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var preflight: PreflightStore
    @EnvironmentObject var fleet: BLEFleet

    @State private var nameText = ""
    @State private var showAddBoard = false
    @State private var editing: BoardSettingsTarget?
    @State private var moveCandidate: String?
    @State private var removeCandidate: String?

    private var rocket: Rocket? { store.rocket(rocketId) }

    var body: some View {
        Form {
            if let rocket {
                Section("Rocket") {
                    TextField("Name", text: $nameText)
                        .autocapitalization(.words)
                        .onSubmit { store.renameRocket(rocketId, to: nameText) }
                    TextField("Notes", text: Binding(
                        get: { rocket.notes },
                        set: { v in store.updateRocket(rocketId) { $0.notes = v } }),
                              axis: .vertical)
                        .lineLimit(1...4)
                }

                boardsSection

                recoverySection(rocket)

                Section {
                    NavigationLink {
                        PreflightRocketConfigView(rocket: rocket)
                    } label: {
                        Label("Pre-flight Checklist", systemImage: "checklist")
                    }
                }
            } else {
                Text("This rocket was deleted.").foregroundColor(.secondary)
            }
        }
        .navigationTitle(rocket?.name ?? "Rocket")
        .onAppear { nameText = rocket?.name ?? "" }
        .onDisappear {
            if let r = rocket, nameText != r.name { store.renameRocket(rocketId, to: nameText) }
        }
        .sheet(isPresented: $showAddBoard) {
            AddBoardSheet(rocketId: rocketId)
                .environmentObject(fleet)
        }
        .sheet(item: $editing) { target in
            BoardSettingsHost(target: target)
                .environmentObject(fleet)
        }
        .confirmationDialog(moveTitle, isPresented: Binding(
            get: { moveCandidate != nil }, set: { if !$0 { moveCandidate = nil } }),
                            titleVisibility: .visible) {
            if let unit = moveCandidate {
                Button("Move Here") {
                    store.moveBoard(unit, to: rocketId)
                    moveCandidate = nil
                }
            }
            Button("Cancel", role: .cancel) { moveCandidate = nil }
        } message: {
            Text(moveMessage)
        }
        .confirmationDialog("Remove this board from the rocket?", isPresented: Binding(
            get: { removeCandidate != nil }, set: { if !$0 { removeCandidate = nil } }),
                            titleVisibility: .visible) {
            if let unit = removeCandidate {
                Button("Remove \(boardName(unit))", role: .destructive) {
                    store.removeBoard(unit, from: rocketId)
                    removeCandidate = nil
                }
            }
            Button("Cancel", role: .cancel) { removeCandidate = nil }
        } message: {
            Text("Its settings in this rocket are deleted. The board stays in My Devices.")
        }
    }

    // MARK: Boards

    @ViewBuilder
    private var boardsSection: some View {
        let boards = store.boardSettings(in: rocketId)
        Section(header: Text("Boards"),
                footer: Text("A board flies with its settings from the rocket it was last in. Tap a board to edit its settings in this rocket, connected or not.")) {
            ForEach(boards) { s in
                if let unit = s.lastUsedUnitID {
                    boardRow(s, unit: unit)
                }
            }
            if let start = store.startingSettings(of: rocketId) {
                Button {
                    editing = BoardSettingsTarget(settingsID: start.id, unitID: nil)
                } label: {
                    VStack(alignment: .leading, spacing: 2) {
                        Text("Starting settings").foregroundColor(.primary)
                        Text("Used for the first board you add to this rocket.")
                            .font(.caption).foregroundColor(.secondary)
                    }
                }
            }
            Button {
                showAddBoard = true
            } label: {
                Label("Add Board", systemImage: "plus")
            }
        }
    }

    private func boardRow(_ s: RocketProfile, unit: String) -> some View {
        let current = store.rocketOfBoard(unit)
        let here = current == rocketId
        let connected = fleet.connectedDevice(unitID: unit) != nil
        let queued = ConfigGroup.parse(s.pendingGroups).count
        return HStack(spacing: 12) {
            Button {
                editing = BoardSettingsTarget(settingsID: s.id, unitID: unit)
            } label: {
                HStack(spacing: 12) {
                    Image(systemName: "cpu")
                        .foregroundColor(here ? .blue : .secondary)
                    VStack(alignment: .leading, spacing: 2) {
                        HStack(spacing: 6) {
                            Text(boardName(unit)).foregroundColor(.primary)
                            if connected {
                                Circle().fill(Color.green).frame(width: 7, height: 7)
                            }
                        }
                        if here {
                            Text("Flying in this rocket").font(.caption).foregroundColor(.green)
                        } else if let other = store.rocket(current) {
                            Text("Now in \(other.name)").font(.caption).foregroundColor(.secondary)
                        } else {
                            Text("Not in a rocket").font(.caption).foregroundColor(.orange)
                        }
                        if queued > 0 {
                            Text("\(queued) change\(queued == 1 ? "" : "s") waiting to send")
                                .font(.caption).foregroundColor(.orange)
                        }
                    }
                    Spacer()
                }
                .contentShape(Rectangle())
            }
            .buttonStyle(.borderless)

            if !here {
                Button("Move Here") { moveCandidate = unit }
                    .buttonStyle(.bordered)
                    .font(.caption)
            }
        }
        .swipeActions(edge: .trailing) {
            Button(role: .destructive) { removeCandidate = unit } label: {
                Label("Remove", systemImage: "minus.circle")
            }
        }
    }

    private var moveTitle: String {
        guard let unit = moveCandidate else { return "" }
        return "Fly \(boardName(unit)) in \(rocket?.name ?? "this rocket")?"
    }

    private var moveMessage: String {
        guard let unit = moveCandidate else { return "" }
        let readBefore = store.settings(rocketId: rocketId, unitID: unit)?.boardReadAt != nil
        let connected = fleet.connectedDevice(unitID: unit) != nil
        if !readBefore {
            return "Its settings in this rocket are read from the board \(connected ? "now" : "when it next connects")."
        }
        return connected
            ? "This rocket's settings for it are sent to the board now, pyro channels included."
            : "This rocket's settings for it are sent to the board when it next connects, pyro channels included."
    }

    private func boardName(_ unit: String) -> String {
        if let rec = fleet.knownDevices.devices.first(where: { $0.unitID == unit }) {
            return rec.effectiveName
        }
        return "Board \(unit.suffix(4))"
    }

    // MARK: Recovery

    private func recoverySection(_ rocket: Rocket) -> some View {
        Section(header: Text("Recovery"),
                footer: Text(RecoveryFields.footer)) {
            RecoveryFields(rocket: rocket) { mutate in store.updateRocket(rocketId, mutate) }
        }
    }
}

/// A board's settings in a rocket, opened from the rocket page.
struct BoardSettingsTarget: Identifiable {
    let settingsID: UUID
    /// nil for the rocket's starting settings.
    let unitID: String?
    var id: UUID { settingsID }
}

/// Opens the settings screen live when that board is connected and flying in
/// this rocket, otherwise offline on a stand-in device that is never connected.
struct BoardSettingsHost: View {
    let target: BoardSettingsTarget
    @EnvironmentObject var fleet: BLEFleet
    @EnvironmentObject var store: RocketProfileStore
    /// A rocket-type name, so the screen lays out a flight computer's settings.
    @StateObject private var standIn = BLEDevice(peripheral: nil, name: "TR-R-Offline")

    var body: some View {
        if let unit = target.unitID, let live = fleet.connectedDevice(unitID: unit),
           store.activeId == target.settingsID {
            SettingsView(device: live)
        } else {
            SettingsView(device: standIn, settingsID: target.settingsID)
        }
    }
}

/// Add a set-up flight computer to a rocket. A board in no rocket starts
/// flying in this one; a board already in another rocket stays there until
/// it is moved here from the rocket page.
struct AddBoardSheet: View {
    let rocketId: UUID
    @EnvironmentObject var fleet: BLEFleet
    @EnvironmentObject var store: RocketProfileStore
    @Environment(\.dismiss) var dismiss

    var body: some View {
        NavigationStack {
            List {
                let candidates = fleet.knownDevices.devices.filter {
                    $0.provisioned && $0.deviceType == .rocket
                        && store.settings(rocketId: rocketId, unitID: $0.unitID) == nil
                }
                if candidates.isEmpty {
                    Text("Every set-up flight computer is already in this rocket. Connect a new board to set it up first.")
                        .foregroundColor(.secondary)
                }
                ForEach(candidates) { rec in
                    Button {
                        if store.rocketOfBoard(rec.unitID) == nil {
                            store.moveBoard(rec.unitID, to: rocketId)
                        } else {
                            store.addBoard(rec.unitID, to: rocketId)
                        }
                        dismiss()
                    } label: {
                        VStack(alignment: .leading, spacing: 2) {
                            Text(rec.effectiveName).foregroundColor(.primary)
                            if let other = store.rocket(store.rocketOfBoard(rec.unitID)) {
                                Text("Now in \(other.name)").font(.caption).foregroundColor(.secondary)
                            } else {
                                Text("Not in a rocket").font(.caption).foregroundColor(.secondary)
                            }
                        }
                    }
                }
            }
            .navigationTitle("Add Board")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) { Button("Cancel") { dismiss() } }
            }
        }
    }
}

/// A rocket's recovery inputs, in deploy order: the rocket page's Recovery
/// section and Drift Prediction's Rocket card (docs/plans/rockets-and-devices.md).
/// Rows only; the caller supplies the Section or card around them.
struct RecoveryFields: View {
    let rocket: Rocket
    /// Applies an edit to the rocket (the store, or a scratch copy).
    let update: ((inout Rocket) -> Void) -> Void

    static let footer = "For landing predictions; kept in the app. Before the drogue opens the rocket falls with Drag k (about 0.0005 for 54 to 65 mm; 0 = no drag)."

    var body: some View {
        field("Apogee", unit: "ft", value: rocket.apogeeAglFt, min: 1) { v in
            update { $0.apogeeAglFt = v }
        }
        Toggle("Drogue at Apogee", isOn: Binding(
            get: { rocket.drogueDeployAltAglFt == nil },
            set: { atApogee in
                update { r in
                    r.drogueDeployAltAglFt = atApogee ? nil : Self.lateDrogueStart(apogeeFt: r.apogeeAglFt)
                }
            }))
        if let d = rocket.drogueDeployAltAglFt {
            field("Drogue Deploy", unit: "ft", value: d, min: 0) { v in
                update { $0.drogueDeployAltAglFt = v }
            }
        }
        field("Drogue Rate", unit: "fps", value: rocket.drogueRateFps, min: 0.1) { v in
            update { $0.drogueRateFps = v }
        }
        field("Main Deploy", unit: "ft", value: rocket.mainDeployAltAglFt, min: 1) { v in
            update { $0.mainDeployAltAglFt = v }
        }
        field("Main Rate", unit: "fps", value: rocket.mainRateFps, min: 0.1) { v in
            update { $0.mainRateFps = v }
        }
        field("Drag k", unit: "1/m", value: rocket.ballisticDragK, min: 0) { v in
            update { $0.ballisticDragK = v }
        }
    }

    /// Where a drogue moved off apogee starts: half the apogee, to 100 ft.
    static func lateDrogueStart(apogeeFt: Double) -> Double {
        ((apogeeFt / 2) / 100).rounded() * 100
    }

    private func field(_ label: String, unit: String, value: Double, min: Double,
                       set: @escaping (Double) -> Void) -> some View {
        HStack {
            Text(label)
            Spacer()
            TextField(label, value: Binding(get: { value },
                                            set: { if $0 >= min { set($0) } }),
                      format: .number)
                .keyboardType(.decimalPad)
                .multilineTextAlignment(.trailing)
                .frame(maxWidth: 110)
            Text(unit).foregroundColor(.secondary).font(.caption)
        }
    }
}
