//
//  RocketDetailView.swift
//  TinkerRocketApp
//
//  A rocket's page: its name, notes, settings, recovery and pre-flight
//  checklist, and the boards that fly in it, all reachable with nothing
//  connected. Design: docs/plans/rockets-and-devices.md. Android twin:
//  RocketScreens.kt.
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

extension BoardMove {
    /// The move in a sentence, for the prompts that put a board in a rocket.
    var text: String {
        if sends.isEmpty { return "The board's settings, pyro channels included, are read into the rocket." }
        let sent = "The rocket's settings are sent to the board: \(ConfigGroup.names(ConfigGroup.ordered(sends)))."
        return reads.isEmpty ? sent : sent + " Anything not set on the rocket is read from the board."
    }
}

/// The "Rocket" section: an existing rocket or a new one with a name.
struct RocketChoiceSection: View {
    @Binding var choice: RocketChoice
    @Binding var newName: String
    /// The board's family, which says what the choice sends to it.
    let family: BoardFamily?
    @EnvironmentObject var store: RocketProfileStore

    /// A new rocket has no settings yet: it only reads.
    private var move: BoardMove {
        guard case .existing(let id) = choice else { return BoardMove(owned: [], family: family) }
        return BoardMove(owned: store.owned(by: id), family: family)
    }

    var body: some View {
        Section(header: Text("Rocket"), footer: Text("The rocket this board flies in. \(move.text)")) {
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
/// deleted, or the app took the board out of it): pick one.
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
            RocketChoiceSection(choice: $choice, newName: $newName, family: device.boardFamily)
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
    @State private var showSettings = false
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

                Section {
                    Button {
                        showSettings = true
                    } label: {
                        Label("Rocket Settings", systemImage: "gearshape")
                    }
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
        .sheet(isPresented: $showSettings) {
            RocketSettingsHost(rocketId: rocketId)
                .environmentObject(fleet)
        }
        .confirmationDialog("Remove this board from the rocket?", isPresented: Binding(
            get: { removeCandidate != nil }, set: { if !$0 { removeCandidate = nil } }),
                            titleVisibility: .visible) {
            if let unit = removeCandidate {
                Button("Remove \(boardName(unit))", role: .destructive) {
                    store.unassignBoard(unit)
                    removeCandidate = nil
                }
            }
            Button("Cancel", role: .cancel) { removeCandidate = nil }
        } message: {
            Text("The board keeps the settings it has now, pyro channels included. No settings are read or sent "
                 + "until it is in a rocket again. \(rocket?.name ?? "The rocket") keeps its settings.")
        }
    }

    // MARK: Boards

    private var boardsSection: some View {
        Section(header: Text("Boards"),
                footer: Text("The boards that fly in this rocket. They have its settings.")) {
            ForEach(store.boards(in: rocketId), id: \.self) { boardRow($0) }
            Button {
                showAddBoard = true
            } label: {
                Label("Add Board", systemImage: "plus")
            }
        }
    }

    private func boardRow(_ unit: String) -> some View {
        let queued = store.owed(to: unit)
            .intersection(ConfigGroup.applying(to: fleet.knownDevices.device(for: unit)?.boardFamily)).count
        return HStack(spacing: 12) {
            Image(systemName: "cpu")
                .foregroundColor(.blue)
            VStack(alignment: .leading, spacing: 2) {
                HStack(spacing: 6) {
                    Text(boardName(unit)).foregroundColor(.primary)
                    if fleet.connectedDevice(unitID: unit) != nil {
                        Circle().fill(Color.green).frame(width: 7, height: 7)
                    }
                }
                if queued > 0 {
                    Text("\(queued) change\(queued == 1 ? "" : "s") queued")
                        .font(.caption).foregroundColor(.orange)
                }
            }
            Spacer()
        }
        .swipeActions(edge: .trailing) {
            Button(role: .destructive) { removeCandidate = unit } label: {
                Label("Remove", systemImage: "minus.circle")
            }
        }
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

/// A rocket's settings, opened from its page: the settings screen on a stand-in
/// device that is never connected, so it edits the rocket whatever is.
struct RocketSettingsHost: View {
    let rocketId: UUID
    /// A rocket-type name, so the screen lays out a flight computer's settings.
    @StateObject private var standIn = BLEDevice(peripheral: nil, name: "TR-R-Offline")

    var body: some View {
        SettingsView(device: standIn, rocketId: rocketId)
    }
}

/// Put a set-up flight computer in a rocket, out of the one it is in.
struct AddBoardSheet: View {
    let rocketId: UUID
    @EnvironmentObject var fleet: BLEFleet
    @EnvironmentObject var store: RocketProfileStore
    @Environment(\.dismiss) var dismiss
    @State private var candidate: KnownDevice?

    var body: some View {
        NavigationStack {
            List {
                let candidates = fleet.knownDevices.devices.filter {
                    $0.provisioned && $0.deviceType == .rocket && store.rocketOfBoard($0.unitID) != rocketId
                }
                if candidates.isEmpty {
                    Text("Every flight computer in My Devices is already in this rocket. Set up a new board to add it.")
                        .foregroundColor(.secondary)
                }
                ForEach(candidates) { rec in
                    Button {
                        candidate = rec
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
            .confirmationDialog(
                "Fly \(candidate?.effectiveName ?? "this board") in \(store.rocket(rocketId)?.name ?? "this rocket")?",
                isPresented: Binding(get: { candidate != nil }, set: { if !$0 { candidate = nil } }),
                titleVisibility: .visible
            ) {
                if let rec = candidate {
                    Button("Move Here") {
                        store.moveBoard(rec.unitID, to: rocketId)
                        candidate = nil
                        dismiss()
                    }
                }
                Button("Cancel", role: .cancel) { candidate = nil }
            } message: {
                Text(BoardMove(owned: store.owned(by: rocketId), family: candidate?.boardFamily).text)
            }
        }
    }
}

/// A rocket's recovery inputs, in deploy order: the rocket page's Recovery
/// section and Drift Prediction's Rocket card (docs/plans/rockets-and-devices.md).
/// Rows only; the caller supplies the Section or card around them. The
/// drogue always opens at apogee.
struct RecoveryFields: View {
    let rocket: Rocket
    /// Applies an edit to the rocket (the store, or a scratch copy).
    let update: ((inout Rocket) -> Void) -> Void

    static let footer = "For landing predictions; kept in the app."

    var body: some View {
        RecoveryNumberField(label: "Apogee", unit: "ft", value: rocket.apogeeAglFt, min: 1) { v in
            update { $0.apogeeAglFt = v }
        }
        RecoveryNumberField(label: "Drogue Rate", unit: "fps", value: rocket.drogueRateFps, min: 0.1) { v in
            update { $0.drogueRateFps = v }
        }
        RecoveryNumberField(label: "Main Deploy", unit: "ft", value: rocket.mainDeployAltAglFt, min: 1) { v in
            update { $0.mainDeployAltAglFt = v }
        }
        RecoveryNumberField(label: "Main Rate", unit: "fps", value: rocket.mainRateFps, min: 0.1) { v in
            update { $0.mainRateFps = v }
        }
    }
}

/// One recovery number. The field keeps its own text while it has focus and
/// saves when focus leaves, like the app's other settings fields (#144), so
/// clearing it to type a new number saves nothing on the way. It used to save
/// on every keystroke: deleting "700" saved 70, then 7, and the emptied field
/// showed the saved 7 again before the new number could be typed. An empty
/// or too-small entry keeps the value saved before.
struct RecoveryNumberField: View {
    let label: String
    let unit: String
    let value: Double
    let min: Double
    let set: (Double) -> Void

    @State private var text = ""
    /// What the field last showed of the saved value: text still equal to it
    /// was not edited, so leaving the field saves nothing.
    @State private var shown = ""
    @FocusState private var focused: Bool

    var body: some View {
        HStack {
            Text(label)
            Spacer()
            TextField(label, text: $text)
                .keyboardType(.decimalPad)
                .multilineTextAlignment(.trailing)
                .frame(maxWidth: 110)
                .focused($focused)
            Text(unit).foregroundColor(.secondary).font(.caption)
        }
        .toolbar {
            // Only the field being edited adds the button, so the keyboard
            // gets one Done, not one per row (the decimal pad has no return).
            if focused {
                ToolbarItemGroup(placement: .keyboard) {
                    Spacer()
                    Button("Done") { focused = false }
                }
            }
        }
        .onAppear { show(value) }
        .onChange(of: value) { saved in
            if !focused { show(saved) }
        }
        .onChange(of: focused) { isFocused in
            if !isFocused { commit() }
        }
        // Leaving the page with the keyboard up still saves what was typed.
        .onDisappear { commit() }
    }

    private func show(_ v: Double) {
        shown = Self.format(v)
        text = shown
    }

    private func commit() {
        guard text != shown else { return }
        if let v = Self.valueToSave(text, min: min) {
            set(v)
            show(v)
        } else {
            show(value)
        }
    }

    static func format(_ v: Double) -> String {
        v.formatted(.number)
    }

    /// The number an entry saves, or nil to keep the saved value: an empty
    /// entry, one that isn't a number, or one below `min`.
    static func valueToSave(_ entry: String, min: Double) -> Double? {
        let trimmed = entry.trimmingCharacters(in: .whitespaces)
        guard !trimmed.isEmpty,
              let v = try? Double(trimmed, format: .number),
              v.isFinite, v >= min else { return nil }
        return v
    }
}
