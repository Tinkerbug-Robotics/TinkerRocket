//
//  RocketProfileView.swift
//  TinkerRocketApp
//
//  The Rockets list (docs/plans/rockets-and-devices.md, issue #132). Each
//  rocket opens its page (RocketDetailView): its settings and the boards in
//  it. Reached from the front page and from the dashboard's rocket button.
//
//  With a board connected directly it is only a picker (user, 2026-12-05):
//  the rockets, a check on the one the board flies in, tap one to fly it
//  there. The sync status and calibration prompts that used to sit on top
//  are on the board's Settings screen (RocketSyncSection), and Edit Rockets
//  opens this list for renaming, deleting and the rocket pages.
//

import SwiftUI

struct RocketProfileView: View {
    /// The connected device, if any: with a board connected directly the
    /// screen is the "which rocket does it fly in" picker.
    var device: BLEDevice?

    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var preflight: PreflightStore
    @EnvironmentObject var fleet: BLEFleet

    /// What the list's one alert is for.
    private enum Prompt {
        case add
        case rename(Rocket)
        /// #1043: deleting asks first.
        case delete(Rocket)
    }
    @State private var prompt: Prompt = .add
    @State private var prompting = false
    @State private var nameText = ""

    private var isConnectedRocket: Bool {
        guard let device else { return false }
        return device.isConnected && !device.isBaseStation
    }

    var body: some View {
        Group {
            if isConnectedRocket, let device {
                // By board: what is asked about one is not answered for the
                // next.
                RocketPicker(device: device).id(device.id)
            } else {
                rocketsList
            }
        }
        .navigationTitle(isConnectedRocket ? "Choose Rocket" : "Rockets")
    }

    // MARK: - The list (nothing connected directly)

    private var rocketsList: some View {
        List {
            Section(header: Text("Rockets"),
                    footer: Text(store.rockets.isEmpty
                                 ? "No rockets yet. Add one, or pick \u{201C}New rocket\u{201D} when setting up a new board."
                                 : "Each rocket keeps its settings, recovery numbers and checklists.")) {
                ForEach(store.rockets) { rocket in
                    rocketRow(rocket)
                }
                Button {
                    nameText = ""
                    ask(.add)
                } label: {
                    Label("Add Rocket", systemImage: "plus")
                }
            }
        }
        // #1262: this MUST hang off the List, not off a row: a presentation on
        // a row dies when the swipe closes and re-renders it.
        .alert(title, isPresented: $prompting) {
            Button("Cancel", role: .cancel) {}
            switch prompt {
            case .add:
                TextField("Name", text: $nameText)
                Button("Add") { store.addRocket(name: nameText) }
            case .rename(let rocket):
                TextField("Name", text: $nameText)
                Button("Save") { store.renameRocket(rocket.id, to: nameText) }
            case .delete(let rocket):
                Button("Delete", role: .destructive) { deleteRocket(rocket.id) }
            }
        } message: {
            switch prompt {
            case .add:
                Text("Name this airframe (e.g. \u{201C}Big Bertha\u{201D}).")
            case .rename:
                EmptyView()
            case .delete:
                Text("Deletes its settings and its checklists. Its boards become unassigned; "
                     + "nothing on them changes. This can't be undone.")
            }
        }
    }

    private func ask(_ what: Prompt) {
        prompt = what
        prompting = true
    }

    private var title: String {
        switch prompt {
        case .add: return "New Rocket"
        case .rename: return "Rename Rocket"
        case .delete(let rocket): return "Delete \u{201C}\(rocket.name)\u{201D}?"
        }
    }

    // MARK: - Rows

    private func rocketRow(_ rocket: Rocket) -> some View {
        let boards = store.boards(in: rocket.id)
        // Edit Rockets opens this list while a board is connected.
        let flying = boards.contains { fleet.connectedDevice(unitID: $0) != nil }
        return NavigationLink {
            RocketDetailView(rocketId: rocket.id)
        } label: {
            HStack(spacing: 12) {
                Image("RocketIcon")
                    .resizable().renderingMode(.template)
                    .aspectRatio(contentMode: .fit)
                    .frame(width: 26, height: 26)
                    .foregroundColor(flying ? .blue : .secondary)
                    .accessibilityHidden(true)
                VStack(alignment: .leading, spacing: 2) {
                    Text(rocket.name)
                    Text(fleet.knownDevices.boardNames(boards))
                        .font(.caption).foregroundColor(.secondary)
                    if flying {
                        Text("The connected board flies in this rocket")
                            .font(.caption).foregroundColor(.blue)
                    }
                }
            }
        }
        .swipeActions(edge: .trailing) {
            Button(role: .destructive) { ask(.delete(rocket)) } label: {
                Label("Delete", systemImage: "trash")
            }
        }
        .contextMenu {
            Button {
                nameText = rocket.name
                ask(.rename(rocket))
            } label: {
                Label("Rename", systemImage: "pencil")
            }
            Button { duplicateRocket(rocket.id) } label: {
                Label("Duplicate", systemImage: "plus.square.on.square")
            }
            Button(role: .destructive) { ask(.delete(rocket)) } label: {
                Label("Delete", systemImage: "trash")
            }
        }
    }

    /// A copy of a rocket takes a pre-flight checklist too (steps and order,
    /// no ticks): the copy is the same airframe to prep.  It is the copy's own
    /// until a board is put in it, which then gets it.
    private func duplicateRocket(_ id: UUID) {
        guard let copy = store.duplicateRocket(id) else { return }
        guard let list = preflight.listToDuplicate(of: id, boards: store.boards(in: id)) else { return }
        preflight.copyChecklist(from: list, to: ChecklistID(rocketId: copy.id))
    }

    /// Delete a rocket and its pre-flight checklists together: each is a
    /// board's in this rocket.
    private func deleteRocket(_ id: UUID) {
        store.deleteRocket(id)
        preflight.deleteChecklists(of: id)
    }
}

/// The picker, with a board connected directly: tap a rocket to fly the board
/// in it. It lives as long as the connection.
private struct RocketPicker: View {
    let device: BLEDevice

    @EnvironmentObject private var store: RocketProfileStore
    @EnvironmentObject private var fleet: BLEFleet
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    @Environment(\.dismiss) private var dismiss
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    /// What the picker's one alert asks before the board is moved.
    private enum Prompt {
        /// `text`: the move message it shows.
        case fly(Rocket, text: String)
        case newRocket
    }
    @State private var prompt: Prompt = .newRocket
    @State private var prompting = false
    @State private var newName = ""

    private var board: BoardToMove { BoardToMove(device) }

    var body: some View {
        let current = store.rocketOfBoard(device.unitID)
        // Which board it is comes about a second after it connects. Until then
        // there is none to put anywhere.
        let identified = !device.unitID.isEmpty
        List {
            Section(header: Text(identified ? "Fly \(board.name) in" : BoardText.identifying),
                    footer: Text("Its settings are in Settings once it is in a rocket.")) {
                Group {
                    ForEach(store.rockets) { rocket in
                        Button {
                            if rocket.id == current {
                                dismiss()
                            } else {
                                ask(.fly(rocket, text: moveText(.existing(rocket.id))))
                            }
                        } label: {
                            row(rocket, isCurrent: rocket.id == current)
                        }
                    }
                    Button {
                        newName = board.rocketName
                        ask(.newRocket)
                    } label: {
                        Label("New Rocket", systemImage: "plus")
                    }
                }
                .disabled(!identified)
                .opacity(identified ? 1 : 0.4)
            }
            Section {
                NavigationLink {
                    RocketProfileView(device: nil)
                } label: {
                    Label("Edit Rockets", systemImage: "pencil")
                }
            }
        }
        // The board it is moved with is the one that is synced.
        .onAppear { fleet.makeActive(device) }
        .alert(title, isPresented: $prompting) {
            switch prompt {
            case .fly(let rocket, _):
                Button("Cancel", role: .cancel) {}
                Button("Fly Here") {
                    guard holds else { return }
                    store.moveBoard(device.unitID, to: rocket.id)
                    dismiss()
                }
            case .newRocket:
                TextField("Name", text: $newName)
                Button("Cancel", role: .cancel) {}
                Button("Fly Here") {
                    RocketChoice.new.apply(unitID: device.unitID, newName: newName, store: store)
                    dismiss()
                }
                .disabled(!RocketChoice.new.isMade(newName: newName, store: store))
            }
        } message: {
            switch prompt {
            case .fly(_, let text): Text(text)
            case .newRocket: Text("Name the rocket \(board.name) flies in. \(moveText(.new))")
            }
        }
        // An alert on screen keeps its words. When they no longer hold (the
        // battery was pulled: not "now") it closes, to be asked again.
        .onChange(of: holds) { if !$0 { prompting = false } }
    }

    private func ask(_ what: Prompt) {
        prompt = what
        prompting = true
    }

    private var title: String {
        switch prompt {
        case .fly(let rocket, _): return BoardText.moveTitle(board: board.name, rocket: rocket.name)
        case .newRocket: return "New Rocket"
        }
    }

    private func moveText(_ choice: RocketChoice) -> String {
        choice.text(for: board, store: store, syncer: syncer, units: unitSystem) ?? ""
    }

    /// Whether the move would still do what the confirm says. A new rocket
    /// only reads, whenever that is.
    private var holds: Bool {
        guard case .fly(let rocket, let text) = prompt else { return true }
        return moveText(.existing(rocket.id)) == text
    }

    private func row(_ rocket: Rocket, isCurrent: Bool) -> some View {
        HStack(spacing: 12) {
            Image("RocketIcon")
                .resizable().renderingMode(.template)
                .aspectRatio(contentMode: .fit)
                .frame(width: 26, height: 26)
                .foregroundColor(isCurrent ? .blue : .secondary)
            VStack(alignment: .leading, spacing: 2) {
                Text(rocket.name).foregroundColor(.primary)
                Text(fleet.knownDevices.boardNames(store.boards(in: rocket.id)))
                    .font(.caption).foregroundColor(.secondary)
            }
            Spacer()
            if isCurrent {
                Image(systemName: "checkmark")
                    .font(.body.weight(.semibold))
                    .foregroundColor(.accentColor)
                    .accessibilityLabel("Flies in this rocket now")
            }
        }
        .contentShape(Rectangle())
    }
}

private extension KnownDeviceStore {
    /// The boards of a rocket, under its name.
    func boardNames(_ units: [String]) -> String {
        units.isEmpty ? "No boards" : units.map(boardName).joined(separator: ", ")
    }
}

/// The sync section for a board connected directly: its sync status, what was
/// read or sent, the calibration prompts, and the settings the app can't verify
/// with Send All beside them (UnverifiedSettingsRow: only then, and once the
/// board is matched). Send All is there after a write that failed, too.
/// At the top of the board's Settings screen (it used to sit on the Rockets
/// screen, which is now only the picker; Android's twin is RocketSyncSection
/// in SettingsScreen.kt).
struct RocketSyncSection: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var syncer: ActiveRocketSyncer

    var body: some View {
        // Without a link there is nothing to say.
        if device.isConnected { section }
    }

    private var section: some View {
        Section {
            SyncStatusRow(state: syncer.state(of: device))
            // The line above says that a person chooses which pyro settings stay.
            PyroQuestionLink(device: device)
            // The line above says that Send All writes the settings again.
            if syncer.isAttached(device), syncer.writeFailed, syncer.unreportedGroups.isEmpty {
                SendAllButton(send: syncer.sendAllSettings)
            }

            // The rest is about the board the syncer is attached to.
            if syncer.isAttached(device) {
                if !syncer.readGroups.isEmpty {
                    let rocket = store.rocket(store.rocketOfBoard(device.unitID))
                    advisory(ActiveRocketSyncer.readText(syncer.readGroups, first: syncer.isFirstRead,
                                                         rocket: rocket?.name ?? "the rocket"),
                             systemImage: "arrow.down.circle", color: .blue)
                }
                if !syncer.sentGroups.isEmpty {
                    advisory(ActiveRocketSyncer.sentText(syncer.sentGroups),
                             systemImage: "arrow.up.circle", color: .blue)
                }

                calAdvisoryView("magnetometer", advisory: syncer.magCalAdvisory) {
                    syncer.saveMagCalFromBoard()
                }
                calAdvisoryView("sensor", advisory: syncer.sensorCalAdvisory) {
                    syncer.saveSensorCalFromBoard()
                }

                if !syncer.unreportedGroups.isEmpty {
                    UnverifiedSettingsRow(groups: syncer.unreportedGroups,
                                          canSend: syncer.isMatched(device),
                                          send: syncer.sendAllSettings)
                }
            }
        }
    }

    @ViewBuilder
    private func calAdvisoryView(_ kind: String,
                                 advisory adv: ActiveRocketSyncer.CalAdvisory,
                                 onImport: @escaping () -> Void) -> some View {
        switch adv {
        case .none:
            EmptyView()
        case .missing:
            advisory("No \(kind) calibration saved. Run calibration in Settings.",
                     systemImage: "exclamationmark.triangle", color: .orange)
        case .rocketHasUnsavedCal:
            VStack(alignment: .leading, spacing: 6) {
                advisory("This board has an unsaved \(kind) calibration. Save it?",
                         systemImage: "square.and.arrow.down", color: .blue)
                Button("Save \(kind.capitalized) Calibration", action: onImport)
                    .buttonStyle(.bordered)
            }
        }
    }

    private func advisory(_ text: String, systemImage: String, color: Color) -> some View {
        Label(text, systemImage: systemImage)
            .font(.caption).foregroundColor(color)
    }
}

/// The settings the connected board doesn't report back, and Send All Settings
/// beside them: it appears only when it has a job (user, 2026-12-05: "can we
/// only have it appear when needed?"). Everywhere else the app and the board
/// already agree without it: the board is sent what its rocket owns and read
/// for the rest. What is left is a setting the app can't check, which only a
/// deliberate push makes true. Not before the board is matched (`canSend`): it
/// may still report them, and its own settings would be overwritten unread.
/// What it can't take at the moment is sent when it can.
struct UnverifiedSettingsRow: View {
    let groups: [String]
    let canSend: Bool
    let send: () -> Void

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            Label(ActiveRocketSyncer.unreportedText(groups), systemImage: "eye.slash")
                .font(.caption).foregroundColor(.secondary)
            if canSend { SendAllButton(send: send) }
        }
    }
}

private struct SendAllButton: View {
    let send: () -> Void

    var body: some View {
        Button("Send All Settings to Board", action: send)
            .buttonStyle(.bordered)
    }
}

/// One-line sync state, reused by the dashboard header.
struct SyncStatusRow: View {
    let state: ActiveRocketSyncer.SyncState

    var body: some View {
        if let text = state.text {
            Label(text, systemImage: look.icon)
                .font(.caption).foregroundColor(look.color)
        }
    }

    var look: (icon: String, color: Color) {
        switch state {
        case .idle, .reading, .otherBoard:
            return ("arrow.down.circle", .orange)
        case .needsRocket, .asksPyro:
            return ("questionmark.circle", .orange)
        case .waitingForPower(let groups):
            return ("power.circle", groups.isEmpty ? .secondary : .orange)
        case .waitingInFlight, .waitingForDownload:
            return ("clock", .orange)
        case .sending, .confirmingPyro:
            return ("arrow.triangle.2.circlepath", .secondary)
        case .synced:
            return ("checkmark.circle.fill", .green)
        case .failed:
            return ("xmark.circle.fill", .red)
        }
    }
}
