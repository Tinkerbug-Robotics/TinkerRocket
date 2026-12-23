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
    @Environment(\.dismiss) private var dismiss

    @State private var showingAdd = false
    @State private var newName = ""
    @State private var renamingId: UUID?
    @State private var renameText = ""
    // #1043: deleting asks first.
    @State private var pendingDeleteId: UUID?
    /// The picker: the rocket tapped, waiting for the confirm.
    @State private var pendingPickId: UUID?
    /// The picker: naming a new rocket to fly the board in.
    @State private var showingNewForBoard = false

    private var isConnectedRocket: Bool {
        guard let device else { return false }
        return device.isConnected && !device.isBaseStation
    }

    var body: some View {
        Group {
            if isConnectedRocket, let device {
                pickerList(device)
            } else {
                rocketsList
            }
        }
        .navigationTitle(isConnectedRocket ? "Choose Rocket" : "Rockets")
        // The board it is moved with is the one that is synced.
        .onAppear { if let device { fleet.makeActive(device) } }
        .alert("New Rocket", isPresented: $showingNewForBoard) {
            TextField("Name", text: $newName)
            Button("Cancel", role: .cancel) {}
            Button("Fly Here") {
                guard let device, !trimmedNewName.isEmpty else { return }
                RocketChoice.new.apply(unitID: device.unitID, newName: trimmedNewName, store: store)
                dismiss()
            }
        } message: {
            Text("Name the rocket \(boardName) flies in. Its settings are read from the board.")
        }
        .confirmationDialog(
            pickTitle,
            isPresented: Binding(get: { pendingPickId != nil },
                                 set: { if !$0 { pendingPickId = nil } }),
            titleVisibility: .visible
        ) {
            if let id = pendingPickId, let device {
                Button("Fly Here") {
                    store.moveBoard(device.unitID, to: id)
                    pendingPickId = nil
                    dismiss()
                }
            }
            Button("Cancel", role: .cancel) { pendingPickId = nil }
        } message: {
            Text(pickMessage)
        }
    }

    // MARK: - The picker (a board connected directly)

    private func pickerList(_ device: BLEDevice) -> some View {
        let current = store.rocketOfBoard(device.unitID)
        return List {
            Section(header: Text("Fly \(boardName) in"),
                    footer: Text("Calibration and its other settings are in Settings once it is in a rocket.")) {
                ForEach(store.rockets) { rocket in
                    Button {
                        if rocket.id == current { dismiss() } else { pendingPickId = rocket.id }
                    } label: {
                        pickRow(rocket, isCurrent: rocket.id == current)
                    }
                }
                Button {
                    newName = boardName
                    showingNewForBoard = true
                } label: {
                    Label("New Rocket", systemImage: "plus")
                }
            }
            Section {
                NavigationLink {
                    RocketProfileView(device: nil)
                } label: {
                    Label("Edit Rockets", systemImage: "pencil")
                }
            }
        }
    }

    private func pickRow(_ rocket: Rocket, isCurrent: Bool) -> some View {
        HStack(spacing: 12) {
            Image("RocketIcon")
                .resizable().renderingMode(.template)
                .aspectRatio(contentMode: .fit)
                .frame(width: 26, height: 26)
                .foregroundColor(isCurrent ? .blue : .secondary)
            VStack(alignment: .leading, spacing: 2) {
                Text(rocket.name).foregroundColor(.primary)
                Text(boardsLine(store.boards(in: rocket.id)))
                    .font(.caption).foregroundColor(.secondary).lineLimit(1)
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

    private var boardName: String {
        guard let device, !device.unitName.isEmpty else { return "this board" }
        return device.unitName
    }

    private var trimmedNewName: String {
        newName.trimmingCharacters(in: .whitespacesAndNewlines)
    }

    private var pickTitle: String {
        guard let id = pendingPickId else { return "" }
        return "Fly \(boardName) in \(store.rocket(id)?.name ?? "this rocket")?"
    }

    private var pickMessage: String {
        guard let id = pendingPickId, let device else { return "" }
        return BoardMove(owned: store.owned(by: id), family: device.boardFamily).text
    }

    // MARK: - The list (nothing connected directly)

    private var rocketsList: some View {
        List {
            Section(header: Text("Rockets"),
                    footer: Text(store.rockets.isEmpty
                                 ? "No rockets yet. Add one, or pick \u{201C}New rocket\u{201D} when setting up a new board."
                                 : "Each rocket keeps its settings, recovery numbers and checklist.")) {
                ForEach(store.rockets) { rocket in
                    rocketRow(rocket)
                }
                Button {
                    newName = ""
                    showingAdd = true
                } label: {
                    Label("Add Rocket", systemImage: "plus")
                }
            }
        }
        .alert("New Rocket", isPresented: $showingAdd) {
            TextField("Name", text: $newName)
            Button("Cancel", role: .cancel) {}
            Button("Add") { store.addRocket(name: newName) }
        } message: {
            Text("Name this airframe (e.g. \u{201C}Big Bertha\u{201D}).")
        }
        .alert("Rename Rocket", isPresented: Binding(
            get: { renamingId != nil },
            set: { if !$0 { renamingId = nil } })) {
            TextField("Name", text: $renameText)
            Button("Cancel", role: .cancel) { renamingId = nil }
            Button("Save") {
                if let id = renamingId { store.renameRocket(id, to: renameText) }
                renamingId = nil
            }
        }
        // #1262: this MUST hang off the List, not off a row: a presentation on
        // a row dies when the swipe closes and re-renders it.
        .confirmationDialog(
            "Delete this rocket?",
            isPresented: Binding(get: { pendingDeleteId != nil },
                                 set: { if !$0 { pendingDeleteId = nil } }),
            titleVisibility: .visible
        ) {
            if let id = pendingDeleteId, let doomed = store.rocket(id) {
                Button("Delete \(doomed.name)", role: .destructive) {
                    deleteRocket(id)
                    pendingDeleteId = nil
                }
            }
            Button("Cancel", role: .cancel) { pendingDeleteId = nil }
        } message: {
            Text("Deletes its settings and its checklist. Its boards become unassigned; "
                 + "nothing on them changes. This can't be undone.")
        }
    }

    // MARK: - Rows

    private func rocketRow(_ rocket: Rocket) -> some View {
        // Edit Rockets opens this list with no device, so the board flying
        // now is the fleet's direct link.
        let flying = store.activeRocket?.id == rocket.id
            && (fleet.directRocket?.isConnected ?? false)
        return NavigationLink {
            RocketDetailView(rocketId: rocket.id)
        } label: {
            HStack(spacing: 12) {
                Image("RocketIcon")
                    .resizable().renderingMode(.template)
                    .aspectRatio(contentMode: .fit)
                    .frame(width: 26, height: 26)
                    .foregroundColor(flying ? .blue : .secondary)
                VStack(alignment: .leading, spacing: 2) {
                    Text(rocket.name)
                        .foregroundColor(flying ? .blue : .primary)
                    Text(boardsLine(store.boards(in: rocket.id)))
                        .font(.caption).foregroundColor(.secondary).lineLimit(1)
                }
            }
        }
        .swipeActions(edge: .trailing) {
            Button(role: .destructive) { pendingDeleteId = rocket.id } label: {
                Label("Delete", systemImage: "trash")
            }
        }
        .contextMenu {
            Button { renamingId = rocket.id; renameText = rocket.name } label: {
                Label("Rename", systemImage: "pencil")
            }
            Button { store.duplicateRocket(rocket.id) } label: {
                Label("Duplicate", systemImage: "plus.square.on.square")
            }
            Button(role: .destructive) { pendingDeleteId = rocket.id } label: {
                Label("Delete", systemImage: "trash")
            }
        }
    }

    private func boardsLine(_ units: [String]) -> String {
        guard !units.isEmpty else { return "No boards" }
        let names = units.map { unit in
            fleet.knownDevices.devices.first { $0.unitID == unit }?.effectiveName
                ?? "Board \(unit.suffix(4))"
        }
        return names.joined(separator: ", ")
    }

    /// Delete a rocket and its pre-flight checklist together — the checklist
    /// is keyed by rocket id and dies with it.
    private func deleteRocket(_ id: UUID) {
        store.deleteRocket(id)
        preflight.deleteConfig(for: id)
    }

}

/// The sync section for a board connected directly: its sync status, the
/// rocket it flies in, what was read or sent, the calibration prompts, and the
/// settings the app can't verify with Send All beside them
/// (UnverifiedSettingsRow: only then, and once the board is matched). Send All
/// is there after a write that failed, too.
/// At the top of the board's Settings screen (it used to sit on the Rockets
/// screen, which is now only the picker; Android's twin is RocketSyncSection
/// in SettingsScreen.kt).
struct RocketSyncSection: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var syncer: ActiveRocketSyncer

    var body: some View {
        let rocket = store.rocket(store.rocketOfBoard(device.unitID))
        Section {
            SyncStatusRow(state: syncer.state(of: device))
            // The line above says that Send All writes the settings again.
            if syncer.isAttached(device), syncer.writeFailed, syncer.unreportedGroups.isEmpty {
                SendAllButton(send: syncer.sendAllSettings)
            }

            if let rocket {
                Label("Flying in \(rocket.name)", systemImage: "airplane")
            }

            // The rest is about the board the syncer is attached to.
            if syncer.isAttached(device) {
                if !syncer.readGroups.isEmpty {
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

    private var look: (icon: String, color: Color) {
        switch state {
        case .idle, .reading:
            return ("arrow.down.circle", .orange)
        case .needsRocket:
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
