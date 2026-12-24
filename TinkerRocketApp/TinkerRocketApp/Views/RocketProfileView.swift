//
//  RocketProfileView.swift
//  TinkerRocketApp
//
//  The Rockets list (docs/plans/rockets-and-devices.md; was the profile list,
//  issue #132). Each rocket opens its page (RocketDetailView): its own
//  settings and the boards flown in it. Reached from the front page and from
//  the dashboard's rocket button.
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
                Text(boardsLine(store.boardSettings(in: rocket.id).compactMap(\.lastUsedUnitID)))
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
        return Self.pickMessage(
            readBefore: store.settings(rocketId: id, unitID: device.unitID)?.boardReadAt != nil)
    }

    /// The same words as the rocket page's Move Here for a connected board: a
    /// set read before is sent to the board, pyro channels included; a new
    /// one is read from it.
    static func pickMessage(readBefore: Bool) -> String {
        readBefore
            ? "Its settings in this rocket, pyro channels included, are sent to the board now."
            : "Its settings in this rocket are read from the board now."
    }

    // MARK: - The list (nothing connected directly)

    private var rocketsList: some View {
        List {
            Section(header: Text("Rockets"),
                    footer: Text(store.rockets.isEmpty
                                 ? "No rockets yet. Add one, or pick \u{201C}New rocket\u{201D} when setting up a new board."
                                 : "Each rocket keeps its recovery settings, checklist, and settings for each board flown in it.")) {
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
            Text("Deletes its settings for every board, calibrations included, and its checklist. "
                 + "The boards themselves are unchanged. This can't be undone.")
        }
    }

    // MARK: - Rows

    private func rocketRow(_ rocket: Rocket) -> some View {
        // Edit Rockets opens this list with no device, so the board flying
        // now is the fleet's direct link.
        let flying = store.activeRocket?.id == rocket.id
            && (fleet.directRocket?.isConnected ?? false)
        let boards = store.boardSettings(in: rocket.id).compactMap(\.lastUsedUnitID)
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
                    Text(boardsLine(boards))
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
            Button { duplicateRocket(rocket.id) } label: {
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

    /// A copy of a rocket takes its pre-flight checklist too (steps and
    /// order, no ticks): the copy is the same airframe to prep.
    private func duplicateRocket(_ id: UUID) {
        guard let copy = store.duplicateRocket(id) else { return }
        preflight.copyChecklist(from: id, to: copy.id)
    }

    /// Delete a rocket and its pre-flight checklist together — the checklist
    /// is keyed by rocket id and dies with it.
    private func deleteRocket(_ id: UUID) {
        store.deleteRocket(id)
        preflight.deleteConfig(for: id)
    }

}

/// The connect-time sync section for a board connected directly: its sync
/// status, the rocket it flies in, what was read or sent, the calibration
/// prompts, and the settings the app can't verify with Send All beside them
/// (UnverifiedSettingsRow: only then, and only with the flight computer up).
/// At the top of the board's Settings screen (it used to sit on the Rockets
/// screen, which is now only the picker; Android's twin is RocketSyncSection
/// in SettingsScreen.kt).
struct RocketSyncSection: View {
    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var syncer: ActiveRocketSyncer
    /// False while the flight computer is off or not running: every group
    /// Send All writes is the flight computer's, so there is nothing to send.
    var flightComputerUp = true

    var body: some View {
        Section {
            SyncStatusRow(state: syncer.syncState)

            if let rocket = store.activeRocket {
                Label("Flying in \(rocket.name)", systemImage: "airplane")
            }

            if let created = syncer.createdProfileName {
                advisory("Read this board\u{2019}s settings into \u{201C}\(created)\u{201D}.",
                         systemImage: "arrow.down.circle", color: .blue)
            }
            if !syncer.sentOfflineGroups.isEmpty {
                advisory("Sent changes made offline: \(syncer.sentOfflineGroups.joined(separator: ", ")).",
                         systemImage: "arrow.up.circle", color: .blue)
            }

            calAdvisoryView("magnetometer", advisory: syncer.magCalAdvisory) {
                syncer.importRocketCalIntoActiveProfile()
            }
            calAdvisoryView("sensor", advisory: syncer.sensorCalAdvisory) {
                syncer.importRocketSensorCalIntoActiveProfile()
            }

            if !syncer.unreportedGroups.isEmpty {
                UnverifiedSettingsRow(groups: syncer.unreportedGroups,
                                      canSend: flightComputerUp && store.activeProfile != nil,
                                      send: syncer.pushProfileToRocket)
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
        case .boardMismatch(let savedOn, let current):
            advisory("The saved \(kind) calibration is from board \(short(savedOn)), not this board (\(short(current))). Re-run calibration.",
                     systemImage: "exclamationmark.triangle.fill", color: .orange)
        case .rocketHasUnsavedCal:
            VStack(alignment: .leading, spacing: 6) {
                advisory("This board has an unsaved \(kind) calibration. Save it?",
                         systemImage: "square.and.arrow.down", color: .blue)
                Button("Save \(kind.capitalized) Cal to Profile", action: onImport)
                    .buttonStyle(.bordered)
            }
        }
    }

    private func advisory(_ text: String, systemImage: String, color: Color) -> some View {
        Label(text, systemImage: systemImage)
            .font(.caption).foregroundColor(color)
    }

    /// Shorten a long hardware id for display.
    private func short(_ id: String) -> String {
        id.count > 8 ? "\u{2026}" + id.suffix(6) : id
    }
}

/// The settings the connected rocket doesn't report back, and Send All Settings
/// beside them: it appears only when it has a job (user, 2026-12-05: "can we
/// only have it appear when needed?"). Everywhere else the app and the board
/// already agree without it: the board's own settings are read on connect
/// (#915), an edit goes to the board as it is made (#144), edits made offline
/// go on connect, and a board moved into a rocket takes that rocket's settings.
/// What is left is a setting the app can't check, which only a deliberate push
/// makes true, and only with the flight computer up to take it (`canSend`).
struct UnverifiedSettingsRow: View {
    let groups: [String]
    let canSend: Bool
    let send: () -> Void

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            Label("Can't verify: \(groups.joined(separator: ", ")). This rocket doesn't report them, so saved values are shown.",
                  systemImage: "eye.slash")
                .font(.caption).foregroundColor(.secondary)
            if canSend {
                Button("Send All Settings to Rocket", action: send)
                    .buttonStyle(.bordered)
            }
        }
    }
}

/// One-line sync state, reused by the dashboard header.
struct SyncStatusRow: View {
    let state: ActiveRocketSyncer.SyncState

    var body: some View {
        switch state {
        case .idle:
            EmptyView()
        case .awaitingSync:
            // #375: a connected-but-not-reconciled rocket used to render as
            // silent .idle/EmptyView — invisible, so a rocket whose settings
            // the app had never seen could reach the pad unnoticed.
            Label("Reading this rocket's settings…", systemImage: "arrow.down.circle")
                .font(.caption).foregroundColor(.orange)
        case .noProfile:
            Label("No active rocket. Pick one for this board's settings",
                  systemImage: "questionmark.circle")
                .font(.caption).foregroundColor(.secondary)
        case .needsRocket:
            Label("Not in a rocket yet. Pick one to read its settings",
                  systemImage: "questionmark.circle")
                .font(.caption).foregroundColor(.orange)
        case .syncing:
            Label("Sending settings to rocket…", systemImage: "arrow.triangle.2.circlepath")
                .font(.caption).foregroundColor(.secondary)
        case .synced:
            Label("Settings match this board", systemImage: "checkmark.circle.fill")
                .font(.caption).foregroundColor(.green)
        case .adopted(let groups):
            // #915: informational, not a fault — the rocket kept flying what
            // it had and the profile was brought into line with it.  Stays a
            // quiet line; the rocket-state banner is not recoloured for this.
            Label("Updated from this board: \(groups.joined(separator: ", "))",
                  systemImage: "arrow.down.circle.fill")
                .font(.caption).foregroundColor(.blue)
        case .failed(let reason):
            Label(reason, systemImage: "xmark.circle.fill")
                .font(.caption).foregroundColor(.red)
        }
    }
}
