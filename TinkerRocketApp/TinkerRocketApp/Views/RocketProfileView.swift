//
//  RocketProfileView.swift
//  TinkerRocketApp
//
//  The Rockets list (docs/plans/rockets-and-devices.md; was the profile list,
//  issue #132). Each rocket opens its page (RocketDetailView): its own
//  settings and the boards flown in it. Reached from the front page and from
//  the dashboard's rocket button; with a rocket connected directly, the
//  connect-time sync section sits on top.
//

import SwiftUI

struct RocketProfileView: View {
    /// The connected device, if any — drives the connect-time sync status and
    /// calibration advisories.
    var device: BLEDevice?

    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var syncer: ActiveRocketSyncer
    @EnvironmentObject var preflight: PreflightStore
    @EnvironmentObject var fleet: BLEFleet

    @State private var showingAdd = false
    @State private var newName = ""
    @State private var renamingId: UUID?
    @State private var renameText = ""
    // #1043: deleting asks first — the delete sits on the same view as the
    // live-connection section.
    @State private var pendingDeleteId: UUID?

    private var isConnectedRocket: Bool {
        guard let device else { return false }
        return device.isConnected && !device.isBaseStation
    }

    var body: some View {
        List {
            if isConnectedRocket { connectionSection }

            Section(header: Text("Rockets"),
                    footer: Text(store.rockets.isEmpty
                                 ? "Add a rocket, or connect a new board and pick \u{201C}New rocket\u{201D} when setting it up."
                                 : "A rocket holds its recovery settings and checklist, and one set of settings for each board flown in it.")) {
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
        .navigationTitle("Rockets")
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
            Text("Its settings for every board, its calibrations and its pre-flight checklist are deleted too. "
                 + "The boards stay in My Devices. This cannot be undone.")
        }
    }

    // MARK: - Rows

    private func rocketRow(_ rocket: Rocket) -> some View {
        let flying = store.activeRocket?.id == rocket.id && isConnectedRocket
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

    // MARK: - Connection-aware section

    @ViewBuilder
    private var connectionSection: some View {
        if syncer.syncState == .needsRocket, let device {
            WhichRocketSection(device: device)
        }
        Section {
            SyncStatusRow(state: syncer.syncState)

            if let rocket = store.activeRocket {
                NavigationLink {
                    RocketDetailView(rocketId: rocket.id)
                } label: {
                    Label("Flying in \(rocket.name)", systemImage: "airplane")
                }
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

            // #915: the rocket keeps its own settings unless the user asks
            // otherwise, so say plainly which ones the app cannot check and
            // put the deliberate override next to that admission.
            if isConnectedRocket {
                VStack(alignment: .leading, spacing: 6) {
                    if !syncer.unreportedGroups.isEmpty {
                        advisory("Can't verify: \(syncer.unreportedGroups.joined(separator: ", ")). This rocket doesn't report them, so they're shown from the profile.",
                                 systemImage: "eye.slash", color: .secondary)
                    }
                    Button("Send All Settings to Rocket") {
                        syncer.pushProfileToRocket()
                    }
                    .buttonStyle(.bordered)
                    .disabled(store.activeProfile == nil)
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
        case .boardMismatch(let savedOn, let current):
            advisory("This profile's \(kind) cal was done on board \(short(savedOn)). The connected board is \(short(current)) — re-run calibration.",
                     systemImage: "exclamationmark.triangle.fill", color: .orange)
        case .rocketHasUnsavedCal:
            VStack(alignment: .leading, spacing: 6) {
                advisory("This rocket has a \(kind) calibration the profile doesn't. Save it to the profile?",
                         systemImage: "square.and.arrow.down", color: .blue)
                Button("Save \(kind.capitalized) Cal to Profile", action: onImport)
                    .buttonStyle(.bordered)
            }
        }
    }

    // MARK: - Bits

    private func advisory(_ text: String, systemImage: String, color: Color) -> some View {
        Label(text, systemImage: systemImage)
            .font(.caption).foregroundColor(color)
    }

    /// Shorten a long hardware id for display.
    private func short(_ id: String) -> String {
        id.count > 8 ? "…" + id.suffix(6) : id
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
            Label("No active rocket — pick one to hold this rocket's settings",
                  systemImage: "questionmark.circle")
                .font(.caption).foregroundColor(.secondary)
        case .needsRocket:
            Label("This board is in no rocket yet — pick one to read its settings",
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
