//
//  NetworkView.swift
//  TinkerRocketApp
//
//  The Network page (user 2026-12-27): the app's network, and how every board
//  in My Devices stands to it. Opened by "Change Network…" from My Devices
//  and from a connected device's Settings ▸ Network, so the place that shows
//  a network problem also leads to where it is fixed.
//
//  The name and the ID are changed apart (AppNetwork): a rename keeps the ID,
//  and the ID is typed or picked, for the day another flyer has the same one.
//  Saving changes the app only. The boards follow with "Move all devices":
//  the connected ones now, the others at their next Bluetooth connection, and
//  the list says which is which. Android twin: `NetworkPage`
//  (DeviceManagerScreen.kt). Words: NetworkCopy.
//

import SwiftUI

struct NetworkView: View {
    /// Not observed: it publishes with every frame a board sends, and this
    /// page has text fields (#361). It is asked only at a tap, for the boards
    /// that are connected.
    let fleet: BLEFleet
    @ObservedObject var store: KnownDeviceStore
    @ObservedObject private var owners: OwnerCodeStore
    @EnvironmentObject private var rockets: RocketProfileStore

    // #150: network identity (app side; onboarding writes these).
    @AppStorage("networkName") private var networkName: String = ""
    @AppStorage("networkID") private var networkID: Int = 0

    @State private var editing = false
    @State private var nameInput = ""
    @State private var idInput = ""

    init(fleet: BLEFleet) {
        self.fleet = fleet
        _store = ObservedObject(initialValue: fleet.knownDevices)
        _owners = ObservedObject(initialValue: fleet.owners)
    }

    private var appNid: UInt8 { UInt8(clamping: networkID) }

    /// The boards My Devices lists: set up, or in a rocket.
    private var linked: [KnownDevice] {
        store.devices.filter { $0.provisioned || rockets.rocketOfBoard($0.unitID) != nil }
    }

    private func state(_ rec: KnownDevice) -> AppNetwork.BoardState {
        AppNetwork.state(of: rec, appID: appNid, isAnothers: owners.isAnothers(rec.unitID))
    }

    var body: some View {
        List {
            networkSection
            devicesSection
        }
        .navigationTitle(NetworkCopy.pageTitle)
        .navigationBarTitleDisplayMode(.inline)
    }

    // MARK: - Name and ID

    private var trimmedName: String {
        nameInput.trimmingCharacters(in: .whitespacesAndNewlines)
    }

    private var typedID: UInt8? { AppNetwork.id(fromText: idInput) }

    private var networkSection: some View {
        Section(footer: Text(NetworkCopy.networkFooter(savedID: networkID,
                                                       typedID: editing ? typedID.map(Int.init) : nil))) {
            if editing {
                HStack {
                    Text(NetworkCopy.rowName)
                    TextField(NetworkCopy.rowName, text: $nameInput)
                        .autocapitalization(.words)
                        .multilineTextAlignment(.trailing)
                }
                HStack {
                    Text(NetworkCopy.rowID)
                    TextField("1\u{2013}255", text: $idInput)
                        .keyboardType(.numberPad)
                        .multilineTextAlignment(.trailing)
                        .font(.system(.body, design: .monospaced))
                }
                if typedID == nil && !idInput.isEmpty {
                    Text(NetworkCopy.idInvalid)
                        .font(.caption)
                        .foregroundColor(.orange)
                }
                Button {
                    // Neither the saved one nor the one on screen, so every
                    // tap gives a new one.
                    idInput = String(AppNetwork.anotherID(avoiding: [networkID, typedID.map(Int.init) ?? 0]))
                } label: {
                    Label(NetworkCopy.pickAnotherID, systemImage: "dice")
                }
                Button("Save") { save() }
                    .fontWeight(.semibold)
                    .disabled(trimmedName.isEmpty || typedID == nil)
                Button("Cancel") { editing = false }
                    .foregroundColor(.secondary)
            } else {
                row(NetworkCopy.rowName, networkName.isEmpty ? NetworkCopy.notSet : networkName)
                row(NetworkCopy.rowID, networkID > 0 ? "\(networkID)" : NetworkCopy.notSet, monospaced: true)
                Button {
                    nameInput = networkName
                    idInput = networkID > 0 ? "\(networkID)" : ""
                    editing = true
                } label: {
                    Label(NetworkCopy.changeNameOrID, systemImage: "pencil")
                }
            }
        }
    }

    private func row(_ label: String, _ value: String, monospaced: Bool = false) -> some View {
        HStack {
            Text(label)
            Spacer()
            Text(value)
                .foregroundColor(.secondary)
                .font(monospaced ? .system(.body, design: .monospaced) : .body)
                .multilineTextAlignment(.trailing)
        }
        // Read as one: "ID, 42".
        .accessibilityElement(children: .combine)
    }

    private func save() {
        guard !trimmedName.isEmpty, let id = typedID else { return }
        networkName = trimmedName
        networkID = Int(id)
        editing = false
    }

    // MARK: - Devices

    private var toMove: [KnownDevice] {
        guard networkID > 0 else { return [] }
        return linked.filter { state($0).needsMove }
    }

    private var devicesFooter: String {
        guard networkID > 0 else { return "" }
        let queued = linked.filter {
            if case .queued = state($0) { return true }
            return false
        }
        return NetworkCopy.devicesFooter(toMove: toMove.count, queued: queued.count, total: linked.count)
    }

    private var devicesSection: some View {
        Section(header: Text(NetworkCopy.devicesHeader), footer: Text(devicesFooter)) {
            if linked.isEmpty {
                Text(NetworkCopy.noDevices)
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            ForEach(linked) { rec in
                deviceRow(rec)
            }
            if !toMove.isEmpty {
                Button {
                    moveAll()
                } label: {
                    Label(NetworkCopy.moveAll(appID: networkID), systemImage: "arrow.triangle.2.circlepath")
                }
            }
        }
    }

    private func deviceRow(_ rec: KnownDevice) -> some View {
        HStack(spacing: 12) {
            DeviceTypeIcon(kind: .init(rec.deviceType))
                .frame(minWidth: 32)
                .accessibilityHidden(true)
            VStack(alignment: .leading, spacing: 2) {
                Text(rec.listName.isEmpty ? "Unnamed" : rec.listName)
                    .fontWeight(.medium)
                    .foregroundColor(rec.effectiveName.isEmpty ? .secondary : .primary)
                if networkID > 0 {
                    let state = state(rec)
                    Text(NetworkCopy.boardState(state))
                        .font(.caption)
                        .foregroundColor(state.needsMove ? .orange : .secondary)
                }
            }
        }
        .padding(.vertical, 2)
        // Read as one: "Bench 2, On this network".
        .accessibilityElement(children: .combine)
    }

    /// The connected boards are told now. The others get the move queued, and
    /// are told at their next Bluetooth connection (KnownDeviceStore).
    private func moveAll() {
        guard networkID > 0 else { return }
        for rec in toMove {
            store.setNetworkID(appNid, for: rec.unitID,
                               pusher: fleet.connectedDevice(unitID: rec.unitID))
        }
    }
}
