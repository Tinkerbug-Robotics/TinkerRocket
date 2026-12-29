//
//  DeviceProvisioningSheet.swift
//  TinkerRocketApp
//
//  Shown on first connect to a new device. Lets the user
//  name the device, push the network ID, and — for a flight computer — set
//  its board ID and pick the rocket it flies in (an existing one or a new
//  one; docs/plans/rockets-and-devices.md).
//

import SwiftUI

struct DeviceProvisioningSheet: View {
    @ObservedObject var device: BLEDevice
    @ObservedObject var store: KnownDeviceStore
    /// The rockets the fleet hears right now also hold IDs — one seen only
    /// through a base station has no registry record. nil: registry only.
    var fleet: BLEFleet? = nil
    @Environment(\.dismiss) var dismiss
    @EnvironmentObject var rockets: RocketProfileStore

    @State private var nameInput: String = ""
    @State private var rocketChoice: RocketChoice = .unchosen
    @State private var newRocketName: String = ""
    @State private var rocketIDInput: Int = 1
    @State private var initialized = false

    // #150: the app's network (from onboarding).  Pushed to the device on
    // provision; the device persists it across reboots now, and the
    // Settings Network section shows the device's own readback so a
    // mismatch can never hide again.
    @AppStorage("networkName") private var networkName: String = ""
    @AppStorage("networkID") private var networkID: Int = 0

    var body: some View {
        NavigationView {
            Form {
                Section {
                    if device.isBaseStation {
                        Label("New Base Station", systemImage: "antenna.radiowaves.left.and.right")
                            .font(.headline)
                    } else {
                        Label {
                            Text(BoardText.setupTitle(family: device.boardFamily))
                        } icon: {
                            DeviceTypeIcon(kind: .board, symbolFont: .headline)
                        }
                        .font(.headline)
                    }

                    Text("Hardware ID: \(device.unitID)")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }

                Section(header: Text("Device Name")) {
                    TextField("Name (max 20 chars)", text: $nameInput)
                        .autocapitalization(.words)
                        .onChange(of: nameInput) { newValue in
                            // Firmware limit is 20 UTF-8 BYTES (multibyte
                            // names hit it before 20 chars).
                            let clamped = newValue.utf8Clamped(maxBytes: 20)
                            if clamped != newValue { nameInput = clamped }
                        }
                }

                if !device.isBaseStation {
                    Section(header: Text("Board ID"),
                            footer: Text(boardIDFooter)) {
                        Stepper("ID: \(rocketIDInput)", value: $rocketIDInput, in: 1...254)
                        if takenRocketIDs.contains(UInt8(clamping: rocketIDInput)) {
                            Label("Another board on this network uses ID \(rocketIDInput)",
                                  systemImage: "exclamationmark.triangle.fill")
                                .font(.caption)
                                .foregroundColor(.orange)
                        }
                    }
                }

                if !device.isBaseStation {
                    RocketChoiceSection(choice: $rocketChoice, newName: $newRocketName,
                                        board: BoardToMove(device))
                }

                // #150: Network section restored — the firmware persists
                // nid across reboots now (with a one-time migration that
                // guards against the #133-era silent drift).
                if networkID > 0 {
                    Section(header: Text("Network"),
                            footer: Text("Saving puts this device on your network. "
                                         + NetworkCopy.sameNetworkExplainer)) {
                        HStack {
                            Text(networkName.isEmpty ? "Not set" : networkName)
                            Spacer()
                            Text("ID: \(networkID)")
                                .foregroundColor(.secondary)
                        }
                    }
                }

                Section {
                    Button {
                        saveAndDismiss()
                    } label: {
                        HStack {
                            Spacer()
                            Text("Save & Connect")
                                .fontWeight(.semibold)
                            Spacer()
                        }
                    }
                    .disabled(nameInput.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty
                              || (!device.isBaseStation
                                  && !rocketChoice.isMade(newName: newRocketName, store: rockets)))
                    // Not from where the centered text starts.
                    .alignmentGuide(.listRowSeparatorLeading) { _ in 0 }

                    Button {
                        skipAndDismiss()
                    } label: {
                        HStack {
                            Spacer()
                            Text("Skip")
                                .foregroundColor(.secondary)
                            Spacer()
                        }
                    }
                }
            }
            .navigationTitle("Set Up Device")
            .navigationBarTitleDisplayMode(.inline)
            .onAppear {
                if !initialized {
                    // Pre-fill from device's current values
                    nameInput = device.unitName.isEmpty ? device.connectedDeviceName : device.unitName
                    // Keep the board's own ID only while nobody else holds
                    // it; two boards under one ID interleave on the base
                    // station and block each other's pyro commands.
                    rocketIDInput = Int(KnownDeviceStore.provisioningRocketID(
                        reported: device.rocketID, taken: takenRocketIDs))
                    newRocketName = nameInput
                    // A board already in a rocket (from before rockets, say)
                    // stays there unless changed; with no rockets at all, a
                    // new one is the only choice.
                    if let rid = rockets.rocketOfBoard(device.unitID), rockets.rocket(rid) != nil {
                        rocketChoice = .existing(rid)
                    } else if rockets.rockets.isEmpty {
                        rocketChoice = .new
                    }
                    initialized = true
                }
            }
        }
    }

    /// The network this board will be on once saved: the app's, which Save
    /// pushes, else whatever the board already has.
    private var targetNetworkID: UInt8 {
        networkID > 0 ? UInt8(clamping: networkID) : device.networkID
    }

    private var takenRocketIDs: Set<UInt8> {
        fleet?.rocketIDsInUse(networkID: targetNetworkID, excludingUnitID: device.unitID)
            ?? store.rocketIDsInUse(networkID: targetNetworkID, excluding: device.unitID)
    }

    private var boardIDFooter: String {
        "1–254, unique within your network."
    }

    private func saveAndDismiss() {
        let trimmed = nameInput.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty else { return }

        // All edits go through the known-device registry, which pushes to the
        // connected device and keeps the "My Devices" record in sync.

        store.setName(trimmed, for: device.unitID, pusher: device)

        // #150: push the network ID (cmd 41) — the firmware persists it in
        // identity NVS across reboots now, so the push is durable.  The
        // Settings Network section verifies via the device's readback.
        if networkID > 0 {
            store.setNetworkID(UInt8(clamping: networkID), for: device.unitID, pusher: device)
        }

        if !device.isBaseStation {
            store.setRocketID(UInt8(rocketIDInput), for: device.unitID, pusher: device)
        }

        store.markProvisioned(device.unitID)
        if !device.isBaseStation {
            rocketChoice.apply(unitID: device.unitID, newName: newRocketName, store: rockets)
        }
        fleet?.boardWasSetUp(device)
        dismiss()
    }

    /// Skip keeps today's meaning for the device fields. A flight computer
    /// still needs a rocket to hold its settings: unless it is in one already,
    /// it goes in a new rocket named after it.
    private func skipAndDismiss() {
        store.markProvisioned(device.unitID)
        if !device.isBaseStation, rockets.rocketOfBoard(device.unitID) == nil {
            RocketChoice.new.apply(unitID: device.unitID, newName: BoardToMove(device).rocketName, store: rockets)
        }
        fleet?.boardWasSetUp(device)
        dismiss()
    }
}
