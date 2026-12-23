//
//  BoardPrompts.swift
//  TinkerRocketApp
//
//  What the app asks about a connected board, over whatever the dashboard
//  shows (docs/plans/rockets-and-devices.md): to set it up, when this phone has
//  not done so, and which rocket it flies in, when it is in none. Each once per
//  connection: put off, it stays away until the board disconnects
//  (`BLEDevice.asked`).
//

import SwiftUI

struct BoardPrompts: ViewModifier {
    @ObservedObject var fleet: BLEFleet
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    @EnvironmentObject private var store: RocketProfileStore
    /// The board the setup sheet is about.
    @State private var settingUp: BLEDevice?

    func body(content: Content) -> some View {
        content
            .sheet(item: $settingUp) { device in
                DeviceProvisioningSheet(device: device, store: fleet.knownDevices, fleet: fleet)
            }
            // A board says which one it is about a second after it connects.
            // The next one comes when the sheet is free, however that came
            // about: one whose link dropped at once was never up.
            .onChange(of: toSetUpNext) { next in
                guard let next else { return }
                next.noteAsked(.setUp)
                settingUp = next
            }
            // The sheet closes with its board's link.
            .onChange(of: fleet.devices) { _ in
                if settingUp?.isConnected == false { settingUp = nil }
            }
            // It closes by itself once a rocket is picked. Put off, the choice
            // is still on the Rockets page.
            .sheet(isPresented: Binding(
                get: { inNoRocket != nil },
                set: { if !$0 { inNoRocket?.noteAsked(.whichRocket) } }
            )) {
                if let device = fleet.directRocket {
                    NavigationStack {
                        Form { WhichRocketSection(device: device) }
                            .navigationTitle("Choose Rocket")
                            .navigationBarTitleDisplayMode(.inline)
                    }
                }
            }
    }

    private var toSetUpNext: BLEDevice? { settingUp == nil ? fleet.boardsToSetUp.first : nil }

    /// The board to ask about its rocket: the attached one, set up and in none
    /// (its rocket was deleted, or the app took the board out of it). The store
    /// is asked, too: the sync sees a turn later that a board was put in one.
    private var inNoRocket: BLEDevice? {
        guard case .needsRocket = syncer.syncState, settingUp == nil,
              let device = fleet.directRocket, syncer.isAttached(device), !device.asked.contains(.whichRocket),
              fleet.knownDevices.isProvisioned(device.unitID), store.rocketOfBoard(device.unitID) == nil
        else { return nil }
        return device
    }
}

/// A connection: the next one of the same board has a new instance.
extension BLEDevice: Identifiable {}
