//
//  BoardPrompts.swift
//  TinkerRocketApp
//
//  What the app asks about a connected board, over whatever the dashboard
//  shows (docs/plans/rockets-and-devices.md). By itself only to set it up, when
//  this phone has not done so: once per connection, and put off, it stays away
//  until the board disconnects (`BLEDevice.asked`). Everything else opens for a
//  tap (user, 2026-12-30): which rocket it flies in (ActiveRocketHeader), what
//  there is about its owner code (OwnerLines, OwnerNotices), and which pyro
//  settings stay (PyroQuestionLink).
//

import SwiftUI

struct BoardPrompts: ViewModifier {
    @ObservedObject var fleet: BLEFleet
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
            // Its owner code: shown, or asked for, once the setup sheet is gone.
            .modifier(OwnerNotices(fleet: fleet, isHeld: settingUp != nil))
            .sheet(item: $fleet.codeRequest) { EnterOwnerCodeView(request: $0, fleet: fleet) }
            // The sheet closes with its board's link.
            .onChange(of: fleet.devices) { _ in
                if settingUp?.isConnected == false { settingUp = nil }
            }
            // It closes by itself once a rocket is picked, and with the link.
            .sheet(isPresented: Binding(
                get: { choosing != nil },
                set: { if !$0 { choosing?.isChoosingRocket = false } }
            )) {
                if let device = choosing {
                    // By board: what was picked for one is not for the next.
                    Form { WhichRocketSection(device: device, notNow: { device.isChoosingRocket = false }) }
                        .id(device.id)
                }
            }
            // Should it lose that rocket, the question waits for its own tap.
            .onChange(of: inRockets) { boards in
                for device in fleet.devices where boards.contains(device.unitID) { device.isChoosingRocket = false }
            }
    }

    private var toSetUpNext: BLEDevice? { settingUp == nil ? fleet.boardsToSetUp.first : nil }

    /// The connected boards that are in a rocket.
    private var inRockets: Set<String> {
        Set(fleet.devices.map(\.unitID).filter { store.rocketOfBoard($0) != nil })
    }

    /// The board whose rocket somebody is about to say.
    private var choosing: BLEDevice? {
        guard settingUp == nil else { return nil }
        return fleet.devices.first { $0.isChoosingRocket && store.rocketOfBoard($0.unitID) == nil }
    }
}

/// A connection: the next one of the same board has a new instance.
extension BLEDevice: Identifiable {}
