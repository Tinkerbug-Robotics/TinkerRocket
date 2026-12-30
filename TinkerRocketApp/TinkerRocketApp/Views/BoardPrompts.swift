//
//  BoardPrompts.swift
//  TinkerRocketApp
//
//  What the app asks about a connected board, over whatever the dashboard
//  shows (docs/plans/rockets-and-devices.md): to set it up, when this phone has
//  not done so, and which rocket it flies in, when it is in none. Each once per
//  connection: put off, it stays away until the board disconnects
//  (`BLEDevice.asked`), or loses a rocket that it was given since. And what
//  there is to say about its owner code (OwnerNotices). And which pyro settings
//  stay, when the board holds others than this phone left on it and its rocket
//  has a change waiting (PyroQuestionSheet).
//

import SwiftUI

struct BoardPrompts: ViewModifier {
    @ObservedObject var fleet: BLEFleet
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    @EnvironmentObject private var store: RocketProfileStore
    /// The board the setup sheet is about.
    @State private var settingUp: BLEDevice?
    /// The board the other one is about, while it is up.
    @State private var asking: BLEDevice?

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
            // Its owner code: asked for, or shown, once the other sheets are gone.
            .modifier(OwnerNotices(fleet: fleet, isHeld: settingUp != nil || inNoRocket != nil || withOtherPyro != nil))
            .sheet(item: $fleet.codeRequest) { EnterOwnerCodeView(request: $0, fleet: fleet) }
            // The sheet closes with its board's link.
            .onChange(of: fleet.devices) { _ in
                if settingUp?.isConnected == false { settingUp = nil }
            }
            // It closes by itself once a rocket is picked. Put off, the choice
            // is still on the Rockets page.
            .sheet(isPresented: Binding(
                get: { inNoRocket != nil },
                set: { if !$0 { asking?.noteAsked(.whichRocket) } }
            )) {
                if let device = fleet.directRocket {
                    // By board: what was picked for one is not for the next.
                    Form { WhichRocketSection(device: device, notNow: { device.noteAsked(.whichRocket) }) }
                        .onAppear { asking = device }
                        .id(device.id)
                }
            }
            // Nothing is sent until it is answered. Put off, it stays on the
            // board's settings line (PyroQuestionLink).
            .sheet(isPresented: Binding(
                get: { withOtherPyro != nil },
                set: { if !$0 { withOtherPyro?.noteAsked(.whichPyro) } }
            )) {
                if let device = fleet.directRocket {
                    PyroQuestionSheet(device: device, notNow: { device.noteAsked(.whichPyro) })
                }
            }
            // When the app closes it, no board was put off: neither its own nor
            // the one that is due by the time the sheet is gone.
            .onChange(of: inNoRocket) { if $0 !== asking { asking = nil } }
            // Put off, and then put in a rocket on another screen: when it
            // loses that, it is asked about again.
            .onChange(of: inRockets) { boards in
                for device in fleet.devices where boards.contains(device.unitID) { device.forgetAsked(.whichRocket) }
            }
    }

    private var toSetUpNext: BLEDevice? { settingUp == nil ? fleet.boardsToSetUp.first : nil }

    /// The connected boards that are in a rocket.
    private var inRockets: Set<String> {
        Set(fleet.devices.map(\.unitID).filter { store.rocketOfBoard($0) != nil })
    }

    /// The board to ask which pyro settings stay: the attached one, when the
    /// sync asks and no other sheet is up.
    private var withOtherPyro: BLEDevice? {
        guard syncer.pyroQuestion != nil, settingUp == nil, inNoRocket == nil,
              let device = fleet.directRocket, syncer.isAttached(device), !device.asked.contains(.whichPyro)
        else { return nil }
        return device
    }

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
