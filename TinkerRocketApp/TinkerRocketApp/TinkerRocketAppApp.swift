//
//  TinkerRocketAppApp.swift
//  TinkerRocketApp
//

import Combine
import SwiftUI

@main
struct TinkerRocketAppApp: App {
    @AppStorage("hasOnboarded") private var hasOnboarded: Bool = false

    // The rockets, their settings and the boards' records (#132).  App-level so
    // the picker, settings, and the syncer all share one source of truth.
    @StateObject private var profileStore = RocketProfileStore(
        boardFamily: { KnownDeviceStore.storedFamily(of: $0) })
    @StateObject private var syncer = ActiveRocketSyncer()
    // Pre-flight checklists: master template + per-rocket diffs.  App-level
    // for the same reason — the front-page editor and the dashboard run
    // sheet share one store.
    @StateObject private var preflightStore = PreflightStore()

    var body: some Scene {
        WindowGroup {
            Group {
                if hasOnboarded {
                    DashboardView()
                } else {
                    OnboardingView()
                }
            }
            .environmentObject(profileStore)
            .environmentObject(syncer)
            .environmentObject(preflightStore)
            // Today's broadcast ionosphere for pad calibrations (#1600 phase
            // 5), fetched while there is signal; nothing waits for it.
            .task { IonosphereStore.shared.refreshIfStale() }
            // ...and again when the phone comes back online, so a start or a
            // connection without signal does not leave yesterday's set held.
            .onReceive(NetworkMonitor.shared.$isOnline.removeDuplicates()) { online in
                if online { IonosphereStore.shared.refreshIfStale() }
            }
            .modifier(ChecklistsForBoards(profileStore: profileStore, preflight: preflightStore))
            // Copies of flights that the last launch, or an older version of
            // the app, left in the temporary folder. Off the main thread: it
            // reads whole files.
            .task { Task.detached(priority: .utility) { TemporaryFlightFiles.removeLeftovers() } }
            // A .trfw from AirDrop, Mail or Files (docs/plans/rocket-firmware-bundle.md).
            .modifier(RocketPackageOpening())
        }
    }
}

/// Keeps a checklist with every board in a rocket: the lists of the first
/// version go to the Step Menu model, once (it needs every rocket's id), and a
/// rocket's own list goes to the boards in it, at the start and whenever a
/// board is put in a rocket.  Here, where both stores exist.
struct ChecklistsForBoards: ViewModifier {
    let profileStore: RocketProfileStore
    let preflight: PreflightStore

    func body(content: Content) -> some View {
        content
            .task {
                preflight.migrateToStepMenu(rocketIds: profileStore.rockets.map(\.id))
                preflight.giveListsToBoards(profileStore.boards)
            }
            .onReceive(profileStore.$boards) { preflight.giveListsToBoards($0) }
    }
}

/// Takes a .trfw another app opens in this one and says where it waits: the
/// firmware screen of a connected rocket picks it up from the inbox.
private struct RocketPackageOpening: ViewModifier {
    @ObservedObject private var inbox = RocketPackageInbox.shared

    func body(content: Content) -> some View {
        content
            .onOpenURL { inbox.receive($0) }
            .alert("Rocket firmware",
                   isPresented: Binding(get: { inbox.notice != nil },
                                        set: { if !$0 { inbox.notice = nil } })) {
                Button("OK", role: .cancel) {}
            } message: {
                Text(inbox.notice ?? "")
            }
    }
}
