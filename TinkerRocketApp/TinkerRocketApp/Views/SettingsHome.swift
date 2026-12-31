//
//  SettingsHome.swift
//  TinkerRocketApp
//
//  The one Settings page (user, 2026-12-28: "have one settings menu and what
//  is available depends on what is connected"): what the two boards share on
//  top, the network and the radio link, then the rocket's settings, each a row
//  that opens its page (RocketSettingsPage), then each board's firmware. A
//  rocket opened from its page has its own rows only. Android twin:
//  SettingsScreen.kt.
//

import SwiftUI

/// The words of that page. Android twin: SettingsCopy in SettingsScreen.kt,
/// same words.
enum SettingsCopy {
    static let title = "Settings"
    static let rocket = "Rocket"
    static let baseStation = "Base Station"
    static let radioLink = "Radio Link"
    static let firmware = "Firmware"
    static let firmwareFooter = "Open a board to update its firmware."
    static let notReported = "Not Reported"

    /// Under what only the base station can change, without one.
    static let connectBaseStation = "Connect the base station to change these."
    static let radioLinkFooter = "Changes here move the base station and the rocket together."

    /// In the place of the rocket's settings while its board is not connected.
    static func notConnected(heard: Bool) -> String {
        (heard ? "Heard over the radio." : "No rocket is connected.") + " Its settings change only over Bluetooth."
    }
}

/// The pages under it. Pushed by value: the page picks its layout from the
/// boards, and that changes while a page is up. A reconnect hands Settings a
/// rebuilt BLEDevice, which may read `.unknown` until its identity readback or
/// report the rail off in its first frame, and a flight computer flash reboots
/// the FC, whose settings are locked until it runs again. A destination link is
/// popped when its row moves to another branch of the Form (seen in the
/// simulator, 2026-10-16); a value on the stack is not. The firmware flow
/// always meets one of these: every flash ends in a reboot.
enum SettingsScreen: Hashable {
    case network
    /// A connected board's name and Board ID, by hardware ID.
    case board(String)
    case shareAccess
    case region
    /// Automatic and all the regions, from the region's page.
    case regionList
    case frequency
    case frequencyScan
    case group(RocketSettingsGroup)
    case rocketFirmware
    case baseStationFirmware
}

struct SettingsHome: View {
    /// The rocket's board and the base station, live (see SettingsView). One
    /// that is not connected has a stand-in, and `has…` is false.
    @ObservedObject var device: BLEDevice
    @ObservedObject var station: BLEDevice
    let hasRocket: Bool
    let hasStation: Bool
    /// See SettingsView.rocketId.
    let openedRocketId: UUID?
    @EnvironmentObject private var store: RocketProfileStore
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    @EnvironmentObject private var fleet: BLEFleet
    @Environment(\.dismiss) private var dismiss
    /// Whole-rocket updates started on this phone: an unfinished one locks
    /// the flight computer's settings (SettingsAccess.firmwareUpdating).
    @ObservedObject private var rocketUpdates = RocketUpdateStore.shared

    /// The connected board. After a reconnect the rebuilt device says only a
    /// moment later which one it is: the same one.
    private var unitID: String { device.unitID.isEmpty ? lastUnitID : device.unitID }
    @State private var lastUnitID = ""

    // #150: network identity (app side; onboarding writes these).
    @AppStorage("networkName") private var appNetworkName: String = ""
    @AppStorage("networkID") private var appNetworkID: Int = 0

    private var scope: RocketSettingsScope {
        RocketSettingsScope(device: device, openedRocketId: openedRocketId, unitID: unitID,
                            store: store, syncer: syncer, fleet: fleet)
    }

    var body: some View {
        NavigationStack {
            Form {
                // Each part behind its own AnyView: see RocketSettingsPage.
                if scope.offline {
                    AnyView(openedRocketSections)
                } else {
                    if hasRocket { ChangesUnsavedSection() }
                    Section { UnitsPicker() }
                    AnyView(networkSection)
                    Section(OwnerCopy.ownerCode) {
                        NavigationLink(OwnerCopy.shareAccess, value: SettingsScreen.shareAccess)
                    }
                    if hasStation {
                        RadioLinkSection(station: station, rocket: device, hasRocket: hasRocket)
                    } else {
                        RocketRadioSection(rocket: device)
                    }
                    AnyView(rocketSections)
                    AnyView(firmwareSection)
                }
            }
            .navigationTitle(scope.offline ? scope.rocket?.name ?? SettingsCopy.title : SettingsCopy.title)
            .navigationDestination(for: SettingsScreen.self) { screen in
                switch screen {
                case .network: NetworkView(fleet: fleet)
                case .board(let unitID): KnownDeviceDetailView(unitID: unitID, fleet: fleet, isInSettings: true)
                case .shareAccess: ShareAccessView(fleet: fleet)
                case .region: LoraRegionView(station: station, rocket: device, hasRocket: hasRocket, hasStation: hasStation)
                case .regionList:
                    LoraRegionList(station: station, rocket: device, hasRocket: hasRocket, hasStation: hasStation)
                case .frequency: FrequencyEntryView(device: station)
                case .frequencyScan: FrequencyScanView(device: station, isPage: true)
                case .group(let group):
                    RocketSettingsPage(group: group, device: device, openedRocketId: openedRocketId, unitID: unitID)
                case .rocketFirmware: FirmwareUpdateView(device: device)
                case .baseStationFirmware: FirmwareUpdateView(device: station)
                }
            }
            .toolbar {
                ToolbarItem(placement: .navigationBarTrailing) {
                    Button("Done") { dismiss() }
                }
            }
            .onReceive(device.$unitID) { if !$0.isEmpty { lastUnitID = $0 } }
        }
    }

    // MARK: - Network

    // #150: Network (restored from #136, with the drift bug fixed).  The
    // app stores the human-friendly name; the DEVICE's readback nid
    // (config_identity) is the truth about what's on the air.  The old UI
    // displayed only the app-local @AppStorage copy, which is exactly what
    // made the #133 nid drift undebuggable — hence the mismatch badge and
    // one-tap sync against the readback. First on the page: it decides
    // whether two boards hear each other at all.
    private var networkSection: some View {
        let rocketIsOff = hasRocket && isOffTheNetwork(device), stationIsOff = hasStation && isOffTheNetwork(station)
        return Section(header: Text("Network"),
                       footer: Text(NetworkCopy.settingsFooter(rocketIsOff: rocketIsOff, stationIsOff: stationIsOff))) {
            SideBySide { Text(NetworkCopy.yourNetwork) } trailing: {
                Text(NetworkCopy.nameAndID(appNetworkName, id: appNetworkID)).foregroundColor(.secondary)
            }
            .accessibilityElement(children: .combine)
            if hasRocket { networkRow(SettingsCopy.rocket, device, isOff: rocketIsOff) }
            if hasStation { networkRow(SettingsCopy.baseStation, station, isOff: stationIsOff) }
            if rocketIsOff { moveButton(SettingsCopy.rocket, device) }
            if stationIsOff { moveButton(SettingsCopy.baseStation, station) }
            // My Devices, which has them too, is not reachable while connected.
            if hasRocket { boardRow(NetworkCopy.nameAndBoardID, device) }
            if hasStation { boardRow(NetworkCopy.baseStationName, station) }
            // The page where the name and the ID are changed and every board
            // is listed (NetworkView). Always here, so the screen that shows a
            // network problem leads to the fix.
            NavigationLink(value: SettingsScreen.network) {
                Label(NetworkCopy.changeNetwork, systemImage: "pencil")
            }
        }
    }

    private func isOffTheNetwork(_ board: BLEDevice) -> Bool {
        // unitID empty = no config_identity readback yet — don't render
        // "identity unknown" as a confident mismatch at ID 0.
        appNetworkID > 0 && !board.unitID.isEmpty && board.networkID != UInt8(clamping: appNetworkID)
    }

    private func networkRow(_ name: String, _ board: BLEDevice, isOff: Bool) -> some View {
        HStack {
            Text(name)
            Spacer()
            if isOff {
                Image(systemName: "exclamationmark.triangle.fill")
                    .foregroundColor(.orange)
                    .accessibilityLabel("On another network")
            }
            Text(board.unitID.isEmpty ? "—" : "\(board.networkID)")
                .foregroundColor(isOff ? .orange : .secondary)
        }
        .accessibilityElement(children: .combine)
    }

    private func boardRow(_ label: String, _ board: BLEDevice) -> some View {
        let record = fleet.knownDevices.device(for: board.unitID)
        return NavigationLink(value: SettingsScreen.board(board.unitID)) {
            summaryRow(label, record.map { NetworkCopy.nameAndID($0.effectiveName, id: Int($0.effectiveRocketID)) } ?? "")
        }
        .disabled(record == nil)
    }

    private func moveButton(_ name: String, _ board: BLEDevice) -> some View {
        Button(NetworkCopy.moveBoard(name, to: appNetworkName, id: appNetworkID)) {
            // Route through the known-device registry (the single
            // writer for identity edits) so the My Devices record
            // updates immediately, not only via the readback echo.
            if let known = board.fleet?.knownDevices {
                known.setNetworkID(UInt8(clamping: appNetworkID), for: board.unitID, pusher: board)
            } else {
                board.sendSetNetworkID(UInt8(clamping: appNetworkID))
            }
        }
        .disabled(!board.isConnected)
    }

    // MARK: - The rocket

    @ViewBuilder
    private var rocketSections: some View {
        if !hasRocket {
            Section(SettingsCopy.rocket) {
                Text(SettingsCopy.notConnected(heard: fleet.shownRocket?.isHeard(by: station) == true))
                    .font(.subheadline).foregroundColor(.secondary)
            }
        } else if scope.rocketId == nil && !device.unitID.isEmpty {
            WhichRocketSection(device: device)
            // What is the board's own, whichever rocket it goes in.
            switch scope.access {
            case .full, .rocketOff: EmptyView()
            case .firmwareUpdating, .flightComputerNotRunning: SettingsLockedNotice(access: scope.access, device: device)
            }
            Section { row(.calibration) }
        } else {
            if let rocket = scope.rocket {
                Section(SettingsCopy.rocket) {
                    summaryRow("Current Rocket", rocket.name)
                    if !unitID.isEmpty { summaryRow("Board", fleet.knownDevices.boardName(unitID)) }
                }
            }
            // Status, calibration prompts, Send All.
            RocketSyncSection(device: device)
            SettingsLockedNotice(access: scope.access, device: device)
            if scope.rocket != nil { groupRows }
        }
    }

    /// A rocket opened from its page, whatever is connected. What is a board's
    /// own is not here.
    @ViewBuilder
    private var openedRocketSections: some View {
        if let openedRocketId, let rocket = scope.rocket {
            let boards = scope.boards
            Section { OpenedRocketNotes(rocketId: openedRocketId, boards: boards, owned: scope.profile.owned) }
            Section(SettingsCopy.rocket) {
                summaryRow("Rocket", rocket.name)
                if !boards.isEmpty {
                    summaryRow(boards.count == 1 ? "Board" : "Boards",
                               boards.map(fleet.knownDevices.boardName).joined(separator: ", "))
                }
            }
            groupRows
        } else {
            DeletedRocketNote()
        }
    }

    private var groupRows: some View {
        Section {
            ForEach(RocketSettingsGroup.allCases.filter(isShown), id: \.self, content: row)
        }
    }

    /// What this rocket has (AppEdition.swift): no Control without fin servos,
    /// no Camera without a camera port. The Beetle has neither, and the store
    /// edition shows neither. Not either before a connected board has said what
    /// it is. Calibration is a board's own.
    private func isShown(_ group: RocketSettingsGroup) -> Bool {
        let features = scope.features, isKnown = scope.ready || features.board != nil
        switch group {
        case .control:     return features.finControl && isKnown
        case .camera:      return features.camera && isKnown
        case .calibration: return !scope.offline
        case .pyro, .recovery, .battery, .sensors: return true
        }
    }

    /// Greyed while the flight computer can't take its settings: the notice
    /// above says why. The recovery never leaves the app, and the calibrations'
    /// page says for itself what the board needs.
    private func canOpen(_ group: RocketSettingsGroup) -> Bool {
        switch group {
        case .recovery:    return true
        case .calibration: return scope.access == .full || scope.access == .rocketOff
        case .pyro, .battery, .sensors, .control, .camera: return scope.ready
        }
    }

    private func row(_ group: RocketSettingsGroup) -> some View {
        NavigationLink(value: SettingsScreen.group(group)) {
            if group == .battery {
                summaryRow(group.title, (BatteryType(rawValue: scope.profile.batteryType) ?? .lipo).name)
            } else {
                Text(group.title)
            }
        }
        .disabled(!canOpen(group))
    }

    // MARK: - Firmware

    // Firmware update entry. Shown for any connected device (#8): Phase 2
    // shipped it BS-only; Phase 3 added the Out Computer firmware side. (The
    // connected device is always a BS or OC — the FC has no BLE radio.)
    private var firmwareSection: some View {
        Section(header: Text(SettingsCopy.firmware), footer: Text(SettingsCopy.firmwareFooter)) {
            if hasRocket { firmwareRow(SettingsCopy.rocket, device, .rocketFirmware) }
            if hasStation { firmwareRow(SettingsCopy.baseStation, station, .baseStationFirmware) }
            // #974: the firmware version above traces a board to its source;
            // this does the same for the app.  Sits beside it deliberately —
            // when a flight looks wrong, "which builds produced this?" is one
            // question, not two.
            versionRow("App Build", AppBuildStamp.description)
        }
    }

    private func firmwareRow(_ name: String, _ board: BLEDevice, _ screen: SettingsScreen) -> some View {
        NavigationLink(value: screen) {
            versionRow(name, board.firmwareVersion.isEmpty ? SettingsCopy.notReported : board.firmwareVersion)
        }
        .disabled(!board.isConnected)
    }

    private func versionRow(_ label: String, _ version: String) -> some View {
        HStack {
            Text(label).fixedSize()
            Spacer()
            Text(version)
                .foregroundColor(.secondary)
                .lineLimit(1)
                .truncationMode(.middle)
        }
    }

    private func summaryRow(_ label: String, _ value: String) -> some View {
        SideBySide { Text(label) } trailing: { Text(value).foregroundColor(.secondary) }
    }
}

struct DeletedRocketNote: View {
    var body: some View { Text("This rocket was deleted.").foregroundColor(.secondary) }
}

/// Why the flight computer's settings can't be changed now; nothing where they
/// can. On the Settings page and on the pages they are on.
struct SettingsLockedNotice: View {
    let access: SettingsAccess
    let device: BLEDevice

    var body: some View {
        switch access {
        case .full:                     EmptyView()
        case .rocketOff:                rocketOff
        case .firmwareUpdating:         FirmwareUpdateHeldSection()
        case .flightComputerNotRunning: FlightComputerNotRunningSection(device: device)
        }
    }

    private var rocketOff: some View {
        Section {
            VStack(spacing: 12) {
                Image(systemName: "power")
                    .font(.system(size: 40)).foregroundColor(.secondary)
                Text("Flight computer is off").font(.title3.bold())
                Text("Most settings are on it. Power it on to change them. The radio, network ID and firmware still work.")
                    .font(.subheadline).foregroundColor(.secondary)
                    .multilineTextAlignment(.center)
            }
            .frame(maxWidth: .infinity)
            .padding(.vertical, 12)
        }
    }
}
