//
//  LoraRegionView.swift
//  TinkerRocketApp
//
//  Settings, Radio Link, Region: the LoRa region in force, the limits that
//  region sets, and the user's pick (Automatic or one of the regions). Android
//  twin: LoraRegionPage in SettingsScreen.kt. Words: LoraRegionText.
//

import SwiftUI
import Combine

struct LoraRegionView: View {
    @ObservedObject var station: BLEDevice
    @ObservedObject var rocket: BLEDevice
    let hasRocket: Bool
    let hasStation: Bool
    @EnvironmentObject var fleet: BLEFleet

    /// The board whose region is shown and picked: the base station's, which
    /// passes a pick on to its rockets. Firmware from before regions reports
    /// none ("lrg") and has nothing to show or set.
    static func board(station: BLEDevice?, rocket: BLEDevice?) -> BLEDevice? {
        [station, rocket].compactMap { $0 }.first { $0.rocketConfig?.loraRegion != nil }
    }

    private var board: BLEDevice? {
        Self.board(station: hasStation ? station : nil, rocket: hasRocket ? rocket : nil)
    }

    var body: some View {
        Form {
            if let board, let cfg = board.rocketConfig, let inUse = cfg.loraRegion {
                Section(header: Text(LoraRegionText.limitsTitle), footer: Text(LoraRegionText.footer)) {
                    RadioValueRow(LoraRegionText.rowInUse,
                                  LoraRegion.name(inUse)
                                      ?? (inUse == LoraRegion.none ? LoraRegionText.noneInUse : LoraRegionText.newerRegion))
                    // What the region in use limits (user 2026-12-27: in place of
                    // which fix or phone set it).
                    if let p = LoraRegion.profile(inUse) {
                        ForEach(LoraRegionText.limits(p, dutyPermille: cfg.loraDutyPermille), id: \.label) { limit in
                            RadioValueRow(limit.label, limit.value)
                        }
                        if p.keepsChannel {
                            VStack(alignment: .leading, spacing: 4) {
                                RadioValueRow(LoraRegionText.rowStartsOn, LoraRegionText.startsOn(p, keptMHz: cfg.loraKeptMHz))
                                Text(hasStation ? LoraRegionText.startsOnBoth
                                                : LoraRegionText.startsOnNote(p, keptMHz: cfg.loraKeptMHz))
                                    .font(.caption).foregroundColor(.secondary)
                            }
                        }
                    }
                    LoraRegionWarnings(texts: LoraRegionWarnings.texts(station: hasStation ? station : nil,
                                                                       rocket: hasRocket ? rocket : nil))
                }
                airtimeSection
                // A list on the page, not a menu (user 2026-12-27: the list
                // of regions could not be scrolled). The page is redrawn with
                // every frame the board sends, and each redraw rebuilds an
                // open menu, which puts a list too long for the screen back
                // at its top.
                Section(LoraRegionText.pickerLabel) {
                    Picker(LoraRegionText.pickerLabel, selection: pick(for: board)) {
                        ForEach(LoraRegion.pickerCodes, id: \.self) { code in
                            Text(LoraRegionText.optionName(code)).tag(code)
                        }
                    }
                    .pickerStyle(.inline)
                    .labelsHidden()
                    .disabled(!board.isConnected || isFlying(board))
                }
            }
        }
        .navigationTitle(LoraRegionText.pickerLabel)
        .navigationBarTitleDisplayMode(.inline)
    }

    /// Each board's own airtime, and the pad rate override (cmd 87): a rocket
    /// that reports "lrp", in a region with an airtime limit, or with Full rate
    /// still on so it can be turned off anywhere.
    @ViewBuilder
    private var airtimeSection: some View {
        let used = [(hasStation, station, SettingsCopy.baseStation), (hasRocket, rocket, SettingsCopy.rocket)]
            .compactMap { has, board, name -> (name: String, text: String)? in
                guard has, let cfg = board.rocketConfig, let duty = cfg.loraDutyPermille, duty > 0 else { return nil }
                return (name, LoraRegionText.airtimeText(usedMs: cfg.loraAirtimeUsedMs ?? 0, dutyPermille: duty))
            }
        let cfg = hasRocket ? rocket.rocketConfig : nil
        let duty = cfg?.loraDutyPermille ?? 0
        let full = cfg?.loraPadFullRate.flatMap { $0 || duty > 0 ? $0 : nil }
        if !used.isEmpty || full != nil {
            Section(LoraRegionText.rowAirtime) {
                ForEach(used, id: \.name) { RadioValueRow($0.name, $0.text) }
                if let full {
                    VStack(alignment: .leading, spacing: 4) {
                        Toggle(LoraRegionText.padRateLabel, isOn: Binding(
                            get: { full }, set: { rocket.sendLoRaPadFullRate($0) }))
                            .disabled(!rocket.isConnected || isFlying(rocket))
                        Text(LoraRegionText.padRateNote(full: full, region: cfg?.loraRegion ?? LoraRegion.none,
                                                        dutyPermille: duty))
                            .font(.caption).foregroundColor(full ? .orange : .secondary)
                    }
                }
            }
        }
    }

    private func isFlying(_ board: BLEDevice) -> Bool {
        !board.isBaseStation && board.telemetry.state == "INFLIGHT"
    }

    /// The override. A change goes to this board and, per the protocol, to the
    /// other end too: a base station relays it to its rockets, and every other
    /// connected board, a rocket on its own link included, gets it over BLE
    /// (`BLEDevice.sendLoRaRegionOverride(_:first:others:)`).
    private func pick(for board: BLEDevice) -> Binding<UInt8> {
        Binding(
            get: { board.rocketConfig?.loraRegionOverride ?? LoraRegion.none },
            set: { BLEDevice.sendLoRaRegionOverride($0, first: board, others: fleet.devices) }
        )
    }
}

/// What is wrong with the region or the transmitter: beside the region on the
/// Settings page and on its own.
struct LoraRegionWarnings: View {
    let texts: [String]

    var body: some View {
        ForEach(texts, id: \.self) { Text($0).font(.caption).foregroundColor(.orange) }
    }

    static func texts(station: BLEDevice?, rocket: BLEDevice?) -> [String] {
        guard let station else { return [rocket.flatMap { transmitterText($0) ?? aboveLimitText($0) }].compactMap { $0 } }
        // The base station shows the power's limit beside its power.
        let own = transmitterText(station) ?? rocketRegionText(station)
        let rockets = rocket.flatMap(transmitterText)
        return [own, rockets == own ? nil : rockets.map { "\(SettingsCopy.rocket): \($0)" }].compactMap { $0 }
    }

    /// The board sends nothing.
    private static func transmitterText(_ board: BLEDevice) -> String? {
        guard let cfg = board.rocketConfig, let inUse = cfg.loraRegion else { return nil }
        if inUse == LoraRegion.none {
            // #2035: once the rocket's own fix is outside the table,
            // only a pick helps.
            return !board.isBaseStation && cfg.loraRegionFix == 0
                ? LoraRegionText.transmitterOffPick : LoraRegionText.transmitterOff
        }
        return cfg.loraRegionHeld.flatMap { LoraRegionText.transmitHeld($0, regionName: LoraRegion.name(inUse) ?? "") }
    }

    private static func rocketRegionText(_ station: BLEDevice) -> String? {
        guard let cfg = station.rocketConfig, let theirs = cfg.loraRocketRegion, theirs != cfg.loraRegion else { return nil }
        return LoraRegion.name(theirs).map(LoraRegionText.rocketRegionDiffers)
    }

    private static func aboveLimitText(_ board: BLEDevice) -> String? {
        guard let cfg = board.rocketConfig, cfg.loraPowerAboveLimit == true, let limit = cfg.loraPowerLimitDbm,
              let p = cfg.loraRegion.flatMap(LoraRegion.profile) else { return nil }
        let bw = cfg.loraBwKHz.map(Double.init)
        return LoraRegionText.aboveLimit(regionName: p.name, limitDbm: limit,
                                         hopHelps: LoraRegion.hoppingRaisesLimit(p, hopping: cfg.loraHopDisabled == false,
                                                                                 bwKHz: bw),
                                         hopBandwidthKHz: bw.flatMap { LoraRegion.hopBandwidthNeeded(p, bwKHz: $0) })
    }
}

/// Feeds the phone's region to a connected board (cmd 86): on appear, on
/// (re)connect, and on every location update. Sends only when the region
/// changes; the lookup and the send live in `LocationManager.reportRegion`.
struct PhoneRegionReport: ViewModifier {
    let device: BLEDevice
    let locationManager: LocationManager

    func body(content: Content) -> some View {
        content
            .onAppear {
                locationManager.forgetRegionReport(for: device)
                locationManager.requestOneFix()
                locationManager.reportRegion(to: device)
            }
            .onReceive(locationManager.$userLocation) { _ in
                locationManager.reportRegion(to: device)
            }
            .onReceive(device.$isConnected.removeDuplicates()) { connected in
                guard connected else { return }
                locationManager.forgetRegionReport(for: device)
                locationManager.reportRegion(to: device)
            }
    }
}

/// #2026: the phone's region to every connected board, as Android does, not
/// only to the foreground base station and the rockets on their own link (a
/// second base station never got it). Every location update, change in the
/// list of boards, and every 5 s (a board that reconnected gets it again).
struct PhoneRegionReportAll: ViewModifier {
    @ObservedObject var fleet: BLEFleet
    let locationManager: LocationManager
    private let tick = Timer.publish(every: 5, on: .main, in: .common).autoconnect()

    func body(content: Content) -> some View {
        content
            .onAppear {
                locationManager.requestOneFix()
                report()
            }
            .onReceive(locationManager.$userLocation) { _ in report() }
            .onReceive(fleet.$devices) { _ in report() }
            .onReceive(tick) { _ in report() }
    }

    private func report() {
        for d in fleet.devices { locationManager.reportRegion(to: d) }
    }
}

extension View {
    func phoneRegionReport(_ device: BLEDevice, _ locationManager: LocationManager) -> some View {
        modifier(PhoneRegionReport(device: device, locationManager: locationManager))
    }

    func phoneRegionReportAll(_ fleet: BLEFleet, _ locationManager: LocationManager) -> some View {
        modifier(PhoneRegionReportAll(fleet: fleet, locationManager: locationManager))
    }
}
