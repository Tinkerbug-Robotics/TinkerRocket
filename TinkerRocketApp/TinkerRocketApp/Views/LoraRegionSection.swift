//
//  LoraRegionSection.swift
//  TinkerRocketApp
//
//  Settings: the LoRa region in force on the connected board, where it came
//  from, and the user's override (Automatic or one of the regions). Shown on
//  the base station's settings and on a rocket's General tab. Android twin:
//  SettingsScreen's LoraRegionSection. Words: LoraRegionText.
//

import SwiftUI
import Combine

/// A child view, so the board's live readback stays out of SettingsView's own
/// sections (#361). Hidden until the board reports "lrg": firmware from
/// before regions has nothing to show or set.
struct LoraRegionSection: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject var fleet: BLEFleet

    var body: some View {
        if let cfg = device.rocketConfig, let inUse = cfg.loraRegion {
            Section(header: Text(LoraRegionText.sectionTitle),
                    footer: Text(LoraRegionText.footer)) {
                Picker(LoraRegionText.pickerLabel, selection: overrideBinding) {
                    ForEach(LoraRegion.pickerCodes, id: \.self) { code in
                        Text(LoraRegionText.optionName(code)).tag(code)
                    }
                }
                .pickerStyle(.menu)
                .disabled(!device.isConnected || inFlight)

                row(LoraRegionText.rowInUse,
                    LoraRegion.name(inUse)
                        ?? (inUse == LoraRegion.none ? LoraRegionText.noneInUse : LoraRegionText.newerRegion))
                if let source = cfg.loraRegionSource {
                    row(LoraRegionText.rowSetBy,
                        LoraRegionText.sourceText(source, baseStation: device.isBaseStation))
                }
                if device.isBaseStation {
                    row(LoraRegionText.rowRocketReports,
                        cfg.loraRocketRegion.flatMap(LoraRegion.name) ?? LoraRegionText.noneInUse)
                } else {
                    row(LoraRegionText.rowRocketFix,
                        cfg.loraRegionFix.map(LoraRegionText.cellText) ?? LoraRegionText.noFixYet)
                }
                row(LoraRegionText.rowThisPhone,
                    device.phoneRegionCell.map(LoraRegionText.cellText) ?? LoraRegionText.noLocation)
                if let duty = cfg.loraDutyPermille, duty > 0 {
                    row(LoraRegionText.rowAirtime,
                        LoraRegionText.airtimeText(usedMs: cfg.loraAirtimeUsedMs ?? 0, dutyPermille: duty))
                }
                // The pad rate override (cmd 87): a rocket that reports "lrp",
                // in a region with an airtime limit, or with Full rate still on
                // so it can be turned off anywhere.
                if !device.isBaseStation, let full = cfg.loraPadFullRate,
                   full || (cfg.loraDutyPermille ?? 0) > 0 {
                    Toggle(LoraRegionText.padRateLabel, isOn: padFullRateBinding)
                        .disabled(!device.isConnected || inFlight)
                    Text(LoraRegionText.padRateNote(full: full, region: inUse,
                                                    dutyPermille: cfg.loraDutyPermille ?? 0))
                        .font(.caption).foregroundColor(full ? .orange : .secondary)
                }

                if inUse == LoraRegion.none {
                    // #2035: once the rocket's own fix is outside the table,
                    // only a pick helps.
                    Text(!device.isBaseStation && cfg.loraRegionFix == 0
                         ? LoraRegionText.transmitterOffPick : LoraRegionText.transmitterOff)
                        .font(.caption).foregroundColor(.orange)
                } else if let held = cfg.loraRegionHeld,
                          let text = LoraRegionText.transmitHeld(held, regionName: LoraRegion.name(inUse) ?? "")  {
                    Text(text).font(.caption).foregroundColor(.orange)
                } else if device.isBaseStation, let rr = cfg.loraRocketRegion, rr != inUse,
                          let rrName = LoraRegion.name(rr) {
                    Text(LoraRegionText.rocketRegionDiffers(rocketRegionName: rrName))
                        .font(.caption).foregroundColor(.orange)
                } else if !device.isBaseStation, let warn = aboveLimitWarning(cfg, region: inUse) {
                    // The base station shows this under its TX power control;
                    // a rocket's power is set from there, so here it only reads.
                    Text(warn).font(.caption).foregroundColor(.orange)
                }
            }
        }
    }

    private var inFlight: Bool {
        !device.isBaseStation && device.telemetry.state == "INFLIGHT"
    }

    private func row(_ label: String, _ value: String) -> some View {
        HStack {
            Text(label)
            Spacer()
            Text(value).foregroundColor(.secondary)
        }
    }

    private func aboveLimitWarning(_ cfg: RocketConfig, region: UInt8) -> String? {
        guard cfg.loraPowerAboveLimit == true, let limit = cfg.loraPowerLimitDbm,
              let p = LoraRegion.profile(region) else { return nil }
        let bw = cfg.loraBwKHz.map(Double.init)
        return LoraRegionText.aboveLimit(regionName: p.name, limitDbm: limit,
                                         hopHelps: LoraRegion.hoppingRaisesLimit(p, hopping: cfg.loraHopDisabled == false,
                                                                                 bwKHz: bw),
                                         hopBandwidthKHz: bw.flatMap { LoraRegion.hopBandwidthNeeded(p, bwKHz: $0) })
    }

    /// The pad rate override goes to the rocket only (cmd 87).
    private var padFullRateBinding: Binding<Bool> {
        Binding(
            get: { device.rocketConfig?.loraPadFullRate ?? false },
            set: { device.sendLoRaPadFullRate($0) }
        )
    }

    /// The override. A change goes to this board and, per the protocol, to the
    /// other end too: a base station relays it to its rockets, and every other
    /// connected board, a rocket on its own link included, gets it over BLE
    /// (`BLEDevice.sendLoRaRegionOverride(_:first:others:)`).
    private var overrideBinding: Binding<UInt8> {
        Binding(
            get: { device.rocketConfig?.loraRegionOverride ?? LoraRegion.none },
            set: { code in
                BLEDevice.sendLoRaRegionOverride(code, first: device, others: fleet.devices)
            }
        )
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
