//
//  LoraRegionSection.swift
//  TinkerRocketApp
//
//  Settings: the LoRa region in force on the connected board, the limits that
//  region sets, and the user's override (Automatic or one of the regions).
//  Shown on the base station's settings and on a rocket's General tab. Android
//  twin: SettingsScreen's LoraRegionSection. Words: LoraRegionText.
//

import SwiftUI
import Combine

/// A child view, so the board's live readback stays out of SettingsView's own
/// sections (#361). Hidden until the board reports "lrg": firmware from
/// before regions has nothing to show or set.
struct LoraRegionSection: View {
    @ObservedObject var device: BLEDevice

    var body: some View {
        if device.rocketConfig?.loraRegion != nil {
            Section(header: Text(LoraRegionText.sectionTitle),
                    footer: Text(LoraRegionText.footer)) {
                LoraRegionRows(device: device)
            }
        }
    }
}

/// The region's rows: a section of their own on a rocket's page
/// (`LoraRegionSection`), and at the top of the Channel group on the base
/// station's. A view of its own for the same reason (#361).
struct LoraRegionRows: View {
    @ObservedObject var device: BLEDevice
    /// The base station's group, which also has the link mode, given here:
    /// that mode's limits only, without the power's and "Starts on", which are
    /// beside the power and the frequency there.
    var hopping: Bool?
    @EnvironmentObject var fleet: BLEFleet

    var body: some View {
        if let cfg = device.rocketConfig, let inUse = cfg.loraRegion {
            // A page of its own, not a menu (user 2026-12-27: the list
            // of regions could not be scrolled). Settings is redrawn with
            // every frame the board sends, and each redraw rebuilds an
            // open menu, which puts a list too long for the screen back
            // at its top (seen in the simulator: scrolled, then back
            // within a second, also with the picker kept out of the
            // redraw). A pushed list keeps its place.
            Picker(LoraRegionText.pickerLabel, selection: overrideBinding) {
                ForEach(LoraRegion.pickerCodes, id: \.self) { code in
                    Text(LoraRegionText.optionName(code)).tag(code)
                }
            }
            .pickerStyle(.navigationLink)
            .disabled(!device.isConnected || inFlight)

            // On the base station's page only where it says more than the pick.
            if hopping == nil || inUse == LoraRegion.none || inUse != cfg.loraRegionOverride {
                row(LoraRegionText.rowInUse,
                    LoraRegion.name(inUse)
                        ?? (inUse == LoraRegion.none ? LoraRegionText.noneInUse : LoraRegionText.newerRegion))
            }
            // What the region in use limits (user 2026-12-27: in place of
            // which fix or phone set it).
            if let p = LoraRegion.profile(inUse) {
                ForEach(LoraRegionText.limits(p, dutyPermille: cfg.loraDutyPermille, hopping: hopping),
                        id: \.label) { limit in
                    row(limit.label, limit.value)
                }
                if p.keepsChannel, hopping == nil {
                    row(LoraRegionText.rowStartsOn, LoraRegionText.startsOn(p, keptMHz: cfg.loraKeptMHz))
                    Text(LoraRegionText.startsOnNote(p, keptMHz: cfg.loraKeptMHz))
                        .font(.caption).foregroundColor(.secondary)
                }
            }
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

    private var inFlight: Bool {
        !device.isBaseStation && device.telemetry.state == "INFLIGHT"
    }

    private func row(_ label: String, _ value: String) -> some View {
        HStack {
            Text(label)
            Spacer()
            Text(value).foregroundColor(.secondary).multilineTextAlignment(.trailing)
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
