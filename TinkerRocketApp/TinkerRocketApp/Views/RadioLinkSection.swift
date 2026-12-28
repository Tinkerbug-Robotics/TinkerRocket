//
//  RadioLinkSection.swift
//  TinkerRocketApp
//
//  Settings, Radio Link: where the base station and its rockets talk. The
//  region, which decides the band and whether a transmitter runs at all, has a
//  page of its own (LoraRegionView); the link mode, the frequency and the power
//  are the base station's to change, and it moves the rockets with it. None of
//  it is a rocket's setting. Android twin: RadioLinkSection in
//  SettingsScreen.kt.
//

import SwiftUI
import Combine

/// With the base station connected. A view of its own, so that the board's live
/// readback stays out of the other sections (#361).
struct RadioLinkSection: View {
    @ObservedObject var station: BLEDevice
    /// The rocket's board, when it is connected too.
    @ObservedObject var rocket: BLEDevice
    let hasRocket: Bool

    // The power: hydrated from rocketConfig, debounced send.
    @State private var txPowerDbm: Int = 12
    @State private var txPowerSendWork: DispatchWorkItem?

    // #150: link mode — device state, NOT a rocket's setting.  The picker
    // pushes cmd 17 on change; hydration from the lhd readback
    // snaps it back if the firmware refuses (e.g. lhdw == 0).
    @State private var linkModeHopping = false
    // A hop DISABLE commits ~1.5 s after the tap (the BS drains its uplink
    // retries on the hop channel first) — readbacks arriving inside that
    // window still say "hopping" and would flip the picker back against
    // the user's tap.  Hold hydration briefly after a tap; the commit
    // readback lands after the hold and settles the true state.
    @State private var linkModeTouchedAt: Date?
    private static let linkModeHydrationHoldS: TimeInterval = 3.0

    private var refusal: BLEDevice.AutoApplyRefusal? { station.autoApplyRefusalReason() }

    var body: some View {
        Section(header: Text(SettingsCopy.radioLink), footer: footer) {
            regionRows(station: station, rocket: hasRocket ? rocket : nil)
            linkModeRow
            frequencyRows
            powerRow
            if hasRocket { LoraTelemetrySwitch(device: rocket) }
        }
    }

    private var footer: some View {
        VStack(alignment: .leading, spacing: 4) {
            // WHY the controls are locked, instead of greying them silently.
            if let refusal { Text(refusal.rawValue).foregroundColor(.orange) }
            Text(SettingsCopy.radioLinkFooter)
        }
    }

    // MARK: Link mode

    // #150: Fixed vs Hopping.  Applies on change (no Apply button, #144); no
    // control here takes the focus, which keeps the section safe next to live
    // readback (#361): the frequency is typed on a page of its own.
    private var linkModeRow: some View {
        VStack(alignment: .leading, spacing: 4) {
            Picker(LoraRegionText.rowLinkMode, selection: linkModeBinding) {
                Text(LoraRegionText.modeFixed).tag(false)
                Text(LoraRegionText.modeHopping).tag(true)
            }
            .pickerStyle(.menu)
            .disabled(refusal != nil || (hopUnavailable && !linkModeHopping))
            Text(linkModeNote).font(.caption).foregroundColor(.secondary)
        }
        .onReceive(station.$rocketConfig.compactMap { $0 }) { cfg in
            // #150: skip lhd hydration inside the post-tap hold window
            // (see linkModeTouchedAt) so mid-drain readbacks can't flip
            // the picker against the user's tap.
            if let hd = cfg.loraHopDisabled,
               linkModeTouchedAt.map({ Date().timeIntervalSince($0) > Self.linkModeHydrationHoldS }) ?? true {
                linkModeHopping = !hd
            }
            // The power of the link mode on screen (hopping: "lhp").
            if let pwr = reportedTxPowerDbm(cfg) { txPowerDbm = pwr }
        }
    }

    // #150: hopping is unavailable when the firmware reports dwell 0 for
    // the current modulation (a packet wouldn't fit the FCC occupancy
    // window).  nil (pre-#150 firmware) is treated as available.
    private var hopUnavailable: Bool {
        (station.rocketConfig?.loraHopDwell ?? 1) == 0
    }

    private var linkModeNote: String {
        if hopUnavailable {
            // #2024: say which setting to change, or that the region never hops.
            let p = station.rocketConfig?.loraRegion.flatMap(LoraRegion.profile)
            let bw = station.rocketConfig?.loraBwKHz.map(Double.init)
            return LoraRegionText.hopUnavailable(LoraRegion.hopUnavailable(p, bwKHz: bw), regionName: p?.name)
        }
        return linkModeHopping
            ? "Hopping across the LoRa region's channel set. Rocket follows the switching automatically. This is the default."
            : "Stays on one channel."
    }

    private var linkModeBinding: Binding<Bool> {
        Binding(
            get: { linkModeHopping },
            set: { newValue in
                guard newValue != linkModeHopping else { return }
                linkModeHopping = newValue
                linkModeTouchedAt = Date()   // #150: hold off hydration (see linkModeRow)
                if station.isConnected {
                    station.sendLoRaHopDisabled(!newValue)
                }
            }
        )
    }

    // MARK: Frequency

    @ViewBuilder
    private var frequencyRows: some View {
        // While hopping there is no one frequency, and the base station
        // takes no other (it refuses cmd 10).
        if let current = station.rocketConfig?.loraFreqMHz, !linkModeHopping {
            NavigationLink(value: SettingsScreen.frequency) {
                RadioValueRow(LoraRegionText.rowFrequency, "\(ScanChannelPick.mhzText(current)) MHz")
            }
        } else {
            RadioValueRow(LoraRegionText.rowFrequency, linkModeHopping ? LoraRegionText.frequencyHopping : "—")
        }
        if let move = station.frequencyMove, !linkModeHopping {
            Text(move.text(currentMHz: station.rocketConfig?.loraFreqMHz))
                .font(.caption).foregroundColor(move.failed ? .orange : .secondary)
        }
        // Also on the dashboard, with the tests, and as there not in the
        // air: the base station hears no rocket while it scans.
        NavigationLink(value: SettingsScreen.frequencyScan) { Text("Frequency Scan") }
            .disabled(!station.isConnected || station.telemetry.state == "INFLIGHT")
    }

    // MARK: Power

    private var powerRow: some View {
        VStack(alignment: .leading, spacing: 4) {
            Stepper(value: $txPowerDbm, in: -9...22) {
                RadioValueRow(LoraRegionText.rowPower, "\(txPowerDbm) dBm")
            }
            // While hopping a change goes as cmd 18 (decided 2026-12-11),
            // which works mid-hop; base station firmware from before it
            // reports no "lhp" and keeps power locked while hopping (cmd 10 is
            // refused mid-hop and would snap back).
            .disabled(refusal != nil || (linkModeHopping && !hopPowerSupported))
            powerNotes.font(.caption).foregroundColor(.secondary)
        }
        .onChange(of: txPowerDbm) { scheduleTxPowerSend($0) }
        // A tap on Link Mode shows that mode's power at once: every
        // readback carries both ("lpw" and "lhp").
        .onChange(of: linkModeHopping) { _ in
            if let cfg = station.rocketConfig, let pwr = reportedTxPowerDbm(cfg) { txPowerDbm = pwr }
        }
    }

    private func scheduleTxPowerSend(_ newValue: Int) {
        txPowerSendWork?.cancel()
        let work = DispatchWorkItem {
            let current = station.rocketConfig.flatMap(reportedTxPowerDbm) ?? Int.min
            guard newValue != current else { return }
            // Hopping: the hopping power (cmd 18). Fixed Channel: cmd 10, the
            // base station's transaction.
            if linkModeHopping {
                station.autoApplyHopTxPower(Int8(newValue))
            } else {
                station.autoApplyTxPower(Int8(newValue))
            }
        }
        txPowerSendWork = work
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.5, execute: work)
    }

    /// The power the board reports for the link mode on screen.
    private func reportedTxPowerDbm(_ cfg: RocketConfig) -> Int? {
        LoraRegion.reportedPowerDbm(txPowerDbm: cfg.loraTxPower.map(Int.init),
                                    hopTxPowerDbm: cfg.loraHopTxPower, hopping: linkModeHopping)
    }

    /// The base station takes the hopping power (it reports "lhp").
    private var hopPowerSupported: Bool { station.rocketConfig?.loraHopTxPower != nil }

    @ViewBuilder
    private var powerNotes: some View {
        if linkModeHopping && !hopPowerSupported {
            Text(LoraRegionText.powerHoppingNeedsUpdate).foregroundColor(.orange)
        } else {
            Text(powerNote)
        }
        // LoRa region: a warning, never a block. The user can still go above.
        if let warn = txPowerRegionWarning {
            Text(warn).foregroundColor(.orange)
        }
        if let warn = oneChannelWarning {
            Text(warn).foregroundColor(.orange)
        }
    }

    /// #2025: hopping in a region whose one-channel limit is under this
    /// radio's lowest setting (Mexico, Argentina). In place of `powerHopping`.
    private var oneChannelWarning: String? {
        guard linkModeHopping, let code = station.rocketConfig?.loraRegion,
              let p = LoraRegion.profile(code), LoraRegion.oneChannelAboveLimit(p, hopping: true) else { return nil }
        return LoraRegionText.oneChannelAboveLimit(regionName: p.name,
                                                   oneChannelDbm: LoraRegion.startDbm(p, hopping: false),
                                                   limitDbm: p.fixedLimitDbm)
    }

    /// Where the power starts, and for hopping what stays on one channel and
    /// where a change goes (decided 2026-12-11). Android: the same words.
    private var powerNote: String {
        var lines: [String] = []
        if !linkModeHopping { lines.append(LoraRegionText.powerFixed) }
        if let code = station.rocketConfig?.loraRegion, let p = LoraRegion.profile(code),
           let limit = LoraRegion.limitDbm(p, hopping: linkModeHopping) {
            lines.append(LoraRegionText.powerStart(regionName: p.name, hopping: linkModeHopping,
                                                   startDbm: LoraRegion.startDbm(p, hopping: linkModeHopping),
                                                   limitDbm: limit))
            if linkModeHopping && !LoraRegion.oneChannelAboveLimit(p, hopping: true) {
                lines.append(LoraRegionText.powerHopping(oneChannelDbm: LoraRegion.startDbm(p, hopping: false)))
            }
        }
        if linkModeHopping { lines.append(LoraRegionText.powerHopChange) }
        return lines.joined(separator: " ")
    }

    /// The pick (or the power in use) against the region's limit for the link
    /// mode in use. nil with no region, or under the limit. The device's own
    /// figures count only while it reports the mode on screen (a tap on Link
    /// Mode shows the other mode before the readback).
    private var txPowerRegionWarning: String? {
        guard let cfg = station.rocketConfig, let code = cfg.loraRegion,
              let p = LoraRegion.profile(code) else { return nil }
        let sameMode = cfg.loraHopDisabled.map { $0 != linkModeHopping } ?? true
        guard let limit = (sameMode ? cfg.loraPowerLimitDbm : nil)
                ?? LoraRegion.limitDbm(p, hopping: linkModeHopping) else { return nil }
        guard LoraRegion.powerAboveLimit(pickDbm: txPowerDbm,
                                         reportedDbm: reportedTxPowerDbm(cfg),
                                         reportedAbove: sameMode ? cfg.loraPowerAboveLimit : nil,
                                         limitDbm: limit) else { return nil }
        // #2021: where hopping needs another bandwidth first (Argentina at
        // 250 kHz), the advice says so.
        let bw = cfg.loraBwKHz.map(Double.init)
        return LoraRegionText.aboveLimit(regionName: p.name, limitDbm: limit,
                                         hopHelps: LoraRegion.hoppingRaisesLimit(p, hopping: linkModeHopping, bwKHz: bw),
                                         hopBandwidthKHz: bw.flatMap { LoraRegion.hopBandwidthNeeded(p, bwKHz: $0) })
    }
}

/// With only the rocket's board connected: the region can be picked there, and
/// the rest is shown as the rocket reports it.
struct RocketRadioSection: View {
    @ObservedObject var rocket: BLEDevice

    var body: some View {
        Section(SettingsCopy.radioLink) {
            regionRows(station: nil, rocket: rocket)
            if let cfg = rocket.rocketConfig {
                let hopping = cfg.loraHopDisabled == false
                let power = LoraRegion.reportedPowerDbm(txPowerDbm: cfg.loraTxPower.map(Int.init),
                                                        hopTxPowerDbm: cfg.loraHopTxPower, hopping: hopping)
                Group {
                    RadioValueRow(LoraRegionText.rowLinkMode,
                                  cfg.loraHopDisabled.map { $0 ? LoraRegionText.modeFixed : LoraRegionText.modeHopping } ?? "—")
                    RadioValueRow(LoraRegionText.rowFrequency, hopping ? LoraRegionText.frequencyHopping
                                  : cfg.loraFreqMHz.map { "\(ScanChannelPick.mhzText($0)) MHz" } ?? "—")
                    RadioValueRow(LoraRegionText.rowPower, power.map { "\($0) dBm" } ?? "—")
                }
                .foregroundColor(.secondary)
                .opacity(0.6)
            }
            Text(SettingsCopy.connectBaseStation).font(.caption).foregroundColor(.secondary)
            LoraTelemetrySwitch(device: rocket)
        }
    }
}

/// The region's row, which opens its page, and what is wrong with it. No view
/// of its own: that would not be redrawn when one of these reports something.
@MainActor @ViewBuilder
private func regionRows(station: BLEDevice?, rocket: BLEDevice?) -> some View {
    if let cfg = LoraRegionView.board(station: station, rocket: rocket)?.rocketConfig, let inUse = cfg.loraRegion {
        NavigationLink(value: SettingsScreen.region) {
            RadioValueRow(LoraRegionText.pickerLabel,
                          LoraRegionText.rowText(picked: cfg.loraRegionOverride, inUse: inUse))
        }
        LoraRegionWarnings(texts: LoraRegionWarnings.texts(station: station, rocket: rocket))
    }
}

struct RadioValueRow: View {
    let label: String
    let value: String

    init(_ label: String, _ value: String) {
        self.label = label
        self.value = value
    }

    var body: some View {
        SideBySide { Text(label) } trailing: { Text(value).foregroundColor(.secondary) }
    }
}

/// "LoRa off": hold the rocket's transmitter silent. A per-rocket operating
/// decision the user makes at the pad, and the out computer's own setting, so
/// it works with the flight computer off.
private struct LoraTelemetrySwitch: View {
    @ObservedObject var device: BLEDevice

    // Device state (rocket NVS), NOT a rocket's setting, so it
    // hydrates from the ltxd readback exactly like the link mode.  Same
    // tap-hold trick for the same reason: the firmware answers with a full
    // config readback, and one already in flight when the toggle is tapped
    // would flip it back under the user's finger.
    @State private var isOff = false
    @State private var touchedAt: Date?
    private static let hydrationHoldS: TimeInterval = 3.0

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            Toggle("LoRa Telemetry", isOn: binding)
                .disabled(!device.isConnected || !isSupported || device.telemetry.state == "INFLIGHT")
            Text(note).font(.caption).foregroundColor(.secondary)
        }
        .onReceive(device.$rocketConfig.compactMap { $0 }) { cfg in
            // nil (firmware without the setting) leaves the switch showing ON
            // rather than inventing an OFF the rocket never reported.
            if let off = cfg.loraTxDisabled,
               touchedAt.map({ Date().timeIntervalSince($0) > Self.hydrationHoldS }) ?? true {
                isOff = off
            }
        }
    }

    /// True once a config readback has arrived AND it carried `ltxd`.  The two
    /// halves are distinct: no readback yet means "don't know", a readback
    /// without the key means "this firmware can't do it".  Both leave the
    /// switch inert, but only the second is worth telling the user about.
    private var isSupported: Bool {
        device.rocketConfig?.loraTxDisabled != nil
    }

    private var note: String {
        if device.telemetry.state == "INFLIGHT" {
            return "Locked while the rocket is flying, so you don\u{2019}t lose tracking."
        }
        if device.isConnected, device.rocketConfig != nil, !isSupported {
            return "Update this board\u{2019}s firmware to turn the radio off."
        }
        return isOff
            ? "The rocket transmits nothing, so there is no tracking in flight. It still listens, so the base station can turn it back on."
            : "The rocket sends telemetry to the base station at 2 Hz. Turn it off to stay silent."
    }

    private var binding: Binding<Bool> {
        Binding(
            // Inverted: the switch reads "LoRa Telemetry", the wire says
            // "disabled".  Presented the positive way round so ON always
            // means "the radio is doing something", never the reverse.
            get: { !isOff },
            set: { newValue in
                let wantOff = !newValue
                guard wantOff != isOff else { return }
                isOff = wantOff
                touchedAt = Date()
                if device.isConnected {
                    device.sendLoRaTxDisabled(wantOff)
                }
            }
        )
    }
}
