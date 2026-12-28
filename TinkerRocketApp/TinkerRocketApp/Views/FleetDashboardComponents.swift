//
//  FleetDashboardComponents.swift
//  TinkerRocketApp
//
//  #390: what the dashboard says beside the pinned rows and the cards of the
//  rocket on screen: the pair switcher (two base-station/rocket pairs, one
//  phone), the voice marker's rule, how a rocket is heard, and the lines about
//  calibration and firmware.
//

import SwiftUI
import CoreBluetooth

// MARK: - Pair switcher (≥2 base stations)

/// Segmented chips picking which base station's "pair" (the BS + the
/// rockets it carries) the dashboard foregrounds. Only rendered with two
/// or more BSes connected; switching changes what is on screen only — both
/// pairs' links keep streaming in the background.
struct PairSwitcherView: View {
    @ObservedObject var fleet: BLEFleet

    var body: some View {
        HStack(spacing: 8) {
            ForEach(fleet.baseStations, id: \.peripheral?.identifier) { bs in
                let isForeground = bs === fleet.foregroundBaseStation
                Button {
                    fleet.foregroundBSID = bs.peripheral?.identifier
                    // Its rocket's cards, not those of a board on its own link.
                    if let id = bs.peripheralID { fleet.activeDeviceID = id }
                } label: {
                    HStack(spacing: 6) {
                        Image(systemName: "antenna.radiowaves.left.and.right")
                            .font(.caption)
                        Text(bs.displayName)
                            .font(.caption)
                            .fontWeight(.semibold)
                            .lineLimit(1)
                    }
                    .padding(.horizontal, 14)
                    .padding(.vertical, 8)
                    .frame(maxWidth: .infinity)
                    .background(isForeground ? Color.accentColor : Color(.systemGray5))
                    .foregroundColor(isForeground ? .white : .primary)
                    .cornerRadius(10)
                }
            }
        }
    }
}

// MARK: - Voice marker

private struct VoiceCalloutsOnKey: EnvironmentKey {
    static let defaultValue = false
}

extension EnvironmentValues {
    /// Voice callouts are switched on. The dashboard sets it so the row of the
    /// rocket the callouts follow (`BLEFleet.voiceRocketKey`) can carry a
    /// speaker.
    var voiceCalloutsOn: Bool {
        get { self[VoiceCalloutsOnKey.self] }
        set { self[VoiceCalloutsOnKey.self] = newValue }
    }
}

// MARK: - The verdict's reasons

private struct ReasonsAskedKey: EnvironmentKey {
    static let defaultValue = 0
}

extension EnvironmentValues {
    /// How often the verdict in the pinned row was tapped. With each, Readiness
    /// opens every reason and the page goes to it.
    var reasonsAsked: Int {
        get { self[ReasonsAskedKey.self] }
        set { self[ReasonsAskedKey.self] = newValue }
    }
}

extension BLEFleet {
    /// The callouts are on and follow `subject`: the speaker marker's test.
    func speaksFor(_ subject: RocketSubject, voiceOn: Bool) -> Bool {
        guard voiceOn, let key = subject.key else { return false }
        return voiceRocketKey == key
    }
}

// MARK: - How a rocket is heard

enum RocketLink {

    /// Its Board ID looks like two boards: the base station's "dup", or the
    /// relayed name alternating.
    static func sharesID(_ subject: RocketSubject, now: Date = Date()) -> Bool {
        subject.relays.contains { $0.remote.duplicateIDSuspected(now: now) }
    }

    /// The warning for such a Board ID, or nil.
    static func duplicateIDWarning(for subject: RocketSubject, now: Date = Date()) -> String? {
        guard let key = subject.key, sharesID(subject, now: now) else { return nil }
        return "Two boards may be using board ID \(key.rocketID), so pyro testing is blocked. "
            + "Disconnect, then give one a different ID in My Devices."
    }

    /// "Direct BLE", "via Base 1", "via Base 1 · 12 s ago", and once nothing
    /// has heard the rocket for a minute "via Base 1 · lost, last seen over
    /// LoRa 3 minutes ago" (or "over Bluetooth …" when that link saw it
    /// later).  While any link hears it, no "last seen" is shown.  Android
    /// twin: FleetDashboard.sourceLine.
    static func sourceLine(for subject: RocketSubject, bluetoothSeen: Date?, now: Date) -> String {
        if subject.direct?.isConnected == true {
            return "Direct BLE"
        }
        guard let relay = subject.freshestRelay else { return "No link" }
        let via = "via \(relay.baseStation.displayName)"
        switch subject.freshness(now: now) {
        case .live:
            return via
        case .paced(let age, let every):
            return "\(via) · every \(LoraPadPacing.gapText(ms: Int((every * 1000).rounded()))), "
                + "last \(RocketFreshness.ageText(age)) ago"
        case .stale(let age):
            return "\(via) · \(Int(age)) s ago"
        case .lost(let seen):
            if let text = lastSeenText(lora: seen, bluetooth: bluetoothSeen, now: now) {
                return "\(via) · lost, \(text)"
            }
            return "\(via) · lost"
        }
    }

    /// "last seen over LoRa 3 minutes ago" or "last seen over Bluetooth 2
    /// days ago": whichever link heard the rocket last (LoRa on a tie), or
    /// nil when neither ever did.  Android twin: FleetDashboard.lastSeenText.
    static func lastSeenText(lora: Date?, bluetooth: Date?, now: Date) -> String? {
        let link: String
        let seen: Date
        if let bt = bluetooth, lora.map({ bt > $0 }) ?? true {
            (link, seen) = ("Bluetooth", bt)
        } else if let lora {
            (link, seen) = ("LoRa", lora)
        } else {
            return nil
        }
        return "last seen over \(link) \(FirmwareStamp.relative(seen, now: now))"
    }
}

// MARK: - A relayed rocket's calibration (#1629)

/// A relayed rocket's calibration can only be what its board said over
/// Bluetooth last time (the LoRa link carries none of it), so the line says
/// so. Nothing when that board was never read or lacks nothing.
enum RegistryCalibration {
    /// The line's text, or nil when it stays silent.
    static func text(for subject: RocketSubject, in store: KnownDeviceStore) -> String? {
        guard let line = store.heardBoard(subject)?.calibration?.notCalibratedLine else { return nil }
        return line + " (as of its last Bluetooth link)"
    }
}

// MARK: - Firmware mismatch (three rockets, one base station)

/// One orange line above the cards when the units on the dashboard are not all
/// on the same firmware commit. Only the sha is compared (see
/// FirmwareStamp.gitSha): a dirty tree, a board suffix or a bench build of
/// the same commit is not a mismatch.
enum FirmwareMismatch {

    /// The units to compare: the base station first (it leads the line),
    /// then each rocket on the dashboard. A direct link reports its own
    /// versions; a relayed rocket's come from the registry (its last Bluetooth
    /// link). A rocket whose two computers share a commit is one entry.
    static func units(baseStation: BLEDevice?, rockets: [RocketSubject],
                      knownDevices: KnownDeviceStore) -> [FirmwareStamp.Unit] {
        var units: [FirmwareStamp.Unit] = []
        if let bs = baseStation {
            units.append(.init(label: bs.displayName, version: bs.firmwareVersion))
        }
        for subject in rockets {
            let oc: String?, fc: String?
            if let d = subject.direct, d.isConnected {
                oc = d.firmwareVersion
                fc = d.fcFirmwareVersion
            } else if let rec = knownDevices.heardBoard(subject) {
                oc = rec.ocFirmware
                fc = rec.fcFirmware
            } else {
                continue
            }
            switch (FirmwareStamp.gitSha(of: oc), FirmwareStamp.gitSha(of: fc)) {
            case let (o?, f?) where o != f:
                units.append(.init(label: "\(subject.name) OC", version: oc))
                units.append(.init(label: "\(subject.name) FC", version: fc))
            case (.some, _):
                units.append(.init(label: subject.name, version: oc))
            default:
                units.append(.init(label: subject.name, version: fc))
            }
        }
        return units
    }
}
