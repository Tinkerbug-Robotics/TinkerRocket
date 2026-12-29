//
//  DeviceTypeIcon.swift
//  TinkerRocketApp
//
//  Shared vocabulary for device-list UI: the glyph every device or rocket row
//  renders, and the network-ID copy that Settings and My Devices must state
//  identically.  Extracted from four near-identical view-local copies so the
//  screens can't drift apart.
//

import SwiftUI

/// Rocket / board / base-station / unknown glyph for a row.
///
/// Sites differ on three axes, so each is a parameter with the common-case
/// default: `size` bounds the rocket asset (square, aspect-fit), `symbolFont`
/// sizes the SF-symbol kinds (semantic fonts so Dynamic Type keeps working),
/// and `tint` picks fixed standard colors (blue rocket and board / orange
/// antenna / secondary unknown) or an explicit color.
struct DeviceTypeIcon: View {
    enum Kind {
        /// An airframe, and what it flew.
        case rocket
        /// A flight computer, whatever rocket it flies in.
        case board
        case baseStation
        case unknown

        /// A physical device's.
        init(_ type: BLEDeviceType) {
            switch type {
            case .rocket: self = .board
            case .baseStation: self = .baseStation
            case .unknown: self = .unknown
            }
        }
    }

    enum Tint {
        case standard
        case custom(Color)
    }

    let kind: Kind
    var size: CGFloat = 24
    var symbolFont: Font = .title3
    var tint: Tint = .standard

    var body: some View {
        switch kind {
        case .rocket:
            tinted(standard: .blue) {
                Image("RocketIcon")
                    .resizable()
                    .renderingMode(.template)
                    .aspectRatio(contentMode: .fit)
                    .frame(width: size, height: size)
            }
        case .board:
            tinted(standard: .blue) {
                Image(systemName: "cpu")
                    .font(symbolFont)
            }
        case .baseStation:
            tinted(standard: .orange) {
                Image(systemName: "antenna.radiowaves.left.and.right")
                    .font(symbolFont)
            }
        case .unknown:
            tinted(standard: .secondary) {
                Image(systemName: "questionmark.circle")
                    .font(symbolFont)
            }
        }
    }

    @ViewBuilder
    private func tinted<V: View>(standard: Color, _ content: () -> V) -> some View {
        switch tint {
        case .standard: content().foregroundColor(standard)
        case .custom(let color): content().foregroundColor(color)
        }
    }
}

/// Network-ID copy shared between SettingsView and the My Devices screens —
/// the same condition must be described in the same words everywhere (#150:
/// mismatched wording is how the nid drift stayed undebuggable).
enum NetworkCopy {
    /// The baseline explainer under every network section.
    static let sameNetworkExplainer =
        "Devices only hear each other on the same network ID."

    /// A specific device is on the wrong network ID.  Sites append their own
    /// call to action ("Tap to sync it now.", queueing details, …).
    static let deviceMismatchWarning =
        "This device is on a different network ID and can't hear your other devices."

    /// The footer of Settings ▸ Network: which of the connected boards are on
    /// another network ID than the app's.  Android:
    /// `NetworkCopy.settingsFooter`, same words.
    static func settingsFooter(rocketIsOff: Bool, stationIsOff: Bool) -> String {
        switch (rocketIsOff, stationIsOff) {
        case (false, false):
            return sameNetworkExplainer + " " + collisionHint
        case (true, false):
            return "The rocket is on a different network ID and can't hear your other devices. "
                + "Tap \"Set Rocket to …\" to move it to your network."
        case (false, true):
            return "The base station is on a different network ID and can't hear your other devices. "
                + "Tap \"Set Base Station to …\" to move it to your network."
        case (true, true):
            return "The rocket and the base station are not on your network ID. "
                + "Tap \"Set Rocket to …\" and \"Set Base Station to …\" to move them to it."
        }
    }

    /// The button there that does it. `board`: "Rocket" or "Base Station".
    static func moveBoard(_ board: String, to name: String, id: Int) -> String {
        "Set \(board) to " + (name.isEmpty ? "ID \(id)" : "\"\(name)\" (ID \(id))")
    }

    /// The app's network there: "Tinkerbug · 153".
    static func nameAndID(_ name: String, id: Int) -> String {
        guard id > 0 else { return name.isEmpty ? notSet : name }
        return name.isEmpty ? "ID \(id)" : "\(name) · \(id)"
    }

    /// What to do about another flyer's network with the same ID, wherever
    /// the row that opens the Network page is.
    static let collisionHint =
        "If another flyer at the field uses the same ID, pick another under \(changeNetwork)."

    // MARK: The setup sheet, for a board that is on another network

    static func stay(id: Int) -> String { "Stay on ID \(id)" }
    static func move(to name: String, id: Int) -> String { "Move to \(nameAndID(name, id: id))" }

    /// Under the two: what moving it does.
    static func moveFooter(isBaseStation: Bool, from id: Int) -> String {
        "This \(isBaseStation ? "base station" : "board") is on network ID \(id) now. "
            + "If it moves, the devices on ID \(id) no longer hear it."
    }

    // MARK: The Network page (user 2026-12-27)
    //
    // One page for the app's network, opened from My Devices and from a
    // connected device's Settings ▸ Network: its name and ID, each changed on
    // its own, and how every board in My Devices stands to it. Android: the
    // same names in `NetworkCopy`, same words.

    /// The row that opens the page.
    static let changeNetwork = "Change Network"
    static let pageTitle = "Network"
    static let rowName = "Name"
    static let rowID = "ID"
    static let notSet = "Not Set"
    static let yourNetwork = "Your Network"
    static let thisDevice = "This Device"
    static let changeNameOrID = "Change name or ID…"
    static let pickAnotherID = "Pick another ID"
    static let idInvalid = "The ID is a number from 1 to 255."
    static let devicesHeader = "Devices"
    static let noDevices = "No devices yet."

    /// Under the name and the ID. While an ID other than the saved one is
    /// typed, what saving it does and does not do.
    static func networkFooter(savedID: Int, typedID: Int?) -> String {
        let base = sameNetworkExplainer
            + " The name is this app's label for it; another phone you fly with needs the same ID."
        guard let typedID, typedID != savedID, savedID > 0 else {
            return base + " If another flyer at the field uses the same ID, pick another."
        }
        return base + " Saving changes this app only: your devices keep the ID they have until you move them below."
    }

    static func moveAll(appID: Int) -> String { "Move all devices to ID \(appID)" }

    /// A board's line in the page's list.
    static func boardState(_ state: AppNetwork.BoardState) -> String {
        switch state {
        case .on:
            return "On this network"
        case .queued(let from):
            return from == 0 ? "Moves here at its next Bluetooth connection"
                             : "On ID \(from) until its next Bluetooth connection"
        case .other(let id):
            return id == 0 ? "Not on a network yet" : "On ID \(id)"
        case .anothers(let id):
            return id == 0 ? "Not on a network yet" : "On ID \(id), its owner's network"
        case .leaving(let to):
            return "Set to move to ID \(to) at its next Bluetooth connection"
        case .unread:
            return "Not read yet"
        }
    }

    /// Under the list. `toMove`: boards "Move all devices" would act on;
    /// `queued`: boards whose move waits for their next connection.
    static func devicesFooter(toMove: Int, queued: Int, total: Int) -> String {
        if total == 0 { return "Connect to a board or base station and set it up to add it here." }
        var parts: [String] = []
        if toMove > 0 { parts.append(mismatchCount(toMove)) }
        if queued > 0 {
            parts.append("\(queued) device\(queued == 1 ? " moves" : "s move") at \(queued == 1 ? "its" : "their") next Bluetooth connection. A base station can't pass a new network ID on to a rocket, so connect each one once.")
        }
        return parts.isEmpty ? "All your devices are on this network." : parts.joined(separator: " ")
    }

    /// "2 devices are on a different network ID …": the line under My
    /// Devices' Network section and the page's list while some board differs.
    static func mismatchCount(_ n: Int) -> String {
        "\(n) device\(n == 1 ? " is" : "s are") on a different network ID and can't hear the others. Connected ones move now; the rest at their next connect."
    }

    /// The base station's line for the LoRa frames it dropped because they
    /// carry another network ID ("nidd", and since 2026-12-11 the ID itself,
    /// "nidh"), and whether it is a warning; nil when nothing was dropped.
    ///
    /// While the base station tracks its rocket, another pair nearby is
    /// normal traffic (#390), so that reads as information.  With no rocket
    /// heard it is the fault the counter exists for, and the line names both
    /// IDs and the fix: the 2026-12-11 bench (rocket 153, base station 240)
    /// found the button that moves a board only by searching for it.
    ///
    /// - baseID: this base station's own network ID; 0 before its identity
    ///   readback.
    /// - appID: the app's network ID (onboarding / My Devices); 0 = unset.
    ///
    /// Android: `NetworkCopy.dropLine`, same words (NetidDropsLineTest).
    static func dropLine(drops: Int?, heard: Int?, baseID: Int, appID: Int,
                         trackingHealthy: Bool) -> (text: String, warn: Bool)? {
        guard let n = drops, n > 0 else { return nil }
        let packets = n == 1 ? "1 packet" : "\(n) packets"
        if trackingHealthy {
            let from = heard.map { "network ID \($0)" } ?? "other networks"
            return ("Hearing \(packets) from \(from). Normal if another pair is nearby.", false)
        }
        var text = "Network ID mismatch: "
        if let h = heard {
            text += baseID > 0
                ? "this base station is on ID \(baseID) and dropped \(packets) from ID \(h)."
                : "this base station dropped \(packets) from ID \(h)."
        } else {
            text += "\(packets) dropped."
        }
        let moveAll = "tap \"Move all devices to ID \(appID)\" in My Devices."
        if appID <= 0 {
            text += " Give all your devices one network in My Devices."
        } else if baseID > 0 && baseID != appID {
            text += " To move this base station to ID \(appID), tap \"Set Base Station to …\" in Settings ▸ Network, or " + moveAll
        } else {
            text += " Connect to " + (heard == nil ? "the" : "that")
                + " board and tap \"Set Rocket to …\" in Settings ▸ Network, or " + moveAll
        }
        return (text, true)
    }
}
