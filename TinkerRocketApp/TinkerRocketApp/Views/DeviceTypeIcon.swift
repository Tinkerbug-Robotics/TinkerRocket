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

    /// The footer of a device's Settings ▸ Network section.  Android:
    /// `NetworkCopy.settingsFooter`, same words.
    static func settingsFooter(mismatch: Bool) -> String {
        mismatch
            ? deviceMismatchWarning + " Tap \"Set device to …\" to move it to your network."
            : sameNetworkExplainer + " Rename your network in My Devices."
    }

    /// The base station's line for the LoRa frames it dropped because they
    /// carry another network ID ("nidd", and since 2026-12-11 the ID itself,
    /// "nidh"), and whether it is a warning; nil when nothing was dropped.
    ///
    /// While the base station tracks its rocket, another pair nearby is
    /// normal traffic (#390), so that reads as information.  With no rocket
    /// heard it is the fault the counter exists for, and the line names both
    /// IDs and the fix: the 2026-12-11 bench (rocket 153, base station 240)
    /// found "Set device to …" only by searching for it.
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
            text += " To move this base station to ID \(appID), tap \"Set device to …\" in Settings ▸ Network, or " + moveAll
        } else {
            text += " Connect to " + (heard == nil ? "the" : "that")
                + " board and tap \"Set device to …\" in its Settings ▸ Network, or " + moveAll
        }
        return (text, true)
    }
}
