//
//  GnssReadout.swift
//  TinkerRocketApp
//
//  What the GNSS page says about the receiver, from telemetry: which receiver
//  the flight computer found, the satellites in its fix, what it tracks and
//  how good the fix's geometry is. The pad survey below it is the 0xD0
//  frame's, worded by PadCalStatus. Kept out of the view so the wording can be
//  tested. Android twin: GnssReadout, word for word.
//

import Foundation

nonisolated enum GnssReadout {

    /// The Receiver section, top to bottom.
    ///   - receiver: the flight computer's receiver name (the fc_identity
    ///     readback), nil or empty when not known.
    static func receiverRows(_ t: TelemetryData, receiver: String?) -> [PadCalStatus.Row] {
        var rows: [PadCalStatus.Row] = []
        if let receiver, !receiver.isEmpty {
            rows.append(.init(label: "Receiver", value: receiver))
        }
        rows.append(.init(label: "In the fix", value: "\(t.num_sats)"))
        // "gt" comes only while there is no fix, so this row shows only then.
        if let tracking = t.gnssTracking {
            rows.append(.init(label: "Tracked", value: tracking.sats > 0
                ? "\(tracking.sats), strongest \(tracking.strongestDbHz) dB-Hz" : "0"))
        }
        // The firmware zeroes the whole GNSS block without a fix, so GDOP is
        // read only with one.
        if t.num_sats > 0, let gdop = t.gdop {
            rows.append(.init(label: "GDOP", value: String(format: "%.1f", gdop)))
        }
        return rows
    }

    /// Under the Receiver section, on a rocket whose 0xD0 frames say it runs
    /// no raw-GNSS filter, so the page has no pad survey to show.
    static let noSurveyText = "This rocket's receiver runs no pad survey."
}
