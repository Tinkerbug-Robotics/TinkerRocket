//
//  AboveApogee.swift
//  TinkerRocketApp
//
//  A pyro channel that fires on altitude on the way down, set higher than the
//  rocket is expected to fly (#2157 `T09-S7`). The board fires it as soon as it
//  has seen apogee: at the top, with the drogue or in its place. Mostly a height
//  in the wrong unit, or a rocket that got a smaller motor.
//
//  The expected apogee is the flier's own number, on the rocket's page under
//  Recovery, so the line names it and says where it is: a wrong one is seen to
//  be the cause. It is advice. It holds up no Save and is no part of the pad
//  verdict. Android twin: AboveApogee.kt. Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/checklist.json.
//

import Foundation

nonisolated enum AboveApogee {
    private static let where_ = "The expected apogee is on the rocket\u{2019}s page, under Recovery."

    /// Under the height on the channel's page, or nil.
    static func editorLine(_ channel: PyroChannelConfig?, apogeeFt: Double?, units: UnitSystem) -> String? {
        guard let channel, let apogeeFt, isAbove(channel, apogeeFt) else { return nil }
        return "Above this rocket\u{2019}s expected apogee (\(text(apogeeFt, units))), so it would fire at apogee. \(where_)"
    }

    /// On the checklist, for the channels that are set so, or nil.
    static func checklistLine(_ channels: [PyroChannelConfig], apogeeFt: Double?, units: UnitSystem) -> String? {
        guard let apogeeFt else { return nil }
        let names = channels.indices.filter { isAbove(channels[$0], apogeeFt) }.map { "CH\($0 + 1)" }
        guard let last = names.last else { return nil }
        let subject = names.count == 1 ? "\(last) is" : names.dropLast().joined(separator: ", ") + " and \(last) are"
        return "\(subject) set above the expected apogee (\(text(apogeeFt, units))), so \(names.count == 1 ? "it" : "they")"
            + " would fire at apogee. \(where_)"
    }

    /// Not at the same height: a number typed in feet comes back a hair off.
    private static func isAbove(_ c: PyroChannelConfig, _ apogeeFt: Double) -> Bool {
        c.enabled && c.mode == PyroTriggerRule.modeAltitudeOnDescent && Double(c.value) > apogeeFt * 0.3048 + 0.1
    }

    private static func text(_ ft: Double, _ units: UnitSystem) -> String {
        String(format: "%.0f ", units == .metric ? ft * 0.3048 : ft) + UnitFormatter.altitudeUnit(units)
    }
}
