//
//  SimBanner.swift
//  TinkerRocketApp
//
//  What the apps say of a simulated flight: the banner over the cards, with
//  its Stop, the tag in a rocket's row, and the sentence before one is started
//  (#2157 T07-S2, GAP-B5).  The banner's look is the views'.
//
//  Android twin: SimBanner.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/pad_warnings.json, words included.
//

import Foundation

enum SimBanner {

    /// In a rocket's row, beside its phase.
    static let tag = "SIM"
    /// The tag for a screen reader.
    static let tagSpoken = "Simulated flight"
    static let stop = "Stop"
    /// What the Stop button is for a screen reader.
    static let stopSpoken = "Stop simulation"

    /// Whether the banner is up: the rocket says a simulation runs, or this
    /// phone has just started one and the rocket has yet to say so.  The start
    /// alone does not outlive a reconnect; the rocket's word does (#393).
    static func isShown(phase: DisplayPhase, started: Bool, _ t: TelemetryData) -> Bool {
        phase != .off && (started || t.sim_active)
    }

    /// The simulated flight has landed.  The flight computer stays in LANDED,
    /// and fires nothing, until Stop.
    static func isFinished(_ t: TelemetryData) -> Bool { t.sim_active && t.state == "LANDED" }

    /// Whether a rocket's row is tagged: the phase and the numbers in it are
    /// those of a real flight.
    static func isTagged(_ t: TelemetryData, phase: DisplayPhase) -> Bool {
        t.sim_active && phase != .off && phase != .waiting && phase != .powerOffSent
    }

    /// `order`: a start or a stop sent through a base station that the rocket
    /// has not been seen to do yet (`RelayOrder`).
    static func title(finished: Bool, order: RelayOrder.Open? = nil) -> String {
        if let order, order.order.on { return RelayOrder.simSent }
        return finished ? "SIM FINISHED" : "SIM MODE"
    }

    static func detail(finished: Bool, order: RelayOrder.Open? = nil) -> String {
        if let line = order?.line { return line.text }
        return finished ? "The simulated flight has landed. Press Stop before you fly."
            : "Simulated flight. The rocket is not moving."
    }

    /// Said before one is started, in the question and on the page.
    static let beforeStart = "After it lands, press Stop on the SIM banner: until then the rocket is not ready to fly."
}
