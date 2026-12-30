//
//  RadioPyroReport.swift
//  TinkerRocketApp
//
//  What a rocket said over the radio of its charges, as a base station passes
//  its last word on ("pr", #2157).  The bits are the firmware's
//  (LoraPyroReport.h, and docs/architecture/protocols.md).
//
//  Android twin: RadioPyroReport.kt.
//

import Foundation

struct RadioPyroReport: Equatable {
    let bits: Int

    /// The flight computer's word is fresh. Without it the fired bits are 0 and
    /// say nothing.
    var isCurrent: Bool { bits & 0x010 != 0 }
    /// The out computer cut a pulse short for its current since it started. Its
    /// own knowledge, so it holds whatever `isCurrent` says.
    var faultTrip: Bool { bits & 0x020 != 0 }
    /// Sent after the landing, so a channel it does not name was not fired.
    var isFinal: Bool { isCurrent && bits & 0x100 != 0 }

    /// The flight computer sent the channel's pulse, which does not say that
    /// the charge burned.
    func fired(channel: Int) -> Bool {
        (1...4).contains(channel) && isCurrent && bits & (1 << (channel - 1)) != 0
    }
}
