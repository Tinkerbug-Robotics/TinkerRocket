//
//  PyroMain.swift
//  TinkerRocketApp
//
//  A rocket has one main deploy height (#2157 `T09-S5`, decided 2026-12-28):
//  that of the pyro channel that fires on altitude. Without one it is free to
//  set, for a chute release. `RocketProfileStore` keeps the rocket's number in
//  step. Android: PyroMain.kt; the cases are in
//  tests_cpp/fixtures/app_behavior/main_deploy.json.
//

import Foundation

/// The channel that puts the main out, and where.
struct PyroMain: Equatable {
    /// 1 to 4.
    let channel: Int
    /// Above the pad.
    let altitudeM: Double

    /// As the rocket's main deploy height is stored and shown.
    var altitudeFt: Double { (altitudeM / 0.3048 * 10).rounded() / 10 }

    /// Under the height, where it cannot be typed over.
    var source: String { "From CH\(channel), which fires at this height. Change it there." }
}

extension RocketProfile {
    /// The highest channel that is on and fires on altitude: a lower one is a
    /// backup. An ascent channel (staging, air start) is never the main, nor one
    /// set lower than the rocket accepts, which never fires.
    var pyroMain: PyroMain? {
        let channels = [(pyro1Enabled, pyro1TriggerMode, pyro1TriggerValue), (pyro2Enabled, pyro2TriggerMode, pyro2TriggerValue),
                        (pyro3Enabled, pyro3TriggerMode, pyro3TriggerValue), (pyro4Enabled, pyro4TriggerMode, pyro4TriggerValue)]
        var main: PyroMain?
        for (i, (enabled, mode, value)) in channels.enumerated()
        where enabled && mode == PyroTriggerRule.modeAltitudeOnDescent && value >= PyroTriggerRule.minAltitudeMeters
            && Double(value) > main?.altitudeM ?? 0 {
            main = PyroMain(channel: i + 1, altitudeM: Double(value))
        }
        return main
    }
}
