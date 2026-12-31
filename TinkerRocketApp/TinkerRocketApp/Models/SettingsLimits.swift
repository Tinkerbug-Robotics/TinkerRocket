//
//  SettingsLimits.swift
//  TinkerRocketApp
//
//  What a rocket would refuse (docs/plans/rockets-and-devices.md). Sent a value
//  outside its limits, the flight computer keeps the one it has and says so
//  nowhere the app can rely on. So the app asks here first, and does not send
//  it. Pure. Android twin: SettingsLimits.kt.
//
//  The limits are the firmware's. They are written down once, in
//  tests_cpp/fixtures/app_behavior/settings_limits.json: both apps are tested
//  against it, and a firmware test puts the same values to the firmware's own
//  checks.
//

import Foundation

enum SettingsLimits {

    /// Why a rocket would refuse the values `settings` has for `group`, in the
    /// words of the settings screen. nil: it takes them. A number that is not
    /// finite is refused as one out of range is. nil, too, for the switches and
    /// the choices from a list, and for the pyro channels, which have a rule of
    /// their own (PyroTriggerRule): `refuses` covers those.
    static func refusal(_ group: ConfigGroup, _ settings: RocketProfile) -> String? {
        switch group {
        case .servo: return servo(settings)
        case .pid: return pid(settings)
        case .rollControl: return rollControl(settings)
        case .rollProfile: return rollProfile(settings.rollWaypoints)
        case .flightStabilization: return flightStabilization(settings)
        case .antennaOffset:
            return settings.antennaOffset.isSendable ? nil : "Board X, Y and Z must be within 2000 mm either way"
        case .servoEnable, .gainSchedule, .finLayout, .camera, .imuOrient, .imuRate, .gnssLog, .battery, .pyro:
            return nil
        }
    }

    /// Whether a rocket would refuse the values `settings` has for `group`, the
    /// pyro channels included.
    static func refuses(_ group: ConfigGroup, _ settings: RocketProfile) -> Bool {
        notSentText(group, settings) != nil
    }

    /// What the app says of settings it does not send, the same on Android. nil:
    /// the rocket takes them.
    static func notSentText(_ group: ConfigGroup, _ settings: RocketProfile) -> String? {
        if group == .pyro {
            return PyroTriggerRule.firstRefused(ActiveRocketSyncer.pyroChannels(settings))
                .map { PyroTriggerRule.notSentText(channel: $0) }
        }
        return refusal(group, settings).map {
            "\(group.label) not sent: \($0). Change it in the rocket's settings."
        }
    }

    /// A group the rocket would refuse, and what the app says of it.
    nonisolated struct NotSent: Equatable {
        let group: ConfigGroup
        let why: String
    }

    /// What of `groups` the rocket would refuse with these settings, and why:
    /// the pyro channels first, then in table order. Every text that names what
    /// a board is or would be sent goes by it.
    static func notSent(_ groups: Set<ConfigGroup>, _ settings: RocketProfile) -> [NotSent] {
        (ConfigGroup.ordered(groups.intersection([.pyro])) + ConfigGroup.ordered(groups.subtracting([.pyro])))
            .compactMap { group in notSentText(group, settings).map { NotSent(group: group, why: $0) } }
    }

    /// The same in the settings themselves, under the group's values. The pyro
    /// channels have lines of their own.
    static func refusedText(_ group: ConfigGroup, _ settings: RocketProfile) -> String? {
        refusal(group, settings).map { "\($0.prefix(1).uppercased())\($0.dropFirst()). Not sent until it is changed." }
    }

    // MARK: - The groups
    //
    // Each check says what is in range and not what is out of it: NaN is
    // neither.

    private static func servo(_ s: RocketProfile) -> String? {
        if !(40...400).contains(s.servoHz) { return "Frequency must be 40 to 400 Hz" }
        if s.servoMinUs < 500 || s.servoMaxUs > 2500 || Int(s.servoMaxUs) - Int(s.servoMinUs) < 200 {
            return "Min Pulse and Max Pulse must be 500 to 2500 µs, and at least 200 µs apart"
        }
        if !(s.finTravelDeg >= 2 && s.finTravelDeg.isFinite) { return "Fin Travel must be at least 2°" }
        return nil
    }

    private static func pid(_ s: RocketProfile) -> String? {
        if ![s.pidKp, s.pidKi, s.pidKd].allSatisfy({ $0 >= 0 && $0.isFinite }) {
            return "Kp, Ki and Kd can't be below 0"
        }
        if !(s.pidMinCmd >= -90 && s.pidMinCmd < 0 && isAboveZero(s.pidMaxCmd, upTo: 90)) {
            return "Min Deflection must be below 0 and Max Deflection above 0, up to 90° each way"
        }
        return nil
    }

    private static func rollControl(_ s: RocketProfile) -> String? {
        if !isAboveZero(s.rateCapDps, upTo: 2000) { return "Rate Cap must be above 0, up to 2000°/s" }
        if !isAboveZero(s.kpAngle, upTo: 100) { return "Angle Gain must be above 0, up to 100" }
        if !(0...2000).contains(s.integralSepThreshold) { return "Anti-Windup must be 0 to 2000°/s" }
        if !(0...300).contains(s.rollMinSpeedMps) { return "Activation Speed must be 0 to 300 m/s" }
        return nil
    }

    /// One waypoint after the other, as the flight computer checks them.
    private static func rollProfile(_ waypoints: [RollWaypoint]) -> String? {
        if waypoints.count > 8 { return "it can have 8 waypoints at most" }
        var last: Float = 0
        for w in waypoints {
            if !(last...600).contains(w.timeSeconds) {
                return "each Time must be 0 to 600 s, and not before the one above it"
            }
            if !(abs(w.angleDeg) <= 720) { return "each Angle must be within 720° either way" }
            last = w.timeSeconds
        }
        return nil
    }

    private static func flightStabilization(_ s: RocketProfile) -> String? {
        if !isAboveZero(s.pnNavGain, upTo: 20) { return "Nav Gain must be above 0, up to 20" }
        if !isAboveZero(s.pnMaxAccel, upTo: 200) { return "Max Accel must be above 0, up to 200 m/s²" }
        if !isAboveZero(s.pnAccelToFin, upTo: 100) { return "Accel→Fin must be above 0, up to 100" }
        if !isAboveZero(s.pnMaxFinDeg, upTo: 60) { return "Max Fin must be above 0, up to 60°" }
        if !(0...200).contains(s.pnMinSpeed) { return "Min Speed must be 0 to 200 m/s" }
        if !isAboveZero(s.pnKpPos, upTo: 10) { return "Pos Gain must be above 0, up to 10" }
        if !isAboveZero(s.pnKdVel, upTo: 10) { return "Vel Gain must be above 0, up to 10" }
        if !isAboveZero(s.pnTargetAltM, upTo: .greatestFiniteMagnitude) {
            return "Target Altitude must be above 0"
        }
        if s.pnFlightStabilizationLaw > 1 || s.pnTargetMode > 1 {
            return "its flight stabilization law or target is not one the rocket knows"
        }
        if ![s.pnTiltLimitBoostDeg, s.pnTiltLimitCoastDeg].allSatisfy({ isAboveZero($0, upTo: 60) }) {
            return "the tilt limits must be above 0, up to 60°"
        }
        if s.pnGainFallSpeed != 0 && !(20...400).contains(s.pnGainFallSpeed) {
            return "Gain Falls Above must be 0 (off), or 20 to 400 m/s"
        }
        if !(0...200).contains(s.pnRateDamp) { return "Rate Damping must be 0 to 200" }
        if !(0...200).contains(s.pnBoostTilt) { return "Boost Tilt Hold must be 0 to 200" }
        if !(0...15).contains(s.pnFinPulseDeg) { return "Fin Pulses must be 0 to 15°" }
        // The aim point is read only for the point target.
        if s.pnTargetMode == 1 && !(hypot(s.pnTargetE, s.pnTargetN) <= 100) {
            return "the aim point must be within 100 m of the pad"
        }
        return nil
    }

    private static func isAboveZero(_ value: Float, upTo limit: Float) -> Bool { value > 0 && value <= limit }
}
