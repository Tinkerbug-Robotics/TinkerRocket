//
//  PadVerdict.swift
//  TinkerRocketApp
//
//  What a rocket's pinned row says about it: which part of the flight it is
//  in, and whether it may be flown, with the reasons in words.
//
//  Every screen that shows a verdict shows this one (docs/design-language.md,
//  "The pinned rows").  Android twin: PadVerdict.kt.  Both apps run the cases
//  in tests_cpp/fixtures/app_behavior/pinned_rows.json, words included.
//

import Foundation

/// How a value is coloured. `neutral` is plain text: a slot has colour only
/// when something is wrong.
enum StatusLevel: String {
    case neutral, ok, caution, stop
}

/// The part of the flight a rocket is in, in the dashboard's words. Voice and
/// the app's rules keep the firmware's own state words.
enum DisplayPhase: String, CaseIterable {
    case waiting, off, starting, calibrating, onPad, boost, coast, descent, landed, unknown

    /// `relayed`: heard through a base station. The power state is not sent
    /// over LoRa, so only a direct link can say a rocket is off.
    static func of(_ t: TelemetryData, relayed: Bool) -> DisplayPhase {
        if !relayed && t.flags_received && !t.pwr_pin_on { return .off }
        switch t.state {
        case "READY", "PRELAUNCH":          return .onPad
        case "INFLIGHT":
            if t.past_apogee { return .descent }
            return t.burnout_flag ? .coast : .boost
        case "LANDED":                      return .landed
        case "INITIALIZATION", "INIT":      return .starting
        case "MAG_CAL":                     return .calibrating
        default:                            return t.state_received ? .unknown : .waiting
        }
    }

    var word: String {
        switch self {
        case .waiting:     return "WAITING"
        case .off:         return "OFF"
        case .starting:    return "STARTING"
        case .calibrating: return "CALIBRATING"
        case .onPad:       return "ON PAD"
        case .boost:       return "BOOST"
        case .coast:       return "COAST"
        case .descent:     return "DESCENT"
        case .landed:      return "LANDED"
        case .unknown:     return "UNKNOWN"
        }
    }

    /// In the air, from launch to landing.
    var inFlight: Bool { self == .boost || self == .coast || self == .descent }
}

/// Whether the rocket may be flown, and why not.
///
/// It never says "ready" where `TelemetryData.flightReadiness` does not: the
/// two read the same health bits, and this adds what those bits cannot say
/// (no channel enabled, pyro settings the board does not have, a fault trip).
struct PadVerdict: Equatable {

    /// One thing that keeps the rocket from being ready. `short` is for the
    /// pinned row, `long` for the Readiness card under it.
    struct Reason: Equatable {
        let level: StatusLevel
        let short: String
        let long: String
    }

    /// Whether the board has the pyro settings of its rocket.
    enum PyroSettings: String { case onBoard, sending, notSent }

    let level: StatusLevel
    let headline: String
    /// The whole sentence, where the headline is a short form of it.
    let detail: String?
    /// Red ones first; the headline carries the first.
    let reasons: [Reason]

    /// The headline without its reason, for a row with one line.
    var brief: String { headline.components(separatedBy: " — ").first ?? headline }

    /// The count beside the headline: reasons it does not name.
    var more: Int { max(0, reasons.count - 1) }

    /// - Parameters:
    ///   - staleAgeSec: age of the newest frame while the stream is not live,
    ///     else nil. The verdict is held then, not repeated (#836).
    ///   - pyroSettings: of a relayed board only what this phone still owes it
    ///     (`RocketProfileStore.pyroSettings`): a base station cannot tell.
    ///   - noPyroOnPurpose: the rocket's own settings have all four channels
    ///     off, so flying without charges is what the user chose.
    static func of(_ t: TelemetryData, relayed: Bool, staleAgeSec: TimeInterval? = nil,
                   pyroSettings: PyroSettings = .onBoard,
                   noPyroOnPurpose: Bool = false) -> PadVerdict {
        if let staleAgeSec {
            return plain(.neutral, staleAgeSec.isFinite
                ? "Held — data \(RocketFreshness.ageText(staleAgeSec)) old"
                : "Held — no telemetry received")
        }
        switch DisplayPhase.of(t, relayed: relayed) {
        case .off:
            return plain(.neutral, "Flight computer off",
                         "The flight computer is off, so no channel can fire.")
        case .boost, .coast, .descent:
            return plain(.neutral, "In flight")
        case .landed:
            return landed(t, relayed: relayed)
        case .starting:
            return plain(.stop, "Do not fly — starting")
        case .calibrating:
            return plain(.stop, "Do not fly — calibrating", "The magnetometer calibration is running.")
        case .unknown:
            return plain(.stop, "Do not fly — state unknown",
                         "The rocket reports a state this app does not know.")
        case .waiting, .onPad:
            guard t.hasSensorHealth else { return plain(.neutral, "Waiting for telemetry…") }
        }

        let reasons = padReasons(t, relayed: relayed, pyroSettings: pyroSettings,
                                 noPyroOnPurpose: noPyroOnPurpose)
        guard let first = reasons.first else {
            return plain(.ok, "Ready to fly",
                         enabledChannels(t).isEmpty ? "No pyro channel is enabled, as this rocket is set up." : nil)
        }
        return PadVerdict(level: first.level,
                          headline: (first.level == .stop ? "Do not fly — " : "Not ready — ") + first.short,
                          detail: nil, reasons: reasons)
    }

    private static func plain(_ level: StatusLevel, _ headline: String, _ detail: String? = nil) -> PadVerdict {
        PadVerdict(level: level, headline: headline, detail: detail, reasons: [])
    }

    // MARK: - After landing

    /// Orange, not red: the lock is there to protect whoever walks up to it.
    /// Red is kept for a charge that is still live.
    private static func landed(_ t: TelemetryData, relayed: Bool) -> PadVerdict {
        if t.sim_active {
            return plain(.caution, "Do not fly — sim landed",
                         "Do not fly — the sim's LANDED: press Stop on the SIM banner to re-arm")
        }
        let lock = "Do not fly — LANDED: power-cycle to re-arm"
        let unfired = unfiredChannels(t, relayed: relayed)
        guard let live = unfired.first else { return plain(.caution, "Do not fly — LANDED", lock) }
        let names = unfired.map { "CH\($0)" }.joined(separator: ", ")
        return PadVerdict(level: .stop, headline: "Do not fly — CH\(live) not fired", detail: lock, reasons: [
            Reason(level: .stop, short: "CH\(live) not fired",
                   long: "\(names) did not fire: the charge may still be live. Keep clear of it, and power the rocket"
                       + " off before you touch it."),
        ])
    }

    /// Enabled channels that never fired, once the flight is over. Whether a
    /// channel fired is not sent over LoRa, and a sim fires nothing.
    static func unfiredChannels(_ t: TelemetryData, relayed: Bool) -> [Int] {
        guard !relayed, !t.sim_active, t.state == "LANDED" else { return [] }
        return enabledChannels(t).filter { !t.pyroFired(channel: $0) }
    }

    /// Heard over the radio, so nobody can say which of its charges fired. Not
    /// of a rocket that flew without any.
    static func firedUnknown(_ t: TelemetryData, relayed: Bool) -> Bool {
        relayed && !t.sim_active && !(t.hasSensorHealth && enabledChannels(t).isEmpty)
    }

    /// The channels the flight computer has enabled for this flight.
    static func enabledChannels(_ t: TelemetryData) -> [Int] {
        (1...4).filter { t.pyroHealth(channel: $0) != .na }
    }

    /// Volts to a tenth, rounded down: 6.96 V must not read "7.0 V" beside a
    /// line saying it is under 7.0 V.
    static func voltsText(_ volts: Float) -> String {
        String(format: "%.1f V", (Double(volts) * 10 + 0.01).rounded(.down) / 10)
    }

    // MARK: - On the pad

    /// Red before orange, and each in the order of the health dots
    /// (`TelemetryData.sensorHealthRows`).
    private static func padReasons(_ t: TelemetryData, relayed: Bool, pyroSettings: PyroSettings,
                                   noPyroOnPurpose: Bool) -> [Reason] {
        var red: [Reason] = [], orange: [Reason] = []
        func stop(_ short: String, _ long: String) { red.append(Reason(level: .stop, short: short, long: long)) }
        func wait(_ short: String, _ long: String) {
            orange.append(Reason(level: .caution, short: short, long: long))
        }

        // Pyro. A channel is also bad when its stored trigger is not one the
        // flight computer accepts; its measured continuity tells the two apart.
        let enabled = enabledChannels(t)
        for ch in enabled {
            switch t.pyroHealth(channel: ch) {
            case .bad where t.pyroMeasuredContinuity(channel: ch) == .ok:
                stop("CH\(ch) trigger invalid",
                     "CH\(ch): the trigger stored on the flight computer is not valid, so the channel will not fire."
                         + " Set it again in Settings › Pyro.")
            case .bad:
                stop("CH\(ch) open", "CH\(ch) open: no continuity. Check both igniter leads and CMN.")
            case .degraded:
                wait("CH\(ch) not read", "CH\(ch): continuity not read yet. Wait a second or tap Test Continuity.")
            case .ok, .na:
                break
            }
        }
        if !relayed, let fault = t.pyroFaultAdvisoryText { stop("pyro fault trip", fault) }
        switch pyroSettings {
        case .onBoard:
            break
        case .sending:
            wait("sending pyro settings", "The rocket's pyro settings are on their way to the board.")
        case .notSent:
            stop("pyro not sent", "The board does not have this rocket's pyro settings, so it may fire at the wrong"
                + " moment or not at all.")
        }
        if enabled.isEmpty && !noPyroOnPurpose {
            wait("no pyro enabled",
                 "The flight computer has no pyro channel enabled, so it will fire nothing. For motor ejection, set"
                     + " every channel to Disabled in Settings › Pyro and send that to the board. Otherwise enable your"
                     + " channels.")
        }

        // Battery: 7.0 and 7.2 V are the firmware's own limits (shBatteryState).
        let volts = t.voltage.map(voltsText)
        switch t.battHealth {
        case .ok:
            break
        case .bad:
            if let high = t.batteryHighAdvisoryText {
                stop("battery too high", high)
            } else {
                stop(volts.map { "battery \($0)" } ?? "battery low",
                     (volts.map { "Battery \($0), " } ?? "The battery is ") + "under the 7.0 V minimum. Charge or change the pack.")
            }
        case .degraded:
            wait(volts.map { "battery \($0)" } ?? "battery low",
                 (volts.map { "Battery \($0) is" } ?? "The battery is") + " low. Ready starts at 7.2 V.")
        case .na:
            wait("no battery reading", "No battery voltage yet. Connect the flight battery.")
        }

        switch t.storageHealth {
        case .bad:
            stop("log storage", "Flight log storage is full or not working, so this flight would not be recorded. Delete"
                + " old flights in Files. If it stays red, power the rocket off and on.")
        case .degraded:
            wait("log storage low", "Flight log storage is low, so a long flight's log could be cut short. Download and"
                + " delete old flights in Files.")
        case .ok, .na:
            break
        }

        // In order of cause: the navigation filter waits for the fix.
        if t.gnssHealth != .ok {
            if t.gnssAbsentMode {
                wait("no GNSS module", "The flight computer cannot hear its GNSS module.")
            } else if t.gnssHealth == .degraded {
                wait("GNSS fix weak", "The GNSS fix is weak or has stopped updating. Give it open sky.")
            } else {
                wait("no GNSS fix", (t.num_sats_received
                    ? "GNSS: no fix yet, \(t.num_sats) satellites in use." : "GNSS: no fix yet.") + " Give it open sky.")
            }
        }
        switch t.ekfHealth {
        case .ok:
            break
        case .degraded:
            wait("nav settling", "The navigation filter is still settling. Keep the rocket still.")
        case .bad, .na:
            wait("nav starting", "The navigation filter has not started. It needs a GNSS fix first.")
        }
        if t.mountHealth != .na && t.mountHealth != .ok {
            wait("mounting not confirmed", TelemetryData.mountHealthDetail(t.mountHealth) ?? "")
        }

        // Almost never wrong, so last.
        for (name, health) in [("IMU", t.imuHealth), ("barometer", t.baroHealth)] where health != .ok {
            if health == .bad {
                stop("\(name) failed", "The \(name) is not reporting. Power the rocket off and on. Do not fly if it"
                    + " stays red.")
            } else {
                wait("\(name) not ready", "The \(name) is not ready yet. If this stays, power the rocket off and on.")
            }
        }
        return red + orange
    }
}
