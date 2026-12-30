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
    /// Not from a frame: the link dropped after a confirmed Power Off, and
    /// nobody has seen what came of it (`LostLink.poweringOff`).
    case powerOffSent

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
        case .powerOffSent: return "—"
        }
    }

    /// In the air, from launch to landing.
    var inFlight: Bool { self == .boost || self == .coast || self == .descent }
}

/// Whether the rocket may be flown, and why not.
///
/// What each colour means (owner, 2026-12-28, #2157). Red: a charge may not
/// fire or the flight computer cannot fly the rocket, and waiting will not fix
/// it. Orange: still coming, weak, or up to the flier. Green only on live data
/// in PRELAUNCH, with nothing red or orange. No pyro channel enabled is no
/// fault: many rockets fly that way.
///
/// It never says "ready" where `TelemetryData.flightReadiness` does not: the
/// two read the same health bits, and this adds what those bits cannot say.
struct PadVerdict: Equatable {

    /// One thing that keeps the rocket from being ready. `short` is for the
    /// bar in the pinned row, `long` for the list that opens under it, and
    /// `why` and `fix` apart for the page of the health dot it is `about`
    /// (`DotDetail`).
    struct Reason: Equatable {
        let level: StatusLevel
        let short: String
        let why: String
        /// What to do, or "" where nothing can be done or `why` says it.
        var fix = ""
        /// The name of the dot it colours, "Pyro" for every channel's.
        var about: String?

        var long: String { fix.isEmpty ? why : why + " " + fix }
    }

    /// Whether the board has the pyro settings of its rocket.
    enum PyroSettings: String { case onBoard, sending, notSent }

    /// What the phone knows of the board and none of its frames says.
    struct Known: Equatable {
        /// Of a relayed board only what this phone still owes it
        /// (`RocketProfileStore.pyroSettings`): a base station cannot tell.
        var pyroSettings: PyroSettings = .onBoard
        /// The base station may be hearing two boards on its Board ID.
        var sharesID = false
        /// Its two computers do not run one firmware, as after an update that
        /// stopped half-way. Only its own link says which each one runs.
        var firmware: BoardFirmware?
        /// Whether the board has a magnetometer calibration, nil while nobody
        /// has said.
        var magCalibrated: Bool?
        /// The rocket steers with fins (`AppFeatures.finControl`), so what
        /// keeps flight stabilization off is worth saying.
        var steers = false
        /// What the board is, nil while that is not known: a Beetle V3 needs
        /// more volts to start than a LiFePO4 pack has.
        var family: BoardFamily?
    }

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

    /// The short form of the pyro fault trip's reason, which the Attention list
    /// then leaves out (`PadNotes`).
    static let faultTrip = "pyro fault trip"

    /// Under the health dots of a relayed rocket: what no reason can name there.
    static func notOverRadio(_ t: TelemetryData) -> String {
        t.radioPyro == nil ? "Not checked over the radio: pyro fault protection, hold-up capacitor, calibration."
            : "Not checked over the radio: hold-up capacitor, calibration."
    }

    /// The health dots under the verdict. For a pyro channel the board's own
    /// word is only that a charge is connected, by the settings it has. While
    /// those are not the rocket's, its dot is as red or orange as the verdict: a
    /// green one beside "pyro not sent" read as good (user, 2026-12-28). Nor is
    /// it green on USB power alone, where the reading proves nothing.
    static func healthRows(_ t: TelemetryData, pyroSettings: PyroSettings) -> [TelemetryData.SensorHealthRow] {
        t.sensorHealthRows.map { row in
            guard row.name.hasPrefix("Pyro") else { return row }
            switch pyroSettings {
            case .onBoard:
                return row.state == .ok && noFlightBattery(t) ? .init(name: row.name, state: .degraded) : row
            case .sending where row.state == .bad: return row
            case .sending:                         return .init(name: row.name, state: .degraded)
            case .notSent:                         return .init(name: row.name, state: .bad)
            }
        }
    }

    static let powerOffSent = plain(.caution, LinkLoss.powerOffSent, LinkLoss.notSeenOff)

    /// - Parameter staleAgeSec: age of the newest frame while the stream is
    ///   not live, else nil. The verdict is held then, not repeated (#836).
    static func of(_ t: TelemetryData, relayed: Bool, staleAgeSec: TimeInterval? = nil,
                   known: Known = Known()) -> PadVerdict {
        if let staleAgeSec {
            return plain(.neutral, staleAgeSec.isFinite
                ? "Held — data \(RocketFreshness.ageText(staleAgeSec)) old"
                : "Held — no telemetry received")
        }
        let phase = DisplayPhase.of(t, relayed: relayed)
        let waiting = plain(.neutral, "Waiting for telemetry…")
        switch phase {
        case .off:
            return plain(.neutral, "Flight computer off",
                         "The flight computer is off, so no channel can fire.")
        case .boost, .coast, .descent:
            return plain(.neutral, "In flight")
        case .landed:
            return landed(t, relayed: relayed)
        case .starting:
            return startUpFailure(t, relayed: relayed).map { plain(.stop, "Do not fly — start-up failed", $0) }
                ?? plain(.caution, "Not ready — starting")
        case .calibrating:
            return plain(.caution, "Not ready — calibrating", "The magnetometer calibration is running.")
        case .unknown:
            return plain(.stop, "Do not fly — state unknown",
                         "The rocket reports a state this app does not know.")
        case .powerOffSent:
            return powerOffSent
        case .waiting, .onPad:
            guard t.hasSensorHealth else { return waiting }
        }

        let reasons = padReasons(t, relayed: relayed, known: known)
        // With no state in the frame nothing says it is in PRELAUNCH.
        guard let first = reasons.first else { return phase == .waiting ? waiting : plain(.ok, "Ready to fly") }
        return PadVerdict(level: first.level,
                          headline: (first.level == .stop ? "Do not fly — " : "Not ready — ") + first.short,
                          detail: nil, reasons: reasons)
    }

    private static func plain(_ level: StatusLevel, _ headline: String, _ detail: String? = nil) -> PadVerdict {
        PadVerdict(level: level, headline: headline, detail: detail, reasons: [])
    }

    /// Why the flight computer will not finish starting, or nil while it may.
    /// Its boot steps are not sent over LoRa.
    private static func startUpFailure(_ t: TelemetryData, relayed: Bool) -> String? {
        switch relayed ? nil : t.fcBootProgress?.knownStep {
        case .rescue:
            return "The flight computer could not start and is waiting for new firmware. Update it in Settings › Firmware."
        case .noFlightLoop:
            return "The flight computer started, but the part that flies the rocket did not. It needs new firmware"
                + " over USB."
        default:
            return nil
        }
    }

    // MARK: - After landing

    /// Orange, not red: the lock is there to protect whoever walks up to it.
    /// Red is kept for a charge that is still live.
    private static func landed(_ t: TelemetryData, relayed: Bool) -> PadVerdict {
        if t.sim_active {
            return plain(.caution, "Do not fly — sim landed",
                         "Do not fly — the sim's LANDED: press Stop on the SIM banner to re-arm")
        }
        let lock = "Do not fly — LANDED: restart the flight computer to re-arm"
        let unfired = unfiredChannels(t, relayed: relayed)
        guard let live = unfired.first else { return plain(.caution, "Do not fly — LANDED", lock) }
        let names = unfired.map { "CH\($0)" }.joined(separator: ", ")
        return PadVerdict(level: .stop, headline: "Do not fly — CH\(live) not fired", detail: lock, reasons: [
            Reason(level: .stop, short: "CH\(live) not fired",
                   why: "\(names) did not fire: the charge may still be live.",
                   // Power Off is not sent over the radio, and after a landing
                   // the radio may be all there is (owner, 2026-12-28).
                   fix: relayed ? "Keep clear of it." : "Keep clear of it, and power off the flight computer before you touch it."),
        ])
    }

    /// The channels whose pulse the flight computer sent: its own word, or the
    /// last one a base station heard.
    static func firedChannels(_ t: TelemetryData, relayed: Bool) -> [Int] {
        (1...4).filter { relayed ? t.radioPyro?.fired(channel: $0) ?? false : t.pyroFired(channel: $0) }
    }

    /// Enabled channels that never fired, once the flight is over; a sim fires
    /// nothing. Through a base station only the rocket's own word from after
    /// the landing counts (owner, 2026-12-28).
    static func unfiredChannels(_ t: TelemetryData, relayed: Bool) -> [Int] {
        guard !t.sim_active, t.state == "LANDED", !relayed || t.radioPyro?.isFinal == true else { return [] }
        let fired = firedChannels(t, relayed: relayed)
        return enabledChannels(t).filter { !fired.contains($0) }
    }

    /// The channels of a relayed rocket that flew of which nobody can say
    /// whether they fired: it has not reported it (older firmware, or nothing
    /// was heard), or it went silent before its last word on it. None of a
    /// rocket that flew without any.
    ///
    /// - Parameter lost: nothing more is heard of it, so one that had not
    ///   fired yet may have since.
    static func firedUnknown(_ t: TelemetryData, relayed: Bool, lost: Bool) -> [Int] {
        guard relayed, !t.sim_active else { return [] }
        // Without a health word nobody knows which channels are enabled.
        let mayHave = t.hasSensorHealth ? enabledChannels(t) : Array(1...4)
        guard let report = t.radioPyro, report.isCurrent else { return mayHave }
        let rest = mayHave.filter { !report.fired(channel: $0) }
        if t.state == "LANDED" { return report.isFinal && t.hasSensorHealth ? [] : rest }
        return lost ? rest : []
    }

    /// The channels the flight computer has enabled for this flight.
    static func enabledChannels(_ t: TelemetryData) -> [Int] {
        (1...4).filter { t.pyroHealth(channel: $0) != .na }
    }

    /// A charge is wired to the channel and nothing will fire it. The board
    /// measures every channel, enabled or not.
    ///
    /// A sim is flown on the bench.
    static func wiredNotEnabled(_ t: TelemetryData, channel: Int) -> Bool {
        t.hasSensorHealth && t.pyroHealth(channel: channel) == .na && t.pyroMeasuredContinuity(channel: channel) == .ok
            && !noFlightBattery(t) && !t.sim_active
    }

    /// On USB power alone every channel measures as connected, so it takes a
    /// battery reading to believe one.
    static func noFlightBattery(_ t: TelemetryData) -> Bool { t.hasSensorHealth && t.battHealth == .na }

    /// Volts to a tenth, rounded down: 6.96 V must not read "7.0 V" beside a
    /// line saying it is under 7.0 V.
    static func voltsText(_ volts: Float) -> String {
        String(format: "%.1f V", (Double(volts) * 10 + 0.01).rounded(.down) / 10)
    }

    /// A battery's charge for a row, whole and rounded down as the volts are.
    static func percentText(_ soc: Float) -> String { "\(Int(min(100, max(0, soc))))%" }

    // MARK: - On the pad

    /// Red before orange. Each begins with what makes the rest doubtful, and
    /// goes on in the order of the health dots (`TelemetryData.sensorHealthRows`).
    static func padReasons(_ t: TelemetryData, relayed: Bool, known: Known) -> [Reason] {
        var red: [Reason] = [], orange: [Reason] = []
        func stop(_ about: String?, _ short: String, _ why: String, _ fix: String = "") {
            red.append(Reason(level: .stop, short: short, why: why, fix: fix, about: about))
        }
        func wait(_ about: String?, _ short: String, _ why: String, _ fix: String = "") {
            orange.append(Reason(level: .caution, short: short, why: why, fix: fix, about: about))
        }

        if t.sim_active {
            wait(nil, "simulation running", "A simulation is running, so these readings are not the rocket's own.",
                 "Press Stop on the SIM banner before you fly.")
        }
        if relayed && known.sharesID {
            wait(nil, "two boards, one ID",
                 "Two boards may be using the same board ID, so these readings may come from either one.",
                 "Give one of them a different ID in My Devices.")
        }
        if !relayed, t.selfPowered { stop(nil, RestoredFlight.short, RestoredFlight.why, RestoredFlight.fix) }
        if !relayed, let firmware = known.firmware {
            wait(nil, firmware.short, firmware.why, firmware.fix)
        }

        // Pyro. A channel is also bad when its stored trigger is not one the
        // flight computer accepts; its measured continuity tells the two apart.
        for ch in 1...4 {
            switch t.pyroHealth(channel: ch) {
            case .bad where t.pyroMeasuredContinuity(channel: ch) == .ok:
                stop("Pyro \(ch)", "CH\(ch) trigger invalid",
                     "CH\(ch): the trigger stored on the flight computer is not valid, so the channel will not fire.",
                     "Set it again in Settings › Pyro Channels.")
            case .bad:
                stop("Pyro \(ch)", "CH\(ch) open", "CH\(ch) open: no continuity.",
                     "Check both leads and CMN. Not used? Set it to not enabled.")
            case .degraded:
                wait("Pyro \(ch)", "CH\(ch) not read", "CH\(ch): continuity not read yet.",
                     "Wait a few seconds: the flight computer reads it by itself.")
            case .na where wiredNotEnabled(t, channel: ch):
                stop("Pyro \(ch)", "CH\(ch) not enabled",
                     "CH\(ch) has a charge wired to it but is not enabled, so it will not fire.",
                     "Enable it in Settings › Pyro Channels, or unplug the charge.")
            case .ok, .na:
                break
            }
        }
        if let fault = t.pyroFaultAdvisoryText { stop(nil, faultTrip, fault) }
        switch known.pyroSettings {
        case .onBoard:
            break
        case .sending:
            wait("Pyro", "sending pyro settings", "The rocket's pyro settings are on their way to the board.")
        case .notSent:
            stop("Pyro", "pyro not sent", "The board does not have this rocket's pyro settings, so it may fire at the"
                + " wrong moment or not at all.")
        }

        // Battery, by the limits of its type (`BatteryType`, the firmware's own).
        let volts = t.voltage.map(voltsText), type = t.batteryCode.type
        switch t.battHealth {
        case .ok:
            break
        case .bad:
            if let high = t.batteryHighAdvisoryText {
                stop("Battery", "battery too high", high)
            } else if t.batteryCode == .lifepo4Unfit {
                stop("Battery", "wrong battery type", BatteryText.unfit(family: known.family))
            } else {
                stop("Battery", volts.map { "battery \($0)" } ?? "battery low",
                     (volts.map { "Battery \($0), " } ?? "The battery is ") + "under the \(voltsText(type.minVolts)) minimum.",
                     "Charge or change the pack.")
            }
        case .degraded where t.isNotItsBatteryType:
            wait("Battery", "check battery type", BatteryText.notLifepo4, BatteryText.checkTheType)
        case .degraded:
            wait("Battery", volts.map { "battery \($0)" } ?? "battery low",
                 (volts.map { "Battery \($0) is" } ?? "The battery is") + " low. Ready starts at \(voltsText(type.readyVolts)).",
                 "Charge or change the pack.")
        case .na:
            wait("Battery", "no battery reading", "No battery voltage yet.", "Connect the flight battery.")
        }

        switch t.storageHealth {
        case .bad:
            wait("Storage", "won't be recorded",
                 "Flight log storage is full or not working, so this flight won't be recorded.",
                 "Delete old flights in Files. If that does not help, restart the flight computer.")
        case .degraded:
            wait("Storage", "log storage low",
                 "Flight log storage is low, so a long flight's log could be cut short.",
                 "Download and delete old flights in Files.")
        case .ok, .na:
            break
        }

        // In order of cause: the navigation filter waits for the fix.
        if t.gnssHealth != .ok {
            let reason = t.noGnssReason
            if reason == .noAnswer {
                wait("GNSS", "GNSS not answering", "The GNSS module does not answer the flight computer.",
                     "Restart the flight computer. If that does not help, the module may be faulty or unplugged.")
            } else if reason == .leftOut {
                wait("GNSS", "GNSS off", "The flight computer started without its GNSS module, as it does after a crash.",
                     "Restart the flight computer.")
            } else if t.gnssHealth == .degraded {
                wait("GNSS", "GNSS fix weak", "The GNSS fix is weak or has stopped updating.", "Give it open sky.")
            } else {
                let count = t.gnssTrackingLine ?? (t.num_sats_received ? "\(t.num_sats) satellites in use" : nil)
                // The flight computer has given up waiting and does not say why
                // (older firmware). What a receiver tracks proves that it
                // answers; without that nobody can tell.
                let faulty = t.gnssAbsentMode && reason == nil && t.gnssTrackingLine == nil
                wait("GNSS", "no GNSS fix",
                     (reason == .noFix ? "The GNSS module answers but has no fix yet" : "GNSS: no fix yet")
                         + (count.map { ", \($0)" } ?? "") + ".",
                     "Give it open sky." + (faulty ? " If that does not help, the module may be faulty." : ""))
            }
        }
        switch t.ekfHealth {
        case .ok:
            break
        case .degraded:
            wait("Nav", "nav settling", "The navigation filter is still settling.", "Keep the rocket still.")
        case .bad, .na:
            wait("Nav", "nav starting", "The navigation filter has not started. It needs a GNSS fix first.")
        }
        if t.mountHealth != .na && t.mountHealth != .ok {
            wait("Mounting", "mounting not confirmed", TelemetryData.mountHealthDetail(t.mountHealth) ?? "")
        }

        // Almost never wrong, so last.
        for (dot, name, health) in [("IMU", "IMU", t.imuHealth), ("Baro", "barometer", t.baroHealth)]
        where health != .ok {
            if health == .bad {
                stop(dot, "\(name) failed", "The \(name) is not reporting.",
                     "Restart the flight computer. Do not fly if it stays red.")
            } else {
                wait(dot, "\(name) not ready", "The \(name) is not ready yet.",
                     "If this stays, restart the flight computer.")
            }
        }
        // What it waits for is mostly a reason of its own, a fix above all.
        if red.isEmpty && orange.isEmpty && t.state == "READY" {
            wait(nil, "finishing checks", "The flight computer is finishing its checks, which takes a few seconds after"
                + " a good GNSS fix.", "If it stays, restart it.")
        }
        return red + orange
    }
}
