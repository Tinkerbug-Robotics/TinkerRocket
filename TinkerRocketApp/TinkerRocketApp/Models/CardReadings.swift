//
//  CardReadings.swift
//  TinkerRocketApp
//
//  What the dashboard's cards say of the newest frame: the Flight card's
//  numbers, the rocket's battery, the satellite lock and the radio's strength.
//  Pure rules, no views (#2157, T07-S3, S6, S7, S9).
//
//  Android twin: CardReadings.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/card_readings.json, words included.
//

import Foundation

/// The Flight card. In the air the height and the up or down rate are large
/// enough to read at arm's length, and after landing the two highest are. The
/// top speed is the whole speed on the way up, so it never stands with the rate
/// (user, 2026-12-30).
struct FlightReading: Equatable {
    struct Figure: Equatable {
        let label: String
        let text: String
    }

    var large: [Figure] = []
    var small: [Figure] = []
    /// Under the live two, in one line: "Max 2841 ft AGL · 548 ft/s, Mach 0.49".
    var highest: String?

    static func of(_ t: TelemetryData, phase: DisplayPhase, units: UnitSystem = .current) -> FlightReading {
        let all = all(t, units: units)
        switch phase {
        case .boost, .coast, .descent:
            let most = [t.max_alt_m.map { height($0, units) + " AGL" }, t.max_speed_mps.map { topSpeed($0, units) }]
                .compactMap { $0 }
            return FlightReading(large: Array(all[0...1]),
                                 highest: most.isEmpty ? nil : "Max " + most.joined(separator: " · "))
        case .landed:
            // The Mach number on its own: beside the speed it is too long for large digits.
            let speed = t.max_speed_mps.map { UnitFormatter.speed(Double($0), decimals: 0, system: units) } ?? "—"
            return FlightReading(large: [all[2], Figure(label: "Max Speed", text: speed)],
                                 small: [all[0]] + (mach(t.max_speed_mps).map { [Figure(label: "Max Mach", text: $0)] } ?? []))
        default:
            return FlightReading(small: Array(all[0...1]))
        }
    }

    /// The height, the rate and the two highest, as the Details page lists them.
    static func all(_ t: TelemetryData, units: UnitSystem = .current) -> [Figure] {
        [Figure(label: "Altitude AGL", text: height(t.pressure_alt, units)), rate(t, units),
         Figure(label: "Max Altitude AGL", text: height(t.max_alt_m, units)),
         Figure(label: "Max Speed", text: topSpeed(t.max_speed_mps, units))]
    }

    private static func height(_ meters: Float?, _ units: UnitSystem) -> String {
        meters.map { UnitFormatter.altitude(Double($0), system: units) } ?? "—"
    }

    /// Up (+) or down (−); past apogee how fast it comes down, without a sign.
    private static func rate(_ t: TelemetryData, _ units: UnitSystem) -> Figure {
        let label = "Vertical Speed"
        guard let mps = t.altitude_rate.map(Double.init) else { return Figure(label: label, text: "—") }
        let text = UnitFormatter.speed(abs(mps), decimals: 0, system: units)
        if t.past_apogee && mps <= 0 { return Figure(label: "Descent Rate", text: text) }
        // Nothing that reads 0 has a direction.
        let zero = text == UnitFormatter.speed(0, decimals: 0, system: units)
        return Figure(label: label, text: (zero ? "" : mps < 0 ? "−" : "+") + text)
    }

    /// "548 ft/s, Mach 0.49".
    private static func topSpeed(_ mps: Float?, _ units: UnitSystem) -> String {
        guard let mps else { return "—" }
        return UnitFormatter.speed(Double(mps), decimals: 0, system: units) + (mach(mps).map { ", Mach " + $0 } ?? "")
    }

    /// By the speed of sound at sea level. A tenth of it is not worth saying.
    private static func mach(_ mps: Float?) -> String? {
        guard let mach = mps.map({ Double($0) / 340.3 }), mach >= 0.1 else { return nil }
        return String(format: "%.2f", mach)
    }
}

/// One board's row of the Battery card. The volts lead, in the colour of the
/// battery's health dot and with a word for it: they are what the flight
/// computer judges by. The charge is only worked out from them, so it is whole
/// and marked "~".
struct BatteryReading: Equatable {
    let volts: PinnedRow.Slot
    /// Under the volts; nil where nothing judges them, and for a LiFePO4 pack,
    /// whose Charge reading is that word.
    var word: String?
    let charge: String
    /// Under the row: what the pack needs. nil once it can no longer be changed,
    /// and where the board flies on no pack of its type.
    var note: String?

    static func rocket(_ t: TelemetryData, phase: DisplayPhase) -> BatteryReading {
        let code = t.batteryCode, health = t.battHealth
        let level: StatusLevel
        let word: String?
        switch health {
        case .ok:       (level, word) = (.ok, "OK")
        case .degraded: (level, word) = (.caution, "Low")
        case .bad:      (level, word) = (.stop, t.batteryHighAdvisoryText == nil ? "Too Low" : "Too High")
        case .na:       (level, word) = (.neutral, nil)
        }
        // Where the pinned row shows volts and no percentage, a percentage would
        // mislead: no pack at all reads 0%, one too high for the board 100%.
        let unsure = (t.hasSensorHealth && health == .na) || t.batteryHighAdvisoryText != nil
        let charge = code == .percent
            ? t.soc.flatMap { $0.isFinite && !unsure ? "~" + PadVerdict.percentText($0) : nil }
            : BatteryText.charge(code: code, volts: t.voltage, health: health)
        let flying = phase.inFlight || phase == .landed
        // A LiFePO4 pack that the board does not start on: no voltage makes it ready.
        let unfit = code == .lifepo4Unfit
        return BatteryReading(volts: .init(voltsText(t.voltage), t.voltage == nil ? .neutral : level),
                              word: t.voltage == nil || code != .percent ? nil : word,
                              charge: charge ?? "—",
                              note: flying || unfit || t.voltage == nil ? nil : note(code.type))
    }

    /// The base station's cell, by the app's own two lines (`BaseBatteryWatch`).
    static func base(_ t: TelemetryData, level: StatusLevel) -> BatteryReading {
        let word: String?
        switch level {
        case .caution: word = "Low"
        case .stop:    word = "Very Low"
        default:       word = nil
        }
        return BatteryReading(volts: .init(voltsText(t.bs_voltage), level), word: word,
                              charge: t.bs_soc.flatMap { $0.isFinite ? "~" + PadVerdict.percentText($0) : nil } ?? "—")
    }

    /// The verdict's own two limits (`PadVerdict`).
    private static func note(_ type: BatteryType) -> String {
        "Minimum to fly: \(PadVerdict.voltsText(type.minVolts)). Ready from \(PadVerdict.voltsText(type.readyVolts))."
            + (type == .lipo ? " The charge is an estimate from the voltage." : "")
    }

    /// Rounded down: 6.998 V must not read "7.00 V" in red.
    static func voltsText(_ volts: Float?) -> String {
        guard let volts, volts.isFinite else { return "—" }
        return String(format: "%.2f V", (Double(volts) * 100 + 0.01).rounded(.down) / 100)
    }
}

/// How good the satellite lock is, in one line and in the colour of the GNSS
/// health dot: the Position card, the GNSS page and the bar on the Signal card.
enum GnssReading {
    /// - Parameter hadFix: a position is known from before, so the lock was lost
    ///   and is not still to come.
    static func line(_ t: TelemetryData, hadFix: Bool) -> PinnedRow.Slot {
        let sats = t.num_sats
        let used = sats > 0 ? " · \(sats) Satellite\(sats == 1 ? "" : "s")" : ""
        let none = hadFix ? "No Fix" : "No Fix Yet"
        var text: String
        switch t.gnssHealth {
        case .ok:       text = "3D Fix" + used
        case .degraded: text = "Weak Fix" + used
        case .bad:      text = none
        case .na:       // not reported: older firmware, or the flight computer is off
            text = sats > 0 ? "3D Fix" + used : t.num_sats_received ? none : "—"
        }
        if t.gnssHealth != .ok {
            if t.noGnssReason == .noAnswer { text = "GNSS Not Answering" }
            if t.noGnssReason == .leftOut { text = "GNSS Off" }
        }
        return .init(text, level(t.gnssHealth))
    }

    /// The bar's colour: what the dot says, not how many satellites there are.
    static func level(_ health: TelemetryData.SensorHealth) -> StatusLevel {
        switch health {
        case .ok:       return .ok
        case .degraded: return .caution
        case .bad:      return .stop
        case .na:       return .neutral
        }
    }

    /// Under the bar.
    static func bar(_ t: TelemetryData) -> String { "\(t.num_sats) sat\(t.num_sats == 1 ? "" : "s")" }
    /// The narrowest it is drawn, so that a tenth satellite moves nothing.
    static let barMinWidth = "88 sats"
}

/// The strength of a radio link, under its bar.
enum StrengthReading {
    static func text(_ dbm: Float?) -> String {
        guard let dbm, dbm.isFinite else { return "—" }
        return String(format: "%.0f dBm", dbm)
    }

    /// The narrowest it is drawn: a reading going from -99 to -100 dBm moves
    /// nothing.
    static let minWidth = "-888 dBm"
}
