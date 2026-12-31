import Foundation

/// What the apps say about a saved flight (#2157, T08-S6, S8, S9, S11, S12).
/// Android's SavedFlightText.kt says the same; the shared cases are
/// tests_cpp/fixtures/app_behavior/saved_flight_text.json.
nonisolated enum SavedFlightText {
    struct Row: Equatable {
        let label: String
        let value: String
    }

    /// Everything the flight's log could tell, in the page's order. What it
    /// could not has no row.
    static func rows(_ f: FlightFigures, system: UnitSystem) -> [Row] {
        var rows: [Row] = []
        func add(_ label: String, _ value: String?) {
            if let value { rows.append(Row(label: label, value: value)) }
        }
        let twoStage = f.descentRateDrogueMps != nil
        add("Max Altitude", f.maxAltitudeM.map { UnitFormatter.altitude($0, system: system) })
        add("Max Speed", f.maxSpeedMps.map { speed($0, maxAltitudeM: f.maxAltitudeM, system: system) })
        add("Max Acceleration", f.maxThrustAccelMps2.map { UnitFormatter.acceleration($0, decimals: 1, system: .imperial) })
        add("Burnout", f.burnoutTimeS.map(sinceLaunch))
        add("Apogee", f.apogeeTimeS.map(sinceLaunch))
        add("Descent under Drogue", f.descentRateDrogueMps.map { rate($0, system: system) })
        add(twoStage ? "Descent under Main" : "Descent Rate", f.descentRateMainMps.map { rate($0, system: system) })
        add("Flight Time", f.flightTimeS.map(duration))
        return rows
    }

    /// What the last position in a log is. A base station's log has only what
    /// the radio brought.
    static func landing(_ l: FlightLanding, byRadio: Bool) -> String {
        l.landed ? "Landing" : byRadio ? "Last Position Heard" : "Last Logged Position"
    }

    /// One line for a list: "Max Altitude 1169 ft · Max Speed 321 ft/s".
    static func headline(_ f: FlightFigures, system: UnitSystem) -> String? {
        let shown = rows(f, system: system).filter { ["Max Altitude", "Max Speed"].contains($0.label) }
        return shown.isEmpty ? nil : shown.map { "\($0.label) \($0.value)" }.joined(separator: " · ")
    }

    /// "Apogee 3694 ft · Max Speed 1480 ft/s (Mach 1.3), heard live".
    static func heardLive(maxAltitudeM: Double?, maxSpeedMps: Double?, system: UnitSystem) -> String? {
        let parts = [
            maxAltitudeM.map { "Apogee \(UnitFormatter.altitude($0, system: system))" },
            maxSpeedMps.map { "Max Speed \(speed($0, maxAltitudeM: maxAltitudeM, system: system))" },
        ].compactMap { $0 }
        return parts.isEmpty ? nil : parts.joined(separator: " · ") + ", heard live"
    }

    /// "1480 ft/s (Mach 1.3)": the Mach number only from Mach 1 up.
    static func speed(_ mps: Double, maxAltitudeM: Double?, system: UnitSystem) -> String {
        let text = UnitFormatter.speed(mps, decimals: 0, system: system)
        let mach = mps / speedOfSound(maxAltitudeM: maxAltitudeM ?? 0)
        return mach >= 1 ? text + String(format: " (Mach %.1f)", mach) : text
    }

    /// The standard atmosphere's, at the flight's highest point, where the air
    /// is coldest.
    static func speedOfSound(maxAltitudeM h: Double) -> Double {
        guard h > 0 else { return 343 }
        return (1.4 * 287.058 * max(288.15 - 0.0065 * h, 216.65)).squareRoot()
    }

    /// "T+14.3 s"
    static func sinceLaunch(_ seconds: Double) -> String {
        String(format: "T+%.1f s", seconds)
    }

    /// "21.6 s", "1 min 15 s"
    static func duration(_ seconds: Double) -> String {
        guard seconds >= 59.95 else { return String(format: "%.1f s", seconds) }
        let whole = Int(seconds.rounded())
        return "\(whole / 60) min \(whole % 60) s"
    }

    private static func rate(_ mps: Double, system: UnitSystem) -> String {
        UnitFormatter.speed(mps, decimals: system == .metric ? 1 : 0, system: system)
    }

    // MARK: Pyro channels

    static let pyroTitle = "Pyro Channels (as flown)"

    struct PyroLine: Equatable {
        /// "CH1 · 0.0s after apogee"
        let setting: String
        /// "Fired T+14.3 s at 3680 ft"
        let outcome: String?
        /// It was enabled and the log has no fire.
        let isWarning: Bool
    }

    /// The channels as they were set, and what each did. Empty when the summary
    /// says neither.
    static func pyro(_ f: FlightFigures, system: UnitSystem) -> [PyroLine] {
        let events = f.pyroEvents ?? []
        if let settings = f.pyroSettings, !settings.contains(where: \.enabled), events.isEmpty {
            return [PyroLine(setting: "None Enabled", outcome: nil, isWarning: false)]
        }
        return (1...4).compactMap { n in
            let set = f.pyroSettings?[n - 1]
            let fired = events.first { $0.ch == n }
            guard set != nil || fired != nil else { return nil }
            var setting = "CH\(n)"
            if let set {
                setting += " · " + (set.enabled
                    ? PyroTriggerRule.triggerDescription(mode: set.mode, value: set.value, unitSystem: system) : "Not Enabled")
            }
            if let fired {
                var text = "Fired"
                if let t = fired.fired_time_s { text += " \(sinceLaunch(t))" }
                if let h = fired.fired_alt_agl_m { text += " at \(UnitFormatter.altitude(h, system: system))" }
                return PyroLine(setting: setting, outcome: text, isWarning: false)
            }
            let missing = set?.enabled == true && f.pyroEvents != nil
            return PyroLine(setting: setting, outcome: missing ? "No fire recorded in this log" : nil, isWarning: missing)
        }
    }

    // MARK: A base station's log

    static let radioNote = "From radio telemetry, about two readings a second. The rocket's own log is more exact."

    /// "Flight 2", with the rocket where the log has more than one.
    static func radioTitle(_ index: Int, of flights: [FlightFigures]) -> String {
        let rocket = Set(flights.map(\.rocketID)).count > 1 ? flights[index].rocketID.map { "Rocket \($0)" } : nil
        let own = flights.filter { $0.rocketID == flights[index].rocketID }.count
        let number = flights[...index].filter { $0.rocketID == flights[index].rocketID }.count
        let title = [rocket, own > 1 ? "Flight \(number)" : nil].compactMap { $0 }.joined(separator: " · ")
        return title.isEmpty ? "Flight Summary" : title
    }

    /// The list's line for a base station's log.
    static func radioHeadline(_ flights: [FlightFigures], system: UnitSystem) -> String? {
        flights.count > 1 ? "\(flights.count) flights heard" : flights.first.flatMap { headline($0, system: system) }
    }
}
