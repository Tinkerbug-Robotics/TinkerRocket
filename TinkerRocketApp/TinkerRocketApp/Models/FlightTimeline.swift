//
//  FlightTimeline.swift
//  TinkerRocketApp
//
//  What the flight chart marks, and the time it counts from (#2157, T08-S13).
//  Android twin: FlightTimeline.kt, on the same cases
//  (tests_cpp/fixtures/app_behavior/flight_timeline.json).
//

import Foundation

nonisolated struct FlightTimeline: Equatable {
    struct Event: Equatable {
        let label: String
        /// On the chart's time.
        let timeS: Double
    }

    /// The launch the chart counts from, on the log's own time, s. nil when the
    /// log has no launch, began in the air, or has more than one flight: the
    /// chart then keeps the log's time.
    var launchS: Double? = nil
    /// In time order.
    var events: [Event] = []
}

nonisolated extension FlightTimeline {
    /// What a flag column says, by its name in a rocket's CSV and in a base
    /// station's. An event with two flags needs both.
    private static let flags: [(label: String, rocket: [String], radio: [String])] = [
        ("Apogee", ["Apogee Flag (Master)"], ["vel_apo", "alt_apo"]),
        ("CH1 Fired", ["Pyro 1 Fired"], []),
        ("CH2 Fired", ["Pyro 2 Fired"], []),
        ("CH3 Fired", ["Pyro 3 Fired"], []),
        ("CH4 Fired", ["Pyro 4 Fired"], []),
        ("Landing", ["Landed Flag"], ["landed"]),
    ]

    /// `burnoutTimeS` is the flight summary's, after launch: no column has it.
    init(data: FlightCSVData, burnoutTimeS: Double?) {
        self.init()
        let isRocket = data.columns["Time (ms)"] != nil
        guard let timeMs = data.columns[isRocket ? "Time (ms)" : "time_ms"],
              let launch = data.columns[isRocket ? "Launch Flag" : "launch"],
              // Several rockets take turns in a base station's log. Each has a
              // CSV of its own, and that one is marked.
              Set((data.columns["rocket_id"] ?? []).filter(\.isFinite)).count < 2
        else { return }
        let flags = Self.flags.compactMap { flag -> (label: String, columns: [[Double]])? in
            let columns = (isRocket ? flag.rocket : flag.radio).compactMap { data.columns[$0] }
            return columns.isEmpty ? nil : (flag.label, columns)
        }

        var found: [Event] = []
        var launches: [Double] = []
        var wasOnPad = false
        /// The flags already on in this flight; nil on the ground.
        var on: Set<String>?
        for i in 0..<min(timeMs.count, launch.count) where launch[i].isFinite && timeMs[i].isFinite {
            guard launch[i] == 1 else {
                wasOnPad = true
                on = nil
                continue
            }
            let t = timeMs[i] / 1000
            let now = flags.filter { $0.columns.allSatisfy { $0[i] == 1 } }.map(\.label)
            guard let before = on else {
                // A flag that is on at launch is not of this flight: a channel
                // fired on the bench.
                on = Set(now)
                if wasOnPad {
                    launches.append(t)
                    found.append(Event(label: "Launch", timeS: t))
                }
                continue
            }
            found += now.filter { !before.contains($0) }.map { Event(label: $0, timeS: t) }
            on = before.union(now)
        }

        if launches.count == 1, let launchS = launches.first {
            self.launchS = launchS
            if let burnoutTimeS { found.append(Event(label: "Burnout", timeS: launchS + burnoutTimeS)) }
        }
        let zero = launchS ?? 0
        // Those at one time stay in the order found.
        events = found.enumerated()
            .sorted { ($0.element.timeS, $0.offset) < ($1.element.timeS, $1.offset) }
            .map { Event(label: $0.element.label, timeS: $0.element.timeS - zero) }
    }

    /// Under the chart.
    var axisTitle: String { launchS == nil ? "Time (s)" : "Time from Launch (s)" }

    /// "T+12.3 s", or "12.3 s" on the log's own time.
    func time(_ seconds: Double, decimals: Int = 1) -> String {
        guard launchS != nil else { return String(format: "%.*f s", decimals, seconds) }
        let size = String(format: "%.*f", decimals, abs(seconds))
        let isBefore = seconds < 0 && size.contains { ("1"..."9").contains($0) }
        return "T\(isBefore ? "-" : "+")\(size) s"
    }

    /// Each label's row above the chart: the lowest free one, so that labels
    /// don't cover each other. `spans` are the labels' edges, in order.
    static func rows(of spans: [(lower: Double, upper: Double)], gap: Double) -> [Int] {
        var ends: [Double] = []
        return spans.map { span in
            let row = ends.firstIndex { $0 + gap <= span.lower } ?? ends.count
            if row == ends.count { ends.append(span.upper) } else { ends[row] = span.upper }
            return row
        }
    }
}

/// A plotted column's name and values as the chart writes them. The unit is in
/// the column's name, "Pressure Altitude (m)".
nonisolated enum ChartReading {
    /// "Pressure Altitude"
    static func name(_ column: String) -> String {
        column.range(of: " (", options: .backwards).map { String(column[..<$0.lowerBound]) } ?? column
    }

    /// "1126.4 m"
    static func text(_ value: Double, column: String) -> String {
        guard let unit = unit(of: column) else {
            // A flag or a count is a whole number.
            return value == value.rounded() ? String(format: "%.0f", value) : number(value)
        }
        return number(value) + unit
    }

    static func number(_ value: Double) -> String {
        String(format: "%.*f", abs(value) >= 10_000 ? 0 : abs(value) >= 100 ? 1 : 2, value)
    }

    /// With the space before it, where it takes one.
    private static func unit(of column: String) -> String? {
        guard let open = column.range(of: " (", options: .backwards), column.hasSuffix(")") else { return nil }
        // "Roll (deg; body-Z azimuth)"
        let token = column[open.upperBound...].dropLast().prefix { $0 != ";" }
        switch token {
        case "deg":   return "°"
        case "%":     return "%"
        case "deg/s": return " °/s"
        case "m/s2":  return " m/s²"
        case "uT":    return " µT"
        case "C":     return " °C"
        default:      return " \(token)"
        }
    }

    /// The index of the sample closest to `target`; `x` ascends and has one.
    static func nearest(in x: [Double], to target: Double) -> Int {
        var lo = 0, hi = x.count
        while lo < hi {
            let mid = (lo + hi) / 2
            if x[mid] < target { lo = mid + 1 } else { hi = mid }
        }
        if lo == 0 { return 0 }
        if lo == x.count { return x.count - 1 }
        return target - x[lo - 1] <= x[lo] - target ? lo - 1 : lo
    }
}
