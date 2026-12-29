import Foundation

/// The flights in a base station's log, from the telemetry it heard (#2157,
/// T08-S12). Android's RadioFlights.kt is its twin.
nonisolated enum RadioFlights {
    /// One flight of one rocket, under the keys a rocket's own summary uses.
    struct Flight: Encodable, Equatable {
        let rocket_id: Int
        var max_altitude_m: Double?
        var max_speed_mps: Double?
        var flight_time_s: Double?
        var landing: FlightLanding?
    }

    /// The summary file beside the log's CSV.
    struct Summary: Encodable {
        let summary_version = FlightSummary.currentVersion
        let basis = "radio"
        let flights: [Flight]
        private enum CodingKeys: String, CodingKey { case summary_version, basis, flights }
    }

    /// After the rocket reports its landing the position may still settle; from
    /// here on it may be carried (LandingLog.landedSettleS).
    private static let settleMs = 60_000

    /// Each flight, in the order they began. A flight runs from the launch flag
    /// to the next frame without it, or to the end of the log. The rocket keeps
    /// its own highest altitude and speed, so a gap in the radio loses neither.
    static func find(in rows: [BSLogCSVGenerator.Row]) -> [Flight] {
        struct Open {
            var index: Int
            /// nil when the log began in the air.
            var launchMs: Int?
            var landedMs: Int?
        }
        var flights: [Flight] = []
        var open: [Int: Open] = [:]
        var seenOnPad: Set<Int> = []
        for r in rows {
            let now = Int(r.timeMs)
            guard r.launch == 1 else {
                open[r.rocketId] = nil
                seenOnPad.insert(r.rocketId)
                continue
            }
            var o: Open
            if let known = open[r.rocketId] {
                o = known
            } else {
                o = Open(index: flights.count, launchMs: seenOnPad.contains(r.rocketId) ? now : nil)
                flights.append(Flight(rocket_id: r.rocketId))
            }
            if r.landed == 1, o.landedMs == nil {
                o.landedMs = now
                if let launch = o.launchMs, now > launch { flights[o.index].flight_time_s = Double(now - launch) / 1000 }
            }
            if r.frame == "slow" {
                flights[o.index].max_altitude_m = max(flights[o.index].max_altitude_m ?? r.maxAlt, r.maxAlt)
                flights[o.index].max_speed_mps = max(flights[o.index].max_speed_mps ?? r.maxSpeed, r.maxSpeed)
            }
            let settled = o.landedMs.map { now - $0 > settleMs } ?? false
            if !settled, r.frame == "fast", r.numSats > 0, r.ecefX != 0 || r.ecefY != 0 || r.ecefZ != 0 {
                let (lat, lon, _) = BSLogCSVGenerator.ecefToGeodetic(r.ecefX, r.ecefY, r.ecefZ)
                flights[o.index].landing = FlightLanding(lat: lat, lon: lon, landed: false)
            }
            if o.landedMs != nil, let l = flights[o.index].landing, !l.landed {
                flights[o.index].landing = FlightLanding(lat: l.lat, lon: l.lon, landed: true)
            }
            open[r.rocketId] = o
        }
        return flights
    }
}
