import Foundation

/// How a pyro channel was set on the flight, from the summary's settings.
nonisolated struct PyroAsFlown: Equatable, Sendable {
    let enabled: Bool
    /// Firmware `PyroTriggerMode`.
    let mode: UInt8
    let value: Float
}

/// What the app knows about one saved flight, as its pages show it: read from
/// the summary file beside the flight. Every key is read on its own, so a value
/// of an unexpected kind loses that value alone (#1077). nil: not known.
/// Android reads the same keys in FlightSummary.kt.
nonisolated struct FlightFigures: Equatable, Sendable {
    var version: Int?
    var maxAltitudeM: Double?
    var maxSpeedMps: Double?
    var maxThrustAccelMps2: Double?
    /// Seconds after launch.
    var burnoutTimeS: Double?
    var apogeeTimeS: Double?
    var descentRateDrogueMps: Double?
    var descentRateMainMps: Double?
    var flightTimeS: Double?
    var landing: FlightLanding?
    /// The channels that fired; empty when none did, nil when the summary does
    /// not say.
    var pyroEvents: [FlightPyroEvent]?
    /// Channels 1 to 4.
    var pyroSettings: [PyroAsFlown]?
    /// The rocket, in a base station's log.
    var rocketID: Int?
    // #2210, for putting a rocket's log and a base station's together
    // (FlightPairing).
    /// What the flight's radio frames say: a rocket summary's `radio` block,
    /// and the same keys on a flight in a base station's log. nil: a summary
    /// from before the app kept them.
    var radio: FlightRadio?
    /// A flight in a base station's log: seconds from the start of the log to
    /// when it was first and last heard in the air, and whether its landing was.
    var fromS: Double?
    var toS: Double?
    var landingHeard = false
    /// A rocket's flight: the base station logs put on it by hand, and taken off.
    var baseLogs = FlightBaseLogs()

    init() {}

    init(json: [String: Any]) {
        func number(_ key: String, in object: [String: Any]) -> Double? {
            (object[key] as? NSNumber)?.doubleValue
        }
        version = number("summary_version", in: json).map { Int($0) }
        maxAltitudeM = number("max_altitude_m", in: json)
        maxSpeedMps = number("max_speed_mps", in: json)
        maxThrustAccelMps2 = number("max_thrust_accel_mps2", in: json)
        burnoutTimeS = number("burnout_time_s", in: json)
        apogeeTimeS = number("apogee_time_s", in: json)
        descentRateDrogueMps = number("descent_rate_drogue_mps", in: json)
        descentRateMainMps = number("descent_rate_main_mps", in: json)
        flightTimeS = number("flight_time_s", in: json)
        rocketID = number("rocket_id", in: json).map { Int($0) }
        radio = FlightRadio(json: json["radio"] as? [String: Any] ?? json)
        fromS = number("from_s", in: json)
        toS = number("to_s", in: json)
        landingHeard = json["landed"] as? Bool ?? false
        if let logs = json["base_logs"] as? [String: Any] { baseLogs = FlightBaseLogs(json: logs) }
        if let l = json["landing"] as? [String: Any], let lat = number("lat", in: l), let lon = number("lon", in: l) {
            landing = FlightLanding(lat: lat, lon: lon, landed: l["landed"] as? Bool ?? false)
        }
        if let events = json["pyro_events"] as? [Any] {
            pyroEvents = events.compactMap { $0 as? [String: Any] }.compactMap { e in
                number("ch", in: e).map {
                    FlightPyroEvent(ch: Int($0), fired_time_s: number("fired_time_s", in: e),
                                    fired_alt_agl_m: number("fired_alt_agl_m", in: e))
                }
            }
        }
        if let pyro = (json["settings"] as? [String: Any])?["pyro"] as? [String: Any] {
            let channels = (1...4).compactMap { n -> PyroAsFlown? in
                guard let c = pyro["ch\(n)"] as? [String: Any], let enabled = c["enabled"] as? Bool,
                      let mode = (0...3).first(where: { PyroChannelSettings.modeName($0) == c["trigger_mode"] as? String }),
                      let value = number("trigger_value", in: c) else { return nil }
                return PyroAsFlown(enabled: enabled, mode: UInt8(mode), value: Float(value))
            }
            if channels.count == 4 { pyroSettings = channels }
        }
    }

    /// The figures of a flight's summary file.
    static func read(_ url: URL) -> FlightFigures? {
        object(at: url).map { FlightFigures(json: $0) }
    }

    /// The flights of a base station log's summary file, in the order flown.
    static func readRadio(_ url: URL) -> [FlightFigures]? {
        object(at: url).flatMap(radio(in:))
    }

    /// The flights in a base station log's summary, from its object.
    static func radio(in object: [String: Any]) -> [FlightFigures]? {
        (object["flights"] as? [Any])?.compactMap { $0 as? [String: Any] }.map { FlightFigures(json: $0) }
    }

    /// A summary file as an object; nil when it is not one.
    static func object(at url: URL) -> [String: Any]? {
        (try? Data(contentsOf: url)).flatMap { try? JSONSerialization.jsonObject(with: $0) } as? [String: Any]
    }
}
