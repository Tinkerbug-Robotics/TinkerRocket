//
//  DriftPredictionText.swift
//  TinkerRocketApp
//
//  What the apps say about a landing prediction, the planned one and the live
//  one on the map. Same words on Android (DriftPredictionText.kt); the cases
//  are in tests_cpp/fixtures/app_behavior/drift_prediction.json.
//

import Foundation

enum DriftPredictionText {

    // MARK: - The live one (#2157 T06-S3)

    /// A rough one (`LandingPrediction.isRough`) has no radius.
    static func title(radiusM: Double, system: UnitSystem) -> String {
        guard radiusM > 0 else { return "Rough predicted landing" }
        return "Predicted landing, within about \(UnitFormatter.distance(radiusM, system: system))"
    }

    /// How old it is and, when it was made without the rocket's settings or
    /// without winds, that.
    static func lines(ageS: Int, landed: Bool, rough: Bool, winds: Bool) -> [String] {
        let age = ageS < 60 ? "\(ageS) s ago" : "\(ageS / 60) min ago"
        return [landed ? "The last one before it landed, \(age)" : "Updated \(age)"]
            + (rough ? [noSettings] : []) + (winds ? [] : [noWinds])
    }

    static let noSettings = "Rocket settings unknown: uses the descent rate only"

    static let noWinds = "No wind data: drift is not counted"

    // MARK: - The planned one

    /// To send to the recovery crew. `launch` and `forecast` are times in the phone's own format.
    static func share(_ p: DriftPrediction, rocket: String, launch: String, forecast: String?,
                      system: UnitSystem) -> String {
        [
            rocket.isEmpty ? "Predicted landing" : "\(rocket), predicted landing",
            "Launch: \(launch)",
            "Landing: \(position(p.landingLat, p.landingLon))",
            "\(UnitFormatter.distance(p.distanceM, system: system)) from the pad, \(bearing(p.bearingDeg))",
            "Pad: \(position(p.launchLat, p.launchLon))",
            "Apogee \(UnitFormatter.altitude(ftToM(p.apogeeFt), system: system)), descent \(descent(p.descentTimeS))",
            forecast.map { "Winds: forecast of \($0)" },
        ].compactMap { $0 }.joined(separator: "\n")
    }

    private static func position(_ lat: Double, _ lon: Double) -> String { String(format: "%.6f, %.6f", lat, lon) }

    /// "62° ENE".
    static func bearing(_ deg: Double) -> String { String(format: "%.0f° ", deg) + compassLabel(deg) }

    /// "2 min 35 s", or "48 s" under a minute.
    static func descent(_ seconds: Double) -> String {
        let s = Int(seconds.rounded())
        return s < 60 ? "\(s) s" : "\(s / 60) min \(s % 60) s"
    }

    /// The pad stays where it was put, so say when that is not here.
    static func padFar(meters: Double, system: UnitSystem) -> String? {
        meters < 1_000 ? nil : "The pad is \(UnitFormatter.distance(meters, system: system)) from this phone."
    }

    /// Winds in mph, as the range rules have them, or m/s.
    static func wind(knots: Double, system: UnitSystem) -> String {
        switch system {
        case .metric: return String(format: "%.1f m/s", ktsToMps(knots))
        case .imperial: return String(format: "%.0f mph", knots * 1.150779)
        }
    }
}
