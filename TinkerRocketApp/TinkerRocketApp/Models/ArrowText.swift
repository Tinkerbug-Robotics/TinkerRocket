//
//  ArrowText.swift
//  TinkerRocketApp
//
//  The words under the arrow to the rocket (#2157 `T06-S8`, `T07-S1`). Same
//  words on Android (ArrowText.kt); the cases are in
//  tests_cpp/fixtures/app_behavior/walk_to_rocket.json.
//

import Foundation

/// How high the phone is, measured as the rocket's receiver measures: above
/// the ellipsoid. Sea level is up to 100 m away from that.
struct PhoneHeight: Equatable {
    let aboveEllipsoidM: Double
    let accuracyM: Double
}

enum ArrowText {
    /// Two receivers side by side can disagree by this much.
    static let leastHeightM = 15.0

    /// "330 ft Above You". nil while a height is missing, and within what the
    /// two can be wrong by, where it would send someone up a hill for nothing.
    static func height(rocketM: Double?, phone: PhoneHeight?, system: UnitSystem) -> String? {
        guard let rocketM, let phone, rocketM.isFinite else { return nil }
        let above = rocketM - phone.aboveEllipsoidM
        guard abs(above) > max(leastHeightM, phone.accuracyM) else { return nil }
        // No finer than it is known.
        let step = system == .metric ? 5 : 10 * 0.3048
        let text = UnitFormatter.altitude((abs(above) / step).rounded() * step, system: system)
        return "\(text) \(above > 0 ? "Above" : "Below") You"
    }

    /// "NE, 47°". West is 270°, however the bearing was worked out (-90).
    static func bearing(_ deg: Double) -> String {
        "\(compassLabel(deg)), \((Int(deg.rounded()) % 360 + 360) % 360)°"
    }

    /// "Last Fix 4 min Ago".
    static func lastFix(ageS: Double) -> String { "Last Fix \(RocketFreshness.ageText(max(0, ageS))) Ago" }

    /// Of a rocket that has yet to say where it is.
    static let noFixYet = "No Fix Yet"
}
