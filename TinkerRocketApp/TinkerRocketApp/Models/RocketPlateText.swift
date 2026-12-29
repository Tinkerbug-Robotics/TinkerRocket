//
//  RocketPlateText.swift
//  TinkerRocketApp
//
//  What the map says about the rocket it follows (#2157 `T06-S7`). Same words
//  on Android (RocketPlateText.kt); the cases are in
//  tests_cpp/fixtures/app_behavior/map_plate.json.
//

import Foundation

enum RocketPlateText {
    static func lastFix(ageS: Double, sats: Int) -> String {
        "Last fix \(RocketFreshness.ageText(max(0, ageS))) ago, \(sats) sats"
    }

    /// "1840 ft NE, 47°".
    static func away(_ away: PinnedRow.Away, system: UnitSystem) -> String {
        "\(UnitFormatter.distance(away.distanceM, system: system)) \(compassLabel(away.bearingDeg)), "
            + "\(Int(away.bearingDeg.rounded()) % 360)°"
    }

    /// What a tap copies: what a map app takes, and nothing else.
    static func position(_ fix: LastValidRocketFix) -> String {
        String(format: "%.6f, %.6f", fix.latitude, fix.longitude)
    }
}
