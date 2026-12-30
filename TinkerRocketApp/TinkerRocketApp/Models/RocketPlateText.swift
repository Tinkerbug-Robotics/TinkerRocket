//
//  RocketPlateText.swift
//  TinkerRocketApp
//
//  What the map says about the rocket it follows (#2157 `T06-S7`). Same words
//  on Android (RocketPlateText.kt); the cases are in
//  tests_cpp/fixtures/app_behavior/map_plate.json.
//

import CoreLocation
import Foundation

enum RocketPlateText {
    /// `sats` 0: a fix from the base station's memory, which does not say.
    static func lastFix(ageS: Double, sats: Int) -> String {
        "Last fix \(RocketFreshness.ageText(max(0, ageS))) ago" + (sats > 0 ? ", \(sats) sats" : "")
    }

    /// "1840 ft NE, 47°".
    static func away(_ away: PinnedRow.Away, system: UnitSystem) -> String {
        "\(UnitFormatter.distance(away.distanceM, system: system)) \(ArrowText.bearing(away.bearingDeg))"
    }

    /// What a tap copies: what a map app takes, and nothing else.
    static func position(_ fix: LastValidRocketFix) -> String { position(fix.coordinate) }

    static func position(_ at: CLLocationCoordinate2D) -> String {
        String(format: "%.6f, %.6f", at.latitude, at.longitude)
    }
}
