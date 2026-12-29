package com.tinkerbug.tinkerrocket.session

import java.util.Locale
import kotlin.math.roundToInt

/**
 * What the map says about the rocket it follows (#2157 `T06-S7`). Same words on
 * iOS (RocketPlateText.swift); the cases are in
 * tests_cpp/fixtures/app_behavior/map_plate.json.
 */
public object RocketPlateText {
    public fun lastFix(ageMs: Long, sats: Int): String =
        "Last fix ${RocketFreshness.ageText(maxOf(0, ageMs))} ago, $sats sats"

    /** "1840 ft NE, 47°". */
    public fun away(away: PinnedRow.Away, units: UnitSystem): String =
        "${UnitFormatter.distance(away.distanceM, units)} ${DriftCast.compassLabel(away.bearingDeg)}, " +
            "${away.bearingDeg.roundToInt() % 360}°"

    /** What a tap copies: what a map app takes, and nothing else. */
    public fun position(latitude: Double, longitude: Double): String =
        String.format(Locale.ROOT, "%.6f, %.6f", latitude, longitude)

    public fun position(fix: LastValidRocketFix): String = position(fix.latitude, fix.longitude)
}
