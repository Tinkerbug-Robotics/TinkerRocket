package com.tinkerbug.tinkerrocket.session

import kotlin.math.abs
import kotlin.math.max
import kotlin.math.round
import kotlin.math.roundToInt

/**
 * How high the phone is, measured as the rocket's receiver measures: above the
 * ellipsoid. Sea level is up to 100 m away from that.
 */
public data class PhoneHeight(val aboveEllipsoidM: Double, val accuracyM: Double)

/**
 * The words under the arrow to the rocket (#2157 `T06-S8`, `T07-S1`). Same
 * words on iOS (ArrowText.swift); the cases are in
 * tests_cpp/fixtures/app_behavior/walk_to_rocket.json.
 */
public object ArrowText {
    /** Two receivers side by side can disagree by this much. */
    public const val LEAST_HEIGHT_M: Double = 15.0

    /** Of a rocket that has yet to say where it is. */
    public const val NO_FIX_YET: String = "No Fix Yet"

    /**
     * "330 ft Above You". Null while a height is missing, and within what the
     * two can be wrong by, where it would send someone up a hill for nothing.
     */
    public fun height(rocketM: Double?, phone: PhoneHeight?, units: UnitSystem): String? {
        if (rocketM == null || phone == null || !rocketM.isFinite()) return null
        val above = rocketM - phone.aboveEllipsoidM
        if (abs(above) <= max(LEAST_HEIGHT_M, phone.accuracyM)) return null
        // No finer than it is known.
        val step = if (units == UnitSystem.METRIC) 5.0 else 10 * 0.3048
        val text = UnitFormatter.altitude(round(abs(above) / step) * step, units)
        return "$text ${if (above > 0) "Above" else "Below"} You"
    }

    /** "NE, 47°". */
    public fun bearing(deg: Double): String = "${DriftCast.compassLabel(deg)}, ${deg.roundToInt().mod(360)}°"

    /** "Last Fix 4 min Ago". */
    public fun lastFix(ageMs: Long): String = "Last Fix ${RocketFreshness.ageText(max(0, ageMs))} Ago"
}
