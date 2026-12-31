package com.tinkerbug.tinkerrocket.session

import java.util.Locale

/**
 * What the apps say about a landing prediction, the planned one and the live
 * one on the map.  Same words on iOS (DriftPredictionText.swift); the cases
 * are in tests_cpp/fixtures/app_behavior/drift_prediction.json.
 */
public object DriftPredictionText {

    // ── The live one (#2157 `T06-S3`) ────────────────────────────────────

    /** A rough one ([LandingPrediction.isRough]) has no radius. */
    public fun title(radiusM: Double, system: UnitSystem): String =
        if (radiusM > 0) "Predicted landing, within about ${UnitFormatter.distance(radiusM, system)}" else "Rough predicted landing"

    /** How old it is and, when it was made without the rocket's settings or without winds, that. */
    public fun lines(ageS: Long, landed: Boolean, rough: Boolean, winds: Boolean): List<String> {
        val age = if (ageS < 60) "$ageS s ago" else "${ageS / 60} min ago"
        return listOfNotNull(
            if (landed) "The last one before it landed, $age" else "Updated $age",
            NO_SETTINGS.takeIf { rough },
            NO_WINDS.takeIf { !winds },
        )
    }

    public const val NO_SETTINGS: String = "Rocket settings unknown: uses the descent rate only"

    public const val NO_WINDS: String = "No wind data: drift is not counted"

    // ── The planned one ──────────────────────────────────────────────────

    /** To send to the recovery crew. [launch] and [forecast] are times in the phone's own format. */
    public fun share(p: DriftPrediction, rocket: String, launch: String, forecast: String?, system: UnitSystem): String =
        listOfNotNull(
            if (rocket.isBlank()) "Predicted landing" else "$rocket, predicted landing",
            "Launch: $launch",
            "Landing: ${position(p.landingLat, p.landingLon)}",
            "${UnitFormatter.distance(p.distanceM, system)} from the pad, ${DriftCast.bearingLabel(p.bearingDeg)}",
            "Pad: ${position(p.launchLat, p.launchLon)}",
            "Apogee ${UnitFormatter.altitude(DriftCast.ftToM(p.apogeeFt), system)}, descent ${descent(p.descentTimeS)}",
            forecast?.let { "Winds: forecast of $it" },
        ).joinToString("\n")

    private fun position(lat: Double, lon: Double) = String.format(Locale.ROOT, "%.6f, %.6f", lat, lon)

    private fun descent(seconds: Double): String {
        val s = Math.round(seconds)
        return if (s < 60) "$s s" else "${s / 60} min ${s % 60} s"
    }

    /** The pad stays where it was put, so say when that is not here. */
    public fun padFar(meters: Double, system: UnitSystem): String? =
        if (meters < 1_000) null else "The pad is ${UnitFormatter.distance(meters, system)} from this phone."

    /** Winds in mph, as the range rules have them, or m/s. */
    public fun wind(knots: Double, system: UnitSystem): String = when (system) {
        UnitSystem.METRIC -> String.format(Locale.ROOT, "%.1f m/s", DriftCast.ktsToMps(knots))
        UnitSystem.IMPERIAL -> String.format(Locale.ROOT, "%.0f mph", knots * 1.150779)
    }
}
