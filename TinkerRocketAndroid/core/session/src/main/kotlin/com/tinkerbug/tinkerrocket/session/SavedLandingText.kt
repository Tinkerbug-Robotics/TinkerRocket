package com.tinkerbug.tinkerrocket.session

import java.time.Instant
import java.time.ZoneId
import java.time.format.DateTimeFormatter
import java.util.Locale

/**
 * The words the Saved Landings list says about a [SavedLanding] — iOS
 * `SavedLandingMapContent`'s strings, kept here so they test on the JVM.
 */
public object SavedLandingText {
    private val WHEN = DateTimeFormatter.ofPattern("MMM d, h:mm a", Locale.US)

    /** A place to go to or to pass on, and which one it is. */
    public data class Place(
        /** "Last Heard", "Predicted Landing" or "Rough Predicted Landing". */
        val title: String,
        val latitude: Double,
        val longitude: Double,
        /**
         * What Share sends: who, which, from when and where. A helper must see
         * that it is a guess, or how old it is.
         */
        val shared: String,
    ) {
        val position: String get() = RocketPlateText.position(latitude, longitude)
    }

    /** Where to walk first, then the other one if there are two (iOS `places`). */
    public fun places(l: SavedLanding, zone: ZoneId = ZoneId.systemDefault()): List<Place> {
        fun place(title: String, words: String, lat: Double, lon: Double, atMs: Long) = Place(
            title, lat, lon,
            "${l.rocketName}, $words ${WHEN.format(Instant.ofEpochMilli(atMs).atZone(zone))}: " +
                RocketPlateText.position(lat, lon),
        )
        val heard = l.lastPosition?.let {
            place("Last Heard", "last heard", it.latitude, it.longitude, it.heardAtMs)
        }
        val predicted = l.prediction?.let {
            place(
                if (it.isRough) "Rough Predicted Landing" else "Predicted Landing",
                if (it.isRough) "rough predicted landing as of" else "predicted landing as of",
                it.latitude, it.longitude, it.madeAtMs,
            )
        }
        return if (l.landed) listOfNotNull(heard, predicted) else listOfNotNull(predicted, heard)
    }

    /** "Launched Dec 6, 2:14 PM", plus " · Landed" when it reported LANDED. */
    public fun launchLine(l: SavedLanding, zone: ZoneId = ZoneId.systemDefault()): String =
        "Launched " + WHEN.format(Instant.ofEpochMilli(l.launchedAtMs).atZone(zone)) +
            if (l.landed) " · Landed" else ""

    /** "Last heard 12 min ago, 394 ft up · 0.40 mi from you", or "No position heard". */
    public fun heardLine(
        l: SavedLanding,
        nowMs: Long,
        fromLat: Double?,
        fromLon: Double?,
        system: UnitSystem,
    ): String {
        val p = l.lastPosition ?: return "No position heard"
        var s = "Last heard ${age(nowMs - p.heardAtMs)} ago"
        p.altitudeM?.let { s += ", ${UnitFormatter.altitude(it, system)} up" }
        val target = l.walkTarget()
        if (fromLat != null && fromLon != null && target != null) {
            val d = DriftCast.haversineM(fromLat, fromLon, target.first, target.second)
            s += " · ${UnitFormatter.distance(d, system)} from you"
        }
        return s
    }

    /** "Apogee 3694 ft · Max Speed 1480 ft/s, heard live". */
    public fun peakLine(l: SavedLanding, system: UnitSystem): String? =
        SavedFlightText.heardLive(l.maxAltitudeM, l.maxSpeedMps, system)

    /** "Predicted landing ±100 ft, predicted from 394 ft up", or "Rough predicted landing, …". */
    public fun predictionLine(p: SavedLanding.Prediction, system: UnitSystem): String =
        (if (p.isRough) "Rough predicted landing" else "Predicted landing ±${UnitFormatter.distance(p.radiusM, system)}") +
            ", predicted from ${UnitFormatter.altitude(p.fromAltitudeM, system)} up"

    /** "45 s", "12 min", "3 h 5 min", "2 d". */
    public fun age(ms: Long): String {
        val s = maxOf(0L, ms / 1000)
        return when {
            s < 60 -> "$s s"
            s < 3600 -> "${s / 60} min"
            s < 86_400 -> "${s / 3600} h ${(s % 3600) / 60} min"
            else -> "${s / 86_400} d"
        }
    }
}
