package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.FlightFigures
import com.tinkerbug.tinkerrocket.protocol.FlightLanding
import com.tinkerbug.tinkerrocket.protocol.formatFixed
import kotlin.math.max
import kotlin.math.roundToInt
import kotlin.math.sqrt

/**
 * What the apps say about a saved flight (#2157, T08-S6, S8, S9, S11, S12).
 * Port of iOS `SavedFlightText`; the shared cases are
 * tests_cpp/fixtures/app_behavior/saved_flight_text.json.
 */
public object SavedFlightText {
    public data class Row(val label: String, val value: String)

    /**
     * Everything the flight's log could tell, in the page's order. What it
     * could not has no row.
     */
    public fun rows(f: FlightFigures, system: UnitSystem): List<Row> = listOfNotNull(
        f.maxAltitudeM?.let { Row("Max Altitude", UnitFormatter.altitude(it, system)) },
        f.maxSpeedMps?.let { Row("Max Speed", speed(it, f.maxAltitudeM, system)) },
        f.maxThrustAccelMps2?.let { Row("Max Acceleration", UnitFormatter.acceleration(it, UnitSystem.IMPERIAL, 1)) },
        f.burnoutTimeS?.let { Row("Burnout", sinceLaunch(it)) },
        f.apogeeTimeS?.let { Row("Apogee", sinceLaunch(it)) },
        f.descentRateDrogueMps?.let { Row("Descent under Drogue", rate(it, system)) },
        f.descentRateMainMps?.let {
            Row(if (f.descentRateDrogueMps != null) "Descent under Main" else "Descent Rate", rate(it, system))
        },
        f.flightTimeS?.let { Row("Flight Time", duration(it)) },
    )

    /**
     * What the last position in a log is. A base station's log has only what
     * the radio brought.
     */
    public fun landing(l: FlightLanding, byRadio: Boolean): String = when {
        l.landed -> "Landing"
        byRadio -> "Last Position Heard"
        else -> "Last Logged Position"
    }

    /** One line for a list: "Max Altitude 1169 ft · Max Speed 321 ft/s". */
    public fun headline(f: FlightFigures, system: UnitSystem): String? =
        rows(f, system).filter { it.label == "Max Altitude" || it.label == "Max Speed" }
            .joinToString(" · ") { "${it.label} ${it.value}" }.ifEmpty { null }

    /** "Apogee 3694 ft · Max Speed 1480 ft/s (Mach 1.3), heard live". */
    public fun heardLive(maxAltitudeM: Double?, maxSpeedMps: Double?, system: UnitSystem): String? =
        listOfNotNull(
            maxAltitudeM?.let { "Apogee ${UnitFormatter.altitude(it, system)}" },
            maxSpeedMps?.let { "Max Speed ${speed(it, maxAltitudeM, system)}" },
        ).joinToString(" · ").ifEmpty { null }?.plus(", heard live")

    /** "1480 ft/s (Mach 1.3)": the Mach number only from Mach 1 up. */
    public fun speed(mps: Double, maxAltitudeM: Double?, system: UnitSystem): String {
        val text = UnitFormatter.speed(mps, system, 0)
        val mach = mps / speedOfSound(maxAltitudeM ?: 0.0)
        return if (mach >= 1) "$text (Mach ${formatFixed(mach, 1)})" else text
    }

    /**
     * The standard atmosphere's, at the flight's highest point, where the air
     * is coldest.
     */
    internal fun speedOfSound(maxAltitudeM: Double): Double =
        if (maxAltitudeM > 0) sqrt(1.4 * 287.058 * max(288.15 - 0.0065 * maxAltitudeM, 216.65)) else 343.0

    /** "T+14.3 s" */
    public fun sinceLaunch(seconds: Double): String = "T+${formatFixed(seconds, 1)} s"

    /** "21.6 s", "1 min 15 s" */
    public fun duration(seconds: Double): String {
        if (seconds < 59.95) return "${formatFixed(seconds, 1)} s"
        val whole = seconds.roundToInt()
        return "${whole / 60} min ${whole % 60} s"
    }

    private fun rate(mps: Double, system: UnitSystem): String =
        UnitFormatter.speed(mps, system, if (system == UnitSystem.METRIC) 1 else 0)

    // ── Pyro channels ───────────────────────────────────────────────────

    public const val PYRO_TITLE: String = "Pyro Channels (as flown)"

    public data class PyroLine(
        /** "CH1 · 0.0s after apogee" */
        val setting: String,
        /** "Fired T+14.3 s at 3680 ft" */
        val outcome: String?,
        /** It was enabled and the log has no fire. */
        val isWarning: Boolean,
    )

    /**
     * The channels as they were set, and what each did. Empty when the summary
     * says neither.
     */
    public fun pyro(f: FlightFigures, system: UnitSystem): List<PyroLine> {
        val events = f.pyroEvents.orEmpty()
        val settings = f.pyroSettings
        if (settings != null && settings.none { it.enabled } && events.isEmpty()) {
            return listOf(PyroLine("None Enabled", null, false))
        }
        return (1..4).mapNotNull { n ->
            val set = settings?.get(n - 1)
            val fired = events.firstOrNull { it.ch == n }
            if (set == null && fired == null) return@mapNotNull null
            val setting = "CH$n" + when {
                set == null -> ""
                set.enabled -> " · " + UnitFormatter.pyroTrigger(set.mode, set.value, system)
                else -> " · Not Enabled"
            }
            if (fired != null) {
                val text = "Fired" + (fired.firedTimeS?.let { " ${sinceLaunch(it)}" } ?: "") +
                    (fired.firedAltAglM?.let { " at ${UnitFormatter.altitude(it, system)}" } ?: "")
                return@mapNotNull PyroLine(setting, text, false)
            }
            val missing = set?.enabled == true && f.pyroEvents != null
            PyroLine(setting, if (missing) "No fire recorded in this log" else null, missing)
        }
    }

    // ── A base station's log ────────────────────────────────────────────

    public const val RADIO_NOTE: String =
        "From radio telemetry, about two readings a second. The rocket's own log is more exact."

    /** "Flight 2", with the rocket where the log has more than one. */
    public fun radioTitle(index: Int, flights: List<FlightFigures>): String {
        val id = flights[index].rocketId
        val rocket = id?.takeIf { flights.map { it.rocketId }.distinct().size > 1 }?.let { "Rocket $it" }
        val own = flights.count { it.rocketId == id }
        val number = flights.take(index + 1).count { it.rocketId == id }
        return listOfNotNull(rocket, "Flight $number".takeIf { own > 1 }).joinToString(" · ").ifEmpty { "Flight Summary" }
    }

    /** The list's line for a base station's log. */
    public fun radioHeadline(flights: List<FlightFigures>, system: UnitSystem): String? =
        if (flights.size > 1) "${flights.size} flights heard" else flights.firstOrNull()?.let { headline(it, system) }
}
