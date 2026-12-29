package com.tinkerbug.tinkerrocket.protocol

import kotlin.math.abs
import kotlin.math.round

/**
 * What the flight chart marks, and the time it counts from (#2157, T08-S13).
 * iOS twin: FlightTimeline.swift, on the same cases
 * (tests_cpp/fixtures/app_behavior/flight_timeline.json).
 */
public data class FlightTimeline(
    /**
     * The launch the chart counts from, on the log's own time, s. null when the
     * log has no launch, began in the air, or has more than one flight: the
     * chart then keeps the log's time.
     */
    val launchS: Double? = null,
    /** In time order. */
    val events: List<Event> = emptyList(),
) {
    /** [timeS] is on the chart's time. */
    public data class Event(val label: String, val timeS: Double)

    /** Under the chart. */
    val axisTitle: String get() = if (launchS == null) "Time (s)" else "Time from Launch (s)"

    /** "T+12.3 s", or "12.3 s" on the log's own time. */
    public fun time(seconds: Double, decimals: Int = 1): String {
        if (launchS == null) return "${formatFixed(seconds, decimals)} s"
        val size = formatFixed(abs(seconds), decimals)
        val isBefore = seconds < 0 && size.any { it in '1'..'9' }
        return "T${if (isBefore) "-" else "+"}$size s"
    }

    public companion object {
        /** An event with two flags needs both. */
        private class Flag(val label: String, val rocket: List<String>, val radio: List<String> = emptyList())

        /** What a flag column says, by its name in a rocket's CSV and in a base station's. */
        private val flags = listOf(
            Flag("Apogee", listOf("Apogee Flag (Master)"), listOf("vel_apo", "alt_apo")),
            Flag("CH1 Fired", listOf("Pyro 1 Fired")),
            Flag("CH2 Fired", listOf("Pyro 2 Fired")),
            Flag("CH3 Fired", listOf("Pyro 3 Fired")),
            Flag("CH4 Fired", listOf("Pyro 4 Fired")),
            Flag("Landing", listOf("Landed Flag"), listOf("landed")),
        )

        /** [burnoutTimeS] is the flight summary's, after launch: no column has it. */
        public fun of(data: FlightCsvData, burnoutTimeS: Double?): FlightTimeline {
            val isRocket = "Time (ms)" in data.columns
            val timeMs = data.columns[if (isRocket) "Time (ms)" else "time_ms"]
            val launch = data.columns[if (isRocket) "Launch Flag" else "launch"]
            // Several rockets take turns in a base station's log. Each has a CSV
            // of its own, and that one is marked.
            val rockets = data.columns["rocket_id"].orEmpty().filter { it.isFinite() }.toSet()
            if (timeMs == null || launch == null || rockets.size > 1) return FlightTimeline()
            val present = flags.mapNotNull { flag ->
                (if (isRocket) flag.rocket else flag.radio).mapNotNull { data.columns[it] }
                    .takeIf { it.isNotEmpty() }?.let { flag.label to it }
            }

            val found = ArrayList<Event>()
            val launches = ArrayList<Double>()
            var wasOnPad = false
            // The flags already on in this flight; null on the ground.
            var on: Set<String>? = null
            for (i in 0 until minOf(timeMs.size, launch.size)) {
                if (!launch[i].isFinite() || !timeMs[i].isFinite()) continue
                if (launch[i] != 1.0) {
                    wasOnPad = true
                    on = null
                    continue
                }
                val t = timeMs[i] / 1000
                val now = present.filter { (_, columns) -> columns.all { it[i] == 1.0 } }.map { it.first }
                val before = on
                if (before == null) {
                    // A flag that is on at launch is not of this flight: a
                    // channel fired on the bench.
                    on = now.toSet()
                    if (wasOnPad) {
                        launches += t
                        found += Event("Launch", t)
                    }
                } else {
                    (now - before).forEach { found += Event(it, t) }
                    on = before + now
                }
            }

            val launchS = launches.singleOrNull()
            if (launchS != null && burnoutTimeS != null) found += Event("Burnout", launchS + burnoutTimeS)
            return FlightTimeline(
                launchS,
                found.sortedBy { it.timeS }.map { it.copy(timeS = it.timeS - (launchS ?: 0.0)) },
            )
        }

        /**
         * Each label's row above the chart: the lowest free one, so that labels
         * don't cover each other. [spans] are the labels' edges, in order.
         */
        public fun rows(spans: List<Pair<Double, Double>>, gap: Double): List<Int> {
            val ends = ArrayList<Double>()
            return spans.map { (lower, upper) ->
                val free = ends.indexOfFirst { it + gap <= lower }
                if (free < 0) ends += upper else ends[free] = upper
                if (free < 0) ends.lastIndex else free
            }
        }
    }
}

/**
 * A plotted column's name and values as the chart writes them. The unit is in
 * the column's name, "Pressure Altitude (m)".
 */
public object ChartReading {
    /** "Pressure Altitude" */
    public fun name(column: String): String = column.substringBeforeLast(" (")

    /** "1126.4 m" */
    public fun text(value: Double, column: String): String {
        // A flag or a count is a whole number.
        val unit = unit(column) ?: return if (value == round(value)) formatFixed(value, 0) else number(value)
        return number(value) + unit
    }

    public fun number(value: Double): String =
        formatFixed(value, if (abs(value) >= 10_000) 0 else if (abs(value) >= 100) 1 else 2)

    /** With the space before it, where it takes one. */
    private fun unit(column: String): String? {
        if (" (" !in column || !column.endsWith(")")) return null
        // "Roll (deg; body-Z azimuth)"
        return when (val token = column.substringAfterLast(" (").dropLast(1).substringBefore(";")) {
            "deg" -> "°"
            "%" -> "%"
            "deg/s" -> " °/s"
            "m/s2" -> " m/s²"
            "uT" -> " µT"
            "C" -> " °C"
            else -> " $token"
        }
    }

    /** The index of the sample closest to [target]; [x] ascends and has one. */
    public fun nearest(x: List<Double>, target: Double): Int {
        val above = ChartWindow.lowerBound(x, target)
        if (above == 0) return 0
        if (above == x.size) return x.lastIndex
        return if (target - x[above - 1] <= x[above] - target) above - 1 else above
    }
}
