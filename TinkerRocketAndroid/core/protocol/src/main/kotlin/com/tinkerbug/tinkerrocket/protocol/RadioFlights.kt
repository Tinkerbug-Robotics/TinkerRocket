package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive

/**
 * The flights in a base station's log, from the telemetry it heard (#2157,
 * T08-S12). Port of iOS `RadioFlights`.
 */
internal object RadioFlights {
    /** One flight of one rocket, under the keys a rocket's own summary uses. */
    data class Flight(
        val rocketId: Int,
        val maxAltitudeM: Double? = null,
        val maxSpeedMps: Double? = null,
        val flightTimeS: Double? = null,
        val landing: FlightLanding? = null,
        // #2210: what puts this flight together with the rocket's own log
        // (FlightPairing). The same keys as a rocket summary's `radio` block.
        val networkId: Int? = null,
        /**
         * The flight IDs heard during it (a v8 SLOW frame has one), in the
         * order first heard. Empty: none.
         */
        val flightIds: List<Int> = emptyList(),
        /** A mark for each frame heard in the air ([RadioFrames.mark]). */
        val frames: List<Long> = emptyList(),
        /**
         * Seconds from the start of the log to the first frame of the flight,
         * and to its landing, or to the last frame heard in the air.
         */
        val fromS: Double? = null,
        val toS: Double? = null,
        /** The landing was heard, so the log has the flight to its end. */
        val landed: Boolean = false,
    )

    /** The summary file beside the log's CSV. */
    fun toJson(flights: List<Flight>): String = prettyJson.encodeToString(
        JsonObject.serializer(),
        jsonObj(
            "summary_version" to JsonPrimitive(FlightSummary.CURRENT_VERSION),
            "basis" to JsonPrimitive("radio"),
            "flights" to JsonArray(
                flights.map { f ->
                    jsonObj(
                        "rocket_id" to JsonPrimitive(f.rocketId),
                        "max_altitude_m" to f.maxAltitudeM.finiteOrNull()?.let(::JsonPrimitive),
                        "max_speed_mps" to f.maxSpeedMps.finiteOrNull()?.let(::JsonPrimitive),
                        "flight_time_s" to f.flightTimeS?.let(::JsonPrimitive),
                        "landing" to f.landing?.toJsonObject(),
                        "network_id" to f.networkId?.let(::JsonPrimitive),
                        "flight_ids" to JsonArray(f.flightIds.map(::JsonPrimitive)),
                        "frames" to JsonArray(f.frames.map(::JsonPrimitive)),
                        "from_s" to f.fromS?.let(::JsonPrimitive),
                        "to_s" to f.toS?.let(::JsonPrimitive),
                        "landed" to JsonPrimitive(f.landed),
                    )
                },
            ),
        ),
    )

    /**
     * After the rocket reports its landing the position may still settle; from
     * here on it may be carried (LandingLog.LANDED_SETTLE_MS).
     */
    private const val SETTLE_MS = 60_000L

    private class Open(val index: Int, /** null when the log began in the air. */ val launchMs: Long?) {
        var landedMs: Long? = null
    }

    /**
     * Each flight, in the order they began. A flight runs from the launch flag
     * to the next frame without it, or to the end of the log. The rocket keeps
     * its own highest altitude and speed, so a gap in the radio loses neither.
     */
    fun find(rows: List<BsLogCsvGenerator.Row>): List<Flight> {
        val flights = ArrayList<Flight>()
        // Each flight's marks, gathered beside it: a flight has thousands.
        val marks = ArrayList<ArrayList<Long>>()
        val open = HashMap<Int, Open>()
        val seenOnPad = HashSet<Int>()
        for (r in rows) {
            if (r.launch != 1) {
                open.remove(r.rocketId)
                seenOnPad += r.rocketId
                continue
            }
            val o = open.getOrPut(r.rocketId) {
                flights += Flight(r.rocketId, networkId = r.networkId, fromS = r.timeMs / 1000.0)
                marks += ArrayList<Long>()
                Open(flights.lastIndex, r.timeMs.takeIf { r.rocketId in seenOnPad })
            }
            var f = flights[o.index]
            if (r.landed == 1 && o.landedMs == null) {
                o.landedMs = r.timeMs
                f = f.copy(toS = r.timeMs / 1000.0, landed = true)
                if (o.launchMs != null && r.timeMs > o.launchMs) f = f.copy(flightTimeS = (r.timeMs - o.launchMs) / 1000.0)
            }
            if (r.landed != 1 && o.landedMs == null) {
                f = f.copy(toS = r.timeMs / 1000.0)
                if (marks[o.index].size < RadioFrames.KEPT) marks[o.index] += r.mark
            }
            if (r.flightId != 0 && r.flightId !in f.flightIds) f = f.copy(flightIds = f.flightIds + r.flightId)
            if (r.frame == "slow") {
                f = f.copy(
                    maxAltitudeM = maxOf(f.maxAltitudeM ?: r.maxAlt, r.maxAlt),
                    maxSpeedMps = maxOf(f.maxSpeedMps ?: r.maxSpeed, r.maxSpeed),
                )
            }
            val settled = o.landedMs?.let { r.timeMs - it > SETTLE_MS } ?: false
            if (!settled && r.frame == "fast" && r.numSats > 0 && (r.ecefX != 0.0 || r.ecefY != 0.0 || r.ecefZ != 0.0)) {
                val (lat, lon, _) = BsLogCsvGenerator.ecefToGeodetic(r.ecefX, r.ecefY, r.ecefZ)
                f = f.copy(landing = FlightLanding(lat, lon, landed = false))
            }
            if (o.landedMs != null) f = f.copy(landing = f.landing?.copy(landed = true))
            flights[o.index] = f
        }
        return flights.mapIndexed { i, f -> f.copy(frames = marks[i]) }
    }
}
