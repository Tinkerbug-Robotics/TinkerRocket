package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import java.util.zip.CRC32
import kotlin.math.floor

/*
 * What a flight's radio frames say of it (#2210): the rocket they name, the
 * flight IDs in them and a mark for each frame sent in the air.  A rocket's
 * log holds every frame it sent (0xF1 records) and a base station's every
 * frame it heard, byte for byte, so the same marks in both are the same
 * flight (FlightPairing).  iOS twin: FlightRadio.swift.
 */

/**
 * The `radio` block of a rocket flight's summary file, from the frames the
 * rocket recorded as sent. A base station log's summary has the same keys on
 * each flight it heard ([RadioFlights.Flight]).
 */
public data class FlightRadio(
    val networkId: Int? = null,
    val rocketId: Int? = null,
    /**
     * The flight IDs in the frames (a v8 SLOW frame has one), in the order
     * first sent. Empty: none.
     */
    val flightIds: List<Int> = emptyList(),
    /**
     * A mark for each frame sent in the air, in the order sent
     * ([RadioFrames.mark]: a u32, widened to Long).
     */
    val frames: List<Long> = emptyList(),
) {
    /** The two lists are always written, as iOS's are: an empty one says the log has none. */
    public fun toJsonObject(): JsonObject = jsonObj(
        "network_id" to networkId?.let(::JsonPrimitive),
        "rocket_id" to rocketId?.let(::JsonPrimitive),
        "flight_ids" to JsonArray(flightIds.map(::JsonPrimitive)),
        "frames" to JsonArray(frames.map(::JsonPrimitive)),
    )

    public companion object {
        /**
         * From a summary file's object. Each key on its own, as
         * [FlightFigures] reads the rest (#1077). null: the summary has no
         * frame marks at all, so it was written before the app kept them.
         */
        public fun fromJsonObject(json: JsonObject): FlightRadio? {
            val marks = json["frames"] as? JsonArray ?: return null
            return FlightRadio(
                networkId = whole(json["network_id"])?.toInt(),
                rocketId = whole(json["rocket_id"])?.toInt(),
                flightIds = (json["flight_ids"] as? JsonArray).orEmpty().mapNotNull { whole(it)?.toInt() },
                frames = marks.mapNotNull { whole(it) },
            )
        }

        /** A whole number from 0 to 2^32-1; anything else loses that value alone. */
        private fun whole(el: JsonElement?): Long? {
            val p = (el as? JsonPrimitive)?.takeUnless { it.isString } ?: return null
            val l = p.content.toLongOrNull()
                ?: p.content.toDoubleOrNull()?.takeIf { it.isFinite() && it == floor(it) }?.toLong()
            return l?.takeIf { it in 0..0xFFFF_FFFFL }
        }
    }
}

/**
 * #2210: what a person decided about a flight's base station logs, by the
 * logs' names on this phone ("lora_20261230_101000.bin"). The `base_logs`
 * block of a rocket flight's summary file; iOS `FlightBaseLogs`.
 */
public data class FlightBaseLogs(
    val added: List<String> = emptyList(),
    val removed: List<String> = emptyList(),
) {
    public val isEmpty: Boolean get() = added.isEmpty() && removed.isEmpty()

    /** With [log] put on the flight, or taken off it. */
    public fun with(log: String, on: Boolean): FlightBaseLogs = FlightBaseLogs(
        added = added.filter { it != log } + if (on) listOf(log) else emptyList(),
        removed = removed.filter { it != log } + if (on) emptyList() else listOf(log),
    )

    public fun toJsonObject(): JsonObject = jsonObj(
        "added" to JsonArray(added.map(::JsonPrimitive)),
        "removed" to JsonArray(removed.map(::JsonPrimitive)),
    )

    /**
     * A flight's summary file with these decisions in it and every other key
     * as it was, so a summary this build cannot read whole (#1077) loses
     * nothing. [summary] is the file's text; null or not an object: the flight
     * had no summary, and this is all of the new one.
     */
    public fun writtenInto(summary: String?): String {
        val old = summary?.let { runCatching { Json.parseToJsonElement(it) }.getOrNull() } as? JsonObject
        val keys = old.orEmpty() + ("base_logs" to toJsonObject())
        return prettyJson.encodeToString(JsonObject.serializer(), JsonObject(keys.toSortedMap()))
    }

    public companion object {
        /** From a summary file's object. A list of an unexpected kind is empty. */
        public fun fromJsonObject(json: JsonObject): FlightBaseLogs = FlightBaseLogs(
            added = names(json["added"]),
            removed = names(json["removed"]),
        )

        private fun names(el: JsonElement?): List<String> =
            (el as? JsonArray).orEmpty().mapNotNull { (it as? JsonPrimitive)?.takeIf { p -> p.isString }?.content }
    }
}

/** The marks of radio frames, and what a rocket's sent frames say (#2210). iOS `RadioFrames`. */
public object RadioFrames {
    /**
     * No more marks than this are kept of one flight: about 40 minutes in the
     * air. A flight with this many says nothing by having none in common.
     */
    public const val KEPT: Int = 5000

    /** A frame's mark: the CRC-32 of its bytes as sent. */
    public fun mark(frame: ByteArray): Long = CRC32().apply { update(frame) }.value

    /**
     * What the frames a rocket recorded as sent say of its flight. Bytes that
     * are no telemetry frame this build reads are passed over.
     */
    public fun sent(frames: List<ByteArray>): FlightRadio {
        val reader = BsLogCsvGenerator()
        var networkId: Int? = null
        var rocketId: Int? = null
        val flightIds = ArrayList<Int>()
        val marks = ArrayList<Long>()
        for (frame in frames) {
            val facts = reader.facts(frame) ?: continue
            networkId = facts.networkId
            rocketId = facts.rocketId
            if (facts.flightId != 0 && facts.flightId !in flightIds) flightIds += facts.flightId
            if (facts.inTheAir && marks.size < KEPT) marks += mark(frame)
        }
        return FlightRadio(networkId, rocketId, flightIds, marks)
    }
}
