package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive

/** How a pyro channel was set on the flight, from the summary's settings. */
public data class PyroAsFlown(
    val enabled: Boolean,
    /** Firmware `PyroTriggerMode` ([PyroTriggerRule]). */
    val mode: Int,
    val value: Float,
)

/**
 * What the app knows about one saved flight, as its pages show it: read from
 * the summary file beside the flight. Every key is read on its own, so a value
 * of an unexpected kind loses that value alone (#1077). null: not known. Port
 * of iOS `FlightFigures`.
 */
public data class FlightFigures(
    val version: Int? = null,
    val maxAltitudeM: Double? = null,
    val maxSpeedMps: Double? = null,
    val maxThrustAccelMps2: Double? = null,
    /** Seconds after launch. */
    val burnoutTimeS: Double? = null,
    val apogeeTimeS: Double? = null,
    val descentRateDrogueMps: Double? = null,
    val descentRateMainMps: Double? = null,
    val flightTimeS: Double? = null,
    val landing: FlightLanding? = null,
    /**
     * The channels that fired; empty when none did, null when the summary does
     * not say.
     */
    val pyroEvents: List<FlightPyroEvent>? = null,
    /** Channels 1 to 4. */
    val pyroSettings: List<PyroAsFlown>? = null,
    /** The rocket, in a base station's log. */
    val rocketId: Int? = null,
    // #2210, for putting a rocket's log and a base station's together
    // (FlightPairing).
    /**
     * What the flight's radio frames say: a rocket summary's `radio` block,
     * and the same keys on a flight in a base station's log. null: a summary
     * from before the app kept them.
     */
    val radio: FlightRadio? = null,
    /**
     * A flight in a base station's log: seconds from the start of the log to
     * when it was first and last heard in the air, and whether its landing was.
     */
    val fromS: Double? = null,
    val toS: Double? = null,
    val landingHeard: Boolean = false,
    /** A rocket's flight: the base station logs put on it by hand, and taken off. */
    val baseLogs: FlightBaseLogs = FlightBaseLogs(),
) {
    public companion object {
        /** The figures of a flight's summary file; null when it is not JSON. */
        public fun fromJson(text: String): FlightFigures? = parse(text)?.let(::from)

        /** The flights of a base station log's summary file, in the order flown. */
        public fun radioFromJson(text: String): List<FlightFigures>? =
            (parse(text)?.get("flights") as? JsonArray)?.mapNotNull { (it as? JsonObject)?.let(::from) }

        private fun parse(text: String): JsonObject? =
            runCatching { Json.parseToJsonElement(text) as? JsonObject }.getOrNull()

        public fun from(json: JsonObject): FlightFigures = FlightFigures(
            version = json.number("summary_version")?.toInt(),
            maxAltitudeM = json.number("max_altitude_m"),
            maxSpeedMps = json.number("max_speed_mps"),
            maxThrustAccelMps2 = json.number("max_thrust_accel_mps2"),
            burnoutTimeS = json.number("burnout_time_s"),
            apogeeTimeS = json.number("apogee_time_s"),
            descentRateDrogueMps = json.number("descent_rate_drogue_mps"),
            descentRateMainMps = json.number("descent_rate_main_mps"),
            flightTimeS = json.number("flight_time_s"),
            rocketId = json.number("rocket_id")?.toInt(),
            radio = FlightRadio.fromJsonObject(json["radio"] as? JsonObject ?: json),
            fromS = json.number("from_s"),
            toS = json.number("to_s"),
            landingHeard = json["landed"].bool() ?: false,
            baseLogs = (json["base_logs"] as? JsonObject)?.let(FlightBaseLogs::fromJsonObject) ?: FlightBaseLogs(),
            landing = (json["landing"] as? JsonObject)?.let { l ->
                val lat = l.number("lat")
                val lon = l.number("lon")
                if (lat == null || lon == null) null else FlightLanding(lat, lon, l["landed"].bool() ?: false)
            },
            pyroEvents = (json["pyro_events"] as? JsonArray)?.mapNotNull { element ->
                val e = element as? JsonObject
                e?.number("ch")?.let {
                    FlightPyroEvent(it.toInt(), e.number("fired_time_s"), e.number("fired_alt_agl_m"))
                }
            },
            pyroSettings = ((json["settings"] as? JsonObject)?.get("pyro") as? JsonObject)?.let { pyro ->
                (1..4).mapNotNull { n ->
                    val c = pyro["ch$n"] as? JsonObject
                    val enabled = c?.get("enabled").bool()
                    val name = (c?.get("trigger_mode") as? JsonPrimitive)?.takeIf { it.isString }?.content
                    val mode = (0..3).firstOrNull { PyroChannelSettings.modeName(it) == name }
                    val value = c?.number("trigger_value")
                    if (enabled == null || mode == null || value == null) null else PyroAsFlown(enabled, mode, value.toFloat())
                }.takeIf { it.size == 4 }
            },
        )

        private fun JsonObject.number(key: String): Double? =
            (this[key] as? JsonPrimitive)?.takeUnless { it.isString }?.content?.toDoubleOrNull()?.takeIf { it.isFinite() }

        private fun JsonElement?.bool(): Boolean? =
            (this as? JsonPrimitive)?.takeUnless { it.isString }?.content?.toBooleanStrictOrNull()
    }
}
