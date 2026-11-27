package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.double
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.jsonObject
import java.util.UUID

/**
 * One rocket (docs/plans/rockets-and-devices.md): the airframe the user flies,
 * holding its own app-side settings and one board settings set
 * ([RocketProfile] with [RocketProfile.rocketId] = [id]) per board flown in it.
 *
 * The recovery figures moved here from the profile: they describe the
 * airframe's descent, not a board, and are never sent to a board.  They feed
 * the voice callouts, the landing predictor, Drift Prediction and the Reverse
 * Drift Cast.  [apogeeAglFt] and [drogueDeployAltAglFt] are Drift Prediction
 * inputs only: they are not copied into the board settings sets, and the live
 * landing predictor keeps using what the flight shows.
 *
 * Stored one file per rocket under `filesDir/rockets/<UUID>.json`, in the
 * iOS Codable shape: Apple reference-date seconds, uppercase UUIDs.
 */
public data class Rocket(
    /** Migrated rockets reuse the old profile's id, so pre-flight configs carry over. */
    val id: UUID = UUID.randomUUID(),
    val name: String,
    val notes: String = "",
    val createdAtMs: Long,
    val updatedAtMs: Long,
    val drogueRateFps: Double = 60.0,
    val mainRateFps: Double = 12.0,
    val mainDeployAltAglFt: Double = 700.0,
    /**
     * Quadratic drag k (1/m): the coast-to-apogee propagation, and Drift
     * Prediction's free fall before the drogue opens.
     */
    val ballisticDragK: Double = 5e-4,
    /** Expected apogee, ft AGL: where Drift Prediction starts the descent. */
    val apogeeAglFt: Double = 3000.0,
    /** Where the drogue opens, ft AGL; null = at apogee.  Above it the rocket falls freely. */
    val drogueDeployAltAglFt: Double? = null,
) {
    public companion object {
        public fun makeDefault(name: String, nowMs: Long): Rocket =
            Rocket(name = name, createdAtMs = nowMs, updatedAtMs = nowMs)

        /**
         * Where the drogue starts when "Drogue at Apogee" is turned off: half
         * the apogee, rounded to 100 ft.
         */
        public fun drogueDeployStartFt(apogeeFt: Double): Double = Math.round(apogeeFt / 200.0) * 100.0
    }
}

/** iOS-schema JSON for [Rocket]; decode-with-defaults, like [RocketProfileCodec]. */
public object RocketCodec {

    private const val APPLE_EPOCH_OFFSET_S = 978307200.0  // 2001-01-01T00:00:00Z

    private fun appleDate(ms: Long): JsonPrimitive =
        JsonPrimitive(ms / 1000.0 - APPLE_EPOCH_OFFSET_S)

    private fun JsonObject.dateMs(key: String, default: Long): Long =
        (this[key] as? JsonPrimitive)?.doubleOrNull
            ?.let { ((it + APPLE_EPOCH_OFFSET_S) * 1000.0).toLong() } ?: default

    public fun encode(r: Rocket): String = buildJsonObject {
        put("id", JsonPrimitive(r.id.toString().uppercase()))
        put("name", JsonPrimitive(r.name))
        put("notes", JsonPrimitive(r.notes))
        put("createdAt", appleDate(r.createdAtMs))
        put("updatedAt", appleDate(r.updatedAtMs))
        put("drogueRateFps", JsonPrimitive(r.drogueRateFps))
        put("mainRateFps", JsonPrimitive(r.mainRateFps))
        put("mainDeployAltAglFt", JsonPrimitive(r.mainDeployAltAglFt))
        put("ballisticDragK", JsonPrimitive(r.ballisticDragK))
        put("apogeeAglFt", JsonPrimitive(r.apogeeAglFt))
        // Omitted when null (at apogee), as iOS Codable omits a nil.
        r.drogueDeployAltAglFt?.let { put("drogueDeployAltAglFt", JsonPrimitive(it)) }
    }.toString()

    /** Null only on unparseable JSON, a missing `name` or a missing/bad `id`. */
    public fun decode(text: String, nowMs: Long): Rocket? {
        val o = runCatching { Json.parseToJsonElement(text).jsonObject }.getOrNull() ?: return null
        val name = (o["name"] as? JsonPrimitive)?.takeIf { it.isString }?.content ?: return null
        val id = (o["id"] as? JsonPrimitive)?.takeIf { it.isString }?.content
            ?.let { runCatching { UUID.fromString(it) }.getOrNull() } ?: return null
        val d = Rocket.makeDefault(name, nowMs)
        fun dbl(k: String) = (o[k] as? JsonPrimitive)?.let { runCatching { it.double }.getOrNull() }
        return Rocket(
            id = id,
            name = name,
            notes = (o["notes"] as? JsonPrimitive)?.takeIf { it.isString }?.content ?: d.notes,
            createdAtMs = o.dateMs("createdAt", d.createdAtMs),
            updatedAtMs = o.dateMs("updatedAt", d.updatedAtMs),
            drogueRateFps = dbl("drogueRateFps") ?: d.drogueRateFps,
            mainRateFps = dbl("mainRateFps") ?: d.mainRateFps,
            mainDeployAltAglFt = dbl("mainDeployAltAglFt") ?: d.mainDeployAltAglFt,
            ballisticDragK = dbl("ballisticDragK") ?: d.ballisticDragK,
            apogeeAglFt = dbl("apogeeAglFt") ?: d.apogeeAglFt,
            drogueDeployAltAglFt = dbl("drogueDeployAltAglFt"),
        )
    }
}

/**
 * A choice in a "which rocket is this board in" picker (the setup sheet, the
 * "Which rocket is X in?" dialog): an existing rocket, or a new one.
 */
public sealed interface RocketPick {
    public data class Existing(val rocketId: UUID) : RocketPick
    public data object New : RocketPick

    public companion object {
        /**
         * What the picker starts on — never a silent guess: the board's
         * current rocket when it has one; "New rocket" when there are no
         * rockets; otherwise nothing, and the user must choose.
         */
        public fun default(currentRocketId: UUID?, rocketCount: Int): RocketPick? = when {
            currentRocketId != null -> Existing(currentRocketId)
            rocketCount == 0 -> New
            else -> null
        }
    }
}
