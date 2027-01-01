package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.jsonObject
import java.util.UUID

/**
 * One rocket (docs/plans/rockets-and-devices.md): the airframe the user flies.
 * What the boards that fly in it are sent is its [RocketProfile], with the same
 * id.
 *
 * The recovery figures describe the airframe's descent and are never sent to a
 * board.  They feed the voice callouts, the landing predictor, Drift
 * Prediction and the Reverse Drift Cast.  [apogeeAglFt] is a Drift Prediction
 * input only: it is not copied into the settings, and the live landing
 * predictor uses the flight itself.  Drogues always open at apogee, and there
 * is no drag setting: the live coast uses a fixed k
 * (docs/plans/rockets-and-devices.md, "Drogue at apogee", "Drag k is fixed").
 * A rocket with no drogue ([hasDrogue] off) has one chute, out at apogee:
 * [mainRateFps] holds all the way down, and [drogueRateFps] and
 * [mainDeployAltAglFt] are kept but not used ("No drogue").
 *
 * [airframe] is never sent either: the steering gains worked out from it go in
 * the settings when a person says so ([AirframeGains]).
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
    /** Expected apogee, ft AGL: where Drift Prediction starts the descent. */
    val apogeeAglFt: Double = 3000.0,
    /** Whether the rocket comes down at two rates: under a drogue (or no chute), then the main. */
    val hasDrogue: Boolean = true,
    /** Its CFD, bench and motor numbers; null until one is entered. */
    val airframe: Airframe? = null,
) {
    /**
     * The rate above the main deploy altitude, as the descent model takes it:
     * the drogue's, or with no drogue the rocket's one rate.
     */
    public val rateAboveMainFps: Double get() = if (hasDrogue) drogueRateFps else mainRateFps

    public companion object {
        public fun makeDefault(name: String, nowMs: Long): Rocket =
            Rocket(name = name, createdAtMs = nowMs, updatedAtMs = nowMs)
    }
}

/** iOS-schema JSON for [Rocket]; decode-with-defaults, like [RocketProfileCodec]. */
public object RocketCodec {

    public fun encode(r: Rocket): String = buildJsonObject {
        put("id", jsonOf(r.id))
        put("name", JsonPrimitive(r.name))
        put("notes", JsonPrimitive(r.notes))
        put("createdAt", appleDate(r.createdAtMs))
        put("updatedAt", appleDate(r.updatedAtMs))
        put("drogueRateFps", JsonPrimitive(r.drogueRateFps))
        put("mainRateFps", JsonPrimitive(r.mainRateFps))
        put("mainDeployAltAglFt", JsonPrimitive(r.mainDeployAltAglFt))
        put("apogeeAglFt", JsonPrimitive(r.apogeeAglFt))
        put("hasDrogue", JsonPrimitive(r.hasDrogue))
        r.airframe?.let { put("airframe", jsonOf(it)) }
    }.toString()

    /**
     * Null only on unparseable JSON, a missing `name` or a missing/bad `id`.
     * Unknown keys are ignored — among them `drogueDeployAltAglFt` and
     * `ballisticDragK`, both dropped 2026-11-27 (the live coast now uses
     * [LandingCast.COAST_DRAG_K]).
     */
    public fun decode(text: String, nowMs: Long): Rocket? {
        val o = runCatching { Json.parseToJsonElement(text).jsonObject }.getOrNull() ?: return null
        val name = o.str("name") ?: return null
        val id = o.uuid("id") ?: return null
        val d = Rocket.makeDefault(name, nowMs)
        return Rocket(
            id = id,
            name = name,
            notes = o.str("notes") ?: d.notes,
            createdAtMs = o.dateMs("createdAt") ?: d.createdAtMs,
            updatedAtMs = o.dateMs("updatedAt") ?: d.updatedAtMs,
            drogueRateFps = o.dbl("drogueRateFps") ?: d.drogueRateFps,
            mainRateFps = o.dbl("mainRateFps") ?: d.mainRateFps,
            mainDeployAltAglFt = o.dbl("mainDeployAltAglFt") ?: d.mainDeployAltAglFt,
            apogeeAglFt = o.dbl("apogeeAglFt") ?: d.apogeeAglFt,
            hasDrogue = o.bool("hasDrogue") ?: d.hasDrogue,
            airframe = o.airframe("airframe"),
        )
    }
}

/**
 * A choice in a "which rocket is this board in" picker (the setup sheet, the
 * "Which rocket is X in?" dialog, a board's page): an existing rocket, a new
 * one, or none.
 */
public sealed interface RocketPick {
    public data class Existing(val rocketId: UUID) : RocketPick
    public data object New : RocketPick

    /** In no rocket: offered on a board's page, not where the app asks for its rocket. */
    public data object Unassigned : RocketPick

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
