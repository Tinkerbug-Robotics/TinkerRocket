package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.jsonObject
import java.util.UUID

/**
 * What the app keeps for one flight computer, by hardware ID
 * (docs/plans/rockets-and-devices.md, "A board"): the rocket it flies in, what
 * it has not confirmed of that rocket's settings, and its calibrations.  Made
 * the first time something has to be kept for the board, and kept when the
 * board is forgotten, for its calibrations.
 */
public data class BoardRecord(
    /** The rocket it flies in now, and the only thing that says so; null = Unassigned. */
    val rocketId: UUID? = null,
    /** The rocket an Unassigned board was last in: shown, never used to send anything. */
    val lastRocketId: UUID? = null,
    /** The groups its rocket owns that the board has not confirmed yet. */
    val owed: Set<ConfigGroup> = emptySet(),
    /**
     * The groups it was sent and its firmware does not have all of
     * ([hasAllOf]).  Once it reports them its firmware is newer: what it
     * reports then is a default, and they are sent again.
     */
    val tooOldFor: Set<ConfigGroup> = emptySet(),
    /**
     * What the board may be sent the rocket's pyro settings over ([PyroOver]):
     * kept while it is owed them, and from a move until it has been read.
     * Null: it is owed none, and has been read since it was put in its rocket.
     */
    val pyroOver: PyroOver? = null,
    /** The board's saved calibrations, tagged with its hardware ID. */
    val magCal: MagCalData? = null,
    val sensorCal: SensorCalData? = null,
)

/**
 * What a board may be sent its rocket's pyro settings over, without a question
 * (docs/plans/rockets-and-devices.md, "Pyro settings the phone has not seen").
 * A phone keeps its own rockets, and a change that waits on it for a board is
 * sent at the next connect: over what another phone set since, if nobody asks.
 */
public data class PyroOver(
    /** A person said to send them, whatever the board holds: it was put in the rocket, or Send All. */
    val any: Boolean = false,
    /**
     * The pyro settings the board can hold as far as this phone knows, oldest
     * first: the rocket's when the change was made, what the board reported
     * when a write went out, and what was written since.
     */
    val held: List<List<PyroChannelConfig>> = emptyList(),
) {
    /** The same and [more], without what is there already; the oldest go when there are too many. */
    internal fun with(more: List<List<PyroChannelConfig>>): PyroOver =
        if (any) this else copy(held = (held + more).distinct().takeLast(MOST_HELD))

    internal companion object {
        val ANY = PyroOver(any = true)

        /** More than a board is ever sent before it confirms one. */
        const val MOST_HELD = 8
    }
}

public data class MagCalData(
    val offsetX: Int,
    val offsetY: Int,
    val offsetZ: Int,
    val fieldRuT: Float,
    val residualUT: Float,
    val calibratedOnUnitID: String,
    val calibratedAtMs: Long,
    /**
     * The rocket the board was in when it was calibrated: the offset is also
     * that of what is mounted around the board.  Null: not known.
     */
    val rocketId: UUID? = null,
) {
    /** The boards file is JSON, which has no NaN and no infinity: one with either is not saved. */
    internal val isFinite: Boolean get() = fieldRuT.isFinite() && residualUT.isFinite()

    internal fun hasOffsetOf(other: MagCalData): Boolean =
        offsetX == other.offsetX && offsetY == other.offsetY && offsetZ == other.offsetZ
}

public data class SensorCalData(
    val gyroX: Int,
    val gyroY: Int,
    val gyroZ: Int,
    val hgX: Float,
    val hgY: Float,
    val hgZ: Float,
    val calibratedOnUnitID: String,
    val calibratedAtMs: Long,
) {
    /** As [MagCalData.isFinite]. */
    internal val isFinite: Boolean get() = hgX.isFinite() && hgY.isFinite() && hgZ.isFinite()

    /** A part a board has not stored comes from it as zeros ([CalibrationSync.gyro]). */
    internal val hasGyro: Boolean get() = gyroX != 0 || gyroY != 0 || gyroZ != 0
    internal val hasHighG: Boolean get() = hgX != 0f || hgY != 0f || hgZ != 0f
}

/** A board's saved calibrations; null = none saved. */
public data class BoardCalibrations(val mag: MagCalData? = null, val sensor: SensorCalData? = null)

/** What [RocketProfileStore.magCalNote] says of a board's magnetometer calibration. */
public data class MagCalNote(
    val text: String,
    /** It is from another rocket than the one the board is in. */
    val isElsewhere: Boolean,
)

/** What [RocketProfileStore.magCalElsewhere] says of a board's magnetometer calibration. */
public data class MagCalOrigin(
    /** The board has one that is not known to be from the rocket asked about. */
    val isElsewhere: Boolean,
    /** The name of the rocket that one is from, while that exists. */
    val rocket: String?,
)

/** Why the app took a board out of its rocket by itself; told when it asks for the board's rocket. */
public enum class UnassignReason {
    /** The flight computer has no stored settings: it was erased or replaced. */
    ERASED,

    /** An older build's store: the board's settings were not the ones its rocket got. */
    DIFFERED,
}

/**
 * What putting a board of [family] in a rocket that owns [owned] does: the
 * board is sent those groups and read for the rest.  Only groups that apply to
 * it.
 */
public class BoardMove(owned: Set<ConfigGroup>, family: BoardFamily?) {
    public val sends: Set<ConfigGroup> = ConfigGroups.applyingTo(family) intersect owned
    public val reads: Set<ConfigGroup> = ConfigGroups.applyingTo(family) - owned
}

/** All [BoardRecord]s in one JSON object, keyed by hardware ID; decode-with-defaults. */
public object BoardRecordCodec {

    public fun encode(boards: Map<String, BoardRecord>): String =
        JsonObject(boards.toSortedMap().mapValues { (_, b) -> encode(b) }).toString()

    /** Null only on unparseable JSON; an entry that is not an object loses that board alone. */
    public fun decode(text: String, nowMs: Long): Map<String, BoardRecord>? {
        val o = runCatching { Json.parseToJsonElement(text).jsonObject }.getOrNull() ?: return null
        return o.mapNotNull { (unitId, v) -> (v as? JsonObject)?.let { unitId to decode(it, nowMs) } }.toMap()
    }

    private fun encode(b: BoardRecord): JsonObject = buildJsonObject {
        b.rocketId?.let { put("rocketId", jsonOf(it)) }
        b.lastRocketId?.let { put("lastRocketId", jsonOf(it)) }
        put("owed", ConfigGroups.toJson(b.owed))
        if (b.tooOldFor.isNotEmpty()) put("tooOldFor", ConfigGroups.toJson(b.tooOldFor))
        b.pyroOver?.let { put("pyroOver", encode(it)) }
        b.magCal?.let { cal ->
            put(
                "magCal",
                buildJsonObject {
                    put("offsetX", JsonPrimitive(cal.offsetX))
                    put("offsetY", JsonPrimitive(cal.offsetY))
                    put("offsetZ", JsonPrimitive(cal.offsetZ))
                    put("fieldR_uT", JsonPrimitive(cal.fieldRuT))
                    put("residualUT", JsonPrimitive(cal.residualUT))
                    put("calibratedOnUnitID", JsonPrimitive(cal.calibratedOnUnitID))
                    put("calibratedAt", appleDate(cal.calibratedAtMs))
                    cal.rocketId?.let { put("rocketId", jsonOf(it)) }
                },
            )
        }
        b.sensorCal?.let { cal ->
            put(
                "sensorCal",
                buildJsonObject {
                    put("gyroX", JsonPrimitive(cal.gyroX))
                    put("gyroY", JsonPrimitive(cal.gyroY))
                    put("gyroZ", JsonPrimitive(cal.gyroZ))
                    put("hgX", JsonPrimitive(cal.hgX))
                    put("hgY", JsonPrimitive(cal.hgY))
                    put("hgZ", JsonPrimitive(cal.hgZ))
                    put("calibratedOnUnitID", JsonPrimitive(cal.calibratedOnUnitID))
                    put("calibratedAt", appleDate(cal.calibratedAtMs))
                },
            )
        }
    }

    private fun decode(o: JsonObject, nowMs: Long): BoardRecord = BoardRecord(
        rocketId = o.uuid("rocketId"),
        lastRocketId = o.uuid("lastRocketId"),
        owed = ConfigGroups.fromJson(o["owed"]),
        tooOldFor = ConfigGroups.fromJson(o["tooOldFor"]),
        pyroOver = (o["pyroOver"] as? JsonObject)?.let(::pyroOver),
        magCal = magCal(o, nowMs),
        sensorCal = sensorCal(o, nowMs),
    )

    private fun encode(over: PyroOver): JsonObject = buildJsonObject {
        if (over.any) put("any", JsonPrimitive(true))
        if (over.held.isNotEmpty()) {
            put("held", JsonArray(over.held.map { channels -> JsonArray(channels.map(::encode)) }))
        }
    }

    /** A channel under the names iOS has for its fields. */
    private fun encode(c: PyroChannelConfig): JsonObject = buildJsonObject {
        put("enabled", JsonPrimitive(c.enabled))
        put("mode", JsonPrimitive(c.mode))
        put("value", JsonPrimitive(c.value))
        put("maxTiltDeg", JsonPrimitive(c.maxTiltDeg))
        put("maxTiltEverDeg", JsonPrimitive(c.maxTiltEverDeg))
        put("minHeightM", JsonPrimitive(c.minHeightM))
        put("minClimbMps", JsonPrimitive(c.minClimbMps))
        put("untilOn", JsonPrimitive(c.untilTiltOn))
        put("untilTiltDeg", JsonPrimitive(c.untilTiltDeg))
        put("untilMaxDelayS", JsonPrimitive(c.untilMaxDelayS))
    }

    /** Settings that cannot be read are left out: what is not known to be held is asked about. */
    private fun pyroOver(o: JsonObject): PyroOver = PyroOver(
        any = (o["any"] as? JsonPrimitive)?.booleanOrNull == true,
        held = (o["held"] as? JsonArray).orEmpty().mapNotNull { channels ->
            (channels as? JsonArray)?.map { (it as? JsonObject)?.let(::channel) ?: return@mapNotNull null }
                ?.takeIf { it.size == PYRO_CHANNELS }
        },
    )

    private fun channel(o: JsonObject): PyroChannelConfig? {
        return PyroChannelConfig(
            enabled = (o["enabled"] as? JsonPrimitive)?.booleanOrNull ?: return null,
            mode = o.int("mode") ?: return null,
            value = o.float("value") ?: return null,
            maxTiltDeg = o.int("maxTiltDeg") ?: return null,
            maxTiltEverDeg = o.int("maxTiltEverDeg") ?: return null,
            minHeightM = o.float("minHeightM") ?: return null,
            minClimbMps = o.float("minClimbMps") ?: return null,
            untilTiltOn = (o["untilOn"] as? JsonPrimitive)?.booleanOrNull ?: return null,
            untilTiltDeg = o.int("untilTiltDeg") ?: return null,
            untilMaxDelayS = o.float("untilMaxDelayS") ?: return null,
        )
    }

    private const val PYRO_CHANNELS = 4

    /** [o]'s "magCal"; older builds kept it in their settings records, in the same shape. */
    internal fun magCal(o: JsonObject, nowMs: Long): MagCalData? = (o["magCal"] as? JsonObject)?.let { c ->
        MagCalData(
            offsetX = c.int("offsetX") ?: return null,
            offsetY = c.int("offsetY") ?: return null,
            offsetZ = c.int("offsetZ") ?: return null,
            fieldRuT = c.float("fieldR_uT") ?: 0f,
            residualUT = c.float("residualUT") ?: 0f,
            calibratedOnUnitID = c.str("calibratedOnUnitID") ?: "",
            calibratedAtMs = c.dateMs("calibratedAt") ?: nowMs,
            rocketId = c.uuid("rocketId"),
        )
    }

    /** [o]'s "sensorCal", as [magCal]. */
    internal fun sensorCal(o: JsonObject, nowMs: Long): SensorCalData? = (o["sensorCal"] as? JsonObject)?.let { c ->
        SensorCalData(
            gyroX = c.int("gyroX") ?: return null,
            gyroY = c.int("gyroY") ?: return null,
            gyroZ = c.int("gyroZ") ?: return null,
            hgX = c.float("hgX") ?: 0f,
            hgY = c.float("hgY") ?: 0f,
            hgZ = c.float("hgZ") ?: 0f,
            calibratedOnUnitID = c.str("calibratedOnUnitID") ?: "",
            calibratedAtMs = c.dateMs("calibratedAt") ?: nowMs,
        )
    }
}
