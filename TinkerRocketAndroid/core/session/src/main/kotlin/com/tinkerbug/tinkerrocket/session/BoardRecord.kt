package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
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
    /** The board's saved calibrations, tagged with its hardware ID. */
    val magCal: MagCalData? = null,
    val sensorCal: SensorCalData? = null,
)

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
}

/** A board's saved calibrations; null = none saved. */
public data class BoardCalibrations(val mag: MagCalData? = null, val sensor: SensorCalData? = null)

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
        magCal = magCal(o, nowMs),
        sensorCal = sensorCal(o, nowMs),
    )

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
