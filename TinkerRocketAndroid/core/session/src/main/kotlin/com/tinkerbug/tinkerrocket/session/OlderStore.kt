package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.jsonObject
import java.util.UUID

/*
 * The settings stores of the builds before 2026-12-22, which kept one record
 * per board in each rocket, and what becomes of them
 * (docs/plans/rockets-and-devices.md, "Stores from an older build").
 */

/**
 * One of those records (`rocket_profiles/<UUID>.json`).  With a board it is
 * *read* ([boardReadAtMs]) or never read; without one it is its rocket's
 * starting settings.
 */
internal data class OlderRecord(
    /** Its values, under the record's own id. */
    val settings: RocketProfile,
    /** Null only in a record from before rockets (2026-11-27). */
    val rocketId: UUID?,
    val unitId: String?,
    /** The groups edited while the board was away, or owed after a move. */
    val queue: Set<ConfigGroup>,
    val boardReadAtMs: Long?,
    val magCal: MagCalData?,
    val sensorCal: SensorCalData?,
) {
    val isRead: Boolean get() = unitId != null && boardReadAtMs != null

    /** When the board was last seen or the record last edited.  Not [RocketProfile.updatedAtMs]
     *  alone: renaming a rocket touched every record's. */
    val lastSeenMs: Long
        get() = maxOf(boardReadAtMs ?: 0L, if (queue.isNotEmpty() || boardReadAtMs == null) settings.updatedAtMs else 0L)

    /** For pyro, the factory default is every channel off, whatever its triggers say. */
    fun isDefault(g: ConfigGroup): Boolean =
        if (g == ConfigGroup.PYRO) !settings.anyPyroOn else ConfigGroups.same(settings, FACTORY, g)

    companion object {
        private val FACTORY = RocketProfile.makeDefault("", 0L)

        fun decode(text: String, nowMs: Long): OlderRecord? {
            val settings = RocketProfileCodec.decode(text, nowMs) ?: return null
            val o = Json.parseToJsonElement(text).jsonObject
            return OlderRecord(
                settings = settings,
                rocketId = o.uuid("rocketId"),
                unitId = o.str("lastUsedUnitID")?.takeIf { it.isNotEmpty() },
                queue = ConfigGroups.fromJson(o["pendingGroups"]),
                boardReadAtMs = o.dateMs("boardReadAt"),
                magCal = BoardRecordCodec.magCal(o, nowMs),
                sensorCal = BoardRecordCodec.sensorCal(o, nowMs),
            )
        }
    }
}

/**
 * One rocket's settings made from its older [records] (its own, in any order)
 * and the boards [here], in it by the old map.
 *
 * Nothing new is sent to a board because the app was updated: a rocket owns
 * only what somebody set, and a board that held other settings than the ones
 * the rocket gets leaves it.
 */
internal class ConvertedRocket(
    rocket: Rocket,
    records: List<OlderRecord>,
    here: Collection<String>,
    private val familyOf: (String) -> BoardFamily?,
) {
    /** The rocket's values and the groups it owns. */
    val settings: RocketProfile

    /** What each board of `here` is owed; null for one that leaves the rocket. */
    val owed: Map<String, Set<ConfigGroup>?>

    init {
        // Boards in the rocket before starting settings before the rest, read
        // before never read; then a pyro channel on, then the last one seen.
        val ordered = records.sortedWith(
            compareBy<OlderRecord> {
                when {
                    it.unitId in here -> if (it.isRead) 0 else 1
                    it.unitId == null -> 2
                    else -> if (it.isRead) 3 else 4
                }
            }
                .thenBy { !it.settings.anyPyroOn }
                .thenByDescending { it.lastSeenMs }
                .thenBy { it.settings.id.toString() },
        )
        var values = RocketProfile.makeDefault(rocket.name, rocket.updatedAtMs).inStepWith(rocket)
        val owned = mutableSetOf<ConfigGroup>()
        for (g in ConfigGroup.entries) {
            val source = ordered.firstOrNull { it.hasValue(g) } ?: continue
            values = ConfigGroups.copy(g, from = source.settings, to = values)
            val queued = ordered.any {
                it.isRead && it.applies(g) && g in it.queue && ConfigGroups.same(it.settings, values, g)
            }
            if (!source.isDefault(g) || queued) owned += g
        }
        settings = values.copy(ownedGroups = owned)

        // A value a rocket would refuse was never on the board: it is owed, and
        // the app says why it is not sent.
        val refused = owned.filter { SettingsLimits.refuses(it, settings) }
        owed = here.associateWith { unitId ->
            val record = ordered.firstOrNull { it.unitId == unitId }
            when {
                record == null -> if (owned.isEmpty()) emptySet() else null
                record.staysIn(settings) -> (record.queue intersect owned) + refused.filter { record.applies(it) }
                else -> null
            }
        }
    }

    private fun OlderRecord.applies(g: ConfigGroup): Boolean = unitId != null && g.appliesTo(familyOf(unitId))

    /** What the record says of [g] is a value the rocket can take. */
    private fun OlderRecord.hasValue(g: ConfigGroup): Boolean = when {
        isRead -> applies(g)
        unitId != null -> g in queue && !isDefault(g)
        else -> !isDefault(g)
    }

    /** The board holds [rocket]'s settings, or was going to be sent all of them. */
    private fun OlderRecord.staysIn(rocket: RocketProfile): Boolean {
        val all = ConfigGroup.entries.filter { applies(it) }
        val compared = if (isRead) all else all.filter { it in rocket.ownedGroups }
        return (isRead || queue.containsAll(compared)) &&
            compared.all { ConfigGroups.sameOnWire(settings, rocket, it) }
    }
}
