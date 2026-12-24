package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.jsonObject
import java.io.File
import java.util.UUID

/**
 * Where the active settings-set id, the board → rocket map and the migration
 * flag persist (iOS: UserDefaults; Android: SharedPreferences "rocket_profiles"
 * keys `active_id`, `rocket_of_board`, `rockets_migrated_v2`).  The map and the
 * flag have do-nothing defaults so a test double that only cares about the
 * active id stays two lines; such a store forgets the map across a reload and
 * re-runs the (idempotent) migration on every load.
 */
public interface ActiveProfileStorage {
    public fun loadActiveId(): String?
    public fun saveActiveId(id: String?)

    /** The board → rocket map as a JSON object of unitID → uppercase UUID. */
    public fun loadRocketOfBoardJson(): String? = null
    public fun saveRocketOfBoardJson(json: String) {}

    public fun loadRocketsMigrated(): Boolean = false
    public fun saveRocketsMigrated(done: Boolean) {}
}

/**
 * Rockets and the board settings sets in them (docs/plans/rockets-and-devices.md).
 *
 * A [Rocket] is one file under [rocketsDirectory]; a board settings set (a
 * [RocketProfile] with [RocketProfile.rocketId]) is one file under
 * [directory], as profiles always were.  A rocket holds at most one set per
 * board ([RocketProfile.lastUsedUnitID]) plus, optionally, one set with no
 * board: its starting settings, which the first board added takes over.  A
 * board can have a set in several rockets; it flies in ONE, the last it was
 * in, held in the board → rocket map ([rocketOfBoardMap]).
 *
 * A corrupt file loses one rocket or one set, never the lot.  Atomic writes
 * (temp + rename).  Single-writer: call mutators from the fleet dispatcher.
 */
public class RocketProfileStore(
    private val directory: File,
    private val activeStorage: ActiveProfileStorage,
    private val rocketsDirectory: File = File(directory, "rockets"),
    /** Deleting a rocket also deletes its pre-flight config (keyed by rocket id). */
    private val preflight: PreflightStore? = null,
    private val nowMs: () -> Long = System::currentTimeMillis,
) {
    private val _profiles = MutableStateFlow<List<RocketProfile>>(emptyList())

    /** Every board settings set, starting settings included. */
    public val profiles: StateFlow<List<RocketProfile>> = _profiles.asStateFlow()

    private val _rockets = MutableStateFlow<List<Rocket>>(emptyList())

    /** Every rocket, sorted by name. */
    public val rockets: StateFlow<List<Rocket>> = _rockets.asStateFlow()

    private val _rocketOfBoard = MutableStateFlow<Map<String, UUID>>(emptyMap())

    /** unitID → the rocket the board is in now (the last one it was in). */
    public val rocketOfBoardMap: StateFlow<Map<String, UUID>> = _rocketOfBoard.asStateFlow()

    private val _activeId = MutableStateFlow<UUID?>(null)
    public val activeId: StateFlow<UUID?> = _activeId.asStateFlow()

    /** The active settings set: the connected board's set in its rocket, or the last one. */
    public val activeProfile: RocketProfile?
        get() = _activeId.value?.let { profile(it) }

    /** The rocket of the active settings set. */
    public val activeRocket: Rocket?
        get() = activeProfile?.rocketId?.let { rocket(it) }

    init {
        load()
        loadRockets()
        loadMap()
        if (!activeStorage.loadRocketsMigrated()) {
            migrate()
            activeStorage.saveRocketsMigrated(true)
        }
        _activeId.value = activeStorage.loadActiveId()
            ?.let { runCatching { UUID.fromString(it) }.getOrNull() }
            ?.takeIf { id -> _profiles.value.any { it.id == id } }
    }

    // ── Rockets ──────────────────────────────────────────────────────────

    public fun rocket(id: UUID): Rocket? = _rockets.value.firstOrNull { it.id == id }

    public fun addRocket(name: String): Rocket {
        val rocket = Rocket.makeDefault(dedupedRocketName(name.trim().ifEmpty { "Rocket" }), nowMs())
        _rockets.value = sortedRockets(_rockets.value + rocket)
        saveRocket(rocket)
        return rocket
    }

    public fun renameRocket(id: UUID, newName: String) {
        val current = rocket(id) ?: return
        val name = newName.trim()
        if (name.isEmpty() || name == current.name) return
        updateRocket(id) { it.copy(name = dedupedRocketName(name)) }
        val renamed = rocket(id)?.name ?: return
        // The sets' own names are display only ("<rocket> · <board>"); keep
        // them in step without touching their updatedAt, which the
        // "newest set for a board" rule reads.
        _profiles.value.filter { it.rocketId == id }.forEach { p ->
            val board = p.name.removePrefix("${current.name} · ").takeIf { it != p.name }
            rewrite(p.copy(name = setName(renamed, p.lastUsedUnitID, board)))
        }
    }

    public fun updateRocket(id: UUID, mutate: (Rocket) -> Rocket) {
        val updated = _rockets.value.map { r ->
            if (r.id == id) mutate(r).copy(id = r.id, updatedAtMs = nowMs()) else r
        }
        _rockets.value = sortedRockets(updated)
        updated.firstOrNull { it.id == id }?.let { saveRocket(it) }
    }

    /** The rocket, its board settings, the map entries naming it and its pre-flight config. */
    public fun deleteRocket(id: UUID) {
        _rockets.value = _rockets.value.filterNot { it.id == id }
        rocketFileFor(id).delete()
        val gone = _profiles.value.filter { it.rocketId == id }
        _profiles.value = _profiles.value.filterNot { it.rocketId == id }
        gone.forEach { fileFor(it.id).delete() }
        val map = _rocketOfBoard.value.filterValues { it != id }
        if (map != _rocketOfBoard.value) setMap(map)
        if (_activeId.value != null && gone.any { it.id == _activeId.value }) setActive(null)
        preflight?.deleteConfig(id)
    }

    /**
     * A copy with a new id named "<name> copy": notes and recovery come along;
     * the source's starting settings, or else its first board's settings,
     * become the copy's starting settings, with the board and the
     * calibrations dropped (#1058: those are board-specific).  No boards.
     * Its pre-flight checklist comes along too (steps and order, no ticks):
     * the copy is the same airframe to prep.
     */
    public fun duplicateRocket(id: UUID): Rocket? {
        val source = rocket(id) ?: return null
        val now = nowMs()
        val copy = source.copy(
            id = UUID.randomUUID(),
            name = dedupedRocketName("${source.name} copy"),
            createdAtMs = now,
            updatedAtMs = now,
        )
        _rockets.value = sortedRockets(_rockets.value + copy)
        saveRocket(copy)
        val seed = startingSettings(id) ?: boardSettings(id).firstOrNull()
        if (seed != null) {
            val starting = seed.copy(
                id = UUID.randomUUID(),
                name = setName(copy.name, null, null),
                createdAtMs = now,
                updatedAtMs = now,
                rocketId = copy.id,
                lastUsedUnitID = null,
                pendingGroups = emptyList(),
                boardReadAtMs = null,
                magCal = null,
                sensorCal = null,
            )
            _profiles.value = _profiles.value + starting
            save(starting)
        }
        preflight?.copyChecklist(id, copy.id)
        return copy
    }

    // ── Settings sets in a rocket ────────────────────────────────────────

    public fun profile(id: UUID): RocketProfile? = _profiles.value.firstOrNull { it.id == id }

    /** The rocket's settings sets that have a board, the first board added first. */
    public fun boardSettings(rocketId: UUID): List<RocketProfile> =
        _profiles.value.filter { it.rocketId == rocketId && it.lastUsedUnitID != null }
            .sortedBy { it.createdAtMs }

    /** The rocket's settings with no board, for the first board added to it. */
    public fun startingSettings(rocketId: UUID): RocketProfile? =
        _profiles.value.firstOrNull { it.rocketId == rocketId && it.lastUsedUnitID == null }

    public fun settings(rocketId: UUID, unitId: String): RocketProfile? =
        _profiles.value.firstOrNull { it.rocketId == rocketId && it.lastUsedUnitID == unitId }

    /** Every rocket [unitId] has settings in, by name. */
    public fun rocketsContaining(unitId: String): List<Rocket> {
        if (unitId.isEmpty()) return emptyList()
        val ids = _profiles.value.filter { it.lastUsedUnitID == unitId }.mapNotNull { it.rocketId }.toSet()
        return _rockets.value.filter { it.id in ids }
    }

    /** The rocket the board is in now (the map), or null. */
    public fun rocketOfBoard(unitId: String): Rocket? =
        _rocketOfBoard.value[unitId]?.let { rocket(it) }

    /**
     * The board's settings set in [rocketId], creating it if missing: from the
     * rocket's starting settings when there are some (they become this
     * board's, every group pending, so they are sent at its first connect),
     * otherwise factory defaults never read from the board.  Does not move the
     * board (see [moveBoard]).
     */
    public fun addBoard(unitId: String, rocketId: UUID, boardName: String? = null): RocketProfile? {
        if (unitId.isEmpty()) return null
        val rocket = rocket(rocketId) ?: return null
        settings(rocketId, unitId)?.let { return it }
        val starting = startingSettings(rocketId)
        val set = if (starting != null) {
            starting.copy(
                name = setName(rocket.name, unitId, boardName),
                lastUsedUnitID = unitId,
                pendingGroups = ActiveRocketSyncer.ConfigGroup.entries.map { it.name },
                updatedAtMs = nowMs(),
            )
        } else {
            RocketProfile.makeDefault(setName(rocket.name, unitId, boardName), nowMs())
                .copy(rocketId = rocketId, lastUsedUnitID = unitId)
        }
        _profiles.value = _profiles.value.filterNot { it.id == set.id } + set
        save(set)
        return set
    }

    /**
     * Put the board in [rocketId] (adding it if needed) and make that the
     * rocket it flies in.  A set read from the board before holds the
     * settings it had in this rocket, while the board itself holds the old
     * rocket's: every group becomes pending, so they are sent at the next
     * connection.  Moving a board into the rocket it is already in changes
     * nothing.
     */
    public fun moveBoard(unitId: String, rocketId: UUID, boardName: String? = null): RocketProfile? {
        val set = addBoard(unitId, rocketId, boardName) ?: return null
        if (_rocketOfBoard.value[unitId] == rocketId) return set
        val moved = if (set.boardReadAtMs != null) {
            update(set.id) {
                it.copy(pendingGroups = ActiveRocketSyncer.ConfigGroup.entries.map { g -> g.name })
            }
            profile(set.id) ?: set
        } else {
            set
        }
        setMap(_rocketOfBoard.value + (unitId to rocketId))
        return moved
    }

    /** Delete the board's settings in [rocketId]; the board leaves it if it was flying there. */
    public fun removeBoard(unitId: String, rocketId: UUID) {
        val set = settings(rocketId, unitId)
        if (set != null) {
            _profiles.value = _profiles.value.filterNot { it.id == set.id }
            fileFor(set.id).delete()
            if (_activeId.value == set.id) setActive(null)
        }
        if (_rocketOfBoard.value[unitId] == rocketId) setMap(_rocketOfBoard.value - unitId)
    }

    /**
     * #1658: the board's settings set in the rocket it is in now, falling back
     * to the newest set naming it.  Same as iOS `profile(boundToUnitID:)`.
     */
    public fun profileBoundTo(unitId: String): RocketProfile? {
        if (unitId.isEmpty()) return null
        _rocketOfBoard.value[unitId]?.let { rid -> settings(rid, unitId)?.let { return it } }
        return newestSetFor(unitId)
    }

    /**
     * #1676: the settings of a board heard through a base station (iOS
     * `profile(networkID:rocketID:name:relayedID:knownDevices:)`): the unit
     * ID the base station relays ([relayedId]), or else (network, rocket ID)
     * with the relayed [name] picking between two records that share the ID,
     * names its My Devices record ([KnownDeviceStore.rocket]), and that
     * record's unit ID names the bound settings ([profileBoundTo]), offline
     * edits included. Null when the board has never been on a direct
     * Bluetooth link (no record, so no unit ID) or has no settings: never the
     * [activeProfile], which belongs to whichever board was connected last.
     */
    public fun profileFor(
        networkId: Int,
        rocketId: Int,
        name: String?,
        knownDevices: KnownDeviceStore,
        relayedId: String? = null,
    ): RocketProfile? {
        val record = knownDevices.rocket(networkId, rocketId, name, relayedId) ?: return null
        return profileBoundTo(record.unitID)
    }

    /** The most recently updated set naming [unitId] in an existing rocket. */
    internal fun newestSetFor(unitId: String): RocketProfile? =
        _profiles.value.filter { it.lastUsedUnitID == unitId && it.rocketId?.let(::rocket) != null }
            .maxByOrNull { it.updatedAtMs }

    /** The syncer's step 2 fallback: record that the board is in [rocketId]. */
    internal fun noteRocketOfBoard(unitId: String, rocketId: UUID) {
        if (unitId.isEmpty() || _rocketOfBoard.value[unitId] == rocketId) return
        setMap(_rocketOfBoard.value + (unitId to rocketId))
    }

    public fun setActive(id: UUID?) {
        _activeId.value = id?.takeIf { candidate -> _profiles.value.any { it.id == candidate } }
        activeStorage.saveActiveId(_activeId.value?.toString()?.uppercase())
    }

    public fun update(id: UUID, mutate: (RocketProfile) -> RocketProfile) {
        val updated = _profiles.value.map { p ->
            if (p.id == id) mutate(p).copy(id = p.id, updatedAtMs = nowMs()) else p
        }
        _profiles.value = updated
        updated.firstOrNull { it.id == id }?.let { save(it) }
    }

    /**
     * An edit with the board away: like [update], and every group whose fields
     * changed joins [RocketProfile.pendingGroups], to be sent the next time
     * that board connects in this rocket.
     */
    public fun updateOffline(id: UUID, mutate: (RocketProfile) -> RocketProfile) {
        val before = profile(id) ?: return
        val after = mutate(before)
        val changed = ConfigGroups.changed(before, after)
        update(id) { after.copy(pendingGroups = ConfigGroups.union(before.pendingGroups, changed)) }
    }

    /** The board's settings were just read from or sent to it: nothing is owed. */
    public fun markBoardRead(id: UUID) {
        update(id) { it.copy(pendingGroups = emptyList(), boardReadAtMs = nowMs()) }
    }

    /**
     * The active settings set with its rocket's recovery figures in the
     * recovery fields: what the landing predictor and the voice callouts read
     * (recovery from the rocket, pyro channels from the board's set).
     */
    public fun activeFlightProfile(): RocketProfile? {
        val p = activeProfile ?: return null
        val r = activeRocket ?: return p
        return p.copy(
            drogueRateFps = r.drogueRateFps,
            mainRateFps = r.mainRateFps,
            mainDeployAltAglFt = r.mainDeployAltAglFt,
        )
    }

    // ── Migration ────────────────────────────────────────────────────────

    /**
     * Once (`rockets_migrated_v2`): every profile with no rocket becomes a
     * rocket with the profile's id, name, notes, recovery and dates (unless a
     * rocket with that id exists).  A profile with a board keeps it, read at
     * its last update, and puts the board in the map; several claiming one
     * board resolve to the most recently updated (the #915 rule).  An
     * unbound profile becomes the rocket's starting settings.  Profile
     * dates are kept: nothing about the settings changed.
     */
    private fun migrate() {
        val unmigrated = _profiles.value.filter { it.rocketId == null }
        if (unmigrated.isEmpty()) return
        var rockets = _rockets.value
        val migrated = unmigrated.map { p ->
            if (rockets.none { it.id == p.id }) {
                val r = Rocket(
                    id = p.id, name = p.name, notes = p.notes,
                    createdAtMs = p.createdAtMs, updatedAtMs = p.updatedAtMs,
                    drogueRateFps = p.drogueRateFps, mainRateFps = p.mainRateFps,
                    mainDeployAltAglFt = p.mainDeployAltAglFt,
                )
                rockets = rockets + r
                saveRocket(r)
            }
            p.copy(
                rocketId = p.id,
                boardReadAtMs = if (p.lastUsedUnitID != null) p.boardReadAtMs ?: p.updatedAtMs else null,
            )
        }
        _rockets.value = sortedRockets(rockets)
        val byId = migrated.associateBy { it.id }
        _profiles.value = _profiles.value.map { byId[it.id] ?: it }
        migrated.forEach { save(it) }

        var map = _rocketOfBoard.value
        migrated.mapNotNull { it.lastUsedUnitID }.distinct().forEach { unit ->
            if (unit in map) return@forEach
            val winner = _profiles.value.filter { it.lastUsedUnitID == unit && it.rocketId != null }
                .maxByOrNull { it.updatedAtMs } ?: return@forEach
            map = map + (unit to winner.rocketId!!)
        }
        if (map != _rocketOfBoard.value) setMap(map)
    }

    // ── Disk ─────────────────────────────────────────────────────────────

    private fun fileFor(id: UUID) = File(directory, "${id.toString().uppercase()}.json")

    private fun rocketFileFor(id: UUID) = File(rocketsDirectory, "${id.toString().uppercase()}.json")

    private fun load() {
        directory.mkdirs()
        val loaded = directory.listFiles { f -> f.isFile && f.extension == "json" }
            .orEmpty()
            .mapNotNull { f ->
                // Skip-corrupt: one bad file loses one profile, never the set.
                runCatching { RocketProfileCodec.decode(f.readText(), nowMs()) }.getOrNull()
            }
        _profiles.value = loaded
    }

    private fun loadRockets() {
        rocketsDirectory.mkdirs()
        val loaded = rocketsDirectory.listFiles { f -> f.isFile && f.extension == "json" }
            .orEmpty()
            .mapNotNull { f -> runCatching { RocketCodec.decode(f.readText(), nowMs()) }.getOrNull() }
        _rockets.value = sortedRockets(loaded)
    }

    private fun loadMap() {
        val text = activeStorage.loadRocketOfBoardJson() ?: return
        val obj = runCatching { Json.parseToJsonElement(text).jsonObject }.getOrNull() ?: return
        _rocketOfBoard.value = obj.mapNotNull { (unit, v) ->
            val s = (v as? JsonPrimitive)?.takeIf { it.isString }?.content ?: return@mapNotNull null
            runCatching { UUID.fromString(s) }.getOrNull()?.let { unit to it }
        }.toMap()
    }

    private fun setMap(map: Map<String, UUID>) {
        _rocketOfBoard.value = map
        activeStorage.saveRocketOfBoardJson(
            JsonObject(map.mapValues { JsonPrimitive(it.value.toString().uppercase()) }).toString(),
        )
    }

    /** Saves [p] as it is, without stamping updatedAt (see [renameRocket]). */
    private fun rewrite(p: RocketProfile) {
        _profiles.value = _profiles.value.map { if (it.id == p.id) p else it }
        save(p)
    }

    private fun save(profile: RocketProfile) =
        atomicWrite(directory, fileFor(profile.id), RocketProfileCodec.encode(profile))

    private fun saveRocket(rocket: Rocket) =
        atomicWrite(rocketsDirectory, rocketFileFor(rocket.id), RocketCodec.encode(rocket))

    private fun atomicWrite(dir: File, file: File, text: String) {
        dir.mkdirs()
        val tmp = File(dir, "${file.name}.tmp")
        tmp.writeText(text)
        check(tmp.renameTo(file) || file.let { tmp.copyTo(it, overwrite = true); tmp.delete(); true })
    }

    private fun sortedRockets(list: List<Rocket>) =
        list.sortedWith(compareBy<Rocket> { it.name.lowercase() }.thenBy { it.createdAtMs })

    private fun dedupedRocketName(name: String): String {
        val names = _rockets.value.map { it.name }.toSet()
        if (name !in names) return name
        var i = 2
        while ("$name $i" in names) i++
        return "$name $i"
    }

    private fun setName(rocketName: String, unitId: String?, boardName: String?): String =
        if (unitId == null) "$rocketName · starting settings"
        else "$rocketName · ${boardName?.takeIf { it.isNotBlank() } ?: unitId}"
}
