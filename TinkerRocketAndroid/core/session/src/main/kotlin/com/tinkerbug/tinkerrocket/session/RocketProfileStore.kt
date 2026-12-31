package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.MagCalStatus
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.jsonObject
import java.io.File
import java.util.UUID

/**
 * Where the active rocket's id persists (iOS: UserDefaults; Android:
 * SharedPreferences "rocket_profiles", key `active_rocket`), and what the
 * builds before 2026-12-22 kept beside it (`active_id`, `rocket_of_board`,
 * `rockets_migrated_v2`), which converting their store reads.  Those have
 * do-nothing defaults so a test double that only cares about the active rocket
 * stays two lines.
 */
public interface ActiveProfileStorage {
    public fun loadActiveId(): String?
    public fun saveActiveId(id: String?)

    /** The older builds' active settings record, by its own id. */
    public fun loadOlderActiveId(): String? = null

    /** Their board → rocket map, a JSON object of unitID → uppercase UUID. */
    public fun loadRocketOfBoardJson(): String? = null

    /** Whether each of their profiles has a rocket (2026-11-27). */
    public fun loadRocketsMigrated(): Boolean = false
    public fun saveRocketsMigrated(done: Boolean) {}
}

/**
 * Rockets, their settings, and the boards that fly in them
 * (docs/plans/rockets-and-devices.md).
 *
 * Under [directory]: a file per [Rocket] (`rockets/`), a file per rocket's
 * settings ([RocketProfile], `rocket_settings/`), and one file for all boards
 * ([BoardRecord], `boards.json`), which alone says which rocket a board is in.
 * A rocket always has settings.  A corrupt file loses one rocket or its
 * settings, never the lot.  Atomic writes (temp + rename), and none that fails
 * is an error to the caller ([save], [boardsUnsaved], [changesUnsaved]).
 * Single-writer: call mutators from the fleet dispatcher.
 */
public class RocketProfileStore(
    private val directory: File,
    private val activeStorage: ActiveProfileStorage,
    /** Deleting a rocket also deletes its pre-flight config (keyed by rocket id). */
    private val preflight: PreflightStore? = null,
    /** A board's family as My Devices has it; null = not known. */
    private val family: (unitId: String) -> BoardFamily? = { null },
    /** Whether My Devices has no record of a board ([KnownDeviceStore.isForgotten]). */
    private val isForgotten: (unitId: String) -> Boolean = { false },
    /** Where a failed write goes, with what could not be written. */
    private val logError: (String, Throwable) -> Unit = { _, _ -> },
    private val nowMs: () -> Long = System::currentTimeMillis,
) {
    private val rocketsDirectory = File(directory, "rockets")
    private val settingsDirectory = File(directory, "rocket_settings")
    private val boardsFile = File(directory, "boards.json")
    private val olderDirectory = File(directory, "rocket_profiles")

    private val _rockets = MutableStateFlow<List<Rocket>>(emptyList())

    /** Every rocket, sorted by name. */
    public val rockets: StateFlow<List<Rocket>> = _rockets.asStateFlow()

    private val _profiles = MutableStateFlow<List<RocketProfile>>(emptyList())

    /** Every rocket's settings. */
    public val profiles: StateFlow<List<RocketProfile>> = _profiles.asStateFlow()

    private val _boards = MutableStateFlow<Map<String, BoardRecord>>(emptyMap())

    /** What is kept for each flight computer, by hardware ID. */
    public val boards: StateFlow<Map<String, BoardRecord>> = _boards.asStateFlow()

    private val _boardsUnsaved = MutableStateFlow(false)

    /**
     * What is kept for the boards could not be written: opened again, the app
     * would not know which rocket a board was put in, or what it is owed.
     */
    public val boardsUnsaved: StateFlow<Boolean> = _boardsUnsaved.asStateFlow()

    private val _changesUnsaved = MutableStateFlow(false)

    /**
     * A rocket's settings, or its own file, could not be written: opened again,
     * the app would have it as it was before the last change, or not at all.
     * It is said ([BoardText.CHANGES_UNSAVED]), and holds nothing back.
     */
    public val changesUnsaved: StateFlow<Boolean> = _changesUnsaved.asStateFlow()

    /** Why the app took a board out of its rocket; not kept across a restart. */
    private val reasons = mutableMapOf<String, UnassignReason>()

    private val _activeId = MutableStateFlow<UUID?>(null)

    /** The rocket of the board whose settings are synced, or were last; null while [suspendActive] holds. */
    public val activeId: StateFlow<UUID?> = _activeId.asStateFlow()
    private var savedActiveId: UUID? = null

    public val activeRocket: Rocket?
        get() = _activeId.value?.let { rocket(it) }

    /** The active rocket's settings. */
    public val activeProfile: RocketProfile?
        get() = _activeId.value?.let { settingsOf(it) }

    // What is in memory and not on disk yet ([save]).
    private var boardsToWrite = false
    private val settingsToWrite = mutableSetOf<UUID>()
    private val rocketsToWrite = mutableSetOf<UUID>()
    private val rocketsToDelete = mutableSetOf<UUID>()

    /** The older build's records that were converted, until they are moved away ([finishConversion]). */
    private var converted: List<File>? = null

    init {
        load()
    }

    // ── Rockets ──────────────────────────────────────────────────────────

    public fun rocket(id: UUID): Rocket? = _rockets.value.firstOrNull { it.id == id }

    /** A new rocket: factory defaults, owning nothing, no boards. */
    public fun addRocket(name: String): Rocket {
        val rocket = Rocket.makeDefault(dedupedRocketName(name.trim().ifEmpty { "Rocket" }), nowMs())
        add(rocket, RocketProfile.makeDefault(rocket.name, rocket.createdAtMs).inStepWith(rocket))
        return rocket
    }

    public fun renameRocket(id: UUID, newName: String) {
        val current = rocket(id) ?: return
        val name = newName.trim()
        if (name.isEmpty()) return
        val deduped = dedupedRocketName(name, besides = id)
        if (deduped != current.name) updateRocket(id) { it.copy(name = deduped) }
    }

    /** Its settings hold a copy of its name, notes and recovery numbers, kept in step here. */
    public fun updateRocket(id: UUID, mutate: (Rocket) -> Rocket) {
        val settings = settingsOf(id)
        val rocket = mutate(rocket(id) ?: return).following(settings?.pyroMain).copy(id = id, updatedAtMs = nowMs())
        keep(rocket)
        val inStep = settings?.inStepWith(rocket)
        if (inStep != null && inStep != settings) keep(inStep)
        save()
    }

    /** The rocket, its settings and its pre-flight config.  Its boards become Unassigned. */
    public fun deleteRocket(id: UUID) {
        keep(_boards.value.mapValues { (_, b) -> if (b.rocketId == id) b.unassigned(last = null) else b })
        if (savedActiveId == id) setActive(null)
        _rockets.value = _rockets.value.filterNot { it.id == id }
        _profiles.value = _profiles.value.filterNot { it.id == id }
        rocketsToWrite -= id
        settingsToWrite -= id
        rocketsToDelete += id
        save()
        preflight?.deleteChecklists(id)
    }

    /**
     * A copy with a new id named "<name> copy": notes, recovery, settings and
     * the groups it owns come along; no boards.  A pre-flight checklist comes
     * along too (steps and order, no ticks): the copy is the same airframe to
     * prep.  It is the copy's own until a board is put in it, which then gets
     * it.
     */
    public fun duplicateRocket(id: UUID): Rocket? {
        val source = rocket(id) ?: return null
        val settings = settingsOf(id) ?: return null
        val now = nowMs()
        val copy = source.copy(
            id = UUID.randomUUID(),
            name = dedupedRocketName("${source.name} copy"),
            createdAtMs = now,
            updatedAtMs = now,
        )
        add(copy, settings.copy(createdAtMs = now, updatedAtMs = now).inStepWith(copy))
        preflight?.listToDuplicate(id, boardsIn(id))?.let { preflight.copyChecklist(it, ChecklistId(copy.id)) }
        return copy
    }

    private fun add(rocket: Rocket, settings: RocketProfile) {
        keep(settings)
        keep(rocket)
        save()
    }

    // ── A rocket's settings ──────────────────────────────────────────────

    /** Never null for a rocket that exists. */
    public fun settingsOf(rocketId: UUID): RocketProfile? = _profiles.value.firstOrNull { it.id == rocketId }

    public fun ownedBy(rocketId: UUID): Set<ConfigGroup> = settingsOf(rocketId)?.ownedGroups.orEmpty()

    /**
     * A person's edit, from any screen: the rocket owns every group it
     * changed, and [own] besides, and every board in the rocket is owed them,
     * a connected one included.  Only config-group values can change here.
     */
    public fun edit(rocketId: UUID, own: Set<ConfigGroup> = emptySet(), mutate: (RocketProfile) -> RocketProfile) {
        val before = settingsOf(rocketId) ?: return
        val after = mutate(before)
        val changed = ConfigGroups.changed(before, after)
        write(rocketId, after, changed, own = changed + own, except = null)
    }

    /**
     * What was read from the board [unitId]: [changed] groups of [values]
     * become its rocket's, and it owns those the board [vouched] for.  The
     * rocket's other boards are owed them.
     */
    public fun take(
        unitId: String,
        values: RocketProfile,
        changed: Set<ConfigGroup>,
        vouched: Set<ConfigGroup>,
    ) {
        val rocketId = _boards.value[unitId]?.rocketId ?: return
        write(rocketId, values, changed, own = vouched, except = unitId)
    }

    /**
     * Send All to [unitId], a board of [family]: a person sent what the screen
     * showed, so the rocket owns every group that applies to the board, and
     * the board is owed them all.  Pyro only when it is owned or a channel is
     * on: four channels off that nobody set are only the default.  Returns the
     * groups.
     */
    public fun sendAll(unitId: String, family: BoardFamily?): Set<ConfigGroup> {
        val rocketId = _boards.value[unitId]?.rocketId ?: return emptySet()
        val settings = settingsOf(rocketId) ?: return emptySet()
        val groups = ConfigGroups.applyingTo(family)
            .filter { it != ConfigGroup.PYRO || it in settings.ownedGroups || settings.anyPyroOn }.toSet()
        write(rocketId, settings, changed = emptySet(), own = groups, except = null)
        owe(unitId, groups)
        // A person sent them, whatever the board holds.
        _boards.value[unitId]?.takeIf { ConfigGroup.PYRO in it.owed }?.let { saveBoard(unitId, it.copy(pyroOver = PyroOver.ANY)) }
        return groups
    }

    /**
     * The one way a rocket's settings change.  The [changed] groups get
     * [values]' contents and the [own] groups become the rocket's; every board
     * in the rocket [except] one is owed what is now the rocket's and changed
     * or newly its own.  A newly owned group is owed even where the values
     * match: the other boards were never known to hold it.
     */
    private fun write(
        rocketId: UUID,
        values: RocketProfile,
        changed: Set<ConfigGroup>,
        own: Set<ConfigGroup>,
        except: String?,
    ) {
        val before = settingsOf(rocketId) ?: return
        val newly = own - before.ownedGroups
        if (changed.isEmpty() && newly.isEmpty()) return
        val owned = before.ownedGroups + newly
        val after = changed.fold(before) { p, g -> ConfigGroups.copy(g, from = values, to = p) }
            .copy(ownedGroups = owned, updatedAtMs = nowMs())
        // A NaN or an infinity is not taken, as on iOS.  A NaN is not the same
        // as itself: no board would ever be said to hold it.
        if (!RocketProfileCodec.canHold(after)) return
        val owe = owned intersect (changed + newly)
        // Until the change the rocket's pyro settings were what a board held
        // that was not owed them: sent to it, or read from it.
        keep(
            _boards.value.mapValues { (unitId, b) ->
                if (b.rocketId == rocketId && unitId != except) b.owing(owe, before.pyroChannels) else b
            },
        )
        // One main deploy height: where the pyro channel fires ([PyroMain]).
        val rocket = rocket(rocketId)
        val following = rocket?.following(after.pyroMain)
        if (following != null && following != rocket) {
            keep(following.copy(updatedAtMs = nowMs()))
            keep(after.inStepWith(following))
        } else {
            keep(after)
        }
        save()
    }

    // ── Boards ───────────────────────────────────────────────────────────

    /** The rocket the board flies in now; null = Unassigned. */
    public fun rocketOfBoard(unitId: String): Rocket? = _boards.value[unitId]?.rocketId?.let { rocket(it) }

    /** The rocket an Unassigned board was last in, while it exists. */
    public fun lastRocketOf(unitId: String): Rocket? = _boards.value[unitId]?.lastRocketId?.let { rocket(it) }

    /** Hardware IDs of the boards flying in [rocketId], sorted. */
    public fun boardsIn(rocketId: UUID): List<String> =
        _boards.value.filterValues { it.rocketId == rocketId }.keys.sorted()

    /** What the board has not confirmed yet of what its rocket owns. */
    public fun owedTo(unitId: String): Set<ConfigGroup> = _boards.value[unitId]?.owed.orEmpty()

    /** The groups it was sent and its firmware does not have all of ([BoardRecord.tooOldFor]). */
    public fun tooOldFor(unitId: String): Set<ConfigGroup> = _boards.value[unitId]?.tooOldFor.orEmpty()

    /** Why the app itself took the board out of its rocket, when it did since the app started. */
    public fun unassignReason(unitId: String): UnassignReason? = reasons[unitId]

    /**
     * Put the board in [rocketId].  It holds other settings than that rocket's,
     * whether or not it was in it before, so it is owed everything the rocket
     * owns.  Nothing when it is in it already.
     */
    public fun moveBoard(unitId: String, rocketId: UUID) {
        val settings = settingsOf(rocketId) ?: return
        val board = _boards.value[unitId] ?: BoardRecord()
        if (unitId.isEmpty() || board.rocketId == rocketId) return
        reasons -= unitId
        saveBoard(
            unitId,
            // The question before the move said what the board is sent.
            board.copy(
                rocketId = rocketId, lastRocketId = null, owed = settings.ownedGroups, tooOldFor = emptySet(),
                pyroOver = PyroOver.ANY,
            ),
        )
    }

    /** Take the board out of its rocket: nothing is read from it or sent to it until it is in one again. */
    public fun unassignBoard(unitId: String, reason: UnassignReason? = null) {
        val board = _boards.value[unitId] ?: return
        val left = board.rocketId ?: return
        if (reason != null) reasons[unitId] = reason
        saveBoard(unitId, board.unassigned(last = left))
    }

    private fun BoardRecord.unassigned(last: UUID?) =
        copy(rocketId = null, lastRocketId = last, owed = emptySet(), tooOldFor = emptySet(), pyroOver = null)

    /**
     * The same board, owed [groups] too.  When pyro is new among them, [held]
     * is what the board is known to hold of it; null: not known.  A board that
     * was put in the rocket and has not been read since is sent them all the
     * same ([PyroOver.any]).
     */
    private fun BoardRecord.owing(groups: Set<ConfigGroup>, held: List<PyroChannelConfig>?): BoardRecord {
        val new = ConfigGroup.PYRO in groups && ConfigGroup.PYRO !in owed && pyroOver?.any != true
        return copy(owed = owed + groups, pyroOver = if (new) PyroOver(held = listOfNotNull(held)) else pyroOver)
    }

    private fun saveBoard(unitId: String, board: BoardRecord) {
        if (keep(_boards.value + (unitId to board))) save()
    }

    /** The board has confirmed [groups], and its firmware does not have all of [tooOldFor], some of them. */
    public fun delivered(unitId: String, groups: Set<ConfigGroup>, tooOldFor: Set<ConfigGroup> = emptySet()) {
        val board = _boards.value[unitId] ?: return
        saveBoard(
            unitId,
            board.copy(
                owed = board.owed - groups, tooOldFor = board.tooOldFor - groups + tooOldFor,
                pyroOver = board.pyroOver.takeUnless { ConfigGroup.PYRO in groups },
            ),
        )
    }

    /** The board has yet to confirm [groups].  [pyroHeld]: the pyro settings it is known to hold, if pyro is new among them. */
    public fun owe(unitId: String, groups: Set<ConfigGroup>, pyroHeld: List<PyroChannelConfig>? = null) {
        val board = _boards.value[unitId] ?: return
        saveBoard(unitId, board.owing(groups, pyroHeld))
    }

    // ── Pyro settings the phone has not seen ─────────────────────────────

    /** What the board may be sent its rocket's pyro settings over ([BoardRecord.pyroOver]). */
    public fun pyroOverOf(unitId: String): PyroOver? = _boards.value[unitId]?.pyroOver

    /**
     * The board is known to hold one of [settings] now: it reported them as a
     * write of the rocket's went out, a person saw them and said to send, or
     * they were written to it.  Only while it is owed pyro.
     */
    public fun pyroHeld(unitId: String, settings: List<List<PyroChannelConfig>>) {
        val board = _boards.value[unitId]?.takeIf { ConfigGroup.PYRO in it.owed } ?: return
        val over = (board.pyroOver ?: PyroOver()).with(settings)
        if (over != board.pyroOver) saveBoard(unitId, board.copy(pyroOver = over))
    }

    /**
     * The board was read while it is owed no pyro settings: it and its rocket
     * agree on them, and what it was to be sent them over is settled.
     */
    public fun pyroAgreed(unitId: String) {
        val board = _boards.value[unitId]?.takeIf { it.pyroOver != null && ConfigGroup.PYRO !in it.owed } ?: return
        saveBoard(unitId, board.copy(pyroOver = null))
    }

    /**
     * A person keeps the pyro settings the board has, over the rocket's change
     * that was waiting for it: the board is owed none, and is read like any
     * board that was changed elsewhere.
     */
    public fun keepPyroOfBoard(unitId: String) {
        val board = _boards.value[unitId]?.takeIf { ConfigGroup.PYRO in it.owed } ?: return
        saveBoard(unitId, board.copy(owed = board.owed - ConfigGroup.PYRO, pyroOver = null))
    }

    public fun calibrationsOf(unitId: String): BoardCalibrations =
        _boards.value[unitId].let { BoardCalibrations(it?.magCal, it?.sensorCal) }

    /**
     * Works for an Unassigned board too: a calibration is the board's, not a
     * rocket's.  Nothing for one with a number that is not finite.
     */
    public fun saveMagCal(unitId: String, cal: MagCalData) {
        if (unitId.isEmpty() || !cal.isFinite) return
        saveBoard(unitId, (_boards.value[unitId] ?: BoardRecord()).copy(magCal = cal.copy(calibratedOnUnitID = unitId)))
    }

    /** For the question before the board is put in [rocketId]; null: in a new rocket ([BoardText.moveMessage]). */
    public fun magCalElsewhere(unitId: String, rocketId: UUID?): MagCalOrigin {
        val cal = _boards.value[unitId]?.magCal
        if (cal == null || (cal.rocketId != null && cal.rocketId == rocketId)) return MagCalOrigin(false, null)
        return MagCalOrigin(true, cal.rocketId?.let(::rocket)?.name)
    }

    /**
     * When and in which rocket the board's magnetometer calibration was made
     * ([BoardCalibration.magNote]), for a board whose own word is [value].
     * Null: not known, as this phone was not there.  One that it read from the
     * board has the date it was read, and no rocket.  [heard]: what the board
     * says now, which can be another one.  [date]: a time as the page writes it.
     */
    public fun magCalNote(unitId: String, value: Boolean?, heard: MagCalStatus? = null, date: (Long) -> String): MagCalNote? {
        val cal = _boards.value[unitId]?.magCal ?: return null
        val madeIn = cal.rocketId ?: return null
        if (value != true) return null
        if (heard?.subType == MagCalSubType.APPLIED &&
            (heard.offsetX != cal.offsetX || heard.offsetY != cal.offsetY || heard.offsetZ != cal.offsetZ)
        ) {
            return null
        }
        val current = rocketOfBoard(unitId)?.takeIf { it.id != madeIn }
        return MagCalNote(
            BoardCalibration.magNote(date(cal.calibratedAtMs), rocket(madeIn)?.name, current?.name), current != null,
        )
    }

    /** As [saveMagCal]. */
    public fun saveSensorCal(unitId: String, cal: SensorCalData) {
        if (unitId.isEmpty() || !cal.isFinite) return
        saveBoard(
            unitId,
            (_boards.value[unitId] ?: BoardRecord()).copy(sensorCal = cal.copy(calibratedOnUnitID = unitId)),
        )
    }

    // ── What readers ask about a board ───────────────────────────────────

    /**
     * #1658: the settings of the board's current rocket, or null (iOS
     * `profile(boundToUnitID:)`).  What the rocket says, not always what the
     * board holds: see [settingsHeldBy].
     */
    public fun profileBoundTo(unitId: String): RocketProfile? = rocketOfBoard(unitId)?.let { settingsOf(it.id) }

    /**
     * The settings of the board's rocket when the board is known to hold their
     * [group]: the rocket owns it and the board is not owed it.  For showing a
     * board's settings without a report from it.
     */
    public fun settingsHeldBy(unitId: String, group: ConfigGroup): RocketProfile? =
        profileBoundTo(unitId)?.takeIf { group in it.ownedGroups && group !in owedTo(unitId) }

    /**
     * #1676: the settings a board heard through a base station holds for
     * [group] (iOS `profile(ofBoardFollowedBy:knownDevices:holding:)`):
     * the hardware ID the base station relays, else network and board ID, name
     * its My Devices record ([KnownDeviceStore.rocket], which says what
     * [name], [relayedId] and [shared] do),
     * and that record's unit ID the settings ([settingsHeldBy]).  Null when the
     * board has never been on a direct Bluetooth link (no record, so no unit
     * ID), is in no rocket, or is not known to hold them: never the
     * [activeProfile], which belongs to the board that is synced, or was last.
     * Without a [group], its rocket's settings, whatever the board holds
     * ([profileBoundTo]).
     */
    public fun profileFor(
        networkId: Int,
        rocketId: Int,
        name: String?,
        knownDevices: KnownDeviceStore,
        group: ConfigGroup? = null,
        relayedId: String? = null,
        shared: Boolean = false,
    ): RocketProfile? {
        val record = knownDevices.rocket(networkId, rocketId, name, relayedId, shared) ?: return null
        return if (group == null) profileBoundTo(record.unitID) else settingsHeldBy(record.unitID, group)
    }

    /** The rocket to name a flight downloaded from the board after: its current one, else its last. */
    public fun flightRocketOf(unitId: String): Rocket? = rocketOfBoard(unitId) ?: lastRocketOf(unitId)

    // ── The active rocket ────────────────────────────────────────────────

    /** Never sends anything to a board. */
    public fun setActive(id: UUID?) {
        val next = id?.takeIf { rocket(it) != null }
        if (next != savedActiveId) {
            savedActiveId = next
            activeStorage.saveActiveId(next?.toString()?.uppercase())
        }
        _activeId.value = next
    }

    /**
     * No active rocket, while the board connected is in none: a rocket shown
     * then would be some other board's.  In memory only: [restoreActive] brings
     * the saved one back.
     */
    public fun suspendActive() {
        _activeId.value = null
    }

    public fun restoreActive() {
        _activeId.value = savedActiveId
    }

    // ── Loading ──────────────────────────────────────────────────────────

    private fun load() {
        val now = nowMs()
        _rockets.value = sortedRockets(rocketsDirectory.jsonFiles().mapNotNull { f -> f.decoded { RocketCodec.decode(it, now) } })
        _boards.value = boardsFile.decoded { BoardRecordCodec.decode(it, now) }.orEmpty()
        // The rocket's own file has the last word on its name and recovery.
        _profiles.value = _rockets.value.mapNotNull { r ->
            fileOf(settingsDirectory, r.id).decoded { RocketProfileCodec.decode(it, now) }?.inStepWith(r)
        }
        convertOlderStore(now)
        // Kept before the two main deploy heights were one, or by an older build since.
        for (settings in _profiles.value) {
            val rocket = rocket(settings.id) ?: continue
            val following = rocket.following(settings.pyroMain)
            if (following != rocket) {
                keep(following)
                keep(settings.inStepWith(following))
            }
        }
        // What an app killed between two writes can leave: a board in a rocket
        // that is gone, or owed a group whose edit never reached the settings.
        // And one that was forgotten: until 2026-12-22 Forget in My Devices left
        // a board in its rocket, and an older build that is run in between still
        // does.  No screen could take it out, and what the rocket's boards are
        // yet to be sent would wait for it.
        keep(
            _boards.value.mapValues { (unitId, b) ->
                when {
                    b.rocketId == null ->
                        if (b.owed.isEmpty() && b.pyroOver == null) b else b.copy(owed = emptySet(), pyroOver = null)
                    rocket(b.rocketId) == null -> b.unassigned(last = null)
                    isForgotten(unitId) -> b.unassigned(last = b.rocketId)
                    else -> (b.owed intersect ownedBy(b.rocketId)).let { owed ->
                        b.copy(
                            owed = owed,
                            pyroOver = when {
                                // A change that waited when a build from before
                                // 2026-12-29 was last run: sent, as that build
                                // would have sent it.
                                ConfigGroup.PYRO in owed -> b.pyroOver ?: PyroOver.ANY
                                else -> b.pyroOver?.takeIf { it.any }
                            },
                        )
                    }
                }
            },
        )
        save()
        savedActiveId = activeStorage.loadActiveId()
            ?.let { runCatching { UUID.fromString(it) }.getOrNull() }
            ?.takeIf { rocket(it) != null }
        _activeId.value = savedActiveId
    }

    /**
     * Rockets from a build before 2026-12-22, or added by one since, have no
     * settings file: each gets its settings from that build's records
     * ([ConvertedRocket]), and every board that build knew gets a record with
     * its newest calibrations, the magnetometer's with the rocket whose record
     * it was in.  Nothing old is touched before all of that is on disk
     * ([finishConversion]), so until then the next load does it again.
     */
    private fun convertOlderStore(now: Long) {
        val files = olderDirectory.jsonFiles()
            .mapNotNull { f -> f.decoded { OlderRecord.decode(it, now) }?.let { f to it } }
        var records = files.map { (_, record) -> record }
        var rocketOfBoard = olderRocketOfBoard()
        if (!activeStorage.loadRocketsMigrated()) {
            records = giveRockets(records)
            rocketOfBoard = boardsClaimedBy(records) + rocketOfBoard
        }

        val boards = _boards.value.toMutableMap()
        // Put in another rocket by an older build that was run since: that
        // build wrote a record for the board there, and the ones converted
        // before are gone from here.  The board may hold that rocket's settings
        // by now.  A map that was only left behind comes with no such record.
        for (record in records) {
            val unitId = record.unitId ?: continue
            val there = record.rocketId?.let(::rocket)?.id ?: continue
            val board = boards[unitId] ?: continue
            if (rocketOfBoard[unitId] == there && board.rocketId != null && board.rocketId != there) {
                boards[unitId] = board.unassigned(last = there)
            }
        }
        val unknown = rocketOfBoard.filterKeys { it !in boards }
        for (rocket in _rockets.value.filter { settingsOf(it.id) == null }) {
            // A forgotten board is not in it any more: its settings count last,
            // so the rocket has them only where no board in use says otherwise.
            val here = unknown.filterValues { it == rocket.id }.keys.filterNot(isForgotten)
            val converted = ConvertedRocket(rocket, records.filter { it.rocketId == rocket.id }, here, family)
            keep(converted.settings)
            for ((unitId, owed) in converted.owed) {
                // What that build kept waiting is sent as it sent it: it kept
                // nothing of what the board held before.
                boards[unitId] = if (owed != null) {
                    BoardRecord(rocket.id, owed = owed, pyroOver = PyroOver.ANY)
                } else {
                    BoardRecord(lastRocketId = rocket.id)
                }
                if (owed == null) reasons[unitId] = UnassignReason.DIFFERED
            }
        }
        // Put by an older build in a rocket that was converted before: the
        // board's settings there are not the rocket's.
        for ((unitId, rocketId) in unknown) if (unitId !in boards) boards[unitId] = BoardRecord(lastRocketId = rocketId)

        val mags = records.mapNotNull { it.magCal?.copy(rocketId = it.rocketId) }
        val sensors = records.mapNotNull { it.sensorCal }
        val named = records.mapNotNull { it.unitId } + mags.map { it.calibratedOnUnitID } +
            sensors.map { it.calibratedOnUnitID }
        for (unitId in named.filter { it.isNotEmpty() }.distinct()) {
            val board = boards[unitId] ?: BoardRecord()
            boards[unitId] = board.copy(
                magCal = (listOfNotNull(board.magCal) + mags.filter { it.calibratedOnUnitID == unitId })
                    .maxByOrNull { it.calibratedAtMs },
                sensorCal = (listOfNotNull(board.sensorCal) + sensors.filter { it.calibratedOnUnitID == unitId })
                    .maxByOrNull { it.calibratedAtMs },
            )
        }
        keep(boards)

        if (activeStorage.loadActiveId() == null) {
            val older = activeStorage.loadOlderActiveId()
            records.firstOrNull { it.settings.id.toString().equals(older, ignoreCase = true) }?.rocketId
                ?.let { activeStorage.saveActiveId(it.toString().uppercase()) }
        }
        // One whose rocket is not there (its file can't be read, say) was
        // converted into nothing, and stays for the day it is.
        converted = files.zip(records) { (file, _), record -> file.takeIf { record.rocketId?.let(::rocket) != null } }
            .filterNotNull()
    }

    /**
     * What the conversion made is on disk.  The records it was made from go
     * where no build looks for them: an older one run afterwards finds its
     * rockets and no records, so it reads each board and sends nothing.
     */
    private fun finishConversion() {
        val files = converted ?: return
        converted = null
        if (!activeStorage.loadRocketsMigrated()) activeStorage.saveRocketsMigrated(true)
        val aside = File(olderDirectory, "Before 2026-12-22")
        for (f in files) logged("${f.name} could not be moved") { aside.mkdirs(); move(f, File(aside, f.name)) }
    }

    private fun olderRocketOfBoard(): Map<String, UUID> {
        val text = activeStorage.loadRocketOfBoardJson() ?: return emptyMap()
        val o = runCatching { Json.parseToJsonElement(text).jsonObject }.getOrNull() ?: return emptyMap()
        return o.keys.mapNotNull { unitId -> o.uuid(unitId)?.let { unitId to it } }.toMap()
    }

    /**
     * Once (`rockets_migrated_v2`): every record with no rocket becomes a
     * rocket with the record's id, name, notes, recovery and dates (unless a
     * rocket with that id exists).  A record with a board was read at its last
     * update; one without is the rocket's starting settings.
     */
    private fun giveRockets(records: List<OlderRecord>): List<OlderRecord> = records.map { record ->
        if (record.rocketId != null) return@map record
        val p = record.settings
        if (rocket(p.id) == null) {
            keep(
                Rocket(
                    id = p.id, name = p.name, notes = p.notes,
                    createdAtMs = p.createdAtMs, updatedAtMs = p.updatedAtMs,
                    drogueRateFps = p.drogueRateFps, mainRateFps = p.mainRateFps,
                    mainDeployAltAglFt = p.mainDeployAltAglFt,
                    hasDrogue = p.hasDrogue,
                ),
            )
        }
        record.copy(
            rocketId = p.id,
            boardReadAtMs = if (record.unitId != null) record.boardReadAtMs ?: p.updatedAtMs else null,
        )
    }

    /** Each board's rocket by its records: of several, the one last updated (the #915 rule). */
    private fun boardsClaimedBy(records: List<OlderRecord>): Map<String, UUID> =
        records.filter { it.unitId != null && it.rocketId != null }.groupBy { it.unitId!! }
            .mapValues { (_, claims) -> claims.maxBy { it.settings.updatedAtMs }.rocketId!! }

    // ── Disk ─────────────────────────────────────────────────────────────

    private fun fileOf(dir: File, id: UUID) = File(dir, "${id.toString().uppercase()}.json")

    private fun File.jsonFiles(): List<File> = listFiles { f -> f.isFile && f.extension == "json" }.orEmpty().toList()

    /** Null for a file that is missing or that [decode] can't read: one bad file loses only itself. */
    private fun <T> File.decoded(decode: (String) -> T?): T? =
        if (isFile) runCatching { decode(readText()) }.getOrNull() else null

    /**
     * In memory, for the next [save].  False when nothing changed.  A board
     * that is put in a rocket gets the checklist the rocket has of its own.
     */
    private fun keep(boards: Map<String, BoardRecord>): Boolean {
        if (boards == _boards.value) return false
        _boards.value = boards
        boardsToWrite = true
        preflight?.giveListsToBoards(boards)
        return true
    }

    private fun keep(settings: RocketProfile) {
        _profiles.value = _profiles.value.filterNot { it.id == settings.id } + settings
        settingsToWrite += settings.id
    }

    private fun keep(rocket: Rocket) {
        _rockets.value = sortedRockets(_rockets.value.filterNot { it.id == rocket.id } + rocket)
        rocketsToWrite += rocket.id
    }

    /**
     * Write what is not on disk yet, in an order that is safe to be killed in:
     *
     * 1. The first settings of a rocket.  One without them is taken for an
     *    older build's, and converted.
     * 2. The boards, before the settings an edit changed.  A board is then owed
     *    something it already has, which is harmless; the other way round the
     *    edit would be undone by the board's next report.
     * 3. The settings and the rockets.
     * 4. A deleted rocket's files, its settings last.
     *
     * A write that fails (a full disk, say) is tried again at the next change
     * and by [saveAgain]: memory has what it was to write.  What comes after 1
     * and 2 waits for them.
     */
    private fun save() {
        if (writeFirstSettings() && writeBoards()) {
            settingsToWrite.toList().forEach(::writeSettings)
            rocketsToWrite.toList().forEach(::writeRocket)
            rocketsToDelete.removeAll { isGone(fileOf(rocketsDirectory, it)) && isGone(fileOf(settingsDirectory, it)) }
            if (settingsToWrite.isEmpty() && rocketsToWrite.isEmpty()) finishConversion()
        }
        _boardsUnsaved.value = boardsToWrite
        _changesUnsaved.value = settingsToWrite.isNotEmpty() || rocketsToWrite.isNotEmpty()
    }

    /** Try once more what could not be written: there may be room again. */
    public fun saveAgain(): Unit = save()

    private fun writeFirstSettings(): Boolean =
        settingsToWrite.filter { !fileOf(settingsDirectory, it).isFile }.all(::writeSettings)

    private fun writeBoards(): Boolean {
        if (boardsToWrite) boardsToWrite = !wrote(boardsFile, BoardRecordCodec.encode(_boards.value))
        return !boardsToWrite
    }

    private fun writeSettings(id: UUID): Boolean {
        val settings = settingsOf(id)
        val written = settings == null || wrote(fileOf(settingsDirectory, id), RocketProfileCodec.encode(settings))
        if (written) settingsToWrite -= id
        return written
    }

    private fun writeRocket(id: UUID) {
        val rocket = rocket(id)
        if (rocket == null || wrote(fileOf(rocketsDirectory, id), RocketCodec.encode(rocket))) rocketsToWrite -= id
    }

    /** Atomic: the file has the old text or the new one. */
    private fun wrote(file: File, text: String): Boolean = logged("${file.name} could not be written") {
        file.parentFile?.mkdirs()
        val tmp = File(file.parentFile, "${file.name}.tmp")
        tmp.writeText(text)
        move(tmp, file)
    }

    private fun isGone(file: File): Boolean = file.delete() || !file.exists()

    /** Whether [action] went through.  If not, [logError] is told [failure] and why. */
    private fun logged(failure: String, action: () -> Unit): Boolean =
        runCatching(action).onFailure { logError(failure, it) }.isSuccess

    private fun move(from: File, to: File) {
        check(from.renameTo(to) || run { from.copyTo(to, overwrite = true); from.delete(); true })
    }

    private fun sortedRockets(list: List<Rocket>) =
        list.sortedWith(compareBy<Rocket> { it.name.lowercase() }.thenBy { it.createdAtMs })

    /**
     * [name], unique among the rockets by a " 2", " 3", …: it is all that tells
     * them apart where one is picked.  [besides]: the one that is renamed, whose
     * own name does not count.
     */
    private fun dedupedRocketName(name: String, besides: UUID? = null): String {
        val names = _rockets.value.filter { it.id != besides }.map { it.name }.toSet()
        if (name !in names) return name
        var i = 2
        while ("$name $i" in names) i++
        return "$name $i"
    }
}
