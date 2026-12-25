package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import java.io.File
import java.net.URLEncoder
import java.util.UUID

/**
 * Pre-flight checklist store — port of iOS PreflightStore.swift.
 *
 * It owns the Step Menu and the checklists: each board's own, for the rocket
 * it is in ([ChecklistId]).
 *
 * Persistence mirrors [RocketProfileStore]: JSON files under [directory]
 * (master.json = the Step Menu, + one file per checklist, <rocket-uuid>.json
 * or <rocket-uuid>_<hardware ID>.json), atomic writes, skip-corrupt on load:
 * a bad file loses one checklist, never the menu or the set.  The file says
 * whose it is; its name only keeps them apart.  A config whose rocket was
 * since deleted is inert; RocketProfileStore.deleteRocket calls
 * deleteChecklists().
 *
 * A checklist is assigned from the Step Menu
 * (docs/plans/rockets-and-devices.md, "the Step Menu"): see
 * [PreflightRocketConfig.assignedIds].  Configs written before the Step Menu
 * are migrated by [migrateToStepMenu], called once at app start when every
 * rocket is known; until then they read the old way.
 *
 * A run's state (hand ticks, the auto steps the app has seen good, liftoff)
 * is cleared in one place only, [resetRun], which only the operator calls.
 * Nothing here clears it on a timer, a disconnect or a landing.
 *
 * Single-writer: call mutators from the fleet dispatcher.
 */
public class PreflightStore(
    private val directory: File,
    private val nowMs: () -> Long = System::currentTimeMillis,
) {
    private val _master = MutableStateFlow(PreflightMaster(updatedAtMs = 0L))
    public val master: StateFlow<PreflightMaster> = _master.asStateFlow()

    private val _configs = MutableStateFlow<Map<ChecklistId, PreflightRocketConfig>>(emptyMap())
    public val configs: StateFlow<Map<ChecklistId, PreflightRocketConfig>> = _configs.asStateFlow()

    init {
        load()
    }

    // ── Step Menu ("master") CRUD ────────────────────────────────────────

    public fun addMasterItem(item: PreflightItem): PreflightItem {
        mutateMaster { it.copy(items = it.items + item) }
        return item
    }

    public fun updateMasterItem(id: UUID, mutate: (PreflightItem) -> PreflightItem) {
        mutateMaster { m ->
            m.copy(items = m.items.map { if (it.id == id) mutate(it).copy(id = id) else it })
        }
    }

    /**
     * Remove a Step Menu step everywhere: from the menu, and from every
     * checklist and its run.  Only the configs that name it are rewritten.
     */
    public fun deleteMasterItem(id: UUID) {
        mutateMaster { m -> m.copy(items = m.items.filterNot { it.id == id }) }
        val key = id.toString().uppercase()
        for ((list, c) in _configs.value) {
            val named = c.assignedIds?.contains(id) == true ||
                key in c.checked || key in c.verified || key in c.lapsed ||
                key in c.notApplicable
            if (!named) continue
            mutateConfig(list) { cur ->
                cur.copy(assignedIds = cur.assignedIds?.filterNot { it == id })
                    .withoutRunStateOf(id)
            }
        }
    }

    /**
     * Move the Step Menu step [itemId] by [delta] slots (a drag's drop index
     * minus its pickup index); unknown id or out-of-range is a no-op.
     * Id-addressed rather than index-addressed: the drop captures UI state
     * but executes later on the fleet thread, so a raw index could point at
     * a different row by the time it runs — resolving the id HERE moves the
     * row that was actually dragged.
     */
    public fun moveMasterItem(itemId: UUID, delta: Int) {
        mutateMaster { m ->
            val from = m.items.indexOfFirst { it.id == itemId }
            if (from < 0) return@mutateMaster m
            m.copy(items = moved(m.items, from, from + delta))
        }
    }

    /** Auto kinds already in the Step Menu — the add menu greys these out. */
    public fun masterAutoKinds(): Set<PreflightItemKind> =
        _master.value.items.map { it.kind }.filter { it.isAuto }.toSet()

    // ── A checklist (assigned from the Step Menu) ────────────────────────

    /** The stored config of a list, or null if it has none: no steps, nothing ticked. */
    public fun config(list: ChecklistId): PreflightRocketConfig? = _configs.value[list]

    /** A list's steps in order (see [PreflightChecklist.effectiveItems]). */
    public fun effectiveItems(list: ChecklistId): List<PreflightItem> =
        PreflightChecklist.effectiveItems(_master.value, _configs.value[list])

    /** Step Menu steps not on this checklist, in menu order. */
    public fun unassignedItems(list: ChecklistId): List<PreflightItem> =
        PreflightChecklist.unassignedItems(_master.value, _configs.value[list])

    /**
     * Add the Step Menu step [stepId] to the end of a checklist.
     * No-op when it is not in the menu or already on the list.
     */
    public fun assign(stepId: UUID, list: ChecklistId) {
        if (_master.value.items.none { it.id == stepId }) return
        editAssigned(list) { ids -> if (stepId in ids) null else ids + stepId }
    }

    /**
     * Take [stepId] off a checklist (it stays in the Step Menu).
     * Its check goes too: assigned again later it must come back UNCHECKED,
     * the old check being stale evidence.  No-op when it is not on the list.
     */
    public fun unassign(stepId: UUID, list: ChecklistId) {
        editAssigned(list, dropCheckOf = stepId) { ids ->
            if (stepId !in ids) null else ids - stepId
        }
    }

    /**
     * Make a new step on a checklist: it joins the Step Menu (where every
     * step lives) and the end of this list in one go.
     */
    public fun addStep(item: PreflightItem, list: ChecklistId): PreflightItem {
        addMasterItem(item)
        assign(item.id, list)
        return item
    }

    /**
     * Give [list] the same steps, in the same order, as [source].  The run
     * does not come along; a tick [list] already holds stays only where its
     * step is still on it.  Copying a list onto itself, or from one with the
     * same steps already, is a no-op.
     */
    public fun copyChecklist(source: ChecklistId, list: ChecklistId) {
        if (source == list) return
        val ids = effectiveItems(source).map { it.id }
        if (ids == effectiveItems(list).map { it.id } &&
            _configs.value[list]?.assignedIds != null
        ) {
            return
        }
        val kept = ids.mapTo(HashSet()) { it.toString().uppercase() }
        mutateConfig(list) { c ->
            c.copy(
                assignedIds = ids,
                disabledMasterIds = emptyList(),
                extraItems = emptyList(),
                orderedIds = emptyList(),
                checked = c.checked.filterKeys { it in kept },
                verified = c.verified.filterKeys { it in kept },
                lapsed = c.lapsed.filterKeys { it in kept },
                notApplicable = c.notApplicable.filterKeys { it in kept },
            )
        }
    }

    /**
     * Move [stepId] by [delta] slots (a drag's drop index minus its pickup
     * index) on a checklist.  Id-addressed for the same stale-index
     * reason as [moveMasterItem]; unknown id or out-of-range is a no-op.
     */
    public fun moveAssigned(stepId: UUID, delta: Int, list: ChecklistId) {
        editAssigned(list) { ids ->
            val from = ids.indexOf(stepId)
            val to = from + delta
            if (from < 0 || to !in ids.indices) {
                null
            } else {
                ids.toMutableList().apply { add(to, removeAt(from)) }
            }
        }
    }

    /**
     * Edit a list's steps, starting from what it shows now (ids no longer in
     * the menu dropped; nothing for a new one).  [edit]
     * returns null for a no-op, which writes nothing.
     */
    private fun editAssigned(
        list: ChecklistId,
        dropCheckOf: UUID? = null,
        edit: (List<UUID>) -> List<UUID>?,
    ) {
        val current = effectiveItems(list).map { it.id }
        val next = edit(current) ?: return
        mutateConfig(list) { c ->
            val edited = c.copy(
                assignedIds = next,
                disabledMasterIds = emptyList(),
                extraItems = emptyList(),
                orderedIds = emptyList(),
            )
            dropCheckOf?.let(edited::withoutRunStateOf) ?: edited
        }
    }

    // ── The lists of a rocket's boards ───────────────────────────────────

    /**
     * The lists that have a step, of any rocket and board: those of boards
     * that have left the rocket too, which wait for them to come back.
     */
    public fun listsWithSteps(): List<ChecklistId> =
        _configs.value.keys.filter { effectiveItems(it).isNotEmpty() }

    /**
     * The list a copy of a rocket starts from: the rocket's own, else that of
     * the first of [boards] (the ones in it) that has steps, else that of a
     * board that has left it.  A copy has no board yet, so it gets one list.
     */
    public fun listToDuplicate(rocketId: UUID, boards: List<String>): ChecklistId? {
        val withSteps = listsWithSteps().filter { it.rocketId == rocketId }
        val first = listOf(ChecklistId(rocketId)) + boards.map { ChecklistId(rocketId, it) }
        return first.firstOrNull { it in withSteps } ?: withSteps.minByOrNull { it.unitId.orEmpty() }
    }

    /**
     * Give the rockets' own lists to the boards in them.  A rocket has a list
     * of its own while no board is in it, and every list was the rocket's
     * before each board had one.  It goes to every board in the rocket that
     * has no steps yet, and is then gone.  Called with every board's record at
     * app start and whenever one changes; with nothing to give it writes
     * nothing.
     *
     * A board alone in the rocket takes the run along.  With others in it
     * nobody knows which board the app saw good, so each gets the hand ticks
     * only.  A list that has flown goes whole: it is a record, and frozen.
     */
    public fun giveListsToBoards(boards: Map<String, BoardRecord>) {
        if (!_master.value.stepMenuMigrated) return     // no list is explicit yet
        for (own in listsWithSteps().filter { it.unitId == null }) {
            val units = boards.filterValues { it.rocketId == own.rocketId }.keys
            val list = _configs.value[own] ?: continue
            val given = if (units.size > 1 && list.launchedAtMs == null) {
                list.copy(verified = emptyMap(), lapsed = emptyMap(), notApplicable = emptyMap())
            } else {
                list
            }
            val taken = units.filter { effectiveItems(ChecklistId(own.rocketId, it)).isEmpty() }
                .map { given.copy(unitId = it) }
            if (taken.isEmpty()) continue       // it waits for the next board
            _configs.value = _configs.value - own + taken.associateBy { it.list }
            // The rocket's file goes once every board's is on disk: a full
            // disk must not lose the list.  Memory has it either way.
            runCatching {
                taken.forEach { write(fileFor(it.list), PreflightCodec.encodeConfig(it)) }
                fileFor(own).delete()
            }
        }
    }

    /** Drop every checklist kept for a rocket (called when it is deleted). */
    public fun deleteChecklists(rocketId: UUID) {
        for (list in _configs.value.keys.filter { it.rocketId == rocketId }) {
            _configs.value = _configs.value - list
            fileFor(list).delete()
        }
    }

    // ── Run state (hand ticks, and what the app has seen) ────────────────

    public fun setChecked(itemId: UUID, checked: Boolean, list: ChecklistId) {
        val key = itemId.toString().uppercase()
        mutateConfig(list) { c ->
            if (checked) {
                c.copy(checked = c.checked + (key to nowMs()))
            } else {
                c.copy(checked = c.checked - key)
            }
        }
    }

    public fun isChecked(itemId: UUID, list: ChecklistId): Boolean =
        _configs.value[list]?.isChecked(itemId) ?: false

    /** Whether a list's run holds anything a reset would clear. */
    public fun hasRunState(list: ChecklistId): Boolean =
        _configs.value[list]?.hasRunState ?: false

    /**
     * Write what one look at the live rocket added to a list's run
     * ([PreflightChecklist.observe]).  A step seen good is held from now; one
     * found not met keeps the time it had been good; one that does not
     * apply is kept with its reason; liftoff is stamped once.  A step is
     * left in one of the three at most.  An empty observation writes nothing,
     * so calling this on every telemetry frame costs a file write only when
     * something changed.
     */
    public fun record(seen: PreflightObservation, list: ChecklistId) {
        if (seen.isEmpty) return
        val now = nowMs()
        mutateConfig(list) { c ->
            var verified = c.verified
            var lapsed = c.lapsed
            var notApplicable = c.notApplicable
            for (id in seen.verified) {
                val key = id.toString().uppercase()
                verified = verified + (key to now)
                lapsed = lapsed - key
                notApplicable = notApplicable - key
            }
            for (id in seen.lapsed) {
                val key = id.toString().uppercase()
                val was = verified[key] ?: continue
                verified = verified - key
                lapsed = lapsed + (key to was)
                notApplicable = notApplicable - key
            }
            for ((id, why) in seen.notApplicable) {
                val key = id.toString().uppercase()
                if (key in verified) continue
                notApplicable = notApplicable + (key to why)
                lapsed = lapsed - key
            }
            for (id in seen.applicable) {
                notApplicable = notApplicable - id.toString().uppercase()
            }
            c.copy(
                verified = verified,
                lapsed = lapsed,
                notApplicable = notApplicable,
                launchedAtMs = c.launchedAtMs ?: if (seen.launched) now else null,
            )
        }
    }

    /**
     * Start a new run: every tick, hand-made or auto, and the liftoff stamp.
     * The only thing that clears a run, and only the operator calls it.
     */
    public fun resetRun(list: ChecklistId) {
        mutateConfig(list) {
            it.copy(
                checked = emptyMap(),
                verified = emptyMap(),
                lapsed = emptyMap(),
                notApplicable = emptyMap(),
                launchedAtMs = null,
            )
        }
    }

    // ── Asked by rocket alone ────────────────────────────────────────────
    // For the screens that do not name a board yet.  Goes when they do.

    public fun config(profileId: UUID): PreflightRocketConfig? = config(ChecklistId(profileId))
    public fun effectiveItems(profileId: UUID): List<PreflightItem> = effectiveItems(ChecklistId(profileId))
    public fun unassignedItems(rocketId: UUID): List<PreflightItem> = unassignedItems(ChecklistId(rocketId))
    public fun assign(stepId: UUID, rocketId: UUID): Unit = assign(stepId, ChecklistId(rocketId))
    public fun unassign(stepId: UUID, rocketId: UUID): Unit = unassign(stepId, ChecklistId(rocketId))
    public fun addStep(item: PreflightItem, rocketId: UUID): PreflightItem = addStep(item, ChecklistId(rocketId))
    public fun copyChecklist(sourceId: UUID, rocketId: UUID): Unit =
        copyChecklist(ChecklistId(sourceId), ChecklistId(rocketId))
    public fun moveAssigned(stepId: UUID, delta: Int, rocketId: UUID): Unit =
        moveAssigned(stepId, delta, ChecklistId(rocketId))
    public fun setChecked(itemId: UUID, checked: Boolean, profileId: UUID): Unit =
        setChecked(itemId, checked, ChecklistId(profileId))
    public fun isChecked(itemId: UUID, profileId: UUID): Boolean = isChecked(itemId, ChecklistId(profileId))
    public fun hasRunState(profileId: UUID): Boolean = hasRunState(ChecklistId(profileId))
    public fun record(seen: PreflightObservation, profileId: UUID): Unit = record(seen, ChecklistId(profileId))
    public fun resetRun(profileId: UUID): Unit = resetRun(ChecklistId(profileId))
    public fun deleteConfig(profileId: UUID): Unit = deleteChecklists(profileId)

    private fun moved(
        items: List<PreflightItem>,
        fromIndex: Int,
        toIndex: Int,
    ): List<PreflightItem> {
        if (fromIndex !in items.indices || toIndex !in items.indices) return items
        val mutable = items.toMutableList()
        mutable.add(toIndex, mutable.removeAt(fromIndex))
        return mutable
    }

    // ── Disk ─────────────────────────────────────────────────────────────

    private fun masterFile() = File(directory, "master.json")

    private fun fileFor(list: ChecklistId): File {
        // A hardware ID is hex; anything else is escaped, so that a name
        // cannot leave the folder.
        val board = list.unitId?.let { "_" + URLEncoder.encode(it, "UTF-8").replace(".", "%2E") }.orEmpty()
        return File(directory, "${list.rocketId.toString().uppercase()}$board.json")
    }

    private fun mutateMaster(mutate: (PreflightMaster) -> PreflightMaster) {
        val updated = mutate(_master.value).copy(updatedAtMs = nowMs())
        _master.value = updated
        write(masterFile(), PreflightCodec.encodeMaster(updated))
    }

    /** All config edits funnel through here — get-or-create, stamp, persist. */
    private fun mutateConfig(
        list: ChecklistId,
        mutate: (PreflightRocketConfig) -> PreflightRocketConfig,
    ) {
        val current = _configs.value[list]
            ?: PreflightRocketConfig(profileId = list.rocketId, unitId = list.unitId, updatedAtMs = nowMs())
        val updated = mutate(current)
            .copy(profileId = list.rocketId, unitId = list.unitId, updatedAtMs = nowMs())
        _configs.value = _configs.value + (list to updated)
        write(fileFor(list), PreflightCodec.encodeConfig(updated))
    }

    private fun load() {
        directory.mkdirs()
        val masterText = masterFile().takeIf { it.exists() }
            ?.let { runCatching { it.readText() }.getOrNull() }
        _master.value = masterText?.let { PreflightCodec.decodeMaster(it, nowMs()) }
            ?: PreflightMaster(updatedAtMs = nowMs())

        val loaded = directory.listFiles { f -> f.extension == "json" && f.name != "master.json" }
            .orEmpty()
            .mapNotNull { f ->
                // Skip-corrupt: one bad file loses one checklist, never the set.
                runCatching { PreflightCodec.decodeConfig(f.readText(), nowMs()) }.getOrNull()
            }
            .associateBy { it.list }
        _configs.value = loaded
        // A step this app no longer has is out of the menu already; this
        // takes its tick along, and writes the menu without it.  A failed
        // write is not fatal at startup: it is tried again at the next one.
        masterText?.let(PreflightCodec::retiredStepIds).orEmpty()
            .forEach { id -> runCatching { deleteMasterItem(id) } }
    }

    /**
     * The one-time Step Menu migration (docs/plans/rockets-and-devices.md,
     * "the Step Menu").  Call at app start, after the rockets are loaded,
     * with every rocket id; once [PreflightMaster.stepMenuMigrated] is set it
     * does nothing, so a rocket created afterwards stays empty.
     *
     * - The ORIGINAL menu is the current menu minus every id in a pending
     *   config's extras (pending = old fields set, no assignedIds), which
     *   also makes a re-run after a crash correct.
     * - Each pending rocket gets the run order it showed, computed against
     *   the original menu: computed after extras joined, a rocket would pick
     *   up another rocket's extras as steps it never excluded.
     * - Every other rocket with no assignedIds (no config, or checked state
     *   only) gets the original menu: exactly what it showed.
     * - The extras join the Step Menu WITH THEIR IDS, so their checked state
     *   still matches (once each); the old fields are cleared.
     *
     * Disk order: the other rockets, the menu, the pending configs, then the
     * marker, last — a crash anywhere before it re-runs the whole step, and
     * an extra is never in neither file.  A write failure is not fatal at
     * startup; memory is migrated either way and the next edit rewrites the
     * file it touches.
     *
     * Every list is still the rocket's here: [giveListsToBoards] comes after.
     */
    public fun migrateToStepMenu(rocketIds: Collection<UUID>) {
        val menu = _master.value
        if (menu.stepMenuMigrated) return
        val configs = _configs.value
        val pending = configs.values
            .filter { it.needsStepMenuMigration }
            .sortedBy { it.profileId.toString().uppercase() }
        val pendingIds = pending.mapTo(HashSet()) { it.list }

        val extras = pending.flatMap { it.extraItems }.distinctBy { it.id }
        val extraIds = extras.mapTo(HashSet()) { it.id }
        val original = menu.copy(items = menu.items.filterNot { it.id in extraIds })
        val originalIds = original.items.map { it.id }

        // Every order first, against the original menu, before anything changes.
        val migrated = pending.map { c ->
            c.copy(
                assignedIds = PreflightChecklist.effectiveItems(original, c).map { it.id }.distinct(),
                disabledMasterIds = emptyList(),
                extraItems = emptyList(),
                orderedIds = emptyList(),
                updatedAtMs = nowMs(),
            )
        }
        // With an empty original menu they showed nothing, which is what no
        // assignedIds reads as once the marker is set: no file to write.
        val kept = if (originalIds.isEmpty()) {
            emptyList()
        } else {
            (rocketIds.map { ChecklistId(it) } + configs.keys).distinct()
                .filter { it !in pendingIds && configs[it]?.assignedIds == null }
                .map { list ->
                    (configs[list] ?: PreflightRocketConfig(profileId = list.rocketId, updatedAtMs = nowMs()))
                        .copy(assignedIds = originalIds, updatedAtMs = nowMs())
                }
        }
        val menuIds = menu.items.mapTo(HashSet()) { it.id }
        val joining = extras.filterNot { it.id in menuIds }
        val withExtras = if (joining.isEmpty()) menu
        else menu.copy(items = menu.items + joining, updatedAtMs = nowMs())
        val done = withExtras.copy(stepMenuMigrated = true)

        _configs.value = configs + (kept + migrated).associateBy { it.list }
        _master.value = done
        runCatching {
            kept.forEach { write(fileFor(it.list), PreflightCodec.encodeConfig(it)) }
            if (joining.isNotEmpty()) write(masterFile(), PreflightCodec.encodeMaster(withExtras))
            migrated.forEach { write(fileFor(it.list), PreflightCodec.encodeConfig(it)) }
            write(masterFile(), PreflightCodec.encodeMaster(done))
        }
    }

    private fun write(file: File, text: String) {
        directory.mkdirs()
        val tmp = File(directory, "${file.name}.tmp")
        tmp.writeText(text)
        check(tmp.renameTo(file) || file.let { tmp.copyTo(it, overwrite = true); tmp.delete(); true })
    }
}
