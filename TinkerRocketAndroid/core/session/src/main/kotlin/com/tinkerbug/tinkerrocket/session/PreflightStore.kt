package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import java.io.File
import java.util.UUID

/**
 * Pre-flight checklist store — port of iOS PreflightStore.swift.
 *
 * Persistence mirrors [RocketProfileStore]: JSON files under [directory]
 * (master.json = the Step Menu, + one <rocket-uuid>.json per configured
 * rocket), atomic writes, skip-corrupt on load — a bad file loses one
 * rocket's checklist, never the menu or the set.  A config whose rocket was
 * since deleted is inert; RocketProfileStore.deleteRocket calls deleteConfig().
 *
 * A rocket's checklist is assigned from the Step Menu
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

    private val _configs = MutableStateFlow<Map<UUID, PreflightRocketConfig>>(emptyMap())
    public val configs: StateFlow<Map<UUID, PreflightRocketConfig>> = _configs.asStateFlow()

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
     * rocket's checklist and checked state.  Only the configs that name it
     * are rewritten.
     */
    public fun deleteMasterItem(id: UUID) {
        mutateMaster { m -> m.copy(items = m.items.filterNot { it.id == id }) }
        val key = id.toString().uppercase()
        for ((rocketId, c) in _configs.value) {
            val named = c.assignedIds?.contains(id) == true ||
                key in c.checked || key in c.verified || key in c.lapsed ||
                key in c.notApplicable
            if (!named) continue
            mutateConfig(rocketId) { cur ->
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

    // ── A rocket's checklist (assigned from the Step Menu) ───────────────

    /** Stored config for a rocket, or null if it has none (no steps, no checks). */
    public fun config(profileId: UUID): PreflightRocketConfig? = _configs.value[profileId]

    /** This rocket's checklist in run order (see [PreflightChecklist.effectiveItems]). */
    public fun effectiveItems(profileId: UUID): List<PreflightItem> =
        PreflightChecklist.effectiveItems(_master.value, _configs.value[profileId])

    /** Step Menu steps not on this rocket's checklist, in menu order. */
    public fun unassignedItems(rocketId: UUID): List<PreflightItem> =
        PreflightChecklist.unassignedItems(_master.value, _configs.value[rocketId])

    /**
     * Add the Step Menu step [stepId] to the end of a rocket's checklist.
     * No-op when it is not in the menu or already on the list.
     */
    public fun assign(stepId: UUID, rocketId: UUID) {
        if (_master.value.items.none { it.id == stepId }) return
        editAssigned(rocketId) { ids -> if (stepId in ids) null else ids + stepId }
    }

    /**
     * Take [stepId] off a rocket's checklist (it stays in the Step Menu).
     * Its check goes too: assigned again later it must come back UNCHECKED,
     * the old check being stale evidence.  No-op when it is not on the list.
     */
    public fun unassign(stepId: UUID, rocketId: UUID) {
        editAssigned(rocketId, dropCheckOf = stepId) { ids ->
            if (stepId !in ids) null else ids - stepId
        }
    }

    /**
     * Make a new step on a rocket's checklist: it joins the Step Menu (where
     * every step lives) and the end of this rocket's list in one go.
     */
    public fun addStep(item: PreflightItem, rocketId: UUID): PreflightItem {
        addMasterItem(item)
        assign(item.id, rocketId)
        return item
    }

    /**
     * Give [rocketId] the same steps, in the same order, as [sourceId].  The
     * run does not come along; a tick [rocketId] already holds stays only
     * where its step is still on the list.  Copying a rocket onto itself, or
     * from one with the same list already, is a no-op.
     */
    public fun copyChecklist(sourceId: UUID, rocketId: UUID) {
        if (sourceId == rocketId) return
        val ids = effectiveItems(sourceId).map { it.id }
        if (ids == effectiveItems(rocketId).map { it.id } &&
            _configs.value[rocketId]?.assignedIds != null
        ) {
            return
        }
        val kept = ids.mapTo(HashSet()) { it.toString().uppercase() }
        mutateConfig(rocketId) { c ->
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
     * index) on a rocket's checklist.  Id-addressed for the same stale-index
     * reason as [moveMasterItem]; unknown id or out-of-range is a no-op.
     */
    public fun moveAssigned(stepId: UUID, delta: Int, rocketId: UUID) {
        editAssigned(rocketId) { ids ->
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
     * Edit a rocket's assigned list, starting from what the rocket shows now
     * (ids no longer in the menu dropped; nothing for a new rocket).  [edit]
     * returns null for a no-op, which writes nothing.
     */
    private fun editAssigned(
        rocketId: UUID,
        dropCheckOf: UUID? = null,
        edit: (List<UUID>) -> List<UUID>?,
    ) {
        val current = effectiveItems(rocketId).map { it.id }
        val next = edit(current) ?: return
        mutateConfig(rocketId) { c ->
            val edited = c.copy(
                assignedIds = next,
                disabledMasterIds = emptyList(),
                extraItems = emptyList(),
                orderedIds = emptyList(),
            )
            dropCheckOf?.let(edited::withoutRunStateOf) ?: edited
        }
    }

    /** Drop a rocket's whole config (called when the rocket is deleted). */
    public fun deleteConfig(profileId: UUID) {
        if (profileId !in _configs.value) return
        _configs.value = _configs.value - profileId
        fileFor(profileId).delete()
    }

    // ── Run state (hand ticks, and what the app has seen) ────────────────

    public fun setChecked(itemId: UUID, checked: Boolean, profileId: UUID) {
        val key = itemId.toString().uppercase()
        mutateConfig(profileId) { c ->
            if (checked) {
                c.copy(checked = c.checked + (key to nowMs()))
            } else {
                c.copy(checked = c.checked - key)
            }
        }
    }

    public fun isChecked(itemId: UUID, profileId: UUID): Boolean =
        _configs.value[profileId]?.isChecked(itemId) ?: false

    /** Whether a rocket's run holds anything a reset would clear. */
    public fun hasRunState(profileId: UUID): Boolean =
        _configs.value[profileId]?.hasRunState ?: false

    /**
     * Write what one look at the live rocket added to a rocket's run
     * ([PreflightChecklist.observe]).  A step seen good is held from now; one
     * found not met keeps the time it had been good; one that does not
     * apply is kept with its reason; liftoff is stamped once.  A step is
     * left in one of the three at most.  An empty observation writes nothing,
     * so calling this on every telemetry frame costs a file write only when
     * something changed.
     */
    public fun record(seen: PreflightObservation, profileId: UUID) {
        if (seen.isEmpty) return
        val now = nowMs()
        mutateConfig(profileId) { c ->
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
    public fun resetRun(profileId: UUID) {
        mutateConfig(profileId) {
            it.copy(
                checked = emptyMap(),
                verified = emptyMap(),
                lapsed = emptyMap(),
                notApplicable = emptyMap(),
                launchedAtMs = null,
            )
        }
    }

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

    private fun fileFor(profileId: UUID) =
        File(directory, "${profileId.toString().uppercase()}.json")

    private fun mutateMaster(mutate: (PreflightMaster) -> PreflightMaster) {
        val updated = mutate(_master.value).copy(updatedAtMs = nowMs())
        _master.value = updated
        write(masterFile(), PreflightCodec.encodeMaster(updated))
    }

    /** All config edits funnel through here — get-or-create, stamp, persist. */
    private fun mutateConfig(
        profileId: UUID,
        mutate: (PreflightRocketConfig) -> PreflightRocketConfig,
    ) {
        val current = _configs.value[profileId]
            ?: PreflightRocketConfig(profileId = profileId, updatedAtMs = nowMs())
        val updated = mutate(current).copy(profileId = profileId, updatedAtMs = nowMs())
        _configs.value = _configs.value + (profileId to updated)
        write(fileFor(profileId), PreflightCodec.encodeConfig(updated))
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
                // Skip-corrupt: one bad file loses one rocket's checklist, never the set.
                runCatching { PreflightCodec.decodeConfig(f.readText(), nowMs()) }.getOrNull()
            }
            .associateBy { it.profileId }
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
     */
    public fun migrateToStepMenu(rocketIds: Collection<UUID>) {
        val menu = _master.value
        if (menu.stepMenuMigrated) return
        val configs = _configs.value
        val pending = configs.values
            .filter { it.needsStepMenuMigration }
            .sortedBy { it.profileId.toString().uppercase() }
        val pendingIds = pending.mapTo(HashSet()) { it.profileId }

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
            (rocketIds + configs.keys).distinct()
                .filter { it !in pendingIds && configs[it]?.assignedIds == null }
                .map { id ->
                    (configs[id] ?: PreflightRocketConfig(profileId = id, updatedAtMs = nowMs()))
                        .copy(assignedIds = originalIds, updatedAtMs = nowMs())
                }
        }
        val menuIds = menu.items.mapTo(HashSet()) { it.id }
        val joining = extras.filterNot { it.id in menuIds }
        val withExtras = if (joining.isEmpty()) menu
        else menu.copy(items = menu.items + joining, updatedAtMs = nowMs())
        val done = withExtras.copy(stepMenuMigrated = true)

        _configs.value = configs + (kept + migrated).associateBy { it.profileId }
        _master.value = done
        runCatching {
            kept.forEach { write(fileFor(it.profileId), PreflightCodec.encodeConfig(it)) }
            if (joining.isNotEmpty()) write(masterFile(), PreflightCodec.encodeMaster(withExtras))
            migrated.forEach { write(fileFor(it.profileId), PreflightCodec.encodeConfig(it)) }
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
