package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.protocol.BatteryText
import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.SensorHealth
import com.tinkerbug.tinkerrocket.protocol.pyroContinuityOf
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonArray
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.jsonObject
import java.util.UUID

/**
 * Pre-flight checklist data model — port of iOS PreflightChecklist.swift.
 *
 * One STEP MENU (the stored "master": every step a rocket can use) plus a
 * per-rocket config: the menu steps assigned to that rocket, in run order,
 * and the checked state of the current run.  Steps are edited only in the
 * menu, so an edit shows on every rocket using the step
 * (docs/plans/rockets-and-devices.md, "the Step Menu").
 *
 * MANUAL steps are hand-checked; AUTO steps are verified from telemetry /
 * sync state and can never be hand-checked — the list only completes when
 * the app has observed each condition.  A HEADING is neither: a line that
 * groups the steps under it, never ticked and never counted.
 *
 * A RUN is one flight day's worth of ticks on one rocket, and it ends only
 * when the operator resets it.  Hand ticks stay until then.  An auto step the
 * app has seen good stays ticked too, with its time: a lost link or the end
 * of the flight changes nothing.  Two things take the tick off before liftoff:
 * the rocket itself reporting the step bad on the pad and, for its settings,
 * a board that is yet to be sent some.  From liftoff the whole list stands as
 * it stood (docs/plans/rockets-and-devices.md, "a checklist's run").
 *
 * Stored JSON is SCHEMA-IDENTICAL to iOS Codable output (key names,
 * Apple-epoch dates as Double seconds, uppercase UUID strings) so
 * checklists could round-trip across platforms — the RocketProfile contract.
 */
public enum class PreflightItemKind(public val wire: String) {
    MANUAL("manual"),

    // Auto steps — verified from telemetry / app state.
    CONNECTED("connected"),
    SETTINGS_SYNCED("settingsSynced"),
    GNSS_FIX("gnssFix"),
    LORA_REGION("loraRegion"),
    CAMERA_RECORDING("cameraRecording"),
    LOGGING_ACTIVE("loggingActive"),
    PYRO_CONTINUITY("pyroContinuity"),
    /** The pinned row's verdict is "Ready to fly". */
    READY_TO_FLY("readyToFly"),

    // Not a step: a line that groups the steps under it.  Never ticked, never
    // counted.  An app from before headings reads it as a manual step.
    HEADING("heading"),
    ;

    public val isAuto: Boolean get() = this != MANUAL && this != HEADING
    public val isHeading: Boolean get() = this == HEADING

    /** Default title when added from the auto library (label stays editable). */
    public val defaultTitle: String
        get() = when (this) {
            MANUAL, HEADING -> ""
            CONNECTED -> "Board powered on & connected"
            SETTINGS_SYNCED -> "Board settings confirmed"
            GNSS_FIX -> "GNSS fix acquired"
            LORA_REGION -> "LoRa region set"
            CAMERA_RECORDING -> "Camera recording"
            LOGGING_ACTIVE -> "Flight log ready"
            PYRO_CONTINUITY -> "Pyro continuity good"
            READY_TO_FLY -> "Ready to fly"
        }

    public val defaultDetail: String
        get() = when (this) {
            MANUAL, HEADING -> ""
            CONNECTED -> "Verified from live telemetry."
            SETTINGS_SYNCED -> "The board reported its settings and they match the rocket's."
            GNSS_FIX -> "Position fix with enough satellites for a 3D solution."
            LORA_REGION -> "The rocket has a LoRa region, so its radio transmits."
            CAMERA_RECORDING -> "The flight computer reports the camera is recording."
            LOGGING_ACTIVE -> "The flight log starts by itself at launch, and the board has room for it."
            PYRO_CONTINUITY -> "Every enabled channel shows continuity. Checked only on the " +
                "flight battery: on USB power alone, every channel falsely shows continuity."
            READY_TO_FLY -> "The dashboard says the rocket is ready to fly."
        }

    /**
     * Whether a list is offered the step: no camera step for a board without a
     * camera port.  One that is on a list already stays, and says so.
     */
    public fun isOffered(features: AppFeatures): Boolean = this != CAMERA_RECORDING || features.camera

    /** What older apps called the step.  It keeps the words it was added with ([PreflightCodec]). */
    internal val olderTitles: List<String>
        get() = when (this) {
            CONNECTED -> listOf("Rocket powered on & connected")
            SETTINGS_SYNCED -> listOf("Rocket settings confirmed", "Settings applied to rocket")
            LOGGING_ACTIVE -> listOf("Flight logging active")
            else -> emptyList()
        }

    /** What they said of it. */
    internal val olderDetails: List<String>
        get() = when (this) {
            CONNECTED -> listOf("Verified from the live telemetry link.")
            SETTINGS_SYNCED -> listOf(
                "The rocket reported its settings and they match the app.",
                "The rocket has reported its settings and the active profile matches them.",
                "The active rocket profile has been pushed and confirmed.",
            )
            LOGGING_ACTIVE -> listOf("The flight computer is writing the flight log.")
            PYRO_CONTINUITY -> listOf(
                "Every channel enabled in this rocket's profile shows continuity. Requires the flight battery " +
                    "— USB power alone fakes continuity on all channels.",
                "Every enabled channel shows continuity. Needs the flight battery: on USB power alone, " +
                    "every channel falsely shows continuity.",
            )
            else -> emptyList()
        }

    public companion object {
        /**
         * An auto kind added by a NEWER app decodes as MANUAL here rather
         * than failing — the step stays visible and checkable instead of
         * vanishing (iOS does the same).
         */
        public fun fromWire(s: String?): PreflightItemKind =
            entries.firstOrNull { it.wire == s } ?: MANUAL

        /**
         * Steps this app no longer has.  A saved one is dropped, and does not
         * become a step to tick by hand the way a newer app's kind does.
         * "pyroArmed" ("Pyro channels armed"): the flight computer raises the
         * arm only during a fire pulse, so on the pad it could never be met.
         */
        internal val RETIRED: Set<String> = setOf("pyroArmed")

        /** The auto steps an add menu offers, in its order. */
        public fun addable(features: AppFeatures): List<PreflightItemKind> =
            entries.filter { it.isAuto && it.isOffered(features) }
    }
}

/** One checklist step; `id` keys the checked state, so it must be stable. */
public data class PreflightItem(
    val id: UUID = UUID.randomUUID(),
    val title: String,
    val detail: String = "",
    val kind: PreflightItemKind = PreflightItemKind.MANUAL,
) {
    public companion object {
        /** A step seeded from the auto library. */
        public fun auto(kind: PreflightItemKind): PreflightItem =
            PreflightItem(title = kind.defaultTitle, detail = kind.defaultDetail, kind = kind)

        /** A heading: a line that groups the steps under it. */
        public fun heading(title: String): PreflightItem =
            PreflightItem(title = title, kind = PreflightItemKind.HEADING)
    }
}

/**
 * The checklist to start from (#2157 `T01-S7`; the steps are the user's,
 * 2026-12-30).  An empty list offers it; nothing adds it unasked, and every
 * step can be changed or taken off like any other.  iOS twin:
 * `PreflightStarter`.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/checklist.json.
 *
 * It has no GNSS step: "Ready to fly" waits for the fix.
 */
public object PreflightStarter {
    public val steps: List<PreflightItem>
        get() = listOf(
            PreflightItem.heading("At the table"),
            PreflightItem(title = "Charges wired, battery unplugged"),
            PreflightItem(title = "Parachutes packed"),
            PreflightItem(title = "Battery charged and plugged in"),
            PreflightItem.heading("On the pad"),
            PreflightItem.auto(PreflightItemKind.CONNECTED),
            PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED),
            PreflightItem.auto(PreflightItemKind.LORA_REGION),
            PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY),
            PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE),
            PreflightItem.auto(PreflightItemKind.READY_TO_FLY),
            PreflightItem(title = "Motor igniter in, last"),
        )

    /**
     * The step of the Step Menu that is [step] already: an auto check exists
     * once, whatever it is called, and a hand step or a heading is known by its
     * words.
     */
    public fun existing(step: PreflightItem, menu: List<PreflightItem>): PreflightItem? =
        menu.firstOrNull { it.kind == step.kind && (step.kind.isAuto || it.title == step.title) }
}

/**
 * The Step Menu: every step a rocket can use, in menu order.  (Named
 * "master" on disk and in code — master.json — for file compatibility.)
 *
 * [stepMenuMigrated] records that PreflightStore.migrateToStepMenu ran.
 * From then on a rocket with no assigned steps has none; before, an
 * untouched rocket still reads as the whole menu and an old-shape config
 * the old way.
 */
public data class PreflightMaster(
    val items: List<PreflightItem> = emptyList(),
    val updatedAtMs: Long,
    val stepMenuMigrated: Boolean = false,
)

/**
 * Whose checklist.  Each board has its own, for the rocket it is in: two
 * boards in one rocket have two lists, and a board that is moved to another
 * rocket leaves its list behind, where it waits for it to come back.
 *
 * No [unitId] is the rocket's own list, which it has while no board is in it.
 * The first board put in it takes that list over
 * ([PreflightStore.giveListsToBoards]).
 */
public data class ChecklistId(
    val rocketId: UUID,
    /** The board, by its hardware ID. */
    val unitId: String? = null,
)

/**
 * A rocket's checklist plus the state of the current run.  `profileId` (the
 * JSON key) holds the ROCKET id.  `checked` maps item id (uppercase UUID
 * string) to when it was checked (epoch ms); only manual steps ever appear
 * in it.
 *
 * The auto steps' side of the run, kept by [PreflightStore.record]:
 * [verified] maps an auto step's id to when the app saw it good, [lapsed]
 * maps one whose tick came off since to when it had last been good (a step is
 * in at most one of the two), and [launchedAtMs] is when the app saw the
 * rocket leave the pad.  From then the run is frozen.
 * [notApplicable] maps an auto step the app saw not to apply (no camera, no
 * pyro channel, a base station that cannot check it) to the reason, so the
 * step still counts once the link is gone; a step is never in it and in
 * [verified] or [lapsed].  All five are cleared together, and only by
 * [PreflightStore.resetRun].
 *
 * [assignedIds] is the rocket's checklist: Step Menu step ids in run order;
 * ids no longer in the menu are skipped.  Null (no steps assigned yet, or
 * checked state only) = NO steps once the Step Menu migration has run
 * ([PreflightMaster.stepMenuMigrated]): a new rocket starts empty.  Before
 * it has, null reads as the whole menu (and the store's first edit
 * materializes that list).
 *
 * [disabledMasterIds], [extraItems] and [orderedIds] are the pre-Step-Menu
 * diff (excluded menu steps, rocket-only steps, a custom order).  They are
 * read only to migrate: PreflightStore turns them into [assignedIds] on load
 * and clears them.
 */
public data class PreflightRocketConfig(
    /** The rocket's id. */
    val profileId: UUID,
    /** The hardware ID of the board whose list this is; null = the rocket's own ([ChecklistId]). */
    val unitId: String? = null,
    val assignedIds: List<UUID>? = null,
    val disabledMasterIds: List<UUID> = emptyList(),
    val extraItems: List<PreflightItem> = emptyList(),
    val orderedIds: List<UUID> = emptyList(),
    val checked: Map<String, Long> = emptyMap(),
    val verified: Map<String, Long> = emptyMap(),
    val lapsed: Map<String, Long> = emptyMap(),
    val notApplicable: Map<String, String> = emptyMap(),
    val launchedAtMs: Long? = null,
    val updatedAtMs: Long,
) {
    public val list: ChecklistId get() = ChecklistId(profileId, unitId)

    public fun isChecked(itemId: UUID): Boolean =
        checked.containsKey(itemId.toString().uppercase())

    /**
     * Whether the run holds anything a reset would clear: a tick, a step
     * recorded as not applying (it counts as done, so it has to be
     * clearable), or a liftoff.
     */
    public val hasRunState: Boolean
        get() = checked.isNotEmpty() || verified.isNotEmpty() || lapsed.isNotEmpty() ||
            notApplicable.isNotEmpty() || launchedAtMs != null

    /** The earliest tick of the run, hand-made or auto: when it began. */
    public val runStartedAtMs: Long?
        get() = (checked.values + verified.values + lapsed.values).minOrNull()

    /** Without one step's part of the run (it left the list, or the menu). */
    public fun withoutRunStateOf(itemId: UUID): PreflightRocketConfig {
        val key = itemId.toString().uppercase()
        return copy(
            checked = checked - key,
            verified = verified - key,
            lapsed = lapsed - key,
            notApplicable = notApplicable - key,
        )
    }

    /** True while the pre-Step-Menu fields still hold a customization. */
    public val needsStepMenuMigration: Boolean
        get() = assignedIds == null &&
            (disabledMasterIds.isNotEmpty() || extraItems.isNotEmpty() || orderedIds.isNotEmpty())
}

/**
 * What the app can see of one AUTO step right now, from live app state
 * alone.  [PreflightAutoState] joins it with what the run has recorded.
 */
public sealed interface PreflightAutoStatus {
    public data object Satisfied : PreflightAutoStatus

    /**
     * The rocket, or the settings sync with its boards, says the condition is
     * not met; [reason] says what's missing.
     */
    public data class Pending(val reason: String) : PreflightAutoStatus

    /**
     * Nothing to judge by right now: no link, no telemetry yet, settings not
     * read.  [reason] says which.  Not evidence against the step.
     */
    public data class Waiting(val reason: String) : PreflightAutoStatus

    /**
     * The step doesn't apply to this rocket (e.g. no camera configured).
     * Counts as done — an inapplicable step must not block completion.
     */
    public data class NotApplicable(val reason: String) : PreflightAutoStatus

    /**
     * This link can never check the step: a base station relays no settings
     * sync.  A tick or a lapse the run holds stands; with neither, the step
     * counts as done the way a not-applicable one does.
     */
    public data class CannotCheck(val reason: String) : PreflightAutoStatus

    /** Whether this status alone counts toward completion. */
    public val countsAsDone: Boolean
        get() = this is Satisfied || this is NotApplicable || this is CannotCheck
}

/**
 * How one AUTO step stands in the current run: what the app sees now joined
 * with what the run has recorded ([PreflightChecklist.autoState]).
 */
public sealed interface PreflightAutoState {
    /** Good right now; [sinceMs] is when the run first saw it good, once recorded. */
    public data class Good(val sinceMs: Long?) : PreflightAutoState

    /**
     * Seen good at [sinceMs] and nothing has said otherwise: the tick stands
     * while the app cannot look (no link, flight over).  [note] says why not.
     */
    public data class Held(val sinceMs: Long, val note: String?) : PreflightAutoState

    /** Seen good at [wasGoodMs], then found not met before liftoff; [reason] says why. */
    public data class Lapsed(val wasGoodMs: Long, val reason: String) : PreflightAutoState

    /** Not seen good in this run; [reason] says what's missing. */
    public data class Pending(val reason: String) : PreflightAutoState

    public data class NotApplicable(val reason: String) : PreflightAutoState

    public val countsAsDone: Boolean
        get() = this is Good || this is Held || this is NotApplicable
}

/**
 * What one look at the live rocket adds to a run's record
 * ([PreflightChecklist.observe], written by [PreflightStore.record]).
 */
public data class PreflightObservation(
    /** Auto steps good now that the run does not hold as good. */
    val verified: List<UUID> = emptyList(),
    /** Auto steps the run holds as good that are now found not met. */
    val lapsed: List<UUID> = emptyList(),
    /**
     * Auto steps that do not apply, with the reason, where the run does not
     * hold that yet.
     */
    val notApplicable: Map<UUID, String> = emptyMap(),
    /**
     * Auto steps the run holds as not applicable that apply after all: the
     * rocket reports one as not met, or a link that can check it waits on it.
     */
    val applicable: List<UUID> = emptyList(),
    /** The rocket has left the pad: the run freezes. */
    val launched: Boolean = false,
) {
    public val isEmpty: Boolean
        get() = verified.isEmpty() && lapsed.isEmpty() && notApplicable.isEmpty() &&
            applicable.isEmpty() && !launched
}

/** A rocket's checklist split at its headings, for the run screen. */
public data class PreflightSection(
    /** Null for the steps above the first heading. */
    val heading: PreflightItem?,
    val steps: List<PreflightItem>,
)

/** Everything the auto evaluation can see — pure-testable, no BLE stack. */
public data class PreflightAutoContext(
    val isConnected: Boolean = false,
    val hasTelemetry: Boolean = false,
    /**
     * Base-station relay link: some signals never ride LoRa (settings sync
     * is a direct-BLE flow), so the affected steps read as ones this link
     * cannot check (CannotCheck), not pending-forever.
     */
    val isRelay: Boolean = false,
    val telemetry: TelemetryData = TelemetryData(),
    /**
     * How the settings of the board on this link stand, never those of
     * another board the syncer is attached to.
     */
    val syncState: ActiveRocketSyncer.SyncState = ActiveRocketSyncer.SyncState.Idle,
    /**
     * The board's two computers do not run one firmware, as after an update
     * that stopped half-way ([BoardFirmware]); null: they do, or this link
     * cannot tell.  Its settings are not confirmed then, owed or not.
     */
    val firmware: BoardFirmware? = null,
    /**
     * What the rocket's boards are yet to be sent, in words; null: nothing.
     * It is this phone's own record, so the one thing here that is known with
     * no link too, and all that a context without one holds.
     */
    val owedSettings: String? = null,
    /** The settings of the rocket whose checklist this is. */
    val profile: RocketProfile? = null,
    /**
     * The board's flight computer has said that it has no pyro settings
     * stored: none will be read from it.
     */
    val pyroNotStored: Boolean = false,
    /** The flight computer's flight stabilization on/off against those settings'. */
    val flightStabilization: FlightStabilizationStateCheck = FlightStabilizationStateCheck.NotApplicable,
    /**
     * Whether the rocket's board has a camera port (AppFeatures.camera). A
     * rocket's settings default to RunCam, so without this a Beetle, which has
     * no camera, would wait on "Not recording" forever.
     */
    val cameraAvailable: Boolean = true,
    /** The board's own settings have been read over the direct link. */
    val rocketConfigRead: Boolean = false,
    /**
     * "lrg" in those settings: the LoRa region in force, 0 = none (its
     * transmitter is off). Null once read: firmware from before regions.
     */
    val loraRegion: Int? = null,
    /** What the pinned row knows of the board beside its frame, for "Ready to fly". */
    val known: PadVerdict.Known = PadVerdict.Known(),
) {
    /** The verdict of the board's pinned row on this frame. */
    public val verdict: PadVerdict get() = PadVerdict.of(telemetry, isRelay, known = known)
}

public data class PreflightProgress(val done: Int = 0, val total: Int = 0) {
    public val isComplete: Boolean get() = total > 0 && done == total
}

public object PreflightChecklist {

    /** iOS LastValidRocketFix.minSatsForValidFix — the 3D-solution floor. */
    public const val MIN_SATS_FOR_FIX: Int = 4

    /**
     * A rocket's checklist in run order.  Assigned: those menu steps in that
     * order, skipping ids no longer in the menu (and repeats).  Nothing
     * assigned: no steps once [PreflightMaster.stepMenuMigrated] is set.
     *
     * Before the migration ran: no config (or checked state only) reads as
     * the whole menu, and a config holding the pre-Step-Menu diff reads the
     * old way — menu minus exclusions plus extras, in its custom order —
     * which is exactly the order the migration materializes.
     */
    public fun effectiveItems(
        master: PreflightMaster,
        config: PreflightRocketConfig?,
    ): List<PreflightItem> {
        config?.assignedIds?.let { assigned ->
            val byId = HashMap<UUID, PreflightItem>()
            master.items.forEach { byId.putIfAbsent(it.id, it) }
            val seen = HashSet<UUID>()
            return assigned.mapNotNull { id -> if (seen.add(id)) byId[id] else null }
        }
        if (master.stepMenuMigrated) return emptyList()
        if (config == null) return master.items
        val disabled = config.disabledMasterIds.toSet()
        val base = master.items.filterNot { it.id in disabled } + config.extraItems
        return applyOrder(base, config.orderedIds)
    }

    /** Step Menu steps not on this rocket's checklist, in menu order. */
    public fun unassignedItems(
        master: PreflightMaster,
        config: PreflightRocketConfig?,
    ): List<PreflightItem> {
        val on = effectiveItems(master, config).mapTo(HashSet()) { it.id }
        return master.items.filterNot { it.id in on }
    }

    /**
     * Pre-Step-Menu ordering, kept for [effectiveItems]' legacy read (the
     * migration).  Sort [items] by their position in [orderedIds].  Ids not
     * listed (steps added after the order was saved) append after the
     * ordered block in their base order; listed ids with no matching item
     * (deleted or excluded steps) are skipped.  An empty order is the identity.
     */
    public fun applyOrder(
        items: List<PreflightItem>,
        orderedIds: List<UUID>,
    ): List<PreflightItem> {
        if (orderedIds.isEmpty()) return items
        val position = HashMap<UUID, Int>()
        orderedIds.forEachIndexed { idx, id -> position.putIfAbsent(id, idx) }
        // Partition rather than sort: base order must be PRESERVED for the
        // unlisted tail (iOS twin does the same).
        val (listed, unlisted) = items.partition { it.id in position }
        return listed.sortedBy { position[it.id]!! } + unlisted
    }

    /**
     * Live status of one auto step; null for manual steps and headings.
     *
     * Pending says that the condition is not met: the rocket says so, or a
     * board is yet to be sent a setting; Waiting is the app having nothing to
     * judge by.  The difference decides whether a tick the run already holds
     * comes off ([autoState]).
     */
    public fun autoStatus(
        kind: PreflightItemKind,
        ctx: PreflightAutoContext,
    ): PreflightAutoStatus? {
        if (!kind.isAuto) return null

        // The one step that is judged with no link too.
        if (kind == PreflightItemKind.SETTINGS_SYNCED) return settingsStatus(ctx)

        // Everything below reads telemetry — no link, nothing to verify against.
        if (!ctx.isConnected) return PreflightAutoStatus.Waiting("Not connected")

        // Only a live frame is the rocket's word, and on one cut short only
        // the values whose keys came (flagsUnheard).  Not one a base
        // station replays from memory, nor its placeholder before any rocket
        // is heard; not the out computer's frame while the flight computer is
        // switched off, whose every flag is clear; not one cut so short that
        // not even the state came; not one in a flight state that cannot say
        // whether the flight is simulated (simUnheard), which is neither a
        // pad to judge nor a liftoff.  Read as a report, each would tick
        // steps the rocket never showed or take ticks off for a rocket that
        // said nothing.  noFrame says why there is nothing to judge by.  A
        // frame with no status is live (older firmware).
        val t = ctx.telemetry
        val noFrame = frameWait(ctx)
        // What a clear flag or a zero means where its value has not come (a
        // frame cut short without its key, relayHalfHeard): nothing yet.
        val unheard = PreflightAutoStatus.Waiting("Waiting for telemetry")

        return when (kind) {
            // Answered above.
            PreflightItemKind.MANUAL, PreflightItemKind.HEADING, PreflightItemKind.SETTINGS_SYNCED -> null

            PreflightItemKind.CONNECTED ->
                if (noFrame != null) PreflightAutoStatus.Waiting(noFrame)
                else PreflightAutoStatus.Satisfied

            PreflightItemKind.GNSS_FIX -> {
                if (noFrame != null) return PreflightAutoStatus.Waiting(noFrame)
                val lat = t.latitude
                val lon = t.longitude
                val why = t.noGnssReason
                // Same usability bar as the map's latched fix (LastValidRocketFix):
                // a real position and enough satellites for a 3D solution.
                if (lat != null && lon != null && !(lat == 0.0 && lon == 0.0) &&
                    t.numSats >= MIN_SATS_FOR_FIX
                ) {
                    PreflightAutoStatus.Satisfied
                } else if (relayHalfHeard(ctx) || positionUnheard(t)) {
                    unheard
                } else if (why != null && why != TelemetryData.NoGnssReason.NO_FIX) {
                    PreflightAutoStatus.Pending(why.text)
                } else {
                    // With "gt" the line also says what the receiver tracks, so
                    // "0 sats" before the first fix no longer reads as a dead antenna.
                    PreflightAutoStatus.Pending("No fix (${t.satsNoFixText})")
                }
            }

            PreflightItemKind.LORA_REGION -> when {
                // Heard through a base station: it is transmitting, so it has one.
                ctx.isRelay ->
                    if (noFrame != null) PreflightAutoStatus.Waiting(noFrame)
                    else PreflightAutoStatus.Satisfied
                !ctx.rocketConfigRead -> PreflightAutoStatus.Waiting(SETTINGS_NOT_READ)
                ctx.loraRegion == null -> PreflightAutoStatus.NotApplicable("This board's firmware reports no region")
                ctx.loraRegion != LoraRegion.NONE -> PreflightAutoStatus.Satisfied
                else -> PreflightAutoStatus.Pending(LoraRegionText.TRANSMITTER_OFF)
            }

            PreflightItemKind.CAMERA_RECORDING -> {
                if (!ctx.cameraAvailable) {
                    return PreflightAutoStatus.NotApplicable("No camera on this board")
                }
                val p = ctx.profile
                if (p != null && p.cameraType == 0) {
                    return PreflightAutoStatus.NotApplicable("No camera on this rocket")
                }
                if (noFrame != null) return PreflightAutoStatus.Waiting(noFrame)
                when {
                    ctx.telemetry.cameraRecording -> PreflightAutoStatus.Satisfied
                    flagsUnheard(t) -> unheard
                    else -> PreflightAutoStatus.Pending("Not recording")
                }
            }

            // The log starts by itself at launch, so before one it is the room
            // for it that counts, as in the pinned row (`PinnedRow.logSlot`).
            PreflightItemKind.LOGGING_ACTIVE -> {
                if (noFrame != null) return PreflightAutoStatus.Waiting(noFrame)
                when {
                    t.storageHealth == SensorHealth.BAD ->
                        PreflightAutoStatus.Pending("Log storage full or not working")
                    t.loggingActive -> PreflightAutoStatus.Satisfied
                    relayHalfHeard(ctx) || flagsUnheard(t) -> unheard
                    showsFlight(ctx) -> PreflightAutoStatus.Pending("Not logging")
                    t.storageHealth == SensorHealth.OK -> PreflightAutoStatus.Satisfied
                    t.storageHealth == SensorHealth.DEGRADED -> PreflightAutoStatus.Pending("Log storage low")
                    // Not in a frame cut short, or older firmware, which never says.
                    t.tier1Trimmed && !t.hasSensorHealth -> unheard
                    else -> PreflightAutoStatus.Pending("Not logging")
                }
            }

            PreflightItemKind.READY_TO_FLY -> {
                if (noFrame != null) return PreflightAutoStatus.Waiting(noFrame)
                // Without the health word the verdict has nothing to go by.
                if (relayHalfHeard(ctx)) return unheard
                val verdict = ctx.verdict
                when (verdict.level) {
                    StatusLevel.OK -> PreflightAutoStatus.Satisfied
                    StatusLevel.NEUTRAL -> PreflightAutoStatus.Waiting(verdict.headline)
                    StatusLevel.CAUTION, StatusLevel.STOP -> PreflightAutoStatus.Pending(verdict.headline)
                }
            }

            PreflightItemKind.PYRO_CONTINUITY -> {
                if (pyroNotSet(ctx)) return PreflightAutoStatus.Waiting(pyroWait(ctx))
                val channels = ctx.profile?.let(::enabledPyroChannels).orEmpty()
                if (channels.isEmpty()) {
                    return PreflightAutoStatus.NotApplicable("No pyro channels enabled")
                }
                if (noFrame != null) return PreflightAutoStatus.Waiting(noFrame)
                // Through a base station continuity rides the health word,
                // which has not come yet: not heard is not "not read".
                if (relayHalfHeard(ctx)) return unheard
                // The same reading as the pyro cards, on either link, and a
                // channel that was not read is not an open one.  Only a
                // measured open is the rocket saying the step is not met, and
                // it is read from set bits alone, so a frame cut short cannot
                // invent one.  The frame is already known to be live, so the
                // link's age is not asked.
                val read = channels.map { ch ->
                    ch to pyroContinuityOf(
                        telemetry = t,
                        channel = ch,
                        isConnected = true,
                        dataStatus = TelemetryData.DataStatus.LIVE,
                        isBaseStation = ctx.isRelay,
                        telemetryAgeMs = 0,
                    )
                }
                val open = read.filter { it.second == PyroContinuity.OPEN }.map { it.first }
                val unread = read.filter { it.second != PyroContinuity.PRESENT }.map { it.first }
                when {
                    open.isNotEmpty() -> PreflightAutoStatus.Pending("Ch ${open.joinToString(", ")} open")
                    unread.isNotEmpty() ->
                        PreflightAutoStatus.Waiting("Ch ${unread.joinToString(", ")} not read")
                    // On USB power alone the hardware shows continuity on
                    // every channel, wired or not, so "present" is worth
                    // nothing without the pack.  An open one is real on
                    // either, and was said above.
                    onFlightBattery(t) -> PreflightAutoStatus.Satisfied
                    // On a frame cut short the voltage may be a key that did
                    // not fit: not heard is not "no battery".
                    t.tier1Trimmed && t.voltage == null -> unheard
                    else -> PreflightAutoStatus.Waiting(BatteryText.needsFlightBattery(t.batteryCode.type))
                }
            }
        }
    }

    /**
     * "Board settings confirmed".  In this order: what says that a board has
     * other settings than its rocket comes before what cannot look, so a
     * rocket edited here with nothing connected does not go on reading
     * "Verified" with settings no board has.
     */
    private fun settingsStatus(ctx: PreflightAutoContext): PreflightAutoStatus {
        val direct = ctx.isConnected && !ctx.isRelay
        return when {
            // A half-updated board is not confirmed, whatever was synced: its
            // two computers may not agree on a setting (#2157 GAP-U6).
            direct && ctx.firmware != null -> PreflightAutoStatus.Pending(ctx.firmware.text)
            // In step is not enough when the rocket will fly something else: a
            // flight stabilization send can be acknowledged and still not reach the flight
            // computer (GTV Blue, 2026-11-01).  Unverified does not block —
            // older out computers never say — the header carries it.
            direct && ctx.flightStabilization.isMismatch ->
                PreflightAutoStatus.Pending(ctx.flightStabilization.message.orEmpty())
            direct && lacksSettings(ctx.syncState) -> PreflightAutoStatus.Pending(ctx.syncState.text.orEmpty())
            // On every link, and with none.
            ctx.owedSettings != null -> PreflightAutoStatus.Pending(ctx.owedSettings)
            !ctx.isConnected -> PreflightAutoStatus.Waiting("Not connected")
            ctx.isRelay -> PreflightAutoStatus.CannotCheck(NEEDS_DIRECT_LINK)
            ctx.syncState == ActiveRocketSyncer.SyncState.Synced -> PreflightAutoStatus.Satisfied
            else -> PreflightAutoStatus.Waiting(ctx.syncState.text ?: SETTINGS_NOT_READ)
        }
    }

    /**
     * Whether the state says that the board lacks some of the rocket's
     * settings, or has not confirmed them.  A flight computer that is only
     * off ([ActiveRocketSyncer.SyncState.WaitingForPower] with no groups) lacks
     * none that the app knows of.
     */
    private fun lacksSettings(state: ActiveRocketSyncer.SyncState): Boolean = when (state) {
        is ActiveRocketSyncer.SyncState.WaitingForPower -> state.groups.isNotEmpty()
        is ActiveRocketSyncer.SyncState.WaitingInFlight,
        is ActiveRocketSyncer.SyncState.WaitingForDownload,
        is ActiveRocketSyncer.SyncState.Sending,
        ActiveRocketSyncer.SyncState.ConfirmingPyro,
        ActiveRocketSyncer.SyncState.AsksPyro,
        is ActiveRocketSyncer.SyncState.Failed,
        -> true
        ActiveRocketSyncer.SyncState.Idle,
        ActiveRocketSyncer.SyncState.Reading,
        is ActiveRocketSyncer.SyncState.OtherBoard,
        is ActiveRocketSyncer.SyncState.NeedsRocket,
        ActiveRocketSyncer.SyncState.Synced,
        -> false
    }

    /**
     * Whether the board runs on its flight battery, by the voltage it
     * measures: USB is about 5 V, and under 7.0 V (6.4 V for a LiFePO4 pack)
     * the board calls the pack "do not fly".  By the voltage and not by that
     * verdict, which is also "bad" for a pack that is too high.  No reading
     * is no battery.
     */
    private fun onFlightBattery(t: TelemetryData): Boolean =
        (t.voltage ?: 0f) >= t.batteryCode.type.minVolts

    /**
     * The rocket's pyro settings are not set yet (they are read from its next
     * board that has some).  Which channels it uses is then not known, and that
     * is not "none".
     */
    private fun pyroNotSet(ctx: PreflightAutoContext): Boolean =
        ctx.profile?.let { ActiveRocketSyncer.ConfigGroup.PYRO !in it.ownedGroups } ?: true

    /**
     * Why the pyro steps wait until then.  The channels may still come from the
     * board, until that has said that it has none: from then on only the person
     * can set them.
     */
    private fun pyroWait(ctx: PreflightAutoContext): String = if (ctx.pyroNotStored) PYRO_NOT_SET else PYRO_NOT_KNOWN

    // ── A run: what the app has seen, held until the operator resets ─────

    /**
     * Whether the live frame says the rocket has left the pad: the same rule
     * as LandingLog (a simulated flight does not count, nor does a frame the
     * base station is replaying from memory).  Nor one that cannot say
     * whether the flight is simulated (simUnheard).
     */
    public fun showsFlight(ctx: PreflightAutoContext): Boolean {
        if (!ctx.isConnected || !ctx.hasTelemetry) return false
        val t = ctx.telemetry
        if (t.dataStatus != TelemetryData.DataStatus.LIVE || t.simActive || simUnheard(ctx)) return false
        return inFlightState(t)
    }

    /** The frame's state or launch flag says the rocket has left the pad. */
    private fun inFlightState(t: TelemetryData): Boolean =
        t.state == "INFLIGHT" || t.state == "LANDED" || t.launchFlag

    /**
     * A frame cut short to fit the link ("tr":1) says nothing about a key
     * that did not fit: its flags read clear and its counts zero.  So on such
     * a frame a value is judged only when its own key came.  The frame as a
     * whole still counts: firmware from before "tr":2 (2026-12-17) marks
     * every trim 1, and a base station running it relays a rocket with a fix
     * that way on every frame, with all of these keys in it.
     */
    private fun flagsUnheard(t: TelemetryData): Boolean = t.tier1Trimmed && !t.flagsReceived

    /**
     * "Do not fly" is red wherever it is said ([PadVerdict]); what a step still
     * waits for is orange.
     */
    public fun isStop(kind: PreflightItemKind, ctx: PreflightAutoContext): Boolean =
        kind == PreflightItemKind.READY_TO_FLY && ctx.isConnected && frameWait(ctx) == null &&
            !relayHalfHeard(ctx) && ctx.verdict.level == StatusLevel.STOP

    /**
     * The satellite count alone says "no fix" when it came and is too low: a
     * base station sends no position at all then.  With enough satellites a
     * missing position is one that did not fit.
     */
    private fun positionUnheard(t: TelemetryData): Boolean = when {
        !t.tier1Trimmed -> false
        !t.numSatsReceived -> true
        t.numSats < MIN_SATS_FOR_FIX -> false
        else -> t.latitude == null || t.longitude == null
    }

    /**
     * "Simulated" is one of the flags, and one of the values a base station
     * has not heard yet (relayHalfHeard).  Without it a flight state is not
     * known to be a real flight.
     */
    private fun simUnheard(ctx: PreflightAutoContext): Boolean =
        flagsUnheard(ctx.telemetry) || relayHalfHeard(ctx)

    /**
     * A base station hears a rocket in two kinds of LoRa frame.  The state,
     * the launch flag and the camera ride both; logging, the satellite count,
     * "simulated" and the health word ride only the fuller one, and until the
     * first of those arrives the base station sends zeros for them (up to a
     * minute or more on the pad where airtime is limited).  A health word of
     * zero is that window: a rocket with any working sensor never sends one.
     * A zero or a clear flag in it is not the rocket's word; a set flag is.
     */
    public fun relayHalfHeard(ctx: PreflightAutoContext): Boolean =
        ctx.isRelay && ctx.telemetry.sensorHealth == 0

    /** Under a step the run holds ([PreflightAutoState.Held]), with when it was seen good. */
    public fun heldText(at: String, note: String?): String =
        if (note == null) "Verified $at" else "Held, verified $at \u00B7 $note"

    public const val SETTINGS_NOT_READ: String = "Board settings not read yet"
    public const val PYRO_NOT_KNOWN: String = "Pyro settings not known yet"
    public const val PYRO_NOT_SET: String = "Pyro channels not set. Set them in the rocket's settings."
    /** A step this link never carries (CannotCheck). */
    public const val NEEDS_DIRECT_LINK: String = "Can't be checked over a base station"
    public const val NOT_GOOD_AT_LIFTOFF: String = "Not good at liftoff"
    /** A step that came off, on a look that cannot say what is wrong now. */
    public const val NOT_GOOD_WHEN_LAST_SEEN: String = "Not good when last seen"

    /**
     * Why a base station that hears the board ID of this rocket's board is not
     * read for its auto steps ([checklistPause]).
     */
    public fun pausedSharedNumber(boardId: Int): String =
        "Auto steps are paused over the base station: two boards may be using board ID $boardId. " +
            "Connect to this rocket\u2019s board directly, or give one a different ID in My Devices."

    /**
     * Two boards in My Devices are on the board ID and the name the base
     * station relays picks neither (both have one name, or neither has it).
     */
    public fun pausedTwoBoards(boardId: Int): String =
        "The base station can\u2019t tell which of your boards with board ID $boardId this is, " +
            "so no checklist is read. Connect to the board directly, or give one a different " +
            "ID or name in My Devices."

    /**
     * For the dashboard's slot under a base station following a shared board
     * ID that two or more boards in My Devices are on: there is no one rocket
     * to show a line for.  It speaks of the missing line, not of auto steps:
     * the lists may have none, or be flown already.
     */
    public fun sharedNumberNoLine(boardId: Int): String =
        "Two boards may be using board ID $boardId, so the base station can\u2019t tell " +
            "which of your boards this is. Open the checklist from the rocket\u2019s page, " +
            "or give one a different ID in My Devices."

    /**
     * Two or more boards in My Devices are on the board ID and the base
     * station has not said which one this is: no name relayed yet on this
     * connection, or (a base station that relays hardware IDs) no beacon heard
     * since it took the board ID up or since the board on it restarted.
     */
    public fun nameNotHeard(boardId: Int): String =
        "The base station hasn\u2019t said yet which of your boards with board ID $boardId " +
            "this is, so no checklist is read. Connect to the board directly to read it now."

    /**
     * The base station says which board it hears on the board ID (its hardware
     * ID), and My Devices has no such board: another flyer's on the same
     * network and board ID, or one this phone has never connected to.
     */
    public fun boardNotInMyDevices(boardId: Int): String =
        "The base station is hearing a board with board ID $boardId that is not in My Devices, " +
            "so no checklist is read. Connect to your board directly, or give it a different " +
            "ID in My Devices."
    public const val NOT_SEEN_BEFORE_LIFTOFF: String = "Not seen good before liftoff"
    public const val STILL_REPORTS_LAST_FLIGHT: String = "The rocket still reports its last flight"

    /**
     * How one auto step stands in the run; null for manual steps and headings.
     *
     * On the pad a step is live, and a tick the run holds stays unless the
     * rocket itself says otherwise, or one of its boards is yet to be sent a
     * setting: no link, or nothing read yet, is not evidence against it.  From
     * liftoff the list stands as recorded, so a camera that stops at landing,
     * or a link lost on the walk out, takes nothing off.
     */
    public fun autoState(
        item: PreflightItem,
        ctx: PreflightAutoContext,
        config: PreflightRocketConfig?,
    ): PreflightAutoState? {
        val live = autoStatus(item.kind, ctx) ?: return null
        val key = item.id.toString().uppercase()
        val goodSince = config?.verified?.get(key)
        val wasGood = config?.lapsed?.get(key)
        val doesNotApply = config?.notApplicable?.get(key)

        val frozen = config?.launchedAtMs != null
        if (frozen || showsFlight(ctx)) {
            if (goodSince != null) return PreflightAutoState.Held(goodSince, null)
            if (wasGood != null) return PreflightAutoState.Lapsed(wasGood, NOT_GOOD_AT_LIFTOFF)
            if (doesNotApply != null) return PreflightAutoState.NotApplicable(doesNotApply)
            // A frozen run reads its record alone, so a row cannot change
            // with the link.  One reset with the rocket still on the ground
            // from its flight is new: what does not apply still does not, and
            // the rest waits, since that rocket has nothing to say about a pad.
            if (frozen) return PreflightAutoState.Pending(NOT_SEEN_BEFORE_LIFTOFF)
            return when (live) {
                is PreflightAutoStatus.NotApplicable -> PreflightAutoState.NotApplicable(live.reason)
                is PreflightAutoStatus.CannotCheck -> PreflightAutoState.NotApplicable(live.reason)
                else -> PreflightAutoState.Pending(STILL_REPORTS_LAST_FLIGHT)
            }
        }

        return when (live) {
            is PreflightAutoStatus.Satisfied -> PreflightAutoState.Good(goodSince)
            // The rocket's own setup says the step does not apply.  That
            // beats a lapse: a camera taken off the rocket after it stopped
            // recording no longer blocks the list (observe drops the lapse).
            is PreflightAutoStatus.NotApplicable ->
                if (goodSince != null) PreflightAutoState.Held(goodSince, live.reason)
                else PreflightAutoState.NotApplicable(live.reason)
            // Verified over the direct link, now heard through a base station
            // that cannot check it: the tick stands, and so does a lapse.
            is PreflightAutoStatus.CannotCheck -> when {
                goodSince != null -> PreflightAutoState.Held(goodSince, live.reason)
                wasGood != null -> PreflightAutoState.Lapsed(wasGood, NOT_GOOD_WHEN_LAST_SEEN)
                else -> PreflightAutoState.NotApplicable(live.reason)
            }
            is PreflightAutoStatus.Waiting -> when {
                goodSince != null -> PreflightAutoState.Held(goodSince, live.reason)
                wasGood != null -> PreflightAutoState.Lapsed(wasGood, NOT_GOOD_WHEN_LAST_SEEN)
                // Seen not to apply the last time it could be judged: it still
                // counts, unless this wait itself says it applies now.
                doesNotApply != null && !waitingMeansItApplies(item.kind, ctx) ->
                    PreflightAutoState.NotApplicable(doesNotApply)
                else -> PreflightAutoState.Pending(live.reason)
            }
            // goodSince here is the frame before record() moves it to lapsed.
            is PreflightAutoStatus.Pending -> (goodSince ?: wasGood)
                ?.let { PreflightAutoState.Lapsed(it, live.reason) }
                ?: PreflightAutoState.Pending(live.reason)
        }
    }

    /**
     * Why the frame in hand is not the rocket's word about a pad, or null
     * when it is ([autoStatus] says which frames are not).
     */
    private fun frameWait(ctx: PreflightAutoContext): String? {
        val t = ctx.telemetry
        return when {
            !ctx.hasTelemetry -> "Waiting for telemetry"
            !ctx.isRelay && t.state == "OFF" -> "Rocket power is off"
            t.dataStatus != TelemetryData.DataStatus.LIVE -> "Waiting for telemetry"
            t.tier1Trimmed && !t.stateReceived -> "Waiting for telemetry"
            inFlightState(t) && simUnheard(ctx) -> "Waiting for telemetry"
            else -> null
        }
    }

    /**
     * Whether this look may put a tick into the run: only with a live frame
     * in hand that is the rocket's word about a pad, or that says its power
     * is off.  The steps read from the frame wait without one anyway.
     * "Board settings confirmed" and, on a direct link, "LoRa region set"
     * are read from the settings exchange, which answers before the first
     * frame and whatever state the rocket is in.  Written down then, a run
     * reset beside a landed rocket would hold a tick by the time its LANDED
     * frame came, and that frame would freeze the new run.  They show their
     * live answer meanwhile and are written down with the next such frame,
     * so every tick the run holds was put there with the rocket known not to
     * be flying.
     *
     * Taking a tick off needs no such frame.  It can only happen to a tick
     * the run already holds, so it adds no sighting of the pad, and a failed
     * settings send that waited for a frame was lost if the link dropped
     * first: the row went back to "Verified".
     *
     * Putting one back does need the frame, like any tick.  A step that was
     * off at liftoff reads good again on the reconnect beside the landed
     * rocket (the settings exchange answers first), and put back then, the
     * LANDED frame that follows would freeze the list with it "Verified".
     * So a send put right while no frame is in hand shows good at once and
     * is written with the next pad frame; if the link drops first the row
     * reads "Not good when last seen" until the rocket is read again.
     */
    private fun mayRecord(ctx: PreflightAutoContext): Boolean {
        val t = ctx.telemetry
        if (!ctx.hasTelemetry || t.dataStatus != TelemetryData.DataStatus.LIVE) return false
        if (!ctx.isRelay && t.state == "OFF") return true
        return frameWait(ctx) == null
    }

    /**
     * Whether a Waiting status says the step applies and this link can check
     * it.  With a link up it does: autoStatus answers "does not apply" and
     * "this link cannot check it" before any wait.  So a record that the step
     * did not apply is out of date (a pyro channel enabled since, a direct
     * link where there was a base station), and observe drops it.  Two waits
     * are the exception, since they come first: the LoRa region's, while the
     * board's settings are still being read, and that of the pyro steps, while
     * the rocket's pyro settings are not set.
     */
    private fun waitingMeansItApplies(kind: PreflightItemKind, ctx: PreflightAutoContext): Boolean =
        ctx.isConnected && when (kind) {
            PreflightItemKind.LORA_REGION -> false
            PreflightItemKind.PYRO_CONTINUITY -> !pyroNotSet(ctx)
            else -> true
        }

    /**
     * What this look at the live rocket adds to the run's record: auto steps
     * newly good, ones held good that are now found not met, ones that do
     * not apply, and liftoff.  Empty once the run is frozen, and most of
     * the time before.
     *
     * With no link there is one thing it can add: that a held tick is off,
     * because a board still has to be sent something
     * ([PreflightAutoContext.owedSettings]).
     */
    public fun observe(
        items: List<PreflightItem>,
        config: PreflightRocketConfig?,
        ctx: PreflightAutoContext,
    ): PreflightObservation {
        if (config?.launchedAtMs != null) return PreflightObservation()
        if (showsFlight(ctx)) {
            // Only a run that saw this rocket on the pad has a liftoff to
            // record.  One reset while the rocket still says LANDED has none,
            // and freezing it would lock the next flight's list.  A tick, or
            // one that came off, is such a sighting (mayRecord).  A step that
            // does not apply is not: it is known from the rocket's settings
            // alone.
            val sawThePad = config != null &&
                (config.verified.isNotEmpty() || config.lapsed.isNotEmpty())
            return PreflightObservation(launched = sawThePad)
        }
        val recording = mayRecord(ctx)
        val verified = ArrayList<UUID>()
        val lapsed = ArrayList<UUID>()
        val notApplicable = LinkedHashMap<UUID, String>()
        val applicable = ArrayList<UUID>()
        for (item in items) {
            val live = autoStatus(item.kind, ctx) ?: continue
            val key = item.id.toString().uppercase()
            val held = config?.verified?.containsKey(key) == true
            val hasLapsed = config?.lapsed?.containsKey(key) == true
            val doesNotApply = config?.notApplicable?.get(key)
            when (live) {
                is PreflightAutoStatus.Satisfied -> if (!held && recording) verified += item.id
                is PreflightAutoStatus.Pending ->
                    if (held) lapsed += item.id
                    else if (doesNotApply != null && ctx.isConnected) applicable += item.id
                is PreflightAutoStatus.NotApplicable ->
                    if (!held && doesNotApply != live.reason) notApplicable[item.id] = live.reason
                is PreflightAutoStatus.CannotCheck ->
                    if (!held && !hasLapsed && doesNotApply != live.reason) {
                        notApplicable[item.id] = live.reason
                    }
                is PreflightAutoStatus.Waiting ->
                    if (doesNotApply != null && waitingMeansItApplies(item.kind, ctx)) {
                        applicable += item.id
                    }
            }
        }
        return PreflightObservation(
            verified = verified,
            lapsed = lapsed,
            notApplicable = notApplicable,
            applicable = applicable,
        )
    }

    /**
     * The checklist split at its headings, in run order.  Steps above the
     * first heading come first, under no heading.
     */
    public fun sections(items: List<PreflightItem>): List<PreflightSection> {
        val out = ArrayList<PreflightSection>()
        var heading: PreflightItem? = null
        var steps = ArrayList<PreflightItem>()
        for (item in items) {
            if (item.kind.isHeading) {
                if (heading != null || steps.isNotEmpty()) out += PreflightSection(heading, steps)
                heading = item
                steps = ArrayList()
            } else {
                steps += item
            }
        }
        if (heading != null || steps.isNotEmpty()) out += PreflightSection(heading, steps)
        return out
    }

    /**
     * Rollup: manual steps count when checked, auto steps when good, held or
     * N/A ([autoState]).  Headings are not steps.  An empty list is never
     * "complete" — no checklist, no badge.
     */
    public fun progress(
        items: List<PreflightItem>,
        config: PreflightRocketConfig?,
        ctx: PreflightAutoContext,
    ): PreflightProgress {
        var done = 0
        var total = 0
        for (item in items) {
            if (item.kind.isHeading) continue
            total++
            val state = autoState(item, ctx, config)
            if (state != null) {
                if (state.countsAsDone) done++
            } else if (config?.isChecked(item.id) == true) {
                done++
            }
        }
        return PreflightProgress(done = done, total = total)
    }

    /** Pyro channels (1–4) enabled in the rocket's settings. */
    public fun enabledPyroChannels(p: RocketProfile): List<Int> = buildList {
        if (p.pyro1Enabled) add(1)
        if (p.pyro2Enabled) add(2)
        if (p.pyro3Enabled) add(3)
        if (p.pyro4Enabled) add(4)
    }

    /** `PyroTriggerMode` — 0 = time after apogee, 1 = altitude on descent
     *  (2 and 3, time after launch / burnout, are ascent events). */
    private const val TRIGGER_ALTITUDE_ON_DESCENT = 1

    private fun triggerModeOf(p: RocketProfile, channel: Int): Int = when (channel) {
        1 -> p.pyro1TriggerMode
        2 -> p.pyro2TriggerMode
        3 -> p.pyro3TriggerMode
        else -> p.pyro4TriggerMode
    }

    /**
     * #878: one line when every enabled deployment channel fires on ALTITUDE.
     *
     * After #877 the main-deploy trigger declines to fire when BOTH altitude
     * sources are gone (a dead barometer AND unusable GNSS) — deliberately: a
     * main released at an unknown altitude is a range-safety problem. That
     * leaves a residual no-deploy, and a rocket that never releases its main
     * descends on drogue at 20-30 m/s. Firmware cannot close it — with no
     * altitude it has nothing honest to fire on — so the mitigation is to say
     * so while the operator can still add a channel.
     *
     * A TIME_AFTER_APOGEE channel alongside it clears the advisory: that path
     * never touches the barometer, and apogee detection is a baro-independent
     * quorum (#257). Advisory only — never a block (the quiet-advisory rule).
     * Null when no channel is enabled: "no deployment configured" is a
     * different statement, and the pyro checklist items already say it.
     *
     * An ascent channel (time after launch / burnout: staging, air start) is
     * not a deployment: it fires before apogee or not at all, so it neither
     * clears the advisory nor counts as a deployment channel.
     */
    public fun deploymentRedundancyAdvisory(p: RocketProfile?): String? {
        val profile = p ?: return null
        val channels = enabledPyroChannels(profile)
            .filterNot { PyroTriggerRule.isAscent(triggerModeOf(profile, it)) }
        if (channels.isEmpty()) return null
        if (channels.any { triggerModeOf(profile, it) != TRIGGER_ALTITUDE_ON_DESCENT }) return null
        return "Every enabled deployment channel fires on altitude. If the barometer and GNSS are both lost the rocket has no way to release its main — add a time-after-apogee channel so one failure is not the whole recovery."
    }
}

/**
 * iOS-schema-identical JSON codec.  Decode-with-defaults for every field
 * (a missing key never fails the file) with the RocketProfileCodec date
 * convention: Apple-epoch seconds as Double, uppercase UUID strings.
 */
public object PreflightCodec {

    private const val APPLE_EPOCH_OFFSET_S = 978307200.0  // 2001-01-01T00:00:00Z

    private fun appleDate(ms: Long): JsonPrimitive =
        JsonPrimitive(ms / 1000.0 - APPLE_EPOCH_OFFSET_S)

    /**
     * Rounded, not truncated: a millisecond written as Apple-epoch seconds
     * comes back a hair under itself as often as not, and truncating took a
     * millisecond off the timestamp on every load.
     */
    private fun appleMs(seconds: Double): Long =
        Math.round((seconds + APPLE_EPOCH_OFFSET_S) * 1000.0)

    private fun JsonObject.dateMs(key: String, default: Long): Long =
        (this[key] as? JsonPrimitive)?.doubleOrNull?.let(::appleMs) ?: default

    private fun JsonObject.str(k: String) =
        (this[k] as? JsonPrimitive)?.takeIf { it.isString }?.content

    private fun JsonObject.uuid(k: String): UUID? =
        str(k)?.let { runCatching { UUID.fromString(it) }.getOrNull() }

    private fun uuidJson(id: UUID) = JsonPrimitive(id.toString().uppercase())

    // ── Items ────────────────────────────────────────────────────────────

    private fun encodeItem(item: PreflightItem): JsonObject = buildJsonObject {
        put("id", uuidJson(item.id))
        put("title", JsonPrimitive(item.title))
        put("detail", JsonPrimitive(item.detail))
        put("kind", JsonPrimitive(item.kind.wire))
    }

    /**
     * #1090: a malformed id DROPS the item rather than substituting a fresh
     * UUID. A repaired item has an identity nothing else in the file refers
     * to, so its `checked` timestamp and its place in `orderedIds` are both
     * lost anyway — it comes back as an unchecked step at the end of the list,
     * which reads as corruption rather than recovery. iOS drops it too.
     */
    private fun decodeItem(el: JsonObject): PreflightItem? {
        val id = el.uuid("id") ?: return null
        if (el.str("kind") in PreflightItemKind.RETIRED) return null
        val kind = PreflightItemKind.fromWire(el.str("kind"))
        val title = el.str("title") ?: ""
        val detail = el.str("detail") ?: ""
        // An auto step with an older app's own words gets today's.  What a
        // person typed stays.
        return PreflightItem(
            id = id,
            title = if (title in kind.olderTitles) kind.defaultTitle else title,
            detail = if (detail in kind.olderDetails) kind.defaultDetail else detail,
            kind = kind,
        )
    }

    private fun decodeItems(el: JsonArray?): List<PreflightItem> =
        el?.mapNotNull { (it as? JsonObject)?.let(::decodeItem) }.orEmpty()

    private fun decodeUuidList(el: JsonArray?): List<UUID> =
        el?.mapNotNull { item ->
            (item as? JsonPrimitive)?.takeIf { it.isString }?.content
                ?.let { runCatching { UUID.fromString(it) }.getOrNull() }
        }.orEmpty()

    // ── Master ───────────────────────────────────────────────────────────

    public fun encodeMaster(master: PreflightMaster): String = buildJsonObject {
        put("items", buildJsonArray { master.items.forEach { add(encodeItem(it)) } })
        put("updatedAt", appleDate(master.updatedAtMs))
        put("stepMenuMigrated", JsonPrimitive(master.stepMenuMigrated))
    }.toString()

    /** Returns null only on unparseable JSON. */
    public fun decodeMaster(text: String, nowMs: Long): PreflightMaster? {
        val o = runCatching { Json.parseToJsonElement(text).jsonObject }.getOrNull() ?: return null
        return PreflightMaster(
            items = decodeItems(o["items"] as? JsonArray),
            updatedAtMs = o.dateMs("updatedAt", nowMs),
            // Absent or not a bool: false (the migration has not run).
            stepMenuMigrated = (o["stepMenuMigrated"] as? JsonPrimitive)?.booleanOrNull ?: false,
        )
    }

    /**
     * The steps in a saved Step Menu that this app no longer has
     * ([PreflightItemKind.RETIRED]).  Decoding drops them; the store then
     * takes what they left off every checklist (`PreflightStore.load`).
     */
    internal fun retiredStepIds(text: String): List<UUID> {
        val o = runCatching { Json.parseToJsonElement(text).jsonObject }.getOrNull() ?: return emptyList()
        return (o["items"] as? JsonArray)?.mapNotNull { el ->
            (el as? JsonObject)?.takeIf { it.str("kind") in PreflightItemKind.RETIRED }?.uuid("id")
        }.orEmpty()
    }

    // ── Per-rocket config ────────────────────────────────────────────────

    public fun encodeConfig(config: PreflightRocketConfig): String = buildJsonObject {
        put("profileId", uuidJson(config.profileId))
        // Omitted when null (the rocket's own list), as iOS Codable omits a nil.
        config.unitId?.let { put("unitID", JsonPrimitive(it)) }
        // Omitted when null (nothing assigned), as iOS Codable omits a nil.
        config.assignedIds?.let { ids ->
            put("assignedIds", buildJsonArray { ids.forEach { add(uuidJson(it)) } })
        }
        put(
            "disabledMasterIds",
            buildJsonArray { config.disabledMasterIds.forEach { add(uuidJson(it)) } },
        )
        put("extraItems", buildJsonArray { config.extraItems.forEach { add(encodeItem(it)) } })
        put(
            "orderedIds",
            buildJsonArray { config.orderedIds.forEach { add(uuidJson(it)) } },
        )
        put("checked", dateMap(config.checked))
        put("verified", dateMap(config.verified))
        put("lapsed", dateMap(config.lapsed))
        put(
            "notApplicable",
            buildJsonObject { config.notApplicable.forEach { (k, why) -> put(k, JsonPrimitive(why)) } },
        )
        // Omitted when null (not flown), as iOS Codable omits a nil.
        config.launchedAtMs?.let { put("launchedAt", appleDate(it)) }
        put("updatedAt", appleDate(config.updatedAtMs))
    }.toString()

    private fun dateMap(map: Map<String, Long>): JsonObject =
        buildJsonObject { map.forEach { (k, ms) -> put(k, appleDate(ms)) } }

    /** A wrong-typed value for the whole key yields an empty map, never a failure. */
    private fun JsonObject.dateMapMs(key: String, nowMs: Long): Map<String, Long> =
        (this[key] as? JsonObject)?.let { obj ->
            obj.keys.associateWith { k -> obj.dateMs(k, nowMs) }
        }.orEmpty()

    /**
     * Step id to reason.  An entry that is not a string is skipped (the next
     * look at the rocket records it again); a wrong-typed value for the whole
     * key yields an empty map, never a failure.
     */
    private fun JsonObject.reasonMap(key: String): Map<String, String> =
        (this[key] as? JsonObject)?.let { obj ->
            buildMap { obj.keys.forEach { k -> obj.str(k)?.let { put(k, it) } } }
        }.orEmpty()

    /** Null when absent or not a number: the run has not flown. */
    private fun JsonObject.dateMsOrNull(key: String): Long? =
        (this[key] as? JsonPrimitive)?.doubleOrNull?.let(::appleMs)

    /** Returns null on unparseable JSON or a missing `profileId` (iOS parity). */
    public fun decodeConfig(text: String, nowMs: Long): PreflightRocketConfig? {
        val o = runCatching { Json.parseToJsonElement(text).jsonObject }.getOrNull() ?: return null
        val profileId = o.uuid("profileId") ?: return null
        return PreflightRocketConfig(
            profileId = profileId,
            // A list from before each board had its own names none.
            unitId = o.str("unitID")?.ifEmpty { null },
            // Absent (or not an array) = nothing assigned; present decodes
            // leniently per element like the other id lists.
            assignedIds = (o["assignedIds"] as? JsonArray)?.let(::decodeUuidList),
            disabledMasterIds = decodeUuidList(o["disabledMasterIds"] as? JsonArray),
            extraItems = decodeItems(o["extraItems"] as? JsonArray),
            orderedIds = decodeUuidList(o["orderedIds"] as? JsonArray),
            checked = o.dateMapMs("checked", nowMs),
            // A file from before the run kept the auto steps has none of
            // these: nothing recorded, not flown.
            verified = o.dateMapMs("verified", nowMs),
            lapsed = o.dateMapMs("lapsed", nowMs),
            notApplicable = o.reasonMap("notApplicable"),
            launchedAtMs = o.dateMsOrNull("launchedAt"),
            updatedAtMs = o.dateMs("updatedAt", nowMs),
        )
    }
}
