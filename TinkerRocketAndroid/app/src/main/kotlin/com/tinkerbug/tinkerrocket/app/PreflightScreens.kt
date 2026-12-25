package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.filled.Notes
import androidx.compose.material.icons.filled.AddCircle
import androidx.compose.material.icons.filled.Bolt
import androidx.compose.material.icons.filled.CheckCircle
import androidx.compose.material.icons.filled.Delete
import androidx.compose.material.icons.filled.RadioButtonUnchecked
import androidx.compose.material.icons.filled.RemoveCircleOutline
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material.icons.outlined.Circle
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Card
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.SideEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.semantics.heading
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextDecoration
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.ChecklistId
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FlownRocket
import com.tinkerbug.tinkerrocket.session.FlightStabilizationStateCheck
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.PreflightAutoContext
import com.tinkerbug.tinkerrocket.session.PreflightAutoState
import com.tinkerbug.tinkerrocket.session.PreflightChecklist
import com.tinkerbug.tinkerrocket.session.PreflightItem
import com.tinkerbug.tinkerrocket.session.PreflightItemKind
import com.tinkerbug.tinkerrocket.session.PreflightMaster
import com.tinkerbug.tinkerrocket.session.PreflightObservation
import com.tinkerbug.tinkerrocket.session.PreflightRocketConfig
import com.tinkerbug.tinkerrocket.session.PreflightStore
import com.tinkerbug.tinkerrocket.session.Rocket
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.checklistCannotTell
import com.tinkerbug.tinkerrocket.session.checklistPause
import com.tinkerbug.tinkerrocket.session.flownRocket
import com.tinkerbug.tinkerrocket.session.focusIdShared
import com.tinkerbug.tinkerrocket.session.preflightFrame
import com.tinkerbug.tinkerrocket.session.rocketNamed
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.launch
import java.time.Instant
import java.time.ZoneId
import java.time.format.DateTimeFormatter
import java.util.Locale
import java.util.UUID

/**
 * Pre-flight checklist screens — ports of iOS PreflightMasterView and
 * PreflightChecklistView plus the dashboard advisory line.
 *
 * The front page's Preflight Checklist page holds the STEP MENU (every step
 * and heading a rocket can use; stored as the "master") and the rockets.  A
 * rocket's checklist is ONE screen: tick it through on the flight line, and
 * Edit turns the same list into its editor (add from the menu or make new
 * steps, drag to reorder, take steps off, copy another rocket's list).  It
 * opens from the rocket's page, the Preflight Checklist page and the
 * dashboard, with or without a board connected.
 *
 * Nothing but Reset clears a run: auto steps seen good stay ticked, with
 * their time, until the rocket itself reports one bad on the pad or one of
 * its boards is yet to be sent a setting (docs/plans/rockets-and-devices.md,
 * "a checklist's run").
 *
 * All store MUTATORS hop to the fleet dispatcher (single-writer contract,
 * same as RocketProfileStore usage in SettingsScreen).
 */

// ── Step Menu (front page → Preflight Checklist) ────────────────────────

@Composable
fun PreflightMasterScreen(
    preflight: PreflightStore,
    profiles: RocketProfileStore,
    fleetScope: CoroutineScope,
    onBack: () -> Unit,
    links: PreflightLinks = PreflightLinks.None,
    syncer: ActiveRocketSyncer? = null,
) {
    val master by preflight.master.collectAsState()
    val configs by preflight.configs.collectAsState()
    // Checklists are keyed by rocket id (docs/plans/rockets-and-devices.md).
    val rocketList by profiles.rockets.collectAsState()

    // A rocket's checklist is an internal sub-screen (the SavedFlights →
    // FlightChartScreen pattern) so this page stays one entry point.  It
    // reads the rocket's link when one is connected, like every way in.
    var openRocket by remember { mutableStateOf<UUID?>(null) }
    openRocket?.let { id ->
        PreflightChecklistScreen(
            rocketId = id,
            links = links,
            preflight = preflight,
            profiles = profiles,
            syncer = syncer,
            fleetScope = fleetScope,
            onBack = { openRocket = null },
        )
        return
    }

    var editing by remember { mutableStateOf<PreflightItem?>(null) }
    var removing by remember { mutableStateOf<PreflightItem?>(null) }
    BackHandler(onBack = onBack)

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text("Preflight Checklist", style = MaterialTheme.typography.titleMedium)
        }

        Card(Modifier.fillMaxWidth()) {
            Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                Text("Step Menu", style = MaterialTheme.typography.titleMedium)
                Text(
                    "Steps available for use on any checklist. Add and reorganize steps " +
                        "here for inclusion on rocket specific checklists. Steps marked " +
                        "“auto” are verified by the app. A heading groups the steps under it.",
                    style = MaterialTheme.typography.bodySmall,
                )
                if (master.items.isEmpty()) {
                    Text(
                        "No steps yet. Add what you must not forget at the pad: wadding, " +
                            "motor retention, igniter…",
                        style = MaterialTheme.typography.bodySmall,
                        modifier = Modifier.padding(top = 8.dp),
                    )
                }
                // Hold a step and drag it to reorder.  Id-addressed moves: the
                // drop executes later on the fleet thread, where a captured
                // index could point at a different row — the store resolves
                // the id then.
                ReorderableColumn(
                    items = master.items,
                    key = { it.id },
                    onMove = { item, from, to ->
                        fleetScope.launch { preflight.moveMasterItem(item.id, to - from) }
                    },
                ) { item, _, _ ->
                    PreflightEditRow(
                        item = item,
                        onClick = { editing = item },
                        onRemove = { removing = item },
                    )
                }
                // The same auto condition twice verifies nothing new: each
                // auto kind once in the menu.
                PreflightAddMenu(
                    label = "+ Add step",
                    usedAutoKinds = master.autoKinds(),
                    hideUsed = false,
                    onCustom = { editing = PreflightItem(title = "") },
                    onHeading = { editing = PreflightItem.heading("") },
                    onAuto = { kind ->
                        fleetScope.launch { preflight.addMasterItem(PreflightItem.auto(kind)) }
                    },
                )
            }
        }

        Card(Modifier.fillMaxWidth()) {
            Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                Text("Rockets", style = MaterialTheme.typography.titleMedium)
                Text(
                    "Each rocket’s checklist: tick it through, or tap Edit to assign and " +
                        "order its steps.",
                    style = MaterialTheme.typography.bodySmall,
                )
                if (rocketList.isEmpty()) {
                    Text(
                        "Add a rocket first, from Rockets on the front page.",
                        style = MaterialTheme.typography.bodySmall,
                        modifier = Modifier.padding(top = 8.dp),
                    )
                }
                rocketList.forEach { rocket ->
                    // Headings are not steps.
                    val count = PreflightChecklist
                        .effectiveItems(master, configs[ChecklistId(rocket.id)])
                        .count { !it.kind.isHeading }
                    Row(
                        Modifier
                            .fillMaxWidth()
                            .clickable { openRocket = rocket.id }
                            .padding(vertical = 10.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text(rocket.name, Modifier.weight(1f))
                        Text(
                            if (count == 1) "1 step" else "$count steps",
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                }
            }
        }
    }

    editing?.let { item ->
        val isNew = master.items.none { it.id == item.id }
        PreflightItemDialog(
            item = item,
            isNew = isNew,
            onDismiss = { editing = null },
            onConfirm = { edited ->
                editing = null
                fleetScope.launch {
                    if (isNew) {
                        preflight.addMasterItem(edited)
                    } else {
                        preflight.updateMasterItem(edited.id) { edited }
                    }
                }
            },
        )
    }

    removing?.let { item ->
        AlertDialog(
            onDismissRequest = { removing = null },
            title = { Text("Remove from the Step Menu?") },
            text = {
                Text("“${item.displayTitle()}” leaves every rocket's checklist too.")
            },
            confirmButton = {
                TextButton(onClick = {
                    removing = null
                    fleetScope.launch { preflight.deleteMasterItem(item.id) }
                }) { Text("Remove", color = MaterialTheme.colorScheme.error) }
            },
            dismissButton = {
                TextButton(onClick = { removing = null }) { Text("Cancel") }
            },
        )
    }
}

// ── A rocket's checklist: tick it through, or Edit it ───────────────────

/**
 * [rocketId]'s checklist.  The auto steps read the one connected link that
 * speaks for this rocket ([rememberLinkFlying]), whichever screen it was
 * opened from.  With none, the list shows what the run already holds and the
 * manual steps still tick: the prep-table steps are done before the rocket
 * is ever powered.
 */
@Composable
fun PreflightChecklistScreen(
    rocketId: UUID,
    links: PreflightLinks,
    preflight: PreflightStore,
    profiles: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    fleetScope: CoroutineScope,
    onBack: () -> Unit,
) {
    val master by preflight.master.collectAsState()
    val configs by preflight.configs.collectAsState()
    val rocketList by profiles.rockets.collectAsState()
    val ctx = preflightReading(rocketId, profiles, links, syncer)
    // A context that is connected came through a link: nothing is paused.
    val pause = rememberChecklistPause(rocketId, profiles, links).takeIf { !ctx.isConnected }
    val name = rocketList.firstOrNull { it.id == rocketId }?.name ?: "Rocket"
    val config = configs[ChecklistId(rocketId)]
    // Exactly what the run walks, so the order edited here is the order
    // flown.  The store materializes the rocket's list on its first edit.
    val items = PreflightChecklist.effectiveItems(master, config)
    PreflightRunRecorder(
        PreflightChecklist.observe(items, config, ctx), rocketId, preflight, fleetScope,
    )

    var editing by remember { mutableStateOf(false) }
    // The step in the dialog; one not yet in the Step Menu is being made.
    var editingItem by remember { mutableStateOf<PreflightItem?>(null) }
    var confirmReset by remember { mutableStateOf(false) }
    // The rocket whose checklist is waiting on the replace confirmation.
    var copySource by remember { mutableStateOf<Rocket?>(null) }
    // Back leaves the editor first, then the screen.
    val back = { if (editing) editing = false else onBack() }
    BackHandler(onBack = back)

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).navigationBarsPadding().padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        SideBySide {
            Row(verticalAlignment = Alignment.CenterVertically) {
                TextButton(onClick = back) { Text("← Back") }
                Text(
                    if (editing) "Edit checklist" else "Preflight",
                    style = MaterialTheme.typography.titleMedium,
                )
            }
            Row {
                if (!editing) {
                    TextButton(
                        onClick = { confirmReset = true },
                        enabled = config?.hasRunState == true,
                    ) { Text("Reset") }
                }
                TextButton(onClick = { editing = !editing }) {
                    Text(if (editing) "Done" else "Edit")
                }
            }
        }

        if (editing) {
            PreflightEditBody(
                rocketId = rocketId,
                name = name,
                items = items,
                master = master,
                unassigned = PreflightChecklist.unassignedItems(master, config),
                // Only a rocket with a list has one to give.
                others = rocketList.filter {
                    it.id != rocketId &&
                        PreflightChecklist.effectiveItems(master, configs[ChecklistId(it.id)]).isNotEmpty()
                },
                preflight = preflight,
                fleetScope = fleetScope,
                onEditItem = { editingItem = it },
                onCopy = { other ->
                    // Nothing to lose on an empty list: no need to ask.
                    if (items.isEmpty()) {
                        fleetScope.launch { preflight.copyChecklist(other.id, rocketId) }
                    } else {
                        copySource = other
                    }
                },
            )
        } else {
            PreflightRunBody(
                name = name,
                items = items,
                config = config,
                ctx = ctx,
                // The rocket's settings, when a link speaks for it.
                profile = ctx.profile,
                pause = pause,
                onToggle = { item, checked ->
                    fleetScope.launch { preflight.setChecked(item.id, checked, rocketId) }
                },
                onAddSteps = { editing = true },
            )
        }
    }

    editingItem?.let { item ->
        val isNew = master.items.none { it.id == item.id }
        PreflightItemDialog(
            item = item,
            isNew = isNew,
            onDismiss = { editingItem = null },
            onConfirm = { edited ->
                editingItem = null
                fleetScope.launch {
                    if (isNew) {
                        preflight.addStep(edited, rocketId)
                    } else {
                        preflight.updateMasterItem(edited.id) { edited }
                    }
                }
            },
        )
    }

    if (confirmReset) {
        AlertDialog(
            onDismissRequest = { confirmReset = false },
            title = { Text("Reset $name’s checklist?") },
            text = {
                Text(
                    "Starts a new flight: every tick comes off, the ones you made and the " +
                        "ones the app verified. Nothing else resets this list.",
                )
            },
            confirmButton = {
                TextButton(onClick = {
                    confirmReset = false
                    fleetScope.launch { preflight.resetRun(rocketId) }
                }) { Text("Untick every step", color = MaterialTheme.colorScheme.error) }
            },
            dismissButton = {
                TextButton(onClick = { confirmReset = false }) { Text("Cancel") }
            },
        )
    }

    copySource?.let { source ->
        AlertDialog(
            onDismissRequest = { copySource = null },
            title = { Text("Replace this checklist?") },
            text = {
                Text("$name’s steps and order become the same as ${source.name}’s.")
            },
            confirmButton = {
                TextButton(onClick = {
                    copySource = null
                    fleetScope.launch { preflight.copyChecklist(source.id, rocketId) }
                }) {
                    Text(
                        "Copy ${source.name}’s checklist",
                        color = MaterialTheme.colorScheme.error,
                    )
                }
            },
            dismissButton = {
                TextButton(onClick = { copySource = null }) { Text("Cancel") }
            },
        )
    }
}

/**
 * The checklist of the rocket [session] names ([rocketNamed]), as the
 * dashboard's "preflight" tool: the section's own rocket, never "the active
 * rocket".
 *
 * The rocket is fixed once the screen has one: a base station that moves on
 * to another rocket must not turn the list under the operator's thumb into
 * that rocket's.
 */
@Composable
fun PreflightActiveChecklistScreen(
    session: DeviceSession,
    links: PreflightLinks,
    preflight: PreflightStore,
    profiles: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    fleetScope: CoroutineScope,
    onBack: () -> Unit,
) {
    // The rocket the link names.  On a shared board ID that is still its
    // rocket while one of the person's boards is on the ID: the list is there
    // to tick by hand, and says why its auto steps are paused.
    val now = rememberFlownRocket(session, profiles, links, named = true)?.rocketId
    var opened by remember { mutableStateOf<UUID?>(null) }
    val rocketId = opened ?: now
    if (rocketId != null) {
        SideEffect { opened = rocketId }
        key(rocketId) {
            PreflightChecklistScreen(
                rocketId = rocketId,
                links = links,
                preflight = preflight,
                profiles = profiles,
                syncer = syncer,
                fleetScope = fleetScope,
                onBack = onBack,
            )
        }
        return
    }

    BackHandler(onBack = onBack)
    Column(
        Modifier.fillMaxSize().padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text("Preflight", style = MaterialTheme.typography.titleMedium)
        }
        Text(
            "No rocket here yet. Connect a board that is in a rocket, or follow one through " +
                "the base station, to run its checklist.",
            style = MaterialTheme.typography.bodyMedium,
            modifier = Modifier.padding(top = 16.dp),
        )
    }
}

/** The checklist as it is run: progress, then the steps under their headings. */
@Composable
private fun PreflightRunBody(
    name: String,
    items: List<PreflightItem>,
    config: PreflightRocketConfig?,
    ctx: PreflightAutoContext,
    profile: RocketProfile?,
    /** Why the auto steps are not being read through a connected base station. */
    pause: String?,
    onToggle: (PreflightItem, Boolean) -> Unit,
    onAddSteps: () -> Unit,
) {
    val tr = TrTheme.colors
    val clock = rememberPreflightClock()
    val progress = PreflightChecklist.progress(items, config, ctx)

    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Column(Modifier.weight(1f)) {
                    Text(name, style = MaterialTheme.typography.titleMedium)
                    Text(
                        when {
                            progress.total == 0 -> "No steps yet"
                            progress.isComplete -> "All ${progress.total} steps complete"
                            else -> "${progress.done} of ${progress.total} steps done"
                        },
                        style = MaterialTheme.typography.bodySmall,
                        color = if (progress.isComplete) tr.statusOk
                        else MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
                if (progress.isComplete) {
                    // Decorative, and #1442 was wrong to label it too. It
                    // claimed the tick "carries no text" -- but the line
                    // directly above already reads "All N steps complete",
                    // and only ever says that when this tick is shown. The
                    // label made TalkBack say "complete" twice in a row.
                    Icon(Icons.Filled.CheckCircle, null, tint = tr.statusOk)
                }
            }
            LinearProgressIndicator(
                progress = {
                    if (progress.total == 0) 0f
                    else progress.done.toFloat() / progress.total
                },
                modifier = Modifier.fillMaxWidth(),
                color = if (progress.isComplete) tr.statusOk else tr.statusWarn,
            )
            // Where the run stands in time, so last week's ticks never pass
            // for today's: flown (frozen), or begun at the earliest tick.
            val runLine = config?.launchedAtMs?.let {
                "Flown ${clock(it)}. The list stands as it was at liftoff. " +
                    "Reset to start the next flight."
            } ?: config?.runStartedAtMs?.let {
                "Started ${clock(it)}. Ticks stay until you reset."
            }
            if (runLine != null) {
                Text(
                    runLine,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            // A frozen run reads its record alone: nothing is paused.
            if (pause != null && config?.launchedAtMs == null && items.any { it.kind.isAuto }) {
                Text(
                    pause,
                    style = MaterialTheme.typography.bodySmall,
                    color = tr.statusWarn,
                )
            }
            // #878: one quiet line, never a block — see
            // PreflightChecklist.deploymentRedundancyAdvisory.
            PreflightChecklist.deploymentRedundancyAdvisory(profile)?.let { advisory ->
                Text(
                    advisory,
                    style = MaterialTheme.typography.bodySmall,
                    color = tr.statusWarn,
                )
            }
        }
    }

    if (items.isEmpty()) {
        Card(Modifier.fillMaxWidth()) {
            Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                Text(
                    "No steps yet. Add the ones this rocket needs: from the Step Menu, " +
                        "new ones, or another rocket’s checklist.",
                    style = MaterialTheme.typography.bodySmall,
                )
                OutlinedButton(onClick = onAddSteps) { Text("+ Add steps") }
            }
        }
    }

    PreflightChecklist.sections(items).forEach { section ->
        Card(Modifier.fillMaxWidth()) {
            Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                section.heading?.let { heading ->
                    val under = PreflightChecklist.progress(section.steps, config, ctx)
                    Row(
                        Modifier.fillMaxWidth().padding(bottom = 4.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text(
                            heading.displayTitle(),
                            Modifier.weight(1f).semantics { heading() },
                            style = MaterialTheme.typography.titleSmall,
                            fontWeight = FontWeight.SemiBold,
                        )
                        if (under.total > 0) {
                            Text(
                                "${under.done}/${under.total}",
                                style = MaterialTheme.typography.labelMedium,
                                color = if (under.isComplete) tr.statusOk
                                else MaterialTheme.colorScheme.onSurfaceVariant,
                            )
                        }
                    }
                }
                if (section.steps.isEmpty()) {
                    Text(
                        "No steps under this heading.",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
                section.steps.forEach { item ->
                    val state = PreflightChecklist.autoState(item, ctx, config)
                    if (state != null) {
                        PreflightAutoRunRow(item, state)
                    } else {
                        val checkedAt = config?.checked?.get(item.id.toString().uppercase())
                        PreflightManualRunRow(
                            item = item,
                            checked = checkedAt != null,
                            checkedAtMs = checkedAt,
                            onToggle = { onToggle(item, it) },
                        )
                    }
                }
            }
        }
    }

    if (items.any { it.kind.isAuto }) {
        Text(
            "Steps marked ⚡ are verified by the app, not by hand. Once seen good they " +
                "stay ticked until you reset. If the rocket reports one bad while it is on " +
                "the pad, its tick comes off. “Board settings confirmed” also comes off when " +
                "a board still has to be sent a setting.",
            style = MaterialTheme.typography.bodySmall,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
            modifier = Modifier.padding(horizontal = 4.dp),
        )
    }
}

/** The same list as its editor: order, remove, add, make new, copy. */
@Composable
private fun PreflightEditBody(
    rocketId: UUID,
    name: String,
    items: List<PreflightItem>,
    master: PreflightMaster,
    unassigned: List<PreflightItem>,
    others: List<Rocket>,
    preflight: PreflightStore,
    fleetScope: CoroutineScope,
    onEditItem: (PreflightItem) -> Unit,
    onCopy: (Rocket) -> Unit,
) {
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text("$name’s checklist", style = MaterialTheme.typography.titleMedium)
            Text(
                "In run order. Hold and drag to reorder, tap a step to change its text. " +
                    "Removing a step takes it off this rocket only.",
                style = MaterialTheme.typography.bodySmall,
            )
            if (items.isEmpty()) {
                Text(
                    "No steps yet. Add some below.",
                    style = MaterialTheme.typography.bodySmall,
                    modifier = Modifier.padding(top = 8.dp),
                )
            }
            // Id-addressed moves (see moveMasterItem note): the fleet thread
            // resolves the dragged row's CURRENT index, so a stale captured
            // index can't move a different row.
            ReorderableColumn(
                items = items,
                key = { it.id },
                onMove = { item, from, to ->
                    fleetScope.launch { preflight.moveAssigned(item.id, to - from, rocketId) }
                },
            ) { item, _, _ ->
                Row(
                    Modifier.fillMaxWidth().padding(vertical = 2.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    PreflightItemLabel(
                        item,
                        Modifier.weight(1f).clickable { onEditItem(item) },
                    )
                    IconButton(onClick = {
                        fleetScope.launch { preflight.unassign(item.id, rocketId) }
                    }) {
                        Icon(
                            Icons.Filled.RemoveCircleOutline,
                            "Remove ${item.displayTitle()} from $name",
                            Modifier.size(18.dp),
                        )
                    }
                }
            }
            // Made here, a step joins the Step Menu and this rocket's list.
            // An auto check already in the menu is under Add from Step Menu
            // instead: each auto check exists once.
            PreflightAddMenu(
                label = "+ New step",
                usedAutoKinds = master.autoKinds(),
                hideUsed = true,
                onCustom = { onEditItem(PreflightItem(title = "")) },
                onHeading = { onEditItem(PreflightItem.heading("")) },
                onAuto = { kind ->
                    fleetScope.launch { preflight.addStep(PreflightItem.auto(kind), rocketId) }
                },
            )
        }
    }

    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text("Add from Step Menu", style = MaterialTheme.typography.titleMedium)
            Text(
                "Steps already made, for this rocket or another.",
                style = MaterialTheme.typography.bodySmall,
            )
            if (unassigned.isEmpty()) {
                Text(
                    if (master.items.isEmpty()) {
                        "The Step Menu is empty. Make this rocket’s first step with New step."
                    } else {
                        "Every Step Menu step is on this rocket’s checklist."
                    },
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                    modifier = Modifier.padding(top = 8.dp),
                )
            }
            unassigned.forEach { item ->
                Row(
                    Modifier.fillMaxWidth().padding(vertical = 2.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    PreflightItemLabel(item, Modifier.weight(1f))
                    IconButton(onClick = {
                        fleetScope.launch { preflight.assign(item.id, rocketId) }
                    }) {
                        Icon(
                            Icons.Filled.AddCircle,
                            "Add ${item.displayTitle()} to $name",
                            Modifier.size(18.dp),
                        )
                    }
                }
            }
        }
    }

    if (others.isNotEmpty()) {
        Card(Modifier.fillMaxWidth()) {
            Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                var open by remember { mutableStateOf(false) }
                Box {
                    OutlinedButton(onClick = { open = true }) {
                        Text("Copy another rocket’s checklist…")
                    }
                    DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
                        others.forEach { other ->
                            DropdownMenuItem(
                                text = { Text(other.name) },
                                onClick = { open = false; onCopy(other) },
                            )
                        }
                    }
                }
                Text(
                    "Gives this rocket the other one’s steps, in its order.",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }
}

// ── Dashboard advisory line ─────────────────────────────────────────────

/**
 * One quiet line below the rocket state banner: checklist progress for the
 * rocket this section's link names, tap to open its checklist.
 * Deliberately compact — it must not add dashboard clutter, and it never
 * recolors the state banner (design decision 2026-08-22: sensor health owns
 * that).
 *
 * The rocket is the one the link names ([rocketNamed]), never "the active
 * rocket": that is the rocket of the board whose settings are synced, and under another
 * rocket's board, a board in no rocket, a base station following someone else
 * or the Virtual Rocket this line used to tick and un-tick the active
 * rocket's list with their telemetry.  Renders nothing when the link names
 * no rocket, or its rocket has no checklist, apart from one sentence when a
 * base station cannot choose between two of the person's boards and one of
 * their rockets has a checklist ([checklistCannotTell]).
 *
 * It is on screen whenever a rocket's dashboard is, so it is also what keeps
 * the run's record of the auto steps up to date at the pad.
 */
@Composable
fun PreflightAdvisoryLine(
    session: DeviceSession,
    links: PreflightLinks,
    preflight: PreflightStore,
    profiles: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    fleetScope: CoroutineScope,
    onOpen: () -> Unit,
) {
    val master by preflight.master.collectAsState()
    val configs by preflight.configs.collectAsState()
    // A base station following a board ID that looks shared still names its
    // rocket here while one of the person's boards is on the ID, so the line
    // stays and the checklist opens (hand ticks, and the reason its auto
    // steps are paused).  The reading below goes through rememberLinkFlying,
    // which reads nothing then.
    val rocketId = rememberFlownRocket(session, profiles, links, named = true)?.rocketId
    if (rocketId == null) {
        // Names none because it cannot choose between two of the person's
        // boards: no checklist to open, so this is where they learn why.
        rememberCannotTell(session, profiles, links, preflight)?.let { why ->
            Text(
                why,
                style = MaterialTheme.typography.bodySmall,
                color = TrTheme.colors.statusWarn,
                modifier = Modifier.fillMaxWidth().padding(vertical = 4.dp),
            )
        }
        return
    }

    val config = configs[ChecklistId(rocketId)]
    val items = PreflightChecklist.effectiveItems(master, config)
    // Headings alone are no checklist.
    if (items.none { !it.kind.isHeading }) return

    // The same reading the checklist screen shows, through the same link:
    // two sections for one rocket agree, and write the same thing.
    val ctx = preflightReading(rocketId, profiles, links, syncer)
    PreflightRunRecorder(
        PreflightChecklist.observe(items, config, ctx), rocketId, preflight, fleetScope,
    )
    val progress = PreflightChecklist.progress(items, config, ctx)
    val tr = TrTheme.colors
    val color = if (progress.isComplete) tr.statusOk else tr.statusWarn

    Row(
        Modifier.fillMaxWidth().clickable(onClick = onOpen).padding(vertical = 4.dp),
        horizontalArrangement = Arrangement.Center,
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(
            if (progress.isComplete) Icons.Filled.CheckCircle
            else Icons.Outlined.Circle,
            contentDescription = null,
            tint = color,
            modifier = Modifier.size(16.dp),
        )
        Text(
            if (progress.isComplete) "  Preflight complete"
            else "  Preflight ${progress.done}/${progress.total}",
            style = MaterialTheme.typography.labelMedium,
            color = if (progress.isComplete) MaterialTheme.colorScheme.onSurfaceVariant
            else color,
        )
    }
}

// ── Pieces ──────────────────────────────────────────────────────────────

/**
 * Where the checklist screens look for a rocket's link: every session the app
 * holds, My Devices (which names the board a base station is following), and
 * whether these are the Virtual Rocket's, which speaks for no rocket.
 */
class PreflightLinks(
    val sessions: List<DeviceSession>,
    val knownDevices: KnownDeviceStore?,
    val virtual: Boolean = false,
) {
    companion object {
        /** No link at all: the checklist shows what its run holds. */
        val None = PreflightLinks(emptyList(), null)
    }
}

/** [fleet]'s sessions as the checklist screens take them; [virtual] for the demo fleet. */
@Composable
fun rememberPreflightLinks(fleet: FleetManager<DeviceSession>, virtual: Boolean = false): PreflightLinks {
    val devices by fleet.devices.collectAsState()
    return remember(fleet, devices, virtual) {
        PreflightLinks(devices.values.map { it.session }, fleet.knownDevices, virtual)
    }
}

/**
 * The rocket [session] speaks for as it stands now ([flownRocket]), re-read
 * as its identity, the board it follows, the boards' rockets, the settings or
 * My Devices change.
 *
 * [named] asks which rocket the link names, whether or not its frames may be
 * read for that rocket now ([rocketNamed]).  The dashboard's line and the
 * checklist it opens go by that; nothing is read or recorded through it
 * ([rememberLinkFlying] does that).
 */
@Composable
private fun rememberFlownRocket(
    session: DeviceSession,
    profiles: RocketProfileStore,
    links: PreflightLinks,
    named: Boolean = false,
): FlownRocket? {
    val identity by session.identity.collectAsState()
    val focus by session.focusRocketId.collectAsState()
    val remotes by session.remoteRockets.collectAsState()
    // Collected only to re-read when they change.
    val boards by profiles.boards.collectAsState()
    val settings by profiles.profiles.collectAsState()
    val rockets by profiles.rockets.collectAsState()
    val registry = links.knownDevices?.devices?.collectAsState()?.value
    // Re-asked with every relayed frame (`remotes` changes with each).
    val shared = focusIdShared(session, focus)
    return remember(
        links.virtual, identity, focus, remotes, boards, settings, rockets, registry, shared, named,
    ) {
        if (named) {
            rocketNamed(identity, focus, remotes, profiles, links.knownDevices, shared, links.virtual)
        } else {
            flownRocket(identity, focus, remotes, profiles, links.knownDevices, shared, links.virtual)
        }
    }
}

/**
 * The one connected link that speaks for [rocketId], with the rocket as that
 * link names it, or null: a board of its own before a base station following
 * one (settings and pyro arming never ride LoRa).  Of several boards the one
 * whose settings are synced, or "Board settings confirmed" could not be read,
 * else the first.  Every screen reads and records through this one, so two
 * links to one rocket cannot write its run against each other.
 */
@Composable
private fun rememberLinkFlying(
    rocketId: UUID,
    profiles: RocketProfileStore,
    links: PreflightLinks,
    syncer: ActiveRocketSyncer?,
): Pair<DeviceSession, FlownRocket>? {
    val synced = syncer?.attachedTo?.collectAsState()?.value
    val speaking = ArrayList<Pair<DeviceSession, FlownRocket>>()
    for (session in links.sessions) {
        key(session) {
            val connected by session.isConnected.collectAsState()
            val flown = rememberFlownRocket(session, profiles, links)
            if (connected && flown != null && flown.rocketId == rocketId) speaking += session to flown
        }
    }
    val boards = speaking.filter { !it.first.isBaseStation }
    return boards.firstOrNull { it.first === synced } ?: boards.firstOrNull() ?: speaking.firstOrNull()
}

/**
 * What the boards in [rocketId] are yet to be sent ([owedSettings]), with a
 * link to the rocket or without: its settings are edited here with nothing
 * connected, too.
 */
@Composable
private fun rememberOwedSettings(
    rocketId: UUID,
    profiles: RocketProfileStore,
    links: PreflightLinks,
): String? {
    val boards by profiles.boards.collectAsState()
    val settings = profiles.profiles.collectAsState().value.firstOrNull { it.id == rocketId }
    val registry = links.knownDevices?.devices?.collectAsState()?.value
    return remember(rocketId, boards, registry, settings) {
        owedSettings(rocketId, boards, registry.orEmpty(), settings)
    }
}

/** [checklistCannotTell] for [session] as it stands now, while it is connected. */
@Composable
private fun rememberCannotTell(
    session: DeviceSession,
    profiles: RocketProfileStore,
    links: PreflightLinks,
    preflight: PreflightStore,
): String? {
    val connected by session.isConnected.collectAsState()
    val identity by session.identity.collectAsState()
    val focus by session.focusRocketId.collectAsState()
    val remotes by session.remoteRockets.collectAsState()
    val master by preflight.master.collectAsState()
    val configs by preflight.configs.collectAsState()
    // Collected only to re-read when they change.
    val boards by profiles.boards.collectAsState()
    val rockets by profiles.rockets.collectAsState()
    val registry = links.knownDevices?.devices?.collectAsState()?.value
    // Re-asked with every relayed frame (`remotes` changes with each).
    val shared = focusIdShared(session, focus)
    val why = remember(
        links.virtual, identity, focus, remotes, boards, rockets, registry, shared, master, configs,
    ) {
        checklistCannotTell(
            identity, focus, remotes, profiles, links.knownDevices, shared, links.virtual,
        ) { id ->
            // Headings alone are no checklist.
            PreflightChecklist.effectiveItems(master, configs[ChecklistId(id)]).any { !it.kind.isHeading }
        }
    }
    return why.takeIf { connected }
}

/**
 * Why a connected base station that hears the ID of [rocketId]'s board is not
 * read for its auto steps ([checklistPause]), or null.  For the screen to say
 * when no link speaks for the rocket.
 */
@Composable
private fun rememberChecklistPause(
    rocketId: UUID,
    profiles: RocketProfileStore,
    links: PreflightLinks,
): String? {
    var pause: String? = null
    for (session in links.sessions) {
        key(session) {
            val connected by session.isConnected.collectAsState()
            val identity by session.identity.collectAsState()
            val focus by session.focusRocketId.collectAsState()
            val remotes by session.remoteRockets.collectAsState()
            // Collected only to re-read when they change.
            val boards by profiles.boards.collectAsState()
            val registry = links.knownDevices?.devices?.collectAsState()?.value
            val shared = focusIdShared(session, focus)
            val why = remember(
                rocketId, links.virtual, identity, focus, remotes, boards, registry, shared,
            ) {
                checklistPause(
                    rocketId, identity, focus, remotes, profiles, links.knownDevices,
                    shared, links.virtual,
                )
            }
            if (connected && pause == null) pause = why
        }
    }
    return pause
}

/**
 * What [rocketId]'s auto steps can see now through the rocket's link.  With no
 * link that is one thing, a setting that one of its boards is yet to be sent;
 * a context with nothing in it records nothing.
 */
@Composable
private fun preflightReading(
    rocketId: UUID,
    profiles: RocketProfileStore,
    links: PreflightLinks,
    syncer: ActiveRocketSyncer?,
): PreflightAutoContext {
    val owed = rememberOwedSettings(rocketId, profiles, links)
    val link = rememberLinkFlying(rocketId, profiles, links, syncer)
        ?: return PreflightAutoContext(owedSettings = owed)
    val seen = key(link.first) { preflightContext(link.first, syncer, link.second, links.knownDevices) }
    return seen.copy(owedSettings = owed)
}

/** The auto evaluation's view of [flown] through [session], the link that speaks for it. */
@Composable
private fun preflightContext(
    session: DeviceSession,
    syncer: ActiveRocketSyncer?,
    flown: FlownRocket,
    knownDevices: KnownDeviceStore?,
): PreflightAutoContext {
    val telemetry by session.telemetry.collectAsState()
    val connected by session.isConnected.collectAsState()
    val hasTelemetry by session.hasReceivedTelemetry.collectAsState()
    val focus by session.focusRocketId.collectAsState()
    val status by session.effectiveDataStatus.collectAsState()
    val age by session.telemetryAgeMs.collectAsState()
    // Of this link's board: the syncer follows one, and what it has done there
    // says nothing about another one of the rocket.  And of this rocket: a board
    // just moved is in it a moment before the syncer gets to it.
    val syncState = syncer?.let { rememberSyncState(it, session, flown.rocketId, knownDevices) } ?: SyncState.Idle
    val rocketConfig by session.rocketConfig.collectAsState()
    val direct = !session.isBaseStation
    // What the rocket's board has (a camera port, fins).  On its own link
    // the board says; through a base station it is the followed board's
    // family as it last reported over Bluetooth (My Devices), never the base
    // station's own, which names no flight computer.  Unknown reads as a board
    // that has everything, as it does on a direct link.
    val features = if (direct) {
        rememberFeatures(session)
    } else {
        val registry = knownDevices?.devices?.collectAsState()?.value
        AppFeatures(currentEdition, boardFamily(flown.unitId, registry.orEmpty()))
    }
    // Only a frame that is this rocket's, and current (preflightFrame).
    val (frame, heard) = preflightFrame(telemetry, hasTelemetry, !direct, focus, status, age)
    return PreflightAutoContext(
        isConnected = connected,
        hasTelemetry = heard,
        isRelay = !direct,
        telemetry = frame,
        syncState = syncState,
        profile = flown.settings,
        pyroNotStored = direct && rocketConfig?.pyroStoredOnFlightComputer == false,
        // Flight stabilization and the camera only where the board has them (AppEdition.kt).
        flightStabilization = if (features.finControl) {
            rememberFlightStabilizationStateCheck(session, flown.settings)
        } else {
            FlightStabilizationStateCheck.NotApplicable
        },
        cameraAvailable = features.camera,
        rocketConfigRead = direct && rocketConfig != null,
        loraRegion = if (direct) rocketConfig?.loraRegion else null,
    )
}

/**
 * Writes what the app sees of the rocket into its run, as it changes: auto
 * steps seen good, ones that are not any more, liftoff.  Every composable
 * that evaluates a checklist carries it, with a link or without, so the
 * record keeps up whichever of them is on screen.  [seen] is
 * empty nearly always ([PreflightChecklist.observe]), and the write hops to
 * the fleet dispatcher like every other store mutation.
 */
@Composable
private fun PreflightRunRecorder(
    seen: PreflightObservation,
    rocketId: UUID,
    preflight: PreflightStore,
    fleetScope: CoroutineScope,
) {
    LaunchedEffect(rocketId, seen) {
        if (!seen.isEmpty) fleetScope.launch { preflight.record(seen, rocketId) }
    }
}

/**
 * "10:42 AM" for today, "Dec 19, 10:42 AM" for any other day: a tick from an
 * earlier flight day must not read as this morning's.
 */
internal object PreflightClock {
    fun text(
        ms: Long,
        nowMs: Long,
        zone: ZoneId = ZoneId.systemDefault(),
        is24Hour: Boolean = false,
        locale: Locale = Locale.getDefault(),
    ): String {
        val at = Instant.ofEpochMilli(ms).atZone(zone)
        val today = Instant.ofEpochMilli(nowMs).atZone(zone).toLocalDate()
        val time = DateTimeFormatter.ofPattern(if (is24Hour) "HH:mm" else "h:mm a", locale)
            .format(at)
        if (at.toLocalDate() == today) return time
        return DateTimeFormatter.ofPattern("MMM d", locale).format(at) + ", " + time
    }
}

/** [PreflightClock] in the phone's 12/24-hour setting. */
@Composable
private fun rememberPreflightClock(): (Long) -> String {
    val is24Hour = android.text.format.DateFormat.is24HourFormat(LocalContext.current)
    return { ms -> PreflightClock.text(ms, System.currentTimeMillis(), is24Hour = is24Hour) }
}

private fun PreflightMaster.autoKinds(): Set<PreflightItemKind> =
    items.map { it.kind }.filter { it.isAuto }.toSet()

private fun PreflightItem.displayTitle(): String =
    title.ifEmpty { if (kind.isHeading) "Untitled heading" else "Untitled step" }

@Composable
private fun PreflightItemLabel(item: PreflightItem, modifier: Modifier = Modifier) {
    val tr = TrTheme.colors
    val isAuto = item.kind.isAuto
    val isHeading = item.kind.isHeading
    Row(modifier, verticalAlignment = Alignment.CenterVertically) {
        // Decorative: the tag beside the title says it in words.
        if (isAuto) {
            Icon(
                Icons.Filled.Bolt, contentDescription = null,
                tint = tr.preflight, modifier = Modifier.size(18.dp),
            )
        } else if (isHeading) {
            Icon(
                Icons.AutoMirrored.Filled.Notes, contentDescription = null,
                tint = MaterialTheme.colorScheme.onSurfaceVariant,
                modifier = Modifier.size(18.dp),
            )
        }
        Column(Modifier.padding(start = if (isAuto || isHeading) 4.dp else 22.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Text(
                    item.displayTitle(),
                    Modifier.weight(1f, fill = false),
                    fontWeight = if (isHeading) FontWeight.SemiBold else null,
                )
                if (isAuto || isHeading) {
                    // The Step Menu caption names steps marked "auto".
                    Text(
                        if (isAuto) "auto" else "heading",
                        style = MaterialTheme.typography.labelSmall,
                        color = if (isAuto) tr.preflight
                        else MaterialTheme.colorScheme.onSurfaceVariant,
                        modifier = Modifier.padding(start = 6.dp),
                    )
                }
            }
            if (!isHeading && item.detail.isNotEmpty()) {
                Text(
                    item.detail,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                    maxLines = 2,
                )
            }
        }
    }
}

/**
 * Step Menu row: tap the label to edit, the bin to remove; hold the row and
 * drag to reorder (ReorderableColumn).
 */
@Composable
private fun PreflightEditRow(
    item: PreflightItem,
    onClick: () -> Unit,
    onRemove: () -> Unit,
) {
    Row(
        Modifier.fillMaxWidth().padding(vertical = 2.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        PreflightItemLabel(item, Modifier.weight(1f).clickable(onClick = onClick))
        IconButton(onClick = onRemove) {
            Icon(Icons.Filled.Delete, "Remove from the Step Menu", Modifier.size(18.dp))
        }
    }
}

/**
 * "Add step" dropdown: a custom step, a heading, and the auto library.  The
 * Step Menu shows an auto check it already has as disabled; a rocket's list
 * leaves it out ([hideUsed]) — there it is under Add from Step Menu.
 */
@Composable
private fun PreflightAddMenu(
    label: String,
    usedAutoKinds: Set<PreflightItemKind>,
    hideUsed: Boolean,
    onCustom: () -> Unit,
    onHeading: () -> Unit,
    onAuto: (PreflightItemKind) -> Unit,
) {
    var open by remember { mutableStateOf(false) }
    val autoKinds = PreflightItemKind.entries
        .filter { it.isAuto && !(hideUsed && it in usedAutoKinds) }
    Box {
        OutlinedButton(onClick = { open = true }) { Text(label) }
        DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
            DropdownMenuItem(
                text = { Text("Custom step…") },
                onClick = { open = false; onCustom() },
            )
            DropdownMenuItem(
                text = { Text("Heading…") },
                onClick = { open = false; onHeading() },
            )
            if (autoKinds.isNotEmpty()) HorizontalDivider()
            autoKinds.forEach { kind ->
                DropdownMenuItem(
                    text = { Text("⚡ ${kind.defaultTitle}") },
                    enabled = kind !in usedAutoKinds,
                    onClick = { open = false; onAuto(kind) },
                )
            }
        }
    }
}

/**
 * Add/edit dialog for a step or heading.  The kind is fixed at creation (iOS
 * rule), and a heading has only its title.  [isNew] comes from the caller:
 * read off the title, the dialog renamed itself "Edit step" at the first
 * letter typed.
 */
@Composable
private fun PreflightItemDialog(
    item: PreflightItem,
    isNew: Boolean,
    onDismiss: () -> Unit,
    onConfirm: (PreflightItem) -> Unit,
) {
    var title by remember { mutableStateOf(item.title) }
    var detail by remember { mutableStateOf(item.detail) }
    val isHeading = item.kind.isHeading
    val noun = if (isHeading) "heading" else "step"
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text(if (isNew) "New $noun" else "Edit $noun") },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                OutlinedTextField(
                    value = title, onValueChange = { title = it },
                    label = { Text("Title") }, singleLine = true,
                )
                if (!isHeading) {
                    OutlinedTextField(
                        value = detail, onValueChange = { detail = it },
                        label = { Text("Detail (optional)") },
                    )
                }
                if (item.kind.isAuto) {
                    Text(
                        "Verified automatically. You can edit the label, not the check.",
                        style = MaterialTheme.typography.bodySmall,
                    )
                }
                if (isHeading) {
                    Text(
                        "A heading groups the steps under it. It is not ticked.",
                        style = MaterialTheme.typography.bodySmall,
                    )
                }
                if (!isNew) {
                    Text(
                        "The change shows on every rocket that uses this $noun.",
                        style = MaterialTheme.typography.bodySmall,
                    )
                }
            }
        },
        confirmButton = {
            TextButton(
                onClick = { onConfirm(item.copy(title = title.trim(), detail = detail)) },
                enabled = title.isNotBlank(),
            ) { Text("Save") }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text("Cancel") } },
    )
}

// `internal` for the module's Compose tests (#624) -- see DeviceRow.
@Composable
internal fun PreflightManualRunRow(
    item: PreflightItem,
    checked: Boolean,
    /** When it was ticked, shown beside it; null shows no time. */
    checkedAtMs: Long? = null,
    onToggle: (Boolean) -> Unit,
) {
    val tr = TrTheme.colors
    val clock = rememberPreflightClock()
    Row(
        Modifier
            .fillMaxWidth()
            .clickable { onToggle(!checked) }
            .padding(vertical = 8.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(
            if (checked) Icons.Filled.CheckCircle else Icons.Filled.RadioButtonUnchecked,
            // #624: the tick is the whole answer on a checklist row. The text
            // beside it names the item, never whether it is done.
            contentDescription = if (checked) "Checked" else "Not checked",
            tint = if (checked) tr.statusOk else MaterialTheme.colorScheme.onSurfaceVariant,
        )
        Column(Modifier.padding(start = 10.dp).weight(1f)) {
            Text(
                item.title,
                textDecoration = if (checked) TextDecoration.LineThrough else null,
                color = if (checked) MaterialTheme.colorScheme.onSurfaceVariant
                else MaterialTheme.colorScheme.onSurface,
            )
            if (item.detail.isNotEmpty()) {
                Text(
                    item.detail,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
        if (checked && checkedAtMs != null) {
            Text(
                clock(checkedAtMs),
                style = MaterialTheme.typography.labelSmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
                modifier = Modifier.padding(start = 8.dp),
            )
        }
    }
}

// `internal` for the module's Compose tests (#624) -- see DeviceRow.
@Composable
internal fun PreflightAutoRunRow(item: PreflightItem, state: PreflightAutoState) {
    val tr = TrTheme.colors
    val clock = rememberPreflightClock()
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant
    Row(
        Modifier.fillMaxWidth().padding(vertical = 8.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        when (state) {
            // #624: state, not decoration. A step good right now and not yet
            // recorded prints nothing underneath, so there the label is the
            // only thing that says it passed.
            is PreflightAutoState.Good, is PreflightAutoState.Held ->
                Icon(Icons.Filled.CheckCircle, "Verified", tint = tr.statusOk)
            is PreflightAutoState.Lapsed ->
                Icon(Icons.Filled.Warning, "No longer good", tint = tr.statusBad)
            is PreflightAutoState.Pending ->
                Icon(Icons.Outlined.Circle, "Not verified", tint = tr.statusWarn)
            is PreflightAutoState.NotApplicable ->
                Icon(Icons.Filled.RemoveCircleOutline, "Not applicable", tint = quiet)
        }
        Column(Modifier.padding(start = 10.dp).weight(1f)) {
            Text(
                item.title,
                color = if (state.countsAsDone) quiet else MaterialTheme.colorScheme.onSurface,
            )
            // What the tick rests on: when it was seen good, and why the app
            // can't look now; or what is wrong.
            val caption: Pair<String, androidx.compose.ui.graphics.Color>? = when (state) {
                is PreflightAutoState.Good ->
                    (state.sinceMs?.let { "Verified ${clock(it)}" }
                        ?: item.detail.ifEmpty { null })?.let { it to quiet }
                is PreflightAutoState.Held ->
                    ("Verified ${clock(state.sinceMs)}" +
                        (state.note?.let { " · $it" } ?: "")) to quiet
                is PreflightAutoState.Lapsed -> {
                    // Some of the settings step's reasons are sentences already.
                    val stop = if (state.reason.endsWith(".")) "" else "."
                    "${state.reason}$stop Was good ${clock(state.wasGoodMs)}." to tr.statusBad
                }
                is PreflightAutoState.Pending -> state.reason to tr.statusWarn
                is PreflightAutoState.NotApplicable -> state.reason to quiet
            }
            if (caption != null) {
                Text(
                    caption.first,
                    style = MaterialTheme.typography.bodySmall,
                    color = caption.second,
                )
            }
        }
        Icon(
            Icons.Filled.Bolt, contentDescription = "Auto",
            tint = tr.preflight,
            modifier = Modifier.size(18.dp),
        )
    }
}
