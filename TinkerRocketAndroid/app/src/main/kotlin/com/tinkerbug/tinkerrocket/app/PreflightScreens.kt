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
import androidx.compose.material.icons.outlined.CheckCircle
import androidx.compose.material.icons.outlined.Circle
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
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
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.session.AboveApogee
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BoardFirmware
import com.tinkerbug.tinkerrocket.session.BoardRecord
import com.tinkerbug.tinkerrocket.session.BoardText
import com.tinkerbug.tinkerrocket.session.ChecklistId
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FlownRocket
import com.tinkerbug.tinkerrocket.session.FlightStabilizationStateCheck
import com.tinkerbug.tinkerrocket.session.KnownDevice
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.PreflightAutoContext
import com.tinkerbug.tinkerrocket.session.PreflightAutoState
import com.tinkerbug.tinkerrocket.session.PreflightChecklist
import com.tinkerbug.tinkerrocket.session.PreflightItem
import com.tinkerbug.tinkerrocket.session.PreflightItemKind
import com.tinkerbug.tinkerrocket.session.PreflightLine
import com.tinkerbug.tinkerrocket.session.PreflightMaster
import com.tinkerbug.tinkerrocket.session.PreflightObservation
import com.tinkerbug.tinkerrocket.session.PreflightRocketConfig
import com.tinkerbug.tinkerrocket.session.PreflightStore
import com.tinkerbug.tinkerrocket.session.Rocket
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.RocketSubject
import com.tinkerbug.tinkerrocket.session.boardIdShared
import com.tinkerbug.tinkerrocket.session.checklistLine
import com.tinkerbug.tinkerrocket.session.checklistPause
import com.tinkerbug.tinkerrocket.session.flownRocket
import com.tinkerbug.tinkerrocket.session.padKnown
import com.tinkerbug.tinkerrocket.session.preflightFrame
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
 * and heading a checklist can use; stored as the "master") and the rockets.
 * Each board in a rocket has a checklist, on ONE screen: tick it through on
 * the flight line, and Edit turns the same list into its editor (add from the
 * menu or make new steps, drag to reorder, take steps off, copy another
 * list).  It opens from the rocket's page, the Preflight Checklist page and
 * the dashboard, with or without the board connected.
 *
 * Nothing but Reset clears a run: auto steps seen good stay ticked, with
 * their time, until the rocket itself reports one bad on the pad or the board
 * is yet to be sent a setting (docs/plans/rockets-and-devices.md, "a
 * checklist's run").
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
    val rocketList by profiles.rockets.collectAsState()
    // The menu is for every rocket, so it goes by all the boards there are.
    val known = links.knownDevices?.devices?.collectAsState()?.value.orEmpty()
    val features = AppFeatures.ofRocket(
        currentEdition, known.filter { it.deviceType == BleDeviceType.ROCKET }.map { it.boardFamily },
    )

    // A checklist is an internal sub-screen (the SavedFlights →
    // FlightChartScreen pattern) so this page stays one entry point.  It
    // reads the board's link when one is connected, like every way in.
    var openList by remember { mutableStateOf<ChecklistId?>(null) }
    openList?.let { list ->
        PreflightChecklistScreen(
            list = list,
            links = links,
            preflight = preflight,
            profiles = profiles,
            syncer = syncer,
            fleetScope = fleetScope,
            onBack = { openList = null },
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
                        "here for inclusion on the checklists below. Steps marked " +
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
                    autoKinds = PreflightItemKind.addable(features),
                    usedAutoKinds = master.autoKinds(),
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
                    "Each board in a rocket has its own checklist: tick it through, or tap " +
                        "Edit to assign and order its steps.",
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
                    ChecklistRows(
                        rocket.id, rocket.name, profiles, preflight, links.knownDevices,
                    ) { openList = it }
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
                Text("“${item.displayTitle()}” leaves every checklist too.")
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

/**
 * The checklists of a rocket, a row each that opens it: [title], the board's
 * name under it and how many steps there are.  A null [title], on the rocket's
 * own page: the board's name alone.
 */
@Composable
internal fun ChecklistRows(
    rocketId: UUID,
    title: String?,
    profiles: RocketProfileStore,
    preflight: PreflightStore,
    knownDevices: KnownDeviceStore?,
    onOpen: (ChecklistId) -> Unit,
) {
    val master by preflight.master.collectAsState()
    val configs by preflight.configs.collectAsState()
    val names = rememberChecklistNames(profiles, preflight, knownDevices)
    val lists = names.of(rocketId)
    lists.forEach { list ->
        // Headings are not steps.
        val count = PreflightChecklist.effectiveItems(master, configs[list]).count { !it.kind.isHeading }
        val board = names.board(list) ?: "No board".takeIf { lists.size > 1 }
        Row(
            Modifier
                .fillMaxWidth()
                .clickable { onOpen(list) }
                .padding(vertical = 10.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Column(Modifier.weight(1f)) {
                Text(title ?: board ?: "Checklist")
                if (title != null && board != null) {
                    Text(
                        board,
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
            Text(
                if (count == 1) "1 step" else "$count steps",
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

// ── A checklist: tick it through, or Edit it ────────────────────────────

/**
 * [list], a board's in the rocket it flies in.  The auto steps read the one
 * connected link that speaks for the board ([rememberLinkTo]), whichever
 * screen it was opened from.  With none, the list shows what the run already
 * holds and the manual steps still tick: the prep-table steps are done before
 * the rocket is ever powered.
 */
@Composable
fun PreflightChecklistScreen(
    list: ChecklistId,
    links: PreflightLinks,
    preflight: PreflightStore,
    profiles: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    fleetScope: CoroutineScope,
    onBack: () -> Unit,
) {
    val master by preflight.master.collectAsState()
    val configs by preflight.configs.collectAsState()
    val names = rememberChecklistNames(profiles, preflight, links.knownDevices)
    val ctx = preflightReading(list, profiles, links, syncer)
    // A context that is connected came through a link: nothing is paused.
    val pause = rememberChecklistPause(list, profiles, links).takeIf { !ctx.isConnected }
    // What a sentence calls this list.
    val name = names.name(list)
    val config = configs[list]
    // Exactly what the run walks, so the order edited here is the order
    // flown.  The store materializes the list on its first edit.
    val items = PreflightChecklist.effectiveItems(master, config)
    PreflightRunRecorder(PreflightChecklist.observe(items, config, ctx), list, preflight, fleetScope)
    // The rocket's own numbers, so it needs no link.
    val settings = profiles.profiles.collectAsState().value.firstOrNull { it.id == list.rocketId }
    val rocket = profiles.rockets.collectAsState().value.firstOrNull { it.id == list.rocketId }
    val aboveApogee = settings?.takeIf { ConfigGroup.PYRO in it.ownedGroups }
        ?.let { AboveApogee.checklistLine(it.pyroChannels, rocket?.apogeeAglFt, LocalUnitSystem.current) }

    var editing by remember { mutableStateOf(false) }
    // The step in the dialog; one not yet in the Step Menu is being made.
    var editingItem by remember { mutableStateOf<PreflightItem?>(null) }
    var confirmReset by remember { mutableStateOf(false) }
    // The checklist that waits on the replace confirmation.
    var copySource by remember { mutableStateOf<ChecklistId?>(null) }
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
                    if (editing) "Edit checklist" else "Preflight Checklist",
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
                list = list,
                names = names,
                items = items,
                master = master,
                unassigned = PreflightChecklist.unassignedItems(master, config),
                features = names.features(list),
                preflight = preflight,
                fleetScope = fleetScope,
                onEditItem = { editingItem = it },
                onCopy = { other ->
                    // Nothing to lose on an empty list: no need to ask.
                    if (items.isEmpty()) {
                        fleetScope.launch { preflight.copyChecklist(other, list) }
                    } else {
                        copySource = other
                    }
                },
            )
        } else {
            PreflightRunBody(
                rocket = names.rocket(list),
                board = names.board(list),
                items = items,
                config = config,
                ctx = ctx,
                // The rocket's settings, while a link speaks for the board.
                profile = ctx.profile,
                pause = pause,
                onToggle = { item, checked ->
                    fleetScope.launch { preflight.setChecked(item.id, checked, list) }
                },
                aboveApogee = aboveApogee,
                others = names.toCopy(list),
                nameOf = names::name,
                onStarterList = { fleetScope.launch { preflight.useStarterList(list) } },
                onAddSteps = { editing = true },
                onCopy = { fleetScope.launch { preflight.copyChecklist(it, list) } },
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
                        preflight.addStep(edited, list)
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
                    fleetScope.launch { preflight.resetRun(list) }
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
                Text("$name’s steps and order become the same as ${names.name(source)}’s.")
            },
            confirmButton = {
                TextButton(onClick = {
                    copySource = null
                    fleetScope.launch { preflight.copyChecklist(source, list) }
                }) {
                    Text(
                        "Copy ${names.name(source)}’s checklist",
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

/** The checklist as it is run: progress, then the steps under their headings. */
@Composable
private fun PreflightRunBody(
    rocket: String,
    /** Which board's list this is: another one of the rocket has its own. */
    board: String?,
    items: List<PreflightItem>,
    config: PreflightRocketConfig?,
    ctx: PreflightAutoContext,
    profile: RocketProfile?,
    /** Why the auto steps are not being read through a connected base station. */
    pause: String?,
    /** [AboveApogee.checklistLine]. */
    aboveApogee: String?,
    /** The lists an empty one can be made a copy of. */
    others: List<ChecklistId>,
    nameOf: (ChecklistId) -> String,
    onToggle: (PreflightItem, Boolean) -> Unit,
    onStarterList: () -> Unit,
    onAddSteps: () -> Unit,
    onCopy: (ChecklistId) -> Unit,
) {
    val tr = TrTheme.colors
    val clock = rememberPreflightClock()
    val progress = PreflightChecklist.progress(items, config, ctx)

    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Column(Modifier.weight(1f)) {
                    Text(rocket, style = MaterialTheme.typography.titleMedium)
                    if (board != null) Text(board, style = MaterialTheme.typography.bodyMedium)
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
            listOfNotNull(PreflightChecklist.deploymentRedundancyAdvisory(profile), aboveApogee).forEach { advisory ->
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
                    "No steps yet. Start from the starter list and change what you like, " +
                        "or add your own steps.",
                    style = MaterialTheme.typography.bodySmall,
                )
                Button(onClick = onStarterList) { Text("Use the starter list") }
                OutlinedButton(onClick = onAddSteps) { Text("+ Add steps") }
            }
        }
        CopyChecklistCard(others, nameOf, onCopy)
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
                        PreflightAutoRunRow(item, state, stop = PreflightChecklist.isStop(item.kind, ctx))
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
                "stay ticked until you reset. A tick with only an outline is held: it was seen good, " +
                "and the app cannot look right now. If the rocket reports one bad while it is on " +
                "the pad, its tick comes off. “Board settings confirmed” also comes off when " +
                "the board still has to be sent a setting.",
            style = MaterialTheme.typography.bodySmall,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
            modifier = Modifier.padding(horizontal = 4.dp),
        )
    }
}

/** The same list as its editor: order, remove, add, make new, copy. */
@Composable
private fun PreflightEditBody(
    list: ChecklistId,
    names: ChecklistNames,
    items: List<PreflightItem>,
    master: PreflightMaster,
    unassigned: List<PreflightItem>,
    /** What the board of this list has, or the boards of its rocket. */
    features: AppFeatures,
    preflight: PreflightStore,
    fleetScope: CoroutineScope,
    onEditItem: (PreflightItem) -> Unit,
    onCopy: (ChecklistId) -> Unit,
) {
    val name = names.name(list)
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text("$name’s checklist", style = MaterialTheme.typography.titleMedium)
            Text(
                "In run order. Hold and drag to reorder, tap a step to change its text. " +
                    "Removing a step takes it off this checklist only.",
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
                    fleetScope.launch { preflight.moveAssigned(item.id, to - from, list) }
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
                        fleetScope.launch { preflight.unassign(item.id, list) }
                    }) {
                        Icon(
                            Icons.Filled.RemoveCircleOutline,
                            "Remove ${item.displayTitle()} from $name",
                            Modifier.size(18.dp),
                        )
                    }
                }
            }
            // Made here, a step joins the Step Menu and this list.
            // An auto check already in the menu is under Add from Step Menu
            // instead: each auto check exists once.
            PreflightAddMenu(
                label = "+ New step",
                autoKinds = PreflightItemKind.addable(features) - master.autoKinds(),
                onCustom = { onEditItem(PreflightItem(title = "")) },
                onHeading = { onEditItem(PreflightItem.heading("")) },
                onAuto = { kind ->
                    fleetScope.launch { preflight.addStep(PreflightItem.auto(kind), list) }
                },
            )
        }
    }

    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text("Add from Step Menu", style = MaterialTheme.typography.titleMedium)
            Text(
                "Steps already made, for this checklist or another.",
                style = MaterialTheme.typography.bodySmall,
            )
            if (unassigned.isEmpty()) {
                Text(
                    if (master.items.isEmpty()) {
                        "The Step Menu is empty. Make this checklist’s first step with New step."
                    } else {
                        "Every Step Menu step is on this checklist."
                    },
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                    modifier = Modifier.padding(top = 8.dp),
                )
            }
            unassigned.filter { it.kind.isOffered(features) }.forEach { item ->
                Row(
                    Modifier.fillMaxWidth().padding(vertical = 2.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    PreflightItemLabel(item, Modifier.weight(1f))
                    IconButton(onClick = {
                        fleetScope.launch { preflight.assign(item.id, list) }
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

    CopyChecklistCard(names.toCopy(list), names::name, onCopy)
}

/** Nothing where there is no other list. */
@Composable
private fun CopyChecklistCard(others: List<ChecklistId>, nameOf: (ChecklistId) -> String, onCopy: (ChecklistId) -> Unit) {
    if (others.isEmpty()) return
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            var open by remember { mutableStateOf(false) }
            Box {
                OutlinedButton(onClick = { open = true }) {
                    Text("Copy another checklist…")
                }
                DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
                    others.forEach { other ->
                        DropdownMenuItem(
                            text = { Text(nameOf(other)) },
                            onClick = { open = false; onCopy(other) },
                        )
                    }
                }
            }
            Text(
                "Gives this checklist the other one’s steps, in its order.",
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

/**
 * The checklist opened from the dashboard, which stands in the dashboard's
 * place.  The lines there record what the app sees of every board it hears;
 * [OtherChecklistsRecorder] does it while they are gone.  On iOS the checklist
 * is a sheet and the lines go on under it.
 */
@Composable
internal fun DashboardChecklistScreen(
    list: ChecklistId,
    links: PreflightLinks,
    preflight: PreflightStore,
    profiles: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    fleetScope: CoroutineScope,
    onBack: () -> Unit,
) {
    OtherChecklistsRecorder(list, links, preflight, profiles, syncer, fleetScope)
    PreflightChecklistScreen(list, links, preflight, profiles, syncer, fleetScope, onBack)
}

/**
 * Keeps the run of every board that is heard, but for the one of [open], which
 * its own screen records: a second board's liftoff, or a step of it that goes
 * bad on the pad, must not be missed because the first one's list is up.
 */
@Composable
private fun OtherChecklistsRecorder(
    open: ChecklistId,
    links: PreflightLinks,
    preflight: PreflightStore,
    profiles: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    fleetScope: CoroutineScope,
) {
    val master by preflight.master.collectAsState()
    val configs by preflight.configs.collectAsState()
    val boards by profiles.boards.collectAsState()
    val others = boards.mapNotNull { (unitId, board) -> board.rocketId?.let { ChecklistId(it, unitId) } }
        .filter { it != open && it in configs }
    for (list in others) {
        key(list) {
            if (rememberLinkTo(list, profiles, links) != null) {
                val config = configs[list]
                val items = PreflightChecklist.effectiveItems(master, config)
                val ctx = preflightReading(list, profiles, links, syncer)
                PreflightRunRecorder(PreflightChecklist.observe(items, config, ctx), list, preflight, fleetScope)
            }
        }
    }
}

// ── On the dashboard ────────────────────────────────────────────────────

/** A board as the dashboard shows it: [device], and through a base station the board ID heard. */
internal data class BoardLink(val device: FleetDevice<DeviceSession>, val boardId: Int? = null)

/** What the dashboard needs for the checklists of the boards on it. */
internal class DashboardChecklists(
    /** Every link on this dashboard: a line reads its board's own. */
    val links: PreflightLinks,
    val preflight: PreflightStore,
    val profiles: RocketProfileStore,
    val syncer: ActiveRocketSyncer?,
    val fleetScope: CoroutineScope,
    val onOpen: (list: ChecklistId, deviceId: String) -> Unit,
) {
    /** [ChecklistLine] of the board that [link] names. */
    @Composable
    fun Line(link: BoardLink) =
        ChecklistLine(link.device.session, link.boardId, links, preflight, profiles, syncer) {
            onOpen(it, link.device.deviceId)
        }

    /**
     * [ChecklistRecord] of [rocket]'s board.  With its pinned row, so for every
     * rocket: another board can pass a check while this one is on screen.
     */
    @Composable
    fun Record(rocket: RocketSubject, station: FleetDevice<DeviceSession>?) {
        val direct = rocket.direct
        val relay = rocket.relays.firstOrNull { it.baseStation.deviceId == station?.deviceId }
        if (direct != null) {
            ChecklistRecord(direct.session, null, links, preflight, profiles, syncer, fleetScope)
        } else if (relay != null) {
            ChecklistRecord(
                relay.baseStation.session, relay.remote.rocketId, links, preflight, profiles, syncer, fleetScope,
            )
        }
    }
}

/**
 * The checklist of the board on screen, in the Readiness card: how far it
 * is, and a tap opens it.  It never changes the verdict (design decision
 * 2026-08-22: sensor health owns that).
 *
 * The board is the link's own ([com.tinkerbug.tinkerrocket.session.rocketNamed]),
 * never "the active rocket's": that is the one whose settings are synced,
 * and under another board, a board in no rocket, a base station following
 * someone else or the Virtual Rocket this line used to tick and un-tick the
 * active rocket's list with their telemetry.  What it renders, and when
 * nothing, is [checklistLine].
 *
 * A board ID that looks shared still names its board here while one of the
 * person's boards is on it, so the line stays and the checklist opens (hand
 * ticks, and the reason its auto steps are paused); the reading below goes
 * through [rememberLinkTo], which reads nothing then.  When a base station
 * names none because it cannot choose between two of the person's boards,
 * and one of them has a checklist, the line says why.
 *
 * A tap hands [onOpen] the list, as the iOS row does.  The checklist it
 * opens is that board's from then on: a base station that moves on to
 * another board must not turn the list under the operator's thumb into that
 * board's, and the list stays up when the link drops
 * (DashboardToolHost.kt).
 */
@Composable
internal fun ChecklistLine(
    session: DeviceSession,
    /** Through a base station: the board heard on this ID; null for the one it follows. */
    boardId: Int?,
    links: PreflightLinks,
    preflight: PreflightStore,
    profiles: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    onOpen: (ChecklistId) -> Unit,
) {
    val line = rememberChecklistLine(session, boardId, links, preflight, profiles) ?: return
    if (line is PreflightLine.CannotTell) {
        Text(line.why, style = MaterialTheme.typography.bodySmall, color = TrTheme.colors.rowCaution)
        return
    }
    val list = (line as PreflightLine.Progress).list
    key(list) {
        val master by preflight.master.collectAsState()
        val configs by preflight.configs.collectAsState()
        val config = configs[list]
        // The same reading the checklist screen shows, through the same link.
        val progress = PreflightChecklist.progress(
            PreflightChecklist.effectiveItems(master, config), config, preflightReading(list, profiles, links, syncer),
        )
        val noSteps = progress.total == 0
        val quiet = MaterialTheme.colorScheme.onSurfaceVariant
        val color = if (noSteps || progress.isComplete) quiet else TrTheme.colors.rowCaution
        Row(
            Modifier.clickable { onOpen(list) },
            horizontalArrangement = Arrangement.spacedBy(4.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Icon(
                if (progress.isComplete) Icons.Filled.CheckCircle else Icons.Outlined.Circle, null,
                Modifier.size(16.dp), tint = if (progress.isComplete) TrTheme.colors.statusOk else color,
            )
            Text(
                when {
                    noSteps -> "Checklist: no steps yet"
                    progress.isComplete -> "Checklist complete"
                    else -> "Checklist ${progress.done}/${progress.total}"
                } + " ›",
                style = MaterialTheme.typography.labelLarge, color = color,
            )
        }
    }
}

/** Keeps the record of what the checklist of that board was seen to do; it draws nothing. */
@Composable
internal fun ChecklistRecord(
    session: DeviceSession,
    boardId: Int?,
    links: PreflightLinks,
    preflight: PreflightStore,
    profiles: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    fleetScope: CoroutineScope,
) {
    val line = rememberChecklistLine(session, boardId, links, preflight, profiles)
    val list = (line as? PreflightLine.Progress)?.list ?: return
    key(list) {
        val master by preflight.master.collectAsState()
        val configs by preflight.configs.collectAsState()
        val config = configs[list]
        val seen = PreflightChecklist.observe(
            PreflightChecklist.effectiveItems(master, config), config, preflightReading(list, profiles, links, syncer),
        )
        PreflightRunRecorder(seen, list, preflight, fleetScope)
    }
}

// ── What the lists are called ───────────────────────────────────────────

/** The checklists there are and what they are called, as the stores stand. */
internal class ChecklistNames(
    private val rockets: List<Rocket>,
    private val boards: Map<String, BoardRecord>,
    private val known: List<KnownDevice>,
    /** The lists with anything on them ([PreflightStore.listsWithSteps]). */
    private val filled: List<ChecklistId>,
    /** Those with a step to do ([PreflightStore.hasSteps]). */
    private val withSteps: Set<ChecklistId>,
) {
    fun rocket(list: ChecklistId): String = rockets.firstOrNull { it.id == list.rocketId }?.name ?: "Rocket"

    fun board(list: ChecklistId): String? = list.unitId?.let { boardName(it, known) }

    /** What the board of this list has, or the boards of its rocket. */
    fun features(list: ChecklistId): AppFeatures = AppFeatures.ofRocket(
        currentEdition,
        (list.unitId?.let(::listOf) ?: boardsIn(list.rocketId, boards).keys).map { boardFamily(it, known) },
    )

    /**
     * A list by its rocket, and by its board where the rocket has another one
     * ([BoardText.checklistName]).
     */
    fun name(list: ChecklistId): String {
        val owners = boardsIn(list.rocketId, boards).keys +
            filled.filter { it.rocketId == list.rocketId }.map { it.unitId }
        return BoardText.checklistName(rocket(list), board(list), others = owners.any { it != list.unitId })
    }

    /**
     * The checklists of a rocket: one for each board in it, and its own while
     * there is none, or while that one has steps that no board took.
     */
    fun of(rocketId: UUID): List<ChecklistId> {
        val own = ChecklistId(rocketId)
        val lists = boardsIn(rocketId, boards).keys.map { ChecklistId(rocketId, it) }
        return if (lists.isEmpty() || own in withSteps) lists + own else lists
    }

    /**
     * The lists that [list] can be made a copy of, in the order of the rockets
     * and by name in each: with steps, any rocket's and any board's, one that
     * has left its rocket too.
     */
    fun toCopy(list: ChecklistId): List<ChecklistId> = rockets.flatMap { rocket ->
        filled.filter { it.rocketId == rocket.id && it != list }
            .sortedWith(compareBy({ board(it).orEmpty() }, { it.unitId.orEmpty() }))
    }
}

@Composable
internal fun rememberChecklistNames(
    profiles: RocketProfileStore,
    preflight: PreflightStore,
    knownDevices: KnownDeviceStore?,
): ChecklistNames {
    val rockets by profiles.rockets.collectAsState()
    val boards by profiles.boards.collectAsState()
    val known = knownDevices?.devices?.collectAsState()?.value.orEmpty()
    // Collected only to re-read when they change.
    val master by preflight.master.collectAsState()
    val configs by preflight.configs.collectAsState()
    return remember(rockets, boards, known, master, configs) {
        val filled = preflight.listsWithSteps()
        ChecklistNames(rockets, boards, known, filled, filled.filter(preflight::hasSteps).toSet())
    }
}

// ── Pieces ──────────────────────────────────────────────────────────────

/**
 * Where the checklist screens look for a board's link: every session the app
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
 * What the dashboard says of the checklist of the board heard on [session]
 * ([checklistLine]), re-read as anything it goes by changes.
 */
@Composable
private fun rememberChecklistLine(
    session: DeviceSession,
    boardId: Int?,
    links: PreflightLinks,
    preflight: PreflightStore,
    profiles: RocketProfileStore,
): PreflightLine? {
    val connected by session.isConnected.collectAsState()
    val identity by session.identity.collectAsState()
    val focus by session.focusRocketId.collectAsState()
    val remotes by session.remoteRockets.collectAsState()
    val configs by preflight.configs.collectAsState()
    // Collected only to re-read when they change.
    val master by preflight.master.collectAsState()
    val boards by profiles.boards.collectAsState()
    val settings by profiles.profiles.collectAsState()
    val rockets by profiles.rockets.collectAsState()
    val registry = links.knownDevices?.devices?.collectAsState()?.value
    val heard = boardId ?: focus
    // Re-asked with every relayed frame (`remotes` changes with each).
    val shared = boardIdShared(session, heard)
    val line = remember(
        links.virtual, identity, heard, remotes, configs, master, boards, settings, rockets, registry, shared,
    ) {
        checklistLine(
            identity, heard, remotes, profiles, links.knownDevices, shared, links.virtual,
            configs.keys, preflight::hasSteps,
        )
    }
    return line.takeIf { connected || it !is PreflightLine.CannotTell }
}

/** The link that speaks for a checklist's board, and the board with its rocket as that link names them. */
private class SpeakingLink(val session: DeviceSession, val boardId: Int?, val flown: FlownRocket)

/**
 * The one connected link that speaks for the board of [list], in its rocket, or
 * null: the board's own before a base station that hears it (settings and pyro
 * arming never ride LoRa), and of several base stations the one that heard it
 * last.  Every screen reads and records through this one, so two links to one
 * board cannot write its run against each other.  Null too for a rocket's own
 * list, which is no board's.
 */
@Composable
private fun rememberLinkTo(
    list: ChecklistId,
    profiles: RocketProfileStore,
    links: PreflightLinks,
): SpeakingLink? {
    var own: SpeakingLink? = null
    var relay: SpeakingLink? = null
    var relayHeardMs = Long.MIN_VALUE
    for (session in links.sessions) {
        key(session) {
            val connected by session.isConnected.collectAsState()
            val identity by session.identity.collectAsState()
            val remotes by session.remoteRockets.collectAsState()
            // Collected only to re-read when they change.
            val boards by profiles.boards.collectAsState()
            val settings by profiles.profiles.collectAsState()
            val rockets by profiles.rockets.collectAsState()
            val registry = links.knownDevices?.devices?.collectAsState()?.value
            // Re-asked with every relayed frame (`remotes` changes with each).
            val shared = remotes.map { boardIdShared(session, it.rocketId) }
            val speaks = remember(
                list, links.virtual, identity, remotes, boards, settings, rockets, registry, shared,
            ) {
                fun speaking(boardId: Int?, isShared: Boolean) = flownRocket(
                    identity, boardId, remotes, profiles, links.knownDevices, isShared, links.virtual,
                )?.takeIf { it.list == list }?.let { SpeakingLink(session, boardId, it) }

                if (session.isBaseStation) {
                    remotes.mapIndexedNotNull { i, remote -> speaking(remote.rocketId, shared[i]) }
                        .maxByOrNull { link -> remotes.first { it.rocketId == link.boardId }.lastSeenMs }
                } else {
                    speaking(null, false)
                }
            }
            if (connected && speaks != null) {
                if (speaks.boardId == null) {
                    if (own == null) own = speaks
                } else {
                    val heardMs = remotes.first { it.rocketId == speaks.boardId }.lastSeenMs
                    if (heardMs > relayHeardMs) {
                        relay = speaks
                        relayHeardMs = heardMs
                    }
                }
            }
        }
    }
    return own ?: relay
}

/**
 * What the board of [list] is yet to be sent ([owedSettings]), with a link to
 * it or without: its rocket's settings are edited here with nothing connected,
 * too.
 */
@Composable
private fun rememberOwedSettings(
    list: ChecklistId,
    profiles: RocketProfileStore,
    links: PreflightLinks,
): String? {
    val boards by profiles.boards.collectAsState()
    val settings = profiles.profiles.collectAsState().value.firstOrNull { it.id == list.rocketId }
    val registry = links.knownDevices?.devices?.collectAsState()?.value
    return remember(list, boards, registry, settings) {
        owedSettings(list, boards, registry.orEmpty(), settings)
    }
}

/**
 * Why a connected base station that hears the ID of the board of [list] is not
 * read for its auto steps ([checklistPause]), or null.  For the screen to say
 * when no link speaks for the board.
 */
@Composable
private fun rememberChecklistPause(
    list: ChecklistId,
    profiles: RocketProfileStore,
    links: PreflightLinks,
): String? {
    var pause: String? = null
    for (session in links.sessions) {
        key(session) {
            val connected by session.isConnected.collectAsState()
            val identity by session.identity.collectAsState()
            val remotes by session.remoteRockets.collectAsState()
            // Collected only to re-read when they change.
            val boards by profiles.boards.collectAsState()
            val registry = links.knownDevices?.devices?.collectAsState()?.value
            val shared = remotes.map { boardIdShared(session, it.rocketId) }
            val why = remember(list, links.virtual, identity, remotes, boards, registry, shared) {
                remotes.withIndex().firstNotNullOfOrNull { (i, remote) ->
                    checklistPause(
                        list, identity, remote.rocketId, remotes, profiles, links.knownDevices,
                        shared[i], links.virtual,
                    )
                }
            }
            if (connected && pause == null) pause = why
        }
    }
    return pause
}

/**
 * What the auto steps of [list] can see now through its board's link.  With no
 * link that is one thing, a setting that the board is yet to be sent; a context
 * with nothing in it records nothing.
 */
@Composable
private fun preflightReading(
    list: ChecklistId,
    profiles: RocketProfileStore,
    links: PreflightLinks,
    syncer: ActiveRocketSyncer?,
): PreflightAutoContext {
    val owed = rememberOwedSettings(list, profiles, links)
    val link = rememberLinkTo(list, profiles, links)
        ?: return PreflightAutoContext(owedSettings = owed)
    val seen = key(link.session) { preflightContext(link, syncer, links.knownDevices) }
    return seen.copy(
        owedSettings = owed,
        known = profiles.padKnown(
            link.flown.unitId, seen.telemetry, link.session.takeIf { !it.isBaseStation },
            links.knownDevices?.devices?.value.orEmpty(), syncer,
        ),
    )
}

/** The auto evaluation's view of a board through [link], the one that speaks for it. */
@Composable
private fun preflightContext(
    link: SpeakingLink,
    syncer: ActiveRocketSyncer?,
    knownDevices: KnownDeviceStore?,
): PreflightAutoContext {
    val session = link.session
    val flown = link.flown
    val connected by session.isConnected.collectAsState()
    // Of this link's board: the syncer follows one, and what it has done there
    // says nothing about another one of the rocket.  And of this rocket: a board
    // just moved is in it a moment before the syncer gets to it.
    val syncState = syncer?.let { rememberSyncState(it, session, flown.rocketId, knownDevices) } ?: SyncState.Idle
    val rocketConfig by session.rocketConfig.collectAsState()
    val identity by session.identity.collectAsState()
    val direct = !session.isBaseStation
    // What the rocket's board has (a camera port, fins).  On its own link
    // the board says; through a base station it is the board's family as it
    // last reported over Bluetooth (My Devices), never the base
    // station's own, which names no flight computer.  Unknown reads as a board
    // that has everything, as it does on a direct link.
    val features = if (direct) {
        rememberFeatures(session)
    } else {
        val registry = knownDevices?.devices?.collectAsState()?.value
        AppFeatures(currentEdition, boardFamily(flown.unitId, registry.orEmpty()))
    }
    // Only a frame that is this board's, and current (preflightFrame).
    val (frame, heard) = if (direct) {
        val telemetry by session.telemetry.collectAsState()
        val hasTelemetry by session.hasReceivedTelemetry.collectAsState()
        val age by session.telemetryAgeMs.collectAsState()
        preflightFrame(telemetry, hasTelemetry, age)
    } else {
        // Asked again as time passes: a board that goes quiet changes nothing.
        val remotes by session.remoteRockets.collectAsState()
        val now = rememberNowMs()
        remember(remotes, now, link.boardId) { preflightFrame(session, link.boardId) }
    }
    return PreflightAutoContext(
        isConnected = connected,
        hasTelemetry = heard,
        isRelay = !direct,
        telemetry = frame,
        syncState = syncState,
        // Which firmware each computer runs is only known on its own link.
        firmware = if (!direct) null else BoardFirmware.of(
            held = syncer?.settingsHold?.invoke(session) == true,
            runningOc = identity.firmwareVersion, runningFc = identity.fcFirmwareVersion,
        ),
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
 * Writes what the app sees of the board into its list's run, as it changes: auto
 * steps seen good, ones that are not any more, liftoff.  Every composable
 * that evaluates a checklist carries it, with a link or without, so the
 * record keeps up whichever of them is on screen.  [seen] is
 * empty nearly always ([PreflightChecklist.observe]), and the write hops to
 * the fleet dispatcher like every other store mutation.
 */
@Composable
private fun PreflightRunRecorder(
    seen: PreflightObservation,
    list: ChecklistId,
    preflight: PreflightStore,
    fleetScope: CoroutineScope,
) {
    LaunchedEffect(list, seen) {
        if (!seen.isEmpty) fleetScope.launch { preflight.record(seen, list) }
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
 * "Add step" dropdown: a custom step, a heading, and [autoKinds].  The Step
 * Menu shows an auto check it already has as disabled ([usedAutoKinds]); a
 * rocket's list leaves it out, since there it is under Add from Step Menu.
 */
@Composable
private fun PreflightAddMenu(
    label: String,
    autoKinds: List<PreflightItemKind>,
    usedAutoKinds: Set<PreflightItemKind> = emptySet(),
    onCustom: () -> Unit,
    onHeading: () -> Unit,
    onAuto: (PreflightItemKind) -> Unit,
) {
    var open by remember { mutableStateOf(false) }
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
                        "The change shows on every checklist that uses this $noun.",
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
internal fun PreflightAutoRunRow(
    item: PreflightItem,
    state: PreflightAutoState,
    /** [PreflightChecklist.isStop]. */
    stop: Boolean = false,
) {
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
            is PreflightAutoState.Good ->
                Icon(Icons.Filled.CheckCircle, "Verified", tint = tr.statusOk)
            // A flown list is a record: nothing in it is waited for.
            is PreflightAutoState.Held ->
                if (state.note == null) Icon(Icons.Filled.CheckCircle, "Verified", tint = tr.statusOk)
                else Icon(Icons.Outlined.CheckCircle, "Held", tint = tr.statusOk)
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
                    PreflightChecklist.heldText(clock(state.sinceMs), state.note) to quiet
                is PreflightAutoState.Lapsed -> {
                    // Some of the settings step's reasons are sentences already.
                    val stop = if (state.reason.endsWith(".")) "" else "."
                    "${state.reason}$stop Was good ${clock(state.wasGoodMs)}." to tr.statusBad
                }
                is PreflightAutoState.Pending -> state.reason to if (stop) tr.statusBad else tr.statusWarn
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
