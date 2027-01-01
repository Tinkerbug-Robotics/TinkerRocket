package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.relocation.BringIntoViewRequester
import androidx.compose.foundation.relocation.bringIntoViewRequester
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Check
import androidx.compose.material.icons.filled.MoreVert
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Card
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.RadioButton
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
import androidx.compose.runtime.withFrameNanos
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.layout.Layout
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BoardRecord
import com.tinkerbug.tinkerrocket.session.BoardText
import com.tinkerbug.tinkerrocket.session.ChecklistId
import com.tinkerbug.tinkerrocket.session.ConfigGroups
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.KnownDevice
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.PreflightStore
import com.tinkerbug.tinkerrocket.session.PyroChannelText
import com.tinkerbug.tinkerrocket.session.PyroTestText
import com.tinkerbug.tinkerrocket.session.Rocket
import com.tinkerbug.tinkerrocket.session.RocketPick
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.SettingsLimits
import com.tinkerbug.tinkerrocket.session.UnassignReason
import com.tinkerbug.tinkerrocket.session.pyroMain
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.launch
import java.util.UUID

/**
 * Rockets (docs/plans/rockets-and-devices.md, "Screens"): the list of rockets,
 * one rocket's screen (name, notes, settings, recovery, pre-flight checklist,
 * the boards that fly in it), its airframe ([AirframeScreen]), and its
 * settings: the settings screen opened for the rocket, whatever is connected.
 * None of them puts a board in a rocket: that is done on the board's page in
 * My Devices, and in the picker here.
 *
 * Reached from the front page (no device) and from the connected
 * dashboard's rocket button, where [session] is the flight computer connected
 * directly. While it is connected the screen is only the picker
 * ([RocketPickerScreen], user 2026-12-05): its sync section and calibration
 * prompts are at the top of its Settings screen, and "Edit rockets" opens
 * the list.
 *
 * Every store mutation hops to the fleet dispatcher (single-writer contract).
 */
@Composable
fun RocketsNavigator(
    container: AppContainer,
    session: DeviceSession?,
    onBack: () -> Unit,
    initialRocketId: UUID? = null,
) {
    var rocketId by remember { mutableStateOf(initialRocketId) }
    var settingsFor by remember { mutableStateOf<UUID?>(null) }
    var airframeFor by remember { mutableStateOf<UUID?>(null) }
    var openChecklist by remember { mutableStateOf<ChecklistId?>(null) }
    var reverseCastFor by remember { mutableStateOf<UUID?>(null) }
    // With a board connected: the list (rename, delete, rocket pages) is
    // opened from the picker's "Edit rockets", and back returns to the picker.
    var editing by remember { mutableStateOf(false) }
    val store = container.profileStore
    val rockets by store.rockets.collectAsState()
    val known by container.knownDevices.devices.collectAsState()
    val links = rememberBoardLinks(container.fleet)

    // The Reverse Drift Cast, from a rocket's Flight stabilization settings: seeded from
    // that rocket, and reachable offline.
    reverseCastFor?.let { id ->
        DriftCastScreen(container = container, onBack = { reverseCastFor = null }, rocketId = id)
        return
    }
    settingsFor?.let { id ->
        SettingsScreen(
            store = store,
            syncer = container.syncer,
            fleetScope = container.fleetScope,
            knownDevices = container.knownDevices,
            rocketId = id,
            links = links,
            onBack = { settingsFor = null },
            onOpenReverseDriftCast = { reverseCastFor = it },
        )
        return
    }
    airframeFor?.let { id ->
        AirframeScreen(id, store, container.fleetScope, onBack = { airframeFor = null })
        return
    }
    openChecklist?.let { list ->
        // Live against the list's board while a link speaks for it; the
        // screen itself checks that, and shows the list unlinked otherwise.
        PreflightChecklistScreen(
            list = list,
            // The board's own link, wherever these pages were opened from:
            // not the board whose dashboard led here, which may be another's.
            links = rememberPreflightLinks(container.fleet),
            preflight = container.preflightStore,
            profiles = store,
            syncer = container.syncer,
            fleetScope = container.fleetScope,
            onBack = { openChecklist = null },
        )
        return
    }
    rocketId?.let { id ->
        RocketDetailScreen(
            rocketId = id,
            store = store,
            syncer = container.syncer,
            preflight = container.preflightStore,
            knownDevices = container.knownDevices,
            links = links,
            fleetScope = container.fleetScope,
            onOpenSettings = { settingsFor = id },
            onOpenAirframe = { airframeFor = id },
            onOpenChecklist = { openChecklist = it },
            // Opened straight onto this rocket (My Devices): back goes back there.
            onBack = { if (initialRocketId != null) onBack() else rocketId = null },
        )
        return
    }
    val identity by (
        session?.identity ?: kotlinx.coroutines.flow.MutableStateFlow(
            com.tinkerbug.tinkerrocket.session.DeviceIdentity(),
        )
        ).collectAsState()
    val connected by (
        session?.isConnected ?: kotlinx.coroutines.flow.MutableStateFlow(false)
        ).collectAsState()
    val picks = connected && identity.deviceType != BleDeviceType.BASE_STATION
    if (session != null && picks && !editing) {
        BackHandler(onBack = onBack)
        RocketPickerScreen(
            store = store,
            board = rememberBoardToMove(session, container.syncer),
            known = known,
            fleetScope = container.fleetScope,
            onDone = onBack,
            onEdit = { editing = true },
        )
        return
    }
    RocketsListScreen(
        store = store,
        known = known,
        links = links,
        fleetScope = container.fleetScope,
        onOpen = { rocketId = it },
        onBack = { if (picks) editing = false else onBack() },
    )
}

// ── The picker (a board connected directly) ─────────────────────────────

/**
 * The rockets, a check on the one [board] flies in, "New rocket" and "Edit
 * rockets": nothing else (user, 2026-12-05: "just let me pick the rocket I
 * want to fly this board in this time. calibration and other settings can be
 * done once it is picked"). Tapping another rocket asks first
 * ([FlyInRocketDialog]), then moves the board and calls [onDone]. Until the
 * board has said which one it is, there is none to put anywhere. iOS twin:
 * RocketProfileView's picker.
 */
@Composable
internal fun RocketPickerScreen(
    store: RocketProfileStore,
    board: BoardToMove,
    known: List<KnownDevice>,
    fleetScope: CoroutineScope,
    onDone: () -> Unit,
    onEdit: () -> Unit,
) {
    val rockets by store.rockets.collectAsState()
    val boards by store.boards.collectAsState()
    val identified = board.unitId.isNotEmpty()
    val current = boards[board.unitId]?.rocketId
    var pending by remember { mutableStateOf<UUID?>(null) }
    var naming by remember { mutableStateOf(false) }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onDone) { Text("← Back") }
            Text("Choose rocket", style = MaterialTheme.typography.titleLarge)
        }
        Text(
            if (identified) "Fly ${board.name} in" else BoardText.IDENTIFYING,
            style = MaterialTheme.typography.titleSmall,
        )
        rockets.forEach { rocket ->
            PickRow(
                name = rocket.name,
                subtitle = boardsLine(rocket.id, boards, known),
                isCurrent = rocket.id == current,
                enabled = identified,
                onClick = { if (rocket.id == current) onDone() else pending = rocket.id },
            )
        }
        OutlinedButton(onClick = { naming = true }, enabled = identified) { Text("New rocket") }
        SettingsCaption("Its settings are in Settings once it is in a rocket.")
        TextButton(onClick = onEdit) { Text("Edit rockets") }
    }

    rockets.firstOrNull { it.id == pending }?.let { r ->
        FlyInRocketDialog(
            board = board,
            rocket = r,
            store = store,
            onDismiss = { pending = null },
            onConfirm = {
                pending = null
                fleetScope.launch { store.moveBoard(board.unitId, r.id) }
                onDone()
            },
        )
    }
    if (naming) {
        FlyInNewRocketDialog(
            board = board,
            store = store,
            onDismiss = { naming = false },
            onConfirm = { name ->
                naming = false
                fleetScope.launch { store.moveBoard(board.unitId, store.addRocket(name).id) }
                onDone()
            },
        )
    }
}

/** The question before a board goes in another rocket: what that does to it is said first. */
@Composable
private fun FlyInRocketDialog(
    board: BoardToMove,
    rocket: Rocket,
    store: RocketProfileStore,
    onDismiss: () -> Unit,
    onConfirm: () -> Unit,
) {
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text(BoardText.moveTitle(board.name, rocket.name)) },
        text = {
            Text(
                moveMessage(board, RocketPick.Existing(rocket.id), store).orEmpty(),
                Modifier.verticalScroll(rememberScrollState()),
            )
        },
        confirmButton = { TextButton(onClick = onConfirm) { Text("Fly here") } },
        dismissButton = { TextButton(onClick = onDismiss) { Text("Cancel") } },
    )
}

/** The same for a new rocket, which is named here. */
@Composable
private fun FlyInNewRocketDialog(
    board: BoardToMove,
    store: RocketProfileStore,
    onDismiss: () -> Unit,
    onConfirm: (name: String) -> Unit,
) {
    var name by remember { mutableStateOf(board.rocketName) }
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("Name the rocket ${board.name} flies in") },
        text = {
            Column(Modifier.verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                NewRocketName(name) { name = it }
                SettingsCaption(moveMessage(board, RocketPick.New, store).orEmpty())
            }
        },
        confirmButton = {
            TextButton(enabled = RocketPick.New.isComplete(name), onClick = { onConfirm(name) }) { Text("Fly here") }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text("Cancel") } },
    )
}

@Composable
private fun PickRow(name: String, subtitle: String, isCurrent: Boolean, enabled: Boolean, onClick: () -> Unit) {
    Card(Modifier.fillMaxWidth()) {
        Row(
            Modifier
                .fillMaxWidth()
                .clickable(enabled = enabled, onClick = onClick)
                .padding(12.dp)
                .alpha(if (enabled) 1f else 0.4f),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Column(Modifier.weight(1f)) {
                Text(name, style = MaterialTheme.typography.titleMedium)
                Text(
                    subtitle,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            if (isCurrent) {
                Icon(
                    Icons.Filled.Check,
                    contentDescription = "Flies in this rocket now",
                    tint = MaterialTheme.colorScheme.primary,
                )
            }
        }
    }
}

// ── The list ────────────────────────────────────────────────────────────

@Composable
internal fun RocketsListScreen(
    store: RocketProfileStore,
    known: List<KnownDevice>,
    /** The flight computers connected directly, by hardware ID ([rememberBoardLinks]). */
    links: Map<String, DeviceSession>,
    fleetScope: CoroutineScope,
    onOpen: (UUID) -> Unit,
    onBack: () -> Unit,
) {
    BackHandler(onBack = onBack)
    val rockets by store.rockets.collectAsState()
    val boards by store.boards.collectAsState()

    var adding by remember { mutableStateOf(false) }
    var renaming by remember { mutableStateOf<Rocket?>(null) }
    var deleting by remember { mutableStateOf<Rocket?>(null) }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text("Rockets", style = MaterialTheme.typography.titleLarge)
        }

        if (rockets.isEmpty()) {
            SettingsCaption(
                "No rockets yet. Add one, or pick “New rocket” when setting up a new board.",
            )
        }
        rockets.forEach { rocket ->
            RocketRow(
                rocket = rocket,
                subtitle = boardsLine(rocket.id, boards, known),
                connectedHere = boardsIn(rocket.id, boards).keys.any { it in links },
                onClick = { onOpen(rocket.id) },
                onRename = { renaming = rocket },
                onDuplicate = { fleetScope.launch { store.duplicateRocket(rocket.id) } },
                onDelete = { deleting = rocket },
            )
        }
        OutlinedButton(onClick = { adding = true }) { Text("Add rocket") }
        if (rockets.isNotEmpty()) {
            SettingsCaption("Each rocket keeps its settings, recovery numbers and checklists.")
        }
    }

    if (adding) {
        SettingsTextPromptDialog(
            title = "Name this rocket",
            initial = "",
            onDismiss = { adding = false },
            onConfirm = { name ->
                adding = false
                if (name.isNotBlank()) {
                    fleetScope.launch {
                        val r = store.addRocket(name.trim())
                        kotlinx.coroutines.withContext(kotlinx.coroutines.Dispatchers.Main) { onOpen(r.id) }
                    }
                }
            },
        )
    }
    renaming?.let { r ->
        SettingsTextPromptDialog(
            title = "Rename rocket",
            initial = r.name,
            onDismiss = { renaming = null },
            onConfirm = { name ->
                renaming = null
                if (name.isNotBlank()) fleetScope.launch { store.renameRocket(r.id, name.trim()) }
            },
        )
    }
    deleting?.let { r ->
        DeleteRocketDialog(r, onDismiss = { deleting = null }) {
            deleting = null
            fleetScope.launch { store.deleteRocket(r.id) }
        }
    }
}

@Composable
private fun RocketRow(
    rocket: Rocket,
    subtitle: String,
    connectedHere: Boolean,
    onClick: () -> Unit,
    onRename: () -> Unit,
    onDuplicate: () -> Unit,
    onDelete: () -> Unit,
) {
    var menu by remember { mutableStateOf(false) }
    Card(Modifier.fillMaxWidth()) {
        Row(
            Modifier.fillMaxWidth().clickable(onClick = onClick).padding(start = 12.dp, top = 8.dp, bottom = 8.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Column(Modifier.weight(1f)) {
                Text(rocket.name, style = MaterialTheme.typography.titleMedium)
                Text(
                    subtitle,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                if (connectedHere) {
                    Text(
                        "The connected board flies in this rocket",
                        style = MaterialTheme.typography.bodySmall,
                        color = TrTheme.colors.statusConnected,
                    )
                }
            }
            Box {
                IconButton(onClick = { menu = true }) {
                    Icon(Icons.Filled.MoreVert, contentDescription = "Rocket actions")
                }
                DropdownMenu(expanded = menu, onDismissRequest = { menu = false }) {
                    DropdownMenuItem(text = { Text("Rename…") }, onClick = { menu = false; onRename() })
                    DropdownMenuItem(text = { Text("Duplicate") }, onClick = { menu = false; onDuplicate() })
                    DropdownMenuItem(
                        text = { Text("Delete…", color = MaterialTheme.colorScheme.error) },
                        onClick = { menu = false; onDelete() },
                    )
                }
            }
        }
    }
}

@Composable
private fun DeleteRocketDialog(rocket: Rocket, onDismiss: () -> Unit, onConfirm: () -> Unit) {
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("Delete “${rocket.name}”?") },
        text = {
            Text(
                "Deletes its settings and its checklists. Its boards become unassigned; nothing on them " +
                    "changes. This can't be undone.",
            )
        },
        confirmButton = {
            TextButton(onClick = onConfirm) { Text("Delete", color = MaterialTheme.colorScheme.error) }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text("Cancel") } },
    )
}

// ── One rocket ──────────────────────────────────────────────────────────

/** Its name, notes, settings, airframe, recovery numbers and checklists, and the boards that fly in it, which it does not assign. */
@Composable
internal fun RocketDetailScreen(
    rocketId: UUID,
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    preflight: PreflightStore,
    knownDevices: KnownDeviceStore,
    /** The flight computers connected directly, by hardware ID ([rememberBoardLinks]). */
    links: Map<String, DeviceSession>,
    fleetScope: CoroutineScope,
    onOpenSettings: () -> Unit,
    onOpenAirframe: () -> Unit,
    onOpenChecklist: (ChecklistId) -> Unit,
    onBack: () -> Unit,
) {
    BackHandler(onBack = onBack)
    val rockets by store.rockets.collectAsState()
    val profiles by store.profiles.collectAsState()
    val boards by store.boards.collectAsState()
    val known by knownDevices.devices.collectAsState()

    val rocket = rockets.firstOrNull { it.id == rocketId }
    var renaming by remember { mutableStateOf(false) }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).navigationBarsPadding().padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        SideBySide {
            TextButton(onClick = onBack) { Text("← Back") }
            Text(rocket?.name ?: "Rocket", style = MaterialTheme.typography.titleLarge, modifier = Modifier.weight(1f))
            if (rocket != null) TextButton(onClick = { renaming = true }) { Text("Rename") }
        }
        if (rocket == null) {
            Text("This rocket was deleted.", color = MaterialTheme.colorScheme.onSurfaceVariant)
            return@Column
        }
        ChangesUnsavedLine(store)

        SettingsSectionCard("Notes") {
            SettingsTextField("Notes", rocket.notes, Modifier.fillMaxWidth()) { s ->
                fleetScope.launch { store.updateRocket(rocket.id) { it.copy(notes = s) } }
            }
        }

        val here = boardsIn(rocket.id, boards)
        val settings = profiles.firstOrNull { it.id == rocket.id }
        val families = here.keys.map { boardFamily(it, known) }
        SettingsNavCard(
            "Rocket Settings",
            BoardText.settingsCaption(
                owned = settings?.ownedGroups.orEmpty(),
                edition = currentEdition,
                families = families,
            ),
            onOpenSettings,
        )
        // Where its settings have the gains that come of it (AppFeatures.finControl).
        if (AppFeatures.ofRocket(currentEdition, families).finControl) {
            SettingsNavCard(AirframeCopy.TITLE, AirframeCopy.CAPTION, onOpenAirframe)
        }

        // What each channel does in flight, to read back before a flight; they
        // are changed under Rocket Settings (#2157).
        SettingsSectionCard("Pyro channels") {
            val units = LocalUnitSystem.current
            if (settings == null || ConfigGroup.PYRO !in settings.ownedGroups) {
                SettingsCaption(BoardText.PYRO_NOT_SET)
            } else {
                settings.pyroChannels.forEachIndexed { i, c ->
                    Box(Modifier.semantics(mergeDescendants = true) {}) {
                        SummaryRow(
                            PyroChannelText.title(i + 1), PyroTestText.trigger(c, units),
                            refused = PyroTriggerRule.anyRefused(listOf(c)),
                        )
                    }
                }
            }
        }

        RocketRecoverySection(rocket, main = settings?.pyroMain) { mutate ->
            fleetScope.launch { store.updateRocket(rocket.id, mutate) }
        }

        SettingsSectionCard("Preflight Checklist") {
            ChecklistRows(rocket.id, title = null, store, preflight, knownDevices, onOpenChecklist)
        }

        SettingsSectionCard("Boards") {
            if (here.isEmpty()) SettingsCaption("No boards fly in this rocket yet.")
            here.forEach { (unit, board) ->
                key(unit) {
                    val waiting = waitingToSend(waitingGroups(unit, board, known), settings)
                    // Connected, it is sent that by itself, unless another board is the synced one.
                    val state = links[unit]?.takeIf { waiting != null }?.let { rememberSyncState(syncer, it, knownDevices) }
                    BoardRow(
                        name = boardName(unit, known),
                        label = BoardText.boardLabel(boardFamily(unit, known)),
                        connected = unit in links,
                        waiting = listOfNotNull(waiting, (state as? ActiveRocketSyncer.SyncState.OtherBoard)?.text),
                    )
                }
            }
            SettingsCaption(
                "A board's rocket is picked on its page in My Devices, or from the dashboard while it is connected.",
            )
        }
    }

    if (renaming && rocket != null) {
        SettingsTextPromptDialog(
            title = "Rename rocket",
            initial = rocket.name,
            onDismiss = { renaming = false },
            onConfirm = { name ->
                renaming = false
                if (name.isNotBlank()) fleetScope.launch { store.renameRocket(rocket.id, name.trim()) }
            },
        )
    }
}

/**
 * A board on its rocket's page, read as one: there is nothing to tap.
 * [waiting]: what it is yet to be sent, and what keeps it from that, a line each.
 */
@Composable
private fun BoardRow(name: String, label: String, connected: Boolean, waiting: List<String>) {
    Row(
        Modifier.fillMaxWidth().padding(vertical = 6.dp).semantics(mergeDescendants = true) { },
        horizontalArrangement = Arrangement.spacedBy(12.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        DeviceTypeBadge(BleDeviceType.ROCKET)
        Column(Modifier.weight(1f)) {
            SideBySide {
                Text(name, Modifier.padding(end = 8.dp), style = MaterialTheme.typography.bodyLarge)
                if (connected) {
                    Text(
                        "Connected",
                        style = MaterialTheme.typography.bodySmall,
                        color = TrTheme.colors.statusConnected,
                    )
                }
            }
            Text(
                label,
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
            for (line in waiting) {
                Text(line, style = MaterialTheme.typography.bodySmall, color = TrTheme.colors.statusWarn)
            }
        }
    }
}

// ── Choosing a board's rocket ───────────────────────────────────────────

/** A flight computer that is to go in a rocket, as the words that say what that does need it ([moveMessage]). */
internal data class BoardToMove(
    /** Empty until the board has said which one it is. */
    val unitId: String,
    /** Empty when it was never given one. */
    val givenName: String,
    val family: BoardFamily?,
    /** It is connected directly. */
    val connected: Boolean,
    /** It takes settings now ([rememberCanTakeSettings]). */
    val canTake: Boolean,
) {
    val name: String get() = BoardText.boardName(givenName, unitId)

    /** What a rocket made for it is called until the user names it. */
    val rocketName: String get() = givenName.ifEmpty { "Rocket ${unitId.takeLast(4)}" }
}

/** The flight computer on [session]. */
@Composable
internal fun rememberBoardToMove(session: DeviceSession, syncer: ActiveRocketSyncer): BoardToMove {
    val identity by session.identity.collectAsState()
    val connected by session.isConnected.collectAsState()
    return BoardToMove(
        identity.unitId, identity.unitName, session.boardFamily, connected, rememberCanTakeSettings(syncer, session),
    )
}

/**
 * What putting [board] in the rocket of [pick] does, as the app knows it now
 * ([BoardText.moveMessage]); of the rocket it flies in only that it does.  A
 * new rocket has nothing set yet: it only reads.  Null for no rocket, and for
 * one that is gone.
 */
@Composable
internal fun moveMessage(board: BoardToMove, pick: RocketPick, store: RocketProfileStore): String? {
    val rockets by store.rockets.collectAsState()
    val profiles by store.profiles.collectAsState()
    val boards by store.boards.collectAsState()
    val units = LocalUnitSystem.current
    fun message(rocketId: UUID?, rocket: String, settings: RocketProfile?, otherBoards: Boolean): String {
        val calibrated = store.magCalElsewhere(board.unitId, rocketId)
        return BoardText.moveMessage(
            rocket = rocket,
            owned = settings?.ownedGroups.orEmpty(),
            family = board.family,
            pyro = settings?.pyroChannels.orEmpty(),
            notSent = notSent(settings?.ownedGroups.orEmpty(), settings),
            connected = board.connected,
            canTake = board.canTake,
            otherBoards = otherBoards,
            calibratedElsewhere = calibrated.isElsewhere,
            calibratedIn = calibrated.rocket,
            units = units,
        )
    }
    return when (pick) {
        RocketPick.Unassigned -> null
        RocketPick.New -> message(null, BoardText.NEW_ROCKET, settings = null, otherBoards = false)
        is RocketPick.Existing -> rockets.firstOrNull { it.id == pick.rocketId }?.let { rocket ->
            val here = boardsIn(rocket.id, boards).keys
            if (board.unitId in here) {
                BoardText.alreadyIn(board.name)
            } else {
                message(
                    rocket.id, rocket.name, profiles.firstOrNull { it.id == rocket.id }, otherBoards = here.isNotEmpty(),
                )
            }
        }
    }
}

/** Under the rockets where a board that is in none is given one: what the choice does, once there is one. */
@Composable
internal fun RocketChoiceCaption(board: BoardToMove, pick: RocketPick?, store: RocketProfileStore) =
    SettingsCaption(
        listOfNotNull("The rocket this board flies in.", pick?.let { moveMessage(board, it, store) })
            .joinToString(" "),
    )

/**
 * The rockets, one to choose, with a check on the one the board is in; then
 * "Unassigned" where [canUnassign], and "New rocket", which is named where the
 * choice is explained ([NewRocketName]).  [selected] null = nothing chosen yet
 * ("Choose…"): the caller keeps its confirm disabled until the user picks
 * ([RocketPick.default] never guesses).
 */
@Composable
internal fun RocketChoice(
    rockets: List<Rocket>,
    selected: RocketPick?,
    onSelect: (RocketPick) -> Unit,
    current: UUID? = null,
    canUnassign: Boolean = false,
) {
    Column {
        if (selected == null) SettingsCaption("Choose…")
        rockets.forEach { r ->
            ChoiceRow(
                r.name, selected == RocketPick.Existing(r.id),
                now = "Flies in this rocket now".takeIf { r.id == current },
            ) { onSelect(RocketPick.Existing(r.id)) }
        }
        if (canUnassign) {
            ChoiceRow(
                BoardText.UNASSIGNED, selected == RocketPick.Unassigned,
                now = "In no rocket now".takeIf { current == null },
            ) { onSelect(RocketPick.Unassigned) }
        }
        ChoiceRow("New rocket", selected == RocketPick.New) { onSelect(RocketPick.New) }
    }
}

/**
 * One of [RocketChoice], and of the setup dialog's networks.  [now]: that it is
 * how the board flies at the moment, which the check says.
 */
@Composable
internal fun ChoiceRow(text: String, selected: Boolean, now: String? = null, onSelect: () -> Unit) {
    val intoView = remember { BringIntoViewRequester() }
    var tapped by remember { mutableStateOf(false) }
    // The list opens at the board's own rocket, and keeps what is picked in
    // view: the words for it take some of the list's room, a frame later.
    LaunchedEffect(selected) {
        if (selected && (now != null || tapped)) {
            withFrameNanos { }
            intoView.bringIntoView()
        }
    }
    Row(
        Modifier.fillMaxWidth().heightIn(min = 48.dp).bringIntoViewRequester(intoView)
            .selectable(selected = selected, role = Role.RadioButton) { tapped = true; onSelect() },
        verticalAlignment = Alignment.CenterVertically,
    ) {
        RadioButton(selected = selected, onClick = null)
        Text(text, Modifier.weight(1f).padding(horizontal = 8.dp), color = MaterialTheme.colorScheme.onSurface)
        now?.let { Icon(Icons.Filled.Check, contentDescription = it, tint = MaterialTheme.colorScheme.primary) }
    }
}

/** What "New rocket" is to be called. */
@Composable
internal fun NewRocketName(name: String, onName: (String) -> Unit) {
    OutlinedTextField(
        value = name,
        onValueChange = onName,
        singleLine = true,
        label = { Text("Rocket name") },
        modifier = Modifier.fillMaxWidth(),
    )
}

/** A complete choice: an existing rocket, none, or New rocket with a name. */
internal fun RocketPick?.isComplete(newName: String): Boolean = when (this) {
    null -> false
    is RocketPick.Existing, RocketPick.Unassigned -> true
    RocketPick.New -> newName.isNotBlank()
}

/**
 * A dialog's body: [choices] scroll, and what the chosen one does ([words], if
 * there is any) stays in view under them.  The words get what the choices
 * leave, and at least 60% of the height: with large text they scroll, too, from
 * the top again for another [chosen].
 */
@Composable
internal fun ChoicesOverWords(
    chosen: Any?,
    words: (@Composable ColumnScope.() -> Unit)?,
    choices: @Composable ColumnScope.() -> Unit,
) {
    Layout(
        content = {
            Column(
                Modifier.verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(8.dp),
                content = choices,
            )
            if (words != null) {
                Column {
                    HorizontalDivider()
                    Column(
                        Modifier.verticalScroll(key(chosen) { rememberScrollState() }).padding(top = 8.dp),
                        verticalArrangement = Arrangement.spacedBy(6.dp),
                        content = words,
                    )
                }
            }
        },
    ) { parts, constraints ->
        // The dialog is as high as this, and may measure it again at that
        // height: it has to come out the same.
        val room = constraints.copy(minHeight = 0)
        val left = room.maxHeight - parts[0].maxIntrinsicHeight(room.maxWidth)
        val under = parts.getOrNull(1)?.measure(room.copy(maxHeight = maxOf(left, room.maxHeight * 6 / 10)))
        val list = parts[0].measure(room.copy(maxHeight = room.maxHeight - (under?.height ?: 0)))
        layout(maxOf(list.width, under?.width ?: 0), list.height + (under?.height ?: 0)) {
            list.place(0, 0)
            under?.place(0, list.height)
        }
    }
}

/**
 * The rocket [board] flies in, to change ("Change rocket", on the board's page
 * and in its settings) or to say, where the app asks for a board that is in
 * none ([asks], "Which rocket is <board> in?").  It is its own confirm: under
 * the rockets stands what the chosen one does to the board, pyro channels
 * included.  Nothing is chosen for the user except what the board is in now,
 * or New rocket when there are no rockets.
 */
@Composable
internal fun ChangeRocketDialog(
    board: BoardToMove,
    store: RocketProfileStore,
    fleetScope: CoroutineScope,
    /** Something was chosen; the board is moved in the background. */
    onDone: () -> Unit,
    /** Closed without a choice. */
    onDismiss: () -> Unit = onDone,
    dismissLabel: String = "Cancel",
    asks: Boolean = false,
    /** "Unassigned" can be chosen, too; called before [onDone] when it was. */
    onUnassign: (() -> Unit)? = null,
) {
    val rockets by store.rockets.collectAsState()
    val boards by store.boards.collectAsState()
    val current = rockets.firstOrNull { it.id == boards[board.unitId]?.rocketId }
    var selected by remember(board.unitId) {
        mutableStateOf(
            if (onUnassign != null && current == null) {
                RocketPick.Unassigned
            } else {
                RocketPick.default(current?.id, rockets.size)
            },
        )
    }
    var newName by remember(board.unitId) { mutableStateOf(board.rocketName) }
    // A rocket that was deleted meanwhile is no choice any more.
    val picked = (selected as? RocketPick.Existing)?.let { p -> rockets.firstOrNull { it.id == p.rocketId } }
    val pick = selected.takeUnless { it is RocketPick.Existing && picked == null }
    val leaves = current.takeIf { pick == RocketPick.Unassigned }
    val stays = if (pick == RocketPick.Unassigned) current == null else picked != null && picked.id == current?.id
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text(if (asks) "Which rocket is ${board.name} in?" else "Change rocket") },
        text = {
            ChoicesOverWords(
                chosen = pick,
                words = {
                    if (pick == RocketPick.New) NewRocketName(newName) { newName = it }
                    if (asks) {
                        RocketChoiceCaption(board, pick, store)
                    } else {
                        val question = when {
                            stays -> null
                            leaves != null -> BoardText.unassignTitle(board.name, leaves.name)
                            else -> picked?.let { BoardText.moveTitle(board.name, it.name) }
                        }
                        question?.let {
                            Text(
                                it,
                                style = MaterialTheme.typography.titleSmall,
                                color = MaterialTheme.colorScheme.onSurface,
                            )
                        }
                        SettingsCaption(
                            leaves?.let { BoardText.unassignMessage(it.name) }
                                ?: pick?.let { moveMessage(board, it, store) }
                                ?: erasedText(board.unitId, store)
                                ?: BoardText.rocketCaption(null),
                        )
                    }
                },
            ) {
                if (asks) SettingsCaption(whyUnassigned(board.unitId, store))
                RocketChoice(rockets, pick, { selected = it }, current?.id, onUnassign != null)
            }
        },
        confirmButton = {
            TextButton(
                enabled = pick.isComplete(newName) && !stays,
                onClick = {
                    if (pick == RocketPick.Unassigned) onUnassign?.invoke()
                    onDone()
                    fleetScope.launch {
                        when (pick) {
                            is RocketPick.Existing -> store.moveBoard(board.unitId, pick.rocketId)
                            RocketPick.New -> store.moveBoard(board.unitId, store.addRocket(newName).id)
                            RocketPick.Unassigned -> store.unassignBoard(board.unitId)
                            null -> Unit
                        }
                    }
                },
            ) { Text(if (leaves != null) "Unassign" else "Fly here") }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text(dismissLabel) } },
    )
}

/** Why the board [unitId] is in no rocket, when the app knows, else what that means for it. */
@Composable
private fun whyUnassigned(unitId: String, store: RocketProfileStore): String =
    erasedText(unitId, store) ?: rememberLastRocket(unitId, store)?.let { BoardText.lastIn(it.name) } ?: BoardText.NO_ROCKET

/**
 * That the board [unitId] is in no rocket because its flight computer came
 * without settings ([UnassignReason.ERASED]); null when it is not.  It takes the
 * place of what is said of any other board in no rocket, which keeps its own.
 */
@Composable
internal fun erasedText(unitId: String, store: RocketProfileStore): String? {
    val last = rememberLastRocket(unitId, store)
    return if (store.unassignReason(unitId) == UnassignReason.ERASED) BoardText.erased(last?.name) else null
}

/** The rocket the board [unitId] was last in, when it is in none and that one is still there. */
@Composable
internal fun rememberLastRocket(unitId: String, store: RocketProfileStore): Rocket? {
    val rockets by store.rockets.collectAsState()
    val boards by store.boards.collectAsState()
    val last = boards[unitId]?.lastRocketId ?: return null
    return rockets.firstOrNull { it.id == last }
}

// ── Pieces ──────────────────────────────────────────────────────────────

internal fun boardName(unitId: String, known: List<KnownDevice>): String =
    BoardText.boardName(known.firstOrNull { it.unitID == unitId }?.effectiveName.orEmpty(), unitId)

internal fun boardFamily(unitId: String, known: List<KnownDevice>): BoardFamily? =
    known.firstOrNull { it.unitID == unitId }?.boardFamily

/** The boards that fly in [rocketId], by hardware ID. */
internal fun boardsIn(rocketId: UUID, boards: Map<String, BoardRecord>): Map<String, BoardRecord> =
    boards.filterValues { it.rocketId == rocketId }.toSortedMap()

/** What the board [unitId] is yet to be sent, of the settings it has. */
internal fun waitingGroups(unitId: String, board: BoardRecord, known: List<KnownDevice>): Set<ConfigGroup> =
    board.owed intersect ConfigGroups.applyingTo(boardFamily(unitId, known))

/**
 * A board that is yet to be sent [owed], in words, or null when that is
 * nothing: on its page and on its rocket's, which has [settings].
 */
internal fun waitingToSend(owed: Set<ConfigGroup>, settings: RocketProfile?): String? =
    if (owed.isEmpty()) null else BoardText.waitingToSend(owed, notSent(owed, settings))

/** The same of all the [boards] in the rocket of these [settings], by name, a line each. */
internal fun boardsWaiting(
    boards: Map<String, BoardRecord>,
    known: List<KnownDevice>,
    settings: RocketProfile?,
): List<String> {
    val owed = boards.map { (unit, board) -> BoardText.Owed(boardName(unit, known), waitingGroups(unit, board, known)) }
    return BoardText.boardsWaiting(owed, notSent(owed.flatMap { it.groups }.toSet(), settings))
}

private fun notSent(groups: Set<ConfigGroup>, settings: RocketProfile?): List<SettingsLimits.NotSent> =
    settings?.let { SettingsLimits.notSent(groups, it) }.orEmpty()

/**
 * What the board of [list] is yet to be sent of its rocket's [settings], in
 * words, or null: what the rocket's page says under it.  Only while it is in
 * that rocket.  For its checklist
 * ([com.tinkerbug.tinkerrocket.session.PreflightAutoContext.owedSettings]).
 */
internal fun owedSettings(
    list: ChecklistId,
    boards: Map<String, BoardRecord>,
    known: List<KnownDevice>,
    settings: RocketProfile?,
): String? {
    val unitId = list.unitId ?: return null
    val board = boards[unitId]?.takeIf { it.rocketId == list.rocketId } ?: return null
    return waitingToSend(waitingGroups(unitId, board, known), settings)
}

private fun boardsLine(rocketId: UUID, boards: Map<String, BoardRecord>, known: List<KnownDevice>): String =
    boardsIn(rocketId, boards).keys.joinToString { boardName(it, known) }.ifEmpty { "No boards" }

/** The flight computers connected directly that have said which one they are, by hardware ID. */
@Composable
internal fun rememberBoardLinks(fleet: FleetManager<DeviceSession>): Map<String, DeviceSession> {
    val devices by fleet.devices.collectAsState()
    return devices.values.map { it.session }.mapNotNull { session ->
        key(session) {
            val identity by session.identity.collectAsState()
            val connected by session.isConnected.collectAsState()
            if (connected && !session.isBaseStation && identity.unitId.isNotEmpty()) identity.unitId to session else null
        }
    }.toMap()
}
