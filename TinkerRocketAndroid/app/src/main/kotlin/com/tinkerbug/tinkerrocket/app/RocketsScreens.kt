package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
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
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.RadioButton
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.KnownDevice
import com.tinkerbug.tinkerrocket.session.PreflightChecklist
import com.tinkerbug.tinkerrocket.session.Rocket
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.RocketPick
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.launch
import java.util.UUID

/**
 * Rockets (docs/plans/rockets-and-devices.md, "Screens"): the list of rockets,
 * one rocket's screen (name, notes, recovery, pre-flight checklist, the
 * boards flown in it), and a board's settings set in a rocket — the settings
 * screen opened for that set, live when the board is connected and flying
 * here, offline (edits queued) otherwise.
 *
 * Reached from the front page (no device) and from the connected
 * dashboard's rocket button, where [session] is the directly connected
 * rocket. With that board connected the screen is only the picker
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
    var settingsId by remember { mutableStateOf<UUID?>(null) }
    var checklistFor by remember { mutableStateOf<UUID?>(null) }
    var reverseCastFor by remember { mutableStateOf<UUID?>(null) }
    // With a board connected: the list (rename, delete, rocket pages) is
    // opened from the picker's "Edit rockets", and back returns to the picker.
    var editing by remember { mutableStateOf(false) }
    val store = container.profileStore
    val rockets by store.rockets.collectAsState()

    // The Reverse Drift Cast, from a board's Flight stabilization settings: seeded from
    // that board's rocket, and reachable offline.
    reverseCastFor?.let { id ->
        DriftCastScreen(container = container, onBack = { reverseCastFor = null }, rocketId = id)
        return
    }
    settingsId?.let { id ->
        SettingsScreen(
            store = store,
            syncer = container.syncer,
            fleetScope = container.fleetScope,
            session = session,
            preflight = container.preflightStore,
            network = container.networkStore,
            knownDevices = container.knownDevices,
            settingsId = id,
            onBack = { settingsId = null },
            onOpenReverseDriftCast = { reverseCastFor = it },
            // A live board with an unfinished whole-rocket update stays
            // locked here too (iOS SettingsView reads the store everywhere).
            rocketUpdates = container.rocketUpdates,
        )
        return
    }
    checklistFor?.let { id ->
        // Live against the connected board while it flies this rocket; the
        // screen itself checks that, and shows the list unlinked otherwise.
        PreflightChecklistScreen(
            rocketId = id,
            // The rocket's own link, wherever these pages were opened from:
            // not the board whose dashboard led here, which may be another's.
            links = rememberPreflightLinks(container.fleet),
            preflight = container.preflightStore,
            profiles = store,
            syncer = container.syncer,
            fleetScope = container.fleetScope,
            onBack = { checklistFor = null },
        )
        return
    }
    rocketId?.let { id ->
        RocketDetailScreen(
            rocketId = id,
            container = container,
            session = session,
            onOpenSettings = { settingsId = it },
            onOpenChecklist = { checklistFor = id },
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
    val known by container.knownDevices.devices.collectAsState()
    val pickerUnit = identity.unitId.takeIf { it.isNotEmpty() && session?.isBaseStation == false && connected }
    if (pickerUnit != null && !editing) {
        BackHandler(onBack = onBack)
        RocketPickerScreen(
            store = store,
            unitId = pickerUnit,
            board = boardName(pickerUnit, known),
            known = known,
            fleetScope = container.fleetScope,
            onDone = onBack,
            onEdit = { editing = true },
        )
        return
    }
    RocketsListScreen(
        container = container,
        session = session,
        onOpen = { rocketId = it },
        onBack = { if (pickerUnit != null) editing = false else onBack() },
    )
}

// ── The picker (a board connected directly) ─────────────────────────────

/**
 * The rockets, a check on the one [unitId] flies in, "New rocket" and "Edit
 * rockets": nothing else (user, 2026-12-05: "just let me pick the rocket I
 * want to fly this board in this time. calibration and other settings can be
 * done once it is picked"). Tapping another rocket asks first, in the rocket
 * page's "Move here" words, then moves the board and calls [onDone]. iOS twin:
 * RocketProfileView's picker.
 */
@Composable
internal fun RocketPickerScreen(
    store: RocketProfileStore,
    unitId: String,
    board: String,
    known: List<KnownDevice>,
    fleetScope: CoroutineScope,
    onDone: () -> Unit,
    onEdit: () -> Unit,
) {
    val rockets by store.rockets.collectAsState()
    val profiles by store.profiles.collectAsState()
    val boardMap by store.rocketOfBoardMap.collectAsState()
    val current = boardMap[unitId]
    var pending by remember { mutableStateOf<Rocket?>(null) }
    var naming by remember { mutableStateOf(false) }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onDone) { Text("← Back") }
            Text("Choose rocket", style = MaterialTheme.typography.titleLarge)
        }
        Text("Fly $board in", style = MaterialTheme.typography.titleSmall)
        rockets.forEach { rocket ->
            val boards = profiles.filter { it.rocketId == rocket.id && it.lastUsedUnitID != null }
            PickRow(
                name = rocket.name,
                subtitle = if (boards.isEmpty()) "No boards"
                else boards.joinToString(", ") { boardName(it.lastUsedUnitID!!, known) },
                isCurrent = rocket.id == current,
                onClick = { if (rocket.id == current) onDone() else pending = rocket },
            )
        }
        OutlinedButton(onClick = { naming = true }) { Text("New rocket") }
        SettingsCaption("Calibration and its other settings are in Settings once it is in a rocket.")
        TextButton(onClick = onEdit) { Text("Edit rockets") }
    }

    pending?.let { r ->
        val readBefore = profiles.firstOrNull {
            it.rocketId == r.id && it.lastUsedUnitID == unitId
        }?.boardReadAtMs != null
        AlertDialog(
            onDismissRequest = { pending = null },
            title = { Text("Fly $board in ${r.name}?") },
            text = { Text(rocketPickMessage(readBefore)) },
            confirmButton = {
                TextButton(onClick = {
                    pending = null
                    fleetScope.launch { store.moveBoard(unitId, r.id, board) }
                    onDone()
                }) { Text("Fly here") }
            },
            dismissButton = { TextButton(onClick = { pending = null }) { Text("Cancel") } },
        )
    }
    if (naming) {
        SettingsTextPromptDialog(
            title = "Name the rocket $board flies in",
            initial = board,
            onDismiss = { naming = false },
            onConfirm = { name ->
                naming = false
                if (name.isNotBlank()) {
                    fleetScope.launch {
                        val r = store.addRocket(name.trim())
                        store.moveBoard(unitId, r.id, board)
                    }
                    onDone()
                }
            },
        )
    }
}

/**
 * The picker's confirm, the rocket page's "Move here" words for a connected
 * board: a set read before is sent, pyro channels included; a new one is read.
 */
internal fun rocketPickMessage(readBefore: Boolean): String =
    if (readBefore) "Its settings in this rocket, pyro channels included, are sent to the board now."
    else "Its settings in this rocket are read from the board now."

@Composable
private fun PickRow(name: String, subtitle: String, isCurrent: Boolean, onClick: () -> Unit) {
    Card(Modifier.fillMaxWidth()) {
        Row(
            Modifier.fillMaxWidth().clickable(onClick = onClick).padding(12.dp),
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
private fun RocketsListScreen(
    container: AppContainer,
    session: DeviceSession?,
    onOpen: (UUID) -> Unit,
    onBack: () -> Unit,
) {
    BackHandler(onBack = onBack)
    val store = container.profileStore
    val fleetScope = container.fleetScope
    val rockets by store.rockets.collectAsState()
    val profiles by store.profiles.collectAsState()
    val boardMap by store.rocketOfBoardMap.collectAsState()
    val known by container.knownDevices.devices.collectAsState()
    val identity by (
        session?.identity ?: kotlinx.coroutines.flow.MutableStateFlow(
            com.tinkerbug.tinkerrocket.session.DeviceIdentity(),
        )
        ).collectAsState()
    val connectedRocketId = identity.unitId.takeIf { it.isNotEmpty() && session?.isBaseStation == false }
        ?.let { boardMap[it] }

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
            val boards = profiles.filter { it.rocketId == rocket.id && it.lastUsedUnitID != null }
            val hasStarting = profiles.any { it.rocketId == rocket.id && it.lastUsedUnitID == null }
            RocketRow(
                rocket = rocket,
                subtitle = buildString {
                    append(
                        if (boards.isEmpty()) "No boards"
                        else boards.joinToString(", ") { boardName(it.lastUsedUnitID!!, known) },
                    )
                    if (hasStarting) append(" · starting settings")
                },
                connectedHere = rocket.id == connectedRocketId,
                onClick = { onOpen(rocket.id) },
                onRename = { renaming = rocket },
                onDuplicate = { fleetScope.launch { store.duplicateRocket(rocket.id) } },
                onDelete = { deleting = rocket },
            )
        }
        OutlinedButton(onClick = { adding = true }) { Text("Add rocket") }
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
        DeleteRocketDialog(r, profiles.count { it.rocketId == r.id && it.lastUsedUnitID != null }, onDismiss = {
            deleting = null
        }) {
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
private fun DeleteRocketDialog(rocket: Rocket, boards: Int, onDismiss: () -> Unit, onConfirm: () -> Unit) {
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("Delete “${rocket.name}”?") },
        text = {
            Text(
                "Deletes its settings for " +
                    (if (boards == 1) "its board" else "its $boards boards") +
                    ", calibrations included, and its checklist. The boards themselves are " +
                    "unchanged. This can't be undone.",
            )
        },
        confirmButton = {
            TextButton(onClick = onConfirm) { Text("Delete", color = MaterialTheme.colorScheme.error) }
        },
        dismissButton = { TextButton(onClick = onDismiss) { Text("Cancel") } },
    )
}

// ── One rocket ──────────────────────────────────────────────────────────

@Composable
private fun RocketDetailScreen(
    rocketId: UUID,
    container: AppContainer,
    session: DeviceSession?,
    onOpenSettings: (UUID) -> Unit,
    onOpenChecklist: () -> Unit,
    onBack: () -> Unit,
) {
    BackHandler(onBack = onBack)
    val store = container.profileStore
    val fleetScope = container.fleetScope
    val rockets by store.rockets.collectAsState()
    val profiles by store.profiles.collectAsState()
    val boardMap by store.rocketOfBoardMap.collectAsState()
    val known by container.knownDevices.devices.collectAsState()
    val master by container.preflightStore.master.collectAsState()
    val configs by container.preflightStore.configs.collectAsState()
    val identity by (
        session?.identity ?: kotlinx.coroutines.flow.MutableStateFlow(
            com.tinkerbug.tinkerrocket.session.DeviceIdentity(),
        )
        ).collectAsState()
    val linkUp by (
        session?.isConnected ?: kotlinx.coroutines.flow.MutableStateFlow(false)
        ).collectAsState()
    val connectedUnit = identity.unitId.takeIf { linkUp && session?.isBaseStation == false && it.isNotEmpty() }

    val rocket = rockets.firstOrNull { it.id == rocketId }
    var renaming by remember { mutableStateOf(false) }
    var addingBoard by remember { mutableStateOf(false) }
    var moving by remember { mutableStateOf<RocketProfile?>(null) }
    var removing by remember { mutableStateOf<RocketProfile?>(null) }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text(rocket?.name ?: "Rocket", style = MaterialTheme.typography.titleLarge, modifier = Modifier.weight(1f))
            if (rocket != null) TextButton(onClick = { renaming = true }) { Text("Rename") }
        }
        if (rocket == null) {
            Text("This rocket was deleted.", color = MaterialTheme.colorScheme.onSurfaceVariant)
            return@Column
        }

        SettingsSectionCard("Notes") {
            SettingsTextField("Notes", rocket.notes, Modifier.fillMaxWidth()) { s ->
                fleetScope.launch { store.updateRocket(rocket.id) { it.copy(notes = s) } }
            }
        }

        RocketRecoverySection(rocket) { mutate -> fleetScope.launch { store.updateRocket(rocket.id, mutate) } }

        SettingsSectionCard("Pre-flight checklist") {
            // Headings are not steps.
            val steps = PreflightChecklist.effectiveItems(master, configs[rocket.id])
                .count { !it.kind.isHeading }
            SettingsCaption(
                if (steps == 0) "No steps yet." else if (steps == 1) "1 step." else "$steps steps.",
            )
            OutlinedButton(onClick = onOpenChecklist) { Text("Open checklist…") }
        }

        // ── Boards ───────────────────────────────────────────────────────
        val sets = profiles.filter { it.rocketId == rocket.id && it.lastUsedUnitID != null }
            .sortedBy { it.createdAtMs }
        val starting = profiles.firstOrNull { it.rocketId == rocket.id && it.lastUsedUnitID == null }
        SettingsSectionCard("Boards") {
            if (sets.isEmpty()) {
                SettingsCaption(
                    "No boards yet. Add one from My Devices, or pick this rocket when setting " +
                        "up a new board.",
                )
            }
            sets.forEach { set ->
                val unit = set.lastUsedUnitID!!
                val current = boardMap[unit]
                val flyingHere = current == rocket.id
                BoardRow(
                    name = boardName(unit, known),
                    type = boardTypeLabel(unit, known),
                    status = when {
                        flyingHere -> "Flying in this rocket"
                        current != null -> "Now in ${rockets.firstOrNull { it.id == current }?.name ?: "another rocket"}"
                        else -> "Not in a rocket"
                    },
                    flyingHere = flyingHere,
                    connected = unit == connectedUnit,
                    queued = set.pendingConfigGroups.size,
                    onOpen = { onOpenSettings(set.id) },
                    onMoveHere = if (flyingHere) null else ({
                        if (unit == connectedUnit) moving = set
                        else fleetScope.launch { store.moveBoard(unit, rocket.id, boardName(unit, known)) }
                    }),
                    onRemove = { removing = set },
                )
            }
            starting?.let { st ->
                Row(
                    Modifier.fillMaxWidth().clickable { onOpenSettings(st.id) }.padding(vertical = 8.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Column(Modifier.weight(1f)) {
                        Text("Starting settings", style = MaterialTheme.typography.bodyLarge)
                        Text(
                            "Used for the first board added to this rocket.",
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                    Text("›", style = MaterialTheme.typography.titleMedium)
                }
            }
            OutlinedButton(onClick = { addingBoard = true }) { Text("Add board…") }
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
    if (addingBoard && rocket != null) {
        // My Devices' flight computers that are not in this rocket yet.
        val candidates = known.filter { rec ->
            rec.provisioned && rec.deviceType == BleDeviceType.ROCKET &&
                profiles.none { it.rocketId == rocket.id && it.lastUsedUnitID == rec.unitID }
        }
        AlertDialog(
            onDismissRequest = { addingBoard = false },
            title = { Text("Add board to ${rocket.name}") },
            text = {
                Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
                    if (candidates.isEmpty()) {
                        Text(
                            "Every flight computer in My Devices is already in this rocket. Set up " +
                                "a new board to add it.",
                            style = MaterialTheme.typography.bodySmall,
                        )
                    }
                    candidates.forEach { rec ->
                        Row(
                            Modifier.fillMaxWidth().clickable {
                                addingBoard = false
                                val name = rec.effectiveName.ifEmpty { rec.unitID }
                                fleetScope.launch {
                                    // A board in no rocket flies in this one; one in
                                    // another rocket stays there until moved here.
                                    if (store.rocketOfBoard(rec.unitID) == null) {
                                        store.moveBoard(rec.unitID, rocket.id, name)
                                    } else {
                                        store.addBoard(rec.unitID, rocket.id, name)
                                    }
                                }
                            }.padding(vertical = 10.dp),
                        ) {
                            Column {
                                Text(rec.effectiveName.ifEmpty { "Unnamed" })
                                Text(
                                    store.rocketOfBoard(rec.unitID)?.let { "Now in ${it.name}" } ?: "Not in a rocket",
                                    style = MaterialTheme.typography.bodySmall,
                                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                                )
                            }
                        }
                    }
                }
            },
            confirmButton = { TextButton(onClick = { addingBoard = false }) { Text("Cancel") } },
        )
    }
    moving?.let { set ->
        val unit = set.lastUsedUnitID!!
        val name = boardName(unit, known)
        AlertDialog(
            onDismissRequest = { moving = null },
            title = { Text("Move $name to ${rocket?.name ?: "this rocket"}?") },
            text = {
                Text(
                    if (set.boardReadAtMs != null) {
                        "Its settings in this rocket are sent to $name now."
                    } else {
                        "Its settings in this rocket are read from $name now."
                    },
                )
            },
            confirmButton = {
                TextButton(onClick = {
                    moving = null
                    rocket?.let { r -> fleetScope.launch { store.moveBoard(unit, r.id, name) } }
                }) { Text("Move") }
            },
            dismissButton = { TextButton(onClick = { moving = null }) { Text("Cancel") } },
        )
    }
    removing?.let { set ->
        val unit = set.lastUsedUnitID!!
        val name = boardName(unit, known)
        AlertDialog(
            onDismissRequest = { removing = null },
            title = { Text("Remove $name from ${rocket?.name ?: "this rocket"}?") },
            text = {
                Text(
                    "Its settings in this rocket are deleted. The board stays in My Devices" +
                        if (boardMap[unit] == rocketId) {
                            " and asks for a rocket at its next connect."
                        } else {
                            "."
                        },
                )
            },
            confirmButton = {
                TextButton(onClick = {
                    removing = null
                    fleetScope.launch { store.removeBoard(unit, rocketId) }
                }) { Text("Remove", color = MaterialTheme.colorScheme.error) }
            },
            dismissButton = { TextButton(onClick = { removing = null }) { Text("Cancel") } },
        )
    }
}

@Composable
private fun BoardRow(
    name: String,
    type: String,
    status: String,
    flyingHere: Boolean,
    connected: Boolean,
    queued: Int,
    onOpen: () -> Unit,
    onMoveHere: (() -> Unit)?,
    onRemove: () -> Unit,
) {
    val tr = TrTheme.colors
    Column(Modifier.fillMaxWidth()) {
        Row(
            Modifier.fillMaxWidth().clickable(onClick = onOpen).padding(vertical = 8.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Column(Modifier.weight(1f)) {
                Text(name, style = MaterialTheme.typography.bodyLarge)
                Text(
                    type + (if (connected) " · connected" else ""),
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                Text(
                    status,
                    style = MaterialTheme.typography.bodySmall,
                    color = if (flyingHere) tr.statusOk else MaterialTheme.colorScheme.onSurfaceVariant,
                )
                if (queued > 0) {
                    Text(
                        if (queued == 1) "1 change queued" else "$queued changes queued",
                        style = MaterialTheme.typography.bodySmall,
                        color = tr.statusPending,
                    )
                }
            }
            Text("›", style = MaterialTheme.typography.titleMedium)
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            onMoveHere?.let { OutlinedButton(onClick = it) { Text("Move here") } }
            TextButton(onClick = onRemove) { Text("Remove", color = MaterialTheme.colorScheme.error) }
        }
    }
}

// ── Choosing a board's rocket ───────────────────────────────────────────

/**
 * A rocket picker: the rockets, then "New rocket" with a name.  [selected]
 * null = nothing chosen yet ("Choose…"): the caller keeps its confirm
 * disabled until the user picks ([RocketPick.default] never guesses).
 */
@Composable
internal fun RocketChoice(
    rockets: List<Rocket>,
    selected: RocketPick?,
    onSelect: (RocketPick) -> Unit,
    newName: String,
    onNewName: (String) -> Unit,
    current: UUID? = null,
) {
    Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
        if (selected == null) {
            Text(
                "Choose…",
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
        rockets.forEach { r ->
            val on = selected == RocketPick.Existing(r.id)
            Row(
                Modifier.fillMaxWidth()
                    .selectable(selected = on, role = Role.RadioButton) { onSelect(RocketPick.Existing(r.id)) },
                verticalAlignment = Alignment.CenterVertically,
            ) {
                RadioButton(selected = on, onClick = null)
                Text(r.name + if (r.id == current) "  (now)" else "", Modifier.padding(start = 8.dp))
            }
        }
        val isNew = selected == RocketPick.New
        Row(
            Modifier.fillMaxWidth().selectable(selected = isNew, role = Role.RadioButton) { onSelect(RocketPick.New) },
            verticalAlignment = Alignment.CenterVertically,
        ) {
            RadioButton(selected = isNew, onClick = null)
            Text("New rocket", Modifier.padding(start = 8.dp))
        }
        if (isNew) {
            OutlinedTextField(
                value = newName,
                onValueChange = onNewName,
                singleLine = true,
                label = { Text("Rocket name") },
                modifier = Modifier.fillMaxWidth(),
            )
        }
    }
}

/** A complete choice: an existing rocket, or New rocket with a name. */
internal fun RocketPick?.isComplete(newName: String): Boolean = when (this) {
    null -> false
    is RocketPick.Existing -> true
    RocketPick.New -> newName.isNotBlank()
}

/**
 * Put a board in a rocket: the Settings screen's "Change rocket" and the
 * dashboard's "Which rocket is <board> in?" (a set-up board in no rocket).
 * Moving a connected board into a rocket whose settings for it were read
 * before sends them now; the dialog says so before the user confirms.
 * Nothing is chosen for the user except the rocket it is in now, or New
 * rocket when there are none; Move stays disabled until a choice.
 */
@Composable
internal fun ChangeRocketDialog(
    unitId: String,
    boardName: String,
    store: RocketProfileStore,
    fleetScope: CoroutineScope,
    connected: Boolean,
    title: String,
    onDone: () -> Unit,
    dismissLabel: String = "Cancel",
) {
    val rockets by store.rockets.collectAsState()
    val boardMap by store.rocketOfBoardMap.collectAsState()
    val profiles by store.profiles.collectAsState()
    val current = boardMap[unitId]
    var selected by remember(unitId) { mutableStateOf(RocketPick.default(current, rockets.size)) }
    var newName by remember(unitId) { mutableStateOf(boardName) }
    val target = (selected as? RocketPick.Existing)?.rocketId
    val sendsNow = connected && target != null && target != current &&
        profiles.firstOrNull { it.rocketId == target && it.lastUsedUnitID == unitId }?.boardReadAtMs != null
    AlertDialog(
        onDismissRequest = onDone,
        title = { Text(title) },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                RocketChoice(rockets, selected, { selected = it }, newName, { newName = it }, current)
                SettingsCaption(
                    when {
                        selected == null -> "Pick the rocket $boardName flies in, or a new one."
                        target != null && target == current -> "$boardName flies in this rocket now."
                        sendsNow -> "Its settings in that rocket are sent to $boardName now."
                        connected -> "Its settings are read from $boardName into that rocket now."
                        else -> "Its settings in that rocket are used the next time it connects."
                    },
                )
            }
        },
        confirmButton = {
            val pick = selected
            TextButton(
                enabled = pick.isComplete(newName) && !(target != null && target == current),
                onClick = {
                    onDone()
                    fleetScope.launch {
                        val rid = target ?: store.addRocket(newName.trim()).id
                        store.moveBoard(unitId, rid, boardName)
                    }
                },
            ) { Text(if (pick == RocketPick.New) "Create and move" else "Move") }
        },
        dismissButton = { TextButton(onClick = onDone) { Text(dismissLabel) } },
    )
}

// ── Pieces ──────────────────────────────────────────────────────────────

internal fun boardName(unitId: String, known: List<KnownDevice>): String =
    known.firstOrNull { it.unitID == unitId }?.effectiveName?.ifEmpty { null } ?: unitId

private fun boardTypeLabel(unitId: String, known: List<KnownDevice>): String =
    when (known.firstOrNull { it.unitID == unitId }?.deviceType) {
        BleDeviceType.ROCKET -> "Flight computer"
        BleDeviceType.BASE_STATION -> "Base station"
        else -> "Board"
    }
