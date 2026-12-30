package com.tinkerbug.tinkerrocket.app

import android.text.format.DateUtils
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.FlowRowScope
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Memory
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Card
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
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
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.AppNetwork
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BoardCalibration
import com.tinkerbug.tinkerrocket.session.BoardIdDraft
import com.tinkerbug.tinkerrocket.session.BoardIdText
import com.tinkerbug.tinkerrocket.session.BoardQuestion
import com.tinkerbug.tinkerrocket.session.BoardText
import com.tinkerbug.tinkerrocket.session.ConfigGroups
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.KnownDevice
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.MagCalNote
import com.tinkerbug.tinkerrocket.session.OwnerCopy
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.launch
import java.util.UUID

/**
 * "My Devices" — port of iOS DeviceManagerView (#150 / PR #547): add and
 * rename devices, pick the rocket a board flies in, fix board IDs, and keep
 * the whole fleet on the app's network ID
 * (docs/plans/rockets-and-devices.md).
 * Reachable without a connection: edits to offline devices queue in the
 * registry and push automatically on that device's next connect.
 *
 * The #150 copy discipline holds: the same condition is described in the
 * same words as iOS (NetworkCopy) — mismatched wording is how the nid drift
 * stayed undebuggable.
 */

// iOS NetworkCopy — keep these strings in lockstep with DeviceTypeIcon.swift.
//
// `internal`, and named after the iOS type, because the Settings screen says
// the same two things now (#624): the mismatch is fixable in place while
// connected, and the #150 copy discipline is that one condition is described
// in one set of words. Two private copies is exactly how that drifts.
internal object NetworkCopy {
    const val SAME_NETWORK_EXPLAINER: String =
        "Devices only hear each other on the same network ID."
    const val DEVICE_MISMATCH_WARNING: String =
        "This device is on a different network ID and can't hear your other devices."

    /**
     * The footer of Settings ▸ Network: which of the connected boards are on
     * another network ID than the app's (iOS `settingsFooter`).
     */
    fun settingsFooter(rocketIsOff: Boolean, stationIsOff: Boolean): String = when {
        rocketIsOff && stationIsOff ->
            "The rocket and the base station are not on your network ID. " +
                "Tap \"Set Rocket to …\" and \"Set Base Station to …\" to move them to it."
        rocketIsOff ->
            "The rocket is on a different network ID and can't hear your other devices. " +
                "Tap \"Set Rocket to …\" to move it to your network."
        stationIsOff ->
            "The base station is on a different network ID and can't hear your other devices. " +
                "Tap \"Set Base Station to …\" to move it to your network."
        else -> "$SAME_NETWORK_EXPLAINER $COLLISION_HINT"
    }

    /** The button there that does it. [board]: "Rocket" or "Base Station". */
    fun moveBoard(board: String, name: String, id: Int): String =
        "Set $board to " + if (name.isEmpty()) "ID $id" else "\"$name\" (ID $id)"

    /** The app's network there: "Tinkerbug · 153". */
    fun nameAndId(name: String, id: Int): String = when {
        id <= 0 -> name.ifEmpty { NOT_SET }
        name.isEmpty() -> "ID $id"
        else -> "$name · $id"
    }

    // ── The setup dialog, for a board that is on another network ─────────

    fun stay(id: Int): String = "Stay on ID $id"
    fun move(name: String, id: Int): String = "Move to ${nameAndId(name, id)}"

    /** Under the two: what moving it does. */
    fun moveFooter(isBaseStation: Boolean, from: Int): String =
        "This ${if (isBaseStation) "base station" else "board"} is on network ID $from now. " +
            "If it moves, the devices on ID $from no longer hear it."

    // ── The Network page (user 2026-12-27) ──────────────────────────────
    //
    // One page for the app's network, opened from My Devices and from a
    // connected device's Settings ▸ Network: its name and ID, each changed on
    // its own, and how every board in My Devices stands to it. iOS: the same
    // names in `NetworkCopy`, same words.

    /** The row that opens the page. */
    const val CHANGE_NETWORK: String = "Change Network"

    /** What to do about another flyer's network with the same ID, wherever the row that opens the page is. */
    const val COLLISION_HINT: String =
        "If another flyer at the field uses the same ID, pick another under $CHANGE_NETWORK."
    const val PAGE_TITLE: String = "Network"
    const val ROW_NAME: String = "Name"
    const val ROW_ID: String = "ID"
    const val NOT_SET: String = "Not Set"
    const val YOUR_NETWORK: String = "Your Network"
    const val THIS_DEVICE: String = "This Device"
    const val CHANGE_NAME_OR_ID: String = "Change name or ID…"
    const val PICK_ANOTHER_ID: String = "Pick another ID"
    const val ID_INVALID: String = "The ID is a number from 1 to 255."
    const val DEVICES_HEADER: String = "Devices"
    const val NO_DEVICES: String = "No devices yet."

    /**
     * Under the name and the ID. While an ID other than the saved one is
     * typed, what saving it does and does not do.
     */
    fun networkFooter(savedId: Int, typedId: Int?): String {
        val base = "$SAME_NETWORK_EXPLAINER The name is this app's label for it; " +
            "another phone you fly with needs the same ID."
        if (typedId == null || typedId == savedId || savedId <= 0) {
            return "$base If another flyer at the field uses the same ID, pick another."
        }
        return "$base Saving changes this app only: your devices keep the ID they have until you move them below."
    }

    fun moveAll(appId: Int): String = "Move all devices to ID $appId"

    /** A board's line in the page's list. */
    fun boardState(state: AppNetwork.BoardState): String = when (state) {
        AppNetwork.BoardState.On -> "On this network"
        is AppNetwork.BoardState.Queued ->
            if (state.from == 0) "Moves here at its next Bluetooth connection"
            else "On ID ${state.from} until its next Bluetooth connection"
        is AppNetwork.BoardState.Other -> if (state.id == 0) "Not on a network yet" else "On ID ${state.id}"
        is AppNetwork.BoardState.Anothers ->
            if (state.id == 0) "Not on a network yet" else "On ID ${state.id}, its owner's network"
        is AppNetwork.BoardState.Leaving -> "Set to move to ID ${state.to} at its next Bluetooth connection"
        AppNetwork.BoardState.Unread -> "Not read yet"
    }

    /**
     * Under the list. [toMove]: boards "Move all devices" would act on;
     * [queued]: boards whose move waits for their next connection.
     */
    fun devicesFooter(toMove: Int, queued: Int, total: Int): String {
        if (total == 0) return "Connect to a board or base station and set it up to add it here."
        val parts = mutableListOf<String>()
        if (toMove > 0) parts += mismatchCount(toMove)
        if (queued > 0) {
            parts += "$queued device${if (queued == 1) " moves" else "s move"} at " +
                "${if (queued == 1) "its" else "their"} next Bluetooth connection. " +
                "A base station can't pass a new network ID on to a rocket, so connect each one once."
        }
        return if (parts.isEmpty()) "All your devices are on this network." else parts.joinToString(" ")
    }

    /**
     * "2 devices are on a different network ID …": the line under My Devices'
     * Network section and the page's list while some board differs.
     */
    fun mismatchCount(n: Int): String =
        "$n device${if (n == 1) " is" else "s are"} on a different network ID " +
            "and can't hear the others. Connected ones move now; the rest at their next connect."

    /**
     * The base station's line for the LoRa frames it dropped because they
     * carry another network ID ("nidd", and since 2026-12-11 the ID itself,
     * "nidh"), and whether it is a warning; null when nothing was dropped.
     *
     * While the base station tracks its rocket, another pair nearby is normal
     * traffic (#390, #1650), so that reads as information. With no rocket
     * heard it is the fault the counter exists for, and the line names both
     * IDs and the fix: the 2026-12-11 bench (rocket 153, base station 240)
     * found the button that moves a board only by searching for it.
     *
     * [baseId] is this base station's own network ID (0 before its identity
     * readback); [appId] the app's network ID (onboarding / My Devices, 0 =
     * unset). iOS: `NetworkCopy.dropLine`, same words.
     */
    fun dropLine(
        drops: Int?,
        heard: Int?,
        baseId: Int,
        appId: Int,
        trackingHealthy: Boolean,
    ): Pair<String, Boolean>? {
        val n = drops?.takeIf { it > 0 } ?: return null
        val packets = if (n == 1) "1 packet" else "$n packets"
        if (trackingHealthy) {
            val from = heard?.let { "network ID $it" } ?: "other networks"
            return "Hearing $packets from $from. Normal if another pair is nearby." to false
        }
        val text = StringBuilder("Network ID mismatch: ")
        if (heard != null) {
            text.append(
                if (baseId > 0) "this base station is on ID $baseId and dropped $packets from ID $heard."
                else "this base station dropped $packets from ID $heard.",
            )
        } else {
            text.append("$packets dropped.")
        }
        val moveAll = "tap \"Move all devices to ID $appId\" in My Devices."
        when {
            appId <= 0 -> text.append(" Give all your devices one network in My Devices.")
            baseId > 0 && baseId != appId -> text.append(
                " To move this base station to ID $appId, tap \"Set Base Station to …\" in " +
                    "Settings ▸ Network, or $moveAll",
            )
            else -> text.append(
                " Connect to ${if (heard == null) "the" else "that"} board and tap " +
                    "\"Set Rocket to …\" in Settings ▸ Network, or $moveAll",
            )
        }
        return text.toString() to true
    }
}

private const val SAME_NETWORK_EXPLAINER = NetworkCopy.SAME_NETWORK_EXPLAINER
private const val DEVICE_MISMATCH_WARNING = NetworkCopy.DEVICE_MISMATCH_WARNING

@Composable
fun DeviceManagerScreen(
    store: KnownDeviceStore,
    rockets: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    fleet: FleetManager<DeviceSession>,
    network: AppNetworkStore,
    fleetScope: CoroutineScope,
    onBack: () -> Unit,
    /** The device whose page is open, by hardware ID.  The caller keeps it: a rocket's page replaces this screen. */
    detailUnit: String?,
    onDetail: (String?) -> Unit,
    /** Opens a rocket's page from a board's. */
    onOpenRocket: (UUID) -> Unit,
) {
    // docs/plans/rockets-and-devices.md: only the boards that have been set
    // up (linked) here; a device that only connected once is not "mine".  But
    // any that is in a rocket: here it can be taken out again.
    val allDevices by store.devices.collectAsState()
    val boards by rockets.boards.collectAsState()
    val devices = allDevices.filter { it.provisioned || boards[it.unitID]?.rocketId != null }
    val fleetDevices by fleet.devices.collectAsState()
    val networkName by network.name.collectAsState()
    val networkId by network.id.collectAsState()

    // Live BLE pusher when a device is currently connected — null queues.
    fun pusher(unitID: String): DeviceSession? =
        fleetDevices.values.firstOrNull {
            it.session.isConnected.value && it.session.identity.value.unitId == unitID
        }?.session

    detailUnit?.let { unit ->
        KnownDeviceDetail(
            unitID = unit,
            store = store,
            networkName = networkName,
            networkId = networkId,
            fleetScope = fleetScope,
            pusher = ::pusher,
            onBack = { onDetail(null) },
            rockets = rockets,
            syncer = syncer,
            onOpenRocket = onOpenRocket,
        )
        return
    }
    // The Network page, in place of the list: the name and the ID are changed
    // there, and every board's state is listed.
    var showNetwork by remember { mutableStateOf(false) }
    if (showNetwork) {
        androidx.activity.compose.BackHandler { showNetwork = false }
        NetworkPage(
            store = store, rockets = rockets, network = network, pusher = ::pusher,
            onBack = { showNetwork = false },
        )
        return
    }
    val owner = LocalFleetOwner.current
    var showShareAccess by remember { mutableStateOf(false) }
    if (showShareAccess && owner != null) {
        androidx.activity.compose.BackHandler { showShareAccess = false }
        ShareAccessPage(owner, store, rockets, networkName, onBack = { showShareAccess = false })
        return
    }
    androidx.activity.compose.BackHandler(onBack = onBack)
    val rocketList by rockets.rockets.collectAsState()
    val bluetooth = rememberBluetoothAvailability()
    var adding by remember { mutableStateOf(false) }

    // A board of another owner's is not marked: it is where its owner has it.
    val isAnothers = rememberIsAnothers()
    fun isMismatched(rec: KnownDevice) = networkId > 0 && rec.isOffNetwork(networkId) && !isAnothers(rec.unitID)
    val mismatched = devices.filter(::isMismatched)

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text("My Devices", style = MaterialTheme.typography.titleLarge)
        }

        // ── Network ──────────────────────────────────────────────────────
        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("Network", style = MaterialTheme.typography.titleMedium)
                InfoRow(NetworkCopy.ROW_NAME, networkName.ifEmpty { NetworkCopy.NOT_SET })
                InfoRow(
                    NetworkCopy.ROW_ID,
                    if (networkId > 0) "$networkId" else NetworkCopy.NOT_SET,
                    FontFamily.Monospace,
                )
                TextButton(onClick = { showNetwork = true }) { Text(NetworkCopy.CHANGE_NETWORK) }
                if (mismatched.isNotEmpty()) {
                    OutlinedButton(onClick = {
                        fleetScope.launch {
                            mismatched.forEach { rec ->
                                store.setNetworkId(networkId, rec.unitID, pusher(rec.unitID))
                            }
                        }
                    }) { Text(NetworkCopy.moveAll(networkId)) }
                }
                Text(
                    if (mismatched.isNotEmpty()) {
                        NetworkCopy.mismatchCount(mismatched.size)
                    } else {
                        "$SAME_NETWORK_EXPLAINER Edits to offline devices apply when they next connect."
                    },
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }

        if (owner != null) {
            PageCard(OwnerCopy.OWNER_CODE) {
                TextButton(onClick = { showShareAccess = true }) { Text(OwnerCopy.SHARE_ACCESS) }
            }
        }

        // ── Devices ──────────────────────────────────────────────────────
        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("Devices", style = MaterialTheme.typography.titleMedium)
                if (devices.isEmpty()) {
                    Text(
                        "No devices yet.",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
                devices.forEach { rec ->
                    DeviceRow(
                        rec = rec,
                        rocket = boards[rec.unitID]?.rocketId?.let { id -> rocketList.firstOrNull { it.id == id } }?.name,
                        connected = pusher(rec.unitID) != null,
                        mismatch = isMismatched(rec),
                        // #1676: every other board on its network under its
                        // radio ID (iOS checks every record, as here).
                        sameIdBadge = KnownDeviceStore.sameIDBadge(
                            KnownDeviceStore.sameRocketIDIn(allDevices, rec.unitID),
                        ),
                        onClick = { onDetail(rec.unitID) },
                    )
                }
                OutlinedButton(onClick = {
                    if (bluetooth.canScan) fleet.scan(userInitiated = true)
                    adding = true
                }) { Text("Add device") }
                Text(
                    "Connect to a board or base station and set it up to add it here.",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }

    if (adding) {
        // A pick goes back to the front page, which shows how the connection
        // is getting on.
        AddDevice(
            fleet, rockets, bluetooth,
            onClose = { adding = false },
            onPicked = { adding = false; onBack() },
        )
    }
}

// ── Rows / dialogs ──────────────────────────────────────────────────────

@Composable
private fun DeviceRow(
    rec: KnownDevice,
    /** The one a flight computer flies in. */
    rocket: String?,
    connected: Boolean,
    mismatch: Boolean,
    sameIdBadge: String?,
    onClick: () -> Unit,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Row(
        Modifier.fillMaxWidth().clickable(onClick = onClick).padding(vertical = 6.dp),
        horizontalArrangement = Arrangement.spacedBy(12.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        DeviceTypeBadge(rec.deviceType)
        Column(Modifier.weight(1f)) {
            SideBySide {
                Text(
                    deviceName(rec),
                    Modifier.padding(end = 8.dp),
                    style = MaterialTheme.typography.bodyLarge,
                    color = if (rec.effectiveName.isEmpty()) {
                        MaterialTheme.colorScheme.onSurfaceVariant
                    } else {
                        MaterialTheme.colorScheme.onSurface
                    },
                )
                Row(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalAlignment = Alignment.CenterVertically) {
                    if (connected) {
                        Box(
                            Modifier.size(8.dp).background(tr.statusConnected, CircleShape)
                                .semantics { contentDescription = "Connected" },
                        )
                    }
                    if (mismatch) {
                        Text("⚠", Modifier.semantics { contentDescription = "Different network ID" }, color = tr.statusWarn)
                    }
                    Text(
                        "Network ID ${rec.effectiveNetworkID}",
                        style = MaterialTheme.typography.bodySmall,
                        fontFamily = FontFamily.Monospace,
                        color = if (mismatch) tr.statusWarn else MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
            SideBySide {
                Text(
                    deviceSubtitle(rec),
                    Modifier.padding(end = 8.dp),
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                if (rec.hasPendingChanges) {
                    Text("queued", style = MaterialTheme.typography.labelSmall, color = tr.statusPending)
                }
            }
            if (rec.deviceType == BleDeviceType.ROCKET) {
                Text(
                    BoardText.currentRocket(rocket),
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                // #1629: what this board's flight computer holds, as last read.
                val cal = rec.calibration ?: BoardCalibration()
                Text(
                    cal.summary,
                    style = MaterialTheme.typography.bodySmall,
                    color = when {
                        cal.missing.isNotEmpty() -> tr.statusWarn
                        cal.fullyCalibrated -> tr.statusOk
                        else -> MaterialTheme.colorScheme.onSurfaceVariant
                    },
                )
            }
            // #1676: the base station cannot tell two boards under one radio
            // ID apart, and the LoRa pyro test refuses that ID.
            sameIdBadge?.let {
                Text(
                    "⚠ $it",
                    style = MaterialTheme.typography.labelSmall,
                    fontWeight = androidx.compose.ui.text.font.FontWeight.SemiBold,
                    color = tr.statusBad,
                )
            }
        }
    }
}

/** At the two ends of the row, or one below the other where it is not wide enough for both. */
@OptIn(ExperimentalLayoutApi::class)
@Composable
internal fun SideBySide(content: @Composable FlowRowScope.() -> Unit) = FlowRow(
    Modifier.fillMaxWidth(),
    horizontalArrangement = Arrangement.SpaceBetween,
    itemVerticalAlignment = Alignment.CenterVertically,
    content = content,
)

/** A line of a device's page: [label], and at the other end what it is. */
@Composable
internal fun InfoRow(
    label: String,
    text: String,
    fontFamily: FontFamily? = null,
    color: Color = MaterialTheme.colorScheme.onSurfaceVariant,
) = SideBySide {
    Text(label, Modifier.padding(end = 12.dp))
    Text(text, fontFamily = fontFamily, color = color)
}

/**
 * #1629: the board's calibration, one row per sensor, and when it was read.
 * A board never read says so rather than "not calibrated".
 */
@Composable
private fun CalibrationDetailRows(cal: BoardCalibration?, connected: Boolean, mag: MagCalNote?) {
    val c = cal ?: BoardCalibration()
    InfoRow("Magnetometer", BoardCalibration.rowText(c.mag))
    mag?.let { CalibrationNote(it.text, it.isElsewhere) }
    InfoRow("Accelerometer", BoardCalibration.rowText(c.accel))
    InfoRow("Gyro", BoardCalibration.rowText(c.gyro))
    InfoRow("High-g alignment", BoardCalibration.highGRowText(c.highGAligned))
    c.readAtMs?.let { at ->
        InfoRow(
            "Calibration read",
            if (connected) "Now" else DateUtils.getRelativeTimeSpanString(at).toString(),
        )
    }
}

internal fun deviceName(rec: KnownDevice): String = rec.listName.ifEmpty { "Unnamed" }

private fun deviceSubtitle(rec: KnownDevice): String = when (rec.deviceType) {
    BleDeviceType.ROCKET -> BoardText.boardLine(rec.boardFamily, rec.effectiveRocketID, rec.unitID)
    BleDeviceType.BASE_STATION -> "Base Station · ${rec.unitID}"
    BleDeviceType.UNKNOWN -> "Unknown type · ${rec.unitID}"
}

/** Beside a device's name, which its row says in words: the board, a base station's B, or a ?. */
@Composable
internal fun DeviceTypeBadge(type: BleDeviceType) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val color = when (type) {
        BleDeviceType.ROCKET -> tr.deviceRocket
        BleDeviceType.BASE_STATION -> tr.deviceBaseStation
        BleDeviceType.UNKNOWN -> MaterialTheme.colorScheme.onSurfaceVariant
    }
    Box(
        Modifier.size(32.dp).background(color.copy(alpha = 0.15f), CircleShape),
        contentAlignment = Alignment.Center,
    ) {
        if (type == BleDeviceType.ROCKET) {
            BoardIcon(Modifier.size(20.dp))
        } else {
            Text(
                if (type == BleDeviceType.BASE_STATION) "B" else "?",
                style = MaterialTheme.typography.titleSmall,
                color = color,
            )
        }
    }
}

/**
 * A flight computer, wherever a row stands for the board itself; a rocket
 * keeps the rocket glyph.  It is beside words that say which board it is.
 */
@Composable
internal fun BoardIcon(modifier: Modifier = Modifier) {
    Icon(
        Icons.Filled.Memory,
        contentDescription = null,
        modifier = modifier,
        tint = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.deviceRocket,
    )
}

// ── Detail ──────────────────────────────────────────────────────────────

@Composable
private fun KnownDeviceDetail(
    unitID: String,
    store: KnownDeviceStore,
    networkName: String,
    networkId: Int,
    fleetScope: CoroutineScope,
    pusher: (String) -> DeviceSession?,
    onBack: () -> Unit,
    rockets: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    onOpenRocket: (UUID) -> Unit,
) {
    androidx.activity.compose.BackHandler(onBack = onBack)
    val link = pusher(unitID)
    val connected = link != null
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val devices by store.devices.collectAsState()
    val rec = devices.firstOrNull { it.unitID == unitID }
    var showRename by remember { mutableStateOf(false) }
    var showBoardId by remember { mutableStateOf(false) }
    var showForget by remember { mutableStateOf(false) }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).navigationBarsPadding().padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Devices") }
            Text(rec?.let { deviceName(it) } ?: "Device", style = MaterialTheme.typography.titleLarge)
        }
        if (rec == null) {
            // Forgotten while open — nothing left to show.
            Text("Device removed.", color = MaterialTheme.colorScheme.onSurfaceVariant)
            return
        }
        val mismatch = networkId > 0 && rec.isOffNetwork(networkId)

        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Row(horizontalArrangement = Arrangement.spacedBy(12.dp), verticalAlignment = Alignment.CenterVertically) {
                    DeviceTypeBadge(rec.deviceType)
                    Column {
                        Text(deviceName(rec), style = MaterialTheme.typography.titleMedium)
                        Row(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalAlignment = Alignment.CenterVertically) {
                            Box(
                                Modifier.size(8.dp).background(
                                    if (connected) tr.statusConnected else MaterialTheme.colorScheme.surfaceVariant,
                                    CircleShape,
                                ),
                            )
                            Text(
                                if (connected) "Connected" else "Not connected",
                                style = MaterialTheme.typography.bodySmall,
                                color = MaterialTheme.colorScheme.onSurfaceVariant,
                            )
                        }
                    }
                }
                TextButton(onClick = { showRename = true }) { Text("Rename…") }
                rec.pendingName?.let {
                    Text(
                        "Rename to “$it” queued for the next connect.",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
        }

        // Positively-identified boards only: a legacy-migrated record is
        // UNKNOWN until its next readback and may really be a base station.
        if (rec.deviceType == BleDeviceType.ROCKET) {
            Card {
                Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text(BoardIdText.TITLE, style = MaterialTheme.typography.titleMedium)
                    Row(
                        Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween,
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text(
                            BoardIdText.label(rec.effectiveRocketID, queued = rec.pendingRocketID != null),
                            style = MaterialTheme.typography.bodyLarge,
                        )
                        OutlinedButton(onClick = { showBoardId = true }) { Text(BoardIdText.CHANGE) }
                    }
                    Text(
                        if (connected) BoardIdText.UNIQUE else "${BoardIdText.UNIQUE} ${BoardIdText.LATER}",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
        }

        if (rec.deviceType == BleDeviceType.ROCKET) {
            CurrentRocketCard(
                board = BoardToMove(
                    unitID, rec.effectiveName, rec.boardFamily, connected, rememberCanTakeSettings(syncer, link),
                ),
                rockets = rockets,
                fleetScope = fleetScope,
                onOpenRocket = onOpenRocket,
                // The user has just said which one: none.
                onUnassign = { link?.noteAsked(BoardQuestion.WHICH_ROCKET) },
            )
        }

        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("Network", style = MaterialTheme.typography.titleMedium)
                InfoRow(
                    NetworkCopy.YOUR_NETWORK,
                    "${networkName.ifEmpty { NetworkCopy.NOT_SET }}  ID: $networkId",
                    FontFamily.Monospace,
                )
                InfoRow(
                    NetworkCopy.THIS_DEVICE,
                    (if (mismatch) "⚠ " else "") +
                        "ID: ${rec.effectiveNetworkID}" +
                        if (rec.pendingNetworkID != null) "  (queued)" else "",
                    FontFamily.Monospace,
                    if (mismatch) tr.statusWarn else MaterialTheme.colorScheme.onSurfaceVariant,
                )
                if (mismatch && networkId > 0) {
                    OutlinedButton(onClick = {
                        fleetScope.launch { store.setNetworkId(networkId, unitID, pusher(unitID)) }
                    }) { Text("Set to “$networkName” (ID $networkId)") }
                }
                Text(
                    if (mismatch) {
                        DEVICE_MISMATCH_WARNING + if (connected) {
                            " Tap to sync it now."
                        } else {
                            " Syncing applies at its next connect."
                        }
                    } else {
                        SAME_NETWORK_EXPLAINER
                    },
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }

        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("Info", style = MaterialTheme.typography.titleMedium)
                if (rec.deviceType == BleDeviceType.ROCKET) InfoRow("Type", BoardText.boardLabel(rec.boardFamily))
                InfoRow("Hardware ID", rec.unitID, FontFamily.Monospace)
                if (rec.deviceType == BleDeviceType.ROCKET) {
                    CalibrationDetailRows(
                        rec.calibration, connected, rememberMagCalNote(rockets, unitID, rec.calibration?.mag),
                    )
                }
                rec.lastSeenEpochMillis?.let { seen ->
                    InfoRow("Last seen", if (connected) "Now" else DateUtils.getRelativeTimeSpanString(seen).toString())
                }
            }
        }

        if (rec.hasPendingChanges) {
            Card {
                Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    TextButton(onClick = { fleetScope.launch { store.clearPending(unitID) } }) {
                        Text("Cancel queued changes")
                    }
                    Text(
                        "Queued changes are sent when this device next connects.",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
        }

        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                TextButton(onClick = { showForget = true }) {
                    Text("Forget This Device", color = MaterialTheme.colorScheme.error)
                }
                Text(
                    "Removes it from this app only. The device keeps its name and IDs and is " +
                        "set up as new at its next connect.",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }

    if (showRename && rec != null) {
        var text by remember { mutableStateOf(rec.effectiveName) }
        AlertDialog(
            onDismissRequest = { showRename = false },
            title = { Text("Rename Device") },
            text = {
                Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    OutlinedTextField(
                        value = text,
                        onValueChange = { text = it },
                        singleLine = true,
                        label = { Text("Name (max 20 chars)") },
                    )
                    Text(
                        if (connected) {
                            "The name is sent to the device now."
                        } else {
                            "The device is offline. The name applies at its next connect."
                        },
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            },
            confirmButton = {
                TextButton(onClick = {
                    showRename = false
                    fleetScope.launch { store.setName(text, unitID, pusher(unitID)) }
                }) { Text("Save") }
            },
            dismissButton = { TextButton(onClick = { showRename = false }) { Text("Cancel") } },
        )
    }
    if (showBoardId && rec != null) {
        val others = devices.filter {
            it.unitID != unitID && it.deviceType != BleDeviceType.BASE_STATION &&
                it.effectiveNetworkID == rec.effectiveNetworkID && it.effectiveRocketID > 0
        }
        BoardIdDialog(
            current = rec.effectiveRocketID,
            others = others.map { it.effectiveRocketID to it.effectiveName },
            connected = connected,
            onClose = { showBoardId = false },
        ) { id -> fleetScope.launch { store.setRocketId(id, unitID, pusher(unitID)) } }
    }
    if (showForget && rec != null) {
        AlertDialog(
            onDismissRequest = { showForget = false },
            title = { Text("Forget “${rec.listName.ifEmpty { rec.unitID }}”?") },
            text = if (rec.deviceType == BleDeviceType.ROCKET) {
                { Text(BoardText.forgetMessage(rockets.rocketOfBoard(unitID)?.name)) }
            } else {
                null
            },
            confirmButton = {
                TextButton(onClick = {
                    showForget = false
                    fleetScope.launch {
                        store.forget(unitID)
                        rockets.unassignBoard(unitID)
                    }
                    onBack()
                }) { Text("Forget Device", color = MaterialTheme.colorScheme.error) }
            },
            dismissButton = { TextButton(onClick = { showForget = false }) { Text("Cancel") } },
        )
    }
}

/** The rocket the flight computer [board] flies in, to change.  What it flies with is the rocket's, on its page. */
@Composable
private fun CurrentRocketCard(
    board: BoardToMove,
    rockets: RocketProfileStore,
    fleetScope: CoroutineScope,
    onOpenRocket: (UUID) -> Unit,
    /** It is taken out of its rocket. */
    onUnassign: () -> Unit,
) {
    val rocketList by rockets.rockets.collectAsState()
    val boards by rockets.boards.collectAsState()
    val profiles by rockets.profiles.collectAsState()
    val record = boards[board.unitId]
    val rocket = rocketList.firstOrNull { it.id == record?.rocketId }
    var changing by remember { mutableStateOf(false) }
    SettingsSectionCard("Current Rocket") {
        Text(rocket?.name ?: BoardText.UNASSIGNED, style = MaterialTheme.typography.bodyLarge)
        OutlinedButton(onClick = { changing = true }) { Text("Change rocket…") }
        if (rocket != null) TextButton(onClick = { onOpenRocket(rocket.id) }) { Text("Open ${rocket.name}") }
        val erased = erasedText(board.unitId, rockets)
        SettingsCaption(erased ?: BoardText.rocketCaption(rocket?.name))
        if (rocket == null) {
            val last = rememberLastRocket(board.unitId, rockets)
            if (erased == null && last != null) SettingsCaption(BoardText.lastIn(last.name))
        } else {
            val owed = record?.owed.orEmpty() intersect ConfigGroups.applyingTo(board.family)
            waitingToSend(owed, profiles.firstOrNull { it.id == rocket.id })?.let {
                Text(
                    it,
                    style = MaterialTheme.typography.bodySmall,
                    color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
                )
            }
        }
    }
    if (changing) {
        ChangeRocketDialog(
            board = board,
            store = rockets,
            fleetScope = fleetScope,
            onDone = { changing = false },
            onUnassign = onUnassign,
        )
    }
}

/**
 * A Board ID typed in, which changes only on Save (owner, 2026-12-28).
 * [others]: the ID and the name of each other board on its network.  iOS twin:
 * BoardIDBox.
 */
@Composable
private fun BoardIdDialog(
    current: Int, others: List<Pair<Int, String>>, connected: Boolean, onClose: () -> Unit, onSave: (Int) -> Unit,
) {
    var draft by remember {
        mutableStateOf(BoardIdDraft.of(current, KnownDeviceStore.lowestFreeRocketID(others.map { it.first }.toSet())))
    }
    val (line, refused) = draft.caption(connected)
    AlertDialog(
        onDismissRequest = onClose,
        title = { Text(BoardIdText.TITLE) },
        text = {
            Column(Modifier.verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                OutlinedTextField(
                    value = draft.text,
                    onValueChange = { draft = draft.copy(text = it) },
                    singleLine = true,
                    isError = refused,
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                )
                Text(
                    line, style = MaterialTheme.typography.bodySmall,
                    color = if (refused) MaterialTheme.colorScheme.error else MaterialTheme.colorScheme.onSurfaceVariant,
                )
                draft.takenBy(others)?.let {
                    Text(
                        it, style = MaterialTheme.typography.bodySmall,
                        color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
                    )
                }
            }
        },
        confirmButton = {
            TextButton(enabled = draft.canSave, onClick = { draft.value?.let(onSave); onClose() }) { Text("Save") }
        },
        dismissButton = { TextButton(onClick = onClose) { Text("Cancel") } },
    )
}
