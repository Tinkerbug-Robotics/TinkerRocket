package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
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
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.window.Dialog
import androidx.compose.ui.window.DialogProperties
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.session.AppNetwork
import com.tinkerbug.tinkerrocket.session.DeviceIdentityPusher
import com.tinkerbug.tinkerrocket.session.KnownDevice
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.RocketProfileStore

/**
 * The Network page (user 2026-12-27): the app's network, and how every board
 * in My Devices stands to it.  Opened by "Change network" from My Devices and
 * from a connected device's Settings ▸ Network, so the place that shows a
 * network problem also leads to where it is fixed.
 *
 * The name and the ID are changed apart ([AppNetwork]): a rename keeps the ID,
 * and the ID is typed or picked, for the day another flyer has the same one.
 * Saving changes the app only.  The boards follow with "Move all devices": the
 * connected ones now, the others at their next Bluetooth connection, and the
 * list says which is which.  iOS twin: `NetworkView`.  Words: [NetworkCopy].
 */
@Composable
internal fun NetworkPage(
    store: KnownDeviceStore,
    rockets: RocketProfileStore,
    network: AppNetworkStore,
    /** The live link to a device that is connected, by hardware ID; null and its move is queued. */
    pusher: (String) -> DeviceIdentityPusher?,
    onBack: () -> Unit,
) {
    val allDevices by store.devices.collectAsState()
    val boards by rockets.boards.collectAsState()
    // The boards My Devices lists: set up, or in a rocket.
    val devices = allDevices.filter { it.provisioned || boards[it.unitID]?.rocketId != null }
    val name by network.name.collectAsState()
    val id by network.id.collectAsState()

    var editing by remember { mutableStateOf(false) }
    var nameInput by remember { mutableStateOf("") }
    var idInput by remember { mutableStateOf("") }
    val typedId = AppNetwork.idFromText(idInput)

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text(NetworkCopy.PAGE_TITLE, style = MaterialTheme.typography.titleLarge)
        }

        // ── Name and ID ──────────────────────────────────────────────────
        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                if (editing) {
                    OutlinedTextField(
                        value = nameInput,
                        onValueChange = { nameInput = it },
                        label = { Text(NetworkCopy.ROW_NAME) },
                        singleLine = true,
                        modifier = Modifier.fillMaxWidth(),
                    )
                    val badId = idInput.isNotEmpty() && typedId == null
                    OutlinedTextField(
                        value = idInput,
                        onValueChange = { idInput = it },
                        label = { Text(NetworkCopy.ROW_ID) },
                        singleLine = true,
                        isError = badId,
                        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                        textStyle = MaterialTheme.typography.bodyLarge.copy(fontFamily = FontFamily.Monospace),
                        modifier = Modifier.fillMaxWidth(),
                    )
                    if (badId) {
                        Text(
                            NetworkCopy.ID_INVALID,
                            style = MaterialTheme.typography.bodySmall,
                            color = TrTheme.colors.statusWarn,
                        )
                    }
                    // Neither the saved one nor the one on screen, so every
                    // tap gives a new one.
                    TextButton(onClick = {
                        idInput = AppNetwork.anotherId(setOf(id, typedId ?: 0)).toString()
                    }) { Text(NetworkCopy.PICK_ANOTHER_ID) }
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Button(
                            onClick = {
                                typedId?.let { network.setNetwork(nameInput.trim(), it) }
                                editing = false
                            },
                            enabled = nameInput.isNotBlank() && typedId != null,
                        ) { Text("Save") }
                        TextButton(onClick = { editing = false }) { Text("Cancel") }
                    }
                } else {
                    InfoRow(NetworkCopy.ROW_NAME, name.ifEmpty { NetworkCopy.NOT_SET })
                    InfoRow(NetworkCopy.ROW_ID, if (id > 0) "$id" else NetworkCopy.NOT_SET, FontFamily.Monospace)
                    TextButton(onClick = {
                        nameInput = name
                        idInput = if (id > 0) "$id" else ""
                        editing = true
                    }) { Text(NetworkCopy.CHANGE_NAME_OR_ID) }
                }
                Text(
                    NetworkCopy.networkFooter(savedId = id, typedId = if (editing) typedId else null),
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }

        // ── Devices ──────────────────────────────────────────────────────
        val states = devices.map { it to AppNetwork.stateOf(it, id) }
        val toMove = if (id > 0) states.filter { it.second.needsMove }.map { it.first } else emptyList()
        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text(NetworkCopy.DEVICES_HEADER, style = MaterialTheme.typography.titleMedium)
                if (devices.isEmpty()) {
                    Text(
                        NetworkCopy.NO_DEVICES,
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
                states.forEach { (rec, state) -> BoardStateRow(rec, if (id > 0) state else null) }
                if (toMove.isNotEmpty()) {
                    // The connected boards are told now.  The others get the
                    // move queued, and are told at their next Bluetooth
                    // connection (KnownDeviceStore).
                    OutlinedButton(onClick = {
                        toMove.forEach { rec -> store.setNetworkId(id, rec.unitID, pusher(rec.unitID)) }
                    }) { Text(NetworkCopy.moveAll(id)) }
                }
                if (id > 0) {
                    Text(
                        NetworkCopy.devicesFooter(
                            toMove = toMove.size,
                            queued = states.count { it.second is AppNetwork.BoardState.Queued },
                            total = devices.size,
                        ),
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
        }
    }
}

/** A device and where it stands; no state while the app has no network. Read out as one. */
@Composable
private fun BoardStateRow(rec: KnownDevice, state: AppNetwork.BoardState?) {
    Row(
        Modifier.fillMaxWidth().padding(vertical = 6.dp).semantics(mergeDescendants = true) {},
        horizontalArrangement = Arrangement.spacedBy(12.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        DeviceTypeBadge(rec.deviceType)
        Column(Modifier.weight(1f)) {
            Text(
                deviceName(rec),
                style = MaterialTheme.typography.bodyLarge,
                color = if (rec.effectiveName.isEmpty()) {
                    MaterialTheme.colorScheme.onSurfaceVariant
                } else {
                    MaterialTheme.colorScheme.onSurface
                },
            )
            if (state != null) {
                Text(
                    NetworkCopy.boardState(state),
                    style = MaterialTheme.typography.bodySmall,
                    color = if (state.needsMove) TrTheme.colors.statusWarn else MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }
}

/**
 * The page over the screen it was opened from, which keeps its place
 * underneath: Settings is long, and its Network section is far down.
 */
@Composable
internal fun NetworkPageDialog(
    store: KnownDeviceStore,
    rockets: RocketProfileStore,
    network: AppNetworkStore,
    pusher: (String) -> DeviceIdentityPusher?,
    onClose: () -> Unit,
) {
    Dialog(onDismissRequest = onClose, properties = DialogProperties(usePlatformDefaultWidth = false)) {
        Surface(Modifier.fillMaxSize(), color = MaterialTheme.colorScheme.background) {
            NetworkPage(store, rockets, network, pusher, onBack = onClose)
        }
    }
}
