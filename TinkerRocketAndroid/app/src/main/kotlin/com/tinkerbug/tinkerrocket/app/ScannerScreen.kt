package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.filled.HelpOutline
import androidx.compose.material.icons.automirrored.filled.ListAlt
import androidx.compose.material.icons.filled.Air
import androidx.compose.material.icons.filled.AutoAwesome
import androidx.compose.material.icons.filled.CellTower
import androidx.compose.material.icons.filled.Check
import androidx.compose.material.icons.filled.CheckCircle
import androidx.compose.material.icons.filled.Checklist
import androidx.compose.material.icons.filled.Inventory2
import androidx.compose.material.icons.filled.PinDrop
import androidx.compose.material.icons.filled.RocketLaunch
import androidx.compose.material.icons.filled.Straighten
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.shadow
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.tinkerbug.tinkerrocket.R
import com.tinkerbug.tinkerrocket.app.theme.TrActionButton
import com.tinkerbug.tinkerrocket.app.theme.TrCard
import com.tinkerbug.tinkerrocket.app.theme.TrCompactButton
import com.tinkerbug.tinkerrocket.app.theme.TrShape
import com.tinkerbug.tinkerrocket.app.theme.TrSignalBars
import com.tinkerbug.tinkerrocket.app.theme.TrSpacing
import com.tinkerbug.tinkerrocket.app.theme.TrStatusPill
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BluetoothAvailability
import com.tinkerbug.tinkerrocket.session.BluetoothFix
import com.tinkerbug.tinkerrocket.session.BoardText
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.DiscoveredDevice
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.OwnerCodeRequest
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.UnassignReason
import com.tinkerbug.tinkerrocket.session.UnitSystem

/**
 * The top screen, mirroring the iOS layout (design pass 2026-07-30, iOS =
 * reference): stacked full-width semantic buttons (Rockets / My Devices /
 * Saved Flights / Preflight Checklist / Reverse Drift Cast), the Scan button
 * + dot-status pill, and the
 * Available Devices card whose rows are the connect controls — with the
 * Virtual Rocket as the last row of the card, because it connects like a
 * device.  Android-only content keeps its place: the update banner (sideload
 * loop, plan §1) sits under the title.
 *
 * Behavior deltas kept on purpose: Android's scan self-terminates on the
 * epoch-guarded window (no Stop toggle — a restarted scan deserves its full
 * 15 s, ledger 2026-07-23), so the Scan button disables while scanning and
 * the pill carries the state.
 */
@Composable
fun ScannerScreen(
    fleet: FleetManager<DeviceSession>,
    rockets: RocketProfileStore,
    onDemo: () -> Unit,
    onRockets: () -> Unit = {},
    onMyDevices: () -> Unit = {},
    onSavedFlights: () -> Unit = {},
    onSavedLandings: () -> Unit = {},
    onDriftPrediction: () -> Unit = {},
    onPreflight: () -> Unit = {},
    updateVersion: String? = null,
    onGetUpdate: () -> Unit = {},
    unitStore: UnitStore? = null,
) {
    val discovered by fleet.discoveredDevices.collectAsState()
    val scanning by fleet.isScanning.collectAsState()
    val status by fleet.statusMessage.collectAsState()
    val reconnecting by fleet.isReconnecting.collectAsState()
    val tr = TrTheme.colors
    // #1413: nothing used to ask the adapter anything — the user found out it
    // was off by tapping Scan and reading the exception. This screen is only
    // reached with the permission granted (MainActivity gates on it), so the
    // adapter is the state left to watch.
    val bluetooth = rememberBluetoothAvailability()
    val enableBluetooth = rememberBluetoothEnableLauncher()
    // #1413: clear a "Bluetooth is off" the fleet was left holding once the
    // radio is back, so the pill stops asserting something that is no longer
    // true. Keyed on the state, so it fires on the change and not on every
    // recomposition.
    LaunchedEffect(bluetooth) {
        if (bluetooth.canScan) fleet.onBluetoothAvailable()
    }

    Column(
        Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState())
            .padding(TrSpacing.screenPadding),
        verticalArrangement = Arrangement.spacedBy(TrSpacing.stackSpacing),
    ) {
        // iOS toolbar mirror: units menu leading, Tinkerbug branding trailing
        // (#160 — the choice is global and reachable with nothing connected).
        Row(
            Modifier.fillMaxWidth(),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            unitStore?.let { UnitsMenuButton(it) }
            Spacer(Modifier.weight(1f))
            // White circle chip like the iOS toolbar — the purple bug is
            // invisible straight on a dark background.
            Box(
                Modifier
                    .size(40.dp)
                    .shadow(2.dp, CircleShape)
                    .background(Color.White, CircleShape),
                contentAlignment = Alignment.Center,
            ) {
                Image(
                    painterResource(R.drawable.tinkerbug_logo),
                    contentDescription = "Tinkerbug Robotics",
                    modifier = Modifier.height(28.dp),
                )
            }
        }

        Text("TinkerRocket", fontSize = 34.sp, fontWeight = FontWeight.Bold)

        // Update banner (plan §1 sideload loop): informational, never modal —
        // launch-day work must be able to ignore it entirely. Never in the
        // store edition: UpdateChecker has nothing to offer there.
        updateVersion?.let { v ->
            Row(verticalAlignment = Alignment.CenterVertically) {
                Text(
                    "Update available: v$v",
                    style = MaterialTheme.typography.bodyMedium,
                    modifier = Modifier.weight(1f),
                )
                OutlinedButton(onClick = onGetUpdate) { Text("Get") }
            }
        }

        BoardsThatLeftTheirRocket(fleet.knownDevices, rockets)

        // docs/plans/rockets-and-devices.md: Rockets at the top, then My
        // Devices (the boards), then the rest.
        TrActionButton(
            "Rockets", tr.deviceRocket, onRockets,
            icon = Icons.Filled.RocketLaunch,
        )
        TrActionButton(
            "My Devices", tr.myDevices, onMyDevices,
            icon = Icons.AutoMirrored.Filled.ListAlt,
        )
        TrActionButton(
            "Saved Flights", tr.savedFlights, onSavedFlights,
            icon = Icons.Filled.Inventory2,
        )
        // The last three flights' landings on a map, with no board and no
        // signal needed: for a flyer whose app closed before they reached
        // the rocket.  iOS front-page twin.
        TrActionButton(
            "Saved Landings", tr.savedLanding, onSavedLandings,
            icon = Icons.Filled.PinDrop,
        )
        // Preflight Checklist: the Step Menu every rocket's checklist is
        // assigned from, editable with no device connected (build it at home,
        // run it at the pad from the dashboard advisory).  iOS front-page twin.
        TrActionButton(
            "Preflight Checklist", tr.preflight, onPreflight,
            icon = Icons.Filled.Checklist,
        )
        // Drift Prediction: where a rocket lands from the forecast winds.  The
        // Reverse Drift Cast (aim point for a target) is a flight stabilization tool, in
        // a rocket's Flight stabilization settings (docs/plans/rockets-and-devices.md).
        TrActionButton(
            "Drift Prediction", tr.driftCast, onDriftPrediction,
            icon = Icons.Filled.Air,
        )

        Row(
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(TrSpacing.rowSpacing),
        ) {
            TrCompactButton(
                "Scan", tr.scan,
                onClick = { fleet.scan(userInitiated = true) },
                // #1413: a scan that cannot run should not offer itself.
                enabled = !scanning && bluetooth.canScan,
            )
            TrStatusPill(
                dotColor = if (scanning) tr.statusScanning else tr.statusIdle,
                text = if (bluetooth.canScan) status else bluetooth.headline,
                modifier = Modifier.weight(1f),
            )
            // #1088: the only way to stop a reconnect ladder. disconnect()
            // cannot reach one (it needs the device in the fleet map, and that
            // map is empty for the ladder's whole run), so a ladder the
            // operator has given up on ran to its end with the scanner
            // unusable underneath it.
            if (reconnecting) {
                TrCompactButton(
                    "Stop", tr.statusWarn,
                    onClick = { fleet.cancelAllReconnects() },
                )
            }
        }

        // #1413: one quiet line under the state, and the switch that fixes it.
        // No banner, no recoloured dot — the advice is nil whenever Bluetooth
        // is fine, so this is absent in the ordinary case.
        bluetooth.advice?.let { advice ->
            Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
                Text(
                    advice,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                bluetooth.fix.label?.let { label ->
                    TrCompactButton(
                        label, tr.scan,
                        onClick = { if (bluetooth.fix == BluetoothFix.ENABLE_BLUETOOTH) enableBluetooth() },
                    )
                }
            }
        }

        TrCard {
            Text("Available Devices", style = MaterialTheme.typography.titleMedium)

            if (discovered.isEmpty()) {
                if (scanning) {
                    Column(
                        Modifier.fillMaxWidth().padding(vertical = 20.dp),
                        horizontalAlignment = Alignment.CenterHorizontally,
                        verticalArrangement = Arrangement.spacedBy(8.dp),
                    ) {
                        CircularProgressIndicator(Modifier.size(24.dp), strokeWidth = 2.dp)
                        Text(
                            "Searching…",
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                } else {
                    Text(
                        // #1413: don't tell someone to tap a button that is
                        // greyed out. With the radio off, an empty list is not
                        // a result — it is the consequence, and the advisory
                        // above already says what to do about it.
                        if (bluetooth.canScan) {
                            "No devices found. Tap Scan to search."
                        } else {
                            "No devices — ${bluetooth.headline.replaceFirstChar { it.lowercase() }}."
                        },
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                        modifier = Modifier.padding(vertical = 10.dp),
                    )
                }
            }

            val rowOf = rememberScanRows(fleet.knownDevices, rockets)
            val connect = rememberConnect(fleet, rowOf)
            discovered.forEach { dev ->
                DeviceRow(dev, rowOf(dev.name)) { connect(dev) }
            }
            ScanListNote(scanning, bluetooth)

            // Virtual Rocket: the no-hardware world, last row of the device
            // card because it connects like a device (iOS placement).  Names
            // the THING; "Simulation" flies the real one.
            Row(
                Modifier
                    .fillMaxWidth()
                    .background(
                        tr.cardSecondary.copy(alpha = 0.6f),
                        RoundedCornerShape(TrShape.radiusButton),
                    )
                    .clickable(onClick = onDemo)
                    .padding(vertical = 8.dp, horizontal = 12.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Icon(
                    Icons.Filled.AutoAwesome, contentDescription = null,
                    modifier = Modifier.size(22.dp),
                    tint = MaterialTheme.colorScheme.onSurface,
                )
                Spacer(Modifier.width(12.dp))
                Text("Virtual Rocket", style = MaterialTheme.typography.bodyMedium)
            }
        }
    }
}

/** One line per board that the update from an older build took out of its rocket, until the app is closed. */
@Composable
private fun BoardsThatLeftTheirRocket(known: KnownDeviceStore, rockets: RocketProfileStore) {
    val records by known.devices.collectAsState()
    val warn = TrTheme.colors.statusWarn
    // Of the boards in My Devices, where the line says to go.
    for (record in records.filter { it.provisioned }) {
        if (rememberRocketOfBoard(rockets, record.unitID) != null) continue
        if (rockets.unassignReason(record.unitID) != UnassignReason.DIFFERED) continue
        val left = rockets.lastRocketOf(record.unitID) ?: continue
        Row(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalAlignment = Alignment.Top) {
            Icon(Icons.Filled.Warning, contentDescription = null, tint = warn, modifier = Modifier.size(20.dp))
            Text(
                BoardText.leftRocket(record.listName, left.name),
                style = MaterialTheme.typography.bodyMedium,
                color = warn,
            )
        }
    }
}

/** What the scan list says of a device, by the name it advertises ([BoardText.scanRow]). */
@Composable
internal fun rememberScanRows(known: KnownDeviceStore, rockets: RocketProfileStore): (String) -> BoardText.ScanRow {
    val records by known.devices.collectAsState()
    val rocketList by rockets.rockets.collectAsState()
    val boards by rockets.boards.collectAsState()
    return { name ->
        BoardText.scanRow(name, records) { unit ->
            boards[unit]?.rocketId?.let { id -> rocketList.firstOrNull { it.id == id } }?.name
        }
    }
}

/** What a tap on a device of the list does: connects, or asks for the code of its owner first. */
@Composable
private fun rememberConnect(
    fleet: FleetManager<DeviceSession>, rowOf: (String) -> BoardText.ScanRow,
): (DiscoveredDevice) -> Unit {
    val owner = LocalFleetOwner.current
    return { dev ->
        val seen = dev.owner
        if (owner != null && seen != null && owner.owners.needsCode(seen)) {
            fleet.stopScanning()
            val type = rowOf(dev.name).type
            owner.ask(
                OwnerCodeRequest(
                    dev.deviceId, dev.name, isBaseStation = (type == BleDeviceType.BASE_STATION)
                        .takeIf { type != BleDeviceType.UNKNOWN },
                    label = seen.label,
                ),
            )
        } else {
            fleet.connect(dev.deviceId)
        }
    }
}

/** iOS DevicePickerView row: type icon, name, kind and a board's rocket,
 *  signal bars; the row itself is the connect control. */
// `internal`, not `private`, so the module's Compose tests can drive this
// row directly (#624). Kotlin `internal` is visible to the test source set
// and to nothing outside the module, so this widens no public surface.
@Composable
internal fun DeviceRow(
    dev: DiscoveredDevice,
    row: BoardText.ScanRow,
    // #1676 item 9: Add Device, over the dashboard, lists a board that is
    // already connected with a tick and does not offer it again (iOS
    // DevicePickerView's `alreadyConnected`).
    connected: Boolean = false,
    onConnect: () -> Unit,
) {
    val tr = TrTheme.colors
    Row(
        Modifier
            .fillMaxWidth()
            .background(
                if (connected) tr.statusConnected.copy(alpha = 0.1f) else tr.cardSecondary,
                RoundedCornerShape(TrShape.radiusButton),
            )
            .clickable(enabled = !connected, onClick = onConnect)
            .padding(vertical = 8.dp, horizontal = 12.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        // Decorative: the words beside it say which kind of device it is. A
        // label would make TalkBack say it twice (StatusIconLabelTest).
        when (row.type) {
            BleDeviceType.ROCKET -> BoardIcon(Modifier.size(26.dp))
            BleDeviceType.BASE_STATION -> Icon(
                Icons.Filled.CellTower, contentDescription = null,
                modifier = Modifier.size(26.dp), tint = MaterialTheme.colorScheme.onSurface,
            )
            BleDeviceType.UNKNOWN -> Icon(
                Icons.AutoMirrored.Filled.HelpOutline, contentDescription = null,
                modifier = Modifier.size(26.dp), tint = MaterialTheme.colorScheme.onSurface,
            )
        }
        Spacer(Modifier.width(12.dp))
        Column(Modifier.weight(1f)) {
            Text(
                dev.name,
                style = MaterialTheme.typography.bodyLarge,
                fontWeight = FontWeight.Medium,
                color = MaterialTheme.colorScheme.onSurface,
            )
            // Whose it is, asked again when the codes on the phone change.
            val owners = LocalFleetOwner.current?.owners
            owners?.codes?.collectAsState()?.value
            for (line in listOfNotNull(row.label, row.rocketLine, owners?.scanText(dev.owner))) {
                Text(
                    line,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
        if (connected) {
            // Labelled: nothing else on the row says it is connected.
            Icon(
                Icons.Filled.CheckCircle,
                contentDescription = "Connected",
                tint = tr.statusConnected,
                modifier = Modifier.size(22.dp),
            )
        } else {
            TrSignalBars(dev.rssi)
        }
    }
}

/**
 * "Add Device" over [fleet]: from the dashboard's units bar while a board is
 * connected (#1676 item 9), and from My Devices.  What opens it starts the
 * scan.
 */
@Composable
internal fun AddDevice(
    fleet: FleetManager<DeviceSession>,
    rockets: RocketProfileStore,
    bluetooth: BluetoothAvailability,
    onClose: () -> Unit,
    /** Closed by a pick, which is connecting. */
    onPicked: () -> Unit = onClose,
) {
    val discovered by fleet.discoveredDevices.collectAsState()
    val devices by fleet.devices.collectAsState()
    val scanning by fleet.isScanning.collectAsState()
    val rowOf = rememberScanRows(fleet.knownDevices, rockets)
    val connect = rememberConnect(fleet, rowOf)
    AddDeviceDialog(
        discovered = discovered,
        rowOf = rowOf,
        connectedIds = devices.keys,
        scanning = scanning,
        bluetooth = bluetooth,
        onScan = { fleet.scan(userInitiated = true) },
        onConnect = { dev -> connect(dev); onPicked() },
        onDone = { fleet.stopScanning(); onClose() },
    )
}

/**
 * iOS's sheet from `UnitsBarView` and My Devices. It lists what the
 * scan finds. A tap connects that board beside the ones already connected,
 * and the dashboard stays on the board it was showing. A board already
 * connected is marked and cannot be picked again.
 *
 * iOS closes its sheet when the 15 s scan ends. This dialog stays open until
 * Done or a pick, with Scan again, so the list does not vanish while it is
 * being read.
 */
@Composable
internal fun AddDeviceDialog(
    discovered: List<DiscoveredDevice>,
    rowOf: (String) -> BoardText.ScanRow,
    connectedIds: Set<String>,
    scanning: Boolean,
    bluetooth: BluetoothAvailability,
    onScan: () -> Unit,
    onConnect: (DiscoveredDevice) -> Unit,
    onDone: () -> Unit,
) {
    AlertDialog(
        onDismissRequest = onDone,
        title = { Text("Add Device") },
        text = {
            Column(
                Modifier.verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                if (discovered.isEmpty()) {
                    if (scanning) {
                        Column(
                            Modifier.fillMaxWidth().padding(vertical = 20.dp),
                            horizontalAlignment = Alignment.CenterHorizontally,
                            verticalArrangement = Arrangement.spacedBy(8.dp),
                        ) {
                            CircularProgressIndicator(Modifier.size(24.dp), strokeWidth = 2.dp)
                            Text(
                                "Searching…",
                                style = MaterialTheme.typography.bodySmall,
                                color = MaterialTheme.colorScheme.onSurfaceVariant,
                            )
                        }
                    } else {
                        Text(
                            if (bluetooth.canScan) {
                                "No devices found. Tap Scan again to search."
                            } else {
                                "No devices — ${bluetooth.headline.replaceFirstChar { it.lowercase() }}."
                            },
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                }
                discovered.forEach { dev ->
                    DeviceRow(dev, rowOf(dev.name), connected = dev.deviceId in connectedIds) {
                        onConnect(dev)
                    }
                }
                ScanListNote(scanning, bluetooth)
            }
        },
        confirmButton = { TextButton(onClick = onDone) { Text("Done") } },
        dismissButton = {
            TextButton(onClick = onScan, enabled = !scanning && bluetooth.canScan) { Text("Scan again") }
        },
    )
}

/** Not while it searches: a board can still turn up then. */
@Composable
private fun ScanListNote(scanning: Boolean, bluetooth: BluetoothAvailability) {
    if (!scanning && bluetooth.canScan) SettingsCaption(BoardText.SCAN_LIST_NOTE)
}

/**
 * #1413: [permanentlyDenied] is the difference between "we have not asked yet"
 * and "you said no twice". In the second case Android auto-denies without
 * showing a dialog, so the Grant button did nothing whatsoever and the screen
 * repeated the same first-run copy — the dead end this issue is about. Settings
 * is the only route left, so offer it.
 */
@Composable
fun PermissionScreen(
    permanentlyDenied: Boolean = false,
    onRequest: () -> Unit,
    onOpenSettings: () -> Unit = {},
) {
    Column(
        Modifier.fillMaxSize().padding(24.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp, Alignment.CenterVertically),
        horizontalAlignment = Alignment.CenterHorizontally,
    ) {
        Text("Bluetooth access needed", style = MaterialTheme.typography.titleLarge)
        Text(
            "TinkerRocket needs Nearby devices permission to reach your " +
                "flight computers over Bluetooth.",
            style = MaterialTheme.typography.bodyMedium,
        )
        if (permanentlyDenied) {
            Text(
                "Android won't ask again. Turn on Nearby devices in " +
                    "Settings › Permissions.",
                style = MaterialTheme.typography.bodyMedium,
            )
            Button(onClick = onOpenSettings) { Text("Open Settings") }
        } else {
            Button(onClick = onRequest) { Text("Grant") }
        }
    }
}
