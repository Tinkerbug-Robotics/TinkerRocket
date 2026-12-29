package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.ExperimentalFoundationApi
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.combinedClickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.filled.VolumeUp
import androidx.compose.material.icons.filled.Add
import androidx.compose.material.icons.filled.CellTower
import androidx.compose.material.icons.filled.ExpandLess
import androidx.compose.material.icons.filled.ExpandMore
import androidx.compose.material.icons.filled.GpsFixed
import androidx.compose.material.icons.filled.Smartphone
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableLongStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.BoardText
import com.tinkerbug.tinkerrocket.session.DashboardSection
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetDashboard
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FirmwareStamp
import com.tinkerbug.tinkerrocket.session.KnownDevice
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.RocketFreshness
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.RocketRoster
import com.tinkerbug.tinkerrocket.session.RocketSubject
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import kotlinx.coroutines.delay

/**
 * #1650: the rocket-centric dashboard (iOS `ConnectedFleetView` and
 * FleetDashboardComponents.swift): the pair switcher with two or more base
 * stations, the units bar, the foreground base station's strip, then one
 * section per displayed rocket.
 *
 * A direct rocket, and the rocket the foreground base station follows, render
 * the full device dashboard through [deviceContent].  Every other relayed
 * rocket renders its own card stack and Camera/Logging, addressed to it.  The
 * decisions live in [FleetDashboard] (`:core:session`), where they are tested.
 *
 * @param activeDevice rendered alone when the roster has nothing to show yet
 *   (a link whose session has not come up).
 */
@Composable
internal fun FleetDashboardContent(
    fleet: FleetManager<DeviceSession>,
    rockets: RocketProfileStore?,
    activeDevice: FleetDevice<DeviceSession>,
    phoneLocation: PhoneLocationManager?,
    deviceContent: @Composable (FleetDevice<DeviceSession>, DashboardSection?) -> Unit,
    /** Voice callouts are on: mark the rocket they follow. */
    voiceOn: Boolean = false,
    /** The pre-flight checklists of the boards on it; null: shown without. */
    checklists: DashboardChecklists? = null,
) {
    val devices by fleet.devices.collectAsState()
    // Rebuilt on every connect, drop, identity readback and relayed-roster
    // change, which are also everything the base-station picks below read.
    val roster by remember(devices) { FleetDashboard.rosterFlow(devices.values, fleet.knownDevices) }.collectAsState(
        initial = remember(devices) { RocketRoster.build(devices.values, fleet.knownDevices.devices.value) },
    )
    val foregroundId by fleet.foregroundBSID.collectAsState()
    val hidden by fleet.hiddenRocketKeys.collectAsState()
    val flown by fleet.flownRockets.collectAsState()
    val stations = FleetDashboard.baseStations(devices.values)
    // #1676 item 9: the units bar's Add opens the device picker over the
    // dashboard. Only that tap opens it, so a background scan never pops it
    // (#394).
    var adding by remember { mutableStateOf(false) }
    val bluetooth = rememberBluetoothAvailability()
    if (adding && rockets != null) AddDevice(fleet, rockets, bluetooth, onClose = { adding = false })
    val foreground = FleetDashboard.foregroundBaseStation(devices.values, foregroundId)
    val focus = foreground?.session?.focusRocketId?.collectAsState()?.value
    val layout = FleetDashboard.layout(roster, foreground, focus, hidden)
    // The rocket the callouts follow: the computer on screen, usually the
    // followed one (VoiceRocketPolicy). Voice speaks from the foreground
    // base station only (FleetManager.voiceDevice).
    val voiceRid = foreground?.session?.voiceRocketId?.collectAsState()?.value
    val voiceNid = foreground?.session?.identity?.collectAsState()?.value?.networkId ?: 0
    val voiceKey = voiceRid?.takeIf { voiceOn }
        ?.let { com.tinkerbug.tinkerrocket.session.RocketKey(voiceNid, it) }

    // The phone IS the base station's position — the BS has no GNSS — so push
    // it down and let the BS write it into its CSV.  Without this the range
    // between the two ends is displayed once and then discarded, and a range
    // test cannot be reconstructed from its own logs (the 2026-08-08 Kaua'i
    // test only survived because the site was remembered).  Throttled inside
    // reportFix; the BS ignores the write unless a logging session is open.
    // The foreground base station, as iOS's strip does.
    if (phoneLocation != null && foreground != null) {
        val phoneFix by phoneLocation.location.collectAsState()
        LaunchedEffect(foreground.deviceId, phoneFix) {
            if (phoneFix != null) phoneLocation.reportFix(foreground.session)
        }
    }

    // LoRa region (cmd 86): the region the phone's location looks up to, to
    // every board on a link of its own (base stations and direct rockets).
    // Looked up on the phone against the grid in the app; only the one-byte
    // code is sent, and only when it changes (DeviceSession.reportPhoneRegion).
    // A new session (reconnect) changes `devices`, which sends it again.
    if (phoneLocation != null) {
        val regionFix by phoneLocation.location.collectAsState()
        LaunchedEffect(devices, regionFix) {
            val fix = regionFix ?: return@LaunchedEffect
            // #2031: never from a coarse or cached fix (a trip abroad).
            val ageS = fix.timeMs?.let { (System.currentTimeMillis() - it) / 1000.0 }
            if (!com.tinkerbug.tinkerrocket.session.LoraRegion.phoneFixUsable(fix.hAccM, ageS)) {
                return@LaunchedEffect
            }
            val cell = com.tinkerbug.tinkerrocket.session.LoraRegion.lookup(fix.lat, fix.lon)
            devices.values.forEach { it.session.reportPhoneRegion(cell) }
        }
    }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).navigationBarsPadding().padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        // One LoRa region for the base station and its rocket.
        LoraRegionSyncNotice(devices.values.map { it.session })
        if (stations.size > 1) {
            PairSwitcher(stations, foreground) { fleet.setForegroundBS(it) }
        }
        // Always shown, as on iOS: it ends with Add (#1676 item 9), which is
        // the only way to reach a second board while one is connected.
        UnitsBar(
            layout.scoped, foreground, focus, hidden, fleet, voiceKey,
            canAdd = bluetooth.canScan,
            onAdd = { fleet.scan(userInitiated = true); adding = true },
        )
        foreground?.let { BaseStationStrip(it, focus, fleet.knownDevices, rockets) }
        // #1676 item 5: the units on the dashboard run different commits.
        // Relayed rockets' versions are from their last Bluetooth link.
        val records by fleet.knownDevices.devices.collectAsState()
        FirmwareStamp.mismatchLine(
            FirmwareStamp.units(
                foreground, FleetDashboard.displayed(layout.scoped, hidden), records, System.currentTimeMillis(),
            ),
        )?.let { FirmwareMismatchRow(it) }

        val lines = checklists?.rememberLines(layout.sections)
        val linesInCard = lines != null && lines.links.size > 1
        if (checklists != null && lines != null && linesInCard) PreflightLinesCard(lines.links, checklists)

        for (section in layout.sections) {
            key(section.subject.id) {
                val elsewhere = linesInCard || (lines != null && section.subject.id in lines.repeated)
                CompositionLocalProvider(LocalPreflightLinesInCard provides elsewhere) {
                    when (section) {
                        is DashboardSection.Direct -> DeviceSection(
                            section = section,
                            device = section.device,
                            collapsible = layout.collapsible,
                            // Solo, the units-bar chip already names the rocket.
                            showHeaderWhenSolo = { false },
                            deviceContent = deviceContent,
                            knownDevices = fleet.knownDevices,
                            rockets = rockets,
                            speaks = section.subject.key == voiceKey,
                        )
                        is DashboardSection.FocusedRelay -> DeviceSection(
                            section = section,
                            device = section.baseStation,
                            collapsible = layout.collapsible,
                            // Solo, the strip says which rocket the radio follows —
                            // unless the header has something the strip cannot say
                            // (a shared rocket ID, or a flown rocket gone quiet).
                            showHeaderWhenSolo = { now ->
                                FleetDashboard.needsHeaderWhenSolo(
                                    section.subject,
                                    flown = section.subject.key?.let { it in flown } == true,
                                    nowMs = now,
                                )
                            },
                            deviceContent = deviceContent,
                            knownDevices = fleet.knownDevices,
                            rockets = rockets,
                            speaks = section.subject.key == voiceKey,
                        )
                        is DashboardSection.Relay -> RelayRocketSection(
                            section = section,
                            collapsible = layout.collapsible,
                            followTarget = FleetDashboard.followTarget(section.subject, foreground, focus),
                            fleet = fleet,
                            rockets = rockets,
                            phoneLocation = phoneLocation,
                            speaks = section.subject.key == voiceKey,
                            checklists = checklists,
                        )
                    }
                }
            }
        }

        // Base station connected but nothing heard yet: its own dashboard
        // renders the searching state.
        layout.searchingBaseStation?.let { deviceContent(it, null) }
        if (layout.scoped.isEmpty() && layout.searchingBaseStation == null) {
            deviceContent(activeDevice, null)
        }
    }
}

/** Wall-clock millis, advancing every [periodMs] so ages move between frames. */
@Composable
internal fun rememberNowMs(periodMs: Long = 1_000): Long {
    var now by remember { mutableLongStateOf(System.currentTimeMillis()) }
    LaunchedEffect(periodMs) {
        while (true) {
            delay(periodMs)
            now = System.currentTimeMillis()
        }
    }
    return now
}

@Composable
private fun freshnessColor(freshness: RocketFreshness): Color {
    val tr = TrTheme.colors
    return when (freshness) {
        RocketFreshness.Live, is RocketFreshness.Paced -> tr.statusOk
        is RocketFreshness.Stale -> tr.statusWarn
        is RocketFreshness.Lost -> tr.statusIdle
    }
}

// ── Pair switcher ─────────────────────────────────────────────────────────

/**
 * Which base station's pair (the BS and the rockets it carries) the dashboard
 * foregrounds; only with two or more connected.  A pure view change: both
 * links keep streaming, and voice follows the pick (#1098).
 */
@Composable
private fun PairSwitcher(
    stations: List<FleetDevice<DeviceSession>>,
    foreground: FleetDevice<DeviceSession>?,
    onPick: (String) -> Unit,
) {
    val tr = TrTheme.colors
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        for (bs in stations) {
            val picked = bs.deviceId == foreground?.deviceId
            val fg = if (picked) Color.White else MaterialTheme.colorScheme.onSurface
            Row(
                Modifier
                    .weight(1f)
                    .clip(RoundedCornerShape(10.dp))
                    .background(if (picked) tr.accent else tr.cardSecondary)
                    .clickable { onPick(bs.deviceId) }
                    .padding(horizontal = 14.dp, vertical = 8.dp),
                horizontalArrangement = Arrangement.spacedBy(6.dp, Alignment.CenterHorizontally),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Icon(Icons.Filled.CellTower, null, tint = fg, modifier = Modifier.size(14.dp))
                Text(
                    bs.session.displayName,
                    color = fg,
                    style = MaterialTheme.typography.labelLarge,
                    fontWeight = FontWeight.SemiBold,
                    maxLines = 1,
                    overflow = TextOverflow.Ellipsis,
                )
            }
        }
    }
}

// ── Units bar ─────────────────────────────────────────────────────────────

/**
 * One chip per rocket of the foreground pair, plus every direct link.  A chip
 * is filled while its rocket is on the dashboard; a tap shows or hides it (a
 * pure view filter).  The long-press menu carries the radio action (point the
 * base station at this rocket) and link management (disconnect a direct link).
 * The bar ends with Add ([AddChip]).
 */
@Composable
private fun UnitsBar(
    subjects: List<RocketSubject>,
    foreground: FleetDevice<DeviceSession>?,
    focus: Int?,
    hidden: Set<com.tinkerbug.tinkerrocket.session.RocketKey>,
    fleet: FleetManager<DeviceSession>,
    voiceKey: com.tinkerbug.tinkerrocket.session.RocketKey?,
    canAdd: Boolean,
    onAdd: () -> Unit,
) {
    val now = rememberNowMs()
    Row(
        Modifier.fillMaxWidth().horizontalScroll(rememberScrollState()),
        horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        for (subject in subjects) {
            key(subject.id) {
                val key = subject.key
                val isHidden = key != null && key in hidden
                val follow = FleetDashboard.followTarget(subject, foreground, focus)
                RocketChip(
                    subject = subject,
                    freshness = subject.freshness(now),
                    hidden = isHidden,
                    focused = FleetDashboard.isFocused(subject, foreground, focus),
                    speaks = key != null && key == voiceKey,
                    onToggleHidden = {
                        if (key != null) {
                            if (isHidden) fleet.unhideRocket(key) else fleet.hideRocket(key)
                        }
                    },
                    onFocusHere = follow?.let { bs -> { key?.let { bs.session.setFocusRocket(it.rocketId) } } },
                    onDisconnect = subject.direct?.let { d -> { fleet.disconnect(d.deviceId) } },
                )
            }
        }
        AddChip(enabled = canAdd, onClick = onAdd)
    }
}

/**
 * The bar's last chip (iOS `UnitsBarView`'s Add): scan, and connect another
 * board while this one stays connected. Greyed out while Bluetooth cannot
 * scan; the reason is on the scanner screen (#1413).
 */
@Composable
internal fun AddChip(enabled: Boolean, onClick: () -> Unit) {
    val tr = TrTheme.colors
    val fg = if (enabled) tr.scan else MaterialTheme.colorScheme.onSurfaceVariant
    Row(
        Modifier
            .clip(RoundedCornerShape(20.dp))
            .background(tr.cardSecondary)
            .clickable(enabled = enabled, onClick = onClick)
            .padding(horizontal = 12.dp, vertical = 8.dp),
        horizontalArrangement = Arrangement.spacedBy(4.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(Icons.Filled.Add, contentDescription = null, tint = fg, modifier = Modifier.size(14.dp))
        Text("Add", color = fg, style = MaterialTheme.typography.labelLarge)
    }
}

@OptIn(ExperimentalFoundationApi::class)
@Composable
private fun RocketChip(
    subject: RocketSubject,
    freshness: RocketFreshness,
    hidden: Boolean,
    focused: Boolean,
    speaks: Boolean,
    onToggleHidden: () -> Unit,
    onFocusHere: (() -> Unit)?,
    onDisconnect: (() -> Unit)?,
) {
    val tr = TrTheme.colors
    var menu by remember { mutableStateOf(false) }
    val fg = if (hidden) MaterialTheme.colorScheme.onSurfaceVariant else Color.White
    Box {
        Row(
            Modifier
                .clip(RoundedCornerShape(20.dp))
                .background(if (hidden) tr.cardSecondary else tr.accent)
                .combinedClickable(onClick = onToggleHidden, onLongClick = { menu = true })
                .padding(horizontal = 12.dp, vertical = 8.dp),
            horizontalArrangement = Arrangement.spacedBy(6.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Box(Modifier.size(7.dp).background(freshnessColor(freshness), CircleShape))
            Text(
                subject.name,
                color = fg,
                style = MaterialTheme.typography.labelLarge,
                maxLines = 1,
            )
            if (focused) {
                Icon(Icons.Filled.GpsFixed, "Base station follows", tint = fg, modifier = Modifier.size(12.dp))
            }
            if (speaks) {
                Icon(Icons.AutoMirrored.Filled.VolumeUp, "Voice callouts", tint = fg, modifier = Modifier.size(12.dp))
            }
            if (subject.direct != null) {
                Icon(Icons.Filled.Smartphone, "Direct Bluetooth", tint = fg, modifier = Modifier.size(12.dp))
            }
            if (subject.relays.isNotEmpty()) {
                Icon(Icons.Filled.CellTower, "Via base station", tint = fg, modifier = Modifier.size(12.dp))
            }
        }
        DropdownMenu(expanded = menu, onDismissRequest = { menu = false }) {
            if (onFocusHere != null) {
                DropdownMenuItem(
                    text = { Text("Focus base station here") },
                    leadingIcon = { Icon(Icons.Filled.GpsFixed, null) },
                    onClick = { menu = false; onFocusHere() },
                )
            }
            if (subject.key != null) {
                DropdownMenuItem(
                    text = { Text(if (hidden) "Show on dashboard" else "Hide from dashboard") },
                    onClick = { menu = false; onToggleHidden() },
                )
            }
            if (onDisconnect != null) {
                DropdownMenuItem(
                    text = { Text("Disconnect", color = tr.statusBad) },
                    onClick = { menu = false; onDisconnect() },
                )
            }
        }
    }
}

// ── Base-station strip ────────────────────────────────────────────────────

/**
 * The foreground base station: its name, network and firmware, and which
 * rocket its radio follows.  A label, not a control — Follow and the chip
 * menu move the focus.
 */
@Composable
private fun BaseStationStrip(
    bs: FleetDevice<DeviceSession>,
    focus: Int?,
    knownDevices: KnownDeviceStore,
    rockets: RocketProfileStore?,
) {
    val tr = TrTheme.colors
    val identity by bs.session.identity.collectAsState()
    val remotes by bs.session.remoteRockets.collectAsState()
    Row(
        Modifier
            .fillMaxWidth()
            .background(tr.cardSecondary, RoundedCornerShape(10.dp))
            .padding(horizontal = 12.dp, vertical = 10.dp),
        horizontalArrangement = Arrangement.spacedBy(10.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(Icons.Filled.CellTower, null, tint = tr.statusWarn)
        Column(Modifier.weight(1f)) {
            Text(
                bs.session.displayName,
                style = MaterialTheme.typography.titleSmall,
                fontWeight = FontWeight.SemiBold,
            )
            Text(
                "nid ${identity.networkId ?: "—"} · fw ${identity.firmwareVersion ?: "—"}",
                style = MaterialTheme.typography.labelSmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
            if (focus != null) {
                val records by knownDevices.devices.collectAsState()
                val remote = remotes.firstOrNull { it.rocketId == focus }
                Row(
                    horizontalArrangement = Arrangement.spacedBy(4.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Icon(
                        Icons.Filled.GpsFixed, "Follows",
                        tint = MaterialTheme.colorScheme.onSurfaceVariant,
                        modifier = Modifier.size(12.dp),
                    )
                    Text(
                        KnownDeviceStore.heardName(
                            records, identity.networkId, focus, remote?.unitName, remote?.relayedUnitId,
                            shared = remote?.telemetry?.duplicateIdSuspected == true,
                        ),
                        style = MaterialTheme.typography.labelSmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
                // Its section has no header to say it while it is alone.
                HeardBoardRocketLine(rememberFollowedBoard(bs.session, knownDevices)?.unitID, rockets)
            }
        }
    }
}

/**
 * The record in My Devices of the board the base station on [session] follows
 * ([KnownDeviceStore.heardBoard]): its rocket is said on the strip and in the
 * base station's settings.  Null when it is not one board's for sure.
 */
@Composable
internal fun rememberFollowedBoard(session: DeviceSession, knownDevices: KnownDeviceStore): KnownDevice? {
    val focus = session.focusRocketId.collectAsState().value ?: return null
    val identity by session.identity.collectAsState()
    val remotes by session.remoteRockets.collectAsState()
    val records by knownDevices.devices.collectAsState()
    return KnownDeviceStore.heardBoard(
        records, identity.networkId, focus, remotes.firstOrNull { it.rocketId == focus },
        shared = session.isDuplicateIdSuspected(focus, rememberNowMs()),
    )
}

/**
 * The rocket the board [unitId] flies in, as this phone has it: the radio does
 * not say which rocket a board is in, so [unitId] is that of its record in My
 * Devices, and null, with no line, while there is none for sure.
 * iOS twin: `HeardBoardRocketLine`.
 */
@Composable
private fun HeardBoardRocketLine(unitId: String?, rockets: RocketProfileStore?) {
    if (unitId.isNullOrEmpty() || rockets == null) return
    Text(
        BoardText.currentRocket(rememberRocketOfBoard(rockets, unitId)?.name),
        style = MaterialTheme.typography.labelSmall,
        color = MaterialTheme.colorScheme.onSurfaceVariant,
    )
}

// ── Sections ──────────────────────────────────────────────────────────────

/**
 * A section that renders a device's full dashboard: a direct rocket, or the
 * rocket the foreground base station follows (through that link's mirror).
 * The header shows when it does real work — separating sections and hosting
 * the collapse control — or when [showHeaderWhenSolo] says it must.
 */
@Composable
private fun DeviceSection(
    section: DashboardSection,
    device: FleetDevice<DeviceSession>,
    collapsible: Boolean,
    showHeaderWhenSolo: (nowMs: Long) -> Boolean,
    deviceContent: @Composable (FleetDevice<DeviceSession>, DashboardSection?) -> Unit,
    knownDevices: KnownDeviceStore,
    rockets: RocketProfileStore?,
    speaks: Boolean,
) {
    var collapsed by remember { mutableStateOf(false) }
    // A section left collapsed when the others go away must not stay shut
    // with its header (and so its chevron) gone.
    val isCollapsed = collapsed && collapsible
    val now = rememberNowMs()
    // A direct link's board, firmware and rocket are on its own cards: only the
    // rocket is said here, while they are away.
    val record = if (section is DashboardSection.FocusedRelay) registryRecord(section.subject, knownDevices, now) else null
    val identity by device.session.identity.collectAsState()
    val board = when {
        section is DashboardSection.Direct -> identity.unitId.takeIf { isCollapsed }
        else -> record?.unitID
    }
    if (collapsible || showHeaderWhenSolo(now)) {
        RocketSectionHeader(
            subject = section.subject,
            nowMs = now,
            collapsible = collapsible,
            collapsed = isCollapsed,
            onToggle = { collapsed = !collapsed },
            record = record,
            board = board,
            rockets = rockets,
            speaks = speaks,
        )
    }
    // A direct link reads its board live (the device content's own line);
    // the followed relay's board is only known from its last Bluetooth link.
    if (section is DashboardSection.FocusedRelay && !isCollapsed) RegistryCalibrationLine(record)
    if (isCollapsed) {
        val telemetry by device.session.telemetry.collectAsState()
        CollapsedRocketSummary(telemetry)
    } else {
        deviceContent(device, section)
    }
}

/**
 * Header above a rocket's cards (iOS `RocketSectionHeader`): name, the rocket
 * the board flies in where the cards don't say it, transport and age, the red
 * shared-ID line, Follow on a relayed rocket the base station is not following,
 * and the collapse chevron.
 */
@Composable
private fun RocketSectionHeader(
    subject: RocketSubject,
    nowMs: Long,
    collapsible: Boolean,
    collapsed: Boolean,
    onToggle: () -> Unit,
    onFollow: (() -> Unit)? = null,
    /**
     * A relayed rocket's record in My Devices: what its board is, and when it
     * last reported over Bluetooth.  Null for a direct link.
     */
    record: KnownDevice?,
    /** The board whose rocket stands under the name ([HeardBoardRocketLine]), by its hardware ID. */
    board: String?,
    rockets: RocketProfileStore?,
    /** The voice callouts follow this rocket. */
    speaks: Boolean = false,
) {
    val tr = TrTheme.colors
    Row(
        Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(8.dp))
            .background(tr.cardSecondary)
            .clickable(enabled = collapsible, onClick = onToggle)
            .padding(horizontal = 12.dp, vertical = 8.dp),
        horizontalArrangement = Arrangement.spacedBy(8.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Box(Modifier.size(8.dp).background(freshnessColor(subject.freshness(nowMs)), CircleShape))
        Column(Modifier.weight(1f)) {
            Row(
                horizontalArrangement = Arrangement.spacedBy(4.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(subject.name, Modifier.weight(1f, fill = false), style = MaterialTheme.typography.titleMedium)
                if (speaks) {
                    Icon(
                        Icons.AutoMirrored.Filled.VolumeUp, "Voice callouts follow this rocket",
                        tint = MaterialTheme.colorScheme.onSurfaceVariant,
                        modifier = Modifier.size(14.dp),
                    )
                }
            }
            HeardBoardRocketLine(board, rockets)
            Text(
                FleetDashboard.sourceLine(subject, nowMs, record?.lastSeenEpochMillis),
                style = MaterialTheme.typography.labelSmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
            record?.let { FirmwareStamp.identityLine(it) }?.let {
                Text(
                    it,
                    style = MaterialTheme.typography.labelSmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            FleetDashboard.duplicateIdWarning(subject, nowMs)?.let { warning ->
                Row(
                    horizontalArrangement = Arrangement.spacedBy(4.dp),
                    verticalAlignment = Alignment.Top,
                ) {
                    Icon(Icons.Filled.Warning, null, tint = tr.statusBad, modifier = Modifier.size(14.dp))
                    Text(
                        warning,
                        style = MaterialTheme.typography.labelSmall,
                        fontWeight = FontWeight.SemiBold,
                        color = tr.statusBad,
                    )
                }
            }
        }
        if (onFollow != null) {
            // The chip's long-press "Focus base station here" does the same;
            // this is the discoverable one.
            OutlinedButton(
                onClick = onFollow,
                contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp),
            ) {
                Icon(Icons.Filled.GpsFixed, null, modifier = Modifier.size(14.dp))
                Text(" Follow", style = MaterialTheme.typography.labelMedium)
            }
        }
        if (collapsible) {
            Icon(
                if (collapsed) Icons.Filled.ExpandMore else Icons.Filled.ExpandLess,
                if (collapsed) "Expand" else "Collapse",
                tint = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

/**
 * #1629: a relayed rocket's calibration can only be what its board said over
 * Bluetooth last time (the LoRa link carries none of it), so the line says so.
 * Nothing when that board was never read or lacks nothing.
 */
@Composable
private fun RegistryCalibrationLine(record: KnownDevice?) {
    val line = record?.calibration?.notCalibratedLine ?: return
    Row(
        Modifier.fillMaxWidth().padding(horizontal = 4.dp),
        horizontalArrangement = Arrangement.spacedBy(6.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(Icons.Filled.Warning, null, tint = TrTheme.colors.statusWarn, modifier = Modifier.size(14.dp))
        Text(
            "$line (as of its last Bluetooth link)",
            style = MaterialTheme.typography.labelMedium,
            color = TrTheme.colors.statusWarn,
        )
    }
}

/**
 * #1676 item 5: a relayed rocket's My Devices record: its board and firmware as
 * it said over Bluetooth last time (the LoRa link carries neither), and when.
 */
@Composable
private fun registryRecord(subject: RocketSubject, knownDevices: KnownDeviceStore, nowMs: Long): KnownDevice? {
    val records by knownDevices.devices.collectAsState()
    return FirmwareStamp.record(subject, records, nowMs)
}

/**
 * The dashboard's units are on different commits (iOS `FirmwareMismatchRow`):
 * one orange line under the base-station strip.
 */
@Composable
private fun FirmwareMismatchRow(text: String) {
    val warn = TrTheme.colors.statusWarn
    Row(
        Modifier.fillMaxWidth().padding(horizontal = 4.dp),
        horizontalArrangement = Arrangement.spacedBy(6.dp),
        verticalAlignment = Alignment.Top,
    ) {
        Icon(Icons.Filled.Warning, null, tint = warn, modifier = Modifier.size(14.dp))
        Text(text, style = MaterialTheme.typography.labelMedium, color = warn)
    }
}

/** One line while a section is collapsed, more where it is not wide enough: state · altitude · rate · battery. */
@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun CollapsedRocketSummary(telemetry: TelemetryData, modifier: Modifier = Modifier) {
    val tr = TrTheme.colors
    val units = com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem.current
    val mono = MaterialTheme.typography.labelMedium.copy(fontFamily = FontFamily.Monospace)
    FlowRow(
        modifier
            .fillMaxWidth()
            .background(tr.cardSecondary, RoundedCornerShape(8.dp))
            .padding(horizontal = 12.dp, vertical = 8.dp),
        horizontalArrangement = Arrangement.spacedBy(12.dp),
        itemVerticalAlignment = Alignment.CenterVertically,
    ) {
        Text(
            stateDisplayLabel(telemetry.state),
            style = MaterialTheme.typography.labelMedium,
            fontWeight = FontWeight.Bold,
        )
        Text(telemetry.pressureAlt?.let { UnitFormatter.altitude(it.toDouble(), units) } ?: "N/A", style = mono)
        Text(telemetry.altitudeRate?.let { UnitFormatter.speed(it.toDouble(), units) } ?: "N/A", style = mono)
        Spacer(Modifier.weight(1f))
        Text(telemetry.socDisplay, style = mono)
    }
}

/**
 * A relayed rocket the base station is not following (iOS
 * `RelayRocketSectionView`): its state, the stale line, the shared card stack
 * dimmed by freshness, and Camera/Logging addressed to it alone, with the
 * desired state taken from its own telemetry.  The controls are not dimmed:
 * they still work on a stale rocket, and a faded button reads as disabled.
 */
@Composable
private fun RelayRocketSection(
    section: DashboardSection.Relay,
    collapsible: Boolean,
    followTarget: FleetDevice<DeviceSession>?,
    fleet: FleetManager<DeviceSession>,
    rockets: RocketProfileStore?,
    phoneLocation: PhoneLocationManager?,
    speaks: Boolean,
    checklists: DashboardChecklists?,
) {
    var collapsed by remember { mutableStateOf(false) }
    val isCollapsed = collapsed && collapsible
    val now = rememberNowMs()
    val subject = section.subject
    val telemetry = section.remote.telemetry
    val freshness = subject.freshness(now)
    val opacity = freshness.cardOpacity
    val record = registryRecord(subject, fleet.knownDevices, now)

    RocketSectionHeader(
        subject = subject,
        nowMs = now,
        collapsible = collapsible,
        collapsed = isCollapsed,
        onToggle = { collapsed = !collapsed },
        onFollow = followTarget?.let { bs -> { bs.session.setFocusRocket(section.remote.rocketId) } },
        record = record,
        board = record?.unitID,
        rockets = rockets,
        speaks = speaks,
    )
    if (isCollapsed) {
        CollapsedRocketSummary(telemetry, Modifier.alpha(opacity))
        return
    }

    RocketStateBanner(telemetry, Modifier.alpha(opacity))
    // As under the followed rocket's banner: this board has a checklist of its own.
    checklists?.Line(BoardLink(section.baseStation, section.remote.rocketId))
    RegistryCalibrationLine(record)
    FleetDashboard.staleAdvisory(freshness, now)?.let { line ->
        Text(
            line,
            style = MaterialTheme.typography.labelMedium,
            // Paced is not a warning: the rocket sends as often as its region
            // allows on the ground.
            color = if (freshness is RocketFreshness.Paced) MaterialTheme.colorScheme.onSurfaceVariant
            else TrTheme.colors.statusWarn,
            modifier = Modifier.padding(horizontal = 4.dp),
        )
    }

    BatteryAdvisory(telemetry, record?.boardFamily, Modifier.alpha(opacity))

    // The relayed frame's own status, worsened by the app's clock: a rocket
    // gone quiet keeps its last frame, which still says LIVE.  A paced rocket
    // between its frames on the ground draws as live (its last frame may be
    // the base station's STALE re-push of it).
    val dataStatus = when (freshness) {
        RocketFreshness.Live -> telemetry.dataStatus
        is RocketFreshness.Paced -> TelemetryData.DataStatus.LIVE
        else -> TelemetryData.DataStatus.STALE
    }
    val ageMs = when (freshness) {
        RocketFreshness.Live, is RocketFreshness.Paced -> 0L
        is RocketFreshness.Stale -> freshness.ageMs
        // A relayed rocket always has a last-heard time: its first frame sets it.
        is RocketFreshness.Lost -> freshness.lastSeenMs?.let { now - it } ?: 0L
    }
    val fixes by fleet.lastValidRocketFixes.collectAsState()
    val rssi by section.baseStation.session.connectedRssi.collectAsState()
    val baseIdentity by section.baseStation.session.identity.collectAsState()
    Column(Modifier.alpha(opacity), verticalArrangement = Arrangement.spacedBy(10.dp)) {
        // isBaseStation: relayed frames carry the relaying BS's own battery
        // fields, so the battery card shows the Rocket and "Base Stn" rows.
        RocketTelemetryCards(
            telemetry = telemetry,
            isBaseStation = true,
            dataStatus = dataStatus,
            bleRssi = rssi,
            phoneLocation = phoneLocation,
            // Latched per rocket by (network, rocket): a LOST rocket keeps
            // pointing at where it was last heard.
            rocketFix = subject.key?.let { fixes[it] },
            // A relayed rocket names no board: the edition decides.
            showsRailCurrent = rememberFeatures(section.baseStation.session).railCurrent,
            baseNetworkId = if (baseIdentity.unitId.isEmpty()) 0 else baseIdentity.networkId,
        )
        RocketStatusCards(
            telemetry, isBaseStation = true, dataStatus = dataStatus, dataAgeMs = ageMs,
            // A relayed rocket names no board: the edition decides.
            showsCamera = rememberFeatures(section.baseStation.session).camera,
        )
    }
    ControlsCard(section.baseStation.session, telemetry, section, showBaseStationLog = false)
}
