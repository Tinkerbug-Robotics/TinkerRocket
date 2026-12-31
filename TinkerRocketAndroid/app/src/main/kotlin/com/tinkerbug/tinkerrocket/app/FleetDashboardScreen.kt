package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.CellTower
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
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
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.BoardPage
import com.tinkerbug.tinkerrocket.session.DashboardSection
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetDashboard
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FleetOwner
import com.tinkerbug.tinkerrocket.session.KnownDevice
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.LoraRegionSyncer
import com.tinkerbug.tinkerrocket.session.PadNotes
import com.tinkerbug.tinkerrocket.session.RocketKey
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.RocketRoster
import com.tinkerbug.tinkerrocket.session.showPair
import kotlinx.coroutines.delay

/**
 * The connected dashboard (iOS `DashboardView` and `ConnectedFleetView`): a row
 * for every rocket and one for the base station, which stay at the top
 * ([PinnedRows]), and under them the cards of the one rocket on screen
 * ([FleetDashboard.shown]), which scroll.
 *
 * Those are rendered by [deviceContent]: on the rocket's own link, or on the
 * base station that follows it.  The decisions live in [FleetDashboard]
 * (`:core:session`), where they are tested.
 *
 * @param activeDevice rendered alone when the roster has nothing to show yet
 *   (a link whose session has not come up), or as its drop left it.
 */
@Composable
internal fun FleetDashboardContent(
    fleet: FleetManager<DeviceSession>,
    rockets: RocketProfileStore,
    activeDevice: FleetDevice<DeviceSession>,
    phoneLocation: PhoneLocationManager?,
    deviceContent: @Composable (FleetDevice<DeviceSession>, DashboardSection?) -> Unit,
    /** Voice callouts are on: mark the rocket they follow. */
    voiceOn: Boolean = false,
    /** The pre-flight checklists of the boards on it; null: shown without. */
    checklists: DashboardChecklists? = null,
    syncer: ActiveRocketSyncer? = null,
    /** null for the virtual rocket, which has none. */
    owner: FleetOwner? = null,
    /** Open a page of the base station's own, from its line. */
    onBaseStation: (BoardPage) -> Unit = {},
) {
    val devices by fleet.devices.collectAsState()
    val lost by fleet.lostLinks.collectAsState()
    val heldId by fleet.heldId.collectAsState()
    // Rebuilt on every connect, drop, identity readback and relayed-roster
    // change, which are also everything the base-station picks below read.
    val roster by remember(devices, lost) {
        FleetDashboard.rosterFlow(devices.values, fleet.knownDevices, lost)
    }.collectAsState(
        initial = remember(devices, lost) {
            RocketRoster.build(devices.values, fleet.knownDevices.devices.value, lost)
        },
    )
    val foregroundId by fleet.foregroundBSID.collectAsState()
    val activeId by fleet.activeDeviceId.collectAsState()
    val hidden by fleet.hiddenRocketKeys.collectAsState()
    // #1676 item 9: Add opens the device picker over the dashboard. Only that
    // tap opens it, so a background scan never pops it (#394).
    var adding by remember { mutableStateOf(false) }
    val bluetooth = rememberPageBluetooth(fleet)
    if (adding) AddDevice(fleet, rockets, bluetooth, onClose = { adding = false })
    val add = { bluetooth.scan(); adding = true }

    // The page's, also once its link has dropped; [foreground] is the one that
    // takes commands and speaks.
    val station = FleetDashboard.shownBaseStation(devices.values, foregroundId, lost, heldId)
    val foreground = FleetDashboard.foregroundBaseStation(devices.values, foregroundId)
    val focus = station?.session?.focusRocketId?.collectAsState()?.value
    val scoped = FleetDashboard.scoped(roster, station)
    val shown = FleetDashboard.shown(scoped, activeId?.let { devices[it] }, station, focus, heldId)
    val displayed = FleetDashboard.displayed(scoped, hidden, shown)
    val away = (scoped - displayed.toSet()).mapNotNull { it.key }
    // The rocket the callouts follow: the computer on screen, usually the
    // followed one (VoiceRocketPolicy). Voice speaks from the foreground
    // base station (FleetManager.voiceDevice).
    val voiceRid = foreground?.session?.voiceRocketId?.collectAsState()?.value
    val voiceNid = foreground?.session?.identity?.collectAsState()?.value?.networkId ?: 0
    // With none connected, a simulated flight on the rocket's own link.
    val ownLink = if (foreground == null) shown?.direct?.session else null
    val ownSim = ownLink?.telemetry?.collectAsState()?.value?.simActive == true
    val voiceKey = (voiceRid?.let { RocketKey(voiceNid, it) } ?: shown?.key?.takeIf { ownSim })?.takeIf { voiceOn }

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

    // Kept while the rocket on screen changes: it knows what it has sent.
    val regions = remember { LoraRegionSyncer() }
    BoxWithConstraints(Modifier.fillMaxSize()) {
        val pageHeight = maxHeight
        // Another rocket's cards start at the top.
        val page = key(shown?.id) { rememberScrollState() }
        Column {
            PinnedRows(
                fleet, displayed, shown, station, away, rockets, syncer, phoneLocation, voiceKey, checklists, lost,
                pageHeight = pageHeight, canAdd = bluetooth.availability.canScan, onAdd = add, onBaseStation = onBaseStation,
            )
            key(shown?.id) {
                Column(
                    Modifier
                        .weight(1f)
                        .fillMaxWidth()
                        .verticalScroll(page)
                        .navigationBarsPadding()
                        .padding(16.dp),
                    verticalArrangement = Arrangement.spacedBy(12.dp),
                ) {
                    // One LoRa region for the base station and its rocket.
                    LoraRegionSyncNotice(devices.values.map { it.session }, regions)
                    val stations = FleetDashboard.baseStations(devices.values) +
                        lost.map { it.device }.filter { it.session.isBaseStation }
                    if (stations.size > 1) PairSwitcher(stations, station, fleet::showPair)
                    owner?.let { OwnerLines(it) }
                    // A Board ID that looks like two boards. Said of every
                    // rocket with a row: it blocks that one's pyro test,
                    // whichever is on screen.
                    val now = rememberNowMs()
                    AttentionCard(
                        PadNotes.twoBoards(displayed.mapNotNull { FleetDashboard.duplicateIdWarning(it, now) })
                            .map { AttentionNote(it) },
                    )
                    val section = shown?.let { FleetDashboard.section(it, station, focus) }
                    val device = when (section) {
                        is DashboardSection.Direct -> section.device
                        // It is the followed one: its frames are the base
                        // station link's own telemetry.
                        is DashboardSection.FocusedRelay -> section.baseStation
                        null -> station ?: activeDevice
                    }
                    // A simulated flight that this phone started: its banner and
                    // Stop are at the top, and the button was far down.
                    val simulating by device.session.simLaunched.collectAsState()
                    LaunchedEffect(simulating) { if (simulating) page.animateScrollTo(0) }
                    deviceContent(device, section)
                }
            }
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

// ── Pair switcher ─────────────────────────────────────────────────────────

/**
 * Which base station's pair (the BS and the rockets it carries) the dashboard
 * foregrounds; only with two or more, connected or dropped.  A pure view
 * change: both links keep streaming, and voice follows the pick (#1098).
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

/**
 * The record in My Devices of the board the base station on [session] follows
 * ([KnownDeviceStore.heardBoard]): its rocket is said in the base station's
 * settings.  Null when it is not one board's for sure.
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
