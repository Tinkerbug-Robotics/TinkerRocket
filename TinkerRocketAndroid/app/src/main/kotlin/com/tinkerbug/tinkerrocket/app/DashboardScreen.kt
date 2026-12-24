package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.combinedClickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.BatteryAlert
import androidx.compose.material.icons.filled.Close
import androidx.compose.material.icons.filled.ExpandLess
import androidx.compose.material.icons.filled.LocationOff
import androidx.compose.material.icons.filled.ExpandMore
import androidx.compose.material.icons.filled.SignalCellularAlt
import androidx.compose.material.icons.filled.SignalCellularOff
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.CircularProgressIndicator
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
import kotlinx.coroutines.delay
import androidx.compose.ui.Alignment
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.rotate
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.semantics.clearAndSetSemantics
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.semantics.stateDescription
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.TrPyroContinuityBadge
import com.tinkerbug.tinkerrocket.protocol.IMUOrientationMode
import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.protocol.SignalQuality
import com.tinkerbug.tinkerrocket.protocol.pyroContinuityOf
import com.tinkerbug.tinkerrocket.protocol.railAmpsDisplay   // #850
import com.tinkerbug.tinkerrocket.protocol.showStateBanner
import com.tinkerbug.tinkerrocket.protocol.showValueViews
import com.tinkerbug.tinkerrocket.protocol.TrimAdvisory
import com.tinkerbug.tinkerrocket.protocol.showRocketBatteryRow
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.ReadinessHold
import com.tinkerbug.tinkerrocket.session.DashboardSection
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.StartRefusal
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import java.util.Locale
import com.tinkerbug.tinkerrocket.protocol.PyroCardPolicy
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule

/**
 * Phase 3 dashboard slice — the pad-ops core: identity header, staleness
 * banner (worsen-only effectiveDataStatus), rocket state, power section
 * gated on #377 (no blind cmd-8 until the first telemetry frame confirms
 * power state), battery / GNSS / link cards, pyro tiles with the four-state
 * continuity badge (#828).
 */
@Composable
fun DashboardScreen(
    fleet: FleetManager<DeviceSession>,
    /** The active device: tools open on it (a section's tool makes its device active first). */
    device: FleetDevice<DeviceSession>,
    onDisconnect: () -> Unit,
    demo: Boolean = false,
    syncer: com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer? = null,
    phoneLocation: PhoneLocationManager? = null,
    profileStore: com.tinkerbug.tinkerrocket.session.RocketProfileStore? = null,
    container: AppContainer? = null,
    tool: String? = null,
    onTool: (String?) -> Unit = {},
    /** Open [tool] on another device's section: MainActivity makes it active first. */
    onToolFor: (tool: String, deviceId: String) -> Unit = { t, _ -> onTool(t) },
    onOpenSettings: () -> Unit = {},
) {
    val session = device.session
    // Every link on this dashboard, for the checklist: it reads a rocket
    // through that rocket's own link, and the demo fleet's speak for none.
    val preflightLinks = rememberPreflightLinks(fleet, virtual = demo)

    // Tools sub-routes (iOS: sheets from the dashboard).  The route state is
    // owned by MainActivity, not here, so the top bar drawn above this screen
    // can tell that a tool is open -- see ConnectedTopBar's chevron.
    // #1629: leaving a calibration screen, however it closes, reads the
    // board again, so its calibration status says what was just stored.
    if (tool == "magcal" || tool == "sensorcal" || tool == "accelcal") {
        androidx.compose.runtime.DisposableEffect(tool) {
            onDispose { session.requestCalibrationStatus() }
        }
    }
    when (tool) {
        "servo" -> { ServoTestScreen(session, profileStore, onBack = { onTool(null) }); return }
        "sim" -> { SimulationScreen(session, onBack = { onTool(null) }); return }
        "scan" -> { FreqScanScreen(session, onBack = { onTool(null) }); return }
        "magcal" -> { MagCalScreen(session, device.deviceId, syncer, onBack = { onTool(null) }); return }
        // The GNSS page, from the Signal card's GNSS bar on a direct link.
        "gnss" -> { GnssScreen(session, container?.ionosphere, onBack = { onTool(null) }); return }
        "sensorcal" -> {
            SensorCalScreen(session, syncer, container?.ionosphere, onBack = { onTool(null) })
            return
        }
        // #1629: the offset is the board's, never the profile's; the syncer
        // only hands a saved high-g bias to this board's profile sensor cal.
        "accelcal" -> { AccelCalScreen(session, device.deviceId, syncer, onBack = { onTool(null) }); return }
        "preflight" -> {
            if (container != null && profileStore != null) {
                PreflightActiveChecklistScreen(
                    session = session,
                    links = preflightLinks,
                    preflight = container.preflightStore,
                    profiles = profileStore,
                    syncer = syncer,
                    fleetScope = container.fleetScope,
                    onBack = { onTool(null) },
                )
            }
            return
        }
        // docs/plans/rockets-and-devices.md: the Rockets screens, from the
        // header's rocket button; the connected rocket's sync section on top.
        "rockets" -> {
            if (container != null) {
                RocketsNavigator(container = container, session = session, onBack = { onTool(null) })
            }
            return
        }
        "ota" -> {
            // The return sits outside the null check so an unroutable state
            // renders nothing rather than falling through into the dashboard
            // body.  One screen per route state is the invariant the teardown
            // hooks rest on: two screens composed at once would mean a tool's
            // onDispose never runs while its route is still selected.
            if (container != null) {
                FirmwareUpdateScreen(container, device.deviceId, session, onBack = { onTool(null) })
            }
            return
        }
    }
    // #1650: the test fire for one pyro channel, on this device's link.
    pyroTestChannel(tool)?.let { ch ->
        PyroTestFireScreen(session, ch, onClose = { onTool(null) })
        return
    }

    // Phone GPS/compass run only while the dashboard is visible (the iOS
    // onAppear/onDisappear discipline — continuous updates leak battery).
    if (phoneLocation != null) {
        androidx.compose.runtime.DisposableEffect(Unit) {
            phoneLocation.start()
            // The fix at the START of a logging session is the one worth
            // having; a timestamp left from the previous session would
            // otherwise suppress it (iOS resets on the same edge).
            phoneLocation.resetFixThrottle()
            onDispose { phoneLocation.stop() }
        }
        // The fix push to the base station lives with the fleet content now,
        // which knows the foreground one (#1650, FleetDashboardContent).
    }

    // #1650: the rocket-centric dashboard — pair switcher, units bar, the
    // base-station strip, then one section per displayed rocket.  A direct
    // rocket and the rocket the base station follows each get the full
    // device dashboard below; other relayed rockets get their card stack.
    val voiceOn = container?.announcer?.enabled?.collectAsState()?.value ?: false
    FleetDashboardContent(
        fleet = fleet,
        activeDevice = device,
        phoneLocation = phoneLocation,
        voiceOn = voiceOn,
        deviceContent = { d, section ->
            DeviceDashboardContent(
                device = d,
                section = section,
                demo = demo,
                syncer = syncer,
                phoneLocation = phoneLocation,
                profileStore = profileStore,
                knownDevices = fleet.knownDevices,
                preflightLinks = preflightLinks,
                container = container,
                onTool = { t -> if (t == null) onTool(null) else onToolFor(t, d.deviceId) },
                onOpenSettings = onOpenSettings,
            )
        },
    )
}

/**
 * One device's full dashboard: a direct rocket, or a base station showing the
 * rocket its radio follows.  Until #1650 this was the whole screen; it is now
 * one section of it, so it neither scrolls nor pads itself.
 *
 * [section] routes the Controls card's commands to the section's own rocket;
 * null for a base station still searching, which has no rocket to command.
 */
@Composable
private fun DeviceDashboardContent(
    device: FleetDevice<DeviceSession>,
    section: DashboardSection?,
    demo: Boolean,
    syncer: com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer?,
    phoneLocation: PhoneLocationManager?,
    profileStore: com.tinkerbug.tinkerrocket.session.RocketProfileStore?,
    /** My Devices: on a relay, names the followed board whose settings the pyro tiles show (#1676). */
    knownDevices: com.tinkerbug.tinkerrocket.session.KnownDeviceStore?,
    /** Every link on this dashboard: the checklist line reads its rocket's own. */
    preflightLinks: PreflightLinks,
    container: AppContainer?,
    onTool: (String?) -> Unit,
    onOpenSettings: () -> Unit,
) {
    val session = device.session
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val telemetry by session.telemetry.collectAsState()
    val connected by session.isConnected.collectAsState()
    val identity by session.identity.collectAsState()
    val hasTelemetry by session.hasReceivedTelemetry.collectAsState()
    val dataStatus by session.effectiveDataStatus.collectAsState()
    // #1039: the freshness AGE, not just the status. It already reaches the
    // pyro tiles; the go/no-go banner is the one consumer that never got it.
    val dataAgeMs by session.effectiveDataAgeMs.collectAsState()
    // A focused rocket that spaces its frames out on the ground (an hourly
    // airtime limit, LoraPadPacing) is NOT stale between them: the display
    // draws it as live with a calm banner saying when the next frame is due.
    // The pyro rows keep the strict [dataStatus] (3 s rule).  iOS DashboardView.
    val padPacing by session.focusedPadPacing.collectAsState()
    val shownStatus =
        if (padPacing != null) TelemetryData.DataStatus.LIVE else dataStatus
    // #1060: time since a frame reached this phone — distinct from
    // effectiveDataAgeMs, which is the relayed rocket's own age stamp.
    val telemetryAgeMs by session.telemetryAgeMs.collectAsState()
    val rssi by session.connectedRssi.collectAsState()
    val poweringOn by session.poweringOn.collectAsState()
    val focusRocketId by session.focusRocketId.collectAsState()
    val imuOrientName by session.imuOrientationName.collectAsState()
    val imuOrientMode by session.imuOrientationMode.collectAsState()
    // iOS isOnPadState (DashboardView.swift:2422) — the two states in which a
    // ground test is allowed to move control surfaces.
    val simLaunched by session.simLaunched.collectAsState()
    val onPad = telemetry.state == "READY" || telemetry.state == "PRELAUNCH"
    val groundTestActive by session.groundTestActive.collectAsState()
    val startRefusal by session.startRefusal.collectAsState()
    // What this rocket's board has (AppEdition.kt): a Beetle has no fins to
    // test, and the store edition shows no fin tools at all.
    val features = rememberFeatures(session)
    // #1061: the rocket's REPORTED sim bit OR the local launch latch. The
    // latch alone dies on a BLE reconnect (a new DeviceSession per reconnect),
    // which would make the Stop control vanish mid-sim; telemetry keeps the
    // banner up as long as the sim actually runs. Same rule as iOS (#393).
    val simBannerVisible = simLaunched || telemetry.simActive

    Column(
        Modifier.fillMaxWidth(),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        // Header — direct links only since #1650: a base station's name and
        // ids moved to the strip above the sections (iOS BaseStationStripView),
        // and this is the iOS ActiveRocketHeader's slot.
        if (!session.isBaseStation) Row(
            Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            // weight(1f) so a wide device name YIELDS instead of shoving the
            // action row off-screen: #645's voice chip widened the right side
            // and "Rocket Computer V6" pushed Disconnect past the screen edge
            // — clipped to invisible, leaving no way off the device. The name
            // wraps; the actions never move.
            Column(Modifier.weight(1f)) {
                Text(
                    (identity.unitName.ifEmpty { device.advertisedName }) +
                        if (demo) "  (virtual)" else "",
                    style = MaterialTheme.typography.titleLarge,
                )
                Text(
                    "nid ${identity.networkId ?: "—"} · rid ${identity.rocketId ?: "—"} · " +
                        "fw ${identity.firmwareVersion ?: "—"}",
                    style = MaterialTheme.typography.bodySmall,
                )
                // #375: "connected but not yet pushed" must never render
                // as silent nothing — the sync badge is always on the header.
                syncer?.let {
                    val syncState by it.syncState.collectAsState()
                    SyncStateLine(syncState)
                }
                // docs/plans/rockets-and-devices.md: the rocket this board flies
                // in; opens the Rockets screen with its sync section on top.
                if (profileStore != null && container != null) {
                    val map by profileStore.rocketOfBoardMap.collectAsState()
                    val rocketList by profileStore.rockets.collectAsState()
                    val rocketName = map[identity.unitId]?.let { rid -> rocketList.firstOrNull { it.id == rid }?.name }
                    TextButton(
                        onClick = { onTool("rockets") },
                        contentPadding = androidx.compose.foundation.layout.PaddingValues(0.dp),
                    ) {
                        Text(
                            rocketName?.let { "Rocket: $it ›" } ?: "Rockets ›",
                            style = MaterialTheme.typography.bodySmall,
                        )
                    }
                }
            }
            // Voice + disconnect moved to ConnectedTopBar (iOS toolbar
            // arrangement, design pass) — the header is identity only now,
            // which also retires the #645 clipped-Disconnect hazard for good.
        }

        // Staleness banner (#390 worsen-only overlay), or the calm pad-pacing
        // banner while the rocket is between the frames it spaces out.
        val pacing = padPacing
        // A base station scanning for noise hears no rocket until the scan
        // ends: say so before any syncing or stale banner (iOS BaseScanBanner).
        val scanDetail = if (session.isBaseStation) BaseScanCopy.detail(telemetry.bsScanS) else null
        if (scanDetail != null) {
            BaseScanBanner(scanDetail)
        } else if (pacing != null) {
            PadPacingBanner(pacing)
        } else if (dataStatus != TelemetryData.DataStatus.LIVE) {
            val syncing = dataStatus == TelemetryData.DataStatus.SYNCING
            Banner(
                text = when (dataStatus) {
                    TelemetryData.DataStatus.SYNCING -> "Syncing…"
                    TelemetryData.DataStatus.STALE -> "STALE DATA — link degraded"
                    else -> "NO DATA"
                },
                // Startup sync is not a fault; it rendered in the same red as a
                // dead link, so all three states read identically.  STALE keeps
                // red rather than iOS's orange -- design-language.md:63 settles
                // that deliberately, a launch-safety signal that should shout.
                color = if (syncing) tr.statusPending else tr.statusBad,
            )
        }

        // Rocket state — iOS RocketStateView twin (#382 display mapping:
        // READY and PRELAUNCH both render "PRELAUNCH" with a readiness badge
        // carrying the real distinction; raw wire strings untouched).
        //
        // Hidden ONLY for a syncing base station that has caught no rocket —
        // see showStateBanner for both meanings of SYNCING and why collapsing
        // them broke the iOS twin.
        if (showStateBanner(shownStatus, session.isBaseStation)) {
            RocketStateBanner(telemetry)
        }

        // #1082: the FC's "GNSS absent, flying degraded" verdict (sensor_health
        // bit 22, #557) — decoded into gnssAbsentMode since forever and
        // consumed by nothing on Android. This is the iOS GnssAbsentBannerView
        // twin, in the same slot: after the state banner, before the preflight
        // advisory.
        //
        // It is NOT the GNSS fix dot. A dead module looks, through fix health
        // alone, exactly like a receiver still hunting satellites — so it reads
        // as "wait longer" rather than "this flight has no position". The one
        // other Android surface that names it is the FC boot line, and that is
        // gone before the pad on a direct link and never sent at all over a
        // relay, so without this there is no surface.
        //
        // Its own banner in the caution colour: it never recolours the state
        // banner, which sensor health owns.
        if (telemetry.gnssAbsentMode &&
            dataStatus != TelemetryData.DataStatus.SYNCING) {
            GnssAbsentBanner()
        }

        // Pre-flight checklist advisory: one quiet progress line for the
        // rocket this link names, right under the state banner.  Advisory only — it
        // never recolors the banner (sensor health owns that) and renders
        // nothing when it names no rocket or no checklist is configured,
        // apart from one sentence when a base station cannot choose between
        // two of the person's boards.
        if (container != null && profileStore != null) {
            PreflightAdvisoryLine(
                session = session,
                links = preflightLinks,
                preflight = container.preflightStore,
                profiles = profileStore,
                syncer = syncer,
                fleetScope = container.fleetScope,
                onOpen = { onTool("preflight") },
            )
        }

        // #1085: the frame told us it was trimmed to fit the MTU window, so
        // say so — the firmware holds seven bytes back specifically so this
        // flag always fits "so the partial frame isn't a silent blackout", and
        // until now neither app read it. Without this the dropped keys fall
        // back to their decode defaults and the dashboard reads as a rocket
        // whose sensors stopped, mid-flight, while the one field guaranteed to
        // arrive is the one saying the frame was partial. Shown for "tr":1
        // alone (the session reads TelemetryData.tier1Trimmed): "tr":2, Tier 1
        // whole and only the tail dropped, is every relayed frame with a fix.
        //
        // Same rule as the two lines around it: advisory only, never a
        // recolour of the state banner. Held for a few seconds by the session
        // because the flag toggles with payload size frame to frame.
        val trimAdvisory by session.trimAdvisoryVisible.collectAsState()
        if (trimAdvisory) {
            Row(
                Modifier.fillMaxWidth().padding(vertical = 4.dp),
                horizontalArrangement = Arrangement.Center,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Icon(
                    Icons.Filled.SignalCellularAlt,
                    contentDescription = null,
                    tint = tr.statusWarn,
                    modifier = Modifier.size(16.dp),
                )
                Text(
                    "  ${TrimAdvisory.TEXT}",
                    style = MaterialTheme.typography.labelMedium,
                    color = tr.statusWarn,
                )
            }
        }

        // GTV Blue, 2026-11-01: the app showed station-keeping on and the
        // flight computer flew with it off.  This is the flight computer's own
        // word against the active profile (GuidanceStateCheck).
        // Guidance flies the fins: no line for a board without them.
        if (profileStore != null && features.finControl) {
            val profileList by profileStore.profiles.collectAsState()
            val activeId by profileStore.activeId.collectAsState()
            GuidanceStateLine(
                rememberGuidanceStateCheck(session, profileList.firstOrNull { it.id == activeId }),
            )
        }

        // "LoRa off": one quiet line, same shape and placement as the
        // preflight advisory and under the same rule — advisory only, it never
        // recolors the state banner.  Worth a line at all because a muted
        // rocket looks exactly like a working one from a directly-connected
        // phone, right up until it flies and there is no downlink to follow it
        // with.  Only a direct link can know: a base-station relay hears
        // nothing from a muted rocket, so there is no config readback to read
        // this from — hence the isBaseStation guard rather than a
        // confidently-wrong "transmitting".
        val rocketCfg by session.rocketConfig.collectAsState()
        if (!session.isBaseStation && rocketCfg?.loraTxDisabled == true) {
            Row(
                Modifier.fillMaxWidth().clickable(onClick = onOpenSettings)
                    .padding(vertical = 4.dp),
                horizontalArrangement = Arrangement.Center,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Icon(
                    Icons.Filled.SignalCellularOff,
                    contentDescription = null,
                    tint = tr.statusWarn,
                    modifier = Modifier.size(16.dp),
                )
                Text(
                    "  LoRa off — no telemetry downlink",
                    style = MaterialTheme.typography.labelMedium,
                    color = tr.statusWarn,
                )
            }
        }

        BatteryHighAdvisory(telemetry)

        // #1166: the hold-up supercap never charged — the out computer says so
        // once V_SCAP has sat under its charged bar for the grace window.  Same
        // quiet line and the same rule as the LoRa-off advisory: never a
        // recolour, never an arm block.  Direct links only — the LoRa relay
        // does not carry the key, so on a base station it is simply absent.
        val holdupText = telemetry.holdupAdvisoryText
        if (!session.isBaseStation && holdupText != null) {
            Row(
                Modifier.fillMaxWidth().padding(vertical = 4.dp),
                horizontalArrangement = Arrangement.Center,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Icon(
                    Icons.Filled.BatteryAlert,
                    contentDescription = null,
                    tint = tr.statusWarn,
                    modifier = Modifier.size(16.dp),
                )
                Text(
                    "  $holdupText",
                    style = MaterialTheme.typography.labelMedium,
                    color = tr.statusWarn,
                )
            }
        }

        // #1553: the pyro fault-current trip fired this boot — the OC dropped
        // arm consent for 250 ms on > 30 A.  Same line shape as the hold-up
        // advisory but statusBad, not statusWarn: a channel likely did not
        // fire, and this is the only place the phone says why.  Still no
        // recolour of the banner and no arm block.  Then the config overlap
        // advisory, statusWarn — a fix-before-flight hint.  Direct links only
        // — the LoRa relay does not carry the keys.  iOS twin:
        // DashboardView.swift, next to the hold-up line.
        val faultText = telemetry.pyroFaultAdvisoryText
        if (!session.isBaseStation && faultText != null) {
            Row(
                Modifier.fillMaxWidth().padding(vertical = 4.dp),
                horizontalArrangement = Arrangement.Center,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Icon(
                    Icons.Filled.Warning,
                    contentDescription = null,
                    tint = tr.statusBad,
                    modifier = Modifier.size(16.dp),
                )
                Text(
                    "  $faultText",
                    style = MaterialTheme.typography.labelMedium,
                    color = tr.statusBad,
                )
            }
        }
        val overlapText = telemetry.pyroOverlapAdvisoryText
        if (!session.isBaseStation && overlapText != null) {
            Row(
                Modifier.fillMaxWidth().padding(vertical = 4.dp),
                horizontalArrangement = Arrangement.Center,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Icon(
                    Icons.Filled.Warning,
                    contentDescription = null,
                    tint = tr.statusWarn,
                    modifier = Modifier.size(16.dp),
                )
                Text(
                    "  $overlapText",
                    style = MaterialTheme.typography.labelMedium,
                    color = tr.statusWarn,
                )
            }
        }

        // #412: the LoRa daughterboard is absent, or its firmware does not
        // match ours.  Same rule again — one quiet line, no recolour, no arm
        // block.  Direct links only, and necessarily so: both states mean the
        // radio is off, so this cannot arrive over LoRa.  Absent entirely on
        // boards with no daughterboard, so nothing shows on V7/V8/V9 or the
        // mini.  iOS twin: DashboardView.swift, next to the hold-up line.
        val modemText = telemetry.modemAdvisoryText
        if (!session.isBaseStation && modemText != null) {
            Row(
                Modifier.fillMaxWidth().padding(vertical = 4.dp),
                horizontalArrangement = Arrangement.Center,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Icon(
                    Icons.Filled.SignalCellularOff,
                    contentDescription = null,
                    tint = tr.statusWarn,
                    modifier = Modifier.size(16.dp),
                )
                Text(
                    "  $modemText",
                    style = MaterialTheme.typography.labelMedium,
                    color = tr.statusWarn,
                )
            }
        }

        // #1629: what this board's flight computer lacks for calibration, as
        // the board said it — never the profile, and never a calibration not
        // read yet.  Same quiet line and rule as the advisories above: no
        // recolour, no arm block.  It opens Settings, which lists each sensor.
        val calibration by session.calibration.collectAsState()
        val calLine = calibration.notCalibratedLine
        if (!session.isBaseStation && calLine != null) {
            Row(
                Modifier.fillMaxWidth().clickable(onClick = onOpenSettings)
                    .padding(vertical = 4.dp),
                horizontalArrangement = Arrangement.Center,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Icon(
                    Icons.Filled.Warning,
                    contentDescription = null,
                    tint = tr.statusWarn,
                    modifier = Modifier.size(16.dp),
                )
                Text(
                    "  $calLine",
                    style = MaterialTheme.typography.labelMedium,
                    color = tr.statusWarn,
                )
            }
        }

        // Power section — #377: never offer the blind cmd-8 toggle until the
        // first telemetry frame of this session confirmed the power state.
        //
        // Direct links only, as on iOS ("rocket only, confirmed by telemetry",
        // DashboardView.swift:574, which gates the same branch on
        // deviceType == .rocket).  The power pin is an OC-local signal that the
        // LoRa relay does not carry: on a base-station link fs bit 0x10 is
        // always clear, so this card read a confident "OFF" with a Power on
        // button directly above a live banner from a rocket that was plainly
        // powered and reporting READY (bench 2026-08-11, fs=128 = bsLogging
        // only). Offering to power on a running rocket is worse than showing
        // nothing.
        if (!session.isBaseStation) {
        Card(Modifier.fillMaxWidth()) {
            Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("Rocket power", style = MaterialTheme.typography.titleMedium)
                when {
                    !hasTelemetry -> Text("Power state unknown until telemetry arrives.")
                    poweringOn -> Text("Powering on…")
                    telemetry.pwrPinOn -> Row(
                        horizontalArrangement = Arrangement.spacedBy(12.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text("ON")
                        Button(onClick = { session.sendPowerState(railOn = false) }) { Text("Power off") }
                    }
                    else -> Row(
                        horizontalArrangement = Arrangement.spacedBy(12.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text("OFF")
                        Button(onClick = { session.beginPowerOn() }) { Text("Power on") }
                    }
                }
            }
        }
        }

        // The card stack every rocket section shares (#1650).
        val lastFix by session.lastValidRocketFix.collectAsState()
        RocketTelemetryCards(
            telemetry = telemetry,
            isBaseStation = session.isBaseStation,
            dataStatus = shownStatus,
            bleRssi = rssi,
            directOrientationName = imuOrientName,
            directOrientationMode = imuOrientMode,
            directGnssReceiver = identity.fcGnss,
            phoneLocation = phoneLocation,
            showsRailCurrent = features.railCurrent,
            baseNetworkId = if (identity.unitId.isEmpty()) 0 else identity.networkId,
            // #1042: never point the arrow at a rocket other than the
            // focused one — the fix carries its rocketId for this.
            rocketFix = lastFix?.takeIf { it.rocketId == focusRocketId },
            // A direct link: the GNSS bar opens the GNSS page.  A base
            // station relays no 0xD0 frame, so its bar opens nothing.
            onGnssOpen = if (session.isBaseStation) null else ({ onTool("gnss") }),
        )

        // #1061: SIM MODE banner with its own Stop. Android launched
        // simulations and then showed nothing at all: it decoded the sim bit
        // and never read it, and had no sender for SIM_STOP anywhere — so a
        // simulated flight was indistinguishable from a real one on screen,
        // and the only way to end one was to power-cycle the rocket.
        if (simBannerVisible) {
            com.tinkerbug.tinkerrocket.app.theme.TrCard {
                Row(
                    Modifier.fillMaxWidth(),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(12.dp),
                ) {
                    Column(Modifier.weight(1f)) {
                        Text(
                            "SIM MODE",
                            style = MaterialTheme.typography.titleSmall,
                            color = tr.statusWarn,
                        )
                        Text(
                            "Simulated flight. The rocket is not moving.",
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                    com.tinkerbug.tinkerrocket.app.theme.TrCompactButton(
                        "Stop sim", tr.statusWarn, { session.stopSimulation() },
                    )
                }
            }
        }

        // Store edition (AppEdition.kt): it supports the Beetle only. Anything
        // else still connects and shows its telemetry, but its board-specific
        // screens are hidden, so say why.
        if (!features.boardSupported) {
            com.tinkerbug.tinkerrocket.app.theme.TrCard {
                Column {
                    Text(
                        "Flight computer not supported",
                        style = MaterialTheme.typography.titleSmall,
                        color = tr.statusWarn,
                    )
                    Text(
                        "This app supports the Beetle only. " +
                            "Settings and tools for this flight computer are hidden.",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
        }

        // #1084: Ground Test runs the FC's closed-loop bench mix and has NO
        // idle or link-loss timeout — its only failsafe is launch detection —
        // so the banner carrying Stop is part of the feature, not decoration.
        if (groundTestActive) {
            com.tinkerbug.tinkerrocket.app.theme.TrCard {
                Row(
                    Modifier.fillMaxWidth(),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(12.dp),
                ) {
                    Column(Modifier.weight(1f)) {
                        Text(
                            "GROUND TEST",
                            style = MaterialTheme.typography.titleSmall,
                            color = tr.statusWarn,
                        )
                        Text(
                            "Fins move with live sensors. Keep clear.",
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                    com.tinkerbug.tinkerrocket.app.theme.TrCompactButton(
                        "Stop test", tr.statusWarn, { session.setGroundTestActive(false) },
                    )
                }
            }
        }

        startRefusal?.let { StartRefusedBanner(it, onClose = session::clearStartRefusal) }

        RocketStatusCards(telemetry, session.isBaseStation, shownStatus, dataAgeMs, features.camera)

        // Pyro tiles: iOS PyroChannelsView twin (2x2 grid).  Badge ladder per
        // tile:
        // FIRED beats everything; the continuity badge shows while armed or
        // for 5 s after that tile's manual test (single-reveal state — a
        // second tap MOVES the reveal, the iOS quirk included); a TESTING
        // spinner replaces it while cmd 35 round-trips BLE→OC→I2C→FC (#411).
        // The badge carries four states (#828): red is a MEASURED open, and a
        // channel nobody has tested reads NOT TESTED, not NO CONT. #297
        // fail-safe on a stale frame is NO DATA.
        //
        // #838 item 7: this was wrapped in `if (!session.isBaseStation)`,
        // commented "direct rocket links only — iOS hides pyro on BS links".
        // iOS does the OPPOSITE: DashboardView renders
        // PyroChannelsView(relayMode: true) on a base-station link, with
        // continuity from the relayed health scorecard. So the comment both
        // misdescribed the reference implementation and disguised a missing
        // safety display as deliberate parity — in the standard pad
        // configuration (rocket relaying over LoRa to a BS the phone is paired
        // to) the Android operator had NO continuity readout at all, on the
        // only link available at the pad.
        //
        // pyroContinuityOf already handles the relay path correctly; nothing
        // called it on this screen with isBaseStation = true because nothing
        // rendered.
        run {
            val relay = session.isBaseStation
            val config by session.rocketConfig.collectAsState()
            val contPendingUntil by session.contTestPendingUntil.collectAsState()
            var contTestChannel by remember { mutableStateOf(0) }
            LaunchedEffect(contTestChannel) {
                if (contTestChannel != 0) {
                    delay(5_000)
                    contTestChannel = 0
                }
            }
            // TESTING ends on a clock edge, not a state change — tick until
            // the newest window expires so the spinner swaps back to a badge.
            var nowMs by remember { mutableStateOf(System.currentTimeMillis()) }
            LaunchedEffect(contPendingUntil) {
                // The state and the loop condition must read the SAME sample —
                // sampling twice lets a deadline fall between them and strands
                // the spinner on forever (nothing rewrites nowMs after exit).
                while (true) {
                    nowMs = System.currentTimeMillis()
                    if (contPendingUntil.values.none { it > nowMs }) break
                    delay(150)
                }
            }
            val units = com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem.current
            // No armed/fired bits exist on the relay path — the LoRa downlink
            // carries no pyro_status — so force them false rather than render
            // a zero as a reading (iOS relayMode does the same).
            val armed = PyroCardPolicy.armed(relay, telemetry.pyroArmed)
            val inflight = telemetry.state == "INFLIGHT"

            // iOS pyroChannelConfig(_:): no readback yet → (false, 0, 0),
            // which renders "Disabled" until the cmd-20 burst lands (~1 s).
            //
            // On a relay there is no cmd-20 readback to wait for — the config
            // never arrives over LoRa — so the FOLLOWED board's own settings
            // stand in (#1676, iOS configProvider): (network, rocket ID) → its
            // My Devices record → the settings bound to that board. Never the
            // active profile: that is whichever board was last on Bluetooth,
            // with three rockets on one base station usually another one.
            // Unbound (never on a direct link): the tiles say so. The settings
            // describe what the app believes it pushed, not what the rocket
            // echoed, which is why the card is labelled "(via LoRa)".
            val profile = if (relay && profileStore != null && knownDevices != null) {
                // Collected so the tiles follow a focus switch, a My Devices
                // change and a settings edit.
                val remotes by session.remoteRockets.collectAsState()
                val registry by knownDevices.devices.collectAsState()
                val sets by profileStore.profiles.collectAsState()
                val boardMap by profileStore.rocketOfBoardMap.collectAsState()
                remember(focusRocketId, identity.networkId, remotes, registry, sets, boardMap) {
                    focusRocketId?.let { rid ->
                        val remote = remotes.firstOrNull { it.rocketId == rid }
                        profileStore.profileFor(
                            networkId = identity.networkId ?: 0,
                            rocketId = rid,
                            name = remote?.unitName,
                            knownDevices = knownDevices,
                            relayedId = remote?.relayedUnitId,
                        )
                    }
                }
            } else {
                null
            }
            val settingsKnown = !relay || profile != null
            fun channelConfig(ch: Int): Triple<Boolean, Int, Float> {
                profile?.let { p ->
                    return when (ch) {
                        1 -> Triple(p.pyro1Enabled, p.pyro1TriggerMode, p.pyro1TriggerValue)
                        2 -> Triple(p.pyro2Enabled, p.pyro2TriggerMode, p.pyro2TriggerValue)
                        3 -> Triple(p.pyro3Enabled, p.pyro3TriggerMode, p.pyro3TriggerValue)
                        else -> Triple(p.pyro4Enabled, p.pyro4TriggerMode, p.pyro4TriggerValue)
                    }
                }
                val c = config ?: return Triple(false, 0, 0f)
                return when (ch) {
                    1 -> Triple(c.pyro1Enabled, c.pyro1TriggerMode, c.pyro1TriggerValue)
                    2 -> Triple(c.pyro2Enabled, c.pyro2TriggerMode, c.pyro2TriggerValue)
                    3 -> Triple(c.pyro3Enabled, c.pyro3TriggerMode, c.pyro3TriggerValue)
                    else -> Triple(c.pyro4Enabled, c.pyro4TriggerMode, c.pyro4TriggerValue)
                }
            }

            // iOS triggerDescription: mode 0 = seconds after apogee; 2 and 3
            // (staging, air start) seconds after launch / burnout; else
            // altitude, stored in meters, shown in the display unit with no
            // space before the unit ("150m on descent" / "492ft on descent").
            fun triggerText(mode: Int, value: Float): String =
                PyroTriggerRule.triggerText(mode, value) { m ->
                    String.format(
                        Locale.ROOT, "%.0f%s",
                        UnitFormatter.altitudeValue(m.toDouble(), units),
                        UnitFormatter.altitudeUnit(units),
                    )
                }

            @Composable
            fun tile(ch: Int, cont: Boolean, fired: Boolean, modifier: Modifier) {
                // #828: `cont && live` collapsed "never measured" into the
                // same red NO CONT as a measured open. The raw bit is still
                // read for the legacy path inside pyroContinuityOf.
                val continuity = pyroContinuityOf(
                    telemetry = telemetry,
                    channel = ch,
                    isConnected = connected,
                    dataStatus = dataStatus,
                    isBaseStation = session.isBaseStation,
                    // #1060: connected is not the same as talking. This
                    // recomposes on the session's 2 s freshness tick, so the
                    // verdict ages even when no frames arrive.
                    telemetryAgeMs = telemetryAgeMs,
                )
                val (enabled, mode, value) = channelConfig(ch)
                PyroTile(
                    ch = ch,
                    text = PyroCardPolicy.tileText(relay, settingsKnown, enabled) { triggerText(mode, value) },
                    fired = fired,
                    continuity = continuity,
                    // Always revealed on a relay: `armed` is unavailable there,
                    // so gating on it would hide the readout permanently — and
                    // the readout is the entire point of this card at the pad.
                    // Matches iOS `relayMode || armed || contTestChannel`.
                    revealed = PyroCardPolicy.revealed(relay, armed, contTestChannel, ch),
                    testing = (contPendingUntil[ch] ?: 0L) > nowMs,
                    // Rail gate matches the iOS tile: the OC refuses cmd 35
                    // rail-off (queued ARM pulse would deliver at power-on);
                    // this compact tile hides the button until power-on and
                    // the Settings twin carries the explanatory caption.
                    // #1650: on a relay the stand-back LoRa test (cmd 50 →
                    // inner 35, to the focused rocket). On both links offered
                    // only while a test would actually go out (iOS
                    // pyroCommandPathReady): on a relay, a focused rocket heard
                    // live within 3 s whose ID is not shared; on a direct link,
                    // a rocket heard within 3 s that sends no file. Read on
                    // every frame and on the 2 s age tick, so it drops when the
                    // rocket goes quiet.
                    showTestButton = PyroCardPolicy.showTestButton(
                        relay, armed, fired, inflight, telemetry.pwrPinOn,
                        pathReady = session.pyroCommandPathReady(),
                    ),
                    onTestContinuity = {
                        session.sendPyroContTest(ch)
                        contTestChannel = ch
                    },
                    modifier = modifier,
                    // On a relay the tile opens the stand-back test fire, as on
                    // iOS; the screen does the guarding. A direct link's test
                    // fire is under Settings, off the dashboard.
                    onTap = if (relay) ({ onTool(pyroTestTool(ch)) }) else null,
                )
            }

            Card(Modifier.fillMaxWidth()) {
                Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
                    Text(
                        PyroCardPolicy.title(relay, armed),
                        style = MaterialTheme.typography.titleMedium,
                    )
                    Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                        // Fired bits are direct-link only, like armed.
                        tile(1, telemetry.pyro1Cont, PyroCardPolicy.fired(relay, telemetry.pyro1Fired), Modifier.weight(1f))
                        tile(2, telemetry.pyro2Cont, PyroCardPolicy.fired(relay, telemetry.pyro2Fired), Modifier.weight(1f))
                    }
                    Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                        tile(3, telemetry.pyro3Cont, PyroCardPolicy.fired(relay, telemetry.pyro3Fired), Modifier.weight(1f))
                        tile(4, telemetry.pyro4Cont, PyroCardPolicy.fired(relay, telemetry.pyro4Fired), Modifier.weight(1f))
                    }
                    // #1231: one quiet line, only when the tiles are NOT
                    // showing what the flight computer will fire on — or it
                    // holds nothing at all.  iOS PyroChannelsView twin.
                    (PyroCardPolicy.provenanceNote(relay, config, telemetry.pwrPinOn)
                        ?: PyroCardPolicy.unboundNote(relay, settingsKnown))?.let { note ->
                        Text(
                            note,
                            style = MaterialTheme.typography.labelSmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                }
            }
        }

        // Tools (iOS: dashboard sheet buttons).  Scan runs on the BS
        // Controls (iOS ControlsView port): camera + rocket-log toggles are
        // relay-aware — on a BS link they wrap in the cmd-50 envelope
        // targeting the FOCUSED rocket with the desired state computed from
        // ITS telemetry (#390: the legacy broadcast toggle keyed off
        // whichever rocket was heard last).  Direct links send the bare
        // toggle, exactly like iOS.
        ControlsCard(session, telemetry, section)

        // radio (cmd 60, BS links only); servo test + sim talk to a rocket.
        Card(Modifier.fillMaxWidth()) {
            Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("Tools", style = MaterialTheme.typography.titleMedium)
                Row(Modifier.horizontalScroll(rememberScrollState()), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    if (!session.isBaseStation) {
                        // iOS canStartGroundTest (DashboardView.swift:2437) gates this
                        // button, and Android had no gate at all -- opening the screen
                        // sends cmd 24 immediately, and the FC only refuses it from
                        // INFLIGHT or MAG_CALIBRATION, so a rocket in DESCENT or LANDED
                        // would deflect its fins on a tap.  The FC's only failsafe for a
                        // stranded servo test is launch detection: there is no idle or
                        // link-loss timeout, and neither computer clears it on
                        // disconnect.
                        //
                        // iOS's third term, !groundTestActive, has no Android equivalent
                        // yet -- the Ground Test screen is not ported -- so it is
                        // vacuously satisfied rather than omitted by oversight.
                        // Servo Test and Ground Test move the fins: boards with
                        // fin servos only (AppFeatures.finControl).
                        if (features.finControl) {
                            com.tinkerbug.tinkerrocket.app.theme.TrCompactButton(
                                "Servo test", tr.servoTest, { onTool("servo") },
                                enabled = onPad && !simLaunched && !groundTestActive,
                            )
                        }
                        // #1084: cmds 15/16, direct links only — the base
                        // station has no dispatch for them, so on a relay link
                        // this would be a tap that goes nowhere (iOS hides it
                        // there for the same reason). Same three gates as iOS's
                        // canStartGroundTest.
                        if (features.finControl) {
                            com.tinkerbug.tinkerrocket.app.theme.TrCompactButton(
                                if (groundTestActive) "Stop test" else "Ground test",
                                if (groundTestActive) tr.statusWarn else tr.servoTest,
                                { session.setGroundTestActive(!groundTestActive) },
                                enabled = groundTestActive || (onPad && !simLaunched),
                            )
                        }
                        com.tinkerbug.tinkerrocket.app.theme.TrCompactButton(
                            "Mag cal", tr.myDevices, { onTool("magcal") })
                        // #1629: the six-face accelerometer calibration, beside
                        // the mag cal. Gated like its iOS Settings entry
                        // (AccelSixFace.canCalibrate): connected and powered.
                        // The screen says why it cannot run beyond that.
                        com.tinkerbug.tinkerrocket.app.theme.TrCompactButton(
                            "Accel cal", tr.myDevices, { onTool("accelcal") },
                            enabled = com.tinkerbug.tinkerrocket.session.AccelSixFace.canCalibrate(
                                connected, session.isBaseStation, telemetry.pwrPinOn,
                            ),
                        )
                        // #1059: the on-pad gyro + high-g calibration; since
                        // #1600 phase 5 the firmware's pad calibration (cmd 75,
                        // which adds the GNSS pad survey; cmd 21 for older
                        // firmware), shown as the gyro calibration: mag, accel,
                        // gyro, as iOS Settings lists them. Direct links only
                        // like the rest of this block — the base station has no
                        // dispatch for either.
                        com.tinkerbug.tinkerrocket.app.theme.TrCompactButton(
                            "Gyro cal", tr.myDevices, { onTool("sensorcal") })
                    }
                    // #1050: gated like the servo test beside it — a sim drives
                    // the fins and discards the real flight state, so it is the
                    // same hazard class and wants the same on-pad requirement.
                    // This chip carried no `enabled=` at all.
                    com.tinkerbug.tinkerrocket.app.theme.TrCompactButton(
                        "Simulate", tr.simulate, { onTool("sim") },
                        enabled = onPad && !simLaunched,
                    )
                    if (session.isBaseStation) {
                        com.tinkerbug.tinkerrocket.app.theme.TrCompactButton(
                            "Freq scan", tr.freqScan, { onTool("scan") })
                    }
                    if (container != null) {
                        com.tinkerbug.tinkerrocket.app.theme.TrCompactButton(
                            "Firmware", tr.camera, { onTool("ota") })
                    }
                }
                // Its banner is further up the page, out of sight from here.
                StartRefusedCaption(startRefusal)
            }
        }

        // #1096: link + write-rate diagnostics (iOS DataRatesView twin).  The
        // firmware emits rxk/wrk/frx/fdr every frame and both apps decode all
        // four, but Android rendered none of them.  fdr is the FC→OC frame-drop
        // counter: a nonzero, climbing value means the inter-board link is
        // losing sensor data mid-flight.  Collapsed by default so it never
        // crowds the primary cards; promoting fdr to a live "link degraded"
        // advisory is a follow-up (see #1096).
        LinkDiagnosticsCard(telemetry)

    }
}

/**
 * The card stack every rocket section shows, followed or not (iOS
 * RocketTelemetryCards, #1650): flight summary, signal, battery, rail power,
 * IMU, GNSS and, on a relay, the walk-to-rocket arrow.
 *
 * [directOrientationName], [directOrientationMode] and [directGnssReceiver]
 * are a direct link's config readbacks; a relay reads its own off the frame.
 * [rocketFix] is the latched fix for THIS rocket (relay links only).
 */
@Composable
internal fun RocketTelemetryCards(
    telemetry: TelemetryData,
    isBaseStation: Boolean,
    dataStatus: TelemetryData.DataStatus,
    bleRssi: Int?,
    directOrientationName: String = "",
    directOrientationMode: IMUOrientationMode = IMUOrientationMode.UNKNOWN,
    directGnssReceiver: String? = null,
    phoneLocation: PhoneLocationManager? = null,
    rocketFix: com.tinkerbug.tinkerrocket.session.LastValidRocketFix? = null,
    /** Whether the Rail Current card can show (AppFeatures.railCurrent). */
    showsRailCurrent: Boolean = true,
    /**
     * The base station's own network ID, for the Signal card's network-ID drop
     * line (0 = not read yet). iOS: RocketTelemetryCards.baseNetworkID.
     */
    baseNetworkId: Int = 0,
    /**
     * A direct link: the Signal card's GNSS bar opens the GNSS page.  Null on
     * a base-station link.  iOS: RocketTelemetryCards.gnssDetail.
     */
    onGnssOpen: (() -> Unit)? = null,
) {
    Column(Modifier.fillMaxWidth(), verticalArrangement = Arrangement.spacedBy(10.dp)) {
        // iOS section order (screenshots 2026-07-31): the summary sits right
        // after the banners on BS links but after Signal/Battery/IMU on
        // direct links — matched exactly, per link type.
        // #1047: a base station with no rocket caught still pushes a frame so
        // its own battery/logging/RSSI stay live, and the rocket half of it is
        // a zero-init struct — but nsat/palt/soc/vol are emitted
        // unconditionally, so the zeros arrive as readings. iOS has gated
        // these since the layout was written; Android had ported only
        // showStateBanner. Hidden, not zeroed: an absent card reads as "no
        // data yet", a 0.00 V row reads as a flat battery.
        val showValues = showValueViews(dataStatus)
        if (isBaseStation && showValues) FlightSummaryCard(telemetry)

        SignalCard(
            telemetry, bleRssi, isBaseStation,
            trackingHealthy = dataStatus == TelemetryData.DataStatus.LIVE,
            baseNetworkId = baseNetworkId,
            onGnssOpen = onGnssOpen,
        )
        // #1047: the base station's OWN battery is a true live reading and must
        // keep rendering — it is what says the BS is up. Only the rocket row is
        // fabricated, so the row goes, not the card.
        BatteryCard(
            telemetry,
            isBaseStation,
            showRocketRow = showRocketBatteryRow(dataStatus, isBaseStation),
        )
        // #850: rail currents belong with the live telemetry, not only on the
        // pre-power-on screen — a stalling servo is watched WHILE it runs.
        if (showsRailCurrent && (telemetry.camCurrent != null || telemetry.servoCurrent != null)) {
            RailPowerCard(telemetry)
        }
        // Orientation source is picked strictly by link type (iOS
        // RocketTelemetryCards): BS = relayed flags2 "imo", direct = the
        // imu_orient config readback.  No cross-fallback on either platform.
        if (showValues) ImuCard(
            telemetry, isBaseStation,
            orientationName = if (isBaseStation) telemetry.relayedOrientationName else directOrientationName,
            orientationMode = if (isBaseStation) telemetry.relayedOrientationMode else directOrientationMode,
        )

        if (!isBaseStation && showValues) FlightSummaryCard(telemetry)

        // The receiver the FC found rides the direct link's fc_identity; a BS
        // link does not relay it (iOS GPSView's receiver).
        if (showValues) GpsRow(telemetry, receiver = if (isBaseStation) null else directGnssReceiver)

        // Direction/distance to rocket (BS links only — the recovery walk).
        // Reads the LATCHED lastValidRocketFix, never per-frame lat/lon:
        // relay frames frequently arrive with lat/lon = nil (#140).
        if (phoneLocation != null && isBaseStation) {
            DirectionToRocketCard(
                phoneLocation = phoneLocation,
                fix = rocketFix,
                rocketAltM = (telemetry.gnssAlt ?: telemetry.pressureAlt)?.toDouble(),
            )
        }
    }
}

/**
 * Status flags, flight events and the sensor-health scorecard: the second
 * half of the shared card stack (iOS StatusFlagsView, FlightEventFlagsView,
 * HealthCardView), split off so the sim and ground-test banners keep their
 * place between the two halves on a device's own dashboard.
 */
@Composable
internal fun RocketStatusCards(
    telemetry: TelemetryData,
    isBaseStation: Boolean,
    dataStatus: TelemetryData.DataStatus,
    dataAgeMs: Long,
    /** Whether the rocket's board has a camera port (AppFeatures.camera). */
    showsCamera: Boolean = true,
) {
    Column(Modifier.fillMaxWidth(), verticalArrangement = Arrangement.spacedBy(10.dp)) {
        // Status card (iOS StatusFlagsView port): camera + logging badges,
        // active file, BS silence-close countdown.  Before the flag chips —
        // the iOS order (StatusFlagsView, then FlightEventFlagsView).
        StatusCard(telemetry, isBaseStation, showsCamera)

        // Flight event flags.  No LOG chip — the Status card above owns
        // logging (re-converged with iOS 2026-07-30).
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            FlagChip("LAUNCH", telemetry.launchFlag)
            FlagChip("BURNOUT", telemetry.burnoutFlag)
            FlagChip("APOGEE", telemetry.pastApogee)
            FlagChip("LANDED", telemetry.landedFlag)
        }

        // Sensor health scorecard (#303) — shown once the frame carries it.
        if (telemetry.hasSensorHealth) {
            // #1039: dim the whole card while the verdict is held, so a stale
            // scorecard does not sit at full strength beside live ones. iOS
            // applies the same opacity to HealthCardView.
            val healthHeld = dataStatus == TelemetryData.DataStatus.STALE
            Card(
                Modifier
                    .fillMaxWidth()
                    .alpha(if (healthHeld) ReadinessHold.HELD_OPACITY else 1f)
            ) {
                Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text("Sensor health", style = MaterialTheme.typography.titleMedium)
                    // Go/no-go banner (iOS HealthCardView port) — the rollup
                    // was in TelemetryData all along; only the verdict UI was
                    // missing here.  The banner carries the words; the dots
                    // below stay the glanceable per-sensor detail.
                    // #1039: hand the banner the staleness age so it stops
                    // asserting a verdict once the stream is no longer live.
                    // Non-null ONLY when stale — that presence is the hold
                    // condition, matching iOS's isHeld(staleAgeSec:).
                    ReadinessBanner(
                        telemetry.flightReadiness,
                        if (dataStatus == TelemetryData.DataStatus.STALE)
                            dataAgeMs / 1000.0 else null,
                    )
                    // #1070: WRAP, never scroll. Six core sensors + Storage +
                    // one per configured pyro channel is nine dots on a
                    // two-pyro flight, and the trailing ones sat off the right
                    // edge of a phone inside a scroll row that gave no hint it
                    // could scroll — while this row is what answers "why does
                    // the banner say Do not fly". iOS wrapped at six on the
                    // bench 2026-08-22 (HealthDotRow); same balanced split
                    // here, so nine dots read 5+4 rather than 6+3.
                    val healthRows = telemetry.sensorHealthRows
                    val lineCount = ((healthRows.size + HEALTH_DOTS_PER_LINE - 1) /
                        HEALTH_DOTS_PER_LINE).coerceAtLeast(1)
                    val perLine = ((healthRows.size + lineCount - 1) / lineCount).coerceAtLeast(1)
                    Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
                        healthRows.chunked(perLine).forEach { line ->
                            Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                                line.forEach { row -> HealthDot(row.name, row.state, row.detail) }
                            }
                        }
                    }
                    // The GNSS board's IMU, while its dot is amber or red: why,
                    // in one line under the dots ("gw"; without it, the
                    // colour's own line). iOS HealthCardView twin.
                    telemetry.gnssImuReasonLine?.let { line ->
                        val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
                        Text(
                            line,
                            color = if (telemetry.gnssImuHealth == TelemetryData.SensorHealth.BAD) tr.statusBad else tr.statusWarn,
                            style = MaterialTheme.typography.bodySmall,
                        )
                    }
                }
            }
        }
    }
}

/**
 * Direction arrow + distance/altitude to the rocket (iOS Signal-panel
 * arrow).  Arrow angle = bearing(phone→rocket) − phone heading, so the
 * arrow points where the operator should walk.  Waiting states say WHY
 * the arrow is hidden instead of showing nothing; a denied permission is
 * its own state with a Grant button (the plan's denied-state UI), and so
 * is an Approximate-only grant, which asks for precise (#1616).
 */
// `internal`, not `private`, so the module's Compose tests can drive the
// permission states directly (#624, #1616). Kotlin `internal` is visible to
// the test source set and to nothing outside the module.
@Composable
internal fun DirectionToRocketCard(
    phoneLocation: PhoneLocationManager,
    fix: com.tinkerbug.tinkerrocket.session.LastValidRocketFix?,
    rocketAltM: Double?,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val phoneFix by phoneLocation.location.collectAsState()
    val heading by phoneLocation.headingDeg.collectAsState()
    var permission by androidx.compose.runtime.remember {
        androidx.compose.runtime.mutableStateOf(phoneLocation.hasPermission())
    }
    var approximateOnly by androidx.compose.runtime.remember {
        androidx.compose.runtime.mutableStateOf(phoneLocation.hasApproximateOnly())
    }
    // #1616: FINE and COARSE go as one request, so this takes the multiple-
    // permission contract.  Its result is re-read from the manager rather
    // than from the map: an Approximate answer grants COARSE only, which
    // still leaves the arrow off but is not "no answer" either.
    val launcher = androidx.activity.compose.rememberLauncherForActivityResult(
        androidx.activity.result.contract.ActivityResultContracts.RequestMultiplePermissions(),
    ) {
        permission = phoneLocation.hasPermission()
        approximateOnly = phoneLocation.hasApproximateOnly()
        if (permission) phoneLocation.restartIfHeld()
    }

    Card(Modifier.fillMaxWidth()) {
        Column(
            Modifier.fillMaxWidth().padding(16.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            Text("Rocket bearing", style = MaterialTheme.typography.titleMedium)
            when {
                // #1616: Approximate is an answer, so it gets its own words;
                // the same request then offers the upgrade to precise.
                !permission && approximateOnly -> {
                    Text(
                        "Precise location is off. Approximate location can be " +
                            "~1 km out, too far to find the rocket.",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                    OutlinedButton(onClick = {
                        launcher.launch(PhoneLocationManager.PERMISSIONS)
                    }) { Text("Use precise location") }
                }
                !permission -> {
                    Text(
                        "Allow location to show direction and distance to the rocket.",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                    OutlinedButton(onClick = {
                        launcher.launch(PhoneLocationManager.PERMISSIONS)
                    }) { Text("Grant location") }
                }
                phoneFix == null -> Text(
                    "Getting phone location…",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                fix == null -> Text(
                    "Waiting for rocket GPS",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                else -> {
                    val p = phoneFix!!
                    val dist = com.tinkerbug.tinkerrocket.session.DriftCast.haversineM(
                        p.lat, p.lon, fix.latitude, fix.longitude,
                    )
                    val bear = com.tinkerbug.tinkerrocket.session.DriftCast.bearingDeg(
                        p.lat, p.lon, fix.latitude, fix.longitude,
                    )
                    val arrowAngle = com.tinkerbug.tinkerrocket.session.HeadingMath
                        .arrowAngleDeg(bear, heading).toFloat()
                    Text(
                        "➤",
                        style = MaterialTheme.typography.displayMedium,
                        color = tr.accent,
                        // Glyph points east (90°); rotate −90 to make it north-up.
                        modifier = Modifier.rotate(arrowAngle - 90f),
                    )
                    val units = com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem.current
                    val distText = UnitFormatter.distance(dist, units)
                    Text(
                        "$distText away",
                        style = MaterialTheme.typography.bodyMedium,
                    )
                    val phoneAlt = p.altMslM
                    if (phoneAlt != null && rocketAltM != null) {
                        val diff = rocketAltM - phoneAlt
                        Text(
                            UnitFormatter.altitude(kotlin.math.abs(diff), units) +
                                (if (diff >= 0) " up" else " down"),
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                }
            }
        }
    }
}

@Composable
private fun SyncStateLine(state: com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val (label, color) = when (state) {
        com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState.Idle -> return
        com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState.AwaitingSync ->
            "profile: reading rocket" to tr.statusWarn
        com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState.NoProfile ->
            "profile: none active" to MaterialTheme.colorScheme.onSurfaceVariant
        is com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState.NeedsRocket ->
            "rocket: none — choose one" to tr.statusWarn
        com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState.Syncing ->
            "profile: sending…" to MaterialTheme.colorScheme.onSurfaceVariant
        com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState.Synced ->
            "profile: matches rocket" to tr.statusOk
        // #915: informational, not a fault — the rocket kept what it had and
        // the profile was brought into line.  Stays a quiet line; the rocket
        // state banner is not recoloured for it.
        is com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState.Adopted ->
            "profile: updated from rocket" to MaterialTheme.colorScheme.onSurfaceVariant
        is com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState.Failed ->
            "profile: sync failed" to tr.statusBad
    }
    Text(label, style = MaterialTheme.typography.bodySmall, color = color)
}

/**
 * The one deliberately shared literal, not a token: iOS hardcodes this exact
 * hex as `FlightEventFlagsView.litGreen` (DashboardView.swift) so both
 * dashboards' lit flag chips read alike, and docs/design-language.md:58
 * settles it.  Retiring it is a paired iOS+Android change, never a unilateral
 * Android one.  Cited by symbol, not by line: the old ":1688" had drifted to
 * 2247, and a cross-reference nobody can follow is how the parity ledger came
 * to claim iOS was still missing these chips (#624).
 */
private val LIT_GREEN = Color(0xFF2E7D32)

@Composable
private fun FlagChip(label: String, on: Boolean) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Text(
        label,
        color = if (on) Color.White else MaterialTheme.colorScheme.onSurfaceVariant,
        style = MaterialTheme.typography.labelMedium,
        modifier = Modifier
            .background(
                if (on) LIT_GREEN else tr.statusIdle.copy(alpha = 0.2f),
                RoundedCornerShape(6.dp),
            )
            .padding(horizontal = 8.dp, vertical = 5.dp),
    )
}

/** #1070: iOS HealthDotRow.maxPerLine — keeps a line legible on the narrowest phone. */
private const val HEALTH_DOTS_PER_LINE = 6

/**
 * One dot of the health row. [detail] (the row's plain-language line, e.g. the
 * GNSS IMU's) becomes the merged node's TalkBack state; rows without one are
 * left exactly as they were. `internal` for the module's Compose tests.
 */
@Composable
internal fun HealthDot(name: String, state: TelemetryData.SensorHealth, detail: String? = null) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val color = when (state) {
        TelemetryData.SensorHealth.OK -> tr.statusOk
        TelemetryData.SensorHealth.DEGRADED -> tr.statusWarn
        TelemetryData.SensorHealth.BAD -> tr.statusBad
        else -> tr.statusIdle
    }
    val a11y = if (detail != null) {
        Modifier.semantics(mergeDescendants = true) { stateDescription = detail }
    } else {
        Modifier
    }
    Column(a11y, horizontalAlignment = Alignment.CenterHorizontally) {
        Text(
            "●",
            color = color,
            style = MaterialTheme.typography.titleMedium,
        )
        Text(name, style = MaterialTheme.typography.labelSmall)
    }
}

/**
 * The focused relayed rocket between the frames it spaces out on the ground
 * (DeviceSession.focusedPadPacing): calm, not a warning, because the rocket is
 * sending exactly as often as its region's airtime limit allows.  iOS
 * `PadPacingBanner`.
 */
@Composable
private fun PadPacingBanner(pacing: com.tinkerbug.tinkerrocket.session.DeviceSession.PadPacing) {
    val color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusPending
    Column(
        Modifier
            .fillMaxWidth()
            .background(color.copy(alpha = 0.12f), RoundedCornerShape(8.dp))
            .padding(horizontal = 16.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(2.dp),
    ) {
        Text(
            com.tinkerbug.tinkerrocket.session.LoraPadPacing.bannerTitle(pacing.gapMs),
            color = color,
            style = MaterialTheme.typography.titleMedium,
        )
        Text(
            com.tinkerbug.tinkerrocket.session.LoraPadPacing.bannerDetail(
                pacing.ageMs, pacing.gapMs, pacing.regionName,
            ),
            style = MaterialTheme.typography.bodySmall,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

/** While the base station runs a noise scan ("bscn"): calm, not a warning. Words: [BaseScanCopy]. */
@Composable
private fun BaseScanBanner(detail: String) {
    val color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusPending
    Column(
        Modifier
            .fillMaxWidth()
            .background(color.copy(alpha = 0.12f), RoundedCornerShape(8.dp))
            .padding(horizontal = 16.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(2.dp),
    ) {
        Text(
            BaseScanCopy.TITLE,
            color = color,
            style = MaterialTheme.typography.titleMedium,
        )
        Text(
            detail,
            style = MaterialTheme.typography.bodySmall,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

@Composable
private fun Banner(text: String, color: Color) {
    Text(
        text,
        color = color,
        style = MaterialTheme.typography.titleMedium,
        modifier = Modifier
            .fillMaxWidth()
            .background(color.copy(alpha = 0.12f), RoundedCornerShape(8.dp))
            .padding(horizontal = 16.dp, vertical = 10.dp),
    )
}

/**
 * #1096: iOS DataRatesView twin.  The FC emits four link/write diagnostics on
 * every telemetry frame — rxk (I2C RX kB/s), wrk (flash write kB/s), frx
 * (frames received) and fdr (FC→OC frames dropped).  Both apps decoded all
 * four and neither showed them; DataRatesView existed on iOS but was never
 * instantiated, and Android had no twin.  fdr is the one with flight meaning:
 * a nonzero, climbing count is the inter-board link losing sensor data during
 * boost.  Collapsed by default so it stays out of the way on the pad.
 */
@Composable
private fun LinkDiagnosticsCard(telemetry: TelemetryData) {
    var expanded by remember { mutableStateOf(false) }
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Row(
                Modifier.fillMaxWidth().clickable { expanded = !expanded },
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.SpaceBetween,
            ) {
                Text("Link diagnostics", style = MaterialTheme.typography.titleMedium)
                Icon(
                    if (expanded) Icons.Filled.ExpandLess else Icons.Filled.ExpandMore,
                    contentDescription = if (expanded) "Collapse" else "Expand",
                )
            }
            if (expanded) {
                Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(16.dp)) {
                    DiagStat("RX", telemetry.rxKbs?.let { String.format(Locale.ROOT, "%.1f kB/s", it) } ?: "N/A", Modifier.weight(1f))
                    DiagStat("Write", telemetry.wrKbs?.let { String.format(Locale.ROOT, "%.1f kB/s", it) } ?: "N/A", Modifier.weight(1f))
                }
                Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(16.dp)) {
                    DiagStat("Frames RX", telemetry.framesRx.toString(), Modifier.weight(1f))
                    DiagStat("Frames dropped", telemetry.framesDrop.toString(), Modifier.weight(1f))
                }
            }
        }
    }
}

@Composable
private fun DiagStat(label: String, value: String, modifier: Modifier = Modifier) {
    Column(modifier) {
        Text(label, style = MaterialTheme.typography.labelMedium)
        Text(value, style = MaterialTheme.typography.titleMedium)
    }
}

@Composable
private fun StatCard(
    label: String,
    value: String,
    modifier: Modifier = Modifier,
    big: Boolean = false,
) {
    Card(modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp)) {
            Text(label, style = MaterialTheme.typography.labelMedium)
            Text(
                value,
                style = if (big) MaterialTheme.typography.headlineMedium
                else MaterialTheme.typography.titleLarge,
            )
        }
    }
}

/**
 * iOS pyroTile twin.  Header: "CH n" + the badge ladder — FIRED beats the
 * continuity badge; CONT/NO CONT renders only while [revealed] (armed, or
 * the 5 s window after this tile's manual test); a TESTING spinner replaces
 * it while the cmd-35 round trip is pending.  [continuity] is the four-state
 * verdict (#828) — the caller resolves it with pyroContinuityOf, which folds
 * in the #297 live gate.  Below the header: the trigger text or
 * "Disabled".  Tap-to-configure stays iOS-only for now — Android edits pyro
 * config on the Settings screen.
 */
@Composable
private fun PyroTile(
    ch: Int,
    text: String,
    fired: Boolean,
    continuity: PyroContinuity,
    revealed: Boolean,
    testing: Boolean,
    showTestButton: Boolean,
    onTestContinuity: () -> Unit,
    modifier: Modifier = Modifier,
    /** #1650: a relay tile's tap opens the stand-back test fire (iOS relayMode onTest). */
    onTap: (() -> Unit)? = null,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val bold = androidx.compose.ui.text.font.FontWeight.Bold
    Column(
        modifier
            .clip(RoundedCornerShape(8.dp))
            .background(com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.cardSecondary)
            .clickable(enabled = onTap != null) { onTap?.invoke() }
            .padding(10.dp),
        verticalArrangement = Arrangement.spacedBy(6.dp),
    ) {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Text(
                "CH $ch",
                style = MaterialTheme.typography.bodyMedium.copy(fontWeight = bold),
                modifier = Modifier.weight(1f),
            )
            when {
                fired -> Text(
                    "FIRED",
                    color = Color.White,
                    style = MaterialTheme.typography.labelSmall.copy(fontWeight = bold),
                    modifier = Modifier
                        .background(tr.pyroFired, RoundedCornerShape(4.dp))
                        .padding(horizontal = 6.dp, vertical = 2.dp),
                )
                revealed && testing -> Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(4.dp),
                ) {
                    CircularProgressIndicator(Modifier.size(12.dp), strokeWidth = 1.5.dp)
                    Text(
                        "TESTING",
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                        style = MaterialTheme.typography.labelSmall.copy(fontWeight = bold),
                    )
                }
                revealed -> TrPyroContinuityBadge(state = continuity)
            }
        }
        Text(text, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
        if (showTestButton) {
            Text(
                "Test Continuity",
                color = tr.accent,
                style = MaterialTheme.typography.labelSmall,
                modifier = Modifier.clickable(onClick = onTestContinuity),
            )
        }
    }
}

/**
 * Voice-callout toggle (#643) — the iOS toolbar speaker icon.  Tap toggles;
 * long-press speaks the volume/voice check.  Colour is the readiness ladder
 * from DashboardView: gray = off, red = engine error, orange = enabled but
 * engine not initialised yet, green = ready.
 */
@OptIn(androidx.compose.foundation.ExperimentalFoundationApi::class)
// ── iOS→Android dashboard-section ports (design-language queue, 2026-07-30) ──

/** iOS StatusBadge: label + filled/hollow state dot. */
@Composable
private fun StatusBadge(label: String, active: Boolean) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Row(verticalAlignment = Alignment.CenterVertically) {
        Text(
            "●",
            color = if (active) tr.statusActive else tr.statusIdle,
            style = MaterialTheme.typography.bodyMedium,
        )
        Text(
            " $label",
            style = MaterialTheme.typography.bodyMedium,
            color = if (active) MaterialTheme.colorScheme.onSurface
            else MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

/**
 * iOS StatusFlagsView port: camera + logging badges, active file, and the BS
 * silence-close countdown with the same urgency colors (>60 s green,
 * 11..60 s amber, ≤10 s red — an imminent close is exactly what the operator
 * needs to catch mid-flight).  Logging uses [TelemetryData.rocketLoggingActive]
 * (LANDED-zeroed, #137) — the flag-chip row above used raw loggingActive,
 * which is why the LOG chip left when this card arrived.
 */
@Composable
private fun StatusCard(telemetry: TelemetryData, isBaseStation: Boolean, showsCamera: Boolean = true) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text("Status", style = MaterialTheme.typography.titleMedium)
            Row(horizontalArrangement = Arrangement.spacedBy(20.dp)) {
                if (showsCamera) StatusBadge("Camera", telemetry.cameraRecording)
                StatusBadge(
                    if (isBaseStation) "Rocket log" else "Logging",
                    telemetry.rocketLoggingActive,
                )
                if (isBaseStation) {
                    StatusBadge("Base stn log", telemetry.bsLoggingActive)
                }
            }
            if (telemetry.activeFile.isNotEmpty()) {
                Text(
                    "File: ${telemetry.activeFile}",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            val remaining = telemetry.bsLogSilenceRemainingS
            if (isBaseStation && telemetry.bsLoggingActive && remaining != null) {
                val color = when {
                    remaining > 60 -> tr.statusOk
                    remaining > 10 -> tr.statusWarn
                    else -> tr.statusBad
                }
                Text(
                    String.format(Locale.ROOT, "Auto-close in %d:%02d", remaining / 60, remaining % 60),
                    style = MaterialTheme.typography.bodySmall,
                    color = color,
                )
            }
        }
    }
}

/** iOS HealthCardView go/no-go banner: tinted row carrying the rollup verdict. */
@Composable
private fun ReadinessBanner(
    readiness: TelemetryData.FlightReadiness,
    staleAgeSec: Double? = null,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    // #1039: once the stream is not live the app stops asserting a verdict
    // altogether — grey, an hourglass-equivalent glyph, and words that say the
    // judgement is HELD rather than offering a stale one. The rule itself is
    // ReadinessHold in :core:protocol so it is testable and so both platforms
    // point at one definition.
    val held = ReadinessHold.isHeld(staleAgeSec)
    val color = if (held) tr.statusIdle else when (readiness) {
        TelemetryData.FlightReadiness.READY -> tr.statusOk
        TelemetryData.FlightReadiness.CAUTION -> tr.statusWarn
        TelemetryData.FlightReadiness.NOT_READY, TelemetryData.FlightReadiness.LANDED,
        TelemetryData.FlightReadiness.LANDED_SIM -> tr.statusBad
        TelemetryData.FlightReadiness.IN_FLIGHT -> tr.statusIdle
        TelemetryData.FlightReadiness.UNKNOWN -> tr.statusIdle
    }
    val glyph = if (held) "…" else when (readiness) {
        TelemetryData.FlightReadiness.READY -> "✓"
        TelemetryData.FlightReadiness.CAUTION -> "⚠"
        TelemetryData.FlightReadiness.NOT_READY, TelemetryData.FlightReadiness.LANDED,
        TelemetryData.FlightReadiness.LANDED_SIM -> "✕"
        TelemetryData.FlightReadiness.IN_FLIGHT -> "↑"
        TelemetryData.FlightReadiness.UNKNOWN -> "…"
    }
    Row(
        Modifier
            .fillMaxWidth()
            .background(color.copy(alpha = 0.12f), RoundedCornerShape(8.dp))
            .padding(horizontal = 12.dp, vertical = 8.dp),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Text(glyph, color = color, style = MaterialTheme.typography.titleMedium)
        Text(
            ReadinessHold.label(readiness, staleAgeSec),
            color = color,
            style = MaterialTheme.typography.titleSmall,
        )
    }
}

/**
 * iOS ControlsView port.  Relay-aware exactly like iOS: BS link + focused
 * rocket → cmd-50 envelope with the DESIRED state computed from that
 * rocket's telemetry; direct link → bare toggle.  BS logging (cmd 46) never
 * uplinks — it's the BS's own CSV (#390 decoupling).
 */
@Composable
internal fun ControlsCard(
    session: DeviceSession,
    telemetry: TelemetryData,
    /** #1650: the section this card sits in; its rocket is the target. */
    section: DashboardSection?,
    /** The base station's own SD log toggle; off in a relayed rocket's section. */
    showBaseStationLog: Boolean = session.isBaseStation,
) {
    // A relayed rocket names no board, so on a base station link the edition
    // decides (AppFeatures with a null board).
    val showsCamera = rememberFeatures(session).camera
    val focus by session.focusRocketId.collectAsState()
    // #1650: the section's own rocket — bare on a direct link, the cmd-50
    // envelope to ITS rocket id on a relay.  Without a section (a base
    // station still searching) the focus decides, as it always did, and
    // with no focus there is no rocket to command.
    val f = focus
    val send: ((ByteArray) -> Unit)? = section?.let { s -> { inner: ByteArray -> s.send(inner) } }
        ?: when {
            !session.isBaseStation -> { inner: ByteArray -> session.sendCommandFrame(inner) }
            f != null -> { inner: ByteArray ->
                session.sendCommandFrame(
                    com.tinkerbug.tinkerrocket.protocol.Commands.relayToRocket(f, inner),
                )
            }
            else -> null
        }
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text("Controls", style = MaterialTheme.typography.titleMedium)
            Row(
                Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                // Explicit desired state on every link, computed from this
                // rocket's own telemetry: a bare toggle inverts whenever the
                // app and the OC disagree about the current state (a "start"
                // tap stopping the camera — bench 2026-08-16).
                val cam = telemetry.cameraRecording
                // Boards with a camera port only (AppFeatures.camera).
                if (showsCamera) {
                    Button(
                        onClick = {
                            send?.invoke(
                                com.tinkerbug.tinkerrocket.protocol.Commands.cameraToggleWithState(!cam),
                            )
                        },
                        enabled = send != null,
                        modifier = Modifier.weight(1f),
                    ) { Text(if (cam) "Stop camera" else "Start camera") }
                }

                val log = telemetry.rocketLoggingActive
                Button(
                    onClick = {
                        send?.invoke(
                            com.tinkerbug.tinkerrocket.protocol.Commands.toggleLoggingWithState(!log),
                        )
                    },
                    enabled = send != null,
                    modifier = Modifier.weight(1f),
                    colors = androidx.compose.material3.ButtonDefaults.buttonColors(
                        containerColor = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.logging,
                    ),
                ) { Text(if (log) "Stop logging" else "Start logging") }
            }
            if (showBaseStationLog) {
                val bsLog = telemetry.bsLoggingActive
                Button(
                    onClick = {
                        session.sendCommandFrame(
                            com.tinkerbug.tinkerrocket.protocol.Commands.bsLogging(!bsLog),
                        )
                    },
                    modifier = Modifier.fillMaxWidth(),
                ) { Text(if (bsLog) "Stop base stn log" else "Start base stn log") }
            }
        }
    }
}

/**
 * Binary-unit byte formatting to match iOS `ByteCountFormatter` with
 * `countStyle = .binary` and `[.useMB, .useGB]`: MB to one fraction digit,
 * GB to two, trailing zeros trimmed ("305.2 MB", "1.42 GB", "1 GB").
 */
private fun fmtBytes(bytes: Long): String {
    val (value, unit, decimals) =
        if (bytes >= 1L shl 30) Triple(bytes / 1073741824.0, "GB", 2)
        else Triple(bytes / 1048576.0, "MB", 1)
    val text = String.format(Locale.ROOT, "%.${decimals}f", value)
        .trimEnd('0').trimEnd('.')
    return "$text $unit"
}

/**
 * iOS StorageBarView port: segmented used/reserved/free bar + legend.
 * Rocket variant (0xCC) carries flight count + the #315 auto-evict note;
 * BS variant (0xCD) names its backend.  Absent stats render nothing —
 * the frames arrive on the file-ops characteristic after connect.
 */
@Composable
internal fun StorageCard(
    isBaseStation: Boolean,
    rocket: com.tinkerbug.tinkerrocket.protocol.RocketStorageStats?,
    bs: com.tinkerbug.tinkerrocket.protocol.BaseStationStorageStats?,
) {
    val (title, subtitle, used, reserved, free, total, autoEvicted) = when {
        // #1083: admit the UNMOUNTED frame too. The firmware reports
        // total_bytes == 0 in exactly the state where the mounted bit is clear
        // (bsQueryStorage zeroes total and returns false on both mount-failure
        // paths, and its return value IS the mounted bit), so !mounted and
        // total == 0 always arrive together — and gating on total > 0 alone
        // skipped the card in precisely the state the warning below exists for.
        // The operator saw no card at all, read it as "stats not in yet", and
        // flew a session that logged nothing. A NAND failure that demotes to
        // SPIFFS is unaffected: SPIFFS mounts and reports a nonzero total.
        isBaseStation && bs != null && (bs.totalBytes > 0 || !bs.mounted) -> {
            // iOS backendName: 0 = internal flash, 2 = external NAND,
            // anything else = SD card.
            val backend = when (bs.backend) {
                0 -> "Internal flash"
                2 -> "External NAND"
                else -> "SD card"
            }
            StorageRow("Base Station Storage", backend, bs.usedBytes, bs.reservedBytes,
                bs.freeBytes, bs.totalBytes, false)
        }
        !isBaseStation && rocket != null && rocket.initialized -> {
            val n = rocket.flightCount
            StorageRow("Rocket Storage", "$n flight${if (n == 1) "" else "s"}",
                rocket.usedBytes, rocket.reservedBytes, rocket.freeBytes,
                rocket.totalBytes, rocket.autoEvicted)
        }
        else -> return
    }
    // iOS StorageSegmentBar palette (system orange/green + systemGray2) via
    // the nearest-value token roles, so dark theme tracks iOS too.
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val usedColor = tr.logging
    val reservedColor = tr.statusIdle
    val freeColor = tr.scan
    // The base station demotes to the ~2 MB internal SPIFFS partition for the
    // whole boot if any step of its NAND bring-up fails -- then keeps logging,
    // into 2 MB instead of 512.  Rendered as a plain backend name that read as
    // a statement of fact, and the only other clue was a small number
    // ("Free 0.4 MB") that looks like a full disk rather than the wrong disk.
    // Seen on the bench 2026-08-11 and reported from the field.  A reboot
    // usually clears it, which is worth saying out loud because the alternative
    // is deciding not to fly.
    //
    // #761: this is the firmware's BSS_FLAG_FALLBACK bit, and ONLY that bit.
    // `backend` says where logging ended up; only the firmware knows whether
    // somewhere better was expected and lost, and that is the thing worth
    // warning about.  Inferring it from `backend == 0` guesses at firmware
    // state from the app, and guesses wrong the moment a board ships where
    // internal flash is the intended backend.
    //
    // Consequence, deliberate: a base station on firmware older than #761 never
    // sets the bit, so it shows no warning even while demoted.  Update the base
    // station -- the app is not the place to paper over old firmware.
    val bsOnFallbackFlash = isBaseStation && bs != null && bs.totalBytes > 0 && bs.fallback
    // The BS sets flags bit 0 when its filesystem query succeeded.  It has been
    // decoded since the frame was added and never once read, so an unmounted
    // volume drew a normal-looking bar out of whatever total/used happened to be
    // in the frame -- numbers that mean nothing.  Nothing will be logged in this
    // state, which is worth more than a silent zero.
    val bsUnmounted = isBaseStation && bs != null && !bs.mounted
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                Text(title, style = MaterialTheme.typography.titleMedium)
                Text(
                    if (bsUnmounted) "Not mounted" else subtitle,
                    style = MaterialTheme.typography.bodySmall,
                    color = if (bsOnFallbackFlash || bsUnmounted) tr.orientWarn
                    else MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            if (bsUnmounted) {
                Text(
                    "Storage not mounted, so nothing is logged. " +
                        "Power-cycle the base station.",
                    style = MaterialTheme.typography.bodySmall,
                    color = tr.orientWarn,
                )
            } else if (bsOnFallbackFlash) {
                Text(
                    "External NAND not mounted. Logging to internal flash " +
                        "(~2 MB, not 512 MB). Power-cycle the base station before flying.",
                    style = MaterialTheme.typography.bodySmall,
                    color = tr.orientWarn,
                )
            }
            // #1083: an unmounted volume reports all zeros, so the capsule
            // renders empty and the legend reads "Free 0 B" — a precise
            // description of nothing. The card keeps its title, the "Not
            // mounted" subtitle and the warning above; the numbers go away.
            if (!bsUnmounted) {
                // Segment bar: used | reserved | free, weighted by bytes — the
                // iOS capsule with a hairline outline.
                Row(
                    Modifier
                        .fillMaxWidth()
                        .height(14.dp)
                        .clip(RoundedCornerShape(7.dp))
                        .border(0.5.dp, Color(0x66777777), RoundedCornerShape(7.dp)),
                ) {
                    val t = total.coerceAtLeast(1)
                    @Composable
                    fun seg(bytes: Long, color: Color) {
                        val w = bytes.toFloat() / t
                        if (w > 0f) {
                            Box(
                                Modifier
                                    .weight(w.coerceAtLeast(0.001f))
                                    .fillMaxHeight()
                                    .background(color),
                            )
                        }
                    }
                    seg(used, usedColor)
                    seg(reserved, reservedColor)
                    seg(free, freeColor)
                }
                // iOS legend: 10dp rounded swatch + "<label> <bytes>" caption.
                Row(horizontalArrangement = Arrangement.spacedBy(14.dp)) {
                    @Composable
                    fun legend(color: Color, label: String, bytes: Long) {
                        Row(
                            verticalAlignment = Alignment.CenterVertically,
                            horizontalArrangement = Arrangement.spacedBy(4.dp),
                        ) {
                            Box(Modifier.size(10.dp).background(color, RoundedCornerShape(2.dp)))
                            Text(
                                "$label ${fmtBytes(bytes)}",
                                style = MaterialTheme.typography.bodySmall,
                                color = MaterialTheme.colorScheme.onSurfaceVariant,
                            )
                        }
                    }
                    legend(usedColor, "Used", used)
                    if (reserved > 0) legend(reservedColor, "Reserved", reserved)
                    legend(freeColor, "Free", free)
                }
            }
            if (autoEvicted) {
                // #315 rolling buffer: surface that data rolled off at arm
                // time rather than being silently dropped.
                Text(
                    "↻ Auto-reclaimed oldest flight(s) this session",
                    style = MaterialTheme.typography.labelSmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }
}

private data class StorageRow(
    val title: String,
    val subtitle: String,
    val used: Long,
    val reserved: Long,
    val free: Long,
    val total: Long,
    val autoEvicted: Boolean,
)

/**
 * The pack is too high for this board (a 3S on the Beetle), so the out computer
 * refuses fire tests. The battery dot is red but does not say which way. One
 * quiet line, nothing when there is nothing to say, and never a recolour of the
 * state banner; statusBad, to match the battery it explains. Relayed
 * rockets too: health and voltage both ride LoRa, and a base station's own
 * frame has no health to be bad. iOS twin: `BatteryHighAdvisoryRow`.
 */
@Composable
internal fun BatteryHighAdvisory(telemetry: TelemetryData, modifier: Modifier = Modifier) {
    val text = telemetry.batteryHighAdvisoryText ?: return
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Row(
        modifier.fillMaxWidth().padding(vertical = 4.dp),
        horizontalArrangement = Arrangement.Center,
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(
            Icons.Filled.Warning,
            contentDescription = null,
            tint = tr.statusBad,
            modifier = Modifier.size(16.dp),
        )
        Text(
            "  $text",
            style = MaterialTheme.typography.labelMedium,
            color = tr.statusBad,
        )
    }
}

/**
 * #1082: iOS GnssAbsentBannerView twin — the flight computer's "GNSS absent,
 * flying degraded" verdict (sensor_health bit 22, #557).
 *
 * Deliberately its own banner in the caution colour rather than a recolour of
 * the state banner: sensor health owns that colour, and this is a statement
 * about what the FLIGHT can still do, not about the rocket's state. Wording is
 * kept identical to iOS so an operator reading either phone is told the same
 * thing — including the second half, which is the part that stops this reading
 * as "abort": apogee, deployment and landing detection are all unaffected.
 */
@Composable
private fun GnssAbsentBanner() {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Column(
        Modifier
            .fillMaxWidth()
            .background(tr.statusWarn.copy(alpha = 0.12f), RoundedCornerShape(10.dp))
            .padding(16.dp),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(6.dp),
    ) {
        Row(
            horizontalArrangement = Arrangement.spacedBy(8.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Icon(
                Icons.Filled.LocationOff,
                contentDescription = null,
                tint = tr.statusWarn,
            )
            Text(
                "NO GNSS \u2014 DEGRADED FLIGHT",
                color = tr.statusWarn,
                fontFamily = androidx.compose.ui.text.font.FontFamily.Monospace,
                style = MaterialTheme.typography.titleMedium,
            )
        }
        Text(
            "No position, landing prediction or guidance. " +
                "Apogee, deployment and landing detection still work.",
            style = MaterialTheme.typography.bodySmall,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
            textAlign = androidx.compose.ui.text.style.TextAlign.Center,
        )
    }
}

/**
 * The rocket did not start a test it was asked for.  In the place of that
 * test's banner, until the user closes it or asks for another test.  iOS twin:
 * StartRefusedBannerView.
 */
@Composable
internal fun StartRefusedBanner(refusal: StartRefusal, onClose: () -> Unit) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Row(
        Modifier
            .fillMaxWidth()
            .background(tr.statusWarn.copy(alpha = 0.12f), RoundedCornerShape(10.dp))
            .padding(start = 16.dp, end = 4.dp, top = 6.dp, bottom = 6.dp),
        horizontalArrangement = Arrangement.spacedBy(10.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(Icons.Filled.Warning, contentDescription = null, tint = tr.statusWarn)
        Text(refusal.text, Modifier.weight(1f), style = MaterialTheme.typography.bodyMedium)
        IconButton(onClick = onClose) {
            Icon(Icons.Filled.Close, "Close", tint = MaterialTheme.colorScheme.onSurfaceVariant)
        }
    }
}

/** The same at the controls that start a test; nothing without a [refusal]. */
@Composable
internal fun StartRefusedCaption(refusal: StartRefusal?) {
    if (refusal == null) return
    Text(
        refusal.text,
        style = MaterialTheme.typography.bodySmall,
        color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
    )
}

/**
 * iOS RocketStateView twin (#382 display-only mapping): the wire states
 * READY and PRELAUNCH both mean "on the pad" — READY is still waiting on
 * the OC/GNSS gates, PRELAUNCH means the gates are met.  The raw names read
 * backwards, so both render one "PRELAUNCH" label and a readiness badge
 * carries the real distinction.  Colors match iOS: acquiring orange, ready
 * green, INFLIGHT red, COMPLETE/MAG_CAL blue, else gray.  Wire strings,
 * CSV columns, and the announcer's raw-state logic are untouched.
 *
 * The second line is the FC boot report ("bs"/"bt"/"bd"): it exists because
 * the state label alone cannot tell a rail that is off from a flight computer
 * ten seconds into setup_fc() — both read INITIALIZATION off a zeroed
 * rocket_state.  It sits UNDER the label rather than replacing it, so the
 * state the rest of the dashboard is gated on stays where the operator
 * expects it.
 */
/** iOS `RocketStateView.displayLabel` (#382): READY renders as PRELAUNCH. */
internal fun stateDisplayLabel(state: String): String = if (state == "READY") "PRELAUNCH" else state

@Composable
internal fun RocketStateBanner(telemetry: TelemetryData, modifier: Modifier = Modifier) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val state = telemetry.state
    val color = when (state) {
        "READY" -> tr.statusScanning      // acquiring (orange)
        "PRELAUNCH" -> tr.statusConnected // fully ready (green)
        "INFLIGHT" -> tr.driftCast        // red
        "COMPLETE", "MAG_CAL" -> tr.savedFlights
        else -> tr.statusIdle
    }
    // The COLOR carries the acquiring-vs-ready distinction; the text badge
    // that used to sit under the label was removed 2026-07-31 on both
    // platforms ("EKF Ready" beside an amber EKF health dot read as a
    // contradiction — the sensor dots own live quality).
    val label = stateDisplayLabel(state)
    Column(
        modifier
            .fillMaxWidth()
            .background(color.copy(alpha = 0.1f), RoundedCornerShape(10.dp))
            .padding(16.dp),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(4.dp),
    ) {
        Text(
            label,
            color = color,
            fontSize = androidx.compose.ui.unit.TextUnit(
                36f, androidx.compose.ui.unit.TextUnitType.Sp),
            fontWeight = androidx.compose.ui.text.font.FontWeight.Bold,
        )
        val dwellS = rememberBootDwellSeconds(telemetry)
        telemetry.fcBootStatusLine(dwellS)?.let { line ->
            // A degraded step FINISHED and boot carried on, so nothing else
            // will ever mention it; amber is the caution rung.  Rescue mode
            // and "no flight loop" never "stall" (they stay put by design) but
            // are no healthier than a stalled boot.  Everything else is
            // secondary text — the state label owns the color.
            val warn = telemetry.fcRescue || telemetry.fcNoFlightLoop ||
                telemetry.fcBootStalled(dwellS) ||
                telemetry.fcBootDegradedSubsystems.isNotEmpty()
            Text(
                line,
                color = if (warn) tr.statusWarn else MaterialTheme.colorScheme.onSurfaceVariant,
                style = MaterialTheme.typography.bodySmall,
                textAlign = androidx.compose.ui.text.style.TextAlign.Center,
            )
        }
    }
}

/**
 * Whole seconds the app has been looking at the SAME boot report — the dwell
 * TelemetryData.fcBootStalled needs, because "bt" is stamped when a step
 * starts and then repeats unchanged, so it cannot say how long the FC has sat
 * there.  Any change to the report (step, "bt", degraded bits) is progress and
 * re-arms the clock, which also keeps a boot that begins on a long-open
 * dashboard from flashing an instant stall.
 */
@Composable
private fun rememberBootDwellSeconds(telemetry: TelemetryData): Int {
    if (!telemetry.fcBooting) return 0
    val report = Triple(telemetry.fcBootStepRaw, telemetry.fcBootElapsedMs, telemetry.fcBootDegraded)
    val seenAtMs = remember(report) { System.currentTimeMillis() }
    var nowMs by remember(report) { mutableStateOf(System.currentTimeMillis()) }
    LaunchedEffect(report) {
        // iOS leans on SwiftUI re-rendering at the ~2 Hz telemetry rate; a
        // Compose recomposition needs a state write, and a wedged boot is
        // precisely the case where no new frame changes anything.
        while (true) {
            delay(1_000)
            nowMs = System.currentTimeMillis()
        }
    }
    return ((nowMs - seenAtMs) / 1000L).toInt()
}

/**
 * iOS FlightSummaryView twin: Current/Max monospace table for altitude and
 * speed, plus the attitude row (Roll = body-Z azimuth, Pitch/Yaw = ZYX
 * Euler — display convention, see the CSV-attitude note) when the frame
 * carries a quaternion.  Units per the global setting (#160).
 */
@Composable
private fun FlightSummaryCard(telemetry: TelemetryData) {
    val units = com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem.current
    val mono = androidx.compose.ui.text.font.FontFamily.Monospace
    val caption = MaterialTheme.typography.bodySmall

    @Composable
    fun row(label: String, current: String, max: String) {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Text(label, style = caption, modifier = Modifier.width(70.dp))
            Text(
                current, style = caption.copy(fontFamily = mono),
                textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                modifier = Modifier.weight(1f),
            )
            Text(
                max, style = caption.copy(fontFamily = mono),
                textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                modifier = Modifier.weight(1f),
            )
        }
    }

    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            Row(Modifier.fillMaxWidth()) {
                Text("", modifier = Modifier.width(70.dp))
                Text(
                    "Current", style = caption,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                    textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                    modifier = Modifier.weight(1f),
                )
                Text(
                    "Max", style = caption,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                    textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                    modifier = Modifier.weight(1f),
                )
            }
            row(
                "Altitude",
                telemetry.pressureAlt?.let { UnitFormatter.altitude(it.toDouble(), units) } ?: "—",
                telemetry.maxAltM?.let { UnitFormatter.altitude(it.toDouble(), units) } ?: "—",
            )
            row(
                "Speed",
                telemetry.altitudeRate?.let { UnitFormatter.speed(it.toDouble(), units) } ?: "—",
                telemetry.maxSpeedMps?.let { UnitFormatter.speed(it.toDouble(), units) } ?: "—",
            )
            val roll = telemetry.roll
            val pitch = telemetry.pitch
            val yaw = telemetry.yaw
            Row(Modifier.fillMaxWidth()) {
                Text("", modifier = Modifier.width(70.dp))
                listOf("Roll", "Pitch", "Yaw").forEach {
                    Text(
                        it, style = caption,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                        textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                        modifier = Modifier.weight(1f),
                    )
                }
            }
            Row(Modifier.fillMaxWidth()) {
                Text("Attitude", style = caption, modifier = Modifier.width(70.dp))
                listOf(roll, pitch, yaw).forEach { v ->
                    Text(
                        // #1093: match iOS attitude precision (one decimal).
                        v?.let { String.format(Locale.ROOT, "%.1f°", it) } ?: "—",
                        style = caption.copy(fontFamily = mono),
                        textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                        modifier = Modifier.weight(1f),
                    )
                }
            }
        }
    }
}

/**
 * iOS SignalStrengthView twin: vertical bars for LoRa (BS links), GNSS
 * satellites, and BLE RSSI, value labels underneath.
 *
 * Fill fraction AND colour both come from [SignalQuality], which holds iOS's
 * exact bands.  Both were wrong here: the bars used invented scales ("rough
 * scaling ideas", per the comment this replaces) and a single hardcoded amber,
 * so the green/yellow/orange/red grading iOS shows was missing entirely.
 */
@Composable
private fun SignalCard(
    telemetry: TelemetryData,
    bleRssi: Int?,
    isBaseStation: Boolean,
    /** The base station is hearing its rocket live (iOS `trackingHealthy`). */
    trackingHealthy: Boolean,
    /** The base station's own network ID; 0 before its identity readback. */
    baseNetworkId: Int = 0,
    /** When set (a direct link), a tap on the GNSS bar opens the GNSS page. */
    onGnssOpen: (() -> Unit)? = null,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Card(Modifier.fillMaxWidth()) {
        Column(
            Modifier.fillMaxWidth().padding(16.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            Text("Signal", style = MaterialTheme.typography.titleMedium)
            Row(horizontalArrangement = Arrangement.spacedBy(28.dp)) {
                if (isBaseStation) {
                    val lora = telemetry.rssi
                    SignalBar(
                        fraction = SignalQuality.loraFill(lora),
                        quality = SignalQuality.forLoraRssi(lora),
                        value = loraValueText(lora, telemetry.hopChannel),
                        label = "LoRa",
                        minWidthText = loraMinWidthText(hopping = telemetry.hopChannel != null),
                    )
                }
                SignalBar(
                    fraction = SignalQuality.satFill(telemetry.numSats),
                    quality = SignalQuality.forSatCount(telemetry.numSats),
                    value = "${telemetry.numSats}",
                    label = "GNSS",
                    onClick = onGnssOpen,
                )
                SignalBar(
                    fraction = SignalQuality.bleFill(bleRssi),
                    quality = SignalQuality.forBleRssi(bleRssi),
                    value = bleRssi?.let { "$it" } ?: "——",
                    label = "BLE",
                )
            }

            // #1093: SNR is decoded ("snr") and relayed by the base station but
            // was rendered nowhere on Android — iOS shows it as a DataItem row.
            // A degrading link showed only a moving RSSI number with no SNR.
            if (isBaseStation) {
                telemetry.snr?.let { snr ->
                    Text(
                        "SNR ${String.format(Locale.ROOT, "%.1f", snr)} dB",
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }

            // LoRa drop counters (#838 item 4).  Both are recency-windowed by
            // the base station, so a non-zero value means it is happening NOW.
            // Android decoded "nidd" but rendered it nowhere and never decoded
            // "szd" at all, so on this dashboard both faults were silent — the
            // operator saw stale telemetry with no diagnostic, which is the
            // blackout these counters exist to end.
            if (isBaseStation) {
                // Another BS/rocket pair on its own network id at the same
                // site is normal traffic while the base station is tracking
                // its rocket, so that reads as information.  Drops while it
                // hears NO rocket are the fault the counter exists for — a
                // device on the wrong network ID — and escalate to a warning
                // (#1650, iOS SignalStrengthView). The words name the ID heard
                // ("nidh") and which device to move: NetworkCopy.dropLine.
                NetworkCopy.dropLine(
                    drops = telemetry.netidDrops,
                    heard = telemetry.netidHeard,
                    baseId = baseNetworkId,
                    appId = com.tinkerbug.tinkerrocket.app.theme.LocalAppNetworkId.current,
                    trackingHealthy = trackingHealthy,
                )?.let { (text, warn) ->
                    Text(
                        text,
                        style = MaterialTheme.typography.bodySmall,
                        color = if (warn) tr.statusWarn
                        else MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
                // No benign reading for this one: these are OUR rocket's
                // frames, unreadable because the two ends disagree about the
                // protocol.
                telemetry.sizeDrops?.takeIf { it > 0 }?.let { drops ->
                    Text(
                        "Protocol mismatch: $drops packets dropped. " +
                            "Flash the rocket and base station from the same build.",
                        style = MaterialTheme.typography.bodySmall,
                        // #1093: caution rung, matching iOS's orange + triangle
                        // rather than a hard red error for a protocol mismatch.
                        color = tr.statusWarn,
                    )
                }
            }
        }
    }
}

/**
 * #1093: the RSSI with the hop channel appended, as iOS does ("%.0f ch%d",
 * SignalStrengthView.loraValueText). Both fields ride the relay; the channel
 * says the pair is walking the hop schedule.
 */
internal fun loraValueText(rssi: Float?, hopChannel: Int?): String =
    rssi?.let { r ->
        hopChannel?.let { ch -> String.format(Locale.ROOT, "%.0f ch%d", r, ch) }
            ?: String.format(Locale.ROOT, "%.0f", r)
    } ?: "——"

/**
 * The narrowest the LoRa value may be drawn: a four-character RSSI ("-100")
 * and, while hopping, a two-digit channel. The channel changes with every hop
 * and crosses 9 to 10 all the time, and the card's row is centred, so each
 * extra digit shifted every bar sideways. Held to this width, neither a channel
 * going from 9 to 10 nor a reading going from -99 to -100 dBm moves anything.
 * Only a three-digit channel (past 99, at 125 kHz) heard at -100 dBm or below
 * is wider, and widens it. iOS twin: SignalStrengthView.loraMinWidthText.
 */
internal fun loraMinWidthText(hopping: Boolean): String = if (hopping) "-888 ch88" else "-888"

@Composable
internal fun SignalBar(
    fraction: Float,
    quality: SignalQuality,
    value: String,
    label: String,
    /**
     * When set, the value is never drawn narrower than this text would be, so a
     * value that gains a digit doesn't widen the column (and, the row being
     * centred, move the bars beside it).
     */
    minWidthText: String? = null,
    /**
     * When set, a tap opens a page with more (the GNSS bar on a direct link),
     * and a small chevron beside the label says so.  iOS:
     * ThermometerIndicator.opensDetail.
     */
    onClick: (() -> Unit)? = null,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val fill = when (quality) {
        SignalQuality.BEST -> tr.signalBest
        SignalQuality.GOOD -> tr.signalGood
        SignalQuality.FAIR -> tr.signalFair
        SignalQuality.WEAK -> tr.signalWeak
        SignalQuality.BAD -> tr.signalBad
        // iOS returns .gray for a missing reading; statusIdle is that same gray.
        SignalQuality.UNKNOWN -> tr.statusIdle
    }
    // iOS ThermometerIndicator strokes the track (systemGray4, 1.5 pt) and fills
    // nothing behind it, so the bar's full extent is always visible.  Android
    // drew the inverse — no stroke, and a half-alpha cardSecondary track fill —
    // but `Card` resolves to surfaceContainerHighest, which this theme maps to
    // cardSecondary, so that fill composited to EXACTLY the card colour (sampled
    // off the bench Pixel: track and card both #E5E5EA light / #2C2C2E dark).
    // The track was not faint, it was absent: a weak signal read as "no bar at
    // all" rather than "a short bar in a tall track", and an unread channel
    // (LoRa on a direct link) drew nothing whatsoever.  The stroke is the scale,
    // and the fill it replaces is gone — it was painting the card onto itself.
    //
    // No systemGray4 in the palette, and a raw hex in a screen is the thing the
    // token pass removed, so this is the theme's own outline role — systemGray
    // #8E8E93 in BOTH schemes (Theme.kt), so the polarity is right either way
    // without re-reading isSystemInDarkTheme() here — at 20%.  Over the card it
    // composites to #3F3F42 dark (measured on the bench Pixel) and ~#D4D4D9
    // light (computed) against iOS's #3A3A3C / #D1D1D6: a few steps either side,
    // imperceptible.  Being alpha over the card, it does track cardSecondary if
    // that ever moves — the opaque-token alternative would not.
    Column(
        modifier = if (onClick != null) {
            Modifier.clickable(onClickLabel = "Open the $label page", onClick = onClick)
        } else {
            Modifier
        },
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(4.dp),
    ) {
        Box(
            Modifier
                .height(120.dp)
                .width(36.dp)
                .border(
                    1.5.dp,
                    MaterialTheme.colorScheme.outline.copy(alpha = 0.2f),
                    RoundedCornerShape(20.dp),
                ),
            contentAlignment = Alignment.BottomCenter,
        ) {
            if (fraction > 0f) {
                Box(
                    Modifier
                        .padding(bottom = 6.dp)
                        .width(24.dp)
                        .height((10 + 100 * fraction).dp)
                        .background(fill, RoundedCornerShape(12.dp)),
                )
            }
        }
        // The value, over an invisible copy of minWidthText that holds the width.
        Box(contentAlignment = Alignment.Center) {
            if (minWidthText != null) {
                Text(
                    minWidthText,
                    style = MaterialTheme.typography.bodyLarge,
                    modifier = Modifier.alpha(0f).clearAndSetSemantics {},
                )
            }
            Text(value, style = MaterialTheme.typography.bodyLarge)
        }
        Text(
            if (onClick != null) "$label ›" else label,
            style = MaterialTheme.typography.bodySmall,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

/**
 * iOS BatteryView twin: Charge / Voltage / Current, one row per pack.
 *
 * The base-station row is not decoration.  On a BS link the operator is
 * holding the base station, and its own pack is the one that ends the session
 * when it dies — the rocket's is relayed from something on the pad.  The BS
 * sends bsoc/bvol/bcur in every telemetry frame and the decoder has always
 * parsed them; only the row was missing, so the numbers arrived and were
 * dropped on the floor (bench 2026-08-11: the console read
 * "[BATT] 4.18 V | 98% SoC | 456 mA" while the card showed one Rocket row).
 */
@Composable
private fun BatteryCard(
    telemetry: TelemetryData,
    isBaseStation: Boolean,
    // #1047: false while a base station is SYNCING with no rocket caught — the
    // rocket half of that frame is a zero-init struct, so its row would read
    // 0.0% / 0.00 V / 0 mA as if measured. Defaulted true so every other
    // caller and every preview is unchanged.
    showRocketRow: Boolean = true,
) {
    val caption = MaterialTheme.typography.bodySmall
    val mono = androidx.compose.ui.text.font.FontFamily.Monospace

    @Composable
    fun row(label: String, charge: String, voltage: String, current: String) {
        Row(Modifier.fillMaxWidth()) {
            Text(label, style = caption, modifier = Modifier.width(70.dp))
            listOf(charge, voltage, current).forEach {
                Text(
                    it, style = caption.copy(fontFamily = mono),
                    textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                    modifier = Modifier.weight(1f),
                )
            }
        }
    }

    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            Text("Battery", style = MaterialTheme.typography.titleMedium)
            Row(Modifier.fillMaxWidth()) {
                Text("", modifier = Modifier.width(70.dp))
                listOf("Charge", "Voltage", "Current").forEach {
                    Text(
                        it, style = caption,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                        textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                        modifier = Modifier.weight(1f),
                    )
                }
            }
            // #1047: dropped, not zeroed, while a base station is SYNCING with
            // no rocket caught — those three values are a zero-init struct, not
            // a flat pack. The Base Stn row below is a true reading and stays.
            if (showRocketRow) {
                row(
                    "Rocket",
                    telemetry.socDisplay,
                    telemetry.voltage?.let { String.format(Locale.ROOT, "%.2f V", it) } ?: "—",
                    telemetry.current?.let { String.format(Locale.ROOT, "%.0f mA", it) } ?: "—",
                )
            }
            // iOS DashboardView.swift:1294 gates the same row the same way.
            if (isBaseStation) {
                row(
                    "Base Stn",
                    telemetry.bsSocDisplay,
                    telemetry.bsVoltage?.let { String.format(Locale.ROOT, "%.2f V", it) } ?: "—",
                    telemetry.bsCurrent?.let { String.format(Locale.ROOT, "%.0f mA", it) } ?: "—",
                )
                // #714: the flight pack on the charger jack — one quiet line,
                // never a recoloured row (iOS draws the same string).
                telemetry.packDisplay?.let {
                    Text(
                        it,
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
        }
    }
}

/**
 * #850: camera / servo high-side-switch load currents.
 *
 * Its own card rather than a sub-row of Battery: these are LOAD rails, not the
 * pack, and the operator reads them for a different question — is the camera
 * actually drawing, is a servo stalling. Burying them under the battery rows
 * put them below the fold on the live rocket screen, which is where they matter.
 *
 * Rendered ONLY when the board reports them. A V7/V8 rocket, the mini, or any
 * pre-#850 firmware omits both JSON keys, and an absent key means "no monitor
 * fitted" — which must not appear as 0.00 A.
 *
 * One caveat the UI cannot fix: over a BASE-STATION relay the LoRa slow frame
 * cannot encode "absent", so a monitor-less rocket relays a literal 0 and this
 * shows 0.00 A. On a direct link the two stay distinct.
 *
 * iOS twin: DashboardView.swift RailPowerView.
 */
@Composable
private fun RailPowerCard(telemetry: TelemetryData) {
    val caption = MaterialTheme.typography.bodySmall
    val mono = androidx.compose.ui.text.font.FontFamily.Monospace
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            Text("Rail Current", style = MaterialTheme.typography.titleMedium)
            Row(Modifier.fillMaxWidth()) {
                Text("", modifier = Modifier.width(70.dp))
                listOf("Camera", "Servo").forEach {
                    Text(
                        it, style = caption,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                        textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                        modifier = Modifier.weight(1f),
                    )
                }
            }
            Row(Modifier.fillMaxWidth()) {
                Text("Load", style = caption, modifier = Modifier.width(70.dp))
                listOf(
                    railAmpsDisplay(telemetry.camCurrent),
                    railAmpsDisplay(telemetry.servoCurrent),
                ).forEach {
                    Text(
                        it, style = caption.copy(fontFamily = mono),
                        textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                        modifier = Modifier.weight(1f),
                    )
                }
            }
        }
    }
}

/**
 * iOS IMUView twin: Low-G / High-G / Gyro XYZ triplets.  High-G rides the
 * direct link only (not relayed over LoRa).  The nose annotation renders
 * whichever orientation source the caller picked — orange when the pad
 * auto-detect landed off-axis, the flyer's cue to check the mounting
 * before arming.  Acceleration rows convert to g in Imperial (iOS IMURow).
 */
@Composable
private fun ImuCard(
    telemetry: TelemetryData,
    isBaseStation: Boolean,
    orientationName: String,
    orientationMode: IMUOrientationMode,
) {
    val caption = MaterialTheme.typography.bodySmall
    val mono = androidx.compose.ui.text.font.FontFamily.Monospace
    val units = com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem.current

    @Composable
    fun triplet(
        label: String, unit: String, x: Float?, y: Float?, z: Float?, decimals: Int,
        acceleration: Boolean = false,
    ) {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Column(Modifier.width(70.dp)) {
                Text(label, style = caption)
                Text(
                    if (acceleration) UnitFormatter.accelerationUnit(units) else unit,
                    style = caption, color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            listOf(x, y, z).forEach { v ->
                Text(
                    v?.let {
                        val shown = if (acceleration) {
                            UnitFormatter.accelerationValue(it.toDouble(), units)
                        } else it.toDouble()
                        String.format(Locale.ROOT, "%.${decimals}f", shown)
                    } ?: "—",
                    style = caption.copy(fontFamily = mono),
                    textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                    modifier = Modifier.weight(1f),
                )
            }
        }
    }

    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
                Text("IMU", style = MaterialTheme.typography.titleMedium, modifier = Modifier.weight(1f))
                if (orientationName.isNotEmpty()) {
                    Text(
                        "nose: $orientationName (${orientationMode.label})",
                        style = caption,
                        color = if (orientationMode == IMUOrientationMode.AUTO_EXACT) {
                            com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.orientWarn
                        } else MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
            Row(Modifier.fillMaxWidth()) {
                Text("", modifier = Modifier.width(70.dp))
                listOf("X", "Y", "Z").forEach {
                    Text(
                        it, style = caption,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                        textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                        modifier = Modifier.weight(1f),
                    )
                }
            }
            triplet("Low-G", "m/s²", telemetry.lowGX, telemetry.lowGY, telemetry.lowGZ, 2, acceleration = true)
            if (!isBaseStation) {
                triplet("High-G", "m/s²", telemetry.highGX, telemetry.highGY, telemetry.highGZ, 1, acceleration = true)
            }
            triplet("Gyro", "°/s", telemetry.gyroX, telemetry.gyroY, telemetry.gyroZ, 1)
        }
    }
}

/**
 * iOS GPSView (compact) twin: lat, lon + sat count on one row, and under the
 * title the receiver the FC found, when it says (a V9 finds its receiver at
 * boot: this is how the pad sees which). Under the row, while the rocket says
 * what its receiver tracks before a fix ("gt"), that line. Internal for
 * GpsRowTest.
 */
@Composable
internal fun GpsRow(telemetry: TelemetryData, receiver: String? = null) {
    val mono = androidx.compose.ui.text.font.FontFamily.Monospace
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.fillMaxWidth().padding(16.dp)) {
            Row(
                Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Column {
                    Text("GPS", style = MaterialTheme.typography.titleMedium)
                    if (receiver != null) {
                        Text(
                            receiver,
                            style = MaterialTheme.typography.labelSmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                }
                Text(
                    // #1071: was `latitude ?: 0.0`, which printed the null island
                    // as a six-decimal fix. The formatter is in :core:protocol
                    // beside the iOS twin so both platforms answer identically.
                    telemetry.coordinatesDisplay,
                    style = MaterialTheme.typography.bodyMedium.copy(fontFamily = mono),
                    modifier = Modifier.weight(1f),
                    textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                )
                Text(
                    "${telemetry.numSats} sats",
                    style = MaterialTheme.typography.bodyMedium.copy(fontFamily = mono),
                )
            }
            // Before the first fix "0 sats" is the satellites in the fix, not
            // what the receiver hears: where the rocket says what it tracks
            // ("gt"), one line under the row says so. iOS GPSView twin.
            telemetry.gnssTrackingLine?.let { line ->
                Text(
                    line,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                    modifier = Modifier.padding(top = 6.dp),
                )
            }
        }
    }
}
