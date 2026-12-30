package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.sizeIn
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.ChevronRight
import androidx.compose.material.icons.filled.Close
import androidx.compose.material.icons.filled.LocationOff
import androidx.compose.material.icons.filled.Navigation
import androidx.compose.material.icons.filled.Stop
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.rotate
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.clearAndSetSemantics
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.semantics.stateDescription
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.tinkerbug.tinkerrocket.app.theme.LocalLinkDropped
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.app.theme.TrCard
import com.tinkerbug.tinkerrocket.app.theme.TrCompactButton
import com.tinkerbug.tinkerrocket.app.theme.TrPyroContinuityBadge
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.app.theme.greyedByDrop
import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.IMUOrientationMode
import com.tinkerbug.tinkerrocket.protocol.PyroCardPolicy
import com.tinkerbug.tinkerrocket.protocol.SignalQuality
import com.tinkerbug.tinkerrocket.protocol.TELEMETRY_STALE_THRESHOLD_MS
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.pyroContinuityOf
import com.tinkerbug.tinkerrocket.protocol.railAmpsDisplay
import com.tinkerbug.tinkerrocket.protocol.showStateBanner
import com.tinkerbug.tinkerrocket.protocol.showValueViews
import com.tinkerbug.tinkerrocket.session.AccelSixFace
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ArrowText
import com.tinkerbug.tinkerrocket.session.BoardFirmware
import com.tinkerbug.tinkerrocket.session.BoardPage
import com.tinkerbug.tinkerrocket.session.BoardText
import com.tinkerbug.tinkerrocket.session.DashboardCard
import com.tinkerbug.tinkerrocket.session.DashboardSection
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.DisplayPhase
import com.tinkerbug.tinkerrocket.session.FilesText
import com.tinkerbug.tinkerrocket.session.FirmwareStamp
import com.tinkerbug.tinkerrocket.session.FleetDashboard
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.HapticTap
import com.tinkerbug.tinkerrocket.session.HeadingMath
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.LastValidRocketFix
import com.tinkerbug.tinkerrocket.session.LoraDot
import com.tinkerbug.tinkerrocket.session.LoraPadPacing
import com.tinkerbug.tinkerrocket.session.LoraRegion
import com.tinkerbug.tinkerrocket.session.LostLink
import com.tinkerbug.tinkerrocket.session.NamedRow
import com.tinkerbug.tinkerrocket.session.DotDetail
import com.tinkerbug.tinkerrocket.session.FlightSeen
import com.tinkerbug.tinkerrocket.session.FlightWatch
import com.tinkerbug.tinkerrocket.session.PadNotes
import com.tinkerbug.tinkerrocket.session.PadVerdict
import com.tinkerbug.tinkerrocket.session.PinnedRow
import com.tinkerbug.tinkerrocket.session.PowerOffPrompt
import com.tinkerbug.tinkerrocket.session.PowerOffWatch
import com.tinkerbug.tinkerrocket.session.PowerOnText
import com.tinkerbug.tinkerrocket.session.PyroLadder
import com.tinkerbug.tinkerrocket.session.PyroReading
import com.tinkerbug.tinkerrocket.session.PyroRocket
import com.tinkerbug.tinkerrocket.session.PyroTestText
import com.tinkerbug.tinkerrocket.session.RelayOrder
import com.tinkerbug.tinkerrocket.session.RestoredFlight
import com.tinkerbug.tinkerrocket.session.Rocket
import com.tinkerbug.tinkerrocket.session.RocketFreshness
import com.tinkerbug.tinkerrocket.session.RocketPlateText
import com.tinkerbug.tinkerrocket.session.RadioLines
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.RocketRoster
import com.tinkerbug.tinkerrocket.session.SimBanner
import com.tinkerbug.tinkerrocket.session.StartRefusal
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import com.tinkerbug.tinkerrocket.session.foregroundStation
import com.tinkerbug.tinkerrocket.session.loraDot
import com.tinkerbug.tinkerrocket.session.lostOnChannelLine
import com.tinkerbug.tinkerrocket.session.pyroRocket
import com.tinkerbug.tinkerrocket.session.pyroSettings
import com.tinkerbug.tinkerrocket.session.scopedRockets
import com.tinkerbug.tinkerrocket.session.radioFrame
import com.tinkerbug.tinkerrocket.session.shownFreshness
import com.tinkerbug.tinkerrocket.session.shownStation
import java.util.Locale
import kotlinx.coroutines.delay

/**
 * The dashboard tab: a tool opened from it, or the rockets on this phone's
 * links ([FleetDashboardContent]) with the cards of the one on screen.
 */
@Composable
fun DashboardScreen(
    fleet: FleetManager<DeviceSession>,
    /** The active device: tools open on it. */
    device: FleetDevice<DeviceSession>,
    demo: Boolean = false,
    syncer: ActiveRocketSyncer? = null,
    phoneLocation: PhoneLocationManager? = null,
    profileStore: RocketProfileStore,
    container: AppContainer? = null,
    tool: String? = null,
    onTool: (String?) -> Unit = {},
    /** Open a page of the base station's own, from its line. */
    onBaseStation: (BoardPage) -> Unit = {},
    /** Open [tool] on another device: MainActivity makes it active first. */
    onToolFor: (tool: String, deviceId: String) -> Unit = { t, _ -> onTool(t) },
    /**
     * Open a checklist, from its "Checklist n/m" line, of a board heard on
     * [deviceId].  Not a tool: the host holds it by the board and its rocket,
     * and it outlives this device's link (DashboardToolHost.kt).
     */
    onChecklist: (list: com.tinkerbug.tinkerrocket.session.ChecklistId, deviceId: String) -> Unit = { _, _ -> },
    /** Open the settings of the device a line is about: MainActivity makes it active first. */
    onOpenSettings: (deviceId: String) -> Unit = {},
    /** Open the map on a device's rocket, in the same way. */
    onOpenMap: (deviceId: String) -> Unit = {},
) {
    val session = device.session
    // For the checklist lines: every link on this dashboard, as a line reads a
    // board through that board's own; the demo fleet's speak for none.
    val preflightLinks = rememberPreflightLinks(fleet, virtual = demo)
    val checklists = if (container != null) {
        DashboardChecklists(
            preflightLinks, container.preflightStore, profileStore, syncer, container.fleetScope, onChecklist,
        )
    } else {
        null
    }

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
        "servo" -> {
            if (syncer != null) {
                ServoTestScreen(
                    session, syncer, profileStore, onBack = { onTool(null) }, knownDevices = fleet.knownDevices,
                )
            }
            return
        }
        "sim" -> { SimulationScreen(session, onBack = { onTool(null) }); return }
        "scan" -> { FreqScanScreen(session, onBack = { onTool(null) }); return }
        "magcal" -> { MagCalScreen(session, device.deviceId, syncer, onBack = { onTool(null) }); return }
        // The GNSS page, from the Signal card's GNSS bar on a direct link.
        "gnss" -> { GnssScreen(session, container?.ionosphere, onBack = { onTool(null) }); return }
        "sensorcal" -> {
            SensorCalScreen(session, syncer, container?.ionosphere, onBack = { onTool(null) })
            return
        }
        // #1629: the offset is stored on the board, not in the app; the
        // syncer only hands a saved high-g bias to its saved sensor cal.
        "accelcal" -> { AccelCalScreen(session, device.deviceId, syncer, onBack = { onTool(null) }); return }
        "details" -> {
            RocketDetailsScreen(fleet, device, onBack = { onTool(null) }) {
                val identity by session.identity.collectAsState()
                BoardHeader(
                    session, rememberRocketOfBoard(profileStore, identity.unitId), syncer, fleet.knownDevices, demo,
                    onOpenRocket = { onTool("rockets") },
                )
            }
            return
        }
        // docs/plans/rockets-and-devices.md: the Rockets screens, from the
        // header's rocket line; for a connected board its picker comes first.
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
    // What they show and fire is the rocket that was on this link when they were
    // opened.
    pyroChannelOf(tool)?.let { ch ->
        val rocket = remember(session) { fleet.pyroRocket(session, profileStore, syncer, System.currentTimeMillis()) }
        PyroChannelInfoScreen(session, rocket, ch, onBack = { onTool(null) })
        return
    }
    if (tool == PYRO_TEST_TOOL) {
        val rocket = remember(session) { fleet.pyroRocket(session, profileStore, syncer, System.currentTimeMillis()) }
        PyroTestPicker(session, rocket, onBack = { onTool(null) })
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

    val voiceOn = container?.announcer?.enabled?.collectAsState()?.value ?: false
    FleetDashboardContent(
        fleet = fleet,
        rockets = profileStore,
        activeDevice = device,
        phoneLocation = phoneLocation,
        owner = LocalFleetOwner.current.takeUnless { demo },
        voiceOn = voiceOn,
        checklists = checklists,
        syncer = syncer,
        onBaseStation = onBaseStation,
        deviceContent = { d, section ->
            DeviceDashboardContent(
                fleet = fleet,
                device = d,
                section = section,
                demo = demo,
                syncer = syncer,
                phoneLocation = phoneLocation,
                profileStore = profileStore,
                checklists = checklists,
                canUpdateFirmware = container != null,
                onTool = { t -> if (t == null) onTool(null) else onToolFor(t, d.deviceId) },
                onOpenSettings = { onOpenSettings(d.deviceId) },
                onOpenMap = { onOpenMap(d.deviceId) },
            )
        },
    )
}

/**
 * The cards of one rocket, in the order of the part of the flight it is in
 * ([DashboardCard.order]): on its own link, or through the base station that
 * follows it (iOS `ConnectedDashboardView`).  It neither scrolls nor pads
 * itself.
 *
 * [section] is the rocket, and where the Recording card's commands go; null for
 * a base station that has yet to hear the one it follows.
 *
 * Of a board whose link has dropped these are its last values, and nothing can
 * be sent ([LocalLinkDropped]).
 */
@Composable
private fun DeviceDashboardContent(
    fleet: FleetManager<DeviceSession>,
    device: FleetDevice<DeviceSession>,
    section: DashboardSection?,
    demo: Boolean,
    syncer: ActiveRocketSyncer?,
    phoneLocation: PhoneLocationManager?,
    profileStore: RocketProfileStore,
    checklists: DashboardChecklists?,
    canUpdateFirmware: Boolean,
    onTool: (String?) -> Unit,
    onOpenSettings: () -> Unit,
    onOpenMap: () -> Unit,
) {
    val lost = fleet.lostLinks.collectAsState().value.firstOrNull { it.device.session === device.session }
    CompositionLocalProvider(LocalLinkDropped provides (lost != null)) {
        DeviceCards(
            fleet, device, section, lost, demo, syncer, phoneLocation, profileStore, checklists, canUpdateFirmware,
            onTool, onOpenSettings, onOpenMap,
        )
    }
}

@Composable
private fun DeviceCards(
    fleet: FleetManager<DeviceSession>,
    device: FleetDevice<DeviceSession>,
    section: DashboardSection?,
    lost: LostLink<DeviceSession>?,
    demo: Boolean,
    syncer: ActiveRocketSyncer?,
    phoneLocation: PhoneLocationManager?,
    profileStore: RocketProfileStore,
    checklists: DashboardChecklists?,
    canUpdateFirmware: Boolean,
    onTool: (String?) -> Unit,
    onOpenSettings: () -> Unit,
    onOpenMap: () -> Unit,
) {
    val session = device.session
    val relayed = session.isBaseStation
    val telemetry by session.telemetry.collectAsState()
    val hasTelemetry by session.hasReceivedTelemetry.collectAsState()
    val gone = lost != null
    if (!relayed && gone && session.lastTelemetryAtMs == null) return // It had yet to say anything.
    if (!relayed && !gone && !hasTelemetry) return WaitingForTelemetry()

    val identity by session.identity.collectAsState()
    val dataStatus by session.effectiveDataStatus.collectAsState()
    // A followed rocket that spaces its frames out on the ground (an hourly
    // airtime limit, LoraPadPacing) is NOT stale between them.  Display only:
    // the pyro rows keep the strict [dataStatus] (3 s rule).
    val padPacing by session.focusedPadPacing.collectAsState()
    val shownStatus = if (padPacing != null) TelemetryData.DataStatus.LIVE else dataStatus
    val pacing = padPacing?.let {
        "${LoraPadPacing.bannerTitle(it.gapMs)}. ${LoraPadPacing.bannerDetail(it.ageMs, it.gapMs, it.regionName)}"
    }
    val features = rememberFeatures(session)
    // Ages, and the held verdict: a link that has gone quiet sends nothing.
    val nowMs = rememberNowMs()

    val focus by session.focusRocketId.collectAsState()
    val fixes by fleet.lastValidRocketFixes.collectAsState()
    val linkFix by session.lastValidRocketFix.collectAsState()
    // #1042: never that of another rocket than the followed one.
    val fix = section?.subject?.key?.let(fixes::get) ?: linkFix?.takeIf { !relayed || it.rocketId == focus }
    val rssi by session.connectedRssi.collectAsState()

    // With a base station connected the radio and the way to the rocket are in
    // it on its own link too (user, 2026-12-28): they are what is left of it once
    // the phone is out of Bluetooth range.
    // The LoRa bar and dot are about this one's radio.
    val station = if (relayed) device.takeUnless { gone } else fleet.foregroundStation()
    val radioConfig by session.rocketConfig.collectAsState()

    @Composable
    fun Signal(saysTheWay: Boolean = true) = SignalCard(
        telemetry,
        // Of a base station whose link dropped the last value, as the rest.
        radio = if (relayed && gone) telemetry else station?.let { section?.subject?.radioFrame(it, nowMs) },
        rssi, relayed,
        trackingHealthy = shownStatus == TelemetryData.DataStatus.LIVE,
        baseNetworkId = identity.networkId.takeIf { identity.unitId.isNotEmpty() },
        canPickChannel = relayed && session.hearsOthersOnChannel() && RadioLines.canPickChannel(
            radioConfig?.loraHopDisabled, radioConfig?.loraRegion, radioConfig?.loraBwKHz,
            inFlight = session.hearsRocketInFlight(),
        ),
        // A direct link: the GNSS bar opens the GNSS page.  A base station
        // relays no 0xD0 frame, so its bar opens nothing.
        onGnssOpen = if (relayed) null else ({ onTool("gnss") }),
        showsRadio = relayed || station != null,
        phoneLocation = phoneLocation.takeIf { relayed || station != null },
        // Reads the LATCHED fix, never per-frame lat/lon: relay frames
        // frequently arrive without them (#140).
        rocketFix = fix,
        isLost = gone,
        saysTheWay = saysTheWay,
        nowMs = nowMs,
        oldAfterMs = LoraPadPacing.staleAfterMs(section?.subject?.padGapMs ?: 0),
    )

    @Composable
    fun Tools(phase: DisplayPhase?) = ToolsCard(
        session, telemetry, features, phase, inRocket = rememberRocketOfBoard(profileStore, identity.unitId) != null,
        canUpdateFirmware, onTool,
    )

    // A base station that has yet to hear the rocket it follows.  See
    // showStateBanner for both meanings of SYNCING.
    if ((relayed && section == null) || !showStateBanner(shownStatus, relayed)) {
        if (!gone) BaseScanCopy.detail(telemetry.bsScanS)?.let { BaseScanBanner(it) }
            ?: SearchingBanner(radioConfig?.loraRegion)
        Signal()
        // #1047: the base station's own battery is a true live reading; the
        // rocket half of the frame is a zero-init struct, so its row goes.
        BatteryCard(rocket = null, session)
        RecordingCard(session, telemetry, section)
        Tools(null)
        return
    }

    val phase = if (lost?.poweringOff == true) DisplayPhase.POWER_OFF_SENT else DisplayPhase.of(telemetry, relayed)
    // The board's hardware ID: a relayed one's from My Devices, "" while that
    // has none for sure.
    val followed = if (relayed) rememberFollowedBoard(session, fleet.knownDevices) else null
    val unitId = if (relayed) followed?.unitID.orEmpty() else identity.unitId
    val family = if (relayed) followed?.boardFamily else session.boardFamily
    val rocket = rememberRocketOfBoard(profileStore, unitId)
    // Collected so that the verdict follows them.
    rememberSettingsOfBoard(profileStore, unitId)
    val syncState = if (relayed || gone || syncer == null) null
    else rememberSyncState(syncer, session, fleet.knownDevices)
    val freshness = section?.subject?.shownFreshness(nowMs) ?: RocketFreshness.Live
    val pyroSettings = profileStore.pyroSettings(unitId, telemetry, syncState)
    // Which firmware each computer runs is only known on the board's own link.
    val firmware = if (relayed) null else BoardFirmware.of(
        held = syncer?.settingsHold?.invoke(session) == true,
        runningOc = identity.firmwareVersion, runningFc = identity.fcFirmwareVersion,
    )
    val known = PadVerdict.Known(
        pyroSettings,
        sharesId = section?.subject?.let { FleetDashboard.sharesId(it, nowMs) } == true,
        firmware = firmware,
        magCalibrated = rememberMagCalibrated(profileStore, unitId, session, syncer, relayed || gone),
        steers = features.finControl,
        family = family,
    )
    val verdict = PadVerdict.of(telemetry, relayed, freshness.staleAgeSec(nowMs), known)
    val showValues = showValueViews(shownStatus)
    // The values fade with their age.
    val faded = Modifier.alpha(
        minOf(if (shownStatus == TelemetryData.DataStatus.STALE) 0.5f else 1f, freshness.cardOpacity),
    )
    val order = DashboardCard.order(phase)
    val flights by fleet.flightsSeen.collectAsState()
    val seen = FlightWatch.of(section?.subject?.key, flights)?.value
    val phone = phoneLocation?.takeIf { relayed || gone }?.location?.collectAsState()?.value
    val away = fix?.let { f -> phone?.let { PinnedRow.Away.between(it.lat to it.lon, f) } }

    @Composable
    fun Header() = BoardHeader(session, rocket, syncer, fleet.knownDevices, demo, onOpenRocket = { onTool("rockets") })

    if (phase != DisplayPhase.POWER_OFF_SENT) {
        AttentionBanners(session, telemetry, phase, features)
        // The board is in no rocket: what to do about it comes before the rest.
        if (!relayed && phase != DisplayPhase.OFF && identity.unitId.isNotEmpty() && rocket == null) Header()
        // #1082: the flight computer's "GNSS absent, flying degraded" verdict
        // (sensor_health bit 22, #557).  It is NOT the GNSS fix dot: that one
        // looks the same while the filter still waits for a fix, "wait longer"
        // rather than "this flight has no position".
        if (phase != DisplayPhase.OFF && showValues && telemetry.gnssAbsentMode) {
            GnssAbsentBanner(telemetry.noGnssReason)
        }
        AttentionCard(
            attentionNotes(
                fleet, session, section, telemetry, family, phase, verdict, firmware, nowMs,
                // Readiness says it on the pad.
                pacing = pacing.takeIf { DashboardCard.READINESS !in order },
                onOpenSettings = onOpenSettings,
            ),
        )
    }

    for (card in order) key(card) {
        when (card) {
            DashboardCard.ROCKET -> Header()
            DashboardCard.READINESS -> ReadinessCard(
                telemetry, verdict, faded, relayed = relayed, known = known,
                lora = station?.let { section?.subject?.loraDot(it, nowMs) ?: LoraDot.NotIdentified },
                showsDots = showValues,
                pacing = pacing,
                checklist = { checklists?.Line(BoardLink(device)) },
                settings = {
                    SettingsLine(
                        session, profileStore, fleet.knownDevices, unitId, rocket, syncState, features,
                        onOpenRocket = { onTool("rockets") },
                    )
                },
            )
            DashboardCard.FLIGHT -> FlightCard(telemetry, faded, isLast = gone, seen, nowMs)
            DashboardCard.RECOVERY -> if (fix != null) RecoveryCard(fix, away, nowMs, onOpenMap = onOpenMap)
            DashboardCard.SIGNAL -> Signal(saysTheWay = away == null || DashboardCard.RECOVERY !in order)
            DashboardCard.PYRO -> {
                // One of the five state lines of docs/glossary.md, whatever the phase.
                val ladder = PyroLadder.of(
                    telemetry, relayed, freshness, nowMs,
                    powerOffSent = phase == DisplayPhase.POWER_OFF_SENT,
                    poweringOn = session.poweringOn.collectAsState().value, linkDown = gone,
                )
                if (phase == DisplayPhase.POWER_OFF_SENT) {
                    PyroNotKnownCard(ladder)
                } else {
                    PyroCard(
                        session, rememberPyroRocket(fleet, session, profileStore, syncer), telemetry, dataStatus, phase,
                        profileStore, fleet.knownDevices, inRocket = rocket != null,
                        ladder = ladder, syncer = syncer, onTool = onTool,
                        onChannel = LocalPyroChannelPage.current?.let { page ->
                            { ch ->
                                // The page is synced over this link.
                                fleet.setActiveDevice(device.deviceId)
                                page.open(ch, identity.unitId)
                            }
                        },
                    )
                }
            }
            DashboardCard.POSITION -> if (showValues) {
                PositionCard(telemetry, fix, receiver = if (relayed) null else identity.fcGnss, faded, nowMs)
            }
            DashboardCard.BATTERY -> {
                BatteryCard(telemetry, if (relayed) session else station?.session, faded)
                // #850: rail currents belong with the live telemetry: a
                // stalling servo is watched WHILE it runs.
                if (features.railCurrent && (telemetry.camCurrent != null || telemetry.servoCurrent != null)) {
                    RailPowerCard(telemetry, faded)
                }
            }
            DashboardCard.RECORDING -> RecordingCard(session, telemetry, section)
            DashboardCard.SUMMARY -> if (showValues) FlightSummaryCard(telemetry, faded, seen = seen, nowMs = nowMs)
            DashboardCard.TOOLS -> Tools(phase)
            DashboardCard.POWER -> if (!relayed) {
                PowerButton(session, telemetry, phase, freshness.staleAgeSec(nowMs), nowMs) {
                    // What its row calls it, where there is room for one name.
                    NamedRow.of(
                        fleet.scopedRockets(), fleet.shownStation(), fleet.knownDevices.devices.value, profileStore,
                        syncer, fixes, phone = null, nowMs,
                    ).firstOrNull { it.rocket.direct?.session === session }?.shortName ?: session.displayName
                }
            }
            DashboardCard.DETAILS -> DetailsRow { onTool("details") }
        }
    }
}

/**
 * #377: a new link's zeroed telemetry reads "off", and cmd 8 is a blind toggle:
 * one tap on "Power on" cut the power of a rocket that was already on.  Nothing
 * is offered until the first frame says which it is; a rocket that is off sends
 * them too, so that takes about a second.
 */
@Composable
private fun WaitingForTelemetry() = Column(
    Modifier.fillMaxWidth().padding(vertical = 24.dp),
    horizontalAlignment = Alignment.CenterHorizontally,
    verticalArrangement = Arrangement.spacedBy(12.dp),
) {
    CircularProgressIndicator()
    Text("Waiting for telemetry…", style = MaterialTheme.typography.titleMedium)
    Text(
        "Power state unknown until telemetry arrives.",
        style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant,
    )
}

/** While a base station hears no rocket.  [region] is its LoRa region ("lrg"), null while not reported. */
@Composable
private fun SearchingBanner(region: Int?) = RadioLines.waiting(region).let { (title, detail) -> CalmBanner(title, detail) }

/** What is running, or was refused, before the cards. */
@Composable
private fun AttentionBanners(
    session: DeviceSession,
    telemetry: TelemetryData,
    phase: DisplayPhase,
    features: AppFeatures,
) {
    val vibrate = rememberHaptics()
    val simLaunched by session.simLaunched.collectAsState()
    val groundTestActive by session.groundTestActive.collectAsState()
    val startRefusal by session.startRefusal.collectAsState()
    val relayOrders by session.relayOrders.collectAsState()

    // A base station scanning for noise hears no rocket until the scan ends.
    if (session.isBaseStation) BaseScanCopy.detail(telemetry.bsScanS)?.let { BaseScanBanner(it) }

    // Store edition (AppEdition.kt): it supports the Beetle only.  Anything
    // else still connects and shows its telemetry, but its board-specific
    // screens are hidden, so say why.
    if (!features.boardSupported) {
        WarningCard(
            "Flight computer not supported",
            "This app supports the Beetle only. Settings and tools for this flight computer are hidden.",
        )
    }
    // It decides whether anyone may go near the rocket, so before the rest.
    RestoredFlight.cardText(telemetry, relayed = session.isBaseStation)?.let {
        val answer by session.restoredFlightAnswer.collectAsState()
        RestoredFlightCard(it, answer) { vibrate(HapticTap.END_RESTORED_FLIGHT); session.endRestoredFlight() }
    }
    // #1061: the rocket's REPORTED sim bit OR the local launch latch.  The
    // latch alone dies on a BLE reconnect (a new DeviceSession per reconnect),
    // which would make the Stop control vanish mid-sim; telemetry keeps the
    // banner up as long as the sim actually runs.  Same rule as iOS (#393).
    val simOrder = relayOrders[RelayOrder.Kind.SIMULATION]
    if (SimBanner.isShown(phase, simLaunched, telemetry)) {
        SimModeBanner(
            SimBanner.isFinished(telemetry), simOrder,
            onStop = { vibrate(HapticTap.SIM_STOP); session.stopSimulation() },
        )
    } else {
        // Through a base station: the rocket did not take the start.
        simOrder?.line?.let { StartRefusedBanner(it.text) { session.forgetRelayOrder(RelayOrder.Kind.SIMULATION) } }
    }
    // #1084: Ground Test runs the FC's closed-loop bench mix and has NO idle
    // or link-loss timeout — its only failsafe is launch detection — so the
    // banner carrying Stop is part of the feature, not decoration.
    if (groundTestActive) {
        WarningCard("GROUND TEST", "Fins move with live sensors. Keep clear.", "Stop test") {
            vibrate(HapticTap.GROUND_TEST)
            session.setGroundTestActive(false)
        }
    }
    startRefusal?.let { StartRefusedBanner(it.text, onClose = session::clearStartRefusal) }
}

/**
 * A simulated flight, said so that nobody takes it for a real one: the
 * iPhone's size, before every card, and the one control that ends it (#2157
 * T07-S2).  [finished]: it has landed, and Stop is what makes the rocket ready
 * again.  [order]: a start or a stop through a base station, not seen done yet.
 */
@Composable
internal fun SimModeBanner(finished: Boolean, order: RelayOrder.Open?, onStop: () -> Unit) {
    val warn = TrTheme.colors.statusWarn
    Row(
        Modifier
            .fillMaxWidth()
            .background(warn.copy(alpha = 0.1f), RoundedCornerShape(10.dp))
            .padding(16.dp),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        Column(
            Modifier.weight(1f).semantics(mergeDescendants = true) {},
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            Text(
                SimBanner.title(finished, order), color = warn, fontSize = 36.sp, lineHeight = 40.sp,
                fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace, textAlign = TextAlign.Center,
            )
            Text(
                SimBanner.detail(finished, order), style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant, textAlign = TextAlign.Center,
            )
        }
        Column(
            Modifier
                .sizeIn(minWidth = 70.dp, minHeight = 70.dp)
                .clip(RoundedCornerShape(10.dp))
                .background(TrTheme.colors.statusBad)
                .clickable(onClickLabel = SimBanner.STOP_SPOKEN, role = Role.Button, onClick = onStop)
                .clearAndSetSemantics { contentDescription = SimBanner.STOP_SPOKEN }
                .padding(8.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(4.dp, Alignment.CenterVertically),
        ) {
            Icon(Icons.Filled.Stop, null, Modifier.size(28.dp), tint = Color.White)
            Text(SimBanner.STOP, color = Color.White, style = MaterialTheme.typography.labelMedium, fontWeight = FontWeight.Bold)
        }
    }
}

@Composable
private fun WarningCard(title: String, text: String, stop: String? = null, onStop: () -> Unit = {}) {
    val warn = TrTheme.colors.statusWarn
    TrCard {
        Row(
            Modifier.fillMaxWidth(),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(12.dp),
        ) {
            Column(Modifier.weight(1f)) {
                Text(title, style = MaterialTheme.typography.titleSmall, color = warn)
                Text(
                    text, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            if (stop != null) TrCompactButton(stop, warn, onStop)
        }
    }
}

/**
 * The lines of the Attention list ([PadNotes]).  What the verdict gives as a
 * reason is not said twice.
 */
@Composable
private fun attentionNotes(
    fleet: FleetManager<DeviceSession>,
    session: DeviceSession,
    section: DashboardSection?,
    telemetry: TelemetryData,
    family: BoardFamily?,
    phase: DisplayPhase,
    verdict: PadVerdict,
    firmware: BoardFirmware?,
    nowMs: Long,
    pacing: String?,
    onOpenSettings: () -> Unit,
): List<AttentionNote> {
    val relayed = session.isBaseStation
    val config by session.rocketConfig.collectAsState()
    val calibration by session.calibration.collectAsState()
    val trimmed by session.trimAdvisoryVisible.collectAsState()
    val known by fleet.knownDevices.devices.collectAsState()
    val devices by fleet.devices.collectAsState()
    val hidden by fleet.hiddenRocketKeys.collectAsState()
    val lost by fleet.lostLinks.collectAsState()
    // #1676 item 5: the units on the dashboard run different commits.
    val roster = RocketRoster.build(devices.values, known, lost)
    val station = fleet.shownStation()
    val rows = FleetDashboard.displayed(FleetDashboard.scoped(roster, station), hidden, section?.subject)
    val notes = PadNotes.of(
        telemetry, relayed, phase, verdict,
        PadNotes.Known(
            family = family,
            firmware = firmware,
            loraOff = config?.loraTxDisabled == true,
            noRegion = config?.loraRegion == LoraRegion.NONE,
            lostOnChannel = if (relayed) session.lostOnChannelLine(section?.subject?.key?.rocketId, nowMs) else null,
            // Of a relayed one the radio carries none of it, so the line says
            // from when it is.
            notCalibrated = if (!relayed) calibration.notCalibratedLine
            else section?.let { FirmwareStamp.record(it.subject, known, nowMs) }?.calibration?.notCalibratedLine
                ?.let { "$it (as of its last Bluetooth link)" },
            trimmed = trimmed,
            firmwareDiffers = FirmwareStamp.mismatchLine(FirmwareStamp.units(station, rows, known, nowMs)),
            pacing = pacing,
        ),
    )
    return notes.map { AttentionNote(it, onOpenSettings) }
}

/** Whether the board has its rocket's settings, and the way to them. */
@Composable
private fun SettingsLine(
    session: DeviceSession,
    profileStore: RocketProfileStore,
    knownDevices: KnownDeviceStore,
    unitId: String,
    rocket: Rocket?,
    syncState: ActiveRocketSyncer.SyncState?,
    features: AppFeatures,
    onOpenRocket: () -> Unit,
) {
    if (rocket == null || LocalLinkDropped.current) return
    val settings = rememberSettingsOfBoard(profileStore, unitId)
    if (!session.isBaseStation) {
        if (syncState != null) LineWithChevron(onOpenRocket) { SyncStateLine(syncState) }
        PyroQuestionLink(syncState, session)
        // The flight computer's own word on flight stabilization, when it and
        // the rocket's setting disagree or it has given none.
        if (features.finControl && settings != null && ConfigGroup.FLIGHT_STABILIZATION in settings.ownedGroups) {
            FlightStabilizationStateLine(rememberFlightStabilizationStateCheck(session, settings))
        }
        return
    }
    // Nothing while none is waiting: a base station can only say what was last
    // confirmed over Bluetooth.
    val boards by profileStore.boards.collectAsState()
    val known by knownDevices.devices.collectAsState()
    val board = boards[unitId] ?: return
    waitingToSend(waitingGroups(unitId, board, known), settings)?.let { owed ->
        Text(owed, style = MaterialTheme.typography.bodySmall, color = TrTheme.colors.rowCaution)
    }
}

@Composable
private fun LineWithChevron(onOpen: () -> Unit, line: @Composable () -> Unit) = Row(
    Modifier.fillMaxWidth().clickable(onClick = onOpen),
    verticalAlignment = Alignment.CenterVertically,
) {
    Box(Modifier.weight(1f)) { line() }
    Icon(
        Icons.Filled.ChevronRight, null, Modifier.size(18.dp), tint = MaterialTheme.colorScheme.onSurfaceVariant,
    )
}

/**
 * Direct links only: the power pin is an OC-local signal that the LoRa relay
 * does not carry.  Power off asks first ([PowerOffPrompt]), in the words of when
 * it was tapped.
 *
 * @param staleAgeSec the age of [telemetry] while the stream is not live
 * @param name what the rocket is called, asked when the question opens
 */
@Composable
private fun PowerButton(
    session: DeviceSession,
    telemetry: TelemetryData,
    phase: DisplayPhase,
    staleAgeSec: Double?,
    nowMs: Long,
    name: () -> String,
) {
    val tr = TrTheme.colors
    val vibrate = rememberHaptics()
    val poweringOn by session.poweringOn.collectAsState()
    // The board it was asked of, whatever is on screen by the time of the answer.
    var asked by remember { mutableStateOf<Pair<DeviceSession, PowerOffPrompt>?>(null) }
    asked?.let { (board, prompt) ->
        PowerOffQuestion(
            prompt, onPowerOff = { vibrate(HapticTap.POWER_OFF); board.beginPowerOff() }, onClose = { asked = null },
        )
    }
    if (phase == DisplayPhase.OFF) {
        Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Button(
                onClick = { vibrate(HapticTap.POWER_ON); session.beginPowerOn() }, Modifier.fillMaxWidth(),
                enabled = !poweringOn && !LocalLinkDropped.current,
                colors = ButtonDefaults.buttonColors(containerColor = tr.verdictOk, contentColor = Color.White),
            ) { Text(if (poweringOn) "Powering on…" else "Power on") }
            Text(
                if (poweringOn) PowerOnText.BUSY_CAPTION else PowerOnText.CAPTION,
                style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    } else {
        val download by session.downloadState.collectAsState()
        val sendsFile by session.sendsFile.collectAsState()
        val transferring = download.active || sendsFile
        val dropped = LocalLinkDropped.current
        // Its own line says why nothing can be sent.
        val greyed = if (dropped) null else PowerOffPrompt.greyed(telemetry, staleAgeSec)
        val state = session.powerOff.collectAsState().value.state(nowMs, transferring)
        Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Button(
                onClick = { asked = session to PowerOffPrompt(name(), telemetry, staleAgeSec, transferring) },
                Modifier.fillMaxWidth(),
                enabled = !dropped && greyed == null && state != PowerOffWatch.State.WAITING,
                colors = ButtonDefaults.buttonColors(containerColor = tr.verdictStop, contentColor = Color.White),
            ) {
                Text(
                    when {
                        state != PowerOffWatch.State.WAITING -> "Power off"
                        transferring -> "Powers off after the download"
                        else -> "Powering off…"
                    },
                )
            }
            if (greyed != null) {
                greyed.forEach {
                    Text(
                        it, style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            } else if (state == PowerOffWatch.State.REFUSED) {
                Text(
                    PowerOffPrompt.refused(telemetry, staleAgeSec), style = MaterialTheme.typography.bodySmall,
                    color = tr.verdictCaution,
                )
            }
        }
    }
}

/** The question of Power off ([PowerOffPrompt]). */
@Composable
private fun PowerOffQuestion(prompt: PowerOffPrompt, onPowerOff: () -> Unit, onClose: () -> Unit) = AlertDialog(
    onDismissRequest = onClose,
    title = { Text(prompt.title) },
    text = { Text(prompt.message, Modifier.verticalScroll(rememberScrollState())) },
    confirmButton = {
        TextButton(onClick = { onClose(); onPowerOff() }) {
            Text("Power off", color = MaterialTheme.colorScheme.error)
        }
    },
    dismissButton = { TextButton(onClick = onClose) { Text("Cancel") } },
)

/**
 * Pyro tiles: iOS PyroChannelsView twin (2x2 grid).  Every tile shows its
 * channel's continuity ([PyroReading]), with what is known of its pulse beside
 * its name ([PyroLadder.Mark]).
 *
 * On a base-station link too (#838 item 7), with continuity from the relayed
 * health scorecard: at the pad that is the only link there is.
 *
 * [ladder]: the title, the lines under it, the marks and the footer (#2157).
 */
@Composable
private fun PyroCard(
    session: DeviceSession,
    /** Whose channels the tiles are. */
    pyro: PyroRocket,
    telemetry: TelemetryData,
    dataStatus: TelemetryData.DataStatus,
    phase: DisplayPhase,
    profileStore: RocketProfileStore,
    knownDevices: KnownDeviceStore,
    inRocket: Boolean,
    ladder: PyroLadder,
    syncer: ActiveRocketSyncer?,
    onTool: (String?) -> Unit,
    /** Opens a channel's page, over the board's own link. */
    onChannel: ((Int) -> Unit)?,
) {
    val connected by session.isConnected.collectAsState()
    val identity by session.identity.collectAsState()
    // #1060: time since a frame reached this phone — distinct from the relayed
    // rocket's own age stamp.
    val telemetryAgeMs by session.telemetryAgeMs.collectAsState()
    val relay = session.isBaseStation
    val dropped = LocalLinkDropped.current
    val liveConfig by session.rocketConfig.collectAsState()
    // The board's own, also once its link has dropped.
    val config = liveConfig ?: session.configBeforeDrop
    val units = LocalUnitSystem.current

    @Composable
    fun tile(ch: Int, modifier: Modifier) {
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
        val set = pyro.channels?.get(ch - 1)
        PyroTile(
            ch = ch,
            text = PyroTestText.trigger(set, units),
            mark = ladder.marks[ch - 1],
            reading = PyroReading.of(telemetry, ch, continuity, relayed = relay, enabled = set?.enabled == true),
            modifier = modifier,
            // The channel's page: on a relay only to look at.  None for a board
            // in no rocket: it is the rocket's channels that are set.
            onTap = when {
                relay -> if (dropped) null else ({ onTool(pyroChannelTool(ch)) })
                inRocket && identity.unitId.isNotEmpty() -> onChannel?.let { { it(ch) } }
                else -> null
            },
        )
    }

    Card(Modifier.fillMaxWidth().greyedByDrop()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            val landing = phase == DisplayPhase.DESCENT || phase == DisplayPhase.LANDED
            Text(ladder.title, style = MaterialTheme.typography.titleMedium)
            PyroLadderLines(ladder)
            Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                tile(1, Modifier.weight(1f))
                tile(2, Modifier.weight(1f))
            }
            Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                tile(3, Modifier.weight(1f))
                tile(4, Modifier.weight(1f))
            }
            // #1231: one quiet line, only when the tiles are NOT
            // showing what the flight computer will fire on — or it
            // holds nothing at all.  iOS PyroChannelsView twin.  On a relay
            // not once the charges have had their chance: nobody goes back to
            // Bluetooth for a trigger then (owner, 2026-12-28).
            PyroCardPolicy.provenanceNote(relay, config, telemetry.pwrPinOn, inRocket = inRocket)?.let { note ->
                Text(
                    note,
                    style = MaterialTheme.typography.labelSmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            if (!landing) PyroRocketNote(pyro)
            // What the radio does not carry: a fact, with nothing to tap.
            ladder.footer?.let { footer ->
                Text(
                    footer,
                    style = MaterialTheme.typography.labelSmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            if (!relay && inRocket && syncer != null) {
                PendingPyroSettings(session, identity.unitId, connected && !dropped, telemetry, profileStore, syncer, knownDevices)
            }
            val block = rememberPyroTestBlock(session, pyro.boardId)
            Column(
                Modifier.fillMaxWidth(), Arrangement.spacedBy(4.dp), horizontalAlignment = Alignment.CenterHorizontally,
            ) {
                TextButton(
                    onClick = { onTool(PYRO_TEST_TOOL) },
                    modifier = Modifier.fillMaxWidth()
                        .background(TrTheme.colors.cardSecondary, RoundedCornerShape(8.dp)),
                    enabled = block == null,
                ) {
                    Text(PyroTestText.BUTTON, color = if (block == null) TrTheme.colors.statusWarn else Color.Unspecified)
                }
                PyroTestNote(block, relayed = relay)
            }
        }
    }
}

/** Pyro settings of its rocket that the board [unitId] does not have yet. */
@Composable
private fun PendingPyroSettings(
    session: DeviceSession,
    unitId: String,
    connected: Boolean,
    telemetry: TelemetryData,
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    known: KnownDeviceStore,
) {
    val boards by store.boards.collectAsState()
    val rocketId = boards[unitId]?.rocketId ?: return
    val delivery = rememberPyroDelivery(
        store, syncer, known, rocketId, listOf(unitId), if (connected) mapOf(unitId to session) else emptyMap(),
    )
    val state = rememberSyncState(syncer, session, known)
    if (delivery != null && store.pyroSettings(unitId, telemetry, state) != PadVerdict.PyroSettings.ON_BOARD) {
        PyroDeliveryLine(delivery)
    }
}

/**
 * Tests and calibrations of a rocket, and the base station's noise scan (cmd
 * 60).  [phase]: null while a base station hears none.  In the air, or with the
 * flight computer off, nothing here can start.
 */
@Composable
private fun ToolsCard(
    session: DeviceSession,
    telemetry: TelemetryData,
    features: AppFeatures,
    phase: DisplayPhase?,
    inRocket: Boolean,
    canUpdateFirmware: Boolean,
    onTool: (String?) -> Unit,
) = RocketCard("Tools") {
    val tr = TrTheme.colors
    val vibrate = rememberHaptics()
    val connected by session.isConnected.collectAsState()
    val simLaunched by session.simLaunched.collectAsState()
    val groundTestActive by session.groundTestActive.collectAsState()
    val startRefusal by session.startRefusal.collectAsState()
    // iOS isOnPadState: the two states in which a ground test is allowed to
    // move control surfaces.
    val onPad = phase == DisplayPhase.ON_PAD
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
                TrCompactButton(
                    "Servo test", tr.servoTest, { onTool("servo") },
                    // The fin limits are the rocket's: none, no test.
                    enabled = onPad && !simLaunched && !groundTestActive && inRocket,
                )
            }
            // #1084: cmds 15/16, direct links only — the base
            // station has no dispatch for them, so on a relay link
            // this would be a tap that goes nowhere (iOS hides it
            // there for the same reason). Same three gates as iOS's
            // canStartGroundTest.
            if (features.finControl) {
                TrCompactButton(
                    if (groundTestActive) "Stop test" else "Ground test",
                    if (groundTestActive) tr.statusWarn else tr.servoTest,
                    { vibrate(HapticTap.GROUND_TEST); session.setGroundTestActive(!groundTestActive) },
                    enabled = groundTestActive || (onPad && !simLaunched),
                )
            }
            TrCompactButton(
                "Mag cal", tr.myDevices, { onTool("magcal") })
            // #1629: the six-face accelerometer calibration, beside
            // the mag cal. Gated like its iOS Settings entry
            // (AccelSixFace.canCalibrate): connected and powered.
            // The screen says why it cannot run beyond that.
            TrCompactButton(
                "Accel cal", tr.myDevices, { onTool("accelcal") },
                enabled = AccelSixFace.canCalibrate(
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
            TrCompactButton(
                "Gyro cal", tr.myDevices, { onTool("sensorcal") })
        }
        // #1050: gated like the servo test beside it — a sim drives
        // the fins and discards the real flight state, so it is the
        // same hazard class and wants the same on-pad requirement.
        // This chip carried no `enabled=` at all.
        TrCompactButton(
            "Simulate", tr.simulate, { onTool("sim") },
            enabled = onPad && !simLaunched,
        )
        if (session.isBaseStation) {
            // It hears no rocket while it scans, so not in the air.
            TrCompactButton(
                "Freq scan", tr.freqScan, { onTool("scan") }, enabled = phase?.inFlight != true)
        }
        if (canUpdateFirmware) {
            TrCompactButton(
                "Firmware", tr.camera, { onTool("ota") })
        }
    }
    // Its banner is further up the page, out of sight from here.
    StartRefusedCaption(startRefusal)
}

/**
 * The top of a flight computer's dashboard (iOS `ActiveRocketHeader`): the
 * [rocket] it flies in, which opens the Rockets screen to change it, or asks
 * which one it is when it is in none ([BoardQuestions]), then the board itself,
 * and how its settings stand (docs/plans/rockets-and-devices.md).
 */
@Composable
private fun BoardHeader(
    session: DeviceSession,
    rocket: Rocket?,
    syncer: com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer?,
    knownDevices: com.tinkerbug.tinkerrocket.session.KnownDeviceStore?,
    demo: Boolean,
    onOpenRocket: () -> Unit,
) {
    val identity by session.identity.collectAsState()
    val identified = identity.unitId.isNotEmpty()
    val card = BoardText.card(identified, identity.unitName, identity.unitId, session.boardFamily, rocket?.name)
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant
    val dropped = LocalLinkDropped.current
    Column(Modifier.fillMaxWidth().greyedByDrop()) {
        Column(
            Modifier
                .fillMaxWidth()
                .clickable(enabled = !dropped) {
                    if (identified && rocket == null) session.openRocketChoice() else onOpenRocket()
                }
                .heightIn(min = 48.dp),
            verticalArrangement = Arrangement.Center,
        ) {
            Text(
                if (identified) "${BoardText.currentRocket(rocket?.name)} ›" else card.rocket,
                style = MaterialTheme.typography.titleLarge,
            )
            card.hint?.let { Text(it, style = MaterialTheme.typography.bodyMedium, color = quiet) }
        }
        card.board?.let {
            Text(if (demo) "$it  (virtual)" else it, style = MaterialTheme.typography.bodyMedium)
            Text(
                "Network ID ${identity.networkId.takeIf { n -> n > 0 } ?: "—"} · " +
                    "Board ID ${identity.rocketId.takeIf { n -> n > 0 } ?: "—"} · " +
                    "Firmware ${identity.firmwareVersion.ifEmpty { "—" }}",
                style = MaterialTheme.typography.bodySmall,
                color = quiet,
            )
        }
        // #375: "connected but not yet read or sent" must never render as
        // silent nothing — this line is always on the header, but for a board
        // in no rocket, of which the lines above say it.
        if (syncer != null && card.hint == null && !dropped) {
            val syncState = rememberSyncState(syncer, session, knownDevices)
            SyncStateLine(syncState)
            PyroQuestionLink(syncState, session)
        }
    }
}

/** Why the arrow cannot be drawn, and the button that asks for the permission. */
private class LocationAsk(val text: String, val button: String, val ask: () -> Unit)

/**
 * Null once the app may read the precise location.  An Approximate-only grant
 * is an answer, so it gets its own words; the same request then offers the
 * upgrade to precise (#1616).
 */
@Composable
private fun rememberLocationAsk(phoneLocation: PhoneLocationManager): LocationAsk? {
    var permission by remember { mutableStateOf(phoneLocation.hasPermission()) }
    var approximateOnly by remember { mutableStateOf(phoneLocation.hasApproximateOnly()) }
    // Android refuses without asking: Settings is the only way left.
    var refusedForGood by remember { mutableStateOf(false) }
    val context = androidx.compose.ui.platform.LocalContext.current
    val activity = androidx.activity.compose.LocalActivity.current
    fun reread() {
        permission = phoneLocation.hasPermission()
        approximateOnly = phoneLocation.hasApproximateOnly()
        if (permission) phoneLocation.restartIfHeld()
    }
    // FINE and COARSE go as one request, so this takes the multiple-permission
    // contract.  Its result is re-read from the manager rather than from the
    // map: an Approximate answer grants COARSE only, which still leaves the
    // arrow off but is not "no answer" either.
    val launcher = androidx.activity.compose.rememberLauncherForActivityResult(
        androidx.activity.result.contract.ActivityResultContracts.RequestMultiplePermissions(),
    ) {
        val was = approximateOnly
        reread()
        // Approximate, just now, is an answer: precise can be asked for next.
        refusedForGood = !permission && approximateOnly == was &&
            activity?.shouldShowRequestPermissionRationale(android.Manifest.permission.ACCESS_FINE_LOCATION) != true
    }
    // Allowed in Settings, or by another page's question.
    androidx.lifecycle.compose.LifecycleResumeEffect(phoneLocation) {
        reread()
        onPauseOrDispose {}
    }
    val ask = {
        if (refusedForGood) context.openAppSettings() else launcher.launch(PhoneLocationManager.PERMISSIONS)
    }
    val settings = "Open Settings".takeIf { refusedForGood }
    return when {
        permission -> null
        approximateOnly -> LocationAsk(
            "Precise location is off. Approximate location can be ~1 km out, too far to find the rocket.",
            settings ?: "Use precise location", ask,
        )
        else -> LocationAsk(
            "Allow location to show direction and distance to the rocket.", settings ?: "Grant location", ask,
        )
    }
}

/**
 * Which way the rocket is, how far, how much higher, and how old that is: the
 * first of the Signal card's columns.  Without [saysTheWay] the Recovery card,
 * right above, has all but the height.  Arrow angle = bearing(phone→rocket) − phone heading,
 * so the arrow points where the operator should walk.  While it cannot be drawn
 * it says WHY instead of showing nothing.
 */
@Composable
private fun DirectionToRocket(
    phoneLocation: PhoneLocationManager,
    fix: LastValidRocketFix?,
    saysTheWay: Boolean,
    nowMs: Long,
    oldAfterMs: Long,
) = Column(
    Modifier.width(96.dp),
    horizontalAlignment = Alignment.CenterHorizontally,
    verticalArrangement = Arrangement.spacedBy(4.dp),
) {
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant
    val center = androidx.compose.ui.text.style.TextAlign.Center
    val phoneFix by phoneLocation.location.collectAsState()
    val heading by phoneLocation.headingDeg.collectAsState()
    val phone = phoneFix
    if (phone == null || fix == null) {
        Icon(Icons.Filled.LocationOff, null, Modifier.size(44.dp), tint = quiet)
        Text(
            if (phone == null) "Getting phone location…" else "Waiting for rocket GNSS",
            style = MaterialTheme.typography.bodySmall, color = quiet, textAlign = center,
        )
        return@Column
    }
    val away = PinnedRow.Away.between(phone.lat to phone.lon, fix)
    Icon(
        Icons.Filled.Navigation, null,
        Modifier.size(56.dp).rotate(HeadingMath.arrowAngleDeg(away.bearingDeg, heading).toFloat()),
        tint = TrTheme.colors.accent,
    )
    val units = LocalUnitSystem.current
    // Breaks before "Above", if at all.
    val height = ArrowText.height(fix.altitude?.aboveEllipsoidM, phone.height, units)?.replace(" You", "\u00a0You")
    listOfNotNull(
        "${UnitFormatter.distance(away.distanceM, units)} Away".takeIf { saysTheWay },
        ArrowText.bearing(away.bearingDeg).takeIf { saysTheWay },
        height,
    ).forEach { Text(it, style = MaterialTheme.typography.bodySmall, textAlign = center) }
    // Old, in the colours that the row's age has.
    val ageMs = nowMs - fix.fixEpochMillis
    if (saysTheWay && ageMs > oldAfterMs) {
        Text(
            ArrowText.lastFix(ageMs),
            style = MaterialTheme.typography.bodySmall, fontWeight = FontWeight.SemiBold, textAlign = center,
            color = if (ageMs > RocketFreshness.LOST_AFTER_MS) TrTheme.colors.rowStop else TrTheme.colors.rowCaution,
        )
    } else if (saysTheWay || height == null) {
        Text("Rocket", style = MaterialTheme.typography.bodySmall, color = quiet)
    }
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

@OptIn(ExperimentalLayoutApi::class)
@Composable
internal fun FlightFlags(telemetry: TelemetryData) = FlowRow(
    horizontalArrangement = Arrangement.spacedBy(6.dp), verticalArrangement = Arrangement.spacedBy(6.dp),
) {
    FlagChip("LAUNCH", telemetry.launchFlag)
    FlagChip("BURNOUT", telemetry.burnoutFlag)
    FlagChip("APOGEE", telemetry.pastApogee)
    FlagChip("LANDED", telemetry.landedFlag)
}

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

/**
 * One dot of the health row. [detail] (the row's plain-language line, e.g. the
 * GNSS IMU's) becomes the merged node's TalkBack state; rows without one are
 * left exactly as they were. `internal` for the module's Compose tests.
 */
@Composable
internal fun HealthDot(
    name: String,
    state: TelemetryData.SensorHealth,
    detail: String? = null,
    /** A dot that is not green: why ([com.tinkerbug.tinkerrocket.session.DotDetail]). */
    onTap: (() -> Unit)? = null,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val color = healthColor(state)
    val a11y = if (onTap != null) {
        Modifier
            .clickable(onClickLabel = "Show why, and what it means for the flight", role = Role.Button, onClick = onTap)
            .semantics(mergeDescendants = true) { stateDescription = DotDetail.word(state) }
    } else if (detail != null) {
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
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text(name, style = MaterialTheme.typography.labelSmall)
            // As on the Signal card's GNSS bar: a tap opens more.
            if (onTap != null) {
                Icon(
                    Icons.Filled.ChevronRight, null, Modifier.size(12.dp),
                    tint = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }
}

@Composable
internal fun healthColor(state: TelemetryData.SensorHealth): Color = when (state) {
    TelemetryData.SensorHealth.OK -> TrTheme.colors.statusOk
    TelemetryData.SensorHealth.DEGRADED -> TrTheme.colors.statusWarn
    TelemetryData.SensorHealth.BAD -> TrTheme.colors.statusBad
    TelemetryData.SensorHealth.NA -> TrTheme.colors.statusIdle
}

/** While the base station runs a noise scan ("bscn"): calm, not a warning. Words: [BaseScanCopy]. */
@Composable
private fun BaseScanBanner(detail: String) = CalmBanner(BaseScanCopy.TITLE, detail)

@Composable
private fun CalmBanner(title: String, detail: String) {
    val color = TrTheme.colors.statusPending
    Column(
        Modifier
            .fillMaxWidth()
            .background(color.copy(alpha = 0.12f), RoundedCornerShape(8.dp))
            .padding(horizontal = 16.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(2.dp),
    ) {
        Text(title, color = color, style = MaterialTheme.typography.titleMedium)
        Text(detail, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
    }
}

/**
 * #1096: iOS DataRatesView twin.  The FC emits four link/write diagnostics on
 * every telemetry frame — rxk (I2C RX kB/s), wrk (flash write kB/s), frx
 * (frames received) and fdr (FC→OC frames dropped).  fdr is the one with flight
 * meaning: a nonzero, climbing count is the inter-board link losing sensor data
 * during boost.
 */
@Composable
internal fun LinkDiagnosticsCard(telemetry: TelemetryData) = RocketCard("Link diagnostics") {
    fun rate(kbs: Float?) = kbs?.let { String.format(Locale.ROOT, "%.1f kB/s", it) } ?: "N/A"
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(16.dp)) {
        DiagStat("RX", rate(telemetry.rxKbs), Modifier.weight(1f))
        DiagStat("Write", rate(telemetry.wrKbs), Modifier.weight(1f))
    }
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(16.dp)) {
        DiagStat("Frames RX", telemetry.framesRx.toString(), Modifier.weight(1f))
        DiagStat("Frames dropped", telemetry.framesDrop.toString(), Modifier.weight(1f))
    }
}

@Composable
internal fun DiagStat(label: String, value: String, modifier: Modifier = Modifier) = Column(modifier) {
    Text(label, style = MaterialTheme.typography.labelMedium)
    Text(value, style = MaterialTheme.typography.titleMedium)
}

/**
 * iOS pyroTile twin.  Header: "CH n", what is known of its pulse ([mark]), and
 * at the other end the channel's continuity ([PyroReading]; null: the board
 * does not read it now).  Below: the trigger text or "Disabled".
 */
@Composable
private fun PyroTile(
    ch: Int,
    text: String,
    mark: PyroLadder.Mark?,
    reading: PyroReading?,
    modifier: Modifier = Modifier,
    /** Opens the channel's page. */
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
        SideBySide {
            Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                Text("CH $ch", style = MaterialTheme.typography.bodyMedium.copy(fontWeight = bold))
                // A fill for what happened or did not; plain grey for what nobody can say.
                val fill = when (mark) {
                    PyroLadder.Mark.FIRED -> tr.pyroFired
                    PyroLadder.Mark.NOT_FIRED -> tr.statusBad
                    PyroLadder.Mark.NOT_REPORTED, PyroLadder.Mark.SIM, null -> null
                }
                if (mark != null) {
                    Text(
                        mark.text,
                        color = if (fill != null) Color.White else MaterialTheme.colorScheme.onSurfaceVariant,
                        style = MaterialTheme.typography.labelSmall.copy(fontWeight = bold),
                        modifier = if (fill == null) Modifier else Modifier
                            .background(fill, RoundedCornerShape(4.dp))
                            .padding(horizontal = 6.dp, vertical = 2.dp),
                    )
                }
            }
            reading?.let { TrPyroContinuityBadge(it) }
        }
        Text(text, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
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
            StorageRow("Board Storage", "$n flight${if (n == 1) "" else "s"}",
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
            // #315: when the card fills, the board deletes the oldest flights by
            // itself. The rule always stands here; that it happened, in orange,
            // until the board is switched off (#2157, T08-S5).
            if (autoEvicted) {
                Row(horizontalArrangement = Arrangement.spacedBy(5.dp)) {
                    Icon(
                        Icons.Filled.Warning, contentDescription = null,
                        tint = tr.orientWarn, modifier = Modifier.size(16.dp),
                    )
                    Text(FilesText.STORAGE_DELETED, style = MaterialTheme.typography.bodySmall, color = tr.orientWarn)
                }
            }
            if (!isBaseStation) {
                Text(
                    FilesText.STORAGE_RULE,
                    style = MaterialTheme.typography.bodySmall,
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
 * #1082: iOS GnssAbsentBannerView twin — the flight computer's "GNSS absent,
 * flying degraded" verdict (sensor_health bit 22, #557).
 *
 * Deliberately its own banner in the caution colour rather than a recolour of
 * the state banner: sensor health owns that colour, and this is a statement
 * about what the FLIGHT can still do, not about the rocket's state. Wording is
 * kept identical to iOS so an operator reading either phone is told the same
 * thing — including the second half, which is the part that stops this reading
 * as "abort": apogee, deployment and landing detection are all unaffected.
 * It begins with the [reason], where the rocket says: in the air the verdict
 * gives none.
 */
@Composable
private fun GnssAbsentBanner(reason: TelemetryData.NoGnssReason?) {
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
            reason?.let { "${it.text}. " }.orEmpty() +
                "No position, landing prediction or flight stabilization. " +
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
internal fun StartRefusedBanner(text: String, onClose: () -> Unit) {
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
        Text(text, Modifier.weight(1f), style = MaterialTheme.typography.bodyMedium)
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
 * What the flight computer is doing while it starts ("bs"/"bt"/"bd"), and
 * nothing otherwise (iOS `BootProgressLine`).  The state alone cannot tell a
 * rail that is off from a flight computer ten seconds into setup_fc(): both
 * read INITIALIZATION off a zeroed rocket_state.
 */
@Composable
internal fun BootProgressLine(telemetry: TelemetryData) {
    val dwellS = rememberBootDwellSeconds(telemetry)
    val line = telemetry.fcBootStatusLine(dwellS) ?: return
    // A degraded step FINISHED and boot carried on, so nothing else will ever
    // mention it; amber is the caution rung.  Rescue mode and "no flight loop"
    // never "stall" (they stay put by design) but are no healthier than a
    // stalled boot.
    val warn = telemetry.fcRescue || telemetry.fcNoFlightLoop || telemetry.fcBootStalled(dwellS) ||
        telemetry.fcBootDegradedSubsystems.isNotEmpty()
    Text(
        line, style = MaterialTheme.typography.bodySmall,
        color = if (warn) TrTheme.colors.rowCaution else MaterialTheme.colorScheme.onSurfaceVariant,
    )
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
 * speed, and under it the flight events, or on the Details page
 * ([showsAttitude]) the attitude row (Roll = body-Z azimuth, Pitch/Yaw = ZYX
 * Euler — display convention, see the CSV-attitude note).  Units per the
 * global setting (#160).
 */
@Composable
internal fun FlightSummaryCard(
    telemetry: TelemetryData,
    modifier: Modifier = Modifier,
    showsAttitude: Boolean = false,
    seen: FlightSeen? = null,
    nowMs: Long = 0,
) {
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

    Card(modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            FlightTitle(seen, nowMs)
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
            if (!showsAttitude) {
                FlightFlags(telemetry)
                FlightSeenLines(seen, nowMs)
                return@Column
            }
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
 * iOS SignalStrengthView twin: vertical bars for LoRa (with a base station), GNSS
 * satellites, and BLE RSSI, value labels underneath.
 *
 * Fill fraction AND colour both come from [SignalQuality], which holds iOS's
 * exact bands.  Both were wrong here: the bars used invented scales ("rough
 * scaling ideas", per the comment this replaces) and a single hardcoded amber,
 * so the green/yellow/orange/red grading iOS shows was missing entirely.
 */
@OptIn(ExperimentalLayoutApi::class)
@Composable
internal fun SignalCard(
    telemetry: TelemetryData,
    /**
     * The rocket's newest frame over the radio, for the LoRa bar: [telemetry]
     * itself through a base station, null while none hears the rocket.
     */
    radio: TelemetryData?,
    bleRssi: Int?,
    /** The frames are a base station's. */
    isBaseStation: Boolean,
    /** The base station is hearing its rocket live (iOS `trackingHealthy`). */
    trackingHealthy: Boolean,
    /** The base station's own network ID; null before its identity readback, 0 when it is on no network. */
    baseNetworkId: Int? = null,
    /** [RadioLines.canPickChannel], for the line about another network's packets. */
    canPickChannel: Boolean = false,
    /** When set (a direct link), a tap on the GNSS bar opens the GNSS page. */
    onGnssOpen: (() -> Unit)? = null,
    /** A base station is connected. */
    showsRadio: Boolean = isBaseStation,
    /** With a base station: the way to the rocket's last fix ([rocketFix]), the recovery walk. */
    phoneLocation: PhoneLocationManager? = null,
    rocketFix: LastValidRocketFix? = null,
    /** The link dropped: the bars are of before.  The arrow still points. */
    isLost: Boolean = false,
    /** False right under the Recovery card, which has the distance, the bearing and the age. */
    saysTheWay: Boolean = true,
    nowMs: Long = 0,
    /** Longer on the pad for a rocket that spaces its packets out there. */
    oldAfterMs: Long = RocketFreshness.STALE_AFTER_MS,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val bar = Modifier.alpha(if (isLost) 0.5f else 1f)
    Card(Modifier.fillMaxWidth()) {
        Column(
            Modifier.fillMaxWidth().padding(horizontal = 16.dp, vertical = 12.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Text("Signal", style = MaterialTheme.typography.titleMedium)
            val ask = phoneLocation?.let { rememberLocationAsk(it) }
            FlowRow(
                Modifier.widthIn(max = 400.dp).fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceEvenly,
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                if (phoneLocation != null && ask == null) {
                    DirectionToRocket(phoneLocation, rocketFix, saysTheWay, nowMs, oldAfterMs)
                }
                if (showsRadio) {
                    val lora = radio?.rssi
                    SignalBar(
                        fraction = SignalQuality.loraFill(lora),
                        quality = SignalQuality.forLoraRssi(lora),
                        value = loraValueText(lora, radio?.hopChannel),
                        label = "LoRa",
                        minWidthText = loraMinWidthText(hopping = radio?.hopChannel != null),
                        modifier = bar,
                    )
                }
                SignalBar(
                    fraction = SignalQuality.satFill(telemetry.numSats),
                    quality = SignalQuality.forSatCount(telemetry.numSats),
                    value = "${telemetry.numSats}",
                    label = "GNSS",
                    onClick = onGnssOpen?.takeUnless { isLost },
                    modifier = bar,
                )
                SignalBar(
                    fraction = SignalQuality.bleFill(bleRssi),
                    quality = SignalQuality.forBleRssi(bleRssi),
                    value = bleRssi?.let { "$it" } ?: "——",
                    label = "Bluetooth",
                    modifier = bar,
                )
            }

            if (ask != null) {
                Text(
                    ask.text, style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                OutlinedButton(onClick = ask.ask) { Text(ask.button) }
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
                // ("nidh") and which device to move: RadioLines.
                RadioLines.otherNetwork(
                    drops = telemetry.netidDrops,
                    heard = telemetry.netidHeard,
                    baseId = baseNetworkId,
                    appId = com.tinkerbug.tinkerrocket.app.theme.LocalAppNetworkId.current,
                    trackingHealthy = trackingHealthy,
                    canPickChannel = canPickChannel,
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
                        FirmwareStamp.unreadPacketsLine(drops),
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
    modifier: Modifier = Modifier,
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
            modifier.clickable(onClickLabel = "Open the $label page", onClick = onClick)
        } else {
            modifier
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
 * iOS BatteryView twin: charge, voltage and current of the rocket on screen, and
 * of the base station that is connected, whichever link the rocket is on (user,
 * 2026-12-28).  Each row is its own board's word and has its own age.
 *
 * The base station's row is not decoration.  The operator is holding the base
 * station, and its own pack is the one that ends the session when it dies (bench
 * 2026-08-11: the console read "[BATT] 4.18 V | 98% SoC | 456 mA" while the card
 * showed one Rocket row).
 */
@Composable
internal fun BatteryCard(
    /**
     * #1047: null while a base station has yet to hear a rocket.  The rocket half
     * of its frame is a zero-init struct then, which would read 0.0% / 0.00 V /
     * 0 mA as if measured.
     */
    rocket: TelemetryData?,
    /** Null: none is connected. */
    station: DeviceSession?,
    /** The rocket's values fade with their age. */
    faded: Modifier = Modifier,
) {
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            Text("Battery", style = MaterialTheme.typography.titleMedium)
            BatteryLine("", listOf("Charge", "Voltage", "Current"), color = quiet)
            rocket?.let { BatteryLine("Rocket", listOf(it.socDisplay, volts(it.voltage), milliamps(it.current)), faded, mono) }
            station?.let { BaseStationBattery(it) }
        }
    }
}

/** From the base station's own frames, which go on while it hears no rocket. */
@Composable
private fun BaseStationBattery(station: DeviceSession) {
    val telemetry by station.telemetry.collectAsState()
    val connected by station.isConnected.collectAsState()
    val ageMs by station.telemetryAgeMs.collectAsState()
    val live = connected && ageMs.let { it != null && it <= TELEMETRY_STALE_THRESHOLD_MS }
    Column(Modifier.alpha(if (live) 1f else 0.5f), verticalArrangement = Arrangement.spacedBy(10.dp)) {
        BatteryLine(
            "Base Stn", listOf(telemetry.bsSocDisplay, volts(telemetry.bsVoltage), milliamps(telemetry.bsCurrent)),
            font = mono,
        )
        // #714: the flight pack on the charger jack — one quiet line,
        // never a recoloured row (iOS draws the same string).
        telemetry.packDisplay?.let {
            Text(it, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
        }
    }
}

private val mono = androidx.compose.ui.text.font.FontFamily.Monospace

private fun volts(v: Float?) = v?.let { String.format(Locale.ROOT, "%.2f V", it) } ?: "—"

private fun milliamps(a: Float?) = a?.let { String.format(Locale.ROOT, "%.0f mA", it) } ?: "—"

@Composable
private fun BatteryLine(
    label: String,
    values: List<String>,
    modifier: Modifier = Modifier,
    font: androidx.compose.ui.text.font.FontFamily? = null,
    color: Color = Color.Unspecified,
) {
    val style = MaterialTheme.typography.bodySmall
    Row(modifier.fillMaxWidth()) {
        Text(label, style = style, modifier = Modifier.width(70.dp))
        values.forEach {
            Text(
                it, Modifier.weight(1f), color = color, fontFamily = font, style = style,
                textAlign = androidx.compose.ui.text.style.TextAlign.Center,
            )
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
private fun RailPowerCard(telemetry: TelemetryData, modifier: Modifier = Modifier) {
    val caption = MaterialTheme.typography.bodySmall
    val mono = androidx.compose.ui.text.font.FontFamily.Monospace
    Card(modifier.fillMaxWidth()) {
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
internal fun ImuCard(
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
            SideBySide {
                Text("IMU", Modifier.padding(end = 8.dp), style = MaterialTheme.typography.titleMedium)
                if (orientationName.isNotEmpty()) {
                    Text(
                        "Nose: $orientationName (${orientationMode.label})",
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
internal fun GpsRow(
    telemetry: TelemetryData,
    receiver: String? = null,
    /** The last position, which stands while the newest packet has none. */
    fix: LastValidRocketFix? = null,
    nowMs: Long = 0,
) {
    val mono = androidx.compose.ui.text.font.FontFamily.Monospace
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.fillMaxWidth().padding(16.dp)) {
            SideBySide {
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
                    // #1071: never the null island as a six-decimal fix.
                    fix?.let { RocketPlateText.position(it) }
                        ?: if (telemetry.latitude == null) ArrowText.NO_FIX_YET else telemetry.coordinatesDisplay,
                    style = MaterialTheme.typography.bodyMedium.copy(fontFamily = mono),
                    modifier = Modifier.weight(1f),
                    textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                )
                Text(
                    "${telemetry.numSats} sats",
                    style = MaterialTheme.typography.bodyMedium.copy(fontFamily = mono),
                )
            }
            fix?.let { LastFixAge(telemetry, it, nowMs) }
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
