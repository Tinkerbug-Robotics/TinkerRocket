package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.BasicText
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.text.TextAutoSize
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.filled.KeyboardArrowRight
import androidx.compose.material.icons.outlined.Explore
import androidx.compose.material.icons.outlined._3dRotation
import androidx.compose.material.icons.outlined.ViewInAr
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Card
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.FilterChip
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.Icon
import androidx.compose.material3.LocalContentColor
import androidx.compose.material3.LocalTextStyle
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Switch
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
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.focus.onFocusChanged
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.Layout
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.platform.LocalFocusManager
import androidx.compose.ui.semantics.LiveRegionMode
import androidx.compose.ui.semantics.liveRegion
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.Constraints
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.BuildConfig
import com.tinkerbug.tinkerrocket.app.theme.TrPyroContinuityBadge
import com.tinkerbug.tinkerrocket.protocol.AntennaOffset
import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.protocol.BatteryCode
import com.tinkerbug.tinkerrocket.protocol.BatteryText
import com.tinkerbug.tinkerrocket.protocol.BatteryType
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.ScanChannelPick
import com.tinkerbug.tinkerrocket.session.LoraRegion
import com.tinkerbug.tinkerrocket.session.LoraRegionText
import com.tinkerbug.tinkerrocket.session.LoraAutoApply
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.CalAdvisory
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.BoardCalibration
import com.tinkerbug.tinkerrocket.session.BoardRecord
import com.tinkerbug.tinkerrocket.session.BoardText
import com.tinkerbug.tinkerrocket.session.ConfigGroups
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.KnownDevice
import com.tinkerbug.tinkerrocket.session.ProfileRollWaypoint
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.FlightComputerNotice
import com.tinkerbug.tinkerrocket.session.SettingsAccess
import com.tinkerbug.tinkerrocket.session.SettingsExchange
import com.tinkerbug.tinkerrocket.session.SettingsLimits
import com.tinkerbug.tinkerrocket.session.appliesTo
import com.tinkerbug.tinkerrocket.session.StartRefusal
import com.tinkerbug.tinkerrocket.session.settingsAccess
import com.tinkerbug.tinkerrocket.session.pyroPathBlockFlow
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.launch
import java.util.Locale
import com.tinkerbug.tinkerrocket.session.WireBounds

/**
 * Phase 5 settings — iOS SettingsView port.  Rules carried over:
 * settings self-apply on change, never behind an Apply button (#144);
 * numeric fields commit on blur/Done so typing never fights external
 * recomposition — the #361 analog (this screen also reads NO telemetry,
 * only sync/advisory state, so nothing recomposes at telemetry rate).
 *
 * A setting is a rocket's: an edit goes into the rocket's settings
 * ([RocketProfileStore.edit]), and the syncer sends it to the rocket's boards.
 * Nothing here sends one itself.
 *
 * All mutations hop to the fleet dispatcher (single-writer contract).
 */
@OptIn(ExperimentalLayoutApi::class)
@Composable
fun SettingsScreen(
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    fleetScope: CoroutineScope,
    /** The rocket's board, connected directly. */
    session: DeviceSession? = null,
    /**
     * The base station.  Both boards are on the one page (user, 2026-12-28:
     * "have one settings menu and what is available depends on what is
     * connected"): what they share on top, the network and the radio link, then
     * the rocket's settings, each a row that opens its page, then the firmware.
     */
    station: DeviceSession? = null,
    // #624: the network identity pair, so a device whose network ID has
    // drifted can be fixed HERE rather than only in Device Manager, which
    // cannot be opened while connected. Nullable so existing call sites and
    // tests compile unchanged; the section simply does not render without them.
    network: AppNetworkStore? = null,
    knownDevices: com.tinkerbug.tinkerrocket.session.KnownDeviceStore? = null,
    // Opens the dashboard's Firmware tool for one of the boards: whatever its
    // flight computer is doing, since an update may be the only way forward.
    // Null (the default) leaves the versions without it.
    onOpenFirmware: ((DeviceSession) -> Unit)? = null,
    /** Opens the dashboard's Frequency Scan, from the radio link's rows; null leaves the row out. */
    onOpenFrequencyScan: (() -> Unit)? = null,
    // #1629: opens the dashboard's six-face accelerometer calibration, the
    // way onOpenFirmware opens its Firmware tool; null leaves the entry out.
    onOpenAccelCal: (() -> Unit)? = null,
    // And the dashboard's magnetometer and gyro calibrations, so Settings lists
    // all three as iOS does; null leaves each entry out.
    onOpenMagCal: (() -> Unit)? = null,
    onOpenGyroCal: (() -> Unit)? = null,
    // #1650: opens the dashboard's test-fire screen for a pyro channel; null
    // leaves the Test Pyro Channel button out.
    onOpenPyroTest: ((Int) -> Unit)? = null,
    /**
     * The rocket whose settings to edit, from its page
     * (docs/plans/rockets-and-devices.md, "Screens").  They are the rocket's
     * whatever is connected: no [session] comes with it, and what belongs to a
     * board is left out.  Null (the dashboard's Settings tab) is the rocket the
     * connected board flies in.
     */
    rocketId: java.util.UUID? = null,
    /** The flight computers connected directly, by hardware ID: when a rocket's boards get what is changed here. */
    links: Map<String, DeviceSession> = emptyMap(),
    /** Shows a back arrow (and takes the system back) when opened from the Rocket screen. */
    onBack: (() -> Unit)? = null,
    /**
     * Opens the Reverse Drift Cast for a rocket (docs/plans/rockets-and-devices.md,
     * "Drift Prediction"): the Flight stabilization section's row.  Null leaves it out.
     */
    onOpenReverseDriftCast: ((java.util.UUID) -> Unit)? = null,
    /**
     * Whole-rocket updates started on this phone: an unfinished one locks the
     * flight computer's settings ([SettingsAccess.FIRMWARE_UPDATING],
     * docs/plans/rocket-firmware-bundle.md).  Null (the default) holds nothing.
     */
    rocketUpdates: com.tinkerbug.tinkerrocket.session.RocketUpdateStore? = null,
) {
    if (onBack != null) androidx.activity.compose.BackHandler(onBack = onBack)
    // The page that is open under this one, if any.
    var place by remember { mutableStateOf<SettingsPlace?>(null) }
    androidx.activity.compose.BackHandler(enabled = place != null) { place = null }
    val profiles by store.profiles.collectAsState()
    val rockets by store.rockets.collectAsState()
    val boards by store.boards.collectAsState()
    val activeId by store.activeId.collectAsState()
    val knownList by (
        knownDevices?.devices ?: kotlinx.coroutines.flow.MutableStateFlow(emptyList())
        ).collectAsState()
    val connected by (
        session?.isConnected ?: kotlinx.coroutines.flow.MutableStateFlow(false)
        ).collectAsState()
    // The flight computer connected directly, and its hardware ID once known.
    val board = session
    val unitId by remember(board) {
        board?.identity?.map { it.unitId }?.distinctUntilChanged() ?: kotlinx.coroutines.flow.flowOf("")
    }.collectAsState(initial = remember(board) { board?.identity?.value?.unitId.orEmpty() })
    // Whose settings: the rocket asked for, else the one the connected board
    // is in.
    val editId = rocketId ?: if (board != null) boards[unitId]?.rocketId else if (station == null) activeId else null
    val active = editId?.let { id -> profiles.firstOrNull { it.id == id } }
    val rocket = editId?.let { id -> rockets.firstOrNull { it.id == id } }
    // A connected board's settings show once it is matched to its rocket:
    // until then they may still change to what it reports.
    val matchedId = if (board != null) rememberMatchedRocketId(syncer, board) else null
    val matched = board == null || !connected || (matchedId != null && matchedId == editId)
    // The same for the pyro channels: the limits of one that fires on the way
    // up may come after the rest.
    val matchedPyroId = if (board != null) rememberMatchedPyroRocketId(syncer, board) else null
    val pyroReady = board == null || !connected || (matchedPyroId != null && matchedPyroId == editId)
    // Its flight computer has said that it has no pyro settings stored.
    val noPyroStored by remember(board) {
        board?.rocketConfig?.map { it?.pyroStoredOnFlightComputer == false }?.distinctUntilChanged()
            ?: kotlinx.coroutines.flow.flowOf(false)
    }.collectAsState(initial = remember(board) { board?.rocketConfig?.value?.pyroStoredOnFlightComputer == false })
    // What the board has (AppEdition.kt): no fin or camera settings for a
    // Beetle, and none at all in the store edition.  A rocket opened from its
    // page shows the Beetle's when it has boards and all are Beetles, else an
    // unknown board's.
    val features = if (rocketId == null) {
        rememberFeatures(session)
    } else {
        AppFeatures.ofRocket(currentEdition, boardsIn(rocketId, boards).keys.map { boardFamily(it, knownList) })
    }
    // #1072: the roll sub-mode to restore when the control mode comes back
    // from Flight stabilization (iOS's savedRollUsesAngle). Null until the operator has
    // switched at least once this visit — the rocket's own value stands then.
    var savedRollUsesAngle by remember(editId) { mutableStateOf<Boolean?>(null) }

    // #361 analog: never subscribe this screen to raw telemetry — the jog
    // gate collects a distinct-until-changed Boolean, so recomposition only
    // happens when the power state actually flips, not at telemetry rate.
    val powerOn by remember(session) {
        session?.telemetry?.map { it.pwrPinOn }?.distinctUntilChanged()
            ?: kotlinx.coroutines.flow.flowOf(false)
    }.collectAsState(initial = false)
    val canJog = session != null && connected && powerOn
    val jogHold = session?.servoTestHold?.collectAsState()?.value

    // Inputs for the device-state gate below. Same distinct-until-changed
    // discipline as powerOn — never subscribe this screen at telemetry rate.
    val hasTelemetry by (
        session?.hasReceivedTelemetry ?: kotlinx.coroutines.flow.MutableStateFlow(false)
        ).collectAsState()
    // The state string, not a per-frame flag: it changes only on a state
    // transition, so this still never recomposes at telemetry rate.
    val rocketState by remember(session) {
        session?.telemetry?.map { it.state }?.distinctUntilChanged()
            ?: kotlinx.coroutines.flow.flowOf("UNKNOWN")
    }.collectAsState(initial = "UNKNOWN")
    // The FC's boot step, for the notice that stands in for its settings while
    // it is not running.  "bt" is fixed per step, so this changes only when the
    // step (or a degraded bit) does.
    val bootNotice by remember(session) {
        session?.telemetry
            ?.map {
                FcBootNotice(it.fcBootStepRaw, it.fcRescue, it.fcNoFlightLoop, it.fcBootStatusLine())
            }
            ?.distinctUntilChanged()
            ?: kotlinx.coroutines.flow.flowOf(FcBootNotice(null, false, false, null))
    }.collectAsState(initial = FcBootNotice(null, false, false, null))

    val haveConfig by remember(session) {
        session?.rocketConfig?.map { it != null }?.distinctUntilChanged()
            ?: kotlinx.coroutines.flow.flowOf(false)
    }.collectAsState(initial = false)
    // #1485: the fastest IMU rate the connected rocket flies. null while there
    // is nothing to go on (not connected, or no readback yet), so a rocket can
    // still be set up offline; a readback without "irmax" is firmware from
    // before the 8k rates.
    val reportedImuRateMax: Int? by remember(session) {
        val f: kotlinx.coroutines.flow.Flow<Int?> =
            session?.rocketConfig
                ?.map { it?.imuRateMaxHz }
                ?.distinctUntilChanged()
                ?: kotlinx.coroutines.flow.flowOf(null)
        f
    }.collectAsState(initial = null)
    val imuRateMaxHz: Int? =
        if (connected && haveConfig) reportedImuRateMax ?: RocketProfile.IMU_RATE_BASELINE_MAX_HZ
        else null
    // The GNSS log setting the rocket reports ("glog", cmd 79): null on
    // firmware that has no such setting, and the receiver its FC found.
    val reportedGnssLog: Int? by remember(session) {
        val f: kotlinx.coroutines.flow.Flow<Int?> =
            session?.rocketConfig
                ?.map { it?.gnssLogSetting }
                ?.distinctUntilChanged()
                ?: kotlinx.coroutines.flow.flowOf(null)
        f
    }.collectAsState(initial = null)
    // The battery type the rocket reports ("bty", cmd 88): null on firmware that
    // has no such setting. And what its telemetry says of the pack.
    val reportedBattery: Int? by remember(session) {
        val f: kotlinx.coroutines.flow.Flow<Int?> =
            session?.rocketConfig
                ?.map { it?.batteryType }
                ?.distinctUntilChanged()
                ?: kotlinx.coroutines.flow.flowOf(null)
        f
    }.collectAsState(initial = null)
    val batteryCode by remember(session) {
        session?.telemetry?.map { it.batteryCode }?.distinctUntilChanged()
            ?: kotlinx.coroutines.flow.flowOf(BatteryCode.PERCENT)
    }.collectAsState(initial = BatteryCode.PERCENT)
    // The GNSS antenna offset the rocket reports ("antk"/"antx"/"anty"/"antz",
    // cmd 81): null on firmware that has no such setting. A Pair, with
    // whether it is the flight computer's own report ("antsrc":"fc") rather
    // than the out computer's copy.
    val antennaReport: Pair<AntennaOffset?, Boolean> by remember(session) {
        val f: kotlinx.coroutines.flow.Flow<Pair<AntennaOffset?, Boolean>> =
            session?.rocketConfig
                ?.map { Pair(it?.antennaOffset, it?.antennaOffsetFromFlightComputer == true) }
                ?.distinctUntilChanged()
                ?: kotlinx.coroutines.flow.flowOf(Pair(null, false))
        f
    }.collectAsState(initial = Pair(null, false))
    val reportedAntenna = antennaReport.first
    val antennaReportedByFc = antennaReport.second
    val fcGnss: String? by remember(session) {
        val f: kotlinx.coroutines.flow.Flow<String?> =
            session?.identity
                ?.map { it.fcGnss }
                ?.distinctUntilChanged()
                ?: kotlinx.coroutines.flow.flowOf(null)
        f
    }.collectAsState(initial = null)
    // A whole-rocket firmware update running on this rocket, or left
    // unfinished: the versions it is judged by and this phone's runs.
    val firmwareIds: Triple<String, String, String> by remember(session) {
        val f: kotlinx.coroutines.flow.Flow<Triple<String, String, String>> =
            session?.identity
                ?.map { Triple(it.unitId, it.firmwareVersion, it.fcFirmwareVersion) }
                ?.distinctUntilChanged()
                ?: kotlinx.coroutines.flow.flowOf(Triple("", "", ""))
        f
    }.collectAsState(initial = Triple("", "", ""))
    val noUpdates = remember { com.tinkerbug.tinkerrocket.session.RocketUpdateStore(directory = null) }
    val updateStore = rocketUpdates ?: noUpdates
    val updateRecords by updateStore.records.collectAsState()
    val updatesRunning by updateStore.running.collectAsState()
    val firmwareUpdateHeld = firmwareIds.first.isNotEmpty() &&
        com.tinkerbug.tinkerrocket.session.RocketUpdatePlan.holdsSettings(
            pending = updateRecords[firmwareIds.first]?.target,
            runActive = firmwareIds.first in updatesRunning,
            runningOc = firmwareIds.second,
            runningFc = firmwareIds.third,
        )
    // The connected rocket's mosaic-G5 or PX100 is logging its detailed data,
    // and that is what holds the IMU at 4k.
    val gnssLogHoldsImuAt4k = connected && haveConfig && (fcGnss == "mosaic-G5" || fcGnss == "PX1105R") &&
        reportedGnssLog == RocketProfile.GNSS_LOG_DETAILED &&
        (imuRateMaxHz ?: RocketProfile.IMU_RATE_BASELINE_MAX_HZ) <= RocketProfile.IMU_RATE_BASELINE_MAX_HZ
    val inflight by remember(session) {
        session?.telemetry?.map { it.state == "INFLIGHT" }?.distinctUntilChanged()
            ?: kotlinx.coroutines.flow.flowOf(false)
    }.collectAsState(initial = false)

    // What was changed here since the rocket's settings were opened, for the
    // note about its other boards.
    var changedHere by remember(editId) { mutableStateOf(emptySet<ConfigGroup>()) }

    // Self-apply (#144), for every control below.
    fun edit(mutate: (RocketProfile) -> RocketProfile) {
        val id = active?.id ?: return
        fleetScope.launch {
            val before = store.settingsOf(id) ?: return@launch
            store.edit(id, mutate = mutate)
            store.settingsOf(id)?.let { changedHere = changedHere + ConfigGroups.changed(before, it) }
        }
    }

    // The board is connected and in no rocket: nothing is read or sent until
    // it is in one, and only what is the board's own can be set.
    val unassigned = board != null && connected && unitId.isNotEmpty() && boards[unitId]?.rocketId == null
    // The dialog about this board: another one that takes its place is not asked about.
    var changingRocket by remember(unitId) { mutableStateOf(false) }
    val focusManager = LocalFocusManager.current
    val unsaved by store.changesUnsaved.collectAsState()

    val homeScroll = rememberScrollState()
    SettingsPage(
        session, editId,
        scroll = if (place == null) homeScroll else remember(place) { androidx.compose.foundation.ScrollState(0) },
        // A rocket's own settings say at the top where a change goes.  Nothing
        // is said of one that could not be saved: the top says that it was not.
        note = if (rocketId == null && board != null && active != null && rocket != null && !unsaved) {
            val sent = changedHere - SettingsLimits.notSent(changedHere, active).map { it.group }.toSet()
            val (connectedNow, others) = boardsIn(rocket.id, boards).keys
                .filter { unit -> unit != unitId && sent.any { it.appliesTo(boardFamily(unit, knownList)) } }
                .partition { it in links }
            BoardText.savedNote(
                rocket.name,
                others = others.map { boardName(it, knownList) },
                othersConnected = connectedNow.map { boardName(it, knownList) },
            )
        } else {
            null
        },
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            val back = if (place != null) ({ place = null }) else onBack
            if (back != null) TextButton(onClick = back) { Text("← Back") }
            Text(
                place?.title ?: if (rocketId != null) "Rocket Settings" else SettingsCopy.TITLE,
                style = MaterialTheme.typography.titleLarge,
            )
        }
        if (session != null || rocketId != null) ChangesUnsavedLine(store)

        // Which of the sections below the rocket can honour right now
        // (core/session SettingsAccess.kt has the rule and why).  The flight
        // computer's settings need it running; the out computer's own radio and
        // network settings and the firmware update do not.  This used to be two
        // early returns that hid everything, the out computer's settings with
        // it, so an FC stuck in its boot locked out the screen around its fix.
        val access = settingsAccess(
            isConnected = session != null && connected,
            isBaseStation = false,
            hasReceivedTelemetry = hasTelemetry,
            pwrPinOn = powerOn,
            state = rocketState,
            bootStepReported = bootNotice.stepRaw != null,
            firmwareUpdateHeld = firmwareUpdateHeld,
        )

        // Whether the rocket's settings can be changed now.  Most of them are
        // FC configuration, and the FC answers none of it until it is running:
        // what the board holds can't be told, and a command the OC's #366 queue
        // HOLDS meanwhile lands much later, out of order, or not at all. The
        // rule, with the #377 and base-station scopes that keep it from locking
        // a healthy rocket, is settingsAccess() in core/session
        // SettingsAccess.kt, shared with iOS through
        // tests_cpp/fixtures/app_behavior/settings_access.json.
        val ready = active != null && rocket != null && matched && access.allowsFlightComputerSettings
        // What this rocket has (AppEdition.kt): no Control without fin servos,
        // no Camera without a camera port. Not either before a connected board
        // has said what it is. Calibration is a board's own.
        fun isShown(group: RocketSettingsGroup) = when (group) {
            RocketSettingsGroup.CONTROL -> features.finControl && (ready || features.board != null)
            RocketSettingsGroup.CAMERA -> features.camera && (ready || features.board != null)
            RocketSettingsGroup.CALIBRATION -> rocketId == null
            else -> true
        }
        // Greyed while the flight computer can't take its settings: the notice
        // above says why. The recovery never leaves the app, and the
        // calibrations' page says for itself what the board needs.
        fun canOpen(group: RocketSettingsGroup) = when (group) {
            RocketSettingsGroup.RECOVERY -> true
            RocketSettingsGroup.CALIBRATION ->
                access == SettingsAccess.FULL || access == SettingsAccess.ROCKET_OFF
            else -> ready
        }
        @Composable
        fun GroupRow(group: RocketSettingsGroup) = ValueRow(
            group.title,
            if (group == RocketSettingsGroup.BATTERY && active != null) {
                (BatteryType.of(active.batteryType) ?: BatteryType.LIPO).label
            } else {
                ""
            },
            enabled = canOpen(group),
        ) { place = SettingsPlace.Group(group) }

        // ── The page itself ──────────────────────────────────────────────
        val open = place
        if (open == null) {
            if (rocketId == null) {
                // First: 2026-12-11, a rocket on 153 and a base station on 240,
                // and the user found the fix only by scrolling past every LoRa
                // section.
                if (network != null && knownDevices != null && (board != null || station != null)) {
                    NetworkSection(board, station, network, knownDevices, store)
                }
                key(station) {
                    if (station != null) {
                        RadioLinkSection(station, board, inflight, { place = SettingsPlace.Region }, onOpenFrequencyScan)
                    } else if (board != null) {
                        RocketRadioSection(board, inflight) { place = SettingsPlace.Region }
                    }
                }
            }
            when {
                rocketId != null && (active == null || rocket == null) -> Text("This rocket was deleted.")
                rocketId != null && active != null && rocket != null -> {
                    Section(SettingsCopy.ROCKET) {
                        Text(rocket.name, style = MaterialTheme.typography.titleSmall)
                        val inRocket = boardsIn(rocketId, boards)
                        if (inRocket.isNotEmpty()) {
                            val names = inRocket.keys.joinToString { boardName(it, knownList) }
                            Caption(if (inRocket.size == 1) "Board: $names" else "Boards: $names")
                        }
                        RocketNotes(active, inRocket, knownList, links, syncer)
                    }
                    Rows { RocketSettingsGroup.entries.filter(::isShown).forEach { GroupRow(it) } }
                }
                board == null && station == null -> Text(
                    "No rocket settings yet. Connect a board or add a rocket on the front page.",
                    style = MaterialTheme.typography.bodyMedium,
                )
                // Which rocket the base station hears is on the dashboard.
                board == null -> Section(SettingsCopy.ROCKET) {
                    val heard = station?.remoteRockets?.collectAsState()?.value.orEmpty().isNotEmpty()
                    Caption(SettingsCopy.notConnected(heard))
                }
                unassigned -> {
                    Section("Which rocket is ${boardName(unitId, knownList)} in?") {
                        Caption(erasedText(unitId, store) ?: BoardText.NO_ROCKET)
                        OutlinedButton(onClick = { changingRocket = true }) { Text("Choose rocket…") }
                    }
                    // What is the board's own, whichever rocket it goes in. Its
                    // page says when the flight computer is off.
                    if (access != SettingsAccess.ROCKET_OFF) AccessNotice(access, bootNotice)
                    Rows { GroupRow(RocketSettingsGroup.CALIBRATION) }
                }
                else -> {
                    // A board flies in one rocket; the Rockets screen is where
                    // rockets are added, renamed and deleted.
                    if (rocket != null) {
                        Section(SettingsCopy.ROCKET) {
                            SummaryRow("Current Rocket", rocket.name)
                            SummaryRow("Board", boardName(unitId, knownList))
                            if (connected) {
                                OutlinedButton(onClick = { changingRocket = true }) { Text("Change rocket…") }
                            }
                        }
                    }
                    RocketSyncSection(
                        syncer = syncer, session = board, rocketName = rocket?.name, fleetScope = fleetScope,
                        canSendAll = matched, knownDevices = knownDevices,
                    )
                    AccessNotice(access, bootNotice)
                    if (rocket != null) {
                        Rows { RocketSettingsGroup.entries.filter(::isShown).forEach { GroupRow(it) } }
                    }
                }
            }
            if (changingRocket && board != null) {
                ChangeRocketDialog(
                    board = rememberBoardToMove(board, syncer),
                    store = store,
                    fleetScope = fleetScope,
                    asks = unassigned,
                    onDone = { changingRocket = false },
                )
            }
            // #974: which build is this?  With the boards' versions, and
            // readable with nothing connected, too: that is the state someone is
            // in when they are trying to work out what is installed.
            if (rocketId == null && (board != null || station != null)) {
                Section(SettingsCopy.FIRMWARE) {
                    board?.let { FirmwareRow(SettingsCopy.ROCKET, it, onOpenFirmware) }
                    station?.let { FirmwareRow(SettingsCopy.BASE_STATION, it, onOpenFirmware) }
                    SummaryRow("App Build", APP_BUILD)
                    if (onOpenFirmware != null) Caption(SettingsCopy.FIRMWARE_FOOTER)
                }
            } else {
                Caption("Build $APP_BUILD")
            }
            return@SettingsPage
        }

        // ── The pages under it ───────────────────────────────────────────
        if (open == SettingsPlace.Region) {
            LoraRegionPage(station, board, inflight)
            return@SettingsPage
        }
        val group = (open as SettingsPlace.Group).group
        // Its board is gone, or the rocket: there is nothing left to change.
        if (rocketId == null && board == null || active == null && group != RocketSettingsGroup.CALIBRATION) {
            LaunchedEffect(Unit) { place = null }
            return@SettingsPage
        }
        if (group == RocketSettingsGroup.CALIBRATION) {
            if (board != null && canOpen(group)) {
                CalibrationSection(board, connected, powerOn, onOpenMagCal, onOpenAccelCal, onOpenGyroCal)
            } else {
                AccessNotice(access, bootNotice)
            }
            return@SettingsPage
        }
        if (active == null || rocket == null) return@SettingsPage
        // The rocket's own values, whatever the flight computer is doing.
        if (group == RocketSettingsGroup.RECOVERY) {
            AppOnlySections(rocket, store, fleetScope)
            return@SettingsPage
        }
        if (!ready) {
            if (board != null) {
                RocketSyncSection(
                    syncer = syncer, session = board, rocketName = rocket.name, fleetScope = fleetScope,
                    canSendAll = matched, knownDevices = knownDevices,
                )
            }
            AccessNotice(access, bootNotice)
            return@SettingsPage
        }

        if (group == RocketSettingsGroup.BATTERY) {
            // ── Battery (iOS twin, under the rate) ────────────
            BatteryTypeSection(
                active.batteryType, connected, haveConfig, reportedBattery != null, inflight,
                if (connected) batteryCode else BatteryCode.PERCENT, features.board,
            ) { v -> edit { it.copy(batteryType = v) } }
        }

        if (group == RocketSettingsGroup.SENSORS) {
            // ── IMU Mounting (iOS twin; raw-int field replaced
            //    by the iOS pickers on the 2026-08-09 design pass) ─────────────
            Section("IMU Mounting") {
                val auto = active.imuOrientSetting == 0xFF
                // iOS: switching to auto stashes the manual code and restores it
                // on the way back.
                var savedOrientCode by remember { mutableStateOf<Int?>(null) }
                SegmentedPicker(listOf("Manual", "Pad auto-detect"), if (auto) 1 else 0) { i ->
                    if (i == 1 && !auto) {
                        savedOrientCode = active.imuOrientSetting
                        edit { it.copy(imuOrientSetting = 0xFF) }
                    } else if (i == 0 && auto) {
                        val restore = savedOrientCode ?: 0
                        edit { it.copy(imuOrientSetting = restore) }
                    }
                }
                if (!auto) {
                    val code = active.imuOrientSetting.coerceIn(0, 23)
                    // The axes the nose axis is one of, as the six-face screen
                    // shows them (user 2026-12-27).
                    BoardAxes(features)
                    FieldRow {
                        DropdownField(
                            "Nose axis", listOf("+X", "-X", "+Y", "-Y", "+Z", "-Z"), code / 4,
                            { a -> edit { it.copy(imuOrientSetting = a * 4 + code % 4) } },
                        )
                        // Fins only (AppFeatures.finControl): with none, the
                        // clocking lines nothing up; the stored value is kept.
                        if (features.finControl) {
                            DropdownField(
                                "Fin clocking", listOf("0°", "90°", "180°", "270°"), code % 4,
                                { c -> edit { it.copy(imuOrientSetting = (code / 4) * 4 + c) } },
                            )
                        }
                    }
                    Caption(mountingCaption(manual = true, finControl = features.finControl))
                } else {
                    Caption(mountingCaption(manual = false, finControl = features.finControl))
                }
                session?.let { ActiveOrientRow(it) }
            }

            // ── IMU Logging Rate (iOS twin) ───────────────────
            Section("IMU Logging Rate") {
                // #1485: six choices no longer fit a segmented row, so a menu. The
                // 8k ones only where the rocket can fly them, plus whatever is
                // already set so the field never reads "?".
                val shown = IMU_RATE_CHOICES.filter { (_, setting) ->
                    setting == active.imuRateHz ||
                        imuRateMaxHz?.let { RocketProfile.imuRatePeakHz(setting) <= it } ?: true
                }
                DropdownField(
                    "Rate", shown.map { it.first }, shown.indexOfFirst { it.second == active.imuRateHz },
                    { i -> edit { it.copy(imuRateHz = shown[i].second) } },
                )
                Caption(imuRateCaption(active.imuRateHz, imuRateMaxHz, gnssLogHoldsImuAt4k))
            }

            // ── GNSS Logging (iOS twin, under the rate) ───────
            // A Beetle's receiver is always its PX100, connected or not.
            val gnssReceiver = if (connected) fcGnss else if (features.board == BoardFamily.BEETLE) "PX1105R" else null
            val gnssReaches8k = if (connected) (imuRateMaxHz ?: 0) >= 7680 else features.board == BoardFamily.BEETLE
            // Not for a u-blox: it sends no raw data, so the setting does nothing.
            if (gnssLogSectionShown(gnssReceiver)) {
                GnssLogSection(active.gnssLogSetting, connected, haveConfig, reportedGnssLog, gnssReceiver, gnssReaches8k, inflight) { v ->
                    edit { it.copy(gnssLogSetting = v) }
                }
            }

            // ── GNSS Antenna Offset (iOS twin, under the log) ─
            // Not on the Beetle: its antenna offset is built in (AppFeatures).
            if (features.antennaOffsetSetting) {
                AntennaOffsetSection(
                    active.antennaOffset, connected, haveConfig, reportedAntenna, antennaReportedByFc, fcGnss, inflight,
                    refusal = SettingsLimits.refusedText(ConfigGroup.ANTENNA_OFFSET, active),
                ) { o -> edit { it.withAntennaOffset(o) } }
            }
        }

        // Boards with a camera port only (AppFeatures.camera).
        if (group == RocketSettingsGroup.CAMERA && features.camera) {
            // ── Camera (iOS Camera tab; raw-int field replaced by the picker) ─
            Section("Camera") {
                SegmentedPicker(listOf("None", "GoPro", "RunCam"), active.cameraType.coerceIn(0, 2)) { i ->
                    edit { it.copy(cameraType = i) }
                }
                Caption(
                    when (active.cameraType) {
                        1 -> "Triggers the GoPro through its shutter pin."
                        2 -> "Controls the RunCam over its serial port."
                        else -> "No camera connected."
                    },
                )
            }
        }

        // Boards with fin servos only (AppFeatures.finControl): servo control
        // through flight stabilization all reach the fins through the servo driver.
        if (group == RocketSettingsGroup.CONTROL && features.finControl) {
            // ── Servo control ────────────────────────────────────────────────
            // The master switch for every control setting below it, so it leads
            // the block instead of sitting mid-way down a mixed "Rocket" section
            // (iOS Control-tab twin).
            val servoOn = active.servoControlEnabled
            Section("Servo control") {
                ToggleRow("Servo control", servoOn) { v ->
                    edit { it.copy(servoControlEnabled = v) }
                }
                Caption(
                    if (servoOn) {
                        "The flight computer drives the fin servos and uses the settings below."
                    } else {
                        "The fins never move: no roll control, flight stabilization or bench jog. The " +
                            "settings below are kept but do nothing."
                    },
                )
            }

            // ── PID ──────────────────────────────────────────────────────────
            FinSection("PID", active, ConfigGroup.PID) {
                FieldRow {
                    NumField("Kp", fmt(active.pidKp)) { s ->
                        s.toFloatOrNull()?.let { v -> edit { it.copy(pidKp = v) } }
                    }
                    NumField("Ki", fmt(active.pidKi)) { s ->
                        s.toFloatOrNull()?.let { v -> edit { it.copy(pidKi = v) } }
                    }
                    NumField("Kd", fmt(active.pidKd)) { s ->
                        s.toFloatOrNull()?.let { v -> edit { it.copy(pidKd = v) } }
                    }
                }
                FieldRow {
                    NumField("Min Deflection °", fmt(active.pidMinCmd)) { s ->
                        s.toFloatOrNull()?.let { v -> edit { it.copy(pidMinCmd = v) } }
                    }
                    NumField("Max Deflection °", fmt(active.pidMaxCmd)) { s ->
                        s.toFloatOrNull()?.let { v -> edit { it.copy(pidMaxCmd = v) } }
                    }
                }
                RefusedLine(SettingsLimits.refusedText(ConfigGroup.PID, active))
                ToggleRow("Gain schedule", active.gainScheduleEnabled) { v ->
                    edit { it.copy(gainScheduleEnabled = v) }
                }
                Caption(
                    "Scales the gains by (V_ref/V)² to keep fin authority steady as speed " +
                        "changes. Off uses fixed gains.",
                )
            }

            // ── Roll control (iOS Control-tab "Roll Control" section) ────────
            FinSection("Roll control", active, ConfigGroup.ROLL_CONTROL) {
                // #1072: iOS makes this a top-level CONTROL MODE — Roll Control
                // or Flight stabilization — because the two are exclusive in the firmware:
                // flight stabilization rate-nulls roll in every phase, so settings with
                // both on describe a flight the rocket will not fly. Android
                // had two independent toggles, so the operator could ask for
                // both and get neither explanation. Switching to Flight stabilization
                // stashes the roll sub-mode and restores it on the way back,
                // exactly as controlModeBinding does.
                SegmentedPicker(
                    listOf("Roll control", "Flight stabilization"),
                    if (active.flightStabilizationEnabled) 1 else 0,
                ) { i ->
                    if (i == 1) {
                        savedRollUsesAngle = active.useAngleControl
                        edit { it.copy(flightStabilizationEnabled = true, useAngleControl = false) }
                    } else {
                        val restore = savedRollUsesAngle
                        edit {
                            it.copy(
                                flightStabilizationEnabled = false,
                                useAngleControl = restore ?: it.useAngleControl,
                            )
                        }
                    }
                }
                Caption(
                    if (active.flightStabilizationEnabled) {
                        "Flight stabilization steers pitch and yaw. Roll is held at zero spin; the roll " +
                            "profile is ignored."
                    } else {
                        "The fins hold zero roll or track a roll profile. No flight stabilization."
                    },
                )
                // The picker is the rocket's setting; this is what the flight
                // computer holds.
                if (session != null) {
                    FlightStabilizationStateLine(rememberFlightStabilizationStateCheck(session, active))
                }
                ToggleRow(
                    "Angle control",
                    active.useAngleControl,
                    enabled = !active.flightStabilizationEnabled,
                ) { v ->
                    edit { it.copy(useAngleControl = v) }
                }
                Caption(
                    if (active.useAngleControl) {
                        "Fins track the roll profile below."
                    } else {
                        "Fins hold zero roll rate."
                    },
                )
                // Refused, they show without Angle control, too: roll control
                // is not sent until they are changed.
                if (active.useAngleControl ||
                    refusedFor(ConfigGroup.ROLL_CONTROL) { copy(kpAngle = active.kpAngle, rateCapDps = active.rateCapDps) }
                ) {
                    FieldRow {
                        NumField("Angle Gain (Kp)", fmt(active.kpAngle)) { s ->
                            s.toFloatOrNull()?.let { v -> edit { it.copy(kpAngle = v) } }
                        }
                        NumField("Rate Cap °/s", fmt(active.rateCapDps)) { s ->
                            s.toFloatOrNull()?.let { v -> edit { it.copy(rateCapDps = v) } }
                        }
                    }
                }
                NumField(
                    "Activation Delay ms", active.rollDelayMs.toString(), Modifier.fillMaxWidth(),
                    range = WireBounds.U16,
                ) { s ->
                    s.toIntOrNull()?.let { v -> edit { it.copy(rollDelayMs = v) } }
                }
                Caption("Time after launch before control starts. Fins stay neutral until then.")
                NumField("Activation Speed m/s", fmt(active.rollMinSpeedMps), Modifier.fillMaxWidth()) { s ->
                    // Clamped to the firmware's accepted range: the rocket
                    // rejects anything above it, and a gate that never opens
                    // means no roll control for the whole flight.
                    s.toFloatOrNull()?.let { v ->
                        edit {
                            it.copy(rollMinSpeedMps = v.coerceIn(0f, 300f))
                        }
                    }
                }
                Caption(
                    "Airspeed needed before control starts, since fins have little authority at " +
                        "low speed. Both this and the Activation Delay must be met. 0 turns it off.",
                )
                NumField("Anti-Windup °/s", fmt(active.integralSepThreshold), Modifier.fillMaxWidth()) { s ->
                    s.toFloatOrNull()?.let { v -> edit { it.copy(integralSepThreshold = v) } }
                }
                Caption(
                    "The PID's integral term pauses while roll-rate error is above this, to avoid " +
                        "windup at launch. 0 turns it off.",
                )
                RefusedLine(SettingsLimits.refusedText(ConfigGroup.ROLL_CONTROL, active))
            }

            // ── Servo ────────────────────────────────────────────────────────
            FinSection("Servo", active, ConfigGroup.SERVO) {
                FieldRow {
                    NumField(
                        "Bias 1", active.servoBias1.toString(),
                        range = WireBounds.I16,
                    ) { s ->
                        s.toIntOrNull()?.let { v -> edit { it.copy(servoBias1 = v) } }
                    }
                    NumField(
                        "Bias 2", active.servoBias2.toString(),
                        range = WireBounds.I16,
                    ) { s ->
                        s.toIntOrNull()?.let { v -> edit { it.copy(servoBias2 = v) } }
                    }
                    NumField(
                        "Bias 3", active.servoBias3.toString(),
                        range = WireBounds.I16,
                    ) { s ->
                        s.toIntOrNull()?.let { v -> edit { it.copy(servoBias3 = v) } }
                    }
                    NumField(
                        "Bias 4", active.servoBias4.toString(),
                        range = WireBounds.I16,
                    ) { s ->
                        s.toIntOrNull()?.let { v -> edit { it.copy(servoBias4 = v) } }
                    }
                }
                FieldRow {
                    NumField(
                        "Frequency Hz", active.servoHz.toString(),
                        range = WireBounds.I16,
                    ) { s ->
                        s.toIntOrNull()?.let { v -> edit { it.copy(servoHz = v) } }
                    }
                    // #449: travel is the editable quantity; fin angles derive.
                    NumField("Fin Travel °", fmt(active.finTravelDeg)) { s ->
                        s.toFloatOrNull()?.let { v -> edit { it.copy(finTravelDeg = v) } }
                    }
                }
                FieldRow {
                    NumField(
                        "Min Pulse µs", active.servoMinUs.toString(),
                        range = WireBounds.I16,
                    ) { s ->
                        s.toIntOrNull()?.let { v -> edit { it.copy(servoMinUs = v) } }
                    }
                    NumField(
                        "Max Pulse µs", active.servoMaxUs.toString(),
                        range = WireBounds.I16,
                    ) { s ->
                        s.toIntOrNull()?.let { v -> edit { it.copy(servoMaxUs = v) } }
                    }
                }
                RefusedLine(SettingsLimits.refusedText(ConfigGroup.SERVO, active))
            }

            // ── Fin layout (cmd 66) ──────────────────────────────────────────
            FinSection("Fin layout", active) {
                FinLayoutEditor(
                    ringMode = active.finRingMode,
                    servoAtSlot = active.finServoAtSlot,
                    reverse = active.finReverse,
                    rollReverse = active.finRollReverse,
                    canJog = canJog,
                    jogHold = jogHold,
                    finMinDeg = active.finMinDeg,
                    finMaxDeg = active.finMaxDeg,
                    onSetRingMode = { v -> edit { it.copy(finRingMode = v) } },
                    onSetServoAtSlot = { v -> edit { it.copy(finServoAtSlot = v) } },
                    onSetReverse = { v -> edit { it.copy(finReverse = v) } },
                    onSetRollReverse = { v -> edit { it.copy(finRollReverse = v) } },
                    onJogAngles = session?.let { it::sendServoTest },
                    onJogStop = { session?.sendServoTestStop() },
                )
                // The jog is a servo test.
                val refusal = session?.startRefusal?.collectAsState()?.value
                StartRefusedCaption(refusal?.takeIf { it.test == StartRefusal.Test.SERVO_TEST })
            }

            // ── Roll profile (cmd 26; Clear sends no waypoints) ──────────────
            FinSection("Roll profile", active, ConfigGroup.ROLL_PROFILE) {
                Text(
                    "The roll angle ramps between waypoints. Before the first, roll rate " +
                        "is held at zero; after the last, its angle is held. To hold an " +
                        "angle, give two waypoints in a row the same angle.",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                active.rollWaypoints.forEachIndexed { i, wp ->
                    Row(
                        Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(8.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text("WP ${i + 1}", style = MaterialTheme.typography.bodySmall)
                        FieldRow(Modifier.weight(1f)) {
                            NumField("Time s", fmt(wp.timeSeconds)) { s ->
                                s.toFloatOrNull()?.let { v ->
                                    edit { p ->
                                        p.copy(
                                            rollWaypoints = p.rollWaypoints.mapIndexed { j, w ->
                                                if (j == i) w.copy(timeSeconds = v) else w
                                            },
                                        )
                                    }
                                }
                            }
                            NumField("Angle °", fmt(wp.angleDeg)) { s ->
                                s.toFloatOrNull()?.let { v ->
                                    edit { p ->
                                        p.copy(
                                            rollWaypoints = p.rollWaypoints.mapIndexed { j, w ->
                                                if (j == i) w.copy(angleDeg = v) else w
                                            },
                                        )
                                    }
                                }
                            }
                        }
                        TextButton(onClick = {
                            // What is being typed goes in the waypoint it
                            // was typed for, before those below move up.
                            focusManager.clearFocus()
                            edit { p ->
                                p.copy(rollWaypoints = p.rollWaypoints.filterIndexed { j, _ -> j != i })
                            }
                        }) { Text("✕") }
                    }
                }
                RefusedLine(SettingsLimits.refusedText(ConfigGroup.ROLL_PROFILE, active))
                FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    if (active.rollWaypoints.size < 8) {
                        OutlinedButton(onClick = {
                            val t = (active.rollWaypoints.lastOrNull()?.timeSeconds ?: -1f) + 1f
                            edit { p ->
                                p.copy(
                                    rollWaypoints = p.rollWaypoints +
                                        ProfileRollWaypoint(timeSeconds = t, angleDeg = 0f),
                                )
                            }
                        }) { Text("Add Waypoint") }
                    }
                    if (active.rollWaypoints.isNotEmpty()) {
                        OutlinedButton(onClick = { edit { it.copy(rollWaypoints = emptyList()) } }) {
                            Text("Clear Roll Profile")
                        }
                    }
                }
            }

            // ── Flight stabilization ─────────────────────────────────────────────────────
            // #1072: the law selector and its per-law tuning were missing
            // entirely, so station-keeping was reachable on Android only by
            // adopting a rocket already configured that way — and once
            // adopted, its two gains could not be edited. The syncer has
            // always SENT every field; only the controls were absent.
            FinSection("Flight stabilization", active, ConfigGroup.FLIGHT_STABILIZATION) {
                val refused = SettingsLimits.refusedText(ConfigGroup.FLIGHT_STABILIZATION, active)
                // Refused, they show with flight stabilization off, too: that is not
                // sent either until they are changed.
                if (active.flightStabilizationEnabled || refused != null) {
                    SegmentedPicker(
                        listOf("Proportional Nav", "Station-Keep"),
                        active.pnFlightStabilizationLaw.coerceIn(0, 1),
                    ) { i ->
                        edit { it.copy(pnFlightStabilizationLaw = i) }
                    }
                    Caption(
                        "Station-Keep holds the rocket over the aim point. Proportional Nav " +
                            "steers toward a target altitude.",
                    )
                    // The aim point for a landing target, from forecast
                    // winds; seeded from this rocket, reachable offline
                    // too.
                    if (onOpenReverseDriftCast != null) {
                        NavRow(
                            title = "Reverse Drift Cast",
                            caption = "Aim point for a landing target, from forecast winds.",
                            onClick = { onOpenReverseDriftCast(rocket.id) },
                        )
                    }
                    // Per-law tuning. The other law's values stay in the
                    // settings and keep going out on the wire, so switching
                    // laws never zeroes its tune (iOS flightStabilizationLawFields).
                    // They show, too, while the rocket would refuse them.
                    if (active.pnFlightStabilizationLaw == 0 ||
                        refusedFor(ConfigGroup.FLIGHT_STABILIZATION) {
                            copy(pnTargetAltM = active.pnTargetAltM, pnNavGain = active.pnNavGain)
                        }
                    ) {
                        FieldRow {
                            NumField("Target Altitude m", fmt(active.pnTargetAltM)) { s ->
                                s.toFloatOrNull()?.let { v -> edit { it.copy(pnTargetAltM = v) } }
                            }
                            NumField("Nav Gain (N)", fmt(active.pnNavGain)) { s ->
                                s.toFloatOrNull()?.let { v -> edit { it.copy(pnNavGain = v) } }
                            }
                        }
                        Caption(
                            "Aim-point height above the pad. Set it near or just above " +
                                "expected apogee; much higher weakens flight stabilization.",
                        )
                    }
                    if (active.pnFlightStabilizationLaw != 0 ||
                        refusedFor(ConfigGroup.FLIGHT_STABILIZATION) {
                            copy(pnKpPos = active.pnKpPos, pnKdVel = active.pnKdVel)
                        }
                    ) {
                        FieldRow {
                            NumField("Pos Gain (kp) 1/s²", fmt(active.pnKpPos)) { s ->
                                s.toFloatOrNull()?.let { v -> edit { it.copy(pnKpPos = v) } }
                            }
                            NumField("Vel Gain (kd) 1/s", fmt(active.pnKdVel)) { s ->
                                s.toFloatOrNull()?.let { v -> edit { it.copy(pnKdVel = v) } }
                            }
                        }
                    }
                    FieldRow {
                        NumField("Max Accel m/s²", fmt(active.pnMaxAccel)) { s ->
                            s.toFloatOrNull()?.let { v -> edit { it.copy(pnMaxAccel = v) } }
                        }
                        NumField("Max Fin °", fmt(active.pnMaxFinDeg)) { s ->
                            s.toFloatOrNull()?.let { v -> edit { it.copy(pnMaxFinDeg = v) } }
                        }
                    }
                    FieldRow {
                        NumField("Min Speed m/s", fmt(active.pnMinSpeed)) { s ->
                            s.toFloatOrNull()?.let { v -> edit { it.copy(pnMinSpeed = v) } }
                        }
                        NumField("Accel→Fin °", fmt(active.pnAccelToFin)) { s ->
                            s.toFloatOrNull()?.let { v -> edit { it.copy(pnAccelToFin = v) } }
                        }
                    }
                    Caption(
                        "Starts once the Activation Delay and Activation Speed under Roll control are " +
                            "both met, not at burnout.",
                    )
                    // Both laws. Clamped to what the flight computer takes,
                    // (0, 60]: it keeps its old limit for anything else.
                    FieldRow {
                        NumField("Tilt limit, boost (°)", fmt(active.pnTiltLimitBoostDeg)) { s ->
                            s.toFloatOrNull()?.takeIf { it.isFinite() }?.let { v ->
                                edit { it.copy(pnTiltLimitBoostDeg = v.coerceIn(1f, 60f)) }
                            }
                        }
                        NumField("Tilt limit, coast (°)", fmt(active.pnTiltLimitCoastDeg)) { s ->
                            s.toFloatOrNull()?.takeIf { it.isFinite() }?.let { v ->
                                edit { it.copy(pnTiltLimitCoastDeg = v.coerceIn(1f, 60f)) }
                            }
                        }
                    }
                    Caption(
                        "Flight stabilization shuts off for the rest of the flight if the rocket tilts " +
                            "past this from vertical. Boost is before burnout, coast after. 1–60°.",
                    )
                } else {
                    Caption("Set the control mode above to Flight stabilization to use this.")
                }
                RefusedLine(refused)
            }
        }

        // ── Pyro (config only — ARMING stays an explicit dashboard action).
        //    iOS form: one section per channel, trigger picker + unit-aware
        //    value + continuity test controls.  As the syncer sends an edit
        //    it shows it in the rocketConfig mirror too, so the dashboard
        //    tiles update without a readback. ──────────────────────────────
        if (group != RocketSettingsGroup.PYRO) return@SettingsPage
        if (!pyroReady) {
            Section("Pyro Channels") { Caption(ActiveRocketSyncer.SyncState.Reading.text.orEmpty()) }
            return@SettingsPage
        }
        // Four channels off that nobody set are only the default, and nothing
        // else here can say that they are what the rocket's boards are to have.
        // Of a connected board not before its flight computer has said that it
        // has none stored: they are read from it otherwise.
        val notSet = when {
            ConfigGroup.PYRO in active.ownedGroups -> null
            rocketId != null ->
                "Not set yet: the next board keeps its own channels. Changing one channel sets all four as shown."
            noPyroStored ->
                "Not set yet: the flight computer has none stored. Changing one channel sets all four as shown."
            else -> null
        }
        if (notSet != null) {
            Section("Pyro Channels") {
                Caption(notSet)
                OutlinedButton(onClick = {
                    fleetScope.launch { store.edit(active.id, own = setOf(ConfigGroup.PYRO)) { it } }
                }) { Text("Use These Pyro Settings") }
            }
        }
        PyroChannelSection(
            1, active.pyro1Enabled, active.pyro1TriggerMode, active.pyro1TriggerValue,
            active.pyro1MaxTiltDeg, active.pyro1MaxTiltEverDeg,
            active.pyro1MinHeightM, active.pyro1MinClimbMps,
            active.pyro1UntilTiltOn, active.pyro1UntilTiltDeg, active.pyro1UntilMaxDelayS, session,
            onTestFire = onOpenPyroTest,
            onEnabled = { v ->
                edit { it.copy(pyro1Enabled = v) }
            },
            onMode = { v ->
                edit { it.copy(pyro1TriggerMode = v) }
            },
            onValue = { v ->
                edit { it.copy(pyro1TriggerValue = v) }
            },
            onTilt = { v ->
                edit { it.copy(pyro1MaxTiltDeg = v) }
            },
            onTiltEver = { v ->
                edit { it.copy(pyro1MaxTiltEverDeg = v) }
            },
            onMinHeight = { v ->
                edit { it.copy(pyro1MinHeightM = v) }
            },
            onMinClimb = { v ->
                edit { it.copy(pyro1MinClimbMps = v) }
            },
            onUntilOn = { v ->
                edit {
                    it.copy(
                        pyro1UntilTiltOn = v,
                        pyro1UntilMaxDelayS = PyroTriggerRule.untilMaxDelayOnSwitch(
                            v, it.pyro1UntilMaxDelayS, it.pyro1TriggerValue,
                        ),
                    )
                }
            },
            onUntilTilt = { v ->
                edit { it.copy(pyro1UntilTiltDeg = v) }
            },
            onUntilMax = { v ->
                edit { it.copy(pyro1UntilMaxDelayS = v) }
            },
        )
        PyroChannelSection(
            2, active.pyro2Enabled, active.pyro2TriggerMode, active.pyro2TriggerValue,
            active.pyro2MaxTiltDeg, active.pyro2MaxTiltEverDeg,
            active.pyro2MinHeightM, active.pyro2MinClimbMps,
            active.pyro2UntilTiltOn, active.pyro2UntilTiltDeg, active.pyro2UntilMaxDelayS, session,
            onTestFire = onOpenPyroTest,
            onEnabled = { v ->
                edit { it.copy(pyro2Enabled = v) }
            },
            onMode = { v ->
                edit { it.copy(pyro2TriggerMode = v) }
            },
            onValue = { v ->
                edit { it.copy(pyro2TriggerValue = v) }
            },
            onTilt = { v ->
                edit { it.copy(pyro2MaxTiltDeg = v) }
            },
            onTiltEver = { v ->
                edit { it.copy(pyro2MaxTiltEverDeg = v) }
            },
            onMinHeight = { v ->
                edit { it.copy(pyro2MinHeightM = v) }
            },
            onMinClimb = { v ->
                edit { it.copy(pyro2MinClimbMps = v) }
            },
            onUntilOn = { v ->
                edit {
                    it.copy(
                        pyro2UntilTiltOn = v,
                        pyro2UntilMaxDelayS = PyroTriggerRule.untilMaxDelayOnSwitch(
                            v, it.pyro2UntilMaxDelayS, it.pyro2TriggerValue,
                        ),
                    )
                }
            },
            onUntilTilt = { v ->
                edit { it.copy(pyro2UntilTiltDeg = v) }
            },
            onUntilMax = { v ->
                edit { it.copy(pyro2UntilMaxDelayS = v) }
            },
        )
        PyroChannelSection(
            3, active.pyro3Enabled, active.pyro3TriggerMode, active.pyro3TriggerValue,
            active.pyro3MaxTiltDeg, active.pyro3MaxTiltEverDeg,
            active.pyro3MinHeightM, active.pyro3MinClimbMps,
            active.pyro3UntilTiltOn, active.pyro3UntilTiltDeg, active.pyro3UntilMaxDelayS, session,
            onTestFire = onOpenPyroTest,
            onEnabled = { v ->
                edit { it.copy(pyro3Enabled = v) }
            },
            onMode = { v ->
                edit { it.copy(pyro3TriggerMode = v) }
            },
            onValue = { v ->
                edit { it.copy(pyro3TriggerValue = v) }
            },
            onTilt = { v ->
                edit { it.copy(pyro3MaxTiltDeg = v) }
            },
            onTiltEver = { v ->
                edit { it.copy(pyro3MaxTiltEverDeg = v) }
            },
            onMinHeight = { v ->
                edit { it.copy(pyro3MinHeightM = v) }
            },
            onMinClimb = { v ->
                edit { it.copy(pyro3MinClimbMps = v) }
            },
            onUntilOn = { v ->
                edit {
                    it.copy(
                        pyro3UntilTiltOn = v,
                        pyro3UntilMaxDelayS = PyroTriggerRule.untilMaxDelayOnSwitch(
                            v, it.pyro3UntilMaxDelayS, it.pyro3TriggerValue,
                        ),
                    )
                }
            },
            onUntilTilt = { v ->
                edit { it.copy(pyro3UntilTiltDeg = v) }
            },
            onUntilMax = { v ->
                edit { it.copy(pyro3UntilMaxDelayS = v) }
            },
        )
        PyroChannelSection(
            4, active.pyro4Enabled, active.pyro4TriggerMode, active.pyro4TriggerValue,
            active.pyro4MaxTiltDeg, active.pyro4MaxTiltEverDeg,
            active.pyro4MinHeightM, active.pyro4MinClimbMps,
            active.pyro4UntilTiltOn, active.pyro4UntilTiltDeg, active.pyro4UntilMaxDelayS, session,
            onTestFire = onOpenPyroTest,
            onEnabled = { v ->
                edit { it.copy(pyro4Enabled = v) }
            },
            onMode = { v ->
                edit { it.copy(pyro4TriggerMode = v) }
            },
            onValue = { v ->
                edit { it.copy(pyro4TriggerValue = v) }
            },
            onTilt = { v ->
                edit { it.copy(pyro4MaxTiltDeg = v) }
            },
            onTiltEver = { v ->
                edit { it.copy(pyro4MaxTiltEverDeg = v) }
            },
            onMinHeight = { v ->
                edit { it.copy(pyro4MinHeightM = v) }
            },
            onMinClimb = { v ->
                edit { it.copy(pyro4MinClimbMps = v) }
            },
            onUntilOn = { v ->
                edit {
                    it.copy(
                        pyro4UntilTiltOn = v,
                        pyro4UntilMaxDelayS = PyroTriggerRule.untilMaxDelayOnSwitch(
                            v, it.pyro4UntilMaxDelayS, it.pyro4TriggerValue,
                        ),
                    )
                }
            },
            onUntilTilt = { v ->
                edit { it.copy(pyro4UntilTiltDeg = v) }
            },
            onUntilMax = { v ->
                edit { it.copy(pyro4UntilMaxDelayS = v) }
            },
        )
        Caption(
            "One shared arm switch closes briefly for each fire pulse. Test continuity " +
                "and test-fire before flight.",
        )

    }

}

// ── Pieces ──────────────────────────────────────────────────────────────

/** The words of the Settings page.  iOS twin: SettingsCopy, same words. */
internal object SettingsCopy {
    const val TITLE = "Settings"
    const val ROCKET = "Rocket"
    const val BASE_STATION = "Base Station"
    const val RADIO_LINK = "Radio Link"
    const val FIRMWARE = "Firmware"
    const val FIRMWARE_FOOTER = "Open a board to update its firmware."
    const val NOT_REPORTED = "Not Reported"

    /** Under what only the base station can change, without one. */
    const val CONNECT_BASE_STATION = "Connect the base station to change these."
    const val RADIO_LINK_FOOTER = "Changes here move the base station and the rocket together."

    /** In the place of the rocket's settings while its board is not connected. */
    fun notConnected(heard: Boolean): String =
        (if (heard) "Heard over the radio." else "No rocket is connected.") + " Its settings change only over Bluetooth."
}

/** The pages of a rocket's settings, in the order of their rows.  iOS twin: RocketSettingsGroup. */
internal enum class RocketSettingsGroup(val title: String) {
    PYRO("Pyro Channels"),
    RECOVERY("Recovery"),
    CALIBRATION("Calibration"),
    BATTERY("Battery"),
    SENSORS("Sensors and Logging"),
    CONTROL("Control"),
    CAMERA("Camera"),
}

/** A page opened from the Settings page. */
private sealed interface SettingsPlace {
    val title: String

    data object Region : SettingsPlace {
        override val title get() = LoraRegionText.PICKER_LABEL
    }

    data class Group(val group: RocketSettingsGroup) : SettingsPlace {
        override val title get() = group.title
    }
}

private val APP_BUILD = "${BuildConfig.VERSION_NAME} (${BuildConfig.TR_GIT_SHA})"


/** A board's version, and the way to its update. */
@Composable
private fun FirmwareRow(name: String, board: DeviceSession, onOpen: ((DeviceSession) -> Unit)?) {
    val identity by board.identity.collectAsState()
    val connected by board.isConnected.collectAsState()
    val version = identity.firmwareVersion.ifEmpty { SettingsCopy.NOT_REPORTED }
    if (onOpen == null) SummaryRow(name, version) else ValueRow(name, version, enabled = connected) { onOpen(board) }
}

/** Rows that open pages, under the section that says whose they are. */
@Composable
private fun Rows(content: @Composable () -> Unit) {
    Card { Column(Modifier.fillMaxWidth().padding(12.dp)) { content() } }
}

/**
 * The page of [board] and the rocket [rocketId], which scrolls, and under it,
 * always in view, a [note] when there is one.  Another one's is built anew: what
 * is still being typed goes in the rocket it was typed for.
 */
@Composable
private fun SettingsPage(
    board: DeviceSession?,
    rocketId: java.util.UUID?,
    scroll: androidx.compose.foundation.ScrollState,
    note: String?,
    content: @Composable ColumnScope.() -> Unit,
) {
    val focusManager = LocalFocusManager.current
    Column(Modifier.fillMaxSize()) {
        Column(
            Modifier
                .weight(1f)
                .fillMaxWidth()
                // Tap outside any field = blur = commit (see NumField).
                .pointerInput(Unit) {
                    detectTapGestures(onTap = { focusManager.clearFocus() })
                }
                .verticalScroll(scroll)
                // The app draws under the navigation bar: the end of the page
                // stands above it, and so does the note.
                .then(if (note == null) Modifier.navigationBarsPadding() else Modifier)
                .padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) { key(board, rocketId) { content() } }
        if (note != null) {
            HorizontalDivider()
            // Read out when it comes: the eye is on the field just left.
            Box(
                Modifier.navigationBarsPadding().padding(horizontal = 16.dp, vertical = 10.dp)
                    .semantics { liveRegion = LiveRegionMode.Polite },
            ) {
                Caption(note)
            }
        }
    }
}

/**
 * Of a rocket's settings opened from its page: where a change goes, what is
 * not set yet, what is a board's own, and what each of its [boards] waits for.
 */
@Composable
private fun RocketNotes(
    settings: RocketProfile,
    boards: Map<String, BoardRecord>,
    known: List<KnownDevice>,
    links: Map<String, DeviceSession>,
    syncer: ActiveRocketSyncer,
) {
    val attachedTo by syncer.attachedTo.collectAsState()
    Caption(
        BoardText.settingsNote(
            boards.keys.map { unit ->
                BoardText.RocketBoard(
                    boardName(unit, known),
                    connected = unit in links,
                    synced = unit in links && links[unit] === attachedTo,
                    canTake = rememberCanTakeSettings(syncer, links[unit]),
                )
            },
        ),
    )
    BoardText.notSetNote(settings.ownedGroups, currentEdition, boards.keys.map { boardFamily(it, known) })
        ?.let { Caption(it) }
    Caption("Calibration, radio, network ID and firmware belong to a board. Connect the board to change them.")
    for (line in boardsWaiting(boards, known, settings)) {
        Text(
            line,
            style = MaterialTheme.typography.bodySmall,
            color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
        )
    }
}

/** Under the values of a section, when the rocket would refuse them ([SettingsLimits.refusedText]). */
@Composable
private fun RefusedLine(text: String?) {
    if (text != null) {
        Text(text, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.error)
    }
}

/** At the top of a rocket's page, of its settings and of a connected board's ([BoardText.CHANGES_UNSAVED]). */
@Composable
internal fun ChangesUnsavedLine(store: RocketProfileStore) {
    val unsaved by store.changesUnsaved.collectAsState()
    if (unsaved) RefusedLine(BoardText.CHANGES_UNSAVED)
}

/** What a pyro channel's field takes, gray; in red, with what comes of it, while what it holds is not [accepted]. */
@Composable
private fun RangeLine(range: String, accepted: Boolean) =
    if (accepted) Caption(range) else RefusedLine("$range Not sent until it is changed.")

/** Whether the rocket would refuse [g] for the values [taken] over into settings it takes. */
private fun refusedFor(g: ConfigGroup, taken: RocketProfile.() -> RocketProfile): Boolean =
    SettingsLimits.refuses(g, RocketProfile.makeDefault("", 0L).taken())

/** Why the flight computer's settings are not there, in their place. */
@Composable
private fun AccessNotice(access: SettingsAccess, bootNotice: FcBootNotice) = when (access) {
    // Not matched yet: the sync line says the board is being read.
    SettingsAccess.FULL -> Unit
    // A whole-rocket update is running or unfinished: the two
    // computers may disagree (iOS FirmwareUpdateHeldSection).
    SettingsAccess.FIRMWARE_UPDATING -> GateNotice(
        com.tinkerbug.tinkerrocket.session.FirmwareUpdateHeldNotice.TITLE,
        com.tinkerbug.tinkerrocket.session.FirmwareUpdateHeldNotice.EXPLANATION,
        warn = true,
    )
    SettingsAccess.ROCKET_OFF -> GateNotice(
        "Rocket is off",
        "Most settings are on the flight computer, which is off. Power on the " +
            "rocket to change them. The radio, network ID and firmware still work.",
    )
    SettingsAccess.FLIGHT_COMPUTER_NOT_RUNNING -> {
        val halted = bootNotice.rescue || bootNotice.noFlightLoop
        GateNotice(
            FlightComputerNotice.title(bootNotice.stepRaw != null, bootNotice.rescue, bootNotice.noFlightLoop),
            FlightComputerNotice.explanation(bootNotice.stepRaw != null, bootNotice.rescue, bootNotice.noFlightLoop),
            // The step it is on; the rescue and no-flight-loop titles
            // already say it all.
            detail = bootNotice.line.takeIf { bootNotice.stepRaw != null && !halted },
            warn = halted,
        )
    }
}

/**
 * Calibration (#1629): what THIS flight computer holds, read from the board
 * (never the copy saved here), one row per sensor as iOS SettingsView has them;
 * each row opens the dashboard tool that calibrates it. The magnetometer and
 * accelerometer rows are gated as on iOS (the rocket itself, connected and
 * powered); the gyro row opens regardless and its screen says why it cannot
 * run.
 */
@Composable
private fun CalibrationSection(
    board: DeviceSession,
    connected: Boolean,
    powerOn: Boolean,
    onOpenMagCal: (() -> Unit)?,
    onOpenAccelCal: (() -> Unit)?,
    onOpenGyroCal: (() -> Unit)?,
) = Section("Calibration") {
    val canCalibrate = com.tinkerbug.tinkerrocket.session.AccelSixFace.canCalibrate(
        connected, board.isBaseStation, powerOn,
    )
    BoardCalibrationRows(board, canCalibrate, onOpenMagCal, onOpenAccelCal, onOpenGyroCal)
    if ((onOpenMagCal != null || onOpenAccelCal != null) && !canCalibrate) {
        Text(
            com.tinkerbug.tinkerrocket.session.AccelCalReadout.ENTRY_POWER,
            style = MaterialTheme.typography.bodySmall,
            color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
        )
    }
}

/** A line of news with something to do about it. */
@Composable
private fun Banner(message: String, action: String, onAction: () -> Unit) {
    Card {
        Column(Modifier.fillMaxWidth().padding(start = 12.dp, top = 12.dp, end = 12.dp)) {
            Text(message, style = MaterialTheme.typography.bodyMedium)
            TextButton(onClick = onAction, modifier = Modifier.align(Alignment.End)) { Text(action) }
        }
    }
}

@Composable
private fun Notice(message: String) {
    Card {
        Text(message, style = MaterialTheme.typography.bodyMedium, modifier = Modifier.fillMaxWidth().padding(12.dp))
    }
}

@Composable
private fun CalBanner(kind: String, advisory: CalAdvisory, onSave: () -> Unit) {
    when (advisory) {
        CalAdvisory.None -> Unit
        CalAdvisory.Missing -> Notice("No $kind calibration saved. Run calibration in Settings.")
        CalAdvisory.RocketHasUnsavedCal -> Banner(
            "This board has an unsaved $kind calibration. Save it?",
            "Save ${kind.replaceFirstChar { it.titlecase(Locale.ROOT) }} Calibration",
            onSave,
        )
    }
}

/**
 * The rocket's app-only fields (docs/plans/rockets-and-devices.md): the
 * descent profile behind the landing prediction, the voice callouts and Drift
 * Cast, and the notes.  Nothing here is sent to a board, so they stay editable
 * whatever the flight computer is doing.
 */
@Composable
private fun AppOnlySections(
    rocket: com.tinkerbug.tinkerrocket.session.Rocket,
    store: RocketProfileStore,
    fleetScope: CoroutineScope,
) {
    RocketRecoverySection(rocket) { mutate ->
        fleetScope.launch { store.updateRocket(rocket.id, mutate) }
    }
    Section("Notes") {
        NumField("Notes", rocket.notes, Modifier.fillMaxWidth(), keyboard = KeyboardType.Text) { s ->
            fleetScope.launch { store.updateRocket(rocket.id) { it.copy(notes = s) } }
        }
    }
}

/**
 * Recovery — app-side descent figures, nothing on the wire.  Shared with the
 * Rocket screen (and its fields with Drift Prediction's Rocket card).
 */
@Composable
internal fun RocketRecoverySection(
    rocket: com.tinkerbug.tinkerrocket.session.Rocket,
    title: String = "Recovery",
    edit: ((com.tinkerbug.tinkerrocket.session.Rocket) -> com.tinkerbug.tinkerrocket.session.Rocket) -> Unit,
) {
    Section(title) {
        RocketRecoveryFields(rocket, edit)
        Caption(RECOVERY_FOOTER)
    }
}

/** The Recovery section's footer. */
internal const val RECOVERY_FOOTER = "For landing predictions; kept in the app."

/**
 * The rocket's descent figures, in the spec's order: Apogee, the Drogue
 * switch, Drogue Rate, Main Deploy, Main Rate.  Shared by the Recovery
 * section and Drift Prediction's Rocket card.  Drogues open at apogee and
 * there is no drag setting (docs/plans/rockets-and-devices.md).  A rocket
 * with no drogue (the switch off) comes down at one rate: the drogue's rate
 * and the main deploy altitude are hidden, kept as they were, and the main's
 * rate is the descent rate (user, 2026-12-27).  iOS twin: RecoveryFields.
 *
 * iOS applyRecoveryConfig validation: apogee, rates and the main deploy must
 * be > 0 (a rate ≤ 0.1 fps degrades simulateDescent to "lands where it is").
 */
@Composable
internal fun RocketRecoveryFields(
    rocket: com.tinkerbug.tinkerrocket.session.Rocket,
    edit: ((com.tinkerbug.tinkerrocket.session.Rocket) -> com.tinkerbug.tinkerrocket.session.Rocket) -> Unit,
) {
    NumField("Apogee ft AGL", fmtD(rocket.apogeeAglFt), Modifier.fillMaxWidth()) { s ->
        s.toDoubleOrNull()?.takeIf { it > 0 }?.let { v -> edit { it.copy(apogeeAglFt = v) } }
    }
    ToggleRow(RECOVERY_DROGUE, rocket.hasDrogue) { on -> edit { it.copy(hasDrogue = on) } }
    if (rocket.hasDrogue) {
        NumField("Drogue ft/s", fmtD(rocket.drogueRateFps), Modifier.fillMaxWidth()) { s ->
            s.toDoubleOrNull()?.takeIf { it > 0 }?.let { v -> edit { it.copy(drogueRateFps = v) } }
        }
        NumField("Main deploy ft AGL", fmtD(rocket.mainDeployAltAglFt), Modifier.fillMaxWidth()) { s ->
            s.toDoubleOrNull()?.takeIf { it > 0 }?.let { v -> edit { it.copy(mainDeployAltAglFt = v) } }
        }
    }
    NumField(recoveryMainRateLabel(rocket.hasDrogue), fmtD(rocket.mainRateFps), Modifier.fillMaxWidth()) { s ->
        s.toDoubleOrNull()?.takeIf { it > 0 }?.let { v -> edit { it.copy(mainRateFps = v) } }
    }
}

/** The Recovery switch's label. */
internal const val RECOVERY_DROGUE = "Drogue"

/** What the main's rate is called: with no drogue it is the one rate the rocket comes down at. */
internal fun recoveryMainRateLabel(hasDrogue: Boolean): String = if (hasDrogue) "Main ft/s" else "Descent ft/s"

/**
 * The sync section of a board connected directly: its state, what was read from
 * it and sent to it on this connection, the calibration advisories, and the
 * settings it does not report with Send All beside them
 * ([UnverifiedSettingsBanner]).  Send All is there after a write that failed,
 * too: the state's line names it.  At the top of the board's Settings screen; the
 * Rockets screen is only the rocket picker while a board is connected (user,
 * 2026-12-05).
 */
@Composable
internal fun RocketSyncSection(
    syncer: ActiveRocketSyncer,
    session: DeviceSession,
    rocketName: String?,
    fleetScope: CoroutineScope,
    /** Once the board is matched to its rocket ([ActiveRocketSyncer.matchedRocketId]). */
    canSendAll: Boolean,
    /** My Devices, for the name of the board that is synced instead of this one. */
    knownDevices: com.tinkerbug.tinkerrocket.session.KnownDeviceStore? = null,
    magAdvisory: CalAdvisory = syncer.magCalAdvisory.collectAsState().value,
    sensorAdvisory: CalAdvisory = syncer.sensorCalAdvisory.collectAsState().value,
    exchange: SettingsExchange = syncer.exchange.collectAsState().value,
    unreportedGroups: List<String> = syncer.unreportedGroups.collectAsState().value,
) {
    val connected by session.isConnected.collectAsState()
    val writeFailed by syncer.writeFailed.collectAsState()
    if (!connected) return
    SyncStateLine(rememberSyncState(syncer, session, knownDevices))
    // The rest is about the board the syncer is attached to.
    val attachedTo by syncer.attachedTo.collectAsState()
    if (attachedTo !== session) return
    val sendAll: () -> Unit = { fleetScope.launch { syncer.sendAllSettings() } }
    if (writeFailed && unreportedGroups.isEmpty()) OutlinedButton(onClick = sendAll) { Text(SEND_ALL) }
    exchange.readText(rocketName.orEmpty())?.let { Notice(it) }
    exchange.sentText?.let { Notice(it) }
    CalBanner("magnetometer", magAdvisory) {
        fleetScope.launch { syncer.saveMagCalFromBoard(System.currentTimeMillis()) }
    }
    // Running one is the dashboard's Gyro cal tool (#1600 phase 5), which
    // saves its result itself.
    CalBanner("sensor", sensorAdvisory) {
        fleetScope.launch { syncer.saveSensorCalFromBoard(System.currentTimeMillis()) }
    }
    if (unreportedGroups.isNotEmpty()) UnverifiedSettingsBanner(unreportedGroups, canSendAll, sendAll)
}

private const val SEND_ALL = "Send All Settings to Board"

/**
 * The settings the connected board doesn't report back, and Send All beside
 * them: it appears only when it has a job (user, 2026-12-05: "can we only have
 * it appear when needed?").  Everywhere else the app and the board agree
 * without it: the board is sent what its rocket owns and read for the rest.
 * What is left is a setting the app can't check, which only a deliberate push
 * makes true.  Not before the board is matched ([canSend]): it may still report
 * them, and its own settings would be overwritten unread.  What it can't take
 * at the moment is sent when it can.
 */
@Composable
internal fun UnverifiedSettingsBanner(groups: List<String>, canSend: Boolean, onSendAll: () -> Unit) {
    val message = ActiveRocketSyncer.unreportedText(groups)
    if (canSend) Banner(message, SEND_ALL, onSendAll) else Notice(message)
}

// The settings screen's field pieces, for the Rocket screens.
@Composable
internal fun SettingsSectionCard(title: String, content: @Composable () -> Unit) = Section(title, content)

/** A section that is one row and opens another screen. */
@Composable
internal fun SettingsNavCard(title: String, caption: String, onClick: () -> Unit) {
    Card(onClick = onClick) {
        Row(Modifier.padding(12.dp), verticalAlignment = Alignment.CenterVertically) {
            Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text(title, style = MaterialTheme.typography.titleMedium)
                Caption(caption)
            }
            Chevron()
        }
    }
}

@Composable
internal fun SettingsCaption(text: String) = Caption(text)

@Composable
internal fun SettingsTextField(
    label: String,
    value: String,
    modifier: Modifier = Modifier,
    onCommit: (String) -> Unit,
) = NumField(label, value, modifier, keyboard = KeyboardType.Text, onCommit = onCommit)

@Composable
internal fun SettingsTextPromptDialog(
    title: String,
    initial: String,
    onDismiss: () -> Unit,
    onConfirm: (String) -> Unit,
) = TextPromptDialog(title = title, initial = initial, onDismiss = onDismiss, onConfirm = onConfirm)

/**
 * "LoRa off": the out computer's transmitter, so it works whatever the flight
 * computer is doing.  Presented positively: the switch reads "LoRa Telemetry",
 * so ON always means the radio is doing something.  The wire byte is the inverse
 * ("disabled"), inverted once, here.
 */
@Composable
private fun LoraTelemetrySwitch(board: DeviceSession, inflight: Boolean) {
    val connected by board.isConnected.collectAsState()
    // Device state (rocket NVS), not a rocket's setting, so it is read from the
    // config readback and written straight to the session.
    val config by board.rocketConfig.collectAsState()
    val off = config?.loraTxDisabled
    ToggleRow("LoRa Telemetry", off != true, enabled = connected && off != null && !inflight) { on ->
        board.sendLoraTxDisabled(!on)
    }
    Caption(
        when {
            inflight ->
                "Locked while the rocket is flying, so you don’t lose tracking."
            // "No readback yet" and "a readback without the key" are not the
            // same: only the second is a firmware that cannot do this.
            connected && config != null && off == null ->
                "Update this board’s firmware to turn the radio off."
            off == true ->
                "The rocket transmits nothing, so there is no tracking in flight. It " +
                    "still listens, so the base station can turn it back on."
            else ->
                "The rocket sends telemetry to the base station at 2 Hz. Turn it off to stay silent."
        },
    )
}

/**
 * The other boards a region override also goes to: every connected board (the
 * protocol sends an override to both ends, and a rocket on its own link gets
 * it over BLE: [LoraRegionOverride]). Provided by the dashboard around
 * Settings; empty elsewhere.
 */
internal val LocalLoraRegionPeers =
    androidx.compose.runtime.staticCompositionLocalOf<() -> List<DeviceSession>> { { emptyList() } }

/**
 * The board whose region is shown and picked: the base station's, which passes a
 * pick on to its rockets.  Firmware from before regions reports none ("lrg") and
 * has nothing to show or set.
 */
@Composable
private fun rememberRegionBoard(station: DeviceSession?, board: DeviceSession?): DeviceSession? {
    val stations = station?.rocketConfig?.collectAsState()?.value
    val rockets = board?.rocketConfig?.collectAsState()?.value
    return station?.takeIf { stations?.loraRegion != null } ?: board?.takeIf { rockets?.loraRegion != null }
}

/** The region's row, which opens its page, and what is wrong with it. */
@Composable
private fun RegionRow(station: DeviceSession?, board: DeviceSession?, onOpen: () -> Unit) {
    val config = rememberRegionBoard(station, board)?.rocketConfig?.collectAsState()?.value ?: return
    val inUse = config.loraRegion ?: return
    ValueRow(LoraRegionText.PICKER_LABEL, LoraRegionText.rowText(config.loraRegionOverride, inUse), onClick = onOpen)
    RegionWarnings(station, board)
}

/**
 * What is wrong with the region or the transmitter: beside the region on the
 * Settings page and on its own.  iOS `LoraRegionWarnings`.
 */
@Composable
private fun RegionWarnings(station: DeviceSession?, board: DeviceSession?) {
    val stations = station?.rocketConfig?.collectAsState()?.value
    val rockets = board?.rocketConfig?.collectAsState()?.value
    val ofRocket = transmitterText(rockets, isRocket = true)
    val texts = if (station == null) {
        listOf(ofRocket ?: aboveLimitText(rockets))
    } else {
        // The base station shows the power's limit beside its power.
        val own = transmitterText(stations, isRocket = false) ?: rocketRegionText(stations)
        listOf(own, ofRocket?.takeIf { it != own }?.let { "${SettingsCopy.ROCKET}: $it" })
    }
    texts.filterNotNull().forEach { WarnText(it) }
}

@Composable
private fun WarnText(text: String) = Text(
    text,
    style = MaterialTheme.typography.bodySmall,
    color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
)

/** The board sends nothing. */
private fun transmitterText(cfg: com.tinkerbug.tinkerrocket.protocol.RocketConfig?, isRocket: Boolean): String? {
    val inUse = cfg?.loraRegion ?: return null
    if (inUse == LoraRegion.NONE) {
        // #2035: once the rocket's own fix is outside the table, only a pick helps.
        return if (isRocket && cfg.loraRegionFix == 0) LoraRegionText.TRANSMITTER_OFF_PICK else LoraRegionText.TRANSMITTER_OFF
    }
    return cfg.loraRegionHeld?.let { LoraRegionText.transmitHeld(it, LoraRegion.name(inUse) ?: "") }    // #2030
}

private fun rocketRegionText(cfg: com.tinkerbug.tinkerrocket.protocol.RocketConfig?): String? =    // #2034
    cfg?.loraRocketRegion?.takeIf { it != cfg.loraRegion }?.let(LoraRegion::name)?.let(LoraRegionText::rocketRegionDiffers)

private fun aboveLimitText(cfg: com.tinkerbug.tinkerrocket.protocol.RocketConfig?): String? {
    val limit = cfg?.loraPowerLimitDbm?.takeIf { cfg.loraPowerAboveLimit == true } ?: return null
    val p = cfg.loraRegion?.let(LoraRegion::profile) ?: return null
    val bw = cfg.loraBwKHz?.toDouble()
    return LoraRegionText.aboveLimit(
        p.name, limit, LoraRegion.hoppingRaisesLimit(p, cfg.loraHopDisabled == false, bw),
        bw?.let { LoraRegion.hopBandwidthNeeded(p, it) },
    )
}

/**
 * Settings, Radio Link, Region: the region in force, the limits that region
 * sets, and the user's pick (Automatic or one of the regions).  iOS twin:
 * LoraRegionView.  Words: [LoraRegionText].
 */
@Composable
internal fun LoraRegionPage(station: DeviceSession?, board: DeviceSession?, inflight: Boolean = false) {
    val shown = rememberRegionBoard(station, board) ?: return
    val config by shown.rocketConfig.collectAsState()
    val connected by shown.isConnected.collectAsState()
    val peers = LocalLoraRegionPeers.current
    val cfg = config ?: return
    val inUse = cfg.loraRegion ?: return

    val codes = LoraRegion.pickerCodes
    DropdownField(
        label = LoraRegionText.PICKER_LABEL,
        options = codes.map { LoraRegionText.optionName(it) },
        selected = codes.indexOf(cfg.loraRegionOverride ?: LoraRegion.NONE).coerceAtLeast(0),
        onSelect = { i ->
            com.tinkerbug.tinkerrocket.session.LoraRegionOverride.send(codes[i], shown, peers())
        },
        modifier = Modifier.fillMaxWidth(),
        enabled = connected && !(inflight && shown === board),
    )
    Section(LoraRegionText.LIMITS_TITLE) {
        SummaryRow(
            LoraRegionText.ROW_IN_USE,
            LoraRegion.name(inUse)
                ?: if (inUse == LoraRegion.NONE) LoraRegionText.NONE_IN_USE else LoraRegionText.NEWER_REGION,
        )
        // What the region in use limits (user 2026-12-27: in place of which
        // fix or phone set it).
        LoraRegion.profile(inUse)?.let { p ->
            LoraRegionText.limits(p, cfg.loraDutyPermille).forEach { SummaryRow(it.label, it.value) }
            if (p.keepsChannel) {
                SummaryRow(LoraRegionText.ROW_STARTS_ON, LoraRegionText.startsOn(p, cfg.loraKeptMHz))
                Caption(
                    if (station != null) LoraRegionText.STARTS_ON_BOTH else LoraRegionText.startsOnNote(p, cfg.loraKeptMHz),
                )
            }
        }
        RegionWarnings(station, board)
        Caption(LoraRegionText.FOOTER)
    }
    AirtimeSection(station, board, inflight)
}

/**
 * Each board's own airtime, and the pad rate override (cmd 87): a rocket that
 * reports "lrp", in a region with an airtime limit, or with Full rate still on
 * so it can be turned off anywhere.
 */
@Composable
private fun AirtimeSection(station: DeviceSession?, board: DeviceSession?, inflight: Boolean) {
    val rockets = board?.rocketConfig?.collectAsState()?.value
    val used = listOf(
        SettingsCopy.BASE_STATION to station?.rocketConfig?.collectAsState()?.value,
        SettingsCopy.ROCKET to rockets,
    ).mapNotNull { (name, cfg) ->
        cfg?.loraDutyPermille?.takeIf { it > 0 }
            ?.let { name to LoraRegionText.airtimeText(cfg.loraAirtimeUsedMs ?: 0, it) }
    }
    val duty = rockets?.loraDutyPermille ?: 0
    val full = rockets?.loraPadFullRate?.takeIf { it || duty > 0 }
    if (used.isEmpty() && full == null) return
    Section(LoraRegionText.ROW_AIRTIME) {
        used.forEach { (name, text) -> SummaryRow(name, text) }
        if (full != null) {
            val connected by board.isConnected.collectAsState()
            ToggleRow(LoraRegionText.PAD_RATE_LABEL, full, enabled = connected && !inflight) { on ->
                board.sendLoraPadFullRate(on)
            }
            val note = LoraRegionText.padRateNote(full, rockets.loraRegion ?: LoraRegion.NONE, duty)
            if (full) WarnText(note) else Caption(note)
        }
    }
}

/**
 * Settings, Radio Link, with only the rocket's board connected: the region can be
 * picked there, and the rest is shown as the rocket reports it.
 */
@Composable
internal fun RocketRadioSection(board: DeviceSession, inflight: Boolean = false, onOpenRegion: () -> Unit) {
    val config by board.rocketConfig.collectAsState()
    Section(SettingsCopy.RADIO_LINK) {
        RegionRow(null, board, onOpenRegion)
        config?.let { cfg ->
            val hopping = cfg.loraHopDisabled == false
            val power = LoraRegion.reportedPowerDbm(cfg.loraTxPower, cfg.loraHopTxPower, hopping)
            Column(Modifier.alpha(0.38f), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                SummaryRow(
                    LoraRegionText.ROW_LINK_MODE,
                    cfg.loraHopDisabled?.let { if (it) LoraRegionText.MODE_FIXED else LoraRegionText.MODE_HOPPING } ?: "—",
                )
                SummaryRow(
                    LoraRegionText.ROW_FREQUENCY,
                    if (hopping) LoraRegionText.FREQUENCY_HOPPING
                    else cfg.loraFreqMHz?.let { "${ScanChannelPick.mhzText(it)} MHz" } ?: "—",
                )
                SummaryRow(LoraRegionText.ROW_POWER, power?.let { "$it dBm" } ?: "—")
            }
        }
        Caption(SettingsCopy.CONNECT_BASE_STATION)
        LoraTelemetrySwitch(board, inflight)
    }
}

/** What the not-running notice shows; distinct-until-changed in SettingsScreen. */
private data class FcBootNotice(
    val stepRaw: Int?,
    val rescue: Boolean,
    val noFlightLoop: Boolean,
    val line: String?,
)

/** Full-width notice shown in place of the flight computer's sections when it
 *  can't accept settings (rail off, still starting, stuck, rescue mode, no
 *  flight loop).
 *  [detail] is the boot step it is on, amber when [warn]. */
@Composable
private fun GateNotice(title: String, body: String, detail: String? = null, warn: Boolean = false) {
    Card(Modifier.fillMaxWidth()) {
        Column(
            Modifier.fillMaxWidth().padding(20.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Text(
                title,
                style = MaterialTheme.typography.titleMedium,
                color = if (warn) com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn
                        else androidx.compose.ui.graphics.Color.Unspecified,
                textAlign = TextAlign.Center,
            )
            if (detail != null) {
                Text(
                    detail,
                    style = MaterialTheme.typography.bodyMedium,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                    textAlign = TextAlign.Center,
                )
            }
            Text(
                body,
                style = MaterialTheme.typography.bodyMedium,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
                textAlign = TextAlign.Center,
            )
        }
    }
}

/**
 * #1629: what this flight computer holds for calibration, one row per sensor,
 * as the board said it (never the copy saved here). Each row is also the way into the
 * screen that calibrates it (a null opener leaves the row plain), as on iOS.
 * The high-g alignment ("hg_cal") has no row: the six faces store it with the
 * accelerometer's offset, so the Accelerometer row is its way in. A child composable so the Settings screen itself
 * still reads no live state (#361).
 */
@Composable
internal fun BoardCalibrationRows(
    session: DeviceSession,
    canCalibrate: Boolean,
    onOpenMagCal: (() -> Unit)?,
    onOpenAccelCal: (() -> Unit)?,
    onOpenGyroCal: (() -> Unit)?,
) {
    val cal by session.calibration.collectAsState()
    val padCal by session.padCalStatus.collectAsState()
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    @Composable
    fun row(
        label: String,
        icon: androidx.compose.ui.graphics.vector.ImageVector,
        value: Boolean?,
        text: String,
        onClick: (() -> Unit)?,
        enabled: Boolean = true,
    ) {
        val clickable = onClick != null && enabled
        val alpha = if (onClick != null && !enabled) 0.38f else 1f
        Row(
            Modifier.fillMaxWidth()
                .then(if (clickable) Modifier.clickable(onClick = onClick!!) else Modifier)
                .padding(vertical = 8.dp)
                .alpha(alpha),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Icon(icon, contentDescription = null, tint = MaterialTheme.colorScheme.primary)
            Spacer(Modifier.width(12.dp))
            Box(Modifier.weight(1f)) {
                SideBySide {
                    Text(label, Modifier.padding(end = 8.dp), style = MaterialTheme.typography.bodyMedium)
                    Text(
                        text,
                        style = MaterialTheme.typography.bodyMedium,
                        color = when (value) {
                            true -> tr.statusOk
                            false -> tr.statusWarn
                            null -> MaterialTheme.colorScheme.onSurfaceVariant
                        },
                    )
                }
            }
            if (onClick != null) Chevron()
        }
    }
    row("Magnetometer", Icons.Outlined.Explore, cal.mag, BoardCalibration.rowText(cal.mag),
        onOpenMagCal, canCalibrate)
    row("Accelerometer", Icons.Outlined.ViewInAr, cal.accel, BoardCalibration.rowText(cal.accel),
        onOpenAccelCal, canCalibrate)
    // The gyro's progress while a pad calibration runs, as iOS shows it.
    val gyroText = padCal?.takeIf { it.calState == com.tinkerbug.tinkerrocket.protocol.PadCalState.RUNNING }
        ?.let { "${it.calProgress}%" } ?: BoardCalibration.rowText(cal.gyro)
    row("Gyro", Icons.Outlined._3dRotation, cal.gyro, gyroText, onOpenGyroCal)
}

@Composable
private fun SummaryRow(label: String, value: String) {
    SideBySide {
        Text(label, Modifier.padding(end = 8.dp), style = MaterialTheme.typography.bodyMedium)
        Text(
            value,
            style = MaterialTheme.typography.bodyMedium,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

/**
 * #624/#150: Settings, Radio Link, with the base station connected: where it and
 * its rockets talk.  The region has a page of its own ([LoraRegionPage]); the
 * link mode, the frequency and the power are the base station's to change, and
 * it moves the rockets with it.  iOS twin: `RadioLinkSection`.
 *
 * Everything here is DEVICE state (base-station NVS), never a rocket's setting,
 * so it is read from the config readback and written straight to the session.
 * Not a style choice that a rocket's own link has none of it: rocket-side
 * firmware rejects cmd 17 outright, and cmd 10 is the base station's
 * transactional relay-and-verify path (#71).
 *
 * Both writes are refused rather than silently dropped when the link cannot
 * carry them, and the reason is printed under the control instead of greying
 * it in silence: a dead control with no explanation is what makes an operator
 * think the app is broken, and here the fix is usually "switch the rocket on".
 */
@Composable
internal fun RadioLinkSection(
    session: DeviceSession,
    /** The rocket's board, when it is connected too. */
    board: DeviceSession? = null,
    inflight: Boolean = false,
    onOpenRegion: () -> Unit = {},
    onOpenFrequencyScan: (() -> Unit)? = null,
) {
    val config by session.rocketConfig.collectAsState()
    val connected by session.isConnected.collectAsState()
    val rockets by session.remoteRockets.collectAsState()
    val move by session.frequencyMove.collectAsState()

    // Recomputed whenever any input to the decision changes. The beacon age is
    // a clock read, so this is also refreshed by the readback and roster
    // updates that arrive at ~1 Hz on a live link -- fresh enough that the
    // footer does not sit on a stale reason.
    val refusal = remember(config, connected, rockets) { session.loraApplyRefusal() }
    val hoppingAvailable = LoraAutoApply.hoppingAvailable(config)

    // Local echo for the picker. The readback is the truth, but it lands a
    // beat after the write, so hydrating from it unconditionally would snap
    // the control back under the user's finger. iOS holds hydration for 3 s
    // after a tap for exactly this; the same trick, expressed as "ignore the
    // readback until it agrees with what we asked for, or the hold expires".
    var hopping by remember { mutableStateOf(config?.loraHopDisabled == false) }
    var touchedAtMs by remember { mutableStateOf(0L) }
    // #2022: a readback inside the hold (a refusal answers at once) used to be
    // ignored for good, since the key never changed again; now it waits out
    // the hold and then applies.
    LaunchedEffect(config?.loraHopDisabled, touchedAtMs) {
        val reported = config?.loraHopDisabled ?: return@LaunchedEffect
        val left = LINK_MODE_HOLD_MS - (System.currentTimeMillis() - touchedAtMs)
        if (left > 0) kotlinx.coroutines.delay(left)
        hopping = !reported
    }

    var typing by remember { mutableStateOf(false) }
    val region = config?.loraRegion?.let { LoraRegion.profile(it) }

    Section(SettingsCopy.RADIO_LINK) {
        RegionRow(session, board, onOpenRegion)

        Text(LoraRegionText.ROW_LINK_MODE)
        SegmentedPicker(
            options = listOf(LoraRegionText.MODE_FIXED, LoraRegionText.MODE_HOPPING),
            selected = if (hopping) 1 else 0,
            // #2022: as iOS, only while hopping is available or already on.
            enabled = refusal == null && (hoppingAvailable || hopping),
        ) { idx ->
            val wantHopping = idx == 1
            // Refuse before echoing: an optimistic flip that the session then
            // declines to send would leave the picker asserting a mode the
            // link is not in.
            if (session.sendLoraHopDisabled(!wantHopping)) {
                touchedAtMs = System.currentTimeMillis()
                hopping = wantHopping
            }
        }
        Caption(
            when {
                // #2024: say which setting to change, or that the region never hops.
                !hoppingAvailable -> LoraRegionText.hopUnavailable(
                    LoraRegion.hopUnavailable(region, config?.loraBwKHz?.toDouble()), region?.name)
                hopping ->
                    "Hopping across the LoRa region's channel set. Rocket follows the switching automatically. " +
                        "This is the default."
                else ->
                    "Stays on one channel."
            }
        )

        // While hopping there is no one frequency, and the base station takes
        // no other (it refuses cmd 10).
        val current = config?.loraFreqMHz
        if (current != null && !hopping) {
            ValueRow(LoraRegionText.ROW_FREQUENCY, "${ScanChannelPick.mhzText(current)} MHz") { typing = true }
        } else {
            SummaryRow(LoraRegionText.ROW_FREQUENCY, if (hopping) LoraRegionText.FREQUENCY_HOPPING else "—")
        }
        move?.takeIf { !hopping }?.let {
            Text(
                it.text(current),
                style = MaterialTheme.typography.bodySmall,
                color = if (it.failed) com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn
                else MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
        // Also on the dashboard, with the tests, and as there not in the air:
        // the base station hears no rocket while it scans.
        if (onOpenFrequencyScan != null) FrequencyScanRow(session, onOpenFrequencyScan)

        // The power of the link mode on screen (decided 2026-12-11): hopping,
        // the hopping power ("lhp", cmd 18); Fixed Channel, "lpw" (cmd 10).
        // Every readback carries both, so a tap on Link Mode shows that
        // mode's power at once.
        val reported = LoraRegion.reportedPowerDbm(config?.loraTxPower, config?.loraHopTxPower, hopping)
        var power by remember(reported, hopping) { mutableStateOf(reported ?: 17) }
        // While hopping a change goes as cmd 18, which works mid-hop. Base
        // station firmware from before it reports no "lhp" and keeps power
        // locked while hopping (cmd 10 is refused mid-hop and would snap back).
        val hopPowerSupported = config?.loraHopTxPower != null
        val locked = refusal != null || (hopping && !hopPowerSupported)
        SideBySide {
            Text(LoraRegionText.ROW_POWER)
            Row(verticalAlignment = Alignment.CenterVertically) {
                TextButton(
                    onClick = { if (power > TX_POWER_MIN_DBM) power-- },
                    enabled = !locked && power > TX_POWER_MIN_DBM,
                ) { Text("−") }
                Text(
                    "$power dBm",
                    fontFamily = androidx.compose.ui.text.font.FontFamily.Monospace,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                TextButton(
                    onClick = { if (power < TX_POWER_MAX_DBM) power++ },
                    enabled = !locked && power < TX_POWER_MAX_DBM,
                ) { Text("+") }
            }
        }
        // Applied on an explicit tap rather than on every step. iOS debounces
        // a Stepper by 0.5 s; a debounce here would mean a coroutine per tap
        // racing the readback, and an operator changing transmit power on a
        // live link is better served by seeing the value first and committing
        // it deliberately.
        TextButton(
            onClick = {
                // Hopping: the hopping power (cmd 18). Fixed Channel: cmd 10,
                // the base station's transaction.
                if (hopping) session.autoApplyHopTxPower(power) else session.autoApplyTxPower(power)
            },
            enabled = !locked && power != reported,
        ) { Text(if (power == reported) "Applied" else "Apply $power dBm") }
        if (hopping && !hopPowerSupported) {
            WarnText(LoraRegionText.POWER_HOPPING_NEEDS_UPDATE)
        } else {
            Caption(txPowerFooterText(config, hopping))
        }
        // LoRa region: a warning, never a block. The user can still go above.
        txPowerRegionWarning(config, power, hopping)?.let { WarnText(it) }
        oneChannelWarning(config, hopping)?.let { WarnText(it) }

        if (board != null) LoraTelemetrySwitch(board, inflight)

        // WHY the controls are locked, instead of greying them silently.
        if (refusal != null) WarnText(refusal.message)
        Caption(SettingsCopy.RADIO_LINK_FOOTER)
    }
    if (typing) FrequencyDialog(session) { typing = false }
}

/** A row that opens something: its label, what it is now, and the arrow. */
@Composable
private fun ValueRow(label: String, value: String, enabled: Boolean = true, onClick: () -> Unit) {
    Row(
        Modifier.fillMaxWidth().clickable(enabled = enabled, onClick = onClick)
            .alpha(if (enabled) 1f else 0.38f).padding(vertical = 8.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Box(Modifier.weight(1f)) { SummaryRow(label, value) }
        Chevron()
    }
}

/** Of its own, so that what the board sends every second redraws this row and not the page. */
@Composable
private fun FrequencyScanRow(session: DeviceSession, onOpen: () -> Unit) {
    val telemetry by session.telemetry.collectAsState()
    val connected by session.isConnected.collectAsState()
    ValueRow("Frequency Scan", "", enabled = connected && telemetry.state != "INFLIGHT", onClick = onOpen)
}

/**
 * A frequency typed in, for one that a scan does not offer (user 2026-12-28:
 * "there is no option to set the frequency"). It moves the base station and its
 * rockets together, the same way as the Frequency Scan does; the row it opened
 * from says how the move goes. What may be typed, and the words, are in
 * [ScanChannelPick]. iOS twin: FrequencyEntryView, a page there.
 */
@Composable
internal fun FrequencyDialog(session: DeviceSession, onClose: () -> Unit) {
    val config by session.rocketConfig.collectAsState()
    val connected by session.isConnected.collectAsState()
    val rockets by session.remoteRockets.collectAsState()
    val move by session.frequencyMove.collectAsState()
    val warn = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn
    var text by remember { mutableStateOf(config?.loraFreqMHz?.let(ScanChannelPick::mhzText) ?: "") }
    val refusal = remember(config, connected, rockets) { session.loraApplyRefusal() }
    val moving = move?.takeIf { !it.failed }
    val region = config?.loraRegion ?: LoraRegion.NONE
    val bw = config?.loraBwKHz
    val typed = ScanChannelPick.parseMHz(text)
    val problem = bw?.let { ScanChannelPick.entryProblem(text, it, region, config?.loraFreqMHz) }

    AlertDialog(
        onDismissRequest = onClose,
        title = { Text(LoraRegionText.ROW_FREQUENCY) },
        text = {
            Column(
                Modifier.verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                androidx.compose.material3.OutlinedTextField(
                    value = text,
                    onValueChange = { text = it },
                    label = { Text("Frequency in MHz") },
                    singleLine = true,
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                    modifier = Modifier.fillMaxWidth(),
                )
                // The frequency in use is what the dialog opens on: no fault.
                val fault = moving == null && (refusal != null || problem != ScanChannelPick.ALREADY_ON_CHANNEL)
                (moving?.text(null) ?: refusal?.message ?: problem)?.let {
                    Text(
                        it,
                        style = MaterialTheme.typography.bodySmall,
                        color = if (fault) warn else MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
                if (bw != null) Caption(ScanChannelPick.entryNote(bw, region))
                Caption(ScanChannelPick.SWITCH_HELP)
            }
        },
        confirmButton = {
            TextButton(
                onClick = { if (typed != null && session.autoApplyFrequency(typed)) onClose() },
                enabled = typed != null && problem == null && refusal == null && moving == null,
            ) { Text(typed?.let(ScanChannelPick::switchLabel) ?: "Switch") }
        },
        dismissButton = { TextButton(onClick = onClose) { Text("Cancel") } },
    )
}

/**
 * Where the power starts, and for hopping what stays on one channel and where a
 * change goes (decided 2026-12-11). iOS `RadioLinkSection.powerNote`: the
 * same words.
 */
private fun txPowerFooterText(
    config: com.tinkerbug.tinkerrocket.protocol.RocketConfig?,
    hopping: Boolean,
): String {
    val lines = mutableListOf<String>()
    if (!hopping) lines += LoraRegionText.POWER_FIXED
    val p = config?.loraRegion?.let { LoraRegion.profile(it) }
    val limit = p?.let { LoraRegion.limitDbm(it, hopping) }
    if (p != null && limit != null) {
        lines += LoraRegionText.powerStart(p.name, hopping, LoraRegion.startDbm(p, hopping), limit)
        if (hopping && !LoraRegion.oneChannelAboveLimit(p, hopping = true)) {
            lines += LoraRegionText.powerHopping(LoraRegion.startDbm(p, hopping = false))
        }
    }
    if (hopping) lines += LoraRegionText.POWER_HOP_CHANGE
    return lines.joinToString(" ")
}

/**
 * #2025: hopping in a region whose one-channel limit is under this radio's
 * lowest setting (Mexico, Argentina). In place of `powerHopping`. iOS
 * `RadioLinkSection.oneChannelWarning`.
 */
private fun oneChannelWarning(
    config: com.tinkerbug.tinkerrocket.protocol.RocketConfig?,
    hopping: Boolean,
): String? {
    if (!hopping) return null
    val p = config?.loraRegion?.let { LoraRegion.profile(it) } ?: return null
    if (!LoraRegion.oneChannelAboveLimit(p, hopping = true)) return null
    return LoraRegionText.oneChannelAboveLimit(p.name, LoraRegion.startDbm(p, hopping = false), p.fixedLimitDbm)
}

/**
 * The pick (or the power in use) against the region's limit for the link mode
 * in use; null with no region, or under the limit. The device's own figures
 * count only while it reports the mode on screen (a tap on Link Mode shows the
 * other mode before the readback). iOS
 * `RadioLinkSection.txPowerRegionWarning`.
 */
private fun txPowerRegionWarning(
    config: com.tinkerbug.tinkerrocket.protocol.RocketConfig?,
    pickDbm: Int,
    hopping: Boolean,
): String? {
    val cfg = config ?: return null
    val p = LoraRegion.profile(cfg.loraRegion ?: return null) ?: return null
    val sameMode = cfg.loraHopDisabled?.let { it != hopping } ?: true
    val limit = (if (sameMode) cfg.loraPowerLimitDbm else null)
        ?: LoraRegion.limitDbm(p, hopping) ?: return null
    val reported = LoraRegion.reportedPowerDbm(cfg.loraTxPower, cfg.loraHopTxPower, hopping)
    val reportedAbove = if (sameMode) cfg.loraPowerAboveLimit else null
    if (!LoraRegion.powerAboveLimit(pickDbm, reported, reportedAbove, limit)) return null
    // #2021: where hopping needs another bandwidth first (Argentina at 250 kHz).
    val bw = cfg.loraBwKHz?.toDouble()
    return LoraRegionText.aboveLimit(
        p.name, limit, LoraRegion.hoppingRaisesLimit(p, hopping, bw),
        bw?.let { LoraRegion.hopBandwidthNeeded(p, it) })
}

/**
 * #624: the connected boards' network IDs against the app's, and a one-tap fix
 * when they disagree. iOS twin: `SettingsHome.networkSection`.
 *
 * Android detected nid drift only in Device Manager, which cannot be opened
 * while connected — so the one moment the operator is most likely to notice
 * ("why can't the base station hear my rocket?") was the one moment they could
 * do nothing about it without disconnecting first. Settled 2026-09-12.
 *
 * The write goes through [KnownDeviceStore], not straight down the wire, for
 * the same reason iOS routes it there: the registry is the single writer for
 * identity edits, so the My Devices record updates now rather than waiting on
 * the readback echo.
 */
@Composable
internal fun NetworkSection(
    board: DeviceSession?,
    station: DeviceSession?,
    network: AppNetworkStore,
    knownDevices: com.tinkerbug.tinkerrocket.session.KnownDeviceStore,
    /** The boards in rockets, for the Network page's list ([NetworkPage]). */
    rockets: RocketProfileStore,
) {
    val appName by network.name.collectAsState()
    val appId by network.id.collectAsState()
    val rocketsId = board?.identity?.collectAsState()?.value?.networkId ?: 0
    val stationsId = station?.identity?.collectAsState()?.value?.networkId ?: 0

    // 0 is the unset sentinel, and an unprovisioned device is not a mismatch —
    // it is a device nobody has told yet, which the provisioning dialog owns.
    // Flagging it here would put a scary warning on every first connect.
    fun isOff(id: Int) = appId > 0 && id > 0 && id != appId

    // The page where the name and the ID are changed and every board is
    // listed.  Over Settings, which keeps its place underneath.
    var showPage by remember { mutableStateOf(false) }
    val peers = LocalLoraRegionPeers.current

    Section("Network") {
        SummaryRow(NetworkCopy.YOUR_NETWORK, NetworkCopy.nameAndId(appName, appId))
        if (board != null) NetworkIdRow(SettingsCopy.ROCKET, rocketsId, isOff(rocketsId))
        if (station != null) NetworkIdRow(SettingsCopy.BASE_STATION, stationsId, isOff(stationsId))
        if (board != null && isOff(rocketsId)) {
            MoveToNetworkButton(SettingsCopy.ROCKET, board, appName, appId, knownDevices)
        }
        if (station != null && isOff(stationsId)) {
            MoveToNetworkButton(SettingsCopy.BASE_STATION, station, appName, appId, knownDevices)
        }
        // Always here, problem or not, so the screen that shows a network
        // problem leads to the fix.
        ValueRow(NetworkCopy.CHANGE_NETWORK, "") { showPage = true }
        val footer = NetworkCopy.settingsFooter(rocketIsOff = isOff(rocketsId), stationIsOff = isOff(stationsId))
        if (isOff(rocketsId) || isOff(stationsId)) WarnText(footer) else Caption(footer)
    }

    if (showPage) {
        NetworkPageDialog(
            store = knownDevices,
            rockets = rockets,
            network = network,
            // These boards, and every other one that is connected: they are
            // told now, the rest at their next connection.
            pusher = { unit ->
                (peers() + listOfNotNull(board, station))
                    .firstOrNull { it.isConnected.value && it.identity.value.unitId == unit }
            },
            onClose = { showPage = false },
        )
    }
}

@Composable
private fun NetworkIdRow(name: String, id: Int, isOff: Boolean) = SideBySide {
    Text(name, Modifier.padding(end = 8.dp), style = MaterialTheme.typography.bodyMedium)
    Text(
        if (id > 0) "$id" else "—",
        style = MaterialTheme.typography.bodyMedium,
        color = if (isOff) com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn
        else MaterialTheme.colorScheme.onSurfaceVariant,
    )
}

@Composable
private fun MoveToNetworkButton(
    name: String,
    board: DeviceSession,
    appName: String,
    appId: Int,
    knownDevices: com.tinkerbug.tinkerrocket.session.KnownDeviceStore,
) {
    val identity by board.identity.collectAsState()
    val connected by board.isConnected.collectAsState()
    TextButton(
        onClick = { knownDevices.setNetworkId(appId, identity.unitId, board) },
        enabled = connected && identity.unitId.isNotEmpty(),
    ) { Text(NetworkCopy.moveBoard(name, appName, appId)) }
}

/** #150: how long a link-mode tap outranks the config readback. iOS: 3.0 s. */
private const val LINK_MODE_HOLD_MS = 3_000L


/** Firmware's accepted TX-power range, matching the iOS stepper bounds. */
private const val TX_POWER_MIN_DBM = -9
private const val TX_POWER_MAX_DBM = 22

@Composable
private fun Section(title: String, content: @Composable () -> Unit) {
    Card {
        Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text(title, style = MaterialTheme.typography.titleMedium)
            content()
        }
    }
}

/**
 * A section of what reaches the fins only through the servo driver, so with
 * servo control off all of it is inert — the bench jog included, which cannot
 * move a servo the FC never writes to.  Dimmed and locked then rather than
 * removed: the values stay readable for a preflight check, and a block that
 * vanishes reads as broken rather than as switched off.  Open all the same
 * while the rocket would refuse what it holds of [group]: the red line under
 * it asks for a change.
 */
@Composable
private fun FinSection(
    title: String,
    settings: RocketProfile,
    group: ConfigGroup? = null,
    content: @Composable () -> Unit,
) {
    val open = settings.servoControlEnabled || (group != null && SettingsLimits.refuses(group, settings))
    // Close the keyboard when the gate shuts: the scrim swallows taps, not
    // keystrokes, so a field focused before would still take typing through
    // it.  Blurring also commits that pending edit (NumField commits on blur)
    // instead of stranding it.
    var focused by remember { mutableStateOf(false) }
    val focusManager = LocalFocusManager.current
    LaunchedEffect(open) { if (!open && focused) focusManager.clearFocus() }
    GatedControls(enabled = open, Modifier.onFocusChanged { focused = it.hasFocus }) { Section(title, content) }
}

/**
 * Dim-and-lock wrapper for controls that change nothing now.
 *
 * A scrim rather than an `enabled` flag threaded through every field: a
 * section holds NumFields, FilterChips, dropdowns and the fin-layout jog canvas,
 * none of which take one, and all of which must go inert together.  The scrim
 * detects taps only — it never consumes the drag, so the settings list still
 * scrolls through the grayed region.  [content] stays composed, so no
 * NumField is disposed (which would fire its commit-on-dispose) just because
 * servo control was switched off mid-edit.
 */
@Composable
private fun GatedControls(
    enabled: Boolean,
    modifier: Modifier = Modifier,
    content: @Composable ColumnScope.() -> Unit,
) {
    Box(modifier) {
        Column(
            Modifier.fillMaxWidth().alpha(if (enabled) 1f else 0.5f),
            verticalArrangement = Arrangement.spacedBy(10.dp),   // matches the screen Column
            content = content,
        )
        if (!enabled) {
            Box(
                Modifier
                    .matchParentSize()
                    .pointerInput(Unit) { detectTapGestures { } },
            )
        }
    }
}

/** A row that opens another screen: title, caption, chevron. */
@Composable
private fun NavRow(title: String, caption: String, onClick: () -> Unit) {
    Row(
        Modifier.fillMaxWidth().clickable(onClick = onClick).padding(vertical = 6.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Column(Modifier.weight(1f)) {
            Text(title, style = MaterialTheme.typography.bodyLarge)
            Caption(caption)
        }
        Chevron()
    }
}

/** At the end of a row that opens another screen. */
@Composable
private fun Chevron() = Icon(
    Icons.AutoMirrored.Filled.KeyboardArrowRight,
    contentDescription = null,
    tint = MaterialTheme.colorScheme.onSurfaceVariant,
)

@Composable
private fun ToggleRow(
    label: String,
    value: Boolean,
    enabled: Boolean = true,
    onChange: (Boolean) -> Unit,
) {
    Row(
        Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(label, Modifier.weight(1f).padding(end = 8.dp), style = MaterialTheme.typography.bodyLarge)
        Switch(checked = value, onCheckedChange = onChange, enabled = enabled)
    }
}

/**
 * Fields beside each other, all of one width.  Where the widest value or label
 * has no room so, on a narrow phone or with large text, they stand in more
 * lines, with the same number in each.
 */
@Composable
private fun FieldRow(modifier: Modifier = Modifier, content: @Composable () -> Unit) =
    Layout(content, modifier) { fields, constraints ->
        val between = 8.dp.roundToPx()
        val below = 10.dp.roundToPx()
        val widest = fields.maxOf { it.minIntrinsicWidth(constraints.maxHeight) }
        fun width(perLine: Int) = (constraints.maxWidth - between * (perLine - 1)) / perLine
        val perLine = (fields.size downTo 1).first { it == 1 || fields.size % it == 0 && width(it) >= widest }
        val lines = fields.map { it.measure(Constraints.fixedWidth(width(perLine))) }.chunked(perLine)
        val heights = lines.map { line -> line.maxOf { it.height } }
        layout(constraints.maxWidth, heights.sum() + below * (lines.size - 1)) {
            var top = 0
            lines.zip(heights) { line, height ->
                line.forEachIndexed { i, field -> field.placeRelative(i * (width(perLine) + between), top) }
                top += height + below
            }
        }
    }

/** What a field needs to show [value] and [label] in one line, between its edges. */
@Composable
private fun fieldWidth(value: String, label: String): Dp {
    val measurer = rememberTextMeasurer()
    val text = maxOf(
        // Numbers are no longer than that.  Notes have a line of their own, and can be wider than any width there is.
        measurer.measure(value.take(12), LocalTextStyle.current).size.width,
        measurer.measure(label, MaterialTheme.typography.bodySmall).size.width,
    )
    return with(LocalDensity.current) { text.toDp() } + 32.dp
}

/**
 * Commit-on-blur/Done field (#361 analog): the text typed is local until then.
 * The saved value replaces it when it changes elsewhere (the board was read),
 * but not while the user is typing in it.  A parse-rejected commit leaves the
 * saved value untouched.  Compose does NOT blur on taps outside focusables —
 * the screen root clears focus on background taps, and the dispose hook catches
 * tab switches, so a pending edit is never silently dropped.
 */
@Composable
private fun NumField(
    label: String,
    value: String,
    modifier: Modifier = Modifier,
    keyboard: KeyboardType = KeyboardType.Decimal,
    /**
     * #1054: the wire width this field is encoded at, when it has one. An
     * entry outside it is CLAMPED on commit, so the value stored (and pushed)
     * is the value the field then shows — before this the screen kept 40000
     * for a Servo Hz whose frame carried -25536. Null for the fields that are
     * floats on the wire and have no such edge.
     */
    range: IntRange? = null,
    onCommit: (String) -> Unit,
) {
    var text by remember { mutableStateOf(value) }
    // Set by a keystroke, cleared when the field is left.
    var typing by remember { mutableStateOf(false) }
    LaunchedEffect(value) { if (!typing) text = value }
    var focused by remember { mutableStateOf(false) }
    val focusManager = LocalFocusManager.current
    val commit: (String) -> Unit = { entered ->
        val clamped = range?.let { r -> entered.toIntOrNull()?.coerceIn(r)?.toString() } ?: entered
        onCommit(clamped)
    }
    val pending by androidx.compose.runtime.rememberUpdatedState(Triple(text.takeIf { typing }, value, commit))
    androidx.compose.runtime.DisposableEffect(Unit) {
        onDispose {
            val (t, v, commit) = pending
            if (t != null && t != v) commit(t)
        }
    }
    OutlinedTextField(
        value = text,
        onValueChange = { text = it; typing = true },
        label = { Text(label) },
        singleLine = true,
        keyboardOptions = KeyboardOptions(keyboardType = keyboard, imeAction = ImeAction.Done),
        keyboardActions = KeyboardActions(onDone = { focusManager.clearFocus() }),
        modifier = modifier.width(fieldWidth(value, label)).onFocusChanged { st ->
            if (focused && !st.isFocused) {
                if (typing && text != value) commit(text)
                typing = false
            }
            focused = st.isFocused
        },
    )
}

/** What the value in the field beside it counts in.  Large text wraps, so that the value has room. */
@Composable
private fun ValueUnit(text: String) = Text(
    text,
    Modifier.widthIn(max = 120.dp),
    style = MaterialTheme.typography.bodySmall,
    color = MaterialTheme.colorScheme.onSurfaceVariant,
)

/** The trigger menu, in `PyroTriggerMode` order: index = mode. */
private val PYRO_TRIGGER_LABELS = listOf(
    "Time after apogee", "Altitude on descent", "Time after launch", "Time after burnout",
)

/**
 * iOS Pyro-tab channel section: Enabled toggle; when enabled, the trigger
 * picker + unit-aware value field (canonical storage: seconds for modes 0, 2
 * and 3, METERS for mode 1 — entered/shown in the display unit, #160) + the
 * iOS explainer caption; for an ascent mode (staging, air start) the two
 * tilt limits too (since launch, then when it fires), the two floors (min
 * height, min climb rate) and the "Delay until predicted tilt" toggle with,
 * while it is on, its predicted tilt and max delay; then the continuity test
 * controls.
 */
@Composable
private fun PyroChannelSection(
    channel: Int,
    enabled: Boolean,
    mode: Int,
    value: Float,
    maxTiltDeg: Int,
    maxTiltEverDeg: Int,
    minHeightM: Float,
    minClimbMps: Float,
    untilTiltOn: Boolean,
    untilTiltDeg: Int,
    untilMaxDelayS: Float,
    session: DeviceSession?,
    onTestFire: ((Int) -> Unit)?,
    onEnabled: (Boolean) -> Unit,
    onMode: (Int) -> Unit,
    onValue: (Float) -> Unit,
    onTilt: (Int) -> Unit,
    onTiltEver: (Int) -> Unit,
    onMinHeight: (Float) -> Unit,
    onMinClimb: (Float) -> Unit,
    onUntilOn: (Boolean) -> Unit,
    onUntilTilt: (Int) -> Unit,
    onUntilMax: (Float) -> Unit,
) {
    Section("Pyro Channel $channel") {
        ToggleRow("Enabled", enabled, onChange = onEnabled)
        if (enabled) {
            // Seconds for every mode but altitude on descent.
            val isTime = PyroTriggerRule.isTime(mode)
            val ascent = PyroTriggerRule.isAscent(mode)
            // Four triggers no longer fit a segmented row (the #1485 rate
            // menu's reason), so a menu. Re-picking the same one sends
            // nothing, as the segmented row did.
            DropdownField(
                "Trigger", PYRO_TRIGGER_LABELS, mode,
                { if (it != mode) onMode(it) }, Modifier.fillMaxWidth(),
            )
            val units = com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem.current
            val imperial = units == com.tinkerbug.tinkerrocket.session.UnitSystem.IMPERIAL
            // An ascent delay is read back to 0.01 s, so it is shown so.
            val display =
                if (ascent) String.format(Locale.ROOT, "%.2f", value)
                else if (isTime) PyroTriggerRule.delayText(value)
                else String.format(
                    Locale.ROOT, "%.0f",
                    UnitFormatter.altitudeValue(value.toDouble(), units),
                )
            Row(
                Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                NumField(PyroTriggerRule.valueLabel(mode, untilTiltOn), display, Modifier.weight(1f)) { s ->
                    // #1775: an entry that is not a finite number ("NaN"
                    // parses) leaves the saved value as it is, as an
                    // unparseable one always did. A finite one the rocket
                    // would refuse is stored, so the field and the settings
                    // agree: the range caption below turns red, and the
                    // syncer sends no pyro config until it passes.
                    PyroTriggerRule.entry(s)?.let { v ->
                        onValue(
                            if (isTime) v
                            else UnitFormatter.altitudeToMeters(v.toDouble(), units).toFloat(),
                        )
                    }
                }
                ValueUnit(
                    when (mode) {
                        PyroTriggerRule.MODE_TIME_AFTER_APOGEE -> "s after apogee"
                        PyroTriggerRule.MODE_TIME_AFTER_LAUNCH -> "s after launch"
                        PyroTriggerRule.MODE_TIME_AFTER_BURNOUT -> "s after burnout"
                        else -> "${UnitFormatter.altitudeUnit(units)} on descent"
                    },
                )
            }
            // The help and the range read as one caption (owner, 2026-12-06),
            // as on iOS.
            Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                Caption(PyroTriggerRule.triggerHelp(mode, untilTiltOn))
                // #1775: red, and the pyro config held back by the syncer,
                // while this channel's saved trigger is one the rocket
                // refuses: a channel switched to altitude before its value is set,
                // or a value typed outside the range.
                RangeLine(PyroTriggerRule.rangeText(mode, imperial), PyroTriggerRule.acceptsValue(mode, value))
            }
            if (ascent) {
                // The two tilt limits, whole degrees. An entry that is not
                // one stores nothing, and one the rocket refuses is stored
                // and shown red, as the delay is (#1775): the syncer sends no
                // pyro config until both pass.
                // 1. Since launch, latched: one moment past it after launch
                //    and the channel never fires that flight. Its range
                //    starts at the tilt when it fires, as entered.
                NumField(
                    "Max tilt since launch (°)", maxTiltEverDeg.toString(), Modifier.fillMaxWidth(),
                    keyboard = KeyboardType.Number,
                ) { s ->
                    PyroTriggerRule.tiltEntry(s)?.let(onTiltEver)
                }
                RangeLine(
                    PyroTriggerRule.tiltEverRangeText(maxTiltDeg),
                    PyroTriggerRule.acceptsTiltEver(maxTiltEverDeg, maxTiltDeg),
                )
                // 2. When it fires: read when the delay runs out (and while
                //    the channel waits its turn); over it then, the channel
                //    never fires that flight.
                NumField(
                    "Max tilt when it fires (°)", maxTiltDeg.toString(), Modifier.fillMaxWidth(),
                    keyboard = KeyboardType.Number,
                ) { s ->
                    PyroTriggerRule.tiltEntry(s)?.let(onTilt)
                }
                RangeLine(PyroTriggerRule.tiltRangeText(), PyroTriggerRule.acceptsTilt(maxTiltDeg))
                // 3, 4. The floors, read when the delay runs out. Stored in
                // meters and m/s, shown in whole display units; NumField
                // commits only changed text, so a value left as loaded keeps
                // the stored one (15 m shown as 49 ft stays 15 m).
                NumField(
                    "Min height above pad (${if (imperial) "ft" else "m"})",
                    PyroTriggerRule.minHeightText(minHeightM, imperial), Modifier.fillMaxWidth(),
                ) { s ->
                    PyroTriggerRule.floorEntry(s, imperial)?.let(onMinHeight)
                }
                RangeLine(PyroTriggerRule.minHeightRangeText(imperial), PyroTriggerRule.acceptsMinHeight(minHeightM))
                NumField(
                    "Min climb rate (${if (imperial) "ft/s" else "m/s"})",
                    PyroTriggerRule.minClimbText(minClimbMps, imperial), Modifier.fillMaxWidth(),
                ) { s ->
                    PyroTriggerRule.floorEntry(s, imperial)?.let(onMinClimb)
                }
                RangeLine(PyroTriggerRule.minClimbRangeText(imperial), PyroTriggerRule.acceptsMinClimb(minClimbMps))
                // 5. Delay until predicted tilt, off by default: the delay
                //    becomes the earliest it fires, and from then it waits
                //    for the predicted tilt, or the max delay. Its two
                //    fields show only while it is on, and are kept while it
                //    is off. Each is stored as entered and shown red when
                //    the rocket refuses it, as the fields above are.
                ToggleRow("Delay until predicted tilt", untilTiltOn, onChange = onUntilOn)
                if (untilTiltOn) {
                    NumField(
                        "Predicted tilt (°)", untilTiltDeg.toString(), Modifier.fillMaxWidth(),
                        keyboard = KeyboardType.Number,
                    ) { s ->
                        PyroTriggerRule.tiltEntry(s)?.let(onUntilTilt)
                    }
                    // The help and the range read as one caption (owner,
                    // 2026-12-06), as on iOS.
                    Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                        Caption(PyroTriggerRule.UNTIL_TILT_CAPTION)
                        // Up to the tilt when it fires, as entered.
                        RangeLine(
                            PyroTriggerRule.untilTiltRangeText(maxTiltDeg),
                            PyroTriggerRule.acceptsUntilTilt(untilTiltDeg, maxTiltDeg),
                        )
                    }
                    // Shown and entered as the Delay is, on the Delay's clock.
                    Row(
                        Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.spacedBy(8.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        NumField(
                            "Max delay", String.format(Locale.ROOT, "%.2f", untilMaxDelayS), Modifier.weight(1f),
                        ) { s ->
                            PyroTriggerRule.entry(s)?.let(onUntilMax)
                        }
                        ValueUnit(
                            if (mode == PyroTriggerRule.MODE_TIME_AFTER_LAUNCH) "s after launch" else "s after burnout",
                        )
                    }
                    Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                        Caption(PyroTriggerRule.UNTIL_MAX_DELAY_CAPTION)
                        RangeLine(
                            PyroTriggerRule.untilMaxDelayRangeText(value),
                            PyroTriggerRule.acceptsUntilMaxDelay(untilMaxDelayS, value),
                        )
                    }
                }
                Caption(PyroTriggerRule.ASCENT_EXPLANATION)
            }
        }
        session?.let { PyroTestControls(it, channel, onTestFire) }
    }
}

/**
 * iOS PyroChannelTestControls twin — a CHILD composable so telemetry-rate
 * recomposition stays contained (the #361 keyboard fix; the Settings screen
 * itself reads no telemetry).  Direct connected rocket links only.  Test
 * Pyro Channel opens the full-screen test fire (#1650, [onTestFire]); a
 * base station's test fire opens from the dashboard's relay pyro tiles.
 */
@Composable
private fun PyroTestControls(session: DeviceSession, channel: Int, onTestFire: ((Int) -> Unit)?) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    if (session.isBaseStation) return
    val connected by session.isConnected.collectAsState()
    if (!connected) return

    val armed by remember(session) {
        session.telemetry.map { it.pyroArmed }.distinctUntilChanged()
    }.collectAsState(initial = false)
    val fired by remember(session, channel) {
        session.telemetry.map { it.pyroFired(channel) }.distinctUntilChanged()
    }.collectAsState(initial = false)
    // #828: was `telemetry.pyroCont(channel)` ANDed with a LIVE check and
    // drawn green/red. That collapse cannot express "never measured this
    // session", so an untested channel rendered as a confident MEASURED open
    // — read by an operator as a dead igniter or a spent charge, on a channel
    // that is in fact live. The flow already folds in connection and the #297
    // live gate, and emits only when the verdict changes.
    val continuity by remember(session, channel) {
        session.pyroContinuityFlow(channel)
    }.collectAsState(initial = PyroContinuity.NO_DATA)
    val inflight by remember(session) {
        session.telemetry.map { it.state == "INFLIGHT" }.distinctUntilChanged()
    }.collectAsState(initial = false)
    val contPendingUntil by session.contTestPendingUntil.collectAsState()

    // iOS contTestActive: a 5 s reveal window after a manual test, so the
    // readout is visible even while unarmed.
    var contTestActive by remember { mutableStateOf(false) }
    LaunchedEffect(contTestActive) {
        if (contTestActive) {
            delay(5_000)
            contTestActive = false
        }
    }
    // TESTING ends on a clock edge — tick until the window expires.
    var nowMs by remember { mutableStateOf(System.currentTimeMillis()) }
    LaunchedEffect(contPendingUntil) {
        // The state and the loop condition must read the SAME sample —
        // sampling twice lets the deadline fall between them and strands the
        // spinner on forever (nothing rewrites nowMs once the loop exits).
        while (true) {
            nowMs = System.currentTimeMillis()
            if ((contPendingUntil[channel] ?: 0L) <= nowMs) break
            delay(150)
        }
    }
    val testing = (contPendingUntil[channel] ?: 0L) > nowMs

    if (armed || contTestActive) {
        Row(
            Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text("Continuity", style = MaterialTheme.typography.bodyLarge)
            if (testing) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    CircularProgressIndicator(Modifier.size(14.dp), strokeWidth = 1.5.dp)
                    Text(
                        "TESTING",
                        style = MaterialTheme.typography.bodyMedium,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            } else {
                TrPyroContinuityBadge(
                    state = continuity,
                    dotSize = 8.dp,
                    // This row sits beside a bodyLarge label, so it overrides
                    // the badge's compact default rather than forking it.
                    textStyle = MaterialTheme.typography.bodyMedium,
                )
            }
        }
    }
    val blocked = armed || fired || inflight
    if (!blocked) {
        // Rail gate (iOS PyroChannelTestControls twin): with the FC powered
        // off the OC refuses cmd 35 outright — a queued test would deliver
        // its ARM pulse at the next power-on — so don't offer a button that
        // can only be refused.  pwrPinOn reads false until the first
        // telemetry frame, which fails safe to disabled (#377).
        val railOn by remember(session) {
            session.telemetry.map { it.pwrPinOn }.distinctUntilChanged()
        }.collectAsState(initial = false)
        // Nor while the rocket sends a file, or nothing at all: a test would
        // wait there and run later.
        val pathBlock by remember(session) { session.pyroPathBlockFlow() }
            .collectAsState(initial = session.pyroPathBlock())
        val canTest = railOn && pathBlock == null
        TextButton(
            enabled = canTest,
            onClick = {
                session.sendPyroContTest(channel)
                contTestActive = true
            },
        ) { Text("Test Continuity") }
        // Same gates: the OC refuses cmd 36 with the rail off, since a queued
        // fire would go off at the next power-on.
        if (onTestFire != null) {
            TextButton(enabled = canTest, onClick = { onTestFire(channel) }) {
                Text("Test Pyro Channel", color = if (canTest) tr.statusWarn else Color.Unspecified)
            }
        }
        if (!canTest) {
            Text(
                pathBlock?.text ?: "Power on the rocket to test.",
                style = MaterialTheme.typography.bodySmall,
                color = tr.statusWarn,
            )
        }
    }
}

/** Logging-rate choices in picker order (iOS `RocketProfile.imuRateChoices`). */
private val IMU_RATE_CHOICES: List<Pair<String, Int>> = listOf(
    "4k Dynamic" to RocketProfile.IMU_RATE_DYNAMIC,
    "8k Dynamic" to RocketProfile.IMU_RATE_DYNAMIC_8K,
    "1k" to 960,
    "2k" to 1920,
    "4k" to 3840,
    "8k" to 7680,
)

/** iOS `SettingsView.imuRateFooter`. */
private fun imuRateCaption(rate: Int, maxHz: Int?, gnssLogHoldsImuAt4k: Boolean = false): String {
    // The mosaic-G5's detailed GNSS log is what holds this board at 4k.
    val gnssHint = if (gnssLogHoldsImuAt4k) " The 8k rates need GNSS Logging set to Reduced." else ""
    if (maxHz != null && RocketProfile.imuRatePeakHz(rate) > maxHz) {
        return "This board logs at up to $maxHz Hz. It keeps its current rate until you " +
            "pick a supported one." + gnssHint
    }
    if (gnssHint.isNotEmpty()) {
        return "With detailed GNSS logging, this board logs at up to 4k." + gnssHint
    }
    return when (rate) {
        RocketProfile.IMU_RATE_DYNAMIC ->
            "Logs at 4k (3840 Hz) through boost and coast, then 1k (960 Hz) once " +
                "recovery deploys, so the log doesn’t fill under canopy."
        RocketProfile.IMU_RATE_DYNAMIC_8K ->
            "Logs at 8k (7680 Hz) through boost and coast, then 1k (960 Hz) once " +
                "recovery deploys. Fills the log twice as fast as 4k Dynamic until recovery deployment."
        else ->
            "IMU samples logged per second (960, 1920, 3840 or 7680 Hz). Higher rates " +
                "catch more shock and vibration and fill the log faster; control is " +
                "unaffected. Applies on the pad, never mid-flight."
    }
}

/**
 * Battery type, cmd 88 (iOS General-tab "Battery" section): what the rocket's
 * 2S pack is, which the board judges it by. Locked while flying, and until the
 * rocket says it has the setting. [supported]: a readback carried it. [code]:
 * what the connected board says of its pack.
 */
@Composable
internal fun BatteryTypeSection(
    setting: Int,
    connected: Boolean,
    haveConfig: Boolean,
    supported: Boolean,
    inflight: Boolean,
    code: BatteryCode,
    board: BoardFamily?,
    onSelect: (Int) -> Unit,
) {
    val types = BatteryType.entries
    val type = BatteryType.of(setting) ?: BatteryType.LIPO
    Section("Battery") {
        GatedControls(enabled = !connected || (supported && !inflight)) {
            DropdownField("Battery Type", types.map { it.label }, types.indexOf(type), { onSelect(types[it].raw) })
        }
        Caption(
            when {
                connected && inflight -> "Locked while the rocket is flying."
                connected && haveConfig && !supported -> "Update this board’s firmware to use this setting."
                else -> BatteryText.settingCaption(type, code, board)
            },
        )
    }
}

/**
 * GNSS log, cmd 79 (iOS General-tab "GNSS Logging" section): what the rocket
 * logs of a Septentrio mosaic-G5's data, all of it with the IMU at most 4k or
 * its position and once-a-second raw measurements with the 8k rates open.
 * Beside the rate because it moves the rate's limit; the rate menu follows
 * the rocket's `irmax`. Locked while flying, and until the rocket says it has
 * the setting.
 */
@Composable
private fun GnssLogSection(
    setting: Int,
    connected: Boolean,
    haveConfig: Boolean,
    reported: Int?,
    receiver: String?,
    reaches8k: Boolean,
    inflight: Boolean,
    onSelect: (Int) -> Unit,
) {
    Section("GNSS Logging") {
        GatedControls(enabled = !connected || (reported != null && !inflight)) {
            SegmentedPicker(listOf("Detailed", "Reduced"), setting.coerceIn(0, 1), onSelect = onSelect)
        }
        Caption(gnssLogCaption(setting, connected, haveConfig, reported, receiver, reaches8k, inflight))
    }
}

/** iOS `SettingsView.gnssLogFooter`. */
private fun gnssLogCaption(
    setting: Int,
    connected: Boolean,
    haveConfig: Boolean,
    reported: Int?,
    receiver: String?,
    reaches8k: Boolean,
    inflight: Boolean,
): String {
    if (connected) {
        if (inflight) return "Locked while the rocket is flying."
        if (haveConfig && reported == null) {
            return "Update this board’s firmware to use this setting."
        }
    }
    return gnssLogModesCaption(receiver, setting, reaches8k)
}

/**
 * GNSS Logging's caption: for a receiver whose raw data the setting thins
 * (the mosaic-G5, and the PX1105R / the Beetle's PX100), the IMU limit the
 * selected setting gives first (user 2026-11-30: Detailed holds the IMU at
 * 4k, Reduced allows the board's 8k), then what Detailed and Reduced mean.
 * The GNSS board holds the IMU at 4k whatever the setting (firmware
 * imuRateMaxForGnss, gnss_log_policy.h). iOS twin: GnssLogCopy.caption.
 */
/**
 * IMU Mounting's captions. Fin clocking only matters where there are fins to
 * line up (AppFeatures.finControl); the Beetle has none (user 2026-11-30), so
 * it sets the nose axis alone. iOS twin: MountingCopy.caption.
 */
internal fun mountingCaption(manual: Boolean, finControl: Boolean): String = when {
    manual && finControl ->
        "Set the board axis that points to the nose and the fin clocking. Required for roll control or flight stabilization."
    manual -> "Set the board axis that points to the nose."
    finControl ->
        "Finds the nose axis from gravity on the pad. It can’t find fin clocking, so don’t use it for roll control or flight stabilization."
    else -> "Finds the nose axis from gravity on the pad."
}

/**
 * GNSS Logging is hidden for a u-blox (user 2026-11-30): it sends no raw data,
 * so the setting changes nothing. An unknown receiver shows it. iOS twin:
 * GnssLogCopy.showsSection.
 */
internal fun gnssLogSectionShown(receiver: String?): Boolean = receiver != "u-blox"

internal fun gnssLogModesCaption(receiver: String?, setting: Int, reaches8k: Boolean): String {
    val modes = "Detailed logs all of the receiver’s data. Reduced logs its raw measurements once a second."
    return when {
        receiver == "mosaic-G5" || receiver == "PX1105R" ->
            if (setting == RocketProfile.GNSS_LOG_REDUCED) {
                (if (reaches8k) "Reduced GNSS logging allows IMU logging rate up to 8k. " else "") + modes
            } else {
                "Detailed GNSS logging limits IMU logging rate to 4k. $modes"
            }
        receiver == "gnss-sdr-dev" ->
            "This receiver limits IMU logging rate to 4k. $modes It logs the same either way."
        !receiver.isNullOrEmpty() -> "$modes This receiver logs the same either way."
        else -> "$modes With a mosaic-G5 or PX100, Detailed limits IMU logging rate to 4k."
    }
}

/**
 * GNSS antenna offset, cmd 81 (iOS General-tab "GNSS Antenna Offset"
 * section): where the GNSS antenna sits relative to the flight computer's
 * IMU, in the board's own axes, for the raw-GNSS navigation filter (a
 * mosaic-G5, a PX1105R / PX100 or the GNSS board).
 * Unknown is sent at once; Measured only opens the three fields, empty while
 * the setting is Unknown, and the offset goes out when they are committed (blur /
 * Done) with all three valid — zeros sent on the switch would tell the
 * filter the antenna sits on the IMU. Locked while flying, and until the
 * rocket says it has the setting.
 */
@Composable
internal fun AntennaOffsetSection(
    offset: AntennaOffset,
    connected: Boolean,
    haveConfig: Boolean,
    reported: AntennaOffset?,
    reportedByFlightComputer: Boolean,
    receiver: String?,
    inflight: Boolean,
    /** Why the rocket would refuse [offset], in red under it. */
    refusal: String? = null,
    onCommit: (AntennaOffset) -> Unit,
) {
    // Local, so the picker can say Measured before anything is stored
    // (iOS antennaDraft).
    var measured by remember { mutableStateOf(offset.known) }
    var xText by remember { mutableStateOf(offset.xMm.toString()) }
    var yText by remember { mutableStateOf(offset.yMm.toString()) }
    var zText by remember { mutableStateOf(offset.zMm.toString()) }
    // Typing not yet committed (iOS antennaTyped): set by a keystroke,
    // cleared when the three go out. Until the user types, an empty field
    // is no error, and leaving the screen commits nothing — a Measured
    // offset shown and left alone is never sent again.
    var typed by remember { mutableStateOf(false) }
    // The saved offset replaces what is shown when it changes, but not while
    // the user is typing (the NumField rule).
    LaunchedEffect(offset) {
        if (!typed) {
            measured = offset.known
            xText = offset.xMm.toString()
            yText = offset.yMm.toString()
            zText = offset.zMm.toString()
        }
    }
    val focusManager = LocalFocusManager.current
    // Reads the CURRENT state, so a field disposed after the switch to
    // Unknown cannot commit its text and undo it.
    val commit: () -> Unit = {
        val x = AntennaOffset.parseMm(xText)
        val y = AntennaOffset.parseMm(yText)
        val z = AntennaOffset.parseMm(zText)
        if (measured && x != null && y != null && z != null) {
            val next = AntennaOffset.of(true, x, y, z)
            typed = false
            if (next != offset) onCommit(next)
        }
    }
    Section("GNSS Antenna Offset") {
        GatedControls(enabled = !connected || (reported != null && !inflight)) {
            SegmentedPicker(listOf("Unknown", "Measured"), if (measured) 1 else 0) { i ->
                if (i == 1) {
                    // An Unknown offset's zeros are no measurement: the
                    // fields start empty, so nothing can go out until all
                    // three are typed.
                    if (!offset.known) {
                        xText = ""
                        yText = ""
                        zText = ""
                        typed = false
                    }
                    measured = true
                } else {
                    measured = false
                    typed = false
                    focusManager.clearFocus()
                    onCommit(AntennaOffset.UNKNOWN)
                }
            }
            if (measured) {
                val pending by androidx.compose.runtime.rememberUpdatedState(commit)
                androidx.compose.runtime.DisposableEffect(Unit) {
                    onDispose { if (typed) pending() }
                }
                AntennaMmField("Board X", xText, typed, { xText = it; typed = true }, commit)
                AntennaMmField("Board Y", yText, typed, { yText = it; typed = true }, commit)
                AntennaMmField("Board Z", zText, typed, { zText = it; typed = true }, commit)
                if (typed) {
                    antennaInputError(xText, yText, zText)?.let { error ->
                        Text(
                            error,
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.error,
                        )
                    }
                }
            }
        }
        RefusedLine(refusal)
        Caption(
            antennaOffsetCaption(
                measured, offset, connected, haveConfig, reported, reportedByFlightComputer,
                receiver, inflight,
            ),
        )
    }
}

/**
 * One millimeter field: commits on blur or Done (the NumField rule). Shown
 * as an error only once [typed], so a fresh draft's empty fields are not.
 */
@Composable
private fun AntennaMmField(
    label: String,
    text: String,
    typed: Boolean,
    onText: (String) -> Unit,
    onCommit: () -> Unit,
) {
    var focused by remember { mutableStateOf(false) }
    val focusManager = LocalFocusManager.current
    OutlinedTextField(
        value = text,
        onValueChange = onText,
        label = { Text(label) },
        suffix = { Text("mm") },
        singleLine = true,
        isError = typed && AntennaOffset.parseMm(text) == null,
        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal, imeAction = ImeAction.Done),
        keyboardActions = KeyboardActions(onDone = { focusManager.clearFocus() }),
        modifier = Modifier.fillMaxWidth().onFocusChanged { st ->
            if (focused && !st.isFocused) onCommit()
            focused = st.isFocused
        },
    )
}

/** iOS `SettingsView.antennaInputError`: which typed fields the firmware would refuse. */
internal fun antennaInputError(x: String, y: String, z: String): String? {
    val bad = listOf("X" to x, "Y" to y, "Z" to z)
        .filter { AntennaOffset.parseMm(it.second) == null }
        .map { it.first }
    if (bad.isEmpty()) return null
    return "Board " + bad.joinToString(", ") +
        ": enter whole millimeters from -2000 to 2000. Nothing is sent until all three are."
}

/**
 * iOS `SettingsView.antennaOffsetFooter`. [reportedByFlightComputer]: the
 * readback is the flight computer's own ("antsrc":"fc"), not the out
 * computer's copy of what it last relayed.
 */
internal fun antennaOffsetCaption(
    measuredShown: Boolean,
    profile: AntennaOffset,
    connected: Boolean,
    haveConfig: Boolean,
    reported: AntennaOffset?,
    reportedByFlightComputer: Boolean,
    receiver: String?,
    inflight: Boolean,
): String {
    var text = if (measuredShown) {
        "From the flight computer’s IMU chip to the center of the GNSS antenna, in mm along " +
            "the board’s axes: +X forward, +Y left, +Z out of the component side. Within 2–3 cm " +
            "is enough."
    } else {
        "Unknown (the default): the flight computer allows for a GNSS antenna up to 30 cm from " +
            "its IMU. Measuring it sharpens attitude while the rocket turns fast, as when the " +
            "drogue opens."
    }
    if (!connected) return text
    if (inflight) return "$text Locked while the rocket is flying."
    if (!haveConfig) return text
    if (reported == null) return "$text Update this board’s firmware to use this setting."
    val note = antennaOffsetReceiverNote(receiver)
    text += when {
        measuredShown && !profile.known -> " Not sent yet: enter all three, then tap Done."
        reported == profile && reportedByFlightComputer ->
            if (note == null) " In use by the flight computer." else " Held by the flight computer."
        reported == profile -> " Sent to the board; the flight computer has not reported it yet."
        reportedByFlightComputer -> " The flight computer reports ${reported.label}."
        else -> " The out computer holds ${reported.label}; the flight computer has not reported it yet."
    }
    note?.let { text += it }
    return text
}

/** The receivers whose flight filter ignores the offset (see [antennaOffsetReceiverNote]). */
internal val ANTENNA_UNUSED_RECEIVERS = setOf("u-blox", "LC86G")

/**
 * iOS `AntennaOffsetCopy.receiverNote`: the raw-GNSS navigation filter takes
 * the offset, and it flies with a mosaic-G5, a PX1105R / PX100 or the GNSS
 * board; the filter that flies with a u-blox (GpsInsEKF) or the retired
 * Beetle V1's LC86G ignores it. It said only the mosaic-G5's used it, and the
 * V10 board's out computer now names a PX1105R carrier (#1797). A name this
 * app does not know gets no note: never a guess that the offset is unused.
 * The name cannot tell an image built without the raw filter (the plain auto
 * image, which flies GpsInsEKF on a mosaic-G5 and nothing on the GNSS board):
 * there the offset is kept but not used, and no note says so. Null where the
 * offset is used or the receiver is not known.
 */
internal fun antennaOffsetReceiverNote(receiver: String?): String? =
    if (receiver in ANTENNA_UNUSED_RECEIVERS) {
        " This receiver’s navigation filter does not use it; the rocket keeps it for a mosaic-G5, PX100 or " +
            "GNSS board."
    } else {
        null
    }

/**
 * iOS segmented Picker analog: evenly-split single-select chips.  Labels
 * stay on ONE line and shrink to fit instead of wrapping — an equal-weight
 * four-up row is narrower than "Dynamic" at body size, and a chip reading
 * "Dynami / c" is worse than a smaller one that reads.
 */
@Composable
private fun SegmentedPicker(
    options: List<String>,
    selected: Int,
    enabled: Boolean = true,
    onSelect: (Int) -> Unit,
) {
    val style = MaterialTheme.typography.labelMedium
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
        options.forEachIndexed { i, label ->
            FilterChip(
                selected = i == selected,
                onClick = { if (i != selected) onSelect(i) },
                enabled = enabled,
                label = {
                    BasicText(
                        label,
                        maxLines = 1,
                        style = style.copy(
                            color = LocalContentColor.current,
                            textAlign = TextAlign.Center,
                        ),
                        modifier = Modifier.fillMaxWidth(),
                        // In dp: with large text, too, it shrinks until it fits.
                        autoSize = TextAutoSize.StepBased(
                            minFontSize = with(LocalDensity.current) { 7.dp.toSp() }, maxFontSize = style.fontSize,
                        ),
                    )
                },
                modifier = Modifier.weight(1f),
            )
        }
    }
}

/** iOS Form footer caption. */
@Composable
private fun Caption(text: String) {
    Text(
        text,
        style = MaterialTheme.typography.bodySmall,
        color = MaterialTheme.colorScheme.onSurfaceVariant,
    )
}

/**
 * iOS wheel/menu Picker analog: labeled dropdown.  Opening it leaves the field
 * being typed in: what is typed there was meant for the choice so far (a pyro
 * channel's value, before another trigger).
 */
@Composable
private fun DropdownField(
    label: String,
    options: List<String>,
    selected: Int,
    onSelect: (Int) -> Unit,
    modifier: Modifier = Modifier,
    enabled: Boolean = true,
) {
    var open by remember { mutableStateOf(false) }
    val focusManager = LocalFocusManager.current
    Box(modifier) {
        OutlinedButton(
            onClick = {
                focusManager.clearFocus()
                open = true
            },
            modifier = Modifier.fillMaxWidth(),
            enabled = enabled,
        ) {
            Text("$label: ${options.getOrElse(selected) { "?" }}")
        }
        DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
            options.forEachIndexed { i, o ->
                DropdownMenuItem(text = { Text(o) }, onClick = { open = false; onSelect(i) })
            }
        }
    }
}

/**
 * iOS "Active on this board" row: the device-reported ACTIVE mounting beside the
 * SETTING (a v3-orientation FC reports it via imu_orient; hidden
 * until then).  A child composable so the session flows don't recompose the
 * whole Settings screen.
 */
@Composable
private fun ActiveOrientRow(session: DeviceSession) {
    val name by session.imuOrientationName.collectAsState()
    val mode by session.imuOrientationMode.collectAsState()
    if (name.isEmpty()) return
    SideBySide {
        Text("Active on this board", Modifier.padding(end = 8.dp), style = MaterialTheme.typography.bodyLarge)
        Text(
            "$name (${mode.label})",
            style = MaterialTheme.typography.bodyLarge,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

@Composable
private fun TextPromptDialog(
    title: String,
    initial: String,
    onDismiss: () -> Unit,
    onConfirm: (String) -> Unit,
) {
    var text by remember { mutableStateOf(initial) }
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text(title) },
        text = { OutlinedTextField(value = text, onValueChange = { text = it }, singleLine = true) },
        confirmButton = { TextButton(onClick = { onConfirm(text) }) { Text("OK") } },
        dismissButton = { TextButton(onClick = onDismiss) { Text("Cancel") } },
    )
}

// iOS formatInt / formatDecimal: whole values print as integers, everything
// else via "%.6f" with trailing zeros stripped.  Kotlin's toString() would
// render small magnitudes in scientific notation — a Drag k of 0.0005 showed
// as "5.0E-4", which is both an iOS mismatch and a number nobody wants to
// retype.
private fun plainDecimal(v: Double): String =
    String.format(Locale.ROOT, "%.6f", v).trimEnd('0').let { if (it.endsWith(".")) it + "0" else it }

private fun fmt(f: Float): String =
    if (f == f.toLong().toFloat()) f.toLong().toString() else plainDecimal(f.toDouble())

private fun fmtD(d: Double): String =
    if (d == d.toLong().toDouble()) d.toLong().toString() else plainDecimal(d)
