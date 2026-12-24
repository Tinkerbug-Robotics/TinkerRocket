package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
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
import androidx.compose.material3.Icon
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
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.focus.onFocusChanged
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalFocusManager
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.BuildConfig
import com.tinkerbug.tinkerrocket.app.theme.TrPyroContinuityBadge
import com.tinkerbug.tinkerrocket.protocol.AntennaOffset
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.LoraTxSlots
import com.tinkerbug.tinkerrocket.session.LoraRegion
import com.tinkerbug.tinkerrocket.session.LoraRegionText
import com.tinkerbug.tinkerrocket.session.LoraAutoApply
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.CalAdvisory
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.BoardCalibration
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.ProfileRollWaypoint
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.FlightComputerNotice
import com.tinkerbug.tinkerrocket.session.SettingsAccess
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
 * Roll-waypoint + fin-layout editors land in a later batch.
 *
 * All mutations hop to the fleet dispatcher (single-writer contract).
 */
@Composable
fun SettingsScreen(
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    fleetScope: CoroutineScope,
    session: DeviceSession? = null,
    preflight: com.tinkerbug.tinkerrocket.session.PreflightStore? = null,
    // #624: the network identity pair, so a device whose network ID has
    // drifted can be fixed HERE rather than only in Device Manager, which
    // cannot be opened while connected. Nullable so existing call sites and
    // tests compile unchanged; the section simply does not render without them.
    network: AppNetworkStore? = null,
    knownDevices: com.tinkerbug.tinkerrocket.session.KnownDeviceStore? = null,
    // Opens the dashboard's Firmware tool. Offered while the flight computer is
    // off or not running, when an update may be the only way forward; null (the
    // default) leaves the button out, so existing call sites are unchanged.
    onOpenFirmware: (() -> Unit)? = null,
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
     * docs/plans/rockets-and-devices.md: the board settings set to edit, from
     * the Rocket screen.  Null (the dashboard's Settings tab) is the
     * connected board's set in the rocket it is in.  Live when that board is
     * connected and bound to this set; otherwise offline: the device-state
     * sections are hidden and edits are queued ([RocketProfileStore.updateOffline]).
     */
    settingsId: java.util.UUID? = null,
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
    val boundId by syncer.boundSettingsId.collectAsState()
    val linkUp by (
        session?.isConnected ?: kotlinx.coroutines.flow.MutableStateFlow(false)
        ).collectAsState()
    val directLink = session != null && linkUp && !session.isBaseStation
    val offline = settingsId != null && !(directLink && boundId == settingsId)
    if (onBack != null) androidx.activity.compose.BackHandler(onBack = onBack)
    SettingsBody(
        store, syncer, fleetScope,
        // Offline, nothing here may reach a board: device state is the
        // connected board's, and this set is not the one it flies.
        session = if (offline) null else session,
        preflight = preflight, network = network, knownDevices = knownDevices,
        onOpenFirmware = onOpenFirmware, onOpenAccelCal = onOpenAccelCal,
        onOpenMagCal = onOpenMagCal, onOpenGyroCal = onOpenGyroCal, onOpenPyroTest = onOpenPyroTest,
        settingsId = settingsId, offline = offline, onBack = onBack,
        onOpenReverseDriftCast = onOpenReverseDriftCast,
        rocketUpdates = rocketUpdates,
    )
}

@Composable
private fun SettingsBody(
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    fleetScope: CoroutineScope,
    session: DeviceSession?,
    @Suppress("UNUSED_PARAMETER") preflight: com.tinkerbug.tinkerrocket.session.PreflightStore?,
    network: AppNetworkStore?,
    knownDevices: com.tinkerbug.tinkerrocket.session.KnownDeviceStore?,
    onOpenFirmware: (() -> Unit)?,
    onOpenAccelCal: (() -> Unit)?,
    onOpenMagCal: (() -> Unit)?,
    onOpenGyroCal: (() -> Unit)?,
    onOpenPyroTest: ((Int) -> Unit)?,
    settingsId: java.util.UUID?,
    offline: Boolean,
    onBack: (() -> Unit)?,
    onOpenReverseDriftCast: ((java.util.UUID) -> Unit)?,
    rocketUpdates: com.tinkerbug.tinkerrocket.session.RocketUpdateStore?,
) {
    val profiles by store.profiles.collectAsState()
    val rockets by store.rockets.collectAsState()
    val activeId by store.activeId.collectAsState()
    val boundId by syncer.boundSettingsId.collectAsState()
    val syncState by syncer.syncState.collectAsState()
    val magAdvisory by syncer.magCalAdvisory.collectAsState()
    val sensorAdvisory by syncer.sensorCalAdvisory.collectAsState()
    val sentOffline by syncer.sentOfflineGroups.collectAsState()
    val unreportedGroups by syncer.unreportedGroups.collectAsState()
    val knownList by (
        knownDevices?.devices ?: kotlinx.coroutines.flow.MutableStateFlow(emptyList())
        ).collectAsState()
    // Which set: the one asked for; on the dashboard, the connected board's
    // set in its rocket (a base station shows the active one, read only).
    val editId = settingsId ?: if (session != null && !session.isBaseStation) boundId else activeId
    val active = editId?.let { id -> profiles.firstOrNull { it.id == id } }
    val rocket = active?.rocketId?.let { rid -> rockets.firstOrNull { it.id == rid } }
    val boardName = active?.lastUsedUnitID?.let { u ->
        knownList.firstOrNull { it.unitID == u }?.effectiveName?.ifEmpty { null } ?: u
    }
    // What this rocket's board has (AppEdition.kt): no fin or camera settings
    // for a Beetle, and none at all in the store edition.
    val features = rememberFeatures(session)
    // #1072: the roll sub-mode to restore when the control mode comes back
    // from Flight stabilization (iOS's savedRollUsesAngle). Null until the operator has
    // switched at least once this visit — the profile's own value stands then.
    var savedRollUsesAngle by remember { mutableStateOf<Boolean?>(null) }

    // #361 analog: never subscribe this screen to raw telemetry — the jog
    // gate collects a distinct-until-changed Boolean, so recomposition only
    // happens when the power state actually flips, not at telemetry rate.
    val powerOn by remember(session) {
        session?.telemetry?.map { it.pwrPinOn }?.distinctUntilChanged()
            ?: kotlinx.coroutines.flow.flowOf(false)
    }.collectAsState(initial = false)
    val connected by (
        session?.isConnected ?: kotlinx.coroutines.flow.MutableStateFlow(false)
        ).collectAsState()
    val canJog = session != null && connected && powerOn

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

    // "LoRa off" is DEVICE state (rocket NVS), not a profile field, so it is
    // read from the config readback and written straight to the session.
    // A Pair, not just the flag: "no readback yet" and "a readback without the
    // key" both leave loraTxDisabled null but mean different things — only the
    // second is a firmware that cannot do this, and only that one is worth
    // saying out loud.
    val loraTx: Pair<Boolean, Boolean?> by remember(session) {
        val f: kotlinx.coroutines.flow.Flow<Pair<Boolean, Boolean?>> =
            session?.rocketConfig
                ?.map { Pair(it != null, it?.loraTxDisabled) }
                ?.distinctUntilChanged()
                ?: kotlinx.coroutines.flow.flowOf(Pair(false, null))
        f
    }.collectAsState(initial = Pair(false, null))
    val haveConfig = loraTx.first
    val loraTxDisabled = loraTx.second
    // #1485: the fastest IMU rate the connected rocket flies. null while there
    // is nothing to go on (not connected, or no readback yet), so a profile
    // can still be set up for its rocket offline; a readback without "irmax"
    // is firmware from before the 8k rates.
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

    // Live: this set is the one the syncer bound for the connected board.
    val live = !offline && session != null && connected && !session.isBaseStation &&
        active != null && active.id == boundId

    // Self-apply (#144): persist the edit, then push just its group.  With the
    // board away the edit is queued instead, and goes out at its next connect
    // in this rocket.
    fun edit(group: ConfigGroup?, mutate: (RocketProfile) -> RocketProfile) {
        val id = active?.id ?: return
        fleetScope.launch {
            if (live) {
                store.update(id, mutate)
                group?.let { syncer.pushGroup(it) }
            } else {
                store.updateOffline(id, mutate)
            }
        }
    }

    var changingRocket by remember { mutableStateOf(false) }
    val focusManager = LocalFocusManager.current

    Column(
        Modifier
            .fillMaxSize()
            // Tap outside any field = blur = commit (see NumField).
            .pointerInput(Unit) {
                detectTapGestures(onTap = { focusManager.clearFocus() })
            }
            .verticalScroll(rememberScrollState())
            .padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(
            Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                if (onBack != null) TextButton(onClick = onBack) { Text("← Back") }
                Text("Rocket Settings", style = MaterialTheme.typography.titleLarge)
            }
            if (!offline) SyncBadge(syncState)
        }

        // The board is connected and in no rocket: nothing is read or sent
        // until it is in one (docs/plans/rockets-and-devices.md, step 3).
        val waiting = syncState as? SyncState.NeedsRocket
        if (settingsId == null && session != null && !session.isBaseStation && connected && waiting != null) {
            Section("Which rocket is ${waiting.boardName} in?") {
                Caption("Nothing is read from or sent to this board until it is in a rocket.")
                OutlinedButton(onClick = { changingRocket = true }) { Text("Choose rocket…") }
            }
            if (changingRocket) {
                ChangeRocketDialog(
                    unitId = waiting.unitId,
                    boardName = waiting.boardName,
                    store = store,
                    fleetScope = fleetScope,
                    connected = true,
                    title = "Which rocket is ${waiting.boardName} in?",
                    onDone = { changingRocket = false },
                )
            }
            return@Column
        }

        // Which of the sections below the rocket can honour right now
        // (core/session SettingsAccess.kt has the rule and why).  The flight
        // computer's settings need it running; the out computer's own radio and
        // network settings and the firmware update do not.  This used to be two
        // early returns that hid everything, the out computer's settings with
        // it, so an FC stuck in its boot locked out the screen around its fix.
        val access = settingsAccess(
            isConnected = session != null && connected,
            isBaseStation = session?.isBaseStation == true,
            hasReceivedTelemetry = hasTelemetry,
            pwrPinOn = powerOn,
            state = rocketState,
            bootStepReported = bootNotice.stepRaw != null,
            firmwareUpdateHeld = firmwareUpdateHeld,
        )

        // Send all writes only the flight computer's settings.
        if (!offline) RocketSyncSection(
            syncer = syncer, session = session, fleetScope = fleetScope,
            syncState = syncState, magAdvisory = magAdvisory, sensorAdvisory = sensorAdvisory,
            sentOffline = sentOffline, unreportedGroups = unreportedGroups,
            flightComputerUp = access.allowsFlightComputerSettings,
        )

        // ── The rocket this set belongs to ───────────────────────────────
        // (Replaces the profile chips: a board flies in one rocket, and the
        // Rockets screen is where rockets are added, renamed and deleted.)
        if (active != null && rocket != null) {
            Section("Rocket") {
                Text(rocket.name, style = MaterialTheme.typography.titleSmall)
                Caption(
                    if (active.lastUsedUnitID == null) {
                        "Starting settings: the first board added to ${rocket.name} gets these " +
                            "when it first connects."
                    } else {
                        "Board: $boardName"
                    },
                )
                if (offline && active.lastUsedUnitID != null) {
                    val queued = active.pendingConfigGroups
                    Caption(
                        "$boardName is not connected in ${rocket.name}. Changes are saved and sent " +
                            "when it next connects in this rocket." +
                            if (queued.isEmpty()) "" else " Queued: " +
                                queued.joinToString(", ") { com.tinkerbug.tinkerrocket.session.ConfigGroups.label(it) } + ".",
                    )
                    Caption("Radio, network ID, firmware, calibration and test fire need the board connected.")
                }
                if (live && active.lastUsedUnitID != null) {
                    OutlinedButton(onClick = { changingRocket = true }) { Text("Change rocket…") }
                }
            }
            if (changingRocket && active.lastUsedUnitID != null) {
                ChangeRocketDialog(
                    unitId = active.lastUsedUnitID!!,
                    boardName = boardName ?: active.lastUsedUnitID!!,
                    store = store,
                    fleetScope = fleetScope,
                    connected = live,
                    title = "Change rocket",
                    onDone = { changingRocket = false },
                )
            }
            // The rocket's own values (user 2026-11-30: moved up from below
            // the pyro channels, as iOS moved them to its General tab), under
            // the rocket they belong to, whatever the flight computer is doing.
            AppOnlySections(rocket, store, fleetScope)
        }

        // #974: which build is this?  Deliberately ABOVE the active-profile
        // guard below — build provenance must be readable even with no profile
        // selected, which is exactly the state someone is in when they are
        // trying to work out what is installed.
        Text(
            "Build ${BuildConfig.VERSION_NAME} (${BuildConfig.TR_GIT_SHA})",
            style = MaterialTheme.typography.bodySmall,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )

        if (active == null) {
            Text(
                when {
                    settingsId != null -> "These settings were removed."
                    session != null && !session.isBaseStation && connected ->
                        "Reading this rocket's settings…"
                    else -> "No rocket settings yet. Connect a board or add a rocket on the front page."
                },
                style = MaterialTheme.typography.bodyMedium,
            )
            return@Column
        }

        // ── Device-state gate ────────────────────────────────────────────
        // Most of what follows is FC configuration, and the FC answers none of
        // it until it is running. This fails silently rather than loudly: the
        // OC's #366 queue HOLDS commands while the rail is down and drains the
        // batch at power-on, so edits made now land much later, out of order,
        // or not at all. The radio and network ID are the out computer's own
        // and stay available, as does the firmware update (a dashboard tool
        // here, linked from the gate). The rule, with the #377 and base-station
        // scopes that keep it from locking a healthy rocket, is settingsAccess()
        // in core/session SettingsAccess.kt, shared with iOS through
        // tests_cpp/fixtures/app_behavior/settings_access.json.
        // #1038: over a BASE-STATION link this screen used to render the full
        // editor. Every edit persisted to the profile and called
        // syncer.pushGroup, which returns early on a base-station session
        // WITHOUT sending a frame — and the dashboard's pyro card then read the
        // trigger text back out of that same profile, so the un-sent value
        // rendered as though the rocket had confirmed it. Nothing on screen
        // said otherwise: the sync badge parks at Idle for a base station and
        // draws nothing.
        //
        // Worse than a lost edit. On the next DIRECT connect, adoptRocketConfig
        // overwrites the pyro fields from the rocket's own report, so the edit
        // vanishes silently. (pushGroup's docstring still promises the offline
        // edit "rides out on the next connect via the whole-profile push", but
        // post-#915 that push survives only an explicit mid-connection profile
        // switch, not a plain reconnect.)
        //
        // So: read-only, with iOS SettingsView.baseStationSections' wording.
        // Deliberately NOT done by widening the directLink gates below — their
        // !isBaseStation scope is load-bearing for the reason stated there.
        // Pushing config over the BS relay is a separate design question
        // (BLE_BS_CMD_RELAY_TO_ROCKET exists) and not what this fixes.
        if (session != null && connected && session.isBaseStation) {
            Section("Active Rocket") {
                Text(
                    rocket?.name ?: active?.name ?: "None selected",
                    style = MaterialTheme.typography.titleSmall,
                )
                Text(
                    "Settings are saved per rocket. Connect to the rocket directly to change them.",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            if (active != null) {
                Section("Summary") {
                    if (features.finControl) SummaryRow("Control mode", active.controlModeLabel)
                    if (features.camera) {
                        SummaryRow("Camera", when (active.cameraType) {
                            0 -> "None"; 1 -> "GoPro"; else -> "RunCam"
                        })
                    }
                    SummaryRow("IMU mounting", if (active.imuOrientSetting == 0xFF) "Auto"
                                               else "Code ${active.imuOrientSetting}")
                    if (features.finControl) {
                        SummaryRow("Gain scheduling", if (active.gainScheduleEnabled) "On" else "Off")
                    }
                    // The profile's saved copies; what the board holds is
                    // under Calibration (#1629).
                    SummaryRow("Mag cal in profile", if (active.magCal == null) "Not saved" else "Saved")
                    SummaryRow("Gyro cal in profile", if (active.sensorCal == null) "Not saved" else "Saved")
                }
            }

            // #624/#150: the base station's own radio. iOS shows these three
            // in this order after the summary (SettingsView.loRaSections), and
            // this branch used to stop right above here -- which is the whole
            // of what the "settings structural split" turned out to be.
            //
            // Base-station only on BOTH platforms, and not a style choice:
            // rocket-side firmware rejects cmd 17 outright, and cmd 10 is the
            // base station's transactional relay-and-verify path (#71).
            // The network ID rides inside, right after the region.
            LoraSections(session, network, knownDevices)

            return@Column
        }

        if (!access.allowsFlightComputerSettings) {
            if (access == SettingsAccess.FIRMWARE_UPDATING) {
                // A whole-rocket update is running or unfinished: the two
                // computers may disagree (iOS FirmwareUpdateHeldSection).
                GateNotice(
                    com.tinkerbug.tinkerrocket.session.FirmwareUpdateHeldNotice.TITLE,
                    com.tinkerbug.tinkerrocket.session.FirmwareUpdateHeldNotice.EXPLANATION,
                    warn = true,
                )
            } else if (access == SettingsAccess.ROCKET_OFF) {
                GateNotice(
                    "Rocket is off",
                    "Most settings are on the flight computer, which is off. Power on the " +
                        "rocket to change them. The radio, network ID and firmware below still work.",
                )
            } else {
                val halted = bootNotice.rescue || bootNotice.noFlightLoop
                GateNotice(
                    FlightComputerNotice.title(
                        bootNotice.stepRaw != null, bootNotice.rescue, bootNotice.noFlightLoop),
                    FlightComputerNotice.explanation(
                        bootNotice.stepRaw != null, bootNotice.rescue, bootNotice.noFlightLoop),
                    // The step it is on; the rescue and no-flight-loop titles
                    // already say it all.
                    detail = bootNotice.line.takeIf { bootNotice.stepRaw != null && !halted },
                    warn = halted,
                )
            }
            // The out computer's radio, region and network ID: none of them
            // goes through the flight computer.
            RadioSection(session, connected, haveConfig, loraTxDisabled, inflight, network, knownDevices)
            if (onOpenFirmware != null) {
                Section("Firmware") {
                    OutlinedButton(onClick = onOpenFirmware) { Text("Update firmware…") }
                    Caption(
                        "Updates the out computer or flight computer. A flight computer update " +
                            "shows whether it answered.",
                    )
                }
            }
            return@Column
        }

        // #624: iOS carries the Network section on the rocket General tab as
        // well as in the base-station branch, and for the same reason on both:
        // a drifted network ID is noticed while connected and must be fixable
        // there. RadioSection puts it right after the region, as iOS does.
        if (session != null) {
            RadioSection(session, connected, haveConfig, loraTxDisabled, inflight, network, knownDevices)
        }

        // ── Calibration (#1629) ──────────────────────────────────────────
        // What THIS flight computer holds, read from the board (never the
        // profile), one row per sensor as iOS SettingsView has them; each row
        // opens the dashboard tool that calibrates it. The magnetometer and
        // accelerometer rows are gated as on iOS (the rocket itself, connected
        // and powered); the gyro row opens regardless and its screen says why
        // it cannot run.
        if (session != null && !session.isBaseStation) Section("Calibration") {
            val canCalibrate = com.tinkerbug.tinkerrocket.session.AccelSixFace.canCalibrate(
                connected, session.isBaseStation, powerOn,
            )
            BoardCalibrationRows(session, canCalibrate, onOpenMagCal, onOpenAccelCal, onOpenGyroCal)
            if ((onOpenMagCal != null || onOpenAccelCal != null) && !canCalibrate) {
                Text(
                    com.tinkerbug.tinkerrocket.session.AccelCalReadout.ENTRY_POWER,
                    style = MaterialTheme.typography.bodySmall,
                    color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
                )
            }
        }

        // ── IMU Mounting (iOS General-tab section; raw-int field replaced
        //    by the iOS pickers on the 2026-08-09 design pass) ─────────────
        Section("IMU Mounting") {
            val auto = active.imuOrientSetting == 0xFF
            // iOS: switching to auto stashes the manual code and restores it
            // on the way back.
            var savedOrientCode by remember { mutableStateOf<Int?>(null) }
            SegmentedPicker(listOf("Manual", "Pad auto-detect"), if (auto) 1 else 0) { i ->
                if (i == 1 && !auto) {
                    savedOrientCode = active.imuOrientSetting
                    edit(ConfigGroup.IMU_ORIENT) { it.copy(imuOrientSetting = 0xFF) }
                } else if (i == 0 && auto) {
                    val restore = savedOrientCode ?: 0
                    edit(ConfigGroup.IMU_ORIENT) { it.copy(imuOrientSetting = restore) }
                }
            }
            if (!auto) {
                val code = active.imuOrientSetting.coerceIn(0, 23)
                FieldRow {
                    DropdownField(
                        "Nose axis", listOf("+X", "-X", "+Y", "-Y", "+Z", "-Z"), code / 4,
                        { a -> edit(ConfigGroup.IMU_ORIENT) { it.copy(imuOrientSetting = a * 4 + code % 4) } },
                        Modifier.weight(1f),
                    )
                    // Fins only (AppFeatures.finControl): with none, the
                    // clocking lines nothing up; the stored value is kept.
                    if (features.finControl) {
                        DropdownField(
                            "Fin clocking", listOf("0°", "90°", "180°", "270°"), code % 4,
                            { c -> edit(ConfigGroup.IMU_ORIENT) { it.copy(imuOrientSetting = (code / 4) * 4 + c) } },
                            Modifier.weight(1f),
                        )
                    }
                }
                Caption(mountingCaption(manual = true, finControl = features.finControl))
            } else {
                Caption(mountingCaption(manual = false, finControl = features.finControl))
            }
            session?.let { ActiveOrientRow(it) }
        }

        // ── IMU Logging Rate (iOS General-tab section) ───────────────────
        Section("IMU Logging Rate") {
            // #1485: six choices no longer fit a segmented row, so a menu. The
            // 8k ones only where the rocket can fly them, plus whatever the
            // profile already holds so the field never reads "?".
            val shown = IMU_RATE_CHOICES.filter { (_, setting) ->
                setting == active.imuRateHz ||
                    imuRateMaxHz?.let { RocketProfile.imuRatePeakHz(setting) <= it } ?: true
            }
            DropdownField(
                "Rate", shown.map { it.first }, shown.indexOfFirst { it.second == active.imuRateHz },
                { i -> edit(ConfigGroup.IMU_RATE) { it.copy(imuRateHz = shown[i].second) } },
            )
            Caption(imuRateCaption(active.imuRateHz, imuRateMaxHz, gnssLogHoldsImuAt4k))
        }

        // ── GNSS Logging (iOS General-tab section, under the rate) ───────
        // A Beetle's receiver is always its PX100, connected or not.
        val gnssReceiver = if (connected) fcGnss else if (features.board == BoardFamily.BEETLE) "PX1105R" else null
        val gnssReaches8k = if (connected) (imuRateMaxHz ?: 0) >= 7680 else features.board == BoardFamily.BEETLE
        // Not for a u-blox: it sends no raw data, so the setting does nothing.
        if (gnssLogSectionShown(gnssReceiver)) {
            GnssLogSection(active.gnssLogSetting, connected, haveConfig, reportedGnssLog, gnssReceiver, gnssReaches8k, inflight) { v ->
                edit(ConfigGroup.GNSS_LOG) { it.copy(gnssLogSetting = v) }
            }
        }

        // ── GNSS Antenna Offset (iOS General-tab section, under the log) ─
        // Not on the Beetle: its antenna offset is built in (AppFeatures).
        if (features.antennaOffsetSetting) {
            val antennaLocked = connected && (reportedAntenna == null || inflight)
            AntennaOffsetSection(
                active.antennaOffset, connected, haveConfig, reportedAntenna, antennaReportedByFc, fcGnss, inflight,
            ) { o ->
                // Locked (in flight, or firmware without it): keep it in the
                // profile, but nothing goes to the rocket.
                edit(if (antennaLocked) null else ConfigGroup.ANTENNA_OFFSET) { it.withAntennaOffset(o) }
            }
        }

        // Boards with a camera port only (AppFeatures.camera).
        if (features.camera) {
            // ── Camera (iOS Camera tab; raw-int field replaced by the picker) ─
            Section("Camera") {
                SegmentedPicker(listOf("None", "GoPro", "RunCam"), active.cameraType.coerceIn(0, 2)) { i ->
                    edit(ConfigGroup.CAMERA) { it.copy(cameraType = i) }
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
        if (features.finControl) {
            // ── Servo control ────────────────────────────────────────────────
            // The master switch for every control setting below it, so it leads
            // the block instead of sitting mid-way down a mixed "Rocket" section
            // (iOS Control-tab twin).  Nothing under it reaches the fins except
            // through the servo driver — the bench jog included, which cannot move
            // a servo the FC never writes to.  Dimmed and locked rather than
            // removed: the values stay readable for a preflight check, and a block
            // that vanishes reads as broken rather than as switched off.
            val servoOn = active.servoControlEnabled
            // Close the keyboard when the gate shuts: the scrim swallows taps, not
            // keystrokes, so a field focused before the switch was turned off would
            // still take typing through it.  Blurring also commits that pending
            // edit (NumField commits on blur) instead of stranding it.
            LaunchedEffect(servoOn) { if (!servoOn) focusManager.clearFocus() }
            Section("Servo control") {
                ToggleRow("Servo control", servoOn) { v ->
                    edit(ConfigGroup.SERVO_ENABLE) { it.copy(servoControlEnabled = v) }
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

            GatedControls(enabled = servoOn) {
                // ── PID ──────────────────────────────────────────────────────
                Section("PID") {
                    FieldRow {
                        NumField("Kp", fmt(active.pidKp), Modifier.weight(1f)) { s ->
                            s.toFloatOrNull()?.let { v -> edit(ConfigGroup.PID) { it.copy(pidKp = v) } }
                        }
                        NumField("Ki", fmt(active.pidKi), Modifier.weight(1f)) { s ->
                            s.toFloatOrNull()?.let { v -> edit(ConfigGroup.PID) { it.copy(pidKi = v) } }
                        }
                        NumField("Kd", fmt(active.pidKd), Modifier.weight(1f)) { s ->
                            s.toFloatOrNull()?.let { v -> edit(ConfigGroup.PID) { it.copy(pidKd = v) } }
                        }
                    }
                    FieldRow {
                        NumField("Min cmd", fmt(active.pidMinCmd), Modifier.weight(1f)) { s ->
                            s.toFloatOrNull()?.let { v -> edit(ConfigGroup.PID) { it.copy(pidMinCmd = v) } }
                        }
                        NumField("Max cmd", fmt(active.pidMaxCmd), Modifier.weight(1f)) { s ->
                            s.toFloatOrNull()?.let { v -> edit(ConfigGroup.PID) { it.copy(pidMaxCmd = v) } }
                        }
                        // Rides the roll-control frame, not the PID frame.
                        NumField("I-sep °/s", fmt(active.integralSepThreshold), Modifier.weight(1f)) { s ->
                            s.toFloatOrNull()?.let { v -> edit(ConfigGroup.ROLL_CONTROL) { it.copy(integralSepThreshold = v) } }
                        }
                    }
                    ToggleRow("Gain schedule", active.gainScheduleEnabled) { v ->
                        edit(ConfigGroup.GAIN_SCHEDULE) { it.copy(gainScheduleEnabled = v) }
                    }
                    Caption(
                        "Scales the gains by (V_ref/V)² to keep fin authority steady as speed " +
                            "changes. Off uses fixed gains.",
                    )
                }

                // ── Roll control (iOS Control-tab "Roll Control" section) ────
                Section("Roll control") {
                    // #1072: iOS makes this a top-level CONTROL MODE — Roll Control
                    // or Flight stabilization — because the two are exclusive in the firmware:
                    // flight stabilization rate-nulls roll in every phase, so a profile with
                    // both on describes a flight the rocket will not fly. Android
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
                            edit(ConfigGroup.FLIGHT_STABILIZATION) {
                                it.copy(flightStabilizationEnabled = true, useAngleControl = false)
                            }
                            edit(ConfigGroup.ROLL_CONTROL) { it }
                        } else {
                            val restore = savedRollUsesAngle
                            edit(ConfigGroup.FLIGHT_STABILIZATION) {
                                it.copy(
                                    flightStabilizationEnabled = false,
                                    useAngleControl = restore ?: it.useAngleControl,
                                )
                            }
                            edit(ConfigGroup.ROLL_CONTROL) { it }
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
                    // The picker is the profile; this is what the flight computer holds.
                    if (session != null) {
                        FlightStabilizationStateLine(rememberFlightStabilizationStateCheck(session, active))
                    }
                    ToggleRow(
                        "Angle control",
                        active.useAngleControl,
                        enabled = !active.flightStabilizationEnabled,
                    ) { v ->
                        edit(ConfigGroup.ROLL_CONTROL) { it.copy(useAngleControl = v) }
                    }
                    Caption(
                        if (active.useAngleControl) {
                            "Fins track the roll profile below."
                        } else {
                            "Fins hold zero roll rate."
                        },
                    )
                    if (active.useAngleControl) {
                        FieldRow {
                            NumField("Kp angle", fmt(active.kpAngle), Modifier.weight(1f)) { s ->
                                s.toFloatOrNull()?.let { v -> edit(ConfigGroup.ROLL_CONTROL) { it.copy(kpAngle = v) } }
                            }
                            NumField("Rate cap °/s", fmt(active.rateCapDps), Modifier.weight(1f)) { s ->
                                s.toFloatOrNull()?.let { v -> edit(ConfigGroup.ROLL_CONTROL) { it.copy(rateCapDps = v) } }
                            }
                        }
                    }
                    FieldRow {
                        NumField(
                            "Roll delay ms", active.rollDelayMs.toString(), Modifier.weight(1f),
                            range = WireBounds.U16,
                        ) { s ->
                            s.toIntOrNull()?.let { v -> edit(ConfigGroup.ROLL_CONTROL) { it.copy(rollDelayMs = v) } }
                        }
                        NumField("Min speed m/s", fmt(active.rollMinSpeedMps), Modifier.weight(1f)) { s ->
                            // Clamped to the firmware's accepted range: the rocket
                            // rejects anything above it, and a gate that never opens
                            // means no roll control for the whole flight.
                            s.toFloatOrNull()?.let { v ->
                                edit(ConfigGroup.ROLL_CONTROL) {
                                    it.copy(rollMinSpeedMps = v.coerceIn(0f, 300f))
                                }
                            }
                        }
                    }
                    Caption("Roll delay is the time after launch before control starts. Fins stay neutral until then.")
                    Caption(
                        "Min speed is the airspeed needed before control starts, since fins have " +
                            "little authority at low speed. Both this and the roll delay must be " +
                            "met. 0 turns it off.",
                    )
                }

                // ── Servo ────────────────────────────────────────────────────
                Section("Servo") {
                    FieldRow {
                        NumField("Bias 1", active.servoBias1.toString(), Modifier.weight(1f)) { s ->
                            s.toIntOrNull()?.let { v -> edit(ConfigGroup.SERVO) { it.copy(servoBias1 = v) } }
                        }
                        NumField("Bias 2", active.servoBias2.toString(), Modifier.weight(1f)) { s ->
                            s.toIntOrNull()?.let { v -> edit(ConfigGroup.SERVO) { it.copy(servoBias2 = v) } }
                        }
                        NumField("Bias 3", active.servoBias3.toString(), Modifier.weight(1f)) { s ->
                            s.toIntOrNull()?.let { v -> edit(ConfigGroup.SERVO) { it.copy(servoBias3 = v) } }
                        }
                        NumField("Bias 4", active.servoBias4.toString(), Modifier.weight(1f)) { s ->
                            s.toIntOrNull()?.let { v -> edit(ConfigGroup.SERVO) { it.copy(servoBias4 = v) } }
                        }
                    }
                    FieldRow {
                        NumField(
                            "Hz", active.servoHz.toString(), Modifier.weight(1f),
                            range = WireBounds.I16,
                        ) { s ->
                            s.toIntOrNull()?.let { v -> edit(ConfigGroup.SERVO) { it.copy(servoHz = v) } }
                        }
                        NumField(
                            "Min µs", active.servoMinUs.toString(), Modifier.weight(1f),
                            range = WireBounds.I16,
                        ) { s ->
                            s.toIntOrNull()?.let { v -> edit(ConfigGroup.SERVO) { it.copy(servoMinUs = v) } }
                        }
                        NumField(
                            "Max µs", active.servoMaxUs.toString(), Modifier.weight(1f),
                            range = WireBounds.I16,
                        ) { s ->
                            s.toIntOrNull()?.let { v -> edit(ConfigGroup.SERVO) { it.copy(servoMaxUs = v) } }
                        }
                        // #449: travel is the editable quantity; fin angles derive.
                        NumField("Travel °", fmt(active.finTravelDeg), Modifier.weight(1f)) { s ->
                            s.toFloatOrNull()?.let { v -> edit(ConfigGroup.SERVO) { it.copy(finTravelDeg = v) } }
                        }
                    }
                }

                // ── Fin layout (cmd 66) ──────────────────────────────────────
                Section("Fin layout") {
                    FinLayoutEditor(
                        ringMode = active.finRingMode,
                        servoAtSlot = active.finServoAtSlot,
                        reverse = active.finReverse,
                        rollReverse = active.finRollReverse,
                        canJog = canJog,
                        finMinDeg = active.finMinDeg,
                        finMaxDeg = active.finMaxDeg,
                        onSetRingMode = { v -> edit(ConfigGroup.FIN_LAYOUT) { it.copy(finRingMode = v) } },
                        onSetServoAtSlot = { v -> edit(ConfigGroup.FIN_LAYOUT) { it.copy(finServoAtSlot = v) } },
                        onSetReverse = { v -> edit(ConfigGroup.FIN_LAYOUT) { it.copy(finReverse = v) } },
                        onSetRollReverse = { v -> edit(ConfigGroup.FIN_LAYOUT) { it.copy(finRollReverse = v) } },
                        onJogAngles = { angles -> session?.sendServoTest(angles) },
                        onJogStop = { session?.sendServoTestStop() },
                    )
                    // The jog is a servo test.
                    val refusal = session?.startRefusal?.collectAsState()?.value
                    StartRefusedCaption(refusal?.takeIf { it.test == StartRefusal.Test.SERVO_TEST })
                }

                // ── Roll profile (cmd 26; Clear = cmd 27, matching iOS) ──────
                Section("Roll profile") {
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
                            NumField("Time s", fmt(wp.timeSeconds), Modifier.weight(1f)) { s ->
                                s.toFloatOrNull()?.let { v ->
                                    edit(ConfigGroup.ROLL_PROFILE) { p ->
                                        p.copy(
                                            rollWaypoints = p.rollWaypoints.mapIndexed { j, w ->
                                                if (j == i) w.copy(timeSeconds = v) else w
                                            },
                                        )
                                    }
                                }
                            }
                            NumField("Angle °", fmt(wp.angleDeg), Modifier.weight(1f)) { s ->
                                s.toFloatOrNull()?.let { v ->
                                    edit(ConfigGroup.ROLL_PROFILE) { p ->
                                        p.copy(
                                            rollWaypoints = p.rollWaypoints.mapIndexed { j, w ->
                                                if (j == i) w.copy(angleDeg = v) else w
                                            },
                                        )
                                    }
                                }
                            }
                            TextButton(onClick = {
                                edit(ConfigGroup.ROLL_PROFILE) { p ->
                                    p.copy(rollWaypoints = p.rollWaypoints.filterIndexed { j, _ -> j != i })
                                }
                            }) { Text("✕") }
                        }
                    }
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        if (active.rollWaypoints.size < 8) {
                            OutlinedButton(onClick = {
                                val t = (active.rollWaypoints.lastOrNull()?.timeSeconds ?: -1f) + 1f
                                edit(ConfigGroup.ROLL_PROFILE) { p ->
                                    p.copy(
                                        rollWaypoints = p.rollWaypoints +
                                            ProfileRollWaypoint(timeSeconds = t, angleDeg = 0f),
                                    )
                                }
                            }) { Text("Add Waypoint") }
                        }
                        if (active.rollWaypoints.isNotEmpty()) {
                            OutlinedButton(onClick = {
                                // iOS: empty the profile + explicit clear command (27).
                                edit(null) { it.copy(rollWaypoints = emptyList()) }
                                session?.sendBareCommand(BleCommandId.ROLL_PROFILE_CLEAR)
                            }) { Text("Clear Roll Profile") }
                        }
                    }
                }

                // ── Flight stabilization ─────────────────────────────────────────────────
                // #1072: the law selector and its per-law tuning were missing
                // entirely, so station-keeping was reachable on Android only by
                // adopting a rocket already configured that way — and once
                // adopted, its two gains could not be edited. The syncer has
                // always SENT every field from the profile; only the controls
                // were absent.
                Section("Flight stabilization") {
                    if (active.flightStabilizationEnabled) {
                        SegmentedPicker(
                            listOf("Proportional Nav", "Station-Keep"),
                            active.pnFlightStabilizationLaw.coerceIn(0, 1),
                        ) { i ->
                            edit(ConfigGroup.FLIGHT_STABILIZATION) { it.copy(pnFlightStabilizationLaw = i) }
                        }
                        Caption(
                            "Station-Keep holds the rocket over the aim point. Proportional Nav " +
                                "steers toward a target altitude.",
                        )
                        // The aim point for a landing target, from forecast
                        // winds; seeded from this board's rocket, reachable
                        // offline too.
                        if (rocket != null && onOpenReverseDriftCast != null) {
                            NavRow(
                                title = "Reverse Drift Cast",
                                caption = "Aim point for a landing target, from forecast winds.",
                                onClick = { onOpenReverseDriftCast(rocket.id) },
                            )
                        }
                        // Per-law tuning. The other law's values stay in the
                        // profile and keep going out on the wire, so switching
                        // laws never zeroes its tune (iOS flightStabilizationLawFields).
                        if (active.pnFlightStabilizationLaw == 0) {
                            FieldRow {
                                NumField("Target alt m", fmt(active.pnTargetAltM), Modifier.weight(1f)) { s ->
                                    s.toFloatOrNull()?.let { v -> edit(ConfigGroup.FLIGHT_STABILIZATION) { it.copy(pnTargetAltM = v) } }
                                }
                                NumField("Nav gain (N)", fmt(active.pnNavGain), Modifier.weight(1f)) { s ->
                                    s.toFloatOrNull()?.let { v -> edit(ConfigGroup.FLIGHT_STABILIZATION) { it.copy(pnNavGain = v) } }
                                }
                            }
                            Caption(
                                "Aim-point height above the pad. Set it near or just above " +
                                    "expected apogee; much higher weakens flight stabilization.",
                            )
                        } else {
                            FieldRow {
                                NumField("Pos gain (kp) 1/s²", fmt(active.pnKpPos), Modifier.weight(1f)) { s ->
                                    s.toFloatOrNull()?.let { v -> edit(ConfigGroup.FLIGHT_STABILIZATION) { it.copy(pnKpPos = v) } }
                                }
                                NumField("Vel gain (kd) 1/s", fmt(active.pnKdVel), Modifier.weight(1f)) { s ->
                                    s.toFloatOrNull()?.let { v -> edit(ConfigGroup.FLIGHT_STABILIZATION) { it.copy(pnKdVel = v) } }
                                }
                            }
                        }
                        FieldRow {
                            NumField("Max accel", fmt(active.pnMaxAccel), Modifier.weight(1f)) { s ->
                                s.toFloatOrNull()?.let { v -> edit(ConfigGroup.FLIGHT_STABILIZATION) { it.copy(pnMaxAccel = v) } }
                            }
                            NumField("Max fin °", fmt(active.pnMaxFinDeg), Modifier.weight(1f)) { s ->
                                s.toFloatOrNull()?.let { v -> edit(ConfigGroup.FLIGHT_STABILIZATION) { it.copy(pnMaxFinDeg = v) } }
                            }
                        }
                        FieldRow {
                            NumField("Min speed", fmt(active.pnMinSpeed), Modifier.weight(1f)) { s ->
                                s.toFloatOrNull()?.let { v -> edit(ConfigGroup.FLIGHT_STABILIZATION) { it.copy(pnMinSpeed = v) } }
                            }
                            NumField("Accel→fin °", fmt(active.pnAccelToFin), Modifier.weight(1f)) { s ->
                                s.toFloatOrNull()?.let { v -> edit(ConfigGroup.FLIGHT_STABILIZATION) { it.copy(pnAccelToFin = v) } }
                            }
                        }
                        Caption(
                            "Starts once the roll delay and min speed under Roll control are " +
                                "both met, not at burnout.",
                        )
                        // Both laws. Clamped to what the flight computer takes,
                        // (0, 60]: it keeps its old limit for anything else.
                        FieldRow {
                            NumField("Tilt limit, boost (°)", fmt(active.pnTiltLimitBoostDeg), Modifier.weight(1f)) { s ->
                                s.toFloatOrNull()?.takeIf { it.isFinite() }?.let { v ->
                                    edit(ConfigGroup.FLIGHT_STABILIZATION) { it.copy(pnTiltLimitBoostDeg = v.coerceIn(1f, 60f)) }
                                }
                            }
                            NumField("Tilt limit, coast (°)", fmt(active.pnTiltLimitCoastDeg), Modifier.weight(1f)) { s ->
                                s.toFloatOrNull()?.takeIf { it.isFinite() }?.let { v ->
                                    edit(ConfigGroup.FLIGHT_STABILIZATION) { it.copy(pnTiltLimitCoastDeg = v.coerceIn(1f, 60f)) }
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
                }
            }
        }

        // ── Pyro (config only — ARMING stays an explicit dashboard action).
        //    iOS form: one section per channel, trigger picker + unit-aware
        //    value + continuity test controls.  Every edit does the iOS
        //    triple-write: profile → syncer cmd-34 push → rocketConfig
        //    mirror, so the dashboard tiles update without a readback. ─────
        PyroChannelSection(
            1, active.pyro1Enabled, active.pyro1TriggerMode, active.pyro1TriggerValue,
            active.pyro1MaxTiltDeg, active.pyro1MaxTiltEverDeg,
            active.pyro1MinHeightM, active.pyro1MinClimbMps,
            active.pyro1UntilTiltOn, active.pyro1UntilTiltDeg, active.pyro1UntilMaxDelayS, session,
            onTestFire = onOpenPyroTest,
            onEnabled = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro1Enabled = v) }
            },
            onMode = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro1TriggerMode = v) }
            },
            onValue = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro1TriggerValue = v) }
            },
            onTilt = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro1MaxTiltDeg = v) }
            },
            onTiltEver = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro1MaxTiltEverDeg = v) }
            },
            onMinHeight = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro1MinHeightM = v) }
            },
            onMinClimb = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro1MinClimbMps = v) }
            },
            onUntilOn = { v ->
                edit(ConfigGroup.PYRO) {
                    it.copy(
                        pyro1UntilTiltOn = v,
                        pyro1UntilMaxDelayS = PyroTriggerRule.untilMaxDelayOnSwitch(
                            v, it.pyro1UntilMaxDelayS, it.pyro1TriggerValue,
                        ),
                    )
                }
            },
            onUntilTilt = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro1UntilTiltDeg = v) }
            },
            onUntilMax = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro1UntilMaxDelayS = v) }
            },
        )
        PyroChannelSection(
            2, active.pyro2Enabled, active.pyro2TriggerMode, active.pyro2TriggerValue,
            active.pyro2MaxTiltDeg, active.pyro2MaxTiltEverDeg,
            active.pyro2MinHeightM, active.pyro2MinClimbMps,
            active.pyro2UntilTiltOn, active.pyro2UntilTiltDeg, active.pyro2UntilMaxDelayS, session,
            onTestFire = onOpenPyroTest,
            onEnabled = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro2Enabled = v) }
            },
            onMode = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro2TriggerMode = v) }
            },
            onValue = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro2TriggerValue = v) }
            },
            onTilt = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro2MaxTiltDeg = v) }
            },
            onTiltEver = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro2MaxTiltEverDeg = v) }
            },
            onMinHeight = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro2MinHeightM = v) }
            },
            onMinClimb = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro2MinClimbMps = v) }
            },
            onUntilOn = { v ->
                edit(ConfigGroup.PYRO) {
                    it.copy(
                        pyro2UntilTiltOn = v,
                        pyro2UntilMaxDelayS = PyroTriggerRule.untilMaxDelayOnSwitch(
                            v, it.pyro2UntilMaxDelayS, it.pyro2TriggerValue,
                        ),
                    )
                }
            },
            onUntilTilt = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro2UntilTiltDeg = v) }
            },
            onUntilMax = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro2UntilMaxDelayS = v) }
            },
        )
        PyroChannelSection(
            3, active.pyro3Enabled, active.pyro3TriggerMode, active.pyro3TriggerValue,
            active.pyro3MaxTiltDeg, active.pyro3MaxTiltEverDeg,
            active.pyro3MinHeightM, active.pyro3MinClimbMps,
            active.pyro3UntilTiltOn, active.pyro3UntilTiltDeg, active.pyro3UntilMaxDelayS, session,
            onTestFire = onOpenPyroTest,
            onEnabled = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro3Enabled = v) }
            },
            onMode = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro3TriggerMode = v) }
            },
            onValue = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro3TriggerValue = v) }
            },
            onTilt = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro3MaxTiltDeg = v) }
            },
            onTiltEver = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro3MaxTiltEverDeg = v) }
            },
            onMinHeight = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro3MinHeightM = v) }
            },
            onMinClimb = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro3MinClimbMps = v) }
            },
            onUntilOn = { v ->
                edit(ConfigGroup.PYRO) {
                    it.copy(
                        pyro3UntilTiltOn = v,
                        pyro3UntilMaxDelayS = PyroTriggerRule.untilMaxDelayOnSwitch(
                            v, it.pyro3UntilMaxDelayS, it.pyro3TriggerValue,
                        ),
                    )
                }
            },
            onUntilTilt = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro3UntilTiltDeg = v) }
            },
            onUntilMax = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro3UntilMaxDelayS = v) }
            },
        )
        PyroChannelSection(
            4, active.pyro4Enabled, active.pyro4TriggerMode, active.pyro4TriggerValue,
            active.pyro4MaxTiltDeg, active.pyro4MaxTiltEverDeg,
            active.pyro4MinHeightM, active.pyro4MinClimbMps,
            active.pyro4UntilTiltOn, active.pyro4UntilTiltDeg, active.pyro4UntilMaxDelayS, session,
            onTestFire = onOpenPyroTest,
            onEnabled = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro4Enabled = v) }
            },
            onMode = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro4TriggerMode = v) }
            },
            onValue = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro4TriggerValue = v) }
            },
            onTilt = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro4MaxTiltDeg = v) }
            },
            onTiltEver = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro4MaxTiltEverDeg = v) }
            },
            onMinHeight = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro4MinHeightM = v) }
            },
            onMinClimb = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro4MinClimbMps = v) }
            },
            onUntilOn = { v ->
                edit(ConfigGroup.PYRO) {
                    it.copy(
                        pyro4UntilTiltOn = v,
                        pyro4UntilMaxDelayS = PyroTriggerRule.untilMaxDelayOnSwitch(
                            v, it.pyro4UntilMaxDelayS, it.pyro4TriggerValue,
                        ),
                    )
                }
            },
            onUntilTilt = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro4UntilTiltDeg = v) }
            },
            onUntilMax = { v ->
                edit(ConfigGroup.PYRO) { it.copy(pyro4UntilMaxDelayS = v) }
            },
        )
        Caption(
            "One shared arm switch closes briefly for each fire pulse. Test continuity " +
                "and test-fire before flight.",
        )

    }

}

// ── Pieces ──────────────────────────────────────────────────────────────

@Composable
private fun SyncBadge(state: SyncState) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val (label, color) = when (state) {
        SyncState.Idle -> return
        SyncState.AwaitingSync -> "reading rocket" to tr.statusWarn
        SyncState.NoProfile -> "no profile" to tr.statusIdle
        is SyncState.NeedsRocket -> "in no rocket" to tr.statusWarn
        SyncState.Syncing -> "sending…" to tr.statusIdle
        SyncState.Synced -> "matches rocket" to tr.statusOk
        is SyncState.Adopted -> "updated from rocket" to tr.statusIdle
        is SyncState.Failed -> "sync failed" to tr.statusBad
    }
    Text(
        label,
        style = MaterialTheme.typography.labelMedium,
        color = color,
        modifier = Modifier
            .background(color.copy(alpha = 0.15f), RoundedCornerShape(12.dp))
            .padding(horizontal = 10.dp, vertical = 4.dp),
    )
}

@Composable
private fun Banner(message: String, action: String, onAction: () -> Unit) {
    Card {
        Row(
            Modifier.fillMaxWidth().padding(horizontal = 12.dp, vertical = 6.dp),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text(message, style = MaterialTheme.typography.bodyMedium, modifier = Modifier.weight(1f))
            TextButton(onClick = onAction) { Text(action) }
        }
    }
}

@Composable
private fun CalBanner(label: String, advisory: CalAdvisory, onImport: (() -> Unit)?) {
    when (advisory) {
        CalAdvisory.None -> Unit
        CalAdvisory.Missing -> Card {
            Text(
                "$label: none in this profile or on the rocket.",
                style = MaterialTheme.typography.bodyMedium,
                modifier = Modifier.padding(12.dp),
            )
        }
        is CalAdvisory.BoardMismatch -> Card {
            Text(
                "$label was calibrated on ${advisory.savedOn}, but this board is " +
                    "${advisory.current}. Recalibrate before flying.",
                style = MaterialTheme.typography.bodyMedium,
                modifier = Modifier.padding(12.dp),
            )
        }
        CalAdvisory.RocketHasUnsavedCal ->
            if (onImport != null) {
                Banner("$label: the rocket has a calibration this profile doesn't.", "Import", onImport)
            } else {
                Card {
                    Text(
                        // #1059: no longer "run calibration to save one" — that
                        // is an instruction this app cannot carry out, and with
                        // Import wired for both cals this branch is now only
                        // reached with no connected session to import from.
                        "$label: the rocket has a calibration this profile doesn't. " +
                            "Connect to the rocket to import it.",
                        style = MaterialTheme.typography.bodyMedium,
                        modifier = Modifier.padding(12.dp),
                    )
                }
            }
    }
}

/**
 * The rocket's app-only fields (docs/plans/rockets-and-devices.md): the
 * descent profile behind the landing prediction, the voice callouts and Drift
 * Cast, and the notes.  They belong to the ROCKET, not to a board's settings
 * set, and nothing here is sent to a board, so they stay editable whatever
 * the flight computer is doing.
 */
@Composable
private fun AppOnlySections(
    rocket: com.tinkerbug.tinkerrocket.session.Rocket,
    store: RocketProfileStore,
    fleetScope: CoroutineScope,
) {
    RocketRecoverySection(rocket) { mutate -> fleetScope.launch { store.updateRocket(rocket.id, mutate) } }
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
    edit: ((com.tinkerbug.tinkerrocket.session.Rocket) -> com.tinkerbug.tinkerrocket.session.Rocket) -> Unit,
) {
    Section("Recovery") {
        RocketRecoveryFields(rocket, edit)
        Caption(RECOVERY_FOOTER)
    }
}

/** The Recovery section's footer (docs/plans/rockets-and-devices.md, "Rocket page and board settings"). */
internal const val RECOVERY_FOOTER = "For landing predictions; kept in the app."

/**
 * The rocket's descent figures, in the spec's order: Apogee, Drogue Rate,
 * Main Deploy, Main Rate.  Shared by the Recovery section and Drift
 * Prediction's Rocket card.  Drogues open at apogee and there is no drag
 * setting (docs/plans/rockets-and-devices.md).
 *
 * iOS applyRecoveryConfig validation: apogee, rates and the main deploy must
 * be > 0 (a rate ≤ 0.1 fps degrades simulateDescent to "lands where it is").
 */
@Composable
internal fun RocketRecoveryFields(
    rocket: com.tinkerbug.tinkerrocket.session.Rocket,
    edit: ((com.tinkerbug.tinkerrocket.session.Rocket) -> com.tinkerbug.tinkerrocket.session.Rocket) -> Unit,
) {
    FieldRow {
        NumField("Apogee ft AGL", fmtD(rocket.apogeeAglFt), Modifier.weight(1f)) { s ->
            s.toDoubleOrNull()?.takeIf { it > 0 }?.let { v -> edit { it.copy(apogeeAglFt = v) } }
        }
    }
    FieldRow {
        NumField("Drogue ft/s", fmtD(rocket.drogueRateFps), Modifier.weight(1f)) { s ->
            s.toDoubleOrNull()?.takeIf { it > 0 }?.let { v -> edit { it.copy(drogueRateFps = v) } }
        }
    }
    FieldRow {
        NumField("Main deploy ft AGL", fmtD(rocket.mainDeployAltAglFt), Modifier.weight(1f)) { s ->
            s.toDoubleOrNull()?.takeIf { it > 0 }?.let { v -> edit { it.copy(mainDeployAltAglFt = v) } }
        }
        NumField("Main ft/s", fmtD(rocket.mainRateFps), Modifier.weight(1f)) { s ->
            s.toDoubleOrNull()?.takeIf { it > 0 }?.let { v -> edit { it.copy(mainRateFps = v) } }
        }
    }
}

/**
 * Today's sync section, for a rocket connected directly: status, what was
 * sent from offline edits, the calibration advisories, and the groups the app
 * cannot verify with Send all beside them (UnverifiedSettingsBanner: only
 * then, and only with the flight computer up, [flightComputerUp]).  On the
 * Settings screen; the Rockets screen is only the rocket picker while a board
 * is connected (user, 2026-12-05).
 */
@Composable
internal fun RocketSyncSection(
    syncer: ActiveRocketSyncer,
    session: DeviceSession?,
    fleetScope: CoroutineScope,
    syncState: SyncState = syncer.syncState.collectAsState().value,
    magAdvisory: CalAdvisory = syncer.magCalAdvisory.collectAsState().value,
    sensorAdvisory: CalAdvisory = syncer.sensorCalAdvisory.collectAsState().value,
    sentOffline: List<ConfigGroup> = syncer.sentOfflineGroups.collectAsState().value,
    unreportedGroups: List<String> = syncer.unreportedGroups.collectAsState().value,
    showBadge: Boolean = false,
    flightComputerUp: Boolean = true,
) {
    val connected by (
        session?.isConnected ?: kotlinx.coroutines.flow.MutableStateFlow(false)
        ).collectAsState()
    if (session == null || session.isBaseStation || !connected) return
    if (showBadge) SyncBadge(syncState)
    if (sentOffline.isNotEmpty()) {
        Card {
            Text(
                "Sent changes made offline: " +
                    sentOffline.joinToString(", ") { com.tinkerbug.tinkerrocket.session.ConfigGroups.label(it) } + ".",
                style = MaterialTheme.typography.bodyMedium,
                modifier = Modifier.padding(12.dp),
            )
        }
    }
    CalBanner("Mag cal", magAdvisory, onImport = {
        fleetScope.launch { syncer.importRocketCalIntoActiveProfile(System.currentTimeMillis()) }
    })
    // #1059: the sensor cal can be imported now, like the mag cal above.
    // Running one is the dashboard's Gyro cal tool (#1600 phase 5),
    // which saves its result to the active profile itself.
    CalBanner("Gyro cal", sensorAdvisory, onImport = {
        fleetScope.launch { syncer.importRocketSensorCalIntoActiveProfile(System.currentTimeMillis()) }
    })
    // Only once the board's set is bound: before that there is nothing that
    // is this board's to send (and Send all does nothing).
    if (syncState is SyncState.NeedsRocket || syncState is SyncState.AwaitingSync) return
    if (unreportedGroups.isNotEmpty()) {
        UnverifiedSettingsBanner(
            unreportedGroups,
            canSend = flightComputerUp && syncState !is SyncState.NoProfile,
        ) {
            fleetScope.launch { syncer.pushProfileToRocket() }
        }
    }
}

/**
 * The settings the connected rocket doesn't report back, and Send all beside
 * them: it appears only when it has a job (user, 2026-12-05: "can we only have
 * it appear when needed?").  Everywhere else the app and the board already
 * agree without it: the board's own settings are read on connect (#915), an
 * edit goes to the board as it is made (#144), edits made offline go on
 * connect, and a board moved into a rocket takes that rocket's settings.  What
 * is left is a setting the app can't check, which only a deliberate push makes
 * true, and only with the flight computer up to take it ([canSend]).
 */
@Composable
internal fun UnverifiedSettingsBanner(groups: List<String>, canSend: Boolean, onSendAll: () -> Unit) {
    val message = "Can't verify: " + groups.joinToString(", ") +
        ". This rocket doesn't report them, so saved values are shown."
    if (canSend) {
        Banner(message, "Send all", onSendAll)
    } else {
        Card {
            Text(message, style = MaterialTheme.typography.bodyMedium, modifier = Modifier.padding(12.dp))
        }
    }
}

// The settings screen's field pieces, for the Rocket screens.
@Composable
internal fun SettingsSectionCard(title: String, content: @Composable () -> Unit) = Section(title, content)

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
 * computer is doing (iOS General-tab "Radio" section).  Presented positively:
 * the switch reads "LoRa telemetry", so ON always means the radio is doing
 * something.  The wire byte is the inverse ("disabled"), inverted once, here.
 */
@Composable
private fun RadioSection(
    session: DeviceSession?,
    connected: Boolean,
    haveConfig: Boolean,
    loraTxDisabled: Boolean?,
    inflight: Boolean,
    network: AppNetworkStore? = null,
    knownDevices: com.tinkerbug.tinkerrocket.session.KnownDeviceStore? = null,
) {
    Section("Radio") {
        ToggleRow(
            "LoRa telemetry",
            loraTxDisabled != true,
            enabled = session != null && connected &&
                loraTxDisabled != null && !inflight,
        ) { on -> session?.sendLoraTxDisabled(!on) }
        Caption(
            when {
                inflight ->
                    "Locked while the rocket is flying, so you don’t lose tracking."
                connected && haveConfig && loraTxDisabled == null ->
                    "Update this rocket’s firmware to turn the radio off."
                loraTxDisabled == true ->
                    "The rocket transmits nothing, so there is no tracking in flight. It " +
                        "still listens, so the base station can turn it back on."
                else ->
                    "Sends telemetry to the base station at 2 Hz. Turn it off to stay silent."
            },
        )
    }
    // The out computer's own setting, like the switch above, so it works with
    // the flight computer off.
    if (session != null) LoraRegionSection(session, inflight)
    // The out computer's own network ID, beside the region: both decide
    // whether the base station hears this rocket at all.
    if (session != null && network != null && knownDevices != null) {
        NetworkSection(session, network, knownDevices)
    }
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
 * LoRa band by region: the region in force on this board, where it came from,
 * and the user's override (Automatic or one of the regions). iOS twin:
 * `LoraRegionSection` (LoraRegionSection.swift). Words: [LoraRegionText].
 *
 * Hidden until the board reports "lrg": firmware from before regions has
 * nothing to show or set. A child composable, so the readback recomposes
 * only this section (#361).
 */
@Composable
internal fun LoraRegionSection(session: DeviceSession, inflight: Boolean = false) {
    val config by session.rocketConfig.collectAsState()
    val connected by session.isConnected.collectAsState()
    val phoneCell by session.phoneRegionCell.collectAsState()
    val peers = LocalLoraRegionPeers.current
    val cfg = config ?: return
    val inUse = cfg.loraRegion ?: return
    val bs = session.isBaseStation
    val warn = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn

    Section(LoraRegionText.SECTION_TITLE) {
        val codes = LoraRegion.pickerCodes
        DropdownField(
            label = LoraRegionText.PICKER_LABEL,
            options = codes.map { LoraRegionText.optionName(it) },
            selected = codes.indexOf(cfg.loraRegionOverride ?: LoraRegion.NONE).coerceAtLeast(0),
            onSelect = { i ->
                com.tinkerbug.tinkerrocket.session.LoraRegionOverride.send(codes[i], session, peers())
            },
            modifier = Modifier.fillMaxWidth(),
            enabled = connected && !(inflight && !bs),
        )
        SummaryRow(
            LoraRegionText.ROW_IN_USE,
            LoraRegion.name(inUse)
                ?: if (inUse == LoraRegion.NONE) LoraRegionText.NONE_IN_USE else LoraRegionText.NEWER_REGION,
        )
        LoraRegion.Source.fromWire(cfg.loraRegionSource)?.let {
            SummaryRow(LoraRegionText.ROW_SET_BY, LoraRegionText.sourceText(it, bs))
        }
        if (bs) {
            SummaryRow(
                LoraRegionText.ROW_ROCKET_REPORTS,
                cfg.loraRocketRegion?.let { LoraRegion.name(it) } ?: LoraRegionText.NONE_IN_USE,
            )
        } else {
            SummaryRow(
                LoraRegionText.ROW_ROCKET_FIX,
                cfg.loraRegionFix?.let { LoraRegionText.cellText(it) } ?: LoraRegionText.NO_FIX_YET,
            )
        }
        SummaryRow(
            LoraRegionText.ROW_THIS_PHONE,
            phoneCell?.let { LoraRegionText.cellText(it) } ?: LoraRegionText.NO_LOCATION,
        )
        val duty = cfg.loraDutyPermille
        if (duty != null && duty > 0) {
            SummaryRow(LoraRegionText.ROW_AIRTIME, LoraRegionText.airtimeText(cfg.loraAirtimeUsedMs ?: 0, duty))
        }
        // The pad rate override (cmd 87): a rocket that reports "lrp", in a
        // region with an airtime limit, or with Full rate still on so it can be
        // turned off anywhere. iOS LoraRegionSection.
        val padFull = cfg.loraPadFullRate
        if (!bs && padFull != null && (padFull || (duty ?: 0) > 0)) {
            ToggleRow(
                LoraRegionText.PAD_RATE_LABEL,
                padFull,
                enabled = connected && !inflight,
            ) { on -> session.sendLoraPadFullRate(on) }
            val note = LoraRegionText.padRateNote(padFull, inUse, duty ?: 0)
            if (padFull) {
                Text(note, style = MaterialTheme.typography.bodySmall, color = warn)
            } else {
                Caption(note)
            }
        }
        val held = cfg.loraRegionHeld?.let { LoraRegionText.transmitHeld(it, LoraRegion.name(inUse) ?: "") }
        val rocketRegion = cfg.loraRocketRegion
        if (inUse == LoraRegion.NONE) {
            // #2035: once the rocket's own fix is outside the table, only a pick helps.
            Text(
                if (!bs && cfg.loraRegionFix == 0) LoraRegionText.TRANSMITTER_OFF_PICK
                else LoraRegionText.TRANSMITTER_OFF,
                style = MaterialTheme.typography.bodySmall, color = warn,
            )
        } else if (held != null) {
            Text(held, style = MaterialTheme.typography.bodySmall, color = warn)    // #2030
        } else if (bs && rocketRegion != null && rocketRegion != inUse && LoraRegion.name(rocketRegion) != null) {
            Text(                                                                     // #2034
                LoraRegionText.rocketRegionDiffers(LoraRegion.name(rocketRegion)!!),
                style = MaterialTheme.typography.bodySmall, color = warn,
            )
        } else if (!bs) {
            // The base station shows this under its TX power control; a
            // rocket's power is set from there, so here it only reads.
            val limit = cfg.loraPowerLimitDbm
            val p = LoraRegion.profile(inUse)
            if (cfg.loraPowerAboveLimit == true && limit != null && p != null) {
                Text(
                    LoraRegionText.aboveLimit(
                        p.name, limit,
                        LoraRegion.hoppingRaisesLimit(p, cfg.loraHopDisabled == false, cfg.loraBwKHz?.toDouble()),
                        cfg.loraBwKHz?.let { LoraRegion.hopBandwidthNeeded(p, it.toDouble()) }),
                    style = MaterialTheme.typography.bodySmall,
                    color = warn,
                )
            }
        }
        Caption(LoraRegionText.FOOTER)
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

/** #1038: read-only label/value row for the base-station Summary section. */
/**
 * #1629: what this flight computer holds for calibration, one row per sensor,
 * as the board said it (never the profile). Each row is also the way into the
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
            Text(label, style = MaterialTheme.typography.bodyMedium, modifier = Modifier.weight(1f))
            Text(
                text,
                style = MaterialTheme.typography.bodyMedium,
                textAlign = TextAlign.End,
                // The label takes the free width; a long status wraps.
                modifier = Modifier.widthIn(max = 180.dp).padding(start = 8.dp),
                color = when (value) {
                    true -> tr.statusOk
                    false -> tr.statusWarn
                    null -> MaterialTheme.colorScheme.onSurfaceVariant
                },
            )
            if (onClick != null) {
                Icon(
                    Icons.AutoMirrored.Filled.KeyboardArrowRight,
                    contentDescription = null,
                    tint = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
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
    Row(
        Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
    ) {
        Text(label, style = MaterialTheme.typography.bodyMedium)
        Text(
            value,
            style = MaterialTheme.typography.bodyMedium,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

/**
 * #624/#150: the base station's radio — link mode, the frequency it settled
 * on, and TX power. iOS twin: `SettingsView.loRaSections`.
 *
 * Everything here is DEVICE state (base-station NVS), never a profile field,
 * so it is read from the config readback and written straight to the session.
 *
 * Both writes are refused rather than silently dropped when the link cannot
 * carry them, and the reason is printed under the control instead of greying
 * it in silence: a dead control with no explanation is what makes an operator
 * think the app is broken, and here the fix is usually "switch the rocket on".
 */
@Composable
internal fun LoraSections(
    session: DeviceSession,
    network: AppNetworkStore? = null,
    knownDevices: com.tinkerbug.tinkerrocket.session.KnownDeviceStore? = null,
) {
    val config by session.rocketConfig.collectAsState()
    val connected by session.isConnected.collectAsState()
    val rockets by session.remoteRockets.collectAsState()

    // Recomputed whenever any input to the decision changes. The beacon age is
    // a clock read, so this is also refreshed by the readback and roster
    // updates that arrive at ~1 Hz on a live link -- fresh enough that the
    // footer does not sit on a stale reason.
    val refusal = remember(config, connected, rockets) { session.loraApplyRefusal() }
    val hoppingAvailable = LoraAutoApply.hoppingAvailable(config)

    // The region decides the band, the power limit and whether the
    // transmitter runs at all, so it comes first.
    LoraRegionSection(session)

    // The network ID decides whether two boards hear each other at all, so it
    // sits with the radio settings, not under them (2026-12-11: a rocket on
    // 153 and a base station on 240, and the user found the fix only by
    // scrolling past every LoRa section). iOS: SettingsView.loRaSections.
    if (network != null && knownDevices != null) {
        NetworkSection(session, network, knownDevices)
    }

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

    Section("Link Mode") {
        SegmentedPicker(
            options = listOf("Fixed Channel", "Frequency Hopping"),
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
                refusal != null -> refusal.message
                !hoppingAvailable && !hopping -> {
                    // #2024: say which setting to change, or that the region never hops.
                    val p = config?.loraRegion?.let { LoraRegion.profile(it) }
                    LoraRegionText.hopUnavailable(
                        LoraRegion.hopUnavailable(p, config?.loraBwKHz?.toDouble()), p?.name)
                }
                hopping ->
                    "Hopping across the LoRa region's channel set. Rocket follows the switching automatically. " +
                        "This is the default."
                else ->
                    "Stays on one channel."
            }
        )
    }

    // #1676 item 7: three rockets, one base station, each transmitting in its
    // own third of the 500 ms period (cmd 82). Next to link mode because it
    // applies in only one of them: hidden while hopping, where the base
    // station assigns no slots and a rocket refuses one. The setting is kept
    // and shows again on Fixed Channel. Same local echo and 3 s readback hold
    // as the picker above. iOS SettingsView "Transmit Slots".
    var slotsOn by remember { mutableStateOf(config?.loraTxSlots ?: LoraTxSlots.DEFAULT_ON) }
    var slotsTouchedAtMs by remember { mutableStateOf(0L) }
    LaunchedEffect(config?.loraTxSlots) {
        val reported = config?.loraTxSlots ?: return@LaunchedEffect
        if (System.currentTimeMillis() - slotsTouchedAtMs > TX_SLOTS_HOLD_MS) slotsOn = reported
    }
    if (LoraTxSlots.shown(session.isBaseStation, hopping)) {
        Section("Transmit Slots") {
            ToggleRow(
                "Transmit Slots",
                slotsOn,
                // Disabled until the base station reports "lts": older
                // firmware is never sent the command.
                enabled = connected && LoraTxSlots.supported(config),
            ) { on ->
                if (on != slotsOn && session.sendLoraTxSlots(on)) {
                    slotsTouchedAtMs = System.currentTimeMillis()
                    slotsOn = on
                }
            }
            Caption(LoraTxSlots.footer(connected, config, slotsOn))
        }
    }

    Section("LoRa Frequency") {
        // Read-only, as on iOS. The write path is a transaction across both
        // ends and belongs with the scan that chooses the channel, not with a
        // free-text field -- see the Frequency Scan tool.
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("Current")
            Text(
                config?.loraFreqMHz?.let { String.format("%.2f MHz", it) } ?: "—",
                fontFamily = androidx.compose.ui.text.font.FontFamily.Monospace,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
        Caption(
            "Both devices start on the factory channel and should report the same frequency.",
        )
    }

    Section("LoRa TX Power") {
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
        Row(
            Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text("Power")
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
        Caption(
            when {
                refusal != null -> refusal.message
                hopping && !hopPowerSupported -> LoraRegionText.POWER_HOPPING_NEEDS_UPDATE
                else -> txPowerFooterText(config, hopping)
            }
        )
        // LoRa region: a warning, never a block. The user can still go above.
        txPowerRegionWarning(config, power, hopping)?.let {
            Text(
                it,
                style = MaterialTheme.typography.bodySmall,
                color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
            )
        }
        oneChannelWarning(config, hopping)?.let {
            Text(
                it,
                style = MaterialTheme.typography.bodySmall,
                color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
            )
        }
    }
}

/**
 * Where the power starts, and for hopping what stays on one channel and where a
 * change goes (decided 2026-12-11). iOS `SettingsView.txPowerFooterText`: the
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
 * `SettingsView.oneChannelWarning`.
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
 * other mode before the readback). iOS `SettingsView.txPowerRegionWarning`.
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
 * #624: the connected device's network ID against the app's, and a one-tap fix
 * when they disagree. iOS twin: `SettingsView.networkSection`.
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
    session: DeviceSession,
    network: AppNetworkStore,
    knownDevices: com.tinkerbug.tinkerrocket.session.KnownDeviceStore,
) {
    val appName by network.name.collectAsState()
    val appId by network.id.collectAsState()
    val identity by session.identity.collectAsState()
    val connected by session.isConnected.collectAsState()

    // 0 is the unset sentinel, and an unprovisioned device is not a mismatch —
    // it is a device nobody has told yet, which the provisioning dialog owns.
    // Flagging it here would put a scary warning on every first connect.
    val deviceId = identity.networkId
    val mismatch = appId > 0 && deviceId > 0 && deviceId != appId

    Section("Network") {
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text(appName.ifEmpty { "Not set" })
            Text(
                "ID: ${if (appId > 0) "$appId" else "—"}",
                fontFamily = androidx.compose.ui.text.font.FontFamily.Monospace,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("This device", color = MaterialTheme.colorScheme.onSurfaceVariant)
            Text(
                if (deviceId > 0) "ID: $deviceId" else "ID: —",
                fontFamily = androidx.compose.ui.text.font.FontFamily.Monospace,
                color = if (mismatch) com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn
                else MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
        // iOS shows the button, then the footer: the same order and words.
        if (mismatch) {
            TextButton(
                onClick = {
                    knownDevices.setNetworkId(appId, identity.unitId, session)
                },
                enabled = connected && identity.unitId.isNotEmpty(),
            ) { Text("Set device to \"$appName\" (ID $appId)") }
            Text(
                NetworkCopy.settingsFooter(mismatch = true),
                style = MaterialTheme.typography.bodySmall,
                color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
            )
        } else {
            Caption(NetworkCopy.settingsFooter(mismatch = false))
        }
    }
}

/** #150: how long a link-mode tap outranks the config readback. iOS: 3.0 s. */
private const val LINK_MODE_HOLD_MS = 3_000L

/** #1676: the same hold for the Transmit Slots switch. iOS: 3.0 s. */
private const val TX_SLOTS_HOLD_MS = 3_000L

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
 * Dim-and-lock wrapper for the control block under the servo-control switch.
 *
 * A scrim rather than an `enabled` flag threaded through every field: the
 * block holds NumFields, FilterChips, dropdowns and the fin-layout jog canvas,
 * none of which take one, and all of which must go inert together.  The scrim
 * detects taps only — it never consumes the drag, so the settings list still
 * scrolls through the grayed region.  [content] stays composed, so no
 * NumField is disposed (which would fire its commit-on-dispose) just because
 * servo control was switched off mid-edit.
 */
@Composable
private fun GatedControls(enabled: Boolean, content: @Composable ColumnScope.() -> Unit) {
    Box {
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
        Icon(
            Icons.AutoMirrored.Filled.KeyboardArrowRight,
            contentDescription = null,
            tint = MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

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
        Text(label, style = MaterialTheme.typography.bodyLarge)
        Switch(checked = value, onCheckedChange = onChange, enabled = enabled)
    }
}

@Composable
private fun FieldRow(content: @Composable androidx.compose.foundation.layout.RowScope.() -> Unit) {
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp), content = content)
}

/**
 * Commit-on-blur/Done field (#361 analog): local text while focused, the
 * committed value only re-seeds when it changes externally (profile switch).
 * A parse-rejected commit leaves the profile value untouched.  Compose does
 * NOT blur on taps outside focusables — the screen root clears focus on
 * background taps, and the dispose hook catches tab switches, so a pending
 * edit is never silently dropped.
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
    var text by remember(value) { mutableStateOf(value) }
    var focused by remember { mutableStateOf(false) }
    val focusManager = LocalFocusManager.current
    val commit: (String) -> Unit = { entered ->
        val clamped = range?.let { r -> entered.toIntOrNull()?.coerceIn(r)?.toString() } ?: entered
        onCommit(clamped)
    }
    val pending by androidx.compose.runtime.rememberUpdatedState(Triple(text, value, commit))
    androidx.compose.runtime.DisposableEffect(Unit) {
        onDispose {
            val (t, v, commit) = pending
            if (t != v) commit(t)
        }
    }
    OutlinedTextField(
        value = text,
        onValueChange = { text = it },
        label = { Text(label) },
        singleLine = true,
        keyboardOptions = KeyboardOptions(keyboardType = keyboard, imeAction = ImeAction.Done),
        keyboardActions = KeyboardActions(onDone = { focusManager.clearFocus() }),
        modifier = modifier.onFocusChanged { st ->
            if (focused && !st.isFocused && text != value) commit(text)
            focused = st.isFocused
        },
    )
}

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
                if (isTime) String.format(Locale.ROOT, if (ascent) "%.2f" else "%.1f", value)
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
                    // parses) leaves the profile value as it is, as an
                    // unparseable one always did. A finite one the rocket
                    // would refuse is stored, so the field and the profile
                    // agree: the range caption below turns red, and the
                    // syncer's PYRO push sends nothing until it passes.
                    PyroTriggerRule.entry(s)?.let { v ->
                        onValue(
                            if (isTime) v
                            else UnitFormatter.altitudeToMeters(v.toDouble(), units).toFloat(),
                        )
                    }
                }
                Text(
                    when (mode) {
                        PyroTriggerRule.MODE_TIME_AFTER_APOGEE -> "s after apogee"
                        PyroTriggerRule.MODE_TIME_AFTER_LAUNCH -> "s after launch"
                        PyroTriggerRule.MODE_TIME_AFTER_BURNOUT -> "s after burnout"
                        else -> "${UnitFormatter.altitudeUnit(units)} on descent"
                    },
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            // The help and the range read as one caption (owner, 2026-12-06),
            // as on iOS.
            Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                Caption(PyroTriggerRule.triggerHelp(mode, untilTiltOn))
                // #1775: red, and the pyro config held back (the syncer's PYRO
                // push), while this channel's saved trigger is one the rocket
                // refuses: a channel switched to altitude before its value is set,
                // or a value typed outside the range.
                Text(
                    PyroTriggerRule.rangeText(mode, imperial),
                    style = MaterialTheme.typography.bodySmall,
                    color = if (PyroTriggerRule.acceptsValue(mode, value)) MaterialTheme.colorScheme.onSurfaceVariant
                            else MaterialTheme.colorScheme.error,
                )
            }
            if (ascent) {
                // The two tilt limits, whole degrees. An entry that is not
                // one stores nothing, and one the rocket refuses is stored
                // and shown red, as the delay is (#1775): the syncer's PYRO
                // push sends nothing until both pass.
                // 1. Since launch, latched: one moment past it after launch
                //    and the channel never fires that flight. Its range
                //    starts at the tilt when it fires, as entered.
                NumField(
                    "Max tilt since launch (°)", maxTiltEverDeg.toString(), Modifier.fillMaxWidth(),
                    keyboard = KeyboardType.Number,
                ) { s ->
                    PyroTriggerRule.tiltEntry(s)?.let(onTiltEver)
                }
                Text(
                    PyroTriggerRule.tiltEverRangeText(maxTiltDeg),
                    style = MaterialTheme.typography.bodySmall,
                    color = if (PyroTriggerRule.acceptsTiltEver(maxTiltEverDeg, maxTiltDeg)) {
                        MaterialTheme.colorScheme.onSurfaceVariant
                    } else {
                        MaterialTheme.colorScheme.error
                    },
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
                Text(
                    PyroTriggerRule.tiltRangeText(),
                    style = MaterialTheme.typography.bodySmall,
                    color = if (PyroTriggerRule.acceptsTilt(maxTiltDeg)) MaterialTheme.colorScheme.onSurfaceVariant
                            else MaterialTheme.colorScheme.error,
                )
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
                Text(
                    PyroTriggerRule.minHeightRangeText(imperial),
                    style = MaterialTheme.typography.bodySmall,
                    color = if (PyroTriggerRule.acceptsMinHeight(minHeightM)) MaterialTheme.colorScheme.onSurfaceVariant
                            else MaterialTheme.colorScheme.error,
                )
                NumField(
                    "Min climb rate (${if (imperial) "ft/s" else "m/s"})",
                    PyroTriggerRule.minClimbText(minClimbMps, imperial), Modifier.fillMaxWidth(),
                ) { s ->
                    PyroTriggerRule.floorEntry(s, imperial)?.let(onMinClimb)
                }
                Text(
                    PyroTriggerRule.minClimbRangeText(imperial),
                    style = MaterialTheme.typography.bodySmall,
                    color = if (PyroTriggerRule.acceptsMinClimb(minClimbMps)) MaterialTheme.colorScheme.onSurfaceVariant
                            else MaterialTheme.colorScheme.error,
                )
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
                        Text(
                            PyroTriggerRule.untilTiltRangeText(maxTiltDeg),
                            style = MaterialTheme.typography.bodySmall,
                            color = if (PyroTriggerRule.acceptsUntilTilt(untilTiltDeg, maxTiltDeg)) {
                                MaterialTheme.colorScheme.onSurfaceVariant
                            } else {
                                MaterialTheme.colorScheme.error
                            },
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
                        Text(
                            if (mode == PyroTriggerRule.MODE_TIME_AFTER_LAUNCH) "s after launch" else "s after burnout",
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                    Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                        Caption(PyroTriggerRule.UNTIL_MAX_DELAY_CAPTION)
                        Text(
                            PyroTriggerRule.untilMaxDelayRangeText(value),
                            style = MaterialTheme.typography.bodySmall,
                            color = if (PyroTriggerRule.acceptsUntilMaxDelay(untilMaxDelayS, value)) {
                                MaterialTheme.colorScheme.onSurfaceVariant
                            } else {
                                MaterialTheme.colorScheme.error
                            },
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
    // The mosaic-G5's detailed GNSS log is what holds this rocket at 4k.
    val gnssHint = if (gnssLogHoldsImuAt4k) " The 8k rates need GNSS Logging set to Reduced." else ""
    if (maxHz != null && RocketProfile.imuRatePeakHz(rate) > maxHz) {
        return "This rocket logs at up to $maxHz Hz. It keeps its current rate until you " +
            "pick a supported one." + gnssHint
    }
    if (gnssHint.isNotEmpty()) {
        return "With detailed GNSS logging, this rocket logs at up to 4k." + gnssHint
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
            return "Update this rocket’s firmware to use this setting."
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
 * Unknown is sent at once; Measured only opens the three fields, empty on an
 * Unknown profile, and the offset goes out when they are committed (blur /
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
    onCommit: (AntennaOffset) -> Unit,
) {
    // Local, so the picker can say Measured before anything is stored
    // (iOS antennaDraft). Re-seeded when the profile's own value flips. Each
    // field re-seeds on its OWN component only (the NumField rule), so one
    // field's commit landing cannot reset another mid-edit.
    var measured by remember(offset.known) { mutableStateOf(offset.known) }
    var xText by remember(offset.xMm) { mutableStateOf(offset.xMm.toString()) }
    var yText by remember(offset.yMm) { mutableStateOf(offset.yMm.toString()) }
    var zText by remember(offset.zMm) { mutableStateOf(offset.zMm.toString()) }
    // Typing not yet committed (iOS antennaTyped): set by a keystroke,
    // cleared when the three go out. Until the user types, an empty field
    // is no error, and leaving the screen commits nothing — a Measured
    // profile shown and left alone is never sent again.
    var typed by remember { mutableStateOf(false) }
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
                    // An Unknown profile's zeros are no measurement: the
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
    if (reported == null) return "$text Update this rocket’s firmware to use this setting."
    val note = antennaOffsetReceiverNote(receiver)
    text += when {
        measuredShown && !profile.known -> " Not sent yet: enter all three, then tap Done."
        reported == profile && reportedByFlightComputer ->
            if (note == null) " In use by the flight computer." else " Held by the flight computer."
        reported == profile -> " Sent to the rocket; the flight computer has not reported it yet."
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
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
        options.forEachIndexed { i, label ->
            FilterChip(
                selected = i == selected,
                onClick = { if (i != selected) onSelect(i) },
                enabled = enabled,
                label = {
                    Text(
                        label,
                        maxLines = 1,
                        style = MaterialTheme.typography.labelMedium,
                        textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                        modifier = Modifier.fillMaxWidth(),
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

/** iOS wheel/menu Picker analog: labeled dropdown. */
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
    Box(modifier) {
        OutlinedButton(onClick = { open = true }, modifier = Modifier.fillMaxWidth(), enabled = enabled) {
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
 * iOS "Active on rocket" row: the device-reported ACTIVE mounting beside the
 * profile SETTING (a v3-orientation FC reports it via imu_orient; hidden
 * until then).  A child composable so the session flows don't recompose the
 * whole Settings screen.
 */
@Composable
private fun ActiveOrientRow(session: DeviceSession) {
    val name by session.imuOrientationName.collectAsState()
    val mode by session.imuOrientationMode.collectAsState()
    if (name.isEmpty()) return
    Row(
        Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text("Active on rocket", style = MaterialTheme.typography.bodyLarge)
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
