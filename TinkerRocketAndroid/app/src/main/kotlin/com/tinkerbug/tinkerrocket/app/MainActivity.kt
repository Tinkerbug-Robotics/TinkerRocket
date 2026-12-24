package com.tinkerbug.tinkerrocket.app

import android.Manifest
import android.content.Intent
import android.content.pm.PackageManager
import android.net.Uri
import android.provider.Settings
import android.os.Build
import android.os.Bundle
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.material3.Surface
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.ui.Modifier
import androidx.core.content.ContextCompat
import com.tinkerbug.tinkerrocket.app.theme.TinkerRocketTheme
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.rocketIdsInUse
import kotlinx.coroutines.launch

class MainActivity : ComponentActivity() {

    private val blePermissions = buildList {
        add(Manifest.permission.BLUETOOTH_SCAN)
        add(Manifest.permission.BLUETOOTH_CONNECT)
        // Location rides the same prompt (direction-to-rocket arrow, map
        // phone dot) but never GATES the app — BLE does.  #1616: FINE and
        // COARSE together; FINE alone is ignored on some Android 12 builds.
        addAll(PhoneLocationManager.PERMISSIONS)
        if (Build.VERSION.SDK_INT >= 33) add(Manifest.permission.POST_NOTIFICATIONS)
    }.toTypedArray()

    private val permissionsGranted = mutableStateOf(false)

    // #1413: whether the system will still show a prompt. Android silently
    // auto-denies a permanently-denied permission, so after the second refusal
    // the Grant button did nothing at all and said nothing about why. When this
    // is true the screen sends the user to Settings instead.
    private val permissionPermanentlyDenied = mutableStateOf(false)

    private fun refreshPermissionState() {
        permissionsGranted.value = bleGranted()
        permissionPermanentlyDenied.value = !permissionsGranted.value &&
            !shouldShowRequestPermissionRationale(Manifest.permission.BLUETOOTH_SCAN)
    }

    /** This app's own page in Settings, where its permissions live. */
    private fun openAppSettings() {
        startActivity(
            Intent(
                Settings.ACTION_APPLICATION_DETAILS_SETTINGS,
                Uri.fromParts("package", packageName, null),
            ),
        )
    }

    private fun bleGranted(): Boolean =
        listOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
            .all { ContextCompat.checkSelfPermission(this, it) == PackageManager.PERMISSION_GRANTED }

    private val requestPermissions =
        registerForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) {
            // shouldShowRequestPermissionRationale is only meaningful AFTER a
            // refusal, so this is the moment to read it (#1413).
            refreshPermissionState()
        }

    // #1413: granting in Settings and coming back used to leave the user
    // stranded on the permission screen — permissionsGranted was only ever read
    // in onCreate and in the launcher callback, and neither runs on that
    // return. Re-read it on every resume so the app recovers without a relaunch.
    override fun onResume() {
        super.onResume()
        refreshPermissionState()
    }

    // A .trfw handed to the instance already on top (a sender's
    // FLAG_ACTIVITY_SINGLE_TOP) arrives here rather than in onCreate.
    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        setIntent(intent)
        receiveRocketPackage(intent)
    }

    /**
     * Read a file another app hands over (the VIEW intent filters in the
     * manifest) into the inbox, which says where it waits
     * (docs/plans/rocket-firmware-bundle.md; iOS `RocketPackageOpening`).
     * Read here, at once, while the grant to read it holds; nothing is
     * flashed until the firmware screen checks it against a rocket.
     *
     * The activity keeps the standard launch mode: a file opened from Gmail,
     * say, opens an instance in Gmail's task, over the same process-wide
     * fleet and inbox. singleTask would bring this task forward instead, but
     * would also clear whatever is stacked over it on every launch.
     */
    private fun receiveRocketPackage(intent: Intent?) {
        if (intent?.action != Intent.ACTION_VIEW) return
        val uri = intent.data ?: return
        if (uri.scheme != android.content.ContentResolver.SCHEME_CONTENT &&
            uri.scheme != android.content.ContentResolver.SCHEME_FILE
        ) {
            return
        }
        val container = (application as TinkerRocketApp).container
        val context = applicationContext
        container.fleetScope.launch(kotlinx.coroutines.Dispatchers.IO) {
            val name = displayName(context, uri)
            container.rocketPackages.receive(name, readRocketPackageFile(context, uri))
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        val container = (application as TinkerRocketApp).container

        permissionsGranted.value = bleGranted()
        // No cold-start resume: the #633 one reconnected the last device on
        // every start AND on every configuration change (a rotation re-runs
        // onCreate), bringing a dropped board back on its own. Owner's rule,
        // 2026-12-04: a board that dropped stays down until the user connects.
        if (!permissionsGranted.value) {
            requestPermissions.launch(blePermissions)
        }

        // Update check: once per app start, one network hit per day, silent on
        // every failure (no signal at a launch site is normal). Fleet scope so
        // it survives the activity; the banner reads the StateFlow whenever.
        container.fleetScope.launch { container.updateChecker.checkThrottled() }

        // A .trfw opened from another app. Once per delivery: a rotation
        // re-runs onCreate with the same intent, which was already read.
        if (savedInstanceState == null) receiveRocketPackage(intent)

        setContent {
            // Design-token theme (iOS reference values) — see app/theme/.
            TinkerRocketTheme {
                val unitSystem by container.units.system.collectAsState()
                val appNetworkId by container.networkStore.id.collectAsState()
                androidx.compose.runtime.CompositionLocalProvider(
                    com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem provides unitSystem,
                    com.tinkerbug.tinkerrocket.app.theme.LocalAppNetworkId provides appNetworkId,
                    LocalOfflineTileCache provides container.tileCache,   // #1092 item 1
                ) {
                Surface(Modifier.fillMaxSize().statusBarsPadding()) {
                    // Where an opened .trfw waits, said over whatever screen is
                    // up (iOS RocketPackageOpening's alert).
                    RocketPackageNotice(container.rocketPackages)
                    // #1057: the scanner is not reachable until a network name
                    // exists. Without it the app sits on network ID 0 — the
                    // firmware's factory default AND the app's "unset"
                    // sentinel — so it pushes nothing to a new device and
                    // every mismatch surface stays gated off, which is
                    // invisible until the day an iOS-provisioned rocket has to
                    // talk to an Android-set-up base station.
                    val onboarded by container.networkStore.onboarded.collectAsState()
                    if (!onboarded) {
                        OnboardingScreen(onContinue = { container.networkStore.setNetwork(it) })
                        return@Surface
                    }
                    val granted by permissionsGranted
                    var demoFleet by remember {
                        mutableStateOf<FleetManager<DeviceSession>?>(null)
                    }
                    val fleet = demoFleet ?: container.fleet

                    val devices by fleet.devices.collectAsState()
                    val active by fleet.activeDeviceId.collectAsState()
                    val activeDevice = active?.let { devices[it] }

                    // #1057: first-connect provisioning. The identity readback
                    // lands ~1 s after connect and carries the board's unit id;
                    // the registry says whether this app has ever set that
                    // board up. Both halves already existed — isProvisioned /
                    // markProvisioned had no callers outside their unit tests.
                    val provisioningIdentity by (
                        activeDevice?.session?.identity
                            ?: kotlinx.coroutines.flow.MutableStateFlow(
                                com.tinkerbug.tinkerrocket.session.DeviceIdentity(),
                            )
                        ).collectAsState()
                    var provisioningDismissedFor by remember { mutableStateOf<String?>(null) }
                    val appNetworkId by container.networkStore.id.collectAsState()
                    val needsProvisioning = activeDevice != null &&
                        provisioningIdentity.unitId.isNotEmpty() &&
                        provisioningIdentity.unitId != provisioningDismissedFor &&
                        !container.knownDevices.isProvisioned(provisioningIdentity.unitId)
                    if (needsProvisioning && activeDevice != null) {
                        // #1676: the network the board will be on once saved
                        // (the app's, which Save pushes, else its own), and the
                        // IDs other boards hold there: the registry's and every
                        // rocket the fleet hears. Keep the board's own ID only
                        // while nobody else holds it; two rockets under one ID
                        // interleave on the base station and block each
                        // other's pyro commands.
                        val targetNetworkId =
                            if (appNetworkId > 0) appNetworkId else provisioningIdentity.networkId
                        val takenRocketIds = fleet.rocketIdsInUse(targetNetworkId, provisioningIdentity.unitId)
                        DeviceProvisioningDialog(
                            unitId = provisioningIdentity.unitId,
                            initialName = provisioningIdentity.unitName
                                .ifEmpty { activeDevice.advertisedName },
                            initialRocketId = com.tinkerbug.tinkerrocket.session.KnownDeviceStore
                                .provisioningRocketID(provisioningIdentity.rocketId, takenRocketIds),
                            takenRocketIds = takenRocketIds,
                            isBaseStation = activeDevice.session.isBaseStation,
                            appNetworkId = appNetworkId,
                            store = container.knownDevices,
                            pusher = activeDevice.session,
                            onDone = { provisioningDismissedFor = provisioningIdentity.unitId },
                            // docs/plans/rockets-and-devices.md: and which rocket it is in.
                            rockets = container.profileStore,
                            fleetScope = container.fleetScope,
                        )
                    }

                    // A set-up board in no rocket (its rocket was deleted, or it
                    // was removed from it): the syncer waits, reading and sending
                    // nothing, until the user puts it in one.  The real fleet
                    // only: the syncer follows its active device.
                    val syncState by container.syncer.syncState.collectAsState()
                    var whichRocketDismissedFor by remember { mutableStateOf<String?>(null) }
                    val waiting = syncState as? com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState.NeedsRocket
                    if (activeDevice != null && !needsProvisioning && waiting != null &&
                        waiting.unitId == provisioningIdentity.unitId &&
                        waiting.unitId != whichRocketDismissedFor &&
                        // Just set up: the sheet's own choice is on its way.
                        waiting.unitId != provisioningDismissedFor &&
                        container.knownDevices.isProvisioned(waiting.unitId)
                    ) {
                        ChangeRocketDialog(
                            unitId = waiting.unitId,
                            boardName = waiting.boardName,
                            store = container.profileStore,
                            fleetScope = container.fleetScope,
                            connected = true,
                            title = "Which rocket is ${waiting.boardName} in?",
                            onDone = { whichRocketDismissedFor = waiting.unitId },
                            dismissLabel = "Not now",
                        )
                    }

                    // #1063: OBSERVE the session's state, don't just read a
                    // plain map. runningOta() over a non-snapshot mutableMapOf
                    // did not invalidate this branch when the session left
                    // isRunning, so a failed OTA kept OtaProgressScreen up
                    // with the reason it wrote never reaching the operator.
                    // Holding the candidate and collecting its state makes the
                    // `when` below re-evaluate on every transition.
                    val otaCandidate = container.runningOta() ?: container.lastOta()
                    val otaState by (otaCandidate?.state
                        ?: kotlinx.coroutines.flow.MutableStateFlow(
                            com.tinkerbug.tinkerrocket.session.OtaSession.State.Idle,
                        )).collectAsState()
                    val otaInFlight = otaCandidate?.takeIf {
                        otaState !is com.tinkerbug.tinkerrocket.session.OtaSession.State.Idle
                    }

                    // Voice and profile sync for the REAL fleet are bound at
                    // process scope in AppContainer, not here: a LaunchedEffect
                    // cannot re-bind them after a mid-flight drop that happens
                    // while the app is backgrounded (paused Recomposer, and the
                    // key reads unchanged once the reconnect ladder refills the
                    // map).  That is #829's mechanism and iOS #989's bug; both
                    // used to live right here.
                    //
                    // The DEMO fleet is a separate FleetManager the container
                    // does not own, so it still binds from the composition —
                    // which is fine, and only fine, because nothing is flying:
                    // demo mode exists to be looked at, and its "flight" ends
                    // when the screen does.
                    if (demoFleet != null) {
                        LaunchedEffect(demoFleet, devices, active) {
                            container.fleetScope.launch {
                                container.routeDeviceBindings(fleet)
                            }
                        }
                    }

                    // #385: keep the screen awake while any device is
                    // connected. This one genuinely IS activity-scoped — the
                    // window flag dies with the window either way.
                    //
                    // #829: starting the foreground service used to ride along
                    // here and must not — a LaunchedEffect cannot restart it
                    // after a mid-flight drop (paused Recomposer, and the key
                    // reads unchanged once the ladder refills the map). That
                    // now lives in AppContainer at process scope, keyed on
                    // fleet.linkActive. The demo fleet is a separate
                    // FleetManager, so container.fleet stays empty in demo
                    // mode and the service still never starts there.
                    LaunchedEffect(devices.isEmpty()) {
                        if (devices.isEmpty()) {
                            window.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
                        } else {
                            window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
                        }
                    }

                    // The checklist the dashboard's "Preflight n/m" line opened,
                    // by its rocket.  Held here, above everything that needs a
                    // device, because it is the rocket's and not the link's
                    // (iOS DashboardSheet.preflight): it stays up when its
                    // link drops, where a link's tools close.
                    val dashboardChecklist = remember { DashboardChecklist() }

                    when {
                        !granted -> PermissionScreen(
                            permanentlyDenied = permissionPermanentlyDenied.value,
                            onRequest = { requestPermissions.launch(blePermissions) },
                            onOpenSettings = { openAppSettings() },
                        )
                        // Simple 2-screen state nav; NavHost lands with the
                        // next batch of destinations (plan §4).  The dashboard
                        // and what it opens over itself (DashboardToolHost.kt):
                        // an open checklist comes before the device, and so
                        // before the screens a lost link falls back to below.
                        dashboardChecklist.holdsTheScreen(activeDevice) -> DashboardToolHost(
                            checklist = dashboardChecklist,
                            activeDevice = activeDevice,
                            checklistScreen = { rocketId, onBack ->
                                // The same screen the Preflight Checklist page
                                // opens, on whichever link speaks for the
                                // rocket now, or none.
                                PreflightChecklistScreen(
                                    rocketId = rocketId,
                                    links = rememberPreflightLinks(fleet, virtual = demoFleet != null),
                                    preflight = container.preflightStore,
                                    profiles = container.profileStore,
                                    syncer = container.syncer,
                                    fleetScope = container.fleetScope,
                                    onBack = onBack,
                                )
                            },
                        ) { device, tools ->
                            var tab by remember { mutableStateOf(0) }
                            // Which tool sub-screen is open, hoisted out of
                            // DashboardScreen so the top bar can see it. The bar
                            // is drawn ABOVE this `when`, so it stays on screen
                            // over a tool -- and its chevron used to read `tab`,
                            // which is still 0 there, so it took the DISCONNECT
                            // branch. That is the one exit a teardown hook cannot
                            // cover: the GATT goes down before the composition
                            // unwinds, so the cleanup write lands on a dead
                            // transport and the FC stays in servo-test or
                            // mag-cal with nothing on screen to say so.
                            // DashboardToolHost closes it on an active-device hop.
                            val tool = tools.tool
                            // A whole-rocket firmware update outlives the out
                            // computer's restart, which unmounts this branch
                            // (OtaProgressScreen stands in meanwhile); its
                            // screen comes back with the device, the run
                            // still going (docs/plans/rocket-firmware-bundle.md).
                            LaunchedEffect(device.deviceId) {
                                if (container.rocketUpdateRunning(device.deviceId)) {
                                    tools.open("ota", device.deviceId)
                                }
                            }
                            // A tool screen with work it would lose (the
                            // accelerometer calibration's measured faces) asks
                            // before the bar's chevron or tabs close it.
                            val toolLeave = remember { ToolLeaveGuard() }
                            fun openTool(name: String?, deviceId: String = device.deviceId) {
                                if (name != null && deviceId != device.deviceId) {
                                    fleet.setActiveDevice(deviceId)
                                }
                                tools.open(name, deviceId)
                            }
                            androidx.compose.foundation.layout.Column {
                                // iOS toolbar arrangement (design pass):
                                // chevron + units | book · map · voice · gear.
                                ConnectedTopBar(
                                    tab = tab,
                                    toolOpen = tool != null,
                                    onCloseTool = { toolLeave.leave { tools.close() } },
                                    // Closing the tool on a tab change is load
                                    // bearing now that `tool` outlives the tab:
                                    // otherwise returning to tab 0 would re-enter
                                    // the tool and re-fire its entry command,
                                    // re-arming servo test after the stop went out.
                                    onTab = { toolLeave.leave { tools.close(); tab = it } },
                                    onDisconnect = {
                                        fleet.disconnect(device.deviceId)
                                        demoFleet = null
                                    },
                                    unitStore = container.units,
                                    container = container,
                                )
                                when (tab) {
                                    0 -> androidx.compose.runtime.CompositionLocalProvider(
                                        LocalToolLeaveGuard provides toolLeave,
                                    ) { DashboardScreen(
                                        fleet = fleet,
                                        device = device,
                                        demo = demoFleet != null,
                                        syncer = container.syncer,
                                        phoneLocation = container.phoneLocation,
                                        profileStore = container.profileStore,
                                        container = container,
                                        tool = tool,
                                        onTool = { openTool(it) },
                                        onToolFor = { t, id -> openTool(t, id) },
                                        // A section's "Preflight n/m" line: its
                                        // rocket's checklist, held above this
                                        // device (dashboardChecklist).
                                        onChecklist = { dashboardChecklist.open(it) },
                                        // Dashboard advisories that point at a
                                        // setting (iOS opens the settings
                                        // sheet); same tab-change discipline as
                                        // onTab above — close any open tool.
                                        onOpenSettings = { tools.close(); tab = 3 },
                                        onDisconnect = {
                                            fleet.disconnect(device.deviceId)
                                            demoFleet = null
                                        },
                                    ) }
                                    1 -> FilesScreen(
                                        device = device,
                                        fleetScope = container.fleetScope,
                                        profileStore = container.profileStore,
                                    )
                                    2 -> MapTab(
                                        container = container,
                                        session = device.session,
                                        fleet = fleet,
                                    )
                                    // The Settings tab opens the Reverse Drift Cast in
                                    // place, from the Guidance section's row.
                                    else -> DashboardSettingsTab(container) { openReverseDriftCast ->
                                      // A LoRa region override also goes to every
                                      // other connected board.
                                      androidx.compose.runtime.CompositionLocalProvider(
                                        LocalLoraRegionPeers provides {
                                            fleet.devices.value.values.map { it.session }
                                                .filter { it.isConnected.value }
                                        },
                                      ) {
                                        SettingsScreen(
                                            store = container.profileStore,
                                            syncer = container.syncer,
                                            fleetScope = container.fleetScope,
                                            session = device.session,
                                            preflight = container.preflightStore,
                                            // #624: lets the Network section fix a
                                            // drifted device ID without first
                                            // disconnecting to reach My Devices.
                                            network = container.networkStore,
                                            knownDevices = container.knownDevices,
                                            // While the flight computer is off or not
                                            // running, Settings points at the
                                            // dashboard's Firmware tool: an update may
                                            // be the only way forward for an FC that
                                            // cannot finish booting.
                                            onOpenFirmware = { tab = 0; openTool("ota") },
                                            // #1629: and at the dashboard's six-face
                                            // accelerometer calibration, the same way.
                                            onOpenAccelCal = { tab = 0; openTool("accelcal") },
                                            // ...and the other two, so Settings lists all
                                            // three calibrations as iOS does.
                                            onOpenMagCal = { tab = 0; openTool("magcal") },
                                            onOpenGyroCal = { tab = 0; openTool("sensorcal") },
                                            // #1650: a direct link's Test Pyro Channel.
                                            onOpenPyroTest = { ch -> tab = 0; openTool(pyroTestTool(ch)) },
                                            onOpenReverseDriftCast = openReverseDriftCast,
                                            // An unfinished whole-rocket update locks
                                            // the flight computer's settings.
                                            rocketUpdates = container.rocketUpdates,
                                        )
                                      }
                                    }
                                }
                            }
                        }
                        // A flash in flight outranks the scanner: the device
                        // vanishes from the fleet while it reboots, and the
                        // user must not lose sight of an update in progress.
                        activeDevice == null && otaInFlight != null ->
                            OtaProgressScreen(otaInFlight)

                        else -> {
                            var showRockets by remember { mutableStateOf(false) }
                            var rocketToOpen by remember { mutableStateOf<java.util.UUID?>(null) }
                            var showMyDevices by remember { mutableStateOf(false) }
                            var showSavedFlights by remember { mutableStateOf(false) }
                            var showSavedLandings by remember { mutableStateOf(false) }
                            var showDriftPrediction by remember { mutableStateOf(false) }
                            var showPreflight by remember { mutableStateOf(false) }
                            if (showRockets) {
                                // docs/plans/rockets-and-devices.md: the rockets
                                // and the boards in them, no device needed.  Above
                                // My Devices, which opens a board's rocket here
                                // and gets the screen back on Back.
                                RocketsNavigator(
                                    container = container,
                                    session = null,
                                    initialRocketId = rocketToOpen,
                                    onBack = { showRockets = false; rocketToOpen = null },
                                )
                            } else if (showPreflight) {
                                // Preflight Checklist page (Step Menu +
                                // rockets' checklists) — no device
                                // needed (iOS front-page entry).
                                PreflightMasterScreen(
                                    preflight = container.preflightStore,
                                    profiles = container.profileStore,
                                    fleetScope = container.fleetScope,
                                    onBack = { showPreflight = false },
                                    links = rememberPreflightLinks(container.fleet),
                                    syncer = container.syncer,
                                )
                            } else if (showDriftPrediction) {
                                // Where a rocket lands from the forecast
                                // winds — runs with no device, like the iOS
                                // front-page entry.  The Reverse Drift Cast
                                // moved to a board's Guidance settings
                                // (docs/plans/rockets-and-devices.md).
                                DriftPredictionScreen(
                                    container = container,
                                    onBack = { showDriftPrediction = false },
                                )
                            } else if (showSavedLandings) {
                                // The saved landings on a map — no session
                                // needed (iOS front-page entry).
                                SavedLandingsScreen(
                                    container = container,
                                    onBack = { showSavedLandings = false },
                                )
                            } else if (showSavedFlights) {
                                // #635: local cache only — no session needed.
                                SavedFlightsScreen(onBack = { showSavedFlights = false })
                            } else if (showMyDevices) {
                                DeviceManagerScreen(
                                    store = container.knownDevices,
                                    fleet = container.fleet,
                                    network = container.networkStore,
                                    fleetScope = container.fleetScope,
                                    onBack = { showMyDevices = false },
                                    rockets = container.profileStore,
                                    onOpenRocket = { id -> rocketToOpen = id; showRockets = true },
                                )
                            } else {
                                val update by container.updateChecker.available.collectAsState()
                                ScannerScreen(
                                    fleet = container.fleet,
                                    onDemo = {
                                        demoFleet = buildDemoFleet(
                                            this@MainActivity, container.fleetScope,
                                        ).also {
                                            it.scan(userInitiated = true)
                                            it.connect("demo:01")
                                        }
                                    },
                                    onRockets = { showRockets = true },
                                    onMyDevices = { showMyDevices = true },
                                    onSavedFlights = { showSavedFlights = true },
                                    onSavedLandings = { showSavedLandings = true },
                                    onDriftPrediction = { showDriftPrediction = true },
                                    onPreflight = { showPreflight = true },
                                    unitStore = container.units,
                                    updateVersion = update?.versionName,
                                    onGetUpdate = {
                                        update?.let {
                                            startActivity(
                                                android.content.Intent(
                                                    android.content.Intent.ACTION_VIEW,
                                                    android.net.Uri.parse(it.htmlUrl),
                                                ),
                                            )
                                        }
                                    },
                                )
                            }
                        }
                    }
                }
                }
            }
        }
    }
}
