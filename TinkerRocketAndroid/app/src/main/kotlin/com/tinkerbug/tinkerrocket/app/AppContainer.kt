package com.tinkerbug.tinkerrocket.app

import android.app.Application
import android.content.Context
import android.util.Log
import com.tinkerbug.tinkerrocket.ble.AndroidBleScanner
import com.tinkerbug.tinkerrocket.ble.AndroidTransportFactory
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FleetOwner
import com.tinkerbug.tinkerrocket.session.FleetSessionFactory
import com.tinkerbug.tinkerrocket.session.HttpIonosphereFetch
import com.tinkerbug.tinkerrocket.session.IonosphereCache
import com.tinkerbug.tinkerrocket.session.IonosphereSource
import com.tinkerbug.tinkerrocket.session.KnownDeviceStorage
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.LeftOpenSettings
import com.tinkerbug.tinkerrocket.session.OwnerCodeStorage
import com.tinkerbug.tinkerrocket.session.OwnerCodeStore
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.TransportFactory
import com.tinkerbug.tinkerrocket.session.givenNameOf
import com.tinkerbug.tinkerrocket.session.baseStationTakingOver
import com.tinkerbug.tinkerrocket.session.calloutSession
import com.tinkerbug.tinkerrocket.session.dashboardRows
import com.tinkerbug.tinkerrocket.session.hasLostRow
import com.tinkerbug.tinkerrocket.session.padGapMs
import com.tinkerbug.tinkerrocket.session.pageDeviceId
import com.tinkerbug.tinkerrocket.session.recoveryOf
import kotlinx.coroutines.CoroutineExceptionHandler
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.flow.collectLatest
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.asCoroutineDispatcher
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import java.io.File
import java.util.concurrent.Executors
import java.util.Locale

/**
 * Manual DI (android-port plan §1 — no Hilt): ~10 app-scoped singletons with
 * constructor wiring.  The fleet stack runs on ONE confined dispatcher (the
 * single-writer contract, plan §3) that is deliberately NOT Main, so the
 * pipeline keeps running during future service-only operation.
 *
 * This is the production twin of FleetSessionCompositionTest's wiring —
 * the composed shape the Phase 2 review demanded stays the tested shape.
 */
class AppContainer(app: Application) {

    private val fleetDispatcher =
        Executors.newSingleThreadExecutor { r -> Thread(r, "tr-fleet") }.asCoroutineDispatcher()

    /**
     * Last-resort backstop (#830).  A SupervisorJob stops a failing child from
     * cancelling its siblings; it does NOT stop the throwable reaching
     * Android's default handler, which kills the process.  Before this there
     * was no CoroutineExceptionHandler anywhere in the app, so a single
     * unguarded `scope.launch` — an adapter switched off mid-scan was enough —
     * took the whole app down, potentially with a rocket in the air.
     *
     * This is deliberately a net, not a strategy: every failure that can be
     * anticipated is still caught where it happens, so it can be reported to
     * the user and recovered from. What lands here is a bug, and it is logged
     * loudly enough to find.
     */
    private val fleetExceptionHandler = CoroutineExceptionHandler { _, e ->
        Log.e("AppContainer", "uncaught exception in fleetScope — swallowed to keep the process alive", e)
    }

    val fleetScope = CoroutineScope(SupervisorJob() + fleetDispatcher + fleetExceptionHandler)

    val knownDevices = KnownDeviceStore(PrefsKnownStorage(app))

    /** #150 app-side network identity (iOS @AppStorage networkName/networkID). */
    val networkStore = AppNetworkStore(app)

    /** Pre-flight checklists: the Step Menu + the steps of each board's list in its rocket. */
    val preflightStore = com.tinkerbug.tinkerrocket.session.PreflightStore(
        directory = File(app.filesDir, "preflight_checklists"),
    )

    // Loads a handful of small JSON files at app create — acceptable on Main;
    // all MUTATORS go through the fleet dispatcher (single-writer contract).
    // Rockets, their settings and the boards in them
    // (docs/plans/rockets-and-devices.md).  A first load over an older build's
    // files converts them, by what My Devices knows of each board's family.
    val profileStore = RocketProfileStore(
        directory = app.filesDir,
        activeStorage = PrefsActiveProfileStorage(app),
        preflight = preflightStore,
        family = { knownDevices.device(it)?.boardFamily },
        isForgotten = knownDevices::isForgotten,
        logError = { text, e -> Log.e("RocketProfileStore", text, e) },
    )

    /** The pyro channel being edited: here, so that a turned phone or a dropped link does not lose it. */
    val pyroChannelPage = PyroChannelPage()

    init {
        // Before the first board connects: a list of My Devices that could not
        // be read would be written with that board alone.
        knownDevices.keep(profileStore.boards.value.filterValues { it.rocketId != null }.keys)
        // Pre-Step-Menu checklists become explicit lists once every rocket is
        // known (docs/plans/rockets-and-devices.md, "the Step Menu"); a no-op
        // once done.
        preflightStore.migrateToStepMenu(profileStore.rockets.value.map { it.id })
        // And each rocket's own list goes to the boards in it; from then on the
        // profile store hands one over as a board is put in a rocket.
        preflightStore.giveListsToBoards(profileStore.boards.value)
    }

    val syncer = ActiveRocketSyncer(fleetScope) { text, e -> Log.e("ActiveRocketSyncer", text, e) }

    /** What the last connection with each board left open, for the next one ([DeviceSession]). */
    private val leftOpenSettings = LeftOpenSettings()

    /**
     * Whole-rocket firmware updates started on this phone and not yet seen
     * finish, with both images (docs/plans/rocket-firmware-bundle.md; iOS
     * `RocketUpdateStore.shared`).  No-backup storage, as iOS excludes its
     * folder from backup: a restored phone has no run of its own to finish.
     */
    val rocketUpdates = com.tinkerbug.tinkerrocket.session.RocketUpdateStore(
        File(app.noBackupFilesDir, "RocketUpdates"),
    )

    /**
     * A .trfw opened from another app, waiting for the firmware screen of a
     * connected rocket (docs/plans/rocket-firmware-bundle.md; iOS
     * `RocketPackageInbox.shared`). MainActivity fills it from the VIEW
     * intent; the rocket update card takes from it.
     */
    val rocketPackages = com.tinkerbug.tinkerrocket.session.RocketPackageInbox()

    init {
        // A whole-rocket firmware update holds every settings send while the
        // two computers may disagree, and hands back once it has finished
        // (rocketUpdateSessionFor's onFinished). iOS wires the same pair in
        // DashboardView.
        syncer.settingsHold = { s ->
            val id = s.identity.value
            rocketUpdates.holdsSettings(id.unitId, id.firmwareVersion, id.fcFirmwareVersion)
        }
    }

    /** Phone GPS + heading (ref-counted; consumers start/stop). */
    val phoneLocation = PhoneLocationManager(app)
    /** The winds of every landing prediction, saved for a field with no signal (#2157 `GAP-U9`). */
    var windForecasts = com.tinkerbug.tinkerrocket.session.WindForecasts(File(app.filesDir, "winds/forecasts.json"))
        @androidx.annotation.VisibleForTesting set

    /**
     * #1056: ONE landing predictor for the app, so the pinned prediction and
     * the cached wind profile outlive tab switches and reconnects. #1939: it
     * follows the active device for the whole connected session
     * ([routeDeviceBindings]), Map tab shown or not; the tab only reads it.
     * It used to be attached only while the tab was composed, so with another
     * tab up it fetched no pad winds and made no predictions. iOS holds its
     * predictor the same way, on BLEFleet.
     */
    val landingPredictor = com.tinkerbug.tinkerrocket.session.LandingPredictor(fleetScope, knownDevices, windForecasts)

    /**
     * Saved landings: the last three flights' landing information, on disk,
     * for a flyer whose app closed before they reached the rocket (iOS:
     * BLEFleet.landingLog).  Fed every rocket frame of the REAL fleet (the
     * session factory's fix hook below; the demo fleet never reaches it) and
     * the predictor's output (init).  Internal storage, like the rockets.
     */
    val landingLog = com.tinkerbug.tinkerrocket.session.LandingLog(
        File(app.filesDir, "saved_landings.json"),
        fleetScope,
    )

    /** GitHub-releases update check (plan §1); throttled + failure-silent. */
    val updateChecker = UpdateChecker(app)

    /**
     * #1600 phase 5: the GPS broadcast ionosphere the phone sends each
     * rocket it connects to (command 84, [DeviceSession]), from NOAA's daily
     * navigation file.  Internal storage, not the cache dir
     * Android reclaims: the set fetched at home is the one the field needs.
     * Refreshes run on IO, off the fleet thread, and outlive the screen that
     * asked; the one at start is in the init block below.
     */
    val ionosphere = IonosphereSource(
        scope = CoroutineScope(SupervisorJob() + Dispatchers.IO + fleetExceptionHandler),
        cache = IonosphereCache(File(app.filesDir, "ionosphere/klobuchar.json")),
        fetch = HttpIonosphereFetch.fetch,
    )

    /**
     * App-wide display units (iOS #160 twin — same UserDefaults key name and
     * raw values for the parity ledger's key inventory).  Declared before the
     * announcer, which captures it for spoken units.  Wire/log/CSV stay SI;
     * conversion happens only at display and speech.
     */
    val units = UnitStore(app)

    /**
     * Voice callouts (#643): policy in :core:session, TextToSpeech behind the
     * AnnouncerSpeech seam.  App-scoped, unlike iOS's per-DashboardView
     * @StateObject — a mid-flight navigation away from the dashboard must not
     * tear down the announcer.  Enabled flag shares the iOS UserDefaults key
     * name for the parity ledger's key inventory.
     */
    val ttsSpeaker = TtsSpeaker(app)
    val announcer: com.tinkerbug.tinkerrocket.session.FlightAnnouncer = run {
        val prefs = app.getSharedPreferences(VoicePrefs.FILE, Context.MODE_PRIVATE)
        com.tinkerbug.tinkerrocket.session.FlightAnnouncer(
            speech = ttsSpeaker,
            // Unset = on; a stored on or off wins.
            initialEnabled = VoicePrefs.stored(prefs),
            onEnabledChanged = { VoicePrefs.save(prefs, it) },
            unitSystem = { units.system.value },
            // #813: the flyer's own descent figures, so a deployment can be
            // graded against what THIS rocket is supposed to do: the one that
            // is called out, which need not be the active one.
            recovery = {
                fleet.calloutSession()?.let { link ->
                    link.voiceStreamRocketId?.let {
                        profileStore.recoveryOf(link, it, knownDevices, System.currentTimeMillis())
                    }
                }
            },
            voiceRocket = { alerts.voiceRocket() },
            hasBaseStation = { fleet.voiceDevice() != null },
            // The predicted landing call fires with no frame arriving, so it
            // needs a timer: on the fleet scope, the announcer's own thread.
            schedule = { atMs, action ->
                val job = fleetScope.launch {
                    delay((atMs - System.currentTimeMillis()).coerceAtLeast(0))
                    action()
                }
                ({ job.cancel() })
            },
        )
    }

    /**
     * What is said of a rocket with no screen asking (#2157): a rocket that
     * turned red on the pad, and the radio link.  Here for the voice's own
     * reason: the composition is stopped while the phone is in a pocket.
     */
    val alerts = com.tinkerbug.tinkerrocket.session.FleetAlerts(
        fleet = { fleet },
        announcer = { announcer },
        rows = { nowMs -> fleet.dashboardRows(profileStore, syncer, nowMs) },
    )

    /**
     * OTA sessions keyed by device id.  Owned HERE, above the fleet, because
     * the fleet destroys and recreates a DeviceSession across every
     * disconnect — including the post-OTA reboot (#140).  Keeping the OTA
     * session here is what lets the flow survive that cycle and report the
     * post-reboot version, and what keeps a finished result visible when the
     * user navigates away and back.
     */
    private val otaSessions = mutableMapOf<String, com.tinkerbug.tinkerrocket.session.OtaSession>()

    /**
     * The OTA currently mid-flight, if any.  During the post-flash reboot the
     * device disappears from the fleet, so the normal device UI unmounts —
     * this is what lets the app keep showing progress instead of dropping the
     * user back to the scanner while their firmware is being written.
     */
    fun runningOta(): com.tinkerbug.tinkerrocket.session.OtaSession? =
        otaSessions.values.firstOrNull { it.isRunning }

    /**
     * #1063: the session that was running, so its TERMINAL state can be shown.
     * [runningOta] goes null the instant an OTA fails, which is exactly when
     * the operator needs to read why.
     */
    fun lastOta(): com.tinkerbug.tinkerrocket.session.OtaSession? =
        otaSessions.values.firstOrNull {
            it.state.value !is com.tinkerbug.tinkerrocket.session.OtaSession.State.Idle
        }

    fun otaSessionFor(deviceId: String): com.tinkerbug.tinkerrocket.session.OtaSession =
        otaSessions.getOrPut(deviceId) {
            com.tinkerbug.tinkerrocket.session.OtaSession(
                scope = fleetScope,
                // Re-resolved on every poll, never captured: the session
                // object behind this id changes across the OTA reboot.
                sessionLookup = { fleet.devices.value[deviceId]?.session },
            )
        }

    /**
     * Whole-rocket update drivers (docs/plans/rocket-firmware-bundle.md), one
     * per device like [otaSessions], and built on the same device's
     * [com.tinkerbug.tinkerrocket.session.OtaSession] so its reboot reconnect
     * works unchanged. iOS: `BLEFleet.rocketUpdateSession(for:)`.
     */
    private val rocketUpdateSessions =
        mutableMapOf<String, com.tinkerbug.tinkerrocket.session.RocketUpdateSession>()

    fun rocketUpdateSessionFor(deviceId: String): com.tinkerbug.tinkerrocket.session.RocketUpdateSession =
        rocketUpdateSessions.getOrPut(deviceId) {
            com.tinkerbug.tinkerrocket.session.RocketUpdateSession(
                scope = fleetScope,
                ota = otaSessionFor(deviceId),
                store = rocketUpdates,
                sessionLookup = { fleet.devices.value[deviceId]?.session },
            ).also {
                // On the fleet scope, where the run ends: the syncer sends
                // what the hold kept back (iOS onRocketUpdateFinished).
                it.onFinished = { syncer.refresh() }
            }
        }

    /**
     * A whole-rocket update is running on [deviceId]. The out computer's
     * restart unmounts the device's screens; this brings the firmware screen
     * back when the device does.
     */
    fun rocketUpdateRunning(deviceId: String): Boolean =
        rocketUpdateSessions[deviceId]?.isRunning == true

    // MapLibre keeps its own on-disk HTTP/tile cache (mbgl-offline.db) and
    // its native Cache-Control parser ignores no-store — left enabled it
    // would persist Google satellite tiles (forbidden by provider terms)
    // and shadow the proxy's cache semantics.  ALL intended caching lives
    // in OfflineTileCache, so kill the ambient cache: purge anything ever
    // stored, then cap it at zero.
    init {
        org.maplibre.android.MapLibre.getInstance(app)
        val offline = org.maplibre.android.offline.OfflineManager.getInstance(app)
        offline.clearAmbientCache(null)
        offline.setMaximumAmbientCacheSize(0, null)
    }

    // Offline maps: flat-file cache in noBackupFilesDir (never OS-purged,
    // never backed up — field data must survive storage pressure) + the
    // localhost read-through proxy MapLibre's raster sources fetch from.
    val tileCache = com.tinkerbug.tinkerrocket.maps.OfflineTileCache(
        File(app.noBackupFilesDir, "OfflineTiles"),
    )
    // Google satellite (Map Tiles API) is the online-only extra basemap:
    // keyed builds offer it in the picker; keyless forks never construct
    // the upstream and the picker skips it.  The proxy never lets these
    // tiles near the offline cache (provider terms) — offline stays USGS.
    val googleMapsAvailable: Boolean =
        com.tinkerbug.tinkerrocket.BuildConfig.TR_MAPS_API_KEY.isNotEmpty()
    val tileProxy = com.tinkerbug.tinkerrocket.maps.TileProxyServer(
        tileCache,
        googleUpstream = if (googleMapsAvailable) {
            com.tinkerbug.tinkerrocket.maps.GoogleTileUpstream(
                apiKey = com.tinkerbug.tinkerrocket.BuildConfig.TR_MAPS_API_KEY,
                // App-attestation for the Android-restricted key: computed
                // from whatever cert actually signed THIS apk, so debug and
                // release builds each present their own fingerprint (both
                // are enrolled in the key's console restriction).
                appPackage = app.packageName,
                appCertSha1 = signingCertSha1(app),
            )
        } else {
            null
        },
    ).apply { start() }
    // Saved-region manifest lives beside the tile tree (iOS: App Support root).
    val regionStore = com.tinkerbug.tinkerrocket.maps.OfflineRegionStore(app.noBackupFilesDir, tileCache)

    /**
     * SHA-1 of this APK's signing certificate, uppercase hex without
     * separators — the X-Android-Cert format Google validates against the
     * Maps key's "Android apps" restriction.
     */
    private fun signingCertSha1(app: Application): String? = runCatching {
        @Suppress("DEPRECATION")
        val info = app.packageManager.getPackageInfo(
            app.packageName,
            android.content.pm.PackageManager.GET_SIGNING_CERTIFICATES,
        )
        val signer = info.signingInfo?.apkContentsSigners?.firstOrNull()
            ?: return@runCatching null
        java.security.MessageDigest.getInstance("SHA-1")
            .digest(signer.toByteArray())
            .joinToString("") { String.format(Locale.ROOT, "%02X", it) }
    }.getOrNull()

    /**
     * What a test of the app itself connects over in place of Bluetooth.  Asked
     * at each connect, as the container is there before a test's first line.
     */
    internal var testTransports: TransportFactory? = null

    private val scanner = AndroidBleScanner(app)

    /** The owner codes on this phone, and what the app does with them on its connections. */
    val fleetOwner = FleetOwner(
        fleetScope, OwnerCodeStore(PrefsOwnerCodes(app)), knownDevices, scanner, fleet = { fleet },
    )

    val fleet: FleetManager<DeviceSession> = run {
        lateinit var fleetRef: FleetManager<DeviceSession>
        val sessionFactory = object : FleetSessionFactory<DeviceSession> {
            override fun create(
                deviceId: String,
                advertisedName: String,
                generation: Int,
                transport: BleTransport,
                initialDeviceType: BleDeviceType,
                seedFocusRocket: Int?,
            ): DeviceSession {
                val session = DeviceSession(
                    scope = fleetScope,
                    transport = transport,
                    connectedDeviceName = advertisedName,
                    initialDeviceType = initialDeviceType,   // #1041: the fleet's seed
                    knownDevices = knownDevices,
                    onAutoFocus = { rid -> fleetRef.noteAutoFocus(deviceId, rid) },
                    onUserFocus = { rid -> fleetRef.recordFocus(deviceId, rid) },   // #1040
                    onIdentity = { msg, pusher -> fleetRef.onIdentityReadback(deviceId, msg, pusher) },   // #1041
                    onRocketFix = { t, key ->
                        landingLog.noteFrame(t, key)
                        val link = fleetRef.devices.value[deviceId]?.session
                        fleetRef.noteRocketFrame(   // #1676 flown latch, the Flight card + #140 fix
                            t, key,
                            padGapMs = { link?.padGapMs(key.rocketId) ?: 0 },
                            recovery = {
                                link?.let {
                                    profileStore.recoveryOf(it, key.rocketId, knownDevices, System.currentTimeMillis())
                                }
                            },
                        ).also { alerts.noteFrame(t, key) }
                    },
                    fixLookup = fleetRef::lastValidRocketFix,
                    hiddenRockets = { fleetRef.hiddenRocketKeys.value },
                    isFlown = fleetRef::isFlown,   // #1676: the heal spares a flown rocket
                    ionosphere = ionosphere,   // command 84 on each rocket link
                    leftOpenSettings = leftOpenSettings,
                    deviceId = deviceId,
                    ownerEvents = fleetOwner,
                )
                seedFocusRocket?.let { session.seedFocusRocket(it) }
                session.start()
                return session
            }

            // #838 item 6: this was `= Unit`, so every dropped connection
            // leaked its DeviceSession, its transport (and BluetoothGatt) and
            // its live events collector onto the app-lifetime fleetScope.
            override fun close(session: DeviceSession) = session.close()

            override fun drop(session: DeviceSession, nowMs: Long) = session.drop(nowMs)
            override fun isPoweringOff(session: DeviceSession) = session.isPoweringOff
            override fun comesBackFromPowerOff(session: DeviceSession) = session.comesBackFromPowerOff
            override fun awaitPowerOff(session: DeviceSession) = session.awaitPowerOff()
            override fun proofFailed(session: DeviceSession) = fleetOwner.proofFailed(session)
        }
        fleetRef = FleetManager(
            scope = fleetScope,
            scanner = scanner,
            transportFactory = object : TransportFactory {
                private val bluetooth = AndroidTransportFactory(app)
                override fun create(deviceId: String, autoConnect: Boolean) =
                    (testTransports ?: bluetooth).create(deviceId, autoConnect)
            },
            sessionFactory = sessionFactory,
            knownDevices = knownDevices,
            // The reboot a firmware update of the board's own computer causes,
            // while the update still waits for it: the fleet reconnects then.
            // What else it does by itself after a drop is LinkLoss's.
            rebootReconnectExpected = { id -> otaSessions[id]?.awaitsRebootReconnect == true },
            // A rocket that flies out of Bluetooth range stays on screen,
            // through the base station that hears it.
            takeOver = { dropped -> baseStationTakingOver(dropped) },
            onScreen = { pageDeviceId() },
            hasRow = { hasLostRow(it) },
            onSighting = { fleetOwner.onSighting(it.deviceId, it.owner) },
            onVoiceLinkDropped = {
                // Another base station speaks from here on, of another flight.
                // With none, the flight's own state stays: the callouts go on
                // where they were once the link is back.
                if (fleetRef.voiceDevice() != null) announcer.reset()
            },
        )
        fleetRef
    }

    /**
     * Bind voice, the settings sync and the landing predictor to [f]'s current
     * state.  Idempotent: `syncer.attach` and the predictor's attach
     * early-return for the same session, and the announcer assignment is
     * last-write-wins over a stable set.
     *
     * MUST be called on [fleetScope] (single-writer contract).
     */
    fun routeDeviceBindings(f: FleetManager<DeviceSession>) {
        val devices = f.devices.value

        // The settings sync: the active device, or a flight computer beside it.
        val session = ActiveRocketSyncer.choose(
            flightComputers = devices.values.filterNot { it.isBaseStation }.map { it.session },
            active = f.activeDeviceId.value?.let { devices[it] }?.session,
            attached = syncer.attachedTo.value,
        )
        if (session != null) syncer.attach(session, profileStore) else syncer.detach()

        // #1939: the landing predictor follows the same active device — the
        // one the Map tab draws — whether or not the tab is showing.
        landingPredictor.followActiveDevice(f, profileStore)

        // Voice follows the foreground base station, never a real flight on a
        // direct rocket link: that link leaves range at launch (see
        // FleetManager.voiceDevice). With no base station the direct rocket
        // holds the announcer for its simulated flights.
        val voice = f.voiceDevice()?.session ?: session
        for (d in devices.values) {
            if (d.session !== voice) d.session.telemetryAnnouncer = null
        }
        voice?.telemetryAnnouncer = announcer
    }

    init {
        // Saved landings: the predictor's casts, keyed by the rocket the frame
        // names, and the name a link gives it (both on the fleet thread).
        landingPredictor.onPrediction = { p, frame, session ->
            if (session != null) {
                com.tinkerbug.tinkerrocket.session.LandingLog.keyFor(session, frame)
                    ?.let { landingLog.notePrediction(p, frame, it) }
            }
        }
        landingLog.nameFor = { key -> fleet.givenNameOf(key) }
    }

    init {
        // #829: the foreground service's lifetime belongs here, at process
        // scope — not in the composition. It used to be started by a Compose
        // LaunchedEffect, which cannot restart it after a mid-flight drop:
        // while the activity is stopped the Recomposer's frame clock is
        // paused, and by the time it resumes the reconnect ladder has already
        // refilled the device map, so the effect's key reads unchanged and
        // never re-runs. The service stayed dead for the rest of the session.
        //
        // linkActive stays true across a drop-and-reconnect, so this only
        // fires on the transitions that matter, and the service stops itself
        // when it goes false.
        fleetScope.launch {
            fleet.linkActive.collect { active ->
                if (active) FleetService.start(app)
            }
        }
        // A lost link is the lack of frames: look without waiting for one.  Once
        // more after the last link dropped: the rules must see that the base
        // station went away, or the silence until it is back counts as the
        // rocket's.
        fleetScope.launch {
            fleet.linkActive.collectLatest { active ->
                do {
                    delay(com.tinkerbug.tinkerrocket.session.FleetAlerts.PERIOD_MS)
                    alerts.look()
                } while (active)
            }
        }

        // The voice and settings-sync bindings belong here for exactly the same
        // reason, and #829 left both of them behind in the composition — the
        // voice one directly below the comment explaining why the pattern does
        // not work. iOS #989 is the same bug and the same fix; this is its
        // Android half.
        //
        // What goes wrong when this is a LaunchedEffect: a reconnect builds a
        // NEW DeviceSession whose telemetryAnnouncer starts null, so callouts
        // stop and the syncer holds a dead session. If the drop happens while
        // the operator is in another app — filming the launch, which is when
        // the link drops — nothing re-binds, and nothing re-binds on resume
        // either, because the ladder has refilled the map and the key reads
        // unchanged. Silent for the rest of the flight.
        //
        // Keying on `devices` alone is enough here, unlike iOS: a disconnect
        // empties the map, and an identity readback that resolves a device's
        // role REPLACES its entry (FleetManager.onIdentityReadback copies the
        // record — wired through the session's onIdentity hook since #1041;
        // before that nothing called it and the role stayed frozen at the
        // connect-time guess), so both edges emit. activeDeviceId is combined in for the syncer, which
        // goes to the active device first.
        fleetScope.launch {
            // #1098: also re-route when the foreground base station changes,
            // as iOS does (it merges $devices and $foregroundBSID). Dormant
            // today — nothing calls FleetManager.setForegroundBS yet, so
            // foregroundBSID is permanently null and foregroundBaseStation()
            // degenerates to a function of `devices` — but wiring it now, while
            // the reasoning is fresh, keeps voice from silently following the
            // wrong base station the moment the pair switcher lands.
            combine(fleet.devices, fleet.activeDeviceId, fleet.foregroundBSID) { _, _, _ -> Unit }
                .collect { routeDeviceBindings(fleet) }
        }

        // #1600 phase 5: every start with a signal brings the ionosphere up to
        // date, so a field without one still has a recent set.  A no-op once
        // the held set is today's; it never blocks.
        ionosphere.refreshIfStale()
        // ...and again each time the phone comes back online, so a start or a
        // connection without signal does not leave yesterday's set held.
        fleetScope.launch {
            networkOnline(app).collect { online -> if (online) ionosphere.refreshIfStale() }
        }
    }
}

/**
 * #150 network identity, prefs-backed with reactive reads.  The ID is
 * always derived from the name via [NetworkIdentity.networkIdForName] —
 * never stored independently, so the pair can't drift.
 */
class AppNetworkStore(app: Application) {
    private val prefs = app.getSharedPreferences("network_identity", Context.MODE_PRIVATE)

    private val _name = kotlinx.coroutines.flow.MutableStateFlow(prefs.getString("networkName", "") ?: "")
    val name: kotlinx.coroutines.flow.StateFlow<String> = _name

    private val _id = kotlinx.coroutines.flow.MutableStateFlow(prefs.getInt("networkID", 0))
    val id: kotlinx.coroutines.flow.StateFlow<Int> = _id

    /**
     * #1057: has the operator ever chosen a network name? A stored non-empty
     * name IS the completed onboarding — one fact, one source. (iOS keeps a
     * separate `hasOnboarded` flag because its name lives in @AppStorage with
     * no other writer; here Device Manager can set the name too, and that
     * counts as onboarded just the same.)
     */
    private val _onboarded = kotlinx.coroutines.flow.MutableStateFlow(_name.value.isNotEmpty())
    val onboarded: kotlinx.coroutines.flow.StateFlow<Boolean> = _onboarded

    /** First launch: the ID comes from the name (iOS onboarding, the same hash). */
    fun setNetwork(name: String) =
        setNetwork(name, com.tinkerbug.tinkerrocket.session.NetworkIdentity.networkIdForName(name))

    /**
     * The Network page: the name and the ID are changed apart
     * ([com.tinkerbug.tinkerrocket.session.AppNetwork]), so a rename keeps
     * the ID and the ID is whatever was typed or picked.
     */
    fun setNetwork(name: String, id: Int) {
        _name.value = name
        _id.value = id
        prefs.edit().putString("networkName", name).putInt("networkID", id).apply()
        _onboarded.value = name.isNotEmpty()
    }
}

/**
 * The active rocket's id, and what the builds before 2026-12-22 left: their
 * active settings record, their board → rocket map and their rockets migration
 * flag (iOS: UserDefaults `activeRocketId`, `activeRocketProfileId`,
 * `rocketOfBoard.v1`, `rocketsMigratedV2`).
 */
private class PrefsActiveProfileStorage(app: Application) : ActiveProfileStorage {
    private val prefs = app.getSharedPreferences("rocket_profiles", Context.MODE_PRIVATE)
    override fun loadActiveId(): String? = prefs.getString("active_rocket", null)
    override fun saveActiveId(id: String?) {
        prefs.edit().putString("active_rocket", id).apply()
    }
    override fun loadOlderActiveId(): String? = prefs.getString("active_id", null)
    override fun loadRocketOfBoardJson(): String? = prefs.getString("rocket_of_board", null)
    override fun loadRocketsMigrated(): Boolean = prefs.getBoolean("rockets_migrated_v2", false)
    override fun saveRocketsMigrated(done: Boolean) {
        // commit, not apply: the migration has already written its files,
        // and a flag lost to a kill would only re-run it (idempotent), but
        // there is no reason to leave the window open.
        prefs.edit().putBoolean("rockets_migrated_v2", done).commit()
    }
}

/** KnownDeviceStore persistence on SharedPreferences — same JSON schema as iOS. */
private class PrefsKnownStorage(app: Application) : KnownDeviceStorage {
    private val prefs = app.getSharedPreferences("known_devices", Context.MODE_PRIVATE)
    override fun loadDevicesJson(): String? = prefs.getString("devices_json", null)
    override fun saveDevicesJson(json: String) {
        prefs.edit().putString("devices_json", json).apply()
    }
    override fun loadLegacyKnownIds(): List<String>? = null
    override fun removeLegacyKnownIds() = Unit
}

/**
 * The owner codes, in the app's own storage: Android copies it to the user's
 * next phone with the rest of the app (iOS: the Keychain, synced by iCloud).
 */
private class PrefsOwnerCodes(app: Application) : OwnerCodeStorage {
    private val prefs = app.getSharedPreferences("owner_codes", Context.MODE_PRIVATE)
    override fun loadCodes(): String? = prefs.getString("codes", null)

    // commit: a board is given a code only when this phone has it for certain.
    override fun saveCodes(json: String): Boolean = prefs.edit().putString("codes", json).commit()
    override fun loadBoards(): String? = prefs.getString("boards", null)
    override fun saveBoards(json: String) {
        prefs.edit().putString("boards", json).apply()
    }
}

/**
 * App-wide display-unit setting (iOS #160 twin).  Same key ("unitSystem") and
 * raw values ("metric"/"imperial") as the iOS @AppStorage, so the parity
 * ledger's key inventory stays one list.  StateFlow so Compose recomposes on
 * the spot — settings self-apply, never behind an Apply button (#144).
 */
class UnitStore(app: Application) {
    private val prefs = app.getSharedPreferences("display_units", Context.MODE_PRIVATE)

    private val _system = kotlinx.coroutines.flow.MutableStateFlow(
        // Feet until the user picks metric (iOS UnitSystem.current does the same).
        when (prefs.getString("unitSystem", "imperial")) {
            "metric" -> com.tinkerbug.tinkerrocket.session.UnitSystem.METRIC
            else -> com.tinkerbug.tinkerrocket.session.UnitSystem.IMPERIAL
        },
    )
    val system: kotlinx.coroutines.flow.StateFlow<com.tinkerbug.tinkerrocket.session.UnitSystem> =
        _system

    fun set(value: com.tinkerbug.tinkerrocket.session.UnitSystem) {
        _system.value = value
        prefs.edit().putString(
            "unitSystem",
            if (value == com.tinkerbug.tinkerrocket.session.UnitSystem.IMPERIAL) {
                "imperial"
            } else {
                "metric"
            },
        ).apply()
    }
}

class TinkerRocketApp : Application() {
    lateinit var container: AppContainer
        private set

    override fun onCreate() {
        super.onCreate()
        container = AppContainer(this)
        // #2210: the flight files written for shares of more than a day ago.
        container.fleetScope.launch(Dispatchers.IO) { FlightCache.removeOldShares(this@TinkerRocketApp) }
    }
}
