package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.ConfigIdentityMsg
import com.tinkerbug.tinkerrocket.protocol.OwnerBroadcast
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.CoroutineStart
import kotlinx.coroutines.Job
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.TimeoutCancellationException
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.filterIsInstance
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import kotlinx.coroutines.withTimeout
import kotlinx.coroutines.withTimeoutOrNull
import kotlin.math.min

/**
 * Multi-device fleet manager — scanning policy, connect/reconnect
 * choreography, identity precedence, and the fleet-scoped survivors that must
 * outlive any single connection.  Semantics-exact port of iOS `BLEFleet.swift`
 * (the CBCentralManager owner), with the CoreBluetooth-specific parts replaced
 * by their Android analogs per android-port plan §3.
 *
 * ## Concurrency model (single-writer)
 * ALL state mutation happens on [scope]'s dispatcher.  Public mutating
 * functions must be called from that dispatcher (in production the fleet's
 * single confined dispatcher; in tests the `runTest` scheduler).  Timed
 * behavior (scan timeout, reconnect backoff) runs as coroutines on [scope]
 * using `delay`, so `kotlinx-coroutines-test` virtual time drives it.  State
 * is exposed as [StateFlow]s, safe to read from anywhere.
 *
 * ## Dropped iOS-isms (documented, no port)
 *  - **#173 strong-ref bookkeeping** (`connectingPeripherals`): CoreBluetooth
 *    retains `CBPeripheral`s weakly, so iOS must hold its own strong reference
 *    from `connect()` until the connection resolves or CB cancels with "API
 *    MISUSE: … unused peripheral".  On Android the `BluetoothGatt` object is
 *    owned by the `RealBleTransport` implementation and this manager holds the
 *    [BleTransport] strongly in the device record / connect job — there is
 *    nothing weakly-referenced to protect.  No analog needed.
 *  - **#571 `willRestoreState` / CB state restoration**: iOS-only.  Android
 *    has no OS-level BLE state restoration for a relaunched process; the
 *    foreground service keeps the process (and its links) alive.  A cold
 *    start resumes nothing: the #633 resume was removed with the owner's
 *    no-auto-reconnect rule (see [handleDisconnect]).
 *  - **CBCentralManager power-state gating** ("Bluetooth not ready" /
 *    "poweredOff" statuses): adapter state is owned by the platform
 *    [BleScanner]/[TransportFactory] implementations.
 *  - **Idle-timer (screen sleep) toggling**: UI-layer concern on Android
 *    (window flag), not session-layer.
 */
public class FleetManager<S : Any>(
    private val scope: CoroutineScope,
    private val scanner: BleScanner,
    private val transportFactory: TransportFactory,
    private val sessionFactory: FleetSessionFactory<S>,
    /**
     * Registry of every device ever provisioned/seen, keyed by hardware
     * unitID.  Lives on the fleet (not a view) because identity readbacks
     * fold into it for every connected device (iOS parity).
     */
    public val knownDevices: KnownDeviceStore,
    /** Injected clock (no wall-clock reads in the session layer). */
    private val nowMillis: () -> Long = System::currentTimeMillis,
    /**
     * Whether a firmware update is waiting for the board [deviceId] to come
     * back from the reboot the update caused ([OtaSession.awaitsRebootReconnect]):
     * the one drop the fleet reconnects after on its own. Asked at the drop
     * and again before every attempt, so the reconnect stops once the update
     * ends. The fleet does not own the OTA sessions (the app container does),
     * hence a predicate; the default says no, so nothing ever reconnects.
     */
    private val rebootReconnectExpected: (deviceId: String) -> Boolean = { false },
    /**
     * Which device is on screen after the one that was has dropped; null: the
     * next connected one. The base station that still hears its rocket, for the
     * dashboard to stay on it ([baseStationTakingOver]). Asked with the dropped
     * one already out of [devices].
     */
    private val takeOver: FleetManager<S>.(dropped: FleetDevice<S>) -> String? = { null },
    /** The board whose values the dashboard shows. */
    private val onScreen: FleetManager<S>.() -> String? = { heldId.value ?: activeDeviceId.value },
    /** Whether a dropped rocket has its row: no base station has heard it since. */
    private val hasRow: FleetManager<S>.(LostLink<S>) -> Boolean = { true },
    /** The base station that speaks dropped by itself.  Nothing is said of it
     *  (owner, 2026-12-29: a Bluetooth link is never called out). */
    private val onVoiceLinkDropped: () -> Unit = {},
    /** Every sighting of a scan, for the owner's part of it ([FleetOwner.onSighting]). */
    private val onSighting: (BleAdvertisement) -> Unit = {},
) {

    // ------------------------------------------------------------- published

    private val _isScanning = MutableStateFlow(false)
    public val isScanning: StateFlow<Boolean> = _isScanning.asStateFlow()

    /**
     * #394: true only when the user explicitly asked to add a device (the
     * "Add" button); false for any other scan.  The dashboard's "Add Device"
     * sheet gates on this so a background scan doesn't pop an unsolicited
     * modal.
     */
    private val _userInitiatedScan = MutableStateFlow(false)
    public val userInitiatedScan: StateFlow<Boolean> = _userInitiatedScan.asStateFlow()

    private val _statusMessage = MutableStateFlow(NOTHING_YET)
    public val statusMessage: StateFlow<String> = _statusMessage.asStateFlow()

    /** What the last scan that failed left there. */
    private var scanFailure: String? = null

    private val _discoveredDevices = MutableStateFlow<List<DiscoveredDevice>>(emptyList())
    public val discoveredDevices: StateFlow<List<DiscoveredDevice>> = _discoveredDevices.asStateFlow()

    /**
     * Currently connected devices, keyed by [FleetDevice.deviceId], in
     * connection order (insertion-ordered map — "first connected" semantics
     * mirror the iOS array).  A NEW session object (and a bumped
     * [FleetDevice.generation]) appears on every (re)connection; anything
     * that must survive reconnects lives on this fleet instead
     * ([lastValidRocketFixes], [bsFocus], [hiddenRocketKeys]).
     */
    private val _devices = MutableStateFlow<Map<String, FleetDevice<S>>>(linkedMapOf())
    public val devices: StateFlow<Map<String, FleetDevice<S>>> = _devices.asStateFlow()

    /**
     * #1088: true while any reconnect is running — drives the Stop control.
     * Since the owner's no-auto-reconnect rule that is only ever the reboot
     * reconnect of a firmware update ([launchReconnectLadder]).
     */
    private val _reconnecting = MutableStateFlow(false)
    public val isReconnecting: StateFlow<Boolean> = _reconnecting.asStateFlow()

    private val _linkActive = MutableStateFlow(false)

    /**
     * True while the app still INTENDS to hold a link: a device is connected,
     * or a firmware update's reboot reconnect is still trying to get one back.
     *
     * #829: the foreground service keys off this rather than [devices].
     * [handleDisconnect] removes the device from [devices] BEFORE the
     * reconnect starts, so during an update's reboot the fleet looks empty
     * while the update still needs the process alive to see the board return.
     *
     * A board that dropped counts while the app looks for it ([lookFor]),
     * without a gap at the drop; one that just stays down does not.
     */
    public val linkActive: StateFlow<Boolean> = _linkActive.asStateFlow()

    /**
     * Recompute [linkActive] after any change to [_devices] or [reconnectJobs].
     *
     * A completed or cancelled Job reports `isActive == false`, so stale
     * entries left in [reconnectJobs] are inert here and need no bookkeeping
     * of their own — which keeps this correct without a
     * remove-the-right-generation dance against a ladder that was just
     * superseded.
     */
    private fun refreshLinkActive() {
        val laddering = reconnectJobs.values.any { it.isActive }
        _linkActive.value = _devices.value.isNotEmpty() || laddering || lookJobs.values.any { it.isActive }
        _reconnecting.value = laddering   // #1088
    }

    /** Which connected device the dashboard is showing ([FleetDashboard.shown]). */
    private val _activeDeviceId = MutableStateFlow<String?>(null)
    public val activeDeviceId: StateFlow<String?> = _activeDeviceId.asStateFlow()

    /**
     * The boards whose link dropped by itself, the last one last.  They are not
     * among [devices]: nothing is sent to them, and voice and the settings sync
     * leave them alone.
     */
    private val _lostLinks = MutableStateFlow<List<LostLink<S>>>(emptyList())
    public val lostLinks: StateFlow<List<LostLink<S>>> = _lostLinks.asStateFlow()

    /**
     * The one of them that still has the dashboard, instead of a connected
     * board: it was on screen when it dropped, and gets the screen back.
     */
    private val _heldId = MutableStateFlow<String?>(null)
    public val heldId: StateFlow<String?> = _heldId.asStateFlow()

    /**
     * Latest usable rocket GPS fix per rocket (#140).  Lives on the fleet
     * because the per-connection session is destroyed+recreated on every
     * BLE disconnect/reconnect — without an outer cache the map would blank
     * every time the phone briefly loses the base station.  In-memory only.
     * Keyed by (networkID, rocketID) — rocket IDs are only unique per network
     * (#390).  The key uses the LIVE networkID at record time, so a fix
     * recorded before the identity readback populates networkID can land
     * under nid 0 and be superseded once the real nid is known — harmless.
     */
    private val _lastValidRocketFixes =
        MutableStateFlow<Map<RocketKey, LastValidRocketFix>>(emptyMap())
    public val lastValidRocketFixes: StateFlow<Map<RocketKey, LastValidRocketFix>> =
        _lastValidRocketFixes.asStateFlow()

    /**
     * #1676: rockets seen flying this app session (iOS `BLEFleet.flownRockets`):
     * a live frame said INFLIGHT or LANDED, or carried the launch flag; a
     * simulated flight does not count. On the fleet, not the session or its
     * relayed roster, because both are rebuilt on every reconnect, and a
     * reconnect is what happens during a recovery walk. The base station's
     * focus heal leaves a pinned rocket in this set alone
     * ([DeviceSession]'s `isFlown`), so the rocket that flew keeps the screen,
     * lost with its last fix, when it goes quiet on the ground. In memory
     * only.
     */
    private val _flownRockets = MutableStateFlow<Set<RocketKey>>(emptySet())
    public val flownRockets: StateFlow<Set<RocketKey>> = _flownRockets.asStateFlow()

    /**
     * #390: roster rockets the user chose to hide from the dashboard.
     * Hiding is a pure view filter — it never changes radios or command
     * routing.
     */
    private val _hiddenRocketKeys = MutableStateFlow<Set<RocketKey>>(emptySet())
    public val hiddenRocketKeys: StateFlow<Set<RocketKey>> = _hiddenRocketKeys.asStateFlow()

    /**
     * #390: which base station's "pair" the dashboard foregrounds.
     * null = auto (the first connected BS).  Only set explicitly by the user
     * via the pair switcher; survives that BS disconnecting (fallback is
     * computed, the pick is kept).
     */
    private val _foregroundBSID = MutableStateFlow<String?>(null)
    public val foregroundBSID: StateFlow<String?> = _foregroundBSID.asStateFlow()

    /**
     * #390: per-base-station radio focus (rocketID), keyed by [deviceId] so
     * it survives session recreation on reconnect.  Auto-latched to the first
     * rocket a BS hears ([noteAutoFocus]); moved by every switch the session
     * makes on its own — the operator's tap and the #1052 heal — through
     * [recordFocus] (#1040), or by [setFocus] from fleet-level callers.  Pushed
     * to the BS via cmd 45 (RAM-only on the BS, so it is re-pushed on every
     * (re)connect — which is exactly why this map must never be stale).
     */
    private val _bsFocus = MutableStateFlow<Map<String, Int>>(emptyMap())
    public val bsFocus: StateFlow<Map<String, Int>> = _bsFocus.asStateFlow()

    // --------------------------------------------------------------- private

    /** Per-device monotonic connection-generation counter.  Replaces iOS
     *  object identity (a fresh BLEDevice per connect): same id + higher
     *  generation = "same physical device, new connection". */
    private val generations = mutableMapOf<String, Int>()

    /** Devices whose next Disconnected event is user-requested.  Since no
     *  drop reconnects, this now picks the status line ("Disconnected" vs
     *  "Disconnected from <name>"), the scan-list clear, and keeps a user
     *  disconnect out of the reboot reconnect.  Per-device — see
     *  docs/android-parity-ledger.md (a global flag drops the 2nd device of a
     *  disconnectAll). */
    private val pendingUserDisconnects = mutableSetOf<String>()

    private var scanJob: Job? = null
    private var scanEpoch: Int = 0
    private val reconnectJobs = mutableMapOf<String, Job>()
    private val connectJobs = mutableMapOf<String, Job>()

    /** What looks for a dropped board ([lookFor]).  [connect] ends one from the caller's thread. */
    private val lookJobs = java.util.concurrent.ConcurrentHashMap<String, Job>()

    /** When each base station dropped lately ([LinkLoss.looksForMs]). */
    private val baseStationDrops = mutableMapOf<String, List<Long>>()

    public companion object {
        public const val SCAN_TIMEOUT_MS: Long = 15_000

        /** Before the next attempt of [lookFor]: a failure can come at once. */
        public const val LOOK_AGAIN_MS: Long = 1_000

        /** [statusMessage] while there is nothing to say of a scan or a connection. */
        private const val NOTHING_YET = "Not connected"

        /** Attempts of a firmware update's reboot reconnect. */
        public const val MAX_RECONNECT_ATTEMPTS: Int = 8

        /**
         * Backoff before reconnect attempt `n` (1-based): `min(8, 2^(n-1))` s
         * (#291 capped — 2^(n-1) blows up fast once the cap is raised).
         * Sequence: 1, 2, 4, 8, 8, 8, 8, 8 s.
         */
        public fun reconnectBackoffMs(attempt: Int): Long =
            min(8L, 1L shl (attempt - 1)) * 1000L

        /**
         * #1676: does this frame show the rocket flying? A live frame (a
         * base station's re-push of a cached frame proves nothing new) in
         * INFLIGHT or LANDED, or with the launch flag, and not a simulated
         * flight. iOS `noteFlightProgress`'s rule.
         */
        public fun countsAsFlown(t: TelemetryData): Boolean {
            if (t.dataStatus != TelemetryData.DataStatus.LIVE || t.simActive) return false
            return t.state == "INFLIGHT" || t.state == "LANDED" || t.launchFlag
        }
    }

    // -------------------------------------------------------------- scanning

    /**
     * Start (or restart) a scan.  The scan filter is the TinkerRocket
     * SERVICE UUID and nothing else (#547) — see the [BleScanner] contract.
     * No name filter is applied to results either: anything the scanner
     * delivers IS a TinkerRocket board.  The old belt-and-suspenders
     * TR-* / Tinker name guard silently dropped every device renamed through
     * My Devices — the firmware advertises the raw user-set unit name; only
     * factory defaults carry the TR-R-/TR-B- prefix.
     *
     * Times out after [SCAN_TIMEOUT_MS] (15 s, iOS parity), with the same
     * end-of-scan status messages.
     *
     * @param userInitiated #394 — true ONLY for the explicit "Add Device"
     *   action; background scans pass false so UI gated on
     *   [userInitiatedScan] doesn't pop.
     */
    public fun scan(userInitiated: Boolean = false) {
        _discoveredDevices.value = emptyList()
        _statusMessage.value = "Scanning..."
        _isScanning.value = true
        _userInitiatedScan.value = userInitiated
        scanJob?.cancel()
        // Epoch-guarded timeout: an already-queued stale timeout resumption
        // (cancel() can't unqueue it) must not truncate the NEW scan.
        // Deliberate divergence from iOS, whose unguarded 15 s timer DOES
        // truncate a restarted scan — see the parity ledger (Phase 2 review).
        val epoch = ++scanEpoch
        scanJob = scope.launch {
            try {
                withTimeout(SCAN_TIMEOUT_MS) {
                    scanner.advertisements().collect { onAdvertisement(it) }
                }
            } catch (_: TimeoutCancellationException) {
                if (epoch == scanEpoch) onScanTimeout()
            } catch (e: CancellationException) {
                throw e          // structured cancellation is not a failure
            } catch (e: Exception) {
                // The scanner flow can fail rather than time out — most often
                // "Bluetooth is off" (#1413 made that message user-facing) when the adapter is
                // off, but any transport error lands here.  Left uncaught this
                // escapes the launch and the default handler KILLS THE PROCESS:
                // tapping Scan with Bluetooth off crashed the app outright
                // (Checkpoint A Group 1, bench 2026-07-29 — APP CRASH(EXCEPTION)).
                //
                // Report it and stop scanning instead; the adapter coming back
                // is a normal thing to recover from, not a fatal condition.
                if (epoch == scanEpoch) {
                    _isScanning.value = false
                    _userInitiatedScan.value = false
                    val why = e.message ?: "Scan failed"
                    scanFailure = why
                    _statusMessage.value = why
                }
            }
        }
    }

    /**
     * #1413: the adapter can be used.
     *
     * Android has no CoreBluetooth state callback, so the radio's comings and
     * goings never reached this class — a "Bluetooth is off" left behind by a
     * scan that ran while it was off stayed on the status line after it was
     * switched back on, reading as a current statement of fact. iOS clears it
     * in centralManagerDidUpdateState; the Android UI watches
     * ACTION_STATE_CHANGED and calls this.
     *
     * The front page calls it whenever it opens, too, so this only takes the
     * place of a stale complaint and of the line at the start: how a scan or a
     * connection is getting on, or how it ended, stays.
     */
    public fun onBluetoothAvailable() {
        val line = _statusMessage.value
        if (line == NOTHING_YET || line == scanFailure) _statusMessage.value = "Bluetooth ready"
    }

    public fun stopScanning() {
        scanEpoch++   // invalidate any queued timeout resumption
        scanJob?.cancel()
        scanJob = null
        // Stopped before it found anything: the line must not go on saying
        // that it scans.
        if (_isScanning.value && _discoveredDevices.value.isEmpty() && _devices.value.isEmpty()) {
            _statusMessage.value = NOTHING_YET
        }
        _isScanning.value = false
        _userInitiatedScan.value = false  // #394
    }

    private fun onScanTimeout() {
        // iOS parity: stopScanning + result status only when nothing is
        // connected (a live session's status must not be clobbered).
        _isScanning.value = false
        _userInitiatedScan.value = false
        scanJob = null
        if (_devices.value.isEmpty()) {
            _statusMessage.value =
                if (_discoveredDevices.value.isEmpty()) "No devices found" else "Scan complete"
        }
    }

    private fun onAdvertisement(adv: BleAdvertisement) {
        onSighting(adv)
        // #547: the name comes from the SCAN RECORD (advertisement/scan
        // response payload), NEVER a stack-cached device name — the Android
        // analog of preferring CBAdvertisementDataLocalNameKey over the
        // iOS-cached `peripheral.name` (stale/nil after a re-flash).  A
        // record with no local name displays as "Unknown"; it is still
        // listed (the service UUID already proved it's ours).
        val name = adv.advertisedName ?: "Unknown"
        val list = _discoveredDevices.value
        val idx = list.indexOfFirst { it.deviceId == adv.deviceId }
        _discoveredDevices.value = if (idx >= 0) {
            // #1088: a genuinely ADVERTISED name upgrades the row, as iOS has
            // done since BLEFleet.swift:607 — the "first-seen name sticks"
            // comment claimed parity it never had. The first record of a
            // freshly powered board often carries no local name (it does not
            // fit alongside the service UUID until the scan response arrives),
            // so the row stuck at "Unknown" for the whole scan and the type
            // hint stayed unresolved with it. A null name never overwrites,
            // so the row cannot flap back.
            list.toMutableList().also { cur ->
                val row = cur[idx]
                cur[idx] = if (adv.advertisedName != null && adv.advertisedName != row.name) {
                    row.copy(
                        name = adv.advertisedName,
                        knownType = knownDevices.deviceTypeForAdvertisedName(adv.advertisedName)
                            ?: row.knownType,
                        rssi = adv.rssi,
                        owner = adv.owner ?: row.owner,
                    )
                } else {
                    row.copy(rssi = adv.rssi, owner = adv.owner ?: row.owner)
                }
            }
        } else {
            list + DiscoveredDevice(
                deviceId = adv.deviceId,
                name = name,
                rssi = adv.rssi,
                // Renames happen through this app, so a renamed device's
                // advertised name matches its registry record — recover the
                // type the name prefix no longer carries (#547).
                knownType = knownDevices.deviceTypeForAdvertisedName(name),
                owner = adv.owner,
            )
        }
        val n = _discoveredDevices.value.size
        _statusMessage.value = "Found $n device${if (n == 1) "" else "s"}"
    }

    // ------------------------------------------------------------ connection

    /**
     * Connect to a discovered device.  Uses the scan-time [DiscoveredDevice]
     * identity when available (name + registry type hint); falls back to
     * [otherwiseNamed], or "Unknown", for a caller-supplied id that is not in the list.
     */
    public fun connect(deviceId: String, otherwiseNamed: String? = null): Job {
        stopScanning()
        val discovered = _discoveredDevices.value.firstOrNull { it.deviceId == deviceId }
        val name = discovered?.name ?: otherwiseNamed ?: "Unknown"
        _statusMessage.value = "Connecting to $name..."
        connectJobs[deviceId]?.cancel()
        // A user-driven connect supersedes any in-flight reboot reconnect —
        // two concurrent tryConnects for one device would race adoption
        // (Phase 2 review).
        reconnectJobs.remove(deviceId)?.cancel()
        stopLooking(deviceId)
        refreshLinkActive()
        // A failed connect is the user's to retry: no ladder follows it.
        return scope.launch {
            if (!tryConnect(deviceId, name)) {
                _statusMessage.value = "Connection failed"
            }
        }.also { connectJobs[deviceId] = it }
    }

    /**
     * User-initiated disconnect of one device.  Marks THIS device's next
     * Disconnected event as the user's (per-device — see
     * docs/android-parity-ledger.md, iOS global-flag divergence).
     */
    public fun disconnect(deviceId: String) {
        // It may have dropped by itself while the flier was asked.
        val dev = _devices.value[deviceId] ?: return forget(deviceId)
        pendingUserDisconnects.add(deviceId)
        dev.transport.disconnect()
    }

    /**
     * #1088: give up on a reconnect the operator no longer wants (since the
     * no-auto-reconnect rule, only a firmware update's reboot reconnect).
     * [disconnect] cannot do it — it needs the device in [devices], and
     * `_devices` is empty for a reconnect's whole run.
     */
    public fun cancelReconnect(deviceId: String) {
        val job = reconnectJobs.remove(deviceId) ?: return
        job.cancel()
        pendingUserDisconnects.remove(deviceId)
        _statusMessage.value = "Reconnect cancelled"
        refreshLinkActive()
    }

    /** Cancel every running reconnect (the scanner's Stop control). */
    public fun cancelAllReconnects() {
        if (reconnectJobs.none { it.value.isActive }) return
        reconnectJobs.values.forEach { it.cancel() }
        reconnectJobs.clear()
        _statusMessage.value = "Reconnect cancelled"
        refreshLinkActive()
    }

    // ── Boards whose link dropped ────────────────────────────────────────

    /**
     * Reconnect was tapped: look for the board until it connects or the flier
     * stops it.
     */
    public fun lookFor(deviceId: String) {
        scope.launch { lookFor(deviceId, limitMs = null) }
    }

    /**
     * A direct attempt first, which is quick while the board is near, then the
     * kind that waits for it (`autoConnect = true`, with no timeout of its own).
     * The no-auto-reconnect rule had taken that kind out of the app; it is back
     * for the two exceptions of [LinkLoss] and for the Reconnect button.
     */
    private fun lookFor(deviceId: String, limitMs: Long?) {
        val link = _lostLinks.value.firstOrNull { it.deviceId == deviceId } ?: return
        lookJobs.remove(deviceId)?.cancel()
        setLooking(deviceId, true)
        val endsAtMs = limitMs?.let { nowMillis() + it }
        // A timer stands still while the phone sleeps: the clock decides, too.
        val inTime = { endsAtMs == null || nowMillis() < endsAtMs }
        val job = scope.launch {
            val look: suspend CoroutineScope.() -> Boolean = look@{
                var waits = false
                while (inTime()) {
                    if (tryConnect(deviceId, link.device.advertisedName, autoConnect = waits, stillWanted = inTime)) {
                        return@look true
                    }
                    waits = true
                    kotlinx.coroutines.delay(LOOK_AGAIN_MS)
                }
                false
            }
            val found = if (limitMs == null) look() else withTimeoutOrNull(limitMs, look) == true
            if (!found) setLooking(deviceId, false)
        }
        lookJobs[deviceId] = job
        // Counted from here on: at a drop this comes before [linkActive] is
        // worked out again, so the foreground service never sees a gap.
        job.invokeOnCompletion { refreshLinkActive() }
        refreshLinkActive()
    }

    public fun stopLooking(deviceId: String) {
        val job = lookJobs.remove(deviceId) ?: return
        job.cancel()
        setLooking(deviceId, false)
        refreshLinkActive()
    }

    private fun setLooking(deviceId: String, looking: Boolean): Unit = _lostLinks.update { links ->
        links.map { if (it.deviceId == deviceId) it.copy(isLooking = looking) else it }
    }

    private fun dropLost(deviceId: String): Unit =
        _lostLinks.update { links -> links.filterNot { it.deviceId == deviceId } }

    /** The flier is done with it: nothing looks for it or shows it any more. */
    public fun forget(deviceId: String) {
        stopLooking(deviceId)
        dropLost(deviceId)
        if (_heldId.value == deviceId) _heldId.value = null
    }

    public fun forgetLostLinks() {
        _lostLinks.value.forEach { forget(it.deviceId) }
    }

    /**
     * A dropped rocket that a base station took over, and nobody looks for: its
     * old values are not to come back when that base station goes too.
     */
    private fun forgetTakenOver() {
        _lostLinks.value.filter { !it.device.isBaseStation && !it.isLooking && !hasRow(it) }
            .forEach { forget(it.deviceId) }
    }

    /** The dropped board that has the page from now on; null: the connected ones have it. */
    public fun hold(deviceId: String?) {
        _heldId.value = deviceId?.takeIf { id -> _lostLinks.value.any { it.deviceId == id } }
    }

    /** The base station of the page: [foregroundBaseStation], or the one whose link dropped.  Only to show it. */
    public fun shownBaseStation(): FleetDevice<S>? {
        val lost = _lostLinks.value.filter { it.device.isBaseStation }
        return (lost.firstOrNull { it.deviceId == _heldId.value })?.device
            ?: foregroundBaseStation() ?: lost.lastOrNull()?.device
    }

    /** Disconnect all devices, and be done with those that dropped. */
    public fun disconnectAll() {
        forgetLostLinks()
        for (dev in _devices.value.values) {
            pendingUserDisconnects.add(dev.deviceId)
            dev.transport.disconnect()
        }
    }

    /**
     * Create a transport, connect it, and adopt the session on success.
     * Returns false on failure (the caller decides retry policy).
     *
     * A direct connect (`autoConnect = false`) but for [lookFor]: the background
     * kind is exactly what brings a dropped board back on its own.
     *
     * @param stillWanted asked once the link is up; false gives it back
     */
    private suspend fun tryConnect(
        deviceId: String, name: String, autoConnect: Boolean = false, stillWanted: () -> Boolean = { true },
    ): Boolean {
        val transport = transportFactory.create(deviceId, autoConnect)
        // Disconnect watcher: registered UNDISPATCHED *before* connect() so a
        // drop in the connect window can never be missed — transport.events
        // has NO replay guarantee (BleTransport contract; Phase 2 review).
        // The watcher is scoped to THIS transport: handleDisconnect ignores
        // ghosts (see there).  One event drives the full teardown
        // (iOS didDisconnectPeripheral).
        val watcher = scope.launch(start = CoroutineStart.UNDISPATCHED) {
            transport.events.filterIsInstance<TransportEvent.Disconnected>().first()
            handleDisconnect(deviceId, transport)
        }
        return try {
            transport.connect()
            if (stillWanted()) {
                adopt(deviceId, name, transport)
                true
            } else {
                watcher.cancel()
                transport.disconnect()
                false
            }
        } catch (_: Exception) {
            watcher.cancel()
            false
        }
    }

    /**
     * Wire a freshly connected device into the fleet (iOS `didConnect` +
     * `adopt`): device-type precedence seed, a NEW session at generation+1,
     * a disconnect watcher, and the connect-time cmd-45 focus re-push.
     */
    private fun adopt(deviceId: String, advertisedName: String, transport: BleTransport) {
        // #1064: never orphan a session by overwriting its map entry. If an
        // adoption for this device is already live on a DIFFERENT transport,
        // release it here — the map is the only reference either one has.
        _devices.value[deviceId]?.let { existing ->
            if (existing.transport !== transport) {
                sessionFactory.close(existing.session)
                runCatching { existing.transport.disconnect() }
            }
        }
        val generation = (generations[deviceId] ?: 0) + 1
        generations[deviceId] = generation

        // #547 identity precedence at connect (seedTypeFromRegistry):
        //   1. the scan-time DiscoveredDevice registry hint,
        //   2. a live registry lookup by advertised name,
        //   3. the TR-R-/TR-B- prefix, then the legacy substring heuristic
        //      (BleDeviceType.fromName — regression-pinned oddities and all).
        // The config_identity readback's "dt" overrides everything ~1 s
        // later via [onIdentityReadback].
        // Before all of them: what the board had said itself, if it only
        // dropped.
        val lost = _lostLinks.value.firstOrNull { it.deviceId == deviceId }
        val discovered = _discoveredDevices.value.firstOrNull { it.deviceId == deviceId }
        val deviceType = lost?.device?.deviceType?.takeIf { it != BleDeviceType.UNKNOWN }
            ?: discovered?.knownType
            ?: knownDevices.deviceTypeForAdvertisedName(advertisedName)
            ?: BleDeviceType.fromName(advertisedName)

        // #390: the sticky focus pin is SEEDED into the session (iOS
        // BLEFleet.adopt), never pushed from here — the session's connect
        // choreography sends the single cmd 45 after cmd 20.  A fleet-side
        // push raced the choreography and double-sent (Phase 2 review).
        val session = sessionFactory.create(
            deviceId, advertisedName, generation, transport,
            // #1041: the session starts from the type the fleet resolved above
            // (registry hint > registry name > prefix > legacy), not from a
            // re-parse of the advertised name that discards the registry.
            initialDeviceType = deviceType,
            seedFocusRocket = _bsFocus.value[deviceId],
        )
        val device = FleetDevice(
            deviceId = deviceId,
            advertisedName = advertisedName,
            generation = generation,
            session = session,
            transport = transport,
            deviceType = deviceType,
        )
        if (lost?.poweringOff == true) sessionFactory.awaitPowerOff(session)
        _devices.value = LinkedHashMap(_devices.value).also { it[deviceId] = device }
        refreshLinkActive()
        // A board that connects never takes the dashboard from one already on
        // it: it becomes active only when nothing is.  One that dropped while it
        // was on screen, and still is, goes on where it was.
        if (_heldId.value == deviceId) {
            _activeDeviceId.value = deviceId
            if (device.isBaseStation && foregroundBaseStation()?.deviceId != deviceId) _foregroundBSID.value = deviceId
            _heldId.value = null
        } else if (_activeDeviceId.value == null) {
            _activeDeviceId.value = deviceId
        }
        if (lost != null) dropLost(deviceId)
        _statusMessage.value = "Connected to $advertisedName"
    }

    /**
     * A link ended.  A board that dropped stays disconnected until the user
     * connects to it again (owner's rule, 2026-12-04): with one board on a good
     * link and another on an intermittent one, the old reconnect ladder kept
     * reviving the flaky one.  No reconnect, no scan, no parked connect.  Two
     * exceptions, both with an end (owner, 2026-12-28, [LinkLoss]): the restart
     * that a confirmed Power off causes, and the base station on the dashboard
     * ([keep]).
     *
     * And one deliberate flow: a firmware update of the board's
     * own computer reboots it and waits for it to come back
     * ([OtaSession] step 6), so that drop — and only while
     * [rebootReconnectExpected] says the update still waits — takes the
     * reconnect in [launchReconnectLadder].
     *
     * The other boards are left alone: only this device's session goes, and
     * the active device changes only when it is the one that dropped (it then
     * falls to [takeOver]'s, else to the next connected device, or none).
     */
    private fun handleDisconnect(deviceId: String, transport: BleTransport) {
        val dev = _devices.value[deviceId]
        // Connection-scoped: a GHOST event (a replaced/failed transport's
        // late Disconnected) must not tear down the CURRENT connection.
        // Only the transport actually adopted for this device may act; a
        // ghost's own cleanup is just its watcher ending (Phase 2 review).
        if (dev != null && dev.transport !== transport) return
        forgetTakenOver()
        // A board that does not take the owner code is not looked for: the app
        // asks for another one.
        val byUser = pendingUserDisconnects.remove(deviceId) ||
            (dev != null && sessionFactory.proofFailed(dev.session))
        val restarts = !byUser && rebootReconnectExpected(deviceId)
        var spoke = false
        if (dev != null) {
            if (byUser || restarts) {
                sessionFactory.close(dev.session)
            } else {
                spoke = voiceDevice()?.deviceId == deviceId
                keep(dev)
            }
            _devices.value = LinkedHashMap(_devices.value).also { it.remove(deviceId) }
        }
        if (_activeDeviceId.value == deviceId) {
            _activeDeviceId.value = dev?.let { takeOver(this, it) } ?: _devices.value.keys.firstOrNull()
        }

        if (byUser) {
            reconnectJobs.remove(deviceId)?.cancel()
            // The user walked away from THIS device — but another may still be
            // connected, so recompute rather than clearing.
            refreshLinkActive()
            _statusMessage.value = "Disconnected"
            _discoveredDevices.value = emptyList()
            return
        }

        // Nothing was adopted for this device: a failed connect's late event
        // (the user's own, or an attempt of a running reboot reconnect, which
        // already owns what happens next). There is no drop to report.
        if (dev == null) return

        if (restarts) {
            launchReconnectLadder(deviceId, dev.advertisedName)
            return
        }
        refreshLinkActive()
        _statusMessage.value = "Disconnected from ${dev.advertisedName}"
        if (spoke) onVoiceLinkDropped()
    }

    /**
     * The link of [dev] dropped by itself: the dashboard keeps it, and the app
     * looks for it where [LinkLoss] says so.  [dev] is still among [devices], so
     * that no page sees neither.
     */
    private fun keep(dev: FleetDevice<S>) {
        val id = dev.deviceId
        val now = nowMillis()
        val wasOnScreen = onScreen(this) == id
        val wasBaseOfPage = shownBaseStation()?.deviceId == id
        val poweringOff = sessionFactory.isPoweringOff(dev.session)
        val once = !sessionFactory.comesBackFromPowerOff(dev.session)
        sessionFactory.drop(dev.session, now)

        val link = LostLink(dev, droppedAtMs = now, poweringOff = poweringOff)
        // A base station still hears that rocket, which goes on from there.
        if (!dev.isBaseStation && !poweringOff && !hasRow(this, link)) return
        _lostLinks.update { links -> links.filterNot { it.deviceId == id } + link }
        // A rocket leaves the page to a board that is still connected, as it
        // always has; its own row stays.  Not when the flier has just asked it to
        // power off, and a base station's page is the flight.
        if (wasOnScreen && (dev.isBaseStation || poweringOff || _devices.value.size == 1)) _heldId.value = id

        val earlier = baseStationDrops[id].orEmpty()
        if (dev.isBaseStation) {
            baseStationDrops[id] = earlier.filter { now - it < LinkLoss.DROPS_WITHIN_MS } + now
        }
        LinkLoss.looksForMs(
            isBaseStation = dev.isBaseStation, onDashboard = wasBaseOfPage, poweringOff = poweringOff && once,
            earlierDropsMs = earlier.map { now - it },
        )?.let { lookFor(id, limitMs = it) }
    }

    // ----------------------------------------------------- reconnect ladder

    /**
     * The reboot reconnect of a firmware update, for ONE device: up to
     * [MAX_RECONNECT_ATTEMPTS] direct-connect attempts spaced
     * [reconnectBackoffMs] apart (1,2,4,8,8,8,8,8 s).
     *
     * Runs only while [rebootReconnectExpected] says the update still waits
     * for this board, and asks again before every attempt, so it stops once the
     * update ends (verified, failed, cancelled).  Out of attempts, it stops:
     * the update reports its own timeout.  The old endgame (an unbounded
     * scan-sighting wait, then an `autoConnect = true` connect) is gone with
     * the no-auto-reconnect rule; it existed to bring any dropped board back.
     */
    private fun launchReconnectLadder(deviceId: String, name: String) {
        // #1088: idempotent. An attempt's own failure can produce a
        // Disconnected event of its own (a connect that reaches the link and
        // then fails discovery, for one); restarting at attempt 1 on each one
        // would never run out. The running reconnect already has the name it
        // started with; leave it alone.
        if (reconnectJobs[deviceId]?.isActive == true) return
        reconnectJobs[deviceId] = scope.launch {
            for (attempt in 1..MAX_RECONNECT_ATTEMPTS) {
                if (!rebootReconnectExpected(deviceId)) break
                _statusMessage.value = "Reconnecting ($attempt/$MAX_RECONNECT_ATTEMPTS)..."
                kotlinx.coroutines.delay(reconnectBackoffMs(attempt))
                // Reconnected by other means (user tapped it in a scan)
                // while we were backing off — stand down (iOS guard).
                if (_devices.value.containsKey(deviceId)) return@launch
                // The update may have ended during the backoff.
                if (!rebootReconnectExpected(deviceId)) break
                if (tryConnect(deviceId, name)) return@launch
            }
            if (!_devices.value.containsKey(deviceId)) {
                _statusMessage.value = "Disconnected from $name"
            }
        }
        // The reconnect is now the thing keeping the link "intended" — set it
        // before anyone can observe the empty fleet, and recompute when the
        // job ends however it ends (reconnected, stopped, cancelled, scope
        // torn down).
        refreshLinkActive()
        reconnectJobs[deviceId]?.invokeOnCompletion { refreshLinkActive() }
    }

    // --------------------------------------------------------- device lookup

    /**
     * The live device for a hardware unitID, if currently connected AND past
     * its identity readback.  Used by the device manager to decide
     * push-now vs queue-for-next-connect.
     */
    public fun connectedDevice(unitId: String): FleetDevice<S>? {
        if (unitId.isEmpty()) return null
        return _devices.value.values.firstOrNull { it.unitId == unitId }
    }

    /** Convenience: the active device, or the first connected one. */
    public fun activeDevice(): FleetDevice<S>? {
        val id = _activeDeviceId.value ?: return _devices.value.values.firstOrNull()
        return _devices.value[id]
    }

    public fun setActiveDevice(deviceId: String?) {
        // One whose link has dropped only has its last values on the page.
        if (deviceId != null && deviceId !in _devices.value) return
        _activeDeviceId.value = deviceId
    }

    /** Connected base-station links, in connection order. */
    public fun baseStations(): List<FleetDevice<S>> =
        _devices.value.values.filter { it.isBaseStation }

    /**
     * The base station whose pair is on screen: the user's explicit pick
     * while that BS is still connected, else the first connected BS (#390).
     */
    public fun foregroundBaseStation(): FleetDevice<S>? {
        _foregroundBSID.value?.let { id ->
            _devices.value[id]?.takeIf { it.isBaseStation }?.let { return it }
        }
        return baseStations().firstOrNull()
    }

    /**
     * #2210: the connected base station whose log of a rocket's flight is
     * downloaded with the flight. One set to another network cannot have heard
     * the rocket (0 is no network set). Of several, the one on screen. None
     * for a base station's own files. iOS `BLEFleet.baseStation(hearing:)`.
     */
    public fun baseStationHearing(rocket: FleetDevice<S>): FleetDevice<S>? {
        if (rocket.isBaseStation) return null
        // As the fleet has it now: its network comes a moment after it connects.
        val network = (_devices.value[rocket.deviceId] ?: rocket).networkId
        val fits = baseStations().filter { it.networkId == 0 || network == 0 || it.networkId == network }
        val onScreen = foregroundBaseStation()?.deviceId
        return fits.firstOrNull { it.deviceId == onScreen } ?: fits.firstOrNull()
    }

    /**
     * The link that a flight is called out from: the foreground base station,
     * and only ever a base station (iOS `BLEFleet.voiceDevice`). It speaks one
     * rocket, the computer on screen ([DeviceSession.voiceRocketId],
     * [VoiceRocketPolicy]), so callouts never interleave two rockets.
     *
     * A connected direct rocket used to win (full frame rate), with the base
     * station as the fallback. But a direct link always leaves range at
     * launch, so with the rocket paired on the pad voice sat on a link that
     * was already gone until the drop was noticed, then moved to the base
     * station mid-boost, and back whenever the rocket briefly reconnected.
     * With no base station connected no real flight is called out; a simulated
     * one is, from the direct rocket's own link ([calloutSession]).
     */
    public fun voiceDevice(): FleetDevice<S>? = foregroundBaseStation()

    /** #390: explicit pair pick (null = auto / first connected BS). */
    public fun setForegroundBS(deviceId: String?) {
        _foregroundBSID.value = deviceId
    }

    // -------------------------------------------------------- identity intake

    /**
     * Fold a `config_identity` readback into the fleet record and the
     * known-device registry (iOS parseTelemetryData's config_identity
     * branch + BLEFleet's registry hookup).  Called by the device session
     * when its telemetry demux hits [ConfigIdentityMsg].
     *
     * Only present keys apply; the "dt" field overrides the connect-time
     * name/registry seed (device truth beats every heuristic), and an
     * unknown "dt" keeps the previous type.
     *
     * @param pusher the session's [DeviceIdentityPusher] so the registry can
     *   push offline-queued edits; null skips the push (edits stay queued).
     */
    public fun onIdentityReadback(
        deviceId: String,
        msg: ConfigIdentityMsg,
        pusher: DeviceIdentityPusher?,
    ) {
        val dev = _devices.value[deviceId] ?: return
        val updated = dev.copy(
            unitId = msg.unitId ?: dev.unitId,
            unitName = msg.unitName ?: dev.unitName,
            networkId = msg.networkId ?: dev.networkId,
            rocketId = msg.rocketId ?: dev.rocketId,
            deviceType = msg.deviceType?.let { BleDeviceType.fromRaw(it) } ?: dev.deviceType,
            firmwareVersion = msg.firmwareVersion ?: dev.firmwareVersion,
        )
        _devices.value = LinkedHashMap(_devices.value).also { it[deviceId] = updated }
        knownDevices.deviceDidReportIdentity(
            unitID = updated.unitId,
            name = updated.unitName,
            deviceType = updated.deviceType,
            networkID = updated.networkId,
            rocketID = updated.rocketId,
            pusher = pusher,
            // #1676: the board's own firmware, kept for when it is heard only
            // through a base station.
            firmware = msg.firmwareVersion,
        )
    }

    // ------------------------------------------------- last-valid fix (#140)

    /**
     * Called by the device session on every telemetry packet.  Updates the
     * cached fix when the packet carries a usable GPS solution, and returns
     * the resulting fix (new or pre-existing) so the caller can mirror it
     * onto its own state — including the hydrate-on-reconnect case where a
     * brand-new session's first packet has no GPS but a prior session cached
     * one.
     */
    public fun recordRocketFix(telemetry: TelemetryData, key: RocketKey): LastValidRocketFix? {
        val cached = _lastValidRocketFixes.value[key]
        val fresh = LastValidRocketFix.fromTelemetry(telemetry, key.rocketId, nowMillis())?.keepingAltitude(cached)
        if (fresh != null) {
            // A repeat of an old packet: the direct link may have heard more since.
            if (telemetry.dataStatus == TelemetryData.DataStatus.STALE && cached != null &&
                cached.fixEpochMillis >= fresh.fixEpochMillis
            ) return cached
            _lastValidRocketFixes.value = _lastValidRocketFixes.value + (key to fresh)
            return fresh
        }
        // #2157, T05-S1: no usable position in this packet. The base station
        // may remember one from before this phone was listening.
        val kept = LastValidRocketFix.keptByBaseStation(telemetry, key.rocketId, nowMillis())
        if (kept != null &&
            (cached == null || kept.fixEpochMillis - cached.fixEpochMillis > LastValidRocketFix.KEPT_FIX_MARGIN_MS)
        ) {
            _lastValidRocketFixes.value = _lastValidRocketFixes.value + (key to kept)
            return kept
        }
        return cached
    }

    public fun lastValidRocketFix(key: RocketKey): LastValidRocketFix? =
        _lastValidRocketFixes.value[key]

    private val flightWatches = mutableMapOf<RocketKey, FlightWatch>()
    private val _flightsSeen = MutableStateFlow<Map<RocketKey, FlightSeen>>(emptyMap())

    /**
     * What was seen of each rocket's flight, for its Flight card
     * ([FlightWatch.of]). On the fleet for the reason [flownRockets] is.
     */
    public val flightsSeen: StateFlow<Map<RocketKey, FlightSeen>> = _flightsSeen.asStateFlow()

    /**
     * Every rocket frame a session decodes, relayed or direct, under the
     * rocket's own key (iOS `BLEFleet.noteRocketFrame`): the flown latch, what
     * the Flight card says ([padGapMs] and [recovery]: [FlightWatch.note]),
     * then the fix cache. Wire [DeviceSession]'s `onRocketFix` here.
     */
    public fun noteRocketFrame(
        telemetry: TelemetryData,
        key: RocketKey,
        padGapMs: () -> Long = { 0 },
        recovery: () -> RecoveryProfile? = { null },
    ): LastValidRocketFix? {
        noteFlightProgress(telemetry, key)
        watchFlight(telemetry, key, padGapMs, recovery)
        return recordRocketFix(telemetry, key)
    }

    private fun watchFlight(
        telemetry: TelemetryData, key: RocketKey, padGapMs: () -> Long, recovery: () -> RecoveryProfile?,
    ) {
        val known = FlightWatch.of(key, flightWatches)?.toPair()
        val watch = known?.second ?: FlightWatch()
        watch.note(telemetry, nowMillis(), padGapMs, recovery)
        // Under its network as soon as that is known.
        val now = known?.first?.takeIf { it.networkId != 0 } ?: key
        if (known != null && known.first != now) flightWatches.remove(known.first)
        flightWatches[now] = watch
        _flightsSeen.value = flightWatches.mapValues { it.value.seen }
    }

    /** #1676: latch [key] into [flownRockets] off one frame (iOS `BLEFleet.noteFlightProgress`). */
    public fun noteFlightProgress(telemetry: TelemetryData, key: RocketKey) {
        if (!countsAsFlown(telemetry) || key in _flownRockets.value) return
        _flownRockets.value = _flownRockets.value + key
    }

    public fun isFlown(key: RocketKey): Boolean = key in _flownRockets.value

    // -------------------------------------------------------- rockets (#390)

    /** #390: hide a roster rocket — pure view filter, never touches radios. */
    public fun hideRocket(key: RocketKey) {
        _hiddenRocketKeys.value = _hiddenRocketKeys.value + key
    }

    public fun unhideRocket(key: RocketKey) {
        _hiddenRocketKeys.value = _hiddenRocketKeys.value - key
    }

    /**
     * Record a base station's sticky auto-focus (first rocket heard) so it
     * survives the session being recreated on reconnect.  Never overwrites
     * an existing choice — that's the point of stickiness.  Pushes the pin
     * to the BS too (cmd 45): its own auto pick is the same first-heard
     * rocket, but pinning makes the agreement explicit and disables the
     * BS-side silent fallback while the app is attached.
     */
    public fun noteAutoFocus(deviceId: String, rocketId: Int) {
        if (_bsFocus.value.containsKey(deviceId)) return
        _bsFocus.value = _bsFocus.value + (deviceId to rocketId)
        sendCommandFrame(deviceId, Commands.setFocusRocket(rocketId))
    }

    /**
     * #1040: record a focus switch the SESSION has already applied and pushed
     * (its [DeviceSession.setFocusRocket] and the #1052 heal go through this via
     * the `onUserFocus` hook).  Map only — no cmd 45, the session sent it.
     * This is what keeps the reconnect re-seed ([adopt]) on the rocket the
     * operator actually chose; before it the map still held the first rocket
     * heard, and every link bounce re-pinned that one on the base station too.
     */
    public fun recordFocus(deviceId: String, rocketId: Int) {
        _bsFocus.value = _bsFocus.value + (deviceId to rocketId)
    }

    /**
     * Fleet-level focus switch for one base station: [recordFocus] plus the
     * cmd-45 push, for callers that do not go through the session (tests, a
     * future fleet-wide heal).  The session-side re-mirror (cached telemetry
     * + latched fix) only happens on the session's own path — the app's
     * roster tap uses [DeviceSession.setFocusRocket], which does both.
     */
    public fun setFocus(deviceId: String, rocketId: Int) {
        recordFocus(deviceId, rocketId)
        sendCommandFrame(deviceId, Commands.setFocusRocket(rocketId))
    }

    /** The pinned focus rocket for a BS link, or null if none heard yet. */
    public fun focusFor(deviceId: String): Int? = _bsFocus.value[deviceId]

    // ------------------------------------------------------- command routing

    /**
     * #390 relay-aware routing: wrap a rocket-targeted `[cmd][payload]`
     * frame for the link it will be sent on.  On a base-station link with a
     * pinned focus rocket the frame is wrapped in the cmd-50 relay envelope
     * targeting that rocket; otherwise (direct rocket link, or a BS that has
     * not heard a rocket yet) the frame passes through unchanged.
     *
     * Cmd-50 duality: wire id 50 is the RELAY envelope only on BS links —
     * on a rocket (OC) link the same id is MAG-CAL START.  That is why the
     * wrap decision keys on the link's device type: a bare `[50]` frame sent
     * on a rocket link must arrive unwrapped as mag-cal start, and a rocket
     * command on a BS link must be wrapped or the BS would misinterpret it.
     */
    public fun relayAwareFrame(deviceId: String, innerFrame: ByteArray): ByteArray {
        val dev = _devices.value[deviceId] ?: return innerFrame
        val focus = _bsFocus.value[deviceId]
        return if (dev.isBaseStation && focus != null) {
            Commands.relayToRocket(focus, innerFrame)
        } else {
            innerFrame
        }
    }

    /** [relayAwareFrame] + write on the COMMAND characteristic. */
    public fun sendRelayAware(deviceId: String, innerFrame: ByteArray) {
        sendCommandFrame(deviceId, relayAwareFrame(deviceId, innerFrame))
    }

    /** Fire-and-forget command write on a device's COMMAND characteristic. */
    public fun sendCommandFrame(deviceId: String, frame: ByteArray) {
        val dev = _devices.value[deviceId] ?: return
        scope.launch {
            try {
                dev.transport.write(TrCharacteristic.COMMAND, frame, withResponse = true)
            } catch (_: Exception) {
                // Write failures surface through the transport's own event
                // stream / disconnect; command sends are fire-and-forget
                // (iOS parity: writeValue has no error path at the call
                // site).
            }
        }
    }
}

// --------------------------------------------------------------------- seams

/**
 * Platform scanner seam.  The ONLY filter is the TinkerRocket service UUID
 * ([TrCharacteristic.SERVICE_UUID]) — NEVER filter or gate on the advertised
 * name (#547: renamed devices advertise the raw user-set name; a name filter
 * silently drops them).
 */
public interface BleScanner {
    /**
     * Cold flow: collection starts the platform scan, cancellation stops it.
     * Implementations must support concurrent collectors (ref-count the
     * platform scan) — the fleet may hold a UI scan and an endgame
     * sighting-wait at once.
     *
     * [BleAdvertisement.advertisedName] MUST come from the scan record
     * (advertising/scan-response payload), never from a stack-cached device
     * name — the Android analog of iOS preferring
     * `CBAdvertisementDataLocalNameKey` over the cached `peripheral.name`
     * (which is nil/stale after a firmware re-flash).
     */
    public fun advertisements(): Flow<BleAdvertisement>
}

/** One scan sighting. */
public data class BleAdvertisement(
    /** Stable platform id (MAC on Android). */
    val deviceId: String,
    /** Local name from the scan record, or null when absent. */
    val advertisedName: String?,
    val rssi: Int,
    /** What it says of the board's owner; null with older firmware. */
    val owner: OwnerBroadcast? = null,
)

/**
 * Transport factory seam (plan §3):
 *
 * - `autoConnect = false`: direct connect attempt — the only kind the fleet
 *   asks for: user connects and a firmware update's reboot reconnect.
 * - `autoConnect = true`: background/parked connect.  The fleet no longer
 *   requests it: its two users (the reconnect endgame and the cold-start
 *   resume) went with the no-auto-reconnect rule, since a parked connect is
 *   what brings a dropped board back on its own.  Kept on the seam because the
 *   platform transport still implements it.
 */
public interface TransportFactory {
    public fun create(deviceId: String, autoConnect: Boolean): BleTransport
}

/**
 * Session factory seam: the fleet creates a NEW session object per
 * connection (iOS creates a fresh BLEDevice in didConnect) and closes it on
 * disconnect.  The concrete session type is the DeviceSession port; the
 * fleet treats it opaquely so the two layers can evolve independently.
 */
public interface FleetSessionFactory<S : Any> {
    /**
     * Build (and start) the per-connection session.  [seedFocusRocket] is the
     * fleet's sticky BS focus pin for this device (null when none): the
     * factory MUST seed it into the session BEFORE starting it (iOS
     * BLEFleet.adopt seeds `focusRocketID`; the session's connect
     * choreography then sends the single cmd 45 after cmd 20 — the fleet
     * itself never writes it, so exactly ONE push happens per (re)connect,
     * in the iOS order [9, 20, 45]).
     */
    public fun create(
        deviceId: String,
        advertisedName: String,
        generation: Int,
        transport: BleTransport,
        /** #1041: the device type the fleet resolved for this connect — seed it, do not re-derive it. */
        initialDeviceType: BleDeviceType,
        seedFocusRocket: Int?,
    ): S

    /** Teardown for a session whose connection dropped (iOS onDisconnect). */
    /**
     * MUST release the session — cancel its coroutines and drop its transport
     * references. FleetManager builds a NEW session on every (re)connect and
     * removes this one from _devices, so anything the implementation leaves
     * running keeps the whole old session graph reachable for the life of the
     * process (#838 item 6, where this was implemented as `= Unit`).
     */
    public fun close(session: S)

    /**
     * [close], for a link that dropped by itself: the dashboard goes on showing
     * what [session] said last ([LostLink]).
     */
    public fun drop(session: S, nowMs: Long): Unit = close(session)

    /** Power off was confirmed on it, and what came of it has not been seen. */
    public fun isPoweringOff(session: S): Boolean = false

    /** This link is the one that came back after such a drop. */
    public fun comesBackFromPowerOff(session: S): Boolean = false

    /** The board is back after a confirmed Power off took its link: its frames say whether it did it. */
    public fun awaitPowerOff(session: S) {}

    /** The link ended because the board did not take the owner code ([FleetOwner.proofFailed]). */
    public fun proofFailed(session: S): Boolean = false
}

/**
 * One scan result row (iOS DiscoveredDevice minus the CBPeripheral).
 *
 * @property knownType best-effort registry type recovered from the
 *   advertised name at discovery time (#547) — null when unknown/ambiguous.
 */
public data class DiscoveredDevice(
    val deviceId: String,
    val name: String,
    val rssi: Int,
    val knownType: BleDeviceType?,
    /** What its broadcast says of its owner; null with older firmware. */
    val owner: OwnerBroadcast? = null,
)

/**
 * A connected device as the fleet sees it: the per-connection session plus
 * fleet-tracked metadata.  Immutable snapshot — identity readbacks and
 * reconnects publish new copies through [FleetManager.devices].
 */
public data class FleetDevice<S : Any>(
    val deviceId: String,
    /** Scan-record name at connect time (never a stack-cached name, #547). */
    val advertisedName: String,
    /**
     * Connection generation for this deviceId (1 = first connect this
     * process, +1 per reconnect).  Replaces iOS object identity: a consumer
     * holding (deviceId, generation) can detect that its session object is
     * stale after a reconnect.
     */
    val generation: Int,
    val session: S,
    val transport: BleTransport,
    /** Precedence-resolved at connect (registry > prefix > legacy substring),
     *  overridden by the config_identity "dt" readback ~1 s later. */
    val deviceType: BleDeviceType,

    // Populated by the config_identity readback (empty/0 until then).
    val unitId: String = "",
    val unitName: String = "",
    val networkId: Int = 0,
    val rocketId: Int = 0,
    val firmwareVersion: String = "",
) {
    public val isBaseStation: Boolean get() = deviceType == BleDeviceType.BASE_STATION

    /** Display name: unitName if set, otherwise the advertised name. */
    public val displayName: String get() = unitName.ifEmpty { advertisedName }
}

/**
 * The link that holds the announcer (iOS `BLEFleet.calloutLink`): the base
 * station's ([FleetManager.voiceDevice]), or with none connected the direct
 * rocket's, for its simulated flights and nothing else. A simulated flight
 * stays on the bench, so the link does not leave it (user, 2026-12-30: a
 * simulated flight on Bluetooth alone was silent, with the voice on).
 */
public fun FleetManager<DeviceSession>.calloutSession(): DeviceSession? =
    devices.value.values.firstOrNull { it.session.telemetryAnnouncer != null }?.session
