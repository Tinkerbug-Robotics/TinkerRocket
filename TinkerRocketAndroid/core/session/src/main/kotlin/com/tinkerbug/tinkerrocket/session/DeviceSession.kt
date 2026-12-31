package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AccelCalStatus
import com.tinkerbug.tinkerrocket.protocol.AntennaOffset
import com.tinkerbug.tinkerrocket.protocol.BaseStationStorageStats
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.ConfigIdentityMsg
import com.tinkerbug.tinkerrocket.protocol.FileInfo
import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.protocol.pyroContinuityOf
import com.tinkerbug.tinkerrocket.protocol.TrimAdvisory
import com.tinkerbug.tinkerrocket.protocol.FilePageNavigator
import com.tinkerbug.tinkerrocket.protocol.FileOpsDispatch
import com.tinkerbug.tinkerrocket.protocol.FileOpsMessage
import com.tinkerbug.tinkerrocket.protocol.FrequencyScanSample
import com.tinkerbug.tinkerrocket.protocol.FlightStabilizationSendFlow
import com.tinkerbug.tinkerrocket.protocol.FlightStabilizationTargetEcho
import com.tinkerbug.tinkerrocket.protocol.IMUOrientationMode
import com.tinkerbug.tinkerrocket.protocol.ImuOrientMsg
import com.tinkerbug.tinkerrocket.protocol.MagCalStatus
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.protocol.OtaStatusUpdate
import com.tinkerbug.tinkerrocket.protocol.OwnerHello
import com.tinkerbug.tinkerrocket.protocol.PadCalStatus
import com.tinkerbug.tinkerrocket.protocol.RawNavStatus
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.protocol.RocketStorageStats
import com.tinkerbug.tinkerrocket.protocol.SdrAlignStatus
import com.tinkerbug.tinkerrocket.protocol.SensorCalStatus
import com.tinkerbug.tinkerrocket.protocol.TELEMETRY_STALE_THRESHOLD_MS
import com.tinkerbug.tinkerrocket.protocol.TelemetryCharMessage
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TelemetryDispatch
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.CoroutineStart
import kotlinx.coroutines.Job
import kotlinx.coroutines.cancel
import kotlinx.coroutines.currentCoroutineContext
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.TimeoutCancellationException
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.flow.flowOf
import kotlinx.coroutines.flow.onSubscription
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withTimeout
import kotlinx.coroutines.withTimeoutOrNull
import java.io.ByteArrayOutputStream
import java.time.Instant
import java.time.ZoneOffset

/**
 * Per-connection device session — the Kotlin port of the iOS `BLEDevice`
 * per-peripheral lifecycle (BLEDevice.swift is the behavioral reference),
 * running over the abstract [BleTransport] seam.
 *
 * Concurrency contract (android-port plan §3, single-writer):
 *  - ALL state mutation happens on [scope]'s dispatcher.  Public mutator
 *    methods launch into [scope]; suspend methods ([downloadFile],
 *    [sendFlightStabilizationPointConfirming]) must be called from a coroutine on the
 *    SAME dispatcher.
 *  - All timing is `delay()`-driven and the clock is injected, so
 *    kotlinx-coroutines-test virtual time drives everything.
 *
 * iOS ↔ Kotlin lifecycle mapping:
 *  - CoreBluetooth's service/characteristic discovery collapses into the
 *    transport seam; the ORDER of the connect choreography is preserved
 *    exactly (see [start]).
 *  - The Timer-based behaviors (RSSI 2 s poll, download 3 s stall, #159
 *    power-on watchdog, #385 scan-result wedge timeout) become `delay()`
 *    jobs with the same durations.
 */
public class DeviceSession(
    /**
     * The fleet's scope. Deliberately NOT a `val`: only [sessionScope] is
     * retained, so nothing in this class can launch onto the app-lifetime
     * scope again (#838 item 6).
     */
    scope: CoroutineScope,
    private val transport: BleTransport,
    /** BLE advertised name at connect time (iOS `connectedDeviceName`). */
    public val connectedDeviceName: String = "",
    /**
     * Device-type seed (fleet registry / name-prefix parse — iOS BLEDevice.init
     * + BLEFleet.seedTypeFromRegistry).  The config_identity "dt" readback
     * overrides it ~1 s after connect.
     */
    initialDeviceType: BleDeviceType = BleDeviceType.fromName(connectedDeviceName),
    /** Injected clock (epoch millis) — never read the wall clock directly. */
    private val clock: () -> Long = System::currentTimeMillis,
    /**
     * Optional registry to fold config_identity readbacks into (iOS:
     * `fleet?.knownDevices.deviceDidReportIdentity`); this session acts as the
     * [DeviceIdentityPusher] for queued offline edits.
     */
    private val knownDevices: KnownDeviceStore? = null,
    /**
     * #390 sticky-focus escalation hook (iOS `fleet?.noteAutoFocus`): invoked
     * once when a base-station link auto-latches onto the first relayed
     * rocket heard this session.
     */
    private val onAutoFocus: ((Int) -> Unit)? = null,
    /**
     * #140 per-packet fix recording (iOS `fleet?.recordRocketFix`): called
     * synchronously for EVERY relayed rocket packet and for direct-rocket
     * packets, so the fleet can latch the last VALID GPS fix per (nid, rid).
     * Returns the latched fix (null when the packet carried no valid fix and
     * nothing was latched before).  Wire to [FleetManager.noteRocketFrame],
     * which also latches the flown set (#1676) off the same frames.
     */
    private val onRocketFix: ((TelemetryData, RocketKey) -> LastValidRocketFix?)? = null,
    /**
     * #140 re-latch/hydrate lookup (iOS `fleet?.lastValidRocketFix(for:)`):
     * consulted on focus switches and when identity becomes known, so a
     * reconnected session shows the last known position immediately instead
     * of blanking until the next valid fix.
     */
    private val fixLookup: ((RocketKey) -> LastValidRocketFix?)? = null,
    /**
     * #1040 focus hand-off (iOS `BLEFleet.setFocus` writes `bsFocus` BEFORE it
     * pushes cmd 45): invoked on every focus change this session makes on its
     * own — the operator's tap ([setFocusRocket]) and the #1052 self-heal —
     * so the fleet's sticky map moves with it and a reconnect re-seeds the
     * CORRECT pin. Without it the map kept the first rocket heard and every
     * link bounce silently re-pinned the old one (base station included, via
     * the choreography's cmd 45). Wire to [FleetManager.recordFocus].
     */
    private val onUserFocus: ((Int) -> Unit)? = null,
    /**
     * #1041 identity hand-off (iOS: `deviceType` is a `didSet` on the fleet's
     * OWN BLEDevice, so voice/settings routing re-runs on the readback).
     * Invoked with the parsed config_identity and this session as the
     * [DeviceIdentityPusher]; wire to [FleetManager.onIdentityReadback], which
     * updates the FleetDevice record AND folds into the registry. When set,
     * this session does NOT push to [knownDevices] itself — the fleet does.
     */
    private val onIdentity: ((ConfigIdentityMsg, DeviceIdentityPusher) -> Unit)? = null,
    /**
     * The rockets the user hid from the dashboard (iOS
     * `fleet?.hiddenRocketKeys`): voice follows the computer on screen
     * ([VoiceRocketPolicy]). Wire to [FleetManager.hiddenRocketKeys].
     */
    private val hiddenRockets: (() -> Set<RocketKey>)? = null,
    /**
     * #1676: has this rocket been seen flying this app session (iOS
     * `fleet?.flownRockets`)? The focus heal leaves a pinned rocket that has
     * flown alone. Wire to [FleetManager.isFlown]; null = none has.
     */
    private val isFlown: ((RocketKey) -> Boolean)? = null,
    /**
     * The phone's broadcast ionosphere (iOS `IonosphereStore.shared`): sent
     * to the rocket on this link as command 84 when its 0xD0 status shows an
     * older stored set ([IonosphereOffer]). Wire to [AppContainer]'s one
     * source; null sends nothing.
     */
    private val ionosphere: IonosphereSource? = null,
    /**
     * What the last connection with each board left open of its settings:
     * [settingsLink] starts from it. The app has one for all its sessions; a
     * session without it starts from nothing.
     */
    private val leftOpenSettings: LeftOpenSettings = LeftOpenSettings(),
    /** The fleet's name for this link, and who acts on what the board says of its owner ([FleetOwner]). */
    public val deviceId: String = "",
    private val ownerEvents: OwnerEvents? = null,
) : DeviceIdentityPusher {

    /** The board's owner, on this connection. */
    public val owner: OwnerLink = OwnerLink()

    /** The connect-time readback was due while the board did not answer yet. */
    private var owesReadback = false

    // ── Connection / link state ──────────────────────────────────────────

    /**
     * Voice-callout sink (iOS `BLEDevice.flightAnnouncer`, #138). Dispatch is
     * DIRECT, not via the [telemetry] StateFlow: a StateFlow dedups equal
     * frames, and burnout detection counts *consecutive unchanged* max-speed
     * frames — conflation would eat exactly the frames it counts. Relay path
     * feeds one rocket (#390 — two interleaved flights' callouts are noise):
     * the one on screen, usually the focused one ([voiceRocketId]). The app
     * attaches/detaches this on the fleet dispatcher, on one link only: the
     * foreground base station ([FleetManager.voiceDevice]), or without any the
     * direct rocket, for its simulated flights ([callOutSimulatedFlight]).
     */
    public var telemetryAnnouncer: TelemetryAnnouncer? = null
        set(value) {
            // routeDeviceBindings re-assigns the same announcer on every
            // pass; only a different one starts with no stream.
            if (value !== field) voiceStreamRocketId = null
            field = value
        }

    /**
     * Called at every telemetry frame of the connected device itself, once
     * [telemetry] has it. [ActiveRocketSyncer] counts the board's time by them:
     * [telemetry] cannot tell it of a frame equal to the last.
     */
    internal var onOwnTelemetry: (() -> Unit)? = null

    /**
     * The rocket whose frames the announcer was last handed: a relayed one, or
     * the board itself in a simulated flight (iOS `voiceStreamRocketID`). A
     * change is a hand-over ([TelemetryAnnouncer.followStream]).
     */
    public var voiceStreamRocketId: Int? = null
        private set

    private val _voiceRocketId = MutableStateFlow<Int?>(null)
    /**
     * The relayed rocket the callouts follow, as of the last relayed frame:
     * the computer the dashboard is showing ([VoiceRocketPolicy]; iOS
     * `BLEDevice.voiceRocketID`). The units bar and section headers mark it.
     */
    public val voiceRocketId: StateFlow<Int?> = _voiceRocketId.asStateFlow()

    private val _isConnected = MutableStateFlow(false)
    public val isConnected: StateFlow<Boolean> = _isConnected.asStateFlow()

    /**
     * ATT MTU currently negotiated on this link.  The OTA pump sizes its
     * chunks from it; 23 is the BLE default before negotiation lands.
     */
    private val _negotiatedMtu = MutableStateFlow(23)
    public val negotiatedMtu: StateFlow<Int> = _negotiatedMtu.asStateFlow()

    private val _connectedRssi = MutableStateFlow<Int?>(null)
    public val connectedRssi: StateFlow<Int?> = _connectedRssi.asStateFlow()

    // ── Telemetry ────────────────────────────────────────────────────────

    private val _telemetry = MutableStateFlow(TelemetryData())
    public val telemetry: StateFlow<TelemetryData> = _telemetry.asStateFlow()

    /**
     * #377: false until the FIRST decoded telemetry frame of this session.
     * Until then the power state is UNKNOWN (a default frame reads as
     * pwr_pin_on == false) and the UI must not offer the blind cmd-8 toggle.
     */
    private val _hasReceivedTelemetry = MutableStateFlow(false)
    public val hasReceivedTelemetry: StateFlow<Boolean> = _hasReceivedTelemetry.asStateFlow()

    /** When the last telemetry frame (any kind) was decoded on this link. */
    public var lastTelemetryAtMs: Long? = null
        private set

    /**
     * #1060: milliseconds since the last telemetry frame REACHED THIS PHONE,
     * or null if none ever has.
     *
     * Deliberately not [effectiveDataAgeMs], which is a different quantity —
     * that one is the relayed rocket's own age stamp off the wire, and on a
     * direct link it is whatever the FC reported. This is arrival time here,
     * which is the only thing that can tell "connected and silent" apart from
     * "connected and talking".
     *
     * Advanced by the 2 s RSSI tick as well as by frame arrival, because the
     * whole point is to keep moving when frames STOP.
     */
    private val _telemetryAgeMs = MutableStateFlow<Long?>(null)
    public val telemetryAgeMs: StateFlow<Long?> = _telemetryAgeMs.asStateFlow()

    /**
     * #1085: when a frame last arrived with a Tier 1 field trimmed ("tr":1),
     * and whether the advisory is currently showing. Held for
     * [TrimAdvisory.HOLD_MS] past the last one because the flag toggles with
     * payload size frame to frame. A "tr":2 frame (Tier 1 whole, only the
     * tail dropped) does not stamp it.
     */
    private var lastTier1TrimmedAtMs: Long? = null
    private val _trimAdvisoryVisible = MutableStateFlow(false)
    public val trimAdvisoryVisible: StateFlow<Boolean> = _trimAdvisoryVisible.asStateFlow()

    /**
     * #140: the latched last-valid GPS fix for THIS session's rocket (direct
     * link) or its focused relayed rocket (BS link).  Consumers read this,
     * never per-frame telemetry lat/lon — after landing, frames stop carrying
     * fresh GPS and a per-frame read blanks the map marker.  Survives
     * disconnect by design (it is the fleet cache's mirror).
     */
    private val _lastValidRocketFix = MutableStateFlow<LastValidRocketFix?>(null)
    public val lastValidRocketFix: StateFlow<LastValidRocketFix?> = _lastValidRocketFix.asStateFlow()

    // ── Identity ─────────────────────────────────────────────────────────

    private val _identity = MutableStateFlow(DeviceIdentity(deviceType = initialDeviceType))
    public val identity: StateFlow<DeviceIdentity> = _identity.asStateFlow()

    private val _asked = MutableStateFlow<Set<BoardQuestion>>(emptySet())

    /**
     * The questions that are not asked again until this board disconnects: a
     * new connection has a new session (docs/plans/rockets-and-devices.md,
     * each is asked once per connection).
     */
    public val asked: StateFlow<Set<BoardQuestion>> = _asked.asStateFlow()

    /** [question] was asked, and is not to come back on this connection. */
    public fun noteAsked(question: BoardQuestion) {
        _asked.update { it + question }
    }

    private val _choosingRocket = MutableStateFlow(false)

    /**
     * Somebody tapped to say which rocket this board is in, and the question is
     * up.  It never opens by itself (user, 2026-12-30).
     */
    public val choosingRocket: StateFlow<Boolean> = _choosingRocket.asStateFlow()

    public fun openRocketChoice() {
        _choosingRocket.value = true
    }

    /** Answered, put off, or the board is in a rocket. */
    public fun closeRocketChoice() {
        _choosingRocket.value = false
    }

    private val _choosingPyro = MutableStateFlow(false)

    /**
     * Somebody tapped "Choose Pyro Settings", and the question which of them
     * stay ([ActiveRocketSyncer.pyroQuestion]) is up.  It never opens by itself.
     */
    public val choosingPyro: StateFlow<Boolean> = _choosingPyro.asStateFlow()

    public fun openPyroChoice() {
        _choosingPyro.value = true
    }

    /** Answered, put off, or there is nothing left to choose. */
    public fun closePyroChoice() {
        _choosingPyro.value = false
    }

    public val isBaseStation: Boolean
        get() = _identity.value.deviceType == BleDeviceType.BASE_STATION

    /** Display name: unitName if set, otherwise the advertised name. */
    public val displayName: String
        get() = _identity.value.unitName.ifEmpty { connectedDeviceName }

    // ── Config ───────────────────────────────────────────────────────────

    private val _rocketConfig = MutableStateFlow<RocketConfig?>(null)
    public val rocketConfig: StateFlow<RocketConfig?> = _rocketConfig.asStateFlow()

    private val _settingsLink = MutableStateFlow(SettingsLink())

    /** What this connection has shown about the board's settings, for [ActiveRocketSyncer]. */
    public val settingsLink: StateFlow<SettingsLink> = _settingsLink.asStateFlow()

    /**
     * The flight computer's family: what this link has heard, else its record
     * in My Devices.  Null when neither says, and on a base station: its own
     * firmware carries a board suffix too ("-v5" on a Tinker-Base V2), which
     * names a base-station board, not a flight computer.
     */
    public val boardFamily: BoardFamily?
        get() {
            if (isBaseStation) return null
            val id = _identity.value
            return BoardFamily.of(id.fcBoardRev, id.ocBoardRev, id.fcFirmwareVersion, id.firmwareVersion)
                ?: knownDevices?.device(id.unitId)?.boardFamily
        }

    /** On the fleet dispatcher, as every other write to it. */
    internal fun updateSettingsLink(change: (SettingsLink) -> SettingsLink) {
        _settingsLink.value = change(_settingsLink.value)
    }

    private val _imuOrientationName = MutableStateFlow("")
    public val imuOrientationName: StateFlow<String> = _imuOrientationName.asStateFlow()

    private val _imuOrientationMode = MutableStateFlow(IMUOrientationMode.UNKNOWN)
    public val imuOrientationMode: StateFlow<IMUOrientationMode> = _imuOrientationMode.asStateFlow()

    /**
     * #1629: the mounting code in the newest "imu_orient" message (0..23; in
     * auto-exact the nearest code, not the rotation in use).  The rocket's own
     * link leaves "imo" out of telemetry, so the six-face screen's live hint
     * turns lx/ly/lz back with this ([accelLiveFace]).  Null until a message
     * carries one, and wiped on disconnect — unlike the name and mode above —
     * so a hint never runs on an earlier link's mounting (iOS
     * imuOrientationCode).
     */
    private val _imuOrientationCode = MutableStateFlow<Int?>(null)
    public val imuOrientationCode: StateFlow<Int?> = _imuOrientationCode.asStateFlow()

    /**
     * The rotation in the newest "imu_orient" message ("q", board to rocket,
     * scalar first; an out computer from 2026-12-18 on), or null when it
     * carried none.  On auto-exact the code is only the nearest axis, and the
     * six-face screen's live line turns lx/ly/lz back through this instead
     * ([accelLiveFace]).  Wiped on disconnect, as the code is (iOS
     * imuOrientationQuat).
     */
    private val _imuOrientationQuat = MutableStateFlow<List<Double>?>(null)
    public val imuOrientationQuat: StateFlow<List<Double>?> = _imuOrientationQuat.asStateFlow()

    /**
     * iOS `contTestPendingUntil` twin: per-channel deadline (session-clock
     * millis) while a manual continuity test round-trips BLE→OC→I2C→FC and
     * back through telemetry "ps" bits (#411).  Displays show TESTING
     * instead of the cached reading until the deadline — the pre-test value
     * is exactly the number the user asked to refresh.  Expired entries stay
     * in the map (same as iOS); readers compare against the clock.
     */
    private val _contTestPendingUntil = MutableStateFlow<Map<Int, Long>>(emptyMap())
    public val contTestPendingUntil: StateFlow<Map<Int, Long>> = _contTestPendingUntil.asStateFlow()

    /**
     * The last test fire (cmd 36) the board refused (0xCE), or this app's own
     * queue dropped, stamped so that two refusals of one channel are still two
     * events (iOS `pyroTestRefusal`). The test-fire screen aborts on it. Not a
     * refused continuity test: one right behind a fire's would hide it here.
     */
    private val _pyroTestRefusal = MutableStateFlow<PyroTestRefusal?>(null)
    public val pyroTestRefusal: StateFlow<PyroTestRefusal?> = _pyroTestRefusal.asStateFlow()

    /** The same for a continuity test (cmd 35): no reading is coming (iOS `contTestRefusal`). */
    private val _contTestRefusal = MutableStateFlow<PyroTestRefusal?>(null)
    public val contTestRefusal: StateFlow<PyroTestRefusal?> = _contTestRefusal.asStateFlow()

    /**
     * The simulation, ground test or servo test the rocket did not start
     * (0xD6), for as long as the screens say so: until the user closes it or
     * asks for another test (iOS `startRefusal`).
     */
    private val _startRefusal = MutableStateFlow<StartRefusal?>(null)
    public val startRefusal: StateFlow<StartRefusal?> = _startRefusal.asStateFlow()

    // ── Files / downloads ────────────────────────────────────────────────

    private val _files = MutableStateFlow<List<FileInfo>>(emptyList())
    public val files: StateFlow<List<FileInfo>> = _files.asStateFlow()

    private val _currentPage = MutableStateFlow(0)
    public val currentPage: StateFlow<Int> = _currentPage.asStateFlow()

    private val _hasMoreFiles = MutableStateFlow(false)
    public val hasMoreFiles: StateFlow<Boolean> = _hasMoreFiles.asStateFlow()

    private val _downloadState = MutableStateFlow(DownloadProgress())
    public val downloadState: StateFlow<DownloadProgress> = _downloadState.asStateFlow()

    private val _sendsFile = MutableStateFlow(false)

    /**
     * The board was asked for a file and has not been seen to be done with it.
     * No command stops it, so it goes on sending one that the app has given up
     * ([downloadState] is about the app's side).  A rocket's out computer does
     * nothing else meanwhile, for minutes: it acknowledges commands, keeps 16
     * and drops any more.  Over with the last piece, or when telemetry comes
     * again: two frames in a row, since one gets out between two files.
     */
    public val sendsFile: StateFlow<Boolean> = _sendsFile.asStateFlow()

    /** A file is on its way: to the app, or one whose download failed. */
    public val isBusyWithFile: Boolean get() = _downloadState.value.active || _sendsFile.value

    /** Telemetry frames since the last piece of a file. */
    private var framesSincePiece = 0

    private fun setSendsFile(sends: Boolean) {
        framesSincePiece = 0
        _sendsFile.value = sends
        refreshServoTestHold()
    }

    private val _servoTestHold = MutableStateFlow<String?>(SILENT_TEXT)

    /**
     * Why the servo test's angles wait, for the user; null: they are sent.  A
     * slider sends them many times a second, and a board that reads nothing
     * has room for 16 commands: the stop after them would be dropped, or a
     * setting.
     */
    public val servoTestHold: StateFlow<String?> = _servoTestHold.asStateFlow()

    private fun refreshServoTestHold() {
        val ageMs = _telemetryAgeMs.value
        _servoTestHold.value = when {
            _sendsFile.value -> SENDS_FILE_TEXT
            ageMs == null || ageMs > TELEMETRY_STALE_THRESHOLD_MS -> SILENT_TEXT
            else -> null
        }
    }

    // ── Cal / storage / OTA frames (file_ops characteristic) ─────────────

    /**
     * EVERY mag-cal frame, in order — the 5 Hz SAMPLING heartbeat drives
     * progress UI, so frames must never be conflated away (hence a
     * SharedFlow, not a StateFlow).  [magCalStatus] carries the latest.
     */
    private val _magCalFrames = MutableSharedFlow<MagCalStatus>(extraBufferCapacity = 256)
    public val magCalFrames: SharedFlow<MagCalStatus> = _magCalFrames.asSharedFlow()

    private val _magCalStatus = MutableStateFlow<MagCalStatus?>(null)
    public val magCalStatus: StateFlow<MagCalStatus?> = _magCalStatus.asStateFlow()

    private val _sensorCalStatus = MutableStateFlow<SensorCalStatus?>(null)
    public val sensorCalStatus: StateFlow<SensorCalStatus?> = _sensorCalStatus.asStateFlow()

    /**
     * Every sensor-cal status frame as it arrives (#1059).  A pad calibration
     * the FC refuses re-publishes the calibration it already holds, byte for
     * byte, and a StateFlow swallows an equal value — so a run that waited on
     * [sensorCalStatus] would never see that answer.  [sensorCalStatus]
     * carries the latest; this carries each one (the mag twin is
     * [magCalFrames]).
     */
    private val _sensorCalFrames = MutableSharedFlow<SensorCalStatus>(extraBufferCapacity = 16)
    public val sensorCalFrames: SharedFlow<SensorCalStatus> = _sensorCalFrames.asSharedFlow()

    /**
     * The latest pad-calibration status (0xD0, #1600 phase 5); null until one
     * arrives on this connection.  The flight computer sends it every second
     * on the ground whether or not a calibration runs, so non-null also says
     * the rocket knows command 75 — [ActiveRocketSyncer.runPadCalibration]
     * falls back to 21 without it.  Every frame carries a new time_us, so a
     * StateFlow conflates none of them away.
     */
    private val _padCalStatus = MutableStateFlow<PadCalStatus?>(null)
    public val padCalStatus: StateFlow<PadCalStatus?> = _padCalStatus.asStateFlow()

    /**
     * How GNSS feeds the raw-GNSS filter's state, behind 0xD5 once a second on
     * the ground ([RawNavStatus]): the GNSS page's Navigation Filter card.
     * null before the first, from firmware that predates 0xD5, or from a
     * rocket with no raw-GNSS filter.  Reset on disconnect.  iOS
     * BLEDevice.rawNavStatus.
     */
    private val _rawNavStatus = MutableStateFlow<RawNavStatus?>(null)
    public val rawNavStatus: StateFlow<RawNavStatus?> = _rawNavStatus.asStateFlow()

    /**
     * The latest six-face accelerometer calibration status (0xD1, #1629);
     * null until one arrives on this connection.  The flight computer sends
     * it only when asked (commands 76/77/78) and when a face window closes,
     * so null says nothing has asked yet, not that the rocket lacks it.
     * Every frame carries the stored offset, so this is also what the screen
     * shows as stored.
     */
    private val _accelCalStatus = MutableStateFlow<AccelCalStatus?>(null)
    public val accelCalStatus: StateFlow<AccelCalStatus?> = _accelCalStatus.asStateFlow()

    /**
     * #1629: what THIS board holds for calibration, read from the board on
     * connect ([requestCalibrationStatus]) and kept current by the status
     * frames the flight computer republishes after every calibration it
     * stores.  Fields stay null until the board answers.  Folded into the
     * registry ([KnownDeviceStore.deviceDidReportCalibration]) so My Devices
     * and a relayed rocket's section can say it too.
     */
    private val _calibration = MutableStateFlow(BoardCalibration())
    public val calibration: StateFlow<BoardCalibration> = _calibration.asStateFlow()

    /**
     * Until when an IDLE mag-cal frame answers OUR read.  The calibrator also
     * sends IDLE when a calibration session ends, which says nothing about
     * what is stored, so an IDLE counts as "no magnetometer calibration" only
     * inside this window.  Session dispatcher only.
     */
    private var magCalReadUntilMs = 0L
    private var calibrationRequested = false
    private var lastRailOn = false

    /**
     * Every 0xD1 frame as it arrives.  Two refusals are byte-identical and a
     * read-back can equal the save's own answer, so a StateFlow would swallow
     * exactly the frames the round trips below wait for ([sensorCalFrames]
     * exists for the same reason).
     */
    private val _accelCalFrames = MutableSharedFlow<AccelCalStatus>(extraBufferCapacity = 16)
    public val accelCalFrames: SharedFlow<AccelCalStatus> = _accelCalFrames.asSharedFlow()

    /**
     * The gnss-sdr-dev board's IMU mounting, as the flight computer relays
     * the board's report (0xD2): once a second on the ground with the board
     * on J1 and at each change.  Null until the first frame — none comes from
     * a rocket without the board.  iOS BLEDevice.sdrAlignStatus.
     */
    private val _sdrAlignStatus = MutableStateFlow<SdrAlignStatus?>(null)
    public val sdrAlignStatus: StateFlow<SdrAlignStatus?> = _sdrAlignStatus.asStateFlow()

    /**
     * The last minute of the rocket's per-satellite records, for the GNSS
     * page's bars: file_ops behind 0xD3, about once a second on the ground
     * (GNSS_SAT_MSG as the out computer forwards it).  Empty until the first
     * (none comes from firmware that predates 0xD3).  Reset on disconnect.
     * iOS BLEDevice.gnssSignals.
     */
    private val _gnssSignals = MutableStateFlow(GnssSignalHistory())
    public val gnssSignals: StateFlow<GnssSignalHistory> = _gnssSignals.asStateFlow()

    /**
     * A raw receiver's L5 band, behind 0xD4 (GNSS_SAT_L5_MSG), the same way;
     * with it, [gnssSignals] holds the L1 band's and the page shows the two
     * apart.  Empty from a receiver that tracks one band (a u-blox, the
     * LC86G) or firmware that predates 0xD4.  Reset on disconnect.  iOS
     * BLEDevice.gnssSignalsL5.
     */
    private val _gnssSignalsL5 = MutableStateFlow(GnssSignalHistory())
    public val gnssSignalsL5: StateFlow<GnssSignalHistory> = _gnssSignalsL5.asStateFlow()

    /** The session clock in seconds, the one [gnssSignals] is fed by. */
    public fun clockSeconds(): Double = clock() / 1000.0

    /** The session clock, epoch millis. */
    internal fun nowMs(): Long = clock()

    /** Every 0xD2 frame, in order: the six-face screen matches its command's answer in them ([BoardAlign.Flow.take]). */
    private val _sdrAlignFrames = MutableSharedFlow<SdrAlignStatus>(extraBufferCapacity = 16)
    public val sdrAlignFrames: SharedFlow<SdrAlignStatus> = _sdrAlignFrames.asSharedFlow()

    /**
     * #1629: which face the board is on now, from the newest telemetry frame
     * — iOS BLEDevice.accelLiveFace.  Its lx/ly/lz turned back through the
     * mounting they are in: the frame's own "imo" (the base station's relay
     * carries it), else the "imu_orient" message's code (the rocket's own
     * link).  Waiting while not connected: the telemetry mirror outlives the
     * link, and a hint must not.
     */
    public val accelLiveFace: Flow<AccelSixFace.LiveFace> =
        combine(telemetry, imuOrientationCode, imuOrientationMode, imuOrientationQuat, isConnected) {
                t, code, mode, quat, connected ->
            if (connected) AccelSixFace.liveFace(t, code, mode, quat) else AccelSixFace.LiveFace.Waiting
        }.distinctUntilChanged()

    /**
     * The newest telemetry frame against its nearest 45° pose, for the pose
     * gauge — iOS BLEDevice.accelLivePose: as [accelLiveFace] reads it, null
     * while not connected, waiting, moving, or in an exact mounting.
     */
    public val accelLivePose: Flow<AccelSixFace.PoseReading?> =
        combine(telemetry, imuOrientationCode, imuOrientationMode, imuOrientationQuat, isConnected) {
                t, code, mode, quat, connected ->
            if (connected) AccelSixFace.livePose(t, code, mode, quat) else null
        }.distinctUntilChanged()

    private val _rocketStorage = MutableStateFlow<RocketStorageStats?>(null)
    public val rocketStorage: StateFlow<RocketStorageStats?> = _rocketStorage.asStateFlow()

    private val _bsStorage = MutableStateFlow<BaseStationStorageStats?>(null)
    public val bsStorage: StateFlow<BaseStationStorageStats?> = _bsStorage.asStateFlow()

    private val _baseBattery = MutableStateFlow(BaseBatteryWatch())

    /** The battery of a base station, over its frames about any rocket or none. */
    public val baseBattery: StateFlow<BaseBatteryWatch> = _baseBattery.asStateFlow()

    private val _otaStatus = MutableStateFlow<OtaStatusUpdate?>(null)
    public val otaStatus: StateFlow<OtaStatusUpdate?> = _otaStatus.asStateFlow()

    /**
     * Forget the last `ota_status`.  OtaSession calls this right before a new
     * OTA_BEGIN goes out, so its begin wait can only read a status the device
     * sent AFTER that begin.  The cache otherwise keeps a `verify_failed` from
     * the previous run for the life of the connection, and the next run's wait
     * read it on its first poll and failed in 0 ms with a stale token (#1049).
     */
    public fun clearOtaStatus() {
        _otaStatus.value = null
    }

    // ── Frequency scan ───────────────────────────────────────────────────

    private val _scanSamples = MutableStateFlow<List<FrequencyScanSample>>(emptyList())
    public val scanSamples: StateFlow<List<FrequencyScanSample>> = _scanSamples.asStateFlow()

    /**
     * The channel on which a rocket of this base station was sending when the
     * scan started.
     */
    public var scanOwnOnMHz: Float? = null
        private set

    /**
     * The channel on which another network was heard then: one that is quiet
     * between two packets is still no good one.
     */
    public var scanOthersOnMHz: Float? = null
        private set

    private var othersOnChannel = RadioLines.OthersOnChannel()
    private val othersChannel: RadioLines.OthersOnChannel.Channel
        get() = _rocketConfig.value.let { RadioLines.OthersOnChannel.Channel(it?.loraFreqMHz, it?.loraHopDisabled) }

    /** Another network is on this base station's channel now. */
    public fun hearsOthersOnChannel(): Boolean = othersOnChannel.isHeard(othersChannel, clock() / 1000.0)

    private val _isScanning = MutableStateFlow(false)
    public val isScanning: StateFlow<Boolean> = _isScanning.asStateFlow()

    /**
     * Why the last scan brought no result, for the scan page (#2157,
     * GAP-U18): the base station refused it ([ScanStart.refused]), or nothing
     * came back ([ScanStart.NO_RESULT]). null once a scan starts or a result
     * arrives.
     */
    private val _scanProblem = MutableStateFlow<String?>(null)
    public val scanProblem: StateFlow<String?> = _scanProblem.asStateFlow()

    /** #385: monotonically identifies the latest scan request so the wedge
     *  timeout can't clear a newer scan's spinner. */
    private var scanGeneration = 0

    // ── Flight stabilization echo (#435) ─────────────────────────────────────────────

    private val _flightStabilizationEcho = MutableStateFlow<FlightStabilizationTargetEcho?>(null)
    public val flightStabilizationEcho: StateFlow<FlightStabilizationTargetEcho?> = _flightStabilizationEcho.asStateFlow()

    /** Per-frame echo stream feeding [sendFlightStabilizationPointConfirming]. */
    private val _echoFrames = MutableSharedFlow<FlightStabilizationTargetEcho>(extraBufferCapacity = 64)

    // ── Sim banner latch ─────────────────────────────────────────────────

    private val _simLaunched = MutableStateFlow(false)
    public val simLaunched: StateFlow<Boolean> = _simLaunched.asStateFlow()

    /**
     * #1084: ground test (cmds 15/16) is running, as far as this app knows.
     * Local state exactly like iOS's `groundTestActive` — the firmware
     * publishes no bit for it, and its only failsafe is launch detection, so
     * the app must keep the Stop control on screen itself.
     */
    private val _groundTestActive = MutableStateFlow(false)
    public val groundTestActive: StateFlow<Boolean> = _groundTestActive.asStateFlow()
    private var simSawNonReady = false

    // ── Power-on watchdog (#159) ─────────────────────────────────────────

    private val _poweringOn = MutableStateFlow(false)
    public val poweringOn: StateFlow<Boolean> = _poweringOn.asStateFlow()
    private var poweringOnJob: Job? = null

    /** Whether the board did what the last Power off asked ([beginPowerOff]). */
    private val _powerOff = MutableStateFlow(PowerOffWatch())
    public val powerOff: StateFlow<PowerOffWatch> = _powerOff.asStateFlow()

    // ── Relayed rockets + focus (#390) ───────────────────────────────────

    private val _focusRocketId = MutableStateFlow<Int?>(null)
    public val focusRocketId: StateFlow<Int?> = _focusRocketId.asStateFlow()
    /**
     * #1052 focus-pin self-heal (iOS `focusPinGraceUntil`): session-clock
     * deadline before which the pin cannot be healed away. Armed by every pin
     * write — auto-latch, seed, user switch, heal — so a rocket that has merely
     * not transmitted since reconnect keeps focus until it has had its chance.
     */
    private var focusPinGraceUntilMs: Long? = null

    private val remoteMap = LinkedHashMap<Int, RelayedRocket>()
    private val _remoteRockets = MutableStateFlow<List<RelayedRocket>>(emptyList())
    public val remoteRockets: StateFlow<List<RelayedRocket>> = _remoteRockets.asStateFlow()

    /**
     * #390: app-computed age of the FOCUSED rocket's relayed stream,
     * refreshed on the 2 s RSSI tick (NOT on frame arrival — mirrors iOS,
     * where only the tick and an explicit focus switch recompute it).
     */
    private val _focusedRelayAgeMs = MutableStateFlow<Long?>(null)
    public val focusedRelayAgeMs: StateFlow<Long?> = _focusedRelayAgeMs.asStateFlow()

    /**
     * Freshness the dashboard should trust for this link's rocket stream:
     * the frame-carried status, worsened by the app-computed focused-rocket
     * age when that is staler — never improved (a frame-carried STALE stays,
     * and SYNCING is never overridden).  iOS `effectiveDataStatus`.
     */
    private val _effectiveDataStatus = MutableStateFlow(TelemetryData.DataStatus.LIVE)
    public val effectiveDataStatus: StateFlow<TelemetryData.DataStatus> =
        _effectiveDataStatus.asStateFlow()

    private val _effectiveDataAgeMs = MutableStateFlow(0L)
    public val effectiveDataAgeMs: StateFlow<Long> = _effectiveDataAgeMs.asStateFlow()

    /** The focused relayed rocket between frames it spaces out on the ground. */
    public data class PadPacing(val ageMs: Long, val gapMs: Long, val regionName: String?)

    /**
     * Non-null while the focused relayed rocket is paced on the ground
     * ([LoraPadPacing]) and its next frame is not yet 3 s late.  The dashboard
     * shows it in place of the stale banner.  Display only: [effectiveDataStatus]
     * and the pyro gates keep the 3 s rule, so a pyro command still needs a
     * frame heard in the last 3 s.  iOS `BLEDevice.focusedPadPacing`.
     */
    private val _focusedPadPacing = MutableStateFlow<PadPacing?>(null)
    public val focusedPadPacing: StateFlow<PadPacing?> = _focusedPadPacing.asStateFlow()

    // ── Internal jobs / download state ───────────────────────────────────

    private var started = false
    /**
     * Everything this session launches, as a CHILD of the scope it was handed
     * — so [close] can reclaim all of it at once (#838 item 6).
     *
     * The injected scope is the app-lifetime fleetScope. start() used to
     * launch the transport-events collector directly on it and DISCARD the
     * Job (only the second launch's Job is returned), and `transport.events`
     * is a MutableSharedFlow that never completes — so that coroutine ran
     * forever. FleetManager builds a brand-new DeviceSession on every
     * (re)connect and drops the old one from _devices, but the live collector
     * kept the old session reachable, and with it its RealBleTransport (hence
     * a BluetoothGatt and its chars map), its remoteMap, and any partially
     * assembled download ByteArrayOutputStream.
     *
     * A flaky launch day that cycles the link 40 times left 40 session graphs
     * and 40 live coroutines on fleetScope with nothing able to reclaim them,
     * on the same phone holding the flight's live telemetry.
     *
     * A child scope rather than a list of Jobs to cancel: there are 25 launch
     * sites, and a list is a thing to forget to add to.
     */
    private val sessionScope: CoroutineScope =
        CoroutineScope(scope.coroutineContext + SupervisorJob(scope.coroutineContext[Job]))

    /** The transport-events collector; ends only with [close]. */
    private var eventsJob: Job? = null

    private var rssiJob: Job? = null
    private var downloadStallJob: Job? = null
    private var activeDownload: ActiveDownload? = null

    private class ActiveDownload(
        val filename: String,
        val expectedSize: Int,
        val result: CompletableDeferred<DownloadResult>,
    ) {
        val buffer = ByteArrayOutputStream()
    }

    // ─────────────────────────────────────────────────────────────────────
    // Lifecycle
    // ─────────────────────────────────────────────────────────────────────

    /**
     * Drive the connect choreography.  The op ORDER is the iOS contract:
     *
     *   connect → MTU 517 → CCCD telemetry → **time sync (cmd 9) the instant
     *   the command char is usable — BEFORE the file_ops / file_transfer
     *   CCCDs** → CCCD file_ops → CCCD file_transfer → RSSI ticker →
     *   1.0 s delay → requestConfig (cmd 20) → cmd 45 focus re-pin when this
     *   is a base station with a seeded focus pin (#390: the BS keeps the pin
     *   in RAM only, so every (re)connect must re-assert it).
     *
     * (iOS: didDiscoverCharacteristics loop + the 1.0 s asyncAfter block.)
     */
    public fun start(): Job {
        check(!started) { "DeviceSession.start() may only be called once" }
        started = true
        // The TRANSPORT IS ALREADY CONNECTED by contract: the fleet owns
        // connect() (iOS parity — CBCentralManager connects, BLEDevice never
        // does).  Double-connecting here raced/violated the transport
        // contract (Phase 2 review finding).  Standalone users (replay
        // feeds, tests) must connect the transport before start().
        // Subscribe first so no event can be dropped.  transport.events is a
        // MutableSharedFlow that never completes, so this collector only ends
        // when the session scope is cancelled by close() (#838 item 6) — it
        // used to be launched on the app-lifetime scope with its Job
        // discarded, which is what kept every past session alive.
        eventsJob = sessionScope.launch { transport.events.collect { onTransportEvent(it) } }
        return sessionScope.launch {
            // #1066: the choreography is no longer all-or-nothing. Four of
            // these steps can throw (requestMtu and the three CCCDs), and a
            // throw used to abandon every step after it while _isConnected had
            // already been set true on the first line — a silent "Connected"
            // session with no notifications and no readback, which nothing
            // retries because the link is up. iOS subscribes each
            // characteristic independently in its discovery callback, never
            // requests an MTU, and fires its readback from an unconditional
            // asyncAfter, so one failed subscription costs only that
            // characteristic. Same shape here, with one exception: TELEMETRY
            // is load-bearing, so if it fails we drop the transport and let
            // FleetManager's ladder rebuild the link rather than sit in a
            // half-connected state.
            //
            // A bigger MTU is an optimisation — never worth the telemetry
            // subscription.
            runCatching { transport.requestMtu(REQUESTED_MTU) }
            val telemetryUp = runCatching {
                transport.enableNotifications(TrCharacteristic.TELEMETRY)
            }.isSuccess
            if (!telemetryUp) {
                // Not connected in any useful sense; the ladder takes over.
                runCatching { transport.disconnect() }
                return@launch
            }
            _isConnected.value = true
            // Time sync FIRST — the firmware stamps log/file timestamps from
            // it, so it must land before anything else can start file I/O.
            sendTimeSyncNow()
            // File transfers are the only thing these two carry: losing one
            // must not cost telemetry, the readback or the focus pin.
            runCatching { transport.enableNotifications(TrCharacteristic.FILE_OPS) }
            runCatching { transport.enableNotifications(TrCharacteristic.FILE_TRANSFER) }
            startRssiTicker()
            // A board with an owner says nothing until it is asked again when
            // its hello was missed, and then drops the link.
            sessionScope.launch {
                delay(ASK_FOR_HELLO_MS)
                val isSilent = owner.hello == null && !_hasReceivedTelemetry.value && _identity.value.unitId.isEmpty()
                if (_isConnected.value && isSilent) writeCommand(Commands.ownerProof())
            }
            delay(CONNECT_CONFIG_DELAY_MS)
            connectReadback()
        }
    }

    private suspend fun connectReadback() {
        owesReadback = !owner.isLetIn
        if (owesReadback) return
        writeCommand(Commands.bare(BleCommandId.REQUEST_CONFIG))
        val focus = _focusRocketId.value
        if (isBaseStation && focus != null) {
            writeCommand(Commands.setFocusRocket(focus))
        }
        // The phone's region, if a location update already noted one
        // while the link was coming up (cmd 86 is not saved).
        _phoneRegionCell.value?.let { reportPhoneRegion(it) }
    }

    private fun onOwnerHello(hello: OwnerHello) {
        val wasIn = owner.isLetIn
        owner.hello = hello
        owner.changePending = false
        owner.given?.let { if (hello.hasOwner && hello.isOpen) owner.entry = it }
        owner.given = null
        if (!hello.hasOwner) owner.entry = null
        if (!owner.isLetIn) {
            ownerEvents?.boardWantsCode(this, hello)
            return
        }
        if (!wasIn) {
            // The board took none of what was sent before the proof.
            sessionScope.launch {
                phoneRegionSent = null
                sendTimeSyncNow()
                if (owesReadback) connectReadback()
            }
        }
        ownerEvents?.boardLetIn(this, hello)
    }

    /**
     * Release this session for good: cancel every coroutine it started.
     *
     * Called by FleetSessionFactory.close when the connection drops
     * (FleetManager.handleDisconnect). Idempotent, and safe on a session that
     * was never started. A closed session is finished — FleetManager builds a
     * new one on the next connect and never revives this one.
     */
    public fun close() {
        // #1053: run the per-connection teardown HERE, not from the transport
        // event. FleetManager registers its disconnect watcher UNDISPATCHED
        // before connect(), so it takes slot 0 on the transport's SharedFlow
        // and its handleDisconnect closes this session — cancelling
        // sessionScope — before this session's own (later, plain-launch)
        // collector is resumed. onDisconnect() was therefore unreachable in
        // production: a drop mid-download left the suspended caller waiting
        // forever, the announcer kept its one-shot flags, and isConnected
        // stayed true. Idempotent and safe on a session that never started;
        // completing the download's deferred still works after the cancel
        // because the awaiting coroutine lives on the fleet scope. The
        // TransportEvent.Disconnected route stays for standalone/replay users
        // that have no fleet watcher.
        onDisconnect()
        sessionScope.cancel()
    }

    /**
     * When this link dropped by itself ([LostLink]), null for any other.  The
     * dashboard goes on showing what it said last.
     */
    public var droppedAtMs: Long? = null
        private set

    /** The pyro triggers for those cards: the drop clears [rocketConfig]. */
    public var configBeforeDrop: RocketConfig? = null
        private set

    /**
     * [close], for a link that dropped by itself.  Voice keeps the state of the
     * flight, which a disconnect of the user's clears: the base station may be
     * back in seconds, and a launch position taken again in the air would make
     * every spoken distance wrong.  A new flight clears it anyway.
     */
    public fun drop(nowMs: Long) {
        droppedAtMs = nowMs
        configBeforeDrop = _rocketConfig.value
        telemetryAnnouncer = null
        close()
        recomputeEffective()
    }

    /**
     * Wipe exactly what iOS `onDisconnect()` wipes.  NOT wiped (also exactly
     * like iOS): telemetry mirror, identity, remote-rocket roster, scan
     * results, storage stats, otaStatus, IMU orientation name and mode (its
     * #1629 code is wiped), focus pin.
     */
    private fun onDisconnect() {
        // The board may still take what it was sent. Only from a link that was
        // up, so the second call has nothing to say, and only for a board that
        // said which one it is.
        val unitId = _identity.value.unitId
        if (_isConnected.value && unitId.isNotEmpty()) {
            _settingsLink.value.leftOpen?.let { leftOpenSettings.keep(unitId, it) }
        }
        _isConnected.value = false
        phoneRegionSent = null
        rssiJob?.cancel()
        rssiJob = null
        _connectedRssi.value = null
        _files.value = emptyList()
        _currentPage.value = 0
        _hasMoreFiles.value = false
        clearSimBannerNow()
        // #1084: this app can no longer stop a running ground test, so it must
        // not keep offering to. iOS drops the flag with the BLEDevice.
        _groundTestActive.value = false
        _startRefusal.value = null
        // A scan's result cannot come over a link that is gone.
        scanGeneration += 1
        _isScanning.value = false
        _scanProblem.value = null
        clearPoweringOnNow()
        _powerOff.value = PowerOffWatch()
        _rocketConfig.value = null
        othersOnChannel = RadioLines.OthersOnChannel()
        endFrequencyMove()
        transmitSlotsTurnedOn = false
        _settingsLink.value = SettingsLink()
        // iOS equivalent is implicit: BLEDevice is recreated per connection,
        // taking its contTestPendingUntil map with it.
        _contTestPendingUntil.value = emptyMap()
        // Stale REVIEW must not bleed across sessions (#96); the FC
        // republishes IDLE on reconnect anyway.
        _magCalStatus.value = null
        _sensorCalStatus.value = null
        // #1600: "a 0xD0 frame since it connected" is what picks command 75
        // over 21, and the rocket on the next connection may have been
        // reflashed.  iOS gets the same from a BLEDevice per connection.
        _padCalStatus.value = null
        _rawNavStatus.value = null
        // A new connection is asked again: the rocket may have been
        // reflashed, or be another one.
        ionoOfferedDay = 0
        // #1629: the stored offset belongs to the board on THIS link; the
        // next connection may be another board, or this one reflashed.  So
        // does the mounting code the live face hint turns lx/ly/lz with.
        _accelCalStatus.value = null
        _sdrAlignStatus.value = null
        _gnssSignals.value = GnssSignalHistory()
        _gnssSignalsL5.value = GnssSignalHistory()
        _calibration.value = BoardCalibration()
        magCalReadUntilMs = 0L
        calibrationRequested = false
        lastRailOn = false
        _imuOrientationCode.value = null
        _imuOrientationQuat.value = null
        // #435: per-connection live state — a stale echo could "confirm" a
        // send made over a new connection to a rebooted FC.
        _flightStabilizationEcho.value = null
        // Power state unknown again until the next session's first frame (#377).
        _hasReceivedTelemetry.value = false
        // Stop mid-utterance speech + clear one-shot flags (iOS onDisconnect
        // does the same).  The previous-frame snapshot survives inside the
        // announcer, so edges that already fired don't replay on reconnect.
        // Not by a direct rocket that was never called out: the announcer still
        // has the flight of a base station that may come back.
        if (isBaseStation || voiceStreamRocketId != null) telemetryAnnouncer?.reset()
        // Fail any in-flight download (the transport can't deliver more
        // chunks; the suspended caller must not hang forever).
        downloadStallJob?.cancel()
        downloadStallJob = null
        activeDownload?.let { d ->
            activeDownload = null
            _downloadState.value = DownloadProgress()
            d.result.complete(DownloadResult.Disconnected)
        }
        setSendsFile(false)
    }

    // ─────────────────────────────────────────────────────────────────────
    // Transport event routing
    // ─────────────────────────────────────────────────────────────────────

    private fun onTransportEvent(event: TransportEvent) {
        when (event) {
            is TransportEvent.Connected -> {
                _isConnected.value = true
                if (event.mtu > 0) _negotiatedMtu.value = event.mtu
            }
            is TransportEvent.MtuChanged -> if (event.mtu > 0) _negotiatedMtu.value = event.mtu
            is TransportEvent.Disconnected -> onDisconnect()
            is TransportEvent.Rssi -> _connectedRssi.value = event.dbm
            is TransportEvent.WriteCompleted -> Unit
            is TransportEvent.Notification -> when (event.char) {
                TrCharacteristic.TELEMETRY -> onTelemetryFrame(event.bytes)
                TrCharacteristic.FILE_OPS -> onFileOpsFrame(event.bytes)
                TrCharacteristic.FILE_TRANSFER -> onFileChunk(event.bytes)
                TrCharacteristic.COMMAND -> Unit
            }
        }
    }

    // ─────────────────────────────────────────────────────────────────────
    // Telemetry characteristic (JSON demux ladder)
    // ─────────────────────────────────────────────────────────────────────

    private fun onTelemetryFrame(bytes: ByteArray) {
        when (val msg = TelemetryDispatch.parse(bytes)) {
            is TelemetryCharMessage.Config -> {
                _rocketConfig.value = msg.msg.applyTo(_rocketConfig.value)
                updateSettingsLink { it.withMainReport(msg.msg.applyTo(it.report)) }
                // The base station is on the new channel: the move is over.
                _frequencyMove.value?.let {
                    if (ScanChannelPick.sameChannel(it.targetMHz, _rocketConfig.value?.loraFreqMHz)) endFrequencyMove()
                }
                turnTransmitSlotsOnIfOff()
                // iOS calls triggerAutoChannelSelectIfNeeded() here — a
                // deliberate no-op since #136; not ported.
            }
            is TelemetryCharMessage.ConfigPyro -> {
                _rocketConfig.value = msg.msg.applyTo(_rocketConfig.value)
                updateSettingsLink { it.withPyroReport(msg.msg.applyTo(it.report)) }
            }
            is TelemetryCharMessage.ConfigPyroLim -> {
                _rocketConfig.value = msg.msg.applyTo(_rocketConfig.value)
                updateSettingsLink { it.withPyroLimitsReport(msg.msg.applyTo(it.report)) }
            }
            // The battery type rides in it, so the settings sync hears it too.
            is TelemetryCharMessage.ConfigRegion -> onReport { msg.msg.applyTo(it) }
            // #915: a malformed frame leaves the group as it was — "not
            // reported" — rather than applying half of it as verified.
            is TelemetryCharMessage.ConfigServo -> msg.extras?.let { e -> onReport { it.copy(servoExtras = e) } }
            is TelemetryCharMessage.ConfigGuid ->
                msg.extras?.let { e -> onReport { it.copy(flightStabilizationExtras = e) } }
            is TelemetryCharMessage.ConfigTilt ->
                msg.tilt?.let { t -> onReport { it.copy(flightStabilizationTilt = t) } }
            is TelemetryCharMessage.ConfigRoll -> msg.waypoints?.let { w -> onReport { it.copy(rollWaypoints = w) } }
            is TelemetryCharMessage.ConfigIdentity -> onConfigIdentity(msg.msg)
            is TelemetryCharMessage.FcIdentity -> {
                // #773 step 2: the board revisions ride the same message. Each
                // is folded in only when present, so an OC that predates them
                // leaves the previous value alone rather than clearing it.
                val cur = _identity.value
                // The receiver: "" (none came up) clears it, which the board
                // revisions never do; an OC without the key leaves it alone.
                val gnss = msg.msg.fcGnss
                _identity.value = cur.copy(
                    fcFirmwareVersion = msg.msg.fcFirmwareVersion ?: cur.fcFirmwareVersion,
                    fcBoardRev = msg.msg.fcBoardRev ?: cur.fcBoardRev,
                    ocBoardRev = msg.msg.ocBoardRev ?: cur.ocBoardRev,
                    fcGnss = if (gnss != null) gnss.ifEmpty { null } else cur.fcGnss,
                    // Absent is "does not say", and replaces what an earlier
                    // message said: the flight computer behind the relay may
                    // have changed.
                    ocImageConfirmed = msg.msg.ocImageConfirmed,
                    fcImageConfirmed = msg.msg.fcImageConfirmed,
                )
                recordFlightComputerIdentity()
            }
            is TelemetryCharMessage.ImuOrient -> onImuOrient(msg.msg)
            is TelemetryCharMessage.GuidTarget -> {
                _flightStabilizationEcho.value = msg.echo
                _echoFrames.tryEmit(msg.echo)
            }
            is TelemetryCharMessage.Telemetry -> onTelemetry(msg.data)
            is TelemetryCharMessage.Unknown -> Unit   // iOS logs and discards
        }
    }

    /** A frame of the config report (#915): [edit] in the readback and in [settingsLink]'s copy of it. */
    private fun onReport(edit: (RocketConfig) -> RocketConfig) {
        _rocketConfig.value = edit(_rocketConfig.value ?: RocketConfig())
        updateSettingsLink { it.copy(report = edit(it.report ?: RocketConfig())) }
    }

    /** #968: synthesizes the latched past-apogee phase bit. */
    private val pastApogeeLatch = PastApogeeLatch()

    private fun onTelemetry(raw: TelemetryData) {
        // #968: the wire carries only the LIVE apogee votes, which clear below
        // ~15 m AGL. Latch the phase here, at the single entry point, so every
        // consumer downstream sees one consistent answer.
        val data = pastApogeeLatch.apply(raw)
        // #377: the flags are now confirmed — flips exactly once per session.
        val isFirstFrame = !_hasReceivedTelemetry.value
        if (isFirstFrame) _hasReceivedTelemetry.value = true
        if (_sendsFile.value && ++framesSincePiece == 2) setSendsFile(false)
        lastTelemetryAtMs = clock()
        if (data.tier1Trimmed) lastTier1TrimmedAtMs = lastTelemetryAtMs   // #1085
        refreshTelemetryAge()   // #1060: zero now, and ageing from here
        if (isBaseStation) {
            _baseBattery.value = _baseBattery.value.noting(data.bsSoc, data.bsCurrent, data.fieldsTrimmed)
        }

        // Relayed via base station → route to the roster; only the FOCUSED
        // rocket mirrors into this session's own telemetry (#390).
        val rid = data.sourceRocketId
        othersOnChannel.report(data.netidDrops, othersChannel, clock() / 1000.0)
        if (rid != null && rid > 0 && isBaseStation) {
            val now = clock()
            // #1036: the base station re-pushes the focused rocket's CACHED
            // frame every 2 s and tags it STALE once the underlying LoRa packet
            // is older than 3 s — but the re-push still carries the rocket id.
            // Stamping lastSeen off it made every "is the rocket still there"
            // age bounded by that 2 s period, so it could never cross a 3 s
            // threshold for as long as the base station held the slot, and the
            // slots are never released. A rocket that has gone off the air
            // stays "heard just now" forever.
            //
            // So the frame is still ADOPTED — the cached values should keep
            // rendering — but it does not refresh the clock that answers "when
            // did we last actually hear this rocket". A missing "ds" decodes as
            // live (TelemetryData.kt), so older base-station firmware stamps
            // exactly as it does today. iOS carries the identical guard in
            // RemoteRocket.updateTelemetry; the two must not diverge.
            val heardNow = data.dataStatus == TelemetryData.DataStatus.LIVE
            val existing = remoteMap[rid]
            // This rocket's previous frame: the edge reference if voice hands
            // over to it on this one.
            val priorFrame = existing?.telemetry
            remoteMap[rid] = if (existing != null) {
                // #1650: the relayed name feeds the two-rockets-under-one-ID
                // check before the copy (iOS RemoteRocket.updateTelemetry).
                existing.noteRelayedName(data.sourceUnitName, now).copy(
                    telemetry = data,
                    // iOS RemoteRocket.updateTelemetry guards !name.isEmpty —
                    // an empty relayed name never clobbers a learned one.
                    unitName = data.sourceUnitName?.takeIf { it.isNotEmpty() }
                        ?: existing.unitName,
                    lastSeenMs = if (heardNow) now else existing.lastSeenMs,
                    recentFrames = if (heardNow) existing.recentFrames.plus(now, data.state)
                    else existing.recentFrames,
                )
            } else {
                RelayedRocket(
                    rocketId = rid,
                    unitName = data.sourceUnitName ?: "",
                    telemetry = data,
                    // First sighting. A stale re-push says how old its packet
                    // is, so the rocket was last heard that long ago, not now
                    // (#2157, T05-S1): a phone that connects while a rocket is
                    // silent showed it as just heard. The guard above holds it.
                    lastSeenMs = data.heardAtMs(now),
                )
            }
            _remoteRockets.value = remoteMap.values.toList()

            // #140: record the fix for EVERY relayed rocket, keyed by the
            // BS's OWN network id (it only forwards its own network) —
            // rocket ids are only unique per network (#390).
            val fix = onRocketFix?.invoke(
                data, RocketKey(_identity.value.networkId ?: 0, rid))

            // #390: sticky first-heard focus — the user (or the fleet re-seed)
            // switches it, and since #1052 a DANGLING pin heals itself: once the
            // grace window has passed, a pinned rocket that has been silent for
            // FOCUS_PIN_STALE_AFTER_MS loses focus to the rocket being relayed
            // now. iOS BLEDevice does exactly this; without it the app pushed
            // the stale pin as cmd 45 on every reconnect, which DISABLES the
            // base station's own 30 s auto-fallback — nothing below the app
            // could recover either, and the flight was watched on the wrong
            // rocket. Both guards are load-bearing (see shouldHealFocusPin).
            if (_focusRocketId.value == null) {
                _focusRocketId.value = rid
                focusPinGraceUntilMs = now + FOCUS_PIN_GRACE_MS
                onAutoFocus?.invoke(rid)
            } else if (shouldHealFocusPin(rid, now)) {
                applyFocus(rid)
            }
            if (rid == _focusRocketId.value) {
                _telemetry.value = data
                // Mirror the latched fix only when non-null — a GPS-less
                // packet must not blank the marker (#140).
                if (fix != null) _lastValidRocketFix.value = fix
            }
            // The relayed JSON carries the full rocket state. Without this,
            // voice callouts only fire when paired directly to the rocket,
            // never during a real flight (#138). One rocket only (#390), and
            // that rocket is the one on screen, which is usually but not
            // always the focused one (VoiceRocketPolicy).
            val voice = chooseVoiceRocket(now)
            _voiceRocketId.value = voice
            val announcer = telemetryAnnouncer
            if (announcer != null && rid == voice) {
                val following = voiceStreamRocketId ?: announcer.streamRocketId
                if (following != null && following != rid) announcer.followStream(priorFrame)
                voiceStreamRocketId = rid
                announcer.streamRocketId = rid
                announcer.processTelemetry(data)
            }
            // #1061: the sim latch has to see RELAYED frames too. It sat
            // below the `return` above, so on a base-station link it never
            // advanced — the banner it drives could never clear itself, which
            // is why the latch's one consumer was hidden on BS links rather
            // than shown. Run it on the focused rocket's frames here.
            if (rid == _focusRocketId.value) {
                advanceSimLatch(data)
                refreshRelayOrders()
            }
            recomputeEffective()
            return
        }

        advanceSimLatch(data)
        val before = if (isFirstFrame) null else _telemetry.value
        _telemetry.value = data
        // #159: the rocket finished flushing and powered on — drop the busy
        // state (guarded inside clearPoweringOn via StateFlow dedup).
        if (data.pwrPinOn && _poweringOn.value) clearPoweringOnNow()
        _powerOff.value = _powerOff.value.frame(data, isBusyWithFile, clock())
        // #1629: the flight computer answers the calibration reads; with its
        // rail off at connect they may never have reached it.  Ask again when
        // it comes up, if anything is still unanswered.
        if (data.pwrPinOn && !lastRailOn && calibrationRequested) {
            val c = _calibration.value
            if (c.mag == null || c.accel == null || c.gyro == null) requestCalibrationStatus()
        }
        lastRailOn = data.pwrPinOn
        // #140 direct path: record + mirror using this device's own identity.
        // Skip when rocketId is unset so a BS-self packet (no source rocket
        // id, falls through to here) can't blank a relay-mirrored fix.
        val id = _identity.value
        val ownRid = id.rocketId
        if (ownRid != null && ownRid > 0) {
            onRocketFix?.invoke(data, RocketKey(id.networkId ?: 0, ownRid))
                ?.let { _lastValidRocketFix.value = it }
        }
        // BS-self frames dispatch to voice from here (iOS parseTelemetryData's
        // fall-through path).
        if (isBaseStation) telemetryAnnouncer?.processTelemetry(data) else callOutSimulatedFlight(data, before)
        recomputeEffective()
        onOwnTelemetry?.invoke()
    }

    /**
     * Over a rocket's own link only a simulated flight is called out: it never
     * leaves the bench, where a real one leaves Bluetooth range at launch
     * ([FleetManager.voiceDevice]). Every other frame is kept from the
     * announcer, which may still be in the middle of a flight that a base
     * station hears.
     *
     * [before] is this link's frame before, null on the first. The first frame
     * after the simulation goes too: it ends what was still to be said.
     */
    private fun callOutSimulatedFlight(frame: TelemetryData, before: TelemetryData?) {
        val announcer = telemetryAnnouncer ?: return
        val wasSimulated = before?.simActive == true
        if (!frame.simActive && !wasSimulated) return
        val rid = _identity.value.rocketId ?: 0
        val goesOn = before == null || wasSimulated
        if (!goesOn || (voiceStreamRocketId ?: announcer.streamRocketId) != rid) announcer.followStream(before)
        voiceStreamRocketId = rid
        announcer.streamRocketId = rid
        announcer.processTelemetry(frame)
    }

    private fun onConfigIdentity(msg: ConfigIdentityMsg) {
        val cur = _identity.value
        val next = cur.copy(
            unitId = msg.unitId ?: cur.unitId,
            unitName = msg.unitName ?: cur.unitName,
            networkId = msg.networkId ?: cur.networkId,
            rocketId = msg.rocketId ?: cur.rocketId,
            // iOS `BLEDeviceType(rawValue: dt) ?? deviceType`: "?" is a VALID
            // raw value and sets UNKNOWN; only unrecognized strings keep the
            // previous type.
            deviceType = msg.deviceType?.let { BleDeviceType.fromRaw(it) } ?: cur.deviceType,
            firmwareVersion = msg.firmwareVersion ?: cur.firmwareVersion,
        )
        // Before anyone is told which board this is: from then on it is synced.
        if (cur.unitId.isEmpty() && next.unitId.isNotEmpty()) {
            leftOpenSettings.take(next.unitId)?.let { left -> updateSettingsLink { it.withLeftOpen(left) } }
        }
        _identity.value = next
        recomputeEffective()
        turnTransmitSlotsOnIfOff()   // its config came first, maybe before its type was known
        // #1629: a rocket's calibration is read once its role is known — a
        // base station has no sensors to calibrate and no handler for these.
        if (!calibrationRequested && next.deviceType == BleDeviceType.ROCKET) {
            calibrationRequested = true
            requestCalibrationStatus()
        }
        // #1041: hand the readback to the fleet, which updates ITS record (the
        // one voice routing and the foreground-BS pick read — frozen at the
        // connect-time guess before this) and folds into the registry. Only a
        // fleet-less session (standalone/replay) folds into the registry here.
        val fleetHook = onIdentity
        if (fleetHook != null) {
            fleetHook(msg, this)
        } else {
            // (iOS: fleet?.knownDevices.deviceDidReportIdentity; empty-uid
            // guard is in the store.)
            knownDevices?.deviceDidReportIdentity(
                unitID = next.unitId,
                name = next.unitName,
                deviceType = next.deviceType,
                networkID = next.networkId,
                rocketID = next.rocketId,
                pusher = this,
                firmware = msg.firmwareVersion,
            )
        }
        // An fc_identity that beat this readback had no record to land in.
        if (fcIdentityAwaitingRegistry) recordFlightComputerIdentity()
        ownerEvents?.takeOwnerStep(this)
    }

    /** Set while an fc_identity has arrived before the config_identity that names this board's record. */
    private var fcIdentityAwaitingRegistry = false

    /**
     * #1676: keep the registry's firmware/board copy current, so a section for
     * this rocket heard later through a base station can still name them (iOS
     * `recordFlightComputerIdentity`).
     */
    private fun recordFlightComputerIdentity() {
        val id = _identity.value
        if (id.unitId.isEmpty()) {
            fcIdentityAwaitingRegistry = true
            return
        }
        fcIdentityAwaitingRegistry = false
        knownDevices?.deviceDidReportFlightComputer(
            unitID = id.unitId,
            fcFirmware = id.fcFirmwareVersion,
            fcBoard = id.fcBoardRev,
            ocBoard = id.ocBoardRev,
        )
    }

    private fun onImuOrient(msg: ImuOrientMsg) {
        msg.name?.let { _imuOrientationName.value = it }
        msg.mode?.let { _imuOrientationMode.value = it }
        msg.code?.let { _imuOrientationCode.value = it }
        // Each message says whether it carries the rotation: an older out
        // computer's never does, and a stale one must not outlive a re-rack.
        _imuOrientationQuat.value = msg.quat
        // iOS caches "set" into rocketConfig ONLY when a config already
        // exists (`if let set..., var cfg = rocketConfig`).
        val setting = msg.setting ?: return
        _rocketConfig.value?.let { _rocketConfig.value = it.copy(imuOrientSetting = setting) }
        updateSettingsLink { it.copy(report = (it.report ?: RocketConfig()).copy(imuOrientSetting = setting)) }
    }

    // ─────────────────────────────────────────────────────────────────────
    // File-ops characteristic (binary discriminator demux)
    // ─────────────────────────────────────────────────────────────────────

    private fun onFileOpsFrame(bytes: ByteArray) {
        when (val msg = FileOpsDispatch.parse(bytes)) {
            is FileOpsMessage.Scan -> {
                _scanSamples.value = msg.result.samples
                _isScanning.value = false
                _scanProblem.value = null
                // (iOS pendingAutoApply flow is dead since #136 — not ported.)
            }
            FileOpsMessage.ScanFailed -> {   // #385
                _isScanning.value = false
                _scanProblem.value = ScanStart.NO_RESULT
            }
            is FileOpsMessage.MagCal -> {
                _magCalStatus.value = msg.status
                _magCalFrames.tryEmit(msg.status)
                noteMagCalStatus(msg.status)
            }
            is FileOpsMessage.SensorCal -> {
                _sensorCalStatus.value = msg.status
                _sensorCalFrames.tryEmit(msg.status)
                foldCalibration(BoardCalibration(gyro = msg.status.valid))
            }
            is FileOpsMessage.RawNav -> _rawNavStatus.value = msg.status
            is FileOpsMessage.PadCal -> {
                val firstOfConnection = _padCalStatus.value == null
                _padCalStatus.value = msg.status
                offerIonosphere(msg.status.ionoGpsDay, firstOfConnection)
            }
            is FileOpsMessage.AccelCal -> {
                _accelCalStatus.value = msg.status
                _accelCalFrames.tryEmit(msg.status)
                foldCalibration(
                    BoardCalibration(accel = msg.status.stored, highGAligned = msg.status.highG?.stored),
                )
            }
            is FileOpsMessage.SdrAlign -> {
                _sdrAlignStatus.value = msg.status
                _sdrAlignFrames.tryEmit(msg.status)
            }
            is FileOpsMessage.GnssSats ->
                if (msg.l5) {
                    _gnssSignalsL5.value = _gnssSignalsL5.value.add(msg.report, clockSeconds())
                } else {
                    _gnssSignals.value = _gnssSignals.value.add(msg.report, clockSeconds())
                }
            is FileOpsMessage.RocketStorage -> _rocketStorage.value = msg.stats
            is FileOpsMessage.BsStorage -> _bsStorage.value = msg.stats
            is FileOpsMessage.PyroRefusal -> foldPyroRefusal(msg.cmd, msg.channel, msg.reason)
            is FileOpsMessage.StartRefused -> foldStartRefusal(msg.cmd, msg.reason)
            is FileOpsMessage.RestoredFlightAnswer ->
                _restoredFlightAnswer.value = RestoredFlight.Answer.Board(msg.result).takeIf { msg.result != 3 }
            is FileOpsMessage.Owner -> onOwnerHello(msg.hello)
            is FileOpsMessage.Ota -> _otaStatus.value = msg.status
            is FileOpsMessage.FileList -> {
                _files.value = msg.page.files
                // #1144: "a full page means there is another" is only correct
                // against the size of a full page from THIS board. The decoder
                // cannot know it — it sees JSON, not the request — so apply it
                // here, where the request was made. Comparing against a
                // hardcoded 5 would stop paging early on a small-MTU link
                // (3/page never equals 5), which is what starting the
                // yardstick at 5 did until #2210.
                largestPageServed = FilePageNavigator.observePageSize(
                    largestPageServed, msg.page.files.size)
                val full = FilePageNavigator.fullPageSize(askedPerPage, largestPageServed)
                _filePageSize.value = full
                _hasMoreFiles.value = msg.page.copy(pageSize = full).hasMore
                // #2210: after the page is taken in whole, for who waits for it.
                _fileListsTakenIn.update { it + 1 }
            }
            null -> Unit   // malformed non-scan frame: silently dropped
        }
    }

    // ─────────────────────────────────────────────────────────────────────
    // File list / delete
    // ─────────────────────────────────────────────────────────────────────

    /**
     * iOS requestFileList: write `[2, page]`, then 0.5 s later EXPLICITLY
     * READ the file_ops characteristic (the list rides a read, not a
     * notification, on this path) and parse it through the same demux.
     */
    /**
     * #1144: the page size travels with the request, derived from the MTU this
     * session negotiated. What the device SERVES is tracked separately in
     * [largestPageServed] — the byte is a request, and a device predating #1144
     * ignores it — because that is what "is this page full" must be judged
     * against.
     */
    private var askedPerPage: Int = FilePageNavigator.FILES_PER_PAGE
    private var largestPageServed: Int = 0

    /**
     * How many entries a full page of this board's list has
     * ([FilePageNavigator.fullPageSize]): what the page count of a rocket's
     * list is taken in.
     */
    private val _filePageSize = MutableStateFlow(FilePageNavigator.FILES_PER_PAGE)
    public val filePageSize: StateFlow<Int> = _filePageSize.asStateFlow()

    /**
     * How many lists this session has taken in (#2210). [files] says nothing
     * when a page has the same files as the one before it, so who waits for
     * an answer to [requestFileList] waits for this.
     */
    private val _fileListsTakenIn = MutableStateFlow(0)
    public val fileListsTakenIn: StateFlow<Int> = _fileListsTakenIn.asStateFlow()

    /**
     * Asks for [page] of the list and gives it once the board has answered:
     * [files], with [hasMoreFiles] and [currentPage] set for it. null when no
     * list came within [timeoutMs]. A list the board was asked for just
     * before is taken for this one, as a screen that shows [files] takes it.
     */
    public suspend fun fileListPage(page: Int, timeoutMs: Long = FILE_LIST_ANSWER_MS): List<FileInfo>? {
        val before = _fileListsTakenIn.value
        requestFileList(page)
        return withTimeoutOrNull(timeoutMs) {
            _fileListsTakenIn.first { it != before }
            _files.value
        }
    }

    public fun requestFileList(page: Int = 0) {
        sessionScope.launch {
            // #2210: a rocket's entry can carry a flight ID and is wider than
            // a base station's, so a rocket is asked for a shorter page.
            val perPage = FilePageNavigator.perPageForMtu(_negotiatedMtu.value, isBaseStation)
            askedPerPage = perPage
            if (!writeCommand(Commands.fileList(page, perPage))) return@launch
            _currentPage.value = page
            launch {
                delay(FILE_LIST_READ_DELAY_MS)
                val bytes = runCatching { transport.read(TrCharacteristic.FILE_OPS) }
                    .getOrNull() ?: return@launch
                onFileOpsFrame(bytes)
            }
        }
    }

    /** cmd 3 + optimistic local removal (iOS deleteFile). */
    public fun deleteFile(filename: String) {
        sessionScope.launch {
            if (!writeCommand(Commands.fileDelete(filename))) return@launch
            _files.value = _files.value.filterNot { it.name == filename }
        }
    }

    /**
     * Bulk delete (#634) — the Kotlin twin of iOS `deleteFiles`, which is
     * likewise a loop rather than a bulk wire command; the firmware has no
     * multi-delete opcode.
     *
     * Issued from ONE coroutine so the writes go out in the caller's order and
     * the op queue serialises them, instead of N racing coroutines landing in
     * arbitrary order.  A failed write stops the run rather than pressing on:
     * the usual cause is the link dropping, and continuing would optimistically
     * strip rows for files still on the board.
     */
    public fun deleteFiles(filenames: List<String>) {
        if (filenames.isEmpty()) return
        sessionScope.launch {
            for (name in filenames) {
                if (!writeCommand(Commands.fileDelete(name))) return@launch
                _files.value = _files.value.filterNot { it.name == name }
            }
        }
    }

    // ─────────────────────────────────────────────────────────────────────
    // Download engine
    // ─────────────────────────────────────────────────────────────────────

    /**
     * Download a file over the file_transfer characteristic and return the
     * assembled bytes (or a typed failure — iOS returns nil for all of
     * them).  Chunk semantics are EXACTLY the iOS `handleFileChunk` engine:
     *
     *  - chunks are `[offset u32 LE][len u16 LE][flags u8][data]`.  The
     *    offset is CHECKED (#854, following iOS #832): on a data chunk it is
     *    the position that data belongs at, so a gap fails the download
     *    instead of splicing; on the EOF chunk it carries the device's own
     *    bytes_sent, which is checked against what arrived;
     *  - short against the listing size: on the stall path that is
     *    [DownloadResult.Incomplete]; on the EOF path (every chunk contiguous,
     *    the EOF's byte count equal to what arrived) the device sent exactly
     *    these bytes and called the file complete, so it is a
     *    [DownloadResult.Success] whose [DownloadResult.Success.listedSize]
     *    says how many the listing promised — out-computer firmware before
     *    the byte-exact stream left out stored bytes outside whole log frames
     *    (iOS completeDownload, same rule);
     *  - `flags & 0x01` = EOF, `flags & 0x02` = ABORT.  EOF|ABORT (#526)
     *    fails the download outright — the bytes are a truncated fragment;
     *  - every non-EOF chunk re-arms a 3 s stall timer; the first may take
     *    30 s, since the board does what it was told before.  On stall: nothing
     *    at all → [DownloadResult.NoAnswer], never an empty file; shortfall
     *    against a known expected size → [DownloadResult.Incomplete];
     *    otherwise the transfer completes with what arrived (legacy
     *    firmware sends no EOF at all — the stall IS its completion path;
     *    an unknown expected size also completes, matching iOS);
     *  - a duplicate EOF after completion is ignored (no active download);
     *  - [DownloadResult.Busy] while the board still sends a file given up
     *    ([sendsFile]): it would get to this one only then, and its pieces
     *    would be taken for this one's.
     *
     * Expected size comes from the current [files] list entry (>0), else 0.
     */
    public suspend fun downloadFile(filename: String): DownloadResult {
        if (!_isConnected.value) return DownloadResult.NotConnected
        if (activeDownload != null || _sendsFile.value) return DownloadResult.Busy
        val expected = _files.value.firstOrNull { it.name == filename }
            ?.size?.takeIf { it > 0 }?.toInt() ?: 0
        val d = ActiveDownload(filename, expected, CompletableDeferred())
        activeDownload = d
        _downloadState.value =
            DownloadProgress(filename = filename, progress = 0.0, active = true, totalBytes = expected.toLong())
        setSendsFile(true)
        limitDownload(FIRST_PIECE_MS)
        if (!writeCommand(Commands.fileDownload(filename))) {
            cancelStallTimer()
            activeDownload = null
            _downloadState.value = DownloadProgress()
            return DownloadResult.NotConnected
        }
        return d.result.await()
    }

    /** The flag of a running download alone, for the shared settings cases: their boards have no files. */
    internal fun setDownloading(active: Boolean) {
        _downloadState.value = DownloadProgress(active = active)
    }

    private fun onFileChunk(data: ByteArray) {
        if (data.size < CHUNK_HEADER_SIZE) return // malformed: ignored, timer untouched
        val flags = data[6].toInt() and 0xFF
        val isEof = (flags and 0x01) != 0
        val isAbort = (flags and 0x02) != 0
        setSendsFile(!isEof)
        val d = activeDownload ?: return          // incl. duplicate-EOF tolerance
        // #854/#832: bytes 0-3 are the offset, and they used to be ignored
        // entirely. On a data chunk the offset IS the position that data
        // belongs at, so contiguity is free; on the EOF chunk it carries the
        // device's own bytes_sent. Both were on the wire and thrown away.
        val offset = (data[0].toLong() and 0xFF) or
            ((data[1].toLong() and 0xFF) shl 8) or
            ((data[2].toLong() and 0xFF) shl 16) or
            ((data[3].toLong() and 0xFF) shl 24)
        val length = (data[4].toInt() and 0xFF) or ((data[5].toInt() and 0xFF) shl 8)

        // #526: EOF|ABORT — the device could not finish; fail, save nothing.
        if (isEof && isAbort) {
            cancelStallTimer()
            finishDownload(d, DownloadResult.Aborted, finalProgress = null)
            return
        }

        if (length > 0) {
            if (data.size < CHUNK_HEADER_SIZE + length) {
                // A frame shorter than its own length header used to be
                // dropped in silence, leaving a hole indistinguishable from a
                // clean transfer.
                cancelStallTimer()
                finishDownload(d, DownloadResult.Incomplete, finalProgress = null)
                return
            }
            if (offset != d.buffer.size().toLong()) {
                // A notification dropped AFTER the peripheral queued it — the
                // case the firmware's redundant EOF exists for and cannot
                // itself detect. Appending past it splices the file silently.
                cancelStallTimer()
                finishDownload(d, DownloadResult.Incomplete, finalProgress = null)
                return
            }
            d.buffer.write(data, CHUNK_HEADER_SIZE, length)
        }
        val received = d.buffer.size()
        _downloadState.value = _downloadState.value.copy(
            progress = if (d.expectedSize > 0) minOf(received.toDouble() / d.expectedSize, 1.0) else 0.0,
            receivedBytes = received.toLong(),
        )
        if (isEof) {
            cancelStallTimer()
            // The EOF frame carries the device's bytes_sent; a mismatch means
            // we are missing bytes it believes it sent.
            // The EOF frame may carry DATA as well as the flag, so its offset
            // is that data's position, not the total (the base station's last
            // frame is offset=18190 len=132 for an 18322-byte file). A
            // zero-length EOF has offset == total; offset+length covers both.
            if (offset + length.toLong() != received.toLong()) {
                finishDownload(d, DownloadResult.Incomplete, finalProgress = null)
                return
            }
            _downloadState.value = _downloadState.value.copy(progress = 1.0)
            completeDownload(d, fromStallTimer = false)
        } else {
            limitDownload(DOWNLOAD_STALL_MS)
        }
    }

    /** End the download when no more of the file comes for [ms]. */
    private fun limitDownload(ms: Long) {
        downloadStallJob?.cancel()
        downloadStallJob = sessionScope.launch {
            delay(ms)
            val d = activeDownload ?: return@launch
            completeDownload(d, fromStallTimer = true)
        }
    }

    private fun cancelStallTimer() {
        downloadStallJob?.cancel()
        downloadStallJob = null
    }

    private fun completeDownload(d: ActiveDownload, fromStallTimer: Boolean) {
        cancelStallTimer()
        // #854/#832: short against the listing. Who ended the transfer
        // decides it. The stall timer: the device went quiet and we cannot
        // know what it meant to send — Incomplete. The device's own EOF:
        // onFileChunk only gets here when every chunk was contiguous and the
        // EOF's byte count equals what arrived, so the device sent exactly
        // these bytes and called the file complete. Out-computer firmware
        // before the byte-exact stream (tr_ble::nextSegment) left out stored
        // bytes outside whole log frames — the V5 nose cone's 2026-10-24
        // flight listed 6,901,811 B and sent 6,901,781 — and failing here threw
        // the whole flight away over 30 bytes. Keep it; Success carries the
        // listed size so the caller can say so.
        // Nothing at all is no file, listed or not.
        if (d.buffer.size() == 0 && fromStallTimer) {
            finishDownload(d, DownloadResult.NoAnswer, finalProgress = null)
            return
        }
        val short = d.expectedSize > 0 && d.buffer.size() < d.expectedSize
        if (short && fromStallTimer) {
            finishDownload(d, DownloadResult.Incomplete, finalProgress = null)
            return
        }
        finishDownload(
            d,
            DownloadResult.Success(d.buffer.toByteArray(), listedSize = d.expectedSize),
            finalProgress = 1.0,
        )
    }

    private fun finishDownload(d: ActiveDownload, result: DownloadResult, finalProgress: Double?) {
        activeDownload = null
        _downloadState.value = DownloadProgress(
            filename = null,
            progress = finalProgress ?: _downloadState.value.progress,
            active = false,
        )
        d.result.complete(result)
    }

    // ─────────────────────────────────────────────────────────────────────
    // RSSI tick + relayed-stream freshness
    // ─────────────────────────────────────────────────────────────────────

    private fun startRssiTicker() {
        rssiJob?.cancel()
        rssiJob = sessionScope.launch {
            while (isActive) {
                delay(RSSI_POLL_MS)
                runCatching { transport.readRssi() }.getOrNull()?.let {
                    _connectedRssi.value = it
                }
                // #390: piggyback the focused-rocket staleness overlay on the
                // same tick so it advances even when no frames arrive.
                refreshFocusedRelayFreshness()
                refreshRelayOrders()
                recomputeEffective()
                // #1060: and the direct-link continuity verdict, for the same
                // reason. Nothing in pyroContinuityFlow's other inputs changes
                // when frames simply stop — a connected-but-silent link leaves
                // telemetry, effectiveDataStatus and isConnected all untouched
                // — so without this the age term would never be re-read.
                refreshTelemetryAge()
            }
        }
    }

    /**
     * #1061: launched → wait for a non-READY state, then the return to READY
     * clears the banner (iOS markSimLaunched flow). Runs on direct AND
     * focused-relay frames.
     */
    private fun advanceSimLatch(data: TelemetryData) {
        if (!_simLaunched.value) return
        if (data.state != "READY" && data.state != "INITIALIZATION") {
            simSawNonReady = true
        }
        if (simSawNonReady && data.state == "READY") {
            _simLaunched.value = false
            simSawNonReady = false
        }
    }

    private fun refreshFocusedRelayFreshness(now: Long = clock()) {
        val focus = _focusRocketId.value
        val remote = if (isBaseStation && focus != null) remoteMap[focus] else null
        if (remote == null) {
            if (_focusedRelayAgeMs.value != null) _focusedRelayAgeMs.value = null
            return
        }
        val age = (now - remote.lastSeenMs).coerceIn(0L, 0xFFFF_FFFFL)   // UInt32 clamping
        if (_focusedRelayAgeMs.value != age) _focusedRelayAgeMs.value = age
    }

    private fun recomputeEffective() {
        val t = _telemetry.value
        val age = _focusedRelayAgeMs.value
        _effectiveDataStatus.value =
            if (t.dataStatus != TelemetryData.DataStatus.SYNCING &&
                (droppedAtMs != null || isBaseStation && age != null && age > RELAY_STALE_THRESHOLD_MS)
            ) {
                TelemetryData.DataStatus.STALE
            } else {
                t.dataStatus
            }
        _effectiveDataAgeMs.value =
            if (isBaseStation && age != null && age > t.dataAgeMs) age else t.dataAgeMs
        _focusedPadPacing.value = if (droppedAtMs != null) null else focusedPadPacingNow(t, age)
    }

    /**
     * The spacing the focused relayed rocket keeps between frames on the
     * ground, ms; 0 = the usual rate, or no relayed rocket. Unlike
     * [focusedPadPacing] it does not end when a frame is late: it is what the
     * map's age colors are read against ([AgeGrade]). iOS `focusedPadGapMs`.
     */
    public val focusedPadGapMs: Long
        get() {
            if (!isBaseStation) return 0
            val focus = _focusRocketId.value ?: return 0
            return _remoteRockets.value.firstOrNull { it.rocketId == focus }?.padGapMs(_rocketConfig.value) ?: 0
        }

    private fun focusedPadPacingNow(t: TelemetryData, age: Long?): PadPacing? {
        if (!isBaseStation || t.dataStatus == TelemetryData.DataStatus.SYNCING || age == null) return null
        val focus = _focusRocketId.value ?: return null
        val remote = remoteMap[focus] ?: return null
        val config = _rocketConfig.value
        val gap = remote.padGapMs(config)
        if (!LoraPadPacing.isPaced(gap) || age > LoraPadPacing.staleAfterMs(gap)) return null
        val region = LoraPadPacing.relayRegion(remote.telemetry.loraRegion, config)
        return PadPacing(age, gap, region?.let { LoraRegion.name(it) })
    }

    /**
     * The focus pin's staleness bound for one relayed rocket:
     * [FOCUS_PIN_STALE_AFTER_MS], or longer while it spaces its frames out on
     * the ground (its next frame 3 s late), so two paced rockets do not take
     * the focus from each other with every frame.  iOS `pinStaleAfter(for:)`.
     */
    private fun pinStaleAfterMs(remote: RelayedRocket): Long =
        maxOf(FOCUS_PIN_STALE_AFTER_MS, LoraPadPacing.staleAfterMs(remote.padGapMs(_rocketConfig.value)))

    // ─────────────────────────────────────────────────────────────────────
    // Focus (#390)
    // ─────────────────────────────────────────────────────────────────────

    /**
     * Fleet re-seed BEFORE [start] (iOS BLEFleet.adopt): restores the sticky
     * pin across the session recreation on reconnect, without sending cmd 45
     * (the connect choreography re-asserts it once the link is up).
     */
    public fun seedFocusRocket(rocketId: Int) {
        _focusRocketId.value = rocketId
        // #1052: a re-seeded pin is a deliberate choice too — without the grace
        // the heal fires on the first relayed frame after adopt(), when the
        // roster is still empty, and steals focus on every single reconnect.
        focusPinGraceUntilMs = clock() + FOCUS_PIN_GRACE_MS
    }

    /**
     * User-driven focus switch (iOS BLEFleet.setFocus tail that lives on the
     * device): re-pin the mirrored stream immediately from the roster cache,
     * refresh the staleness overlay, and push the pin (cmd 45) to the BS.
     */
    public fun setFocusRocket(rocketId: Int) {
        // Once the link has dropped nothing is sent any more: the choice is
        // remembered, and goes to the base station when it is back.
        if (droppedAtMs != null) applyFocus(rocketId) else sessionScope.launch { applyFocus(rocketId) }
    }

    /**
     * The one pin-writing path for a switch this session decides (the
     * operator's tap and the #1052 heal). Session dispatcher only.
     */
    private fun applyFocus(rocketId: Int) {
        _focusRocketId.value = rocketId
        focusPinGraceUntilMs = clock() + FOCUS_PIN_GRACE_MS
        remoteMap[rocketId]?.let { _telemetry.value = it.telemetry }
        // #140 re-latch from the fleet cache (iOS BLEFleet.setFocus), and
        // #1042: ASSIGN the lookup result, null included — iOS does a plain
        // assignment. The old `?.let` skipped the write on a cache miss, so a
        // switch to a rocket that has never had a usable fix left the
        // PREVIOUS rocket's coordinates on the bearing card and the map marker
        // for as long as the new one stayed under four satellites.
        _lastValidRocketFix.value =
            fixLookup?.invoke(RocketKey(_identity.value.networkId ?: 0, rocketId))
        refreshFocusedRelayFreshness()
        refreshRelayOrders()
        recomputeEffective()
        // #1040: the fleet's sticky map first, then the wire — iOS order.
        onUserFocus?.invoke(rocketId)
        sessionScope.launch { writeCommand(Commands.setFocusRocket(rocketId)) }
    }

    /** [VoiceRocketPolicy] over this link's roster, focus and the fleet's hidden set. */
    private fun chooseVoiceRocket(now: Long): Int? {
        val hidden = hiddenRockets?.invoke() ?: emptySet()
        val nid = _identity.value.networkId ?: 0
        val focus = _focusRocketId.value
        return VoiceRocketPolicy.choose(
            focus = focus,
            focusHidden = focus != null && RocketKey(nid, focus) in hidden,
            focusPinFresh = now < (focusPinGraceUntilMs ?: Long.MIN_VALUE),
            current = voiceStreamRocketId,
            rockets = remoteMap.values.map { r ->
                VoiceRocketPolicy.Candidate(
                    rocketId = r.rocketId,
                    hidden = RocketKey(nid, r.rocketId) in hidden,
                    silentForMs = now - r.lastSeenMs,
                    state = r.telemetry.state,
                    landed = r.telemetry.landedFlag,
                    simulated = r.telemetry.simActive,
                )
            },
        )
    }

    /**
     * #1052: heal a dangling pin? Only when (a) the grace window since the
     * last pin write has passed AND (b) the pinned rocket has not been relayed
     * for [FOCUS_PIN_STALE_AFTER_MS] (a rocket never heard this session counts
     * as stale — the post-reconnect case). (a) stops a rocket that merely has
     * not transmitted yet from losing focus to whoever speaks first; (b) stops
     * a stale roster entry from propping up a pin for a rocket that has been
     * off the air for minutes. iOS BLEDevice's relayed-frame branch verbatim.
     *
     * #1676: and never off a rocket that has flown. A flown rocket going quiet
     * is a rocket on the ground out of range: the one the operator is walking
     * to. Its section keeps the screen (lost, last fix) rather than handing it
     * to a rocket still on the pad; Follow moves it on purpose.
     */
    private fun shouldHealFocusPin(heardRid: Int, now: Long): Boolean {
        val pinned = _focusRocketId.value ?: return false
        if (pinned == heardRid) return false
        if (now < (focusPinGraceUntilMs ?: Long.MIN_VALUE)) return false
        val pinnedRemote = remoteMap[pinned]
        if (pinnedRemote != null && now - pinnedRemote.lastSeenMs < pinStaleAfterMs(pinnedRemote)) return false
        return isFlown?.invoke(RocketKey(_identity.value.networkId ?: 0, pinned)) != true
    }

    // ─────────────────────────────────────────────────────────────────────
    // Commands
    // ─────────────────────────────────────────────────────────────────────

    /** Fire-and-forget single-byte command (iOS sendCommand). */
    public fun sendBareCommand(cmdId: Int) {
        sessionScope.launch { writeCommand(Commands.bare(cmdId)) }
    }

    /**
     * Write one raw OTA chunk frame on the FILE_TRANSFER characteristic and
     * SUSPEND until the stack reports it complete.  That completion is the
     * Android backpressure mechanism (one write per onCharacteristicWrite —
     * the analogue of iOS parking on canSendWriteWithoutResponse), so the
     * pump can never outrun the link by looping on this.
     *
     * write-without-response: there is no per-chunk ack on the wire, and a
     * dropped chunk is caught by the firmware's SHA check at OTA_FINISH.
     */
    public suspend fun writeOtaChunk(frame: ByteArray) {
        transport.write(TrCharacteristic.FILE_TRANSFER, frame, withResponse = false)
    }

    /** Tighter connection interval for the OTA pump only; always released. */
    public fun requestConnectionPriorityHigh(): Unit = transport.requestConnectionPriorityHigh()
    public fun releaseConnectionPriority(): Unit = transport.releaseConnectionPriority()

    // ── The broadcast ionosphere, on its own (command 84) ────────────────

    /** The GPS day of the set offered on this connection (0: none yet). */
    private var ionoOfferedDay = 0

    /**
     * From each 0xD0 frame (iOS `BLEDevice.offerIonosphere`). The first of a
     * connection also refreshes the phone's set if it is from before today;
     * a set that lands later goes out with the next frame. No screen and no
     * calibration: the flight computer stores it on the ground and does
     * nothing else (iono_offer_policy.h).
     */
    private fun offerIonosphere(rocketDay: Int, firstOfConnection: Boolean) {
        val source = ionosphere ?: return
        if (firstOfConnection) source.refreshIfStale()
        val k = IonosphereOffer.setToSend(source.held.value?.klobuchar, rocketDay, ionoOfferedDay)
            ?: return
        ionoOfferedDay = k.gpsDay
        sendCommandFrame(Commands.ionosphere(k))
    }

    /** Fire-and-forget prebuilt `[cmd][payload]` frame (iOS sendRawCommand). */
    public fun sendCommandFrame(frame: ByteArray) {
        sessionScope.launch { writeCommand(frame) }
    }

    /**
     * Write one config [group] of [settings], packed in [frame].  When this
     * returns, [settingsLink] has the write and the transport has it in its
     * queue: undispatched, so its number is its place there.
     */
    internal fun sendSettings(group: ActiveRocketSyncer.ConfigGroup, settings: RocketProfile, frame: ByteArray) {
        sessionScope.launch(start = CoroutineStart.UNDISPATCHED) {
            writeCommand(frame) { it.withWrite(group, settings) }
        }
    }

    /**
     * cmd 8 with the desired rail state.  Explicit rather than a blind
     * toggle: a desync would otherwise cut the FC's rail when the operator
     * asked to power it up.  The UI still gates on [hasReceivedTelemetry]
     * (#377) so [railOn] is derived from a state we have actually seen.
     */
    public fun sendPowerState(railOn: Boolean): Unit =
        sendCommandFrame(Commands.powerState(railOn))

    /**
     * cmd 68 — "LoRa off": mute (or un-mute) every LoRa transmit the rocket
     * makes.  Device state, not a rocket's setting, so it is pushed straight
     * here rather than through [ActiveRocketSyncer].
     *
     * Mirrors iOS `sendLoRaTxDisabled`: the local echo keeps the switch and
     * the dashboard advisory honest between the write and the firmware's
     * config readback, and it only edits an EXISTING readback — fabricating
     * one would render un-reported fields as device truth.  The firmware
     * refuses a mute while INFLIGHT; its readback then corrects the echo.
     */
    public fun sendLoraTxDisabled(disabled: Boolean) {
        sendCommandFrame(Commands.loraTxDisabled(disabled))
        sessionScope.launch {
            val cfg = _rocketConfig.value ?: return@launch
            _rocketConfig.value = cfg.copy(loraTxDisabled = disabled)
        }
    }

    /**
     * Whether this base station hears a rocket in flight now (#2157, GAP-U2
     * and GAP-U18; the rule is [HeardFlight]). The app cannot see every case
     * the base station counts (a rocket that restarted in flight keeps it
     * locked): [ScanStart.refused] and [RocketUpdateText.boardRefusal] say what
     * it answers then.
     */
    public fun hearsRocketInFlight(): Boolean {
        val now = clock()
        return HeardFlight.inFlight(
            _remoteRockets.value.map { HeardFlight.Rocket(it.telemetry.state, now - it.lastSeenMs) },
        )
    }

    /**
     * #624/#150: why a LoRa radio push would be refused right now, or null if
     * it would go through. Reads this session's own state; the rules live in
     * [LoraAutoApply] so they can be tested without a link.
     */
    public fun loraApplyRefusal(): LoraApplyRefusal? = LoraAutoApply.refusalReason(
        isBaseStation = isBaseStation,
        isConnected = isConnected.value,
        config = _rocketConfig.value,
        rocketLastSeenMs = _remoteRockets.value.map { it.lastSeenMs },
        nowMs = clock(),
    )

    /**
     * #150 link mode: fixed channel vs frequency hopping (cmd 17).
     *
     * Base-station only — the rocket-side firmware rejects this outright, and
     * the BS is what hands the change on to every tracked rocket. Returns
     * false without sending when [loraApplyRefusal] has a reason, so a caller
     * that skips the UI gate still cannot strand a rocket on the old scheme.
     *
     * The local echo matches `sendLoraTxDisabled`: it keeps the picker honest
     * between the write and the firmware's readback, and only edits an
     * EXISTING readback, because fabricating one would render fields the
     * device never reported as though it had.
     */
    public fun sendLoraHopDisabled(disabled: Boolean): Boolean {
        if (loraApplyRefusal() != null) return false
        sendCommandFrame(Commands.loraHopDisabled(disabled))
        sessionScope.launch {
            val cfg = _rocketConfig.value ?: return@launch
            _rocketConfig.value = cfg.copy(loraHopDisabled = disabled)
        }
        return true
    }

    /** Once per connection. */
    private var transmitSlotsTurnedOn = false

    /**
     * #1676 item 7: transmit slots (cmd 82): up to three rockets share one base
     * station by each transmitting in its own third of the 500 ms period, on a
     * fixed channel and while hopping. The base station runs them.
     *
     * The app only turns them on (user 2026-12-28: no switch, always on): a
     * base station that reports them off, from a switch the app once had, is
     * told once per connection. The command stays for the bench. Firmware that
     * reports no `lts` predates them and is never sent it. iOS
     * `turnTransmitSlotsOnIfOff`.
     */
    private fun turnTransmitSlotsOnIfOff() {
        if (!isBaseStation || _rocketConfig.value?.loraTxSlots != false || transmitSlotsTurnedOn) return
        transmitSlotsTurnedOn = true
        sendCommandFrame(Commands.loraTxSlots(true))
    }

    // ── LoRa region (cmds 85 and 86) ────────────────────────────────────

    private val _phoneRegionCell = MutableStateFlow<Int?>(null)

    /**
     * What the phone's own location looks up to in the region grid (0 = not
     * in the table, 255 = border cell); null with no location yet. Kept so a
     * reconnect can send it again; Settings no longer shows it (2026-12-27).
     * Never sent as is: cmd 86 carries a border cell as 0.
     */
    public val phoneRegionCell: StateFlow<Int?> = _phoneRegionCell.asStateFlow()

    /** The last code sent with cmd 86 on this connection; null = none yet. */
    private var phoneRegionSent: Int? = null

    /**
     * The user's LoRa region override (cmd 85, `[code]`, 0 = Automatic). To a
     * base station it goes to the base station itself FIRST and then, relayed
     * with cmd 50, to every rocket on its network (rid 0xFF): a base station
     * with no region transmits nothing, so it would drop a relay that came
     * first. The region belongs to the site, so every rocket the base station
     * hears shares it. To a rocket it goes straight. [LoraRegionOverride]
     * also sends it to every other connected board. The rocket refuses it in flight; the next readback then
     * corrects the local echo, which (like [sendLoraTxDisabled]) only edits an
     * EXISTING readback. iOS `sendLoRaRegionOverride`.
     */
    public fun sendLoraRegionOverride(code: Int) {
        val c = LoraRegion.commandCode(code)
        val frame = Commands.setLoraRegion(c)
        val relay = if (isBaseStation) Commands.relayToRocket(0xFF, frame) else null
        sessionScope.launch {
            writeCommand(frame)
            if (relay != null) writeCommand(relay)
            val cfg = _rocketConfig.value ?: return@launch
            _rocketConfig.value = cfg.copy(loraRegionOverride = c)
        }
    }

    /**
     * The rocket's pad telemetry rate (cmd 87, `[bool]`): true = Full rate
     * (every frame on the pad, the hourly airtime limit not applied there;
     * Settings warns), false = Automatic. Rocket only, straight over its own
     * link. The rocket refuses it in flight; the next readback ("lrp") then
     * corrects the local echo, which only edits an EXISTING readback. iOS
     * `sendLoRaPadFullRate`.
     */
    public fun sendLoraPadFullRate(full: Boolean) {
        sendCommandFrame(Commands.setLoraPadFullRate(full))
        sessionScope.launch {
            val cfg = _rocketConfig.value ?: return@launch
            _rocketConfig.value = cfg.copy(loraPadFullRate = full)
        }
    }

    /**
     * The phone's region, looked up on the phone ([LoraRegion.lookup]): noted
     * for the next reconnect, and sent as cmd 86 when it differs from the last
     * code sent on this connection. A border cell goes as 0 (unknown), so the board
     * keeps what it has. Only the code leaves the phone. Safe to call on every
     * location update. iOS `LocationManager.reportRegion(to:)`.
     */
    public fun reportPhoneRegion(cell: Int) {
        if (_phoneRegionCell.value != cell) _phoneRegionCell.value = cell
        if (!_isConnected.value) return
        val code = LoraRegion.commandCode(if (cell == LoraRegion.BORDER) LoraRegion.NONE else cell)
        if (phoneRegionSent == code) return
        phoneRegionSent = code
        sendCommandFrame(Commands.setPhoneRegion(code))
    }

    /**
     * #624: change LoRa TX power (cmd 10), keeping frequency, bandwidth, SF
     * and CR exactly as the base station reports them.
     *
     * Cmd 10 carries the whole radio config, so "change one field" is always
     * "resend all five". That is why a missing readback is a refusal rather
     * than something to paper over with defaults: inventing a modulation here
     * would push settings nobody chose to both ends of the link.
     *
     * The firmware side is transactional (#71): the BS relays on the OLD
     * config, switches, waits for a beacon, and rolls back if none arrives —
     * so this returns "sent", not "applied". No local echo for that reason;
     * the readback is the only honest confirmation.
     */
    public fun autoApplyTxPower(txPowerDbm: Int): Boolean {
        if (loraApplyRefusal() != null) return false
        val cfg = _rocketConfig.value ?: return false
        val freq = cfg.loraFreqMHz ?: return false
        val bw = cfg.loraBwKHz ?: return false
        val sf = cfg.loraSF ?: return false
        val cr = cfg.loraCR ?: return false
        sendCommandFrame(Commands.loraConfig(freq, bw, sf, cr, txPowerDbm))
        return true
    }

    /**
     * The hopping power (cmd 18, decided 2026-12-11), to a base station only:
     * it takes the pick and relays it to every rocket it hears. No
     * transaction (power does not move the channel), so it works while
     * hopping, unlike cmd 10. Both ends keep it in RAM: the next power-on is
     * back at the region's maximum. iOS twin: `BLEDevice.autoApplyHopTxPower`.
     *
     * Refused, without sending, when [loraApplyRefusal] has a reason, and when
     * the base station reports no "lhp" (firmware from before the command).
     * The firmware also refuses it while a rocket flies; its readback then
     * puts the old value back. Unlike [autoApplyTxPower] (a transaction that
     * may roll back), the pick shows at once, as on iOS (#2035): the button
     * reads "Applied" without waiting for the readback, which still decides.
     */
    public fun autoApplyHopTxPower(txPowerDbm: Int): Boolean {
        if (loraApplyRefusal() != null) return false
        val cfg = _rocketConfig.value ?: return false
        if (cfg.loraHopTxPower == null) return false
        sendCommandFrame(Commands.loraHopTxPower(txPowerDbm))
        _rocketConfig.value = cfg.copy(
            loraHopTxPower = txPowerDbm,
            loraHopTxAuto = false,
            loraPowerAboveLimit = null,   // about the old power; the readback says
        )
        return true
    }

    /**
     * Move the link to [freqMHz] (cmd 10), keeping bandwidth, SF, CR and TX
     * power exactly as the base station reports them. iOS twin:
     * `BLEDevice.autoApplyFrequency`. The user picks the channel on the
     * Frequency Scan screen or types it in the base station's settings.
     * [frequencyMove] follows what becomes of it.
     *
     * One cmd 10 to the base station is the whole job: the firmware relays it
     * to every tracked rocket on the OLD channel, switches, listens 5 s for
     * every rocket it was hearing, and commits or rolls back (#71). So this
     * returns "sent", not "applied", and there is no local echo; the readback
     * the base station sends after the commit or the rollback is the truth.
     *
     * Refused, without sending, when [loraApplyRefusal] has a reason, and when
     * the channel's bandwidth would spill outside 902–928 MHz
     * ([ScanChannelPick.fitsBand]): the screen only offers channels that fit,
     * but the base station does not range-check cmd 10 itself.
     */
    public fun autoApplyFrequency(freqMHz: Float): Boolean {
        if (loraApplyRefusal() != null) return false
        val cfg = _rocketConfig.value ?: return false
        val bw = cfg.loraBwKHz ?: return false
        val sf = cfg.loraSF ?: return false
        val cr = cfg.loraCR ?: return false
        val pwr = cfg.loraTxPower ?: return false
        // With a region in force, its own bands (LoRa band by region); else 902–928 MHz.
        if (!ScanChannelPick.fitsBand(freqMHz, bw, cfg.loraRegion ?: 0)) return false
        sendCommandFrame(Commands.loraConfig(freqMHz, bw, sf, cr, pwr))
        _frequencyMove.value = FrequencyMove(freqMHz)
        frequencyMoveJob?.cancel()
        frequencyMoveJob = sessionScope.launch {
            delay(FREQUENCY_MOVE_TIMEOUT_MS)
            _frequencyMove.value = _frequencyMove.value?.copy(failed = true)
        }
        return true
    }

    /**
     * A frequency change that was sent, until the base station reports the new
     * frequency, or [failed] once the time its transaction takes is over: the
     * relay (3 s at most), then 5 s to hear every rocket on the new channel. It
     * reports its channel after either end, but also at other times, so an old
     * frequency in a report is no answer yet. iOS twin: `BLEDevice.FrequencyMove`.
     */
    public data class FrequencyMove(val targetMHz: Float, val failed: Boolean = false) {
        /** [currentMHz]: the frequency that the base station reports. */
        public fun text(currentMHz: Float?): String =
            if (failed) ScanChannelPick.notSwitched(currentMHz) else ScanChannelPick.applyingText(targetMHz)
    }

    private val _frequencyMove = MutableStateFlow<FrequencyMove?>(null)
    public val frequencyMove: StateFlow<FrequencyMove?> = _frequencyMove.asStateFlow()
    private var frequencyMoveJob: Job? = null

    private fun endFrequencyMove() {
        frequencyMoveJob?.cancel()
        _frequencyMove.value = null
    }

    /**
     * #1271: acknowledge that a launch was lost to a phone-IO blind window.
     *
     * Deliberately does NOT locally clear `rocketStorage.blindLaunch`. Echoing
     * success would hide a failed clear, which is exactly the silence this
     * feature exists to remove — and the out computer legitimately REFUSES the
     * clear when a further loss landed after the frame the operator acted on.
     * The next 0xCC storage frame (~3 s) is the confirmation either way.
     */
    public fun ackBlindLaunch() {
        sendCommandFrame(Commands.ackBlindLaunch())
    }

    /**
     * #159 power-on press: lights the busy state and arms a 3 min watchdog
     * before commanding the rail ON.  Cleared by the first pwr_pin_on
     * telemetry frame, by the watchdog (a genuinely-dropped command), or by
     * disconnect.  3 min because the OC can block its loop up to ~90 s
     * flushing the flight log before acting on cmd 8 — the watchdog must
     * outlast that.  The command carries the desired state, so a repeat
     * while busy is now idempotent rather than powering the rocket back off.
     */
    public fun beginPowerOn() {
        sessionScope.launch {
            _poweringOn.value = true
            poweringOnJob?.cancel()
            poweringOnJob = sessionScope.launch {
                delay(POWER_ON_WATCHDOG_MS)
                clearPoweringOnNow()
            }
            writeCommand(Commands.powerState(railOn = true))
        }
    }

    /**
     * Power off from the dashboard, once the user has said yes
     * ([PowerOffPrompt]).  Nothing is sent when the link is gone by then or the
     * rocket was launched while the question stood.  The board says nothing
     * when it refuses, so [powerOff] watches what its frames say next.  Commands
     * of the app's own, as in a firmware update, go through [sendPowerState]
     * alone.
     */
    public fun beginPowerOff() {
        sessionScope.launch {
            val heard = lastTelemetryAtMs
            val age = if (heard == null || clock() - heard > RocketFreshness.STALE_AFTER_MS) 0.0 else null
            if (!_isConnected.value || PowerOffPrompt.greyed(_telemetry.value, age) != null) return@launch
            comesBackFromPowerOff = false
            _powerOff.value = _powerOff.value.asked(clock())
            val sent = writeCommand(Commands.powerState(railOn = false))
            _powerOff.value = _powerOff.value.answered(failed = !sent, clock())
        }
    }

    /** Power off was confirmed, and what came of it has not been seen. */
    public val isPoweringOff: Boolean
        get() = _powerOff.value.state(clock(), isBusyWithFile) == PowerOffWatch.State.WAITING

    /**
     * The board is back after a confirmed Power off took its link: its frames
     * say whether it did it.  Once: [comesBackFromPowerOff] keeps a second drop
     * from starting the wait again.
     */
    public fun awaitPowerOff() {
        comesBackFromPowerOff = true
        _powerOff.value = _powerOff.value.asked(clock()).answered(failed = false, clock())
    }

    public var comesBackFromPowerOff: Boolean = false
        private set

    // Single-writer contract: the public mutators launch onto the session
    // dispatcher like every other public API; the *Now variants are the
    // direct implementations for on-dispatcher internal call sites that need
    // synchronous semantics (the atomic disconnect wipe, the watchdog, the
    // telemetry fold).  (Phase 2 review finding — these three previously
    // mutated on the caller's thread.)

    public fun clearPoweringOn() {
        sessionScope.launch { clearPoweringOnNow() }
    }

    internal fun clearPoweringOnNow() {
        _poweringOn.value = false
        poweringOnJob?.cancel()
        poweringOnJob = null
    }

    public fun requestConfig(): Unit = sendBareCommand(BleCommandId.REQUEST_CONFIG)

    /**
     * #1629: ask the flight computer what it holds — the magnetometer (61),
     * the gyro and high-g bias (63) and the six-face offset and high-g
     * alignment (77).  All three only read storage and republish it.  Sent on
     * connect, again when the rail comes up with answers missing, and by the
     * calibration screens when they close.  Rocket links only.
     */
    public fun requestCalibrationStatus() {
        sessionScope.launch {
            if (isBaseStation) return@launch
            magCalReadUntilMs = clock() + CAL_READ_WINDOW_MS
            writeCommand(Commands.bare(BleCommandId.MAG_CAL_READ_OC))
            writeCommand(Commands.bare(BleCommandId.SENSOR_CAL_READ_OC))
            writeCommand(Commands.bare(BleCommandId.ACC_CAL_READ))
        }
    }

    /**
     * APPLIED always means a calibration is stored (a read's answer, or a
     * calibration just accepted).  IDLE means none only as the answer to a
     * read; anything else (a session sampling, in review, aborted) says
     * nothing about storage.
     */
    private fun noteMagCalStatus(status: MagCalStatus) {
        when (status.subType) {
            MagCalSubType.APPLIED -> foldCalibration(BoardCalibration(mag = true))
            MagCalSubType.IDLE -> if (clock() <= magCalReadUntilMs) {
                magCalReadUntilMs = 0L
                foldCalibration(BoardCalibration(mag = false))
            }
            else -> Unit
        }
    }

    private fun foldCalibration(reading: BoardCalibration) {
        val stamped = reading.copy(readAtMs = clock())
        _calibration.value = _calibration.value.merged(stamped)
        knownDevices?.deviceDidReportCalibration(_identity.value.unitId, stamped)
    }

    /**
     * Manual pyro continuity test — cmd 35, `[channel 1..4]`.  Opens the
     * per-channel TESTING window; the result arrives implicitly in later
     * telemetry frames' "ps" bits (or, over LoRa, the scorecard's measured
     * bits) — no dedicated reply, timeout, or failure state on the wire.
     *
     * #1650: on a base-station link this is the stand-back test (iOS
     * `sendPyroContTest`): relayed in the cmd-50 envelope to the FOCUSED
     * rocket. Never broadcast — a pyro command must name its rocket — and
     * refused, with no TESTING window, when that rocket ID looks like two
     * rockets: both would act on it.  On a direct link it is refused the same
     * way while [pyroPathBlock] says that it would wait there.
     */
    public fun sendPyroContTest(channel: Int) {
        val askedMs = clock()
        sessionScope.launch {
            val frame = if (isBaseStation) {
                val rid = _focusRocketId.value ?: return@launch
                if (isDuplicateIdSuspected(rid)) return@launch
                Commands.relayToRocket(rid, Commands.pyroContTest(channel))
            } else {
                if (pyroPathBlock() != null) return@launch
                Commands.pyroContTest(channel)
            }
            val window = if (isBaseStation) CONT_TEST_PENDING_WINDOW_RELAY_MS
            else CONT_TEST_PENDING_WINDOW_MS
            _contTestPendingUntil.value = _contTestPendingUntil.value +
                (channel to clock() + window)
            writePyroCommand(frame, 35, channel, askedMs)
        }
    }

    /**
     * Send a pyro command, unless it had to wait for the link.  Every write
     * takes its turn there, for up to 10 s behind one that hangs, and the board
     * would take a late one for fresh.  So the clock and [pyroPathBlock] are
     * asked when the turn comes.  A command dropped then counts as refused, with
     * the board's own reason for one that waited too long.
     */
    private suspend fun writePyroCommand(frame: ByteArray, cmd: Int, channel: Int, askedMs: Long) {
        val written = counted(frame) {
            transport.writeIf(TrCharacteristic.COMMAND, frame, withResponse = true) {
                clock() - askedMs in 0..PYRO_WRITE_MAX_WAIT_MS && pyroPathBlock() == null
            }
        }
        if (written.getOrNull() == false) foldPyroRefusal(cmd, channel, PYRO_REFUSED_TOO_OLD)
    }

    private fun foldPyroRefusal(cmd: Int, channel: Int, reason: Int) {
        val refusal = PyroTestRefusal(cmd, channel, reason, clock())
        if (cmd == 35) {
            // No reading is coming back, so close the TESTING window instead of
            // letting the spinner run out its 2.5 s implying a round trip
            // happened.
            _contTestPendingUntil.value = _contTestPendingUntil.value - channel
            _contTestRefusal.value = refusal
        } else {
            _pyroTestRefusal.value = refusal
        }
    }

    /**
     * Why no pyro command may go out on a direct link now, or null (iOS
     * `pyroPathBlock`). From the last frame's own time at every call.
     */
    public fun pyroPathBlock(nowMs: Long = clock()): PyroPathBlock? = pyroPathBlockOf(
        connected = _isConnected.value,
        relay = isBaseStation,
        busyWithFile = isBusyWithFile,
        telemetryAgeMs = lastTelemetryAtMs?.let { nowMs - it },
    )

    /**
     * Whether a command for the rocket on this link goes to the one a page was
     * opened for.
     */
    public fun reaches(boardId: Int?): Boolean = !isBaseStation || _focusRocketId.value == boardId

    /**
     * Why the rocket on this link cannot be tested now, null when it can.
     * [boardId]: on a base station, the rocket the test is for.
     *
     * A rocket that spaces its frames out on the pad counts as heard between
     * them, as it does on the dashboard.  Whether the fire goes out is up to
     * [pyroCommandPathReady], which takes a frame of the last 3 s.
     */
    public fun pyroTestBlock(boardId: Int?, nowMs: Long = clock()): PyroTestBlock? {
        val remote = _remoteRockets.value.firstOrNull { it.rocketId == boardId }
        val last = _telemetry.value
        return PyroTestBlock.of(
            connected = _isConnected.value, relayed = isBaseStation, path = pyroPathBlock(nowMs), railOn = last.pwrPinOn,
            follows = reaches(boardId), idShared = focusedRocketIdShared(nowMs),
            heard = remote != null &&
                nowMs - remote.lastSeenMs <= LoraPadPacing.staleAfterMs(remote.padGapMs(_rocketConfig.value)),
            firing = last.pyroArmed, state = last.state, simulated = last.simActive,
        )
    }

    /** Why no fire goes out at zero, null when it does. */
    public fun pyroNoFireText(boardId: Int?): String? =
        pyroTestBlock(boardId)?.noFireText ?: PyroTestText.TOO_LONG_AGO.takeUnless { pyroCommandPathReady() }

    /**
     * True when a pyro command sent right now will actually go out (iOS
     * `pyroCommandPathReady`). Direct link: connected, and nothing in
     * [pyroPathBlock], or the command would wait there. Base-station link:
     * connected AND a focused rocket heard live within
     * [RELAY_STALE_THRESHOLD_MS] — a base station that has not heard the
     * rocket would queue a blind uplink into silence (no ACK, #285) — AND that
     * rocket ID not shared by two rockets.
     *
     * Computed from the relayed rocket's own last-heard clock at call time,
     * not from [focusedRelayAgeMs], which only refreshes on the 2 s tick.
     */
    public fun pyroCommandPathReady(nowMs: Long = clock()): Boolean {
        if (!_isConnected.value) return false
        if (!isBaseStation) return pyroPathBlock(nowMs) == null
        val focus = _focusRocketId.value ?: return false
        val remote = _remoteRockets.value.firstOrNull { it.rocketId == focus } ?: return false
        if (remote.duplicateIdSuspected(nowMs)) return false
        return nowMs - remote.lastSeenMs <= RELAY_STALE_THRESHOLD_MS
    }

    /**
     * Test fire — cmd 36 `[channel]` (iOS `sendPyroFire`). On a base-station
     * link this is the stand-back fire: the cmd-50 envelope to the FOCUSED
     * rocket, never broadcast, and nothing at all when that rocket ID looks
     * shared, since both rockets would fire. The LoRa uplink is blind (#285):
     * delivery is confirmed by the operator's eyes and the post-fire
     * continuity re-test, not by an ACK. [PyroTestFire] is the only caller,
     * and it checks [pyroCommandPathReady] first.
     */
    public fun sendPyroFire(channel: Int) {
        val askedMs = clock()
        sessionScope.launch {
            val frame = if (isBaseStation) {
                val rid = _focusRocketId.value ?: return@launch
                if (isDuplicateIdSuspected(rid)) return@launch
                Commands.relayToRocket(rid, Commands.pyroFire(channel))
            } else {
                Commands.pyroFire(channel)
            }
            writePyroCommand(frame, 36, channel, askedMs)
        }
    }

    /**
     * Rocket logging around a test fire (iOS `setRocketLog`): the desired-state cmd 23, relayed to the focused rocket on a
     * base-station link. Never the bare toggle, which flips whatever the
     * rocket is doing, so a stop could start a fresh log (#1089).
     */
    public fun setRocketLoggingForTest(on: Boolean) {
        sessionScope.launch {
            val inner = Commands.toggleLoggingWithState(on)
            if (isBaseStation) {
                val rid = _focusRocketId.value ?: return@launch
                writeCommand(Commands.relayToRocket(rid, inner))
                noteRelayOrderNow(RelayOrder.Kind.ROCKET_LOG, on)
            } else {
                writeCommand(inner)
            }
        }
    }

    /**
     * The followed rocket's ID looks shared by two rockets (iOS
     * `focusedRocketIDShared`): the test-fire screen's FIRE stays disabled.
     */
    public fun focusedRocketIdShared(nowMs: Long = clock()): Boolean {
        if (!isBaseStation) return false
        val focus = _focusRocketId.value ?: return false
        return isDuplicateIdSuspected(focus, nowMs)
    }

    /**
     * The rocket this base station follows is a board that this phone's My
     * Devices does not have (iOS `followsUnknownBoard`).
     */
    public fun followsUnknownBoardFlow(): Flow<Boolean> {
        if (!isBaseStation || knownDevices == null) return flowOf(false)
        return combine(_focusRocketId, _remoteRockets, knownDevices.devices) { focus, rockets, mine ->
            val remote = rockets.firstOrNull { it.rocketId == focus }
            remote != null && PyroTestText.isUnknown(
                remote.relayedUnitId, known = mine.any { it.unitID == remote.relayedUnitId },
                shared = isDuplicateIdSuspected(remote.rocketId),
            )
        }.distinctUntilChanged()
    }

    /**
     * True while this base station hears [rocketId] as what looks like two
     * rockets (iOS `isDuplicateIDSuspected(rocketID:)`).
     */
    public fun isDuplicateIdSuspected(rocketId: Int, nowMs: Long = clock()): Boolean =
        _remoteRockets.value.firstOrNull { it.rocketId == rocketId }
            ?.duplicateIdSuspected(nowMs) ?: false

    /** True while [channel]'s TESTING window is open. */
    public fun contTestPending(channel: Int): Boolean =
        (_contTestPendingUntil.value[channel] ?: 0L) > clock()

    /**
     * Four-state continuity for [channel], as a flow so Compose recomposes
     * only when the VERDICT changes rather than on every telemetry frame.
     * iOS twin: `BLEDevice.pyroContinuity(channel:)`.
     *
     * [isBaseStation] is read once per emission rather than observed — it is
     * a plain getter off the identity, and both call sites already treat the
     * link type as fixed for the lifetime of the session.
     */
    public fun pyroContinuityFlow(channel: Int): Flow<PyroContinuity> =
        combine(
            telemetry,
            effectiveDataStatus,
            isConnected,
            // #1060: the 2 s RSSI tick, so the verdict ages with no frames
            // arriving. distinctUntilChanged below keeps this from recomposing
            // Compose every tick — only a CHANGE of verdict propagates.
            telemetryAgeMs,
        ) { t, ds, connected, age ->
            pyroContinuityOf(t, channel, connected, ds, isBaseStation, age)
        }.distinctUntilChanged()

    /**
     * #1060: milliseconds since the last telemetry frame, or null if none has
     * ever arrived — which is the same answer for continuity purposes, and why
     * [pyroContinuityOf] treats null as NO_DATA rather than as age zero.
     */
    private fun refreshTelemetryAge() {
        val now = clock()
        _telemetryAgeMs.value = lastTelemetryAtMs?.let { now - it }
        refreshServoTestHold()
        // #1085: rides the same tick — the advisory has to expire on its own
        // when trimmed frames stop arriving, not merely when one arrives.
        _trimAdvisoryVisible.value = TrimAdvisory.isShowing(lastTier1TrimmedAtMs, now)
    }

    /**
     * Snapshot of [pyroContinuityFlow] for non-Compose callers. Never use the
     * Bool-ish shorthand `== PRESENT` to render a verdict — that is the
     * collapse the four states exist to prevent (#828).
     */
    public fun pyroContinuity(channel: Int): PyroContinuity =
        pyroContinuityOf(
            telemetry.value,
            channel,
            isConnected.value,
            effectiveDataStatus.value,
            isBaseStation,
            lastTelemetryAtMs?.let { clock() - it },   // #1060: computed fresh
        )

    /**
     * iOS applyPyroConfig step 3: mirror an optimistic cmd-34 push into
     * [rocketConfig] so the dashboard pyro tiles update live — the firmware
     * does NOT re-send config_pyro after a pyro-config write, only on the
     * next connect/readback.
     *
     * Mirrors the SAME four channels the push carries, and only when a
     * readback already exists (iOS `if var cfg = device.rocketConfig`):
     * fabricating a config here would render the un-pushed fields as
     * device-reported truth when the device has reported nothing yet.
     *
     * #1231: NOT mirrored when the readback is the flight computer's own copy
     * and the FC is up to echo the write.  The FC's config report re-draws
     * the tiles once it applies the frame, and a frame it never applied then
     * leaves them on its previous values — the divergence that readback
     * exists to make visible, which an optimistic mirror would paint over.
     * The mirror stays for the cases with no echo to wait for: the OC's cache
     * (rail off, older FC firmware) and an OC that predates the source key.
     * Same gate as iOS `sendPyroConfig`.
     */
    public fun mirrorPyroConfig(channels: List<PyroChannelConfig>) {
        if (channels.size != 4) return
        sessionScope.launch {
            val cfg = _rocketConfig.value ?: return@launch
            if (cfg.pyroIsFlightComputerSourced && _telemetry.value.pwrPinOn) return@launch
            _rocketConfig.value = cfg.copy(
                pyro1Enabled = channels[0].enabled,
                pyro1TriggerMode = channels[0].mode,
                pyro1TriggerValue = channels[0].value,
                pyro2Enabled = channels[1].enabled,
                pyro2TriggerMode = channels[1].mode,
                pyro2TriggerValue = channels[1].value,
                pyro3Enabled = channels[2].enabled,
                pyro3TriggerMode = channels[2].mode,
                pyro3TriggerValue = channels[2].value,
                pyro4Enabled = channels[3].enabled,
                pyro4TriggerMode = channels[3].mode,
                pyro4TriggerValue = channels[3].value,
                // The ascent settings went in the same frame (its tail).
                pyro1MaxTiltDeg = channels[0].maxTiltDeg,
                pyro2MaxTiltDeg = channels[1].maxTiltDeg,
                pyro3MaxTiltDeg = channels[2].maxTiltDeg,
                pyro4MaxTiltDeg = channels[3].maxTiltDeg,
                pyro1MaxTiltEverDeg = channels[0].maxTiltEverDeg,
                pyro2MaxTiltEverDeg = channels[1].maxTiltEverDeg,
                pyro3MaxTiltEverDeg = channels[2].maxTiltEverDeg,
                pyro4MaxTiltEverDeg = channels[3].maxTiltEverDeg,
                pyro1MinHeightM = channels[0].minHeightM,
                pyro2MinHeightM = channels[1].minHeightM,
                pyro3MinHeightM = channels[2].minHeightM,
                pyro4MinHeightM = channels[3].minHeightM,
                pyro1MinClimbMps = channels[0].minClimbMps,
                pyro2MinClimbMps = channels[1].minClimbMps,
                pyro3MinClimbMps = channels[2].minClimbMps,
                pyro4MinClimbMps = channels[3].minClimbMps,
                // Delay until predicted tilt as it went on the wire: 0 and 0
                // for a channel with it off or in a recovery mode.
                pyro1UntilTiltDeg = channels[0].wireUntilTiltDeg,
                pyro2UntilTiltDeg = channels[1].wireUntilTiltDeg,
                pyro3UntilTiltDeg = channels[2].wireUntilTiltDeg,
                pyro4UntilTiltDeg = channels[3].wireUntilTiltDeg,
                pyro1UntilMaxDelayS = channels[0].wireUntilMaxMs / 1000f,
                pyro2UntilMaxDelayS = channels[1].wireUntilMaxMs / 1000f,
                pyro3UntilMaxDelayS = channels[2].wireUntilMaxMs / 1000f,
                pyro4UntilMaxDelayS = channels[3].wireUntilMaxMs / 1000f,
            )
        }
    }

    /**
     * Mirror a cmd-81 antenna offset into the cached readback — iOS
     * `sendAntennaOffsetConfig`.  Only over a readback that already carries
     * the setting: firmware without it ignores the command, and the settings
     * screen must keep saying so rather than show a value nobody stored.
     * It is what was sent, not what the flight computer reported, so the
     * screen says "not reported yet" until the next readback says "fc".
     */
    public fun mirrorAntennaOffset(offset: AntennaOffset) {
        sessionScope.launch {
            val cfg = _rocketConfig.value ?: return@launch
            if (cfg.antennaOffset == null) return@launch
            _rocketConfig.value = cfg.copy(antennaOffset = offset, antennaOffsetFromFlightComputer = false)
        }
    }

    public fun markSimLaunched() {
        sessionScope.launch { markSimLaunchedNow() }
    }

    private fun markSimLaunchedNow() {
        _simLaunched.value = true
        simSawNonReady = false
        clearStartRefusal()
    }

    /**
     * #1089 item 3: start a simulation — the config (cmd 5), then after
     * [gapMs] the start (cmd 6).  On a base-station link both are addressed
     * to the FOCUSED rocket through the cmd-50 relay envelope, the form
     * [stopSimulation] and iOS already use.  The bare form left the target to
     * the base station's own focus resolution (`focusTargetRid()`), which
     * agrees on current firmware and broadcasts on any without #390 — and
     * two forms for one message is the kind of drift that stops agreeing
     * quietly.  The focus is read once so the pair cannot straddle a change.
     *
     * Returns the job so a screen can wait for the start to go out before it
     * closes; the writes stay on the session's own scope.
     */
    public fun startSimulation(configFrame: ByteArray, gapMs: Long): Job =
        sessionScope.launch {
            val focus = _focusRocketId.value
            val relay = isBaseStation && focus != null
            fun wrap(frame: ByteArray) = if (relay) Commands.relayToRocket(focus!!, frame) else frame
            writeCommand(wrap(configFrame))
            delay(gapMs)
            markSimLaunchedNow()
            writeCommand(wrap(Commands.bare(BleCommandId.SIM_START)))
            if (relay && focus == _focusRocketId.value) noteRelayOrderNow(RelayOrder.Kind.SIMULATION, on = true)
        }

    /**
     * #1061: stop a running simulation. On a base-station link the stop is
     * addressed to the FOCUSED rocket through the cmd-50 relay envelope — a
     * bare cmd 7 there would be relayed to whoever the BS is pinned to (or
     * dropped), and on a pad with two rockets simulating, a broadcast stop
     * would hit the neighbour. iOS does exactly this.
     */
    public fun stopSimulation() {
        sessionScope.launch {
            val focus = _focusRocketId.value
            val frame = if (isBaseStation && focus != null) {
                Commands.relayToRocket(focus, Commands.bare(BleCommandId.SIM_STOP))
            } else {
                Commands.bare(BleCommandId.SIM_STOP)
            }
            writeCommand(frame)
            clearSimBannerNow()
            noteRelayOrderNow(RelayOrder.Kind.SIMULATION, on = false)
        }
    }

    private val _relayOrders = MutableStateFlow<Map<RelayOrder.Kind, RelayOrder.Open>>(emptyMap())

    private val _restoredFlightAnswer = MutableStateFlow<RestoredFlight.Answer?>(null)

    /**
     * What came of [endRestoredFlight]; null when it was not asked, or once the
     * flight has ended.
     */
    public val restoredFlightAnswer: StateFlow<RestoredFlight.Answer?> = _restoredFlightAnswer.asStateFlow()
    private var restoredFlightWait: Job? = null

    /**
     * End a flight that the board took up again after a restart (cmd 69).  The
     * flight computer decides, and refuses unless the rocket lies still.
     */
    public fun endRestoredFlight() {
        restoredFlightWait?.cancel()
        restoredFlightWait = sessionScope.launch {
            // Before the write: the board's first answer can come during it.
            _restoredFlightAnswer.value = RestoredFlight.Answer.Asked
            writeCommand(Commands.bare(BleCommandId.END_RESTORED_FLIGHT))
            delay(RestoredFlight.WAIT_MS)
            if (_restoredFlightAnswer.value?.isOpen == true) _restoredFlightAnswer.value = RestoredFlight.Answer.Silent
        }
    }

    /** What was asked of a rocket through this base station and is not done ([RelayOrder], #2157 T11-S5). */
    public val relayOrders: StateFlow<Map<RelayOrder.Kind, RelayOrder.Open>> = _relayOrders.asStateFlow()

    /** From now on the rocket's frames are watched for what was just asked of it. */
    public fun noteRelayOrder(kind: RelayOrder.Kind, on: Boolean) {
        sessionScope.launch { noteRelayOrderNow(kind, on) }
    }

    private fun noteRelayOrderNow(kind: RelayOrder.Kind, on: Boolean) {
        val focus = _focusRocketId.value
        if (!isBaseStation || focus == null) return
        _relayOrders.value += kind to RelayOrder.Open(RelayOrder(kind, on, focus, clock(), focusedPadGapMs))
        refreshRelayOrders()
    }

    public fun forgetRelayOrder(kind: RelayOrder.Kind) {
        sessionScope.launch { _relayOrders.value -= kind }
    }

    /**
     * With every frame of the followed rocket, and every 2 s so that a rocket
     * that is not heard runs out of time too.
     */
    private fun refreshRelayOrders() {
        if (_relayOrders.value.isEmpty()) return
        val now = clock()
        val open = mutableMapOf<RelayOrder.Kind, RelayOrder.Open>()
        for ((kind, one) in _relayOrders.value) {
            // Another rocket is on screen: the answer would stand under its buttons.
            if (!isBaseStation || one.order.rocketId != _focusRocketId.value) continue
            val remote = remoteMap[one.order.rocketId] ?: continue
            val outcome = one.order.outcome(RelayOrder.says(kind, remote.telemetry), remote.lastSeenMs, now)
            if (outcome != RelayOrder.Outcome.DONE) open[kind] = one.copy(outcome = outcome)
            // No simulation: its banner would stay up for good.
            val failed = outcome == RelayOrder.Outcome.NO_ANSWER || outcome == RelayOrder.Outcome.NOT_DONE
            if (failed && kind == RelayOrder.Kind.SIMULATION && one.order.on) clearSimBannerNow()
        }
        _relayOrders.value = open
    }

    /**
     * #1084: start/stop the FC's closed-loop bench mix (cmds 15/16). Direct
     * links only — the base station has no dispatch for 15/16, so on a relay
     * link this would be a tap that goes nowhere (iOS hides the control there
     * for the same reason).
     */
    public fun setGroundTestActive(active: Boolean) {
        if (isBaseStation) return
        sessionScope.launch {
            writeCommand(Commands.bare(
                if (active) BleCommandId.GROUND_TEST_START else BleCommandId.GROUND_TEST_STOP,
            ))
            _groundTestActive.value = active
            if (active) clearStartRefusal()
        }
    }

    /** The servo test's [angles] (cmd 24), if they need not wait ([servoTestHold]). */
    public fun sendServoTest(angles: List<Double>) {
        refreshTelemetryAge()
        // Not sent, nothing new was asked for: what the last one came to stands.
        if (_servoTestHold.value != null) return
        sendCommandFrame(Commands.servoTestAngles(angles))
        clearStartRefusal()
    }

    public fun sendServoTestStop() {
        sendBareCommand(BleCommandId.SERVO_TEST_STOP)
        if (_startRefusal.value?.test == StartRefusal.Test.SERVO_TEST) clearStartRefusal()
    }

    public fun clearStartRefusal() {
        _startRefusal.value = null
    }

    private fun foldStartRefusal(cmd: Int, reason: Int) {
        // #2157, GAP-U18: the base station answers a scan it does not start the
        // same way. The page stops waiting and says why.
        if (cmd == ScanStart.COMMAND) {
            scanGeneration += 1          // the wait for a result is over
            _isScanning.value = false
            _scanProblem.value = ScanStart.refused(reason)
            return
        }
        val test = StartRefusal.Test.entries.firstOrNull { it.cmd == cmd } ?: return
        // Its banner went up with the tap, and nothing is running.  A simulation
        // from before that is still flying keeps SIM MODE up by its telemetry.
        when (test) {
            StartRefusal.Test.SIMULATION -> clearSimBannerNow()
            StartRefusal.Test.GROUND_TEST -> _groundTestActive.value = false
            StartRefusal.Test.SERVO_TEST -> Unit
        }
        _startRefusal.value = StartRefusal(test, reason)
    }

    public fun clearSimBanner() {
        sessionScope.launch { clearSimBannerNow() }
    }

    internal fun clearSimBannerNow() {
        _simLaunched.value = false
        simSawNonReady = false
    }

    /**
     * Kick off a base-station frequency scan (cmd 60).  #385: a wedge timeout
     * ([ScanStart.resultWaitSec], generation-guarded) clears the spinner if the
     * 0xAA result notification is lost.
     */
    public fun startFrequencyScan(startMHz: Float, stopMHz: Float, stepKHz: Int, dwellMs: Int) {
        sessionScope.launch {
            _scanSamples.value = emptyList()
            _scanProblem.value = null
            _isScanning.value = true
            val now = clock()
            val hearsOwn = _remoteRockets.value.any { now - it.lastSeenMs <= RadioLines.BASE_LOOKS_AFTER_SEC * 1000 }
            val channel = _rocketConfig.value?.loraFreqMHz
            scanOwnOnMHz = channel.takeIf { hearsOwn }
            // Without a rocket of its own the others may well be the rocket's
            // own packets, on another network ID ([RadioLines.otherNetwork]).
            scanOthersOnMHz = channel.takeIf { hearsOwn && hearsOthersOnChannel() }
            val range = ScanRange(startMHz.toDouble(), stopMHz.toDouble(), stepKHz.toDouble(), dwellMs.toDouble())
            val wait = ScanStart.resultWaitSec(minOf(range.channels, ScanRange.MOST_CHANNELS), range.dwellMs)
            scanGeneration += 1
            val gen = scanGeneration
            sessionScope.launch {
                delay((wait * 1000).toLong())
                if (_isScanning.value && scanGeneration == gen) {
                    _isScanning.value = false
                    _scanProblem.value = ScanStart.NO_RESULT
                }
            }
            writeCommand(Commands.frequencyScan(startMHz, stopMHz, stepKHz, dwellMs))
        }
    }

    /**
     * #435 fire-and-forget Drift-Cast aim point (cmd 28).  Sending proves
     * NOTHING — success is gated on the guid_target echo; use
     * [sendFlightStabilizationPointConfirming] for the confirmed flow.
     */
    public fun sendFlightStabilizationPoint(lat: Double, lon: Double, altitudeM: Float) {
        sessionScope.launch { writeCommand(Commands.flightStabilizationPoint(lat, lon, altitudeM)) }
    }

    /**
     * Cmd-28 round-trip with the #435 confirmation state machine
     * ([FlightStabilizationSendFlow] owns the attribution rules; iOS DriftCastSendButton
     * owns this loop).  Captures the echo-seq baseline, sends, then feeds
     * every echo frame to the flow until it settles or [timeoutMs] elapses
     * (6 s on iOS) — a provisional reject settles as Failed only at timeout.
     */
    public suspend fun sendFlightStabilizationPointConfirming(
        lat: Double,
        lon: Double,
        altitudeM: Float,
        timeoutMs: Long = FLIGHT_STABILIZATION_CONFIRM_TIMEOUT_MS,
    ): FlightStabilizationSendFlow.Verdict {
        val flow = FlightStabilizationSendFlow(
            baselineSeq = _flightStabilizationEcho.value?.seq ?: -1,
            sentLat = lat,
            sentLon = lon,
        )
        try {
            withTimeout(timeoutMs) {
                _echoFrames
                    .onSubscription { writeCommand(Commands.flightStabilizationPoint(lat, lon, altitudeM)) }
                    .first { echo ->
                        flow.onEcho(echo)
                        flow.verdict != FlightStabilizationSendFlow.Verdict.Waiting
                    }
            }
        } catch (_: TimeoutCancellationException) {
            flow.onTimeout()
        }
        return flow.verdict
    }

    // ── #1629: the six-face accelerometer calibration ────────────────────
    //
    // Four round trips over one frame kind, 0xD1 (the fourth, 80, the
    // high-g's alignment).  Callable from any
    // dispatcher, as ActiveRocketSyncer.runPadCalibration is: they only
    // collect [accelCalFrames] and queue their write on the session's own
    // dispatcher, subscribed before it goes out so a fast answer cannot slip
    // past.  The flight computer's answers carry no request id, so the screen
    // runs one at a time; overlapping them would make the attribution a guess.

    /**
     * Read the stored offset back (command 77): the first 0xD1 frame inside
     * [timeoutMs], or null — which is also what a flight computer without
     * the calibration gives.
     */
    public suspend fun readAccelCal(timeoutMs: Long = AccelSixFace.READ_TIMEOUT_MS): AccelCalStatus? =
        awaitAccelCalFrame(Commands.bare(BleCommandId.ACC_CAL_READ), timeoutMs)

    /**
     * One face window (command 78), attributed by [AccelSixFace.Sequencer]:
     * frames before this window's MEASURING are ignored, a FAILED with no
     * samples in its place is a refusal, and the first DONE or FAILED after
     * it is the result.  [onWindowOpen] runs, on the caller's dispatcher,
     * when the MEASURING lands: the 3 s the board must be held still start
     * then.
     */
    public suspend fun measureAccelFace(
        timeoutMs: Long = AccelSixFace.FACE_TIMEOUT_MS,
        onWindowOpen: () -> Unit = {},
    ): AccelSixFace.Measurement {
        if (!_isConnected.value) return AccelSixFace.Measurement.NotConnected
        val seq = AccelSixFace.Sequencer()
        withTimeoutOrNull(timeoutMs) {
            _accelCalFrames
                .onSubscription { sendCommandFrame(Commands.bare(BleCommandId.ACC_FACE_MEASURE)) }
                .first { frame ->
                    val wasOpen = seq.windowOpen
                    val settled = seq.onFrame(frame) != null
                    if (!wasOpen && seq.windowOpen) onWindowOpen()
                    settled
                }
        }
        return seq.outcome ?: AccelSixFace.Measurement.NoAnswer
    }

    /**
     * Store and apply an offset (command 76: board frame, m/s²; all zero
     * clears it), then read it back (77) — the script's write_offset: the
     * answer to 76 first, for up to [applyTimeoutMs], then the 77.  A flight
     * computer that refuses the write in flight or after landing sends
     * nothing for it, and the read-back then shows what it kept.
     */
    public suspend fun applyAccelCal(
        offsetX: Float,
        offsetY: Float,
        offsetZ: Float,
        applyTimeoutMs: Long = AccelSixFace.APPLY_TIMEOUT_MS,
        readTimeoutMs: Long = AccelSixFace.READ_TIMEOUT_MS,
    ): AccelSixFace.Applied {
        val answer = awaitAccelCalFrame(Commands.accelCalApply(offsetX, offsetY, offsetZ), applyTimeoutMs)
        return AccelSixFace.Applied(answer, readAccelCal(readTimeoutMs))
    }

    /**
     * Store or clear the high-g's alignment (command 80), then read it back
     * (77) — the script's write_high_g, in [applyAccelCal]'s shape: the
     * answer to 80 first, for up to [applyTimeoutMs], then the 77.  An older
     * flight computer, or an older out computer that does not relay 80, sends
     * nothing for it, and its read-back then carries no high-g.
     */
    public suspend fun applyHighGCal(
        write: AccelSixFace.HighGWrite,
        applyTimeoutMs: Long = AccelSixFace.APPLY_TIMEOUT_MS,
        readTimeoutMs: Long = AccelSixFace.READ_TIMEOUT_MS,
    ): AccelSixFace.Applied {
        val answer = awaitAccelCalFrame(Commands.highGCalApply(write.op, write.matrix, write.bias), applyTimeoutMs)
        return AccelSixFace.Applied(answer, readAccelCal(readTimeoutMs))
    }

    /**
     * A save or a clear of the calibration, in iOS AccelCalFlow's order: the
     * offset (76) and its read-back, then — when [highG] is given
     * ([AccelSixFace.highGAfterSave] / [AccelSixFace.highGAfterClear]) — the
     * high-g's write (80) and its read-back.  The high-g goes out whatever
     * the offset's read-back said, as on iOS.  [onOffset] runs, on the
     * caller's dispatcher, as soon as the offset's report is in, so the
     * screen can show it while the high-g's is still out.
     */
    public suspend fun writeAccelCal(
        isClear: Boolean,
        sent: List<Float>,
        highG: AccelSixFace.HighGWrite?,
        onOffset: (AccelSixFace.WriteReport) -> Unit = {},
    ): AccelSixFace.Written {
        val a = applyAccelCal(sent[0], sent[1], sent[2])
        val offset = AccelSixFace.WriteReport(isClear, sent, a.final)
        onOffset(offset)
        val w = highG ?: return AccelSixFace.Written(offset, null)
        return AccelSixFace.Written(offset, AccelSixFace.HighGWriteReport(w, applyHighGCal(w).final))
    }

    /**
     * Command 83: a save, a clear, a restart or a report of the gnss-sdr-dev
     * board's IMU mounting, with the app's id for it. The answers come as
     * [sdrAlignFrames], the id echoed ([BoardAlign.Flow]).
     */
    public fun sendSdrAlign(op: Int, id: Int): Unit = sendCommandFrame(Commands.sdrAlign(op, id))

    private suspend fun awaitAccelCalFrame(frame: ByteArray, timeoutMs: Long): AccelCalStatus? {
        if (!_isConnected.value) return null
        return withTimeoutOrNull(timeoutMs) {
            _accelCalFrames.onSubscription { sendCommandFrame(frame) }.first()
        }
    }

    // ── DeviceIdentityPusher (#547 registry push-through) ────────────────

    override fun sendSetUnitName(name: String) {
        sessionScope.launch { writeCommand(Commands.setUnitName(name)) }
    }

    override fun sendSetNetworkId(nid: Int) {
        sessionScope.launch { writeCommand(Commands.setNetworkId(nid)) }
    }

    override fun sendSetRocketId(rid: Int) {
        sessionScope.launch { writeCommand(Commands.setRocketId(rid)) }
    }

    // ─────────────────────────────────────────────────────────────────────
    // Internals
    // ─────────────────────────────────────────────────────────────────────

    /**
     * Write a command; true once the device has acknowledged it.  Not
     * connected, it is silently dropped (iOS "Cannot send command: not
     * connected").  [noted]: see [counted].
     */
    private suspend fun writeCommand(
        frame: ByteArray,
        noted: (SettingsLink) -> SettingsLink = { it.withWrite(frame[0].toInt() and 0xFF) },
    ): Boolean = counted(frame, noted) {
        transport.write(TrCharacteristic.COMMAND, frame, withResponse = true)
        true
    }.isSuccess

    /**
     * [write] gives the command in [frame] to the transport: true once the
     * device has acknowledged it, false when it was dropped instead, as any is
     * while the board waits for the proof.
     *
     * One that the out computer hands on is numbered in [settingsLink] as the
     * transport gets it, and answered there by that number: the transport makes
     * the writes one after the other.  [noted] notes it, or gives it no number.
     */
    private suspend fun counted(
        frame: ByteArray,
        noted: (SettingsLink) -> SettingsLink = { it.withWrite(frame[0].toInt() and 0xFF) },
        write: suspend () -> Boolean,
    ): Result<Boolean> {
        // Before the proof the board would acknowledge any other one, and drop it.
        val command = frame[0].toInt() and 0xFF
        if (!owner.isLetIn && command != BleCommandId.OWNER_PROOF && command != BleCommandId.SET_OWNER) {
            return Result.success(false)
        }
        val before = _settingsLink.value.writes
        if (_isConnected.value && command !in BleCommandId.KEPT_BY_OUT_COMPUTER) {
            updateSettingsLink(noted)
        }
        val number = _settingsLink.value.writes
        val written = runCatching { write() }
        // One cut off by the link dropping says nothing about the board.
        if (number > before && currentCoroutineContext().isActive && _isConnected.value) {
            updateSettingsLink { it.withAnswer(number, failed = written.getOrNull() != true, nowMs()) }
        }
        return written
    }

    /** Fresh phone time (unique sim filenames — iOS sendTimeSync before cmd 5). */
    public fun sendTimeSync() {
        sessionScope.launch { sendTimeSyncNow() }
    }

    private suspend fun sendTimeSyncNow() {
        val t = Instant.ofEpochMilli(clock()).atOffset(ZoneOffset.UTC)
        writeCommand(
            Commands.timeSync(
                year = t.year,
                month = t.monthValue,
                day = t.dayOfMonth,
                hour = t.hour,
                minute = t.minute,
                second = t.second,
            ),
        )
    }

    public companion object {
        /** What waits for the end of a file ([sendsFile]) says so. */
        public const val SENDS_FILE_TEXT: String = "The board is still sending a file. Wait until it is done."

        /** The servo test on a link that is up, but silent. */
        public const val SILENT_TEXT: String = "Waiting for telemetry from the board..."

        /** BLE 5 max — the OC/BS grant what they can (iOS negotiates ~185). */
        public const val REQUESTED_MTU: Int = 517

        /** iOS asyncAfter(1.0) between discovery and the cmd-20 readback. */
        public const val CONNECT_CONFIG_DELAY_MS: Long = 1_000

        /** A board that has said nothing by then is asked for its hello. */
        public const val ASK_FOR_HELLO_MS: Long = 2_000

        /** iOS `BLEDevice.contTestPendingWindow` — the continuity-test
         *  round-trip allowance before displays trust "ps" bits again. */
        public const val CONT_TEST_PENDING_WINDOW_MS: Long = 2_500

        /**
         * #1629: how long an IDLE mag-cal frame counts as the answer to a read.
         * The out computer serves queued commands about once a second, behind
         * whatever the settings sync queued first.
         */
        public const val CAL_READ_WINDOW_MS: Long = 30_000

        /** iOS `BLEDevice.contTestPendingWindowRelay` — the same allowance
         *  over LoRa, where the test rides the uplink and the reading the
         *  next downlink frames (#1650). */
        public const val CONT_TEST_PENDING_WINDOW_RELAY_MS: Long = 8_000

        /** A pyro command whose turn at the link comes later than this is
         *  dropped: the board's own limit (PyroTestAgePolicy.h kMaxAgeMs). */
        public const val PYRO_WRITE_MAX_WAIT_MS: Long = 2_000

        /** iOS asyncAfter(0.5) between the cmd-2 write and the explicit read. */
        public const val FILE_LIST_READ_DELAY_MS: Long = 500

        /**
         * How long [fileListPage] waits for a list. A base station answers one
         * in under a second (iOS `BaseLogFetch.answerWithin`).
         */
        public const val FILE_LIST_ANSWER_MS: Long = 5_000

        /** iOS 3.0 s download stall timer. */
        public const val DOWNLOAD_STALL_MS: Long = 3_000

        /** How long a board may take to start sending a file (iOS `firstPieceLimit`). */
        public const val FIRST_PIECE_MS: Long = 30_000

        /** iOS 2.0 s RSSI poll (also drives the #390 staleness overlay). */
        public const val RSSI_POLL_MS: Long = 2_000

        /** iOS `BLEDevice.focusPinGraceInterval` — no heal for 20 s after any pin write (#1052). */
        public const val FOCUS_PIN_GRACE_MS: Long = 20_000

        /** iOS `BLEDevice.focusPinStaleAfter` — the pinned rocket counts as gone after 15 s of silence (#1052). */
        public const val FOCUS_PIN_STALE_AFTER_MS: Long = 15_000

        /** Mirrors the BS firmware's BLE_TELEMETRY_STALE_MS. */
        public const val RELAY_STALE_THRESHOLD_MS: Long = 3_000

        /** iOS 180 s #159 power-on watchdog. */
        public const val POWER_ON_WATCHDOG_MS: Long = 180_000

        /** The longest a frequency change takes ([FrequencyMove]), and a margin. iOS: 10 s. */
        public const val FREQUENCY_MOVE_TIMEOUT_MS: Long = 10_000

        /** iOS 75 s #385 scan-result wedge timeout. */
        public const val SCAN_RESULT_TIMEOUT_MS: Long = 75_000

        /** iOS 6 s Drift-Cast confirmation window. */
        public const val FLIGHT_STABILIZATION_CONFIRM_TIMEOUT_MS: Long = 6_000

        /** `[offset u32][len u16][flags u8]`. */
        public const val CHUNK_HEADER_SIZE: Int = 7
    }
}

/** What the app asks about a connected board ([DeviceSession.asked]). */
public enum class BoardQuestion {
    /** To set it up: its name, its IDs and its rocket. */
    SET_UP,
}

/** Identity readback mirror (iOS: the @Published identity fields). */
public data class DeviceIdentity(
    val unitId: String = "",
    val unitName: String = "",
    val networkId: Int = 0,       // u8
    val rocketId: Int = 0,        // u8
    val deviceType: BleDeviceType = BleDeviceType.UNKNOWN,
    /** Connected device's fw stamp (#8) — the OC's, on a rocket link. */
    val firmwareVersion: String = "",
    /** FC's own fw stamp, OC-relayed (#8 Phase 4); FC OTA rollback compares THIS. */
    val fcFirmwareVersion: String = "",
    /**
     * #773 step 2: the revision each board was PROVISIONED with, from its own
     * NVS, surviving an OTA. Null when the board never was — which is a real
     * state, not a missing value, and must never read as agreement. Distinct
     * from anything in [firmwareVersion], which is the image's claim about
     * itself and stays wrong forever on a wrongly flashed board.
     */
    val fcBoardRev: String? = null,
    val ocBoardRev: String? = null,
    /** The GNSS receiver the FC found ("u-blox", "mosaic-G5"); null for none, or not said. */
    val fcGnss: String? = null,
    /**
     * Whether each computer's running image has confirmed itself
     * ("fc_identity" "oc_ok" / "fc_ok"): false while it would still go back to
     * its previous image at a restart; null when its firmware does not say.
     * The out computer sets the flight computer's back to false when it boots
     * a relayed image. A rocket update waits for these
     * (docs/plans/rocket-firmware-bundle.md, Phase 3).
     */
    val ocImageConfirmed: Boolean? = null,
    val fcImageConfirmed: Boolean? = null,
)

/**
 * A pyro test the out computer refused (0xCE, iOS `PyroTestRefusal`): [cmd] 35
 * continuity or 36 fire, [channel] 1..4, [reason] 1 = FC rail off, 2 =
 * INFLIGHT, 3 = pack overvoltage (fire only), 4 = it waited too long
 * ([PYRO_REFUSED_TOO_OLD]); [atMs] is the session-clock arrival time.
 */
public data class PyroTestRefusal(
    val cmd: Int,
    val channel: Int,
    val reason: Int,
    val atMs: Long,
)

/**
 * Refusal reason 4: the command waited too long, on the rocket's board, on the
 * base station or in this app's own Bluetooth queue. No fire took place.
 */
public const val PYRO_REFUSED_TOO_OLD: Int = 4

/**
 * What the test-fire screen says when the rocket refuses a fire. The codes are
 * append-only (TR_BLE_To_APP.h, sendPyroTestRefusal); one this build does not
 * know is given as its number rather than guessed at.
 *
 * iOS twin: `PyroTestRefusal.fireRefusalText(reason:)`; both apps say the same.
 */
public fun pyroFireRefusalText(reason: Int): String = when (reason) {
    1 -> "Rocket refused the fire — power is off"
    2 -> "Rocket refused the fire — it is in flight"
    3 -> "Rocket refused the fire — battery voltage too high"
    // Not "Rocket": the base station, or this app, refuses one the same way.
    PYRO_REFUSED_TOO_OLD -> "Fire refused — the command waited too long"
    else -> "Rocket refused the fire — reason $reason"
}

/**
 * A test the rocket was asked for and did not start (0xD6): the command waited
 * too long, e.g. while the out computer was sending a file.  Run then, it
 * would move the fins, or begin a simulated flight, minutes after the tap.
 * [reason] is from the list of [PyroTestRefusal]; the rocket sends only
 * [PYRO_REFUSED_TOO_OLD] so far, and one this build has no text for is given as
 * its number.  iOS twin: `StartRefusal`; the same texts.
 */
public data class StartRefusal(val test: Test, val reason: Int) {

    /** By the BLE [cmd] that starts it.  A simulation's config (5) counts as its start. */
    public enum class Test(public val cmd: Int, internal val label: String) {
        SIMULATION(BleCommandId.SIM_START, "Simulation"),
        GROUND_TEST(BleCommandId.GROUND_TEST_START, "Ground test"),
        SERVO_TEST(BleCommandId.SERVO_TEST, "Servo test"),
    }

    public val text: String
        get() = "${test.label} not started — " +
            if (reason == PYRO_REFUSED_TOO_OLD) "the command waited too long" else "reason $reason"
}

/** One rocket seen via this base-station link's LoRa relay (iOS RemoteRocket). */
public data class RelayedRocket(
    val rocketId: Int,
    val unitName: String,
    val telemetry: TelemetryData,
    /** Session-clock millis of when the rocket was last heard ([heardAtMs] of its last live frame). */
    val lastSeenMs: Long,
    /** The last non-empty relayed name ("run"); seeded from [unitName]. */
    val lastHeardName: String? = unitName.ifEmpty { null },
    /** Session-clock millis of the name changes inside the alternation window. */
    val nameChangeTimesMs: List<Long> = emptyList(),
    /** When two name changes inside the window were last seen; null = never. */
    val nameAlternationSeenAtMs: Long? = null,
    /** The last few frames actually heard (live), for [padGapMs]. */
    val recentFrames: LoraPadPacing.RecentFrames = LoraPadPacing.RecentFrames(),
) {
    /**
     * Which board the base station says is on this board ID, from the LAST
     * frame ("rui": its hardware ID, "" for not known now, null for not
     * sent). Never held over from an earlier frame: "not known now" is the
     * base station taking its word back, after the board restarted or another
     * was switched on in its place. iOS `RemoteRocket.relayedUnitID`.
     */
    public val relayedUnitId: String? get() = telemetry.sourceUnitId

    /**
     * The last frame's freshness, never better than how long ago the rocket
     * was heard: [DeviceSession.effectiveDataStatus] for any rocket, followed
     * or not.  iOS `RemoteRocket.effectiveDataStatus`.
     */
    public fun effectiveDataStatus(nowMs: Long): TelemetryData.DataStatus =
        if (telemetry.dataStatus != TelemetryData.DataStatus.SYNCING &&
            nowMs - lastSeenMs > DeviceSession.RELAY_STALE_THRESHOLD_MS
        ) {
            TelemetryData.DataStatus.STALE
        } else {
            telemetry.dataStatus
        }

    /**
     * The spacing this rocket keeps between frames right now, ms; 0 = the
     * usual rate ([LoraPadPacing.relayGapMs]).  [baseStation] is the relaying
     * base station's readback: its region and modulation are the rocket's.
     * iOS `RemoteRocket.padGapMs(baseStation:)`.
     */
    public fun padGapMs(baseStation: RocketConfig?): Long =
        LoraPadPacing.relayGapMs(telemetry, baseStation, recentFrames.sendingFast)

    /**
     * #1650: true while this rocket ID looks like two rockets (iOS
     * `RemoteRocket.duplicateIDSuspected`). Two rockets set to the same ID
     * reach the base station as ONE rocket whose relayed name flips between
     * theirs, frame by frame. The base station says so itself with "dup" when
     * its firmware knows how; the name alternation is the app's own view of
     * the same symptom, so an older base station still gets the warning and
     * the pyro block.
     */
    public fun duplicateIdSuspected(nowMs: Long): Boolean {
        if (telemetry.duplicateIdSuspected) return true
        val seen = nameAlternationSeenAtMs ?: return false
        return nowMs - seen <= NAME_ALTERNATION_HOLD_MS
    }

    /**
     * Fold one relayed name into the alternation check. A rename is one
     * change, so it takes two inside the window; a frame without a name
     * (trimmed, or before the beacon) says nothing either way.
     */
    public fun noteRelayedName(name: String?, nowMs: Long): RelayedRocket {
        if (name.isNullOrEmpty()) return this
        val last = lastHeardName
        if (last == null || last == name) return copy(lastHeardName = name)
        val changes = (nameChangeTimesMs + nowMs)
            .filter { nowMs - it <= NAME_ALTERNATION_WINDOW_MS }
        return copy(
            lastHeardName = name,
            nameChangeTimesMs = changes,
            nameAlternationSeenAtMs = if (changes.size >= 2) nowMs else nameAlternationSeenAtMs,
        )
    }

    public companion object {
        /** iOS `RemoteRocket.nameAlternationWindow`. */
        public const val NAME_ALTERNATION_WINDOW_MS: Long = 10_000

        /** iOS `nameAlternationHold`: long enough that a rocket briefly out
         *  of range does not clear the flag between alternations. */
        public const val NAME_ALTERNATION_HOLD_MS: Long = 30_000
    }
}

/** Download progress mirror (iOS isDownloading/downloadingFilename/downloadProgress). */
public data class DownloadProgress(
    val filename: String? = null,
    val progress: Double = 0.0,
    val active: Boolean = false,
    /** How much of the file is here, and its size in the file list (0 = not given). */
    val receivedBytes: Long = 0,
    val totalBytes: Long = 0,
)

/**
 * Typed outcome of [DeviceSession.downloadFile] — iOS collapses all failures
 * to a nil URL; the reasons are preserved here.
 */
public sealed interface DownloadResult {
    /**
     * Assembled file bytes (EOF, or a stall with no known shortfall).
     * [listedSize] is the size the file list promised (0 = unknown). When the
     * bytes come up short of it, the device ended the transfer itself (EOF,
     * its byte count matching what arrived): the missing bytes are ones it did
     * not send, not ones lost on the link — see [isShortOfListing].
     */
    public class Success(
        public val bytes: ByteArray,
        public val listedSize: Int = 0,
    ) : DownloadResult {
        /** Kept although short of the listing: the caller must say so. */
        public val isShortOfListing: Boolean get() = listedSize > 0 && bytes.size < listedSize

        override fun equals(other: Any?): Boolean =
            other is Success && bytes.contentEquals(other.bytes) && listedSize == other.listedSize

        override fun hashCode(): Int = 31 * bytes.contentHashCode() + listedSize

        override fun toString(): String =
            if (isShortOfListing) "Success(${bytes.size} of $listedSize listed bytes)"
            else "Success(${bytes.size} bytes)"
    }

    /** #526 EOF|ABORT — the device could not finish; nothing is kept. */
    public data object Aborted : DownloadResult

    /** Fewer bytes than the file list promised, or a gap. */
    public data object Incomplete : DownloadResult

    /** Not one byte came. */
    public data object NoAnswer : DownloadResult

    /** The link dropped mid-transfer. */
    public data object Disconnected : DownloadResult

    /** A download is already in flight on this session, or the board still sends the file of one that failed. */
    public data object Busy : DownloadResult

    /** Not connected / the cmd-4 write failed. */
    public data object NotConnected : DownloadResult
}
