package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.Klobuchar
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.RollWaypoint
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.protocol.SensorCalStatus
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.CoroutineStart
import kotlinx.coroutines.Job
import kotlinx.coroutines.async
import kotlinx.coroutines.coroutineScope
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.drop
import kotlinx.coroutines.flow.filter
import kotlinx.coroutines.flow.filterNotNull
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.flow.mapNotNull
import kotlinx.coroutines.flow.onSubscription
import kotlinx.coroutines.launch
import kotlinx.coroutines.withTimeoutOrNull
import java.util.UUID

/**
 * Reconciles the connected rocket's own settings with the app's profile for
 * that airframe (#132, #915) — port of iOS ActiveRocketSyncer.swift.  The
 * ROCKET is source-of-truth on connect: it reports what it has, the app
 * adopts it into the board's settings set in the rocket it is in
 * (docs/plans/rockets-and-devices.md), and nothing is written to the vehicle
 * unless the user asks — or edited that set while the board was away: those
 * groups ([RocketProfile.pendingGroups]) keep the app's values and are sent.
 *
 * A board in no rocket waits ([SyncState.NeedsRocket]) until the user puts it
 * in one; moving the connected board to another rocket re-runs the connect.
 *
 * Why this way round (#915 reverses #132): the rocket persists essentially
 * its whole config in NVS and reloads it at boot, so it already remembers
 * what it was configured as.  Under the old rule, connecting while the phone
 * held a different airframe's profile silently reconfigured the vehicle —
 * fourteen config frames inside two seconds, no user action, no UI notice.
 *
 * The whole profile still goes out on an explicit act: switching the active
 * profile onto a connected rocket, or [pushProfileToRocket] from the UI.
 * The readback covers only about half the editable surface, so
 * [unreportedGroups] names what the app cannot verify.
 *
 * Single-writer: all entry points run on the fleet dispatcher via [scope].
 */
public class ActiveRocketSyncer(private val scope: CoroutineScope) {

    public sealed interface SyncState {
        public data object Idle : SyncState          // not attached / base station
        public data object AwaitingSync : SyncState  // readback not in yet (#375)
        public data object NoProfile : SyncState
        /**
         * The board is in no rocket: nothing is read or sent until the user
         * picks one (the setup sheet, or "Which rocket is <board> in?").
         */
        public data class NeedsRocket(val unitId: String, val boardName: String) : SyncState
        public data object Syncing : SyncState       // explicit whole-profile push in flight
        public data object Synced : SyncState        // profile and rocket agree on all reported
        /**
         * The rocket reported settings the profile disagreed with; the profile
         * was updated to match and these groups changed (#915).  Informational,
         * not a fault — the rocket kept flying what it had.
         */
        public data class Adopted(val groups: List<String>) : SyncState
        public data class Failed(val message: String) : SyncState
    }

    /**
     * One editable settings group = the command frame(s) that carry it.
     * Enum order IS the connect-time wire order — keep it stable.
     */
    public enum class ConfigGroup(storedAs: String? = null) {
        SERVO, PID, SERVO_ENABLE, GAIN_SCHEDULE, ROLL_CONTROL, ROLL_PROFILE,
        // #1095: orientation and logging rate are separate frames and separate
        // controls; one group sent BOTH on every edit, so changing the mounting
        // orientation also re-pushed the IMU rate (and vice versa). iOS sends
        // per field. Inert today because the two profile fields are only ever
        // written by their own controls — split before that stops being true.
        FLIGHT_STABILIZATION("GUIDANCE"), FIN_LAYOUT, CAMERA, IMU_ORIENT, IMU_RATE,
        // cmd 79, after the rate as on iOS: it moves the rate's limit.
        GNSS_LOG,
        // cmd 81, after the GNSS log as on iOS.
        ANTENNA_OFFSET,
        PYRO,
        ;

        /**
         * The name a queue of offline edits ([RocketProfile.pendingGroups])
         * stores this group under, the same on iOS.  The constant's own name,
         * except flight stabilization: it keeps "GUIDANCE", the name its
         * queues were first stored under, so a build from either side of the
         * rename reads the other's queue.
         */
        public val storedName: String = storedAs ?: name
    }

    /** Cal is board-specific — it can't be blindly pushed. */
    public sealed interface CalAdvisory {
        public data object None : CalAdvisory
        public data object Missing : CalAdvisory
        public data class BoardMismatch(val savedOn: String, val current: String) : CalAdvisory
        public data object RocketHasUnsavedCal : CalAdvisory
    }

    private val _syncState = MutableStateFlow<SyncState>(SyncState.Idle)
    public val syncState: StateFlow<SyncState> = _syncState.asStateFlow()

    private val _magCalAdvisory = MutableStateFlow<CalAdvisory>(CalAdvisory.None)
    public val magCalAdvisory: StateFlow<CalAdvisory> = _magCalAdvisory.asStateFlow()

    private val _sensorCalAdvisory = MutableStateFlow<CalAdvisory>(CalAdvisory.None)
    public val sensorCalAdvisory: StateFlow<CalAdvisory> = _sensorCalAdvisory.asStateFlow()

    /**
     * The settings set this attach reconciled: the board's set in the rocket
     * it is in.  Null until then, and while the board is in no rocket.  Edits
     * reach the board only through this set ([pushGroup]).
     */
    private val _boundSettingsId = MutableStateFlow<UUID?>(null)
    public val boundSettingsId: StateFlow<UUID?> = _boundSettingsId.asStateFlow()

    /**
     * The groups the last connect pass sent because they were edited offline
     * (or owed after a move): "Sent changes made offline: Pyro, PID".  Apart
     * from [SyncState.Adopted], which names what was READ from the board.
     */
    private val _sentOfflineGroups = MutableStateFlow<List<ConfigGroup>>(emptyList())
    public val sentOfflineGroups: StateFlow<List<ConfigGroup>> = _sentOfflineGroups.asStateFlow()

    /**
     * Setting groups the CONNECTED rocket does not report back, so the app
     * shows the profile's values for them and cannot verify them against the
     * vehicle.  Empty once the firmware's config report has landed; the full
     * pre-report list on older firmware, and the servo/fin/flight stabilization groups on
     * a mini, which has none of that hardware.
     */
    private val _unreportedGroups = MutableStateFlow<List<String>>(emptyList())
    public val unreportedGroups: StateFlow<List<String>> = _unreportedGroups.asStateFlow()

    /**
     * Whether the app must send this rocket no settings now: a whole-rocket
     * firmware update is running on it or was left unfinished, so its two
     * computers may disagree, and a pyro config the new out computer saves is
     * one the old flight computer refuses ([RocketUpdatePlan.holdsSettings],
     * docs/plans/rocket-firmware-bundle.md).  Reading the rocket's settings
     * goes on; offline edits stay owed, a move into another rocket and Send
     * All send nothing, and the state says why ([HELD_TEXT]).  Set by
     * AppContainer (iOS: the dashboard); nothing is held by default.
     */
    public var settingsHold: (DeviceSession) -> Boolean = { false }

    private var session: DeviceSession? = null
    private var store: RocketProfileStore? = null
    private var jobs = mutableListOf<Job>()
    private var magCalReadPending = false
    private var sensorCalReadPending = false
    private var syncedTimer: Job? = null

    /**
     * The bound set had never been read from the board (factory defaults, no
     * pending groups): it matches the rocket by construction once read, so
     * every difference is the board's own settings arriving, not news.
     * Reported as Synced, and the late one-shots stay quiet, as they did for a
     * profile created from the readback before.
     */
    private var readingNewSet = false

    /**
     * Groups sent this attach — pending at connect, edited live, or Send all:
     * the late one-shot adopts (orientation, extras, camera, antenna) must not
     * take the board's older report of them back over what was just sent,
     * and the readback the session holds predates them.
     */
    private val protectedGroups = mutableSetOf<ConfigGroup>()

    /** The map watch for the attached board, launched once per attach. */
    private var mapWatchArmed = false

    /**
     * The orientation setting rides a LATER readback frame than the main
     * config, so the first adoption pass usually runs without it.  Armed once
     * per attach; never re-armed, so a later user edit isn't mistaken for a
     * rocket report.
     */
    private var orientAdoptArmed = false

    /** Armed once per attach, for the same reason as [orientAdoptArmed]. */
    private var extrasAdoptArmed = false
    private var pyroLimitsAdoptArmed = false

    /**
     * Armed once per attach when the first adoption found a camera type the
     * flight computer had not vouched for (#1472) — typically a phone that
     * connected before power-on.  Fires when a flight-computer-sourced one
     * lands; never re-armed, so a later user edit isn't mistaken for a report.
     */
    private var cameraAdoptArmed = false

    /**
     * The same for the GNSS antenna offset, adopted only from the flight
     * computer ("antsrc":"fc").  Its job is kept apart so the user's own
     * cmd 81 can cancel it (see [armAntennaAdopt]).  A
     * cmd 81 also sets the flag, so the one-shot is never armed after one.
     */
    private var antennaAdoptArmed = false
    private var antennaAdoptJob: Job? = null

    /**
     * Role at attach time.  A renamed device can mis-parse its type from the
     * BLE name until config_identity lands (the SUBSONIC case), so the role
     * isn't final — a role flip falls through to a full re-attach (#375).
     */
    private var attachedAsBaseStation = false

    public fun attach(session: DeviceSession, store: RocketProfileStore) {
        // Idempotent for the same pair under the same role (#375): redundant
        // re-attaches must not reset a Synced state; a NEW session object
        // (reconnect) or a corrected role falls through to full re-attach.
        if (session === this.session && store === this.store &&
            attachedAsBaseStation == session.isBaseStation
        ) return

        detach()
        this.session = session
        this.store = store
        attachedAsBaseStation = session.isBaseStation

        // #375 (the SUBSONIC case): the role is parsed from the BLE name and
        // isn't final until config_identity lands ~1 s in — a "nimble"-named
        // BS attaches as a rocket and would stick in AwaitingSync forever.
        // Watch for the flip ourselves; a fresh coroutine re-attaches so the
        // detach() inside doesn't cancel the job mid-collect.
        jobs += scope.launch {
            session.identity
                .map { it.deviceType == BleDeviceType.BASE_STATION }
                .distinctUntilChanged()
                .drop(1)
                .collect {
                    scope.launch {
                        val s = this@ActiveRocketSyncer.session ?: return@launch
                        val st = this@ActiveRocketSyncer.store ?: return@launch
                        attach(s, st)
                    }
                }
        }

        if (session.isBaseStation) {
            // BS is a read-only display of the active rocket; never pushed.
            _syncState.value = SyncState.Idle
            return
        }

        // Visible from the first moment we own this rocket: "connected but
        // not yet pushed" must never render as silent Idle (#375).
        _syncState.value = SyncState.AwaitingSync

        // Sync ONCE when the config readback AND the hardware id are both in
        // (unitId arrives in a later readback than the main config).
        //
        // #836 item 4: the id half of this gate used to read `id.unitId !=
        // null`. DeviceIdentity.unitId is a NON-NULLABLE String defaulting to
        // "", so that was a constant true and the gate collapsed to `cfg !=
        // null` — firing on the config frame alone, which by this comment's own
        // account arrives FIRST. onReadyToSync then ran with unitId == "":
        //
        //  - bindProfileToBoard() bailed on the empty id, so the board was
        //    never matched to its profile and an unfamiliar board was never
        //    adopted as its own. adoptRocketConfig() went on to write the
        //    connected rocket's settings into whatever profile happened to be
        //    ACTIVE — the #915 failure this class exists to prevent, inverted.
        //  - syncCal() then took magCalSyncAction("")'s `else` branch, because
        //    no stored cal was ever calibrated on "": the mag and sensor apply
        //    frames were never sent and a BoardMismatch advisory was raised
        //    against an empty id.
        //
        // The collector is a first(), so nothing re-ran the sync when the real
        // unitId arrived — the rocket flew on whatever calibration happened to
        // be in its NVS. (The profile store itself was never corrupted: both
        // bindProfileToBoard and RocketProfileStore.bind guard on empty.)
        jobs += scope.launch {
            combine(session.rocketConfig, session.identity) { cfg, id ->
                readyToSync(hasConfig = cfg != null, unitId = id.unitId)
            }
                .filter { it }
                .first()
            onReadyToSync()
        }

        // Connect-time cal READ replies (only honoured right after we ask).
        jobs += scope.launch {
            session.magCalStatus.filterNotNull().collect { status ->
                if (!magCalReadPending) return@collect
                magCalReadPending = false
                _magCalAdvisory.value =
                    if (status.subType == MagCalSubType.APPLIED) CalAdvisory.RocketHasUnsavedCal
                    else CalAdvisory.Missing
            }
        }
        jobs += scope.launch {
            session.sensorCalStatus.filterNotNull().collect { status ->
                if (!sensorCalReadPending) return@collect
                sensorCalReadPending = false
                _sensorCalAdvisory.value =
                    if (status.valid) CalAdvisory.RocketHasUnsavedCal else CalAdvisory.Missing
            }
        }

        // The board's rocket is chosen by the board → rocket map, never by
        // the active-profile id (#915's "a profile switch pushes" is now a
        // move: RocketProfileStore.moveBoard, watched in onReadyToSync).
    }

    public fun detach() {
        jobs.forEach { it.cancel() }
        jobs.clear()
        syncedTimer?.cancel()
        syncedTimer = null
        session = null
        store = null
        attachedAsBaseStation = false
        magCalReadPending = false
        sensorCalReadPending = false
        readingNewSet = false
        protectedGroups.clear()
        mapWatchArmed = false
        orientAdoptArmed = false
        extrasAdoptArmed = false
        pyroLimitsAdoptArmed = false
        cameraAdoptArmed = false
        antennaAdoptArmed = false
        antennaAdoptJob = null
        _syncState.value = SyncState.Idle
        _magCalAdvisory.value = CalAdvisory.None
        _sensorCalAdvisory.value = CalAdvisory.None
        _boundSettingsId.value = null
        _sentOfflineGroups.value = emptyList()
        _unreportedGroups.value = emptyList()
    }

    private fun onReadyToSync() {
        val s = session ?: return
        if (s.isBaseStation) return
        val st = store ?: return
        syncBoard()
        // Step 7: the user moved the attached board (or put it in its first
        // rocket) — run the connect again from finding its rocket.
        // UNDISPATCHED, after syncBoard: the map value syncBoard itself may
        // have just written is the one dropped, not a later move.
        if (mapWatchArmed) return
        mapWatchArmed = true
        val unitId = s.identity.value.unitId
        jobs += scope.launch(start = CoroutineStart.UNDISPATCHED) {
            st.rocketOfBoardMap
                .map { it[unitId] }
                .distinctUntilChanged()
                .drop(1)
                .collect { rocketId ->
                    val live = this@ActiveRocketSyncer.session ?: return@collect
                    if (!live.isConnected.value || live.isBaseStation) return@collect
                    // The map naming the rocket this attach is already bound
                    // in (step 2's own fallback writing it) is not a move.
                    if (rocketId != null && rocketId == boundProfile()?.rocketId) return@collect
                    syncBoard()
                }
        }
    }

    /** Steps 2-6: find the board's rocket, bind its set, read and send. */
    private fun syncBoard() {
        val previous = boundProfile()
        if (!bindToBoard()) return
        // A move while attached: the groups sent this attach are on the board
        // as the set it left had them, which the readback predates.
        adoptRocketConfig(carryFrom = previous?.takeIf { it.id != _boundSettingsId.value })
    }

    /**
     * Find the board's rocket — the board → rocket map, else the newest set
     * naming this board (which then sets the map) — and make the board's
     * settings set in it the active one (created if missing).  No push: the
     * read comes next.  False, with [SyncState.NeedsRocket], for a board in
     * no rocket.
     *
     * Before rockets, `lastUsedUnitID` was an exclusive per-board binding
     * (#915) and an unfamiliar board got a profile of its own here.  Now the
     * user puts a new board in a rocket (the setup sheet), and a board can
     * hold a set in several rockets; the map says which one it flies.
     */
    private fun bindToBoard(): Boolean {
        val s = session ?: return false
        val st = store ?: return false
        val unitId = s.identity.value.unitId
        if (unitId.isEmpty()) return false

        var rocketId = st.rocketOfBoard(unitId)?.id
        if (rocketId == null) {
            st.newestSetFor(unitId)?.rocketId?.let { rid ->
                st.noteRocketOfBoard(unitId, rid)
                rocketId = rid
            }
        }
        val rid = rocketId
        if (rid == null) {
            _boundSettingsId.value = null
            _sentOfflineGroups.value = emptyList()
            val name = s.identity.value.unitName.ifEmpty { s.connectedDeviceName }
            _syncState.value = SyncState.NeedsRocket(unitId, name)
            return false
        }
        val set = st.addBoard(unitId, rid, boardName = s.identity.value.unitName.ifEmpty { null })
        if (set == null) {
            _boundSettingsId.value = null
            _syncState.value = SyncState.NoProfile
            return false
        }
        _boundSettingsId.value = set.id
        if (st.activeId.value != set.id) st.setActive(set.id)
        return true
    }

    /** The set this attach reconciled ([boundSettingsId]), as it is now. */
    private fun boundProfile(): RocketProfile? =
        _boundSettingsId.value?.let { id -> store?.profile(id) }

    /**
     * Take the rocket's reported settings into the bound profile.  Nothing is
     * written to the rocket.
     *
     * [fromExtras]: the re-run of [armExtrasAdopt].  It never takes the GNSS
     * antenna offset (see [armAntennaAdopt]), and adds the groups it changed
     * to an existing [SyncState.Adopted] instead of replacing it.
     */
    private fun adoptRocketConfig(fromExtras: Boolean = false, carryFrom: RocketProfile? = null) {
        val s = session
        val st = store
        if (s == null || st == null || !s.isConnected.value) {
            _syncState.value = SyncState.Idle
            return
        }
        val profile = boundProfile() ?: run {
            if (_syncState.value !is SyncState.NeedsRocket) _syncState.value = SyncState.NoProfile
            return
        }
        val cfg = s.rocketConfig.value ?: run {
            _syncState.value = SyncState.AwaitingSync
            return
        }

        _unreportedGroups.value = cfg.unreportedGroups

        // Step 5: what was edited offline keeps the app's values; everything
        // else is read from the board, rocket wins (#915).  The extras re-run
        // keeps what this attach sent.
        val pending = if (fromExtras) emptyList() else profile.pendingConfigGroups
        if (!fromExtras) readingNewSet = profile.boardReadAtMs == null && pending.isEmpty()

        // The connect-time pass takes an "fc" antenna and an "oc" one arms
        // the late antenna adopt, so the extras re-run has none to take.
        val result = adopt(profile, cfg, takeAntenna = !fromExtras, keep = pending.toSet() + protectedGroups)
        val read = carryFrom?.let { from ->
            (protectedGroups - pending.toSet()).fold(result.profile) { p, g -> ConfigGroups.copy(g, from = from, to = p) }
        } ?: result.profile
        if (read != profile) st.update(profile.id) { read }

        // #1775 meets the offline queue: a pyro config the rocket would refuse
        // is held back (pushGroupFrames sends nothing), stays owed and kept
        // against the board's later reports like the rest of the queue, and
        // says so below rather than reading as sent. (iOS, the same.)
        var heldPyroChannel: Int? = null
        val firmwareHold = settingsHold(s)
        if (!fromExtras && !firmwareHold) {
            // Then send the pending groups, in wire order, and nothing else is
            // owed: the board holds this set now.  They are protected from
            // the late one-shot adopts for the rest of the attach.
            val sendFrom = boundProfile() ?: read
            if (ConfigGroup.PYRO in pending) {
                heldPyroChannel = PyroTriggerRule.firstRefused(pyroChannels(sendFrom))
            }
            val sent = if (heldPyroChannel != null) pending - ConfigGroup.PYRO else pending
            pending.forEach { pushGroupFrames(s, sendFrom, it) }
            protectedGroups += pending
            _sentOfflineGroups.value = sent
            st.markBoardRead(profile.id)
            if (heldPyroChannel != null) {
                st.update(profile.id) { it.copy(pendingGroups = listOf(ConfigGroup.PYRO.storedName)) }
            }
        }

        // What the connect-time pass and the late one-shots already said
        // stands; the extras re-run adds to it.
        val existing =
            if (fromExtras) (_syncState.value as? SyncState.Adopted)?.groups.orEmpty() else emptyList()
        val groups = existing + result.changed.filter { it !in existing }

        // A set never read before matches the rocket by construction once
        // read — reporting its every factory-default field as "changed" would
        // be noise.
        _syncState.value =
            if (groups.isEmpty() || readingNewSet) SyncState.Synced
            else SyncState.Adopted(groups)
        heldPyroChannel?.let { _syncState.value = SyncState.Failed(PyroTriggerRule.notSentText(it)) }
        // Not synced while held: offline edits are still owed, and the board
        // is not marked read, so they go out with resumeAfterHold.
        if (firmwareHold) _syncState.value = SyncState.Failed(HELD_TEXT)

        armOrientationAdopt(s, cfg)
        armExtrasAdopt(s, cfg)
        armPyroLimitsAdopt(s, cfg)
        armCameraAdopt(s, cfg)
        armAntennaAdopt(s, cfg)

        syncCal(boundProfile() ?: read, s)
    }

    /**
     * The orientation setting arrives in a later readback frame than the main
     * config, so adopt it again when it lands.  Only while it is still
     * missing, only once, and only on firmware that reports it at all
     * (pre-v3-orientation FCs never send it — the collect simply never fires
     * and the profile keeps its own value).
     */
    private fun armOrientationAdopt(s: DeviceSession, cfg: RocketConfig) {
        if (cfg.imuOrientSetting != null || orientAdoptArmed) return
        orientAdoptArmed = true
        jobs += scope.launch {
            val setting = s.rocketConfig
                .map { it?.imuOrientSetting }
                .filterNotNull()
                .first()
            val st = this@ActiveRocketSyncer.store ?: return@launch
            if (!s.isConnected.value) return@launch
            // Sent this attach: the board's older report does not come back over it.
            if (ConfigGroup.IMU_ORIENT in protectedGroups) return@launch
            val profile = boundProfile() ?: return@launch
            if (profile.imuOrientSetting == setting) return@launch
            st.update(profile.id) { it.copy(imuOrientSetting = setting) }
            if (readingNewSet) return@launch
            val existing = (_syncState.value as? SyncState.Adopted)?.groups.orEmpty()
            if (GROUP_IMU_ORIENTATION !in existing) {
                _syncState.value = SyncState.Adopted(existing + GROUP_IMU_ORIENTATION)
            }
        }
    }

    /**
     * The three #915 config-report frames land after the main config readback,
     * in their own paced slots.  Re-adopt as they arrive so the profile picks
     * up the fin layout and flight stabilization parameters without a reconnect.  Armed
     * once per attach, so a later user edit — which also flows back through
     * the report — is not reported as the rocket disagreeing with the phone.
     *
     * The re-run adds the groups it changed to those already reported, and
     * never touches the GNSS antenna offset (see [armAntennaAdopt]).
     */
    private fun armExtrasAdopt(s: DeviceSession, cfg: RocketConfig) {
        // Keyed on the three report groups, not on unreportedGroups: that list
        // also names the camera (#1472), which an out computer predating
        // "camsrc" never verifies — see RocketConfig.configReportGroupsMissing.
        if (!cfg.configReportGroupsMissing || extrasAdoptArmed) return
        extrasAdoptArmed = true
        jobs += scope.launch {
            s.rocketConfig
                .filterNotNull()
                .filter { !it.configReportGroupsMissing }
                .first()
            adoptRocketConfig(fromExtras = true)
        }
    }

    /**
     * The ascent channels' since-launch tilts and floors ride config_pyro_lim,
     * a frame of their own the out computer sends right after config_pyro.
     * Usually it lands before the connect-time pass and that pass reads it;
     * when it comes later, or on its own, take its values then
     * ([adoptPyroLimits]: an ascent channel, a value reported).  Armed once
     * per attach, only while none has come; a rocket with no ascent channel,
     * or firmware that predates the frame, never sends one, and the collect
     * never fires.  A PYRO send this attach (an edit, or the offline queue)
     * is not undone by the board's older report.
     */
    private fun armPyroLimitsAdopt(s: DeviceSession, cfg: RocketConfig) {
        if (cfg.pyroLimitsSource != null || pyroLimitsAdoptArmed) return
        pyroLimitsAdoptArmed = true
        jobs += scope.launch {
            val reported = s.rocketConfig
                .filterNotNull()
                .filter { it.pyroLimitsSource != null }
                .first()
            val st = this@ActiveRocketSyncer.store ?: return@launch
            if (!s.isConnected.value) return@launch
            if (ConfigGroup.PYRO in protectedGroups) return@launch
            val profile = boundProfile() ?: return@launch
            val result = adoptPyroLimits(profile, reported)
            if (result.changed.isEmpty()) return@launch
            st.update(profile.id) { adoptPyroLimits(it, reported).profile }
            if (readingNewSet) return@launch
            val existing = (_syncState.value as? SyncState.Adopted)?.groups.orEmpty()
            val added = result.changed.filter { it !in existing }
            if (added.isNotEmpty()) _syncState.value = SyncState.Adopted(existing + added)
        }
    }

    /**
     * The camera type is adopted only from the flight computer (#1472).  With
     * the rail off at connect the out computer can only offer its own copy, so
     * the first adoption leaves the profile's camera alone; adopt the flight
     * computer's once the rail comes up and its report lands.  Only while it
     * is unverified, only once, and only on a rocket that reports a camera at
     * all (the mini has none).
     */
    private fun armCameraAdopt(s: DeviceSession, cfg: RocketConfig) {
        if (cfg.cameraSource == null || cfg.cameraIsFlightComputerSourced || cameraAdoptArmed) return
        cameraAdoptArmed = true
        jobs += scope.launch {
            val reported = s.rocketConfig
                .filterNotNull()
                .filter { it.cameraIsFlightComputerSourced }
                .first()
            val st = this@ActiveRocketSyncer.store ?: return@launch
            if (!s.isConnected.value) return@launch
            // The camera is verifiable now, whether or not the profile differs.
            _unreportedGroups.value = reported.unreportedGroups
            if (ConfigGroup.CAMERA in protectedGroups) return@launch
            val profile = boundProfile() ?: return@launch
            if (profile.cameraType == reported.cameraType) return@launch
            st.update(profile.id) { it.copy(cameraType = reported.cameraType) }
            if (readingNewSet) return@launch
            val existing = (_syncState.value as? SyncState.Adopted)?.groups.orEmpty()
            if (GROUP_CAMERA !in existing) {
                _syncState.value = SyncState.Adopted(existing + GROUP_CAMERA)
            }
        }
    }

    /**
     * The GNSS antenna offset is adopted only from the flight computer, by the
     * camera's rule: with the rail off at connect the out computer offers only
     * its copy of the last cmd 81, so adopt the flight computer's once its
     * report lands.  Armed once per attach, by an adoption pass whose readback
     * carries the setting but not as the flight computer's; never re-armed.
     *
     * The first flight computer report is written only into the profile the
     * one-shot was armed on, still holding the offset it held then, and only
     * if it differs; otherwise it is dropped and nothing is said.  Either way
     * the one-shot is spent.
     *
     * The user's act disarms it.  Any cmd 81 this attach ([pushGroup],
     * [pushProfileToRocket], the pending send at connect or after a move) cancels it, and
     * one sent before it armed keeps it from arming: with the rail off the
     * cmd 81 waits in the out computer, and the flight computer's boot report
     * still carries its old value as "fc".  The id and offset check cannot
     * tell an untouched profile from one the user sent unchanged, or changed
     * and set back, so it is kept only as a second guard.  A move to another
     * rocket (a different set bound) and a detach leave it with nothing to write.
     *
     * The other writers of the antenna: the connect-time adoption, which runs
     * before this arms, takes an "fc" offset; the extras re-adopt
     * ([armExtrasAdopt]) never takes it, since its readback can already hold
     * the boot report (config_servo/guid/roll copy the current readback, the
     * "fc" offset with it).
     *
     * Known limit: across a disconnect and reconnect before the flight
     * computer applies a staged cmd 81, the new attach's connect-time
     * adoption can take the flight computer's old value.  The out computer
     * firmware is being changed to keep "antsrc":"oc" until a staged cmd 81
     * is confirmed, which resolves it.
     */
    private fun armAntennaAdopt(s: DeviceSession, cfg: RocketConfig) {
        if (cfg.antennaOffset == null || cfg.antennaOffsetFromFlightComputer || antennaAdoptArmed) return
        val armedOn = boundProfile() ?: return
        val armedId = armedOn.id
        val armedOffset = armedOn.antennaOffset
        antennaAdoptArmed = true
        val job = scope.launch {
            val reported = s.rocketConfig
                .filterNotNull()
                .filter { it.antennaOffsetFromFlightComputer }
                .mapNotNull { it.antennaOffset }
                .first()
            val st = this@ActiveRocketSyncer.store ?: return@launch
            if (!s.isConnected.value) return@launch
            if (ConfigGroup.ANTENNA_OFFSET in protectedGroups) return@launch
            val profile = boundProfile() ?: return@launch
            // Another set (the board moved), or this one edited since: the user's value stands.
            if (profile.id != armedId || profile.antennaOffset != armedOffset) return@launch
            if (profile.antennaOffset == reported) return@launch
            st.update(profile.id) { it.withAntennaOffset(reported) }
            if (readingNewSet) return@launch
            val existing = (_syncState.value as? SyncState.Adopted)?.groups.orEmpty()
            if (GROUP_ANTENNA_OFFSET !in existing) {
                _syncState.value = SyncState.Adopted(existing + GROUP_ANTENNA_OFFSET)
            }
        }
        antennaAdoptJob = job
        jobs += job
    }

    /**
     * The user sent the antenna offset (cmd 81): the late antenna adopt is
     * cancelled, and the flag stays set so it is not armed again this attach
     * (see [armAntennaAdopt]).
     */
    private fun disarmAntennaAdopt() {
        antennaAdoptArmed = true
        antennaAdoptJob?.cancel()
    }

    /**
     * A rocket update on [unitId] finished and lifted the settings hold: read
     * the rocket again and send what was held back (offline edits).  A move
     * into another rocket made during the hold is not replayed; the user
     * makes it again.  Call on the fleet dispatcher.
     */
    public fun resumeAfterHold(unitId: String) {
        val s = session ?: return
        if (s.identity.value.unitId != unitId || !s.isConnected.value || s.isBaseStation ||
            s.rocketConfig.value == null || settingsHold(s)
        ) return
        adoptRocketConfig()
    }

    /**
     * Write the board's whole settings set to the connected rocket.  This is
     * the old #132 connect-time behaviour, kept as a deliberate user action:
     * provisioning a fresh board, cloning a known-good setup onto a
     * replacement computer, or making the unreported groups true after editing
     * them offline.
     */
    public fun pushProfileToRocket() {
        val s = session
        val st = store
        if (s == null || st == null || !s.isConnected.value || s.isBaseStation) {
            _syncState.value = SyncState.Idle
            return
        }
        // Only the set this attach reconciled: the board's own, in the rocket
        // it is in.  Before that (still reading, or in no rocket) there is
        // nothing that is this board's to send.
        val profile = boundProfile() ?: run {
            if (_syncState.value !is SyncState.NeedsRocket) _syncState.value = SyncState.NoProfile
            return
        }
        if (settingsHold(s)) {
            _syncState.value = SyncState.Failed(HELD_TEXT)
            return
        }

        _syncState.value = SyncState.Syncing

        ConfigGroup.entries.forEach { pushGroupFrames(s, profile, it) }
        protectedGroups += ConfigGroup.entries

        syncCal(profile, s)

        // The board holds this whole set now: nothing is owed.
        st.markBoardRead(profile.id)

        // #1775: the PYRO group held back a config the rocket would refuse (a
        // channel left mid-edit, or one adopted from a record saved before the
        // check). Everything else went; say the deployment settings did not,
        // rather than Synced. (iOS pushProfileToRocket, same text.)
        syncedTimer?.cancel()
        PyroTriggerRule.firstRefused(pyroChannels(profile))?.let {
            _syncState.value = SyncState.Failed(PyroTriggerRule.notSentText(it))
            return
        }

        // Optimistic (no per-command ack on this link); hold "syncing"
        // briefly so the badge is visible.
        syncedTimer = scope.launch {
            delay(SYNCED_DELAY_MS)
            if (_syncState.value == SyncState.Syncing) _syncState.value = SyncState.Synced
        }
    }

    /**
     * Push ONE group of the bound set — settings self-apply (#144): an edit
     * reaches a connected rocket immediately, never waits behind an Apply
     * button.  No-op when detached / disconnected / base station / not bound
     * (still reading, or the board is in no rocket); an edit made without
     * the board goes through [RocketProfileStore.updateOffline] instead and
     * rides out at the next connect as a pending group.  Call on the fleet
     * dispatcher; doesn't touch syncState (a field edit while Synced stays
     * Synced).
     */
    public fun pushGroup(group: ConfigGroup) {
        val s = session ?: return
        val profile = boundProfile() ?: return
        if (!s.isConnected.value || s.isBaseStation) return
        pushGroupFrames(s, profile, group)
        protectedGroups += group
    }

    // Each channel's ascent settings (two tilt limits, two floors, delay until
    // predicted tilt) ride along whatever its mode (cmd 34's tail); the rule
    // and the rocket read them only for an ascent mode, and delay until only
    // while it is on (off, the frame carries 0 and 0).
    private fun pyroChannels(p: RocketProfile): List<PyroChannelConfig> = listOf(
        PyroChannelConfig(
            p.pyro1Enabled, p.pyro1TriggerMode, p.pyro1TriggerValue, p.pyro1MaxTiltDeg, p.pyro1MaxTiltEverDeg,
            p.pyro1MinHeightM, p.pyro1MinClimbMps, p.pyro1UntilTiltOn, p.pyro1UntilTiltDeg, p.pyro1UntilMaxDelayS,
        ),
        PyroChannelConfig(
            p.pyro2Enabled, p.pyro2TriggerMode, p.pyro2TriggerValue, p.pyro2MaxTiltDeg, p.pyro2MaxTiltEverDeg,
            p.pyro2MinHeightM, p.pyro2MinClimbMps, p.pyro2UntilTiltOn, p.pyro2UntilTiltDeg, p.pyro2UntilMaxDelayS,
        ),
        PyroChannelConfig(
            p.pyro3Enabled, p.pyro3TriggerMode, p.pyro3TriggerValue, p.pyro3MaxTiltDeg, p.pyro3MaxTiltEverDeg,
            p.pyro3MinHeightM, p.pyro3MinClimbMps, p.pyro3UntilTiltOn, p.pyro3UntilTiltDeg, p.pyro3UntilMaxDelayS,
        ),
        PyroChannelConfig(
            p.pyro4Enabled, p.pyro4TriggerMode, p.pyro4TriggerValue, p.pyro4MaxTiltDeg, p.pyro4MaxTiltEverDeg,
            p.pyro4MinHeightM, p.pyro4MinClimbMps, p.pyro4UntilTiltOn, p.pyro4UntilTiltDeg, p.pyro4UntilMaxDelayS,
        ),
    )

    private fun pushGroupFrames(s: DeviceSession, profile: RocketProfile, group: ConfigGroup) {
        when (group) {
            ConfigGroup.SERVO -> s.sendCommandFrame(
                Commands.servoConfig(
                    biasesUs = listOf(profile.servoBias1, profile.servoBias2, profile.servoBias3, profile.servoBias4),
                    hz = profile.servoHz, minUs = profile.servoMinUs, maxUs = profile.servoMaxUs,
                    finMinDeg = profile.finMinDeg, finMaxDeg = profile.finMaxDeg,
                ),
            )
            ConfigGroup.PID -> s.sendCommandFrame(
                Commands.pidConfig(
                    kp = profile.pidKp, ki = profile.pidKi, kd = profile.pidKd,
                    minCmd = profile.pidMinCmd, maxCmd = profile.pidMaxCmd,
                ),
            )
            ConfigGroup.SERVO_ENABLE -> s.sendCommandFrame(Commands.servoEnable(profile.servoControlEnabled))
            ConfigGroup.GAIN_SCHEDULE -> s.sendCommandFrame(Commands.gainScheduleEnable(profile.gainScheduleEnabled))
            ConfigGroup.ROLL_CONTROL -> s.sendCommandFrame(
                Commands.rollControlConfig(
                    useAngleControl = profile.useAngleControl,
                    rollDelayMs = profile.rollDelayMs,
                    rateCapDps = profile.rateCapDps,
                    kpAngle = profile.kpAngle,
                    integralSepThreshold = profile.integralSepThreshold,
                    rollMinSpeedMps = profile.rollMinSpeedMps,
                ),
            )
            // mode byte is legacy wire (pre-v4); always .angle = 0.
            ConfigGroup.ROLL_PROFILE -> s.sendCommandFrame(
                Commands.rollProfile(
                    profile.rollWaypoints.map {
                        RollWaypoint(timeS = it.timeSeconds, angleDeg = it.angleDeg, mode = 0)
                    },
                ),
            )
            ConfigGroup.FLIGHT_STABILIZATION -> s.sendCommandFrame(
                Commands.flightStabilizationConfig(
                    enabled = profile.flightStabilizationEnabled,
                    navGain = profile.pnNavGain, maxAccel = profile.pnMaxAccel,
                    accelToFin = profile.pnAccelToFin, maxFinDeg = profile.pnMaxFinDeg,
                    minSpeed = profile.pnMinSpeed,
                    coastDelayMs = profile.pnCoastDelayMs, targetMode = profile.pnTargetMode,
                    targetE = profile.pnTargetE, targetN = profile.pnTargetN,
                    targetAlt = profile.pnTargetAltM,
                    kpPos = profile.pnKpPos, kdVel = profile.pnKdVel,
                    flightStabilizationLaw = profile.pnFlightStabilizationLaw,
                    tiltLimitBoostDeg = profile.pnTiltLimitBoostDeg,
                    tiltLimitCoastDeg = profile.pnTiltLimitCoastDeg,
                ),
            )
            ConfigGroup.FIN_LAYOUT -> Commands.finConfig(
                ringMode = profile.finRingMode,
                servoAtSlot = profile.finServoAtSlot,
                reverse = profile.finReverse,
                rollReverse = profile.finRollReverse,
            )?.let { s.sendCommandFrame(it) }
            ConfigGroup.CAMERA -> s.sendCommandFrame(Commands.cameraConfig(profile.cameraType))
            ConfigGroup.IMU_ORIENT -> s.sendCommandFrame(Commands.imuOrient(profile.imuOrientSetting))
            ConfigGroup.IMU_RATE -> s.sendCommandFrame(Commands.imuRate(profile.imuRateHz))
            // An out computer without cmd 79 ignores it.
            ConfigGroup.GNSS_LOG -> s.sendCommandFrame(Commands.gnssLog(profile.gnssLogSetting))
            // And one without cmd 81 this.  Never a value the firmware would
            // refuse (the profile cannot hold one; the encoder would throw).
            // The user's act: the late antenna adopt stands down.
            ConfigGroup.ANTENNA_OFFSET -> profile.antennaOffset.takeIf { it.isSendable }?.let {
                s.sendCommandFrame(Commands.antennaOffset(it))
                s.mirrorAntennaOffset(it)
                disarmAntennaAdopt()
            }
            ConfigGroup.PYRO -> {
                val channels = pyroChannels(profile)
                // #1775: never a config the rocket would refuse (iOS
                // sendPyroConfig holds it back the same way). The out computer
                // would refuse the frame and keep what it holds, and the mirror
                // below would first paint the refused value onto the tiles.
                // Settings shows the channel's range in red meanwhile.
                if (!PyroTriggerRule.anyRefused(channels)) {
                    s.sendCommandFrame(Commands.pyroConfig(channels))
                    // iOS applyPyroConfig step 3, from the ONE source the push
                    // used: the firmware never echoes config_pyro after a write,
                    // so without this the dashboard tiles show the last readback
                    // until the next connect.
                    s.mirrorPyroConfig(channels)
                }
            }
        }
    }

    private fun syncCal(profile: RocketProfile, s: DeviceSession) {
        val unitId = s.identity.value.unitId
        when (val action = magCalSyncAction(profile.magCal, unitId)) {
            is CalAction.Push -> {
                _magCalAdvisory.value = CalAdvisory.None
                val cal = action.mag!!
                s.sendCommandFrame(
                    Commands.magCalApply(cal.offsetX, cal.offsetY, cal.offsetZ, cal.fieldRuT, cal.residualUT),
                )
            }
            is CalAction.WarnMismatch ->
                _magCalAdvisory.value = CalAdvisory.BoardMismatch(action.savedOn, action.current)
            CalAction.ReadRocket -> {
                magCalReadPending = true
                s.sendBareCommand(BleCommandId.MAG_CAL_READ_OC)
            }
        }
        when (val action = sensorCalSyncAction(profile.sensorCal, unitId)) {
            is CalAction.Push -> {
                _sensorCalAdvisory.value = CalAdvisory.None
                val cal = action.sensor!!
                s.sendCommandFrame(
                    Commands.sensorCalApply(cal.gyroX, cal.gyroY, cal.gyroZ, cal.hgX, cal.hgY, cal.hgZ),
                )
            }
            is CalAction.WarnMismatch ->
                _sensorCalAdvisory.value = CalAdvisory.BoardMismatch(action.savedOn, action.current)
            CalAction.ReadRocket -> {
                sensorCalReadPending = true
                s.sendBareCommand(BleCommandId.SENSOR_CAL_READ_OC)
            }
        }
    }

    /** Import the rocket's applied mag cal into the active profile (advisory accept). */
    public fun importRocketCalIntoActiveProfile(nowMs: Long) {
        val s = session ?: return
        val st = store ?: return
        val profile = boundProfile() ?: return
        val status = s.magCalStatus.value ?: return
        if (status.subType != MagCalSubType.APPLIED) return
        // The board tag is the whole point of storing the cal, and the identity
        // readback lands LATER than the status frame that offers the import.
        // Tagging it "" — no real board id is ever empty — would make
        // magCalSyncAction take WarnMismatch on every subsequent connect, so
        // the cal could never be pushed again.  iOS guards the same way
        // (MagCalView.swift:110); refuse and let the user import once the id
        // is in, with the advisory still standing.
        val unitId = s.identity.value.unitId
        if (unitId.isEmpty()) return
        st.update(profile.id) {
            it.copy(
                magCal = MagCalData(
                    offsetX = status.offsetX, offsetY = status.offsetY, offsetZ = status.offsetZ,
                    fieldRuT = status.fieldRUt, residualUT = status.residualUt,
                    calibratedOnUnitID = unitId,
                    calibratedAtMs = nowMs,
                ),
            )
        }
        _magCalAdvisory.value = CalAdvisory.None
    }

    /**
     * #1059: import the SENSOR cal the rocket is already holding, the mirror
     * of [importRocketCalIntoActiveProfile]. iOS has had both; Android had
     * only the mag one, so the sensor-cal card rendered
     * `RocketHasUnsavedCal` — "the rocket has a calibration this profile
     * doesn't" — with no Import button and an instruction to run a
     * calibration the app cannot start. Same empty-unit-id guard: the identity
     * readback lands LATER than the status frame that offers the import, and a
     * cal tagged "" would take WarnMismatch on every subsequent connect.
     */
    public fun importRocketSensorCalIntoActiveProfile(nowMs: Long) {
        val s = session ?: return
        val status = s.sensorCalStatus.value ?: return
        snapshotSensorCal(status, nowMs)
    }

    /**
     * Writes [status] into the active profile, tagged with the connected
     * board.  False when it cannot: an invalid frame is "the rocket holds no
     * calibration", and the empty-unit-id guard is the one documented on
     * [importRocketSensorCalIntoActiveProfile].
     */
    private fun snapshotSensorCal(status: SensorCalStatus, nowMs: Long): Boolean {
        val s = session ?: return false
        val st = store ?: return false
        val profile = boundProfile() ?: return false
        if (!status.valid) return false
        val unitId = s.identity.value.unitId
        if (unitId.isEmpty()) return false
        st.update(profile.id) {
            it.copy(
                sensorCal = SensorCalData(
                    gyroX = status.gyroX, gyroY = status.gyroY, gyroZ = status.gyroZ,
                    hgX = status.hgX, hgY = status.hgY, hgZ = status.hgZ,
                    calibratedOnUnitID = unitId,
                    calibratedAtMs = nowMs,
                ),
            )
        }
        _sensorCalAdvisory.value = CalAdvisory.None
        return true
    }

    /**
     * After the six-face screen saved the high-g's alignment (#1629): the
     * active profile's sensor cal takes the bias the flight computer now uses
     * — when the cal is [unitId]'s, the board the screen saved to, whose
     * connect-time push would otherwise put the older bias back under the new
     * alignment.  Nothing for no cal, or another board's (never pushed).  iOS
     * AccelCalibrationView.highGWritten; the rule is [sensorCalAfterHighGSave].
     * On [scope], the store's single writer.
     */
    public fun adoptHighGBias(unitId: String, bias: List<Float>) {
        scope.launch {
            val st = store ?: return@launch
            val profile = st.activeProfile ?: return@launch
            val updated = sensorCalAfterHighGSave(profile.sensorCal, unitId, bias) ?: return@launch
            st.update(profile.id) { it.copy(sensorCal = updated) }
        }
    }

    /** What came of a pad calibration started by [runOnPadSensorCal]. */
    public sealed interface SensorCalRun {
        /**
         * The rocket answered with a status frame.  [ranWindow] is whether it
         * took long enough to have measured anything: the FC's window is
         * CAL_WINDOW_US = 10 s, and a refusal — launch detected, INFLIGHT,
         * LANDED, or a window already open — re-publishes the stored
         * calibration inside the same second.  The frame carries no failure
         * field, so the elapsed time is the only tell.  [saved] is whether the
         * frame went into the active profile; false when it is invalid (the
         * rocket holds no calibration), when there is no active profile, or
         * when the board id has not landed yet.
         */
        public data class Answered(
            val status: SensorCalStatus,
            val elapsedMs: Long,
            val saved: Boolean,
        ) : SensorCalRun {
            public val ranWindow: Boolean get() = elapsedMs >= SENSOR_CAL_WINDOW_MIN_MS
        }

        /** Nothing came back inside [SENSOR_CAL_RUN_TIMEOUT_MS]. */
        public data object NoAnswer : SensorCalRun

        /** Not attached to a session. */
        public data object NotConnected : SensorCalRun
    }

    /**
     * #1059 second half: run the on-pad gyro + high-g calibration (cmd 21)
     * and snapshot what comes back into the active profile — iOS
     * OnPadCalibrationView.runCalibration.  iOS arms a blind 12 s timer; this
     * waits for the SENSOR_CAL_STATUS frame that every outcome on the FC ends
     * with (committed, rejected, refused and cancelled all reach
     * publishSensorCalFromNVS), so it finishes when the rocket does and can
     * tell a refusal from a run.  Since #1600 phase 5 it is
     * [runPadCalibration]'s fallback for firmware that predates command 75.
     *
     * The subscription is open before the command is written: a refusal comes
     * straight back and must not slip past.  Any connect-time READ still
     * outstanding is superseded — whatever arrives now is the answer, and it
     * is about to be saved, so it must not also raise "the rocket has a
     * calibration this profile doesn't".
     */
    public suspend fun runOnPadSensorCal(clockMs: () -> Long): SensorCalRun {
        val s = session ?: return SensorCalRun.NotConnected
        sensorCalReadPending = false
        val started = clockMs()
        val frame = withTimeoutOrNull(SENSOR_CAL_RUN_TIMEOUT_MS) {
            s.sensorCalFrames
                .onSubscription { s.sendBareCommand(BleCommandId.SENSOR_CAL_RUN) }
                .first()
        } ?: return SensorCalRun.NoAnswer
        val now = clockMs()
        return SensorCalRun.Answered(frame, now - started, saved = snapshotSensorCal(frame, now))
    }

    /** What came of a pad calibration started by [runPadCalibration]. */
    public data class PadCalRun(
        /** The gyro/accel half: the 0xCB answer, read as [runOnPadSensorCal] reads it. */
        val sensorCal: SensorCalRun,
        /**
         * The rocket predates pad calibration: no 0xD0 frame came within
         * [PAD_CAL_PROBE_MS] of command 75, so command 21 ran the gyro/accel
         * window alone and [sensorCal] is [runOnPadSensorCal]'s own answer.
         */
        val legacy: Boolean,
    )

    /**
     * #1600 phase 5: the pad calibration.  Command 75 carries the broadcast
     * ionosphere [iono] (null: none, and the rocket keeps the set it stored);
     * the flight computer runs command 21's gyro/accel window, which still
     * ends in the 0xCB frame, snapshotted into the active profile exactly as
     * [runOnPadSensorCal] does.  Everything else — the window's progress and
     * verdict, the GNSS survey — comes in the 0xD0 frames, which the screen
     * reads from [DeviceSession.padCalStatus].
     *
     * Firmware that predates it ignores 75.  A rocket that has sent a 0xD0
     * frame since it connected has the new firmware; one that has not gets
     * [PAD_CAL_PROBE_MS] after 75 to send one, and without it this sends
     * command 21 and runs the legacy flow, unchanged.
     */
    public suspend fun runPadCalibration(iono: Klobuchar?, clockMs: () -> Long): PadCalRun {
        val s = session ?: return PadCalRun(SensorCalRun.NotConnected, legacy = false)
        sensorCalReadPending = false
        val started = clockMs()
        return coroutineScope {
            // Subscribed before 75 goes out, as runOnPadSensorCal's is: a
            // refusal comes straight back.  UNDISPATCHED so the write has
            // been queued by the time the probe below starts its clock.
            val answer = async(start = CoroutineStart.UNDISPATCHED) {
                withTimeoutOrNull(SENSOR_CAL_RUN_TIMEOUT_MS) {
                    s.sensorCalFrames
                        .onSubscription { s.sendCommandFrame(Commands.padCalibration(iono)) }
                        .first()
                }
            }
            val speaksPadCal = s.padCalStatus.value != null ||
                withTimeoutOrNull(PAD_CAL_PROBE_MS) { s.padCalStatus.filterNotNull().first() } != null
            if (!speaksPadCal) {
                answer.cancel()
                return@coroutineScope PadCalRun(runOnPadSensorCal(clockMs), legacy = true)
            }
            val frame = answer.await()
                ?: return@coroutineScope PadCalRun(SensorCalRun.NoAnswer, legacy = false)
            val now = clockMs()
            PadCalRun(
                SensorCalRun.Answered(frame, now - started, saved = snapshotSensorCal(frame, now)),
                legacy = false,
            )
        }
    }

    public companion object {
        public const val SYNCED_DELAY_MS: Long = 800

        /** The sync state while [settingsHold] holds (iOS `heldText`). */
        public const val HELD_TEXT: String = "Settings not sent: the firmware update has not finished. " +
            "Finish it in Settings > Firmware."

        /**
         * #1059: the FC's CAL_WINDOW_US is 10 s and the I2S hop plus the BLE
         * notify add well under a second; twice that is a rocket that is not
         * going to answer.
         */
        public const val SENSOR_CAL_RUN_TIMEOUT_MS: Long = 20_000

        /**
         * An answer faster than this cannot have measured a window — it is
         * the stored calibration re-published on a refusal.
         */
        public const val SENSOR_CAL_WINDOW_MIN_MS: Long = 3_000

        /**
         * #1600 phase 5: how long a rocket that has sent no 0xD0 frame since
         * it connected gets to send one after command 75, before the app takes
         * it for older firmware and sends 21.  The flight computer answers 75
         * with a 0xD0 frame at once (a state change), and sends one a second
         * on the ground besides.
         */
        public const val PAD_CAL_PROBE_MS: Long = 3_000

        // Group labels for the "what the rocket disagreed about" line.  Groups,
        // not fields: "PID gains" reads better on a phone than five numbers,
        // and the settings screen is organised the same way.
        public const val GROUP_SERVO_TRIM: String = "Servo trim"
        public const val GROUP_SERVO_TIMING: String = "Servo timing"
        public const val GROUP_PID_GAINS: String = "PID gains"
        public const val GROUP_SERVO_CONTROL: String = "Servo control"
        public const val GROUP_GAIN_SCHEDULE: String = "Gain schedule"
        public const val GROUP_ROLL_CONTROL: String = "Roll control"
        public const val GROUP_FLIGHT_STABILIZATION_ENABLE: String = "Flight stabilization"
        public const val GROUP_CAMERA: String = "Camera"
        public const val GROUP_IMU_ORIENTATION: String = "IMU orientation"
        public const val GROUP_IMU_RATE: String = "IMU rate"
        public const val GROUP_GNSS_LOG: String = "GNSS log"
        public const val GROUP_ANTENNA_OFFSET: String = "GNSS antenna offset"

        // #915 firmware follow-up: reachable only once the rocket reports them.
        public const val GROUP_SERVO_TRIM_24: String = "Servo trim 2-4"
        public const val GROUP_FIN_TRAVEL: String = "Fin travel"
        public const val GROUP_FIN_LAYOUT: String = "Fin layout"
        public const val GROUP_FLIGHT_STABILIZATION_PARAMS: String = "Flight stabilization parameters"
        public const val GROUP_ROLL_PROFILE: String = "Roll profile"


        /** Outcome of [adopt]: the reconciled profile and what differed. */
        public data class AdoptionResult(
            val profile: RocketProfile,
            val changed: List<String>,
        )

        /**
         * Reconcile a profile against what the rocket reported — rocket wins —
         * and name the groups that differed.  Pure, so the precedence rule is
         * testable without a peripheral (mirrors [magCalSyncAction]).
         *
         * Only fields the readback actually echoes are touched.  Anything the
         * rocket doesn't report (see [unreportedGroups]) is left exactly as the
         * profile has it, because the alternative — resetting it to a default
         * we invented — would be a silent change of its own.
         *
         * Comparisons run at the precision the value crossed the wire at, so a
         * profile Kp of 0.12 doesn't "differ" from a rocket reporting 0.1200
         * every single connect.
         *
         * [takeAntenna] false: the profile keeps its GNSS antenna offset and
         * the group is not named, whatever the rocket reported — the extras
         * re-adopt's call, every time (see [armAntennaAdopt]).
         *
         * [keep]: groups whose fields keep the profile's values and are not
         * named — edited offline and about to be sent, or sent this attach
         * (docs/plans/rockets-and-devices.md, step 5).
         */
        public fun adopt(
            profile: RocketProfile,
            cfg: RocketConfig,
            takeAntenna: Boolean = true,
            keep: Set<ConfigGroup> = emptySet(),
        ): AdoptionResult {
            var p = profile
            val changed = mutableListOf<String>()

            if (p.servoBias1 != cfg.servoBias1) {
                p = p.copy(servoBias1 = cfg.servoBias1)
                changed += GROUP_SERVO_TRIM
            }

            if (p.servoHz != cfg.servoHz || p.servoMinUs != cfg.servoMinUs ||
                p.servoMaxUs != cfg.servoMaxUs
            ) {
                p = p.copy(
                    servoHz = cfg.servoHz,
                    servoMinUs = cfg.servoMinUs,
                    servoMaxUs = cfg.servoMaxUs,
                )
                changed += GROUP_SERVO_TIMING
            }

            if (!same(p.pidKp, cfg.pidKp, 4) || !same(p.pidKi, cfg.pidKi, 4) ||
                !same(p.pidKd, cfg.pidKd, 4) || !same(p.pidMinCmd, cfg.pidMinCmd, 1) ||
                !same(p.pidMaxCmd, cfg.pidMaxCmd, 1)
            ) {
                p = p.copy(
                    pidKp = cfg.pidKp, pidKi = cfg.pidKi, pidKd = cfg.pidKd,
                    pidMinCmd = cfg.pidMinCmd, pidMaxCmd = cfg.pidMaxCmd,
                )
                changed += GROUP_PID_GAINS
            }

            // #1708: only the flight computer's own roll control and gain
            // schedule ("sensrc" / "gssrc":"fc"), by the camera's #1472 rule.
            // Anything else is the out computer's copy of the last cmd 14 /
            // cmd 22 it relayed, which the flight computer may not hold;
            // adopting it let a connect write that into the profile while the
            // flight computer flew something else, and let rail-off and
            // rail-on connects flip the profile between the two copies.
            if (cfg.servoEnabledFromFlightComputer && p.servoControlEnabled != cfg.servoEnabled) {
                p = p.copy(servoControlEnabled = cfg.servoEnabled)
                changed += GROUP_SERVO_CONTROL
            }

            if (cfg.gainScheduleFromFlightComputer && p.gainScheduleEnabled != cfg.gainScheduleEnabled) {
                p = p.copy(gainScheduleEnabled = cfg.gainScheduleEnabled)
                changed += GROUP_GAIN_SCHEDULE
            }

            // The three roll gains ride sentinels meaning "firmware default"
            // (#253).  When the rocket sends those, RocketConfig holds the
            // app's defaults rather than the vehicle's values — adopting them
            // would overwrite the profile with a number nobody chose.
            var rollDiffers = p.useAngleControl != cfg.useAngleControl ||
                p.rollDelayMs != cfg.rollDelayMs ||
                !same(p.rollMinSpeedMps, cfg.rollMinSpeedMps, 1)
            if (cfg.rollGainsReported) {
                rollDiffers = rollDiffers ||
                    !same(p.rateCapDps, cfg.rateCapDps, 1) ||
                    !same(p.kpAngle, cfg.kpAngle, 2) ||
                    !same(p.integralSepThreshold, cfg.integralSepThreshold, 1)
            }
            if (rollDiffers) {
                p = p.copy(
                    useAngleControl = cfg.useAngleControl,
                    rollDelayMs = cfg.rollDelayMs,
                    rollMinSpeedMps = cfg.rollMinSpeedMps,
                )
                if (cfg.rollGainsReported) {
                    p = p.copy(
                        rateCapDps = cfg.rateCapDps,
                        kpAngle = cfg.kpAngle,
                        integralSepThreshold = cfg.integralSepThreshold,
                    )
                }
                changed += GROUP_ROLL_CONTROL
            }

            // Only the flight computer's own on/off (config_guid "gen"), by the
            // camera's #1472 rule.  The config frame's "ge" is the out
            // computer's copy — its NVS until the FC's frames flow — and
            // adopting it let a connect with the rail off write a stale "on"
            // into the profile that nothing ever corrected (GTV Blue,
            // 2026-11-01).  With no FC value the profile is left alone and
            // FlightStabilizationStateCheck says "unverified"; the extras re-adopt picks
            // the FC's up when config_guid lands.
            val fcOn = cfg.flightStabilizationEnabledOnFlightComputer
            if (fcOn != null && p.flightStabilizationEnabled != fcOn) {
                p = p.copy(flightStabilizationEnabled = fcOn)
                changed += GROUP_FLIGHT_STABILIZATION_ENABLE
            }

            // #1472: only the flight computer's own camera type.  Anything else
            // is the out computer's copy of the last cmd 33 it relayed, which
            // the FC may never have applied — adopting it made the profile say
            // RunCam for a GoPro rocket, and the next "Send all" then switched
            // the FC.
            if (cfg.cameraIsFlightComputerSourced && p.cameraType != cfg.cameraType) {
                p = p.copy(cameraType = cfg.cameraType)
                changed += GROUP_CAMERA
            }

            // null = this firmware doesn't report it; keep what the profile has.
            cfg.imuOrientSetting?.let {
                if (p.imuOrientSetting != it) {
                    p = p.copy(imuOrientSetting = it)
                    changed += GROUP_IMU_ORIENTATION
                }
            }
            cfg.imuRateHz?.let {
                if (p.imuRateHz != it) {
                    p = p.copy(imuRateHz = it)
                    changed += GROUP_IMU_RATE
                }
            }
            cfg.gnssLogSetting?.let {
                if (p.gnssLogSetting != it) {
                    p = p.copy(gnssLogSetting = it)
                    changed += GROUP_GNSS_LOG
                }
            }
            // Only the flight computer's own antenna offset ("antsrc":"fc").
            // Anything else is the out computer's copy of the last cmd 81 it
            // relayed, which the flight computer may not hold (the #1472
            // camera rule).
            cfg.antennaOffset?.takeIf { takeAntenna && cfg.antennaOffsetFromFlightComputer }?.let {
                if (p.antennaOffset != it) {
                    p = p.withAntennaOffset(it)
                    changed += GROUP_ANTENNA_OFFSET
                }
            }

            val rocketPyro = listOf(
                Triple(cfg.pyro1Enabled, cfg.pyro1TriggerMode, cfg.pyro1TriggerValue),
                Triple(cfg.pyro2Enabled, cfg.pyro2TriggerMode, cfg.pyro2TriggerValue),
                Triple(cfg.pyro3Enabled, cfg.pyro3TriggerMode, cfg.pyro3TriggerValue),
                Triple(cfg.pyro4Enabled, cfg.pyro4TriggerMode, cfg.pyro4TriggerValue),
            )
            val profilePyro = listOf(
                Triple(p.pyro1Enabled, p.pyro1TriggerMode, p.pyro1TriggerValue),
                Triple(p.pyro2Enabled, p.pyro2TriggerMode, p.pyro2TriggerValue),
                Triple(p.pyro3Enabled, p.pyro3TriggerMode, p.pyro3TriggerValue),
                Triple(p.pyro4Enabled, p.pyro4TriggerMode, p.pyro4TriggerValue),
            )
            // The tilts when it fires: config_pyro carries one only for a channel in
            // an ascent mode, so null (never reported) leaves the profile's.
            val rocketTilt =
                listOf(cfg.pyro1MaxTiltDeg, cfg.pyro2MaxTiltDeg, cfg.pyro3MaxTiltDeg, cfg.pyro4MaxTiltDeg)
            val profileTilt = listOf(p.pyro1MaxTiltDeg, p.pyro2MaxTiltDeg, p.pyro3MaxTiltDeg, p.pyro4MaxTiltDeg)
            // The since-launch tilts and the floors (config_pyro_lim).
            val limits = adoptPyroLimits(p, cfg)
            for (i in 0..3) {
                // An ascent channel's delay crosses the wire at 2 decimals.
                val decimals = if (PyroTriggerRule.isAscent(rocketPyro[i].second)) 2 else 1
                if (profilePyro[i].first != rocketPyro[i].first ||
                    profilePyro[i].second != rocketPyro[i].second ||
                    !same(profilePyro[i].third, rocketPyro[i].third, decimals) ||
                    (rocketTilt[i] != null && rocketTilt[i] != profileTilt[i]) ||
                    "Pyro ${i + 1}" in limits.changed
                ) {
                    changed += "Pyro ${i + 1}"
                }
            }
            p = limits.profile.copy(
                pyro1Enabled = rocketPyro[0].first,
                pyro1TriggerMode = rocketPyro[0].second,
                pyro1TriggerValue = rocketPyro[0].third,
                pyro2Enabled = rocketPyro[1].first,
                pyro2TriggerMode = rocketPyro[1].second,
                pyro2TriggerValue = rocketPyro[1].third,
                pyro3Enabled = rocketPyro[2].first,
                pyro3TriggerMode = rocketPyro[2].second,
                pyro3TriggerValue = rocketPyro[2].third,
                pyro4Enabled = rocketPyro[3].first,
                pyro4TriggerMode = rocketPyro[3].second,
                pyro4TriggerValue = rocketPyro[3].third,
                pyro1MaxTiltDeg = rocketTilt[0] ?: profileTilt[0],
                pyro2MaxTiltDeg = rocketTilt[1] ?: profileTilt[1],
                pyro3MaxTiltDeg = rocketTilt[2] ?: profileTilt[2],
                pyro4MaxTiltDeg = rocketTilt[3] ?: profileTilt[3],
            )

            // ── The #915 firmware follow-up groups ─────────────────────────
            // Each is null on a rocket that cannot report it (pre-report
            // firmware, or the mini, which has none of this hardware).  null
            // means "we don't know", and the only honest thing to do with that
            // is leave the profile alone — resetting it to an invented default
            // would be a silent change dressed up as a reconciliation.

            cfg.servoExtras?.let { e ->
                if (p.servoBias2 != e.bias2 || p.servoBias3 != e.bias3 ||
                    p.servoBias4 != e.bias4
                ) {
                    p = p.copy(servoBias2 = e.bias2, servoBias3 = e.bias3, servoBias4 = e.bias4)
                    changed += GROUP_SERVO_TRIM_24
                }

                // #449 made the profile store ONE travel number, from which the
                // endpoints are derived symmetrically.  An asymmetric
                // rocket-side cal therefore collapses to its span — the profile
                // has no way to express it.
                val travel = e.finMaxDeg - e.finMinDeg
                if (!same(p.finTravelDeg, travel, 2)) {
                    p = p.copy(finTravelDeg = travel)
                    changed += GROUP_FIN_TRAVEL
                }

                val slots = slotsFromAzimuths(e.finAzimuths)
                val reverse = (0..3).map { (e.finReverseMask shr it) and 1 == 1 }
                val rollReverse = (0..3).map { (e.finRollReverseMask shr it) and 1 == 1 }
                val ringMode = ringModeFromAzimuths(e.finAzimuths)
                if (slots != null && (
                        p.finServoAtSlot != slots || p.finReverse != reverse ||
                            p.finRollReverse != rollReverse || p.finRingMode != ringMode
                        )
                ) {
                    p = p.copy(
                        finServoAtSlot = slots, finReverse = reverse,
                        finRollReverse = rollReverse, finRingMode = ringMode,
                    )
                    changed += GROUP_FIN_LAYOUT
                }
            }

            cfg.flightStabilizationExtras?.let { g ->
                if (!same(p.pnNavGain, g.navGain, 2) ||
                    !same(p.pnMaxAccel, g.maxAccel, 1) ||
                    !same(p.pnAccelToFin, g.accelToFin, 2) ||
                    !same(p.pnMaxFinDeg, g.maxFinDeg, 1) ||
                    !same(p.pnMinSpeed, g.minSpeed, 1) ||
                    p.pnCoastDelayMs != g.coastDelayMs ||
                    p.pnTargetMode != g.targetMode ||
                    !same(p.pnTargetE, g.targetE, 1) ||
                    !same(p.pnTargetN, g.targetN, 1) ||
                    !same(p.pnTargetAltM, g.targetAltM, 1) ||
                    !same(p.pnKpPos, g.kpPos, 2) ||
                    !same(p.pnKdVel, g.kdVel, 2) ||
                    p.pnFlightStabilizationLaw != g.flightStabilizationLaw
                ) {
                    p = p.copy(
                        pnNavGain = g.navGain, pnMaxAccel = g.maxAccel,
                        pnAccelToFin = g.accelToFin, pnMaxFinDeg = g.maxFinDeg,
                        pnMinSpeed = g.minSpeed, pnCoastDelayMs = g.coastDelayMs,
                        pnTargetMode = g.targetMode, pnTargetE = g.targetE,
                        pnTargetN = g.targetN, pnTargetAltM = g.targetAltM,
                        pnKpPos = g.kpPos, pnKdVel = g.kdVel,
                        pnFlightStabilizationLaw = g.flightStabilizationLaw,
                    )
                    changed += GROUP_FLIGHT_STABILIZATION_PARAMS
                }
            }

            // The tilt limits ride config_tilt, which only a flight computer
            // that holds settable limits sends; null leaves the profile's.
            cfg.flightStabilizationTilt?.let { t ->
                if (!same(p.pnTiltLimitBoostDeg, t.boostDeg, 1) ||
                    !same(p.pnTiltLimitCoastDeg, t.coastDeg, 1)
                ) {
                    p = p.copy(pnTiltLimitBoostDeg = t.boostDeg, pnTiltLimitCoastDeg = t.coastDeg)
                    if (GROUP_FLIGHT_STABILIZATION_PARAMS !in changed) changed += GROUP_FLIGHT_STABILIZATION_PARAMS
                }
            }

            cfg.rollWaypoints?.let { wps ->
                val differs = wps.size != p.rollWaypoints.size ||
                    wps.zip(p.rollWaypoints).any { (r, mine) ->
                        !same(r.timeS, mine.timeSeconds, 2) ||
                            !same(r.angleDeg, mine.angleDeg, 1)
                    }
                if (differs) {
                    p = p.copy(
                        rollWaypoints = wps.map {
                            ProfileRollWaypoint(timeSeconds = it.timeS, angleDeg = it.angleDeg)
                        },
                    )
                    changed += GROUP_ROLL_PROFILE
                }
            }

            if (keep.isEmpty()) return AdoptionResult(p, changed)
            for (g in keep) p = ConfigGroups.copy(g, from = profile, to = p)
            return AdoptionResult(p, changed.filter { ConfigGroups.ofAdoptionLabel(it) !in keep })
        }

        /**
         * Ring mode from the reported azimuths: "+" is the on-axis set
         * {0,90,180,270}, "×" the 45°-rotated one.  Anything else reads as "+"
         * — the profile has no third mode, and the azimuths still round-trip
         * through finServoAtSlot.
         */
        public fun ringModeFromAzimuths(az: List<Float>): Int {
            val rotated = az.any { a ->
                val m = ((a % 90) + 90) % 90
                kotlin.math.abs(m - 45f) < 1f
            }
            return if (rotated) 1 else 0
        }

        /**
         * Invert the app's slot→servo mapping from the azimuths the FC reports.
         * Returns null if they don't describe four distinct slots, in which
         * case the layout is left alone rather than guessed at — putting the
         * wrong servo on the wrong fin is worse than not knowing.
         */
        public fun slotsFromAzimuths(az: List<Float>): List<Int>? {
            if (az.size != 4) return null
            val slots = IntArray(4)
            val filled = mutableSetOf<Int>()
            az.forEachIndexed { servoIdx, a ->
                val norm = ((a % 360f) + 360f) % 360f
                // FLOOR, not round-to-nearest: a slot IS a quadrant of the
                // ring, and the "x" layout's azimuths (45/135/225/315) land
                // exactly on rounding ties — where Kotlin breaks to even and
                // Swift breaks away from zero, so the two platforms derived
                // DIFFERENT fin mappings from the same rocket.  Flooring has
                // no tie to break and gives 0..3 for both ring modes.
                val slot = kotlin.math.floor(norm / 90f).toInt().coerceIn(0, 3)
                if (!filled.add(slot)) return null      // two servos, one slot
                slots[slot] = servoIdx + 1              // servos are 1-based
            }
            return if (filled.size == 4) slots.toList() else null
        }

        /**
         * Equal once both sides are rounded to the decimals the value is
         * serialised at in the readback JSON.
         */
        /**
         * The ascent channels' since-launch tilts and floors (config_pyro_lim:
         * "p<n>te", "p<n>h", "p<n>c") into [profile].  Each is taken only
         * for a channel the rocket has in an ascent mode, and only where it
         * reports one (a rocket with no ascent channel, or firmware that
         * predates the frame, does not), else the profile keeps its own.  A
         * floor that agrees at the wire's 1 decimal keeps the profile's value
         * (15 m entered as 49 ft is 14.94 m, read back as 14.9).  [changed]
         * names each channel taken ("Pyro 3"), as [adopt] does.  [adopt] runs
         * it, and so does the late one-shot when the frame comes after the
         * connect-time pass.
         *
         * Delay until predicted tilt ("p<n>ut", "p<n>um") by the same rule:
         * "p<n>ut" 0 turns it off and keeps the profile's predicted tilt and
         * max delay for when it is switched back on; any other value turns
         * it on with that tilt, and "p<n>um" (2 decimals, as the delay is
         * compared) as its max delay.  An older rocket that reports neither
         * leaves the profile's as it is.
         */
        public fun adoptPyroLimits(profile: RocketProfile, cfg: RocketConfig): AdoptionResult {
            val ascent = listOf(cfg.pyro1TriggerMode, cfg.pyro2TriggerMode, cfg.pyro3TriggerMode, cfg.pyro4TriggerMode)
                .map { PyroTriggerRule.isAscent(it) }
            fun <T> reported(v: List<T?>): List<T?> = List(4) { i -> v[i]?.takeIf { ascent[i] } }
            val p = profile
            val rocketEver = reported(
                listOf(cfg.pyro1MaxTiltEverDeg, cfg.pyro2MaxTiltEverDeg, cfg.pyro3MaxTiltEverDeg, cfg.pyro4MaxTiltEverDeg),
            )
            val profileEver =
                listOf(p.pyro1MaxTiltEverDeg, p.pyro2MaxTiltEverDeg, p.pyro3MaxTiltEverDeg, p.pyro4MaxTiltEverDeg)
            val rocketHeight = reported(
                listOf(cfg.pyro1MinHeightM, cfg.pyro2MinHeightM, cfg.pyro3MinHeightM, cfg.pyro4MinHeightM),
            )
            val profileHeight = listOf(p.pyro1MinHeightM, p.pyro2MinHeightM, p.pyro3MinHeightM, p.pyro4MinHeightM)
            val rocketClimb = reported(
                listOf(cfg.pyro1MinClimbMps, cfg.pyro2MinClimbMps, cfg.pyro3MinClimbMps, cfg.pyro4MinClimbMps),
            )
            val profileClimb =
                listOf(p.pyro1MinClimbMps, p.pyro2MinClimbMps, p.pyro3MinClimbMps, p.pyro4MinClimbMps)
            val rocketUntil = reported(
                listOf(cfg.pyro1UntilTiltDeg, cfg.pyro2UntilTiltDeg, cfg.pyro3UntilTiltDeg, cfg.pyro4UntilTiltDeg),
            )
            val rocketUntilMax = reported(
                listOf(cfg.pyro1UntilMaxDelayS, cfg.pyro2UntilMaxDelayS, cfg.pyro3UntilMaxDelayS, cfg.pyro4UntilMaxDelayS),
            )
            val profileUntilOn = listOf(p.pyro1UntilTiltOn, p.pyro2UntilTiltOn, p.pyro3UntilTiltOn, p.pyro4UntilTiltOn)
            val profileUntil = listOf(p.pyro1UntilTiltDeg, p.pyro2UntilTiltDeg, p.pyro3UntilTiltDeg, p.pyro4UntilTiltDeg)
            val profileUntilMax =
                listOf(p.pyro1UntilMaxDelayS, p.pyro2UntilMaxDelayS, p.pyro3UntilMaxDelayS, p.pyro4UntilMaxDelayS)
            val takeEver = List(4) { i -> rocketEver[i]?.takeIf { it != profileEver[i] } }
            val takeHeight = List(4) { i -> rocketHeight[i]?.takeIf { !same(profileHeight[i], it, 1) } }
            val takeClimb = List(4) { i -> rocketClimb[i]?.takeIf { !same(profileClimb[i], it, 1) } }
            // Delay until: on or off as reported, then (on) its tilt and max delay.
            val takeUntilOn = List(4) { i -> rocketUntil[i]?.let { it != 0 }?.takeIf { it != profileUntilOn[i] } }
            val takeUntil = List(4) { i -> rocketUntil[i]?.takeIf { it != 0 && it != profileUntil[i] } }
            val takeUntilMax = List(4) { i ->
                rocketUntilMax[i]?.takeIf { rocketUntil[i].let { t -> t != null && t != 0 } }
                    ?.takeIf { !same(profileUntilMax[i], it, 2) }
            }
            val changed = (0..3)
                .filter { i ->
                    takeEver[i] != null || takeHeight[i] != null || takeClimb[i] != null ||
                        takeUntilOn[i] != null || takeUntil[i] != null || takeUntilMax[i] != null
                }
                .map { "Pyro ${it + 1}" }
            return AdoptionResult(
                profile = p.copy(
                    pyro1MaxTiltEverDeg = takeEver[0] ?: profileEver[0],
                    pyro2MaxTiltEverDeg = takeEver[1] ?: profileEver[1],
                    pyro3MaxTiltEverDeg = takeEver[2] ?: profileEver[2],
                    pyro4MaxTiltEverDeg = takeEver[3] ?: profileEver[3],
                    pyro1MinHeightM = takeHeight[0] ?: profileHeight[0],
                    pyro2MinHeightM = takeHeight[1] ?: profileHeight[1],
                    pyro3MinHeightM = takeHeight[2] ?: profileHeight[2],
                    pyro4MinHeightM = takeHeight[3] ?: profileHeight[3],
                    pyro1MinClimbMps = takeClimb[0] ?: profileClimb[0],
                    pyro2MinClimbMps = takeClimb[1] ?: profileClimb[1],
                    pyro3MinClimbMps = takeClimb[2] ?: profileClimb[2],
                    pyro4MinClimbMps = takeClimb[3] ?: profileClimb[3],
                    pyro1UntilTiltOn = takeUntilOn[0] ?: profileUntilOn[0],
                    pyro2UntilTiltOn = takeUntilOn[1] ?: profileUntilOn[1],
                    pyro3UntilTiltOn = takeUntilOn[2] ?: profileUntilOn[2],
                    pyro4UntilTiltOn = takeUntilOn[3] ?: profileUntilOn[3],
                    pyro1UntilTiltDeg = takeUntil[0] ?: profileUntil[0],
                    pyro2UntilTiltDeg = takeUntil[1] ?: profileUntil[1],
                    pyro3UntilTiltDeg = takeUntil[2] ?: profileUntil[2],
                    pyro4UntilTiltDeg = takeUntil[3] ?: profileUntil[3],
                    pyro1UntilMaxDelayS = takeUntilMax[0] ?: profileUntilMax[0],
                    pyro2UntilMaxDelayS = takeUntilMax[1] ?: profileUntilMax[1],
                    pyro3UntilMaxDelayS = takeUntilMax[2] ?: profileUntilMax[2],
                    pyro4UntilMaxDelayS = takeUntilMax[3] ?: profileUntilMax[3],
                ),
                changed = changed,
            )
        }

        public fun same(a: Float, b: Float, decimals: Int): Boolean =
            quantise(a, decimals) == quantise(b, decimals)

        /**
         * #1090: the firmware's own serialisation, exactly —
         * `snprintf("%.*f", decimals, (double)v)`, which rounds ties to even
         * on the value's exact binary expansion. `String.format("%.1f", …)`
         * rounds ties UP (-20.25f -> "-20.3" where C gives "-20.2"), so it
         * cannot be used here; BigDecimal over the widened Double sees the
         * same bits the firmware's printf does. Same helper shape
         * CsvGenerator.formatFixed already uses for the same reason.
         */
        private fun quantise(v: Float, decimals: Int): java.math.BigDecimal =
            java.math.BigDecimal(v.toDouble())
                .setScale(decimals, java.math.RoundingMode.HALF_EVEN)

        /** Pure cal-sync decision, shared by mag + sensor cal (testable). */
        public sealed interface CalAction {
            public data class Push(val mag: MagCalData? = null, val sensor: SensorCalData? = null) : CalAction
            public data class WarnMismatch(val savedOn: String, val current: String) : CalAction
            public data object ReadRocket : CalAction
        }

        /**
         * Both halves of the connect-time sync gate must be PRESENT (#836 item 4).
         *
         * This was inline as `cfg != null && id.unitId != null`, and
         * DeviceIdentity.unitId is a NON-NULLABLE String defaulting to "" — so
         * the id half was a constant true and the gate collapsed to the config
         * half, which arrives FIRST. Named and pure so the emptiness rule is
         * pinned by a test rather than living in a lambda where a null check
         * looks reasonable.
         *
         * Emptiness, not nullness: "" is what an un-received identity readback
         * looks like, and syncing against it makes magCalSyncAction take its
         * mismatch branch (no stored cal was ever calibrated on "").
         */
        internal fun readyToSync(hasConfig: Boolean, unitId: String): Boolean =
            hasConfig && unitId.isNotEmpty()

        public fun magCalSyncAction(cal: MagCalData?, deviceUnitId: String): CalAction =
            when {
                cal == null -> CalAction.ReadRocket
                cal.calibratedOnUnitID == deviceUnitId -> CalAction.Push(mag = cal)
                else -> CalAction.WarnMismatch(cal.calibratedOnUnitID, deviceUnitId)
            }

        /**
         * The profile's sensor cal with the high-g bias a six-face save just
         * stored ([bias], board frame m/s²), when the cal is this board's
         * ([deviceUnitId]); the gyro offsets and the date stay the pad
         * calibration's.  Null: nothing to change — no cal, another board's
         * (never pushed), or no board id yet.  iOS
         * ActiveRocketSyncer.sensorCalAfterHighGSave.
         */
        public fun sensorCalAfterHighGSave(
            profileCal: SensorCalData?,
            deviceUnitId: String,
            bias: List<Float>,
        ): SensorCalData? {
            val cal = profileCal ?: return null
            if (deviceUnitId.isEmpty() || cal.calibratedOnUnitID != deviceUnitId || bias.size != 3) return null
            return cal.copy(hgX = bias[0], hgY = bias[1], hgZ = bias[2])
        }

        public fun sensorCalSyncAction(cal: SensorCalData?, deviceUnitId: String): CalAction =
            when {
                cal == null -> CalAction.ReadRocket
                cal.calibratedOnUnitID == deviceUnitId -> CalAction.Push(sensor = cal)
                else -> CalAction.WarnMismatch(cal.calibratedOnUnitID, deviceUnitId)
            }
    }
}
