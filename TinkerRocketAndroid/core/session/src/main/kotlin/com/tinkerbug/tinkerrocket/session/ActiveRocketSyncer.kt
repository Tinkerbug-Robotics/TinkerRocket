package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BatteryType
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.Klobuchar
import com.tinkerbug.tinkerrocket.protocol.MagCalStatus
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.SensorCalStatus
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.SettingsLink.PyroAnswer
import com.tinkerbug.tinkerrocket.session.SettingsLink.PyroSend
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.CoroutineStart
import kotlinx.coroutines.Job
import kotlinx.coroutines.async
import kotlinx.coroutines.coroutineScope
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.conflate
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.filterNotNull
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.flow.merge
import kotlinx.coroutines.flow.onSubscription
import kotlinx.coroutines.launch
import kotlinx.coroutines.withTimeoutOrNull
import java.util.UUID

/**
 * Keeps the connected board and its rocket's settings the same
 * (docs/plans/rockets-and-devices.md, "When a board connects") — port of iOS
 * ActiveRocketSyncer.swift.
 *
 * A rocket has one set of settings, and a board flies in one rocket.  What the
 * rocket owns and the board has yet to confirm (the board is *owed* it) is
 * sent; the rest is read from the board.  Connecting is no command (#915): a
 * board that is owed nothing is read and never written.
 *
 * It is one function, [run], called again after anything it depends on
 * changes: the store, the readback, a write answered, a telemetry frame, what
 * the board can take.  It works from the state at hand, so one run too many
 * changes nothing.  What the connection has shown is the session's
 * ([SettingsLink]), so it outlives an attach.
 *
 * Single-writer: all entry points run on the fleet dispatcher via [scope].
 */
public class ActiveRocketSyncer(
    private val scope: CoroutineScope,
    /** Where an error in a run goes, with the line the user is shown. */
    private val logError: (String, Throwable) -> Unit = { _, _ -> },
) {

    public sealed interface SyncState {
        /** Not attached, or a base station. */
        public data object Idle : SyncState

        /** No readback or hardware ID yet, or the flight computer has not answered. */
        public data object Reading : SyncState

        /**
         * Connected directly, and the syncer is attached to another flight
         * computer: that one's [name].
         */
        public data class OtherBoard(val name: String) : SyncState

        /**
         * The board is in no rocket: nothing is read or sent until the user
         * picks one.  With the reason, when the app took it out of its rocket.
         */
        public data class NeedsRocket(val reason: UnassignReason? = null) : SyncState

        /**
         * The flight computer is off or starting.  The groups owed; none: its
         * settings can't be checked before it runs.
         */
        public data class WaitingForPower(val groups: Set<ConfigGroup>) : SyncState

        /** The flight computer refuses settings in flight. */
        public data class WaitingInFlight(val groups: Set<ConfigGroup>) : SyncState

        /** The out computer hands nothing on while it sends a file. */
        public data class WaitingForDownload(val groups: Set<ConfigGroup>) : SyncState
        public data class Sending(val groups: Set<ConfigGroup>) : SyncState

        /**
         * The pyro config was written.  The flight computer has yet to report
         * it as its own.
         */
        public data object ConfirmingPyro : SyncState

        /**
         * The board holds pyro settings this phone neither read from it nor
         * sent it, and the rocket has a change of its own waiting for it:
         * nothing is written until a person says which stay ([pyroQuestion]).
         */
        public data object AsksPyro : SyncState
        public data object Synced : SyncState
        public data class Failed(val message: String) : SyncState

        /** What the state says, the same on iOS.  Null: nothing. */
        public val text: String?
            get() = when (this) {
                Idle -> null
                Reading -> "Reading this board's settings..."
                is OtherBoard -> BoardText.notSynced(name)
                is NeedsRocket -> "Not in a rocket. Choose the rocket this board flies in"
                is WaitingForPower ->
                    if (groups.isEmpty()) "Power on the flight computer to check its settings."
                    else "Power on the flight computer to send: ${ConfigGroups.labels(groups)}."
                is WaitingInFlight -> "Not sent in flight: ${ConfigGroups.labels(groups)}."
                is WaitingForDownload -> "Not sent during a file download: ${ConfigGroups.labels(groups)}."
                is Sending -> "Sending the rocket's settings to this board: ${ConfigGroups.labels(groups)}..."
                ConfirmingPyro ->
                    "Waiting for the flight computer to confirm: ${ConfigGroups.label(ConfigGroup.PYRO)}."
                AsksPyro -> ASKS_PYRO_TEXT
                Synced -> "This board has the rocket's settings"
                is Failed -> message
            }
    }

    /**
     * One editable settings group = the command that carries it, and what a
     * rocket owns and a board is owed ([ConfigGroups]).
     * Enum order IS the send order — keep it stable.
     */
    public enum class ConfigGroup(storedAs: String? = null) {
        SERVO, PID, SERVO_ENABLE, GAIN_SCHEDULE, ROLL_CONTROL, ROLL_PROFILE,
        // #1095: orientation and logging rate are separate frames and separate
        // controls: as one group, changing the mounting orientation also
        // re-sent the IMU rate (and vice versa).
        FLIGHT_STABILIZATION("GUIDANCE"), FIN_LAYOUT, CAMERA, IMU_ORIENT, IMU_RATE,
        // cmd 79, after the rate as on iOS: it moves the rate's limit.
        GNSS_LOG,
        // cmd 81, after the GNSS log as on iOS.
        ANTENNA_OFFSET,
        // cmd 88: the out computer's own.
        BATTERY,
        PYRO,
        ;

        /**
         * The name a rocket's settings and a board's record store this group
         * under, the same on iOS.  The constant's own name, except flight
         * stabilization: it keeps "GUIDANCE", the name it was first stored
         * under, so a build from either side of the rename reads the other's
         * files.
         */
        public val storedName: String = storedAs ?: name
    }

    private val _attachedTo = MutableStateFlow<DeviceSession?>(null)

    /**
     * The link it is attached to.  Of two flight computers connected directly
     * only this one is read and sent, and all that follows is about it.
     */
    public val attachedTo: StateFlow<DeviceSession?> = _attachedTo.asStateFlow()

    private val _canTakeSettings = MutableStateFlow(false)

    /**
     * Whether the board takes settings now: powered on, not in flight, no
     * firmware update held open on it and no file being sent.  And whether it
     * is sent any: not while what is kept for the boards can't be saved
     * ([RocketProfileStore.boardsUnsaved]).  What a screen says happens "now",
     * rather than at the next connect, goes by this.
     */
    public val canTakeSettings: StateFlow<Boolean> = _canTakeSettings.asStateFlow()

    private val _syncState = MutableStateFlow<SyncState>(SyncState.Idle)
    public val syncState: StateFlow<SyncState> = _syncState.asStateFlow()

    private val _shownRocketId = MutableStateFlow<UUID?>(null)

    /**
     * The rocket that [syncState] is about; null: none.  A board that is moved
     * is in its next rocket a moment before the sync gets to it, and the state
     * is about the one it left until then.  It is set after the state, so read
     * it before: the last rocket's state is then never taken for the next one's.
     */
    public val shownRocketId: StateFlow<UUID?> = _shownRocketId.asStateFlow()

    private val _writeFailed = MutableStateFlow(false)

    /** The state is that the board did not take a write ([writeFailedText]): its text names Send All. */
    public val writeFailed: StateFlow<Boolean> = _writeFailed.asStateFlow()

    private val _matchedRocketId = MutableStateFlow<UUID?>(null)

    /**
     * The board's rocket, once the board has answered or won't: what the
     * rocket's settings show is then what was read from the board or is on its
     * way to it.  Null until then, and while the board is in no rocket.
     */
    public val matchedRocketId: StateFlow<UUID?> = _matchedRocketId.asStateFlow()

    private val _matchedPyroRocketId = MutableStateFlow<UUID?>(null)

    /**
     * The same for the pyro channels.  The limits of one that fires on the way
     * up come in a report of their own, so it is null, too, until that has come
     * or won't.  But not while the board is owed the channels: the rocket's own
     * are then what counts, limits and all.
     */
    public val matchedPyroRocketId: StateFlow<UUID?> = _matchedPyroRocketId.asStateFlow()

    private val _exchange = MutableStateFlow(SettingsExchange())

    /**
     * What was read from the board and sent to it on this connection, while it
     * is in this rocket.  Sent, that is, but for what the rocket would refuse now.
     */
    public val exchange: StateFlow<SettingsExchange> = _exchange.asStateFlow()

    /** What [SyncState.AsksPyro] asks about: the pyro settings on the board, and the rocket's that wait for it. */
    public data class PyroQuestion(
        val rocketId: UUID,
        val onBoard: List<PyroChannelConfig>,
        val ofRocket: List<PyroChannelConfig>,
    )

    private val _pyroQuestion = MutableStateFlow<PyroQuestion?>(null)

    /** Not null exactly while the state is [SyncState.AsksPyro]; [answerPyro] answers it. */
    public val pyroQuestion: StateFlow<PyroQuestion?> = _pyroQuestion.asStateFlow()

    private val _unreportedGroups = MutableStateFlow<List<String>>(emptyList())

    /** The settings the board does not report back, by name ([unreportedGroups]). */
    public val unreportedGroups: StateFlow<List<String>> = _unreportedGroups.asStateFlow()

    private val _magCalAdvisory = MutableStateFlow(CalibrationSync.Advisory.NONE)
    public val magCalAdvisory: StateFlow<CalibrationSync.Advisory> = _magCalAdvisory.asStateFlow()

    private val _sensorCalAdvisory = MutableStateFlow(CalibrationSync.Advisory.NONE)
    public val sensorCalAdvisory: StateFlow<CalibrationSync.Advisory> = _sensorCalAdvisory.asStateFlow()

    /**
     * Whether the app must send this rocket no settings now: a whole-rocket
     * firmware update is running on it or was left unfinished, so its two
     * computers may disagree, and a pyro config the new out computer saves is
     * one the old flight computer refuses ([RocketUpdatePlan.holdsSettings],
     * docs/plans/rocket-firmware-bundle.md).  The board is still read, and
     * stays owed what it is owed.  Set by AppContainer (iOS: the dashboard),
     * which calls [refresh] when it ends; nothing is held by default.
     */
    public var settingsHold: (DeviceSession) -> Boolean = { false }

    private val session: DeviceSession? get() = _attachedTo.value
    private var store: RocketProfileStore? = null
    private var jobs = mutableListOf<Job>()

    /** The board was asked for its calibration, and its next status frame says. */
    private var magCalReadPending = false
    private var sensorCalReadPending = false

    /** The phone's copy that went to a board with none ([syncCalibrations]). */
    private var magCalSent: MagCalData? = null
    private var sensorCalSent: SensorCalData? = null

    /** Goes up with every telemetry frame and [refresh]: neither shows in any other flow. */
    private val nudges = MutableStateFlow(0)

    /** The errors logged so far, by what they say. */
    private val logged = mutableSetOf<String>()

    // ── Lifecycle ────────────────────────────────────────────────────────

    public fun attach(session: DeviceSession, store: RocketProfileStore) {
        // Idempotent for the same pair (#375): the container hands the link
        // over again on every change of the fleet.  A new session object (a
        // reconnect) is attached anew.
        if (session === this.session && store === this.store) return

        detach()
        _attachedTo.value = session
        this.store = store

        // Visible from the first moment we own this link: "connected but not
        // read" must never render as silent Idle (#375).
        _syncState.value = if (session.isBaseStation) SyncState.Idle else SyncState.Reading

        store.saveAgain()
        session.onOwnTelemetry = { heard(session) }
        jobs += scope.launch {
            merge<Any?>(
                store.boards, store.boardsUnsaved, store.profiles,
                session.settingsLink, session.identity, session.isConnected,
                session.downloadState.map { it.active }.distinctUntilChanged(), session.sendsFile,
                nudges,
            ).conflate().collect { runGuarded(session, store) }
        }

        // The answers to [syncCalibrations].  Every frame: a board that repeats
        // what it said before the question changes no StateFlow.
        jobs += scope.launch { session.magCalFrames.collect { takeMagCal(session, store, it) } }
        jobs += scope.launch { session.sensorCalFrames.collect { takeSensorCal(session, store, it) } }
    }

    public fun detach() {
        jobs.forEach { it.cancel() }
        jobs.clear()
        session?.onOwnTelemetry = null
        lastHeardMs = null
        waits.forEach { it.drop() }
        // Not answered yet: the link asks again if it is attached again.
        if ((magCalReadPending && magCalSent == null) || (sensorCalReadPending && sensorCalSent == null)) {
            session?.updateSettingsLink { it.copy(calibrationsSynced = false) }
        }
        // The saved choice again, where an Unassigned board had none.
        store?.restoreActive()
        _attachedTo.value = null
        _canTakeSettings.value = false
        store = null
        magCalReadPending = false
        sensorCalReadPending = false
        magCalSent = null
        sensorCalSent = null
        _syncState.value = SyncState.Idle
        _pyroQuestion.value = null
        _shownRocketId.value = null
        _writeFailed.value = false
        _matchedRocketId.value = null
        _matchedPyroRocketId.value = null
        _exchange.value = SettingsExchange()
        _unreportedGroups.value = emptyList()
        _magCalAdvisory.value = CalibrationSync.Advisory.NONE
        _sensorCalAdvisory.value = CalibrationSync.Advisory.NONE
    }

    /** [settingsHold] may answer otherwise now. */
    public fun refresh() {
        nudges.value += 1
    }

    // ── The sync ─────────────────────────────────────────────────────────

    /**
     * A run that ends in an error (a file the app can't write, say) says so,
     * and the next change runs again.  Let out, the error would end the
     * coroutine, and with it the sync, for the rest of the connection.
     */
    private fun runGuarded(s: DeviceSession, st: RocketProfileStore) {
        try {
            run(s, st)
        } catch (e: CancellationException) {
            throw e
        } catch (e: Throwable) {
            waits.forEach { it.drop() }
            val text = "The settings sync failed: ${e.message ?: e.javaClass.simpleName}"
            _syncState.value = SyncState.Failed(text)
            _shownRocketId.value = st.rocketOfBoard(s.identity.value.unitId)?.id
            _writeFailed.value = false
            if (logged.add(text)) logError(text, e)
        }
    }

    private fun run(s: DeviceSession, st: RocketProfileStore) {
        _canTakeSettings.value = s.isConnected.value && !s.isBaseStation && Now(s, st).run { canTake && !unsaved }
        if (!s.isConnected.value) return
        // A role read from the advertised name can be wrong until the identity
        // arrives (the SUBSONIC case), so it is asked at every run (#375).
        if (s.isBaseStation) {
            _syncState.value = SyncState.Idle
            return
        }
        val askAgain = endWaits(s, st)
        // What a pass changes, the next one goes by: a board out of its
        // rocket, a group newly read.
        for (pass in 1..MAX_PASSES) {
            val boards = st.boards.value
            val profiles = st.profiles.value
            val writes = s.settingsLink.value.writes
            readAndSend(s, st)
            val settled = st.boards.value === boards && st.profiles.value === profiles &&
                s.settingsLink.value.writes == writes
            if (settled) break
        }
        val now = Now(s, st)
        if (now.matched && now.canTake && !s.settingsLink.value.calibrationsSynced) syncCalibrations(s)
        beginWaits(s, now, askAgain)
        show(s, now)
    }

    /**
     * The attached board as it stands: what it can take, the rocket it is in
     * and what it is owed.
     */
    private inner class Now(s: DeviceSession, private val st: RocketProfileStore) {
        private val link = s.settingsLink.value
        val power = powerOf(s)
        val held = settingsHold(s)
        val unsaved = st.boardsUnsaved.value
        val downloading = s.isBusyWithFile
        val canTake = power == Power.ON && !held && !downloading

        // #836: "" is a hardware ID that has not arrived, not one to sync by.
        val unitId = s.identity.value.unitId

        /** There is a readback, and a board to go with it. */
        val isRead = unitId.isNotEmpty() && link.hasReadback
        val rocketId: UUID? = if (isRead) st.rocketOfBoard(unitId)?.id else null

        /** The groups that apply to the board. */
        val applying = ConfigGroups.applyingTo(s.boardFamily)

        /** The flight computer has answered, or won't. */
        val answered = link.answered(canTake)
        val matched = rocketId != null && (answered || link.waitUsedUp)

        /** The rocket's settings. */
        val settings: RocketProfile? get() = rocketId?.let { st.settingsOf(it) }

        /** What the board is owed. */
        val owed: Set<ConfigGroup> get() = if (rocketId == null) emptySet() else st.owedTo(unitId) intersect applying

        /** Why the app took the board out of its rocket, if it did. */
        val unassignReason: UnassignReason? get() = st.unassignReason(unitId)

        // What is waited for. Only while the board can take settings: nothing
        // gets on otherwise.

        val awaitsAnswer = canTake && !answered && !link.waitUsedUp

        /** An ascent channel's limits, for what is read or to confirm what was written. */
        val awaitsLimits: Boolean
            get() {
                if (!canTake || !link.limitsMissing || link.limitsWaitUsedUp) return false
                val settings = settings ?: return false
                return ConfigGroup.PYRO !in owed || link.pyroAnswer(settings) == PyroAnswer.LIMITS_TO_COME ||
                    pyroSend == PyroSend.WAIT
            }

        /**
         * Whether the rocket's pyro settings, where they are owed and to be
         * written now, go out over what the board holds
         * ([SettingsLink.pyroSend]).  SEND also where there is nothing to hold
         * back.
         */
        val pyroSend: PyroSend
            get() {
                val settings = settings
                if (settings == null || ConfigGroup.PYRO !in owed || !canTake || !matched || unsaved) return PyroSend.SEND
                // A rocket would refuse them: the state says that.
                if (ConfigGroups.frame(ConfigGroup.PYRO, settings) == null) return PyroSend.SEND
                val sent = link.sent[ConfigGroup.PYRO]
                val written = sent != null && sent.write > 0 && ConfigGroups.same(sent.settings, settings, ConfigGroup.PYRO)
                return if (written) PyroSend.SEND else link.pyroSend(settings, st.pyroOverOf(unitId))
            }

        /** The flight computer to take the next write. */
        val awaitsTaking = canTake && link.taken < link.acknowledged

        /** The flight computer's word on the pyro settings it took. */
        val awaitsPyroReport: Boolean
            get() = canTake && ConfigGroup.PYRO in owed && settings?.let { link.pyroReportDue(it) } == true

        /** The same after it has reported others: that it still reports these. */
        val awaitsLatePyro: Boolean get() = awaitsPyroReport && link.reportsOtherPyro(settings!!)
    }

    /** Steps 1 to 3 of the design. */
    private fun readAndSend(s: DeviceSession, st: RocketProfileStore) {
        val now = Now(s, st)
        if (!now.isRead) return
        s.updateSettingsLink { it.inRocket(now.rocketId) }
        val rocketId = now.rocketId ?: return st.suspendActive()
        if (st.activeId.value != rocketId) st.setActive(rocketId)
        // An erased or replaced flight computer is asked about, not read: its
        // defaults would become the rocket's, and be sent to its other boards.
        val tooOldFor = st.tooOldFor(now.unitId)
        if (lostSettings(s.settingsLink.value, now.settings!!, now.applying - now.owed, tooOldFor)) {
            return st.unassignBoard(now.unitId, UnassignReason.ERASED)
        }
        sendWhatFirmwareLacked(s, st, now, tooOldFor)
        // Nor is a battery type nobody has set on the board a change made on it.
        if (neverGivenBatteryType(s.settingsLink.value, now.settings!!)) {
            st.owe(now.unitId, setOf(ConfigGroup.BATTERY))
        }
        read(s, st, now)
        // Read while it is owed no pyro settings: the board and its rocket
        // agree on them.
        if (now.matched && ConfigGroup.PYRO !in st.owedTo(now.unitId)) st.pyroAgreed(now.unitId)
        // Opened again, the app would go by the file.  A board that was sent
        // what the file does not say it is owed would be read, and what it was
        // sent for one rocket taken for another's.
        if (now.canTake && now.matched && !st.boardsUnsaved.value) send(s, st, now)
    }

    /**
     * Whether what a flight computer with nothing stored reports shows that it
     * lost its rocket's settings: the rocket owns pyro channels, or a part of
     * a group is back at the factory default where the rocket's is not.  Of
     * [groups], those the board is not owed.  One that was sent says nothing:
     * the report may be older.  Nor does one that its firmware was [tooOldFor]:
     * it never held that.
     */
    private fun lostSettings(
        link: SettingsLink, settings: RocketProfile, groups: Set<ConfigGroup>, tooOldFor: Set<ConfigGroup>,
    ): Boolean {
        if (link.storedAtFirstAnswer != false) return false
        return (groups intersect settings.ownedGroups).any { g ->
            g !in link.sent && g != ConfigGroup.BATTERY &&   // the out computer's own
                (g == ConfigGroup.PYRO || g !in tooOldFor && link.vouches(g) && link.backAtDefault(g, settings))
        }
    }

    /**
     * Whether the board has never been given a battery type while its rocket
     * has one that is not the default: a board that was erased, say.  One that
     * was sent it on this connection has it, whatever an older report says.
     */
    private fun neverGivenBatteryType(link: SettingsLink, settings: RocketProfile): Boolean =
        link.report?.batteryTypeNeverSet == true && ConfigGroup.BATTERY in settings.ownedGroups &&
            settings.batteryType != BatteryType.LIPO.raw && ConfigGroup.BATTERY !in link.sent

    /**
     * The board was sent these when its firmware was [tooOldFor] them, and now
     * it reports them: it has newer firmware, and has them at their defaults.
     * That is no change made on the board, so they are sent again, not read.
     */
    private fun sendWhatFirmwareLacked(
        s: DeviceSession, st: RocketProfileStore, now: Now, tooOldFor: Set<ConfigGroup>,
    ) {
        val settings = now.settings!!
        val link = s.settingsLink.value
        val learned = (tooOldFor intersect settings.ownedGroups intersect (now.applying - now.owed))
            .filter { link.hasAllOf(it, settings) }.toSet()
        if (learned.isEmpty()) return
        s.updateSettingsLink { it.withOpen(learned) }
        st.owe(now.unitId, learned, pyroHeld = link.storedPyro(settings))
    }

    /**
     * Take what the board holds for the groups it is not owed.  A value sent
     * stands for the readback, which may be older, and stays owed until the
     * board has confirmed it.  After a write that failed, the value sent before
     * that one stands, or else the readback counts; either way it is owed to
     * the board: the failed write may have got there all the same.
     */
    private fun read(s: DeviceSession, st: RocketProfileStore, now: Now) {
        val settings = now.settings!!
        val notOwed = now.applying - now.owed
        // The flight computer now reports other channels than those it had:
        // sent and no longer confirmed, they are owed again below.
        if (ConfigGroup.PYRO in notOwed intersect settings.ownedGroups && s.settingsLink.value.pyroDiffers(settings)) {
            s.updateSettingsLink { it.withOpen(setOf(ConfigGroup.PYRO)) }
        }
        val link = s.settingsLink.value
        var values = settings
        val changed = mutableSetOf<ConfigGroup>()
        val vouched = mutableSetOf<ConfigGroup>()
        val unconfirmed = mutableSetOf<ConfigGroup>()
        for (g in notOwed) {
            val last = link.sent[g]
            val sent = last?.standing
            val holds = if (sent != null) {
                vouched += g
                sent.settings
            } else {
                val reported = link.reported(g, over = settings) ?: continue
                val vouches = now.answered && link.vouches(g)
                if (g in settings.ownedGroups && !vouches) continue
                if (vouches) vouched += g
                reported
            }
            if (g in vouched && (sent?.confirmed == false || last?.failed == true)) unconfirmed += g
            // Equal at the precision it is reported in: the rocket keeps its
            // own digits.
            if (ConfigGroups.sameOnWire(holds, settings, g)) continue
            values = ConfigGroups.copy(g, from = holds, to = values)
            changed += g
        }
        st.owe(now.unitId, unconfirmed, pyroHeld = link.sent[ConfigGroup.PYRO]?.standing?.settings?.pyroChannels)
        st.take(now.unitId, values, changed, vouched)
        // Of these only the out computer's copy is ever reported, unchecked: a
        // value the flight computer refuses is one it does not hold.
        val read = now.settings!!
        st.owe(
            now.unitId,
            (OUT_COMPUTER_ONLY intersect now.applying intersect read.ownedGroups)
                .filter { SettingsLimits.refuses(it, read) }.toSet(),
        )

        val news = vouched intersect (changed + (vouched - settings.ownedGroups))
        if (news.isNotEmpty()) {
            val first = (settings.ownedGroups intersect now.applying).isEmpty()
            s.updateSettingsLink {
                val told = it.exchange
                it.copy(exchange = told.copy(read = told.read + news, firstRead = told.firstRead || first))
            }
        }
    }

    /**
     * Send what the board is owed.  A value already sent on this connection is
     * waited for, not sent again.
     */
    private fun send(s: DeviceSession, st: RocketProfileStore, now: Now) {
        val settings = now.settings!!
        val done = mutableSetOf<ConfigGroup>()
        for (g in now.applying intersect now.owed) {
            if (g == ConfigGroup.PYRO && s.settingsLink.value.pyroAnswer(settings) == PyroAnswer.HOLDS) {
                s.updateSettingsLink { it.withPyroConfirmed(settings) }
                done += g
                continue
            }
            // A rocket would refuse it: it stays owed, and the state says why.
            val frame = ConfigGroups.frame(g, settings) ?: continue
            val sent = s.settingsLink.value.sent[g]
            if (sent != null && sent.write > 0 && ConfigGroups.same(sent.settings, settings, g)) {
                if (sent.confirmed) done += g
                continue
            }
            if (g == ConfigGroup.PYRO) {
                // Not over pyro settings this phone has not seen: a person is
                // asked first.  What the board holds now, and what it is about
                // to, are known from here on.
                val link = s.settingsLink.value
                if (link.pyroSend(settings, st.pyroOverOf(now.unitId)) != PyroSend.SEND) continue
                st.pyroHeld(now.unitId, listOfNotNull(link.storedPyro(settings), settings.pyroChannels))
            }
            s.sendSettings(g, settings, frame)
            // The dashboard shows them at once; the board reports them later.
            if (g == ConfigGroup.PYRO) s.mirrorPyroConfig(settings.pyroChannels)
            if (g == ConfigGroup.ANTENNA_OFFSET) s.mirrorAntennaOffset(settings.antennaOffset)
        }
        deliver(s, st, now.unitId, done)
    }

    private fun deliver(s: DeviceSession, st: RocketProfileStore, unitId: String, groups: Set<ConfigGroup>) {
        val done = st.owedTo(unitId) intersect groups
        if (done.isEmpty()) return
        s.updateSettingsLink { it.copy(exchange = it.exchange.copy(sent = it.exchange.sent + done)) }
        val link = s.settingsLink.value
        val settings = st.profileBoundTo(unitId)!!
        st.delivered(unitId, done, tooOldFor = done.filterNot { link.hasAllOf(it, settings) }.toSet())
    }

    // ── What is shown ────────────────────────────────────────────────────

    private fun show(s: DeviceSession, now: Now) {
        val link = s.settingsLink.value
        // Of what the rocket would refuse now the state says that it is not
        // sent.  That the value before it was is not said beside that.
        val refused = now.settings?.let { SettingsLimits.notSent(now.owed, it) }.orEmpty().map { it.group }.toSet()
        _exchange.value = link.exchange.copy(sent = link.exchange.sent - refused)
        _unreportedGroups.value = link.report?.takeIf { now.isRead }?.unreportedGroups(s.boardFamily).orEmpty()
        _matchedRocketId.value = now.rocketId.takeIf { now.matched }
        _matchedPyroRocketId.value = now.rocketId.takeIf {
            now.matched && (ConfigGroup.PYRO in now.owed || !link.limitsMissing || link.limitsWaitUsedUp)
        }
        val failed = now.owed.filter { link.sent[it]?.failed == true }
        val state = stateOf(link, now, failed)
        _pyroQuestion.value = now.settings?.takeIf { state == SyncState.AsksPyro }?.let { settings ->
            link.storedPyro(settings)?.let { PyroQuestion(settings.id, onBoard = it, ofRocket = settings.pyroChannels) }
        }
        _syncState.value = state
        _shownRocketId.value = now.rocketId
        _writeFailed.value = failed.isNotEmpty() && state == SyncState.Failed(writeFailedText(failed))
    }

    /** The first of these that applies.  [failed]: the groups owed whose last write failed. */
    private fun stateOf(link: SettingsLink, now: Now, failed: List<ConfigGroup>): SyncState {
        if (!now.isRead) return SyncState.Reading
        val settings = now.settings ?: return SyncState.NeedsRocket(now.unassignReason)
        val owed = now.owed
        SettingsLimits.notSent(owed, settings).firstOrNull()?.let { return SyncState.Failed(it.why) }
        if (now.held && owed.isNotEmpty()) return SyncState.Failed(HELD_TEXT)
        if (now.unsaved) return SyncState.Failed(UNSAVED_TEXT)
        when (now.power) {
            Power.UNKNOWN -> return SyncState.Reading
            Power.OFF -> if (owed.isNotEmpty() || !now.matched) return SyncState.WaitingForPower(owed)
            Power.IN_FLIGHT -> if (owed.isNotEmpty()) return SyncState.WaitingInFlight(owed)
            Power.ON -> Unit
        }
        if (now.downloading && owed.isNotEmpty()) return SyncState.WaitingForDownload(owed)
        if (!now.matched) return SyncState.Reading
        when (now.pyroSend) {
            PyroSend.ASK -> return SyncState.AsksPyro
            // The limits are part of what the board holds: it is still read.
            PyroSend.WAIT -> return SyncState.Reading
            PyroSend.SEND -> Unit
        }
        if (failed.isNotEmpty()) return SyncState.Failed(writeFailedText(failed))
        if (owed == setOf(ConfigGroup.PYRO) && link.isAcknowledged(ConfigGroup.PYRO) && !link.namesNoSource) {
            return SyncState.ConfirmingPyro
        }
        return if (owed.isEmpty()) SyncState.Synced else SyncState.Sending(owed)
    }

    // ── What the board can take ──────────────────────────────────────────

    private enum class Power {
        /** No telemetry yet. */
        UNKNOWN,

        /** The flight computer is off or starting. */
        OFF,

        /** It refuses settings in flight, though the out computer acknowledges them. */
        IN_FLIGHT,
        ON,
    }

    private fun powerOf(s: DeviceSession): Power {
        if (!s.hasReceivedTelemetry.value) return Power.UNKNOWN
        val t = s.telemetry.value
        val access = settingsAccess(
            isConnected = true, isBaseStation = false, hasReceivedTelemetry = true,
            pwrPinOn = t.pwrPinOn, state = t.state, bootStepReported = t.fcBooting,
        )
        return when {
            !access.allowsFlightComputerSettings -> Power.OFF
            t.state == "INFLIGHT" -> Power.IN_FLIGHT
            else -> Power.ON
        }
    }

    // ── The board's time ─────────────────────────────────────────────────

    /** When the board's last frame came, if that one showed its flight computer running. */
    private var lastHeardMs: Long? = null
    private val answerWait = Wait(ANSWER_WAIT_MS)
    private val limitsWait = Wait(ANSWER_WAIT_MS)
    private val takeWait = Wait(TAKE_MS)
    private val askWait = Wait(ASK_AGAIN_MS)
    private val lateWait = Wait(LATE_MS)
    private val waits = listOf(answerWait, limitsWait, takeWait, askWait, lateWait)

    /**
     * Something waited for, for as long as the board itself has been heard
     * running its flight computer: every telemetry frame with live data that
     * says so adds the time since the one before.  A timer would go on through
     * the 2 to 4 s in which Bluetooth still shows a board whose battery was
     * just pulled, or while its flight computer hangs.
     */
    private class Wait(private val lengthMs: Long) {
        private var sinceMs: Long? = null
        private var heardMs = 0L

        /** The board was heard at [nowMs], and at [beforeMs] before that. */
        fun hear(beforeMs: Long, nowMs: Long) {
            val since = sinceMs ?: return
            heardMs += (nowMs - maxOf(beforeMs, since)).coerceIn(0, LONGEST_GAP_MS)
            // The phone's clock can be set back.
            sinceMs = minOf(since, nowMs)
        }

        /** Begins at [nowMs] if it is [needed] and does not run yet; is dropped if not. */
        fun runWhile(needed: Boolean, nowMs: Long) {
            if (!needed) drop() else if (sinceMs == null) sinceMs = nowMs
        }

        /** Whether it is over.  If so the next one begins where it ended, or [restMs] ago if that is later. */
        fun takeEnd(restMs: Long = Long.MAX_VALUE): Boolean {
            if (heardMs < lengthMs) return false
            heardMs = minOf(heardMs - lengthMs, restMs).coerceAtLeast(0)
            return true
        }

        fun drop() {
            sinceMs = null
            heardMs = 0
        }
    }

    /**
     * A telemetry frame of the board's came in.  Counted here, before any run,
     * so that a bad one between two good ones is not missed.
     */
    private fun heard(s: DeviceSession) {
        val nowMs = s.nowMs()
        val before = lastHeardMs
        val power = powerOf(s)
        if (power == Power.IN_FLIGHT && s.telemetry.value.simActive) s.updateSettingsLink { it.inSimulatedFlight() }
        val good = power == Power.ON && s.telemetry.value.dataStatus == TelemetryData.DataStatus.LIVE
        lastHeardMs = nowMs.takeIf { good }
        if (good && before != null) waits.forEach { it.hear(before, nowMs) }
        nudges.value += 1
    }

    /**
     * The waits that are over, for something still missing, take effect.  True
     * when the flight computer's pyro report is to be asked for again.
     */
    private fun endWaits(s: DeviceSession, st: RocketProfileStore): Boolean {
        val now = Now(s, st)
        if (now.awaitsAnswer && answerWait.takeEnd()) s.updateSettingsLink { it.copy(waitUsedUp = true) }
        if (now.awaitsLimits && limitsWait.takeEnd()) s.updateSettingsLink { it.copy(limitsWaitUsedUp = true) }
        // The next write's time starts where the last one's ended, but not
        // before the board had it.
        while (Now(s, st).awaitsTaking && takeWait.takeEnd(restMs = s.nowMs() - s.settingsLink.value.answeredAtMs)) {
            val before = s.settingsLink.value.sent
            s.updateSettingsLink { it.withTaken() }
            // What that confirmed is delivered while the rocket still has the
            // value sent.
            val settings = now.settings ?: continue
            val confirmed = s.settingsLink.value.sent.filter { (g, sent) ->
                sent.confirmed && before[g]?.confirmed == false && ConfigGroups.same(sent.settings, settings, g)
            }
            deliver(s, st, now.unitId, confirmed.keys)
        }
        // The pyro settings never got to the flight computer: the out computer
        // acknowledges a command that it has no room for, too, and drops it.
        if (Now(s, st).awaitsLatePyro && lateWait.takeEnd()) {
            s.updateSettingsLink { it.withOpen(setOf(ConfigGroup.PYRO)) }
        }
        return Now(s, st).awaitsPyroReport && askWait.takeEnd()
    }

    /** The waits begin or are dropped.  A pyro report that is due is asked for, once per write and when [askAgain]. */
    private fun beginWaits(s: DeviceSession, now: Now, askAgain: Boolean) {
        val nowMs = s.nowMs()
        answerWait.runWhile(now.awaitsAnswer, nowMs)
        limitsWait.runWhile(now.awaitsLimits, nowMs)
        takeWait.runWhile(now.awaitsTaking, nowMs)
        askWait.runWhile(now.awaitsPyroReport, nowMs)
        lateWait.runWhile(now.awaitsLatePyro, nowMs)
        val link = s.settingsLink.value
        val write = link.sent[ConfigGroup.PYRO]?.write ?: 0
        if (now.awaitsPyroReport && (askAgain || link.askedAbout != write)) {
            s.updateSettingsLink { it.copy(askedAbout = write) }
            s.requestConfig()
        }
    }

    // ── Send All ─────────────────────────────────────────────────────────

    /**
     * Every setting as the app shows it becomes the rocket's own, and all of
     * them are written to the board again: what the app offers for settings a
     * board cannot report.  What the board can't take now is owed.
     */
    public fun sendAllSettings() {
        val s = session ?: return
        val st = store ?: return
        if (!s.isConnected.value || !s.settingsLink.value.hasReadback) return
        val groups = st.sendAll(s.identity.value.unitId, s.boardFamily)
        if (groups.isNotEmpty()) s.updateSettingsLink { it.withWrittenAgain(groups) }
    }

    /**
     * A person's answer to [pyroQuestion].  [keepBoards]: the pyro settings on
     * the board stay, and the rocket takes them, as from any board that was
     * changed elsewhere.  Otherwise the rocket's are sent over the ones the
     * person was shown; should the board hold others again by then, the
     * question comes again.
     */
    public fun answerPyro(keepBoards: Boolean) {
        val s = session ?: return
        val st = store ?: return
        val question = _pyroQuestion.value ?: return
        val unitId = s.identity.value.unitId
        if (keepBoards) {
            s.updateSettingsLink { it.withForgotten(ConfigGroup.PYRO) }
            st.keepPyroOfBoard(unitId)
        } else {
            st.pyroHeld(unitId, listOf(question.onBoard))
        }
        refresh()
    }

    // ── Calibrations ─────────────────────────────────────────────────────

    /**
     * Asks the board for its calibrations, once per connection and after Send
     * All.  What it answers decides ([CalibrationSync]): the board's own is the
     * phone's copy from then on, and a board that has none is sent the phone's.
     */
    private fun syncCalibrations(s: DeviceSession) {
        s.updateSettingsLink { it.copy(calibrationsSynced = true) }
        magCalSent = null
        magCalReadPending = true
        s.sendBareCommand(BleCommandId.MAG_CAL_READ_OC)
        sensorCalSent = null
        sensorCalReadPending = true
        s.sendBareCommand(BleCommandId.SENSOR_CAL_READ_OC)
    }

    private fun takeMagCal(s: DeviceSession, st: RocketProfileStore, status: MagCalStatus) {
        val unitId = s.identity.value.unitId
        if (!magCalReadPending || unitId.isEmpty()) return
        val step = CalibrationSync.mag(status, st.calibrationsOf(unitId).mag, magCalSent != null, unitId, s.nowMs())
        step.keep?.let { st.saveMagCal(unitId, it) }
        magCalReadPending = !step.done
        step.send?.let { cal ->
            if (!Now(s, st).canTake) return askForCalibrationsLater(s)
            magCalSent = cal
            s.sendCommandFrame(Commands.magCalApply(cal.offsetX, cal.offsetY, cal.offsetZ, cal.fieldRuT, cal.residualUT))
        }
        step.advisory?.let { _magCalAdvisory.value = it }
    }

    private fun takeSensorCal(s: DeviceSession, st: RocketProfileStore, status: SensorCalStatus) {
        val unitId = s.identity.value.unitId
        if (!sensorCalReadPending || unitId.isEmpty()) return
        val step = CalibrationSync.gyro(status, st.calibrationsOf(unitId).sensor, sensorCalSent != null, unitId, s.nowMs())
        step.keep?.let { st.saveSensorCal(unitId, it) }
        sensorCalReadPending = !step.done
        step.send?.let { cal ->
            if (!Now(s, st).canTake) return askForCalibrationsLater(s)
            sensorCalSent = cal
            s.sendCommandFrame(Commands.sensorCalApply(cal.gyroX, cal.gyroY, cal.gyroZ, cal.hgX, cal.hgY, cal.hgZ))
        }
        step.advisory?.let { _sensorCalAdvisory.value = it }
    }

    /** The board has none, and can't be sent any now (a file is on its way, say). */
    private fun askForCalibrationsLater(s: DeviceSession) {
        magCalReadPending = false
        sensorCalReadPending = false
        s.updateSettingsLink { it.copy(calibrationsSynced = false) }
    }

    /**
     * Save the mag cal the calibration screen hears of in the board's record,
     * with the status it had heard [before].  One that the user has just
     * accepted there was made in the rocket the board is in.  Otherwise the
     * board was only asked, or has started again, and says which one it has: it
     * is the saved one when the offset is that one's, and else nobody knows
     * which rocket it was made in.
     *
     * Refused while the hardware ID is unknown: the identity readback can land
     * later than the status frame, and a calibration of no board could never
     * be sent to one.  Saved on [scope], the store's single writer: the
     * calibration screens call from the main thread.
     */
    public fun saveMagCalFromBoard(nowMs: Long, before: MagCalSubType? = null) {
        val s = session ?: return
        val st = store ?: return
        val status = s.magCalStatus.value ?: return
        val unitId = s.identity.value.unitId
        if (status.subType != MagCalSubType.APPLIED || unitId.isEmpty()) return
        val cal = MagCalData(
            offsetX = status.offsetX, offsetY = status.offsetY, offsetZ = status.offsetZ,
            fieldRuT = status.fieldRUt, residualUT = status.residualUt,
            calibratedOnUnitID = unitId, calibratedAtMs = nowMs,
        )
        if (!cal.isFinite) return
        scope.launch {
            val saved = st.calibrationsOf(unitId).mag
            val rocketId = when {
                saved != null && saved.hasOffsetOf(cal) -> saved.rocketId
                before == MagCalSubType.REVIEW || before == MagCalSubType.VERIFYING -> st.rocketOfBoard(unitId)?.id
                else -> null
            }
            st.saveMagCal(unitId, cal.copy(rocketId = rocketId))
        }
        _magCalAdvisory.value = CalibrationSync.Advisory.NONE
    }

    /**
     * Saves [status] in the attached board's record, as [saveMagCalFromBoard].
     * False when it cannot: an invalid frame is "the board holds no
     * calibration", the hardware ID can be unknown, and the store takes no
     * number that is not finite.
     */
    private fun saveSensorCal(status: SensorCalStatus, nowMs: Long): Boolean {
        val s = session ?: return false
        val st = store ?: return false
        val unitId = s.identity.value.unitId
        if (!status.valid || unitId.isEmpty()) return false
        val cal = SensorCalData(
            gyroX = status.gyroX, gyroY = status.gyroY, gyroZ = status.gyroZ,
            hgX = status.hgX, hgY = status.hgY, hgZ = status.hgZ,
            calibratedOnUnitID = unitId, calibratedAtMs = nowMs,
        )
        if (!cal.isFinite) return false
        scope.launch { st.saveSensorCal(unitId, cal) }
        _sensorCalAdvisory.value = CalibrationSync.Advisory.NONE
        return true
    }

    /**
     * After the six-face screen saved the high-g's alignment (#1629): the
     * sensor cal saved for [unitId], the board it saved to, takes the [bias]
     * its flight computer now uses (board frame, m/s²), or the phone's copy
     * would have the older bias until the next connect reads it.  The gyro
     * offsets and the date stay the pad calibration's.  Nothing where none is
     * saved.  On [scope], the store's single writer.
     */
    public fun adoptHighGBias(unitId: String, bias: List<Float>) {
        val st = store ?: return
        scope.launch {
            val saved = st.calibrationsOf(unitId).sensor ?: return@launch
            if (bias.size == 3) st.saveSensorCal(unitId, saved.copy(hgX = bias[0], hgY = bias[1], hgZ = bias[2]))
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
         * frame went into the board's record; false when it is invalid (the
         * board holds no calibration), when a number in it is not finite, or
         * when the hardware ID has not landed yet.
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
     * and save what comes back in the board's record — iOS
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
     * is about to be saved, so it must not also raise "the board has a
     * calibration the app hasn't saved".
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
        return SensorCalRun.Answered(frame, now - started, saved = saveSensorCal(frame, now))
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
     * ends in the 0xCB frame, saved in the board's record exactly as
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
                SensorCalRun.Answered(frame, now - started, saved = saveSensorCal(frame, now)),
                legacy = false,
            )
        }
    }

    public companion object {
        /**
         * Which connected flight computer to attach to
         * (docs/plans/rockets-and-devices.md, "When a board connects"): the
         * [active] device when it is one, else the one [attached] already,
         * else the one connected first.  So a base station's tools being open
         * does not stop the board connected beside it from being read and
         * sent.  [flightComputers]: the connected ones, in connection order.
         * Null when there is none.
         */
        public fun <T : Any> choose(flightComputers: List<T>, active: T?, attached: T?): T? =
            listOf(active, attached).firstOrNull { it != null && it in flightComputers } ?: flightComputers.firstOrNull()

        /** The sync state while [settingsHold] holds (iOS `heldText`). */
        public const val HELD_TEXT: String = "Settings not sent: the firmware update has not finished. " +
            "Finish it in Settings > Firmware."

        /** The sync state while the boards can't be saved ([RocketProfileStore.boardsUnsaved]). */
        public const val UNSAVED_TEXT: String = "Settings not sent: the last change could not be saved on this phone. " +
            "Check its free storage."

        /** The sync state while a person has yet to say which pyro settings stay ([SyncState.AsksPyro]). */
        public const val ASKS_PYRO_TEXT: String = "Pyro settings not sent: this board has other pyro settings than " +
            "its rocket. Choose which to keep."

        public fun writeFailedText(groups: Collection<ConfigGroup>): String =
            "The board did not take: ${ConfigGroups.labels(groups)}. They are sent again at the next connect, " +
                "or with Send All Settings to Board."

        /** The line for [unreportedGroups]. */
        public fun unreportedText(names: List<String>): String =
            "This board doesn't report them: ${names.joinToString()}"

        /**
         * How long the board is heard able to take settings before a flight
         * computer that has not answered, or not reported an ascent channel's
         * limits, is taken for one that never does.
         */
        public const val ANSWER_WAIT_MS: Long = 3_000

        /** The out computer hands the flight computer about one command a second; a little more, to be sure of each. */
        public const val TAKE_MS: Long = 1_250

        /** The flight computer's pyro report is asked for as often as it repeats it itself. */
        public const val ASK_AGAIN_MS: Long = 5_000

        /**
         * How long the flight computer goes on reporting other pyro settings
         * than it has had time to take before they are written again.  They may
         * only be late: the out computer has room for 18 commands, and hands
         * them on in less time than this.
         */
        public const val LATE_MS: Long = 30_000

        /** The most that counts between two telemetry frames: a longer silence is no time the board was heard. */
        private const val LONGEST_GAP_MS: Long = 1_250

        /** Far more than a run ever takes to settle. */
        private const val MAX_PASSES = 12

        /** The groups the flight computer never reports itself: the readback has the out computer's copy. */
        private val OUT_COMPUTER_ONLY = setOf(
            ConfigGroup.SERVO, ConfigGroup.PID, ConfigGroup.ROLL_CONTROL, ConfigGroup.IMU_RATE, ConfigGroup.GNSS_LOG,
        )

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
    }
}
