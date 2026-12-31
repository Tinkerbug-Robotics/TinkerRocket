package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.OwnerBroadcast
import com.tinkerbug.tinkerrocket.protocol.OwnerHello
import com.tinkerbug.tinkerrocket.protocol.OwnerKey
import com.tinkerbug.tinkerrocket.protocol.hexToBytes
import com.tinkerbug.tinkerrocket.protocol.toHex
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.async
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.catch
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

/** A board that wants a code this phone does not have. */
public data class OwnerCodeRequest(
    val deviceId: String,
    val name: String,
    /** null: not known. */
    val isBaseStation: Boolean?,
    /** The scan label of its code, when its broadcast was seen. */
    val label: String?,
    /** The code on this phone was tried, and did not open it. */
    val changed: Boolean = false,
)

/** What a tap about owner codes opens, over whatever is on screen. */
public enum class OwnerNotice { NEW_CODE, NOT_SAVED }

/**
 * What there is to say or ask about them that nobody tapped for: a line on the
 * page, never over it (user, 2026-12-30).
 */
public sealed interface OwnerLine {
    public data object AskToProtect : OwnerLine

    /** The app made the code, for the user's first board. */
    public data object NewCode : OwnerLine
    public data object NotSaved : OwnerLine
    public data class Damaged(val board: String, val givenAgain: Boolean) : OwnerLine
}

/**
 * The owner of the board on one connection, for [FleetOwner]: every session has
 * its own, as every connection has a new one.
 */
public class OwnerLink {
    /** What the board said of it last; null with firmware from before owner codes. */
    public var hello: OwnerHello? = null
        internal set

    /** The code this phone proved on this connection, or the board was given. */
    internal var entry: OwnerEntry? = null

    /** Sent to the board, which has not answered yet. */
    internal var given: OwnerEntry? = null
    internal var changePending = false

    /** What was done or asked on this connection: each once. */
    internal val asked = mutableSetOf<OwnerRules.Step>()
    internal var saidDamaged = false
    internal var wasJustSetUp = false

    /**
     * Whether the board answers this phone.  False from a hello that wants a
     * proof until one that says the phone is in.
     */
    public val isLetIn: Boolean get() = hello?.let { !it.hasOwner || it.isOpen } ?: true
}

/** What a session tells of its board's owner.  [FleetOwner] acts on it. */
public interface OwnerEvents {
    /** The board has an owner, and does not answer this phone yet. */
    public fun boardWantsCode(session: DeviceSession, hello: OwnerHello)

    /** The board answers this phone. */
    public fun boardLetIn(session: DeviceSession, hello: OwnerHello)

    /** The next thing to do about the owner of a board that lets this phone in. */
    public fun takeOwnerStep(session: DeviceSession)
}

/**
 * The owner code on the app's connections (docs/plans/2157-owner-code.md).  A
 * board with an owner says so first and takes nothing but a proof (or, just
 * after its battery was reconnected, a new owner) until it knows this phone has
 * the code.  A board without one, or with older firmware, connects as it always
 * did.  iOS twin: BLEFleetOwner.swift.
 *
 * Everything runs on [scope], the fleet's; what the screens call starts there.
 */
public class FleetOwner(
    private val scope: CoroutineScope,
    public val owners: OwnerCodeStore,
    private val knownDevices: KnownDeviceStore,
    private val scanner: BleScanner,
    private val fleet: () -> FleetManager<DeviceSession>,
    /** Where a key is made of a code: it takes a moment. */
    private val keys: CoroutineDispatcher = Dispatchers.Default,
) : OwnerEvents {
    private val _codeRequest = MutableStateFlow<OwnerCodeRequest?>(null)

    /** The board whose code is being entered. */
    public val codeRequest: StateFlow<OwnerCodeRequest?> = _codeRequest.asStateFlow()

    private val _codeNeeded = MutableStateFlow<OwnerCodeRequest?>(null)

    /** A board that turned this phone away: said on the page, which has the way to enter the code. */
    public val codeNeeded: StateFlow<OwnerCodeRequest?> = _codeNeeded.asStateFlow()

    private val _notice = MutableStateFlow<OwnerNotice?>(null)
    public val notice: StateFlow<OwnerNotice?> = _notice.asStateFlow()

    private val _line = MutableStateFlow<OwnerLine?>(null)
    public val line: StateFlow<OwnerLine?> = _line.asStateFlow()

    /** How "Make It Mine" goes for one board. */
    public data class TakeBack(val deviceId: String, val state: State) {
        /** TOO_LATE: it was connected after its two minutes were over. */
        public enum class State { CONNECTING, TOO_LATE, DONE }
    }

    private val _takeBack = MutableStateFlow<TakeBack?>(null)
    public val takeBack: StateFlow<TakeBack?> = _takeBack.asStateFlow()

    private val _watched = MutableStateFlow<OwnerBroadcast?>(null)

    /** What the board of [watch] broadcasts. */
    public val watched: StateFlow<OwnerBroadcast?> = _watched.asStateFlow()
    private var watching: Job? = null

    /** Proofs in a row that a link ended on. */
    private val wrongCodes = mutableMapOf<String, Int>()

    /** A board that needs a code was tapped, or the line that says so. */
    public fun ask(request: OwnerCodeRequest) {
        noLongerNeeded(request.deviceId)
        _codeRequest.value = request
    }

    /** "Not Now". */
    public fun closeCodeNeeded() {
        _codeNeeded.value = null
    }

    private fun noLongerNeeded(deviceId: String) {
        if (_codeNeeded.value?.deviceId == deviceId) _codeNeeded.value = null
    }

    public fun closeRequest() {
        _codeRequest.value = null
    }

    /** A day may be over since the codes were read. */
    public fun reload(): Job = scope.launch { owners.reload() }

    public fun closeNotice() {
        _notice.value = null
    }

    public fun closeLine() {
        _line.value = null
    }

    /** The line that says the app made a code was tapped. */
    public fun showNewCode() {
        _line.value = null
        _notice.value = OwnerNotice.NEW_CODE
    }

    /** Any sighting, in every scan. */
    public fun onSighting(deviceId: String, broadcast: OwnerBroadcast?) {
        if (broadcast != null) owners.noteLink(deviceId, broadcast.label.takeIf { broadcast.hasOwner })
    }

    // ── Getting in ───────────────────────────────────────────────────────

    private fun isTakingBack(deviceId: String): Boolean =
        _takeBack.value == TakeBack(deviceId, TakeBack.State.CONNECTING)

    override fun boardWantsCode(session: DeviceSession, hello: OwnerHello) {
        val id = session.deviceId
        if (isTakingBack(id)) {
            if (hello.takeBackSeconds == 0) {
                _takeBack.value = TakeBack(id, TakeBack.State.TOO_LATE)
                watch(id)
                return fleet().disconnect(id)
            }
            val isNew = owners.own == null
            val own = owners.protect()
            if (own == null) {
                _takeBack.value = null
                _notice.value = OwnerNotice.NOT_SAVED
                return fleet().disconnect(id)
            }
            if (isNew) _notice.value = OwnerNotice.NEW_CODE
            return give(session, own)
        }
        // Its broadcast says whose code it has.  Not seen, or without an owner
        // when it was: the user's own is the likely one.
        val label = owners.labelOfLink(id).orEmpty()
        val entry = if (label.isEmpty()) owners.own else owners.entry(label)
        if (entry != null) {
            session.owner.entry = entry
            session.sendCommandFrame(Commands.ownerProof(entry.key.proof(hello.nonce.hexToBytes())))
        } else {
            askForCode(session, changed = false)
            fleet().disconnect(id)
        }
    }

    override fun boardLetIn(session: DeviceSession, hello: OwnerHello) {
        val id = session.deviceId
        wrongCodes.remove(id)
        noLongerNeeded(id)
        if (isTakingBack(id)) {
            _takeBack.value = TakeBack(id, TakeBack.State.DONE)
            closeRequest()
        }
        if (!hello.hasOwner) owners.noteLink(id, null) else session.owner.entry?.let { owners.noteLink(id, it.label) }
        takeOwnerStep(session)
    }

    /**
     * The link of a board that had been sent a proof ended before it let the
     * phone in: true when that says the code is wrong.  A weak link can end it,
     * too, and a base station must be looked for again in flight, so a code that
     * is the board's by its broadcast is wrong only the second time.
     */
    public fun proofFailed(session: DeviceSession): Boolean {
        val id = session.deviceId
        if (isTakingBack(id)) {
            takeBackEnded(id)
            return true
        }
        val entry = session.owner.entry
        if (session.owner.isLetIn || entry == null) return false
        val times = (wrongCodes[id] ?: 0) + 1
        wrongCodes[id] = times
        if (owners.labelOfLink(id) == entry.label && times < 2) return false
        wrongCodes.remove(id)
        askForCode(session, changed = true)
        return true
    }

    private fun askForCode(session: DeviceSession, changed: Boolean) {
        _codeNeeded.value = OwnerCodeRequest(
            session.deviceId, session.connectedDeviceName,
            isBaseStation = session.isBaseStation.takeIf { session.identity.value.deviceType != BleDeviceType.UNKNOWN },
            // The one the code failed on is no help to check the next.
            label = owners.labelOfLink(session.deviceId)?.takeIf { it.isNotEmpty() && !changed },
            changed = changed,
        )
    }

    // ── The owner of a board that lets this phone in ─────────────────────

    private fun give(session: DeviceSession, entry: OwnerEntry) {
        session.owner.given = entry
        change(session, Commands.setOwner(entry.key))
    }

    private fun change(session: DeviceSession, frame: ByteArray) {
        session.owner.changePending = true
        session.sendCommandFrame(frame)
    }

    /**
     * One thing at a time.  Asked again at each hello, at the board's identity,
     * and when the user's codes change.
     */
    override fun takeOwnerStep(session: DeviceSession) {
        val link = session.owner
        val unitId = session.identity.value.unitId
        if (!session.isConnected.value || !link.isLetIn || unitId.isEmpty()) return
        val hello = link.hello ?: return owners.note(BoardOwner(BoardOwner.State.OLD_FIRMWARE), unitId)
        val last = owners.boards.value[unitId]
        owners.note(
            BoardOwner(
                if (hello.hasOwner) BoardOwner.State.CODE else BoardOwner.State.NO_OWNER,
                label = link.entry?.label, mark = last?.mark.takeIf { hello.hasOtherMark },
            ),
            unitId,
        )
        if (hello.wasDamaged && !link.saidDamaged) {
            link.saidDamaged = true
            _line.value = OwnerLine.Damaged(
                knownDevices.device(unitId)?.listName.orEmpty().ifEmpty { session.displayName },
                givenAgain = owners.mode.value == OwnerMode.ON,
            )
        }
        // The board refuses a change in flight.
        if (link.changePending || isInFlight(session)) return

        val step = OwnerRules.next(situation(session, hello, last?.mark))
        if (step == OwnerRules.Step.Nothing || !link.asked.add(step)) return
        when (step) {
            OwnerRules.Step.Nothing -> Unit
            OwnerRules.Step.MakeCode -> {
                val made = owners.makeOwn()
                _line.value = if (made == null) OwnerLine.NotSaved else OwnerLine.NewCode
                if (made != null) give(session, made)
            }
            OwnerRules.Step.AskToProtect -> askToProtect()
            OwnerRules.Step.GiveCode -> {
                val own = owners.own
                if (own != null) {
                    give(session, own)
                } else {
                    // The code is gone from this phone: ask, as at the start.
                    owners.setMode(OwnerMode.UNDECIDED)
                    askToProtect()
                }
            }
            OwnerRules.Step.RemoveOwner -> change(session, Commands.removeOwner())
            is OwnerRules.Step.SetMark -> {
                owners.note(BoardOwner(BoardOwner.State.CODE, link.entry?.label, step.mark), unitId)
                change(session, Commands.setRadioMark(step.mark.hexToBytes()))
            }
        }
    }

    private fun askToProtect() {
        if (_line.value == null) _line.value = OwnerLine.AskToProtect
    }

    private fun situation(session: DeviceSession, hello: OwnerHello, lastMark: String?): OwnerRules.Situation {
        val identity = session.identity.value
        val others = knownDevices.devices.value.filter { it.unitID != identity.unitId }
        val bases = others.filter {
            it.deviceType == BleDeviceType.BASE_STATION && it.effectiveNetworkID == identity.networkId
        }
        val entry = session.owner.entry
        return OwnerRules.Situation(
            mode = owners.mode.value, hasOwner = hello.hasOwner, access = owners.access(entry),
            isSetUp = knownDevices.isProvisioned(identity.unitId), justSetUp = session.owner.wasJustSetUp,
            hasOtherBoards = others.any { it.provisioned },
            isRocket = identity.deviceType == BleDeviceType.ROCKET, hasOtherMark = hello.hasOtherMark,
            wantedMark = if (identity.networkId == 0) null else OwnerRules.wantedMark(bases.map { owners.base(it.unitID) }),
            ownMark = entry?.key?.radioMark?.toHex(), lastMark = lastMark,
        )
    }

    private fun isInFlight(session: DeviceSession): Boolean =
        session.telemetry.value.state == "INFLIGHT" ||
            session.remoteRockets.value.any { it.telemetry.state == "INFLIGHT" }

    /**
     * The user's codes, or what they are for, changed: every connected board
     * gets what it is due now, the others when they connect.
     */
    private fun codesChanged() {
        for (device in fleet().devices.value.values) {
            device.session.owner.asked.clear()
            takeOwnerStep(device.session)
        }
    }

    // ── What the user does ───────────────────────────────────────────────

    /** "Protect" was tapped.  The code is shown when it is new. */
    public fun protectBoards(): Job = scope.launch {
        if (_line.value == OwnerLine.AskToProtect) closeLine()
        val isNew = owners.own == null
        if (owners.protect() == null) {
            _notice.value = OwnerNotice.NOT_SAVED
        } else {
            _notice.value = OwnerNotice.NEW_CODE.takeIf { isNew }
            codesChanged()
        }
    }

    public fun doNotProtectBoards(): Job = scope.launch {
        closeLine()
        owners.setMode(OwnerMode.OFF)
    }

    public fun makeNewCode(): Job = scope.launch {
        if (owners.makeOwn() == null) _notice.value = OwnerNotice.NOT_SAVED else codesChanged()
    }

    public fun removeOwner(): Job = scope.launch {
        if (_line.value == OwnerLine.NewCode) closeLine()
        owners.setMode(OwnerMode.OFF)
        codesChanged()
    }

    /**
     * The code goes from this phone and stays on the boards.  One that is
     * connected stays connected, and is a board of somebody else's from here on:
     * it is not to be given a code of this phone's.
     */
    public fun forgetCode(): Job = scope.launch {
        for (device in fleet().devices.value.values) {
            if (device.session.owner.entry?.isOwn == true) device.session.owner.entry = null
        }
        if (_line.value == OwnerLine.NewCode) closeLine()
        owners.forgetOwn()
    }

    public fun removeGiven(entry: OwnerEntry): Job = scope.launch { owners.remove(entry) }

    /** The setup dialog is done with it. */
    public fun boardWasSetUp(session: DeviceSession): Job = scope.launch {
        session.owner.wasJustSetUp = true
        takeOwnerStep(session)
    }

    /**
     * What one board broadcasts, for as long as it is asked: whether it can be
     * taken back changes while the page is up.
     */
    public fun watch(deviceId: String): Job = scope.launch {
        watching?.cancel()
        _watched.value = null
        watching = scope.launch {
            scanner.advertisements().catch { }.collect { seen ->
                if (seen.deviceId == deviceId) {
                    onSighting(deviceId, seen.owner)
                    _watched.value = seen.owner
                }
            }
        }
    }

    public fun stopWatching(): Job = scope.launch {
        watching?.cancel()
        watching = null
        _watched.value = null
    }

    /**
     * Keeps the code and connects to the board it was entered for.  What is
     * wrong with it, or null.
     */
    public suspend fun enterCode(
        code: String, use: OwnerCodeUse, from: String?, request: OwnerCodeRequest?,
    ): String? = scope.async {
        val key = withContext(keys) { OwnerKey.of(code) }
        if (request != null) {
            val seen = _watched.value
            val board = if (seen != null) seen.label.takeIf { seen.hasOwner } else request.label
            if (board != null && board != key.scanLabel) return@async OwnerCopy.WRONG_CODE
        }
        if (owners.add(code, use, from, key) == null) return@async OwnerCopy.NOT_SAVED
        if (request != null) {
            owners.noteLink(request.deviceId, key.scanLabel)
            stopWatching().join()
            closeRequest()
            fleet().connect(request.deviceId, request.name)
        }
        null
    }.await()

    /** Asks a board that has just been reconnected to its battery for "Make It Mine". */
    public fun takeBack(request: OwnerCodeRequest): Job = scope.launch {
        val id = request.deviceId
        _takeBack.value = TakeBack(id, TakeBack.State.CONNECTING)
        stopWatching().join()
        fleet().connect(id, request.name).join()
        if (isTakingBack(id) && id !in fleet().devices.value) takeBackEnded(id)
    }

    /**
     * There was no connection for it, or it ended before the board had its new
     * owner.  Nothing takes the board at a later one: "Make It Mine" is tapped
     * again.
     */
    private fun takeBackEnded(deviceId: String) {
        _takeBack.value = null
        watch(deviceId)
    }

    /** The page for it is opened, or left. */
    public fun resetTakeBack(): Job = scope.launch { _takeBack.value = null }
}
