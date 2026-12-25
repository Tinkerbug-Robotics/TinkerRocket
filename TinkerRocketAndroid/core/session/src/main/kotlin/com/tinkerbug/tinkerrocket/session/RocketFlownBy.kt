package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TELEMETRY_STALE_THRESHOLD_MS
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import java.util.UUID

// Which board a connected link speaks for, in which rocket, and what the
// pre-flight checklist may read through it (iOS Models/PreflightLink.swift).
//
// Each board in a rocket has a checklist, and the auto steps tick and un-tick
// its run from live telemetry.  So the first question on every screen is whose
// telemetry this is.  It is NOT "the active rocket's": that is the rocket of
// the board whose settings are synced, and the link in hand may be another
// board of it, another rocket's, a board in no rocket, one of the boards a
// base station hears, or the Virtual Rocket.  Read as the active rocket's,
// each of those would tick, un-tick or freeze a list that is not theirs.
//
// `boardId` in here is the board ID a base station hears a board under, the
// one it follows or any other; on a board's own link it says nothing.

/** The board a link's telemetry speaks for right now, and its rocket. */
public data class FlownRocket(
    val rocketId: UUID,
    /**
     * The board heard on the link: the connected board itself, or one that a
     * base station hears.
     */
    val unitId: String,
    /** The rocket's settings, which every board in it is sent. */
    val settings: RocketProfile,
) {
    /** The checklist it ticks. */
    public val list: ChecklistId get() = ChecklistId(rocketId, unitId)
}

/**
 * The rocket a link with these facts speaks for, or null when it speaks for
 * none the app can name:
 *
 * - the Virtual Rocket, whose scripted flights are nobody's;
 * - a link whose identity is not read yet (unit id empty: role and network
 *   are not final either);
 * - a board that is in no rocket;
 * - a base station that has not heard [boardId] on this connection, or hears a
 *   board there that My Devices does not have (the hardware ID the base station
 *   relays is none of its boards') or cannot tell from another: two boards on
 *   the board ID, and neither the relayed hardware ID nor, where none is sent,
 *   the relayed name picks one;
 * - a board ID that two boards in range seem to share ([shared]): the base
 *   station folds both into one, so a frame may be the other board's or a
 *   blend.  The pyro commands refuse on the same flag.
 *
 * The board's record is the only authority, on both kinds of link
 * ([RocketProfileStore.rocketOfBoard]): the rocket it was last in does not
 * count.  A pure read of the stores: call it from anywhere.
 */
public fun flownRocket(
    identity: DeviceIdentity,
    boardId: Int?,
    remotes: List<RelayedRocket>,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    shared: Boolean = false,
    isVirtual: Boolean = false,
): FlownRocket? {
    if (shared && identity.deviceType == BleDeviceType.BASE_STATION) return null
    return rocketNamed(identity, boardId, remotes, profiles, knownDevices, false, isVirtual)
}

/**
 * The board and rocket a link with these facts names, whether or not its
 * frames may be read for that board now.  The dashboard's line shows and opens
 * this board's checklist, so while its auto steps are paused the list is still
 * there to tick by hand, and to say why ([checklistPause]).  Nothing is read
 * or recorded through it: that goes by [flownRocket].
 *
 * It is [flownRocket] without the shared-ID guard: on a shared board ID it is
 * the one board in My Devices on that ID, and none with two or more on it, or
 * the line would flip between two boards' checklists
 * ([KnownDeviceStore.rocket]).
 */
public fun rocketNamed(
    identity: DeviceIdentity,
    boardId: Int?,
    remotes: List<RelayedRocket>,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    shared: Boolean = false,
    isVirtual: Boolean = false,
): FlownRocket? {
    if (isVirtual || identity.unitId.isEmpty()) return null
    val board = when (identity.deviceType) {
        BleDeviceType.BASE_STATION -> {
            val rid = boardId ?: return null
            val remote = remotes.firstOrNull { it.rocketId == rid } ?: return null
            val records = knownDevices?.devices?.value ?: return null
            KnownDeviceStore.heardBoard(records, identity.networkId, rid, remote, shared)?.unitID
                ?: return null
        }
        BleDeviceType.UNKNOWN -> return null
        else -> identity.unitId
    }
    if (board.isEmpty()) return null
    val rocket = profiles.rocketOfBoard(board) ?: return null
    return FlownRocket(rocket.id, board, profiles.settingsOf(rocket.id) ?: return null)
}

/**
 * Why a base station with these facts is not read for the auto steps of [list]
 * although it hears its board's ID, or null ([boardsNotRead]).  Without this
 * line the rows say "Not connected" beside a base station that is plainly
 * connected and hears the board.  On a shared ID it goes by the boards on the
 * ID, never by the relayed name or hardware ID, so it does not come and go as
 * two boards on one ID take turns naming it.  Ask only when no link speaks for
 * the board.
 */
public fun checklistPause(
    list: ChecklistId,
    identity: DeviceIdentity,
    boardId: Int?,
    remotes: List<RelayedRocket>,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    shared: Boolean = false,
    isVirtual: Boolean = false,
): String? {
    val unitId = list.unitId ?: return null
    if (profiles.rocketOfBoard(unitId)?.id != list.rocketId) return null
    val unread = boardsNotRead(identity, boardId, remotes, knownDevices, shared, isVirtual) ?: return null
    return unread.why.takeIf { unread.boards.any { it.unitID == unitId } }
}

/**
 * For the dashboard's line of a board that a base station hears and that names
 * no checklist ([rocketNamed]): the sentence to show there when the reason is
 * two or more boards it cannot choose between, one of them with a checklist
 * ([hasChecklist]).  The checklist cannot be opened from there then (which
 * board's?), so this is where the person learns why the line is missing.  With
 * no checklist on any of them no line is missing, and the slot stays empty, as
 * it does for a named board without one.
 *
 * On a shared board ID it is a sentence of its own about the missing line
 * ([PreflightChecklist.sharedNumberNoLine]): "auto steps are paused" would be
 * said of lists that may have no auto step, or that are flown already.
 *
 * One board is enough when the base station hears a board My Devices does not
 * have: the line is missing then too, and nothing else on the screen says that
 * the board heard is not this phone's.
 */
public fun checklistCannotTell(
    identity: DeviceIdentity,
    boardId: Int?,
    remotes: List<RelayedRocket>,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    shared: Boolean = false,
    isVirtual: Boolean = false,
    hasChecklist: (ChecklistId) -> Boolean,
): String? {
    val unread = boardsNotRead(identity, boardId, remotes, knownDevices, shared, isVirtual) ?: return null
    if (unread.boards.size < 2 && !unread.foreign) return null
    val missed = unread.boards.any { board ->
        profiles.rocketOfBoard(board.unitID)?.let { hasChecklist(ChecklistId(it.id, board.unitID)) } == true
    }
    if (!missed) return null
    return if (unread.shared) PreflightChecklist.sharedNumberNoLine(unread.boardId) else unread.why
}

/** What the dashboard says of the checklist of a board on it (iOS `PreflightLine`). */
public sealed interface PreflightLine {
    /** Its progress, and a tap opens it. */
    public data class Progress(val list: ChecklistId) : PreflightLine

    /** Why it has no line ([checklistCannotTell]). */
    public data class CannotTell(val why: String) : PreflightLine
}

/**
 * The line for a board on a link with these facts, or null: it names no board
 * in a rocket, or no board of that rocket has a checklist.  Where one has, a
 * board without steps says so: a second board in the rocket gets no list by
 * itself.  [lists]: every list there is; [hasSteps]: whether there is anything
 * to do on one (headings alone are no checklist).
 */
public fun checklistLine(
    identity: DeviceIdentity,
    boardId: Int?,
    remotes: List<RelayedRocket>,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    shared: Boolean = false,
    isVirtual: Boolean = false,
    lists: Collection<ChecklistId>,
    hasSteps: (ChecklistId) -> Boolean,
): PreflightLine? {
    val list = rocketNamed(identity, boardId, remotes, profiles, knownDevices, shared, isVirtual)?.list
    if (list != null) {
        val hasLine = hasSteps(list) || lists.any { it.rocketId == list.rocketId && hasSteps(it) }
        return if (hasLine) PreflightLine.Progress(list) else null
    }
    return checklistCannotTell(identity, boardId, remotes, profiles, knownDevices, shared, isVirtual, hasSteps)
        ?.let(PreflightLine::CannotTell)
}

/** Boards a base station hears the board ID of and reads none of, and why. */
private class Unread(
    val boardId: Int,
    val shared: Boolean,
    val boards: List<KnownDevice>,
    val why: String,
    /** The base station names a board My Devices does not have. */
    val foreign: Boolean = false,
)

/**
 * The boards in My Devices on a board ID that a base station has heard, when
 * it reads none of them, with the sentence that says why:
 *
 * - the ID looks shared by two boards in range: every board on it;
 * - the base station says which board it hears (the hardware ID it relays) and
 *   My Devices has no such board ([Unread.foreign]): every board on the ID;
 * - two or more boards are on it and nothing picks one: the base station
 *   relays hardware IDs and cannot say which right now, or it relays none and
 *   the relayed name picks none (no name heard yet on this connection, since
 *   the roster starts empty and a full frame can leave the name out, or a
 *   name that none or several of them have).
 */
private fun boardsNotRead(
    identity: DeviceIdentity,
    boardId: Int?,
    remotes: List<RelayedRocket>,
    knownDevices: KnownDeviceStore?,
    shared: Boolean,
    isVirtual: Boolean,
): Unread? {
    if (isVirtual || identity.unitId.isEmpty()) return null
    if (identity.deviceType != BleDeviceType.BASE_STATION) return null
    val rid = boardId ?: return null
    val remote = remotes.firstOrNull { it.rocketId == rid } ?: return null
    val records = knownDevices?.devices?.value ?: return null
    val boards = KnownDeviceStore.boardsIn(records, identity.networkId, rid)
    if (shared) {
        return if (boards.isEmpty()) {
            null
        } else {
            Unread(rid, true, boards, PreflightChecklist.pausedSharedNumber(rid))
        }
    }
    if (KnownDeviceStore.heardBoard(records, identity.networkId, rid, remote, shared = false) != null) return null
    if (boards.isEmpty()) return null
    val relayedId = remote.relayedUnitId
    if (!relayedId.isNullOrEmpty()) {
        return Unread(rid, false, boards, PreflightChecklist.boardNotInMyDevices(rid), foreign = true)
    }
    // "Hasn't said yet": a base station that relays hardware IDs and has none
    // for the board ID now, or one that sends none and has relayed no name.
    val notSaidYet = relayedId != null || remote.unitName.isEmpty()
    return Unread(
        rid, false, boards,
        if (notSaidYet) PreflightChecklist.nameNotHeard(rid) else PreflightChecklist.pausedTwoBoards(rid),
    )
}

/** The frame a session holds before it has heard one. */
private val NO_FRAME = TelemetryData()

/**
 * [flownRocket] for a session as it stands now.  [boardId] left out: the board
 * that a base station follows.
 */
public fun rocketFlownBy(
    session: DeviceSession,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    isVirtual: Boolean = false,
    boardId: Int? = session.focusRocketId.value,
): FlownRocket? = flownRocket(
    session.identity.value, boardId, session.remoteRockets.value,
    profiles, knownDevices, boardIdShared(session, boardId), isVirtual,
)

/** Whether two boards that [session] hears look like they share [boardId] now. */
public fun boardIdShared(session: DeviceSession, boardId: Int?): Boolean =
    session.isBaseStation && boardId != null && session.isDuplicateIdSuspected(boardId)

/**
 * The frame the checklist's auto steps may judge, from what a board's own link
 * holds: its last frame with the status brought up to date, and whether it is
 * the board's at all.
 *
 * A link that has gone quiet (a file download holds telemetry back) still holds
 * a last frame marked live; past the stale window it is not the board's word
 * now.
 */
public fun preflightFrame(
    telemetry: TelemetryData,
    hasReceivedTelemetry: Boolean,
    telemetryAgeMs: Long?,
): Pair<TelemetryData, Boolean> {
    // A session sets "telemetry received" a moment before it publishes the
    // first frame, and a screen collects the two apart.  The frame every
    // session starts with is no rocket's: read as heard it is live, in no
    // flight state, with every flag clear.
    if (telemetry == NO_FRAME) return telemetry to false
    val quiet = telemetryAgeMs == null || telemetryAgeMs > TELEMETRY_STALE_THRESHOLD_MS
    val frame = if (quiet && telemetry.dataStatus == TelemetryData.DataStatus.LIVE) {
        telemetry.copy(dataStatus = TelemetryData.DataStatus.STALE)
    } else {
        telemetry
    }
    return frame to hasReceivedTelemetry
}

/**
 * The same of a board that a base station hears, followed or not: what was
 * heard of that board.  The base station's own telemetry is only the followed
 * one's.  "Live" in the last frame can outlast the board's signal (#390).
 */
public fun preflightFrame(remote: RelayedRocket?, nowMs: Long): Pair<TelemetryData, Boolean> {
    if (remote == null) return NO_FRAME to false
    return remote.telemetry.copy(dataStatus = remote.effectiveDataStatus(nowMs)) to true
}

/** The same of [boardId] on [session] now. */
public fun preflightFrame(session: DeviceSession, boardId: Int?): Pair<TelemetryData, Boolean> =
    preflightFrame(session.remoteRockets.value.firstOrNull { it.rocketId == boardId }, session.nowMs())
