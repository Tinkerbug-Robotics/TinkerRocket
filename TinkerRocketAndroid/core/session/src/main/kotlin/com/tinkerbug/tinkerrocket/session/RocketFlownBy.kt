package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TELEMETRY_STALE_THRESHOLD_MS
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import java.util.UUID

// Which rocket a connected link speaks for, and what the pre-flight
// checklist may read through it (iOS Models/PreflightLink.swift).
//
// A checklist's run is kept per rocket, and the auto steps tick and un-tick
// it from live telemetry.  So the first question on every screen is whose
// telemetry this is.  It is NOT "the active rocket's": that is the rocket of
// the board whose settings are synced, and the link in hand may be another
// rocket's board, a board in no rocket, a base station following some other
// rocket, or the Virtual Rocket.  Read as the active rocket's, each of those
// would tick, un-tick or freeze a list that is not theirs.

/** The rocket a link's telemetry speaks for right now. */
public data class FlownRocket(
    /** The rocket, as its checklist is keyed. */
    val rocketId: UUID,
    /**
     * The board heard on the link: the connected board itself, or the one a
     * base station is following.
     */
    val unitId: String,
    /** The rocket's settings, which every board in it is sent. */
    val settings: RocketProfile,
)

/**
 * The rocket a link with these facts speaks for, or null when it speaks for
 * none the app can name:
 *
 * - the Virtual Rocket, whose scripted flights are nobody's;
 * - a link whose identity is not read yet (unit id empty: role and network
 *   are not final either);
 * - a board that is in no rocket;
 * - a base station following nothing, or a board it has not heard on this
 *   connection (its last frame is then empty or the last board's), or one
 *   My Devices does not have (the hardware ID the base station relays is none
 *   of its boards') or cannot tell from another: two boards on the board ID,
 *   and neither the relayed hardware ID nor, where none is sent, the relayed
 *   name picks one;
 * - a base station following a board ID that two boards in range seem to
 *   share ([focusShared]): it folds both into one, so a frame may be the
 *   other board's or a blend.  The pyro commands refuse on the same flag.
 *
 * The board's record is the only authority, on both kinds of link
 * ([RocketProfileStore.rocketOfBoard]): the rocket it was last in does not
 * count.  A pure read of the stores: call it from anywhere.
 */
public fun flownRocket(
    identity: DeviceIdentity,
    focusRocketId: Int?,
    remotes: List<RelayedRocket>,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    focusShared: Boolean = false,
    isVirtual: Boolean = false,
): FlownRocket? {
    if (focusShared && identity.deviceType == BleDeviceType.BASE_STATION) return null
    return rocketNamed(identity, focusRocketId, remotes, profiles, knownDevices, false, isVirtual)
}

/**
 * The rocket a link with these facts names, whether or not its frames may be
 * read for that rocket now.  The dashboard's line shows and opens this
 * rocket's checklist, so while its auto steps are paused the list is still
 * there to tick by hand, and to say why ([checklistPause]).  Nothing is read
 * or recorded through it: that goes by [flownRocket].
 *
 * It is [flownRocket] without the shared-ID guard: on a shared board ID it is
 * the rocket of the one board in My Devices on that ID, and none with two or
 * more on it, or the line would flip between two rockets' checklists
 * ([KnownDeviceStore.rocket]).
 */
public fun rocketNamed(
    identity: DeviceIdentity,
    focusRocketId: Int?,
    remotes: List<RelayedRocket>,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    focusShared: Boolean = false,
    isVirtual: Boolean = false,
): FlownRocket? {
    if (isVirtual || identity.unitId.isEmpty()) return null
    val board = when (identity.deviceType) {
        BleDeviceType.BASE_STATION -> {
            val rid = focusRocketId ?: return null
            val remote = remotes.firstOrNull { it.rocketId == rid } ?: return null
            val records = knownDevices?.devices?.value ?: return null
            KnownDeviceStore.heardBoard(records, identity.networkId, rid, remote, focusShared)?.unitID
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
 * Why a base station with these facts is not read for [rocketId]'s auto
 * steps although it hears the board ID of a board in that rocket, or null
 * ([boardsNotRead]).  Without this line the rows say "Not connected" beside a
 * base station that is plainly connected and following the board.  On a shared
 * ID it goes by the boards on the ID, never by the relayed name or hardware
 * ID, so it does not come and go as two boards on one ID take turns naming it.
 * Ask only when no link speaks for the rocket.
 */
public fun checklistPause(
    rocketId: UUID,
    identity: DeviceIdentity,
    focusRocketId: Int?,
    remotes: List<RelayedRocket>,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    focusShared: Boolean = false,
    isVirtual: Boolean = false,
): String? {
    val unread = boardsNotRead(identity, focusRocketId, remotes, knownDevices, focusShared, isVirtual)
        ?: return null
    if (unread.boards.none { profiles.rocketOfBoard(it.unitID)?.id == rocketId }) return null
    return unread.why
}

/**
 * For the dashboard's line under a base station that names no rocket
 * ([rocketNamed]): the sentence to show there when the reason is two or more
 * boards it cannot choose between, one of them in a rocket that has a
 * checklist ([hasChecklist]).  The checklist cannot be opened from there then
 * (which rocket's?), so this is where the person learns why the line is
 * missing.  With no checklist on any of them no line is missing, and the slot
 * stays empty, as it does for a named rocket without one.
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
    focusRocketId: Int?,
    remotes: List<RelayedRocket>,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    focusShared: Boolean = false,
    isVirtual: Boolean = false,
    hasChecklist: (UUID) -> Boolean,
): String? {
    val unread = boardsNotRead(identity, focusRocketId, remotes, knownDevices, focusShared, isVirtual)
        ?: return null
    if (unread.boards.size < 2 && !unread.foreign) return null
    val missed = unread.boards.any { board ->
        profiles.rocketOfBoard(board.unitID)?.let { hasChecklist(it.id) } == true
    }
    if (!missed) return null
    return if (unread.shared) PreflightChecklist.sharedNumberNoLine(unread.boardId) else unread.why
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
 * The boards in My Devices on the board ID a base station follows and has
 * heard, when it reads none of them, with the sentence that says why:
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
    focusRocketId: Int?,
    remotes: List<RelayedRocket>,
    knownDevices: KnownDeviceStore?,
    focusShared: Boolean,
    isVirtual: Boolean,
): Unread? {
    if (isVirtual || identity.unitId.isEmpty()) return null
    if (identity.deviceType != BleDeviceType.BASE_STATION) return null
    val rid = focusRocketId ?: return null
    val remote = remotes.firstOrNull { it.rocketId == rid } ?: return null
    val records = knownDevices?.devices?.value ?: return null
    val boards = KnownDeviceStore.boardsIn(records, identity.networkId, rid)
    if (focusShared) {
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

/** [flownRocket] for a session as it stands now. */
public fun rocketFlownBy(
    session: DeviceSession,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    isVirtual: Boolean = false,
): FlownRocket? = flownRocket(
    session.identity.value, session.focusRocketId.value, session.remoteRockets.value,
    profiles, knownDevices, focusIdShared(session, session.focusRocketId.value), isVirtual,
)

/** Whether the board ID [session] follows looks shared by two boards now. */
public fun focusIdShared(session: DeviceSession, focusRocketId: Int?): Boolean =
    session.isBaseStation && focusRocketId != null && session.isDuplicateIdSuspected(focusRocketId)

/**
 * The frame the checklist's auto steps may judge, from what a link holds:
 * the link's last frame with its status brought up to date, and whether it
 * is this rocket's at all.
 *
 * A base station's last frame is the followed board's only when it names
 * that board: its own placeholder names none, and right after a change of
 * board it is still the last one's.  Its "live" can also outlast the
 * board's signal, so [effectiveStatus] (the session's own overlay) replaces
 * the frame's.  A direct link that has gone quiet (a file download holds
 * telemetry back) still holds a last frame marked live; past the stale
 * window it is not the rocket's word now.
 */
public fun preflightFrame(
    telemetry: TelemetryData,
    hasReceivedTelemetry: Boolean,
    isBaseStation: Boolean,
    focusRocketId: Int?,
    effectiveStatus: TelemetryData.DataStatus,
    telemetryAgeMs: Long?,
): Pair<TelemetryData, Boolean> {
    // A session sets "telemetry received" a moment before it publishes the
    // first frame, and a screen collects the two apart.  The frame every
    // session starts with is no rocket's: read as heard it is live, in no
    // flight state, with every flag clear.
    if (telemetry == NO_FRAME) return telemetry to false
    if (isBaseStation) {
        val heard = hasReceivedTelemetry && focusRocketId != null &&
            telemetry.sourceRocketId == focusRocketId
        return telemetry.copy(dataStatus = effectiveStatus) to heard
    }
    val quiet = telemetryAgeMs == null || telemetryAgeMs > TELEMETRY_STALE_THRESHOLD_MS
    val frame = if (quiet && telemetry.dataStatus == TelemetryData.DataStatus.LIVE) {
        telemetry.copy(dataStatus = TelemetryData.DataStatus.STALE)
    } else {
        telemetry
    }
    return frame to hasReceivedTelemetry
}
