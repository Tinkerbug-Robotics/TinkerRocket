package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TELEMETRY_STALE_THRESHOLD_MS
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import java.util.UUID

// Which rocket a connected link speaks for, and what the pre-flight
// checklist may read through it (iOS Models/PreflightLink.swift).
//
// A checklist's run is kept per rocket, and the auto steps tick and un-tick
// it from live telemetry.  So the first question on every screen is whose
// telemetry this is.  It is NOT "the active rocket's": the active rocket is
// the last board the app bound settings to, and the link in hand may be
// another rocket's board, a board in no rocket, a base station following
// some other rocket, or the Virtual Rocket.  Read as the active rocket's,
// each of those would tick, un-tick or freeze a list that is not theirs.

/** The rocket a link's telemetry speaks for right now. */
public data class FlownRocket(
    /** The rocket, as its checklist is keyed. */
    val rocketId: UUID,
    /**
     * The board heard on the link: the connected board itself, or the one a
     * base station is following.
     */
    val unitId: String,
    /** That board's settings in the rocket, when it has any yet. */
    val settings: RocketProfile?,
)

/**
 * The rocket a link with these facts speaks for, or null when it speaks for
 * none the app can name:
 *
 * - the Virtual Rocket, whose scripted flights are nobody's;
 * - a link whose identity is not read yet (unit id empty: role and network
 *   are not final either);
 * - a board that is in no rocket;
 * - a base station following nothing, or a rocket it has not heard on this
 *   connection (its last frame is then empty or the last rocket's), or one
 *   My Devices cannot tell from another: two boards on the rocket number,
 *   and the relayed name picks neither;
 * - a base station following a rocket number that two rockets in range seem
 *   to share ([focusShared]): it folds both into one, so a frame may be the
 *   other rocket's or a blend.  The pyro commands refuse on the same flag.
 *
 * The board-to-rocket map is the only authority, on both kinds of link: the
 * settings a board last flew with do not put it in a rocket.  A pure read of
 * the stores: call it from anywhere.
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
    if (isVirtual || identity.unitId.isEmpty()) return null
    val board = when (identity.deviceType) {
        BleDeviceType.BASE_STATION -> {
            if (focusShared) return null
            val rid = focusRocketId ?: return null
            val remote = remotes.firstOrNull { it.rocketId == rid } ?: return null
            knownDevices?.rocket(identity.networkId, rid, remote.unitName)?.unitID ?: return null
        }
        BleDeviceType.UNKNOWN -> return null
        else -> identity.unitId
    }
    if (board.isEmpty()) return null
    val rocketId = profiles.rocketOfBoardMap.value[board] ?: return null
    if (profiles.rockets.value.none { it.id == rocketId }) return null
    return FlownRocket(rocketId, board, profiles.settings(rocketId, board))
}

/**
 * The rocket a link with these facts names, whether or not its frames may be
 * read for that rocket now.  The dashboard's line shows and opens this
 * rocket's checklist, so while its auto steps are paused the list is still
 * there to tick by hand, and to say why ([checklistPause]).  Nothing is read
 * or recorded through it: that goes by [flownRocket].
 *
 * It is [flownRocket] without the shared-number guard, with one exception: a
 * shared number that two or more boards in My Devices are on names none.
 * Those boards are then the likely pair, the relayed name alternates between
 * them about once a second, and a line that went by it flipped between two
 * rockets' checklists.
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
    if (focusShared && focusRocketId != null && identity.deviceType == BleDeviceType.BASE_STATION) {
        val records = knownDevices?.devices?.value.orEmpty()
        if (KnownDeviceStore.boardsIn(records, identity.networkId, focusRocketId).size > 1) return null
    }
    return flownRocket(identity, focusRocketId, remotes, profiles, knownDevices, false, isVirtual)
}

/**
 * Why a base station with these facts is not read for [rocketId]'s auto
 * steps although it hears that rocket's number, or null ([boardsNotRead]).
 * Without this line the rows say "Not connected" beside a base station that
 * is plainly connected and following the rocket.  It goes by the boards on
 * the number, never by the relayed name, so it does not come and go as two
 * rockets on one number take turns naming it.  Ask only when no link speaks
 * for the rocket.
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
    val map = profiles.rocketOfBoardMap.value
    if (unread.boards.none { map[it.unitID] == rocketId }) return null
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
 * On a shared number it is a sentence of its own about the missing line
 * ([PreflightChecklist.sharedNumberNoLine]): "auto steps are paused" would be
 * said of lists that may have no auto step, or that are flown already.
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
    if (unread.boards.size < 2) return null
    val map = profiles.rocketOfBoardMap.value
    val rockets = profiles.rockets.value
    val missed = unread.boards.any { board ->
        val id = map[board.unitID]
        id != null && rockets.any { it.id == id } && hasChecklist(id)
    }
    if (!missed) return null
    return if (unread.shared) PreflightChecklist.sharedNumberNoLine(unread.rocketId) else unread.why
}

/** Boards a base station hears the number of and reads none of, and why. */
private class Unread(
    val rocketId: Int,
    val shared: Boolean,
    val boards: List<KnownDevice>,
    val why: String,
)

/**
 * The boards in My Devices on the rocket number a base station follows and
 * has heard, when it reads none of them, with the sentence that says why:
 *
 * - the number looks shared by two rockets in range: every board on it;
 * - two or more boards are on it and the relayed name picks none: no name
 *   heard yet on this connection (the roster starts empty, and a full frame
 *   can leave the name out), or a name that none or several of them have.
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
    if (boards.size < 2) return null
    if (KnownDeviceStore.rocketIn(records, identity.networkId, rid, remote.unitName) != null) return null
    return Unread(
        rid, false, boards,
        if (remote.unitName.isEmpty()) PreflightChecklist.nameNotHeard(rid)
        else PreflightChecklist.pausedTwoBoards(rid),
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

/** Whether the rocket number [session] follows looks shared by two rockets now. */
public fun focusIdShared(session: DeviceSession, focusRocketId: Int?): Boolean =
    session.isBaseStation && focusRocketId != null && session.isDuplicateIdSuspected(focusRocketId)

/**
 * The frame the checklist's auto steps may judge, from what a link holds:
 * the link's last frame with its status brought up to date, and whether it
 * is this rocket's at all.
 *
 * A base station's last frame is the followed rocket's only when it names
 * that rocket: its own placeholder names none, and right after a change of
 * rocket it is still the last one's.  Its "live" can also outlast the
 * rocket's signal, so [effectiveStatus] (the session's own overlay) replaces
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
