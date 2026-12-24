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
 *   connection (its last frame is then empty or the last rocket's), or a
 *   rocket number more than one board in My Devices is on.  The name a base
 *   station relays cannot pick between them here: it is the last one it
 *   heard for that number, and for the first seconds after one board is
 *   switched off and the other on it is still the first's;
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
            if (remotes.none { it.rocketId == rid }) return null
            knownDevices?.rocket(identity.networkId, rid)?.unitID ?: return null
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
 * Why a base station with these facts is not read for [rocketId]'s auto
 * steps although it hears that rocket's number, or null: the number is one
 * two rockets in range seem to share, or one two boards in My Devices are on.
 * Without this line the rows say "Not connected" beside a base station that
 * is plainly connected and following the rocket.  Ask only when no link
 * speaks for the rocket.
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
    if (isVirtual || identity.unitId.isEmpty()) return null
    if (identity.deviceType != BleDeviceType.BASE_STATION) return null
    val rid = focusRocketId ?: return null
    if (remotes.none { it.rocketId == rid }) return null
    val onNumber = knownDevices?.devices?.value.orEmpty().filter {
        it.deviceType != BleDeviceType.BASE_STATION &&
            it.networkID == identity.networkId && it.rocketID == rid
    }
    val boards = profiles.rocketOfBoardMap.value
    if (onNumber.none { boards[it.unitID] == rocketId }) return null
    return when {
        onNumber.size > 1 -> PreflightChecklist.pausedTwoBoards(rid)
        focusShared -> PreflightChecklist.pausedSharedNumber(rid)
        else -> null
    }
}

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
