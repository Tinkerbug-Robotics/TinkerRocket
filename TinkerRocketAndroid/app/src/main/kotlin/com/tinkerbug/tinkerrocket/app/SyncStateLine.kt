package com.tinkerbug.tinkerrocket.app

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.remember
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.BoardText
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.Rocket
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import java.util.UUID

/**
 * The sync state of the board on [session].  Of two flight computers connected
 * directly the syncer reads and sends one; the other's state says which, by its
 * name in My Devices ([known]).
 */
@Composable
internal fun rememberSyncState(
    syncer: ActiveRocketSyncer,
    session: DeviceSession,
    known: KnownDeviceStore?,
): SyncState {
    val synced = syncer.attachedTo.collectAsState().value
    val state by syncer.syncState.collectAsState()
    val connected by session.isConnected.collectAsState()
    return when {
        synced === session -> state
        session.isBaseStation -> SyncState.Idle
        synced == null || synced.isBaseStation || !connected -> SyncState.Reading
        else -> SyncState.OtherBoard(rememberBoardName(synced, known))
    }
}

/**
 * The name of the flight computer on [session], as My Devices ([known]) shows
 * it.  Before it has said which board it is, the one its link shows.
 */
@Composable
private fun rememberBoardName(session: DeviceSession, known: KnownDeviceStore?): String = key(session) {
    val identity by session.identity.collectAsState()
    val devices = known?.devices?.collectAsState()?.value
    when {
        identity.unitId.isEmpty() -> session.displayName
        devices != null -> boardName(identity.unitId, devices)
        else -> BoardText.boardName(identity.unitName, identity.unitId)
    }
}

/**
 * The same as [rocketId]'s checklist reads it.  A board that is moved is in its
 * next rocket a moment before the syncer gets to it.  What the state says until
 * then, that it is synced or what it was not sent, is about the rocket it left
 * ([ActiveRocketSyncer.shownRocketId], read before the state).
 */
@Composable
internal fun rememberSyncState(
    syncer: ActiveRocketSyncer,
    session: DeviceSession,
    rocketId: UUID,
    known: KnownDeviceStore?,
): SyncState {
    val shownRocketId by syncer.shownRocketId.collectAsState()
    val attachedTo by syncer.attachedTo.collectAsState()
    val state = rememberSyncState(syncer, session, known)
    val isOfAnother = attachedTo === session && !session.isBaseStation && shownRocketId != rocketId
    return if (isOfAnother) SyncState.Reading else state
}

/**
 * The rocket whose settings can be shown as those of the board on [session]
 * ([ActiveRocketSyncer.matchedRocketId]).  Null until then: they may still
 * change to what the board reports.
 */
@Composable
internal fun rememberMatchedRocketId(syncer: ActiveRocketSyncer, session: DeviceSession): UUID? {
    val attachedTo by syncer.attachedTo.collectAsState()
    val rocketId by syncer.matchedRocketId.collectAsState()
    return rocketId.takeIf { attachedTo === session }
}

/** The same for the pyro channels ([ActiveRocketSyncer.matchedPyroRocketId]). */
@Composable
internal fun rememberMatchedPyroRocketId(syncer: ActiveRocketSyncer, session: DeviceSession): UUID? {
    val attachedTo by syncer.attachedTo.collectAsState()
    val rocketId by syncer.matchedPyroRocketId.collectAsState()
    return rocketId.takeIf { attachedTo === session }
}

/**
 * Whether the board on [session] takes settings now
 * ([ActiveRocketSyncer.canTakeSettings]).  False without one, and for a board
 * the syncer is not attached to.
 */
@Composable
internal fun rememberCanTakeSettings(syncer: ActiveRocketSyncer, session: DeviceSession?): Boolean {
    val attachedTo by syncer.attachedTo.collectAsState()
    val canTake by syncer.canTakeSettings.collectAsState()
    return canTake && session != null && attachedTo === session
}

/** The rocket the board [unitId] is in; null = in none. */
@Composable
internal fun rememberRocketOfBoard(store: RocketProfileStore, unitId: String): Rocket? {
    val boards by store.boards.collectAsState()
    val rockets by store.rockets.collectAsState()
    return remember(store, unitId, boards, rockets) { store.rocketOfBoard(unitId) }
}

/** The settings of the rocket the board [unitId] is in; null = in none. */
@Composable
internal fun rememberSettingsOfBoard(store: RocketProfileStore, unitId: String): RocketProfile? {
    val boards by store.boards.collectAsState()
    val profiles by store.profiles.collectAsState()
    return remember(store, unitId, boards, profiles) { store.profileBoundTo(unitId) }
}

/**
 * The sync state in words, on the dashboard's header and in Settings (iOS
 * `SyncStatusRow`).  It never recolours the state banner.
 */
@Composable
internal fun SyncStateLine(state: SyncState) {
    val text = state.text ?: return
    val tr = TrTheme.colors
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant
    Text(
        text,
        style = MaterialTheme.typography.bodySmall,
        color = when (state) {
            SyncState.Idle, SyncState.Reading, is SyncState.OtherBoard, is SyncState.NeedsRocket,
            is SyncState.WaitingInFlight, is SyncState.WaitingForDownload, SyncState.AsksPyro -> tr.statusWarn
            is SyncState.WaitingForPower -> if (state.groups.isEmpty()) quiet else tr.statusWarn
            is SyncState.Sending, SyncState.ConfirmingPyro -> quiet
            SyncState.Synced -> tr.statusOk
            is SyncState.Failed -> tr.statusBad
        },
    )
}
