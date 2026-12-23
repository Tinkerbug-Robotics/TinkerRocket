package com.tinkerbug.tinkerrocket.app

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import java.util.UUID

/**
 * The sync state of the board on [session].  Of two flight computers connected
 * directly the syncer reads and sends one; the other is still to be read.
 */
@Composable
internal fun rememberSyncState(syncer: ActiveRocketSyncer, session: DeviceSession): SyncState {
    val attachedTo by syncer.attachedTo.collectAsState()
    val state by syncer.syncState.collectAsState()
    return when {
        attachedTo === session -> state
        session.isBaseStation -> SyncState.Idle
        else -> SyncState.Reading
    }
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
            SyncState.Idle, SyncState.Reading, is SyncState.NeedsRocket,
            is SyncState.WaitingInFlight, is SyncState.WaitingForDownload -> tr.statusWarn
            is SyncState.WaitingForPower -> if (state.groups.isEmpty()) quiet else tr.statusWarn
            is SyncState.Sending, SyncState.ConfirmingPyro -> quiet
            SyncState.Synced -> tr.statusOk
            is SyncState.Failed -> tr.statusBad
        },
    )
}
