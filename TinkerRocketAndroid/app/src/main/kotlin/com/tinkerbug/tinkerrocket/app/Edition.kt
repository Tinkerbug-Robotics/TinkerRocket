package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import com.tinkerbug.tinkerrocket.BuildConfig
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.session.DeviceSession
import kotlinx.coroutines.flow.map

/** Which app this build is: the `store` flavor sets TR_STORE (AppEdition.kt, docs/app-editions.md). */
val currentEdition: AppEdition = if (BuildConfig.TR_STORE) AppEdition.STORE else AppEdition.DEV

/** What this build shows for the rocket [session] talks to (iOS `BLEDevice.features`). */
@Composable
fun rememberFeatures(session: DeviceSession?): AppFeatures {
    if (session == null) return AppFeatures(currentEdition, null)
    // The family comes from the identity frames, or My Devices until they land.
    val family by remember(session) { session.identity.map { session.boardFamily } }
        .collectAsState(initial = session.boardFamily)
    return AppFeatures(currentEdition, family)
}
