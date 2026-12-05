package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.CalAdvisory
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.TrCharacteristic
import com.tinkerbug.tinkerrocket.session.TransportEvent
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * Send all appears only when it has a job (user, 2026-12-05: "can we only
 * have it appear when needed?"): beside settings the connected rocket doesn't
 * report back, and only while the flight computer is up to take them.  A
 * rocket that reports everything needs no push: its settings are read on
 * connect and edits go as they are made.
 */
@RunWith(AndroidJUnit4::class)
class SendAllSettingsTest {

    @get:Rule val compose = createComposeRule()

    private class Link : BleTransport {
        override val events: Flow<TransportEvent> = MutableSharedFlow(extraBufferCapacity = 8)
        override suspend fun connect() = Unit
        override suspend fun requestMtu(target: Int): Int = 185
        override suspend fun enableNotifications(char: TrCharacteristic) = Unit
        override suspend fun write(char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean) = Unit
        override suspend fun read(char: TrCharacteristic): ByteArray = ByteArray(0)
        override suspend fun readRssi(): Int = -60
        override fun disconnect() = Unit
    }

    private val scope = CoroutineScope(Dispatchers.Unconfined)
    private val session = DeviceSession(
        scope = scope,
        transport = Link(),
        connectedDeviceName = "TR-R-Test",
        initialDeviceType = BleDeviceType.ROCKET,
    ).also { it.start() }
    private val syncer = ActiveRocketSyncer(scope)

    @After fun close() = session.close()

    private fun show(unreported: List<String>, flightComputerUp: Boolean = true, state: SyncState = SyncState.Synced) {
        compose.setContent {
            RocketSyncSection(
                syncer = syncer, session = session, fleetScope = scope,
                syncState = state, magAdvisory = CalAdvisory.None, sensorAdvisory = CalAdvisory.None,
                sentOffline = emptyList(), unreportedGroups = unreported,
                flightComputerUp = flightComputerUp,
            )
        }
        compose.waitForIdle()
    }

    private fun count(text: String, substring: Boolean = false) =
        compose.onAllNodesWithText(text, substring = substring).fetchSemanticsNodes().size

    @Test
    fun aRocketThatReportsEverything_hasNoSendAll() {
        show(unreported = emptyList())
        assertEquals("nothing to send", 0, count("Send all"))
        assertEquals(0, count("Can't verify", substring = true))
        assertEquals("the old 'nothing to say' line is gone", 0, count("Settings come from this rocket."))
    }

    @Test
    fun aSettingTheAppCantCheck_bringsSendAllBesideIt() {
        show(unreported = listOf("Camera"))
        compose.onNodeWithText("Can't verify: Camera.", substring = true).assertIsDisplayed()
        compose.onNodeWithText("Send all").assertIsDisplayed()
    }

    @Test
    fun withTheFlightComputerDown_thereIsNoSendAll() {
        show(unreported = listOf("Camera"), flightComputerUp = false)
        compose.onNodeWithText("Can't verify: Camera.", substring = true).assertIsDisplayed()
        assertEquals("nothing on the board to take it", 0, count("Send all"))
    }

    @Test
    fun withNoSettingsSet_thereIsNoSendAll() {
        show(unreported = listOf("Camera"), state = SyncState.NoProfile)
        assertEquals(0, count("Send all"))
    }

    @Test
    fun sendAll_sends() {
        var sends = 0
        compose.setContent { UnverifiedSettingsBanner(listOf("Camera"), canSend = true) { sends++ } }
        compose.onNodeWithText("Send all").performClick()
        assertEquals(1, sends)
    }
}
