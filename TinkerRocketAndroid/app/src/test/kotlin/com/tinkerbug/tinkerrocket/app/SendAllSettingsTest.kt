package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.hasClickAction
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.CalibrationSync
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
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
 * Send All appears only when it has a job (user, 2026-12-05: "can we only
 * have it appear when needed?"): beside settings the connected board doesn't
 * report back, and not before the board is matched to its rocket.  A board
 * that reports everything needs no push: it is sent what its rocket owns and
 * read for the rest, and edits go as they are made.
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
    private val store = RocketProfileStore(
        java.nio.file.Files.createTempDirectory("sendall").toFile(),
        object : ActiveProfileStorage {
            override fun loadActiveId(): String? = null
            override fun saveActiveId(id: String?) = Unit
        },
    )

    @After fun close() = session.close()

    /** The section of a board; [canSendAll]: it is matched to its rocket. */
    private fun show(
        unreported: List<String>,
        canSendAll: Boolean = true,
        attached: Boolean = true,
        magAdvisory: CalibrationSync.Advisory = CalibrationSync.Advisory.NONE,
        sensorAdvisory: CalibrationSync.Advisory = CalibrationSync.Advisory.NONE,
    ) {
        if (attached) syncer.attach(session, store)
        compose.setContent {
            RocketSyncSection(
                syncer = syncer, session = session, rocketName = "Atlas", fleetScope = scope,
                canSendAll = canSendAll, magAdvisory = magAdvisory, sensorAdvisory = sensorAdvisory,
                unreportedGroups = unreported,
            )
        }
        compose.waitForIdle()
    }

    private fun count(text: String, substring: Boolean = false) =
        compose.onAllNodesWithText(text, substring = substring).fetchSemanticsNodes().size

    @Test
    fun aRocketThatReportsEverything_hasNoSendAll() {
        show(unreported = emptyList())
        assertEquals("nothing to send", 0, count(SEND_ALL))
        assertEquals(0, count("doesn't report", substring = true))
        assertEquals("the old 'nothing to say' line is gone", 0, count("Settings come from this rocket."))
    }

    /** #2157 `T09-S3`: it says what was done, and asks nothing. */
    @Test
    fun whatBecameOfTheCalibrations_isSaid_withNothingToTap() {
        show(
            unreported = emptyList(), magAdvisory = CalibrationSync.Advisory.MISSING,
            sensorAdvisory = CalibrationSync.Advisory.SENT,
        )
        compose.onNodeWithText("No magnetometer calibration saved. Run calibration in Settings.").assertIsDisplayed()
        compose.onNodeWithText("This board had no gyro calibration. The one saved on this phone was sent.")
            .assertIsDisplayed()
        assertEquals(0, compose.onAllNodes(hasClickAction()).fetchSemanticsNodes().size)
    }

    @Test
    fun aSettingTheAppCantCheck_bringsSendAllBesideIt() {
        show(unreported = listOf("Camera"))
        compose.onNodeWithText("This board doesn't report them: Camera").assertIsDisplayed()
        compose.onNodeWithText(SEND_ALL).assertIsDisplayed()
    }

    /**
     * It may still report them, and its own would be overwritten unread.  (It
     * was the flight computer being up that this went by: what a board can't
     * take yet is now owed, and sent when it can.)
     */
    @Test
    fun beforeTheBoardIsMatched_thereIsNoSendAll() {
        show(unreported = listOf("Camera"), canSendAll = false)
        compose.onNodeWithText("This board doesn't report them: Camera").assertIsDisplayed()
        assertEquals(0, count(SEND_ALL))
    }

    /**
     * What the syncer says is about the board it is on: while it is on none,
     * this one is still to be read.  (There was a state for no settings set at
     * all; a rocket has settings from the start.)
     */
    @Test
    fun aBoardTheSyncerIsNotOn_hasNoSendAll() {
        show(unreported = listOf("Camera"), attached = false)
        compose.onNodeWithText("Reading this board's settings...").assertIsDisplayed()
        assertEquals(0, count("doesn't report", substring = true))
        assertEquals(0, count(SEND_ALL))
    }

    @Test
    fun sendAll_sends() {
        var sends = 0
        compose.setContent { UnverifiedSettingsBanner(listOf("Camera"), canSend = true) { sends++ } }
        compose.onNodeWithText(SEND_ALL).performClick()
        assertEquals(1, sends)
    }

    private companion object {
        const val SEND_ALL = "Send All Settings to Board"
    }
}
