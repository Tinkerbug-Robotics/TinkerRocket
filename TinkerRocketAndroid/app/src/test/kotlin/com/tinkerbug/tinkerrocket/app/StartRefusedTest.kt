package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.StartRefusal
import com.tinkerbug.tinkerrocket.session.TrCharacteristic
import com.tinkerbug.tinkerrocket.session.TransportEvent
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * Where the app says that the rocket did not start a test. When it says so, and
 * the words, are tested in :core:session (StartRefusalTest).
 */
@RunWith(AndroidJUnit4::class)
class StartRefusedTest {

    @get:Rule val compose = createComposeRule()

    @Test
    fun theBannerStaysUntilItIsClosed() {
        var refusal by mutableStateOf<StartRefusal?>(StartRefusal(StartRefusal.Test.GROUND_TEST, reason = 4))
        compose.setContent { refusal?.let { StartRefusedBanner(it, onClose = { refusal = null }) } }
        compose.onNodeWithText(GROUND_TEST_TEXT).assertIsDisplayed()
        compose.onNodeWithContentDescription("Close").performClick()
        compose.onNodeWithText(GROUND_TEST_TEXT).assertDoesNotExist()
    }

    private class Link : BleTransport {
        private val fromRocket = MutableSharedFlow<TransportEvent>(extraBufferCapacity = 64)
        override val events: Flow<TransportEvent> = fromRocket
        override suspend fun connect() = Unit
        override suspend fun requestMtu(target: Int): Int = 185
        override suspend fun enableNotifications(char: TrCharacteristic) = Unit
        override suspend fun write(char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean) = Unit
        override suspend fun read(char: TrCharacteristic): ByteArray = ByteArray(0)
        override suspend fun readRssi(): Int = -60
        override fun disconnect() = Unit

        fun refuses(startCmd: Int) {
            val frame = byteArrayOf(0xD6.toByte(), startCmd.toByte(), 4)
            fromRocket.tryEmit(TransportEvent.Notification(TrCharacteristic.FILE_OPS, frame))
        }
    }

    @Test
    fun theServoTestSaysIt_untilTheNextStep() {
        val link = Link()
        val session = DeviceSession(
            scope = CoroutineScope(Dispatchers.Unconfined),
            transport = link,
            connectedDeviceName = "TR-R-Test",
        ).also { it.start() }
        try {
            compose.setContent { ServoTestScreen(session, profiles = null, onBack = {}) }
            // Another test's refusal belongs on the dashboard.
            compose.runOnIdle { link.refuses(15) }
            compose.onNodeWithText(GROUND_TEST_TEXT).assertDoesNotExist()
            compose.runOnIdle { link.refuses(24) }
            compose.onNodeWithText(SERVO_TEST_TEXT).performScrollTo().assertIsDisplayed()
            compose.onNodeWithText("Center All").performScrollTo().performClick()
            compose.onNodeWithText(SERVO_TEST_TEXT).assertDoesNotExist()
        } finally {
            session.close()
        }
    }

    private companion object {
        const val GROUND_TEST_TEXT = "Ground test not started — the command waited too long"
        const val SERVO_TEST_TEXT = "Servo test not started — the command waited too long"
    }
}
