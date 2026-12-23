package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Column
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.TinkerRocketTheme
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.TrCharacteristic
import com.tinkerbug.tinkerrocket.session.TransportEvent
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.emptyFlow
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * Settings → Calibration: each status row is the way into its calibration
 * (iOS SettingsView's BoardCalibrationRows). The high-g alignment is stored
 * only by the six faces, so it opens the accelerometer's screen.
 */
@RunWith(AndroidJUnit4::class)
class BoardCalibrationRowsTest {

    @get:Rule val compose = createComposeRule()

    private object Quiet : BleTransport {
        override val events: Flow<TransportEvent> = emptyFlow()
        override suspend fun connect() = Unit
        override suspend fun requestMtu(target: Int): Int = target
        override suspend fun enableNotifications(char: TrCharacteristic) = Unit
        override suspend fun write(char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean) = Unit
        override suspend fun read(char: TrCharacteristic): ByteArray = ByteArray(0)
        override suspend fun readRssi(): Int = 0
        override fun disconnect() = Unit
    }

    private val session = DeviceSession(
        scope = CoroutineScope(Dispatchers.Unconfined),
        transport = Quiet,
        connectedDeviceName = "TR-R-Test",
        initialDeviceType = BleDeviceType.ROCKET,
    )

    @After fun close() = session.close()

    private val opened = mutableListOf<String>()

    private fun show(canCalibrate: Boolean) = compose.setContent {
        TinkerRocketTheme {
            Column {
                BoardCalibrationRows(
                    session, canCalibrate,
                    onOpenMagCal = { opened += "mag" },
                    onOpenAccelCal = { opened += "accel" },
                    onOpenGyroCal = { opened += "gyro" },
                )
            }
        }
    }

    @Test
    fun eachRowOpensItsCalibration_andTheHighGHasNoRowOfItsOwn() {
        show(canCalibrate = true)
        for (label in listOf("Magnetometer", "Accelerometer", "Gyro")) {
            compose.onNodeWithText(label).performClick()
        }
        assertEquals(listOf("mag", "accel", "gyro"), opened)
        compose.onNodeWithText("High-g alignment").assertDoesNotExist()
    }

    @Test
    fun unpowered_onlyTheGyroOpens_andEveryRowKeepsItsStatus() {
        show(canCalibrate = false)
        for (label in listOf("Magnetometer", "Accelerometer", "Gyro")) {
            compose.onNodeWithText(label).performClick()
        }
        assertEquals(listOf("gyro"), opened)
        // Nothing read yet: each row still says so.
        assertEquals(3, compose.onAllNodes(androidx.compose.ui.test.hasText("Not read yet")).fetchSemanticsNodes().size)
    }
}
