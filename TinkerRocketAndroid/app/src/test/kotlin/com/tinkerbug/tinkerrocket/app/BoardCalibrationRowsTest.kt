package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Column
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.TinkerRocketTheme
import com.tinkerbug.tinkerrocket.protocol.MagCalRejectCode
import com.tinkerbug.tinkerrocket.protocol.MagCalStatus
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.MagCalData
import com.tinkerbug.tinkerrocket.session.MagCalNote
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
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
import java.nio.file.Files
import java.time.Instant
import java.time.ZoneId
import java.time.format.DateTimeFormatter
import java.time.format.FormatStyle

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

    /**
     * When and in which rocket the magnetometer was calibrated, and whether
     * the gyro was since the board started: the board says neither in its
     * "Calibrated".
     */
    @Test
    fun aCalibratedSensorSaysWhenItWas() {
        val store = RocketProfileStore(
            Files.createTempDirectory("rockets").toFile(),
            object : ActiveProfileStorage {
                override fun loadActiveId(): String? = null
                override fun saveActiveId(id: String?) = Unit
            },
        )
        val (atlas, comet) = listOf("Atlas", "Comet").map { store.addRocket(it).id }
        store.moveBoard("BOARD1", atlas)
        store.saveMagCal("BOARD1", MagCalData(1, 2, 3, 48f, 1f, "BOARD1", calibratedAtMs = 1_700_000_000_000, rocketId = atlas))
        var mag by mutableStateOf<MagCalNote?>(null)
        compose.setContent { mag = rememberMagCalNote(store, "BOARD1", value = true) }
        compose.waitForIdle()
        val day = DateTimeFormatter.ofLocalizedDate(FormatStyle.MEDIUM)
            .format(Instant.ofEpochMilli(1_700_000_000_000).atZone(ZoneId.systemDefault()))
        assertEquals(MagCalNote("Made $day, in Atlas.", isElsewhere = false), mag)
        store.moveBoard("BOARD1", comet)
        compose.waitForIdle()
        assertEquals(MagCalNote("Made $day, in Atlas. Calibrate it again in Comet.", isElsewhere = true), mag)

        // The board's own word goes first: with none on it, or another one, the phone's record says nothing.
        val said = listOf(false, null).map { store.magCalNote("BOARD1", it) { day } }
        assertEquals(listOf(null, null), said)
        fun heard(x: Int) = store.magCalNote(
            "BOARD1", true,
            MagCalStatus(
                MagCalSubType.APPLIED, 26, 1000, 48f, offsetX = x, offsetY = 2, offsetZ = 3, 49.5f, 1.2f,
                MagCalRejectCode.OK, 0, 0f, 0f, 0f, 0,
            ),
        ) { day }
        assertEquals(listOf(true, false), listOf(1, 9).map { heard(it) != null })
        // One that this phone only read from the board: the date is that of the reading.
        store.saveMagCal("BOARD1", MagCalData(1, 2, 3, 48f, 1f, "BOARD1", calibratedAtMs = 5, rocketId = null))
        assertEquals(null, store.magCalNote("BOARD1", true) { day })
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
