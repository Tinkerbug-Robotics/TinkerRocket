package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BluetoothAvailability
import com.tinkerbug.tinkerrocket.session.BoardText.ScanRow
import com.tinkerbug.tinkerrocket.session.DiscoveredDevice
import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * #1676 item 9: the units bar ends with Add (iOS `UnitsBarView`), which opens
 * Add Device over the dashboard to connect another board while one is
 * connected. The fleet half (a second connect keeps the dashboard on the
 * first board) is FleetManagerTest.add_whileConnected_….
 */
@RunWith(AndroidJUnit4::class)
class AddDeviceTest {

    @get:Rule val compose = createComposeRule()

    private val bs = DiscoveredDevice("bs:01", "Field Base", rssi = -45, knownType = null)
    private val board = DiscoveredDevice("aa:02", "Bench 2", rssi = -60, knownType = null)
    private val rows = mapOf(
        "Field Base" to ScanRow(BleDeviceType.BASE_STATION, "Base Station"),
        "Bench 2" to ScanRow(BleDeviceType.ROCKET, "Beetle", "Current Rocket: Atlas"),
    )

    @Test
    fun add_startsTheScan_andIsGreyedWhileBluetoothCannotScan() {
        var enabled by mutableStateOf(true)
        var taps = 0
        compose.setContent { AddDeviceButton(enabled = enabled) { taps++ } }

        compose.onNodeWithText("+ Add").assertIsEnabled().performClick()
        assertEquals(1, taps)

        enabled = false
        compose.onNodeWithText("+ Add").assertIsNotEnabled().performClick()
        assertEquals("a greyed Add does nothing", 1, taps)
    }

    @Test
    fun addDevice_marksTheConnectedBoard_andConnectsThePick() {
        val picked = mutableListOf<String>()
        compose.setContent {
            AddDeviceDialog(
                discovered = listOf(bs, board),
                rowOf = rows::getValue,
                connectedIds = setOf("bs:01"),
                scanning = true,
                bluetooth = BluetoothAvailability.READY,
                onScan = {},
                onConnect = { picked += it.deviceId },
                onDone = {},
            )
        }
        compose.onNodeWithText("Add Device").assertExists()

        // The connected board is listed with its tick and cannot be picked.
        compose.onNodeWithContentDescription("Connected").assertExists()
        compose.onNodeWithText("Field Base").assertIsNotEnabled().performClick()
        assertEquals(emptyList<String>(), picked)

        compose.onNodeWithText("Current Rocket: Atlas").assertIsDisplayed()
        compose.onNodeWithText("Bench 2").assertIsEnabled().performClick()
        assertEquals(listOf("aa:02"), picked)
    }

    @Test
    fun addDevice_searching_thenNothingFound_offersScanAgain() {
        var scanning by mutableStateOf(true)
        var scans = 0
        var done = 0
        compose.setContent {
            AddDeviceDialog(
                discovered = emptyList(),
                rowOf = rows::getValue,
                connectedIds = setOf("bs:01"),
                scanning = scanning,
                bluetooth = BluetoothAvailability.READY,
                onScan = { scans++ },
                onConnect = {},
                onDone = { done++ },
            )
        }
        compose.onNodeWithText("Searching…").assertExists()
        compose.onNodeWithText("Scan again").assertIsNotEnabled()

        // The scan ended with nothing: the dialog stays, and says so.
        scanning = false
        compose.onNodeWithText("No devices found. Tap Scan again to search.").assertExists()
        compose.onNodeWithText("Scan again").assertIsEnabled().performClick()
        assertEquals(1, scans)

        compose.onNodeWithText("Done").performClick()
        assertEquals(1, done)
    }

    @Test
    fun addDevice_withBluetoothOff_saysWhyInsteadOfOfferingAScan() {
        compose.setContent {
            AddDeviceDialog(
                discovered = emptyList(),
                rowOf = rows::getValue,
                connectedIds = emptySet(),
                scanning = false,
                bluetooth = BluetoothAvailability.ADAPTER_OFF,
                onScan = {},
                onConnect = {},
                onDone = {},
            )
        }
        compose.onNodeWithText("No devices — Bluetooth is off.").assertExists()
        compose.onNodeWithText("Scan again").assertIsNotEnabled()
    }
}
