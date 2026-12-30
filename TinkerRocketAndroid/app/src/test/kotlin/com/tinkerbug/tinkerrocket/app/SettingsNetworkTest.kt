package com.tinkerbug.tinkerrocket.app

import android.app.Application
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.ui.Modifier
import androidx.compose.ui.test.hasAnyAncestor
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.isDialog
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTextReplacement
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import org.junit.Assert.assertEquals
import org.junit.Test
import org.junit.runner.RunWith

/** Settings › Network, with boards connected.  iOS: NetworkViewTests. */
@RunWith(AndroidJUnit4::class)
class SettingsNetworkTest : BoardTestBench() {

    /** Network "Test Field", ID 5. */
    private val network = AppNetworkStore(ApplicationProvider.getApplicationContext<Application>())
        .also { it.setNetwork("Test Field", 5) }

    private fun showNetwork(board: Board?, station: Board?) = show {
        Column(Modifier.verticalScroll(rememberScrollState())) {
            NetworkSection(board?.session, station?.session, network, known, store, scope)
        }
    }

    private fun bench2(): Board {
        val board = Board("BOARD1")
        board.saysItIs("Bench 2", fcBoard = "M2", network = 5, boardId = 3)
        known.deviceDidReportIdentity("BOARD1", "Bench 2", BleDeviceType.ROCKET, 5, 3, null)
        return board
    }

    private fun pad(network: Int): Board {
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation(network)
        known.deviceDidReportIdentity("STATION", "Pad", BleDeviceType.BASE_STATION, network, 0, null)
        return station
    }

    /** Its setup was skipped: it hears nobody, and My Devices is out of reach while it is connected. */
    @Test
    fun aBaseStationOnNoNetwork_isPutOnTheApps() {
        val station = pad(network = 0)
        showNetwork(null, station)
        assertEquals(1, count(NetworkCopy.settingsFooter(rocketIsOff = false, stationIsOff = true)))
        compose.onNodeWithText(NetworkCopy.moveBoard("Base Station", "Test Field", 5)).performClick()
        assertEquals(listOf(listOf<Byte>(41, 5)), station.sent(41))
    }

    @Test
    fun theBoardsNameAndId_areChangedWhileItIsConnected() {
        val board = bench2()
        val station = pad(network = 5)
        showNetwork(board, station)
        assertEquals(listOf(1, 1), listOf(count("Bench 2 · 3"), count("Pad")))

        compose.onNodeWithText(NetworkCopy.NAME_AND_BOARD_ID).performClick()
        // Its rocket and its network are in Settings itself, and it is not forgotten while it is connected.
        assertEquals(
            listOf(1, 1, 0, 0, 0),
            listOf("Rename…", "Board ID", "Current Rocket", "Forget This Device", NetworkCopy.THIS_DEVICE).map(::count),
        )
        compose.onNodeWithText("Change…").performClick()
        compose.onNode(hasSetTextAction() and hasAnyAncestor(isDialog())).performTextReplacement("4")
        compose.onNodeWithText("Save").performClick()
        compose.waitForIdle()
        assertEquals(listOf(listOf<Byte>(42, 4)), board.sent(42))

        compose.onNodeWithText("Rename…").performScrollTo().performClick()
        compose.onNode(hasSetTextAction() and hasText("Bench 2")).performTextReplacement("Atlas board")
        compose.onNodeWithText("Save").performClick()
        compose.waitForIdle()
        assertEquals(1, board.sent(40).size)

        compose.onNodeWithText("← Back").performClick()
        assertEquals(listOf(1, 0), listOf(count("Atlas board · 4"), count("Rename…")))
        assertEquals("nothing went to the base station", 0, station.sent(40).size + station.sent(42).size)
    }

    /** It has no Board ID. */
    @Test
    fun theBaseStations_pageHasItsNameOnly() {
        showNetwork(null, pad(network = 5))
        assertEquals(0, count(NetworkCopy.NAME_AND_BOARD_ID))
        compose.onNodeWithText(NetworkCopy.BASE_STATION_NAME).performClick()
        assertEquals(listOf(1, 0), listOf(count("Rename…"), count("Board ID")))
    }
}
