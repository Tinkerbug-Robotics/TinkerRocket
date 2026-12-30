package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.ui.Modifier
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.RocketUpdateText
import com.tinkerbug.tinkerrocket.session.ScanStart
import com.tinkerbug.tinkerrocket.session.ScanStartRefusal
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The Flash button of the one-computer update and the Start Scan button, as
 * they are drawn (#2157, GAP-U2 and GAP-U18): off with the reason under them,
 * and a rocket's board asked about its charges first.  The rules and the words
 * are tested in :core:session (UpdateAndScanChecksTest).  iOS twin:
 * UpdateAndScanChecksTests.
 */
@RunWith(AndroidJUnit4::class)
class UpdateAndScanScreensTest : BoardTestBench() {

    private val image = ByteArray(600) { it.toByte() }
    private var started = 0

    private fun showFlash(board: Board, targetIsFc: Boolean = false, bytes: ByteArray? = image, refused: Boolean = false) =
        show {
            Column(Modifier.verticalScroll(rememberScrollState())) {
                FlashButton(board.session, bytes, targetIsFc = targetIsFc, refused = refused) { started += 1 }
            }
        }

    private fun flash() = compose.onNodeWithText("Flash firmware")

    private fun tap(text: String) {
        compose.onNodeWithText(text).performScrollTo().performClick()
        compose.waitForIdle()
    }

    /** A button of the question, which is no part of the page and does not scroll. */
    private fun answer(text: String) {
        compose.onNodeWithText(text).performClick()
        compose.waitForIdle()
    }

    private fun station() = Board("STATION1", BleDeviceType.BASE_STATION)

    // ── The Flash button ─────────────────────────────────────────────────

    @Test
    fun aRocketsBoardIsAskedAboutChargesFirst() {
        val board = Board("BOARD1").apply { says("""{"st":"READY","soc":80}""") }
        showFlash(board)
        assertEquals(0, count(RocketUpdateText.CHARGE_UNKNOWN))

        tap("Flash firmware")
        assertEquals(1, count("Update the out computer?"))
        assertEquals(1, count(RocketUpdateText.QUESTION))
        answer("Cancel")
        assertEquals(0, started)
        assertEquals(0, count("Update the out computer?"))

        tap("Flash firmware")
        answer("Update")
        assertEquals(1, started)
        assertEquals(0, count("Update the out computer?"))
    }

    @Test
    fun theQuestionNamesTheFlightComputer() {
        val board = Board("BOARD1").apply { says("""{"st":"READY","soc":80}""") }
        showFlash(board, targetIsFc = true)
        tap("Flash firmware")
        assertEquals(1, count("Update the flight computer?"))
        answer("Update")
        assertEquals(1, started)
    }

    @Test
    fun aRocketsBoardIsRefusedInFlight_whileFiring_andOnALowBattery() {
        val board = Board("BOARD1")
        showFlash(board)
        val cases = listOf(
            """{"st":"INFLIGHT","soc":80}""" to "The rocket reports that it is in flight.",
            """{"st":"INFLIGHT","soc":80,"fs":256}""" to "The rocket reports that it is in flight.",   // simulated
            """{"st":"PRELAUNCH","soc":80,"ps":1}""" to "A channel is firing now.",
            """{"st":"READY","soc":22}""" to "The battery is at 22 %. Charge it above 30 % first.",
        )
        for ((frame, reason) in cases) {
            board.says(frame)
            assertEquals(frame, 1, count(reason))
            flash().assertIsNotEnabled()
        }
        assertEquals(0, started)

        // A charge that is not reported does not stop it, and the app says so.
        board.says("""{"st":"READY"}""")
        assertEquals(1, count(RocketUpdateText.CHARGE_UNKNOWN))
        flash().assertIsEnabled()
    }

    /** The rocket leaves the pad while the question stands: a yes starts nothing. */
    @Test
    fun aYesAfterTheRocketLeftThePadStartsNothing() {
        val board = Board("BOARD1").apply { says("""{"st":"PRELAUNCH","soc":80}""") }
        showFlash(board)
        tap("Flash firmware")
        board.says("""{"st":"INFLIGHT","soc":80}""")
        answer("Update")
        assertEquals(0, started)
    }

    /**
     * A base station has no pyro channels: no question.  It goes by the rockets
     * it hears and by its own battery.
     */
    @Test
    fun aBaseStationIsNotAsked_andIsRefusedForAFlightItHears() {
        val station = station()
        station.says("""{"rid":1,"run":"Booster","st":"PRELAUNCH","soc":12,"ps":1,"bsoc":80}""")
        showFlash(station)
        tap("Flash firmware")
        assertEquals(0, count(RocketUpdateText.QUESTION))
        assertEquals("the rocket's battery and firing pulse are not the base station's", 1, started)

        station.hears(2, "Sustainer", state = "INFLIGHT")
        assertEquals(1, count("A rocket the base station hears is in flight."))
        flash().assertIsNotEnabled()

        // Its own battery comes with the frames of the rocket on screen.
        station.hears(2, "Sustainer", state = "LANDED")
        station.says("""{"rid":1,"run":"Booster","st":"PRELAUNCH","soc":80,"bsoc":22}""")
        assertEquals(1, count("The battery is at 22 %. Charge it above 30 % first."))
        flash().assertIsNotEnabled()
        assertEquals(1, started)
    }

    /** No file and a refused image keep it off as before. */
    @Test
    fun whatKeptItOffBeforeStillDoes() {
        val board = Board("BOARD1").apply { says("""{"st":"READY","soc":80}""") }
        showFlash(board, bytes = null)
        flash().assertIsNotEnabled()
        showFlash(board, refused = true)
        flash().assertIsNotEnabled()
        showFlash(board)
        flash().assertIsEnabled()
    }

    // ── The scan page ────────────────────────────────────────────────────

    @Test
    fun startScanIsOffWhileARocketIsInFlight_withTheReason() {
        val station = station()
        station.hears(1, "Booster", state = "PRELAUNCH")
        show { FreqScanScreen(station.session, onBack = {}) }
        val reason = ScanStartRefusal.HEARD_IN_FLIGHT.message
        assertEquals(1, count(ScanStart.DEAF_NOTE))
        assertEquals(0, count(reason))
        compose.onNodeWithText("Start Scan").assertIsEnabled()

        station.hears(2, "Sustainer", state = "INFLIGHT")
        assertEquals(1, count(reason))
        assertEquals(1, count(ScanStart.DEAF_NOTE))
        compose.onNodeWithText("Start Scan").assertIsNotEnabled()
        assertFalse(station.session.isScanning.value)

        station.hears(2, "Sustainer", state = "LANDED")
        assertEquals(0, count(reason))
        tap("Start Scan")
        assertTrue(station.session.isScanning.value)
        assertEquals(1, station.sent(BleCommandId.FREQ_SCAN_BS).size)

        // The base station refuses it after all: the page says so at once.
        station.didNotStart(BleCommandId.FREQ_SCAN_BS, reason = 2)
        assertEquals(1, count(ScanStart.refused(2)))
        assertEquals("no longer Scanning…", 1, count("Start Scan"))
    }
}
