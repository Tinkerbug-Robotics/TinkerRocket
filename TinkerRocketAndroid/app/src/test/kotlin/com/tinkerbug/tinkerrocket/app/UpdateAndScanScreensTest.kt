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
import com.tinkerbug.tinkerrocket.session.RegionStatus
import com.tinkerbug.tinkerrocket.session.RocketUpdateText
import com.tinkerbug.tinkerrocket.session.ScanChannelPick
import com.tinkerbug.tinkerrocket.session.ScanRange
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

    private fun showFlash(
        board: Board,
        targetIsFc: Boolean = false,
        bytes: ByteArray? = image,
        refused: Boolean = false,
        failed: Boolean = false,
        completed: Boolean = false,
    ) = show {
        Column(Modifier.verticalScroll(rememberScrollState())) {
            FlashButton(
                board.session, bytes, targetIsFc = targetIsFc, refused = refused,
                name = "Atlas", failed = failed, completed = completed,
            ) { started += 1 }
        }
    }

    /** The button as iOS has always named it (#2157, GAP-U8): once "Flash firmware" here. */
    private val flashAtlas = "Flash Atlas"

    private fun flash() = compose.onNodeWithText(flashAtlas)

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

        tap(flashAtlas)
        assertEquals(1, count("Update the out computer?"))
        assertEquals(1, count(RocketUpdateText.QUESTION))
        answer("Cancel")
        assertEquals(0, started)
        assertEquals(0, count("Update the out computer?"))

        tap(flashAtlas)
        answer("Update")
        assertEquals(1, started)
        assertEquals(0, count("Update the out computer?"))
    }

    @Test
    fun theQuestionNamesTheFlightComputer() {
        val board = Board("BOARD1").apply { says("""{"st":"READY","soc":80}""") }
        showFlash(board, targetIsFc = true)
        tap("Flash Flight Computer")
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
        tap(flashAtlas)
        board.says("""{"st":"INFLIGHT","soc":80}""")
        answer("Update")
        assertEquals(0, started)
    }

    // ── After a run (#2157, GAP-U8) ──────────────────────────────────────

    /** After a failure the same button starts the same file again, through the same question. */
    @Test
    fun afterAFailureTheButtonReadsTryAgain() {
        val board = Board("BOARD1").apply { says("""{"st":"READY","soc":80}""") }
        showFlash(board, failed = true)
        assertEquals(0, count(flashAtlas))
        tap("Try again")
        assertEquals(1, count(RocketUpdateText.QUESTION))
        answer("Update")
        assertEquals(1, started)
    }

    /** After a run that reached the unit it is off, and says nothing under it: a new file is the way on. */
    @Test
    fun afterARunThatReachedTheUnitTheButtonIsOff() {
        val board = Board("BOARD1").apply { says("""{"st":"INFLIGHT","soc":80}""") }
        showFlash(board, completed = true)
        flash().assertIsNotEnabled()
        assertEquals(0, count("The rocket reports that it is in flight."))
        assertEquals(0, count("Try again"))
    }

    /** A lost link is said once, by the line about it, not again under the button. */
    @Test
    fun afterAFailureALostLinkIsNotSaidTwice() {
        val board = Board("BOARD1").apply { says("""{"st":"READY","soc":80}""") }
        showFlash(board, failed = true)
        board.drops()
        compose.onNodeWithText("Try again").assertIsNotEnabled()
        assertEquals(0, count("Connect to the board first."))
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
        tap(flashAtlas)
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
        val costs = "The scan takes about 9 s. The base station hears no rocket until it ends."
        assertEquals(1, count(ScanStart.INTRO_TITLE))
        assertEquals("GAP-U20: all five passes", 1, count(costs))
        assertEquals(0, count(reason))
        compose.onNodeWithText("Start Scan").assertIsEnabled()

        station.hears(2, "Sustainer", state = "INFLIGHT")
        assertEquals(listOf(1, 1), listOf(count(reason), count(costs)))
        compose.onNodeWithText("Start Scan").assertIsNotEnabled()
        assertFalse(station.session.isScanning.value)

        station.hears(2, "Sustainer", state = "LANDED")
        assertEquals(0, count(reason))
        tap("Start Scan")
        assertTrue(station.session.isScanning.value)
        assertEquals(1, station.sent(BleCommandId.FREQ_SCAN_BS).size)
        assertEquals(1, count(ScanStart.RUNNING_TITLE))
        assertEquals(1, count("The base station hears no rocket until it ends."))
        station.says("""{"bscn":6}""")
        assertEquals(1, count("About 6 s left. The base station hears no rocket until it ends."))
        compose.onNodeWithText("Advanced").assertIsNotEnabled()

        // The base station refuses it after all: the page says so at once.
        station.didNotStart(BleCommandId.FREQ_SCAN_BS, reason = 2)
        assertEquals(1, count(ScanStart.refused(2)))
        assertEquals("no longer Scanning…", 1, count("Start Scan"))
    }

    // ── The answer (GAP-U21; the rule and the words: ScanAnswerTest) ─────

    /** 902 to 928 MHz in steps of 500 kHz, all of them quiet but those [at] these places. */
    private fun levels(vararg at: Pair<Int, Int>) = at.toMap().let { m -> List(53) { m[it] ?: -115 } }

    private fun Board.isOn(mhz: Double, fixed: Boolean) {
        says("""{"type":"config","lf":$mhz,"lsf":8,"lbw":250,"lcr":5,"lpw":-4,"lhd":$fixed,"lts":true}""")
        says("""{"type":"config_region","lrg":1,"lro":1}""")
    }

    @Test
    fun hopping_theScanSaysThatThereIsNothingToDo() {
        val station = station().apply { isOn(922.5, fixed = false); hears(1, "Booster", state = "PRELAUNCH") }
        show { FreqScanScreen(station.session, onBack = {}) }
        tap("Start Scan")
        station.scanned(902f, 500f, levels(16 to -80, 17 to -85, 36 to -90))
        assertEquals(1, count("4 of 69 channels are noisy"))
        assertEquals(1, count("The radio skips them by itself. You have nothing to change."))
        assertEquals(listOf(1, 1), listOf(count("used"), count("noisy, skipped")))
        assertEquals("nothing to pick", listOf(0, 0), listOf(count("Channel"), count("Change to", substring = true)))
        assertEquals("the question of the start is answered", 0, count(ScanStart.INTRO_TITLE))

        tap("Scan Again")
        assertEquals(2, station.sent(BleCommandId.FREQ_SCAN_BS).size)
        assertEquals(1, count(ScanStart.RUNNING_TITLE))
        station.scanned(902f, 500f, levels())
        assertEquals(1, count("The band is clear"))
    }

    @Test
    fun onAFixedChannel_theScanOffersTheQuietestOne() {
        val station = station().apply { isOn(915.0, fixed = true) }
        show { FreqScanScreen(station.session, onBack = {}) }
        tap("Start Scan")
        station.scanned(902f, 500f, levels(19 to -118, 26 to -75))
        assertEquals(1, count("Move to 911.50 MHz"))
        assertEquals(1, count("Your channel, 915.00 MHz, is noisy. 911.50 MHz is the quietest here."))
        assertEquals(1, count("911.50 MHz, Quietest", substring = true))

        // The rocket was off for the scan, and has to be on for the change.
        compose.onNodeWithText("Change to 911.50 MHz").assertIsNotEnabled()
        station.hears(1, "Booster", state = "PRELAUNCH")
        assertEquals("the scan keeps its answer", 1, count("Move to 911.50 MHz"))

        // A question first, and one command for both boards.
        tap("Change to 911.50 MHz")
        assertEquals(1, count("Change to 911.50 MHz?"))
        assertEquals(0, station.sent(BleCommandId.LORA_CONFIG).size)
        compose.onNodeWithText("Change").performClick()
        compose.waitForIdle()
        assertEquals(1, station.sent(BleCommandId.LORA_CONFIG).size)
        assertEquals(1, count("Applying 911.50 MHz…"))
        compose.onNodeWithText("Change to 911.50 MHz").assertIsNotEnabled()

        // Moved: the same scan now says to stay.
        station.isOn(911.5, fixed = true)
        assertEquals(1, count("Stay on 911.50 MHz"))
        assertEquals(0, count("Change to", substring = true))

        // Another one by hand, from the list.
        tap("911.50 MHz, Quietest, Now ▾")
        compose.onNodeWithText("903.00 MHz", substring = true).performScrollTo().performClick()
        compose.waitForIdle()
        compose.onNodeWithText("Change to 903.00 MHz").assertIsEnabled()
    }

    /** The rocket goes on sending there during the scan: that is no reason to move. */
    @Test
    fun yourOwnRocketOnTheChannel_isNotNoise() {
        val station = station().apply { isOn(915.0, fixed = true); hears(1, "Booster", state = "PRELAUNCH") }
        show { FreqScanScreen(station.session, onBack = {}) }
        tap("Start Scan")
        station.scanned(902f, 500f, levels(19 to -118, 26 to -60))
        assertEquals(1, count("911.50 MHz is the quietest"))
        assertEquals(1, count("Your rocket sends on 915.00 MHz, so the scan can judge that channel only with the rocket off."))
        assertEquals(0, count("Move to", substring = true))
        assertEquals(1, count("Change to 911.50 MHz"))
    }

    /** The base station has no region: its radio is off, and there is nothing to pick. */
    @Test
    fun withNoRegion_theScanSaysThatTheRadioIsOff() {
        val station = station().apply {
            isOn(915.0, fixed = true)
            says("""{"type":"config_region","lrg":0,"lro":0}""")
        }
        show { FreqScanScreen(station.session, onBack = {}) }
        tap("Start Scan")
        station.scanned(902f, 500f, levels(19 to -118))
        assertEquals(1, count(RegionStatus.OFF))
        assertEquals(0, count("Change to", substring = true))
    }

    /** One that is quiet between two packets of another pair is still no good one. */
    @Test
    fun anotherNetworkOnTheChannel_isAReasonToMove() {
        val station = station().apply { isOn(915.0, fixed = true); hears(1, "Booster", state = "PRELAUNCH") }
        show { FreqScanScreen(station.session, onBack = {}) }
        for (count in listOf(3, 5, 7)) station.says("""{"nidd":$count,"nidh":7}""")
        tap("Start Scan")
        station.scanned(902f, 500f, levels(19 to -118))
        assertEquals(1, count("Your channel, 915.00 MHz, has another network on it.", substring = true))
        // On the channel it moved to, nothing was heard yet.
        station.isOn(911.5, fixed = true)
        assertEquals(1, count("Stay on 911.50 MHz"))
    }

    /** Start, Stop, Step and Dwell are filled in from the region, and wait behind Advanced. */
    @Test
    fun theRangeWaitsUnderAdvanced() {
        val station = station().apply {
            isOn(922.5, fixed = true)
            says("""{"type":"config_region","lrg":20,"lro":20}""")
        }
        show { FreqScanScreen(station.session, onBack = {}) }
        assertEquals(1, count("917.0 to 925.0 MHz"))
        assertEquals(null, field("Stop (MHz)"))
        tap("Advanced")
        assertEquals(
            listOf("917.0", "925.0", "250", "30"),
            listOf("Start (MHz)", "Stop (MHz)", "Step (kHz)", "Dwell (ms)").map(::field),
        )
        assertEquals(1, count("33"))
        assertEquals(1, count(ScanChannelPick.bandNote(250f, 20)))
        compose.onNodeWithText(ScanRange.USE_REGIONS).assertIsNotEnabled()
        fill("Stop (MHz)", "900")
        assertEquals(1, count("Stop must be above Start, and Step above 0."))
        tap("← Back")
        assertEquals("and says so under the button", 1, count("Stop must be above Start, and Step above 0."))
        compose.onNodeWithText("Start Scan").assertIsNotEnabled()
        tap("Advanced")
        tap(ScanRange.USE_REGIONS)
        assertEquals("925.0", field("Stop (MHz)"))
        fill("Stop (MHz)", "920")
        tap("← Back")
        assertEquals(1, count("917.0 to 920.0 MHz"))
        tap("Start Scan")
        val sent = java.nio.ByteBuffer.wrap(station.sent(BleCommandId.FREQ_SCAN_BS).single().toByteArray())
            .order(java.nio.ByteOrder.LITTLE_ENDIAN)
        val at = sent.capacity() - 12
        assertEquals(917f, sent.getFloat(at))
        assertEquals(920f, sent.getFloat(at + 4), 0.001f)
        assertEquals(listOf(250, 30), listOf(sent.getShort(at + 8).toInt(), sent.getShort(at + 10).toInt()))
    }
}
