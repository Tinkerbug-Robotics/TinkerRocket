package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.SemanticsMatcher
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.assertIsNotDisplayed
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.test.hasClickAction
import androidx.compose.ui.test.hasContentDescription
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.height
import androidx.compose.ui.unit.width
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BoardFirmware
import com.tinkerbug.tinkerrocket.session.ChecklistId
import com.tinkerbug.tinkerrocket.session.LoraDot
import com.tinkerbug.tinkerrocket.session.PadNotes
import com.tinkerbug.tinkerrocket.session.RelayOrder
import com.tinkerbug.tinkerrocket.session.RestoredFlight
import com.tinkerbug.tinkerrocket.session.SimBanner
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config

/**
 * What the dashboard and the checklist say of a pad warning, of a board whose
 * two computers run different firmware, and of a simulated flight (#2157
 * T01-S4, GAP-U6, T07-S2).  The rules and the words are both apps'
 * (PadWarningCasesTest); these are the screens that show them.  iOS twin:
 * `PadWarningScreenTests`.
 */
@RunWith(AndroidJUnit4::class)
class PadWarningsScreenTest : BoardTestBench() {

    private val isRow = SemanticsMatcher.keyIsDefined(SemanticsProperties.Selected) and hasClickAction()

    private fun row(says: String) = compose.onNode(isRow and hasContentDescription(says, substring = true))

    /** What the board says now, on screen. */
    private fun Board.saysNow(json: String) {
        nowMs = System.currentTimeMillis()
        says(json)
        compose.waitForIdle()
    }

    /** Every sensor good, a pack, a fix, and no pyro channel enabled. */
    private val good = """"vol":8.1,"nsat":12,"h":${0x100555}"""

    private val oneCommit = "eb631a18-v10+20261209-1141" to "eb631a18-fc+20261209-1140"
    private val twoCommits = "eb631a18-v10+20261209-1141" to "0d60c322-fc+20261201-0900"

    private fun Board.runs(firmware: Pair<String, String>) {
        runs(oc = firmware.first, fc = firmware.second)
        compose.waitForIdle()
    }

    // ── A simulated flight ───────────────────────────────────────────────

    /** The button that starts one is far down the page, and Stop at its top. */
    @Test
    @Config(qualifiers = "w360dp-h500dp")
    fun aSimulatedFlightThatStarts_bringsItsBannerOnScreen() {
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        board.saysNow("""{"st":"PRELAUNCH","fs":16,$good}""")
        compose.onNodeWithText("Details").performScrollTo()
        compose.onNodeWithText("Readiness").assertIsNotDisplayed()
        board.session.startSimulation(Commands.simConfig(massGrams = 800f, thrustN = 50f, burnTimeS = 1f, descentRateMps = 5f), gapMs = 0)
        compose.waitUntil(5_000) { board.session.simLaunched.value }
        compose.waitForIdle()
        compose.onNodeWithContentDescription(SimBanner.STOP_SPOKEN).assertIsDisplayed()
    }

    /** As large as the iPhone's, before every card, with the one control that ends it. */
    @Test
    fun aSimulatedFlight_hasItsBannerOverTheCards_andStopEndsIt() {
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        board.saysNow("""{"st":"PRELAUNCH","fs":16,$good}""")
        assertEquals(listOf(0, 0), listOf("SIM MODE", "SIM FINISHED").map(::count))
        assertEquals(0, compose.onAllNodes(isRow and hasContentDescription(SimBanner.TAG_SPOKEN, substring = true))
            .fetchSemanticsNodes().size)

        board.saysNow("""{"st":"PRELAUNCH","fs":272,$good}""")
        assertEquals(listOf(1, 1), listOf("SIM MODE", "Simulated flight. The rocket is not moving.").map(::count))
        val banner = compose.onNodeWithText("SIM MODE").getUnclippedBoundsInRoot()
        val card = compose.onNodeWithText("Readiness").getUnclippedBoundsInRoot()
        assertTrue("the banner ends at ${banner.bottom}, the first card starts at ${card.top}", banner.bottom <= card.top)
        // The iPhone's size: the words at 36 sp, the button 70 dp each way at least.
        assertTrue("${banner.height}", banner.height >= 36.dp)
        val stop = compose.onNodeWithContentDescription(SimBanner.STOP_SPOKEN)
        stop.getUnclippedBoundsInRoot().let { assertTrue("$it", it.width >= 70.dp && it.height >= 70.dp) }
        // The row says so too: its phase and its numbers are a real flight's.
        row(SimBanner.TAG_SPOKEN).assertIsDisplayed()

        board.saysNow("""{"st":"INFLIGHT","fs":337,$good}""")
        assertEquals(1, count("SIM MODE"))
        row(SimBanner.TAG_SPOKEN).assertIsDisplayed()

        // Landed: Stop is what makes the rocket ready again, and the banner says so.
        board.saysNow("""{"st":"LANDED","fs":1873,$good}""")
        assertEquals(listOf(0, 1, 1), listOf(
            "SIM MODE", "SIM FINISHED", "The simulated flight has landed. Press Stop before you fly.",
        ).map(::count))

        stop.performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(1, board.sent(BleCommandId.SIM_STOP).size)
        board.saysNow("""{"st":"READY","fs":16,$good}""")
        assertEquals(listOf(0, 0), listOf("SIM MODE", "SIM FINISHED").map(::count))
    }

    // ── An order through a base station ──────────────────────────────────

    /** The radio brings no answer, so the buttons say what the rocket reports afterwards (#2157 T11-S5). */
    @Test
    fun overTheRadio_theLogButtonAndTheSimBanner_sayWhetherTheRocketTookIt() {
        val station = Board("STATION", BleDeviceType.BASE_STATION).also { it.saysItIsABaseStation() }
        fun hears(fs: Int, afterMs: Long = 0) {
            nowMs += afterMs
            station.says("""{"rid":1,"run":"Bench 1","st":"READY","fs":$fs,$good}""")
            compose.waitForIdle()
        }
        val sent = "Sent. Waiting for the rocket."
        val notDone = "The rocket answers, but its log has not started. Tap to send again."
        nowMs = System.currentTimeMillis()
        hears(fs = 0)
        showDashboard(station)
        compose.onNodeWithText("Start rocket log").performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(listOf(1, 0), listOf(sent, notDone).map(::count))
        hears(fs = 0, afterMs = 9_000)
        assertEquals("the rocket is heard, and logs nothing", listOf(0, 1), listOf(sent, notDone).map(::count))
        compose.onNodeWithText("Start rocket log").performScrollTo().performClick()
        hears(fs = 64, afterMs = 1_000)
        assertEquals("done", listOf(0, 0, 1), listOf(sent, notDone, "Stop rocket log").map(::count))

        station.session.startSimulation(ByteArray(17) { if (it == 0) 5 else 0 }, gapMs = 0)
        compose.waitForIdle()
        assertEquals(listOf(1, 1, 0), listOf(RelayOrder.SIM_SENT, sent, "SIM MODE").map(::count))
        hears(fs = 320, afterMs = 1_000)
        assertEquals(listOf(0, 0, 1), listOf(RelayOrder.SIM_SENT, sent, "SIM MODE").map(::count))
    }

    // ── A flight taken up again after a restart ──────────────────────────

    /** Before every card; the order goes out only after the question, and the card goes when the flight has ended. */
    @Test
    fun aRestoredFlight_hasItsCard_andEndsOnlyAfterTheQuestion() {
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        board.saysNow("""{"st":"INFLIGHT","fs":81,$good}""")
        assertEquals("a real flight", 0, count(RestoredFlight.BUTTON))

        board.saysNow("""{"st":"INFLIGHT","fs":24657,$good}""")
        compose.onNodeWithText(RestoredFlight.WHY, substring = true).assertIsDisplayed()
        compose.onNodeWithText(RestoredFlight.BUTTON).performScrollTo().performClick()
        assertEquals("only asked so far", 0, board.sent(BleCommandId.END_RESTORED_FLIGHT).size)
        compose.onNodeWithText(RestoredFlight.ASK_TEXT).assertIsDisplayed()
        compose.onNodeWithText("Cancel").performClick()
        assertEquals(0, board.sent(BleCommandId.END_RESTORED_FLIGHT).size)

        compose.onNodeWithText(RestoredFlight.BUTTON).performScrollTo().performClick()
        compose.onNodeWithText(RestoredFlight.CONFIRM).performClick()
        compose.waitForIdle()
        assertEquals(1, board.sent(BleCommandId.END_RESTORED_FLIGHT).size)
        assertEquals(1, count("Asking the flight computer…"))

        board.saysNow("""{"st":"LANDED","fs":9873,$good}""")
        assertEquals(0, count(RestoredFlight.BUTTON))
        assertEquals(1, count("${RestoredFlight.WHY} ${RestoredFlight.FIX}"))
    }

    // ── A board whose two computers run different firmware ───────────────

    /** On the pad it is a reason of the verdict; with the flight computer off, a line of the Attention list. */
    @Test
    fun twoComputersOnDifferentFirmware_areNotReady_andSaidWhereTheVerdictHasNoReasons() {
        val board = Board("BOARD1").also { it.reports() }
        board.runs(oneCommit)
        showDashboard(board)
        board.saysNow("""{"st":"PRELAUNCH","fs":16,$good}""")
        row("Ready to fly").assertIsDisplayed()

        board.runs(twoCommits)
        board.saysNow("""{"st":"PRELAUNCH","fs":16,$good}""")
        row("Not ready — ${BoardFirmware.DIFFERS.short}").assertIsDisplayed()
        // Not said twice: it is under the row.
        assertEquals(0, count(BoardFirmware.DIFFERS.text))

        board.saysNow("""{"st":"READY","fs":0}""")
        row("Flight computer off").assertIsDisplayed()
        assertEquals(1, count(BoardFirmware.DIFFERS.text))
        compose.onNodeWithText(BoardFirmware.DIFFERS.text).performScrollTo().performClick()
        assertEquals(listOf("BOARD1"), boardSettingsOpened)

        board.runs(oneCommit)
        board.saysNow("""{"st":"PRELAUNCH","fs":16,$good}""")
        row("Ready to fly").assertIsDisplayed()
        assertEquals(0, count(BoardFirmware.DIFFERS.text))
    }

    /** The same of an update this phone left unfinished, whichever firmware the board says it runs. */
    @Test
    fun anUpdateLeftUnfinished_isNotReady() {
        val board = Board("BOARD1").also { it.reports() }
        board.runs(oneCommit)
        syncer.settingsHold = { true }
        showDashboard(board)
        board.saysNow("""{"st":"PRELAUNCH","fs":16,$good}""")
        row("Not ready — ${BoardFirmware.UNFINISHED.short}").assertIsDisplayed()
        board.saysNow("""{"st":"READY","fs":0}""")
        assertEquals(1, count(BoardFirmware.UNFINISHED.text))
    }

    /** The checklist that the dashboard's line opened, which it keeps. */
    private var opened: ChecklistId? by mutableStateOf(null)

    private fun showChecklist(board: Board) {
        opened = null
        show {
            opened?.let { PreflightChecklistScreen(it, links, preflight, store, syncer, scope, onBack = {}) }
                ?: ChecklistOfBoard(board.session, links, preflight, store, syncer, scope, onOpen = { opened = it })
        }
    }

    /** "Board settings confirmed" stays open, though every setting is on the board (GAP-U6). */
    @Test
    fun twoComputersOnDifferentFirmware_keepTheSettingsStepOpen() {
        val board = Board("BOARD1")
        rocket("Atlas", board = "BOARD1")
        syncer.attach(board.session, store)
        board.reports()
        board.runs(twoCommits)
        assertEquals(SyncState.Synced, syncer.syncState.value)

        showChecklist(board)
        assertEquals(1, count("Checklist 0/1", substring = true))
        compose.onNodeWithText("Checklist", substring = true).performClick()
        compose.waitForIdle()
        assertEquals(1, count("0 of 1 steps done"))
        assertEquals(1, count(BoardFirmware.DIFFERS.text))

        board.runs(oneCommit)
        assertEquals(1, count("All 1 steps complete"))
        assertEquals(0, count(BoardFirmware.DIFFERS.text))
    }

    /** Nothing is owed, and the step still waits for the update to finish. */
    @Test
    fun anUpdateLeftUnfinished_keepsTheSettingsStepOpen() {
        val board = Board("BOARD1")
        rocket("Atlas", board = "BOARD1")
        syncer.attach(board.session, store)
        board.reports()
        board.runs(oneCommit)
        assertEquals(SyncState.Synced, syncer.syncState.value)
        syncer.settingsHold = { true }

        showChecklist(board)
        assertEquals(1, count("Checklist 0/1", substring = true))
        compose.onNodeWithText("Checklist", substring = true).performClick()
        compose.waitForIdle()
        assertEquals(1, count(BoardFirmware.UNFINISHED.text))
    }

    // ── The Attention list ───────────────────────────────────────────────

    /** Each line says what to do, and the ones that Settings mends open it. */
    @Test
    fun theLinesOfTheList_sayWhatToDo() {
        val station = Board("STATION", BleDeviceType.BASE_STATION).also { it.saysItIsABaseStation() }
        val board = Board("BOARD1").also { it.reports(); it.isNotReady() }
        showDashboard(board, station)
        board.saysNow("""{"st":"PRELAUNCH","fs":16,"hu":3,"scap":0.42,"mst":2,$good}""")
        val radioOff = LoraDot.SwitchedOff.detail.let { "${it.why} ${it.fix}" }
        for (line in listOf(
            radioOff,
            "Hold-up capacitor not detected. ${PadNotes.HOLDUP_FIX}",
            "Radio daughterboard not answering — no LoRa. ${PadNotes.RADIO_BOARD_FIX}",
        )) assertEquals(line, 1, count(line))
        assertEquals(1, count(PadNotes.CALIBRATE, substring = true))
        compose.onNodeWithText(radioOff).performScrollTo().performClick()
        assertEquals(listOf("BOARD1"), boardSettingsOpened)
    }

    /**
     * `T10-S6`: a new rocket has no LoRa region, and its radio is off until it
     * gets one.  The list says so and opens Settings; with a region it is gone.
     */
    @Test
    fun aRocketWithNoRegion_saysThatItsRadioIsOff() {
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        val line = LoraDot.NoRegion.detail.let { "${it.why} ${it.fix}" }
        board.says("""{"type":"config_region","lrg":0}""")
        board.saysNow("""{"st":"PRELAUNCH","fs":16,$good}""")
        assertEquals(1, count(line))
        compose.onNodeWithText(line).performScrollTo().performClick()
        assertEquals(listOf("BOARD1"), boardSettingsOpened)
        board.says("""{"type":"config_region","lrg":1}""")
        board.saysNow("""{"st":"PRELAUNCH","fs":16,$good}""")
        assertEquals(0, count(line))
    }
}
