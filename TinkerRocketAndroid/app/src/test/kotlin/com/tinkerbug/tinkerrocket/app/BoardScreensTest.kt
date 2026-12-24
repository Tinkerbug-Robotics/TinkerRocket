package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.key
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.ProfileRollWaypoint
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.SettingsLimits
import com.tinkerbug.tinkerrocket.session.UnassignReason
import java.io.File
import kotlin.coroutines.CoroutineContext
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.CoroutineScope
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith

/**
 * What the screens of a connected board show of its rocket: the checklist and
 * the dashboard's line to it go by the board on screen, whichever one is being
 * synced; the dashboard leads with its rocket, and in none it has only
 * its own settings; the pyro fields wait for the limits of a channel that fires
 * on the way up; a servo bias stays one a board can be sent; the fields have
 * the names a reason gives them; Send All is there with the flight computer
 * off and after a write that failed, too; the servos and the files wait while
 * the board sends a file; and what is asked about a board, once a connection.
 */
@RunWith(AndroidJUnit4::class)
class BoardScreensTest : BoardTestBench() {

    /** What is started on it waits until the test runs it. */
    private class Later : CoroutineDispatcher() {
        private val waiting = ArrayDeque<Runnable>()
        override fun dispatch(context: CoroutineContext, block: Runnable) {
            waiting += block
        }

        fun run() {
            while (waiting.isNotEmpty()) waiting.removeFirst().run()
        }
    }

    /** As the dashboard's tool, which keeps the rocket it opened on. */
    private fun showPreflight(board: Board) = show {
        key(board) {
            PreflightActiveChecklistScreen(board.session, links, preflight, store, syncer, scope, onBack = {})
        }
    }

    private fun showLine(board: Board) = show {
        PreflightAdvisoryLine(board.session, links, preflight, store, syncer, scope, onOpen = {})
    }

    /**
     * What is asked about [active] and the ones connected [beside] it; moves
     * are made on [moves], and the board IDs [inUse] are other boards'.
     */
    private fun showQuestions(
        active: Board, vararg beside: Board, moves: CoroutineScope = scope, inUse: Set<Int> = emptySet(),
    ) = show {
        BoardQuestions(
            connected = listOf(active, *beside).map { it.device }, active = active.device, syncer = syncer, rockets = store,
            knownDevices = known, appNetworkId = 0, fleetScope = moves, rocketIdsInUse = { _, _ -> inUse },
        )
    }

    /** With everything the dashboard's gear gives it. */
    private fun showAllSettings(board: Board) {
        val network = AppNetworkStore(ApplicationProvider.getApplicationContext())
        show {
            SettingsScreen(
                store, syncer, scope, board.session, network, known,
                onOpenFirmware = {}, onOpenAccelCal = {}, onOpenMagCal = {}, onOpenGyroCal = {},
            )
        }
    }

    // ── Pre-flight ───────────────────────────────────────────────────────

    /**
     * Two flight computers are connected directly, and only one of them is
     * synced.  The other's checklist is its own rocket's, and its settings
     * step waits, though the synced one's is done.
     */
    @Test
    fun aPreflightIsOfTheBoardOnScreen() {
        val synced = Board("BOARD1")
        val other = Board("BOARD2")
        rocket("Atlas", board = "BOARD1")
        rocket("Borealis", board = "BOARD2")
        syncer.attach(synced.session, store)
        synced.reports()
        other.reports()
        assertEquals(SyncState.Synced, syncer.syncState.value)
        assertEquals("Atlas", store.activeRocket?.name)

        showPreflight(synced)
        assertEquals(1, count("Atlas"))
        assertEquals(1, count("All 1 steps complete"))
        showPreflight(other)
        assertEquals(1, count("Borealis"))
        assertEquals(0, count("Atlas"))
        assertEquals(1, count("0 of 1 steps done"))
        assertEquals(1, count(READING))

        showLine(synced)
        assertEquals(1, count("Preflight complete", substring = true))
        showLine(other)
        assertEquals(1, count("Preflight 0/1", substring = true))
    }

    @Test
    fun aBoardInNoRocket_hasNoChecklist() {
        store.setActive(rocket("Atlas"))
        val board = Board("BOARD1")
        showPreflight(board)
        assertEquals("it has not said which board it is", 1, count(NO_ROCKET_HERE))

        board.reports()
        assertEquals(1, count(NO_ROCKET_HERE))
        assertEquals(0, count("Atlas"))
        showLine(board)
        assertEquals("no line on the dashboard", 0, count("Preflight", substring = true))
    }

    /** Whichever rocket is active.  Its settings can't be checked over the radio. */
    @Test
    fun aBaseStationsPreflight_isOfTheBoardItFollows() {
        store.setActive(rocket("Atlas"))
        knows("BOARD2", "Bench 2", fcBoard = "V10", boardId = 2)
        rocket("Borealis", board = "BOARD2")
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation(NETWORK)
        showPreflight(station)
        assertEquals("it hears none yet", 1, count(NO_ROCKET_HERE))

        station.hears(boardId = 2, name = "Bench 2")
        assertEquals(listOf(0, 1), listOf(count("Atlas"), count("Borealis")))
        assertEquals(1, count("Can't be checked over a base station"))
    }

    // ── What is asked about a board ──────────────────────────────────────

    /** Set up or moved, it was given a rocket.  Without that one it is asked about like any other. */
    @Test
    fun aBoardWhoseRocketIsDeleted_isAskedAboutAgain() {
        val board = connect("BOARD1")
        showQuestions(board)
        assertEquals(1, count(SET_UP))
        compose.onNodeWithText("Skip").performClick()
        assertEquals(listOf(0, 0), listOf(count(SET_UP), count(WHICH_ROCKET)))

        store.deleteRocket(store.rocketOfBoard("BOARD1")!!.id)
        assertEquals(1, count(WHICH_ROCKET))
        compose.onNodeWithText("Fly here").performClick()
        assertEquals(0, count(WHICH_ROCKET))

        store.deleteRocket(store.rocketOfBoard("BOARD1")!!.id)
        assertEquals(1, count(WHICH_ROCKET))
        assertEquals(0, count(SET_UP))
    }

    /** The move is made in the background, and the board is in no rocket until then. */
    @Test
    fun aBoardThatIsBeingMoved_isNotAskedAbout() {
        val moves = Later()
        val board = connect("BOARD1")
        showQuestions(board, moves = CoroutineScope(moves))
        for ((question, answer) in listOf(SET_UP to "Skip", WHICH_ROCKET to "Fly here")) {
            assertEquals(1, count(question))
            compose.onNodeWithText(answer).performClick()
            assertEquals(listOf(0, 0), listOf(count(SET_UP), count(WHICH_ROCKET)))
            moves.run()
            assertEquals(listOf(0, 0), listOf(count(SET_UP), count(WHICH_ROCKET)))
            assertEquals(1, store.rockets.value.size)
            store.deleteRocket(store.rocketOfBoard("BOARD1")!!.id)
        }
    }

    /** Also when the activity is built anew, as at a rotation. */
    @Test
    fun notNow_holdsUntilTheBoardDisconnects() {
        known.markProvisioned("BOARD1")
        val board = connect("BOARD1")
        showQuestions(board)
        compose.onNodeWithText("Not now").performClick()
        assertEquals(0, count(WHICH_ROCKET))
        show {}
        showQuestions(board)
        assertEquals(0, count(WHICH_ROCKET))

        showQuestions(connect("BOARD1"))
        assertEquals(1, count(WHICH_ROCKET))
    }

    /** It was given a rocket since, on another screen.  Without that one it is asked about like any other. */
    @Test
    fun notNow_isOverOnceTheBoardWasInARocket() {
        known.markProvisioned("BOARD1")
        val atlas = rocket("Atlas")
        showQuestions(connect("BOARD1"))
        compose.onNodeWithText("Not now").performClick()
        store.moveBoard("BOARD1", atlas)
        assertEquals(0, count(WHICH_ROCKET))
        store.deleteRocket(atlas)
        assertEquals(1, count(WHICH_ROCKET))
    }

    @Test
    fun aBoardBesideABaseStation_isAskedAbout() {
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation()
        known.markProvisioned("STATION")
        showQuestions(station, connect("BOARD1"))
        assertEquals(1, count(SET_UP))
    }

    /** The board that is synced is in no rocket, and the one beside it was never set up. */
    @Test
    fun theQuestions_comeOneAtATime() {
        known.markProvisioned("BOARD1")
        val synced = connect("BOARD1")
        val other = Board("BOARD2").also { it.reports() }
        showQuestions(other, synced)
        assertEquals(listOf(1, 0), listOf(count(SET_UP), count(WHICH_ROCKET)))
        compose.onNodeWithText("Skip").performClick()
        assertEquals(listOf(0, 1), listOf(count(SET_UP), count(WHICH_ROCKET)))
    }

    /** As Device Manager says of it: treated as new the next time it connects. */
    @Test
    fun aForgottenBoard_isSetUpAgainAtItsNextConnect() {
        val board = connect("BOARD1")
        showQuestions(board)
        compose.onNodeWithText("Skip").performClick()
        known.forget("BOARD1")
        show {}
        showQuestions(board)
        assertEquals(0, count(SET_UP))

        showQuestions(connect("BOARD1"))
        assertEquals(1, count(SET_UP))
    }

    /** What the board is, what its ID is for, and what the rocket picked for it does to it: all before Save. */
    @Test
    fun theSetupSheet_saysWhatSaveDoes() {
        pyroRocket("Atlas")
        val board = connect("BOARD1")
        board.saysItIs("Bench 2", fcBoard = "M2")
        showQuestions(board, inUse = setOf(7))
        assertEquals(1, count("New Beetle"))
        assertEquals("Bench 2", field("Name"))
        assertEquals(
            1,
            count("1–254, unique within your network. With transmit slots on, each board gets its own slot."),
        )
        fill("Board ID", "7")
        assertEquals(1, count("Another board on this network uses ID 7"))

        // Nothing is picked for the user.
        assertEquals(1, count("The rocket this board flies in."))
        compose.onNodeWithText("Save").assertIsNotEnabled()
        compose.onNodeWithText("Atlas").performScrollTo().performClick()
        assertEquals(1, count("The rocket this board flies in. $ATLAS_NOW"))
        assertNull(store.rocketOfBoard("BOARD1"))
        compose.onNodeWithText("Save").performClick()
        assertEquals("Atlas", store.rocketOfBoard("BOARD1")?.name)
        assertEquals(listOf(7, true), known.device("BOARD1")!!.let { listOf(it.rocketID, it.provisioned) })
    }

    /** It starts on that one, and Skip leaves it there. */
    @Test
    fun theSetupSheetOfABoardInARocket_keepsItsRocket() {
        rocket("Atlas", board = "BOARD1")
        rocket("Borealis")
        showQuestions(connect("BOARD1"))
        assertEquals(1, count("The rocket this board flies in. TR-R-BOARD1 flies in this rocket now."))
        compose.onNodeWithText("Skip").performClick()
        assertEquals(listOf("Atlas", 2), listOf(store.rocketOfBoard("BOARD1")?.name, store.rockets.value.size))
    }

    /** The board is connected, and takes no settings until its flight computer is on. */
    @Test
    fun withTheFlightComputerOff_aRocketsSettingsAreSentLater() {
        pyroRocket("Atlas")
        val board = connect("BOARD1")
        board.telemetry(railOn = false)
        for (question in listOf(SET_UP, WHICH_ROCKET)) {
            showQuestions(board)
            assertEquals(1, count(question))
            compose.onNodeWithText("Atlas").performScrollTo().performClick()
            assertEquals(question, 1, count("The rocket this board flies in. $ATLAS_LATER"))
            known.markProvisioned("BOARD1")
        }
    }

    /** While there are no rockets it is what is picked, and goes by the board's name until it is given its own. */
    @Test
    fun aNewRocketInTheSetupSheet_isCalledAsTheBoardIs() {
        val board = connect("BOARD1")
        showQuestions(board)
        assertEquals(
            1,
            count(
                "The rocket this board flies in. The board's settings, pyro channels included, are read into the new " +
                    "rocket now.",
            ),
        )
        assertEquals("TR-R-BOARD1", field("Rocket name"))
        fill("Name", "Bench 2")
        assertEquals("Bench 2", field("Rocket name"))
        fill("Rocket name", "Comet")
        fill("Name", "Bench 3")
        assertEquals("Comet", field("Rocket name"))
        compose.onNodeWithText("Save").performClick()
        assertEquals("Comet", store.rocketOfBoard("BOARD1")?.name)
        assertEquals("Bench 3", known.device("BOARD1")?.name)
    }

    @Test
    fun aBaseStation_isSetUpWithoutARocket() {
        rocket("Atlas")
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation()
        showQuestions(station)
        assertEquals(listOf(1, 0, 0), listOf(count("Set up this device"), count("Board ID"), count("Atlas")))
        compose.onNodeWithText("Save").performClick()
        assertEquals(true, known.device("STATION")?.provisioned)
        assertNull(store.rocketOfBoard("STATION"))
    }

    /** As far as the app knows.  "Unassigned" is no answer to it, and nothing is picked for the user. */
    @Test
    fun whichRocket_saysWhyItAsks() {
        known.markProvisioned("BOARD1")
        store.moveBoard("BOARD1", pyroRocket("Atlas"))
        store.unassignBoard("BOARD1")
        showQuestions(connect("BOARD1"))
        assertEquals(listOf(1, 0), listOf(count(WHICH_ROCKET), count("Unassigned")))
        assertEquals(
            1,
            count("Last in Atlas. Put it back to use Atlas's settings, or in a new rocket to keep the ones on the board."),
        )
        compose.onNodeWithText("Fly here").assertIsNotEnabled()
        compose.onNodeWithText("Atlas").performScrollTo().performClick()
        assertEquals(1, count("The rocket this board flies in. $ATLAS_NOW"))
        assertNull(store.rocketOfBoard("BOARD1"))
        compose.onNodeWithText("Fly here").performClick()
        assertEquals("Atlas", store.rocketOfBoard("BOARD1")?.name)
        assertEquals(0, count(WHICH_ROCKET))

        store.unassignBoard("BOARD1", UnassignReason.ERASED)
        assertEquals(
            1,
            count(
                "This board's flight computer has no stored settings: it was erased or replaced. Put it back in Atlas " +
                    "to send it Atlas's settings.",
            ),
        )
    }

    @Test
    fun whichRocket_ofABoardThatWasInNone_saysWhatThatMeans() {
        known.markProvisioned("BOARD1")
        rocket("Atlas")
        showQuestions(connect("BOARD1"))
        assertEquals(1, count(WHICH_ROCKET))
        assertEquals(1, count(NO_ROCKET))
    }

    @Test
    fun aRocketThatIsDeletedOnceItWasPicked_isNoAnswer() {
        known.markProvisioned("BOARD1")
        val atlas = rocket("Atlas")
        rocket("Borealis")
        showQuestions(connect("BOARD1"))
        compose.onNodeWithText("Atlas").performScrollTo().performClick()
        compose.onNodeWithText("Fly here").assertIsEnabled()
        store.deleteRocket(atlas)
        assertEquals(1, count("Choose…"))
        compose.onNodeWithText("Fly here").assertIsNotEnabled()
    }

    // ── The rocket it flies in ───────────────────────────────────────────

    /** Its own, not the active one.  Before it has said which board it is, there is nothing to say of it. */
    @Test
    fun theDashboard_leadsWithTheBoardsRocket() {
        store.setActive(rocket("Borealis"))
        val board = Board("BOARD1")
        syncer.attach(board.session, store)
        showDashboard(board)
        assertEquals(listOf(1, 0), listOf(count("Identifying board…"), count("Current Rocket", substring = true)))

        board.reports()
        board.saysItIs("Bench 2", fcBoard = "M2")
        assertEquals(
            listOf(0, 1, 1, 1),
            listOf(
                count("Identifying board…"), count("Current Rocket: Unassigned ›"),
                count("Choose the rocket this board flies in."), count("Bench 2 · Beetle"),
            ),
        )
        assertEquals("what is not set is not 0", 1, count("Network — · Board ID — · fw —"))
        assertEquals("said once", 0, count(SyncState.NeedsRocket(null).text!!))

        store.moveBoard("BOARD1", rocket("Atlas"))
        assertEquals(
            listOf(1, 0, 1),
            listOf(
                count("Current Rocket: Atlas ›"), count("Choose the rocket this board flies in."), count("Bench 2 · Beetle"),
            ),
        )
        assertEquals(0, count("Borealis", substring = true))
    }

    @Test
    fun theDashboard_saysHowTheRocketsSettingsStand() {
        rocket("Atlas", board = "BOARD1")
        val board = connect("BOARD1")
        board.reportsTheRest()
        showDashboard(board)
        assertEquals(1, count("This board has the rocket's settings"))
    }

    /** The fins are moved within the rocket's limits. */
    @Test
    fun theServoTest_needsARocket() {
        val atlas = rocket("Atlas")
        showDashboard(connect("BOARD1"))
        if (currentEdition == AppEdition.STORE) return assertEquals(0, count("Servo test"))
        compose.onNodeWithText("Servo test").performScrollTo().assertIsNotEnabled()
        store.moveBoard("BOARD1", atlas)
        compose.waitForIdle()
        compose.onNodeWithText("Servo test").assertIsEnabled()
    }

    /** Nothing of a rocket's is shown until it is in one, and there it is picked.  They don't need its flight computer. */
    @Test
    fun theSettingsOfABoardInNoRocket_areItsOwn() {
        rocket("Atlas")
        val board = connect("BOARD1")
        showAllSettings(board)
        for (on in listOf(false, true)) {
            board.telemetry(railOn = on)
            assertEquals(listOf(1, 1), listOf(count(WHICH_ROCKET), count(NO_ROCKET)))
            assertEquals(listOf("Calibration", "Radio", "Network", "Firmware"), SECTIONS.filter { count(it) > 0 })
            assertEquals(if (on) 0 else 1, count("Power on the board to run calibrations."))
        }

        compose.onNodeWithText("Choose rocket…").performClick()
        compose.onNodeWithText("Atlas").performClick()
        compose.onNodeWithText("Fly here").performClick()
        assertEquals("Atlas", store.rocketOfBoard("BOARD1")?.name)
        assertEquals(0, count(NO_ROCKET))
        // The update is on the dashboard, except where the settings can't be shown.
        assertEquals(SECTIONS - "Firmware", SECTIONS.filter { count(it) > 0 })
    }

    @Test
    fun aChange_saysWhichOtherBoardsAreSentIt() {
        knows("BOARD2", "Bench 2", fcBoard = "M2")
        val atlas = rocket("Atlas", board = "BOARD1")
        store.moveBoard("BOARD2", atlas)
        showAllSettings(connect("BOARD1"))
        val note = "Saved to Atlas. Also sent to Bench 2 when it next connects."
        // Which a Beetle has none of.
        if (currentEdition == AppEdition.DEV) compose.onNodeWithText("GoPro").performScrollTo().performClick()
        assertEquals(0, count(note))
        compose.onNodeWithText("Manual").performScrollTo().performClick()
        assertEquals(1, count(note))

        store.moveBoard("BOARD2", rocket("Borealis"))
        assertEquals(0, count(note))
    }

    /** What the rocket would refuse is sent to none; and what was changed in one rocket is not said of the next. */
    @Test
    fun aChange_isSaidToBeSent_onlyWhereItIs() {
        if (currentEdition == AppEdition.STORE) return
        knows("BOARD2", "Bench 2", fcBoard = "V10")
        val atlas = rocket("Atlas", board = "BOARD1")
        store.moveBoard("BOARD2", atlas)
        showAllSettings(connect("BOARD1"))
        type("Frequency Hz", "30")
        assertEquals(0, count("Saved to ", substring = true))
        type("Frequency Hz", "50")
        assertEquals(1, count("Saved to Atlas. Also sent to Bench 2 when it next connects."))

        val borealis = rocket("Borealis")
        for (board in listOf("BOARD2", "BOARD1")) store.moveBoard(board, borealis)
        assertEquals(0, count("Saved to ", substring = true))
    }

    /** Its radio is its own: the active rocket is none of its business. */
    @Test
    fun theSettingsOfABaseStation_doNotNeedARocket() {
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation()
        showAllSettings(station)
        assertEquals(listOf(1, 1), listOf(count("Active Rocket"), count("None selected")))
        assertEquals(listOf("Network"), SECTIONS.filter { count(it) > 0 })

        store.setActive(rocket("Atlas"))
        assertEquals(listOf(0, 1), listOf(count("None selected"), count("Atlas")))
        assertEquals("the landing prediction's", listOf("Recovery", "Network"), SECTIONS.filter { count(it) > 0 })
    }

    /** They are what the board last took over Bluetooth, so not what it is still owed. */
    @Test
    fun theTilesOfABoardHeardOverTheRadio_areItsRockets_onceItHasThem() {
        knows("BOARD1", "Bench 2", fcBoard = "V10")
        store.moveBoard("BOARD1", pyroRocket("Atlas"))
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation(NETWORK)
        station.hears(boardId = 1, name = "Bench 2")
        showDashboard(station)
        assertEquals(listOf(4, 0), listOf(count("Trigger unknown"), count("1.0s after apogee")))
        store.delivered("BOARD1", setOf(ConfigGroup.PYRO))
        assertEquals(listOf(0, 1), listOf(count("Trigger unknown"), count("1.0s after apogee")))
    }

    // ── Guidance ─────────────────────────────────────────────────────────

    /** A rocket's settings don't come over the radio, and it need not be the active rocket that is followed. */
    @Test
    fun theDashboardOfABaseStation_saysNothingOfTheActiveRocketsGuidance() {
        val atlas = rocket("Atlas", board = "BOARD1")
        store.edit(atlas) { it.copy(guidanceEnabled = true) }
        showDashboard(connect("BOARD1"))
        // The store edition shows no fin control.
        assertEquals(if (currentEdition == AppEdition.STORE) 0 else 1, count("Guidance unverified", substring = true))

        store.setActive(atlas)
        showDashboard(Board("STATION", BleDeviceType.BASE_STATION).also { it.telemetry() })
        assertEquals(0, count("Guidance unverified", substring = true))
    }

    /** Of two boards only one is synced, so the other's rocket can stay without the setting: off is only the default. */
    @Test
    fun guidance_isComparedOnceTheRocketHasTheSetting() {
        val atlas = rocket("Atlas", board = "BOARD1")
        val board = Board("BOARD1")
        connect("BOARD2")
        board.reports()
        board.reportsTheRest(guidance = true)
        val differs = "Guidance is ON on this board, OFF in the rocket's settings"
        showDashboard(board)
        assertEquals(0, count(differs, substring = true))
        store.edit(atlas, own = setOf(ConfigGroup.GUIDANCE)) { it }
        assertEquals(if (currentEdition == AppEdition.STORE) 0 else 1, count(differs, substring = true))
    }

    // ── Pyro ─────────────────────────────────────────────────────────────

    /**
     * A board whose channel 1 lights a stage, and that has not reported that
     * channel's limits.  The rocket has a max tilt since launch of its own.
     */
    private fun stagingBoard(): Board {
        val board = Board("BOARD1")
        val atlas = rocket("Atlas", board = "BOARD1")
        store.edit(atlas) { it.copy(pyro1MaxTiltEverDeg = 70) }
        store.delivered("BOARD1", setOf(ConfigGroup.PYRO))
        syncer.attach(board.session, store)
        board.reports(pyro = """"p1e":true,"p1m":2,"p1v":1.5,"p1t":25""")
        assertEquals(atlas, syncer.matchedRocketId.value)
        assertNull(syncer.matchedPyroRocketId.value)
        return board
    }

    /** The delay, then the max tilt since launch and when it fires. */
    private fun delayAndTilts() =
        listOf(field("Delay"), field("Max tilt since launch (°)"), field("Max tilt when it fires (°)"))

    @Test
    fun thePyroFields_waitForTheLimits() {
        val board = stagingBoard()
        showSettings(board)
        assertEquals("the other settings are there", 1, count("IMU Mounting"))
        assertEquals(1, count(READING))
        assertEquals(0, count("Pyro Channel 1"))
        assertEquals(listOf(null, null, null), delayAndTilts())

        board.reportsLimits(tilt = 50)
        assertEquals(listOf("1.50", "50", "25"), delayAndTilts())
        assertEquals(0, count(READING))
    }

    /** Firmware from before they were reported: the rocket keeps its own. */
    @Test
    fun thePyroFields_openOnceTheWaitForTheLimitsIsOver() {
        val board = stagingBoard()
        showSettings(board)
        repeat(3) {
            assertEquals(1, count(READING))
            assertEquals(listOf(null, null, null), delayAndTilts())
            nowMs += 1_250
            board.telemetry()
        }
        assertEquals(listOf("1.50", "70", "25"), delayAndTilts())
    }

    // ── A board that sends a file ────────────────────────────────────────

    /** It reads no commands meanwhile, so the servos can't be moved, only stopped. */
    @Test
    fun theServos_waitWhileTheBoardSendsAFile() {
        val board = Board("BOARD1")
        rocket("Atlas", board = "BOARD1")
        syncer.attach(board.session, store)
        board.reports()
        show { ServoTestScreen(board.session, syncer, store, onBack = {}) }
        compose.onNodeWithText("Center All").performScrollTo().assertIsEnabled()
        board.sendsPiece(0)
        assertEquals(1, count(DeviceSession.SENDS_FILE_TEXT))
        compose.onNodeWithText("Center All").assertIsNotEnabled()
        board.sendsPiece(4, last = true)
        assertEquals(0, count(DeviceSession.SENDS_FILE_TEXT))
        compose.onNodeWithText("Center All").assertIsEnabled()

        showSettings(board)
        if (currentEdition == AppEdition.STORE) return assertEquals(0, count("+10°"))
        compose.onNodeWithText("+10°").performScrollTo().assertIsEnabled()
        board.sendsPiece(0)
        assertEquals(1, count(DeviceSession.SENDS_FILE_TEXT))
        compose.onNodeWithText("+10°").assertIsNotEnabled()
        compose.onNodeWithText("Stop").assertIsEnabled()
    }

    /** The app gave the download up, and the board goes on sending the file. */
    @Test
    fun afterADownloadThatFailed_filesWaitsForTheEndOfTheFile() {
        val board = Board("BOARD1")
        board.reports()
        board.lists("""[{"name":"flight.bin","size":2000}]""")
        show { FilesScreen(board.device, scope) }
        val download = compose.onNodeWithContentDescription("Download")
        download.performClick()
        board.sendsPiece(0)
        assertEquals(1, count("Downloading flight.bin..."))
        assertEquals(0, count(DeviceSession.SENDS_FILE_TEXT))
        board.sendsPiece(8)
        assertEquals(1, count("Download failed: Incomplete"))
        assertEquals(1, count(DeviceSession.SENDS_FILE_TEXT))
        download.assertIsNotEnabled()

        board.sendsPiece(12, last = true)
        assertEquals(0, count(DeviceSession.SENDS_FILE_TEXT))
        download.assertIsEnabled()
    }

    // ── The other settings ───────────────────────────────────────────────

    /** The flight computer is sent 16 bits.  The store edition shows no servo settings. */
    @Test
    fun aServoBias_isKeptWithinWhatItIsSentAs() {
        val board = Board("BOARD1")
        val atlas = rocket("Atlas", board = "BOARD1")
        syncer.attach(board.session, store)
        board.reports()
        showSettings(board)
        if (currentEdition == AppEdition.STORE) return assertNull(field("Bias 1"))
        for (n in 1..4) type("Bias $n", if (n % 2 == 0) "-40000" else "40000")
        val settings = store.settingsOf(atlas)!!
        assertEquals(
            listOf(32767, -32768, 32767, -32768),
            listOf(settings.servoBias1, settings.servoBias2, settings.servoBias3, settings.servoBias4),
        )
        assertEquals("32767", field("Bias 1"))
    }

    /**
     * The reason why a setting is not sent names the field to change, and that
     * is there wherever the reason is: with or without angle control, and with
     * guidance under either law.
     */
    @Test
    fun theFieldsThatAReasonNames_areOnTheScreen() {
        val atlas = rocket("Atlas", board = "BOARD1")
        showSettings(connect("BOARD1"))
        if (currentEdition == AppEdition.STORE) return assertNull(field("Kp"))
        fun waypoint(time: Float = 0f, angle: Float = 0f) = listOf(ProfileRollWaypoint(timeSeconds = time, angleDeg = angle))
        val refused = listOf<(RocketProfile) -> RocketProfile>(
            { it.copy(servoHz = 30) }, { it.copy(servoMaxUs = 1000) }, { it.copy(finTravelDeg = 0f) },
            { it.copy(pidKp = -1f) }, { it.copy(pidMaxCmd = 0f) },
            { it.copy(rateCapDps = 0f) }, { it.copy(kpAngle = 0f) }, { it.copy(integralSepThreshold = -1f) },
            { it.copy(rollMinSpeedMps = -1f) },
            { it.copy(rollWaypoints = waypoint(time = -1f)) }, { it.copy(rollWaypoints = waypoint(angle = 800f)) },
            { it.copy(pnNavGain = 0f) }, { it.copy(pnTargetAltM = 0f) }, { it.copy(pnKpPos = 0f) }, { it.copy(pnKdVel = 0f) },
            { it.copy(pnMaxAccel = 0f) }, { it.copy(pnAccelToFin = 0f) }, { it.copy(pnMaxFinDeg = 0f) },
            { it.copy(pnMinSpeed = -1f) },
            { it.copy(antennaOffsetKnown = true, antennaXMm = 3000) },
        )
        val modes = listOf<(RocketProfile) -> RocketProfile>(
            { it.copy(useAngleControl = false) }, { it.copy(useAngleControl = true) },
            { it.copy(guidanceEnabled = true, pnGuidanceLaw = 0) }, { it.copy(guidanceEnabled = true, pnGuidanceLaw = 1) },
        )
        val before = store.settingsOf(atlas)!!
        val named = modes.flatMap { mode ->
            refused.flatMap { change ->
                store.edit(atlas) { change(mode(before)) }
                val settings = store.settingsOf(atlas)!!
                val group = ConfigGroup.entries.single { SettingsLimits.refuses(it, settings) }
                assertEquals(1, count(SettingsLimits.refusedText(group, settings)!!))
                val labels = compose.onAllNodes(hasSetTextAction()).fetchSemanticsNodes()
                    .flatMap { it.config[SemanticsProperties.Text] }.map { it.text }
                fieldsIn(SettingsLimits.refusal(group, settings)!!).onEach { name ->
                    val state =
                        settings.run { "guidance $guidanceEnabled, angle control $useAngleControl, law $pnGuidanceLaw" }
                    assertTrue("$name with $state", labels.any { it.startsWith(name) })
                }
            }
        }
        // Every field that a reason of the shared table names.
        val cases = JSONObject(File(System.getProperty("tr.appBehaviorFixtures")!!, "settings_limits.json").readText())
            .getJSONArray("cases")
        assertEquals(
            (0 until cases.length()).map { cases.getJSONObject(it) }.filterNot { it.isNull("reason") }
                .flatMap { fieldsIn(it.getString("reason")) }.toSet(),
            named.toSet(),
        )
    }

    private fun fieldsIn(reason: String): List<String> = FIELD_NAME.findAll(reason).map { it.value }.toList()

    /**
     * With servo control off they do nothing, and are locked.  A value that the
     * rocket would refuse can be changed all the same: its red line asks for it.
     */
    @Test
    fun withServoControlOff_onlyWhatTheRocketWouldRefuseCanBeChanged() {
        val atlas = rocket("Atlas", board = "BOARD1")
        showSettings(connect("BOARD1"))
        if (currentEdition == AppEdition.STORE) return assertNull(field("Kp"))
        fun waypoint(angle: Float) = listOf(ProfileRollWaypoint(timeSeconds = 0f, angleDeg = angle))
        // One of each section that a rocket would refuse values of.
        val refused = mapOf<String, (RocketProfile) -> RocketProfile>(
            "Kp" to { it.copy(pidKp = -1f) },
            "Activation Speed m/s" to { it.copy(rollMinSpeedMps = -1f) },
            "Frequency Hz" to { it.copy(servoHz = 500) },
            "Angle °" to { it.copy(rollWaypoints = waypoint(angle = 800f)) },
            "Max Fin °" to { it.copy(pnMaxFinDeg = 0f) },
        )
        store.edit(atlas) { it.copy(guidanceEnabled = true, rollWaypoints = waypoint(angle = 90f)) }
        assertEquals(refused.keys.toList(), refused.keys.filter(::takesATap))
        store.edit(atlas) { it.copy(servoControlEnabled = false) }
        val off = store.settingsOf(atlas)!!
        assertEquals(emptyList<String>(), refused.keys.filter(::takesATap))
        for ((label, change) in refused) {
            store.edit(atlas) { change(off) }
            assertEquals(listOf(label), refused.keys.filter(::takesATap))
        }

        // Of two that it would refuse, the first is put right: it is locked, and the other one keeps the keyboard.
        store.edit(atlas) { off.copy(pidKp = -1f, servoHz = 500) }
        fill("Kp", "0.5")
        assertTrue(takesATap("Frequency Hz"))
        assertEquals(0.5f, store.settingsOf(atlas)?.pidKp)
        // Then the last: no other field of its section takes what is typed next.
        fill("Frequency Hz", "50")
        assertEquals(listOf(false, false), listOf("Fin Travel °", "Kp").map(::takesATap))
        assertEquals(50, store.settingsOf(atlas)?.servoHz)
    }

    /** Whether the field [label] can be typed in after a tap on it. */
    private fun takesATap(label: String): Boolean {
        val node = compose.onNode(hasText(label) and hasSetTextAction())
        node.performScrollTo().performClick()
        compose.waitForIdle()
        return node.fetchSemanticsNode().config[SemanticsProperties.Focused]
    }

    /** What the board can't take now is owed, and goes when it can. */
    @Test
    fun sendAll_isThereWithTheFlightComputerOff_onceTheBoardIsMatched() {
        val board = Board("BOARD1")
        val atlas = rocket("Atlas", board = "BOARD1")
        syncer.attach(board.session, store)
        board.telemetry(railOn = false)
        showSettings(board)
        assertEquals(0, count(SEND_ALL))

        board.reports()
        assertEquals(atlas, syncer.matchedRocketId.value)
        assertEquals(1, count(SEND_ALL))
        board.telemetry(railOn = false)
        compose.onNodeWithText(SEND_ALL).performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(store.ownedBy(atlas), store.owedTo("BOARD1"))
        assertEquals(1, count("Power on the rocket to send: ", substring = true))
    }

    /** The line about the write names Send All, so it is there for a board that reports everything, too. */
    @Test
    fun sendAll_isThereAfterAWriteThatFailed() {
        val board = Board("BOARD1")
        val atlas = rocket("Atlas", board = "BOARD1")
        syncer.attach(board.session, store)
        board.reports()
        board.reportsTheRest()
        showSettings(board)
        assertEquals(1, count("This board has the rocket's settings"))
        assertEquals(0, count(SEND_ALL))

        board.refuses(BleCommandId.CAMERA_CONFIG)
        store.edit(atlas) { it.copy(cameraType = 1) }
        assertEquals(1, count("The board did not take: Camera.", substring = true))
        assertEquals(1, count(SEND_ALL))
        board.refuses(null)
        compose.onNodeWithText(SEND_ALL).performScrollTo().performClick()
        assertEquals(1, count("Sending the rocket's settings to this board: ", substring = true))
        assertEquals(0, count(SEND_ALL))
    }

    private companion object {
        const val NO_ROCKET_HERE = "No rocket here yet. Connect a board that is in a rocket, or follow one through the " +
            "base station, to run its checklist."
        const val READING = "Reading this board's settings..."
        const val SEND_ALL = "Send All Settings to Board"
        const val SET_UP = "New Flight Computer"
        const val WHICH_ROCKET = "Which rocket is Board ARD1 in?"

        const val NO_ROCKET = "No settings are read from or sent to this board until it is in a rocket. It keeps the " +
            "ones it has now, pyro channels included."
        val SECTIONS = listOf(
            "Current Rocket", "Recovery", "Calibration", "Radio", "Network", "Firmware", "IMU Mounting", "IMU Logging Rate",
            "Pyro Channel 1",
        )

        /** What [pyroRocket] does to a board that takes settings now. */
        const val ATLAS_NOW = "Atlas's settings are sent to the board now: Pyro. Pyro: CH1 1.0s after apogee, CH2 off, " +
            "CH3 off, CH4 off. Anything not set on Atlas is read from the board."
        val ATLAS_LATER = ATLAS_NOW.replace("the board now", "the board the next time it is connected and powered on")

        /** A field in a reason: words with a capital letter, but not a unit after a number. */
        val FIELD_NAME = Regex("""(?<!\d )[A-Z][\w→-]+(?: [A-Z][\w→-]+)*""")
    }
}
