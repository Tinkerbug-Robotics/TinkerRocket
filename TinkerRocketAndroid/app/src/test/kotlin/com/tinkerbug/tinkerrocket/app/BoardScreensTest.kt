package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onLast
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.TinkerRocketTheme
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.ChecklistId
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.MagCalData
import com.tinkerbug.tinkerrocket.session.ProfileRollWaypoint
import com.tinkerbug.tinkerrocket.session.PyroRocket
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.SettingsLimits
import com.tinkerbug.tinkerrocket.session.TransferLaunchRisk
import com.tinkerbug.tinkerrocket.session.UnassignReason
import java.io.File
import kotlin.coroutines.CoroutineContext
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.CoroutineScope
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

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

    /** The checklist that the dashboard's line opened, which it keeps. */
    private var opened: ChecklistId? by mutableStateOf(null)

    /** The checklist as the dashboard opens it: by a tap on [board]'s line. */
    private fun openPreflight(board: Board) {
        opened = null
        show {
            opened?.let { PreflightChecklistScreen(it, links, preflight, store, syncer, scope, onBack = {}) }
                ?: ChecklistOfBoard(board.session, links, preflight, store, syncer, scope, onOpen = { opened = it })
        }
        compose.onNodeWithText("Checklist", substring = true).performClick()
        compose.waitForIdle()
    }

    private fun showLine(board: Board) = show {
        ChecklistOfBoard(board.session, links, preflight, store, syncer, scope, onOpen = {})
    }

    /**
     * What is asked about [active] and the ones connected [beside] it; moves
     * are made on [moves], and the board IDs [inUse] are other boards'.
     */
    private fun showQuestions(
        active: Board, vararg beside: Board, moves: CoroutineScope = scope, inUse: Set<Int> = emptySet(),
        appNetwork: Int = 0,
    ) = show {
        BoardQuestions(
            connected = listOf(active, *beside).map { it.device }, active = active.device, syncer = syncer, rockets = store,
            knownDevices = known, appNetworkId = appNetwork, fleetScope = moves,
            rocketIdsInUse = { network, _ -> if (network == appNetwork) inUse else emptySet() },
            networkName = "Test Field",
        )
    }

    /** With everything the dashboard's gear gives it; [beside]: what else is connected directly. */
    private fun showAllSettings(board: Board?, vararg beside: Board, station: Board? = null) {
        val network = AppNetworkStore(ApplicationProvider.getApplicationContext())
        show {
            SettingsScreen(
                store, syncer, scope, board?.session, station?.session, network, known,
                onOpenFirmware = {}, onOpenAccelCal = {}, onOpenMagCal = {}, onOpenGyroCal = {},
                links = listOfNotNull(board, *beside).associate { it.unitId to it.session },
            )
        }
    }

    // ── Pre-flight ───────────────────────────────────────────────────────

    /**
     * Two flight computers are connected directly, and only one of them is
     * synced.  The other's checklist is its own rocket's, and its settings
     * step waits, though the synced one's is done: it says which one is.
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

        openPreflight(synced)
        assertEquals(1, count("Atlas"))
        assertEquals(1, count("All 1 steps complete"))
        openPreflight(other)
        assertEquals(1, count("Borealis"))
        assertEquals(0, count("Atlas"))
        assertEquals(1, count("0 of 1 steps done"))
        assertEquals(1, count(ARD1_IS_SYNCED))
        assertEquals(0, count(READING))

        showLine(synced)
        assertEquals(1, count("Checklist complete", substring = true))
        showLine(other)
        assertEquals(1, count("Checklist 0/1", substring = true))
    }

    /**
     * The one that is not synced names the one that is, as My Devices has it: a
     * new name waits there until the board has taken it.  It says so wherever
     * its own state is shown.
     */
    @Test
    fun aBoardThatIsNotSynced_saysWhichOneIs() {
        val synced = Board("BOARD1")
        val other = Board("BOARD2")
        rocket("Borealis", board = "BOARD2")
        other.reports()
        fun says(name: String) =
            assertEquals(1, count("Not synced while $name is. Tap this board's rocket on the dashboard to sync it."))
        show { SyncStateLine(rememberSyncState(syncer, other.session, known)) }
        assertEquals("none is synced", 1, count(READING))
        val reading = compose.onNodeWithText(READING).color()

        syncer.attach(synced.session, store)
        says("TR-R-BOARD1")
        synced.reports()
        says("Board ARD1")
        assertEquals(reading, compose.onNodeWithText(ARD1_IS_SYNCED).color())
        knows("BOARD1", "Bench 2", "M3")
        says("Bench 2")
        known.setName("Bench 3", "BOARD1", pusher = null)
        says("Bench 3")

        showDashboard(other)
        says("Bench 3")
        showAllSettings(other, synced)
        says("Bench 3")
        show { ServoTestScreen(other.session, syncer, store, onBack = {}, knownDevices = known) }
        says("Bench 3")
        openPreflight(other)
        says("Bench 3")
    }

    /** That is one that is connected.  A base station has no state, nor is it what a flight computer waits for. */
    @Test
    fun onlyAConnectedFlightComputer_saysThatAnotherOneIsSynced() {
        val synced = Board("BOARD1")
        val connected = Board("BOARD2")
        val gone = Board("BOARD3").also { it.session.close() }
        val station = Board("BASE1", BleDeviceType.BASE_STATION)
        syncer.attach(synced.session, store)
        var states = emptyList<SyncState>()
        show { states = listOf(connected, gone, station).map { rememberSyncState(syncer, it.session, known) } }
        assertEquals(listOf(SyncState.OtherBoard("TR-R-BOARD1"), SyncState.Reading, SyncState.Idle), states)

        synced.saysItIsABaseStation()
        compose.waitForIdle()
        assertEquals(listOf(SyncState.Reading, SyncState.Reading, SyncState.Idle), states)
    }

    @Test
    fun aBoardInNoRocket_hasNoChecklist() {
        store.setActive(rocket("Atlas"))
        val board = Board("BOARD1")
        showLine(board)
        assertEquals("it has not said which board it is", 0, count("Preflight", substring = true))

        board.reports()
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
        showLine(station)
        assertEquals("it hears none yet", 0, count("Preflight", substring = true))

        station.hears(boardId = 2, name = "Bench 2")
        openPreflight(station)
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

    /** That took it out of its rocket, and it is still connected. */
    @Test
    fun aForgottenBoard_isNotAskedForItsRocket() {
        val board = connect("BOARD1")
        showQuestions(board)
        compose.onNodeWithText("Skip").performClick()
        compose.waitForIdle()
        known.forget("BOARD1")
        store.unassignBoard("BOARD1")
        assertEquals(listOf(0, 0), listOf(count(SET_UP), count(WHICH_ROCKET)))
    }

    /**
     * Its base station and its owner's other boards are there: it is moved only
     * when the user has said so, and Save waits for that.  Its ID goes with the
     * network, unless the user has typed one.
     */
    @Test
    fun aBoardOnAnotherNetwork_isMovedOnlyWhenPicked() {
        for ((moves, typed, network, boardId) in listOf(
            listOf(false, null, 7, 1), listOf(true, null, 5, 2), listOf(true, "9", 5, 9),
        )) {
            val unitId = "BOARD$moves$typed"
            val board = connect(unitId)
            board.saysItIs("Bench 2", fcBoard = "M2", network = 7, boardId = 1)
            known.deviceDidReportIdentity(unitId, "Bench 2", BleDeviceType.ROCKET, 7, 1, null)
            showQuestions(board, inUse = setOf(1), appNetwork = 5)
            assertEquals(1, count(NetworkCopy.moveFooter(isBaseStation = false, from = 7)))
            compose.onNodeWithText("New rocket").performScrollTo().performClick()
            compose.onNodeWithText("Save & Connect").assertIsNotEnabled()
            typed?.let { fill("Board ID", it as String) }
            // Changing one's mind about it leaves nothing behind.
            for (pick in listOf(!(moves as Boolean), moves)) {
                compose.onNodeWithText(if (pick) "Move to Test Field · 5" else "Stay on ID 7")
                    .performScrollTo().performClick()
            }
            compose.onNodeWithText("Save & Connect").performClick()
            compose.waitForIdle()
            assertEquals(
                "$moves $typed", listOf(network, boardId, true),
                known.device(unitId)!!.let { listOf(it.pendingNetworkID ?: it.networkID, it.rocketID, it.provisioned) },
            )
        }
    }

    @Test
    fun aBoardOnNoNetwork_isPutOnTheAppsWithoutAQuestion() {
        val board = connect("BOARD1")
        board.saysItIs("Bench 2", fcBoard = "M2")
        showQuestions(board, appNetwork = 5)
        assertEquals(1, count("Saving puts this device on network ID 5."))
        assertEquals(0, count("Stay on ID 0"))
        compose.onNodeWithText("New rocket").performScrollTo().performClick()
        compose.onNodeWithText("Save & Connect").performClick()
        compose.waitForIdle()
        assertEquals(5, known.device("BOARD1")!!.let { it.pendingNetworkID ?: it.networkID })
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
        assertEquals(1, count("1–254, unique within your network."))
        fill("Board ID", "7")
        assertEquals(1, count("Another board on this network uses ID 7"))

        // Nothing is picked for the user.
        assertEquals(1, count("The rocket this board flies in."))
        compose.onNodeWithText("Save & Connect").assertIsNotEnabled()
        compose.onNodeWithText("Atlas").performScrollTo().performClick()
        assertEquals(1, count("The rocket this board flies in. $ATLAS_NOW"))
        assertNull(store.rocketOfBoard("BOARD1"))
        compose.onNodeWithText("Save & Connect").performClick()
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

    /** A Beetle has no servos and no camera, and is not said to be sent anything for them: wherever it is given a rocket. */
    @Test
    fun whatARocketDoesToAConnectedBoard_goesByTheBoard() {
        store.edit(rocket("Atlas"), own = setOf(ConfigGroup.IMU_ORIENT, ConfigGroup.PID, ConfigGroup.CAMERA)) { it }
        val board = connect("BOARD1")
        board.saysItIs("Bench 2", fcBoard = "M2")
        val toItsSettings = {
            showAllSettings(board)
            compose.onNodeWithText("Choose rocket…").performScrollTo().performClick()
        }
        for ((question, ask) in listOf(
            "New Beetle" to { showQuestions(board) }, "Fly here" to { showQuestions(board) }, "Cancel" to toItsSettings,
        )) {
            ask()
            assertEquals(1, count(question))
            compose.onNodeWithText("Atlas").performScrollTo().performClick()
            assertEquals(question, 1, count("Atlas's settings are sent to the board now: IMU mounting. ", substring = true))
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
        compose.onNodeWithText("Save & Connect").performClick()
        assertEquals("Comet", store.rocketOfBoard("BOARD1")?.name)
        assertEquals("Bench 3", known.device("BOARD1")?.name)
    }

    @Test
    fun aBaseStation_isSetUpWithoutARocket() {
        rocket("Atlas")
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation()
        showQuestions(station)
        assertEquals(listOf(1, 0, 0), listOf(count("New Base Station"), count("Board ID"), count("Atlas")))
        compose.onNodeWithText("Save & Connect").performClick()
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
        assertEquals(1, count("$ERASED $BACK_IN_ATLAS"))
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

    /**
     * In none, that comes first; in one, its row has the name, and the card
     * leads the page again once the flight computer is off.  Never the active
     * rocket's.
     */
    @Test
    fun theDashboardOfABoardInNoRocket_leadsWithThat() {
        store.setActive(rocket("Borealis"))
        val board = Board("BOARD1")
        syncer.attach(board.session, store)
        showDashboard(board)
        assertEquals(listOf(1, 0), listOf(count("Waiting for telemetry…"), count("Current Rocket", substring = true)))

        board.reports()
        board.saysItIs("Bench 2", fcBoard = "M2")
        assertEquals(
            listOf(1, 1, 1),
            listOf(
                count("Current Rocket: Unassigned ›"), count("Choose the rocket this board flies in."),
                count("Bench 2 · Beetle"),
            ),
        )
        assertEquals("what is not set is not 0", 1, count("Network — · Board ID — · fw —"))
        assertEquals("said once", 0, count(SyncState.NeedsRocket(null).text!!))

        store.moveBoard("BOARD1", rocket("Atlas"))
        fun said() = listOf(count("Current Rocket", substring = true), count("Atlas  Bench 2"))
        assertEquals(listOf(0, 1), said())
        board.telemetry(railOn = false)
        assertEquals(listOf(1, 1), said())
        assertEquals(1, count("Current Rocket: Atlas ›"))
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

    /** A channel that is set stores them, and one is set in a rocket. */
    @Test
    fun aBoardWithNoPyroSettings_isToBeSetOnlyInARocket() {
        val board = Board("BOARD1").also { it.reports(); it.hasNoPyroSettings() }
        val setAChannel = "Flight computer has no deployment settings. Set a channel to store them."
        showDashboard(board)
        assertEquals(0, count(setAChannel))
        store.moveBoard("BOARD1", rocket("Atlas"))
        assertEquals(1, count(setAChannel))
        store.unassignBoard("BOARD1", UnassignReason.ERASED)
        assertEquals(0, count(setAChannel))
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
            assertEquals(listOf("Network", "Radio Link", "Calibration", "Firmware"), SECTIONS.filter { count(it) > 0 })
            open(RocketSettingsGroup.CALIBRATION)
            assertEquals(if (on) 0 else 1, count("Power on the board to run calibrations."))
            toFirstPage()
        }

        compose.onNodeWithText("Choose rocket…").performScrollTo().performClick()
        compose.onNodeWithText("Atlas").performClick()
        compose.onNodeWithText("Fly here").performClick()
        assertEquals("Atlas", store.rocketOfBoard("BOARD1")?.name)
        assertEquals(0, count(NO_ROCKET))
        assertEquals(SECTIONS, SECTIONS.filter { count(it) > 0 })
    }

    /** Also once the question about it was closed.  In a rocket since, it is a board like any other. */
    @Test
    fun theSettingsOfABoardThatWasErased_sayWhyItIsInNoRocket() {
        known.markProvisioned("BOARD1")
        val atlas = rocket("Atlas", board = "BOARD1")
        store.unassignBoard("BOARD1", UnassignReason.ERASED)
        val board = connect("BOARD1")
        showQuestions(board)
        compose.onNodeWithText("Not now").performClick()
        showAllSettings(board)
        assertEquals(listOf(1, 0), listOf(count("$ERASED $BACK_IN_ATLAS"), count(NO_ROCKET)))
        store.deleteRocket(atlas)
        assertEquals(listOf(1, 0), listOf(count(ERASED), count(NO_ROCKET)))

        store.moveBoard("BOARD1", rocket("Borealis"))
        store.unassignBoard("BOARD1")
        assertEquals(listOf(0, 1), listOf(count(ERASED, substring = true), count(NO_ROCKET)))
    }

    /** It said which it is before they were opened. */
    @Test
    fun theSettingsOfABoard_areItsRocketsFromTheFirstFrameOn() {
        rocket("Atlas", board = "BOARD1")
        val board = connect("BOARD1")
        compose.mainClock.autoAdvance = false
        showSettings(board)
        assertEquals(listOf(1, 1), listOf(count("Atlas"), count("Board ARD1")))
    }

    /** It names what its choice does to the board it was opened for. */
    @Test
    fun theDialogAboutABoardsRocket_goesWithTheBoard() {
        rocket("Atlas", board = "BOARD1")
        val board = connect("BOARD1")
        val other = Board("BOARD2").also { it.reports() }
        showAllSettings(board)
        compose.onNodeWithText("Change rocket…").performScrollTo().performClick()
        assertEquals(1, count("Board ARD1 flies in this rocket now."))
        showAllSettings(other)
        assertEquals(listOf(1, 0), listOf(count("Choose rocket…"), count("Cancel")))
    }

    @Test
    fun aChange_saysWhichOtherBoardsAreSentIt() {
        knows("BOARD2", "Bench 2", fcBoard = "M2")
        val atlas = rocket("Atlas", board = "BOARD1")
        store.moveBoard("BOARD2", atlas)
        showAllSettings(connect("BOARD1"))
        open(RocketSettingsGroup.SENSORS)
        val note = "Saved to Atlas. Also sent to Bench 2 when it next connects."
        // Which a Beetle has none of.
        if (currentEdition == AppEdition.DEV) {
            open(RocketSettingsGroup.CAMERA)
            compose.onNodeWithText("GoPro").performScrollTo().performClick()
            assertEquals(0, count(note))
            open(RocketSettingsGroup.SENSORS)
        }
        assertEquals(0, count(note))
        compose.onNodeWithText("Manual").performScrollTo().performClick()
        assertEquals(1, count(note))

        store.moveBoard("BOARD2", rocket("Borealis"))
        assertEquals(0, count(note))
    }

    /** One board is synced at a time: the one beside it does not get the change by itself. */
    @Test
    fun aChange_saysWhenAConnectedBoardIsSentIt() {
        knows("BOARD2", "Bench 2", fcBoard = "M2")
        knows("BOARD3", "Bench 3", fcBoard = "M2")
        val atlas = rocket("Atlas", board = "BOARD1")
        for (board in listOf("BOARD2", "BOARD3")) store.moveBoard(board, atlas)
        showAllSettings(connect("BOARD1"), beside = arrayOf(Board("BOARD2")))
        open(RocketSettingsGroup.SENSORS)
        compose.onNodeWithText("Manual").performScrollTo().performClick()
        assertEquals(
            1,
            count(
                "Saved to Atlas. Also sent to Bench 2 once you tap its rocket on the dashboard. Also sent to Bench 3 " +
                    "when it next connects.",
            ),
        )
    }

    /** What the rocket would refuse is sent to none; and what was changed in one rocket is not said of the next. */
    @Test
    fun aChange_isSaidToBeSent_onlyWhereItIs() {
        if (currentEdition == AppEdition.STORE) return
        knows("BOARD2", "Bench 2", fcBoard = "V10")
        val atlas = rocket("Atlas", board = "BOARD1")
        store.moveBoard("BOARD2", atlas)
        showAllSettings(connect("BOARD1"))
        open(RocketSettingsGroup.CONTROL)
        type("Frequency Hz", "30")
        assertEquals(0, count("Saved to ", substring = true))
        type("Frequency Hz", "50")
        assertEquals(1, count("Saved to Atlas. Also sent to Bench 2 when it next connects."))

        val borealis = rocket("Borealis")
        for (board in listOf("BOARD2", "BOARD1")) store.moveBoard(board, borealis)
        assertEquals(0, count("Saved to ", substring = true))
    }

    /** The top of the page says that it is only in memory. */
    @Test
    fun aChangeThatIsNotSaved_isNotSaidToBe() {
        knows("BOARD2", "Bench 2", fcBoard = "M2")
        val atlas = rocket("Atlas", board = "BOARD1")
        store.moveBoard("BOARD2", atlas)
        showAllSettings(connect("BOARD1"))
        open(RocketSettingsGroup.SENSORS)
        fillThePhone(atlas)
        compose.onNodeWithText("Manual").performScrollTo().performClick()
        assertEquals(0, count("Saved to ", substring = true))
        fillThePhone(atlas, full = false)
        store.saveAgain()
        assertEquals(1, count("Saved to Atlas. Also sent to Bench 2 when it next connects."))
    }

    /**
     * What the base station shares with its rockets, and in place of the rocket's
     * settings why they are not there.  No rocket is named, not that of the board
     * its radio follows either: that is on the dashboard.
     */
    @Test
    fun theSettings_withTheBaseStationOnly() {
        knows("BOARD2", "Main", fcBoard = "V10", boardId = 2)
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation(NETWORK)
        val borealis = rocket("Borealis")
        store.edit(borealis, own = ConfigGroup.entries.toSet()) { it }
        store.moveBoard("BOARD2", borealis)
        store.setActive(rocket("Atlas"))
        showAllSettings(null, station = station)
        assertEquals(1, count("No rocket is connected. Its settings change only over Bluetooth."))
        station.hears(boardId = 2, name = "Main")
        assertEquals(1, count("Heard over the radio. Its settings change only over Bluetooth."))
        assertEquals(listOf("Network", "Radio Link", "Firmware"), SECTIONS.filter { count(it) > 0 })
        assertEquals(emptyList<String>(), listOf("Atlas", "Borealis", "Main", "LoRa Telemetry").filter { count(it) > 0 })
    }

    /**
     * Both boards are on one page (user, 2026-12-28), and one that connects while
     * it is open comes onto it.  Only the base station changes the link: without
     * it the rocket's is shown, and why it stays.
     */
    @Test
    fun bothBoards_areOnOnePage() {
        rocket("Atlas", board = "BOARD1")
        val board = connect("BOARD1")
        board.says("""{"type":"config","lf":918.2,"lsf":8,"lbw":250.0,"lcr":5,"lpw":12,"lhd":true}""")
        var opened: DeviceSession? = null
        var station by mutableStateOf<Board?>(null)
        show {
            SettingsScreen(
                store, syncer, scope, board.session, station?.session,
                AppNetworkStore(ApplicationProvider.getApplicationContext()), known, onOpenFirmware = { opened = it },
            )
        }
        fun says(vararg texts: String) = texts.map { count(it) }
        // The network's row, the group and the firmware's.
        assertEquals(listOf(1, 3, 0), says(SettingsCopy.CONNECT_BASE_STATION, "Rocket", "Base Station"))
        assertEquals(listOf(1, 1, 1), says("918.20 MHz", "Fixed Channel", "LoRa Telemetry"))
        assertEquals(0, count("Frequency Hopping"))
        assertTrue(opens(RocketSettingsGroup.PYRO))

        val base = Board("STATION", BleDeviceType.BASE_STATION).also { it.saysItIsABaseStation(NETWORK) }
        base.says("""{"type":"config","lf":918.2,"lsf":8,"lbw":250.0,"lcr":5,"lpw":12,"lhd":true}""")
        station = base
        assertEquals(listOf(0, 3, 2), says(SettingsCopy.CONNECT_BASE_STATION, "Rocket", "Base Station"))
        assertEquals(listOf(1, 1, 1), says("918.20 MHz", "Frequency Hopping", "LoRa Telemetry"))
        assertTrue(opens(RocketSettingsGroup.PYRO))
        compose.onAllNodesWithText("Base Station").onLast().performScrollTo().performClick()
        assertSame(base.session, opened)
        compose.onAllNodesWithText("Rocket").onLast().performScrollTo().performClick()
        assertSame(board.session, opened)
    }

    /** On a narrow phone: a flight computer's, and those of a base station that follows it. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w320dp-h640dp-hdpi", fontScale = 2f)
    fun theLargestText_cutsNothingOffTheSettingsOfABoard() {
        val atlas = rocket("Atlas Second Stage", board = "BOARD1")
        store.edit(atlas, own = ConfigGroup.entries.toSet()) { it.copy(flightStabilizationEnabled = true) }
        knows("BOARD1", "Main Mantis", fcBoard = "V10")
        val board = connect("BOARD1").also { it.saysItIs("Main Mantis", fcBoard = "V10") }
        val station = Board("STATION", BleDeviceType.BASE_STATION).also { it.saysItIsABaseStation(NETWORK) }
        station.hears(boardId = 1, name = "Main Mantis")
        val network = AppNetworkStore(ApplicationProvider.getApplicationContext())
        for ((rocket, base) in listOf(board to station, board to null, null to station)) {
            show {
                TinkerRocketTheme {
                    SettingsScreen(
                        store, syncer, scope, rocket?.session, base?.session, network, known,
                        onOpenFirmware = {}, onOpenFrequencyScan = {},
                    )
                }
            }
            val which = listOfNotNull(rocket, base).joinToString { it.unitId }
            assertEquals(which, emptyList<String>(), compose.cut() + compose.broken())
            if (base == null) {
                for (group in RocketSettingsGroup.entries.filter(::opens)) {
                    open(group)
                    assertEquals(group.title, emptyList<String>(), compose.cut() + compose.broken())
                }
            }
        }
    }

    /**
     * They are what the board last took over Bluetooth, so not what it is still
     * owed.  Under them stands how it gets them, or why it is not sent them.
     */
    @Test
    fun theTilesOfABoardHeardOverTheRadio_areItsRockets_onceItHasThem() {
        val atlas = pyroRocket("Atlas")
        knows("BOARD1", "Bench 2", fcBoard = "V10")
        store.moveBoard("BOARD1", atlas)
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation(NETWORK)
        station.hears(boardId = 1, name = "Bench 2")
        showDashboard(station)
        fun said() = listOf("Trigger unknown", "1.0s after apogee", PyroRocket.OWED_NOTE, PYRO_1_NOT_SENT).map { count(it) }
        assertEquals(listOf(4, 0, 1, 0), said())
        assertEquals("they are known, and wait on this phone", 0, count(TRIGGERS_UNKNOWN))
        store.edit(atlas) { it.copy(pyro1TriggerValue = 200f) }
        assertEquals("under them, and with how the settings stand", listOf(4, 0, 0, 2), said())
        store.edit(atlas) { it.copy(pyro1TriggerValue = 1f) }
        assertEquals(listOf(4, 0, 1, 0), said())
        store.delivered("BOARD1", setOf(ConfigGroup.PYRO))
        assertEquals(listOf(0, 1, 0, 0), said())
    }

    /** Only the out computer's copy of them was read.  They are not the rocket's own, so the board is owed none. */
    @Test
    fun overTheRadio_channelsThatNobodySet_areNotSaidNotToBeSent() {
        val atlas = rocket("Atlas", board = "BOARD1")
        val board = Board("BOARD1")
        syncer.attach(board.session, store)
        board.reports(pyro = """"p1e":true,"p1m":0,"p1v":200""", source = """"src":"oc"""")
        syncer.detach()
        assertEquals(200f, store.settingsOf(atlas)?.pyro1TriggerValue)
        assertFalse(ConfigGroup.PYRO in store.ownedBy(atlas))

        knows("BOARD1", "Bench 2", fcBoard = "V10")
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation(NETWORK)
        station.hears(boardId = 1, name = "Bench 2")
        showDashboard(station)
        assertEquals(listOf(1, 0), listOf(count(TRIGGERS_UNKNOWN), count(PYRO_1_NOT_SENT)))
    }

    // ── Flight stabilization ─────────────────────────────────────────────────────────

    /** A rocket's settings don't come over the radio, and it need not be the active rocket that is followed. */
    @Test
    fun theDashboardOfABaseStation_saysNothingOfTheActiveRocketsFlightStabilization() {
        val atlas = rocket("Atlas", board = "BOARD1")
        store.edit(atlas) { it.copy(flightStabilizationEnabled = true) }
        showDashboard(connect("BOARD1"))
        // The store edition shows no fin control.
        assertEquals(
            if (currentEdition == AppEdition.STORE) 0 else 1, count("Flight stabilization unverified", substring = true),
        )

        store.setActive(atlas)
        showDashboard(Board("STATION", BleDeviceType.BASE_STATION).also { it.telemetry() })
        assertEquals(0, count("Flight stabilization unverified", substring = true))
    }

    /** Of two boards only one is synced, so the other's rocket can stay without the setting: off is only the default. */
    @Test
    fun flightStabilization_isComparedOnceTheRocketHasTheSetting() {
        val atlas = rocket("Atlas", board = "BOARD1")
        val board = Board("BOARD1")
        connect("BOARD2")
        board.reports()
        board.reportsTheRest(flightStabilization = true)
        val differs = "Flight stabilization is ON on this board, OFF in the rocket's settings"
        showDashboard(board)
        assertEquals(0, count(differs, substring = true))
        store.edit(atlas, own = setOf(ConfigGroup.FLIGHT_STABILIZATION)) { it }
        assertEquals(if (currentEdition == AppEdition.STORE) 0 else 1, count(differs, substring = true))
    }

    // ── Before the board has said what it has ────────────────────────────

    @Test
    fun theSettings_waitForTheBoard() {
        rocket("Atlas", board = "BOARD1")
        val board = Board("BOARD1")
        syncer.attach(board.session, store)
        board.telemetry()
        board.saysItIs("Bench 2", fcBoard = "V10")
        showSettings(board)
        assertEquals(1, count(READING))
        assertEquals(
            "the recovery stays in the app", listOf(RocketSettingsGroup.RECOVERY, RocketSettingsGroup.CALIBRATION),
            RocketSettingsGroup.entries.filter(::opens),
        )
        board.reports()
        assertEquals(0, count(READING))
        open(RocketSettingsGroup.SENSORS)
        assertEquals(1, count("IMU Mounting"))
        open(RocketSettingsGroup.PYRO)
        assertEquals(1, count("CH1"))
    }

    /** Its sliders run over the rocket's fin travel, which the board may not have yet.  The fins then go where they are. */
    @Test
    fun theServoTest_waitsForTheBoard() {
        val atlas = rocket("Atlas", board = "BOARD1")
        store.edit(atlas) { it.copy(finTravelDeg = 30f) }
        val board = Board("BOARD1")
        syncer.attach(board.session, store)
        board.telemetry()
        board.saysItIs("Bench 2", fcBoard = "V10")
        show { ServoTestScreen(board.session, syncer, store, onBack = {}) }
        assertEquals(1, count(READING))
        compose.onNodeWithText("Center All").performScrollTo().assertIsNotEnabled()
        assertEquals(0, count("fin calibration", substring = true))
        assertEquals(emptyList<List<Byte>>(), board.sent(BleCommandId.SERVO_TEST))
        board.reports()
        assertEquals(0, count(READING))
        assertEquals("once", listOf(Commands.servoTestAngles(List(4) { 0.0 }).toList()), board.sent(BleCommandId.SERVO_TEST))
        compose.onNodeWithText("Center All").performScrollTo().assertIsEnabled()
        assertEquals(1, count("Range ±15°–15°", substring = true))
    }

    // ── The magnetometer's calibration ───────────────────────────────────

    /**
     * What a run ends with is of the rocket the board is in.  What the board
     * had before is also said to be applied: after a run that was given up, by a
     * flight computer that started again in one, and on a new link.
     */
    @Test
    fun aCalibrationMadeOnTheScreen_isOfTheRocketTheBoardIsIn() {
        val atlas = rocket("Atlas", board = "BOARD1")
        var board = connect("BOARD1")
        fun says(subType: MagCalSubType, offsetX: Int = 0): MagCalData? {
            board.magCalIs(subType, offsetX)
            compose.waitForIdle()
            return store.calibrationsOf("BOARD1").mag
        }
        fun open() = show { MagCalScreen(board.session, "aa:01", syncer, onBack = {}) }
        open()
        assertEquals(
            "nothing was made here: the board's own, asked for at the connect", 1 to null,
            says(MagCalSubType.APPLIED, offsetX = 1)?.let { it.offsetX to it.rocketId },
        )
        says(MagCalSubType.SAMPLING)
        says(MagCalSubType.ABORTED)
        assertEquals(1 to null, says(MagCalSubType.APPLIED, offsetX = 1)?.let { it.offsetX to it.rocketId })

        for ((offset, last) in listOf(2 to MagCalSubType.REVIEW, 3 to MagCalSubType.VERIFYING)) {
            says(MagCalSubType.SAMPLING)
            says(last)
            assertEquals(offset to atlas, says(MagCalSubType.APPLIED, offset)?.let { it.offsetX to it.rocketId })
        }

        store.moveBoard("BOARD1", rocket("Borealis"))
        for (last in listOf(MagCalSubType.SAMPLING, MagCalSubType.VERIFYING)) {
            says(last)
            assertEquals(3 to atlas, says(MagCalSubType.APPLIED, offsetX = 3)?.let { it.offsetX to it.rocketId })
        }
        says(MagCalSubType.VERIFYING)
        board = connect("BOARD1")
        open()
        assertEquals("applied unheard", 4 to null, says(MagCalSubType.APPLIED, offsetX = 4)?.let { it.offsetX to it.rocketId })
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

    /** Channel 1's page, opened from the tile of [board] before it has reported the limits. */
    private fun showChannel1(board: Board) = show {
        PyroChannelPageHost(
            remember { PyroChannelPage().also { it.open(1, board.unitId) } }, fleet, store, syncer, known, scope,
            mapOf(board.unitId to board.session),
        )
    }

    @Test
    fun thePyroFields_waitForTheLimits() {
        val board = stagingBoard()
        showSettings(board)
        assertTrue("the other settings are there", opens(RocketSettingsGroup.SENSORS))
        open(RocketSettingsGroup.PYRO)
        assertEquals(listOf(1, 0), listOf(count(READING), count("CH1")))
        showChannel1(board)
        assertEquals(1, count(READING))
        assertEquals(listOf(null, null, null), delayAndTilts())

        board.reportsLimits(tilt = 50)
        assertEquals(listOf("1.50", "50", "25"), delayAndTilts())
        assertEquals(0, count(READING))
        showSettings(board)
        open(RocketSettingsGroup.PYRO)
        assertEquals(listOf(0, 1), listOf(count(READING), count("CH1")))
    }

    /**
     * A flight computer that has no pyro settings stored brings the rocket
     * none.  The settings say so then, and one tap makes the channels as they
     * are shown the rocket's.  Not before: the out computer's copy, which is
     * all there is while a flight computer does not answer, does not say so.
     */
    @Test
    fun thePyroFields_ofABoardThatHasNoneStored() {
        val atlas = rocket("Atlas", board = "BOARD1")
        val board = Board("BOARD1")
        syncer.attach(board.session, store)
        board.reports(""""p1e":false,"p1m":0,"p1v":1.0""", source = """"src":"oc"""")
        showSettings(board)
        repeat(3) {
            assertEquals(1, count(READING))
            assertFalse(opens(RocketSettingsGroup.PYRO))
            nowMs += 1_250
            board.telemetry()
        }
        val offer = listOf(
            "Not set yet: the flight computer has none stored. Changing one channel sets all four as shown.",
            "Use These Pyro Settings",
        )
        assertEquals(listOf(0, 0, 0), (offer + READING).map { count(it) })

        board.hasNoPyroSettings()
        open(RocketSettingsGroup.PYRO)
        assertEquals(listOf(1, 1), offer.map { count(it) })
        assertTrue(ConfigGroup.PYRO !in store.ownedBy(atlas))
        compose.onNodeWithText("Use These Pyro Settings").performScrollTo().performClick()
        assertEquals(listOf(0, 0), offer.map { count(it) })
        assertTrue(ConfigGroup.PYRO in store.ownedBy(atlas))
    }

    /** Firmware from before they were reported: the rocket keeps its own. */
    @Test
    fun thePyroFields_openOnceTheWaitForTheLimitsIsOver() {
        val board = stagingBoard()
        showChannel1(board)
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
        if (currentEdition == AppEdition.STORE) return assertFalse(opens(RocketSettingsGroup.CONTROL))
        open(RocketSettingsGroup.CONTROL)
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
        board.storage(HEARS_LAUNCH)
        board.lists("""[{"name":"flight.bin","size":2000}]""")
        show { FilesScreen(board.device, scope) }
        val download = compose.onNodeWithContentDescription("Download")
        download.performClick()
        board.sendsPiece(0)
        assertEquals(1, count("Downloading flight.bin"))
        assertEquals(0, count(DeviceSession.SENDS_FILE_TEXT))
        board.sendsPiece(8)
        assertEquals(1, count("Part of the file did not arrive.", substring = true))
        assertEquals(1, count(DeviceSession.SENDS_FILE_TEXT))
        download.assertIsNotEnabled()

        board.sendsPiece(12, last = true)
        assertEquals(0, count(DeviceSession.SENDS_FILE_TEXT))
        download.assertIsEnabled()
    }

    /**
     * #2157 E5: a board with older firmware does not hear a launch while it
     * sends or deletes a file.  When the app says so, and the words, are tested
     * in :core:session (TransferLaunchRiskTest).
     */
    @Test
    fun aBoardThatWouldNotHearALaunch_asksFirst() {
        val board = Board("BOARD1")
        board.reports()
        board.saysItIs("Beetle", fcBoard = "M3")
        board.storage(0)
        board.lists("""[{"name":"flight.bin","size":2000}]""")
        show { FilesScreen(board.device, scope) }
        val download = compose.onNodeWithContentDescription("Download")

        download.performClick()
        assertEquals(1, count(TransferLaunchRisk.DOWNLOAD_TITLE))
        assertEquals(1, count(TransferLaunchRisk.downloadText(armNeedsConsent = true)))
        assertEquals(0, board.sent(BleCommandId.FILE_DOWNLOAD).size)
        compose.onNodeWithText("Cancel").performClick()
        assertEquals(0, count(TransferLaunchRisk.DOWNLOAD_TITLE))
        assertEquals(0, board.sent(BleCommandId.FILE_DOWNLOAD).size)

        compose.onNodeWithContentDescription("Delete").performClick()
        assertEquals(1, count(TransferLaunchRisk.deleteText(armNeedsConsent = true), substring = true))
        compose.onNodeWithText("Cancel").performClick()

        download.performClick()
        compose.onNodeWithText("Download").performClick()
        assertEquals(0, count(TransferLaunchRisk.DOWNLOAD_TITLE))
        assertEquals(1, board.sent(BleCommandId.FILE_DOWNLOAD).size)
    }

    @Test
    fun aBoardThatHearsALaunch_startsTheDownloadAtOnce() {
        val board = Board("BOARD1")
        board.reports()
        board.storage(HEARS_LAUNCH)
        board.lists("""[{"name":"flight.bin","size":2000}]""")
        show { FilesScreen(board.device, scope) }
        compose.onNodeWithContentDescription("Delete").performClick()
        assertEquals(1, count("Delete Flight?"))
        assertEquals(0, count("Do not launch", substring = true))
        compose.onNodeWithText("Cancel").performClick()
        compose.onNodeWithContentDescription("Download").performClick()
        assertEquals(0, count("Do not launch", substring = true))
        assertEquals(1, board.sent(BleCommandId.FILE_DOWNLOAD).size)
    }

    /** The launch it did not hear (#1271): on a Beetle that was a flight without charges, too. */
    @Test
    fun aLaunchThatWasNotHeard_saysWhatItCost() {
        val board = Board("BOARD1")
        board.reports()
        board.saysItIs("Mantis", fcBoard = "V9")
        board.storage(BLIND_LAUNCH)
        show { FilesScreen(board.device, scope) }
        assertEquals(1, count(TransferLaunchRisk.missedLaunchText(armNeedsConsent = false)))
        board.saysItIs("Beetle", fcBoard = "M3")
        show { FilesScreen(board.device, scope) }
        assertEquals(1, count(TransferLaunchRisk.missedLaunchText(armNeedsConsent = true)))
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
        if (currentEdition == AppEdition.STORE) return assertFalse(opens(RocketSettingsGroup.CONTROL))
        open(RocketSettingsGroup.CONTROL)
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
     * flight stabilization under either law.
     */
    @Test
    fun theFieldsThatAReasonNames_areOnTheScreen() {
        val atlas = rocket("Atlas", board = "BOARD1")
        showSettings(connect("BOARD1"))
        if (currentEdition == AppEdition.STORE) return assertFalse(opens(RocketSettingsGroup.CONTROL))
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
            { it.copy(flightStabilizationEnabled = true, pnFlightStabilizationLaw = 0) },
            { it.copy(flightStabilizationEnabled = true, pnFlightStabilizationLaw = 1) },
        )
        val before = store.settingsOf(atlas)!!
        val named = modes.flatMap { mode ->
            refused.flatMap { change ->
                store.edit(atlas) { change(mode(before)) }
                val settings = store.settingsOf(atlas)!!
                val group = ConfigGroup.entries.single { SettingsLimits.refuses(it, settings) }
                val page =
                    if (group == ConfigGroup.ANTENNA_OFFSET) RocketSettingsGroup.SENSORS else RocketSettingsGroup.CONTROL
                if (count(page.title) != 1 || count("← Back") == 0) open(page)
                assertEquals(1, count(SettingsLimits.refusedText(group, settings)!!))
                val labels = compose.onAllNodes(hasSetTextAction()).fetchSemanticsNodes()
                    .flatMap { it.config[SemanticsProperties.Text] }.map { it.text }
                fieldsIn(SettingsLimits.refusal(group, settings)!!).onEach { name ->
                    val state = settings.run {
                        "flight stabilization $flightStabilizationEnabled, angle control $useAngleControl, " +
                            "law $pnFlightStabilizationLaw"
                    }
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
        if (currentEdition == AppEdition.STORE) return assertFalse(opens(RocketSettingsGroup.CONTROL))
        open(RocketSettingsGroup.CONTROL)
        fun waypoint(angle: Float) = listOf(ProfileRollWaypoint(timeSeconds = 0f, angleDeg = angle))
        // One of each section that a rocket would refuse values of.
        val refused = mapOf<String, (RocketProfile) -> RocketProfile>(
            "Kp" to { it.copy(pidKp = -1f) },
            "Activation Speed m/s" to { it.copy(rollMinSpeedMps = -1f) },
            "Frequency Hz" to { it.copy(servoHz = 500) },
            "Angle °" to { it.copy(rollWaypoints = waypoint(angle = 800f)) },
            "Max Fin °" to { it.copy(pnMaxFinDeg = 0f) },
        )
        store.edit(atlas) { it.copy(flightStabilizationEnabled = true, rollWaypoints = waypoint(angle = 90f)) }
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
        /** RSS_FLAG_BLIND_LAUNCH and RSS_FLAG_HEARS_LAUNCH of a storage frame. */
        const val BLIND_LAUNCH = 0x04
        const val HEARS_LAUNCH = 0x08
        const val READING = "Reading this board's settings..."
        const val ARD1_IS_SYNCED = "Not synced while Board ARD1 is. Tap this board's rocket on the dashboard to sync it."
        const val SEND_ALL = "Send All Settings to Board"
        const val SET_UP = "New Flight Computer"
        const val WHICH_ROCKET = "Which rocket is Board ARD1 in?"
        const val TRIGGERS_UNKNOWN = "Trigger settings unknown. Connect to this rocket over Bluetooth once to load " +
            "them, or set them in its settings."

        const val NO_ROCKET = "No settings are read from or sent to this board until it is in a rocket. It keeps the " +
            "ones it has now, pyro channels included."
        const val ERASED = "This board's flight computer has no stored settings: it was erased or replaced."
        const val BACK_IN_ATLAS = "Put it back in Atlas to send it Atlas's settings."
        val SECTIONS = listOf(
            "Network", "Radio Link", "Current Rocket", "Pyro Channels", "Recovery", "Calibration", "Battery",
            "Sensors and Logging", "Firmware",
        )

        /** What [pyroRocket] does to a board that takes settings now. */
        const val ATLAS_NOW = "Atlas's settings are sent to the board now: Pyro. Pyro: CH1 1.0s after apogee, CH2 off, " +
            "CH3 off, CH4 off. Anything not set on Atlas is read from the board."
        val ATLAS_LATER = ATLAS_NOW.replace("the board now", "the board the next time it is connected and powered on")

        /** A field in a reason: words with a capital letter, but not a unit after a number. */
        val FIELD_NAME = Regex("""(?<!\d )[A-Z][\w→-]+(?: [A-Z][\w→-]+)*""")
    }
}
