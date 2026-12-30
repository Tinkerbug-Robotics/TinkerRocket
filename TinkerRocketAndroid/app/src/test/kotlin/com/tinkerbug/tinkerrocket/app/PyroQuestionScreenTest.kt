package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.BoardText
import java.util.UUID
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The question the sync asks before it sends a pyro change over pyro settings
 * on the board that this phone neither sent nor read
 * (docs/plans/rockets-and-devices.md, "Pyro settings the phone has not seen").
 * The rule is in the shared cases (RocketSettingsCasesTest) and its words in
 * BoardTextCasesTest; this is the dialog, and that its buttons do what they
 * say.  iOS twin: PyroQuestionTests.
 */
@RunWith(AndroidJUnit4::class)
class PyroQuestionScreenTest : BoardTestBench() {

    private lateinit var atlas: UUID

    /**
     * A board that had its rocket's pyro settings (channel 1, 1 s after
     * apogee); a change to 2 s made with nothing connected; and at the next
     * connect the board holds 3 s, which another phone set.
     */
    private fun boardThatIsAskedAbout(): Board {
        known.markProvisioned(UNIT)
        atlas = pyroRocket("Atlas")
        store.moveBoard(UNIT, atlas)
        store.delivered(UNIT, ConfigGroup.entries.toSet())
        store.edit(atlas) { it.copy(pyro1TriggerValue = 2f) }
        val board = Board(UNIT)
        syncer.attach(board.session, store)
        board.reports(pyro = """"p1e":true,"p1m":0,"p1v":3.0""")
        show {
            BoardQuestions(
                connected = listOf(board.device), active = board.device, syncer = syncer, rockets = store,
                knownDevices = known, appNetworkId = 0, fleetScope = scope,
                rocketIdsInUse = { _, _ -> emptySet() }, networkName = "Test Field",
            )
            // As under the sync line of the dashboard and of Settings.
            val state by syncer.syncState.collectAsState()
            PyroQuestionLink(state, board.session)
        }
        return board
    }

    private fun Board.pyroWrites() = sent(BleCommandId.PYRO_CONFIG.toInt()).size

    @Test
    fun theDialog_showsBothSets_andSendsOnlyWhenTold() {
        val board = boardThatIsAskedAbout()
        assertEquals(SyncState.AsksPyro, syncer.syncState.value)
        assertEquals("it does not open by itself", listOf(0, 1), listOf(count(TITLE), count(LINK)))

        compose.onNodeWithText(LINK).performClick()
        assertEquals(listOf(1, 1), listOf(count(TITLE), count(BoardText.pyroQuestionMessage("Atlas"))))
        assertEquals(listOf(1, 1), listOf(count("3.0s after apogee"), count("2.0s after apogee")))
        assertEquals("channels 2 to 4", 3, count(BoardText.pyroOnBoth("Off")))
        assertEquals("nothing until a person chooses", 0, board.pyroWrites())

        // Put off: nothing is sent, and the button is still under the sync line.
        compose.onNodeWithText("Not now").performClick()
        assertEquals(listOf(0, 1), listOf(count(TITLE), count(LINK)))
        assertEquals(0, board.pyroWrites())
        assertEquals(SyncState.AsksPyro, syncer.syncState.value)

        compose.onNodeWithText(LINK).performClick()
        assertEquals(1, count(TITLE))
        compose.onNodeWithText(BoardText.pyroSendRockets("Atlas")).performClick()
        assertEquals(listOf(0, 0), listOf(count(TITLE), count(LINK)))
        assertEquals(1, board.pyroWrites())
        assertNull(syncer.pyroQuestion.value)
    }

    @Test
    fun keepingTheBoards_putsThemInTheRocket_andSendsNothing() {
        val board = boardThatIsAskedAbout()
        compose.onNodeWithText(LINK).performClick()
        compose.onNodeWithText(BoardText.PYRO_KEEP_BOARDS).performClick()
        assertEquals(listOf(0, 0), listOf(count(TITLE), count(LINK)))
        assertEquals(3f, store.settingsOf(atlas)!!.pyro1TriggerValue)
        assertEquals(0, board.pyroWrites())
        assertEquals(emptySet<ConfigGroup>(), store.owedTo(UNIT))
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
    }

    /** The question goes while the dialog is up, with nobody answering: the next one waits for its own tap. */
    @Test
    fun aQuestionThatComesBack_waitsForItsOwnTap() {
        val board = boardThatIsAskedAbout()
        compose.onNodeWithText(LINK).performClick()
        assertEquals(1, count(TITLE))

        syncer.detach()
        assertEquals("it went with the link", 0, count(TITLE))
        syncer.attach(board.session, store)
        board.reports(pyro = """"p1e":true,"p1m":0,"p1v":3.0""")
        compose.waitForIdle()
        assertEquals(SyncState.AsksPyro, syncer.syncState.value)
        assertEquals(listOf(0, 1), listOf(count(TITLE), count(LINK)))
        assertEquals(0, board.pyroWrites())
    }

    private companion object {
        const val UNIT = "BOARD1"
        val TITLE = BoardText.pyroQuestionTitle(BoardText.boardName("", UNIT))
        const val LINK = "Choose Pyro Settings"
    }
}
