package com.tinkerbug.tinkerrocket.app

import android.graphics.Bitmap
import android.graphics.Canvas
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.luminance
import androidx.compose.ui.platform.ViewRootForTest
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithContentDescription
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performTextReplacement
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.unit.roundToIntRect
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.GraphicsMode

/**
 * With a board connected directly, the dashboard's rocket button opens only
 * the picker (user, 2026-12-05: "just let me pick the rocket I want to fly
 * this board in this time. calibration and other settings can be done once
 * it is picked"): the rockets, a check on the board's, New rocket, Edit
 * rockets. The sync section stays on the Settings screen.
 */
@RunWith(AndroidJUnit4::class)
class RocketPickerScreenTest {

    @get:Rule val compose = createComposeRule()

    private val store = RocketProfileStore(
        java.nio.file.Files.createTempDirectory("picker").toFile(),
        object : ActiveProfileStorage {
            var v: String? = null
            override fun loadActiveId() = v
            override fun saveActiveId(id: String?) { v = id }
        },
    )
    private val atlas = store.addRocket("Atlas")
    private val borealis = store.addRocket("Borealis")
    private val v9 = BoardToMove("BOARD1", "RC V9", family = null, connected = true, canTake = true)
    private var done = 0
    private var edits = 0

    init {
        store.moveBoard("BOARD1", atlas.id)
    }

    private var board by mutableStateOf(v9)

    private fun show(of: BoardToMove = v9) {
        board = of
        compose.setContent {
            RocketPickerScreen(
                store = store,
                board = board,
                known = emptyList(),
                fleetScope = CoroutineScope(Dispatchers.Unconfined),
                onDone = { done++ },
                onEdit = { edits++ },
            )
        }
    }

    private fun count(text: String) =
        compose.onAllNodesWithText(text, useUnmergedTree = true).fetchSemanticsNodes().size

    @Test
    fun itIsOnlyThePicker() {
        show()
        compose.onNodeWithText("Fly RC V9 in").assertIsDisplayed()
        for (label in listOf("Atlas", "Borealis", "New rocket", "Edit rockets")) {
            assertEquals(label, 1, count(label))
        }
        assertEquals("one check, on the rocket it flies in",
            1, compose.onAllNodesWithContentDescription("Flies in this rocket now").fetchSemanticsNodes().size)
        assertEquals("no sync section", 0, count("Send All Settings to Board"))
        // A board's calibration is there without a rocket.
        assertEquals(1, count("Its settings are in Settings once it is in a rocket."))
    }

    @Test
    fun tappingAnotherRocket_asksFirst_thenFliesTheBoardThere() {
        show()
        compose.onNodeWithText("Borealis").performClick()
        compose.onNodeWithText("Fly RC V9 in Borealis?").assertIsDisplayed()
        assertEquals("nothing moves before the confirm", atlas.id, store.rocketOfBoard("BOARD1")?.id)

        compose.onNodeWithText("Fly here").performClick()
        compose.waitForIdle()
        assertEquals(borealis.id, store.rocketOfBoard("BOARD1")?.id)
        assertEquals(1, done)
    }

    @Test
    fun cancelling_leavesTheBoardWhereItWas() {
        show()
        compose.onNodeWithText("Borealis").performClick()
        compose.onNodeWithText("Cancel").performClick()
        compose.waitForIdle()
        assertEquals(atlas.id, store.rocketOfBoard("BOARD1")?.id)
        assertEquals(0, done)
        assertEquals(0, count("Fly RC V9 in Borealis?"))
    }

    @Test
    fun tappingTheRocketItFliesIn_asksNothingAndMovesNothing() {
        show()
        compose.onNodeWithText("Atlas").performClick()
        compose.waitForIdle()
        assertEquals(0, count("Fly RC V9 in Atlas?"))
        assertEquals(atlas.id, store.rocketOfBoard("BOARD1")?.id)
        assertEquals(1, done)
    }

    @Test
    fun newRocket_isNamedThenFlown() {
        show()
        compose.onNodeWithText("New rocket").performClick()
        compose.onNodeWithText("Name the rocket RC V9 flies in").assertIsDisplayed()
        compose.onNodeWithText("The board's settings, pyro channels included, are read into the new rocket now.")
            .assertIsDisplayed()
        compose.onNode(hasSetTextAction()).performTextReplacement("Comet")
        compose.onNodeWithText("Fly here").performClick()
        compose.waitForIdle()
        val comet = store.rockets.value.firstOrNull { it.name == "Comet" }
        assertNotNull("a rocket named Comet", comet)
        assertEquals(comet!!.id, store.rocketOfBoard("BOARD1")?.id)
        assertEquals(1, done)
    }

    @Test
    fun editRockets_opensTheList() {
        show()
        compose.onNodeWithText("Edit rockets").performClick()
        assertEquals(1, edits)
    }

    /** The question names what this rocket would send, and what its pyro channels will be. */
    @Test
    fun theQuestionNamesWhatThePickedRocketSends() {
        store.edit(borealis.id) { it.copy(pyro2Enabled = true, pyro2TriggerMode = 1, pyro2TriggerValue = 150f) }
        show()
        compose.onNodeWithText("Borealis").performClick()
        compose.onNodeWithText(
            "Borealis's settings are sent to the board now: Pyro. Pyro: CH1 off, CH2 492ft AGL on descent, CH3 off, " +
                "CH4 off. Anything not set on Borealis is read from the board.",
        ).assertIsDisplayed()
    }

    /** It is connected, and takes no settings until its flight computer is on. */
    @Test
    fun withTheFlightComputerOff_theBoardIsSentAndReadLater() {
        store.edit(borealis.id) { it.copy(pyro2Enabled = true, pyro2TriggerMode = 1, pyro2TriggerValue = 150f) }
        show(v9.copy(canTake = false))
        compose.onNodeWithText("Borealis").performClick()
        compose.onNodeWithText(
            "Borealis's settings are sent to the board the next time it is connected and powered on: Pyro. Pyro: CH1 off, " +
                "CH2 492ft AGL on descent, CH3 off, CH4 off. Anything not set on Borealis is read from the board.",
        ).assertIsDisplayed()
        compose.onNodeWithText("Cancel").performClick()
        compose.onNodeWithText("New rocket").performClick()
        compose.onNodeWithText(
            "The board's settings, pyro channels included, are read into the new rocket the next time it is connected and " +
                "powered on.",
        ).assertIsDisplayed()
    }

    /** Which board it is comes about a second after it connects. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // drawn: what can't be picked is dimmed
    fun beforeTheBoardSaysWhichItIs_nothingCanBePicked() {
        show(v9.copy(unitId = "", givenName = ""))
        compose.onNodeWithText("Identifying board…").assertIsDisplayed()
        compose.onNodeWithText("Borealis").performClick()
        assertEquals(0, count("Fly here"))
        compose.onNodeWithText("New rocket").assertIsNotEnabled()

        val waiting = darkest("Borealis")
        board = v9
        assertTrue("$waiting", darkest("Borealis") < waiting - 0.2f)
    }

    /** The luminance of the darkest dot of a text: its letters'. */
    private fun darkest(text: String): Float {
        compose.waitForIdle()
        val node = compose.onNodeWithText(text, useUnmergedTree = true).fetchSemanticsNode()
        val view = (node.root as ViewRootForTest).view
        val drawn = Bitmap.createBitmap(view.width, view.height, Bitmap.Config.ARGB_8888)
        view.draw(Canvas(drawn))
        val at = node.boundsInRoot.roundToIntRect()
        return (at.left until at.right).minOf { x ->
            (at.top until at.bottom).minOf { y -> Color(drawn.getPixel(x, y)).luminance() }
        }
    }
}
