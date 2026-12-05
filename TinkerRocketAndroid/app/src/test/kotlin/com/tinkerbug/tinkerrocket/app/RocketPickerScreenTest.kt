package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithContentDescription
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performTextReplacement
import androidx.compose.ui.test.hasSetTextAction
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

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
    private var done = 0
    private var edits = 0

    init {
        store.moveBoard("BOARD1", atlas.id, "RC V9")
    }

    private fun show() {
        compose.setContent {
            RocketPickerScreen(
                store = store,
                unitId = "BOARD1",
                board = "RC V9",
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
        assertEquals("no sync section", 0, count("Send all"))
        assertEquals(0, count("Send All Settings to Rocket"))
    }

    @Test
    fun tappingAnotherRocket_asksFirst_thenFliesTheBoardThere() {
        show()
        compose.onNodeWithText("Borealis").performClick()
        compose.onNodeWithText("Fly RC V9 in Borealis?").assertIsDisplayed()
        assertEquals("nothing moves before the confirm", atlas.id, store.rocketOfBoardMap.value["BOARD1"])

        compose.onNodeWithText("Fly here").performClick()
        compose.waitForIdle()
        assertEquals(borealis.id, store.rocketOfBoardMap.value["BOARD1"])
        assertEquals(1, done)
    }

    @Test
    fun cancelling_leavesTheBoardWhereItWas() {
        show()
        compose.onNodeWithText("Borealis").performClick()
        compose.onNodeWithText("Cancel").performClick()
        compose.waitForIdle()
        assertEquals(atlas.id, store.rocketOfBoardMap.value["BOARD1"])
        assertEquals(0, done)
        assertEquals(0, count("Fly RC V9 in Borealis?"))
    }

    @Test
    fun tappingTheRocketItFliesIn_asksNothingAndMovesNothing() {
        show()
        compose.onNodeWithText("Atlas").performClick()
        compose.waitForIdle()
        assertEquals(0, count("Fly RC V9 in Atlas?"))
        assertEquals(atlas.id, store.rocketOfBoardMap.value["BOARD1"])
        assertEquals(1, done)
    }

    @Test
    fun newRocket_isNamedThenFlown() {
        show()
        compose.onNodeWithText("New rocket").performClick()
        compose.onNodeWithText("Name the rocket RC V9 flies in").assertIsDisplayed()
        compose.onNode(hasSetTextAction()).performTextReplacement("Comet")
        compose.onNodeWithText("OK").performClick()
        compose.waitForIdle()
        val comet = store.rockets.value.firstOrNull { it.name == "Comet" }
        assertNotNull("a rocket named Comet", comet)
        assertEquals(comet!!.id, store.rocketOfBoardMap.value["BOARD1"])
        assertEquals(1, done)
    }

    @Test
    fun editRockets_opensTheList() {
        show()
        compose.onNodeWithText("Edit rockets").performClick()
        assertEquals(1, edits)
    }

    @Test
    fun theConfirmSaysWhetherSettingsAreSentOrRead() {
        assertEquals(
            "Its settings in this rocket, pyro channels included, are sent to the board now.",
            rocketPickMessage(readBefore = true),
        )
        assertEquals("Its settings in this rocket are read from the board now.", rocketPickMessage(readBefore = false))
    }
}
