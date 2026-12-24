package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTextInput
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.PreflightItem
import com.tinkerbug.tinkerrocket.session.PreflightItemKind
import com.tinkerbug.tinkerrocket.session.PreflightObservation
import com.tinkerbug.tinkerrocket.session.PreflightStore
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import java.nio.file.Files

/**
 * A rocket's checklist is one screen (docs/plans/rockets-and-devices.md, "One
 * screen per rocket"): built, ordered and ticked in the same place, with no
 * board connected. These drive it the way it is used at the prep table, where
 * there is no link: `session = null`.
 */
@RunWith(AndroidJUnit4::class)
class PreflightChecklistScreenTest {

    @get:Rule val compose = createComposeRule()

    // Past the Step Menu migration, as every install is: a rocket nobody
    // has touched has no steps.
    private val preflight = PreflightStore(Files.createTempDirectory("preflight").toFile())
        .also { it.migrateToStepMenu(emptyList()) }
    private val profiles = RocketProfileStore(
        Files.createTempDirectory("rockets").toFile(),
        object : ActiveProfileStorage {
            var v: String? = null
            override fun loadActiveId() = v
            override fun saveActiveId(id: String?) { v = id }
        },
        preflight = preflight,
    )
    private val atlas = profiles.addRocket("Atlas")
    private val borealis = profiles.addRocket("Borealis")
    private var backs = 0

    private fun show() {
        compose.setContent {
            PreflightChecklistScreen(
                rocketId = atlas.id,
                session = null,
                preflight = preflight,
                profiles = profiles,
                syncer = null,
                fleetScope = CoroutineScope(Dispatchers.Unconfined),
                onBack = { backs++ },
            )
        }
    }

    /** A step in the Step Menu and on [rocket]'s list. */
    private fun step(title: String, rocket: java.util.UUID = atlas.id): PreflightItem =
        preflight.addStep(PreflightItem(title = title), rocket)

    private fun titles(rocket: java.util.UUID = atlas.id) =
        preflight.effectiveItems(rocket).map { it.title }

    /** Tap something on the page, which may be below the fold. */
    private fun tap(text: String) {
        compose.onNodeWithText(text).performScrollTo().performClick()
        compose.waitForIdle()
    }

    /** Tap something in a dialog or menu (not in the page's scroll). */
    private fun pick(text: String) {
        compose.onNodeWithText(text).performClick()
        compose.waitForIdle()
    }

    private fun count(text: String) =
        compose.onAllNodesWithText(text, useUnmergedTree = true).fetchSemanticsNodes().size

    @Test
    fun aNewRocketsChecklistIsBuiltFromItsOwnScreen() {
        show()
        compose.onNodeWithText("No steps yet").assertIsDisplayed()

        tap("+ Add steps")
        compose.onNodeWithText("Edit checklist").assertIsDisplayed()

        tap("+ New step")
        pick("Custom step…")
        compose.onNodeWithText("New step").assertIsDisplayed()
        compose.onNodeWithText("Title").performTextInput("Pack the chute")
        pick("Save")

        // Made here, it is in the Step Menu and on this rocket, and no other.
        assertEquals(listOf("Pack the chute"), preflight.master.value.items.map { it.title })
        assertEquals(listOf("Pack the chute"), titles())
        assertEquals(emptyList<String>(), titles(borealis.id))

        tap("Done")
        compose.onNodeWithText("0 of 1 steps done").assertIsDisplayed()
        compose.onNodeWithText("Pack the chute").assertIsDisplayed()
    }

    @Test
    fun aTickStaysUntilReset_andResetAsksFirst() {
        step("Wadding")
        show()
        compose.onNodeWithText("Reset").assertIsNotEnabled()

        tap("Wadding")
        compose.onNodeWithContentDescription("Checked").assertIsDisplayed()
        compose.onNodeWithText("All 1 steps complete").assertIsDisplayed()
        compose.onNodeWithText("Started ", substring = true).assertIsDisplayed()
        compose.onNodeWithText("Reset").assertIsEnabled()

        pick("Reset")
        compose.onNodeWithText("Reset Atlas’s checklist?").assertIsDisplayed()
        pick("Cancel")
        assertTrue("cancelling takes nothing off", preflight.isChecked(preflight.effectiveItems(atlas.id)[0].id, atlas.id))

        pick("Reset")
        pick("Untick every step")
        compose.onNodeWithContentDescription("Not checked").assertIsDisplayed()
        assertFalse(preflight.hasRunState(atlas.id))
        assertEquals("the steps stay; only the ticks go", listOf("Wadding"), titles())
    }

    @Test
    fun anAutoStepSeenGoodKeepsItsTickWithNoLink() {
        val fix = preflight.addStep(PreflightItem.auto(PreflightItemKind.GNSS_FIX), atlas.id)
        preflight.addStep(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING), atlas.id)
        // The app saw the fix earlier, at the pad; the phone has since
        // walked out of range.
        preflight.record(PreflightObservation(verified = listOf(fix.id)), atlas.id)
        show()

        compose.onNodeWithContentDescription("Verified").assertIsDisplayed()
        compose.onNodeWithText("· Not connected", substring = true).assertIsDisplayed()
        // The camera was never seen recording: no tick to hold.
        compose.onNodeWithContentDescription("Not verified").assertIsDisplayed()
        compose.onNodeWithText("Not connected").assertIsDisplayed()
        compose.onNodeWithText("1 of 2 steps done").assertIsDisplayed()
    }

    @Test
    fun aHeadingTitlesItsStepsAndIsNotCounted() {
        step("Charge the battery")
        preflight.addStep(PreflightItem.heading("Prep table"), atlas.id)
        val wadding = step("Wadding")
        step("Pack the chute")
        preflight.setChecked(wadding.id, true, atlas.id)
        show()

        compose.onNodeWithText("Prep table").assertIsDisplayed()
        // Two steps under it, one done; the step above it is under no heading.
        compose.onNodeWithText("1/2").assertIsDisplayed()
        compose.onNodeWithText("1 of 3 steps done").assertIsDisplayed()
    }

    @Test
    fun copyingAnotherRocketsChecklist_asksOnlyWhenThereIsAListToReplace() {
        step("Wadding", borealis.id)
        step("Igniter", borealis.id)
        show()

        tap("Edit")
        tap("Copy another rocket’s checklist…")
        pick("Borealis")
        assertEquals("an empty list has nothing to lose", listOf("Wadding", "Igniter"), titles())
        assertEquals(0, count("Replace this checklist?"))

        step("Rail buttons", borealis.id)
        tap("Copy another rocket’s checklist…")
        pick("Borealis")
        compose.onNodeWithText("Replace this checklist?").assertIsDisplayed()
        pick("Cancel")
        assertEquals(listOf("Wadding", "Igniter"), titles())

        tap("Copy another rocket’s checklist…")
        pick("Borealis")
        pick("Copy Borealis’s checklist")
        assertEquals(listOf("Wadding", "Igniter", "Rail buttons"), titles())
    }

    @Test
    fun aStepTakenOffHereStaysInTheStepMenu_andGoesBackOnWithOneTap() {
        step("Wadding")
        show()
        tap("Edit")

        compose.onNodeWithContentDescription("Remove Wadding from Atlas")
            .performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(emptyList<String>(), titles())
        assertEquals(listOf("Wadding"), preflight.master.value.items.map { it.title })

        compose.onNodeWithContentDescription("Add Wadding to Atlas")
            .performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(listOf("Wadding"), titles())
    }

    @Test
    fun backLeavesTheEditorBeforeItLeavesTheScreen() {
        step("Wadding")
        show()
        tap("Edit")
        compose.onNodeWithText("Edit checklist").assertIsDisplayed()

        tap("← Back")
        compose.onNodeWithText("Preflight").assertIsDisplayed()
        assertEquals(0, backs)

        tap("← Back")
        assertEquals(1, backs)
    }
}
