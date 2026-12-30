package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithContentDescription
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTextInput
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ChecklistId
import com.tinkerbug.tinkerrocket.session.KnownDeviceStorage
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.PreflightChecklist
import com.tinkerbug.tinkerrocket.session.PreflightItem
import com.tinkerbug.tinkerrocket.session.PreflightItemKind
import com.tinkerbug.tinkerrocket.session.PreflightObservation
import com.tinkerbug.tinkerrocket.session.PreflightStarter
import com.tinkerbug.tinkerrocket.session.PreflightStore
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import org.json.JSONArray
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode
import java.nio.file.Files

/**
 * A rocket's checklist is one screen (docs/plans/rockets-and-devices.md, "One
 * screen per rocket"): built, ordered and ticked in the same place, with no
 * board connected. These drive it the way it is used at the prep table, where
 * there is no link: `PreflightLinks.None`.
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
    /** With no board in them: the rockets' own lists. */
    private val atlasList = ChecklistId(atlas.id)
    private val borealisList = ChecklistId(borealis.id)
    private var backs = 0
    /** No link: the prep table. */
    private var links = PreflightLinks.None

    private fun show(list: ChecklistId = atlasList) {
        compose.setContent {
            PreflightChecklistScreen(
                list = list,
                links = links,
                preflight = preflight,
                profiles = profiles,
                syncer = null,
                fleetScope = CoroutineScope(Dispatchers.Unconfined),
                onBack = { backs++ },
            )
        }
    }

    /** A step in the Step Menu and on [list]. */
    private fun step(title: String, list: ChecklistId = atlasList): PreflightItem =
        preflight.addStep(PreflightItem(title = title), list)

    private fun titles(list: ChecklistId = atlasList) =
        preflight.effectiveItems(list).map { it.title }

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
        assertEquals(emptyList<String>(), titles(borealisList))

        tap("Done")
        compose.onNodeWithText("0 of 1 steps done").assertIsDisplayed()
        compose.onNodeWithText("Pack the chute").assertIsDisplayed()
    }

    /** Offered on an empty list, and only there.  What it adds is as editable as any other step. */
    @Test
    fun anEmptyListOffersTheStarterList() {
        step("Wadding", borealisList)
        show()
        assertEquals("nothing is added unasked", emptyList<String>(), titles())
        // Another rocket's list is a way to start, too.
        compose.onNodeWithText("Copy another checklist…").performScrollTo().assertIsDisplayed()

        tap("Use the starter list")
        assertEquals(PreflightStarter.steps.map { it.title }, titles())
        compose.onNodeWithText("0 of 10 steps done").performScrollTo().assertIsDisplayed()
        assertEquals(listOf(0, 0), listOf("Use the starter list", "Copy another checklist…").map(::count))

        tap("Parachutes packed")
        compose.onNodeWithText("1 of 10 steps done").performScrollTo().assertIsDisplayed()
        tap("Edit")
        compose.onNodeWithContentDescription("Remove Ready to fly from Atlas").performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(PreflightStarter.steps.map { it.title } - "Ready to fly", titles())
        assertEquals("the other list is as it was", listOf("Wadding"), titles(borealisList))
    }

    /** A board without a camera port is not asked to film; a step that is there stays. */
    @Test
    fun aBeetlesListIsOfferedNoCameraStep() {
        val boards = JSONArray()
        for ((unit, rev) in listOf("BEETLE1" to "M3", "MANTIS1" to "V10")) {
            boards.put(JSONObject().put("unitID", unit).put("name", unit).put("deviceType", "R").put("fcBoard", rev))
            profiles.moveBoard(unit, atlas.id)
        }
        links = PreflightLinks(emptyList(), KnownDeviceStore(object : KnownDeviceStorage {
            override fun loadDevicesJson() = boards.toString()
            override fun saveDevicesJson(json: String) = Unit
            override fun loadLegacyKnownIds(): List<String>? = null
            override fun removeLegacyKnownIds() = Unit
        }))
        preflight.addMasterItem(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING))
        var list by mutableStateOf(ChecklistId(atlas.id, "BEETLE1"))
        compose.setContent {
            key(list) {
                PreflightChecklistScreen(
                    list, links, preflight, profiles, null, CoroutineScope(Dispatchers.Unconfined), onBack = {},
                )
            }
        }
        tap("Edit")
        assertEquals("nor from the Step Menu", 0, count("Camera recording"))
        list = ChecklistId(atlas.id, "MANTIS1")
        compose.waitForIdle()
        tap("Edit")
        assertEquals(if (currentEdition == AppEdition.DEV) 1 else 0, count("Camera recording"))
    }

    /** The main in the wrong unit: said on the list, from the rocket's own numbers, with no link. */
    @Test
    fun aMainAboveTheExpectedApogeeIsPointedOut() {
        step("Wadding")
        show()
        val line = "CH2 is set above the expected apogee"
        fun shown() = compose.onAllNodesWithText(line, substring = true).fetchSemanticsNodes().size
        assertEquals(0, shown())
        profiles.edit(atlas.id, own = setOf(ConfigGroup.PYRO)) {
            it.copy(pyro2Enabled = true, pyro2TriggerMode = PyroTriggerRule.MODE_ALTITUDE_ON_DESCENT, pyro2TriggerValue = 2000f)
        }
        compose.waitForIdle()
        assertEquals(1, shown())
        profiles.updateRocket(atlas.id) { it.copy(apogeeAglFt = 9000.0) }
        compose.waitForIdle()
        assertEquals("the rocket flies higher", 0, shown())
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
        assertTrue("cancelling takes nothing off", preflight.isChecked(preflight.effectiveItems(atlasList)[0].id, atlasList))

        pick("Reset")
        pick("Untick every step")
        compose.onNodeWithContentDescription("Not checked").assertIsDisplayed()
        assertFalse(preflight.hasRunState(atlasList))
        assertEquals("the steps stay; only the ticks go", listOf("Wadding"), titles())
    }

    @Test
    fun anAutoStepSeenGoodKeepsItsTickWithNoLink() {
        val fix = preflight.addStep(PreflightItem.auto(PreflightItemKind.GNSS_FIX), atlasList)
        preflight.addStep(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING), atlasList)
        // The app saw the fix earlier, at the pad; the phone has since
        // walked out of range.
        preflight.record(PreflightObservation(verified = listOf(fix.id)), atlasList)
        show()

        // Held is not the same as good right now, and looks and reads apart.
        compose.onNodeWithContentDescription("Held").assertIsDisplayed()
        assertEquals(0, compose.onAllNodesWithContentDescription("Verified").fetchSemanticsNodes().size)
        compose.onNodeWithText("Held, verified ", substring = true).assertIsDisplayed()
        compose.onNodeWithText("· Not connected", substring = true).assertIsDisplayed()
        // The camera was never seen recording: no tick to hold.
        compose.onNodeWithContentDescription("Not verified").assertIsDisplayed()
        compose.onNodeWithText("Not connected").assertIsDisplayed()
        compose.onNodeWithText("1 of 2 steps done").assertIsDisplayed()
    }

    /**
     * A step the rocket reported bad, read later with no link.  "Not
     * connected" is not what was wrong with it, so the row does not say so.
     */
    @Test
    fun aStepThatCameOff_saysNotGoodWhenLastSeenWithNoLink() {
        val log = preflight.addStep(PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE), atlasList)
        preflight.record(PreflightObservation(verified = listOf(log.id)), atlasList)
        preflight.record(PreflightObservation(lapsed = listOf(log.id)), atlasList)
        show()

        compose.onNodeWithContentDescription("No longer good").assertIsDisplayed()
        compose.onNodeWithText("${PreflightChecklist.NOT_GOOD_WHEN_LAST_SEEN}. Was good ", substring = true)
            .assertIsDisplayed()
        assertEquals(
            0, compose.onAllNodesWithText("Not connected", substring = true).fetchSemanticsNodes().size,
        )
        compose.onNodeWithText("0 of 1 steps done").assertIsDisplayed()
    }

    /**
     * A run that holds only a step recorded as not applying counts that step
     * as done.  Reset is offered for it, and takes the record away.
     */
    @Test
    fun aRunHoldingOnlyAStepThatDoesNotApply_canBeReset() {
        val cont = preflight.addStep(PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY), atlasList)
        show()
        compose.onNodeWithText("0 of 1 steps done").assertIsDisplayed()
        compose.onNodeWithText("Reset").assertIsNotEnabled()

        // Seen at the pad: this rocket has no pyro channel enabled.
        preflight.record(
            PreflightObservation(notApplicable = mapOf(cont.id to "No pyro channels enabled")),
            atlasList,
        )
        compose.waitForIdle()
        compose.onNodeWithContentDescription("Not applicable").assertIsDisplayed()
        compose.onNodeWithText("No pyro channels enabled").assertIsDisplayed()
        compose.onNodeWithText("All 1 steps complete").assertIsDisplayed()
        compose.onNodeWithText("Reset").assertIsEnabled()

        pick("Reset")
        pick("Untick every step")
        compose.onNodeWithContentDescription("Not verified").assertIsDisplayed()
        compose.onNodeWithText("0 of 1 steps done").assertIsDisplayed()
        compose.onNodeWithText("Reset").assertIsNotEnabled()
        assertEquals(emptyMap<String, String>(), preflight.config(atlasList)?.notApplicable)
    }

    /** When a tick that the app made comes off by itself. */
    @Test
    fun theListSaysWhatBecomesOfTheStepsTheAppVerifies() {
        step("Wadding")
        val note = "Steps marked ⚡ are verified by the app, not by hand. Once seen good they stay ticked until you " +
            "reset. A tick with only an outline is held: it was seen good, and the app cannot look right now. " +
            "If the rocket reports one bad while it is on the pad, its tick comes off. “Board settings " +
            "confirmed” also comes off when the board still has to be sent a setting."
        show()
        assertEquals("it has none", 0, count(note))
        preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), atlasList)
        compose.waitForIdle()
        assertEquals(1, count(note))
    }

    /** On a narrow phone, Reset and Edit go under the title. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w320dp-h640dp", fontScale = 2f)
    fun theLargestTextLeavesEditInReach() {
        step("Wadding")
        show()
        assertEquals(emptyList<String>(), compose.cut() + compose.broken())
        tap("Edit")
        compose.onNodeWithText("Edit checklist").assertIsDisplayed()
    }

    @Test
    fun aHeadingTitlesItsStepsAndIsNotCounted() {
        step("Charge the battery")
        preflight.addStep(PreflightItem.heading("Prep table"), atlasList)
        val wadding = step("Wadding")
        step("Pack the chute")
        preflight.setChecked(wadding.id, true, atlasList)
        show()

        compose.onNodeWithText("Prep table").assertIsDisplayed()
        // Two steps under it, one done; the step above it is under no heading.
        compose.onNodeWithText("1/2").assertIsDisplayed()
        compose.onNodeWithText("1 of 3 steps done").assertIsDisplayed()
    }

    @Test
    fun copyingAnotherRocketsChecklist_asksOnlyWhenThereIsAListToReplace() {
        step("Wadding", borealisList)
        step("Igniter", borealisList)
        show()

        tap("Edit")
        tap("Copy another checklist…")
        pick("Borealis")
        assertEquals("an empty list has nothing to lose", listOf("Wadding", "Igniter"), titles())
        assertEquals(0, count("Replace this checklist?"))

        step("Rail buttons", borealisList)
        tap("Copy another checklist…")
        pick("Borealis")
        compose.onNodeWithText("Replace this checklist?").assertIsDisplayed()
        pick("Cancel")
        assertEquals(listOf("Wadding", "Igniter"), titles())

        tap("Copy another checklist…")
        pick("Borealis")
        pick("Copy Borealis’s checklist")
        assertEquals(listOf("Wadding", "Igniter", "Rail buttons"), titles())
    }

    /**
     * Each board has its own list, and can start from another's: the lists of
     * a rocket with more than one are told apart by their board, one that has
     * left the rocket too.
     */
    @Test
    fun theListsOfARocketsBoards_areNamedApart_andCopiedFromEachOther() {
        profiles.moveBoard("boardA", atlas.id)
        profiles.moveBoard("boardB", atlas.id)
        profiles.moveBoard("boardC", borealis.id)
        val main = ChecklistId(atlas.id, "boardA")
        val backup = ChecklistId(atlas.id, "boardB")
        step("Wadding", main)
        step("Igniter", ChecklistId(borealis.id, "boardC"))
        show(backup)
        compose.onNodeWithText("Atlas").assertIsDisplayed()
        compose.onNodeWithText("Board ardB").assertIsDisplayed()

        tap("Edit")
        compose.onNodeWithText("Atlas · Board ardB’s checklist").assertIsDisplayed()
        tap("Copy another checklist…")
        assertEquals("the only one of its rocket", 1, count("Borealis"))
        pick("Atlas · Board ardA")
        assertEquals(listOf("Wadding"), titles(backup))

        // Its own from now on, and the other board's waits for it out of the rocket.
        step("Rail buttons", main)
        profiles.unassignBoard("boardA")
        assertEquals(listOf("Wadding"), titles(backup))
        tap("Copy another checklist…")
        pick("Atlas · Board ardA")
        pick("Copy Atlas · Board ardA’s checklist")
        assertEquals(listOf("Wadding", "Rail buttons"), titles(backup))
    }

    /** The Preflight Checklist page has a row for each board's list, and the rocket's own while no board is in it. */
    @Test
    fun thePreflightPage_hasARowPerBoard() {
        profiles.moveBoard("boardA", atlas.id)
        profiles.moveBoard("boardB", atlas.id)
        step("Wadding", ChecklistId(atlas.id, "boardA"))
        compose.setContent {
            PreflightMasterScreen(preflight, profiles, CoroutineScope(Dispatchers.Unconfined), onBack = {})
        }
        assertEquals(listOf(2, 1), listOf(count("Atlas"), count("Borealis")))
        assertEquals(listOf(1, 2), listOf(count("1 step"), count("0 steps")))
        tap("Board ardB")
        compose.onNodeWithText("No steps yet").assertIsDisplayed()
        tap("← Back")
        tap("Board ardA")
        compose.onNodeWithText("0 of 1 steps done").assertIsDisplayed()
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
        compose.onNodeWithText("Preflight Checklist").assertIsDisplayed()
        assertEquals(0, backs)

        tap("← Back")
        assertEquals(1, backs)
    }
}
