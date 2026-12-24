package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.SemanticsMatcher
import androidx.compose.ui.test.assertHasNoClickAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTextReplacement
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.TrColorsLight
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.PreflightItem
import com.tinkerbug.tinkerrocket.session.ProfileRollWaypoint
import java.util.UUID
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * A rocket's own screens (docs/plans/rockets-and-devices.md, "Screens"): the
 * list, a rocket's page with the boards that fly in it, and its settings.
 * Those are the rocket's whatever is connected, with nothing in them that is a
 * board's; and what is typed in them goes in the rocket and the value it was
 * typed for, or stays until it does.
 */
@RunWith(AndroidJUnit4::class)
class RocketScreensTest : BoardTestBench() {

    private var settingsOpened = 0

    /** As the fleet has them. */
    private fun links(connected: Array<out Board>) = connected.associate { it.unitId to it.session }

    private fun showList(vararg connected: Board) = show {
        RocketsListScreen(store, known.devices.value, links(connected), scope, onOpen = {}, onBack = {})
    }

    private fun showPage(rocket: UUID, vararg connected: Board) = show {
        RocketDetailScreen(
            rocket, store, preflight, known.devices.value, links(connected), scope,
            onOpenSettings = { settingsOpened++ }, onOpenChecklist = {}, onBack = {},
        )
    }

    private fun showSettingsOf(rocket: UUID, vararg connected: Board) = show {
        SettingsScreen(store, syncer, scope, knownDevices = known, rocketId = rocket, links = links(connected))
    }

    /** What a board's row says. */
    private fun row(name: String): List<String> =
        compose.onNodeWithText(name).fetchSemanticsNode().config[SemanticsProperties.Text].map { it.text }

    private fun tap(text: String) {
        compose.onNodeWithText(text).performScrollTo().performClick()
        compose.waitForIdle()
    }

    // ── The list ─────────────────────────────────────────────────────────

    @Test
    fun theList_saysWhichBoardsFlyInEachRocket() {
        knows("BOARD1", "Bench 2", fcBoard = "M2")
        knows("BOARD2", "Main", fcBoard = "V10")
        val atlas = rocket("Atlas", board = "BOARD1")
        store.moveBoard("BOARD2", atlas)
        rocket("Borealis")
        showList(connect("BOARD1"))
        assertEquals(listOf(1, 1), listOf(count("Bench 2, Main"), count("No boards")))
        assertEquals(1, count("The connected board flies in this rocket"))
        assertEquals(1, count("Each rocket keeps its settings, recovery numbers and checklist."))
    }

    @Test
    fun aRocketIsDeleted_onceItWasSaidWhatBecomesOfItsBoards() {
        rocket("Atlas", board = "BOARD1")
        showList()
        compose.onNodeWithContentDescription("Rocket actions").performClick()
        compose.onNodeWithText("Delete…").performClick()
        assertEquals(
            1,
            count(
                "Deletes its settings and its checklist. Its boards become unassigned; nothing on them changes. This " +
                    "can't be undone.",
            ),
        )
        assertEquals("Atlas", store.rocketOfBoard("BOARD1")?.name)
        compose.onNodeWithText("Delete").performClick()
        compose.waitForIdle()
        assertTrue(store.rockets.value.isEmpty())
        assertNull(store.rocketOfBoard("BOARD1"))
    }

    /** The settings and the checklist, but no tick on it, and no board. */
    @Test
    fun aRocketIsDuplicated_withItsChecklist() {
        val atlas = pyroRocket("Atlas")
        store.moveBoard("BOARD1", atlas)
        val step = preflight.addStep(PreflightItem(title = "Pack the chute"), atlas)
        preflight.setChecked(step.id, true, atlas)
        showList()
        compose.onNodeWithContentDescription("Rocket actions").performClick()
        compose.onNodeWithText("Duplicate").performClick()
        compose.waitForIdle()

        val copy = store.rockets.value.single { it.id != atlas }.id
        assertEquals(store.settingsOf(atlas)?.pyroChannels, store.settingsOf(copy)?.pyroChannels)
        assertEquals(listOf("Board settings confirmed", "Pack the chute"), preflight.effectiveItems(copy).map { it.title })
        assertFalse(preflight.hasRunState(copy))
        assertTrue(preflight.isChecked(step.id, atlas))
        assertEquals(emptyList<String>(), store.boardsIn(copy))
    }

    // ── A rocket's page ──────────────────────────────────────────────────

    /** It assigns none: there is nothing to tap, and it says where that is done. */
    @Test
    fun aRocketsPage_showsTheBoardsThatFlyInIt() {
        val atlas = pyroRocket("Atlas")
        showPage(atlas)
        assertEquals(1, count("No boards fly in this rocket yet."))

        knows("BOARD1", "Bench 2", fcBoard = "M2")
        knows("BOARD2", "Main", fcBoard = "V10")
        store.moveBoard("BOARD1", atlas)
        store.moveBoard("BOARD2", atlas)
        store.delivered("BOARD2", setOf(ConfigGroup.PYRO))
        showPage(atlas, Board("BOARD2"))
        assertEquals(0, count("No boards fly in this rocket yet."))
        assertEquals(listOf("Bench 2", "Beetle", "Waiting to send: Pyro."), row("Bench 2"))
        assertEquals(
            TrColorsLight.statusWarn, compose.onNodeWithText("Waiting to send: Pyro.", useUnmergedTree = true).color(),
        )
        assertEquals(listOf("Main", "Connected", "Mantis"), row("Main"))
        compose.onNodeWithText("Main").assertHasNoClickAction()
        assertEquals(
            1,
            count("A board's rocket is picked on its page in My Devices, or from the dashboard while it is connected."),
        )
    }

    @Test
    fun aRocketsPage_opensItsSettings_andSaysHowTheyStand() {
        val atlas = rocket("Atlas")
        showPage(atlas)
        assertEquals(1, count("Not set yet. They are read from the next board that connects in this rocket."))
        store.edit(atlas) { it.copy(imuOrientSetting = 0) }
        assertEquals(1, count("What a board in this rocket is sent. Not set yet: ", substring = true))
        tap("Rocket Settings")
        assertEquals(1, settingsOpened)
    }

    // ── Its settings ─────────────────────────────────────────────────────

    /** Not those of the rocket the connected board flies in, and that board's power is nothing to them. */
    @Test
    fun aRocketsSettings_areItsOwn_whateverIsConnected() {
        val atlas = rocket("Atlas", board = "BOARD1")
        val borealis = rocket("Borealis")
        val board = connect("BOARD1")
        board.telemetry(railOn = false)
        val before = store.settingsOf(atlas)
        showSettingsOf(borealis, board)
        assertEquals(listOf(1, 0), listOf(count("Borealis"), count("Atlas")))
        assertEquals(
            1,
            count(
                "No board flies in this rocket yet. Changes are saved to the rocket and sent to the board you put in it.",
            ),
        )
        assertEquals(emptyList<String>(), OF_A_BOARD.filter { count(it) > 0 })

        tap("Manual")
        assertEquals(0, store.settingsOf(borealis)?.imuOrientSetting)
        assertEquals(before, store.settingsOf(atlas))
    }

    @Test
    fun aRocketsSettings_sayWhereAChangeGoes() {
        val atlas = rocket("Atlas", board = "BOARD1")
        showSettingsOf(atlas)
        assertEquals(
            1,
            count(
                "Changes are saved to the rocket and sent to its boards the next time each one is connected and powered on.",
            ),
        )
        assertEquals(
            1,
            count("Calibration, radio, network ID and firmware belong to a board. Connect the board to change them."),
        )

        val board = connect("BOARD1")
        showSettingsOf(atlas, board)
        assertEquals(1, count("Board ARD1 is connected: changes are sent to it now."))
        board.telemetry(railOn = false)
        assertEquals(1, count("Board ARD1 is connected but can't take changes yet. They are sent as soon as it can."))
        tap("Manual")
        assertEquals(1, count("Board ARD1: waiting to send IMU mounting."))
    }

    /** The store owes it all that the rocket has set.  A Beetle has no camera, so it waits for one of the two. */
    @Test
    fun aBeetle_waitsOnlyForWhatItHas() {
        knows("BOARD1", "Bench 2", fcBoard = "M2")
        val atlas = rocket("Atlas", board = "BOARD1")
        store.edit(atlas, own = setOf(ConfigGroup.CAMERA, ConfigGroup.PYRO)) { it }
        showPage(atlas)
        assertEquals(listOf("Bench 2", "Beetle", "Waiting to send: Pyro."), row("Bench 2"))
        showSettingsOf(atlas)
        assertEquals(1, count("Bench 2: waiting to send Pyro."))
        assertEquals(TrColorsLight.statusWarn, compose.onNodeWithText("Bench 2: waiting to send Pyro.").color())
        store.delivered("BOARD1", setOf(ConfigGroup.PYRO))
        assertEquals(0, count("waiting to send", substring = true))
        showPage(atlas)
        assertEquals(listOf("Bench 2", "Beetle"), row("Bench 2"))
    }

    /** Four channels that are off as the user wants them look like four that nobody set. */
    @Test
    fun theChannelsOfANewRocket_canBeSetAsTheyAre() {
        val atlas = rocket("Atlas")
        val factory = store.settingsOf(atlas)
        showSettingsOf(atlas)
        assertEquals(
            1, count(" They are read from the next board that connects in this rocket.", substring = true),
        )
        assertEquals(
            1,
            count("Not set yet: the next board keeps its own channels. Changing one channel sets all four as shown."),
        )
        assertEquals("opened, they are as they were", factory, store.settingsOf(atlas))

        tap("Use These Pyro Settings")
        assertEquals(setOf(ConfigGroup.PYRO), store.ownedBy(atlas))
        assertEquals(factory?.pyroChannels, store.settingsOf(atlas)?.pyroChannels)
        assertEquals(0, count("Use These Pyro Settings"))
    }

    /** A Beetle has no servos and no camera.  While another board flies in the rocket, or none, all are there. */
    @Test
    fun theSections_areThoseOfTheRocketsBoards() {
        knows("BOARD1", "Bench 2", fcBoard = "M2")
        knows("BOARD2", "Main", fcBoard = "V10")
        val atlas = rocket("Atlas", board = "BOARD1")
        showSettingsOf(atlas)
        assertEquals(emptyList<String>(), NOT_A_BEETLES.filter { count(it) > 0 })

        store.moveBoard("BOARD2", atlas)
        assertEquals(
            // The store edition is for the Beetle only.
            if (currentEdition == AppEdition.STORE) emptyList() else NOT_A_BEETLES,
            NOT_A_BEETLES.filter { count(it) > 0 },
        )
    }

    @Test
    fun valuesARocketWouldRefuse_areSaidUnderThem() {
        if (currentEdition == AppEdition.STORE) return
        val atlas = rocket("Atlas", board = "BOARD1")
        store.edit(atlas) {
            it.copy(
                servoHz = 30, pnNavGain = 0f, pidKp = -1f, rateCapDps = 0f, antennaOffsetKnown = true, antennaXMm = 3000,
                rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 0f, angleDeg = 800f)),
            )
        }
        val servo = "Frequency must be 40 to 400 Hz. Not sent until it is changed."
        val guidance = "Nav Gain must be above 0, up to 20. Not sent until it is changed."
        val board = connect("BOARD1")
        for (showThem in listOf({ showSettingsOf(atlas) }, { showSettings(board) })) {
            showThem()
            for (line in listOf(
                servo, guidance, "Kp, Ki and Kd can't be below 0. Not sent until it is changed.",
                "Rate Cap must be above 0, up to 2000°/s. Not sent until it is changed.",
                "Each Angle must be within 720° either way. Not sent until it is changed.",
                "Board X, Y and Z must be within 2000 mm either way. Not sent until it is changed.",
            )) {
                assertEquals(line, 1, count(line))
            }
        }

        // Guidance is off, and its fields are there to be changed all the same.
        type("Nav Gain (N)", "4")
        assertEquals(listOf(1, 0), listOf(count(servo), count(guidance)))
        assertNull(field("Nav Gain (N)"))
        type("Frequency Hz", "50")
        assertEquals(0, count(servo))
    }

    /** The buttons for the servo behind a fin, 1 to 4, don't fit beside their label. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w360dp-h640dp")
    fun everyServo_canBePickedOnANarrowScreen() {
        if (currentEdition == AppEdition.STORE) return
        showSettingsOf(rocket("Atlas"))
        compose.onNodeWithText("Servo here").performScrollTo()
        val widths = (1..4).map { n ->
            compose.onAllNodes(hasText("$n") and SemanticsMatcher.expectValue(SemanticsProperties.Role, Role.Button)).fetchSemanticsNodes().single().size.width
        }
        assertEquals("$widths", 1, widths.toSet().size)
    }

    // ── What is being typed ──────────────────────────────────────────────

    /** The settings can change at any moment: a board is read, or the rocket is edited elsewhere. */
    @Test
    fun aChangeElsewhere_doesNotTakeWhatIsBeingTyped() {
        val atlas = pyroRocket("Atlas")
        showSettingsOf(atlas)
        fill("Delay", "2.5")
        store.edit(atlas) { it.copy(pyro1TriggerValue = 3f) }
        assertEquals("2.5", field("Delay"))
        type("Delay", "2.5")
        assertEquals(2.5f, store.settingsOf(atlas)?.pyro1TriggerValue)

        store.edit(atlas) { it.copy(pyro1TriggerValue = 4f) }
        assertEquals("not typed in, it shows what is saved", "4.0", field("Delay"))
    }

    /** As in a connected board's settings, when the board is put in another rocket meanwhile. */
    @Test
    fun whatWasTyped_goesInTheRocketItWasTypedFor() {
        val atlas = pyroRocket("Atlas")
        val borealis = pyroRocket("Borealis")
        showSettingsOf(atlas)
        fill("Delay", "2.5")
        showSettingsOf(borealis)
        assertEquals("1.0", field("Delay"))
        assertEquals(
            listOf(2.5f, 1f), listOf(atlas, borealis).map { store.settingsOf(it)?.pyro1TriggerValue },
        )
    }

    /** The feet typed for one trigger are no seconds for the next. */
    @Test
    fun whatWasTyped_goesInBeforeAnotherTriggerIsPicked() {
        val atlas = pyroRocket("Atlas")
        store.edit(atlas) { it.copy(pyro1TriggerMode = PyroTriggerRule.MODE_ALTITUDE_ON_DESCENT, pyro1TriggerValue = 150f) }
        showSettingsOf(atlas)
        fill("Altitude", "300")
        tap("Trigger: Altitude on descent")
        assertEquals(91.44f, store.settingsOf(atlas)?.pyro1TriggerValue)
    }

    @Test
    fun aWaypointThatIsRemoved_takesNoOthersValueWithIt() {
        if (currentEdition == AppEdition.STORE) return
        val atlas = rocket("Atlas")
        store.edit(atlas) { s ->
            s.copy(rollWaypoints = listOf(0f, 10f, 20f).map { ProfileRollWaypoint(timeSeconds = 0f, angleDeg = it) })
        }
        showSettingsOf(atlas)
        val second = compose.onAllNodesWithText("Angle °")[1]
        second.performScrollTo().performTextReplacement("15")
        compose.onAllNodesWithText("✕")[0].performClick()
        compose.waitForIdle()
        assertEquals(listOf(15f, 20f), store.settingsOf(atlas)?.rollWaypoints?.map { it.angleDeg })
    }

    private companion object {
        /** What is a board's own, or done to one. */
        val OF_A_BOARD = listOf(
            "Calibration", "Radio", "Network", "Firmware", "Rocket is off", "Test Continuity", "Test Pyro Channel", "+10°",
        )
        val NOT_A_BEETLES = listOf("GNSS Antenna Offset", "Camera", "Servo control", "Guidance")
    }
}
