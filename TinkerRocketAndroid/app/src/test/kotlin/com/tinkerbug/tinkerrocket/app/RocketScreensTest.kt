package com.tinkerbug.tinkerrocket.app

import androidx.compose.material3.lightColorScheme
import androidx.compose.runtime.collectAsState
import androidx.compose.ui.layout.positionInRoot
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.SemanticsMatcher
import androidx.compose.ui.test.assertHasNoClickAction
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.isToggleable
import androidx.compose.ui.test.onAllNodesWithContentDescription
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onLast
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTextReplacement
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.TinkerRocketTheme
import com.tinkerbug.tinkerrocket.app.theme.TrColorsLight
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.AccelCalReadout
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.ChecklistId
import com.tinkerbug.tinkerrocket.session.PreflightItem
import com.tinkerbug.tinkerrocket.session.ProfileRollWaypoint
import com.tinkerbug.tinkerrocket.session.RocketProfile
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
 * typed for, or stays until it does.  What the rocket would refuse, and a change
 * that could not be saved, are said in red.
 */
@RunWith(AndroidJUnit4::class)
class RocketScreensTest : BoardTestBench() {

    private var settingsOpened = 0
    private var checklistOpened: ChecklistId? = null

    /** As the fleet has them. */
    private fun links(connected: Array<out Board>) = connected.associate { it.unitId to it.session }

    private fun showList(vararg connected: Board) = show {
        RocketsListScreen(
            store, known.devices.collectAsState().value, links(connected), scope, onOpen = {}, onBack = {},
        )
    }

    private fun showPage(rocket: UUID, vararg connected: Board) = show {
        RocketDetailScreen(
            rocket, store, syncer, preflight, known, links(connected), scope,
            onOpenSettings = { settingsOpened++ }, onOpenChecklist = { checklistOpened = it }, onBack = {},
        )
    }

    private fun showSettingsOf(rocket: UUID, vararg connected: Board) = show {
        SettingsScreen(store, syncer, scope, knownDevices = known, rocketId = rocket, links = links(connected))
    }

    /** What a board's row says: on its rocket's page the last with its name, under the one of its checklist. */
    private fun row(name: String): List<String> =
        compose.onAllNodesWithText(name).onLast().fetchSemanticsNode().config[SemanticsProperties.Text].map { it.text }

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
        assertEquals(1, count("Each rocket keeps its settings, recovery numbers and checklists."))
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
                "Deletes its settings and its checklists. Its boards become unassigned; nothing on them changes. This " +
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
        val list = ChecklistId(atlas, "BOARD1")
        val step = preflight.addStep(PreflightItem(title = "Pack the chute"), list)
        preflight.setChecked(step.id, true, list)
        showList()
        compose.onNodeWithContentDescription("Rocket actions").performClick()
        compose.onNodeWithText("Duplicate").performClick()
        compose.waitForIdle()

        val copy = store.rockets.value.single { it.id != atlas }.id
        assertEquals(store.settingsOf(atlas)?.pyroChannels, store.settingsOf(copy)?.pyroChannels)
        assertEquals(listOf("Board settings confirmed", "Pack the chute"), preflight.effectiveItems(ChecklistId(copy)).map { it.title })
        assertFalse(preflight.hasRunState(ChecklistId(copy)))
        assertTrue(preflight.isChecked(step.id, list))
        assertEquals(emptyList<String>(), store.boardsIn(copy))
    }

    // ── A rocket's page ──────────────────────────────────────────────────

    /** Each board in it has a checklist, and it has its own while there is none. */
    @Test
    fun aRocketsPage_hasARowForEachBoardsChecklist() {
        val atlas = rocket("Atlas")
        showPage(atlas)
        tap("Checklist")
        assertEquals(ChecklistId(atlas), checklistOpened)

        store.moveBoard("BOARD1", atlas)
        store.moveBoard("BOARD2", atlas)
        compose.waitForIdle()
        assertEquals(listOf(0, 1, 1), listOf(count("Checklist"), count("1 step"), count("0 steps")))
        tap("0 steps")
        assertEquals("the second board has none yet", ChecklistId(atlas, "BOARD2"), checklistOpened)
        tap("1 step")
        assertEquals("the first got the rocket's", ChecklistId(atlas, "BOARD1"), checklistOpened)
    }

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
        compose.onAllNodesWithText("Main").onLast().assertHasNoClickAction()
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

    /** The opened one's, while another rocket's board is connected. */
    @Test
    fun aRocketsNameAndNotes_areChangedOnItsPage() {
        rocket("Atlas", board = "BOARD1")
        val borealis = rocket("Borealis")
        showPage(borealis, connect("BOARD1"))
        assertEquals("Atlas", store.activeRocket?.name)

        type("Notes", "Long fins")
        tap("Rename")
        compose.onNode(hasText("Borealis") and hasSetTextAction()).performTextReplacement("Comet")
        assertEquals("not before OK", "Borealis", store.rocket(borealis)?.name)
        compose.onNodeWithText("OK").performClick()
        assertEquals(listOf("Atlas" to "", "Comet" to "Long fins"), store.rockets.value.map { it.name to it.notes })
        assertEquals(listOf(1, "Long fins"), listOf(count("Comet"), field("Notes")))
    }

    /** One board is synced at a time: another one in the rocket gets nothing by being connected. */
    @Test
    fun aBoardThatIsNotSynced_saysWhyItStillWaits() {
        knows("BOARD1", "Bench 2", fcBoard = "M2")
        knows("BOARD2", "Main", fcBoard = "V10")
        val atlas = rocket("Atlas", board = "BOARD1")
        store.moveBoard("BOARD2", atlas)
        val first = Board("BOARD1").also { it.reports() }
        val second = connect("BOARD2")
        store.delivered("BOARD1", ConfigGroup.entries.toSet())
        showPage(atlas, first, second)
        assertEquals("it waits for nothing", listOf("Bench 2", "Connected", "Beetle"), row("Bench 2"))

        store.edit(atlas) { it.copy(imuOrientSetting = 0) }
        val waits = "Waiting to send: IMU mounting."
        fun notWhile(synced: String) = "Not synced while $synced is. Tap this board's rocket on the dashboard to sync it."
        assertEquals(listOf("Bench 2", "Connected", "Beetle", waits, notWhile("Main")), row("Bench 2"))
        assertEquals("it is on its way", listOf("Main", "Connected", "Mantis", waits), row("Main"))
        assertEquals(
            TrColorsLight.statusWarn, compose.onNodeWithText(notWhile("Main"), useUnmergedTree = true).color(),
        )
        syncer.attach(first.session, store)
        assertEquals(listOf("Bench 2", "Connected", "Beetle", waits), row("Bench 2"))
        assertEquals(listOf("Main", "Connected", "Mantis", waits, notWhile("Bench 2")), row("Main"))

        store.delivered("BOARD2", setOf(ConfigGroup.IMU_ORIENT))
        store.edit(atlas) { it.copy(pyro1Enabled = true, pyro1TriggerValue = 200f) }
        assertEquals(
            "nor would it go", listOf("Main", "Connected", "Mantis", PYRO_1_NOT_SENT, notWhile("Bench 2")), row("Main"),
        )
        showPage(atlas, first)
        assertEquals("it is not connected", listOf("Main", "Mantis", PYRO_1_NOT_SENT), row("Main"))
    }

    /** Over everything else on them, until it is saved: the phone was full, and has room again. */
    @Test
    fun aChangeThatIsNotSaved_isSaidOnTheRocketsScreens() {
        val atlas = rocket("Atlas", board = "BOARD1")
        val board = connect("BOARD1")
        val inNone = Board("BOARD2").also { it.reports() }
        val station = Board("STATION", BleDeviceType.BASE_STATION).also { it.saysItIsABaseStation() }
        val screens = listOf(
            listOf("← Back", "Atlas", "Rename") to { showPage(atlas, board) },
            listOf("Rocket Settings") to { showSettingsOf(atlas, board) },
            listOf("Settings") to { showSettings(board) },
            listOf("Settings") to { showSettings(inNone) },
            listOf("Settings") to { showSettings(board, station) },
        )
        fun timesSaid() = screens.map { (_, showIt) -> showIt(); count(UNSAVED) }
        assertEquals(listOf(0, 0, 0, 0, 0), timesSaid())
        fillThePhone(atlas)
        store.edit(atlas) { it.copy(imuOrientSetting = 0) }
        for ((over, showIt) in screens) {
            showIt()
            assertEquals(lightColorScheme().error, compose.onNodeWithText(UNSAVED).color())
            val top = compose.onNodeWithText(UNSAVED).fetchSemanticsNode().positionInRoot.y
            val higher = compose.onAllNodes(SemanticsMatcher.keyIsDefined(SemanticsProperties.Text)).fetchSemanticsNodes()
                .filter { it.positionInRoot.y < top }
            assertEquals(over, higher.flatMap { it.config[SemanticsProperties.Text] }.map { it.text })
        }

        fillThePhone(atlas, full = false)
        store.saveAgain()
        assertEquals(listOf(0, 0, 0, 0, 0), timesSaid())
    }

    /** The numbers a landing is predicted with, while another rocket's board is connected. */
    @Test
    fun aRecoveryNumber_isTheOpenedRockets() {
        val atlas = rocket("Atlas", board = "BOARD1")
        val borealis = rocket("Borealis")
        val board = connect("BOARD1")
        assertEquals("Atlas", store.activeRocket?.name)
        val before = store.rocket(atlas)
        val screens = listOf(4100 to { showSettingsOf(borealis, board) }, 4200 to { showPage(borealis, board) })
        for ((apogee, showIt) in screens) {
            showIt()
            if (opens(RocketSettingsGroup.RECOVERY)) open(RocketSettingsGroup.RECOVERY)
            type("Apogee ft AGL", "$apogee")
            assertEquals(apogee.toDouble(), store.rocket(borealis)!!.apogeeAglFt, 0.0)
            assertEquals(before, store.rocket(atlas))
        }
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
        assertEquals(setOf(0), saidOnItsPages(OF_A_BOARD).values.toSet())

        open(RocketSettingsGroup.SENSORS)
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
        open(RocketSettingsGroup.SENSORS)
        tap("Manual")
        toFirstPage()
        assertEquals(1, count("Board ARD1: waiting to send IMU mounting."))
    }

    @Test
    fun aRocketsSettings_nameItsBoards() {
        knows("BOARD1", "Bench 2", fcBoard = "M2")
        val atlas = rocket("Atlas")
        showSettingsOf(atlas)
        fun one() = count("Board: ", substring = true)
        fun several() = count("Boards: ", substring = true)
        assertEquals(listOf(0, 0), listOf(one(), several()))
        store.moveBoard("BOARD1", atlas)
        assertEquals(listOf(1, 1, 0), listOf(count("Board: Bench 2"), one(), several()))
        store.moveBoard("BOARD2", atlas)
        assertEquals(listOf(1, 0, 1), listOf(count("Boards: Bench 2, Board ARD2"), one(), several()))
    }

    /** One board is synced at a time: a change goes to the other one after a tap on it. */
    @Test
    fun ofTwoConnectedBoards_theSyncedOneIsSentAChange() {
        val atlas = rocket("Atlas", board = "BOARD1")
        store.moveBoard("BOARD2", atlas)
        val first = Board("BOARD1").also { it.reports() }
        val second = connect("BOARD2")
        showSettingsOf(atlas, first, second)
        fun note(synced: String, other: String) = "Board $synced is connected: changes are sent to it now. Board " +
            "$other is connected but not synced: changes are sent to it once you tap its rocket on the dashboard."
        assertEquals(1, count(note(synced = "ARD2", other = "ARD1")))
        syncer.attach(first.session, store)
        assertEquals(1, count(note(synced = "ARD1", other = "ARD2")))
    }

    /** It is on its way to no board: each board's row says why, and its settings once. */
    @Test
    fun whatTheRocketWouldRefuse_saysWhy() {
        knows("BOARD1", "Bench 2", fcBoard = "M2")
        knows("BOARD2", "Main", fcBoard = "V10")
        val atlas = rocket("Atlas", board = "BOARD1")
        store.moveBoard("BOARD2", atlas)
        store.edit(atlas) { it.copy(imuOrientSetting = 0, pyro1Enabled = true, pyro1TriggerValue = 200f) }
        store.delivered("BOARD2", setOf(ConfigGroup.IMU_ORIENT))
        showPage(atlas)
        assertEquals(listOf("Bench 2", "Beetle", "Waiting to send: IMU mounting. $PYRO_1_NOT_SENT"), row("Bench 2"))
        assertEquals(listOf("Main", "Mantis", PYRO_1_NOT_SENT), row("Main"))
        showSettingsOf(atlas)
        assertEquals(
            listOf(1, 1, 0),
            listOf(
                count("Bench 2: waiting to send IMU mounting."), count(PYRO_1_NOT_SENT), count("Main: ", substring = true),
            ),
        )
        assertEquals(TrColorsLight.statusWarn, compose.onNodeWithText(PYRO_1_NOT_SENT).color())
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
        open(RocketSettingsGroup.PYRO)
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
        fun shown() = saidOnItsPages(NOT_A_BEETLES).filterValues { it > 0 }.keys.toList()
        assertEquals(emptyList<String>(), shown())

        store.moveBoard("BOARD2", atlas)
        assertEquals(
            // The store edition is for the Beetle only.
            if (currentEdition == AppEdition.STORE) emptyList() else NOT_A_BEETLES,
            shown(),
        )
    }

    /**
     * IMU Mounting shows the board's axes above the nose axis, as the six-face
     * screen does: the Beetle's as its picture, another board's in a line (the
     * store edition, for the Beetle, always draws them).  Pad auto-detect has
     * no axis to pick, and shows neither.  iOS twin:
     * testImuMountingShowsTheBoardsAxes.
     */
    @Test
    fun imuMounting_showsTheBoardsAxes() {
        knows("BOARD1", "Bench 2", fcBoard = "M2")
        knows("BOARD2", "Main", fcBoard = "V10")
        val beetle = rocket("Atlas", board = "BOARD1")
        val mantis = rocket("Borealis", board = "BOARD2")

        /** How many times the picture is shown, and the line. */
        fun axes(): List<Int> {
            compose.waitForIdle()
            val picture = compose.onAllNodesWithContentDescription(AccelCalReadout.BEETLE_AXES_DESCRIPTION)
            return listOf(picture.fetchSemanticsNodes().size, count(AccelCalReadout.BOARD_AXES))
        }
        for (rocket in listOf(beetle, mantis)) {
            showSettingsOf(rocket)
            open(RocketSettingsGroup.SENSORS)
            assertEquals("pad auto-detect", listOf(0, 0), axes())

            store.edit(rocket) { it.copy(imuOrientSetting = 0) } // Manual, nose +X
            val drawn = rocket == beetle || currentEdition == AppEdition.STORE
            assertEquals(if (drawn) listOf(1, 0) else listOf(0, 1), axes())
        }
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
        val flightStabilization = "Nav Gain must be above 0, up to 20. Not sent until it is changed."
        val board = connect("BOARD1")
        for (showThem in listOf({ showSettingsOf(atlas) }, { showSettings(board) })) {
            showThem()
            val lines = listOf(
                servo, flightStabilization, "Kp, Ki and Kd can't be below 0. Not sent until it is changed.",
                "Rate Cap must be above 0, up to 2000°/s. Not sent until it is changed.",
                "Each Angle must be within 720° either way. Not sent until it is changed.",
                "Board X, Y and Z must be within 2000 mm either way. Not sent until it is changed.",
            )
            for ((line, times) in saidOnItsPages(lines)) assertEquals(line, 1, times)
        }
        open(RocketSettingsGroup.CONTROL)

        // Flight stabilization is off, and its fields are there to be changed all the same.
        type("Nav Gain (N)", "4")
        assertEquals(listOf(1, 0), listOf(count(servo), count(flightStabilization)))
        assertNull(field("Nav Gain (N)"))
        type("Frequency Hz", "50")
        assertEquals(0, count(servo))
    }

    /** Under each field of a channel stands what it takes: gray, or red with what comes of a value it does not take. */
    @Test
    fun aPyroValueOutOfRange_saysThatItIsNotSent() {
        val atlas = rocket("Atlas")
        val channel = store.settingsOf(atlas)!!.copy(
            pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_LAUNCH, pyro1TriggerValue = 2f,
            pyro1UntilTiltOn = true,
        )
        val taken = listOf<Pair<String, (RocketProfile) -> RocketProfile>>(
            "The rocket accepts 0 to 60 s." to { it.copy(pyro1TriggerValue = -1f) },
            "The rocket accepts 20 to 90°." to { it.copy(pyro1MaxTiltEverDeg = 5) },
            "The rocket accepts 1 to 45°." to { it.copy(pyro1MaxTiltDeg = 50) },
            "The rocket accepts 10 to 32808 ft." to { it.copy(pyro1MinHeightM = 1f) },
            "The rocket accepts 10 to 3280 ft/s." to { it.copy(pyro1MinClimbMps = 1f) },
            "The rocket accepts 1 to 20°." to { it.copy(pyro1UntilTiltDeg = 0) },
            "The rocket accepts 2 to 60 s." to { it.copy(pyro1UntilMaxDelayS = 1f) },
        )
        val notSent = " Not sent until it is changed."
        store.edit(atlas) { channel }
        showSettingsOf(atlas)
        open(RocketSettingsGroup.PYRO)
        assertEquals(0, count(notSent, substring = true))
        for ((range, _) in taken) {
            assertEquals(range, lightColorScheme().onSurfaceVariant, compose.onNodeWithText(range).color())
        }
        for ((range, change) in taken) {
            store.edit(atlas) { change(channel) }
            assertEquals(1, count(notSent, substring = true))
            assertEquals(range, lightColorScheme().error, compose.onNodeWithText(range + notSent).color())
        }
    }

    /** The buttons for the servo behind a fin, 1 to 4, don't fit beside their label. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w360dp-h640dp")
    fun everyServo_canBePickedOnANarrowScreen() {
        if (currentEdition == AppEdition.STORE) return
        showSettingsOf(rocket("Atlas"))
        open(RocketSettingsGroup.CONTROL)
        compose.onNodeWithText("Servo here").performScrollTo()
        val widths = (1..4).map { n ->
            compose.onAllNodes(hasText("$n") and SemanticsMatcher.expectValue(SemanticsProperties.Role, Role.Button)).fetchSemanticsNodes().single().size.width
        }
        assertEquals("$widths", 1, widths.toSet().size)
    }

    /** On a narrow phone: what has no room beside another thing goes under it, or wraps. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w320dp-h640dp-hdpi", fontScale = 2f)
    fun theLargestText_cutsNothingOffARocketsScreens() {
        val atlas = rocket("Atlas Second Stage")
        store.edit(atlas) {
            it.copy(
                pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_LAUNCH, pyro1TriggerValue = 45f,
                pyro1UntilTiltOn = true, pyro1UntilMaxDelayS = 50f, imuOrientSetting = 4, cameraType = 2,
                flightStabilizationEnabled = true, pidKi = 0.00125f, servoBias1 = -150,
                rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 12.5f, angleDeg = -180f)),
            )
        }
        showPage(atlas)
        assertEquals(emptyList<String>(), compose.cut() + compose.broken())

        // The theme's text is larger than what stands in for it without one.
        show { TinkerRocketTheme { SettingsScreen(store, syncer, scope, rocketId = atlas) } }
        assertEquals(emptyList<String>(), compose.cut() + compose.broken())
        for (group in RocketSettingsGroup.entries.filter(::opens)) {
            open(group)
            assertEquals(group.title, emptyList<String>(), compose.cut() + compose.broken())
        }
        open(RocketSettingsGroup.PYRO)
        // As they are drawn: one that is squeezed out has no width of its own.
        val switches = compose.onAllNodes(isToggleable()).fetchSemanticsNodes().map { it.layoutInfo.coordinates }
            .map { it.positionInRoot().x + it.size.width }
        assertEquals("$switches", 1, switches.toSet().size)
    }

    /** As many in a line as the widest value or label leaves room for, and as many in the next. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w360dp-h640dp-hdpi")
    fun theFieldsOfARow_goOnBelowWhereAValueHasNoRoom() {
        if (currentEdition == AppEdition.STORE) return   // it shows none beside each other
        val atlas = rocket("Atlas")
        show { TinkerRocketTheme { SettingsScreen(store, syncer, scope, rocketId = atlas) } }
        open(RocketSettingsGroup.CONTROL)
        fun lines(vararg labels: String): List<Int> {
            val tops = labels.map { compose.onNode(hasText(it) and hasSetTextAction()).getUnclippedBoundsInRoot().top }
            return tops.map(tops.distinct()::indexOf)
        }
        val gains = arrayOf("Kp", "Ki", "Kd")
        val biases = arrayOf("Bias 1", "Bias 2", "Bias 3", "Bias 4")
        assertEquals(listOf(listOf(0, 0, 0), listOf(0, 0, 0, 0)), listOf(lines(*gains), lines(*biases)))

        store.edit(atlas) { it.copy(pidKi = 0.000125f, servoBias2 = -1500) }
        compose.waitForIdle()
        assertEquals(listOf(listOf(0, 1, 2), listOf(0, 0, 1, 1)), listOf(lines(*gains), lines(*biases)))
        assertEquals(emptyList<String>(), compose.cut())
    }

    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w360dp-h640dp-xxhdpi")
    fun theLongestNotes_canBeOpened() {
        val atlas = rocket("Atlas")
        store.updateRocket(atlas) { it.copy(notes = "wadding ".repeat(4_000)) }
        show { SettingsScreen(store, syncer, scope, rocketId = atlas) }
        open(RocketSettingsGroup.RECOVERY)
        assertEquals(32_000, field("Notes")?.length)
    }

    // ── What is being typed ──────────────────────────────────────────────

    /** The settings can change at any moment: a board is read, or the rocket is edited elsewhere. */
    @Test
    fun aChangeElsewhere_doesNotTakeWhatIsBeingTyped() {
        val atlas = pyroRocket("Atlas")
        showSettingsOf(atlas)
        open(RocketSettingsGroup.PYRO)
        fill("Delay", "2.5")
        store.edit(atlas) { it.copy(pyro1TriggerValue = 3f) }
        assertEquals("2.5", field("Delay"))
        type("Delay", "2.5")
        assertEquals(2.5f, store.settingsOf(atlas)?.pyro1TriggerValue)

        store.edit(atlas) { it.copy(pyro1TriggerValue = 4f) }
        assertEquals("not typed in, it shows what is saved", "4.0", field("Delay"))
    }

    /** It is sent as it was typed. */
    @Test
    fun aDelayInHundredths_isNotShownRounded() {
        val atlas = pyroRocket("Atlas")
        showSettingsOf(atlas)
        open(RocketSettingsGroup.PYRO)
        type("Delay", "0.25")
        assertEquals(listOf(0.25f, "0.25"), listOf(store.settingsOf(atlas)?.pyro1TriggerValue, field("Delay")))
    }

    /** As in a connected board's settings, when the board is put in another rocket meanwhile. */
    @Test
    fun whatWasTyped_goesInTheRocketItWasTypedFor() {
        val atlas = pyroRocket("Atlas")
        val borealis = pyroRocket("Borealis")
        showSettingsOf(atlas)
        open(RocketSettingsGroup.PYRO)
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
        open(RocketSettingsGroup.PYRO)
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
        open(RocketSettingsGroup.CONTROL)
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
        val NOT_A_BEETLES = listOf("GNSS Antenna Offset", "Camera", "Servo control", "Flight stabilization")
        const val UNSAVED = "The last change is not saved on this phone. Check its free storage."
    }
}
