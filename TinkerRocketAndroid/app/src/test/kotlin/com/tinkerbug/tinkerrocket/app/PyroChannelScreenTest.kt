package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.LocalOnBackPressedDispatcherOwner
import androidx.activity.OnBackPressedDispatcher
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.requiredSize
import androidx.compose.foundation.layout.wrapContentSize
import androidx.compose.material3.Surface
import androidx.compose.runtime.Composable
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Rect
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.layout.positionInRoot
import androidx.compose.ui.platform.LocalWindowInfo
import androidx.compose.ui.platform.WindowInfo
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.hasAnyAncestor
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.isDialog
import androidx.compose.ui.test.isToggleable
import androidx.compose.ui.test.onFirst
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithTag
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.unit.DpSize
import androidx.compose.ui.unit.dp
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleOwner
import androidx.lifecycle.LifecycleRegistry
import androidx.lifecycle.compose.LocalLifecycleOwner
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.app.theme.TinkerRocketTheme
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.AboveApogee
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.PyroChannelText
import com.tinkerbug.tinkerrocket.session.PyroDelivery
import com.tinkerbug.tinkerrocket.session.PyroDirectResult
import com.tinkerbug.tinkerrocket.session.PyroRocket
import com.tinkerbug.tinkerrocket.session.PyroTestText
import com.tinkerbug.tinkerrocket.session.UnitSystem
import java.util.UUID
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * The page of one pyro channel, from its tile on the dashboard and from
 * Settings: nothing is the rocket's before Save, and a change is not lost
 * without a question.  iOS twin: PyroChannelViewTests.swift.
 */
@RunWith(AndroidJUnit4::class)
class PyroChannelScreenTest : BoardTestBench() {

    private val page = PyroChannelPage()

    /** The board, while its link is up. */
    private var connected by mutableStateOf<Board?>(null)
    private var turns by mutableStateOf(0)
    private var shown = fleet
    private var tool by mutableStateOf<String?>(null)
    private var back: OnBackPressedDispatcher? = null

    private lateinit var atlas: UUID

    /** Atlas has a main at 300 ft on CH1, which its board has. */
    private fun atlasWithItsBoard(link: Boolean = true): Board? {
        atlas = rocket("Atlas", board = "BOARD1")
        knows("BOARD1", "Beetle", fcBoard = "M2")
        store.edit(atlas, own = setOf(ConfigGroup.PYRO)) {
            it.copy(pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_ALTITUDE_ON_DESCENT, pyro1TriggerValue = 91.44f)
        }
        store.delivered("BOARD1", setOf(ConfigGroup.PYRO))
        return if (link) linked() else null
    }

    private fun linked(pyro: String = CH1): Board = Board("BOARD1").also {
        syncer.attach(it.session, store)
        it.reports(pyro)
        connected = it
    }

    /** What the app has over everything ([MainActivity]). */
    private fun showUnderThePage(content: @Composable () -> Unit) = show {
        key(turns) {
            TinkerRocketTheme {
                CompositionLocalProvider(LocalUnitSystem provides UnitSystem.IMPERIAL, LocalPyroChannelPage provides page) {
                    back = LocalOnBackPressedDispatcherOwner.current?.onBackPressedDispatcher
                    Box {
                        Surface(Modifier.coveredBy(page)) { content() }
                        PyroChannelPageHost(
                            page, shown, store, syncer, known, scope,
                            connected?.let { mapOf(it.unitId to it.session) }.orEmpty(),
                        )
                    }
                }
            }
        }
    }

    private fun showTiles(board: Board) {
        shown = fleetOf(board)
        showUnderThePage {
            DashboardScreen(
                shown, board.device, syncer = syncer, profileStore = store, onOpenSettings = {}, tool = tool, onTool = { tool = it },
            )
        }
    }

    private fun showTheSettings(board: Board?) = showUnderThePage {
        if (board != null) {
            SettingsScreen(store, syncer, scope, board.session, knownDevices = known)
        } else {
            SettingsScreen(store, syncer, scope, knownDevices = known, rocketId = atlas)
        }
    }

    private fun tap(text: String) {
        compose.onNodeWithText(text).performScrollTo().performClick()
        compose.waitForIdle()
    }

    /** A button of the bar, or of the question. */
    private fun press(text: String) {
        compose.onNodeWithText(text).performClick()
        compose.waitForIdle()
    }

    private fun cancel() {
        compose.onNodeWithContentDescription("Cancel").performClick()
        compose.waitForIdle()
    }

    private fun goBack() {
        compose.runOnIdle { back!!.onBackPressed() }
        compose.waitForIdle()
    }

    private fun toggleEnabled() {
        compose.onAllNodes(isToggleable()).onFirst().performClick()
        compose.waitForIdle()
    }

    private fun pick(trigger: String, from: String) {
        tap("Trigger: $from")
        press(trigger)
    }

    private fun says(vararg texts: String) = texts.map { count(it) }

    private val channel1 get() = store.settingsOf(atlas)!!.pyroChannels[0]
    private val owed get() = store.owedTo("BOARD1")

    // ── From the tile ────────────────────────────────────────────────────

    /** The case the page is for: another trigger, and the old number does not go to the rocket in the new unit. */
    @Test
    fun anotherTrigger_isSentOnlyOnSave() {
        val board = atlasWithItsBoard()!!
        showTiles(board)
        tap("CH 1")
        assertEquals(listOf(1, 1, 0), says("CH1 · Atlas", "The flight computer holds: 300ft AGL on descent.", "CH 1"))
        assertEquals("300", field("Altitude AGL"))

        pick("Time after apogee", from = "Altitude on descent")
        assertEquals("", field("Delay"))
        assertEquals(1, count("Enter a number. The rocket accepts 0 to 120 s."))
        compose.onNodeWithText("Save").assertIsNotEnabled()
        fill("Delay", "1.5")
        assertEquals(91.44f, channel1.value)
        assertEquals(emptySet<ConfigGroup>(), owed)

        press("Save")
        assertFalse(page.isOpen)
        assertEquals(listOf<Any>(true, 0, 1.5f), listOf(channel1.enabled, channel1.mode, channel1.value))

        // The tile has the board's setting until the board reports the new one.
        assertEquals(1, count(PyroDelivery.Sending.text))
        repeat(8) {
            nowMs += 1_250
            board.telemetry()
        }
        board.reports(""""p1e":true,"p1m":0,"p1v":1.5""")
        assertEquals(listOf(1, 0), says("1.5s after apogee", PyroDelivery.Sending.text))
    }

    /**
     * A main typed in the wrong unit would come out at the top.  It is said,
     * with where the other number is, and it holds up no Save.
     */
    @Test
    fun aMainAboveTheExpectedApogee_isPointedOut() {
        val board = atlasWithItsBoard()!!
        store.updateRocket(atlas) { it.copy(apogeeAglFt = 1000.0) }
        showTiles(board)
        tap("CH 1")
        val line = AboveApogee.editorLine(channel1.copy(value = 1524f), 1000.0, UnitSystem.IMPERIAL)!!
        assertEquals(0, count(line))
        fill("Altitude AGL", "5000")
        assertEquals(1, count(line))
        fill("Altitude AGL", "900")
        assertEquals(0, count(line))
        fill("Altitude AGL", "5000")
        press("Save")
        assertFalse(page.isOpen)
        assertEquals(1524f, channel1.value, 0.01f)
    }

    @Test
    fun withoutChanges_itClosesAtOnce() {
        showTiles(atlasWithItsBoard()!!)
        for (leave in listOf(::cancel, ::goBack)) {
            tap("CH 1")
            assertTrue(page.isOpen)
            leave()
            assertFalse(page.isOpen)
        }
        assertEquals(1, count("CH 1"))
    }

    @Test
    fun cancelAndBack_askWhenSomethingChanged() {
        showTiles(atlasWithItsBoard()!!)
        for (leave in listOf(::cancel, ::goBack)) {
            tap("CH 1")
            toggleEnabled()
            leave()
            assertEquals(
                listOf(1, 1), says("Save changes to CH1?", "The flight computer still has 300ft AGL on descent."),
            )
            press("Keep Editing")
            assertTrue(page.isOpen)
            assertTrue(channel1.enabled)
            leave()
            press("Discard")
            assertFalse(page.isOpen)
            assertTrue(channel1.enabled)
            assertEquals(emptySet<ConfigGroup>(), owed)
        }
    }

    /** Switched off, the trigger stays what it was. */
    @Test
    fun theQuestion_saves() {
        showTiles(atlasWithItsBoard()!!)
        tap("CH 1")
        toggleEnabled()
        cancel()
        compose.onNode(hasText("Save") and hasAnyAncestor(isDialog())).performClick()
        compose.waitForIdle()
        assertFalse(page.isOpen)
        assertEquals(listOf<Any>(false, 1, 91.44f), listOf(channel1.enabled, channel1.mode, channel1.value))
    }

    /** There is nothing to save while the number is missing. */
    @Test
    fun anUnfinishedChange_canOnlyBeDiscarded() {
        showTiles(atlasWithItsBoard()!!)
        tap("CH 1")
        pick("Time after apogee", from = "Altitude on descent")
        cancel()
        assertEquals("only the bar's", listOf(1, 1, 1, 1), says("Discard changes to CH1?", "Save", "Discard", "Keep Editing"))
        press("Discard")
        assertEquals(91.44f, channel1.value)
    }

    /** What is typed stays while the link drops and comes back and the phone is turned, and Save works in between. */
    @Test
    fun whatIsTyped_outlivesTheLinkAndATurnedPhone() {
        val board = atlasWithItsBoard()!!
        showTheSettings(board)
        open(RocketSettingsGroup.PYRO)
        tap("CH1")
        fill("Altitude AGL", "400")
        // Settings closes with the link: the page is over the front page then.
        syncer.detach()
        connected = null
        showUnderThePage {}
        assertEquals("400", field("Altitude AGL"))
        assertEquals(1, count(PyroChannelText.notConnected("Beetle")))
        assertEquals(0, count("The flight computer holds", substring = true))
        turns++
        assertEquals("400", field("Altitude AGL"))

        linked()
        assertEquals("400", field("Altitude AGL"))
        assertEquals(1, count("The flight computer holds: 300ft AGL on descent."))

        syncer.detach()
        connected = null
        goBack()
        assertEquals(listOf(1, 1), says("Save changes to CH1?", "They are not saved yet."))
        press("Keep Editing")
        press("Save")
        assertEquals(121.92f, channel1.value, 0.01f)
        assertEquals(setOf(ConfigGroup.PYRO), owed)
    }

    /** With two channels that the rocket refuses, each would wait for the other. */
    @Test
    fun aChannel_canBeSavedWhileAnotherIsRefused() {
        val board = atlasWithItsBoard()!!
        store.edit(atlas) {
            it.copy(pyro1TriggerValue = 2f, pyro3Enabled = true, pyro3TriggerMode = 0, pyro3TriggerValue = 500f)
        }
        showTiles(board)
        tap("CH 1")
        assertEquals(1, count(PyroChannelText.otherRefused(3)))
        fill("Altitude AGL", "300")
        press("Save")
        assertEquals(91.44f, channel1.value, 0.01f)
        assertEquals("in the readiness and under the tiles", 2, count(PYRO_1_NOT_SENT.replace("channel 1", "channel 3")))
    }

    /** A board in no rocket has no channels of its own to set. */
    @Test
    fun theTile_opensNothingForABoardInNoRocket() {
        val board = linked()
        showTiles(board)
        tap("CH 1")
        assertFalse(page.isOpen)
    }

    /** The flight computer reads every channel by itself, so nothing asks for it (owner, 2026-12-28). */
    @Test
    fun theReading_isAlwaysThere() {
        val board = atlasWithItsBoard()!!
        // Battery good, CH1 in use. Closed or open, closed, open and not read.
        fun reads(ch1: Int, fired: Int = 0) = board.says(
            """{"st":"READY","fs":16,"vol":7.9,"ps":$fired,"h":${1 shl 10 or (ch1 shl 12) or (ch1 shl 24) or (1 shl 26) or (3 shl 28)}}""",
        )
        reads(1)
        showTiles(board)
        assertEquals(listOf(2, 1, 1), listOf("CONT", "OPEN", "Not Read").map { count(it) })
        // The lead comes off after a test fire.
        reads(3, fired = 4)
        compose.waitForIdle()
        assertEquals(listOf(1, 2, 1, 1), listOf("CONT", "OPEN", "Not Read", "FIRED").map { count(it) })
        assertEquals(0, count("Test Continuity"))

        reads(1)
        tap("CH 1")
        assertEquals(listOf(1, 1, 1), listOf("Continuity", "CONT", PyroChannelText.TEST).map { count(it) })
        assertEquals(0, count("Test Continuity"))
    }

    /** The reading and the test fire are on the page, with what is typed still there after the test. */
    @Test
    fun theTest_isOnThePage() {
        showTiles(atlasWithItsBoard()!!)
        tap("CH 1")
        fill("Altitude AGL", "400")
        assertEquals(1, count("Continuity"))
        tap(PyroChannelText.TEST)
        assertEquals("the test fire is up", 0, count("CH1 · Atlas"))
        // What the board holds, not what is typed.
        assertEquals(listOf(1, 1, 0), says("Atlas, CH1", "Set to 300ft AGL on descent", "VIA LoRa"))
        goBack()
        assertEquals("400", field("Altitude AGL"))
    }

    // ── The test ─────────────────────────────────────────────────────────

    /** The button under the tiles asks which channel, and an unused one can be tested, too. */
    @Test
    fun theButtonUnderTheTiles_asksWhichChannel() {
        val board = atlasWithItsBoard()!!
        showTiles(board)
        assertEquals("on its own link nobody stands back by radio", 0, count(PyroTestText.STAND_BACK))
        tap(PyroTestText.BUTTON)
        assertEquals(
            listOf(1, 1, 1, 1, 3, 4),
            says("Test Pyro Channel · Atlas", "CH1", "CH4", "300ft AGL on descent", "Disabled", "Test"),
        )
        tap("CH3")
        assertEquals(listOf(1, 1, 1), says("Atlas, CH3", "Disabled. The test fires it anyway.", "FIRE"))
        assertEquals("it has not said which board it is", 0, count("Board ID 1"))
        board.says("""{"type":"config_identity","uid":"BOARD1","dt":"R","rid":1}""")
        assertEquals(1, count("Board ID 1"))
        goBack()
        assertEquals("back to the list", 1, count("Test Pyro Channel · Atlas"))
        goBack()
        assertEquals("and to the tiles", 1, count(PyroTestText.BUTTON))
    }

    /** The rocket refuses these.  The button stays, gray, with the reason, wherever it is. */
    @Test
    fun aTestThatCannotRun_saysWhy() {
        val board = atlasWithItsBoard()!!
        showTiles(board)
        for ((frame, why) in listOf(
            """{"st":"READY","fs":0}""" to "The flight computer is off",
            """{"st":"INFLIGHT","fs":16}""" to "The rocket is in flight",
            """{"st":"LANDED","fs":16}""" to "The rocket has landed. Restart the flight computer to test.",
        )) {
            board.says(frame)
            assertEquals(why, 1, count(why))
            compose.onNodeWithText(PyroTestText.BUTTON).assertIsNotEnabled()
            tap("CH 1")
            assertEquals("$why, on the page", 1, count(why))
            compose.onNodeWithText(PyroChannelText.TEST).assertIsNotEnabled()
            cancel()
        }
        board.telemetry()
        compose.waitForIdle()
        compose.onNodeWithText(PyroTestText.BUTTON).assertIsEnabled()
    }

    /** The countdown ran on behind the lock screen, a call or the shade, with its stop button out of reach. */
    @Test
    fun aCoveredScreen_stopsTheCountdown() {
        val board = atlasWithItsBoard()!!
        val phone = Phone()
        val target = PyroRocket("Atlas", boardId = null, channels = null).target(1, UnitSystem.IMPERIAL)
        show {
            TinkerRocketTheme {
                CompositionLocalProvider(LocalLifecycleOwner provides phone, LocalWindowInfo provides phone) {
                    PyroTestFireScreen(board.session, target, onClose = {})
                }
            }
        }
        for (cover in listOf(phone::pause, phone::pullTheShade)) {
            compose.onNodeWithText("FIRE").performClick()
            assertEquals(listOf(1, 0, 0), says("STOP", "FIRE", PyroTestText.COVERED))
            cover()
            assertEquals(listOf(0, 1, 1), says("STOP", "FIRE", PyroTestText.COVERED))
            phone.back()
            assertEquals("it does not go on by itself", listOf(0, 1, 1), says("STOP", "FIRE", PyroTestText.COVERED))
        }
        assertEquals("nothing was fired", emptyList<List<Byte>>(), board.sent(36))
    }

    /** The rocket refuses a fire without a word, and the screen said only that the command was sent. */
    @Test
    fun overBluetooth_theTestScreenSaysWhetherTheRocketFired() {
        val board = atlasWithItsBoard()!!
        fun reads(health: Int, pyro: Int) = board.says("""{"st":"READY","fs":16,"h":${health shl 24},"ps":$pyro}""")
        fun fire() {
            compose.onNodeWithText("FIRE").performClick()
            compose.mainClock.advanceTimeBy(10_500)
            assertEquals(1, count("FIRE SENT"))
        }
        reads(health = 1, pyro = 2)
        showTiles(board)
        tap(PyroTestText.BUTTON)
        tap("CH1")
        fire()
        compose.mainClock.advanceTimeBy(5_000)
        assertEquals(1, count(PyroDirectResult.NOT_REPORTED.text(1)))
        assertEquals(listOf<List<Byte>>(listOf(36, 1)), board.sent(36))
        reads(health = 3, pyro = 4)
        assertEquals("a report that comes late", listOf(1, 0), says(PyroDirectResult.FIRED.text(1), PyroDirectResult.NOT_REPORTED.text(1)))

        fire()
        assertEquals("not before this one is over", 0, count(PyroDirectResult.FIRED.text(1)))
        compose.mainClock.advanceTimeBy(5_000)
        assertEquals(listOf(1, 0), says(PyroDirectResult.FIRED_EARLIER.text(1), PyroDirectResult.FIRED.text(1)))
    }

    /**
     * `GAP-E4`: a phone on its side, and half of a split screen.  FIRE and STOP
     * are whole and on the screen in every shape, they were squeezed to a strip
     * where the screen is low; and a countdown goes on from one shape to the
     * next, which a turned phone used to end.
     */
    @Test
    @Config(qualifiers = "w900dp-h900dp-mdpi")
    fun onALowScreen_fireAndStopAreWhole() {
        val board = atlasWithItsBoard()!!
        val phone = Phone()
        val target = PyroRocket("Atlas", boardId = null, channels = null).target(1, UnitSystem.IMPERIAL)
        var shape by mutableStateOf(DpSize(411.dp, 800.dp))
        show {
            TinkerRocketTheme {
                CompositionLocalProvider(LocalLifecycleOwner provides phone, LocalWindowInfo provides phone) {
                    Box(Modifier.wrapContentSize(Alignment.TopStart, unbounded = true).requiredSize(shape).testTag("screen")) {
                        PyroTestFireScreen(board.session, target, onClose = {})
                    }
                }
            }
        }
        // Upright; on its side, with and without the phone's bars; a small phone
        // on its side; half a screen, upright and on its side; and next to nothing.
        val shapes = listOf(411 to 800, 720 to 360, 632 to 336, 568 to 320, 411 to 380, 400 to 360, 320 to 240)
        fun isWhole(button: String) {
            for ((wide, high) in shapes) {
                shape = DpSize(wide.dp, high.dp)
                compose.waitForIdle()
                val at = compose.onNodeWithText(button).fetchSemanticsNode()
                val screen = compose.onNodeWithTag("screen").fetchSemanticsNode().boundsInRoot
                val bounds = Rect(at.positionInRoot, Size(at.size.width.toFloat(), at.size.height.toFloat()))
                assertEquals("$button on $wide x $high", Size(140f, 140f), bounds.size)
                assertTrue("$button on $wide x $high is at $bounds", screen.contains(bounds.topLeft) && screen.contains(bounds.bottomRight - Offset(1f, 1f)))
            }
        }
        isWhole("FIRE")
        compose.onNodeWithText("FIRE").performClick()
        isWhole("STOP")
        assertEquals("it still counts", listOf(1, 0), says("FIRING IN", PyroTestText.COVERED))
        compose.onNodeWithText("STOP").performClick()
        assertEquals(listOf(1, 0), says("FIRE", "STOP"))
        assertEquals("nothing was fired", emptyList<List<Byte>>(), board.sent(36))
    }

    private inner class Phone : LifecycleOwner, WindowInfo {
        private val state = LifecycleRegistry.createUnsafe(this).apply { currentState = Lifecycle.State.RESUMED }
        override val lifecycle: Lifecycle get() = state
        override var isWindowFocused by mutableStateOf(true)

        fun pause() = compose.runOnIdle { state.currentState = Lifecycle.State.STARTED }
        fun pullTheShade() = compose.runOnIdle { isWindowFocused = false }
        fun back() = compose.runOnIdle {
            state.currentState = Lifecycle.State.RESUMED
            isWindowFocused = true
        }
    }

    // ── Through a base station ───────────────────────────────────────────

    /** Atlas and Big Blue are on the radio, and the base station follows Atlas. */
    private fun overTheRadio(): Board {
        atlasWithItsBoard(link = false)
        rocket("Big Blue", board = "BOARD2")
        knows("BOARD2", "Backup", fcBoard = "M2", boardId = 2)
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation(NETWORK)
        station.hears(boardId = 1, name = "Beetle")
        showTiles(station)
        return station
    }

    /** The tile looked like a setting, and opened a test fire (user, 2026-12-28). */
    @Test
    fun overTheRadio_theTileOpensThePage_toLookAt() {
        overTheRadio()
        tap("CH 1")
        assertFalse("nothing can be changed there", page.isOpen)
        assertEquals(
            listOf(1, 1, 1, 1, 1, 1, 1, 0),
            says("CH1 · Atlas", "Enabled", "Yes", "Altitude on descent", "300 ft", PyroTestText.TO_CHANGE, PyroTestText.STAND_BACK, "Save"),
        )
        assertEquals(0, compose.onAllNodes(isToggleable()).fetchSemanticsNodes().size)
        tap(PyroChannelText.TEST)
        assertEquals(listOf(1, 1, 1, 1), says("Atlas, CH1", "Board ID 1", "Set to 300ft AGL on descent", "VIA LoRa"))
        goBack()
        goBack()
        tap("CH 3")
        assertEquals(listOf(1, 1, 0), says("CH3 · Atlas", "No", "Trigger"))
    }

    /** The app has not seen what the board of Big Blue holds, and says how it gets that. */
    @Test
    fun overTheRadio_settingsTheAppHasNotSeen_areUnknown() {
        val station = overTheRadio()
        station.hears(boardId = 2, name = "Backup")
        station.session.setFocusRocket(2)
        compose.waitForIdle()
        tap("CH 1")
        assertEquals(
            listOf(1, 1, 1, 0),
            says("CH1 · Big Blue", PyroTestText.UNKNOWN, PyroRocket.UNKNOWN_NOTE, PyroTestText.TO_CHANGE),
        )
        tap(PyroChannelText.TEST)
        assertEquals(listOf(1, 1, 1), says("Big Blue, CH1", "Board ID 2", PyroTestText.UNKNOWN))
    }

    /** A change of them waits on this phone, so the board would fire by its old ones (#2157 GAP-B2). */
    @Test
    fun overTheRadio_aChangeThatWaits_isSaid() {
        overTheRadio()
        assertEquals(listOf(0, 0), says(PyroRocket.OWED_NOTE, PyroRocket.UNKNOWN_NOTE))
        store.edit(atlas) { it.copy(pyro1TriggerValue = 121.92f) }
        compose.waitForIdle()
        assertEquals(listOf(1, 0, 4), says(PyroRocket.OWED_NOTE, PyroRocket.UNKNOWN_NOTE, PyroTestText.UNKNOWN))
        fun noteColor() = compose.onNodeWithText(PyroRocket.OWED_NOTE, useUnmergedTree = true).color()
        val warns = noteColor()
        tap("CH 1")
        assertEquals(listOf(1, 1, 0), says(PyroRocket.OWED_NOTE, PyroTestText.UNKNOWN, PyroTestText.TO_CHANGE))
        assertEquals(warns, noteColor())
        goBack()
        // With no channel on, there is nothing to warn of.
        store.edit(atlas) { it.copy(pyro1Enabled = false) }
        compose.waitForIdle()
        assertNotEquals(warns, noteColor())
    }

    /** The page and the test are of the rocket they were opened for, whichever the base station follows by then. */
    @Test
    fun overTheRadio_aPageStaysWithItsRocket() {
        val station = overTheRadio()
        station.hears(boardId = 2, name = "Backup")
        val moved = "The base station now follows another rocket"
        tap("CH 1")
        station.session.setFocusRocket(2)
        assertEquals(listOf(1, 1, 1, 0), says("CH1 · Atlas", "300 ft", moved, "Continuity"))
        compose.onNodeWithText(PyroChannelText.TEST).assertIsNotEnabled()

        station.session.setFocusRocket(1)
        assertEquals(0, count(moved))
        tap(PyroChannelText.TEST)
        station.session.setFocusRocket(2)
        assertEquals(listOf(1, 1, 1), says("Atlas, CH1", "Board ID 1", moved))
        compose.onNodeWithText("FIRE").performClick()
        assertEquals("no countdown", 1, count("FIRE"))
    }

    @Test
    fun overTheRadio_theButtonUnderTheTiles() {
        val station = overTheRadio()
        assertEquals(1, count(PyroTestText.STAND_BACK))
        tap(PyroTestText.BUTTON)
        assertEquals(listOf(1, 1), says("Test Pyro Channel · Atlas", PyroTestText.STAND_BACK))
        tap("CH1")
        assertEquals(listOf(1, 1), says("Atlas, CH1", "VIA LoRa"))
        goBack()
        goBack()

        station.hears(boardId = 1, name = "Beetle", shared = true)
        assertEquals(1, count("Two boards may be using this board ID — pyro testing is blocked"))
        compose.onNodeWithText(PyroTestText.BUTTON).assertIsNotEnabled()
    }

    /** Nothing is blocked: the phone says that it does not know the board, wherever a test is (#2157 T10-S1). */
    @Test
    fun overTheRadio_aBoardThatIsNotInMyDevices_isNamed() {
        val station = Board("STATION", BleDeviceType.BASE_STATION, hasMyDevices = true)
        station.saysItIsABaseStation(NETWORK)
        fun hears(uid: String) = station.says("""{"rid":7,"run":"Loaner","rui":"$uid","st":"READY","palt":1.0}""")
        hears("")
        showTiles(station)
        tap(PyroTestText.BUTTON)
        assertEquals("its ID is not known yet", 0, count(PyroTestText.UNKNOWN_BOARD))
        hears("BOARD9")
        compose.waitForIdle()
        assertEquals(1, count(PyroTestText.UNKNOWN_BOARD))
        tap("CH1")
        assertEquals(listOf(1, 1), says("VIA LoRa", PyroTestText.UNKNOWN_BOARD))
        compose.onNodeWithText("FIRE").assertIsEnabled()

        knows("BOARD9", "Loaner", fcBoard = "M2", boardId = 7)
        compose.waitForIdle()
        assertEquals("added on this phone", 0, count(PyroTestText.UNKNOWN_BOARD))
    }

    // ── From Settings ────────────────────────────────────────────────────

    @Test
    fun theRowsInSettings() {
        val board = atlasWithItsBoard()!!
        showTheSettings(board)
        open(RocketSettingsGroup.PYRO)
        assertEquals(listOf(1, 1, 3, 1), says("CH1", "300ft AGL on descent", "Disabled", "✓ On the Flight Computer"))
        tap("CH1")
        fill("Altitude AGL", "400")
        press("Save")
        assertEquals(listOf(1, 1), says("400ft AGL on descent", PyroDelivery.Sending.text))
        repeat(8) {
            nowMs += 1_250
            board.telemetry()
        }
        board.reports(""""p1e":true,"p1m":1,"p1v":121.92""")
        assertEquals(1, count("✓ On the Flight Computer"))
    }

    /** A rocket's own settings, with no board connected. */
    @Test
    fun withNoBoardConnected() {
        atlasWithItsBoard(link = false)
        showTheSettings(null)
        open(RocketSettingsGroup.PYRO)
        assertEquals(0, count("On the Flight Computer", substring = true))
        tap("CH1")
        assertEquals(listOf(0, 0), says(PyroChannelText.TEST, PyroChannelText.notConnected("Beetle")))
        toggleEnabled()
        press("Save")
        assertFalse(channel1.enabled)
        assertEquals(4, count("Disabled"))
        assertEquals(1, count("Saved on this phone. Sent to Beetle the next time it is connected and powered on."))
    }

    // ── The fields ───────────────────────────────────────────────────────

    /** A channel that fires on the way up has the most of them. */
    private fun openAStage() {
        atlasWithItsBoard(link = false)
        store.edit(atlas) {
            it.copy(
                pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_BURNOUT, pyro1TriggerValue = 45f,
                pyro1UntilTiltOn = true, pyro1UntilMaxDelayS = 50f,
            )
        }
        showTheSettings(null)
        open(RocketSettingsGroup.PYRO)
        tap("CH1")
    }

    /** Gray while the rocket takes what the field holds; red, and nothing to save, while it does not. */
    @Test
    fun underEachField_standsWhatItTakes() {
        openAStage()
        val fields = listOf(
            Triple("Min time", "61", "The rocket accepts 0 to 60 s."),
            Triple("Max tilt since launch (°)", "5", "The rocket accepts 20 to 90°."),
            Triple("Max tilt when it fires (°)", "50", "The rocket accepts 1 to 45°."),
            Triple("Min height AGL (ft)", "3", "The rocket accepts 10 to 32808 ft."),
            Triple("Min climb rate (ft/s)", "3", "The rocket accepts 10 to 3280 ft/s."),
            Triple("Predicted tilt (°)", "0", "The rocket accepts 1 to 20°."),
            Triple("Max delay", "1", "The rocket accepts 45 to 60 s."),
        )
        val colors = fields.map { (_, _, range) -> compose.onNodeWithText(range).color() }
        assertEquals(1, colors.toSet().size)
        for ((label, wrong, range) in fields) {
            val was = field(label)!!
            fill(label, wrong)
            compose.onNodeWithText("Save").assertIsNotEnabled()
            if (label != "Min time") {   // the max delay's range follows it
                assertNotEquals(label, colors[0], compose.onNodeWithText(range).color())
            }
            fill(label, was)
            assertEquals(label, colors[0], compose.onNodeWithText(range).color())
        }
        fill("Min height AGL (ft)", "100")
        compose.onNodeWithText("Save").assertIsEnabled()
    }

    /** In Settings the row of a channel that the rocket would refuse is red, and none of the four is sent. */
    @Test
    fun aChannelTheRocketWouldRefuse_isRedInSettings() {
        atlasWithItsBoard(link = false)
        showTheSettings(null)
        open(RocketSettingsGroup.PYRO)
        val taken = compose.onNodeWithText("300ft AGL on descent", useUnmergedTree = true).color()
        store.edit(atlas) { it.copy(pyro1TriggerValue = 2f) }
        assertEquals(1, count(PYRO_1_NOT_SENT))
        assertNotEquals(taken, compose.onNodeWithText("7ft AGL on descent", useUnmergedTree = true).color())
    }

    /** On a narrow phone with the largest text. */
    @Test
    @Config(qualifiers = "w320dp-h640dp-hdpi", fontScale = 2f)
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    fun theLargestText_cutsNothingOffThePage() {
        openAStage()
        assertEquals(7, compose.onAllNodes(hasSetTextAction()).fetchSemanticsNodes().size)
        assertEquals(emptyList<String>(), compose.cut() + compose.broken())
        // As they are drawn: one that is squeezed out has no width of its own.
        val switches = compose.onAllNodes(isToggleable()).fetchSemanticsNodes().map { it.layoutInfo.coordinates }
            .map { it.positionInRoot().x + it.size.width }
        assertEquals("$switches", 1, switches.toSet().size)
    }

    /** Nor off the pages of a test. */
    @Test
    @Config(qualifiers = "w320dp-h640dp-hdpi", fontScale = 2f)
    @GraphicsMode(GraphicsMode.Mode.NATIVE)
    fun theLargestText_cutsNothingOffATest() {
        overTheRadio()
        fun whole(page: String) = assertEquals(page, emptyList<String>(), compose.cut() + compose.broken())
        tap("CH 1")
        whole("the channel")
        goBack()
        tap(PyroTestText.BUTTON)
        whole("which channel")
        tap("CH1")
        whole("the test")
    }

    private companion object {
        const val CH1 = """"p1e":true,"p1m":1,"p1v":91.44"""
    }
}
