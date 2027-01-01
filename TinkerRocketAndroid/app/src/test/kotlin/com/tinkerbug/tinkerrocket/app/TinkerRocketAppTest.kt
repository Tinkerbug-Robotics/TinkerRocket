package com.tinkerbug.tinkerrocket.app

import android.Manifest
import android.app.NotificationManager
import android.bluetooth.BluetoothManager
import android.content.ComponentName
import android.content.Context
import android.content.Intent
import android.content.pm.ActivityInfo
import android.os.Looper
import android.speech.tts.TextToSpeech
import androidx.compose.ui.layout.boundsInWindow
import androidx.compose.ui.layout.positionInWindow
import androidx.compose.ui.semantics.SemanticsActions
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.semantics.getOrNull
import androidx.compose.ui.test.SemanticsMatcher
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.hasAnyAncestor
import androidx.compose.ui.test.hasClickAction
import androidx.compose.ui.test.hasContentDescription
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.isDialog
import androidx.compose.ui.test.isNotSelected
import androidx.compose.ui.test.isRoot
import androidx.compose.ui.test.isToggleable
import androidx.compose.ui.test.junit4.createEmptyComposeRule
import androidx.compose.ui.test.onAllNodesWithContentDescription
import androidx.compose.ui.test.onAllNodesWithTag
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onLast
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performSemanticsAction
import androidx.compose.ui.test.performTextReplacement
import androidx.compose.ui.test.ExperimentalTestApi
import androidx.compose.ui.test.SemanticsNodeInteraction
import androidx.compose.ui.unit.dp
import androidx.core.graphics.Insets
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import androidx.lifecycle.Lifecycle
import androidx.test.core.app.ActivityScenario
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.maps.OfflineAreaText
import com.tinkerbug.tinkerrocket.maps.OfflineRegion
import com.tinkerbug.tinkerrocket.protocol.AccelFaceState
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.AccelCalReadout
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.Airframe
import com.tinkerbug.tinkerrocket.session.AirframeMotor
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.ChecklistId
import com.tinkerbug.tinkerrocket.session.DeploymentWatcher
import com.tinkerbug.tinkerrocket.session.FakeFirmware
import com.tinkerbug.tinkerrocket.session.FilesText
import com.tinkerbug.tinkerrocket.session.JointDownload
import com.tinkerbug.tinkerrocket.session.FlightWatch
import com.tinkerbug.tinkerrocket.session.LoraDot
import com.tinkerbug.tinkerrocket.session.PreflightItem
import com.tinkerbug.tinkerrocket.session.PreflightItemKind
import com.tinkerbug.tinkerrocket.session.PyroChannelText
import com.tinkerbug.tinkerrocket.session.PyroTestText
import com.tinkerbug.tinkerrocket.session.RocketKey
import com.tinkerbug.tinkerrocket.session.TrCharacteristic
import com.tinkerbug.tinkerrocket.session.TransportEvent
import com.tinkerbug.tinkerrocket.session.TransportFactory
import com.tinkerbug.tinkerrocket.session.WindAnswer
import com.tinkerbug.tinkerrocket.session.WindFetchResult
import com.tinkerbug.tinkerrocket.session.WindForecasts
import java.io.File
import java.io.IOException
import java.net.Proxy
import java.net.ProxySelector
import java.net.SocketAddress
import java.net.URI
import java.util.UUID
import java.util.concurrent.CopyOnWriteArrayList
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.launch
import kotlinx.coroutines.runBlocking
import kotlinx.coroutines.test.StandardTestDispatcher
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.BeforeClass
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Robolectric
import org.robolectric.RuntimeEnvironment
import org.robolectric.Shadows.shadowOf
import org.robolectric.annotation.Config
import org.robolectric.shadows.ShadowTextToSpeech

/**
 * The app as a phone starts it: the real container, the real activity, and
 * boards that say what a test has them say.  For what is only put together
 * there: which board is synced, which board or rocket a screen is opened for,
 * what is asked and saved on the way, what becomes of an older version's
 * files, and what the phone's own bars cover.
 * What the screens do with it is tested by themselves, with fakes, which is
 * quicker.
 *
 * MapLibre's native library has no build for the JVM: with its package
 * instrumented, Robolectric answers in its place.  On a wider screen the
 * dialog that sets a board up never comes to rest here.
 */
@RunWith(AndroidJUnit4::class)
@Config(
    application = TinkerRocketApp::class,
    instrumentedPackages = ["org.maplibre.android"],
    qualifiers = "w320dp-h1600dp-mdpi",
)
class TinkerRocketAppTest {

    /**
     * With this dispatcher what the screens collect reaches them on the test's
     * thread, as on a phone.  With the rule's own it does on the thread that
     * changed it, the fleet's, and Compose can lose a change that comes from
     * there while the test's thread takes in another: the screen then keeps
     * what it showed.  Here it waits for the next frame, which [waitFor],
     * [onFleet] and [settle] bring, and Compose's own `waitForIdle` does not.
     */
    @OptIn(ExperimentalTestApi::class)
    @get:Rule val compose = createEmptyComposeRule(StandardTestDispatcher())

    /** A board's link.  What it was sent waits until the session listens. */
    private class Link(private val isNear: () -> Boolean) : BleTransport {
        private val fromBoard = MutableSharedFlow<TransportEvent>(replay = 64)
        val written = CopyOnWriteArrayList<List<Byte>>()
        override val events: Flow<TransportEvent> = fromBoard
        override suspend fun connect() { while (!isNear()) delay(20) }
        override suspend fun requestMtu(target: Int): Int = 185
        override suspend fun enableNotifications(char: TrCharacteristic) = Unit
        override suspend fun write(char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean) {
            written += bytes.toList()
            if (char == TrCharacteristic.COMMAND && bytes.isNotEmpty()) onCommand(bytes[0].toInt() and 0xFF)
        }
        override suspend fun read(char: TrCharacteristic): ByteArray = ByteArray(0)
        override suspend fun readRssi(): Int = -60
        override fun disconnect() = drop()

        /** What the board does with a command that it is sent. */
        var onCommand: (Int) -> Unit = {}

        /** A frame of its answers to commands. */
        fun answer(frame: ByteArray) {
            fromBoard.tryEmit(TransportEvent.Notification(TrCharacteristic.FILE_OPS, frame))
        }

        fun report(json: String) {
            fromBoard.tryEmit(TransportEvent.Notification(TrCharacteristic.TELEMETRY, json.encodeToByteArray()))
        }

        /** What its flight computer holds: every pyro channel is off. */
        fun reportSettings() {
            report(FakeFirmware.DEFAULT_CONFIG_JSON)
            report("""{"type":"config_pyro","p1e":false,"p2e":false,"p3e":false,"p4e":false,"src":"fc","fnv":true}""")
        }

        fun drop() {
            fromBoard.tryEmit(TransportEvent.Disconnected(reason = 0))
        }
    }

    private val app = ApplicationProvider.getApplicationContext<TinkerRocketApp>()
    private val container = app.container
    private val links = mutableMapOf<String, Link>()

    /** A connect waits until they are. */
    @Volatile private var boardsAreNear = true

    @Before fun setUp() {
        container.testTransports = object : TransportFactory {
            override fun create(deviceId: String, autoConnect: Boolean) =
                Link { boardsAreNear }.also { links[deviceId] = it }
        }
        container.networkStore.setNetwork("Backyard")
        shadowOf(app).grantPermissions(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
        shadowOf(app.getSystemService(BluetoothManager::class.java).adapter).setEnabled(true)
    }

    /** On the thread that the fleet and the store are changed on, and after what is waiting there. */
    private fun onFleet(block: () -> Unit = {}) {
        runBlocking { container.fleetScope.launch { block() }.join() }
        compose.mainClock.advanceTimeByFrame()
    }

    /** The screen shows what was changed, by a tap or by the fleet. */
    private fun settle() {
        compose.mainClock.advanceTimeByFrame()
        compose.waitForIdle()
    }

    /** The limit is for a slow computer: what is waited for comes in a moment. */
    private fun waitFor(what: String, done: () -> Boolean) {
        val end = System.currentTimeMillis() + 30_000
        while (!done()) {
            check(System.currentTimeMillis() < end) { "timed out: $what" }
            shadowOf(Looper.getMainLooper()).idle()
            compose.mainClock.advanceTimeByFrame()
            Thread.sleep(5)
        }
        compose.mainClock.advanceTimeByFrame()
    }

    private fun session(deviceId: String) = container.fleet.devices.value.getValue(deviceId).session

    /** [unitId] connects as [deviceId], and says which board it is. */
    private fun connect(deviceId: String, unitId: String, type: String = "R"): Link {
        onFleet { container.fleet.connect(deviceId) }
        waitFor("$deviceId is connected") { deviceId in container.fleet.devices.value }
        val link = links.getValue(deviceId)
        if (type == "R") link.report("""{"st":"READY","fs":16}""")
        link.report("""{"type":"config_identity","uid":"$unitId","dt":"$type"}""")
        waitFor("$deviceId is identified") { session(deviceId).identity.value.unitId == unitId }
        onFleet()
        return link
    }

    /** The active board reports its settings, and they are read: until then their rows are greyed and open nothing. */
    private fun Link.settingsAreRead() {
        reportSettings()
        waitFor("its settings are read") { container.syncer.syncState.value == ActiveRocketSyncer.SyncState.Synced }
    }

    /** A new one, with [boards] in it that were set up before: nothing is asked about them. */
    private fun rocket(name: String, vararg boards: String): UUID {
        lateinit var id: UUID
        onFleet {
            id = container.profileStore.addRocket(name).id
            for (board in boards) {
                container.profileStore.moveBoard(board, id)
                container.knownDevices.markProvisioned(board)
            }
        }
        return id
    }

    private fun open(block: (ActivityScenario<MainActivity>) -> Unit) =
        ActivityScenario.launch(MainActivity::class.java).use(block)

    /**
     * In place of Compose's own, which waits for the scroll without bringing
     * the frame that makes it.  To the middle of the page that it is on.
     */
    private fun SemanticsNodeInteraction.performScrollTo(): SemanticsNodeInteraction {
        val node = fetchSemanticsNode()
        val page = generateSequence(node.parent) { it.parent }
            .firstOrNull { SemanticsProperties.VerticalScrollAxisRange in it.config } ?: return this
        val away = node.positionInRoot.y + node.size.height / 2f - page.boundsInRoot.center.y
        compose.runOnUiThread { page.config[SemanticsActions.ScrollBy].action?.invoke(0f, away) }
        settle()
        return this
    }

    /**
     * A page greys its buttons while it waits for the board, which answers on
     * the fleet's thread.  A tap in that moment does nothing, and what the test
     * waits for after it would never come.
     */
    private fun SemanticsNodeInteraction.onceItTakesATap(text: String): SemanticsNodeInteraction {
        fun isGreyed() = SemanticsProperties.Disabled in fetchSemanticsNode().config
        if (isGreyed()) waitFor("\"$text\" can be tapped") { !isGreyed() }
        return this
    }

    private fun tap(text: String) {
        compose.onNodeWithText(text).onceItTakesATap(text).performScrollTo().performClick()
        settle()
        onFleet()
    }

    /** The dashboard's row of the rocket that is not on screen. */
    private fun tapOtherRow() {
        settle()
        compose.onNode(isNotSelected() and hasClickAction()).performClick()
        settle()
        onFleet()
    }

    private fun count(text: String): Int {
        settle()
        return compose.onAllNodesWithText(text).fetchSemanticsNodes().size
    }

    /** Also while the base station is on screen, which takes none of a rocket's settings. */
    @Test
    fun besideABaseStation_theFlightComputerIsSynced() {
        connect("bs:01", "STATION", type = "B")
        connect("aa:01", "BOARD1")
        assertEquals("bs:01", container.fleet.activeDeviceId.value)
        waitFor("one is synced") { container.syncer.attachedTo.value != null }
        assertSame(session("aa:01"), container.syncer.attachedTo.value)
    }

    /**
     * The board may still take what it was sent last.  So the next rocket it is
     * put in takes that over, and not what the board reports until then.
     */
    @Test
    fun whatALinkLeftOpen_isKnownAtTheNext() {
        val atlas = rocket("Atlas", "BOARD1")
        onFleet { container.profileStore.edit(atlas) { it.copy(imuRateHz = 960) } }
        val link = connect("aa:01", "BOARD1").also { it.reportSettings() }
        waitFor("it is sent the rate") { Commands.imuRate(960).toList() in link.written }
        link.drop()
        waitFor("it is gone") { "aa:01" !in container.fleet.devices.value }

        val comet = rocket("Comet", "BOARD1")
        connect("aa:01", "BOARD1").reportSettings()
        waitFor("it is read") { ConfigGroup.IMU_RATE in container.profileStore.ownedBy(comet) }
        assertEquals(960, container.profileStore.settingsOf(comet)?.imuRateHz)
    }

    /**
     * The settings are one page for the rocket on screen and the base station
     * (user, 2026-12-28), from the bar and from the base station's line, and
     * leave the rocket on screen.  What only the radio has of it is not there.
     */
    @Test
    fun besideABaseStation_theSettingsAreOnePageForBoth() {
        rocket("Atlas", "BOARD1")
        container.knownDevices.markProvisioned("STATION")
        val heard = SettingsCopy.notConnected(heard = true)
        fun shown() = listOf("Settings", "Radio Link", "Current Rocket", heard).map(::count)
        open {
            val station = connect("bs:01", "STATION", type = "B")
            val board = connect("aa:01", "BOARD1").also { it.settingsAreRead() }
            assertEquals("bs:01", container.fleet.activeDeviceId.value)
            icon("Settings")
            assertEquals(listOf(1, 1, 1, 0), shown())
            icon("Back to dashboard")

            for ((item, page) in listOf("Settings" to listOf(1, 1, 1, 0), "LoRa Logs" to listOf(0, 0, 0, 0))) {
                compose.onNodeWithText(container.fleet.devices.value.getValue("bs:01").session.displayName).performClick()
                settle()
                compose.onNodeWithText(item).performClick()
                assertEquals(item, listOf(1, page), listOf(count(item), shown()))
                assertEquals("the rocket stays on screen", "aa:01", container.fleet.activeDeviceId.value)
                icon("Back to dashboard")
            }

            // Its link drops while its settings are open, and only the radio is left.
            icon("Settings")
            tap("Sensors and Logging")
            station.report("""{"rid":1,"run":"Board ARD1","st":"READY","fs":64,"h":1}""")
            board.drop()
            waitFor("it is gone") { "aa:01" !in container.fleet.devices.value }
            onFleet()
            assertEquals("the base station's are still there", listOf(1, 1, 0, 1), shown())
            // Its files are not to be had.
            icon("Files")
            assertEquals(listOf(1, 1), listOf(count("Connect to Board ARD1?"), count("Base Station Logs")))
            compose.onNodeWithText("Base Station Logs").performClick()
            assertEquals(1, count("LoRa Logs"))
        }
    }

    /**
     * #2210: the rocket's Files page is given the base station that can have
     * heard it, whose log of a flight comes with the flight; one set to another
     * network is not that.
     */
    @Test
    fun besideABaseStation_aFlightsDownload_getsItsLogToo() {
        rocket("Atlas", "BOARD1")
        container.knownDevices.markProvisioned("STATION")
        val alone = FilesText.cannotStop(baseStation = false, started = false)
        open {
            val station = connect("bs:01", "STATION", type = "B")
            val board = connect("aa:01", "BOARD1").also { it.settingsAreRead() }
            val files = """[{"name":"flight_20261230_101500.bin","size":2000}]""".encodeToByteArray()
            board.onCommand = { if (it == BleCommandId.FILE_LIST) board.answer(files) }
            icon("Files")
            waitFor("its files are listed") { count(JointDownload.BEFORE) == 1 }
            assertEquals(0, count(alone))

            board.report("""{"type":"config_identity","uid":"BOARD1","dt":"R","nid":5}""")
            station.report("""{"type":"config_identity","uid":"STATION","dt":"B","nid":7}""")
            waitFor("the base station is on another network") { count(alone) == 1 }
            assertEquals(0, count(JointDownload.BEFORE))

            station.report("""{"type":"config_identity","uid":"STATION","dt":"B","nid":5}""")
            waitFor("and on the rocket's again") { count(JointDownload.BEFORE) == 1 }
        }
    }

    /** As the bar's arrow does; it used to leave the app. */
    @Test
    fun theSystemsBack_goesFromAPageToTheDashboard() {
        rocket("Atlas", "BOARD1")
        open { activity ->
            connect("aa:01", "BOARD1").settingsAreRead()
            fun arrow() = compose.onAllNodesWithContentDescription("Back to dashboard").fetchSemanticsNodes().size
            for (page in listOf("Settings", "Files", "Map")) {
                icon(page)
                assertEquals(page, 1, arrow())
                activity.onActivity { it.onBackPressedDispatcher.onBackPressed() }
                settle()
                assertEquals(page, 0, arrow())
                activity.onActivity { assertEquals(page, false, it.isFinishing) }
            }
        }
    }

    /** The page is the rocket's, and so is its button: the base station's log is under its name (user, 2026-12-28). */
    @Test
    fun besideABaseStation_itsLogIsInTheMenuOfItsLine() {
        rocket("Atlas", "BOARD1")
        container.knownDevices.markProvisioned("STATION")
        open {
            val station = connect("bs:01", "STATION", type = "B")
            val board = connect("aa:01", "BOARD1").also { it.reportSettings() }
            onFleet()
            assertEquals(listOf(1, 0), listOf("Start rocket log", "Start base stn log").map(::count))
            val name = session("bs:01").displayName

            press(name)
            press("Start base stn log")
            waitFor("it is told") { Commands.bsLogging(true).toList() in station.written }
            station.report("""{"soc":-1,"fs":128}""")
            waitFor("it logs") { count("Log On") == 1 }

            press(name)
            press("Stop base stn log")
            waitFor("it is told again") { Commands.bsLogging(false).toList() in station.written }
            tap("Start rocket log")
            waitFor("the rocket is told") { Commands.toggleLoggingWithState(true).toList() in board.written }
            assertEquals("and only the rocket", false, Commands.toggleLoggingWithState(true).toList() in station.written)
        }
    }

    /** It makes that board the active device. */
    @Test
    fun theLineThatABoardsRadioIsOff_opensThatBoardsSettings() {
        rocket("Atlas", "BOARD1")
        container.knownDevices.markProvisioned("STATION")
        open {
            connect("bs:01", "STATION", type = "B")
            val board = connect("aa:01", "BOARD1")
            board.report(FakeFirmware.DEFAULT_CONFIG_JSON.replace(""""ltxd":false""", """"ltxd":true"""))
            onFleet()
            tap(LoraDot.SwitchedOff.detail.let { "${it.why} ${it.fix}" })
            assertEquals(listOf(1, 1), listOf(count("Settings"), count("Board ARD1")))
        }
        assertEquals("aa:01", container.fleet.activeDeviceId.value)
    }

    /**
     * Two boards in one rocket have a checklist each.  A tap on a board's row
     * brings the line of its own, and has the board synced from then on:
     * "Board settings confirmed" is about it.  The list is not a link's: it
     * stays when its board's link drops, and when no board is left, until Back,
     * to the dashboard with what the boards said last.
     */
    @Test
    fun theDashboardsChecklist_syncsTheBoardItIsOpenedFrom_andOutlivesItsLink() {
        val atlas = rocket("Atlas", "BOARD1", "BOARD2")
        val backup = ChecklistId(atlas, "BOARD2")
        onFleet {
            val main = ChecklistId(atlas, "BOARD1")
            container.preflightStore.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), main)
            container.preflightStore.addStep(PreflightItem(title = "Remove the pin"), main)
            container.preflightStore.copyChecklist(main, backup)
        }
        open {
            val first = connect("aa:01", "BOARD1").also { it.reportSettings() }
            val second = connect("aa:02", "BOARD2")
            waitFor("the first is synced") { container.syncer.attachedTo.value === session("aa:01") }

            tapOtherRow()
            waitFor("the second is synced") { container.syncer.attachedTo.value === session("aa:02") }
            assertEquals("aa:02", container.fleet.activeDeviceId.value)
            tap("Checklist 0/2 ›")
            second.reportSettings()
            // The rocket's settings came from the first; now the second gets them.
            waitFor("the list reads the second") {
                settle()
                compose.onAllNodesWithText("Sending the rocket's settings to this board", substring = true)
                    .fetchSemanticsNodes().size == 1
            }

            second.drop()
            waitFor("the first is synced again") {
                container.syncer.attachedTo.value === container.fleet.devices.value["aa:01"]?.session &&
                    "aa:02" !in container.fleet.devices.value
            }
            assertEquals(listOf(1, 1, 1), listOf(count("Atlas"), count("Board ARD2"), count("Remove the pin")))

            first.drop()
            waitFor("no board is left") { container.fleet.devices.value.isEmpty() }
            tap("Remove the pin")
            assertEquals(1, container.preflightStore.configs.value[backup]?.checked?.size)
            tap("← Back")
            assertEquals("the dashboard", listOf(0, 0, 2), listOf(count("Remove the pin"), count("My Devices"), count("Reconnect")))
            icon("Close")
            assertEquals("the front page", listOf(1, 0), listOf(count("My Devices"), count("Reconnect")))
        }
    }

    private fun icon(name: String) {
        compose.onNodeWithContentDescription(name).performClick()
        settle()
        onFleet()
    }

    /** A button of the lines that do not scroll. */
    private fun press(text: String) {
        compose.onNodeWithText(text).onceItTakesATap(text).performClick()
        settle()
        onFleet()
        settle()
    }

    /**
     * The dashboard stays when the link drops, with what the board said last,
     * and nothing on it can be sent (owner, 2026-12-28).  A tool closes: it has
     * nothing left to talk to.
     */
    @Test
    fun aRocketThatDrops_keepsItsPage_untilItIsBackOrThePageIsClosed() {
        rocket("Atlas", "BOARD1")
        open {
            val board = connect("aa:01", "BOARD1").also { it.reportSettings() }
            compose.onNodeWithText("Mag cal").performSemanticsAction(SemanticsActions.OnClick)
            assertEquals(0, count("Start rocket log"))
            boardsAreNear = false
            board.drop()
            waitFor("it is gone") { container.fleet.lostLinks.value.size == 1 }
            settle()

            // The line on the lost link, and the signal bar.
            assertEquals(listOf(2, 1, 1, 0), listOf("Bluetooth", "Reconnect", "Start rocket log", "My Devices").map(::count))
            for (button in listOf("Start rocket log", "Mag cal", "Power off")) {
                compose.onNodeWithText(button).assertIsNotEnabled()
            }
            for (icon in listOf("Files", "Settings")) compose.onNodeWithContentDescription(icon).assertIsNotEnabled()
            assertEquals("a rocket stays down", false, container.fleet.linkActive.value)

            press("Reconnect")
            assertEquals(listOf(1, 1, 0), listOf("Looking…", "Stop", "Reconnect").map(::count))
            assertEquals(true, container.fleet.linkActive.value)
            press("Stop")
            assertEquals(listOf(0, 0, 1), listOf("Looking…", "Stop", "Reconnect").map(::count))

            boardsAreNear = true
            press("Reconnect")
            waitFor("it is back") { "aa:01" in container.fleet.devices.value }
            links.getValue("aa:01").report("""{"st":"READY","fs":16}""")
            waitFor("it can be sent to") { count("Reconnect") == 0 && count("Start rocket log") == 1 }
            compose.onNodeWithText("Start rocket log").assertIsEnabled()

            boardsAreNear = false
            links.getValue("aa:01").drop()
            waitFor("it is gone again") { container.fleet.lostLinks.value.size == 1 }
            icon("Close")
            assertEquals(listOf(1, 0), listOf("My Devices", "Reconnect").map(::count))
        }
    }

    /** The app looks for it by itself; the flight stays on screen. */
    @Test
    fun theBaseStationThatDrops_isLookedFor_andItsRocketStaysOnScreen() {
        container.knownDevices.markProvisioned("STATION")
        open {
            val station = connect("bs:01", "STATION", type = "B")
            station.report(
                """{"rid":1,"run":"Board ARD1","st":"INFLIGHT","fs":64,"h":1,"palt":412,"nsat":12,"lat":34.5,"lon":-116.9}""",
            )
            onFleet()
            boardsAreNear = false
            station.drop()
            waitFor("it is gone") { container.fleet.lostLinks.value.size == 1 }
            assertEquals(listOf(1, 1, 1), listOf("Looking…", "Stop", "Last Values").map(::count))
            // To walk to, with no link at all.
            for (button in listOf("Copy", "Share")) compose.onNodeWithText(button).assertIsEnabled()
            assertEquals("the service stays for it", true, container.fleet.linkActive.value)
            press("Stop")
            assertEquals(listOf(1, 1), listOf("Reconnect", "Last Values").map(::count))
        }
    }

    /** The board restarts to power off: OFF is only said once it says so itself. */
    @Test
    fun afterPowerOff_thePyroIsNotKnownUntilTheBoardIsBack() {
        rocket("Atlas", "BOARD1")
        open {
            val board = connect("aa:01", "BOARD1").also { it.reportSettings() }
            tap("Power off")
            compose.onNode(hasText("Power off") and hasAnyAncestor(isDialog())).performClick()
            settle()
            boardsAreNear = false
            board.drop()
            waitFor("it is gone") { container.fleet.lostLinks.value.size == 1 }
            assertEquals(
                listOf(1, 1, 1, 0),
                listOf("Pyro NOT KNOWN", "Treat as armed.", "Looking…", "Pyro SAFE").map(::count),
            )
            boardsAreNear = true
            waitFor("it is back") { "aa:01" in container.fleet.devices.value }
            links.getValue("aa:01").report("""{"st":"INIT","fs":0}""")
            waitFor("it says that it is off") { count("Pyro SAFE") == 1 }
            assertEquals(listOf(0, 0), listOf("Pyro NOT KNOWN", "Looking…").map(::count))
        }
    }

    /** It stands at the foot of the page, and the app draws behind the phone's buttons. */
    @Test
    fun whereAChangeGoes_isSaidAboveTheNavigationBar() {
        rocket("Atlas", "BOARD1", "BOARD2")
        open { activity ->
            connect("aa:02", "BOARD2")
            val board = connect("aa:01", "BOARD1")
            onFleet { container.fleet.setActiveDevice("aa:01") }
            board.settingsAreRead()
            compose.onNodeWithContentDescription("Settings").performClick()
            waitFor("the board's settings") { count("Sensors and Logging") == 1 }
            tap("Sensors and Logging")
            tap("Manual")
            val note = "Saved to Atlas. Also sent to Board ARD2 once you tap its rocket on the dashboard."
            for (bar in listOf(0, 48, 24)) {
                activity.onActivity { showBars(it, navigation = bar) }
                settle()
                val bottom = compose.onNodeWithText(note).fetchSemanticsNode().layoutInfo.coordinates.boundsInWindow().bottom
                assertEquals("over $bar dp", 1600f - bar - 10, bottom)
            }
        }
    }

    /** Only a page that is longer than the screen can end behind them. */
    @Test
    @Config(qualifiers = "w320dp-h640dp-mdpi")
    fun theEndOfAPage_scrollsClearOfTheNavigationBar() {
        val atlas = rocket("Atlas", "BOARD1")
        onFleet {
            val list = ChecklistId(atlas, "BOARD1")
            container.preflightStore.addStep(PreflightItem.auto(PreflightItemKind.GNSS_FIX), list)
            container.profileStore.edit(atlas) {
                it.copy(pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_BURNOUT, pyro1UntilTiltOn = true)
            }
            repeat(12) { container.preflightStore.addStep(PreflightItem(title = "Step $it"), list) }
            container.knownDevices.deviceDidReportIdentity(
                "BOARD1", "Main", BleDeviceType.ROCKET, 5, rocketID = 1, pusher = null,
            )
        }
        fun endsWith(text: String, vararg steps: String, connected: Boolean = false) = open { activity ->
            if (connected) connect("aa:01", "BOARD1")
            activity.onActivity { showBars(it, navigation = 48) }
            steps.forEach(::tap)
            // Not the dashboard's rows, which all fit, nor a text field.
            val scrolls = SemanticsMatcher("it is longer than the screen") {
                (it.config.getOrNull(SemanticsProperties.VerticalScrollAxisRange)?.maxValue?.invoke() ?: 0f) > 0f
            }
            val page = compose.onNode(scrolls)
            page.performSemanticsAction(SemanticsActions.ScrollBy) { it(0f, 10_000f) }
            settle()
            val last = compose.onNodeWithText(text, substring = true).fetchSemanticsNode()
            val bottom = last.layoutInfo.coordinates.positionInWindow().y + last.size.height
            assertTrue("$text: ends at $bottom", bottom in 540f..592f)
        }
        endsWith("Removes it from this app only.", "My Devices", "Main")
        endsWith("A board's rocket is picked on its page", "Rockets", "Atlas")
        endsWith(PyroTriggerRule.ASCENT_EXPLANATION, "Rockets", "Atlas", "Rocket Settings", "Pyro Channels", "CH1")
        endsWith("Steps marked ⚡ are verified by the app", "Rockets", "Atlas", "13 steps")
        endsWith("data rates and firmware", connected = true)
    }

    /**
     * An activity that Android builds anew builds every screen anew, and the
     * dashboard's tools and Settings close with their link.  (A turned phone
     * builds nothing anew any more: [aTurnedPhone_keepsTheScreenAsItIs].)
     */
    @Test
    fun aPyroChannelBeingEdited_outlivesATurnedPhoneAndItsLink() {
        val atlas = rocket("Atlas", "BOARD1")
        fun typed() = compose.onAllNodes(hasSetTextAction()).fetchSemanticsNodes()
            .map { it.config[SemanticsProperties.EditableText].text }
        open { activity ->
            connect("aa:01", "BOARD1").settingsAreRead()
            compose.onNodeWithContentDescription("Settings").performClick()
            waitFor("the board's settings") { count("Pyro Channels") == 1 }
            tap("Pyro Channels")
            tap("CH1")
            waitFor("the page is filled") { count("Enabled") == 1 }
            assertEquals("Settings are not read out under it", 0, count("Pyro Channels"))
            compose.onNode(isToggleable()).performClick()
            compose.onNode(hasSetTextAction()).performTextReplacement("2.5")
            settle()

            activity.recreate()
            settle()
            assertEquals(listOf("2.5"), typed())
            links.getValue("aa:01").drop()
            waitFor("the page says so") { count(PyroChannelText.notConnected("Board ARD1")) == 1 }
            assertEquals(listOf("2.5"), typed())

            activity.onActivity { it.onBackPressedDispatcher.onBackPressed() }
            settle()
            assertEquals(1, count("Save changes to CH1?"))
            press("Keep Editing")
            press("Save")
            assertEquals(0, count("Enabled"))
        }
        val channel = container.profileStore.settingsOf(atlas)!!.pyroChannels[0]
        assertEquals(true to 2.5f, channel.enabled to channel.value)
    }

    /**
     * The phone is turned, or set to dark, to another text size or to another
     * display size.  Android tells the activity, which asked for that in the
     * manifest, and builds one that did not ask anew.
     */
    private fun phoneIs(qualifiers: String, textSize: Float? = null) {
        textSize?.let(RuntimeEnvironment::setFontScale)
        RuntimeEnvironment.setQualifiers(qualifiers)
        settle()
    }

    /** The system's Back, as the gesture and the button send it. */
    private fun ActivityScenario<MainActivity>.back() {
        onActivity { it.onBackPressedDispatcher.onBackPressed() }
        settle()
        onFleet()
    }

    private fun Link.sent(command: Int) = written.count { (it.first().toInt() and 0xFF) == command }

    /** The board measures a face as it is asked to; it lies flat, +Z up. */
    private fun Link.measuresFaces() {
        val firmware = FakeFirmware(container.fleetScope)
        onCommand = { command ->
            when (command) {
                BleCommandId.ACC_CAL_READ -> answer(firmware.accelCalStatusFrame())
                BleCommandId.ACC_FACE_MEASURE -> {
                    answer(firmware.accelCalStatusFrame(faceState = AccelFaceState.MEASURING.raw))
                    answer(
                        firmware.accelCalStatusFrame(
                            faceState = AccelFaceState.DONE.raw, faceMean = listOf(0f, 0f, 9.80665f), faceN = 2880,
                        ),
                    )
                }
            }
        }
    }

    /** The number that a countdown stands at. */
    private fun secondsLeft(): Int {
        settle()
        val number = SemanticsMatcher("a number") { node ->
            node.config.getOrNull(SemanticsProperties.Text)?.singleOrNull()?.text?.toIntOrNull() != null
        }
        return compose.onNode(number).fetchSemanticsNode().config[SemanticsProperties.Text].single().text.toInt()
    }

    private fun screen() = compose.onAllNodes(isRoot()).fetchSemanticsNodes().first()

    /**
     * `GAP-E4`: a turned phone, dark mode, another text size and another
     * display size built the activity anew, and with it went the page that was
     * open, a tool with what it had measured, and a countdown.  The activity
     * now stays, and every screen follows the change.
     */
    @Test
    fun aTurnedPhone_keepsTheScreenAsItIs() {
        rocket("Atlas", "BOARD1")
        open { phone ->
            val board = connect("aa:01", "BOARD1").also { it.settingsAreRead() }
            lateinit var first: MainActivity
            phone.onActivity { first = it }
            fun width() = screen().size.width

            // The page, and how it is drawn.
            icon("Settings")
            fun ink() = compose.onNodeWithText("Sensors and Logging").color()
            fun scale() = compose.onNodeWithText("Sensors and Logging").fetchSemanticsNode().layoutInfo.density
            val inLight = ink()
            assertEquals(listOf(1, 320), listOf(count("Sensors and Logging"), width()))
            phoneIs(ON_ITS_SIDE)
            assertEquals("turned", listOf(1, 720), listOf(count("Sensors and Logging"), width()))
            phoneIs("+night")
            assertEquals("dark", 1, count("Sensors and Logging"))
            assertTrue("the page is drawn for the dark", ink() != inLight)
            phoneIs("+notnight", textSize = 1.3f)
            assertEquals("larger text", listOf(1f, 1.3f), listOf(count("Sensors and Logging").toFloat(), scale().fontScale))
            assertEquals(inLight, ink())
            phoneIs("+xhdpi", textSize = 1f)
            assertEquals("a larger display size", listOf(1f, 2f, 1f), listOf(count("Sensors and Logging").toFloat(), scale().density, scale().fontScale))
            phoneIs("+mdpi")
            icon("Back to dashboard")

            // A countdown goes on, with STOP whole and on the screen.
            tap(PyroTestText.BUTTON)
            tap("CH1")
            press("FIRE")
            compose.mainClock.advanceTimeBy(2_500)
            val left = secondsLeft()
            phoneIs(UPRIGHT)
            assertEquals("upright", listOf(1, 320), listOf(count("STOP"), width()))
            phoneIs(ON_ITS_SIDE)
            compose.mainClock.advanceTimeBy(2_000)
            assertTrue("it counts on from $left: ${secondsLeft()}", secondsLeft() in 1 until left)
            val stop = compose.onNodeWithText("STOP").fetchSemanticsNode().layoutInfo.coordinates.boundsInWindow()
            assertEquals("STOP is whole: $stop", listOf(140f, 140f), listOf(stop.width, stop.height))
            press("STOP")
            assertEquals(listOf(1, 0), listOf(count("FIRE"), count("STOP")))
            assertEquals("nothing was fired", 0, board.sent(BleCommandId.PYRO_FIRE_TEST))
            phone.back()
            phone.back()
            assertEquals("the dashboard", 1, count(PyroTestText.BUTTON))

            // A tool, and what it measured.
            board.measuresFaces()
            tap("Accel cal")
            tap("Measure This Face")
            waitFor("the face is measured") { count(AccelCalReadout.START_OVER) == 1 }
            phoneIs("$UPRIGHT-night")
            assertEquals("upright, and dark", listOf(1, 320), listOf(count(AccelCalReadout.START_OVER), width()))
            phoneIs("$ON_ITS_SIDE-notnight", textSize = 1.3f)
            assertEquals("turned, with larger text", listOf(1, 720), listOf(count(AccelCalReadout.START_OVER), width()))
            assertEquals("the face was measured once", 1, board.sent(BleCommandId.ACC_FACE_MEASURE))

            phone.onActivity { assertSame("the activity it was", first, it) }
            assertEquals(false, first.isDestroyed)
        }
    }

    /**
     * Where Android does build the activity anew (for another language, or
     * after it ended the app in the background), the app opens on the
     * dashboard.  A tool that came back by itself would send its board a
     * command, and a countdown would go on with nobody looking.
     */
    @Test
    fun anActivityBuiltAnew_opensNoToolAndGoesOnWithNoCountdown() {
        rocket("Atlas", "BOARD1")
        open { phone ->
            val board = connect("aa:01", "BOARD1").also { it.settingsAreRead() }
            fun builtAnew() {
                phone.recreate()
                settle()
                compose.mainClock.advanceTimeBy(15_000)
                onFleet()
            }

            tap(PyroTestText.BUTTON)
            tap("CH1")
            press("FIRE")
            compose.mainClock.advanceTimeBy(2_500)
            assertEquals(1, count("STOP"))
            builtAnew()
            assertEquals("the dashboard", listOf(0, 0, 1), listOf(count("STOP"), count("FIRE"), count(PyroTestText.BUTTON)))
            assertEquals("nothing was fired", 0, board.sent(BleCommandId.PYRO_FIRE_TEST))

            board.measuresFaces()
            tap("Accel cal")
            tap("Measure This Face")
            waitFor("the face is measured") { count(AccelCalReadout.START_OVER) == 1 }
            builtAnew()
            assertEquals("the dashboard", listOf(0, 1), listOf(count("Measure This Face"), count("Accel cal")))
            assertEquals("no face was measured by itself", 1, board.sent(BleCommandId.ACC_FACE_MEASURE))

            icon("Settings")
            assertEquals(1, count("Sensors and Logging"))
            builtAnew()
            assertEquals("the dashboard", listOf(0, 1), listOf(count("Sensors and Logging"), count("Accel cal")))
        }
    }

    /** A flight on the phone, as a download leaves it. */
    private fun savedFlight(name: String): FlightCache.SavedFlight {
        FlightCache.binFileFor(app, name).writeBytes(ByteArray(2000))
        FlightCache.csvFileFor(app, name).writeText(
            """
            Time (ms),Pressure Altitude (m),Launch Flag,Apogee Flag (Master),Latitude (deg),Longitude (deg)
            0,0,0,0,40.1,-74.1
            4000,0,1,0,40.1,-74.1
            12000,100,1,1,40.1,-74.1
            """.trimIndent(),
        )
        FlightCache.summaryFileFor(app, name).writeText(
            """{"summary_version":4,"max_altitude_m":356.3,"max_speed_mps":97.9,"flight_time_s":74.95,
                "landing":{"lat":40.16485,"lon":-74.08116,"landed":true}}""",
        )
        return FlightCache.savedFlight(app, name)!!
    }

    private fun chartIsUp() = waitFor("the chart is drawn") {
        compose.onAllNodesWithTag("flightChart").fetchSemanticsNodes().isNotEmpty()
    }

    /** From a map to the list of saved areas, and on to the page that saves one. */
    private fun openSaveArea() {
        compose.onNode(hasContentDescription("Map source", substring = true)).performClick()
        compose.onNodeWithText("Manage offline maps…").performClick()
        waitFor("the saved areas") { count("Offline Maps") == 1 }
        press("＋ Save area")
        assertEquals(1, count("Save area offline"))
    }

    /** The first Scan does the asking ([PermissionQuestionsTest]).  Notifications are never asked for. */
    @Test
    fun aNewPhone_isAskedForNothingAsTheAppOpens() {
        shadowOf(app).denyPermissions(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
        open { phone ->
            assertEquals("the front page is there", listOf(1, 1), listOf(count("My Devices"), count("Scan")))
            phone.onActivity { assertNull(shadowOf(it).lastRequestedPermission) }
        }
    }

    /**
     * `GAP-E6`: with no board connected the system's Back left the app from
     * Saved Flights, from a chart opened there, and from Saved Landings and
     * the pages under it.  It goes to the page before, as "← Back" does.
     */
    @Test
    fun theSystemsBack_goesToThePageBefore_fromTheFrontPage() {
        val flight = savedFlight("flight_20261214_142530.bin")
        open { phone ->
            val list = "1 flight on this phone"
            tap("Saved Flights")
            assertEquals(1, count(list))
            press(flight.title)
            assertEquals(1, count("Flight Summary"))
            tap("Chart")
            chartIsUp()
            phone.back()
            assertEquals("the flight's page", 1, count("Flight Summary"))
            phone.back()
            assertEquals("the list", listOf(1, 0), listOf(count(list), count("Flight Summary")))
            // The row's own chart button.
            press("Chart")
            chartIsUp()
            phone.back()
            assertEquals("the list", 1, count(list))
            // Out of Select first.
            press("Select")
            phone.back()
            assertEquals(listOf(1, 1), listOf(count(list), count("Select")))
            phone.back()
            assertEquals("the front page", listOf(0, 1), listOf(count(list), count("My Devices")))

            tap("Saved Landings")
            assertEquals(1, count("← Back"))
            openSaveArea()
            phone.back()
            assertEquals("the saved areas", listOf(1, 0), listOf(count("Offline Maps"), count("Save area offline")))
            phone.back()
            assertEquals("the map", listOf(0, 1), listOf(count("Offline Maps"), count("← Back")))
            phone.back()
            assertEquals("the front page", listOf(0, 1), listOf(count("← Back"), count("My Devices")))
            phone.onActivity { assertEquals(false, it.isFinishing) }
        }
    }

    /**
     * While connected it went past these pages, to the dashboard: a chart and a
     * flight's page under Files, and the saved areas under the Map.
     */
    @Test
    fun theSystemsBack_goesToThePageBefore_whileConnected() {
        rocket("Atlas", "BOARD1")
        savedFlight("flight_1.bin")
        val headline = "Max Altitude 1169 ft · Max Speed 321 ft/s"
        open { phone ->
            val board = connect("aa:01", "BOARD1").also { it.settingsAreRead() }
            val files = """[{"name":"flight_1.bin","size":2000}]""".encodeToByteArray()
            board.onCommand = { if (it == BleCommandId.FILE_LIST) board.answer(files) }
            fun arrow() = compose.onAllNodesWithContentDescription("Back to dashboard").fetchSemanticsNodes().size

            icon("Files")
            waitFor("its files are listed") { count(headline) == 1 }
            // The row's chart button.
            compose.onNodeWithContentDescription("Chart").performClick()
            chartIsUp()
            phone.back()
            assertEquals("Files", listOf(1, 1), listOf(count(headline), arrow()))
            // Its text: on a screen this narrow the button is in the middle of the row.
            compose.onNodeWithText(headline, useUnmergedTree = true).performClick()
            assertEquals(1, count("Flight Summary"))
            tap("Chart")
            chartIsUp()
            phone.back()
            assertEquals("the flight's page", 1, count("Flight Summary"))
            phone.back()
            assertEquals("Files", listOf(1, 0, 1), listOf(count(headline), count("Flight Summary"), arrow()))
            tap(FilesText.SAVED_ON_PHONE)
            assertEquals(1, count("1 flight on this phone"))
            phone.back()
            assertEquals("Files", listOf(1, 0, 1), listOf(count(headline), count("1 flight on this phone"), arrow()))
            phone.back()
            assertEquals("the dashboard", 0, arrow())

            icon("Map")
            waitFor("the map is up") { count("USGS Imagery + Topo") == 1 }
            openSaveArea()
            phone.back()
            assertEquals("the saved areas", listOf(1, 0), listOf(count("Offline Maps"), count("Save area offline")))
            phone.back()
            assertEquals("the map", listOf(0, 1, 1), listOf(count("Offline Maps"), count("USGS Imagery + Topo"), arrow()))
            phone.back()
            assertEquals("the dashboard", 0, arrow())
            assertEquals("aa:01", container.fleet.activeDeviceId.value)
        }
    }

    /**
     * What the manifest has Android tell the activity, and what it leaves it:
     * the screen is kept through a turn, dark mode, another text size and
     * split screen, and the app is not locked upright (user, 2026-12-28).
     */
    @Test
    fun theActivity_isToldOfATurn_andIsNotLockedUpright() {
        val activity = app.packageManager.getActivityInfo(ComponentName(app, MainActivity::class.java), 0)
        val told = mapOf(
            "orientation" to ActivityInfo.CONFIG_ORIENTATION,
            "screenSize" to ActivityInfo.CONFIG_SCREEN_SIZE,
            "smallestScreenSize" to ActivityInfo.CONFIG_SMALLEST_SCREEN_SIZE,
            "screenLayout" to ActivityInfo.CONFIG_SCREEN_LAYOUT,
            "density" to ActivityInfo.CONFIG_DENSITY,
            "uiMode" to ActivityInfo.CONFIG_UI_MODE,
            "fontScale" to ActivityInfo.CONFIG_FONT_SCALE,
            "fontWeightAdjustment" to ActivityInfo.CONFIG_FONT_WEIGHT_ADJUSTMENT,
            "keyboard" to ActivityInfo.CONFIG_KEYBOARD,
            "keyboardHidden" to ActivityInfo.CONFIG_KEYBOARD_HIDDEN,
            "navigation" to ActivityInfo.CONFIG_NAVIGATION,
        )
        assertEquals("not told of", emptyList<String>(), told.filterValues { activity.configChanges and it == 0 }.keys.toList())
        assertEquals("another language builds it anew", 0, activity.configChanges and ActivityInfo.CONFIG_LOCALE)
        assertEquals("not locked upright", ActivityInfo.SCREEN_ORIENTATION_UNSPECIFIED, activity.screenOrientation)
    }

    /** Where each thing that can be tapped and each text is on the screen; not what is scrolled off it. */
    private fun drawn() = compose.onAllNodes(hasClickAction() or SemanticsMatcher.keyIsDefined(SemanticsProperties.Text))
        .fetchSemanticsNodes().map { it.layoutInfo.coordinates.boundsInWindow() }.filter { it.width > 0f && it.height > 0f }

    /**
     * On its side a phone has its camera in one end of the screen and, with
     * three buttons, its navigation bar in the other.  The app drew under
     * both; upright there is nothing at the sides.
     */
    @Test
    @Config(qualifiers = "w720dp-h360dp-land-mdpi")
    fun onItsSide_theAppIsClearOfTheCameraAndTheButtons() {
        rocket("Atlas", "BOARD1")
        open { phone ->
            connect("aa:01", "BOARD1").settingsAreRead()
            phone.onActivity { showBars(it, navigation = 0, camera = 40, buttons = 48) }
            settle()
            fun sides(): List<Float> {
                settle()
                return listOf(drawn().minOf { it.left }, drawn().maxOf { it.right })
            }
            fun isClear(page: String) {
                val (left, right) = sides()
                assertTrue("$page: from $left to $right", left >= 40f && right <= 720f - 48f)
            }
            isClear("the dashboard")
            icon("Settings")
            isClear("Settings")
            // The page of a pyro channel is drawn over everything.
            tap("Pyro Channels")
            tap("CH1")
            waitFor("the page is filled") { count("Enabled") == 1 }
            isClear("a pyro channel")

            phone.onActivity { showBars(it, navigation = 0) }
            assertTrue("with nothing at the sides it has the whole width: ${sides()}", sides()[0] < 40f && sides()[1] > 720f - 48f)
        }
    }

    /**
     * What can be tapped but lies off the screen, with nothing to scroll it
     * by: its name, or its text.
     */
    private fun outOfReach(): List<String> {
        settle()
        return compose.onAllNodes(hasClickAction()).fetchSemanticsNodes().filter { node ->
            val root = generateSequence(node) { it.parent }.last()
            val at = node.positionInRoot
            val isOn = at.x >= -0.5f && at.y >= -0.5f &&
                at.x + node.size.width <= root.size.width + 0.5f && at.y + node.size.height <= root.size.height + 0.5f
            val scrolls = generateSequence(node.parent) { it.parent }.any {
                SemanticsProperties.VerticalScrollAxisRange in it.config ||
                    SemanticsProperties.HorizontalScrollAxisRange in it.config || SemanticsActions.ScrollBy in it.config
            }
            val hasRoom = node.size.width > 0 && node.size.height > 0
            !hasRoom || !isOn && !scrolls
        }.map { node ->
            node.config.getOrNull(SemanticsProperties.ContentDescription)?.joinToString()
                ?: node.config.getOrNull(SemanticsProperties.Text)?.joinToString { it.text } ?: "a button at ${node.positionInRoot}"
        }
    }

    /**
     * `GAP-E4`: with the app no longer built anew for a turn, a phone on its
     * side must reach everything.  The screens that are used at the pad, on a
     * low screen with the phone's bars on: nothing that can be tapped lies off
     * the screen with no way to scroll to it.
     */
    @Test
    @Config(qualifiers = "w720dp-h360dp-land-mdpi")
    fun onItsSide_everythingIsWithinReach() {
        val atlas = rocket("Atlas", "BOARD1")
        onFleet {
            val list = ChecklistId(atlas, "BOARD1")
            container.preflightStore.addStep(PreflightItem.auto(PreflightItemKind.GNSS_FIX), list)
            repeat(6) { container.preflightStore.addStep(PreflightItem(title = "Step $it"), list) }
        }
        open { phone ->
            phone.onActivity { showBars(it, navigation = 0, camera = 40, buttons = 48) }
            fun reached(page: String) = assertEquals(page, emptyList<String>(), outOfReach())
            reached("the front page")
            tap("Rockets")
            reached("Rockets")
            phone.back()
            tap("My Devices")
            reached("My Devices")
            phone.back()
            tap("Saved Flights")
            reached("Saved Flights")
            phone.back()
            tap("Saved Landings")
            reached("Saved Landings")
            compose.onNode(hasContentDescription("Map source", substring = true)).performClick()
            compose.onNodeWithText("Manage offline maps…").performClick()
            waitFor("the saved areas") { count("Offline Maps") == 1 }
            reached("Offline Maps")
            press("＋ Save area")
            reached("Save Area")
            repeat(3) { phone.back() }
            assertEquals("the front page", 1, count("My Devices"))

            val board = connect("aa:01", "BOARD1").also { it.settingsAreRead() }
            reached("the dashboard")
            tap("Checklist 0/7 ›")
            reached("the checklist")
            phone.back()
            for (page in listOf("Settings", "Files", "Map")) {
                icon(page)
                reached(page)
                phone.back()
            }
            icon("Settings")
            for (page in listOf("Sensors and Logging", "Pyro Channels")) {
                tap(page)
                reached(page)
                phone.back()
            }
            phone.back()

            tap(PyroTestText.BUTTON)
            reached("which channel to test")
            tap("CH1")
            reached("the test")
            press("FIRE")
            reached("the countdown")
            press("STOP")
            phone.back()
            phone.back()

            board.measuresFaces()
            for (tool in listOf("Accel cal", "Gyro cal", "Mag cal")) {
                tap(tool)
                reached(tool)
                phone.back()
            }
            assertEquals("the dashboard", 1, count(PyroTestText.BUTTON))
        }
    }

    /** `GAP-E6`: a tap on the notification of a connected board opened nothing. */
    @Test
    fun theNotificationOfAConnection_opensTheApp() {
        val service = Robolectric.buildService(FleetService::class.java).create().startCommand(0, 1)
        shadowOf(Looper.getMainLooper()).idle()
        val shown = shadowOf(app.getSystemService(NotificationManager::class.java)).allNotifications
        assertTrue("it is up", shown.isNotEmpty())
        for (notification in shown + shadowOf(service.get()).lastForegroundNotification) {
            val tap = shadowOf(notification.contentIntent)
            assertTrue("an activity", tap.isActivityIntent)
            // As the app's icon: Android brings the task that is there forward, on the screen it was on.
            assertEquals(
                listOf(MainActivity::class.java.name, Intent.ACTION_MAIN, setOf(Intent.CATEGORY_LAUNCHER)),
                listOf(tap.savedIntent.component?.className, tap.savedIntent.action, tap.savedIntent.categories),
            )
        }
        service.destroy()
    }

    /**
     * As the phone says how high its bars are, in pixels, which are dp here.
     * On its side: how far its [camera] reaches into the left end, and its
     * three [buttons] into the right one.
     */
    private fun showBars(activity: MainActivity, navigation: Int, camera: Int = 0, buttons: Int = 0) {
        val insets = WindowInsetsCompat.Builder()
            .setInsets(WindowInsetsCompat.Type.statusBars(), Insets.of(0, 24, 0, 0))
            .setInsets(WindowInsetsCompat.Type.navigationBars(), Insets.of(0, 0, buttons, navigation))
            .setInsets(WindowInsetsCompat.Type.displayCutout(), Insets.of(camera, 0, 0, 0))
            .build()
        ViewCompat.dispatchApplyWindowInsets(activity.window.decorView, insets)
        activity.window.decorView.requestLayout()
    }

    /** As the base station relays it.  My Devices calls the board otherwise, or not at all. */
    @Test
    fun aSavedLanding_isCalledAsTheBoardCallsItself() {
        val station = connect("bs:01", "STATION", type = "B")
        station.report("""{"type":"config_identity","uid":"STATION","dt":"B","nid":5}""")
        station.report("""{"rid":3,"run":"Bench 3","st":"READY","palt":1.0}""")
        waitFor("the board is heard") { session("bs:01").remoteRockets.value.isNotEmpty() }
        assertEquals("Bench 3", container.landingLog.nameFor(RocketKey(5, 3)))
    }

    /** `T07-S8`: every rocket a base station hears, with the voice off. */
    @Test
    fun aFlight_isWatchedFromThePadOn() {
        val station = connect("bs:01", "STATION", type = "B")
        station.report("""{"type":"config_identity","uid":"STATION","dt":"B","nid":5}""")
        station.report("""{"rid":3,"run":"Bench 3","st":"PRELAUNCH","palt":1.0}""")
        station.report("""{"rid":3,"run":"Bench 3","st":"INFLIGHT","fs":1,"palt":40.0,"arate":80}""")
        waitFor("it left the pad") {
            FlightWatch.of(RocketKey(5, 3), container.fleet.flightsSeen.value)?.value?.launchedAtMs != null
        }
    }

    /**
     * Atlas is the active rocket: its board is the one that is synced.  The
     * voice calls out Comet, which the base station hears, and after it a board
     * that this phone does not know.
     */
    @Test
    fun theVoice_goesByTheSettingsOfTheRocketItFollows() {
        val atlas = rocket("Atlas", "BOARD1")
        val comet = rocket("Comet", "BOARD2")
        onFleet {
            container.profileStore.updateRocket(comet) { it.copy(hasDrogue = false) }
            container.knownDevices.deviceDidReportIdentity("BOARD2", "Bench 2", BleDeviceType.ROCKET, 5, 2, null)
        }
        val station = connect("bs:01", "STATION", type = "B")
        station.report("""{"type":"config_identity","uid":"STATION","dt":"B","nid":5}""")
        connect("aa:01", "BOARD1").run {
            report("""{"type":"config_identity","uid":"BOARD1","un":"Bench 1","dt":"R","nid":5,"rid":1}""")
            settingsAreRead()
        }
        assertEquals(atlas, container.profileStore.activeId.value)

        val phone = shadowOf(ShadowTextToSpeech.getLastTextToSpeechInstance())
        phone.onInitListener.onInit(TextToSpeech.SUCCESS)
        fun chutesCalled() = phone.spokenTextList.filter { it.endsWith(" out.") }

        /** Fast, then on a chute at 590 m, for as long as it takes to count as one. */
        fun fall(boardId: Int) {
            val before = chutesCalled().size
            fun hear(alt: Int, rate: Int) {
                station.report(
                    """{"rid":$boardId,"run":"Bench $boardId","st":"INFLIGHT","fs":5,"palt":$alt,"arate":$rate}""",
                )
                waitFor("it is heard") {
                    session("bs:01").remoteRockets.value.any { it.telemetry.pressureAlt == alt.toFloat() }
                }
                onFleet()
            }
            onFleet { session("bs:01").setFocusRocket(boardId) }
            hear(600 + boardId, -40)
            hear(590 + boardId, -8)
            Thread.sleep(DeploymentWatcher.TRANSITION_HOLD_MS)
            hear(580 + boardId, -8)
            waitFor("its chute is called") { chutesCalled().size > before }
        }
        for (boardId in listOf(2, 1, 3)) fall(boardId)
        // And it says whose they are, now that there is more than one (T11-S8).
        assertEquals(listOf("Comet. Main out.", "Atlas. Drogue out.", "Bench 3. Chute out."), chutesCalled())
    }

    /** The same two rockets, and the map's landing prediction. */
    @Test
    fun theLandingPrediction_takesTheSettingsOfTheRocketItIsAbout() {
        val atlas = rocket("Atlas", "BOARD1")
        val comet = rocket("Comet", "BOARD2")
        onFleet {
            // From 300 m at 20 m/s: 51 s under Atlas's two chutes, 15 s under Comet's one.
            container.profileStore.updateRocket(atlas) { it.copy(mainRateFps = 15.0, mainDeployAltAglFt = 700.0) }
            container.profileStore.updateRocket(comet) { it.copy(hasDrogue = false, mainRateFps = 30.0) }
            container.knownDevices.deviceDidReportIdentity("BOARD2", "Bench 2", BleDeviceType.ROCKET, 5, 2, null)
        }
        val station = connect("bs:01", "STATION", type = "B")
        station.report("""{"type":"config_identity","uid":"STATION","dt":"B","nid":5}""")
        connect("aa:01", "BOARD1").run {
            report("""{"type":"config_identity","uid":"BOARD1","un":"Bench 1","dt":"R","nid":5,"rid":1}""")
            settingsAreRead()
        }
        assertEquals(atlas, container.profileStore.activeId.value)
        assertEquals("bs:01", container.fleet.activeDeviceId.value)

        /** Falling at 20 m/s from 300 m: how long until it is down. */
        fun fall(boardId: Int, lat: Double): Double {
            onFleet { session("bs:01").setFocusRocket(boardId) }
            station.report(
                """{"rid":$boardId,"run":"Bench $boardId","st":"INFLIGHT","fs":5,""" +
                    """"lat":$lat,"lon":-76.1,"nsat":8,"palt":300.0,"arate":-20.0}""",
            )
            waitFor("it is predicted") { container.landingPredictor.prediction.value?.snapshotLat == lat }
            return container.landingPredictor.prediction.value!!.descentTrack.last().timeS
        }
        assertEquals("Comet has one chute, and it is out", 15.0, fall(2, lat = 39.0), 1.0)
        assertEquals("slower under Atlas's main, from 700 ft", 51.0, fall(1, lat = 39.1), 1.0)
        assertEquals(atlas, container.profileStore.activeId.value)

        // A board that this phone does not know: not Atlas's landing, and none made with Atlas's
        // settings. A rough one, at the rate it falls now.
        onFleet { session("bs:01").setFocusRocket(3) }
        station.report("""{"rid":3,"run":"Bench 3","st":"READY","fs":0,"lat":39.2,"lon":-76.1,"nsat":8,"palt":0.0}""")
        waitFor("it is heard") { session("bs:01").telemetry.value.sourceRocketId == 3 }
        onFleet()
        assertNull("none on the pad", container.landingPredictor.prediction.value)
        assertEquals("300 m at 20 m/s", 15.0, fall(3, lat = 39.2), 1.0)
        val rough = container.landingPredictor.prediction.value!!
        assertTrue(rough.isRough)
        assertEquals("it claims no radius", 0.0, rough.uncertaintyMeters, 0.0)
    }

    /**
     * The connected bar's wind icon opens Drift Prediction on the rocket that
     * the connected board flies in, whichever one was used there last (user,
     * 2026-12-27): the front page's button is out of reach while connected.
     */
    @Test
    fun driftPrediction_fromAConnectedBoard_opensOnItsRocket() {
        val atlas = rocket("Atlas", "BOARD1")
        val zeus = rocket("Zeus")
        val prefs = app.getSharedPreferences("driftprediction", Context.MODE_PRIVATE)
        prefs.edit().putString("rocketId", zeus.toString()).commit()
        open {
            connect("aa:01", "BOARD1")
            assertEquals(
                atlas,
                driftPredictionRocket(session("aa:01"), container.profileStore, container.knownDevices, isVirtual = false),
            )
            compose.onNodeWithContentDescription(DRIFT_PREDICTION_TITLE).performClick()
            waitFor("Drift Prediction is open") { count("Forecast winds, up to 16 days ahead.") == 1 }
            assertEquals(listOf(1, 0), listOf(count("Atlas  ▾"), count("Zeus  ▾")))
            // Done is back to the dashboard, still connected.
            tap("Done")
            assertEquals(0, count("Forecast winds, up to 16 days ahead."))
            assertEquals("aa:01", container.fleet.activeDeviceId.value)
        }
        assertEquals("the rocket used there from now on", atlas.toString(), prefs.getString("rocketId", null))
    }

    /**
     * `GAP-U9`: predicted at home, and there again at the field with no
     * signal.  `GAP-U11`: the pad stays where it was put.
     */
    @Test
    fun driftPrediction_madeAtHome_isThereAtTheField() {
        val hours = (0 until 72).toList()
        var online = true
        container.windForecasts = WindForecasts(null) { _, _, _, _ ->
            if (!online) return@WindForecasts WindAnswer.Failed(WindFetchResult.NO_CONNECTION)
            WindAnswer.Body(
                """{"elevation":0.0,"hourly":{"time":[${hours.joinToString { "\"t$it\"" }}],
                "wind_speed_1000hPa":[${hours.joinToString { "10" }}],
                "wind_direction_1000hPa":[${hours.joinToString { "270" }}]}}""",
            )
        }
        rocket("Atlas", "BOARD1")
        fun phoneAt(lat: Double, lon: Double) = container.phoneLocation.onFix(PhoneLocationManager.PhoneFix(lat, lon, null))
        phoneAt(40.125, -105.25)
        fun openIt() {
            compose.onNodeWithContentDescription(DRIFT_PREDICTION_TITLE).performClick()
            waitFor("Drift Prediction is open") { count("Forecast winds, up to 16 days ahead.") == 1 }
        }
        open {
            connect("aa:01", "BOARD1")
            openIt()
            assertEquals("the first pad is where the phone is", 1, count("40.125000"))
            assertEquals("nothing was predicted yet", 0, count("Landing"))
            tap("Predict")
            waitFor("it is predicted") { count("Landing") == 1 }
            assertTrue("the unit setting", count("12 mph") > 0)
            tap("Done")

            online = false
            phoneAt(40.2, -105.25)
            openIt()
            assertEquals("the pad stays", listOf(1, 1), listOf(count("40.125000"), count("-105.250000")))
            assertEquals(1, count("The pad is 5.18 mi from this phone."))
            assertEquals("the prediction is there", 1, count("Landing"))
            tap("Predict")
            waitFor("again, with no signal") { count("Landing") == 1 && count("Predict") == 1 }
            assertEquals(0, count(WindFetchResult.NO_CONNECTION))
            assertEquals(1, count("Forecast from"))
            tap("Share")
            val sent = shadowOf(app).nextStartedActivity.getParcelableExtra(Intent.EXTRA_INTENT, Intent::class.java)!!
            val text = sent.getStringExtra(Intent.EXTRA_TEXT).orEmpty()
            assertEquals("Atlas, predicted landing", text.lines().first())
            assertTrue(text, "Pad: 40.125000, -105.250000" in text.lines())
        }
    }

    /**
     * `T06-S4`: the guide saves a map from Drift Prediction, and only the Map
     * tab offered it here.  `GAP-U13`: an area with holes says so.
     */
    @Test
    fun driftPrediction_opensTheOfflineMaps_andKeepsWhatWasTyped() {
        rocket("Atlas", "BOARD1")
        val pad = OfflineRegion(
            name = "Home field", lat = 40.0, lon = -105.0, radiusMeters = 5000.0, minZoom = 10, maxZoom = 16,
            source = "usgsTopo", tileCount = 2991, bytes = 70_000_000, savedAtMs = 1_000, failed = 412,
        )
        onFleet { container.regionStore.add(pad) }
        open {
            connect("aa:01", "BOARD1")
            compose.onNodeWithContentDescription(DRIFT_PREDICTION_TITLE).performClick()
            waitFor("Drift Prediction is open") { count("Forecast winds, up to 16 days ahead.") == 1 }
            compose.onNodeWithText("Latitude").performScrollTo().performTextReplacement("40.125")

            compose.onNode(hasContentDescription("Map source", substring = true)).performScrollTo().performClick()
            compose.onNodeWithText("Manage offline maps…").performClick()
            waitFor("the saved areas are listed") { count("Home field") == 1 }
            assertEquals(1, count("Incomplete: 412 of 2991 tiles are missing."))
            compose.onNodeWithText(OfflineAreaText.GET_MISSING).assertIsEnabled()
            onFleet { container.regionStore.completed(pad, 2991, 80_000_000, failed = 0) }
            assertEquals("a whole one has nothing to say", 0, count(OfflineAreaText.GET_MISSING))

            compose.onAllNodesWithText("Done").onLast().performClick()
            waitFor("they are closed") { count("Home field") == 0 }
            assertEquals("what was typed is still there", 1, count("40.125"))
        }
    }

    /** `T06-S5`: a pick on one map is what the next one opens on. */
    @Test
    fun theMapLayer_isRememberedFromOneMapToTheNext() {
        rocket("Atlas", "BOARD1")
        open {
            connect("aa:01", "BOARD1")
            compose.onNodeWithContentDescription("Map").performClick()
            waitFor("the map is up") { count("USGS Imagery + Topo") == 1 }
            assertEquals("Reverse Drift Cast is in Flight stabilization (GAP-U12)", 0, count("Drift Cast"))
            compose.onNode(hasContentDescription("Map source", substring = true)).performClick()
            compose.onNodeWithText("USGS Topo").performClick()
            assertEquals(1, count("USGS Topo"))
            compose.onNodeWithContentDescription(DRIFT_PREDICTION_TITLE).performClick()
            waitFor("Drift Prediction shows it too") { count("USGS Topo") == 1 }
        }
    }

    /**
     * From a base station's page it is the rocket of the board it follows.
     * Where the app cannot name that one, the active rocket; with neither,
     * none, and the screen picks as it does from the front page.
     */
    @Test
    fun driftPrediction_fromABaseStation_isForTheRocketItFollows() {
        val atlas = rocket("Atlas")
        val zeus = rocket("Zeus", "BOARD1")
        onFleet {
            container.knownDevices.deviceDidReportIdentity(
                "BOARD1", "Main", BleDeviceType.ROCKET, 5, rocketID = 1, pusher = null,
            )
        }
        val station = connect("bs:01", "STATION", type = "B")
        station.report("""{"type":"config_identity","uid":"STATION","dt":"B","nid":5}""")
        waitFor("its network is read") { session("bs:01").identity.value.networkId == 5 }
        fun opensOn() = driftPredictionRocket(
            session("bs:01"), container.profileStore, container.knownDevices, isVirtual = false,
        )
        onFleet { container.profileStore.setActive(null) }
        assertEquals("no board heard, no active rocket", null, opensOn())
        onFleet { container.profileStore.setActive(atlas) }
        assertEquals("no board heard yet", atlas, opensOn())

        station.report("""{"rid":1,"run":"Main","st":"READY","fs":64}""")
        waitFor("it follows the board") { opensOn() == zeus }
        assertEquals("the Virtual Rocket's flights are nobody's", atlas,
            driftPredictionRocket(session("bs:01"), container.profileStore, container.knownDevices, isVirtual = true))
    }

    /** The ✕ is where the back arrow is on the other tabs: a tap on it drops nothing yet. */
    @Test
    fun theCross_asksWhichBoardToDisconnect() {
        rocket("Atlas", "BOARD1")
        container.knownDevices.markProvisioned("STATION")
        fun connected() = container.fleet.devices.value.keys
        fun cross() = compose.onNodeWithContentDescription("Disconnect").performClick()
        open {
            for ((id, board, type) in listOf(Triple("aa:01", "BOARD1", "R"), Triple("bs:01", "STATION", "B"))) {
                connect(id, board, type).report("""{"type":"config_identity","uid":"$board","un":"The $board"}""")
                waitFor("$id has its name") { session(id).displayName == "The $board" }
            }
            val names = listOf("aa:01", "bs:01").map { "Disconnect ${session(it).displayName}" }
            cross()
            assertEquals(listOf(1, 1, 1, 1), (names + "Disconnect all" + "Cancel").map(::count))
            compose.onNodeWithText("Cancel").performClick()
            assertEquals(setOf("aa:01", "bs:01"), connected())
            cross()
            compose.onNodeWithText(names[0]).performClick()
            waitFor("the board is gone, and only it") { connected() == setOf("bs:01") }
            // One board: it is in the title.
            cross()
            assertEquals(listOf(1, 0), listOf("${names[1]}?", "Disconnect all").map(::count))
            compose.onNodeWithText("Disconnect").performClick()
            waitFor("none is left") { connected().isEmpty() }
        }
    }

    /**
     * Six buttons on the connected bar, each with its name under it. On a 320 dp
     * screen (this one) each gives a little, so that the last, Settings, is not
     * squeezed out.  The units are not one of them: they are in Settings.
     */
    @Test
    fun theConnectedBarsButtons_allFitANarrowScreen() {
        rocket("Atlas", "BOARD1")
        open {
            connect("aa:01", "BOARD1")
            settle()
            val bounds = listOf("Disconnect", "Files", "Map", DRIFT_PREDICTION_TITLE, "Voice on", "Settings").map {
                compose.onNodeWithContentDescription(it).fetchSemanticsNode().layoutInfo.coordinates.boundsInWindow()
            }
            // Whole, and on the screen.
            for ((i, b) in bounds.withIndex()) {
                assertTrue("button $i is ${b.width} wide: $b", b.width == 52f && b.height == 48f && b.left >= 0f && b.right <= 320f)
                if (i > 0) assertTrue("button $i overlaps the one before: $bounds", b.left >= bounds[i - 1].right)
            }
        }
        assertEquals(60f, connectedTopBarSlot(412.dp).value)
        assertEquals(352f / 6, connectedTopBarSlot(360.dp).value, 0.01f)
        assertEquals(52f, connectedTopBarSlot(320.dp).value, 0.01f)
    }

    @Test
    fun aBoardThatConnects_isAskedAbout() = open {
        connect("aa:01", "BOARD1")
        assertEquals(listOf(1, 1), listOf(count("New Flight Computer"), count("Skip")))
    }

    /** From the front page, whatever is active. */
    @Test
    fun aRocketsSettings_areThoseOfTheOpenedRocket() {
        val atlas = rocket("Atlas")
        val borealis = rocket("Borealis")
        onFleet { container.profileStore.setActive(atlas) }
        open {
            for (step in listOf("Rockets", "Borealis", "Rocket Settings", "Sensors and Logging", "Manual")) tap(step)
        }
        assertEquals(
            listOf(emptySet(), setOf(ConfigGroup.IMU_ORIENT)),
            listOf(atlas, borealis).map { container.profileStore.ownedBy(it) },
        )
    }

    /** So is the airframe, and back from it is that rocket's page. */
    @Test
    fun anAirframe_isThatOfTheOpenedRocket() {
        if (currentEdition == AppEdition.STORE) return
        val atlas = rocket("Atlas")
        val borealis = rocket("Borealis")
        onFleet { container.profileStore.setActive(atlas) }
        open { activity ->
            for (step in listOf("Rockets", "Borealis", "Airframe", "Add Motor")) tap(step)
            waitFor("the motor") { count("Motor 1") == 1 }
            activity.onActivity { it.onBackPressedDispatcher.onBackPressed() }
            waitFor("the rocket's page") { count("Rocket Settings") == 1 }
        }
        assertEquals(
            listOf(null, Airframe(motors = listOf(AirframeMotor()))),
            listOf(atlas, borealis).map { container.profileStore.rocket(it)?.airframe },
        )
    }

    /** Storage is freed outside the app, and the app is most often ended while it is out of sight. */
    @Test
    fun whatThePhoneHadNoRoomFor_isSavedAsTheAppIsLeftAndOpened() {
        val atlas = rocket("Atlas")
        val inTheWay = File(app.filesDir, "rocket_settings/${atlas.toString().uppercase()}.json.tmp")
        open { activity ->
            for ((bias, state) in listOf(1 to Lifecycle.State.CREATED, 2 to Lifecycle.State.RESUMED)) {
                check(inTheWay.mkdir())
                onFleet { container.profileStore.edit(atlas) { it.copy(servoBias1 = bias) } }
                assertEquals(true, container.profileStore.changesUnsaved.value)
                check(inTheWay.delete())
                activity.moveToState(state)
                onFleet()
                assertEquals("$state", false, container.profileStore.changesUnsaved.value)
            }
        }
    }

    /** My Devices, too: a board that is not on its list is in no rocket at the next start. */
    @Test
    fun aBoardThatThePhoneHadNoRoomFor_isSavedInMyDevicesThen() {
        val folder = File(app.dataDir, "shared_prefs")
        val aside = File(app.dataDir, "aside")
        /** Android writes the list a moment later, or as an activity stops. */
        fun saveNow() { Class.forName("android.app.QueuedWork").getMethod("waitToFinish").invoke(null) }
        fun isSaved(board: String): Boolean {
            saveNow()
            return board in File(folder, "known_devices.xml").readText()
        }
        rocket("Atlas", "BOARD1")
        check(isSaved("BOARD1"))
        open { activity ->
            for ((board, state) in listOf("BOARD2" to Lifecycle.State.CREATED, "BOARD3" to Lifecycle.State.RESUMED)) {
                // There is no place for a file any more, and then there is again.
                check(folder.renameTo(aside) && folder.createNewFile())
                onFleet { container.knownDevices.markProvisioned(board) }
                saveNow()
                check(folder.delete() && aside.renameTo(folder))
                check(!isSaved(board))
                activity.moveToState(state)
                onFleet()
                assertTrue("$state", isSaved(board))
            }
        }
    }

    /**
     * The first board that connects would be the only one on the next list, and
     * every other one be taken for forgotten at the next start.  One that is
     * forgotten then does leave its rocket.
     */
    @Test
    fun whereMyDevicesCannotBeRead_everyBoardStaysInItsRocket() {
        val atlas = rocket("Atlas", "BOARD1")
        val borealis = rocket("Borealis", "BOARD2")
        fun AppContainer.hears(board: String, boardId: Int) = knownDevices.deviceDidReportIdentity(
            board, "", BleDeviceType.ROCKET, 5, rocketID = boardId, pusher = null,
        )
        /** The boards in the two rockets, and the flight computers that My Devices lists. */
        fun AppContainer.boards(): List<List<String>> {
            val listed = knownDevices.devices.value
                .filter { it.deviceType == BleDeviceType.ROCKET && it.provisioned }.map { it.unitID }.sorted()
            return listOf(profileStore.boardsIn(atlas), profileStore.boardsIn(borealis), listed)
        }
        onFleet {
            container.hears("BOARD1", 1)
            container.hears("BOARD2", 2)
        }
        val prefs = app.getSharedPreferences("known_devices", Context.MODE_PRIVATE)
        val list = prefs.getString("devices_json", null)!!
        for ((what, left) in listOf(
            "no list" to null, "cut off" to list.dropLast(7),
            "one bad record" to list.replaceFirst(""""networkID":5""", """"networkID":300"""),
        )) {
            check(left != list && prefs.edit().putString("devices_json", left).commit())
            val all = listOf(listOf("BOARD1"), listOf("BOARD2"), listOf("BOARD1", "BOARD2"))
            val first = AppContainer(app)
            assertEquals(what, all, first.boards())
            first.hears("BOARD1", 1)

            val second = AppContainer(app)
            assertEquals("$what, the next start", all, second.boards())
            second.knownDevices.forget("BOARD2")

            val third = AppContainer(app)
            val without = listOf(listOf("BOARD1"), emptyList(), listOf("BOARD1"))
            assertEquals("$what, and one forgotten", without, third.boards())
            third.profileStore.moveBoard("BOARD2", borealis)
        }
    }

    /**
     * An older version's files are read by what My Devices knows of the boards.
     * Two Beetles that differ in the fin gains, which a Beetle does not use,
     * both stay in their rocket.  One that was forgotten is in none.
     */
    @Test
    fun whatAnOlderVersionLeft_isReadByWhatMyDevicesKnows() {
        val atlas = rocket("Atlas")
        val boards = listOf("BOARD1", "BOARD2", "BOARD3")
        onFleet {
            for (board in boards) with(container.knownDevices) {
                deviceDidReportIdentity(board, "", BleDeviceType.ROCKET, 5, rocketID = 1, pusher = null)
                deviceDidReportFlightComputer(board, "1.0", "M3", "M3")
            }
            container.knownDevices.forget("BOARD3")
        }
        val id = atlas.toString().uppercase()
        for (new in listOf("rocket_settings/$id.json", "boards.json")) File(app.filesDir, new).delete()
        check(File(app.filesDir, "rocket_profiles").mkdir())
        boards.forEachIndexed { i, board ->
            val record = UUID.randomUUID().toString().uppercase()
            File(app.filesDir, "rocket_profiles/$record.json").writeText(
                """{"id":"$record","name":"Atlas","rocketId":"$id","lastUsedUnitID":"$board",""" +
                    """"boardReadAt":80000000$i,"pidKp":0.${i + 2}}""",
            )
        }
        app.getSharedPreferences("rocket_profiles", Context.MODE_PRIVATE).edit()
            .putString("rocket_of_board", boards.joinToString(",", "{", "}") { """"$it":"$id"""" }).commit()

        assertEquals(listOf("BOARD1", "BOARD2"), AppContainer(app).profileStore.boardsIn(atlas))
    }

    companion object {
        private var before: ProxySelector? = null

        /** The app looks for an update and for the ionosphere of the day as it starts: not from a test. */
        /** A phone on its side, and upright as the other tests have it. */
        const val ON_ITS_SIDE = "+w720dp-h360dp-land"
        const val UPRIGHT = "+w320dp-h1600dp-port"

        @BeforeClass @JvmStatic fun goOffline() {
            before = ProxySelector.getDefault()
            ProxySelector.setDefault(
                object : ProxySelector() {
                    override fun select(uri: URI?): List<Proxy> = throw IOException("offline")
                    override fun connectFailed(uri: URI?, sa: SocketAddress?, e: IOException?) = Unit
                },
            )
        }

        @AfterClass @JvmStatic fun goOnline() = ProxySelector.setDefault(before)
    }
}
