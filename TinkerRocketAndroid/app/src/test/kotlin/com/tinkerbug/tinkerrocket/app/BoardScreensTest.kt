package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performImeAction
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTextReplacement
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FakeFirmware
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.KnownDeviceStorage
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.PreflightItem
import com.tinkerbug.tinkerrocket.session.PreflightItemKind
import com.tinkerbug.tinkerrocket.session.PreflightStore
import com.tinkerbug.tinkerrocket.session.ProfileRollWaypoint
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.TrCharacteristic
import com.tinkerbug.tinkerrocket.session.TransportEvent
import java.io.File
import java.util.UUID
import kotlin.coroutines.CoroutineContext
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import org.json.JSONObject
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * What the screens of a connected board show of its rocket: the pre-flight
 * page and the dashboard's line to it go by the board on screen, whichever one
 * is being synced; the pyro fields wait for the limits of a channel that fires
 * on the way up; a servo bias stays one a board can be sent; the fields have
 * the names a reason gives them; Send All is there with the flight computer
 * off and after a write that failed, too; the servos and the files wait while
 * the board sends a file; and what is asked about a board, once a connection.
 */
@RunWith(AndroidJUnit4::class)
class BoardScreensTest {

    @get:Rule val compose = createComposeRule()

    /** A board's link, which plays what the test has it report. */
    private class Link : BleTransport {
        private val fromBoard = MutableSharedFlow<TransportEvent>(extraBufferCapacity = 64)
        override val events: Flow<TransportEvent> = fromBoard

        /** The command whose write fails. */
        var refuses: Int? = null
        override suspend fun connect() = Unit
        override suspend fun requestMtu(target: Int): Int = 185
        override suspend fun enableNotifications(char: TrCharacteristic) = Unit
        override suspend fun write(char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean) =
            check(bytes[0].toInt() != refuses) { "not acknowledged" }
        override suspend fun read(char: TrCharacteristic): ByteArray = ByteArray(0)
        override suspend fun readRssi(): Int = -60
        override fun disconnect() = Unit

        fun report(json: String) = send(TrCharacteristic.TELEMETRY, json.encodeToByteArray())

        fun send(char: TrCharacteristic, frame: ByteArray) {
            fromBoard.tryEmit(TransportEvent.Notification(char, frame))
        }
    }

    private inner class Board(val unitId: String, type: BleDeviceType = BleDeviceType.ROCKET) {
        private val link = Link()
        val session = DeviceSession(
            scope = scope,
            transport = link,
            connectedDeviceName = "TR-R-$unitId",
            initialDeviceType = type,
            clock = { nowMs },
        ).also { sessions += it; it.start() }

        /** This connection, as the fleet has it. */
        val device = FleetDevice(
            deviceId = unitId, advertisedName = "TR-R-$unitId", generation = 1, session = session,
            transport = link, deviceType = type,
        )

        fun telemetry(railOn: Boolean = true) = link.report("""{"st":"READY","fs":${if (railOn) 16 else 0}}""")

        /** It runs, and reports its settings; [pyro] is its channel 1.  The hardware ID comes with them. */
        fun reports(pyro: String = """"p1e":true,"p1m":0,"p1v":1.0""") {
            telemetry()
            link.report(FakeFirmware.DEFAULT_CONFIG_JSON)
            link.report(
                """{"type":"config_pyro",$pyro,"p2e":false,"p2m":0,"p2v":0,"p3e":false,"p3m":0,"p3v":0,""" +
                    """"p4e":false,"p4m":0,"p4v":0,"src":"fc","fnv":true}""",
            )
            link.report("""{"type":"config_identity","uid":"$unitId","dt":"R"}""")
        }

        /** What an out computer that relays the flight computer's report adds. */
        fun reportsTheRest() {
            link.report("""{"type":"config_pyro","camt":2,"camsrc":"fc"}""")
            link.report("""{"type":"config_servo","sb2":0,"sb3":0,"sb4":0,"fmn":-20,"fmx":20,"faz":[0,90,180,270],"frv":0,"frrv":0}""")
            link.report(
                """{"type":"config_guid","gng":3,"gma":20,"gaf":0.5,"gmf":15,"gms":30,"gcd":0,"gtm":0,"gte":0,"gtn":0,""" +
                    """"gta":600,"gkp":0.1,"gkd":0.5,"glw":0,"gen":false}""",
            )
            link.report("""{"type":"config_roll","n":0,"wp":[]}""")
        }

        fun refuses(command: Int?) {
            link.refuses = command
        }

        fun lists(json: String) = link.send(TrCharacteristic.FILE_OPS, json.encodeToByteArray())

        /** Four bytes of a file from its byte [offset] on, the [last] of it or not. */
        fun sendsPiece(offset: Int, last: Boolean = false) = link.send(
            TrCharacteristic.FILE_TRANSFER,
            byteArrayOf(offset.toByte(), 0, 0, 0, 4, 0, if (last) 1 else 0, 1, 2, 3, 4),
        )

        /** The max tilt since launch of its channel 1, in the report that follows the channels. */
        fun reportsLimits(tilt: Int) = link.report("""{"type":"config_pyro_lim","p1te":$tilt,"src":"fc"}""")
    }

    private val sessions = mutableListOf<DeviceSession>()
    private val scope = CoroutineScope(Dispatchers.Unconfined)

    /** The clock the boards' telemetry arrives by. */
    private var nowMs = 1_800_000_000_000L
    private val folder = java.nio.file.Files.createTempDirectory("boardscreens").toFile()
    private val store = RocketProfileStore(
        File(folder, "rockets"),
        object : ActiveProfileStorage {
            override fun loadActiveId(): String? = null
            override fun saveActiveId(id: String?) = Unit
        },
    )
    private val preflight = PreflightStore(File(folder, "preflight")).also { it.migrateToStepMenu(emptyList()) }
    private val settingsStep = preflight.addMasterItem(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED))
    private val syncer = ActiveRocketSyncer(scope)
    private val known = KnownDeviceStore(object : KnownDeviceStorage {
        override fun loadDevicesJson(): String? = null
        override fun saveDevicesJson(json: String) = Unit
        override fun loadLegacyKnownIds(): List<String>? = null
        override fun removeLegacyKnownIds() = Unit
    })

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

    @After fun close() {
        syncer.detach()
        sessions.forEach { it.close() }
        folder.deleteRecursively()
    }

    /** A rocket whose checklist is the settings step, with [board] in it. */
    private fun rocket(name: String, board: String? = null): UUID {
        val id = store.addRocket(name).id
        if (board != null) store.moveBoard(board, id)
        preflight.assign(settingsStep.id, id)
        return id
    }

    private var screen by mutableStateOf<(@Composable () -> Unit)?>(null)
    private var isHosted = false

    private fun show(content: @Composable () -> Unit) {
        screen = content
        if (!isHosted) compose.setContent { screen?.invoke() }
        isHosted = true
        compose.waitForIdle()
    }

    private fun showPreflight(board: Board) = show {
        PreflightRunScreen(board.session, preflight, store, syncer, scope, onBack = {})
    }

    private fun showLine(board: Board) = show {
        PreflightAdvisoryLine(board.session, preflight, store, syncer, onOpen = {})
    }

    private fun showSettings(board: Board) = show { SettingsScreen(store, syncer, scope, board.session) }

    private fun showDashboard(board: Board) = show {
        DashboardScreen(
            fleet = buildDemoFleet(ApplicationProvider.getApplicationContext(), scope), device = board.device,
            onDisconnect = {}, syncer = syncer, profileStore = store,
        )
    }

    /** What is asked about [board]; its moves are made on [moves]. */
    private fun showQuestions(board: Board, moves: CoroutineScope = scope) = show {
        BoardQuestions(
            connected = listOf(board.device), active = board.device, syncer = syncer, rockets = store,
            knownDevices = known, appNetworkId = 0, fleetScope = moves, rocketIdsInUse = { _, _ -> emptySet() },
        )
    }

    /** The board [unitId], connected: the syncer is on it, and it has said which it is. */
    private fun connect(unitId: String): Board {
        val board = Board(unitId)
        syncer.attach(board.session, store)
        board.reports()
        return board
    }

    private fun count(text: String, substring: Boolean = false): Int {
        compose.waitForIdle()
        return compose.onAllNodesWithText(text, substring = substring).fetchSemanticsNodes().size
    }

    /** What the field [label] holds; null: there is none. */
    private fun field(label: String): String? {
        compose.waitForIdle()
        return compose.onAllNodes(hasText(label) and hasSetTextAction()).fetchSemanticsNodes().firstOrNull()
            ?.config?.get(SemanticsProperties.EditableText)?.text
    }

    private fun type(label: String, text: String) {
        val field = compose.onNode(hasText(label) and hasSetTextAction())
        field.performTextReplacement(text)
        field.performImeAction()
        compose.waitForIdle()
    }

    // ── Pre-flight ───────────────────────────────────────────────────────

    /**
     * Two flight computers are connected directly, and only one of them is
     * synced.  The other's checklist is its own rocket's, and its settings
     * step waits, though the synced one's is done.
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

        showPreflight(synced)
        assertEquals(1, count("Atlas"))
        assertEquals(1, count("All 1 steps complete"))
        showPreflight(other)
        assertEquals(1, count("Borealis"))
        assertEquals(0, count("Atlas"))
        assertEquals(1, count("0 of 1 steps done"))
        assertEquals(1, count(READING))

        showLine(synced)
        assertEquals(1, count("Preflight complete", substring = true))
        showLine(other)
        assertEquals(1, count("Preflight 0/1", substring = true))
    }

    @Test
    fun aBoardInNoRocket_hasNoChecklist() {
        store.setActive(rocket("Atlas"))
        val board = Board("BOARD1")
        showPreflight(board)
        assertEquals("it has not said which board it is", 1, count(READING))

        board.reports()
        assertEquals(1, count("Not in a rocket. Choose the rocket this board flies in to run its checklist."))
        assertEquals(0, count("Atlas"))
        showLine(board)
        assertEquals("no line on the dashboard", 0, count("Preflight", substring = true))
    }

    @Test
    fun aBaseStationsPreflight_isTheActiveRockets() {
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        showPreflight(station)
        assertEquals(1, count("No active rocket. Connect a board that's in a rocket to run its checklist."))

        store.setActive(rocket("Atlas"))
        assertEquals(1, count("Atlas"))
        assertEquals(1, count("Needs a direct connection"))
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
        compose.onNodeWithText("Create and move").performClick()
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
        showQuestions(board, CoroutineScope(moves))
        for ((question, answer) in listOf(SET_UP to "Skip", WHICH_ROCKET to "Create and move")) {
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

    // ── Guidance ─────────────────────────────────────────────────────────

    /** A rocket's settings don't come over the radio, and it need not be the active rocket that is followed. */
    @Test
    fun theDashboardOfABaseStation_saysNothingOfTheActiveRocketsGuidance() {
        val atlas = rocket("Atlas", board = "BOARD1")
        store.edit(atlas) { it.copy(guidanceEnabled = true) }
        showDashboard(connect("BOARD1"))
        // The store edition shows no fin control.
        assertEquals(if (currentEdition == AppEdition.STORE) 0 else 1, count("Rocket guidance", substring = true))

        store.setActive(atlas)
        showDashboard(Board("STATION", BleDeviceType.BASE_STATION).also { it.telemetry() })
        assertEquals(0, count("Rocket guidance", substring = true))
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

    @Test
    fun thePyroFields_waitForTheLimits() {
        val board = stagingBoard()
        showSettings(board)
        assertEquals("the other settings are there", 1, count("IMU Mounting"))
        assertEquals(1, count(READING))
        assertEquals(0, count("Pyro Channel 1"))
        assertEquals(listOf(null, null, null), delayAndTilts())

        board.reportsLimits(tilt = 50)
        assertEquals(listOf("1.50", "50", "25"), delayAndTilts())
        assertEquals(0, count(READING))
    }

    /** Firmware from before they were reported: the rocket keeps its own. */
    @Test
    fun thePyroFields_openOnceTheWaitForTheLimitsIsOver() {
        val board = stagingBoard()
        showSettings(board)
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
        if (currentEdition == AppEdition.STORE) return assertEquals(0, count("+10°"))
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
        board.lists("""[{"name":"flight.bin","size":2000}]""")
        show { FilesScreen(board.device, scope) }
        val download = compose.onNodeWithContentDescription("Download")
        download.performClick()
        board.sendsPiece(0)
        assertEquals(1, count("Downloading flight.bin..."))
        assertEquals(0, count(DeviceSession.SENDS_FILE_TEXT))
        board.sendsPiece(8)
        assertEquals(1, count("Download failed: Incomplete"))
        assertEquals(1, count(DeviceSession.SENDS_FILE_TEXT))
        download.assertIsNotEnabled()

        board.sendsPiece(12, last = true)
        assertEquals(0, count(DeviceSession.SENDS_FILE_TEXT))
        download.assertIsEnabled()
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
        if (currentEdition == AppEdition.STORE) return assertNull(field("Bias 1"))
        for (n in 1..4) type("Bias $n", if (n % 2 == 0) "-40000" else "40000")
        val settings = store.settingsOf(atlas)!!
        assertEquals(
            listOf(32767, -32768, 32767, -32768),
            listOf(settings.servoBias1, settings.servoBias2, settings.servoBias3, settings.servoBias4),
        )
        assertEquals("32767", field("Bias 1"))
    }

    /** The reason why a setting is not sent names the field to change. */
    @Test
    fun theFieldsThatAReasonNames_areOnTheScreen() {
        val atlas = rocket("Atlas", board = "BOARD1")
        showSettings(connect("BOARD1"))
        if (currentEdition == AppEdition.STORE) return assertNull(field("Kp"))
        val labels = listOf<(RocketProfile) -> RocketProfile>(
            { it.copy(useAngleControl = true, rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 0f, angleDeg = 0f))) },
            { it.copy(useAngleControl = false, guidanceEnabled = true, pnGuidanceLaw = 0, antennaOffsetKnown = true) },
            { it.copy(pnGuidanceLaw = 1) },
        ).flatMap { change ->
            store.edit(atlas, mutate = change)
            compose.waitForIdle()
            compose.onAllNodes(hasSetTextAction()).fetchSemanticsNodes()
                .flatMap { it.config[SemanticsProperties.Text] }.map { it.text }
        }
        val cases = JSONObject(File(System.getProperty("tr.appBehaviorFixtures")!!, "settings_limits.json").readText())
            .getJSONArray("cases")
        val named = (0 until cases.length()).map { cases.getJSONObject(it) }.filterNot { it.isNull("reason") }
            .flatMap { FIELD_NAME.findAll(it.getString("reason")).map { name -> name.value } }.toSet()
        assertTrue("$named", "Kp" in named && "Max Pulse" in named && "Accel→Fin" in named)
        assertEquals(emptyList<String>(), named.filter { name -> labels.none { it.startsWith(name) } })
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
        const val READING = "Reading this board's settings..."
        const val SEND_ALL = "Send All Settings to Board"
        const val SET_UP = "Set up this device"
        const val WHICH_ROCKET = "Which rocket is TR-R-BOARD1 in?"

        /** A field in a reason: words with a capital letter, but not a unit after a number. */
        val FIELD_NAME = Regex("""(?<!\d )[A-Z][\w→-]+(?: [A-Z][\w→-]+)*""")
    }
}
