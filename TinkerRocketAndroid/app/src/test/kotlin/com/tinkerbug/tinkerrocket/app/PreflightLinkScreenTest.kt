package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Column
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.test.hasClickAction
import androidx.compose.ui.test.hasContentDescription
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ChecklistId
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.BleAdvertisement
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleScanner
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FakeFirmware
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FleetSessionFactory
import com.tinkerbug.tinkerrocket.session.KnownDeviceStorage
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.PreflightChecklist
import com.tinkerbug.tinkerrocket.session.PreflightItem
import com.tinkerbug.tinkerrocket.session.PreflightItemKind
import com.tinkerbug.tinkerrocket.session.PreflightObservation
import com.tinkerbug.tinkerrocket.session.PreflightStore
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.TrCharacteristic
import com.tinkerbug.tinkerrocket.session.TransportEvent
import com.tinkerbug.tinkerrocket.session.TransportFactory
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.emptyFlow
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import java.nio.file.Files
import java.util.UUID
import kotlin.coroutines.CoroutineContext

/**
 * Whose checklist a live link ticks.  A rocket's run is ticked, un-ticked and
 * frozen by live telemetry, and the screens used to read every link as "the
 * active rocket's": with Alpha active and Bravo's board connected, Bravo's
 * telemetry wrote Alpha's record.  These drive the screens with a real
 * session on a fake radio (the rule itself: RocketFlownByTest).
 *
 * And whose the open checklist is: the dashboard's stays its rocket's when
 * the link drops, where the dashboard's tools close with their link
 * (DashboardToolHost, driven on a real fleet over the same radios).
 */
@RunWith(AndroidJUnit4::class)
class PreflightLinkScreenTest {

    @get:Rule val compose = createComposeRule()

    /** A radio that says only what the test tells it to. */
    private class Radio : BleTransport {
        private val out = MutableSharedFlow<TransportEvent>(extraBufferCapacity = 64)
        override val events: Flow<TransportEvent> = out
        override suspend fun connect() = Unit
        override suspend fun requestMtu(target: Int): Int = 185
        override suspend fun enableNotifications(char: TrCharacteristic) = Unit
        override suspend fun write(char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean) = Unit
        override suspend fun read(char: TrCharacteristic): ByteArray = ByteArray(0)
        override suspend fun readRssi(): Int = -60
        override fun disconnect() = Unit

        fun send(json: String) {
            out.tryEmit(TransportEvent.Notification(TrCharacteristic.TELEMETRY, json.encodeToByteArray()))
        }

        /** The link drops. */
        fun drop() {
            out.tryEmit(TransportEvent.Disconnected(0))
        }
    }

    /** Runs what is launched on it when the test says so. */
    private class Later : CoroutineDispatcher() {
        private val blocks = ArrayDeque<Runnable>()

        override fun dispatch(context: CoroutineContext, block: Runnable) {
            blocks += block
        }

        fun runAll() {
            while (true) (blocks.removeFirstOrNull() ?: return).run()
        }
    }

    private class MemKnown : KnownDeviceStorage {
        private var json: String? = null
        override fun loadDevicesJson() = json
        override fun saveDevicesJson(json: String) { this.json = json }
        override fun loadLegacyKnownIds(): List<String>? = null
        override fun removeLegacyKnownIds() = Unit
    }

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
    private val known = KnownDeviceStore(MemKnown())
    private val scope = CoroutineScope(Dispatchers.Unconfined)
    private val sessions = mutableListOf<DeviceSession>()
    private val syncers = mutableListOf<ActiveRocketSyncer>()

    // Alpha is the active rocket throughout; Bravo's board is the one on the air.
    private val alpha = profiles.addRocket("Alpha")
    private val bravo = profiles.addRocket("Bravo")

    /** The checklists of the boards that fly in them. */
    private val alphas = ChecklistId(alpha.id, "boardA")
    private val bravos = ChecklistId(bravo.id, "boardB")
    private val logging = preflight.addStep(PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE), alphas)

    init {
        profiles.moveBoard("boardA", alpha.id)
        profiles.setActive(alpha.id)
        profiles.moveBoard("boardB", bravo.id)
        preflight.assign(logging.id, bravos)
        known.deviceDidReportIdentity("boardA", "Alpha FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        known.deviceDidReportIdentity("boardB", "Bravo FC", BleDeviceType.ROCKET, 7, 2, pusher = null)
    }

    @After fun closeSessions() {
        syncers.forEach { it.detach() }
        sessions.forEach { it.close() }
    }

    // The sessions' clock stands still unless a test moves it: a frame is as
    // fresh at the last assertion as when it was sent, however long the test
    // takes to run.
    private var nowMs = 1_000L

    private fun connect(radio: Radio, type: BleDeviceType): DeviceSession = DeviceSession(
        scope = scope,
        transport = radio,
        connectedDeviceName = if (type == BleDeviceType.BASE_STATION) "TR-B-Test" else "TR-R-Test",
        initialDeviceType = type,
        clock = { nowMs },
    ).also { sessions += it; it.start() }

    /** The board [unitId], directly connected, logging. */
    private fun direct(
        unitId: String,
        name: String,
        boardId: Int,
        radio: Radio,
        session: DeviceSession = connect(radio, BleDeviceType.ROCKET),
    ): DeviceSession {
        radio.send("""{"type":"config_identity","uid":"$unitId","un":"$name","nid":7,"rid":$boardId,"dt":"R"}""")
        radio.send("""{"st":"READY","fs":80}""")       // rail on, logging
        assertTrue(session.isConnected.value)
        assertEquals(unitId, session.identity.value.unitId)
        return session
    }

    /** Bravo's flight computer, directly connected, logging. */
    private fun bravoDirect(
        radio: Radio = Radio(),
        session: DeviceSession = connect(radio, BleDeviceType.ROCKET),
    ) = direct("boardB", "Bravo FC", 2, radio, session)

    /** Alpha's flight computer, directly connected, logging. */
    private fun alphaDirect(
        radio: Radio = Radio(),
        session: DeviceSession = connect(radio, BleDeviceType.ROCKET),
    ) = direct("boardA", "Alpha FC", 1, radio, session)

    /** Alpha's other flight computer, directly connected, logging. */
    private fun spareDirect(radio: Radio = Radio()) = direct("boardC", "Spare FC", 3, radio)

    /** A second board flies in Alpha, with a checklist of its own. */
    private val spares = ChecklistId(alpha.id, "boardC")

    private fun putTheSpareInAlpha() {
        profiles.moveBoard("boardC", alpha.id)
        preflight.assign(logging.id, spares)
        known.deviceDidReportIdentity("boardC", "Spare FC", BleDeviceType.ROCKET, 7, 3, pusher = null)
    }

    /** A base station on Alpha's network that hears Alpha's [frame] and follows it. */
    private fun baseStationOnAlpha(
        radio: Radio,
        frame: String,
        session: DeviceSession = connect(radio, BleDeviceType.BASE_STATION),
    ): DeviceSession {
        radio.send("""{"type":"config_identity","uid":"base0001","un":"Base","nid":7,"rid":0,"dt":"B"}""")
        radio.send(frame)
        assertEquals(1, session.focusRocketId.value)
        return session
    }

    /**
     * A real syncer attached to [session], with the board's own settings read
     * back over [radio]: where that board is in a rocket, it ends in step.
     */
    private fun syncerOn(session: DeviceSession, radio: Radio): ActiveRocketSyncer {
        val syncer = ActiveRocketSyncer(scope).also { syncers += it }
        syncer.attach(session, profiles)
        radio.send(FakeFirmware.DEFAULT_CONFIG_JSON)
        radio.send(pyroReport(ch1 = false))
        return syncer
    }

    /** The flight computer's own report of its pyro channels: all off, or the first on, 1 s after apogee. */
    private fun pyroReport(ch1: Boolean) =
        """{"type":"config_pyro","p1e":$ch1,"p1m":0,"p1v":${if (ch1) "1.0" else "0"},"p2e":false,"p2m":0,"p2v":0,""" +
            """"p3e":false,"p3m":0,"p3v":0,"p4e":false,"p4m":0,"p4v":0,"src":"fc","fnv":true}"""

    /** The first pyro channel of [rocket] is set on the phone, which its boards are then owed. */
    private fun setPyro1(rocket: UUID) =
        profiles.edit(rocket) { it.copy(pyro1Enabled = true, pyro1TriggerMode = 0, pyro1TriggerValue = 1f) }

    /** The settings step on [list], already ticked, as is the logging one. */
    private fun ticked(list: ChecklistId): PreflightItem {
        val settings = preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), list)
        preflight.record(PreflightObservation(verified = listOf(logging.id, settings.id)), list)
        return settings
    }

    private fun showChecklist(list: ChecklistId, syncer: ActiveRocketSyncer?, vararg links: DeviceSession) {
        compose.setContent {
            PreflightChecklistScreen(
                list = list,
                links = PreflightLinks(links.toList(), known),
                preflight = preflight,
                profiles = profiles,
                syncer = syncer,
                fleetScope = scope,
                onBack = {},
            )
        }
        compose.waitForIdle()
    }

    /** Several of them, one above the other. */
    private fun showChecklists(lists: List<ChecklistId>, syncer: ActiveRocketSyncer?, vararg links: DeviceSession) {
        compose.setContent {
            Column {
                for (list in lists) {
                    Column(Modifier.weight(1f)) {
                        PreflightChecklistScreen(
                            list = list, links = PreflightLinks(links.toList(), known), preflight = preflight,
                            profiles = profiles, syncer = syncer, fleetScope = scope, onBack = {},
                        )
                    }
                }
            }
        }
        compose.waitForIdle()
    }

    /** A line of the checklist, which may be below the fold. */
    private fun shows(text: String, substring: Boolean = false) {
        compose.onNodeWithText(text, substring = substring).performScrollTo().assertIsDisplayed()
    }

    private fun count(text: String) =
        compose.onAllNodesWithText(text, substring = true).fetchSemanticsNodes().size

    private fun key(item: PreflightItem) = item.id.toString().uppercase()

    private fun verified(list: ChecklistId): Set<String> =
        preflight.config(list)?.verified?.keys.orEmpty()

    private fun lapsed(list: ChecklistId): Set<String> =
        preflight.config(list)?.lapsed?.keys.orEmpty()

    private fun notApplicable(list: ChecklistId): Map<String, String> =
        preflight.config(list)?.notApplicable.orEmpty()

    private val loggingKey = logging.id.toString().uppercase()

    @Test
    fun theDashboardLine_ticksItsOwnLinksRocket_notTheActiveOne() {
        val session = bravoDirect()
        compose.setContent {
            ChecklistOfBoard(
                session = session,
                links = PreflightLinks(listOf(session), known),
                preflight = preflight,
                profiles = profiles,
                syncer = null,
                fleetScope = scope,
                onOpen = {},
            )
        }
        compose.waitForIdle()
        // Bravo's one step is seen good on Bravo's board: Bravo's list is done.
        compose.onNodeWithText("Checklist complete", substring = true).assertIsDisplayed()
        assertEquals(setOf(loggingKey), verified(bravos))
        assertEquals(emptySet<String>(), verified(alphas))
    }

    @Test
    fun aRocketsChecklist_isNotTickedByAnotherRocketsBoard() {
        val session = bravoDirect()
        compose.setContent {
            PreflightChecklistScreen(
                list = alphas,
                links = PreflightLinks(listOf(session), known),
                preflight = preflight,
                profiles = profiles,
                syncer = null,
                fleetScope = scope,
                onBack = {},
            )
        }
        compose.waitForIdle()
        // Alpha's screen, Bravo's board connected: Alpha's step waits.
        compose.onNodeWithText("0 of 1", substring = true).assertIsDisplayed()
        assertEquals(emptySet<String>(), verified(alphas))
        assertEquals(emptySet<String>(), verified(bravos))
    }

    /**
     * The Virtual Rocket's flights look like any relayed rocket's, and its
     * numbers can match a real board's: it ticks nothing and shows no line.
     */
    @Test
    fun theVirtualRocket_ticksNothing() {
        val session = bravoDirect()
        compose.setContent {
            ChecklistOfBoard(
                session = session,
                links = PreflightLinks(listOf(session), known, virtual = true),
                preflight = preflight,
                profiles = profiles,
                syncer = null,
                fleetScope = scope,
                onOpen = {},
            )
        }
        compose.waitForIdle()
        assertEquals(0, compose.onAllNodesWithText("Checklist", substring = true).fetchSemanticsNodes().size)
        assertEquals(emptySet<String>(), verified(bravos))
        assertEquals(emptySet<String>(), verified(alphas))
    }

    /**
     * Through a base station the rocket is the one it follows, and the
     * checklist its dashboard line opens keeps that rocket when the base
     * station moves to another.
     */
    @Test
    fun aBaseStationsChecklist_isTheFollowedRockets_andStaysOnIt() {
        val radio = Radio()
        val session = baseStationOnAlpha(
            radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""",
            onTheFleet("bs:01", radio, BleDeviceType.BASE_STATION),
        )
        showDashboard()
        compose.onNodeWithText("Checklist complete", substring = true).performClick()
        compose.waitForIdle()
        compose.onNodeWithText("Alpha FC").assertIsDisplayed()
        assertEquals(setOf(loggingKey), verified(alphas))
        assertEquals(emptySet<String>(), verified(bravos))

        // Bravo comes on the air and the base station is told to follow it.
        radio.send("""{"rid":2,"run":"Bravo FC","st":"READY","fs":0,"h":1}""")
        session.setFocusRocket(2)
        compose.waitForIdle()
        assertEquals(2, session.focusRocketId.value)
        // Still Alpha's list, and Bravo's "not logging" took nothing off it.
        compose.onNodeWithText("Alpha FC").assertIsDisplayed()
        assertEquals(0, compose.onAllNodesWithText("Bravo", substring = true).fetchSemanticsNodes().size)
        assertEquals(setOf(loggingKey), verified(alphas))
        assertEquals(emptySet<String>(), preflight.config(alphas)?.lapsed?.keys.orEmpty())
    }

    // ── The dashboard's checklist is its rocket's; a tool is its link's ──

    private val fleetRadios = mutableMapOf<String, Radio>()
    private val fleetTypes = mutableMapOf<String, BleDeviceType>()

    /**
     * A real fleet over the test's radios, where MainActivity reads its
     * active device: a link that drops takes its device out of it.
     */
    private val fleet: FleetManager<DeviceSession> by lazy {
        FleetManager(
            scope = scope,
            scanner = object : BleScanner {
                override fun advertisements(): Flow<BleAdvertisement> = emptyFlow()
            },
            transportFactory = object : TransportFactory {
                override fun create(deviceId: String, autoConnect: Boolean): BleTransport =
                    fleetRadios.getValue(deviceId)
            },
            sessionFactory = object : FleetSessionFactory<DeviceSession> {
                override fun create(
                    deviceId: String,
                    advertisedName: String,
                    generation: Int,
                    transport: BleTransport,
                    initialDeviceType: BleDeviceType,
                    seedFocusRocket: Int?,
                ): DeviceSession = connect(transport as Radio, fleetTypes.getValue(deviceId))

                override fun close(session: DeviceSession) = session.close()
            },
            knownDevices = known,
        )
    }

    /** [radio]'s board joins the fleet as [deviceId], as a tap in the scanner does. */
    private fun onTheFleet(deviceId: String, radio: Radio, type: BleDeviceType): DeviceSession {
        fleetRadios[deviceId] = radio
        fleetTypes[deviceId] = type
        fleet.connect(deviceId)
        return checkNotNull(fleet.devices.value[deviceId]) { "$deviceId did not connect" }.session
    }

    /**
     * The dashboard as MainActivity hosts it ([DashboardToolHost]).  The
     * screens with no device are one word, the dashboard is its checklist
     * line and a way into the servo test, and an open tool is drawn by
     * DashboardScreen as in the app.
     */
    private fun showDashboard() {
        // The servo test is drawn only with a syncer; it is attached to nothing here.
        val syncer = ActiveRocketSyncer(scope).also { syncers += it }
        compose.setContent {
            val devices by fleet.devices.collectAsState()
            val active by fleet.activeDeviceId.collectAsState()
            val activeDevice = active?.let { devices[it] }
            val checklist = remember { DashboardChecklist() }
            if (checklist.holdsTheScreen(activeDevice)) {
                DashboardToolHost(
                    checklist = checklist,
                    activeDevice = activeDevice,
                    checklistScreen = { list, onBack ->
                        PreflightChecklistScreen(
                            list = list, links = rememberPreflightLinks(fleet),
                            preflight = preflight, profiles = profiles, syncer = null,
                            fleetScope = scope, onBack = onBack,
                        )
                    },
                ) { device, tools ->
                    if (tools.tool != null) {
                        DashboardScreen(
                            fleet = fleet, device = device, onDisconnect = {}, syncer = syncer,
                            profileStore = profiles, tool = tools.tool, onTool = { tools.open(it, device.deviceId) },
                        )
                    } else {
                        Column {
                            Text("Dashboard of ${device.deviceId}")
                            ChecklistOfBoard(
                                session = device.session, links = rememberPreflightLinks(fleet),
                                preflight = preflight, profiles = profiles, syncer = null,
                                fleetScope = scope, onOpen = { checklist.open(it, device.deviceId, fleet) },
                            )
                            TextButton(onClick = { tools.open("servo", device.deviceId) }) {
                                Text("Open servo test")
                            }
                        }
                    }
                }
            } else {
                Text("No device")
            }
        }
        compose.waitForIdle()
    }

    /**
     * Opened from the dashboard's line, the checklist is the rocket's: when
     * its link drops it stays up, as the person left it and still theirs to
     * tick, until they go back (iOS: the sheet carries the rocket's id).
     */
    @Test
    fun theDashboardsChecklist_staysUpWhenItsLinkDrops() {
        val pin = preflight.addStep(PreflightItem(title = "Remove the pin"), alphas)
        val radio = Radio()
        alphaDirect(radio, onTheFleet("aa:01", radio, BleDeviceType.ROCKET))
        showDashboard()

        compose.onNodeWithText("Checklist 1/2", substring = true).performClick()
        compose.waitForIdle()
        shows("1 of 2 steps done")
        assertEquals(setOf(loggingKey), verified(alphas))
        // Into the editor, to see that the drop does not rebuild the screen.
        compose.onNodeWithText("Edit").performClick()
        compose.waitForIdle()
        compose.onNodeWithText("Edit checklist").assertIsDisplayed()

        radio.drop()
        compose.waitForIdle()
        assertEquals(emptySet<String>(), fleet.devices.value.keys)
        assertNull(fleet.activeDeviceId.value)
        compose.onNodeWithText("No device").assertDoesNotExist()
        compose.onNodeWithText("Edit checklist").assertIsDisplayed()

        // Alpha's list still, with what the board earned, and hand ticks work.
        compose.onNodeWithText("Done").performClick()
        compose.waitForIdle()
        shows("Alpha FC")
        shows("1 of 2 steps done")
        assertEquals(setOf(loggingKey), verified(alphas))
        compose.onNodeWithText("Remove the pin").performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(setOf(key(pin)), preflight.configs.value[alphas]?.checked?.keys)
        shows("All 2 steps complete")

        // Back is what closes it, onto the screens with no device.
        compose.onNodeWithText("← Back").performScrollTo().performClick()
        compose.waitForIdle()
        compose.onNodeWithText("No device").assertIsDisplayed()
    }

    /**
     * With another board connected the drop moves the dashboard to that
     * board.  The checklist stays, and stays the rocket's it was opened for.
     */
    @Test
    fun theDashboardsChecklist_staysOnItsRocketWhenTheDashboardMovesToAnotherBoard() {
        val alphaRadio = Radio()
        alphaDirect(alphaRadio, onTheFleet("aa:01", alphaRadio, BleDeviceType.ROCKET))
        val bravoRadio = Radio()
        bravoDirect(bravoRadio, onTheFleet("bb:02", bravoRadio, BleDeviceType.ROCKET))
        assertEquals("aa:01", fleet.activeDeviceId.value)
        showDashboard()
        compose.onNodeWithText("Dashboard of aa:01").assertIsDisplayed()

        compose.onNodeWithText("Checklist complete", substring = true).performClick()
        compose.waitForIdle()
        shows("Alpha FC")

        alphaRadio.drop()
        compose.waitForIdle()
        assertEquals("bb:02", fleet.activeDeviceId.value)
        shows("Alpha FC")
        assertEquals(0, count("Bravo"))
        assertEquals(0, count("Dashboard of"))

        compose.onNodeWithText("← Back").performScrollTo().performClick()
        compose.waitForIdle()
        compose.onNodeWithText("Dashboard of bb:02").assertIsDisplayed()
    }

    /** A tool talks to one board: it still closes when that board's link drops. */
    @Test
    fun aDashboardTool_stillClosesWhenItsLinkDrops() {
        val radio = Radio()
        alphaDirect(radio, onTheFleet("aa:01", radio, BleDeviceType.ROCKET))
        showDashboard()
        compose.onNodeWithText("Open servo test").performClick()
        compose.waitForIdle()
        compose.onNodeWithText("Servo Test").assertIsDisplayed()

        radio.drop()
        compose.waitForIdle()
        assertNull(fleet.activeDeviceId.value)
        compose.onNodeWithText("Servo Test").assertDoesNotExist()
        compose.onNodeWithText("No device").assertIsDisplayed()
    }

    /** And when the drop moves the dashboard to another board, which it must not drive. */
    @Test
    fun aDashboardTool_stillClosesWhenTheDashboardMovesToAnotherBoard() {
        val alphaRadio = Radio()
        alphaDirect(alphaRadio, onTheFleet("aa:01", alphaRadio, BleDeviceType.ROCKET))
        val bravoRadio = Radio()
        bravoDirect(bravoRadio, onTheFleet("bb:02", bravoRadio, BleDeviceType.ROCKET))
        showDashboard()
        compose.onNodeWithText("Open servo test").performClick()
        compose.waitForIdle()
        compose.onNodeWithText("Servo Test").assertIsDisplayed()

        alphaRadio.drop()
        compose.waitForIdle()
        assertEquals("bb:02", fleet.activeDeviceId.value)
        compose.onNodeWithText("Servo Test").assertDoesNotExist()
        compose.onNodeWithText("Dashboard of bb:02").assertIsDisplayed()
    }

    // ── What changes with no new frame ───────────────────────────────────

    /**
     * A checklist opened before the board has said which one it is: its frames
     * are nobody's until then, and its rocket's from then on.
     */
    @Test
    fun aBoardThatSaysWhichItIs_isReadFromThenOn() {
        val radio = Radio()
        val board = connect(radio, BleDeviceType.ROCKET)
        radio.send("""{"st":"READY","fs":80}""")
        showChecklist(bravos, null, board)
        shows("Not connected")
        assertEquals(emptySet<String>(), verified(bravos))

        radio.send("""{"type":"config_identity","uid":"boardB","un":"Bravo FC","nid":7,"rid":2,"dt":"R"}""")
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), verified(bravos))
        assertEquals(emptySet<String>(), verified(alphas))
    }

    /**
     * Told to follow another board, a base station's link holds that board's
     * last frame at once.  The one that was left is still heard, and is read
     * from its own frames.
     */
    @Test
    fun theBoardThatWasLeft_isStillReadFromItsOwnFrames() {
        val radio = Radio()
        val baseStation = baseStationOnAlpha(radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        radio.send("""{"rid":2,"run":"Bravo FC","st":"READY","fs":0,"h":1}""")       // not logging
        showChecklist(alphas, null, baseStation)
        assertEquals(setOf(loggingKey), verified(alphas))

        baseStation.setFocusRocket(2)
        compose.waitForIdle()
        assertEquals(2, baseStation.telemetry.value.sourceRocketId)
        assertEquals(0, count("Not connected"))
        shows("All 1 steps complete")
        assertEquals(setOf(loggingKey), verified(alphas))
        assertEquals(emptySet<String>(), lapsed(alphas))
        // What it says next counts, with nobody following it.
        radio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":0,"h":1}""")
        compose.waitForIdle()
        assertEquals(2, baseStation.focusRocketId.value)
        assertEquals(setOf(loggingKey), lapsed(alphas))
    }

    /**
     * Which board has the ID a base station follows is My Devices' to say, and
     * it can get to know a board, or give it another ID, between two frames.
     */
    @Test
    fun theBoardOnTheIdABaseStationFollows_isLookedUpAgain() {
        profiles.moveBoard("boardC", alpha.id)
        preflight.assign(logging.id, spares)
        val radio = Radio()
        val baseStation = connect(radio, BleDeviceType.BASE_STATION)
        radio.send("""{"type":"config_identity","uid":"base0001","un":"Base","nid":7,"rid":0,"dt":"B"}""")
        radio.send("""{"rid":3,"run":"Spare FC","st":"READY","fs":64,"h":1}""")
        showChecklist(spares, null, baseStation)
        shows("Not connected")

        known.deviceDidReportIdentity("boardC", "Spare FC", BleDeviceType.ROCKET, 7, 3, pusher = null)
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), verified(spares))
        assertEquals(0, count("Not connected"))

        known.deviceDidReportIdentity("boardC", "Spare FC", BleDeviceType.ROCKET, 7, 4, pusher = null)
        compose.waitForIdle()
        shows("· Not connected", substring = true)
    }

    // ── The settings sync is one board's ─────────────────────────────────

    /**
     * The syncer follows one board.  With Alpha's board read and in step, that
     * says nothing of Bravo's: its "Board settings confirmed" is not ticked by
     * it, and names the board that is synced.
     */
    @Test
    fun settingsConfirmed_isNotTickedByTheSyncOfAnotherRocketsBoard() {
        preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), bravos)
        val alphaRadio = Radio()
        val alphaBoard = alphaDirect(alphaRadio)
        val syncer = syncerOn(alphaBoard, alphaRadio)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        assertEquals(alpha.id, syncer.matchedRocketId.value)
        val bravoBoard = bravoDirect()

        showChecklist(bravos, syncer, alphaBoard, bravoBoard)
        // Bravo's own board is read: its logging ticks, and nothing else.
        assertEquals(setOf(loggingKey), verified(bravos))
        shows(ALPHA_IS_SYNCED)
        shows("1 of 2 steps done")
        assertEquals(emptyMap<String, String>(), notApplicable(bravos))
    }

    /**
     * The syncer is on a board that is in no rocket, and waits for one.  That
     * wait is that board's: Bravo's row does not read "Not in a rocket".
     */
    @Test
    fun settingsConfirmed_doesNotReadTheSyncersWaitForABoardInNoRocket() {
        preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), bravos)
        val strayRadio = Radio()
        val stray = connect(strayRadio, BleDeviceType.ROCKET)
        strayRadio.send("""{"type":"config_identity","uid":"stray","un":"Stray","nid":7,"rid":9,"dt":"R"}""")
        known.deviceDidReportIdentity("stray", "Stray", BleDeviceType.ROCKET, 7, 9, pusher = null)
        val syncer = syncerOn(stray, strayRadio)
        assertEquals(ActiveRocketSyncer.SyncState.NeedsRocket(), syncer.syncState.value)
        assertNull(syncer.matchedRocketId.value)
        val bravoBoard = bravoDirect()

        showChecklist(bravos, syncer, stray, bravoBoard)
        shows("Not synced while Stray is. Tap this board's rocket on the dashboard to sync it.")
        assertEquals(0, count("Not in a rocket"))
        assertEquals(setOf(loggingKey), verified(bravos))
    }

    /**
     * The syncer gets to a board that was moved a moment after the phone has it
     * in its next rocket.  What it says until then is of the last one, and
     * ticks nothing on the next one's list.
     */
    @Test
    fun settingsConfirmed_isNotTickedByTheSyncWithTheBoardsLastRocket() {
        val next = ChecklistId(bravo.id, "boardA")
        preflight.assign(logging.id, next)
        val settings = preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), next)
        val radio = Radio()
        val board = alphaDirect(radio)
        val later = Later()
        val syncer = ActiveRocketSyncer(CoroutineScope(later)).also { syncers += it }
        syncer.attach(board, profiles)
        radio.send(FakeFirmware.DEFAULT_CONFIG_JSON)
        radio.send(pyroReport(ch1 = false))
        later.runAll()
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        showChecklist(next, syncer, board)
        shows("0 of 2 steps done")

        profiles.moveBoard("boardA", bravo.id)
        compose.waitForIdle()
        assertEquals("it says so of Alpha", ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        assertEquals(alpha.id, syncer.matchedRocketId.value)
        shows(READING)
        assertEquals("the board is Bravo's, though", setOf(loggingKey), verified(next))

        later.runAll()
        compose.waitForIdle()
        assertEquals(bravo.id, syncer.matchedRocketId.value)
        assertEquals(setOf(loggingKey, key(settings)), verified(next))
    }

    /**
     * Nor does what the syncer says of the last one take a tick off there: that
     * the board was yet to be sent something of Alpha's, or was in no rocket.
     */
    @Test
    fun settingsConfirmed_isNotUntickedByWhatTheSyncerSaysOfTheBoardsLastRocket() {
        // Bravo has no settings of its own yet, so its next board is owed none.
        val next = ChecklistId(bravo.id, "boardA")
        preflight.assign(logging.id, next)
        val settings = ticked(next)
        val seen = verified(next)
        assertEquals(setOf(loggingKey, key(settings)), seen)
        val radio = Radio()
        val board = alphaDirect(radio)
        val later = Later()
        val syncer = ActiveRocketSyncer(CoroutineScope(later)).also { syncers += it }
        syncer.attach(board, profiles)
        radio.send(FakeFirmware.DEFAULT_CONFIG_JSON)
        radio.send(pyroReport(ch1 = false))
        profiles.edit(alpha.id) { it.copy(pidKp = 0.4f) }
        later.runAll()
        showChecklist(next, syncer, board)

        fun standsWhileTheSyncerIsBehind(says: ActiveRocketSyncer.SyncState) {
            profiles.moveBoard("boardA", bravo.id)
            compose.waitForIdle()
            assertEquals(says, syncer.syncState.value)
            assertEquals("$says", emptySet<String>(), lapsed(next))
            assertEquals("$says", seen, verified(next))
            shows("· $READING", substring = true)
        }
        standsWhileTheSyncerIsBehind(ActiveRocketSyncer.SyncState.Sending(setOf(ConfigGroup.PID)))

        profiles.unassignBoard("boardA")
        later.runAll()
        standsWhileTheSyncerIsBehind(ActiveRocketSyncer.SyncState.NeedsRocket())

        // Once it has got there it speaks of Bravo: the board has not
        // confirmed what it was sent last.
        later.runAll()
        compose.waitForIdle()
        assertEquals(ActiveRocketSyncer.SyncState.Sending(setOf(ConfigGroup.PID)), syncer.syncState.value)
        assertEquals(setOf(key(settings)), lapsed(next))
    }

    /** This rocket's board, and in step: the step ticks. */
    @Test
    fun settingsConfirmed_isTickedByTheSyncOfThisRocketsBoard() {
        val settings = preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), bravos)
        val radio = Radio()
        val bravoBoard = bravoDirect(radio)
        val syncer = syncerOn(bravoBoard, radio)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        assertEquals(bravo.id, syncer.matchedRocketId.value)

        showChecklist(bravos, syncer, bravoBoard)
        assertEquals(setOf(loggingKey, key(settings)), verified(bravos))
        shows("All 2 steps complete")
        assertEquals(listOf(0, 0), listOf(count(READING), count(PreflightChecklist.SETTINGS_NOT_READ)))
    }

    // ── One link per board ──────────────────────────────────────────────

    /**
     * Alpha's own board and a base station following Alpha are both
     * connected.  The list reads the board, wherever it stands among the
     * links: settings and pyro arming never ride LoRa.  When the board's
     * link drops, the base station is the rocket's link.
     */
    @Test
    fun aRocketWithTwoLinks_isReadThroughItsOwnBoard_andTheBaseStationTakesOver() {
        val settings = preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), alphas)
        // The base station has heard only the short kind of frame: logging is unheard.
        val relayRadio = Radio()
        val baseStation = baseStationOnAlpha(relayRadio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":0}""")
        val boardRadio = Radio()
        val board = alphaDirect(boardRadio)

        showChecklist(alphas, null, baseStation, board)
        // The board says logging; the base station could not have.
        assertEquals(setOf(loggingKey), verified(alphas))
        // And the settings step is one this link can check, not yet read.
        shows(PreflightChecklist.SETTINGS_NOT_READ)
        assertEquals(0, count(PreflightChecklist.NEEDS_DIRECT_LINK))
        assertEquals(emptyMap<String, String>(), notApplicable(alphas))

        boardRadio.drop()
        compose.waitForIdle()
        assertFalse(board.isConnected.value)
        shows(PreflightChecklist.NEEDS_DIRECT_LINK)
        assertEquals(mapOf(key(settings) to PreflightChecklist.NEEDS_DIRECT_LINK), notApplicable(alphas))
        // The tick the board earned stands while the base station has no word on it.
        assertEquals(setOf(loggingKey), verified(alphas))
        shows("· Waiting for telemetry", substring = true)

        // The base station's word counts now: the rocket reports logging stopped.
        relayRadio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":0,"h":1}""")
        compose.waitForIdle()
        assertEquals(emptySet<String>(), verified(alphas))
        assertEquals(setOf(loggingKey), lapsed(alphas))
        shows("Not logging. Was good", substring = true)
    }

    /**
     * Two boards of Alpha are connected directly.  Each is read for its own
     * list, whichever one has its settings synced, and with one gone nothing
     * else reads its list.
     */
    @Test
    fun ofTwoBoardsInOneRocket_eachIsReadForItsOwnList_whicheverIsSynced() {
        putTheSpareInAlpha()
        val radio = Radio()
        val board = alphaDirect(radio)
        radio.send("""{"st":"READY","fs":16}""")       // not logging
        val spareRadio = Radio()
        val spare = spareDirect(spareRadio)
        val syncer = ActiveRocketSyncer(scope).also { syncers += it }

        showChecklists(listOf(alphas, spares), syncer, board, spare)
        for (synced in listOf(board, spare, board)) {
            syncer.attach(synced, profiles)
            compose.waitForIdle()
            assertEquals(emptySet<String>(), verified(alphas))
            assertEquals(setOf(loggingKey), verified(spares))
        }
        assertEquals(1, count("Not logging"))

        spareRadio.drop()
        radio.send("""{"st":"READY","fs":80}""")
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), verified(alphas))
        radio.send("""{"st":"READY","fs":16}""")
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), lapsed(alphas))
        assertEquals("what the other one says is not of it", setOf(loggingKey), verified(spares))
        assertEquals(1, count("· Not connected"))
    }

    /**
     * One base station hears both boards of Alpha: each is read from its own
     * frames for its own list, the one it follows and the other, and a hand
     * tick is on the one list.
     */
    @Test
    fun aBaseStationThatHearsBothBoardsOfARocket_readsEachForItsOwnList() {
        putTheSpareInAlpha()
        val pin = preflight.addStep(PreflightItem(title = "Remove the pin"), spares)
        val radio = Radio()
        val baseStation = baseStationOnAlpha(radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        radio.send("""{"rid":3,"run":"Spare FC","st":"READY","fs":0,"h":1}""")
        assertEquals(1, baseStation.focusRocketId.value)

        showChecklists(listOf(alphas, spares), null, baseStation)
        assertEquals(setOf(loggingKey), verified(alphas))
        assertEquals(emptySet<String>(), verified(spares))
        assertEquals(1, count("Not logging"))
        compose.onNodeWithText("Remove the pin").performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(setOf(key(pin)), preflight.config(spares)?.checked?.keys)

        radio.send("""{"rid":3,"run":"Spare FC","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), verified(spares))
        radio.send("""{"rid":3,"run":"Spare FC","st":"INFLIGHT","fs":65,"h":1}""")
        compose.waitForIdle()
        assertEquals("followed still", 1, baseStation.focusRocketId.value)
        assertNotNull("its liftoff", preflight.config(spares)?.launchedAtMs)
        assertNull("is not the other one's", preflight.config(alphas)?.launchedAtMs)
    }

    /** A base station goes on holding the last frame of a board gone quiet: past 3 s it is not read. */
    @Test
    fun aBoardABaseStationHearsNoMore_isNotRead() {
        val baseStation = baseStationOnAlpha(Radio(), """{"rid":1,"run":"Alpha FC","st":"READY","fs":0,"h":1}""")
        showChecklist(alphas, null, baseStation)
        shows("Not logging")
        nowMs += 3_001
        compose.mainClock.advanceTimeBy(1_100)
        compose.waitForIdle()
        shows("Waiting for telemetry")
    }

    // ── What a board is yet to be sent ───────────────────────────────────

    /** Of the list's own board, and of that only what the board has: a Beetle is never sent fins or a camera. */
    @Test
    fun whatAListsBoardIsYetToBeSent_inWords() {
        fun words(list: ChecklistId = alphas) =
            owedSettings(list, profiles.boards.value, known.devices.value, profiles.settingsOf(list.rocketId))
        assertNull(words())
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = true, pidKp = 0.4f) }
        assertEquals("Waiting to send: PID gains, Pyro.", words())

        // The next board put in the rocket is owed all of it.
        putTheSpareInAlpha()
        profiles.delivered("boardA", setOf(ConfigGroup.PYRO))
        assertEquals("Waiting to send: PID gains.", words())
        assertEquals("Waiting to send: PID gains, Pyro.", words(spares))
        for (board in listOf("boardA", "boardC")) {
            known.deviceDidReportFlightComputer(board, fcFirmware = "", fcBoard = "M3", ocBoard = null)
        }
        assertNull(words())
        assertEquals("Waiting to send: Pyro.", words(spares))
        profiles.delivered("boardC", setOf(ConfigGroup.PYRO))
        assertNull(words(spares))

        // Out of the rocket, a board says nothing of it, and a rocket's own list is no board's.
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = false) }
        assertEquals(listOf("Waiting to send: Pyro.", "Waiting to send: Pyro."), listOf(words(), words(spares)))
        profiles.unassignBoard("boardC")
        assertNull(words(spares))
        assertEquals("Waiting to send: Pyro.", words())
        assertNull(words(ChecklistId(alpha.id)))
    }

    /** What the rocket would refuse waits for the user, not for a board: so it says why. */
    @Test
    fun whatTheRocketWouldRefuse_saysWhy() {
        fun words() =
            owedSettings(alphas, profiles.boards.value, known.devices.value, profiles.settingsOf(alpha.id))
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = true, pyro1TriggerValue = 200f, pidKp = 0.4f) }
        assertEquals("Waiting to send: PID gains. $PYRO_1_NOT_SENT", words())
        profiles.delivered("boardA", setOf(ConfigGroup.PID))
        assertEquals(PYRO_1_NOT_SENT, words())
        profiles.edit(alpha.id) { it.copy(pyro1TriggerValue = 2f) }
        assertEquals("Waiting to send: Pyro.", words())
    }

    /**
     * A board is called by the end of its hardware ID while it has no name:
     * while it has no record in My Devices, and with one that says neither a
     * name nor what it is.
     */
    @Test
    fun aBoardWithNoName_isCalledByItsHardwareId() {
        val rocket = profiles.addRocket("Charlie").id
        for (board in listOf("aaaa1111", "bbbb2222")) profiles.moveBoard(board, rocket)
        setPyro1(rocket)
        known.deviceDidReportFlightComputer("bbbb2222", fcFirmware = "", fcBoard = null, ocBoard = null)
        val record = known.devices.value.single { it.unitID == "bbbb2222" }
        assertEquals("" to BleDeviceType.UNKNOWN, record.name to record.deviceType)
        assertNull(known.devices.value.firstOrNull { it.unitID == "aaaa1111" })
        assertEquals(
            "Board 1111: waiting to send Pyro. Board 2222: waiting to send Pyro.",
            boardsWaiting(
                boardsIn(rocket, profiles.boards.value), known.devices.value, profiles.settingsOf(rocket),
            ).joinToString(" "),
        )
    }

    /**
     * A rocket's settings can be edited here with nothing connected.  No board
     * has them then, so the settings step's tick comes off, and says of what.
     * It is the one thing that is known without a link: nothing else changes.
     */
    @Test
    fun settingsEditedWithNothingConnected_takeTheTickOff_andNothingElse() {
        val settings = ticked(alphas)
        showChecklist(alphas, null)
        shows("All 2 steps complete")

        setPyro1(alpha.id)
        compose.waitForIdle()
        shows("Waiting to send: Pyro. Was good", substring = true)
        shows("1 of 2 steps done")
        assertEquals(setOf(key(settings)), lapsed(alphas))
        assertEquals(setOf(loggingKey), verified(alphas))
        shows("· Not connected", substring = true)
        assertEquals(emptyMap<String, String>(), notApplicable(alphas))
        assertNull(preflight.config(alphas)?.launchedAtMs)

        // The board has them, as far as the phone knows.  Nobody has seen the
        // step good since: the tick does not come back by that.
        profiles.delivered("boardA", setOf(ConfigGroup.PYRO))
        compose.waitForIdle()
        shows("${PreflightChecklist.NOT_GOOD_WHEN_LAST_SEEN}. Was good", substring = true)
        assertEquals(setOf(key(settings)), lapsed(alphas))
    }

    /** The step says it, too, and goes by the settings: the board is owed the same before and after. */
    @Test
    fun settingsTheRocketWouldRefuse_sayWhy_untilTheyAreChanged() {
        ticked(alphas)
        showChecklist(alphas, null)
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = true, pyro1TriggerValue = 200f) }
        compose.waitForIdle()
        shows("$PYRO_1_NOT_SENT Was good", substring = true)

        profiles.edit(alpha.id) { it.copy(pyro1TriggerValue = 2f) }
        compose.waitForIdle()
        shows("Waiting to send: Pyro. Was good", substring = true)
    }

    /** What My Devices calls a board, and which board it is, is learned at any time: the row goes by it at once. */
    @Test
    fun whatMyDevicesLearnsOfABoard_changesWhatItIsYetToBeSent() {
        putTheSpareInAlpha()
        val settings = ticked(alphas)
        profiles.delivered("boardC", profiles.ownedBy(alpha.id))
        showChecklist(alphas, null)
        profiles.edit(alpha.id) { it.copy(pidKp = 0.4f) }
        profiles.delivered("boardC", setOf(ConfigGroup.PID))
        compose.waitForIdle()
        shows("Alpha FC")
        shows("Waiting to send: PID gains. Was good", substring = true)

        known.deviceDidReportIdentity("boardA", "Booster FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        compose.waitForIdle()
        shows("Booster FC")
        assertEquals(0, count("Alpha FC"))
        // It is a Beetle, which has no fins to steer.
        known.deviceDidReportFlightComputer("boardA", fcFirmware = "", fcBoard = "M3", ocBoard = null)
        compose.waitForIdle()
        assertEquals(0, count("Waiting to send"))
        assertEquals(setOf(key(settings)), lapsed(alphas))
    }

    /** Settings ride no LoRa, but this is no matter of the link: the phone knows it. */
    @Test
    fun throughABaseStation_settingsNoBoardHasTakeTheTickOff() {
        val settings = ticked(alphas)
        val baseStation = baseStationOnAlpha(Radio(), """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        showChecklist(alphas, null, baseStation)
        shows("· ${PreflightChecklist.NEEDS_DIRECT_LINK}", substring = true)

        setPyro1(alpha.id)
        compose.waitForIdle()
        shows("Waiting to send: Pyro. Was good", substring = true)
        assertEquals(setOf(key(settings)), lapsed(alphas))
        assertEquals(setOf(loggingKey), verified(alphas))
    }

    /** The rocket's other board is owed some of its settings: that takes the tick off its own list, not off this one's. */
    @Test
    fun aSecondBoardThatIsOwedSettings_losesItsOwnTick() {
        putTheSpareInAlpha()
        val settings = ticked(alphas)
        preflight.assign(settings.id, spares)
        preflight.record(PreflightObservation(verified = listOf(logging.id, settings.id)), spares)
        val radio = Radio()
        val board = alphaDirect(radio)
        val syncer = syncerOn(board, radio)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        // All but one of what was read from the other.
        profiles.delivered("boardC", profiles.ownedBy(alpha.id) - ConfigGroup.PYRO)

        showChecklists(listOf(alphas, spares), syncer, board)
        assertEquals(1, count("Waiting to send: Pyro. Was good"))
        assertEquals(setOf(key(settings)), lapsed(spares))
        assertEquals(emptySet<String>(), lapsed(alphas))
        assertEquals(setOf(loggingKey, key(settings)), verified(alphas))
    }

    /** Bravo's board is connected, and the syncer is on Alpha's: what Bravo's is owed is known all the same. */
    @Test
    fun aConnectedBoardThatIsNotSynced_keepsTheTickOffForWhatItIsOwed() {
        val settings = ticked(bravos)
        val alphaRadio = Radio()
        val alphaBoard = alphaDirect(alphaRadio)
        val syncer = syncerOn(alphaBoard, alphaRadio)
        val bravoBoard = bravoDirect()

        showChecklist(bravos, syncer, alphaBoard, bravoBoard)
        shows("· $ALPHA_IS_SYNCED", substring = true)
        setPyro1(bravo.id)
        compose.waitForIdle()
        shows("Waiting to send: Pyro. Was good", substring = true)
        assertEquals(setOf(key(settings)), lapsed(bravos))
    }

    /** The board is sent the edit; once its flight computer reports it as its own the tick is back. */
    @Test
    fun theTickComesBack_onceTheBoardHasTheSettings() {
        val settings = ticked(alphas)
        val radio = Radio()
        val board = alphaDirect(radio)
        val syncer = syncerOn(board, radio)
        showChecklist(alphas, syncer, board)
        shows("All 2 steps complete")

        setPyro1(alpha.id)
        compose.waitForIdle()
        val state = syncer.syncState.value
        assertEquals("$state", setOf(ConfigGroup.PYRO), profiles.owedTo("boardA"))
        shows(checkNotNull(state.text).removeSuffix(".") + ". Was good", substring = true)
        assertEquals(setOf(key(settings)), lapsed(alphas))

        // The flight computer has had the time to take them, and says that it did.
        repeat(40) {
            if (board.settingsLink.value.run { taken < writes }) {
                nowMs += 1_000
                radio.send("""{"st":"READY","fs":80}""")
            }
        }
        radio.send(pyroReport(ch1 = true))
        compose.waitForIdle()
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        assertEquals(setOf(loggingKey, key(settings)), verified(alphas))
        shows("All 2 steps complete")
    }

    /** A flown list stands as it was at liftoff, whatever is edited for the next flight. */
    @Test
    fun aFlownList_isNotChangedByAnEdit() {
        val settings = ticked(alphas)
        preflight.record(PreflightObservation(launched = true), alphas)
        showChecklist(alphas, null)
        setPyro1(alpha.id)
        compose.waitForIdle()
        shows("All 2 steps complete")
        assertEquals(0, count("Waiting to send"))
        assertEquals(setOf(loggingKey, key(settings)), verified(alphas))
        assertEquals(emptySet<String>(), lapsed(alphas))

        // Reset, the next flight's list waits for it.
        preflight.resetRun(alphas)
        compose.waitForIdle()
        shows("Waiting to send: Pyro.")
        shows("0 of 2 steps done")
    }

    /** The dashboard's line goes by it, too, and takes the tick off with no checklist open. */
    @Test
    fun theDashboardLine_countsWhatABoardIsYetToBeSent() {
        val settings = ticked(alphas)
        val baseStation = baseStationOnAlpha(Radio(), """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        compose.setContent {
            ChecklistOfBoard(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = {},
            )
        }
        compose.waitForIdle()
        compose.onNodeWithText("Checklist complete", substring = true).assertIsDisplayed()
        setPyro1(alpha.id)
        compose.waitForIdle()
        compose.onNodeWithText("Checklist 1/2", substring = true).assertIsDisplayed()
        assertEquals(setOf(key(settings)), lapsed(alphas))
    }

    /** A base station has no line until it hears the board it follows: before, it names no rocket. */
    @Test
    fun theDashboardLineUnderABaseStation_isThereOnceItHearsTheBoardItFollows() {
        val radio = Radio()
        val baseStation = connect(radio, BleDeviceType.BASE_STATION)
        radio.send("""{"type":"config_identity","uid":"base0001","un":"Base","nid":7,"rid":0,"dt":"B"}""")
        profiles.setActive(bravo.id)
        var opened = 0
        compose.setContent {
            ChecklistOfBoard(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = { opened++ },
            )
        }
        compose.waitForIdle()
        assertNull(baseStation.focusRocketId.value)
        assertEquals("it follows nobody", 0, count("Checklist"))
        baseStation.setFocusRocket(1)
        compose.waitForIdle()
        assertEquals("it has not heard that one yet", 0, count("Checklist"))

        radio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        compose.onNodeWithText("Checklist complete", substring = true).performClick()
        assertEquals(1, opened)
        assertEquals("Alpha's, not the active rocket's", setOf(loggingKey), verified(alphas))
        assertEquals(emptySet<String>(), verified(bravos))
    }

    // ── A board ID two boards share ──────────────────────────────────────

    /**
     * Two boards set to one board ID reach a base station as one, and it says
     * so on the frame.  That frame may be either board's: it ticks neither
     * rocket's list, until one comes without the flag.
     */
    @Test
    fun aBaseStationToldItsBoardIdIsShared_ticksNothing() {
        val radio = Radio()
        val baseStation = baseStationOnAlpha(
            radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1,"dup":1}""",
        )

        showChecklist(alphas, null, baseStation)
        assertEquals(emptySet<String>(), verified(alphas))
        shows("0 of 1 steps done")
        shows("Not connected")
        // And the screen says why, beside a base station that is connected.
        shows(PreflightChecklist.pausedSharedNumber(1))

        radio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), verified(alphas))
        shows("All 1 steps complete")
        compose.onNodeWithText(PreflightChecklist.pausedSharedNumber(1)).assertDoesNotExist()
    }

    /**
     * While the ID looks shared the dashboard's line stays, on what the
     * run holds, and still opens the rocket's checklist: the hand ticks are
     * there, and the reason the auto steps are paused.  Nothing is read: a
     * frame that says the held step is not good takes nothing off.
     */
    @Test
    fun aBaseStationToldItsBoardIdIsShared_keepsTheDashboardLine() {
        val pin = preflight.addStep(PreflightItem(title = "Remove the pin"), alphas)
        preflight.record(PreflightObservation(verified = listOf(logging.id)), alphas)
        val radio = Radio()
        val baseStation = baseStationOnAlpha(
            radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":0,"h":1,"dup":1}""",
        )
        val links = PreflightLinks(listOf(baseStation), known)
        // The line with the checklist it opens under it, to watch both.
        var opened by mutableStateOf<ChecklistId?>(null)
        compose.setContent {
            Column {
                ChecklistOfBoard(
                    session = baseStation, links = links, preflight = preflight, profiles = profiles,
                    syncer = null, fleetScope = scope, onOpen = { opened = it },
                )
                opened?.let { list ->
                    PreflightChecklistScreen(
                        list = list, links = links, preflight = preflight, profiles = profiles,
                        syncer = null, fleetScope = scope, onBack = {},
                    )
                }
            }
        }
        compose.waitForIdle()
        compose.onNodeWithText("Checklist 1/2", substring = true).assertIsDisplayed().performClick()
        compose.waitForIdle()
        assertEquals(alphas, opened)
        shows(PreflightChecklist.pausedSharedNumber(1))
        assertEquals(setOf(loggingKey), verified(alphas))
        assertEquals(emptySet<String>(), lapsed(alphas))

        compose.onNodeWithText("Remove the pin").performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(setOf(key(pin)), preflight.config(alphas)?.checked?.keys)
        compose.onNodeWithText("Checklist complete", substring = true).assertIsDisplayed()

        // The flag gone, the frame is the rocket's word again: not logging.
        radio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":0,"h":1}""")
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), lapsed(alphas))
        compose.onNodeWithText(PreflightChecklist.pausedSharedNumber(1)).assertDoesNotExist()
    }

    /**
     * The usual way a person's own board ID gets flagged: two of their boards
     * on it, both switched on, taking turns naming it.  The slot holds one
     * steady sentence whichever name came last, and no rocket's line.
     */
    @Test
    fun aSharedBoardIdTwoOfYourBoardsAreOn_holdsOneSentenceInTheDashboardSlot() {
        known.deviceDidReportIdentity("boardB", "Bravo FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        val radio = Radio()
        val baseStation = baseStationOnAlpha(
            radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1,"dup":1}""",
        )
        compose.setContent {
            ChecklistOfBoard(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = {},
            )
        }
        for (name in listOf("Alpha FC", "Bravo FC", "Alpha FC")) {
            radio.send("""{"rid":1,"run":"$name","st":"READY","fs":64,"h":1,"dup":1}""")
            compose.waitForIdle()
            compose.onNodeWithText(PreflightChecklist.sharedNumberNoLine(1)).assertIsDisplayed()
            assertEquals(name, 0, count("Checklist"))
        }
        assertEquals(emptySet<String>(), verified(alphas))
        assertEquals(emptySet<String>(), verified(bravos))
    }

    /** And each of the two rockets' checklists says why, whichever name came last. */
    @Test
    fun aSharedBoardIdTwoOfYourBoardsAreOn_saysWhyInBothChecklists() {
        known.deviceDidReportIdentity("boardB", "Bravo FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        val radio = Radio()
        val baseStation = baseStationOnAlpha(
            radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1,"dup":1}""",
        )
        val links = PreflightLinks(listOf(baseStation), known)
        compose.setContent {
            Column {
                for (list in listOf(alphas, bravos)) {
                    Column(Modifier.weight(1f)) {
                        PreflightChecklistScreen(
                            list = list, links = links, preflight = preflight,
                            profiles = profiles, syncer = null, fleetScope = scope, onBack = {},
                        )
                    }
                }
            }
        }
        for (name in listOf("Alpha FC", "Bravo FC", "Alpha FC")) {
            radio.send("""{"rid":1,"run":"$name","st":"READY","fs":64,"h":1,"dup":1}""")
            compose.waitForIdle()
            assertEquals(name, 2, count(PreflightChecklist.pausedSharedNumber(1)))
        }
        assertEquals(emptySet<String>(), verified(alphas))
        assertEquals(emptySet<String>(), verified(bravos))
    }

    /**
     * Two of the person's boards on one board ID and a relayed name that
     * picks neither: there is no rocket to show a line for, so the slot says
     * why, while the base station is connected.  With a name that picks, the
     * line is that rocket's.
     */
    @Test
    fun twoBoardsABaseStationCannotTellApart_sayWhyInTheDashboardSlot() {
        known.deviceDidReportIdentity("boardB", "Bravo FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        val radio = Radio()
        // No name relayed yet: a new connection's first frames may have none.
        val baseStation = baseStationOnAlpha(radio, """{"rid":1,"st":"READY","fs":64,"h":1}""")
        compose.setContent {
            ChecklistOfBoard(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = {},
            )
        }
        compose.waitForIdle()
        compose.onNodeWithText(PreflightChecklist.nameNotHeard(1)).assertIsDisplayed()
        assertEquals(0, count("Checklist"))

        radio.send("""{"rid":1,"run":"TinkerRocket","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        compose.onNodeWithText(PreflightChecklist.pausedTwoBoards(1)).assertIsDisplayed()
        assertEquals(0, count("Checklist"))
        assertEquals(emptySet<String>(), verified(alphas))
        assertEquals(emptySet<String>(), verified(bravos))

        radio.send("""{"rid":1,"run":"Bravo FC","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        compose.onNodeWithText("Checklist complete", substring = true).assertIsDisplayed()
        compose.onNodeWithText(PreflightChecklist.pausedTwoBoards(1)).assertDoesNotExist()
        assertEquals(setOf(loggingKey), verified(bravos))
        assertEquals(emptySet<String>(), verified(alphas))
    }

    /** A base station that is gone explains nothing: the sentence goes with the link. */
    @Test
    fun twoBoardsABaseStationCannotTellApart_sayNothingOnceItsLinkDrops() {
        known.deviceDidReportIdentity("boardB", "Bravo FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        val radio = Radio()
        val baseStation = baseStationOnAlpha(
            radio, """{"rid":1,"run":"TinkerRocket","st":"READY","fs":64,"h":1}""",
        )
        compose.setContent {
            ChecklistOfBoard(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = {},
            )
        }
        compose.waitForIdle()
        compose.onNodeWithText(PreflightChecklist.pausedTwoBoards(1)).assertIsDisplayed()
        radio.drop()
        compose.waitForIdle()
        assertFalse(baseStation.isConnected.value)
        compose.onNodeWithText(PreflightChecklist.pausedTwoBoards(1)).assertDoesNotExist()
    }

    /**
     * The sentence is for a checklist line that is missing.  Two such boards
     * in rockets with no checklist miss none: the slot stays empty, as it
     * does under a link that names a rocket with no steps.
     */
    @Test
    fun twoBoardsABaseStationCannotTellApart_sayNothingWithNoChecklistBetweenThem() {
        val charlie = profiles.addRocket("Charlie")
        val delta = profiles.addRocket("Delta")
        profiles.moveBoard("boardC", charlie.id)
        profiles.moveBoard("boardD", delta.id)
        known.deviceDidReportIdentity("boardC", "TinkerRocket", BleDeviceType.ROCKET, 7, 3, pusher = null)
        known.deviceDidReportIdentity("boardD", "TinkerRocket", BleDeviceType.ROCKET, 7, 3, pusher = null)
        val radio = Radio()
        val baseStation = connect(radio, BleDeviceType.BASE_STATION)
        radio.send("""{"type":"config_identity","uid":"base0001","un":"Base","nid":7,"rid":0,"dt":"B"}""")
        radio.send("""{"rid":3,"run":"TinkerRocket","st":"READY","fs":64,"h":1}""")
        assertEquals(3, baseStation.focusRocketId.value)
        compose.setContent {
            ChecklistOfBoard(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = {},
            )
        }
        compose.waitForIdle()
        compose.onNodeWithText(PreflightChecklist.pausedTwoBoards(3)).assertDoesNotExist()
        assertEquals(0, count("Checklist"))

        preflight.assign(logging.id, ChecklistId(delta.id, "boardD"))
        compose.waitForIdle()
        compose.onNodeWithText(PreflightChecklist.pausedTwoBoards(3)).assertIsDisplayed()
    }

    /**
     * Why a base station is not read is about the boards on the ID it follows
     * and the rockets they are in.  Both change on the phone, with no new
     * frame: the sentence on the checklist comes and goes with them.
     */
    @Test
    fun theReasonOnTheChecklist_goesWithTheBoardsOnTheId() {
        val radio = Radio()
        val baseStation = connect(radio, BleDeviceType.BASE_STATION)
        radio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1,"dup":1}""")
        showChecklist(alphas, null, baseStation)
        fun says(times: Int, why: String) {
            compose.waitForIdle()
            assertEquals(why, times, count(PreflightChecklist.pausedSharedNumber(1)))
        }
        says(0, "its network is not read yet")
        radio.send("""{"type":"config_identity","uid":"base0001","un":"Base","nid":7,"rid":0,"dt":"B"}""")
        says(1, "it is read")
        profiles.unassignBoard("boardA")
        says(0, "the board is in no rocket")
        profiles.moveBoard("boardA", alpha.id)
        says(1, "it is back in Alpha")
        known.deviceDidReportIdentity("boardA", "Alpha FC", BleDeviceType.ROCKET, 7, 5, pusher = null)
        says(0, "it has another ID")
        known.deviceDidReportIdentity("boardA", "Alpha FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        says(1, "it has the old one again")
        baseStation.setFocusRocket(2)
        says(1, "it follows another board, and hears this ID still")
        assertEquals(emptySet<String>(), verified(alphas))
    }

    /** And with the name that is relayed: none at first, then one that no board has. */
    @Test
    fun theReasonOnTheChecklist_goesWithTheRelayedName() {
        known.deviceDidReportIdentity("boardB", "Bravo FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        val radio = Radio()
        val baseStation = baseStationOnAlpha(radio, """{"rid":1,"st":"READY","fs":64,"h":1}""")
        showChecklist(alphas, null, baseStation)
        shows(PreflightChecklist.nameNotHeard(1))
        radio.send("""{"rid":1,"run":"TinkerRocket","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        shows(PreflightChecklist.pausedTwoBoards(1))
        assertEquals(0, count(PreflightChecklist.nameNotHeard(1)))
        baseStation.setFocusRocket(2)
        compose.waitForIdle()
        assertEquals("followed or not", 1, count(PreflightChecklist.pausedTwoBoards(1)))

        radio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        assertEquals(0, count(PreflightChecklist.pausedTwoBoards(1)))
        assertEquals(setOf(loggingKey), verified(alphas))
    }

    /** The sentence in the dashboard's slot, too: of three boards on the ID only Alpha's misses a line. */
    @Test
    fun theSentenceInTheDashboardSlot_goesWithTheBoardsOnTheId() {
        for (board in listOf("boardA", "boardC", "boardD")) {
            known.deviceDidReportIdentity(board, "TinkerRocket", BleDeviceType.ROCKET, 7, 1, pusher = null)
        }
        val radio = Radio()
        val baseStation = connect(radio, BleDeviceType.BASE_STATION)
        radio.send("""{"rid":1,"run":"TinkerRocket","st":"READY","fs":64,"h":1}""")
        compose.setContent {
            ChecklistOfBoard(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = {},
            )
        }
        fun says(times: Int, why: String) {
            compose.waitForIdle()
            assertEquals(why, times, count(PreflightChecklist.pausedTwoBoards(1)))
            assertEquals(why, 0, count("Checklist"))
        }
        says(0, "its network is not read yet")
        radio.send("""{"type":"config_identity","uid":"base0001","un":"Base","nid":7,"rid":0,"dt":"B"}""")
        says(1, "it is read")
        profiles.unassignBoard("boardA")
        says(0, "none of the three is in a rocket")
        profiles.moveBoard("boardA", alpha.id)
        says(1, "one is back in Alpha")
        known.deviceDidReportIdentity("boardA", "TinkerRocket", BleDeviceType.ROCKET, 7, 5, pusher = null)
        says(0, "that one has another ID")
        known.deviceDidReportIdentity("boardA", "TinkerRocket", BleDeviceType.ROCKET, 7, 1, pusher = null)
        says(1, "it has the old one again")
        baseStation.setFocusRocket(9)
        says(0, "the base station follows another board")
    }

    // ── A frame cut short, through an older base station ─────────────────

    /**
     * A base station on firmware from before 2026-12-17 marks every relayed
     * frame of a rocket with a fix as cut short ("tr":1), with every vital key
     * in it.  Its rocket's list still ticks, un-ticks and freezes.
     */
    @Test
    fun anOlderBaseStationsFrames_stillRunTheList() {
        val fix = preflight.addStep(PreflightItem.auto(PreflightItemKind.GNSS_FIX), alphas)
        fun frame(state: String, fs: Int) =
            """{"rid":1,"run":"Alpha FC","st":"$state","fs":$fs,"nsat":9,"lat":38.0,"lon":-77.0,"h":1,"tr":1}"""
        val radio = Radio()
        val baseStation = baseStationOnAlpha(radio, frame("READY", fs = 64))
        assertTrue(baseStation.telemetry.value.tier1Trimmed)

        showChecklist(alphas, null, baseStation)
        assertEquals(setOf(loggingKey, key(fix)), verified(alphas))
        shows("All 2 steps complete")

        // Not logging, said with the flags key in the frame: the tick comes off.
        radio.send(frame("READY", fs = 0))
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), lapsed(alphas))
        assertEquals(setOf(key(fix)), verified(alphas))
        assertNull(preflight.config(alphas)?.launchedAtMs)

        // INFLIGHT is a liftoff.
        radio.send(frame("INFLIGHT", fs = 1))
        compose.waitForIdle()
        assertNotNull(preflight.config(alphas)?.launchedAtMs)
        shows("The list stands as it was at liftoff", substring = true)
    }

    // ── The rocket's pyro settings ───────────────────────────────────────

    /**
     * Nobody has set Alpha's pyro channels, and no board brought any: its pyro
     * steps wait, whatever another rocket has, on either link.  The first edit
     * of a channel sets them.
     */
    @Test
    fun thePyroSteps_waitForARocketWhosePyroSettingsAreNotSet() {
        val steps = listOf(PreflightItemKind.PYRO_CONTINUITY)
            .map { preflight.addStep(PreflightItem.auto(it), alphas) }
        setPyro1(bravo.id)
        val baseStation = baseStationOnAlpha(Radio(), """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        val radio = Radio()
        val board = alphaDirect(radio)
        fun waits(link: String, why: String = PreflightChecklist.PYRO_NOT_KNOWN) {
            compose.waitForIdle()
            assertEquals(link, steps.size, count(why))
            shows("1 of 2 steps done")
            assertEquals(link, emptyMap<String, String>(), notApplicable(alphas))
        }
        showChecklist(alphas, null, baseStation, board)
        waits("its own board")
        // The out computer's copy says nothing of what the flight computer has.
        // Once that has said that it has none, only the person can set them.
        val off = """{"type":"config_pyro","p1e":false,"p2e":false,"p3e":false,"p4e":false,"""
        radio.send(off + """"src":"oc"}""")
        waits("the out computer's copy")
        radio.send(off + """"src":"fc","fnv":false}""")
        waits("a board with none stored", PreflightChecklist.PYRO_NOT_SET)
        radio.drop()
        waits("the base station")

        // Set now, and all off.
        setPyro1(alpha.id)
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = false) }
        compose.waitForIdle()
        assertEquals(steps.associate { key(it) to "No pyro channels enabled" }, notApplicable(alphas))
        assertEquals(0, count(PreflightChecklist.PYRO_NOT_KNOWN))
        shows("All 2 steps complete")
    }

    /**
     * The board is yet to be sent the first edit, so the second one changes
     * the rocket's settings and nothing else.  The steps go by it at once.
     */
    @Test
    fun thePyroSteps_goByTheLastEdit() {
        val cont = preflight.addStep(PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY), alphas)
        val board = alphaDirect()
        showChecklist(alphas, null, board)
        setPyro1(alpha.id)
        compose.waitForIdle()
        shows("Ch 1 not tested")
        assertEquals(emptyMap<String, String>(), notApplicable(alphas))

        val boards = profiles.boards.value
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = false) }
        compose.waitForIdle()
        assertEquals(boards, profiles.boards.value)
        assertEquals(0, count("Ch 1 not tested"))
        assertEquals(mapOf(key(cont) to "No pyro channels enabled"), notApplicable(alphas))
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = true) }
        compose.waitForIdle()
        shows("Ch 1 not tested")
        assertEquals(emptyMap<String, String>(), notApplicable(alphas))
    }

    // ── The followed board's features ────────────────────────────────────

    /**
     * Through a base station the camera port is the followed board's, as My
     * Devices last heard it over Bluetooth.  A Beetle has none: the step
     * stands aside, where the rocket's settings (RunCam by default) would
     * have it wait on "Not recording".
     */
    @Test
    fun throughABaseStation_aBeetlesCameraStepDoesNotApply() {
        val camera = preflight.addStep(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING), alphas)
        known.deviceDidReportFlightComputer("boardA", fcFirmware = "", fcBoard = "M2", ocBoard = "M2")
        val baseStation = baseStationOnAlpha(Radio(), """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")

        showChecklist(alphas, null, baseStation)
        shows("No camera on this board")
        assertEquals(0, count("Not recording"))
        assertEquals(mapOf(key(camera) to "No camera on this board"), notApplicable(alphas))
        shows("All 2 steps complete")
    }

    /** A Mantis has a camera port: the step is the rocket's to answer. */
    @Test
    fun throughABaseStation_aMantisCameraStepIsTheRocketsToAnswer() {
        // The store edition shows no camera for any board (AppEdition.kt).
        assumeTrue(currentEdition == AppEdition.DEV)
        preflight.addStep(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING), alphas)
        known.deviceDidReportFlightComputer("boardA", fcFirmware = "", fcBoard = "V10", ocBoard = "V10")
        val baseStation = baseStationOnAlpha(Radio(), """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")

        showChecklist(alphas, null, baseStation)
        shows("Not recording")
        assertEquals(0, count("No camera on this board"))
        assertEquals(emptyMap<String, String>(), notApplicable(alphas))
        shows("1 of 2 steps done")
    }

    /** On its own link the board says what it is, whatever My Devices has of it. */
    @Test
    fun onItsOwnLink_theBoardSaysWhetherItHasACamera() {
        // The store edition shows no camera for any board (AppEdition.kt).
        assumeTrue(currentEdition == AppEdition.DEV)
        val camera = preflight.addStep(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING), alphas)
        val radio = Radio()
        val board = alphaDirect(radio)
        fun says(revision: String) = radio.send("""{"type":"fc_identity","fc_board":"$revision"}""")

        known.deviceDidReportFlightComputer("boardA", fcFirmware = "", fcBoard = "M2", ocBoard = "M2")
        says("V10")
        showChecklist(alphas, null, board)
        shows("Not recording")
        assertEquals(emptyMap<String, String>(), notApplicable(alphas))

        known.deviceDidReportFlightComputer("boardA", fcFirmware = "", fcBoard = "V10", ocBoard = "V10")
        says("M2")
        compose.waitForIdle()
        shows("No camera on this board")
        assertEquals(mapOf(key(camera) to "No camera on this board"), notApplicable(alphas))
    }

    /**
     * What the flight computer says of its flight stabilization is held against the
     * rocket's once the rocket has that setting: before, what stands there is
     * a default that nobody chose.  And not on a Beetle, which has no fins.
     */
    @Test
    fun theBoardsFlightStabilization_isHeldAgainstTheRockets_onceItIsSet() {
        // The store edition has no flight stabilization on any board (AppEdition.kt).
        assumeTrue(currentEdition == AppEdition.DEV)
        preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), alphas)
        val radio = Radio()
        val board = alphaDirect(radio)
        radio.send(FakeFirmware.DEFAULT_CONFIG_JSON)
        radio.send(
            """{"type":"config_guid","gng":3,"gma":20,"gaf":0.5,"gmf":15,"gms":30,"gcd":0,"gtm":0,"gte":0,"gtn":0,""" +
                """"gta":600,"gkp":0.1,"gkd":0.5,"glw":0,"gen":true}""",
        )
        showChecklist(alphas, ActiveRocketSyncer(scope), board)
        shows(READING)

        profiles.edit(alpha.id, own = setOf(ConfigGroup.FLIGHT_STABILIZATION)) { it }   // set, and it is off
        compose.waitForIdle()
        val differs = "Flight stabilization is ON on this board, OFF in the rocket's settings"
        shows(differs)
        radio.send("""{"type":"fc_identity","fc_board":"M3"}""")
        compose.waitForIdle()
        assertEquals(0, count(differs))
    }

    // ── The checklists of all the boards on the dashboard ────────────────

    /** The rows, the line of the rocket on screen, and what a tap on that opened. */
    private fun showRows(): List<Pair<ChecklistId, String>> {
        val opened = mutableListOf<Pair<ChecklistId, String>>()
        compose.setContent {
            val devices by fleet.devices.collectAsState()
            val active by fleet.activeDeviceId.collectAsState()
            val checklists = DashboardChecklists(
                rememberPreflightLinks(fleet), preflight, profiles, syncer = null, fleetScope = scope,
                onOpen = { list, deviceId -> opened += list to deviceId },
            )
            FleetDashboardContent(
                fleet = fleet, rockets = profiles, activeDevice = devices.getValue(checkNotNull(active)),
                phoneLocation = null, checklists = checklists,
                deviceContent = { device, _ -> checklists.Line(BoardLink(device)) },
            )
        }
        compose.waitForIdle()
        return opened
    }

    /** The row of the rocket or board that [name] is in. */
    private fun tapRow(name: String) {
        compose.onNode(hasContentDescription(name, substring = true) and hasClickAction()).performClick()
        compose.waitForIdle()
    }

    /**
     * Both lists are ticked while the cards are one rocket's: the other board
     * can pass a check meanwhile.  The line is that of the rocket on screen,
     * and a tap on the other row brings that one's.
     */
    @Test
    fun allTheBoardsABaseStationHears_areTicked_andTheLineIsThatOfTheOneOnScreen() {
        putTheSpareInAlpha()
        preflight.addStep(PreflightItem(title = "Remove the pin"), spares)
        val radio = Radio()
        baseStationOnAlpha(
            radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""",
            onTheFleet("bs:01", radio, BleDeviceType.BASE_STATION),
        )
        radio.send("""{"rid":3,"run":"Spare FC","st":"READY","fs":64,"h":1}""")
        val opened = showRows()

        assertEquals(1, count("Checklist"))
        assertEquals(listOf(setOf(loggingKey), setOf(loggingKey)), listOf(verified(alphas), verified(spares)))
        compose.onNodeWithText("Checklist complete", substring = true).performClick()
        tapRow("Spare FC")
        assertEquals(1, count("Checklist"))
        compose.onNodeWithText("Checklist 1/2", substring = true).performClick()
        assertEquals(listOf(alphas to "bs:01", spares to "bs:01"), opened)
    }

    /**
     * One board's list is open in the dashboard's place, through the launch:
     * the other board's run goes on, on the pad and to its liftoff.
     */
    @Test
    fun whileOneListIsOpen_theOtherBoardsRunGoesOn() {
        putTheSpareInAlpha()
        val radio = Radio()
        val baseStation = baseStationOnAlpha(radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        radio.send("""{"rid":3,"run":"Spare FC","st":"READY","fs":64,"h":1}""")
        compose.setContent {
            DashboardChecklistScreen(
                alphas, PreflightLinks(listOf(baseStation), known), preflight, profiles, syncer = null,
                fleetScope = scope, onBack = {},
            )
        }
        compose.waitForIdle()
        assertEquals("only one list is on the screen", 1, count("All 1 steps complete"))
        assertEquals(listOf(setOf(loggingKey), setOf(loggingKey)), listOf(verified(alphas), verified(spares)))

        radio.send("""{"rid":3,"run":"Spare FC","st":"READY","fs":0,"h":1}""")
        compose.waitForIdle()
        assertEquals(listOf(emptySet<String>(), setOf(loggingKey)), listOf(lapsed(alphas), lapsed(spares)))
        radio.send("""{"rid":3,"run":"Spare FC","st":"INFLIGHT","fs":65,"h":1}""")
        compose.waitForIdle()
        assertNotNull(preflight.config(spares)?.launchedAtMs)
        assertNull(preflight.config(alphas)?.launchedAtMs)
        assertEquals("a board that is not heard", emptySet<String>(), verified(bravos))
    }

    /**
     * Given another board ID, a board stays on the base station's list under
     * the old one too: two rows, and one line.
     */
    @Test
    fun aBoardUnderItsOldBoardIdToo_hasOneLine() {
        known.deviceDidReportIdentity("aaaa1111", "Alpha FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        profiles.unassignBoard("boardA")
        profiles.moveBoard("aaaa1111", alpha.id)
        val list = ChecklistId(alpha.id, "aaaa1111")
        preflight.assign(logging.id, list)
        val radio = Radio()
        baseStationOnAlpha(
            radio, """{"rid":1,"rui":"aaaa1111","run":"Alpha FC","st":"READY","fs":64,"h":1}""",
            onTheFleet("bs:01", radio, BleDeviceType.BASE_STATION),
        )
        radio.send("""{"rid":4,"rui":"aaaa1111","run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        showRows()
        val rows = compose.onAllNodes(hasContentDescription("Alpha, Alpha FC", substring = true) and hasClickAction())
        assertEquals(2, rows.fetchSemanticsNodes().size)
        assertEquals(1, count("Checklist complete"))
        assertEquals(setOf(loggingKey), verified(list))
    }

    /** The rocket's second board has no steps yet: it says so there, where the list is started. */
    @Test
    fun aSecondBoardWithNoSteps_saysSo() {
        putTheSpareInAlpha()
        preflight.unassign(logging.id, spares)
        val radio = Radio()
        baseStationOnAlpha(
            radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""",
            onTheFleet("bs:01", radio, BleDeviceType.BASE_STATION),
        )
        radio.send("""{"rid":3,"run":"Spare FC","st":"READY","fs":64,"h":1}""")
        val opened = showRows()
        tapRow("Spare FC")
        compose.onNodeWithText("Checklist: no steps yet", substring = true).performClick()
        assertEquals(listOf(spares to "bs:01"), opened)
    }

    /** The rocket on screen is in none, and the base station does not follow the one that has a list. */
    @Test
    fun aBoardThatIsNotFollowed_isTickedToo() {
        profiles.unassignBoard("boardA")
        val radio = Radio()
        baseStationOnAlpha(
            radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""",
            onTheFleet("bs:01", radio, BleDeviceType.BASE_STATION),
        )
        radio.send("""{"rid":2,"run":"Bravo FC","st":"READY","fs":64,"h":1}""")
        val opened = showRows()
        assertEquals(0, count("Checklist"))
        assertEquals(setOf(loggingKey), verified(bravos))
        tapRow("Bravo FC")
        compose.onNodeWithText("Checklist complete", substring = true).performClick()
        assertEquals(listOf(bravos to "bs:01"), opened)
    }

    private companion object {
        const val READING = "Reading this board's settings..."

        /** What the syncer says of another board connected directly while it follows Alpha's. */
        const val ALPHA_IS_SYNCED =
            "Not synced while Alpha FC is. Tap this board's rocket on the dashboard to sync it."
    }
}
