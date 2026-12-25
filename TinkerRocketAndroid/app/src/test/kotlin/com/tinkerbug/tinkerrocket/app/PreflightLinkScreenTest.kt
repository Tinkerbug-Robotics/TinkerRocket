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
    private val logging = preflight.addStep(PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE), alpha.id)

    init {
        profiles.moveBoard("boardA", alpha.id)
        profiles.setActive(alpha.id)
        profiles.moveBoard("boardB", bravo.id)
        preflight.assign(logging.id, bravo.id)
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

    /** A second board flies in Alpha. */
    private fun putTheSpareInAlpha() {
        profiles.moveBoard("boardC", alpha.id)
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

    /** The settings step on [rocket]'s list, already ticked, as is the logging one. */
    private fun ticked(rocket: UUID): PreflightItem {
        val settings = preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), rocket)
        preflight.record(PreflightObservation(verified = listOf(logging.id, settings.id)), rocket)
        return settings
    }

    private fun showChecklist(rocket: UUID, syncer: ActiveRocketSyncer?, vararg links: DeviceSession) {
        compose.setContent {
            PreflightChecklistScreen(
                rocketId = rocket,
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

    /** A line of the checklist, which may be below the fold. */
    private fun shows(text: String, substring: Boolean = false) {
        compose.onNodeWithText(text, substring = substring).performScrollTo().assertIsDisplayed()
    }

    private fun count(text: String) =
        compose.onAllNodesWithText(text, substring = true).fetchSemanticsNodes().size

    private fun key(item: PreflightItem) = item.id.toString().uppercase()

    private fun verified(rocket: UUID): Set<String> =
        preflight.configs.value[rocket]?.verified?.keys.orEmpty()

    private fun lapsed(rocket: UUID): Set<String> =
        preflight.configs.value[rocket]?.lapsed?.keys.orEmpty()

    private fun notApplicable(rocket: UUID): Map<String, String> =
        preflight.configs.value[rocket]?.notApplicable.orEmpty()

    private val loggingKey = logging.id.toString().uppercase()

    @Test
    fun theDashboardLine_ticksItsOwnLinksRocket_notTheActiveOne() {
        val session = bravoDirect()
        compose.setContent {
            PreflightAdvisoryLine(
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
        compose.onNodeWithText("Preflight complete", substring = true).assertIsDisplayed()
        assertEquals(setOf(loggingKey), verified(bravo.id))
        assertEquals(emptySet<String>(), verified(alpha.id))
    }

    @Test
    fun aRocketsChecklist_isNotTickedByAnotherRocketsBoard() {
        val session = bravoDirect()
        compose.setContent {
            PreflightChecklistScreen(
                rocketId = alpha.id,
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
        assertEquals(emptySet<String>(), verified(alpha.id))
        assertEquals(emptySet<String>(), verified(bravo.id))
    }

    /**
     * The Virtual Rocket's flights look like any relayed rocket's, and its
     * numbers can match a real board's: it ticks nothing and shows no line.
     */
    @Test
    fun theVirtualRocket_ticksNothing() {
        val session = bravoDirect()
        compose.setContent {
            PreflightAdvisoryLine(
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
        assertEquals(0, compose.onAllNodesWithText("Preflight", substring = true).fetchSemanticsNodes().size)
        assertEquals(emptySet<String>(), verified(bravo.id))
        assertEquals(emptySet<String>(), verified(alpha.id))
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
        compose.onNodeWithText("Preflight complete", substring = true).performClick()
        compose.waitForIdle()
        compose.onNodeWithText("Alpha", substring = true).assertIsDisplayed()
        assertEquals(setOf(loggingKey), verified(alpha.id))
        assertEquals(emptySet<String>(), verified(bravo.id))

        // Bravo comes on the air and the base station is told to follow it.
        radio.send("""{"rid":2,"run":"Bravo FC","st":"READY","fs":0,"h":1}""")
        session.setFocusRocket(2)
        compose.waitForIdle()
        assertEquals(2, session.focusRocketId.value)
        // Still Alpha's list, and Bravo's "not logging" took nothing off it.
        compose.onNodeWithText("Alpha", substring = true).assertIsDisplayed()
        assertEquals(0, compose.onAllNodesWithText("Bravo", substring = true).fetchSemanticsNodes().size)
        assertEquals(setOf(loggingKey), verified(alpha.id))
        assertEquals(emptySet<String>(), preflight.configs.value[alpha.id]?.lapsed?.keys.orEmpty())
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
                    checklistScreen = { rocketId, onBack ->
                        PreflightChecklistScreen(
                            rocketId = rocketId, links = rememberPreflightLinks(fleet),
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
                            PreflightAdvisoryLine(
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
        val pin = preflight.addStep(PreflightItem(title = "Remove the pin"), alpha.id)
        val radio = Radio()
        alphaDirect(radio, onTheFleet("aa:01", radio, BleDeviceType.ROCKET))
        showDashboard()

        compose.onNodeWithText("Preflight 1/2", substring = true).performClick()
        compose.waitForIdle()
        shows("1 of 2 steps done")
        assertEquals(setOf(loggingKey), verified(alpha.id))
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
        shows("Alpha", substring = true)
        shows("1 of 2 steps done")
        assertEquals(setOf(loggingKey), verified(alpha.id))
        compose.onNodeWithText("Remove the pin").performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(setOf(key(pin)), preflight.configs.value[alpha.id]?.checked?.keys)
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

        compose.onNodeWithText("Preflight complete", substring = true).performClick()
        compose.waitForIdle()
        shows("Alpha", substring = true)

        alphaRadio.drop()
        compose.waitForIdle()
        assertEquals("bb:02", fleet.activeDeviceId.value)
        shows("Alpha", substring = true)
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
        showChecklist(bravo.id, null, board)
        shows("Not connected")
        assertEquals(emptySet<String>(), verified(bravo.id))

        radio.send("""{"type":"config_identity","uid":"boardB","un":"Bravo FC","nid":7,"rid":2,"dt":"R"}""")
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), verified(bravo.id))
        assertEquals(emptySet<String>(), verified(alpha.id))
    }

    /**
     * Told to follow another board, a base station's link holds that board's
     * last frame at once.  It is not read for the rocket that was left.
     */
    @Test
    fun theOtherBoardsLastFrame_isNotReadForTheRocketThatWasLeft() {
        val radio = Radio()
        val baseStation = baseStationOnAlpha(radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        radio.send("""{"rid":2,"run":"Bravo FC","st":"READY","fs":0,"h":1}""")       // not logging
        showChecklist(alpha.id, null, baseStation)
        assertEquals(setOf(loggingKey), verified(alpha.id))

        baseStation.setFocusRocket(2)
        compose.waitForIdle()
        assertEquals(2, baseStation.telemetry.value.sourceRocketId)
        shows("· Not connected", substring = true)
        assertEquals(setOf(loggingKey), verified(alpha.id))
        assertEquals(emptySet<String>(), lapsed(alpha.id))
    }

    /**
     * Which board has the ID a base station follows is My Devices' to say, and
     * it can get to know a board, or give it another ID, between two frames.
     */
    @Test
    fun theBoardOnTheIdABaseStationFollows_isLookedUpAgain() {
        profiles.moveBoard("boardC", alpha.id)
        val radio = Radio()
        val baseStation = connect(radio, BleDeviceType.BASE_STATION)
        radio.send("""{"type":"config_identity","uid":"base0001","un":"Base","nid":7,"rid":0,"dt":"B"}""")
        radio.send("""{"rid":3,"run":"Spare FC","st":"READY","fs":64,"h":1}""")
        showChecklist(alpha.id, null, baseStation)
        shows("Not connected")

        known.deviceDidReportIdentity("boardC", "Spare FC", BleDeviceType.ROCKET, 7, 3, pusher = null)
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), verified(alpha.id))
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
        preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), bravo.id)
        val alphaRadio = Radio()
        val alphaBoard = alphaDirect(alphaRadio)
        val syncer = syncerOn(alphaBoard, alphaRadio)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        assertEquals(alpha.id, syncer.matchedRocketId.value)
        val bravoBoard = bravoDirect()

        showChecklist(bravo.id, syncer, alphaBoard, bravoBoard)
        // Bravo's own board is read: its logging ticks, and nothing else.
        assertEquals(setOf(loggingKey), verified(bravo.id))
        shows(ALPHA_IS_SYNCED)
        shows("1 of 2 steps done")
        assertEquals(emptyMap<String, String>(), notApplicable(bravo.id))
    }

    /**
     * The syncer is on a board that is in no rocket, and waits for one.  That
     * wait is that board's: Bravo's row does not read "Not in a rocket".
     */
    @Test
    fun settingsConfirmed_doesNotReadTheSyncersWaitForABoardInNoRocket() {
        preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), bravo.id)
        val strayRadio = Radio()
        val stray = connect(strayRadio, BleDeviceType.ROCKET)
        strayRadio.send("""{"type":"config_identity","uid":"stray","un":"Stray","nid":7,"rid":9,"dt":"R"}""")
        known.deviceDidReportIdentity("stray", "Stray", BleDeviceType.ROCKET, 7, 9, pusher = null)
        val syncer = syncerOn(stray, strayRadio)
        assertEquals(ActiveRocketSyncer.SyncState.NeedsRocket(), syncer.syncState.value)
        assertNull(syncer.matchedRocketId.value)
        val bravoBoard = bravoDirect()

        showChecklist(bravo.id, syncer, stray, bravoBoard)
        shows("Not synced while Stray is. Tap this board's rocket on the dashboard to sync it.")
        assertEquals(0, count("Not in a rocket"))
        assertEquals(setOf(loggingKey), verified(bravo.id))
    }

    /**
     * The syncer gets to a board that was moved a moment after the phone has it
     * in its next rocket.  What it says until then is of the last one, and
     * ticks nothing on the next one's list.
     */
    @Test
    fun settingsConfirmed_isNotTickedByTheSyncWithTheBoardsLastRocket() {
        val settings = preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), bravo.id)
        profiles.unassignBoard("boardB")
        val radio = Radio()
        val board = alphaDirect(radio)
        val later = Later()
        val syncer = ActiveRocketSyncer(CoroutineScope(later)).also { syncers += it }
        syncer.attach(board, profiles)
        radio.send(FakeFirmware.DEFAULT_CONFIG_JSON)
        radio.send(pyroReport(ch1 = false))
        later.runAll()
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        showChecklist(bravo.id, syncer, board)
        shows("0 of 2 steps done")

        profiles.moveBoard("boardA", bravo.id)
        compose.waitForIdle()
        assertEquals("it says so of Alpha", ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        assertEquals(alpha.id, syncer.matchedRocketId.value)
        shows(READING)
        assertEquals("the board is Bravo's, though", setOf(loggingKey), verified(bravo.id))

        later.runAll()
        compose.waitForIdle()
        assertEquals(bravo.id, syncer.matchedRocketId.value)
        assertEquals(setOf(loggingKey, key(settings)), verified(bravo.id))
    }

    /**
     * Nor does what the syncer says of the last one take a tick off there: that
     * the board was yet to be sent something of Alpha's, or was in no rocket.
     */
    @Test
    fun settingsConfirmed_isNotUntickedByWhatTheSyncerSaysOfTheBoardsLastRocket() {
        // Bravo has no settings of its own yet, so its next board is owed none.
        val settings = ticked(bravo.id)
        val seen = verified(bravo.id)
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
        showChecklist(bravo.id, syncer, board)

        fun standsWhileTheSyncerIsBehind(says: ActiveRocketSyncer.SyncState) {
            profiles.moveBoard("boardA", bravo.id)
            compose.waitForIdle()
            assertEquals(says, syncer.syncState.value)
            assertEquals("$says", emptySet<String>(), lapsed(bravo.id))
            assertEquals("$says", seen, verified(bravo.id))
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
        assertEquals(setOf(key(settings)), lapsed(bravo.id))
    }

    /** This rocket's board, and in step: the step ticks. */
    @Test
    fun settingsConfirmed_isTickedByTheSyncOfThisRocketsBoard() {
        val settings = preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), bravo.id)
        val radio = Radio()
        val bravoBoard = bravoDirect(radio)
        val syncer = syncerOn(bravoBoard, radio)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        assertEquals(bravo.id, syncer.matchedRocketId.value)

        showChecklist(bravo.id, syncer, bravoBoard)
        assertEquals(setOf(loggingKey, key(settings)), verified(bravo.id))
        shows("All 2 steps complete")
        assertEquals(listOf(0, 0), listOf(count(READING), count(PreflightChecklist.SETTINGS_NOT_READ)))
    }

    // ── One link per rocket ──────────────────────────────────────────────

    /**
     * Alpha's own board and a base station following Alpha are both
     * connected.  The list reads the board, wherever it stands among the
     * links: settings and pyro arming never ride LoRa.  When the board's
     * link drops, the base station is the rocket's link.
     */
    @Test
    fun aRocketWithTwoLinks_isReadThroughItsOwnBoard_andTheBaseStationTakesOver() {
        val settings = preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), alpha.id)
        // The base station has heard only the short kind of frame: logging is unheard.
        val relayRadio = Radio()
        val baseStation = baseStationOnAlpha(relayRadio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":0}""")
        val boardRadio = Radio()
        val board = alphaDirect(boardRadio)

        showChecklist(alpha.id, null, baseStation, board)
        // The board says logging; the base station could not have.
        assertEquals(setOf(loggingKey), verified(alpha.id))
        // And the settings step is one this link can check, not yet read.
        shows(PreflightChecklist.SETTINGS_NOT_READ)
        assertEquals(0, count(PreflightChecklist.NEEDS_DIRECT_LINK))
        assertEquals(emptyMap<String, String>(), notApplicable(alpha.id))

        boardRadio.drop()
        compose.waitForIdle()
        assertFalse(board.isConnected.value)
        shows(PreflightChecklist.NEEDS_DIRECT_LINK)
        assertEquals(mapOf(key(settings) to PreflightChecklist.NEEDS_DIRECT_LINK), notApplicable(alpha.id))
        // The tick the board earned stands while the base station has no word on it.
        assertEquals(setOf(loggingKey), verified(alpha.id))
        shows("· Waiting for telemetry", substring = true)

        // The base station's word counts now: the rocket reports logging stopped.
        relayRadio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":0,"h":1}""")
        compose.waitForIdle()
        assertEquals(emptySet<String>(), verified(alpha.id))
        assertEquals(setOf(loggingKey), lapsed(alpha.id))
        shows("Not logging. Was good", substring = true)
    }

    /**
     * Two boards of Alpha are connected directly, and only one of them has its
     * settings synced.  The list reads that one, wherever it stands among the
     * links: through the other the settings step could never be checked.
     */
    @Test
    fun ofTwoBoardsInOneRocket_theOneBeingSyncedIsRead() {
        putTheSpareInAlpha()
        val settings = preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), alpha.id)
        val spare = spareDirect()
        val radio = Radio()
        val board = alphaDirect(radio)
        val syncer = syncerOn(board, radio)
        // The spare has them too.
        profiles.delivered("boardC", profiles.ownedBy(alpha.id))

        showChecklist(alpha.id, syncer, spare, board)
        assertEquals(setOf(loggingKey, key(settings)), verified(alpha.id))
        shows("All 2 steps complete")

        // Nothing of the board's link is left: the spare speaks for Alpha.
        radio.drop()
        compose.waitForIdle()
        shows("· $ALPHA_IS_SYNCED", substring = true)
        assertEquals(setOf(loggingKey, key(settings)), verified(alpha.id))
    }

    /**
     * A tool opened on the other one moves the sync there, and the list goes
     * with it.  While another rocket's board is the one being synced it reads
     * the first of the two, and with one of them gone the one that is left.
     */
    @Test
    fun ofTwoBoardsInOneRocket_theListGoesWithTheSync() {
        putTheSpareInAlpha()
        val radio = Radio()
        val board = alphaDirect(radio)
        radio.send("""{"st":"READY","fs":16}""")       // not logging
        val spareRadio = Radio()
        val spare = spareDirect(spareRadio)
        val other = bravoDirect()
        val syncer = ActiveRocketSyncer(scope).also { syncers += it }
        fun follows(session: DeviceSession) {
            syncer.attach(session, profiles)
            compose.waitForIdle()
        }

        showChecklist(alpha.id, syncer, other, board, spare)
        assertEquals("the first of them", emptySet<String>(), verified(alpha.id))
        follows(spare)
        assertEquals(setOf(loggingKey), verified(alpha.id))
        follows(other)
        assertEquals("the first again", setOf(loggingKey), lapsed(alpha.id))
        follows(spare)
        assertEquals(setOf(loggingKey), verified(alpha.id))
        follows(board)
        assertEquals(setOf(loggingKey), lapsed(alpha.id))

        radio.drop()
        compose.waitForIdle()
        assertEquals("the one that is left", setOf(loggingKey), verified(alpha.id))
        assertEquals("Bravo's board was read for no one", emptySet<String>(), verified(bravo.id))
    }

    // ── What a board is yet to be sent ───────────────────────────────────

    /**
     * Each board that is owed something, in the order of the rocket's page, and
     * of that only what the board has: a Beetle is never sent fins or a camera.
     */
    @Test
    fun whatARocketsBoardsAreYetToBeSent_inWords() {
        fun words() =
            owedSettings(alpha.id, profiles.boards.value, known.devices.value, profiles.settingsOf(alpha.id))
        assertNull(words())
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = true, pidKp = 0.4f) }
        assertEquals("Waiting to send: PID gains, Pyro.", words())

        // The next board put in the rocket is owed all of it.
        putTheSpareInAlpha()
        profiles.delivered("boardA", setOf(ConfigGroup.PYRO))
        assertEquals("Alpha FC: waiting to send PID gains. Spare FC: waiting to send PID gains, Pyro.", words())
        for (board in listOf("boardA", "boardC")) {
            known.deviceDidReportFlightComputer(board, fcFirmware = "", fcBoard = "M3", ocBoard = null)
        }
        assertEquals("Spare FC: waiting to send Pyro.", words())
        profiles.delivered("boardC", setOf(ConfigGroup.PYRO))
        assertNull(words())

        // Out of the rocket, a board says nothing of it.
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = false) }
        assertEquals("Alpha FC: waiting to send Pyro. Spare FC: waiting to send Pyro.", words())
        profiles.unassignBoard("boardC")
        assertEquals("Waiting to send: Pyro.", words())
        profiles.unassignBoard("boardA")
        assertNull(words())
    }

    /**
     * What the rocket would refuse waits for the user, not for a board.  So it
     * says why, once for all of them, and a board that is owed nothing else has
     * no words of its own.
     */
    @Test
    fun whatTheRocketWouldRefuse_saysWhyOnce() {
        fun words() =
            owedSettings(alpha.id, profiles.boards.value, known.devices.value, profiles.settingsOf(alpha.id))
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = true, pyro1TriggerValue = 200f, pidKp = 0.4f) }
        assertEquals("Waiting to send: PID gains. $PYRO_1_NOT_SENT", words())
        profiles.delivered("boardA", setOf(ConfigGroup.PID))
        assertEquals(PYRO_1_NOT_SENT, words())

        putTheSpareInAlpha()
        assertEquals("Spare FC: waiting to send PID gains. $PYRO_1_NOT_SENT", words())
        // Whichever of them is owed it.
        profiles.delivered("boardA", setOf(ConfigGroup.PYRO))
        assertEquals("Spare FC: waiting to send PID gains. $PYRO_1_NOT_SENT", words())
        profiles.edit(alpha.id) { it.copy(pyro1TriggerValue = 2f) }
        assertEquals("Alpha FC: waiting to send Pyro. Spare FC: waiting to send PID gains, Pyro.", words())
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
            owedSettings(rocket, profiles.boards.value, known.devices.value, profiles.settingsOf(rocket)),
        )
    }

    /**
     * A rocket's settings can be edited here with nothing connected.  No board
     * has them then, so the settings step's tick comes off, and says of what.
     * It is the one thing that is known without a link: nothing else changes.
     */
    @Test
    fun settingsEditedWithNothingConnected_takeTheTickOff_andNothingElse() {
        val settings = ticked(alpha.id)
        showChecklist(alpha.id, null)
        shows("All 2 steps complete")

        setPyro1(alpha.id)
        compose.waitForIdle()
        shows("Waiting to send: Pyro. Was good", substring = true)
        shows("1 of 2 steps done")
        assertEquals(setOf(key(settings)), lapsed(alpha.id))
        assertEquals(setOf(loggingKey), verified(alpha.id))
        shows("· Not connected", substring = true)
        assertEquals(emptyMap<String, String>(), notApplicable(alpha.id))
        assertNull(preflight.configs.value[alpha.id]?.launchedAtMs)

        // The board has them, as far as the phone knows.  Nobody has seen the
        // step good since: the tick does not come back by that.
        profiles.delivered("boardA", setOf(ConfigGroup.PYRO))
        compose.waitForIdle()
        shows("${PreflightChecklist.NOT_GOOD_WHEN_LAST_SEEN}. Was good", substring = true)
        assertEquals(setOf(key(settings)), lapsed(alpha.id))
    }

    /** The step says it, too, and goes by the settings: the board is owed the same before and after. */
    @Test
    fun settingsTheRocketWouldRefuse_sayWhy_untilTheyAreChanged() {
        ticked(alpha.id)
        showChecklist(alpha.id, null)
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
        val settings = ticked(alpha.id)
        profiles.delivered("boardC", profiles.ownedBy(alpha.id))
        showChecklist(alpha.id, null)
        profiles.edit(alpha.id) { it.copy(pidKp = 0.4f) }
        profiles.delivered("boardC", setOf(ConfigGroup.PID))
        compose.waitForIdle()
        shows("Alpha FC: waiting to send PID gains. Was good", substring = true)

        known.deviceDidReportIdentity("boardA", "Booster FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        compose.waitForIdle()
        shows("Booster FC: waiting to send PID gains. Was good", substring = true)
        // It is a Beetle, which has no fins to steer.
        known.deviceDidReportFlightComputer("boardA", fcFirmware = "", fcBoard = "M3", ocBoard = null)
        compose.waitForIdle()
        assertEquals(0, count("waiting to send"))
        assertEquals(setOf(key(settings)), lapsed(alpha.id))
    }

    /** Settings ride no LoRa, but this is no matter of the link: the phone knows it. */
    @Test
    fun throughABaseStation_settingsNoBoardHasTakeTheTickOff() {
        val settings = ticked(alpha.id)
        val baseStation = baseStationOnAlpha(Radio(), """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        showChecklist(alpha.id, null, baseStation)
        shows("· ${PreflightChecklist.NEEDS_DIRECT_LINK}", substring = true)

        setPyro1(alpha.id)
        compose.waitForIdle()
        shows("Waiting to send: Pyro. Was good", substring = true)
        assertEquals(setOf(key(settings)), lapsed(alpha.id))
        assertEquals(setOf(loggingKey), verified(alpha.id))
    }

    /** The board connected has them all; the rocket's other one is owed some, and the row names it. */
    @Test
    fun aSecondBoardThatIsOwedSettings_keepsTheTickOff() {
        putTheSpareInAlpha()
        val settings = ticked(alpha.id)
        val radio = Radio()
        val board = alphaDirect(radio)
        val syncer = syncerOn(board, radio)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        // All but one of what was read from the other.
        profiles.delivered("boardC", profiles.ownedBy(alpha.id) - ConfigGroup.PYRO)

        showChecklist(alpha.id, syncer, board)
        shows("Spare FC: waiting to send Pyro. Was good", substring = true)
        assertEquals(setOf(key(settings)), lapsed(alpha.id))

        profiles.delivered("boardC", setOf(ConfigGroup.PYRO))
        compose.waitForIdle()
        assertEquals(setOf(loggingKey, key(settings)), verified(alpha.id))
        shows("All 2 steps complete")
    }

    /** Bravo's board is connected, and the syncer is on Alpha's: what Bravo's is owed is known all the same. */
    @Test
    fun aConnectedBoardThatIsNotSynced_keepsTheTickOffForWhatItIsOwed() {
        val settings = ticked(bravo.id)
        val alphaRadio = Radio()
        val alphaBoard = alphaDirect(alphaRadio)
        val syncer = syncerOn(alphaBoard, alphaRadio)
        val bravoBoard = bravoDirect()

        showChecklist(bravo.id, syncer, alphaBoard, bravoBoard)
        shows("· $ALPHA_IS_SYNCED", substring = true)
        setPyro1(bravo.id)
        compose.waitForIdle()
        shows("Waiting to send: Pyro. Was good", substring = true)
        assertEquals(setOf(key(settings)), lapsed(bravo.id))
    }

    /** The board is sent the edit; once its flight computer reports it as its own the tick is back. */
    @Test
    fun theTickComesBack_onceTheBoardHasTheSettings() {
        val settings = ticked(alpha.id)
        val radio = Radio()
        val board = alphaDirect(radio)
        val syncer = syncerOn(board, radio)
        showChecklist(alpha.id, syncer, board)
        shows("All 2 steps complete")

        setPyro1(alpha.id)
        compose.waitForIdle()
        val state = syncer.syncState.value
        assertEquals("$state", setOf(ConfigGroup.PYRO), profiles.owedTo("boardA"))
        shows(checkNotNull(state.text).removeSuffix(".") + ". Was good", substring = true)
        assertEquals(setOf(key(settings)), lapsed(alpha.id))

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
        assertEquals(setOf(loggingKey, key(settings)), verified(alpha.id))
        shows("All 2 steps complete")
    }

    /** A flown list stands as it was at liftoff, whatever is edited for the next flight. */
    @Test
    fun aFlownList_isNotChangedByAnEdit() {
        val settings = ticked(alpha.id)
        preflight.record(PreflightObservation(launched = true), alpha.id)
        showChecklist(alpha.id, null)
        setPyro1(alpha.id)
        compose.waitForIdle()
        shows("All 2 steps complete")
        assertEquals(0, count("Waiting to send"))
        assertEquals(setOf(loggingKey, key(settings)), verified(alpha.id))
        assertEquals(emptySet<String>(), lapsed(alpha.id))

        // Reset, the next flight's list waits for it.
        preflight.resetRun(alpha.id)
        compose.waitForIdle()
        shows("Waiting to send: Pyro.")
        shows("0 of 2 steps done")
    }

    /** The dashboard's line goes by it, too, and takes the tick off with no checklist open. */
    @Test
    fun theDashboardLine_countsWhatABoardIsYetToBeSent() {
        val settings = ticked(alpha.id)
        val baseStation = baseStationOnAlpha(Radio(), """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        compose.setContent {
            PreflightAdvisoryLine(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = {},
            )
        }
        compose.waitForIdle()
        compose.onNodeWithText("Preflight complete", substring = true).assertIsDisplayed()
        setPyro1(alpha.id)
        compose.waitForIdle()
        compose.onNodeWithText("Preflight 1/2", substring = true).assertIsDisplayed()
        assertEquals(setOf(key(settings)), lapsed(alpha.id))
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
            PreflightAdvisoryLine(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = { opened++ },
            )
        }
        compose.waitForIdle()
        assertNull(baseStation.focusRocketId.value)
        assertEquals("it follows nobody", 0, count("Preflight"))
        baseStation.setFocusRocket(1)
        compose.waitForIdle()
        assertEquals("it has not heard that one yet", 0, count("Preflight"))

        radio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        compose.onNodeWithText("Preflight complete", substring = true).performClick()
        assertEquals(1, opened)
        assertEquals("Alpha's, not the active rocket's", setOf(loggingKey), verified(alpha.id))
        assertEquals(emptySet<String>(), verified(bravo.id))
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

        showChecklist(alpha.id, null, baseStation)
        assertEquals(emptySet<String>(), verified(alpha.id))
        shows("0 of 1 steps done")
        shows("Not connected")
        // And the screen says why, beside a base station that is connected.
        shows(PreflightChecklist.pausedSharedNumber(1))

        radio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), verified(alpha.id))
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
        val pin = preflight.addStep(PreflightItem(title = "Remove the pin"), alpha.id)
        preflight.record(PreflightObservation(verified = listOf(logging.id)), alpha.id)
        val radio = Radio()
        val baseStation = baseStationOnAlpha(
            radio, """{"rid":1,"run":"Alpha FC","st":"READY","fs":0,"h":1,"dup":1}""",
        )
        val links = PreflightLinks(listOf(baseStation), known)
        // The line with the checklist it opens under it, to watch both.
        var opened by mutableStateOf<UUID?>(null)
        compose.setContent {
            Column {
                PreflightAdvisoryLine(
                    session = baseStation, links = links, preflight = preflight, profiles = profiles,
                    syncer = null, fleetScope = scope, onOpen = { opened = it },
                )
                opened?.let { rocket ->
                    PreflightChecklistScreen(
                        rocketId = rocket, links = links, preflight = preflight, profiles = profiles,
                        syncer = null, fleetScope = scope, onBack = {},
                    )
                }
            }
        }
        compose.waitForIdle()
        compose.onNodeWithText("Preflight 1/2", substring = true).assertIsDisplayed().performClick()
        compose.waitForIdle()
        assertEquals(alpha.id, opened)
        shows(PreflightChecklist.pausedSharedNumber(1))
        assertEquals(setOf(loggingKey), verified(alpha.id))
        assertEquals(emptySet<String>(), lapsed(alpha.id))

        compose.onNodeWithText("Remove the pin").performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(setOf(key(pin)), preflight.configs.value[alpha.id]?.checked?.keys)
        compose.onNodeWithText("Preflight complete", substring = true).assertIsDisplayed()

        // The flag gone, the frame is the rocket's word again: not logging.
        radio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":0,"h":1}""")
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), lapsed(alpha.id))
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
            PreflightAdvisoryLine(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = {},
            )
        }
        for (name in listOf("Alpha FC", "Bravo FC", "Alpha FC")) {
            radio.send("""{"rid":1,"run":"$name","st":"READY","fs":64,"h":1,"dup":1}""")
            compose.waitForIdle()
            compose.onNodeWithText(PreflightChecklist.sharedNumberNoLine(1)).assertIsDisplayed()
            assertEquals(name, 0, count("Preflight"))
        }
        assertEquals(emptySet<String>(), verified(alpha.id))
        assertEquals(emptySet<String>(), verified(bravo.id))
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
                for (rocket in listOf(alpha.id, bravo.id)) {
                    Column(Modifier.weight(1f)) {
                        PreflightChecklistScreen(
                            rocketId = rocket, links = links, preflight = preflight,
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
        assertEquals(emptySet<String>(), verified(alpha.id))
        assertEquals(emptySet<String>(), verified(bravo.id))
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
            PreflightAdvisoryLine(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = {},
            )
        }
        compose.waitForIdle()
        compose.onNodeWithText(PreflightChecklist.nameNotHeard(1)).assertIsDisplayed()
        assertEquals(0, count("Preflight"))

        radio.send("""{"rid":1,"run":"TinkerRocket","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        compose.onNodeWithText(PreflightChecklist.pausedTwoBoards(1)).assertIsDisplayed()
        assertEquals(0, count("Preflight"))
        assertEquals(emptySet<String>(), verified(alpha.id))
        assertEquals(emptySet<String>(), verified(bravo.id))

        radio.send("""{"rid":1,"run":"Bravo FC","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        compose.onNodeWithText("Preflight complete", substring = true).assertIsDisplayed()
        compose.onNodeWithText(PreflightChecklist.pausedTwoBoards(1)).assertDoesNotExist()
        assertEquals(setOf(loggingKey), verified(bravo.id))
        assertEquals(emptySet<String>(), verified(alpha.id))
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
            PreflightAdvisoryLine(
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
            PreflightAdvisoryLine(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = {},
            )
        }
        compose.waitForIdle()
        compose.onNodeWithText(PreflightChecklist.pausedTwoBoards(3)).assertDoesNotExist()
        assertEquals(0, count("Preflight"))

        preflight.assign(logging.id, delta.id)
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
        showChecklist(alpha.id, null, baseStation)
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
        says(0, "the base station follows another board")
        assertEquals(emptySet<String>(), verified(alpha.id))
    }

    /** And with the name that is relayed: none at first, then one that no board has. */
    @Test
    fun theReasonOnTheChecklist_goesWithTheRelayedName() {
        known.deviceDidReportIdentity("boardB", "Bravo FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        val radio = Radio()
        val baseStation = baseStationOnAlpha(radio, """{"rid":1,"st":"READY","fs":64,"h":1}""")
        showChecklist(alpha.id, null, baseStation)
        shows(PreflightChecklist.nameNotHeard(1))
        radio.send("""{"rid":1,"run":"TinkerRocket","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        shows(PreflightChecklist.pausedTwoBoards(1))
        assertEquals(0, count(PreflightChecklist.nameNotHeard(1)))
        baseStation.setFocusRocket(2)
        compose.waitForIdle()
        assertEquals("another board is followed", 0, count(PreflightChecklist.pausedTwoBoards(1)))
        baseStation.setFocusRocket(1)
        compose.waitForIdle()
        shows(PreflightChecklist.pausedTwoBoards(1))

        radio.send("""{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        compose.waitForIdle()
        assertEquals(0, count(PreflightChecklist.pausedTwoBoards(1)))
        assertEquals(setOf(loggingKey), verified(alpha.id))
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
            PreflightAdvisoryLine(
                session = baseStation, links = PreflightLinks(listOf(baseStation), known),
                preflight = preflight, profiles = profiles,
                syncer = null, fleetScope = scope, onOpen = {},
            )
        }
        fun says(times: Int, why: String) {
            compose.waitForIdle()
            assertEquals(why, times, count(PreflightChecklist.pausedTwoBoards(1)))
            assertEquals(why, 0, count("Preflight"))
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
        val fix = preflight.addStep(PreflightItem.auto(PreflightItemKind.GNSS_FIX), alpha.id)
        fun frame(state: String, fs: Int) =
            """{"rid":1,"run":"Alpha FC","st":"$state","fs":$fs,"nsat":9,"lat":38.0,"lon":-77.0,"h":1,"tr":1}"""
        val radio = Radio()
        val baseStation = baseStationOnAlpha(radio, frame("READY", fs = 64))
        assertTrue(baseStation.telemetry.value.tier1Trimmed)

        showChecklist(alpha.id, null, baseStation)
        assertEquals(setOf(loggingKey, key(fix)), verified(alpha.id))
        shows("All 2 steps complete")

        // Not logging, said with the flags key in the frame: the tick comes off.
        radio.send(frame("READY", fs = 0))
        compose.waitForIdle()
        assertEquals(setOf(loggingKey), lapsed(alpha.id))
        assertEquals(setOf(key(fix)), verified(alpha.id))
        assertNull(preflight.configs.value[alpha.id]?.launchedAtMs)

        // INFLIGHT is a liftoff.
        radio.send(frame("INFLIGHT", fs = 1))
        compose.waitForIdle()
        assertNotNull(preflight.configs.value[alpha.id]?.launchedAtMs)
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
        val steps = listOf(PreflightItemKind.PYRO_ARMED, PreflightItemKind.PYRO_CONTINUITY)
            .map { preflight.addStep(PreflightItem.auto(it), alpha.id) }
        setPyro1(bravo.id)
        val baseStation = baseStationOnAlpha(Radio(), """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")
        val radio = Radio()
        val board = alphaDirect(radio)
        fun waits(link: String, why: String = PreflightChecklist.PYRO_NOT_KNOWN) {
            compose.waitForIdle()
            assertEquals(link, steps.size, count(why))
            shows("1 of 3 steps done")
            assertEquals(link, emptyMap<String, String>(), notApplicable(alpha.id))
        }
        showChecklist(alpha.id, null, baseStation, board)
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
        assertEquals(steps.associate { key(it) to "No pyro channels enabled" }, notApplicable(alpha.id))
        assertEquals(0, count(PreflightChecklist.PYRO_NOT_KNOWN))
        shows("All 3 steps complete")
    }

    /**
     * The board is yet to be sent the first edit, so the second one changes
     * the rocket's settings and nothing else.  The steps go by it at once.
     */
    @Test
    fun thePyroSteps_goByTheLastEdit() {
        val armed = preflight.addStep(PreflightItem.auto(PreflightItemKind.PYRO_ARMED), alpha.id)
        val board = alphaDirect()
        showChecklist(alpha.id, null, board)
        setPyro1(alpha.id)
        compose.waitForIdle()
        shows("Not armed")
        assertEquals(emptyMap<String, String>(), notApplicable(alpha.id))

        val boards = profiles.boards.value
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = false) }
        compose.waitForIdle()
        assertEquals(boards, profiles.boards.value)
        assertEquals(0, count("Not armed"))
        assertEquals(mapOf(key(armed) to "No pyro channels enabled"), notApplicable(alpha.id))
        profiles.edit(alpha.id) { it.copy(pyro1Enabled = true) }
        compose.waitForIdle()
        shows("Not armed")
        assertEquals(emptyMap<String, String>(), notApplicable(alpha.id))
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
        val camera = preflight.addStep(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING), alpha.id)
        known.deviceDidReportFlightComputer("boardA", fcFirmware = "", fcBoard = "M2", ocBoard = "M2")
        val baseStation = baseStationOnAlpha(Radio(), """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")

        showChecklist(alpha.id, null, baseStation)
        shows("No camera on this board")
        assertEquals(0, count("Not recording"))
        assertEquals(mapOf(key(camera) to "No camera on this board"), notApplicable(alpha.id))
        shows("All 2 steps complete")
    }

    /** A Mantis has a camera port: the step is the rocket's to answer. */
    @Test
    fun throughABaseStation_aMantisCameraStepIsTheRocketsToAnswer() {
        // The store edition shows no camera for any board (AppEdition.kt).
        assumeTrue(currentEdition == AppEdition.DEV)
        preflight.addStep(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING), alpha.id)
        known.deviceDidReportFlightComputer("boardA", fcFirmware = "", fcBoard = "V10", ocBoard = "V10")
        val baseStation = baseStationOnAlpha(Radio(), """{"rid":1,"run":"Alpha FC","st":"READY","fs":64,"h":1}""")

        showChecklist(alpha.id, null, baseStation)
        shows("Not recording")
        assertEquals(0, count("No camera on this board"))
        assertEquals(emptyMap<String, String>(), notApplicable(alpha.id))
        shows("1 of 2 steps done")
    }

    /** On its own link the board says what it is, whatever My Devices has of it. */
    @Test
    fun onItsOwnLink_theBoardSaysWhetherItHasACamera() {
        // The store edition shows no camera for any board (AppEdition.kt).
        assumeTrue(currentEdition == AppEdition.DEV)
        val camera = preflight.addStep(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING), alpha.id)
        val radio = Radio()
        val board = alphaDirect(radio)
        fun says(revision: String) = radio.send("""{"type":"fc_identity","fc_board":"$revision"}""")

        known.deviceDidReportFlightComputer("boardA", fcFirmware = "", fcBoard = "M2", ocBoard = "M2")
        says("V10")
        showChecklist(alpha.id, null, board)
        shows("Not recording")
        assertEquals(emptyMap<String, String>(), notApplicable(alpha.id))

        known.deviceDidReportFlightComputer("boardA", fcFirmware = "", fcBoard = "V10", ocBoard = "V10")
        says("M2")
        compose.waitForIdle()
        shows("No camera on this board")
        assertEquals(mapOf(key(camera) to "No camera on this board"), notApplicable(alpha.id))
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
        preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), alpha.id)
        val radio = Radio()
        val board = alphaDirect(radio)
        radio.send(FakeFirmware.DEFAULT_CONFIG_JSON)
        radio.send(
            """{"type":"config_guid","gng":3,"gma":20,"gaf":0.5,"gmf":15,"gms":30,"gcd":0,"gtm":0,"gte":0,"gtn":0,""" +
                """"gta":600,"gkp":0.1,"gkd":0.5,"glw":0,"gen":true}""",
        )
        showChecklist(alpha.id, ActiveRocketSyncer(scope), board)
        shows(READING)

        profiles.edit(alpha.id, own = setOf(ConfigGroup.FLIGHT_STABILIZATION)) { it }   // set, and it is off
        compose.waitForIdle()
        val differs = "Flight stabilization is ON on this board, OFF in the rocket's settings"
        shows(differs)
        radio.send("""{"type":"fc_identity","fc_board":"M3"}""")
        compose.waitForIdle()
        assertEquals(0, count(differs))
    }

    private companion object {
        const val READING = "Reading this board's settings..."

        /** What the syncer says of another board connected directly while it follows Alpha's. */
        const val ALPHA_IS_SYNCED =
            "Not synced while Alpha FC is. Tap this board's rocket on the dashboard to sync it."
    }
}
