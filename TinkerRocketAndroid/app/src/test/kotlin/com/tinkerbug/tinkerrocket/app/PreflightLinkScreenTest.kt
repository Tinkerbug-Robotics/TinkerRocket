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
        profiles.setActive(checkNotNull(profiles.moveBoard("boardA", alpha.id)).id)
        checkNotNull(profiles.moveBoard("boardB", bravo.id))
        preflight.assign(logging.id, bravo.id)
        known.deviceDidReportIdentity("boardA", "Alpha FC", BleDeviceType.ROCKET, 7, 1, pusher = null)
        known.deviceDidReportIdentity("boardB", "Bravo FC", BleDeviceType.ROCKET, 7, 2, pusher = null)
    }

    @After fun closeSessions() {
        syncers.forEach { it.detach() }
        sessions.forEach { it.close() }
    }

    // The sessions' clock stands still: a frame is as fresh at the last
    // assertion as when it was sent, however long the test takes to run.
    private fun connect(radio: Radio, type: BleDeviceType): DeviceSession = DeviceSession(
        scope = scope,
        transport = radio,
        connectedDeviceName = if (type == BleDeviceType.BASE_STATION) "TR-B-Test" else "TR-R-Test",
        initialDeviceType = type,
        clock = { 1_000L },
    ).also { sessions += it; it.start() }

    /** Bravo's flight computer, directly connected, logging. */
    private fun bravoDirect(
        radio: Radio = Radio(),
        session: DeviceSession = connect(radio, BleDeviceType.ROCKET),
    ): DeviceSession {
        radio.send("""{"type":"config_identity","uid":"boardB","un":"Bravo FC","nid":7,"rid":2,"dt":"R"}""")
        radio.send("""{"st":"READY","fs":80}""")       // rail on, logging
        assertTrue(session.isConnected.value)
        assertEquals("boardB", session.identity.value.unitId)
        return session
    }

    /** Alpha's flight computer, directly connected, logging. */
    private fun alphaDirect(
        radio: Radio = Radio(),
        session: DeviceSession = connect(radio, BleDeviceType.ROCKET),
    ): DeviceSession {
        radio.send("""{"type":"config_identity","uid":"boardA","un":"Alpha FC","nid":7,"rid":1,"dt":"R"}""")
        radio.send("""{"st":"READY","fs":80}""")       // rail on, logging
        assertTrue(session.isConnected.value)
        assertEquals("boardA", session.identity.value.unitId)
        return session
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
        return syncer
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
                            fleet = fleet, device = device, onDisconnect = {}, profileStore = profiles,
                            tool = tools.tool, onTool = { tools.open(it, device.deviceId) },
                        )
                    } else {
                        Column {
                            Text("Dashboard of ${device.deviceId}")
                            PreflightAdvisoryLine(
                                session = device.session, links = rememberPreflightLinks(fleet),
                                preflight = preflight, profiles = profiles, syncer = null,
                                fleetScope = scope, onOpen = { checklist.open(it) },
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

    // ── The settings sync is one board's ─────────────────────────────────

    /**
     * The syncer follows one board, with the settings it bound for it.  With
     * Alpha's board read and in step, that says nothing of Bravo's settings:
     * Bravo's "Rocket settings confirmed" is not ticked by it.
     */
    @Test
    fun settingsConfirmed_isNotTickedByTheSyncOfAnotherRocketsBoard() {
        preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), bravo.id)
        val alphaRadio = Radio()
        val alphaBoard = alphaDirect(alphaRadio)
        val syncer = syncerOn(alphaBoard, alphaRadio)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        assertEquals(profiles.settings(alpha.id, "boardA")?.id, syncer.boundSettingsId.value)
        val bravoBoard = bravoDirect()

        showChecklist(bravo.id, syncer, alphaBoard, bravoBoard)
        // Bravo's own board is read: its logging ticks, and nothing else.
        assertEquals(setOf(loggingKey), verified(bravo.id))
        shows("Rocket settings not read yet")
        shows("1 of 2 steps done")
        assertEquals(emptyMap<String, String>(), notApplicable(bravo.id))
    }

    /**
     * The syncer is on a board that is in no rocket, and waits for one.  That
     * wait is that board's: Bravo's row does not read "Board is in no rocket".
     */
    @Test
    fun settingsConfirmed_doesNotReadTheSyncersWaitForABoardInNoRocket() {
        preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), bravo.id)
        val strayRadio = Radio()
        val stray = connect(strayRadio, BleDeviceType.ROCKET)
        strayRadio.send("""{"type":"config_identity","uid":"stray","un":"Stray","nid":7,"rid":9,"dt":"R"}""")
        val syncer = syncerOn(stray, strayRadio)
        assertEquals(ActiveRocketSyncer.SyncState.NeedsRocket("stray", "Stray"), syncer.syncState.value)
        assertNull(syncer.boundSettingsId.value)
        val bravoBoard = bravoDirect()

        showChecklist(bravo.id, syncer, stray, bravoBoard)
        shows("Rocket settings not read yet")
        assertEquals(0, count("Board is in no rocket"))
        assertEquals(setOf(loggingKey), verified(bravo.id))
    }

    /** Bound to this board's settings in this rocket, and in step: the step ticks. */
    @Test
    fun settingsConfirmed_isTickedByTheSyncOfThisRocketsBoard() {
        val settings = preflight.addStep(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED), bravo.id)
        val radio = Radio()
        val bravoBoard = bravoDirect(radio)
        val syncer = syncerOn(bravoBoard, radio)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, syncer.syncState.value)
        assertEquals(profiles.settings(bravo.id, "boardB")?.id, syncer.boundSettingsId.value)

        showChecklist(bravo.id, syncer, bravoBoard)
        assertEquals(setOf(loggingKey, key(settings)), verified(bravo.id))
        shows("All 2 steps complete")
        assertEquals(0, count("Rocket settings not read yet"))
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
        shows("Rocket settings not read yet")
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

    // ── A rocket number two rockets share ────────────────────────────────

    /**
     * Two rockets set to one rocket number reach a base station as one, and
     * it says so on the frame.  That frame may be either rocket's: it ticks
     * neither list, until one comes without the flag.
     */
    @Test
    fun aBaseStationToldItsRocketNumberIsShared_ticksNothing() {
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
     * While the number looks shared the dashboard's line stays, on what the
     * run holds, and still opens the rocket's checklist: the hand ticks are
     * there, and the reason the auto steps are paused.  Nothing is read: a
     * frame that says the held step is not good takes nothing off.
     */
    @Test
    fun aBaseStationToldItsRocketNumberIsShared_keepsTheDashboardLine() {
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
     * The usual way a person's own number gets flagged: two of their boards
     * on it, both switched on, taking turns naming it.  The slot holds one
     * steady sentence whichever name came last, and no rocket's line.
     */
    @Test
    fun aSharedRocketNumberTwoOfYourBoardsAreOn_holdsOneSentenceInTheDashboardSlot() {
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
    fun aSharedRocketNumberTwoOfYourBoardsAreOn_saysWhyInBothChecklists() {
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
     * Two of the person's boards on one rocket number and a relayed name that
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
        checkNotNull(profiles.moveBoard("boardC", charlie.id))
        checkNotNull(profiles.moveBoard("boardD", delta.id))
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
}
