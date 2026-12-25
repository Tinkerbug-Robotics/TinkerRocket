package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.ui.Modifier
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.onAllNodesWithContentDescription
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onFirst
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.unit.dp
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.TinkerRocketTheme
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.BleAdvertisement
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleScanner
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FleetSessionFactory
import com.tinkerbug.tinkerrocket.session.RocketKey
import com.tinkerbug.tinkerrocket.session.TransportFactory
import kotlinx.coroutines.flow.emptyFlow
import org.junit.Assert.assertEquals
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * The dashboard of a base station: which rocket each board that it hears is in,
 * by this phone's list.  And that of boards that are connected directly, beside
 * it or beside each other: their rockets, and whose settings a line opens.  iOS
 * twin: `BoardScreensTests`.
 */
@RunWith(AndroidJUnit4::class)
class FleetDashboardScreenTest : BoardTestBench() {

    private lateinit var station: Board

    /** The base station is the one board connected. */
    @Before fun connect() {
        // How long ago a rocket was heard, the screen reads off the phone's clock.
        nowMs = System.currentTimeMillis()
        station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation(NETWORK)
    }

    private fun fleetOfTheStation() = fleetOf(station)

    /** These are the ones connected. */
    private fun fleetOf(vararg boards: Board): FleetManager<DeviceSession> {
        val connected = boards.associateBy { it.unitId }
        val fleet = FleetManager(
            scope,
            scanner = object : BleScanner {
                override fun advertisements() = emptyFlow<BleAdvertisement>()
            },
            transportFactory = object : TransportFactory {
                override fun create(deviceId: String, autoConnect: Boolean) = connected.getValue(deviceId).device.transport
            },
            sessionFactory = object : FleetSessionFactory<DeviceSession> {
                override fun create(
                    deviceId: String, advertisedName: String, generation: Int, transport: BleTransport,
                    initialDeviceType: BleDeviceType, seedFocusRocket: Int?,
                ) = connected.getValue(deviceId).session

                override fun close(session: DeviceSession) = Unit
            },
            knownDevices = known,
        )
        connected.keys.forEach(fleet::connect)
        return fleet
    }

    private fun showFleet() {
        val fleet = fleetOfTheStation()
        show { FleetDashboardContent(fleet, store, station.device, phoneLocation = null, deviceContent = { _, _ -> }) }
    }

    /** The boards whose settings were opened. */
    private val opened = mutableListOf<String>()

    /** With their cards; the tools and the gear are those of the [active] one. */
    private fun showDashboardOf(active: Board, vararg beside: Board) {
        val fleet = fleetOf(active, *beside)
        show {
            DashboardScreen(
                fleet, active.device, onDisconnect = {}, syncer = syncer, profileStore = store,
                onOpenSettings = { opened += it },
            )
        }
    }

    /** What is said of the rockets the boards are in, from the top. */
    private fun rockets(): List<String> {
        compose.waitForIdle()
        // A header that can be tapped is one node with all its texts, but for this tree.
        return compose.onAllNodesWithText("Current Rocket", substring = true, useUnmergedTree = true)
            .fetchSemanticsNodes()
            .map { it.config[SemanticsProperties.Text].single().text.removePrefix("Current Rocket: ") }
    }

    /** The strip says it of the board its radio follows, which alone has no header. */
    @Test
    fun aBoardHeardOverTheRadio_isShownWithItsRocket() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        station.hears(boardId = 1, name = "Bench 1")
        showFleet()
        assertEquals(listOf("Unassigned"), rockets())
        rocket("Atlas", board = "BOARD1")
        assertEquals(listOf("Atlas"), rockets())

        // Of two each has a header. This phone has never had the second one.
        station.hears(boardId = 2, name = "Bench 2")
        assertEquals(listOf("Atlas", "Atlas"), rockets())
        knows("BOARD2", "Bench 2", fcBoard = "M2", boardId = 2)
        assertEquals(listOf("Atlas", "Atlas", "Unassigned"), rockets())
        rocket("Borealis", board = "BOARD2")
        assertEquals(listOf("Atlas", "Atlas", "Borealis"), rockets())
    }

    /** Its card says it, and leads to the picker; its header does once that is closed. */
    @Test
    fun theSectionOfABoardConnectedDirectly_saysItsRocketAlsoWhenItIsCollapsed() {
        rocket("Atlas", board = "BOARD1")
        val (first, second) = listOf("BOARD1", "BOARD2").map { id -> Board(id).also { it.reports() } }
        showDashboardOf(first, second)
        assertEquals(listOf("Atlas ›", "Unassigned ›"), rockets())
        compose.onAllNodesWithContentDescription("Collapse").onFirst().performScrollTo().performClick()
        assertEquals(listOf("Atlas", "Unassigned ›"), rockets())
        compose.onNodeWithContentDescription("Collapse").performScrollTo().performClick()
        assertEquals(listOf("Atlas", "Unassigned"), rockets())
        store.moveBoard("BOARD2", rocket("Borealis"))
        assertEquals(listOf("Atlas", "Borealis"), rockets())
        compose.onAllNodesWithContentDescription("Expand").onFirst().performScrollTo().performClick()
        assertEquals(listOf("Atlas ›", "Borealis"), rockets())
    }

    /** On a narrow phone: a long name wraps beside the speaker, and the line under the header goes on below. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w320dp-h640dp", fontScale = 2f)
    fun theLargestText_cutsNothingOffACollapsedSection() {
        val (first, second) = listOf("BOARD1" to "Backup Beetle 2", "BOARD2" to "Main Mantis").map { (id, name) ->
            Board(id).also { it.reports() }.also { it.saysItIs(name, fcBoard = "V10") }
        }
        showDashboardOf(first, second)
        repeat(2) { compose.onAllNodesWithContentDescription("Collapse").onFirst().performScrollTo().performClick() }
        val speakers = compose.onAllNodesWithContentDescription("Voice callouts follow this rocket", useUnmergedTree = true)
        assertEquals(listOf(14, 14), speakers.fetchSemanticsNodes().map { it.size.width })
        assertEquals(emptyList<String>(), compose.cut())
    }

    /** On a narrow phone, over the radio and beside it; and of a rocket that has landed, with all that a board can say. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w320dp-h640dp", fontScale = 2f)
    fun theLargestText_cutsNothingOffTheDashboard() {
        station.hears(boardId = 1, name = "Main Mantis")
        showDashboardOf(station, Board("BOARD2").also { it.reports() })
        assertEquals(emptyList<String>(), compose.cut())

        val landed = TelemetryData.decode(
            """{"st":"LANDED","fs":255,"nsat":18,"lat":33.712345,"lon":-118.412345,"h":89478485,"gi":2,"mo":2,"slrm":95}""",
        )!!
        for (relayed in listOf(false, true)) {
            show {
                TinkerRocketTheme {
                    Column(Modifier.verticalScroll(rememberScrollState()).padding(16.dp)) {
                        RocketTelemetryCards(
                            landed, relayed, TelemetryData.DataStatus.LIVE, bleRssi = null,
                            directOrientationName = "+X, clocked 90°", directGnssReceiver = "mosaic-G5",
                        )
                        RocketStatusCards(landed, relayed, TelemetryData.DataStatus.LIVE, dataAgeMs = 0)
                    }
                }
            }
            assertEquals("relayed: $relayed", emptyList<String>(), compose.cut())
        }
    }

    /** The dashboard's gear is the active device's, which is the base station. */
    @Test
    fun aLineAboutABoardConnectedDirectly_opensThatBoardsSettings() {
        val board = Board("BOARD1").also { it.reports(); it.isNotReady() }
        showDashboardOf(station, board)
        for (line in listOf("LoRa off — no telemetry downlink", "Not calibrated: gyro")) {
            compose.onNodeWithText(line, substring = true).performScrollTo().performClick()
            assertEquals(line, listOf("BOARD1"), opened)
            opened.clear()
        }
    }

    /** The strip and the units bar name the first one, and with two of them each has a header. */
    @Test
    fun aBoardThatHasSentNoName_isCalledAsInMyDevices() {
        station.hears(boardId = 1, name = "")
        showFleet()
        assertEquals(2, count("Board ID 1"))
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        assertEquals(listOf(2, 0), listOf("Bench 1", "Board ID 1").map(::count))

        station.hears(boardId = 2, name = "")
        assertEquals(listOf(3, 2), listOf("Bench 1", "Board ID 2").map(::count))
        station.hears(boardId = 1, name = "Booster")
        station.hears(boardId = 2, name = "Sustainer")
        assertEquals(listOf(3, 2, 0, 0), listOf("Booster", "Sustainer", "Bench 1", "Board ID 2").map(::count))
    }

    /** With the clock held still there is only that frame: no other name stands there first. */
    @Test
    fun aBoardThatHasSentNoName_isCalledSoInTheFirstFrame() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        for (boardId in listOf(1, 2)) station.hears(boardId, name = "")
        compose.mainClock.autoAdvance = false
        showFleet()
        assertEquals(listOf(3, 0, 2), listOf("Bench 1", "Board ID 1", "Board ID 2").map(::count))
    }

    /** As the dashboard names it, from the first frame on. */
    @Test
    fun onTheMap_aBoardThatHasSentNoName_isCalledAsInMyDevices() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        val fleet = fleetOfTheStation()
        for (boardId in listOf(1, 2)) {
            station.hears(boardId, name = "")
            fleet.recordRocketFix(
                TelemetryData(latitude = 19.1, longitude = -155.0, numSats = 9), RocketKey(NETWORK, boardId),
            )
        }
        val shown = mutableListOf<List<String>>()
        show { shown += rememberRocketMapPins(fleet, station.session).map { it.title } }
        assertEquals(setOf(listOf("Bench 1", "Board ID 2")), shown.toSet())
        known.setName("Bench 9", "BOARD1", pusher = null)
        compose.waitForIdle()
        assertEquals(listOf("Bench 9", "Board ID 2"), shown.last())
    }

    /** Of two boards with one board ID it is the one with the name; with neither's, nobody knows which. */
    @Test
    fun ofTwoBoardsWithOneId_itIsTheOneWithTheName() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        knows("BOARD2", "Bench 2", fcBoard = "V10")
        rocket("Atlas", board = "BOARD1")
        rocket("Borealis", board = "BOARD2")
        station.hears(boardId = 1, name = "Bench 2")
        showFleet()
        assertEquals(listOf("Borealis"), rockets())
        station.hears(boardId = 1, name = "Bench 3")
        assertEquals(emptyList<String>(), rockets())
    }

    /**
     * Two of the user's boards on one ID, both switched on, take turns naming
     * it: neither's rocket is said, on the strip or in the header that is there
     * for the warning.  With one of them on it the other board is somebody
     * else's, and the line stays.
     */
    @Test
    fun whileTwoOfTheUsersBoardsShareAnId_noRocketIsSaid() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        rocket("Atlas", board = "BOARD1")
        station.hears(boardId = 1, name = "Bench 1", shared = true)
        showFleet()
        assertEquals(listOf("Atlas", "Atlas"), rockets())

        knows("BOARD2", "Bench 2", fcBoard = "V10")
        rocket("Borealis", board = "BOARD2")
        for (name in listOf("Bench 1", "Bench 2")) {
            station.hears(boardId = 1, name = name, shared = true)
            assertEquals(name, emptyList<String>(), rockets())
            assertEquals(1, count("Two boards may be using board ID 1", substring = true))
        }
        station.hears(boardId = 1, name = "Bench 2")
        assertEquals("it is one board again, and the header is gone", listOf("Borealis"), rockets())
    }

    /** A header goes by its own board's flag, not by that of the board the base station follows. */
    @Test
    fun aHeader_goesByItsOwnBoardId() {
        // Two of the user's boards are on either ID.
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        knows("BOARD2", "Bench 2", fcBoard = "V10")
        knows("BOARD3", "Bench 3", fcBoard = "V10", boardId = 3)
        knows("BOARD4", "Bench 4", fcBoard = "V10", boardId = 3)
        rocket("Atlas", board = "BOARD1")
        rocket("Comet", board = "BOARD3")
        station.hears(boardId = 1, name = "Bench 1", shared = true)
        station.hears(boardId = 3, name = "Bench 3")
        showFleet()
        assertEquals("the followed ID is shared", listOf("Comet"), rockets())

        station.hears(boardId = 1, name = "Bench 1")
        station.hears(boardId = 3, name = "Bench 3", shared = true)
        assertEquals("the other one is", listOf("Atlas", "Atlas"), rockets())
    }

    /** An older base station does not say that an ID is shared: the names it relays do. */
    @Test
    fun whileTheNameAlternates_noRocketIsSaid() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        knows("BOARD2", "Bench 2", fcBoard = "V10")
        rocket("Atlas", board = "BOARD1")
        rocket("Borealis", board = "BOARD2")
        showFleet()
        // The dashboard asks by the phone's clock how long ago that was.
        nowMs = System.currentTimeMillis()
        station.hears(boardId = 1, name = "Bench 1")
        assertEquals(listOf("Atlas"), rockets())
        station.hears(boardId = 1, name = "Bench 2")
        station.hears(boardId = 1, name = "Bench 1")
        assertEquals(emptyList<String>(), rockets())
    }
}
