package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.onAllNodesWithText
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.BleAdvertisement
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleScanner
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FleetSessionFactory
import com.tinkerbug.tinkerrocket.session.TransportFactory
import kotlinx.coroutines.flow.emptyFlow
import org.junit.Assert.assertEquals
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The dashboard of a base station: which rocket each board that it hears is in,
 * by this phone's list.  iOS twin: `BoardScreensTests`.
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

    private fun showFleet() {
        val fleet = FleetManager(
            scope,
            scanner = object : BleScanner {
                override fun advertisements() = emptyFlow<BleAdvertisement>()
            },
            transportFactory = object : TransportFactory {
                override fun create(deviceId: String, autoConnect: Boolean) = station.device.transport
            },
            sessionFactory = object : FleetSessionFactory<DeviceSession> {
                override fun create(
                    deviceId: String, advertisedName: String, generation: Int, transport: BleTransport,
                    initialDeviceType: BleDeviceType, seedFocusRocket: Int?,
                ) = station.session

                override fun close(session: DeviceSession) = Unit
            },
            knownDevices = known,
        )
        fleet.connect(station.unitId)
        show { FleetDashboardContent(fleet, store, station.device, phoneLocation = null, deviceContent = { _, _ -> }) }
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
