package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onAllNodesWithContentDescription
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onLast
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.DownloadFailure
import com.tinkerbug.tinkerrocket.session.FilesEmptyState
import com.tinkerbug.tinkerrocket.session.FilesText
import java.io.File
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config

/**
 * What the Files page says of itself (#2157, T08-S1 to T08-S5). The words are
 * tested in :core:session (FilesTextTest). iOS twin: FileManagerViewTests.
 */
@RunWith(AndroidJUnit4::class)
@Config(qualifiers = "w411dp-h891dp")   // a phone's: the list needs the room
class FilesScreenTest : BoardTestBench() {

    private val context = ApplicationProvider.getApplicationContext<android.content.Context>()

    @After fun forget() {
        DownloadFailures.clear()
        FlightCache.binDir(context).deleteRecursively()
        FlightCache.csvDir(context).deleteRecursively()
    }

    private fun failure(reason: DownloadFailure, railOn: Boolean = true) =
        FilesText.failure(reason, baseStation = false, hasReceivedTelemetry = true, railOn = railOn, state = "READY")

    /** Flights are on the flight computer's side: with that off there are none to list. */
    @Test
    fun withTheFlightComputerOff_itSaysSo_andListsOnceItIsOn() {
        val board = Board("BOARD1")
        board.reports()
        board.telemetry(railOn = false)
        show { FilesScreen(board.device, scope) }
        assertEquals(1, count(FilesText.emptyTitle(FilesEmptyState.OFF, baseStation = false)))
        assertEquals(1, count(FilesText.emptyText(FilesEmptyState.OFF)!!))
        compose.onNodeWithText("Refresh").assertIsNotEnabled()
        val lists = board.sent(BleCommandId.FILE_LIST).size

        board.telemetry()
        board.storage(HEARS_LAUNCH)
        compose.waitForIdle()
        assertEquals(lists + 1, board.sent(BleCommandId.FILE_LIST).size)
        assertEquals(0, count(FilesText.emptyTitle(FilesEmptyState.OFF, baseStation = false)))
    }

    /** A base station has its own logs, and no flight computer. */
    @Test
    fun aBaseStation_isNeverOff() {
        val station = Board("BASE1", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation()
        station.telemetry(railOn = false)
        show { FilesScreen(station.device, scope) }
        assertEquals(1, count("No LoRa logs found"))
        assertEquals(0, count(FilesText.STORAGE_RULE))
    }

    @Test
    fun aDownload_showsHowFarItIs_andWhyItFailed() {
        val board = Board("BOARD1")
        board.reports()
        board.storage(HEARS_LAUNCH)
        board.lists("""[{"name":"flight.bin","size":4000000}]""")
        show { FilesScreen(board.device, scope) }
        assertEquals(1, count(FilesText.STORAGE_RULE))
        assertEquals(1, count("3.8 MB · about 2 min"))
        assertEquals(1, count(FilesText.cannotStop(baseStation = false, started = false)))
        compose.onNodeWithContentDescription("Download").performClick()
        board.sendsPiece(0)
        assertEquals(1, count("0.0 of 3.8 MB"))
        assertEquals(1, count(FilesText.cannotStop(baseStation = false, started = true)))

        board.givesUp()
        assertEquals(1, count(failure(DownloadFailure.STOPPED)))
        // The board stops it because its flight computer was switched off, and
        // says that a moment later.
        board.telemetry(railOn = false)
        assertEquals(1, count(failure(DownloadFailure.STOPPED, railOn = false)))
        board.telemetry()

        // The next one is on its way: what the last one ran into is over.
        compose.onNodeWithContentDescription("Download").performClick()
        assertEquals(0, count(failure(DownloadFailure.STOPPED)))
    }

    /**
     * #2210: a download writes down the flight ID the rocket lists the flight
     * with, for putting the flight together with the base station log that
     * heard it. The radio network is the one the log itself names.
     */
    @Test
    fun aDownload_keepsTheFlightIdTheRocketListsItWith() {
        // A short flight's log, packed by the firmware's own packers.
        val log = File(System.getProperty("tr.appBehaviorFixtures")!!).resolveSibling("wire/csv/tiny_flight.bin").readBytes()
        val board = Board("BOARD1")
        board.reports()
        board.saysItIs("Atlas", "V9", network = 3, boardId = 2)
        board.storage(HEARS_LAUNCH)
        board.lists("""[{"name":"flight_7.bin","size":${log.size},"fid":529}]""")
        show { FilesScreen(board.device, scope) }
        compose.onNodeWithContentDescription("Download").performClick()
        board.sendsFile(log)
        compose.waitUntil(20_000) { FlightCache.savedFlight(context, "flight_7.bin")?.source != null }

        val saved = FlightCache.savedFlight(context, "flight_7.bin")!!
        assertEquals(529, saved.source?.flightId)
        assertEquals("the log's own word on it", 7, saved.source?.networkId)
        assertEquals(listOf(529), saved.pairingFacts.flightIds)
    }

    /** The page closes when the connection drops, and says it when it is opened again. */
    @Test
    fun aDroppedConnection_isStillNamedOnTheNextOne() {
        val file = """[{"name":"flight_3.bin","size":2000}]"""
        val before = Board("a1cae150")
        before.reports()
        before.storage(HEARS_LAUNCH)
        before.lists(file)
        show { FilesScreen(before.device, scope) }
        compose.onNodeWithContentDescription("Download").performClick()
        before.sendsPiece(0)
        before.session.close()

        val after = Board("a1cae150")
        after.reports()
        after.lists(file)
        show { FilesScreen(after.device, scope) }
        assertEquals(1, count(failure(DownloadFailure.DROPPED)))
    }

    /** A flight that is only on the board is gone when it is deleted. */
    @Test
    fun aDelete_saysWhatIsNotOnThisPhone() {
        val board = Board("BOARD1")
        board.reports()
        board.storage(HEARS_LAUNCH)
        FlightCache.binFileFor(context, "flight_1.bin").writeBytes(ByteArray(2000))
        FlightCache.csvFileFor(context, "flight_1.bin").writeText("t\n0\n")
        board.lists("""[{"name":"flight_1.bin","size":2000},{"name":"flight_2.bin","size":2000}]""")
        show { FilesScreen(board.device, scope) }
        compose.onNodeWithText("Select").performClick()
        assertEquals(1, compose.onAllNodesWithContentDescription("Saved on this phone").fetchSemanticsNodes().size)
        compose.onNodeWithText("Select all").performClick()
        compose.onNodeWithText("Delete (2)").performClick()
        assertEquals(1, count(FilesText.delete("", listOf(true, false), baseStation = false)))
    }

    /**
     * T08-S7: a downloaded flight opens from the board's list, and the phone's
     * own flights are a tap away without disconnecting.
     */
    @Test
    fun aDownloadedFlight_opensFromItsRow() {
        val board = Board("BOARD1")
        board.reports()
        board.storage(HEARS_LAUNCH)
        FlightCache.binFileFor(context, "flight_1.bin").writeBytes(ByteArray(2000))
        FlightCache.csvFileFor(context, "flight_1.bin").writeText("t\n0\n")
        FlightCache.summaryFileFor(context, "flight_1.bin").writeText(
            """{"summary_version":4,"max_altitude_m":356.3,"max_speed_mps":97.9,"flight_time_s":74.95,
                "landing":{"lat":40.16485,"lon":-74.08116,"landed":true}}""",
        )
        board.lists("""[{"name":"flight_1.bin","size":2000}]""")
        show { FilesScreen(board.device, scope) }
        val headline = "Max Altitude 1169 ft · Max Speed 321 ft/s"
        compose.onNodeWithText(headline).performClick()
        for (text in listOf("Flight Summary", "1 min 15 s", "Landing", "40.164850, -74.081160")) assertEquals(text, 1, count(text))

        // Deleting it here leaves the board's copy, so the row offers it again.
        compose.onNodeWithText("Delete").performClick()
        compose.onAllNodesWithText("Delete").onLast().performClick()
        assertEquals(0, count(headline))
        assertEquals(1, compose.onAllNodesWithContentDescription("Download").fetchSemanticsNodes().size)

        compose.onNodeWithText(FilesText.SAVED_ON_PHONE).performClick()
        assertEquals(1, count("Saved Flights"))
    }

    /** T08-S5: that it happened stands in orange until the board is switched off. */
    @Test
    fun aBoardThatMadeRoom_saysThatItDeletedFlights() {
        val board = Board("BOARD1")
        board.reports()
        board.storage(HEARS_LAUNCH)
        show { FilesScreen(board.device, scope) }
        assertEquals(0, count(FilesText.STORAGE_DELETED))
        board.storage(HEARS_LAUNCH or MADE_ROOM)
        assertEquals(1, count(FilesText.STORAGE_DELETED))
    }

    private companion object {
        const val MADE_ROOM = 0x02
        const val HEARS_LAUNCH = 0x08
    }
}
