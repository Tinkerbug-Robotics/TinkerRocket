package com.tinkerbug.tinkerrocket.app

import android.app.Application
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.onAllNodesWithContentDescription
import androidx.compose.ui.test.onAllNodesWithTag
import androidx.compose.ui.test.onFirst
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.FilesText
import com.tinkerbug.tinkerrocket.session.JointDownload
import java.io.File
import kotlinx.coroutines.launch
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config

/**
 * One download for both logs (#2210): with a rocket and a base station both
 * connected, Download on a rocket's flight gets the base station's log of it
 * first, then the flight. The picking and the paging are tested in
 * :core:session (JointDownloadTest, BaseLogFetchTest), where the 5 s a silent
 * base station is given is counted too. iOS twin: JointDownloadFlowTests.
 */
@RunWith(AndroidJUnit4::class)
@Config(qualifiers = "w411dp-h891dp")   // a phone's: the list needs the room
class JointDownloadScreenTest : BoardTestBench() {

    private val context = ApplicationProvider.getApplicationContext<Application>()

    @After fun forget() {
        DownloadFailures.clear()
        FlightCache.binDir(context).deleteRecursively()
        FlightCache.csvDir(context).deleteRecursively()
    }

    private companion object {
        /** RSS_FLAG_HEARS_LAUNCH of a storage frame. */
        const val HEARS_LAUNCH = 0x08
        const val FLIGHT = "flight_20261230_101500.bin"
        const val LOG = "lora_20261230_100000.bin"

        /** A log from the day before: too old to be of [FLIGHT]. */
        const val OLD_LOG = "lora_20261229_090000.bin"
    }

    /** A file the firmware's own packers made. */
    private fun fixture(path: String): ByteArray =
        File(System.getProperty("tr.appBehaviorFixtures")!!).resolveSibling(path).readBytes()

    private fun aRocketListing(files: String = """[{"name":"$FLIGHT","size":2000}]"""): Board {
        val rocket = Board("ROCKET1")
        rocket.reports()
        rocket.storage(HEARS_LAUNCH)
        rocket.lists(files)
        return rocket
    }

    private fun aBaseStation(unitId: String = "BASE1"): Board {
        val station = Board(unitId, BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation()
        return station
    }

    private var warningColor = Color.Unspecified

    /** [board]'s Files screen, with the base station the fleet says can have heard it. */
    private fun showFiles(board: Board, station: Board?) = show {
        warningColor = TrTheme.colors.statusWarn
        FilesScreen(board.device, scope, baseStation = station?.device)
    }

    /** The pages of its list [this] board was asked for. */
    private fun Board.pagesAskedFor(): List<Int> = sent(BleCommandId.FILE_LIST).map { it[1].toInt() }

    /** The files [this] board was asked to send. */
    private fun Board.filesAskedFor(): List<String> =
        sent(BleCommandId.FILE_DOWNLOAD).map { String(it.drop(1).toByteArray()) }

    private fun note(outcome: JointDownload.Outcome): String = JointDownload.text(outcome)!!

    /** How many of the things that are only said of a base station's log are on the page. */
    private fun notes(): Int = JointDownload.Outcome.entries.mapNotNull(JointDownload::text).sumOf { count(it) }

    private fun marks(): Int {
        compose.waitForIdle()
        return compose.onAllNodesWithTag(GETTING_BASE_LOG_TAG).fetchSemanticsNodes().size
    }

    /** The words before and during, and what is off while the log comes; then the flight, and what came of the log. */
    @Test
    fun withABaseStation_itsLogComesFirst() {
        val rocket = aRocketListing("""[{"name":"$FLIGHT","size":2000},{"name":"flight_20261228_080000.bin","size":2000}]""")
        val station = aBaseStation()
        showFiles(rocket, station)
        assertEquals(1, count(JointDownload.BEFORE))
        assertEquals(0, count(FilesText.cannotStop(baseStation = false, started = false)))
        compose.onNodeWithText("Select").assertIsEnabled()

        compose.onAllNodesWithContentDescription("Download").onFirst().performClick()
        assertEquals("the base station's list, once", listOf(0), station.pagesAskedFor())
        assertEquals("not the flight yet", emptyList<String>(), rocket.filesAskedFor())
        assertEquals(1, count(JointDownload.GETTING))
        assertEquals(0, count(JointDownload.BEFORE))
        assertEquals("that row's progress mark", 1, marks())
        // The other row's Download, and both rows' Delete.
        compose.onNodeWithContentDescription("Download").assertIsNotEnabled()
        compose.onAllNodesWithContentDescription("Delete").fetchSemanticsNodes().let { assertEquals(2, it.size) }
        repeat(2) { compose.onAllNodesWithContentDescription("Delete")[it].assertIsNotEnabled() }
        compose.onNodeWithText("Select").assertIsNotEnabled()

        // It has no log of that flight.
        station.lists("""[{"name":"$OLD_LOG","size":900}]""")
        compose.waitForIdle()
        assertEquals(emptyList<String>(), station.filesAskedFor())
        assertEquals("then the flight", listOf(FLIGHT), rocket.filesAskedFor())
        assertEquals(0, count(JointDownload.GETTING))
        assertEquals(0, marks())
        assertEquals(1, count(note(JointDownload.Outcome.NO_LOG)))
        assertEquals(
            warningColor,
            compose.onNodeWithText(note(JointDownload.Outcome.NO_LOG), useUnmergedTree = true).color(),
        )

        // It is kept for as long as the screen is open.
        rocket.sendsPiece(0)
        rocket.givesUp()
        compose.waitForIdle()
        assertEquals(1, count(note(JointDownload.Outcome.NO_LOG)))
        assertEquals(1, count(JointDownload.BEFORE))
    }

    /** The log is picked from the list, and on this phone before the flight is asked for. */
    @Test
    fun theLogIsSaved_beforeTheFlightIsAskedFor() {
        val log = fixture("wire/csv/bs_tiny.bin")
        val flight = fixture("wire/csv/tiny_flight.bin")
        val second = "flight_20261230_101700.bin"
        val rocket = aRocketListing(
            """[{"name":"$second","size":${flight.size}},{"name":"$FLIGHT","size":${flight.size}}]""",
        )
        val station = aBaseStation()
        val logs = """[{"name":"lora_20261230_113000.bin","size":900},{"name":"$LOG","size":${log.size}}]"""
        showFiles(rocket, station)

        compose.onAllNodesWithContentDescription("Download")[1].performClick()
        station.lists(logs)
        compose.waitForIdle()
        assertEquals("not the later one", listOf(LOG), station.filesAskedFor())
        assertEquals(emptyList<String>(), rocket.filesAskedFor())
        assertEquals(1, count(JointDownload.GETTING))
        assertEquals(1, marks())

        station.sendsFile(log)
        compose.waitUntil(20_000) { rocket.filesAskedFor().isNotEmpty() }
        assertEquals(listOf(FLIGHT), rocket.filesAskedFor())
        // As the base station's own Files screen keeps it, and knows it by.
        val kept = FlightCache.cachedName(context, LOG, "BASE1")
        assertTrue(FlightCache.isCachedComplete(context, kept, log.size.toLong()))
        assertTrue(FlightCache.summaryFileFor(context, kept).exists())
        assertEquals(0, count(JointDownload.GETTING))
        assertEquals("nothing needs saying", 0, notes())

        // The log this phone has is not asked for again with the next flight.
        rocket.sendsFile(flight)
        compose.waitUntil(20_000) { FlightCache.savedFlight(context, FlightCache.cachedName(context, FLIGHT, "ROCKET1"))?.source != null }
        compose.waitForIdle()
        compose.onNodeWithContentDescription("Download").performClick()
        assertEquals(listOf(0, 0), station.pagesAskedFor())
        station.lists(logs)
        compose.waitForIdle()
        assertEquals(listOf(LOG), station.filesAskedFor())
        assertEquals(listOf(FLIGHT, second), rocket.filesAskedFor())
        assertEquals(0, notes())
    }

    /** Nothing old enough on a full first page: the next one, and the first again for the base station's own screen. */
    @Test
    fun theNextPageIsAskedFor_andTheFirstAgainAfterwards() {
        val rocket = aRocketListing()
        val station = aBaseStation()
        showFiles(rocket, station)
        compose.onNodeWithContentDescription("Download").performClick()

        // As many as the link carries: a full page.
        val full = station.sent(BleCommandId.FILE_LIST).single().getOrNull(2)?.toInt() ?: 5
        station.lists((0 until full).joinToString(",", "[", "]") { """{"name":"lora_20261230_1${it}3000.bin","size":900}""" })
        compose.waitForIdle()
        assertEquals(listOf(0, 1), station.pagesAskedFor())
        assertEquals(emptyList<String>(), rocket.filesAskedFor())
        assertEquals(1, count(JointDownload.GETTING))

        station.lists("""[{"name":"$OLD_LOG","size":900}]""")
        compose.waitForIdle()
        assertEquals(listOf(0, 1, 0), station.pagesAskedFor())
        assertEquals(emptyList<String>(), station.filesAskedFor())
        assertEquals(listOf(FLIGHT), rocket.filesAskedFor())
        assertEquals(1, count(note(JointDownload.Outcome.NO_LOG)))
    }

    /** A link to the base station that drops while its log comes. */
    @Test
    fun aBaseStationWhoseLinkDrops_letsTheFlightGoOn() {
        val rocket = aRocketListing()
        val station = aBaseStation()
        showFiles(rocket, station)
        compose.onNodeWithContentDescription("Download").performClick()
        station.lists("""[{"name":"$LOG","size":878}]""")
        compose.waitForIdle()
        assertEquals(listOf(LOG), station.filesAskedFor())
        assertEquals(emptyList<String>(), rocket.filesAskedFor())

        station.drops()
        compose.waitUntil(20_000) { rocket.filesAskedFor().isNotEmpty() }
        assertEquals(listOf(FLIGHT), rocket.filesAskedFor())
        assertEquals(0, count(JointDownload.GETTING))
        assertEquals(1, count(note(JointDownload.Outcome.FAILED)))
    }

    /** Which log is of a flight is read off the time in its name. */
    @Test
    fun aFlightWithNoTime_comesAtOnce() {
        val rocket = aRocketListing("""[{"name":"flight_12.bin","size":2000}]""")
        val station = aBaseStation()
        showFiles(rocket, station)
        assertEquals(1, count(JointDownload.BEFORE))

        compose.onNodeWithContentDescription("Download").performClick()
        assertEquals("nothing to look for", emptyList<Int>(), station.pagesAskedFor())
        assertEquals(listOf("flight_12.bin"), rocket.filesAskedFor())
        assertEquals(0, count(JointDownload.GETTING))
        assertEquals(1, count(note(JointDownload.Outcome.CANNOT_TELL)))
    }

    /** A base station that is sending a file is not asked for another. */
    @Test
    fun aBusyBaseStation_isNotAsked() {
        val rocket = aRocketListing()
        val station = aBaseStation()
        scope.launch { station.session.downloadFile(OLD_LOG) }
        assertTrue(station.session.isBusyWithFile)
        showFiles(rocket, station)

        compose.onNodeWithContentDescription("Download").performClick()
        assertEquals(emptyList<Int>(), station.pagesAskedFor())
        assertEquals(listOf(OLD_LOG), station.filesAskedFor())
        assertEquals(listOf(FLIGHT), rocket.filesAskedFor())
        assertEquals(1, count(note(JointDownload.Outcome.FAILED)))
    }

    @Test
    fun withoutABaseStation_theFlightComesAtOnce_andTheOldWordsStand() {
        val rocket = aRocketListing()
        showFiles(rocket, null)
        assertEquals(1, count(FilesText.cannotStop(baseStation = false, started = false)))
        assertEquals(0, count(JointDownload.BEFORE))

        compose.onNodeWithContentDescription("Download").performClick()
        assertEquals(listOf(FLIGHT), rocket.filesAskedFor())
        assertEquals(0, count(JointDownload.GETTING))
        assertEquals(0, marks())
        assertEquals(0, notes())
    }

    @Test
    fun aBaseStationThatIsNotConnected_isNotAsked() {
        val rocket = aRocketListing()
        val station = aBaseStation()
        station.drops()
        assertFalse(station.session.isConnected.value)
        showFiles(rocket, station)
        assertEquals(1, count(FilesText.cannotStop(baseStation = false, started = false)))
        assertEquals(0, count(JointDownload.BEFORE))

        compose.onNodeWithContentDescription("Download").performClick()
        assertEquals(emptyList<Int>(), station.pagesAskedFor())
        assertEquals(listOf(FLIGHT), rocket.filesAskedFor())
        assertEquals(0, count(JointDownload.GETTING))
        assertEquals(0, notes())
    }

    /** A base station's logs are its own: no other base station is asked. */
    @Test
    fun onABaseStationsOwnScreen_nothingElseIsAsked() {
        val station = aBaseStation()
        val other = aBaseStation("BASE2")
        station.lists("""[{"name":"$LOG","size":878}]""")
        showFiles(station, other)
        assertEquals(1, count(FilesText.cannotStop(baseStation = true, started = false)))
        assertEquals(0, count(JointDownload.BEFORE))

        compose.onNodeWithContentDescription("Download").performClick()
        assertEquals(emptyList<Int>(), other.pagesAskedFor())
        assertEquals(listOf(LOG), station.filesAskedFor())
        assertEquals(0, count(JointDownload.GETTING))
    }
}
