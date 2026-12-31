package com.tinkerbug.tinkerrocket.app

import android.app.Application
import android.content.Intent
import android.net.Uri
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.doubleClick
import androidx.compose.ui.test.onAllNodesWithTag
import androidx.compose.ui.test.onNodeWithTag
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performTouchInput
import androidx.compose.ui.test.pinch
import androidx.compose.ui.test.swipe
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.session.UnitSystem
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Shadows.shadowOf
import org.robolectric.annotation.Config

/**
 * A saved flight's chart and path, and sharing several flights (#2157, T08-S13,
 * T08-S14, C5). What the chart marks and how it writes a value is
 * FlightTimelineTest's.
 */
@RunWith(AndroidJUnit4::class)
@Config(qualifiers = "w411dp-h891dp")
class FlightChartScreenTest : BoardTestBench() {

    private val context = ApplicationProvider.getApplicationContext<Application>()

    @Before fun files() = installFileProvider(context)

    @After fun forget() {
        FlightCache.binDir(context).deleteRecursively()
        FlightCache.csvDir(context).deleteRecursively()
        FlightCache.sharesDir(context).deleteRecursively()
    }

    /** 100 m up, 8 s after launch, flown on [board]. */
    private fun save(name: String, board: String = "M3", landed: Boolean = true): FlightCache.SavedFlight {
        FlightCache.binFileFor(context, name).writeText("log")
        FlightCache.csvFileFor(context, name).writeText(
            """
            Time (ms),Pressure Altitude (m),Roll (deg; body-Z azimuth),Roll Command (deg),EKF Ticks,Launch Flag,Apogee Flag (Master),Latitude (deg),Longitude (deg)
            0,0,0,0,0,0,0,40.1,-74.1
            4000,0,0,0,0,1,0,40.1,-74.1
            12000,100,0,0,0,1,1,40.1,-74.1
            """.trimIndent(),
        )
        FlightCache.summaryFileFor(context, name).writeText(
            """{"summary_version":2,"max_altitude_m":100,"landing":{"lat":40.164854,"lon":-74.081162,"landed":$landed},
               "source":{"fc_board":"$board"}}""",
        )
        return FlightCache.savedFlight(context, name)!!
    }

    private fun showChart(flight: FlightCache.SavedFlight) {
        show {
            CompositionLocalProvider(LocalUnitSystem provides UnitSystem.IMPERIAL) { FlightChartScreen(flight, onBack = {}) }
        }
        compose.waitUntil(20_000) { compose.onAllNodesWithTag("flightChart").fetchSemanticsNodes().isNotEmpty() }
    }

    @Test
    fun aHeldFinger_readsTheTimeFromLaunch_andTheValueInTheChosenUnits() {
        showChart(save("flight_20261214_142530.bin"))
        assertEquals(1, count("Events"))
        compose.onNodeWithTag("flightChart").performTouchInput { down(Offset(width - 1f, height / 2f)) }
        compose.mainClock.advanceTimeBy(1_000)
        assertEquals(1, count("T+8.0 s"))
        assertEquals(1, count("Pressure Altitude 328.1 ft"))
        // Along to the start of the log, on the pad.
        compose.onNodeWithTag("flightChart").performTouchInput { moveTo(Offset(1f, height / 2f)) }
        assertEquals(1, count("T-4.0 s"))
        compose.onNodeWithTag("flightChart").performTouchInput { up() }
        assertEquals(0, count("T-4.0 s"))
    }

    /** The hold must not keep a pinch, a slide or a double tap from the chart. */
    @Test
    fun pinchSlideAndDoubleTap_stillZoomMoveAndReset() {
        showChart(save("flight_20261214_142530.bin"))
        val chart = compose.onNodeWithTag("flightChart")
        fun range() = compose.onNodeWithText("🔍", substring = true).fetchSemanticsNode()
            .config[SemanticsProperties.Text].joinToString { it.text }

        chart.performTouchInput { pinch(center - Offset(40f, 0f), center - Offset(150f, 0f), center + Offset(40f, 0f), center + Offset(150f, 0f)) }
        assertEquals(1, count("Reset"))
        val zoomed = range()
        chart.performTouchInput { swipe(center, center + Offset(100f, 0f), durationMillis = 100) }
        assertNotEquals(zoomed, range())
        chart.performTouchInput { doubleClick() }
        assertEquals(0, count("Reset"))
    }

    /** A Beetle has no fins to command, and its filter's counters are for development. */
    @Test
    fun theColumns_areThoseOfTheBoardThatFlew() {
        showChart(save("flight_20261214_142530.bin", board = "M3"))
        compose.onNodeWithText("Columns").performClick()
        assertEquals(1, count("Roll"))
        assertEquals(0, count("Roll Command"))
        assertEquals(0, count("EKF Ticks"))
    }

    @Test
    fun aBoardWithFins_offersWhatTheyWereToldToDo_inTheDevEdition() {
        showChart(save("flight_20261214_142530.bin", board = "V10"))
        compose.onNodeWithText("Columns").performClick()
        assertEquals(if (currentEdition == AppEdition.DEV) 1 else 0, count("Roll Command"))
    }

    @Test
    fun thePath_saysWhereTheRocketIs() {
        showChart(save("flight_20261214_142530.bin", landed = false))
        compose.onNodeWithText("Path").performClick()
        assertEquals(1, count("Last Logged Position"))
        assertEquals(1, count("40.164854, -74.081162"))
        assertEquals(1, count("Copy"))
    }

    // ── Several at once ─────────────────────────────────────────────────

    @Test
    fun severalFlights_shareInOneAction() {
        save("flight_20261214_142530.bin")
        save("flight_20261213_142530.bin")
        save("flight_20261212_142530.bin")
        show { SavedFlightsScreen(onBack = {}) }
        compose.onNodeWithText("Select").performClick()
        for (name in listOf("flight_20261214_142530.bin", "flight_20261212_142530.bin")) {
            compose.onNodeWithText(FlightCache.savedFlight(context, name)!!.title).performClick()
        }
        compose.onNodeWithText("Share (2)").performClick()

        val chooser = shadowOf(context).nextStartedActivity
        @Suppress("DEPRECATION")
        val send = chooser.getParcelableExtra<Intent>(Intent.EXTRA_INTENT)!!
        @Suppress("DEPRECATION")
        val files = send.getParcelableArrayListExtra<Uri>(Intent.EXTRA_STREAM)!!.map { it.lastPathSegment!!.substringAfterLast("/") }
        // #2210: each rocket's flight as one flight file.
        assertEquals(Intent.ACTION_SEND_MULTIPLE, send.action)
        assertEquals(listOf("14", "12").map { day -> "flight_202612${day}_142530.trflight" }, files)
        assertNull(shadowOf(context).nextStartedActivity)
    }

    /** The rockets of one base station log share its .bin and its summary. */
    @Test
    fun aFile_isSharedOnce() {
        val name = "lora_20261214_142000.bin"
        FlightCache.binFileFor(context, name).writeText("log")
        FlightCache.summaryFileFor(context, name).writeText("{}")
        for (n in listOf("lora_20261214_142000", "lora_20261214_142000_rocket1", "lora_20261214_142000_rocket2")) {
            FlightCache.csvFileFor(context, "$n.bin").writeText("csv")
        }
        val flights = FlightCache.listSavedFlights(context)
        assertEquals(3, flights.size)
        assertEquals(
            listOf(
                "lora_20261214_142000.bin", "lora_20261214_142000.csv", "lora_20261214_142000.json",
                "lora_20261214_142000_rocket1.csv", "lora_20261214_142000_rocket2.csv",
            ),
            FlightCache.files(context, flights).map { it.name },
        )
    }

    @Test
    fun selectAll_thenDelete_asksOnceForAllOfThem() {
        save("flight_20261214_142530.bin")
        save("flight_20261213_142530.bin")
        show { SavedFlightsScreen(onBack = {}) }
        compose.onNodeWithText("Select").performClick()
        compose.onNodeWithText("Select all").performClick()
        compose.onNodeWithText("Delete (2)").performClick()
        assertEquals(1, count("Delete 2 Flights?"))
        compose.onNodeWithText("Delete").performClick()
        assertEquals(emptyList<FlightCache.SavedFlight>(), FlightCache.listSavedFlights(context))
        assertEquals(0, count("Select"))
    }
}
