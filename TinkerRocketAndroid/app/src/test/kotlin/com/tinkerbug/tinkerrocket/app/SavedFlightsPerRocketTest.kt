package com.tinkerbug.tinkerrocket.app

import android.app.Application
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.BsLogCsvGenerator
import com.tinkerbug.tinkerrocket.protocol.FlightSummary
import com.tinkerbug.tinkerrocket.session.UnitSystem
import java.io.File
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith

/**
 * #1676 item 8: a base-station log that holds several rockets is cached as the
 * combined CSV plus one CSV per rocket, listed under the log in Saved Flights
 * as "… · Rocket N", with iOS's delete rules (BSLogPerRocketTests' cache
 * cases). The rendering itself is core's BsLogPerRocketTest; here the CSVs are
 * stand-ins, since the cache only stores and names them.
 */
@RunWith(AndroidJUnit4::class)
class SavedFlightsPerRocketTest {

    private val context = ApplicationProvider.getApplicationContext<Application>()

    @Before
    fun clean() {
        FlightCache.binDir(context).deleteRecursively()
        FlightCache.csvDir(context).deleteRecursively()
    }

    private fun rendered(vararg rockets: Int) = BsLogCsvGenerator.Rendered(
        combined = "combined ${rockets.joinToString()}\n",
        byRocket = rockets.map { BsLogCsvGenerator.RocketCsv(it, "rocket $it\n") },
        // As this app writes it: a summary from before #2210 is read again from the log.
        summaryJson = rockets.joinToString(
            prefix = "{\"summary_version\":${FlightSummary.CURRENT_VERSION},\"flights\":[", postfix = "]}",
        ) {
            "{\"rocket_id\":$it,\"max_altitude_m\":${it * 100}}"
        },
    )

    /**
     * The download path's order: the .bin first, then the renderings, each a
     * moment later. [at] is the download's time, in whole seconds so the
     * file system keeps it.
     */
    private fun download(name: String, r: BsLogCsvGenerator.Rendered, at: Long): Int {
        FlightCache.binFileFor(context, name).apply { writeBytes(ByteArray(4096)) }.setLastModified(at)
        val n = FlightCache.cacheBaseStationCsvs(context, name, r)
        FlightCache.csvFileFor(context, name).setLastModified(at)
        FlightCache.csvDir(context).listFiles()!!
            .filter { it.name.startsWith(name.removeSuffix(".bin") + "_rocket") }
            .forEach { it.setLastModified(at + 2_000) }
        return n
    }

    private fun csvNames(): List<String> =
        FlightCache.csvDir(context).listFiles()!!.map(File::getName).filter { it.endsWith(".csv") }.sorted()

    @Test
    fun threeRocketLog_listsTheCombinedThenOneEntryPerRocket() {
        assertEquals(3, download("lora_20261024_101500.bin", rendered(1, 2, 3), at = 1_800_000_000_000L))

        val flights = FlightCache.listSavedFlights(context)
        assertEquals(
            listOf(
                "lora_20261024_101500",
                "lora_20261024_101500 · Rocket 1",
                "lora_20261024_101500 · Rocket 2",
                "lora_20261024_101500 · Rocket 3",
            ),
            flights.map { it.displayName },
        )
        assertEquals(listOf(null, 1, 2, 3), flights.map { it.bsLogRocketId })
        assertEquals("rocket 2\n", flights[2].csv!!.readText())

        // All share the one .bin, so each rides the Share sheet with it…
        val bin = flights[0].bin
        assertNotNull(bin)
        assertTrue(flights.all { it.bin == bin })
        // …but a rocket's size is its own CSV's, not the whole log's.
        assertEquals(4096L, flights[0].sizeBytes)
        assertEquals("rocket 2\n".length.toLong(), flights[2].sizeBytes)
    }

    /** The log's summary has every flight heard; each rocket's entry its own (T08-S12). */
    @Test
    fun theFlightsHeard_areSavedWithTheLog() {
        download("lora_20261024_101500.bin", rendered(1, 2, 3), at = 1_800_000_000_000L)
        val flights = FlightCache.listSavedFlights(context)
        assertEquals(
            listOf(listOf(1, 2, 3), listOf(1), listOf(2), listOf(3)),
            flights.map { f -> f.radioFlights?.map { it.rocketId } },
        )
        assertFalse(flights.any { it.needsNewSummary })
        assertEquals("3 flights heard", flights[0].headline(UnitSystem.METRIC))
        assertEquals("Max Altitude 200 m", flights[2].headline(UnitSystem.METRIC))
        FlightCache.deleteSavedFlight(context, flights[0])
        assertEquals("the summary goes with its log", 0, FlightCache.csvDir(context).listFiles()!!.size)
    }

    @Test
    fun singleRocketLog_getsNoSplit() {
        assertEquals(0, download("lora_20261024_101500.bin", rendered(1), at = 1_800_000_000_000L))
        assertEquals(listOf("lora_20261024_101500"), FlightCache.listSavedFlights(context).map { it.displayName })
        assertEquals(listOf("lora_20261024_101500.csv"), csvNames())
    }

    @Test
    fun redownload_dropsSplitsTheLogNoLongerHas() {
        download("lora_20261024_101500.bin", rendered(1, 2, 3), at = 1_800_000_000_000L)
        download("lora_20261024_101500.bin", rendered(1, 3), at = 1_800_000_010_000L)
        assertEquals(
            listOf("lora_20261024_101500.csv", "lora_20261024_101500_rocket1.csv", "lora_20261024_101500_rocket3.csv"),
            csvNames(),
        )
        download("lora_20261024_101500.bin", rendered(2), at = 1_800_000_020_000L)
        assertEquals(listOf("lora_20261024_101500.csv"), csvNames())
    }

    /** Newest log first, each with its rockets right under it, in rocket order. */
    @Test
    fun twoLogs_eachKeepsItsRocketsUnderIt() {
        download("lora_20261024_101500.bin", rendered(3, 1), at = 1_800_000_000_000L)
        download("lora_20261024_120000.bin", rendered(2, 1), at = 1_800_000_100_000L)
        assertEquals(
            listOf(
                "lora_20261024_120000",
                "lora_20261024_120000 · Rocket 1",
                "lora_20261024_120000 · Rocket 2",
                "lora_20261024_101500",
                "lora_20261024_101500 · Rocket 1",
                "lora_20261024_101500 · Rocket 3",
            ),
            FlightCache.listSavedFlights(context).map { it.displayName },
        )
    }

    @Test
    fun deletingOneRocket_keepsTheSharedLog() {
        download("lora_20261024_101500.bin", rendered(1, 2, 3), at = 1_800_000_000_000L)
        val split = FlightCache.listSavedFlights(context).first { it.bsLogRocketId == 2 }

        FlightCache.deleteSavedFlight(context, split)

        val left = FlightCache.listSavedFlights(context)
        assertEquals(listOf(1, 3), left.mapNotNull { it.bsLogRocketId })
        assertTrue("the combined CSV stays", left.first { it.bsLogRocketId == null }.hasCsv)
        assertTrue(
            "the .bin belongs to every rocket in it",
            FlightCache.binFileFor(context, "lora_20261024_101500.bin").exists(),
        )
    }

    @Test
    fun deletingTheCombinedLog_takesItsRocketsWithIt() {
        download("lora_20261024_101500.bin", rendered(1, 2, 3), at = 1_800_000_000_000L)
        download("lora_20261024_120000.bin", rendered(1, 2, 3), at = 1_800_000_100_000L)
        val combined = FlightCache.listSavedFlights(context).first { it.name == "lora_20261024_101500.bin" }

        FlightCache.deleteSavedFlight(context, combined)

        val left = FlightCache.listSavedFlights(context).map { it.displayName }
        assertFalse(left.any { it.startsWith("lora_20261024_101500") })
        assertEquals("the other log and its three rockets are untouched", 4, left.size)
        assertFalse(FlightCache.binFileFor(context, "lora_20261024_101500.bin").exists())
    }

    /** A rocket flight is not a base-station log: nothing of its name is split. */
    @Test
    fun aRocketFlight_listsAndDeletesAsBefore() {
        download("lora_20261024_101500.bin", rendered(1, 2), at = 1_800_000_000_000L)
        FlightCache.binFileFor(context, "flight_20261024_110000.bin").writeText("flight")
        FlightCache.csvFileFor(context, "flight_20261024_110000.bin").writeText("t\n0\n")
        val flight = FlightCache.listSavedFlights(context).first { it.name == "flight_20261024_110000.bin" }
        assertEquals(null, flight.bsLogRocketId)

        FlightCache.deleteSavedFlight(context, flight)

        assertEquals(
            listOf("lora_20261024_101500.csv", "lora_20261024_101500_rocket1.csv", "lora_20261024_101500_rocket2.csv"),
            csvNames(),
        )
    }
}
