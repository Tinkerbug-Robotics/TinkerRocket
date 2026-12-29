package com.tinkerbug.tinkerrocket.app

import android.app.Application
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import java.io.File
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith

/**
 * Two boards can both name a log `flight_3.bin` (a board without a phone time
 * sync numbers its own logs), and the cache used to key on that name alone:
 * the second download replaced the first board's flight, CSV and summary. The
 * cache name now carries the unit ID ("flight_3__a1cae150.bin"). Same cases as
 * iOS FlightCacheNamesTests.
 */
@RunWith(AndroidJUnit4::class)
class FlightCacheNamesTest {

    private val context = ApplicationProvider.getApplicationContext<Application>()

    @Before
    fun clean() {
        FlightCache.binDir(context).deleteRecursively()
        FlightCache.csvDir(context).deleteRecursively()
    }

    @Test
    fun rocketFlightsCarryTheUnitId() {
        assertEquals("flight_3__a1cae150.bin", FlightCache.cacheName("flight_3.bin", "a1cae150"))
        assertEquals(
            "flight_20261024_161431__a1cae150.bin",
            FlightCache.cacheName("flight_20261024_161431.bin", "a1cae150"),
        )
        assertEquals("flight_3__a1cae150.bin", FlightCache.cacheName("flight_3__a1cae150.bin", "a1cae150"))
    }

    @Test
    fun otherNamesAndUnknownUnitsKeepTheBoardsName() {
        assertEquals("lora_003.bin", FlightCache.cacheName("lora_003.bin", "a1cae150"))
        assertEquals("flight_3.bin", FlightCache.cacheName("flight_3.bin", ""))
        assertEquals("flight_3.bin", FlightCache.cacheName("flight_3.bin", "../x"))
    }

    @Test
    fun theUnitReadsBackOutOfTheName() {
        assertEquals("a1cae150", FlightCache.unitIdInCacheName("flight_3__a1cae150.bin"))
        assertNull(FlightCache.unitIdInCacheName("flight_20261024_161431.bin"))
    }

    /** The bug: the same board filename from two units. Both copies survive. */
    @Test
    fun twoBoardsSameNameBothKept() {
        val a = FlightCache.cacheName("flight_3.bin", "a1cae150")
        val b = FlightCache.cacheName("flight_3.bin", "9e8a1b2c")
        FlightCache.binFileFor(context, a).writeText("board A's flight")
        FlightCache.binFileFor(context, b).writeText("board B's flight, longer")
        FlightCache.csvFileFor(context, a).writeText("t\n0\n")
        FlightCache.csvFileFor(context, b).writeText("t\n0\n")
        assertEquals("board A's flight", FlightCache.binFileFor(context, a).readText())
        assertEquals("board B's flight, longer", FlightCache.binFileFor(context, b).readText())
        assertEquals(
            listOf("flight_3 · 9e8a1b2c", "flight_3 · a1cae150"),
            FlightCache.listSavedFlights(context).map { it.displayName }.sorted(),
        )
    }

    /**
     * A copy cached before unit IDs (the board's own name) still counts as this
     * unit's, unless its summary says another unit downloaded it.
     */
    @Test
    fun aLegacyCopyResolvesUnlessItIsAnotherUnits() {
        FlightCache.binFileFor(context, "flight_3.bin").writeText("old")
        FlightCache.csvFileFor(context, "flight_3.bin").writeText("t\n0\n")
        assertEquals("flight_3.bin", FlightCache.cachedName(context, "flight_3.bin", "a1cae150"))

        FlightCache.summaryFileFor(context, "flight_3.bin")
            .writeText("""{ "source" : { "unit_id" : "9e8a1b2c" } }""")
        assertEquals("flight_3.bin", FlightCache.cachedName(context, "flight_3.bin", "9e8a1b2c"))
        assertEquals("flight_3__a1cae150.bin", FlightCache.cachedName(context, "flight_3.bin", "a1cae150"))
    }

    /**
     * The newest flight first, by when it flew; one without a date in its name
     * goes by its download (T08-S6).
     */
    @Test
    fun theList_goesByWhenTheyFlew() {
        fun put(name: String, savedAt: Long) =
            File(FlightCache.csvDir(context), name).apply { writeText("t\n0\n") }.setLastModified(savedAt)
        val day = 86_400_000L
        val dec20 = 1_797_724_800_000L   // 2026-12-20 00:00 UTC
        // Downloaded in the order the board listed them, all a week later.
        put("flight_20261220_150000.csv", dec20 + 7 * day)
        put("flight_20261221_150000.csv", dec20 + 7 * day - 60_000)
        put("lora_20261220_145500.csv", dec20 + 8 * day)
        put("lora_20261220_145500_rocket2.csv", dec20 + 8 * day + 1_000)
        put("flight_3.csv", dec20 + 1_000)
        assertEquals(
            listOf("flight_20261221_150000", "flight_20261220_150000", "lora_20261220_145500",
                "lora_20261220_145500_rocket2", "flight_3"),
            FlightCache.listSavedFlights(context).map { it.name.removeSuffix(".bin") },
        )
    }

    /**
     * The board's list opens the phone's copy of the file it lists, and not
     * another unit's of the same name (T08-S7).
     */
    @Test
    fun aListedFile_findsItsSavedCopy() {
        FlightCache.csvFileFor(context, "flight_3__a1cae150.bin").writeText("t\n0\n")
        FlightCache.csvFileFor(context, "lora_003.csv").writeText("t\n0\n")
        fun saved(board: String, unit: String) =
            FlightCache.savedFlight(context, FlightCache.cachedName(context, board, unit))?.csv?.name
        assertEquals("flight_3__a1cae150.csv", saved("flight_3.bin", "a1cae150"))
        assertNull(saved("flight_3.bin", "9e8a1b2c"))
        assertEquals("lora_003.csv", saved("lora_003.bin", ""))
        assertEquals("an old base station's log is a CSV already", "lora_003.csv", saved("lora_003.csv", ""))
    }

    /**
     * Opening a flight saved before some of the numbers works them out from the
     * kept log, and keeps what the old summary says about its origin (T08-S8).
     */
    @Test
    fun anOldSummary_isWorkedOutAgain_andKeepsItsSource() {
        val name = "flight_20260705_174532.bin"
        val fixture = File(System.getProperty("tr.appBehaviorFixtures")!!).resolveSibling("wire/csv/tiny_flight.bin")
        fixture.copyTo(FlightCache.binFileFor(context, name))
        FlightCache.csvFileFor(context, name).writeText("t\n0\n")
        val json = FlightCache.summaryFileFor(context, name)
        json.writeText(
            """{ "max_altitude_m" : 999.0, "source" : { "unit_name" : "Beetle", "rocket_profile" : "RIM66" } }""",
        )
        val old = FlightCache.savedFlight(context, name)!!
        assertTrue(old.needsNewSummary)
        val new = FlightCache.refreshSummary(context, old)!!
        assertFalse(new.needsNewSummary)
        assertEquals(old.source, new.source)
        assertEquals(459.6, new.figures.maxAltitudeM!!, 0.1)
        assertTrue(new.figures.pyroSettings != null)
        assertEquals("the CSV stays as it was", "t\n0\n", new.csv!!.readText())

        // Without the log there is nothing to work from.
        old.bin!!.delete()
        json.writeText("""{ "max_altitude_m" : 999.0 }""")
        val bare = FlightCache.savedFlight(context, name)!!
        assertFalse(bare.needsNewSummary)
        assertNull(FlightCache.refreshSummary(context, bare))
    }

    @Test
    fun aQualifiedCopyWinsOverALegacyOne() {
        FlightCache.binFileFor(context, "flight_3.bin").writeText("old")
        FlightCache.binFileFor(context, "flight_3__a1cae150.bin").writeText("new")
        assertEquals("flight_3__a1cae150.bin", FlightCache.cachedName(context, "flight_3.bin", "a1cae150"))
    }

    @Test
    fun aNewFlightResolvesToTheQualifiedName() {
        assertEquals("flight_7__a1cae150.bin", FlightCache.cachedName(context, "flight_7.bin", "a1cae150"))
        assertEquals("lora_001.bin", FlightCache.cachedName(context, "lora_001.bin", "a1cae150"))
    }
}
