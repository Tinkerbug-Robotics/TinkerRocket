package com.tinkerbug.tinkerrocket.app

import android.app.Application
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.BsLogCsvGenerator
import com.tinkerbug.tinkerrocket.protocol.CsvGenerator
import com.tinkerbug.tinkerrocket.protocol.FlightBaseLogs
import com.tinkerbug.tinkerrocket.protocol.FlightPairing
import java.io.File
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith

/**
 * One flight, both logs, in the phone's saved flights (#2210): a base
 * station's log is on the page of the flight it heard and no entry of its
 * own. iOS's SavedFlightPairsTests has the same cases. A saved flight's name
 * here is its log's ("….bin") where iOS lists it by its CSV's.
 */
@RunWith(AndroidJUnit4::class)
class SavedFlightPairsTest {

    private val context = ApplicationProvider.getApplicationContext<Application>()

    @Before
    fun clean() {
        FlightCache.binDir(context).deleteRecursively()
        FlightCache.csvDir(context).deleteRecursively()
    }

    // Logs as the boards write them

    /** The firmware's CRC16 over a record's type, length and payload. */
    private fun crc16(bytes: List<Int>): Int {
        var crc = 0
        for (byte in bytes) {
            crc = crc xor (byte shl 8)
            repeat(8) { crc = (if (crc and 0x8000 != 0) (crc shl 1) xor 0x8001 else crc shl 1) and 0xFFFF }
        }
        return crc
    }

    private fun record(type: Int, payload: List<Int>): List<Int> {
        val body = listOf(type, payload.size) + payload
        val crc = crc16(body)
        return listOf(0xAA, 0x55, 0xAA, 0x55) + body + listOf(crc shr 8, crc and 0xFF)
    }

    /**
     * A telemetry frame of rocket 2 on network 3. Every sixth is a v8 SLOW
     * frame with the flight ID; the rest are FAST. [flags]: 0x20 on the pad,
     * 0x31 in the air, 0x49 landed.
     */
    private fun frame(seq: Int, flags: Int, flightId: Int, rocket: Int = 2): List<Int> {
        val header = listOf(3, rocket, 5, seq and 0xFF, seq shr 8)
        if (seq % 6 == 5) {
            return header + listOf(0x81, flags) + (0 until 18).map { (it * 7 + seq) and 0xFF } +
                listOf(flightId and 0xFF, flightId shr 8)
        }
        return header + listOf(0x70, flags) + (0 until 48).map { (it * 3 + seq) and 0xFF }
    }

    /**
     * A flight's frames in the order sent: 10 on the pad, [inAir] in the air,
     * 6 landed. [first] keeps two flights' frames apart.
     */
    private fun flightFrames(first: Int, inAir: Int = 60, flightId: Int = 529, rocket: Int = 2): List<List<Int>> =
        (0 until 16 + inAir).map { i ->
            frame(first + i, if (i < 10) 0x20 else if (i < 10 + inAir) 0x31 else 0x49, flightId, rocket)
        }

    private fun bytes(values: List<Int>): ByteArray = ByteArray(values.size) { values[it].toByte() }

    /**
     * The rocket's log: a short flight's records (the wire fixture, packed by
     * the firmware's own packers), then each frame as sent (0xF1).
     */
    private fun rocketLog(frames: List<List<Int>>): ByteArray {
        val fixture = File(System.getProperty("tr.appBehaviorFixtures")!!).resolveSibling("wire/csv/tiny_flight.bin")
        return fixture.readBytes() + bytes(frames.flatMap { record(0xF1, it) })
    }

    /** The base station's log: the frames it heard, two a second. */
    private fun baseLog(frames: List<List<Int>>): ByteArray {
        val log = "TRBSLOG".map { it.code } + listOf(1) + frames.flatMapIndexed { i, frame ->
            val ms = i * 500
            val header = listOf(
                ms and 0xFF, (ms shr 8) and 0xFF, (ms shr 16) and 0xFF, ms ushr 24,
                0x18, 0xFC, 0x50, 0x00, 0x00, 0x00, 0x00, 0x00,
            )
            record(0xFC, header + frame)
        }
        return bytes(log)
    }

    // Saving them as a download does

    private fun saveBaseLog(log: ByteArray, name: String) {
        FlightCache.binFileFor(context, name).writeBytes(log)
        FlightCache.cacheBaseStationCsvs(context, name, BsLogCsvGenerator().writeCsvs(log))
    }

    /** The log, its summary as the converter writes it, and a CSV to list it by. */
    private fun saveRocketFlight(log: ByteArray, name: String) {
        FlightCache.binFileFor(context, name).writeBytes(log)
        FlightCache.summaryFileFor(context, name).writeText(CsvGenerator().summary(log).toJson())
        FlightCache.csvFileFor(context, name).writeText("time\n")
    }

    /** A flight or log saved by an app from before: a CSV and what its summary said. */
    private fun saveOld(stem: String, summary: String?) {
        FlightCache.csvFileFor(context, "$stem.bin").writeText("time\n")
        summary?.let { FlightCache.summaryFileFor(context, "$stem.bin").writeText(it) }
    }

    private fun listed(): List<String> = FlightCache.listSavedFlights(context).filter { it.isListed }.map { it.name }

    private fun flight(name: String): FlightCache.SavedFlight {
        val saved = FlightCache.savedFlight(context, name)
        assertNotNull("$name is saved", saved)
        return saved!!
    }

    // The cases

    /**
     * The frames the rocket recorded as sent are the frames the base station
     * heard: one entry, with the log on the flight's page.
     */
    @Test
    fun aFlightAndTheLogThatHeardItAreOneEntry() {
        val frames = flightFrames(first = 100)
        saveBaseLog(baseLog(frames), "lora_20261230_101000.bin")
        saveRocketFlight(rocketLog(frames), "flight_20261230_101500__a1cae150.bin")

        assertEquals(listOf("flight_20261230_101500__a1cae150.bin"), listed())
        val saved = flight("flight_20261230_101500__a1cae150.bin")
        assertEquals(listOf(529), saved.figures.radio?.flightIds)
        assertEquals(60, saved.figures.radio?.frames?.size)
        assertEquals(listOf("lora_20261230_101000.bin"), saved.baseLogs.map { it.log.name })
        assertEquals(FlightPairing.Basis.FRAMES, saved.baseLogs.firstOrNull()?.basis)
        assertEquals(2, saved.baseLogs.firstOrNull()?.heard?.rocketId)
        val log = flight("lora_20261230_101000.bin")
        assertEquals(listOf(saved.name), log.onFlights)
        assertEquals(listOf(529), log.radioFlights?.firstOrNull()?.radio?.flightIds)
        assertEquals(3, log.radioFlights?.firstOrNull()?.radio?.networkId)

        // Sharing the flight sends both logs, each file once.
        val shared = FlightCache.files(context, listOf(saved)).map { it.name }
        assertEquals(
            setOf(
                "flight_20261230_101500__a1cae150.csv", "flight_20261230_101500__a1cae150.bin",
                "flight_20261230_101500__a1cae150.json", "lora_20261230_101000.csv",
                "lora_20261230_101000.bin", "lora_20261230_101000.json",
            ),
            shared.toSet(),
        )
        assertEquals("each file once", 6, shared.size)
    }

    /**
     * The same rocket and flight ID a month later, after its storage was
     * cleared: the frames are others, so the log is not that flight's.
     */
    @Test
    fun theSameFlightIdAgain_isNotTheSameFlight() {
        saveBaseLog(baseLog(flightFrames(first = 100)), "lora_20261230_101000.bin")
        saveRocketFlight(rocketLog(flightFrames(first = 9000)), "flight_20261130_101500__a1cae150.bin")

        assertEquals(listOf("lora_20261230_101000.bin", "flight_20261130_101500__a1cae150.bin"), listed())
        val saved = flight("flight_20261130_101500__a1cae150.bin")
        assertTrue(saved.baseLogs.isEmpty())
        assertEquals("its page says why", listOf(FlightPairing.Why.FRAMES), saved.refusedBaseLogs.map { it.why })
    }

    /**
     * Taken off by hand it is an entry of its own again and stays off; put
     * back, it is the flight's again.
     */
    @Test
    fun aLogTakenOffByHandStaysOff() {
        val frames = flightFrames(first = 100)
        saveBaseLog(baseLog(frames), "lora_20261230_101000.bin")
        saveRocketFlight(rocketLog(frames), "flight_20261230_101500__a1cae150.bin")
        val name = "flight_20261230_101500__a1cae150.bin"

        assertTrue(FlightCache.setBaseLog(context, "lora_20261230_101000.bin", on = false, flight = flight(name)))
        assertEquals(listOf("flight_20261230_101500__a1cae150.bin", "lora_20261230_101000.bin"), listed())
        assertTrue(flight(name).baseLogs.isEmpty())
        assertEquals(listOf("lora_20261230_101000.bin"), flight(name).figures.baseLogs.removed)
        assertEquals("the rest of the summary stays", 60, flight(name).figures.radio?.frames?.size)

        assertTrue(FlightCache.setBaseLog(context, "lora_20261230_101000.bin", on = true, flight = flight(name)))
        assertEquals(listOf(name), listed())
        assertEquals(
            "the app's own reason, where it has one",
            FlightPairing.Basis.FRAMES, flight(name).baseLogs.firstOrNull()?.basis,
        )
    }

    /** A summary this app reads again from the log keeps what was decided by hand. */
    @Test
    fun readingTheSummaryAgainKeepsWhatWasDecided() {
        val frames = flightFrames(first = 100)
        saveRocketFlight(rocketLog(frames), "flight_20261230_101500__a1cae150.bin")
        val name = "flight_20261230_101500__a1cae150.bin"
        assertTrue(FlightCache.setBaseLog(context, "lora_1.bin", on = false, flight = flight(name)))

        // As an older app left it: version 3, no radio block.
        val file = FlightCache.summaryFileFor(context, name)
        val json = JSONObject(file.readText())
        json.put("summary_version", 3)
        json.remove("radio")
        file.writeText(json.toString())
        assertTrue(flight(name).needsNewSummary)
        assertNull(flight(name).figures.radio)

        assertNotNull(FlightCache.refreshSummary(context, flight(name)))
        assertEquals(60, flight(name).figures.radio?.frames?.size)
        assertEquals(listOf("lora_1.bin"), flight(name).figures.baseLogs.removed)
        assertFalse(flight(name).needsNewSummary)
    }

    /**
     * Reading a rocket's log again takes seconds, and the page began it with
     * the flight as it was then. A log taken off meanwhile stays off, and a
     * page that has not loaded again adds to what the file says, not to what
     * it last showed.
     */
    @Test
    fun aDecisionMadeWhileTheLogIsReadIsKept() {
        saveRocketFlight(rocketLog(flightFrames(first = 100)), "flight_20261230_101500__a1cae150.bin")
        val name = "flight_20261230_101500__a1cae150.bin"
        // As an older app left it: version 3, no radio block.
        val file = FlightCache.summaryFileFor(context, name)
        val json = JSONObject(file.readText())
        json.put("summary_version", 3)
        json.remove("radio")
        file.writeText(json.toString())
        val asThePageHasIt = flight(name)
        assertTrue(asThePageHasIt.needsNewSummary)

        assertTrue(FlightCache.setBaseLog(context, "lora_1.bin", on = false, flight = asThePageHasIt))
        assertNotNull(FlightCache.refreshSummary(context, asThePageHasIt))
        assertEquals(listOf("lora_1.bin"), flight(name).figures.baseLogs.removed)
        assertEquals("and the log was read", 60, flight(name).figures.radio?.frames?.size)

        assertTrue(FlightCache.setBaseLog(context, "lora_2.bin", on = true, flight = asThePageHasIt))
        assertEquals(
            FlightBaseLogs(added = listOf("lora_2.bin"), removed = listOf("lora_1.bin")),
            flight(name).figures.baseLogs,
        )
    }

    /**
     * Flights and a log from before either had a flight ID or frame marks, as
     * in examples/flights: the times put the log on the one flight it heard.
     */
    @Test
    fun olderFlightsGoByTheirTimes() {
        saveOld("flight_20260705_174532", """{"summary_version":3,"max_altitude_m":356.26}""")
        saveOld("flight_20260705_183745", """{"summary_version":3,"max_altitude_m":107.42}""")
        saveOld(
            "lora_20260705_173025",
            """{"summary_version":4,"basis":"radio","flights":[{"rocket_id":1,"max_altitude_m":356,""" +
                """"from_s":830.9,"to_s":907.5,"landed":true,"frames":[]}]}""",
        )

        assertEquals(listOf("flight_20260705_183745.bin", "flight_20260705_174532.bin"), listed())
        assertEquals(FlightPairing.Basis.TIMES, flight("flight_20260705_174532.bin").baseLogs.firstOrNull()?.basis)
        assertTrue(flight("flight_20260705_183745.bin").baseLogs.isEmpty())
    }

    /**
     * A base station's log with no summary (it was a CSV on the board) can
     * only be added by hand; the flight's summary file is made for it.
     */
    @Test
    fun aLogAddedByHand() {
        saveOld("flight_20260705_174532", summary = null)
        saveOld("lora_20260705_173025", summary = null)
        assertEquals(2, listed().size)
        assertEquals("its name on the board", "lora_20260705_173025.csv", flight("lora_20260705_173025.bin").logName)

        assertTrue(
            FlightCache.setBaseLog(
                context, "lora_20260705_173025.csv", on = true, flight = flight("flight_20260705_174532.bin"),
            ),
        )
        assertEquals(listOf("flight_20260705_174532.bin"), listed())
        val saved = flight("flight_20260705_174532.bin")
        assertEquals(FlightPairing.Basis.HAND, saved.baseLogs.firstOrNull()?.basis)
        assertEquals(1, saved.baseLogs.size)
        assertNull(saved.baseLogs.first().heard)
    }

    /**
     * Deleting a flight takes its log along; a log two flights share goes
     * with the last of them.
     */
    @Test
    fun aLogIsDeletedWithItsLastFlight() {
        val two = flightFrames(first = 100)
        val three = flightFrames(first = 5000, flightId = 7, rocket = 3)
        // Both rockets in one log, their frames in turn.
        saveBaseLog(baseLog(two.zip(three).flatMap { (a, b) -> listOf(a, b) }), "lora_20261230_101000.bin")
        saveRocketFlight(rocketLog(two), "flight_20261230_101500__a1cae150.bin")
        saveRocketFlight(rocketLog(three), "flight_20261230_101501__b2dbf261.bin")
        assertEquals(
            "the log and each rocket's CSV of it are on the flights",
            listOf("flight_20261230_101501__b2dbf261.bin", "flight_20261230_101500__a1cae150.bin"), listed(),
        )
        assertEquals(
            "the log has a CSV for each rocket", 5, FlightCache.listSavedFlights(context).size,
        )
        val first = flight("flight_20261230_101500__a1cae150.bin")
        assertEquals(2, first.baseLogs.firstOrNull()?.heard?.rocketId)
        assertEquals(
            "the flight's page opens its own rocket's part of the log",
            "lora_20261230_101000_rocket2.bin", first.baseLogs.firstOrNull()?.shown?.name,
        )
        val shared = FlightCache.files(context, listOf(first)).map { it.name }
        assertTrue("lora_20261230_101000_rocket2.csv" in shared)
        assertFalse("lora_20261230_101000_rocket3.csv" in shared)
        assertEquals("each file once", shared.toSet().size, shared.size)
        assertEquals("the other flight has it too", 0, FlightCache.logsGoing(listOf(first)))
        assertEquals(1, FlightCache.logsGoing(FlightCache.listSavedFlights(context).filter { !it.isLoraLog }))

        FlightCache.deleteSavedFlights(context, listOf(first))
        assertEquals(listOf("flight_20261230_101501__b2dbf261.bin"), listed())
        assertNotNull(FlightCache.savedFlight(context, "lora_20261230_101000.bin"))
        assertNull(
            "its rocket's CSV went with it", FlightCache.savedFlight(context, "lora_20261230_101000_rocket2.bin"),
        )
        val last = flight("flight_20261230_101501__b2dbf261.bin")
        assertEquals("lora_20261230_101000_rocket3.bin", last.baseLogs.firstOrNull()?.shown?.name)
        assertEquals(1, FlightCache.logsGoing(listOf(last)))

        FlightCache.deleteSavedFlights(context, listOf(last))
        assertTrue(
            "the log, its CSVs and its summary went with it", FlightCache.listSavedFlights(context).isEmpty(),
        )
        assertFalse(FlightCache.binFileFor(context, "lora_20261230_101000.bin").exists())
        assertEquals(0, FlightCache.csvDir(context).listFiles().orEmpty().size)
    }

    /**
     * A log of two rockets, and the flight of one of them only: that rocket's
     * part is on its flight, the other rocket's is still an entry, and the log
     * stays on the phone for it when the flight is deleted.
     */
    @Test
    fun anotherRocketsPartOfTheLogStaysAnEntry() {
        val two = flightFrames(first = 100)
        val three = flightFrames(first = 5000, flightId = 7, rocket = 3)
        saveBaseLog(baseLog(two.zip(three).flatMap { (a, b) -> listOf(a, b) }), "lora_20261230_101000.bin")
        saveRocketFlight(rocketLog(two), "flight_20261230_101500__a1cae150.bin")
        assertEquals(listOf("flight_20261230_101500__a1cae150.bin", "lora_20261230_101000_rocket3.bin"), listed())
        val saved = flight("flight_20261230_101500__a1cae150.bin")
        assertEquals(listOf("lora_20261230_101000_rocket3.bin"), saved.baseLogs.firstOrNull()?.log?.listedParts)
        assertEquals("lora_20261230_101000_rocket2.bin", saved.baseLogs.firstOrNull()?.shown?.name)
        assertEquals("rocket 3's part is still an entry", 0, FlightCache.logsGoing(listOf(saved)))

        FlightCache.deleteSavedFlights(context, listOf(saved))
        assertEquals(
            "the log is an entry again, without the CSV of the rocket whose flight went",
            listOf("lora_20261230_101000.bin", "lora_20261230_101000_rocket3.bin"), listed(),
        )
        assertEquals(2, FlightCache.listSavedFlights(context).size)
        assertTrue(FlightCache.binFileFor(context, "lora_20261230_101000.bin").exists())
    }

    /** Deleted together with the other rocket's entry, the log goes too. */
    @Test
    fun theLogGoesWithTheFlightAndTheOtherRocketsEntry() {
        val two = flightFrames(first = 100)
        val three = flightFrames(first = 5000, flightId = 7, rocket = 3)
        saveBaseLog(baseLog(two.zip(three).flatMap { (a, b) -> listOf(a, b) }), "lora_20261230_101000.bin")
        saveRocketFlight(rocketLog(two), "flight_20261230_101500__a1cae150.bin")
        val both = FlightCache.listSavedFlights(context).filter { it.isListed }
        assertEquals(2, both.size)
        assertEquals(1, FlightCache.logsGoing(both))

        FlightCache.deleteSavedFlights(context, both)
        assertTrue(FlightCache.listSavedFlights(context).isEmpty())
        assertFalse(FlightCache.binFileFor(context, "lora_20261230_101000.bin").exists())
        assertEquals(0, FlightCache.csvDir(context).listFiles().orEmpty().size)
    }

    /**
     * Android only: a rocket that flew twice while one log ran. Its CSV of the
     * log is the part both flights' pages open, so it stays with the second
     * flight when the first is deleted.
     */
    @Test
    fun aRocketsPartStaysWhileAnotherFlightOfItOpensIt() {
        val morning = flightFrames(first = 100)
        val noon = flightFrames(first = 3000, flightId = 530)
        val three = flightFrames(first = 5000, flightId = 7, rocket = 3)
        saveBaseLog(
            baseLog(morning.zip(three).flatMap { (a, b) -> listOf(a, b) } + noon), "lora_20261230_101000.bin",
        )
        saveRocketFlight(rocketLog(morning), "flight_20261230_101500__a1cae150.bin")
        saveRocketFlight(rocketLog(noon), "flight_20261230_121500__a1cae150.bin")
        val part = "lora_20261230_101000_rocket2.bin"
        val first = flight("flight_20261230_101500__a1cae150.bin")
        assertEquals(part, first.baseLogs.firstOrNull()?.shown?.name)
        assertEquals(part, flight("flight_20261230_121500__a1cae150.bin").baseLogs.firstOrNull()?.shown?.name)
        assertEquals(
            listOf("flight_20261230_121500__a1cae150.bin", "flight_20261230_101500__a1cae150.bin"),
            flight(part).onFlights.sortedDescending(),
        )

        FlightCache.deleteSavedFlights(context, listOf(first))
        assertEquals(
            "the other flight still opens it",
            part, flight("flight_20261230_121500__a1cae150.bin").baseLogs.firstOrNull()?.shown?.name,
        )

        FlightCache.deleteSavedFlights(context, listOf(flight("flight_20261230_121500__a1cae150.bin")))
        assertNull("with the last flight of that rocket", FlightCache.savedFlight(context, part))
        assertEquals(
            "rocket 3's part is still an entry, and the log stays for it",
            listOf("lora_20261230_101000.bin", "lora_20261230_101000_rocket3.bin"), listed(),
        )
    }

    /** A log taken off a flight is not deleted with it. */
    @Test
    fun aLogTakenOffIsNotDeletedWithTheFlight() {
        val frames = flightFrames(first = 100)
        saveBaseLog(baseLog(frames), "lora_20261230_101000.bin")
        saveRocketFlight(rocketLog(frames), "flight_20261230_101500__a1cae150.bin")
        val before = flight("flight_20261230_101500__a1cae150.bin")
        assertTrue(FlightCache.setBaseLog(context, "lora_20261230_101000.bin", on = false, flight = before))

        FlightCache.deleteSavedFlights(context, listOf(before))   // as the list still has it, from before
        assertEquals(listOf("lora_20261230_101000.bin"), listed())
    }

    /**
     * A base station log saved by an app from before the marks is read again
     * from its log, and then finds its flight.
     */
    @Test
    fun anOlderLogsSummaryIsBroughtUpToDate() {
        val frames = flightFrames(first = 100)
        saveBaseLog(baseLog(frames), "lora_20261230_101000.bin")
        saveRocketFlight(rocketLog(frames), "flight_20261230_101500__a1cae150.bin")
        FlightCache.summaryFileFor(context, "lora_20261230_101000.bin").writeText(
            """{"summary_version":3,"basis":"radio","flights":[{"rocket_id":2,"max_altitude_m":12}]}""",
        )
        assertEquals("nothing to go by yet", 2, listed().size)

        assertTrue(FlightCache.refreshBaseLogSummaries(context))
        assertEquals(listOf("flight_20261230_101500__a1cae150.bin"), listed())
        assertFalse("once", FlightCache.refreshBaseLogSummaries(context))
    }

    /**
     * A flight downloaded again keeps what was decided by hand: the download
     * asks for it before it writes the new summary.
     */
    @Test
    fun whatWasDecidedIsThereForANewDownload() {
        saveRocketFlight(rocketLog(flightFrames(first = 100)), "flight_20261230_101500__a1cae150.bin")
        val name = "flight_20261230_101500__a1cae150.bin"
        assertNull("nothing decided", FlightCache.baseLogDecisions(context, name))
        assertNull("nothing saved", FlightCache.baseLogDecisions(context, "flight_20261230_999999.bin"))

        assertTrue(FlightCache.setBaseLog(context, "lora_1.bin", on = false, flight = flight(name)))
        assertTrue(FlightCache.setBaseLog(context, "lora_2.bin", on = true, flight = flight(name)))
        val decided = FlightCache.baseLogDecisions(context, name)
        assertEquals(listOf("lora_2.bin"), decided?.added)
        assertEquals(listOf("lora_1.bin"), decided?.removed)
    }
}
