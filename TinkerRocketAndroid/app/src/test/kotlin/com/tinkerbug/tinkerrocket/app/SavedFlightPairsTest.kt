package com.tinkerbug.tinkerrocket.app

import android.app.Application
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.BsLogCsvGenerator
import com.tinkerbug.tinkerrocket.protocol.CsvGenerator
import com.tinkerbug.tinkerrocket.protocol.FlightBaseLogs
import com.tinkerbug.tinkerrocket.protocol.FlightFile
import com.tinkerbug.tinkerrocket.protocol.FlightPairing
import com.tinkerbug.tinkerrocket.protocol.FlightSource
import com.tinkerbug.tinkerrocket.protocol.RocketPackageResult
import com.tinkerbug.tinkerrocket.protocol.StoredZip
import java.io.File
import org.json.JSONObject
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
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
 * here is its log's ("….bin") where iOS lists it by its CSV's. What a share
 * hands out is here too (iOS: TemporaryFlightFilesTests).
 */
@RunWith(AndroidJUnit4::class)
class SavedFlightPairsTest {

    private val context = ApplicationProvider.getApplicationContext<Application>()

    @Before
    fun clean() {
        FlightCache.binDir(context).deleteRecursively()
        FlightCache.csvDir(context).deleteRecursively()
        FlightCache.sharesDir(context).deleteRecursively()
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

        // As the files they are, both logs go, each file once. A share sends
        // them so only where it cannot make the flight's file (below).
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

    // One flight file (#2210 part 3)

    /** What is in a flight file, by name. */
    private fun entries(flightFile: File): Map<String, ByteArray> {
        val read = StoredZip.entries(flightFile.readBytes())
        assertTrue("${flightFile.name} is a zip with no compression", read is RocketPackageResult.Ok)
        return (read as RocketPackageResult.Ok).value
    }

    /**
     * Sharing a flight sends one file with both logs in it, and says in it
     * whose flight it is and how the base station's log came to be on it.
     */
    @Test
    fun aFlightIsSharedAsOneFlightFile() {
        val frames = flightFrames(first = 100)
        val heard = baseLog(frames)
        val flown = rocketLog(frames)
        saveBaseLog(heard, "lora_20261230_101000.bin")
        saveRocketFlight(flown, "flight_20261230_101500__a1cae150.bin")
        val saved = flight("flight_20261230_101500__a1cae150.bin")

        assertTrue(saved.goesAsFlightFile)
        val parts = FlightCache.flightFile(context, saved)!!
        assertEquals(
            "the logs and the summary; the CSVs are made from them",
            listOf(
                "flight_20261230_101500__a1cae150.bin", "flight_20261230_101500__a1cae150.json",
                "lora_20261230_101000.bin",
            ),
            parts.files.map { it.name },
        )
        assertEquals(listOf(FlightPairing.Basis.FRAMES), parts.baseLogs.map { it.basis })
        assertEquals(3, parts.networkId)
        assertEquals(2, parts.rocketId)
        assertEquals(529, parts.flightId)
        assertNull("this flight's summary names no rocket", parts.rocket)

        val out = File(context.cacheDir, FlightFile.nameFor(parts.log))
        assertEquals("flight_20261230_101500__a1cae150.trflight", out.name)
        FlightFile.write(parts, "test", out)
        val inside = entries(out)
        assertEquals(4, inside.size)
        assertArrayEquals(flown, inside["flight_20261230_101500__a1cae150.bin"])
        assertArrayEquals(heard, inside["lora_20261230_101000.bin"])
        val said = JSONObject(inside.getValue(FlightFile.MANIFEST_NAME).decodeToString())
        assertEquals("tinkerrocket.flight", said.getString("format"))
        val logs = said.getJSONArray("base_logs")
        assertEquals(1, logs.length())
        assertEquals("lora_20261230_101000.bin", logs.getJSONObject(0).getString("log"))
        assertEquals("frames", logs.getJSONObject(0).getString("basis"))
        out.delete()

        // The tables still go, by their own button.
        assertEquals(
            listOf("flight_20261230_101500__a1cae150.csv", "lora_20261230_101000.csv"), saved.tables.map { it.name },
        )
        // The base station's log alone is no flight: it goes as its files.
        assertFalse(flight("lora_20261230_101000.bin").goesAsFlightFile)
        assertNull(FlightCache.flightFile(context, flight("lora_20261230_101000.bin")))
    }

    /**
     * A log of several rockets goes in whole, once: the report charts this
     * flight's rocket from it. The table is this rocket's.
     */
    @Test
    fun aLogOfSeveralRocketsGoesInWhole() {
        val two = flightFrames(first = 100)
        val three = flightFrames(first = 5000, flightId = 7, rocket = 3)
        saveBaseLog(baseLog(two.zip(three).flatMap { (a, b) -> listOf(a, b) }), "lora_20261230_101000.bin")
        saveRocketFlight(rocketLog(two), "flight_20261230_101500__a1cae150.bin")
        val saved = flight("flight_20261230_101500__a1cae150.bin")
        assertEquals(
            listOf("lora_20261230_101000.bin"), FlightCache.flightFile(context, saved)!!.baseLogs.map { it.file.name },
        )
        assertEquals(
            listOf("flight_20261230_101500__a1cae150.csv", "lora_20261230_101000_rocket2.csv"),
            saved.tables.map { it.name },
        )
    }

    /**
     * A flight saved by an app from before it kept the log has no log to put
     * in a flight file, and a base station's log from before #850 is its CSV.
     */
    @Test
    fun olderFlightsAndLogsInAFlightFile() {
        saveOld("flight_20260705_174532", summary = null)
        saveOld("lora_20260705_173025", summary = null)
        assertNull(
            "it is shared as its files", FlightCache.flightFile(context, flight("flight_20260705_174532.bin")),
        )

        val name = "flight_20261230_101500__a1cae150.bin"
        saveRocketFlight(rocketLog(flightFrames(first = 100)), name)
        assertTrue(FlightCache.setBaseLog(context, "lora_20260705_173025.csv", on = true, flight = flight(name)))
        val parts = FlightCache.flightFile(context, flight(name))!!
        assertEquals(listOf("lora_20260705_173025.csv"), parts.baseLogs.map { it.file.name })
        assertEquals(listOf(FlightPairing.Basis.HAND), parts.baseLogs.map { it.basis })
    }

    /**
     * The rocket's name and the flight ID its rocket listed it with, from
     * the summary's `source`.
     */
    @Test
    fun theFlightFileNamesTheRocket() {
        saveRocketFlight(rocketLog(emptyList()), "flight_20261230_101500__a1cae150.bin")
        val saved = flight("flight_20261230_101500__a1cae150.bin")
        assertNull("no frame sent, and nothing listed", FlightCache.flightFile(context, saved)!!.flightId)
        val source = FlightSource(rocketProfile = "  Rolly Polly ", networkId = 7, rocketId = 2, flightId = 41)
        val parts = FlightCache.flightFile(context, saved.copy(source = source))!!
        assertEquals("Rolly Polly", parts.rocket)
        assertEquals(7, parts.networkId)
        assertEquals(2, parts.rocketId)
        assertEquals(41, parts.flightId)
        val unnamed = FlightCache.flightFile(context, saved.copy(source = source.copy(rocketProfile = " ", flightId = 0)))!!
        assertNull(unnamed.rocket)
        assertNull("0 is no flight ID", unnamed.flightId)
        // As iOS trims a name: the next-line character and the space of no
        // width go, a control character that is no space stays.
        val odd = source.copy(rocketProfile = "\u0085\u00A0\u200BRolly\u001F\t\r\n\u3000")
        assertEquals("Rolly\u001F", FlightCache.flightFile(context, saved.copy(source = odd))!!.rocket)
    }

    // What a share hands out (#2210 part 3)

    /**
     * A rocket's flight goes as one flight file, written for the share; a
     * base station's log goes as the files it is, from where they are saved.
     */
    @Test
    fun aFlightIsHandedOutAsOneFlightFile() {
        val flown = rocketLog(flightFrames(first = 100))
        saveRocketFlight(flown, "flight_20261230_101500__a1cae150.bin")
        // Another rocket's flight: nothing puts this log on that one.
        saveBaseLog(baseLog(flightFrames(first = 9000, flightId = 7, rocket = 3)), "lora_20261230_111000.bin")
        assertEquals(2, listed().size)

        val handed = FlightCache.shared(context, listOf(flight("flight_20261230_101500__a1cae150.bin")))
        assertEquals(listOf("flight_20261230_101500__a1cae150.trflight"), handed.map { it.name })
        assertEquals(
            "in a folder of this share's", FlightCache.sharesDir(context), handed.single().parentFile?.parentFile,
        )
        val inside = entries(handed.single())
        assertEquals(
            listOf(
                FlightFile.MANIFEST_NAME, "flight_20261230_101500__a1cae150.bin",
                "flight_20261230_101500__a1cae150.json",
            ),
            inside.keys.toList(),
        )
        assertArrayEquals(flown, inside["flight_20261230_101500__a1cae150.bin"])
        val madeBy = JSONObject(inside.getValue(FlightFile.MANIFEST_NAME).decodeToString()).getString("made_by")
        assertEquals(FlightCache.flightFileMadeBy, madeBy)
        assertTrue(madeBy, Regex("""TinkerRocket Android \S+ \(\S+\)""").matches(madeBy))

        val log = FlightCache.shared(context, listOf(flight("lora_20261230_111000.bin")))
        assertEquals(
            listOf("lora_20261230_111000.bin", "lora_20261230_111000.csv", "lora_20261230_111000.json"),
            log.map { it.name },
        )
        assertEquals(
            "as they are, where they are saved",
            setOf(FlightCache.binDir(context), FlightCache.csvDir(context)), log.map { it.parentFile }.toSet(),
        )
        assertEquals(
            "no folder is made for them", 1, FlightCache.sharesDir(context).listFiles().orEmpty().size,
        )
    }

    /**
     * Several at once: each rocket's flight is its own flight file, with the
     * log two of them share in both; what cannot be one goes as its files,
     * each once.
     */
    @Test
    fun severalFlightsAreHandedOutEachAsItIs() {
        val two = flightFrames(first = 100)
        val three = flightFrames(first = 5000, flightId = 7, rocket = 3)
        val heard = baseLog(two.zip(three).flatMap { (a, b) -> listOf(a, b) })
        saveBaseLog(heard, "lora_20261230_101000.bin")
        saveRocketFlight(rocketLog(two), "flight_20261230_101500__a1cae150.bin")
        saveRocketFlight(rocketLog(three), "flight_20261230_101501__b2dbf261.bin")
        saveOld("flight_20260705_174532", summary = "{}")
        saveBaseLog(baseLog(flightFrames(first = 9000, flightId = 9, rocket = 4)), "lora_20261230_111000.bin")

        val handed = FlightCache.shared(context, FlightCache.listSavedFlights(context).filter { it.isListed })
        assertEquals(
            listOf(
                "flight_20261230_101501__b2dbf261.trflight", "flight_20261230_101500__a1cae150.trflight",
                "lora_20261230_111000.bin", "lora_20261230_111000.csv", "lora_20261230_111000.json",
                "flight_20260705_174532.csv", "flight_20260705_174532.json",
            ),
            handed.map { it.name },
        )
        assertEquals("one folder for the share", 1, handed.take(2).map { it.parentFile }.toSet().size)
        for (flightFile in handed.take(2)) {
            assertArrayEquals(flightFile.name, heard, entries(flightFile)["lora_20261230_101000.bin"])
        }
    }

    /**
     * A flight whose file cannot be written goes as its files, as before.
     * Here its name is longer than a flight file takes.
     */
    @Test
    fun aFlightThatCannotBeOneFileIsHandedOutAsItsFiles() {
        val stem = "flight_" + "x".repeat(200)
        saveRocketFlight(rocketLog(emptyList()), "$stem.bin")
        val saved = flight("$stem.bin")
        assertNotNull("it would go as one", FlightCache.flightFile(context, saved))

        val handed = FlightCache.shared(context, listOf(saved))
        assertEquals(listOf("$stem.bin", "$stem.csv", "$stem.json"), handed.map { it.name })
        val left = FlightCache.sharesDir(context).walkTopDown().filter { it.isFile }.toList()
        assertTrue("nothing is left of the flight file: $left", left.isEmpty())
    }

    /** The same flight makes the same file whenever it is shared, in a folder of that share's. */
    @Test
    fun theSameFlightSharedAgainIsTheSameFile() {
        saveRocketFlight(rocketLog(flightFrames(first = 100)), "flight_20261230_101500__a1cae150.bin")
        val saved = flight("flight_20261230_101500__a1cae150.bin")
        val first = FlightCache.shared(context, listOf(saved), nowMs = 1_800_000_000_000).single()
        val second = FlightCache.shared(context, listOf(saved), nowMs = 1_800_000_000_000).single()
        assertNotEquals(first.parentFile, second.parentFile)
        assertArrayEquals(first.readBytes(), second.readBytes())
    }

    // The folders shares leave

    /**
     * Android never says when a share is over, so a share's folder stays for
     * a day and no longer.
     */
    @Test
    fun aSharesFolderIsLeftOverAfterADay() {
        val made = 1_800_000_000_000
        val day = ShareFolders.KEEP_MS
        assertEquals(24L * 60 * 60 * 1000, day)
        val name = ShareFolders.name(made)
        assertEquals(made, ShareFolders.madeAt(name))
        assertNotEquals("each share has a folder of its own", name, ShareFolders.name(made))

        assertFalse(ShareFolders.isLeftOver(name, made))
        assertFalse("a day is not more than a day", ShareFolders.isLeftOver(name, made + day))
        assertTrue(ShareFolders.isLeftOver(name, made + day + 1))
        // The phone's clock was set back: only a folder from more than a day ahead goes.
        assertFalse(ShareFolders.isLeftOver(name, made - day))
        assertTrue(ShareFolders.isLeftOver(name, made - day - 1))

        // What is no share's folder stays, however old.
        for (other in listOf("", "share-", "share-x-1", "share--5-a", "Flights-1", "$made", "flight_3.trflight")) {
            assertNull(other, ShareFolders.madeAt(other))
            assertFalse(other, ShareFolders.isLeftOver(other, made + 10 * day))
        }
    }

    /** The next share removes the folders of shares of more than a day ago, and so does the app's start. */
    @Test
    fun theNextShareRemovesWhatOlderSharesLeft() {
        saveRocketFlight(rocketLog(flightFrames(first = 100)), "flight_20261230_101500__a1cae150.bin")
        val saved = listOf(flight("flight_20261230_101500__a1cae150.bin"))
        val now = 1_800_000_000_000
        val day = ShareFolders.KEEP_MS
        val notOurs = File(FlightCache.sharesDir(context), "kept").apply { mkdirs() }

        val first = FlightCache.shared(context, saved, nowMs = now).single()
        val second = FlightCache.shared(context, saved, nowMs = now + day).single()
        assertTrue("whoever was handed it may still be reading it", first.exists())

        val third = FlightCache.shared(context, saved, nowMs = now + day + 1).single()
        assertFalse(first.exists())
        assertFalse("its folder went with it", first.parentFile!!.exists())
        assertTrue(second.exists())
        assertTrue(third.exists())

        FlightCache.removeOldShares(context, nowMs = now + 3 * day)
        assertEquals(listOf(notOurs), FlightCache.sharesDir(context).listFiles().orEmpty().toList())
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
