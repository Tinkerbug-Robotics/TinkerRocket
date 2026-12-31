package com.tinkerbug.tinkerrocket.protocol

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * #1676 item 8. Three rockets, one base station: the base station keeps ONE
 * log, every frame carrying its rocket ID, and the app renders it at download
 * as the combined CSV plus one CSV per rocket ("Rocket N" in Saved Flights).
 * Ports of iOS BSLogPerRocketTests' generator and name cases; the cache half
 * (write, list, delete) is the app's SavedFlightsPerRocketTest.
 */
class BsLogPerRocketTest {

    private val gen = BsLogCsvGenerator()

    private fun singleRocketLog(): ByteArray = WireFixtures.bytes("csv/bs_tiny.bin")

    /**
     * bs_tiny.bin (packed by the real firmware packers, one rocket) with its
     * twelve LoRa records dealt round-robin to rockets 1, 2 and 3 by rewriting
     * each frame's rocket-ID byte. Record layout: preamble(4) type(1) len(1)
     * payload(len) trailer(2); the LoRa frame starts 12 bytes into the payload
     * and its rocket ID is frame byte 1. The parser does not read the trailer,
     * so leaving it stale changes nothing it decodes.  [flying]: each rocket's
     * first frame is on the pad, and the rest have the launch flag, bit 0 of
     * frame byte 6.
     */
    private fun threeRocketLog(flying: Boolean = false): ByteArray {
        val b = singleRocketLog()
        var i = 0
        var lora = 0
        while (i + 6 <= b.size) {
            if (b[i] != 0xAA.toByte() || b[i + 1] != 0x55.toByte() ||
                b[i + 2] != 0xAA.toByte() || b[i + 3] != 0x55.toByte()
            ) {
                i++
                continue
            }
            val type = b[i + 4].toInt() and 0xFF
            val len = b[i + 5].toInt() and 0xFF
            if (type == 0xFC && len > 13) {
                b[i + 6 + 12 + 1] = (lora % 3 + 1).toByte()
                if (flying && lora >= 3) b[i + 6 + 12 + 6] = (b[i + 6 + 12 + 6].toInt() or 1).toByte()
                lora++
            }
            i += 6 + len + 2
        }
        assertEquals(12, lora, "the fixture's shape changed; recheck the rewrite")
        return b
    }

    private fun lines(csv: String): List<String> = csv.trimEnd('\n').split("\n")

    private val rocketIdColumn = BsLogCsvGenerator.COLUMNS.indexOf("rocket_id")

    // ── Generator ────────────────────────────────────────────────────────

    /**
     * The flights heard are in the summary, each under its rocket (T08-S12).
     * How they are found is RadioFlightsTest's.
     */
    @Test
    fun theSummaryHasEveryRocketsFlights() {
        assertEquals(emptyList(), FlightFigures.radioFromJson(gen.summaryJson(threeRocketLog())))
        val summary = gen.writeCsvs(threeRocketLog(flying = true)).summaryJson
        assertEquals(listOf<Int?>(1, 2, 3), FlightFigures.radioFromJson(summary)!!.map { it.rocketId })
        assertEquals(summary, gen.summaryJson(threeRocketLog(flying = true)))
    }

    @Test
    fun rocketIds_ofTheThreeRocketFixture() {
        assertEquals(listOf(1, 2, 3), gen.rocketIds(threeRocketLog()))
        assertEquals(listOf(1), gen.rocketIds(singleRocketLog()))
    }

    /**
     * The per-rocket file is exactly the combined file's rows for that rocket
     * plus the base station's events. The forward-fill and seq gaps are
     * already per rocket, so a rocket's rows do not change when its
     * neighbours are taken out.
     */
    @Test
    fun eachRocketsCsv_isTheCombinedFilteredToIt() {
        val log = threeRocketLog()
        val rendered = gen.writeCsvs(log)
        assertEquals(gen.writeCsv(log), rendered.combined)
        assertEquals(listOf(1, 2, 3), rendered.byRocket.map { it.rocketId })

        val all = lines(rendered.combined)
        var dataRows = 0
        for ((rid, csv) in rendered.byRocket) {
            assertEquals(gen.writeCsv(log, rocketId = rid), csv)
            val want = listOf(all[0]) + all.drop(1).filter { line ->
                val cells = line.split(",")
                cells[1] == "EVENT" || cells[rocketIdColumn] == rid.toString()
            }
            assertEquals(want, lines(csv), "rocket $rid")
            val rows = lines(csv).drop(1).map { it.split(",") }.filter { it[1] != "EVENT" }
            assertEquals(4, rows.size, "twelve frames dealt three ways")
            assertTrue(rows.all { it[rocketIdColumn] == rid.toString() })
            dataRows += rows.size
        }
        val combinedRows = all.drop(1).filter { !it.contains(",EVENT,") }
        assertEquals(combinedRows.size, dataRows, "no row lost or duplicated")
    }

    @Test
    fun eventsAppearInEveryRocketsCsv() {
        for ((rid, csv) in gen.writeCsvs(threeRocketLog()).byRocket) {
            assertEquals(1, lines(csv).count { it.contains(",EVENT,") }, "rocket $rid")
        }
    }

    @Test
    fun aSingleRocketLog_rendersOneRocket_theSameAsTheCombined() {
        val rendered = gen.writeCsvs(singleRocketLog())
        assertEquals(listOf(1), rendered.byRocket.map { it.rocketId })
        assertEquals(rendered.combined, rendered.byRocket.single().csv)
    }

    // ── Names ────────────────────────────────────────────────────────────

    @Test
    fun splitNames_roundTrip_andKeepTheLogsDate() {
        val name = FlightFiles.bsRocketCsvName("lora_20261024_101500.csv", 2)
        assertEquals("lora_20261024_101500_rocket2.csv", name)
        assertEquals(FlightFiles.BsRocketSplit("lora_20261024_101500.csv", 2), FlightFiles.bsRocketSplit(name))
        assertEquals(
            FlightFiles.flightTimestampUtc("lora_20261024_101500.csv"),
            FlightFiles.flightTimestampUtc(name),
            "the suffix keeps the log's date",
        )

        // The base station's same-second collision counter stays in the stem.
        assertEquals(
            FlightFiles.BsRocketSplit("lora_20261024_101500_3.csv", 12),
            FlightFiles.bsRocketSplit("lora_20261024_101500_3_rocket12.csv"),
        )

        for (other in listOf(
            "lora_20261024_101500.csv", "lora_20261024_101500_2.csv",
            "flight_20261024_101500_rocket2.csv", "lora_20261024_101500_rocket2.bin",
            "lora_20261024_101500_rocketx.csv", "lora_20261024_101500_rocket256.csv",
        )) {
            assertNull(FlightFiles.bsRocketSplit(other), other)
        }
    }
}
