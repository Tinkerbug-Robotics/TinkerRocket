package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.int
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * The card at the top of the Region page (#2157 `GAP-U22`), against the cases
 * both apps share (tests_cpp/fixtures/app_behavior/region_status.json). iOS
 * twin: RegionStatusTests.swift.
 */
class RegionStatusTest {

    @Test
    fun theSharedCases() {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("region_status.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        val cases = Json.parseToJsonElement(f.readText()).jsonObject.getValue("cases").jsonArray.map { it.jsonObject }
        assertTrue(cases.size >= 25, "the file lost its cases")
        fun board(c: JsonObject, key: String) = c.getValue(key).takeIf { it !is JsonNull }?.jsonObject?.let { b ->
            fun flag(k: String) = b[k]?.jsonPrimitive?.boolean ?: false
            RegionStatus.Board(b.getValue("region").jsonPrimitive.int, b["held"]?.jsonPrimitive?.int, flag("outside"), flag("off"))
        }
        for (c in cases) {
            val got = RegionStatus.of(board(c, "station"), board(c, "rocket"), c.getValue("heard").jsonPrimitive.intOrNull)
            val want = c.getValue("expect").takeIf { it !is JsonNull }?.jsonArray?.map { it.jsonPrimitive }
                ?.let { RegionStatus(it[1].content, it[2].content, it[0].boolean) }
            assertEquals(want, got, c.getValue("name").jsonPrimitive.content)
        }
    }

    /** What of a board's readback counts; a base station has no fix of its own and no LoRa Telemetry switch. */
    @Test
    fun whatABoardReports() {
        assertNull(RegionStatus.Board.of(null, isRocket = true))
        assertNull(RegionStatus.Board.of(RocketConfig(), isRocket = true), "firmware from before regions")
        val cfg = RocketConfig(loraRegion = 0, loraRegionFix = 0, loraTxDisabled = true, loraRegionHeld = 2)
        assertEquals(
            RegionStatus.Board(0, held = 2, isOutside = true, isSwitchedOff = true),
            RegionStatus.Board.of(cfg, isRocket = true),
        )
        assertEquals(RegionStatus.Board(0, held = 2), RegionStatus.Board.of(cfg, isRocket = false))
    }
}
