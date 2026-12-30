package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * The lines that say two units run different firmware: which unit to update,
 * and where (#2157, `T10-S8`), against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/firmware_mismatch.json). iOS twin:
 * FirmwareMismatchTests.swift. Which units are compared is in
 * FleetSessionCompositionTest.
 */
class FirmwareMismatchTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("firmware_mismatch.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(list: String): List<JsonObject> = file.getValue(list).jsonArray.map { it.jsonObject }
    private fun JsonObject.text(k: String) = getValue(k).jsonPrimitive.content
    private fun JsonObject.textOrNull(k: String) = get(k)?.takeIf { it !is JsonNull }?.jsonPrimitive?.content

    @Test
    fun theLineSaysWhichUnitToUpdateAndWhere() {
        val cases = cases("mismatch")
        assertTrue(cases.size >= 16, "the file lost its cases")
        for (c in cases) {
            val units = c.getValue("units").jsonArray.map { it.jsonObject }.map {
                FirmwareStamp.Unit(it.text("label"), it.textOrNull("version"), it.textOrNull("rocket"))
            }
            val got = FirmwareStamp.mismatchLine(units)
            assertEquals(c.textOrNull("expect"), got, c.text("name"))
            // No commit in the line, and always the place.
            if (got != null) {
                assertTrue(got.endsWith(" in ${FirmwareStamp.WHERE}."), got)
                for (unit in units) {
                    FirmwareStamp.gitSha(unit.version)?.let { assertTrue(it !in got, "$it in: $got") }
                }
            }
        }
    }

    @Test
    fun packetsThatCouldNotBeRead() {
        val cases = cases("unreadPackets")
        assertTrue(cases.size >= 2, "the file lost its cases")
        for (c in cases) {
            assertEquals(c.text("expect"), FirmwareStamp.unreadPacketsLine(c.getValue("count").jsonPrimitive.int))
        }
    }

    @Test
    fun thePlaceIsTheOneThePinnedRowsName() {
        assertEquals(file.text("where"), FirmwareStamp.WHERE)
    }
}
