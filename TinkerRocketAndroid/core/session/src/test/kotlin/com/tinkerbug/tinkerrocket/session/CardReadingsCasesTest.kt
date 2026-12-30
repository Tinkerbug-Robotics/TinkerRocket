package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.floatOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * What the dashboard's cards say of the newest frame, against the cases both
 * apps share (tests_cpp/fixtures/app_behavior/card_readings.json, whose
 * `_comment` is the format).  iOS twin: CardReadingsCasesTests.swift.
 */
class CardReadingsCasesTest {

    private val file: JsonObject by lazy { SharedFrames.file("card_readings.json") }

    private fun cases(list: String, atLeast: Int): List<JsonObject> {
        val cases = file.getValue(list).jsonArray.map { it.jsonObject }
        assertTrue(cases.size >= atLeast, "the file lost its $list cases")
        return cases
    }

    private fun JsonObject.text(key: String): String? = this[key]?.jsonPrimitive?.contentOrNull
    private fun JsonObject.number(key: String): Float? = this[key]?.jsonPrimitive?.floatOrNull
    private fun JsonElement.texts(): List<String?> = jsonArray.map { it.jsonPrimitive.contentOrNull }
    private fun JsonObject.pairs(key: String): List<List<String?>> = getValue(key).jsonArray.map { it.texts() }
    private fun pair(slot: PinnedRow.Slot) = listOf(slot.text, slot.level.name.lowercase())
    private fun pairs(figures: List<FlightReading.Figure>) = figures.map { listOf(it.label, it.text) }

    @Test
    fun theFlightCard() {
        for (one in cases("flight", 8)) {
            val name = one.text("name")
            val t = SharedFrames.telemetry(one, file)
            val units = if (one.text("units") == "metric") UnitSystem.METRIC else UnitSystem.IMPERIAL
            val got = FlightReading.of(t, DisplayPhase.of(t, relayed = false), units)
            assertEquals(one.pairs("large"), pairs(got.large), name)
            assertEquals(one.pairs("small"), pairs(got.small), name)
            // The top speed and the up or down rate never share a line.
            for (line in listOf(got.large, got.small).map { l -> l.map { it.label } }.filter { "Max Speed" in it }) {
                assertTrue("Vertical Speed" !in line && "Descent Rate" !in line, name)
            }
            assertTrue(FlightReading.all(t, units).containsAll(got.large + got.small), "$name: the Details page has them all")
        }
    }

    @Test
    fun theBatteryCard() {
        for (one in cases("battery", 10)) {
            val name = one.text("name")
            val t = SharedFrames.telemetry(one, file)
            val got = BatteryReading.rocket(t, DisplayPhase.of(t, relayed = false))
            assertEquals(one.getValue("volts").texts(), pair(got.volts), name)
            assertEquals(one.text("word"), got.word, name)
            assertEquals(one.text("charge"), got.charge, name)
            assertEquals(one.text("note"), got.note, name)
        }
        for (one in cases("baseBattery", 4)) {
            val name = one.text("name")
            val got = BatteryReading.base(
                TelemetryData(bsVoltage = one.number("bvol"), bsSoc = one.number("bsoc")),
                StatusLevel.valueOf(one.text("level")!!.uppercase()),
            )
            assertEquals(one.getValue("volts").texts(), pair(got.volts), name)
            assertEquals(one.text("word"), got.word, name)
            assertEquals(one.text("charge"), got.charge, name)
            assertNull(got.note, name)
        }
    }

    @Test
    fun theSatelliteLock() {
        for (one in cases("gnss", 9)) {
            val name = one.text("name")
            val t = SharedFrames.telemetry(one, file)
            val hadFix = one["hadFix"]?.jsonPrimitive?.boolean ?: false
            assertEquals(one.getValue("line").texts(), pair(GnssReading.line(t, hadFix)), name)
            assertEquals(one.text("bar"), GnssReading.bar(t), name)
        }
    }

    @Test
    fun theRadioStrength() {
        for (one in file.getValue("strength").jsonArray.map { it.jsonArray }) {
            assertEquals(one[1].jsonPrimitive.content, StrengthReading.text(one[0].jsonPrimitive.floatOrNull))
        }
        val widths = file.getValue("minWidth").jsonObject
        assertEquals(
            listOf(widths.text("strength"), widths.text("sats")),
            listOf(StrengthReading.MIN_WIDTH, GnssReading.BAR_MIN_WIDTH),
        )
    }
}
