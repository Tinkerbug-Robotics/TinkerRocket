package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.FlightFigures
import com.tinkerbug.tinkerrocket.protocol.FlightLanding
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.double
import kotlinx.serialization.json.doubleOrNull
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
 * What the app says about a saved flight, from its summary file to the words
 * (#2157, T08-S6, S8, S9, S11, S12), against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/saved_flight_text.json). iOS twin:
 * SavedFlightTextTests.swift.
 */
class SavedFlightTextTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("saved_flight_text.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(list: String): List<JsonObject> = file.getValue(list).jsonArray.map { it.jsonObject }
    private fun JsonObject.text(k: String) = getValue(k).jsonPrimitive.contentOrNull

    @Test
    fun theFlightPage() {
        assertTrue(cases("flights").size > 3)
        for (flight in cases("flights")) {
            val name = flight.text("name")
            val figures = FlightFigures.fromJson(flight.getValue("summary").toString())!!
            assertEquals(flight.text("landing"), figures.landing?.let { SavedFlightText.landing(it, byRadio = false) }, name)
            for (system in UnitSystem.entries) {
                val want = flight.getValue(system.name.lowercase()).jsonObject
                assertEquals(
                    want.getValue("rows").jsonArray.map { r -> r.jsonArray.map { it.jsonPrimitive.content } },
                    SavedFlightText.rows(figures, system).map { listOf(it.label, it.value) }, "$name, $system",
                )
                assertEquals(want.text("headline"), SavedFlightText.headline(figures, system), "$name, $system")
                assertEquals(
                    want.getValue("pyro").jsonArray.map { p ->
                        val (setting, outcome, warning) = p.jsonArray.map { it.jsonPrimitive }
                        SavedFlightText.PyroLine(setting.content, outcome.contentOrNull, warning.boolean)
                    },
                    SavedFlightText.pyro(figures, system), "$name, $system",
                )
            }
        }
    }

    @Test
    fun theRest() {
        for (c in cases("heardLive")) {
            fun number(k: String) = c.getValue(k).jsonPrimitive.doubleOrNull
            for (system in UnitSystem.entries) {
                assertEquals(
                    c.text(system.name.lowercase()),
                    SavedFlightText.heardLive(number("altitude"), number("speed"), system),
                )
            }
        }
        for (c in file.getValue("durations").jsonArray) {
            val (seconds, text) = c.jsonArray.map { it.jsonPrimitive }
            assertEquals(text.content, SavedFlightText.duration(seconds.double))
        }
        for (c in cases("radio")) {
            val flights = c.getValue("rockets").jsonArray.map { FlightFigures(rocketId = it.jsonPrimitive.int) }
            assertEquals(
                c.getValue("titles").jsonArray.map { it.jsonPrimitive.content },
                flights.indices.map { SavedFlightText.radioTitle(it, flights) },
            )
        }
        assertEquals(file.text("radioNote"), SavedFlightText.RADIO_NOTE)
        for ((key, landed) in listOf("landed" to true, "heard" to false)) {
            assertEquals(
                file.getValue("radioLanding").jsonObject.text(key),
                SavedFlightText.landing(FlightLanding(1.0, 1.0, landed), byRadio = true),
            )
        }
    }
}
