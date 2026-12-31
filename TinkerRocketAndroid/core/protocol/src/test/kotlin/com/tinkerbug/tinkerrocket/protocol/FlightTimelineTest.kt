package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.double
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals

/**
 * What the flight chart marks, its time and its readings (#2157, T08-S13;
 * tests_cpp/fixtures/app_behavior/flight_timeline.json). iOS twin:
 * FlightTimelineTests.swift.
 */
class FlightTimelineTest {

    private val file = Json.parseToJsonElement(
        File(System.getProperty("tr.appBehaviorFixtures")!!).resolve("flight_timeline.json").readText(),
    ).jsonObject

    private fun cases(key: String): List<JsonObject> = file.getValue(key).jsonArray.map { it.jsonObject }
    private fun JsonObject.text(key: String) = getValue(key).jsonPrimitive.content
    private fun JsonObject.number(key: String) = getValue(key).jsonPrimitive.doubleOrNull
    private fun JsonObject.numbers(key: String) = getValue(key).jsonArray.map { it.jsonPrimitive.double }

    @Test
    fun whatIsMarkedAndWhereTimeStarts() {
        for (c in cases("timelines")) {
            val name = c.text("name")
            val csv = c.getValue("csv").jsonArray.joinToString("\n") { it.jsonPrimitive.content }
            val timeline = FlightTimeline.of(CsvParser.parse(csv), c.number("burnout_time_s"))
            assertEquals(c.number("launch_s"), timeline.launchS, name)
            assertEquals(c.text("axis"), timeline.axisTitle, name)
            val events = c.getValue("events").jsonArray.map { it.jsonArray }
            assertEquals(events.map { it[0].jsonPrimitive.content }, timeline.events.map { it.label }, name)
            events.zip(timeline.events) { expected, event ->
                assertEquals(expected[1].jsonPrimitive.double, event.timeS, 1e-9, "$name: ${event.label}")
            }
        }
    }

    @Test
    fun timesAndReadings() {
        for (c in cases("times")) {
            val timeline = FlightTimeline(launchS = if (c.getValue("from_launch").jsonPrimitive.boolean) 4.0 else null)
            assertEquals(c.text("text"), timeline.time(c.number("s")!!, c.getValue("decimals").jsonPrimitive.int))
        }
        for (c in cases("readings")) {
            assertEquals(c.text("name"), ChartReading.name(c.text("column")))
            assertEquals(c.text("text"), ChartReading.text(c.number("value")!!, c.text("column")))
        }
        for (c in cases("nearest")) {
            assertEquals(c.getValue("index").jsonPrimitive.int, ChartReading.nearest(c.numbers("x"), c.number("to")!!), "$c")
        }
    }

    @Test
    fun labelsDontCoverEachOther() {
        for (c in cases("label_rows")) {
            val spans = c.getValue("spans").jsonArray.map { it.jsonArray[0].jsonPrimitive.double to it.jsonArray[1].jsonPrimitive.double }
            assertEquals(
                c.getValue("rows").jsonArray.map { it.jsonPrimitive.int },
                FlightTimeline.rows(spans, c.number("gap")!!),
                c.text("name"),
            )
        }
    }
}
