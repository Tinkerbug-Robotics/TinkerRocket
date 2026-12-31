package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import java.io.File
import java.time.ZoneOffset
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.double
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long

/**
 * Walking to the rocket: the height under the arrow and what a saved landing
 * has to pass on, by the cases both apps share
 * (tests_cpp/fixtures/app_behavior/walk_to_rocket.json). iOS twin:
 * WalkToRocketTests.swift.
 */
class WalkToRocketTest {

    private val shared = Json.parseToJsonElement(
        File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("walk_to_rocket.json").readText(),
    ).jsonObject

    private fun cases(block: String, count: Int) =
        shared[block]!!.jsonArray.map { it.jsonObject }.also { assertEquals(count, it.size, "the file lost its cases") }

    private fun JsonObject.str(k: String) = this[k]!!.takeIf { it !is JsonNull }?.jsonPrimitive?.content
    private fun JsonObject.num(k: String) = this[k]!!.takeIf { it !is JsonNull }?.jsonPrimitive?.double

    @Test
    fun theHeightUnderTheArrow() {
        for (c in cases("heights", 8)) {
            val phone = c.num("phoneM")?.let { PhoneHeight(it, c.num("accuracyM")!!) }
            val units = if (c.str("system") == "metric") UnitSystem.METRIC else UnitSystem.IMPERIAL
            assertEquals(c.str("text"), ArrowText.height(c.num("rocketM"), phone, units), c.str("name"))
        }
    }

    @Test
    fun theBearingBesideTheDistance() {
        val cases = shared["bearings"]!!.jsonArray.map { it.jsonArray }
        assertEquals(8, cases.size)
        for ((deg, text) in cases) assertEquals(text.jsonPrimitive.content, ArrowText.bearing(deg.jsonPrimitive.double))
    }

    @Test
    fun theHeightAFixKeeps() {
        for (c in cases("fixHeights", 3)) {
            val t = assertNotNull(TelemetryData.decode(c["packet"].toString()), c.str("name"))
            val fix = assertNotNull(LastValidRocketFix.fromTelemetry(t, rocketId = 1, nowMillis = 0), c.str("name"))
            assertEquals(c.num("altitudeM"), fix.altitude?.aboveEllipsoidM, c.str("name"))
        }
    }

    /**
     * On Bluetooth and on the radio at once, a rocket's packets come by turns,
     * and only the radio's have a height.
     */
    @Test
    fun theHeightStaysBetweenTheRadiosPackets() {
        fun fix(s: Long, height: Double? = null) = LastValidRocketFix(
            1, 39.0, -76.0, 8, s * 1000, height?.let { LastValidRocketFix.Altitude(it, s * 1000) },
        )
        val radio = fix(100, height = 300.0)
        var last = radio
        for (s in listOf(101L, 130, 160)) {
            last = fix(s).keepingAltitude(last)
            assertEquals(radio.altitude, last.altitude, "$s")
        }
        assertNull(fix(161).keepingAltitude(last).altitude, "it is a minute old")
        assertEquals(310.0, fix(161, height = 310.0).keepingAltitude(last).altitude?.aboveEllipsoidM)
        assertNull(fix(161).keepingAltitude(null).altitude)
    }

    @Test
    fun whatASavedLandingPassesOn() {
        for (c in cases("places", 5)) {
            fun at(k: String) = c[k]!!.takeIf { it !is JsonNull }?.jsonObject
            val landing = SavedLanding(
                id = "1", rocketName = c.str("name")!!, networkId = 5, rocketId = 1,
                launchedAtMs = 1_796_566_000_000, lastHeardAtMs = 1_796_566_440_000,
                lastPosition = at("heard")?.let {
                    SavedLanding.Position(it.num("lat")!!, it.num("lon")!!, null, 8, it["ms"]!!.jsonPrimitive.long)
                },
                prediction = at("predicted")?.let {
                    val radius = if (c["rough"]?.jsonPrimitive?.boolean == true) 0.0 else 40.0
                    SavedLanding.Prediction(it.num("lat")!!, it.num("lon")!!, radius, 100.0, it["ms"]!!.jsonPrimitive.long)
                },
                landedAtMs = 1_796_566_440_000.takeIf { c["landed"]!!.jsonPrimitive.boolean },
            )
            val places = SavedLandingText.places(landing, ZoneOffset.UTC)
            assertEquals(
                c["places"]!!.jsonArray.map { p -> p.jsonArray.map { it.jsonPrimitive.content } },
                places.map { listOf(it.title, it.shared) },
            )
            assertTrue(places.all { it.shared.endsWith(": " + it.position) })
            // The map goes to the first one.
            assertEquals(landing.walkTarget(), places.firstOrNull()?.let { it.latitude to it.longitude })
        }
    }
}
