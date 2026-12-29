package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.double
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive

/** The cases both apps share, in map_plate.json (iOS RocketPlateTests). */
class RocketPlateTextTest {

    private val shared = Json.parseToJsonElement(
        File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("map_plate.json").readText(),
    ).jsonObject

    private fun cases(block: String) =
        shared[block]!!.jsonArray.map { it.jsonObject }.also { assertEquals(3, it.size, "the fixture lost its cases") }

    private fun JsonObject.str(k: String) = this[k]!!.jsonPrimitive.content
    private fun JsonObject.num(k: String) = this[k]!!.jsonPrimitive.double
    private fun JsonObject.int(k: String) = this[k]!!.jsonPrimitive.int

    @Test
    fun aFixIsAsOldAsItsPacket() {
        for (c in cases("heard")) {
            val t = assertNotNull(TelemetryData.decode(c["packet"].toString()), c.str("name"))
            val fix = assertNotNull(LastValidRocketFix.fromTelemetry(t, rocketId = 1, nowMillis = 100_000), c.str("name"))
            assertEquals(c.int("agoS") * 1000L, 100_000 - fix.fixEpochMillis, c.str("name"))
        }
    }

    @Test
    fun theWordsOnThePlate() {
        for (c in cases("plate")) {
            val units = if (c.str("system") == "metric") UnitSystem.METRIC else UnitSystem.IMPERIAL
            assertEquals(c.str("fix"), RocketPlateText.lastFix(c.int("ageS") * 1000L, c.int("sats")), c.str("name"))
            assertEquals(
                c.str("away"), RocketPlateText.away(PinnedRow.Away(c.num("distanceM"), c.num("bearingDeg")), units), c.str("name"),
            )
        }
        val p = shared["position"]!!.jsonObject
        assertEquals(p.str("text"), RocketPlateText.position(LastValidRocketFix(1, p.num("lat"), p.num("lon"), 8, 0)))
    }
}
