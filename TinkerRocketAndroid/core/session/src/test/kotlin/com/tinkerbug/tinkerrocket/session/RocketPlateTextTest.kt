package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlinx.coroutines.test.runTest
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

    private fun cases(block: String, count: Int = 3) =
        shared[block]!!.jsonArray.map { it.jsonObject }
            .also { assertEquals(count, it.size, "the fixture lost its cases") }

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
        for (c in cases("plate", count = 4)) {
            val units = if (c.str("system") == "metric") UnitSystem.METRIC else UnitSystem.IMPERIAL
            assertEquals(c.str("fix"), RocketPlateText.lastFix(c.int("ageS") * 1000L, c.int("sats")), c.str("name"))
            assertEquals(
                c.str("away"), RocketPlateText.away(PinnedRow.Away(c.num("distanceM"), c.num("bearingDeg")), units), c.str("name"),
            )
        }
        val p = shared["position"]!!.jsonObject
        assertEquals(p.str("text"), RocketPlateText.position(LastValidRocketFix(1, p.num("lat"), p.num("lon"), 8, 0)))
    }

    /** #2157, T05-S1: the base station remembers a fix from before this phone was listening. */
    @Test
    fun theFixTheBaseStationRemembers() = runTest {
        for (c in cases("kept", count = 10)) {
            val name = c.str("name")
            val h = fleetHarness()
            testScheduler.advanceTimeBy(1_000_000 - testScheduler.currentTime)
            (c["before"] as? JsonObject)?.let { b ->
                val heard = TelemetryData(
                    latitude = b.num("lat"), longitude = b.num("lon"), numSats = 9,
                    dataStatus = TelemetryData.DataStatus.STALE, dataAgeMs = b.int("agoS") * 1000L,
                )
                assertNotNull(h.fleet.recordRocketFix(heard, RocketKey(5, 1)), name)
            }
            val t = assertNotNull(TelemetryData.decode(c["packet"].toString()), name)
            val fix = h.fleet.recordRocketFix(t, RocketKey(5, 1))
            val expect = c["fix"] as? JsonObject
            if (expect == null) {
                assertNull(fix, name)
                continue
            }
            assertNotNull(fix, name)
            assertEquals(expect.num("lat"), fix.latitude, 1e-9, name)
            assertEquals(expect.num("lon"), fix.longitude, 1e-9, name)
            assertEquals(expect.int("agoS") * 1000L, testScheduler.currentTime - fix.fixEpochMillis, name)
        }
    }

    /** What records a flight frame by frame must not take it for where the rocket is now. */
    @Test
    fun theRememberedFixIsNotThisPacketsPosition() {
        val t = assertNotNull(
            TelemetryData.decode("""{"rid":1,"st":"INFLIGHT","nsat":0,"fla":39.1,"flo":-76.2,"fag":90}"""),
        )
        assertNull(t.latitude)
        assertNull(LastValidRocketFix.fromTelemetry(t, rocketId = 1, nowMillis = 100_000))
    }

    @Test
    fun theColorOfAnAge() {
        for (c in cases("grade", count = 14)) {
            val got = AgeGrade.of((c.num("ageS") * 1000).toLong(), (c.num("gapS") * 1000).toLong())
            assertEquals(c.str("grade"), got.name.lowercase(), c.toString())
        }
    }
}
