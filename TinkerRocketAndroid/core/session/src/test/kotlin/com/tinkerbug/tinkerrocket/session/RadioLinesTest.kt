package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.double
import kotlinx.serialization.json.floatOrNull
import kotlinx.serialization.json.int
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * What the dashboard says beside the radio bars (#2157, `T10-S3`, `T10-S6`,
 * `T10-S10`, `T05-S7`), against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/radio_lines.json). iOS twin:
 * RadioLinesTests.swift.
 */
class RadioLinesTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("radio_lines.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(list: String, atLeast: Int): List<JsonObject> =
        file.getValue(list).jsonArray.map { it.jsonObject }.also {
            assertTrue(it.size >= atLeast, "the file lost its cases")
        }

    private fun JsonObject.value(k: String): JsonPrimitive = getValue(k).jsonPrimitive
    private fun JsonObject.textOrNull(k: String) = get(k)?.takeIf { it !is JsonNull }?.jsonPrimitive?.content

    @Test
    fun packetsOfAnotherNetwork() {
        for (c in cases("otherNetwork", 13)) {
            val got = RadioLines.otherNetwork(
                drops = c.value("drops").intOrNull, heard = c.value("heard").intOrNull,
                baseId = c.value("base").intOrNull, appId = c.value("app").int,
                trackingHealthy = c.value("tracking").boolean, canPickChannel = c.value("channel").boolean,
            )
            val expect = c.getValue("expect").takeIf { it !is JsonNull }?.jsonArray
                ?.let { RadioLines.Line(it[0].jsonPrimitive.content, it[1].jsonPrimitive.boolean) }
            assertEquals(expect, got, c.textOrNull("name"))
        }
    }

    @Test
    fun whetherAnotherChannelCanBePicked() {
        for (c in cases("pickChannel", 13)) {
            assertEquals(
                c.value("expect").boolean,
                RadioLines.canPickChannel(
                    c.value("hopOff").booleanOrNull, c.value("region").intOrNull, c.value("bw").floatOrNull,
                    c.value("flying").boolean,
                ),
                c.textOrNull("name"),
            )
        }
    }

    @Test
    fun whetherAnotherNetworkIsOnTheChannel() {
        for (c in cases("onChannel", 9)) {
            fun channel(mhz: JsonPrimitive) = RadioLines.OthersOnChannel.Channel(mhz.floatOrNull, hopDisabled = true)
            val others = RadioLines.OthersOnChannel()
            var last: JsonPrimitive? = null
            for (frame in c.getValue("frames").jsonArray) {
                val (at, count, mhz) = frame.jsonArray.map { it.jsonPrimitive }
                others.report(count.intOrNull, channel(mhz), at.double)
                last = mhz
            }
            val on = c["on"]?.jsonPrimitive ?: last!!
            assertEquals(c.value("expect").boolean, others.isHeard(channel(on), c.value("now").double), c.textOrNull("name"))
        }
    }

    @Test
    fun theBannerOfABaseStationThatHeardNoRocket() {
        for (c in cases("waiting", 3)) {
            val expect = c.getValue("expect").jsonArray.map { it.jsonPrimitive.content }
            assertEquals(expect, RadioLines.waiting(c.value("region").intOrNull).toList(), c.textOrNull("name"))
        }
    }

    @Test
    fun aRocketLostOnAChosenChannel() {
        for (c in cases("lost", 15)) {
            assertEquals(
                c.textOrNull("expect"),
                RadioLines.lostOnChannel(
                    ageSec = c.value("age").double, state = c.textOrNull("state")!!,
                    othersAgeSec = c.getValue("others").jsonArray.map { it.jsonPrimitive.double },
                    othersInFlight = c.value("othersFlying").boolean, hopDisabled = c.value("hopOff").booleanOrNull,
                    region = c.value("region").intOrNull, freqMHz = c.value("mhz").floatOrNull,
                    scanning = c.value("scanning").boolean,
                ),
                c.textOrNull("name"),
            )
        }
    }
}
