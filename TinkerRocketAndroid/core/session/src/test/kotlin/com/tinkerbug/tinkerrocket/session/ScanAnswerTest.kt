package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.FrequencyScanSample
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.double
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.float
import kotlinx.serialization.json.floatOrNull
import kotlinx.serialization.json.int
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * What a frequency scan means and what it covers (#2157 `GAP-U21`), against the
 * cases both apps share (tests_cpp/fixtures/app_behavior/scan_answer.json). iOS
 * twin: ScanAnswerTests.swift.
 */
class ScanAnswerTest {

    private val file: JsonObject = run {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("scan_answer.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun JsonElement.list(key: String, atLeast: Int): List<JsonObject> =
        jsonObject.getValue(key).jsonArray.map { it.jsonObject }
            .also { assertTrue(it.size >= atLeast, "the file lost its cases: $key") }

    private operator fun JsonObject.invoke(key: String) = getValue(key).jsonPrimitive

    @Test
    fun `what a scan means`() {
        for (c in file.list("answers", 37)) {
            val name = c("name").content
            val scan = c.getValue("scan").jsonObject
            val at = scan["at"]?.jsonObject.orEmpty()
            val samples = List(scan("count").int) { i ->
                FrequencyScanSample(
                    scan("start").float + (scan("step").float * i) / 1000f,
                    at["$i"]?.jsonPrimitive?.int ?: scan("level").int,
                )
            }
            val got = ScanAnswer.of(
                samples, c("hopping").boolean, c("bw").floatOrNull, c("region").intOrNull, c("current").floatOrNull,
                ownHeard = c["own"]?.jsonPrimitive?.boolean ?: false,
                othersHeard = c["others"]?.jsonPrimitive?.boolean ?: false,
            )
            val want = c.getValue("expect")
            if (want is JsonNull) {
                assertNull(got, name)
                continue
            }
            assertNotNull(got, name)
            val (warns, title, detail) = want.jsonArray.map { it.jsonPrimitive }
            assertEquals(Triple(warns.boolean, title.content, detail.content), Triple(got.warns, got.title, got.detail), name)
            val move = c("moveTo").floatOrNull
            assertTrue(if (move == null) got.moveToMHz == null else ScanChannelPick.sameChannel(move, got.moveToMHz), "$name: ${got.moveToMHz}")
            assertEquals(c("noisy").int, got.shown.count { got.isNoisy(it.rssiDbm) }, "$name: orange bars")
            assertEquals(got.shown.sortedBy { it.freqMhz }, got.shown, name)
            c["offers"]?.let { assertEquals(it.jsonPrimitive.int, got.offer.size, "$name: channels to choose from") }
        }
    }

    private fun range(three: JsonArray, dwell: Double): ScanRange =
        three.map { it.jsonPrimitive.double }.let { (start, stop, step) -> ScanRange(start, stop, step, dwell) }

    @Test
    fun `what a scan covers`() {
        for (c in file.list("ranges", 15)) {
            val name = c("name").content
            val got = ScanRange.of(c("region").intOrNull, c("bw").floatOrNull, c("hopping").boolean)
            assertEquals(range(c.getValue("range").jsonArray, dwell = 30.0), got, name)
            assertEquals(c("channels").int, got.channels, name)
            assertEquals(c("text").content, got.text, name)
            assertNull(got.problem, name)
        }
        // Every region's own range holds a channel to change to.
        for (p in LoraRegionTable.profiles) {
            val bw = p.rendezvousBwKHz.toFloat()
            val r = ScanRange.of(p.code, bw, hopping = false)
            assertNull(r.problem, p.name)
            val samples = List(r.channels) {
                FrequencyScanSample(r.startMHz.toFloat() + (r.stepKHz.toFloat() * it) / 1000f, -110)
            }
            assertTrue(ScanChannelPick.choices(samples, bw, p.code).isNotEmpty(), p.name)
            // The base station counts them as many (firmware startScan, in Float).
            val span = (r.sentStopMHz - r.startMHz.toFloat()) * 1000f
            assertEquals(r.channels, (span / r.stepKHz.toFloat()).toInt() + 1, p.name)
        }
        for (pair in file.getValue("numbers").jsonArray) {
            val (typed, number) = pair.jsonArray.map { it.jsonPrimitive }
            assertEquals(number.double, ScanRange.number(typed.content), typed.content)
        }
        for (c in file.list("waits", 3)) {
            assertEquals(c("seconds").double, ScanStart.resultWaitSec(c("channels").int, c("dwell").double), 0.001)
        }
        for (c in file.list("problems", 8)) {
            val r = range(c.getValue("range").jsonArray, c("dwell").double)
            assertEquals(c("expect").contentOrNull, r.problem, "$r")
        }
    }

    @Test
    fun `the channel that the page stands on`() {
        for (c in file.list("picks", 6)) {
            val offer = c.getValue("offer").jsonArray.map { FrequencyScanSample(it.jsonPrimitive.float, -110) }
            val answer = ScanAnswer(false, "", "", c("moveTo").floatOrNull, offer, noisyAboveDbm = -95, offer = offer)
            assertEquals(c("expect").floatOrNull, answer.picked(c("pick").floatOrNull, c("current").floatOrNull), c("name").content)
        }
    }

    @Test
    fun `the words and the bars`() {
        val intro = file.getValue("intro").jsonObject
        assertEquals(intro("title").content, ScanStart.INTRO_TITLE)
        for (c in intro.list("cases", 2)) assertEquals(c("expect").content, ScanStart.intro(c("channels").int, c("dwell").double))
        val running = file.getValue("running").jsonObject
        assertEquals(running("title").content, ScanStart.RUNNING_TITLE)
        for (c in running.list("cases", 5)) {
            val left = c("left").intOrNull
            assertEquals(c("expect").content, ScanStart.running(left))
            val done = ScanStart.done(left, c("channels").int, c("dwell").double)
            val want = c("done").doubleOrNull
            if (want == null) assertNull(done, "$c") else assertEquals(want, done!!, 0.005, "$c")
        }
        for (pair in file.getValue("bars").jsonArray) {
            val (dbm, height) = pair.jsonArray.map { it.jsonPrimitive.int }
            assertEquals(height, ScanAnswer.barHeight(dbm), "$dbm dBm")
        }
        for (c in file.list("rows", 4)) {
            assertEquals(
                c("expect").content,
                ScanChannelPick.rowText(c("mhz").float, c("quietest").boolean, c("now").boolean, c("noisy").boolean),
            )
        }
        for (c in file.list("changes", 1)) {
            assertEquals(c("button").content, ScanChannelPick.changeLabel(c("mhz").float))
            assertEquals(c("title").content, ScanChannelPick.confirmTitle(c("mhz").float))
            assertEquals(c("message").content, ScanChannelPick.CONFIRM_MESSAGE)
        }
    }
}
