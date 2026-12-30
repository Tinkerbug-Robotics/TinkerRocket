package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.fail

/**
 * The pyro card's state, lines, marks and footer, against the cases both apps
 * share (tests_cpp/fixtures/app_behavior/pyro_card.json, whose `_comment` is
 * the format).  iOS twin: PyroLadderCasesTests.swift.
 */
class PyroLadderCasesTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("pyro_card.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private val cases: List<JsonObject> by lazy { file.getValue("cases").jsonArray.map { it.jsonObject } }

    private fun ladder(one: JsonObject): PyroLadder {
        val nowMs = 2_000_000_000L
        return PyroLadder.of(
            telemetry(one),
            relayed = one.flag("relayed"),
            freshness = freshness(one["fresh"], nowMs),
            nowMs = nowMs,
            powerOffSent = one.flag("powerOffSent"),
            poweringOn = one.flag("poweringOn"),
            linkDown = one.flag("linkDown"),
        )
    }

    @Test
    fun everyCaseOfTheSharedFile() {
        if (cases.size < 70) fail("the file lost its cases")
        val failures = mutableListOf<String>()
        for (one in cases) {
            val name = one.text("name")
            val got = ladder(one)
            val pairs = listOf(
                "state" to (one.text("state") to got.state.word),
                "title" to ("Pyro ${one.text("state")}" to got.title),
                "lines" to (plain(one.getValue("lines")) to got.lines.map { listOf(it.text, it.level.name.lowercase()) }),
                "marks" to (plain(one.getValue("marks")) to got.marks.map { it?.text }),
                "footer" to (one.text("footer") to got.footer),
            )
            for ((key, pair) in pairs) {
                if (pair.first != pair.second) {
                    failures += "$name: $key\n  expected ${pair.first}\n  got      ${pair.second}"
                }
            }
        }
        if (failures.isNotEmpty()) fail("${failures.size} differences:\n" + failures.joinToString("\n"))
    }

    /** A wrong SAFE is worse than no word: every way to it is in the file, and each is a live Bluetooth frame. */
    @Test
    fun safeOnlyOfLiveBluetoothDataWithThePowerOff() {
        val safe = cases.filter { ladder(it).state == PyroLadder.State.SAFE }
        assertEquals(listOf("off by live Bluetooth data"), safe.map { it.text("name") })
        // And from no frame of the file once anything stands in the way.
        val notLive: List<(JsonObject) -> JsonObject> = listOf(
            { it + ("relayed" to JsonPrimitive(true)) },
            { it + ("poweringOn" to JsonPrimitive(true)) },
            { it + ("linkDown" to JsonPrimitive(true)) },
            { it + ("powerOffSent" to JsonPrimitive(true)) },
            { it + ("fresh" to JsonObject(mapOf("stale" to JsonPrimitive(4)))) },
            { it + ("fresh" to JsonObject(mapOf("lost" to JsonPrimitive(90)))) },
            { it + ("fresh" to JsonPrimitive("never")) },
        )
        for (one in cases) for (change in notLive) {
            val changed = change(one)
            assertEquals(false, ladder(changed).state == PyroLadder.State.SAFE, "${one.text("name")}: $changed")
        }
    }

    /**
     * Through a base station neither SAFE nor FIRING. And without a word of the
     * rocket's on its charges ("pr") no channel is said to have fired or not:
     * that must never come of a missing report.
     */
    @Test
    fun whatTheRadioCannotSay() {
        for (one in cases) {
            val frame = (one["frame"] as? JsonObject ?: JsonObject(emptyMap())) + ("pr" to JsonNull)
            val relayed = one + ("relayed" to JsonPrimitive(true)) + ("frame" to JsonObject(frame)) -
                "powerOffSent" - "poweringOn" - "linkDown"
            val got = ladder(relayed)
            val name = one.text("name")
            assertEquals(true, got.state in setOf(State.ARMED, State.LOCKED, State.NOT_KNOWN), name)
            assertEquals(true, got.marks.all { it == null || it == PyroLadder.Mark.NOT_REPORTED }, name)
            assertNotNull(got.footer, name)
            assertEquals(false, got.lines.any { "FIRED." in it.text || "not fired" in it.text }, name)
        }
        // On its own link there is no footer.
        for (one in cases.filter { !it.flag("relayed") }) assertEquals(null, ladder(one).footer, one.text("name"))
    }

    /** LOCKED never stands without the charge words (docs/glossary.md). */
    @Test
    fun lockedAlwaysWithTheChargeWords() {
        val locked = cases.filter { ladder(it).state == State.LOCKED }
        if (locked.size < 12) fail("the file lost its landed cases")
        for (one in locked) {
            val lines = ladder(one).lines
            // The firmware without a health word that fired nothing says only that it is locked.
            assertEquals(true, lines.size >= 2, "${one.text("name")}: $lines")
        }
    }

    @Test
    fun theWordsOfPowerOn() {
        val words = file.getValue("powerOn").jsonObject
        assertEquals(
            listOf("caption", "busyCaption").map { words.text(it) },
            listOf(PowerOnText.CAPTION, PowerOnText.BUSY_CAPTION),
        )
    }

    @Test
    fun theWordsBesideTheCard() {
        val notes = file.getValue("relayNotes").jsonObject
        assertEquals(
            listOf(notes.text("unknown"), notes.text("owed"), file.text("sharedSwitch")),
            listOf(PyroRocket.UNKNOWN_NOTE, PyroRocket.OWED_NOTE, PyroChannelText.SHARED_SWITCH),
        )
    }

    // ── Reading a case (as PinnedRowCasesTest does) ───────────────────────

    private fun JsonObject.text(key: String): String? = this[key]?.jsonPrimitive?.contentOrNull
    private fun JsonObject.flag(key: String): Boolean = this[key]?.jsonPrimitive?.boolean ?: false
    private operator fun JsonObject.plus(pair: Pair<String, JsonElement>) = JsonObject(toMap() + pair)
    private operator fun JsonObject.minus(key: String) = JsonObject(toMap() - key)

    private fun telemetry(one: JsonObject): TelemetryData {
        val frame = (file.getValue("frame").jsonObject + (one["frame"]?.jsonObject ?: emptyMap()))
            .filterValues { it !is JsonNull }.toMutableMap()
        val own = one["health"]
        if (own !is JsonPrimitive) {
            val health = file.getValue("health").jsonObject + (own?.jsonObject ?: emptyMap())
            frame["h"] = JsonPrimitive(word(health))
        }
        return assertNotNull(TelemetryData.decode(JsonObject(frame)), one.text("name"))
    }

    /** RocketComputerTypes.h, SH_*_SHIFT. */
    private fun word(health: Map<String, JsonElement>): Int {
        val code = mapOf("na" to 0, "ok" to 1, "degraded" to 2, "bad" to 3)
        var h = 0
        val single = mapOf(
            "baro" to 0, "imu" to 2, "ekf" to 4, "mag" to 6, "gnss" to 8, "batt" to 10, "storage" to 20, "absent" to 22,
        )
        for ((key, shift) in single) {
            h = h or (code.getValue(health.getValue(key).jsonPrimitive.content) shl shift)
        }
        for ((key, shift) in mapOf("pyro" to 12, "measured" to 24)) {
            health.getValue(key).jsonArray.forEachIndexed { i, state ->
                h = h or (code.getValue(state.jsonPrimitive.content) shl (shift + i * 2))
            }
        }
        return h
    }

    private fun freshness(fresh: JsonElement?, nowMs: Long): RocketFreshness {
        if (fresh is JsonPrimitive && fresh.content == "never") return RocketFreshness.Lost(null)
        if (fresh !is JsonObject) return RocketFreshness.Live
        fun ms(key: String): Long? = fresh[key]?.jsonPrimitive?.int?.let { it * 1000L }
        ms("paced")?.let { return RocketFreshness.Paced(it, ms("every")!!) }
        ms("stale")?.let { return RocketFreshness.Stale(it) }
        return RocketFreshness.Lost(nowMs - ms("lost")!!)
    }

    private fun plain(e: JsonElement): Any? = when (e) {
        is JsonNull -> null
        is JsonArray -> e.map(::plain)
        is JsonPrimitive -> e.content
        is JsonObject -> fail("an object in an expected value")
    }
}

private typealias State = PyroLadder.State
