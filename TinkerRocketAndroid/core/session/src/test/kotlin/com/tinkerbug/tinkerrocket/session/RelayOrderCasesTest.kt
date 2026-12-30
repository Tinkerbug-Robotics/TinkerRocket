package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.double
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.fail

/**
 * Whether the rocket took an order sent through a base station, against the
 * cases both apps share (tests_cpp/fixtures/app_behavior/relay_commands.json,
 * whose `_comment` is the format).  iOS twin: RelayOrderCasesTests.swift.
 */
class RelayOrderCasesTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("relay_commands.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun JsonObject.text(key: String): String? = this[key]?.jsonPrimitive?.contentOrNull
    private fun expected(one: JsonObject): List<String?>? =
        (one["text"] as? JsonArray)?.map { it.jsonPrimitive.contentOrNull }
    private fun RelayOrder.Line?.plain(): List<String?>? = this?.let { listOf(it.text, it.level.name.lowercase()) }

    private fun camel(name: String): String =
        name.lowercase().split('_').let { it[0] + it.drop(1).joinToString("") { w -> w.replaceFirstChar(Char::uppercase) } }

    @Test
    fun everyCaseOfTheSharedFile() {
        val cases = file.getValue("cases").jsonArray.map { it.jsonObject }
        if (cases.size < 19) fail("the file lost its cases")
        val sent = 2_000_000_000L
        for (one in cases) {
            val name = one.text("name")
            val order = RelayOrder(
                RelayOrder.Kind.entries.single { camel(it.name) == one.text("kind") },
                on = one.getValue("on").jsonPrimitive.boolean, rocketId = 1, sentAtMs = sent,
                gapMs = one["gapMs"]?.jsonPrimitive?.long ?: 0,
            )
            fun at(key: String): Long? = one.getValue(key).jsonPrimitive.doubleOrNull?.let { sent + (it * 1000).toLong() }
            val outcome = order.outcome(one.getValue("says").jsonPrimitive.boolean, at("heard"), at("at")!!)
            assertEquals(one.text("outcome"), camel(outcome.name), name)
            assertEquals(expected(one), order.line(outcome).plain(), name)
        }
    }

    @Test
    fun theWaitFollowsTheGapBetweenFrames() {
        for (pair in file.getValue("waits").jsonArray) {
            val (gap, wait) = pair.jsonArray.map { it.jsonPrimitive.double }
            assertEquals((wait * 1000).toLong(), RelayOrder.waitMs(gap.toLong()), "$pair")
        }
    }

    @Test
    fun theSimulationBannerSaysThatItWasOnlySent() {
        for (one in file.getValue("banner").jsonArray.map { it.jsonObject }) {
            val open = RelayOrder.Open(
                RelayOrder(RelayOrder.Kind.SIMULATION, one.getValue("on").jsonPrimitive.boolean, rocketId = 1, sentAtMs = 0, gapMs = 0),
                RelayOrder.Outcome.entries.single { camel(it.name) == one.text("outcome") },
            )
            val finished = one.getValue("finished").jsonPrimitive.boolean
            assertEquals(
                one.getValue("words").jsonArray.map { it.jsonPrimitive.content },
                listOf(SimBanner.title(finished, open), SimBanner.detail(finished, open)), one.text("name"),
            )
        }
    }
}
