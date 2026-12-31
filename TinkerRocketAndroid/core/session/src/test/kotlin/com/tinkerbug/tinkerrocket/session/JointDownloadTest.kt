package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * One download for both logs of a flight (#2210): which of the base station's
 * logs comes with a rocket's flight, and the words, against the cases both
 * apps share (tests_cpp/fixtures/app_behavior/joint_download.json). iOS twin:
 * JointDownloadTests.swift.
 */
class JointDownloadTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("joint_download.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(list: String, atLeast: Int): List<JsonObject> {
        val cases = file.getValue(list).jsonArray.map { it.jsonObject }
        assertTrue(cases.size >= atLeast, "$list lost its cases")
        return cases
    }

    private fun JsonObject.text(k: String) = getValue(k).jsonPrimitive.contentOrNull

    private fun text(pick: JointDownload.Pick): String = when (pick) {
        is JointDownload.Pick.Log -> pick.name
        JointDownload.Pick.NextPage -> "nextPage"
        JointDownload.Pick.NoLog -> "noLog"
        JointDownload.Pick.CannotTell -> "cannotTell"
    }

    @Test
    fun whichLogComesWithAFlight() {
        for (c in cases("pick", 21)) {
            val pick = JointDownload.pick(
                flight = c.text("flight")!!,
                logs = c.getValue("logs").jsonArray.map { it.jsonPrimitive.content },
                more = c.getValue("more").jsonPrimitive.boolean,
            )
            assertEquals(c.text("expect"), text(pick), c.text("name"))
        }
    }

    @Test
    fun theTimeInAName() {
        for (c in cases("time", 13)) {
            val name = c.text("name")!!
            val expect = c.getValue("expect").takeUnless { it is JsonNull }?.jsonPrimitive?.long
            assertEquals(expect, JointDownload.timeInName(name), name)
        }
    }

    @Test
    fun theWords() {
        val texts = file.getValue("texts").jsonObject
        assertEquals(texts.text("before"), JointDownload.BEFORE)
        assertEquals(texts.text("getting"), JointDownload.GETTING)
        val outcomes = texts.getValue("outcome").jsonObject
        assertEquals(JointDownload.Outcome.entries.size, outcomes.size)
        for (outcome in JointDownload.Outcome.entries) {
            val key = outcomes.keys.first { it.equals(outcome.name.replace("_", ""), ignoreCase = true) }
            assertEquals(outcomes.text(key), JointDownload.text(outcome), key)
        }
    }
}
