package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.double
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * The words of the Flights / LoRa Logs screen (#2157, T08-S1 to T08-S5),
 * against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/files_text.json). iOS twin:
 * FilesTextTests.swift.
 */
class FilesTextTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("files_text.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(list: String, atLeast: Int): List<JsonObject> {
        val cases = file.getValue(list).jsonArray.map { it.jsonObject }
        assertTrue(cases.size >= atLeast, "$list lost its cases")
        return cases
    }

    private fun JsonObject.bool(k: String) = getValue(k).jsonPrimitive.boolean
    private fun JsonObject.text(k: String) = getValue(k).jsonPrimitive.contentOrNull
    private fun JsonObject.long(k: String) = getValue(k).jsonPrimitive.long

    private fun state(of: String?) = FilesEmptyState.entries.first { it.name.equals(of, ignoreCase = true) }

    private fun reason(of: String?) =
        DownloadFailure.entries.first { it.name.replace("_", "").equals(of, ignoreCase = true) }

    @Test
    fun whatStandsWhereTheListWouldBe() {
        for (c in cases("empty", 5)) {
            val got = FilesText.emptyState(c.bool("baseStation"), c.bool("telemetry"), c.bool("railOn"))
            assertEquals(state(c.text("expect")), got, c.text("name"))
        }
        for (c in cases("emptyTexts", 4)) {
            val state = state(c.text("state"))
            assertEquals(c.text("title"), FilesText.emptyTitle(state, c.bool("baseStation")))
            assertEquals(c.text("text"), FilesText.emptyText(state))
        }
    }

    @Test
    fun aFailedDownloadSaysWhatToDo() {
        val cases = cases("failure", 13)
        for (c in cases) {
            val got = FilesText.failure(
                reason(c.text("reason")), c.bool("baseStation"), c.bool("telemetry"), c.bool("railOn"),
                c.text("state")!!,
            )
            assertEquals(c.text("expect"), got)
        }
        assertEquals(DownloadFailure.entries.toSet(), cases.map { reason(it.text("reason")) }.toSet())
    }

    @Test
    fun deletingSaysWhatThePhoneHas() {
        for (c in cases("delete", 9)) {
            val saved = c.getValue("saved").jsonArray.map { it.jsonPrimitive.boolean }
            assertEquals(c.text("expect"), FilesText.delete(c.text("title")!!, saved, c.bool("baseStation")), c.text("name"))
        }
    }

    @Test
    fun sizesAndTimes() {
        for (c in cases("size", 5)) assertEquals(c.text("expect"), FilesText.size(c.long("bytes")))
        for (c in cases("estimate", 5)) assertEquals(c.text("expect"), FilesText.estimate(c.long("bytes")))
        for (c in cases("progress", 9)) {
            val rate = TransferRate()
            var received = 0L
            for (s in c.getValue("samples").jsonArray) {
                received = s.jsonArray[1].jsonPrimitive.long
                rate.note(s.jsonArray[0].jsonPrimitive.double, received)
            }
            val total = c.long("total")
            assertEquals(c.text("expect"), FilesText.progress(received, total, rate.secondsLeft(total)), c.text("name"))
        }
    }

    /** The next file starts from nothing: the last one's speed says nothing about it. */
    @Test
    fun theNextFileIsMeasuredAnew() {
        val rate = TransferRate()
        rate.note(0.0, 0)
        rate.note(100.0, 4_000_000)
        rate.note(110.0, 0)
        rate.note(112.0, 70_000)
        assertNull(rate.secondsLeft(1_000_000))
    }

    @Test
    fun aDownloadCannotBeStopped() {
        for (c in cases("cannotStop", 4)) {
            assertEquals(c.text("expect"), FilesText.cannotStop(c.bool("baseStation"), c.bool("started")))
        }
    }

    @Test
    fun theStorageCard() {
        val storage = file.getValue("storage").jsonObject
        assertEquals(storage.text("rule"), FilesText.STORAGE_RULE)
        assertEquals(storage.text("deleted"), FilesText.STORAGE_DELETED)
    }

    @Test
    fun thePhonesOwnFlights_andWhoseListThisIs() {
        assertEquals(file.text("savedOnPhone"), FilesText.SAVED_ON_PHONE)
        for (c in cases("on", 2)) {
            assertEquals(c.getValue("expect").jsonPrimitive.contentOrNull, FilesText.on(c.text("unitName")!!))
        }
    }
}
