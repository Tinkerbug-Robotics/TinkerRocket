package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.EspImage
import com.tinkerbug.tinkerrocket.protocol.EspImageVerdict
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.int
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
 * What an update of one computer says when it fails, while it runs and when it
 * ends (#2157, GAP-U7 and GAP-U8), against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/update_failures.json). iOS twin:
 * UpdateFailureTests.swift.
 */
class UpdateFailureTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("update_failures.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(list: String, from: JsonObject = file): List<JsonObject> =
        from.getValue(list).jsonArray.map { it.jsonObject }

    private fun JsonObject.text(k: String) = getValue(k).jsonPrimitive.content
    private fun JsonObject.textOrNull(k: String) = getValue(k).takeIf { it !is JsonNull }?.jsonPrimitive?.content
    private fun JsonObject.long(k: String) = getValue(k).jsonPrimitive.long
    private fun JsonObject.unit() = UpdateUnit.fromRaw(text("unit")) ?: fail("no unit ${text("unit")}")

    @Test
    fun everyFailureHasItsSentence() {
        val cases = cases("failures")
        assertTrue(cases.size >= 35, "the file lost its cases")
        val kinds = mutableSetOf<String>()
        for (c in cases) {
            val unit = c.unit()
            kinds += c.text("kind")
            val got = when (val kind = c.text("kind")) {
                "cancelled" ->
                    UpdateFailureText.cancelled(unit, c.getValue("whileChecking").jsonPrimitive.boolean)
                "fileTooSmall" -> UpdateFailureText.fileTooSmall(unit, c.getValue("bytes").jsonPrimitive.int)
                "notConnected" -> UpdateFailureText.notConnected(unit)
                "startRefused" -> UpdateFailureText.startRefused(unit, c.textOrNull("err"))
                "startNotAnswered" -> UpdateFailureText.startNotAnswered(unit, c.long("timeoutS"))
                "transferRefused" ->
                    UpdateFailureText.transferRefused(unit, c.textOrNull("err"), c.long("took"), c.long("total"))
                "linkLost" -> UpdateFailureText.linkLost(unit, c.long("sent"), c.long("total"))
                "writeFailed" ->
                    UpdateFailureText.writeFailed(unit, c.long("sent"), c.long("total"), c.textOrNull("error"))
                "checkFailed" ->
                    UpdateFailureText.checkFailed(unit, c.textOrNull("err"), c.long("took"), c.long("total"))
                "checkStalled" -> UpdateFailureText.checkStalled(unit, c.long("timeoutS"))
                "checkSilent" -> UpdateFailureText.checkSilent(unit, c.long("timeoutS"))
                "notBack" -> UpdateFailureText.notBack(unit, c.long("timeoutS"))
                else -> fail("no failure of kind $kind")
            }
            assertEquals(UpdateFailure(c.text("message"), c.textOrNull("detail")), got, c.text("name"))
        }
        // Every kind this app can raise is in the file.
        assertEquals(
            setOf(
                "cancelled", "fileTooSmall", "notConnected", "startRefused", "startNotAnswered",
                "transferRefused", "linkLost", "writeFailed", "checkFailed", "checkStalled",
                "checkSilent", "notBack",
            ),
            kinds,
        )
    }

    /** No sentence of a failure says "device", a protocol word, or how to build firmware. */
    @Test
    fun noSentenceUsesProtocolWords() {
        val banned = listOf("OTA", "SHA", "chunk", "offset", "Device", "device", "power-cycl", "reboot", "image")
        for (c in cases("failures") + cases("iphoneOnly")) {
            val message = c.text("message")
            for (word in banned) {
                assertTrue(word !in message, "\"$word\" in: $message")
            }
        }
    }

    @Test
    fun aWholeBoardUpdateNamesTheComputerFirst() {
        val cases = cases("boardUpdate")
        assertTrue(cases.size >= 2, "the file lost its cases")
        for (c in cases) {
            assertEquals(
                c.text("expect"),
                UpdateFailureText.inBoardUpdate(c.text("computer"), UpdateFailure(c.text("message"), c.textOrNull("detail"))),
            )
        }
    }

    @Test
    fun theScreensWords() {
        val s = file.getValue("screen").jsonObject
        assertEquals(s.text("reading"), UpdateScreenText.READING)
        assertEquals(s.text("sending"), UpdateScreenText.SENDING)
        assertEquals(s.text("updated"), UpdateScreenText.UPDATED)
        assertEquals(s.text("wentBackTitle"), UpdateScreenText.WENT_BACK)
        assertEquals(s.text("notReportedTitle"), UpdateScreenText.NOT_REPORTED)
        assertEquals(s.text("failed"), UpdateScreenText.FAILED)
        assertEquals(s.text("previous"), UpdateScreenText.PREVIOUS)
        assertEquals(s.text("nowRunning"), UpdateScreenText.NOW_RUNNING)
        assertEquals(s.text("versionNotReported"), UpdateScreenText.VERSION_NOT_REPORTED)
        for (c in cases("checking", s)) assertEquals(c.text("text"), UpdateScreenText.checking(c.unit()))
        for (c in cases("restarting", s)) {
            assertEquals(c.text("text"), UpdateScreenText.restarting(c.unit(), c.long("reconnectS")))
        }
        for (c in cases("wentBack", s)) {
            assertEquals(c.text("text"), UpdateScreenText.wentBack(c.unit(), c.text("version")))
        }
        for (c in cases("notReported", s)) assertEquals(c.text("text"), UpdateScreenText.notReported(c.unit()))
        for (c in cases("keepNear", s)) assertEquals(c.text("text"), UpdateScreenText.keepNear(c.unit()))
        for (c in cases("firmwareLabel", s)) assertEquals(c.text("text"), UpdateScreenText.firmwareLabel(c.unit()))
        val flash = cases("flash", s)
        assertTrue(flash.size >= 4, "the file lost its cases")
        for (c in flash) {
            assertEquals(
                c.text("text"),
                UpdateScreenText.flash(
                    failed = c.getValue("failed").jsonPrimitive.boolean,
                    targetIsFc = c.getValue("targetIsFC").jsonPrimitive.boolean,
                    name = c.text("name"),
                ),
            )
        }
    }

    @Test
    fun whyTwoFilesAreNotAPair() {
        val cases = cases("pairRefusal")
        assertEquals(RocketUpdatePairRefusal.entries.map { it.raw }.toSet(), cases.map { it.text("refusal") }.toSet())
        for (c in cases) {
            val refusal = RocketUpdatePairRefusal.entries.first { it.raw == c.text("refusal") }
            assertEquals(c.text("text"), refusal.message)
        }
    }

    @Test
    fun aFileThatIsNotFirmware() {
        val verdict = EspImage.check(ByteArray(600), expectedProject = EspImage.PROJECT_OC)
        val refused = verdict as? EspImageVerdict.Refuse ?: fail("a file of zeros is not firmware")
        assertEquals(file.getValue("notFirmware").jsonPrimitive.content, refused.reason)
    }

    @Test
    fun aBaseStationHasOneComputer() {
        assertEquals(UpdateUnit.BASE_STATION, UpdateUnit.of(targetIsFc = false, isBaseStation = true))
        assertEquals(UpdateUnit.BASE_STATION, UpdateUnit.of(targetIsFc = true, isBaseStation = true))
        assertEquals(UpdateUnit.FLIGHT_COMPUTER, UpdateUnit.of(targetIsFc = true, isBaseStation = false))
        assertEquals(UpdateUnit.OUT_COMPUTER, UpdateUnit.of(targetIsFc = false, isBaseStation = false))
    }
}
