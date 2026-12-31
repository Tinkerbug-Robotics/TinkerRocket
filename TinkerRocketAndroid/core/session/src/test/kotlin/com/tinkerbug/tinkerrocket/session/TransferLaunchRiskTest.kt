package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * When the app says "do not launch" before a file transfer, and what it says
 * (#2157 E5), against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/transfer_launch_risk.json).  iOS twin:
 * TransferLaunchRiskTests.swift.
 */
class TransferLaunchRiskTest {

    private fun cases(list: String): List<JsonObject> {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("transfer_launch_risk.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        return Json.parseToJsonElement(f.readText()).jsonObject[list]!!.jsonArray.map { it.jsonObject }
    }

    private fun JsonObject.bool(k: String) = getValue(k).jsonPrimitive.boolean
    private fun JsonObject.text(k: String) = get(k)?.jsonPrimitive?.content

    @Test
    fun whenItWarns() {
        val cases = cases("warns")
        assertTrue(cases.size >= 10, "the file lost its cases")
        for (c in cases) {
            val got = TransferLaunchRisk.warns(
                baseStation = c.bool("baseStation"),
                hasReceivedTelemetry = c.bool("telemetry"),
                pwrPinOn = c.bool("railOn"),
                state = c.text("state")!!,
                hearsLaunch = c.getValue("hearsLaunch").jsonPrimitive.booleanOrNull,
            )
            assertEquals(c.bool("expect"), got, c.text("name"))
        }
    }

    @Test
    fun whichBoardsNeedTheOutComputerToFire() {
        val cases = cases("armNeedsConsent")
        assertTrue(cases.size >= 10, "the file lost its cases")
        for (c in cases) {
            val r = c.getValue("revisions").jsonObject
            val got = TransferLaunchRisk.armNeedsConsent(
                r.text("fcBoard"), r.text("ocBoard"), r.text("fcFirmware"), r.text("ocFirmware"),
            )
            assertEquals(c.bool("expect"), got, c.text("name"))
        }
    }

    @Test
    fun theWords() {
        val cases = cases("texts")
        assertEquals(listOf(true, false), cases.map { it.bool("armNeedsConsent") })
        for (c in cases) {
            val arm = c.bool("armNeedsConsent")
            assertEquals(c.text("downloadTitle"), TransferLaunchRisk.DOWNLOAD_TITLE)
            assertEquals(c.text("download"), TransferLaunchRisk.downloadText(arm))
            assertEquals(c.text("delete"), TransferLaunchRisk.deleteText(arm))
            assertEquals(c.text("missedLaunch"), TransferLaunchRisk.missedLaunchText(arm))
        }
    }
}
