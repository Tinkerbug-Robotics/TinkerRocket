package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.floatOrNull
import kotlinx.serialization.json.int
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
 * The rules of a whole-rocket update (docs/plans/rocket-firmware-bundle.md),
 * run against the case table the iOS suite runs too
 * (RocketUpdatePlanTests.swift), plus the stamp edges.
 */
class RocketUpdatePlanTest {

    /** tests_cpp/fixtures/app_behavior/rocket_update.json, found as SettingsAccessTest finds its own. */
    private fun fixture(): JsonObject {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "")
            .resolve("rocket_update.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        return Json.parseToJsonElement(f.readText()) as JsonObject
    }

    private fun cases(section: String): JsonArray = fixture()[section]!!.jsonArray

    private fun target(e: JsonElement?): RocketUpdateTarget? {
        val o = e as? JsonObject ?: return null
        return RocketUpdateTarget(
            ocVersion = o["oc"]!!.jsonPrimitive.content,
            fcVersion = o["fc"]!!.jsonPrimitive.content,
        )
    }

    private fun JsonObject.str(k: String): String = this[k]!!.jsonPrimitive.content
    private fun JsonObject.bool(k: String): Boolean = this[k]!!.jsonPrimitive.boolean

    // ── The shared table ─────────────────────────────────────────────────

    @Test
    fun steps_matchTheSharedFixture() {
        val cases = cases("steps")
        assertTrue(cases.size >= 10, "the fixture lost its cases")
        for (c in cases) {
            val o = c.jsonObject
            val name = o.str("name")
            val mode = assertNotNull(RocketUpdatePlan.Mode.fromRaw(o.str("mode")), name)
            val got = RocketUpdatePlan.steps(
                target = assertNotNull(target(o["target"]), name),
                runningOc = o.str("oc"),
                runningFc = o.str("fc"),
                mode = mode,
            )
            assertEquals(o["expect"]!!.jsonArray.map { it.jsonPrimitive.content }, got.map { it.raw }, name)
        }
    }

    @Test
    fun hold_matchesTheSharedFixture() {
        val cases = cases("hold")
        assertTrue(cases.size >= 5, "the fixture lost its cases")
        for (c in cases) {
            val o = c.jsonObject
            val name = o.str("name")
            val got = RocketUpdatePlan.holdsSettings(
                pending = target(o["pending"]),
                runActive = o.bool("runActive"),
                runningOc = o.str("oc"),
                runningFc = o.str("fc"),
            )
            assertEquals(o.bool("expect"), got, name)
        }
    }

    @Test
    fun start_matchesTheSharedFixture() {
        val cases = cases("start")
        assertTrue(cases.size >= 10, "the fixture lost its cases")
        for (c in cases) {
            val o = c.jsonObject
            val name = o.str("name")
            val got = RocketUpdatePlan.startRefusal(
                isConnected = o.bool("connected"),
                isBaseStation = o.bool("baseStation"),
                hasTelemetry = o.bool("telemetry"),
                state = o.str("state"),
                pyroArmed = o.bool("pyroArmed"),
                soc = (o["soc"] as? JsonPrimitive)?.floatOrNull,
            )
            assertEquals(o.str("expect"), got?.raw ?: "ok", name)
        }
    }

    @Test
    fun pair_matchesTheSharedFixture() {
        val cases = cases("pair")
        assertTrue(cases.size >= 8, "the fixture lost its cases")
        for (c in cases) {
            val o = c.jsonObject
            val name = o.str("name")
            val images = o["images"]!!.jsonArray.map { it.jsonObject }
            fun field(img: JsonObject, k: String) =
                (img[k] as? JsonPrimitive)?.takeIf { it.isString }?.content
            val got = RocketUpdatePlan.pair(
                projects = images.map { field(it, "project") },
                versions = images.map { field(it, "version") },
            )
            val expect = o.str("expect")
            when (got) {
                is RocketUpdatePairing.Pair -> {
                    assertEquals("ok", expect, name)
                    assertEquals(o["oc"]!!.jsonPrimitive.int, got.oc, name)
                    assertEquals(o["fc"]!!.jsonPrimitive.int, got.fc, name)
                }
                is RocketUpdatePairing.Refuse -> assertEquals(expect, got.why.raw, name)
            }
        }
    }

    // ── Stamps ───────────────────────────────────────────────────────────

    @Test
    fun commit_isTheShaBeforeTheFirstDashOrPlus() {
        assertEquals("eb631a18", RocketUpdatePlan.commit("eb631a18-v10+20261209-1141"))
        assertEquals("eb631a18", RocketUpdatePlan.commit("eb631a18-dirty-v10+20261209-1141"))
        assertEquals("abc1234", RocketUpdatePlan.commit("abc1234+20260601-1430"))
        assertNull(RocketUpdatePlan.commit(""))
        assertNull(RocketUpdatePlan.commit("unknown"))
    }

    @Test
    fun commit_agreesWithTheDashboardsMismatchRule() {
        for (v in listOf(
            "eb631a18-v10+20261209-1141", "ee4fe786-dirty-v9-bench+20261019-1830",
            "abc1234+20260601-1430", "", "unknown", "  UNKNOWN ",
        )) {
            assertEquals(FirmwareStamp.gitSha(v), RocketUpdatePlan.commit(v), v)
        }
    }

    @Test
    fun buildStamp_sortsAsTime() {
        assertEquals("202612091141", RocketUpdatePlan.buildStamp("eb631a18-v10+20261209-1141"))
        assertNull(RocketUpdatePlan.buildStamp("eb631a18-dirty-v10"))
        assertNull(RocketUpdatePlan.buildStamp("eb631a18+2026"))
        assertTrue(
            RocketUpdatePlan.buildStamp("a+20261209-2359")!! < RocketUpdatePlan.buildStamp("b+20261210-0000")!!,
        )
    }

    @Test
    fun lowBatteryMessage_namesTheChargeAndTheThreshold() {
        assertEquals(
            "The battery is at 22 %. Charge it above 30 % first.",
            RocketUpdateRefusal.LOW_BATTERY.message(21.6f),
        )
        assertEquals(
            "The battery is at low. Charge it above 30 % first.",
            RocketUpdateRefusal.LOW_BATTERY.message(null),
        )
    }

    @Test
    fun withoutALink_theBoardIsToBeConnected() {
        assertEquals("Connect to the board first.", RocketUpdateRefusal.NOT_CONNECTED.message(null))
        assertEquals("Waiting for the board's first telemetry.", RocketUpdateRefusal.NO_TELEMETRY.message(null))
    }

    // ── Whether the flight computer can take an image ────────────────────

    @Test
    fun servesUpdates_whenTheFlightLoopRunsOrInRescueMode() {
        fun t(state: String, rail: Boolean, bs: Int?) =
            com.tinkerbug.tinkerrocket.protocol.TelemetryData(
                state = state,
                flightStatusBits = if (rail) 0x10 else 0,
                fcBootStepRaw = bs,
            )
        assertTrue(RocketUpdateSession.servesUpdates(true, t("READY", true, null)))
        assertTrue(RocketUpdateSession.servesUpdates(true, t("INITIALIZATION", true, 64)), "rescue mode")
        assertTrue(!RocketUpdateSession.servesUpdates(false, t("READY", true, null)), "no telemetry yet")
        assertTrue(!RocketUpdateSession.servesUpdates(true, t("READY", false, null)), "rail off")
        assertTrue(!RocketUpdateSession.servesUpdates(true, t("INITIALIZATION", true, null)), "no flight loop yet")
        assertTrue(!RocketUpdateSession.servesUpdates(true, t("INITIALIZATION", true, 3)), "in setup_fc()")
    }
}
