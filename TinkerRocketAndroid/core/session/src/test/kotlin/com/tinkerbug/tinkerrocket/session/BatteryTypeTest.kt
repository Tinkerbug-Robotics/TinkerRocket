package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BatteryCode
import com.tinkerbug.tinkerrocket.protocol.BatteryText
import com.tinkerbug.tinkerrocket.protocol.BatteryType
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.ConfigRegionMessage
import com.tinkerbug.tinkerrocket.protocol.PowerData
import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.protocol.SensorConverter
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.FlightReadiness
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.floatOrNull
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * The battery type (#2157), against the case table the firmware and the iOS
 * suite run too (BatteryTypeTests.swift).  The setting's way to a board and
 * back is in ActiveRocketSyncerTest.
 */
class BatteryTypeTest {

    /** A block of tests_cpp/fixtures/app_behavior/battery_types.json, found as SettingsAccessTest finds its own. */
    private fun cases(block: String, atLeast: Int): List<JsonObject> {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("battery_types.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        val cases = Json.parseToJsonElement(f.readText()).jsonObject[block]!!.jsonArray.map { it.jsonObject }
        assertTrue(cases.size >= atLeast, "the fixture lost its cases")
        return cases
    }

    private fun JsonObject.str(k: String): String? = (this[k] as? JsonPrimitive)?.contentOrNull
    private fun JsonObject.num(k: String): Float? = (this[k] as? JsonPrimitive)?.floatOrNull
    private fun JsonObject.type(): BatteryType = assertNotNull(BatteryType.of(this["type"]!!.jsonPrimitive.int))
    private fun JsonObject.code(): BatteryCode = assertNotNull(BatteryCode.of(this["code"]!!.jsonPrimitive.int))
    private fun JsonObject.family(): BoardFamily? =
        mapOf("beetle" to BoardFamily.BEETLE, "mantis" to BoardFamily.MANTIS)[str("board")]

    /** A telemetry frame with this case's battery in it, as the board sends it. */
    private fun JsonObject.telemetry(): TelemetryData {
        val health = str("state")?.let { mapOf("OK" to 1, "DEGRADED" to 2, "BAD" to 3).getValue(it) } ?: 0
        val fs = if ((this["fc_off"] as? JsonPrimitive)?.booleanOrNull == true) 0 else 16
        val charge = if (code() == BatteryCode.PERCENT) """"soc":50""" else """"btp":${code().raw}"""
        val volts = num("volts")?.let { ""","vol":$it""" }.orEmpty()
        val slept = if ((this["slept"] as? JsonPrimitive)?.booleanOrNull == true) ""","slp":1""" else ""
        return decode("""{"st":"${str("rocket") ?: "READY"}","fs":$fs,"h":${health shl 10},$charge$volts$slept}""")
    }

    private fun decode(json: String): TelemetryData = assertNotNull(TelemetryData.decode(json), json)

    // ── The shared table ─────────────────────────────────────────────────

    @Test
    fun types_matchTheSharedFixture() {
        val cases = cases("types", atLeast = 2)
        assertEquals(BatteryType.entries.size, cases.size)
        for (c in cases) {
            val type = c.type()
            assertEquals(c.str("name"), type.label)
            assertEquals(c.num("ready"), type.readyVolts, type.label)
            assertEquals(c.num("min"), type.minVolts, type.label)
            assertEquals(c.num("check_type"), type.checkTypeVolts, type.label)
        }
    }

    /**
     * With the flight computer off the app judges by the voltage, as the board
     * does in the C++ test of the same cases.
     */
    @Test
    fun judged_isWhatTheBoardWouldSay() {
        for (c in cases("states", atLeast = 20)) {
            assertEquals(TelemetryData.SensorHealth.valueOf(c.str("state")!!), BatteryText.judged(c.code(), c.num("volts")), "$c")
        }
    }

    @Test
    fun charge_matchesTheSharedFixture() {
        for (c in cases("charge", atLeast = 20)) {
            val t = c.telemetry()
            val expect = c.str("charge")
            assertEquals(expect, BatteryText.charge(c.code(), t.voltage, t.battHealth), "$c")
            if (t.batteryCode != BatteryCode.PERCENT) assertEquals(expect ?: "—", t.socDisplay, "$c")
        }
    }

    @Test
    fun notes_matchTheSharedFixture() {
        for (c in cases("notes", atLeast = 20)) {
            assertEquals(c.str("text"), c.telemetry().batteryAdvisoryText(c.family()), "$c")
        }
    }

    @Test
    fun settingTexts_matchTheSharedFixture() {
        for (c in cases("settings", atLeast = 6)) {
            assertEquals(c.str("text"), BatteryText.settingCaption(c.type(), c.code(), c.family()), "$c")
        }
    }

    @Test
    fun update_matchesTheSharedFixture() {
        for (c in cases("update", atLeast = 10)) {
            val soc = c.num("soc")
            val volts = c.num("volts")
            val refusal = RocketUpdatePlan.startRefusal(
                isConnected = true, isBaseStation = false, hasTelemetry = true, state = "READY", pyroArmed = false,
                soc = soc, battery = c.code(), volts = volts,
            )
            assertEquals(c.str("refusal"), refusal?.message(soc, c.code(), volts), "$c")
        }
    }

    // ── Telemetry ────────────────────────────────────────────────────────

    /** A base station from before the setting relays the charge field as it is. */
    @Test
    fun anOlderBaseStationsCharge_isTheType_andNoPercentage() {
        for ((soc, code) in mapOf(
            "-100.0" to BatteryCode.LIFEPO4, "-101.0" to BatteryCode.LIFEPO4_UNFIT,
            "-25.0" to BatteryCode.PERCENT, "0.0" to BatteryCode.PERCENT,
        )) {
            val t = decode("""{"soc":$soc,"vol":6.6}""")
            assertEquals(code, t.batteryCode, soc)
            assertEquals(code != BatteryCode.PERCENT, t.soc == null, soc)
        }
        val future = decode("""{"btp":9,"vol":6.6}""")
        assertEquals(BatteryCode.PERCENT, future.batteryCode)
        assertEquals("—", future.socDisplay, "a type this app does not know has no charge to show")
        assertTrue(future.chargeUnknown)
    }

    /** The verdict names the battery type where that is what is wrong. */
    @Test
    fun aTooHighPack_isNotReady_andTheVerdictSaysToCheckTheType() {
        // Baro, IMU, EKF and magnetometer OK; the GNSS from bit 8, the battery from bit 10.
        fun verdict(volts: Float, battery: Int, gnss: Int = 1): FlightReadiness =
            decode("""{"st":"READY","btp":1,"vol":$volts,"h":${0b01010101 or (gnss shl 8) or (battery shl 10)}}""")
                .flightReadiness
        assertEquals(FlightReadiness.READY, verdict(6.6f, battery = 1))
        assertEquals(FlightReadiness.CAUTION, verdict(6.45f, battery = 2))
        assertEquals(FlightReadiness.CHECK_BATTERY_TYPE, verdict(8.2f, battery = 2))
        assertEquals(FlightReadiness.CHECK_BATTERY_TYPE, verdict(8.2f, battery = 2, gnss = 2))
        assertEquals(FlightReadiness.CAUTION, verdict(6.6f, battery = 1, gnss = 2))
        assertEquals(FlightReadiness.NOT_READY, verdict(6.2f, battery = 3))
        assertEquals("Not ready: check battery type", FlightReadiness.CHECK_BATTERY_TYPE.label)
    }

    // ── The wire ─────────────────────────────────────────────────────────

    @Test
    fun theReadback_isInConfigRegion() {
        fun read(json: String, previous: RocketConfig? = null): RocketConfig =
            ConfigRegionMessage.parse(Json.parseToJsonElement(json).jsonObject).applyTo(previous)
        assertEquals(1, read("""{"lrg":17,"bty":1}""").batteryType)
        val unset = read("""{"lrg":17,"bty":-1}""")
        assertEquals(0 to true, unset.batteryType to unset.batteryTypeNeverSet, "judged as a LiPo")
        val set = read("""{"lrg":17,"bty":0}""", unset)
        assertEquals(0 to false, set.batteryType to set.batteryTypeNeverSet)
        for (none in listOf("""{"lrg":17}""", """{"lrg":17,"bty":2}""", """{"lrg":17,"bty":300}""")) {
            assertNull(read(none, set).batteryType, none)
        }
        // The main frame that comes again keeps it.
        val kept = ConfigRegionMessage.carry(unset, RocketConfig())
        assertEquals(0 to true, kept.batteryType to kept.batteryTypeNeverSet)
    }

    @Test
    fun theCommand_isOneByte() {
        assertContentEquals(byteArrayOf(88, 1), Commands.batteryType(BatteryType.LIFEPO4.raw))
        assertContentEquals(byteArrayOf(88, 0), Commands.batteryType(BatteryType.LIPO.raw))
    }

    /** soc_raw -1 and -2: no percentage, and so an empty field in the CSV. */
    @Test
    fun aLoggedLiFePO4Pack_hasNoCharge() {
        fun soc(raw: Int) =
            SensorConverter().convertPOWER(PowerData(timeUs = 0, voltageRaw = 0, currentRaw = 0, socRaw = raw)).soc
        assertEquals(-100.0, soc(-1))
        assertEquals(-101.0, soc(-2))
        assertEquals(BatteryCode.LIFEPO4, BatteryCode.ofSoc(soc(-1)))
        assertEquals(BatteryCode.LIFEPO4_UNFIT, BatteryCode.ofSoc(soc(-2)))
        assertEquals(-25.0, soc(0))
        assertEquals(125.0, soc(32767))
    }

    // ── Stored with the rocket ───────────────────────────────────────────

    @Test
    fun theRocketsFile_keepsIt() {
        assertEquals(BatteryType.LIPO.raw, RocketProfile.makeDefault("x", 0).batteryType)
        val set = RocketProfile.makeDefault("x", 0).copy(batteryType = BatteryType.LIFEPO4.raw)
        assertEquals(1, RocketProfileCodec.decode(RocketProfileCodec.encode(set), nowMs = 0)?.batteryType)
        for (file in listOf("""{"name":"Old"}""", """{"name":"Odd","batteryType":9}""")) {
            assertEquals(0, RocketProfileCodec.decode(file, nowMs = 0)?.batteryType, file)
        }
    }
}
