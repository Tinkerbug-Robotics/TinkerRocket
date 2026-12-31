package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.jsonObject
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull

/**
 * LoRa band by region on the wire (lora-region-ble-protocol.md): the command
 * bytes the region picker and the phone's region send, and the keys the
 * readback and the telemetry carry. iOS twin: LoraRegionTests.
 */
class LoraRegionWireTest {

    private fun ByteArray.ints(): List<Int> = map { it.toInt() and 0xFF }

    @Test
    fun commandIds_areTheSameOnBothDevices() {
        assertEquals(85, BleCommandId.SET_LORA_REGION)
        assertEquals(86, BleCommandId.SET_PHONE_REGION)
        assertEquals(87, BleCommandId.SET_LORA_PAD_FULL_RATE)
    }

    /** cmd 18 [dbm i8]: the hopping power, to a base station (decided 2026-12-11). */
    @Test
    fun hopPowerBytes() {
        assertEquals(18, BleCommandId.HOP_TX_POWER_BS)
        assertEquals(listOf(18, 22), Commands.loraHopTxPower(22).ints())
        assertEquals(listOf(18, 0xF7), Commands.loraHopTxPower(-9).ints())
    }

    /** "lhp"/"lhpa": a base station's "config", a rocket's "config_region"; a config frame keeps them. */
    @Test
    fun hopPowerReadback() {
        val bs = config("""{"type":"config","lpw":-4,"lhd":false,"lrg":1,"lrl":30,"lhp":22,"lhpa":true}""")
        assertEquals(-4, bs.loraTxPower, "the Fixed Channel power keeps its key")
        assertEquals(22, bs.loraHopTxPower)
        assertEquals(true, bs.loraHopTxAuto)
        assertNull(config("""{"type":"config","lpw":-4}""").loraHopTxPower, "older firmware")

        fun region(json: String, previous: RocketConfig?) =
            ConfigRegionMessage.parse(Json.parseToJsonElement(json).jsonObject).applyTo(previous)
        val rocket = region("""{"lrg":1,"lhp":25,"lhpa":false}""", null)
        assertEquals(25, rocket.loraHopTxPower)
        assertEquals(false, rocket.loraHopTxAuto)
        val kept = ConfigMessage.parse(Json.parseToJsonElement("""{"type":"config","sb1":2}""").jsonObject)
            .applyTo(rocket)
        assertEquals(25, kept.loraHopTxPower, "config keeps it")
        assertNull(region("""{"lrg":1,"lhp":300}""", null).loraHopTxPower, "out of range reads as not reported")
    }

    @Test
    fun padRateBytes() {
        assertEquals(listOf(87, 1), Commands.setLoraPadFullRate(true).ints(), "Full rate")
        assertEquals(listOf(87, 0), Commands.setLoraPadFullRate(false).ints(), "Automatic")
    }

    @Test
    fun pickerBytes() {
        assertEquals(listOf(85, 0), Commands.setLoraRegion(0).ints(), "Automatic")
        assertEquals(listOf(85, 9), Commands.setLoraRegion(9).ints(), "European Union")
        assertEquals(listOf(85, 22), Commands.setLoraRegion(22).ints())
        // A base station relays the same frame to every rocket on its network.
        assertEquals(
            listOf(50, 0xFF, 85, 16),
            Commands.relayToRocket(0xFF, Commands.setLoraRegion(16)).ints(),
        )
    }

    @Test
    fun phoneRegionBytes() {
        assertEquals(listOf(86, 0), Commands.setPhoneRegion(0).ints())
        assertEquals(listOf(86, 1), Commands.setPhoneRegion(1).ints())
    }

    private fun config(json: String): RocketConfig =
        ConfigMessage.parse(Json.parseToJsonElement(json).jsonObject).applyTo(null)

    @Test
    fun readbackKeys_baseStation() {
        val cfg = config(
            """{"type":"config","lrg":1,"lrs":3,"lro":0,"lrl":-4,"lra":true,"lrd":0,"lrr":1}""",
        )
        assertEquals(1, cfg.loraRegion)
        assertEquals(3, cfg.loraRegionSource)
        assertEquals(0, cfg.loraRegionOverride)
        assertEquals(-4, cfg.loraPowerLimitDbm)
        assertEquals(true, cfg.loraPowerAboveLimit)
        assertEquals(0, cfg.loraDutyPermille)
        assertNull(cfg.loraAirtimeUsedMs)
        assertEquals(1, cfg.loraRocketRegion)
        assertNull(cfg.loraRegionFix, "rocket only")
    }

    @Test
    fun readbackKeys_noRegion() {
        val cfg = config("""{"type":"config","lrg":0,"lrs":0,"lro":0,"lra":false}""")
        assertEquals(0, cfg.loraRegion, "0 = no region, transmitter off")
        assertNull(cfg.loraPowerLimitDbm, "no limit with no region")
    }

    @Test
    fun configRegion_isItsOwnReadback_neverATelemetryFrame() {
        val frame = """{"type":"config_region","lrg":16,"lrs":4,"lro":16,"lrf":16,"lrl":13,"lra":true,"lrd":100,"lru":900}"""
        val msg = assertIs<TelemetryCharMessage.ConfigRegion>(TelemetryDispatch.parse(frame))
        assertEquals(msg, TelemetryDispatch.parse(frame.encodeToByteArray()), "the same bytes, the other entry point")
        val previous = RocketConfig(servoBias1 = 42, loraTxPower = 17, loraRegion = 1, loraRocketRegion = 3)
        val cfg = msg.msg.applyTo(previous)
        assertEquals(42, cfg.servoBias1, "edits only the region fields")
        assertEquals(17, cfg.loraTxPower)
        assertEquals(16, cfg.loraRegion)
        assertEquals(4, cfg.loraRegionSource)
        assertEquals(16, cfg.loraRegionOverride)
        assertEquals(16, cfg.loraRegionFix)
        assertEquals(13, cfg.loraPowerLimitDbm)
        assertEquals(true, cfg.loraPowerAboveLimit)
        assertEquals(100, cfg.loraDutyPermille)
        assertEquals(900, cfg.loraAirtimeUsedMs)
        assertNull(cfg.loraRocketRegion, "the frame replaces every region field")
        // With no readback yet it starts from the defaults.
        assertEquals(16, msg.msg.applyTo(null).loraRegion)
    }

    @Test
    fun configFrame_withoutRegionKeys_keepsTheRegion() {
        val previous = config("""{"type":"config","sb1":1}""").let {
            ConfigRegionMessage.parse(Json.parseToJsonElement("""{"lrg":9,"lrl":26,"lra":false}""").jsonObject).applyTo(it)
        }
        val next = ConfigMessage.parse(Json.parseToJsonElement("""{"type":"config","sb1":2}""").jsonObject)
            .applyTo(previous)
        assertEquals(2, next.servoBias1)
        assertEquals(9, next.loraRegion)
        assertEquals(26, next.loraPowerLimitDbm)
        assertEquals(false, next.loraPowerAboveLimit)
    }

    /** "lrp": the rocket's pad rate override; a config frame keeps it, older firmware leaves it null. */
    @Test
    fun padRateReadback() {
        fun region(json: String, previous: RocketConfig?) =
            ConfigRegionMessage.parse(Json.parseToJsonElement(json).jsonObject).applyTo(previous)
        assertNull(region("""{"lrg":9,"lrd":100}""", null).loraPadFullRate, "firmware without the setting")
        val on = region("""{"lrg":9,"lrd":100,"lrp":true}""", null)
        assertEquals(true, on.loraPadFullRate)
        val kept = ConfigMessage.parse(Json.parseToJsonElement("""{"type":"config","sb1":2}""").jsonObject)
            .applyTo(on)
        assertEquals(true, kept.loraPadFullRate)
        assertEquals(false, region("""{"lrg":9,"lrp":false}""", kept).loraPadFullRate)
    }

    @Test
    fun telemetryKey() {
        val t = assertNotNull(TelemetryData.decode("""{"st":"READY","lrg":9}"""))
        assertEquals(9, t.loraRegion)
        val none = assertNotNull(TelemetryData.decode("""{"st":"READY"}"""))
        assertNull(none.loraRegion, "omitted when 0")
    }

    /** "lrk" (IREC): the saved channel a board starts on; absent = none saved. */
    @Test
    fun keptChannelDecodesAndAConfigFrameKeepsIt() {
        val kept = ConfigRegionMessage.parse(Json.parseToJsonElement("""{"lrk":918.200}""").jsonObject)
        assertEquals(true, kept.carriesAny)
        val cfg = kept.applyTo(null)
        assertEquals(918.2, cfg.loraKeptMHz)
        assertEquals(918.2, ConfigRegionMessage.carry(cfg, RocketConfig()).loraKeptMHz)
        val none = ConfigRegionMessage.parse(Json.parseToJsonElement("""{"lrg":23}""").jsonObject).applyTo(cfg)
        assertNull(none.loraKeptMHz)
    }

    /** "lrh" (#2030): why a board with a region sends nothing; absent = it sends. */
    @Test
    fun heldReasonDecodesAndAConfigFrameKeepsIt() {
        val held = ConfigRegionMessage.parse(Json.parseToJsonElement("""{"lrg":17,"lrh":1}""").jsonObject)
        assertEquals(true, held.carriesAny)
        val cfg = held.applyTo(null)
        assertEquals(1, cfg.loraRegionHeld)
        assertEquals(1, ConfigRegionMessage.carry(cfg, RocketConfig()).loraRegionHeld)
        val sends = ConfigRegionMessage.parse(Json.parseToJsonElement("""{"lrg":17}""").jsonObject).applyTo(cfg)
        assertEquals(null, sends.loraRegionHeld)
    }
}
