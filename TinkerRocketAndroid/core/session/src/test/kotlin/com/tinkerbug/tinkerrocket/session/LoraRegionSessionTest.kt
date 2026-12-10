package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * LoRa band by region on a live session: the config keys as the board sends
 * them, the override (cmd 85, relayed to the rockets by a base station) and
 * the phone's region (cmd 86, sent only when it changes). Protocol:
 * lora-region-ble-protocol.md. iOS twin: LoraRegionTests.
 */
class LoraRegionSessionTest {

    private class Harness(val session: DeviceSession, val fw: FakeFirmware)

    private fun TestScope.started(
        type: BleDeviceType = BleDeviceType.ROCKET,
        configure: FakeFirmware.() -> Unit = {},
    ): Harness {
        val fw = FakeFirmware(backgroundScope).apply(configure)
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-Test",
            initialDeviceType = type,
            clock = { currentTime },
        )
        session.start()
        return Harness(session, fw)
    }

    private fun Harness.sent(cmd: Int): List<List<Int>> =
        fw.commandFrames.filter { (it[0].toInt() and 0xFF) == cmd }.map { f -> f.map { it.toInt() and 0xFF } }

    private val bsIdentity = """{"type":"config_identity","uid":"b5","un":"BS","nid":1,"dt":"B"}"""

    /**
     * A rocket sends its region keys in their own "config_region" frame, right
     * after "config" (with them, a Mantis config frame would pass the BLE
     * notify limit).
     */
    @Test
    fun configRegionFrame_decodesOnARocket_andAConfigFrameKeepsIt() = runTest {
        val h = started { configJson = """{"type":"config","sb1":42}"""; configPyroJson = null }
        advanceTimeBy(1000)
        runCurrent()
        assertNull(h.session.rocketConfig.value?.loraRegion, "no region keys yet")
        h.fw.emitTelemetryJson(
            """{"type":"config_region","lrg":9,"lrs":3,"lro":0,"lrf":255,"lrl":26,"lra":false,""" +
                """"lrd":100,"lru":42500}""",
        )
        runCurrent()
        val cfg = assertNotNull(h.session.rocketConfig.value)
        assertEquals(42, cfg.servoBias1, "config_region edits only the region fields")
        assertEquals(9, cfg.loraRegion)
        assertEquals(LoraRegion.Source.FIX, LoraRegion.Source.fromWire(cfg.loraRegionSource))
        assertEquals(0, cfg.loraRegionOverride)
        assertEquals(255, cfg.loraRegionFix, "border cell")
        assertEquals(26, cfg.loraPowerLimitDbm)
        assertEquals(false, cfg.loraPowerAboveLimit)
        assertEquals(100, cfg.loraDutyPermille)
        assertEquals(42500, cfg.loraAirtimeUsedMs)
        assertNull(cfg.loraRocketRegion, "base station only")

        // The next readback burst starts with a config frame carrying no
        // region keys: the region stays until its config_region lands.
        h.fw.emitTelemetryJson("""{"type":"config","sb1":7}""")
        runCurrent()
        val again = assertNotNull(h.session.rocketConfig.value)
        assertEquals(7, again.servoBias1)
        assertEquals(9, again.loraRegion)
        assertEquals(255, again.loraRegionFix)
        assertEquals(42500, again.loraAirtimeUsedMs)

        // A config_region without "lrf" (no good fix since a restart) clears it.
        h.fw.emitTelemetryJson("""{"type":"config_region","lrg":0,"lrs":0,"lro":0,"lra":false,"lrd":0}""")
        runCurrent()
        val none = assertNotNull(h.session.rocketConfig.value)
        assertEquals(0, none.loraRegion)
        assertNull(none.loraRegionFix)
        assertNull(none.loraPowerLimitDbm)
        assertEquals(7, none.servoBias1)
    }

    @Test
    fun configKeys_decodeInABaseStationsConfigFrame() = runTest {
        val h = started(BleDeviceType.BASE_STATION) {
            configIdentityJson = bsIdentity
            configPyroJson = null
            configJson = """{"type":"config","lrg":1,"lrs":3,"lro":0,"lrl":-4,"lra":true,"lrd":0,"lrr":1}"""
        }
        advanceTimeBy(1000)
        runCurrent()
        val cfg = assertNotNull(h.session.rocketConfig.value)
        assertEquals(1, cfg.loraRegion)
        assertEquals(LoraRegion.Source.FIX, LoraRegion.Source.fromWire(cfg.loraRegionSource), "a rocket reported it")
        assertEquals(-4, cfg.loraPowerLimitDbm)
        assertEquals(true, cfg.loraPowerAboveLimit)
        assertEquals(1, cfg.loraRocketRegion)
    }

    @Test
    fun configKeys_absentOnOlderFirmware_andOutOfRangeReadsAsNotReported() = runTest {
        val old = started { configJson = """{"type":"config","sb1":1}"""; configPyroJson = null }
        advanceTimeBy(1000)
        runCurrent()
        val cfg = assertNotNull(old.session.rocketConfig.value)
        assertNull(cfg.loraRegion, "older firmware is not the same as no region")
        assertNull(cfg.loraRegionSource)
        assertNull(cfg.loraPowerLimitDbm)

        val odd = started {
            configJson = """{"type":"config","lrg":300,"lrs":9,"lro":-1,"lrd":-5,"lru":-1}"""
            configPyroJson = null
        }
        advanceTimeBy(1000)
        runCurrent()
        val c2 = assertNotNull(odd.session.rocketConfig.value)
        assertNull(c2.loraRegion)
        assertNull(c2.loraRegionSource)
        assertNull(c2.loraRegionOverride)
        assertNull(c2.loraDutyPermille)
        assertNull(c2.loraAirtimeUsedMs)
    }

    @Test
    fun override_toARocketGoesStraight() = runTest {
        val h = started { configJson = """{"type":"config","lrg":1,"lro":0}"""; configPyroJson = null }
        advanceTimeBy(1000)
        runCurrent()
        h.session.sendLoraRegionOverride(9)
        runCurrent()
        assertEquals(listOf(listOf(85, 9)), h.sent(BleCommandId.SET_LORA_REGION))
        assertTrue(h.sent(BleCommandId.RELAY_TO_ROCKET_BS).isEmpty(), "a rocket relays nothing")
        assertEquals(9, h.session.rocketConfig.value?.loraRegionOverride, "local echo")
    }

    @Test
    fun override_toABaseStationAlsoReachesItsRockets() = runTest {
        val h = started(BleDeviceType.BASE_STATION) {
            configIdentityJson = bsIdentity
            configPyroJson = null
            configJson = """{"type":"config","lrg":0,"lro":0}"""
        }
        advanceTimeBy(1000)
        runCurrent()
        h.session.sendLoraRegionOverride(0)   // Automatic
        h.session.sendLoraRegionOverride(16)  // Japan
        h.session.sendLoraRegionOverride(99)  // not a region: goes as Automatic
        runCurrent()
        assertEquals(listOf(listOf(85, 0), listOf(85, 16), listOf(85, 0)), h.sent(BleCommandId.SET_LORA_REGION))
        assertEquals(
            listOf(listOf(50, 0xFF, 85, 0), listOf(50, 0xFF, 85, 16), listOf(50, 0xFF, 85, 0)),
            h.sent(BleCommandId.RELAY_TO_ROCKET_BS),
        )
    }

    /**
     * "Order and reach": the base station's own 85 before its relay, and a
     * rocket on its own link gets its 85 over BLE, since a relay cannot reach
     * it when neither end had a region.
     */
    @Test
    fun override_fansOutToEveryConnectedBoard() = runTest {
        val bs = started(BleDeviceType.BASE_STATION) { configIdentityJson = bsIdentity; configPyroJson = null }
        val rocket = started()
        advanceTimeBy(1000)
        runCurrent()

        LoraRegionOverride.send(9, bs.session, listOf(bs.session, rocket.session))
        runCurrent()
        val bsFrames = bs.fw.commandFrames.map { f -> f.map { it.toInt() and 0xFF } }
            .filter { it[0] == 85 || it[0] == 50 }
        assertEquals(listOf(listOf(85, 9), listOf(50, 0xFF, 85, 9)), bsFrames, "own 85 first, then the relay")
        assertEquals(listOf(listOf(85, 9)), rocket.sent(BleCommandId.SET_LORA_REGION), "straight over its own link")

        LoraRegionOverride.send(16, rocket.session, listOf(bs.session, rocket.session))
        runCurrent()
        assertEquals(listOf(85, 16), rocket.sent(BleCommandId.SET_LORA_REGION).last())
        assertEquals(listOf(50, 0xFF, 85, 16), bs.sent(BleCommandId.RELAY_TO_ROCKET_BS).last())
        assertEquals(listOf(85, 16), bs.sent(BleCommandId.SET_LORA_REGION).last())
    }

    @Test
    fun phoneRegion_sentOnChangeOnly_andABorderGoesAsUnknown() = runTest {
        val h = started()
        advanceTimeBy(1000)
        runCurrent()
        val us = LoraRegion.lookup(40.85, -119.1)
        h.session.reportPhoneRegion(us)
        h.session.reportPhoneRegion(us)
        runCurrent()
        assertEquals(listOf(listOf(86, 1)), h.sent(BleCommandId.SET_PHONE_REGION), "once per region")
        assertEquals(us, h.session.phoneRegionCell.value)

        h.session.reportPhoneRegion(LoraRegion.BORDER)
        runCurrent()
        assertEquals(listOf(86, 0), h.sent(BleCommandId.SET_PHONE_REGION).last(), "border cell: unknown")
        assertEquals(LoraRegion.BORDER, h.session.phoneRegionCell.value, "Settings still says border")

        h.session.reportPhoneRegion(LoraRegion.NONE)
        runCurrent()
        assertEquals(2, h.sent(BleCommandId.SET_PHONE_REGION).size, "border and none send the same 0")
    }

    @Test
    fun phoneRegion_notedBeforeTheLinkIsUp_isSentOnConnect() = runTest {
        val fw = FakeFirmware(backgroundScope)
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-Test",
            initialDeviceType = BleDeviceType.ROCKET,
            clock = { currentTime },
        )
        session.reportPhoneRegion(LoraRegion.lookup(52.52, 13.4))   // Berlin, before start()
        assertTrue(fw.commandFrames.none { (it[0].toInt() and 0xFF) == 86 }, "nothing sent without a link")
        session.start()
        advanceTimeBy(1500)
        runCurrent()
        val frames = fw.commandFrames.filter { (it[0].toInt() and 0xFF) == 86 }.map { f -> f.map { it.toInt() and 0xFF } }
        assertEquals(listOf(listOf(86, 9)), frames)
    }
}
