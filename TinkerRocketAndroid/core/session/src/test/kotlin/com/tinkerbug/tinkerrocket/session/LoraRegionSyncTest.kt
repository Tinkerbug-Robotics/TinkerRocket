package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.session.LoraRegionSync.End
import com.tinkerbug.tinkerrocket.session.LoraRegionSync.Step
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.int
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * The base station and its rocket kept in one LoRa region ([LoraRegionSync]):
 * the shared cases (lora_region_sync.json, played by iOS's LoraRegionSyncTests
 * too), then the syncer against live sessions fed the readbacks of 2026-12-28.
 */
class LoraRegionSyncTest {

    private fun JsonObject.num(k: String): Int? = this[k]?.jsonPrimitive?.intOrNull

    private fun board(o: JsonObject) = LoraRegionSync.Board(
        network = o.num("network")!!, region = o.num("region"), pick = o.num("pick") ?: 0,
        state = o["state"]?.jsonPrimitive?.content ?: "", heard = o.num("heard"),
    )

    private fun end(o: JsonObject, k: String) = End.valueOf(o[k]!!.jsonPrimitive.content.uppercase())

    @Test
    fun theSharedCases() {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("lora_region_sync.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        val cases = Json.parseToJsonElement(f.readText()).jsonObject["cases"]!!.jsonArray.map { it.jsonObject }
        assertTrue(cases.size >= 22, "the fixture lost its cases")
        for (c in cases) {
            val name = c["name"]!!.jsonPrimitive.content
            val e = c["expect"]!!.jsonObject
            val want: Step = when (val d = e["do"]!!.jsonPrimitive.content) {
                "none" -> Step.None
                "wait" -> Step.Wait
                "send" -> Step.Send(end(e, "to"), e.num("code")!!)
                "ask" -> Step.Ask(e.num("station")!!, e.num("rocket")!!)
                "refused" -> Step.Refused(end(e, "by"), e.num("code")!!, e.num("rocket")!!)
                "relayed" -> Step.Relayed(e.num("heard")!!)
                else -> fail("$name: unknown $d")
            }
            val rocket = c["rocket"]?.takeIf { it !is JsonNull }?.let { board(it.jsonObject) }
            val tried = c["tried"]?.jsonObject?.let {
                LoraRegionSync.Tried(it["code"]!!.jsonPrimitive.int, it["s"]!!.jsonPrimitive.int * 1000L)
            }
            assertEquals(want, LoraRegionSync.step(board(c["station"]!!.jsonObject), rocket, tried), name)
        }
    }

    private class Harness(val session: DeviceSession, val fw: FakeFirmware) {
        fun sent(): List<List<Int>> = fw.commandFrames.map { f -> f.map { it.toInt() and 0xFF } }.filter { it[0] == 85 }
    }

    private fun TestScope.started(type: BleDeviceType, identity: String, vararg frames: String): Harness {
        val fw = FakeFirmware(backgroundScope).apply { configIdentityJson = identity; configPyroJson = null }
        val session = DeviceSession(
            scope = backgroundScope, transport = fw, connectedDeviceName = "TR-Test",
            initialDeviceType = type, clock = { currentTime },
        )
        session.start()
        advanceTimeBy(3000)
        runCurrent()
        frames.forEach { fw.emitTelemetryJson(it) }
        runCurrent()
        return Harness(session, fw)
    }

    private fun TestScope.baseStation(heard: Int = 0) = started(
        BleDeviceType.BASE_STATION,
        """{"type":"config_identity","uid":"30d6f510","un":"Base Station V2","nid":240,"dt":"B"}""",
        """{"type":"config","lf":912.600,"lsf":8,"lbw":500,"lcr":5,"lpw":22,"lhd":true,"lhdw":0,"lrg":23,"lrs":4,"lro":23,"lrr":$heard}""",
    )

    private fun TestScope.mantis() = started(
        BleDeviceType.ROCKET,
        """{"type":"config_identity","uid":"9e28ab60","un":"Mantis V10.2","nid":240,"rid":7,"dt":"R"}""",
        """{"type":"config","lf":922.500,"lsf":8,"lbw":250,"lcr":5,"lpw":-4,"lhd":false,"lhdw":1}""",
        """{"type":"config_region","lrg":1,"lrs":1,"lro":0}""",
        """{"st":"READY","lrg":1}""",
    )

    @Test
    fun theRocketIsMovedAndTheUserIsTold() = runTest {
        val bs = baseStation()
        val rocket = mantis()
        val sync = LoraRegionSyncer()
        val both = listOf(bs.session, rocket.session)
        sync.run(both, 0)
        runCurrent()
        sync.run(both, 2_000)
        runCurrent()
        assertEquals(listOf(listOf(85, 23)), rocket.sent(), "sent once")
        assertEquals(emptyList(), bs.sent(), "the base station keeps the user's pick")
        rocket.fw.emitTelemetryJson("""{"type":"config_region","lrg":23,"lrs":4,"lro":23}""")
        runCurrent()
        sync.run(both, 4_000)
        assertEquals(
            listOf("Mantis V10.2 switched to the IREC region to match Base Station V2."),
            sync.notices.value.map { it.text },
        )
        sync.run(both, 40_000)
        assertEquals(emptyList(), sync.notices.value)
    }

    /** The Mantis's firmware of that day (3219a8df) had no IREC. */
    @Test
    fun aMantisWithoutTheRegionIsNamedAndOneTapFixesIt() = runTest {
        val bs = baseStation()
        val rocket = mantis()
        val sync = LoraRegionSyncer()
        val both = listOf(bs.session, rocket.session)
        sync.run(both, 0)
        runCurrent()
        rocket.fw.emitTelemetryJson("""{"type":"config_region","lrg":1,"lrs":1,"lro":0}""")
        runCurrent()
        sync.run(both, 2_000)
        assertEquals(emptyList(), sync.notices.value, "an answer may still be on its way")
        for (t in 8_000L..60_000L step 2_000L) { sync.run(both, t); runCurrent() }
        assertEquals(listOf(listOf(85, 23)), rocket.sent(), "asked once, not over and over")
        val notice = sync.notices.value.single()
        assertEquals(
            "Mantis V10.2 can\u2019t switch to the IREC region, so it can\u2019t hear Base Station V2. " +
                "Update its firmware, or use one region both have.",
            notice.text,
        )
        assertEquals(listOf(LoraRegionSyncer.Choice("Use United States", 0)), notice.choices)
        sync.choose(notice.choices.single(), both)
        runCurrent()
        assertEquals(listOf(85, 0), bs.sent().first(), "back on Automatic")
        assertEquals(listOf(85, 0), rocket.sent().last())
    }

    @Test
    fun onlyTheBaseStationIsConnected() = runTest {
        val bs = baseStation(heard = 1)
        val sync = LoraRegionSyncer()
        sync.run(listOf(bs.session), 0)
        runCurrent()
        assertEquals(emptyList(), bs.sent(), "a hand-picked region is not left by itself")
        val notice = sync.notices.value.single()
        assertEquals(
            "A rocket is on the United States region and Base Station V2 on IREC, so they can\u2019t hear each other. " +
                "Connect to the rocket too and the app matches them.",
            notice.text,
        )
        assertEquals(listOf(LoraRegionSyncer.Choice("Use United States", 0)), notice.choices)
    }
}
