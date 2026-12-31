package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.double
import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive

/**
 * One main deploy height (#2157 `T09-S5`): the cases both apps share, in
 * main_deploy.json (iOS PyroMainTests), and the store keeping to it.
 */
class PyroMainTest {

    private class Mem : ActiveProfileStorage {
        private var id: String? = null
        override fun loadActiveId(): String? = id
        override fun saveActiveId(id: String?) { this.id = id }
    }

    private val shared = Json.parseToJsonElement(
        File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("main_deploy.json").readText(),
    ).jsonObject

    @Test
    fun theHighestChannelOnAltitude_isTheMain() {
        val cases = shared["main"]!!.jsonArray.map { it.jsonObject }
        assertEquals(7, cases.size, "the fixture lost its cases")
        for (c in cases) {
            val name = c["name"]!!.jsonPrimitive.content
            val (one, two, three, four) = c["channels"]!!.jsonArray.map { it.jsonArray }
            fun List<kotlinx.serialization.json.JsonElement>.on() = this[0].jsonPrimitive.boolean
            fun List<kotlinx.serialization.json.JsonElement>.mode() = this[1].jsonPrimitive.int
            fun List<kotlinx.serialization.json.JsonElement>.value() = this[2].jsonPrimitive.float
            val main = RocketProfile.makeDefault("Atlas", nowMs = 0).copy(
                pyro1Enabled = one.on(), pyro1TriggerMode = one.mode(), pyro1TriggerValue = one.value(),
                pyro2Enabled = two.on(), pyro2TriggerMode = two.mode(), pyro2TriggerValue = two.value(),
                pyro3Enabled = three.on(), pyro3TriggerMode = three.mode(), pyro3TriggerValue = three.value(),
                pyro4Enabled = four.on(), pyro4TriggerMode = four.mode(), pyro4TriggerValue = four.value(),
            ).pyroMain
            val want = c["main"]!!
            if (want is JsonNull) {
                assertNull(main, name)
            } else {
                assertEquals(want.jsonObject["channel"]!!.jsonPrimitive.int, main?.channel, name)
                assertEquals(want.jsonObject["ft"]!!.jsonPrimitive.double, main?.altitudeFt, name)
            }
        }
        val from = shared["from"]!!.jsonObject
        assertEquals(from["text"]!!.jsonPrimitive.content, PyroMain(from["channel"]!!.jsonPrimitive.int, 100.0).source)
    }

    private fun RocketProfile.mainAt(m: Float) = copy(pyro2Enabled = true, pyro2TriggerMode = 1, pyro2TriggerValue = m)

    @Test
    fun theRocketsHeight_followsTheChannel_andIsFreeWithoutOne() {
        val dir = File.createTempFile("main", "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }
        val store = RocketProfileStore(dir, Mem()) { 1000 }
        val id = store.addRocket("Atlas").id
        fun heights() = store.rocket(id)?.mainDeployAltAglFt to store.settingsOf(id)?.mainDeployAltAglFt
        store.updateRocket(id) { it.copy(mainDeployAltAglFt = 900.0) }
        assertEquals(900.0 to 900.0, heights())

        store.edit(id) { it.mainAt(152.4f) }
        assertEquals(500.0 to 500.0, heights(), "the channel's")
        store.updateRocket(id) { it.copy(mainDeployAltAglFt = 900.0, mainRateFps = 15.0) }
        assertEquals(500.0 to 500.0, heights(), "not to be set beside it")
        assertEquals(15.0, store.rocket(id)?.mainRateFps)

        // A board's own settings, read in, count too.
        store.moveBoard("U1", id)
        store.take("U1", assertNotNull(store.settingsOf(id)).mainAt(182.88f), setOf(ConfigGroup.PYRO), setOf(ConfigGroup.PYRO))
        assertEquals(600.0 to 600.0, heights())
        assertEquals(600.0, RocketProfileStore(dir, Mem()) { 1000 }.rocket(id)?.mainDeployAltAglFt, "on disk too")

        store.edit(id) { it.copy(pyro2TriggerMode = 0) }
        assertEquals(600.0 to 600.0, heights(), "what it was, and free again")
        store.updateRocket(id) { it.copy(mainDeployAltAglFt = 400.0) }
        assertEquals(400.0 to 400.0, heights())
    }

    /** Saved before the two heights were one: the channel is what the rocket does. */
    @Test
    fun anOlderRocket_takesTheChannelsHeight() {
        val dir = File.createTempFile("main", "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }
        val store = RocketProfileStore(dir, Mem()) { 1000 }
        val id = store.addRocket("Atlas").id
        store.edit(id) { it.mainAt(152.4f) }
        val file = assertNotNull(File(dir, "rockets").listFiles()).single()
        val older = file.readText().replace("500.0", "700.0")
        assertEquals(1, Regex("700\\.0").findAll(older).count(), older)
        file.writeText(older)

        val opened = RocketProfileStore(dir, Mem()) { 1000 }
        assertEquals(500.0, opened.rocket(id)?.mainDeployAltAglFt)
        assertEquals(500.0, opened.settingsOf(id)?.mainDeployAltAglFt)
        assertEquals(older.replace("700.0", "500.0"), file.readText(), "and saved")
    }
}
