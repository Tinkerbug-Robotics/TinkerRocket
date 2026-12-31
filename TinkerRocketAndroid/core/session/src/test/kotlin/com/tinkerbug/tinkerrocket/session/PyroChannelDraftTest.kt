package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroConfigSource
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.fail

/**
 * A pyro channel being edited, against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/pyro_channel.json, whose `_comment` is the
 * format).  iOS twin: PyroChannelDraftTests.swift.
 */
class PyroChannelDraftTest {

    private val file: JsonObject by lazy { sharedCases("pyro_channel.json") }

    private fun JsonObject.text(key: String) = this[key]?.jsonPrimitive?.contentOrNull

    @Test
    fun theSharedCases() {
        val cases = file.getValue("cases").jsonArray.map { it.jsonObject }
        if (cases.size < 29) fail("the file lost its cases")
        for (one in cases) {
            val name = one.text("name")
            var draft = PyroChannelDraft(
                channel(one.getValue("stored").jsonObject), one["isSet"]?.jsonPrimitive?.boolean ?: true,
                units(one.text("units")),
            )
            for (step in one.getValue("do").jsonArray.map { it.jsonArray }) {
                val to = step[1].jsonPrimitive
                draft = when (val what = step[0].jsonPrimitive.content) {
                    "enabled" -> draft.enabled(to.boolean)
                    "trigger" -> draft.pick(to.int)
                    "value" -> draft.value(to.content)
                    "tilt" -> draft.tilt(to.content)
                    "tiltEver" -> draft.tiltEver(to.content)
                    "minHeight" -> draft.minHeight(to.content)
                    "minClimb" -> draft.minClimb(to.content)
                    "until" -> draft.until(to.boolean)
                    "untilMax" -> draft.untilMax(to.content)
                    "units" -> draft.showIn(units(to.content))
                    else -> fail("$name: $what?")
                }
            }
            assertEquals(one.text("shows"), draft.value, name)
            assertEquals(one.getValue("changed").jsonPrimitive.boolean, draft.hasChanges, name)
            val saves = one.getValue("saves").takeIf { it != JsonNull }?.jsonObject?.let(::channel)
            assertEquals(saves != null, draft.canSave, name)
            if (saves != null) {
                val got = draft.channel ?: fail("$name: nothing")
                assertEquals(saves.value, got.value, 0.0001f, name)
                assertEquals(saves.minHeightM, got.minHeightM, 0.0001f, name)
                assertEquals(saves.minClimbMps, got.minClimbMps, 0.0001f, name)
                assertEquals(
                    saves, got.copy(value = saves.value, minHeightM = saves.minHeightM, minClimbMps = saves.minClimbMps), name,
                )
            }
            one["line"]?.jsonArray?.let {
                assertEquals(
                    PyroChannelDraft.RangeLine(it[0].jsonPrimitive.content, it[1].jsonPrimitive.boolean), draft.valueRange, name,
                )
            }
        }
    }

    @Test
    fun whatTheFlightComputerHolds() {
        val cases = file.getValue("held").jsonArray.map { it.jsonObject }
        assertEquals(8, cases.size)
        for (one in cases) {
            val held = PyroHeld.of(
                PyroConfigSource.fromWire(one.text("source")),
                stored = one["stored"]?.takeIf { it != JsonNull }?.jsonPrimitive?.boolean,
                poweredOn = one.getValue("on").jsonPrimitive.boolean,
                enabled = one.getValue("enabled").jsonPrimitive.boolean,
                trigger = UnitFormatter.pyroTrigger(1, 91.44f, UnitSystem.IMPERIAL),
            )
            assertEquals(one.text("line"), held.line, "$one")
            assertEquals(one.text("ask"), PyroChannelText.leaveMessage(2, held), "$one")
        }
    }

    @Test
    fun theWords() {
        val words = mapOf(
            "title" to PyroChannelText.title(2),
            "leaveTitle" to PyroChannelText.leaveTitle(2),
            "discardTitle" to PyroChannelText.discardTitle(2),
            "save" to PyroChannelText.SAVE,
            "discard" to PyroChannelText.DISCARD,
            "keepEditing" to PyroChannelText.KEEP_EDITING,
            "test" to PyroChannelText.TEST,
            "notHeard" to PyroChannelText.leaveMessage(2, null),
            "notConnected" to PyroChannelText.notConnected("Beetle"),
            "otherRefused" to PyroChannelText.otherRefused(2),
            "onBoard" to PyroDelivery.OnBoard.text,
            "sending" to PyroDelivery.Sending.text,
            "savedForOne" to PyroDelivery.saved(listOf("Beetle")),
            "savedForTwo" to PyroDelivery.saved(listOf("Beetle", "Backup")),
        )
        assertEquals(file.getValue("texts").jsonObject.mapValues { it.value.jsonPrimitive.content }, words)
    }
}

/** A channel in those files: what is not given is a new channel's. */
internal fun channel(o: JsonObject): PyroChannelConfig {
    fun number(key: String, standard: Float) = o[key]?.jsonPrimitive?.float ?: standard
    return PyroChannelConfig(
        enabled = o.getValue("enabled").jsonPrimitive.boolean,
        mode = o["mode"]?.jsonPrimitive?.int ?: 0,
        value = number("value", 0f),
        maxTiltDeg = number("tilt", 20f).toInt(),
        maxTiltEverDeg = number("tiltEver", 60f).toInt(),
        minHeightM = number("minHeight", 15f),
        minClimbMps = number("minClimb", 15f),
        untilTiltOn = o["until"]?.jsonPrimitive?.boolean ?: false,
        untilTiltDeg = number("untilTilt", 10f).toInt(),
        untilMaxDelayS = number("untilMax", 10f),
    )
}

internal fun units(name: String?) = if (name == "metric") UnitSystem.METRIC else UnitSystem.IMPERIAL

/** A file of the cases both apps share. */
internal fun sharedCases(name: String): JsonObject {
    val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve(name)
    if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
    return Json.parseToJsonElement(f.readText()).jsonObject
}
