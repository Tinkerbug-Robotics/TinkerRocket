package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.protocol.RadioPyroReport
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull

/**
 * The test of a pyro channel and its page through a base station, against the
 * cases both apps share (tests_cpp/fixtures/app_behavior/pyro_test.json, whose
 * `_comment` is the format).  iOS twin: PyroTestTargetTests.swift.
 */
class PyroTestTargetTest {

    private val file: JsonObject by lazy { sharedCases("pyro_test.json") }

    private fun cases(key: String) = file.getValue(key).jsonArray.map { it.jsonObject }
    private fun JsonObject.text(key: String) = this[key]?.jsonPrimitive?.contentOrNull

    @Test
    fun whyATestCannotRunNow() {
        val cases = cases("blocks")
        assertEquals(19, cases.size, "the file lost its cases")
        assertEquals(PyroTestBlock.entries.map { it.text }.toSet(), cases.mapNotNull { it.text("text") }.toSet())
        for (one in cases) {
            fun flag(key: String, standard: Boolean) = one[key]?.jsonPrimitive?.boolean ?: standard
            val block = PyroTestBlock.of(
                connected = flag("connected", true),
                relayed = flag("relay", false),
                path = when (one.text("path")) {
                    "file" -> PyroPathBlock.SENDING_FILE
                    "silent" -> PyroPathBlock.NO_TELEMETRY
                    else -> null
                },
                railOn = flag("power", true),
                follows = flag("follows", true),
                idShared = flag("shared", false),
                heard = flag("heard", true),
                firing = flag("firing", false),
                state = one.text("state") ?: "READY",
                simulated = flag("sim", false),
            )
            assertEquals(one.text("text"), block?.text, "$one")
            one.text("noFire")?.let { assertEquals(it, block?.noFireText, "$one") }
        }
    }

    @Test
    fun whatAChannelIsSetTo() {
        for (one in cases("settings")) {
            val set = one["set"]?.takeIf { it != JsonNull }?.jsonObject?.let(::channel)
            assertEquals(one.text("tile"), PyroTestText.trigger(set, units(one.text("units"))), "$one")
            assertEquals(one.text("line"), PyroTestText.setting(set, units(one.text("units"))), "$one")
        }
        for (one in cases("rows")) {
            assertEquals(
                one.getValue("rows").jsonArray.map { it.jsonArray[0].jsonPrimitive.content to it.jsonArray[1].jsonPrimitive.content },
                PyroTestText.rows(channel(one.getValue("stored").jsonObject), units(one.text("units"))), "$one",
            )
        }
    }

    @Test
    fun whichBoardFires() {
        for (one in cases("boards")) {
            fun id(key: String) = one[key]?.jsonPrimitive?.intOrNull
            assertEquals(one.text("text"), PyroTestText.board(one["relay"]?.jsonPrimitive?.boolean ?: false, id("followed"), id("own")), "$one")
        }
        assertNull(PyroTestText.board(relayed = false, followed = null, own = null), "it has not said so yet")
    }

    @Test
    fun whetherTheRocketFired() {
        val cases = cases("results")
        val seen = mutableSetOf<PyroDirectResult>()
        for (one in cases) {
            fun reading(key: String) = when (one.text(key)) {
                "present" -> PyroContinuity.PRESENT
                "open" -> PyroContinuity.OPEN
                "untested" -> PyroContinuity.UNTESTED
                else -> PyroContinuity.NO_DATA
            }
            fun flag(key: String) = one[key]?.jsonPrimitive?.boolean ?: false
            val result = PyroDirectResult.of(flag("was"), flag("now"), reading("before"), reading("after")).also { seen += it }
            assertEquals(one.text("text"), result.text(1), "$one")
            assertEquals(flag("good"), result == PyroDirectResult.FIRED, "$one")
        }
        assertEquals(PyroDirectResult.entries.toSet(), seen, "the file lost its cases")
    }

    /** Through a base station: by the rocket's own word where it sends one. */
    @Test
    fun aRelayedResultGoesByTheRocketsWord() {
        val cases = cases("relayed")
        assertEquals(9, cases.size, "the file lost its cases")
        for (one in cases) {
            fun reading(key: String) = when (one.text(key)) {
                "present" -> PyroContinuity.PRESENT
                "open" -> PyroContinuity.OPEN
                else -> PyroContinuity.NO_DATA
            }
            val result = PyroDirectResult.relayed(
                1, one.getValue("was").jsonPrimitive.boolean, one.getValue("pr").jsonPrimitive.intOrNull?.let(::RadioPyroReport),
                reading("before"), reading("after"),
            )
            assertEquals(one.text("text"), result?.text(1), "$one")
            assertEquals(one["good"] != null, result == PyroDirectResult.FIRED, "$one")
        }
    }

    @Test
    fun aBoardThatIsNotInMyDevicesIsNamedOnlyWhereItsIdIsKnown() {
        val cases = cases("unknownBoard")
        assertEquals(5, cases.size, "the file lost its cases")
        for (one in cases) {
            val said = PyroTestText.isUnknown(
                one.getValue("id").jsonPrimitive.contentOrNull, known = one.getValue("known").jsonPrimitive.boolean,
                shared = one["shared"] != null,
            )
            assertEquals(one.getValue("said").jsonPrimitive.boolean, said, "$one")
        }
    }

    /** Green takes a channel that went from CONT to OPEN, and the rocket's own word. */
    @Test
    fun everyOtherResultSaysToTreatTheChargeAsLive() {
        val flags = listOf(false, true)
        for (was in flags) for (now in flags) for (before in PyroContinuity.entries) for (after in PyroContinuity.entries) {
            val result = PyroDirectResult.of(was, now, before, after)
            val good = now && before == PyroContinuity.PRESENT && after == PyroContinuity.OPEN
            assertEquals(good, result == PyroDirectResult.FIRED, "$was $now $before $after")
            assertEquals(!good, "as live" in result.text(1), "$was $now $before $after")
        }
    }

    @Test
    fun theWords() {
        assertEquals(
            file.getValue("texts").jsonObject.mapValues { it.value.jsonPrimitive.content },
            mapOf(
                "button" to PyroTestText.BUTTON, "title" to PyroTestText.TITLE, "standBack" to PyroTestText.STAND_BACK,
                "tooLongAgo" to PyroTestText.TOO_LONG_AGO, "toChange" to PyroTestText.TO_CHANGE,
                "covered" to PyroTestText.COVERED, "unknownBoard" to PyroTestText.UNKNOWN_BOARD,
                "heading" to PyroRocket("Big Blue", boardId = 1, channels = null).target(1, UnitSystem.IMPERIAL).heading,
            ),
        )
    }
}
