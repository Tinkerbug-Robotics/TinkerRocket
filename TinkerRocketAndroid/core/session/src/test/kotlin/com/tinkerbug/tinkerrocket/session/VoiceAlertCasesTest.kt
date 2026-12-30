package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import java.io.File
import kotlin.math.roundToLong
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.double
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive

/**
 * What the phone says, and when it keeps quiet: the cases both apps share
 * (tests_cpp/fixtures/app_behavior/voice_alerts.json).  iOS twin:
 * VoiceAlertCasesTests.swift.
 */
class VoiceAlertCasesTest {

    private val cases = Json.parseToJsonElement(
        File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("voice_alerts.json").readText(),
    ).jsonObject

    private fun list(name: String, atLeast: Int): List<JsonObject> =
        cases.getValue(name).jsonArray.map { it.jsonObject }
            .also { assertTrue(it.size >= atLeast, "the file lost its cases") }

    private fun JsonObject.text(k: String) = getValue(k).jsonPrimitive.content
    private fun JsonObject.num(k: String) = getValue(k).jsonPrimitive.double
    private fun JsonObject.numOrNull(k: String) = this[k]?.jsonPrimitive?.doubleOrNull
    private fun JsonObject.yes(k: String) = this[k]?.jsonPrimitive?.boolean == true
    private fun JsonObject.units() = if (text("units") == "metric") UnitSystem.METRIC else UnitSystem.IMPERIAL
    private fun ms(seconds: Double) = (seconds * 1000).roundToLong()

    // ── Words ────────────────────────────────────────────────────────────

    @Test
    fun theWords() {
        val words = cases.getValue("words").jsonObject
        for ((key, text) in mapOf(
            "liftoff" to VoiceWords.LIFTOFF, "rocketLinkLost" to VoiceWords.ROCKET_LINK_LOST,
            "rocketLinkBack" to VoiceWords.ROCKET_LINK_BACK, "landed" to VoiceWords.LANDED,
            "predictedLanding" to VoiceWords.PREDICTED_LANDING, "launchNotDetected" to VoiceWords.LAUNCH_NOT_DETECTED,
            "launchNotDetectedTitle" to VoiceWords.LAUNCH_NOT_DETECTED_TITLE,
        )) assertEquals(words.text(key), text, key)
        fun pair(key: String) = words.getValue(key).jsonArray.map { it.jsonPrimitive.content }
        pair("launchNotDetectedText").let { (name, text) -> assertEquals(text, VoiceWords.launchNotDetectedText(name)) }
        pair("nowCalling").let { (name, text) -> assertEquals(text, VoiceWords.nowCalling(name)) }
        for (one in words.getValue("named").jsonArray.map { it.jsonArray }) {
            val (name, callout, spoken) = one.map { it.jsonPrimitive.contentOrNull }
            assertEquals(spoken, VoiceWords.named(name, callout!!))
        }
    }

    @Test
    fun aVerdictAsItIsSpoken() {
        val verdicts = cases.getValue("verdicts").jsonArray.map { one -> one.jsonArray.map { it.jsonPrimitive.content } }
        assertTrue(verdicts.size >= 10, "the file lost its cases")
        for ((headline, spoken) in verdicts) assertEquals(spoken, VoiceWords.verdict(headline))
    }

    @Test
    fun howFarAndWhichWay() {
        for (one in list("fromPad", 15)) {
            assertEquals(one.text("text"), VoiceWords.fromPad(one.num("distanceM"), one.num("bearingDeg"), one.units()))
        }
    }

    // ── A flight ─────────────────────────────────────────────────────────

    /** Speaks one sentence at a time, each for as long as the case says. */
    private class Voice(private val sentenceMs: Long) : AnnouncerSpeech {
        var nowMs = 0L
        private var quietFromMs = -1L
        val said = mutableListOf<String>()
        override val isBusy get() = nowMs < quietFromMs
        override fun speak(text: String, interrupt: Boolean) {
            said += line(nowMs, text, interrupt)
            quietFromMs = (if (interrupt) nowMs else maxOf(nowMs, quietFromMs)) + sentenceMs
        }
        override fun stop() { quietFromMs = nowMs }

        /** What was said before the flight does not count. */
        fun startOver() { stop(); said.clear() }
    }

    private fun frame(o: JsonObject): TelemetryData {
        val bits = mapOf("launch" to 0x01, "apogee" to 0x404, "pastApogee" to 0x400, "landed" to 0x08, "sim" to 0x100)
        return TelemetryData(
            state = o.text("st"), stateReceived = true,
            pressureAlt = o.numOrNull("alt")?.toFloat(), altitudeRate = o.numOrNull("rate")?.toFloat(),
            maxAltM = o.numOrNull("maxAlt")?.toFloat(), maxSpeedMps = o.numOrNull("maxSpeed")?.toFloat(),
            latitude = o.numOrNull("lat"), longitude = o.numOrNull("lon"),
            gnssAlt = o.numOrNull("galt")?.toFloat(), numSats = o.numOrNull("nsat")?.toInt() ?: 0,
            flightStatusBits = o["flags"]?.jsonArray.orEmpty()
                .fold(0) { all, flag -> all or bits.getValue(flag.jsonPrimitive.content) },
            dataStatus = if (o.yes("stale")) TelemetryData.DataStatus.STALE else TelemetryData.DataStatus.LIVE,
        )
    }

    /** Null in the case: that rocket was not heard before. */
    private fun frameBefore(step: JsonObject): TelemetryData? =
        step.getValue("follow").takeIf { it !is JsonNull }?.let { frame(it.jsonObject) }

    @Test
    fun whatAFlightSays() {
        for (flight in list("flights", 19)) {
            val voice = Voice(ms(flight.numOrNull("speaks") ?: 0.0))
            var rocket: VoiceRocket? = null
            val announcer = FlightAnnouncer(
                voice, clock = { voice.nowMs }, unitSystem = { flight.units() }, voiceRocket = { rocket },
            )
            announcer.setEnabled(true)   // says "Voice ready"
            voice.startOver()

            for (step in flight.getValue("steps").jsonArray.map { it.jsonObject }) {
                voice.nowMs = ms(step.num("t"))
                when {
                    "rocket" in step -> rocket = step.getValue("rocket").takeIf { it !is JsonNull }?.jsonObject
                        ?.let { VoiceRocket(it.text("name"), it.yes("several")) }
                    "follow" in step -> announcer.followStream(frameBefore(step))
                    "reset" in step -> announcer.reset()
                    "say" in step -> announcer.say(step.text("say"))
                    "sayNow" in step -> announcer.sayNow(step.text("sayNow"))
                    else -> announcer.processTelemetry(frame(step))
                }
            }
            val expected = flight.getValue("says").jsonArray.map { it.jsonObject }
                .map { line(ms(it.num("t")), it.text("text"), it.yes("cut")) }
            assertEquals(expected, voice.said, flight.text("name"))
        }
    }

    /** With voice off nothing at all is spoken, whatever the case. */
    @Test
    fun withVoiceOff_nothingIsSaid() {
        for (flight in list("flights", 19)) {
            val voice = Voice(0)
            val announcer =
                FlightAnnouncer(voice, clock = { voice.nowMs }, voiceRocket = { VoiceRocket("Atlas", several = true) })
            for (step in flight.getValue("steps").jsonArray.map { it.jsonObject }) {
                voice.nowMs = ms(step.num("t"))
                when {
                    "follow" in step -> announcer.followStream(frameBefore(step))
                    "say" in step || "sayNow" in step -> { announcer.say("x"); announcer.sayNow("x") }
                    "st" in step -> announcer.processTelemetry(frame(step))
                }
            }
            assertTrue(voice.said.isEmpty(), flight.text("name"))
        }
    }

    // ── A rocket outside a flight ────────────────────────────────────────

    @Test
    fun whatIsSaidOfARocketOutsideAFlight() {
        for (one in list("rockets", 24)) {
            val rules = RocketCallouts()
            val said = one.getValue("steps").jsonArray.map { it.jsonObject }.flatMap { step ->
                (step.num("t").toLong()..step.num("until").toLong()).flatMap { second ->
                    val facts = step.getValue("rockets").jsonArray.map { rocket(it.jsonObject, second) }
                    rules.note(facts, second * 1000).map { "$second: ${it.spoken}" }
                }
            }
            val expected = one.getValue("says").jsonArray.map { it.jsonObject }
                .map { "${it.num("t").toLong()}: ${it.text("text")}" }
            assertEquals(expected, said, one.text("name"))
        }
    }

    private fun rocket(o: JsonObject, second: Long): RocketCallouts.Facts {
        val radio = o["radio"] as JsonPrimitive?
        return RocketCallouts.Facts(
            id = o.text("id"), name = o.text("name"),
            phase = RocketCallouts.Facts.Phase.valueOf(o.text("phase").uppercase()),
            level = StatusLevel.valueOf(o.text("level").uppercase()), headline = o.text("headline"),
            radioSilentMs = radio?.let { if (it.content == "live") 0 else second * 1000 - ms(it.double) },
            lostAfterMs = ms(o.numOrNull("lostAfter") ?: 60.0),
            isVoice = o.yes("voice"), baseDown = o.yes("baseDown"),
        )
    }

    // ── A launch nobody detected ─────────────────────────────────────────

    @Test
    fun aLaunchTheFlightComputerDidNotDetect() {
        for (one in list("missedLaunch", 14)) {
            val watch = MissedLaunch()
            val seen = one.getValue("frames").jsonArray.map { it.jsonObject }
                .filter { watch.note(frame(it), ms(it.num("t"))) }.map { it.num("t") }
            assertEquals(listOfNotNull(one.numOrNull("seenAt"), one.numOrNull("seenAgainAt")), seen, one.text("name"))
        }
    }

    // ── Taps ─────────────────────────────────────────────────────────────

    @Test
    fun whichTapsVibrate() {
        val taps = cases.getValue("taps").jsonObject.filterKeys { it != "_comment" }.mapValues { it.value.jsonPrimitive.content }
        assertEquals(taps, HapticTap.entries.associate { it.key to it.kind.name.lowercase() })
    }

    private companion object {
        fun line(ms: Long, text: String, cut: Boolean) = "$ms ${if (cut) "over" else "after"}: $text"
    }
}
