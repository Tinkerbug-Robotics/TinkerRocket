package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import java.io.File
import kotlin.math.ceil
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.double
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive

/**
 * What the Flight card says of a flight: the cases both apps share
 * (tests_cpp/fixtures/app_behavior/flight_watch.json), and the voice, which
 * must see the same parachutes. iOS twin: FlightWatchTests.swift.
 */
class FlightWatchTest {

    private class Flight(
        val name: String,
        val recovery: RecoveryProfile?,
        val padGapMs: Long,
        val packets: List<Pair<Long, TelemetryData>>,
        val checks: List<JsonObject>,
    )

    private fun JsonObject.str(k: String) = this[k]!!.takeIf { it !is JsonNull }?.jsonPrimitive?.content
    private fun JsonObject.num(k: String) = this[k]!!.jsonPrimitive.double

    private fun flights(): List<Flight> {
        val file = Json.parseToJsonElement(
            File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("flight_watch.json").readText(),
        ).jsonObject
        val p = file["profile"]!!.jsonObject
        val recovery = RecoveryProfile(
            drogueMps = p.num("drogueMps"), mainMps = p.num("mainMps"), mainDeployAglM = p.num("mainDeployAglM"),
            pyroMainAglM = p.num("pyroMainAglM"), hasDrogue = p["hasDrogue"]!!.jsonPrimitive.boolean,
        )
        return file["flights"]!!.jsonArray.map { it.jsonObject }.map { flight ->
            var from = 0.0
            val packets = flight["parts"]!!.jsonArray.map { it.jsonObject }.flatMap { part ->
                val start = from
                from += part.num("for")
                if ("quiet" in part) return@flatMap emptyList()
                val every = part.num("every")
                (0 until ceil(part.num("for") / every).toInt()).map {
                    ((start + it * every) * 1000).toLong() to packet(part, it * every)
                }
            }
            Flight(
                flight.str("name")!!, recovery.takeIf { flight["profile"]!!.jsonPrimitive.boolean },
                (flight["padGapS"]?.jsonPrimitive?.int ?: 0) * 1000L, packets,
                flight["checks"]!!.jsonArray.map { it.jsonObject },
            )
        }
    }

    private fun packet(part: JsonObject, afterS: Double): TelemetryData {
        val state = part.str("st")!!
        return TelemetryData(
            state = state,
            altitudeRate = part.num("rate").toFloat(),
            pressureAlt = (part.num("alt") + part.num("rate") * afterS).toFloat(),
            flightStatusBits = (if (state == "PRELAUNCH") 0 else 0x01) or
                (if ("apogee" in part) 0x04 or 0x400 else 0) or (if ("landed" in part) 0x08 else 0),
        )
    }

    @Test
    fun whatTheCardSays() {
        val flights = flights()
        assertEquals(10, flights.size, "the file lost its cases")
        for (flight in flights) for (check in flight.checks) {
            val at = (check.num("at") * 1000).toLong()
            val watch = FlightWatch()
            for ((ms, t) in flight.packets.takeWhile { it.first <= at }) {
                watch.note(t, START + ms, { flight.padGapMs }, { flight.recovery })
            }
            val name = "${flight.name}, at $at ms"
            assertEquals(check.str("clock"), watch.seen.clock(START + at), name)
            assertEquals(
                check["canopies"]!!.jsonArray.map { it.jsonPrimitive.content },
                watch.seen.canopyLines(UnitSystem.IMPERIAL), name,
            )
            assertEquals(check.str("touchdown"), watch.seen.touchdown(START + at), name)
        }
    }

    /**
     * The same parachute on the same packet, or the card and the voice would
     * contradict each other.
     */
    @Test
    fun theVoiceSeesTheSameParachutes() {
        var seen = 0
        for (flight in flights()) {
            val spoken = mutableListOf<String>()
            val speech = object : AnnouncerSpeech {
                override val isBusy = false
                override fun speak(text: String, interrupt: Boolean) { spoken += text }
                override fun stop() = Unit
            }
            var now = START
            val voice = FlightAnnouncer(speech, initialEnabled = true, clock = { now }, recovery = { flight.recovery })
            val watch = FlightWatch()
            for ((ms, t) in flight.packets) {
                now = START + ms
                spoken.clear()
                val before = watch.seen.canopies.size
                watch.note(t, now, recovery = { flight.recovery })
                voice.processTelemetry(t)
                val words = when (watch.seen.canopies.drop(before).singleOrNull()?.kind) {
                    DeploymentKind.DROGUE -> "Drogue out."
                    DeploymentKind.MAIN -> "Main out."
                    DeploymentKind.CHUTE -> "Chute out."
                    null -> null
                }
                assertEquals(words, spoken.firstOrNull { it.endsWith(" out.") }, "${flight.name}, at $ms ms")
                if (words != null) seen++
            }
        }
        assertTrue(seen > 5, "nothing was compared")
    }

    @Test
    fun oldPacketsDoNotCount() {
        val watch = FlightWatch()
        for (status in listOf(TelemetryData.DataStatus.STALE, TelemetryData.DataStatus.SYNCING)) {
            watch.note(TelemetryData(state = "INFLIGHT", flightStatusBits = 0x08, dataStatus = status), START)
        }
        assertEquals(FlightSeen(), watch.seen)
    }

    @Test
    fun anEntryIsFoundBeforeAndAfterTheNetworkIsKnown() {
        val watched = mapOf(RocketKey(0, 1) to "early", RocketKey(5, 2) to "two")
        assertEquals("early", FlightWatch.of(RocketKey(5, 1), watched)?.value)
        assertEquals("two", FlightWatch.of(RocketKey(5, 2), watched)?.value)
        assertNull(FlightWatch.of(RocketKey(6, 2), watched), "another network's")
        assertNull(FlightWatch.of(null, watched))
    }

    private companion object {
        const val START = 1_800_000_000_000L
    }
}
