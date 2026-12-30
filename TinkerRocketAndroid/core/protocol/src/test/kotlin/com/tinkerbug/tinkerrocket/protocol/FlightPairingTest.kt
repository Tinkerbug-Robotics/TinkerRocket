package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.double
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import java.io.File
import java.time.Instant
import kotlin.math.roundToLong
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * Which base station log is of which rocket flight (#2210), against the cases
 * both apps share (tests_cpp/fixtures/app_behavior/flight_pairing.json). iOS
 * twin: FlightPairingTests.swift.
 */
class FlightPairingTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("flight_pairing.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(list: String, atLeast: Int): List<JsonObject> {
        val cases = file.getValue(list).jsonArray.map { it.jsonObject }
        assertTrue(cases.size >= atLeast, "$list lost its cases")
        return cases
    }

    // ── Reading a case ──────────────────────────────────────────────────

    private fun JsonObject.text(k: String) = getValue(k).jsonPrimitive.content
    private fun JsonObject.textOrNull(k: String) = this[k]?.takeUnless { it is JsonNull }?.jsonPrimitive?.content
    private fun JsonObject.int(k: String) = this[k]?.takeUnless { it is JsonNull }?.jsonPrimitive?.int
    private fun JsonObject.ints(k: String) = this[k]?.jsonArray.orEmpty().map { it.jsonPrimitive.int }
    private fun JsonObject.texts(k: String) = this[k]?.jsonArray.orEmpty().map { it.jsonPrimitive.content }
    private fun JsonObject.number(k: String) = this[k]?.jsonPrimitive?.double
    private fun JsonObject.time(k: String) = number(k)?.let { Instant.ofEpochMilli((it * 1000).roundToLong()) }

    /** [[first, count], …] runs of marks; no key: the summary has none. */
    private fun JsonObject.frames(): Set<Long>? {
        val runs = this["frames"]?.jsonArray ?: return null
        val marks = HashSet<Long>()
        for (run in runs.map { it.jsonArray }) {
            val first = run[0].jsonPrimitive.long
            repeat(run[1].jsonPrimitive.int) { marks += first + it }
        }
        return marks
    }

    private fun JsonObject.landing(): FlightLanding? {
        val l = this["landing"]?.jsonArray ?: return null
        return FlightLanding(l[0].jsonPrimitive.double, l[1].jsonPrimitive.double, l[2].jsonPrimitive.boolean)
    }

    private fun rocket(o: JsonObject) = FlightPairing.Rocket(
        name = o.textOrNull("name") ?: "flight", networkId = o.int("networkId"), rocketId = o.int("rocketId"),
        flightIds = o.ints("flightIds"), frames = o.frames(),
        maxAltitudeM = o.number("maxAltitudeM"), landing = o.landing(), endedAt = o.time("endedAt"),
        added = o.texts("added"), removed = o.texts("removed"),
    )

    private fun heard(o: JsonObject) = FlightPairing.Heard(
        log = o.textOrNull("log") ?: "lora.bin", index = o.int("index") ?: 0,
        networkId = o.int("networkId"), rocketId = assertNotNull(o.int("rocketId")),
        flightIds = o.ints("flightIds"), frames = o.frames(),
        maxAltitudeM = o.number("maxAltitudeM"), landing = o.landing(),
        landed = o.getValue("landed").jsonPrimitive.boolean, from = o.time("from"), to = o.time("to"),
    )

    private fun text(v: FlightPairing.Verdict): String = when (v) {
        is FlightPairing.Verdict.Same -> "same:${v.basis.key}"
        is FlightPairing.Verdict.Different -> "different:${v.why.key}"
        FlightPairing.Verdict.Unsure -> "unsure"
    }

    private fun bytes(hex: String) = ByteArray(hex.length / 2) { hex.substring(2 * it, 2 * it + 2).toInt(16).toByte() }

    // ── The cases ───────────────────────────────────────────────────────

    @Test
    fun `the verdict on one flight and one heard flight`() {
        for (c in cases("verdicts", 42)) {
            val name = c.text("name")
            val r = rocket(c.getValue("rocket").jsonObject)
            val h = heard(c.getValue("heard").jsonObject)
            assertEquals(c.text("expect"), text(FlightPairing.verdict(r, h)), name)
            assertEquals(c.getValue("sameNumbers").jsonPrimitive.boolean, FlightPairing.sameNumbers(r, h), name)
        }
    }

    @Test
    fun `a whole phone`() {
        for (c in cases("pairs", 15)) {
            val name = c.text("name")
            val pairs = FlightPairing.pair(
                rockets = c.getValue("rockets").jsonArray.map { rocket(it.jsonObject) },
                heard = c.getValue("heard").jsonArray.map { heard(it.jsonObject) },
                logs = c.texts("logs"),
            )

            val links = c.getValue("links").jsonObject
            assertEquals(links.keys, pairs.links.keys, name)
            for ((flight, expected) in links) {
                assertEquals(
                    expected.jsonArray.map { it.jsonObject }.map { "${it.text("log")} ${it.int("index") ?: "-"} ${it.text("by")}" },
                    pairs.links.getValue(flight).map { "${it.log} ${it.index ?: "-"} ${it.basis.key}" },
                    "$name: $flight",
                )
            }
            val refused = c.getValue("refused").jsonObject
            assertEquals(refused.keys, pairs.refusals.keys, name)
            for ((flight, expected) in refused) {
                assertEquals(
                    expected.jsonArray.map { it.jsonObject }.map { "${it.text("log")} ${it.text("why")}" },
                    pairs.refusals.getValue(flight).map { "${it.log} ${it.why.key}" },
                    "$name: $flight",
                )
            }
            // What the list and a flight's page ask of them.
            for (log in c.texts("logs")) {
                val on = links.filterValues { list -> list.jsonArray.any { it.jsonObject.text("log") == log } }.keys
                assertEquals(on.sorted(), pairs.flights(log), "$name: $log")
            }
            for (flight in links.keys) {
                assertEquals(
                    links.getValue(flight).jsonArray.map { it.jsonObject.text("log") }.distinct(), pairs.logs(flight), "$name: $flight",
                )
            }
        }
    }

    @Test
    fun `what a frame says`() {
        val reader = BsLogCsvGenerator()
        for (c in cases("frame", 9)) {
            val name = c.text("name")
            val frame = bytes(c.text("hex"))
            val facts = reader.facts(frame)
            assertEquals(c.getValue("telemetry").jsonPrimitive.boolean, facts != null, name)
            if (facts == null) continue
            assertEquals(c.int("networkId"), facts.networkId, name)
            assertEquals(c.int("rocketId"), facts.rocketId, name)
            assertEquals(c.getValue("inTheAir").jsonPrimitive.boolean, facts.inTheAir, name)
            assertEquals(c.int("flightId"), facts.flightId, name)
            assertEquals(c.getValue("mark").jsonPrimitive.long, RadioFrames.mark(frame), name)
        }
    }

    @Test
    fun `the words`() {
        val texts = file.getValue("texts").jsonObject
        assertEquals(texts.text("section"), FlightPairing.SECTION_TITLE)
        assertEquals(texts.text("add"), FlightPairing.ADD_TITLE)
        assertEquals(texts.text("addAnyway"), FlightPairing.ADD_ANYWAY_TITLE)
        assertEquals(texts.text("remove"), FlightPairing.REMOVE_TITLE)
        assertEquals(texts.text("removeNote"), FlightPairing.REMOVE_NOTE)
        val by = texts.getValue("by").jsonObject
        assertEquals(FlightPairing.Basis.entries.map { it.key }.toSet(), by.keys, "every way a log gets on a flight has its words")
        for (basis in FlightPairing.Basis.entries) assertEquals(by.text(basis.key), FlightPairing.text(basis))
        val refused = texts.getValue("refused").jsonObject
        assertEquals(4, refused.size)
        for ((why, expected) in refused) {
            assertEquals(expected.jsonPrimitive.content, FlightPairing.text(FlightPairing.Why.entries.single { it.key == why }))
        }
        assertNull(FlightPairing.text(FlightPairing.Why.ROCKET))
        assertNull(FlightPairing.text(FlightPairing.Why.ID))
        val lines = texts.getValue("listLine").jsonArray.map { it.jsonObject }
        assertTrue(lines.size >= 3, "listLine lost its cases")
        for (c in lines) assertEquals(c.textOrNull("expect"), FlightPairing.listLine(c.int("logs")!!))
        val notes = texts.getValue("deleteNote").jsonArray.map { it.jsonObject }
        assertTrue(notes.size >= 6, "deleteNote lost its cases")
        for (c in notes) {
            assertEquals(c.textOrNull("expect"), FlightPairing.deleteNote(c.int("logs")!!, c.int("flights")!!))
        }
        assertEquals(FlightPairing.deleteNote(1, 1), FlightPairing.deleteNote(1), "one flight, where none is named")
    }

    /**
     * The frames a rocket recorded as sent: the rocket they name, the flight
     * IDs in them and a mark for each one sent in the air.
     */
    @Test
    fun `what a rocket's sent frames say`() {
        val radio = RadioFrames.sent(cases("frame", 9).map { bytes(it.text("hex")) })
        assertEquals(7, radio.networkId, "the last telemetry frame's")
        assertEquals(9, radio.rocketId)
        assertEquals(listOf(529), radio.flightIds)
        assertEquals(listOf(1372041631L, 699924609L, 2085403077L, 4186708879L), radio.frames)
        assertEquals(FlightRadio(), RadioFrames.sent(emptyList()))
    }

    // ── The summary files that carry it ─────────────────────────────────

    /** The keys iOS writes, so a flight shared from one phone reads on the other. */
    @Test
    fun `a rocket's summary has its radio block and what was decided by hand`() {
        val summary = FlightSummary(
            maxAltitudeM = 357.0, maxSpeedMps = null, burnoutTimeS = null, apogeeTimeS = null, settings = null,
            source = FlightSource(rocketId = 2, networkId = 3, flightId = 529),
            summaryVersion = FlightSummary.CURRENT_VERSION,
            radio = FlightRadio(networkId = 3, rocketId = 2, flightIds = listOf(529), frames = listOf(7, 4186708879L)),
            baseLogs = FlightBaseLogs(added = listOf("lora_a.bin"), removed = listOf("lora_b.bin")),
        )
        val json = Json.parseToJsonElement(summary.toJson()).jsonObject
        assertEquals(4, json.int("summary_version"))
        assertEquals(
            """{"flight_ids":[529],"frames":[7,4186708879],"network_id":3,"rocket_id":2}""", json.getValue("radio").toString(),
        )
        assertEquals("""{"added":["lora_a.bin"],"removed":["lora_b.bin"]}""", json.getValue("base_logs").toString())
        assertEquals("""{"flight_id":529,"network_id":3,"rocket_id":2}""", json.getValue("source").toString())

        val read = assertNotNull(FlightFigures.fromJson(summary.toJson()))
        assertEquals(summary.radio, read.radio)
        assertEquals(summary.baseLogs, read.baseLogs)
        assertEquals(summary.source, FlightSummary.sourceFromJson(summary.toJson()))

        // A log with no frames has the block with none; nothing decided has no key.
        val bare = summary.copy(radio = FlightRadio(), baseLogs = null).toJsonObject()
        assertEquals("""{"flight_ids":[],"frames":[]}""", bare.getValue("radio").toString())
        assertTrue("base_logs" !in bare)
    }

    /**
     * At a download the log says which network the rocket was on, and the
     * rocket's list which flight ID it gave the flight.
     */
    @Test
    fun `the network is the log's and the flight ID the list's`() {
        val live = FlightSource(networkId = 8, flightId = 529)
        assertEquals(FlightSource(networkId = 3, flightId = 529), FlightSource.merged(FlightSource(networkId = 3), live))
        assertEquals(8, FlightSource.merged(FlightSource(unitName = "Atlas"), live)?.networkId, "a log without the record")
        assertEquals(529, FlightSource.merged(FlightSource(flightId = 529), FlightSource(unitName = "Atlas"))?.flightId)
    }

    /** A rocket with no radio network set (0) says nothing of which it was on. */
    @Test
    fun `no network set is left out of where a flight came from`() {
        val none = FlightSource.fromLog(OcIdentityData(0, 1, 0, 2, 0, "9e8a1b2c", "", ""))
        assertNull(none.networkId)
        assertFalse("network_id" in none.toJsonObject())
        assertEquals(7, FlightSource.fromLog(OcIdentityData(0, 1, 7, 2, 0, "9e8a1b2c", "", "")).networkId)
    }

    /** A summary from before the marks has no radio at all, which is not the same as none sent. */
    @Test
    fun `an older summary reads as having no marks`() {
        val old = assertNotNull(FlightFigures.fromJson("""{"summary_version":3,"max_altitude_m":357}"""))
        assertNull(old.radio)
        assertEquals(FlightBaseLogs(), old.baseLogs)
        assertEquals(false, old.landingHeard)
        // Each key on its own (#1077): one of an unexpected kind loses itself alone.
        val odd = assertNotNull(
            FlightFigures.fromJson(
                """{"radio":{"frames":[5,"x",-1,6.0,4294967296],"flight_ids":"529","network_id":"3","rocket_id":2},
                   "base_logs":{"added":["lora_a.bin",7],"removed":{}}}""",
            ),
        )
        assertEquals(FlightRadio(rocketId = 2, frames = listOf(5, 6)), odd.radio)
        assertEquals(FlightBaseLogs(added = listOf("lora_a.bin")), odd.baseLogs)
    }

    /** A base station's log: each flight heard, with what puts it on a rocket's flight. */
    @Test
    fun `a flight heard has its marks, its IDs and its times`() {
        fun row(ms: Long, flags: Int, id: Int = 0, mark: Long = ms) = BsLogCsvGenerator.Row().apply {
            timeMs = ms
            networkId = 3
            rocketId = 2
            launch = flags and 1
            landed = (flags shr 3) and 1
            frame = if (id != 0) "slow" else "fast"
            flightId = id
            this.mark = mark
        }
        val flights = RadioFlights.find(
            listOf(
                row(1_000, 0x20), row(1_500, 0x31), row(2_000, 0x31, id = 529), row(2_500, 0x31),
                row(3_000, 0x49), row(3_500, 0x49, id = 529), row(4_000, 0x31),
                // On the pad again, and up again without its landing being heard.
                row(9_000, 0x20), row(9_500, 0x31, id = 530), row(10_000, 0x31, id = 531),
            ),
        )
        assertEquals(listOf(listOf(1_500L, 2_000L, 2_500L), listOf(9_500L, 10_000L)), flights.map { it.frames })
        assertEquals(listOf(listOf(529), listOf(530, 531)), flights.map { it.flightIds })
        assertEquals(listOf<Double?>(1.5, 9.5), flights.map { it.fromS })
        assertEquals(listOf<Double?>(3.0, 10.0), flights.map { it.toS }, "the landing, else the last frame in the air")
        assertEquals(listOf(true, false), flights.map { it.landed })
        assertEquals(listOf<Int?>(3, 3), flights.map { it.networkId })

        val json = Json.parseToJsonElement(RadioFlights.toJson(flights)).jsonObject
        assertEquals(FlightSummary.CURRENT_VERSION, json.int("summary_version"))
        val first = (json.getValue("flights") as JsonArray)[0].jsonObject
        assertEquals(
            setOf(
                "rocket_id", "max_altitude_m", "max_speed_mps", "flight_time_s",
                "network_id", "flight_ids", "frames", "from_s", "to_s", "landed",
            ),
            first.keys,
        )
        val read = assertNotNull(FlightFigures.radioFromJson(RadioFlights.toJson(flights)))
        assertEquals(
            listOf(FlightRadio(3, 2, listOf(529), listOf(1_500, 2_000, 2_500)), FlightRadio(3, 2, listOf(530, 531), listOf(9_500, 10_000))),
            read.map { it.radio },
        )
        assertEquals(listOf(true, false), read.map { it.landingHeard })
        assertEquals(listOf<Double?>(1.5, 9.5), read.map { it.fromS })
        assertEquals(listOf<Double?>(3.0, 10.0), read.map { it.toS })
    }

    /** No more marks than are kept, so a long recording cannot grow its summary without end. */
    @Test
    fun `no more marks are kept than a flight has room for`() {
        val air = bytes(cases("frame", 9).first().text("hex"))
        assertEquals(RadioFrames.KEPT, RadioFrames.sent(List(RadioFrames.KEPT + 10) { air }).frames.size)
        val rows = List(RadioFrames.KEPT + 10) { i ->
            BsLogCsvGenerator.Row().apply { timeMs = i * 500L; rocketId = 2; launch = 1; frame = "fast"; mark = i.toLong() }
        }
        assertEquals(RadioFrames.KEPT, RadioFlights.find(rows).single().frames.size)
        // Then having none in common says nothing.
        val full = (0L until RadioFrames.KEPT).toSet()
        val other = (100_000L until 100_000L + RadioFrames.KEPT).toSet()
        assertEquals(
            FlightPairing.Verdict.Unsure,
            FlightPairing.verdict(
                FlightPairing.Rocket("flight", rocketId = 2, frames = full),
                FlightPairing.Heard("lora.bin", 0, rocketId = 2, frames = other, landed = true),
            ),
        )
    }

    /** A decision by hand goes into the summary as it is, with every other key kept. */
    @Test
    fun `what was decided is written into the summary it has`() {
        val decided = FlightBaseLogs().with("lora_a.bin", on = false)
        assertEquals(FlightBaseLogs(removed = listOf("lora_a.bin")), decided)
        assertEquals(FlightBaseLogs(added = listOf("lora_a.bin")), decided.with("lora_a.bin", on = true))
        assertTrue(FlightBaseLogs().isEmpty)

        val old = """{"zeta":{"b":1,"a":[1.5,2]},"max_altitude_m":357.0,"base_logs":{"added":["lora_x.bin"],"removed":[]}}"""
        val json = Json.parseToJsonElement(decided.writtenInto(old)).jsonObject
        assertEquals(listOf("base_logs", "max_altitude_m", "zeta"), json.keys.toList())
        assertEquals("""{"b":1,"a":[1.5,2]}""", json.getValue("zeta").toString(), "a key this build does not know stays as it was")
        assertEquals(decided, FlightFigures.from(json).baseLogs)
        // A flight with no summary, or one that is not JSON, gets one.
        for (none in listOf(null, "", "not json", "[1]")) {
            assertEquals(decided, FlightFigures.fromJson(decided.writtenInto(none))?.baseLogs, "$none")
        }
    }

    /** The rocket's log has every frame it sent (0xF1): the summary takes its marks from them. */
    @Test
    fun `the generator reads the frames the rocket recorded as sent`() {
        fun record(frame: ByteArray): ByteArray {
            val body = byteArrayOf(MsgType.LORA.toByte(), frame.size.toByte()) + frame
            val crc = Crc16.compute(body)
            return byteArrayOf(0xAA.toByte(), 0x55, 0xAA.toByte(), 0x55) + body + byteArrayOf((crc shr 8).toByte(), crc.toByte())
        }
        val tiny = WireFixtures.bytes("csv/tiny_flight.bin")
        assertEquals(FlightRadio(), CsvGenerator().summary(tiny).radio, "a log without any: the block, with none")

        val frames = cases("frame", 9).map { bytes(it.text("hex")) }
        val summary = CsvGenerator().summary(frames.fold(tiny) { log, frame -> log + record(frame) })
        assertEquals(RadioFrames.sent(frames), summary.radio)
        assertEquals(4, summary.radio?.frames?.size)
        assertEquals(FlightSummary.CURRENT_VERSION, summary.summaryVersion)
    }
}
