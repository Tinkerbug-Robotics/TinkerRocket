package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * #1658: a downloaded flight records which rocket and computer it came from.
 * The summary gains `source` (filled at download) and `settings.board` (from
 * the log); both read back on their own, like the headline numbers (#1077).
 * Keys match iOS FlightSourceTests.
 */
class FlightSourceTest {

    private val full = FlightSource(
        unitId = "a1cae150", unitName = "Atlas", rocketProfile = "Piercer Mini", rocketId = 2,
        fcBoard = "V5", ocBoard = "V5", fcFw = "41b2ab92", ocFw = "41b2ab92",
        fcGnss = "u-blox", downloadedAt = "2026-10-24T18:03:00Z",
    )

    @Test
    fun `unknown fields are left out, not nulled`() {
        val obj = FlightSource(unitId = "a1cae150", ocBoard = "V5").toJsonObject()
        assertEquals(setOf("unit_id", "oc_board"), obj.keys)
    }

    @Test
    fun `source rides the summary after settings and round-trips`() {
        val bare = FlightSummary(912.0, 173.0, 1.3, 8.9, settings = null)
        assertFalse("source" in bare.toJsonObject().keys, "no device, no source")

        val text = bare.copy(source = full).toJson()
        assertEquals(
            listOf("apogee_time_s", "burnout_time_s", "max_altitude_m", "max_speed_mps", "source"),
            (Json.parseToJsonElement(text) as JsonObject).keys.toList(),
        )
        assertEquals(full, FlightSummary.sourceFromJson(text))
        assertEquals(912.0, FlightFigures.fromJson(text)?.maxAltitudeM, "headline unaffected")
    }

    @Test
    fun `board reads from settings`() {
        val text = """{ "settings" : { "board" : "M1 (asserted)", "fw_git_sha" : "abc" } }"""
        assertEquals("M1 (asserted)", FlightSummary.boardFromJson(text))
    }

    @Test
    fun `an old sidecar has neither, and that is not an error`() {
        val text = """{ "max_altitude_m" : 311.0, "settings" : { "fw_git_sha" : "abc" } }"""
        assertNull(FlightSummary.sourceFromJson(text))
        assertNull(FlightSummary.boardFromJson(text))
        assertEquals(311.0, FlightFigures.fromJson(text)?.maxAltitudeM)
    }

    @Test
    fun `malformed blocks read as absent`() {
        assertNull(FlightSummary.sourceFromJson("""{ "source" : "Atlas" }"""))
        assertNull(FlightSummary.boardFromJson("""{ "settings" : { "board" : 9 } }"""))
        assertNull(FlightSummary.sourceFromJson("not json"))
        // A field of the wrong type is dropped; the rest of the block survives.
        val partial = FlightSummary.sourceFromJson("""{ "source" : { "unit_id" : 7, "unit_name" : "Atlas" } }""")
        assertEquals(FlightSource(unitName = "Atlas"), partial)
    }

    @Test
    fun `the label is the profile, else the unit name`() {
        assertEquals("Piercer Mini", full.rocketLabel)
        assertEquals("Atlas", full.copy(rocketProfile = null).rocketLabel)
        assertNull(FlightSource().rocketLabel)
    }

    @Test
    fun `the generator writes the log's board into settings`() {
        val (_, summary) = CsvGenerator().writeCsv(WireFixtures.bytes("csv/tiny_flight.bin"))
        assertEquals("V9", summary.settings?.board)
        // #1658 step 3: the out computer's part comes from its record in the
        // log; only the app knows the profile and when it was downloaded.
        assertEquals(
            FlightSource(
                unitId = "9e8a1b2c", unitName = "Twenty-char unitname", rocketId = 2,
                networkId = 7,   // #2210: the network it was on is in the same record
                ocBoard = "M1", ocFw = "41b2ab92-m1+20261022-1126",
            ),
            summary.source,
        )
    }

    @Test
    fun `firstFrame stops at the first settings frame`() {
        val bin = WireFixtures.bytes("csv/tiny_flight.bin")
        val frame = assertNotNull(MessageParser.firstFrame(bin, MsgType.FLIGHT_SETTINGS))
        val first = MessageParser.parse(bin).first { it.type == MsgType.FLIGHT_SETTINGS }
        assertTrue(frame.payload.contentEquals(first.payload))
        assertEquals("V9", FlightSettingsData.decode(frame.payload)?.boardRevName)
        assertNull(MessageParser.firstFrame(bin, 0xFE), "absent type")
    }

    // #2054: GNSS receiver + firmware from the log (PCX_GNSS).

    @Test
    fun `the gnss firmware rides the source and round-trips`() {
        val s = full.copy(fcGnss = "PX1105R", fcGnssFw = "3.6.0 1.7.33 230831")
        assertEquals("3.6.0 1.7.33 230831", (s.toJsonObject()["fc_gnss_fw"] as JsonPrimitive).content)
        val text = FlightSummary(1.0, 2.0, 3.0, 4.0, settings = null, source = s).toJson()
        assertEquals(s, FlightSummary.sourceFromJson(text))
    }

    @Test
    fun `the firmware comes from the log, the model survives a dead link`() {
        val log = FlightSource(fcGnss = "PX1105R", fcGnssFw = "3.6.0 1.7.33 230831")
        // A working link names the model but carries no firmware version.
        val live = FlightSource(fcGnss = "PX1105R", downloadedAt = "2026-12-13T00:00:00Z")
        FlightSource.merged(log, live)!!.let {
            assertEquals("PX1105R", it.fcGnss)
            assertEquals("3.6.0 1.7.33 230831", it.fcGnssFw, "firmware comes from the log")
        }
        // A dead link: live knew neither; the log carries both.
        FlightSource.merged(log, FlightSource(downloadedAt = "2026-12-13T00:00:00Z"))!!.let {
            assertEquals("PX1105R", it.fcGnss, "the model survives a dead link")
            assertEquals("3.6.0 1.7.33 230831", it.fcGnssFw)
        }
    }

    @Test
    fun `the receiver that flew wins over the one fitted at download`() {
        // Flown with one receiver, downloaded with another fitted: never one's
        // model with another's firmware.
        val log = FlightSource(fcGnss = "PX1105R", fcGnssFw = "3.6.0 1.7.33 230831")
        FlightSource.merged(log, FlightSource(fcGnss = "u-blox"))!!.let {
            assertEquals("PX1105R", it.fcGnss)
            assertEquals("3.6.0 1.7.33 230831", it.fcGnssFw)
        }
        // A log without the record leaves the model to the link, as before.
        FlightSource.merged(FlightSource(unitName = "Atlas"), FlightSource(fcGnss = "u-blox"))!!.let {
            assertEquals("u-blox", it.fcGnss)
            assertNull(it.fcGnssFw)
        }
    }

    @Test
    fun `the generator reads the receiver from the log`() {
        fun source(vararg records: Pair<Int, String>): FlightSource {
            var log = WireFixtures.bytes("csv/tiny_flight.bin")
            records.forEach { (type, version) -> log += gnssFrame(type, version) }
            return assertNotNull(CsvGenerator().writeCsv(log).second.source)
        }
        val live = FlightSource(fcGnss = "u-blox")

        val flown = source(5 to "3.6.0 1.7.33 230831")
        assertEquals("PX1105R", flown.fcGnss)
        assertEquals("3.6.0 1.7.33 230831", flown.fcGnssFw)
        assertEquals("9e8a1b2c", flown.unitId, "beside the out computer's part")

        // A restart in flight writes again, here with no receiver up.
        val restarted = source(5 to "3.6.0 1.7.33 230831", 0 to "")
        assertEquals("PX1105R", restarted.fcGnss)
        assertEquals("3.6.0 1.7.33 230831", restarted.fcGnssFw)
        assertEquals("PX1105R", source(2 to "", 5 to "x").fcGnss, "of two named, the later")

        // No receiver running is an answer; so is one this app predates.
        assertEquals("none", FlightSource.merged(source(0 to ""), live)?.fcGnss)
        assertEquals("unknown (type 99)", FlightSource.merged(source(99 to "x"), live)?.fcGnss)

        // No record: the link's.
        assertNull(source().fcGnss)
        assertEquals("u-blox", FlightSource.merged(source(), live)?.fcGnss)
    }

    /** A PCX_GNSS record as it sits in a log: preamble, type, length, payload, CRC16. */
    private fun gnssFrame(type: Int, version: String): ByteArray {
        val payload = byteArrayOf(0, 0, 0, 0, PadContextGnss.KIND.toByte(), 0, 1, type.toByte()) +
            version.toByteArray(Charsets.UTF_8).copyOf(40)
        val body = byteArrayOf(MsgType.PAD_CONTEXT.toByte(), payload.size.toByte()) + payload
        val crc = Crc16.compute(body)
        return byteArrayOf(0xAA.toByte(), 0x55, 0xAA.toByte(), 0x55) + body +
            byteArrayOf((crc shr 8).toByte(), crc.toByte())
    }
}
