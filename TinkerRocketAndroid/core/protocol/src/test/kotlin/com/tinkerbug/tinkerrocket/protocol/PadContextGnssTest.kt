package com.tinkerbug.tinkerrocket.protocol

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull

/**
 * #2054: PadContextGnss (PCX_GNSS = kind 10 of MSG_PAD_CONTEXT 0x9E) — the GNSS
 * receiver + firmware a flight flew, read from the log so it survives a dead
 * link at download. Mirrors iOS FlightSourceTests.testPadContextGnssDecode.
 */
class PadContextGnssTest {

    /** A MSG_PAD_CONTEXT payload: 7-byte header (time_us, kind, part, parts) + body. */
    private fun payload(kind: Int, gnssType: Int, version: String, versionField: Int = 40): ByteArray {
        val v = version.toByteArray(Charsets.UTF_8)
        val body = ByteArray(1 + versionField)
        body[0] = gnssType.toByte()
        v.copyInto(body, 1, 0, minOf(v.size, versionField))
        return byteArrayOf(0, 0, 0, 0, kind.toByte(), 0, 1) + body
    }

    @Test
    fun `decodes a PX1105R record`() {
        val g = PadContextGnss.decode(payload(kind = 10, gnssType = 5, version = "3.6.0 1.7.33 230831"))
        assertEquals(PadContextGnss(gnssType = 5, version = "3.6.0 1.7.33 230831"), g)
        assertEquals("PX1105R", g?.modelName)
        assertEquals("3.6.0 1.7.33 230831", g?.firmwareVersion)
    }

    @Test
    fun `names every known receiver, else null`() {
        assertEquals("u-blox", PadContextGnss(1, "").modelName)
        assertEquals("mosaic-G5", PadContextGnss(2, "").modelName)
        assertEquals("LC86G", PadContextGnss(3, "").modelName)
        assertEquals("gnss-sdr-dev", PadContextGnss(4, "").modelName)
        assertEquals("PX1105R", PadContextGnss(5, "").modelName)
        assertNull(PadContextGnss(0, "").modelName, "NONE")
        assertNull(PadContextGnss(99, "").modelName, "a type this app predates")
    }

    @Test
    fun `an empty version reads as none, not an empty string`() {
        val g = PadContextGnss.decode(payload(kind = 10, gnssType = 2, version = ""))
        assertEquals(2, g?.gnssType)
        assertEquals("mosaic-G5", g?.modelName)
        assertNull(g?.firmwareVersion)
    }

    @Test
    fun `another pad-context kind is not a gnss record`() {
        assertNull(PadContextGnss.decode(payload(kind = 1, gnssType = 5, version = "x")), "PCX_CAL")
    }

    @Test
    fun `a short payload is rejected`() {
        assertNull(PadContextGnss.decode(ByteArray(7)), "header only, no body")
        assertNull(PadContextGnss.decode(ByteArray(47)), "body one byte short of 41")
    }
}
