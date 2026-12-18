package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlin.test.Test
import kotlin.test.assertEquals

/** The GNSS page's Receiver card ([GnssReadout]).  iOS twin: GnssReadoutTests, the same cases and words. */
class GnssReadoutTest {

    private fun rows(t: TelemetryData, receiver: String?): List<String> =
        GnssReadout.receiverRows(t, receiver).map { it.text }

    @Test
    fun withAFixShowsTheCountAndGdop() {
        val t = TelemetryData(numSats = 14, gdop = 1.84f)
        assertEquals(listOf("Receiver: mosaic-G5", "In the fix: 14", "GDOP: 1.8"), rows(t, "mosaic-G5"))
    }

    @Test
    fun beforeTheFirstFixShowsWhatItTracks() {
        // The firmware zeroes GDOP without a fix: it is not shown.
        val t = TelemetryData(numSats = 0, gnssTrack = (42 shl 8) or 7, gdop = 0f)
        assertEquals(
            listOf("Receiver: PX1105R", "In the fix: 0", "Tracked: 7, strongest 42 dB-Hz"),
            rows(t, "PX1105R"),
        )
    }

    @Test
    fun trackingNothingNamesNoStrongestSignal() {
        val t = TelemetryData(gnssTrack = 0)
        assertEquals(listOf("In the fix: 0", "Tracked: 0"), rows(t, null))
    }

    @Test
    fun anUnknownReceiverAndNoTrackingWordShowTheCountAlone() {
        val t = TelemetryData(numSats = 9)
        assertEquals(listOf("In the fix: 9"), rows(t, ""))
    }
}
