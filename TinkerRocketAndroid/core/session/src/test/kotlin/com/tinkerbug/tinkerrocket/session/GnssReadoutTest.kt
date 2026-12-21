package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.RawNavStatus
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlin.test.Test
import kotlin.test.assertEquals

/** The GNSS page's Receiver card ([GnssReadout]).  iOS twin: GnssReadoutTests, the same cases and words. */
class GnssReadoutTest {

    private fun rows(t: TelemetryData, receiver: String?): List<String> =
        GnssReadout.receiverRows(t, receiver).map { it.text }

    @Test
    fun withAFixShowsTheGdop() {
        val t = TelemetryData(numSats = 14, gdop = 1.84f)
        assertEquals(listOf("Receiver: mosaic-G5", "GDOP: 1.8"), rows(t, "mosaic-G5"))
    }

    @Test
    fun beforeTheFirstFixShowsWhatItTracks() {
        // The firmware zeroes GDOP without a fix: it is not shown.
        val t = TelemetryData(numSats = 0, gnssTrack = (42 shl 8) or 7, gdop = 0f)
        assertEquals(
            listOf("Receiver: PX1105R", "Tracked: 7, strongest 42 dB-Hz"),
            rows(t, "PX1105R"),
        )
    }

    @Test
    fun trackingNothingNamesNoStrongestSignal() {
        val t = TelemetryData(gnssTrack = 0)
        assertEquals(listOf("Tracked: 0"), rows(t, null))
    }

    @Test
    fun theSatellitesInTheReceiversOwnFixAreNotARow() {
        val t = TelemetryData(numSats = 9)
        assertEquals(emptyList(), rows(t, ""))
    }

    // ── Navigation Filter (0xD5) ─────────────────────────────────────────

    private fun nav(
        flags: Int = RawNavStatus.FLAG_RUNNING or RawNavStatus.FLAG_AIDED,
        pr: Double? = 1.31,
        rr: Double? = 0.052,
    ) = RawNavStatus(
        timeUs = 1, flags = flags, usedRanges = 14, refusedRanges = 2, usedDopplers = 15, refusedDopplers = 0,
        positionSigmaM = 0.84, velocitySigmaMps = 0.052, headingSigmaDeg = 1.23,
        rangeResidualM = pr, dopplerResidualMps = rr,
    )

    @Test
    fun theNavigationFilterSaysWhatGnssDoesToTheState() {
        assertEquals(
            listOf(
                "Ranges: 14 fused, 2 refused", "Range residual RMS: 1.31 m",
                "Dopplers: 15 fused", "Doppler residual RMS: 0.052 m/s",
                "Position: ±0.84 m", "Velocity: ±0.052 m/s", "Heading: ±1.2°",
            ),
            GnssReadout.navFilterRows(nav()).map { it.text },
        )
    }

    @Test
    fun withNoRecentEpochItSaysSoAndKeepsTheSigmas() {
        assertEquals(
            listOf("GNSS: no epoch in the last 2 s", "Position: ±0.84 m", "Velocity: ±0.052 m/s", "Heading: ±1.2°"),
            GnssReadout.navFilterRows(nav(flags = RawNavStatus.FLAG_RUNNING)).map { it.text },
        )
    }

    @Test
    fun anUnsetHeadingAndNoResidualsAreSaid() {
        val rows = GnssReadout.navFilterRows(
            nav(flags = RawNavStatus.FLAG_RUNNING or RawNavStatus.FLAG_AIDED or RawNavStatus.FLAG_HEADING_UNSET,
                pr = null, rr = null),
        ).map { it.text }
        assertEquals("Range residual RMS: none fused", rows[1])
        assertEquals("Doppler residual RMS: none fused", rows[3])
        assertEquals("Heading: not set yet", rows.last())
    }

    @Test
    fun aStoppedFilterIsOneRow() {
        assertEquals(listOf("Filter: not running"), GnssReadout.navFilterRows(nav(flags = 0)).map { it.text })
    }
}
