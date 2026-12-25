package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.GnssConstellation
import com.tinkerbug.tinkerrocket.protocol.GnssSatReport
import com.tinkerbug.tinkerrocket.protocol.Klobuchar
import com.tinkerbug.tinkerrocket.protocol.PadCalState
import com.tinkerbug.tinkerrocket.protocol.PadCalStatus
import com.tinkerbug.tinkerrocket.protocol.PadIonoSource
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * The minute of history the GNSS page's bars draw ([GnssSignalHistory]):
 * strongest first, a satellite that drops reading 0 until its window empties,
 * and what the page says around them ([GnssReadout]).  The 0xD3 golden itself
 * is walked in FileOpsDispatchGoldenTest.  iOS twin: GnssSatReportTests, the
 * same cases and words.
 */
class GnssSignalHistoryTest {

    private fun report(vararg sats: Triple<Int, Int, Int>, numSvs: Int = 20) = GnssSatReport(
        timeUs = 0, itowMs = 0, numSvs = numSvs,
        sats = sats.map { GnssSatReport.Sat(it.first, it.second, it.third, null, null, 0) },
    )

    /**
     * The row shows the angle the latest record that placed the satellite
     * gave: an unplaced record (no ephemeris yet) keeps the last one.
     */
    @Test
    fun theRowKeepsTheLatestElevation() {
        fun sat(cno: Int, elev: Int?) = GnssSatReport(
            timeUs = 0, itowMs = 0, numSvs = 1,
            sats = listOf(GnssSatReport.Sat(0, 12, cno, elev, null, 0)),
        )
        var h = GnssSignalHistory().add(sat(40, null), 100.0)
        assertNull(h.rows.first().elevationDeg)
        h = h.add(sat(41, 34), 101.0)
        assertEquals(34, h.rows.first().elevationDeg)
        h = h.add(sat(42, null), 102.0)
        assertEquals(34, h.rows.first().elevationDeg)
        h = h.add(sat(42, 35), 103.0)
        assertEquals(35, h.rows.first().elevationDeg)
    }

    @Test
    fun strongestFirstThenByConstellation() {
        val h = GnssSignalHistory().add(
            report(Triple(6, 5, 40), Triple(0, 12, 44), Triple(2, 7, 40), Triple(0, 3, 40), Triple(3, 23, 31)),
            100.0,
        )
        // equal ones: GPS, Galileo, BeiDou, GLONASS
        assertEquals(listOf("G12", "G03", "E07", "R05", "C23"), h.rows.map { it.label })
        assertEquals(
            listOf(GnssConstellation.GPS, GnssConstellation.GALILEO, GnssConstellation.BEIDOU, GnssConstellation.GLONASS),
            h.constellations,
        )
        assertEquals(5, h.trackedNow)
        assertEquals(20, h.latestNumSvs)
    }

    @Test
    fun aDroppedSatelliteReadsZeroUntilItsMinuteHasNoSignal() {
        var h = GnssSignalHistory()
            .add(report(Triple(0, 12, 44), Triple(0, 3, 30)), 100.0)
            .add(report(Triple(0, 12, 45)), 101.0)
        val g03 = assertNotNull(h.rows.firstOrNull { it.label == "G03" })
        assertEquals(0, g03.cno)
        assertEquals(listOf(30, 0), g03.trace.map { it.cno })
        assertEquals("G03", h.rows.last().label)   // sorted below the tracked
        assertEquals(1, h.trackedNow)
        // still on the page at the ranking 60 s on (its 30 is in the window);
        // its row holds once the 30 leaves, until the next ranking drops it
        h = h.add(report(Triple(0, 12, 45)), 160.0)
        assertNotNull(h.rows.firstOrNull { it.label == "G03" })
        h = h.add(report(Triple(0, 12, 45)), 160.5)
        assertEquals(listOf("G12", "G03"), h.rows.map { it.label })
        assertEquals(listOf(0, 0, 0), h.rows.last().trace.map { it.cno })
        h = h.add(report(Triple(0, 12, 45)), 220.0)
        assertNull(h.rows.firstOrNull { it.label == "G03" })
        // the window holds a minute of G12
        val g12 = assertNotNull(h.rows.firstOrNull { it.label == "G12" })
        assertEquals(160.0, g12.trace.first().t)
        assertEquals(3, g12.trace.size)
    }

    @Test
    fun theOrderHoldsForAMinuteThenRanksByTheMinute() {
        var h = GnssSignalHistory().add(report(Triple(0, 12, 44), Triple(0, 3, 40), Triple(2, 7, 35)), 100.0)
        assertEquals(listOf("G12", "G03", "E07"), h.rows.map { it.label })
        // E07 overtakes both and a new G05 comes: the order holds, G05 below
        val later = report(Triple(0, 12, 41), Triple(0, 3, 40), Triple(2, 7, 47), Triple(0, 5, 46))
        h = h.add(later, 101.0)
        assertEquals(listOf("G12", "G03", "E07", "G05"), h.rows.map { it.label })
        assertEquals(listOf(41, 40, 47, 46), h.rows.map { it.cno })   // the bars are live
        for (t in 102 until 160) h = h.add(later, t.toDouble())
        assertEquals(listOf("G12", "G03", "E07", "G05"), h.rows.map { it.label })
        // a minute after the last ranking: strongest over the minute first
        h = h.add(later, 160.0)
        assertEquals(listOf("E07", "G05", "G12", "G03"), h.rows.map { it.label })
    }

    @Test
    fun theRankingGoesByTheMinuteNotTheLatestRecord() {
        var h = GnssSignalHistory()
        for (t in 100 until 160) h = h.add(report(Triple(0, 12, 45), Triple(0, 3, 30)), t.toDouble())
        // one record with the order reversed: the minute still puts G12 first
        h = h.add(report(Triple(0, 12, 20), Triple(0, 3, 40)), 160.0)
        assertEquals(listOf("G12", "G03"), h.rows.map { it.label })
    }

    @Test
    fun liveForFiveSecondsAfterTheLastRecord() {
        var h = GnssSignalHistory()
        assertFalse(h.isLive(0.0))
        h = h.add(report(Triple(0, 1, 40)), 100.0)
        assertTrue(h.isLive(105.0))
        assertFalse(h.isLive(105.1))
    }

    @Test
    fun thePhonesIonosphereWords() {
        val today = Klobuchar(listOf(1, 2, 3, 4, 5, 6, 7, 8), 17082)
        val yesterday = Klobuchar(listOf(1, 2, 3, 4, 5, 6, 7, 8), 17081)
        val d = PadCalReadout.date(17082)
        val y = PadCalReadout.date(17081)
        assertEquals("This phone has", GnssReadout.PHONE_IONOSPHERE_LABEL)
        assertEquals("none", GnssReadout.phoneIonosphereText(null))
        assertEquals("set of $d", GnssReadout.phoneIonosphereText(today))
        // offline, the card says it cannot get today's for none or an older set
        assertTrue(GnssReadout.ionosphereIsStale(null, 17082))
        assertTrue(GnssReadout.ionosphereIsStale(yesterday, 17082))
        assertFalse(GnssReadout.ionosphereIsStale(today, 17082))
        assertEquals("Download Ionosphere", GnssReadout.IONOSPHERE_DOWNLOAD_TITLE)
        assertEquals("No internet: connect to download the newest set.", GnssReadout.IONOSPHERE_OFFLINE_TEXT)
        assertNull(GnssReadout.ionosphereDownloadText(null, 17082))
        assertEquals(
            "Downloaded the set of $d. A connected board gets it on its own.",
            GnssReadout.ionosphereDownloadText(IonosphereDownload.Got(17082), 17082),
        )
        assertEquals(
            "This phone has the newest set NOAA has posted, of $y.",
            GnssReadout.ionosphereDownloadText(IonosphereDownload.Got(17081), 17082),
        )
        assertEquals(
            "The download failed; the phone keeps the set it has.",
            GnssReadout.ionosphereDownloadText(IonosphereDownload.Failed, 17082),
        )
    }

    @Test
    fun thePageSaysWhatItHas() {
        var h = GnssSignalHistory()
        assertEquals("Satellites", GnssReadout.satellitesHeader(h))
        assertEquals("No satellite report from the board yet.", GnssReadout.satellitesWaitingText(false))
        assertNull(GnssReadout.satellitesStaleText(h, 50.0))
        h = h.add(report(Triple(0, 12, 44), Triple(2, 7, 38)), 100.0)
        assertEquals("Satellites: 2", GnssReadout.satellitesHeader(h))
        assertNull(GnssReadout.satellitesStaleText(h, 103.0))
        assertEquals("Last report 12 s ago.", GnssReadout.satellitesStaleText(h, 112.4))
        assertEquals("No satellite has a signal.", GnssReadout.satellitesWaitingText(true))
        assertEquals("This board's receiver runs no raw-GNSS filter.", GnssReadout.NO_SURVEY_TEXT)
    }

    @Test
    fun theBandsSplitOnceTheL5BandComes() {
        var l5 = GnssSignalHistory()
        assertFalse(GnssReadout.showsBands(l5))
        assertEquals("L5 Band", GnssReadout.satellitesHeader(l5, GnssReadout.L5_BAND_TITLE))
        l5 = l5.add(report(Triple(0, 12, 40), Triple(2, 7, 37), Triple(3, 30, 0)), 100.0)
        assertTrue(GnssReadout.showsBands(l5))
        assertEquals("L5 Band: 2 Satellites", GnssReadout.satellitesHeader(l5, GnssReadout.L5_BAND_TITLE))
        val l1 = GnssSignalHistory().add(report(Triple(0, 12, 44)), 100.0)
        assertEquals("L1 Band: 1 Satellite", GnssReadout.satellitesHeader(l1, GnssReadout.L1_BAND_TITLE))
        assertEquals(
            "Bar: C/N0 now, in dB-Hz. Line trace: the last minute of C/N0 history.",
            GnssReadout.SATELLITES_FOOTER,
        )
    }

    /**
     * The Ionosphere card: the rocket's set in use, the one it stores and the
     * phone's (a stored set of GPS day 17082 in use, the 0xD0 golden's).
     */
    @Test
    fun theIonosphereCardsRows() {
        val s = PadCalStatus(
            timeUs = 61_234_567, calState = PadCalState.RUNNING, calProgress = 42,
            calGravityMg = 1003, satsTracked = 14, satsNoEph = 2, satsSettling = 3,
            satsCorrected = 9, corrRmsCm = 87, ionoSource = PadIonoSource.BROADCAST, flags = 0x0F,
            ionoGpsDay = 17082, ionoAgeDays = -1, padFixes = 1500, padSecs = 240,
            padScatterCm = 180, padLatE7 = 399_716_265, padLonE7 = -749_363_464, padAltMm = -31_234,
            posSigmaCm = 215,
        )
        val phone = Klobuchar(listOf(1, 2, 3, 4, 5, 6, 7, 8), 17083)
        assertEquals(
            listOf(
                "Board uses: stored set, 0 days old",
                "Board stores: set of ${PadCalReadout.date(17082)}",
                "This phone has: set of ${PadCalReadout.date(17083)}",
            ),
            GnssReadout.ionosphereRows(s, phone).map { it.text },
        )
        assertEquals("none", GnssReadout.ionosphereRows(s, null).last().value)
        assertEquals("Ionosphere", GnssReadout.IONOSPHERE_TITLE)
        assertEquals("none", GnssReadout.setText(null))
    }
}
