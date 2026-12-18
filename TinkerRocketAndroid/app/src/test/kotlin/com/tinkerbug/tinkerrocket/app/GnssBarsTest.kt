package com.tinkerbug.tinkerrocket.app

import com.tinkerbug.tinkerrocket.protocol.GnssConstellation
import com.tinkerbug.tinkerrocket.session.GnssSignalHistory
import org.junit.Assert.assertEquals
import org.junit.Test

/** The GNSS page's bars: their scale, the trace's, and what a reader hears.  iOS twin: GnssSatReportTests.testBarsAndTraceScale. */
class GnssBarsTest {

    @Test
    fun barsAndTraceScale() {
        assertEquals(0.0, GnssBars.fraction(0), 0.0)
        assertEquals(0.8, GnssBars.fraction(44), 1e-9)
        assertEquals(1.0, GnssBars.fraction(60), 0.0)
        assertEquals(0.0, GnssBars.traceY(10), 0.0)
        assertEquals(0.5, GnssBars.traceY(35), 1e-9)
        assertEquals(1.0, GnssBars.traceX(100.0, 100.0), 0.0)
        assertEquals(0.5, GnssBars.traceX(70.0, 100.0), 1e-9)
        assertEquals(0.0, GnssBars.traceX(10.0, 100.0), 0.0)
        val row = GnssSignalHistory.Row("2:7", "E07", GnssConstellation.GALILEO, 38, true, null, emptyList())
        assertEquals("Galileo 07, 38 dB-Hz", GnssBars.spoken(row))
        assertEquals("Galileo 07, no signal now", GnssBars.spoken(row.copy(cno = 0)))
        assertEquals("Galileo 07, 38 dB-Hz, 67 degrees above the horizon", GnssBars.spoken(row.copy(elevationDeg = 67)))
        // beside the label: the angle, below the horizon too; a dash before it is known
        assertEquals("67°", GnssBars.elevationText(67))
        assertEquals("-3°", GnssBars.elevationText(-3))
        assertEquals("–", GnssBars.elevationText(null))
    }
}
