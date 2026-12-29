package com.tinkerbug.tinkerrocket.protocol

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

class ScaleBarTest {
    @Test
    fun aRoundLengthInTheUsersUnits() {
        for ((meters, metric, imperial) in listOf(
            Triple(0.7, "0.5 m", "2 ft"), Triple(37.0, "20 m", "100 ft"), Triple(160.0, "100 m", "500 ft"),
            Triple(999.0, "500 m", "2000 ft"), Triple(1_700.0, "1 km", "1 mi"), Triple(9_000.0, "5 km", "5 mi"),
        )) {
            assertEquals(metric, ScaleBar.within(meters, imperial = false).label)
            assertEquals(imperial, ScaleBar.within(meters, imperial = true).label)
        }
    }

    @Test
    fun theBarIsAsLongAsItSays_andFits() {
        assertEquals(500 * 0.3048, ScaleBar.within(160.0, imperial = true).meters, 1e-9)
        for (m in listOf(0.01, 3.0, 47.0, 1609.0, 25_000.0)) {
            for (imperial in listOf(true, false)) assertTrue(ScaleBar.within(m, imperial).meters <= m)
        }
    }
}
