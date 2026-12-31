package com.tinkerbug.tinkerrocket.session

import kotlin.test.Test
import kotlin.test.assertEquals

/**
 * Pins the display formats to the iOS `UnitFormatter` outputs (#160) — the
 * values here were computed from the iOS format strings, so a change on
 * either side that un-twins the formatting fails this suite.
 */
class UnitFormatterTest {

    private val m = UnitSystem.METRIC
    private val i = UnitSystem.IMPERIAL

    @Test
    fun `altitude promotes to km in metric, never to miles in imperial`() {
        assertEquals("400 m", UnitFormatter.altitude(400.0, m))
        assertEquals("1.50 km", UnitFormatter.altitude(1500.0, m))
        assertEquals("1312 ft", UnitFormatter.altitude(400.0, i))
        // 5-figure feet, still feet — apogees beat a mile routinely.
        assertEquals("16404 ft", UnitFormatter.altitude(5000.0, i))
        assertEquals("m", UnitFormatter.altitudeUnit(m))
        assertEquals("ft", UnitFormatter.altitudeUnit(i))
        // Raw conversion (iOS metersToDisplay) — the pyro trigger text
        // composes "%.0f%s on descent" from these two.
        assertEquals(150.0, UnitFormatter.altitudeValue(150.0, m), 0.0001)
        assertEquals(492.126, UnitFormatter.altitudeValue(150.0, i), 0.001)
        // Round trip (iOS displayToMeters): entry in ft parses back to meters.
        assertEquals(150.0, UnitFormatter.altitudeToMeters(492.126, i), 0.001)
        assertEquals(150.0, UnitFormatter.altitudeToMeters(150.0, m), 0.0001)
    }

    @Test
    fun `distance promotes to km and miles`() {
        assertEquals("730 m", UnitFormatter.distance(730.0, m))
        assertEquals("2.4 km", UnitFormatter.distance(2400.0, m))
        assertEquals("853 ft", UnitFormatter.distance(260.0, i))
        assertEquals("1.49 mi", UnitFormatter.distance(2400.0, i))
    }

    @Test
    fun `speed and acceleration`() {
        assertEquals("95.0 m/s", UnitFormatter.speed(95.0, m))
        assertEquals("311.7 ft/s", UnitFormatter.speed(95.0, i))
        assertEquals("19.61 m/s²", UnitFormatter.acceleration(19.6133, m))
        assertEquals("2.00 g", UnitFormatter.acceleration(19.6133, i))
        assertEquals("g", UnitFormatter.accelerationUnit(i))
        assertEquals(2.0, UnitFormatter.accelerationValue(19.6133, i), 0.0001)
    }

    @Test
    fun `temperature converts to fahrenheit`() {
        assertEquals("20.0 °C", UnitFormatter.temperature(20.0, m))
        assertEquals("68.0 °F", UnitFormatter.temperature(20.0, i))
    }

    @Test
    fun `display rounding ties to even, matching iOS and the CSV (#1086 item 6)`() {
        val m = UnitSystem.METRIC
        // The reported case: palt = 124.5 must print 124 m (ties-to-even),
        // NOT 125 (HALF_UP), so two phones on the pad agree with iOS.
        assertEquals("124 m", UnitFormatter.altitude(124.5, m))
        // 123.5 ties down to 124 either way — both were already agreeing.
        assertEquals("124 m", UnitFormatter.altitude(123.5, m))
        // 125.5 ties to even -> 126.
        assertEquals("126 m", UnitFormatter.altitude(125.5, m))
        // The suffix and multi-decimal path still work.
        assertEquals("1.50 km", UnitFormatter.altitude(1500.0, m))
        // Negative that rounds to zero keeps its sign, like printf.
        assertEquals("-0 m", UnitFormatter.altitude(-0.2, m))
    }

    @Test
    fun `a pyro channel's trigger has its altitude in the display unit, with no space`() {
        assertEquals("150m AGL on descent", UnitFormatter.pyroTrigger(1, 150f, UnitSystem.METRIC))
        assertEquals("492ft AGL on descent", UnitFormatter.pyroTrigger(1, 150f, UnitSystem.IMPERIAL))
        // A time is one in either.
        assertEquals("2.5s after apogee", UnitFormatter.pyroTrigger(0, 2.5f, UnitSystem.IMPERIAL))
        assertEquals("0.75s after launch", UnitFormatter.pyroTrigger(2, 0.75f, UnitSystem.METRIC))
    }

    @Test
    fun `speedValue round-trips through the display unit (#1073)`() {
        val m = UnitSystem.METRIC
        val i = UnitSystem.IMPERIAL
        // metric is identity
        assertEquals(5.0, UnitFormatter.speedValue(5.0, m), 0.0001)
        assertEquals(5.0, UnitFormatter.speedToMps(5.0, m), 0.0001)
        // imperial: 5 m/s == 16.404 ft/s, and back
        assertEquals(16.404, UnitFormatter.speedValue(5.0, i), 0.001)
        assertEquals(5.0, UnitFormatter.speedToMps(16.404, i), 0.001)
        // the field round-trip the Simulation screen relies on: edit in the
        // display unit, store canonical m/s, get the same number back.
        val storedMps = UnitFormatter.speedToMps(
            UnitFormatter.speedValue(7.3, i), i)
        assertEquals(7.3, storedMps, 0.0001)
    }

    /** iOS UnitFormatterTests, "Chart column conversion". */
    @Test
    fun `a chart's column follows the units, with its name`() {
        fun check(column: String, value: Double, label: String, converted: Double) {
            val (name, values) = UnitFormatter.convertSeries(column, listOf(value), UnitSystem.IMPERIAL)
            assertEquals(label, name)
            assertEquals(converted, values.single(), 1e-3)
            assertEquals(column to listOf(value), UnitFormatter.convertSeries(column, listOf(value), UnitSystem.METRIC))
        }
        check("Pressure Altitude (m)", 100.0, "Pressure Altitude (ft)", 328.084)
        check("Velocity Up (m/s)", 10.0, "Velocity Up (ft/s)", 32.8084)
        check("Low-G Acceleration X (m/s2)", 9.80665, "Low-G Acceleration X (g)", 1.0)
        check("Barometer Temperature (C)", 100.0, "Barometer Temperature (°F)", 212.0)
        for (same in listOf("Roll (deg)", "Gyro X (deg/s)", "State of Charge (%)", "Voltage (V)", "Pressure (Pa)", "pressure_alt")) {
            check(same, 42.0, same, 42.0)
        }
    }
}
