package com.tinkerbug.tinkerrocket.protocol

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull

/** #1091 item 4: the summary file Android always wrote and never read. */
class FlightFiguresTest {
    @Test
    fun roundTripsTheNumbers() {
        val s = FlightSummary(
            maxAltitudeM = 412.5, maxSpeedMps = 88.25, burnoutTimeS = 1.6, apogeeTimeS = 9.1, settings = null,
            summaryVersion = FlightSummary.CURRENT_VERSION, maxThrustAccelMps2 = 90.0, flightTimeS = 61.5,
            descentRateDrogueMps = 20.0, descentRateMainMps = 5.5, landing = FlightLanding(40.1, -74.2, landed = true),
            pyroEvents = listOf(FlightPyroEvent(1, 9.2, 410.0), FlightPyroEvent(3, 30.0, null)),
        )
        assertEquals(
            FlightFigures(
                version = FlightSummary.CURRENT_VERSION, maxAltitudeM = 412.5, maxSpeedMps = 88.25,
                maxThrustAccelMps2 = 90.0, burnoutTimeS = 1.6, apogeeTimeS = 9.1,
                descentRateDrogueMps = 20.0, descentRateMainMps = 5.5, flightTimeS = 61.5,
                landing = s.landing, pyroEvents = s.pyroEvents,
            ),
            FlightFigures.fromJson(s.toJson()),
        )
    }

    @Test
    fun aStaleOrUnknownSettingsBlockCannotBlankTheRow() {
        // The iOS lesson of #1077: each number decodes on its own.
        val json = """{"max_altitude_m": 100.0, "max_speed_mps": null, "settings": {"imu": {"nonsense": true}}}"""
        assertEquals(FlightFigures(maxAltitudeM = 100.0), FlightFigures.fromJson(json))
    }

    @Test
    fun garbageIsNullNotAThrow() {
        assertNull(FlightFigures.fromJson("not json"))
        assertNull(FlightFigures.fromJson("[1,2,3]"))
        assertNull(FlightFigures.radioFromJson("""{"max_altitude_m": 100.0}"""))
    }
}
