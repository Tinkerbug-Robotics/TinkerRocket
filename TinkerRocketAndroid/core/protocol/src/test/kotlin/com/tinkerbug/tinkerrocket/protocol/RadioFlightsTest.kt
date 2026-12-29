package com.tinkerbug.tinkerrocket.protocol

import kotlin.math.PI
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * The flights in a base station's log (#2157, T08-S12). iOS's RadioFlightsTests
 * has the same cases.
 */
class RadioFlightsTest {

    private fun row(
        s: Int, rocket: Int = 1, launch: Boolean = true, landed: Boolean = false, slow: Boolean = false,
        alt: Double = 0.0, speed: Double = 0.0, fix: Boolean = true, y: Double = 0.0,
    ) = BsLogCsvGenerator.Row().apply {
        timeMs = s * 1000L
        rocketId = rocket
        this.launch = if (launch) 1 else 0
        this.landed = if (landed) 1 else 0
        frame = if (slow) "slow" else "fast"
        maxAlt = alt
        maxSpeed = speed
        numSats = if (fix) 9 else 0
        // On the equator, y meters east of Greenwich.
        ecefX = 6_378_137.0
        ecefY = y
    }

    @Test
    fun oneFlight_fromThePadToTheGround() {
        val f = RadioFlights.find(
            listOf(
                row(0, launch = false, slow = true, alt = 3.0), row(10), row(11, slow = true, alt = 200.0, speed = 90.0),
                row(30, slow = true, alt = 900.0, speed = 150.0), row(100, y = 500.0), row(130, landed = true, y = 600.0),
                row(131, landed = true, slow = true, alt = 900.0, speed = 150.0),
                row(170, landed = true, y = 605.0), row(400, landed = true, y = 2_000.0),   // carried back
            ),
        ).single()
        assertEquals(listOf<Double?>(900.0, 150.0, 120.0), listOf(f.maxAltitudeM, f.maxSpeedMps, f.flightTimeS))
        assertTrue(f.landing!!.landed)
        assertEquals(605 / 6_378_137.0 * 180 / PI, f.landing!!.lon, 1e-8)
    }

    /** No landing heard: no flight time, and the position is the last heard. */
    @Test
    fun aLogThatEndsInTheAir() {
        val f = RadioFlights.find(
            listOf(row(0, launch = false), row(10), row(20, y = 40.0), row(21, fix = false)),
        ).single()
        assertNull(f.flightTimeS)
        assertNull(f.maxAltitudeM, "no slow frame arrived, so it was never heard: not 0")
        assertEquals(false, f.landing?.landed)
        assertTrue(f.landing!!.lon > 0)
    }

    /** Logging began after the launch, so when that was isn't known. */
    @Test
    fun aLogThatBeginsInTheAir() {
        val f = RadioFlights.find(
            listOf(row(5, slow = true, alt = 50.0, speed = 1.0), row(60, landed = true)),
        ).single()
        assertNull(f.flightTimeS)
        assertEquals(50.0, f.maxAltitudeM)
    }

    @Test
    fun twoRockets_andTwoFlightsOfOne() {
        val flights = RadioFlights.find(
            listOf(
                row(0, launch = false), row(0, rocket = 2, launch = false),
                row(10), row(12, rocket = 2), row(13, slow = true, alt = 100.0), row(14, rocket = 2, slow = true, alt = 700.0),
                row(50, landed = true), row(80, launch = false), row(90), row(91, slow = true, alt = 300.0),
            ),
        )
        assertEquals(listOf(1, 2, 1), flights.map { it.rocketId })
        assertEquals(listOf<Double?>(100.0, 700.0, 300.0), flights.map { it.maxAltitudeM })
        assertEquals(listOf(40.0, null, null), flights.map { it.flightTimeS })
        val read = FlightFigures.radioFromJson(RadioFlights.toJson(flights))!!
        assertEquals(flights.map { it.maxAltitudeM }, read.map { it.maxAltitudeM })
    }

    @Test
    fun nothingFlew(): Unit =
        assertEquals(emptyList(), RadioFlights.find(listOf(row(0, launch = false), row(1, launch = false))))
}
