package com.tinkerbug.tinkerrocket.protocol

import kotlin.math.abs
import kotlin.math.max
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull

/**
 * MotorEjection: a motor's own charge in the accelerometer, by the flight
 * report's rule. iOS MotorEjectionTests pins the same cases; both run the
 * example flights in FlightNumbersTest.
 */
class MotorEjectionTest {

    private val launchUs = 3_000_000L
    private val landedUs = 30_000_000L

    /**
     * 1 kHz: the pad to 3 s, 6 g of thrust to 4 s, a coast, a parachute from
     * 9 s. [knocks]: how hard, at those times.
     */
    private fun imu(
        knocks: Map<Long, Double> = emptyMap(),
        burns: List<LongRange> = emptyList(),
        coast: (Long) -> Double = { 0.3 },
    ): List<MotorEjection.Sample> = (0L..32_000_000L step 1_000).map { t ->
        val along = when {
            burns.any { t in it } -> 5.0
            t < launchUs || t > 9_000_000 -> 1.0
            t <= 4_000_000 -> 6.0
            else -> -coast(t)
        }
        MotorEjection.Sample(t, along, knocks[t] ?: abs(along))
    }

    private fun charge(imu: List<MotorEjection.Sample>, ascentFires: List<Long> = emptyList()): Long? =
        MotorEjection.charge(imu, launchUs, landedUs, ascentFires)

    /** Dated at its own peak; the parachute's jerk after it was harder. */
    @Test
    fun theFirstCharge_notTheHardestKnock() {
        val knocks = mapOf(8_000_000L to 12.0, 8_003_000L to 40.0, 8_500_000L to 90.0, 31_000_000L to 150.0)
        assertEquals(8_003_000L, charge(imu(knocks)))
    }

    @Test
    fun aFlightWithoutACharge_hasNone() {
        assertNull(charge(imu()))
        assertNull(charge(imu(mapOf(8_000_000L to 3.9))), "under 4 g")
        assertNull(charge(imu(mapOf(29_500_000L to 150.0))), "the landing, before its flag")
        assertNull(charge(imu(mapOf(4_100_000L to 40.0))), "at the burnout")
        assertNull(charge(imu().map { MotorEjection.Sample(it.t, 1.0, 1.0) }), "never left the pad")
        assertNull(charge(emptyList()))
    }

    /** The air holds a fast rocket back at more than 4 g. */
    @Test
    fun theDragOfAFastCoast_isNotACharge() {
        val drag: (Long) -> Double = { max(0.3, 10 - 2.5 * (it * 1e-6 - 4)) }
        assertNull(charge(imu(coast = drag)))
        assertEquals(8_800_000L, charge(imu(mapOf(8_800_000L to 60.0), coast = drag)))
    }

    /** A bench recording: the whole log is searched. */
    @Test
    fun withoutALaunchOrALanding() {
        assertEquals(8_000_000L, MotorEjection.charge(imu(mapOf(8_000_000L to 40.0)), launchUs = null, landedUs = null))
    }

    /**
     * A second motor, lit by a channel that fired at 5 s, burns from 5.3 to
     * 6.3 s. Its light and the stage's own charge are knocks too.
     */
    @Test
    fun aStaging_isNotTheEjection() {
        val staged = imu(
            mapOf(5_005_000L to 30.0, 5_300_000L to 20.0, 8_000_000L to 40.0),
            burns = listOf(5_300_000L..6_300_000L),
        )
        val fired = listOf(5_000_000L)
        assertEquals(5_005_000L, charge(staged))
        assertEquals(8_000_000L, charge(staged, fired))
        assertNull(charge(staged.filter { it.t !in 6_200_000L..6_400_000L }, fired), "the log lost the second burn's end")
        // A channel that lit nothing: its jolt is over within half a second.
        val separated = imu(mapOf(5_005_000L to 30.0, 5_600_000L to 20.0, 8_000_000L to 40.0))
        assertEquals(8_000_000L, charge(separated, fired))
    }
}
