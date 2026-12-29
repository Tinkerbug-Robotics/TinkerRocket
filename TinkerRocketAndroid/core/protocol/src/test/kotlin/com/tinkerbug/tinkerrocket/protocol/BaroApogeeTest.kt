package com.tinkerbug.tinkerrocket.protocol

import java.io.ByteArrayOutputStream
import kotlin.math.max
import kotlin.math.pow
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * BaroApogee: the saved summary's pad pressure and max altitude, by the flight
 * report's rules. iOS BaroApogeeTests pins the same cases.
 */
class BaroApogeeTest {

    private val pad = 101_325.0
    private val stepUs = 2_000L          // a 500 Hz barometer
    private val launchUs = 3_000_000L

    private fun pressure(h: Double): Double = pad * (1.0 - h / 44_330.0).pow(5.255)

    /**
     * A 1,000 m flight: launch at 3 s, the top at 12 s, down at 20 m/s after,
     * the motor's ignition pulling the bay 4 kPa down for the 40 ms before
     * the launch flag and 0.1 s after it.
     */
    private fun trueAltitude(tUs: Long): Double {
        val t = tUs * 1e-6
        if (t < 3) return 0.0
        if (t <= 12) return 1000 - (1000.0 / 81.0) * (t - 12) * (t - 12)
        return max(0.0, 1000 - 20 * (t - 12))
    }

    private fun flight(pulseFromUs: Long? = null, pulseToUs: Long = 0, strayAtUs: Long? = null): List<Pair<Long, Double>> {
        val out = ArrayList<Pair<Long, Double>>()
        var t = 0L
        while (t <= 30_000_000L) {
            var h = trueAltitude(t)
            if (pulseFromUs != null && t >= pulseFromUs && t <= pulseToUs) h += 200   // the charge
            if (strayAtUs != null && t == strayAtUs) h += 500
            var p = pressure(h)
            if (t + 40_000 >= launchUs && t <= launchUs + 100_000) p -= 4_000         // ignition
            out.add(t to p)
            t += stepUs
        }
        return out
    }

    private fun nonSensor(tUs: Long, pyroStatus: Int = 0, apogeeFlags: Int = 0): Pair<Long, NonSensorDataSi> {
        val out = ByteArrayOutputStream()
        fun le(v: Long, n: Int) = repeat(n) { out.write(((v shr (8 * it)) and 0xFF).toInt()) }
        le(tUs, 4)
        repeat(5) { le(0, 2) }          // q0..q3, roll_cmd
        repeat(6) { le(0, 4) }          // positions, velocities
        le(0, 1); le(0, 1)              // flags, rocket_state
        le(0, 2)                        // baro_alt_rate_dmps
        le(pyroStatus.toLong(), 1); le(apogeeFlags.toLong(), 1)
        val raw = assertNotNull(NonSensorData.decode(out.toByteArray()))
        return tUs to SensorConverter().convertNonSensor(raw)
    }

    // ---- The pad ----------------------------------------------------------

    @Test
    fun `the ignition is not the pad`() {
        val g = assertNotNull(BaroApogee.groundPressure(flight(), launchUs))
        assertEquals(pad, g, 0.01)
        // The old rule, the last 100 samples before the flag, took 20 of the
        // ignition's and read 800 Pa low: 67 m.
        val old = flight().filter { it.first < launchUs }.takeLast(100).map { it.second }
        assertTrue(old.sum() / old.size < pad - 700)
    }

    @Test
    fun `the pad is the two seconds before the holdoff`() {
        // The weather moves the pad 40 Pa/s; the pad is 1.5 s before launch.
        val launch = 10_000_000L
        val baro = (0L..launch step 10_000L).map { it to 101_000.0 + 40.0 * it * 1e-6 }
        val g = assertNotNull(BaroApogee.groundPressure(baro, launch))
        assertEquals(101_000.0 + 40.0 * 8.5, g, 0.5)
    }

    @Test
    fun `a short pad uses its oldest samples`() {
        // The log starts 0.3 s before launch: nothing is 0.5 s old.
        val baro = (2_700_000L..3_200_000L step 10_000L).map { it to if (it < 2_800_000L) 100_000.0 else 96_000.0 }
        val g = assertNotNull(BaroApogee.groundPressure(baro, 3_000_000L))
        assertEquals(100_000.0, g, 0.01)
    }

    @Test
    fun `without a launch the newest hundred samples`() {
        val baro = (0 until 120).map { it * 10_000L to if (it < 20) 90_000.0 else 100_000.0 }
        assertEquals(100_000.0, BaroApogee.groundPressure(baro, null))
        assertNull(BaroApogee.groundPressure(emptyList(), null))
    }

    @Test
    fun `file order does not matter`() {
        assertEquals(
            BaroApogee.groundPressure(flight(), launchUs),
            BaroApogee.groundPressure(flight().reversed(), launchUs),
        )
    }

    // ---- The charges ------------------------------------------------------

    @Test
    fun `charges from the deployment flag and the fired bits`() {
        val ns = listOf(
            nonSensor(12_000_000L),
            nonSensor(12_500_000L, apogeeFlags = 0x80),                      // deployed
            nonSensor(12_700_000L, pyroStatus = 0x08, apogeeFlags = 0x80),   // ch2 fired
            nonSensor(12_800_000L, pyroStatus = 0x08, apogeeFlags = 0x80),
        )
        // ch2's bit rose at the end of its 200 ms pulse.
        assertEquals(listOf(12_500_000L, 12_500_000L), BaroApogee.charges(ns, emptySet()))
        assertEquals(listOf(12_500_000L), BaroApogee.charges(ns, setOf(2)))
    }

    @Test
    fun `a staging channel is not a charge`() {
        val ns = listOf(nonSensor(5_000_000L, pyroStatus = 0x02))   // ch1 fired
        assertEquals(emptyList(), BaroApogee.charges(ns, setOf(1)))
        assertEquals(listOf(4_800_000L), BaroApogee.charges(ns, emptySet()))
    }

    /**
     * The report takes the accelerometer's charge only if it came before the
     * first recovery channel's fire: after it, it is the parachute's jerk.
     */
    @Test
    fun `a motor's own charge counts if it came first`() {
        val main = listOf(nonSensor(40_200_000, pyroStatus = 0x02))   // ch1 fired at 40 s
        assertEquals(listOf(12_000_000L, 40_000_000L), BaroApogee.charges(main, emptySet(), 12_000_000L))
        assertEquals(listOf(40_000_000L), BaroApogee.charges(main, emptySet(), 41_000_000L))
        assertEquals(listOf(41_000_000L), BaroApogee.charges(main, setOf(1), 41_000_000L))
        assertEquals(listOf(12_000_000L), BaroApogee.charges(emptyList(), emptySet(), 12_000_000L))
    }

    // ---- The max ----------------------------------------------------------

    @Test
    fun `the charge pulse is cut out`() {
        val baro = flight(pulseFromUs = 12_540_000L, pulseToUs = 13_600_000L)
        val rawMax = baro.maxOf { BaroApogee.altitude(it.second, pad) }
        assertTrue(rawMax > 1_150)
        val m = assertNotNull(BaroApogee.maxAltitude(baro, pad, listOf(12_500_000L)))
        assertEquals(1_000.0, m, 0.5)
    }

    @Test
    fun `a stray sample is not the apogee`() {
        val m = assertNotNull(BaroApogee.maxAltitude(flight(strayAtUs = 8_000_000L), pad, emptyList()))
        assertEquals(1_000.0, m, 0.5)
    }

    @Test
    fun `fewer than three samples left is the plain maximum`() {
        val baro = listOf(0L to pressure(10.0), 1_000_000L to pressure(500.0), 1_100_000L to pressure(900.0))
        val m = assertNotNull(BaroApogee.maxAltitude(baro, pad, listOf(1_050_000L)))
        assertEquals(900.0, m, 0.01)
    }

    @Test
    fun `a sparse barometer is not smoothed`() {
        // 10 Hz: 0.1 s is one sample, so the running median is the samples.
        assertEquals(5.0, BaroApogee.runningMedianMax(listOf(1.0, 5.0, 2.0, 4.0), listOf(0.0, 0.1, 0.2, 0.3), 0.1))
    }

    @Test
    fun `the running median matches the report's`() {
        // 40 Hz → round(0.1 / 0.025) = 4 → 5 samples, edges padded.
        val y = listOf(0.0, 9.0, 1.0, 2.0, 3.0, 2.0, 1.0, 0.0)
        val t = (0 until 8).map { it * 0.025 }
        // Medians: [0,1,2,2,2,2,1,0] → 2.
        assertEquals(2.0, BaroApogee.runningMedianMax(y, t, 0.1))
    }
}
