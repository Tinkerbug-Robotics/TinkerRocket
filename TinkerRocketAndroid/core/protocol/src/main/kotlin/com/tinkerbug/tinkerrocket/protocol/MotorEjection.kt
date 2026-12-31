package com.tinkerbug.tinkerrocket.protocol

import kotlin.math.max
import kotlin.math.min

/**
 * A motor's own ejection charge, found in the accelerometer: no flight
 * computer fires it, so nothing in the log flags it. By the flight report's
 * rule (Data_Analysis/flight_report/events.py: _burnout, _ascent_clear,
 * _charge), so that the apps and the report cut the same pressure pulse out of
 * the altitude ([BaroApogee]). Port of iOS `MotorEjection`; keep the two twins.
 *
 * One thing differs. Where the log lost the launch flag's first records, the
 * report takes the launch from the flight computer's own count; here it is the
 * first flag. Both only say where to look for the thrust.
 */
internal object MotorEjection {
    /** One IMU sample, in g. */
    class Sample(
        val t: Long,
        /** Toward the nose, by the low-g part. */
        val along: Double,
        /** The whole acceleration, by the part that didn't saturate. */
        val total: Double,
    )

    /**
     * _IGNITION_G, looked for from _LAUNCH_SEARCH_BEFORE_S before the launch
     * flag to _LAUNCH_SEARCH_AFTER_S after it.
     */
    const val IGNITION_G = 2.0
    const val SEARCH_BEFORE_US = 3_000_000L
    const val SEARCH_AFTER_US = 1_000_000L

    /**
     * _COAST_HOLD_S: the thrust has ended once the air holds the rocket back
     * for this long.
     */
    const val COAST_HOLD_US = 50_000L

    /**
     * _EJECT_MIN_G and _EJECT_MIN_RATIO: a charge is over both, the second
     * against the median of the coast before it.
     */
    const val MIN_G = 4.0
    const val MIN_RATIO = 8.0

    /** _EJECT_PEAK_S: a charge is dated at the largest sample this soon after. */
    const val PEAK_US = 50_000L

    /** _EJECT_AFTER_BURNOUT_S and _EJECT_BEFORE_LANDING_S. */
    const val AFTER_BURNOUT_US = 200_000L
    const val BEFORE_LANDING_US = 1_000_000L

    /**
     * _ASCENT_LIGHT_S, _ASCENT_LIT_G, _ASCENT_LIT_HOLD_S, _ASCENT_SETTLE_S:
     * how a motor lit by a staging or air-start fire shows, and how long the
     * jolt of one that lit nothing lasts.
     */
    const val LIGHT_US = 2_000_000L
    const val LIT_G = 0.5
    const val LIT_HOLD_US = 100_000L
    const val SETTLE_US = 500_000L

    /** _GAP_S: records further apart than this have a hole between them. */
    const val GAP_US = 10_000L

    /**
     * When the first charge after the burn went off, in µs on the flight
     * computer's clock; null when the log shows none. [imu] is sorted by time.
     * [ascentFires]: when each staging or air-start channel fired.
     */
    fun charge(imu: List<Sample>, launchUs: Long?, landedUs: Long?, ascentFires: List<Long> = emptyList()): Long? {
        val search = if (launchUs == null) {
            Long.MIN_VALUE..Long.MAX_VALUE
        } else {
            (launchUs - SEARCH_BEFORE_US)..(launchUs + SEARCH_AFTER_US)
        }
        val thrust = imu.indexOfFirst { it.total > IGNITION_G && it.t in search }
        if (thrust < 0) return null
        val burnout = firstHeld(imu, thrust + 1, COAST_HOLD_US) { it < 0 } ?: return null
        var coast = imu[burnout].t
        for (fired in ascentFires) coast = max(coast, ascentClear(imu, fired) ?: return null)
        val end = if (landedUs != null) landedUs - BEFORE_LANDING_US else imu.last().t
        val window = imu.filter { it.t > coast + AFTER_BURNOUT_US && it.t < end }
        val g = DoubleArray(window.size) { window[it].total }
        val first = (1 until g.size).firstOrNull { g[it] >= MIN_G && isMedian(g, it, atMost = g[it] / MIN_RATIO) }
            ?: return null
        var peak = first
        for (i in first until g.size) {
            if (window[i].t > window[first].t + PEAK_US) break
            if (g[i] > g[peak]) peak = i
        }
        return window[peak].t
    }

    /**
     * When the jolts of a staging or air-start fire are over: once the motor it
     * lit burned out. Null when the log doesn't hold that.
     */
    private fun ascentClear(imu: List<Sample>, fired: Long): Long? {
        val from = imu.indexOfFirst { it.t > fired }
        val lit = if (from < 0) null else firstHeld(imu, from, LIT_HOLD_US, until = fired + LIGHT_US) { it > LIT_G }
        if (lit == null) return fired + SETTLE_US
        val out = firstHeld(imu, lit + 1, COAST_HOLD_US) { it < 0 } ?: return null
        return imu[out].t.takeIf { it - imu[out - 1].t <= GAP_US }
    }

    /**
     * The first sample from [from] (and no later than [until]) whose
     * acceleration toward the nose starts to pass the test and does for [hold].
     */
    private inline fun firstHeld(
        imu: List<Sample>,
        from: Int,
        hold: Long,
        until: Long = Long.MAX_VALUE,
        passes: (Double) -> Boolean,
    ): Int? {
        var start = -1
        for (i in from until imu.size) {
            if (start >= 0 && imu[i].t - imu[start].t > hold) return start
            if (!passes(imu[i].along)) {
                start = -1
            } else if (start < 0) {
                if (imu[i].t > until) return null
                start = i
            }
        }
        return start.takeIf { it >= 0 }
    }

    /**
     * Whether the median of the first [count] values is no more than [atMost],
     * without sorting them: there can be hundreds of thousands.
     */
    private fun isMedian(values: DoubleArray, count: Int, atMost: Double): Boolean {
        var under = 0
        var highestUnder = Double.NEGATIVE_INFINITY
        var lowestOver = Double.POSITIVE_INFINITY
        for (i in 0 until count) {
            val v = values[i]
            if (v <= atMost) {
                under++
                highestUnder = max(highestUnder, v)
            } else {
                lowestOver = min(lowestOver, v)
            }
        }
        return if (2 * under == count) (highestUnder + lowestOver) / 2 <= atMost else 2 * under > count
    }
}
