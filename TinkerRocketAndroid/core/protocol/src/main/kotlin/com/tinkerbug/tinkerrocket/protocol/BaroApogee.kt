package com.tinkerbug.tinkerrocket.protocol

import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow
import kotlin.math.round

/**
 * The saved flight summary's pad pressure and max altitude, by the flight
 * report's rules (Data_Analysis/flight_report: summary.clean_baro_agl,
 * events.CHARGE_SKIP_S, events.deployment_charges), so the number the app saves at
 * download agrees with the report's Apogee card. Port of iOS `BaroApogee`;
 * keep the two twins.
 *
 * Monarch 2026-12-13 saved 1,233.6 m for a 1,126 m flight, for two reasons:
 *
 * - The pad pressure was the mean of the last 100 samples before the launch
 *   flag. The motor lighting pulls the bay's pressure down tens of
 *   milliseconds before the flight computer calls launch (Monarch: from 90 ms
 *   before the flag, 6.7 kPa at the deepest), so the reference sat 1.3 kPa
 *   low and every altitude read 110 m low.
 * - The max was the plain maximum of every sample, and the deployment
 *   charge's pressure pulse reads as altitude (+214 m on Monarch).
 */
internal object BaroApogee {
    /**
     * The pad: samples from 2.5 s to 0.5 s before the launch flag. The newest
     * 0.5 s is the ignition's; the out computer's live reference
     * (live_maxima_policy.h) uses the same 0.5 s.
     */
    const val PAD_HOLDOFF_US = 500_000L
    const val PAD_SPAN_US = 2_000_000L

    /** events.CHARGE_SKIP_S: the cut around each charge. */
    const val CHARGE_CUT_BEFORE_US = 300_000L
    const val CHARGE_CUT_AFTER_US = 1_250_000L

    /**
     * The firmware sets a pyro channel's fired bit when its 200 ms pulse ends
     * (config::PYRO_FIRE_DURATION_MS), so the charge went off this long before.
     */
    const val PYRO_PULSE_US = 200_000L

    /** summary.BARO_MEDIAN_S: the running median that drops stray samples. */
    const val MEDIAN_WIDTH_S = 0.1

    /**
     * Firmware PyroTriggerMode values for an ascent event (air start, staging):
     * those fires light a motor rather than deploy, and the report leaves them
     * out of the charges (events.ASCENT_MODES).
     */
    val ASCENT_MODES: Set<Int> = setOf(2, 3)

    /**
     * The pad pressure, in Pa. The mean of the samples from 2.5 s to 0.5 s
     * before [launchUs], measured back from the newest sample at least 0.5 s
     * before it, so a log with a hole near launch still finds its pad. With
     * nothing that old, the oldest pre-launch samples; with no launch, the
     * newest samples (a bench recording). Order of [baro] does not matter.
     */
    fun groundPressure(baro: List<Pair<Long, Double>>, launchUs: Long?): Double? {
        if (baro.isEmpty()) return null
        val sorted = baro.sortedBy { it.first }
        var picked: List<Double> = if (launchUs != null) {
            val preLaunch = sorted.filter { it.first < launchUs }
            val settled = preLaunch.filter { it.first + PAD_HOLDOFF_US <= launchUs }
            val newest = settled.lastOrNull()?.first
            if (newest != null) {
                settled.filter { it.first + PAD_SPAN_US >= newest }.map { it.second }
            } else {
                preLaunch.take(10).map { it.second }
            }
        } else {
            sorted.takeLast(100).map { it.second }
        }
        if (picked.isEmpty()) picked = sorted.takeLast(10).map { it.second }
        picked = picked.filter { it.isFinite() && it > 0.0 }
        if (picked.isEmpty()) return null
        return picked.sum() / picked.size
    }

    /**
     * When each pyro channel (1-4) that fired did, in µs on the flight
     * computer's clock: its first fired bit less its pulse.
     */
    fun fires(nonSensor: List<Pair<Long, NonSensorDataSi>>): Map<Int, Long> {
        val sorted = nonSensor.sortedBy { it.first }
        val bits: List<(NonSensorDataSi) -> Boolean> =
            listOf({ it.pyro1Fired }, { it.pyro2Fired }, { it.pyro3Fired }, { it.pyro4Fired })
        val out = LinkedHashMap<Int, Long>()
        bits.forEachIndexed { index, bit ->
            sorted.firstOrNull { bit(it.second) }?.let { out[index + 1] = it.first - PYRO_PULSE_US }
        }
        return out
    }

    /**
     * The recovery charges, in µs on the flight computer's clock: when the
     * flight computer first flagged a deployment, each recovery channel's
     * fire, and the motor's own charge ([MotorEjection]) if it came before
     * those fires. Channels set for an ascent event are left out.
     */
    fun charges(
        nonSensor: List<Pair<Long, NonSensorDataSi>>,
        ascentChannels: Set<Int>,
        motorEjection: Long? = null,
    ): List<Long> {
        val fires = fires(nonSensor).filterKeys { it !in ascentChannels }.values
        val motor = motorEjection?.takeIf { it < (fires.minOrNull() ?: Long.MAX_VALUE) }
        val deployed = nonSensor.filter { it.second.deployedFlag }.minOfOrNull { it.first }
        return (fires + listOfNotNull(motor, deployed)).sorted()
    }

    /** The channels (1-4) the flight's settings put on an ascent event. */
    fun ascentChannels(settings: FlightSettingsData?): Set<Int> {
        if (settings == null) return emptySet()
        val out = HashSet<Int>()
        val n = min(4, min(settings.pyroEnabled.size, settings.pyroTriggerMode.size))
        for (i in 0 until n) {
            if (settings.pyroEnabled[i] && settings.pyroTriggerMode[i] in ASCENT_MODES) out.add(i + 1)
        }
        return out
    }

    /**
     * The max altitude above [groundPressure], in m: every sample within
     * -0.3 s..+1.25 s of a charge cut out, then the highest point of a centred
     * 0.1 s running median. With fewer than three samples left, the plain
     * maximum, as the report falls back to.
     */
    fun maxAltitude(baro: List<Pair<Long, Double>>, groundPressure: Double, charges: List<Long>): Double? {
        val sorted = baro.sortedBy { it.first }
        var rawMax: Double? = null
        val times = ArrayList<Double>(sorted.size)
        val alts = ArrayList<Double>(sorted.size)
        for ((t, p) in sorted) {
            val alt = altitude(p, groundPressure)
            if (!alt.isFinite()) continue
            rawMax = max(rawMax ?: alt, alt)
            if (charges.any { t >= it - CHARGE_CUT_BEFORE_US && t <= it + CHARGE_CUT_AFTER_US }) continue
            times.add(t.toDouble() * 1e-6)
            alts.add(alt)
        }
        if (alts.size < 3) return rawMax
        return runningMedianMax(alts, times, MEDIAN_WIDTH_S)
    }

    /**
     * The highest value of summary.running_median: a centred median over
     * [widthS] worth of samples (an odd count, from the median spacing), the
     * ends padded with their edge values.
     */
    fun runningMedianMax(y: List<Double>, times: List<Double>, widthS: Double): Double? {
        if (y.isEmpty()) return null
        val n = y.size
        if (n < 3) return y.max()
        var dt = 0.002
        if (times.size > 1) {
            val diffs = DoubleArray(times.size - 1) { times[it + 1] - times[it] }
            diffs.sort()
            val m = diffs.size
            dt = if (m % 2 == 1) diffs[m / 2] else (diffs[m / 2 - 1] + diffs[m / 2]) / 2
        }
        // kotlin.math.round, like Python's round(), rounds half to even.
        val k = max(1, round(widthS / max(dt, 1e-4)).toInt()) or 1
        if (k <= 1 || n < k) return y.max()
        val half = k / 2
        var best = Double.NEGATIVE_INFINITY
        val window = DoubleArray(k)
        for (i in 0 until n) {
            // A window's median is no higher than its highest sample, so a
            // window that cannot beat the best so far is not sorted.
            var top = Double.NEGATIVE_INFINITY
            for (j in 0 until k) {
                val v = y[min(max(i - half + j, 0), n - 1)]
                window[j] = v
                top = max(top, v)
            }
            if (top <= best) continue
            window.sort()
            best = max(best, window[half])
        }
        return best
    }

    /**
     * Pressure altitude above [groundPressure] (the international barometric
     * formula, as CsvGenerator's Pressure Altitude column).
     */
    fun altitude(pressure: Double, groundPressure: Double): Double =
        44330.0 * (1.0 - (pressure / groundPressure).pow(1.0 / 5.255))
}
