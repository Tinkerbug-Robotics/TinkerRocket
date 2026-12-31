package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/** Where a flight ended, by its log. */
public data class FlightLanding(
    val lat: Double,
    val lon: Double,
    /**
     * The flight computer saw it land. If not, this is the last position in
     * the log, and the rocket may be elsewhere.
     */
    val landed: Boolean,
) {
    internal fun toJsonObject(): JsonObject = jsonObj(
        "lat" to JsonPrimitive(lat),
        "lon" to JsonPrimitive(lon),
        "landed" to JsonPrimitive(landed),
    )
}

/** A pyro channel that fired. */
public data class FlightPyroEvent(
    val ch: Int,
    /** Seconds after launch. */
    val firedTimeS: Double?,
    /** Height above the pad. */
    val firedAltAglM: Double?,
) {
    internal fun toJsonObject(): JsonObject = jsonObj(
        "ch" to JsonPrimitive(ch),
        "fired_time_s" to firedTimeS?.let(::JsonPrimitive),
        "fired_alt_agl_m" to firedAltAglM?.let(::JsonPrimitive),
    )
}

/**
 * The numbers of a saved flight besides its altitude and speed (#2157,
 * T08-S8), by the flight report's rules (Data_Analysis/flight_report), so that
 * the phone and the report agree. Port of iOS `FlightNumbers`; keep the two
 * twins. The shared cases are tests_cpp/fixtures/app_behavior/flight_numbers.json.
 *
 * One thing differs: here every time counts from the flight computer's launch
 * flag, as burnout_time_s and apogee_time_s always have. The report counts
 * from the first motion, 0.05 to 0.2 s earlier.
 *
 * What the log can't support is null, never 0.
 */
internal object FlightNumbers {

    // MARK: Max acceleration

    /**
     * imu.THRUST_HOLD_S, twice: a level counts as the motor's only if the
     * rocket held it for 10 ms. A shock is over in less.
     */
    const val THRUST_MEDIAN_S = 0.020

    /** The motor pushes before the flight computer calls launch. */
    const val BEFORE_LAUNCH_US = 1_000_000L

    /**
     * The highest acceleration along the rocket that it held under thrust, in
     * m/s². [along]: the time and body X of each IMU sample, sorted by time.
     * Without a burnout, up to the apogee or the first charge.
     */
    fun maxThrustAccel(
        along: List<Pair<Long, Double>>,
        launchUs: Long,
        burnoutUs: Long?,
        apogeeUs: Long?,
        charges: List<Long>,
    ): Double? {
        val end = burnoutUs?.takeIf { it > launchUs }
            ?: (listOfNotNull(apogeeUs) + charges.map { it - BaroApogee.CHARGE_CUT_BEFORE_US })
                .filter { it > launchUs }.minOrNull()
            ?: return null
        val burn = along.filter { it.first in (launchUs - BEFORE_LAUNCH_US)..end && it.second.isFinite() }
        if (burn.size < 3) return null
        return BaroApogee.runningMedianMax(burn.map { it.second }, burn.map { it.first * 1e-6 }, THRUST_MEDIAN_S)
            // Never pushed forward: the board does not sit as its settings say.
            ?.takeIf { it > 0 }
    }

    /**
     * What a log's status record says about reading its IMU along the rocket.
     * The CSV's columns stay in the board's frame, without the bias.
     */
    class ThrustAxis(status: OutStatusQueryData?) {
        /**
         * The firmware takes the high-g part once the low-g one is within
         * 0.5 g of its full scale on any axis of the chip (#1191).
         */
        private val nearRail: Int
        private val bias: List<Double> = status?.hgBiasMps2 ?: listOf(0.0, 0.0, 0.0)
        /** The board to rocket rotation's first row. */
        private val toNose: DoubleArray

        init {
            val fullScale = status?.ism6LowGFsG?.toDouble()?.takeIf { it > 0 } ?: 16.0
            nearRail = ((fullScale - 0.5) / fullScale * 32_768).toInt()
            val q = status?.b2rQuat ?: listOf(1.0, 0.0, 0.0, 0.0)
            val n = sqrt(q.sumOf { it * it })
            toNose = if (n > 1e-9) {
                val (w, x, y, z) = q.map { it / n }
                doubleArrayOf(1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y))
            } else {
                doubleArrayOf(1.0, 0.0, 0.0)
            }
        }

        /** The low-g part is too close to its full scale to go by. */
        fun isNearRail(raw: Ism6hg256Data): Boolean =
            abs(raw.accLowX) > nearRail || abs(raw.accLowY) > nearRail || abs(raw.accLowZ) > nearRail

        /** The acceleration toward the nose, m/s². */
        fun accel(si: Ism6Hg256DataSi, highG: Boolean): Double = if (highG) {
            (si.highGAccX - bias[0]) * toNose[0] + (si.highGAccY - bias[1]) * toNose[1] +
                (si.highGAccZ - bias[2]) * toNose[2]
        } else {
            si.lowGAccX * toNose[0] + si.lowGAccY * toNose[1] + si.lowGAccZ * toNose[2]
        }

        /**
         * What [MotorEjection] reads. [highG]: the low-g part came near its
         * rail somewhere in the log, so the high-g one gives the total.
         */
        fun shock(si: Ism6Hg256DataSi, highG: Boolean): MotorEjection.Sample {
            val x = if (highG) si.highGAccX - bias[0] else si.lowGAccX
            val y = if (highG) si.highGAccY - bias[1] else si.lowGAccY
            val z = if (highG) si.highGAccZ - bias[2] else si.lowGAccZ
            return MotorEjection.Sample(si.timeUs, accel(si, highG = false) / 9.80665, sqrt(x * x + y * y + z * z) / 9.80665)
        }
    }

    // MARK: Descent

    /** events._MIN_FLIGHT_ALT_M: under this it was no flight. */
    const val MIN_FLIGHT_ALT_M = 20.0

    /**
     * deployment.MAIN_TRANSITION_RATIO: the second half of the descent has to
     * be this much slower than the first to be a main under which it came down
     * after a drogue.
     */
    const val MAIN_TRANSITION_RATIO = 0.6

    /** In m/s. [drogue] is null with one parachute, or one that opened at once. */
    data class Descent(val drogue: Double?, val main: Double?)

    /**
     * How fast it came down: under the drogue and under the main, or with one
     * parachute the whole way in `main`. [baro]: time and pressure.
     */
    fun descentRates(
        baro: List<Pair<Long, Double>>,
        groundPressure: Double,
        launchUs: Long,
        landedUs: Long,
        charges: List<Long>,
        gnss: List<GnssDataSi> = emptyList(),
    ): Descent {
        val none = Descent(null, null)
        val heights = baro.map { it.first to BaroApogee.altitude(it.second, groundPressure) }
            .filter { it.second.isFinite() }.sortedBy { it.first }
        val peak = baroPeakUs(heights, launchUs, charges) ?: return none
        val apogee = climbEndUs(gnss)?.takeIf { abs(it - peak) <= APOGEE_AGREE_US } ?: peak
        if (landedUs - apogee <= 4_000_000) return none
        // The first second is the ejection, the last half second the touchdown.
        val from = apogee + 1_000_000
        val to = landedUs - 500_000
        val middle = apogee + (landedUs - apogee) / 2
        val early = slope(heights, from, middle)
        val late = slope(heights, middle, to)
        if (early != null && late != null && early < 0 && late < 0 && abs(late) < abs(early) * MAIN_TRANSITION_RATIO) {
            return Descent(-early, -late)
        }
        val overall = slope(heights, from, to)?.takeIf { it < 0 } ?: return none
        return Descent(null, -overall)
    }

    /**
     * events._APOGEE_AGREE_S: the GNSS times the apogee if it is this close to
     * the barometer's highest point, which can be the edge of a charge's cut.
     */
    const val APOGEE_AGREE_US = 1_550_000L

    /**
     * events.gnss_vertical_zero: when the GNSS's climb rate, by a median of 5,
     * first crossed zero after the rocket had climbed at more than 10 m/s.
     */
    private fun climbEndUs(gnss: List<GnssDataSi>): Long? {
        if (gnss.size < 6) return null
        val climb = gnss.indices.map { i ->
            val near = gnss.subList(max(i - 2, 0), min(i + 3, gnss.size)).map { it.velU }.sorted()
            near[near.size / 2]
        }
        val up = climb.indexOfFirst { it > 10 }
        if (up < 0) return null
        val i = (up + 1 until climb.size).firstOrNull { climb[it - 1] >= 0 && climb[it] < 0 } ?: return null
        val (before, after) = gnss[i - 1].timeUs to gnss[i].timeUs
        return (before + climb[i - 1] / (climb[i - 1] - climb[i]) * (after - before)).toLong()
    }

    /**
     * events._baro_peak: the time of the highest point after launch, the
     * charges' pulses cut out and a median of 25 samples over the rest.
     */
    private fun baroPeakUs(heights: List<Pair<Long, Double>>, launchUs: Long, charges: List<Long>): Long? {
        val clean = heights.filter { s -> charges.none { isInPulse(s.first, it) } }
        if (clean.size < 25) return null
        val half = 12
        var best = Double.NEGATIVE_INFINITY
        var at: Long? = null
        val window = DoubleArray(2 * half + 1)
        for (i in clean.indices) {
            if (clean[i].first <= launchUs) continue
            var top = Double.NEGATIVE_INFINITY
            for (j in window.indices) {
                window[j] = clean[min(max(i - half + j, 0), clean.size - 1)].second
                top = max(top, window[j])
            }
            // A median is no higher than its highest sample.
            if (top <= best) continue
            window.sort()
            if (window[half] > best) {
                best = window[half]
                at = clean[i].first
            }
        }
        return at.takeIf { best >= MIN_FLIGHT_ALT_M }
    }

    private fun isInPulse(t: Long, charge: Long): Boolean =
        t in (charge - BaroApogee.CHARGE_CUT_BEFORE_US)..(charge + BaroApogee.CHARGE_CUT_AFTER_US)

    /** The least-squares slope from [lo] to [hi], in m/s. */
    private fun slope(heights: List<Pair<Long, Double>>, lo: Long, hi: Long): Double? {
        val part = heights.filter { it.first in lo..hi }
        if (part.size < 10) return null
        val meanT = part.sumOf { (it.first - lo) * 1e-6 } / part.size
        val meanH = part.sumOf { it.second } / part.size
        var tt = 0.0
        var th = 0.0
        for ((us, h) in part) {
            val t = (us - lo) * 1e-6 - meanT
            tt += t * t
            th += t * (h - meanH)
        }
        return if (tt > 0) th / tt else null
    }

    // MARK: Landing

    /** The last position in the log. */
    fun landing(gnss: List<GnssDataSi>, landed: Boolean): FlightLanding? =
        gnss.lastOrNull {
            it.fixMode >= 2 && it.lat.isFinite() && it.lon.isFinite() &&
                abs(it.lat) <= 90 && abs(it.lon) <= 180 && (it.lat != 0.0 || it.lon != 0.0)
        }?.let { FlightLanding(it.lat, it.lon, landed) }

    // MARK: Pyro channels

    /**
     * Each channel that fired after launch, and how high: the median of the
     * barometer's last 0.1 s before the charge, whose pressure it reads as
     * height. Inside the pulse of an earlier charge, the last reading before
     * that one, up to 3 s back.
     */
    fun pyroEvents(
        nonSensor: List<Pair<Long, NonSensorDataSi>>,
        baro: List<Pair<Long, Double>>,
        groundPressure: Double?,
        launchUs: Long,
        charges: List<Long>,
    ): List<FlightPyroEvent> {
        val bits = listOf<(NonSensorDataSi) -> Boolean>(
            { it.pyro1Fired }, { it.pyro2Fired }, { it.pyro3Fired }, { it.pyro4Fired },
        )
        return bits.mapIndexedNotNull { index, bit ->
            val done = nonSensor.firstOrNull { bit(it.second) }?.first?.takeIf { it > launchUs }
                ?: return@mapIndexedNotNull null
            val fired = done - BaroApogee.PYRO_PULSE_US
            FlightPyroEvent(
                ch = index + 1,
                firedTimeS = (fired - launchUs) / 1_000_000.0,
                firedAltAglM = groundPressure?.let { heightBefore(fired, baro, it, charges) },
            )
        }
    }

    private fun heightBefore(
        fired: Long,
        baro: List<Pair<Long, Double>>,
        groundPressure: Double,
        charges: List<Long>,
    ): Double? {
        // What the flight computer flagged at the same moment is this charge.
        val earlier = charges.filter { it < fired - BaroApogee.CHARGE_CUT_BEFORE_US }
        val clean = baro.filter { (t, _) ->
            t < fired && t >= fired - 3_000_000 && earlier.none { isInPulse(t, it) }
        }
        val last = clean.maxOfOrNull { it.first } ?: return null
        val from = min(last, fired - 100_000)
        val heights = clean.filter { it.first >= from }
            .map { BaroApogee.altitude(it.second, groundPressure) }.filter { it.isFinite() }.sorted()
        if (heights.isEmpty()) return null
        val middle = heights.size / 2
        return if (heights.size % 2 == 1) heights[middle] else (heights[middle - 1] + heights[middle]) / 2
    }
}
