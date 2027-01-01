package com.tinkerbug.tinkerrocket.session

import java.util.Locale
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * The steering gains of an [Airframe], worked out from its CFD and bench
 * numbers, with the swing check: one set for every motor it flies.
 *
 * The same calculation as the simulator's
 * (tinkerrocket-sim/src/tinkerrocket_sim/control/airframe_gains.py) and iOS's
 * (AirframeGains.swift).  All three are checked against
 * tests_cpp/fixtures/app_behavior/airframe_gains.json.
 *
 * The rules:
 *  - Accel→Fin is [ACCEL_TO_FIN].  It and the tilt hold fall with speed squared
 *    above the speed where the tabs deliver [COMMAND_SHARE] of the sideways
 *    acceleration asked for (settled, no thrust).
 *  - Rate Damping slows a turn at [RATE_PER_S].
 *  - Boost Tilt Hold is [TILT_SHARE] of the airframe's own pull into the airflow.
 *
 * The check flies the gains on the numbers as entered and with them wrong
 * ([SPREAD]), over every speed each motor reaches: one plane, frozen speed, with
 * the servo lag.  If a motor fails, all three gains come down together.
 */
public object AirframeGains {

    private const val RHO = 1.225
    private const val G = 9.81
    private const val ACCEL_TO_FIN = 2.5         // tab deg per m/s²
    private const val COMMAND_SHARE = 0.6
    private const val RATE_PER_S = 9.6
    private const val TILT_SHARE = 0.17

    // rate_tilt_policy.h
    private const val RATE_REF_MPS = 35.0
    private const val RATE_MIN_MPS = 15.0
    private const val RATE_MAX_SCALE = 4.0

    // What the flight computer accepts ([SettingsLimits]).
    private const val FALL_MIN_MPS = 20.0
    private const val FALL_MAX_MPS = 400.0
    private const val GAIN_MAX = 200.0
    private const val MAX_FIN_MAX = 60.0

    // Passing: the tabs could be RESERVE times stronger before a swing grows,
    // and a swing keeps DAMPING_SHARE of the airframe's own damping ratio (or
    // DAMPING_ENOUGH, if that is less).
    private const val RESERVE = 2.0
    private const val RESERVE_CAP = 8.0
    private const val DAMPING_SHARE = 0.75
    private const val DAMPING_ENOUGH = 0.3
    private val REDUCTIONS = listOf(1.0, 0.85, 0.7, 0.5, 0.35, 0.25)

    /**
     * Tab force factor, and how much closer together balance point and centre
     * of pressure are than entered, in body diameters.
     */
    private val SPREAD = listOf(1.0 to 0.0, 1.5 to 0.0, 0.8 to 0.0, 1.5 to 0.5, 0.8 to -0.5)
    private const val STALL_SHARE = 0.8          // of the servo's stall torque, at most, at Max Fin and top speed
    private const val SPEEDS = 13                // per motor, burning and again coasting
    private const val SLOWEST_MPS = 5.0          // with a Min Speed of 0
    private const val SCAN = 240                 // steps of the frequency scan
    private const val LAG_SHARE = 0.75           // of the lag is a first-order lag, the rest a pure delay

    // Barrowman, ogive.
    private const val NOSE_CNA = 2.0
    private const val NOSE_CP = 0.466

    /** Why the numbers cannot be used yet. */
    public enum class Problem(public val text: String) {
        MISSING("Fill in every number above, and the gains show here."),
        NO_MOTOR("Add a motor, and the gains show here."),
        MOTOR_MISSING("Fill in every number of each motor, and the gains show here."),
        MASS_ORDER("A motor's mass at burnout is more than its mass at launch."),
        UNSTABLE("The balance point is behind the centre of pressure. This rocket is not stable."),
        TAB_FORWARD("The tabs push in front of the centre of pressure, so they would steer the wrong way."),
    }

    public const val NONE_PASS: String =
        "No gains pass the check, so there are none to use. The servo is too slow for how fast this rocket swings, " +
            "or the rocket is barely stable."
    public const val REDUCED: String =
        "Lower than usual, because more would make this rocket swing with this servo lag."

    /** What the check takes from the rocket's settings; the delay in seconds, the speeds in m/s. */
    public data class Flight(
        val posGain: Double,
        val velGain: Double,
        val startDelay: Double,
        val startSpeed: Double,
        val minSpeed: Double,
    ) {
        /** The flight computer does not steer at or below Min Speed. */
        internal val slowest: Double get() = max(minSpeed, SLOWEST_MPS)

        public companion object {
            public fun of(settings: RocketProfile): Flight = Flight(
                posGain = settings.pnKpPos.toDouble(),
                velGain = settings.pnKdVel.toDouble(),
                startDelay = settings.rollDelayMs / 1000.0,
                startSpeed = settings.rollMinSpeedMps.toDouble(),
                minSpeed = settings.pnMinSpeed.toDouble(),
            )
        }
    }

    public data class Gains(
        val accelToFin: Double,
        val gainFallSpeed: Double,
        val rateDamp: Double,
        val boostTilt: Double,
    )

    /** The worst of one motor over its speeds and the [SPREAD], and the speeds it is at. */
    public data class MotorCheck(
        val name: String,
        val ok: Boolean,
        val damping: Double,
        val dampingSpeed: Double,
        val reserve: Double,
        val reserveSpeed: Double,
    )

    public sealed interface Result

    public data class NotYet(val problem: Problem) : Result

    /** Not [ok]: no reduction passed, and the gains are the smallest tried, which are not to be used. */
    public data class WorkedOut(
        val gains: Gains,
        /** What the gains by rule were multiplied by. */
        val factor: Double,
        /** Degrees; null without the torque numbers: the user's stays. */
        val maxFin: Double?,
        val motors: List<MotorCheck>,
        /** The least stability of the motors, in body diameters. */
        val calibers: Double,
    ) : Result {
        val ok: Boolean get() = motors.all { it.ok }

        /** Each motor's result as the app shows it. */
        val motorLines: List<String>
            get() = motors.mapIndexed { i, m ->
                "${AirframeMotor(m.name).title(i + 1)}: ${if (m.ok) "passes" else "fails"}. " +
                    String.format(Locale.ROOT, "Damping %.2f, reserve %.1f×.", m.damping, m.reserve)
            }

        /** [settings] with these gains, and with Max Fin when there is one.  Nothing else in them changes. */
        public fun putIn(settings: RocketProfile): RocketProfile = settings.copy(
            pnAccelToFin = gains.accelToFin.toFloat(),
            pnGainFallSpeed = gains.gainFallSpeed.toFloat(),
            pnRateDamp = gains.rateDamp.toFloat(),
            pnBoostTilt = gains.boostTilt.toFloat(),
            pnMaxFinDeg = maxFin?.toFloat() ?: settings.pnMaxFinDeg,
        )
    }

    /** The gains, Max Fin and the check of each motor, or why there are none yet.  Takes some milliseconds. */
    public fun workOut(a: Airframe, flight: Flight): Result {
        problem(a)?.let { return NotYet(it) }
        val calibers = a.motors.minOf {
            (a.tiltStationMm - max(it.balanceLaunchMm, it.balanceBurnoutMm)) / a.bodyDiameterMm
        }
        fun reducedBy(factor: Double): WorkedOut {
            val gains = ruleGains(a, factor)
            return WorkedOut(gains, factor, maxFin(a), a.motors.map { check(a, it, gains, flight) }, calibers)
        }
        return REDUCTIONS.dropLast(1).firstNotNullOfOrNull { factor -> reducedBy(factor).takeIf { it.ok } }
            ?: reducedBy(REDUCTIONS.last())
    }

    private fun problem(a: Airframe): Problem? {
        fun entered(vararg numbers: Double) = numbers.all { it.isFinite() && it > 0.0 }
        val airframe = entered(
            a.cfdSpeed, a.bodyDiameterMm, a.noseLengthMm, a.tabAngleDeg, a.tabForceN, a.tabStationMm,
            a.tiltAngleDeg, a.tiltForceN, a.tiltStationMm, a.servoLagMs,
        )
        if (!airframe) return Problem.MISSING
        if (a.motors.isEmpty()) return Problem.NO_MOTOR
        for (m in a.motors) {
            val motor = entered(
                m.massLaunchG, m.massBurnoutG, m.balanceLaunchMm, m.balanceBurnoutMm,
                m.inertiaLaunch, m.inertiaBurnout, m.thrustN, m.topSpeed,
            )
            if (!motor) return Problem.MOTOR_MISSING
            if (m.massBurnoutG > m.massLaunchG) return Problem.MASS_ORDER
            if (max(m.balanceLaunchMm, m.balanceBurnoutMm) >= a.tiltStationMm) return Problem.UNSTABLE
        }
        return if (a.tabStationMm <= a.tiltStationMm) Problem.TAB_FORWARD else null
    }

    // ── The rules ────────────────────────────────────────────────────────

    /** The gains by rule, times [factor]: from the motor whose burnt-out rocket answers the tabs most. */
    private fun ruleGains(a: Airframe, factor: Double): Gains {
        var side = 0.0
        var turn = 0.0
        var lean = 0.0
        for (m in a.motors) {
            val p = Plant(a, m, burnt = 1.0, v = RATE_REF_MPS, thrust = 0.0, tab = 1.0, closer = 0.0)
            side = max(side, p.b * p.h / p.k - p.e)
            turn = max(turn, p.h)
            lean = max(lean, p.h / p.k)
        }
        var accel = ACCEL_TO_FIN
        var fall = RATE_REF_MPS * sqrt(COMMAND_SHARE / (ACCEL_TO_FIN * side))
        if (fall < FALL_MIN_MPS) {
            accel = ACCEL_TO_FIN * (fall / FALL_MIN_MPS).pow(2)
            fall = FALL_MIN_MPS
        }
        return Gains(
            accelToFin = max(0.1, tenths(accel * factor)),
            gainFallSpeed = min(FALL_MAX_MPS, whole(fall)),
            rateDamp = min(GAIN_MAX, nice(factor * RATE_PER_S / turn)),
            boostTilt = min(GAIN_MAX, nice(factor * TILT_SHARE / lean)),
        )
    }

    private fun whole(x: Double) = floor(x + 0.5)
    private fun tenths(x: Double) = floor(x * 10.0 + 0.5) / 10.0
    private fun nice(x: Double) = if (x >= 10.0) whole(x) else tenths(x)

    /**
     * The tab angle that takes [STALL_SHARE] of the servo's torque at the
     * highest speed; null without the torque numbers.  The hinge torque grows
     * with about the square of the angle.
     */
    private fun maxFin(a: Airframe): Double? {
        if (!(a.hingeAngleDeg > 0.0 && a.hingeTorqueKgcm > 0.0 && a.servoStallKgcm > 0.0)) return null
        val torque = a.hingeTorqueKgcm * (a.motors.maxOf { it.topSpeed } / a.cfdSpeed).pow(2)
        val angle = a.hingeAngleDeg * min(1.0, sqrt(STALL_SHARE * a.servoStallKgcm / torque))
        return min(MAX_FIN_MAX, max(1.0, floor(angle + 1e-9)))
    }

    // ── The check ────────────────────────────────────────────────────────

    private fun check(a: Airframe, m: AirframeMotor, gains: Gains, flight: Flight): MotorCheck {
        var worst = MotorCheck(
            m.name, ok = true, damping = 1.0, dampingSpeed = m.topSpeed, reserve = RESERVE_CAP, reserveSpeed = m.topSpeed,
        )
        val top = m.topSpeed
        // Where the steering may begin: above Min Speed, at its set speed, or at the one reached by its set delay.
        val reached = (m.thrustN / (m.massLaunchG / 1e3) - G) * flight.startDelay
        val start = min(top, maxOf(flight.slowest, flight.startSpeed, reached))
        fun speeds(from: Double, to: Double) = List(SPEEDS) { from * (to / from).pow(it / (SPEEDS - 1.0)) }
        val points = speeds(start, top).map { it to true } + speeds(top, min(top, flight.slowest)).map { it to false }
        for ((tab, closer) in SPREAD) {
            for ((v, burning) in points) {
                val burnt = if (!burning || top <= start) 1.0 else (v - start) / (top - start)
                val p = Plant(a, m, burnt, v, if (burning) m.thrustN else 0.0, tab, closer)
                val (damping, own, reserve) = point(p, gains, flight, v, burning, a.servoLagMs / 1e3)
                if (damping < worst.damping) worst = worst.copy(damping = damping, dampingSpeed = v)
                if (reserve < worst.reserve) worst = worst.copy(reserve = reserve, reserveSpeed = v)
                // `>=`, and not the opposite comparison: a NaN does not pass.
                val passes = damping >= min(DAMPING_SHARE * own, DAMPING_ENOUGH) && reserve >= RESERVE
                if (!passes) worst = worst.copy(ok = false)
            }
        }
        return worst
    }

    /**
     * The one-plane motion: sideways speed u and lean th for a tab pair's angle
     * δ in degrees, u' = -a u + b th - e δ,  th'' = c u - k th - d th' + h δ.
     * [burnt]: the share of the propellant that is gone.
     */
    private class Plant(
        airframe: Airframe, motor: AirframeMotor, burnt: Double, v: Double, thrust: Double, tab: Double, closer: Double,
    ) {
        val a: Double
        val b: Double
        val c: Double
        val d: Double
        val e: Double
        val h: Double
        val k: Double

        init {
            fun mix(launch: Double, burnout: Double) = launch + burnt * (burnout - launch)
            val mass = mix(motor.massLaunchG, motor.massBurnoutG) / 1e3
            val x = mix(motor.balanceLaunchMm, motor.balanceBurnoutMm) / 1e3
            val inertia = mix(motor.inertiaLaunch, motor.inertiaBurnout)
            val area = PI / 4.0 * (airframe.bodyDiameterMm / 1e3).pow(2)
            val qCfd = 0.5 * RHO * airframe.cfdSpeed.pow(2)
            val qs = 0.5 * RHO * v * v * area
            val cna = airframe.tiltForceN / (qCfd * area * Math.toRadians(airframe.tiltAngleDeg))
            val cp = airframe.tiltStationMm / 1e3
            val nose = NOSE_CP * airframe.noseLengthMm / 1e3
            val fins = if (cna > NOSE_CNA) (cna * cp - NOSE_CNA * nose) / (cna - NOSE_CNA) else cp
            val damp = NOSE_CNA * (nose - x).pow(2) + max(0.0, cna - NOSE_CNA) * (fins - x).pow(2)
            val arm = cp - x - closer * airframe.bodyDiameterMm / 1e3
            val pair = 2.0 * tab * airframe.tabForceN / airframe.tabAngleDeg * (v / airframe.cfdSpeed).pow(2)
            val normal = cna * qs
            a = normal / (v * mass)
            b = (normal + thrust) / mass
            c = normal * arm / (v * inertia)
            d = damp * qs / (v * inertia)
            e = pair / mass
            h = pair * (airframe.tabStationMm / 1e3 - x) / inertia
            k = normal * arm / inertia
        }
    }

    /** Damping ratio of the least damped swing, the airframe's own, and the reserve. */
    private data class Point(val damping: Double, val own: Double, val reserve: Double)

    private fun point(p: Plant, gains: Gains, flight: Flight, v: Double, burning: Boolean, lagS: Double): Point {
        if (p.k <= 0.0) return Point(damping = -1.0, own = 1.0, reserve = 0.0)
        val fall = min(1.0, (gains.gainFallSpeed / v).pow(2))
        val command = gains.accelToFin * fall
        val rate = gains.rateDamp * min(RATE_MAX_SCALE, (RATE_REF_MPS / max(v, RATE_MIN_MPS)).pow(2))
        val tilt = if (burning) gains.boostTilt * fall else 0.0

        // With tabs g times as strong, the motion's roots solve open + g fed = 0.
        val tau = LAG_SHARE * lagS
        val delay = (1.0 - LAG_SHARE) * lagS
        val body = doubleArrayOf(1.0, p.a + p.d, p.a * p.d + p.k, p.a * p.k - p.b * p.c)
        val den = doubleArrayOf(1.0, 12.0 / delay, 60.0 / delay.pow(2), 120.0 / delay.pow(3))     // Padé, third order
        val num = doubleArrayOf(-den[0], den[1], -den[2], den[3])
        val open = body * doubleArrayOf(1.0, 0.0) * doubleArrayOf(tau, 1.0) * den
        val speed = doubleArrayOf(-p.e, -p.e * p.d, p.b * p.h - p.e * p.k)
        val lean = doubleArrayOf(p.h, p.a * p.h - p.c * p.e)
        val fed = (doubleArrayOf(command * flight.velGain, command * flight.posGain) * speed +
            doubleArrayOf(rate, tilt, 0.0) * lean) * num

        val w0 = sqrt(p.k)
        val roots = roots(open + fed, w0)
        if (!roots.all { it.abs.isFinite() }) return Point(damping = Double.NaN, own = 1.0, reserve = 0.0)
        val damping = roots.filter { it.im > 0.1 * w0 && it.abs > 0.5 * w0 }.minOfOrNull { it.damping } ?: 1.0
        // The imaginary part of a real root is its rounding.
        val own = roots(body, w0).filter { it.im > 1e-9 * w0 }.maxByOrNull { it.im }?.damping ?: 1.0
        return Point(damping, own, reserve = if (damping > 0.0) reserve(open, fed, w0) else 0.0)
    }

    /** The frequencies that [reserve] looks at, in units of the airframe's own swing. */
    private val scanned = DoubleArray(SCAN + 1) { 0.5 * (30.0 / 0.5).pow(it.toDouble() / SCAN) }

    /**
     * The smallest tab strength above 1 that puts a swing on the imaginary
     * axis, at most [RESERVE_CAP].  From half the airframe's own swing
     * frequency [w0] up: below that is the slow drift off the launch axis, not
     * a swing.
     */
    private fun reserve(open: DoubleArray, fed: DoubleArray, w0: Double): Double {
        // -open/fed is the strength that puts a root at iw, where it is a real number.
        fun strength(w: Double): Complex {
            val p = onAxis(open, w)
            val q = onAxis(fed, w)
            return Complex(-(p.re * q.re + p.im * q.im), p.re * q.im - p.im * q.re) *
                (1.0 / max(q.re * q.re + q.im * q.im, 1e-300))
        }
        var best = RESERVE_CAP
        var before = strength(w0 * scanned[0]).im > 0.0
        for (i in 1..SCAN) {
            val now = strength(w0 * scanned[i]).im > 0.0
            if (now != before) {
                var lo = w0 * scanned[i - 1]
                var hi = w0 * scanned[i]
                repeat(30) {
                    val mid = 0.5 * (lo + hi)
                    if ((strength(mid).im > 0.0) == before) lo = mid else hi = mid
                }
                val g = strength(0.5 * (lo + hi)).re
                if (g > 1.0 && g < best) best = g
            }
            before = now
        }
        return best
    }

    // ── Polynomials with real coefficients, the highest power first ──────

    private operator fun DoubleArray.times(o: DoubleArray): DoubleArray {
        val out = DoubleArray(size + o.size - 1)
        for (i in indices) for (j in o.indices) out[i + j] += this[i] * o[j]
        return out
    }

    private operator fun DoubleArray.plus(o: DoubleArray): DoubleArray {
        val n = max(size, o.size)
        return DoubleArray(n) { (getOrNull(it - n + size) ?: 0.0) + (o.getOrNull(it - n + o.size) ?: 0.0) }
    }

    /** The value of [c] at the imaginary number i[w]. */
    private fun onAxis(c: DoubleArray, w: Double): Complex {
        var re = 0.0
        var im = 0.0
        for (k in c) {
            val next = k - im * w
            im = re * w
            re = next
        }
        return Complex(re, im)
    }

    internal data class Complex(val re: Double, val im: Double) {
        val abs: Double get() = sqrt(re * re + im * im)

        /** The damping ratio of a swing with this root. */
        val damping: Double get() = -re / abs

        operator fun plus(o: Complex) = Complex(re + o.re, im + o.im)
        operator fun plus(o: Double) = Complex(re + o, im)
        operator fun minus(o: Complex) = Complex(re - o.re, im - o.im)
        operator fun times(o: Complex) = Complex(re * o.re - im * o.im, re * o.im + im * o.re)
        operator fun times(o: Double) = Complex(re * o, im * o)
        operator fun div(o: Complex) = Complex(re * o.re + im * o.im, im * o.re - re * o.im) * (1.0 / (o.re * o.re + o.im * o.im))
    }

    /**
     * The roots of [c], by Aberth's iteration.  Worked out in units of [unit],
     * a size the roots are near, so that the coefficients are not powers of
     * ten apart.
     */
    internal fun roots(c: DoubleArray, unit: Double): List<Complex> {
        val n = c.size - 1
        val scaled = DoubleArray(n + 1) { c[it] / c[0] / unit.pow(it) }
        val zero = Complex(0.0, 0.0)
        val one = Complex(1.0, 0.0)
        val z = Array(n) { i -> (2.0 * PI * i / n + 0.4).let { Complex(cos(it), sin(it)) } }
        for (round in 1..100) {
            var moved = false
            for (i in 0 until n) {
                var value = one
                var slope = zero
                for (k in 1..n) {
                    slope = slope * z[i] + value
                    value = value * z[i] + scaled[k]
                }
                val newton = value / slope
                var others = zero
                for (j in 0 until n) if (j != i) others += one / (z[i] - z[j])
                val step = newton / (one - newton * others)
                z[i] -= step
                if (step.abs > 1e-10 * z[i].abs) moved = true
            }
            if (!moved) break
        }
        return z.map { it * unit }
    }
}
