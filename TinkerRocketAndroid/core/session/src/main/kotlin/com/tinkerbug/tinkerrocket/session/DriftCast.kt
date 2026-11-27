package com.tinkerbug.tinkerrocket.session

import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.expm1
import kotlin.math.hypot
import kotlin.math.ln
import kotlin.math.ln1p
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt
import java.util.Locale

/**
 * Drift-cast descent engine — port of iOS DriftCastEngine.swift (which
 * itself ports the Python driftcast tool).  Pure math: the wind FETCH
 * (Open-Meteo) lives behind a seam in the predictor so everything here is
 * JVM-testable.  Formulas verbatim from Swift; the algorithm is validated
 * in depth by the Python harness against the 2026-05-17 flights.
 */

public data class WindLayer(
    val altFt: Double,        // altitude AGL (feet)
    val speedKts: Double,     // wind speed (knots)
    val directionDeg: Double, // wind FROM direction (degrees, 0=N)
)

public data class WindProfile(
    val layers: List<WindLayer>,
    val groundElevFt: Double,
    val fetchTime: String,
    val lat: Double,
    val lon: Double,
) {
    /** Interpolate wind speed (kts) + direction (deg) at an AGL altitude. */
    public fun interpolate(altAglFt: Double): Pair<Double, Double> {
        if (layers.isEmpty()) return 0.0 to 0.0
        if (altAglFt <= layers.first().altFt) {
            return layers.first().speedKts to layers.first().directionDeg
        }
        if (altAglFt >= layers.last().altFt) {
            return layers.last().speedKts to layers.last().directionDeg
        }
        for (i in 0 until layers.size - 1) {
            val lo = layers[i]
            val hi = layers[i + 1]
            if (lo.altFt <= altAglFt && altAglFt <= hi.altFt) {
                val t = if (hi.altFt == lo.altFt) 0.0 else (altAglFt - lo.altFt) / (hi.altFt - lo.altFt)
                val speed = lo.speedKts + t * (hi.speedKts - lo.speedKts)
                return speed to DriftCast.interpAngle(lo.directionDeg, hi.directionDeg, t)
            }
        }
        return layers.last().speedKts to layers.last().directionDeg
    }
}

public data class TrackPoint(
    val lat: Double,
    val lon: Double,
    val altAglFt: Double,
    val timeS: Double,
)

public object DriftCast {

    private const val EARTH_RADIUS_M = 6_371_000.0

    // ── Geo / units ──────────────────────────────────────────────────────

    /** Project a point along a great-circle arc (Vincenty direct on sphere). */
    public fun forwardProject(lat: Double, lon: Double, bearingDeg: Double, distanceM: Double): Pair<Double, Double> {
        val rlat = Math.toRadians(lat)
        val rlon = Math.toRadians(lon)
        val rbrng = Math.toRadians(bearingDeg)
        val dOverR = distanceM / EARTH_RADIUS_M

        val lat2 = asin(sin(rlat) * cos(dOverR) + cos(rlat) * sin(dOverR) * cos(rbrng))
        val lon2 = rlon + atan2(
            sin(rbrng) * sin(dOverR) * cos(rlat),
            cos(dOverR) - sin(rlat) * sin(lat2),
        )
        return Math.toDegrees(lat2) to Math.toDegrees(lon2)
    }

    /** Haversine distance in meters (iOS LocationManager.haversineDistance). */
    public fun haversineM(lat1: Double, lon1: Double, lat2: Double, lon2: Double): Double {
        val dLat = Math.toRadians(lat2 - lat1)
        val dLon = Math.toRadians(lon2 - lon1)
        val a = min(
            1.0,
            sin(dLat / 2) * sin(dLat / 2) +
                cos(Math.toRadians(lat1)) * cos(Math.toRadians(lat2)) *
                sin(dLon / 2) * sin(dLon / 2),
        )
        return EARTH_RADIUS_M * 2 * atan2(sqrt(a), sqrt(1 - a))
    }

    /** Initial bearing in degrees (0=N, 90=E) from point 1 to point 2. */
    public fun bearingDeg(lat1: Double, lon1: Double, lat2: Double, lon2: Double): Double {
        val lat1r = Math.toRadians(lat1)
        val lat2r = Math.toRadians(lat2)
        val dLon = Math.toRadians(lon2 - lon1)
        val y = sin(dLon) * cos(lat2r)
        val x = cos(lat1r) * sin(lat2r) - sin(lat1r) * cos(lat2r) * cos(dLon)
        return Math.toDegrees(atan2(y, x))
    }

    public fun ftToM(ft: Double): Double = ft * 0.3048
    public fun mToFt(m: Double): Double = m / 0.3048
    public fun ktsToMps(kts: Double): Double = kts * 0.514444

    // ── Descent simulation ───────────────────────────────────────────────

    private const val LAYER_THICKNESS_FT = 1000.0

    /** Standard gravity (m/s²) for the free fall before the drogue opens. */
    public const val G_MPS2: Double = 9.80665

    /**
     * Altitude steps low→high, [stepFt] thick, split at every altitude in
     * [splitsFt] that falls strictly inside one.
     */
    private fun buildAltSteps(lowFt: Double, highFt: Double, stepFt: Double, splitsFt: List<Double>): List<Pair<Double, Double>> {
        val cuts = splitsFt.distinct().sorted()
        val steps = mutableListOf<Pair<Double, Double>>()
        var a = lowFt
        while (a < highFt) {
            val nextA = min(a + stepFt, highFt)
            var lo = a
            for (cut in cuts) {
                if (a < cut && cut < nextA) {
                    steps += lo to cut
                    lo = cut
                }
            }
            steps += lo to nextA
            a = nextA
        }
        return steps
    }

    /**
     * Seconds to fall [distanceM] from rest under gravity and quadratic drag
     * k (1/m): s(t) = ln(cosh(t·√(g·k)))/k, so t(s) = acosh(e^(k·s))/√(g·k);
     * with k = 0, t(s) = √(2s/g).  acosh(e^x) is evaluated as
     * x + ln(1 + √(1 − e^(−2x))), which neither overflows for a large k·s nor
     * loses the small-x end.
     */
    public fun freeFallTimeS(distanceM: Double, dragK: Double): Double {
        val s = max(0.0, distanceM)
        if (!(dragK > 0.0)) return sqrt(2.0 * s / G_MPS2)
        val x = dragK * s
        val acoshExp = x + ln1p(sqrt(-expm1(-2.0 * x)))
        return acoshExp / sqrt(G_MPS2 * dragK)
    }

    /**
     * Simulate the descent through wind layers.
     * [forward] true = apogee → ground drifting downwind; false = reverse
     * (ground → apogee, walking upwind — the guidance-point cast).
     *
     * Layers are 1000 ft thick from the ground up, split at the main deploy
     * and the drogue deploy.  A layer's fall time, by its middle altitude: at
     * or below the main deploy, the main rate; else above [drogueDeployAglFt]
     * free fall from rest at apogee with drag [dragK]
     * ([freeFallTimeS](apogee − lo) − [freeFallTimeS](apogee − hi)); else the
     * drogue rate.  A drogue set below the main deploy therefore has no
     * drogue phase.  [drogueDeployAglFt] null = at apogee (no free fall: the
     * cast the app has always made); it is clamped to [0, apogee].
     *
     * [freeFallFromAglFt] is the altitude the rocket would have fallen from
     * rest (default: the start altitude, [apogeeAglFt]): free-fall layer times
     * are t(origin − lo) − t(origin − hi).  The live prediction sets it above
     * the current altitude for a rocket already falling (docs/plans/
     * rockets-and-devices.md, "Live landing prediction").
     */
    public fun simulateDescent(
        startLat: Double,
        startLon: Double,
        apogeeAglFt: Double,
        drogueRateFps: Double,
        mainRateFps: Double,
        mainDeployAglFt: Double,
        windProfile: WindProfile,
        forward: Boolean = true,
        drogueDeployAglFt: Double? = null,
        dragK: Double = 0.0,
        freeFallFromAglFt: Double? = null,
    ): List<TrackPoint> {
        if (drogueRateFps <= 0.1 || mainRateFps <= 0.1) {
            return listOf(TrackPoint(startLat, startLon, apogeeAglFt, 0.0))
        }

        val drogueAt = drogueDeployAglFt?.coerceIn(0.0, max(0.0, apogeeAglFt))
        val origin = freeFallFromAglFt ?: apogeeAglFt
        val steps = buildAltSteps(
            0.0, apogeeAglFt, LAYER_THICKNESS_FT,
            listOfNotNull(mainDeployAglFt, drogueAt),
        )

        /** Seconds spent falling through [lo, hi] (ft AGL). */
        fun layerTimeS(lo: Double, hi: Double): Double {
            val mid = (lo + hi) / 2.0
            if (mid <= mainDeployAglFt) return (hi - lo) / mainRateFps
            if (drogueAt != null && mid > drogueAt) {
                return freeFallTimeS(ftToM(origin - lo), dragK) -
                    freeFallTimeS(ftToM(origin - hi), dragK)
            }
            return (hi - lo) / drogueRateFps
        }

        val track = mutableListOf<TrackPoint>()
        var timeS = 0.0
        var lat = startLat
        var lon = startLon

        if (forward) {
            track += TrackPoint(lat, lon, apogeeAglFt, timeS)
            for ((stepLo, stepHi) in steps.reversed()) {
                val dt = layerTimeS(stepLo, stepHi)
                val (speedKts, fromDir) = windProfile.interpolate((stepLo + stepHi) / 2.0)
                val driftM = ktsToMps(speedKts) * dt
                // Forward: drift downwind (FROM + 180).
                val (nlat, nlon) = forwardProject(lat, lon, (fromDir + 180.0).mod(360.0), driftM)
                lat = nlat
                lon = nlon
                timeS += dt
                track += TrackPoint(lat, lon, stepLo, timeS)
            }
        } else {
            track += TrackPoint(lat, lon, 0.0, timeS)
            for ((stepLo, stepHi) in steps) {
                val dt = layerTimeS(stepLo, stepHi)
                val (speedKts, fromDir) = windProfile.interpolate((stepLo + stepHi) / 2.0)
                val driftM = ktsToMps(speedKts) * dt
                // Reverse: move upwind (INTO the wind = the FROM direction).
                val (nlat, nlon) = forwardProject(lat, lon, fromDir, driftM)
                lat = nlat
                lon = nlon
                timeS += dt
                track += TrackPoint(lat, lon, stepHi, timeS)
            }
        }
        return track
    }

    /** 16-point compass label for a bearing, e.g. 62 → "ENE". */
    public fun compassLabel(bearingDeg: Double): String {
        val b = bearingDeg.mod(360.0)
        return COMPASS_16[Math.round(b / 22.5).toInt() % 16]
    }

    /** A bearing as the Landing card shows it, e.g. 62.3 → "62° ENE". */
    public fun bearingLabel(bearingDeg: Double): String {
        val b = bearingDeg.mod(360.0)
        val whole = Math.round(b).toInt() % 360
        return "$whole° ${compassLabel(b)}"
    }

    private val COMPASS_16 = listOf(
        "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
        "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW",
    )

    /** Linear angle interpolation with wraparound (degrees). */
    internal fun interpAngle(a1: Double, a2: Double, t: Double): Double {
        var diff = (a2 - a1 + 180).mod(360.0) - 180
        if (diff < -180) diff += 360
        return (a1 + t * diff).mod(360.0)
    }
}

// ── Reverse drift-cast guidance point (iOS computeGuidancePoint) ─────────

/** The DriftCast planner's output — port of iOS GuidanceResult. */
public data class GuidanceResult(
    val guidanceLat: Double,
    val guidanceLon: Double,
    val steeringAngleDeg: Double,
    val steeringBearingDeg: Double,
    val feasible: Boolean,
    val infeasibleReason: String?,
    /** Forward verification descent: guidance point → ground. */
    val descentTrack: List<TrackPoint>,
    val forwardLandingLat: Double,
    val forwardLandingLon: Double,
    val landingErrorM: Double,
    val windProfile: WindProfile,
    val launchLat: Double,
    val launchLon: Double,
    val landingLat: Double,
    val landingLon: Double,
    val apogeeFt: Double,
    val totalDescentTimeS: Double,
    val totalDriftM: Double,
)

/**
 * Compute the apogee guidance point for a desired landing location:
 * reverse descent (landing → walk upwind → apogee point), feasibility
 * check against the steering cone, then a forward verification cast.
 * Pure — the caller fetches the wind (iOS fetched inside; separated here
 * so the whole planner is JVM-testable).
 */
public fun computeGuidancePoint(
    launchLat: Double,
    launchLon: Double,
    landingLat: Double,
    landingLon: Double,
    apogeeAglFt: Double,
    drogueRateFps: Double,
    mainRateFps: Double,
    mainDeployAglFt: Double,
    windProfile: WindProfile,
    maxSteeringDeg: Double = 25.0,
    /** The rocket's drogue deploy, ft AGL; null = at apogee (see [DriftCast.simulateDescent]). */
    drogueDeployAglFt: Double? = null,
    /** The rocket's drag k (1/m), for the free fall above the drogue deploy. */
    dragK: Double = 0.0,
): GuidanceResult {
    // Step 1: Reverse descent — landing → apogee guidance point.
    val reverseTrack = DriftCast.simulateDescent(
        startLat = landingLat, startLon = landingLon,
        apogeeAglFt = apogeeAglFt,
        drogueRateFps = drogueRateFps, mainRateFps = mainRateFps,
        mainDeployAglFt = mainDeployAglFt,
        windProfile = windProfile, forward = false,
        drogueDeployAglFt = drogueDeployAglFt, dragK = dragK,
    )
    val guidancePt = reverseTrack.last()

    // Step 2: Feasibility against the steering cone.
    val horizDistM = DriftCast.haversineM(launchLat, launchLon, guidancePt.lat, guidancePt.lon)
    val steeringAngle = Math.toDegrees(atan2(horizDistM, DriftCast.ftToM(apogeeAglFt)))
    val steeringBrg = DriftCast.bearingDeg(launchLat, launchLon, guidancePt.lat, guidancePt.lon).mod(360.0)
    val feasible = steeringAngle <= maxSteeringDeg
    val infeasibleReason = if (feasible) {
        null
    } else {
        String.format(Locale.ROOT, "Steering angle %.1f° exceeds maximum %.1f°. ", steeringAngle, maxSteeringDeg) +
            String.format(Locale.ROOT, "The guidance point is %.0f m from the pad at bearing %.0f°. ", horizDistM, steeringBrg) +
            "Try a closer landing point, higher apogee, or increase max steering."
    }

    // Step 3: Forward verification — guidance point → ground.
    val forwardTrack = DriftCast.simulateDescent(
        startLat = guidancePt.lat, startLon = guidancePt.lon,
        apogeeAglFt = apogeeAglFt,
        drogueRateFps = drogueRateFps, mainRateFps = mainRateFps,
        mainDeployAglFt = mainDeployAglFt,
        windProfile = windProfile, forward = true,
        drogueDeployAglFt = drogueDeployAglFt, dragK = dragK,
    )
    val fwdLanding = forwardTrack.last()

    return GuidanceResult(
        guidanceLat = guidancePt.lat, guidanceLon = guidancePt.lon,
        steeringAngleDeg = steeringAngle, steeringBearingDeg = steeringBrg,
        feasible = feasible, infeasibleReason = infeasibleReason,
        descentTrack = forwardTrack,
        forwardLandingLat = fwdLanding.lat, forwardLandingLon = fwdLanding.lon,
        landingErrorM = DriftCast.haversineM(landingLat, landingLon, fwdLanding.lat, fwdLanding.lon),
        windProfile = windProfile,
        launchLat = launchLat, launchLon = launchLon,
        landingLat = landingLat, landingLon = landingLon,
        apogeeFt = apogeeAglFt,
        totalDescentTimeS = forwardTrack.last().timeS,
        totalDriftM = DriftCast.haversineM(guidancePt.lat, guidancePt.lon, fwdLanding.lat, fwdLanding.lon),
    )
}

// ── Drift Prediction (forward: where a rocket lands) ────────────────────

/**
 * Where a rocket lands from an apogee straight over the pad
 * (docs/plans/rockets-and-devices.md, "Drift Prediction").
 */
public data class DriftPrediction(
    val launchLat: Double,
    val launchLon: Double,
    val landingLat: Double,
    val landingLon: Double,
    /** Apogee first, ground last. */
    val track: List<TrackPoint>,
    val windProfile: WindProfile,
    val apogeeFt: Double,
    /** From the pad to the landing point. */
    val distanceM: Double,
    /** From the pad to the landing point, 0..360 (0 = N). */
    val bearingDeg: Double,
    val descentTimeS: Double,
)

/** A forecast landing, or why there is none. */
public sealed interface LandingForecast {
    public data class Predicted(val prediction: DriftPrediction) : LandingForecast
    public data class Failed(val message: String) : LandingForecast
}

/** The forward prediction for a given wind profile (pure, for tests). */
public fun predictLanding(
    launchLat: Double,
    launchLon: Double,
    apogeeAglFt: Double,
    drogueDeployAglFt: Double?,
    drogueRateFps: Double,
    mainRateFps: Double,
    mainDeployAglFt: Double,
    dragK: Double,
    windProfile: WindProfile,
): DriftPrediction {
    val track = DriftCast.simulateDescent(
        startLat = launchLat, startLon = launchLon,
        apogeeAglFt = apogeeAglFt,
        drogueRateFps = drogueRateFps, mainRateFps = mainRateFps,
        mainDeployAglFt = mainDeployAglFt,
        windProfile = windProfile, forward = true,
        drogueDeployAglFt = drogueDeployAglFt, dragK = dragK,
    )
    val end = track.last()
    return DriftPrediction(
        launchLat = launchLat, launchLon = launchLon,
        landingLat = end.lat, landingLon = end.lon,
        track = track, windProfile = windProfile, apogeeFt = apogeeAglFt,
        distanceM = DriftCast.haversineM(launchLat, launchLon, end.lat, end.lon),
        bearingDeg = DriftCast.bearingDeg(launchLat, launchLon, end.lat, end.lon).mod(360.0),
        descentTimeS = end.timeS,
    )
}

/**
 * The forward prediction with the forecast winds at the pad for the launch
 * hour (UTC).  Blocking (the wind fetch): call off the main thread.
 * [fetchWinds] is the seam the tests use; production asks Open-Meteo.
 */
public fun predictLanding(
    launchLat: Double,
    launchLon: Double,
    apogeeAglFt: Double,
    drogueDeployAglFt: Double?,
    drogueRateFps: Double,
    mainRateFps: Double,
    mainDeployAglFt: Double,
    dragK: Double,
    launchTimeUtcMs: Long,
    fetchWinds: (lat: Double, lon: Double, timeMs: Long) -> WindFetchResult = ::fetchOpenMeteoWindsResult,
): LandingForecast = when (val w = fetchWinds(launchLat, launchLon, launchTimeUtcMs)) {
    is WindFetchResult.Failed -> LandingForecast.Failed(w.message)
    is WindFetchResult.Fetched ->
        if (w.profile.layers.isEmpty()) {
            LandingForecast.Failed(WindFetchResult.NO_WINDS)
        } else {
            LandingForecast.Predicted(
                predictLanding(
                    launchLat, launchLon, apogeeAglFt, drogueDeployAglFt,
                    drogueRateFps, mainRateFps, mainDeployAglFt, dragK, w.profile,
                ),
            )
        }
}

// ── Landing-prediction cast layer (iOS LandingPredictor.swift free funcs) ─

/** Snapshot-source tag for the staleness badge and replay logs. */
public enum class LandingSnapshotSource { EKF, GNSS, LATCHED }

/** The published forecast (iOS LandingPrediction). */
public data class LandingPrediction(
    val landingLat: Double,
    val landingLon: Double,
    val descentTrack: List<TrackPoint>,
    val snapshotLat: Double,
    val snapshotLon: Double,
    val snapshotAltAglFt: Double,
    val snapshotSource: LandingSnapshotSource,
    val computedAtMs: Long,
    /** When the underlying telemetry sample arrived — staleness = now − this. */
    val sampleAtMs: Long,
    /** Uncertainty radius (m), FIXED at compute time (#191 item 2). */
    val uncertaintyMeters: Double,
)

public object LandingCast {

    // ── Uncertainty model (#191 item 2) ──────────────────────────────────

    /** ~20% of mean wind × descent time is the issue-#191 spec. */
    private const val WIND_UNCERTAINTY_FRACTION = 0.2

    /** Wind (m/s) charged when no profile was fetched (light breeze). */
    private const val ASSUMED_WIND_WHEN_UNKNOWN_MPS = 2.0

    /**
     * GNSS floor (m): hAcc is NOT on the telemetry wire, so this is the
     * typical 3D-fix figure rather than a per-packet value (#551).
     */
    public const val SNAPSHOT_POSITION_ERROR_METERS: Double = 3.0

    private const val ASCENT_DT_S = 0.05
    private const val ASCENT_MAX_COAST_S = 120.0
    private const val G_MPS2 = 9.80665

    /**
     * Descent-branch wrapper: drop from the current altitude with the
     * observed fall rate overriding the profile rate for the matching
     * layer (drogue above main-deploy alt, main below) — issue #156 spec.
     *
     * With the rocket's [drogueDeployAglFt] set and the altitude above both
     * it and the main deploy, the rocket is FALLING FREE
     * (docs/plans/rockets-and-devices.md, "Live landing prediction"): the
     * observed rate is free-fall speed, so it does not replace the drogue
     * rate; the free fall continues with drag [dragK] from an origin above
     * the current altitude by [freeFallDistanceToSpeedM] of the observed
     * speed; the profile rates apply below the drogue.  Altitude alone
     * decides — no deployment is guessed from telemetry.  With no drogue
     * deploy (or the drogue or main already open) it is the cast of today.
     */
    public fun simulateDescentForLanding(
        startLat: Double,
        startLon: Double,
        currentAltAglFt: Double,
        observedVerticalRateMps: Double,
        profile: RocketProfile,
        wind: WindProfile?,
        drogueDeployAglFt: Double? = null,
        dragK: Double = profile.ballisticDragK,
    ): List<TrackPoint> {
        val windToUse = wind ?: WindProfile(
            layers = listOf(WindLayer(0.0, 0.0, 0.0)),
            groundElevFt = 0.0, fetchTime = "", lat = startLat, lon = startLon,
        )

        var drogueRate = profile.drogueRateFps
        var mainRate = profile.mainRateFps
        val mainAlt = profile.mainDeployAltAglFt

        val fallingFree = drogueDeployAglFt != null &&
            currentAltAglFt > drogueDeployAglFt && currentAltAglFt > mainAlt
        if (fallingFree) {
            val v0 = max(0.0, -observedVerticalRateMps)
            val originFt = currentAltAglFt + DriftCast.mToFt(freeFallDistanceToSpeedM(v0, dragK))
            return DriftCast.simulateDescent(
                startLat = startLat, startLon = startLon,
                apogeeAglFt = max(currentAltAglFt, 1.0),
                drogueRateFps = drogueRate, mainRateFps = mainRate,
                mainDeployAglFt = mainAlt, windProfile = windToUse, forward = true,
                drogueDeployAglFt = drogueDeployAglFt, dragK = dragK,
                freeFallFromAglFt = originFt,
            )
        }

        val fallRateFps = -observedVerticalRateMps * 3.28084
        if (fallRateFps > 0.5) {
            if (currentAltAglFt > mainAlt) drogueRate = fallRateFps else mainRate = fallRateFps
        }

        return DriftCast.simulateDescent(
            startLat = startLat, startLon = startLon,
            apogeeAglFt = max(currentAltAglFt, 1.0),
            drogueRateFps = drogueRate, mainRateFps = mainRate,
            mainDeployAglFt = mainAlt, windProfile = windToUse, forward = true,
        )
    }

    /** Above this share of the terminal speed squared a reading counts as terminal. */
    private const val TERMINAL_RATIO_CAP = 0.999

    /**
     * How far (m) a fall from rest under gravity and quadratic drag k (1/m)
     * takes to reach [speedMps]: v² = (g/k)(1 − e^(−2ks)), so
     * s0 = −ln(1 − k·v0²/g)/(2k), with k·v0²/g capped at 0.999 (a reading at
     * or above terminal speed); with k = 0, s0 = v0²/(2g).  A negative speed
     * counts as 0.
     */
    public fun freeFallDistanceToSpeedM(speedMps: Double, dragK: Double): Double {
        val v0 = max(0.0, speedMps)
        if (v0 == 0.0) return 0.0   // from rest (and not −0.0 from −ln 1)
        if (!(dragK > 0.0)) return v0 * v0 / (2.0 * G_MPS2)
        val ratio = min(dragK * v0 * v0 / G_MPS2, TERMINAL_RATIO_CAP)
        return -ln(1.0 - ratio) / (2.0 * dragK)
    }

    /**
     * Uncertainty radius, fixed at compute time: GNSS floor + wind term
     * over the remaining descent.  Does NOT grow with staleness once
     * latched — the badge, not the radius, carries "how old is this".
     */
    public fun landingUncertainty(track: List<TrackPoint>, wind: WindProfile?): Double {
        if (track.size < 2) return SNAPSHOT_POSITION_ERROR_METERS
        val descentS = max(0.0, track.last().timeS - track.first().timeS)
        if (wind == null) {
            return SNAPSHOT_POSITION_ERROR_METERS + ASSUMED_WIND_WHEN_UNKNOWN_MPS * descentS
        }
        val meanMps = track.map { DriftCast.ktsToMps(wind.interpolate(it.altAglFt).first) }.average()
        return SNAPSHOT_POSITION_ERROR_METERS + WIND_UNCERTAINTY_FRACTION * meanMps * descentS
    }

    // ── Ascent ballistic (#191 item 1) ───────────────────────────────────

    /**
     * Post-burnout coast to apogee under gravity + quadratic drag
     * (a = −g·ẑ − k·|v|·v).  Semi-implicit Euler like the Python
     * reference; last point has vU ≤ 0.  dragK = 0 → gravity-only.
     */
    public fun simulateAscentToApogee(
        startLat: Double,
        startLon: Double,
        currentAltAglFt: Double,
        velE: Double,
        velN: Double,
        velU: Double,
        dragK: Double,
    ): List<TrackPoint> {
        var lat = startLat
        var lon = startLon
        var uM = DriftCast.ftToM(currentAltAglFt)
        var ve = velE
        var vn = velN
        var vu = velU
        var t = 0.0
        val track = mutableListOf(TrackPoint(lat, lon, currentAltAglFt, 0.0))
        val maxSteps = (ASCENT_MAX_COAST_S / ASCENT_DT_S).toInt()
        repeat(maxSteps) {
            val vMag = sqrt(ve * ve + vn * vn + vu * vu)
            ve += -dragK * vMag * ve * ASCENT_DT_S
            vn += -dragK * vMag * vn * ASCENT_DT_S
            vu += (-G_MPS2 - dragK * vMag * vu) * ASCENT_DT_S

            val dE = ve * ASCENT_DT_S
            val dN = vn * ASCENT_DT_S
            uM += vu * ASCENT_DT_S
            t += ASCENT_DT_S
            val dist = sqrt(dE * dE + dN * dN)
            if (dist > 0) {
                val bearing = Math.toDegrees(atan2(dE, dN))
                val (nlat, nlon) = DriftCast.forwardProject(lat, lon, bearing, dist)
                lat = nlat
                lon = nlon
            }
            track += TrackPoint(lat, lon, DriftCast.mToFt(uM), t)
            if (vu <= 0) return track
        }
        return track
    }

    /**
     * Coast to apogee, then the standard descent cast from the apogee
     * point (profile rates — no observed fall rate exists at a future
     * apogee).  Returns the time-continuous stitched track plus the raw
     * descent segment (the uncertainty wind term charges descent only).
     */
    public fun simulateAscentThenDescent(
        startLat: Double,
        startLon: Double,
        currentAltAglFt: Double,
        velE: Double,
        velN: Double,
        velU: Double,
        profile: RocketProfile,
        dragK: Double,
        wind: WindProfile?,
        drogueDeployAglFt: Double? = null,
    ): Pair<List<TrackPoint>, List<TrackPoint>> {
        val ascent = simulateAscentToApogee(startLat, startLon, currentAltAglFt, velE, velN, velU, dragK)
        val apogee = ascent.lastOrNull() ?: return emptyList<TrackPoint>() to emptyList()

        // The descent from the predicted apogee: observed rate 0, so a free
        // fall above the drogue starts from rest there, with the ascent's own
        // k (the k ± 50% spread then covers the free fall too).
        val descent = simulateDescentForLanding(
            startLat = apogee.lat, startLon = apogee.lon,
            currentAltAglFt = apogee.altAglFt,
            observedVerticalRateMps = 0.0,
            profile = profile, wind = wind,
            drogueDeployAglFt = drogueDeployAglFt, dragK = dragK,
        )
        val t0 = apogee.timeS
        val stitched = ascent + descent.drop(1).map { it.copy(timeS = it.timeS + t0) }
        return stitched to descent
    }

    /**
     * Drag-model term of the ascent uncertainty (#191 spec: k ± 50%):
     * re-run the cast at 0.5k and 1.5k, take the largest displacement
     * from the nominal landing.  k = 0 degenerates to 0 spread.
     */
    public fun ascentDragSpreadMeters(
        startLat: Double,
        startLon: Double,
        currentAltAglFt: Double,
        velE: Double,
        velN: Double,
        velU: Double,
        profile: RocketProfile,
        dragK: Double,
        wind: WindProfile?,
        nominalLanding: TrackPoint?,
        drogueDeployAglFt: Double? = null,
    ): Double {
        val nominal = nominalLanding ?: return 0.0
        var worst = 0.0
        for (kVariant in listOf(dragK * 0.5, dragK * 1.5)) {
            val (track, _) = simulateAscentThenDescent(
                startLat, startLon, currentAltAglFt, velE, velN, velU, profile, kVariant, wind,
                drogueDeployAglFt,
            )
            val l = track.lastOrNull() ?: continue
            worst = max(worst, DriftCast.haversineM(l.lat, l.lon, nominal.lat, nominal.lon))
        }
        return worst
    }

    /**
     * #552: velocity term of the ascent uncertainty.
     *
     * The drag term above asks "what if my drag model is wrong".  This asks
     * the question that actually dominated the four 2026-08-29 flights: what
     * if the VELOCITY I am integrating is wrong.  It is, transiently and by a
     * lot -- the filter threw a 47 m/s horizontal excursion on RIM-66 with
     * twelve satellites locked -- and the ascent branch integrates that
     * velocity all the way to apogee, so the error arrives at the landing
     * point multiplied by seconds-to-apogee.
     *
     * [disagreementMps] comes from [GnssVelocityCheck]: the gap between the
     * filter's velocity and one differenced from the GNSS positions in the
     * same frames.  Perturbing along that gap in both directions and taking
     * the worst displacement re-uses the real predictor, so the term
     * automatically carries the drag and wind the flight actually has,
     * exactly as the drag term does.
     */
    public fun ascentVelocitySpreadMeters(
        startLat: Double,
        startLon: Double,
        currentAltAglFt: Double,
        velE: Double,
        velN: Double,
        velU: Double,
        profile: RocketProfile,
        dragK: Double,
        wind: WindProfile?,
        nominalLanding: TrackPoint?,
        disagreementMps: Double,
        drogueDeployAglFt: Double? = null,
    ): Double {
        val nominal = nominalLanding ?: return 0.0
        if (!(disagreementMps > 0.0) || !disagreementMps.isFinite()) return 0.0
        // Along the horizontal velocity itself: with no GNSS velocity on the
        // wire the disagreement's direction is not separately observable, and
        // the flight's own heading is where a speed error does the most work.
        val speed = hypot(velE, velN)
        val (uE, uN) = if (speed > 1e-6) {
            Pair(velE / speed, velN / speed)
        } else {
            Pair(1.0, 0.0)
        }
        var worst = 0.0
        for (sign in listOf(-1.0, 1.0)) {
            val (track, _) = simulateAscentThenDescent(
                startLat, startLon, currentAltAglFt,
                velE + sign * disagreementMps * uE,
                velN + sign * disagreementMps * uN,
                velU, profile, dragK, wind, drogueDeployAglFt,
            )
            val l = track.lastOrNull() ?: continue
            worst = max(worst, DriftCast.haversineM(l.lat, l.lon, nominal.lat, nominal.lon))
        }
        return worst
    }
}
