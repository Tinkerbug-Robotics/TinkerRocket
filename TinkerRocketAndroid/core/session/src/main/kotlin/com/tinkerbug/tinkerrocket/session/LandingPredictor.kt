package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.launch
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.net.HttpURLConnection
import java.net.URL
import java.time.LocalDate
import kotlin.math.abs
import kotlin.math.pow
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import kotlin.coroutines.cancellation.CancellationException

/**
 * Live in-flight landing-point prediction (issue #156) — port of iOS
 * LandingPredictor.swift.  Watches the active session's telemetry,
 * classifies flight phase, and drift-casts forward to where the rocket
 * will land; if LoRa drops mid-flight the last prediction stays pinned so
 * the recovery walk has a target.
 *
 * Descent (alt_apo or vU ≤ 0.5): cast from the current GNSS position with
 * the rates of the rocket the frame is about + cached wind.  Post-burnout coast (#191 item 1):
 * ballistic-with-drag on the EKF velocity to apogee, then the descent
 * cast.  Boost never predicts — no thrust model.
 *
 * The wind fetch is a constructor seam so the class tests without
 * network; production uses [WindForecasts], which falls back on the forecast
 * saved on the phone.
 *
 * #1939: the app's one predictor (AppContainer) follows the active device for
 * the whole connected session ([followActiveDevice]), whether or not the Map
 * tab is showing. It used to be attached only while the tab was composed, so
 * with another tab up it fetched no pad winds and made no predictions.
 */
public class LandingPredictor(
    private val scope: CoroutineScope,
    /** To tell which board a base station hears, and so which rocket it is. */
    private val knownDevices: KnownDeviceStore,
    private val windFetcher: suspend (lat: Double, lon: Double) -> WindProfile?,
    private val clock: () -> Long = System::currentTimeMillis,
) {
    /** The app's own: [winds] for the hour it is now. */
    public constructor(
        scope: CoroutineScope,
        knownDevices: KnownDeviceStore,
        winds: WindForecasts,
    ) : this(scope, knownDevices, windFetcher = { lat, lon ->
        // #1044: the fetch is blocking HttpURLConnection (15 s
        // connect + 15 s read). This class runs on the fleet scope — ONE
        // thread that also decodes every BLE notification, runs the announcer
        // and writes every command — so without the hop one wind fetch froze
        // telemetry, callouts and arm/disarm for up to 30 s, and re-froze on
        // every frame while it failed. Drift Cast already did it this way.
        withContext(Dispatchers.IO) {
            when (val w = winds.winds(lat, lon, System.currentTimeMillis())) {
                is WindFetchResult.Fetched -> w.profile
                is WindFetchResult.Failed -> throw java.io.IOException(w.message)
            }
        }
    })

    private val _prediction = MutableStateFlow<LandingPrediction?>(null)
    public val prediction: StateFlow<LandingPrediction?> = _prediction.asStateFlow()

    private val _windProfile = MutableStateFlow<WindProfile?>(null)
    public val windProfile: StateFlow<WindProfile?> = _windProfile.asStateFlow()

    private val _windFetchError = MutableStateFlow<String?>(null)
    public val windFetchError: StateFlow<String?> = _windFetchError.asStateFlow()

    private var session: DeviceSession? = null
    private var profileStore: RocketProfileStore? = null

    /**
     * Each new prediction with the frame it was made from and the session it
     * came over (the saved landings gate on that frame's own flight flags and
     * key it by the rocket it names; [prediction] alone carries neither).
     */
    public var onPrediction: ((LandingPrediction, TelemetryData, DeviceSession?) -> Unit)? = null
    /** The telemetry collector; cancelled by [detach]. */
    private var telemetryJob: Job? = null
    /**
     * The wind fetch in flight. #1939: NOT cancelled by [detach] — a reconnect
     * on the pad used to cancel it, and the fetch stamp it left suppressed the
     * refetch for an hour. Only [reset] (another rocket) drops it.
     */
    private var windJob: Job? = null
    /** Bumped by [reset], so a fetch for the previous device cannot land on the next. */
    private var windGeneration = 0

    private var lastWindFetchAtMs: Long? = null
    private var lastWindFetchLat = 0.0
    private var lastWindFetchLon = 0.0
    private var landed = false

    /** Refetch the wind profile if older than this and still on the pad. */
    private val windRefetchAfterMs = 3_600_000L
    /** #1051: one request at a time (iOS twin: `windFetchInFlight`). */
    private var windFetchInFlight = false
    /** #1051: after a failure, no retry before this session-clock instant. */
    private var windRetryNotBeforeMs: Long? = null
    private val windRetryAfterFailureMs = 45_000L
    /** #1056: which device the retained prediction/wind belong to; another one resets them. */
    private var attachedDeviceKey: String? = null
    /** Which of its rockets the prediction is of, by the ID a base station relays it under. */
    private var rocketId: Int? = null

    /**
     * Subscribe to a session. #1056: iOS `attach` swaps the subscription and
     * clears NOTHING; this used to open with [detach], which also nulled the
     * pinned prediction, the cached wind profile and the fetch stamp — and the
     * map re-attached on every new DeviceSession (one per reconnect) and on
     * every tab switch. A BLE drop mid-descent therefore flew the rest of the
     * flight with zero wind, because the prefetch never runs off the pad. The
     * state now survives; only attaching a DIFFERENT device ([deviceKey])
     * resets it — see [reset].
     *
     * #1939: [followActiveDevice] calls this on every roster change, so it is
     * a no-op for the session it already follows.
     */
    public fun attach(
        session: DeviceSession,
        profileStore: RocketProfileStore,
        deviceKey: String = session.connectedDeviceName,
    ) {
        if (attachedDeviceKey != null && attachedDeviceKey != deviceKey) reset()
        attachedDeviceKey = deviceKey
        this.profileStore = profileStore
        if (session === this.session && telemetryJob?.isActive == true) return
        telemetryJob?.cancel()
        this.session = session
        landed = false
        telemetryJob = scope.launch {
            session.telemetry.collect { handleTelemetry(it) }
        }
    }

    /**
     * #1939: follow the fleet's active device — the one the Map tab draws —
     * for the whole connected session, map shown or not. AppContainer calls
     * this from its process-scope binding on every roster change, so a
     * reconnect behind a locked screen re-binds too (#829). No device:
     * unsubscribe and keep the pin and the winds. A reconnect keeps them
     * (same device id); another device resets them.
     */
    public fun followActiveDevice(
        fleet: FleetManager<DeviceSession>,
        profileStore: RocketProfileStore,
    ) {
        val id = fleet.activeDeviceId.value
        val device = id?.let { fleet.devices.value[it] }
        if (device == null) detach() else attach(device.session, profileStore, deviceKey = device.deviceId)
    }

    /** Unsubscribe only (#1056): the prediction and the wind profile survive. */
    public fun detach() {
        telemetryJob?.cancel()
        telemetryJob = null
        session = null
        profileStore = null
    }

    /** Forget everything — for a different rocket, never for a reconnect. */
    public fun reset() {
        detach()
        attachedDeviceKey = null
        rocketId = null
        windGeneration++
        windJob?.cancel()
        windJob = null
        windFetchInFlight = false
        _prediction.value = null
        _windProfile.value = null
        _windFetchError.value = null
        landed = false
        velocityHistory = emptyList()
        lastWindFetchAtMs = null
        windRetryNotBeforeMs = null
    }

    /** #552: recent frames, for the GNSS-vs-filter velocity check. */
    private var velocityHistory: List<GnssVelocityCheck.Sample> = emptyList()

    /**
     * The settings of the rocket that [t] is about: the one a base station
     * relays, or the one the connected board is in. Not the active rocket's,
     * which is the one whose board was synced last.
     */
    private fun settingsOf(t: TelemetryData, now: Long): RocketProfile? =
        session?.let { profileStore?.settingsOf(it, t.sourceRocketId ?: 0, knownDevices, now) }

    // ── Telemetry handling (iOS handleTelemetry verbatim) ────────────────

    internal fun handleTelemetry(t: TelemetryData) {
        // The base station follows another rocket: the last one's landing is
        // not this one's. The winds are the field's and stay.
        val id = t.sourceRocketId?.takeIf { it > 0 }
        if (id != null && id != rocketId) {
            rocketId = id
            _prediction.value = null
            landed = false
            velocityHistory = emptyList()
        }

        // No prediction before anything resembling a GPS position — the
        // latched lastValidRocketFix is the recovery anchor already.
        val lat = t.latitude ?: return
        val lon = t.longitude ?: return
        if (t.numSats < 4) return

        val now = clock()
        prefetchWindIfNeeded(t, lat, lon, now)

        // Once LANDED is asserted, freeze the last prediction so the pin
        // doesn't twitch on ground noise.
        if (t.landedFlag) {
            if (!landed) {
                val last = _prediction.value
                landed = true
                if (last != null) {
                    val frozen = last.copy(
                        snapshotSource = LandingSnapshotSource.LATCHED,
                        computedAtMs = now,
                    )
                    _prediction.value = frozen
                    onPrediction?.invoke(frozen, t, session)
                }
            }
            return
        }

        // The base station repeats a silent rocket's last packet. It is the
        // sample this prediction was made from, not a new one.
        val heardAt = t.heardAtMs(now)
        val profile = settingsOf(t, now)
        _prediction.value?.let { last ->
            if (t.dataStatus == TelemetryData.DataStatus.STALE &&
                last.hasWinds == (_windProfile.value != null) && last.isRough == (profile == null) &&
                heardAt - last.sampleAtMs < 1000
            ) return
        }

        // #552: the velocity check needs position and filter velocity from the
        // SAME frame, so record before any branch can return.
        if (t.velE != null && t.velN != null) {
            velocityHistory = GnssVelocityCheck.trimmed(
                velocityHistory,
                GnssVelocityCheck.Sample(
                    tMs = heardAt, latDeg = lat, lonDeg = lon,
                    hAccM = t.gnssHAccM,
                    velE = t.velE!!.toDouble(), velN = t.velN!!.toDouble(),
                ),
            )
        }

        val vU = (t.altitudeRate ?: 0f).toDouble()
        val descending = t.pastApogee || vU <= 0.5

        // pressure_alt is baro; operators tare to launch → treat as AGL.
        val altAglFt = DriftCast.mToFt((t.pressureAlt ?: 0f).toDouble())

        val track: List<TrackPoint>
        val source: LandingSnapshotSource
        val uncertainty: Double

        if (profile == null) {
            // It is not known which rocket this is, so neither are its descent
            // rates. Never another rocket's: once it is falling, the rate
            // measured now is taken all the way down.
            if (!t.pastApogee) return
            track = LandingCast.simulateDescentForLanding(
                startLat = lat, startLon = lon,
                currentAltAglFt = altAglFt,
                observedVerticalRateMps = vU,
                profile = null, wind = _windProfile.value,
            )
            source = LandingSnapshotSource.GNSS
            uncertainty = 0.0
        } else if (descending) {
            track = LandingCast.simulateDescentForLanding(
                startLat = lat, startLon = lon,
                currentAltAglFt = altAglFt,
                observedVerticalRateMps = vU,
                profile = profile, wind = _windProfile.value,
            )
            source = LandingSnapshotSource.GNSS // num_sats >= 4 already required
            uncertainty = LandingCast.landingUncertainty(track, _windProfile.value)
        } else if (t.launchFlag && t.burnoutFlag && t.velE != null && t.velN != null) {
            // Post-burnout coast: position anchors on GNSS, velocity on the
            // EKF (GNSS velocity is the boost casualty; pre-#191 firmware
            // sends no ve/vn, so this branch never runs there).
            val vu = t.velU?.toDouble() ?: vU
            // Apogee straddle: baro climbing, EKF not → next packet is descent.
            if (vu <= 0.5) return
            val ve = t.velE!!.toDouble()
            val vn = t.velN!!.toDouble()
            // A fixed k: there is no Drag k setting (the k ± 50% drag
            // spread and the velocity spread use it too).
            val k = LandingCast.COAST_DRAG_K

            val (stitched, descent) = LandingCast.simulateAscentThenDescent(
                startLat = lat, startLon = lon,
                currentAltAglFt = altAglFt,
                velE = ve, velN = vn, velU = vu,
                profile = profile, dragK = k, wind = _windProfile.value,
            )
            track = stitched
            source = LandingSnapshotSource.EKF
            uncertainty = LandingCast.landingUncertainty(descent, _windProfile.value) +
                LandingCast.ascentDragSpreadMeters(
                    startLat = lat, startLon = lon,
                    currentAltAglFt = altAglFt,
                    velE = ve, velN = vn, velU = vu,
                    profile = profile, dragK = k, wind = _windProfile.value,
                    nominalLanding = stitched.lastOrNull(),
                ) +
                // #552: and what if the velocity being integrated is wrong.
                LandingCast.ascentVelocitySpreadMeters(
                    startLat = lat, startLon = lon,
                    currentAltAglFt = altAglFt,
                    velE = ve, velN = vn, velU = vu,
                    profile = profile, dragK = k, wind = _windProfile.value,
                    nominalLanding = stitched.lastOrNull(),
                    disagreementMps =
                        GnssVelocityCheck.evaluate(velocityHistory)?.disagreementMps ?: 0.0,
                )
        } else {
            return
        }

        val landing = track.lastOrNull() ?: return
        val made = LandingPrediction(
            landingLat = landing.lat, landingLon = landing.lon,
            descentTrack = track,
            snapshotLat = lat, snapshotLon = lon,
            snapshotAltAglFt = altAglFt,
            snapshotSource = source,
            computedAtMs = now, sampleAtMs = heardAt,
            uncertaintyMeters = uncertainty,
            hasWinds = _windProfile.value != null,
        )
        _prediction.value = made
        onPrediction?.invoke(made, t, session)
    }

    // ── Wind prefetch (pad only — never on the live flight path) ─────────

    private fun prefetchWindIfNeeded(t: TelemetryData, lat: Double, lon: Double, now: Long) {
        val preflight = t.state == "READY" || t.state == "PRELAUNCH" || t.state == "UNKNOWN"
        if (!preflight) return

        // #1051: one request at a time, and a failure backs off instead of
        // retrying on the next frame. The old guard's last clause was "we
        // already have a profile", so until the first fetch SUCCEEDED every
        // preflight frame launched another request — at the telemetry rate,
        // for as long as the link was up on a pad with no data connection.
        // The timestamp is now the suppressor in both cases; a failure clears
        // it and arms the backoff instead.
        if (windFetchInFlight) return
        windRetryNotBeforeMs?.let { if (now < it) return }
        val last = lastWindFetchAtMs
        if (last != null && now - last < windRefetchAfterMs &&
            abs(lastWindFetchLat - lat) < 0.01 && abs(lastWindFetchLon - lon) < 0.01
        ) {
            return
        }
        windFetchInFlight = true
        lastWindFetchAtMs = now
        lastWindFetchLat = lat
        lastWindFetchLon = lon
        val generation = windGeneration
        windJob = scope.launch {
            var profile: WindProfile? = null
            var failure: Throwable? = null
            try {
                profile = windFetcher(lat, lon)
            } catch (e: CancellationException) {
                // [reset] cancels with a new generation and has cleared the
                // state already. Any other cancel fetched nothing, so the next
                // pad frame may try again.
                if (generation == windGeneration) {
                    windFetchInFlight = false
                    lastWindFetchAtMs = null
                }
                throw e
            } catch (e: Exception) {
                failure = e
            }
            if (generation != windGeneration) return@launch
            windFetchInFlight = false
            if (profile != null) {
                _windProfile.value = profile
                _windFetchError.value = null
                // The one saved earlier, for want of a connection: use it, and
                // go on asking for a new one as after a failure.
                val saved = profile.fetchedAtMs?.let { clock() - it >= windRefetchAfterMs } == true
                windRetryNotBeforeMs = if (saved) clock() + windRetryAfterFailureMs else null
                if (saved) lastWindFetchAtMs = null
            } else {
                // A null from the fetcher is a silent HTTP/parse failure —
                // surface it like a thrown one (#1051), and back off.
                _windFetchError.value = failure?.message ?: "wind fetch failed"
                windRetryNotBeforeMs = clock() + windRetryAfterFailureMs
                lastWindFetchAtMs = null
            }
        }
    }
}

// ── Open-Meteo wind fetch (iOS fetchWinds) ──────────────────────────────

private val PRESSURE_LEVELS_HPA =
    listOf(1000, 975, 950, 925, 900, 850, 800, 700, 600, 500, 400, 300, 250, 200)

// Standard atmosphere (troposphere) — pressure → geometric altitude.
private const val STD_P0 = 101_325.0
private const val STD_T0 = 288.15
private const val STD_L = 0.0065
private const val STD_G = 9.80665
private const val STD_M = 0.0289644
private const val STD_R = 8.31447

internal fun pressureToAltitudeM(pHpa: Double): Double {
    val exponent = STD_R * STD_L / (STD_G * STD_M)
    return (STD_T0 / STD_L) * (1.0 - ((pHpa * 100.0) / STD_P0).pow(exponent))
}

/**
 * Parse an Open-Meteo pressure-level response into a WindProfile — pure,
 * so the layer-building rules (below-ground skip, surface-layer synthesis
 * at 0.7×, altitude sort) are unit-testable without HTTP.
 */
public fun parseOpenMeteoWinds(
    jsonText: String,
    hourUtc: Int,
    lat: Double,
    lon: Double,
    groundElevFtOverride: Double? = null,
): WindProfile? {
    val root = runCatching { Json.parseToJsonElement(jsonText).jsonObject }.getOrNull() ?: return null
    val hourly = root["hourly"]?.jsonObject ?: return null
    val times = hourly["time"]?.jsonArray ?: return null
    if (times.isEmpty()) return null

    val apiElevM = root["elevation"]?.jsonPrimitive?.doubleOrNull ?: 0.0
    val groundElevFt = groundElevFtOverride ?: DriftCast.mToFt(apiElevM)
    val groundElevM = groundElevFt * 0.3048
    val idx = minOf(hourUtc, times.size - 1)

    val layers = mutableListOf<WindLayer>()
    for (p in PRESSURE_LEVELS_HPA) {
        val speedArr = hourly["wind_speed_${p}hPa"]?.jsonArray ?: continue
        val dirArr = hourly["wind_direction_${p}hPa"]?.jsonArray ?: continue
        if (idx >= speedArr.size || idx >= dirArr.size) continue
        val speed = speedArr[idx].jsonPrimitive.doubleOrNull ?: continue
        val dir = dirArr[idx].jsonPrimitive.doubleOrNull ?: continue
        if (speed < 0 || speed >= 500 || dir < 0 || dir > 360) continue

        val altAglFt = DriftCast.mToFt(pressureToAltitudeM(p.toDouble()) - groundElevM)
        if (altAglFt < -100) continue // below ground
        layers += WindLayer(altFt = maxOf(0.0, altAglFt), speedKts = speed, directionDeg = dir)
    }
    layers.sortBy { it.altFt }

    // Ensure a surface layer exists (0.7× the lowest aloft layer).
    layers.firstOrNull()?.let { first ->
        if (first.altFt > 100) {
            layers.add(0, WindLayer(0.0, first.speedKts * 0.7, first.directionDeg))
        }
    }

    return WindProfile(
        layers = layers, groundElevFt = groundElevFt,
        lat = lat, lon = lon,
    )
}

/** A wind fetch: the profile, or what went wrong in words. */
public sealed interface WindFetchResult {
    public data class Fetched(val profile: WindProfile) : WindFetchResult
    public data class Failed(val message: String) : WindFetchResult

    public companion object {
        public const val NO_CONNECTION: String = "Wind fetch failed — check connectivity."
        public const val INVALID_RESPONSE: String = "Invalid response from the wind forecast."
        public const val NO_WINDS: String =
            "No forecast winds for that time. The forecast reaches about 16 days ahead."

        /** The message for an Open-Meteo error answer (its `reason`). */
        public fun api(reason: String): String = "Wind forecast: $reason"
    }
}

/**
 * Open-Meteo's error answer, `{"error": true, "reason": "..."}`: the reason,
 * or null when [jsonText] is not one (unit-testable without HTTP).
 */
public fun parseOpenMeteoError(jsonText: String): String? {
    val root = runCatching { Json.parseToJsonElement(jsonText).jsonObject }.getOrNull() ?: return null
    val isError = (root["error"] as? kotlinx.serialization.json.JsonPrimitive)?.content == "true"
    if (!isError) return null
    return (root["reason"] as? kotlinx.serialization.json.JsonPrimitive)?.content ?: "unknown error"
}

/**
 * Ask Open-Meteo's pressure-level API for the hourly winds of the UTC days
 * [first] to [last].  Blocking: call off the main thread.
 */
public fun fetchOpenMeteo(lat: Double, lon: Double, first: LocalDate, last: LocalDate): WindAnswer {
    val speedVars = PRESSURE_LEVELS_HPA.joinToString(",") { "wind_speed_${it}hPa" }
    val dirVars = PRESSURE_LEVELS_HPA.joinToString(",") { "wind_direction_${it}hPa" }
    val url = "https://api.open-meteo.com/v1/forecast" +
        "?latitude=$lat&longitude=$lon" +
        "&hourly=$speedVars,$dirVars" +
        "&wind_speed_unit=kn" +
        "&start_date=$first&end_date=$last" +
        "&timezone=UTC"

    return runCatching {
        val conn = URL(url).openConnection() as HttpURLConnection
        conn.setRequestProperty("User-Agent", "TinkerRocket-DriftCast/1.0")
        conn.connectTimeout = 15_000
        conn.readTimeout = 15_000
        try {
            val ok = conn.responseCode == 200
            val body = (if (ok) conn.inputStream else conn.errorStream)
                ?.use { it.readBytes().decodeToString() }.orEmpty()
            val refused = parseOpenMeteoError(body)
            when {
                refused != null -> WindAnswer.Refused(refused)
                ok -> WindAnswer.Body(body)
                else -> WindAnswer.Failed(WindFetchResult.INVALID_RESPONSE)
            }
        } finally {
            conn.disconnect()
        }
    }.getOrElse { WindAnswer.Failed(WindFetchResult.NO_CONNECTION) }
}
