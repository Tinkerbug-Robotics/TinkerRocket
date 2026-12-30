package com.tinkerbug.tinkerrocket.app

import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.DriftCast
import com.tinkerbug.tinkerrocket.session.HeadingMath
import android.Manifest
import android.app.Application
import android.content.Context
import android.content.pm.PackageManager
import android.hardware.GeomagneticField
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.hardware.display.DisplayManager
import android.os.Build
import android.os.Looper
import android.view.Display
import android.view.Surface
import androidx.core.content.ContextCompat
import com.google.android.gms.location.LocationCallback
import com.google.android.gms.location.LocationRequest
import com.google.android.gms.location.LocationResult
import com.google.android.gms.location.LocationServices
import com.google.android.gms.location.Priority
import com.tinkerbug.tinkerrocket.session.PhoneHeight
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

/**
 * Phone GPS + compass heading for direction/distance to the rocket — port
 * of iOS LocationManager.swift.  Same discipline: updates run ONLY between
 * start() and stop() (continuous published heading updates were a major
 * iOS memory-growth source), heading publishes on ≥1° change only.
 *
 * Heading: rotation-vector sensor (magnetic) + geomagnetic declination
 * from the last fix → true north, the iOS trueHeading analogue.
 * Altitude: MSL when the platform provides it (API 34+); otherwise the
 * GNSS ellipsoid altitude — the ~30 m geoid delta caveat is an open plan
 * decision (EGM96 table vs caveat text).
 *
 * Ref-counted: dashboard, map, and DriftCast each start/stop around their
 * own lifecycles.
 */
class PhoneLocationManager(private val app: Application) {

    /**
     * @param hAccM horizontal accuracy in metres, null when the platform
     *   doesn't report one — it rides the phone-fix push so the BS log can
     *   say how good the position it recorded actually was.
     */
    data class PhoneFix(
        val lat: Double,
        val lon: Double,
        val altMslM: Double?,
        val hAccM: Double? = null,
        /** When the fix was taken, wall clock ms (Location.time); #2031. */
        val timeMs: Long? = null,
        /** For the height of the rocket over the phone, which must not use [altMslM]. */
        val height: PhoneHeight? = null,
    )

    private val _location = MutableStateFlow<PhoneFix?>(null)
    val location: StateFlow<PhoneFix?> = _location.asStateFlow()

    /** True-north compass heading in degrees. */
    private val _headingDeg = MutableStateFlow(0.0)
    val headingDeg: StateFlow<Double> = _headingDeg.asStateFlow()

    private val fused = LocationServices.getFusedLocationProviderClient(app)
    private val sensors = app.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val displays = app.getSystemService(Context.DISPLAY_SERVICE) as DisplayManager
    private var refCount = 0
    private var isRunning = false
    private var declinationDeg = 0.0

    // Throttle state for reportFix().  Lives here rather than at the call
    // site so every caller shares one budget (iOS does the same).
    private var lastFixSentAtMs: Long? = null
    private var lastFixSentFrom: PhoneFix? = null

    /** Google's location service gives them; a test has none, and calls this. */
    internal fun onFix(fix: PhoneFix) {
        _location.value = fix
    }

    fun hasPermission(): Boolean =
        ContextCompat.checkSelfPermission(app, Manifest.permission.ACCESS_FINE_LOCATION) ==
            PackageManager.PERMISSION_GRANTED

    /**
     * #1616: the user answered the prompt with Approximate, which grants
     * COARSE without FINE.  The providers still wait for FINE: an approximate
     * fix can be about a kilometer out, too far to walk to the rocket by.
     * This only tells that answer apart from no answer, so the UI can ask
     * for precise instead of for permission.
     */
    fun hasApproximateOnly(): Boolean =
        !hasPermission() &&
            ContextCompat.checkSelfPermission(app, Manifest.permission.ACCESS_COARSE_LOCATION) ==
            PackageManager.PERMISSION_GRANTED

    private val locationCallback = object : LocationCallback() {
        override fun onLocationResult(result: LocationResult) {
            val loc = result.lastLocation ?: return
            val msl = when {
                Build.VERSION.SDK_INT >= 34 && loc.hasMslAltitude() -> loc.mslAltitudeMeters
                loc.hasAltitude() -> loc.altitude // ellipsoid (geoid caveat)
                else -> null
            }
            onFix(
                PhoneFix(
                    loc.latitude, loc.longitude, msl,
                    hAccM = if (loc.hasAccuracy()) loc.accuracy.toDouble() else null,
                    timeMs = loc.time.takeIf { it > 0 },
                    height = if (loc.hasAltitude() && loc.hasVerticalAccuracy()) {
                        PhoneHeight(loc.altitude, loc.verticalAccuracyMeters.toDouble())
                    } else {
                        null
                    },
                ),
            )
            declinationDeg = GeomagneticField(
                loc.latitude.toFloat(), loc.longitude.toFloat(),
                (msl ?: 0.0).toFloat(), loc.time,
            ).declination.toDouble()
        }
    }

    private val headingListener = object : SensorEventListener {
        private val rotation = FloatArray(9)
        private val orientation = FloatArray(3)
        override fun onSensorChanged(event: SensorEvent) {
            SensorManager.getRotationMatrixFromVector(rotation, event.values)
            SensorManager.getOrientation(rotation, orientation)
            // Of the phone's top edge; the arrow is drawn against the top of
            // the picture, which is another edge on a phone held sideways.
            val turned = displays.getDisplay(Display.DEFAULT_DISPLAY)?.rotation ?: Surface.ROTATION_0
            val magnetic = HeadingMath.screenHeading(Math.toDegrees(orientation[0].toDouble()), turned)
            // Math lives in HeadingMath (:core:session) so it is unit-tested —
            // the wrap cases can't be caught by looking at the arrow, since 359°
            // wrong and 1° wrong render identically (Checkpoint A Group 7).
            val trueHeading = HeadingMath.trueHeading(magnetic, declinationDeg)
            if (HeadingMath.shouldPublish(trueHeading, _headingDeg.value)) {
                _headingDeg.value = trueHeading
            }
        }

        override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit
    }

    /** Start GPS + compass updates (no-op without the runtime permission). */
    fun start() {
        if (refCount++ > 0) return
        if (!hasPermission()) return
        isRunning = true
        val request = LocationRequest.Builder(Priority.PRIORITY_HIGH_ACCURACY, 1000L)
            .setMinUpdateDistanceMeters(5f) // iOS distanceFilter = 5 m
            .build()
        runCatching {
            // #1615: lint's MissingPermission is wrong here.  hasPermission()
            // above has confirmed FINE (this call needs FINE or COARSE), and
            // runCatching catches a SecurityException, but lint only accepts
            // a check…Permission/enforce…Permission call in this function or
            // a catch of SecurityException itself.
            @Suppress("MissingPermission")
            fused.requestLocationUpdates(request, locationCallback, Looper.getMainLooper())
        }
        sensors.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)?.let { sensor ->
            sensors.registerListener(headingListener, sensor, SensorManager.SENSOR_DELAY_UI)
        }
    }

    fun stop() {
        if (refCount == 0 || --refCount > 0) return
        isRunning = false
        fused.removeLocationUpdates(locationCallback)
        sensors.unregisterListener(headingListener)
    }

    /**
     * Push the current fix to [session] as cmd 47, throttled.  Port of iOS
     * `LocationManager.reportFix(to:)`.
     *
     * The base station is wherever the phone is, and the BS has no GNSS of
     * its own, so this is the only way the range between the two ends ever
     * reaches a log file.  The BS writes the row only while a logging
     * session is open, so calling this off-session costs one BLE write and
     * nothing else — safe to call on every location update.
     */
    fun reportFix(session: DeviceSession) {
        val fix = _location.value ?: return
        val now = System.currentTimeMillis()
        val sentAt = lastFixSentAtMs
        val from = lastFixSentFrom
        if (sentAt != null && from != null) {
            val moved = DriftCast.haversineM(from.lat, from.lon, fix.lat, fix.lon)
            if (now - sentAt < FIX_MIN_INTERVAL_MS && moved < FIX_FORCE_DISTANCE_M) return
        }
        lastFixSentAtMs = now
        lastFixSentFrom = fix
        session.sendCommandFrame(
            Commands.setPhoneFix(fix.lat, fix.lon, fix.altMslM, fix.hAccM),
        )
    }

    /**
     * Drop the throttle so the next fix is pushed immediately.  Called on
     * (re)connect: the fix at the START of a log is the one that matters,
     * and a timestamp left over from the previous session could suppress it.
     */
    fun resetFixThrottle() {
        lastFixSentAtMs = null
        lastFixSentFrom = null
    }

    /** Re-arm after the user grants permission mid-session, here or in Settings. */
    fun restartIfHeld() {
        if (refCount > 0 && !isRunning && hasPermission()) {
            val held = refCount
            refCount = 0
            start() // arms the providers
            refCount = held
        }
    }

    companion object {
        /**
         * #1616: what every location prompt asks for, as one request.
         * Android's docs want COARSE beside FINE from 12 on: some 12 builds
         * ignore FINE alone, and apps targeting 12+ log an error for it.
         * With COARSE already granted, the same pair brings up Android's
         * prompt to change the access from approximate to precise.
         */
        val PERMISSIONS = arrayOf(
            Manifest.permission.ACCESS_FINE_LOCATION,
            Manifest.permission.ACCESS_COARSE_LOCATION,
        )

        /** iOS `fixMinInterval` — 30 s between pushes when standing still. */
        const val FIX_MIN_INTERVAL_MS: Long = 30_000

        /** iOS `fixForceDistance` — a move this far pushes regardless. */
        const val FIX_FORCE_DISTANCE_M: Double = 25.0
    }
}
