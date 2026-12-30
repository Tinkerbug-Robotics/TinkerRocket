package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlin.math.abs

/**
 * One rocket's frames, watched for a flight its flight computer missed: it is
 * in the air while its state still reads ON PAD (#2157 `GAP-B10`).  A flight
 * computer that has not detected the launch fires no charge (it services its
 * channels only in flight) and its board records nothing, and nothing on a
 * screen looked unusual.
 *
 * What the app can know of it, with today's firmware: the state in the rocket's
 * frames, and beside it the height the barometer reads above the pad with how
 * fast that changes, and the height by GNSS.  So it is seen only while one of
 * those still shows the climb, and in practice only through a base station: a
 * Bluetooth link is gone within a second or two of a launch.  No alarm proves
 * nothing: the faults that keep a launch from being detected can blind the
 * barometer too, and GNSS can drop out while the motor burns.
 *
 * iOS twin: MissedLaunch.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/voice_alerts.json ("missedLaunch").
 */
public class MissedLaunch {

    /** It was seen, and nothing has said since that the rocket launched or
     *  restarted. */
    public var isSeen: Boolean = false
        private set
    private var baroSinceMs: Long? = null
    private var padGnssM: Double? = null
    private var gnssHighFrames = 0
    private var gnssHighSinceMs = 0L

    /** @return true once, on the frame that makes it sure. */
    public fun note(t: TelemetryData, nowMs: Long): Boolean {
        // A frame that names no state says nothing either way.
        if (t.dataStatus != TelemetryData.DataStatus.LIVE || !t.stateReceived) return false
        // A flight the flight computer knows of, a simulated one, or a restart.
        if (t.simActive || t.launchFlag || t.landedFlag || (t.state != "READY" && t.state != "PRELAUNCH")) {
            isSeen = false
            baroSinceMs = null
            padGnssM = null
            gnssHighFrames = 0
            return false
        }
        if (isSeen) return false
        isSeen = byBarometer(t, nowMs) || byGnss(t, nowMs)
        return isSeen
    }

    private fun byBarometer(t: TelemetryData, nowMs: Long): Boolean {
        val height = t.pressureAlt
        val rate = t.altitudeRate
        if (height == null || rate == null || !(height >= MIN_HEIGHT_M) || !(abs(rate) >= MIN_RATE_MPS)) {
            baroSinceMs = null
            return false
        }
        val since = baroSinceMs
        if (since == null) {
            baroSinceMs = nowMs
            return false
        }
        return nowMs - since >= MIN_APART_MS
    }

    private fun byGnss(t: TelemetryData, nowMs: Long): Boolean {
        val height = t.gnssAlt?.toDouble()
        if (height == null || !height.isFinite() || t.numSats < MIN_SATS) {
            gnssHighFrames = 0
            return false
        }
        val pad = padGnssM
        if (pad == null) {
            padGnssM = height
            return false
        }
        if (height - pad < GNSS_GAIN_M) {
            gnssHighFrames = 0
            if (abs(height - pad) < PAD_BAND_M) padGnssM = pad + (height - pad) * PAD_FOLLOW
            return false
        }
        if (gnssHighFrames == 0) gnssHighSinceMs = nowMs
        gnssHighFrames++
        return gnssHighFrames >= GNSS_FRAMES && nowMs - gnssHighSinceMs >= GNSS_SPAN_MS
    }

    public companion object {
        /** The barometer: this high above the pad and moving this fast, up or
         *  down, on frames at least this far apart.  Carrying the rocket, a car
         *  on a hill and a gust in the airframe do none of this. */
        public const val MIN_HEIGHT_M: Float = 30f
        public const val MIN_RATE_MPS: Float = 15f
        public const val MIN_APART_MS: Long = 1_000

        /** GNSS: this far above the height it had on the pad, on this many
         *  frames in a row over this long, with this many satellites.  A fix that
         *  jumps does it for a frame or two. */
        public const val GNSS_GAIN_M: Double = 100.0
        public const val GNSS_FRAMES: Int = 3
        public const val GNSS_SPAN_MS: Long = 2_000
        public const val MIN_SATS: Int = 6

        /** The height on the pad follows the fix slowly while it stays this near. */
        private const val PAD_BAND_M = 30.0
        private const val PAD_FOLLOW = 0.05
    }
}
