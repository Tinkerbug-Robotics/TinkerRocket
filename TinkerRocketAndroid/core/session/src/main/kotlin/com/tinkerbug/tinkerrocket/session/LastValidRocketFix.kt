package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData

/**
 * Fix-cache / roster key: (networkID, rocketID).  Rocket IDs are only unique
 * per network — two BS/rocket pairs on different networks may reuse an id
 * (#390).  Both are wire u8s (0..255); 0 means unset/unknown for either.
 * Port of iOS `RocketKey` (RocketRoster.swift).
 */
public data class RocketKey(
    val networkId: Int,
    val rocketId: Int,
)

/**
 * Latched copy of the most recent usable rocket GPS fix.  Issue #140: the BS
 * keeps BLE-streaming to the phone even when its LoRa link to the rocket goes
 * quiet or carries a packet with no fresh GPS — those packets arrive with
 * lat/lon = null, which would blank the map marker.  A separate latched fix
 * only advances on a usable solution, so the marker stays parked on the last
 * reported position until a better one arrives.
 *
 * Semantics-exact port of iOS `LastValidRocketFix.swift`.
 */
public data class LastValidRocketFix(
    val rocketId: Int,
    val latitude: Double,
    val longitude: Double,
    /** Satellites in the fix; 0 when it came from the base station's memory, which does not say. */
    val numSats: Int,
    /** When the rocket was heard with it ([heardAtMs]; injected clock, epoch millis). */
    val fixEpochMillis: Long,
    /**
     * Its receiver's own height, from a base station.  Over the rocket's own
     * Bluetooth the board sends a 0 there, which is no height: with both
     * connected the line under the arrow came and went (2026-12-30).
     */
    val altitude: Altitude? = null,
) {
    public data class Altitude(val aboveEllipsoidM: Double, val heardAtMs: Long)

    /**
     * With the altitude of the fix [before] it where it has none itself: a
     * rocket on Bluetooth and on the radio is heard by turns, and the height
     * under the arrow would come and go. Good for as long as a rocket is not
     * lost: it is then within reach of Bluetooth.
     */
    public fun keepingAltitude(before: LastValidRocketFix?): LastValidRocketFix {
        val last = before?.altitude
        if (altitude != null || last == null) return this
        return if (fixEpochMillis - last.heardAtMs <= RocketFreshness.LOST_AFTER_MS) copy(altitude = last) else this
    }

    public companion object {
        /**
         * A 3D GNSS solution needs four satellites; below this the position
         * can wander by hundreds of metres and isn't worth latching onto as
         * the rocket's "last known" location.  Tunable — lower if recovery
         * flights routinely produce sparser fixes.
         */
        public const val MIN_SATS_FOR_VALID_FIX: Int = 4

        /**
         * Build a fix from a freshly parsed telemetry packet if its GPS
         * fields look usable.  Returns null for packets missing GPS, sitting
         * at the (0, 0) origin, below the sat-count floor, or with no known
         * rocketID — those must not advance the cache.
         */
        public fun fromTelemetry(
            telemetry: TelemetryData,
            rocketId: Int,
            nowMillis: Long,
        ): LastValidRocketFix? {
            if (rocketId <= 0) return null
            val lat = telemetry.latitude ?: return null
            val lon = telemetry.longitude ?: return null
            if (lat == 0.0 && lon == 0.0) return null
            if (telemetry.numSats < MIN_SATS_FOR_VALID_FIX) return null
            val heardAtMs = telemetry.heardAtMs(nowMillis)
            return LastValidRocketFix(
                rocketId = rocketId,
                latitude = lat,
                longitude = lon,
                numSats = telemetry.numSats,
                fixEpochMillis = heardAtMs,
                altitude = telemetry.gnssAlt?.takeIf { (telemetry.sourceRocketId ?: 0) > 0 }
                    ?.let { Altitude(it.toDouble(), heardAtMs) },
            )
        }

        /**
         * The fix the base station remembers for a rocket whose own packet has
         * none ("fla", "flo", "fag"; #2157, `T05-S1`): a phone that connects
         * after the rocket lost its fix is told where it last was. Null when
         * the frame carries none.
         *
         * Only for the fix cache. It says nothing about where the rocket is in
         * THIS frame, so what records a flight frame by frame reads
         * [fromTelemetry] alone.
         */
        public fun keptByBaseStation(
            telemetry: TelemetryData,
            rocketId: Int,
            nowMillis: Long,
        ): LastValidRocketFix? {
            if (rocketId <= 0) return null
            val lat = telemetry.lastFixLat ?: return null
            val lon = telemetry.lastFixLon ?: return null
            val ageS = telemetry.lastFixAgeS ?: return null
            if (ageS < 0 || (lat == 0.0 && lon == 0.0)) return null
            return LastValidRocketFix(
                rocketId = rocketId, latitude = lat, longitude = lon, numSats = 0,
                fixEpochMillis = nowMillis - ageS * 1000L,
            )
        }

        /**
         * How much newer the base station's kept fix has to be to replace one
         * this phone heard itself. Its age comes in whole seconds, rounded
         * down, so the same fix reads up to a second newer than it is, and a
         * different part of a second on every frame.
         */
        public const val KEPT_FIX_MARGIN_MS: Long = 2_000
    }
}

/**
 * When the rocket was heard with this. The base station repeats a silent
 * rocket's last packet every second and says how old it is: without that, its
 * last fix would be "1 s ago" for as long as nobody hears it.
 */
public fun TelemetryData.heardAtMs(nowMs: Long): Long =
    if (dataStatus == TelemetryData.DataStatus.STALE) nowMs - dataAgeMs else nowMs
