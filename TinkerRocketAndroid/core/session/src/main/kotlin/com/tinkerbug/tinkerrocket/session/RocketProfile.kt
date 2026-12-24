package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AntennaOffset
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.buildJsonArray
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.double
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.util.UUID

/**
 * Per-rocket settings profile (#132) — port of iOS RocketProfile.swift.
 * Since docs/plans/rockets-and-devices.md it is one BOARD's settings set in
 * one [Rocket] ([rocketId], [lastUsedUnitID]); its recovery fields are kept
 * for the file format and the migration only (recovery lives on the rocket).
 * Its values can reach a board (the pending groups at connect, Send all), so
 * EVERY DEFAULT HERE MUST EQUAL the firmware config.h factory default — a
 * mismatch silently re-tunes the rocket.  Pinned by FirmwareDefaultsTest
 * against the config.h values.
 *
 * Stored JSON is SCHEMA-IDENTICAL to iOS Codable output (key names, Apple-
 * epoch dates as Double seconds since 2001-01-01, uppercase UUID strings,
 * nil fields omitted) so profiles could round-trip across platforms.
 */
/**
 * #1054: the wire widths the settings integers are encoded at. The screen used
 * to show 40000 for a Servo Hz field whose cmd-12 frame carried -25536, because
 * the encoder kept the low two bytes; the controls, the decoder and the encoder
 * now agree on these bounds. iOS's fields are natively Int16/UInt16, so these
 * ARE its bounds. (Top level rather than in RocketProfile's companion: a
 * classifier declared inside a companion is only reachable as
 * `RocketProfile.Companion.WireBounds`.)
 */
public object WireBounds {
    public val I16: IntRange = Short.MIN_VALUE.toInt()..Short.MAX_VALUE.toInt()
    public val U16: IntRange = 0..65535
}

public data class RocketProfile(
    // Identity / meta
    val id: UUID = UUID.randomUUID(),
    val name: String,
    val notes: String = "",
    val createdAtMs: Long,
    val updatedAtMs: Long,
    /**
     * The board this settings set is for (docs/plans/rockets-and-devices.md);
     * null = the rocket's starting settings.  No longer exclusive: one board
     * can have a set in each of several rockets, but at most one per rocket.
     */
    val lastUsedUnitID: String? = null,
    /** The [Rocket] this settings set belongs to; null only before migration. */
    val rocketId: UUID? = null,
    /**
     * Config groups edited offline (or owed after a move), raw
     * [ActiveRocketSyncer.ConfigGroup] names, sent at the board's next
     * connection in this rocket.  Kept as strings so a name this build does
     * not know round-trips untouched.
     */
    val pendingGroups: List<String> = emptyList(),
    /**
     * When settings were last read from or sent to the board, epoch ms; null
     * = never (the set holds only defaults, so a move into its rocket reads
     * the board rather than overwriting it).
     */
    val boardReadAtMs: Long? = null,

    // Rocket toggles
    val servoControlEnabled: Boolean = true,
    val gainScheduleEnabled: Boolean = true,
    val useAngleControl: Boolean = false,
    val rollDelayMs: Int = 0,
    /**
     * Control-authority speed gate (m/s).  Roll control and flight stabilization wait for
     * BOTH [rollDelayMs] and this airspeed.  0 = no speed gate, matching the
     * firmware default.
     */
    val rollMinSpeedMps: Float = 0f,
    val rateCapDps: Float = 60f,           // config::KP_ANGLE_RATE_CAP_DPS
    val kpAngle: Float = 2.0f,             // config::KP_ANGLE
    val flightStabilizationEnabled: Boolean = false,
    val pnNavGain: Float = 5.0f,           // config::PN_NAV_GAIN
    val pnMaxAccel: Float = 20.0f,         // config::PN_MAX_ACCEL_MPS2
    val pnAccelToFin: Float = 4.0f,        // config::PN_ACCEL_TO_FIN_DEG
    val pnMaxFinDeg: Float = 15.0f,        // config::PN_MAX_FIN_DEG
    val pnMinSpeed: Float = 15.0f,         // config::PN_MIN_SPEED_MPS
    val pnCoastDelayMs: Int = 0,           // config::PN_COAST_DELAY_MS
    val pnTargetAltM: Float = 600.0f,      // config::PN_TARGET_ALT_M
    val pnTargetMode: Int = 0,             // GUIDE_TARGET_OVERHEAD
    val pnTargetE: Float = 0f,
    val pnTargetN: Float = 0f,
    val pnKpPos: Float = 0.8f,             // config::PN_KP_POS_PER_S2
    val pnKdVel: Float = 1.5f,             // config::PN_KD_VEL_PER_S
    val pnFlightStabilizationLaw: Int = 0,            // config::FLIGHT_STABILIZATION_LAW_DEFAULT
    // Flight stabilization latches off for the rest of the flight past this tilt from
    // vertical: boost before burnout, coast after (cmd 65's tail).
    val pnTiltLimitBoostDeg: Float = 15f,  // config::FLIGHT_STABILIZATION_TILT_LIMIT_BOOST_DEG
    val pnTiltLimitCoastDeg: Float = 20f,  // config::FLIGHT_STABILIZATION_TILT_LIMIT_COAST_DEG
    val cameraType: Int = 2,               // config::CAMERA_TYPE (RunCam)
    // #1095 item 2: pad auto-detect (IMU_ORIENT_AUTO), in lockstep with the
    // iOS RocketProfile default and config::BOARD_TO_ROCKET_ORIENT on both
    // firmwares (docs/protocol-change-checklist.md — a mismatch silently
    // re-tunes the rocket on connect). Pad gravity resolves the NOSE AXIS
    // only; rotation ABOUT the nose is unobservable from a vector parallel to
    // it, so auto leaves the roll clocking to the snap. A manual code 0..23
    // fixes both and is required when roll control or flight stabilization must know which
    // way the control surfaces point -- and servoControlEnabled defaults to
    // true, so a rocket flown on defaults IS roll-controlled.
    val imuOrientSetting: Int = 0xFF,      // IMU_ORIENT_AUTO (pad auto-detect)
    // #1046: RocketComputerTypes.h IMU_RATE_DYNAMIC ("4k Dynamic") — the 3840
    // Hz-to-deployment then 960 Hz schedule the firmware and iOS both default
    // to (IMU_RATE_DYNAMIC_8K, 1, is "8k Dynamic"). This said a
    // fixed 1920 Hz, so a fresh Android profile pushed a rate no other side of
    // the six-way lockstep would have chosen, and the decode fallback below
    // turned a missing/off-whitelist stored value into 1920 as well.
    val imuRateHz: Int = 0,
    // GNSS log, cmd 79: GNSS_LOG_DETAILED (all of a mosaic-G5's data in the
    // log, the IMU at most 4k, the default) or GNSS_LOG_REDUCED (its position
    // at 20 Hz and raw measurements once a second, the 8k rates open). The
    // receiver's own microSD card keeps everything either way; no other
    // receiver has data this changes.
    val gnssLogSetting: Int = GNSS_LOG_DETAILED,
    // GNSS antenna offset, cmd 81 (iOS antennaOffsetKnown / antennaX-Y-ZMm):
    // from the flight computer's IMU to the GNSS antenna's phase center, mm
    // along the BOARD's own axes (+X forward, +Y left, +Z up out of the
    // component side). The flight computer rotates it into the rocket frame
    // with its own mounting setting. Unknown (the default) is today's
    // behavior: the filter allows for an antenna up to 30 cm away. Unknown
    // always stores zeros, as it goes on the wire. Only the raw-GNSS
    // navigation filter uses it (a mosaic-G5, a PX1105R / PX100 or the GNSS
    // board).
    val antennaOffsetKnown: Boolean = false,
    val antennaXMm: Int = 0,
    val antennaYMm: Int = 0,
    val antennaZMm: Int = 0,

    // Servo (#561: bias defaults 0 — a generic default must not carry trim)
    val servoBias1: Int = 0,
    val servoBias2: Int = 0,
    val servoBias3: Int = 0,
    val servoBias4: Int = 0,
    val servoHz: Int = 333,                // config::SERVO_HZ
    val servoMinUs: Int = 1000,            // config::SERVO_MIN_US
    val servoMaxUs: Int = 2000,            // config::SERVO_MAX_US
    /** #449: total fin travel between the endpoints — fin angles are DERIVED. */
    val finTravelDeg: Float = 120.0f,

    // Fin layout (defaults reproduce the firmware "+" mix)
    val finRingMode: Int = 0,
    val finServoAtSlot: List<Int> = listOf(1, 2, 3, 4),
    val finReverse: List<Boolean> = listOf(false, false, false, false),
    val finRollReverse: List<Boolean> = listOf(false, false, false, false),

    // PID (config::KP/KI/KD/MIN_CMD/MAX_CMD/INTEGRAL_SEP_THRESHOLD_DPS)
    val pidKp: Float = 0.12f,
    val pidKi: Float = 0.01f,
    val pidKd: Float = 0.0f,
    val pidMinCmd: Float = -20.0f,
    val pidMaxCmd: Float = 20.0f,
    val integralSepThreshold: Float = 200f,

    // Roll profile
    val rollWaypoints: List<ProfileRollWaypoint> = emptyList(),

    // Pyro (auto-pushed; ARMING stays a separate explicit action)
    val pyro1Enabled: Boolean = false,
    val pyro1TriggerMode: Int = 0,
    val pyro1TriggerValue: Float = 1.0f,
    val pyro2Enabled: Boolean = false,
    val pyro2TriggerMode: Int = 0,
    val pyro2TriggerValue: Float = 100.0f,
    val pyro3Enabled: Boolean = false,
    val pyro3TriggerMode: Int = 0,
    val pyro3TriggerValue: Float = 0.0f,
    val pyro4Enabled: Boolean = false,
    val pyro4TriggerMode: Int = 0,
    val pyro4TriggerValue: Float = 0.0f,
    // Each channel's ascent settings (cmd 34's tail), for an ascent channel
    // (time after launch / burnout: staging, air start): two tilt limits,
    // whole degrees from vertical, and two floors.  Sent for every channel,
    // read by the rocket only for an ascent mode.
    // The max tilt when it fires: over it when the delay runs out, the
    // channel never fires that flight.  1-45 accepted.
    val pyro1MaxTiltDeg: Int = PyroTriggerRule.DEFAULT_MAX_TILT_DEG,
    val pyro2MaxTiltDeg: Int = PyroTriggerRule.DEFAULT_MAX_TILT_DEG,
    val pyro3MaxTiltDeg: Int = PyroTriggerRule.DEFAULT_MAX_TILT_DEG,
    val pyro4MaxTiltDeg: Int = PyroTriggerRule.DEFAULT_MAX_TILT_DEG,
    // The max tilt since launch, latched: once the nose passes it after
    // launch, the channel never fires that flight.  From the channel's max
    // tilt when it fires up to 90 accepted.
    val pyro1MaxTiltEverDeg: Int = PyroTriggerRule.DEFAULT_MAX_TILT_EVER_DEG,
    val pyro2MaxTiltEverDeg: Int = PyroTriggerRule.DEFAULT_MAX_TILT_EVER_DEG,
    val pyro3MaxTiltEverDeg: Int = PyroTriggerRule.DEFAULT_MAX_TILT_EVER_DEG,
    val pyro4MaxTiltEverDeg: Int = PyroTriggerRule.DEFAULT_MAX_TILT_EVER_DEG,
    // The floors, read when the delay runs out: under either, the channel
    // never fires that flight.  Min height above the pad, meters, 3-10000
    // accepted; min climb rate, m/s, 3-1000 accepted.  Canonical units,
    // shown in the display unit.
    val pyro1MinHeightM: Float = PyroTriggerRule.DEFAULT_ASCENT_MIN_HEIGHT_M,
    val pyro2MinHeightM: Float = PyroTriggerRule.DEFAULT_ASCENT_MIN_HEIGHT_M,
    val pyro3MinHeightM: Float = PyroTriggerRule.DEFAULT_ASCENT_MIN_HEIGHT_M,
    val pyro4MinHeightM: Float = PyroTriggerRule.DEFAULT_ASCENT_MIN_HEIGHT_M,
    val pyro1MinClimbMps: Float = PyroTriggerRule.DEFAULT_ASCENT_MIN_CLIMB_MPS,
    val pyro2MinClimbMps: Float = PyroTriggerRule.DEFAULT_ASCENT_MIN_CLIMB_MPS,
    val pyro3MinClimbMps: Float = PyroTriggerRule.DEFAULT_ASCENT_MIN_CLIMB_MPS,
    val pyro4MinClimbMps: Float = PyroTriggerRule.DEFAULT_ASCENT_MIN_CLIMB_MPS,
    // "Delay until predicted tilt", off by default: when on, the channel's
    // delay is the earliest it fires, and from then it waits until the tilt
    // predicted 3 s ahead reaches the predicted tilt (whole degrees, 1 to the
    // channel's max tilt when it fires), or until the max delay (seconds, on
    // the delay's clock, from the delay to 60), whichever comes first.  The
    // two values are kept while it is off (switched back on, they return);
    // the rocket gets them only while it is on.
    val pyro1UntilTiltOn: Boolean = false,
    val pyro2UntilTiltOn: Boolean = false,
    val pyro3UntilTiltOn: Boolean = false,
    val pyro4UntilTiltOn: Boolean = false,
    val pyro1UntilTiltDeg: Int = PyroTriggerRule.DEFAULT_UNTIL_TILT_DEG,
    val pyro2UntilTiltDeg: Int = PyroTriggerRule.DEFAULT_UNTIL_TILT_DEG,
    val pyro3UntilTiltDeg: Int = PyroTriggerRule.DEFAULT_UNTIL_TILT_DEG,
    val pyro4UntilTiltDeg: Int = PyroTriggerRule.DEFAULT_UNTIL_TILT_DEG,
    val pyro1UntilMaxDelayS: Float = PyroTriggerRule.DEFAULT_UNTIL_MAX_DELAY_S,
    val pyro2UntilMaxDelayS: Float = PyroTriggerRule.DEFAULT_UNTIL_MAX_DELAY_S,
    val pyro3UntilMaxDelayS: Float = PyroTriggerRule.DEFAULT_UNTIL_MAX_DELAY_S,
    val pyro4UntilMaxDelayS: Float = PyroTriggerRule.DEFAULT_UNTIL_MAX_DELAY_S,

    // Recovery (#156)
    val drogueRateFps: Double = 60.0,
    val mainRateFps: Double = 12.0,
    val mainDeployAltAglFt: Double = 700.0,
    // ballisticDragK was dropped 2026-11-27: the live coast uses
    // LandingCast.COAST_DRAG_K (docs/plans/rockets-and-devices.md).

    // Calibration (board-specific)
    val magCal: MagCalData? = null,
    val sensorCal: SensorCalData? = null,
) {
    /** #449 derived fin calibration — endpoint angles are ±travel/2, always. */
    public val finMinDeg: Float get() = -finTravelDeg / 2.0f
    public val finMaxDeg: Float get() = finTravelDeg / 2.0f

    /** The four antenna fields as one value (unknown reads as zeros). */
    public val antennaOffset: AntennaOffset
        get() = AntennaOffset.of(antennaOffsetKnown, antennaXMm, antennaYMm, antennaZMm)

    /** This profile holding [offset]; unknown stores zeros. */
    public fun withAntennaOffset(offset: AntennaOffset): RocketProfile {
        val o = AntennaOffset.of(offset.known, offset.xMm, offset.yMm, offset.zMm)
        return copy(antennaOffsetKnown = o.known, antennaXMm = o.xMm, antennaYMm = o.yMm, antennaZMm = o.zMm)
    }

    /** [pendingGroups] this build knows, in wire order. */
    public val pendingConfigGroups: List<ActiveRocketSyncer.ConfigGroup>
        get() = ActiveRocketSyncer.ConfigGroup.entries.filter { it.storedName in pendingGroups }

    public val controlModeLabel: String
        get() = when {
            flightStabilizationEnabled -> "Flight Stabilization"
            useAngleControl -> "Track Profile"
            else -> "Null Roll"
        }

    public companion object {
        /** Standard hobby servo: 120° across a 1000 µs span. */
        public const val STANDARD_FIN_DEG_PER_US: Float = 120.0f / 1000.0f

        /** `IMU_ORIENT_AUTO` (RocketComputerTypes.h): pad auto-detect. */
        public const val IMU_ORIENT_AUTO: Int = 0xFF

        /** `IMU_RATE_DYNAMIC` (RocketComputerTypes.h): "4k Dynamic", 3840 Hz
         *  to deployment then 960. */
        public const val IMU_RATE_DYNAMIC: Int = 0

        /** `IMU_RATE_DYNAMIC_8K` (#1485): "8k Dynamic", 7680 Hz to deployment
         *  then 960. */
        public const val IMU_RATE_DYNAMIC_8K: Int = 1

        /** What a rocket flies when it doesn't say (no `irmax`): every board
         *  before the 8k rates topped out here. */
        public const val IMU_RATE_BASELINE_MAX_HZ: Int = 3840

        /** `GNSS_LOG_DETAILED` / `GNSS_LOG_REDUCED` in RocketComputerTypes.h. */
        public const val GNSS_LOG_DETAILED: Int = 0
        public const val GNSS_LOG_REDUCED: Int = 1

        /** Every logging-rate setting: the two dynamic modes, then the
         *  whitelisted ISM6HG256 ODR steps. */
        public val IMU_RATES_HZ: List<Int> =
            listOf(IMU_RATE_DYNAMIC, IMU_RATE_DYNAMIC_8K, 960, 1920, 3840, 7680)

        /** The fastest rate a setting ever runs (a dynamic mode's boost
         *  rate) — what a rocket's `irmax` has to cover. 0 for a value that
         *  is not a setting. `imuRatePeakHz()` in RocketComputerTypes.h. */
        public fun imuRatePeakHz(setting: Int): Int = when (setting) {
            IMU_RATE_DYNAMIC -> 3840
            IMU_RATE_DYNAMIC_8K -> 7680
            in IMU_RATES_HZ -> setting
            else -> 0
        }

        public fun standardFinTravelDeg(minUs: Int, maxUs: Int): Float =
            (maxUs - minUs) * STANDARD_FIN_DEG_PER_US

        public fun makeDefault(name: String, nowMs: Long): RocketProfile =
            RocketProfile(name = name, createdAtMs = nowMs, updatedAtMs = nowMs)
    }
}

public data class ProfileRollWaypoint(
    val id: UUID = UUID.randomUUID(),
    val timeSeconds: Float,
    val angleDeg: Float,
    /** Legacy wire field — always sent as 0 (.angle); kept for old profiles. */
    val mode: Int = 0,
)

public data class MagCalData(
    val offsetX: Int,
    val offsetY: Int,
    val offsetZ: Int,
    val fieldRuT: Float,
    val residualUT: Float,
    val calibratedOnUnitID: String,
    val calibratedAtMs: Long,
)

public data class SensorCalData(
    val gyroX: Int,
    val gyroY: Int,
    val gyroZ: Int,
    val hgX: Float,
    val hgY: Float,
    val hgZ: Float,
    val calibratedOnUnitID: String,
    val calibratedAtMs: Long,
)

/**
 * iOS-schema-identical JSON codec.  Decode-with-defaults for EVERY field
 * (a missing key never fails the profile — the iOS custom decoder rule that
 * keeps old saved profiles loading), with the #449 exclusion: the legacy
 * `finMinDeg`/`finMaxDeg` keys are DELIBERATELY NOT READ — reading them
 * back would resurrect the 2×-off fin calibration; travel is seeded from
 * the pulse endpoints on the standard-servo line instead.
 */
public object RocketProfileCodec {

    private const val APPLE_EPOCH_OFFSET_S = 978307200.0  // 2001-01-01T00:00:00Z

    private fun appleDate(ms: Long): JsonPrimitive =
        JsonPrimitive(ms / 1000.0 - APPLE_EPOCH_OFFSET_S)

    private fun JsonObject.dateMs(key: String, default: Long): Long =
        (this[key] as? JsonPrimitive)?.doubleOrNull
            ?.let { ((it + APPLE_EPOCH_OFFSET_S) * 1000.0).toLong() } ?: default

    public fun encode(p: RocketProfile): String = buildJsonObject {
        put("id", JsonPrimitive(p.id.toString().uppercase()))
        put("name", JsonPrimitive(p.name))
        put("notes", JsonPrimitive(p.notes))
        put("createdAt", appleDate(p.createdAtMs))
        put("updatedAt", appleDate(p.updatedAtMs))
        p.lastUsedUnitID?.let { put("lastUsedUnitID", JsonPrimitive(it)) }
        p.rocketId?.let { put("rocketId", JsonPrimitive(it.toString().uppercase())) }
        put("pendingGroups", buildJsonArray { p.pendingGroups.forEach { add(JsonPrimitive(it)) } })
        p.boardReadAtMs?.let { put("boardReadAt", appleDate(it)) }
        put("servoControlEnabled", JsonPrimitive(p.servoControlEnabled))
        put("gainScheduleEnabled", JsonPrimitive(p.gainScheduleEnabled))
        put("useAngleControl", JsonPrimitive(p.useAngleControl))
        put("rollDelayMs", JsonPrimitive(p.rollDelayMs))
        put("rollMinSpeedMps", JsonPrimitive(p.rollMinSpeedMps))
        put("rateCapDps", JsonPrimitive(p.rateCapDps))
        put("kpAngle", JsonPrimitive(p.kpAngle))
        put("guidanceEnabled", JsonPrimitive(p.flightStabilizationEnabled))
        put("pnNavGain", JsonPrimitive(p.pnNavGain))
        put("pnMaxAccel", JsonPrimitive(p.pnMaxAccel))
        put("pnAccelToFin", JsonPrimitive(p.pnAccelToFin))
        put("pnMaxFinDeg", JsonPrimitive(p.pnMaxFinDeg))
        put("pnMinSpeed", JsonPrimitive(p.pnMinSpeed))
        put("pnCoastDelayMs", JsonPrimitive(p.pnCoastDelayMs))
        put("pnTargetAltM", JsonPrimitive(p.pnTargetAltM))
        put("pnTargetMode", JsonPrimitive(p.pnTargetMode))
        put("pnTargetE", JsonPrimitive(p.pnTargetE))
        put("pnTargetN", JsonPrimitive(p.pnTargetN))
        put("pnKpPos", JsonPrimitive(p.pnKpPos))
        put("pnKdVel", JsonPrimitive(p.pnKdVel))
        put("pnGuidanceLaw", JsonPrimitive(p.pnFlightStabilizationLaw))
        put("pnTiltLimitBoostDeg", JsonPrimitive(p.pnTiltLimitBoostDeg))
        put("pnTiltLimitCoastDeg", JsonPrimitive(p.pnTiltLimitCoastDeg))
        put("cameraType", JsonPrimitive(p.cameraType))
        put("imuOrientSetting", JsonPrimitive(p.imuOrientSetting))
        put("imuRateHz", JsonPrimitive(p.imuRateHz))
        put("gnssLogSetting", JsonPrimitive(p.gnssLogSetting))
        put("antennaOffsetKnown", JsonPrimitive(p.antennaOffsetKnown))
        put("antennaXMm", JsonPrimitive(p.antennaXMm))
        put("antennaYMm", JsonPrimitive(p.antennaYMm))
        put("antennaZMm", JsonPrimitive(p.antennaZMm))
        put("servoBias1", JsonPrimitive(p.servoBias1))
        put("servoBias2", JsonPrimitive(p.servoBias2))
        put("servoBias3", JsonPrimitive(p.servoBias3))
        put("servoBias4", JsonPrimitive(p.servoBias4))
        put("servoHz", JsonPrimitive(p.servoHz))
        put("servoMinUs", JsonPrimitive(p.servoMinUs))
        put("servoMaxUs", JsonPrimitive(p.servoMaxUs))
        put("finTravelDeg", JsonPrimitive(p.finTravelDeg))
        put("finRingMode", JsonPrimitive(p.finRingMode))
        put("finServoAtSlot", buildJsonArray { p.finServoAtSlot.forEach { add(JsonPrimitive(it)) } })
        put("finReverse", buildJsonArray { p.finReverse.forEach { add(JsonPrimitive(it)) } })
        put("finRollReverse", buildJsonArray { p.finRollReverse.forEach { add(JsonPrimitive(it)) } })
        put("pidKp", JsonPrimitive(p.pidKp))
        put("pidKi", JsonPrimitive(p.pidKi))
        put("pidKd", JsonPrimitive(p.pidKd))
        put("pidMinCmd", JsonPrimitive(p.pidMinCmd))
        put("pidMaxCmd", JsonPrimitive(p.pidMaxCmd))
        put("integralSepThreshold", JsonPrimitive(p.integralSepThreshold))
        put(
            "rollWaypoints",
            buildJsonArray {
                p.rollWaypoints.forEach { wp ->
                    add(
                        buildJsonObject {
                            put("id", JsonPrimitive(wp.id.toString().uppercase()))
                            put("timeSeconds", JsonPrimitive(wp.timeSeconds))
                            put("angleDeg", JsonPrimitive(wp.angleDeg))
                            put("mode", JsonPrimitive(wp.mode))
                        },
                    )
                }
            },
        )
        put("pyro1Enabled", JsonPrimitive(p.pyro1Enabled))
        put("pyro1TriggerMode", JsonPrimitive(p.pyro1TriggerMode))
        put("pyro1TriggerValue", JsonPrimitive(p.pyro1TriggerValue))
        put("pyro2Enabled", JsonPrimitive(p.pyro2Enabled))
        put("pyro2TriggerMode", JsonPrimitive(p.pyro2TriggerMode))
        put("pyro2TriggerValue", JsonPrimitive(p.pyro2TriggerValue))
        put("pyro3Enabled", JsonPrimitive(p.pyro3Enabled))
        put("pyro3TriggerMode", JsonPrimitive(p.pyro3TriggerMode))
        put("pyro3TriggerValue", JsonPrimitive(p.pyro3TriggerValue))
        put("pyro4Enabled", JsonPrimitive(p.pyro4Enabled))
        put("pyro4TriggerMode", JsonPrimitive(p.pyro4TriggerMode))
        put("pyro4TriggerValue", JsonPrimitive(p.pyro4TriggerValue))
        put("pyro1MaxTiltDeg", JsonPrimitive(p.pyro1MaxTiltDeg))
        put("pyro2MaxTiltDeg", JsonPrimitive(p.pyro2MaxTiltDeg))
        put("pyro3MaxTiltDeg", JsonPrimitive(p.pyro3MaxTiltDeg))
        put("pyro4MaxTiltDeg", JsonPrimitive(p.pyro4MaxTiltDeg))
        put("pyro1MaxTiltEverDeg", JsonPrimitive(p.pyro1MaxTiltEverDeg))
        put("pyro2MaxTiltEverDeg", JsonPrimitive(p.pyro2MaxTiltEverDeg))
        put("pyro3MaxTiltEverDeg", JsonPrimitive(p.pyro3MaxTiltEverDeg))
        put("pyro4MaxTiltEverDeg", JsonPrimitive(p.pyro4MaxTiltEverDeg))
        put("pyro1MinHeightM", JsonPrimitive(p.pyro1MinHeightM))
        put("pyro2MinHeightM", JsonPrimitive(p.pyro2MinHeightM))
        put("pyro3MinHeightM", JsonPrimitive(p.pyro3MinHeightM))
        put("pyro4MinHeightM", JsonPrimitive(p.pyro4MinHeightM))
        put("pyro1MinClimbMps", JsonPrimitive(p.pyro1MinClimbMps))
        put("pyro2MinClimbMps", JsonPrimitive(p.pyro2MinClimbMps))
        put("pyro3MinClimbMps", JsonPrimitive(p.pyro3MinClimbMps))
        put("pyro4MinClimbMps", JsonPrimitive(p.pyro4MinClimbMps))
        put("pyro1UntilTiltOn", JsonPrimitive(p.pyro1UntilTiltOn))
        put("pyro2UntilTiltOn", JsonPrimitive(p.pyro2UntilTiltOn))
        put("pyro3UntilTiltOn", JsonPrimitive(p.pyro3UntilTiltOn))
        put("pyro4UntilTiltOn", JsonPrimitive(p.pyro4UntilTiltOn))
        put("pyro1UntilTiltDeg", JsonPrimitive(p.pyro1UntilTiltDeg))
        put("pyro2UntilTiltDeg", JsonPrimitive(p.pyro2UntilTiltDeg))
        put("pyro3UntilTiltDeg", JsonPrimitive(p.pyro3UntilTiltDeg))
        put("pyro4UntilTiltDeg", JsonPrimitive(p.pyro4UntilTiltDeg))
        put("pyro1UntilMaxDelayS", JsonPrimitive(p.pyro1UntilMaxDelayS))
        put("pyro2UntilMaxDelayS", JsonPrimitive(p.pyro2UntilMaxDelayS))
        put("pyro3UntilMaxDelayS", JsonPrimitive(p.pyro3UntilMaxDelayS))
        put("pyro4UntilMaxDelayS", JsonPrimitive(p.pyro4UntilMaxDelayS))
        put("drogueRateFps", JsonPrimitive(p.drogueRateFps))
        put("mainRateFps", JsonPrimitive(p.mainRateFps))
        put("mainDeployAltAglFt", JsonPrimitive(p.mainDeployAltAglFt))
        p.magCal?.let { cal ->
            put(
                "magCal",
                buildJsonObject {
                    put("offsetX", JsonPrimitive(cal.offsetX))
                    put("offsetY", JsonPrimitive(cal.offsetY))
                    put("offsetZ", JsonPrimitive(cal.offsetZ))
                    put("fieldR_uT", JsonPrimitive(cal.fieldRuT))
                    put("residualUT", JsonPrimitive(cal.residualUT))
                    put("calibratedOnUnitID", JsonPrimitive(cal.calibratedOnUnitID))
                    put("calibratedAt", appleDate(cal.calibratedAtMs))
                },
            )
        }
        p.sensorCal?.let { cal ->
            put(
                "sensorCal",
                buildJsonObject {
                    put("gyroX", JsonPrimitive(cal.gyroX))
                    put("gyroY", JsonPrimitive(cal.gyroY))
                    put("gyroZ", JsonPrimitive(cal.gyroZ))
                    put("hgX", JsonPrimitive(cal.hgX))
                    put("hgY", JsonPrimitive(cal.hgY))
                    put("hgZ", JsonPrimitive(cal.hgZ))
                    put("calibratedOnUnitID", JsonPrimitive(cal.calibratedOnUnitID))
                    put("calibratedAt", appleDate(cal.calibratedAtMs))
                },
            )
        }
    }.toString()

    /** Returns null only on unparseable JSON or a missing `name` (iOS parity). */
    public fun decode(text: String, nowMs: Long): RocketProfile? {
        val o = runCatching { Json.parseToJsonElement(text).jsonObject }.getOrNull() ?: return null
        val d = RocketProfile(name = "", createdAtMs = nowMs, updatedAtMs = nowMs)
        val name = o.str("name") ?: return null

        fun uuid(key: String): UUID? =
            o.str(key)?.let { runCatching { UUID.fromString(it) }.getOrNull() }

        // #1054: these five reach the wire as i16/u16. The controls clamp on
        // entry now, but a profile written before that (or hand-edited /
        // imported JSON) can still carry a value the encoder would have to
        // narrow — clamp on the way in so the profile can never hold a value
        // the rocket cannot be told, which is what Commands.u16/i16 now
        // require. Same widths iOS's Int16/UInt16(clamping:) uses.
        val servoMinUs = (o.int("servoMinUs") ?: d.servoMinUs).coerceIn(WireBounds.I16)
        val servoMaxUs = (o.int("servoMaxUs") ?: d.servoMaxUs).coerceIn(WireBounds.I16)
        val finSlots = o.intList("finServoAtSlot") ?: d.finServoAtSlot
        val finRev = o.boolList("finReverse") ?: d.finReverse
        val finRollRev = o.boolList("finRollReverse") ?: d.finRollReverse
        // The antenna offset reads as one value: a profile from before the
        // setting, or one holding anything the firmware would refuse (a
        // component outside ±2000 mm, a wrong type, a missing key), reads as
        // Unknown — iOS's decoder does the same.
        val antenna = if (o.bool("antennaOffsetKnown") == true) {
            AntennaOffset.fromWire(
                1L,
                o.int("antennaXMm")?.toLong(),
                o.int("antennaYMm")?.toLong(),
                o.int("antennaZMm")?.toLong(),
            )
        } else {
            null
        } ?: AntennaOffset.UNKNOWN

        return RocketProfile(
            id = uuid("id") ?: UUID.randomUUID(),
            name = name,
            notes = o.str("notes") ?: d.notes,
            createdAtMs = o.dateMs("createdAt", d.createdAtMs),
            updatedAtMs = o.dateMs("updatedAt", d.updatedAtMs),
            lastUsedUnitID = o.str("lastUsedUnitID"),
            rocketId = uuid("rocketId"),
            pendingGroups = (o["pendingGroups"] as? JsonArray)
                ?.mapNotNull { (it as? JsonPrimitive)?.takeIf { p -> p.isString }?.content }
                ?.distinct()
                ?: d.pendingGroups,
            boardReadAtMs = (o["boardReadAt"] as? JsonPrimitive)?.doubleOrNull
                ?.let { ((it + APPLE_EPOCH_OFFSET_S) * 1000.0).toLong() },
            servoControlEnabled = o.bool("servoControlEnabled") ?: d.servoControlEnabled,
            gainScheduleEnabled = o.bool("gainScheduleEnabled") ?: d.gainScheduleEnabled,
            useAngleControl = o.bool("useAngleControl") ?: d.useAngleControl,
            rollDelayMs = (o.int("rollDelayMs") ?: d.rollDelayMs).coerceIn(WireBounds.U16),
            rollMinSpeedMps = o.float("rollMinSpeedMps") ?: d.rollMinSpeedMps,
            rateCapDps = o.float("rateCapDps") ?: d.rateCapDps,
            kpAngle = o.float("kpAngle") ?: d.kpAngle,
            flightStabilizationEnabled = o.bool("guidanceEnabled") ?: d.flightStabilizationEnabled,
            pnNavGain = o.float("pnNavGain") ?: d.pnNavGain,
            pnMaxAccel = o.float("pnMaxAccel") ?: d.pnMaxAccel,
            pnAccelToFin = o.float("pnAccelToFin") ?: d.pnAccelToFin,
            pnMaxFinDeg = o.float("pnMaxFinDeg") ?: d.pnMaxFinDeg,
            pnMinSpeed = o.float("pnMinSpeed") ?: d.pnMinSpeed,
            pnCoastDelayMs = (o.int("pnCoastDelayMs") ?: d.pnCoastDelayMs).coerceIn(WireBounds.U16),
            pnTargetAltM = o.float("pnTargetAltM") ?: d.pnTargetAltM,
            pnTargetMode = o.int("pnTargetMode") ?: d.pnTargetMode,
            pnTargetE = o.float("pnTargetE") ?: d.pnTargetE,
            pnTargetN = o.float("pnTargetN") ?: d.pnTargetN,
            pnKpPos = o.float("pnKpPos") ?: d.pnKpPos,
            pnKdVel = o.float("pnKdVel") ?: d.pnKdVel,
            pnFlightStabilizationLaw = o.int("pnGuidanceLaw") ?: d.pnFlightStabilizationLaw,
            pnTiltLimitBoostDeg = o.float("pnTiltLimitBoostDeg") ?: d.pnTiltLimitBoostDeg,
            pnTiltLimitCoastDeg = o.float("pnTiltLimitCoastDeg") ?: d.pnTiltLimitCoastDeg,
            // Normalize enum-ish ints on load.  Older builds edited these as
            // free-typed numbers, so a stored value can sit outside the range
            // the firmware defines; the pickers that replaced those fields
            // would then SHOW a valid choice while the syncer pushed the
            // stored one.  Clamping here fixes display and wire together
            // (iOS clamps on write via UInt8(clamping:)).
            cameraType = (o.int("cameraType") ?: d.cameraType).coerceIn(0, 2),
            // #1095 item 2: an out-of-range stored value falls back to the
            // DECLARED default, not a hardcoded 0. It was 0 while 0 was also
            // the default; now that the default is IMU_ORIENT_AUTO, a hardcoded
            // 0 would quietly hand back manual identity and put this field out
            // of lockstep with config.h and iOS on exactly the corrupt-record
            // path nobody tests.
            imuOrientSetting = (o.int("imuOrientSetting") ?: d.imuOrientSetting)
                .let {
                    if (it == RocketProfile.IMU_ORIENT_AUTO || it in 0..23) it
                    else d.imuOrientSetting
                },
            imuRateHz = (o.int("imuRateHz") ?: d.imuRateHz)
                .let { if (it in RocketProfile.IMU_RATES_HZ) it else d.imuRateHz },
            // Neither setting reads as the default, as the firmware reads its NVS.
            gnssLogSetting = (o.int("gnssLogSetting") ?: d.gnssLogSetting)
                .let { if (it == RocketProfile.GNSS_LOG_DETAILED || it == RocketProfile.GNSS_LOG_REDUCED) it else d.gnssLogSetting },
            antennaOffsetKnown = antenna.known,
            antennaXMm = antenna.xMm,
            antennaYMm = antenna.yMm,
            antennaZMm = antenna.zMm,
            servoBias1 = o.int("servoBias1") ?: d.servoBias1,
            servoBias2 = o.int("servoBias2") ?: d.servoBias2,
            servoBias3 = o.int("servoBias3") ?: d.servoBias3,
            servoBias4 = o.int("servoBias4") ?: d.servoBias4,
            servoHz = (o.int("servoHz") ?: d.servoHz).coerceIn(WireBounds.I16),
            servoMinUs = servoMinUs,
            servoMaxUs = servoMaxUs,
            // #449: legacy finMinDeg/finMaxDeg keys deliberately NOT read.
            finTravelDeg = o.float("finTravelDeg")
                ?: RocketProfile.standardFinTravelDeg(servoMinUs, servoMaxUs),
            finRingMode = o.int("finRingMode") ?: d.finRingMode,
            finServoAtSlot = if (finSlots.size == 4) finSlots else d.finServoAtSlot,
            finReverse = if (finRev.size == 4) finRev else d.finReverse,
            finRollReverse = if (finRollRev.size == 4) finRollRev else d.finRollReverse,
            pidKp = o.float("pidKp") ?: d.pidKp,
            pidKi = o.float("pidKi") ?: d.pidKi,
            pidKd = o.float("pidKd") ?: d.pidKd,
            pidMinCmd = o.float("pidMinCmd") ?: d.pidMinCmd,
            pidMaxCmd = o.float("pidMaxCmd") ?: d.pidMaxCmd,
            integralSepThreshold = o.float("integralSepThreshold") ?: d.integralSepThreshold,
            rollWaypoints = (o["rollWaypoints"] as? JsonArray)?.mapNotNull { el ->
                val wp = el as? JsonObject ?: return@mapNotNull null
                ProfileRollWaypoint(
                    id = wp.str("id")?.let { runCatching { UUID.fromString(it) }.getOrNull() }
                        ?: UUID.randomUUID(),
                    timeSeconds = wp.float("timeSeconds") ?: return@mapNotNull null,
                    angleDeg = wp.float("angleDeg") ?: return@mapNotNull null,
                    mode = wp.int("mode") ?: 0,
                )
            } ?: d.rollWaypoints,
            pyro1Enabled = o.bool("pyro1Enabled") ?: d.pyro1Enabled,
            // Same normalization: the FC matches trigger mode with ==, so an
            // out-of-range mode is a channel that silently never fires.
            pyro1TriggerMode = pyroMode(o.int("pyro1TriggerMode") ?: d.pyro1TriggerMode),
            pyro1TriggerValue = o.float("pyro1TriggerValue") ?: d.pyro1TriggerValue,
            pyro2Enabled = o.bool("pyro2Enabled") ?: d.pyro2Enabled,
            pyro2TriggerMode = pyroMode(o.int("pyro2TriggerMode") ?: d.pyro2TriggerMode),
            pyro2TriggerValue = o.float("pyro2TriggerValue") ?: d.pyro2TriggerValue,
            pyro3Enabled = o.bool("pyro3Enabled") ?: d.pyro3Enabled,
            pyro3TriggerMode = pyroMode(o.int("pyro3TriggerMode") ?: d.pyro3TriggerMode),
            pyro3TriggerValue = o.float("pyro3TriggerValue") ?: d.pyro3TriggerValue,
            pyro4Enabled = o.bool("pyro4Enabled") ?: d.pyro4Enabled,
            pyro4TriggerMode = pyroMode(o.int("pyro4TriggerMode") ?: d.pyro4TriggerMode),
            pyro4TriggerValue = o.float("pyro4TriggerValue") ?: d.pyro4TriggerValue,
            // A profile saved before the ascent modes has no tilt keys: the
            // default.  Clamped to the u8 the frame carries (#1054); one the
            // rocket refuses stays, and Settings shows it in red.
            pyro1MaxTiltDeg = (o.int("pyro1MaxTiltDeg") ?: d.pyro1MaxTiltDeg).coerceIn(0, 0xFF),
            pyro2MaxTiltDeg = (o.int("pyro2MaxTiltDeg") ?: d.pyro2MaxTiltDeg).coerceIn(0, 0xFF),
            pyro3MaxTiltDeg = (o.int("pyro3MaxTiltDeg") ?: d.pyro3MaxTiltDeg).coerceIn(0, 0xFF),
            pyro4MaxTiltDeg = (o.int("pyro4MaxTiltDeg") ?: d.pyro4MaxTiltDeg).coerceIn(0, 0xFF),
            // A profile saved before the since-launch tilt has no keys for
            // it: the default, 60.  Clamped to the u8 as above.
            pyro1MaxTiltEverDeg = (o.int("pyro1MaxTiltEverDeg") ?: d.pyro1MaxTiltEverDeg).coerceIn(0, 0xFF),
            pyro2MaxTiltEverDeg = (o.int("pyro2MaxTiltEverDeg") ?: d.pyro2MaxTiltEverDeg).coerceIn(0, 0xFF),
            pyro3MaxTiltEverDeg = (o.int("pyro3MaxTiltEverDeg") ?: d.pyro3MaxTiltEverDeg).coerceIn(0, 0xFF),
            pyro4MaxTiltEverDeg = (o.int("pyro4MaxTiltEverDeg") ?: d.pyro4MaxTiltEverDeg).coerceIn(0, 0xFF),
            // A profile saved before the floors were settings: 15 m and
            // 15 m/s, the fixed floors it flew with.
            pyro1MinHeightM = o.float("pyro1MinHeightM") ?: d.pyro1MinHeightM,
            pyro2MinHeightM = o.float("pyro2MinHeightM") ?: d.pyro2MinHeightM,
            pyro3MinHeightM = o.float("pyro3MinHeightM") ?: d.pyro3MinHeightM,
            pyro4MinHeightM = o.float("pyro4MinHeightM") ?: d.pyro4MinHeightM,
            pyro1MinClimbMps = o.float("pyro1MinClimbMps") ?: d.pyro1MinClimbMps,
            pyro2MinClimbMps = o.float("pyro2MinClimbMps") ?: d.pyro2MinClimbMps,
            pyro3MinClimbMps = o.float("pyro3MinClimbMps") ?: d.pyro3MinClimbMps,
            pyro4MinClimbMps = o.float("pyro4MinClimbMps") ?: d.pyro4MinClimbMps,
            // A profile saved before "Delay until predicted tilt" has no keys
            // for it: off, 10 deg and 10 s.  The tilt is clamped to the u8 as
            // above; a max delay that is not a finite number loads the default.
            pyro1UntilTiltOn = o.bool("pyro1UntilTiltOn") ?: d.pyro1UntilTiltOn,
            pyro2UntilTiltOn = o.bool("pyro2UntilTiltOn") ?: d.pyro2UntilTiltOn,
            pyro3UntilTiltOn = o.bool("pyro3UntilTiltOn") ?: d.pyro3UntilTiltOn,
            pyro4UntilTiltOn = o.bool("pyro4UntilTiltOn") ?: d.pyro4UntilTiltOn,
            pyro1UntilTiltDeg = (o.int("pyro1UntilTiltDeg") ?: d.pyro1UntilTiltDeg).coerceIn(0, 0xFF),
            pyro2UntilTiltDeg = (o.int("pyro2UntilTiltDeg") ?: d.pyro2UntilTiltDeg).coerceIn(0, 0xFF),
            pyro3UntilTiltDeg = (o.int("pyro3UntilTiltDeg") ?: d.pyro3UntilTiltDeg).coerceIn(0, 0xFF),
            pyro4UntilTiltDeg = (o.int("pyro4UntilTiltDeg") ?: d.pyro4UntilTiltDeg).coerceIn(0, 0xFF),
            pyro1UntilMaxDelayS = o.float("pyro1UntilMaxDelayS")?.takeIf { it.isFinite() } ?: d.pyro1UntilMaxDelayS,
            pyro2UntilMaxDelayS = o.float("pyro2UntilMaxDelayS")?.takeIf { it.isFinite() } ?: d.pyro2UntilMaxDelayS,
            pyro3UntilMaxDelayS = o.float("pyro3UntilMaxDelayS")?.takeIf { it.isFinite() } ?: d.pyro3UntilMaxDelayS,
            pyro4UntilMaxDelayS = o.float("pyro4UntilMaxDelayS")?.takeIf { it.isFinite() } ?: d.pyro4UntilMaxDelayS,
            drogueRateFps = o.dbl("drogueRateFps") ?: d.drogueRateFps,
            mainRateFps = o.dbl("mainRateFps") ?: d.mainRateFps,
            mainDeployAltAglFt = o.dbl("mainDeployAltAglFt") ?: d.mainDeployAltAglFt,
            // "ballisticDragK" (dropped 2026-11-27) in older files is ignored.
            magCal = (o["magCal"] as? JsonObject)?.let { c ->
                MagCalData(
                    offsetX = c.int("offsetX") ?: return@let null,
                    offsetY = c.int("offsetY") ?: return@let null,
                    offsetZ = c.int("offsetZ") ?: return@let null,
                    fieldRuT = c.float("fieldR_uT") ?: 0f,
                    residualUT = c.float("residualUT") ?: 0f,
                    calibratedOnUnitID = c.str("calibratedOnUnitID") ?: "",
                    calibratedAtMs = c.dateMs("calibratedAt", nowMs),
                )
            },
            sensorCal = (o["sensorCal"] as? JsonObject)?.let { c ->
                SensorCalData(
                    gyroX = c.int("gyroX") ?: return@let null,
                    gyroY = c.int("gyroY") ?: return@let null,
                    gyroZ = c.int("gyroZ") ?: return@let null,
                    hgX = c.float("hgX") ?: 0f,
                    hgY = c.float("hgY") ?: 0f,
                    hgZ = c.float("hgZ") ?: 0f,
                    calibratedOnUnitID = c.str("calibratedOnUnitID") ?: "",
                    calibratedAtMs = c.dateMs("calibratedAt", nowMs),
                )
            },
        )
    }

    // JsonObject accessors (tolerant: wrong type → null → default).
    private fun JsonObject.str(k: String) =
        (this[k] as? JsonPrimitive)?.takeIf { it.isString }?.content

    private fun JsonObject.bool(k: String) =
        (this[k] as? JsonPrimitive)?.let { runCatching { it.boolean }.getOrNull() }

    private fun JsonObject.int(k: String) =
        (this[k] as? JsonPrimitive)?.let { runCatching { it.int }.getOrNull() }

    /**
     * A stored trigger mode, 0-3.  One outside that is clamped into the
     * RECOVERY modes, as it was before the ascent modes (0 or 1): a corrupt
     * mode must never become a motor igniter or a separation charge.
     */
    private fun pyroMode(m: Int): Int = if (m in 0..3) m else m.coerceIn(0, 1)

    private fun JsonObject.float(k: String) =
        (this[k] as? JsonPrimitive)?.let { runCatching { it.float }.getOrNull() }

    private fun JsonObject.dbl(k: String) =
        (this[k] as? JsonPrimitive)?.let { runCatching { it.double }.getOrNull() }

    private fun JsonObject.intList(k: String) =
        (this[k] as? JsonArray)?.mapNotNull { (it as? JsonPrimitive)?.let { p -> runCatching { p.int }.getOrNull() } }

    private fun JsonObject.boolList(k: String) =
        (this[k] as? JsonArray)?.mapNotNull { (it as? JsonPrimitive)?.let { p -> runCatching { p.boolean }.getOrNull() } }
}
