package com.tinkerbug.tinkerrocket.protocol

/** One roll-profile waypoint as stored in the flight settings frame. */
public data class RollWaypointRaw(
    val timeS: Float,
    val angleDeg: Float,
    val mode: Int,        // u8: 0 = ROLL_SEG_ANGLE, 1 = ROLL_SEG_NULL_RATE
)

/**
 * FlightSettingsData — msg 0xE1, runtime settings snapshot at launch (#165).
 * 188 B v1 / 200 B v2 / 208 B v3 / 210 B v5 / 219 B v6 / 220 B v7.  Layout mirrors the
 * packed C++ struct in RocketComputerTypes.h byte-for-byte (verified by
 * offset); port of the iOS SensorTypes.swift decoder.
 *
 * Every version tail sits at a FIXED offset (independent of num_waypoints —
 * the roll profile occupies its full 76 bytes on the wire) and is
 * dual-gated on (version, payload length):
 *  - v2 @ 188: board→rocket orientation      (version >= 2 && size >= 200)
 *  - v3 @ 200: fin-angle calibration (#267)  (version >= 3 && size >= 208)
 *  - v5 @ 208: IMU logging rate              (version >= 5 && size >= 210)
 *  - v6 @ 210: flown flight stabilization target (#435)  (version >= 6 && size >= 219)
 *  - v7 @ 219: GNSS OTP clock state (#837 item 6)  (version >= 7 && size >= 220)
 *  - v8 @ 220: roll-control speed gate              (version >= 8 && size >= 222)
 *  - v9 @ 222: board revision code (#413)           (version >= 9 && size >= 223)
 */
public data class FlightSettingsData(
    val timeUs: Long,            // u32
    val version: Int,            // u8
    val flags: Int,              // u8
    val rollDelayMs: Int,        // u16

    val kp: Float,
    val ki: Float,
    val kd: Float,
    val dLpfHz: Float,
    val minCmdDeg: Float,
    val maxCmdDeg: Float,

    val kpAngle: Float,
    val kpAngleRateCapDps: Float,

    val gsVRef: Float,
    val gsVMin: Float,
    val gsScaleCap: Float,

    val rollRateSetPoint: Float,

    val ism6LowGFsG: Int,        // u8
    val ism6HighGFsG: Int,       // u16
    val ism6GyroFsDps: Int,      // u16

    val servoBiasUs: List<Int>,  // 4 × i16
    val servoHz: Int,            // i16
    val servoMinUs: Int,         // i16
    val servoMaxUs: Int,         // i16

    val cameraType: Int,         // u8

    // 4 pyro channels (new PCB). Lists indexed 0..3 → channels 1..4.
    val pyroEnabled: List<Boolean>,
    val pyroTriggerMode: List<Int>,    // u8: 0 = time-after-apogee, 1 = altitude-on-descent,
                                       // 2 = time-after-launch, 3 = time-after-burnout (ascent)
    val pyroTriggerValue: List<Float>,

    val fwGitSha: String,        // 12-byte NUL-terminated char array
    val numWaypoints: Int,       // u8, clamped to 8
    val waypoints: List<RollWaypointRaw>,

    // v2 tail: board→rocket mounting orientation @ fixed offset 188.
    // null on v1 frames (pre-orientation firmware, +X-nose assumed).
    val b2rCode: Int?,           // u8
    val b2rMode: Int?,           // u8: 0 default, 1 manual, 2 auto-snap, 3 auto-exact
    val b2rResidualDeg: Float?,  // i16 cdeg / 100 — auto-snap residual angle
    val b2rQuat: List<Float>?,   // 4 × i16 / 10000 — board→rocket quaternion, scalar-first

    // v3 tail: fin-angle calibration (#267) @ fixed offset 200. null pre-v3.
    val finMinDeg: Float?,
    val finMaxDeg: Float?,

    /** v5+ @ 208: IMU logging rate (ISM6HG256 ODR, Hz) that actually flew. */
    val ism6UpdateRateHz: Int?,  // u16

    // v6+ (#435) @ 210: the horizontal flight stabilization aim point that actually
    // FLEW — pad-relative ENU meters, re-converted from the frozen GNSS
    // reference at launch.  guidTgtSrc is the GUID_TGT_* code: 0
    // none/overhead, 1 cmd-28 geodetic (Drift-Cast), 2 cmd-65 profile E/N.
    val guidTgtEM: Float?,
    val guidTgtNM: Float?,
    val guidTgtSrc: Int?,        // u8
    /** GNSS high-perf-clock OTP state at boot (v7+, #837 item 6); null on
     *  pre-v7 logs, where the state was determined and then discarded. */
    val gnssOtpState: Int? = null,
    /**
     * v8+: the roll-control speed gate that flew, in m/s.  The vehicle had to
     * reach this airspeed before roll control and flight stabilization engaged, on top of
     * [rollDelayMs].  Null on pre-v8 logs — those flights had no speed gate,
     * so null and 0 mean the same thing here.  Stored on the wire as deci-m/s.
     */
    val rollMinSpeedMps: Float? = null,
    /**
     * v9+ (#413): which board produced this log, as
     * `board_identity::encodeRevCode` — family in bits 4-6, number in bits
     * 0-3, bit 7 set when the value is the IMAGE's own assertion rather than
     * the board's provisioned NVS value.
     *
     * Null on pre-v9 logs, and that is NOT the same as 0: null means the field
     * was never recorded, 0 means it was recorded and names no board this
     * reader knows.  Use [boardRevName] rather than decoding it by hand.
     */
    val boardRevCode: Int? = null,
) {
    /**
     * [boardRevCode] as text: "V9", "M1 (asserted)", "unknown", or null when
     * the log predates the field.  Mirrors `board_identity::revCodeToString`
     * and `flight_settings.board_rev_name` on the Python side.
     *
     * An "(asserted)" value came from the image's own build flag, and #773
     * exists because that is circular: a board flashed with the wrong build
     * reports the wrong revision confidently and forever.  Read it as "the
     * image believed this", not as "the board is this".
     */
    public val boardRevName: String? get() =
        boardRevCode?.let { com.tinkerbug.tinkerrocket.protocol.boardRevName(it) }

    public val useAngleControl: Boolean get() = flags and (1 shl F_USE_ANGLE_CONTROL) != 0
    public val gainScheduleEnabled: Boolean get() = flags and (1 shl F_GAIN_SCHEDULE) != 0
    public val flightStabilizationEnabled: Boolean get() = flags and (1 shl F_FLIGHT_STABILIZATION) != 0

    /**
     * The flight ran the dynamic logging rate: `ism6UpdateRateHz` is the
     * boost rate and the log steps down at the first NSF2_DEPLOYED frame.
     * Flights predating dynamic mode decode as false.
     */
    public val imuRateDynamic: Boolean get() = flags and (1 shl F_IMU_RATE_DYNAMIC) != 0
    public val servoEnabled: Boolean get() = flags and (1 shl F_SERVO_ENABLED) != 0
    public val fwDirty: Boolean get() = flags and (1 shl F_FW_DIRTY) != 0

    /** "−Z r90"-style mounting name; null on pre-v2 frames. */
    public val b2rDisplayName: String? get() = b2rCode?.let { b2rName(it) }

    public companion object {
        // flags bit positions (match FlightSettingsData::F_* in firmware)
        public const val F_USE_ANGLE_CONTROL: Int = 0
        public const val F_GAIN_SCHEDULE: Int = 1
        public const val F_FLIGHT_STABILIZATION: Int = 2
        public const val F_SERVO_ENABLED: Int = 3
        public const val F_FW_DIRTY: Int = 4
        // bit 5 was piezo sounds — retired, never set by current firmware; do not reuse.
        public const val F_IMU_RATE_DYNAMIC: Int = 7

        public const val MIN_SIZE: Int = 188

        /**
         * "−Z r90"-style mounting name (mirrors firmware orientCodeName):
         * which board axis points at the nose + quarter-turn clocking.
         */
        public fun b2rName(code: Int): String {
            val axes = listOf("+X", "-X", "+Y", "-Y", "+Z", "-Z")
            if (code < 0 || code >= 24) return "?"
            val base = axes[code / 4]
            val clock = (code % 4) * 90
            return if (clock == 0) base else "$base r$clock"
        }

        /** Returns null on a wrong-size payload (skip, don't throw), mirroring iOS throw-and-caller-skips. */
        public fun decode(payload: ByteArray): FlightSettingsData? {
            if (payload.size < MIN_SIZE) return null
            val b = LeBuffer(payload)

            val timeUs = b.u32()
            val version = b.u8()
            val flags = b.u8()
            val rollDelayMs = b.u16()

            val kp = b.f32(); val ki = b.f32(); val kd = b.f32()
            val dLpfHz = b.f32()
            val minCmdDeg = b.f32(); val maxCmdDeg = b.f32()

            val kpAngle = b.f32()
            val kpAngleRateCapDps = b.f32()

            val gsVRef = b.f32(); val gsVMin = b.f32(); val gsScaleCap = b.f32()

            val rollRateSetPoint = b.f32()

            val ism6LowGFsG = b.u8()
            val ism6HighGFsG = b.u16()
            val ism6GyroFsDps = b.u16()

            // Servo trim + timing (offset 61)
            val servoBiasUs = List(4) { b.i16() }
            val servoHz = b.i16()
            val servoMinUs = b.i16()
            val servoMaxUs = b.i16()

            val cameraType = b.u8()   // offset 75

            // PyroConfigData (offset 76, 24 bytes — 4 channels)
            val pyroEnabled = ArrayList<Boolean>(4)
            val pyroTriggerMode = ArrayList<Int>(4)
            val pyroTriggerValue = ArrayList<Float>(4)
            repeat(4) {
                pyroEnabled.add(b.u8() != 0)
                pyroTriggerMode.add(b.u8())
                pyroTriggerValue.add(b.f32())
            }

            // fw_git_sha: 12-byte NUL-terminated char array (offset 100..111)
            val shaBytes = b.bytes(12)
            val fwGitSha = shaBytes.takeWhile { it != 0.toByte() }
                .toByteArray().toString(Charsets.UTF_8)

            // roll_profile: RollProfileData @ offset 112
            val nRaw = b.u8()          // num_waypoints (offset 112)
            b.position += 3            // _pad[3]
            val n = minOf(nRaw, 8)
            val waypoints = ArrayList<RollWaypointRaw>(n)
            repeat(n) {                // waypoints @ offset 116, 9 bytes each
                val t = b.f32()
                val a = b.f32()
                val m = b.u8()
                waypoints.add(RollWaypointRaw(timeS = t, angleDeg = a, mode = m))
            }

            // v2 board→rocket orientation tail at fixed offset 188 (after
            // the full 76-byte roll profile, independent of num_waypoints).
            var b2rCode: Int? = null
            var b2rMode: Int? = null
            var b2rResidualDeg: Float? = null
            var b2rQuat: List<Float>? = null
            if (version >= 2 && payload.size >= 200) {
                val o = LeBuffer(payload, 188)
                b2rCode = o.u8()
                b2rMode = o.u8()
                b2rResidualDeg = o.i16() / 100.0f
                b2rQuat = List(4) { o.i16() / 10000.0f }
            }

            // v3 fin-angle calibration tail at fixed offset 200 (#267).
            var finMinDeg: Float? = null
            var finMaxDeg: Float? = null
            if (version >= 3 && payload.size >= 208) {
                val o = LeBuffer(payload, 200)
                finMinDeg = o.f32()
                finMaxDeg = o.f32()
            }

            // v5 IMU logging rate tail at fixed offset 208.
            var ism6UpdateRateHz: Int? = null
            if (version >= 5 && payload.size >= 210) {
                ism6UpdateRateHz = LeBuffer(payload, 208).u16()
            }

            // v6 flown-flight-stabilization-target tail at fixed offset 210 (#435).
            var guidTgtEM: Float? = null
            var guidTgtNM: Float? = null
            var guidTgtSrc: Int? = null
            if (version >= 6 && payload.size >= 219) {
                val o = LeBuffer(payload, 210)
                guidTgtEM = o.f32()
                guidTgtNM = o.f32()
                guidTgtSrc = o.u8()
            }

            // v7 GNSS OTP state at fixed offset 219 (#837 item 6). Null on
            // pre-v7 logs, which is exactly what they are: the FC determined
            // this at boot and recorded it nowhere.
            var gnssOtpState: Int? = null
            if (version >= 7 && payload.size >= 220) {
                gnssOtpState = LeBuffer(payload, 219).u8()
            }

            // v8 roll-control speed gate at fixed offset 220, deci-m/s.
            var rollMinSpeedMps: Float? = null
            if (version >= 8 && payload.size >= 222) {
                rollMinSpeedMps = LeBuffer(payload, 220).u16() / 10.0f
            }

            // v9 board revision at fixed offset 222 (#413). Before this the
            // only hardware hint in a log was fwGitSha, which is the SHA and
            // nothing else, so a V7 log and a V9 log read identically.
            var boardRevCode: Int? = null
            if (version >= 9 && payload.size >= 223) {
                boardRevCode = LeBuffer(payload, 222).u8()
            }

            return FlightSettingsData(
                gnssOtpState = gnssOtpState,
                rollMinSpeedMps = rollMinSpeedMps,
                boardRevCode = boardRevCode,
                timeUs = timeUs,
                version = version,
                flags = flags,
                rollDelayMs = rollDelayMs,
                kp = kp, ki = ki, kd = kd,
                dLpfHz = dLpfHz,
                minCmdDeg = minCmdDeg, maxCmdDeg = maxCmdDeg,
                kpAngle = kpAngle,
                kpAngleRateCapDps = kpAngleRateCapDps,
                gsVRef = gsVRef, gsVMin = gsVMin, gsScaleCap = gsScaleCap,
                rollRateSetPoint = rollRateSetPoint,
                ism6LowGFsG = ism6LowGFsG,
                ism6HighGFsG = ism6HighGFsG,
                ism6GyroFsDps = ism6GyroFsDps,
                servoBiasUs = servoBiasUs,
                servoHz = servoHz,
                servoMinUs = servoMinUs,
                servoMaxUs = servoMaxUs,
                cameraType = cameraType,
                pyroEnabled = pyroEnabled,
                pyroTriggerMode = pyroTriggerMode,
                pyroTriggerValue = pyroTriggerValue,
                fwGitSha = fwGitSha,
                numWaypoints = n,
                waypoints = waypoints,
                b2rCode = b2rCode,
                b2rMode = b2rMode,
                b2rResidualDeg = b2rResidualDeg,
                b2rQuat = b2rQuat,
                finMinDeg = finMinDeg,
                finMaxDeg = finMaxDeg,
                ism6UpdateRateHz = ism6UpdateRateHz,
                guidTgtEM = guidTgtEM,
                guidTgtNM = guidTgtNM,
                guidTgtSrc = guidTgtSrc,
            )
        }
    }
}

/**
 * `board_identity::revCodeToString` for the log's board byte: "V9", "M1
 * (asserted)", or "unknown". Shared by [FlightSettingsData] (the FC's board)
 * and [OcIdentityData] (the OC's, #1658); same as iOS `BoardRev.name`.
 */
public fun boardRevName(code: Int): String {
    val letter = when (code and 0x70) {
        0x10 -> "V"
        0x20 -> "M"
        0x30 -> "B"
        else -> return "unknown"
    }
    val number = code and 0x0F
    if (number == 0) return "unknown"
    return letter + number + if (code and 0x80 != 0) " (asserted)" else ""
}
