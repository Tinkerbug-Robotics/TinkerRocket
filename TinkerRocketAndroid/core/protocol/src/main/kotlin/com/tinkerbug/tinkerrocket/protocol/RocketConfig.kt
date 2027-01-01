package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.JsonObject

/**
 * Device configuration mirror — a field-for-field port of iOS
 * `RocketConfig` (BLETypes.swift), populated from the `"type":"config"` and
 * `"type":"config_pyro"` JSON readbacks on the telemetry characteristic.
 *
 * Defaults are the iOS defaults, which in turn track RocketProfile/config.h
 * (#561 servoBias1 = 0, #407 servoMinUs/MaxUs = 1000/2000).  Original wire
 * widths are noted per field; Kotlin stores plain Int/Float/Boolean.
 *
 * Population semantics (see [ConfigMessage] / [ConfigPyroMessage]):
 *  - a `config` message REBUILDS the whole struct from defaults + the message
 *    (absent key → default, NOT the previous value) and carries NO pyro
 *    fields — those are copied over from the previous config so the two
 *    messages merge without clobbering each other;
 *  - a `config_pyro` message edits ONLY the pyro fields of the previous
 *    config (or of a fresh default when none exists yet).
 */
/**
 * Servo trim 2-4, fin travel and fin layout, from the rocket's own
 * `config_servo` readback (#915) — port of iOS [RocketServoExtras].  Grouped
 * so "did this rocket report them?" is one null check instead of nine.
 * Absent on firmware that predates the config report, and on the mini, which
 * has none of this hardware.
 */
public data class RocketServoExtras(
    val bias2: Int,
    val bias3: Int,
    val bias4: Int,
    val finMinDeg: Float,
    val finMaxDeg: Float,
    val finAzimuths: List<Float>,   // 4, per-servo ring-position azimuth
    val finReverseMask: Int,        // bit i ⇒ servo i pitch/yaw reversed
    val finRollReverseMask: Int,    // bit i ⇒ servo i roll reversed (independent)
)

/** The PN / station-keep parameters behind the flight stabilization on/off flag (#915). */
public data class RocketFlightStabilizationExtras(
    val navGain: Float,
    val maxAccel: Float,
    val accelToFin: Float,
    val maxFinDeg: Float,
    val minSpeed: Float,
    val coastDelayMs: Int,
    val targetMode: Int,
    val targetE: Float,
    val targetN: Float,
    val targetAltM: Float,
    val kpPos: Float,
    val kdVel: Float,
    val flightStabilizationLaw: Int,
    /**
     * The flight computer's own flight stabilization on/off (`"gen"`), sent only while its
     * rail is up.  null = not vouched for by the flight computer: rail off, or
     * an out computer that predates the key.  Unlike [RocketConfig.flightStabilizationEnabled]
     * (the `config` frame's `"ge"`, the out computer's own copy) this is what
     * the rocket will fly — GTV Blue, 2026-11-01, flew with flight stabilization off while
     * the app showed it on.
     */
    val enabled: Boolean? = null,
)

/**
 * The flight stabilization tilt limits the flight computer holds (the tail of cmd 65):
 * flight stabilization latches off for the rest of the flight above [boostDeg] off
 * vertical before burnout, [coastDeg] after.  Its own `config_tilt` frame —
 * config_guid has no room left under the notify limit.
 */
public data class FlightStabilizationTilt(
    val boostDeg: Float,
    val coastDeg: Float,
    /** null = not reported: firmware from before these terms, which flies without them. */
    val rateTilt: FlightStabilizationRateTilt? = null,
)

/**
 * The additions to the guided fin command the rocket reports, each off at 0:
 * the speed (m/s) above which accel-to-fin and the boost tilt hold fall with
 * speed squared, rate damping (fin deg per rad/s, at 35 m/s), the boost tilt
 * hold (fin deg per rad of lean) and the measuring pulses in the coast (deg).
 */
public data class FlightStabilizationRateTilt(
    val gainFallSpeed: Float,
    val rateDamp: Float,
    val boostTilt: Float,
    val finPulseDeg: Float,
)

/** One reported roll-profile waypoint (#915). */
public data class ReportedRollWaypoint(val timeS: Float, val angleDeg: Float)

/**
 * GNSS antenna offset (cmd 81) — port of iOS `AntennaOffset`: from the flight
 * computer's IMU to the GNSS antenna's phase center, mm along the board's own
 * axes, or unknown.  One value for the rocket's settings, the
 * `"antk"/"antx"/"anty"/"antz"` readback and the cmd-81 frame.  Unknown
 * always carries zeros, as it goes on the wire — build it through [of] or
 * use [UNKNOWN].
 */
public data class AntennaOffset(
    val known: Boolean,
    val xMm: Int,
    val yMm: Int,
    val zMm: Int,
) {
    /** True when every component is one the firmware takes. */
    public val isSendable: Boolean
        get() = xMm in RANGE_MM && yMm in RANGE_MM && zMm in RANGE_MM

    /** How the settings screen says it, e.g. "X 312, Y -25, Z 4 mm". */
    public val label: String
        get() = if (known) "X $xMm, Y $yMm, Z $zMm mm" else "Unknown"

    public companion object {
        public val UNKNOWN: AntennaOffset = AntennaOffset(false, 0, 0, 0)

        /** The firmware refuses a component outside ±2000 mm. */
        public const val LIMIT_MM: Int = 2000
        public val RANGE_MM: IntRange = -LIMIT_MM..LIMIT_MM

        /** Unknown keeps zeros whatever is passed. */
        public fun of(known: Boolean, xMm: Int, yMm: Int, zMm: Int): AntennaOffset =
            if (known) AntennaOffset(true, xMm, yMm, zMm) else UNKNOWN

        /**
         * From the readback's integers: null unless all four are present,
         * `known` is 0 or 1 and every component is within ±2000 mm.
         */
        public fun fromWire(known: Long?, xMm: Long?, yMm: Long?, zMm: Long?): AntennaOffset? {
            if (known == null || xMm == null || yMm == null || zMm == null) return null
            if (known != 0L && known != 1L) return null
            val r = -LIMIT_MM.toLong()..LIMIT_MM.toLong()
            if (xMm !in r || yMm !in r || zMm !in r) return null
            return of(known == 1L, xMm.toInt(), yMm.toInt(), zMm.toInt())
        }

        /**
         * One typed component: a whole number of millimeters within ±2000,
         * or null (empty, not a whole number, or out of range).
         */
        public fun parseMm(text: String): Int? =
            text.trim().toIntOrNull()?.takeIf { it in RANGE_MM }
    }
}

public data class RocketConfig(
    val servoBias1: Int = 0,                    // i16, "sb1" (#561: match RocketProfile/config.h)
    val servoHz: Int = 333,                     // i16, "shz"
    // #407: match RocketProfile (source of truth) and config.h
    // SERVO_MIN_US/MAX_US = 1000/2000.
    val servoMinUs: Int = 1000,                 // i16, "smn"
    val servoMaxUs: Int = 2000,                 // i16, "smx"
    // #915: match RocketProfile and config.h KP/KI/KD/MIN_CMD/MAX_CMD, the
    // same alignment #407 and #561 made for the servo fields.  These defaults
    // survive into the rocket's settings whenever a readback omits the key, so
    // a stale set here is a silent re-tune.
    val pidKp: Float = 0.12f,                   // "kp"
    val pidKi: Float = 0.01f,                   // "ki"
    val pidKd: Float = 0.0f,                    // "kd"
    val pidMinCmd: Float = -20.0f,              // "pmn"
    val pidMaxCmd: Float = 20.0f,               // "pmx"
    val servoEnabled: Boolean = true,           // "sen"
    val gainScheduleEnabled: Boolean = true,    // "gs"
    /** #1708: true when [servoEnabled] / [gainScheduleEnabled] are the flight
     *  computer's own ("sensrc" / "gssrc":"fc"). False for the out
     *  computer's copy of the last cmd 14 / cmd 22 it relayed ("oc": the rail
     *  off, a command still on its way, or a flight computer too old to
     *  report it), which the flight computer may not hold; an out computer
     *  that predates the keys reads the same. Only the flight computer's is
     *  read into the rocket's settings. */
    val servoEnabledFromFlightComputer: Boolean = false,   // "sensrc"
    val gainScheduleFromFlightComputer: Boolean = false,   // "gssrc"
    val useAngleControl: Boolean = false,       // "ac"
    val rollDelayMs: Int = 0,                   // u16, "rdly"
    /**
     * Control-authority speed gate (m/s): roll control and flight stabilization wait for
     * this airspeed as well as [rollDelayMs].  0 = no speed gate, null = not
     * reported: firmware from before 2026-09-05.
     */
    val rollMinSpeedMps: Float? = null,         // "rmspd"
    val rateCapDps: Float = 60f,                // "rcap" (#253 sentinel: <= 0 → keep default)
    /** Outer angle-loop P-gain (cascaded angle control). */
    val kpAngle: Float = 2.0f,                  // "kpang" (#253 sentinel: <= 0 → keep default)
    /** PID integral-separation anti-windup threshold (deg/s); 0 disables. */
    val integralSepThreshold: Float = 200f,     // "iwind" (#253 sentinel: < 0 → keep default)
    /**
     * True once the rocket reported real roll-control gains rather than the
     * #253 "use firmware default" sentinels.  Until then the three fields
     * above hold the APP's defaults, not the rocket's values, and are no
     * report.  Not a wire field.
     */
    val rollGainsReported: Boolean = false,
    /**
     * The `config` frame's `"ge"`: the out computer's copy — its NVS from the
     * last cmd 32 until the flight computer's frames flow.  Not the flight
     * computer's word; see [flightStabilizationEnabledOnFlightComputer].
     */
    val flightStabilizationEnabled: Boolean = false,       // "ge"
    val cameraType: Int = 2,                    // u8, "camt"
    /**
     * Where [cameraType] came from (#1472); see [CameraTypeSource].  null =
     * this rocket reports no camera type at all (the mini, which has no
     * camera) — [cameraType] is then just the default and nothing is claimed.
     */
    val cameraSource: CameraTypeSource? = null,
    /** 0xFF auto / 0..23 manual (null = not reported).  NOT carried by the
     *  `config` message — arrives on `imu_orient` ("set"); a `config`
     *  readback therefore resets it to null, exactly like iOS. */
    val imuOrientSetting: Int? = null,          // u8?
    /** ISM6 logging rate readback (null = not reported). */
    val imuRateHz: Int? = null,                 // u16?, "irate"
    /** #1485: the fastest IMU rate this rocket flies (null = firmware from
     *  before the 8k rates, which tops out at 3840 Hz). */
    val imuRateMaxHz: Int? = null,              // u16?, "irmax"
    /** The GNSS log setting, cmd 79: 0 detailed, 1 reduced (null = firmware
     *  that has no such setting). */
    val gnssLogSetting: Int? = null,            // u8?, "glog"
    /** What the pack is, cmd 88: [BatteryType.raw].  A rocket sends it in
     *  "config_region", which has the room (null = firmware that has no such
     *  setting). */
    val batteryType: Int? = null,               // "bty"
    /** Nobody has set it on this board ("bty" -1): it judges the pack as a LiPo. */
    val batteryTypeNeverSet: Boolean = false,
    /** The GNSS antenna offset, cmd 81, in the board's own axes (null =
     *  firmware that has no such setting, or a report missing a key or
     *  holding a value the firmware would refuse). */
    val antennaOffset: AntennaOffset? = null,   // "antk"/"antx"/"anty"/"antz"
    /** True when [antennaOffset] is the flight computer's own report
     *  ("antsrc":"fc"). False for the out computer's copy of the last cmd 81
     *  it relayed ("oc": the rail off, or a flight computer too old to report
     *  it), which the flight computer may not hold; an out computer that
     *  predates the key reads the same. Only the flight computer's is read
     *  into the rocket's settings. */
    val antennaOffsetFromFlightComputer: Boolean = false,   // "antsrc"
    val loraFreqMHz: Float? = null,             // "lf"
    val loraSF: Int? = null,                    // u8?, "lsf"
    val loraBwKHz: Float? = null,               // "lbw"
    val loraCR: Int? = null,                    // u8?, "lcr"
    val loraTxPower: Int? = null,               // i8?, "lpw"
    /** #106 fixed-frequency override (BS-controlled); null if not reported. */
    val loraHopDisabled: Boolean? = null,       // "lhd"
    /**
     * #150: firmware-computed hop dwell for the current modulation.
     * 0 = hopping not legally possible at this preset (GUI greys the option);
     * null = device doesn't report it (pre-#150 firmware).
     */
    val loraHopDwell: Int? = null,              // "lhdw"
    /**
     * "LoRa off": the rocket is holding radio silence — no telemetry, no name
     * beacon, no hopping — while still listening for uplink.  null = firmware
     * predates the setting, which is NOT the same as "transmitting": only
     * `false` positively means the radio is on the air.
     */
    val loraTxDisabled: Boolean? = null,        // "ltxd"
    /**
     * Transmit slots, base station only: true = the base station places each
     * rocket's frames in its own slot. null = the firmware predates the
     * setting, and must not be sent the command (#1676).
     */
    val loraTxSlots: Boolean? = null,           // "lts"
    /**
     * LoRa band by region (lora-region-ble-protocol.md). Every field is null
     * on firmware from before regions, which is not the same as "no region".
     * iOS twin: the `loraRegion*` fields of `RocketConfig` in BLETypes.swift.
     */
    val loraRegion: Int? = null,                // "lrg": region in force; 0 = none (transmitter off)
    val loraRegionSource: Int? = null,          // "lrs": 0 none, 1 saved, 2 phone, 3 fix/rocket, 4 override
    val loraRegionOverride: Int? = null,        // "lro": 0 = Automatic
    val loraRegionFix: Int? = null,             // "lrf", rocket: latest good fix (0 not in table, 255 border)
    val loraPowerLimitDbm: Int? = null,         // "lrl": conducted dBm for the link mode in use
    val loraPowerAboveLimit: Boolean? = null,   // "lra": the power of the link mode in use above "lrl"
    // "lhp": the hopping power, conducted dBm (cmd 18): the region's maximum
    // while hopping, or the user's pick until the board powers off. A base
    // station sends it in "config", a rocket in "config_region". null =
    // firmware from before 2026-12-11, which hops at "lpw" and locks power
    // while hopping.
    val loraHopTxPower: Int? = null,
    val loraHopTxAuto: Boolean? = null,         // "lhpa": true = the region's maximum, false = a pick
    val loraDutyPermille: Int? = null,          // "lrd": airtime limit, permille of each hour
    val loraAirtimeUsedMs: Int? = null,         // "lru": airtime used in the last hour, ms
    val loraRocketRegion: Int? = null,          // "lrr", base station: what the latest rocket heard reports
    val loraPadFullRate: Boolean? = null,       // "lrp", rocket: pad rate override (cmd 87); true = Full rate
    val loraRegionHeld: Int? = null,            // "lrh" (#2030): 1 needs listen before talk, 2 frame too long; null = sends
    /** "lrk": the saved channel this board starts on, MHz, in a region that keeps its channel (IREC); null = none saved. */
    val loraKeptMHz: Double? = null,
    val pyro1Enabled: Boolean = false,          // "p1e" (config_pyro only)
    val pyro1TriggerMode: Int = 0,              // u8, "p1m"
    val pyro1TriggerValue: Float = 1.0f,        // "p1v"
    val pyro2Enabled: Boolean = false,
    val pyro2TriggerMode: Int = 0,
    val pyro2TriggerValue: Float = 100.0f,
    val pyro3Enabled: Boolean = false,
    val pyro3TriggerMode: Int = 0,
    val pyro3TriggerValue: Float = 0.0f,
    val pyro4Enabled: Boolean = false,
    val pyro4TriggerMode: Int = 0,
    val pyro4TriggerValue: Float = 0.0f,
    /**
     * The ascent channels' max tilt when it fires, whole degrees ("p<n>t",
     * config_pyro only).  The rocket reports one only for a channel in an
     * ascent mode (2, 3), so null = never reported, and a frame without the
     * key keeps the value held here: a channel in a recovery mode has no
     * tilt limit the rocket reads, and the settings keep their own.
     */
    val pyro1MaxTiltDeg: Int? = null,           // u8, "p1t"
    val pyro2MaxTiltDeg: Int? = null,
    val pyro3MaxTiltDeg: Int? = null,
    val pyro4MaxTiltDeg: Int? = null,
    /**
     * The ascent channels' max tilt since launch, whole degrees ("p<n>te",
     * config_pyro_lim only): the limit the rocket flies, latched from
     * launch.  Reported only for a channel in an ascent mode, and only by
     * firmware that has it, so null = never reported; a frame without the
     * key keeps the value held here, as for "p<n>t", and a config_pyro frame
     * never clears it.
     */
    val pyro1MaxTiltEverDeg: Int? = null,       // u8, "p1te"
    val pyro2MaxTiltEverDeg: Int? = null,
    val pyro3MaxTiltEverDeg: Int? = null,
    val pyro4MaxTiltEverDeg: Int? = null,
    /**
     * The ascent channels' floors ("p<n>h" min height above the pad, m, and
     * "p<n>c" min climb rate, m/s, each with 1 decimal; config_pyro_lim
     * only), by the since-launch tilt's rule.
     */
    val pyro1MinHeightM: Float? = null,         // "p1h"
    val pyro2MinHeightM: Float? = null,
    val pyro3MinHeightM: Float? = null,
    val pyro4MinHeightM: Float? = null,
    val pyro1MinClimbMps: Float? = null,        // "p1c"
    val pyro2MinClimbMps: Float? = null,
    val pyro3MinClimbMps: Float? = null,
    val pyro4MinClimbMps: Float? = null,
    /**
     * The ascent channels' "Delay until predicted tilt" (config_pyro_lim
     * only), by the since-launch tilt's rule: "p<n>ut" the predicted tilt,
     * whole degrees, 0 = off; "p<n>um" its max delay, seconds with 2
     * decimals, which means something only while "p<n>ut" is not 0.
     */
    val pyro1UntilTiltDeg: Int? = null,         // u8, "p1ut"
    val pyro2UntilTiltDeg: Int? = null,
    val pyro3UntilTiltDeg: Int? = null,
    val pyro4UntilTiltDeg: Int? = null,
    val pyro1UntilMaxDelayS: Float? = null,     // "p1um"
    val pyro2UntilMaxDelayS: Float? = null,
    val pyro3UntilMaxDelayS: Float? = null,
    val pyro4UntilMaxDelayS: Float? = null,
    /**
     * Where the last `config_pyro_lim` frame came from ("src", as in
     * config_pyro), or null when none has come: a rocket with no ascent
     * channel, or firmware that predates the frame, never sends one.
     */
    val pyroLimitsSource: PyroConfigSource? = null,
    // --- #915 config report ---
    // null in all three cases means "this rocket does not report it", which is
    // a real answer the UI shows as unverifiable — never a reason to invent a
    // value and present it as the vehicle's.
    val servoExtras: RocketServoExtras? = null,
    val flightStabilizationExtras: RocketFlightStabilizationExtras? = null,
    /**
     * `config_tilt`.  null = not reported: the frame comes only from a flight
     * computer whose report carries the limits, so an older one never sends
     * it and flies its compiled limits.
     */
    val flightStabilizationTilt: FlightStabilizationTilt? = null,
    /**
     * null = not reported.  EMPTY = reported, and the rocket is flying
     * rate-only.  The two must not be conflated: one means "we don't know",
     * the other means "we know, and there are none".
     */
    val rollWaypoints: List<ReportedRollWaypoint>? = null,
    // --- #1231 deployment-config provenance ---
    /** Where the pyro fields came from; see [PyroConfigSource]. */
    val pyroSource: PyroConfigSource = PyroConfigSource.UNKNOWN,
    /**
     * FC-sourced only (`"fnv"`): false = the flight computer holds no stored
     * deployment configuration and is reporting its all-disabled default —
     * which looks exactly like four channels somebody switched off, and is
     * not.  null when the source is not the FC.
     */
    val pyroStoredOnFlightComputer: Boolean? = null,
) {
    /** True when the pyro tiles show what the flight computer will fire on. */
    public val pyroIsFlightComputerSourced: Boolean
        get() = pyroSource == PyroConfigSource.FLIGHT_COMPUTER

    /**
     * True when [cameraType] is the mode the flight computer will drive
     * (#1472) — the only camera type read into the rocket's settings.
     */
    public val cameraIsFlightComputerSourced: Boolean
        get() = cameraSource == CameraTypeSource.FLIGHT_COMPUTER

    /**
     * Flight stabilization on/off as the flight computer holds it — the only value read
     * into the rocket's settings, or that a screen may present as the board's.
     * null = not vouched for (see [RocketFlightStabilizationExtras.enabled]).
     */
    public val flightStabilizationEnabledOnFlightComputer: Boolean?
        get() = flightStabilizationExtras?.enabled
}

/**
 * Source of a `config_pyro` readback (#1231) — port of iOS `PyroConfigSource`.
 * [wire] is the frame's `"src"` spelling.
 *
 * The OC's `config_pyro` frame used to be the OC echoing its own cache —
 * never the flight computer's live `pyro_config`, the struct that actually
 * fires — so a divergence between the two was invisible on every screen.  Now
 * the OC serves the FC's copy whenever the FC is up and reporting, and its own
 * cache only with the rail off or under older FC firmware.
 */
public enum class PyroConfigSource(public val wire: String?) {
    /** Pre-#1231 out computer: no `src` key. */
    UNKNOWN(null),
    OUT_COMPUTER_CACHE("oc"),
    FLIGHT_COMPUTER("fc");

    public companion object {
        public fun fromWire(src: String?): PyroConfigSource =
            values().firstOrNull { it.wire != null && it.wire == src } ?: UNKNOWN
    }
}

/**
 * Where [RocketConfig.cameraType] came from (#1472) — port of iOS
 * `CameraTypeSource`.
 *
 * The `config` frame's `"camt"` has no provenance, and on firmware before
 * #1472 it was always the out computer's copy of the last cmd 33 it relayed —
 * which the flight computer may never have applied.  Read into the rocket's
 * settings and sent back by "Send all", it could switch a GoPro rocket to
 * RunCam mode.  Since #1472 the camera type also rides `config_pyro` with a
 * `"camsrc"` key, and only a flight-computer-sourced value is read.
 */
public enum class CameraTypeSource {
    /**
     * The `config` frame's `"camt"`: no provenance, so never treated as the
     * flight computer's.  Also all a pre-#1472 out computer ever sends.
     */
    CONFIG_FRAME,
    /** config_pyro `"camsrc":"oc"`. */
    OUT_COMPUTER_CACHE,
    /** config_pyro `"camsrc":"fc"`. */
    FLIGHT_COMPUTER;

    public companion object {
        /** The `"camsrc"` wire spelling; null for anything else, including absence. */
        public fun fromWire(src: String?): CameraTypeSource? = when (src) {
            "fc" -> FLIGHT_COMPUTER
            "oc" -> OUT_COMPUTER_CACHE
            else -> null
        }
    }
}

/**
 * Parsed `"type":"config"` readback — the raw per-key values, before the
 * default-fill / sentinel / merge step in [applyTo].  Split from the apply so
 * tests can pin both halves; the demux ([TelemetryDispatch]) hands this out
 * and the session layer folds it into its cached [RocketConfig].
 */
public data class ConfigMessage(
    val sb1: Long? = null,
    val shz: Long? = null,
    val smn: Long? = null,
    val smx: Long? = null,
    val kp: Float? = null,
    val ki: Float? = null,
    val kd: Float? = null,
    val pmn: Float? = null,
    val pmx: Float? = null,
    val sen: Boolean? = null,
    val gs: Boolean? = null,
    val sensrc: String? = null,   // #1708
    val gssrc: String? = null,
    val ac: Boolean? = null,
    val rdly: Long? = null,
    val rmspd: Float? = null,
    val rcap: Float? = null,
    val kpang: Float? = null,
    val iwind: Float? = null,
    val ge: Boolean? = null,
    val camt: Long? = null,
    val irate: Long? = null,
    val irmax: Long? = null,
    val glog: Long? = null,
    val antk: Long? = null,
    val antx: Long? = null,
    val anty: Long? = null,
    val antz: Long? = null,
    val antsrc: String? = null,
    val lf: Float? = null,
    val lsf: Long? = null,
    val lbw: Float? = null,
    val lcr: Long? = null,
    val lpw: Long? = null,
    val lhd: Boolean? = null,
    val lhdw: Long? = null,
    val ltxd: Boolean? = null,
    val lts: Boolean? = null,
    val lrg: Long? = null,
    val lrs: Long? = null,
    val lro: Long? = null,
    val lrf: Long? = null,
    val lrl: Long? = null,
    val lra: Boolean? = null,
    val lrd: Long? = null,
    val lru: Long? = null,
    val lrr: Long? = null,
    val lrp: Boolean? = null,
    val lhp: Long? = null,
    val lhpa: Boolean? = null,
    val lrh: Long? = null,
    val lrk: Double? = null,
) {
    /**
     * Port of the iOS `"type":"config"` handler (BLEDevice.parseTelemetryData):
     * starts from a FRESH default [RocketConfig] — an absent key falls back to
     * the default, never to [previous] — then:
     *  - #253 sentinels: `rcap`/`kpang` <= 0 and `iwind` < 0 mean "firmware
     *    default, keep the local value" → the field keeps the default;
     *  - `irate` and `irmax` only land when they fit u16 (iOS
     *    `UInt16(exactly:)`);
     *  - LoRa fields are nullable pass-throughs (absent → null);
     *  - the pyro fields are copied from [previous] (a `config` frame never
     *    carries them — they arrive on `config_pyro`).
     *
     * Out-of-range integers are CLAMPED to the iOS field's width; iOS would
     * crash on its trapping `Int16(...)`/`UInt8(...)` inits there, which is
     * not portable behavior — see port NOTES.
     */
    public fun applyTo(previous: RocketConfig?): RocketConfig {
        val d = RocketConfig()
        // All four or none; a value the firmware would refuse reads as not
        // reported (iOS).
        val antenna = AntennaOffset.fromWire(antk, antx, anty, antz)
        return RocketConfig(
            servoBias1 = (sb1 ?: d.servoBias1.toLong()).coerceIn(-32768, 32767).toInt(),
            servoHz = (shz ?: d.servoHz.toLong()).coerceIn(-32768, 32767).toInt(),
            servoMinUs = (smn ?: d.servoMinUs.toLong()).coerceIn(-32768, 32767).toInt(),
            servoMaxUs = (smx ?: d.servoMaxUs.toLong()).coerceIn(-32768, 32767).toInt(),
            pidKp = kp ?: d.pidKp,
            pidKi = ki ?: d.pidKi,
            pidKd = kd ?: d.pidKd,
            pidMinCmd = pmn ?: d.pidMinCmd,
            pidMaxCmd = pmx ?: d.pidMaxCmd,
            servoEnabled = sen ?: d.servoEnabled,
            gainScheduleEnabled = gs ?: d.gainScheduleEnabled,
            servoEnabledFromFlightComputer = sensrc == "fc",
            gainScheduleFromFlightComputer = gssrc == "fc",
            useAngleControl = ac ?: d.useAngleControl,
            rollDelayMs = (rdly ?: d.rollDelayMs.toLong()).coerceIn(0, 0xFFFF).toInt(),
            // Absent on firmware built before the speed gate: not reported, and
            // not 0 (off).
            rollMinSpeedMps = rmspd?.takeIf { it >= 0 },
            // #253 sentinel gates — keep the default on sentinel values.
            rateCapDps = rcap?.takeIf { it > 0 } ?: d.rateCapDps,
            kpAngle = kpang?.takeIf { it > 0 } ?: d.kpAngle,
            integralSepThreshold = iwind?.takeIf { it >= 0 } ?: d.integralSepThreshold,
            rollGainsReported = rcap?.let { it > 0 } ?: false,
            flightStabilizationEnabled = ge ?: d.flightStabilizationEnabled,
            // #1472: once config_pyro has said where the camera type came from,
            // it owns the field — this frame's "camt" says nothing about its
            // source, and the config_pyro that follows it in the same burst
            // refreshes the value.  Absent (the mini has no camera) claims
            // nothing.
            cameraType = if (previous.cameraIsSourced()) previous!!.cameraType
                else (camt ?: d.cameraType.toLong()).coerceIn(0, 0xFF).toInt(),
            cameraSource = if (previous.cameraIsSourced()) previous!!.cameraSource
                else if (camt != null) CameraTypeSource.CONFIG_FRAME else null,
            imuOrientSetting = d.imuOrientSetting,   // config never carries it (iOS: fresh nil)
            imuRateHz = irate?.takeIf { it in 0..0xFFFF }?.toInt(),
            imuRateMaxHz = irmax?.takeIf { it in 0..0xFFFF }?.toInt(),
            // Only the two settings land: anything else reads as not reported (iOS).
            gnssLogSetting = glog?.takeIf { it in 0..1 }?.toInt(),
            antennaOffset = antenna,
            // Anything but "fc", absence included, is the out computer's copy.
            antennaOffsetFromFlightComputer = antenna != null && antsrc == "fc",
            loraFreqMHz = lf,
            loraSF = lsf?.coerceIn(0, 0xFF)?.toInt(),
            loraBwKHz = lbw,
            loraCR = lcr?.coerceIn(0, 0xFF)?.toInt(),
            loraTxPower = lpw?.coerceIn(-128, 127)?.toInt(),
            loraHopDisabled = lhd,                   // #106 (null if device doesn't report it)
            loraHopDwell = lhdw?.coerceIn(Int.MIN_VALUE.toLong(), Int.MAX_VALUE.toLong())?.toInt(),
            loraTxDisabled = ltxd,                   // null if firmware predates "LoRa off"
            loraTxSlots = lts,                       // null if firmware predates transmit slots
            // A config message does NOT carry pyro fields — preserve them.
            pyro1Enabled = previous?.pyro1Enabled ?: d.pyro1Enabled,
            pyro1TriggerMode = previous?.pyro1TriggerMode ?: d.pyro1TriggerMode,
            pyro1TriggerValue = previous?.pyro1TriggerValue ?: d.pyro1TriggerValue,
            pyro2Enabled = previous?.pyro2Enabled ?: d.pyro2Enabled,
            pyro2TriggerMode = previous?.pyro2TriggerMode ?: d.pyro2TriggerMode,
            pyro2TriggerValue = previous?.pyro2TriggerValue ?: d.pyro2TriggerValue,
            pyro3Enabled = previous?.pyro3Enabled ?: d.pyro3Enabled,
            pyro3TriggerMode = previous?.pyro3TriggerMode ?: d.pyro3TriggerMode,
            pyro3TriggerValue = previous?.pyro3TriggerValue ?: d.pyro3TriggerValue,
            pyro4Enabled = previous?.pyro4Enabled ?: d.pyro4Enabled,
            pyro4TriggerMode = previous?.pyro4TriggerMode ?: d.pyro4TriggerMode,
            pyro4TriggerValue = previous?.pyro4TriggerValue ?: d.pyro4TriggerValue,
            pyro1MaxTiltDeg = previous?.pyro1MaxTiltDeg,
            pyro2MaxTiltDeg = previous?.pyro2MaxTiltDeg,
            pyro3MaxTiltDeg = previous?.pyro3MaxTiltDeg,
            pyro4MaxTiltDeg = previous?.pyro4MaxTiltDeg,
            pyro1MaxTiltEverDeg = previous?.pyro1MaxTiltEverDeg,
            pyro2MaxTiltEverDeg = previous?.pyro2MaxTiltEverDeg,
            pyro3MaxTiltEverDeg = previous?.pyro3MaxTiltEverDeg,
            pyro4MaxTiltEverDeg = previous?.pyro4MaxTiltEverDeg,
            pyro1MinHeightM = previous?.pyro1MinHeightM,
            pyro2MinHeightM = previous?.pyro2MinHeightM,
            pyro3MinHeightM = previous?.pyro3MinHeightM,
            pyro4MinHeightM = previous?.pyro4MinHeightM,
            pyro1MinClimbMps = previous?.pyro1MinClimbMps,
            pyro2MinClimbMps = previous?.pyro2MinClimbMps,
            pyro3MinClimbMps = previous?.pyro3MinClimbMps,
            pyro4MinClimbMps = previous?.pyro4MinClimbMps,
            pyro1UntilTiltDeg = previous?.pyro1UntilTiltDeg,
            pyro2UntilTiltDeg = previous?.pyro2UntilTiltDeg,
            pyro3UntilTiltDeg = previous?.pyro3UntilTiltDeg,
            pyro4UntilTiltDeg = previous?.pyro4UntilTiltDeg,
            pyro1UntilMaxDelayS = previous?.pyro1UntilMaxDelayS,
            pyro2UntilMaxDelayS = previous?.pyro2UntilMaxDelayS,
            pyro3UntilMaxDelayS = previous?.pyro3UntilMaxDelayS,
            pyro4UntilMaxDelayS = previous?.pyro4UntilMaxDelayS,
            pyroLimitsSource = previous?.pyroLimitsSource,
            pyroSource = previous?.pyroSource ?: d.pyroSource,                       // #1231
            pyroStoredOnFlightComputer = previous?.pyroStoredOnFlightComputer,
            // #915: the config report rides its own frames, so a `config`
            // rebuild must carry it over rather than resetting the app to
            // "this rocket reports nothing" every readback.
            servoExtras = previous?.servoExtras,
            flightStabilizationExtras = previous?.flightStabilizationExtras,
            flightStabilizationTilt = previous?.flightStabilizationTilt,
            rollWaypoints = previous?.rollWaypoints,
        ).let { cfg ->
            // LoRa region. A base station sends its keys in this frame; a
            // rocket sends them in its own "config_region" frame right after
            // it (with them, a Mantis board's config frame would pass the BLE
            // notify limit). So a config frame without them keeps the region
            // the last config_region gave, as the pyro fields are kept.
            val region = ConfigRegionMessage(lrg, lrs, lro, lrf, lrl, lra, lrd, lru, lrr, lrp, lhp, lhpa, lrh, lrk)
            if (region.carriesAny) region.applyTo(cfg) else ConfigRegionMessage.carry(previous, cfg)
        }
    }

    private fun RocketConfig?.cameraIsSourced(): Boolean =
        this?.cameraSource == CameraTypeSource.FLIGHT_COMPUTER ||
            this?.cameraSource == CameraTypeSource.OUT_COMPUTER_CACHE

    public companion object {
        /** Field extraction; never fails (each key individually optional). */
        public fun parse(json: JsonObject): ConfigMessage = ConfigMessage(
            sb1 = JsonBridging.nsInt(json, "sb1"),
            shz = JsonBridging.nsInt(json, "shz"),
            smn = JsonBridging.nsInt(json, "smn"),
            smx = JsonBridging.nsInt(json, "smx"),
            kp = JsonBridging.parseFloatIos(json, "kp"),
            ki = JsonBridging.parseFloatIos(json, "ki"),
            kd = JsonBridging.parseFloatIos(json, "kd"),
            pmn = JsonBridging.parseFloatIos(json, "pmn"),
            pmx = JsonBridging.parseFloatIos(json, "pmx"),
            sen = JsonBridging.nsBool(json, "sen"),
            gs = JsonBridging.nsBool(json, "gs"),
            sensrc = JsonBridging.nsString(json, "sensrc"),
            gssrc = JsonBridging.nsString(json, "gssrc"),
            ac = JsonBridging.nsBool(json, "ac"),
            rdly = JsonBridging.nsInt(json, "rdly"),
            rmspd = JsonBridging.parseFloatIos(json, "rmspd"),
            rcap = JsonBridging.parseFloatIos(json, "rcap"),
            kpang = JsonBridging.parseFloatIos(json, "kpang"),
            iwind = JsonBridging.parseFloatIos(json, "iwind"),
            ge = JsonBridging.nsBool(json, "ge"),
            camt = JsonBridging.nsInt(json, "camt"),
            irate = JsonBridging.nsInt(json, "irate"),
            irmax = JsonBridging.nsInt(json, "irmax"),
            glog = JsonBridging.nsInt(json, "glog"),
            antk = JsonBridging.nsInt(json, "antk"),
            antx = JsonBridging.nsInt(json, "antx"),
            anty = JsonBridging.nsInt(json, "anty"),
            antz = JsonBridging.nsInt(json, "antz"),
            antsrc = JsonBridging.nsString(json, "antsrc"),
            lf = JsonBridging.parseFloatIos(json, "lf"),
            lsf = JsonBridging.nsInt(json, "lsf"),
            lbw = JsonBridging.parseFloatIos(json, "lbw"),
            lcr = JsonBridging.nsInt(json, "lcr"),
            lpw = JsonBridging.nsInt(json, "lpw"),
            lhd = JsonBridging.nsBool(json, "lhd"),
            lhdw = JsonBridging.nsInt(json, "lhdw"),
            ltxd = JsonBridging.nsBool(json, "ltxd"),
            lts = JsonBridging.nsBool(json, "lts"),
            lrg = JsonBridging.nsInt(json, "lrg"),
            lrs = JsonBridging.nsInt(json, "lrs"),
            lro = JsonBridging.nsInt(json, "lro"),
            lrf = JsonBridging.nsInt(json, "lrf"),
            lrl = JsonBridging.nsInt(json, "lrl"),
            lra = JsonBridging.nsBool(json, "lra"),
            lrd = JsonBridging.nsInt(json, "lrd"),
            lru = JsonBridging.nsInt(json, "lru"),
            lrr = JsonBridging.nsInt(json, "lrr"),
            lrp = JsonBridging.nsBool(json, "lrp"),
            lhp = JsonBridging.nsInt(json, "lhp"),
            lhpa = JsonBridging.nsBool(json, "lhpa"),
            lrh = JsonBridging.nsInt(json, "lrh"),
            lrk = JsonBridging.nsDouble(json, "lrk"),
        )
    }
}

/**
 * Parsed `"type":"config_pyro"` readback (4 channels).  Unlike
 * [ConfigMessage], [applyTo] EDITS the previous config in place — absent keys
 * keep the previous channel values, and every non-pyro field is preserved.
 */
public data class ConfigPyroMessage(
    val p1e: Boolean? = null,
    val p1m: Long? = null,
    val p1v: Float? = null,
    val p2e: Boolean? = null,
    val p2m: Long? = null,
    val p2v: Float? = null,
    val p3e: Boolean? = null,
    val p3m: Long? = null,
    val p3v: Float? = null,
    val p4e: Boolean? = null,
    val p4m: Long? = null,
    val p4v: Float? = null,
    /** The max tilts when it fires, `"p<n>t"`: sent only for a channel in an
     *  ascent mode (staging / air start), whose `"p<n>v"` then has 2
     *  decimals. */
    val p1t: Long? = null,
    val p2t: Long? = null,
    val p3t: Long? = null,
    val p4t: Long? = null,
    /** #1231 `"src"`: "fc" / "oc"; null on an OC that predates the key. */
    val src: String? = null,
    /** #1231 `"fnv"`: FC-sourced only — the FC's copy is a stored record. */
    val fnv: Boolean? = null,
    /** #1472 camera type, which rides this frame with its own source. */
    val camt: Long? = null,
    /** #1472 `"camsrc"`: "fc" / "oc"; null on an OC that predates the key. */
    val camsrc: String? = null,
) {
    /**
     * Port of the iOS `"type":"config_pyro"` handler: base is [previous] (or
     * a fresh default when no config exists yet), pyro fields overridden only
     * where present.  Modes are clamped to u8 (iOS traps — see NOTES).  A
     * tilt when it fires, too; one the frame does not carry (a recovery
     * channel's, or an out computer's that predates the ascent modes) keeps
     * the value held, never 0.  The since-launch tilts and the floors ride
     * [ConfigPyroLimMessage], and this frame leaves them as they are.
     */
    public fun applyTo(previous: RocketConfig?): RocketConfig {
        val base = previous ?: RocketConfig()
        fun mode(v: Long?, current: Int): Int = (v ?: current.toLong()).coerceIn(0, 0xFF).toInt()
        fun tilt(v: Long?, current: Int?): Int? = v?.coerceIn(0, 0xFF)?.toInt() ?: current
        // #1231: no key = an OC that predates it, which is NOT the same as the
        // OC's cache — only "oc" positively says the FC was not consulted.
        val source = PyroConfigSource.fromWire(src)
        // #1472: the camera type has its OWN source key (a v2 flight computer
        // reports pyro but not camera).  Only a frame that says where it came
        // from may set it; an OC that predates the key leaves it alone.
        val camSource = CameraTypeSource.fromWire(camsrc)
        val camSet = camt != null && camSource != null
        return base.copy(
            pyro1Enabled = p1e ?: base.pyro1Enabled,
            pyro1TriggerMode = mode(p1m, base.pyro1TriggerMode),
            pyro1TriggerValue = p1v ?: base.pyro1TriggerValue,
            pyro2Enabled = p2e ?: base.pyro2Enabled,
            pyro2TriggerMode = mode(p2m, base.pyro2TriggerMode),
            pyro2TriggerValue = p2v ?: base.pyro2TriggerValue,
            pyro3Enabled = p3e ?: base.pyro3Enabled,
            pyro3TriggerMode = mode(p3m, base.pyro3TriggerMode),
            pyro3TriggerValue = p3v ?: base.pyro3TriggerValue,
            pyro4Enabled = p4e ?: base.pyro4Enabled,
            pyro4TriggerMode = mode(p4m, base.pyro4TriggerMode),
            pyro4TriggerValue = p4v ?: base.pyro4TriggerValue,
            pyro1MaxTiltDeg = tilt(p1t, base.pyro1MaxTiltDeg),
            pyro2MaxTiltDeg = tilt(p2t, base.pyro2MaxTiltDeg),
            pyro3MaxTiltDeg = tilt(p3t, base.pyro3MaxTiltDeg),
            pyro4MaxTiltDeg = tilt(p4t, base.pyro4MaxTiltDeg),
            pyroSource = source,
            pyroStoredOnFlightComputer = if (source == PyroConfigSource.FLIGHT_COMPUTER) fnv else null,
            cameraType = if (camSet) camt!!.coerceIn(0, 0xFF).toInt() else base.cameraType,
            cameraSource = if (camSet) camSource else base.cameraSource,
        )
    }

    public companion object {
        /** Field extraction; never fails (each key individually optional). */
        public fun parse(json: JsonObject): ConfigPyroMessage = ConfigPyroMessage(
            p1e = JsonBridging.nsBool(json, "p1e"),
            p1m = JsonBridging.nsInt(json, "p1m"),
            p1v = JsonBridging.parseFloatIos(json, "p1v"),
            p2e = JsonBridging.nsBool(json, "p2e"),
            p2m = JsonBridging.nsInt(json, "p2m"),
            p2v = JsonBridging.parseFloatIos(json, "p2v"),
            p3e = JsonBridging.nsBool(json, "p3e"),
            p3m = JsonBridging.nsInt(json, "p3m"),
            p3v = JsonBridging.parseFloatIos(json, "p3v"),
            p4e = JsonBridging.nsBool(json, "p4e"),
            p4m = JsonBridging.nsInt(json, "p4m"),
            p4v = JsonBridging.parseFloatIos(json, "p4v"),
            p1t = JsonBridging.nsInt(json, "p1t"),
            p2t = JsonBridging.nsInt(json, "p2t"),
            p3t = JsonBridging.nsInt(json, "p3t"),
            p4t = JsonBridging.nsInt(json, "p4t"),
            src = JsonBridging.nsString(json, "src"),
            fnv = JsonBridging.nsBool(json, "fnv"),
            camt = JsonBridging.nsInt(json, "camt"),
            camsrc = JsonBridging.nsString(json, "camsrc"),
        )
    }
}

/**
 * The LoRa region keys (lora-region-ble-protocol.md): a rocket's own
 * `"type":"config_region"` readback, sent right after `"config"`, and the same
 * keys inside a base station's `"config"`. The battery type rides in a
 * rocket's frame too. [applyTo] replaces every one of these
 * fields with what this frame says (an absent key reads as not reported: "lrf"
 * is absent until a good fix, "lrl" with no region) and edits nothing else. A
 * value out of range reads as not reported rather than as some region. iOS
 * `BLEDevice.decodeLoraRegion`.
 */
public data class ConfigRegionMessage(
    val lrg: Long? = null,
    val lrs: Long? = null,
    val lro: Long? = null,
    val lrf: Long? = null,
    val lrl: Long? = null,
    val lra: Boolean? = null,
    val lrd: Long? = null,
    val lru: Long? = null,
    val lrr: Long? = null,
    val lrp: Boolean? = null,
    val lhp: Long? = null,
    val lhpa: Boolean? = null,
    val lrh: Long? = null,
    val lrk: Double? = null,
    val bty: Long? = null,
) {
    /** The battery type this frame gives; one this app does not know reads as not reported. */
    private val battery: BatteryType?
        get() = if (bty == NEVER_SET) BatteryType.LIPO else BatteryType.entries.firstOrNull { it.raw.toLong() == bty }

    /** Whether the frame carries any region key at all. */
    public val carriesAny: Boolean
        get() = lrg != null || lrs != null || lro != null || lrf != null || lrl != null ||
            lra != null || lrd != null || lru != null || lrr != null || lrp != null ||
            lhp != null || lhpa != null || lrh != null || lrk != null

    public fun applyTo(previous: RocketConfig?): RocketConfig = (previous ?: RocketConfig()).copy(
        loraRegion = lrg.regionCode(),
        loraRegionSource = lrs?.takeIf { it in 0L..4L }?.toInt(),
        loraRegionOverride = lro.regionCode(),
        loraRegionFix = lrf.regionCode(),
        loraPowerLimitDbm = lrl?.takeIf { it in Int.MIN_VALUE.toLong()..Int.MAX_VALUE.toLong() }?.toInt(),
        loraPowerAboveLimit = lra,
        loraDutyPermille = lrd?.takeIf { it in 0L..Int.MAX_VALUE.toLong() }?.toInt(),
        loraAirtimeUsedMs = lru?.takeIf { it in 0L..Int.MAX_VALUE.toLong() }?.toInt(),
        loraRocketRegion = lrr.regionCode(),
        loraPadFullRate = lrp,
        // The hopping power rides with the region keys (a rocket's "config"
        // frame is near the notify limit). Outside the int8 range reads as
        // not reported.
        loraHopTxPower = lhp?.takeIf { it in -128L..127L }?.toInt(),
        loraHopTxAuto = lhpa,
        loraRegionHeld = lrh?.takeIf { it in 1L..255L }?.toInt(),
        loraKeptMHz = lrk?.takeIf { it > 0.0 },
        batteryType = battery?.raw,
        batteryTypeNeverSet = bty == NEVER_SET,
    )

    private fun Long?.regionCode(): Int? = this?.takeIf { it in 0L..255L }?.toInt()

    public companion object {
        /** "bty" of a board nobody has set a battery type on. */
        private const val NEVER_SET = -1L

        public fun parse(json: JsonObject): ConfigRegionMessage = ConfigRegionMessage(
            lrg = JsonBridging.nsInt(json, "lrg"),
            lrs = JsonBridging.nsInt(json, "lrs"),
            lro = JsonBridging.nsInt(json, "lro"),
            lrf = JsonBridging.nsInt(json, "lrf"),
            lrl = JsonBridging.nsInt(json, "lrl"),
            lra = JsonBridging.nsBool(json, "lra"),
            lrd = JsonBridging.nsInt(json, "lrd"),
            lru = JsonBridging.nsInt(json, "lru"),
            lrr = JsonBridging.nsInt(json, "lrr"),
            lrp = JsonBridging.nsBool(json, "lrp"),
            lhp = JsonBridging.nsInt(json, "lhp"),
            lhpa = JsonBridging.nsBool(json, "lhpa"),
            lrh = JsonBridging.nsInt(json, "lrh"),
            lrk = JsonBridging.nsDouble(json, "lrk"),
            bty = JsonBridging.nsInt(json, "bty"),
        )

        /** [into] with [from]'s fields of this frame (none when [from] is null). */
        public fun carry(from: RocketConfig?, into: RocketConfig): RocketConfig = into.copy(
            loraRegion = from?.loraRegion,
            loraRegionSource = from?.loraRegionSource,
            loraRegionOverride = from?.loraRegionOverride,
            loraRegionFix = from?.loraRegionFix,
            loraPowerLimitDbm = from?.loraPowerLimitDbm,
            loraPowerAboveLimit = from?.loraPowerAboveLimit,
            loraDutyPermille = from?.loraDutyPermille,
            loraAirtimeUsedMs = from?.loraAirtimeUsedMs,
            loraRocketRegion = from?.loraRocketRegion,
            loraPadFullRate = from?.loraPadFullRate,
            loraHopTxPower = from?.loraHopTxPower,
            loraHopTxAuto = from?.loraHopTxAuto,
            loraRegionHeld = from?.loraRegionHeld,
            loraKeptMHz = from?.loraKeptMHz,
            batteryType = from?.batteryType,
            batteryTypeNeverSet = from?.batteryTypeNeverSet == true,
        )
    }
}

/**
 * Parsed `"type":"config_pyro_lim"` readback: the ascent channels' limits
 * that do not fit `config_pyro` (already 243 bytes at its longest, and these
 * keys would take it past what some BLE links carry), sent by the out
 * computer right after it.  `"p<n>te"` the max tilt since launch (whole
 * degrees), `"p<n>h"` the min height above the pad (m) and `"p<n>c"` the min
 * climb rate (m/s), both 1 decimal; `"p<n>ut"` the "Delay until predicted
 * tilt" predicted tilt (whole degrees, 0 = off) and `"p<n>um"` its max delay
 * (s, 2 decimals; read only when `"p<n>ut"` is not 0); `"src"` as in
 * config_pyro.
 *
 * It carries only the channels in an ascent mode, and comes only when one
 * is and the source knows the limits: a rocket with no ascent channel, or
 * firmware that predates the frame, never sends it, and the fields stay
 * null ("not reported").  [applyTo] edits only these fields: a key the frame
 * does not carry keeps the value held, as config_pyro's "p<n>t" does.
 */
public data class ConfigPyroLimMessage(
    val p1te: Long? = null,
    val p2te: Long? = null,
    val p3te: Long? = null,
    val p4te: Long? = null,
    val p1h: Float? = null,
    val p2h: Float? = null,
    val p3h: Float? = null,
    val p4h: Float? = null,
    val p1c: Float? = null,
    val p2c: Float? = null,
    val p3c: Float? = null,
    val p4c: Float? = null,
    val p1ut: Long? = null,
    val p2ut: Long? = null,
    val p3ut: Long? = null,
    val p4ut: Long? = null,
    val p1um: Float? = null,
    val p2um: Float? = null,
    val p3um: Float? = null,
    val p4um: Float? = null,
    val src: String? = null,
) {
    public fun applyTo(previous: RocketConfig?): RocketConfig {
        val base = previous ?: RocketConfig()
        fun tilt(v: Long?, current: Int?): Int? = v?.coerceIn(0, 0xFF)?.toInt() ?: current
        return base.copy(
            pyro1MaxTiltEverDeg = tilt(p1te, base.pyro1MaxTiltEverDeg),
            pyro2MaxTiltEverDeg = tilt(p2te, base.pyro2MaxTiltEverDeg),
            pyro3MaxTiltEverDeg = tilt(p3te, base.pyro3MaxTiltEverDeg),
            pyro4MaxTiltEverDeg = tilt(p4te, base.pyro4MaxTiltEverDeg),
            pyro1MinHeightM = p1h ?: base.pyro1MinHeightM,
            pyro2MinHeightM = p2h ?: base.pyro2MinHeightM,
            pyro3MinHeightM = p3h ?: base.pyro3MinHeightM,
            pyro4MinHeightM = p4h ?: base.pyro4MinHeightM,
            pyro1MinClimbMps = p1c ?: base.pyro1MinClimbMps,
            pyro2MinClimbMps = p2c ?: base.pyro2MinClimbMps,
            pyro3MinClimbMps = p3c ?: base.pyro3MinClimbMps,
            pyro4MinClimbMps = p4c ?: base.pyro4MinClimbMps,
            pyro1UntilTiltDeg = tilt(p1ut, base.pyro1UntilTiltDeg),
            pyro2UntilTiltDeg = tilt(p2ut, base.pyro2UntilTiltDeg),
            pyro3UntilTiltDeg = tilt(p3ut, base.pyro3UntilTiltDeg),
            pyro4UntilTiltDeg = tilt(p4ut, base.pyro4UntilTiltDeg),
            pyro1UntilMaxDelayS = p1um ?: base.pyro1UntilMaxDelayS,
            pyro2UntilMaxDelayS = p2um ?: base.pyro2UntilMaxDelayS,
            pyro3UntilMaxDelayS = p3um ?: base.pyro3UntilMaxDelayS,
            pyro4UntilMaxDelayS = p4um ?: base.pyro4UntilMaxDelayS,
            pyroLimitsSource = PyroConfigSource.fromWire(src),
        )
    }

    public companion object {
        /** Field extraction; never fails (each key individually optional). */
        public fun parse(json: JsonObject): ConfigPyroLimMessage = ConfigPyroLimMessage(
            p1te = JsonBridging.nsInt(json, "p1te"),
            p2te = JsonBridging.nsInt(json, "p2te"),
            p3te = JsonBridging.nsInt(json, "p3te"),
            p4te = JsonBridging.nsInt(json, "p4te"),
            p1h = JsonBridging.parseFloatIos(json, "p1h"),
            p2h = JsonBridging.parseFloatIos(json, "p2h"),
            p3h = JsonBridging.parseFloatIos(json, "p3h"),
            p4h = JsonBridging.parseFloatIos(json, "p4h"),
            p1c = JsonBridging.parseFloatIos(json, "p1c"),
            p2c = JsonBridging.parseFloatIos(json, "p2c"),
            p3c = JsonBridging.parseFloatIos(json, "p3c"),
            p4c = JsonBridging.parseFloatIos(json, "p4c"),
            p1ut = JsonBridging.nsInt(json, "p1ut"),
            p2ut = JsonBridging.nsInt(json, "p2ut"),
            p3ut = JsonBridging.nsInt(json, "p3ut"),
            p4ut = JsonBridging.nsInt(json, "p4ut"),
            // A max delay that is not a finite number is not one: the value
            // held stays, so none is ever stored as NaN.
            p1um = JsonBridging.parseFloatIos(json, "p1um")?.takeIf { it.isFinite() },
            p2um = JsonBridging.parseFloatIos(json, "p2um")?.takeIf { it.isFinite() },
            p3um = JsonBridging.parseFloatIos(json, "p3um")?.takeIf { it.isFinite() },
            p4um = JsonBridging.parseFloatIos(json, "p4um")?.takeIf { it.isFinite() },
            src = JsonBridging.nsString(json, "src"),
        )
    }
}

/**
 * Parsed `"type":"config_servo"` readback (#915) — servo trim 2-4, fin travel
 * and fin layout.  Port of the iOS handler in BLEDevice: every key is
 * required, and a frame missing any of them leaves the group null ("not
 * reported") rather than half-filled.  The legacy `snd` key (piezo sounds,
 * retired) is still sent by some firmware for older apps and is ignored.  A half-filled group would be shown as
 * VERIFIED, which is worse than admitting we cannot see it.
 */
public object ConfigServoMessage {
    public fun parse(json: JsonObject): RocketServoExtras? {
        val az = JsonBridging.floatArray(json, "faz") ?: return null
        if (az.size != 4) return null
        val b2 = JsonBridging.nsInt(json, "sb2") ?: return null
        val b3 = JsonBridging.nsInt(json, "sb3") ?: return null
        val b4 = JsonBridging.nsInt(json, "sb4") ?: return null
        val fmn = JsonBridging.parseFloatIos(json, "fmn") ?: return null
        val fmx = JsonBridging.parseFloatIos(json, "fmx") ?: return null
        val frv = JsonBridging.nsInt(json, "frv") ?: return null
        val frrv = JsonBridging.nsInt(json, "frrv") ?: return null
        return RocketServoExtras(
            bias2 = b2.coerceIn(-32768, 32767).toInt(),
            bias3 = b3.coerceIn(-32768, 32767).toInt(),
            bias4 = b4.coerceIn(-32768, 32767).toInt(),
            finMinDeg = fmn, finMaxDeg = fmx,
            finAzimuths = az,
            finReverseMask = frv.coerceIn(0, 0xFF).toInt(),
            finRollReverseMask = frrv.coerceIn(0, 0xFF).toInt(),
        )
    }
}

/** Parsed `"type":"config_guid"` readback (#915) — the PN / station-keep set. */
public object ConfigGuidMessage {
    public fun parse(json: JsonObject): RocketFlightStabilizationExtras? {
        val ng = JsonBridging.parseFloatIos(json, "gng") ?: return null
        val ma = JsonBridging.parseFloatIos(json, "gma") ?: return null
        val af = JsonBridging.parseFloatIos(json, "gaf") ?: return null
        val mf = JsonBridging.parseFloatIos(json, "gmf") ?: return null
        val ms = JsonBridging.parseFloatIos(json, "gms") ?: return null
        val cd = JsonBridging.nsInt(json, "gcd") ?: return null
        val tm = JsonBridging.nsInt(json, "gtm") ?: return null
        val te = JsonBridging.parseFloatIos(json, "gte") ?: return null
        val tn = JsonBridging.parseFloatIos(json, "gtn") ?: return null
        val ta = JsonBridging.parseFloatIos(json, "gta") ?: return null
        val kp = JsonBridging.parseFloatIos(json, "gkp") ?: return null
        val kd = JsonBridging.parseFloatIos(json, "gkd") ?: return null
        val law = JsonBridging.nsInt(json, "glw") ?: return null
        return RocketFlightStabilizationExtras(
            navGain = ng, maxAccel = ma, accelToFin = af, maxFinDeg = mf,
            minSpeed = ms, coastDelayMs = cd.coerceIn(0, 0xFFFF).toInt(),
            targetMode = tm.coerceIn(0, 0xFF).toInt(),
            targetE = te, targetN = tn, targetAltM = ta,
            kpPos = kp, kdVel = kd, flightStabilizationLaw = law.coerceIn(0, 0xFF).toInt(),
            enabled = JsonBridging.nsBool(json, "gen"),
        )
    }
}

/**
 * Parsed `"type":"config_tilt"` readback — the flight stabilization tilt limits
 * (`"gtlb"` boost, `"gtlc"` coast).  Both keys are required.  Firmware with the
 * additions to the guided fin command sends all four with them (`"gfs"`,
 * `"grd"`, `"gbt"`, `"gpl"`); without all four, none.
 */
public object ConfigTiltMessage {
    public fun parse(json: JsonObject): FlightStabilizationTilt? {
        val boost = JsonBridging.parseFloatIos(json, "gtlb") ?: return null
        val coast = JsonBridging.parseFloatIos(json, "gtlc") ?: return null
        return FlightStabilizationTilt(boostDeg = boost, coastDeg = coast, rateTilt = rateTilt(json))
    }

    private fun rateTilt(json: JsonObject): FlightStabilizationRateTilt? {
        val fallSpeed = JsonBridging.parseFloatIos(json, "gfs") ?: return null
        val damp = JsonBridging.parseFloatIos(json, "grd") ?: return null
        val tilt = JsonBridging.parseFloatIos(json, "gbt") ?: return null
        val pulse = JsonBridging.parseFloatIos(json, "gpl") ?: return null
        return FlightStabilizationRateTilt(fallSpeed, damp, tilt, pulse)
    }
}

/**
 * Parsed `"type":"config_roll"` readback (#915).  An EMPTY list is a real
 * answer — this rocket is flying rate-only — and must be distinguishable from
 * null ("this rocket does not report waypoints").
 */
public object ConfigRollMessage {
    public fun parse(json: JsonObject): List<ReportedRollWaypoint>? {
        val n = JsonBridging.nsInt(json, "n")?.toInt() ?: return null
        val raw = json["wp"] as? kotlinx.serialization.json.JsonArray ?: return null
        val out = mutableListOf<ReportedRollWaypoint>()
        for (entry in raw.take(n.coerceAtLeast(0))) {
            val pair = entry as? kotlinx.serialization.json.JsonArray ?: continue
            if (pair.size != 2) continue
            val t = JsonBridging.floatOf(pair[0]) ?: continue
            val a = JsonBridging.floatOf(pair[1]) ?: continue
            out += ReportedRollWaypoint(t, a)
        }
        return out
    }
}
