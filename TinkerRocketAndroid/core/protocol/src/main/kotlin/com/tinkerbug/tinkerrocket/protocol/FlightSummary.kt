package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import java.math.BigDecimal
import java.math.RoundingMode
import kotlin.math.abs
import kotlin.math.floor
import kotlin.math.log10
import kotlin.math.pow

/*
 * Flight summary sidecar — port of the FlightSummary / FlightSettings structs
 * in iOS CSVGenerator.swift (#165, #196, #142).
 *
 * JSON parity contract: iOS writes the sidecar with a synthesized-Codable
 * JSONEncoder (.prettyPrinted, .sortedKeys).  Synthesized Codable encodes
 * optional properties with `encodeIfPresent`, which OMITS the key entirely
 * when the value is nil (it does NOT emit an explicit `null`) — despite what
 * some iOS-side comments say ("JSON emits null"); the CODE's behavior is the
 * reference.  [toJson] therefore omits absent keys and sorts keys at every
 * nesting level.  Semantic key/value parity is guaranteed; byte-for-byte
 * formatting (indent width, `5` vs `5.0` for whole doubles) is not.
 */

/**
 * Round a float32 to [digits] significant figures so the JSON shows clean
 * gains (e.g. 0.04, not 0.039999999105930) instead of float32→Double noise.
 * Port of iOS `sigFig` — Swift `.rounded()` is ties-away-from-zero on the
 * exact binary value, reproduced here via BigDecimal HALF_UP (Kotlin's
 * `kotlin.math.round` is rint/half-even and would diverge on exact ties).
 */
internal fun sigFig(v: Float, digits: Int = 6): Double {
    val d = v.toDouble()
    if (d == 0.0 || !d.isFinite()) return d
    val mag = floor(log10(abs(d)))
    val factor = 10.0.pow((digits - 1) - mag)
    return roundAwayFromZero(d * factor) / factor
}

private fun roundAwayFromZero(x: Double): Double =
    BigDecimal(x).setScale(0, RoundingMode.HALF_UP).toDouble()

/** Sorted-key, absent-key-omitting object builder (mirrors iOS .sortedKeys + encodeIfPresent). */
internal fun jsonObj(vararg entries: Pair<String, JsonElement?>): JsonObject =
    JsonObject(
        entries.mapNotNull { (k, v) -> v?.let { k to it } }
            .sortedBy { it.first }
            .toMap(),
    )

internal val prettyJson = Json {
    prettyPrint = true
    prettyPrintIndent = "  "
}

/**
 * Per-flight summary sidecar (`.json` next to the CSV).
 * Kotlin properties are camelCase; the wire/JSON keys are the exact iOS
 * Codable names (snake_case), emitted by [toJson].
 */
public data class FlightSummary(
    /** Maximum pressure altitude above ground level (meters). */
    val maxAltitudeM: Double?,
    /** Maximum 3D speed from EKF velocity estimate (m/s). */
    val maxSpeedMps: Double?,
    /** Time from launch to motor burnout (seconds) — first NSF_BURNOUT latch (#196). */
    val burnoutTimeS: Double?,
    /** Time from launch to apogee (seconds) — first master voted apogee latch (#142). */
    val apogeeTimeS: Double?,
    /**
     * Runtime roll-control / IMU settings the FC flew with, snapshotted into
     * the log at launch (#165). null for flights logged before the firmware
     * emitted the settings frame.
     */
    val settings: FlightSettings?,
    /**
     * #1658: the rocket and computer this flight came from. The converter
     * fills the out computer's part and the GNSS receiver from the log's own
     * records (firmware that writes them); the app adds the rest at download.
     * null when neither knows, and for flights downloaded before this existed.
     */
    val source: FlightSource? = null,
    // T08-S8 (#2157), by FlightNumbers. What the log can't support is left out.
    val summaryVersion: Int? = null,
    /** The highest acceleration along the rocket held under thrust (m/s²). */
    val maxThrustAccelMps2: Double? = null,
    /** Time from launch to the flight computer's landed flag (seconds). */
    val flightTimeS: Double? = null,
    /** The descent under a drogue (m/s), where a main slowed it later. */
    val descentRateDrogueMps: Double? = null,
    /** The descent under the main, or the whole way in with one parachute (m/s). */
    val descentRateMainMps: Double? = null,
    /** The last position in the log. */
    val landing: FlightLanding? = null,
    /** The pyro channels that fired after launch; empty when none did. */
    val pyroEvents: List<FlightPyroEvent>? = null,
    /**
     * #2210: what the frames the rocket recorded as sent say of the flight;
     * its frame list is empty for a log without any. [FlightPairing] puts the
     * flight together with the base station log that heard those frames.
     */
    val radio: FlightRadio? = null,
    /**
     * #2210: the base station logs put on this flight by hand, and taken off
     * it. The ones the app puts on by itself are not written down: they are
     * worked out from the two summaries each time.
     */
    val baseLogs: FlightBaseLogs? = null,
) {
    public fun toJsonObject(): JsonObject = jsonObj(
        "summary_version" to summaryVersion?.let(::JsonPrimitive),
        "max_thrust_accel_mps2" to maxThrustAccelMps2?.let(::JsonPrimitive),
        "flight_time_s" to flightTimeS?.let(::JsonPrimitive),
        "descent_rate_drogue_mps" to descentRateDrogueMps?.let(::JsonPrimitive),
        "descent_rate_main_mps" to descentRateMainMps?.let(::JsonPrimitive),
        "landing" to landing?.toJsonObject(),
        "pyro_events" to pyroEvents?.let { events -> JsonArray(events.map { it.toJsonObject() }) },
        "max_altitude_m" to maxAltitudeM?.let(::JsonPrimitive),
        "max_speed_mps" to maxSpeedMps?.let(::JsonPrimitive),
        "burnout_time_s" to burnoutTimeS?.let(::JsonPrimitive),
        "apogee_time_s" to apogeeTimeS?.let(::JsonPrimitive),
        "settings" to settings?.toJsonObject(),
        "source" to source?.toJsonObject(),
        "radio" to radio?.toJsonObject(),
        "base_logs" to baseLogs?.toJsonObject(),
    )

    /** Pretty-printed sidecar JSON — same keys/values as iOS `writeSummary`. */
    public fun toJson(): String =
        prettyJson.encodeToString(JsonObject.serializer(), toJsonObject())

    public companion object {
        /**
         * Which numbers this file holds: from 2 on those from
         * maxThrustAccelMps2 on, from 3 on a max altitude without the pressure
         * pulse of a motor's own ejection charge, from 4 on what the radio
         * frames say ([radio]; a base station log's summary has the same on
         * each flight it heard, #2210). The app works an older one out again
         * from the kept log (FlightCache.refreshSummary).
         */
        public const val CURRENT_VERSION: Int = 4

        /**
         * #1658: the sidecar's `source` block, read on its own like the
         * headline numbers so neither can blank the other. null when absent
         * or unreadable.
         */
        public fun sourceFromJson(text: String): FlightSource? = try {
            ((Json.parseToJsonElement(text) as? JsonObject)?.get("source") as? JsonObject)
                ?.let(FlightSource::fromJsonObject)
        } catch (_: Exception) {
            null
        }

        /**
         * #1658: `settings.board`, the FC's board revision from the log. null
         * for a summary written before it existed; the caller can then read
         * the log itself.
         */
        public fun boardFromJson(text: String): String? = try {
            (((Json.parseToJsonElement(text) as? JsonObject)?.get("settings") as? JsonObject)
                ?.get("board") as? JsonPrimitive)?.takeIf { it.isString }?.content
        } catch (_: Exception) {
            null
        }
    }
}

/**
 * #1658: where a flight came from. Filled from the live identity of the
 * computer the app was downloading from (config_identity, fc_identity) and the
 * rocket its board flies in. Every field is optional and omitted when
 * unknown, so "not reported" never reads as a value. Keys match iOS
 * `FlightSource` in CSVGenerator.swift.
 */
public data class FlightSource(
    /** Last 4 bytes of the out computer's MAC, hex ("a1cae150"). */
    val unitId: String? = null,
    /** The out computer's unit name ("TR-R-e150" until renamed). */
    val unitName: String? = null,
    /** The name of the rocket that board was in at download, else of its last. */
    val rocketProfile: String? = null,
    val rocketId: Int? = null,
    /**
     * #2210: the radio network the rocket was on, and the flight ID its rocket
     * listed this flight with ("fid"; null: none, or an older rocket).
     */
    val networkId: Int? = null,
    val flightId: Int? = null,
    /** Provisioned board revisions (#773), e.g. "V9" or "M1 (asserted)". */
    val fcBoard: String? = null,
    val ocBoard: String? = null,
    /** Firmware stamps, "<sha>[-dirty]+<build>". */
    val fcFw: String? = null,
    val ocFw: String? = null,
    /**
     * The GNSS receiver the flight flew with ("u-blox", "mosaic-G5"), from the
     * log's PCX_GNSS record; "none" when that says no receiver was running.
     * Without the record, the one the flight computer reports at download.
     */
    val fcGnss: String? = null,
    /**
     * #2054: that receiver's own firmware version ("3.6.0 1.7.33 230831" for a
     * PX1105R/PX100; null for receivers that report none). Log-only — it has no
     * live fc_identity field. It does NOT distinguish the e5weak image from its
     * base (a provenance stamp, not image verification).
     */
    val fcGnssFw: String? = null,
    /** When this phone downloaded the flight, ISO 8601 UTC. */
    val downloadedAt: String? = null,
) {
    /** The name a list shows beside the date: the rocket, else the computer's unit name. */
    val rocketLabel: String? get() = rocketProfile ?: unitName

    public fun toJsonObject(): JsonObject = jsonObj(
        "unit_id" to unitId?.let(::JsonPrimitive),
        "unit_name" to unitName?.let(::JsonPrimitive),
        "rocket_profile" to rocketProfile?.let(::JsonPrimitive),
        "rocket_id" to rocketId?.let(::JsonPrimitive),
        "network_id" to networkId?.let(::JsonPrimitive),
        "flight_id" to flightId?.let(::JsonPrimitive),
        "fc_board" to fcBoard?.let(::JsonPrimitive),
        "oc_board" to ocBoard?.let(::JsonPrimitive),
        "fc_fw" to fcFw?.let(::JsonPrimitive),
        "oc_fw" to ocFw?.let(::JsonPrimitive),
        "fc_gnss" to fcGnss?.let(::JsonPrimitive),
        "fc_gnss_fw" to fcGnssFw?.let(::JsonPrimitive),
        "downloaded_at" to downloadedAt?.let(::JsonPrimitive),
    )

    public companion object {
        /** The out computer's part, from its record in the log (#1658 step 3). */
        public fun fromLog(id: OcIdentityData): FlightSource = FlightSource(
            unitId = id.unitId.ifEmpty { null },
            unitName = id.unitName.ifEmpty { null },
            rocketId = id.rocketId,
            // #2210: 0 is no network set, and no word on which it was.
            networkId = id.networkId.takeIf { it != 0 },
            ocBoard = if (id.boardRevCode == 0) null else id.boardRevName,
            ocFw = id.fwVersion.ifEmpty { null },
        )

        /**
         * The log's record wins for what it knows: the computer that wrote the
         * log, its name and IDs as they were at the flight, its board and
         * firmware, and the GNSS receiver that flew (another may be fitted by
         * the download). The live identity at download fills the rest (the
         * rocket, the flight computer, when) and anything the log lacks.
         * Same as iOS `FlightSource.merged`.
         */
        public fun merged(log: FlightSource?, live: FlightSource?): FlightSource? {
            if (log == null) return live
            if (live == null) return log
            return FlightSource(
                unitId = log.unitId ?: live.unitId,
                unitName = log.unitName ?: live.unitName,
                rocketProfile = live.rocketProfile ?: log.rocketProfile,
                rocketId = log.rocketId ?: live.rocketId,
                networkId = log.networkId ?: live.networkId,
                flightId = live.flightId ?: log.flightId,
                fcBoard = live.fcBoard ?: log.fcBoard,
                ocBoard = log.ocBoard ?: live.ocBoard,
                fcFw = live.fcFw ?: log.fcFw,
                ocFw = log.ocFw ?: live.ocFw,
                fcGnss = log.fcGnss ?: live.fcGnss,
                fcGnssFw = log.fcGnssFw ?: live.fcGnssFw,
                downloadedAt = live.downloadedAt ?: log.downloadedAt,
            )
        }

        public fun fromJsonObject(obj: JsonObject): FlightSource {
            fun s(key: String): String? =
                (obj[key] as? JsonPrimitive)?.takeIf { it.isString }?.content
            return FlightSource(
                unitId = s("unit_id"),
                unitName = s("unit_name"),
                rocketProfile = s("rocket_profile"),
                rocketId = (obj["rocket_id"] as? JsonPrimitive)?.content?.toIntOrNull(),
                networkId = (obj["network_id"] as? JsonPrimitive)?.content?.toIntOrNull(),
                flightId = (obj["flight_id"] as? JsonPrimitive)?.content?.toIntOrNull(),
                fcBoard = s("fc_board"),
                ocBoard = s("oc_board"),
                fcFw = s("fc_fw"),
                ocFw = s("oc_fw"),
                fcGnss = s("fc_gnss"),
                fcGnssFw = s("fc_gnss_fw"),
                downloadedAt = s("downloaded_at"),
            )
        }
    }
}

// MARK: - Flight Settings (#165)

/**
 * Settings block written into the per-flight summary JSON. Mirrors every
 * per-rocket setting editable in the app's settings UI (#165) plus the
 * issue's IMU full-scale and outer-loop knobs.
 */
public data class FlightSettings(
    val fwGitSha: String,
    val fwDirty: Boolean,
    val rollControl: RollControlSettings,
    val servo: ServoSettings,
    val camera: CameraSettings,
    val pyro: PyroSettings,
    val imu: ImuSettings,
    /**
     * #1658: the FC's board revision from the log (v9+, #413), e.g. "V9" or
     * "M1 (asserted)". null for logs that predate the field.
     */
    val board: String? = null,
) {
    public fun toJsonObject(): JsonObject = jsonObj(
        "board" to board?.let(::JsonPrimitive),
        "fw_git_sha" to JsonPrimitive(fwGitSha),
        "fw_dirty" to JsonPrimitive(fwDirty),
        "roll_control" to rollControl.toJsonObject(),
        "servo" to servo.toJsonObject(),
        "camera" to camera.toJsonObject(),
        "pyro" to pyro.toJsonObject(),
        "imu" to imu.toJsonObject(),
    )

    public companion object {
        public fun from(raw: FlightSettingsData): FlightSettings = FlightSettings(
            fwGitSha = raw.fwGitSha,
            fwDirty = raw.fwDirty,
            rollControl = RollControlSettings.from(raw),
            servo = ServoSettings.from(raw),
            camera = CameraSettings(type = CameraSettings.label(raw.cameraType)),
            pyro = PyroSettings.from(raw),
            imu = ImuSettings(
                gyroFsDps = raw.ism6GyroFsDps,
                lowGFsG = raw.ism6LowGFsG,
                highGFsG = raw.ism6HighGFsG,
                updateRateHz = raw.ism6UpdateRateHz,
                dynamicRate = raw.imuRateDynamic,
                mounting = MountingSettings.from(raw),
            ),
            board = raw.boardRevName,
        )
    }
}

public data class RollControlSettings(
    /**
     * "rate" (null-rate inner loop), "angle" (cascaded, single setpoint),
     * or "angle_profile" (cascaded, follows the waypoint profile).
     */
    val mode: String,
    val kp: Double,
    val ki: Double,
    val kd: Double,
    val dLpfHz: Double,
    val kpAngle: Double,
    val cmdLimitMinDeg: Double,
    val cmdLimitMaxDeg: Double,
    val delayMs: Int,
    /**
     * Control-authority speed gate (m/s) that flew; null on pre-v8 firmware,
     * which had no speed gate.  Control waited for the delay AND this speed.
     */
    val minSpeedMps: Double?,
    val rateCapDps: Double,
    val rollRateSetPoint: Double,
    val flightStabilizationEnabled: Boolean,
    val gainSchedule: GainScheduleSettings,
    /** "ramp" (fw v4+: lerp between waypoints) or "step" (pre-v4). */
    val profileSemantics: String,
    val profile: List<RollWaypointJson>,
) {
    public fun toJsonObject(): JsonObject = jsonObj(
        "mode" to JsonPrimitive(mode),
        "kp" to JsonPrimitive(kp),
        "ki" to JsonPrimitive(ki),
        "kd" to JsonPrimitive(kd),
        "d_lpf_hz" to JsonPrimitive(dLpfHz),
        "kp_angle" to JsonPrimitive(kpAngle),
        "cmd_limit_min_deg" to JsonPrimitive(cmdLimitMinDeg),
        "cmd_limit_max_deg" to JsonPrimitive(cmdLimitMaxDeg),
        "delay_ms" to JsonPrimitive(delayMs),
        "min_speed_mps" to minSpeedMps?.let { JsonPrimitive(it) },
        "rate_cap_dps" to JsonPrimitive(rateCapDps),
        "roll_rate_set_point" to JsonPrimitive(rollRateSetPoint),
        "flight_stabilization_enabled" to JsonPrimitive(flightStabilizationEnabled),
        "gain_schedule" to gainSchedule.toJsonObject(),
        "profile_semantics" to JsonPrimitive(profileSemantics),
        "profile" to JsonArray(profile.map { it.toJsonObject() }),
    )

    public companion object {
        public fun from(raw: FlightSettingsData): RollControlSettings {
            // The firmware only runs the angle cascade when use_angle_control
            // is set (Null Roll / Track Profile toggle) — a stored waypoint
            // profile alone is inert, so it must not decide the exported mode.
            val mode = when {
                !raw.useAngleControl -> "rate"
                raw.numWaypoints > 0 -> "angle_profile"
                else -> "angle"
            }
            return RollControlSettings(
                mode = mode,
                kp = sigFig(raw.kp),
                ki = sigFig(raw.ki),
                kd = sigFig(raw.kd),
                dLpfHz = sigFig(raw.dLpfHz),
                kpAngle = sigFig(raw.kpAngle),
                cmdLimitMinDeg = sigFig(raw.minCmdDeg),
                cmdLimitMaxDeg = sigFig(raw.maxCmdDeg),
                delayMs = raw.rollDelayMs,
                minSpeedMps = raw.rollMinSpeedMps?.let { sigFig(it) },
                rateCapDps = sigFig(raw.kpAngleRateCapDps),
                rollRateSetPoint = sigFig(raw.rollRateSetPoint),
                flightStabilizationEnabled = raw.flightStabilizationEnabled,
                gainSchedule = GainScheduleSettings(
                    enabled = raw.gainScheduleEnabled,
                    vRef = sigFig(raw.gsVRef),
                    vMin = sigFig(raw.gsVMin),
                    scaleCap = sigFig(raw.gsScaleCap),
                ),
                // v4+ firmware ramps the target linearly between waypoints and
                // ignores the legacy per-waypoint mode bytes; pre-v4 stepped to
                // the NEXT waypoint's angle honoring per-waypoint null_rate
                // modes.  Post-flight analysis branches on this marker, so it
                // must reflect the FIRMWARE version that flew.
                profileSemantics = if (raw.version >= 4) "ramp" else "step",
                profile = raw.waypoints.map {
                    RollWaypointJson(
                        timeS = sigFig(it.timeS),
                        angleDeg = sigFig(it.angleDeg),
                        mode = if (raw.version >= 4) {
                            null
                        } else {
                            if (it.mode == 1) "null_rate" else "angle"
                        },
                    )
                },
            )
        }
    }
}

public data class GainScheduleSettings(
    val enabled: Boolean,
    val vRef: Double,
    val vMin: Double,
    val scaleCap: Double,
) {
    public fun toJsonObject(): JsonObject = jsonObj(
        "enabled" to JsonPrimitive(enabled),
        "v_ref" to JsonPrimitive(vRef),
        "v_min" to JsonPrimitive(vMin),
        "scale_cap" to JsonPrimitive(scaleCap),
    )
}

public data class RollWaypointJson(
    val timeS: Double,
    val angleDeg: Double,
    /** pre-v4 only: "angle" or "null_rate"; key omitted on ramp-semantics exports. */
    val mode: String?,
) {
    public fun toJsonObject(): JsonObject = jsonObj(
        "time_s" to JsonPrimitive(timeS),
        "angle_deg" to JsonPrimitive(angleDeg),
        "mode" to mode?.let(::JsonPrimitive),
    )
}

public data class ServoSettings(
    val enabled: Boolean,
    val biasUs: List<Int>,
    val frequencyHz: Int,
    val minPulseUs: Int,
    val maxPulseUs: Int,
    /** #267: physical fin angle at min_pulse_us (null pre-v3). */
    val finMinDeg: Double?,
    /** #267: physical fin angle at max_pulse_us (null pre-v3). */
    val finMaxDeg: Double?,
) {
    public fun toJsonObject(): JsonObject = jsonObj(
        "enabled" to JsonPrimitive(enabled),
        "bias_us" to JsonArray(biasUs.map(::JsonPrimitive)),
        "frequency_hz" to JsonPrimitive(frequencyHz),
        "min_pulse_us" to JsonPrimitive(minPulseUs),
        "max_pulse_us" to JsonPrimitive(maxPulseUs),
        "fin_min_deg" to finMinDeg?.let(::JsonPrimitive),
        "fin_max_deg" to finMaxDeg?.let(::JsonPrimitive),
    )

    public companion object {
        public fun from(raw: FlightSettingsData): ServoSettings = ServoSettings(
            enabled = raw.servoEnabled,
            biasUs = raw.servoBiasUs.toList(),
            frequencyHz = raw.servoHz,
            minPulseUs = raw.servoMinUs,
            maxPulseUs = raw.servoMaxUs,
            finMinDeg = raw.finMinDeg?.let { sigFig(it) },
            finMaxDeg = raw.finMaxDeg?.let { sigFig(it) },
        )
    }
}

public data class CameraSettings(
    /** "none" | "gopro" | "runcam". */
    val type: String,
) {
    public fun toJsonObject(): JsonObject = jsonObj(
        "type" to JsonPrimitive(type),
    )

    public companion object {
        public fun label(t: Int): String = when (t) {
            1 -> "gopro"
            2 -> "runcam"
            else -> "none"
        }
    }
}

public data class PyroSettings(
    val ch1: PyroChannelSettings,
    val ch2: PyroChannelSettings,
    val ch3: PyroChannelSettings,
    val ch4: PyroChannelSettings,
) {
    public fun toJsonObject(): JsonObject = jsonObj(
        "ch1" to ch1.toJsonObject(),
        "ch2" to ch2.toJsonObject(),
        "ch3" to ch3.toJsonObject(),
        "ch4" to ch4.toJsonObject(),
    )

    public companion object {
        public fun from(raw: FlightSettingsData): PyroSettings {
            fun ch(i: Int) = PyroChannelSettings.from(
                enabled = raw.pyroEnabled[i],
                mode = raw.pyroTriggerMode[i],
                value = raw.pyroTriggerValue[i],
            )
            return PyroSettings(ch1 = ch(0), ch2 = ch(1), ch3 = ch(2), ch4 = ch(3))
        }
    }
}

public data class PyroChannelSettings(
    val enabled: Boolean,
    /** "time_after_apogee" (value = seconds), "altitude_on_descent" (value = meters AGL),
     *  or the ascent modes "time_after_launch" / "time_after_burnout" (value = seconds). */
    val triggerMode: String,
    val triggerValue: Double,
) {
    public fun toJsonObject(): JsonObject = jsonObj(
        "enabled" to JsonPrimitive(enabled),
        "trigger_mode" to JsonPrimitive(triggerMode),
        "trigger_value" to JsonPrimitive(triggerValue),
    )

    public companion object {
        /**
         * The names the flight report uses (flight_settings.py PYRO_MODES). A
         * mode the firmware does not define reads as time after apogee, as it
         * always has.
         */
        public fun modeName(mode: Int): String = when (mode) {
            PyroTriggerRule.MODE_ALTITUDE_ON_DESCENT -> "altitude_on_descent"
            PyroTriggerRule.MODE_TIME_AFTER_LAUNCH -> "time_after_launch"
            PyroTriggerRule.MODE_TIME_AFTER_BURNOUT -> "time_after_burnout"
            else -> "time_after_apogee"
        }

        public fun from(enabled: Boolean, mode: Int, value: Float): PyroChannelSettings =
            PyroChannelSettings(
                enabled = enabled,
                triggerMode = modeName(mode),
                triggerValue = sigFig(value),
            )
    }
}

public data class ImuSettings(
    val gyroFsDps: Int,
    val lowGFsG: Int,
    val highGFsG: Int,
    /**
     * Logged IMU sample rate in Hz (v5 settings frames). null on older logs,
     * which ran the then-fixed build default.
     */
    val updateRateHz: Int?,
    /**
     * The rocket flew the dynamic logging rate: [updateRateHz] through
     * boost/coast, stepping down at the first "Deployed Flag" row.
     */
    val dynamicRate: Boolean,
    /**
     * Board→rocket mounting orientation (v2 settings frames). null on
     * pre-orientation logs, which always meant the +X-nose mounting.
     */
    val mounting: MountingSettings?,
) {
    public fun toJsonObject(): JsonObject = jsonObj(
        "gyro_fs_dps" to JsonPrimitive(gyroFsDps),
        "low_g_fs_g" to JsonPrimitive(lowGFsG),
        "high_g_fs_g" to JsonPrimitive(highGFsG),
        "update_rate_hz" to updateRateHz?.let(::JsonPrimitive),
        "dynamic_rate" to JsonPrimitive(dynamicRate),
        "mounting" to mounting?.toJsonObject(),
    )
}

public data class MountingSettings(
    /** Which board axis pointed at the nose + clocking, e.g. "+X", "-Z r90". */
    val orientation: String,
    /** How it was determined: "default" | "manual" | "auto_snap" | "auto_exact". */
    val mode: String,
    /** Auto-snap residual angle (deg); 0 for default/manual. */
    val residualDeg: Double,
) {
    public fun toJsonObject(): JsonObject = jsonObj(
        "orientation" to JsonPrimitive(orientation),
        "mode" to JsonPrimitive(mode),
        "residual_deg" to JsonPrimitive(residualDeg),
    )

    public companion object {
        /** null unless the frame carries the v2 orientation tail (mirrors iOS failable init). */
        public fun from(raw: FlightSettingsData): MountingSettings? {
            val code = raw.b2rCode ?: return null
            val mode = raw.b2rMode ?: return null
            return MountingSettings(
                orientation = FlightSettingsData.b2rName(code),
                mode = when (mode) {
                    1 -> "manual"
                    2 -> "auto_snap"
                    3 -> "auto_exact"
                    else -> "default"
                },
                residualDeg = sigFig(raw.b2rResidualDeg ?: 0f, 3),
            )
        }
    }
}
