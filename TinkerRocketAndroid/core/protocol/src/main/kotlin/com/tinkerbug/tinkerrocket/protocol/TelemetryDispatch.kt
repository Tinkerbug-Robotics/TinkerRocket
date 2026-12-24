package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject

/**
 * Demux for the TELEMETRY characteristic — every notification is JSON, and
 * the message kind rides the top-level `"type"` key.  A line-for-line port of
 * the ladder at the top of iOS `BLEDevice.parseTelemetryData(_:)`, in the
 * same order: config → config_pyro (and its config_pyro_lim) →
 * config_identity → fc_identity → imu_orient → guid_target → plain
 * telemetry.
 *
 * Pinned iOS oddities:
 *  - a frame with NO `"type"` key is plain telemetry (the common case — the
 *    firmware only stamps `type` on the readback messages);
 *  - a frame with an UNRECOGNIZED (or non-string) `"type"` also falls
 *    through to the telemetry decoder — and since [TelemetryData] ignores
 *    unknown keys, `{"type":"bogus","st":"READY"}` decodes as a REAL
 *    telemetry frame on iOS.  Mirrored: it returns [TelemetryCharMessage.Telemetry],
 *    NOT [TelemetryCharMessage.Unknown];
 *  - only when the telemetry decode itself fails (malformed JSON, non-object
 *    top level, or a strict-field type mismatch — see TelemetryData) is the
 *    frame dropped; that terminal state is surfaced as [TelemetryCharMessage.Unknown]
 *    (iOS just logs and discards — the session layer must do nothing with it).
 */
public object TelemetryDispatch {

    public fun parse(bytes: ByteArray): TelemetryCharMessage = parse(bytes.decodeToString())

    public fun parse(text: String): TelemetryCharMessage {
        val json = try {
            Json.parseToJsonElement(text) as? JsonObject
        } catch (_: Exception) {
            null
        } ?: return TelemetryCharMessage.Unknown(type = null)

        return when (val type = JsonBridging.nsString(json, "type")) {
            "config" -> TelemetryCharMessage.Config(ConfigMessage.parse(json))
            "config_pyro" -> TelemetryCharMessage.ConfigPyro(ConfigPyroMessage.parse(json))
            // The ascent channels' other limits, in their own frame right
            // after config_pyro (which has no room for them).
            "config_pyro_lim" -> TelemetryCharMessage.ConfigPyroLim(ConfigPyroLimMessage.parse(json))
            // A rocket's LoRa region keys, in their own frame right after
            // config (with them, a Mantis config frame passes the notify limit).
            "config_region" -> TelemetryCharMessage.ConfigRegion(ConfigRegionMessage.parse(json))
            // #915 config report — three frames the OC emits from the FC's own
            // state.  A frame that fails to parse yields a null payload, which
            // the session layer leaves as "not reported" rather than applying
            // half of it.
            "config_servo" -> TelemetryCharMessage.ConfigServo(ConfigServoMessage.parse(json))
            "config_guid" -> TelemetryCharMessage.ConfigGuid(ConfigGuidMessage.parse(json))
            // The flight stabilization tilt limits, after config_guid in their own frame;
            // only from a flight computer that reports them.
            "config_tilt" -> TelemetryCharMessage.ConfigTilt(ConfigTiltMessage.parse(json))
            "config_roll" -> TelemetryCharMessage.ConfigRoll(ConfigRollMessage.parse(json))
            "config_identity" -> TelemetryCharMessage.ConfigIdentity(ConfigIdentityMsg.parse(json))
            "fc_identity" -> TelemetryCharMessage.FcIdentity(FcIdentityMsg.parse(json))
            "imu_orient" -> TelemetryCharMessage.ImuOrient(ImuOrientMsg.parse(json))
            "guid_target" ->
                // The type gate inside fromJson() is already satisfied here.
                TelemetryCharMessage.GuidTarget(FlightStabilizationTargetEcho.fromJson(json)!!)
            else -> {
                // Absent, non-string, or unrecognized type → telemetry decode,
                // exactly like the iOS fall-through.
                val telemetry = TelemetryData.decode(json)
                if (telemetry != null) {
                    TelemetryCharMessage.Telemetry(telemetry)
                } else {
                    TelemetryCharMessage.Unknown(type)
                }
            }
        }
    }
}

/** One decoded telemetry-characteristic notification. */
public sealed interface TelemetryCharMessage {

    /**
     * A live telemetry frame.  Session-layer reminders from the iOS handler:
     * the first decoded frame flips the #377 power-state-confirmed gate, and
     * a frame with `sourceRocketId > 0` on a base-station link routes to the
     * relayed-rocket roster (#390) instead of the device's own mirror.
     */
    public data class Telemetry(val data: TelemetryData) : TelemetryCharMessage

    /**
     * `"type":"config"` readback — fold with
     * [ConfigMessage.applyTo]`(currentConfig)` (pyro fields preserved, all
     * other absent keys reset to defaults, #253 sentinels honored).
     */
    public data class Config(val msg: ConfigMessage) : TelemetryCharMessage

    /**
     * `"type":"config_pyro"` readback — fold with
     * [ConfigPyroMessage.applyTo]`(currentConfig)` (edits only pyro fields).
     */
    public data class ConfigPyro(val msg: ConfigPyroMessage) : TelemetryCharMessage

    /**
     * `"type":"config_pyro_lim"` readback — the ascent channels' since-launch
     * tilts, floors and delay until predicted tilt; fold with
     * [ConfigPyroLimMessage.applyTo]`(currentConfig)` (edits only those
     * fields).
     */
    public data class ConfigPyroLim(val msg: ConfigPyroLimMessage) : TelemetryCharMessage

    /**
     * `"type":"config_region"` readback — a rocket's LoRa region keys; fold
     * with [ConfigRegionMessage.applyTo]`(currentConfig)` (edits only the
     * region fields).
     */
    public data class ConfigRegion(val msg: ConfigRegionMessage) : TelemetryCharMessage

    /** `"type":"config_servo"` (#915); null payload = the frame was malformed. */
    public data class ConfigServo(val extras: RocketServoExtras?) : TelemetryCharMessage

    /** `"type":"config_guid"` (#915); null payload = the frame was malformed. */
    public data class ConfigGuid(val extras: RocketFlightStabilizationExtras?) : TelemetryCharMessage

    /** `"type":"config_tilt"` — flight stabilization tilt limits; null payload = the frame was malformed. */
    public data class ConfigTilt(val tilt: FlightStabilizationTilt?) : TelemetryCharMessage

    /** `"type":"config_roll"` (#915). EMPTY list = rate-only, null = malformed. */
    public data class ConfigRoll(val waypoints: List<ReportedRollWaypoint>?) : TelemetryCharMessage

    /** `"type":"config_identity"` — device identity readback. */
    public data class ConfigIdentity(val msg: ConfigIdentityMsg) : TelemetryCharMessage

    /** `"type":"fc_identity"` — the FC's own firmware version (OC-relayed). */
    public data class FcIdentity(val msg: FcIdentityMsg) : TelemetryCharMessage

    /** `"type":"imu_orient"` — active board→rocket mounting orientation. */
    public data class ImuOrient(val msg: ImuOrientMsg) : TelemetryCharMessage

    /** `"type":"guid_target"` — #435 flight stabilization aim-point echo. */
    public data class GuidTarget(val echo: FlightStabilizationTargetEcho) : TelemetryCharMessage

    /**
     * Undecodable frame: malformed JSON, non-object top level, or a
     * strict-field telemetry type mismatch.  [type] is the frame's `"type"`
     * string when one was present (never one of the known readback types).
     * iOS logs and discards these — do nothing with them.
     */
    public data class Unknown(val type: String?) : TelemetryCharMessage
}
