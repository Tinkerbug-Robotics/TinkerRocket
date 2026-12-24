package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.JsonObject

/**
 * Small identity/status JSON frames on the telemetry characteristic —
 * `config_identity`, `fc_identity`, and `imu_orient`.  Behavioral reference:
 * the corresponding ladder branches in iOS BLEDevice.parseTelemetryData.
 * (The fourth small frame, the #435 `guid_target` echo, lives in
 * FlightStabilizationSendFlow.kt with its confirmation state machine.)
 */

/**
 * `"type":"config_identity"` — device identity readback.  Every field is
 * individually optional; the iOS handler applies only present keys onto the
 * device state, so null here means "leave the previous value alone".
 */
public data class ConfigIdentityMsg(
    /** Immutable hardware ID, e.g. "a1b2c3d4". */
    val unitId: String?,          // "uid"
    /** User-settable unit name, e.g. "Atlas" (20-BYTE clamp on the set path). */
    val unitName: String?,        // "un"
    /** Wire u8; clamped 0..255 (iOS `UInt8(...)` traps out-of-range). */
    val networkId: Int?,          // "nid"
    /** Wire u8; clamped 0..255. */
    val rocketId: Int?,           // "rid"
    /**
     * Device-type letter, raw: "R" rocket / "B" base station.  Kept as the
     * wire string — the iOS `BLEDeviceType(rawValue:)` mapping (unknown →
     * keep previous) belongs to the device layer that owns the enum.
     */
    val deviceType: String?,      // "dt"
    /**
     * Firmware version stamp (#8): `<git_short_sha>+<build_yyyymmdd-hhmm>`,
     * optionally with `-dirty` before the `+`.  This is the CONNECTED
     * device's version (the OC's, on a rocket link).
     */
    val firmwareVersion: String?, // "fw"
) {
    public companion object {
        public fun parse(json: JsonObject): ConfigIdentityMsg = ConfigIdentityMsg(
            unitId = JsonBridging.nsString(json, "uid"),
            unitName = JsonBridging.nsString(json, "un"),
            networkId = JsonBridging.nsInt(json, "nid")?.coerceIn(0, 0xFF)?.toInt(),
            rocketId = JsonBridging.nsInt(json, "rid")?.coerceIn(0, 0xFF)?.toInt(),
            deviceType = JsonBridging.nsString(json, "dt"),
            firmwareVersion = JsonBridging.nsString(json, "fw"),
        )
    }
}

/**
 * `"type":"fc_identity"` — the Flight Computer's OWN firmware version,
 * relayed by the OUT computer over I2C (#8 Phase 4).  Same stamp format as
 * [ConfigIdentityMsg.firmwareVersion]; "unknown" when the OC can't reach the
 * FC.
 *
 * IMPORTANT: for an FC-targeted OTA, rollback detection MUST compare THIS
 * value — the connected device's `config_identity` "fw" is the OC's and
 * never changes when only the FC is updated.
 */
public data class FcIdentityMsg(
    val fcFirmwareVersion: String?,   // "fc_fw"
    // #773 step 2: what each BOARD says it is, from its own NVS, as distinct
    // from what its image was built for. Null or empty means unprovisioned —
    // never treat that as agreement with anything.
    val fcBoardRev: String? = null,   // "fc_board"
    val ocBoardRev: String? = null,   // "oc_board"
    // The GNSS receiver the FC found: "u-blox", "mosaic-G5", "LC86G". The V9
    // finds its receiver at boot, so the pad shows which. "" is a real answer
    // (none came up: GNSS-absent); null is an OC that predates the key.
    val fcGnss: String? = null,       // "fc_gnss"
    // Whether each computer's running image has confirmed itself (1/0);
    // null when its firmware does not say. A rocket update waits for these
    // (docs/plans/rocket-firmware-bundle.md, Phase 3).
    val ocImageConfirmed: Boolean? = null,   // "oc_ok"
    val fcImageConfirmed: Boolean? = null,   // "fc_ok"
) {
    public companion object {
        public fun parse(json: JsonObject): FcIdentityMsg =
            FcIdentityMsg(
                fcFirmwareVersion = JsonBridging.nsString(json, "fc_fw"),
                fcBoardRev = JsonBridging.nsString(json, "fc_board")?.ifEmpty { null },
                ocBoardRev = JsonBridging.nsString(json, "oc_board")?.ifEmpty { null },
                fcGnss = JsonBridging.nsString(json, "fc_gnss"),
                ocImageConfirmed = JsonBridging.nsInt(json, "oc_ok")?.let { it != 0L },
                fcImageConfirmed = JsonBridging.nsInt(json, "fc_ok")?.let { it != 0L },
            )
    }
}

/**
 * `"type":"imu_orient"` — the FC's active board→rocket mounting orientation
 * (which board axis maps to the rocket nose and how it was decided), relayed
 * by the OC and re-sent whenever the FC re-orients on the pad.
 */
public data class ImuOrientMsg(
    /** Display name like "+X" or "-Z r90"; null = key absent. */
    val name: String?,            // "name"
    /** Raw mode int; null = key absent (leave previous mode alone). */
    val modeRaw: Int?,            // "mode"
    /**
     * The user's setting readback: 0xFF auto / 0..23 manual; clamped 0..255
     * (iOS `UInt8(clamping:)`).  Cached into [RocketConfig.imuOrientSetting]
     * by the session layer — iOS only stores it when a config already exists.
     */
    val setting: Int?,            // "set"
    /**
     * #1629: the mounting code the FC applies (0..23; in auto-exact the
     * nearest code, not the rotation in use), clamped 0..255; null = key
     * absent.  The rocket's own link leaves "imo" out of telemetry, so this
     * is what turns its lx/ly/lz back into the board frame for the six-face
     * screen's live hint (iOS BLEDevice.imuOrientationCode).
     */
    val code: Int? = null,        // "code"
    /**
     * The rotation the FC applies, board to rocket (v_rocket = R(q) v_board):
     * a unit quaternion, scalar first, as its status query carries it (an OC
     * from 2026-12-18 on); null = key absent or not four numbers.  On
     * auto-exact the code names only the board axis nearest "up", and this is
     * what turns lx/ly/lz back into the board frame
     * (iOS BLEDevice.imuOrientationQuat).
     */
    val quat: List<Double>? = null, // "q"
) {
    /**
     * Typed mode: null when the key was absent; unknown raw values map to
     * [IMUOrientationMode.UNKNOWN] (iOS `?? .unknown`).
     */
    val mode: IMUOrientationMode?
        get() = modeRaw?.let { raw ->
            IMUOrientationMode.entries.firstOrNull { it.raw == raw } ?: IMUOrientationMode.UNKNOWN
        }

    public companion object {
        public fun parse(json: JsonObject): ImuOrientMsg = ImuOrientMsg(
            name = JsonBridging.nsString(json, "name"),
            modeRaw = JsonBridging.nsInt(json, "mode")
                ?.coerceIn(Int.MIN_VALUE.toLong(), Int.MAX_VALUE.toLong())?.toInt(),
            setting = JsonBridging.nsInt(json, "set")?.coerceIn(0, 0xFF)?.toInt(),
            code = JsonBridging.nsInt(json, "code")?.coerceIn(0, 0xFF)?.toInt(),
            quat = JsonBridging.floatArray(json, "q")?.takeIf { it.size == 4 }?.map { it.toDouble() },
        )
    }
}
