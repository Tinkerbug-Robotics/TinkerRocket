package com.tinkerbug.tinkerrocket.protocol

import java.text.BreakIterator

/**
 * App→device command frame builders — the encoder side of the BLE command
 * characteristic.  Each function returns the COMPLETE frame `[cmd u8][payload]`
 * exactly as it goes onto the wire (and exactly as pinned byte-for-byte by
 * tests_cpp/fixtures/wire/commands/).
 *
 * Behavioral reference: the send* methods in the iOS app's BLEDevice.swift
 * (plus SimulationView.launchSim for cmd 5 and the DashboardView relay call
 * sites for the with-state cmd 1/23 variants).  Byte packing mirrors the
 * Swift `withUnsafeBytes`/append sequences 1:1 — little-endian everywhere,
 * `UInt8(bitPattern:)` for i8 fields, raw IEEE-754 bits for floats.
 *
 * Pure functions only: no connection state, no config-cache side effects
 * (the iOS methods also mutate `rocketConfig`; that mirror-cache behavior
 * belongs to the Android device layer, not the protocol encoder).
 */
public object Commands {

    // ---------------------------------------------------------------- helpers

    /** One-byte frame for the many payload-less commands (power toggle, sim
     *  start/stop, mag-cal singles, OTA finish/abort, ...).  Mirrors iOS
     *  `sendCommand(_:)`. */
    public fun bare(cmdId: Int): ByteArray = byteArrayOf(cmdId.toByte())

    // ------------------------------------------------------ the board's owner

    /** cmd 89, with [OwnerKey.proof]; empty: say hello again. */
    public fun ownerProof(proof: ByteArray = ByteArray(0)): ByteArray =
        frame(BleCommandId.OWNER_PROOF) { bytes(proof) }

    /** cmd 90. */
    public fun setOwner(key: OwnerKey): ByteArray = frame(BleCommandId.SET_OWNER) { bytes(key.bytes) }

    /** cmd 91. */
    public fun removeOwner(): ByteArray = bare(BleCommandId.REMOVE_OWNER)

    /** cmd 92, with [OwnerKey.radioMark] or zeros. */
    public fun setRadioMark(mark: ByteArray): ByteArray = frame(BleCommandId.SET_RADIO_MARK) { bytes(mark) }

    // ------------------------------------------------------------- file ops

    /** cmd 2 — request a page of the on-device file list. `[page u8]`. */
    /**
     * cmd 2 — file list. `[page]` or, since #1144, `[page][per_page]`.
     *
     * `perPage == 0` sends the one-byte form, which is what every firmware
     * predating #1144 expects and what it keeps meaning: the historical 5.
     * A non-zero value asks for that many entries; the firmware clamps it to
     * what one notification can carry.
     */
    public fun fileList(page: Int, perPage: Int = 0): ByteArray =
        frame(BleCommandId.FILE_LIST) {
            u8(page)
            if (perPage > 0) u8(perPage)
        }

    /** cmd 3 — delete a file by name. `[name utf8]` (no terminator). */
    public fun fileDelete(filename: String): ByteArray =
        frame(BleCommandId.FILE_DELETE) { bytes(filename.toByteArray(Charsets.UTF_8)) }

    /** cmd 4 — start a file download. `[name utf8]` (no terminator). */
    public fun fileDownload(filename: String): ByteArray =
        frame(BleCommandId.FILE_DOWNLOAD) { bytes(filename.toByteArray(Charsets.UTF_8)) }

    // ------------------------------------------------------------ simulation

    /**
     * cmd 5 — sim config, 16 B: `[mass_g f32][thrust_n f32][burn_s f32]
     * [descent_rate_mps f32]`.  The wire mass unit is GRAMS: the OC relay
     * (BLE and LoRa paths) divides by 1000 into the firmware-internal
     * `SimConfigData.mass_kg` before forwarding to the FC.  Field order
     * matches `SimConfigData`, the mass unit does not — never pack kg here.
     * Verified against the 2026-07-16 HIL log (500 g → 80 m/s² boost).
     */
    public fun simConfig(
        massGrams: Float,
        thrustN: Float,
        burnTimeS: Float,
        descentRateMps: Float,
    ): ByteArray = frame(BleCommandId.SIM_CONFIG) {
        f32(massGrams); f32(thrustN); f32(burnTimeS); f32(descentRateMps)
    }

    // ------------------------------------------------------- device settings

    /** cmd 9 — time sync, UTC wall-clock: `[year u16][month][day][hour][minute][second]`. */
    public fun timeSync(
        year: Int,
        month: Int,
        day: Int,
        hour: Int,
        minute: Int,
        second: Int,
    ): ByteArray = frame(BleCommandId.TIME_SYNC) {
        u16(year); u8(month); u8(day); u8(hour); u8(minute); u8(second)
    }

    /** cmd 10 — LoRa RF config: `[freq_mhz f32][bw_khz f32][sf u8][cr u8][tx_pwr i8]`. */
    public fun loraConfig(
        freqMHz: Float,
        bwKHz: Float,
        sf: Int,
        cr: Int,
        txPowerDbm: Int,
    ): ByteArray = frame(BleCommandId.LORA_CONFIG) {
        f32(freqMHz); f32(bwKHz); u8(sf); u8(cr); i8(txPowerDbm)
    }

    /** cmd 17 (BS only) — disable/re-enable LoRa frequency hopping. `[bool]`. */
    public fun loraHopDisabled(disabled: Boolean): ByteArray =
        frame(BleCommandId.HOP_DISABLE_BS) { bool(disabled) }

    /**
     * cmd 18 (BS only) — the hopping power, conducted dBm: `[dbm i8]`. The base
     * station takes it and relays it to every rocket it hears; RAM only on
     * both ends (the next power-on is back at the region's maximum).
     */
    public fun loraHopTxPower(txPowerDbm: Int): ByteArray =
        frame(BleCommandId.HOP_TX_POWER_BS) { i8(txPowerDbm) }

    /**
     * cmd 68 (rocket only) — "LoRa off": mute every LoRa transmit the rocket
     * makes (telemetry, name beacon, hop schedule) while leaving its receiver
     * up, so the base station can lift the mute over the air.  `[bool]`, 1 =
     * silent.  Desired-state, never a toggle — a lost retry on a toggle would
     * invert the one setting that decides whether the rocket is trackable.
     * Firmware refuses a MUTE while the rocket is INFLIGHT.
     */
    public fun loraTxDisabled(disabled: Boolean): ByteArray =
        frame(BleCommandId.LORA_TX_DISABLE_OC) { bool(disabled) }

    /**
     * cmd 82 (base station only) — transmit slots on or off. `[bool]`, 1 = the
     * base station runs slots. Desired-state, never a toggle, like cmd 68.
     */
    public fun loraTxSlots(on: Boolean): ByteArray =
        frame(BleCommandId.SET_TX_SLOTS_BS) { bool(on) }

    /**
     * cmd 85 (both devices) — the user's LoRa region override. `[code u8]`,
     * 0 = Automatic. Desired-state. Callers pass a code from the region table
     * (`LoraRegion.commandCode` in :core:session sanitises one).
     */
    public fun setLoraRegion(code: Int): ByteArray =
        frame(BleCommandId.SET_LORA_REGION) { u8(code) }

    /**
     * cmd 86 (both devices) — the region the phone's location looks up to.
     * `[code u8]`, 0 = unknown (a border cell goes as 0).
     */
    public fun setPhoneRegion(code: Int): ByteArray =
        frame(BleCommandId.SET_PHONE_REGION) { u8(code) }

    /**
     * cmd 87 (rocket) — the pad telemetry rate. `[bool]`, 1 = Full rate,
     * 0 = Automatic. Desired-state, never a toggle.
     */
    public fun setLoraPadFullRate(full: Boolean): ByteArray =
        frame(BleCommandId.SET_LORA_PAD_FULL_RATE) { bool(full) }

    /**
     * cmd 73 — acknowledge the blind-window launch record (#1271). No payload:
     * the out computer clears only up to what it has actually reported, so the
     * app does not need to (and cannot) name a count — the flag is one bit.
     */
    public fun ackBlindLaunch(): ByteArray = frame(BleCommandId.ACK_BLIND_LAUNCH) {}

    /**
     * cmd 12 — ServoConfigData, 22 B (#267 grew it from 14):
     * `[bias_us i16 ×4][hz i16][min_us i16][max_us i16][fin_min_deg f32][fin_max_deg f32]`.
     * Missing bias entries pad with 0, extras are ignored (iOS indexes 0..<4).
     */
    public fun servoConfig(
        biasesUs: List<Int>,
        hz: Int,
        minUs: Int,
        maxUs: Int,
        finMinDeg: Float,
        finMaxDeg: Float,
    ): ByteArray = frame(BleCommandId.SERVO_CONFIG) {
        for (i in 0 until 4) i16(if (i < biasesUs.size) biasesUs[i] else 0)
        i16(hz); i16(minUs); i16(maxUs)
        f32(finMinDeg); f32(finMaxDeg)
    }

    /** cmd 13 — PIDConfigData, 20 B: `[kp][ki][kd][min_cmd][max_cmd]` all f32. */
    public fun pidConfig(
        kp: Float,
        ki: Float,
        kd: Float,
        minCmd: Float,
        maxCmd: Float,
    ): ByteArray = frame(BleCommandId.PID_CONFIG) {
        f32(kp); f32(ki); f32(kd); f32(minCmd); f32(maxCmd)
    }

    /** cmd 14 — servo control on/off. `[bool]`. */
    public fun servoEnable(enabled: Boolean): ByteArray =
        frame(BleCommandId.SERVO_ENABLE) { bool(enabled) }

    /** cmd 22 — gain scheduling on/off. `[bool]`. */
    public fun gainScheduleEnable(enabled: Boolean): ByteArray =
        frame(BleCommandId.GAIN_SCHED_ENABLE) { bool(enabled) }

    // ------------------------------------------------------------ roll / test

    /**
     * cmd 24 — ServoTestAnglesData, 8 B: 4 × i16 centi-degrees.  Mirrors the
     * iOS conversion exactly: `Int16(clamping: Int(angle * 100.0))` — truncate
     * toward zero, then saturate to Int16.  Missing entries pad with 0.
     */
    public fun servoTestAngles(anglesDeg: List<Double>): ByteArray =
        frame(BleCommandId.SERVO_TEST) {
            for (i in 0 until 4) {
                val angle = if (i < anglesDeg.size) anglesDeg[i] else 0.0
                val cdeg = (angle * 100.0).toInt()
                    .coerceIn(Short.MIN_VALUE.toInt(), Short.MAX_VALUE.toInt())
                i16(cdeg)
            }
        }

    /**
     * cmd 26 — RollProfileData, 76 B (matches the firmware packed struct):
     * `[num_waypoints u8][pad ×3]` then 8 × `[time_s f32][angle_deg f32][mode u8]`
     * (9 B per waypoint).  Slots past the given list are zero-filled; entries
     * past 8 are dropped (count byte caps at 8, like iOS).
     * mode: 0 = ROLL_SEG_ANGLE, 1 = ROLL_SEG_NULL_RATE.
     */
    public fun rollProfile(waypoints: List<RollWaypoint>): ByteArray =
        frame(BleCommandId.ROLL_PROFILE) {
            u8(minOf(waypoints.size, 8))
            u8(0); u8(0); u8(0)
            for (i in 0 until 8) {
                val w = if (i < waypoints.size) waypoints[i] else null
                f32(w?.timeS ?: 0.0f)
                f32(w?.angleDeg ?: 0.0f)
                u8(w?.mode ?: 0)
            }
        }

    /**
     * cmd 31 — RollControlConfigData, 20 B:
     * `[use_angle_control u8][pad u8][roll_delay_ms u16][rate_cap_dps f32]
     * [kp_angle f32][integral_sep_threshold f32][roll_min_speed_mps f32]`.
     *
     * [rollMinSpeedMps] is the control-authority speed gate: roll control and
     * flight stabilization wait for that airspeed as well as [rollDelayMs].  0 turns the
     * gate off.  A rocket running firmware older than the gate reads only the
     * first 16 bytes and ignores the tail.
     */
    public fun rollControlConfig(
        useAngleControl: Boolean,
        rollDelayMs: Int,
        rateCapDps: Float,
        kpAngle: Float,
        integralSepThreshold: Float,
        rollMinSpeedMps: Float = 0f,
    ): ByteArray = frame(BleCommandId.ROLL_CTRL_CONFIG) {
        bool(useAngleControl); u8(0)
        u16(rollDelayMs)
        f32(rateCapDps); f32(kpAngle); f32(integralSepThreshold)
        f32(rollMinSpeedMps)
    }

    // -------------------------------------------------------------- flight stabilization

    /**
     * cmd 28 — FlightStabilizationPointData, 20 B: `[lat f64][lon f64][alt_m f32]`
     * geodetic Drift-Cast aim point (#435).  Same payload rides inside the BS
     * relay (see [relayToRocket]); a relayed point can never be confirmed —
     * the guid_target echo only rides the direct OC link.
     */
    public fun flightStabilizationPoint(latDeg: Double, lonDeg: Double, altitudeM: Float): ByteArray =
        frame(BleCommandId.FLIGHT_STABILIZATION_POINT) { f64(latDeg); f64(lonDeg); f32(altitudeM) }

    /**
     * cmd 65 — FlightStabilizationConfigFrame, 70 B.  v1 floats LE in struct order, then
     * `coast_delay u16`, `enable u8`, `target_mode u8`; #534 appended
     * `kp_pos f32`, `kd_vel f32`, `flight_stabilization_law u8` at offsets 36/40/44
     * (FlightStabilizationConfigData, 45 B); v3 appends the tilt limits
     * `tilt_limit_boost_deg f32`, `tilt_limit_coast_deg f32` at 45/49
     * (FlightStabilizationTiltLimitData); v4 appends `gain_fall_speed_mps`,
     * `rate_damp_deg_per_rps`, `boost_tilt_deg_per_rad`, `fin_pulse_deg`
     * (f32 at 53/57/61/65) and `present u8` = 1 at 69, 0 there being an app
     * that does not know them (FlightStabilizationRateTiltData).  THE FIRST 36 BYTES ARE FROZEN — the FC parses
     * by offset; append only, never insert.  Both laws' parameters are always
     * sent, regardless of which law is selected.  The FC takes each tilt limit
     * in (0, 60] deg and keeps its previous one otherwise.  Firmware that
     * predates the tilt limits flies the first 45 bytes and its compiled
     * limits (its OC relays only those), and firmware that predates the v4
     * terms the first 53, without them; a newer OC in front of an older FC
     * gets the frame refused and logged, so update both boards.
     */
    public fun flightStabilizationConfig(
        enabled: Boolean,
        navGain: Float,
        maxAccel: Float,
        accelToFin: Float,
        maxFinDeg: Float,
        minSpeed: Float,
        coastDelayMs: Int,
        targetMode: Int,
        targetE: Float,
        targetN: Float,
        targetAlt: Float,
        kpPos: Float,
        kdVel: Float,
        flightStabilizationLaw: Int,
        tiltLimitBoostDeg: Float,
        tiltLimitCoastDeg: Float,
        gainFallSpeed: Float,
        rateDamp: Float,
        boostTilt: Float,
        finPulseDeg: Float,
    ): ByteArray = frame(BleCommandId.FLIGHT_STABILIZATION_CONFIG) {
        f32(navGain); f32(maxAccel); f32(accelToFin); f32(maxFinDeg); f32(minSpeed)
        f32(targetE); f32(targetN); f32(targetAlt)
        u16(coastDelayMs)
        bool(enabled)
        u8(targetMode)
        // --- appended #534 (offsets 36/40/44) ---
        f32(kpPos); f32(kdVel)
        u8(flightStabilizationLaw)
        // --- appended v3: tilt limits (offsets 45/49) ---
        f32(tiltLimitBoostDeg); f32(tiltLimitCoastDeg)
        // --- appended v4: rate and tilt terms (offsets 53/57/61/65, present 69) ---
        f32(gainFallSpeed); f32(rateDamp); f32(boostTilt); f32(finPulseDeg)
        u8(1)
    }

    // ------------------------------------------------------------ fin layout

    /**
     * cmd 66 — FinConfigData, 18 B, raw form:
     * `[azimuth_deg f32 ×4][tilt_reverse_mask u8][roll_reverse_mask u8]`.
     * Azimuths are per SERVO index (index 0 = servo 1), in the control frame.
     */
    public fun finConfig(
        azimuthDeg: List<Float>,
        reverseMask: Int,
        rollReverseMask: Int,
    ): ByteArray {
        require(azimuthDeg.size == 4) { "finConfig needs exactly 4 azimuths" }
        return frame(BleCommandId.FIN_CONFIG) {
            for (a in azimuthDeg) f32(a)
            u8(reverseMask)
            u8(rollReverseMask)
        }
    }

    /**
     * cmd 66, ring-GUI form mirroring iOS `sendFinConfig`: derives each
     * servo's fin RING-POSITION azimuth from the ring slot it occupies (slot
     * azimuths {0,90,180,270} for "+" ringMode 0, {45,135,225,315} for "×"
     * ringMode 1 — positions, not force directions; the FC maps
     * position→tangential force in TR_ControlMixer::setFinLayout)
     * and packs the per-servo reverse bitmasks (bit i = servo i+1).
     * Returns null when any list is not exactly 4 long — iOS guards and
     * silently skips the send.
     */
    public fun finConfig(
        ringMode: Int,
        servoAtSlot: List<Int>,
        reverse: List<Boolean>,
        rollReverse: List<Boolean>,
    ): ByteArray? {
        if (servoAtSlot.size != 4 || reverse.size != 4 || rollReverse.size != 4) return null
        val slotAz: List<Float> =
            if (ringMode == 1) listOf(45f, 135f, 225f, 315f) else listOf(0f, 90f, 180f, 270f)
        val az = floatArrayOf(0f, 90f, 180f, 270f)   // per servo index (0 = servo 1)
        for (slot in 0 until 4) {
            val servo = servoAtSlot[slot]            // 1-4
            if (servo in 1..4) az[servo - 1] = slotAz[slot]
        }
        var mask = 0
        for (i in 0 until 4) if (reverse[i]) mask = mask or (1 shl i)
        var rollMask = 0
        for (i in 0 until 4) if (rollReverse[i]) rollMask = rollMask or (1 shl i)
        return finConfig(az.toList(), mask, rollMask)
    }

    // ----------------------------------------------------------- camera / IMU

    /** cmd 33 — camera type select. `[camera_type u8]`. */
    public fun cameraConfig(cameraType: Int): ByteArray =
        frame(BleCommandId.CAMERA_CONFIG) { u8(cameraType) }

    /**
     * cmd 1 with an explicit desired-state byte — used both as the inner
     * frame of a BS relay (#390) and on the direct link: a blind toggle
     * inverts whenever the app and the OC disagree about the current state.
     * desired 1 = start recording, 0 = stop.  Firmware treats a bare cmd 1
     * as a legacy toggle.
     */
    public fun cameraToggleWithState(recordOn: Boolean): ByteArray =
        frame(BleCommandId.CAMERA_TOGGLE) { bool(recordOn) }

    /** cmd 23 with an explicit desired-state byte — same rationale and
     *  legacy fallback as [cameraToggleWithState]. */
    public fun toggleLoggingWithState(loggingOn: Boolean): ByteArray =
        frame(BleCommandId.TOGGLE_LOGGING) { bool(loggingOn) }

    /**
     * cmd 8 with an explicit desired-state byte — 1 = rail on, 0 = rail off.
     * Same rationale as [cameraToggleWithState], and the stakes are higher:
     * a blind toggle that inverts cuts the flight computer's rail when the
     * operator asked to power it up.  Firmware treats a bare cmd 8 as a
     * legacy toggle.
     */
    public fun powerState(railOn: Boolean): ByteArray =
        frame(BleCommandId.POWER_TOGGLE) { bool(railOn) }

    /** cmd 64 — IMU mounting orientation: 0xFF = auto (pad-gravity detect),
     *  0..23 = manual board→rocket code. `[setting u8]`. */
    public fun imuOrient(setting: Int): ByteArray =
        frame(BleCommandId.IMU_ORIENT) { u8(setting) }

    /** cmd 67 — IMU logging rate: `[rate_hz u16]`, whitelisted ISM6HG256 ODR
     *  (960/1920/3840). */
    public fun imuRate(rateHz: Int): ByteArray =
        frame(BleCommandId.IMU_RATE) { u16(rateHz) }

    /** cmd 79 — GNSS log: `[setting u8]`, 0 detailed or 1 reduced (what the
     *  rocket logs of a mosaic-G5's data, and so whether the 8k IMU rates
     *  fit). */
    public fun gnssLog(setting: Int): ByteArray =
        frame(BleCommandId.GNSS_LOG) { u8(setting) }

    /** cmd 88 — battery type: `[type u8]` ([BatteryType.raw]). */
    public fun batteryType(type: Int): ByteArray =
        frame(BleCommandId.SET_BATTERY_TYPE) { u8(type) }

    /**
     * cmd 81 — GNSS antenna offset, 7 B: `[known u8][x_mm i16][y_mm i16]
     * [z_mm i16]`, in the flight computer board's own axes.  Unknown
     * (`known = false`) always goes out as zeros, whatever is passed.  A
     * measured component outside [AntennaOffset.RANGE_MM] fails loudly (the
     * #1054 rule): the firmware would refuse it, so no caller may build one.
     */
    public fun antennaOffset(known: Boolean, xMm: Int, yMm: Int, zMm: Int): ByteArray {
        val limit = AntennaOffset.RANGE_MM
        require(!known || (xMm in limit && yMm in limit && zMm in limit)) {
            "antenna offset out of range: $xMm, $yMm, $zMm"
        }
        return frame(BleCommandId.ANTENNA_OFFSET) {
            bool(known)
            i16(if (known) xMm else 0)
            i16(if (known) yMm else 0)
            i16(if (known) zMm else 0)
        }
    }

    /** cmd 81 from one [AntennaOffset] value, as the rocket's settings hold it. */
    public fun antennaOffset(offset: AntennaOffset): ByteArray =
        antennaOffset(offset.known, offset.xMm, offset.yMm, offset.zMm)

    // ------------------------------------------------------------------ pyro

    /**
     * cmd 34 — PyroConfigFrame, 76 B: PyroConfigData, 4 ×
     * `[enabled u8][mode u8][value f32]` (24 B, unchanged), then the ascent
     * channels' settings, each 4 × one per channel:
     * - offset 24, `max_tilt_deg u8`: the max tilt when it fires;
     * - offset 28, `max_tilt_ever_deg u8`: the max tilt since launch;
     * - offset 32, `min_height_m f32`: the min height above the pad, m;
     * - offset 48, `min_climb_mps f32`: the min climb rate, m/s;
     * - offset 64, `until_tilt_deg u8`: "Delay until predicted tilt", the
     *   predicted tilt, 0 = off;
     * - offset 68, `until_max_ms u16`: its max delay, ms on the delay's clock.
     * Every channel's are sent, whatever its mode: the rocket reads them only
     * for an ascent mode (2, 3).  The delay-until pair is the exception: a
     * channel with it off, or in a recovery mode, sends 0 and 0
     * ([PyroChannelConfig.wireUntilTiltDeg]).  Exactly 4 channels required (iOS
     * preconditions).  The out computer zero-fills a shorter frame from an
     * older app: a 24-byte one refuses an ascent channel (no tilt when it
     * fires) and leaves a recovery channel as it was; a since-launch tilt of
     * 0 is "not given" (the rocket latches the tilt when it fires instead),
     * and a floor of 0 is too (the rocket flies 15).  Firmware that predates
     * the ascent modes refuses a config that uses them.
     */
    public fun pyroConfig(channels: List<PyroChannelConfig>): ByteArray {
        require(channels.size == 4) { "pyro config requires exactly 4 channels" }
        return frame(BleCommandId.PYRO_CONFIG) {
            for (ch in channels) {
                bool(ch.enabled)
                u8(ch.mode)
                f32(ch.value)
            }
            // --- appended: the ascent tilts when it fires (offset 24) ---
            // Clamped to the u8 rather than wrapped: 300 must not go out as 44.
            for (ch in channels) u8(ch.maxTiltDeg.coerceIn(0, 0xFF))
            // --- appended: the ascent tilts since launch (offset 28) ---
            for (ch in channels) u8(ch.maxTiltEverDeg.coerceIn(0, 0xFF))
            // --- appended: the ascent floors (offsets 32 and 48) ---
            for (ch in channels) f32(ch.minHeightM)
            for (ch in channels) f32(ch.minClimbMps)
            // --- appended: delay until predicted tilt (offsets 64 and 68) ---
            for (ch in channels) u8(ch.wireUntilTiltDeg)
            for (ch in channels) u16(ch.wireUntilMaxMs)
        }
    }

    /**
     * cmd 47 — the phone's GPS fix, pushed to the BASE STATION so its log
     * records where it was.  `[lat_e7 i32][lon_e7 i32][alt_m i16][h_acc u8]`.
     * The BS has no GNSS of its own; without this the range between the two
     * ends is shown once and then lost.  Layout in [PhoneFixCodec].
     */
    public fun setPhoneFix(
        latDeg: Double,
        lonDeg: Double,
        altitudeM: Double?,
        accuracyM: Double?,
    ): ByteArray = frame(BleCommandId.SET_PHONE_FIX_BS) {
        bytes(PhoneFixCodec.encode(latDeg, lonDeg, altitudeM, accuracyM))
    }

    /** cmd 35 — manual continuity test. `[channel u8]`. */
    public fun pyroContTest(channel: Int): ByteArray =
        frame(BleCommandId.PYRO_CONT_TEST) { u8(channel) }

    /** cmd 36 — manual fire (bench test). `[channel u8]`. */
    public fun pyroFire(channel: Int): ByteArray =
        frame(BleCommandId.PYRO_FIRE_TEST) { u8(channel) }

    // -------------------------------------------------------------- identity

    /**
     * cmd 40 — set unit name, UTF-8, clamped to 20 BYTES (not characters):
     * the firmware hard-rejects plen > 20 with no write and no echo, and 20
     * chars of multibyte UTF-8 can exceed 20 bytes.  Clamps by dropping
     * trailing grapheme clusters (never splits a character), mirroring the
     * iOS `String.utf8Clamped(maxBytes:)` / KnownDeviceStore semantics.
     */
    public fun setUnitName(name: String): ByteArray =
        frame(BleCommandId.SET_NAME) {
            bytes(utf8Clamped(name, maxBytes = 20).toByteArray(Charsets.UTF_8))
        }

    /** cmd 41 — set network id. `[nid u8]`. */
    public fun setNetworkId(nid: Int): ByteArray =
        frame(BleCommandId.SET_NETWORK_ID) { u8(nid) }

    /** cmd 42 — set rocket id (1..254). `[rid u8]`. */
    public fun setRocketId(rid: Int): ByteArray =
        frame(BleCommandId.SET_ROCKET_ID) { u8(rid) }

    /** cmd 45 (BS only, #390) — pin radio focus: `[rid u8]`, 0 = auto.
     *  RAM-only on the BS; re-send on every connect. */
    public fun setFocusRocket(rid: Int): ByteArray =
        frame(BleCommandId.SET_FOCUS_ROCKET_BS) { u8(rid) }

    /** cmd 46 (BS only, #390) — BS CSV logging on/off; never uplinks a
     *  rocket-logging command (unlike legacy cmd 23). `[bool]`. */
    public fun bsLogging(on: Boolean): ByteArray =
        frame(BleCommandId.BS_LOGGING) { bool(on) }

    // ----------------------------------------------------------------- relay

    /**
     * cmd 50 (BS link) — relay envelope: `[target_rid u8][inner cmd+payload]`.
     * [innerFrame] is a complete `[cmd][payload]` frame from any other builder.
     *
     * The inner PAYLOAD (frame minus its cmd byte) is capped at 33 bytes —
     * bs_uplink_queue::kMaxPayload, mirroring iOS `innerPayload.prefix(33)` —
     * but the OC's uplink RX buffer further caps DELIVERED payloads at 26 B,
     * so keep inner payloads ≤ 26 (documented in BleCommandId; the 20-B
     * cmd-28 flight stabilization point is the largest relayed payload in practice).
     */
    public fun relayToRocket(targetRid: Int, innerFrame: ByteArray): ByteArray {
        require(innerFrame.isNotEmpty()) { "inner frame must have at least the cmd byte" }
        return frame(BleCommandId.RELAY_TO_ROCKET_BS) {
            u8(targetRid)
            u8(innerFrame[0].toInt() and 0xFF)
            bytes(innerFrame.copyOfRange(1, minOf(innerFrame.size, 1 + 33)))
        }
    }

    // ----------------------------------------------------------- calibration

    /**
     * cmd 55 — MagCalApplyData, 14 B (#132, the board's saved calibration):
     * `[cx i16][cy i16][cz i16][R_uT f32][res_uT f32]`.
     */
    public fun magCalApply(
        cx: Int,
        cy: Int,
        cz: Int,
        fieldRuT: Float,
        residualUT: Float,
    ): ByteArray = frame(BleCommandId.MAG_CAL_APPLY_OC) {
        i16(cx); i16(cy); i16(cz)
        f32(fieldRuT); f32(residualUT)
    }

    /**
     * cmd 62 — SensorCalApplyData, 18 B (#132, the board's saved calibration):
     * `[gyro_x i16][gyro_y i16][gyro_z i16][hg_x f32][hg_y f32][hg_z f32]`.
     */
    public fun sensorCalApply(
        gyroX: Int,
        gyroY: Int,
        gyroZ: Int,
        hgX: Float,
        hgY: Float,
        hgZ: Float,
    ): ByteArray = frame(BleCommandId.SENSOR_CAL_APPLY_OC) {
        i16(gyroX); i16(gyroY); i16(gyroZ)
        f32(hgX); f32(hgY); f32(hgZ)
    }

    /**
     * cmd 75 — pad calibration (#1600 phase 5), PadCalConfigData 10 B:
     * `[iono i8 ×8][gps_day u16]`, as [Klobuchar.payload] lays it out.  Null
     * sends ten zero bytes, which say "the app has no ionosphere": the rocket
     * keeps any set it stored and still runs the gyro/accel window and the
     * pad survey.
     */
    public fun padCalibration(iono: Klobuchar?): ByteArray =
        frame(BleCommandId.PAD_CAL_RUN) {
            bytes(iono?.payload() ?: ByteArray(Klobuchar.PAYLOAD_LENGTH))
        }

    /**
     * cmd 84 — the broadcast ionosphere on its own, PadCalConfigData 10 B:
     * `[iono i8 ×8][gps_day u16]`, the same bytes [padCalibration] sends.
     */
    public fun ionosphere(iono: Klobuchar): ByteArray =
        frame(BleCommandId.IONO_SET) { bytes(iono.payload()) }

    /**
     * cmd 76 — AccelCalApplyData, 12 B (#1629):
     * `[offset_x f32][offset_y f32][offset_z f32]`, the low-g accelerometer's
     * offset in the BOARD frame (+X forward, +Y left, +Z up), m/s².  All zero
     * clears the stored offset.  The flight computer refuses any component
     * past 1.0 m/s² (a bad solve) and refuses in flight.
     */
    public fun accelCalApply(offsetX: Float, offsetY: Float, offsetZ: Float): ByteArray =
        frame(BleCommandId.ACC_CAL_APPLY) { f32(offsetX); f32(offsetY); f32(offsetZ) }

    /**
     * cmd 80 — HighGCalApplyData, 49 B (#1629, the high-g):
     * `[op u8][matrix f32 ×9][bias f32 ×3]`, the high-g's alignment to the
     * low-g, M row-major and b in m/s², board frame.  [HighGCalApply.OP_STORE]
     * stores and applies them; [HighGCalApply.OP_CLEAR] (the identity and
     * zeros, which it ignores) sets M back to identity and keeps b.
     */
    public fun highGCalApply(
        op: Int,
        matrix: List<Float> = HighGCalApply.IDENTITY,
        bias: List<Float> = HighGCalApply.ZERO_BIAS,
    ): ByteArray {
        require(matrix.size == 9) { "the alignment is a 3x3, got ${matrix.size} entries" }
        require(bias.size == 3) { "the bias has three axes, got ${bias.size}" }
        return frame(BleCommandId.HG_CAL_APPLY) {
            u8(op)
            matrix.forEach { f32(it) }
            bias.forEach { f32(it) }
        }
    }

    /**
     * cmd 83 — SdrAlignCmdData, 2 B: `[op u8][id u8]`, a command about the
     * gnss-sdr-dev board's IMU mounting ([SdrAlignCommand]) and the app's id
     * for it, which the 0xD2 answers carry.
     */
    public fun sdrAlign(op: Int, id: Int): ByteArray =
        frame(BleCommandId.SDR_ALIGN) { u8(op); u8(id) }

    // ------------------------------------------------------------------ scan

    /** cmd 60 (BS only) — frequency scan, 12 B:
     *  `[start_mhz f32][stop_mhz f32][step_khz u16][dwell_ms u16]`. */
    public fun frequencyScan(
        startMHz: Float,
        stopMHz: Float,
        stepKHz: Int,
        dwellMs: Int,
    ): ByteArray = frame(BleCommandId.FREQ_SCAN_BS) {
        f32(startMHz); f32(stopMHz)
        u16(stepKHz); u16(dwellMs)
    }

    // ------------------------------------------------------------------- OTA

    /**
     * cmd 70 — OTA_BEGIN, 37 B: `[target u8][size u32][sha256 ×32]`.
     * targetIsFC=false flashes the connected BS/OC device's own app slot;
     * true is reserved for OC-relayed FC OTA (phase 4).
     */
    public fun otaBegin(targetIsFC: Boolean, totalSize: Long, sha256: ByteArray): ByteArray {
        require(sha256.size == 32) { "SHA-256 must be exactly 32 bytes" }
        return frame(BleCommandId.OTA_BEGIN) {
            bool(targetIsFC)
            u32(totalSize)
            bytes(sha256)
        }
    }

    /**
     * One OTA image chunk for the FILE_TRANSFER characteristic:
     * `[offset u32][len u16][isLast u8][data ...]` — a RAW frame, not a
     * command frame (no command id byte; it rides the file-transfer
     * characteristic, not the command one).
     *
     * There is no per-chunk ack on the wire: a dropped chunk is caught by
     * the firmware's SHA-256 check at OTA_FINISH, which is why the pump
     * may use write-without-response.
     */
    public fun otaChunkFrame(offset: Long, data: ByteArray, isLast: Boolean): ByteArray {
        require(offset >= 0) { "offset must be non-negative" }
        require(data.size <= 0xFFFF) { "chunk length must fit u16" }
        val w = LeWriter(OTA_CHUNK_HEADER_BYTES + data.size)
        w.u32(offset)
        w.u16(data.size)
        w.bool(isLast)
        w.bytes(data)
        return w.toByteArray()
    }

    /** `[offset u32][len u16][isLast u8]` ahead of every chunk's payload. */
    public const val OTA_CHUNK_HEADER_BYTES: Int = 7

    /**
     * Image bytes per chunk for a negotiated ATT [mtu]: the MTU less the
     * 3-byte ATT write header less our 7-byte chunk header (plan §4 Phase
     * 8: `chunk = MTU − 3 − 7`).  Floored at 20 B so a pathological MTU
     * still makes progress; [DEFAULT_MTU] mirrors the BLE default of 23
     * before negotiation completes.
     */
    public fun otaMaxChunkSize(mtu: Int): Int =
        maxOf(20, mtu - ATT_WRITE_HEADER_BYTES - OTA_CHUNK_HEADER_BYTES)

    private const val ATT_WRITE_HEADER_BYTES = 3

    // ------------------------------------------------------------- internals

    private inline fun frame(cmdId: Int, build: LeWriter.() -> Unit): ByteArray {
        val w = LeWriter()
        w.u8(cmdId)
        w.build()
        return w.toByteArray()
    }

    /**
     * Longest prefix of [s] whose UTF-8 encoding fits [maxBytes], never
     * splitting a user-perceived character: drops trailing grapheme clusters
     * (java.text.BreakIterator character boundaries) until it fits — the
     * JVM analogue of the iOS `removeLast()` loop over Swift Characters.
     */
    public fun utf8Clamped(s: String, maxBytes: Int): String {
        var out = s
        while (out.toByteArray(Charsets.UTF_8).size > maxBytes) {
            val it = BreakIterator.getCharacterInstance()
            it.setText(out)
            it.last()
            val prev = it.previous()
            out = if (prev == BreakIterator.DONE) "" else out.substring(0, prev)
        }
        return out
    }
}

/** One cmd-26 roll-profile waypoint: mode 0 = ROLL_SEG_ANGLE (hold angle),
 *  1 = ROLL_SEG_NULL_RATE. */
public data class RollWaypoint(
    val timeS: Float,
    val angleDeg: Float,
    val mode: Int,
)

/** One cmd-34 pyro channel: `mode` is the firmware trigger-mode enum,
 *  `value` its threshold (units depend on mode), `maxTiltDeg` its max tilt
 *  when it fires and `maxTiltEverDeg` its max tilt since launch (whole
 *  degrees from vertical), `minHeightM` its min height above the pad (m) and
 *  `minClimbMps` its min climb rate (m/s), all four read by the rocket only
 *  for an ascent mode ([PyroTriggerRule.isAscent]).  `untilTiltOn` is its
 *  "Delay until predicted tilt", with `untilTiltDeg` (whole degrees) and
 *  `untilMaxDelayS` (seconds, the delay's clock), held whether it is on or
 *  not; the rocket gets them only when it is on, for an ascent mode. */
public data class PyroChannelConfig(
    val enabled: Boolean,
    val mode: Int,
    val value: Float,
    val maxTiltDeg: Int = PyroTriggerRule.DEFAULT_MAX_TILT_DEG,
    val maxTiltEverDeg: Int = PyroTriggerRule.DEFAULT_MAX_TILT_EVER_DEG,
    val minHeightM: Float = PyroTriggerRule.DEFAULT_ASCENT_MIN_HEIGHT_M,
    val minClimbMps: Float = PyroTriggerRule.DEFAULT_ASCENT_MIN_CLIMB_MPS,
    val untilTiltOn: Boolean = false,
    val untilTiltDeg: Int = PyroTriggerRule.DEFAULT_UNTIL_TILT_DEG,
    val untilMaxDelayS: Float = PyroTriggerRule.DEFAULT_UNTIL_MAX_DELAY_S,
) {
    /** Whether the rocket gets this channel's delay until: on, and an
     *  ascent mode. */
    private val untilOnTheWire: Boolean get() = untilTiltOn && PyroTriggerRule.isAscent(mode)

    /** `until_tilt_deg` as cmd 34 carries it: the predicted tilt, or 0 (off)
     *  when it is off or the channel is a recovery one.  Clamped to the u8
     *  rather than wrapped, as the tilts are. */
    val wireUntilTiltDeg: Int get() = if (untilOnTheWire) untilTiltDeg.coerceIn(0, 0xFF) else 0

    /** `until_max_ms` as cmd 34 carries it: the max delay in whole ms
     *  ([PyroTriggerRule.delayMs]), or 0 when it is off.  Clamped to the u16;
     *  one past 60 s is refused before it is sent, so this only bounds a
     *  disabled channel's. */
    val wireUntilMaxMs: Int get() =
        if (untilOnTheWire) (PyroTriggerRule.delayMs(untilMaxDelayS) ?: 0L).coerceIn(0L, 0xFFFFL).toInt() else 0
}

/**
 * Sequential little-endian writer — [LeBuffer]'s encode-side twin.  Same
 * rules: every multi-byte field LE, unsigned widths narrow from the widened
 * Kotlin types (u8/u16 take Int, u32 takes Long), floats/doubles as raw
 * IEEE-754 bits, and `java.nio` stays out of the module.
 */
internal class LeWriter(initialCapacity: Int = 64) {
    private var buf: ByteArray = ByteArray(initialCapacity)
    private var size: Int = 0

    private fun ensure(extra: Int) {
        if (size + extra > buf.size) {
            buf = buf.copyOf(maxOf(buf.size * 2, size + extra))
        }
    }

    fun u8(v: Int) {
        ensure(1)
        buf[size++] = v.toByte()
    }

    /** i8 — two's-complement low byte, the `UInt8(bitPattern:)` of the Swift side. */
    fun i8(v: Int): Unit = u8(v)

    fun bool(v: Boolean): Unit = u8(if (v) 0x01 else 0x00)

    private fun put16(v: Int) {
        ensure(2)
        buf[size++] = v.toByte()
        buf[size++] = (v ushr 8).toByte()
    }

    // #1054: fail loudly instead of keeping the low two bytes. A silently
    // narrowed value is indistinguishable on the wire from one the operator
    // asked for — a Servo Hz of 40000 encoded as -25536 while the screen still
    // read 40000. Every caller bounds its input (WireBounds at the controls and
    // in the profile decoder, the scan screen at its send site), so these only
    // fire on a NEW caller that forgot to. Each width gets its OWN check: i16
    // used to delegate here, so a value that only fits unsigned slipped through
    // a signed field.
    fun u16(v: Int) {
        require(v in 0..65535) { "u16 out of range: $v" }
        put16(v)
    }

    fun i16(v: Int) {
        require(v in -32768..32767) { "i16 out of range: $v" }
        put16(v and 0xFFFF)
    }

    fun u32(v: Long) {
        ensure(4)
        buf[size++] = v.toByte()
        buf[size++] = (v ushr 8).toByte()
        buf[size++] = (v ushr 16).toByte()
        buf[size++] = (v ushr 24).toByte()
    }

    fun i32(v: Int) {
        ensure(4)
        buf[size++] = v.toByte()
        buf[size++] = (v ushr 8).toByte()
        buf[size++] = (v ushr 16).toByte()
        buf[size++] = (v ushr 24).toByte()
    }

    fun f32(v: Float): Unit = i32(v.toRawBits())

    fun f64(v: Double) {
        val bits = v.toRawBits()
        ensure(8)
        for (i in 0 until 8) buf[size++] = (bits ushr (8 * i)).toByte()
    }

    fun bytes(b: ByteArray) {
        ensure(b.size)
        b.copyInto(buf, size)
        size += b.size
    }

    fun toByteArray(): ByteArray = buf.copyOf(size)
}
