package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.double
import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFailsWith
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * Encoder-side golden parity — the check iOS never had.  For EVERY fixture in
 * tests_cpp/fixtures/wire/commands/ the frame rebuilt from the sidecar's
 * recorded parameters must be byte-for-byte the emitter's .bin (which the C++
 * compiler packed through the real firmware structs).  A completeness test
 * fails the suite when a new fixture lands without a matching case here.
 *
 * Commands with no fixture (single-byte toggles, name clamp edge cases) are
 * pinned by hand below, porting the iOS XCTest values where they exist
 * (KnownDeviceStoreTests.testNameClampedTo20Bytes).
 */
class CommandsGoldenTest {

    // ------------------------------------------------------------- utilities

    private fun ByteArray.toHex(): String = joinToString("") { "%02x".format(it) }

    /** Byte-for-byte frame parity against a commands/ fixture. */
    private fun assertMatchesFixture(rel: String, built: ByteArray) {
        val expected = WireFixtures.bytes("commands/$rel")
        assertEquals(expected.toHex(), built.toHex(), "frame mismatch for $rel")
    }

    private fun side(rel: String): JsonObject = WireFixtures.sidecar("commands/$rel")

    private fun JsonObject.f(key: String): Float = this[key]!!.jsonPrimitive.float
    private fun JsonObject.d(key: String): Double = this[key]!!.jsonPrimitive.double
    private fun JsonObject.i(key: String): Int = this[key]!!.jsonPrimitive.int
    private fun JsonObject.s(key: String): String = this[key]!!.jsonPrimitive.content

    private fun hexToBytes(hex: String): ByteArray =
        ByteArray(hex.length / 2) { i ->
            hex.substring(2 * i, 2 * i + 2).toInt(16).toByte()
        }

    // Every fixture this suite covers; the completeness test diffs this
    // against the directory so an uncovered fixture is a FAILURE, not a gap.
    private val coveredFixtures = setOf(
        "cmd05_simconfig_16.bin",
        "cmd09_timesync.bin",
        "cmd10_lora_cfg.bin",
        "cmd12_servo_22.bin",
        "cmd13_pid_20.bin",
        "cmd24_servotest_8.bin",
        "cmd26_rollprofile_76.bin",
        "cmd28_guidpoint_20.bin",
        "cmd31_rollctl_20.bin",
        "cmd31_rollctl_legacy_16.bin",
        "cmd33_camera_1.bin",
        "cmd34_pyro_76.bin",
        "cmd40_setname.bin",
        "cmd41_setnid.bin",
        "cmd42_setrid.bin",
        "cmd45_setfocus.bin",
        "cmd50_relay_wrapped.bin",
        "cmd55_magcal_apply_14.bin",
        "cmd60_scan_12.bin",
        "cmd62_sensorcal_18.bin",
        "cmd64_imuorient_auto.bin",
        "cmd65_flight_stabilization_70.bin",
        "cmd66_fin_18.bin",
        "cmd67_imurate_2.bin",
        "cmd70_otabegin_37.bin",
        "cmd75_padcal_10.bin",
        "cmd76_accelcal_12.bin",
        "cmd79_gnsslog_1.bin",
        "cmd80_hgcal_49.bin",
        "cmd81_antenna_7.bin",
        "cmd83_sdralign_2.bin",
        "cmd88_battery_1.bin",
    )

    @Test
    fun `every command fixture in the corpus has a builder case`() {
        val present = java.io.File(WireFixtures.root, "commands")
            .listFiles { f -> f.name.endsWith(".bin") }!!
            .map { it.name }
            .toSet()
        assertEquals(coveredFixtures, present,
            "commands/ corpus and CommandsGoldenTest coverage diverged")
    }

    // ----------------------------------------------------- golden, per cmd

    @Test
    fun `cmd05 sim config`() {
        val s = side("cmd05_simconfig_16.bin")
        assertMatchesFixture(
            "cmd05_simconfig_16.bin",
            Commands.simConfig(
                massGrams = s.f("mass_g"),
                thrustN = s.f("thrust_n"),
                burnTimeS = s.f("burn_time_s"),
                descentRateMps = s.f("descent_rate_mps"),
            ),
        )
    }

    @Test
    fun `cmd09 time sync`() {
        val s = side("cmd09_timesync.bin")
        assertMatchesFixture(
            "cmd09_timesync.bin",
            Commands.timeSync(
                year = s.i("year"), month = s.i("month"), day = s.i("day"),
                hour = s.i("hour"), minute = s.i("minute"), second = s.i("second"),
            ),
        )
    }

    @Test
    fun `cmd10 lora config with negative i8 tx power`() {
        val s = side("cmd10_lora_cfg.bin")
        assertMatchesFixture(
            "cmd10_lora_cfg.bin",
            Commands.loraConfig(
                freqMHz = s.f("freq_mhz"), bwKHz = s.f("bw_khz"),
                sf = s.i("sf"), cr = s.i("cr"), txPowerDbm = s.i("tx_pwr_dbm"),
            ),
        )
    }

    @Test
    fun `cmd12 servo config`() {
        val s = side("cmd12_servo_22.bin")
        assertMatchesFixture(
            "cmd12_servo_22.bin",
            Commands.servoConfig(
                biasesUs = s["bias_us"]!!.jsonArray.map { it.jsonPrimitive.int },
                hz = s.i("hz"), minUs = s.i("min_us"), maxUs = s.i("max_us"),
                finMinDeg = s.f("fin_min_deg"), finMaxDeg = s.f("fin_max_deg"),
            ),
        )
    }

    @Test
    fun `cmd13 pid config`() {
        val s = side("cmd13_pid_20.bin")
        assertMatchesFixture(
            "cmd13_pid_20.bin",
            Commands.pidConfig(
                kp = s.f("kp"), ki = s.f("ki"), kd = s.f("kd"),
                minCmd = s.f("min_cmd"), maxCmd = s.f("max_cmd"),
            ),
        )
    }

    @Test
    fun `cmd24 servo test angles`() {
        val s = side("cmd24_servotest_8.bin")
        // Sidecar records the on-wire centi-degrees; the builder takes degrees
        // (iOS UI units) and does the *100-truncate-clamp itself.
        val anglesDeg = s["angle_cdeg"]!!.jsonArray.map { it.jsonPrimitive.int / 100.0 }
        assertMatchesFixture("cmd24_servotest_8.bin", Commands.servoTestAngles(anglesDeg))
    }

    @Test
    fun `cmd26 roll profile`() {
        val s = side("cmd26_rollprofile_76.bin")
        val waypoints = s["waypoints"]!!.jsonArray.map {
            val w = it.jsonObject
            RollWaypoint(
                timeS = w.f("time_s"),
                angleDeg = w.f("angle_deg"),
                mode = w.i("mode"),
            )
        }
        assertEquals(s.i("num_waypoints"), waypoints.size)
        assertMatchesFixture("cmd26_rollprofile_76.bin", Commands.rollProfile(waypoints))
    }

    @Test
    fun `cmd28 flightStabilization point`() {
        val s = side("cmd28_guidpoint_20.bin")
        assertMatchesFixture(
            "cmd28_guidpoint_20.bin",
            Commands.flightStabilizationPoint(
                latDeg = s.d("lat_deg"), lonDeg = s.d("lon_deg"), altitudeM = s.f("alt_m"),
            ),
        )
    }

    @Test
    fun `cmd31 roll control config`() {
        val s = side("cmd31_rollctl_20.bin")
        assertMatchesFixture(
            "cmd31_rollctl_20.bin",
            Commands.rollControlConfig(
                useAngleControl = s.i("use_angle_control") != 0,
                rollDelayMs = s.i("roll_delay_ms"),
                rateCapDps = s.f("kp_angle_rate_cap_dps"),
                kpAngle = s.f("kp_angle"),
                integralSepThreshold = s.f("integral_sep_threshold_dps"),
                rollMinSpeedMps = s.f("roll_min_speed_mps"),
            ),
        )
    }

    /**
     * The pre-speed-gate 16-byte payload an older app sent.  The rocket pads it
     * out with the gate off, so the leading 16 bytes of what this app now sends
     * must still be byte-identical to that legacy frame.
     */
    @Test
    fun `cmd31 legacy 16-byte payload is the prefix of the current frame`() {
        val s = side("cmd31_rollctl_legacy_16.bin")
        val legacy = WireFixtures.bytes("commands/cmd31_rollctl_legacy_16.bin")
        val current = Commands.rollControlConfig(
            useAngleControl = s.i("use_angle_control") != 0,
            rollDelayMs = s.i("roll_delay_ms"),
            rateCapDps = s.f("kp_angle_rate_cap_dps"),
            kpAngle = s.f("kp_angle"),
            integralSepThreshold = s.f("integral_sep_threshold_dps"),
            rollMinSpeedMps = s.f("roll_min_speed_mps"),
        )
        // The sidecar reports the gate as 0 for a legacy frame, so the frame
        // this app builds from it is the legacy one plus a zeroed f32 tail.
        assertEquals(0.0f, s.f("roll_min_speed_mps"))
        assertContentEquals(legacy, current.copyOf(legacy.size))
    }

    @Test
    fun `cmd33 camera config`() {
        val s = side("cmd33_camera_1.bin")
        assertMatchesFixture("cmd33_camera_1.bin", Commands.cameraConfig(s.i("camera_type")))
    }

    @Test
    fun `cmd34 pyro config 76 bytes`() {
        val s = side("cmd34_pyro_76.bin")
        val channels = s["channels"]!!.jsonArray.map {
            val c = it.jsonObject
            // Delay until: on where the fixture carries a predicted tilt. A
            // channel with it off holds the profile defaults, which the frame
            // must not carry (0 and 0).
            val untilTilt = c.i("until_tilt_deg")
            PyroChannelConfig(
                enabled = c.i("enabled") != 0,
                mode = c.i("mode"),
                value = c.f("value"),
                maxTiltDeg = c.i("max_tilt_deg"),
                maxTiltEverDeg = c.i("max_tilt_ever_deg"),
                minHeightM = c.f("min_height_m"),
                minClimbMps = c.f("min_climb_mps"),
                untilTiltOn = untilTilt != 0,
                untilTiltDeg = if (untilTilt != 0) untilTilt else PyroTriggerRule.DEFAULT_UNTIL_TILT_DEG,
                untilMaxDelayS = if (untilTilt != 0) c.i("until_max_ms") / 1000f
                                 else PyroTriggerRule.DEFAULT_UNTIL_MAX_DELAY_S,
            )
        }
        // The fixture: a recovery pair, then staging (time after burnout) and
        // air start (time after launch) with their own ascent settings; the
        // staging channel waits for a predicted tilt of 10, up to 10 s.
        assertEquals(listOf(0, 1, 3, 2), channels.map { it.mode })
        assertEquals(listOf(false, false, true, false), channels.map { it.untilTiltOn })
        assertEquals(10, channels[2].untilTiltDeg)
        assertEquals(10.0f, channels[2].untilMaxDelayS)
        val built = Commands.pyroConfig(channels)
        assertEquals(77, built.size, "PyroConfigFrame must be 1+76 bytes")
        assertMatchesFixture("cmd34_pyro_76.bin", built)
        // Behind the cmd byte, the 24-byte PyroConfigData, then one per
        // channel of each: the tilts when it fires (payload offsets 24-27,
        // frame 25-28) and since launch (payload 28-31, frame 29-32), u8 ...
        assertEquals(listOf(20, 20, 25, 15), built.slice(25..28).map { it.toInt() and 0xFF })
        assertEquals(listOf(60, 60, 60, 45), built.slice(29..32).map { it.toInt() and 0xFF })
        // ... then the min heights (payload 32-47) and the min climb rates
        // (payload 48-63), f32 little-endian.
        fun f32At(payloadOffset: Int): Float {
            val o = 1 + payloadOffset
            val bits = (built[o].toInt() and 0xFF) or ((built[o + 1].toInt() and 0xFF) shl 8) or
                ((built[o + 2].toInt() and 0xFF) shl 16) or ((built[o + 3].toInt() and 0xFF) shl 24)
            return Float.fromBits(bits)
        }
        assertEquals(listOf(15f, 15f, 152.4f, 30.5f), (0..3).map { f32At(32 + 4 * it) })
        assertEquals(listOf(15f, 15f, 45.72f, 20f), (0..3).map { f32At(48 + 4 * it) })
        // ... then delay until: the predicted tilts (payload 64-67), u8, and
        // the max delays (payload 68-75), u16 little-endian ms.
        assertEquals(listOf(0, 0, 10, 0), built.slice(65..68).map { it.toInt() and 0xFF })
        fun u16At(payloadOffset: Int): Int =
            (built[1 + payloadOffset].toInt() and 0xFF) or ((built[2 + payloadOffset].toInt() and 0xFF) shl 8)
        assertEquals(listOf(0, 0, 10000, 0), (0..3).map { u16At(68 + 2 * it) })
        // And every one passes the rule the rocket applies.
        assertNull(PyroTriggerRule.firstRefused(channels))
    }

    @Test
    fun `cmd34 delay until goes out only for an ascent channel with it on`() {
        fun until(built: ByteArray): List<Pair<Int, Int>> = (0..3).map { i ->
            val tilt = built[65 + i].toInt() and 0xFF
            val ms = (built[69 + 2 * i].toInt() and 0xFF) or ((built[70 + 2 * i].toInt() and 0xFF) shl 8)
            tilt to ms
        }
        val built = Commands.pyroConfig(
            listOf(
                // On, time after launch: its own.
                PyroChannelConfig(true, 2, 0.5f, untilTiltOn = true, untilTiltDeg = 12, untilMaxDelayS = 12.345f),
                // Off: 0 and 0, whatever it holds.
                PyroChannelConfig(true, 3, 1f, untilTiltOn = false, untilTiltDeg = 15, untilMaxDelayS = 20f),
                // On, but a recovery channel: 0 and 0.
                PyroChannelConfig(true, 0, 1f, untilTiltOn = true, untilTiltDeg = 15, untilMaxDelayS = 20f),
                // On and disabled: sent as held (the rocket never reads it), 60 s at the top.
                PyroChannelConfig(false, 3, 1f, untilTiltOn = true, untilTiltDeg = 7, untilMaxDelayS = 60f),
            ),
        )
        assertEquals(77, built.size)
        // 12.345 s is 12345 ms (0x3039), little-endian.
        assertEquals(listOf(12 to 12345, 0 to 0, 0 to 0, 7 to 60000), until(built))
        assertEquals(listOf(0x39, 0x30), built.slice(69..70).map { it.toInt() and 0xFF })
        // A value no u8 / u16 holds (a disabled channel's, never checked) is
        // clamped rather than wrapped, and a NaN max delay goes as 0.
        val wide = Commands.pyroConfig(
            listOf(
                PyroChannelConfig(false, 2, 1f, untilTiltOn = true, untilTiltDeg = 300, untilMaxDelayS = 100f),
                PyroChannelConfig(false, 3, 1f, untilTiltOn = true, untilTiltDeg = -1, untilMaxDelayS = -5f),
                PyroChannelConfig(false, 2, 1f, untilTiltOn = true, untilTiltDeg = 10, untilMaxDelayS = Float.NaN),
                PyroChannelConfig(false, 3, 1f),
            ),
        )
        assertEquals(listOf(255 to 65535, 0 to 0, 10 to 0, 0 to 0), until(wide))
    }

    @Test
    fun `cmd34 tilt limits clamp to the u8 rather than wrap`() {
        val built = Commands.pyroConfig(
            listOf(
                PyroChannelConfig(false, 0, 1f, 300, 256), PyroChannelConfig(false, 0, 1f, -4, -1),
                PyroChannelConfig(false, 0, 1f, 255, 90), PyroChannelConfig(false, 0, 1f, 0, 0),
            ),
        )
        assertEquals(listOf(255, 0, 255, 0), built.slice(25..28).map { it.toInt() and 0xFF })
        assertEquals(listOf(255, 0, 90, 0), built.slice(29..32).map { it.toInt() and 0xFF })
    }

    @Test
    fun `cmd34 a channel built without its ascent settings carries the profile defaults`() {
        val built = Commands.pyroConfig(List(4) { PyroChannelConfig(false, 0, 1f) })
        assertEquals(77, built.size)
        assertEquals(List(4) { 20 }, built.slice(25..28).map { it.toInt() and 0xFF })
        assertEquals(List(4) { 60 }, built.slice(29..32).map { it.toInt() and 0xFF })
        // 15.0f is 0x41700000: 00 00 70 41, for each of the eight floats.
        val fifteen = listOf(0x00, 0x00, 0x70, 0x41)
        assertEquals(List(8) { fifteen }.flatten(), built.slice(33..64).map { it.toInt() and 0xFF })
        // Delay until is off by default: 0 and 0 for every channel.
        assertEquals(List(12) { 0 }, built.drop(65).map { it.toInt() and 0xFF })
        val ch = PyroChannelConfig(true, 3, 1f)
        assertEquals(false, ch.untilTiltOn)
        assertEquals(10, ch.untilTiltDeg)
        assertEquals(10f, ch.untilMaxDelayS)
    }

    @Test
    fun `cmd40 set name`() {
        val s = side("cmd40_setname.bin")
        val built = Commands.setUnitName(s.s("name"))
        assertEquals(1 + s.i("payload_len"), built.size)
        assertMatchesFixture("cmd40_setname.bin", built)
    }

    @Test
    fun `cmd41 set network id`() {
        val s = side("cmd41_setnid.bin")
        assertMatchesFixture("cmd41_setnid.bin", Commands.setNetworkId(s.i("nid")))
    }

    @Test
    fun `cmd42 set rocket id`() {
        val s = side("cmd42_setrid.bin")
        assertMatchesFixture("cmd42_setrid.bin", Commands.setRocketId(s.i("rid")))
    }

    @Test
    fun `cmd45 set focus rocket`() {
        val s = side("cmd45_setfocus.bin")
        assertMatchesFixture("cmd45_setfocus.bin", Commands.setFocusRocket(s.i("rid")))
    }

    @Test
    fun `cmd50 relay envelope wraps a complete inner frame`() {
        val s = side("cmd50_relay_wrapped.bin")
        // The fixture's inner frame IS the cmd24 fixture — compose the two
        // builders the way the app does (relay around another builder's frame).
        val inner = WireFixtures.bytes("commands/cmd24_servotest_8.bin")
        assertEquals(s.i("inner_cmd"), inner[0].toInt() and 0xFF)
        assertEquals(s.i("inner_payload_len"), inner.size - 1)
        assertMatchesFixture(
            "cmd50_relay_wrapped.bin",
            Commands.relayToRocket(targetRid = s.i("target_rid"), innerFrame = inner),
        )
    }

    @Test
    fun `cmd55 mag cal apply`() {
        val s = side("cmd55_magcal_apply_14.bin")
        assertMatchesFixture(
            "cmd55_magcal_apply_14.bin",
            Commands.magCalApply(
                cx = s.i("cx"), cy = s.i("cy"), cz = s.i("cz"),
                fieldRuT = s.f("R_uT"), residualUT = s.f("res_uT"),
            ),
        )
    }

    @Test
    fun `cmd60 frequency scan`() {
        val s = side("cmd60_scan_12.bin")
        assertMatchesFixture(
            "cmd60_scan_12.bin",
            Commands.frequencyScan(
                startMHz = s.f("start_mhz"), stopMHz = s.f("stop_mhz"),
                stepKHz = s.i("step_khz"), dwellMs = s.i("dwell_ms"),
            ),
        )
    }

    @Test
    fun `cmd62 sensor cal apply`() {
        val s = side("cmd62_sensorcal_18.bin")
        assertMatchesFixture(
            "cmd62_sensorcal_18.bin",
            Commands.sensorCalApply(
                gyroX = s.i("gyro_x"), gyroY = s.i("gyro_y"), gyroZ = s.i("gyro_z"),
                hgX = s.f("hg_x"), hgY = s.f("hg_y"), hgZ = s.f("hg_z"),
            ),
        )
    }

    @Test
    fun `cmd64 imu orientation auto`() {
        val s = side("cmd64_imuorient_auto.bin")
        assertMatchesFixture("cmd64_imuorient_auto.bin", Commands.imuOrient(s.i("setting")))
    }

    @Test
    fun `cmd65 flightStabilization config 70 bytes`() {
        val s = side("cmd65_flight_stabilization_70.bin")
        val built = Commands.flightStabilizationConfig(
            enabled = s.i("enable") != 0,
            navGain = s.f("nav_gain"),
            maxAccel = s.f("max_accel_mps2"),
            accelToFin = s.f("accel_to_fin_deg"),
            maxFinDeg = s.f("max_fin_deg"),
            minSpeed = s.f("min_speed_mps"),
            coastDelayMs = s.i("coast_delay_ms"),
            targetMode = s.i("target_mode"),
            targetE = s.f("target_e_m"),
            targetN = s.f("target_n_m"),
            targetAlt = s.f("target_alt_m"),
            kpPos = s.f("kp_pos_per_s2"),
            kdVel = s.f("kd_vel_per_s"),
            flightStabilizationLaw = s.i("flight_stabilization_law"),
            tiltLimitBoostDeg = s.f("tilt_limit_boost_deg"),
            tiltLimitCoastDeg = s.f("tilt_limit_coast_deg"),
            gainFallSpeed = s.f("gain_fall_speed_mps"),
            rateDamp = s.f("rate_damp_deg_per_rps"),
            boostTilt = s.f("boost_tilt_deg_per_rad"),
            finPulseDeg = s.f("fin_pulse_deg"),
        )
        assertEquals(71, built.size, "FlightStabilizationConfigFrame must be 1+70 bytes")
        assertMatchesFixture("cmd65_flight_stabilization_70.bin", built)
        // The tilt limits sit after the 45-byte FlightStabilizationConfigData (frame
        // offsets 46/50 behind the cmd byte), little-endian.
        val tail = java.nio.ByteBuffer.wrap(built, 46, 25).order(java.nio.ByteOrder.LITTLE_ENDIAN)
        assertEquals(s.f("tilt_limit_boost_deg"), tail.float)
        assertEquals(s.f("tilt_limit_coast_deg"), tail.float)
        // Then the rate and tilt terms, and the byte that says this app knows them.
        assertEquals(s.f("gain_fall_speed_mps"), tail.float)
        assertEquals(s.f("rate_damp_deg_per_rps"), tail.float)
        assertEquals(s.f("boost_tilt_deg_per_rad"), tail.float)
        assertEquals(s.f("fin_pulse_deg"), tail.float)
        assertEquals(1.toByte(), tail.get())
    }

    @Test
    fun `cmd66 fin config raw form`() {
        val s = side("cmd66_fin_18.bin")
        assertMatchesFixture(
            "cmd66_fin_18.bin",
            Commands.finConfig(
                azimuthDeg = s["azimuth_deg"]!!.jsonArray.map { it.jsonPrimitive.float },
                reverseMask = s.i("reverse_mask"),
                rollReverseMask = s.i("roll_reverse_mask"),
            ),
        )
    }

    @Test
    fun `cmd66 ring-derived form matches the fixture too`() {
        // Fixture: "+" ring, identity slot mapping, reverse_mask 5 = servos 1+3,
        // roll_reverse_mask 2 = servo 2.
        val built = Commands.finConfig(
            ringMode = 0,
            servoAtSlot = listOf(1, 2, 3, 4),
            reverse = listOf(true, false, true, false),
            rollReverse = listOf(false, true, false, false),
        )!!
        assertMatchesFixture("cmd66_fin_18.bin", built)
    }

    @Test
    fun `cmd67 imu rate`() {
        val s = side("cmd67_imurate_2.bin")
        assertMatchesFixture("cmd67_imurate_2.bin", Commands.imuRate(s.i("rate_hz")))
    }

    @Test
    fun `cmd79 gnss log`() {
        val s = side("cmd79_gnsslog_1.bin")
        assertMatchesFixture("cmd79_gnsslog_1.bin", Commands.gnssLog(s.i("setting")))
    }

    @Test
    fun `cmd88 battery type`() {
        val s = side("cmd88_battery_1.bin")
        assertMatchesFixture("cmd88_battery_1.bin", Commands.batteryType(s.i("type")))
    }

    @Test
    fun `cmd83 the gnss-sdr-dev board's IMU mounting`() {
        val s = side("cmd83_sdralign_2.bin")
        assertEquals(83, s.i("cmd"))
        assertMatchesFixture("cmd83_sdralign_2.bin", Commands.sdrAlign(s.i("op"), s.i("id")))
        assertEquals("53" + "03" + "ff", Commands.sdrAlign(SdrAlignCommand.OP_RESTART, 255).toHex())
    }

    @Test
    fun `cmd81 antenna offset`() {
        val s = side("cmd81_antenna_7.bin")
        assertEquals(81, s.i("cmd"))
        assertMatchesFixture(
            "cmd81_antenna_7.bin",
            Commands.antennaOffset(s.i("known") == 1, s.i("x_mm"), s.i("y_mm"), s.i("z_mm")),
        )
    }

    @Test
    fun `cmd81 antenna offset packs signed little-endian millimeters`() {
        // 312 = 0x0138, -25 = 0xFFE7, 4 = 0x0004 — the same bytes the iOS
        // AntennaOffsetSettingTests pin.
        assertEquals("51" + "01" + "3801" + "e7ff" + "0400", Commands.antennaOffset(true, 312, -25, 4).toHex())
        assertEquals(
            "51" + "01" + "30f8" + "d007" + "0000",
            Commands.antennaOffset(AntennaOffset(true, -2000, 2000, 0)).toHex(),
        )
        // Unknown always goes out as zeros, whatever is passed.
        assertEquals("51" + "00" + "0000" + "0000" + "0000", Commands.antennaOffset(false, 7, 8, 9).toHex())
        assertEquals("51" + "00" + "0000" + "0000" + "0000", Commands.antennaOffset(AntennaOffset.UNKNOWN).toHex())
        assertEquals(1 + 7, Commands.antennaOffset(AntennaOffset.UNKNOWN).size)   // cmd byte + payload
    }

    @Test
    fun `cmd81 antenna offset refuses what the firmware would`() {
        assertFailsWith<IllegalArgumentException> { Commands.antennaOffset(true, 2001, 0, 0) }
        assertFailsWith<IllegalArgumentException> { Commands.antennaOffset(true, 0, -2001, 0) }
        assertFailsWith<IllegalArgumentException> { Commands.antennaOffset(true, 0, 0, 40000) }
    }

    @Test
    fun `cmd70 ota begin`() {
        val s = side("cmd70_otabegin_37.bin")
        assertMatchesFixture(
            "cmd70_otabegin_37.bin",
            Commands.otaBegin(
                targetIsFC = s.i("target") != 0,
                totalSize = s["size"]!!.jsonPrimitive.long,
                sha256 = hexToBytes(s.s("sha256_hex")),
            ),
        )
    }

    @Test
    fun `cmd75 pad calibration`() {
        val s = side("cmd75_padcal_10.bin")
        val iono = Klobuchar(
            raw = s["iono"]!!.jsonArray.map { it.jsonPrimitive.int },
            gpsDay = s.i("iono_gps_day"),
        )
        val built = Commands.padCalibration(iono)
        assertEquals(1 + Klobuchar.PAYLOAD_LENGTH, built.size, "PadCalConfigData frame must be 1+10 bytes")
        assertMatchesFixture("cmd75_padcal_10.bin", built)
    }

    @Test
    fun `cmd76 accel cal apply`() {
        val s = side("cmd76_accelcal_12.bin")
        val built = Commands.accelCalApply(
            offsetX = s.f("offset_x"), offsetY = s.f("offset_y"), offsetZ = s.f("offset_z"),
        )
        assertEquals(1 + 12, built.size, "AccelCalApplyData frame must be 1+12 bytes")
        assertMatchesFixture("cmd76_accelcal_12.bin", built)
    }

    @Test
    fun `cmd80 high-g cal apply`() {
        val s = side("cmd80_hgcal_49.bin")
        val m = listOf("m00", "m01", "m02", "m10", "m11", "m12", "m20", "m21", "m22").map { s.f(it) }
        val built = Commands.highGCalApply(
            op = s.i("op"),
            matrix = m,
            bias = listOf(s.f("bias_x"), s.f("bias_y"), s.f("bias_z")),
        )
        assertEquals(1 + HighGCalApply.PAYLOAD_LENGTH, built.size, "HighGCalApplyData frame must be 1+49 bytes")
        assertEquals(HighGCalApply.OP_STORE, s.i("op"))
        assertMatchesFixture("cmd80_hgcal_49.bin", built)
    }

    // ----------------------------------- hand pins (no fixture / iOS XCTest)

    @Test
    fun `cmd80 clear is op 0 with the identity and zeros`() {
        // The flight computer ignores the matrix and bias of a clear; the app
        // sends the identity and zeros, as iOS and the script do.
        val clear = Commands.highGCalApply(HighGCalApply.OP_CLEAR)
        assertEquals(50, clear.size)
        assertEquals(80, clear[0].toInt())
        assertEquals(0, clear[1].toInt())
        val b = LeBuffer(clear, position = 2)
        assertEquals(listOf(1f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 1f), List(9) { b.f32() })
        assertEquals(listOf(0f, 0f, 0f), List(3) { b.f32() })
        assertFailsWith<IllegalArgumentException> { Commands.highGCalApply(1, matrix = listOf(1f, 0f, 0f)) }
        assertFailsWith<IllegalArgumentException> { Commands.highGCalApply(1, bias = listOf(0f)) }
    }

    @Test
    fun `cmd76 from the solved offset as the screen sends it`() {
        // The six-face solve works in doubles; the wire is f32.  The emitter
        // packed (0.0412, -0.0273, 0.0156) m/s², so the same three numbers,
        // narrowed the way the screen narrows them, must be the same bytes.
        val solved = listOf(0.0412, -0.0273, 0.0156)
        assertMatchesFixture(
            "cmd76_accelcal_12.bin",
            Commands.accelCalApply(solved[0].toFloat(), solved[1].toFloat(), solved[2].toFloat()),
        )
    }

    @Test
    fun `cmd76 all zero is the clear`() {
        // The flight computer reads an all-zero offset as "remove the stored one".
        assertEquals(listOf(76) + List(12) { 0 }, Commands.accelCalApply(0f, 0f, 0f).map { it.toInt() })
    }

    @Test
    fun `cmd84 carries cmd75's payload`() {
        // The broadcast ionosphere on its own: the same PadCalConfigData the
        // flight computer reads after IONO_SET_PENDING.
        val s = side("cmd75_padcal_10.bin")
        val iono = Klobuchar(
            raw = s["iono"]!!.jsonArray.map { it.jsonPrimitive.int },
            gpsDay = s.i("iono_gps_day"),
        )
        val built = Commands.ionosphere(iono)
        assertEquals(84, built[0].toInt() and 0xFF)
        assertContentEquals(
            Commands.padCalibration(iono).copyOfRange(1, 11),
            built.copyOfRange(1, built.size),
        )
    }

    @Test
    fun `cmd75 without an ionosphere is ten zero bytes`() {
        // gps_day 0 is the firmware's "the app has none": it keeps any set it
        // stored, and still runs the window.
        assertEquals(listOf(75) + List(10) { 0 }, Commands.padCalibration(null).map { it.toInt() })
    }

    @Test
    fun `name clamps to 20 utf8 bytes not characters`() {
        // Ported from iOS KnownDeviceStoreTests.testNameClampedTo20Bytes.
        val xs = Commands.setUnitName("x".repeat(30))
        assertEquals("x".repeat(20), String(xs.copyOfRange(1, xs.size), Charsets.UTF_8))

        // 🚀 is 4 UTF-8 bytes: 10 rockets clamp to 5 (20 bytes), never split.
        val rockets = Commands.setUnitName("🚀".repeat(10))
        assertEquals("🚀".repeat(5),
            String(rockets.copyOfRange(1, rockets.size), Charsets.UTF_8))
        assertEquals(21, rockets.size)   // [cmd] + exactly 20 payload bytes

        // Already-short names pass through untouched.
        val short = Commands.setUnitName("Atlas")
        assertEquals("Atlas", String(short.copyOfRange(1, short.size), Charsets.UTF_8))
    }

    @Test
    fun `single byte payload commands`() {
        assertEquals(listOf(14, 1), Commands.servoEnable(true).map { it.toInt() })
        assertEquals(listOf(17, 1), Commands.loraHopDisabled(true).map { it.toInt() })
        // "LoRa off" — both directions pinned: an encoder that only ever
        // produced the mute byte would look correct in a one-sided test and
        // leave the rocket with no way back on the air.
        assertEquals(listOf(68, 1), Commands.loraTxDisabled(true).map { it.toInt() })
        assertEquals(listOf(68, 0), Commands.loraTxDisabled(false).map { it.toInt() })
        // #1676: transmit slots, both directions (base station cmd 82, [on]).
        assertEquals(listOf(82, 1), Commands.loraTxSlots(true).map { it.toInt() })
        assertEquals(listOf(82, 0), Commands.loraTxSlots(false).map { it.toInt() })
        assertEquals(listOf(22, 0), Commands.gainScheduleEnable(false).map { it.toInt() })
        assertEquals(listOf(35, 2), Commands.pyroContTest(2).map { it.toInt() })
        assertEquals(listOf(36, 3), Commands.pyroFire(3).map { it.toInt() })
        assertEquals(listOf(46, 1), Commands.bsLogging(true).map { it.toInt() })
        assertEquals(listOf(1, 1), Commands.cameraToggleWithState(true).map { it.toInt() })
        assertEquals(listOf(23, 0), Commands.toggleLoggingWithState(false).map { it.toInt() })
        assertEquals(listOf(2, 3), Commands.fileList(3).map { it.toInt() })
        // cmd 8 both ways: state-based is what the app sends now, bare is the
        // legacy toggle old apps send and firmware still accepts.
        assertEquals(listOf(8, 1), Commands.powerState(railOn = true).map { it.toInt() })
        assertEquals(listOf(8, 0), Commands.powerState(railOn = false).map { it.toInt() })
        assertEquals(listOf(8), Commands.bare(BleCommandId.POWER_TOGGLE).map { it.toInt() })
        assertEquals(listOf(64, 7), Commands.imuOrient(7).map { it.toInt() })
    }

    @Test
    fun `file name commands carry raw utf8`() {
        val del = Commands.fileDelete("log_001.bin")
        assertEquals(3, del[0].toInt())
        assertEquals("log_001.bin", String(del.copyOfRange(1, del.size), Charsets.UTF_8))
        val dl = Commands.fileDownload("log_001.bin")
        assertEquals(4, dl[0].toInt())
        assertEquals("log_001.bin", String(dl.copyOfRange(1, dl.size), Charsets.UTF_8))
    }

    @Test
    fun `relay caps inner payload at 33 bytes like iOS prefix`() {
        val innerPayload = ByteArray(40) { (it + 1).toByte() }
        val inner = byteArrayOf(24) + innerPayload
        val relayed = Commands.relayToRocket(targetRid = 3, innerFrame = inner)
        // [50][rid][inner_cmd] + first 33 payload bytes.
        assertEquals(3 + 33, relayed.size)
        assertEquals(50, relayed[0].toInt())
        assertEquals(3, relayed[1].toInt())
        assertEquals(24, relayed[2].toInt())
        assertTrue(innerPayload.copyOf(33).contentEquals(relayed.copyOfRange(3, relayed.size)))
    }

    @Test
    fun `roll profile drops waypoints past 8 and caps count byte`() {
        val many = (0 until 10).map { RollWaypoint(it.toFloat(), 0.0f, 0) }
        val built = Commands.rollProfile(many)
        assertEquals(77, built.size)          // [cmd] + 76-byte RollProfileData
        assertEquals(8, built[1].toInt())     // num_waypoints caps at 8
    }

    @Test
    fun `servo test angles truncate then saturate to i16 like Int16 clamping`() {
        val built = Commands.servoTestAngles(listOf(400.0, -400.0, 0.019, -0.019))
        fun i16At(off: Int): Int =
            ((built[off].toInt() and 0xFF) or (built[off + 1].toInt() shl 8))
        assertEquals(32767, i16At(1))    // 40000 saturates high
        assertEquals(-32768, i16At(3))   // -40000 saturates low
        assertEquals(1, i16At(5))        // 1.9 truncates toward zero
        assertEquals(-1, i16At(7))       // -1.9 truncates toward zero
    }

    @Test
    fun `guard rails mirror iOS preconditions`() {
        assertFailsWith<IllegalArgumentException> {
            Commands.pyroConfig(listOf(PyroChannelConfig(true, 0, 1.0f)))
        }
        assertFailsWith<IllegalArgumentException> {
            Commands.otaBegin(targetIsFC = false, totalSize = 10L, sha256 = ByteArray(31))
        }
        assertFailsWith<IllegalArgumentException> {
            Commands.relayToRocket(1, ByteArray(0))
        }
        // iOS sendFinConfig guards-and-returns on bad counts → builder null.
        assertNull(Commands.finConfig(0, listOf(1, 2, 3), listOf(true), listOf(false)))
    }

    @Test
    fun `cross ring mode derives azimuths from occupied slots`() {
        // "×" ring, servos shuffled: slot azimuths {45,135,225,315} land on
        // the servo occupying each slot (per-servo order on the wire).
        val derived = Commands.finConfig(
            ringMode = 1,
            servoAtSlot = listOf(2, 1, 4, 3),
            reverse = listOf(false, false, false, false),
            rollReverse = listOf(false, false, false, false),
        )!!
        val expected = Commands.finConfig(
            azimuthDeg = listOf(135f, 45f, 315f, 225f),
            reverseMask = 0,
            rollReverseMask = 0,
        )
        assertEquals(expected.toHex(), derived.toHex())
    }
}
