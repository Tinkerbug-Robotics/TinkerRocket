package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.async
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import java.io.File
import java.math.BigDecimal
import java.util.Locale
import java.util.UUID
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue
import com.tinkerbug.tinkerrocket.protocol.AntennaOffset
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.CameraTypeSource
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.Klobuchar
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroConfigSource
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlin.test.assertContentEquals
import kotlin.test.assertFailsWith
import kotlin.test.assertFalse

/**
 * THE defaults pin: every RocketProfile default must equal the firmware
 * config.h factory default.  What a rocket owns is sent to its boards and
 * OVERRIDES the FC, and Send All makes every value shown the rocket's own, so
 * a wrong default silently re-tunes it; and a value that differs from the
 * default is how an older build's settings are told from ones nobody set.
 * Values cite tinkerrocket-idf/projects/flight_computer/main/config.h.
 */
class FirmwareDefaultsTest {

    private val p = RocketProfile.makeDefault("x", nowMs = 0)

    @Test
    fun pidDefaults_matchConfigH() {
        assertEquals(0.12f, p.pidKp)                 // config.h:158 KP
        assertEquals(0.01f, p.pidKi)                 // config.h:159 KI
        assertEquals(0.0f, p.pidKd)                  // config.h:160 KD
        assertEquals(-20.0f, p.pidMinCmd)            // config.h:161 MIN_CMD
        assertEquals(20.0f, p.pidMaxCmd)             // config.h:162 MAX_CMD
        assertEquals(200f, p.integralSepThreshold)   // config.h INTEGRAL_SEP_THRESHOLD_DPS
    }

    @Test
    fun servoDefaults_matchConfigH() {
        assertEquals(0, p.servoBias1)                // config.h:139-142 SERVO_BIAS_N (#561)
        assertEquals(0, p.servoBias4)
        assertEquals(0, p.imuRateHz)                 // RocketComputerTypes.h IMU_RATE_DYNAMIC (#1046)
        assertEquals(333, p.servoHz)                 // config.h:144 SERVO_HZ
        assertEquals(1000, p.servoMinUs)             // config.h:145 SERVO_MIN_US
        assertEquals(2000, p.servoMaxUs)             // config.h:146 SERVO_MAX_US
    }

    @Test
    fun angleLoopDefaults_matchConfigH() {
        assertEquals(2.0f, p.kpAngle)                // config.h:280 KP_ANGLE
        assertEquals(60f, p.rateCapDps)              // config.h:288 KP_ANGLE_RATE_CAP_DPS
    }

    @Test
    fun flightStabilizationDefaults_matchConfigH() {
        assertEquals(5.0f, p.pnNavGain)              // config.h:306 PN_NAV_GAIN
        assertEquals(20.0f, p.pnMaxAccel)            // config.h:308 PN_MAX_ACCEL_MPS2
        assertEquals(600.0f, p.pnTargetAltM)         // config.h:310 PN_TARGET_ALT_M
        assertEquals(15.0f, p.pnMaxFinDeg)           // config.h:322 PN_MAX_FIN_DEG
        assertEquals(15.0f, p.pnMinSpeed)            // config.h:345 PN_MIN_SPEED_MPS
        assertEquals(0, p.pnCoastDelayMs)            // config.h:347 PN_COAST_DELAY_MS
        assertEquals(4.0f, p.pnAccelToFin)           // config.h:349 PN_ACCEL_TO_FIN_DEG
        assertEquals(0, p.pnFlightStabilizationLaw)             // config.h:363 FLIGHT_STABILIZATION_LAW_DEFAULT
        assertEquals(0.8f, p.pnKpPos)                // config.h:378 PN_KP_POS_PER_S2
        assertEquals(1.5f, p.pnKdVel)                // config.h:379 PN_KD_VEL_PER_S
        assertEquals(15.0f, p.pnTiltLimitBoostDeg)   // config.h FLIGHT_STABILIZATION_TILT_LIMIT_BOOST_DEG
        assertEquals(20.0f, p.pnTiltLimitCoastDeg)   // config.h FLIGHT_STABILIZATION_TILT_LIMIT_COAST_DEG
        assertEquals(0f, p.pnGainFallSpeed)          // config.h PN_GAIN_FALL_SPEED_MPS
        assertEquals(0f, p.pnRateDamp)               // config.h PN_RATE_DAMP_DEG_PER_RPS
        assertEquals(0f, p.pnBoostTilt)              // config.h PN_BOOST_TILT_DEG_PER_RAD
        assertEquals(0f, p.pnFinPulseDeg)            // config.h PN_FIN_PULSE_DEG
    }

    @Test
    fun cameraDefault_matchesConfigH() {
        assertEquals(2, p.cameraType)                // config.h:98 CAMERA_TYPE (RunCam)
    }

    @Test
    fun finCalibration_isDerived449() {
        assertEquals(120.0f, p.finTravelDeg)
        assertEquals(-60.0f, p.finMinDeg)
        assertEquals(60.0f, p.finMaxDeg)
    }
}

class RocketProfileCodecTest {

    @Test
    fun roundTrip_preservesEverything() {
        val original = RocketProfile.makeDefault("Atlas", nowMs = 1_753_000_000_000).copy(
            notes = "test",
            ownedGroups = setOf(ConfigGroup.PID, ConfigGroup.ROLL_PROFILE),
            rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 1.5f, angleDeg = 90f)),
            pidKp = 0.5f,
            finTravelDeg = 90f,
        )
        val decoded = RocketProfileCodec.decode(RocketProfileCodec.encode(original), nowMs = 0)
        assertNotNull(decoded)
        assertEquals(original.id, decoded.id)
        assertEquals(original.name, decoded.name)
        assertEquals(original.pidKp, decoded.pidKp)
        assertEquals(original.finTravelDeg, decoded.finTravelDeg)
        assertEquals(original.ownedGroups, decoded.ownedGroups)
        assertEquals(original.rollWaypoints.single().angleDeg, decoded.rollWaypoints.single().angleDeg)
        // Apple-epoch date round trip (ms precision within 1 ms of double math)
        assertTrue(kotlin.math.abs(original.createdAtMs - decoded.createdAtMs) <= 1)
    }

    @Test
    fun minimalJson_getsAllDefaults() {
        val decoded = RocketProfileCodec.decode("""{"name":"Old"}""", nowMs = 42)
        assertNotNull(decoded)
        assertEquals("Old", decoded.name)
        assertEquals(0.12f, decoded.pidKp)
        assertEquals(333, decoded.servoHz)
        assertEquals(emptySet(), decoded.ownedGroups)
    }

    /** A profile saved before the tilt limits were settable gets the firmware's. */
    @Test
    fun tiltLimits_defaultOnAnOldRecord_andRoundTrip() {
        val old = RocketProfileCodec.decode("""{"name":"Old","pnKdVel":1.2}""", nowMs = 0)
        assertNotNull(old)
        assertEquals(15f, old.pnTiltLimitBoostDeg)
        assertEquals(20f, old.pnTiltLimitCoastDeg)
        assertEquals(listOf(0f, 0f, 0f, 0f), old.run { listOf(pnGainFallSpeed, pnRateDamp, pnBoostTilt, pnFinPulseDeg) })

        val edited = RocketProfile.makeDefault("Atlas", nowMs = 0)
            .copy(
                pnTiltLimitBoostDeg = 25f, pnTiltLimitCoastDeg = 32.5f,
                pnGainFallSpeed = 80f, pnRateDamp = 45f, pnBoostTilt = 60f, pnFinPulseDeg = 7.5f,
            )
        val decoded = RocketProfileCodec.decode(RocketProfileCodec.encode(edited), nowMs = 0)
        assertNotNull(decoded)
        assertEquals(25f, decoded.pnTiltLimitBoostDeg)
        assertEquals(32.5f, decoded.pnTiltLimitCoastDeg)
        assertEquals(
            listOf(80f, 45f, 60f, 7.5f),
            decoded.run { listOf(pnGainFallSpeed, pnRateDamp, pnBoostTilt, pnFinPulseDeg) },
        )
    }

    /**
     * A profile saved before the ascent modes (staging, air start) has no
     * tilt keys: each channel gets the default lockout, 20 deg.
     */
    @Test
    fun pyroTiltLockouts_defaultOnAnOldRecord_andRoundTrip() {
        val old = RocketProfileCodec.decode(
            """{"name":"Old","pyro3Enabled":true,"pyro3TriggerMode":0,"pyro3TriggerValue":2.0}""",
            nowMs = 0,
        )
        assertNotNull(old)
        assertEquals(
            listOf(20, 20, 20, 20),
            listOf(old.pyro1MaxTiltDeg, old.pyro2MaxTiltDeg, old.pyro3MaxTiltDeg, old.pyro4MaxTiltDeg),
        )
        assertEquals(2f, old.pyro3TriggerValue)

        val edited = RocketProfile.makeDefault("Atlas", nowMs = 0).copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
            pyro4Enabled = true, pyro4TriggerMode = 2, pyro4TriggerValue = 0.75f, pyro4MaxTiltDeg = 15,
            pyro3MaxTiltEverDeg = 70, pyro4MaxTiltEverDeg = 45,
            pyro3MinHeightM = 152.4f, pyro3MinClimbMps = 45.72f, pyro4MinHeightM = 30.5f, pyro4MinClimbMps = 20f,
        )
        val decoded = RocketProfileCodec.decode(RocketProfileCodec.encode(edited), nowMs = 0)
        assertNotNull(decoded)
        assertEquals(3, decoded.pyro3TriggerMode)
        assertEquals(1.25f, decoded.pyro3TriggerValue)
        assertEquals(25, decoded.pyro3MaxTiltDeg)
        assertEquals(2, decoded.pyro4TriggerMode)
        assertEquals(15, decoded.pyro4MaxTiltDeg)
        assertEquals(20, decoded.pyro1MaxTiltDeg)
        assertEquals(70, decoded.pyro3MaxTiltEverDeg)
        assertEquals(45, decoded.pyro4MaxTiltEverDeg)
        assertEquals(60, decoded.pyro1MaxTiltEverDeg)
        assertEquals(152.4f, decoded.pyro3MinHeightM)
        assertEquals(45.72f, decoded.pyro3MinClimbMps)
        assertEquals(30.5f, decoded.pyro4MinHeightM)
        assertEquals(20f, decoded.pyro4MinClimbMps)
        assertEquals(15f, decoded.pyro2MinHeightM)

        // Clamped to the u8 the frame carries; a refused value stays refused.
        val wide = RocketProfileCodec.decode("""{"name":"W","pyro1MaxTiltDeg":300,"pyro2MaxTiltDeg":-3}""", nowMs = 0)
        assertNotNull(wide)
        assertEquals(255, wide.pyro1MaxTiltDeg)
        assertEquals(0, wide.pyro2MaxTiltDeg)
    }

    /**
     * A profile saved before the since-launch tilt and the floors were
     * settings has no keys for them: each channel loads 60 deg, 15 m and
     * 15 m/s (the floors every ascent channel flew with until then).
     */
    @Test
    fun pyroSinceLaunchTiltAndFloors_defaultOnAnOldRecord() {
        val old = RocketProfileCodec.decode(
            """{"name":"Old","pyro4Enabled":true,"pyro4TriggerMode":2,"pyro4TriggerValue":0.75,"pyro4MaxTiltDeg":15}""",
            nowMs = 0,
        )
        assertNotNull(old)
        assertEquals(15, old.pyro4MaxTiltDeg)
        assertEquals(
            listOf(60, 60, 60, 60),
            listOf(old.pyro1MaxTiltEverDeg, old.pyro2MaxTiltEverDeg, old.pyro3MaxTiltEverDeg, old.pyro4MaxTiltEverDeg),
        )
        assertEquals(
            listOf(15f, 15f, 15f, 15f),
            listOf(old.pyro1MinHeightM, old.pyro2MinHeightM, old.pyro3MinHeightM, old.pyro4MinHeightM),
        )
        assertEquals(
            listOf(15f, 15f, 15f, 15f),
            listOf(old.pyro1MinClimbMps, old.pyro2MinClimbMps, old.pyro3MinClimbMps, old.pyro4MinClimbMps),
        )
        // And so loaded, the air-start channel passes the rule.
        assertNull(
            PyroTriggerRule.firstRefused(
                listOf(PyroChannelConfig(true, 2, 0.75f, 15, old.pyro4MaxTiltEverDeg, old.pyro4MinHeightM, old.pyro4MinClimbMps)),
            ),
        )
        // A since-launch tilt is clamped to the u8 as the other is.
        val wide = RocketProfileCodec.decode("""{"name":"W","pyro1MaxTiltEverDeg":300,"pyro2MaxTiltEverDeg":-3}""", nowMs = 0)
        assertNotNull(wide)
        assertEquals(255, wide.pyro1MaxTiltEverDeg)
        assertEquals(0, wide.pyro2MaxTiltEverDeg)
    }

    /**
     * "Delay until predicted tilt" round-trips per channel, its two values
     * kept while it is off; a profile saved before it loads it off, with
     * 10 deg and 10 s ready for when it is switched on.
     */
    @Test
    fun pyroDelayUntil_roundTripsAndDefaultsOnAnOldRecord() {
        val edited = RocketProfile.makeDefault("Atlas", nowMs = 0).copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
            pyro3UntilTiltOn = true, pyro3UntilTiltDeg = 12, pyro3UntilMaxDelayS = 12.34f,
            // Off, with values of its own held for later.
            pyro4UntilTiltOn = false, pyro4UntilTiltDeg = 7, pyro4UntilMaxDelayS = 25f,
        )
        val json = RocketProfileCodec.encode(edited)
        assertTrue("\"pyro3UntilTiltOn\":true" in json, json)
        val decoded = assertNotNull(RocketProfileCodec.decode(json, nowMs = 0))
        assertEquals(true, decoded.pyro3UntilTiltOn)
        assertEquals(12, decoded.pyro3UntilTiltDeg)
        assertEquals(12.34f, decoded.pyro3UntilMaxDelayS)
        assertEquals(false, decoded.pyro4UntilTiltOn)
        assertEquals(7, decoded.pyro4UntilTiltDeg)
        assertEquals(25f, decoded.pyro4UntilMaxDelayS)
        assertEquals(false, decoded.pyro1UntilTiltOn)
        assertEquals(decoded, RocketProfileCodec.decode(RocketProfileCodec.encode(decoded), nowMs = 0))

        val old = assertNotNull(
            RocketProfileCodec.decode(
                """{"name":"Old","pyro3Enabled":true,"pyro3TriggerMode":3,"pyro3TriggerValue":1.25,"pyro3MaxTiltDeg":25}""",
                nowMs = 0,
            ),
        )
        assertEquals(
            listOf(false, false, false, false),
            listOf(old.pyro1UntilTiltOn, old.pyro2UntilTiltOn, old.pyro3UntilTiltOn, old.pyro4UntilTiltOn),
        )
        assertEquals(
            listOf(10, 10, 10, 10),
            listOf(old.pyro1UntilTiltDeg, old.pyro2UntilTiltDeg, old.pyro3UntilTiltDeg, old.pyro4UntilTiltDeg),
        )
        assertEquals(
            listOf(10f, 10f, 10f, 10f),
            listOf(old.pyro1UntilMaxDelayS, old.pyro2UntilMaxDelayS, old.pyro3UntilMaxDelayS, old.pyro4UntilMaxDelayS),
        )

        // The tilt clamped to the u8; a max delay that is not a finite
        // number loads the default, never NaN.
        val wide = assertNotNull(
            RocketProfileCodec.decode(
                """{"name":"W","pyro1UntilTiltDeg":300,"pyro2UntilTiltDeg":-3,"pyro1UntilMaxDelayS":"NaN",""" +
                    """"pyro2UntilMaxDelayS":"Infinity","pyro3UntilMaxDelayS":61.5}""",
                nowMs = 0,
            ),
        )
        assertEquals(255, wide.pyro1UntilTiltDeg)
        assertEquals(0, wide.pyro2UntilTiltDeg)
        assertEquals(10f, wide.pyro1UntilMaxDelayS)
        assertEquals(10f, wide.pyro2UntilMaxDelayS)
        // One out of range stays, and is refused (red, held back).
        assertEquals(61.5f, wide.pyro3UntilMaxDelayS)
    }

    @Test
    fun missingName_failsDecode() {
        assertNull(RocketProfileCodec.decode("""{"pidKp":0.5}""", nowMs = 0))
        assertNull(RocketProfileCodec.decode("not json", nowMs = 0))
    }

    @Test
    fun legacyFinKeys_deliberatelyIgnored449() {
        // The pre-#449 pathology: 1250/1750 µs declared as ±60° — no physical
        // servo.  The legacy angle keys must be IGNORED and travel derived
        // from the endpoints on the standard-servo line: 500 µs → 60° total.
        val decoded = RocketProfileCodec.decode(
            """{"name":"Legacy","servoMinUs":1250,"servoMaxUs":1750,
               "finMinDeg":-60.0,"finMaxDeg":60.0}""",
            nowMs = 0,
        )
        assertNotNull(decoded)
        assertEquals(60.0f, decoded.finTravelDeg)
        assertEquals(-30.0f, decoded.finMinDeg, "±30°, NOT the stored ±60 lie")
        assertEquals(30.0f, decoded.finMaxDeg)
    }

    @Test
    fun legacySoundsKey_isIgnored() {
        // Profiles saved before the piezo was removed carry "soundsEnabled";
        // they must still load, the key simply dropped.
        val decoded = RocketProfileCodec.decode(
            """{"name":"Old","soundsEnabled":true,"pidKp":0.5}""",
            nowMs = 0,
        )
        assertNotNull(decoded)
        assertEquals("Old", decoded.name)
        assertEquals(0.5f, decoded.pidKp)
        assertFalse(RocketProfileCodec.encode(decoded).contains("soundsEnabled"))
    }

    @Test
    fun wrongLengthFinArrays_fallBackToDefaults() {
        val decoded = RocketProfileCodec.decode(
            """{"name":"X","finServoAtSlot":[1,2],"finReverse":[true]}""",
            nowMs = 0,
        )
        assertNotNull(decoded)
        assertEquals(listOf(1, 2, 3, 4), decoded.finServoAtSlot)
        assertEquals(listOf(false, false, false, false), decoded.finReverse)
    }

    @Test
    fun outOfRangeEnumInts_normalizeOnDecode() {
        // Older builds edited these as free-typed numbers.  The pickers that
        // replaced those fields can only DISPLAY a valid choice, so a stored
        // out-of-range value would show one thing while the syncer pushed
        // another — and an out-of-range pyro mode is a channel the FC (which
        // matches modes with ==) silently never fires.
        val decoded = RocketProfileCodec.decode(
            """{"name":"Legacy","cameraType":5,"imuOrientSetting":30,"imuRateHz":500,
               "pyro1TriggerMode":7,"pyro2TriggerMode":1,"pyro3TriggerMode":-1}""",
            nowMs = 0,
        )
        assertNotNull(decoded)
        assertEquals(2, decoded.cameraType)          // clamped into 0..2
        // #1095 item 2: not 0..23 and not auto -> the DECLARED default, which
        // is now IMU_ORIENT_AUTO. Same rule as imuRateHz below, and it has to
        // be the default rather than a literal: a hardcoded 0 here would put
        // this field out of lockstep with config.h and iOS on the corrupt-
        // record path.
        assertEquals(RocketProfile.IMU_ORIENT_AUTO, decoded.imuOrientSetting)
        assertEquals(0, decoded.imuRateHz)           // off the ODR whitelist -> the DYNAMIC default (#1046)
        // Clamped into the RECOVERY modes 0..1, as before the ascent modes:
        // a corrupt mode never becomes a motor igniter or separation charge.
        assertEquals(1, decoded.pyro1TriggerMode)
        assertEquals(1, decoded.pyro2TriggerMode)    // valid, untouched
        assertEquals(0, decoded.pyro3TriggerMode)
    }

    @Test
    fun validEnumInts_surviveDecodeUnchanged() {
        val decoded = RocketProfileCodec.decode(
            """{"name":"OK","cameraType":1,"imuOrientSetting":255,"imuRateHz":3840,
               "pyro1TriggerMode":0,"pyro2TriggerMode":2,"pyro3TriggerMode":3}""",
            nowMs = 0,
        )
        assertNotNull(decoded)
        assertEquals(1, decoded.cameraType)
        assertEquals(0xFF, decoded.imuOrientSetting)  // pad auto-detect
        assertEquals(3840, decoded.imuRateHz)
        assertEquals(0, decoded.pyro1TriggerMode)
        // The ascent modes (time after launch, time after burnout).
        assertEquals(2, decoded.pyro2TriggerMode)
        assertEquals(3, decoded.pyro3TriggerMode)
    }

    @Test
    fun gnssLogSetting_roundTripsAndDefaultsToDetailed() {
        // cmd 79: 0 detailed (the default, and what a profile from before the
        // setting reads as), 1 reduced; anything else is the default, as the
        // firmware reads its NVS.
        assertEquals(RocketProfile.GNSS_LOG_DETAILED, RocketProfile.makeDefault("x", 0).gnssLogSetting)
        val reduced = RocketProfile.makeDefault("Goblin", 0).copy(gnssLogSetting = RocketProfile.GNSS_LOG_REDUCED)
        val back = RocketProfileCodec.decode(RocketProfileCodec.encode(reduced), nowMs = 0)
        assertNotNull(back)
        assertEquals(RocketProfile.GNSS_LOG_REDUCED, back.gnssLogSetting)
        val legacy = RocketProfileCodec.decode("""{"name":"Old","imuRateHz":0}""", nowMs = 0)
        assertNotNull(legacy)
        assertEquals(RocketProfile.GNSS_LOG_DETAILED, legacy.gnssLogSetting)
        val corrupt = RocketProfileCodec.decode("""{"name":"Odd","gnssLogSetting":9}""", nowMs = 0)
        assertNotNull(corrupt)
        assertEquals(RocketProfile.GNSS_LOG_DETAILED, corrupt.gnssLogSetting)
    }

    @Test
    fun antennaOffset_roundTripsAndDefaultsToUnknown() {
        // cmd 81: Unknown (the default, and what a profile from before the
        // setting reads as) stores zeros; Measured keeps its millimeters,
        // under the iOS key names.
        val d = RocketProfile.makeDefault("x", 0)
        assertFalse(d.antennaOffsetKnown)
        assertEquals(listOf(0, 0, 0), listOf(d.antennaXMm, d.antennaYMm, d.antennaZMm))
        assertEquals(AntennaOffset.UNKNOWN, d.antennaOffset)

        val measured = RocketProfile.makeDefault("Goblin", 0)
            .withAntennaOffset(AntennaOffset(true, 312, -25, 4))
        val json = RocketProfileCodec.encode(measured)
        for (key in listOf(
            "\"antennaOffsetKnown\":true", "\"antennaXMm\":312",
            "\"antennaYMm\":-25", "\"antennaZMm\":4",
        )) {
            assertTrue(key in json, "missing $key in $json")
        }
        val back = RocketProfileCodec.decode(json, nowMs = 0)
        assertNotNull(back)
        assertEquals(AntennaOffset(true, 312, -25, 4), back.antennaOffset)

        val legacy = RocketProfileCodec.decode("""{"name":"Old","imuRateHz":0}""", nowMs = 0)
        assertNotNull(legacy)
        assertEquals(AntennaOffset.UNKNOWN, legacy.antennaOffset)
    }

    @Test
    fun antennaOffset_corruptStoredValueReadsAsUnknown_andKeepsTheProfile() {
        for (text in listOf(
            """{"name":"Odd","antennaOffsetKnown":true,"antennaXMm":5000,"antennaYMm":0,"antennaZMm":0}""",
            """{"name":"Odd","antennaOffsetKnown":true,"antennaXMm":1,"antennaYMm":2}""",
            """{"name":"Odd","antennaOffsetKnown":true,"antennaXMm":1.5,"antennaYMm":2,"antennaZMm":3}""",
            """{"name":"Odd","antennaOffsetKnown":"yes","antennaXMm":1,"antennaYMm":2,"antennaZMm":3}""",
            """{"name":"Odd","antennaOffsetKnown":false,"antennaXMm":1,"antennaYMm":2,"antennaZMm":3}""",
        )) {
            val p = RocketProfileCodec.decode(text, nowMs = 0)
            assertNotNull(p, text)
            assertEquals("Odd", p.name)
            assertEquals(AntennaOffset.UNKNOWN, p.antennaOffset, text)
            assertEquals(0, p.antennaXMm, text)
        }
    }

    @Test
    fun withAntennaOffset_unknownStoresZeros() {
        val p = RocketProfile.makeDefault("Goblin", 0)
            .withAntennaOffset(AntennaOffset(true, 312, -25, 4))
            .withAntennaOffset(AntennaOffset(false, 7, 8, 9))
        assertFalse(p.antennaOffsetKnown)
        assertEquals(listOf(0, 0, 0), listOf(p.antennaXMm, p.antennaYMm, p.antennaZMm))
    }

    @Test
    fun eightKRates_surviveDecode() {
        // #1485: "8k Dynamic" (sentinel 1) and a fixed 7680 Hz are settings
        // now; a stored one must come back, not fall to the default.
        for (rate in listOf(RocketProfile.IMU_RATE_DYNAMIC_8K, 7680)) {
            val decoded = RocketProfileCodec.decode(
                """{"name":"Eight","imuRateHz":$rate}""",
                nowMs = 0,
            )
            assertNotNull(decoded)
            assertEquals(rate, decoded.imuRateHz)
        }
    }

    @Test
    fun imuRatePeakHz_matchesTheFirmware() {
        // RocketComputerTypes.h imuRatePeakHz(): a dynamic mode peaks at its
        // boost rate, a fixed rate at itself, anything else is no setting.
        assertEquals(3840, RocketProfile.imuRatePeakHz(RocketProfile.IMU_RATE_DYNAMIC))
        assertEquals(7680, RocketProfile.imuRatePeakHz(RocketProfile.IMU_RATE_DYNAMIC_8K))
        for (hz in listOf(960, 1920, 3840, 7680)) assertEquals(hz, RocketProfile.imuRatePeakHz(hz))
        for (hz in listOf(2, 500, 4000, 8000)) assertEquals(0, RocketProfile.imuRatePeakHz(hz))
    }
}

class RocketProfileStoreTest {

    private fun tempStore(active: MemProfileStorage = MemProfileStorage()): Pair<RocketProfileStore, File> {
        val dir = File.createTempFile("profiles", "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }
        return RocketProfileStore(dir, active) { 1000 } to dir
    }

    @Test
    fun addSaveReload_roundTrips() {
        val active = MemProfileStorage()
        val (store, dir) = tempStore(active)
        val rocket = store.addRocket("Atlas")
        store.moveBoard("boardA", rocket.id)
        store.setActive(rocket.id)

        val reloaded = RocketProfileStore(dir, active) { 2000 }
        assertEquals(listOf("Atlas"), reloaded.rockets.value.map { it.name })
        assertEquals(1, reloaded.profiles.value.size)
        assertEquals(rocket.id, reloaded.profiles.value.single().id, "the settings have the rocket's id")
        assertEquals(rocket.id, reloaded.activeId.value)
        assertEquals(rocket.id, reloaded.activeProfile?.id)
        assertEquals(rocket.id, reloaded.activeRocket?.id)
        assertEquals(rocket.id, reloaded.rocketOfBoard("boardA")?.id, "the boards survive a reload")
    }

    @Test
    fun corruptFile_losesOneProfileNotTheSet() {
        val (store, dir) = tempStore()
        val rocket = store.addRocket("Good")
        store.moveBoard("boardA", rocket.id)
        // The rockets, their settings, and the records an older build left.
        for (folder in listOf("rockets", "rocket_settings", "rocket_profiles")) {
            File(dir, folder).mkdirs()
            File(File(dir, folder), "${UUID.randomUUID().toString().uppercase()}.json").writeText("{corrupt")
        }

        val reloaded = RocketProfileStore(dir, MemProfileStorage()) { 0 }
        assertEquals(listOf("Good"), reloaded.rockets.value.map { it.name })
        assertEquals(1, reloaded.profiles.value.size)
        assertEquals(rocket.id, reloaded.rocketOfBoard("boardA")?.id)
    }

    @Test
    fun edit_bumpsUpdatedAtAndPersists() {
        val active = MemProfileStorage()
        val (_, dir) = tempStore(active)
        var now = 1_000L
        val store = RocketProfileStore(dir, active) { now }
        val rocket = store.addRocket("Tune")
        now = 5_000L
        store.edit(rocket.id) { it.copy(pidKp = 0.5f) }
        val saved = RocketProfileStore(dir, active) { 0 }.profiles.value.single()
        assertEquals(0.5f, saved.pidKp)
        assertEquals(5_000L, saved.updatedAtMs)
        assertEquals(1_000L, saved.createdAtMs)
    }

    @Test
    fun duplicate_dropsTheBoardAndItsCalibrations() {
        // #1058: the calibrations are board-specific and must stay with the
        // board, as they do on iOS.  They were in the settings that were
        // copied; now they are the board's own, and a copy has no board.
        val (store, _) = tempStore()
        val rocket = store.addRocket("Kit")
        store.updateRocket(rocket.id) { it.copy(notes = "54 mm", drogueRateFps = 70.0) }
        store.moveBoard("a1b2", rocket.id)
        store.edit(rocket.id) { it.copy(pidKp = 0.3f) }
        store.saveMagCal("a1b2", MagCalData(-321, 456, -789, 48.2f, 3.7f, "a1b2", 1_000))
        val copy = assertNotNull(store.duplicateRocket(rocket.id))
        assertEquals("Kit copy", copy.name, "iOS naming")
        assertEquals("54 mm", copy.notes)
        assertEquals(70.0, copy.drogueRateFps)
        assertTrue(store.boardsIn(copy.id).isEmpty(), "no boards in the copy")
        val settings = assertNotNull(store.settingsOf(copy.id))
        assertEquals(0.3f, settings.pidKp)
        assertEquals("Kit copy", settings.name)
        assertEquals(70.0, settings.drogueRateFps)
        assertEquals(setOf(ConfigGroup.PID), settings.ownedGroups)
        // The source keeps everything, and the board stays where it was.
        assertEquals(0.3f, store.settingsOf(rocket.id)?.pidKp)
        assertEquals("a1b2", store.calibrationsOf("a1b2").mag?.calibratedOnUnitID)
        assertEquals(rocket.id, store.rocketOfBoard("a1b2")?.id)
        assertEquals(setOf("a1b2"), store.boards.value.keys)
    }

    @Test
    fun duplicateNames_deduped() {
        val (store, _) = tempStore()
        store.addRocket("Kit")
        val second = store.addRocket("Kit")
        assertEquals("Kit 2", second.name)
    }
}

private class Rig(
    val syncer: ActiveRocketSyncer,
    val session: DeviceSession,
    val fw: FakeFirmware,
    val store: RocketProfileStore,
)

private const val READY = """{"st":"READY","fs":16}"""

/** The flight computer is off: the out computer answers for it, with its own copies. */
private const val RAIL_OFF = """{"st":"READY","fs":0}"""

/**
 * boardA on a link where the fake firmware answers the connect by itself
 * (RocketSettingsCasesTest and ActiveRocketSyncerTest play every frame).  With
 * [makeRocket] it flies in "Atlas Profile", which has [flown]'s settings, and
 * the board has them too; without [flown] the rocket is new and owns nothing.
 */
private fun TestScope.rig(
    identityJson: String? =
        """{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R"}""",
    makeRocket: Boolean = true,
    telemetry: String = READY,
    flown: (RocketProfile) -> RocketProfile = { it },
): Rig {
    val fw = FakeFirmware(backgroundScope).apply {
        configIdentityJson = identityJson
    }
    val session = DeviceSession(
        scope = backgroundScope,
        transport = fw,
        connectedDeviceName = "TR-R-Atlas",
        clock = { currentTime },
    )
    session.start()
    runCurrent()
    fw.emitTelemetryJson(telemetry)
    runCurrent()

    val dir = File.createTempFile("prof", "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }
    val store = RocketProfileStore(dir, MemProfileStorage()) { currentTime }
    if (makeRocket) {
        val rocket = store.addRocket("Atlas Profile")
        store.moveBoard("boardA", rocket.id)
        store.edit(rocket.id, mutate = flown)
        store.delivered("boardA", store.owedTo("boardA"))
        store.setActive(rocket.id)
    }

    val syncer = ActiveRocketSyncer(backgroundScope)
    return Rig(syncer, session, fw, store)
}

private fun Rig.sentCommandIds(): List<Int> = fw.commandFrames.map { it[0].toInt() }

/** From now on and for [ms] the board is heard running its flight computer. */
private fun TestScope.hear(r: Rig, ms: Long) {
    for (passed in 0..ms step 500) {
        if (passed > 0) advanceTimeBy(500)
        r.fw.emitTelemetryJson(READY)
        runCurrent()
    }
}

/** It is heard until its flight computer has had the time to take everything written to it. */
private fun TestScope.takesAll(r: Rig) {
    while (r.session.settingsLink.value.run { taken < writes }) hear(r, 500)
}

/**
 * Syncer over a REAL DeviceSession + FakeFirmware — iOS ActiveRocketSyncerTests
 * semantics: a connect that sends nothing, what is read at connect and from the
 * reports that come later, each command as sent, Send All, BS never sent to,
 * the board's calibrations; and what a readback says of the settings (pure).
 */
class BoardSettingsSyncTest {

    /**
     * #915: connecting is not a command.  A board in a rocket that owns
     * nothing has its own settings read into that, and NOTHING
     * flight-affecting is written — only the two cal READs, which ask rather
     * than tell.
     */
    @Test
    fun connect_writesNoConfig_andReadsTheBoardIntoItsNewRocket() = runTest {
        val r = rig()
        val rocketId = assertNotNull(r.store.activeId.value)
        assertEquals(emptySet(), r.store.ownedBy(rocketId), "nothing set, nothing read")
        r.syncer.attach(r.session, r.store)
        runCurrent()
        assertIs<ActiveRocketSyncer.SyncState.Reading>(r.syncer.syncState.value)

        advanceTimeBy(1100)   // choreography: config + identity land
        runCurrent()

        val sent = r.sentCommandIds().toSet()
        // The fourteen config frames #915 removed from the connect path.
        for (cmd in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 88, 11, 34)) {
            assertTrue(cmd !in sent, "cmd $cmd was pushed on connect (sent: $sent)")
        }
        // Cal is still READ (a question, not a write) — the app has none of it.
        assertTrue(61 in sent && 63 in sent, "cal reads still go out")

        // The board's rocket took the board's own settings.
        assertEquals(rocketId, r.store.activeId.value)
        assertEquals(rocketId, r.syncer.matchedRocketId.value)
        assertEquals(0.08f, r.store.activeProfile?.pidKp, "FakeFirmware's kp")
        assertTrue(ConfigGroup.PID in r.store.ownedBy(rocketId))
        assertTrue(r.syncer.exchange.value.firstRead)
        assertTrue(r.syncer.exchange.value.sent.isEmpty())
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.syncer.syncState.value)
    }

    /** A board in a rocket makes that the active one, silently. */
    @Test
    fun knownBoard_makesItsRocketActive_insteadOfPushingTheActiveOne() = runTest {
        val r = rig { it.copy(pidKp = 0.5f) }
        val mine = assertNotNull(r.store.activeId.value)
        val other = r.store.addRocket("Other")
        r.store.moveBoard("boardB", other.id)
        r.store.edit(other.id) { it.copy(pidKp = 0.9f, cameraType = 1) }
        r.store.setActive(other.id)

        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(mine, r.store.activeId.value, "the board's own rocket wins")
        assertEquals(2, r.store.profiles.value.size, "nothing was created")
        for (cmd in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 88, 11, 34)) {
            assertTrue(cmd !in r.sentCommandIds(), "making it active must not push cmd $cmd")
        }
    }

    /** The old #132 behaviour, now reachable only on purpose. */
    @Test
    fun sendAll_sendsEverySetting() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val before = r.fw.commandFrames.size
        r.syncer.sendAllSettings()
        runCurrent()

        val sent = r.sentCommandIds().drop(before).toSet()
        for (cmd in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 88, 34)) {
            assertTrue(cmd in sent, "cmd $cmd missing from Send All (sent: $sent)")
        }
        assertFalse(11 in sent, "cmd 11 (piezo sounds) is retired and must not be sent")
        val all = ConfigGroup.entries.toSet()
        assertEquals(ActiveRocketSyncer.SyncState.Sending(all), r.syncer.syncState.value, "acknowledged, not taken yet")
        takesAll(r)
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.syncer.syncState.value)
        assertEquals(all, r.syncer.exchange.value.sent)
    }

    @Test
    fun roleFlip_afterIdentityLands_isIdleAsABaseStation() = runTest {
        // The SUBSONIC case (#375): the advertised name parses as a rocket,
        // but the config_identity readback says base station.  The syncer
        // must notice on its own — not stick in Reading forever (nobody
        // re-calls attach for it).
        val r = rig(
            identityJson =
                """{"type":"config_identity","uid":"bs1","un":"SUBSONIC","nid":5,"dt":"B"}""",
        )
        val before = r.fw.commandFrames.size
        r.syncer.attach(r.session, r.store)
        runCurrent()
        assertIs<ActiveRocketSyncer.SyncState.Reading>(r.syncer.syncState.value)

        advanceTimeBy(2000)   // identity lands, role corrects to BS
        runCurrent()
        assertIs<ActiveRocketSyncer.SyncState.Idle>(r.syncer.syncState.value)
        // The session's own connect choreography still runs (cmd 20 etc.) —
        // only SETTINGS writes are forbidden on a BS link.
        val settingsCmds = setOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 88, 11, 34, 55, 61, 62, 63)
        val sentAfter = r.sentCommandIds().drop(before)
        assertTrue(
            sentAfter.none { it in settingsCmds },
            "settings writes to a BS: $sentAfter",
        )
    }

    // -- #1472: the camera type is read only from the flight computer --------

    /** config_pyro carrying the FC's camera type (or none, pre-#1472). */
    private fun pyroJson(camTail: String, src: String = "fc"): String =
        """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"p2e":false,"p2m":1,""" +
            """"p2v":100.0,"p3e":false,"p3m":0,"p3v":0.0,"p4e":false,"p4m":0,"p4v":0.0,""" +
            """"src":"$src","fnv":true$camTail}"""

    private fun configJson(camt: Int): String =
        FakeFirmware.DEFAULT_CONFIG_JSON.replace("\"camt\":2", "\"camt\":$camt")

    /** What the rocket took from the board on this connection. */
    private fun Rig.readGroups(): Set<ConfigGroup> = syncer.exchange.value.read

    /**
     * The 2026-09-22 bench state with the fix in both boards: the FC is in
     * GoPro mode, the OC's cache says RunCam, the rocket says GoPro.  The
     * readback carries the FC's type, so the rocket keeps it.
     */
    @Test
    fun benchState_theRocketKeepsTheFlightComputersGoPro() = runTest {
        val r = rig { it.copy(cameraType = 1) }
        r.fw.configJson = configJson(camt = 1)   // the OC serves the FC's type now
        r.fw.configPyroJson = pyroJson(""","camt":1,"camsrc":"fc","camfnv":true""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(1, r.store.activeProfile?.cameraType)
        assertFalse(ConfigGroup.CAMERA in r.readGroups())
        assertFalse("Camera" in r.syncer.unreportedGroups.value)
    }

    /**
     * The same boards behind an out computer that predates #1472: its camt is
     * the RunCam cache.  The rocket keeps GoPro and the app says it cannot
     * verify the camera.
     */
    @Test
    fun preFixOutComputer_itsCachedCameraIsNotRead() = runTest {
        val r = rig { it.copy(cameraType = 1) }
        r.fw.configJson = configJson(camt = 2)
        r.fw.configPyroJson = pyroJson("")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(1, r.store.activeProfile?.cameraType,
            "the OC's cached RunCam must not overwrite the rocket's")
        assertFalse(ConfigGroup.CAMERA in r.readGroups())
        assertTrue("Camera" in r.syncer.unreportedGroups.value)
    }

    /**
     * Connected with the rail off: only the OC's cache is on offer, so the
     * rocket keeps its own; when the FC's report lands the FC's type is read
     * — and said so.
     */
    @Test
    fun railOffAtConnect_theFlightComputersTypeIsReadWhenItArrives() = runTest {
        val r = rig(telemetry = RAIL_OFF) { it.copy(cameraType = 1) }
        r.fw.configJson = configJson(camt = 2)
        r.fw.configPyroJson = pyroJson(""","camt":2,"camsrc":"oc"""", src = "oc")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(1, r.store.activeProfile?.cameraType)
        assertTrue("Camera" in r.syncer.unreportedGroups.value)
        assertEquals(ActiveRocketSyncer.SyncState.WaitingForPower(emptySet()), r.syncer.syncState.value)

        // Rail on: the FC boots, reports RunCam, the OC re-publishes.
        r.fw.emitTelemetryJson(READY)
        r.fw.emitTelemetryJson(pyroJson(""","camt":2,"camsrc":"fc","camfnv":true"""))
        runCurrent()

        assertEquals(2, r.store.activeProfile?.cameraType,
            "the flight computer's own type is the rocket's camera")
        assertTrue(ConfigGroup.CAMERA in r.readGroups())
        assertFalse("Camera" in r.syncer.unreportedGroups.value)
    }

    /**
     * "Camera" can sit in unreportedGroups for good (an OC that predates
     * "camsrc"): the fin layout / flight stabilization / roll groups of the #915 report
     * are read from such a rocket all the same.
     */
    @Test
    fun reportGroupsAreStillRead_whileTheCameraStaysUnverified() = runTest {
        val r = rig()
        r.fw.configPyroJson = pyroJson("")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertEquals(0, r.store.activeProfile?.servoBias2)

        r.fw.emitTelemetryJson(
            """{"type":"config_servo","sb2":40,"sb3":0,"sb4":0,"fmn":-60.00,"fmx":60.00,""" +
                """"faz":[0.0,90.0,180.0,270.0],"frv":0,"frrv":0,"snd":true}""",
        )
        r.fw.emitTelemetryJson(
            """{"type":"config_guid","gng":3.00,"gma":30.0,"gaf":0.50,"gmf":15.0,"gms":30.0,""" +
                """"gcd":0,"gtm":0,"gte":0.0,"gtn":0.0,"gta":0.0,"gkp":0.00,"gkd":0.00,"glw":0}""",
        )
        r.fw.emitTelemetryJson("""{"type":"config_roll","n":0,"wp":[]}""")
        runCurrent()

        assertEquals(40, r.store.activeProfile?.servoBias2,
            "the report groups are read even though the camera is unverified")
        assertEquals(listOf("Camera"), r.syncer.unreportedGroups.value)
    }

    @Test
    fun anEdit_sendsOnlyItsGroup_andIsSynced() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.syncer.syncState.value)

        val before = r.fw.commandFrames.size
        r.store.edit(assertNotNull(r.store.activeId.value)) { it.copy(pidKp = 0.5f) }
        runCurrent()
        // Self-apply (#144): the edit sends exactly one PID frame, and once
        // the board has it the badge says Synced — nothing else is sent again.
        assertEquals(ActiveRocketSyncer.SyncState.Sending(setOf(ConfigGroup.PID)), r.syncer.syncState.value)
        takesAll(r)
        assertEquals(listOf(13), r.sentCommandIds().drop(before))
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.syncer.syncState.value)
    }

    /** cmd 65 carries the rocket's tilt limits, and the rate and tilt terms after them. */
    @Test
    fun aFlightStabilizationEdit_sendsTheTiltLimits() = runTest {
        val r = rig {
            it.copy(
                pnTiltLimitBoostDeg = 25f, pnTiltLimitCoastDeg = 32.5f,
                pnGainFallSpeed = 80f, pnRateDamp = 45f, pnBoostTilt = 60f, pnFinPulseDeg = 7.5f,
            )
        }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val before = r.fw.commandFrames.size
        r.store.edit(assertNotNull(r.store.activeId.value)) { it.copy(pnNavGain = 4f) }
        runCurrent()
        val frame = r.fw.commandFrames.drop(before).single()
        assertEquals(BleCommandId.FLIGHT_STABILIZATION_CONFIG, frame[0].toInt())
        assertEquals(71, frame.size)
        val tail = java.nio.ByteBuffer.wrap(frame, 46, 25).order(java.nio.ByteOrder.LITTLE_ENDIAN)
        assertEquals(listOf(25f, 32.5f, 80f, 45f, 60f, 7.5f), List(6) { tail.float })
        assertEquals(1.toByte(), tail.get(), "this app knows the rate and tilt terms")
    }

    /**
     * config_tilt lands between config_guid and config_roll: the tilt limits
     * are read with the flight stabilization parameters.
     */
    @Test
    fun theLateReport_carriesTheTiltLimits() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertEquals(15f, r.store.activeProfile?.pnTiltLimitBoostDeg)

        r.emitConfigReport(servoBias2 = 0, tilt = """{"type":"config_tilt","gtlb":25.0,"gtlc":32.5}""")
        runCurrent()

        assertEquals(25f, r.store.activeProfile?.pnTiltLimitBoostDeg)
        assertEquals(32.5f, r.store.activeProfile?.pnTiltLimitCoastDeg)
        assertTrue(ConfigGroup.FLIGHT_STABILIZATION in r.readGroups())
    }

    /** No config_tilt (older firmware): the report still lands, the limits stay. */
    @Test
    fun theLateReport_withoutConfigTilt_keepsTheRocketsTiltLimits() = runTest {
        val r = rig { it.copy(pnTiltLimitBoostDeg = 25f, pnTiltLimitCoastDeg = 32.5f) }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        r.emitConfigReport(servoBias2 = 40)
        runCurrent()

        val cfg = assertNotNull(r.session.rocketConfig.value)
        assertEquals(listOf("Camera"), r.syncer.unreportedGroups.value, "the report is in")
        assertNull(cfg.flightStabilizationTilt)
        assertEquals(40, r.store.activeProfile?.servoBias2)
        assertEquals(3f, r.store.activeProfile?.pnNavGain, "the flight stabilization parameters were read")
        assertEquals(25f, r.store.activeProfile?.pnTiltLimitBoostDeg)
        assertEquals(32.5f, r.store.activeProfile?.pnTiltLimitCoastDeg)
    }

    /**
     * cmd 81 carries the rocket's offset, and the cached readback follows at
     * once (iOS sendAntennaOffsetConfig) — but only on a rocket that reported
     * the setting, so firmware without it is never painted as having it. The
     * mirror is what was sent, not the flight computer's report, so it is not
     * marked as the flight computer's until the next readback says so.
     */
    @Test
    fun anAntennaOffsetEdit_sendsCmd81_andMirrorsTheReadback() = runTest {
        val r = rig()
        r.fw.configJson = antennaConfigJson(""""antk":0,"antx":0,"anty":0,"antz":0,"antsrc":"fc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertEquals(AntennaOffset.UNKNOWN, r.session.rocketConfig.value?.antennaOffset)
        assertEquals(true, r.session.rocketConfig.value?.antennaOffsetFromFlightComputer)

        val id = assertNotNull(r.store.activeId.value)
        r.store.edit(id) { it.withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        val before = r.fw.commandFrames.size
        runCurrent()

        val frames = r.fw.commandFrames.drop(before)
        assertEquals(1, frames.size)
        assertContentEquals(Commands.antennaOffset(true, 312, -25, 4), frames[0])
        assertEquals(AntennaOffset(true, 312, -25, 4), r.session.rocketConfig.value?.antennaOffset)
        assertEquals(false, r.session.rocketConfig.value?.antennaOffsetFromFlightComputer)
    }

    private fun antennaConfigJson(keys: String): String =
        FakeFirmware.DEFAULT_CONFIG_JSON.removeSuffix("}") + ",$keys}"

    /**
     * The out computer's copy of the last cmd 81 it relayed ("antsrc":"oc",
     * or no key from an out computer that predates it) is not the flight
     * computer's offset: the rocket keeps its own.
     */
    @Test
    fun connect_theOutComputersAntennaOffsetIsNotRead() = runTest {
        for (src in listOf(""","antsrc":"oc"""", "")) {
            val r = rig { it.withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
            r.fw.configJson = antennaConfigJson(""""antk":0,"antx":0,"anty":0,"antz":0$src""")
            r.syncer.attach(r.session, r.store)
            advanceTimeBy(1100)
            runCurrent()

            assertEquals(AntennaOffset.UNKNOWN, r.session.rocketConfig.value?.antennaOffset, src)
            assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset, src)
            assertFalse(ConfigGroup.ANTENNA_OFFSET in r.readGroups(), src)
            r.syncer.detach()
        }
    }

    @Test
    fun connect_theFlightComputersAntennaOffsetIsRead() = runTest {
        val r = rig { it.withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.fw.configJson = antennaConfigJson(""""antk":0,"antx":0,"anty":0,"antz":0,"antsrc":"fc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(AntennaOffset.UNKNOWN, r.store.activeProfile?.antennaOffset)
        assertTrue(ConfigGroup.ANTENNA_OFFSET in r.readGroups())
    }

    /**
     * boardA connected with the rail off, in a rocket whose offset is
     * (312, -25, 4): the out computer answers with its own copies, the offset
     * it relayed last (10, 20, 30) among them.
     */
    private fun TestScope.railOffRig(): Rig {
        val r = rig(telemetry = RAIL_OFF) { it.withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.fw.configJson = antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"oc"""")
        r.fw.configPyroJson = pyroJson("", src = "oc")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        return r
    }

    /** The flight computer boots, and what the out computer re-publishes is its own: its offset is [antenna]. */
    private fun TestScope.railOn(r: Rig, antenna: String) {
        for (frame in listOf(READY, pyroJson(""), antennaConfigJson("""$antenna,"antsrc":"fc""""))) {
            r.fw.emitTelemetryJson(frame)
            runCurrent()
        }
    }

    /**
     * Connected with the rail off: only the out computer's copy is on offer,
     * so the rocket keeps its own; when the flight computer's report lands
     * (the out computer sends the readback again) its offset is read, and said
     * so — as the camera's.
     */
    @Test
    fun railOffAtConnect_theFlightComputersAntennaOffsetIsReadWhenItArrives() = runTest {
        val r = railOffRig()
        assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset)
        assertFalse(ConfigGroup.ANTENNA_OFFSET in r.readGroups())

        railOn(r, """"antk":1,"antx":100,"anty":0,"antz":-50""")

        assertEquals(AntennaOffset(true, 100, 0, -50), r.store.activeProfile?.antennaOffset,
            "the flight computer's own offset is the rocket's")
        assertTrue(ConfigGroup.ANTENNA_OFFSET in r.readGroups())
    }

    /** The same, with the flight computer agreeing with the rocket: nothing to say. */
    @Test
    fun railOffAtConnect_aFlightComputerThatAgreesChangesNothing() = runTest {
        val r = railOffRig()
        assertEquals(ActiveRocketSyncer.SyncState.WaitingForPower(emptySet()), r.syncer.syncState.value)

        railOn(r, """"antk":1,"antx":312,"anty":-25,"antz":4""")

        assertEquals(true, r.session.rocketConfig.value?.antennaOffsetFromFlightComputer)
        assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset)
        assertFalse(ConfigGroup.ANTENNA_OFFSET in r.readGroups())
        assertEquals(ActiveRocketSyncer.SyncState.Synced, r.syncer.syncState.value)
    }

    /**
     * Moved to a new rocket before the report comes: that one takes the flight
     * computer's offset, as it takes everything the board holds (it used to be
     * left at Unknown).  The rocket the board left keeps its own.
     */
    @Test
    fun railOffAtConnect_afterAMoveTheLateOffsetIsTheNewRockets() = runTest {
        val r = railOffRig()
        val first = assertNotNull(r.store.activeId.value)

        val backup = r.store.addRocket("Backup")
        r.store.moveBoard("boardA", backup.id)
        runCurrent()
        assertEquals(backup.id, r.store.activeId.value)
        assertEquals(AntennaOffset.UNKNOWN, r.store.activeProfile?.antennaOffset)
        railOn(r, """"antk":1,"antx":100,"anty":0,"antz":-50""")

        assertEquals(AntennaOffset(true, 100, 0, -50), r.store.activeProfile?.antennaOffset)
        assertTrue(ConfigGroup.ANTENNA_OFFSET in r.readGroups())
        assertEquals(AntennaOffset(true, 312, -25, 4), r.store.settingsOf(first)?.antennaOffset)
    }

    /**
     * The user sets the offset with the rail off: nothing is sent until the
     * flight computer runs (the cmd 81 used to wait in the out computer), and
     * its boot report still carries its old value as its own.  That report is
     * not the rocket disagreeing with the phone: the user's value stands, and
     * is sent.
     */
    @Test
    fun railOffAtConnect_anOffsetTheUserSetSinceIsNotOverwrittenByTheLateReport() = runTest {
        val r = railOffRig()

        val id = assertNotNull(r.store.activeId.value)
        r.store.edit(id) { it.withAntennaOffset(AntennaOffset(true, 50, 60, 70)) }
        val sent = r.fw.commandFrames.size
        runCurrent()
        assertEquals(sent, r.fw.commandFrames.size)
        assertEquals(
            ActiveRocketSyncer.SyncState.WaitingForPower(setOf(ConfigGroup.ANTENNA_OFFSET)), r.syncer.syncState.value,
        )

        railOn(r, """"antk":1,"antx":10,"anty":20,"antz":30""")

        assertContentEquals(
            Commands.antennaOffset(true, 50, 60, 70),
            r.fw.commandFrames.drop(sent).single { it[0].toInt() == BleCommandId.ANTENNA_OFFSET },
        )
        assertEquals(AntennaOffset(true, 10, 20, 30), r.session.rocketConfig.value?.antennaOffset)
        assertEquals(true, r.session.rocketConfig.value?.antennaOffsetFromFlightComputer)
        assertEquals(AntennaOffset(true, 50, 60, 70), r.store.activeProfile?.antennaOffset,
            "the user's offset stands")
        assertFalse(ConfigGroup.ANTENNA_OFFSET in r.readGroups())
        takesAll(r)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, r.syncer.syncState.value)

        // Sent on this connection: a later report of the flight computer's is not read either.
        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":100,"anty":0,"antz":-50,"antsrc":"fc""""))
        runCurrent()
        assertEquals(AntennaOffset(true, 50, 60, 70), r.store.activeProfile?.antennaOffset)
        assertFalse(ConfigGroup.ANTENNA_OFFSET in r.readGroups())
    }

    /**
     * #1775: a pyro config the rocket would refuse is never sent.  The
     * Settings screen saves every toggle, so a channel switched to altitude
     * before its value is set would send 0 m; held back, the rocket keeps what
     * it holds, and once the value passes the config goes.
     */
    @Test
    fun pyroPush_aConfigTheRocketWouldRefuseIsHeldBack() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val id = assertNotNull(r.store.activeId.value)
        r.store.edit(id) { it.copy(pyro3Enabled = true, pyro3TriggerMode = 1, pyro3TriggerValue = 0f) }
        val sent = r.fw.commandFrames.size
        runCurrent()
        assertTrue(r.fw.commandFrames.drop(sent).none { it[0].toInt() == BleCommandId.PYRO_CONFIG })
        assertEquals(ActiveRocketSyncer.SyncState.Failed(PyroTriggerRule.notSentText(3)), r.syncer.syncState.value)

        r.store.edit(id) { it.copy(pyro3TriggerValue = 150f) }
        runCurrent()
        assertEquals(1, r.fw.commandFrames.drop(sent).count { it[0].toInt() == BleCommandId.PYRO_CONFIG })
    }

    /**
     * cmd 34 is the 28-byte PyroConfigFrame: every channel's tilt lockout
     * after the 24-byte config, whatever its mode, and the cached readback
     * mirrors them with the rest of the channel.
     */
    @Test
    fun pyroPush_carriesEachChannelsTiltLockout() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        // Edited after the connect, which took the rocket's channels.
        val id = assertNotNull(r.store.activeId.value)
        r.store.edit(id) {
            it.copy(
                pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
                pyro4MaxTiltDeg = 33, pyro3MaxTiltEverDeg = 70, pyro3MinHeightM = 152.4f, pyro3MinClimbMps = 45.72f,
                pyro3UntilTiltOn = true, pyro3UntilTiltDeg = 12, pyro3UntilMaxDelayS = 15f,
                // On, but channel 4 is a recovery channel: the rocket gets 0 and 0.
                pyro4UntilTiltOn = true, pyro4UntilTiltDeg = 9, pyro4UntilMaxDelayS = 20f,
                // Off: 0 and 0, whatever it holds.
                pyro2UntilTiltOn = false, pyro2UntilTiltDeg = 30,
            )
        }
        val sent = r.fw.commandFrames.size
        runCurrent()
        val frame = r.fw.commandFrames.drop(sent).single()
        assertEquals(BleCommandId.PYRO_CONFIG, frame[0].toInt())
        assertEquals(77, frame.size)
        // Delay until: the predicted tilts (frame 65-68), then the max delays
        // in ms (frame 69-76, u16 little-endian).
        assertEquals(listOf(0, 0, 12, 0), frame.slice(65..68).map { it.toInt() and 0xFF })
        assertEquals(
            listOf(0, 0, 15000, 0),
            (0..3).map { (frame[69 + 2 * it].toInt() and 0xFF) or ((frame[70 + 2 * it].toInt() and 0xFF) shl 8) },
        )
        assertEquals(3, frame[1 + 2 * 6 + 1].toInt())   // channel 3's mode byte
        assertEquals(listOf(20, 20, 25, 33), frame.slice(25..28).map { it.toInt() and 0xFF })
        assertEquals(listOf(60, 60, 70, 60), frame.slice(29..32).map { it.toInt() and 0xFF })
        fun f32At(payloadOffset: Int): Float {
            val o = 1 + payloadOffset
            return Float.fromBits(
                (frame[o].toInt() and 0xFF) or ((frame[o + 1].toInt() and 0xFF) shl 8) or
                    ((frame[o + 2].toInt() and 0xFF) shl 16) or ((frame[o + 3].toInt() and 0xFF) shl 24),
            )
        }
        assertEquals(listOf(15f, 15f, 152.4f, 15f), (0..3).map { f32At(32 + 4 * it) })
        assertEquals(listOf(15f, 15f, 45.72f, 15f), (0..3).map { f32At(48 + 4 * it) })
        val cfg = assertNotNull(r.session.rocketConfig.value)
        assertEquals(25, cfg.pyro3MaxTiltDeg)
        assertEquals(33, cfg.pyro4MaxTiltDeg)
        assertEquals(70, cfg.pyro3MaxTiltEverDeg)
        assertEquals(152.4f, cfg.pyro3MinHeightM)
        assertEquals(45.72f, cfg.pyro3MinClimbMps)
        // The mirror holds delay until as it went on the wire.
        assertEquals(listOf<Int?>(0, 0, 12, 0),
            listOf(cfg.pyro1UntilTiltDeg, cfg.pyro2UntilTiltDeg, cfg.pyro3UntilTiltDeg, cfg.pyro4UntilTiltDeg))
        assertEquals(15f, cfg.pyro3UntilMaxDelayS)
        assertEquals(0f, cfg.pyro4UntilMaxDelayS)
    }

    /** An ascent channel with no tilt lockout the rocket takes is held back. */
    @Test
    fun pyroPush_anAscentChannelsRefusedTiltIsHeldBack() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val id = assertNotNull(r.store.activeId.value)
        r.store.edit(id) {
            it.copy(pyro2Enabled = true, pyro2TriggerMode = 2, pyro2TriggerValue = 0.5f, pyro2MaxTiltDeg = 50)
        }
        val sent = r.fw.commandFrames.size
        runCurrent()
        assertTrue(r.fw.commandFrames.drop(sent).none { it[0].toInt() == BleCommandId.PYRO_CONFIG })

        r.store.edit(id) { it.copy(pyro2MaxTiltDeg = 45) }
        runCurrent()
        assertEquals(1, r.fw.commandFrames.drop(sent).count { it[0].toInt() == BleCommandId.PYRO_CONFIG })
        takesAll(r)

        // A since-launch tilt under the tilt when it fires, or a floor the
        // rocket refuses: held back the same way.  Set right again it is what
        // the rocket has, so nothing goes then either.
        for (bad in listOf<(RocketProfile) -> RocketProfile>(
            { it.copy(pyro2MaxTiltEverDeg = 44) },
            { it.copy(pyro2MaxTiltEverDeg = 91) },
            { it.copy(pyro2MinHeightM = 2f) },
            { it.copy(pyro2MinClimbMps = 1001f) },
            // Delay until, on: a predicted tilt past the tilt when it fires
            // (45 here) or 0, a max delay before the delay (0.5 s) or past 60 s.
            { it.copy(pyro2UntilTiltOn = true, pyro2UntilTiltDeg = 46) },
            { it.copy(pyro2UntilTiltOn = true, pyro2UntilTiltDeg = 0) },
            { it.copy(pyro2UntilTiltOn = true, pyro2UntilMaxDelayS = 0.49f) },
            { it.copy(pyro2UntilTiltOn = true, pyro2UntilMaxDelayS = 60.01f) },
            // The delay moved past the max delay.
            { it.copy(pyro2UntilTiltOn = true, pyro2TriggerValue = 10.5f) },
        )) {
            r.store.edit(id) { bad(it) }
            val before = r.fw.commandFrames.size
            runCurrent()
            assertTrue(r.fw.commandFrames.drop(before).none { it[0].toInt() == BleCommandId.PYRO_CONFIG })
            assertEquals(ActiveRocketSyncer.SyncState.Failed(PyroTriggerRule.notSentText(2)), r.syncer.syncState.value)
            r.store.edit(id) {
                it.copy(
                    pyro2MaxTiltEverDeg = 60, pyro2MinHeightM = 15f, pyro2MinClimbMps = 15f,
                    pyro2TriggerValue = 0.5f, pyro2UntilTiltOn = false, pyro2UntilTiltDeg = 10,
                    pyro2UntilMaxDelayS = 10f,
                )
            }
            runCurrent()
            assertEquals(before, r.fw.commandFrames.size)
            assertEquals(ActiveRocketSyncer.SyncState.Synced, r.syncer.syncState.value)
        }

        // Off, its values are not read: the same refused pair goes (as 0 and 0).
        r.store.edit(id) { it.copy(pyro2UntilTiltOn = false, pyro2UntilTiltDeg = 0, pyro2UntilMaxDelayS = 99f) }
        val offBefore = r.fw.commandFrames.size
        runCurrent()
        val off = r.fw.commandFrames.drop(offBefore).single { it[0].toInt() == BleCommandId.PYRO_CONFIG }
        assertEquals(List(12) { 0 }, off.drop(65).map { it.toInt() and 0xFF })
        // And on, with a predicted tilt and max delay it takes: sent.
        r.store.edit(id) { it.copy(pyro2UntilTiltOn = true, pyro2UntilTiltDeg = 45, pyro2UntilMaxDelayS = 0.5f) }
        val onBefore = r.fw.commandFrames.size
        runCurrent()
        val on = r.fw.commandFrames.drop(onBefore).single { it[0].toInt() == BleCommandId.PYRO_CONFIG }
        assertEquals(listOf(0, 45, 0, 0), on.slice(65..68).map { it.toInt() and 0xFF })
        assertEquals(500, (on[71].toInt() and 0xFF) or ((on[72].toInt() and 0xFF) shl 8))
    }

    /**
     * config_pyro's "p<n>t" is read with the channel.  Only once the other
     * limits had the time to come (config_pyro_lim, which this firmware does
     * not have): the rocket has channels of its own.
     */
    @Test
    fun connect_readsAnAscentChannelsReportedTilt() = runTest {
        val r = rig { it.copy(pyro1MaxTiltDeg = 33) }
        r.fw.configPyroJson =
            """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"p2e":false,"p2m":1,"p2v":100.0,""" +
                """"p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":true,"p4m":2,"p4v":0.75,"p4t":15,""" +
                """"src":"fc","fnv":true}"""
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertFalse(ConfigGroup.PYRO in r.readGroups())
        hear(r, ActiveRocketSyncer.ANSWER_WAIT_MS)

        val p = assertNotNull(r.store.activeProfile)
        assertEquals(3, p.pyro3TriggerMode)
        assertEquals(1.25f, p.pyro3TriggerValue)
        assertEquals(25, p.pyro3MaxTiltDeg)
        assertEquals(2, p.pyro4TriggerMode)
        assertEquals(0.75f, p.pyro4TriggerValue)
        assertEquals(15, p.pyro4MaxTiltDeg)
        // Channel 1 is a recovery channel, which has none: the default again.
        assertEquals(PyroTriggerRule.DEFAULT_MAX_TILT_DEG, p.pyro1MaxTiltDeg)
        assertTrue(ConfigGroup.PYRO in r.readGroups(), "${r.readGroups()}")
    }

    /**
     * config_pyro_lim, right after config_pyro in the connect burst: the
     * ascent channels' since-launch tilt and floors are read too.
     */
    @Test
    fun connect_readsTheAscentChannelsReportedLimits() = runTest {
        val r = rig {
            it.copy(
                pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
                pyro4Enabled = true, pyro4TriggerMode = 2, pyro4TriggerValue = 0.75f, pyro4MaxTiltDeg = 15,
                pyro1MaxTiltEverDeg = 33,
            )
        }
        // Channels 1 and 2 as the rocket has them, so only the limits differ.
        r.fw.configPyroJson =
            """{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":true,"p4m":2,"p4v":0.75,"p4t":15,""" +
                """"src":"fc","fnv":true}"""
        r.fw.configPyroLimJson =
            """{"type":"config_pyro_lim","p3te":70,"p3h":152.4,"p3c":45.7,"p4te":45,"p4h":15.0,"p4c":15.0,"src":"fc"}"""
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val p = assertNotNull(r.store.activeProfile)
        assertEquals(70, p.pyro3MaxTiltEverDeg)
        assertEquals(152.4f, p.pyro3MinHeightM)
        assertEquals(45.7f, p.pyro3MinClimbMps)
        assertEquals(45, p.pyro4MaxTiltEverDeg)
        assertEquals(15f, p.pyro4MinHeightM)
        // Channel 1 is a recovery channel: the rocket keeps its own.
        assertEquals(33, p.pyro1MaxTiltEverDeg)
        assertTrue(ConfigGroup.PYRO in r.readGroups(), "${r.readGroups()}")
    }

    /**
     * A config_pyro_lim that comes later than the rest (or on its own) is
     * still read, by the same rule, and named.
     */
    @Test
    fun aLateConfigPyroLim_isReadWhenItLands() = runTest {
        val r = rig {
            it.copy(
                pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
            )
        }
        r.fw.configPyroJson =
            """{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"src":"fc","fnv":true}"""
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertEquals(60, r.store.activeProfile?.pyro3MaxTiltEverDeg)
        assertFalse(ConfigGroup.PYRO in r.readGroups(), "${r.readGroups()}")

        r.fw.emitTelemetryJson("""{"type":"config_pyro_lim","p3te":70,"p3h":30.5,"p3c":20.0,"src":"fc"}""")
        runCurrent()
        val p = assertNotNull(r.store.activeProfile)
        assertEquals(70, p.pyro3MaxTiltEverDeg)
        assertEquals(30.5f, p.pyro3MinHeightM)
        assertEquals(20f, p.pyro3MinClimbMps)
        assertTrue(ConfigGroup.PYRO in r.readGroups(), "${r.readGroups()}")
        assertTrue(34 !in r.sentCommandIds())
    }

    /** A late config_pyro_lim never undoes a pyro config sent on this connection. */
    @Test
    fun aLateConfigPyroLim_leavesWhatWasSentOnThisConnection() = runTest {
        val r = rig {
            it.copy(
                pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
            )
        }
        r.fw.configPyroJson =
            """{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"src":"fc","fnv":true}"""
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        // Past the wait for the limits: until then a pyro change is not
        // written over limits the phone has not seen.
        hear(r, ActiveRocketSyncer.ANSWER_WAIT_MS)
        val id = assertNotNull(r.store.activeId.value)
        r.store.edit(id) { it.copy(pyro3MaxTiltEverDeg = 80) }
        runCurrent()
        assertTrue(34 in r.sentCommandIds(), "written once the wait is over")

        r.fw.emitTelemetryJson("""{"type":"config_pyro_lim","p3te":70,"p3h":30.5,"p3c":20.0,"src":"fc"}""")
        runCurrent()
        val p = assertNotNull(r.store.activeProfile)
        assertEquals(80, p.pyro3MaxTiltEverDeg)
        assertEquals(15f, p.pyro3MinHeightM)
        assertEquals(ActiveRocketSyncer.SyncState.ConfirmingPyro, r.syncer.syncState.value, "other limits confirm nothing")
    }

    /**
     * The whole round trip at connect: a cmd-34 frame with delay until on
     * (the encoder), stated back by the fake out computer as the firmware
     * builds config_pyro + config_pyro_lim from it, parsed by the session and
     * read into a rocket that had it off.
     */
    @Test
    fun connect_readsDelayUntil_fromTheReadbackOfACmd34Frame() = runTest {
        val r = rig {
            it.copy(
                pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
                pyro4Enabled = true, pyro4TriggerMode = 2, pyro4TriggerValue = 0.75f, pyro4MaxTiltDeg = 15,
                // Channel 4 held on here; the rocket has it off.
                pyro4UntilTiltOn = true, pyro4UntilTiltDeg = 7, pyro4UntilMaxDelayS = 20f,
            )
        }
        val frame = Commands.pyroConfig(
            listOf(
                PyroChannelConfig(true, 0, 1.0f),
                PyroChannelConfig(false, 1, 100f),
                PyroChannelConfig(true, 3, 1.25f, 25, untilTiltOn = true, untilTiltDeg = 12, untilMaxDelayS = 15.5f),
                PyroChannelConfig(true, 2, 0.75f, 15),
            ),
        )
        val (pyro, lim) = FakeFirmware.pyroReadbackJson(frame.copyOfRange(1, frame.size))
        assertTrue("\"p3ut\":12,\"p3um\":15.50" in assertNotNull(lim), lim)
        assertTrue("\"p4ut\":0,\"p4um\":0.00" in lim, lim)
        r.fw.configPyroJson = pyro
        r.fw.configPyroLimJson = lim
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val cfg = assertNotNull(r.session.rocketConfig.value)
        assertEquals(12, cfg.pyro3UntilTiltDeg)
        assertEquals(15.5f, cfg.pyro3UntilMaxDelayS)
        assertEquals(0, cfg.pyro4UntilTiltDeg)
        val p = assertNotNull(r.store.activeProfile)
        assertEquals(true, p.pyro3UntilTiltOn)
        assertEquals(12, p.pyro3UntilTiltDeg)
        assertEquals(15.5f, p.pyro3UntilMaxDelayS)
        // Off on the rocket: off here, its values kept for when it is switched on.
        assertEquals(false, p.pyro4UntilTiltOn)
        assertEquals(7, p.pyro4UntilTiltDeg)
        assertEquals(20f, p.pyro4UntilMaxDelayS)
        assertTrue(ConfigGroup.PYRO in r.readGroups(), "${r.readGroups()}")
        // And sent back, it is the very frame the rocket holds.
        val sent = r.fw.commandFrames.size
        r.syncer.sendAllSettings()
        runCurrent()
        val back = r.fw.commandFrames.drop(sent).single { it[0].toInt() == BleCommandId.PYRO_CONFIG }
        assertContentEquals(frame, back)
    }

    /**
     * After a pyro edit, the fake rocket states back what it took (as the
     * flight computer's report does), and the session's readback carries
     * delay until as sent: that is what confirms it.
     */
    @Test
    fun aPyroEdit_isConfirmedByTheReadbackThatCarriesDelayUntil() = runTest {
        val r = rig {
            it.copy(
                pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
            )
        }
        r.fw.configPyroJson =
            """{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"src":"fc","fnv":true}"""
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertNull(r.session.rocketConfig.value?.pyro3UntilTiltDeg)

        r.fw.pyroConfigEcho = true
        val id = assertNotNull(r.store.activeId.value)
        r.store.edit(id) { it.copy(pyro3UntilTiltOn = true, pyro3UntilTiltDeg = 20, pyro3UntilMaxDelayS = 30f) }
        // The app asks for the report once the flight computer has had the time to take it.
        takesAll(r)
        val cfg = assertNotNull(r.session.rocketConfig.value)
        assertEquals(20, cfg.pyro3UntilTiltDeg)
        assertEquals(30f, cfg.pyro3UntilMaxDelayS)
        assertEquals(PyroConfigSource.FLIGHT_COMPUTER, cfg.pyroLimitsSource)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, r.syncer.syncState.value)
        // The next connect's readback says the same.
        assertTrue("\"p3ut\":20,\"p3um\":30.00" in assertNotNull(r.fw.configPyroLimJson))

        // Switched off: the rocket reports 0, and the settings keep its values.
        r.store.edit(id) { it.copy(pyro3UntilTiltOn = false) }
        runCurrent()
        takesAll(r)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, r.syncer.syncState.value)
        assertEquals(0, r.session.rocketConfig.value?.pyro3UntilTiltDeg)
        val p = assertNotNull(r.store.activeProfile)
        assertEquals(false, p.pyro3UntilTiltOn)
        assertEquals(20, p.pyro3UntilTiltDeg)
        assertEquals(30f, p.pyro3UntilMaxDelayS)
    }

    /** Firmware that reports none of an ascent channel's limits: the channel is read, the rocket keeps its own limits. */
    @Test
    fun connect_withoutReportedTilts_keepsTheRockets() = runTest {
        val r = rig {
            it.copy(
                pyro3MaxTiltDeg = 25, pyro4MaxTiltDeg = 15,
                pyro3MaxTiltEverDeg = 70, pyro3MinHeightM = 30.5f, pyro4MinClimbMps = 20f,
            )
        }
        r.fw.configPyroJson =
            """{"type":"config_pyro","p1e":true,"p3e":true,"p3m":3,"p3v":1.25,"p4e":true,"p4m":2,"p4v":0.75}"""
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val p = assertNotNull(r.store.activeProfile)
        assertEquals(listOf(true, false, true, true), p.pyroChannels.map { it.enabled })
        assertEquals(25, p.pyro3MaxTiltDeg)
        assertEquals(15, p.pyro4MaxTiltDeg)
        assertEquals(70, p.pyro3MaxTiltEverDeg)
        assertEquals(30.5f, p.pyro3MinHeightM)
        assertEquals(20f, p.pyro4MinClimbMps)
        assertNull(r.session.rocketConfig.value?.pyro3MaxTiltDeg)
        assertNull(r.session.rocketConfig.value?.pyro3MaxTiltEverDeg)
        assertNull(r.session.rocketConfig.value?.pyroLimitsSource)
    }

    /**
     * #1775: Send All with a pyro trigger the rocket would refuse sends
     * everything else and says the deployment settings did not go, instead of
     * Synced.
     */
    @Test
    fun sendAll_aRefusedPyroConfigIsHeldBackAndSaysSo() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val id = assertNotNull(r.store.activeId.value)
        r.store.edit(id) { it.copy(pyro2Enabled = true, pyro2TriggerMode = 1, pyro2TriggerValue = 0f) }
        val sent = r.fw.commandFrames.size
        r.syncer.sendAllSettings()
        runCurrent()
        val frames = r.fw.commandFrames.drop(sent)
        assertTrue(frames.none { it[0].toInt() == BleCommandId.PYRO_CONFIG })
        assertEquals(
            listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 88),
            frames.map { it[0].toInt() }.filterNot { it == 61 || it == 63 }, "everything else still goes",
        )
        assertEquals(
            ActiveRocketSyncer.SyncState.Failed(PyroTriggerRule.notSentText(2)),
            r.syncer.syncState.value,
        )

        r.store.edit(id) { it.copy(pyro2TriggerValue = 150f) }
        takesAll(r)
        assertEquals(1, r.fw.commandFrames.drop(sent).count { it[0].toInt() == BleCommandId.PYRO_CONFIG })
        assertEquals(ActiveRocketSyncer.SyncState.Synced, r.syncer.syncState.value)
    }

    /**
     * Send all with the rail off: the rocket's offset is as it was, but the
     * send is the user's act.  It waits for the flight computer (as an edit
     * does), and the boot report (its old value, as "fc") is not read over it.
     */
    @Test
    fun railOffAtConnect_sendAllIsNotOverwrittenByTheLateReport() = runTest {
        val r = railOffRig()

        val sent = r.fw.commandFrames.size
        r.syncer.sendAllSettings()
        runCurrent()
        assertEquals(sent, r.fw.commandFrames.size)

        railOn(r, """"antk":1,"antx":10,"anty":20,"antz":30""")

        assertContentEquals(
            Commands.antennaOffset(true, 312, -25, 4),
            r.fw.commandFrames.drop(sent).single { it[0].toInt() == BleCommandId.ANTENNA_OFFSET },
        )
        assertEquals(AntennaOffset(true, 10, 20, 30), r.session.rocketConfig.value?.antennaOffset)
        assertEquals(true, r.session.rocketConfig.value?.antennaOffsetFromFlightComputer)
        assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset,
            "the offset sent stands")
        assertFalse(ConfigGroup.ANTENNA_OFFSET in r.readGroups())
    }

    /**
     * The user changes the offset and sets it back before the flight computer
     * reports: the rocket's offset is the one it had, but both edits were the
     * user's.  The boot report's old value is not read over them, and only the
     * last is sent.
     */
    @Test
    fun railOffAtConnect_anOffsetChangedAndSetBackIsNotOverwrittenByTheLateReport() = runTest {
        val r = railOffRig()

        val id = assertNotNull(r.store.activeId.value)
        val sent = r.fw.commandFrames.size
        for (offset in listOf(AntennaOffset(true, 50, 60, 70), AntennaOffset(true, 312, -25, 4))) {
            r.store.edit(id) { it.withAntennaOffset(offset) }
            runCurrent()
        }
        assertEquals(sent, r.fw.commandFrames.size)

        railOn(r, """"antk":1,"antx":10,"anty":20,"antz":30""")

        assertContentEquals(
            Commands.antennaOffset(true, 312, -25, 4),
            r.fw.commandFrames.drop(sent).single { it[0].toInt() == BleCommandId.ANTENNA_OFFSET },
        )
        assertEquals(true, r.session.rocketConfig.value?.antennaOffsetFromFlightComputer)
        assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset,
            "the user's offset stands")
        assertFalse(ConfigGroup.ANTENNA_OFFSET in r.readGroups())
        takesAll(r)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, r.syncer.syncState.value)
    }

    /**
     * The three #915 config-report frames the out computer relays after the
     * config frame, each one a copy of the current readback plus its group.
     */
    private fun Rig.emitConfigReport(servoBias2: Int, tilt: String? = null) {
        fw.emitTelemetryJson(
            """{"type":"config_servo","sb2":$servoBias2,"sb3":0,"sb4":0,"fmn":-60.00,"fmx":60.00,""" +
                """"faz":[0.0,90.0,180.0,270.0],"frv":0,"frrv":0,"snd":true}""",
        )
        fw.emitTelemetryJson(
            """{"type":"config_guid","gng":3.00,"gma":30.0,"gaf":0.50,"gmf":15.0,"gms":30.0,""" +
                """"gcd":0,"gtm":0,"gte":0.0,"gtn":0.0,"gta":0.0,"gkp":0.00,"gkd":0.00,"glw":0,"gen":false}""",
        )
        tilt?.let { fw.emitTelemetryJson(it) }
        fw.emitTelemetryJson("""{"type":"config_roll","n":0,"wp":[]}""")
    }

    /**
     * The same user edit, with the report groups also missing at connect (the
     * out computer's normal boot state).  When the rail comes up the flight
     * computer's boot report (its old offset, as "fc") lands, then the report
     * groups, which carry it along: those are read, and the user's offset
     * stands.
     */
    @Test
    fun railOffAtConnect_theReportGroupsDoNotOverwriteAnOffsetTheUserSetSince() = runTest {
        val r = railOffRig()
        assertTrue("Fin layout" in r.syncer.unreportedGroups.value, "no report groups at connect")
        assertEquals(0, r.store.activeProfile?.servoBias2)

        val id = assertNotNull(r.store.activeId.value)
        r.store.edit(id) { it.withAntennaOffset(AntennaOffset(true, 50, 60, 70)) }
        runCurrent()

        railOn(r, """"antk":1,"antx":10,"anty":20,"antz":30""")
        r.emitConfigReport(servoBias2 = 40)
        runCurrent()

        val cfg = assertNotNull(r.session.rocketConfig.value)
        assertEquals(listOf("Camera"), r.syncer.unreportedGroups.value, "the report groups are in")
        assertEquals(AntennaOffset(true, 10, 20, 30), cfg.antennaOffset)
        assertEquals(true, cfg.antennaOffsetFromFlightComputer)
        assertEquals(40, r.store.activeProfile?.servoBias2)
        assertEquals(AntennaOffset(true, 50, 60, 70), r.store.activeProfile?.antennaOffset,
            "the user's offset stands")
        assertFalse(ConfigGroup.ANTENNA_OFFSET in r.readGroups())
    }

    /**
     * What a later report brings is added to what was already said to be read:
     * here the "GNSS antenna offset" of the boot report.
     */
    @Test
    fun railOffAtConnect_theReportGroupsAddToWhatWasRead() = runTest {
        val r = railOffRig()

        railOn(r, """"antk":1,"antx":100,"anty":0,"antz":-50""")
        val said = r.readGroups()
        assertTrue(ConfigGroup.ANTENNA_OFFSET in said)

        r.emitConfigReport(servoBias2 = 40)
        runCurrent()

        assertEquals(40, r.store.activeProfile?.servoBias2)
        assertEquals(AntennaOffset(true, 100, 0, -50), r.store.activeProfile?.antennaOffset)
        val groups = r.readGroups()
        assertFalse(ConfigGroup.SERVO in said, "$said")
        assertEquals(
            said + setOf(
                ConfigGroup.SERVO, ConfigGroup.FIN_LAYOUT, ConfigGroup.FLIGHT_STABILIZATION, ConfigGroup.ROLL_PROFILE,
            ),
            groups,
        )
    }

    /**
     * The connect-time readback lacks the antenna setting (a lost frame), and
     * the flight computer's own offset comes later.  The user has not set it
     * since, so it is what the rocket has: it is read, whenever it comes (the
     * rocket used to keep its own then).
     */
    @Test
    fun aFlightComputersOffset_firstReportedAfterTheConnect_isRead() = runTest {
        val r = rig { it.withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val atConnect = assertNotNull(r.session.rocketConfig.value)
        assertNull(atConnect.antennaOffset, "no antenna at connect")
        assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset)

        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"fc""""))
        runCurrent()
        r.emitConfigReport(servoBias2 = 40)
        runCurrent()

        assertEquals(40, r.store.activeProfile?.servoBias2)
        assertEquals(AntennaOffset(true, 10, 20, 30), r.store.activeProfile?.antennaOffset)
        assertTrue(ConfigGroup.ANTENNA_OFFSET in r.readGroups())
    }

    @Test
    fun anAntennaOffsetEdit_doesNotInventTheSettingOnOlderFirmware() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertNotNull(r.session.rocketConfig.value)

        val id = assertNotNull(r.store.activeId.value)
        r.store.edit(id) { it.withAntennaOffset(AntennaOffset(true, 10, 20, 30)) }
        runCurrent()

        assertTrue(81 in r.sentCommandIds(), "an out computer without cmd 81 ignores it")
        assertNull(r.session.rocketConfig.value?.antennaOffset)
    }

    /**
     * A board in no rocket waits: nothing is read, nothing is sent, no rocket
     * is made, until the user puts it in one — then the connect goes on.
     */
    @Test
    fun aBoardInNoRocket_waits_thenGoesOnWhenPutInOne() = runTest {
        val r = rig(makeRocket = false)
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(ActiveRocketSyncer.SyncState.NeedsRocket(), r.syncer.syncState.value)
        assertNull(r.syncer.matchedRocketId.value)
        assertTrue(r.store.profiles.value.isEmpty(), "no rocket is made for it")
        assertNull(r.store.activeProfile)
        val sent = r.sentCommandIds().toSet()
        for (cmd in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 88, 34, 55, 62)) {
            assertTrue(cmd !in sent, "cmd $cmd sent to a board in no rocket")
        }
        // The one 61 and 63 are the session's connect-time calibration read
        // (#1629); the syncer's own reads wait with everything else.
        assertEquals(1, r.sentCommandIds().count { it == 61 })
        assertEquals(1, r.sentCommandIds().count { it == 63 })
        r.syncer.sendAllSettings()
        runCurrent()
        assertTrue(r.sentCommandIds().none { it == 13 || it == 12 }, "nothing of anybody's is sent")

        // The setup sheet's choice: a new rocket.
        val rocket = r.store.addRocket("Atlas")
        r.store.moveBoard("boardA", rocket.id)
        runCurrent()

        assertEquals(rocket.id, r.store.activeId.value)
        assertEquals(rocket.id, r.syncer.matchedRocketId.value)
        assertEquals(0.08f, r.store.activeProfile?.pidKp, "read from the board")
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.syncer.syncState.value)
        assertTrue(r.sentCommandIds().none { it == 13 }, "a new rocket is read into, not sent")
        assertEquals(2, r.sentCommandIds().count { it == 61 }, "and its own calibration read goes out")
    }

    @Test
    fun baseStation_neverPushed() = runTest {
        val r = rig(
            identityJson = """{"type":"config_identity","uid":"bs1","un":"BS","nid":5,"dt":"B"}""",
        )
        advanceTimeBy(1100)   // identity lands FIRST so the role is known
        runCurrent()
        val before = r.fw.commandFrames.size
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(2000)
        runCurrent()
        assertIs<ActiveRocketSyncer.SyncState.Idle>(r.syncer.syncState.value)
        assertEquals(before, r.fw.commandFrames.size, "no settings writes to a BS")
    }

    /**
     * A calibration is the board's it was made on.  One of another board that
     * flew in this rocket is never pushed: this board is asked for its own.
     */
    @Test
    fun calOnAnotherBoard_isNotPushed() = runTest {
        val r = rig()
        val rocketId = assertNotNull(r.store.activeId.value)
        r.store.moveBoard("OTHERBOARD", rocketId)
        r.store.saveMagCal("OTHERBOARD", MagCalData(1, 2, 3, 48f, 3f, "OTHERBOARD", 0))
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertTrue(55 !in r.sentCommandIds())
        // The session's connect-time calibration read (#1629), and the
        // syncer's own.
        assertEquals(2, r.sentCommandIds().count { it == 61 })
        r.fw.emitFileOpsFrame(r.fw.magCalStatusFrame(subType = 0))
        runCurrent()
        assertTrue(55 !in r.sentCommandIds(), "nor when this board has none")
        assertNull(r.store.calibrationsOf("boardA").mag)
        assertEquals(CalibrationSync.Advisory.MISSING, r.syncer.magCalAdvisory.value)
    }

    /**
     * What the board has is the phone's copy from then on, tagged with the
     * board's id, and nobody is asked (#2157 `T09-S3`).
     */
    @Test
    fun aCalTheBoardHas_isKeptWithTheBoardId() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertTrue(61 in r.sentCommandIds(), "mag-cal READ sent")

        val nowMs = r.session.nowMs()
        r.fw.emitFileOpsFrame(r.fw.magCalStatusFrame(subType = 3))
        runCurrent()
        val cal = assertNotNull(r.store.calibrationsOf("boardA").mag)
        assertEquals("boardA", cal.calibratedOnUnitID)
        assertEquals(nowMs, cal.calibratedAtMs)
        assertEquals(CalibrationSync.Advisory.NONE, r.syncer.magCalAdvisory.value)
    }

    /**
     * Item 45: an import BEFORE the identity readback lands must store
     * nothing.  A cal of the board "" would never be sent: no real board id
     * is empty.  iOS refuses the same way (MagCalView.swift:110).
     *
     * Reachable from the Mag Cal screen, which imports on APPLIED as soon as
     * the user accepts a calibration it ran — it does not wait for the sync
     * gate, so the #836-item-4 fix above does not cover this path.  Refusing
     * only postpones: the same import once the id is in must still store.
     */
    @Test
    fun importBeforeTheUnitIdLands_storesNothing() = runTest {
        val r = rig(identityJson = null)
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertEquals("", r.session.identity.value.unitId, "identity has not landed")

        r.fw.emitFileOpsFrame(r.fw.magCalStatusFrame(subType = 3))
        runCurrent()
        r.syncer.saveMagCalFromBoard(nowMs = 7)
        runCurrent()
        assertEquals(setOf("boardA"), r.store.boards.value.keys)
        assertNull(r.store.calibrationsOf("boardA").mag, "no cal may be stored without a board id")

        // The late identity readback: the very same import now has to work.
        r.fw.emitTelemetryJson(
            """{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R"}""",
        )
        runCurrent()
        r.syncer.saveMagCalFromBoard(nowMs = 9)
        runCurrent()
        assertEquals("boardA", r.store.calibrationsOf("boardA").mag?.calibratedOnUnitID)
    }

    /** #1059: the SENSOR cal as the mag cal. */
    @Test
    fun aSensorCalTheBoardHas_isKeptWithTheBoardId() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val nowMs = r.session.nowMs()
        r.fw.emitFileOpsFrame(
            r.fw.sensorCalStatusFrame(gyroX = 11, gyroY = -22, gyroZ = 33, hgZ = 9.75f),
        )
        runCurrent()
        val cal = assertNotNull(r.store.calibrationsOf("boardA").sensor)
        assertEquals(11, cal.gyroX)
        assertEquals(-22, cal.gyroY)
        assertEquals(9.75f, cal.hgZ)
        assertEquals("boardA", cal.calibratedOnUnitID)
        assertEquals(nowMs, cal.calibratedAtMs)
        assertEquals(CalibrationSync.Advisory.NONE, r.syncer.sensorCalAdvisory.value)
    }

    /**
     * #1629: a confirmed high-g save on the six-face screen hands its bias to
     * the sensor cal saved for the board it saved to — else the phone's copy
     * would have the older bias — and to nothing else.
     */
    @Test
    fun aHighGSave_givesThisBoardsSensorCalTheNewBias_andNoOtherBoards() = runTest {
        val cal = SensorCalData(
            gyroX = 3, gyroY = -2, gyroZ = 1, hgX = -0.65f, hgY = -0.57f, hgZ = 0.91f,
            calibratedOnUnitID = "boardA", calibratedAtMs = 5,
        )
        val r = rig()
        r.store.saveSensorCal("boardA", cal)
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        r.syncer.adoptHighGBias("boardA", listOf(-0.6512f, 1.48f, -0.3127f))
        runCurrent()
        val got = assertNotNull(r.store.calibrationsOf("boardA").sensor)
        assertEquals(listOf(-0.6512f, 1.48f, -0.3127f), listOf(got.hgX, got.hgY, got.hgZ))
        assertEquals(cal.copy(hgX = got.hgX, hgY = got.hgY, hgZ = got.hgZ), got, "the gyro and the tag stay")

        // Another board's save leaves this board's cal alone.
        r.syncer.adoptHighGBias("boardB", listOf(0f, 0f, 0f))
        runCurrent()
        assertEquals(got, r.store.calibrationsOf("boardA").sensor)
        assertNull(r.store.calibrationsOf("boardB").sensor)
    }

    /** A cal of the board "" would never be sent: no real board id is empty. */
    @Test
    fun aSensorCalBeforeTheBoardIdLands_isNotKept_andIsAskedForAfterIt() = runTest {
        val r = rig(identityJson = null)
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(gyroX = 5))
        runCurrent()
        assertNull(r.store.calibrationsOf("boardA").sensor, "valid but no board id yet")
        assertEquals(setOf("boardA"), r.store.boards.value.keys)
        assertEquals(0, r.sentCommandIds().count { it == BleCommandId.SENSOR_CAL_READ_OC })
        r.fw.emitTelemetryJson(
            """{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R"}""",
        )
        runCurrent()
        assertEquals(
            2, r.sentCommandIds().count { it == BleCommandId.SENSOR_CAL_READ_OC }, "the session's (#1629), and the syncer's",
        )
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(gyroX = 5))
        runCurrent()
        assertEquals("boardA", r.store.calibrationsOf("boardA").sensor?.calibratedOnUnitID)
    }

    /**
     * #1059 second half: the on-pad RUN.  cmd 21 goes out, the FC's ~10 s
     * window ends in a SENSOR_CAL_STATUS frame, and that frame lands in the
     * board's record — iOS's pendingCalSnapshot flow, keyed on the frame
     * instead of a blind 12 s timer.
     */
    @Test
    fun onPadSensorCal_sendsCmd21AndSnapshotsTheAnswer() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val before = r.fw.commandFrames.size
        val run = async { r.syncer.runOnPadSensorCal { currentTime } }
        runCurrent()
        assertEquals(before + 1, r.fw.commandFrames.size, "exactly one frame on the way in")
        assertEquals(BleCommandId.SENSOR_CAL_RUN, r.fw.commandFrames.last()[0].toInt())
        assertNull(r.store.calibrationsOf("boardA").sensor, "nothing saved before the answer")

        advanceTimeBy(10_000)
        r.fw.emitFileOpsFrame(
            r.fw.sensorCalStatusFrame(gyroX = 11, gyroY = -22, gyroZ = 33, hgZ = 9.75f),
        )
        runCurrent()
        val result = assertIs<ActiveRocketSyncer.SensorCalRun.Answered>(run.await())
        assertTrue(result.ranWindow, "10 s is a window")
        assertTrue(result.saved)
        assertEquals(10_000, result.elapsedMs)
        val cal = assertNotNull(r.store.calibrationsOf("boardA").sensor)
        assertEquals(11, cal.gyroX)
        assertEquals(-22, cal.gyroY)
        assertEquals(9.75f, cal.hgZ)
        assertEquals("boardA", cal.calibratedOnUnitID)
        assertEquals(CalibrationSync.Advisory.NONE, r.syncer.sensorCalAdvisory.value)
    }

    @Test
    fun onPadSensorCal_aRefusalComesBackAtOnceAndIsNotARun() = runTest {
        // The FC re-publishes the calibration it already holds, unchanged,
        // the moment it refuses (launch detected / INFLIGHT / LANDED / window
        // already open).  The frame has no failure field, so the elapsed time
        // is the only tell — and a StateFlow would have swallowed the equal
        // value entirely, which is why the session carries every frame.
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        // The rocket's stored cal as read at connect (cmd 63's answer).
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(gyroX = 5))
        runCurrent()
        assertEquals(5, r.store.calibrationsOf("boardA").sensor?.gyroX)

        val run = async { r.syncer.runOnPadSensorCal { currentTime } }
        runCurrent()
        advanceTimeBy(300)
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(gyroX = 5))   // byte-identical re-publish
        runCurrent()
        val result = assertIs<ActiveRocketSyncer.SensorCalRun.Answered>(run.await())
        assertFalse(result.ranWindow, "300 ms cannot have measured anything")
        assertEquals(300, result.elapsedMs)
        // What the rocket holds is still the calibration it is flying on, so
        // keeping it is right.
        assertTrue(result.saved)
        assertEquals(5, r.store.calibrationsOf("boardA").sensor?.gyroX)
        assertEquals(CalibrationSync.Advisory.NONE, r.syncer.sensorCalAdvisory.value)
    }

    @Test
    fun onPadSensorCal_noAnswerTimesOutAndSavesNothing() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val run = async { r.syncer.runOnPadSensorCal { currentTime } }
        runCurrent()
        advanceTimeBy(ActiveRocketSyncer.SENSOR_CAL_RUN_TIMEOUT_MS + 1)
        runCurrent()
        assertIs<ActiveRocketSyncer.SensorCalRun.NoAnswer>(run.await())
        assertNull(r.store.calibrationsOf("boardA").sensor)
    }

    @Test
    fun onPadSensorCal_anAnswerBeforeTheBoardIdIsKeptOnTheRocketButNotSaved() = runTest {
        // Same guard as the import: a cal of the board "" would never be
        // pushed.  The run reports it so the screen can say why.
        val r = rig(identityJson = null)
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val run = async { r.syncer.runOnPadSensorCal { currentTime } }
        runCurrent()
        advanceTimeBy(10_000)
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(gyroX = 7))
        runCurrent()
        val result = assertIs<ActiveRocketSyncer.SensorCalRun.Answered>(run.await())
        assertTrue(result.ranWindow)
        assertFalse(result.saved)
        assertNull(r.store.calibrationsOf("boardA").sensor)
    }

    // ── #1600 phase 5: the pad calibration (cmd 75; 21 for older firmware) ──

    private val iono = Klobuchar(listOf(21, 0, -2, 0, 60, -1, -4, 3), 17082)

    /**
     * A rocket that has sent a 0xD0 frame since it connected has the new
     * firmware: 75 goes out with the ionosphere and nothing else does, and the
     * 0xCB that closes the window is snapshotted exactly as for command 21.
     */
    @Test
    fun padCal_aRocketSending0xD0GetsCmd75Only() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        r.fw.emitFileOpsFrame(r.fw.padCalStatusFrame())   // the once-a-second frame, idle
        runCurrent()
        val before = r.fw.commandFrames.size
        val run = async { r.syncer.runPadCalibration(iono) { currentTime } }
        runCurrent()
        assertEquals(before + 1, r.fw.commandFrames.size, "exactly one frame on the way in")
        assertContentEquals(Commands.padCalibration(iono), r.fw.commandFrames.last())

        advanceTimeBy(10_000)
        r.fw.emitFileOpsFrame(
            r.fw.sensorCalStatusFrame(gyroX = 11, gyroY = -22, gyroZ = 33, hgZ = 9.75f),
        )
        runCurrent()
        val result = run.await()
        assertFalse(result.legacy)
        val answered = assertIs<ActiveRocketSyncer.SensorCalRun.Answered>(result.sensorCal)
        assertEquals(10_000, answered.elapsedMs)
        assertTrue(answered.ranWindow)
        assertTrue(answered.saved)
        val cal = assertNotNull(r.store.calibrationsOf("boardA").sensor)
        assertEquals(11, cal.gyroX)
        assertEquals("boardA", cal.calibratedOnUnitID)
        assertEquals(listOf(75), r.sentCommandIds().drop(before), "no command 21 behind it")
    }

    /**
     * The compatibility fallback: a rocket that has sent no 0xD0 since it
     * connected and sends none within 3 s of 75 predates it, so command 21
     * goes out and the legacy flow runs unchanged — timed from the 21.
     */
    @Test
    fun padCal_no0xD0Within3sFallsBackToCmd21() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val before = r.fw.commandFrames.size
        val run = async { r.syncer.runPadCalibration(iono) { currentTime } }
        runCurrent()
        assertEquals(listOf(75), r.sentCommandIds().drop(before))

        advanceTimeBy(ActiveRocketSyncer.PAD_CAL_PROBE_MS - 1)
        runCurrent()
        assertEquals(listOf(75), r.sentCommandIds().drop(before), "not before the 3 s are up")
        advanceTimeBy(1)
        runCurrent()
        assertEquals(listOf(75, 21), r.sentCommandIds().drop(before))

        advanceTimeBy(10_000)
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(gyroX = 7))
        runCurrent()
        val result = run.await()
        assertTrue(result.legacy)
        val answered = assertIs<ActiveRocketSyncer.SensorCalRun.Answered>(result.sensorCal)
        assertEquals(10_000, answered.elapsedMs, "timed from the 21, as the legacy flow times it")
        assertTrue(answered.ranWindow)
        assertTrue(answered.saved)
        assertEquals(7, r.store.calibrationsOf("boardA").sensor?.gyroX)
    }

    /** A rocket whose first 0xD0 answers the 75 itself is new firmware too. */
    @Test
    fun padCal_a0xD0InsideTheProbeKeepsCmd75() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val before = r.fw.commandFrames.size
        val run = async { r.syncer.runPadCalibration(null) { currentTime } }
        runCurrent()
        assertContentEquals(Commands.padCalibration(null), r.fw.commandFrames.last())

        advanceTimeBy(400)
        r.fw.emitFileOpsFrame(r.fw.padCalStatusFrame(calState = 1, calProgress = 4))
        runCurrent()
        advanceTimeBy(ActiveRocketSyncer.PAD_CAL_PROBE_MS)
        runCurrent()
        assertEquals(listOf(75), r.sentCommandIds().drop(before), "the 0xD0 settled it: no 21")

        advanceTimeBy(10_000 - 400 - ActiveRocketSyncer.PAD_CAL_PROBE_MS)
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(gyroX = 3))
        runCurrent()
        val result = run.await()
        assertFalse(result.legacy)
        assertEquals(10_000, assertIs<ActiveRocketSyncer.SensorCalRun.Answered>(result.sensorCal).elapsedMs)
    }

    /**
     * A refusal is answered at once: the stored calibration re-published as
     * 0xCB, then a 0xD0 saying REFUSED.  Both land inside the probe, before
     * anything could have opened a window.
     */
    @Test
    fun padCal_aRefusalIsAnsweredAtOnceAndIsNotAWindow() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val before = r.fw.commandFrames.size
        val run = async { r.syncer.runPadCalibration(iono) { currentTime } }
        runCurrent()
        advanceTimeBy(300)
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(gyroX = 5))
        r.fw.emitFileOpsFrame(r.fw.padCalStatusFrame(calState = 4))
        runCurrent()
        val result = run.await()
        assertFalse(result.legacy)
        val answered = assertIs<ActiveRocketSyncer.SensorCalRun.Answered>(result.sensorCal)
        assertEquals(300, answered.elapsedMs)
        assertFalse(answered.ranWindow)
        advanceTimeBy(ActiveRocketSyncer.PAD_CAL_PROBE_MS)
        runCurrent()
        assertEquals(listOf(75), r.sentCommandIds().drop(before))
    }

    @Test
    fun padCal_noAnswerFromNewFirmwareTimesOutWithoutA21() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        r.fw.emitFileOpsFrame(r.fw.padCalStatusFrame())
        runCurrent()
        val before = r.fw.commandFrames.size
        val run = async { r.syncer.runPadCalibration(iono) { currentTime } }
        runCurrent()
        advanceTimeBy(ActiveRocketSyncer.SENSOR_CAL_RUN_TIMEOUT_MS + 1)
        runCurrent()
        val result = run.await()
        assertFalse(result.legacy)
        assertIs<ActiveRocketSyncer.SensorCalRun.NoAnswer>(result.sensorCal)
        assertNull(r.store.calibrationsOf("boardA").sensor)
        assertEquals(listOf(75), r.sentCommandIds().drop(before))
    }

    @Test
    fun padCal_withoutASessionSendsNothing() = runTest {
        val r = rig()
        val before = r.fw.commandFrames.size
        val result = r.syncer.runPadCalibration(iono) { currentTime }
        assertIs<ActiveRocketSyncer.SensorCalRun.NotConnected>(result.sensorCal)
        assertFalse(result.legacy)
        runCurrent()
        assertEquals(before, r.fw.commandFrames.size)
    }

    /**
     * Moving the connected board to a rocket that has all its settings sends
     * them (the board still holds the ones of the rocket it just left).  #915
     * kept "a profile switch pushes" as the one explicit act; the move is
     * that act now.  It sends what that rocket owns, not every setting.
     */
    @Test
    fun aMoveWhileAttached_sendsTheSettingsOfTheRocketItMovesTo() = runTest {
        val r = rig()
        val first = assertNotNull(r.store.activeId.value)
        val earlier = r.store.addRocket("Earlier")
        r.store.edit(earlier.id, own = ConfigGroup.entries.toSet()) { it.copy(pidKp = 0.5f) }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val afterFirst = r.fw.commandFrames.size
        val left = assertNotNull(r.store.settingsOf(first))

        r.store.moveBoard("boardA", earlier.id)
        runCurrent()

        assertEquals(earlier.id, r.store.activeId.value)
        assertEquals(earlier.id, r.syncer.matchedRocketId.value)
        val sent = r.sentCommandIds().drop(afterFirst).toSet()
        for (cmd in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 88, 34)) {
            assertTrue(cmd in sent, "cmd $cmd missing from the move's send (sent: $sent)")
        }
        assertEquals(0.5f, r.store.activeProfile?.pidKp, "that rocket's settings stand")
        takesAll(r)
        assertEquals(ConfigGroup.entries.toSet(), r.syncer.exchange.value.sent)
        assertTrue(r.syncer.exchange.value.read.isEmpty())
        assertTrue(r.store.owedTo("boardA").isEmpty(), "nothing owed once the board has them")
        assertEquals(left, r.store.settingsOf(first), "the rocket it left keeps its own")
    }

    // ── What a readback says of the settings (pure) ──────────────────────

    /** Settings with a readback taken over them, and the groups that changed. */
    private class Read(val profile: RocketProfile, val changed: List<ConfigGroup>)

    /**
     * All that [cfg] reports, taken over [p]: what a rocket that owns nothing
     * is read as.  Of a group a rocket owns only what the board vouches for is
     * taken (ConfigGroupReportTest).
     */
    private fun read(p: RocketProfile, cfg: RocketConfig): Read {
        val link = SettingsLink(report = cfg, mainReported = true, pyroReportedAt = 0)
        val differing = ConfigGroup.entries.filter { g ->
            link.reported(g, over = p)?.let { !ConfigGroups.sameOnWire(it, p, g) } ?: false
        }
        return Read(
            differing.fold(p) { to, g -> ConfigGroups.copy(g, from = link.reported(g, over = p)!!, to = to) }, differing,
        )
    }

    /**
     * A readback whose values all match RocketProfile's factory defaults, so
     * a test only has to state the field it cares about.
     */
    private fun matchingConfig(): RocketConfig {
        val p = RocketProfile.makeDefault("x", nowMs = 0)
        return RocketConfig(
            servoBias1 = p.servoBias1, servoHz = p.servoHz,
            servoMinUs = p.servoMinUs, servoMaxUs = p.servoMaxUs,
            pidKp = p.pidKp, pidKi = p.pidKi, pidKd = p.pidKd,
            pidMinCmd = p.pidMinCmd, pidMaxCmd = p.pidMaxCmd,
            servoEnabled = p.servoControlEnabled,
            servoEnabledFromFlightComputer = true,   // #1708: current firmware, rail up
            gainScheduleFromFlightComputer = true,
            gainScheduleEnabled = p.gainScheduleEnabled,
            useAngleControl = p.useAngleControl, rollDelayMs = p.rollDelayMs,
            rateCapDps = p.rateCapDps, kpAngle = p.kpAngle,
            integralSepThreshold = p.integralSepThreshold,
            rollGainsReported = true,
            flightStabilizationEnabled = p.flightStabilizationEnabled, cameraType = p.cameraType,
            // #1472: current firmware with the rail up — the FC's own type.
            cameraSource = CameraTypeSource.FLIGHT_COMPUTER,
            imuOrientSetting = p.imuOrientSetting, imuRateHz = p.imuRateHz,
            pyroSource = PyroConfigSource.FLIGHT_COMPUTER, pyroStoredOnFlightComputer = true,
            pyro1Enabled = p.pyro1Enabled, pyro1TriggerMode = p.pyro1TriggerMode,
            pyro1TriggerValue = p.pyro1TriggerValue,
            pyro2Enabled = p.pyro2Enabled, pyro2TriggerMode = p.pyro2TriggerMode,
            pyro2TriggerValue = p.pyro2TriggerValue,
            pyro3Enabled = p.pyro3Enabled, pyro3TriggerMode = p.pyro3TriggerMode,
            pyro3TriggerValue = p.pyro3TriggerValue,
            pyro4Enabled = p.pyro4Enabled, pyro4TriggerMode = p.pyro4TriggerMode,
            pyro4TriggerValue = p.pyro4TriggerValue,
        )
    }

    @Test
    fun agreement_reportsNothingChanged() {
        val p = RocketProfile.makeDefault("Rolly Polly", 0)
        assertEquals(emptyList(), read(p, matchingConfig()).changed)
    }

    @Test
    fun aReportedValue_overwritesTheRockets() {
        val p = RocketProfile.makeDefault("Rolly Polly", 0).copy(pidKp = 0.30f)
        val r = read(p, matchingConfig().copy(pidKp = 0.12f))
        assertEquals(listOf(ConfigGroup.PID), r.changed)
        assertEquals(0.12f, r.profile.pidKp)
    }

    /**
     * The whole point of #915: the rocket the phone connected to must come
     * away flying what it already had, and its settings must say so.
     */
    @Test
    fun anotherAirframesOrientation_doesNotSurvive() {
        val p = RocketProfile.makeDefault("Wrong airframe", 0).copy(imuOrientSetting = 7)
        val r = read(p, matchingConfig().copy(imuOrientSetting = 0xFF))
        assertEquals(listOf(ConfigGroup.IMU_ORIENT), r.changed)
        assertEquals(0xFF, r.profile.imuOrientSetting)
    }

    /** Wire rounding must not manufacture a diff on every single connect. */
    @Test
    fun wireRounding_isNotADifference() {
        val p = RocketProfile.makeDefault("x", 0)
            .copy(pidKp = 0.120004f, kpAngle = 2.001f, pyro2TriggerValue = 100.04f)
        assertEquals(emptyList(), read(p, matchingConfig()).changed)
    }

    /**
     * #253 sentinels mean "the firmware is on its own default", and
     * RocketConfig then holds the APP's defaults — reading those would
     * overwrite deliberately-tuned settings with a number nobody chose.
     */
    @Test
    fun unreportedRollGains_areLeftAlone() {
        val p = RocketProfile.makeDefault("x", 0).copy(rateCapDps = 120f, kpAngle = 5f)
        val r = read(p, matchingConfig().copy(rollGainsReported = false))
        assertEquals(emptyList(), r.changed)
        assertEquals(120f, r.profile.rateCapDps)
        assertEquals(5f, r.profile.kpAngle)
    }

    @Test
    fun theRocketsGnssLogSetting_isRead() {
        val p = RocketProfile.makeDefault("x", 0)
        val r = read(
            p, matchingConfig().copy(gnssLogSetting = RocketProfile.GNSS_LOG_REDUCED),
        )
        assertEquals(listOf(ConfigGroup.GNSS_LOG), r.changed)
        assertEquals(RocketProfile.GNSS_LOG_REDUCED, r.profile.gnssLogSetting)
        // Firmware without the setting leaves the rocket's value alone.
        val kept = read(r.profile, matchingConfig().copy(gnssLogSetting = null))
        assertEquals(emptyList(), kept.changed)
        assertEquals(RocketProfile.GNSS_LOG_REDUCED, kept.profile.gnssLogSetting)
    }

    /** A readback carrying [offset] as the flight computer's own report. */
    private fun fcAntenna(offset: AntennaOffset?) =
        matchingConfig().copy(antennaOffset = offset, antennaOffsetFromFlightComputer = offset != null)

    @Test
    fun theRocketsAntennaOffset_isRead() {
        val p = RocketProfile.makeDefault("x", 0)
        val r = read(p, fcAntenna(AntennaOffset(true, 312, -25, 4)))
        assertEquals(listOf(ConfigGroup.ANTENNA_OFFSET), r.changed)
        assertEquals(AntennaOffset(true, 312, -25, 4), r.profile.antennaOffset)
        // The same value again is not a change.
        val same = read(r.profile, fcAntenna(AntennaOffset(true, 312, -25, 4)))
        assertEquals(emptyList(), same.changed)
        // Firmware without the setting leaves the rocket's value alone.
        val kept = read(r.profile, fcAntenna(null))
        assertEquals(emptyList(), kept.changed)
        assertEquals(AntennaOffset(true, 312, -25, 4), kept.profile.antennaOffset)
        // The board's Unknown is read too, and stores zeros.
        val unknown = read(r.profile, fcAntenna(AntennaOffset.UNKNOWN))
        assertEquals(listOf(ConfigGroup.ANTENNA_OFFSET), unknown.changed)
        assertFalse(unknown.profile.antennaOffsetKnown)
        assertEquals(0, unknown.profile.antennaXMm)
    }

    /**
     * Only the flight computer's own report ("antsrc":"fc"). The out
     * computer's copy of the last cmd 81 it relayed — the rail off, or a
     * flight computer too old to report it — is not read, whatever it holds.
     */
    @Test
    fun theOutComputersAntennaOffset_isNotRead() {
        val p = RocketProfile.makeDefault("x", 0).withAntennaOffset(AntennaOffset(true, 312, -25, 4))
        for (copy in listOf(AntennaOffset.UNKNOWN, AntennaOffset(true, 10, 20, 30))) {
            val r = read(
                p, matchingConfig().copy(antennaOffset = copy, antennaOffsetFromFlightComputer = false),
            )
            assertEquals(emptyList(), r.changed, "$copy")
            assertEquals(AntennaOffset(true, 312, -25, 4), r.profile.antennaOffset, "$copy")
        }
    }

    /** Firmware too old to report a field leaves the rocket's value alone. */
    @Test
    fun fieldsThisFirmwareNeverReports_areKept() {
        val p = RocketProfile.makeDefault("x", 0).copy(imuOrientSetting = 7, imuRateHz = 1920)
        val r = read(
            p, matchingConfig().copy(imuOrientSetting = null, imuRateHz = null),
        )
        assertEquals(emptyList(), r.changed)
        assertEquals(7, r.profile.imuOrientSetting)
        assertEquals(1920, r.profile.imuRateHz)
    }

    /** A readback may not silently reset what it does not show. */
    @Test
    fun unreportedGroups_areKept() {
        val p = RocketProfile.makeDefault("x", 0).copy(
            servoBias2 = 40, finTravelDeg = 90f, finRingMode = 1,
            pnNavGain = 9f,
            rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 90f)),
        )
        val r = read(p, matchingConfig())
        assertEquals(40, r.profile.servoBias2)
        assertEquals(90f, r.profile.finTravelDeg)
        assertEquals(1, r.profile.finRingMode)
        assertEquals(9f, r.profile.pnNavGain)
        assertEquals(1, r.profile.rollWaypoints.size)
    }

    /** The channels are one group, sent in one command. */
    @Test
    fun everyPyroChannel_isRead_asOneGroup() {
        val p = RocketProfile.makeDefault("x", 0)
        val cfg = matchingConfig().copy(
            pyro1Enabled = !p.pyro1Enabled,
            pyro3TriggerValue = p.pyro3TriggerValue + 50f,
        )
        val r = read(p, cfg)
        assertEquals(listOf(ConfigGroup.PYRO), r.changed)
        assertEquals(!p.pyro1Enabled, r.profile.pyro1Enabled)
        assertEquals(p.pyro3TriggerValue + 50f, r.profile.pyro3TriggerValue)
    }

    /** "p<n>t" reported: read; not reported: left alone. */
    @Test
    fun pyroTilt_isReadWhenReported_andLeftAloneWhenNot() {
        val p = RocketProfile.makeDefault("x", 0).copy(pyro3MaxTiltDeg = 33)
        val kept = read(p, matchingConfig())
        assertEquals(emptyList(), kept.changed)
        assertEquals(33, kept.profile.pyro3MaxTiltDeg)

        val staging = p.copy(pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f)
        val cfg = matchingConfig().copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
        )
        val taken = read(staging, cfg)
        assertEquals(listOf(ConfigGroup.PYRO), taken.changed)
        assertEquals(25, taken.profile.pyro3MaxTiltDeg)
        // Agreeing: no change.
        assertEquals(emptyList(), read(taken.profile, cfg).changed)
    }

    /**
     * "p<n>te", "p<n>h", "p<n>c" (config_pyro_lim): read for a channel the
     * board has in an ascent mode that reports them; the rocket keeps its own
     * when they are absent or the channel is a recovery one.
     */
    @Test
    fun pyroLimits_areReadForAnAscentChannelThatReportsThem() {
        val p = RocketProfile.makeDefault("x", 0).copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f,
            pyro3MaxTiltEverDeg = 50, pyro3MinHeightM = 20f, pyro3MinClimbMps = 25f,
            pyro1MaxTiltEverDeg = 33, pyro1MinHeightM = 40f,
        )
        val staging = matchingConfig().copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 20,
        )
        // Not reported (older firmware, or no config_pyro_lim yet): kept.
        val kept = read(p, staging)
        assertEquals(emptyList(), kept.changed)
        assertEquals(50, kept.profile.pyro3MaxTiltEverDeg)
        assertEquals(20f, kept.profile.pyro3MinHeightM)
        assertEquals(25f, kept.profile.pyro3MinClimbMps)

        // Reported for the ascent channel: taken.
        val limits = staging.copy(pyroLimitsSource = PyroConfigSource.FLIGHT_COMPUTER)
        val reported = limits.copy(
            pyro3MaxTiltEverDeg = 70, pyro3MinHeightM = 152.4f, pyro3MinClimbMps = 45.7f,
            // Channel 1 is a recovery channel: whatever is held for it is not read.
            pyro1MaxTiltEverDeg = 80, pyro1MinHeightM = 99f,
        )
        val taken = read(p, reported)
        assertEquals(listOf(ConfigGroup.PYRO), taken.changed)
        assertEquals(70, taken.profile.pyro3MaxTiltEverDeg)
        assertEquals(152.4f, taken.profile.pyro3MinHeightM)
        assertEquals(45.7f, taken.profile.pyro3MinClimbMps)
        assertEquals(33, taken.profile.pyro1MaxTiltEverDeg)
        assertEquals(40f, taken.profile.pyro1MinHeightM)
        // Agreeing: no change.
        assertEquals(emptyList(), read(taken.profile, reported).changed)
        // Each alone is a change.
        assertEquals(listOf(ConfigGroup.PYRO), read(p, limits.copy(pyro3MaxTiltEverDeg = 70)).changed)
        assertEquals(listOf(ConfigGroup.PYRO), read(p, limits.copy(pyro3MinHeightM = 30f)).changed)
        assertEquals(listOf(ConfigGroup.PYRO), read(p, limits.copy(pyro3MinClimbMps = 30f)).changed)
    }

    /**
     * The floors cross the wire at 1 decimal: one that agrees there keeps the
     * rocket's own value (15 m entered as 49 ft is 14.935 m, read back 14.9).
     */
    @Test
    fun pyroFloors_areComparedAtOneDecimal() {
        val p = RocketProfile.makeDefault("x", 0).copy(
            pyro4Enabled = true, pyro4TriggerMode = 2, pyro4TriggerValue = 0.75f,
            pyro4MinHeightM = 14.935f, pyro4MinClimbMps = 15.04f,
        )
        val cfg = matchingConfig().copy(
            pyro4Enabled = true, pyro4TriggerMode = 2, pyro4TriggerValue = 0.75f, pyro4MaxTiltDeg = 20,
            pyro4MaxTiltEverDeg = 60, pyro4MinHeightM = 14.9f, pyro4MinClimbMps = 15.0f,
            pyroLimitsSource = PyroConfigSource.FLIGHT_COMPUTER,
        )
        val same = read(p, cfg)
        assertEquals(emptyList(), same.changed)
        assertEquals(14.935f, same.profile.pyro4MinHeightM)
        assertEquals(15.04f, same.profile.pyro4MinClimbMps)
        val moved = read(p, cfg.copy(pyro4MinHeightM = 15.1f))
        assertEquals(listOf(ConfigGroup.PYRO), moved.changed)
        assertEquals(15.1f, moved.profile.pyro4MinHeightM)
    }

    /**
     * Delay until ("p<n>ut", "p<n>um", config_pyro_lim) by the same rule:
     * read for a channel the board has in an ascent mode that reports it;
     * "p<n>ut" 0 turns it off and keeps the rocket's values; the max delay
     * is compared at its 2 decimals.
     */
    @Test
    fun pyroDelayUntil_isReadForAnAscentChannelThatReportsIt() {
        val p = RocketProfile.makeDefault("x", 0).copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f,
            pyro3UntilTiltOn = false, pyro3UntilTiltDeg = 8, pyro3UntilMaxDelayS = 20f,
            pyro1UntilTiltOn = true, pyro1UntilTiltDeg = 5, pyro1UntilMaxDelayS = 7f,
        )
        val staging = matchingConfig().copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 20,
        )
        // Not reported (older firmware, or no config_pyro_lim yet): kept.
        val kept = read(p, staging)
        assertEquals(emptyList(), kept.changed)
        assertEquals(false, kept.profile.pyro3UntilTiltOn)
        assertEquals(8, kept.profile.pyro3UntilTiltDeg)
        assertEquals(20f, kept.profile.pyro3UntilMaxDelayS)

        // Reported on: taken.
        val on = staging.copy(
            pyro3UntilTiltDeg = 12, pyro3UntilMaxDelayS = 15f,
            pyroLimitsSource = PyroConfigSource.FLIGHT_COMPUTER,
            // Channel 1 is a recovery channel: whatever is held for it is not read.
            pyro1UntilTiltDeg = 0, pyro1UntilMaxDelayS = 0f,
        )
        val taken = read(p, on)
        assertEquals(listOf(ConfigGroup.PYRO), taken.changed)
        assertEquals(true, taken.profile.pyro3UntilTiltOn)
        assertEquals(12, taken.profile.pyro3UntilTiltDeg)
        assertEquals(15f, taken.profile.pyro3UntilMaxDelayS)
        assertEquals(true, taken.profile.pyro1UntilTiltOn)
        assertEquals(5, taken.profile.pyro1UntilTiltDeg)
        assertEquals(7f, taken.profile.pyro1UntilMaxDelayS)
        // Agreeing: no change; the max delay at 2 decimals.
        assertEquals(emptyList(), read(taken.profile, on).changed)
        val close = taken.profile.copy(pyro3UntilMaxDelayS = 15.004f)
        assertEquals(emptyList(), read(close, on).changed)
        assertEquals(15.004f, read(close, on).profile.pyro3UntilMaxDelayS)
        val moved = read(taken.profile, on.copy(pyro3UntilMaxDelayS = 15.01f))
        assertEquals(listOf(ConfigGroup.PYRO), moved.changed)
        assertEquals(15.01f, moved.profile.pyro3UntilMaxDelayS)
        // Each alone is a change.
        assertEquals(listOf(ConfigGroup.PYRO), read(taken.profile, on.copy(pyro3UntilTiltDeg = 13)).changed)

        // Reported off: off here, the rocket's tilt and max delay kept.
        val off = on.copy(pyro3UntilTiltDeg = 0, pyro3UntilMaxDelayS = 0f)
        val turnedOff = read(taken.profile, off)
        assertEquals(listOf(ConfigGroup.PYRO), turnedOff.changed)
        assertEquals(false, turnedOff.profile.pyro3UntilTiltOn)
        assertEquals(12, turnedOff.profile.pyro3UntilTiltDeg)
        assertEquals(15f, turnedOff.profile.pyro3UntilMaxDelayS)
        // Off on both sides: nothing to take, whatever values each holds.
        assertEquals(emptyList(), read(p, off).changed)
        assertEquals(8, read(p, off).profile.pyro3UntilTiltDeg)

        // On with no max delay reported: the tilt taken, the max delay kept.
        val noMax = read(p, on.copy(pyro3UntilMaxDelayS = null))
        assertEquals(listOf(ConfigGroup.PYRO), noMax.changed)
        assertEquals(true, noMax.profile.pyro3UntilTiltOn)
        assertEquals(12, noMax.profile.pyro3UntilTiltDeg)
        assertEquals(20f, noMax.profile.pyro3UntilMaxDelayS)
    }

    /** An ascent delay crosses the wire at 2 decimals, so it is compared at 2. */
    @Test
    fun ascentDelay_isComparedAtTwoDecimals() {
        val cfg = matchingConfig().copy(
            pyro4Enabled = true, pyro4TriggerMode = 2, pyro4TriggerValue = 0.75f, pyro4MaxTiltDeg = 20,
        )
        val air = RocketProfile.makeDefault("x", 0).copy(pyro4Enabled = true, pyro4TriggerMode = 2)
        assertEquals(listOf(ConfigGroup.PYRO), read(air.copy(pyro4TriggerValue = 0.72f), cfg).changed)
        assertEquals(emptyList(), read(air.copy(pyro4TriggerValue = 0.7504f), cfg).changed)
        assertEquals(0.75f, read(air.copy(pyro4TriggerValue = 0.72f), cfg).profile.pyro4TriggerValue)
    }

    @Test
    fun aReadbackReadAgain_changesNothing() {
        val p = RocketProfile.makeDefault("x", 0).copy(cameraType = 0)
        val cfg = matchingConfig().copy(cameraType = 1)
        val first = read(p, cfg)
        assertEquals(listOf(ConfigGroup.CAMERA), first.changed)
        assertEquals(
            emptyList(), read(first.profile, cfg).changed,
        )
    }

    @Test
    fun onlyTheFlightComputersRollControlAndGainScheduleAreRead() {
        // #1708: "sensrc" / "gssrc":"oc" (or absent) is the out computer's
        // copy of the last cmd 14 / cmd 22, which the FC may not hold.
        val p = RocketProfile.makeDefault("x", 0).copy(servoControlEnabled = true, gainScheduleEnabled = true)
        val oc = matchingConfig().copy(
            servoEnabled = false, gainScheduleEnabled = false,
            servoEnabledFromFlightComputer = false, gainScheduleFromFlightComputer = false,
        )
        val kept = read(p, oc)
        assertFalse(kept.changed.contains(ConfigGroup.SERVO_ENABLE))
        assertFalse(kept.changed.contains(ConfigGroup.GAIN_SCHEDULE))
        assertTrue(kept.profile.servoControlEnabled)
        assertTrue(kept.profile.gainScheduleEnabled)

        val fc = oc.copy(servoEnabledFromFlightComputer = true, gainScheduleFromFlightComputer = true)
        val taken = read(p, fc)
        assertTrue(taken.changed.contains(ConfigGroup.SERVO_ENABLE))
        assertTrue(taken.changed.contains(ConfigGroup.GAIN_SCHEDULE))
        assertFalse(taken.profile.servoControlEnabled)
        assertFalse(taken.profile.gainScheduleEnabled)
    }

    @Test
    fun eachRollSettingFollowsItsOwnSource() {
        val p = RocketProfile.makeDefault("x", 0).copy(servoControlEnabled = true, gainScheduleEnabled = true)
        val cfg = matchingConfig().copy(
            servoEnabled = false, gainScheduleEnabled = false,
            servoEnabledFromFlightComputer = true, gainScheduleFromFlightComputer = false,
        )
        val r = read(p, cfg)
        assertTrue(r.changed.contains(ConfigGroup.SERVO_ENABLE))
        assertFalse(r.changed.contains(ConfigGroup.GAIN_SCHEDULE))
        assertFalse(r.profile.servoControlEnabled)
        assertTrue(r.profile.gainScheduleEnabled)
    }

    // -- #915 firmware config report (pure) --------------------------------

    private fun servoExtras() = com.tinkerbug.tinkerrocket.protocol.RocketServoExtras(
        bias2 = 0, bias3 = 0, bias4 = 0,
        finMinDeg = -60f, finMaxDeg = 60f,
        finAzimuths = listOf(0f, 90f, 180f, 270f),
        finReverseMask = 0, finRollReverseMask = 0,
    )

    private fun flightStabilizationExtras(): com.tinkerbug.tinkerrocket.protocol.RocketFlightStabilizationExtras {
        val p = RocketProfile.makeDefault("x", 0)
        return com.tinkerbug.tinkerrocket.protocol.RocketFlightStabilizationExtras(
            navGain = p.pnNavGain, maxAccel = p.pnMaxAccel,
            accelToFin = p.pnAccelToFin, maxFinDeg = p.pnMaxFinDeg,
            minSpeed = p.pnMinSpeed, coastDelayMs = p.pnCoastDelayMs,
            targetMode = p.pnTargetMode, targetE = p.pnTargetE, targetN = p.pnTargetN,
            targetAltM = p.pnTargetAltM, kpPos = p.pnKpPos, kdVel = p.pnKdVel,
            flightStabilizationLaw = p.pnFlightStabilizationLaw,
        )
    }

    /** A rocket that reports everything and agrees about all of it. */
    private fun fullyReportingConfig() = matchingConfig().copy(
        servoExtras = servoExtras(),
        flightStabilizationExtras = flightStabilizationExtras(),
        rollWaypoints = emptyList(),
    )

    /** The retired `snd` key is neither required nor read (piezo removed). */
    @Test
    fun configServo_parsesWithOrWithoutLegacySnd() {
        val base = """{"type":"config_servo","sb2":1,"sb3":2,"sb4":3,"fmn":-60.00,"fmx":60.00,""" +
            """"faz":[0.0,90.0,180.0,270.0],"frv":0,"frrv":0"""
        val parse = { j: String ->
            com.tinkerbug.tinkerrocket.protocol.ConfigServoMessage.parse(
                kotlinx.serialization.json.Json.parseToJsonElement(j)
                    as kotlinx.serialization.json.JsonObject,
            )
        }
        val without = parse("$base}")
        val with = parse("""$base,"snd":false}""")
        assertNotNull(without)
        assertEquals(without, with)
    }

    @Test
    fun fullReport_withNoDisagreement_changesNothing() {
        val p = RocketProfile.makeDefault("x", 0)
        assertEquals(emptyList(), read(p, fullyReportingConfig()).changed)
    }

    /**
     * The group that motivated the firmware work: a fin layout from another
     * airframe used to be invisible AND unverifiable.
     */
    @Test
    fun finLayout_isReadFromTheRocket() {
        val p = RocketProfile.makeDefault("x", 0).copy(
            finServoAtSlot = listOf(4, 3, 2, 1),
            finRollReverse = listOf(true, false, false, false),
        )
        val r = read(p, fullyReportingConfig())
        assertEquals(listOf(ConfigGroup.FIN_LAYOUT), r.changed)
        assertEquals(listOf(1, 2, 3, 4), r.profile.finServoAtSlot)
        assertEquals(listOf(false, false, false, false), r.profile.finRollReverse)
        assertEquals(0, r.profile.finRingMode)

        val rotated = fullyReportingConfig().copy(
            servoExtras = servoExtras().copy(finAzimuths = listOf(45f, 135f, 225f, 315f)),
        )
        assertEquals(1, read(r.profile, rotated).profile.finRingMode)
    }

    @Test
    fun servoTrim_andFinTravel_areRead() {
        val p = RocketProfile.makeDefault("x", 0)
            .copy(servoBias3 = 55, finTravelDeg = 90f)
        val r = read(p, fullyReportingConfig())
        assertEquals(listOf(ConfigGroup.SERVO), r.changed)
        assertEquals(0, r.profile.servoBias3)
        assertEquals(120f, r.profile.finTravelDeg)
    }

    @Test
    fun flightStabilizationParameters_areRead() {
        val p = RocketProfile.makeDefault("x", 0).copy(pnNavGain = 9f, pnFlightStabilizationLaw = 1)
        val r = read(p, fullyReportingConfig())
        assertEquals(listOf(ConfigGroup.FLIGHT_STABILIZATION), r.changed)
        assertEquals(5.0f, r.profile.pnNavGain)
        assertEquals(0, r.profile.pnFlightStabilizationLaw)
    }

    @Test
    fun flightStabilizationTiltLimits_areReadWhenReported() {
        val p = RocketProfile.makeDefault("x", 0)
        val tilt = com.tinkerbug.tinkerrocket.protocol.FlightStabilizationTilt(boostDeg = 25f, coastDeg = 32.5f)
        val r = read(p, fullyReportingConfig().copy(flightStabilizationTilt = tilt))
        assertEquals(listOf(ConfigGroup.FLIGHT_STABILIZATION), r.changed)
        assertEquals(25f, r.profile.pnTiltLimitBoostDeg)
        assertEquals(32.5f, r.profile.pnTiltLimitCoastDeg)

        // With the other flight stabilization parameters also differing, one group.
        val both = read(
            p.copy(pnNavGain = 9f), fullyReportingConfig().copy(flightStabilizationTilt = tilt),
        )
        assertEquals(listOf(ConfigGroup.FLIGHT_STABILIZATION), both.changed)
        assertEquals(5.0f, both.profile.pnNavGain)
        assertEquals(25f, both.profile.pnTiltLimitBoostDeg)

        // Agreeing to the readback's one decimal is no change.
        val same = com.tinkerbug.tinkerrocket.protocol.FlightStabilizationTilt(15.0f, 20.0f)
        assertEquals(
            emptyList(),
            read(
                p.copy(pnTiltLimitBoostDeg = 15.04f), fullyReportingConfig().copy(flightStabilizationTilt = same),
            ).changed,
        )
    }

    /** Older firmware sends no config_tilt: the rocket keeps its own limits. */
    @Test
    fun flightStabilizationTiltLimits_areLeftAloneWhenNotReported() {
        val p = RocketProfile.makeDefault("x", 0)
            .copy(pnTiltLimitBoostDeg = 25f, pnTiltLimitCoastDeg = 32.5f)
        val r = read(p, fullyReportingConfig())
        assertEquals(emptyList(), r.changed)
        assertEquals(25f, r.profile.pnTiltLimitBoostDeg)
        assertEquals(32.5f, r.profile.pnTiltLimitCoastDeg)
        assertEquals(emptyList(), fullyReportingConfig().unreportedGroups(family = null))
    }

    /**
     * "No waypoints" and "we can't see the waypoints" must not be the same
     * thing: one clears the rocket's roll profile, the other must not.
     */
    @Test
    fun emptyWaypointList_isAnAnswer_butNullIsNot() {
        val withWps = RocketProfile.makeDefault("x", 0).copy(
            rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 90f)),
        )
        val reported = read(withWps, fullyReportingConfig())
        assertEquals(listOf(ConfigGroup.ROLL_PROFILE), reported.changed)
        assertTrue(reported.profile.rollWaypoints.isEmpty(), "the rocket flies rate-only")

        val unreported = read(
            withWps, fullyReportingConfig().copy(rollWaypoints = null),
        )
        assertEquals(emptyList(), unreported.changed)
        assertEquals(
            1, unreported.profile.rollWaypoints.size,
            "a rocket that can't report waypoints must not erase them",
        )
    }

    /**
     * Pre-report firmware: the rocket keeps its own and the app says it cannot
     * check.
     */
    @Test
    fun aGroupTheRocketCannotReport_isNamedAndLeftAlone() {
        val p = RocketProfile.makeDefault("x", 0).copy(servoBias2 = 40, pnNavGain = 9f)
        val cfg = matchingConfig()   // no extras at all
        val r = read(p, cfg)
        assertEquals(emptyList(), r.changed)
        assertEquals(40, r.profile.servoBias2)
        assertEquals(9f, r.profile.pnNavGain)
        assertEquals(
            listOf(
                "Servo trim 2-4", "Fin travel", "Fin layout",
                "Flight stabilization parameters", "Roll profile",
            ),
            cfg.unreportedGroups(family = null),
        )
        assertEquals(
            emptyList(), fullyReportingConfig().unreportedGroups(family = null),
            "a reporting rocket leaves nothing unverifiable",
        )
    }

    @Test
    fun azimuthsThatDoNotDescribeFourSlots_areRefused() {
        // Two servos claiming the same slot can't be inverted into a mapping;
        // guessing one would put the wrong servo on the wrong fin.
        assertNull(slotsFromAzimuths(listOf(0f, 0f, 180f, 270f)))
        assertNull(slotsFromAzimuths(listOf(0f, 90f, 180f)))
        assertEquals(
            listOf(2, 3, 4, 1),
            slotsFromAzimuths(listOf(270f, 0f, 90f, 180f)),
        )
    }

    // -- A board flies in the rocket it was put in (#915 bench regression) --

    /**
     * Bench 2026-08-25: assign a second profile to a rocket, connect to a
     * different rocket, come back — and the selection had reverted, decided
     * by name.  A board is in one rocket: the one the user last put it in,
     * whatever the names and whichever rocket is the active one.
     */
    @Test
    fun aBoardPutInAnotherRocket_fliesThatOne() = runTest {
        val r = rig(makeRocket = false)
        val alpha = r.store.addRocket("Alpha")   // sorts FIRST by name
        val zulu = r.store.addRocket("Zulu")
        r.store.moveBoard("boardA", alpha.id)
        r.store.moveBoard("boardA", zulu.id)   // the user's later choice
        r.store.setActive(alpha.id)   // simulate being elsewhere

        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(zulu.id, r.store.activeId.value, "the board comes back on the rocket the user put it in")
        assertEquals(zulu.id, r.syncer.matchedRocketId.value)
        assertEquals(emptyList(), r.store.boardsIn(alpha.id))
        assertEquals(0.12f, r.store.settingsOf(alpha.id)?.pidKp, "nothing is read into the other")
    }

    /**
     * A board the app has no rocket for is not given the active one, nor the
     * one named like it (its settings used to go into the newest set that
     * named the board): the user picks.
     */
    @Test
    fun aBoardWithNoRecord_isNotGivenARocket() = runTest {
        val r = rig(makeRocket = false)
        val atlas = r.store.addRocket("Atlas")
        r.store.setActive(atlas.id)

        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(ActiveRocketSyncer.SyncState.NeedsRocket(), r.syncer.syncState.value)
        assertNull(r.store.rocketOfBoard("boardA"))
        assertEquals(emptySet(), r.store.ownedBy(atlas.id))
        assertEquals(0.12f, r.store.settingsOf(atlas.id)?.pidKp)
        assertNull(r.store.activeId.value, "Atlas's recovery and checklist are not this board's")
    }
}

/**
 * The connect-time sync gate (#836 item 4).
 *
 * The gate read `cfg != null && id.unitId != null`. `DeviceIdentity.unitId` is
 * a non-nullable String defaulting to "", so the id half was a CONSTANT TRUE
 * and the gate collapsed to the config half — which arrives before the
 * identity readback.
 *
 * The consequence was not a late sync but a WRONG one, against the board "":
 * the connected board's settings went into whatever rocket was ACTIVE, and its
 * calibrations were taken for another board's and never sent — the rocket flew
 * on whatever calibration was in its NVS.
 */
class SyncGateTest {

    @Test
    fun gateStaysShutUntilBothHalvesArePresent() = runTest {
        // The ordering that broke it: config first, identity later.
        val r = rig(identityJson = null)
        val identity = """{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R"}"""
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertNotNull(r.session.rocketConfig.value, "the config is in")
        assertEquals(ActiveRocketSyncer.SyncState.Reading, r.syncer.syncState.value)
        assertNull(r.syncer.matchedRocketId.value)
        r.fw.emitTelemetryJson(identity)
        runCurrent()
        assertEquals(ActiveRocketSyncer.SyncState.Synced, r.syncer.syncState.value)
        r.syncer.detach()

        // And the other half alone.
        val late = rig()
        late.fw.configJson = null
        late.fw.configPyroJson = null
        late.syncer.attach(late.session, late.store)
        advanceTimeBy(1100)
        runCurrent()
        assertEquals("boardA", late.session.identity.value.unitId)
        assertEquals(ActiveRocketSyncer.SyncState.Reading, late.syncer.syncState.value)
        late.fw.emitTelemetryJson(FakeFirmware.DEFAULT_CONFIG_JSON)
        late.fw.emitTelemetryJson(FakeFirmware.DEFAULT_CONFIG_PYRO_JSON)
        runCurrent()
        assertEquals(ActiveRocketSyncer.SyncState.Synced, late.syncer.syncState.value)
    }

    @Test
    fun aMissingIdentityIsEmptyNotNull() {
        // The reason a null check could never work: this is what an
        // un-received identity readback actually looks like.
        assertEquals("", DeviceIdentity().unitId)
    }

    @Test
    fun configWithoutIdentityDoesNotOpenTheGate() = runTest {
        // Named separately because this is the exact case that shipped: the
        // cmd-20 config frame lands ~1 s in, config_identity a beat later.
        val r = rig(identityJson = null) { it.copy(cameraType = 1) }
        val active = assertNotNull(r.store.activeProfile)
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100 + ActiveRocketSyncer.ANSWER_WAIT_MS)
        runCurrent()
        assertEquals(0.08f, r.session.rocketConfig.value?.pidKp, "the board's own differs")
        assertEquals(active, r.store.activeProfile, "and is not read into the active rocket")
        assertEquals(setOf("boardA"), r.store.boards.value.keys, "nor is a board \"\" kept")
        r.syncer.sendAllSettings()
        runCurrent()
        assertTrue(r.sentCommandIds().none { it == 13 || it == 34 })
        assertEquals(active, r.store.activeProfile)
    }

    @Test
    fun theCalibrationsWaitForTheUnitId() = runTest {
        // Why the gate matters, rather than just when it opens: against the
        // board "" this one's calibrations were another board's.
        val r = rig(identityJson = null)
        r.store.saveMagCal(
            "boardA",
            MagCalData(
                offsetX = 1, offsetY = 2, offsetZ = 3,
                fieldRuT = 50f, residualUT = 1f,
                calibratedOnUnitID = "boardA", calibratedAtMs = 0,
            ),
        )
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val none = r.fw.magCalStatusFrame(subType = 0)
        r.fw.emitFileOpsFrame(none)
        runCurrent()
        assertEquals(0, r.sentCommandIds().count { it == 55 })

        r.fw.emitTelemetryJson("""{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R"}""")
        runCurrent()
        r.fw.emitFileOpsFrame(none)
        runCurrent()
        assertEquals(1, r.sentCommandIds().count { it == 55 })
    }
}

/**
 * #1054: the settings integers that reach the wire as i16/u16 cannot be
 * stored — or encoded — outside that width. The screen used to show 40000
 * for a Servo Hz whose cmd-12 frame carried -25536.
 */
class WireWidthBoundsTest {

    @Test
    fun decoder_clampsTheWireWidthFields() {
        val json = """
            {"id":"p1","name":"Over","createdMs":0,"servoHz":40000,"servoMinUs":-40000,
             "servoMaxUs":32767,"rollDelayMs":70000,"pnCoastDelayMs":-5,
             "servoBias1":40000,"servoBias2":-40000,"servoBias3":70000,"servoBias4":-120}
        """.trimIndent()
        val p = assertNotNull(RocketProfileCodec.decode(json, nowMs = 0))
        assertEquals(
            listOf(32767, -32768, 32767, -120), listOf(p.servoBias1, p.servoBias2, p.servoBias3, p.servoBias4),
        )
        assertEquals(32767, p.servoHz)
        assertEquals(-32768, p.servoMinUs)
        assertEquals(32767, p.servoMaxUs, "an in-range value is untouched")
        assertEquals(65535, p.rollDelayMs)
        assertEquals(0, p.pnCoastDelayMs)
    }

    @Test
    fun encoders_acceptEveryClampedValue() {
        // Whatever the decoder can produce, the encoder must take.
        for (v in listOf(-32768, -1, 0, 1, 333, 32767)) {
            assertTrue(Commands.servoConfig(listOf(v, v, v, v), v, v, v, 0f, 0f).isNotEmpty())
        }
        for (v in listOf(0, 1, 65535)) {
            assertTrue(Commands.rollControlConfig(false, v, 60f, 2f, 40f, 0f).isNotEmpty())
        }
    }

    @Test
    fun encoder_refusesAValueItWouldHaveTruncated() {
        // #1054: loud, not silent — 40000 used to encode as -25536.
        assertFailsWith<IllegalArgumentException> {
            Commands.servoConfig(listOf(0, 0, 0, 0), 40000, 1000, 2000, 0f, 0f)
        }
        assertFailsWith<IllegalArgumentException> {
            Commands.rollControlConfig(false, 70000, 60f, 2f, 40f, 0f)
        }
    }
}

/**
 * #1090: the readback comparison must round exactly as the firmware
 * serialises — `snprintf("%.*f", decimals, (double)v)` — or a setting whose
 * value sits on a rounding edge is "different" on one platform and identical
 * on the other, and gets silently overwritten on every connect.
 */
class ReadbackRoundingTest {

    @Test
    fun tiesRoundToEven_likeTheFirmwaresPrintf() {
        // -20.25f is exactly representable; C (and Swift's String(format:))
        // give "-20.2", Java's String.format would give "-20.3".
        assertTrue(ConfigGroups.sameOnWire(-20.25f, -20.2f, 1))
        assertFalse(ConfigGroups.sameOnWire(-20.25f, -20.3f, 1))
        assertTrue(ConfigGroups.sameOnWire(0.125f, 0.1f, 1))
        assertTrue(ConfigGroups.sameOnWire(2.675f, 2.67f, 2))
    }

    @Test
    fun nonTieEdgeThatUsedToDiffer() {
        // -20.05f is really -20.049999…, so "%.1f" is "-20.0" — the case the
        // old iOS Float multiply rounded to -201 and called different.
        assertTrue(ConfigGroups.sameOnWire(-20.05f, -20.0f, 1))
    }

    /**
     * The board works an ascent channel's max delay out from the milliseconds
     * it was sent (`until_max_ms * 1e-3f`).  So whatever third decimal a person
     * typed, the rocket's is the one it prints, and 0.01 s to either side is
     * another.
     */
    @Test
    fun aMaxDelayIsWhatTheBoardPrintsOfIt_toTheMillisecond() {
        fun channel(maxDelayS: Float) = RocketProfile.makeDefault("", 0).copy(
            pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_LAUNCH,
            pyro1UntilTiltOn = true, pyro1UntilMaxDelayS = maxDelayS,
        )
        val step = BigDecimal("0.01")
        var ties = 0
        for (ms in 1..60_000) {
            val onBoard = ms * 0.001f
            var printed = BigDecimal(String.format(Locale.ROOT, "%.2f", onBoard))
            // Of a tie Java prints the upper one, C the one with the even digit: 0.12 for 0.125.
            val roundedUpBy = printed - BigDecimal(onBoard.toDouble())
            if (roundedUpBy.compareTo(BigDecimal("0.005")) == 0 && printed.unscaledValue().testBit(0)) {
                printed -= step
                ties += 1
            }
            val rocket = channel(ms / 1000f)
            fun isReportedAs(delay: BigDecimal) = ConfigGroups.sameOnWire(rocket, channel(delay.toFloat()), ConfigGroup.PYRO)
            assertTrue(isReportedAs(printed), "$ms ms is printed $printed")
            assertFalse(isReportedAs(printed + step), "$ms ms is printed $printed")
            assertFalse(printed >= step && isReportedAs(printed - step), "$ms ms is printed $printed")
        }
        assertTrue(ties > 0)
    }

    @Test
    fun genuineDifferencesAreStillDifferences() {
        assertFalse(ConfigGroups.sameOnWire(0.12f, 0.13f, 2))
        assertFalse(ConfigGroups.sameOnWire(1.0f, 2.0f, 0))
        assertTrue(ConfigGroups.sameOnWire(0.1234f, 0.1234f, 4))
    }
}
