package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.async
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import java.io.File
import java.util.UUID
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue
import com.tinkerbug.tinkerrocket.protocol.AntennaOffset
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.Klobuchar
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import kotlin.test.assertContentEquals
import kotlin.test.assertFailsWith
import kotlin.test.assertFalse

/**
 * THE defaults pin: every RocketProfile default must equal the firmware
 * config.h factory default — the profile is pushed on connect and OVERRIDES
 * the FC, so a wrong default silently re-tunes the rocket.  Values cite
 * tinkerrocket-idf/projects/flight_computer/main/config.h.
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
            lastUsedUnitID = "a1b2",
            rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 1.5f, angleDeg = 90f)),
            magCal = MagCalData(-321, 456, -789, 48.2f, 3.7f, "a1b2", 1_753_000_000_000),
            pidKp = 0.5f,
            finTravelDeg = 90f,
        )
        val decoded = RocketProfileCodec.decode(RocketProfileCodec.encode(original), nowMs = 0)
        assertNotNull(decoded)
        assertEquals(original.id, decoded.id)
        assertEquals(original.name, decoded.name)
        assertEquals(original.pidKp, decoded.pidKp)
        assertEquals(original.finTravelDeg, decoded.finTravelDeg)
        assertEquals(original.magCal, decoded.magCal)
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
        assertNull(decoded.magCal)
    }

    /** A profile saved before the tilt limits were settable gets the firmware's. */
    @Test
    fun tiltLimits_defaultOnAnOldRecord_andRoundTrip() {
        val old = RocketProfileCodec.decode("""{"name":"Old","pnKdVel":1.2}""", nowMs = 0)
        assertNotNull(old)
        assertEquals(15f, old.pnTiltLimitBoostDeg)
        assertEquals(20f, old.pnTiltLimitCoastDeg)

        val edited = RocketProfile.makeDefault("Atlas", nowMs = 0)
            .copy(pnTiltLimitBoostDeg = 25f, pnTiltLimitCoastDeg = 32.5f)
        val decoded = RocketProfileCodec.decode(RocketProfileCodec.encode(edited), nowMs = 0)
        assertNotNull(decoded)
        assertEquals(25f, decoded.pnTiltLimitBoostDeg)
        assertEquals(32.5f, decoded.pnTiltLimitCoastDeg)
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
        val p = assertNotNull(store.moveBoard("boardA", rocket.id))
        store.setActive(p.id)

        val reloaded = RocketProfileStore(dir, active) { 2000 }
        assertEquals(listOf("Atlas"), reloaded.rockets.value.map { it.name })
        assertEquals(1, reloaded.profiles.value.size)
        assertEquals(rocket.id, reloaded.profiles.value.single().rocketId)
        assertEquals(p.id, reloaded.activeId.value)
        assertEquals(p.id, reloaded.activeProfile?.id)
        assertEquals(rocket.id, reloaded.activeRocket?.id)
        assertEquals(rocket.id, reloaded.rocketOfBoard("boardA")?.id, "the map survives a reload")
    }

    @Test
    fun corruptFile_losesOneProfileNotTheSet() {
        val (store, dir) = tempStore()
        val rocket = store.addRocket("Good")
        store.addBoard("boardA", rocket.id)
        File(dir, "${UUID.randomUUID().toString().uppercase()}.json").writeText("{corrupt")
        File(File(dir, "rockets"), "${UUID.randomUUID().toString().uppercase()}.json").writeText("{corrupt")

        val reloaded = RocketProfileStore(dir, MemProfileStorage()) { 0 }
        assertEquals(listOf("Good"), reloaded.rockets.value.map { it.name })
        assertEquals(1, reloaded.profiles.value.size)
    }

    @Test
    fun update_bumpsUpdatedAtAndPersists() {
        val active = MemProfileStorage()
        val (store, dir) = tempStore(active)
        val rocket = store.addRocket("Tune")
        val p = assertNotNull(store.addBoard("boardA", rocket.id))
        store.update(p.id) { it.copy(pidKp = 0.5f) }
        val reloaded = RocketProfileStore(dir, active) { 0 }
        assertEquals(0.5f, reloaded.profiles.value.single().pidKp)
    }

    @Test
    fun duplicate_dropsTheBoardAndItsCalibrations() {
        // #1058: the calibrations are board-specific and must leave with the
        // board, as they do on iOS — a copy that keeps a mag cal tagged with
        // the source board reports a board mismatch forever.  Now: the first
        // board's settings become the copy's starting settings, with no board.
        val (store, _) = tempStore()
        val rocket = store.addRocket("Kit")
        store.updateRocket(rocket.id) { it.copy(notes = "54 mm", drogueRateFps = 70.0) }
        val set = assertNotNull(store.moveBoard("a1b2", rocket.id))
        store.update(set.id) {
            it.copy(pidKp = 0.3f, magCal = MagCalData(-321, 456, -789, 48.2f, 3.7f, "a1b2", 1_000))
        }
        val copy = assertNotNull(store.duplicateRocket(rocket.id))
        assertEquals("Kit copy", copy.name, "iOS naming")
        assertEquals("54 mm", copy.notes)
        assertEquals(70.0, copy.drogueRateFps)
        assertTrue(store.boardSettings(copy.id).isEmpty(), "no boards in the copy")
        val starting = assertNotNull(store.startingSettings(copy.id))
        assertEquals(0.3f, starting.pidKp)
        assertNull(starting.lastUsedUnitID)
        assertNull(starting.magCal)
        assertNull(starting.sensorCal)
        assertNull(starting.boardReadAtMs)
        assertTrue(starting.pendingGroups.isEmpty())
        // The source keeps everything, and the board stays where it was.
        val source = assertNotNull(store.settings(rocket.id, "a1b2"))
        assertEquals("a1b2", source.magCal?.calibratedOnUnitID)
        assertEquals(rocket.id, store.rocketOfBoard("a1b2")?.id)
    }

    @Test
    fun duplicateNames_deduped() {
        val (store, _) = tempStore()
        store.addRocket("Kit")
        val second = store.addRocket("Kit")
        assertEquals("Kit 2", second.name)
    }
}

/**
 * Syncer over a REAL DeviceSession + FakeFirmware — iOS ActiveRocketSyncerTests
 * semantics: push-on-ready, whole-profile command set, optimistic synced,
 * BS never pushed, cal advisories, suggestion.
 */
class ActiveRocketSyncerTest {

    private class Rig(
        val syncer: ActiveRocketSyncer,
        val session: DeviceSession,
        val fw: FakeFirmware,
        val store: RocketProfileStore,
    )

    private fun TestScope.rig(
        identityJson: String? =
            """{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R"}""",
        makeProfile: Boolean = true,
        mutate: (RocketProfile) -> RocketProfile = { it },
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

        val dir = File.createTempFile("prof", "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }
        val store = RocketProfileStore(dir, MemProfileStorage()) { currentTime }
        if (makeProfile) {
            // The rocket boardA flies in, holding its settings set.  A test
            // that names the board in [mutate] means a set read from it
            // before (what was a bound profile); otherwise the set is new,
            // never read (what was a profile created from the readback).
            val known = mutate(RocketProfile.makeDefault("probe", 0)).lastUsedUnitID != null
            val rocket = store.addRocket("Atlas Profile")
            val set = assertNotNull(store.moveBoard("boardA", rocket.id))
            store.update(set.id) { mutate(it).copy(boardReadAtMs = if (known) 0L else null) }
            store.setActive(set.id)
        }

        val syncer = ActiveRocketSyncer(backgroundScope)
        return Rig(syncer, session, fw, store)
    }

    private fun Rig.sentCommandIds(): List<Int> = fw.commandFrames.map { it[0].toInt() }

    /**
     * #915: connecting is not a command.  A board whose settings set in its
     * rocket was never read gets the board's own settings read into it, and
     * NOTHING flight-affecting is written — only the two cal READs, which ask
     * rather than tell.
     */
    @Test
    fun connect_writesNoConfig_andReadsTheBoardIntoItsNewSet() = runTest {
        val r = rig()
        val setId = assertNotNull(r.store.activeId.value)
        assertNull(r.store.activeProfile?.boardReadAtMs, "never read")
        r.syncer.attach(r.session, r.store)
        runCurrent()
        assertIs<ActiveRocketSyncer.SyncState.AwaitingSync>(r.syncer.syncState.value)

        advanceTimeBy(1100)   // choreography: config + identity land
        runCurrent()

        val sent = r.sentCommandIds().toSet()
        // The fourteen config frames #915 removed from the connect path.
        for (cmd in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 11, 34)) {
            assertTrue(cmd !in sent, "cmd $cmd was pushed on connect (sent: $sent)")
        }
        // Cal is still READ (a question, not a write) — the set has none.
        assertTrue(61 in sent && 63 in sent, "cal reads still go out")

        // The board's set took the board's own settings, and was read now.
        assertEquals(setId, r.store.activeId.value)
        assertEquals(setId, r.syncer.boundSettingsId.value)
        assertEquals("boardA", r.store.activeProfile?.lastUsedUnitID)
        assertEquals(0.08f, r.store.activeProfile?.pidKp, "FakeFirmware's kp")
        assertNotNull(r.store.activeProfile?.boardReadAtMs)
        assertTrue(r.syncer.sentOfflineGroups.value.isEmpty())
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.syncer.syncState.value)
    }

    /** A board in a rocket makes its set there active, silently. */
    @Test
    fun knownBoard_bindsItsSetInItsRocket_insteadOfPushingTheActiveOne() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA", pidKp = 0.5f) }
        val mine = assertNotNull(r.store.activeId.value)
        val other = r.store.addRocket("Other")
        val otherSet = assertNotNull(r.store.moveBoard("boardB", other.id))
        r.store.setActive(otherSet.id)

        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(mine, r.store.activeId.value, "the board's own set wins")
        assertEquals(2, r.store.profiles.value.size, "nothing was created")
        for (cmd in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 11, 34)) {
            assertTrue(cmd !in r.sentCommandIds(), "binding must not push cmd $cmd")
        }
    }

    /** The old #132 behaviour, now reachable only on purpose. */
    @Test
    fun explicitPush_sendsTheWholeProfile() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val before = r.fw.commandFrames.size
        r.syncer.pushProfileToRocket()
        runCurrent()

        val sent = r.sentCommandIds().drop(before).toSet()
        for (cmd in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 34)) {
            assertTrue(cmd in sent, "cmd $cmd missing from the explicit push (sent: $sent)")
        }
        assertFalse(11 in sent, "cmd 11 (piezo sounds) is retired and must not be sent")
        assertIs<ActiveRocketSyncer.SyncState.Syncing>(r.syncer.syncState.value)
        advanceTimeBy(ActiveRocketSyncer.SYNCED_DELAY_MS)
        runCurrent()
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.syncer.syncState.value)
        assertEquals("boardA", r.store.activeProfile?.lastUsedUnitID)
    }

    @Test
    fun roleFlip_afterIdentityLands_reattachesAsBaseStation() = runTest {
        // The SUBSONIC case (#375): the advertised name parses as a rocket,
        // but the config_identity readback says base station.  The syncer
        // must fall through to a re-attach on its own — not stick in
        // AwaitingSync forever (nobody re-calls attach for it).
        val r = rig(
            identityJson =
                """{"type":"config_identity","uid":"bs1","un":"SUBSONIC","nid":5,"dt":"B"}""",
        )
        val before = r.fw.commandFrames.size
        r.syncer.attach(r.session, r.store)
        runCurrent()
        assertIs<ActiveRocketSyncer.SyncState.AwaitingSync>(r.syncer.syncState.value)

        advanceTimeBy(2000)   // identity lands, role corrects to BS
        runCurrent()
        assertIs<ActiveRocketSyncer.SyncState.Idle>(r.syncer.syncState.value)
        // The session's own connect choreography still runs (cmd 20 etc.) —
        // only PROFILE writes are forbidden on a BS link.
        val profileCmds = setOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 11, 34, 55, 61, 62, 63)
        val sentAfter = r.sentCommandIds().drop(before)
        assertTrue(
            sentAfter.none { it in profileCmds },
            "profile writes to a BS: $sentAfter",
        )
    }

    // -- #1472: the camera type is adopted only from the flight computer -----

    /** config_pyro carrying the FC's camera type (or none, pre-#1472). */
    private fun pyroJson(camTail: String): String =
        """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"p2e":false,"p2m":1,""" +
            """"p2v":100.0,"p3e":false,"p3m":0,"p3v":0.0,"p4e":false,"p4m":0,"p4v":0.0,""" +
            """"src":"fc","fnv":true$camTail}"""

    private fun configJson(camt: Int): String =
        FakeFirmware.DEFAULT_CONFIG_JSON.replace("\"camt\":2", "\"camt\":$camt")

    private fun Rig.adoptedGroups(): List<String> =
        (syncer.syncState.value as? ActiveRocketSyncer.SyncState.Adopted)?.groups.orEmpty()

    /**
     * The 2026-09-22 bench state with the fix in both boards: the FC is in
     * GoPro mode, the OC's cache says RunCam, the profile says GoPro.  The
     * readback carries the FC's type, so the profile keeps it.
     */
    @Test
    fun benchState_profileKeepsTheFlightComputersGoPro() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA", cameraType = 1) }
        r.fw.configJson = configJson(camt = 1)   // the OC serves the FC's type now
        r.fw.configPyroJson = pyroJson(""","camt":1,"camsrc":"fc","camfnv":true""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(1, r.store.activeProfile?.cameraType)
        assertFalse(ActiveRocketSyncer.GROUP_CAMERA in r.adoptedGroups())
        assertFalse("Camera" in r.syncer.unreportedGroups.value)
    }

    /**
     * The same boards behind an out computer that predates #1472: its camt is
     * the RunCam cache.  The old rule adopted it (the bug); now the profile
     * keeps GoPro and the app says it cannot verify the camera.
     */
    @Test
    fun preFixOutComputer_itsCachedCameraIsNotAdopted() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA", cameraType = 1) }
        r.fw.configJson = configJson(camt = 2)
        r.fw.configPyroJson = pyroJson("")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(1, r.store.activeProfile?.cameraType,
            "the OC's cached RunCam must not overwrite the profile")
        assertFalse(ActiveRocketSyncer.GROUP_CAMERA in r.adoptedGroups())
        assertTrue("Camera" in r.syncer.unreportedGroups.value)
    }

    /**
     * Connected with the rail off: only the OC's cache is on offer, so the
     * profile keeps its own; when the FC's report lands the FC's type is
     * adopted — and said so.
     */
    @Test
    fun railOffAtConnect_theFlightComputersTypeIsAdoptedWhenItArrives() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA", cameraType = 1) }
        r.fw.configJson = configJson(camt = 2)
        r.fw.configPyroJson = pyroJson(""","camt":2,"camsrc":"oc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(1, r.store.activeProfile?.cameraType)
        assertTrue("Camera" in r.syncer.unreportedGroups.value)

        // Rail on: the FC boots, reports RunCam, the OC re-publishes.
        r.fw.emitTelemetryJson(pyroJson(""","camt":2,"camsrc":"fc","camfnv":true"""))
        runCurrent()

        assertEquals(2, r.store.activeProfile?.cameraType,
            "the flight computer's own type is the rocket's camera")
        assertTrue(ActiveRocketSyncer.GROUP_CAMERA in r.adoptedGroups())
        assertFalse("Camera" in r.syncer.unreportedGroups.value)
    }

    /**
     * "Camera" can now sit in unreportedGroups for good (an OC that predates
     * "camsrc"), so the #915 re-adopt must key on the report groups alone —
     * otherwise the fin layout / flight stabilization / roll groups would never be
     * adopted from such a rocket.
     */
    @Test
    fun reportGroupsAreStillReAdopted_whileTheCameraStaysUnverified() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA") }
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
            "the report groups are adopted even though the camera is unverified")
        assertEquals(listOf("Camera"), r.syncer.unreportedGroups.value)
    }

    @Test
    fun pushGroup_sendsOnlyThatGroup_andKeepsSynced() = runTest {
        val r = rig()
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.syncer.syncState.value)

        val before = r.fw.commandFrames.size
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PID)
        runCurrent()
        // Self-apply (#144): the edit sends exactly one PID frame and the
        // badge stays Synced — no whole-profile re-push, no state churn.
        assertEquals(listOf(13), r.sentCommandIds().drop(before))
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.syncer.syncState.value)
    }

    /** cmd 65 carries the profile's tilt limits in its 53-byte form. */
    @Test
    fun pushGroup_flightStabilization_sendsTheProfilesTiltLimits() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA", pnTiltLimitBoostDeg = 25f, pnTiltLimitCoastDeg = 32.5f) }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val before = r.fw.commandFrames.size
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.FLIGHT_STABILIZATION)
        runCurrent()
        val frame = r.fw.commandFrames.drop(before).single()
        assertEquals(BleCommandId.FLIGHT_STABILIZATION_CONFIG, frame[0].toInt())
        assertEquals(54, frame.size)
        val tail = java.nio.ByteBuffer.wrap(frame, 46, 8).order(java.nio.ByteOrder.LITTLE_ENDIAN)
        assertEquals(25f, tail.float)
        assertEquals(32.5f, tail.float)
    }

    /**
     * config_tilt lands between config_guid and config_roll, so the #915
     * re-adopt takes the tilt limits with the flight stabilization parameters.
     */
    @Test
    fun theExtrasReAdopt_takesTheReportedTiltLimits() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA") }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertEquals(15f, r.store.activeProfile?.pnTiltLimitBoostDeg)

        r.emitConfigReport(servoBias2 = 0, tilt = """{"type":"config_tilt","gtlb":25.0,"gtlc":32.5}""")
        runCurrent()

        assertEquals(25f, r.store.activeProfile?.pnTiltLimitBoostDeg)
        assertEquals(32.5f, r.store.activeProfile?.pnTiltLimitCoastDeg)
        assertTrue(ActiveRocketSyncer.GROUP_FLIGHT_STABILIZATION_PARAMS in r.adoptedGroups())
    }

    /** No config_tilt (older firmware): the report still lands, the limits stay. */
    @Test
    fun theExtrasReAdopt_withoutConfigTilt_keepsTheProfilesTiltLimits() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA", pnTiltLimitBoostDeg = 25f, pnTiltLimitCoastDeg = 32.5f) }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        r.emitConfigReport(servoBias2 = 40)
        runCurrent()

        val cfg = assertNotNull(r.session.rocketConfig.value)
        assertFalse(cfg.configReportGroupsMissing)
        assertNull(cfg.flightStabilizationTilt)
        assertEquals(40, r.store.activeProfile?.servoBias2, "the extras re-adopt ran")
        assertEquals(25f, r.store.activeProfile?.pnTiltLimitBoostDeg)
        assertEquals(32.5f, r.store.activeProfile?.pnTiltLimitCoastDeg)
    }

    /**
     * cmd 81 carries the profile's offset, and the cached readback follows at
     * once (iOS sendAntennaOffsetConfig) — but only on a rocket that reported
     * the setting, so firmware without it is never painted as having it. The
     * mirror is what was sent, not the flight computer's report, so it is not
     * marked as the flight computer's until the next readback says so.
     */
    @Test
    fun pushGroup_antennaOffset_sendsCmd81_andMirrorsTheReadback() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA") }
        r.fw.configJson = antennaConfigJson(""""antk":0,"antx":0,"anty":0,"antz":0,"antsrc":"fc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertEquals(AntennaOffset.UNKNOWN, r.session.rocketConfig.value?.antennaOffset)
        assertEquals(true, r.session.rocketConfig.value?.antennaOffsetFromFlightComputer)

        val id = assertNotNull(r.store.activeId.value)
        r.store.update(id) { it.withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        val before = r.fw.commandFrames.size
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.ANTENNA_OFFSET)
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
     * computer's offset: the profile keeps its own.
     */
    @Test
    fun connect_theOutComputersAntennaOffsetIsNotAdopted() = runTest {
        for (src in listOf(""","antsrc":"oc"""", "")) {
            val r = rig { it.copy(lastUsedUnitID = "boardA").withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
            r.fw.configJson = antennaConfigJson(""""antk":0,"antx":0,"anty":0,"antz":0$src""")
            r.syncer.attach(r.session, r.store)
            advanceTimeBy(1100)
            runCurrent()

            assertEquals(AntennaOffset.UNKNOWN, r.session.rocketConfig.value?.antennaOffset, src)
            assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset, src)
            assertFalse(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups(), src)
            r.syncer.detach()
        }
    }

    @Test
    fun connect_theFlightComputersAntennaOffsetIsAdopted() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA").withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.fw.configJson = antennaConfigJson(""""antk":0,"antx":0,"anty":0,"antz":0,"antsrc":"fc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(AntennaOffset.UNKNOWN, r.store.activeProfile?.antennaOffset)
        assertTrue(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups())
    }

    /**
     * Connected with the rail off: only the out computer's copy is on offer,
     * so the profile keeps its own; when the flight computer's report lands
     * (the out computer sends the readback again) its offset is adopted, and
     * said so — the camera's late adopt.
     */
    @Test
    fun railOffAtConnect_theFlightComputersAntennaOffsetIsAdoptedWhenItArrives() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA").withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.fw.configJson = antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"oc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset)
        assertFalse(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups())

        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":100,"anty":0,"antz":-50,"antsrc":"fc""""))
        runCurrent()

        assertEquals(AntennaOffset(true, 100, 0, -50), r.store.activeProfile?.antennaOffset,
            "the flight computer's own offset is the rocket's")
        assertTrue(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups())
    }

    /** The same, with the flight computer agreeing with the profile: nothing to say. */
    @Test
    fun railOffAtConnect_aFlightComputerThatAgreesIsNoAdoption() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA").withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.fw.configJson = antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"oc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val before = r.syncer.syncState.value

        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":312,"anty":-25,"antz":4,"antsrc":"fc""""))
        runCurrent()

        assertEquals(true, r.session.rocketConfig.value?.antennaOffsetFromFlightComputer)
        assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset)
        assertFalse(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups())
        assertEquals(before, r.syncer.syncState.value)
    }

    /**
     * Moving the board to another rocket disarms it: the set now bound was
     * not the one the one-shot armed on.  Its new set is read (never read
     * before), the old one keeps its offset.
     */
    @Test
    fun railOffAtConnect_aMoveDisarmsTheLateAntennaAdopt() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA").withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        val first = assertNotNull(r.store.activeId.value)
        r.fw.configJson = antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"oc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val backup = r.store.addRocket("Backup")
        r.store.moveBoard("boardA", backup.id)
        runCurrent()
        assertEquals(r.store.settings(backup.id, "boardA")?.id, r.store.activeId.value)
        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":100,"anty":0,"antz":-50,"antsrc":"fc""""))
        runCurrent()

        assertEquals(AntennaOffset.UNKNOWN, r.store.activeProfile?.antennaOffset)
        assertEquals(AntennaOffset(true, 312, -25, 4),
            r.store.profiles.value.first { it.id == first }.antennaOffset)
        assertFalse(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups())
    }

    /**
     * The user sets the offset after it armed: with the rail off the cmd 81
     * waits in the out computer, and the flight computer's boot report still
     * carries its old value as its own.  That report is not the rocket
     * disagreeing with the phone: the user's value stands, nothing is said,
     * and the one-shot is spent.
     */
    @Test
    fun railOffAtConnect_anOffsetTheUserSetSinceIsNotOverwrittenByTheLateReport() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA").withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.fw.configJson = antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"oc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val before = r.syncer.syncState.value

        val id = assertNotNull(r.store.activeId.value)
        r.store.update(id) { it.withAntennaOffset(AntennaOffset(true, 50, 60, 70)) }
        val sent = r.fw.commandFrames.size
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.ANTENNA_OFFSET)
        runCurrent()
        assertContentEquals(Commands.antennaOffset(true, 50, 60, 70), r.fw.commandFrames.drop(sent).single())

        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"fc""""))
        runCurrent()

        assertEquals(AntennaOffset(true, 10, 20, 30), r.session.rocketConfig.value?.antennaOffset)
        assertEquals(true, r.session.rocketConfig.value?.antennaOffsetFromFlightComputer)
        assertEquals(AntennaOffset(true, 50, 60, 70), r.store.activeProfile?.antennaOffset,
            "the user's offset stands")
        assertFalse(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups())
        assertEquals(before, r.syncer.syncState.value)

        // Spent: a later report of the flight computer's is not adopted either.
        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":100,"anty":0,"antz":-50,"antsrc":"fc""""))
        runCurrent()
        assertEquals(AntennaOffset(true, 50, 60, 70), r.store.activeProfile?.antennaOffset)
        assertFalse(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups())
    }

    /**
     * #1775: the PYRO push never sends a config the rocket would refuse. The
     * Settings screen pushes on every toggle, so a channel switched to
     * altitude before its value is set would send 0 m; held back, the rocket
     * keeps what it holds, and once the value passes the config goes.
     */
    @Test
    fun pyroPush_aConfigTheRocketWouldRefuseIsHeldBack() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA") }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val id = assertNotNull(r.store.activeId.value)
        r.store.update(id) { it.copy(pyro3Enabled = true, pyro3TriggerMode = 1, pyro3TriggerValue = 0f) }
        val sent = r.fw.commandFrames.size
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
        runCurrent()
        assertTrue(r.fw.commandFrames.drop(sent).none { it[0].toInt() == BleCommandId.PYRO_CONFIG })

        r.store.update(id) { it.copy(pyro3TriggerValue = 150f) }
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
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
        val r = rig { it.copy(lastUsedUnitID = "boardA") }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        // Edited after the connect, which took the rocket's channels.
        val id = assertNotNull(r.store.activeId.value)
        r.store.update(id) {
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
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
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
        val r = rig { it.copy(lastUsedUnitID = "boardA") }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val id = assertNotNull(r.store.activeId.value)
        r.store.update(id) {
            it.copy(pyro2Enabled = true, pyro2TriggerMode = 2, pyro2TriggerValue = 0.5f, pyro2MaxTiltDeg = 50)
        }
        val sent = r.fw.commandFrames.size
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
        runCurrent()
        assertTrue(r.fw.commandFrames.drop(sent).none { it[0].toInt() == BleCommandId.PYRO_CONFIG })

        r.store.update(id) { it.copy(pyro2MaxTiltDeg = 45) }
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
        runCurrent()
        assertEquals(1, r.fw.commandFrames.drop(sent).count { it[0].toInt() == BleCommandId.PYRO_CONFIG })

        // A since-launch tilt under the tilt when it fires, or a floor the
        // rocket refuses: held back the same way.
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
            r.store.update(id) { bad(it) }
            val before = r.fw.commandFrames.size
            r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
            runCurrent()
            assertTrue(r.fw.commandFrames.drop(before).none { it[0].toInt() == BleCommandId.PYRO_CONFIG })
            r.store.update(id) {
                it.copy(
                    pyro2MaxTiltEverDeg = 60, pyro2MinHeightM = 15f, pyro2MinClimbMps = 15f,
                    pyro2TriggerValue = 0.5f, pyro2UntilTiltOn = false, pyro2UntilTiltDeg = 10,
                    pyro2UntilMaxDelayS = 10f,
                )
            }
        }
        val before = r.fw.commandFrames.size
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
        runCurrent()
        assertEquals(1, r.fw.commandFrames.drop(before).count { it[0].toInt() == BleCommandId.PYRO_CONFIG })

        // Off, its values are not read: the same refused pair goes (as 0 and 0).
        r.store.update(id) { it.copy(pyro2UntilTiltOn = false, pyro2UntilTiltDeg = 0, pyro2UntilMaxDelayS = 99f) }
        val offBefore = r.fw.commandFrames.size
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
        runCurrent()
        val off = r.fw.commandFrames.drop(offBefore).single { it[0].toInt() == BleCommandId.PYRO_CONFIG }
        assertEquals(List(12) { 0 }, off.drop(65).map { it.toInt() and 0xFF })
        // And on, with a predicted tilt and max delay it takes: sent.
        r.store.update(id) { it.copy(pyro2UntilTiltOn = true, pyro2UntilTiltDeg = 45, pyro2UntilMaxDelayS = 0.5f) }
        val onBefore = r.fw.commandFrames.size
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
        runCurrent()
        val on = r.fw.commandFrames.drop(onBefore).single { it[0].toInt() == BleCommandId.PYRO_CONFIG }
        assertEquals(listOf(0, 45, 0, 0), on.slice(65..68).map { it.toInt() and 0xFF })
        assertEquals(500, (on[71].toInt() and 0xFF) or ((on[72].toInt() and 0xFF) shl 8))
    }

    /** config_pyro's "p<n>t" lands in the profile at connect, with the channel. */
    @Test
    fun connect_adoptsAnAscentChannelsReportedTilt() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA", pyro1MaxTiltDeg = 33) }
        r.fw.configPyroJson =
            """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"p2e":false,"p2m":1,"p2v":100.0,""" +
                """"p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":true,"p4m":2,"p4v":0.75,"p4t":15,""" +
                """"src":"fc","fnv":true}"""
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val p = assertNotNull(r.store.activeProfile)
        assertEquals(3, p.pyro3TriggerMode)
        assertEquals(1.25f, p.pyro3TriggerValue)
        assertEquals(25, p.pyro3MaxTiltDeg)
        assertEquals(2, p.pyro4TriggerMode)
        assertEquals(0.75f, p.pyro4TriggerValue)
        assertEquals(15, p.pyro4MaxTiltDeg)
        // Channel 1 is a recovery channel: no p1t, so the profile keeps its own.
        assertEquals(33, p.pyro1MaxTiltDeg)
        assertTrue("Pyro 3" in r.adoptedGroups() && "Pyro 4" in r.adoptedGroups(), "${r.adoptedGroups()}")
    }

    /**
     * config_pyro_lim, right after config_pyro in the connect burst: the
     * ascent channels' since-launch tilt and floors land in the profile.
     */
    @Test
    fun connect_adoptsTheAscentChannelsReportedLimits() = runTest {
        val r = rig {
            it.copy(
                lastUsedUnitID = "boardA",
                pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
                pyro4Enabled = true, pyro4TriggerMode = 2, pyro4TriggerValue = 0.75f, pyro4MaxTiltDeg = 15,
                pyro1MaxTiltEverDeg = 33,
            )
        }
        // Channels 1 and 2 as the profile has them, so only the limits differ.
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
        // Channel 1 is a recovery channel: the profile keeps its own.
        assertEquals(33, p.pyro1MaxTiltEverDeg)
        assertEquals(listOf("Pyro 3", "Pyro 4"), r.adoptedGroups().filter { it.startsWith("Pyro") })
    }

    /**
     * A config_pyro_lim that comes after the connect-time pass (or on its
     * own) is still taken, by the same rule, and named.
     */
    @Test
    fun aLateConfigPyroLim_isAdoptedWhenItLands() = runTest {
        val r = rig {
            it.copy(
                lastUsedUnitID = "boardA",
                pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
            )
        }
        r.fw.configPyroJson =
            """{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"src":"fc","fnv":true}"""
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertEquals(60, r.store.activeProfile?.pyro3MaxTiltEverDeg)
        assertFalse(r.adoptedGroups().any { it.startsWith("Pyro") }, "${r.adoptedGroups()}")

        r.fw.emitTelemetryJson("""{"type":"config_pyro_lim","p3te":70,"p3h":30.5,"p3c":20.0,"src":"fc"}""")
        runCurrent()
        val p = assertNotNull(r.store.activeProfile)
        assertEquals(70, p.pyro3MaxTiltEverDeg)
        assertEquals(30.5f, p.pyro3MinHeightM)
        assertEquals(20f, p.pyro3MinClimbMps)
        assertTrue("Pyro 3" in r.adoptedGroups(), "${r.adoptedGroups()}")
    }

    /** A late config_pyro_lim never undoes a PYRO send this attach. */
    @Test
    fun aLateConfigPyroLim_leavesAPyroSentThisAttach() = runTest {
        val r = rig {
            it.copy(
                lastUsedUnitID = "boardA",
                pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
            )
        }
        r.fw.configPyroJson =
            """{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"src":"fc","fnv":true}"""
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val id = assertNotNull(r.store.activeId.value)
        r.store.update(id) { it.copy(pyro3MaxTiltEverDeg = 80) }
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
        runCurrent()

        r.fw.emitTelemetryJson("""{"type":"config_pyro_lim","p3te":70,"p3h":30.5,"p3c":20.0,"src":"fc"}""")
        runCurrent()
        val p = assertNotNull(r.store.activeProfile)
        assertEquals(80, p.pyro3MaxTiltEverDeg)
        assertEquals(15f, p.pyro3MinHeightM)
    }

    /**
     * The whole round trip at connect: a cmd-34 frame with delay until on
     * (the encoder), stated back by the fake out computer as the firmware
     * builds config_pyro + config_pyro_lim from it, parsed by the session and
     * adopted into a settings set that had it off.
     */
    @Test
    fun connect_adoptsDelayUntil_fromTheReadbackOfACmd34Frame() = runTest {
        val r = rig {
            it.copy(
                lastUsedUnitID = "boardA",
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
        assertTrue("Pyro 3" in r.adoptedGroups() && "Pyro 4" in r.adoptedGroups(), "${r.adoptedGroups()}")
        // And the set, sent back, is the very frame the rocket holds.
        val sent = r.fw.commandFrames.size
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
        runCurrent()
        val back = r.fw.commandFrames.drop(sent).single { it[0].toInt() == BleCommandId.PYRO_CONFIG }
        assertContentEquals(frame, back)
    }

    /**
     * After a PYRO push, the fake rocket states back what it took (as the
     * flight computer's report does), and the session's readback carries
     * delay until as sent.
     */
    @Test
    fun pyroPush_theRocketsReadbackCarriesDelayUntil() = runTest {
        val r = rig {
            it.copy(
                lastUsedUnitID = "boardA",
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
        r.store.update(id) { it.copy(pyro3UntilTiltOn = true, pyro3UntilTiltDeg = 20, pyro3UntilMaxDelayS = 30f) }
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
        runCurrent()
        val cfg = assertNotNull(r.session.rocketConfig.value)
        assertEquals(20, cfg.pyro3UntilTiltDeg)
        assertEquals(30f, cfg.pyro3UntilMaxDelayS)
        assertEquals(com.tinkerbug.tinkerrocket.protocol.PyroConfigSource.FLIGHT_COMPUTER, cfg.pyroLimitsSource)
        // The next connect's readback says the same.
        assertTrue("\"p3ut\":20,\"p3um\":30.00" in assertNotNull(r.fw.configPyroLimJson))

        // Switched off: the rocket reports 0, and the set keeps its values.
        r.store.update(id) { it.copy(pyro3UntilTiltOn = false) }
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PYRO)
        runCurrent()
        assertEquals(0, r.session.rocketConfig.value?.pyro3UntilTiltDeg)
        val p = assertNotNull(r.store.activeProfile)
        assertEquals(false, p.pyro3UntilTiltOn)
        assertEquals(20, p.pyro3UntilTiltDeg)
        assertEquals(30f, p.pyro3UntilMaxDelayS)
    }

    /** An out computer that predates the ascent modes sends no "p<n>t": nothing changes. */
    @Test
    fun connect_withoutReportedTilts_keepsTheProfiles() = runTest {
        val r = rig {
            it.copy(
                lastUsedUnitID = "boardA", pyro3MaxTiltDeg = 25, pyro4MaxTiltDeg = 15,
                pyro3MaxTiltEverDeg = 70, pyro3MinHeightM = 30.5f, pyro4MinClimbMps = 20f,
            )
        }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val p = assertNotNull(r.store.activeProfile)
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
     * #1775: the whole-profile push with a pyro trigger the rocket would
     * refuse sends everything else and says the deployment settings did not
     * go, instead of Synced.
     */
    @Test
    fun pushProfile_aRefusedPyroConfigIsHeldBackAndSaysSo() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA") }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val id = assertNotNull(r.store.activeId.value)
        r.store.update(id) { it.copy(pyro2Enabled = true, pyro2TriggerMode = 1, pyro2TriggerValue = 0f) }
        val sent = r.fw.commandFrames.size
        r.syncer.pushProfileToRocket()
        runCurrent()
        val frames = r.fw.commandFrames.drop(sent)
        assertTrue(frames.none { it[0].toInt() == BleCommandId.PYRO_CONFIG })
        assertTrue(frames.isNotEmpty(), "everything else still goes")
        advanceTimeBy(ActiveRocketSyncer.SYNCED_DELAY_MS + 100)
        runCurrent()
        assertEquals(
            ActiveRocketSyncer.SyncState.Failed(com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule.notSentText(2)),
            r.syncer.syncState.value,
        )

        r.store.update(id) { it.copy(pyro2TriggerValue = 150f) }
        r.syncer.pushProfileToRocket()
        advanceTimeBy(ActiveRocketSyncer.SYNCED_DELAY_MS + 100)
        runCurrent()
        assertEquals(1, r.fw.commandFrames.drop(sent).count { it[0].toInt() == BleCommandId.PYRO_CONFIG })
        assertEquals(ActiveRocketSyncer.SyncState.Synced, r.syncer.syncState.value)
    }

    /**
     * Send all with the rail off: the cmd 81 carries the profile's offset
     * unchanged, so the profile still holds what the one-shot armed with, but
     * the send is the user's act.  The flight computer's boot report (its old
     * value, as "fc") is not adopted over it.
     */
    @Test
    fun railOffAtConnect_sendAllDisarmsTheLateAntennaAdopt() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA").withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.fw.configJson = antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"oc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val sent = r.fw.commandFrames.size
        r.syncer.pushProfileToRocket()
        runCurrent()
        assertContentEquals(
            Commands.antennaOffset(true, 312, -25, 4),
            r.fw.commandFrames.drop(sent).single { it[0].toInt() == BleCommandId.ANTENNA_OFFSET },
        )
        advanceTimeBy(ActiveRocketSyncer.SYNCED_DELAY_MS)
        runCurrent()

        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"fc""""))
        runCurrent()

        assertEquals(AntennaOffset(true, 10, 20, 30), r.session.rocketConfig.value?.antennaOffset)
        assertEquals(true, r.session.rocketConfig.value?.antennaOffsetFromFlightComputer)
        assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset,
            "the pushed offset stands")
        assertFalse(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups())
    }

    /**
     * The user changes the offset and sets it back before the flight computer
     * reports: the profile holds the offset the one-shot armed with again,
     * but both sends were the user's.  The boot report's old value is not
     * adopted over them.
     */
    @Test
    fun railOffAtConnect_anOffsetChangedAndSetBackIsNotOverwrittenByTheLateReport() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA").withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.fw.configJson = antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"oc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val before = r.syncer.syncState.value

        val id = assertNotNull(r.store.activeId.value)
        val sent = r.fw.commandFrames.size
        for (offset in listOf(AntennaOffset(true, 50, 60, 70), AntennaOffset(true, 312, -25, 4))) {
            r.store.update(id) { it.withAntennaOffset(offset) }
            r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.ANTENNA_OFFSET)
            runCurrent()
        }
        assertEquals(listOf(81, 81), r.sentCommandIds().drop(sent))

        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"fc""""))
        runCurrent()

        assertEquals(true, r.session.rocketConfig.value?.antennaOffsetFromFlightComputer)
        assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset,
            "the user's offset stands")
        assertFalse(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups())
        assertEquals(before, r.syncer.syncState.value)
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
                """"gcd":0,"gtm":0,"gte":0.0,"gtn":0.0,"gta":0.0,"gkp":0.00,"gkd":0.00,"glw":0}""",
        )
        tilt?.let { fw.emitTelemetryJson(it) }
        fw.emitTelemetryJson("""{"type":"config_roll","n":0,"wp":[]}""")
    }

    /**
     * The same user edit, with the report groups also missing at connect (the
     * out computer's normal boot state): the extras re-adopt is armed beside
     * the antenna's.  When the rail comes up the flight computer's boot report
     * (its old offset, as "fc") lands, then the report groups, which carry it
     * along; the extras re-adopt takes those groups but never the antenna.
     * The user's value stands.
     */
    @Test
    fun railOffAtConnect_theExtrasReAdoptDoesNotOverwriteAnOffsetTheUserSetSince() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA").withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.fw.configJson = antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"oc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertEquals(true, r.session.rocketConfig.value?.configReportGroupsMissing, "no report groups at connect")
        assertEquals(0, r.store.activeProfile?.servoBias2)

        val id = assertNotNull(r.store.activeId.value)
        r.store.update(id) { it.withAntennaOffset(AntennaOffset(true, 50, 60, 70)) }
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.ANTENNA_OFFSET)
        runCurrent()

        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"fc""""))
        runCurrent()
        r.emitConfigReport(servoBias2 = 40)
        runCurrent()

        val cfg = assertNotNull(r.session.rocketConfig.value)
        assertFalse(cfg.configReportGroupsMissing)
        assertEquals(AntennaOffset(true, 10, 20, 30), cfg.antennaOffset)
        assertEquals(true, cfg.antennaOffsetFromFlightComputer)
        assertEquals(40, r.store.activeProfile?.servoBias2, "the extras re-adopt ran")
        assertEquals(AntennaOffset(true, 50, 60, 70), r.store.activeProfile?.antennaOffset,
            "the user's offset stands")
        assertFalse(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups())
    }

    /**
     * The extras re-adopt still takes the other groups, and adds what it
     * changed to what was already said: here the late antenna adopt's
     * "GNSS antenna offset", which it used to replace.
     */
    @Test
    fun railOffAtConnect_theExtrasReAdoptTakesTheOtherGroups_andAddsToTheAdoptedSet() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA").withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.fw.configJson = antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"oc"""")
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":100,"anty":0,"antz":-50,"antsrc":"fc""""))
        runCurrent()
        val said = r.adoptedGroups()
        assertTrue(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in said)

        r.emitConfigReport(servoBias2 = 40)
        runCurrent()

        assertEquals(40, r.store.activeProfile?.servoBias2)
        assertEquals(AntennaOffset(true, 100, 0, -50), r.store.activeProfile?.antennaOffset)
        val groups = r.adoptedGroups()
        assertEquals(said, groups.take(said.size), "what was said stands: $groups")
        assertTrue(ActiveRocketSyncer.GROUP_SERVO_TRIM_24 in groups, "$groups")
        assertEquals(groups.distinct(), groups)
    }

    /**
     * The extras re-adopt never takes the antenna, even when the late antenna
     * adopt never armed: here the connect-time readback lacks the setting (a
     * lost frame), so nothing armed it, and the readback the report groups
     * carry along holds the flight computer's offset.  The profile keeps its
     * own; the other groups are adopted.
     */
    @Test
    fun theExtrasReAdoptNeverTakesTheAntenna_evenWhenTheLateAntennaAdoptNeverArmed() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA").withAntennaOffset(AntennaOffset(true, 312, -25, 4)) }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val atConnect = assertNotNull(r.session.rocketConfig.value)
        assertNull(atConnect.antennaOffset, "no antenna at connect: the late antenna adopt is not armed")
        assertTrue(atConnect.configReportGroupsMissing, "no report groups at connect")

        r.fw.emitTelemetryJson(antennaConfigJson(""""antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"fc""""))
        runCurrent()
        r.emitConfigReport(servoBias2 = 40)
        runCurrent()

        val cfg = assertNotNull(r.session.rocketConfig.value)
        assertFalse(cfg.configReportGroupsMissing)
        assertEquals(AntennaOffset(true, 10, 20, 30), cfg.antennaOffset)
        assertEquals(true, cfg.antennaOffsetFromFlightComputer)
        assertEquals(40, r.store.activeProfile?.servoBias2, "the extras re-adopt ran")
        assertEquals(AntennaOffset(true, 312, -25, 4), r.store.activeProfile?.antennaOffset)
        assertFalse(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adoptedGroups())
    }

    @Test
    fun pushGroup_antennaOffset_doesNotInventTheSettingOnOlderFirmware() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA") }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertNotNull(r.session.rocketConfig.value)

        val id = assertNotNull(r.store.activeId.value)
        r.store.update(id) { it.withAntennaOffset(AntennaOffset(true, 10, 20, 30)) }
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.ANTENNA_OFFSET)
        runCurrent()

        assertTrue(81 in r.sentCommandIds(), "an out computer without cmd 81 ignores it")
        assertNull(r.session.rocketConfig.value?.antennaOffset)
    }

    /**
     * A board in no rocket waits: nothing is read into a set, nothing is
     * sent, no set is made, until the user puts it in one — then the connect
     * goes on from finding its rocket (step 3).
     */
    @Test
    fun aBoardInNoRocket_waits_thenGoesOnWhenPutInOne() = runTest {
        val r = rig(makeProfile = false)
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        val waiting = assertIs<ActiveRocketSyncer.SyncState.NeedsRocket>(r.syncer.syncState.value)
        assertEquals("boardA", waiting.unitId)
        assertEquals("Atlas", waiting.boardName)
        assertNull(r.syncer.boundSettingsId.value)
        assertTrue(r.store.profiles.value.isEmpty(), "no set is made for it")
        assertNull(r.store.activeProfile)
        val sent = r.sentCommandIds().toSet()
        for (cmd in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 34, 55, 62)) {
            assertTrue(cmd !in sent, "cmd $cmd sent to a board in no rocket")
        }
        // The one 61 and 63 are the session's connect-time calibration read
        // (#1629); the syncer's own reads wait with everything else.
        assertEquals(1, r.sentCommandIds().count { it == 61 })
        assertEquals(1, r.sentCommandIds().count { it == 63 })
        r.syncer.pushProfileToRocket()
        r.syncer.pushGroup(ActiveRocketSyncer.ConfigGroup.PID)
        runCurrent()
        assertTrue(r.sentCommandIds().none { it == 13 || it == 12 }, "nothing of anybody's is sent")

        // The setup sheet's choice: a new rocket.
        val rocket = r.store.addRocket("Atlas")
        r.store.moveBoard("boardA", rocket.id)
        runCurrent()

        val set = assertNotNull(r.store.settings(rocket.id, "boardA"))
        assertEquals(set.id, r.store.activeId.value)
        assertEquals(set.id, r.syncer.boundSettingsId.value)
        assertEquals(0.08f, r.store.activeProfile?.pidKp, "read from the board")
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.syncer.syncState.value)
        assertTrue(r.sentCommandIds().none { it == 13 }, "a new set is read, not sent")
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
        assertEquals(before, r.fw.commandFrames.size, "no profile writes to a BS")
    }

    @Test
    fun calOnAnotherBoard_warnsInsteadOfPushing() = runTest {
        // Bound to this board (#915) so it is the profile the connect reconciles;
        // its cal, though, was captured on a different one.
        val r = rig(
            mutate = {
                it.copy(
                    lastUsedUnitID = "boardA",
                    magCal = MagCalData(1, 2, 3, 48f, 3f, "OTHERBOARD", 0),
                )
            },
        )
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val adv = assertIs<ActiveRocketSyncer.CalAdvisory.BoardMismatch>(r.syncer.magCalAdvisory.value)
        assertEquals("OTHERBOARD", adv.savedOn)
        assertEquals("boardA", adv.current)
        // Mismatch → no cmd 55 apply, and no cmd 61 read of the syncer's own:
        // the one 61 is the session's connect-time calibration read (#1629).
        assertTrue(55 !in r.sentCommandIds())
        assertEquals(1, r.sentCommandIds().count { it == 61 })
    }

    @Test
    fun rocketAppliedCal_offersImport() = runTest {
        // Bound profile with no cal → connect-time READ.
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA") })
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        assertTrue(61 in r.sentCommandIds(), "mag-cal READ sent")

        // The rocket answers: cal APPLIED → advisory offers import.
        r.fw.emitFileOpsFrame(
            byteArrayOf(0xCA.toByte()) + r.fw.magCalStatusFrame(subType = 3).drop(1).toByteArray(),
        )
        runCurrent()
        assertIs<ActiveRocketSyncer.CalAdvisory.RocketHasUnsavedCal>(r.syncer.magCalAdvisory.value)
    }

    /**
     * The import stores the cal tagged with the connected board's id — that
     * tag is what lets the syncer re-apply it, and only it, next connect.
     */
    @Test
    fun import_tagsTheCalWithTheBoardId() = runTest {
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA") })
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        r.fw.emitFileOpsFrame(r.fw.magCalStatusFrame(subType = 3))
        runCurrent()
        r.syncer.importRocketCalIntoActiveProfile(nowMs = 7)
        runCurrent()

        val cal = assertNotNull(r.store.activeProfile?.magCal)
        assertEquals("boardA", cal.calibratedOnUnitID)
        assertEquals(7, cal.calibratedAtMs)
        assertIs<ActiveRocketSyncer.CalAdvisory.None>(r.syncer.magCalAdvisory.value)
    }

    /**
     * Item 45: the same import BEFORE the identity readback lands must store
     * nothing.  A cal tagged "" is permanently poisonous — no real board id is
     * empty, so magCalSyncAction would take WarnMismatch every connect from
     * then on and never push it.  iOS refuses the same way
     * (MagCalView.swift:110).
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
        r.syncer.importRocketCalIntoActiveProfile(nowMs = 7)
        runCurrent()
        assertNull(r.store.activeProfile?.magCal, "no cal may be stored without a board id")

        // The late identity readback: the very same import now has to work.
        r.fw.emitTelemetryJson(
            """{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R"}""",
        )
        runCurrent()
        r.syncer.importRocketCalIntoActiveProfile(nowMs = 9)
        runCurrent()
        assertEquals("boardA", r.store.activeProfile?.magCal?.calibratedOnUnitID)
    }

    /**
     * #1059: the SENSOR cal has the same import as the mag cal now. Android
     * had only the mag half, so the card said "the rocket has a calibration
     * this profile doesn't (run calibration to save one)" with no Import
     * button and no way to run one.
     */
    @Test
    fun sensorCalImport_tagsTheCalWithTheBoardId() = runTest {
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA") })
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        r.fw.emitFileOpsFrame(
            r.fw.sensorCalStatusFrame(gyroX = 11, gyroY = -22, gyroZ = 33, hgZ = 9.75f),
        )
        runCurrent()
        r.syncer.importRocketSensorCalIntoActiveProfile(nowMs = 7)
        runCurrent()
        val cal = assertNotNull(r.store.activeProfile?.sensorCal)
        assertEquals(11, cal.gyroX)
        assertEquals(-22, cal.gyroY)
        assertEquals(9.75f, cal.hgZ)
        assertEquals("boardA", cal.calibratedOnUnitID)
        assertEquals(7, cal.calibratedAtMs)
        assertIs<ActiveRocketSyncer.CalAdvisory.None>(r.syncer.sensorCalAdvisory.value)
    }

    /**
     * #1629: a confirmed high-g save on the six-face screen hands its bias to
     * the active profile's sensor cal when that cal is this board's — else the
     * connect-time push would put the older bias back under the new alignment
     * — and to nothing else.
     */
    @Test
    fun aHighGSave_givesThisBoardsSensorCalTheNewBias_andNoOtherBoards() = runTest {
        val cal = SensorCalData(
            gyroX = 3, gyroY = -2, gyroZ = 1, hgX = -0.65f, hgY = -0.57f, hgZ = 0.91f,
            calibratedOnUnitID = "boardA", calibratedAtMs = 5,
        )
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA", sensorCal = cal) })
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        r.syncer.adoptHighGBias("boardA", listOf(-0.6512f, 1.48f, -0.3127f))
        runCurrent()
        val got = assertNotNull(r.store.activeProfile?.sensorCal)
        assertEquals(listOf(-0.6512f, 1.48f, -0.3127f), listOf(got.hgX, got.hgY, got.hgZ))
        assertEquals(cal.copy(hgX = got.hgX, hgY = got.hgY, hgZ = got.hgZ), got, "the gyro and the tag stay")

        // Another board's save leaves this board's cal alone.
        r.syncer.adoptHighGBias("boardB", listOf(0f, 0f, 0f))
        runCurrent()
        assertEquals(got, r.store.activeProfile?.sensorCal)
    }

    @Test
    fun sensorCalImport_refusesAnInvalidCalAndAnEmptyBoardId() = runTest {
        // An invalid cal is not a cal; and a cal tagged "" would take
        // WarnMismatch on every later connect (the mag twin above).
        val r = rig(identityJson = null)
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(valid = false, gyroX = 1))
        runCurrent()
        r.syncer.importRocketSensorCalIntoActiveProfile(nowMs = 7)
        runCurrent()
        assertNull(r.store.activeProfile?.sensorCal, "invalid: nothing stored")
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(gyroX = 5))
        runCurrent()
        r.syncer.importRocketSensorCalIntoActiveProfile(nowMs = 8)
        runCurrent()
        assertNull(r.store.activeProfile?.sensorCal, "valid but no board id yet: still nothing")
        r.fw.emitTelemetryJson(
            """{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R"}""",
        )
        runCurrent()
        r.syncer.importRocketSensorCalIntoActiveProfile(nowMs = 9)
        runCurrent()
        assertEquals("boardA", r.store.activeProfile?.sensorCal?.calibratedOnUnitID)
    }

    /**
     * #1059 second half: the on-pad RUN.  cmd 21 goes out, the FC's ~10 s
     * window ends in a SENSOR_CAL_STATUS frame, and that frame lands in the
     * active profile board-tagged — iOS's pendingCalSnapshot flow, keyed on
     * the frame instead of a blind 12 s timer.
     */
    @Test
    fun onPadSensorCal_sendsCmd21AndSnapshotsTheAnswer() = runTest {
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA") })
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val before = r.fw.commandFrames.size
        val run = async { r.syncer.runOnPadSensorCal { currentTime } }
        runCurrent()
        assertEquals(before + 1, r.fw.commandFrames.size, "exactly one frame on the way in")
        assertEquals(BleCommandId.SENSOR_CAL_RUN, r.fw.commandFrames.last()[0].toInt())
        assertNull(r.store.activeProfile?.sensorCal, "nothing saved before the answer")

        advanceTimeBy(10_000)
        r.fw.emitFileOpsFrame(
            r.fw.sensorCalStatusFrame(gyroX = 11, gyroY = -22, gyroZ = 33, hgZ = 9.75f),
        )
        runCurrent()
        val result = assertIs<ActiveRocketSyncer.SensorCalRun.Answered>(run.await())
        assertTrue(result.ranWindow, "10 s is a window")
        assertTrue(result.saved)
        assertEquals(10_000, result.elapsedMs)
        val cal = assertNotNull(r.store.activeProfile?.sensorCal)
        assertEquals(11, cal.gyroX)
        assertEquals(-22, cal.gyroY)
        assertEquals(9.75f, cal.hgZ)
        assertEquals("boardA", cal.calibratedOnUnitID)
        assertIs<ActiveRocketSyncer.CalAdvisory.None>(r.syncer.sensorCalAdvisory.value)
    }

    @Test
    fun onPadSensorCal_aRefusalComesBackAtOnceAndIsNotARun() = runTest {
        // The FC re-publishes the calibration it already holds, unchanged,
        // the moment it refuses (launch detected / INFLIGHT / LANDED / window
        // already open).  The frame has no failure field, so the elapsed time
        // is the only tell — and a StateFlow would have swallowed the equal
        // value entirely, which is why the session carries every frame.
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA") })
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        // The rocket's stored cal as read at connect (cmd 63's answer).
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(gyroX = 5))
        runCurrent()
        assertIs<ActiveRocketSyncer.CalAdvisory.RocketHasUnsavedCal>(r.syncer.sensorCalAdvisory.value)

        val run = async { r.syncer.runOnPadSensorCal { currentTime } }
        runCurrent()
        advanceTimeBy(300)
        r.fw.emitFileOpsFrame(r.fw.sensorCalStatusFrame(gyroX = 5))   // byte-identical re-publish
        runCurrent()
        val result = assertIs<ActiveRocketSyncer.SensorCalRun.Answered>(run.await())
        assertFalse(result.ranWindow, "300 ms cannot have measured anything")
        assertEquals(300, result.elapsedMs)
        // What the rocket holds is still the calibration it is flying on, so
        // keeping it is right — and the advisory that offered the import is
        // cleared, not re-raised by the answer.
        assertTrue(result.saved)
        assertEquals(5, r.store.activeProfile?.sensorCal?.gyroX)
        assertIs<ActiveRocketSyncer.CalAdvisory.None>(r.syncer.sensorCalAdvisory.value)
    }

    @Test
    fun onPadSensorCal_noAnswerTimesOutAndLeavesTheProfileAlone() = runTest {
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA") })
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val run = async { r.syncer.runOnPadSensorCal { currentTime } }
        runCurrent()
        advanceTimeBy(ActiveRocketSyncer.SENSOR_CAL_RUN_TIMEOUT_MS + 1)
        runCurrent()
        assertIs<ActiveRocketSyncer.SensorCalRun.NoAnswer>(run.await())
        assertNull(r.store.activeProfile?.sensorCal)
    }

    @Test
    fun onPadSensorCal_anAnswerBeforeTheBoardIdIsKeptOnTheRocketButNotSaved() = runTest {
        // Same guard as the import: a cal tagged "" would take WarnMismatch on
        // every later connect.  The run reports it so the screen can say why.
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
        assertNull(r.store.activeProfile?.sensorCal)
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
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA") })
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
        val cal = assertNotNull(r.store.activeProfile?.sensorCal)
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
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA") })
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
        assertEquals(7, r.store.activeProfile?.sensorCal?.gyroX)
    }

    /** A rocket whose first 0xD0 answers the 75 itself is new firmware too. */
    @Test
    fun padCal_a0xD0InsideTheProbeKeepsCmd75() = runTest {
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA") })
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
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA") })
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
        val r = rig(mutate = { it.copy(lastUsedUnitID = "boardA") })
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
        assertNull(r.store.activeProfile?.sensorCal)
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
     * Moving the connected board back to a rocket it flew in re-binds it there
     * and sends that rocket's settings for it (the board still holds the
     * rocket it just left).  #915 kept "a profile switch pushes" as the one
     * explicit act; the move is that act now.
     */
    @Test
    fun aMoveWhileAttached_rebinds_andSendsTheSetItHadThere() = runTest {
        val r = rig { it.copy(lastUsedUnitID = "boardA") }
        val first = assertNotNull(r.store.activeProfile)
        val earlier = r.store.addRocket("Earlier")
        val there = assertNotNull(r.store.addBoard("boardA", earlier.id))
        r.store.update(there.id) { it.copy(pidKp = 0.5f, boardReadAtMs = 0L) }
        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()
        val afterFirst = r.fw.commandFrames.size

        r.store.moveBoard("boardA", earlier.id)
        runCurrent()

        assertEquals(there.id, r.store.activeId.value)
        assertEquals(there.id, r.syncer.boundSettingsId.value)
        val sent = r.sentCommandIds().drop(afterFirst).toSet()
        for (cmd in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 34)) {
            assertTrue(cmd in sent, "cmd $cmd missing from the move's send (sent: $sent)")
        }
        assertEquals(0.5f, r.store.activeProfile?.pidKp, "the set it had there stands")
        assertEquals(ActiveRocketSyncer.ConfigGroup.entries, r.syncer.sentOfflineGroups.value)
        assertTrue(r.store.activeProfile!!.pendingGroups.isEmpty(), "nothing owed after the send")
        assertEquals(first.id, r.store.settings(first.rocketId!!, "boardA")?.id, "the old set stays")
    }

    // ── #915: the precedence rule (pure) ─────────────────────────────────

    /**
     * A readback whose values all match RocketProfile's factory defaults, so
     * a test only has to state the field it cares about.
     */
    private fun matchingConfig(): com.tinkerbug.tinkerrocket.protocol.RocketConfig {
        val p = RocketProfile.makeDefault("x", nowMs = 0)
        return com.tinkerbug.tinkerrocket.protocol.RocketConfig(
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
            cameraSource = com.tinkerbug.tinkerrocket.protocol.CameraTypeSource.FLIGHT_COMPUTER,
            imuOrientSetting = p.imuOrientSetting, imuRateHz = p.imuRateHz,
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
        assertEquals(emptyList(), ActiveRocketSyncer.adopt(p, matchingConfig()).changed)
    }

    @Test
    fun rocketValue_overwritesTheProfile() {
        val p = RocketProfile.makeDefault("Rolly Polly", 0).copy(pidKp = 0.30f)
        val r = ActiveRocketSyncer.adopt(p, matchingConfig().copy(pidKp = 0.12f))
        assertEquals(listOf(ActiveRocketSyncer.GROUP_PID_GAINS), r.changed)
        assertEquals(0.12f, r.profile.pidKp)
    }

    /** takeAntenna = false: the extras re-adopt's call, every time. */
    @Test
    fun withoutTheAntenna_theProfileKeepsItsOffset_andItIsNotNamed() {
        val p = RocketProfile.makeDefault("Goblin", 0).withAntennaOffset(AntennaOffset(true, 50, 60, 70))
        val cfg = matchingConfig().copy(
            antennaOffset = AntennaOffset(true, 10, 20, 30),
            antennaOffsetFromFlightComputer = true,
        )

        val taken = ActiveRocketSyncer.adopt(p, cfg)
        assertEquals(listOf(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET), taken.changed)
        assertEquals(AntennaOffset(true, 10, 20, 30), taken.profile.antennaOffset)

        val kept = ActiveRocketSyncer.adopt(p, cfg, takeAntenna = false)
        assertEquals(emptyList(), kept.changed)
        assertEquals(AntennaOffset(true, 50, 60, 70), kept.profile.antennaOffset)
    }

    /**
     * The whole point of #915: the rocket the phone connected to must come
     * away flying what it already had, and the profile must say so.
     */
    @Test
    fun anotherAirframesOrientation_doesNotSurvive() {
        val p = RocketProfile.makeDefault("Wrong airframe", 0).copy(imuOrientSetting = 7)
        val r = ActiveRocketSyncer.adopt(p, matchingConfig().copy(imuOrientSetting = 0xFF))
        assertEquals(listOf(ActiveRocketSyncer.GROUP_IMU_ORIENTATION), r.changed)
        assertEquals(0xFF, r.profile.imuOrientSetting)
    }

    /** Wire rounding must not manufacture a diff on every single connect. */
    @Test
    fun wireRounding_isNotADifference() {
        val p = RocketProfile.makeDefault("x", 0)
            .copy(pidKp = 0.120004f, kpAngle = 2.001f, pyro2TriggerValue = 100.04f)
        assertEquals(emptyList(), ActiveRocketSyncer.adopt(p, matchingConfig()).changed)
    }

    /**
     * #253 sentinels mean "the firmware is on its own default", and
     * RocketConfig then holds the APP's defaults — adopting those would
     * overwrite a deliberately-tuned profile with a number nobody chose.
     */
    @Test
    fun unreportedRollGains_areLeftAlone() {
        val p = RocketProfile.makeDefault("x", 0).copy(rateCapDps = 120f, kpAngle = 5f)
        val r = ActiveRocketSyncer.adopt(p, matchingConfig().copy(rollGainsReported = false))
        assertEquals(emptyList(), r.changed)
        assertEquals(120f, r.profile.rateCapDps)
        assertEquals(5f, r.profile.kpAngle)
    }

    @Test
    fun theRocketsGnssLogSetting_isAdopted() {
        val p = RocketProfile.makeDefault("x", 0)
        val r = ActiveRocketSyncer.adopt(
            p, matchingConfig().copy(gnssLogSetting = RocketProfile.GNSS_LOG_REDUCED),
        )
        assertEquals(listOf(ActiveRocketSyncer.GROUP_GNSS_LOG), r.changed)
        assertEquals(RocketProfile.GNSS_LOG_REDUCED, r.profile.gnssLogSetting)
        // Firmware without the setting leaves the profile's value alone.
        val kept = ActiveRocketSyncer.adopt(r.profile, matchingConfig().copy(gnssLogSetting = null))
        assertEquals(emptyList(), kept.changed)
        assertEquals(RocketProfile.GNSS_LOG_REDUCED, kept.profile.gnssLogSetting)
    }

    /** A readback carrying [offset] as the flight computer's own report. */
    private fun fcAntenna(offset: AntennaOffset?) =
        matchingConfig().copy(antennaOffset = offset, antennaOffsetFromFlightComputer = offset != null)

    @Test
    fun theRocketsAntennaOffset_isAdopted() {
        val p = RocketProfile.makeDefault("x", 0)
        val r = ActiveRocketSyncer.adopt(p, fcAntenna(AntennaOffset(true, 312, -25, 4)))
        assertEquals(listOf(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET), r.changed)
        assertEquals(AntennaOffset(true, 312, -25, 4), r.profile.antennaOffset)
        // The same value again is not a change.
        val same = ActiveRocketSyncer.adopt(r.profile, fcAntenna(AntennaOffset(true, 312, -25, 4)))
        assertEquals(emptyList(), same.changed)
        // Firmware without the setting leaves the profile's value alone.
        val kept = ActiveRocketSyncer.adopt(r.profile, fcAntenna(null))
        assertEquals(emptyList(), kept.changed)
        assertEquals(AntennaOffset(true, 312, -25, 4), kept.profile.antennaOffset)
        // The rocket's Unknown is adopted too, and stores zeros.
        val unknown = ActiveRocketSyncer.adopt(r.profile, fcAntenna(AntennaOffset.UNKNOWN))
        assertEquals(listOf(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET), unknown.changed)
        assertFalse(unknown.profile.antennaOffsetKnown)
        assertEquals(0, unknown.profile.antennaXMm)
    }

    /**
     * Only the flight computer's own report ("antsrc":"fc"). The out
     * computer's copy of the last cmd 81 it relayed — the rail off, or a
     * flight computer too old to report it — is not adopted, whatever it
     * holds.
     */
    @Test
    fun theOutComputersAntennaOffset_isNotAdopted() {
        val p = RocketProfile.makeDefault("x", 0).withAntennaOffset(AntennaOffset(true, 312, -25, 4))
        for (copy in listOf(AntennaOffset.UNKNOWN, AntennaOffset(true, 10, 20, 30))) {
            val r = ActiveRocketSyncer.adopt(
                p, matchingConfig().copy(antennaOffset = copy, antennaOffsetFromFlightComputer = false),
            )
            assertEquals(emptyList(), r.changed, "$copy")
            assertEquals(AntennaOffset(true, 312, -25, 4), r.profile.antennaOffset, "$copy")
        }
    }

    /** Firmware too old to report a field leaves the profile's value alone. */
    @Test
    fun fieldsThisFirmwareNeverReports_areKept() {
        val p = RocketProfile.makeDefault("x", 0).copy(imuOrientSetting = 7, imuRateHz = 1920)
        val r = ActiveRocketSyncer.adopt(
            p, matchingConfig().copy(imuOrientSetting = null, imuRateHz = null),
        )
        assertEquals(emptyList(), r.changed)
        assertEquals(7, r.profile.imuOrientSetting)
        assertEquals(1920, r.profile.imuRateHz)
    }

    /** Adoption may not silently reset what it cannot see. */
    @Test
    fun unreportedGroups_surviveAdoption() {
        val p = RocketProfile.makeDefault("x", 0).copy(
            servoBias2 = 40, finTravelDeg = 90f, finRingMode = 1,
            pnNavGain = 9f,
            rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 90f)),
        )
        val r = ActiveRocketSyncer.adopt(p, matchingConfig())
        assertEquals(40, r.profile.servoBias2)
        assertEquals(90f, r.profile.finTravelDeg)
        assertEquals(1, r.profile.finRingMode)
        assertEquals(9f, r.profile.pnNavGain)
        assertEquals(1, r.profile.rollWaypoints.size)
    }

    @Test
    fun eachPyroChannel_isNamedSeparately() {
        val p = RocketProfile.makeDefault("x", 0)
        val cfg = matchingConfig().copy(
            pyro1Enabled = !p.pyro1Enabled,
            pyro3TriggerValue = p.pyro3TriggerValue + 50f,
        )
        val r = ActiveRocketSyncer.adopt(p, cfg)
        assertEquals(listOf("Pyro 1", "Pyro 3"), r.changed)
    }

    /** "p<n>t" reported: adopted, and the channel named; not reported: left alone. */
    @Test
    fun pyroTilt_isAdoptedWhenReported_andLeftAloneWhenNot() {
        val p = RocketProfile.makeDefault("x", 0).copy(pyro3MaxTiltDeg = 33)
        val kept = ActiveRocketSyncer.adopt(p, matchingConfig())
        assertEquals(emptyList(), kept.changed)
        assertEquals(33, kept.profile.pyro3MaxTiltDeg)

        val staging = p.copy(pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f)
        val cfg = matchingConfig().copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 25,
        )
        val taken = ActiveRocketSyncer.adopt(staging, cfg)
        assertEquals(listOf("Pyro 3"), taken.changed)
        assertEquals(25, taken.profile.pyro3MaxTiltDeg)
        // Agreeing: no change.
        assertEquals(emptyList(), ActiveRocketSyncer.adopt(taken.profile, cfg).changed)
        // Kept for a group sent this attach.
        val held = ActiveRocketSyncer.adopt(staging, cfg, keep = setOf(ActiveRocketSyncer.ConfigGroup.PYRO))
        assertEquals(emptyList(), held.changed)
        assertEquals(33, held.profile.pyro3MaxTiltDeg)
    }

    /**
     * "p<n>te", "p<n>h", "p<n>c" (config_pyro_lim): adopted for a channel the
     * rocket has in an ascent mode that reports them; the profile keeps its
     * own when they are absent or the channel is a recovery one.
     */
    @Test
    fun pyroLimits_areAdoptedForAnAscentChannelThatReportsThem() {
        val p = RocketProfile.makeDefault("x", 0).copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f,
            pyro3MaxTiltEverDeg = 50, pyro3MinHeightM = 20f, pyro3MinClimbMps = 25f,
            pyro1MaxTiltEverDeg = 33, pyro1MinHeightM = 40f,
        )
        val staging = matchingConfig().copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 20,
        )
        // Not reported (older firmware, or no config_pyro_lim yet): kept.
        val kept = ActiveRocketSyncer.adopt(p, staging)
        assertEquals(emptyList(), kept.changed)
        assertEquals(50, kept.profile.pyro3MaxTiltEverDeg)
        assertEquals(20f, kept.profile.pyro3MinHeightM)
        assertEquals(25f, kept.profile.pyro3MinClimbMps)

        // Reported for the ascent channel: taken, and the channel named.
        val reported = staging.copy(
            pyro3MaxTiltEverDeg = 70, pyro3MinHeightM = 152.4f, pyro3MinClimbMps = 45.7f,
            pyroLimitsSource = com.tinkerbug.tinkerrocket.protocol.PyroConfigSource.FLIGHT_COMPUTER,
            // Channel 1 is a recovery channel: whatever is held for it is not read.
            pyro1MaxTiltEverDeg = 80, pyro1MinHeightM = 99f,
        )
        val taken = ActiveRocketSyncer.adopt(p, reported)
        assertEquals(listOf("Pyro 3"), taken.changed)
        assertEquals(70, taken.profile.pyro3MaxTiltEverDeg)
        assertEquals(152.4f, taken.profile.pyro3MinHeightM)
        assertEquals(45.7f, taken.profile.pyro3MinClimbMps)
        assertEquals(33, taken.profile.pyro1MaxTiltEverDeg)
        assertEquals(40f, taken.profile.pyro1MinHeightM)
        // Agreeing: no change.
        assertEquals(emptyList(), ActiveRocketSyncer.adopt(taken.profile, reported).changed)
        // Each alone names the channel.
        assertEquals(listOf("Pyro 3"), ActiveRocketSyncer.adopt(p, staging.copy(pyro3MaxTiltEverDeg = 70)).changed)
        assertEquals(listOf("Pyro 3"), ActiveRocketSyncer.adopt(p, staging.copy(pyro3MinHeightM = 30f)).changed)
        assertEquals(listOf("Pyro 3"), ActiveRocketSyncer.adopt(p, staging.copy(pyro3MinClimbMps = 30f)).changed)
        // Kept for a group sent this attach.
        val held = ActiveRocketSyncer.adopt(p, reported, keep = setOf(ActiveRocketSyncer.ConfigGroup.PYRO))
        assertEquals(emptyList(), held.changed)
        assertEquals(50, held.profile.pyro3MaxTiltEverDeg)
    }

    /**
     * The floors cross the wire at 1 decimal: one that agrees there keeps the
     * profile's own value (15 m entered as 49 ft is 14.935 m, read back 14.9).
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
        )
        val same = ActiveRocketSyncer.adopt(p, cfg)
        assertEquals(emptyList(), same.changed)
        assertEquals(14.935f, same.profile.pyro4MinHeightM)
        assertEquals(15.04f, same.profile.pyro4MinClimbMps)
        val moved = ActiveRocketSyncer.adopt(p, cfg.copy(pyro4MinHeightM = 15.1f))
        assertEquals(listOf("Pyro 4"), moved.changed)
        assertEquals(15.1f, moved.profile.pyro4MinHeightM)
    }

    /**
     * Delay until ("p<n>ut", "p<n>um", config_pyro_lim) by the same rule:
     * taken for a channel the rocket has in an ascent mode that reports it;
     * "p<n>ut" 0 turns it off and keeps the profile's values; the max delay
     * is compared at its 2 decimals.
     */
    @Test
    fun pyroDelayUntil_isAdoptedForAnAscentChannelThatReportsIt() {
        val p = RocketProfile.makeDefault("x", 0).copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f,
            pyro3UntilTiltOn = false, pyro3UntilTiltDeg = 8, pyro3UntilMaxDelayS = 20f,
            pyro1UntilTiltOn = true, pyro1UntilTiltDeg = 5, pyro1UntilMaxDelayS = 7f,
        )
        val staging = matchingConfig().copy(
            pyro3Enabled = true, pyro3TriggerMode = 3, pyro3TriggerValue = 1.25f, pyro3MaxTiltDeg = 20,
        )
        // Not reported (older firmware, or no config_pyro_lim yet): kept.
        val kept = ActiveRocketSyncer.adopt(p, staging)
        assertEquals(emptyList(), kept.changed)
        assertEquals(false, kept.profile.pyro3UntilTiltOn)
        assertEquals(8, kept.profile.pyro3UntilTiltDeg)
        assertEquals(20f, kept.profile.pyro3UntilMaxDelayS)

        // Reported on: taken, and the channel named.
        val on = staging.copy(
            pyro3UntilTiltDeg = 12, pyro3UntilMaxDelayS = 15f,
            pyroLimitsSource = com.tinkerbug.tinkerrocket.protocol.PyroConfigSource.FLIGHT_COMPUTER,
            // Channel 1 is a recovery channel: whatever is held for it is not read.
            pyro1UntilTiltDeg = 0, pyro1UntilMaxDelayS = 0f,
        )
        val taken = ActiveRocketSyncer.adopt(p, on)
        assertEquals(listOf("Pyro 3"), taken.changed)
        assertEquals(true, taken.profile.pyro3UntilTiltOn)
        assertEquals(12, taken.profile.pyro3UntilTiltDeg)
        assertEquals(15f, taken.profile.pyro3UntilMaxDelayS)
        assertEquals(true, taken.profile.pyro1UntilTiltOn)
        assertEquals(5, taken.profile.pyro1UntilTiltDeg)
        assertEquals(7f, taken.profile.pyro1UntilMaxDelayS)
        // Agreeing: no change; the max delay at 2 decimals.
        assertEquals(emptyList(), ActiveRocketSyncer.adopt(taken.profile, on).changed)
        val close = taken.profile.copy(pyro3UntilMaxDelayS = 15.004f)
        assertEquals(emptyList(), ActiveRocketSyncer.adopt(close, on).changed)
        assertEquals(15.004f, ActiveRocketSyncer.adopt(close, on).profile.pyro3UntilMaxDelayS)
        val moved = ActiveRocketSyncer.adopt(taken.profile, on.copy(pyro3UntilMaxDelayS = 15.01f))
        assertEquals(listOf("Pyro 3"), moved.changed)
        assertEquals(15.01f, moved.profile.pyro3UntilMaxDelayS)
        // Each alone names the channel.
        assertEquals(listOf("Pyro 3"), ActiveRocketSyncer.adopt(taken.profile, on.copy(pyro3UntilTiltDeg = 13)).changed)

        // Reported off: off here, the profile's tilt and max delay kept.
        val off = on.copy(pyro3UntilTiltDeg = 0, pyro3UntilMaxDelayS = 0f)
        val turnedOff = ActiveRocketSyncer.adopt(taken.profile, off)
        assertEquals(listOf("Pyro 3"), turnedOff.changed)
        assertEquals(false, turnedOff.profile.pyro3UntilTiltOn)
        assertEquals(12, turnedOff.profile.pyro3UntilTiltDeg)
        assertEquals(15f, turnedOff.profile.pyro3UntilMaxDelayS)
        // Off on both sides: nothing to take, whatever values each holds.
        assertEquals(emptyList(), ActiveRocketSyncer.adopt(p, off).changed)
        assertEquals(8, ActiveRocketSyncer.adopt(p, off).profile.pyro3UntilTiltDeg)

        // On with no max delay reported: the tilt taken, the max delay kept.
        val noMax = ActiveRocketSyncer.adopt(p, on.copy(pyro3UntilMaxDelayS = null))
        assertEquals(listOf("Pyro 3"), noMax.changed)
        assertEquals(true, noMax.profile.pyro3UntilTiltOn)
        assertEquals(12, noMax.profile.pyro3UntilTiltDeg)
        assertEquals(20f, noMax.profile.pyro3UntilMaxDelayS)

        // Kept for a group sent this attach.
        val held = ActiveRocketSyncer.adopt(p, on, keep = setOf(ActiveRocketSyncer.ConfigGroup.PYRO))
        assertEquals(emptyList(), held.changed)
        assertEquals(false, held.profile.pyro3UntilTiltOn)
    }

    /** An ascent delay crosses the wire at 2 decimals, so it is compared at 2. */
    @Test
    fun ascentDelay_isComparedAtTwoDecimals() {
        val cfg = matchingConfig().copy(
            pyro4Enabled = true, pyro4TriggerMode = 2, pyro4TriggerValue = 0.75f, pyro4MaxTiltDeg = 20,
        )
        val air = RocketProfile.makeDefault("x", 0).copy(pyro4Enabled = true, pyro4TriggerMode = 2)
        assertEquals(listOf("Pyro 4"), ActiveRocketSyncer.adopt(air.copy(pyro4TriggerValue = 0.72f), cfg).changed)
        assertEquals(emptyList(), ActiveRocketSyncer.adopt(air.copy(pyro4TriggerValue = 0.7504f), cfg).changed)
        assertEquals(0.75f, ActiveRocketSyncer.adopt(air.copy(pyro4TriggerValue = 0.72f), cfg).profile.pyro4TriggerValue)
    }

    @Test
    fun adoption_isIdempotent() {
        val p = RocketProfile.makeDefault("x", 0).copy(cameraType = 0)
        val cfg = matchingConfig().copy(cameraType = 1)
        val first = ActiveRocketSyncer.adopt(p, cfg)
        assertEquals(listOf(ActiveRocketSyncer.GROUP_CAMERA), first.changed)
        assertEquals(
            emptyList(), ActiveRocketSyncer.adopt(first.profile, cfg).changed,
        )
    }

    @Test
    fun adoption_takesOnlyTheFlightComputersRollControlAndGainSchedule() {
        // #1708: "sensrc" / "gssrc":"oc" (or absent) is the out computer's
        // copy of the last cmd 14 / cmd 22, which the FC may not hold.
        val p = RocketProfile.makeDefault("x", 0).copy(servoControlEnabled = true, gainScheduleEnabled = true)
        val oc = matchingConfig().copy(
            servoEnabled = false, gainScheduleEnabled = false,
            servoEnabledFromFlightComputer = false, gainScheduleFromFlightComputer = false,
        )
        val kept = ActiveRocketSyncer.adopt(p, oc)
        assertFalse(kept.changed.contains(ActiveRocketSyncer.GROUP_SERVO_CONTROL))
        assertFalse(kept.changed.contains(ActiveRocketSyncer.GROUP_GAIN_SCHEDULE))
        assertTrue(kept.profile.servoControlEnabled)
        assertTrue(kept.profile.gainScheduleEnabled)

        val fc = oc.copy(servoEnabledFromFlightComputer = true, gainScheduleFromFlightComputer = true)
        val taken = ActiveRocketSyncer.adopt(p, fc)
        assertTrue(taken.changed.contains(ActiveRocketSyncer.GROUP_SERVO_CONTROL))
        assertTrue(taken.changed.contains(ActiveRocketSyncer.GROUP_GAIN_SCHEDULE))
        assertFalse(taken.profile.servoControlEnabled)
        assertFalse(taken.profile.gainScheduleEnabled)
    }

    @Test
    fun adoption_eachRollSettingFollowsItsOwnSource() {
        val p = RocketProfile.makeDefault("x", 0).copy(servoControlEnabled = true, gainScheduleEnabled = true)
        val cfg = matchingConfig().copy(
            servoEnabled = false, gainScheduleEnabled = false,
            servoEnabledFromFlightComputer = true, gainScheduleFromFlightComputer = false,
        )
        val r = ActiveRocketSyncer.adopt(p, cfg)
        assertTrue(r.changed.contains(ActiveRocketSyncer.GROUP_SERVO_CONTROL))
        assertFalse(r.changed.contains(ActiveRocketSyncer.GROUP_GAIN_SCHEDULE))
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
        assertEquals(emptyList(), ActiveRocketSyncer.adopt(p, fullyReportingConfig()).changed)
    }

    /**
     * The group that motivated the firmware work: a fin layout from another
     * airframe used to be invisible AND unverifiable.
     */
    @Test
    fun finLayout_isAdoptedFromTheRocket() {
        val p = RocketProfile.makeDefault("x", 0).copy(
            finServoAtSlot = listOf(4, 3, 2, 1),
            finRollReverse = listOf(true, false, false, false),
        )
        val r = ActiveRocketSyncer.adopt(p, fullyReportingConfig())
        assertEquals(listOf(ActiveRocketSyncer.GROUP_FIN_LAYOUT), r.changed)
        assertEquals(listOf(1, 2, 3, 4), r.profile.finServoAtSlot)
        assertEquals(listOf(false, false, false, false), r.profile.finRollReverse)
        assertEquals(0, r.profile.finRingMode)

        val rotated = fullyReportingConfig().copy(
            servoExtras = servoExtras().copy(finAzimuths = listOf(45f, 135f, 225f, 315f)),
        )
        assertEquals(1, ActiveRocketSyncer.adopt(r.profile, rotated).profile.finRingMode)
    }

    @Test
    fun servoTrim_andFinTravel_areAdopted() {
        val p = RocketProfile.makeDefault("x", 0)
            .copy(servoBias3 = 55, finTravelDeg = 90f)
        val r = ActiveRocketSyncer.adopt(p, fullyReportingConfig())
        assertEquals(
            listOf(
                ActiveRocketSyncer.GROUP_SERVO_TRIM_24,
                ActiveRocketSyncer.GROUP_FIN_TRAVEL,
            ),
            r.changed,
        )
        assertEquals(0, r.profile.servoBias3)
        assertEquals(120f, r.profile.finTravelDeg)
    }

    @Test
    fun flightStabilizationParameters_areAdopted() {
        val p = RocketProfile.makeDefault("x", 0).copy(pnNavGain = 9f, pnFlightStabilizationLaw = 1)
        val r = ActiveRocketSyncer.adopt(p, fullyReportingConfig())
        assertEquals(listOf(ActiveRocketSyncer.GROUP_FLIGHT_STABILIZATION_PARAMS), r.changed)
        assertEquals(5.0f, r.profile.pnNavGain)
        assertEquals(0, r.profile.pnFlightStabilizationLaw)
    }

    @Test
    fun flightStabilizationTiltLimits_areAdoptedWhenReported() {
        val p = RocketProfile.makeDefault("x", 0)
        val tilt = com.tinkerbug.tinkerrocket.protocol.FlightStabilizationTilt(boostDeg = 25f, coastDeg = 32.5f)
        val r = ActiveRocketSyncer.adopt(p, fullyReportingConfig().copy(flightStabilizationTilt = tilt))
        assertEquals(listOf(ActiveRocketSyncer.GROUP_FLIGHT_STABILIZATION_PARAMS), r.changed)
        assertEquals(25f, r.profile.pnTiltLimitBoostDeg)
        assertEquals(32.5f, r.profile.pnTiltLimitCoastDeg)

        // With the other flight stabilization parameters also differing, one group.
        val both = ActiveRocketSyncer.adopt(
            p.copy(pnNavGain = 9f), fullyReportingConfig().copy(flightStabilizationTilt = tilt),
        )
        assertEquals(listOf(ActiveRocketSyncer.GROUP_FLIGHT_STABILIZATION_PARAMS), both.changed)
        assertEquals(5.0f, both.profile.pnNavGain)
        assertEquals(25f, both.profile.pnTiltLimitBoostDeg)

        // Agreeing to the readback's one decimal is no change.
        val same = com.tinkerbug.tinkerrocket.protocol.FlightStabilizationTilt(15.0f, 20.0f)
        assertEquals(
            emptyList(),
            ActiveRocketSyncer.adopt(
                p.copy(pnTiltLimitBoostDeg = 15.04f), fullyReportingConfig().copy(flightStabilizationTilt = same),
            ).changed,
        )
    }

    /** Older firmware sends no config_tilt: the profile keeps its own limits. */
    @Test
    fun flightStabilizationTiltLimits_areLeftAloneWhenNotReported() {
        val p = RocketProfile.makeDefault("x", 0)
            .copy(pnTiltLimitBoostDeg = 25f, pnTiltLimitCoastDeg = 32.5f)
        val r = ActiveRocketSyncer.adopt(p, fullyReportingConfig())
        assertEquals(emptyList(), r.changed)
        assertEquals(25f, r.profile.pnTiltLimitBoostDeg)
        assertEquals(32.5f, r.profile.pnTiltLimitCoastDeg)
        assertEquals(emptyList(), fullyReportingConfig().unreportedGroups)
    }

    /**
     * "No waypoints" and "we can't see the waypoints" must not be the same
     * thing: one clears the profile's roll profile, the other must not.
     */
    @Test
    fun emptyWaypointList_isAnAnswer_butNullIsNot() {
        val withWps = RocketProfile.makeDefault("x", 0).copy(
            rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 90f)),
        )
        val reported = ActiveRocketSyncer.adopt(withWps, fullyReportingConfig())
        assertEquals(listOf(ActiveRocketSyncer.GROUP_ROLL_PROFILE), reported.changed)
        assertTrue(reported.profile.rollWaypoints.isEmpty(), "the rocket flies rate-only")

        val unreported = ActiveRocketSyncer.adopt(
            withWps, fullyReportingConfig().copy(rollWaypoints = null),
        )
        assertEquals(emptyList(), unreported.changed)
        assertEquals(
            1, unreported.profile.rollWaypoints.size,
            "a rocket that can't report waypoints must not erase them",
        )
    }

    /**
     * Pre-report firmware, and the mini (no servo/fin/flight stabilization hardware): the
     * profile keeps its own and the app says it cannot check.
     */
    @Test
    fun aGroupTheRocketCannotReport_isNamedAndLeftAlone() {
        val p = RocketProfile.makeDefault("x", 0).copy(servoBias2 = 40, pnNavGain = 9f)
        val cfg = matchingConfig()   // no extras at all
        val r = ActiveRocketSyncer.adopt(p, cfg)
        assertEquals(emptyList(), r.changed)
        assertEquals(40, r.profile.servoBias2)
        assertEquals(9f, r.profile.pnNavGain)
        assertEquals(
            listOf(
                "Servo trim 2-4", "Fin travel", "Fin layout",
                "Flight stabilization parameters", "Roll profile",
            ),
            cfg.unreportedGroups,
        )
        assertEquals(
            emptyList(), fullyReportingConfig().unreportedGroups,
            "a reporting rocket leaves nothing unverifiable",
        )
    }

    @Test
    fun azimuthsThatDoNotDescribeFourSlots_areRefused() {
        // Two servos claiming the same slot can't be inverted into a mapping;
        // guessing one would put the wrong servo on the wrong fin.
        assertNull(ActiveRocketSyncer.slotsFromAzimuths(listOf(0f, 0f, 180f, 270f)))
        assertNull(ActiveRocketSyncer.slotsFromAzimuths(listOf(0f, 90f, 180f)))
        assertEquals(
            listOf(2, 3, 4, 1),
            ActiveRocketSyncer.slotsFromAzimuths(listOf(270f, 0f, 90f, 180f)),
        )
    }

    // -- A board flies in the rocket the map names (#915 bench regression) --

    /**
     * Bench 2026-08-25: assign a second profile to a rocket, connect to a
     * different rocket, come back — and the selection had reverted, decided
     * by name.  Now a board can hold a set in two rockets on purpose; the map
     * says which one it flies, whatever the names.
     */
    @Test
    fun aBoardInTwoRockets_fliesTheOneTheMapNames() = runTest {
        val r = rig(makeProfile = false)
        val alpha = r.store.addRocket("Alpha")   // sorts FIRST by name
        val zulu = r.store.addRocket("Zulu")
        r.store.moveBoard("boardA", alpha.id)
        val chosen = assertNotNull(r.store.moveBoard("boardA", zulu.id))   // the user's later choice
        r.store.setActive(r.store.settings(alpha.id, "boardA")?.id)   // simulate being elsewhere

        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(chosen.id, r.store.activeId.value, "the board comes back on the rocket the user put it in")
        assertNotNull(r.store.settings(alpha.id, "boardA"), "its set in the other rocket stays")
        assertEquals(listOf("Alpha", "Zulu"), r.store.rocketsContaining("boardA").map { it.name })
    }

    /**
     * Step 2's fallback: no map entry (a store from before the map) — the
     * newest set naming the board wins, decided by updatedAt, never by name,
     * and the map takes it.
     */
    @Test
    fun noMapEntry_theNewestSetNamingTheBoardWins_andSetsTheMap() = runTest {
        val r = rig(makeProfile = false)
        val alpha = r.store.addRocket("Alpha")
        val zulu = r.store.addRocket("Zulu")
        val a = assertNotNull(r.store.addBoard("boardA", alpha.id))
        advanceTimeBy(10)
        val z = assertNotNull(r.store.addBoard("boardA", zulu.id))   // newer
        advanceTimeBy(10)
        r.store.setActive(a.id)
        assertNull(r.store.rocketOfBoard("boardA"))

        r.syncer.attach(r.session, r.store)
        advanceTimeBy(1100)
        runCurrent()

        assertEquals(z.id, r.store.activeId.value)
        assertEquals(zulu.id, r.store.rocketOfBoard("boardA")?.id)
        assertEquals(z.id, r.store.profileBoundTo("boardA")?.id)
    }
}

/**
 * The connect-time sync gate (#836 item 4).
 *
 * The gate read `cfg != null && id.unitId != null`. `DeviceIdentity.unitId` is
 * a non-nullable String defaulting to "", so the id half was a CONSTANT TRUE
 * and the gate collapsed to the config half — which, by the gate's own comment,
 * arrives before the identity readback.
 *
 * The consequence was not a late sync but a WRONG one.  onReadyToSync ran with
 * unitId == "": bindProfileToBoard bailed on the empty id, so adoptRocketConfig
 * wrote the connected rocket's settings into whatever profile was ACTIVE, and
 * syncCal took magCalSyncAction's mismatch branch — the mag and sensor apply
 * frames were never sent and a BoardMismatch advisory was raised against an
 * empty id.  The collector is a first(), so nothing re-ran it when the real id
 * landed — the rocket flew on whatever calibration was in its NVS.
 */
class SyncGateTest {

    @Test
    fun gateStaysShutUntilBothHalvesArePresent() {
        // The ordering that broke it: config first, identity later.
        assertTrue(!ActiveRocketSyncer.readyToSync(hasConfig = false, unitId = ""))
        assertTrue(!ActiveRocketSyncer.readyToSync(hasConfig = true, unitId = ""))
        assertTrue(ActiveRocketSyncer.readyToSync(hasConfig = true, unitId = "A1B2C3"))
    }

    @Test
    fun aMissingIdentityIsEmptyNotNull() {
        // The reason a null check could never work: this is what an
        // un-received identity readback actually looks like.
        assertEquals("", DeviceIdentity().unitId)
    }

    @Test
    fun configWithoutIdentityDoesNotOpenTheGate() {
        // Named separately because this is the exact case that shipped: the
        // cmd-20 config frame lands ~1 s in, config_identity a beat later.
        assertTrue(
            !ActiveRocketSyncer.readyToSync(hasConfig = true, unitId = ""),
            "syncing on the config frame alone pushes calibration against an empty unit id",
        )
    }

    @Test
    fun syncingAgainstAnEmptyUnitIdWouldMismatchNotPush() {
        // Why the gate matters, rather than just when it opens. A stored cal is
        // never calibratedOnUnitID == "", so an empty id takes the else branch.
        val cal = MagCalData(
            offsetX = 1, offsetY = 2, offsetZ = 3,
            fieldRuT = 50f, residualUT = 1f,
            calibratedOnUnitID = "A1B2C3", calibratedAtMs = 0,
        )
        assertIs<ActiveRocketSyncer.Companion.CalAction.WarnMismatch>(
            ActiveRocketSyncer.magCalSyncAction(cal, ""),
        )
        assertIs<ActiveRocketSyncer.Companion.CalAction.Push>(
            ActiveRocketSyncer.magCalSyncAction(cal, "A1B2C3"),
        )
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
             "servoMaxUs":32767,"rollDelayMs":70000,"pnCoastDelayMs":-5}
        """.trimIndent()
        val p = assertNotNull(RocketProfileCodec.decode(json, nowMs = 0))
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
 * serialises — `snprintf("%.*f", decimals, (double)v)` — or a profile whose
 * value sits on a rounding edge is "different" on one platform and identical
 * on the other, and gets silently overwritten on every connect.
 */
class ReadbackRoundingTest {

    @Test
    fun tiesRoundToEven_likeTheFirmwaresPrintf() {
        // -20.25f is exactly representable; C (and Swift's String(format:))
        // give "-20.2", Java's String.format would give "-20.3".
        assertTrue(ActiveRocketSyncer.same(-20.25f, -20.2f, 1))
        assertFalse(ActiveRocketSyncer.same(-20.25f, -20.3f, 1))
        assertTrue(ActiveRocketSyncer.same(0.125f, 0.1f, 1))
        assertTrue(ActiveRocketSyncer.same(2.675f, 2.67f, 2))
    }

    @Test
    fun nonTieEdgeThatUsedToDiffer() {
        // -20.05f is really -20.049999…, so "%.1f" is "-20.0" — the case the
        // old iOS Float multiply rounded to -201 and called different.
        assertTrue(ActiveRocketSyncer.same(-20.05f, -20.0f, 1))
    }

    @Test
    fun genuineDifferencesAreStillDifferences() {
        assertFalse(ActiveRocketSyncer.same(0.12f, 0.13f, 2))
        assertFalse(ActiveRocketSyncer.same(1.0f, 2.0f, 0))
        assertTrue(ActiveRocketSyncer.same(0.1234f, 0.1234f, 4))
    }
}
