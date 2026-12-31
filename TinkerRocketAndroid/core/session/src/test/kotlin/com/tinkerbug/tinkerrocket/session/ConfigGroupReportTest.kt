package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.CameraTypeSource
import com.tinkerbug.tinkerrocket.protocol.PyroConfigSource
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import org.junit.jupiter.api.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * What a board's readback says of a group: whether the board vouches for it,
 * case by case (docs/plans/rockets-and-devices.md, "When a board vouches for a
 * group"), the groups that come back in two parts, and the settings the app
 * says it cannot check.  Which value each field gets: ConfigGroupsTest and
 * BoardSettingsSyncTest.
 */
class ConfigGroupReportTest {

    private val factory = RocketProfile.makeDefault("Atlas", 0L)

    /** Everything reported, by the flight computer itself, at the factory defaults: every pyro channel off. */
    private val full = fullReport(factory)

    private fun link(report: RocketConfig = full, main: Boolean = true, pyro: Boolean = true) =
        SettingsLink(report = report, mainReported = main, pyroReportedAt = if (pyro) 0 else null)

    private fun SettingsLink.vouched() = ConfigGroup.entries.filter { vouches(it) }.toSet()

    /** An empty waypoint list, and four pyro channels off that the flight computer has stored, are answers too. */
    @Test
    fun aBoardThatReportsEverything_vouchesForEveryGroup() {
        assertEquals(emptyList(), full.rollWaypoints)
        assertEquals(ConfigGroup.entries.toSet(), link().vouched())
    }

    @Test
    fun aBoardThatReportedNothing_vouchesForNothing() {
        assertEquals(emptySet(), SettingsLink().vouched())
        assertTrue(ConfigGroup.entries.all { SettingsLink().reported(it, over = factory) == null })
    }

    /** One thing taken from the full report at a time: only its own groups are no longer vouched for. */
    @Test
    fun whatIsMissing_orNotTheFlightComputersOwn_isNotVouchedFor() {
        val servo = assertNotNull(full.servoExtras)
        val flightStabilization = assertNotNull(full.flightStabilizationExtras)
        for ((what, missing) in mapOf(
            "the main config" to (link(main = false) to setOf(ConfigGroup.SERVO, ConfigGroup.PID, ConfigGroup.ROLL_CONTROL)),
            "the servo report" to
                (link(full.copy(servoExtras = null)) to setOf(ConfigGroup.SERVO, ConfigGroup.FIN_LAYOUT)),
            "azimuths that are four slots" to
                (link(full.copy(servoExtras = servo.copy(finAzimuths = listOf(0f, 0f, 180f, 270f)))) to
                    setOf(ConfigGroup.FIN_LAYOUT)),
            "its own servo on/off" to
                (link(full.copy(servoEnabledFromFlightComputer = false)) to setOf(ConfigGroup.SERVO_ENABLE)),
            "its own gain schedule on/off" to
                (link(full.copy(gainScheduleFromFlightComputer = false)) to setOf(ConfigGroup.GAIN_SCHEDULE)),
            "roll gains, not \"firmware default\"" to
                (link(full.copy(rollGainsReported = false)) to setOf(ConfigGroup.ROLL_CONTROL)),
            "the waypoint list" to (link(full.copy(rollWaypoints = null)) to setOf(ConfigGroup.ROLL_PROFILE)),
            "the flight stabilization report" to
                (link(full.copy(flightStabilizationExtras = null)) to setOf(ConfigGroup.FLIGHT_STABILIZATION)),
            "its own flight stabilization on/off" to
                (link(full.copy(flightStabilizationExtras = flightStabilization.copy(enabled = null))) to
                    setOf(ConfigGroup.FLIGHT_STABILIZATION)),
            "its own camera type, not the out computer's" to
                (link(full.copy(cameraSource = CameraTypeSource.OUT_COMPUTER_CACHE)) to setOf(ConfigGroup.CAMERA)),
            "a camera type with a source" to
                (link(full.copy(cameraSource = CameraTypeSource.CONFIG_FRAME)) to setOf(ConfigGroup.CAMERA)),
            "the mounting" to (link(full.copy(imuOrientSetting = null)) to setOf(ConfigGroup.IMU_ORIENT)),
            "the IMU rate" to (link(full.copy(imuRateHz = null)) to setOf(ConfigGroup.IMU_RATE)),
            "the GNSS log setting" to (link(full.copy(gnssLogSetting = null)) to setOf(ConfigGroup.GNSS_LOG)),
            "the battery type" to (link(full.copy(batteryType = null)) to setOf(ConfigGroup.BATTERY)),
            "its own antenna offset" to
                (link(full.copy(antennaOffsetFromFlightComputer = false)) to setOf(ConfigGroup.ANTENNA_OFFSET)),
            "an antenna offset" to (
                link(full.copy(antennaOffset = null, antennaOffsetFromFlightComputer = false)) to
                    setOf(ConfigGroup.ANTENNA_OFFSET)
                ),
            "a pyro report" to (link(pyro = false) to setOf(ConfigGroup.PYRO)),
            "its own pyro report" to
                (link(full.copy(pyroSource = PyroConfigSource.OUT_COMPUTER_CACHE)) to setOf(ConfigGroup.PYRO)),
            "a stored pyro config" to
                (link(full.copy(pyroStoredOnFlightComputer = false)) to setOf(ConfigGroup.PYRO)),
            "a pyro config said to be stored" to
                (link(full.copy(pyroStoredOnFlightComputer = null)) to setOf(ConfigGroup.PYRO)),
        )) {
            val (link, groups) = missing
            assertEquals(ConfigGroup.entries.toSet() - groups, link.vouched(), "without $what")
        }
    }

    /**
     * With a channel on, "nothing stored" and the out computer's copy still
     * vouch for nothing; firmware that names no source does then, and only
     * then.
     */
    @Test
    fun aPyroChannelThatIsOn_countsOnFirmwareThatNamesNoSource() {
        fun vouches(source: PyroConfigSource, stored: Boolean?, channelsOn: RocketConfig.() -> RocketConfig) =
            link(full.copy(pyroSource = source, pyroStoredOnFlightComputer = stored).channelsOn()).vouches(ConfigGroup.PYRO)
        assertEquals(false, vouches(PyroConfigSource.UNKNOWN, null) { this })
        for (on in listOf<RocketConfig.() -> RocketConfig>(
            { copy(pyro1Enabled = true) }, { copy(pyro2Enabled = true) },
            { copy(pyro3Enabled = true) }, { copy(pyro4Enabled = true) },
        )) {
            assertEquals(true, vouches(PyroConfigSource.UNKNOWN, null, on))
            assertEquals(false, vouches(PyroConfigSource.OUT_COMPUTER_CACHE, true, on))
            assertEquals(false, vouches(PyroConfigSource.FLIGHT_COMPUTER, false, on))
        }
    }

    /**
     * The limits of a channel that fires on the way up, on or off, come in a
     * report of their own.  The channels are read before it, but not vouched
     * for until it has come from the flight computer itself, or won't come.
     */
    @Test
    fun aChannelThatFiresOnTheWayUp_countsOnceItsLimitsAreReported_orWillNotBe() {
        for (mode in listOf(PyroTriggerRule.MODE_TIME_AFTER_LAUNCH, PyroTriggerRule.MODE_TIME_AFTER_BURNOUT)) {
            val channels = full.copy(pyro3TriggerMode = mode, pyroLimitsSource = null)
            fun limitsOf(source: PyroConfigSource) =
                link(channels).withPyroLimitsReport(channels.copy(pyroLimitsSource = source))
            assertEquals(mode, reported(ConfigGroup.PYRO, link(channels)).pyro3TriggerMode)
            assertEquals(false, link(channels).vouches(ConfigGroup.PYRO))
            assertEquals(false, limitsOf(PyroConfigSource.OUT_COMPUTER_CACHE).vouches(ConfigGroup.PYRO))
            assertEquals(true, limitsOf(PyroConfigSource.FLIGHT_COMPUTER).vouches(ConfigGroup.PYRO))
            assertEquals(true, link(channels).copy(limitsWaitUsedUp = true).vouches(ConfigGroup.PYRO))
        }
    }

    // ── Groups in two parts ──────────────────────────────────────────────

    /** The rocket's own, each unlike the board's. */
    private val own = factory.copy(
        servoBias1 = 11, servoHz = 50, servoMinUs = 900, servoMaxUs = 2100,
        servoBias2 = 12, servoBias3 = 13, servoBias4 = 14, finTravelDeg = 90f,
        useAngleControl = true, rollDelayMs = 700, rollMinSpeedMps = 21f,
        rateCapDps = 99f, kpAngle = 3f, integralSepThreshold = 150f,
        flightStabilizationEnabled = true, pnNavGain = 9f, pnTiltLimitBoostDeg = 25f, pnTiltLimitCoastDeg = 32.5f,
    )

    /** [group] of [own] with what [link] reports over it. */
    private fun reported(group: ConfigGroup, link: SettingsLink): RocketProfile =
        assertNotNull(link.reported(group, over = own))

    @Test
    fun ofAServoReportWithoutItsOtherHalf_theRestStaysTheRockets() {
        assertEquals(
            own.copy(servoBias1 = 0, servoHz = 333, servoMinUs = 1000, servoMaxUs = 2000),
            reported(ConfigGroup.SERVO, link(full.copy(servoExtras = null))),
        )
        assertEquals(
            own.copy(servoBias2 = 0, servoBias3 = 0, servoBias4 = 0, finTravelDeg = 120f),
            reported(ConfigGroup.SERVO, link(main = false)),
        )
        assertNull(link(full.copy(servoExtras = null), main = false).reported(ConfigGroup.SERVO, over = own))
    }

    @Test
    fun ofRollGainsAtTheFirmwareDefault_theRocketKeepsItsOwn() {
        assertEquals(
            own.copy(useAngleControl = false, rollDelayMs = 0, rollMinSpeedMps = factory.rollMinSpeedMps),
            reported(ConfigGroup.ROLL_CONTROL, link(full.copy(rollGainsReported = false))),
        )
        assertNull(link(main = false).reported(ConfigGroup.ROLL_CONTROL, over = own))
    }

    @Test
    fun ofAFlightStabilizationReportWithoutTheOnOff_orTheTiltLimits_theRocketKeepsItsOwn() {
        val flightStabilization = assertNotNull(full.flightStabilizationExtras)
        val board = factory.copy(flightStabilizationEnabled = true)
        assertEquals(
            own.copy(pnNavGain = board.pnNavGain, pnTiltLimitBoostDeg = 15f, pnTiltLimitCoastDeg = 20f),
            reported(
                ConfigGroup.FLIGHT_STABILIZATION,
                link(full.copy(flightStabilizationExtras = flightStabilization.copy(enabled = null))),
            ),
        )
        assertEquals(
            own.copy(flightStabilizationEnabled = false, pnNavGain = board.pnNavGain),
            reported(ConfigGroup.FLIGHT_STABILIZATION, link(full.copy(flightStabilizationTilt = null))),
        )
        assertTrue(
            link(full.copy(flightStabilizationTilt = null)).vouches(ConfigGroup.FLIGHT_STABILIZATION),
            "firmware without the limits",
        )
    }

    /** Firmware from before the rate and tilt terms: they are kept, and only a rocket that uses one is not all there. */
    @Test
    fun ofFirmwareWithoutTheRateAndTiltTerms_theRocketKeepsItsOwn() {
        val tilt = assertNotNull(full.flightStabilizationTilt)
        val older = link(full.copy(flightStabilizationTilt = tilt.copy(rateTilt = null)))
        assertTrue(older.vouches(ConfigGroup.FLIGHT_STABILIZATION))
        val damped = factory.copy(pnRateDamp = 45f)
        assertEquals(45f, older.reported(ConfigGroup.FLIGHT_STABILIZATION, over = damped)?.pnRateDamp)
        assertEquals(0f, link().reported(ConfigGroup.FLIGHT_STABILIZATION, over = damped)?.pnRateDamp)

        assertTrue(older.hasAllOf(ConfigGroup.FLIGHT_STABILIZATION, factory), "off is what it flies")
        assertTrue(link().hasAllOf(ConfigGroup.FLIGHT_STABILIZATION, damped))
        for (uses in listOf(
            damped, factory.copy(pnGainFallSpeed = 80f), factory.copy(pnBoostTilt = 60f), factory.copy(pnFinPulseDeg = 8f),
        )) {
            assertFalse(older.hasAllOf(ConfigGroup.FLIGHT_STABILIZATION, uses))
        }
    }

    // ── What the app cannot check ────────────────────────────────────────

    @Test
    fun theSettingsABoardDoesNotReport_areNamed() {
        val servo = listOf("Servo trim 2-4", "Fin travel", "Fin layout")
        assertEquals(emptyList(), full.unreportedGroups(family = null))
        assertEquals(servo, full.copy(servoExtras = null).unreportedGroups(null))
        assertEquals(
            listOf("Flight stabilization parameters"),
            full.copy(flightStabilizationExtras = null).unreportedGroups(null),
        )
        assertEquals(listOf("Roll profile"), full.copy(rollWaypoints = null).unreportedGroups(null))
        assertEquals(
            emptyList(), full.copy(flightStabilizationTilt = null).unreportedGroups(null), "older firmware has none",
        )
        assertEquals(
            servo + listOf("Flight stabilization parameters", "Roll profile"),
            RocketConfig(cameraSource = null).unreportedGroups(BoardFamily.MANTIS),
        )
    }

    /**
     * #1472: the camera type the out computer relayed, or one without a
     * source, is not the flight computer's.  A readback that never mentions
     * the camera says nothing of one.
     */
    @Test
    fun aCameraTypeThatIsNotTheFlightComputersOwn_isNamed() {
        for (source in listOf(CameraTypeSource.CONFIG_FRAME, CameraTypeSource.OUT_COMPUTER_CACHE)) {
            assertEquals(listOf("Camera"), full.copy(cameraSource = source).unreportedGroups(null), "$source")
        }
        assertEquals(emptyList(), full.copy(cameraSource = CameraTypeSource.FLIGHT_COMPUTER).unreportedGroups(null))
        assertEquals(emptyList(), full.copy(cameraSource = null).unreportedGroups(null))
    }

    /** A Beetle has none of them, so there is nothing to check. */
    @Test
    fun ofABeetle_nothingIsNamed() {
        val none = RocketConfig(cameraSource = CameraTypeSource.CONFIG_FRAME)
        assertEquals(6, none.unreportedGroups(family = null).size)
        assertEquals(emptyList(), none.unreportedGroups(BoardFamily.BEETLE))
    }
}
