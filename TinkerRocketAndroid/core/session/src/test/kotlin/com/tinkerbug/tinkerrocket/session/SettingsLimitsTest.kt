package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * The settings the app does not send because the flight computer would refuse
 * them, against the table both apps and a firmware test share
 * (tests_cpp/fixtures/app_behavior/settings_limits.json).  iOS twin:
 * SettingsLimitsTests.swift.
 */
class SettingsLimitsTest {

    private val factory = RocketProfile.makeDefault("", 0L)

    /**
     * [this] with one field of the settings file set.  Set directly: the file's
     * decoder would turn an antenna offset out of range into Unknown.
     */
    private fun RocketProfile.with(field: String, value: JsonElement): RocketProfile {
        val v = value as? JsonPrimitive
        fun f() = v!!.float
        fun i() = v!!.int
        return when (field) {
            "servoBias1" -> copy(servoBias1 = i())
            "servoBias4" -> copy(servoBias4 = i())
            "servoHz" -> copy(servoHz = i())
            "servoMinUs" -> copy(servoMinUs = i())
            "servoMaxUs" -> copy(servoMaxUs = i())
            "finTravelDeg" -> copy(finTravelDeg = f())
            "pidKp" -> copy(pidKp = f())
            "pidKi" -> copy(pidKi = f())
            "pidKd" -> copy(pidKd = f())
            "pidMinCmd" -> copy(pidMinCmd = f())
            "pidMaxCmd" -> copy(pidMaxCmd = f())
            "useAngleControl" -> copy(useAngleControl = v!!.boolean)
            "rollDelayMs" -> copy(rollDelayMs = i())
            "rateCapDps" -> copy(rateCapDps = f())
            "kpAngle" -> copy(kpAngle = f())
            "integralSepThreshold" -> copy(integralSepThreshold = f())
            "rollMinSpeedMps" -> copy(rollMinSpeedMps = f())
            "rollWaypoints" -> copy(
                rollWaypoints = value.jsonArray.map { it.jsonArray }.map { (time, angle) ->
                    ProfileRollWaypoint(timeSeconds = time.jsonPrimitive.float, angleDeg = angle.jsonPrimitive.float)
                },
            )
            "guidanceEnabled" -> copy(flightStabilizationEnabled = v!!.boolean)
            "pnNavGain" -> copy(pnNavGain = f())
            "pnMaxAccel" -> copy(pnMaxAccel = f())
            "pnAccelToFin" -> copy(pnAccelToFin = f())
            "pnMaxFinDeg" -> copy(pnMaxFinDeg = f())
            "pnMinSpeed" -> copy(pnMinSpeed = f())
            "pnTargetAltM" -> copy(pnTargetAltM = f())
            "pnTargetMode" -> copy(pnTargetMode = i())
            "pnTargetE" -> copy(pnTargetE = f())
            "pnTargetN" -> copy(pnTargetN = f())
            "pnKpPos" -> copy(pnKpPos = f())
            "pnKdVel" -> copy(pnKdVel = f())
            "pnGuidanceLaw" -> copy(pnFlightStabilizationLaw = i())
            "pnTiltLimitBoostDeg" -> copy(pnTiltLimitBoostDeg = f())
            "pnTiltLimitCoastDeg" -> copy(pnTiltLimitCoastDeg = f())
            "pnGainFallSpeed" -> copy(pnGainFallSpeed = f())
            "pnRateDamp" -> copy(pnRateDamp = f())
            "pnBoostTilt" -> copy(pnBoostTilt = f())
            "pnFinPulseDeg" -> copy(pnFinPulseDeg = f())
            "antennaOffsetKnown" -> copy(antennaOffsetKnown = v!!.boolean)
            "antennaXMm" -> copy(antennaXMm = i())
            "antennaYMm" -> copy(antennaYMm = i())
            "antennaZMm" -> copy(antennaZMm = i())
            else -> fail("the table sets $field, which this test does not know")
        }
    }

    @Test
    fun everyCaseOfTheSharedTable() {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("settings_limits.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        val cases = Json.parseToJsonElement(f.readText()).jsonObject["cases"]!!.jsonArray.map { it.jsonObject }
        assertTrue(cases.size >= 142, "the table lost its cases")
        for (c in cases) {
            val group = groupStoredAs(c["group"]!!.jsonPrimitive.content)
            val reason = c["reason"]!!.jsonPrimitive.contentOrNull
            val settings = c["set"]!!.jsonObject.entries.fold(factory) { p, (field, value) -> p.with(field, value) }
            assertEquals(reason, SettingsLimits.refusal(group, settings), "$c")
            assertEquals(reason != null, SettingsLimits.refuses(group, settings), "$c")
            assertEquals(reason == null, ConfigGroups.frame(group, settings) != null, "sent: $c")
            // The other groups are at the factory default, which every rocket takes.
            for (other in ConfigGroup.entries - group) assertNull(SettingsLimits.notSentText(other, settings), "$c")
        }
    }

    /** A number that is not finite is in no range, and gets the reason one out of range gets. */
    @Test
    fun aNumberThatIsNotFiniteIsRefused() {
        val pidGains = "Kp, Ki and Kd can't be below 0"
        val deflection = "Min Deflection must be below 0 and Max Deflection above 0, up to 90° each way"
        val tilt = "the tilt limits must be above 0, up to 60°"
        val aim = "the aim point must be within 100 m of the pad"
        val point = factory.copy(pnTargetMode = 1)
        for (v in listOf(Float.NaN, Float.POSITIVE_INFINITY, Float.NEGATIVE_INFINITY)) {
            fun refused(reason: String, group: ConfigGroup, vararg settings: RocketProfile) =
                settings.forEach { assertEquals(reason, SettingsLimits.refusal(group, it), "$v") }

            refused("Fin Travel must be at least 2°", ConfigGroup.SERVO, factory.copy(finTravelDeg = v))
            refused(
                pidGains, ConfigGroup.PID,
                factory.copy(pidKp = v), factory.copy(pidKi = v), factory.copy(pidKd = v),
            )
            refused(deflection, ConfigGroup.PID, factory.copy(pidMinCmd = v), factory.copy(pidMaxCmd = v))
            refused("Rate Cap must be above 0, up to 2000°/s", ConfigGroup.ROLL_CONTROL, factory.copy(rateCapDps = v))
            refused("Angle Gain must be above 0, up to 100", ConfigGroup.ROLL_CONTROL, factory.copy(kpAngle = v))
            refused(
                "Anti-Windup must be 0 to 2000°/s", ConfigGroup.ROLL_CONTROL, factory.copy(integralSepThreshold = v),
            )
            refused(
                "Activation Speed must be 0 to 300 m/s", ConfigGroup.ROLL_CONTROL, factory.copy(rollMinSpeedMps = v),
            )
            refused(
                "each Time must be 0 to 600 s, and not before the one above it", ConfigGroup.ROLL_PROFILE,
                factory.copy(rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = v, angleDeg = 0f))),
            )
            refused(
                "each Angle must be within 720° either way", ConfigGroup.ROLL_PROFILE,
                factory.copy(rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 0f, angleDeg = v))),
            )
            refused("Nav Gain must be above 0, up to 20", ConfigGroup.FLIGHT_STABILIZATION, factory.copy(pnNavGain = v))
            refused("Max Accel must be above 0, up to 200 m/s²", ConfigGroup.FLIGHT_STABILIZATION, factory.copy(pnMaxAccel = v))
            refused("Accel→Fin must be above 0, up to 100", ConfigGroup.FLIGHT_STABILIZATION, factory.copy(pnAccelToFin = v))
            refused("Max Fin must be above 0, up to 60°", ConfigGroup.FLIGHT_STABILIZATION, factory.copy(pnMaxFinDeg = v))
            refused("Min Speed must be 0 to 200 m/s", ConfigGroup.FLIGHT_STABILIZATION, factory.copy(pnMinSpeed = v))
            refused("Pos Gain must be above 0, up to 10", ConfigGroup.FLIGHT_STABILIZATION, factory.copy(pnKpPos = v))
            refused("Vel Gain must be above 0, up to 10", ConfigGroup.FLIGHT_STABILIZATION, factory.copy(pnKdVel = v))
            refused("Target Altitude must be above 0", ConfigGroup.FLIGHT_STABILIZATION, factory.copy(pnTargetAltM = v))
            refused(
                tilt, ConfigGroup.FLIGHT_STABILIZATION,
                factory.copy(pnTiltLimitBoostDeg = v), factory.copy(pnTiltLimitCoastDeg = v),
            )
            refused(
                "Gain Falls Above must be 0 (off), or 20 to 400 m/s", ConfigGroup.FLIGHT_STABILIZATION,
                factory.copy(pnGainFallSpeed = v),
            )
            refused("Rate Damping must be 0 to 200", ConfigGroup.FLIGHT_STABILIZATION, factory.copy(pnRateDamp = v))
            refused("Boost Tilt Hold must be 0 to 200", ConfigGroup.FLIGHT_STABILIZATION, factory.copy(pnBoostTilt = v))
            refused("Fin Pulses must be 0 to 15°", ConfigGroup.FLIGHT_STABILIZATION, factory.copy(pnFinPulseDeg = v))
            refused(aim, ConfigGroup.FLIGHT_STABILIZATION, point.copy(pnTargetE = v), point.copy(pnTargetN = v))
        }
    }

    // ── What the sync line says ──────────────────────────────────────────

    @Test
    fun theTexts() {
        for (g in ConfigGroup.entries) assertNull(SettingsLimits.notSentText(g, factory), "$g")

        assertEquals(
            "Servo not sent: Frequency must be 40 to 400 Hz. Change it in the rocket's settings.",
            SettingsLimits.notSentText(ConfigGroup.SERVO, factory.copy(servoHz = 30)),
        )
        assertEquals(
            "GNSS antenna offset not sent: Board X, Y and Z must be within 2000 mm either way. " +
                "Change it in the rocket's settings.",
            SettingsLimits.notSentText(
                ConfigGroup.ANTENNA_OFFSET, factory.copy(antennaOffsetKnown = true, antennaXMm = 2001),
            ),
        )
    }

    /**
     * The list every text about what a board is or will be sent goes by: the
     * pyro channels first, then in table order, and only of the groups asked
     * about.
     */
    @Test
    fun whatIsNotSentAndWhy() {
        val refused = factory.copy(
            pyro1Enabled = true, pyro1TriggerValue = -1f, servoHz = 30, pnNavGain = 0f, antennaOffsetKnown = true, antennaXMm = 2001,
        )
        fun groups(asked: Set<ConfigGroup>) = SettingsLimits.notSent(asked, refused).map { it.group }
        val all = ConfigGroup.entries.toSet()
        assertEquals(
            listOf(ConfigGroup.PYRO, ConfigGroup.SERVO, ConfigGroup.FLIGHT_STABILIZATION, ConfigGroup.ANTENNA_OFFSET),
            groups(all),
        )
        // However the groups asked about are put together.
        assertEquals(
            listOf(ConfigGroup.PYRO, ConfigGroup.SERVO),
            groups(setOf(ConfigGroup.IMU_RATE, ConfigGroup.SERVO, ConfigGroup.PYRO)),
        )
        assertEquals(emptyList(), groups(setOf(ConfigGroup.IMU_RATE)))
        for (n in SettingsLimits.notSent(all, refused)) {
            assertEquals(SettingsLimits.notSentText(n.group, refused), n.why, "${n.group}")
        }
        assertEquals(emptyList(), SettingsLimits.notSent(all, factory))
    }

    // ── What the settings say under the values ───────────────────────────

    /** The reason starts a sentence there. */
    @Test
    fun theTextsInTheSettings() {
        for (g in ConfigGroup.entries) assertNull(SettingsLimits.refusedText(g, factory), "$g")

        assertEquals(
            "Frequency must be 40 to 400 Hz. Not sent until it is changed.",
            SettingsLimits.refusedText(ConfigGroup.SERVO, factory.copy(servoHz = 30)),
        )
        val back = listOf(ProfileRollWaypoint(timeSeconds = 2f, angleDeg = 0f), ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 0f))
        assertEquals(
            "Each Time must be 0 to 600 s, and not before the one above it. Not sent until it is changed.",
            SettingsLimits.refusedText(ConfigGroup.ROLL_PROFILE, factory.copy(rollWaypoints = back)),
        )
    }

    /** Pyro channels have their own rule, and its own words. */
    @Test
    fun thePyroChannelsKeepTheirRule() {
        val off = factory.copy(pyro2TriggerMode = PyroTriggerRule.MODE_ALTITUDE_ON_DESCENT, pyro2TriggerValue = 10f)
        assertFalse(SettingsLimits.refuses(ConfigGroup.PYRO, off), "a channel that is off is never checked")
        val on = off.copy(pyro2Enabled = true)
        assertTrue(SettingsLimits.refuses(ConfigGroup.PYRO, on))
        assertNull(SettingsLimits.refusal(ConfigGroup.PYRO, on))
        assertNull(SettingsLimits.refusedText(ConfigGroup.PYRO, on))
        assertNull(ConfigGroups.frame(ConfigGroup.PYRO, on))
        assertEquals(
            "Pyro settings not sent: channel 2's trigger is outside what the rocket accepts. " +
                "Change it in the rocket's settings.",
            SettingsLimits.notSentText(ConfigGroup.PYRO, on),
        )
    }
}
