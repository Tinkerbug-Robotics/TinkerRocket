package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performImeAction
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTextReplacement
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.Airframe
import com.tinkerbug.tinkerrocket.session.AirframeGains
import com.tinkerbug.tinkerrocket.session.AirframeGains.Problem
import com.tinkerbug.tinkerrocket.session.AirframeMotor
import java.util.UUID
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * A rocket's Airframe page: what is typed there stays in the app, and the
 * steering gains worked out from it go in the rocket's settings only on a tap,
 * as a typed edit there does.
 */
@RunWith(AndroidJUnit4::class)
class AirframeScreenTest : BoardTestBench() {

    private fun showAirframe(rocket: UUID) = show { AirframeScreen(rocket, store, scope, onBack = {}) }

    private fun airframeOf(rocket: UUID) = store.rocket(rocket)?.airframe

    private fun nodes(label: String) = compose.onAllNodes(hasText(label) and hasSetTextAction())

    /** Types in the [nth] field of that name: both CFD runs have a Side Force, and each motor has all of its own. */
    private fun typeIn(label: String, text: String, nth: Int = 0) {
        nodes(label)[nth].performTextReplacement(text)
        nodes(label)[nth].performImeAction()
        compose.waitForIdle()
    }

    /** What the fields of that name hold, from the top of the page down. */
    private fun fields(label: String): List<String> {
        compose.waitForIdle()
        return nodes(label).fetchSemanticsNodes().map { it.config[SemanticsProperties.EditableText].text }
    }

    private fun tap(text: String, nth: Int = 0) {
        compose.onAllNodesWithText(text)[nth].performScrollTo().performClick()
        compose.waitForIdle()
    }

    /** The gains are worked out beside the page. */
    private fun waitFor(text: String) = compose.waitUntil(10_000) { count(text) > 0 }

    private fun typeMotor(m: AirframeMotor, nth: Int) {
        typeIn("Name", m.name, nth)
        typeIn("Mass at Launch g", settingsNumber(m.massLaunchG), nth)
        typeIn("Mass at Burnout g", settingsNumber(m.massBurnoutG), nth)
        typeIn("Balance at Launch mm", settingsNumber(m.balanceLaunchMm), nth)
        typeIn("Balance at Burnout mm", settingsNumber(m.balanceBurnoutMm), nth)
        typeIn("Inertia at Launch kg·m²", settingsNumber(m.inertiaLaunch), nth)
        typeIn("Inertia at Burnout kg·m²", settingsNumber(m.inertiaBurnout), nth)
        typeIn("Average Thrust N", settingsNumber(m.thrustN), nth)
        typeIn("Top Speed m/s", settingsNumber(m.topSpeed), nth)
    }

    @Test
    fun theNumbersAreTyped_andTheGainsGoInTheSettingsOnATap() {
        val atlas = rocket("Atlas", board = "BOARD1")
        showAirframe(atlas)
        waitFor(Problem.MISSING.text)
        assertEquals("nothing is entered", listOf("", ""), fields("Side Force N"))
        assertNull(airframeOf(atlas))

        typeIn("CFD Speed m/s", "80")
        typeIn("Tab Angle °", "5")
        typeIn("Side Force N", "3.304")
        typeIn("Acts At mm", "1311")
        typeIn("Tilt Angle °", "5")
        typeIn("Side Force N", "34.2", nth = 1)
        typeIn("Acts At mm", "1143.3", nth = 1)
        typeIn("Body Diameter mm", "80.6")
        typeIn("Nose Cone Length mm", "212")
        typeIn("Servo Lag ms", "75")
        waitFor(Problem.NO_MOTOR.text)
        tap("Add Motor")
        waitFor(Problem.MOTOR_MISSING.text)
        typeMotor(TESTBED.motors[0], nth = 0)
        tap("Add Motor")
        assertEquals("called by its name, or by its number", listOf(0, 1), listOf(count("Motor 1"), count("Motor 2")))
        typeMotor(TESTBED.motors[1], nth = 1)
        waitFor("as it is")
        typeIn("Hinge Torque kg·cm", "0.88")
        typeIn("At Tab Angle °", "20")
        typeIn("Stall Torque kg·cm", "4.6")
        waitFor("15°")
        assertEquals(TESTBED, airframeOf(atlas))
        for (text in listOf("2.5", "79 m/s", "H242: passes. Damping 0.13, reserve 3.7×.", "J350: passes. Damping 0.11, reserve 4.4×.")) {
            assertEquals(text, 1, count(text))
        }
        assertEquals("Rate Damping and Boost Tilt Hold", 2, count("34"))
        assertEquals(0, count(AirframeGains.REDUCED))

        // Nothing of it is a setting until it is put there.
        val before = store.settingsOf(atlas)!!
        assertEquals(emptySet<ConfigGroup>(), before.ownedGroups)
        assertEquals(emptySet<ConfigGroup>(), store.owedTo("BOARD1"))
        tap("Use These Gains")
        val group = setOf(ConfigGroup.FLIGHT_STABILIZATION)
        val after = store.settingsOf(atlas)!!
        assertEquals(
            before.copy(
                pnAccelToFin = 2.5f, pnGainFallSpeed = 79f, pnRateDamp = 34f, pnBoostTilt = 34f, pnMaxFinDeg = 15f,
                ownedGroups = group, updatedAtMs = after.updatedAtMs,
            ),
            after,
        )
        assertEquals(group, store.owedTo("BOARD1"))
        assertEquals(listOf(0, 1), listOf(count("Use These Gains"), count("These are in the rocket's settings.")))

        // Changed there, they are to be had again.
        store.edit(atlas) { it.copy(pnRateDamp = 20f) }
        assertEquals(listOf(1, 0), listOf(count("Use These Gains"), count("These are in the rocket's settings.")))
    }

    @Test
    fun anEmptiedField_isNotEntered_andNonsenseIsNotTaken() {
        val atlas = rocket("Atlas")
        store.updateRocket(atlas) { it.copy(airframe = TESTBED) }
        showAirframe(atlas)
        waitFor("Use These Gains")
        for (nonsense in listOf("fast", "-5", "NaN", "Infinity")) typeIn("Servo Lag ms", nonsense)
        assertEquals(TESTBED, airframeOf(atlas))
        typeIn("Servo Lag ms", "")
        assertEquals(TESTBED.copy(servoLagMs = 0.0), airframeOf(atlas))
        assertEquals(listOf(""), fields("Servo Lag ms"))
        waitFor(Problem.MISSING.text)
        assertEquals(listOf(0, 0), listOf(count("Accel→Fin"), count("Use These Gains")))
    }

    /** Gains that do not pass are not shown, and there is no way to take them. */
    @Test
    fun whenNothingPasses_thereAreNoGains() {
        val atlas = rocket("Atlas")
        store.updateRocket(atlas) { it.copy(airframe = TESTBED.copy(servoLagMs = 400.0)) }
        showAirframe(atlas)
        waitFor(AirframeGains.NONE_PASS)
        assertEquals(2, count(": fails. ", substring = true))
        for (gone in listOf("Accel→Fin", "Max Fin", "Use These Gains", "These are in the rocket's settings.", AirframeGains.REDUCED)) {
            assertEquals(gone, 0, count(gone))
        }
        typeIn("Servo Lag ms", "150")
        waitFor(AirframeGains.REDUCED)
        assertEquals(listOf(1, 1, 0), listOf(count("0.9"), count("Use These Gains"), count(AirframeGains.NONE_PASS)))
    }

    /** The check goes by five of the rocket's settings. */
    @Test
    fun aChangedSetting_isCheckedAnew() {
        val atlas = rocket("Atlas")
        store.updateRocket(atlas) { it.copy(airframe = TESTBED) }
        showAirframe(atlas)
        waitFor("H242: passes. Damping 0.13, reserve 3.7×.")
        store.edit(atlas) {
            it.copy(pnKpPos = 0.4f, pnKdVel = 1f, rollDelayMs = 500, rollMinSpeedMps = 40f, pnMinSpeed = 30f)
        }
        waitFor("H242: passes. Damping 0.12, reserve 3.4×.")
    }

    @Test
    fun aMotorThatIsRemoved_takesNoOthersNumberWithIt() {
        val atlas = rocket("Atlas")
        store.updateRocket(atlas) { it.copy(airframe = TESTBED) }
        showAirframe(atlas)
        nodes("Top Speed m/s")[1].performTextReplacement("190")
        tap("Remove Motor", nth = 0)
        assertEquals(listOf(TESTBED.motors[1].copy(topSpeed = 190.0)), airframeOf(atlas)?.motors)
        assertEquals(listOf(listOf("J350"), listOf("190")), listOf(fields("Name"), fields("Top Speed m/s")))
    }

    /** With nothing left in it, there is none. */
    @Test
    fun anAirframeWithNothingInIt_isNone() {
        val atlas = rocket("Atlas")
        showAirframe(atlas)
        tap("Add Motor")
        assertEquals(Airframe(motors = listOf(AirframeMotor())), airframeOf(atlas))
        tap("Remove Motor")
        assertNull(airframeOf(atlas))
    }

    @Test
    fun whatIsBeingTyped_isSavedWhenThePageIsLeft() {
        val atlas = rocket("Atlas")
        showAirframe(atlas)
        fill("Servo Lag ms", "75")
        assertNull(airframeOf(atlas))
        show { }
        assertEquals(Airframe(servoLagMs = 75.0), airframeOf(atlas))
    }

    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w360dp-h640dp-xxhdpi")
    fun everyNumberIsReadInFull_onANarrowPhone() {
        val atlas = rocket("Atlas")
        store.updateRocket(atlas) { r ->
            r.copy(airframe = TESTBED.withMotor(0) { it.copy(inertiaLaunch = 0.052125, inertiaBurnout = 0.048875) })
        }
        showAirframe(atlas)
        compose.waitUntil(10_000) { count("H242: ", substring = true) > 0 }
        assertEquals(emptyList<String>(), compose.cut())
        assertEquals(emptyList<String>(), compose.broken())
    }

    private companion object {
        /** The 3 in testbed, as in tests_cpp/fixtures/app_behavior/airframe_gains.json. */
        val TESTBED = Airframe(
            cfdSpeed = 80.0, bodyDiameterMm = 80.6, noseLengthMm = 212.0,
            tabAngleDeg = 5.0, tabForceN = 3.304, tabStationMm = 1311.0,
            tiltAngleDeg = 5.0, tiltForceN = 34.2, tiltStationMm = 1143.3,
            servoLagMs = 75.0, hingeAngleDeg = 20.0, hingeTorqueKgcm = 0.88, servoStallKgcm = 4.6,
            motors = listOf(
                AirframeMotor("H242", 2551.0, 2434.0, 795.0, 770.0, 0.521, 0.488, thrustN = 153.0, topSpeed = 80.0),
                AirframeMotor("J350", 2933.0, 2572.0, 843.0, 789.0, 0.568, 0.504, thrustN = 395.0, topSpeed = 208.0),
            ),
        )
    }
}
