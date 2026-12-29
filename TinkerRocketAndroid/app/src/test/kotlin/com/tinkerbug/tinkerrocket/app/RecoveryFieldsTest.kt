package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.assertIsOff
import androidx.compose.ui.test.assertIsOn
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.isToggleable
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.PyroMain
import com.tinkerbug.tinkerrocket.session.Rocket
import java.io.File
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import java.time.ZoneId
import java.time.ZonedDateTime

/**
 * The rocket's Recovery fields (docs/plans/rockets-and-devices.md, "Rocket
 * page and board settings"): Apogee, the Drogue switch, Drogue Rate, Main
 * Deploy, Main Rate — no drogue deploy (drogues open at apogee) and no Drag k
 * (the live coast uses a fixed k).  With the switch off the rocket has one
 * rate.  Drift Prediction's Rocket card shows the same fields.
 */
@RunWith(AndroidJUnit4::class)
class RecoveryFieldsTest {

    @get:Rule val compose = createComposeRule()

    private var rocket by mutableStateOf(Rocket.makeDefault("Atlas", nowMs = 0).copy(apogeeAglFt = 2950.0))

    private fun show() {
        compose.setContent {
            Column(Modifier.verticalScroll(rememberScrollState())) {
                RocketRecoveryFields(rocket) { mutate -> rocket = mutate(rocket) }
            }
        }
    }

    private fun top(text: String): Float =
        compose.onNodeWithText(text, useUnmergedTree = true).fetchSemanticsNode().boundsInRoot.top

    private fun count(text: String) =
        compose.onAllNodesWithText(text, useUnmergedTree = true).fetchSemanticsNodes().size

    @Test
    fun theFields_followTheSpecsOrder() {
        show()
        val order = listOf("Apogee ft AGL", "Drogue", "Drogue ft/s", "Main deploy ft AGL", "Main ft/s").map(::top)
        assertTrue("each on its own line, in order", order.zipWithNext().all { (a, b) -> a < b })
        compose.onNodeWithText("2950").fetchSemanticsNode()
    }

    @Test
    fun noDrogueDeploy_andNoDragK() {
        show()
        for (label in listOf("Apogee ft AGL", "Drogue ft/s", "Main deploy ft AGL", "Main ft/s")) {
            assertEquals(label, 1, count(label))
        }
        assertEquals(0, count("Drogue deploy ft AGL"))
        assertEquals(0, count("Drogue at Apogee"))
        assertEquals(0, count("Drag k 1/m"))
        // The one switch is Drogue: whether the rocket has one, not when it opens.
        assertEquals(1, compose.onAllNodes(isToggleable()).fetchSemanticsNodes().size)
    }

    /**
     * A rocket with one chute: the switch hides the drogue's rate and the main
     * deploy altitude, keeps them for when it is back on, and the main's rate
     * is the descent rate.
     */
    @Test
    fun theDrogueSwitch_leavesOneRate() {
        rocket = rocket.copy(drogueRateFps = 71.0, mainDeployAltAglFt = 650.0, mainRateFps = 17.0)
        show()
        compose.onNode(isToggleable()).assertIsOn().performClick()
        compose.waitForIdle()

        assertEquals(false, rocket.hasDrogue)
        for (gone in listOf("Drogue ft/s", "Main deploy ft AGL", "Main ft/s")) assertEquals(gone, 0, count(gone))
        for (shown in listOf("Apogee ft AGL", "Drogue", "Descent ft/s")) assertEquals(shown, 1, count(shown))
        compose.onNodeWithText("17").fetchSemanticsNode()
        assertEquals(71.0, rocket.drogueRateFps, 0.0)
        assertEquals(650.0, rocket.mainDeployAltAglFt, 0.0)

        compose.onNode(isToggleable()).assertIsOff().performClick()
        compose.waitForIdle()
        assertEquals(true, rocket.hasDrogue)
        compose.onNodeWithText("71").fetchSemanticsNode()
        compose.onNodeWithText("650").fetchSemanticsNode()
        assertEquals(1, count("Main ft/s"))
        assertEquals(0, count("Descent ft/s"))
    }

    /** #2157 `T09-S5`: a pyro channel that fires on altitude has the say, and says so. */
    @Test
    fun theMainsHeight_isTheChannels() {
        compose.setContent {
            Column(Modifier.verticalScroll(rememberScrollState())) {
                RocketRecoveryFields(rocket, PyroMain(channel = 2, altitudeM = 152.4)) { mutate -> rocket = mutate(rocket) }
            }
        }
        compose.onNodeWithText("500").assertIsDisplayed()
        compose.onNodeWithText("From CH2, which fires at this height. Change it there.").assertIsDisplayed()
        assertEquals("Apogee and the two rates", 3, compose.onAllNodes(hasSetTextAction()).fetchSemanticsNodes().size)
        assertEquals(
            JSONObject(File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("main_deploy.json").readText())
                .getString("footer"),
            RECOVERY_FOOTER,
        )
    }

    @Test
    fun theOneRate_isCalledTheDescentRate() {
        assertEquals("Main ft/s", recoveryMainRateLabel(hasDrogue = true))
        assertEquals("Descent ft/s", recoveryMainRateLabel(hasDrogue = false))
    }

    @Test
    fun theLandingCardLabels() {
        assertEquals("a passed time is no plan", null, keptLaunchMs(1_000, 3_601_000))
        assertEquals(1_000L, keptLaunchMs(1_000, 3_600_999))
        assertEquals("2:35 (155 s)", descentTimeLabel(155.4))
        assertEquals("0:00 (0 s)", descentTimeLabel(-3.0))
        // The next whole hour, in the phone's zone.
        val zone = ZoneId.of("America/Denver")
        val now = ZonedDateTime.of(2026, 11, 27, 14, 37, 12, 0, zone).toInstant().toEpochMilli()
        val next = ZonedDateTime.of(2026, 11, 27, 15, 0, 0, 0, zone).toInstant().toEpochMilli()
        assertEquals(next, nextWholeHourMs(now, zone))
        val onTheHour = ZonedDateTime.of(2026, 11, 27, 15, 0, 0, 0, zone).toInstant().toEpochMilli()
        assertEquals(onTheHour + 3_600_000L, nextWholeHourMs(onTheHour, zone))
    }
}
