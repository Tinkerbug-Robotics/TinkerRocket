package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.test.assertIsOff
import androidx.compose.ui.test.assertIsOn
import androidx.compose.ui.test.isToggleable
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.Rocket
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import java.time.ZoneId
import java.time.ZonedDateTime

/**
 * The rocket's Recovery fields (docs/plans/rockets-and-devices.md, "Rocket
 * page"): the spec's order, and the Drogue at Apogee switch, whose Drogue
 * Deploy field shows only when it is off and starts at half the apogee.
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

    private fun left(text: String): Float =
        compose.onNodeWithText(text, useUnmergedTree = true).fetchSemanticsNode().boundsInRoot.left

    @Test
    fun theDrogueAtApogeeSwitch_showsTheDeployFieldOnlyWhenOff() {
        show()
        val switch = compose.onNode(isToggleable())
        switch.assertIsOn()
        assertEquals(0, compose.onAllNodesWithText("Drogue deploy ft AGL", useUnmergedTree = true).fetchSemanticsNodes().size)

        switch.performClick()
        compose.waitForIdle()
        switch.assertIsOff()
        // Half the 2950 ft apogee, rounded to 100 ft.
        assertEquals(1500.0, rocket.drogueDeployAltAglFt!!, 0.0)
        compose.onNodeWithText("Drogue deploy ft AGL", useUnmergedTree = true).fetchSemanticsNode()
        compose.onNodeWithText("1500").fetchSemanticsNode()

        switch.performClick()
        compose.waitForIdle()
        assertNull(rocket.drogueDeployAltAglFt)
        assertEquals(0, compose.onAllNodesWithText("Drogue deploy ft AGL", useUnmergedTree = true).fetchSemanticsNodes().size)
    }

    @Test
    fun theFields_followTheSpecsOrder() {
        rocket = rocket.copy(drogueDeployAltAglFt = 1200.0)
        show()
        val order = listOf(
            "Apogee ft AGL", "Drogue at Apogee", "Drogue deploy ft AGL", "Drogue ft/s",
            "Main deploy ft AGL", "Drag k 1/m",
        ).map(::top)
        assertEquals(order.sorted(), order)
        assertTrue("each on its own line", order.zipWithNext().all { (a, b) -> a < b })
        // Main Deploy, then Main Rate, on one line.
        assertEquals(top("Main deploy ft AGL"), top("Main ft/s"), 1f)
        assertTrue(left("Main deploy ft AGL") < left("Main ft/s"))
    }

    @Test
    fun theLandingCardLabels() {
        assertEquals("2026-11-28 15:00 UTC", forecastHourLabel("2026-11-28T15:00Z"))
        assertEquals("", forecastHourLabel(""))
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
