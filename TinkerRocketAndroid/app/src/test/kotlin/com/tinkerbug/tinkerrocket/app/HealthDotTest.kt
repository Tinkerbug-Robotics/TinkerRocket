package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.semantics.SemanticsActions
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.SemanticsMatcher
import androidx.compose.ui.test.SemanticsNodeInteraction
import androidx.compose.ui.test.assert
import androidx.compose.ui.test.assertHasNoClickAction
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.text.TextLayoutResult
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.TrColorsLight
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.DotDetail
import com.tinkerbug.tinkerrocket.session.PadVerdict
import com.tinkerbug.tinkerrocket.protocol.gnssImuHealthDetail
import com.tinkerbug.tinkerrocket.protocol.mountHealthDetail
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The GNSS board's IMU dot ("gi") and the Mounting dot ("mo", #1755) are the
 * health dots with a plain-language line, and TalkBack reads it as the dot's
 * state while the dot opens no page. The other dots must stay as they were:
 * name only, no state description. While the GNSS IMU dot is amber or red, its line (why, from
 * "gw") also shows under the dots, in the dot's colour.
 */
@RunWith(AndroidJUnit4::class)
class HealthDotTest {

    @get:Rule val compose = createComposeRule()

    private fun telemetry(gi: Int?, mo: Int? = null, gw: Int? = null): TelemetryData {
        // Baro, IMU, EKF, Mag, GNSS, battery and storage OK.
        val h = 1 or (1 shl 2) or (1 shl 4) or (1 shl 6) or (1 shl 8) or (1 shl 10) or (1 shl 20)
        val giPart = if (gi == null) "" else ""","gi":$gi"""
        val moPart = if (mo == null) "" else ""","mo":$mo"""
        val gwPart = if (gw == null) "" else ""","gw":$gw"""
        return requireNotNull(TelemetryData.decode("""{"h":$h$giPart$moPart$gwPart}"""))
    }

    /** The red IMU_OFF line ("gw" 9), word for word as both apps show it. */
    private val imuOffLine =
        "The GNSS board's IMU is off or didn't start, so it won't aid. Restart the flight computer;" +
            " if the dot stays red, check the GNSS board's settings."

    /** The red dot's own line, without a reason (older firmware, a base-station link). */
    private val redLine = "The GNSS board's IMU isn't aiding."

    /** The Readiness card, scrollable so that its last line can be reached. */
    private fun showStatusCards(t: () -> TelemetryData, isBaseStation: Boolean = false) {
        compose.setContent {
            Column(Modifier.verticalScroll(rememberScrollState())) {
                val frame = t()
                ReadinessCard(frame, PadVerdict.of(frame, relayed = isBaseStation))
            }
        }
    }

    /**
     * The colour a Text node is drawn in, from its laid-out style. These tests
     * set no theme, so TrTheme.colors is TrColorsLight (LocalTrColors'
     * default).  The line has the darker of each dot's colour, which can be read
     * as text.
     */
    private fun SemanticsNodeInteraction.textColour(): Color {
        val layouts = mutableListOf<TextLayoutResult>()
        fetchSemanticsNode().config[SemanticsActions.GetTextLayoutResult].action?.invoke(layouts)
        return layouts.single().layoutInput.style.color
    }

    @Test
    fun gnss_imu_dot_reads_out_its_line_and_the_others_what_their_colour_says() {
        val rows = telemetry(gi = 2).sensorHealthRows
        compose.setContent {
            Column { rows.forEach { HealthDot(it.name, it.state, it.detail) } }
        }
        val detail = requireNotNull(gnssImuHealthDetail(TelemetryData.SensorHealth.DEGRADED))
        compose.onNodeWithText("GNSS IMU")
            .assertIsDisplayed()
            .assert(SemanticsMatcher.expectValue(SemanticsProperties.StateDescription, detail))
        compose.onNodeWithText("Mag")
            .assert(SemanticsMatcher.expectValue(SemanticsProperties.StateDescription, "Good"))
    }

    @Test
    fun gnss_imu_dot_reads_out_why_it_is_red() {
        val rows = telemetry(gi = 3, gw = 9).sensorHealthRows
            .filter { it.name in setOf("Mag", "GNSS IMU", "Storage") }
        compose.setContent {
            Column { rows.forEach { HealthDot(it.name, it.state, it.detail) } }
        }
        compose.onNodeWithText("GNSS IMU")
            .assertIsDisplayed()
            .assert(SemanticsMatcher.expectValue(SemanticsProperties.StateDescription, imuOffLine))
        compose.onNodeWithText("Mag")
            .assert(SemanticsMatcher.expectValue(SemanticsProperties.StateDescription, "Good"))
    }

    @Test
    fun the_reason_shows_in_one_line_under_the_dots_while_not_green() {
        var t by mutableStateOf(telemetry(gi = 3, gw = 9))
        showStatusCards({ t })
        val line = compose.onNodeWithText(imuOffLine)
        line.performScrollTo().assertIsDisplayed()
        // Under the dots, and its own node: TalkBack reads it apart from the dot.
        val dot = compose.onNodeWithText("GNSS IMU").getUnclippedBoundsInRoot()
        assertTrue(line.getUnclippedBoundsInRoot().top >= dot.bottom)
        line.assert(SemanticsMatcher.keyNotDefined(SemanticsProperties.StateDescription))
        // Red under the red dot.
        assertEquals(TrColorsLight.rowStop, line.textColour())
        // Green: no line under the dots, whatever "gw" says; the dot alone
        // carries its sentence.
        t = telemetry(gi = 1, gw = 9)
        val green = requireNotNull(gnssImuHealthDetail(TelemetryData.SensorHealth.OK))
        compose.onNodeWithText("GNSS IMU")
            .assert(SemanticsMatcher.expectValue(SemanticsProperties.StateDescription, green))
        compose.onNodeWithText(green).assertDoesNotExist()
        compose.onNodeWithText(imuOffLine).assertDoesNotExist()
        compose.onNodeWithText(redLine).assertDoesNotExist()
    }

    @Test
    fun the_line_is_amber_under_an_amber_dot() {
        // NO_ATT (6): amber while the flight computer sends the board no attitude.
        showStatusCards({ telemetry(gi = 2, gw = 6) })
        val noAtt = requireNotNull(gnssImuHealthDetail(TelemetryData.SensorHealth.DEGRADED, 6))
        val line = compose.onNodeWithText(noAtt)
        line.performScrollTo().assertIsDisplayed()
        assertEquals(TrColorsLight.rowCaution, line.textColour())
    }

    @Test
    fun a_base_station_link_shows_the_colour_line() {
        // A base station relays "gi" from the LoRa slow frame and never "gw".
        showStatusCards({ telemetry(gi = 3) }, isBaseStation = true)
        compose.onNodeWithText(redLine).performScrollTo().assertIsDisplayed()
        // The dot opens its page, which has the line, so it reads out its colour.
        compose.onNodeWithText("GNSS IMU")
            .assert(SemanticsMatcher.expectValue(SemanticsProperties.StateDescription, "Red"))
    }

    /** A tap on a dot that is not green says why, and what it means for the flight (user, 2026-12-28). */
    @Test
    fun a_dot_that_is_not_green_opens_its_page_and_the_page_follows_it() {
        val green = telemetry(gi = null)
        var t by mutableStateOf(green.copy(sensorHealth = green.sensorHealth + (1 shl 6)))   // Mag orange
        compose.setContent {
            Column { ReadinessCard(t, PadVerdict.of(t, relayed = false), known = PadVerdict.Known(magCalibrated = true)) }
        }
        compose.onNodeWithText("Baro").assertHasNoClickAction()
        val mag = t.sensorHealthRows.first { it.name == "Mag" }
        val page = DotDetail.of(mag, t, relayed = false, PadVerdict.Known(magCalibrated = true))
        compose.onNodeWithText(page.why).assertDoesNotExist()
        compose.onNodeWithText("Mag")
            .assert(SemanticsMatcher.expectValue(SemanticsProperties.StateDescription, "Orange")).performClick()
        compose.waitForIdle()
        for (text in listOf("Magnetometer", "Why", page.why, "What to Do", page.fix, "If You Fly Anyway", page.flight)) {
            compose.onNodeWithText(text).assertExists()
        }
        // The rocket was moved away from the metal, and the dot turned green.
        t = green
        compose.onNodeWithText("It is good now.").assertExists()
        compose.onNodeWithText("If You Fly Anyway").assertDoesNotExist()
        compose.onNodeWithText("Mag").assertHasNoClickAction()
    }

    @Test
    fun no_gnss_imu_dot_without_the_key() {
        val rows = telemetry(gi = null).sensorHealthRows
        compose.setContent {
            Column { rows.forEach { HealthDot(it.name, it.state, it.detail) } }
        }
        compose.onNodeWithText("Storage").assertIsDisplayed()
        compose.onNodeWithText("GNSS IMU").assertDoesNotExist()
    }

    @Test
    fun mounting_dot_reads_out_its_line_beside_the_gnss_imu() {
        // Nine dots stacked run past the test screen's height: draw the three
        // this test reads, in the card's order.
        val rows = telemetry(gi = 1, mo = 2).sensorHealthRows
            .filter { it.name in setOf("GNSS IMU", "Mounting", "Storage") }
        compose.setContent {
            Column { rows.forEach { HealthDot(it.name, it.state, it.detail) } }
        }
        val detail = requireNotNull(mountHealthDetail(TelemetryData.SensorHealth.DEGRADED))
        compose.onNodeWithText("Mounting")
            .assertIsDisplayed()
            .assert(SemanticsMatcher.expectValue(SemanticsProperties.StateDescription, detail))
        compose.onNodeWithText("GNSS IMU")
            .assert(
                SemanticsMatcher.expectValue(
                    SemanticsProperties.StateDescription,
                    requireNotNull(gnssImuHealthDetail(TelemetryData.SensorHealth.OK)),
                ),
            )
        compose.onNodeWithText("Storage")
            .assert(SemanticsMatcher.expectValue(SemanticsProperties.StateDescription, "Good"))
    }

    @Test
    fun no_mounting_dot_without_the_key() {
        val rows = telemetry(gi = null, mo = null).sensorHealthRows
        compose.setContent {
            Column { rows.forEach { HealthDot(it.name, it.state, it.detail) } }
        }
        compose.onNodeWithText("Storage").assertIsDisplayed()
        compose.onNodeWithText("Mounting").assertDoesNotExist()
    }
}
