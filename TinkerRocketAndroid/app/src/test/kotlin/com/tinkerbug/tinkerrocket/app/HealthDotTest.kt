package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.SemanticsMatcher
import androidx.compose.ui.test.assert
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performScrollTo
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.gnssImuHealthDetail
import com.tinkerbug.tinkerrocket.protocol.mountHealthDetail
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The GNSS board's IMU dot ("gi") and the Mounting dot ("mo", #1755) are the
 * health dots with a plain-language line, and TalkBack reads it as the dot's
 * state. The other dots must stay as they were: name only, no state
 * description. While the GNSS IMU dot is amber or red, its line (why, from
 * "gw") also shows under the dots.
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
        "The GNSS board's IMU is off or didn't start, so it won't aid. Power-cycle the rocket;" +
            " if the dot stays red, check the GNSS board's settings."

    /** The red dot's own line, without a reason (older firmware, a base-station link). */
    private val redLine = "The GNSS board's IMU isn't aiding."

    /** The whole status stack, scrollable so the health card's last line can be reached. */
    private fun showStatusCards(t: () -> TelemetryData, isBaseStation: Boolean = false) {
        compose.setContent {
            Column(Modifier.verticalScroll(rememberScrollState())) {
                RocketStatusCards(t(), isBaseStation, TelemetryData.DataStatus.LIVE, dataAgeMs = 0)
            }
        }
    }

    @Test
    fun gnss_imu_dot_reads_out_its_line_and_the_others_do_not() {
        val rows = telemetry(gi = 2).sensorHealthRows
        compose.setContent {
            Column { rows.forEach { HealthDot(it.name, it.state, it.detail) } }
        }
        val detail = requireNotNull(gnssImuHealthDetail(TelemetryData.SensorHealth.DEGRADED))
        compose.onNodeWithText("GNSS IMU")
            .assertIsDisplayed()
            .assert(SemanticsMatcher.expectValue(SemanticsProperties.StateDescription, detail))
        compose.onNodeWithText("Mag")
            .assert(SemanticsMatcher.keyNotDefined(SemanticsProperties.StateDescription))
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
            .assert(SemanticsMatcher.keyNotDefined(SemanticsProperties.StateDescription))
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
    fun a_base_station_link_shows_the_colour_line() {
        // A base station relays "gi" from the LoRa slow frame and never "gw".
        showStatusCards({ telemetry(gi = 3) }, isBaseStation = true)
        compose.onNodeWithText(redLine).performScrollTo().assertIsDisplayed()
        compose.onNodeWithText("GNSS IMU")
            .assert(SemanticsMatcher.expectValue(SemanticsProperties.StateDescription, redLine))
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
            .assert(SemanticsMatcher.keyNotDefined(SemanticsProperties.StateDescription))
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
