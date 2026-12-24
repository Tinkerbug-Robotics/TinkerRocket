package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.test.assertCountEquals
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * The GPS row before the first fix. "N sats" is the satellites IN THE FIX, 0
 * until the first one, so on its own a receiver that hears and one that hears
 * nothing read the same. Where the rocket says what its receiver tracks
 * ("gt"), one line under the row says so; without the key (a fix, older
 * firmware, a base-station link) the row is what it was.
 */
@RunWith(AndroidJUnit4::class)
class GpsRowTest {

    @get:Rule val compose = createComposeRule()

    private fun telemetry(json: String): TelemetryData = requireNotNull(TelemetryData.decode(json))

    /** The 2026-12-12 frame: seven satellites tracked, the strongest at 42 dB-Hz, none in a fix. */
    private val tracking = """{"lat":0.0,"lon":0.0,"nsat":0,"gt":10759}"""
    private val trackingLine = "0 in the fix, 7 tracked, strongest 42 dB-Hz"

    @Test
    fun the_line_shows_under_the_count_while_the_rocket_sends_the_word() {
        compose.setContent { GpsRow(telemetry(tracking), receiver = "PX100") }

        compose.onNodeWithText("0 sats").assertIsDisplayed()
        compose.onNodeWithText(trackingLine).assertIsDisplayed()
        // under the row, not beside the count
        val count = compose.onNodeWithText("0 sats").getUnclippedBoundsInRoot()
        val line = compose.onNodeWithText(trackingLine).getUnclippedBoundsInRoot()
        assertTrue("the line sits below the count", line.top >= count.bottom)
    }

    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w320dp-h640dp", fontScale = 2f)
    fun the_largest_text_breaks_no_coordinate() {
        // Beside the receiver's name and the count, on a narrow phone.
        compose.setContent {
            GpsRow(telemetry("""{"lat":33.712345,"lon":-118.412345,"nsat":18}"""), receiver = "mosaic-G5")
        }
        assertEquals(emptyList<String>(), compose.cut() + compose.broken())
    }

    @Test
    fun without_the_word_the_row_is_the_count_alone() {
        compose.setContent { GpsRow(telemetry("""{"lat":0.0,"lon":0.0,"nsat":0}"""), receiver = "PX100") }

        compose.onNodeWithText("0 sats").assertIsDisplayed()
        compose.onAllNodesWithText("tracked", substring = true).assertCountEquals(0)
    }

    @Test
    fun a_receiver_that_hears_nothing_says_so() {
        compose.setContent { GpsRow(telemetry("""{"lat":0.0,"lon":0.0,"nsat":0,"gt":0}""")) }

        compose.onNodeWithText("0 in the fix, 0 tracked").assertIsDisplayed()
    }

    @Test
    fun the_line_goes_when_the_fix_comes() {
        // the out computer stops sending the word once the receiver has a fix
        var json by mutableStateOf(tracking)
        compose.setContent { GpsRow(telemetry(json), receiver = "PX100") }
        compose.onNodeWithText(trackingLine).assertIsDisplayed()

        json = """{"lat":34.1,"lon":-117.1,"nsat":14}"""
        compose.waitForIdle()
        compose.onNodeWithText("14 sats").assertIsDisplayed()
        compose.onAllNodesWithText("tracked", substring = true).assertCountEquals(0)
    }
}
