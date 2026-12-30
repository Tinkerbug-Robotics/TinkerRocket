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
import com.tinkerbug.tinkerrocket.session.LastValidRocketFix
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * The satellite lock on the Position card and on the Details page: how good it is
 * in words and in the colour of the GNSS dot, never a bare count, and before the
 * first fix what the receiver hears ("gt").  The words: card_readings.json.
 */
@RunWith(AndroidJUnit4::class)
class PositionCardTest {

    @get:Rule val compose = createComposeRule()

    private fun telemetry(json: String): TelemetryData = requireNotNull(TelemetryData.decode(json))

    /** The 2026-12-12 frame: seven satellites tracked, the strongest at 42 dB-Hz, none in a fix. */
    private val tracking = """{"lat":0.0,"lon":0.0,"nsat":0,"gt":10759}"""
    private val trackingLine = "0 in the fix, 7 tracked, strongest 42 dB-Hz"

    @Test
    fun the_line_shows_under_the_lock_and_goes_when_the_fix_comes() {
        var json by mutableStateOf(tracking)
        compose.setContent { PositionCard(telemetry(json), fix = null, receiver = "PX100") }
        val lock = compose.onNodeWithText("No Fix Yet · PX100").assertIsDisplayed().getUnclippedBoundsInRoot()
        val line = compose.onNodeWithText(trackingLine).assertIsDisplayed().getUnclippedBoundsInRoot()
        assertTrue("the line sits below the lock", line.top >= lock.bottom)

        // the out computer stops sending the word once the receiver has a fix
        json = """{"lat":34.1,"lon":-117.1,"nsat":14}"""
        compose.waitForIdle()
        compose.onNodeWithText("3D Fix · 14 Satellites · PX100").assertIsDisplayed()
        compose.onAllNodesWithText("tracked", substring = true).assertCountEquals(0)
    }

    @Test
    fun a_receiver_that_hears_nothing_says_so() {
        compose.setContent {
            PositionCard(telemetry("""{"lat":0.0,"lon":0.0,"nsat":0,"gt":0}"""), fix = null, receiver = null)
        }
        compose.onNodeWithText("0 in the fix, 0 tracked").assertIsDisplayed()
    }

    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w320dp-h640dp", fontScale = 2f)
    fun the_largest_text_breaks_no_coordinate() {
        val frame = telemetry("""{"lat":33.712345,"lon":-118.412345,"nsat":18}""")
        compose.setContent {
            PositionCard(frame, requireNotNull(LastValidRocketFix.fromTelemetry(frame, 1, 0)), receiver = "mosaic-G5")
        }
        assertEquals(emptyList<String>(), compose.cut() + compose.broken())
    }
}
