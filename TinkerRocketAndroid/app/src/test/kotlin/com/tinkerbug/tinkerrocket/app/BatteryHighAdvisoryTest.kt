package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.onRoot
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.unit.dp
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The line that says why the battery is red when it is not low. The words are
 * tested in TelemetryDataTest (batteryHigh_*); this is that the view draws them,
 * and takes no room when there is nothing to say.
 */
@RunWith(AndroidJUnit4::class)
class BatteryHighAdvisoryTest {

    @get:Rule val compose = createComposeRule()

    private fun show(battery: Int, volts: String) {
        val t = requireNotNull(TelemetryData.decode("""{"st":"READY","h":${battery shl 10},"vol":$volts}"""))
        compose.setContent { BatteryHighAdvisory(t) }
    }

    @Test
    fun aThreeCellPack_getsTheLine() {
        show(battery = 3, volts = "12.3")
        compose.onNodeWithText("Battery voltage too high. Use a 2S pack.", substring = true).assertIsDisplayed()
    }

    @Test
    fun aFlatPack_getsNoLineAndNoGap() {
        show(battery = 3, volts = "6.4")
        compose.onNodeWithText("Battery voltage", substring = true).assertDoesNotExist()
        assertEquals(0.dp, compose.onRoot().getUnclippedBoundsInRoot().let { it.bottom - it.top })
    }
}
