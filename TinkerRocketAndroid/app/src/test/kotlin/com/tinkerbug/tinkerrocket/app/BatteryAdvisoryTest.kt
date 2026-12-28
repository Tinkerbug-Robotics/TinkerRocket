package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.onRoot
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.unit.dp
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.BatteryCode
import com.tinkerbug.tinkerrocket.protocol.BatteryType
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The line that says what the battery's color does not, and the setting it
 * points to. The words are tested in TelemetryDataTest (batteryHigh_*) and
 * BatteryTypeTest; this is that the views draw them, and that the line takes no
 * room when there is nothing to say.
 */
@RunWith(AndroidJUnit4::class)
class BatteryAdvisoryTest {

    @get:Rule val compose = createComposeRule()

    private fun show(battery: Int, volts: String, more: String = "") {
        val t = requireNotNull(TelemetryData.decode("""{"st":"READY","h":${battery shl 10},"vol":$volts$more}"""))
        compose.setContent { BatteryAdvisory(t, BoardFamily.BEETLE) }
    }

    @Test
    fun aThreeCellPack_getsTheLine() {
        show(battery = 3, volts = "12.3")
        compose.onNodeWithText("Battery voltage too high. Use a 2S pack.", substring = true).assertIsDisplayed()
    }

    @Test
    fun lifepo4OnABeetleThatDoesNotStartOnIt_getsTheLine() {
        show(battery = 3, volts = "6.6", more = ""","btp":2""")
        compose.onNodeWithText("This Beetle needs about 7.0 V to start", substring = true).assertIsDisplayed()
    }

    /** The menu names both types and hands back the one that is picked. */
    @Test
    fun theSetting_offersBothTypes() {
        var picked: Int? = null
        compose.setContent {
            BatteryTypeSection(
                setting = 0, connected = true, haveConfig = true, supported = true, inflight = false,
                code = BatteryCode.PERCENT, board = BoardFamily.BEETLE,
            ) { picked = it }
        }
        compose.onNodeWithText("Do not fly under 7.0 V", substring = true).assertIsDisplayed()
        compose.onNodeWithText("LiPo or Li-ion", substring = true).performClick()
        compose.onNodeWithText("LiFePO4").performClick()
        assertEquals(BatteryType.LIFEPO4.raw, picked)
    }

    @Test
    fun theSetting_saysWhyItIsLocked() {
        compose.setContent {
            BatteryTypeSection(
                setting = 0, connected = true, haveConfig = true, supported = false, inflight = false,
                code = BatteryCode.PERCENT, board = null,
            ) { }
        }
        compose.onNodeWithText("Update this board’s firmware to use this setting.").assertIsDisplayed()
    }

    @Test
    fun aFlatPack_getsNoLineAndNoGap() {
        show(battery = 3, volts = "6.4")
        compose.onNodeWithText("Battery voltage", substring = true).assertDoesNotExist()
        assertEquals(0.dp, compose.onRoot().getUnclippedBoundsInRoot().let { it.bottom - it.top })
    }
}
