package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.BatteryCode
import com.tinkerbug.tinkerrocket.protocol.BatteryType
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The setting that says what the pack is. The words are tested in
 * BatteryTypeTest, and what the dashboard says of a pack in
 * FleetDashboardScreenTest.
 */
@RunWith(AndroidJUnit4::class)
class BatteryTypeSectionTest {

    @get:Rule val compose = createComposeRule()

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
}
