package com.tinkerbug.tinkerrocket.app

import android.app.Application
import android.content.ClipboardManager
import android.content.Context
import android.content.Intent
import androidx.activity.ComponentActivity
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.test.assertCountEquals
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createAndroidComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.unit.Density
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.LastValidRocketFix
import com.tinkerbug.tinkerrocket.session.UnitSystem
import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Shadows.shadowOf

/** The map's plate on the rocket it follows (#2157 `T06-S7`): a tap copies or shares the position. */
@RunWith(AndroidJUnit4::class)
class RocketPlateTest {

    @get:Rule val compose = createAndroidComposeRule<ComponentActivity>()

    private val position = "34.496120, -116.959040"

    private fun show(phone: Pair<Double, Double>?) = compose.setContent {
        RocketPlate(
            "Atlas",
            LastValidRocketFix(1, 34.49612, -116.95904, 9, System.currentTimeMillis() - 245_000),
            phone, UnitSystem.METRIC,
        )
    }

    @Test
    fun a_tap_copies_or_shares_the_position() {
        show(phone = 34.48612 to -116.95904)
        compose.onNodeWithText("Atlas").assertIsDisplayed()
        compose.onNodeWithText("Last fix 4 min ago, 9 sats", substring = true).assertIsDisplayed()
        compose.onNodeWithText("1.1 km N, 0°").assertIsDisplayed()

        compose.onNodeWithText(position).performClick()
        compose.onNodeWithText("Copy position").performClick()
        compose.waitForIdle()
        val app = ApplicationProvider.getApplicationContext<Application>()
        val clipboard = app.getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
        assertEquals(position, clipboard.primaryClip?.getItemAt(0)?.text.toString())
        compose.onAllNodesWithText("Copy position").assertCountEquals(0)

        compose.onNodeWithText(position).performClick()
        compose.onNodeWithText("Share position").performClick()
        compose.waitForIdle()
        val chooser = shadowOf(compose.activity).nextStartedActivity
        @Suppress("DEPRECATION")
        val sent = chooser.getParcelableExtra<Intent>(Intent.EXTRA_INTENT)
        assertEquals(position, sent?.getStringExtra(Intent.EXTRA_TEXT))
    }

    /** Twice the text size: two plates that large would cover the rocket in the middle of the map. */
    @Test
    fun over_a_map_the_text_stops_growing() {
        var scale = 0f
        compose.setContent {
            CompositionLocalProvider(LocalDensity provides Density(2f, fontScale = 2f)) {
                MapPlates { scale = LocalDensity.current.fontScale }
            }
        }
        compose.waitForIdle()
        assertEquals(1.35f, scale, 0f)
    }

    /** Location off, or no fix yet: the position is still there to read out. */
    @Test
    fun without_the_phones_own_position_it_says_no_distance() {
        show(phone = null)
        compose.onNodeWithText(position).assertIsDisplayed()
        compose.onAllNodesWithText("km", substring = true).assertCountEquals(0)
    }
}
