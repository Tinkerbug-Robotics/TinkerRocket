package com.tinkerbug.tinkerrocket.app

import android.Manifest
import android.app.Application
import android.provider.Settings
import androidx.activity.ComponentActivity
import androidx.compose.ui.test.assertCountEquals
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createAndroidComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotSame
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Shadows.shadowOf
import org.robolectric.shadows.ShadowActivity

/**
 * #1616: the permission states of the Signal card's arrow, and what its button
 * asks for.
 *
 * Android 12+ lets the user answer a location prompt with Approximate, which
 * grants COARSE and not FINE. The arrow still needs FINE, and the card used
 * to read that answer as no answer, so it kept asking for "permission". Its
 * button also asked for FINE alone, which some Android 12 builds ignore. No
 * device was on hand to show either, so the cases below pin both.
 */
@RunWith(AndroidJUnit4::class)
class DirectionToRocketCardTest {

    @get:Rule val compose = createAndroidComposeRule<ComponentActivity>()

    private val app: Application get() = ApplicationProvider.getApplicationContext()
    private val fine = Manifest.permission.ACCESS_FINE_LOCATION
    private val coarse = Manifest.permission.ACCESS_COARSE_LOCATION

    private fun showCard() {
        val manager = PhoneLocationManager(app)
        compose.setContent {
            SignalCard(
                TelemetryData(), radio = null, bleRssi = null, isBaseStation = true, trackingHealthy = true, phoneLocation = manager,
            )
        }
    }

    // ---- what the card shows for each answer ----

    @Test
    fun no_answer_yet_asks_for_location() {
        showCard()
        compose.onNodeWithText("Grant location").assertIsDisplayed()
        compose.onAllNodesWithText("Use precise location").assertCountEquals(0)
    }

    @Test
    fun approximate_only_asks_for_precise_rather_than_for_permission() {
        shadowOf(app).grantPermissions(coarse)
        showCard()
        compose.onNodeWithText("Use precise location").assertIsDisplayed()
        compose.onAllNodesWithText("Grant location").assertCountEquals(0)
    }

    @Test
    fun precise_gets_past_the_prompt() {
        shadowOf(app).grantPermissions(fine, coarse)
        showCard()
        compose.onNodeWithText("Getting phone location…").assertIsDisplayed()
        compose.onAllNodesWithText("Grant location").assertCountEquals(0)
        compose.onAllNodesWithText("Use precise location").assertCountEquals(0)
    }

    // ---- what the button asks for, through the real result plumbing ----

    @Test
    fun the_button_asks_for_fine_and_coarse_together_and_then_for_the_upgrade() {
        showCard()
        compose.onNodeWithText("Grant location").performClick()
        val first = lastRequest()
        assertEquals(setOf(fine, coarse), first.requestedPermissions.toSet())

        // The user picks Approximate: COARSE only.
        answer(coarse)
        compose.onNodeWithText("Use precise location").assertIsDisplayed()

        // Asking again sends the same pair, which is what gets Android's
        // approximate-to-precise prompt once COARSE is held.
        compose.onNodeWithText("Use precise location").performClick()
        val second = lastRequest()
        assertNotSame(first, second)
        assertEquals(setOf(fine, coarse), second.requestedPermissions.toSet())

        answer(fine, coarse)
        compose.onNodeWithText("Getting phone location…").assertIsDisplayed()
    }

    private fun lastRequest(): ShadowActivity.PermissionsRequest =
        shadowOf(compose.activity).lastRequestedPermission

    private fun answer(vararg granted: String) {
        compose.activity.answerPermissions(app, *granted) { compose.runOnUiThread(it) }
        compose.waitForIdle()
    }

    /** Android asks no more after a second no: only its settings can allow it. */
    @Test
    fun refused_for_good_the_button_opens_the_settings() {
        showCard()
        compose.onNodeWithText("Grant location").performClick()
        shadowOf(app.packageManager).setShouldShowRequestPermissionRationale(fine, true)
        answer()
        compose.onNodeWithText("Grant location").performClick()
        shadowOf(app.packageManager).setShouldShowRequestPermissionRationale(fine, false)
        answer()
        compose.onAllNodesWithText("Grant location").assertCountEquals(0)
        compose.onNodeWithText("Open Settings").performClick()
        assertEquals(
            Settings.ACTION_APPLICATION_DETAILS_SETTINGS, shadowOf(compose.activity).nextStartedActivity.action,
        )
    }
}
