package com.tinkerbug.tinkerrocket.app

import android.app.Application
import android.speech.tts.TextToSpeech
import android.view.HapticFeedbackConstants
import android.view.View
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Shadows.shadowOf
import org.robolectric.shadows.ShadowTextToSpeech

/**
 * The phone's side of #2157's "Voice and alerts in one pass": the speech
 * engine's queue, and the vibration of a tap.  What is said and when is
 * VoiceAlertCasesTest's.
 */
@RunWith(AndroidJUnit4::class)
class VoiceAndAlertsTest : BoardTestBench() {

    // ── The speech engine ────────────────────────────────────────────────

    /** A line that can wait comes after what plays; one that cannot cuts it off. */
    @Test
    fun aLineThatCanWait_comesAfterWhatPlays() {
        val speaker = TtsSpeaker(ApplicationProvider.getApplicationContext<Application>())
        val phone = shadowOf(ShadowTextToSpeech.getLastTextToSpeechInstance())
        phone.onInitListener.onInit(TextToSpeech.SUCCESS)
        assertFalse(speaker.isBusy)

        speaker.speak("Apogee. 900 feet", interrupt = true)
        assertEquals(TextToSpeech.QUEUE_FLUSH, phone.queueMode)
        assertTrue(speaker.isBusy)
        speaker.speak("Rocket link lost", interrupt = false)
        assertEquals("never over the apogee", TextToSpeech.QUEUE_ADD, phone.queueMode)

        val heard = phone.utteranceProgressListener
        heard.onDone("tr-1")
        assertTrue("one still waits", speaker.isBusy)
        heard.onDone("tr-2")
        assertFalse(speaker.isBusy)

        speaker.speak("On the way down", interrupt = false)
        speaker.speak("Landed.", interrupt = true)
        heard.onStop("tr-3", true)
        assertTrue("the one that was cut off is not the one that plays", speaker.isBusy)
        heard.onDone("tr-4")
        assertFalse(speaker.isBusy)
    }

    // ── Taps ─────────────────────────────────────────────────────────────

    private lateinit var view: View
    private val vibrated get() = shadowOf(view).lastHapticFeedbackPerformed()

    @Test
    fun aTapThatDoesSomething_vibrates() {
        val board = Board("BOARD1")
        board.saysItIs("Atlas", "Beetle V3", NETWORK, boardId = 1)
        board.telemetry()
        val fleet = fleetOf(board)
        show {
            view = LocalView.current
            DashboardScreen(
                fleet, board.device, syncer = syncer, phoneLocation = null, profileStore = store, onOpenSettings = {},
            )
        }
        compose.onNodeWithText("Power off").performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals("a tap that only asks", -1, vibrated)
        compose.onNodeWithText("Cancel").performClick()

        compose.onNodeWithText("Start rocket log").performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(HapticFeedbackConstants.VIRTUAL_KEY, vibrated)

        board.telemetry(railOn = false)
        compose.onNodeWithText("Power on").performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals("a firmer one", HapticFeedbackConstants.LONG_PRESS, vibrated)
    }
}
