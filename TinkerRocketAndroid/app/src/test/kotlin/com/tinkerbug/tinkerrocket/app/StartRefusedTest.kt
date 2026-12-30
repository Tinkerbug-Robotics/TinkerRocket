package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.session.StartRefusal
import org.junit.Assert.assertEquals
import org.junit.Test
import org.junit.runner.RunWith

/**
 * Where the app says that the rocket did not start a test. When it says so, and
 * the words, are tested in :core:session (StartRefusalTest).
 */
@RunWith(AndroidJUnit4::class)
class StartRefusedTest : BoardTestBench() {

    @Test
    fun theBannerStaysUntilItIsClosed() {
        var refusal by mutableStateOf<StartRefusal?>(StartRefusal(StartRefusal.Test.GROUND_TEST, reason = 4))
        compose.setContent { refusal?.let { StartRefusedBanner(it.text, onClose = { refusal = null }) } }
        compose.onNodeWithText(GROUND_TEST_TEXT).assertIsDisplayed()
        compose.onNodeWithContentDescription("Close").performClick()
        compose.onNodeWithText(GROUND_TEST_TEXT).assertDoesNotExist()
    }

    /** The dashboard says it at the top and at the Testing buttons. */
    @Test
    fun theDashboardSaysIt_untilItIsClosed() {
        val board = boardInARocket()
        showDashboard(board)
        assertEquals(0, count(GROUND_TEST_TEXT))
        board.didNotStart(BleCommandId.GROUND_TEST_START)
        assertEquals(2, count(GROUND_TEST_TEXT))
        board.telemetry()
        assertEquals(2, count(GROUND_TEST_TEXT))
        compose.onNodeWithContentDescription("Close").performScrollTo().performClick()
        assertEquals(0, count(GROUND_TEST_TEXT))
    }

    /** A board in a rocket, whose settings the sliders wait for. */
    private fun boardInARocket(): Board {
        rocket("Atlas", board = "BOARD1")
        return connect("BOARD1")
    }

    /** The servo test's text shows on screen, below what [step] taps, and goes with that step. */
    private fun assertItIsSaidUntil(board: Board, step: String) {
        // Another test's refusal belongs on the dashboard.
        board.didNotStart(BleCommandId.GROUND_TEST_START)
        compose.waitForIdle()
        compose.onNodeWithText(GROUND_TEST_TEXT).assertDoesNotExist()
        board.didNotStart(BleCommandId.SERVO_TEST)
        compose.waitForIdle()
        compose.onNodeWithText(SERVO_TEST_TEXT).performScrollTo().assertIsDisplayed()
        compose.onNodeWithText(step).performScrollTo().performClick()
        compose.waitForIdle()
        compose.onNodeWithText(SERVO_TEST_TEXT).assertDoesNotExist()
    }

    @Test
    fun theServoTestSaysIt_untilTheNextStep() {
        val board = boardInARocket()
        show { ServoTestScreen(board.session, syncer, store, onBack = {}) }
        assertItIsSaidUntil(board, step = "Center All")
    }

    /** The jog under the fin layout is a servo test, too.  The store edition shows no fins. */
    @Test
    fun theFinLayoutSaysIt_untilTheNextStep() {
        if (currentEdition == AppEdition.STORE) return
        val board = boardInARocket()
        showSettings(board)
        open(RocketSettingsGroup.CONTROL)
        assertItIsSaidUntil(board, step = "+10°")
    }

    private companion object {
        const val GROUND_TEST_TEXT = "Ground test not started — the command waited too long"
        const val SERVO_TEST_TEXT = "Servo test not started — the command waited too long"
    }
}
