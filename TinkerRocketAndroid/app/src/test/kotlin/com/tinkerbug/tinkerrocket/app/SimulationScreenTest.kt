package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performScrollTo
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.TinkerRocketTheme
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Test
import org.junit.runner.RunWith
import java.io.File

/**
 * The simulation page says why it cannot start (iOS `SimulationView`), in the
 * words both apps share (checklist.json, "sim").
 */
@RunWith(AndroidJUnit4::class)
class SimulationScreenTest : BoardTestBench() {

    private val shared: Map<Boolean, String> by lazy {
        val file = File(checkNotNull(System.getProperty("tr.appBehaviorFixtures"))).resolve("checklist.json")
        val cases = JSONObject(file.readText()).getJSONArray("sim")
        (0 until cases.length()).map(cases::getJSONObject).associate { it.getBoolean("steers") to it.getString("text") }
    }

    @Test
    fun theWordsOfTheSharedFile() {
        assertEquals(setOf(true, false), shared.keys)
        for ((steers, text) in shared) assertEquals(text, simNeedsPad(steers))
    }

    @Test
    fun offThePad_itSaysSo_andOnABeetleNothingOfFins() {
        val board = Board("BOARD1")
        show { TinkerRocketTheme { SimulationScreen(board.session, onBack = {}) } }
        val launch = compose.onNodeWithText("🔥 Launch Simulation")
        board.saysItIs("Dart", fcBoard = "M3")
        board.says("""{"st":"LANDED","fs":16}""")
        compose.waitForIdle()
        launch.performScrollTo().assertIsNotEnabled()
        assertEquals(listOf(0, 1), listOf(true, false).map { count(shared.getValue(it)) })

        board.telemetry()
        compose.waitForIdle()
        launch.performScrollTo().assertIsEnabled()
        assertEquals(listOf(0, 0), listOf(true, false).map { count(shared.getValue(it)) })
    }
}
