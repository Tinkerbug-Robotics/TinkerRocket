package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.test.assertCountEquals
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithContentDescription
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BoardText.ScanRow
import com.tinkerbug.tinkerrocket.session.DiscoveredDevice
import com.tinkerbug.tinkerrocket.session.PreflightAutoState
import com.tinkerbug.tinkerrocket.session.PreflightItem
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * #624: which status icons a screen reader should announce, and which it
 * should pass over in silence.
 *
 * There is one rule and it cuts both ways. An icon gets a contentDescription
 * when it is the ONLY thing on its row carrying that fact, and `null` when the
 * row already says it in words -- because a labelled-but-redundant icon makes
 * TalkBack announce the same thing twice, which is worse than silence.
 *
 * PR #1442 applied that rule by reading the source, could not run it, and got
 * two of four wrong: it labelled the scanner's device-type glyph and the
 * preflight complete tick, both of which sit beside text that already says the
 * same thing. Those two are now `null` again, and the cases below pin each
 * direction so the next reader does not have to re-derive it.
 */
@RunWith(AndroidJUnit4::class)
class StatusIconLabelTest {

    @get:Rule val compose = createComposeRule()

    private val bench = DiscoveredDevice(deviceId = "AA:BB:CC:DD:EE:FF", name = "TR-Bench", rssi = -55, knownType = null)

    // ---- silent: the row already says it ----

    @Test
    fun scanner_row_states_the_device_kind_in_words_and_the_glyph_stays_silent() {
        // The failure this guards against is the one #1442 shipped: the icon
        // labelled "Base Station" immediately before a text line reading
        // "Base Station".
        var row by mutableStateOf(ScanRow(BleDeviceType.ROCKET, "Beetle"))
        compose.setContent { DeviceRow(bench, row) {} }

        for ((type, word) in listOf(
            BleDeviceType.ROCKET to "Beetle",
            BleDeviceType.BASE_STATION to "Base Station",
            BleDeviceType.UNKNOWN to "TinkerRocket device",
        )) {
            row = ScanRow(type, word)
            compose.waitForIdle()
            // Said once, in words, by the subtitle.
            compose.onNodeWithText(word).assertIsDisplayed()
            // And not a second time by the icon.
            compose.onAllNodesWithContentDescription(word).assertCountEquals(0)
        }
    }

    @Test
    fun scanner_row_still_reads_out_the_device_name() {
        // Silencing the icon must not silence the row: the name and the kind
        // are both still reachable as text, and so is a board's rocket.
        compose.setContent {
            DeviceRow(bench, ScanRow(BleDeviceType.ROCKET, "Mantis", "Current Rocket: Atlas")) {}
        }
        for (words in listOf("TR-Bench", "Mantis", "Current Rocket: Atlas")) {
            compose.onNodeWithText(words).assertIsDisplayed()
        }
    }

    // ---- labelled: the glyph is the only signal ----

    @Test
    fun scanner_row_says_how_strong_the_signal_is() {
        // No words on the row say it. A connected board has the tick there.
        var device by mutableStateOf(bench)
        var connected by mutableStateOf(false)
        compose.setContent { DeviceRow(device, ScanRow(BleDeviceType.ROCKET, "Beetle"), connected) {} }

        for ((rssi, bars) in listOf(-40 to 4, -55 to 3, -70 to 2, -90 to 1)) {
            device = bench.copy(rssi = rssi)
            compose.waitForIdle()
            compose.onNodeWithContentDescription("Signal $bars of 4").assertIsDisplayed()
        }

        connected = true
        compose.waitForIdle()
        compose.onNodeWithContentDescription("Connected").assertIsDisplayed()
        compose.onAllNodesWithContentDescription("Signal", substring = true).assertCountEquals(0)
    }

    @Test
    fun manual_checklist_tick_says_whether_the_step_is_done() {
        // The only visual cue for a done step is a strikethrough on the title,
        // and strikethrough carries no semantics at all. Without this label a
        // checklist reads aloud identically whether or not anything is ticked.
        val item = PreflightItem(title = "Igniter continuity", detail = "beep test")
        var checked by mutableStateOf(false)
        compose.setContent { PreflightManualRunRow(item, checked) { checked = it } }

        compose.onNodeWithContentDescription("Not checked").assertIsDisplayed()

        checked = true
        compose.waitForIdle()
        compose.onNodeWithContentDescription("Checked").assertIsDisplayed()

        // The words never moved; only the tick did.
        compose.onNodeWithText("Igniter continuity").assertIsDisplayed()
    }

    @Test
    fun auto_step_status_names_each_state_it_can_report() {
        val item = PreflightItem(title = "GNSS fix")
        var state by mutableStateOf<PreflightAutoState>(PreflightAutoState.Good(null))
        compose.setContent { PreflightAutoRunRow(item, state) }

        compose.onNodeWithContentDescription("Verified").assertIsDisplayed()

        state = PreflightAutoState.Pending("waiting for 4 sats")
        compose.waitForIdle()
        compose.onNodeWithContentDescription("Not verified").assertIsDisplayed()

        state = PreflightAutoState.NotApplicable("no camera configured")
        compose.waitForIdle()
        compose.onNodeWithContentDescription("Not applicable").assertIsDisplayed()
    }

    @Test
    fun good_and_not_yet_recorded_is_the_one_auto_state_with_no_words_on_the_row() {
        // Every other state prints something underneath (a reason, or when it
        // was verified), so a screen reader gets something either way. A step
        // good right now, in the moment before the run records it, prints
        // only the item title, so its label is the sole evidence it passed.
        // This is the case that makes the whole auto-status label
        // load-bearing.
        val item = PreflightItem(title = "GNSS fix")
        var state by mutableStateOf<PreflightAutoState>(PreflightAutoState.Good(null))
        compose.setContent { PreflightAutoRunRow(item, state) }

        compose.onNodeWithContentDescription("Verified").assertIsDisplayed()
        compose.onAllNodesWithContentDescription("Not verified").assertCountEquals(0)

        state = PreflightAutoState.Pending("waiting for 4 sats")
        compose.waitForIdle()
        compose.onNodeWithText("waiting for 4 sats").assertIsDisplayed()
    }

    @Test
    fun a_held_auto_tick_says_that_it_is_held_and_why_the_app_cannot_look() {
        // The link is gone, the tick is not: the row keeps its time, names
        // what stopped the app looking, and is not said to be good now.
        val item = PreflightItem(title = "GNSS fix")
        val seenAt = System.currentTimeMillis()
        compose.setContent {
            PreflightAutoRunRow(item, PreflightAutoState.Held(seenAt, "Not connected"))
        }

        compose.onNodeWithContentDescription("Held").assertIsDisplayed()
        compose.onAllNodesWithContentDescription("Verified").assertCountEquals(0)
        compose.onNodeWithText("Held, verified ", substring = true).assertIsDisplayed()
        compose.onNodeWithText("Not connected", substring = true).assertIsDisplayed()
    }

    @Test
    fun the_ticks_of_a_flown_list_are_whole() {
        val item = PreflightItem(title = "GNSS fix")
        compose.setContent { PreflightAutoRunRow(item, PreflightAutoState.Held(System.currentTimeMillis(), null)) }

        compose.onNodeWithContentDescription("Verified").assertIsDisplayed()
        compose.onNodeWithText("Verified ", substring = true).assertIsDisplayed()
    }

    @Test
    fun a_step_the_rocket_reports_bad_loses_its_tick_and_says_when_it_was_good() {
        val item = PreflightItem(title = "Pyro continuity")
        val wasGood = System.currentTimeMillis()
        compose.setContent {
            PreflightAutoRunRow(item, PreflightAutoState.Lapsed(wasGood, "CH2 open"))
        }

        compose.onNodeWithContentDescription("No longer good").assertIsDisplayed()
        compose.onAllNodesWithContentDescription("Verified").assertCountEquals(0)
        compose.onNodeWithText("CH2 open. Was good", substring = true).assertIsDisplayed()
    }

    @Test
    fun a_reason_that_is_a_sentence_already_gets_no_second_full_stop() {
        var reason by mutableStateOf("Waiting to send: Pyro.")
        compose.setContent {
            PreflightAutoRunRow(
                PreflightItem(title = "Board settings confirmed"),
                PreflightAutoState.Lapsed(System.currentTimeMillis(), reason),
            )
        }
        compose.onNodeWithText("Waiting to send: Pyro. Was good", substring = true).assertIsDisplayed()

        reason = "Sending the rocket's settings to this board: Pyro..."
        compose.waitForIdle()
        compose.onNodeWithText("$reason Was good", substring = true).assertIsDisplayed()
    }

    @Test
    fun a_hand_tick_shows_when_it_was_made() {
        val item = PreflightItem(title = "Igniter continuity")
        // 10:42 on a day long past, so the row must show the date too.
        val at = java.time.ZonedDateTime
            .of(2026, 3, 14, 10, 42, 0, 0, java.time.ZoneId.systemDefault())
            .toInstant().toEpochMilli()
        compose.setContent { PreflightManualRunRow(item, checked = true, checkedAtMs = at) {} }

        compose.onNodeWithContentDescription("Checked").assertIsDisplayed()
        compose.onNodeWithText("Mar 14", substring = true).assertIsDisplayed()
    }

    @Test
    fun the_auto_bolt_is_labelled_because_nothing_else_marks_a_step_automatic() {
        // Manual and auto steps are told apart by this bolt alone -- no text
        // on either row says which kind it is. An earlier draft of this suite
        // assumed the bolt was decorative and failed here, which is the point:
        // the rule is "is this fact anywhere else on the row", not a guess.
        compose.setContent {
            PreflightAutoRunRow(
                PreflightItem(title = "GNSS fix"),
                PreflightAutoState.Pending("waiting for 4 sats"),
            )
        }
        compose.onNodeWithContentDescription("Auto").assertIsDisplayed()
    }
}
