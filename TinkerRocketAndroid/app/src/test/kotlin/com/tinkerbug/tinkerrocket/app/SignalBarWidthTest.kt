package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithTag
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.width
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.GnssReading
import com.tinkerbug.tinkerrocket.session.StrengthReading
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.GraphicsMode

/**
 * The Signal card's values hold their width.  The card's row of bars is centred,
 * so a value that gained a digit (-99 to -100 dBm, 9 to 10 satellites) moved
 * every bar sideways.
 */
@RunWith(AndroidJUnit4::class)
// Robolectric's default (legacy) graphics measure every string as zero wide, so
// every bar would come out at its track's 36 dp; native graphics measure text.
@GraphicsMode(GraphicsMode.Mode.NATIVE)
class SignalBarWidthTest {

    @get:Rule val compose = createComposeRule()

    /** Each value's bar, as the card draws it, side by side; their widths. */
    private fun widths(vararg bars: Pair<String, String?>): List<Dp> {
        compose.setContent {
            Column {
                bars.forEachIndexed { i, (value, floor) ->
                    Box(Modifier.testTag("bar$i")) {
                        SignalBar(
                            fraction = 0.5f,
                            color = Color.Green,
                            value = value,
                            label = "LoRa",
                            minWidthText = floor,
                        )
                    }
                }
            }
        }
        return bars.indices.map { compose.onNodeWithTag("bar$it").getUnclippedBoundsInRoot().width }
    }

    private fun link(dbm: Float?) = StrengthReading.text(dbm) to StrengthReading.MIN_WIDTH

    private fun gnss(satellites: Int) = GnssReading.bar(TelemetryData(numSats = satellites)) to GnssReading.BAR_MIN_WIDTH

    @Test
    fun without_a_floor_a_digit_more_is_wider() {
        // The measurement can see one character: the cases below mean something.
        val (one, two) = widths("-99 dBm" to null, "-100 dBm" to null)
        assertTrue("$one < $two", one < two)
    }

    @Test
    fun any_strength_draws_the_same_width() {
        val w = widths(link(-45f), link(-99f), link(-100f), link(-130f), link(null))
        assertEquals(1, w.distinct().size)
    }

    @Test
    fun any_number_of_satellites_draws_the_same_width() {
        val w = widths(gnss(0), gnss(1), gnss(9), gnss(10), gnss(35), gnss(99))
        assertEquals(1, w.distinct().size)
    }

    /** The arrow is 90 dp wide, and the page and the card take 32 dp at each side of a 360 dp phone. */
    @Test
    fun the_three_bars_leave_room_for_the_arrow() {
        val (lora, gnss, bluetooth) = widths(link(-100f), gnss(14), link(-60f))
        val all = lora + gnss + bluetooth + 90.dp
        assertTrue("$all", all <= 296.dp)
    }
}
