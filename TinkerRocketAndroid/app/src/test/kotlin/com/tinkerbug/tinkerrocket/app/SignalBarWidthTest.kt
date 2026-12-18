package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithTag
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.width
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.SignalQuality
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.GraphicsMode

/**
 * The signal card's LoRa value holds its width while the base station hops.
 * The card's row of bars is centred, so a value that gained a digit (channel
 * 9 to 10, RSSI -99 to -100) moved every bar sideways on each hop.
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
                            quality = SignalQuality.GOOD,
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

    private fun lora(rssi: Float?, ch: Int?) =
        loraValueText(rssi, ch) to loraMinWidthText(hopping = ch != null)

    @Test
    fun the_text_is_what_it_was() {
        assertEquals("-85 ch7", loraValueText(-85f, 7))
        assertEquals("-85 ch12", loraValueText(-85f, 12))
        assertEquals("-85", loraValueText(-85.4f, null))
        assertEquals("——", loraValueText(null, 3))
    }

    @Test
    fun without_a_floor_a_digit_more_is_wider() {
        // The measurement can see one character: the cases below mean something.
        val (one, two) = widths("-85 ch7" to null, "-85 ch12" to null)
        assertTrue("$one < $two", one < two)
    }

    @Test
    fun hopping_one_and_two_digit_channels_draw_the_same_width() {
        val w = widths(lora(-85f, 7), lora(-85f, 12), lora(-100f, 12), lora(-45f, 3))
        assertEquals(1, w.distinct().size)
    }

    @Test
    fun not_hopping_minus_99_and_minus_100_draw_the_same_width() {
        val w = widths(lora(-45f, null), lora(-99f, null), lora(-100f, null))
        assertEquals(1, w.distinct().size)
    }

    @Test
    fun the_gnss_count_never_sets_the_width() {
        // The bar's 36 dp track is wider than any count, so 9 to 10 moves nothing
        // and the count needs no floor. A bigger value font would change that.
        val w = widths("0" to null, "9" to null, "10" to null, "35" to null, "99" to null)
        assertEquals(1, w.distinct().size)
    }

    @Test
    fun a_value_past_the_floor_widens_the_bar_rather_than_clipping() {
        // a three-digit channel (125 kHz) at -100 dBm or below
        val (floor, past) = widths(lora(-85f, 12), lora(-100f, 130))
        assertTrue("$floor < $past", floor < past)
    }
}
