package com.tinkerbug.tinkerrocket.app

import com.tinkerbug.tinkerrocket.protocol.AntennaOffset
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * The GNSS antenna offset footer and inline error — the wording is iOS's
 * (`SettingsView.antennaOffsetFooter` / `antennaInputError`), and the status
 * it appends follows the GNSS log footer's rules.
 */
class AntennaOffsetCaptionTest {

    private val measured = AntennaOffset(true, 312, -25, 4)

    private fun caption(
        measuredShown: Boolean = false,
        profile: AntennaOffset = AntennaOffset.UNKNOWN,
        connected: Boolean = true,
        haveConfig: Boolean = true,
        reported: AntennaOffset? = AntennaOffset.UNKNOWN,
        fromFc: Boolean = true,
        receiver: String? = "mosaic-G5",
        inflight: Boolean = false,
    ): String = antennaOffsetCaption(
        measuredShown, profile, connected, haveConfig, reported, fromFc, receiver, inflight,
    )

    @Test
    fun unknown_explains_the_default_and_says_it_is_in_use() {
        val text = caption()
        assertTrue(text.startsWith("Unknown (the default): the flight computer allows for a GNSS antenna up to 30 cm"))
        assertTrue(text.endsWith(" In use by the flight computer."))
    }

    @Test
    fun measured_names_the_board_axes() {
        val text = caption(measuredShown = true, profile = measured, reported = measured)
        assertTrue(text.startsWith("From the flight computer’s IMU chip to the center of the GNSS antenna"))
        assertTrue("Z out of the component side" in text)
        assertTrue(text.endsWith(" In use by the flight computer."))
    }

    @Test
    fun a_different_report_is_said() {
        val text = caption(measuredShown = true, profile = measured, reported = AntennaOffset.UNKNOWN)
        assertTrue(text.endsWith(" The flight computer reports Unknown."))
        val other = caption(profile = AntennaOffset.UNKNOWN, reported = measured)
        assertTrue(other.endsWith(" The flight computer reports X 312, Y -25, Z 4 mm."))
    }

    @Test
    fun the_out_computers_copy_is_not_called_in_use() {
        // "antsrc":"oc" (or absent): the out computer's copy of what it last
        // relayed — the rail off, a flight computer too old to report it, or
        // the app's own mirror of a send before the readback lands.
        val sent = caption(measuredShown = true, profile = measured, reported = measured, fromFc = false)
        assertTrue(sent.endsWith(" Sent to the rocket; the flight computer has not reported it yet."))
        assertFalse("In use" in sent)
        val held = caption(profile = AntennaOffset.UNKNOWN, reported = measured, fromFc = false)
        assertTrue(held.endsWith(
            " The out computer holds X 312, Y -25, Z 4 mm; the flight computer has not reported it yet.",
        ))
        assertFalse("flight computer reports" in held)
    }

    @Test
    fun a_draft_is_not_sent_yet() {
        val text = caption(measuredShown = true, profile = AntennaOffset.UNKNOWN)
        assertTrue(text.endsWith(" Not sent yet: enter all three, then tap Done."))
        assertTrue(
            caption(measuredShown = true, profile = AntennaOffset.UNKNOWN, fromFc = false)
                .endsWith(" Not sent yet: enter all three, then tap Done."),
        )
    }

    @Test
    fun firmware_without_the_setting_and_flight_are_said() {
        assertTrue(caption(reported = null).endsWith(" Update this rocket’s firmware to use this setting."))
        assertTrue(caption(inflight = true).endsWith(" Locked while the rocket is flying."))
        // No readback yet, or not connected: no status at all, only the
        // explanation itself.
        val bare = caption(connected = false)
        assertTrue(bare.endsWith(" turns fast, as when the drogue opens."))
        assertEquals(bare, caption(haveConfig = false, reported = null))
        assertEquals(bare, caption(connected = false, reported = null))
        assertEquals(bare, caption(connected = false, reported = measured, fromFc = false, inflight = true))
    }

    @Test
    fun another_receiver_keeps_it_for_later() {
        val text = caption(receiver = "u-blox")
        assertTrue(text.endsWith(
            " Held by the flight computer. This receiver’s navigation filter does not use it; the rocket " +
                "keeps it for a mosaic-G5, PX100 or GNSS board.",
        ))
        assertFalse("In use" in text)
        assertFalse("does not use it" in caption(receiver = null))
        assertFalse("does not use it" in caption(receiver = ""))
    }

    @Test
    fun every_raw_nav_receiver_uses_it() {
        // #1797's follow-up: the PX1105R / PX100 and the GNSS board fly the
        // raw-GNSS filter too, which takes the offset; it said only the
        // mosaic-G5's
        for (receiver in listOf("mosaic-G5", "PX1105R", "gnss-sdr-dev")) {
            assertNull(receiver, antennaOffsetReceiverNote(receiver))
            assertTrue(receiver, caption(receiver = receiver).endsWith(" In use by the flight computer."))
        }
        for (receiver in listOf("u-blox", "LC86G")) {
            assertTrue(receiver, antennaOffsetReceiverNote(receiver) != null)
        }
    }

    @Test
    fun a_receiver_this_app_does_not_know_is_no_guess() {
        // a newer out computer may name a receiver this app has never heard
        // of: it may well fly the raw filter, so no note says otherwise
        assertNull(antennaOffsetReceiverNote("Quectel-LG290P"))
        assertTrue(caption(receiver = "Quectel-LG290P").endsWith(" In use by the flight computer."))
    }

    @Test
    fun inline_error_names_the_bad_fields() {
        assertNull(antennaInputError("312", "-25", "4"))
        assertEquals(
            "Board Y: enter whole millimeters from -2000 to 2000. Nothing is sent until all three are.",
            antennaInputError("312", "2001", "4"),
        )
        assertEquals(
            "Board X, Z: enter whole millimeters from -2000 to 2000. Nothing is sent until all three are.",
            antennaInputError("", "0", "1.5"),
        )
    }
}
