package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertTrue

/** #1676 item 7: the Transmit Slots switch's gate and footer (iOS SettingsView). */
class LoraTxSlotsTest {

    private fun bs(lts: Boolean?, sf: Int? = 8) = RocketConfig(loraTxSlots = lts, loraSF = sf)

    @Test
    fun supported_onlyWhenTheBaseStationReportsLts() {
        assertFalse(LoraTxSlots.supported(null), "no readback yet")
        assertFalse(LoraTxSlots.supported(bs(lts = null)), "older firmware: never sent cmd 82")
        assertTrue(LoraTxSlots.supported(bs(lts = true)))
        assertTrue(LoraTxSlots.supported(bs(lts = false)))
    }

    @Test
    fun shown_onABaseStationOnAFixedChannelOnly() {
        assertTrue(LoraTxSlots.shown(isBaseStation = true, hopping = false))
        assertFalse(LoraTxSlots.shown(isBaseStation = true, hopping = true), "no slots while hopping")
        assertFalse(LoraTxSlots.shown(isBaseStation = false, hopping = false))
    }

    @Test
    fun footer_saysWhatTheSwitchDoes_andWhenItApplies() {
        val whenText = "Works only on a fixed channel at SF8."
        assertEquals(
            "Each board (Board IDs 1-3) gets its own time slot, so up to three share the channel " +
                "without colliding. $whenText",
            LoraTxSlots.footer(connected = true, config = bs(lts = true), on = true),
        )
        assertEquals(
            "Rockets transmit on their own timing. Fine for one; with several, packets collide. $whenText",
            LoraTxSlots.footer(connected = true, config = bs(lts = false), on = false),
        )
        assertEquals(
            "On, but inactive at SF9. $whenText",
            LoraTxSlots.footer(connected = true, config = bs(lts = true, sf = 9), on = true),
        )
        assertEquals(
            "Update this base station’s firmware to use transmit slots.",
            LoraTxSlots.footer(connected = true, config = bs(lts = null), on = true),
        )
        // Before the readback, or off the link, it describes the setting
        // rather than blaming the firmware.
        assertTrue(LoraTxSlots.footer(connected = true, config = null, on = true).startsWith("Each board"))
        assertTrue(LoraTxSlots.footer(connected = false, config = bs(lts = null), on = true).startsWith("Each board"))
    }
}
