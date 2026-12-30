package com.tinkerbug.tinkerrocket.app

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

/**
 * The hop line of a relayed rocket on the Details page.  iOS twin:
 * `HopBadgeTests`.
 */
class HopTextTest {

    private fun text(state: String, hopChannel: Int? = null, hopModeOn: Boolean = true, relayed: Boolean = true) =
        hopText(relayed, hopModeOn, hopChannel, state)

    /** "Armed" is the pyro state's word alone (docs/glossary.md, #2157). */
    @Test
    fun beforeTheChecksFinish_itHasNotStarted() {
        assertEquals("Hopping not started — starts when the checks finish", text("READY"))
        // The base station's own hop channel rides on the frame of a rocket that is not hopping yet.
        assertEquals(HOP_WAITING, text("READY", hopChannel = 30))
        assertEquals(HOP_WAITING, text("INITIALIZATION"))
    }

    @Test
    fun fromThePadOn_itHops() {
        assertEquals("Hopping — engaging…", text("PRELAUNCH"))
        for (state in listOf("PRELAUNCH", "INFLIGHT", "LANDED")) {
            assertEquals(state, "Frequency Hopping · Channel 12", text(state, hopChannel = 12))
        }
    }

    @Test
    fun oneChannelOrItsOwnLink_saysNothing() {
        assertNull(text("PRELAUNCH", hopChannel = 41, hopModeOn = false))
        assertNull(text("PRELAUNCH", relayed = false))
    }

    @Test
    fun noLineOfItSaysArmed() {
        for (state in listOf("READY", "INITIALIZATION", "PRELAUNCH", "INFLIGHT", "LANDED")) {
            for (channel in listOf(null, 12)) {
                assertEquals(false, text(state, channel).orEmpty().contains("armed", ignoreCase = true))
            }
        }
    }
}
