package com.tinkerbug.tinkerrocket.app

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

/**
 * #1650: the base station's network-ID drop line (iOS SignalStrengthView).
 * Another pair on its own network ID is normal traffic while the base station
 * tracks its rocket; the same drops while it hears no rocket are the fault the
 * counter exists for, and must read as one.
 *
 * 2026-12-11: a rocket on network ID 153 and a base station on 240. The line
 * said only "Network ID mismatch … Check Settings ▸ Network", so it now names
 * the ID the base station hears ("nidh"), its own, and the fix. The words are
 * pinned verbatim here and in iOS NetworkCopyTests: change both or neither.
 */
class NetidDropsLineTest {

    private fun line(
        drops: Int?,
        heard: Int? = null,
        baseId: Int = 0,
        appId: Int = 0,
        trackingHealthy: Boolean = false,
    ) = NetworkCopy.dropLine(drops, heard, baseId, appId, trackingHealthy)

    @Test
    fun nothingDropped_noLine() {
        assertNull(line(null))
        assertNull(line(0, heard = 153, baseId = 240, appId = 240))
    }

    @Test
    fun whileTracking_itIsInformation() {
        val (text, warn) = line(4, trackingHealthy = true)!!
        assertFalse(warn)
        assertEquals("Hearing 4 packets from other networks. Normal if another pair is nearby.", text)
    }

    @Test
    fun whileTracking_itNamesTheNetworkItHears() {
        val (text, warn) = line(1, heard = 77, baseId = 240, appId = 240, trackingHealthy = true)!!
        assertFalse(warn)
        assertEquals("Hearing 1 packet from network ID 77. Normal if another pair is nearby.", text)
    }

    /** The 2026-12-11 bench, with the base station on the app's network. */
    @Test
    fun theRocketIsOffTheNetwork_connectToIt() {
        val (text, warn) = line(37, heard = 153, baseId = 240, appId = 240)!!
        assertTrue(warn)
        assertEquals(
            "Network ID mismatch: this base station is on ID 240 and dropped 37 packets from ID 153. " +
                "Connect to that rocket and tap \"Set device to …\" in its Settings ▸ Network, " +
                "or tap \"Move all devices to ID 240\" in My Devices.",
            text,
        )
    }

    /** The same bench the other way round: the base station is the stray. */
    @Test
    fun theBaseStationIsOffTheNetwork_moveIt() {
        val (text, warn) = line(37, heard = 153, baseId = 240, appId = 153)!!
        assertTrue(warn)
        assertEquals(
            "Network ID mismatch: this base station is on ID 240 and dropped 37 packets from ID 153. " +
                "To move this base station to ID 153, tap \"Set device to …\" in Settings ▸ Network, " +
                "or tap \"Move all devices to ID 153\" in My Devices.",
            text,
        )
    }

    /** Older base station firmware sends the count without the ID. */
    @Test
    fun olderFirmware_noHeardId() {
        val (text, warn) = line(4, baseId = 240, appId = 240)!!
        assertTrue(warn)
        assertEquals(
            "Network ID mismatch: 4 packets dropped. " +
                "Connect to the rocket and tap \"Set device to …\" in its Settings ▸ Network, " +
                "or tap \"Move all devices to ID 240\" in My Devices.",
            text,
        )
    }

    /** No identity readback yet: say what it heard, not a guessed own ID. */
    @Test
    fun ownIdNotReadYet() {
        val (text, _) = line(2, heard = 0, baseId = 0, appId = 240)!!
        assertEquals(
            "Network ID mismatch: this base station dropped 2 packets from ID 0. " +
                "Connect to that rocket and tap \"Set device to …\" in its Settings ▸ Network, " +
                "or tap \"Move all devices to ID 240\" in My Devices.",
            text,
        )
    }

    @Test
    fun noAppNetwork_pointsAtMyDevices() {
        val (text, _) = line(5, heard = 153, baseId = 240, appId = 0)!!
        assertEquals(
            "Network ID mismatch: this base station is on ID 240 and dropped 5 packets from ID 153. " +
                "Give all your devices one network in My Devices.",
            text,
        )
    }

    @Test
    fun settingsFooter_sameWordsAsIos() {
        assertEquals(
            "This device is on a different network ID and can't hear your other devices. " +
                "Tap \"Set device to …\" to move it to your network.",
            NetworkCopy.settingsFooter(mismatch = true),
        )
        assertEquals(
            "Devices only hear each other on the same network ID. Rename your network in My Devices.",
            NetworkCopy.settingsFooter(mismatch = false),
        )
    }
}
