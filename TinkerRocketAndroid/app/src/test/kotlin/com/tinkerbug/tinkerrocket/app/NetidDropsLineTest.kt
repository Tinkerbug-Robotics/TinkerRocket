package com.tinkerbug.tinkerrocket.app

import com.tinkerbug.tinkerrocket.session.AppNetwork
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
                "Connect to that board and tap \"Set Rocket to …\" in Settings ▸ Network, " +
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
                "To move this base station to ID 153, tap \"Set Base Station to …\" in Settings ▸ Network, " +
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
                "Connect to the board and tap \"Set Rocket to …\" in Settings ▸ Network, " +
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
                "Connect to that board and tap \"Set Rocket to …\" in Settings ▸ Network, " +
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
            "The rocket is on a different network ID and can't hear your other devices. " +
                "Tap \"Set Rocket to …\" to move it to your network.",
            NetworkCopy.settingsFooter(rocketIsOff = true, stationIsOff = false),
        )
        assertEquals(
            "The base station is on a different network ID and can't hear your other devices. " +
                "Tap \"Set Base Station to …\" to move it to your network.",
            NetworkCopy.settingsFooter(rocketIsOff = false, stationIsOff = true),
        )
        assertEquals(
            "The rocket and the base station are not on your network ID. " +
                "Tap \"Set Rocket to …\" and \"Set Base Station to …\" to move them to it.",
            NetworkCopy.settingsFooter(rocketIsOff = true, stationIsOff = true),
        )
        assertEquals(
            "Devices only hear each other on the same network ID. " +
                "If another flyer at the field uses the same ID, pick another under Change Network.",
            NetworkCopy.settingsFooter(rocketIsOff = false, stationIsOff = false),
        )
    }

    @Test
    fun settingsRows_sameWordsAsIos() {
        assertEquals("Tinkerbug · 153", NetworkCopy.nameAndId("Tinkerbug", 153))
        assertEquals("ID 153", NetworkCopy.nameAndId("", 153))
        assertEquals("Not Set", NetworkCopy.nameAndId("", 0))
        assertEquals("Set Rocket to \"Tinkerbug\" (ID 153)", NetworkCopy.moveBoard("Rocket", "Tinkerbug", 153))
        assertEquals("Set Base Station to ID 153", NetworkCopy.moveBoard("Base Station", "", 153))
    }

    // ── The Network page (user 2026-12-27) ───────────────────────────────

    @Test
    fun thePagesRows_sameWordsAsIos() {
        assertEquals("Change Network", NetworkCopy.CHANGE_NETWORK)
        assertEquals("Network", NetworkCopy.PAGE_TITLE)
        assertEquals("Name", NetworkCopy.ROW_NAME)
        assertEquals("ID", NetworkCopy.ROW_ID)
        assertEquals("Not Set", NetworkCopy.NOT_SET)
        assertEquals("Your Network", NetworkCopy.YOUR_NETWORK)
        assertEquals("This Device", NetworkCopy.THIS_DEVICE)
        assertEquals("Change name or ID…", NetworkCopy.CHANGE_NAME_OR_ID)
        assertEquals("Pick another ID", NetworkCopy.PICK_ANOTHER_ID)
        assertEquals("The ID is a number from 1 to 255.", NetworkCopy.ID_INVALID)
        assertEquals("Devices", NetworkCopy.DEVICES_HEADER)
        assertEquals("No devices yet.", NetworkCopy.NO_DEVICES)
        assertEquals("Move all devices to ID 42", NetworkCopy.moveAll(42))
    }

    @Test
    fun thePagesFooter_saysWhatSavingAnotherIdDoes() {
        val base = "Devices only hear each other on the same network ID. " +
            "The name is this app's label for it; another phone you fly with needs the same ID."
        val pick = "$base If another flyer at the field uses the same ID, pick another."
        assertEquals(pick, NetworkCopy.networkFooter(savedId = 42, typedId = null))
        // The saved one, typed again.
        assertEquals(pick, NetworkCopy.networkFooter(savedId = 42, typedId = 42))
        // No network yet: no devices on one.
        assertEquals(pick, NetworkCopy.networkFooter(savedId = 0, typedId = 9))
        assertEquals(
            "$base Saving changes this app only: your devices keep the ID they have until you move them below.",
            NetworkCopy.networkFooter(savedId = 42, typedId = 9),
        )
    }

    @Test
    fun aBoardsLine() {
        assertEquals("On this network", NetworkCopy.boardState(AppNetwork.BoardState.On))
        assertEquals("On ID 7", NetworkCopy.boardState(AppNetwork.BoardState.Other(7)))
        assertEquals("Not on a network yet", NetworkCopy.boardState(AppNetwork.BoardState.Other(0)))
        assertEquals(
            "On ID 7 until its next Bluetooth connection",
            NetworkCopy.boardState(AppNetwork.BoardState.Queued(7)),
        )
        assertEquals(
            "Moves here at its next Bluetooth connection",
            NetworkCopy.boardState(AppNetwork.BoardState.Queued(0)),
        )
        assertEquals(
            "Set to move to ID 9 at its next Bluetooth connection",
            NetworkCopy.boardState(AppNetwork.BoardState.Leaving(9)),
        )
        assertEquals("Not read yet", NetworkCopy.boardState(AppNetwork.BoardState.Unread))
        assertEquals("On ID 7, its owner's network", NetworkCopy.boardState(AppNetwork.BoardState.Anothers(7)))
        assertEquals("Not on a network yet", NetworkCopy.boardState(AppNetwork.BoardState.Anothers(0)))
    }

    @Test
    fun theLineUnderTheBoards() {
        val relay = "A base station can't pass a new network ID on to a rocket, so connect each one once."
        assertEquals(
            "Connect to a board or base station and set it up to add it here.",
            NetworkCopy.devicesFooter(toMove = 0, queued = 0, total = 0),
        )
        assertEquals(
            "All your devices are on this network.",
            NetworkCopy.devicesFooter(toMove = 0, queued = 0, total = 3),
        )
        assertEquals(
            "1 device is on a different network ID and can't hear the others. " +
                "Connected ones move now; the rest at their next connect.",
            NetworkCopy.devicesFooter(toMove = 1, queued = 0, total = 3),
        )
        assertEquals(
            "1 device moves at its next Bluetooth connection. $relay",
            NetworkCopy.devicesFooter(toMove = 0, queued = 1, total = 3),
        )
        assertEquals(
            "2 devices are on a different network ID and can't hear the others. " +
                "Connected ones move now; the rest at their next connect. " +
                "2 devices move at their next Bluetooth connection. $relay",
            NetworkCopy.devicesFooter(toMove = 2, queued = 2, total = 5),
        )
    }
}
