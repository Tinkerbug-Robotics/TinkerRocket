package com.tinkerbug.tinkerrocket.app

import com.tinkerbug.tinkerrocket.session.AppNetwork
import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * The network-ID words of Settings › Network and its page (NetworkCopy), pinned
 * verbatim here and in iOS NetworkCopyTests: change both or neither.  The base
 * station's line for another network's packets is in RadioLinesTest.
 */
class NetworkCopyTest {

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
