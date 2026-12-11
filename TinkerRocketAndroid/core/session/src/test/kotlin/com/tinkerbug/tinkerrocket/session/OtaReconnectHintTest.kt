package com.tinkerbug.tinkerrocket.session

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * The line under a failed update once the phone has lost the device.
 * iOS twin: OTAReconnectHintTests.swift.
 */
class OtaReconnectHintTest {

    @Test
    fun nothingIsAddedWhileThePhoneIsStillConnected() {
        assertNull(OtaReconnectHint.forFailedUpdate(isConnected = true))
    }

    @Test
    fun aDroppedLinkSaysToReconnectFirst() {
        val s = OtaReconnectHint.forFailedUpdate(isConnected = false)
        assertNotNull(s)
        assertTrue(s.contains("no longer connected"), s)
        assertTrue(s.contains("does not reconnect by itself"), s)
        assertTrue(s.contains("Connect to it again"), s)
    }

    @Test
    fun bothPlatformsSayTheSameThing() {
        // Pinned verbatim so a wording edit on one platform fails here until the
        // iOS twin (OTAReconnectHintTests.testWordingMatchesAndroid) matches.
        assertEquals(
            "Your phone is no longer connected to this device, and the app does not " +
                "reconnect by itself. Connect to it again before you retry the update.",
            OtaReconnectHint.forFailedUpdate(isConnected = false),
        )
    }
}
