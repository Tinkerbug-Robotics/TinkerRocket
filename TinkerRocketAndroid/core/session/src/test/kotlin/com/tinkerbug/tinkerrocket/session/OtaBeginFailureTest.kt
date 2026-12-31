package com.tinkerbug.tinkerrocket.session

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

/**
 * The words an operator reads after trying to flash a flight computer that
 * did not answer: most likely one that is stuck booting.  iOS twin:
 * OTABeginFailureTests.swift.
 */
class OtaBeginFailureTest {

    @Test
    fun aSilentFlightComputerIsNamedAndTheWayOutIsSaid() {
        val s = OtaBeginFailure.flightComputer(timeoutS = 20)
        assertTrue(s.startsWith("The flight computer did not answer within 20s."), s)
        assertTrue(s.contains("rescue mode"), s)
        assertTrue(s.contains("USB"), s)
    }

    @Test
    fun theOtherUnitsHaveTheirOwnSentence() {
        // #2157, GAP-U7: once "Device did not accept OTA_BEGIN within 5s".
        assertEquals(
            "The out computer did not answer within 5 s, so the update did not start. " +
                "It keeps the firmware it had. Try again.",
            UpdateFailureText.startNotAnswered(UpdateUnit.OUT_COMPUTER, 5).message,
        )
        assertEquals(
            OtaBeginFailure.flightComputer(20),
            UpdateFailureText.startNotAnswered(UpdateUnit.FLIGHT_COMPUTER, 20).message,
        )
    }

    @Test
    fun bothPlatformsSayTheSameThing() {
        // Pinned verbatim so a wording edit on one platform fails here until the
        // iOS twin (OTABeginFailureTests.testWordingMatchesAndroid) matches.
        assertEquals(
            "The flight computer did not answer within 20s. It takes updates once it is " +
                "running, or in rescue mode, but not while it is still starting up. Firmware " +
                "with rescue mode switches to it about two minutes after a stalled start; try " +
                "again then. Older firmware needs a USB flash.",
            OtaBeginFailure.flightComputer(timeoutS = 20),
        )
    }
}
