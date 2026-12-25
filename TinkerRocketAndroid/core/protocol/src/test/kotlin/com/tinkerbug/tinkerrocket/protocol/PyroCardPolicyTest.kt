package com.tinkerbug.tinkerrocket.protocol

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * #838 item 7 — the pyro card was hidden entirely on base-station links,
 * justified by a comment that misstated what iOS does.
 *
 * The Android dashboard wrapped the whole section in
 * `if (!session.isBaseStation)` with the comment "direct rocket links only —
 * iOS hides pyro on BS links". iOS does the OPPOSITE: it renders
 * `PyroChannelsView(relayMode: true)` on a base-station link, with continuity
 * from the relayed health scorecard.
 *
 * So the comment both misdescribed the reference implementation and disguised
 * a missing safety display as deliberate parity. In the standard pad
 * configuration — rocket relaying over LoRa to a base station the phone is
 * paired to over BLE — the Android operator had NO continuity readout at all,
 * on the only link available at the pad, and the next maintainer reading that
 * comment would have believed the gap was intentional.
 *
 * `pyroContinuityOf` already resolved the relay path correctly (see
 * PyroContinuityTest). Nothing on that screen ever called it with
 * `isBaseStation = true`, because nothing rendered.
 */
class PyroCardPolicyTest {

    /** THE regression. */
    @Test
    fun theCardShowsOnBothLinkTypes() {
        assertTrue(PyroCardPolicy.showCard())
    }

    /**
     * The badge must be visible on a relay without waiting for `armed` — which
     * does not exist there, so gating on it hid the readout permanently.
     */
    @Test
    fun theBadgeIsAlwaysRevealedOnARelay() {
        for (ch in 1..4) {
            assertTrue(
                PyroCardPolicy.revealed(isBaseStation = true, armed = false,
                                        testedChannel = 0, channel = ch),
                "channel $ch would never show a continuity reading over LoRa",
            )
        }
    }

    /** Direct links keep the reveal ladder they had. */
    @Test
    fun aDirectLinkRevealsOnlyWhenArmedOrJustTested() {
        assertFalse(PyroCardPolicy.revealed(false, armed = false, testedChannel = 0, channel = 1))
        assertTrue(PyroCardPolicy.revealed(false, armed = true, testedChannel = 0, channel = 1))
        assertTrue(PyroCardPolicy.revealed(false, armed = false, testedChannel = 1, channel = 1))
        // Single-reveal: another tile's test does not reveal this one.
        assertFalse(PyroCardPolicy.revealed(false, armed = false, testedChannel = 2, channel = 1))
    }

    /**
     * armed/fired do not exist on the relay path — the LoRa downlink carries
     * no pyro_status — so a zeroed field must not render as a measurement.
     */
    @Test
    fun armedAndFiredAreDirectLinkOnly() {
        assertFalse(PyroCardPolicy.armed(isBaseStation = true, telemetryArmed = true))
        assertFalse(PyroCardPolicy.fired(isBaseStation = true, telemetryFired = true))
        assertTrue(PyroCardPolicy.armed(isBaseStation = false, telemetryArmed = true))
        assertTrue(PyroCardPolicy.fired(isBaseStation = false, telemetryFired = true))
    }

    /**
     * #1650: on a relay the button is the stand-back LoRa test, and the only
     * gate is the relay path: a fresh focused rocket whose ID is not shared.
     * The rail, armed and fired bits never cross LoRa, so they cannot gate it
     * (a zeroed rail bit must not hide the test).
     */
    @Test
    fun relayTestButtonFollowsThePathOnly() {
        assertFalse(PyroCardPolicy.showTestButton(
            isBaseStation = true, armed = false, fired = false,
            inflight = false, powerPinOn = true, pathReady = false))
        assertTrue(PyroCardPolicy.showTestButton(
            isBaseStation = true, armed = false, fired = false,
            inflight = false, powerPinOn = false, pathReady = true))
    }

    /** Every gate counts on a direct link, the rail included. */
    @Test
    fun theDirectLinkTestButtonNeedsEveryGate() {
        fun gate(armed: Boolean = false, fired: Boolean = false,
                 inflight: Boolean = false, power: Boolean = true, path: Boolean = true) =
            PyroCardPolicy.showTestButton(false, armed, fired, inflight, power, path)

        assertTrue(gate())
        assertFalse(gate(armed = true))
        assertFalse(gate(fired = true))
        assertFalse(gate(inflight = true))
        // The OC refuses cmd 35 with the rail off — a queued ARM pulse would
        // deliver at the next power-on.
        assertFalse(gate(power = false))
        // It sends a file, or nothing: the ARM pulse would come at the end of it.
        assertFalse(gate(path = false))
    }

    /**
     * A relay never receives the cmd-20 readback, so the followed board's own
     * bound settings stand in (#1676), never the active profile: what the app
     * believes it pushed, not what the rocket echoed.
     */
    @Test
    fun configComesFromTheBoundSettingsOnARelayAndTheRocketOnADirectLink() {
        assertEquals(PyroCardPolicy.ConfigSource.BOUND_PROFILE,
                     PyroCardPolicy.configSource(isBaseStation = true))
        assertEquals(PyroCardPolicy.ConfigSource.ROCKET_READBACK,
                     PyroCardPolicy.configSource(isBaseStation = false))
    }

    /**
     * #1676: a relayed board never on a direct link has no bound settings.
     * Its tiles say "Trigger unknown" (not "Disabled", which would claim a
     * reading) and one line says how to load them (iOS unboundRelayPyroNote),
     * or why the app does not send them to the board.
     */
    @Test
    fun anUnboundRelay_saysItsTriggersAreUnknown() {
        assertEquals(
            "Trigger settings unknown. Connect to this rocket over Bluetooth once to load them, or set them in its " +
                "settings.",
            PyroCardPolicy.unboundNote(isBaseStation = true, settingsKnown = false),
        )
        val why = "Pyro 1 not sent."
        assertEquals(why, PyroCardPolicy.unboundNote(isBaseStation = true, settingsKnown = false, notSent = why))
        for (notSent in listOf(null, why)) {
            assertNull(PyroCardPolicy.unboundNote(isBaseStation = true, settingsKnown = true, notSent))
            assertNull(PyroCardPolicy.unboundNote(isBaseStation = false, settingsKnown = false, notSent))
        }

        val trigger = { "150m on descent" }
        assertEquals("Trigger unknown", PyroCardPolicy.tileText(true, settingsKnown = false, enabled = false, trigger))
        assertEquals("Trigger unknown", PyroCardPolicy.tileText(true, settingsKnown = false, enabled = true, trigger))
        assertEquals("150m on descent", PyroCardPolicy.tileText(true, settingsKnown = true, enabled = true, trigger))
        assertEquals("Disabled", PyroCardPolicy.tileText(true, settingsKnown = true, enabled = false, trigger))
        assertEquals("Disabled", PyroCardPolicy.tileText(false, settingsKnown = true, enabled = false, trigger))
    }

    /** The relay title says where the numbers came from. */
    @Test
    fun theTitleDistinguishesTheLink() {
        assertEquals("Pyro Channels (via LoRa)", PyroCardPolicy.title(true, armed = false))
        assertEquals("Pyro Channels", PyroCardPolicy.title(false, armed = false))
        assertEquals("Pyro Channels — ARMED", PyroCardPolicy.title(false, armed = true))
        // ARMED cannot appear on a relay: armed() already forced it false, and
        // claiming ARMED from a link that cannot report it would be worse than
        // showing nothing.
        assertEquals("Pyro Channels (via LoRa)", PyroCardPolicy.title(true, armed = true))
    }

    /**
     * #1231: the provenance line under the tiles.  Silent exactly when the
     * tiles are the flight computer's own stored configuration; never on a
     * relay, whose tiles are the profile by construction.
     */
    @Test
    fun theProvenanceNoteSpeaksOnlyWhenTheTilesAreNotTheFlightComputers() {
        fun note(cfg: RocketConfig?, power: Boolean = true, relay: Boolean = false, inRocket: Boolean = true) =
            PyroCardPolicy.provenanceNote(relay, cfg, power, inRocket)

        assertNull(note(null))
        val fc = RocketConfig(pyroSource = PyroConfigSource.FLIGHT_COMPUTER,
                              pyroStoredOnFlightComputer = true)
        assertNull(note(fc))
        assertNull(note(fc.copy(pyroStoredOnFlightComputer = null)))
        assertEquals("Flight computer has no deployment settings. Set a channel to store them.",
                     note(fc.copy(pyroStoredOnFlightComputer = false)))
        // A board in no rocket has no channel to set.
        assertNull(note(fc.copy(pyroStoredOnFlightComputer = false), inRocket = false))
        val oc = RocketConfig(pyroSource = PyroConfigSource.OUT_COMPUTER_CACHE)
        assertEquals("Not confirmed by the flight computer.", note(oc, power = true))
        assertEquals("Not confirmed by the flight computer.", note(oc, power = true, inRocket = false))
        assertEquals("Flight computer is off. Showing the last settings it reported.",
                     note(oc, power = false))
        assertEquals("Not confirmed by the flight computer.",
                     note(RocketConfig(pyroSource = PyroConfigSource.UNKNOWN)))
        assertNull(note(oc, relay = true))
        assertNull(note(fc.copy(pyroStoredOnFlightComputer = false), relay = true))
    }
}
