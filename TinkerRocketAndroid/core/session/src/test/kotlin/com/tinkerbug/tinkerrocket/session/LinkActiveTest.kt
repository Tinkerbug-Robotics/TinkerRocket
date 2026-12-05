package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertFalse
import kotlin.test.assertTrue

/**
 * #829: [FleetManager.linkActive] — the signal the foreground service keys on.
 *
 * The service used to key on [FleetManager.devices] and stop itself the moment
 * the map emptied. [FleetManager.handleDisconnect] removes the device BEFORE
 * the reconnect ladder starts, so on a single-device fleet every transient
 * drop tore down the service that exists to keep the process (and its BLE
 * links) alive — at exactly the moment the link needed recovering. Nothing
 * could restart it either: the only starter was a Compose LaunchedEffect,
 * which cannot re-run while the activity is stopped, and once it resumes the
 * ladder has refilled the map so the effect's key reads unchanged.
 *
 * The property these pin: linkActive must NOT dip false across a
 * drop-and-reconnect, and must still go false when the user walks away.
 *
 * Since the owner's no-auto-reconnect rule (2026-12-04) the only
 * drop-and-reconnect left is a firmware update's reboot, so these mark the
 * device with [FleetHarness.rebootExpected]; an ordinary drop releases the pin
 * (see [NoAutoReconnectTest]).
 */
class LinkActiveTest {

    @Test
    fun falseBeforeAnythingConnects() = runTest {
        val h = fleetHarness()
        assertFalse(h.fleet.linkActive.value)
    }

    @Test
    fun trueOnceConnected() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        assertTrue(h.fleet.linkActive.value)
    }

    /** The bug, stated directly, for the drop that still reconnects. */
    @Test
    fun staysTrueAcrossAnUpdateReboot() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.rebootExpected += "aa:01"

        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()

        assertTrue(
            h.fleet.devices.value.isEmpty(),
            "premise: the fleet DOES go empty — that is what the service saw",
        )
        assertTrue(
            h.fleet.linkActive.value,
            "the reboot reconnect is running; the process pin must not be released here",
        )
    }

    /** An ordinary drop reconnects nothing, so nothing is left to pin. */
    @Test
    fun goesFalseOnAnOrdinaryDropOfTheOnlyDevice() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()
        assertFalse(h.fleet.linkActive.value)
    }

    @Test
    fun staysTrueThroughFailingRebootAttempts_untilTheUpdateStopsWaiting() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.rebootExpected += "aa:01"
        h.transports.failAllConnects = true

        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()

        // The update's 60 s reboot window, across the 1,2,4,8,8,8 s attempts.
        repeat(4) {
            advanceTimeBy(10_000)
            runCurrent()
            assertTrue(h.fleet.linkActive.value, "must hold across every attempt")
        }

        // The update gives up: the reconnect stops at its next attempt and
        // releases the pin.
        h.rebootExpected.clear()
        advanceTimeBy(10_000)
        runCurrent()
        assertFalse(h.fleet.linkActive.value)
    }

    @Test
    fun staysTrueAcrossAFullDropAndReconnect() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.rebootExpected += "aa:01"

        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()
        assertTrue(h.fleet.linkActive.value)

        advanceTimeBy(2_000)
        runCurrent()
        assertTrue(
            h.fleet.devices.value.containsKey("aa:01"),
            "premise: the reboot reconnect lands on an early attempt",
        )
        assertTrue(h.fleet.linkActive.value)
    }

    // ---------------------------------------------------------- it still stops

    @Test
    fun goesFalseOnUserDisconnect() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.fleet.disconnect("aa:01")
        runCurrent()
        assertFalse(
            h.fleet.linkActive.value,
            "walking away is the one case that releases the process pin",
        )
    }

    @Test
    fun goesFalseOnDisconnectAll() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        discoverAndConnect(h, "bs:02", "TR-B-Base")
        h.fleet.disconnectAll()
        runCurrent()
        assertFalse(h.fleet.linkActive.value)
    }

    /**
     * A user disconnect must not release the pin while ANOTHER device is
     * still mid-reconnect — the naive "clear it in the user-disconnect branch"
     * fix gets this wrong.
     */
    @Test
    fun staysTrueWhenOneDeviceIsRebootingAndAnotherIsUserDisconnected() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        discoverAndConnect(h, "bs:02", "TR-B-Base")
        h.rebootExpected += "aa:01"

        // Rocket reboots after its update → its reconnect starts.
        h.transports.failAllConnects = true
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()

        // User walks away from the base station.
        h.fleet.disconnect("bs:02")
        runCurrent()

        assertTrue(h.fleet.devices.value.isEmpty(), "premise: no device is connected")
        assertTrue(
            h.fleet.linkActive.value,
            "the rocket's reboot reconnect is still trying — the update is not over",
        )
    }

    /**
     * Superseding a reconnect with a manual connect must leave the flag
     * consistent, not stranded true by the cancelled job.
     */
    @Test
    fun manualConnectDuringAReconnectSettlesTrueOnSuccess() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.rebootExpected += "aa:01"
        h.transports.failAllConnects = true
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()
        assertTrue(h.fleet.linkActive.value)

        h.transports.failAllConnects = false
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        assertTrue(h.fleet.devices.value.containsKey("aa:01"))
        assertTrue(h.fleet.linkActive.value)
    }
}
