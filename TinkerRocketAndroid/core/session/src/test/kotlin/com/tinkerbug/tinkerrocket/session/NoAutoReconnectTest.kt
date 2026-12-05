package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.advanceUntilIdle
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertSame
import kotlin.test.assertTrue

/**
 * Owner's rule, 2026-12-04: once a board's link drops, the board stays
 * disconnected until the user connects to it again by hand.
 *
 * Before, every unexpected drop started a reconnect ladder (eight timed
 * attempts, then an unbounded scan-sighting wait and an `autoConnect = true`
 * connect), and a cold start or a configuration change re-ran a scan-and-connect
 * to the last device (#633). With one board on a good link and another on an
 * intermittent one, the flaky board kept popping back. The only automatic
 * reconnect left is a firmware update's reboot ([RebootReconnectTest]).
 *
 * iOS twin: BLEFleetLinkDropTests.
 */
class NoAutoReconnectTest {

    /** THE rule, stated directly. */
    @Test
    fun aDrop_leavesTheBoardDisconnected_andNeverReconnects() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Flaky")
        val connectsBefore = h.transports.calls.size
        val scansBefore = h.scanner.totalCollections

        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()
        advanceTimeBy(600_000)
        runCurrent()

        assertEquals(connectsBefore, h.transports.calls.size, "no reconnect attempt")
        assertEquals(scansBefore, h.scanner.totalCollections, "no scan to find it again")
        assertFalse(h.fleet.isScanning.value)
        assertTrue(h.fleet.devices.value.isEmpty())
        assertNull(h.fleet.activeDeviceId.value)
        assertFalse(h.fleet.isReconnecting.value)
        assertFalse(h.fleet.linkActive.value, "nothing left to keep the process up for")
        assertEquals("Disconnected from TR-R-Flaky", h.fleet.statusMessage.value,
            "not 'Reconnecting (1/8)…'")
    }

    /** Every drop, not just the first: the old ladder restarted on each one. */
    @Test
    fun repeatedDrops_neverReconnect() = runTest {
        val h = fleetHarness()
        repeat(3) {
            discoverAndConnect(h, "aa:01", "TR-R-Flaky")
            h.transports.lastFor("aa:01").dropUnexpectedly()
            runCurrent()
        }
        advanceUntilIdle()
        assertEquals(3, h.transports.calls.size, "only the three manual connects")
        assertTrue(h.fleet.devices.value.isEmpty())
    }

    /** A failed connect is the user's to retry, not the fleet's. */
    @Test
    fun aFailedConnect_isNotRetried() = runTest {
        val h = fleetHarness()
        h.transports.failNextConnects = 1
        discoverAndConnect(h, "aa:01", "TR-R-Flaky")
        advanceUntilIdle()
        assertEquals(1, h.transports.calls.size)
        assertEquals("Connection failed", h.fleet.statusMessage.value)
        assertTrue(h.fleet.devices.value.isEmpty())
    }

    // ── Two boards: one good link, one intermittent ─────────────────────

    /** The case that prompted the rule. */
    @Test
    fun aDropOnOneBoard_leavesTheActiveBoardAndTheOtherAlone() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")
        discoverAndConnect(h, "aa:02", "TR-R-Flaky")
        assertEquals("bs:01", h.fleet.activeDeviceId.value, "first connected is active")
        val good = h.fleet.devices.value.getValue("bs:01")
        val goodTransport = h.transports.lastFor("bs:01")

        h.transports.lastFor("aa:02").dropUnexpectedly()
        runCurrent()
        advanceTimeBy(600_000)
        runCurrent()

        assertEquals("bs:01", h.fleet.activeDeviceId.value, "the drop must not move the active board")
        assertEquals(listOf("bs:01"), h.fleet.devices.value.keys.toList())
        assertSame(good, h.fleet.devices.value["bs:01"], "same record: not rebuilt")
        assertEquals(1, good.generation)
        assertFalse(h.sessions.closed.contains(good.session), "the good board's session is untouched")
        assertEquals(0, goodTransport.disconnectCalls, "the good board's link is untouched")
        assertEquals(2, h.transports.calls.size, "no reconnect for the flaky board")
        assertTrue(h.fleet.linkActive.value, "the good board is still connected")
    }

    /** The flaky board comes back only by hand, and coming back does not take
     *  the dashboard from the board already on it. */
    @Test
    fun aManualConnectAfterADrop_doesNotTakeTheActiveBoard() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")
        discoverAndConnect(h, "aa:02", "TR-R-Flaky")
        h.transports.lastFor("aa:02").dropUnexpectedly()
        runCurrent()

        discoverAndConnect(h, "aa:02", "TR-R-Flaky")

        assertNotNull(h.fleet.devices.value["aa:02"])
        assertEquals("bs:01", h.fleet.activeDeviceId.value)
    }

    /** If the board on the dashboard is the one that drops, the dashboard
     *  falls to the board still connected rather than waiting on the dropped
     *  one. */
    @Test
    fun aDropOfTheActiveBoard_fallsToTheBoardStillConnected() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")
        discoverAndConnect(h, "aa:02", "TR-R-Rocket")
        h.fleet.setActiveDevice("aa:02")

        h.transports.lastFor("aa:02").dropUnexpectedly()
        runCurrent()
        advanceUntilIdle()

        assertEquals("bs:01", h.fleet.activeDeviceId.value)
        assertEquals(2, h.transports.calls.size, "no reconnect")
    }

    // ── The manual connect still works ──────────────────────────────────

    @Test
    fun aManualConnectAfterADrop_bringsTheBoardBack() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Flaky")
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()
        assertNull(h.fleet.activeDeviceId.value)

        discoverAndConnect(h, "aa:01", "TR-R-Flaky")

        val dev = assertNotNull(h.fleet.devices.value["aa:01"])
        assertEquals(2, dev.generation, "a NEW session for the same board")
        assertEquals("aa:01", h.fleet.activeDeviceId.value, "nothing else was active, so it is")
        assertEquals("Connected to TR-R-Flaky", h.fleet.statusMessage.value)
        assertFalse(h.transports.calls.last().autoConnect, "a direct connect")
        assertTrue(h.fleet.linkActive.value)
    }

    /** No path in the fleet asks for a parked `autoConnect = true` connect any
     *  more: that is what brought a dropped board back on its own. */
    @Test
    fun theFleetNeverRequestsAParkedConnect() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Flaky")
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()
        // The board advertises again: still nothing, until the user taps it.
        h.fleet.scan()
        runCurrent()
        h.scanner.emissions.emit(BleAdvertisement("aa:01", "TR-R-Flaky", rssi = -40))
        runCurrent()
        advanceUntilIdle()
        assertTrue(h.fleet.devices.value.isEmpty(), "seen in a scan is not connected")
        assertEquals(1, h.fleet.discoveredDevices.value.size, "it is listed for the user to tap")
        assertTrue(h.transports.calls.none { it.autoConnect })
    }
}
