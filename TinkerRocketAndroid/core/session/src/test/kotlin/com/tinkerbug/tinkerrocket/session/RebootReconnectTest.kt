package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.advanceUntilIdle
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNotSame
import kotlin.test.assertTrue

/**
 * The reboot reconnect: the one automatic reconnect left after the owner's
 * no-auto-reconnect rule (2026-12-04; ordinary drops are in
 * [NoAutoReconnectTest]).  A firmware update of the board's own computer
 * reboots it and waits for it to come back ([OtaSession] step 6), so while
 * [OtaSession.awaitsRebootReconnect] holds, a drop takes up to 8 direct
 * attempts spaced min(8, 2^(n-1)) s apart (#291).  The predicate is asked
 * again before every attempt, and there is no endgame: no scan, no
 * `autoConnect = true`.  All timing runs on runTest virtual time.
 */
class RebootReconnectTest {

    /** Expected attempt offsets from the disconnect: cumulative 1,2,4,8,8,8,8,8 s. */
    private val expectedOffsetsMs =
        listOf(1_000L, 3_000L, 7_000L, 15_000L, 23_000L, 31_000L, 39_000L, 47_000L)

    @Test
    fun backoffFormula_pinned() {
        assertEquals(
            listOf(1_000L, 2_000L, 4_000L, 8_000L, 8_000L, 8_000L, 8_000L, 8_000L),
            (1..8).map { FleetManager.reconnectBackoffMs(it) },
        )
    }

    @Test
    fun rebootDrop_attemptsSpaced_1_2_4_8_8_8_8_8_thenStops() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.rebootExpected += "aa:01"
        h.transports.failAllConnects = true
        val collectionsBefore = h.scanner.totalCollections
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()

        advanceTimeBy(48_000)
        runCurrent()

        val ladderCalls = h.transports.calls.drop(1)  // drop the initial connect
        assertEquals(FleetManager.MAX_RECONNECT_ATTEMPTS, ladderCalls.size)
        assertEquals(expectedOffsetsMs, ladderCalls.map { it.atMillis })
        assertTrue(ladderCalls.all { !it.autoConnect },
            "Reboot reconnect attempts are direct connects (autoConnect=false)")
        assertTrue(ladderCalls.all { it.deviceId == "aa:01" })

        // Out of attempts: it stops. No endgame — no scan, no parked connect.
        advanceTimeBy(600_000)
        runCurrent()
        assertEquals(FleetManager.MAX_RECONNECT_ATTEMPTS + 1, h.transports.calls.size)
        assertEquals(collectionsBefore, h.scanner.totalCollections, "no endgame scan")
        assertFalse(h.fleet.isScanning.value)
        assertTrue(h.transports.calls.none { it.autoConnect })
        assertFalse(h.fleet.isReconnecting.value)
        assertFalse(h.fleet.linkActive.value)
        assertEquals("Disconnected from TR-R-Atlas", h.fleet.statusMessage.value)
    }

    @Test
    fun rebootReconnect_succeedsMidway_adoptsNewGeneration_andStops() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        val firstSession = h.fleet.devices.value["aa:01"]!!.session
        h.rebootExpected += "aa:01"

        h.transports.failNextConnects = 2   // attempts 1+2 fail, 3 succeeds
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()

        advanceTimeBy(7_000)
        runCurrent()
        val dev = assertNotNull(h.fleet.devices.value["aa:01"], "Attempt 3 (t=7 s) reconnects")
        assertEquals(2, dev.generation)
        assertNotSame(firstSession, dev.session, "Same id, NEW session object")
        assertEquals("Connected to TR-R-Atlas", h.fleet.statusMessage.value)

        // No further attempts after success.
        val callsAfter = h.transports.calls.size
        advanceTimeBy(60_000)
        runCurrent()
        assertEquals(callsAfter, h.transports.calls.size)
    }

    /**
     * The update decides how long the fleet keeps trying: once it stops
     * waiting (verified, failed at its 60 s timeout, cancelled), the next
     * attempt does not happen.
     */
    @Test
    fun rebootReconnect_stopsWhenTheUpdateStopsWaiting() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.rebootExpected += "aa:01"
        h.transports.failAllConnects = true
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()

        advanceTimeBy(3_500)   // attempts at 1 s and 3 s
        runCurrent()
        assertEquals(3, h.transports.calls.size)
        assertTrue(h.fleet.isReconnecting.value)

        h.rebootExpected.clear()   // the update ended
        advanceTimeBy(600_000)
        runCurrent()
        assertEquals(3, h.transports.calls.size, "no attempt after the update stopped waiting")
        assertFalse(h.fleet.isReconnecting.value)
        assertFalse(h.fleet.linkActive.value)
        assertEquals("Disconnected from TR-R-Atlas", h.fleet.statusMessage.value)
    }

    @Test
    fun rebootReconnect_restartsFromOneSecondOnTheNextReboot() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.rebootExpected += "aa:01"
        h.transports.failNextConnects = 2
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()
        advanceTimeBy(7_000)   // reconnected at t=7 s (attempt 3)
        runCurrent()
        assertEquals(2, h.fleet.devices.value["aa:01"]!!.generation)

        // A second flash, a second reboot: attempts start back at a 1 s
        // backoff, not where the last reconnect left off.
        val dropTime = testScheduler.currentTime
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()
        advanceTimeBy(1_000)
        runCurrent()
        val dev = assertNotNull(h.fleet.devices.value["aa:01"])
        assertEquals(3, dev.generation)
        assertEquals(dropTime + 1_000, h.transports.calls.last().atMillis,
            "Fresh reconnect: first attempt 1 s after the new drop")
    }

    /** A user disconnect never takes the reboot reconnect, update or not. */
    @Test
    fun userInitiatedDisconnect_neverReconnects_evenDuringAnUpdate() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.rebootExpected += "aa:01"
        h.fleet.disconnect("aa:01")
        runCurrent()
        advanceTimeBy(300_000)
        runCurrent()
        assertEquals(1, h.transports.calls.size, "Only the initial connect")
        assertEquals("Disconnected", h.fleet.statusMessage.value)
    }

    @Test
    fun manualReconnectDuringBackoff_reconnectStandsDown() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.rebootExpected += "aa:01"
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()

        // User reconnects by hand 500 ms into the 1 s backoff.
        advanceTimeBy(500)
        h.fleet.connect("aa:01")
        runCurrent()
        assertEquals(2, h.fleet.devices.value["aa:01"]!!.generation)

        // The superseded reconnect makes no attempt of its own.
        advanceTimeBy(60_000)
        runCurrent()
        assertEquals(2, h.transports.calls.size, "No reconnect attempt after the manual connect")
        advanceUntilIdle()
        assertEquals(2, h.transports.calls.size)
    }

    @Test
    fun aDrop_closesTheOldSession_keepsFleetSurvivors() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")
        h.fleet.setFocus("bs:01", rocketId = 2)
        val key = RocketKey(networkId = 5, rocketId = 2)
        h.fleet.recordRocketFix(
            com.tinkerbug.tinkerrocket.protocol.TelemetryData(
                latitude = 33.7, longitude = -118.4, numSats = 8,
            ),
            key,
        )
        val session = h.fleet.devices.value["bs:01"]!!.session

        h.transports.lastFor("bs:01").dropUnexpectedly()
        runCurrent()

        assertTrue(h.sessions.closed.contains(session), "Old session torn down")
        // Fleet-scoped survivors outlive the connection (#140/#390), ready for
        // the user's next connect.
        assertEquals(2, h.fleet.focusFor("bs:01"))
        assertNotNull(h.fleet.lastValidRocketFix(key))
    }
}
