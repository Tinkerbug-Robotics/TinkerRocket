package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.ConfigIdentityMsg
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNotSame
import kotlin.test.assertNull
import kotlin.test.assertSame
import kotlin.test.assertTrue

/**
 * FleetManager scanner policy (#547/#394), connect flow, identity precedence
 * (registry > TR- prefix > legacy substring, overridden by config_identity
 * "dt"), fleet-scoped focus (#390), and relay-aware routing (cmd-50 duality).
 * Behavioral reference: iOS BLEFleet.swift (+ the seedTypeFromRegistry /
 * DiscoveredDevice precedence and RocketFocusPinningTests' fleet-scoped
 * cases).
 */
class FleetManagerTest {

    private fun identity(
        uid: String? = null,
        un: String? = null,
        nid: Int? = null,
        rid: Int? = null,
        dt: String? = null,
        fw: String? = null,
    ) = ConfigIdentityMsg(
        unitId = uid, unitName = un, networkId = nid,
        rocketId = rid, deviceType = dt, firmwareVersion = fw,
    )

    // ------------------------------------------------------------- scanning

    @Test
    fun scan_usesScanRecordName_neverFiltersOnIt() = runTest {
        val h = fleetHarness()
        h.fleet.scan()
        runCurrent()
        assertTrue(h.fleet.isScanning.value)
        assertEquals("Scanning...", h.fleet.statusMessage.value)

        // #547: a device renamed through My Devices advertises the raw name
        // ("SUBSONIC" — no TR- prefix, would fail any name filter) and MUST
        // still be listed: the service UUID already proved it's ours.
        h.scanner.emissions.emit(BleAdvertisement("aa:01", "SUBSONIC", -42))
        runCurrent()
        val listed = h.fleet.discoveredDevices.value.single()
        assertEquals("SUBSONIC", listed.name)
        assertEquals(-42, listed.rssi)
        assertEquals("Found 1 device", h.fleet.statusMessage.value)
    }

    @Test
    fun scan_advertisementWithoutLocalName_listsAsUnknown() = runTest {
        // No stack-cached-name fallback on Android (#547): a scan record
        // with no local name displays as "Unknown" but is still listed.
        val h = fleetHarness()
        h.fleet.scan()
        runCurrent()
        h.scanner.emissions.emit(BleAdvertisement("aa:02", null, -60))
        runCurrent()
        assertEquals("Unknown", h.fleet.discoveredDevices.value.single().name)
    }

    @Test
    fun scan_rediscovery_updatesRssiKeepsFirstName() = runTest {
        val h = fleetHarness()
        h.fleet.scan()
        runCurrent()
        h.scanner.emissions.emit(BleAdvertisement("aa:01", "TR-R-Atlas", -42))
        h.scanner.emissions.emit(BleAdvertisement("aa:01", "TR-R-Atlas", -55))
        runCurrent()
        val listed = h.fleet.discoveredDevices.value
        assertEquals(1, listed.size, "Re-discovery must not duplicate the row")
        assertEquals(-55, listed[0].rssi)
        assertEquals("TR-R-Atlas", listed[0].name)
        assertEquals("Found 1 device", h.fleet.statusMessage.value)
    }

    @Test
    fun scan_statusPluralizes() = runTest {
        val h = fleetHarness()
        h.fleet.scan()
        runCurrent()
        h.scanner.emissions.emit(BleAdvertisement("aa:01", "A", -40))
        h.scanner.emissions.emit(BleAdvertisement("aa:02", "B", -50))
        runCurrent()
        assertEquals("Found 2 devices", h.fleet.statusMessage.value)
    }

    @Test
    fun scan_timesOutAfter15s_noDevicesFound() = runTest {
        val h = fleetHarness()
        h.fleet.scan()
        runCurrent()
        advanceTimeBy(FleetManager.SCAN_TIMEOUT_MS)
        runCurrent()
        assertFalse(h.fleet.isScanning.value)
        assertEquals(0, h.scanner.activeCollections, "Platform scan must stop on timeout")
        assertEquals("No devices found", h.fleet.statusMessage.value)
    }

    @Test
    fun scan_timesOutAfter15s_scanCompleteWhenSomethingDiscovered() = runTest {
        val h = fleetHarness()
        h.fleet.scan()
        runCurrent()
        h.scanner.emissions.emit(BleAdvertisement("aa:01", "TR-R-Atlas", -40))
        runCurrent()
        advanceTimeBy(FleetManager.SCAN_TIMEOUT_MS)
        runCurrent()
        assertFalse(h.fleet.isScanning.value)
        assertEquals("Scan complete", h.fleet.statusMessage.value)
    }

    @Test
    fun scan_timeoutWithConnectedDevice_doesNotClobberStatus() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.fleet.scan()
        runCurrent()
        advanceTimeBy(FleetManager.SCAN_TIMEOUT_MS)
        runCurrent()
        assertFalse(h.fleet.isScanning.value)
        // iOS parity: the end-of-scan result messages only apply when
        // nothing is connected.
        assertEquals("Scanning...", h.fleet.statusMessage.value)
    }

    @Test
    fun userInitiatedScan_onlyForExplicitAdd_clearedOnStop() = runTest {
        // #394: only the "Add" button drives the Add-Device sheet.
        val h = fleetHarness()
        h.fleet.scan(userInitiated = true)
        runCurrent()
        assertTrue(h.fleet.userInitiatedScan.value)
        h.fleet.stopScanning()
        assertFalse(h.fleet.userInitiatedScan.value)

        h.fleet.scan()  // background/default
        runCurrent()
        assertFalse(h.fleet.userInitiatedScan.value)
    }

    @Test
    fun scan_restart_clearsPreviousResults() = runTest {
        val h = fleetHarness()
        h.fleet.scan()
        runCurrent()
        h.scanner.emissions.emit(BleAdvertisement("aa:01", "TR-R-Atlas", -40))
        runCurrent()
        h.fleet.scan()
        runCurrent()
        assertTrue(h.fleet.discoveredDevices.value.isEmpty())
    }

    // ----------------------------------------------------------- connecting

    @Test
    fun connect_stopsScanning_adoptsSession() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        assertFalse(h.fleet.isScanning.value)
        val dev = assertNotNull(h.fleet.devices.value["aa:01"])
        assertEquals(1, dev.generation)
        assertEquals("TR-R-Atlas", dev.advertisedName)
        assertEquals("Connected to TR-R-Atlas", h.fleet.statusMessage.value)
        assertEquals("aa:01", h.fleet.activeDeviceId.value)
        assertSame(h.sessions.created.single(), dev.session)
    }

    @Test
    fun connect_failure_reportsConnectionFailed() = runTest {
        val h = fleetHarness()
        h.fleet.scan()
        runCurrent()
        h.scanner.emissions.emit(BleAdvertisement("aa:01", "TR-R-Atlas", -40))
        runCurrent()
        h.transports.failNextConnects = 1
        h.fleet.connect("aa:01")
        runCurrent()
        assertEquals("Connection failed", h.fleet.statusMessage.value)
        assertTrue(h.fleet.devices.value.isEmpty())
    }

    // -------------------------------------- device-type precedence (#547)

    @Test
    fun typeAtConnect_registryBeatsLegacySubstring() = runTest {
        val h = fleetHarness()
        // A rocket renamed "SUBSONIC": the legacy substring rule misparses
        // it as a base station ("BS" substring) — the registry must win.
        h.knownDevices.deviceDidReportIdentity(
            unitID = "u-1", name = "SUBSONIC", deviceType = BleDeviceType.ROCKET,
            networkID = 1, rocketID = 1, pusher = null,
        )
        discoverAndConnect(h, "aa:01", "SUBSONIC")
        assertEquals(BleDeviceType.ROCKET, h.fleet.devices.value["aa:01"]!!.deviceType)
        // The scan row carried the hint too.
        assertEquals(BleDeviceType.ROCKET, h.fleet.discoveredDevices.value.single().knownType)
    }

    @Test
    fun typeAtConnect_factoryPrefixes() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        discoverAndConnect(h, "aa:02", "TR-B-Ground")
        assertEquals(BleDeviceType.ROCKET, h.fleet.devices.value["aa:01"]!!.deviceType)
        assertEquals(BleDeviceType.BASE_STATION, h.fleet.devices.value["aa:02"]!!.deviceType)
    }

    @Test
    fun typeAtConnect_legacySubstringOddity_pinned() = runTest {
        // Regression-pinned iOS oddity: with no registry record, "SUBSONIC"
        // parses as BASE_STATION via the "BS" substring.  Do not "fix" here
        // without changing iOS too.
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "SUBSONIC")
        assertEquals(BleDeviceType.BASE_STATION, h.fleet.devices.value["aa:01"]!!.deviceType)
    }

    @Test
    fun identityReadback_dtOverridesNameSeed() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "SUBSONIC")   // mis-seeded BASE_STATION
        h.fleet.onIdentityReadback("aa:01", identity(uid = "u-1", un = "SUBSONIC", dt = "R"), null)
        assertEquals(
            BleDeviceType.ROCKET, h.fleet.devices.value["aa:01"]!!.deviceType,
            "config_identity dt is device truth and overrides every heuristic",
        )
    }

    @Test
    fun identityReadback_unknownOrAbsentDt_keepsPreviousType() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.fleet.onIdentityReadback("aa:01", identity(uid = "u-1", dt = "X"), null)
        assertEquals(BleDeviceType.ROCKET, h.fleet.devices.value["aa:01"]!!.deviceType)
        h.fleet.onIdentityReadback("aa:01", identity(uid = "u-1", dt = null), null)
        assertEquals(BleDeviceType.ROCKET, h.fleet.devices.value["aa:01"]!!.deviceType)
    }

    @Test
    fun identityReadback_populatesMetadataAndRegistry() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.fleet.onIdentityReadback(
            "aa:01",
            identity(uid = "u-77", un = "Atlas", nid = 5, rid = 3, dt = "R", fw = "abc1234+20260701-1200"),
            null,
        )
        val dev = h.fleet.devices.value["aa:01"]!!
        assertEquals("u-77", dev.unitId)
        assertEquals("Atlas", dev.unitName)
        assertEquals(5, dev.networkId)
        assertEquals(3, dev.rocketId)
        assertEquals("abc1234+20260701-1200", dev.firmwareVersion)
        assertEquals("Atlas", dev.displayName)

        // Folded into the known-device registry (renamed-device recovery for
        // the NEXT scan).
        val rec = assertNotNull(h.knownDevices.device("u-77"))
        assertEquals("Atlas", rec.name)
        assertEquals(BleDeviceType.ROCKET, rec.deviceType)
        assertEquals(BleDeviceType.ROCKET, h.knownDevices.deviceTypeForAdvertisedName("Atlas"))
    }

    @Test
    fun connectedDevice_byUnitId_emptyIsNull() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        assertNull(h.fleet.connectedDevice("u-77"), "No identity readback yet")
        h.fleet.onIdentityReadback("aa:01", identity(uid = "u-77"), null)
        assertEquals("aa:01", h.fleet.connectedDevice("u-77")?.deviceId)
        assertNull(h.fleet.connectedDevice(""), "Empty unitID must never match")
    }

    // ----------------------------------------------------------- disconnect

    @Test
    fun userDisconnect_cleansUpWithoutReconnect() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        val session = h.fleet.devices.value["aa:01"]!!.session
        h.fleet.disconnect("aa:01")
        runCurrent()
        assertTrue(h.fleet.devices.value.isEmpty())
        assertEquals("Disconnected", h.fleet.statusMessage.value)
        assertTrue(h.fleet.discoveredDevices.value.isEmpty())
        assertSame(session, h.sessions.closed.single())
        assertNull(h.fleet.activeDeviceId.value)
        advanceTimeBy(120_000)
        assertEquals(1, h.transports.calls.size, "No reconnect after a user disconnect")
    }

    @Test
    fun disconnectAll_suppressesReconnectForEveryDevice() = runTest {
        // Per-device suppression — the iOS single global flag would only
        // suppress the FIRST device's disconnect event (see docs/android-parity-ledger.md).
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        discoverAndConnect(h, "aa:02", "TR-B-Ground")
        h.fleet.disconnectAll()
        runCurrent()
        assertTrue(h.fleet.devices.value.isEmpty())
        advanceTimeBy(120_000)
        assertEquals(2, h.transports.calls.size, "No reconnects after disconnectAll")
    }

    /**
     * #1676 item 9: the units bar's Add, with a base station on the
     * dashboard. Its scan lists the base station too (still advertising, as
     * the demo board does), and a pick connects the second board beside it.
     * The dashboard stays on the base station, and the pick ends the scan.
     */
    @Test
    fun add_whileConnected_connectsASecondBoard_andKeepsTheDashboardOnTheFirst() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")

        h.fleet.scan(userInitiated = true)
        runCurrent()
        h.scanner.emissions.emit(BleAdvertisement("bs:01", "TR-B-Ground", rssi = -40))
        h.scanner.emissions.emit(BleAdvertisement("aa:02", "TR-R-Atlas", rssi = -55))
        runCurrent()
        assertEquals(listOf("bs:01", "aa:02"), h.fleet.discoveredDevices.value.map { it.deviceId })
        assertTrue(h.fleet.userInitiatedScan.value)

        h.fleet.connect("aa:02")
        runCurrent()
        assertEquals(setOf("bs:01", "aa:02"), h.fleet.devices.value.keys)
        assertEquals("bs:01", h.fleet.activeDeviceId.value, "the dashboard stays on the board it showed")
        assertFalse(h.fleet.isScanning.value)
        assertFalse(h.fleet.userInitiatedScan.value)
    }

    @Test
    fun activeDevice_fallsToNextOnDisconnect() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        discoverAndConnect(h, "aa:02", "TR-B-Ground")
        assertEquals("aa:01", h.fleet.activeDeviceId.value)
        h.fleet.disconnect("aa:01")
        runCurrent()
        assertEquals("aa:02", h.fleet.activeDeviceId.value)
    }

    // ------------------------------------------------- bsFocus (#390)

    @Test
    fun noteAutoFocus_stickyFirstHeard_pushesCmd45() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")
        h.fleet.noteAutoFocus("bs:01", rocketId = 1)
        runCurrent()
        assertEquals(1, h.fleet.focusFor("bs:01"))
        val transport = h.transports.lastFor("bs:01")
        assertEquals(1, transport.writes.size)
        assertEquals(TrCharacteristic.COMMAND, transport.writes[0].first)
        assertContentEquals(Commands.setFocusRocket(1), transport.writes[0].second)

        // Second rocket heard later must NOT steal focus (stickiness is the
        // point — the old last-heard behavior is the #390 bug).
        h.fleet.noteAutoFocus("bs:01", rocketId = 2)
        runCurrent()
        assertEquals(1, h.fleet.focusFor("bs:01"))
        assertEquals(1, transport.writes.size, "No second cmd-45 push")
    }

    @Test
    fun recordFocus_movesTheMapWithoutPushing() = runTest {
        // #1040: the session pushes cmd 45 itself; the fleet only records the
        // choice so the next adopt() re-seeds the rocket the operator picked.
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")
        h.fleet.noteAutoFocus("bs:01", rocketId = 1)
        runCurrent()
        val transport = h.transports.lastFor("bs:01")
        val pushesBefore = transport.writes.size
        h.fleet.recordFocus("bs:01", rocketId = 2)
        runCurrent()
        assertEquals(2, h.fleet.focusFor("bs:01"))
        assertEquals(pushesBefore, transport.writes.size, "recordFocus never writes cmd 45")
        // …and it is what the next connect seeds from (the user's own: a drop
        // no longer reconnects).
        transport.dropUnexpectedly()
        runCurrent()
        h.fleet.connect("bs:01")
        runCurrent()
        assertEquals(2, h.sessions.created.last().seededFocus)
        // #1041: the fleet's resolved type rides along into the session seed.
        assertEquals(BleDeviceType.BASE_STATION, h.sessions.created.last().seededType)
    }

    @Test
    fun setFocus_userSwitch_overwritesAndPushes() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")
        h.fleet.noteAutoFocus("bs:01", rocketId = 1)
        h.fleet.setFocus("bs:01", rocketId = 2)
        runCurrent()
        assertEquals(2, h.fleet.focusFor("bs:01"))
        val transport = h.transports.lastFor("bs:01")
        assertContentEquals(Commands.setFocusRocket(2), transport.writes.last().second)
    }

    @Test
    fun bsFocus_survivesReconnect_andIsRepushedOnAdopt() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")
        h.fleet.setFocus("bs:01", rocketId = 3)
        runCurrent()

        // Unexpected drop: the app gets the base station of the page back
        // (LinkLoss), on a NEW transport.
        h.transports.lastFor("bs:01").dropUnexpectedly()
        runCurrent()

        val dev = assertNotNull(h.fleet.devices.value["bs:01"])
        assertEquals(2, dev.generation)
        assertEquals(3, h.fleet.focusFor("bs:01"), "Focus map survives session recreation")
        // #390: the pin is SEEDED into the fresh session (iOS BLEFleet.adopt);
        // the session's own choreography sends the single cmd 45 after cmd 20.
        // The fleet must NOT write it — an adopt-time push double-sent and
        // could land before cmd 9 (Phase 2 review).
        assertEquals(3, h.sessions.created.last().seededFocus)
        val newTransport = h.transports.lastFor("bs:01")
        assertTrue(newTransport.writes.isEmpty(), "fleet must not push cmd 45 at adopt")
    }

    // ------------------------------------------ discovery + ladder (#1088)

    @Test
    fun scanRow_upgradesItsNameWhenARealOneArrives() = runTest {
        val h = fleetHarness()
        // The registry knows this board by name (a device provisioned earlier),
        // so the row's type hint can resolve as soon as the name arrives.
        h.knownDevices.deviceDidReportIdentity(
            unitID = "b-1", name = "TR-B-Ground", deviceType = BleDeviceType.BASE_STATION,
            networkID = 1, rocketID = 0, pusher = null,
        )
        h.fleet.scan()
        runCurrent()
        // The first record of a freshly powered board often carries no local
        // name — it does not fit beside the service UUID until the scan
        // response arrives.
        h.scanner.emissions.emit(BleAdvertisement("aa:01", null, -70))
        runCurrent()
        assertEquals("Unknown", h.fleet.discoveredDevices.value.single().name)
        h.scanner.emissions.emit(BleAdvertisement("aa:01", "TR-B-Ground", -60))
        runCurrent()
        val row = h.fleet.discoveredDevices.value.single()
        assertEquals("TR-B-Ground", row.name, "#1088: the row upgrades")
        assertEquals(-60, row.rssi)
        assertEquals(BleDeviceType.BASE_STATION, row.knownType, "and the type resolves with it")
        // A record with NO name never overwrites the learned one, so the row
        // cannot flap between the two sources.
        h.scanner.emissions.emit(BleAdvertisement("aa:01", null, -55))
        runCurrent()
        assertEquals("TR-B-Ground", h.fleet.discoveredDevices.value.single().name)
    }

    @Test
    fun cancelAllReconnects_stopsALadderNothingElseCouldReach() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        // The only reconnect left: a firmware update's reboot.
        h.rebootExpected += "aa:01"
        h.transports.failAllConnects = true          // keep the reconnect running
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()
        advanceTimeBy(1_500)
        runCurrent()
        assertTrue(h.fleet.isReconnecting.value)
        assertTrue(h.fleet.linkActive.value)
        // disconnect() cannot reach it: the fleet map is empty for the whole
        // run of a ladder, which is exactly why #1088 needed a cancel.
        h.fleet.disconnect("aa:01")
        runCurrent()
        assertTrue(h.fleet.isReconnecting.value, "disconnect() is a no-op here")
        h.fleet.cancelAllReconnects()
        runCurrent()
        assertFalse(h.fleet.isReconnecting.value)
        assertFalse(h.fleet.linkActive.value)
        val settled = h.transports.calls.size
        advanceTimeBy(60_000)
        runCurrent()
        assertEquals(settled, h.transports.calls.size, "a cancelled ladder makes no more attempts")
    }

    @Test
    fun adopt_releasesASupersededSessionInsteadOfOrphaningIt() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        val first = h.transports.lastFor("aa:01")
        val firstSession = assertNotNull(h.fleet.devices.value["aa:01"]).session
        // A second connect for the same device (the #1064 race, forced).
        h.fleet.connect("aa:01")
        runCurrent()
        val second = h.transports.lastFor("aa:01")
        assertTrue(second !== first)
        assertTrue(h.sessions.closed.contains(firstSession), "the superseded session is closed")
        assertEquals(1, first.disconnectCalls, "and its transport is disconnected, not orphaned")
    }

    // ------------------------------------------- foreground BS pair (#390)

    @Test
    fun foregroundBaseStation_autoIsFirstConnectedBS() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")   // rocket — never a candidate
        assertNull(h.fleet.foregroundBaseStation())
        discoverAndConnect(h, "bs:01", "TR-B-One")
        discoverAndConnect(h, "bs:02", "TR-B-Two")
        assertEquals("bs:01", h.fleet.foregroundBaseStation()?.deviceId)
    }

    @Test
    fun foregroundBaseStation_explicitPick_thenFallbackWhenItDrops() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-One")
        discoverAndConnect(h, "bs:02", "TR-B-Two")
        h.fleet.setForegroundBS("bs:02")
        assertEquals("bs:02", h.fleet.foregroundBaseStation()?.deviceId)

        h.fleet.disconnect("bs:02")
        runCurrent()
        // Pick kept, but a disconnected BS can't be foreground — fall back
        // to the first connected one.
        assertEquals("bs:01", h.fleet.foregroundBaseStation()?.deviceId)
        assertEquals("bs:02", h.fleet.foregroundBSID.value)
    }

    // ------------------------- the base station that heard a rocket (#2210)

    /** Its log of a flight comes with the flight: the one on screen, of those that can have heard the rocket. */
    @Test
    fun baseStationHearing_isTheOneOnScreen_ofThoseOnTheRocketsNetwork() {
        runTest {
            val h = fleetHarness()
            discoverAndConnect(h, "aa:01", "TR-R-Atlas")
            val rocket = h.fleet.devices.value["aa:01"]!!
            assertNull(h.fleet.baseStationHearing(rocket), "no base station is connected")

            discoverAndConnect(h, "bs:01", "TR-B-One")
            discoverAndConnect(h, "bs:02", "TR-B-Two")
            assertEquals("bs:01", h.fleet.baseStationHearing(rocket)?.deviceId, "the first, with no network set anywhere")
            h.fleet.setForegroundBS("bs:02")
            assertEquals("bs:02", h.fleet.baseStationHearing(rocket)?.deviceId, "the one on screen")

            // On another network it cannot have heard the rocket.
            h.fleet.onIdentityReadback("aa:01", identity(uid = "u-1", nid = 5, dt = "R"), null)
            h.fleet.onIdentityReadback("bs:02", identity(uid = "u-3", nid = 7, dt = "B"), null)
            assertEquals("bs:01", h.fleet.baseStationHearing(rocket)?.deviceId, "the rocket's network as the fleet has it now")
            h.fleet.onIdentityReadback("bs:01", identity(uid = "u-2", nid = 6, dt = "B"), null)
            assertNull(h.fleet.baseStationHearing(rocket))
            h.fleet.onIdentityReadback("bs:01", identity(uid = "u-2", nid = 5, dt = "B"), null)
            assertEquals("bs:01", h.fleet.baseStationHearing(rocket)?.deviceId)

            // A base station's own files are its own.
            assertNull(h.fleet.baseStationHearing(h.fleet.devices.value["bs:01"]!!))

            h.fleet.disconnect("bs:01")
            runCurrent()
            assertNull(h.fleet.baseStationHearing(rocket), "the one that is left is on another network")
        }
    }

    // --------------------------------------- voice: base station only

    /** The regression: with the rocket paired directly on the pad as well as
     *  the base station, voice stays on the base station, whichever connected
     *  first. (A direct rocket used to win.) */
    @Test
    fun voiceDevice_isTheBaseStationEvenWithADirectRocket() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        discoverAndConnect(h, "bs:01", "TR-B-One")
        assertEquals("bs:01", h.fleet.voiceDevice()?.deviceId)
    }

    /** No base station, no callouts: a rocket on its own does not speak. */
    @Test
    fun voiceDevice_rocketOnly_isNull() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        assertNull(h.fleet.voiceDevice())
    }

    /** The direct link drops at launch and can come back mid-flight; neither
     *  edge moves voice off the base station. */
    @Test
    fun voiceDevice_rocketDroppingAndReconnecting_staysOnTheBaseStation() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-One")
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")

        h.fleet.disconnect("aa:01")
        runCurrent()
        assertEquals("bs:01", h.fleet.voiceDevice()?.deviceId)

        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        assertEquals("bs:01", h.fleet.voiceDevice()?.deviceId)
    }

    // ------------------------------------------------ hidden rockets (#390)

    @Test
    fun hiddenRocketKeys_pureViewFilter() = runTest {
        val h = fleetHarness()
        val key = RocketKey(networkId = 5, rocketId = 1)
        h.fleet.hideRocket(key)
        assertTrue(key in h.fleet.hiddenRocketKeys.value)
        h.fleet.unhideRocket(key)
        assertFalse(key in h.fleet.hiddenRocketKeys.value)
    }

    // -------------------------------------- relay-aware routing (cmd 50)

    @Test
    fun relayAwareFrame_bsWithFocus_wrapsInCmd50() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")
        h.fleet.noteAutoFocus("bs:01", rocketId = 4)
        val inner = byteArrayOf(23)  // toggle logging
        assertContentEquals(
            Commands.relayToRocket(4, inner),
            h.fleet.relayAwareFrame("bs:01", inner),
        )
        assertContentEquals(
            byteArrayOf(50, 4, 23),
            h.fleet.relayAwareFrame("bs:01", inner),
            "Envelope is [50][target_rid][inner cmd+payload]",
        )
    }

    @Test
    fun relayAwareFrame_rocketLink_passesThrough_cmd50Duality() = runTest {
        // Cmd-50 duality: on a rocket (OC) link, wire id 50 IS mag-cal
        // start — a bare [50] frame must arrive unwrapped, and no rocket
        // command may ever be relay-wrapped on a direct link.
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        val magCalStart = byteArrayOf(50)
        assertContentEquals(magCalStart, h.fleet.relayAwareFrame("aa:01", magCalStart))
    }

    @Test
    fun relayAwareFrame_bsWithoutFocus_passesThrough() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")
        val inner = byteArrayOf(23)
        assertContentEquals(inner, h.fleet.relayAwareFrame("bs:01", inner))
    }

    @Test
    fun sendRelayAware_writesWrappedFrameOnCommandChar() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "bs:01", "TR-B-Ground")
        h.fleet.noteAutoFocus("bs:01", rocketId = 4)
        runCurrent()
        h.fleet.sendRelayAware("bs:01", byteArrayOf(23))
        runCurrent()
        val transport = h.transports.lastFor("bs:01")
        val last = transport.writes.last()
        assertEquals(TrCharacteristic.COMMAND, last.first)
        assertContentEquals(byteArrayOf(50, 4, 23), last.second)
    }

    // ------------------------------------------------- generation counter

    @Test
    fun generation_incrementsPerConnection_newSessionObject() = runTest {
        val h = fleetHarness()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        val first = h.fleet.devices.value["aa:01"]!!
        assertEquals(1, first.generation)

        h.fleet.disconnect("aa:01")
        runCurrent()
        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        val second = h.fleet.devices.value["aa:01"]!!
        assertEquals(2, second.generation)
        assertNotSame(first.session, second.session,
            "Every connection gets a NEW session object — survivors live on the fleet")
    }

    // ── scanner failure must not be fatal ────────────────────────────────

    @Test
    fun scannerFailure_reportsAndStopsInsteadOfCrashing() = runTest {
        // The real scanner throws "Bluetooth is off" (#1413) when
        // the adapter is off.  Uncaught, it escaped scan()'s launch and the
        // default handler killed the process — tapping Scan with Bluetooth off
        // crashed the app outright (bench 2026-07-29, APP CRASH(EXCEPTION)).
        val h = fleetHarness()
        h.scanner.failWith = IllegalStateException("Bluetooth is off")

        h.fleet.scan(userInitiated = true)
        advanceTimeBy(1_000); runCurrent()

        // Survived, and says so rather than pretending to scan forever.
        assertFalse(h.fleet.isScanning.value, "should stop scanning on failure")
        assertFalse(h.fleet.userInitiatedScan.value, "spinner flag must clear too")
        // #1413: the reason, in words a reader can act on. This used to assert
        // on "unavailable" — the scanner's own developer string, which the
        // pill was showing to users verbatim, question mark and all.
        assertEquals(
            "Bluetooth is off",
            h.fleet.statusMessage.value,
            "status should surface the reason in the words the pill will show",
        )
    }

    // ── the status line when the front page opens ────────────────────────

    /** "Bluetooth is off" is not true any more, and "Not connected" says less. */
    @Test
    fun bluetoothAvailable_isSaidAtTheStart_andAfterAScanThatFailed() = runTest {
        val h = fleetHarness()
        h.fleet.onBluetoothAvailable()
        assertEquals("Bluetooth ready", h.fleet.statusMessage.value)

        h.scanner.failWith = IllegalStateException("Bluetooth is off")
        h.fleet.scan()
        runCurrent()
        assertEquals("Bluetooth is off", h.fleet.statusMessage.value)
        h.fleet.onBluetoothAvailable()
        assertEquals("Bluetooth ready", h.fleet.statusMessage.value)
    }

    /** After a pick in My Devices the front page opens, and says how the connection is getting on. */
    @Test
    fun bluetoothAvailable_leavesWhatIsSaidOfAScanOrAConnection() = runTest {
        val h = fleetHarness()
        fun line(): String {
            h.fleet.onBluetoothAvailable()
            return h.fleet.statusMessage.value
        }
        h.fleet.scan()
        runCurrent()
        assertEquals("Scanning...", line())
        h.scanner.emissions.emit(BleAdvertisement("aa:01", "TR-R-Atlas", -40))
        runCurrent()
        assertEquals("Found 1 device", line())

        h.transports.failNextConnects = 1
        h.fleet.connect("aa:01")
        assertEquals("Connecting to TR-R-Atlas...", line())
        runCurrent()
        assertEquals("Connection failed", line())

        discoverAndConnect(h, "aa:01", "TR-R-Atlas")
        h.transports.lastFor("aa:01").dropUnexpectedly()
        runCurrent()
        assertEquals("Disconnected from TR-R-Atlas", line())
    }

    @Test
    fun aScanStoppedBeforeItFoundAnything_isNoLongerSaidToRun() = runTest {
        val h = fleetHarness()
        h.fleet.scan()
        runCurrent()
        h.fleet.stopScanning()
        assertEquals("Not connected", h.fleet.statusMessage.value)

        h.fleet.scan()
        runCurrent()
        h.scanner.emissions.emit(BleAdvertisement("aa:01", "TR-R-Atlas", -40))
        runCurrent()
        h.fleet.stopScanning()
        assertEquals("Found 1 device", h.fleet.statusMessage.value)
    }

    // ------------------------------------------------- flown latch (#1676)

    private fun frame(
        state: String,
        fs: Int = 0,
        ds: TelemetryData.DataStatus = TelemetryData.DataStatus.LIVE,
    ) = TelemetryData(state = state, flightStatusBits = fs, dataStatus = ds)

    @Test
    fun flownLatch_setByALiveInflightLandedOrLaunchFrame() = runTest {
        // iOS testFlownLatch_setOnLiveInflightLandedOrLaunchFlag.
        val h = fleetHarness()
        val k = { rid: Int -> RocketKey(7, rid) }
        h.fleet.noteFlightProgress(frame("READY"), k(1))
        h.fleet.noteFlightProgress(frame("PRELAUNCH"), k(1))
        assertTrue(h.fleet.flownRockets.value.isEmpty())
        h.fleet.noteFlightProgress(frame("INFLIGHT"), k(1))
        h.fleet.noteFlightProgress(frame("LANDED"), k(2))
        h.fleet.noteFlightProgress(frame("PRELAUNCH", fs = 0x01), k(3))   // launch flag
        assertEquals(setOf(k(1), k(2), k(3)), h.fleet.flownRockets.value)
        // A latch: the rocket reset to READY after recovery still flew.
        h.fleet.noteFlightProgress(frame("READY"), k(1))
        assertTrue(h.fleet.isFlown(k(1)))
        assertFalse(h.fleet.isFlown(RocketKey(8, 1)), "rocket IDs are per network")
    }

    @Test
    fun flownLatch_ignoresStaleRepushesAndSimulatedFlights() = runTest {
        // iOS testFlownLatch_ignoresStaleFramesAndSimulatedFlights.
        val h = fleetHarness()
        val key = RocketKey(7, 1)
        h.fleet.noteFlightProgress(frame("INFLIGHT", ds = TelemetryData.DataStatus.STALE), key)
        h.fleet.noteFlightProgress(frame("INFLIGHT", fs = 0x101), key)   // sim bit + launch
        h.fleet.noteFlightProgress(frame("LANDED", fs = 0x108), key)
        assertTrue(h.fleet.flownRockets.value.isEmpty())
    }

    @Test
    fun noteRocketFrame_latchesTheFlightAndCachesTheFix() = runTest {
        val h = fleetHarness()
        val key = RocketKey(7, 1)
        val fix = h.fleet.noteRocketFrame(
            TelemetryData(state = "INFLIGHT", latitude = 33.7, longitude = -118.4, numSats = 8),
            key,
        )
        assertEquals(33.7, assertNotNull(fix).latitude, 1e-9)
        assertTrue(h.fleet.isFlown(key))
    }

    /** iOS testTheFleetWatchesEveryRocketByItsOwnSettings: this half, and FleetSessionCompositionTest's. */
    @Test
    fun noteRocketFrame_watchesEachFlight_alsoFromBeforeTheNetworkWasKnown() = runTest {
        val h = fleetHarness()
        fun seen(network: Int, id: Int) = FlightWatch.of(RocketKey(network, id), h.fleet.flightsSeen.value)?.value
        h.fleet.noteRocketFrame(frame("PRELAUNCH"), RocketKey(0, 1))
        h.fleet.noteRocketFrame(frame("INFLIGHT", fs = 1), RocketKey(0, 1))
        h.fleet.noteRocketFrame(frame("PRELAUNCH"), RocketKey(7, 2))
        val launched = assertNotNull(seen(7, 1)?.launchedAtMs)
        h.fleet.noteRocketFrame(frame("INFLIGHT", fs = 1), RocketKey(7, 1))
        assertEquals(launched, seen(7, 1)?.launchedAtMs, "the same flight, under its network now")
        assertEquals(setOf(RocketKey(7, 1), RocketKey(7, 2)), h.fleet.flightsSeen.value.keys)
        assertEquals(FlightSeen(), seen(7, 2), "on the pad")
        assertNull(seen(8, 2), "another network's")
    }

    @Test
    fun scannerRecoversOnASubsequentScan_afterAFailure() = runTest {
        val h = fleetHarness()
        h.scanner.failWith = IllegalStateException("Bluetooth is off")
        h.fleet.scan(userInitiated = true)
        advanceTimeBy(1_000); runCurrent()
        assertFalse(h.fleet.isScanning.value)

        // Adapter comes back — the next scan must work, not stay poisoned.
        h.scanner.failWith = null
        h.fleet.scan(userInitiated = true)
        runCurrent()
        assertTrue(h.fleet.isScanning.value, "a later scan should start normally")
    }
}
