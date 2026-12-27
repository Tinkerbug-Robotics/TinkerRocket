package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * The COMPOSED stack: FleetManager driving REAL DeviceSessions over
 * [FakeFirmware] — the production wiring shape the Phase 2 review found
 * untested (both cmd-45 double-push compositions and the unreachable #140
 * fix path only appear here, never in the per-class suites).
 */
class FleetSessionCompositionTest {

    /** TransportFactory minting one FakeFirmware per connection attempt. */
    private class FirmwareFactory(private val scope: CoroutineScope) : TransportFactory {
        val created = mutableListOf<FakeFirmware>()
        /** Identity readback the NEXT minted firmware answers cmd 20 with (null = FakeFirmware's default). */
        var pendingIdentityJson: String? = null
        /** fc_identity the NEXT minted firmware sends after its identity (null = none). */
        var pendingFcIdentityJson: String? = null
        override fun create(deviceId: String, autoConnect: Boolean): BleTransport =
            FakeFirmware(scope).also { fw ->
                pendingIdentityJson?.let { fw.configIdentityJson = it }
                fw.fcIdentityJson = pendingFcIdentityJson
                created += fw
            }
    }

    private class ScriptedScanner : BleScanner {
        val flow = MutableSharedFlow<BleAdvertisement>(extraBufferCapacity = 16)
        override fun advertisements(): Flow<BleAdvertisement> = flow
    }

    private class Composed(
        val fleet: FleetManager<DeviceSession>,
        val transports: FirmwareFactory,
        val scanner: ScriptedScanner,
    )

    private fun TestScope.composed(): Composed {
        val transports = FirmwareFactory(backgroundScope)
        val scanner = ScriptedScanner()
        val store = KnownDeviceStore(InMemoryKnownStorage())
        lateinit var fleet: FleetManager<DeviceSession>
        val factory = object : FleetSessionFactory<DeviceSession> {
            override fun create(
                deviceId: String,
                advertisedName: String,
                generation: Int,
                transport: BleTransport,
                initialDeviceType: BleDeviceType,
                seedFocusRocket: Int?,
            ): DeviceSession {
                val session = DeviceSession(
                    scope = backgroundScope,
                    transport = transport,
                    connectedDeviceName = advertisedName,
                    initialDeviceType = initialDeviceType,
                    clock = { currentTime },
                    knownDevices = store,
                    onAutoFocus = { rid -> fleet.noteAutoFocus(deviceId, rid) },
                    onUserFocus = { rid -> fleet.recordFocus(deviceId, rid) },
                    onIdentity = { msg, pusher -> fleet.onIdentityReadback(deviceId, msg, pusher) },
                    onRocketFix = fleet::noteRocketFrame,
                    fixLookup = fleet::lastValidRocketFix,
                    isFlown = fleet::isFlown,
                )
                seedFocusRocket?.let { session.seedFocusRocket(it) }
                session.start()
                return session
            }

            override fun close(session: DeviceSession) = Unit
        }
        fleet = FleetManager(
            scope = backgroundScope,
            scanner = scanner,
            transportFactory = transports,
            sessionFactory = factory,
            knownDevices = store,
            nowMillis = { currentTime },
        )
        return Composed(fleet, transports, scanner)
    }

    private fun TestScope.connectBs(c: Composed, id: String = "bs:01") {
        c.fleet.scan(userInitiated = true)
        runCurrent()
        c.scanner.flow.tryEmit(BleAdvertisement(deviceId = id, advertisedName = "TR-B-Ground", rssi = -60))
        runCurrent()
        c.fleet.connect(id)
        runCurrent()
    }

    @Test
    fun reconnect_sendsExactlyOneCmd45_inIosOrder() = runTest {
        val c = composed()
        // A base station's own readback: FakeFirmware's default is a rocket,
        // which since #1629 reads its calibration once its role is known.
        c.transports.pendingIdentityJson =
            """{"type":"config_identity","uid":"bs01","un":"Ground","nid":1,"dt":"B"}"""
        connectBs(c)
        advanceTimeBy(1000)   // let the first choreography settle
        runCurrent()
        c.fleet.setFocus("bs:01", rocketId = 3)
        runCurrent()

        // Unexpected drop, then the user connects again (a drop no longer
        // reconnects on its own) on a NEW FakeFirmware; the fresh
        // choreography's 1.0 s config delay elapses.
        c.transports.created.last().fireDisconnect()
        runCurrent()
        connectBs(c)
        advanceTimeBy(1000)
        runCurrent()

        val fresh = c.transports.created.last()
        val cmds = fresh.commandFrames.map { it[0].toInt() }
        // iOS wire contract: [9, 20, 45] — ONE cmd 45, strictly after cmd 20.
        // (The old adopt-time fleet push produced [45, 9, 20, 45].)
        assertEquals(listOf(9, 20, 45), cmds)
        val dev = assertNotNull(c.fleet.devices.value["bs:01"])
        assertEquals(2, dev.generation)
        assertEquals(3, dev.session.focusRocketId.value)
    }

    @Test
    fun relayedTelemetry_populatesFleetFixCache_andSessionMirror() = runTest {
        val c = composed()
        connectBs(c)
        advanceTimeBy(1000)
        runCurrent()

        // Relayed rocket 1 with a valid GPS fix: the per-packet hook must
        // land it in the fleet cache (#140) and — being auto-focused — the
        // session mirror.  This is the path the review proved unreachable.
        val fw = c.transports.created.last()
        fw.emitTelemetryJson(
            """{"st":"INFLIGHT","rid":1,"lat":33.7,"lon":-118.4,"nsat":8,"fs":8}""",
        )
        runCurrent()

        assertTrue(c.fleet.lastValidRocketFixes.value.isNotEmpty(), "fleet cache latched")
        val session = assertNotNull(c.fleet.devices.value["bs:01"]).session
        val mirror = assertNotNull(session.lastValidRocketFix.value, "session mirror latched")
        assertEquals(33.7, mirror.latitude, 1e-9)

        // A GPS-less packet must NOT blank either (#140's whole point).
        fw.emitTelemetryJson("""{"st":"LANDED","rid":1}""")
        runCurrent()
        assertEquals(33.7, assertNotNull(session.lastValidRocketFix.value).latitude, 1e-9)
    }

    /** What this phone has on the board ID may be another board's by the time the record is looked at. */
    @Test
    fun aSavedLanding_isNamedOnlyByWhatTheBoardSends() = runTest {
        val c = composed()
        c.transports.pendingIdentityJson =
            """{"type":"config_identity","uid":"b1","un":"Ground","nid":1,"dt":"B"}"""
        connectBs(c)
        advanceTimeBy(1000)
        runCurrent()
        val known = c.fleet.knownDevices
        known.deviceDidReportIdentity("A1", "Bench 1", BleDeviceType.ROCKET, networkID = 1, rocketID = 1, pusher = null)
        val log = LandingLog(file = null, backgroundScope, clock = { currentTime })
        log.nameFor = { key -> c.fleet.givenNameOf(key) }
        fun hears(name: String) {
            val frame = """{"rid":1,$name"st":"INFLIGHT","fs":1,"lat":39.0,"lon":-76.1,"nsat":8,"palt":50.0}"""
            c.transports.created.last().emitTelemetryJson(frame)
            runCurrent()
            // As it is keyed until the base station has said its network.
            log.noteFrame(assertNotNull(TelemetryData.decode(frame)), RocketKey(0, 1))
            log.flush()
            advanceTimeBy(2_000)
        }
        hears(name = "")
        assertEquals("Bench 1", RocketRoster.build(c.fleet.devices.value.values, known.devices.value).single().name)
        assertEquals("Rocket 1", log.landings.value.single().rocketName)
        hears(name = """"run":"Booster",""")
        assertEquals("Booster", log.landings.value.single().rocketName)
    }

    // ── #1676: the flown latch across a reconnect (the recovery walk) ──────

    /**
     * Rocket 1 (followed, first heard) sends [rocket1] while rocket 2 sits on
     * the pad; then the link drops on the walk and the user connects again.
     * For a minute the base station re-pushes rocket 1's last frame, marked
     * stale (it has not heard it since), and relays the pad rocket live.
     * Returns the new session.
     */
    private fun TestScope.recoveryWalk(c: Composed, rocket1: String): DeviceSession {
        val bsIdentity = """{"type":"config_identity","uid":"b1","un":"Ground","nid":1,"dt":"B"}"""
        c.transports.pendingIdentityJson = bsIdentity
        connectBs(c)
        advanceTimeBy(1000)
        runCurrent()
        val fw1 = c.transports.created.last()
        fw1.emitTelemetryJson(rocket1)
        fw1.emitTelemetryJson("""{"st":"READY","rid":2,"run":"Pad Rocket"}""")
        runCurrent()
        fw1.fireDisconnect()
        runCurrent()
        connectBs(c)
        advanceTimeBy(1000)
        runCurrent()
        val fw2 = c.transports.created.last()
        val rePush = rocket1.replaceFirst("{", "{\"ds\":1,")
        repeat(12) {
            advanceTimeBy(5_000)
            fw2.emitTelemetryJson(rePush)
            fw2.emitTelemetryJson("""{"st":"READY","rid":2,"run":"Pad Rocket"}""")
            runCurrent()
        }
        val dev = assertNotNull(c.fleet.devices.value["bs:01"])
        assertEquals(2, dev.generation, "a new session after the reconnect")
        return dev.session
    }

    @Test
    fun aRocketThatFlew_keepsTheScreenThroughAReconnect() = runTest {
        // iOS testFlownLatch_survivesTheBaseStationBeingRebuilt + the heal skip.
        val c = composed()
        val session = recoveryWalk(
            c,
            """{"st":"INFLIGHT","rid":1,"run":"Booster","fs":1,"lat":33.7,"lon":-118.4,"nsat":8}""",
        )
        assertEquals(setOf(RocketKey(1, 1)), c.fleet.flownRockets.value)
        assertEquals(1, session.focusRocketId.value, "the rocket being recovered keeps the screen")
        assertEquals(1, c.fleet.focusFor("bs:01"))
        assertEquals(33.7, assertNotNull(session.lastValidRocketFix.value).latitude, 1e-9, "with its last fix")
    }

    @Test
    fun aRocketThatNeverFlew_stillHealsToTheOneOnTheAir() = runTest {
        // The #1052 heal is unchanged for a rocket that has not flown.
        val c = composed()
        val session = recoveryWalk(c, """{"st":"READY","rid":1,"run":"Booster"}""")
        assertTrue(c.fleet.flownRockets.value.isEmpty())
        assertEquals(2, session.focusRocketId.value)
    }

    // ── #1040 / #1041: what the session decides reaches the fleet ─────────

    @Test
    fun userFocusSwitch_survivesReconnect_andRepinsTheChosenRocket() = runTest {
        val c = composed()
        // The readback must keep this link a base station, or the relayed
        // path (and with it the auto-latch) is skipped after 1 s.
        c.transports.pendingIdentityJson =
            """{"type":"config_identity","uid":"b1","un":"Ground","nid":1,"dt":"B"}"""
        connectBs(c)
        advanceTimeBy(1000)
        runCurrent()
        val fw1 = c.transports.created.last()
        // Rocket 1 is heard first → sticky auto-focus 1 on the fleet map.
        fw1.emitTelemetryJson("""{"st":"READY","rid":1}""")
        runCurrent()
        assertEquals(1, c.fleet.focusFor("bs:01"))
        // The operator taps rocket 2 in the roster: session-level switch.
        val session1 = assertNotNull(c.fleet.devices.value["bs:01"]).session
        session1.setFocusRocket(2)
        runCurrent()
        // #1040: the FLEET map moved too (before this it still said 1).
        assertEquals(2, c.fleet.focusFor("bs:01"))
        // Link drops and the user connects again → a NEW session is seeded
        // from the map and its choreography re-pushes cmd 45 — for rocket 2,
        // not rocket 1.
        fw1.fireDisconnect()
        runCurrent()
        connectBs(c)
        advanceTimeBy(1000)
        runCurrent()
        val fresh = c.transports.created.last()
        val dev = assertNotNull(c.fleet.devices.value["bs:01"])
        assertEquals(2, dev.generation)
        assertEquals(2, dev.session.focusRocketId.value, "re-seeded from the user's choice")
        assertEquals(listOf(2), fresh.focusPins, "cmd 45 carries the user's rocket, not the first heard")
    }

    @Test
    fun identityReadback_updatesTheFleetRecord_notJustTheSession() = runTest {
        val c = composed()
        // Advertised as a rocket; the config_identity readback says base station.
        c.fleet.scan(userInitiated = true)
        runCurrent()
        c.scanner.flow.tryEmit(BleAdvertisement(deviceId = "x:01", advertisedName = "TR-R-Guess", rssi = -60))
        runCurrent()
        c.transports.pendingIdentityJson =
            """{"type":"config_identity","uid":"u-9","un":"REALLY-A-BS","nid":4,"dt":"B","fw":"1.2.3"}"""
        c.fleet.connect("x:01")
        runCurrent()
        val before = assertNotNull(c.fleet.devices.value["x:01"])
        assertEquals(BleDeviceType.ROCKET, before.deviceType, "connect-time guess from the name")
        assertEquals(BleDeviceType.ROCKET, before.session.identity.value.deviceType, "#1041: the session starts from the fleet's seed")
        advanceTimeBy(1000)   // cmd 20 → identity readback
        runCurrent()
        val after = assertNotNull(c.fleet.devices.value["x:01"])
        // #1041: the fleet's OWN record follows the readback (voice routing and
        // the foreground-BS pick read this; it used to stay frozen at the guess).
        assertEquals(BleDeviceType.BASE_STATION, after.deviceType)
        assertEquals("REALLY-A-BS", after.unitName)
        assertEquals("u-9", after.unitId)
        assertEquals(BleDeviceType.BASE_STATION, after.session.identity.value.deviceType)
        // And the registry got it exactly once (through the fleet).
        assertEquals("REALLY-A-BS", c.fleet.knownDevices.device("u-9")?.name)
    }

    // ── #1676 item 2: the free radio ID counts rockets the fleet hears ─────

    @Test
    fun rocketIdsInUse_includesRocketsHeardOnlyThroughTheBaseStation() = runTest {
        val c = composed()
        c.fleet.knownDevices.deviceDidReportIdentity("aaa", "Booster", BleDeviceType.ROCKET, 7, 1, null)
        c.transports.pendingIdentityJson =
            """{"type":"config_identity","uid":"bs01","un":"Ground","nid":7,"dt":"B"}"""
        connectBs(c)
        advanceTimeBy(1000)
        runCurrent()
        // A rocket with no registry record, heard only over LoRa.
        c.transports.created.last().emitTelemetryJson("""{"rid":3,"run":"Stranger","st":"READY"}""")
        runCurrent()

        val taken = c.fleet.rocketIdsInUse(networkId = 7, excludingUnitId = "new")
        assertEquals(setOf(1, 3), taken, "a rocket with no record still holds the ID it transmits under")
        assertEquals(2, KnownDeviceStore.provisioningRocketID(reported = 1, taken = taken))
        assertTrue(
            c.fleet.rocketIdsInUse(networkId = 8, excludingUnitId = "new").isEmpty(),
            "another network's IDs are free",
        )
    }

    @Test
    fun rocketIdsInUse_theBoardBeingSetUp_isNotSomeoneElse() = runTest {
        val c = composed()
        c.transports.pendingIdentityJson =
            """{"type":"config_identity","uid":"bs01","un":"Ground","nid":7,"dt":"B"}"""
        connectBs(c, id = "bs:01")
        advanceTimeBy(1000)
        runCurrent()
        val bsFw = c.transports.created.last()
        // The new board, on the air as rocket 3 and connected directly too.
        c.transports.pendingIdentityJson =
            """{"type":"config_identity","uid":"new","un":"Fresh","nid":7,"rid":3,"dt":"R"}"""
        connectBs(c, id = "r:01")
        advanceTimeBy(1000)
        runCurrent()
        bsFw.emitTelemetryJson("""{"rid":3,"run":"Fresh","st":"READY"}""")
        runCurrent()

        assertTrue(c.fleet.rocketIdsInUse(networkId = 7, excludingUnitId = "new").isEmpty())
        assertEquals(setOf(3), c.fleet.rocketIdsInUse(networkId = 7, excludingUnitId = "other"))
        assertEquals(3, KnownDeviceStore.provisioningRocketID(reported = 3, taken = emptySet()))
    }

    // ── #1676 items 4 and 5: pins, and what a relayed rocket runs ─────────

    @Test
    fun aRocketSeenOverBluetooth_saysWhatItRuns_whenHeardOnlyThroughTheBaseStation() = runTest {
        val c = composed()
        c.transports.pendingIdentityJson =
            """{"type":"config_identity","uid":"bs01","un":"Ground","nid":7,"dt":"B","fw":"ee4fe786-bs+20261019-1830"}"""
        connectBs(c, id = "bs:01")
        advanceTimeBy(1000)
        runCurrent()
        val bsFw = c.transports.created.last()

        // Booster on the bench over Bluetooth: config_identity, then fc_identity.
        c.transports.pendingIdentityJson =
            """{"type":"config_identity","uid":"boo","un":"Booster","nid":7,"rid":1,"dt":"R","fw":"ab12cd34-v9+20261001-0900"}"""
        c.transports.pendingFcIdentityJson =
            """{"type":"fc_identity","fc_fw":"ab12cd34-v9+20261001-0900","fc_board":"V9","oc_board":"V9"}"""
        connectBs(c, id = "r:01")
        advanceTimeBy(1000)
        runCurrent()
        val rec = assertNotNull(c.fleet.knownDevices.device("boo"))
        assertEquals("ab12cd34-v9+20261001-0900", rec.ocFirmware, "the fleet's readback path keeps fw")
        assertEquals("ab12cd34-v9+20261001-0900", rec.fcFirmware)
        assertEquals("V9", rec.ocBoard)

        // Off Bluetooth and onto the pad: heard only through the base station,
        // next to Dart, which was never connected directly.
        c.fleet.disconnect("r:01")
        runCurrent()
        bsFw.emitTelemetryJson("""{"rid":1,"run":"Booster","st":"READY"}""")
        bsFw.emitTelemetryJson("""{"rid":2,"run":"Dart","st":"READY"}""")
        runCurrent()

        val devices = c.fleet.devices.value.values
        val bs = assertNotNull(devices.singleOrNull { it.deviceId == "bs:01" })
        val subjects = FleetDashboard.displayed(
            FleetDashboard.scoped(RocketRoster.build(devices, known = emptyList()), bs), hidden = emptySet(), shown = null,
        )
        assertEquals(listOf("Booster", "Dart"), subjects.map { it.name })
        assertTrue(subjects.all { it.isRelayOnly })

        val records = c.fleet.knownDevices.devices.value
        val units = FirmwareStamp.units(bs, subjects, records, currentTime)
        assertEquals(
            listOf(bs.session.displayName, "Booster"), units.map { it.label },
            "Dart has no record, so nothing to compare",
        )
        assertEquals(
            "Firmware differs — ee4fe786: ${bs.session.displayName} · ab12cd34: Booster",
            FirmwareStamp.mismatchLine(units),
        )
        val booster = assertNotNull(FirmwareStamp.record(subjects[0], records, currentTime))
        assertEquals("Board V9 · fw ab12cd34", FirmwareStamp.identityLine(booster))
        assertNull(FirmwareStamp.record(subjects[1], records, currentTime))
    }
}
