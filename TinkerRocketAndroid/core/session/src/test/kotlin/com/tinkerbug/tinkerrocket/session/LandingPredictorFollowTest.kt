package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.launch
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertSame
import kotlin.test.assertTrue

/**
 * #1939: the landing predictor follows the active device for the whole
 * connected session, Map tab shown or not.
 *
 * It used to be attached only while the Map tab was composed (MapTab's
 * DisposableEffect), so with another tab up it fetched no pad winds and made
 * no predictions. Every test here composes the production stack — a
 * FleetManager driving REAL DeviceSessions over [FakeFirmware] — and binds
 * the predictor the way AppContainer does: [LandingPredictor.followActiveDevice]
 * on every `devices` / `activeDeviceId` emission. No map is composed anywhere.
 */
@OptIn(ExperimentalCoroutinesApi::class)
class LandingPredictorFollowTest {

    private class FirmwareFactory(private val scope: CoroutineScope) : TransportFactory {
        val created = mutableListOf<FakeFirmware>()
        override fun create(deviceId: String, autoConnect: Boolean): BleTransport =
            FakeFirmware(scope).also { created += it }
    }

    private class ScriptedScanner : BleScanner {
        val flow = MutableSharedFlow<BleAdvertisement>(extraBufferCapacity = 16)
        override fun advertisements(): Flow<BleAdvertisement> = flow
    }

    private class MemActive : ActiveProfileStorage {
        var id: String? = null
        override fun loadActiveId() = id
        override fun saveActiveId(id: String?) { this.id = id }
    }

    private class Rig(
        val fleet: FleetManager<DeviceSession>,
        val transports: FirmwareFactory,
        val scanner: ScriptedScanner,
        val store: RocketProfileStore,
        val predictor: LandingPredictor,
    )

    private fun wind() = WindProfile(
        layers = listOf(WindLayer(0.0, 10.0, 250.0), WindLayer(2000.0, 15.0, 250.0)),
        groundElevFt = 0.0, lat = 39.0, lon = -76.1,
    )

    private fun TestScope.rig(
        dir: File,
        windFetcher: suspend (Double, Double) -> WindProfile?,
    ): Rig {
        val transports = FirmwareFactory(backgroundScope)
        val scanner = ScriptedScanner()
        val known = KnownDeviceStore(InMemoryKnownStorage())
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
                    knownDevices = known,
                    onAutoFocus = { rid -> fleet.noteAutoFocus(deviceId, rid) },
                    onUserFocus = { rid -> fleet.recordFocus(deviceId, rid) },
                    onIdentity = { msg, pusher -> fleet.onIdentityReadback(deviceId, msg, pusher) },
                    onRocketFix = fleet::recordRocketFix,
                    fixLookup = fleet::lastValidRocketFix,
                )
                seedFocusRocket?.let { session.seedFocusRocket(it) }
                session.start()
                return session
            }

            override fun close(session: DeviceSession) = session.close()
        }
        fleet = FleetManager(
            scope = backgroundScope,
            scanner = scanner,
            transportFactory = transports,
            sessionFactory = factory,
            knownDevices = known,
            nowMillis = { currentTime },
        )

        val store = RocketProfileStore(dir, MemActive()) { 1_000 }
        val rocket = store.addRocket("Follow")
        store.moveBoard("a1b2c3d4", rocket.id)   // the board every FakeFirmware says it is

        val predictor = LandingPredictor(backgroundScope, known, windFetcher = windFetcher, clock = { currentTime })
        // AppContainer.routeDeviceBindings' predictor line, on the same edges
        // its process-scope collector re-routes on.
        backgroundScope.launch {
            combine(fleet.devices, fleet.activeDeviceId) { _, _ -> }
                .collect { predictor.followActiveDevice(fleet, store) }
        }
        return Rig(fleet, transports, scanner, store, predictor)
    }

    private fun TestScope.connect(r: Rig, id: String, name: String) {
        r.fleet.scan(userInitiated = true)
        runCurrent()
        r.scanner.flow.tryEmit(BleAdvertisement(deviceId = id, advertisedName = name, rssi = -60))
        runCurrent()
        r.fleet.connect(id)
        runCurrent()
        advanceTimeBy(1_000)   // the connect choreography settles
        runCurrent()
    }

    private fun padFrame() = """{"st":"READY","lat":39.0,"lon":-76.1,"nsat":8}"""

    /** Under drogue: 300 m up, falling at 20 m/s. */
    private fun descentFrame(lat: Double) =
        """{"st":"INFLIGHT","lat":$lat,"lon":-76.1,"nsat":8,"palt":300.0,"arate":-20.0}"""

    private fun tempDir(): File =
        File.createTempFile("follow", "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }

    @Test
    fun padWinds_areFetchedWithTheMapTabClosed() = runTest {
        val dir = tempDir()
        try {
            var calls = 0
            val r = rig(dir) { _, _ -> calls++; wind() }
            connect(r, "rocket:01", "TR-R-One")

            r.transports.created.last().emitTelemetryJson(padFrame())
            runCurrent()

            assertEquals(1, calls, "the pad frame fetched the winds with no map composed")
            assertNotNull(r.predictor.windProfile.value)
            assertNotNull(r.predictor.prediction.value, "and it predicts (the pin at the pad)")
        } finally {
            dir.deleteRecursively()
        }
    }

    /**
     * The flight goes on with the map closed: the prediction keeps following
     * the frames, and a link drop and a reconnect keep it and the pad winds.
     */
    @Test
    fun prediction_keepsUpdatingWithTheMapTabClosed_andSurvivesADropAndReconnect() = runTest {
        val dir = tempDir()
        try {
            var calls = 0
            val r = rig(dir) { _, _ -> calls++; wind() }
            connect(r, "rocket:01", "TR-R-One")
            val fw1 = r.transports.created.last()
            fw1.emitTelemetryJson(padFrame())
            runCurrent()
            val padWinds = assertNotNull(r.predictor.windProfile.value)

            fw1.emitTelemetryJson(descentFrame(lat = 39.000))
            runCurrent()
            val first = assertNotNull(r.predictor.prediction.value)
            assertEquals(LandingSnapshotSource.GNSS, first.snapshotSource, "the descent branch")
            assertTrue(first.snapshotAltAglFt > 900.0, "from the descent frame, not the pad pin")
            // FROM 250° drifts it east; still air would land it straight below.
            assertTrue(first.landingLon - first.snapshotLon > 0.001, "cast WITH the pad winds")

            advanceTimeBy(500)
            fw1.emitTelemetryJson(descentFrame(lat = 39.001))
            runCurrent()
            val second = assertNotNull(r.predictor.prediction.value)
            assertEquals(39.001, second.snapshotLat, 1e-9, "the next frame re-predicted")

            // The link drops mid-descent: the device leaves the fleet and the
            // binding unsubscribes. The pin and the winds stay.
            fw1.fireDisconnect()
            runCurrent()
            assertNull(r.fleet.devices.value["rocket:01"])
            assertEquals(second, r.predictor.prediction.value, "the pinned prediction survives the drop")
            assertSame(padWinds, r.predictor.windProfile.value, "and so do the pad winds")

            // The user connects again: a NEW session for the same device.
            connect(r, "rocket:01", "TR-R-One")
            assertSame(padWinds, r.predictor.windProfile.value, "a reconnect keeps the winds")
            r.transports.created.last().emitTelemetryJson(descentFrame(lat = 39.002))
            runCurrent()
            assertEquals(39.002, assertNotNull(r.predictor.prediction.value).snapshotLat, 1e-9)
            assertEquals(1, calls, "no refetch: the reconnect is in flight, off the pad")
        } finally {
            dir.deleteRecursively()
        }
    }

    /** The board on the link is in Follow; the active rocket is another, whose main is slow from 700 ft. */
    @Test
    fun onADirectLink_theSettingsAreThoseOfTheRocketTheBoardIsIn() = runTest {
        val dir = tempDir()
        try {
            val r = rig(dir) { _, _ -> null }
            r.store.updateRocket(r.store.rockets.value.single().id) { it.copy(hasDrogue = false, mainRateFps = 30.0) }
            val active = r.store.addRocket("Atlas").id
            r.store.updateRocket(active) { it.copy(mainRateFps = 15.0, mainDeployAltAglFt = 700.0) }
            r.store.setActive(active)
            connect(r, "rocket:01", "TR-R-One")
            r.transports.created.last().emitTelemetryJson(descentFrame(lat = 39.0))
            runCurrent()
            assertEquals(15.0, assertNotNull(r.predictor.prediction.value).descentTrack.last().timeS, 1.0)
        } finally {
            dir.deleteRecursively()
        }
    }

    /**
     * The board on the link is in no rocket: rough, and only once it falls.
     * Then it is put in one, and the next frame says what it says for any
     * rocket, a repeat of the last too.
     */
    @Test
    fun withNoRocket_thePredictionIsRoughUntilTheRocketIsKnown() = runTest {
        val dir = tempDir()
        try {
            val r = rig(dir) { _, _ -> null }
            r.store.unassignBoard("a1b2c3d4")
            connect(r, "rocket:01", "TR-R-One")
            val fw = r.transports.created.last()
            fun frame(lat: Double, rest: String): LandingPrediction? {
                fw.emitTelemetryJson("""{"st":"INFLIGHT","lat":$lat,"lon":-76.1,"nsat":8,"palt":300.0,$rest}""")
                runCurrent()
                return r.predictor.prediction.value
            }
            assertNull(frame(39.0, """"fs":513,"arate":60.0,"ve":5.0,"vn":0.0,"vu":60.0"""), "going up")
            assertNull(frame(39.1, """"fs":517,"arate":0.0"""), "not falling yet")
            val rough = assertNotNull(frame(39.2, """"fs":517,"arate":-20.0"""))
            assertTrue(rough.isRough)
            assertEquals(15.0, rough.descentTrack.last().timeS, 1.0, "300 m at 20 m/s")

            r.store.moveBoard("a1b2c3d4", r.store.rockets.value.single().id)
            assertEquals(false, frame(39.2, """"fs":517,"arate":-20.0,"ds":1,"age":0""")?.isRough)
        } finally {
            dir.deleteRecursively()
        }
    }

    /** A different device is a different rocket: #1056's rule still resets. */
    @Test
    fun anotherDevice_resetsThePredictionAndTheWinds() = runTest {
        val dir = tempDir()
        try {
            val r = rig(dir) { _, _ -> wind() }
            connect(r, "rocket:01", "TR-R-One")
            val fw1 = r.transports.created.last()
            fw1.emitTelemetryJson(padFrame())
            runCurrent()
            fw1.emitTelemetryJson(descentFrame(lat = 39.0))
            runCurrent()
            assertNotNull(r.predictor.prediction.value)
            fw1.fireDisconnect()
            runCurrent()

            connect(r, "rocket:02", "TR-R-Two")
            assertNull(r.predictor.prediction.value, "another device starts clean")
            assertNull(r.predictor.windProfile.value)
        } finally {
            dir.deleteRecursively()
        }
    }

    /**
     * A reconnect while the pad wind fetch is still out must not lose it. The
     * old attach cancelled the fetch, and the stamp it left suppressed the
     * refetch for an hour, so the flight flew with no wind.
     */
    @Test
    fun reconnectDuringThePadWindFetch_stillGetsTheWinds() = runTest {
        val dir = tempDir()
        try {
            var calls = 0
            val gate = CompletableDeferred<WindProfile?>()
            val r = rig(dir) { _, _ -> calls++; gate.await() }
            connect(r, "rocket:01", "TR-R-One")
            val fw1 = r.transports.created.last()
            fw1.emitTelemetryJson(padFrame())
            runCurrent()
            assertEquals(1, calls)

            fw1.fireDisconnect()
            runCurrent()
            connect(r, "rocket:01", "TR-R-One")
            r.transports.created.last().emitTelemetryJson(padFrame())
            runCurrent()
            assertEquals(1, calls, "one request while one is in flight (#1051)")

            gate.complete(wind())
            runCurrent()
            assertNotNull(r.predictor.windProfile.value, "the fetch that was out lands")
        } finally {
            dir.deleteRecursively()
        }
    }
}
