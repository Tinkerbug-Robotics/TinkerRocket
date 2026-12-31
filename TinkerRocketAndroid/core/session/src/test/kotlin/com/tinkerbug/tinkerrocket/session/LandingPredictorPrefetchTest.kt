package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import java.io.File
import java.io.IOException
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull

/**
 * The wind-prefetch and attach/detach lifecycle of [LandingPredictor]
 * (#1044 #1051 #1056). The cast arithmetic is covered by LandingCastTest;
 * these pin the guard that used to fire a network request on every
 * preflight frame until one succeeded, and the attach() that used to wipe
 * the pinned prediction and cached wind on every reconnect.
 */
@OptIn(ExperimentalCoroutinesApi::class)
class LandingPredictorPrefetchTest {
    private fun pad(lat: Double = 39.0, lon: Double = -76.1): TelemetryData =
        assertNotNull(TelemetryData.decode("""{"st":"READY","lat":$lat,"lon":$lon,"nsat":8}"""))

    private fun wind() = WindProfile(
        layers = listOf(WindLayer(0.0, 6.0, 250.0)),
        groundElevFt = 0.0, lat = 39.0, lon = -76.1,
    )

    private class MemActive : ActiveProfileStorage {
        var id: String? = null
        override fun loadActiveId() = id
        override fun saveActiveId(id: String?) { this.id = id }
    }

    private val known = KnownDeviceStore(InMemoryKnownStorage())

    private fun tempStore(): RocketProfileStore {
        val dir = File.createTempFile("profiles", "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }
        return RocketProfileStore(dir, MemActive()) { 1000 }
    }

    /** The board that every [FakeFirmware] says it is, in a rocket. */
    private fun storeWithItsRocket() = tempStore().apply { moveBoard("a1b2c3d4", addRocket("Atlas").id) }

    @Test
    fun oneFetchInFlight_furtherFramesDoNotLaunchAnother() = runTest {
        var calls = 0
        val gate = CompletableDeferred<WindProfile?>()
        val p = LandingPredictor(backgroundScope, known, windFetcher = { _, _ -> calls++; gate.await() }, clock = { currentTime })
        repeat(5) { p.handleTelemetry(pad()); runCurrent() }
        assertEquals(1, calls, "#1051: one request while one is in flight")
        gate.complete(wind())
        runCurrent()
        assertNotNull(p.windProfile.value)
        assertNull(p.windFetchError.value)
        repeat(5) { advanceTimeBy(1_000); p.handleTelemetry(pad()); runCurrent() }
        assertEquals(1, calls, "a fresh profile at this location suppresses the refetch for an hour")
    }

    @Test
    fun failure_backsOff_thenRetriesOnce() = runTest {
        var calls = 0
        val p = LandingPredictor(
            backgroundScope, known,
            windFetcher = { _, _ -> calls++; throw IOException("no route to host") },
            clock = { currentTime },
        )
        p.handleTelemetry(pad()); runCurrent()
        assertEquals(1, calls)
        assertEquals("no route to host", p.windFetchError.value)
        // The old guard retried on EVERY frame here (no profile yet).
        repeat(10) { advanceTimeBy(1_000); p.handleTelemetry(pad()); runCurrent() }
        assertEquals(1, calls, "no retry inside the 45 s backoff")
        advanceTimeBy(40_000); p.handleTelemetry(pad()); runCurrent()
        assertEquals(2, calls, "exactly one retry once the backoff has passed")
    }

    @Test
    fun nullResult_isSurfacedAndBackedOffLikeAFailure() = runTest {
        var calls = 0
        val p = LandingPredictor(backgroundScope, known, windFetcher = { _, _ -> calls++; null }, clock = { currentTime })
        p.handleTelemetry(pad()); runCurrent()
        assertNotNull(p.windFetchError.value, "a silent parse/HTTP failure is reported")
        repeat(5) { advanceTimeBy(1_000); p.handleTelemetry(pad()); runCurrent() }
        assertEquals(1, calls)
    }

    /** #2157 C6: offline it predicts with the winds saved at home, and goes on asking for new ones. */
    @Test
    fun savedWinds_areUsed_andANewForecastIsStillAskedFor() = runTest {
        var calls = 0
        val evening = wind().copy(fetchedAtMs = -30 * 3_600_000L)
        val p = LandingPredictor(backgroundScope, known, windFetcher = { _, _ -> calls++; evening }, clock = { currentTime })
        p.handleTelemetry(pad()); runCurrent()
        assertEquals(evening, p.windProfile.value)
        assertNull(p.windFetchError.value)
        repeat(10) { advanceTimeBy(1_000); p.handleTelemetry(pad()); runCurrent() }
        assertEquals(1, calls, "no retry inside the 45 s backoff")
        advanceTimeBy(40_000); p.handleTelemetry(pad()); runCurrent()
        assertEquals(2, calls, "an old forecast does not hold off a new one for an hour")
    }

    /** `T06-S3`: the map says when no winds went into it. */
    @Test
    fun aPrediction_knowsWhetherItHadWinds() = runTest {
        for (winds in listOf(null, wind())) {
            val store = storeWithItsRocket()
            val p = LandingPredictor(backgroundScope, known, windFetcher = { _, _ -> winds }, clock = { currentTime })
            val fw = FakeFirmware(backgroundScope)
            val s = DeviceSession(scope = backgroundScope, transport = fw, connectedDeviceName = "One", clock = { currentTime })
            s.start()
            p.attach(s, store, deviceKey = "dev:1")
            runCurrent()
            fw.emitTelemetryJson(FakeFirmware.DEFAULT_IDENTITY_JSON)
            for (sats in 8..9) {
                fw.emitTelemetryJson("""{"st":"READY","lat":39.0,"lon":-76.1,"nsat":$sats}""")
                runCurrent()
            }
            assertEquals(winds != null, assertNotNull(p.prediction.value).hasWinds)
        }
    }

    /** The base station repeats a silent rocket's last packet: the prediction ages with it. */
    @Test
    fun aRepeatedPacket_isNoNewSample() = runTest {
        val store = storeWithItsRocket()
        val p = LandingPredictor(backgroundScope, known, windFetcher = { _, _ -> wind() }, clock = { currentTime })
        val fw = FakeFirmware(backgroundScope)
        val s = DeviceSession(scope = backgroundScope, transport = fw, connectedDeviceName = "One", clock = { currentTime })
        s.start()
        p.attach(s, store, deviceKey = "dev:1")
        runCurrent()
        fw.emitTelemetryJson(FakeFirmware.DEFAULT_IDENTITY_JSON)
        fun falling(lat: Double, more: String = "") {
            fw.emitTelemetryJson("""{"st":"INFLIGHT","lat":$lat,"lon":-76.1,"nsat":8,"palt":300.0,"arate":-20.0$more}""")
            runCurrent()
        }
        advanceTimeBy(100_000)
        falling(39.0, ""","ds":1,"age":30000""") // opened while the rocket was silent already
        assertEquals(70_000L, assertNotNull(p.prediction.value).sampleAtMs, "as old as it says")

        falling(39.001)
        val made = assertNotNull(p.prediction.value)
        assertEquals(100_000L, made.sampleAtMs)
        for (i in 4L..8L) {
            advanceTimeBy(if (i == 4L) 4_000 else 1_000)
            falling(39.001, ""","ds":1,"age":${i * 1000}""")
        }
        assertEquals(made, p.prediction.value, "made once, and not again from each repeat")
        falling(39.002)
        assertEquals(108_000L, p.prediction.value?.sampleAtMs)
    }

    @Test
    fun attach_keepsTheWindAcrossASessionSwap_andResetsForAnotherDevice() = runTest {
        var calls = 0
        val store = tempStore()
        val p = LandingPredictor(backgroundScope, known, windFetcher = { _, _ -> calls++; wind() }, clock = { currentTime })
        val fw1 = FakeFirmware(backgroundScope)
        val s1 = DeviceSession(scope = backgroundScope, transport = fw1, connectedDeviceName = "TR-R-One", clock = { currentTime })
        s1.start()
        p.attach(s1, store, deviceKey = "dev:1")
        runCurrent()
        fw1.emitTelemetryJson("""{"st":"READY","lat":39.0,"lon":-76.1,"nsat":8}""")
        runCurrent()
        assertNotNull(p.windProfile.value)
        assertEquals(1, calls)
        // Reconnect: a NEW session object for the same device (the ladder
        // builds one per reconnect). #1056: the wind must survive, and the
        // fresh session must not trigger a refetch.
        p.detach()
        val fw2 = FakeFirmware(backgroundScope)
        val s2 = DeviceSession(scope = backgroundScope, transport = fw2, connectedDeviceName = "TR-R-One", clock = { currentTime })
        s2.start()
        p.attach(s2, store, deviceKey = "dev:1")
        runCurrent()
        assertNotNull(p.windProfile.value, "survives the session swap")
        fw2.emitTelemetryJson("""{"st":"READY","lat":39.0,"lon":-76.1,"nsat":8}""")
        runCurrent()
        assertEquals(1, calls, "no refetch after the swap")
        // A DIFFERENT device is a different rocket: start clean.
        val fw3 = FakeFirmware(backgroundScope)
        val s3 = DeviceSession(scope = backgroundScope, transport = fw3, connectedDeviceName = "TR-R-Two", clock = { currentTime })
        s3.start()
        p.attach(s3, store, deviceKey = "dev:2")
        runCurrent()
        assertNull(p.windProfile.value, "another device resets the retained state")
    }
}
