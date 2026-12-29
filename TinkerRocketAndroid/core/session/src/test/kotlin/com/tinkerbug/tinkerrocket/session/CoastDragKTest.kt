package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import java.io.File
import java.util.UUID
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertTrue

/**
 * Drag k is fixed (docs/plans/rockets-and-devices.md, "Drag k is fixed"):
 * no setting on the rocket or in its settings, and the live prediction's
 * coast to apogee uses k = 0.0005.  Twin of the iOS checks.
 */
@OptIn(ExperimentalCoroutinesApi::class)
class CoastDragKTest {

    @Test
    fun theCoastsK_isFixedAt0_0005() {
        assertEquals(5e-4, LandingCast.COAST_DRAG_K)
    }

    @Test
    fun aSettingsFileWithBallisticDragK_stillDecodes() {
        // Every settings file saved before 2026-11-27 carries the dropped drag k.
        val decoded = assertNotNull(
            RocketProfileCodec.decode(
                """{"name":"Old","drogueRateFps":55,"mainDeployAltAglFt":600,"ballisticDragK":0.0009,"pidKp":0.5}""",
                nowMs = 0,
            ),
        )
        assertEquals("Old", decoded.name)
        assertEquals(55.0, decoded.drogueRateFps)
        assertEquals(600.0, decoded.mainDeployAltAglFt)
        assertEquals(0.5f, decoded.pidKp)
        // Ignored, and not written back.
        assertFalse(RocketProfileCodec.encode(decoded).contains("ballisticDragK"))
    }

    private class MemActive : ActiveProfileStorage {
        var id: String? = null
        override fun loadActiveId() = id
        override fun saveActiveId(id: String?) { this.id = id }
    }

    /**
     * A coast frame through the real predictor: the track is the ascent and
     * descent cast with k = 0.0005 — identical to what a rocket at the old
     * default k got.
     */
    @Test
    fun theLiveCoast_usesKEquals0_0005() = runTest {
        val dir = File(System.getProperty("java.io.tmpdir"), "coast-${UUID.randomUUID()}")
        try {
            val store = RocketProfileStore(dir, MemActive()) { 1_000 }
            val rocket = store.addRocket("Coast")
            store.moveBoard("a1b2c3d4", rocket.id)

            // No wind (the fetch fails), so the expected cast is still-air.
            val p = LandingPredictor(backgroundScope, KnownDeviceStore(InMemoryKnownStorage()), windFetcher = { _, _ -> null }, clock = { currentTime })
            val fw = FakeFirmware(backgroundScope)
            val s = DeviceSession(scope = backgroundScope, transport = fw, connectedDeviceName = "TR-R-Coast", clock = { currentTime })
            s.start()
            p.attach(s, store, deviceKey = "dev:coast")
            runCurrent()
            fw.emitTelemetryJson(FakeFirmware.DEFAULT_IDENTITY_JSON)
            // Launched and burnt out (fs bits 0x01 | 0x200), climbing at 80 m/s through 300 m.
            fw.emitTelemetryJson(
                """{"st":"INFLIGHT","lat":39.0,"lon":-76.1,"nsat":8,"fs":513,""" +
                    """"palt":300.0,"arate":80.0,"ve":10.0,"vn":-3.0,"vu":80.0}""",
            )
            runCurrent()

            val prediction = assertNotNull(p.prediction.value)
            assertEquals(LandingSnapshotSource.EKF, prediction.snapshotSource, "the coast branch")
            val profile = assertNotNull(store.settingsOf(rocket.id))
            val (expected, _) = LandingCast.simulateAscentThenDescent(
                startLat = 39.0, startLon = -76.1,
                currentAltAglFt = DriftCast.mToFt(300.0f.toDouble()),
                velE = 10.0f.toDouble(), velN = (-3.0f).toDouble(), velU = 80.0f.toDouble(),
                profile = profile, dragK = 5e-4, wind = null,
            )
            assertEquals(expected, prediction.descentTrack)
            // And a different k would have given another track.
            val (other, _) = LandingCast.simulateAscentThenDescent(
                39.0, -76.1, DriftCast.mToFt(300.0f.toDouble()), 10.0, -3.0, 80.0, profile, 1e-3, null,
            )
            assertTrue(other != prediction.descentTrack)
        } finally {
            dir.deleteRecursively()
        }
    }
}
