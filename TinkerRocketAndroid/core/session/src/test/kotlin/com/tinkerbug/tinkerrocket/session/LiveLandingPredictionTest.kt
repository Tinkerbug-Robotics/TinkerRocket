package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import java.io.File
import kotlin.math.exp
import kotlin.math.ln
import kotlin.math.max
import kotlin.math.sqrt
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotEquals
import kotlin.test.assertNotNull
import kotlin.test.assertTrue

/**
 * The live landing prediction with the rocket's drogue deploy
 * (docs/plans/rockets-and-devices.md, "Live landing prediction"): above the
 * drogue (and the main) the rocket is falling free, from an origin set by the
 * observed fall speed.  With no drogue deploy every track is today's.  Twin
 * of the iOS LiveLandingPredictionTests.
 */
@OptIn(ExperimentalCoroutinesApi::class)
class LiveLandingPredictionTest {

    private val g = 9.80665
    private val lat = 39.0
    private val lon = -76.1

    private fun profile(): RocketProfile = RocketProfile.makeDefault("Live", nowMs = 0).copy(
        drogueRateFps = 60.0, mainRateFps = 15.0, mainDeployAltAglFt = 700.0, ballisticDragK = 5e-4,
    )

    private val wind = WindProfile(
        layers = listOf(
            WindLayer(0.0, 6.0, 250.0),
            WindLayer(2000.0, 14.0, 265.0),
            WindLayer(6000.0, 25.0, 285.0),
        ),
        groundElevFt = 0.0, fetchTime = "", lat = lat, lon = lon,
    )

    private val noWind = WindProfile(listOf(WindLayer(0.0, 0.0, 0.0)), 0.0, "", lat, lon)

    /** The descent wrapper exactly as it was before the drogue deploy. */
    private fun todaysDescent(alt: Double, vU: Double, p: RocketProfile, w: WindProfile?): List<TrackPoint> {
        var drogue = p.drogueRateFps
        var main = p.mainRateFps
        val fall = -vU * 3.28084
        if (fall > 0.5) {
            if (alt > p.mainDeployAltAglFt) drogue = fall else main = fall
        }
        return DriftCast.simulateDescent(
            lat, lon, max(alt, 1.0), drogue, main, p.mainDeployAltAglFt,
            w ?: WindProfile(listOf(WindLayer(0.0, 0.0, 0.0)), 0.0, "", lat, lon), forward = true,
        )
    }

    // ── No drogue deploy: today's tracks ─────────────────────────────────

    @Test
    fun noDrogueDeploy_givesExactlyTodaysDescentTracks() {
        val p = profile()
        for (alt in listOf(300.0, 700.0, 2500.0, 6000.0)) {
            for (vU in listOf(0.0, -3.0, -25.0, -80.0, 2.0)) {
                for (w in listOf(wind, null)) {
                    val expected = todaysDescent(alt, vU, p, w)
                    assertEquals(expected, LandingCast.simulateDescentForLanding(lat, lon, alt, vU, p, w))
                    assertEquals(
                        expected,
                        LandingCast.simulateDescentForLanding(lat, lon, alt, vU, p, w, drogueDeployAglFt = null, dragK = 2e-3),
                        "alt=$alt vU=$vU",
                    )
                }
            }
        }
    }

    @Test
    fun noDrogueDeploy_givesExactlyTodaysCoastTrack() {
        val p = profile()
        val k = 5e-4
        val ascent = LandingCast.simulateAscentToApogee(lat, lon, 1500.0, 8.0, -3.0, 120.0, k)
        val apogee = ascent.last()
        val oldDescent = DriftCast.simulateDescent(
            apogee.lat, apogee.lon, max(apogee.altAglFt, 1.0), p.drogueRateFps, p.mainRateFps,
            p.mainDeployAltAglFt, wind, forward = true,
        )
        val oldStitched = ascent + oldDescent.drop(1).map { it.copy(timeS = it.timeS + apogee.timeS) }
        val (stitched, descent) = LandingCast.simulateAscentThenDescent(
            lat, lon, 1500.0, 8.0, -3.0, 120.0, p, k, wind, drogueDeployAglFt = null,
        )
        assertEquals(oldDescent, descent)
        assertEquals(oldStitched, stitched)
        // The spreads too.
        assertEquals(
            LandingCast.ascentDragSpreadMeters(lat, lon, 1500.0, 8.0, -3.0, 120.0, p, k, wind, stitched.last()),
            LandingCast.ascentDragSpreadMeters(lat, lon, 1500.0, 8.0, -3.0, 120.0, p, k, wind, stitched.last(), null),
        )
    }

    // ── Falling free above a late drogue ─────────────────────────────────

    @Test
    fun aboveALateDrogue_theDescentIsTheFreeFallFromTheOriginThenDrogueAndMain() {
        val p = profile()
        val k = p.ballisticDragK
        val alt = 4000.0
        val drogue = 1500.0
        val v0 = 40.0
        val track = LandingCast.simulateDescentForLanding(
            lat, lon, alt, -v0, p, noWind, drogueDeployAglFt = drogue, dragK = k,
        )
        val originFt = alt + DriftCast.mToFt(LandingCast.freeFallDistanceToSpeedM(v0, k))
        val freeFall = DriftCast.freeFallTimeS(DriftCast.ftToM(originFt - drogue), k) -
            DriftCast.freeFallTimeS(DriftCast.ftToM(originFt - alt), k)
        val expected = freeFall + (drogue - 700.0) / p.drogueRateFps + 700.0 / p.mainRateFps
        assertEquals(expected, track.last().timeS, 1e-9)
        // The observed 40 m/s (131 ft/s) did not become the drogue rate.
        val atDrogue = track.first { it.altAglFt == drogue }
        assertEquals(freeFall, atDrogue.timeS, 1e-9)
        assertEquals(TrackPoint(lat, lon, alt, 0.0), track.first())
        assertEquals(0.0, track.last().altAglFt)
    }

    @Test
    fun aFasterObservedFall_landsSoonerThanOneFromRest() {
        val p = profile()
        val fromRest = LandingCast.simulateDescentForLanding(lat, lon, 4000.0, 0.0, p, wind, 1500.0, 5e-4)
        val falling = LandingCast.simulateDescentForLanding(lat, lon, 4000.0, -60.0, p, wind, 1500.0, 5e-4)
        assertTrue(falling.last().timeS < fromRest.last().timeS)
        val dFast = DriftCast.haversineM(lat, lon, falling.last().lat, falling.last().lon)
        val dRest = DriftCast.haversineM(lat, lon, fromRest.last().lat, fromRest.last().lon)
        assertTrue(dFast < dRest, "less time up, less drift: $dFast vs $dRest m")
        // A rising reading (v0 < 0) counts as from rest.
        assertEquals(fromRest, LandingCast.simulateDescentForLanding(lat, lon, 4000.0, 3.0, p, wind, 1500.0, 5e-4))
    }

    @Test
    fun belowTheDrogueDeploy_theObservedRateStillReplacesTheDrogueRate() {
        val p = profile()
        // Under the drogue (1200 < 1500) and above the main: as today.
        val vU = -25.0
        val expected = todaysDescent(1200.0, vU, p, wind)
        assertEquals(expected, LandingCast.simulateDescentForLanding(lat, lon, 1200.0, vU, p, wind, 1500.0, 5e-4))
        // Below the main as well.
        assertEquals(
            todaysDescent(500.0, -6.0, p, wind),
            LandingCast.simulateDescentForLanding(lat, lon, 500.0, -6.0, p, wind, 1500.0, 5e-4),
        )
        // A drogue set below the main: above the main the rocket is falling
        // free, below it the observed rate replaces the main rate as today.
        assertEquals(
            todaysDescent(600.0, -6.0, p, wind),
            LandingCast.simulateDescentForLanding(lat, lon, 600.0, -6.0, p, wind, 300.0, 5e-4),
        )
        assertNotEquals(
            todaysDescent(2000.0, -40.0, p, wind),
            LandingCast.simulateDescentForLanding(lat, lon, 2000.0, -40.0, p, wind, 300.0, 5e-4),
        )
    }

    // ── The equivalent fall distance ─────────────────────────────────────

    /** Speed after falling [s] m from rest with drag k: v² = (g/k)(1 − e^(−2ks)). */
    private fun speedAfter(s: Double, k: Double) =
        if (k == 0.0) sqrt(2 * g * s) else sqrt(g / k * (1 - exp(-2 * k * s)))

    @Test
    fun theEquivalentDistance_roundTrips() {
        for (k in listOf(0.0, 1e-4, 5e-4, 2e-3)) {
            val terminal = if (k == 0.0) Double.POSITIVE_INFINITY else sqrt(g / k)
            for (v0 in listOf(0.0, 5.0, 30.0, 60.0)) {
                if (v0 >= 0.99 * terminal) continue
                val s0 = LandingCast.freeFallDistanceToSpeedM(v0, k)
                assertEquals(v0, speedAfter(s0, k), 1e-9 * max(1.0, v0), "k=$k v0=$v0")
            }
        }
        assertEquals(30.0 * 30.0 / (2 * g), LandingCast.freeFallDistanceToSpeedM(30.0, 0.0), 1e-12)
        assertEquals(0.0, LandingCast.freeFallDistanceToSpeedM(-12.0, 5e-4))
        assertEquals(0.0, LandingCast.freeFallDistanceToSpeedM(-12.0, 0.0))
    }

    @Test
    fun theEquivalentDistance_isCappedAtTerminalSpeed() {
        val k = 5e-4
        val terminal = sqrt(g / k)
        val cap = -ln(1 - 0.999) / (2 * k)
        assertEquals(cap, LandingCast.freeFallDistanceToSpeedM(terminal, k), 1e-9)
        assertEquals(cap, LandingCast.freeFallDistanceToSpeedM(terminal * 3, k), 1e-9)
        assertTrue(LandingCast.freeFallDistanceToSpeedM(terminal * 0.9, k) < cap)
        // A reading past terminal speed still gives a finite cast.
        val t = LandingCast.simulateDescentForLanding(lat, lon, 5000.0, -terminal * 2, profile(), wind, 1500.0, k)
        assertTrue(t.all { it.timeS.isFinite() && it.lat.isFinite() })
    }

    // ── Coast ────────────────────────────────────────────────────────────

    @Test
    fun coastWithALateDrogue_hasAShorterDescentThanWithTheDrogueAtApogee() {
        val p = profile()
        val k = 5e-4
        val (_, atApogee) = LandingCast.simulateAscentThenDescent(lat, lon, 1500.0, 8.0, -3.0, 150.0, p, k, wind)
        val (stitched, late) = LandingCast.simulateAscentThenDescent(
            lat, lon, 1500.0, 8.0, -3.0, 150.0, p, k, wind, drogueDeployAglFt = 1000.0,
        )
        assertTrue(late.last().timeS < atApogee.last().timeS)
        // The free fall starts from rest at the predicted apogee, with the ascent's k.
        val apogeeFt = late.first().altAglFt
        val atDrogue = late.first { it.altAglFt == 1000.0 }
        assertEquals(DriftCast.freeFallTimeS(DriftCast.ftToM(apogeeFt - 1000.0), k), atDrogue.timeS, 1e-9)
        assertEquals(stitched.last().timeS, stitched[stitched.size - late.size].timeS + late.last().timeS, 1e-9)
        // And the k ± 50% spread now moves the free fall too.
        val spread = LandingCast.ascentDragSpreadMeters(
            lat, lon, 1500.0, 8.0, -3.0, 150.0, p, k, wind, stitched.last(), drogueDeployAglFt = 1000.0,
        )
        val spreadAtApogee = LandingCast.ascentDragSpreadMeters(
            lat, lon, 1500.0, 8.0, -3.0, 150.0, p, k, wind,
            LandingCast.simulateAscentThenDescent(lat, lon, 1500.0, 8.0, -3.0, 150.0, p, k, wind).first.last(),
        )
        assertNotEquals(spreadAtApogee, spread)
    }

    // ── The live predictor reads the active rocket's drogue deploy ───────

    private class MemActive : ActiveProfileStorage {
        var id: String? = null
        override fun loadActiveId() = id
        override fun saveActiveId(id: String?) { this.id = id }
    }

    @Test
    fun thePredictor_usesTheActiveRocketsDrogueDeploy() = runTest {
        val dir = File(System.getProperty("java.io.tmpdir"), "live-${java.util.UUID.randomUUID()}")
        try {
            val store = RocketProfileStore(dir, MemActive()) { 1_000 }
            val rocket = store.addRocket("Live")
            store.updateRocket(rocket.id) { it.copy(drogueDeployAltAglFt = 1500.0) }
            val set = assertNotNull(store.moveBoard("unit-1", rocket.id))
            store.setActive(set.id)

            // No wind (the fetch fails), so the expected cast is still-air.
            val p = LandingPredictor(backgroundScope, windFetcher = { _, _ -> null }, clock = { currentTime })
            val fw = FakeFirmware(backgroundScope)
            val s = DeviceSession(scope = backgroundScope, transport = fw, connectedDeviceName = "TR-R-Live", clock = { currentTime })
            s.start()
            p.attach(s, store, deviceKey = "dev:live")
            runCurrent()
            // Falling at 40 m/s through 1219.2 m (4000 ft), above the 1500 ft drogue.
            fw.emitTelemetryJson("""{"st":"INFLIGHT","lat":39.0,"lon":-76.1,"nsat":8,"palt":1219.2,"arate":-40.0}""")
            runCurrent()

            val prediction = assertNotNull(p.prediction.value)
            val profile = assertNotNull(store.activeFlightProfile())
            val altFt = DriftCast.mToFt(1219.2f.toDouble())
            val expected = LandingCast.simulateDescentForLanding(
                39.0, -76.1, altFt, (-40.0f).toDouble(), profile, null,
                drogueDeployAglFt = 1500.0, dragK = profile.ballisticDragK,
            )
            assertEquals(expected, prediction.descentTrack)
            assertNotEquals(
                LandingCast.simulateDescentForLanding(39.0, -76.1, altFt, (-40.0f).toDouble(), profile, null),
                prediction.descentTrack,
                "the drogue deploy changed the cast",
            )
        } finally {
            dir.deleteRecursively()
        }
    }
}
