package com.tinkerbug.tinkerrocket.session

import java.util.UUID
import kotlin.math.abs
import kotlin.math.acosh
import kotlin.math.cosh
import kotlin.math.exp
import kotlin.math.ln
import kotlin.math.min
import kotlin.math.sqrt
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * Drift Prediction (docs/plans/rockets-and-devices.md, "Drift Prediction"):
 * the forward descent with a free fall above the drogue deploy, the rocket's
 * new fields, the Open-Meteo error reason and the compass labels.  Twin of
 * the iOS DriftPredictionTests.
 */
class DriftPredictionTest {

    private val g = 9.80665

    /** Winds that vary with height, so a changed layer split would show. */
    private val shearedWind = WindProfile(
        layers = listOf(
            WindLayer(0.0, 6.0, 250.0),
            WindLayer(1500.0, 14.0, 265.0),
            WindLayer(4000.0, 22.0, 280.0),
            WindLayer(9000.0, 35.0, 300.0),
        ),
        groundElevFt = 1200.0, fetchTime = "2026-11-28T15:00Z", lat = 40.0, lon = -105.0,
    )

    private fun uniformWind(kts: Double, fromDeg: Double) = WindProfile(
        layers = listOf(WindLayer(0.0, kts, fromDeg), WindLayer(30000.0, kts, fromDeg)),
        groundElevFt = 0.0, fetchTime = "", lat = 40.0, lon = -105.0,
    )

    private fun forward(
        apogee: Double = 5000.0,
        drogueDeploy: Double? = null,
        drogueRate: Double = 60.0,
        mainRate: Double = 15.0,
        mainDeploy: Double = 700.0,
        k: Double = 5e-4,
        wind: WindProfile = shearedWind,
    ) = predictLanding(
        launchLat = 40.0, launchLon = -105.0,
        apogeeAglFt = apogee, drogueDeployAglFt = drogueDeploy,
        drogueRateFps = drogueRate, mainRateFps = mainRate, mainDeployAglFt = mainDeploy,
        dragK = k, windProfile = wind,
    )

    // ── Free fall against the closed form ────────────────────────────────

    @Test
    fun freeFall_withNoDrag_isTheVacuumFall() {
        for (s in listOf(0.0, 1.0, 100.0, 2500.0)) {
            assertEquals(sqrt(2 * s / g), DriftCast.freeFallTimeS(s, 0.0), 1e-12)
        }
        // A negative distance is no fall.
        assertEquals(0.0, DriftCast.freeFallTimeS(-5.0, 0.0))
    }

    @Test
    fun freeFall_withDrag_matchesTheClosedForm() {
        for (k in listOf(1e-4, 5e-4, 2e-3)) {
            for (s in listOf(1.0, 50.0, 500.0, 3000.0)) {
                val t = DriftCast.freeFallTimeS(s, k)
                val closed = acosh(exp(k * s)) / sqrt(g * k)
                assertEquals(closed, t, 1e-9 * closed, "k=$k s=$s")
                // And it inverts s(t) = ln(cosh(t·√(g·k)))/k.
                assertEquals(s, ln(cosh(t * sqrt(g * k))) / k, 1e-6 * s, "k=$k s=$s")
            }
        }
    }

    @Test
    fun freeFall_staysFiniteAndTendsToTheLimits() {
        // k·s far past exp's range: finite, and at terminal velocity √(g/k).
        val k = 0.01
        val s = 200_000.0
        val t = DriftCast.freeFallTimeS(s, k)
        assertTrue(t.isFinite())
        assertEquals((k * s + ln(2.0)) / sqrt(g * k), t, 1e-9 * t)
        // A vanishing k is the vacuum fall.
        assertEquals(sqrt(2 * 800.0 / g), DriftCast.freeFallTimeS(800.0, 1e-12), 1e-6)
        // Drag only ever slows the fall.
        assertTrue(DriftCast.freeFallTimeS(800.0, 5e-4) > sqrt(2 * 800.0 / g))
    }

    // ── The forward track ────────────────────────────────────────────────

    /** The forward cast exactly as it was before Drift Prediction (main split only). */
    private fun oldForwardTrack(
        apogee: Double, drogueRate: Double, mainRate: Double, mainDeploy: Double, wind: WindProfile,
    ): List<TrackPoint> {
        val steps = mutableListOf<Pair<Double, Double>>()
        var a = 0.0
        while (a < apogee) {
            val next = min(a + 1000.0, apogee)
            if (a < mainDeploy && mainDeploy < next) {
                steps += a to mainDeploy
                steps += mainDeploy to next
            } else {
                steps += a to next
            }
            a = next
        }
        var lat = 40.0
        var lon = -105.0
        var time = 0.0
        val track = mutableListOf(TrackPoint(lat, lon, apogee, 0.0))
        for ((lo, hi) in steps.reversed()) {
            val mid = (lo + hi) / 2.0
            val dt = (hi - lo) / (if (mid > mainDeploy) drogueRate else mainRate)
            val (kts, from) = wind.interpolate(mid)
            val (nlat, nlon) = DriftCast.forwardProject(lat, lon, (from + 180.0).mod(360.0), DriftCast.ktsToMps(kts) * dt)
            lat = nlat
            lon = nlon
            time += dt
            track += TrackPoint(lat, lon, lo, time)
        }
        return track
    }

    @Test
    fun drogueAtApogee_givesExactlyTheOldForwardTrack() {
        for (apogee in listOf(650.0, 3000.0, 5432.0, 12000.0)) {
            val old = oldForwardTrack(apogee, 60.0, 15.0, 700.0, shearedWind)
            // Null (at apogee), apogee itself, and anything above it (clamped).
            for (drogue in listOf(null, apogee, apogee + 5000.0)) {
                assertEquals(old, forward(apogee = apogee, drogueDeploy = drogue).track, "apogee=$apogee drogue=$drogue")
            }
            // The Reverse Drift Cast's planner sees the same forward track.
            val plan = computeGuidancePoint(
                launchLat = 40.0, launchLon = -105.0, landingLat = 40.0, landingLon = -105.0,
                apogeeAglFt = apogee, drogueRateFps = 60.0, mainRateFps = 15.0, mainDeployAglFt = 700.0,
                windProfile = shearedWind, drogueDeployAglFt = apogee, dragK = 5e-4,
            )
            val before = computeGuidancePoint(
                launchLat = 40.0, launchLon = -105.0, landingLat = 40.0, landingLon = -105.0,
                apogeeAglFt = apogee, drogueRateFps = 60.0, mainRateFps = 15.0, mainDeployAglFt = 700.0,
                windProfile = shearedWind,
            )
            assertEquals(before, plan)
        }
    }

    @Test
    fun theTrackStartsAtApogeeOverThePadAndEndsOnTheGround() {
        val p = forward(drogueDeploy = 2000.0)
        assertEquals(TrackPoint(40.0, -105.0, 5000.0, 0.0), p.track.first())
        assertEquals(0.0, p.track.last().altAglFt)
        assertEquals(p.track.last().timeS, p.descentTimeS)
        assertEquals(p.track.last().lat, p.landingLat)
        assertEquals(p.track.last().lon, p.landingLon)
        // Altitudes step down through the drogue and main deploys.
        val alts = p.track.map { it.altAglFt }
        assertTrue(2000.0 in alts && 700.0 in alts)
        assertEquals(alts.sortedDescending(), alts)
    }

    @Test
    fun uniformWind_driftIsWindSpeedTimesDescentTime() {
        val wind = uniformWind(kts = 12.0, fromDeg = 270.0)
        for (drogue in listOf(null, 2500.0, 0.0)) {
            val p = forward(drogueDeploy = drogue, wind = wind)
            val expected = DriftCast.ktsToMps(12.0) * p.descentTimeS
            assertEquals(expected, p.distanceM, 1e-4 * expected, "drogue=$drogue")
            // Downwind of a west wind is east.
            assertEquals(90.0, p.bearingDeg, 0.5)
            assertEquals("90° E", DriftCast.bearingLabel(p.bearingDeg))
        }
    }

    @Test
    fun aLateDrogue_landsNearerThePad() {
        val wind = uniformWind(kts = 12.0, fromDeg = 270.0)
        val atApogee = forward(drogueDeploy = null, wind = wind)
        val late = forward(drogueDeploy = 1500.0, wind = wind)
        val later = forward(drogueDeploy = 800.0, wind = wind)
        // Falling freely is faster than under the drogue: less time up, less drift.
        assertTrue(late.descentTimeS < atApogee.descentTimeS)
        assertTrue(later.descentTimeS < late.descentTimeS)
        assertTrue(late.distanceM < atApogee.distanceM)
        assertTrue(later.distanceM < late.distanceM)
    }

    @Test
    fun aDrogueBelowTheMainDeploy_hasNoDroguePhase() {
        val apogee = 5000.0
        val main = 700.0
        val p = forward(apogee = apogee, drogueDeploy = 300.0, mainDeploy = main, mainRate = 15.0, k = 5e-4)
        // Free fall from apogee down to the main, then the main: no drogue time.
        val expected = DriftCast.freeFallTimeS(DriftCast.ftToM(apogee - main), 5e-4) + main / 15.0
        assertEquals(expected, p.descentTimeS, 1e-9)
        // So the drogue rate does not matter.
        val otherRate = forward(apogee = apogee, drogueDeploy = 300.0, mainDeploy = main, drogueRate = 5.0)
        assertEquals(p.track, otherRate.track)
    }

    @Test
    fun theFreeFallLayers_sumToTheWholeFall() {
        // Layer by layer, the free-fall times add up to one fall from apogee to the drogue.
        val apogee = 7300.0
        val drogue = 1800.0
        val p = forward(apogee = apogee, drogueDeploy = drogue, k = 8e-4, wind = uniformWind(0.0, 0.0))
        val atDrogue = p.track.first { it.altAglFt == drogue }
        assertEquals(DriftCast.freeFallTimeS(DriftCast.ftToM(apogee - drogue), 8e-4), atDrogue.timeS, 1e-9)
    }

    @Test
    fun theDrogueDeploy_isClampedToTheGroundAndApogee() {
        assertEquals(forward(drogueDeploy = null).track, forward(drogueDeploy = 99_999.0).track)
        assertEquals(forward(drogueDeploy = 0.0).track, forward(drogueDeploy = -400.0).track)
    }

    @Test
    fun theReverseCast_usesTheSameLayerTimes() {
        // With the rocket's drogue deploy and drag k, the forward check of the
        // reverse cast lands back on the target.
        val plan = computeGuidancePoint(
            launchLat = 40.0, launchLon = -105.0, landingLat = 40.01, landingLon = -104.99,
            apogeeAglFt = 6000.0, drogueRateFps = 60.0, mainRateFps = 15.0, mainDeployAglFt = 700.0,
            windProfile = uniformWind(15.0, 300.0), drogueDeployAglFt = 1500.0, dragK = 5e-4,
        )
        assertTrue(plan.landingErrorM < 5.0, "error ${plan.landingErrorM} m")
        val forwardOnly = forward(apogee = 6000.0, drogueDeploy = 1500.0, wind = uniformWind(15.0, 300.0))
        assertEquals(forwardOnly.descentTimeS, plan.totalDescentTimeS, 1e-9)
    }

    // ── predictLanding with the fetch ────────────────────────────────────

    private fun fetchVia(result: WindFetchResult): (Double, Double, Long) -> WindFetchResult = { _, _, _ -> result }

    private fun forecast(fetch: (Double, Double, Long) -> WindFetchResult) = predictLanding(
        launchLat = 40.0, launchLon = -105.0, apogeeAglFt = 5000.0, drogueDeployAglFt = 2000.0,
        drogueRateFps = 60.0, mainRateFps = 15.0, mainDeployAglFt = 700.0, dragK = 5e-4,
        launchTimeUtcMs = 1_795_000_000_000L, fetchWinds = fetch,
    )

    @Test
    fun predictLanding_fetchesTheLaunchHourAtThePad() {
        var asked: Triple<Double, Double, Long>? = null
        val out = forecast { lat, lon, t ->
            asked = Triple(lat, lon, t)
            WindFetchResult.Fetched(shearedWind)
        }
        assertEquals(Triple(40.0, -105.0, 1_795_000_000_000L), asked)
        val p = assertIs<LandingForecast.Predicted>(out).prediction
        assertEquals(forward(drogueDeploy = 2000.0), p)
    }

    @Test
    fun predictLanding_saysWhyThereIsNoForecast() {
        val reason = "Parameter 'start_date' is out of allowed range from 2026-08-29 to 2026-12-13"
        assertEquals(
            LandingForecast.Failed("Wind forecast: $reason"),
            forecast(fetchVia(WindFetchResult.Failed(WindFetchResult.api(reason)))),
        )
        assertEquals(
            LandingForecast.Failed(WindFetchResult.NO_WINDS),
            forecast(fetchVia(WindFetchResult.Fetched(shearedWind.copy(layers = emptyList())))),
        )
    }

    @Test
    fun openMeteoErrors_areReadForTheirReason() {
        assertEquals(
            "Cannot initialize WeatherVariable from invalid String value x",
            parseOpenMeteoError("""{"error":true,"reason":"Cannot initialize WeatherVariable from invalid String value x"}"""),
        )
        assertEquals("unknown error", parseOpenMeteoError("""{"error":true}"""))
        assertNull(parseOpenMeteoError("""{"latitude":40.0,"hourly":{"time":[]}}"""))
        assertNull(parseOpenMeteoError("""{"error":false,"reason":"no"}"""))
        assertNull(parseOpenMeteoError("not json"))
    }

    // ── The rocket's fields ──────────────────────────────────────────────

    @Test
    fun anOldRocketFile_decodesWithTheDefaults() {
        val old = """{"id":"AAAAAAAA-BBBB-CCCC-DDDD-EEEEEEEEEEEE","name":"Atlas","notes":"",
            "createdAt":0,"updatedAt":0,"drogueRateFps":55,"mainRateFps":14,
            "mainDeployAltAglFt":600,"ballisticDragK":0.0004}"""
        val r = RocketCodec.decode(old, 0)!!
        assertEquals(3000.0, r.apogeeAglFt)
        assertNull(r.drogueDeployAltAglFt, "absent = at apogee")
        assertEquals(55.0, r.drogueRateFps)

        // A bad value reads as its default too.
        val bad = old.replace("\"ballisticDragK\":0.0004", "\"ballisticDragK\":0.0004,\"apogeeAglFt\":\"high\"")
        assertEquals(3000.0, RocketCodec.decode(bad, 0)!!.apogeeAglFt)
    }

    @Test
    fun theNewFields_roundTrip_andAtApogeeIsLeftOut() {
        val r = Rocket(
            id = UUID.randomUUID(), name = "Goblin", createdAtMs = 1_700_000_000_000,
            updatedAtMs = 1_700_000_000_000, apogeeAglFt = 4200.0, drogueDeployAltAglFt = 1500.0,
        )
        assertEquals(r, RocketCodec.decode(RocketCodec.encode(r), 0))
        val atApogee = r.copy(drogueDeployAltAglFt = null)
        val text = RocketCodec.encode(atApogee)
        assertFalse(text.contains("drogueDeployAltAglFt"), "nil keys are omitted, as iOS Codable does")
        assertTrue(text.contains("\"apogeeAglFt\":4200"))
        assertEquals(atApogee, RocketCodec.decode(text, 0))
    }

    @Test
    fun turningDrogueAtApogeeOff_startsAtHalfTheApogeeTo100Ft() {
        assertEquals(1500.0, Rocket.drogueDeployStartFt(3000.0))
        assertEquals(1500.0, Rocket.drogueDeployStartFt(2950.0))
        assertEquals(600.0, Rocket.drogueDeployStartFt(1234.0))
        assertEquals(0.0, Rocket.drogueDeployStartFt(80.0))
    }

    @Test
    fun aDuplicatedRocket_keepsTheDriftPredictionFields() {
        val dir = java.io.File(System.getProperty("java.io.tmpdir"), "drift-${UUID.randomUUID()}")
        try {
            val store = RocketProfileStore(dir, MemProfileStorage()) { 1_000 }
            val r = store.addRocket("Atlas")
            store.updateRocket(r.id) { it.copy(apogeeAglFt = 5200.0, drogueDeployAltAglFt = 2600.0) }
            val copy = store.duplicateRocket(r.id)!!
            assertEquals(5200.0, copy.apogeeAglFt)
            assertEquals(2600.0, copy.drogueDeployAltAglFt)
        } finally {
            dir.deleteRecursively()
        }
    }

    // ── Bearings ─────────────────────────────────────────────────────────

    @Test
    fun theBearingCompassLabels() {
        val cases = listOf(
            0.0 to "N", 11.24 to "N", 11.25 to "NNE", 22.5 to "NNE", 45.0 to "NE", 62.0 to "ENE",
            90.0 to "E", 135.0 to "SE", 180.0 to "S", 202.5 to "SSW", 270.0 to "W",
            315.0 to "NW", 337.5 to "NNW", 348.74 to "NNW", 348.75 to "N", 359.9 to "N",
            360.0 to "N", -10.0 to "N", 450.0 to "E",
        )
        for ((deg, label) in cases) assertEquals(label, DriftCast.compassLabel(deg), "$deg°")
        assertEquals("62° ENE", DriftCast.bearingLabel(62.3))
        assertEquals("0° N", DriftCast.bearingLabel(359.6))
        assertEquals("180° S", DriftCast.bearingLabel(-180.0))
        // The 16 points in order, every 22.5°.
        assertEquals(
            listOf("N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"),
            (0 until 16).map { DriftCast.compassLabel(it * 22.5) },
        )
        assertTrue(abs(DriftCast.bearingDeg(40.0, -105.0, 40.0, -104.9) - 90.0) < 0.1)
    }
}
