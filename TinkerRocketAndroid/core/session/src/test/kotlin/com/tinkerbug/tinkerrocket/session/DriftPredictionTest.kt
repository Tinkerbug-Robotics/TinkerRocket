package com.tinkerbug.tinkerrocket.session

import java.util.UUID
import kotlin.math.abs
import kotlin.math.min
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertIs
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * Drift Prediction (docs/plans/rockets-and-devices.md, "Drift Prediction"):
 * the original forward cast (drogues open at apogee), the rocket's apogee
 * field, the Open-Meteo error reason and the compass labels.  Twin of the
 * iOS DriftPredictionTests.
 */
class DriftPredictionTest {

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
        drogueRate: Double = 60.0,
        mainRate: Double = 15.0,
        mainDeploy: Double = 700.0,
        wind: WindProfile = shearedWind,
    ) = predictLanding(
        launchLat = 40.0, launchLon = -105.0,
        apogeeAglFt = apogee,
        drogueRateFps = drogueRate, mainRateFps = mainRate, mainDeployAglFt = mainDeploy,
        windProfile = wind,
    )

    // ── The forward track ────────────────────────────────────────────────

    /** The original forward cast, written out: drogue rate above the main deploy, main rate below. */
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
    fun theForwardTrack_equalsTheOldOne() {
        for (apogee in listOf(650.0, 3000.0, 5432.0, 12000.0)) {
            for (main in listOf(500.0, 700.0, 1000.0)) {
                assertEquals(
                    oldForwardTrack(apogee, 60.0, 15.0, main, shearedWind),
                    forward(apogee = apogee, mainDeploy = main).track,
                    "apogee=$apogee main=$main",
                )
            }
        }
    }

    @Test
    fun theTrackStartsAtApogeeOverThePadAndEndsOnTheGround() {
        val p = forward()
        assertEquals(TrackPoint(40.0, -105.0, 5000.0, 0.0), p.track.first())
        assertEquals(0.0, p.track.last().altAglFt)
        assertEquals(p.track.last().timeS, p.descentTimeS)
        assertEquals(p.track.last().lat, p.landingLat)
        assertEquals(p.track.last().lon, p.landingLon)
        // Drogue from apogee to the main, then the main.
        assertEquals((5000.0 - 700.0) / 60.0 + 700.0 / 15.0, p.descentTimeS, 1e-9)
        val alts = p.track.map { it.altAglFt }
        assertTrue(700.0 in alts)
        assertEquals(alts.sortedDescending(), alts)
    }

    @Test
    fun uniformWind_driftIsWindSpeedTimesDescentTime() {
        val wind = uniformWind(kts = 12.0, fromDeg = 270.0)
        for (apogee in listOf(1500.0, 5000.0, 9000.0)) {
            val p = forward(apogee = apogee, wind = wind)
            val expected = DriftCast.ktsToMps(12.0) * p.descentTimeS
            assertEquals(expected, p.distanceM, 1e-4 * expected, "apogee=$apogee")
            // Downwind of a west wind is east.
            assertEquals(90.0, p.bearingDeg, 0.5)
            assertEquals("90° E", DriftCast.bearingLabel(p.bearingDeg))
        }
    }

    // ── predictLanding with the fetch ────────────────────────────────────

    private fun fetchVia(result: WindFetchResult): (Double, Double, Long) -> WindFetchResult = { _, _, _ -> result }

    private fun forecast(fetch: (Double, Double, Long) -> WindFetchResult) = predictLanding(
        launchLat = 40.0, launchLon = -105.0, apogeeAglFt = 5000.0,
        drogueRateFps = 60.0, mainRateFps = 15.0, mainDeployAglFt = 700.0,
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
        assertEquals(forward(), p)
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

    // ── The rocket's apogee ──────────────────────────────────────────────

    private val oldFile = """{"id":"AAAAAAAA-BBBB-CCCC-DDDD-EEEEEEEEEEEE","name":"Atlas","notes":"",
        "createdAt":0,"updatedAt":0,"drogueRateFps":55,"mainRateFps":14,
        "mainDeployAltAglFt":600,"ballisticDragK":0.0004}"""

    @Test
    fun anOldRocketFile_decodesWithTheDefaults() {
        val r = RocketCodec.decode(oldFile, 0)!!
        assertEquals(3000.0, r.apogeeAglFt)
        assertEquals(55.0, r.drogueRateFps)

        // A bad value reads as its default too.
        val bad = oldFile.replace("\"ballisticDragK\":0.0004", "\"ballisticDragK\":0.0004,\"apogeeAglFt\":\"high\"")
        assertEquals(3000.0, RocketCodec.decode(bad, 0)!!.apogeeAglFt)
    }

    @Test
    fun aFileWithTheDroppedDrogueKey_stillDecodes() {
        // Written by the builds that had a drogue deploy altitude (2026-11-27).
        val inBetween = oldFile.replace(
            "\"ballisticDragK\":0.0004",
            "\"ballisticDragK\":0.0004,\"apogeeAglFt\":4200,\"drogueDeployAltAglFt\":1500",
        )
        val r = RocketCodec.decode(inBetween, 0)!!
        assertEquals("Atlas", r.name)
        assertEquals(4200.0, r.apogeeAglFt)
        assertEquals(RocketCodec.decode(oldFile, 0)!!.copy(apogeeAglFt = 4200.0), r)
        // And it is not written back.
        assertTrue("drogueDeployAltAglFt" !in RocketCodec.encode(r))
    }

    @Test
    fun aRocketFileWithBallisticDragK_stillDecodes() {
        // Every rocket file before 2026-11-27 carries the dropped drag k.
        assertTrue("ballisticDragK" in oldFile)
        val r = RocketCodec.decode(oldFile, 0)!!
        assertEquals(600.0, r.mainDeployAltAglFt)
        assertEquals(14.0, r.mainRateFps)
        // Ignored, and not written back.
        assertTrue("ballisticDragK" !in RocketCodec.encode(r))
        assertEquals(r, RocketCodec.decode(RocketCodec.encode(r), 0))
    }

    @Test
    fun theApogee_roundTrips() {
        val r = Rocket(
            id = UUID.randomUUID(), name = "Goblin", createdAtMs = 1_700_000_000_000,
            updatedAtMs = 1_700_000_000_000, apogeeAglFt = 4200.0,
        )
        val text = RocketCodec.encode(r)
        assertTrue(text.contains("\"apogeeAglFt\":4200"))
        assertEquals(r, RocketCodec.decode(text, 0))
    }

    @Test
    fun duplicatingARocket_copiesTheApogee() {
        val dir = java.io.File(System.getProperty("java.io.tmpdir"), "drift-${UUID.randomUUID()}")
        try {
            val store = RocketProfileStore(dir, MemProfileStorage()) { 1_000 }
            val r = store.addRocket("Atlas")
            store.updateRocket(r.id) { it.copy(apogeeAglFt = 5200.0) }
            val copy = store.duplicateRocket(r.id)!!
            assertEquals(5200.0, copy.apogeeAglFt)
        } finally {
            dir.deleteRecursively()
        }
    }

    // ── No drogue ────────────────────────────────────────────────────────

    /**
     * A rocket with one chute, out at apogee: the main's rate all the way
     * down. The drogue's rate and the main deploy altitude are kept, unused.
     */
    @Test
    fun aRocketWithNoDrogue_comesDownAtItsOneRate() {
        val withDrogue = Rocket.makeDefault("Atlas", 0).copy(drogueRateFps = 60.0, mainRateFps = 15.0)
        assertEquals(60.0, withDrogue.rateAboveMainFps)
        val r = withDrogue.copy(hasDrogue = false)
        assertEquals(15.0, r.rateAboveMainFps)
        assertEquals(60.0, r.drogueRateFps)

        val wind = uniformWind(kts = 12.0, fromDeg = 270.0)
        val p = forward(drogueRate = r.rateAboveMainFps, mainRate = r.mainRateFps, mainDeploy = r.mainDeployAltAglFt, wind = wind)
        assertEquals(5000.0 / 15.0, p.descentTimeS, 1e-9)
        assertTrue(p.distanceM > forward(wind = wind).distanceM, "longer under the main, so farther")
    }

    @Test
    fun theDrogueSwitch_roundTrips_andAnOldFileHasADrogue() {
        val old = RocketCodec.decode(oldFile, 0)!!
        assertTrue(old.hasDrogue)

        val r = old.copy(hasDrogue = false)
        val text = RocketCodec.encode(r)
        // iOS reads the same key.
        assertTrue(text.contains("\"hasDrogue\":false"), text)
        assertEquals(r, RocketCodec.decode(text, 0))
        assertEquals(55.0, RocketCodec.decode(text, 0)!!.drogueRateFps, "the hidden number is kept")
    }

    /**
     * The callouts and the live prediction read the rocket's settings, so the
     * switch is copied there; a copy of the rocket has it too.
     */
    @Test
    fun theDrogueSwitch_reachesTheRocketsSettings_andItsCopy() {
        val dir = java.io.File(System.getProperty("java.io.tmpdir"), "drift-${UUID.randomUUID()}")
        try {
            val store = RocketProfileStore(dir, MemProfileStorage()) { 1_000 }
            val r = store.addRocket("Atlas")
            assertEquals(true, store.settingsOf(r.id)?.hasDrogue)
            store.updateRocket(r.id) { it.copy(hasDrogue = false) }
            assertEquals(false, store.settingsOf(r.id)?.hasDrogue)
            val copy = store.duplicateRocket(r.id)!!
            assertEquals(false, copy.hasDrogue)
            assertEquals(false, store.settingsOf(copy.id)?.hasDrogue)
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
