package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.test.StandardTestDispatcher
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import java.io.File
import java.time.ZoneOffset
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * Saved landings (iOS LandingLogTests twin): each flight's last position and
 * prediction go to disk as the flight goes, so an app that is closed or killed
 * before the flyer reaches the rocket can still show where it came down.  The
 * file is read back through a NEW log, which is what a relaunched app does.
 */
@OptIn(ExperimentalCoroutinesApi::class)
class LandingLogTest {

    private val key = RocketKey(5, 7)
    private var nowMs = 1_800_000_000_000L

    private fun tempFile(): File =
        File.createTempFile("landings", "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }
            .resolve("saved_landings.json")

    private fun TestScope.log(file: File?): LandingLog =
        LandingLog(file, backgroundScope, clock = { nowMs }, ioDispatcher = StandardTestDispatcher(testScheduler))

    private fun frame(json: String): TelemetryData = TelemetryData.decode(json)!!

    private fun pad() = frame("""{"st":"READY","lat":39.0,"lon":-76.1,"nsat":8}""")

    /** Launched, motor burning (fs: launch). */
    private fun boost(alt: Double) =
        frame("""{"st":"INFLIGHT","fs":1,"lat":39.0,"lon":-76.1,"nsat":8,"palt":$alt,"arate":120.0}""")

    /** Under the parachutes (fs: launch | burnout | past apogee). */
    private fun descent(lat: Double, alt: Double) =
        frame("""{"st":"INFLIGHT","fs":1537,"lat":$lat,"lon":-76.1,"nsat":8,"palt":$alt,"arate":-20.0}""")

    /** On the ground (fs: + landed). */
    private fun landed(lat: Double) =
        frame("""{"st":"LANDED","fs":1545,"lat":$lat,"lon":-76.1,"nsat":8,"palt":1.0}""")

    private fun prediction(lat: Double, radius: Double, fromFt: Double) = LandingPrediction(
        landingLat = lat, landingLon = -76.09, descentTrack = emptyList(),
        snapshotLat = 39.0, snapshotLon = -76.1, snapshotAltAglFt = fromFt,
        snapshotSource = LandingSnapshotSource.GNSS,
        computedAtMs = nowMs, sampleAtMs = nowMs, uncertaintyMeters = radius,
    )

    /** Pad, launch, descent to [lastLat], then silence. */
    private fun fly(log: LandingLog, k: RocketKey = key, lastLat: Double = 39.004) {
        log.noteFrame(pad(), k)
        nowMs += 1_000
        log.noteFrame(boost(50.0), k)
        nowMs += 20_000
        log.noteFrame(descent(39.002, 500.0), k)
        nowMs += 20_000
        log.noteFrame(descent(lastLat, 120.0), k)
    }

    /** THE feature: the link drops under the parachutes, the app is killed, a relaunch still has it. */
    @Test
    fun aFlight_survivesTheAppBeingKilled() = runTest {
        val file = tempFile()
        try {
            val log = log(file)
            fly(log)
            log.notePrediction(prediction(39.006, 40.0, 394.0), descent(39.004, 120.0), key)
            log.flush()
            runCurrent()

            val relaunched = log(file)
            val saved = assertNotNull(relaunched.landings.value.singleOrNull())
            assertEquals(7, saved.rocketId)
            assertEquals(5, saved.networkId)
            val last = assertNotNull(saved.lastPosition)
            assertEquals(39.004, last.latitude, 1e-9, "the last position heard")
            assertEquals(120.0, assertNotNull(last.altitudeM), 1e-6, "with its altitude")
            assertEquals(nowMs, last.heardAtMs, "and when")
            assertNull(saved.landedAtMs, "the link dropped before LANDED")
            val p = assertNotNull(saved.prediction)
            assertEquals(39.006, p.latitude, 1e-9)
            assertEquals(40.0, p.radiusM, 1e-9, "the circle")
            assertEquals(39.006, assertNotNull(saved.walkTarget()).first, 1e-9, "in the air: walk to the prediction")
        } finally {
            file.parentFile.deleteRecursively()
        }
    }

    /** At most one write a second, but the frame before the link drops still reaches the disk. */
    @Test
    fun theLastFrame_isWrittenWithNoFrameAfterIt() = runTest {
        val file = tempFile()
        try {
            val log = log(file)
            log.noteFrame(boost(50.0), key) // opens the record: written at once
            runCurrent()
            for (i in 1..5) {
                nowMs += 50
                log.noteFrame(descent(39.0 + i * 0.001, 300.0), key)
            }
            runCurrent()
            assertEquals(39.0, log(file).landings.value.first().lastPosition?.latitude,
                "inside the write interval the file still has the opening frame")
            advanceTimeBy(LandingLog.WRITE_EVERY_MS + 1)
            runCurrent()
            assertEquals(39.005, assertNotNull(log(file).landings.value.first().lastPosition).latitude, 1e-9,
                "the timer wrote the last frame")
        } finally {
            file.parentFile.deleteRecursively()
        }
    }

    /** LANDED: the position settles for a minute, then freezes (carrying the rocket back). */
    @Test
    fun landedPosition_freezesAfterItSettles() = runTest {
        val log = log(null)
        fly(log)
        nowMs += 5_000
        log.noteFrame(landed(39.0050), key)
        nowMs += 30_000
        log.noteFrame(landed(39.0051), key)
        nowMs += 60_000
        log.noteFrame(landed(39.0100), key)
        log.flush()
        val saved = log.landings.value.single()
        assertNotNull(saved.landedAtMs)
        assertEquals(39.0051, assertNotNull(saved.lastPosition).latitude, 1e-9)
        assertEquals(39.0051, assertNotNull(saved.walkTarget()).first, 1e-9, "landed: walk to where it was heard")
    }

    /** A pad frame ends a flight; only the last three are kept, newest first. */
    @Test
    fun eachFlight_isItsOwnRecord_andOnlyThreeAreKept() = runTest {
        val log = log(null)
        for (lat in listOf(39.010, 39.011, 39.012, 39.013)) {
            fly(log, lastLat = lat)
            nowMs += 600_000
        }
        log.flush()
        assertEquals(listOf(39.013, 39.012, 39.011), log.landings.value.map { it.lastPosition?.latitude })
    }

    @Test
    fun flyingAgainAfterALanding_isANewFlight() = runTest {
        val log = log(null)
        fly(log)
        log.noteFrame(landed(39.005), key)
        nowMs += 600_000
        log.noteFrame(boost(80.0), key)
        log.flush()
        assertEquals(2, log.landings.value.size)
    }

    /** After a restart, the same flight continues its record. */
    @Test
    fun aRestartMidFlight_continuesTheSameRecord() = runTest {
        val file = tempFile()
        try {
            val first = log(file)
            fly(first)
            first.flush()
            runCurrent()

            nowMs += 120_000
            val relaunched = log(file)
            relaunched.noteFrame(landed(39.0049), key)
            relaunched.flush()
            val saved = relaunched.landings.value.single()
            assertNotNull(saved.landedAtMs)
            assertEquals(39.0049, assertNotNull(saved.lastPosition).latitude, 1e-9)
        } finally {
            file.parentFile.deleteRecursively()
        }
    }

    /** The predictor runs behind the frames: the pad pin can arrive after launch; its own frame says pad. */
    @Test
    fun predictionsBeforeBurnout_areNotSaved() = runTest {
        val log = log(null)
        log.noteFrame(pad(), key)
        log.notePrediction(prediction(39.0, 3.0, 0.0), pad(), key)
        log.noteFrame(boost(50.0), key)
        log.notePrediction(prediction(39.0, 3.0, 0.0), pad(), key)
        log.notePrediction(prediction(39.0, 3.0, 0.0), boost(50.0), key)
        log.flush()
        assertNull(log.landings.value.first().prediction)

        log.noteFrame(descent(39.002, 500.0), key)
        log.notePrediction(prediction(39.006, 60.0, 1640.0), descent(39.002, 500.0), key)
        log.flush()
        assertEquals(60.0, log.landings.value.first().prediction?.radiusM)
    }

    @Test
    fun networkZeroFrames_joinTheSameFlight() = runTest {
        val log = log(null)
        log.noteFrame(boost(50.0), RocketKey(0, 7))
        nowMs += 1_000
        log.noteFrame(descent(39.001, 400.0), key)
        log.flush()
        assertEquals(5, log.landings.value.single().networkId)
    }

    @Test
    fun simulatedFlights_areNotSaved() = runTest {
        val log = log(null)
        log.noteFrame(frame("""{"st":"INFLIGHT","fs":257,"lat":39.0,"lon":-76.1,"nsat":8,"palt":80}"""), key)
        log.flush()
        assertTrue(log.landings.value.isEmpty())
    }

    /**
     * T08-S11: the highest altitude and speed heard stay with the landing. The
     * rocket sends nothing for them once it is off, and starts from zero when
     * it gets ready for the next flight.
     */
    @Test
    fun theHighestAltitudeAndSpeedHeard_areKept() = runTest {
        val file = tempFile()
        val log = log(file)
        fun peaks(st: String, fs: Int, rest: String) {
            nowMs += 500
            log.noteFrame(frame("{\"st\":\"$st\",\"fs\":$fs$rest}"), key)
        }
        log.noteFrame(pad(), key)
        repeat(2) { peaks("INFLIGHT", 1, "") }
        log.flush()
        assertNull(log.landings.value.first().maxAltitudeM, "not heard is not 0")
        for ((alt, speed) in listOf(200.0 to 90.0, 1126.0 to 451.1, 900.0 to 300.0)) {
            peaks("INFLIGHT", 1, ",\"malt\":$alt,\"mspd\":$speed")
        }
        peaks("LANDED", 1545, ",\"malt\":0,\"mspd\":0")
        peaks("LANDED", 1545, "")
        log.flush()
        runCurrent()
        val saved = log(file).landings.value.first()
        assertEquals(1126.0, saved.maxAltitudeM!!, 0.01)
        assertEquals(451.1, saved.maxSpeedMps!!, 0.01)
        assertEquals(
            "Apogee 3694 ft · Max Speed 1480 ft/s (Mach 1.3), heard live",
            SavedLandingText.peakLine(saved, UnitSystem.IMPERIAL),
        )
        // An entry an older app saved has neither, nor a flight ID (#2210), and still loads.
        val older = file.readText().replace(Regex("\"(maxAltitudeM|maxSpeedMps|flightId)\":[0-9.a-z]+,"), "")
        for (gone in listOf("maxAltitudeM", "maxSpeedMps", "flightId")) assertTrue(gone !in older, gone)
        file.writeText(older)
        val old = log(file).landings.value.first()
        assertEquals(saved.id, old.id)
        assertNull(old.maxAltitudeM)
        assertNull(old.flightId)
        assertNull(SavedLandingText.peakLine(old, UnitSystem.IMPERIAL))
    }

    /**
     * #2210: the flight ID a base station relays stays with the landing. It
     * comes on one frame in a few, and a frame without it changes nothing.
     */
    @Test
    fun theFlightIdHeard_isKept() {
        runTest {
            val file = tempFile()
            val log = log(file)
            fun heard(st: String, fs: Int, rest: String) {
                nowMs += 500
                log.noteFrame(frame("{\"st\":\"$st\",\"fs\":$fs$rest}"), key)
            }
            heard("READY", 0, ",\"fid\":528")
            // Two: the record is in the list once a frame has changed it.
            repeat(2) { heard("INFLIGHT", 1, "") }
            log.flush()
            assertNull(log.landings.value.single().flightId, "the one heard on the pad was another record's")
            heard("INFLIGHT", 1, ",\"fid\":529")
            heard("INFLIGHT", 1, ",\"fid\":0")
            heard("INFLIGHT", 1, ",\"fid\":70000")
            heard("LANDED", 1545, "")
            log.flush()
            runCurrent()
            assertEquals(529, log(file).landings.value.first().flightId)
            assertTrue("\"flightId\":529" in file.readText())
        }
    }

    /** The list's words, in feet. */
    @Test
    fun rowsRead_inFeet() = runTest {
        val log = log(null)
        fly(log)
        log.notePrediction(prediction(39.006, 30.48, 394.0), descent(39.004, 120.0), key)
        log.flush()
        val l = log.landings.value.single()
        assertEquals(
            "Last heard 12 min ago, 394 ft up",
            SavedLandingText.heardLine(l, nowMs + 720_000, null, null, UnitSystem.IMPERIAL),
        )
        val p = l.prediction!!
        assertEquals(
            "Predicted landing ±100 ft, predicted from 394 ft up",
            SavedLandingText.predictionLine(p, UnitSystem.IMPERIAL),
        )
        // A rough one claims no radius, and says so.
        assertEquals(
            "Rough predicted landing, predicted from 394 ft up",
            SavedLandingText.predictionLine(p.copy(radiusM = 0.0), UnitSystem.IMPERIAL),
        )
        assertTrue(SavedLandingText.launchLine(l, ZoneOffset.UTC).startsWith("Launched "))
        assertEquals("3 h 5 min", SavedLandingText.age((3 * 3600 + 5 * 60) * 1000L))
    }

    /**
     * Wired the way AppContainer wires it: every frame of the real fleet, and
     * the predictor's casts with their frames, keyed by the rocket the frame names.
     */
    @Test
    fun thePredictorsDescentCast_landsInTheLog() = runTest {
        val dir = File.createTempFile("landing-log", "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }
        try {
            val log = log(null)
            val store = RocketProfileStore(dir, object : ActiveProfileStorage {
                var id: String? = null
                override fun loadActiveId() = id
                override fun saveActiveId(id: String?) { this.id = id }
            }) { 1_000 }
            val rocket = store.addRocket("Log")
            store.moveBoard("a1b2c3d4", rocket.id)
            val predictor = LandingPredictor(backgroundScope, KnownDeviceStore(InMemoryKnownStorage()), windFetcher = { _, _ -> null }, clock = { nowMs })
            val fw = FakeFirmware(backgroundScope)
            val session = DeviceSession(scope = backgroundScope, transport = fw, connectedDeviceName = "TR-R-Log", clock = { nowMs })
            session.start()
            predictor.onPrediction = { p, f, s -> s?.let { LandingLog.keyFor(it, f) }?.let { log.notePrediction(p, f, it) } }
            predictor.attach(session, store, deviceKey = "dev:log")
            runCurrent()
            fw.emitTelemetryJson(FakeFirmware.DEFAULT_IDENTITY_JSON)   // Board ID 3
            runCurrent()

            log.noteFrame(descent(39.002, 300.0), RocketKey(0, 3))
            predictor.handleTelemetry(
                frame("""{"st":"INFLIGHT","fs":1537,"lat":39.002,"lon":-76.1,"nsat":8,"palt":300.0,"arate":-20.0}"""),
            )
            log.flush()
            val saved = log.landings.value.single()
            val p = assertNotNull(saved.prediction, "the descent cast")
            assertTrue(p.fromAltitudeM > 250.0)
        } finally {
            dir.deleteRecursively()
        }
    }
}
