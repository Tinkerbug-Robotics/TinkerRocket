package com.tinkerbug.tinkerrocket.app

import com.tinkerbug.tinkerrocket.session.LandingPrediction
import com.tinkerbug.tinkerrocket.session.LandingSnapshotSource
import com.tinkerbug.tinkerrocket.session.TrackPoint
import org.junit.Assert.assertEquals
import org.junit.Test

/** What the map draws of a landing prediction, and that nothing of the last one stays. */
class PredictionShapesTest {

    private fun prediction(radiusM: Double) = LandingPrediction(
        landingLat = 39.0, landingLon = -76.1,
        descentTrack = listOf(TrackPoint(39.0, -76.2, 1000.0, 0.0), TrackPoint(39.0, -76.1, 0.0, 60.0)),
        snapshotLat = 39.0, snapshotLon = -76.2, snapshotAltAglFt = 1000.0,
        snapshotSource = LandingSnapshotSource.GNSS, computedAtMs = 0, sampleAtMs = 0, uncertaintyMeters = radiusM,
    )

    private fun drawn(p: LandingPrediction?) =
        predictionShapes(p).run { listOf(pin, track, circle).map { it.features()!!.size } }

    @Test
    fun what_a_prediction_does_not_have_is_taken_off_the_map() {
        assertEquals("pin, track, circle", listOf(1, 1, 1), drawn(prediction(radiusM = 40.0)))
        assertEquals("a rough one has no circle", listOf(1, 1, 0), drawn(prediction(radiusM = 0.0)))
        assertEquals("another rocket, not predicted yet", listOf(0, 0, 0), drawn(null))
    }
}
