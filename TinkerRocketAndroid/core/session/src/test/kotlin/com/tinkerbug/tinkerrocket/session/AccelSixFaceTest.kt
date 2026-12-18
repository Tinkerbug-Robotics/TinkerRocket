package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AccelCalStatus
import com.tinkerbug.tinkerrocket.protocol.AccelFaceState
import com.tinkerbug.tinkerrocket.protocol.BoardOrientation
import com.tinkerbug.tinkerrocket.protocol.IMUOrientationMode
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.AccelSixFace.Access
import com.tinkerbug.tinkerrocket.session.AccelSixFace.Face
import com.tinkerbug.tinkerrocket.session.AccelSixFace.LiveFace
import com.tinkerbug.tinkerrocket.session.AccelSixFace.Measurement
import com.tinkerbug.tinkerrocket.session.AccelSixFace.Pose
import com.tinkerbug.tinkerrocket.session.AccelSixFace.Verdict
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFailsWith
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertSame
import kotlin.test.assertTrue

/**
 * #1629: the six-face calibration's rules and math, against synthetic faces
 * whose answer is known.  tools/accel_cal_six_face.py is the reference.
 */
class AccelSixFaceTest {

    private val g = AccelSixFace.G0

    // The board under test: 30 / -46 / 12 mg of offset and scales a few
    // tenths of a percent off 1, as the ISM6HG256 can be.
    private val offMg = listOf(30.0, -46.0, 12.0)
    private val off = offMg.map { it / 1e3 * g }
    private val scale = listOf(1.0020, 0.9970, 1.0015)

    /**
     * What a still accelerometer reads on [face] with its axis [tiltDeg] off
     * vertical, leaning toward board axis [toward] ([towardSign]): +g along
     * the axis that points up, through the board's scale and offset, and
     * through the wire's f32 like a real 0xD1 window.
     */
    private fun reading(
        face: Face,
        tiltDeg: Double = 0.0,
        toward: Int = (face.axis + 1) % 3,
        towardSign: Int = 1,
        offset: List<Double> = off,
        scl: List<Double> = scale,
    ): List<Double> {
        val t = Math.toRadians(tiltDeg)
        val u = DoubleArray(3)
        u[face.axis] = face.sign * cos(t)
        u[toward] = towardSign * sin(t)
        return (0..2).map { (offset[it] + scl[it] * g * u[it]).toFloat().toDouble() }
    }

    private fun window(
        mean: List<Double>,
        state: AccelFaceState = AccelFaceState.DONE,
        n: Int = 2880,
        flags: Int = 0,
        offset: List<Float> = listOf(0f, 0f, 0f),
    ) = AccelCalStatus(
        flags = flags, faceState = state,
        offsetX = offset[0], offsetY = offset[1], offsetZ = offset[2],
        faceMeanX = mean[0].toFloat(), faceMeanY = mean[1].toFloat(), faceMeanZ = mean[2].toFloat(),
        faceSdX = 0.012f, faceSdY = 0.013f, faceSdZ = 0.015f, faceN = n,
    )

    private fun allSquare(offset: List<Double> = off, scl: List<Double> = scale): Map<Face, List<Double>> =
        Face.entries.associateWith { reading(it, offset = offset, scl = scl) }

    // A perfect accelerometer, for the angle checks: any scale error skews
    // the angle it reports.
    private val flat = listOf(0.0, 0.0, 0.0)
    private val unit = listOf(1.0, 1.0, 1.0)

    // ── which face ───────────────────────────────────────────────────────

    @Test
    fun everyFaceIsToldFromItsReading() {
        for (face in Face.entries) {
            // Square, and leaning 6° every way: the face stays the face.
            assertEquals(face, AccelSixFace.identify(reading(face)).face, face.label)
            for (toward in (0..2).filter { it != face.axis }) {
                for (s in listOf(1, -1)) {
                    assertEquals(
                        face,
                        AccelSixFace.identify(reading(face, 6.0, toward, s)).face,
                        "${face.label} leaning toward ${if (s > 0) "+" else "-"}$toward",
                    )
                }
            }
        }
        assertEquals(
            listOf("+X UP", "+X DOWN", "+Y UP", "+Y DOWN", "+Z UP", "+Z DOWN"),
            Face.entries.map { it.label },
        )
    }

    @Test
    fun theTiltIsTheAxisAngleOffVertical() {
        val r = AccelSixFace.identify(reading(Face.Y_DOWN, 7.0, toward = 2, offset = flat, scl = unit))
        assertEquals(Face.Y_DOWN, r.face)
        assertEquals(7.0, r.tiltDeg, 1e-4)
        // The wire fixture's window (accelcal_0xD1_40): the board flat, component side up.
        val fixture = AccelSixFace.identify(listOf(-0.0830999985, 0.1149, 9.82129955))
        assertEquals(Face.Z_UP, fixture.face)
        assertEquals(0.827, fixture.tiltDeg, 1e-3)
        // A reading of nothing has no vertical axis.
        assertEquals(90.0, AccelSixFace.identify(listOf(0.0, 0.0, 0.0)).tiltDeg)
    }

    // ── judging a window ─────────────────────────────────────────────────

    @Test
    fun aStillSquarishFaceIsKept_andSaysWhenItReplacesOne() {
        val w = window(reading(Face.X_DOWN, 4.0, offset = flat, scl = unit))
        val first = assertIs<Verdict.Accepted>(AccelSixFace.judge(w, emptySet()))
        assertEquals(Face.X_DOWN, first.face)
        assertEquals(4.0, first.tiltDeg, 1e-4)
        assertFalse(first.replaced)
        val again = assertIs<Verdict.Accepted>(AccelSixFace.judge(w, setOf(Face.Z_UP, Face.X_DOWN)))
        assertTrue(again.replaced, "measuring a face already captured replaces it")
    }

    @Test
    fun aFaceMoreThanTenDegreesOffIsMeasuredAgain() {
        assertIs<Verdict.Accepted>(
            AccelSixFace.judge(window(reading(Face.Z_UP, 9.5, offset = flat, scl = unit)), emptySet()),
        )
        val tilted = assertIs<Verdict.Tilted>(
            AccelSixFace.judge(window(reading(Face.Z_UP, 10.5, offset = flat, scl = unit)), emptySet()),
        )
        assertEquals(Face.Z_UP, tilted.face)
        assertEquals(10.5, tilted.tiltDeg, 1e-4)
    }

    @Test
    fun aFailedWindowIsNeverUsed_whateverItReads() {
        // Moved, or not one g: the flight computer sends the numbers anyway,
        // and a perfect-looking reading must not sneak through on them.
        val w = window(reading(Face.Y_UP), state = AccelFaceState.FAILED)
        assertSame(Verdict.Moved, AccelSixFace.judge(w, emptySet()))
    }

    // ── the solve: a sphere fit over all six faces ───────────────────────

    /**
     * A face's reading with its axis [tiltDeg] off vertical, leaning toward
     * [azimuthRad] around it, through the board's [scl] and [offset] and the
     * wire's f32.
     */
    private fun leaning(
        face: Face,
        tiltDeg: Double,
        azimuthRad: Double,
        offset: List<Double>,
        scl: List<Double>,
    ): List<Double> {
        val t = Math.toRadians(tiltDeg)
        val u = DoubleArray(3)
        u[face.axis] = face.sign * cos(t)
        u[(face.axis + 1) % 3] = sin(t) * cos(azimuthRad)
        u[(face.axis + 2) % 3] = sin(t) * sin(azimuthRad)
        return (0..2).map { (offset[it] + scl[it] * g * u[it]).toFloat().toDouble() }
    }

    /** The user's first hand-held run on the Beetle: faces 3.7-9.1° off square, unequal within a pair. */
    private val userTilts = mapOf(
        Face.X_UP to 9.1, Face.X_DOWN to 5.0,
        Face.Y_UP to 6.9, Face.Y_DOWN to 4.5,
        Face.Z_UP to 3.7, Face.Z_DOWN to 9.0,
    )

    @Test
    fun squareFacesGiveTheOffsetAndScaleBack() {
        val s = AccelSixFace.solve(allSquare())
        assertTrue(s.converged)
        for (i in 0..2) {
            assertEquals(offMg[i], s.offsetMg[i], 1e-3, "offset axis $i")
            assertEquals(scale[i], s.scale[i], 1e-6, "scale axis $i")
            assertEquals((scale[i] - 1) * 100, s.scalePct[i], 1e-4)
        }
        assertTrue(s.maxResidualMps2 < AccelSixFace.FIT_RESIDUAL_TOL_MPS2)
        assertTrue(s.saveAllowed)
        assertEquals(s.offset.map { it.toFloat() }, s.wireOffset)
    }

    /**
     * The fit over the user's tilts: 200 boards (~15 mg offsets, ~0.4 % scale
     * errors), each face leaning a random way.  The per-axis average — the
     * old solve, and the fit's seed — leaves g·(cos t_up − cos t_down)/2 in
     * each offset, several mg with these tilts; six faces on one sphere leave
     * nothing.
     */
    @Test
    fun theUsersTiltsDoNotBiasTheFit_theyBiasedThePerAxisAverage() {
        val rnd = java.util.Random(1629)
        var worstFit = 0.0
        var worstSquare = 0.0
        var worstAverage = 0.0
        var mostSteps = 0
        repeat(200) { trial ->
            val o = List(3) { rnd.nextGaussian() * 15e-3 * g }
            val k = List(3) { 1 + rnd.nextGaussian() * 0.004 }
            val faces = Face.entries.associateWith { f ->
                leaning(f, userTilts.getValue(f), rnd.nextDouble() * 2 * Math.PI, o, k)
            }
            val s = AccelSixFace.solve(faces)
            assertTrue(s.converged, "trial $trial")
            assertTrue(s.saveAllowed, "trial $trial")
            mostSteps = maxOf(mostSteps, s.iterations)
            worstFit = maxOf(worstFit, (0..2).maxOf { abs(s.offsetMg[it] - AccelSixFace.mg(o[it])) })
            worstAverage = maxOf(
                worstAverage,
                (0..2).maxOf {
                    val average = 0.5 * (faces.getValue(Face.of(it, 1))[it] + faces.getValue(Face.of(it, -1))[it])
                    abs(AccelSixFace.mg(average - o[it]))
                },
            )
            val square = AccelSixFace.solve(Face.entries.associateWith { f -> leaning(f, 0.0, 0.0, o, k) })
            assertTrue(square.converged, "trial $trial, square")
            worstSquare = maxOf(worstSquare, (0..2).maxOf { abs(square.offsetMg[it] - AccelSixFace.mg(o[it])) })
        }
        assertTrue(worstFit < 1.5, "the fit's worst offset error $worstFit mg")
        assertTrue(worstSquare < 0.1, "square faces' worst $worstSquare mg")
        assertTrue(worstAverage > 1.5, "the per-axis average's worst $worstAverage mg: these tilts must defeat it")
        assertTrue(mostSteps <= 6, "converges in a few steps, took $mostSteps")
    }

    @Test
    fun anOffsetPastOneMetrePerSecondSquaredIsNotSaved() {
        // A face measured the wrong way up, or moving, solves to nonsense the
        // flight computer would refuse: the screen says "redo the faces".
        val s = AccelSixFace.solve(allSquare(offset = listOf(0.2, 1.2, -0.1)))
        assertTrue(s.converged)
        assertEquals(1.2, s.offset[1], 1e-5)
        assertEquals(listOf(1), s.axesPastLimit)
        assertFalse(s.saveAllowed)
        // The limit itself still saves (|offset| <= 1.0).
        val edge = AccelSixFace.Solution(
            offset = listOf(1.0, -1.0, 0.0), scale = unit, converged = true, iterations = 3, maxResidualMps2 = 0.0,
        )
        assertTrue(edge.saveAllowed)
        assertEquals(listOf(1), edge.copy(offset = listOf(0.0, -1.0000001, 0.0)).axesPastLimit)
    }

    @Test
    fun aScaleFarOutOfRange_orFacesThatCannotBeSolved_doNotSave() {
        // A 6 % scale fits — the faces agree with each other — but is no
        // accelerometer this board carries: redo the faces.
        val far = AccelSixFace.solve(allSquare(scl = listOf(1.06, 1.0, 1.0)))
        assertTrue(far.converged)
        assertEquals(1.06, far.scale[0], 1e-6)
        assertEquals(listOf(0), far.axesScaleOutOfRange)
        assertFalse(far.saveAllowed)
        // +X DOWN read the same as +X UP: nothing to solve the X axis from.
        val faces = allSquare() + (Face.X_DOWN to allSquare().getValue(Face.X_UP))
        val bad = AccelSixFace.solve(faces)
        assertFalse(bad.converged)
        assertFalse(bad.saveAllowed)
        // 0.97..1.03 is inclusive; an unconverged fit never saves.
        val edge = AccelSixFace.Solution(
            offset = flat, scale = listOf(0.97, 1.0, 1.03), converged = true, iterations = 3, maxResidualMps2 = 0.0,
        )
        assertTrue(edge.saveAllowed)
        assertEquals(listOf(2), edge.copy(scale = listOf(0.97, 1.0, 1.0300001)).axesScaleOutOfRange)
        assertFalse(edge.copy(converged = false).saveAllowed)
    }

    @Test
    fun theSolveNeedsAllSixFaces() {
        assertFailsWith<IllegalArgumentException> {
            AccelSixFace.solve(allSquare() - Face.Y_DOWN)
        }
    }

    // ── the live face, from telemetry ────────────────────────────────────

    private fun frame(x: Float?, y: Float?, z: Float?, imo: Int?) =
        TelemetryData(lowGX = x, lowGY = y, lowGZ = z, imuOrientPacked = imo)

    /** "imo" as the out computer packs it: (mode << 5) | code, here the pad auto-detect (3). */
    private fun imo(code: Int) = (3 shl 5) or code

    private fun assertOn(face: Face, tiltDeg: Double, live: LiveFace) {
        val on = assertIs<LiveFace.On>(live)
        assertEquals(face, on.face)
        assertEquals(tiltDeg, on.tiltDeg, 1e-4)
    }

    @Test
    fun theLiveFaceTurnsTheReadingBackIntoTheBoardFrame() {
        // +Z toward the nose (code 16) and +g along the rocket's nose: the board's +Z is up.
        assertOn(Face.Z_UP, 0.0, AccelSixFace.liveFace(frame(9.8f, 0f, 0f, imo(16))))
        // Identity mounting (code 0): the rocket's +Y is the board's.
        assertOn(Face.Y_UP, 0.0, AccelSixFace.liveFace(frame(0f, 9.8f, 0f, imo(0))))
        // +Y toward the nose (code 8) and -g along the nose: the board's +Y points down.
        assertOn(Face.Y_DOWN, 0.0, AccelSixFace.liveFace(frame(-9.8f, 0f, 0f, imo(8))))
        // Mode does not matter, only the code: a manual mounting (mode 2) reads the same.
        assertOn(Face.Z_UP, 0.0, AccelSixFace.liveFace(frame(9.8f, 0f, 0f, (2 shl 5) or 16)))
        assertEquals(Face.Z_UP, AccelSixFace.liveFace(frame(9.8f, 0f, 0f, imo(16))).face)
    }

    /**
     * The rocket's own link carries no "imo": its frames are turned back with
     * the "imu_orient" message's code, as on iOS.  A frame's own "imo" wins
     * (the base station relays it with the reading).  Auto-exact (mode 3)
     * keeps its code, marked exact: it names the axis nearest "up".
     */
    @Test
    fun theMountingIsTheFramesImo_elseTheImuOrientMessagesCode() {
        assertEquals(
            AccelSixFace.LiveMounting(0, exact = false),
            AccelSixFace.liveMounting(imo(0), 16, IMUOrientationMode.AUTO_EXACT),
        )
        for (mode in listOf(IMUOrientationMode.DEFAULT_MOUNTING, IMUOrientationMode.MANUAL, IMUOrientationMode.AUTO_SNAP)) {
            assertEquals(AccelSixFace.LiveMounting(16, exact = false), AccelSixFace.liveMounting(null, 16, mode), mode.name)
        }
        assertEquals(
            AccelSixFace.LiveMounting(16, exact = true),
            AccelSixFace.liveMounting(null, 16, IMUOrientationMode.AUTO_EXACT),
        )
        // With the rotation the out computer sends: through it, the tilt true.
        val q = listOf(0.9239, 0.0, 0.3827, 0.0)
        assertEquals(
            AccelSixFace.LiveMounting(16, exact = false, rotation = BoardOrientation.quatMatrix(q)),
            AccelSixFace.liveMounting(null, 16, IMUOrientationMode.AUTO_EXACT, q),
        )
        assertEquals(
            AccelSixFace.LiveMounting(16, exact = false),
            AccelSixFace.liveMounting(null, 16, IMUOrientationMode.AUTO_SNAP, q),
            "a snapped code is the rotation already",
        )
        assertNull(AccelSixFace.liveMounting(null, 16, IMUOrientationMode.UNKNOWN))
        assertNull(AccelSixFace.liveMounting(null, null, IMUOrientationMode.AUTO_SNAP))
        // A direct link's frame: no imo, the message said +Z toward the nose.
        val direct = frame(9.8f, 0f, 0f, imo = null)
        assertOn(Face.Z_UP, 0.0, AccelSixFace.liveFace(direct, reportedCode = 16, reportedMode = IMUOrientationMode.AUTO_SNAP))
        assertSame(LiveFace.Waiting, AccelSixFace.liveFace(direct))
    }

    /**
     * Auto-exact: the flight computer applies the exact rotation and reports
     * beside it only the board axis nearest "up" (orientNearestNoseCode), so
     * the face is right but a reading turned back through that code always
     * looks square.  The face, then, without a tilt — never askew — while
     * modes 1 and 2 keep theirs; and only once the reading sits within 5° of
     * rocket +X, as it does whenever the flight computer has read the board
     * where it now lies.
     */
    @Test
    fun anExactMountingNamesTheFace_butNotItsTilt() {
        val exact = IMUOrientationMode.AUTO_EXACT
        assertEquals(
            LiveFace.OnNoTilt(Face.Z_UP),
            AccelSixFace.liveFace(frame(9.8f, 0f, 0f, imo = null), reportedCode = 16, reportedMode = exact),
        )
        // 4° off rocket +X under code 16: settled, the face alone in mode 3, the tilt in modes 1 and 2.
        val settled = Math.toRadians(4.0)
        val near = frame((g * cos(settled)).toFloat(), (g * sin(settled)).toFloat(), 0f, imo = null)
        assertEquals(LiveFace.OnNoTilt(Face.Z_UP), AccelSixFace.liveFace(near, 16, exact))
        assertOn(Face.Z_UP, 4.0, AccelSixFace.liveFace(near, 16, IMUOrientationMode.AUTO_SNAP))
        // 15° off: askew in modes 1 and 2; in mode 3 a board the flight computer has not re-read yet.
        val t = Math.toRadians(15.0)
        val leaning = frame((g * cos(t)).toFloat(), (g * sin(t)).toFloat(), 0f, imo = null)
        assertSame(LiveFace.Moving, AccelSixFace.liveFace(leaning, 16, exact))
        val askew = assertIs<LiveFace.Askew>(AccelSixFace.liveFace(leaning, 16, IMUOrientationMode.AUTO_SNAP))
        assertEquals(15.0, askew.tiltDeg, 1e-4)
        assertIs<LiveFace.Askew>(AccelSixFace.liveFace(leaning, 16, IMUOrientationMode.MANUAL))
        // |v| is the same in any frame: a board being moved still says so.
        assertSame(LiveFace.Moving, AccelSixFace.liveFace(frame(8.5f, 0f, 0f, imo = null), 16, exact))
        assertEquals(Face.Z_UP, LiveFace.OnNoTilt(Face.Z_UP).face)
    }

    /**
     * Why mode 3 waits for the reading to settle: the flight computer turns
     * the reading with the exact rotation it last read (orientMatrixFromNoseVector,
     * ported below) but names the nearest axis's code beside it, so a board set
     * on another face reads, through that code, as some other face until the
     * flight computer re-reads it (after 2 s still).  Over exact mountings
     * 16-40° off each axis and the board then set on any face: never a face it
     * is not on, where the bare turn-back names a wrong one.
     */
    @Test
    fun anExactMountingNeverNamesAFaceTheBoardIsNotOn() {
        val exact = IMUOrientationMode.AUTO_EXACT
        var wrongWithoutTheWait = 0
        for (nose in Face.entries) for (lean in listOf(16.0, 25.0, 40.0)) for (az in 0 until 360 step 30) {
            val n = leaned(nose, lean, az.toDouble())
            val r = exactRotation(n)
            val code = nearestNoseCode(n)
            // Settled: the reading is the nose the flight computer read.
            assertEquals(LiveFace.OnNoTilt(nose), AccelSixFace.liveFace(turned(r, n), code, exact), "$nose $lean $az")
            for (now in Face.entries) for (tilt in listOf(0.0, 6.0)) {
                val v = leaned(now, tilt, az + 45.0)
                val live = AccelSixFace.liveFace(turned(r, v), code, exact)
                assertTrue(live === LiveFace.Moving || live.face == now, "$nose $lean $az on $now: $live")
                val bare = AccelSixFace.identify(BoardOrientation.toBoard(code, rotate(r, v)))
                if (bare.face != now) wrongWithoutTheWait++
            }
        }
        assertTrue(wrongWithoutTheWait > 0, "the case the wait is for")
    }

    /** A unit vector [leanDeg] off [face]'s up direction, at [azDeg] around it. */
    private fun leaned(face: Face, leanDeg: Double, azDeg: Double): List<Double> {
        val u = DoubleArray(3).also { it[face.axis] = face.sign.toDouble() }
        val p1 = DoubleArray(3).also { it[(face.axis + 1) % 3] = 1.0 }
        val p2 = DoubleArray(3).also { it[(face.axis + 2) % 3] = 1.0 }
        val l = Math.toRadians(leanDeg)
        val a = Math.toRadians(azDeg)
        return (0..2).map { cos(l) * u[it] + sin(l) * (cos(a) * p1[it] + sin(a) * p2[it]) }
    }

    /** orientMatrixFromNoseVector: the shortest arc taking unit [a] to rocket +X, row-major. */
    private fun exactRotation(a: List<Double>): DoubleArray {
        val c = a[0]
        if (c < -1.0 + 1e-6) return doubleArrayOf(-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0)
        val ky = a[2]
        val kz = -a[1]
        val f = 1.0 / (1.0 + c)
        return doubleArrayOf(
            1.0 - f * (ky * ky + kz * kz), -kz, ky,
            kz, 1.0 - f * kz * kz, f * ky * kz,
            -ky, f * ky * kz, 1.0 - f * ky * ky,
        )
    }

    /** orientNearestNoseCode: the clock-0 code of the board axis nearest [v]. */
    private fun nearestNoseCode(v: List<Double>): Int {
        var axis = 0
        for (i in 1..2) if (abs(v[i]) > abs(v[axis])) axis = i
        return (axis * 2 + if (v[axis] < 0) 1 else 0) * 4
    }

    private fun rotate(r: DoubleArray, v: List<Double>): List<Double> =
        (0..2).map { i -> g * (r[3 * i] * v[0] + r[3 * i + 1] * v[1] + r[3 * i + 2] * v[2]) }

    /** A direct-link frame whose lx/ly/lz are the board's one g along [v], turned by [r]. */
    private fun turned(r: DoubleArray, v: List<Double>): TelemetryData {
        val w = rotate(r, v)
        return frame(w[0].toFloat(), w[1].toFloat(), w[2].toFloat(), imo = null)
    }

    @Test
    fun theLiveFaceSaysAskewMovingOrWaiting() {
        val t = Math.toRadians(15.0)
        val askew = assertIs<LiveFace.Askew>(
            AccelSixFace.liveFace(frame((g * sin(t)).toFloat(), 0f, (g * cos(t)).toFloat(), imo(0))),
        )
        assertEquals(Face.Z_UP, askew.face)
        assertEquals(15.0, askew.tiltDeg, 1e-4)
        val square = Math.toRadians(7.0)
        assertOn(Face.Z_UP, 7.0, AccelSixFace.liveFace(frame((g * sin(square)).toFloat(), 0f, (g * cos(square)).toFloat(), imo(0))))
        // |v| 8.5: more than 0.1 g short of one g.
        assertSame(LiveFace.Moving, AccelSixFace.liveFace(frame(0f, 0f, 8.5f, imo(0))))
        assertNull(LiveFace.Moving.face)
        // No frame yet, a field missing from the newest, or no discrete code (31 = exact auto).
        assertSame(LiveFace.Waiting, AccelSixFace.liveFace(TelemetryData()))
        assertSame(LiveFace.Waiting, AccelSixFace.liveFace(frame(0f, null, 9.8f, imo(0))))
        assertSame(LiveFace.Waiting, AccelSixFace.liveFace(frame(0f, 0f, 9.8f, null)))
        assertSame(LiveFace.Waiting, AccelSixFace.liveFace(frame(0f, 0f, 9.8f, imo(31))))
        assertSame(LiveFace.Waiting, AccelSixFace.liveFace(frame(0f, 0f, 9.8f, imo(24))))
    }

    // ── which frame answers a face measurement ───────────────────────────

    @Test
    fun aStaleDoneBeforeTheWindowsOwnMeasuringIsIgnored() {
        // A late answer to the screen's opening 77 carries the previous
        // window's DONE; taking it would capture the last face twice.
        val seq = AccelSixFace.Sequencer()
        assertNull(seq.onFrame(window(reading(Face.Z_UP))))
        assertFalse(seq.windowOpen)
        assertNull(seq.onFrame(window(listOf(0.0, 0.0, 0.0), state = AccelFaceState.MEASURING, n = 0)))
        assertTrue(seq.windowOpen)
        val fresh = window(reading(Face.X_UP))
        val result = assertIs<Measurement.Finished>(seq.onFrame(fresh))
        assertEquals(fresh, result.window)
        // Settled: nothing later changes it.
        assertSame(result, seq.onFrame(window(reading(Face.Y_UP))))
    }

    @Test
    fun aFailedWithNoSamplesInPlaceOfMeasuringIsARefusal() {
        val seq = AccelSixFace.Sequencer()
        val refusal = window(listOf(0.0, 0.0, 0.0), state = AccelFaceState.FAILED, n = 0)
        val out = assertIs<Measurement.Refused>(seq.onFrame(refusal))
        assertEquals(refusal, out.status)
        assertFalse(seq.windowOpen)
    }

    @Test
    fun aStaleFailedWithSamplesIsNotARefusal() {
        // An earlier window that moved still has its samples; it is old news,
        // not this window's answer.
        val seq = AccelSixFace.Sequencer()
        assertNull(seq.onFrame(window(reading(Face.Z_UP), state = AccelFaceState.FAILED, n = 2880)))
        assertNull(seq.outcome)
    }

    @Test
    fun afterMeasuringAFailedIsTheResult_andASecondMeasuringIsNot() {
        val seq = AccelSixFace.Sequencer()
        assertNull(seq.onFrame(window(listOf(0.0, 0.0, 0.0), state = AccelFaceState.MEASURING, n = 0)))
        // A repeated 78 inside the window answers MEASURING again.
        assertNull(seq.onFrame(window(listOf(0.0, 0.0, 0.0), state = AccelFaceState.MEASURING, n = 0)))
        assertNull(seq.onFrame(window(listOf(0.0, 0.0, 0.0), state = AccelFaceState.IDLE, n = 0)))
        val moved = window(reading(Face.Y_UP), state = AccelFaceState.FAILED)
        assertEquals(moved, assertIs<Measurement.Finished>(seq.onFrame(moved)).window)
    }

    // ── the save's read-back ─────────────────────────────────────────────

    @Test
    fun aSaveTakesWhenStoredAndEachComponentReadsBackWithin1e5() {
        val sent = listOf(0.0412f, -0.0273f, 0.0156f)
        val back = window(reading(Face.Z_UP), flags = AccelCalStatus.FLAG_STORED or AccelCalStatus.FLAG_APPLIED, offset = sent)
        assertTrue(AccelSixFace.savedAsSent(sent, back))
        assertFalse(AccelSixFace.savedAsSent(sent, back.copy(offsetY = -0.0273f + 2e-5f)))
        assertFalse(AccelSixFace.savedAsSent(sent, back.copy(flags = 0)), "not stored")
        assertFalse(AccelSixFace.savedAsSent(sent, null), "no answer at all")
        assertTrue(AccelSixFace.cleared(back.copy(flags = 0, offsetX = 0f, offsetY = 0f, offsetZ = 0f)))
        assertFalse(AccelSixFace.cleared(back))
        assertFalse(AccelSixFace.cleared(null))
        // The read-back is preferred; the answer to 76 stands in without one.
        assertSame(back, AccelSixFace.Applied(answer = null, readBack = back).final)
        assertSame(back, AccelSixFace.Applied(answer = back, readBack = null).final)
    }

    @Test
    fun aWriteReportConfirmsBySaveOrClear() {
        val sent = listOf(0.0412f, -0.0273f, 0.0156f)
        val stored = window(reading(Face.Z_UP), flags = AccelCalStatus.FLAG_STORED, offset = sent)
        val none = stored.copy(flags = 0, offsetX = 0f, offsetY = 0f, offsetZ = 0f)
        val zeros = listOf(0f, 0f, 0f)
        assertTrue(AccelSixFace.WriteReport(isClear = false, sent = sent, readBack = stored).confirmed)
        assertFalse(AccelSixFace.WriteReport(isClear = false, sent = sent, readBack = none).confirmed)
        assertTrue(AccelSixFace.WriteReport(isClear = true, sent = zeros, readBack = none).confirmed)
        assertFalse(AccelSixFace.WriteReport(isClear = true, sent = zeros, readBack = stored).confirmed)
        assertFalse(AccelSixFace.WriteReport(isClear = false, sent = sent, readBack = null).confirmed)
        assertFalse(AccelSixFace.WriteReport(isClear = true, sent = zeros, readBack = null).confirmed)
    }

    // ── the gate ─────────────────────────────────────────────────────────

    /** iOS AccelCalibrationView.blockedReason, case for case and in its order. */
    @Test
    fun theGateIsIosBlockedReason() {
        fun gate(
            connected: Boolean = true,
            bs: Boolean = false,
            power: Boolean = true,
            state: String = "READY",
            booting: Boolean = false,
            sim: Boolean = false,
        ) = AccelSixFace.access(connected, bs, power, state, booting, sim)

        for (state in listOf("READY", "PRELAUNCH", "UNKNOWN")) assertEquals(Access.READY, gate(state = state), state)
        // A base station first, whatever else holds.
        assertEquals(Access.BASE_STATION, gate(bs = true, connected = false, power = false))
        // Not connected and not powered are one case.
        assertEquals(Access.OFF, gate(connected = false))
        assertEquals(Access.OFF, gate(power = false))
        // Starting: the state, or a boot step still reported.
        assertEquals(Access.STARTING, gate(state = "INITIALIZATION"))
        assertEquals(Access.STARTING, gate(booting = true, state = "LANDED"))
        assertEquals(Access.FLYING, gate(state = "INFLIGHT"))
        assertEquals(Access.LANDED, gate(state = "LANDED"))
        assertEquals(Access.MAG_CAL, gate(state = "MAG_CAL"))
        // The state is read before the sim latch.
        assertEquals(Access.SIMULATING, gate(sim = true))
        assertEquals(Access.FLYING, gate(sim = true, state = "INFLIGHT"))

        // The entries: iOS's canCalibrate, the rocket itself, connected and powered.
        assertTrue(AccelSixFace.canCalibrate(isConnected = true, isBaseStation = false, pwrPinOn = true))
        assertFalse(AccelSixFace.canCalibrate(isConnected = true, isBaseStation = false, pwrPinOn = false))
        assertFalse(AccelSixFace.canCalibrate(isConnected = false, isBaseStation = false, pwrPinOn = true))
        assertFalse(AccelSixFace.canCalibrate(isConnected = true, isBaseStation = true, pwrPinOn = true))
    }

    // ── The three 45° poses (2026-12-18) ─────────────────────────────────

    /**
     * Gravity's direction (board frame, unit) on [pose]: [inPlaneDeg] from
     * its first axis toward its second (45 halfway), and [levelDeg] toward
     * its third; [signA]/[signB] -1 for the diagonal with that axis's other
     * end up.
     */
    private fun posed(
        pose: Pose,
        inPlaneDeg: Double = 45.0,
        levelDeg: Double = 0.0,
        signA: Double = 1.0,
        signB: Double = 1.0,
    ): List<Double> {
        val t = Math.toRadians(inPlaneDeg)
        val l = Math.toRadians(levelDeg)
        val u = DoubleArray(3)
        u[pose.a] = signA * cos(t) * cos(l)
        u[pose.b] = signB * sin(t) * cos(l)
        u[pose.level] = sin(l)
        return u.toList()
    }

    /**
     * The shortest-arc rotation that turns board-frame [up] into rocket +X:
     * the flight computer's AUTO-exact frame for a board resting with [up]
     * up, as a scalar-first quaternion (the "q" of "imu_orient").
     */
    private fun autoExact(up: List<Double>): List<Double> {
        val n = sqrt(up.sumOf { it * it })
        val u = up.map { it / n }
        // q = (1 + u·x, u × x), normalised: half the angle between them.
        val q = listOf(1 + u[0], 0.0, u[2], -u[1])
        val qn = sqrt(q.sumOf { it * it })
        return q.map { it / qn }
    }

    /**
     * On AUTO-exact a board in a pose reads straight up the nose: with the
     * rotation the out computer sends, the live line turns it back and shows
     * the pose's angles; without it (an older out computer), the face of the
     * code, no tilt.
     */
    @Test
    fun onAutoExact_theRotationShowsAPosesAngles() {
        val u = posed(Pose.XZ, 41.0, 4.0)
        val q = autoExact(u)
        val r = BoardOrientation.quatMatrix(q)!!
        val rocket = (0..2).map { i -> (0..2).sumOf { j -> r[3 * i + j] * u[j] * g } }
        assertEquals(g, rocket[0], 1e-9, "the nose straight up")
        val on = assertIs<LiveFace.OnPose>(
            AccelSixFace.liveFace(rocket, AccelSixFace.liveMounting(null, 0, IMUOrientationMode.AUTO_EXACT, q)),
        )
        assertEquals(Pose.XZ, on.reading.pose)
        assertEquals(Math.toDegrees(kotlin.math.asin(u[0])), on.reading.upDeg[0], 1e-6)
        assertEquals(4.0, on.reading.upDeg[1], 1e-6)
        assertEquals(
            LiveFace.OnNoTilt(Face.X_UP),
            AccelSixFace.liveFace(rocket, AccelSixFace.liveMounting(null, 0, IMUOrientationMode.AUTO_EXACT)),
        )
        // Short of the target the same way: orange, with what to change.
        val leaning = posed(Pose.XZ, 45.0, 16.0)
        val q2 = autoExact(leaning)
        val r2 = BoardOrientation.quatMatrix(q2)!!
        val rocket2 = (0..2).map { i -> (0..2).sumOf { j -> r2[3 * i + j] * leaning[j] * g } }
        assertIs<LiveFace.NearPose>(
            AccelSixFace.liveFace(rocket2, AccelSixFace.liveMounting(null, 0, IMUOrientationMode.AUTO_EXACT, q2)),
        )
    }

    @Test
    fun aPoseIsOnTarget_withBothAxesTwentyFiveUp_andTheThirdTenOfLevel() {
        for (pose in Pose.entries) {
            val r = AccelSixFace.readPose(posed(pose).map { it * g })
            assertEquals(pose, r.pose)
            assertEquals(45.0, r.upDeg[pose.a], 1e-9)
            assertEquals(45.0, r.upDeg[pose.b], 1e-9)
            assertEquals(0.0, r.upDeg[pose.level], 1e-9)
            assertEquals(0.0, r.offDeg, 1e-6)
            assertTrue(r.onTarget)
        }
        fun at(inPlane: Double, level: Double) = AccelSixFace.readPose(posed(Pose.XZ, inPlane, level).map { it * g })
        assertTrue(at(27.0, 9.5).onTarget)
        assertTrue(at(63.0, -9.5).onTarget)
        assertFalse(at(45.0, 10.5).onTarget, "the third axis past 10° of level")
        assertFalse(at(66.0, 0.0).onTarget, "+X under 25° up")
    }

    @Test
    fun anyOfAPairsFourDiagonals_isThatPose() {
        for (pose in Pose.entries) {
            for ((sa, sb) in listOf(1.0 to 1.0, 1.0 to -1.0, -1.0 to 1.0, -1.0 to -1.0)) {
                val r = AccelSixFace.readPose(posed(pose, 40.0, 4.0, sa, sb).map { it * g })
                assertEquals(pose, r.pose, "$pose $sa $sb")
                assertTrue(r.onTarget, "$pose $sa $sb")
                assertEquals(49.8, r.upA, 0.1)
                assertEquals(39.9, r.upB, 0.1)
                val off = Math.toDegrees(kotlin.math.acos(cos(Math.toRadians(5.0)) * cos(Math.toRadians(4.0))))
                assertEquals(off, r.offDeg, 1e-6)
                val sign = { x: Double -> if (x > 0) "+" else "-" }
                assertEquals("${sign(sa)}${"XYZ"[pose.a]} ${sign(sb)}${"XYZ"[pose.b]}", r.signedName)
            }
        }
    }

    /**
     * The user's first try at a pose (2026-12-18): +Y 49° up, -Z 41° up, X 3°
     * off level.  The + diagonals alone called it +Y UP, 41° off vertical, and
     * asked for it squarer; it is the Y–Z pose on its target.
     */
    @Test
    fun theUsersPlusYMinusZPose_isKept() {
        val mean = listOf(-0.472, 7.406, -6.404)
        val r = assertIs<Verdict.PoseAccepted>(AccelSixFace.judge(window(mean), emptySet())).reading
        assertEquals(Pose.YZ, r.pose)
        assertEquals("+Y 49° up, -Z 41° up, X 3° off level", AccelCalReadout.angles(r))
        assertEquals("+Y -Z, 49° and 41° up", AccelCalReadout.captured(r))
        // Before the six faces are saved it is no pose: that face, askew.
        val face = assertIs<Verdict.Tilted>(AccelSixFace.judge(window(mean), emptySet(), poses = false))
        assertEquals(Face.Y_UP, face.face)
        assertEquals(41.0, face.tiltDeg, 0.5)
    }

    /**
     * The live line calls a pose on target a degree inside both limits, so a
     * window that averages a little off it is still kept: whatever the live
     * line or the gauge calls ready, the measurement keeps.
     */
    @Test
    fun theLiveLine_isTheMeasurementsTest_withADegreeToSpare() {
        val identity = AccelSixFace.LiveMounting(0, exact = false)
        fun live(inPlane: Double, level: Double) =
            AccelSixFace.liveFace(posed(Pose.XZ, inPlane, level).map { it * g }, identity)
        fun kept(inPlane: Double, level: Double) =
            AccelSixFace.judge(window(posed(Pose.XZ, inPlane, level).map { it * g }), emptySet()) is Verdict.PoseAccepted
        assertTrue(kept(45.0, 9.5))
        val r = assertIs<LiveFace.NearPose>(live(45.0, 9.5), "9.5° off level: not yet, live").reading
        assertEquals("bring Y level", AccelCalReadout.poseHint(r, AccelSixFace.POSE_LIVE_MARGIN_DEG))
        assertIs<LiveFace.OnPose>(live(45.0, 8.5))
        assertTrue(kept(64.5, 0.0))
        assertIs<LiveFace.NearPose>(live(64.5, 0.0), "+X 25.5° up: not yet, live")
        var n = 0
        var inPlane = 0.0
        while (inPlane <= 90.0) {
            var level = -20.0
            while (level <= 20.0) {
                if (live(inPlane, level) is LiveFace.OnPose) {
                    n++
                    assertTrue(kept(inPlane, level), "$inPlane $level")
                }
                level += 0.5
            }
            inPlane += 0.5
        }
        assertTrue(n > 1000, "$n")
    }

    /** The gauge: a bar per axis, each green on its own limit; all green exactly when the live line is on target. */
    @Test
    fun theGaugesBars_areGreenTogether_onlyOnTarget() {
        val identity = AccelSixFace.LiveMounting(0, exact = false)
        val user = listOf(-0.472, 7.406, -6.404)
        val r = assertNotNull(AccelSixFace.livePose(user, identity))
        assertEquals(
            listOf(
                AccelSixFace.PoseGaugeRow("+Y", r.upA, isLevel = false, ok = true),
                AccelSixFace.PoseGaugeRow("-Z", r.upB, isLevel = false, ok = true),
                AccelSixFace.PoseGaugeRow("X", r.upDeg[0], isLevel = true, ok = true),
            ),
            r.gaugeRows(),
        )
        assertEquals(
            "On Y–Z 45° (+Y -Z): hold it still and measure",
            AccelCalReadout.gauge(AccelSixFace.liveFace(user, identity)).text,
        )
        // Flat on +Z UP: the nearest pose's bars say which way to tip it.
        val flat = listOf(0.05, -0.02, g)
        assertEquals(listOf(false, true, true), assertNotNull(AccelSixFace.livePose(flat, identity)).gaugeRows().map { it.ok })
        var greens = 0
        for (inPlane in 0..90) {
            for (level in -30..30) {
                val rocket = posed(Pose.XY, inPlane.toDouble(), level.toDouble(), signB = -1.0).map { it * g }
                val allGreen = assertNotNull(AccelSixFace.livePose(rocket, identity)).gaugeRows().all { it.ok }
                assertEquals(allGreen, AccelSixFace.liveFace(rocket, identity) is LiveFace.OnPose, "$inPlane $level")
                if (allGreen) greens++
            }
        }
        assertTrue(greens > 300, "$greens")
        assertNull(AccelSixFace.livePose(listOf(0.0, 0.0, 1.2 * g), identity), "moving")
        assertNull(AccelSixFace.livePose(listOf(g, 0.0, 0.0), AccelSixFace.LiveMounting(0, exact = true)), "auto-exact")
    }

    /** Before the poses open, a pose reads as its nearest face, askew. */
    @Test
    fun beforeThePosesOpen_aPoseReadsAsItsNearestFaceAskew() {
        val on = assertIs<LiveFace.OnPose>(
            AccelSixFace.liveFace(posed(Pose.XY).map { it * g }, AccelSixFace.LiveMounting(0, exact = false)),
        )
        val face = assertIs<LiveFace.Askew>(on.facesOnly)
        assertEquals(Face.X_UP, face.face)
        assertEquals(45.0, face.tiltDeg, 1e-6)
        assertNull(face.pose)
        val square = LiveFace.On(Face.Z_UP, 2.0)
        assertEquals(square, square.facesOnly)
    }

    @Test
    fun aWindowIsAFaceAPoseOrNeither_asTheLiveLineTellsThem() {
        fun judge(u: List<Double>) = AccelSixFace.judge(window(u.map { it * g }), emptySet(), emptySet())
        // Halfway: the pose, kept.
        assertEquals(Pose.YZ, assertIs<Verdict.PoseAccepted>(judge(posed(Pose.YZ))).reading.pose)
        // 9° off +Y: still the +Y face, square enough.
        assertEquals(Face.Y_UP, assertIs<Verdict.Accepted>(judge(posed(Pose.XY, 81.0))).face)
        // 15° off +Y: that face askew, not a pose short of its target.
        assertEquals(Face.Y_UP, assertIs<Verdict.Tilted>(judge(posed(Pose.XY, 75.0))).face)
        // Halfway but leaning 15° out of the pair's plane: the pose, not kept.
        val off = assertIs<Verdict.PoseOff>(judge(posed(Pose.XY, 45.0, 15.0)))
        assertEquals(Pose.XY, off.reading.pose)
        assertEquals("bring Z level", AccelCalReadout.poseHint(off.reading))
        // The corner, all three about 35° up: the nearest pose, with the third to level.
        val corner = assertIs<Verdict.PoseOff>(judge(listOf(1.0, 1.0, 1.0).map { it / sqrt(3.0) }))
        assertTrue(corner.reading.offDeg < AccelSixFace.POSE_NEAR_DEG)
        // Halfway between +X and -Y: the X–Y pose, its other diagonal.
        val minus = assertIs<Verdict.PoseAccepted>(judge(listOf(sqrt(0.5), -sqrt(0.5), 0.0)))
        assertEquals("+X -Y", minus.reading.signedName)
        // A pose measured again says it replaced the earlier one.
        val again = AccelSixFace.judge(window(posed(Pose.XZ).map { it * g }), emptySet(), setOf(Pose.XZ))
        assertTrue(assertIs<Verdict.PoseAccepted>(again).replaced)
    }

    @Test
    fun theLiveLineShowsAPoseOnTargetOrShortOfIt() {
        // Identity mounting (code 0): rocket frame = board frame.
        val on = AccelSixFace.liveFace(posed(Pose.XY).map { it * g }, AccelSixFace.LiveMounting(0, exact = false))
        assertEquals(Pose.XY, assertIs<LiveFace.OnPose>(on).pose)
        assertNull(on.face)
        val near = AccelSixFace.liveFace(
            posed(Pose.XY, 45.0, 14.0).map { it * g }, AccelSixFace.LiveMounting(0, exact = false),
        )
        assertEquals(Pose.XY, assertIs<LiveFace.NearPose>(near).pose)
        // Auto-exact: no angles to read, as for the faces.
        assertIs<LiveFace.OnNoTilt>(
            AccelSixFace.liveFace(listOf(g, 0.0, 0.0), AccelSixFace.LiveMounting(0, exact = true)),
        )
    }

    /**
     * A board whose axes are not orthogonal: reading = offset + S · (g u),
     * S full, its symmetric part the cross-talk a sphere fit cannot see.
     */
    private fun crossBoard(u: List<Double>, o: List<Double>, sm: List<List<Double>>): List<Double> =
        (0..2).map { i -> (o[i] + g * (0..2).sumOf { j -> sm[i][j] * u[j] })/*f32*/.toFloat().toDouble() }

    /** The same-IC board of HighGCalTest: ~1 % cross-axis, scales a few tenths of a percent off. */
    private val sCross = listOf(
        listOf(1.0006, 0.0090, -0.0070),
        listOf(0.0090, 0.9991, 0.0080),
        listOf(-0.0070, 0.0080, 1.0004),
    )

    @Test
    fun theCrossTalkBiasesTheSixFaces_andTheThreePosesTakeItOut() {
        val o = listOf(30.0, -46.0, 12.0).map { it / 1e3 * g }
        // The user's tilts, each face leaning toward the next axis: an axis's two faces lean alike.
        val faces = Face.entries.associateWith { f ->
            val t = Math.toRadians(userTilts.getValue(f))
            val u = DoubleArray(3)
            u[f.axis] = f.sign * cos(t)
            u[(f.axis + 1) % 3] = sin(t)
            crossBoard(u.toList(), o, sCross)
        }
        val poses = Pose.entries.associateWith { crossBoard(posed(it), o, sCross) }
        val six = AccelSixFace.solve(faces)
        val sixErr = (0..2).maxOf { abs(AccelSixFace.mg(six.offset[it] - o[it])) }
        assertTrue(sixErr > 1.0, "six faces alone: $sixErr mg")
        val nine = AccelSixFace.solve(faces, poses)
        assertTrue(nine.converged)
        assertTrue(nine.saveAllowed)
        assertTrue(nine.withPoses)
        val nineErr = (0..2).maxOf { abs(AccelSixFace.mg(nine.offset[it] - o[it])) }
        assertTrue(nineErr < 0.01, "nine windows: $nineErr mg")
        assertEquals(six.offset, nine.sixFaceOffset)
        // The cross-talk it found is the board's: K ≈ S⁻¹, so −K_ij ≈ S_ij.
        for ((n, ij) in listOf(0 to (0 to 1), 1 to (0 to 2), 2 to (1 to 2))) {
            assertEquals(sCross[ij.first][ij.second], nine.cross!![n], 2e-4, "cross $n")
        }
        // Two poses of three: the six faces' fit, as it is.
        val short = AccelSixFace.solve(faces, poses - Pose.YZ)
        assertEquals(six, short)
        assertFalse(short.withPoses)
    }

    /**
     * Faces 9.3° off square, each leaning its own way (toward axis, sign),
     * and three poses each on its target near a corner (in-plane, level,
     * signs): a set the screen keeps window by window that the nine-window
     * fit can barely solve.  Identical in the iOS and Python tests.
     */
    private val weakLean = mapOf(
        Face.X_UP to (1 to -1.0), Face.X_DOWN to (2 to -1.0), Face.Y_UP to (2 to 1.0),
        Face.Y_DOWN to (0 to -1.0), Face.Z_UP to (0 to -1.0), Face.Z_DOWN to (1 to -1.0),
    )
    private val weakPoses = mapOf(
        Pose.XY to listOf(28.0, 8.5, 1.0, -1.0), Pose.XZ to listOf(62.0, 8.5, 1.0, -1.0),
        Pose.YZ to listOf(62.0, 8.5, 1.0, 1.0),
    )
    private val zero = listOf(0.0, 0.0, 0.0)

    private fun weakFaces(): Map<Face, List<Double>> = Face.entries.associateWith { f ->
        val (k, lean) = weakLean.getValue(f)
        val t = Math.toRadians(9.3)
        val u = DoubleArray(3)
        u[f.axis] = f.sign * cos(t)
        u[k] = lean * sin(t)
        crossBoard(u.toList(), zero, sCross)
    }

    private fun weakPose(p: Pose): List<Double> {
        val (t, l, sa, sb) = weakPoses.getValue(p)
        return crossBoard(posed(p, t, l, sa, sb), zero, sCross)
    }

    /**
     * At 0.2 mg per window this set's nine-window offset is off by 3.9 mg
     * rms (17 mg at worst), the six faces' by 0.28 mg: gain 36, so the six
     * faces' fit stands and X–Z is the pose to measure again.
     */
    @Test
    fun threePosesThatCannotSeparateTheCrossTalk_leaveTheSixFacesFit() {
        val faces = weakFaces()
        // Identity mounting (code 0): rocket frame = board frame.
        val mount = AccelSixFace.LiveMounting(0, exact = false)
        for ((f, m) in faces) assertIs<LiveFace.On>(AccelSixFace.liveFace(m, mount), f.label)
        val poses = Pose.entries.associateWith { weakPose(it) }.toMutableMap()
        for ((p, m) in poses) assertEquals(p, assertIs<LiveFace.OnPose>(AccelSixFace.liveFace(m, mount), p.label).pose)
        val six = AccelSixFace.solve(faces)
        val w = assertNotNull(AccelSixFace.poseGain(faces, poses, six.offset))
        assertEquals(36.0, w.gain, 1.0)
        assertEquals(Pose.XZ, w.redo)
        val s = AccelSixFace.solve(faces, poses)
        assertFalse(s.withPoses)
        assertEquals(six.offset, s.offset)
        assertEquals(Pose.XZ, s.redoPose)
        assertTrue(s.saveAllowed)
        assertEquals(
            "All six faces are solved together. The three poses would leave the offset 36× noisier than the six " +
                "faces alone, so they are not used.",
            AccelCalReadout.solvedTogether(s),
        )
        assertEquals(
            "Together these poses would leave the offset 36× noisier than the six faces alone (at most 10×), so " +
                "the six faces' fit stands. Measure X–Z 45° again, nearer 45° and level.",
            AccelCalReadout.redoPose(s),
        )
        // X–Z measured again, square on its +X -Z diagonal: the nine windows.
        poses[Pose.XZ] = crossBoard(posed(Pose.XZ, signB = -1.0), zero, sCross)
        val nine = AccelSixFace.solve(faces, poses)
        assertTrue(nine.withPoses)
        assertNull(nine.redoPose)
        assertNull(AccelCalReadout.redoPose(nine))
        assertTrue(assertNotNull(nine.poseGain) < 2.5)
        for (i in 0..2) assertEquals(0.0, AccelSixFace.mg(nine.offset[i]), 0.01)
        // Square faces and halfway poses: the six faces' own noise, one.
        val square = Face.entries.associateWith { f -> List(3) { if (it == f.axis) f.sign * g else 0.0 } }
        val halfway = Pose.entries.associateWith { p -> posed(p).map { it * g } }
        assertEquals(1.0, assertNotNull(AccelSixFace.poseGain(square, halfway, zero)).gain, 1e-9)
    }

    /**
     * 400 boards, 1 % cross-axis per element, the faces 0-10° off square
     * every way, the poses anywhere the on-target rule allows, 0.05 mg of
     * noise on every window: the six faces leave mg; the nine windows
     * leave the noise.
     */
    @Test
    fun overManyBoardsThePosesLeaveOnlyTheNoise() {
        val rnd = java.util.Random(2026_12_18)
        val sixErrs = mutableListOf<Double>()
        val nineErrs = mutableListOf<Double>()
        repeat(400) { trial ->
            val sm = List(3) { i -> List(3) { j -> if (i == j) 1 + rnd.nextGaussian() * 0.004 else rnd.nextGaussian() * 0.01 } }
            val o = List(3) { rnd.nextGaussian() * 15e-3 * g }
            fun noisy(v: List<Double>) = v.map { it + rnd.nextGaussian() * 0.05e-3 * g }
            val faces = Face.entries.associateWith { f ->
                val t = Math.toRadians(rnd.nextDouble() * 10)
                val az = rnd.nextDouble() * 2 * Math.PI
                val u = DoubleArray(3)
                u[f.axis] = f.sign * cos(t)
                u[(f.axis + 1) % 3] = sin(t) * cos(az)
                u[(f.axis + 2) % 3] = sin(t) * sin(az)
                noisy(crossBoard(u.toList(), o, sm))
            }
            val poses = Pose.entries.associateWith { p ->
                val u = posed(p, 27.0 + rnd.nextDouble() * 36, -9.5 + rnd.nextDouble() * 19)
                noisy(crossBoard(u, o, sm))
            }
            val six = AccelSixFace.solve(faces)
            val nine = AccelSixFace.solve(faces, poses)
            assertTrue(nine.converged, "trial $trial")
            for (i in 0..2) {
                sixErrs += abs(AccelSixFace.mg(six.offset[i] - o[i]))
                nineErrs += abs(AccelSixFace.mg(nine.offset[i] - o[i]))
            }
        }
        fun p95(v: List<Double>) = v.sorted()[(v.size * 0.95).toInt()]
        assertTrue(p95(sixErrs) > 1.0, "six faces' p95 ${p95(sixErrs)} mg")
        assertTrue(p95(nineErrs) < 0.15, "nine windows' p95 ${p95(nineErrs)} mg")
        assertTrue(nineErrs.max() < 0.4, "nine windows' worst ${nineErrs.max()} mg")
    }

    @Test
    fun theLeaveGuard_countsWhatIsLost_andClearsOnAConfirmedSave() {
        var g = AccelSixFace.LeaveGuard()
        assertFalse(g.loses(measuring = false, hasCaptures = false))
        assertTrue(g.loses(measuring = true, hasCaptures = false), "a window being measured")
        assertEquals("A measurement is running. Leaving drops it.", g.text(faces = 0, poses = 0))
        g = g.captured()
        assertEquals("The 1 face measured here is not saved yet. Leaving drops it.", g.text(faces = 1, poses = 0))
        assertEquals("The 1 pose measured here is not saved yet. Leaving drops it.", g.text(faces = 0, poses = 1))
        assertEquals(
            "The 6 faces and 2 poses measured here are not saved yet. Leaving drops them.",
            g.text(faces = 6, poses = 2),
        )
        assertEquals(
            "The 2 faces and 1 pose measured here are not saved yet. Leaving drops them.",
            g.text(faces = 2, poses = 1),
        )
        assertTrue(g.loses(measuring = false, hasCaptures = true))
        // A confirmed answer with no save out changes nothing.
        g = g.writeAnswered(save = true, confirmed = true)
        assertTrue(g.loses(measuring = false, hasCaptures = true))
        g = g.saveSent()
        g = g.writeAnswered(save = true, confirmed = false)
        assertTrue(g.loses(measuring = false, hasCaptures = true), "unconfirmed")
        g = g.writeAnswered(save = true, confirmed = true)
        assertFalse(g.loses(measuring = false, hasCaptures = true))
        // A face after the save: the save stays, the face does not.
        g = g.captured()
        assertTrue(g.loses(measuring = false, hasCaptures = true))
        assertEquals(
            "Your last save stays on the flight computer. What you measured after it is not saved, " +
                "and leaving drops it.",
            g.text(faces = 6, poses = 0),
        )
        // A confirmed clear: what is on the screen is unsaved again.
        g = g.saveSent().writeAnswered(save = true, confirmed = true)
        assertFalse(g.loses(measuring = false, hasCaptures = true))
        g = g.writeAnswered(save = false, confirmed = true)
        assertTrue(g.loses(measuring = false, hasCaptures = true))
        assertEquals(
            "The 6 faces measured here are not saved yet. Leaving drops them.",
            g.text(faces = 6, poses = 0),
        )
        // Start Over: nothing left.
        g = g.startedOver()
        assertFalse(g.loses(measuring = false, hasCaptures = false))
        assertEquals("Leave the calibration?", AccelSixFace.LeaveGuard.TITLE)
        assertEquals("Leave", AccelSixFace.LeaveGuard.LEAVE)
        assertEquals("Stay", AccelSixFace.LeaveGuard.STAY)
    }
}
