package com.tinkerbug.tinkerrocket.protocol

import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertTrue

/**
 * The port of TR_Orientation.cpp's orientCodeToMatrix: every code a proper
 * rotation that takes its nose axis to the rocket nose, and three codes
 * against the C++ formula worked by hand.
 */
class BoardOrientationTest {

    private fun at(r: IntArray, row: Int, col: Int): Int = r[3 * row + col]

    /** The board axis code / 4 names: +X, -X, +Y, -Y, +Z, -Z. */
    private fun noseAxis(code: Int): IntArray {
        val sel = code / 4
        return IntArray(3).also { it[sel / 2] = if (sel % 2 == 0) 1 else -1 }
    }

    @Test
    fun everyCodeIsAProperRotation() {
        for (code in 0 until BoardOrientation.CODE_COUNT) {
            val r = BoardOrientation.matrix(code)
            // Orthonormal: Rᵀ·R = I.
            for (i in 0..2) for (j in 0..2) {
                val dot = (0..2).sumOf { k -> at(r, k, i) * at(r, k, j) }
                assertEquals(if (i == j) 1 else 0, dot, "code $code: column $i · column $j")
            }
            val det = at(r, 0, 0) * (at(r, 1, 1) * at(r, 2, 2) - at(r, 1, 2) * at(r, 2, 1)) -
                at(r, 0, 1) * (at(r, 1, 0) * at(r, 2, 2) - at(r, 1, 2) * at(r, 2, 0)) +
                at(r, 0, 2) * (at(r, 1, 0) * at(r, 2, 1) - at(r, 1, 1) * at(r, 2, 0))
            assertEquals(1, det, "code $code: a rotation, not a reflection")
        }
    }

    @Test
    fun theNoseAxisGoesToTheRocketNose_atEveryClock() {
        for (code in 0 until BoardOrientation.CODE_COUNT) {
            val r = BoardOrientation.matrix(code)
            val nose = noseAxis(code)
            val v = IntArray(3) { row -> (0..2).sumOf { k -> at(r, row, k) * nose[k] } }
            assertContentEquals(intArrayOf(1, 0, 0), v, "code $code (${b2rOrientationName(code)})")
        }
    }

    @Test
    fun threeCodesAgainstTheFormulaByHand() {
        // 0: +X, clock 0 — B is the identity, Rx(0) is the identity.
        assertContentEquals(intArrayOf(1, 0, 0, 0, 1, 0, 0, 0, 1), BoardOrientation.matrix(0))
        // 16: +Z, clock 0 — R = B = kNoseBase[4].
        assertContentEquals(intArrayOf(0, 0, 1, 0, 1, 0, -1, 0, 0), BoardOrientation.matrix(16))
        // 23: -Z, clock 3 — B = kNoseBase[5] = [0,0,-1; 0,1,0; 1,0,0], c = 0, s = -1:
        // row0 = B row0 = (0, 0, -1); row1 = c·B1 − s·B2 = (1, 0, 0);
        // row2 = s·B1 + c·B2 = (0, -1, 0).
        assertContentEquals(intArrayOf(0, 0, -1, 1, 0, 0, 0, -1, 0), BoardOrientation.matrix(23))
    }

    @Test
    fun anInvalidCodeIsTheFirmwaresIdentity_andSaysSo() {
        for (code in listOf(24, 31, -1)) {
            assertFalse(BoardOrientation.isValid(code), "code $code")
            assertContentEquals(BoardOrientation.matrix(0), BoardOrientation.matrix(code), "code $code")
        }
        assertTrue((0 until 24).all { BoardOrientation.isValid(it) })
    }

    @Test
    fun toBoardUndoesTheMounting() {
        val board = listOf(0.3, -9.7, 1.1)
        for (code in 0 until BoardOrientation.CODE_COUNT) {
            val r = BoardOrientation.matrix(code)
            val rocket = (0..2).map { row -> (0..2).sumOf { k -> at(r, row, k) * board[k] } }
            val back = BoardOrientation.toBoard(code, rocket)
            for (i in 0..2) assertEquals(board[i], back[i], 1e-12, "code $code axis $i")
        }
    }

    /**
     * The quaternion the out computer sends in "imu_orient" (scalar first,
     * board to rocket) as the matrix the firmware's orientQuatToMatrix builds:
     * every code's rotation, from its quaternion, is the code's matrix.
     */
    @Test
    fun aQuaternionGivesTheFirmwaresMatrix() {
        for (code in 0 until BoardOrientation.CODE_COUNT) {
            val r = BoardOrientation.matrix(code).map { it.toDouble() }
            // Shepperd's method, the largest of w, x, y, z first.
            val t = r[0] + r[4] + r[8]
            val q = when {
                t > 0 -> { val s = kotlin.math.sqrt(1 + t) * 2; listOf(s / 4, (r[7] - r[5]) / s, (r[2] - r[6]) / s, (r[3] - r[1]) / s) }
                r[0] > r[4] && r[0] > r[8] -> { val s = kotlin.math.sqrt(1 + r[0] - r[4] - r[8]) * 2; listOf((r[7] - r[5]) / s, s / 4, (r[1] + r[3]) / s, (r[2] + r[6]) / s) }
                r[4] > r[8] -> { val s = kotlin.math.sqrt(1 + r[4] - r[0] - r[8]) * 2; listOf((r[2] - r[6]) / s, (r[1] + r[3]) / s, s / 4, (r[5] + r[7]) / s) }
                else -> { val s = kotlin.math.sqrt(1 + r[8] - r[0] - r[4]) * 2; listOf((r[3] - r[1]) / s, (r[2] + r[6]) / s, (r[5] + r[7]) / s, s / 4) }
            }
            // As the wire carries it: four decimals.
            val wire = q.map { Math.round(it * 1e4) / 1e4 }
            val m = BoardOrientation.quatMatrix(wire)!!
            for (k in 0..8) assertEquals(r[k], m[k], 2e-4, "code $code [$k]")
            // And back: the board-frame vector the rocket-frame one came from.
            val board = listOf(0.3, -0.5, 0.81)
            val rocket = (0..2).map { i -> (0..2).sumOf { j -> m[3 * i + j] * board[j] } }
            val back = BoardOrientation.toBoard(m, rocket)
            for (k in 0..2) assertEquals(board[k], back[k], 1e-9, "code $code back [$k]")
        }
        assertEquals(null, BoardOrientation.quatMatrix(listOf(0.0, 0.0, 0.0, 0.0)), "no length")
        assertEquals(null, BoardOrientation.quatMatrix(listOf(1.0, 0.0, 0.0)), "three numbers")
    }
}
