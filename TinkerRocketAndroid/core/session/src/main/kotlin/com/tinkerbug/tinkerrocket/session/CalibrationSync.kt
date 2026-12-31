package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.MagCalStatus
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.protocol.SensorCalStatus

/**
 * Which calibration counts when a phone connects to a board (#2157 `T09-S3`;
 * iOS `CalibrationSync`; shared cases: calibration_sync.json).  The board's
 * own does.  It can be newer than any phone's: the board calibrates itself on
 * the pad, and another phone may have run one.  So the phone reads first and
 * takes what the board has as its spare copy, and sends that copy only to a
 * board that has none: one that was erased, or had its storage replaced.
 */
public object CalibrationSync {

    /** What Settings says about a calibration of the connected board. */
    public enum class Advisory {
        NONE,

        /** Neither the board nor the phone has one. */
        MISSING,

        /** The board had none, and was sent the phone's copy. */
        SENT,
    }

    /** What the board's answer asks of the phone. */
    public data class Step<out T>(
        /** The board's record takes this; null: it stays as it is. */
        val keep: T? = null,
        /** The board is sent this. */
        val send: T? = null,
        /** Null: what it said before stands. */
        val advisory: Advisory? = null,
        /** The board's next status frame is no answer to this question. */
        val done: Boolean,
    )

    /**
     * [saved] is the copy in the record of the board [unitId], and [sent]
     * whether it was sent on this connection already.  A copy with the offset
     * the board reports stays as it is, with its date and its rocket.
     */
    public fun mag(status: MagCalStatus, saved: MagCalData?, sent: Boolean, unitId: String, nowMs: Long): Step<MagCalData> =
        when (status.subType) {
            MagCalSubType.APPLIED -> {
                val board = MagCalData(
                    offsetX = status.offsetX, offsetY = status.offsetY, offsetZ = status.offsetZ,
                    fieldRuT = status.fieldRUt, residualUT = status.residualUt,
                    calibratedOnUnitID = unitId, calibratedAtMs = nowMs,
                )
                val same = saved?.hasOffsetOf(board) == true
                Step(
                    keep = board.takeIf { !same && it.isFinite },
                    advisory = if (sent && same) null else Advisory.NONE,
                    done = true,
                )
            }
            MagCalSubType.IDLE -> none(saved, sent)
            // One is being made: its screen saves it, with the rocket it was made in.
            else -> Step(done = true)
        }

    /**
     * As [mag].  The board stores the gyro's and the high-g's part each on its
     * own, and one frame reports both: a part that it has not stored reads as
     * zeros there, so zeros are filled in from the phone's copy.
     */
    public fun gyro(
        status: SensorCalStatus,
        saved: SensorCalData?,
        sent: Boolean,
        unitId: String,
        nowMs: Long,
    ): Step<SensorCalData> {
        if (!status.valid) return none(saved, sent)
        val board = SensorCalData(
            gyroX = status.gyroX, gyroY = status.gyroY, gyroZ = status.gyroZ,
            hgX = status.hgX, hgY = status.hgY, hgZ = status.hgZ,
            calibratedOnUnitID = unitId, calibratedAtMs = nowMs,
        )
        val fillsGyro = saved != null && !board.hasGyro && saved.hasGyro
        val fillsHighG = saved != null && !board.hasHighG && saved.hasHighG
        var whole = board
        if (fillsGyro) whole = whole.copy(gyroX = saved!!.gyroX, gyroY = saved.gyroY, gyroZ = saved.gyroZ)
        if (fillsHighG) whole = whole.copy(hgX = saved!!.hgX, hgY = saved.hgY, hgZ = saved.hgZ)
        if (!whole.isFinite) return Step(advisory = Advisory.NONE, done = true)
        val fills = fillsGyro || fillsHighG
        val same = saved != null && whole.copy(calibratedAtMs = saved.calibratedAtMs) == saved
        return Step(
            keep = whole.takeIf { !same },
            send = whole.takeIf { fills && !sent },
            advisory = if (sent && same && !fills) null else Advisory.NONE,
            done = !fills,
        )
    }

    /** The board has none. */
    private fun <T : Any> none(saved: T?, sent: Boolean): Step<T> = when {
        // The answer to a read that was asked before the copy went out.
        sent -> Step(done = false)
        saved != null -> Step(send = saved, advisory = Advisory.SENT, done = false)
        else -> Step(advisory = Advisory.MISSING, done = true)
    }

    public const val MAGNETOMETER: String = "magnetometer"
    public const val GYRO: String = "gyro"

    /** The line in Settings, or null. */
    public fun text(kind: String, advisory: Advisory): String? = when (advisory) {
        Advisory.NONE -> null
        Advisory.MISSING -> "No $kind calibration saved. Run calibration in Settings."
        Advisory.SENT -> "This board had no $kind calibration. The one saved on this phone was sent."
    }
}
