package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BaseStationStorageStats
import java.util.Locale

/*
 * What the base station's line says of the base station itself: its battery,
 * its own log, and under the line in words what is wrong with either (#2157,
 * T11-S6).  Listed only: none of it changes a rocket's verdict (owner,
 * 2026-12-28), and the voice does not say it (owner, 2026-12-29).
 *
 * iOS twin: BaseStationLine.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/base_station_line.json, words included.
 */

/**
 * The base station's battery over its frames, whichever rocket they carry. The
 * percentage is worked out from the voltage on a flat stretch of its curve, so
 * a level comes only with the second frame in a row and goes well above where
 * it came. The two levels are a start: no cell has been run down against them.
 */
public data class BaseBatteryWatch(
    /** The newest reading, as the screens show it. */
    val percent: Int? = null,
    private val warning: Grade = Grade(),
    /** The first frame of all counts at once: no green before the red. */
    private val fill: Grade = Grade(seen = 2),
) {
    public data class Grade(
        /** 0 fine, 1 low, 2 nearly empty. */
        val value: Int = 0,
        /** What the last frame alone would say. */
        val seen: Int = 0,
    ) {
        internal fun noting(percent: Int): Grade {
            if (percent >= CLEARS_AT) return Grade()
            val now = if (percent <= NEARLY_EMPTY_AT) 2 else if (percent <= LOW_AT) 1 else 0
            val held = if (value == 2 && percent >= LOW_AT) 1 else value
            return Grade(maxOf(held, minOf(now, seen)), now)
        }

        internal fun level(fine: StatusLevel): StatusLevel = when (value) {
            0 -> fine
            1 -> StatusLevel.CAUTION
            else -> StatusLevel.STOP
        }
    }

    /** For the warnings: none while it charges. */
    val level: StatusLevel get() = warning.level(fine = StatusLevel.NEUTRAL)

    /** For the Battery card: how full the cell is, charging or not. */
    val color: StatusLevel get() = if (percent == null) StatusLevel.NEUTRAL else fill.level(fine = StatusLevel.OK)

    /**
     * After one more frame. [trimmed]: the base station left values out to fit
     * the link, so what it said last stands; from any other, no reading is no gauge.
     */
    public fun noting(soc: Float?, currentMa: Float?, trimmed: Boolean = false): BaseBatteryWatch {
        if (soc == null || !soc.isFinite()) return if (trimmed) this else BaseBatteryWatch()
        // Whole and rounded down, as shown: orange begins where "20%" does.
        val percent = soc.coerceIn(0f, 100f).toInt()
        val charging = (currentMa ?: 0f) > CHARGING_MA
        return BaseBatteryWatch(percent, if (charging) Grade() else warning.noting(percent), fill.noting(percent))
    }

    public companion object {
        public const val LOW_AT: Int = 20
        public const val NEARLY_EMPTY_AT: Int = 10
        public const val CLEARS_AT: Int = 30

        /** More than this into the cell is charging, not a meter's noise. */
        public const val CHARGING_MA: Float = 10f
    }
}

public data class BaseStationLine(
    val battery: PinnedRow.Slot,
    val log: PinnedRow.Slot,
    /** Under the line, the worst first. */
    val notes: List<Note>,
) {
    public data class Note(val level: StatusLevel, val text: String)

    public companion object {
        /** @param storage null while the base station has not said. */
        public fun of(
            battery: BaseBatteryWatch,
            logs: Boolean,
            closesInSec: Int?,
            storage: BaseStationStorageStats?,
        ): BaseStationLine {
            val percent = battery.percent?.let { "$it%" } ?: "—"
            val notes = buildList {
                if (battery.level == StatusLevel.STOP) {
                    add(
                        Note(
                            StatusLevel.STOP,
                            "Base station battery nearly empty, $percent. " +
                                "The radio link ends when it runs out: plug in USB power.",
                        ),
                    )
                }
                if (storage != null) {
                    if (!storage.mounted) {
                        add(Note(StatusLevel.CAUTION, NOT_MOUNTED))
                    } else if (storage.fallback) {
                        add(Note(StatusLevel.CAUTION, FALLBACK))
                    }
                }
                if (battery.level == StatusLevel.CAUTION) {
                    add(
                        Note(
                            StatusLevel.CAUTION,
                            "Base station battery low, $percent. Charge it or plug in USB power.",
                        ),
                    )
                }
            }
            return BaseStationLine(
                battery = PinnedRow.Slot(percent, battery.level),
                log = log(logs, closesInSec, storage),
                notes = notes,
            )
        }

        /**
         * It opens its log by itself when it hears a rocket, and closes it after
         * five minutes without one. Only the last of them is counted down here.
         */
        private fun log(logs: Boolean, closesInSec: Int?, storage: BaseStationStorageStats?): PinnedRow.Slot = when {
            storage?.mounted == false -> PinnedRow.Slot("Won't Record", StatusLevel.CAUTION)
            !logs -> PinnedRow.Slot("Log Off")
            closesInSec == null || closesInSec > 60 -> PinnedRow.Slot("Log On")
            else -> PinnedRow.Slot(
                String.format(Locale.ROOT, "Log Ends %d:%02d", closesInSec / 60, closesInSec % 60), StatusLevel.CAUTION,
            )
        }

        /** The Files page says both too. */
        public const val NOT_MOUNTED: String =
            "The base station's storage is not working, so it records nothing. Restart the base station."
        public const val FALLBACK: String =
            "The base station's main storage is not working. Its log has about 2 MB instead of 512 MB. " +
                "Restart the base station before you fly."
    }
}
