package com.tinkerbug.tinkerrocket.session

/**
 * The color of an age on the map: the rocket's last fix, and the landing
 * prediction made from it (#2157, `T05-S1`). Green under 5 s, yellow under
 * 30 s, red from there.
 *
 * A rocket that spaces its frames out on the ground ([LoraPadPacing]) is not
 * late between them, so its limits move out with the spacing: green until its
 * next frame is overdue, yellow until it counts as lost. Without that the map
 * went red between two frames of a rocket that was answering on time.
 *
 * iOS twin: `AgeGrade.swift`. The cases are in
 * tests_cpp/fixtures/app_behavior/map_plate.json.
 */
public enum class AgeGrade {
    FRESH, AGING, OLD;

    public companion object {
        public const val FRESH_MS: Long = 5_000
        public const val OLD_MS: Long = 30_000

        /** [padGapMs]: the spacing the rocket keeps right now; 0 = the usual rate. */
        public fun of(ageMs: Long, padGapMs: Long = 0): AgeGrade {
            val paced = LoraPadPacing.isPaced(padGapMs)
            val freshMs = if (paced) maxOf(FRESH_MS, LoraPadPacing.staleAfterMs(padGapMs)) else FRESH_MS
            val oldMs = if (paced) LoraPadPacing.lostAfterMs(padGapMs) else OLD_MS
            return when {
                ageMs < freshMs -> FRESH
                ageMs < oldMs -> AGING
                else -> OLD
            }
        }
    }
}
