package com.tinkerbug.tinkerrocket.protocol

import kotlin.math.floor
import kotlin.math.log10
import kotlin.math.pow

/**
 * The bar under a drawing that says how long a length on it is: a round number
 * of the units the user reads (#2157, T08-S6).
 */
public data class ScaleBar(val meters: Double, val label: String) {
    public companion object {
        private const val M_PER_FT = 0.3048
        private const val M_PER_MI = 1609.344

        /** The longest 1, 2 or 5 followed by zeros that is no longer than [maxMeters]. */
        public fun within(maxMeters: Double, imperial: Boolean): ScaleBar {
            val (unit, name) = when {
                imperial && maxMeters >= M_PER_MI -> M_PER_MI to "mi"
                imperial -> M_PER_FT to "ft"
                maxMeters >= 1000 -> 1000.0 to "km"
                else -> 1.0 to "m"
            }
            val n = roundDown(maxMeters / unit)
            return ScaleBar(n * unit, "${if (n < 1) formatFixed(n, 1) else formatFixed(n, 0)} $name")
        }

        private fun roundDown(v: Double): Double {
            if (!(v > 0)) return 1.0
            val base = 10.0.pow(floor(log10(v)))
            val m = v / base
            return base * when {
                m >= 5 -> 5
                m >= 2 -> 2
                else -> 1
            }
        }
    }
}
