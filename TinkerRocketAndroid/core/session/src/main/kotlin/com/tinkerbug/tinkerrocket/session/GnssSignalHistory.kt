package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.GnssConstellation
import com.tinkerbug.tinkerrocket.protocol.GnssSatReport

/**
 * The last minute of the rocket's per-satellite records ([GnssSatReport],
 * 0xD3, about one a second on the ground): each satellite's C/N0 now and its
 * trace over the window, for the GNSS page's bars.  A satellite that leaves
 * the record reads 0 from then on, so its trace shows the drop.
 *
 * The order holds for a minute.  Re-sorted on every record, the bars traded
 * places each second as C/N0 wandered by a dB-Hz.  So the rows are ranked
 * once a minute, strongest over the window first; in between a newly tracked
 * satellite joins at the bottom and a lost one keeps its row, and only the
 * next ranking drops a satellite whose window holds no signal.
 *
 * Times are seconds on the session's clock, so tests can feed their own.
 * Immutable: [add] returns the next one.  iOS twin: GnssSignalHistory.
 */
public data class GnssSignalHistory(
    private val tracks: Map<String, Track> = emptyMap(),
    /** The rows' keys in the order shown, and when it was last ranked. */
    private val order: List<String> = emptyList(),
    private val rankedAt: Double? = null,
    val latestAt: Double? = null,
    /** The latest record's satellites in the receiver's table, tracked or not. */
    val latestNumSvs: Int = 0,
) {
    public data class Sample(val t: Double, val cno: Int)

    public data class Row(
        val id: String,
        val label: String,
        val constellation: GnssConstellation?,
        /** Its C/N0 in the latest record, dB-Hz; 0 when it is no longer in it. */
        val cno: Int,
        val usedInFix: Boolean,
        /**
         * Its angle above the horizon, degrees, as the latest record that
         * placed it gave it; null until one has (a raw receiver's satellite
         * before its ephemeris or a receiver position).
         */
        val elevationDeg: Int?,
        /** Oldest first, inside the window. */
        val trace: List<Sample>,
    )

    public data class Track(
        val label: String,
        val constellation: GnssConstellation?,
        val cno: Int,
        val usedInFix: Boolean,
        val elevationDeg: Int?,
        val samples: List<Sample>,
    )

    val hasReport: Boolean get() = latestAt != null

    public fun isLive(now: Double): Boolean {
        val at = latestAt ?: return false
        return now - at <= STALE_AFTER_S
    }

    public fun add(report: GnssSatReport, at: Double): GnssSignalHistory {
        val next = tracks.toMutableMap()
        val seen = HashSet<String>()
        for (s in report.sats) {
            seen += s.key
            val tr = next[s.key]
            next[s.key] = Track(
                label = s.label,
                constellation = s.constellation,
                cno = s.cnoDbHz,
                usedInFix = s.usedInFix,
                elevationDeg = s.elevationDeg ?: tr?.elevationDeg,   // an unplaced record keeps the last place
                samples = (tr?.samples ?: emptyList()) + Sample(at, s.cnoDbHz),
            )
        }
        // Gone from this record: 0 from here, so the trace shows the drop
        for ((key, tr) in tracks) {
            if (key !in seen) next[key] = tr.copy(cno = 0, usedInFix = false, samples = tr.samples + Sample(at, 0))
        }
        // The window
        val oldest = at - WINDOW_S
        val windowed = next.mapValues { (_, tr) -> tr.copy(samples = tr.samples.filter { it.t >= oldest }) }
        val lastRank = rankedAt
        if (lastRank != null && at - lastRank < REORDER_EVERY_S) {
            // Held: a newcomer joins at the bottom, the strongest of several first
            val placed = order.toSet()
            val newcomers = ranked(windowed, windowed.keys.filter { it !in placed })
            return GnssSignalHistory(windowed, order + newcomers, lastRank, at, report.numSvs)
        }
        // Ranked: a satellite with no signal left in its window goes
        val kept = windowed.filterValues { tr -> tr.samples.any { it.cno > 0 } }
        return GnssSignalHistory(kept, ranked(kept, kept.keys), at, at, report.numSvs)
    }

    /** In the held order (see the class's doc). */
    val rows: List<Row>
        get() = order.mapNotNull { key ->
            tracks[key]?.let { tr ->
                Row(key, tr.label, tr.constellation, tr.cno, tr.usedInFix, tr.elevationDeg, tr.samples)
            }
        }

    /** The constellations on the page, in its fixed order: the legend. */
    val constellations: List<GnssConstellation>
        get() = tracks.values.mapNotNull { it.constellation }.distinct().sortedBy { it.ordinal }

    /** The satellites with a signal in the latest record. */
    val trackedNow: Int get() = tracks.values.count { it.cno > 0 }

    public companion object {
        /** The trace's span, seconds. */
        public const val WINDOW_S: Double = 60.0

        /** How long the rows' order holds between rankings, seconds. */
        public const val REORDER_EVERY_S: Double = 60.0

        /**
         * Strongest over the window first (its mean C/N0, the drops' zeros
         * counted); equal ones by constellation, then number.
         */
        private fun ranked(tracks: Map<String, Track>, keys: Collection<String>): List<String> =
            keys.mapNotNull { k -> tracks[k]?.let { k to it } }
                .sortedWith(
                    compareByDescending<Pair<String, Track>> { (_, tr) ->
                        if (tr.samples.isEmpty()) 0.0 else tr.samples.sumOf { it.cno }.toDouble() / tr.samples.size
                    }
                        .thenBy { (_, tr) -> tr.constellation?.ordinal ?: Int.MAX_VALUE }
                        .thenBy { (_, tr) -> tr.label },
                )
                .map { it.first }

        /**
         * No record for this long: the bars are not live (the link dropped,
         * the rocket launched, or its firmware sends none).
         */
        public const val STALE_AFTER_S: Double = 5.0
    }
}
