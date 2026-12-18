package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.GnssConstellation
import com.tinkerbug.tinkerrocket.protocol.GnssSatReport

/**
 * The last minute of the rocket's per-satellite records ([GnssSatReport],
 * 0xD3, about one a second on the ground): each satellite's C/N0 now and its
 * trace over the window, for the GNSS page's bars.  A satellite that leaves
 * the record reads 0 from then on, so its trace shows the drop; it leaves the
 * page once its window holds no signal.  Times are seconds on the session's
 * clock, so tests can feed their own.  Immutable: [add] returns the next one.
 * iOS twin: GnssSignalHistory.
 */
public data class GnssSignalHistory(
    private val tracks: Map<String, Track> = emptyMap(),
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
        /** Oldest first, inside the window. */
        val trace: List<Sample>,
    )

    public data class Track(
        val label: String,
        val constellation: GnssConstellation?,
        val cno: Int,
        val usedInFix: Boolean,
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
                samples = (tr?.samples ?: emptyList()) + Sample(at, s.cnoDbHz),
            )
        }
        // Gone from this record: 0 from here, so the trace shows the drop
        for ((key, tr) in tracks) {
            if (key !in seen) next[key] = tr.copy(cno = 0, usedInFix = false, samples = tr.samples + Sample(at, 0))
        }
        // The window, and a satellite with no signal left in it goes
        val oldest = at - WINDOW_S
        val kept = next.mapValues { (_, tr) -> tr.copy(samples = tr.samples.filter { it.t >= oldest }) }
            .filterValues { tr -> tr.samples.any { it.cno > 0 } }
        return GnssSignalHistory(kept, at, report.numSvs)
    }

    /** Strongest first; equal ones by constellation, then number. */
    val rows: List<Row>
        get() = tracks.map { (key, tr) -> Row(key, tr.label, tr.constellation, tr.cno, tr.usedInFix, tr.samples) }
            .sortedWith(
                compareByDescending<Row> { it.cno }
                    .thenBy { it.constellation?.ordinal ?: Int.MAX_VALUE }
                    .thenBy { it.label },
            )

    /** The constellations on the page, in its fixed order: the legend. */
    val constellations: List<GnssConstellation>
        get() = tracks.values.mapNotNull { it.constellation }.distinct().sortedBy { it.ordinal }

    /** The satellites with a signal in the latest record. */
    val trackedNow: Int get() = tracks.values.count { it.cno > 0 }

    public companion object {
        /** The trace's span, seconds. */
        public const val WINDOW_S: Double = 60.0

        /**
         * No record for this long: the bars are not live (the link dropped,
         * the rocket launched, or its firmware sends none).
         */
        public const val STALE_AFTER_S: Double = 5.0
    }
}
