package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.Klobuchar
import com.tinkerbug.tinkerrocket.protocol.PadCalStatus
import com.tinkerbug.tinkerrocket.protocol.RawNavStatus
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.formatFixed

/**
 * What the GNSS page says about the receiver, from telemetry: which receiver
 * the flight computer found, the satellites in its fix, what it tracks and
 * how good the fix's geometry is; the satellites' headers; the Navigation
 * Filter card, from the 0xD5 frame ([RawNavStatus]): how GNSS feeds the
 * raw-GNSS filter's state; and the Ionosphere card, from the 0xD0 frame and
 * the phone's set.  Kept out of the
 * composable so the wording can be tested.  iOS twin: GnssReadout, word for
 * word.
 */
public object GnssReadout {

    /** A label and its value, as iOS lists them in the Receiver section. */
    public data class Row(val label: String, val value: String) {
        val text: String get() = "$label: $value"
    }

    /**
     * The Receiver section, top to bottom.  [receiver] is the flight
     * computer's receiver name (the fc_identity readback), null or empty when
     * not known.
     */
    public fun receiverRows(t: TelemetryData, receiver: String?): List<Row> {
        val rows = ArrayList<Row>()
        if (!receiver.isNullOrEmpty()) rows += Row("Receiver", receiver)
        // No count of the satellites in the receiver's own fix: on a raw
        // receiver that fix is not what the rocket navigates on (user 2026-12-20).
        // "gt" comes only while there is no fix, so this row shows only then.
        t.gnssTracking?.let { tr ->
            rows += Row(
                "Tracked",
                if (tr.sats > 0) "${tr.sats}, strongest ${tr.strongestDbHz} dB-Hz" else "0",
            )
        }
        // The firmware zeroes the whole GNSS block without a fix, so GDOP is
        // read only with one.
        val gdop = t.gdop
        if (t.numSats > 0 && gdop != null) rows += Row("GDOP", formatFixed(gdop.toDouble(), 1))
        return rows
    }

    /**
     * Under the Receiver section, on a rocket whose 0xD0 frames say it runs no
     * raw-GNSS filter, so the page has no Navigation Filter card.
     */
    public const val NO_SURVEY_TEXT: String = "This rocket's receiver runs no raw-GNSS filter."

    // ── Navigation Filter (the 0xD5 frame) ───────────────────────────────

    public const val NAV_FILTER_TITLE: String = "Navigation Filter"

    /**
     * What GNSS does to the raw-GNSS filter's state (user 2026-12-20): the
     * last epoch's ranges and Dopplers, fused and refused, and how well they
     * agreed with the state; the position, velocity and heading 1-sigmas GNSS
     * holds it to.  Without an epoch in the last 2 s the epoch's rows say so
     * instead of showing an old one's numbers.
     */
    public fun navFilterRows(s: RawNavStatus): List<Row> {
        if (!s.running) return listOf(Row("Filter", "not running"))
        val rows = ArrayList<Row>()
        if (s.aided) {
            rows += Row("Ranges", countText(s.usedRanges, s.refusedRanges))
            rows += Row("Dopplers", countText(s.usedDopplers, s.refusedDopplers))
            rows += Row("Range residual RMS", s.rangeResidualM?.let { "${formatFixed(it, 2)} m" } ?: "none fused")
            rows += Row(
                "Doppler residual RMS",
                s.dopplerResidualMps?.let { "${formatFixed(it, 3)} m/s" } ?: "none fused",
            )
        } else {
            rows += Row("GNSS", "no epoch in the last 2 s")
        }
        rows += Row("Position", "±${formatFixed(s.positionSigmaM, 2)} m")
        rows += Row("Velocity", "±${formatFixed(s.velocitySigmaMps, 3)} m/s")
        rows += Row("Heading", if (s.headingUnset) "not set yet" else "±${formatFixed(s.headingSigmaDeg, 1)}°")
        return rows
    }

    /** "14 fused, 2 refused"; "14 fused" with none refused. */
    public fun countText(used: Int, refused: Int): String =
        if (refused > 0) "$used fused, $refused refused" else "$used fused"

    public const val NAV_FILTER_FOOTER: String =
        "From the last GNSS epoch: the measurements the filter fused, the ones it refused as outliers, " +
            "and how far the fused ones were from what it expected. ± is the filter's 1-sigma."

    // ── Satellites (the 0xD3 records) ───────────────────────────────────

    /**
     * The Satellites card's title: "Satellites", and with a record the ones
     * with a signal: "Satellites: 18".  A raw receiver that sends its L5 band
     * gets one card a band, titled by [L1_BAND_TITLE] and [L5_BAND_TITLE]
     * instead: "L1 Band: 19 Satellites".
     */
    public fun satellitesHeader(h: GnssSignalHistory, title: String = SATELLITES_TITLE): String {
        if (!h.hasReport) return title
        val n = h.trackedNow
        if (title == SATELLITES_TITLE) return "$title: $n"
        return "$title: $n " + if (n == 1) "Satellite" else "Satellites"
    }

    public const val SATELLITES_TITLE: String = "Satellites"
    public const val L1_BAND_TITLE: String = "L1 Band"
    public const val L5_BAND_TITLE: String = "L5 Band"

    /** Split into the two bands once the rocket sends its L5 band's records. */
    public fun showsBands(l5: GnssSignalHistory): Boolean = l5.hasReport

    /** In the card before there are bars to draw. */
    public fun satellitesWaitingText(hasReport: Boolean): String =
        if (hasReport) "No satellite has a signal." else "No satellite report from the rocket yet."

    /** Under the bars once the records stop: they are greyed, and this says since when. */
    public fun satellitesStaleText(h: GnssSignalHistory, now: Double): String? {
        val at = h.latestAt ?: return null
        if (h.isLive(now)) return null
        return "Last report ${Math.round(now - at)} s ago."
    }

    /** Under the bars: the last card's, when the page shows the two bands. */
    public const val SATELLITES_FOOTER: String = "Bar: C/N0 now, in dB-Hz. Line trace: the last minute of C/N0 history."

    // ── Ionosphere (its own card: the rocket's sets and the phone's) ────────

    public const val IONOSPHERE_TITLE: String = "Ionosphere"

    /**
     * The card's rows: what the rocket's raw-GNSS filter uses, the set the
     * rocket stores (the one a phone sent), and this phone's.
     */
    public fun ionosphereRows(s: PadCalStatus, phone: Klobuchar?): List<Row> = listOf(
        Row("Rocket uses", PadCalReadout.ionosphere(s)),
        Row("Rocket stores", setText(if (s.ionoGpsDay > 0) s.ionoGpsDay else null)),
        Row(PHONE_IONOSPHERE_LABEL, phoneIonosphereText(phone)),
    )

    public const val PHONE_IONOSPHERE_LABEL: String = "This phone has"

    /** The phone's set: what it sends each rocket it connects to. */
    public fun phoneIonosphereText(held: Klobuchar?): String = setText(held?.gpsDay)

    /** A set by its navigation file's date, or "none". */
    public fun setText(gpsDay: Int?): String = if (gpsDay == null) "none" else "set of ${PadCalReadout.date(gpsDay)}"

    /** What the set is and where it comes from, under the card: one line. */
    public const val IONOSPHERE_FOOTER: String =
        "The eight numbers GPS broadcasts for the ionosphere: the receiver decodes them, " +
            "or this phone downloads them from NOAA and sends them."

    /**
     * Whether the phone's set is from before today: offline, the card then
     * says it cannot get today's.  The Download button shows whenever the
     * phone is online.
     */
    public fun ionosphereIsStale(held: Klobuchar?, todayGpsDay: Int): Boolean = (held?.gpsDay ?: 0) < todayGpsDay

    public const val IONOSPHERE_DOWNLOAD_TITLE: String = "Download Ionosphere"
    public const val IONOSPHERE_DOWNLOADING_TEXT: String = "Downloading the ionosphere…"
    public const val IONOSPHERE_OFFLINE_TEXT: String = "No internet: connect to download today's set."

    /** The last Download's result, null before one. */
    public fun ionosphereDownloadText(outcome: IonosphereDownload?, todayGpsDay: Int): String? = when (outcome) {
        null -> null
        is IonosphereDownload.Got ->
            if (outcome.gpsDay >= todayGpsDay) {
                "Downloaded the set of ${PadCalReadout.date(outcome.gpsDay)}. A connected rocket gets it on its own."
            } else {
                "Today's file is not posted yet; this phone has the set of ${PadCalReadout.date(outcome.gpsDay)}."
            }
        IonosphereDownload.Failed -> "The download failed; the phone keeps the set it has."
    }
}
