package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.Klobuchar
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.formatFixed

/**
 * What the GNSS page says about the receiver, from telemetry: which receiver
 * the flight computer found, the satellites in its fix, what it tracks and
 * how good the fix's geometry is.  The page's Pad Survey below it is the 0xD0
 * frame's, worded by [PadCalReadout.gnss].  Kept out of the composable so the
 * wording can be tested.  iOS twin: GnssReadout, word for word.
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
        rows += Row("In the fix", "${t.numSats}")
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
     * raw-GNSS filter, so the page has no pad survey to show.
     */
    public const val NO_SURVEY_TEXT: String = "This rocket's receiver runs no pad survey."

    // ── Satellites (the 0xD3 records) ───────────────────────────────────

    /**
     * The Satellites card's title: "Satellites", and with a record the ones
     * with a signal: "Satellites · 18 with a signal".  A raw receiver that
     * sends its L5 band gets one card a band, titled by [L1_BAND_TITLE] and
     * [L5_BAND_TITLE] instead.
     */
    public fun satellitesHeader(h: GnssSignalHistory, title: String = SATELLITES_TITLE): String =
        if (h.hasReport) "$title · ${h.trackedNow} with a signal" else title

    public const val SATELLITES_TITLE: String = "Satellites"
    public const val L1_BAND_TITLE: String = "L1 band"
    public const val L5_BAND_TITLE: String = "L5 band"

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

    public const val SATELLITES_FOOTER: String =
        "Each bar is a satellite's C/N0 now, in dB-Hz (full at 55); the faint line behind it is its last minute. " +
            "Beside its name, its angle above the horizon. " +
            "Strongest over the minute first, re-sorted once a minute. The rocket sends these on the ground."

    /** Under the L5 band's bars, when the page shows the two. */
    public const val BANDS_FOOTER: String = SATELLITES_FOOTER +
        " The L1 band: GPS, QZSS and GLONASS L1, Galileo E1, BeiDou B1. " +
        "The L5 band: GPS and QZSS L5, Galileo E5a, BeiDou B2a."

    // ── The phone's ionosphere ([IonosphereSource]), under the rocket's ──────

    public const val PHONE_IONOSPHERE_LABEL: String = "On this phone"

    /** The phone's broadcast set: what it sends each rocket it connects to. */
    public fun phoneIonosphereText(held: Klobuchar?): String =
        if (held == null) "none" else "broadcast set of ${PadCalReadout.date(held.gpsDay)}"

    /** The Download button shows when the phone's set is not today's. */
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
