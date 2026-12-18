package com.tinkerbug.tinkerrocket.session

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
}
