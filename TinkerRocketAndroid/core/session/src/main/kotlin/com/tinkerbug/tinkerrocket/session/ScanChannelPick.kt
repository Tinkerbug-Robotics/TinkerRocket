package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.FrequencyScanSample
import java.util.Locale
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.roundToLong

/**
 * Which channels from a Frequency Scan may be offered for a Fixed Channel
 * move, which one to recommend, and the words the screen uses for them.
 *
 * Kept free of Android imports so the rules can be tested without a device.
 * The iOS twin is `ScanChannelPick.swift`: same band edges, same tie-break,
 * same text. Change both or neither.
 */
public object ScanChannelPick {

    /**
     * US ISM band edges. The same numbers as `LORA_BAND_LO_MHZ` /
     * `LORA_BAND_HI_MHZ` in RocketComputerTypes.h, which the firmware builds
     * its own channel table from (first centre 902 + BW/2, last 928 − BW/2).
     *
     * Cmd 10 itself is not range-checked by the base station; the rocket
     * refuses only outside its 850–930 MHz matching network, and that refusal
     * shows up as a rollback five seconds later. So the band rule lives here.
     */
    public const val BAND_LO_MHZ: Double = 902.0
    public const val BAND_HI_MHZ: Double = 928.0

    /**
     * Slack for Float rounding. Scan frequencies are built in Float as
     * start + step·i, which can land a few tens of Hz off the exact value;
     * 100 Hz absorbs that and is far below any scan step.
     */
    private const val EDGE_TOLERANCE_MHZ: Double = 0.0001

    /** Two frequencies this close are the same channel (1 kHz). */
    private const val SAME_CHANNEL_TOLERANCE_MHZ: Double = 0.001

    /**
     * Converts dBm into a "noise margin" that grows as a channel gets
     * quieter: margin = REFERENCE_DBM − rssi. −40 dBm is stronger than any
     * real traffic in free air, so the margin stays ≥ 0 in practice.
     */
    public const val REFERENCE_DBM: Int = -40

    /** At or above this margin a channel counts as comfortable (rssi ≤ −110 dBm). */
    public const val QUIET_MARGIN_DB: Int = 70

    public fun marginDb(rssiDbm: Int): Int = REFERENCE_DBM - rssiDbm

    // ── Which channels are on offer ─────────────────────────────────────

    /**
     * Centre frequencies whose whole bandwidth stays inside the band:
     * 902 + BW/2 … 928 − BW/2 (at BW250, 902.125 … 927.875). Null when the
     * bandwidth is unknown or cannot fit at all.
     */
    public fun centerRange(bwKHz: Float): ClosedFloatingPointRange<Double>? {
        val bw = bwKHz.toDouble()
        if (!bw.isFinite() || bw <= 0.0) return null
        val half = bw / 2000.0
        val lo = BAND_LO_MHZ + half
        val hi = BAND_HI_MHZ - half
        if (lo > hi) return null
        return lo..hi
    }

    /**
     * Whether a channel centred here may be offered.
     *
     * With a LoRa region in force ([region], the base station's "lrg"), the
     * region's own bands, bandwidth and channel grid decide
     * ([LoraRegion.channelAllowed], the same rule the firmware runs). With no
     * region (0: firmware from before regions, or a base station that has none
     * yet) this keeps the 902–928 MHz rule it always had; a base station with
     * no region does not transmit, so a move it cannot make anyway is the only
     * thing that rule can offer.
     */
    public fun fitsBand(freqMHz: Float, bwKHz: Float, region: Int = 0): Boolean {
        LoraRegion.profile(region)?.let {
            return LoraRegion.channelAllowed(it, freqMHz.toDouble(), bwKHz.toDouble())
        }
        val f = freqMHz.toDouble()
        val r = centerRange(bwKHz) ?: return false
        if (!f.isFinite()) return false
        return f >= r.start - EDGE_TOLERANCE_MHZ && f <= r.endInclusive + EDGE_TOLERANCE_MHZ
    }

    /** The scanned channels that may be picked, low to high. */
    public fun choices(
        samples: List<FrequencyScanSample>,
        bwKHz: Float,
        region: Int = 0,
    ): List<FrequencyScanSample> =
        samples.filter { fitsBand(it.freqMhz, bwKHz, region) }.sortedBy { it.freqMhz }

    /** The quietest channel on offer; on a tie, the lowest frequency. */
    public fun recommended(
        samples: List<FrequencyScanSample>,
        bwKHz: Float,
        region: Int = 0,
    ): FrequencyScanSample? =
        quietest(choices(samples, bwKHz, region))

    /**
     * What the screen acts on: the user's pick while it is still on offer,
     * otherwise the recommendation. A pick that a new scan or a bandwidth
     * change has taken off the list falls back rather than going stale.
     */
    public fun resolve(
        pickMHz: Float?,
        samples: List<FrequencyScanSample>,
        bwKHz: Float,
        region: Int = 0,
    ): FrequencyScanSample? {
        val offer = choices(samples, bwKHz, region)
        if (pickMHz != null) {
            offer.firstOrNull { sameChannel(it.freqMhz, pickMHz) }?.let { return it }
        }
        return quietest(offer)
    }

    /** The channel on offer nearest a frequency, for a tap on the chart. */
    public fun nearest(toMHz: Double, offer: List<FrequencyScanSample>): FrequencyScanSample? =
        offer.minByOrNull { abs(it.freqMhz.toDouble() - toMHz) }

    public fun sameChannel(a: Float, b: Float?): Boolean =
        b != null && abs(a.toDouble() - b.toDouble()) < SAME_CHANNEL_TOLERANCE_MHZ

    /**
     * `minByOrNull` keeps the first of equal elements, so on a sorted list a
     * tie goes to the lower frequency (Swift's `min(by:)` does the same).
     */
    private fun quietest(offer: List<FrequencyScanSample>): FrequencyScanSample? =
        offer.minByOrNull { it.rssiDbm }

    // ── Words ───────────────────────────────────────────────────────────

    /** "915.00", or "902.125" when the channel needs the third decimal. */
    public fun mhzText(freqMHz: Float): String {
        val centi = freqMHz.toDouble() * 100.0
        return if (abs(centi - centi.roundToLong().toDouble()) > 0.01) {
            String.format(Locale.ROOT, "%.3f", freqMHz.toDouble())
        } else {
            String.format(Locale.ROOT, "%.2f", freqMHz.toDouble())
        }
    }

    /** One line per channel in the list: "915.00 MHz · 82 dB · Recommended". */
    public fun rowText(freqMHz: Float, rssiDbm: Int, isRecommended: Boolean, isCurrent: Boolean): String {
        val parts = mutableListOf("${mhzText(freqMHz)} MHz", "${marginDb(rssiDbm)} dB")
        if (isRecommended) parts += "Recommended"
        if (isCurrent) parts += "Current"
        return parts.joinToString(" · ")
    }

    public fun applyLabel(freqMHz: Float): String = "Apply ${mhzText(freqMHz)} MHz to Rocket + Base"

    public const val CONFIRM_TITLE: String = "Switch frequency?"

    public fun confirmMessage(freqMHz: Float): String =
        "The rocket and base station switch to ${mhzText(freqMHz)} MHz. " +
            "Both roll back if the rocket doesn't join."

    public fun applyingText(freqMHz: Float): String = "Applying ${mhzText(freqMHz)} MHz…"

    public const val ALREADY_ON_CHANNEL: String = "The link is already on this channel."

    public const val APPLY_HELP: String =
        "Moves every tracked rocket and the base station to this channel. " +
            "Rolls back if a rocket doesn't follow."

    public fun bandNote(bwKHz: Float, region: Int = 0): String {
        LoraRegion.profile(region)?.let { return LoraRegionText.scanBandNote(bwText(bwKHz), it.name) }
        return "Only channels whose full ${bwText(bwKHz)} kHz bandwidth stays inside 902–928 MHz are listed."
    }

    public const val NO_CHOICE: String =
        "No channel in this scan fits inside 902–928 MHz at the current bandwidth. Scan 902–928 MHz."

    /** [NO_CHOICE], or its region twin naming the region's bands. */
    public fun noChoice(region: Int): String {
        val p = LoraRegion.profile(region) ?: return NO_CHOICE
        val span = LoraRegion.fixedSpan(p) ?: return NO_CHOICE
        return LoraRegionText.scanNoChoice(p.name, span.first, span.second)
    }

    // ── A typed frequency (the base station's settings, user 2026-12-28) ──

    /**
     * "918.2", or "918,2" where the keyboard has a comma. To whole kHz, as the
     * boards report it. Null: not a frequency.
     */
    public fun parseMHz(text: String): Float? {
        val v = text.trim().replace(',', '.').toDoubleOrNull() ?: return null
        if (!v.isFinite() || v <= 0.0 || v >= 10_000.0) return null
        return ((v * 1000).roundToLong() / 1000.0).toFloat()
    }

    /**
     * Where a channel's centre may be: each band of the region less half the
     * bandwidth on either side, to the whole kHz inside it. Empty where the
     * bandwidth is not allowed.
     */
    public fun centerRanges(bwKHz: Float, region: Int): List<ClosedFloatingPointRange<Double>> {
        fun inside(lo: Double, hi: Double): ClosedFloatingPointRange<Double>? {
            val first = ceil(lo * 1000 - 0.001) / 1000
            val last = floor(hi * 1000 + 0.001) / 1000
            return if (first <= last) first..last else null
        }
        val p = LoraRegion.profile(region)
            ?: return listOfNotNull(centerRange(bwKHz)?.let { inside(it.start, it.endInclusive) })
        val bw = bwKHz.toDouble()
        if (!bw.isFinite() || bw <= 0.0 || bw > p.maxBwKHz + 0.5 || bw < p.minBwKHz - 0.5) return emptyList()
        return p.fixedBands.mapNotNull { inside(it.loMHz + bw / 2000.0, it.hiMHz - bw / 2000.0) }
    }

    /** Under the field: "Frequencies for IREC at 500 kHz: 902.25–911.75, … MHz." */
    public fun entryNote(bwKHz: Float, region: Int): String {
        val p = LoraRegion.profile(region)
        val place = p?.let { "for ${it.name} " } ?: ""
        val ranges = centerRanges(bwKHz, region)
        if (ranges.isEmpty()) return "No frequency ${place}fits at ${bwText(bwKHz)} kHz."
        val list = ranges.joinToString(", ") {
            "${LoraRegionText.mhz(it.start)}–${LoraRegionText.mhz(it.endInclusive)}"
        }
        val grid = if (p != null && p.gridStepMHz > 0) {
            ", every ${(p.gridStepMHz * 1000).roundToLong()} kHz from ${LoraRegionText.mhz(p.gridStartMHz)} MHz"
        } else {
            ""
        }
        return "Frequencies ${place}at ${bwText(bwKHz)} kHz: $list MHz$grid."
    }

    /** Why the typed frequency can't be used; null: it can. */
    public fun entryProblem(text: String, bwKHz: Float, region: Int, currentMHz: Float?): String? {
        val f = parseMHz(text) ?: return "Enter a frequency in MHz, such as 915.5."
        if (sameChannel(f, currentMHz)) return ALREADY_ON_CHANNEL
        if (fitsBand(f, bwKHz, region)) return null
        return "${mhzText(f)} MHz can’t be used ${LoraRegion.profile(region)?.let { "in ${it.name}" } ?: "here"}."
    }

    public fun switchLabel(freqMHz: Float): String = "Switch to ${mhzText(freqMHz)} MHz"

    public const val SWITCH_HELP: String =
        "The rocket and base station switch together. Both go back if the rocket doesn’t follow."

    /**
     * The base station's transaction ended without the move, or it never
     * started one. [currentMHz] is what it reports it is on.
     */
    public fun notSwitched(currentMHz: Float?): String {
        val still = currentMHz?.let { "still on ${mhzText(it)} MHz" } ?: "the frequency is the same as before"
        return "Not switched: $still. Check that the rocket is on and in range, then try again."
    }

    /** "250", or "62.5" for a fractional bandwidth. */
    private fun bwText(bwKHz: Float): String {
        val d = bwKHz.toDouble()
        return if (d == Math.rint(d)) String.format(Locale.ROOT, "%.0f", d)
        else String.format(Locale.ROOT, "%.1f", d)
    }
}
