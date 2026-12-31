package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.FrequencyScanSample
import java.util.Locale
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.roundToLong

/**
 * What a Frequency Scan means and what to do about it: the card over the chart
 * (#2157 `GAP-U21`). The iOS twin is `ScanAnswer.swift`, with the same words;
 * both are checked against tests_cpp/fixtures/app_behavior/scan_answer.json.
 */
public data class ScanAnswer(
    val warns: Boolean,
    val title: String,
    val detail: String,
    /** The channel to change to; null: nothing to change, or not for the app to say. */
    val moveToMHz: Float?,
    /** The scanned points that stand for a channel, low to high: the bars. */
    val shown: List<FrequencyScanSample>,
    /** A channel is noisy above this. */
    val noisyAboveDbm: Int,
    /**
     * The channels to choose from, low to high. Empty while hopping, where the
     * base station refuses a move and skips the noisy ones by itself, and where
     * the app can't tell which ones it would take.
     */
    val offer: List<FrequencyScanSample> = emptyList(),
) {
    public fun isNoisy(rssiDbm: Int): Boolean = rssiDbm > noisyAboveDbm

    /**
     * The channel the page stands on: the user's pick while it is still on offer
     * or in use, or else the one to change to, or the one in use. A pick that a
     * new region or bandwidth took away falls back.
     */
    public fun picked(pickMHz: Float?, currentMHz: Float?): Float? {
        if (offer.isEmpty()) return null
        if (pickMHz != null) {
            offer.firstOrNull { ScanChannelPick.sameChannel(it.freqMhz, pickMHz) }?.let { return it.freqMhz }
            if (ScanChannelPick.sameChannel(pickMHz, currentMHz)) return currentMHz
        }
        return moveToMHz ?: currentMHz
    }

    public companion object {
        /**
         * So much louder than the middle one of all channels, and a channel is
         * noisy: firmware LORA_NOISE_THRESHOLD_DB, by which the base station
         * leaves channels out of its hopping list.
         */
        public const val NOISY_OVER_MEDIAN_DB: Int = 15

        /** The middle channel this loud: there is no quiet one to go to. */
        public const val LOUD_BAND_DBM: Int = -95

        /** A bar's height in a chart of [CHART_TOP]: taller is noisier. */
        public const val CHART_TOP: Int = 80
        public fun barHeight(rssiDbm: Int): Int = (rssiDbm + 130).coerceIn(2, CHART_TOP)

        private const val ELSEWHERE = "Move the base station away from other transmitters and scan again."

        /**
         * [bwKHz]: null until the base station has reported its settings.
         * [region]: its region ("lrg"), 0 for none yet, null for firmware from
         * before regions. [ownHeard]: a rocket of this base station was sending
         * on this channel when the scan started; [othersHeard]: another network
         * was. Null without a sample.
         */
        public fun of(
            samples: List<FrequencyScanSample>,
            hopping: Boolean,
            bwKHz: Float?,
            region: Int?,
            currentMHz: Float?,
            ownHeard: Boolean,
            othersHeard: Boolean,
        ): ScanAnswer? = when {
            samples.isEmpty() -> null
            bwKHz == null -> noAdvice(
                samples, "The scan is done",
                "The base station has not reported its settings yet, so the app can't say which channel to use.",
            )
            region == LoraRegion.NONE -> noAdvice(
                samples, RegionStatus.OFF,
                "The base station has no region yet. Pick one in Settings › Radio Link › Region, then scan again.",
            )
            hopping -> hoppingAnswer(samples, bwKHz, region)
            region != null && LoraRegion.profile(region) == null -> noAdvice(
                samples, "The scan is done",
                "This app does not know the base station's region, so it can't say which channel to use. Update the app.",
            )
            else -> fixedAnswer(samples, bwKHz, region ?: 0, currentMHz, ownHeard, othersHeard)
        }

        private fun noAdvice(samples: List<FrequencyScanSample>, title: String, why: String) = ScanAnswer(
            warns = true, title = title, detail = why, moveToMHz = null, shown = samples.sortedBy { it.freqMhz },
            noisyAboveDbm = samples.map { it.rssiDbm }.sorted()[samples.size / 2] + NOISY_OVER_MEDIAN_DB,
        )

        // ── Frequency Hopping ───────────────────────────────────────────

        /**
         * Counted as the base station does it (firmware loraSelectChannelSet),
         * in Float like it: each hop channel takes the scan point nearest to
         * it, and is left out when that is much louder than the middle one. So
         * many must stay in use, and if fewer would, only the loudest are left
         * out.
         */
        private fun hoppingAnswer(samples: List<FrequencyScanSample>, bwKHz: Float, region: Int?): ScanAnswer {
            // Firmware from before regions hops over 902 to 928 MHz.
            val profile = LoraRegion.profile(region ?: 1)
            val nearest = profile?.let { hopCenters(it, bwKHz) }.orEmpty().map { nearestIndex(samples, it) }
            val used = nearest.ifEmpty { samples.indices.toList() }
            val levels = used.map { samples[it].rssiDbm }.sorted()
            val median = levels[levels.size / 2]
            var limit = median + NOISY_OVER_MEDIAN_DB
            if (profile != null && nearest.isNotEmpty()) {
                val least = if (bwKHz <= 250f) profile.hopMinChannels else profile.hopMinChannelsWide
                if (least in 1..levels.size && levels.count { it <= limit } < least) limit = levels[least - 1]
            }
            val shown = used.distinct().map { samples[it] }.sortedBy { it.freqMhz }
            fun answer(warns: Boolean, title: String, detail: String) =
                ScanAnswer(warns, title, detail, moveToMHz = null, shown = shown, noisyAboveDbm = limit)
            if (median > LOUD_BAND_DBM) {
                return answer(true, "The whole band is noisy here", "No channel is much quieter than the rest. $ELSEWHERE")
            }
            if (nearest.isEmpty()) {
                return answer(false, "The scan is done", "The radio skips noisy channels by itself. You have nothing to change.")
            }
            return when (val noisy = levels.count { it > limit }) {
                0 -> answer(false, "The band is clear", "No channel is noisy. You have nothing to change.")
                1 -> answer(false, "1 of ${levels.size} channels is noisy", "The radio skips it by itself. You have nothing to change.")
                else -> answer(
                    false, "$noisy of ${levels.size} channels are noisy",
                    "The radio skips them by itself. You have nothing to change.",
                )
            }
        }

        /** Firmware loraChannelMHz, for every channel. */
        public fun hopCenters(p: LoraRegionProfile, bwKHz: Float): List<Float> {
            if (bwKHz <= 0f) return emptyList()
            val bw = bwKHz / 1000f
            val spacing = bw * 1.5f
            return p.hopBands.take(2).flatMap { band ->
                val first = band.loMHz.toFloat() + bw * 0.5f
                val last = band.hiMHz.toFloat() - bw * 0.5f
                if (last <= first) emptyList() else (0..((last - first) / spacing).toInt()).map { first + spacing * it }
            }.take(253)
        }

        private fun nearestIndex(samples: List<FrequencyScanSample>, mhz: Float): Int =
            samples.indices.minByOrNull { abs(samples[it].freqMhz - mhz) }!!

        // ── Fixed Channel ───────────────────────────────────────────────

        private fun fixedAnswer(
            samples: List<FrequencyScanSample>,
            bwKHz: Float,
            region: Int,
            currentMHz: Float?,
            ownHeard: Boolean,
            othersHeard: Boolean,
        ): ScanAnswer {
            val offer = ScanChannelPick.choices(samples, bwKHz, region)
            val shown = offer.ifEmpty { samples.sortedBy { it.freqMhz } }
            val levels = shown.map { it.rssiDbm }.sorted()
            val median = levels[levels.size / 2]
            fun answer(warns: Boolean, title: String, detail: String, moveTo: Float? = null) =
                ScanAnswer(warns, title, detail, moveTo, shown, noisyAboveDbm = median + NOISY_OVER_MEDIAN_DB, offer = offer)
            // It assigns its channels: nothing to change to on the app's word.
            val assigner = LoraRegion.profile(region)?.takeIf { it.keepsChannel }?.name
            fun text(mhz: Float) = "${ScanChannelPick.mhzText(mhz)} MHz"
            val quietest = ScanChannelPick.recommended(samples, bwKHz, region)
                ?: return answer(true, "No channel to choose", ScanChannelPick.noChoice(region))
            // The point next to the channel in use, if the scan went over it.
            val reach = maxOf(bwKHz.toDouble() / 1000, stepMHz(samples)) / 2 + 0.0001
            val atHere = currentMHz?.let { here ->
                samples.minByOrNull { abs(it.freqMhz - here) }
                    ?.takeIf { abs(it.freqMhz.toDouble() - here.toDouble()) <= reach }
            }
            if (currentMHz == null || atHere == null) {
                return answer(
                    false, "${text(quietest.freqMhz)} is the quietest",
                    (
                        currentMHz?.let { "Your channel, ${text(it)}, was not in this scan." }
                            ?: "The base station has not said which channel it is on."
                        ) + (assigner?.let { " $it assigns the channels, so ask there before you change." } ?: ""),
                    moveTo = if (assigner == null) quietest.freqMhz else null,
                )
            }
            val here: Float = currentMHz
            val isNoisy = atHere.rssiDbm > median + NOISY_OVER_MEDIAN_DB
            val apart = bwKHz.toDouble() / 1000 - 0.0001
            val others = offer.filter { abs(it.freqMhz.toDouble() - here.toDouble()) >= apart }
            val best = others.minByOrNull { it.rssiDbm }
            val quietestOne =
                if (best != null && best.rssiDbm > quietest.rssiDbm) "is the quietest other one" else "is the quietest"
            // On a fixed channel the rocket goes on sending during the scan (the
            // base station pauses it only when hopping), so what is loud there
            // may be nothing but the rocket itself.
            if (ownHeard && !othersHeard && (isNoisy || atHere.rssiDbm > LOUD_BAND_DBM)) {
                val rest = others.map { it.rssiDbm }.sorted()
                if (rest.isNotEmpty() && rest[rest.size / 2] > LOUD_BAND_DBM) {
                    return answer(true, "The whole band is noisy here", "No channel is much quieter than the rest. $ELSEWHERE")
                }
                if (best == null || assigner != null) {
                    return answer(
                        true, "${text(here)} is not checked",
                        "Your rocket sends on it, so the scan can judge it only with the rocket off.",
                    )
                }
                return answer(
                    false, "${text(best.freqMhz)} $quietestOne",
                    "Your rocket sends on ${text(here)}, so the scan can judge that channel only with the rocket off.",
                    moveTo = best.freqMhz,
                )
            }
            if (isNoisy || othersHeard) {
                // Heard for sure; the noise may be the rocket's own.
                val what = if (isNoisy && !ownHeard) "is noisy" else "has another network on it"
                if (best == null) {
                    return answer(true, "${text(here)} $what", "There is no other channel to change to here. $ELSEWHERE")
                }
                if (assigner != null) {
                    return answer(
                        true, "${text(here)} $what",
                        "$assigner assigns the channels, so ask there for another one. " +
                            "${text(best.freqMhz)} is the quietest here.",
                    )
                }
                return answer(
                    true, "Move to ${text(best.freqMhz)}",
                    "Your channel, ${text(here)}, $what. ${text(best.freqMhz)} $quietestOne here.",
                    moveTo = best.freqMhz,
                )
            }
            if (median > LOUD_BAND_DBM) {
                return answer(true, "The whole band is noisy here", "No channel is much quieter than ${text(here)}. $ELSEWHERE")
            }
            return answer(false, "Stay on ${text(here)}", "It is quiet here. You have nothing to change.")
        }

        private fun stepMHz(samples: List<FrequencyScanSample>): Double =
            if (samples.size > 1) abs(samples[1].freqMhz.toDouble() - samples[0].freqMhz.toDouble()) else 0.0
    }
}

/**
 * What a scan covers: filled in from the region, and changed under Advanced by
 * who wants to.
 */
public data class ScanRange(
    val startMHz: Double,
    val stopMHz: Double,
    val stepKHz: Double,
    val dwellMs: Double,
) {
    public val channels: Int
        get() = if (stepKHz > 0 && stopMHz > startMHz) {
            (minOf((stopMHz - startMHz) * 1000 / stepKHz, 1e6) + 1e-6).toInt() + 1
        } else 0

    /**
     * What goes to the base station as Stop: half a kHz more, the finest step
     * being one. It counts the channels in Float and cuts off, so a last one
     * that ends right on Stop could fall out.
     */
    public val sentStopMHz: Float get() = (stopMHz + 0.0005).toFloat()

    /** Why the base station would not take it; null: it would. */
    public val problem: String?
        get() = when {
            channels == 0 -> "Stop must be above Start, and Step above 0."
            stepKHz > 65535 -> "Step must be 65535 kHz at most."
            dwellMs !in 5.0..500.0 -> "Dwell must be from 5 to 500 ms."
            channels > MOST_CHANNELS ->
                "That is $channels channels, and a scan takes $MOST_CHANNELS at most. Raise Step."
            else -> null
        }

    /** Beside Advanced: "902.0 to 928.0 MHz". */
    public val text: String get() = "${mhz(startMHz)} to ${mhz(stopMHz)} MHz"

    public companion object {
        /** The most points the base station takes. */
        public const val MOST_CHANNELS: Int = 128
        public val WHOLE_BAND: ScanRange = ScanRange(902.0, 928.0, 500.0, 30.0)

        /**
         * The 16 channels of IREC's band plan (Mode A, 2027), one of which it
         * assigns to a team: 912.6 MHz and every 800 kHz up to 924.6.
         */
        private val IREC = ScanRange(912.6, 924.6, 800.0, 30.0)

        /** Under Advanced: back to what the region gives. */
        public const val USE_REGIONS: String = "Use the Region's Range"

        /**
         * The region's bands from end to end. A wide one in steps of 500 or
         * 250 kHz; in a narrow one, or where the region numbers its channels,
         * on the frequencies that a channel may have, or there would be none to
         * change to.
         */
        public fun of(region: Int?, bwKHz: Float?, hopping: Boolean): ScanRange {
            val p = region?.let { LoraRegion.profile(it) } ?: return WHOLE_BAND
            if (p.keepsChannel) return IREC
            val bands = if (hopping && p.hopBands.isNotEmpty()) p.hopBands else p.fixedBands
            val lo = bands.minOfOrNull { it.loMHz } ?: return WHOLE_BAND
            val hi = bands.maxOf { it.hiMHz }
            val half = (bwKHz?.toDouble() ?: p.rendezvousBwKHz) / 2000
            val start: Double
            val step: Double
            if (p.gridStepMHz > 0) {
                val first = ceil((lo + half - p.gridStartMHz) / p.gridStepMHz - 1e-6)
                start = round4(p.gridStartMHz + maxOf(first, 0.0) * p.gridStepMHz)
                step = (p.gridStepMHz * 1000).roundToLong().toDouble()
            } else if (hi - lo >= 4) {
                return WHOLE_BAND.copy(startMHz = lo, stopMHz = hi, stepKHz = if (hi - lo >= 10) 500.0 else 250.0)
            } else {
                start = round4(lo + half)
                step = 50.0
            }
            val last = round4(hi - half)
            return WHOLE_BAND.copy(startMHz = start, stopMHz = if (last > start) last else hi, stepKHz = step)
        }

        private fun round4(value: Double): Double = (value * 1e4).roundToLong() / 1e4

        /**
         * A number as it is typed, with a point or a comma; 0 for anything that
         * is none or far out of reach.
         */
        public fun number(text: String): Double {
            val v = text.trim().replace(',', '.').toDoubleOrNull() ?: return 0.0
            return if (v.isFinite() && abs(v) < 1e6) v else 0.0
        }

        /** "902.0", "869.525": as few decimals as it takes, and one at least. */
        public fun mhz(value: Double): String {
            var text = String.format(Locale.ROOT, "%.4f", value)
            while (text.endsWith("0") && !text.endsWith(".0")) text = text.dropLast(1)
            return text
        }
    }
}
