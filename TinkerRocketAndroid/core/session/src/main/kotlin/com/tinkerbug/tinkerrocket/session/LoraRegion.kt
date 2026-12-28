package com.tinkerbug.tinkerrocket.session

import java.util.Base64
import java.util.Locale
import kotlin.math.abs
import kotlin.math.floor

/**
 * LoRa band by region: the logic beside the generated table
 * ([LoraRegionTable], from tools/lora_regions/regions.json). The firmware runs
 * the same rules from LoraRegion.h; the iOS twin is `LoraRegion.swift`.
 * Change all three or none.
 *
 * Offline only. The phone's location is looked up here, against the grid
 * compiled into the app, and only the one-byte region code ever leaves the
 * phone (BLE cmd 86).
 */
public object LoraRegion {

    /** No region: sea, a country outside the table, or nothing known yet. */
    public const val NONE: Int = 0x00

    /** A grid cell where two regions with different link settings meet. */
    public const val BORDER: Int = 0xFF

    /**
     * Where the region in force came from ("lrs"). On a base station, [FIX]
     * means the rocket reported it in its slow frames.
     */
    public enum class Source(public val wire: Int) {
        NONE(0), SAVED(1), PHONE(2), FIX(3), OVERRIDE(4);

        public companion object {
            public fun fromWire(v: Int?): Source? = entries.firstOrNull { it.wire == v }
        }
    }

    // ── Table ───────────────────────────────────────────────────────────

    public fun profile(code: Int): LoraRegionProfile? {
        if (code < 1 || code > LoraRegionTable.profiles.size) return null
        val p = LoraRegionTable.profiles[code - 1]
        return if (p.code == code) p else LoraRegionTable.profiles.firstOrNull { it.code == code }
    }

    public fun name(code: Int): String? = profile(code)?.name

    /** Automatic first, then every region in table order: the picker's list. */
    public val pickerCodes: List<Int> get() = listOf(NONE) + LoraRegionTable.profiles.map { it.code }

    // ── Grid ────────────────────────────────────────────────────────────

    /** The compiled-in grid, decoded once. The MIME decoder skips the line breaks. */
    public val grid: ByteArray by lazy {
        runCatching {
            Base64.getMimeDecoder().decode(LoraRegionTable.gridBase64Parts.joinToString(""))
        }.getOrDefault(ByteArray(0))
    }

    /** Region code of the cell holding (lat, lon) in the compiled-in grid. */
    public fun lookup(lat: Double, lon: Double): Int = lookup(grid, lat, lon)

    /**
     * Region code of the cell holding (lat, lon): 0 none, 1..N, or [BORDER].
     * A literal port of `loraRegionGridLookup` (and of `decode_cell` in
     * tools/gen_lora_regions.py, the reference). Bounds-checked throughout: a
     * malformed grid answers "no region", never "some region".
     */
    public fun lookup(g: ByteArray, lat: Double, lon: Double): Int {
        val len = g.size
        if (len < 16) return NONE
        fun u8(i: Int): Int = g[i].toInt() and 0xFF
        if (u8(0) != 0x4C || u8(1) != 0x52 || u8(2) != 0x47 || u8(3) != 0x31) return NONE  // "LRG1"
        if (!(lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0)) return NONE   // also NaN
        val k = u8(4)
        val rows = u8(6) or (u8(7) shl 8)
        val cols = u8(8) or (u8(9) shl 8)
        if (k == 0 || rows == 0 || cols == 0) return NONE
        val base = 16 + 4 * rows
        if (base > len) return NONE

        var r = floor((90.0 - lat) * k).toInt()
        if (r < 0) r = 0
        if (r >= rows) r = rows - 1
        var c = floor((lon + 180.0) * k).toInt() % cols
        if (c < 0) c += cols

        val o = 16 + 4 * r
        val off = u8(o).toLong() or (u8(o + 1).toLong() shl 8) or
            (u8(o + 2).toLong() shl 16) or (u8(o + 3).toLong() shl 24)
        if (off > len.toLong()) return NONE
        var pos = base + off.toInt()
        var acc = 0L
        while (pos in 0 until len) {
            val v = u8(pos)
            pos += 1
            var n = 0L
            var shift = 0
            while (true) {
                if (pos >= len || shift > 28) return NONE
                val b = u8(pos)
                pos += 1
                n = n or ((b and 0x7F).toLong() shl shift)
                shift += 7
                if (b and 0x80 == 0) break
            }
            acc += n
            if (c < acc) return v
            if (acc >= cols) break
        }
        return NONE
    }

    /**
     * What the app sends as the phone's region (cmd 86): a border cell is sent
     * as "unknown" (0), so the device keeps what it has.
     */
    public fun phoneRegion(lat: Double, lon: Double): Int {
        val r = lookup(lat, lon)
        return if (r == BORDER) NONE else r
    }

    // ── Channels and power ──────────────────────────────────────────────

    /** Slack on band edges and grid points for float rounding (100 Hz). */
    public const val EDGE_SLACK_MHZ: Double = 0.0001

    /**
     * May a fixed channel centred at [freqMHz], [bwKHz] wide, be used in this
     * region? A port of `loraRegionChannelAllowed`: the whole channel inside one
     * of the region's fixed bands, a bandwidth the region allows, and on the
     * region's channel grid where it has one (Japan, Korea). NaN, zero,
     * negative and no region are all refused.
     */
    public fun channelAllowed(p: LoraRegionProfile?, freqMHz: Double, bwKHz: Double): Boolean {
        if (p == null) return false
        if (!(bwKHz > 0.0 && freqMHz > 0.0 && bwKHz.isFinite() && freqMHz.isFinite())) return false
        if (bwKHz > p.maxBwKHz + 0.5) return false
        if (bwKHz < p.minBwKHz - 0.5) return false // IREC: 500 kHz only
        val half = bwKHz / 2000.0
        var inside = false
        for (band in p.fixedBands) {
            val lo = band.loMHz + half
            val hi = band.hiMHz - half
            if (lo > hi + EDGE_SLACK_MHZ) continue
            if (freqMHz >= lo - EDGE_SLACK_MHZ && freqMHz <= hi + EDGE_SLACK_MHZ) inside = true
        }
        if (!inside) return false
        if (p.gridStepMHz > 0.0) {
            val steps = (freqMHz - p.gridStartMHz) / p.gridStepMHz
            val near = floor(steps + 0.5)
            if (near < 0.0) return false
            if (abs(steps - near) * p.gridStepMHz > 0.001) return false   // 1 kHz
        }
        return true
    }

    public fun channelAllowed(code: Int, freqMHz: Float, bwKHz: Float): Boolean =
        channelAllowed(profile(code), freqMHz.toDouble(), bwKHz.toDouble())

    /**
     * The region's power limit, conducted dBm, for the link mode in use. The
     * device reports the same figure as "lrl"; this is for a pick not yet sent.
     */
    public fun limitDbm(p: LoraRegionProfile?, hopping: Boolean): Int? {
        if (p == null) return null
        return if (hopping && p.hopBands.isNotEmpty()) p.hopLimitDbm else p.fixedLimitDbm
    }

    /**
     * Would switching to Frequency Hopping raise the limit? Only for a region
     * with a hopping profile, from Fixed Channel, where the hop figure is higher.
     */
    public fun hoppingRaisesLimit(p: LoraRegionProfile, hopping: Boolean, bwKHz: Double? = null): Boolean {
        if (hopping || p.hopBands.isEmpty() || p.hopLimitDbm <= p.fixedLimitDbm) return false
        if (bwKHz == null) return true
        // #2021: only if some bandwidth hops there; [hopBandwidthNeeded] names it.
        return hopsAt(p, bwKHz) || hopBandwidthKHz(p) != null
    }

    /**
     * Hopping in a region whose one-channel limit is under this radio's lowest
     * setting (Mexico, Argentina): what still goes on one channel (READY
     * frames, start-of-hopping frames, scan pauses) goes above it (#2025). The
     * boards report "lra" for the hopping figure only. iOS
     * `LoraRegion.oneChannelAboveLimit`.
     */
    public fun oneChannelAboveLimit(p: LoraRegionProfile, hopping: Boolean): Boolean =
        hopping && p.hopBands.isNotEmpty() && p.fixedLimitDbm < LoraRegionTable.MODULE_MIN_DBM

    /**
     * #2031: a phone fix good enough to name the country: within 10 km (an
     * approximate location still is) and under 10 minutes old, so a cached fix
     * from a trip abroad never sets the region. iOS
     * `LocationManager.regionFixUsable`.
     */
    public const val PHONE_FIX_MAX_ACCURACY_M: Double = 10_000.0
    public const val PHONE_FIX_MAX_AGE_S: Double = 600.0
    public fun phoneFixUsable(accuracyM: Double?, ageS: Double?): Boolean =
        accuracyM != null && accuracyM >= 0.0 && accuracyM <= PHONE_FIX_MAX_ACCURACY_M &&
            ageS != null && ageS <= PHONE_FIX_MAX_AGE_S

    // Hopping availability (#2021, #2024). iOS twin: the same in LoraRegion.swift.

    /**
     * Channels the region's hop bands hold at a bandwidth: firmware
     * loraChannelsInBand + loraChannelCount, in Float as the firmware does, so
     * a band edge rounds the same way.
     */
    public fun hopChannelCount(p: LoraRegionProfile, bwKHz: Double): Int {
        if (bwKHz <= 0.0) return 0
        val bwMHz = bwKHz.toFloat() / 1000f
        val spacing = bwMHz * 1.5f
        var n = 0
        for (b in p.hopBands.take(2)) {
            val minF = b.loMHz.toFloat() + bwMHz * 0.5f
            val maxF = b.hiMHz.toFloat() - bwMHz * 0.5f
            if (maxF <= minF) continue
            n += ((maxF - minF) / spacing).toInt() + 1
        }
        return minOf(n, 253)
    }

    /** Does the region hop at this bandwidth: enough channels for its floor? */
    public fun hopsAt(p: LoraRegionProfile, bwKHz: Double): Boolean {
        if (p.hopBands.isEmpty() || bwKHz > p.maxBwKHz + 0.5) return false
        val n = hopChannelCount(p, bwKHz)
        return n > 0 && n >= (if (bwKHz <= 250.0) p.hopMinChannels else p.hopMinChannelsWide)
    }

    /** The widest of 500, 250 and 125 kHz at which the region hops; null where it never does. */
    public fun hopBandwidthKHz(p: LoraRegionProfile): Int? =
        listOf(500, 250, 125).firstOrNull { hopsAt(p, it.toDouble()) }

    /**
     * The bandwidth to set before hopping can start (Argentina at 250 kHz:
     * 125), or null when hopping works at [bwKHz] or nowhere in the region.
     */
    public fun hopBandwidthNeeded(p: LoraRegionProfile, bwKHz: Double): Int? =
        if (hopsAt(p, bwKHz)) null else hopBandwidthKHz(p)

    /** Why a board reports hopping unavailable ("lhdw" 0). */
    public sealed interface HopUnavailable {
        public data object Region : HopUnavailable
        public data class Bandwidth(val kHz: Int) : HopUnavailable
        public data object Modulation : HopUnavailable
    }

    public fun hopUnavailable(p: LoraRegionProfile?, bwKHz: Double?): HopUnavailable {
        if (p == null) return HopUnavailable.Modulation
        if (p.hopBands.isEmpty()) return HopUnavailable.Region
        if (bwKHz == null) return HopUnavailable.Modulation
        if (!hopsAt(p, bwKHz)) {
            return hopBandwidthKHz(p)?.let { HopUnavailable.Bandwidth(it) } ?: HopUnavailable.Region
        }
        return HopUnavailable.Modulation
    }

    /**
     * Is a power pick above the limit? While the pick is the power the device
     * reports, the device's own answer ("lra") decides; a pick not yet sent is
     * compared with the limit here.
     */
    public fun powerAboveLimit(pickDbm: Int, reportedDbm: Int?, reportedAbove: Boolean?, limitDbm: Int): Boolean {
        if (pickDbm == reportedDbm && reportedAbove != null) return reportedAbove
        return pickDbm > limitDbm
    }

    /**
     * The power a link mode starts at on every power-on: the region's limit
     * for that mode, within this radio's range (firmware
     * loraRegionDefaultTxDbm). A region with no hopping profile uses its
     * fixed figure either way. iOS `LoraRegion.startDbm`.
     */
    public fun startDbm(p: LoraRegionProfile, hopping: Boolean): Int =
        if (hopping && p.hopBands.isNotEmpty()) p.hopDefaultDbm else p.fixedDefaultDbm

    /**
     * The power a board reports for the link mode on screen (decided
     * 2026-12-11): hopping, its hopping power ("lhp", cmd 18); Fixed Channel,
     * "lpw" (cmd 10). Firmware from before the hopping power reports no "lhp"
     * and hops at "lpw".
     */
    public fun reportedPowerDbm(txPowerDbm: Int?, hopTxPowerDbm: Int?, hopping: Boolean): Int? =
        if (hopping) hopTxPowerDbm ?: txPowerDbm else txPowerDbm

    /** The lowest and highest edge of a region's fixed bands, for "scan here". */
    public fun fixedSpan(p: LoraRegionProfile): Pair<Double, Double>? {
        val lo = p.fixedBands.minOfOrNull { it.loMHz } ?: return null
        val hi = p.fixedBands.maxOfOrNull { it.hiMHz } ?: return null
        return lo to hi
    }

    /**
     * The byte cmd 85 (override; 0 = Automatic) and cmd 86 (the phone's
     * region) carry. A code the table doesn't know goes as 0.
     */
    public fun commandCode(code: Int): Int = if (code == NONE || profile(code) != null) code else NONE
}

/**
 * An override picked on one board's settings, sent to that board and then to
 * every other connected board (lora-region-ble-protocol.md, "Order and
 * reach"). The relay a base station makes cannot reach a rocket when neither
 * end had a region (the rocket listens on 915.0 MHz, the base station moves to
 * the new region's rendezvous), so a rocket on its own BLE link always gets
 * its 85 over that link too. iOS `BLEDevice.sendLoRaRegionOverride(_:first:others:)`.
 */
public object LoraRegionOverride {
    public fun send(code: Int, first: DeviceSession, others: List<DeviceSession>) {
        first.sendLoraRegionOverride(code)
        others.filter { it !== first && it.isConnected.value }.forEach { it.sendLoraRegionOverride(code) }
    }
}

/**
 * Every user-facing string the LoRa region feature adds, in one place so the
 * wording can be reviewed as a set. The iOS twin is `LoraRegionText` in
 * LoraRegion.swift: same words. No regulatory claims: the app reports the
 * region's figures and says how to stay within them, nothing more.
 */
public object LoraRegionText {

    public const val SECTION_TITLE: String = "LoRa Region"
    public const val PICKER_LABEL: String = "Region"
    public const val AUTOMATIC: String = "Automatic"

    public const val ROW_IN_USE: String = "In use"
    public const val ROW_AIRTIME: String = "Airtime used"

    public const val NONE_IN_USE: String = "None"

    public fun optionName(code: Int): String =
        if (code == LoraRegion.NONE) AUTOMATIC else (LoraRegion.name(code) ?: "Region $code")

    // The limits of the region in use (user 2026-12-27: listed in place of
    // which fix or phone set the region).
    public const val ROW_BAND: String = "Band"
    public const val ROW_BANDWIDTH: String = "Bandwidth"
    public const val ROW_CHANNELS: String = "Channels"
    public const val ROW_POWER: String = "Power"
    public const val ROW_AIRTIME_LIMIT: String = "Airtime"
    public const val ROW_LONGEST_SEND: String = "Longest send"
    public const val ROW_LISTEN_FIRST: String = "Listen before talk"
    public const val ONE_CHANNEL: String = "one channel"
    public const val HOPPING: String = "hopping"
    public const val REQUIRED: String = "Required"

    /** One line of a region's limits: what is limited, and to what. */
    public data class Limit(val label: String, val value: String)

    /**
     * What the region limits, in the order the section lists it: the band,
     * the bandwidth and the power always, the rest only where the region has
     * such a limit. Where the figure for hopping differs from the one for a
     * single channel there is a line for each ("Power, one channel", "Power,
     * hopping"); a region that never hops ([LoraRegion.hopBandwidthKHz]) has
     * the one line. The figures are the table's, the ones the boards run by,
     * except the power: a region may allow more than the radio can send
     * ([LoraRegionTable.MODULE_MAX_DBM]), and the row never shows more than
     * that (user, 2026-12-27).
     * [dutyPermille] is the board's own airtime figure ("lrd") where it
     * reports one. iOS `LoraRegionText.limits`: same words.
     *
     * [hopping]: the base station's Channel group, which has the link mode
     * beside them. Only that mode's figures, and not the power, which has a
     * group of its own (user 2026-12-28).
     */
    public fun limits(p: LoraRegionProfile, dutyPermille: Int? = null, hopping: Boolean? = null): List<Limit> {
        val hopBw = LoraRegion.hopBandwidthKHz(p)
        val rows = mutableListOf<Limit>()
        fun add(label: String, one: String, hop: String?) {
            if (hopping != null) {
                rows += Limit(label, if (hopping) hop ?: one else one)
            } else if (hop != null && hop != one) {
                rows += Limit("$label, $ONE_CHANNEL", one)
                rows += Limit("$label, $HOPPING", hop)
            } else {
                rows += Limit(label, one)
            }
        }
        add(ROW_BAND, bandsText(p.fixedBands), hopBw?.let { bandsText(p.hopBands) })
        // IREC allows one bandwidth only: "500 kHz", not "Up to 500 kHz".
        add(
            ROW_BANDWIDTH,
            if (p.minBwKHz >= p.maxBwKHz) "${p.maxBwKHz} kHz" else "Up to ${p.maxBwKHz} kHz",
            hopBw?.let { "Up to $it kHz" },
        )
        if (p.gridStepMHz > 0) {
            val stepKHz = Math.round(p.gridStepMHz * 1000).toInt()
            rows += Limit(ROW_CHANNELS, "Every $stepKHz kHz from ${mhz(p.gridStartMHz)} MHz")
        }
        fun power(limitDbm: Int) = "Up to ${minOf(limitDbm, LoraRegionTable.MODULE_MAX_DBM)} dBm"
        if (hopping == null) add(ROW_POWER, power(p.fixedLimitDbm), hopBw?.let { power(p.hopLimitDbm) })
        val duty = dutyPermille ?: p.dutyPermille
        if (duty > 0) rows += Limit(ROW_AIRTIME_LIMIT, "Up to ${percentText(duty)} of each hour")
        if (p.maxSendMs > 0) rows += Limit(ROW_LONGEST_SEND, durationText(p.maxSendMs))
        if (p.lbtSenseMs > 0) rows += Limit(ROW_LISTEN_FIRST, REQUIRED)
        return rows
    }

    /** "902–928 MHz"; two bands: "902–907.5, 915–928 MHz". */
    public fun bandsText(bands: List<LoraBandEdge>): String =
        bands.joinToString(", ") { "${mhz(it.loMHz)}–${mhz(it.hiMHz)}" } + " MHz"

    /** "200 ms", "4 s". */
    public fun durationText(ms: Int): String =
        if (ms >= 1000 && ms % 1000 == 0) "${ms / 1000} s" else "$ms ms"

    /** IREC: the channel this board starts on, the saved one or the region's own. */
    public const val ROW_STARTS_ON: String = "Starts on"
    public fun startsOn(p: LoraRegionProfile, keptMHz: Double?): String = "${mhz(keptMHz ?: p.rendezvousMHz)} MHz"
    public fun startsOnNote(p: LoraRegionProfile, keptMHz: Double?): String =
        if (keptMHz == null) {
            "Change the frequency in the base station’s settings. Once it hears the rocket there, both start on " +
                "that channel."
        } else {
            "This board keeps its channel when it is switched off. " +
                "To go back to ${mhz(p.rendezvousMHz)} MHz, pick Automatic, then ${p.name}."
        }

    public const val FOOTER: String =
        "Automatic picks the region by location. The limits are those of the region in use."

    // The base station's settings: its radio in two groups under the network
    // (user 2026-12-28), "Channel" and "Power".
    public const val CHANNEL_TITLE: String = "Channel"
    public const val CHANNEL_FOOTER: String =
        "Automatic picks the region by location. Changes here move the base station and the rocket together."
    public const val ROW_LINK_MODE: String = "Link Mode"
    public const val ROW_FREQUENCY: String = "Frequency"
    /** In place of a frequency while the link hops. */
    public const val FREQUENCY_HOPPING: String = "Hopping"
    /** IREC, under "Starts on" there: both boards keep the channel. */
    public const val STARTS_ON_BOTH: String =
        "The base station and the rocket start on the last frequency they used together."
    public const val POWER_TITLE: String = "Power"
    public const val ROW_TRANSMIT_POWER: String = "Transmit Power"
    public const val ROW_REGION_LIMIT: String = "Region Limit"
    /**
     * The region's limit for the link mode on screen, and never more than the
     * radio can send, as in [limits].
     */
    public fun regionLimit(p: LoraRegionProfile, hopping: Boolean): String? =
        LoraRegion.limitDbm(p, hopping)?.let { "${minOf(it, LoraRegionTable.MODULE_MAX_DBM)} dBm" }

    /** lrg == 0: the device keeps its transmitter off. */
    public const val TRANSMITTER_OFF: String =
        "LoRa transmit is off until a region is set. Wait for the rocket’s GNSS fix, allow location " +
            "for this app, or pick a region."

    /**
     * Power above the region's limit for the link mode in use. [hopHelps]:
     * Frequency Hopping has a higher limit there ([LoraRegion.hoppingRaisesLimit]).
     */
    public fun aboveLimit(
        regionName: String,
        limitDbm: Int,
        hopHelps: Boolean,
        hopBandwidthKHz: Int? = null,
    ): String {
        // #2021: where hopping needs another bandwidth first, say so.
        val hop = hopBandwidthKHz?.let { "set the bandwidth to $it kHz and switch Link Mode to Frequency Hopping" }
            ?: "switch Link Mode to Frequency Hopping"
        if (limitDbm < LoraRegionTable.MODULE_MIN_DBM) {
            val lead = "The $regionName limit is $limitDbm dBm, below this radio’s lowest setting of " +
                "${LoraRegionTable.MODULE_MIN_DBM} dBm."
            return if (hopHelps) "$lead ${hop.replaceFirstChar { it.uppercase() }} to get under it." else lead
        }
        val lead = "This is above the $regionName limit of $limitDbm dBm. Lower the power to $limitDbm dBm or less"
        return if (hopHelps) "$lead, or $hop." else "$lead."
    }

    /** The Link Mode footer when a board reports hopping unavailable (#2024). */
    public fun hopUnavailable(why: LoraRegion.HopUnavailable, regionName: String?): String = when (why) {
        LoraRegion.HopUnavailable.Region ->
            "Frequency hopping isn’t available in ${regionName ?: "this region"}."
        is LoraRegion.HopUnavailable.Bandwidth ->
            "Set the bandwidth to ${why.kHz} kHz to use frequency hopping."
        LoraRegion.HopUnavailable.Modulation ->
            "Lower the spreading factor to use frequency hopping."
    }

    /** "lrh": the region in force, but the board sends nothing (#2030). */
    public fun transmitHeld(why: Int, regionName: String): String? = when (why) {
        1 -> "LoRa transmit is off: $regionName requires listen before talk, which this board can’t do."
        2 -> "LoRa transmit is off: frames are too long for $regionName. Lower the spreading factor or widen the bandwidth."
        else -> null
    }

    /** No region, and the rocket's own fix is outside the table (#2035). */
    public const val TRANSMITTER_OFF_PICK: String = "LoRa transmit is off. Pick a region."

    /** A base station whose rocket reports another region (#2034). */
    public fun rocketRegionDiffers(rocketRegionName: String): String =
        "A rocket uses $rocketRegionName. Use one region for the base station and every rocket."

    /** "In use" for a region code from newer firmware (#2035). */
    public const val NEWER_REGION: String = "Unknown (update the app)"

    // Transmit power (decided 2026-12-11: the boards run at the most the
    // region allows for the link mode; the user may set more, and the app
    // warns). iOS `LoraRegionText`: the same words.

    /**
     * Where the power starts for the link mode on screen. [startDbm] is
     * [LoraRegion.startDbm], [limitDbm] the region's limit for that mode.
     * Where the region allows more than the radio can send, its figure is not
     * shown (user, 2026-12-27): the radio's maximum is the limit there.
     */
    public fun powerStart(regionName: String, hopping: Boolean, startDbm: Int, limitDbm: Int): String {
        if (hopping) {
            if (startDbm < limitDbm) {
                return "Rockets and the base station hop at $startDbm dBm, this radio\u2019s maximum, from every power-on."
            }
            if (startDbm > limitDbm) {
                return "Rockets and the base station hop at $startDbm dBm, this radio\u2019s lowest setting, from every power-on."
            }
            return "Rockets and the base station hop at $startDbm dBm, the $regionName hopping limit, from every power-on."
        }
        if (startDbm < limitDbm) {
            return "Every power-on starts at $startDbm dBm, this radio\u2019s maximum."
        }
        if (startDbm > limitDbm) {
            return "Every power-on starts at $startDbm dBm, this radio\u2019s lowest setting."
        }
        return "Every power-on starts at $startDbm dBm, the $regionName one-channel limit."
    }

    /**
     * Hopping: the cap on everything sent on one channel (the region's
     * one-channel start, `startDbm(p, hopping = false)`; firmware
     * loraFrameTxDbm and the rendezvous visits).
     */
    public fun powerHopping(oneChannelDbm: Int): String =
        "Before a rocket starts hopping (on the pad, once its GNSS fix holds), anything sent on one channel stays at or under $oneChannelDbm dBm."

    /**
     * Hopping where the one-channel limit is under this radio's lowest setting
     * ([LoraRegion.oneChannelAboveLimit], #2025): a warning, in place of
     * [powerHopping].
     */
    public fun oneChannelAboveLimit(regionName: String, oneChannelDbm: Int, limitDbm: Int): String =
        "Before a rocket starts hopping (on the pad, once its GNSS fix holds), anything sent on one channel goes out at $oneChannelDbm dBm, this radio\u2019s lowest setting. That is above the $regionName one-channel limit of $limitDbm dBm."

    /**
     * Hopping: where a change goes (BS cmd 18: the base station and every
     * rocket it hears, RAM only, cleared by a region change).
     */
    public const val POWER_HOP_CHANGE: String =
        "A change goes to the base station and every rocket it hears, and lasts until each powers off or the region changes."

    /** Fixed Channel: cmd 10, the base station's transaction. */
    public const val POWER_FIXED: String =
        "Sets transmit power on the base station and rocket. Rolls back if the rocket can't be reached."

    /** Hopping, on base station firmware that reports no hopping power. */
    public const val POWER_HOPPING_NEEDS_UPDATE: String =
        "Update this base station\u2019s firmware to change power while hopping."

    // The pad telemetry rate (cmd 87, "lrp"), rocket only.
    public const val PAD_RATE_LABEL: String = "Full rate on the pad"

    /** Permille of each hour as a percentage: 100 -> "10%", 25 -> "2.5%". */
    public fun percentText(dutyPermille: Int): String =
        if (dutyPermille % 10 == 0) "${dutyPermille / 10}%" else "${dutyPermille / 10}.${dutyPermille % 10}%"

    /** Automatic, in a region with an airtime limit. */
    public fun padRateAutomatic(regionName: String, dutyPermille: Int): String =
        "Automatic spaces pad frames to fit the $regionName limit of ${percentText(dutyPermille)} airtime " +
            "per hour and keeps a share for the flight. In flight the rocket always sends every frame, " +
            "and after landing at least one every 10 s."

    /** Full rate, in a region with an airtime limit: a warning, never a block. */
    public fun padRateFull(regionName: String, dutyPermille: Int): String =
        "Full rate ignores the $regionName limit of ${percentText(dutyPermille)} airtime per hour on the pad. " +
            "Turn it off to space pad frames by the limit."

    /** Full rate where the region in force has no airtime limit. */
    public const val PAD_RATE_NO_LIMIT: String =
        "This region has no airtime limit, so the rocket sends every frame either way."

    /** The caption under the pad rate switch. */
    public fun padRateNote(full: Boolean, region: Int, dutyPermille: Int): String {
        val p = LoraRegion.profile(region)
        if (dutyPermille <= 0 || p == null) return PAD_RATE_NO_LIMIT
        return if (full) padRateFull(p.name, dutyPermille) else padRateAutomatic(p.name, dutyPermille)
    }

    /** "42 s of 360 s this hour". */
    public fun airtimeText(usedMs: Int, dutyPermille: Int): String {
        val budgetS = dutyPermille * 3600 / 1000
        return "${usedMs / 1000} s of $budgetS s this hour"
    }

    // Frequency Scan, with a region in force.
    public fun scanBandNote(bwText: String, regionName: String): String =
        "Only channels whose full $bwText kHz bandwidth fits the $regionName bands are listed."

    public fun scanNoChoice(regionName: String, loMHz: Double, hiMHz: Double): String =
        "No channel in this scan fits the $regionName bands at the current bandwidth. " +
            "Scan ${mhz(loMHz)}–${mhz(hiMHz)} MHz."

    internal fun mhz(v: Double): String =
        if (v == Math.rint(v)) String.format(Locale.ROOT, "%.0f", v)
        else v.toBigDecimal().stripTrailingZeros().toPlainString()
}
