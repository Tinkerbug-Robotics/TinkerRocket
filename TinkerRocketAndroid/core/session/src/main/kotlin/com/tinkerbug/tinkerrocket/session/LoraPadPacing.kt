package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlin.math.abs

/**
 * How far apart a relayed rocket's frames come while it is on the ground in a
 * region with an hourly airtime limit, so the app can tell a quiet pad from a
 * lost link. At SF8 a rocket on the pad sends one frame about every 32 s in
 * India, 41 s in China and 81 s in Israel; in flight it always sends twice a
 * second. Before this, the app's fixed 3 s / 60 s rule showed those rockets
 * as "Telemetry stale" between every pad frame, and as lost in Israel.
 *
 * Ports of the firmware's loraTimeOnAirMs (RocketComputerTypes.h) and
 * loraRegionPadGapMs / loraTelemetryAirtimeAllow (LoraRegion.h); the tests pin
 * the firmware's own numbers. Only the display follows this spacing: the pyro
 * gates keep their 3 s rule. iOS twin: `LoraPadPacing.swift`. The two must
 * not diverge.
 */
public object LoraPadPacing {

    // ── Firmware constants ──────────────────────────────────────────────

    public const val FAST_FRAME_BYTES: Int = 55        // SIZE_OF_LORA_FAST
    public const val SLOW_FRAME_BYTES: Int = 25        // SIZE_OF_LORA_SLOW
    public const val PREAMBLE_SYMBOLS: Int = 12        // LORA_TELEM_PREAMBLE_SYMS
    public const val TX_RATE_HZ: Int = 2               // LORA_TX_RATE_HZ
    public const val FLIGHT_RESERVE_S: Int = 300       // LORA_DUTY_FLIGHT_RESERVE_S
    public const val LANDED_MAX_GAP_MS: Long = 10_000  // LORA_LANDED_MAX_GAP_MS

    /** The modulation assumed when the base station has not reported its own. */
    public const val DEFAULT_SF: Int = 8
    public const val DEFAULT_CR: Int = 5

    /**
     * The usual stale and lost windows (the base station's
     * BLE_TELEMETRY_STALE_MS, and the roster's lost bound). A spacing above
     * the stale window is "paced".
     */
    public const val USUAL_STALE_MS: Long = 3_000
    public const val USUAL_LOST_MS: Long = 60_000

    // ── The firmware's arithmetic ───────────────────────────────────────

    /**
     * Whether the radios use the low data rate mode at a setting, which makes
     * frames longer: the firmware's `loraLowDataRate` (LoraLowDataRate.h).
     */
    internal fun lowDataRate(sf: Int, bwKHz: Float): Boolean =
        (1 shl sf).toFloat() / bwKHz >= 16f || (sf == 10 && abs(bwKHz - 250f) < 0.5f)

    /**
     * Semtech AN1200.13 time on air, as `loraTimeOnAirMs` computes it, in
     * 32-bit float so the rounding matches. [cr] is 5..8 for 4/5..4/8.
     */
    public fun timeOnAirMs(
        payloadLen: Int,
        sf: Int,
        bwKHz: Double,
        cr: Int,
        preambleSymbols: Int = PREAMBLE_SYMBOLS,
    ): Long {
        val s = sf.coerceIn(6, 12)
        val bw: Float = if (bwKHz > 0) bwKHz.toFloat() else 125f
        val crIdx = (cr - 4).coerceIn(1, 4)
        val tsMs = (1 shl s).toFloat() / bw
        val preambleMs = (preambleSymbols.toFloat() + 4.25f) * tsMs
        val de = if (lowDataRate(s, bw)) 1 else 0
        val num = 8 * payloadLen - 4 * s + 28 + 16
        val den = 4 * (s - 2 * de)
        var nPayload = 0
        if (num > 0 && den > 0) nPayload = ((num + den - 1) / den) * (crIdx + 4)
        val payloadMs = (8 + nPayload).toFloat() * tsMs
        return (preambleMs + payloadMs + 0.5f).toLong()
    }

    /**
     * The gap between a rocket's frames on the pad, ms, as `loraRegionPadGapMs`
     * computes it: the pad's share of the hour (the budget less a flight's
     * reserve) spread over FAST frames. 0 without a limit.
     */
    public fun padGapMs(dutyPermille: Int, sf: Int, bwKHz: Double, cr: Int): Long {
        if (dutyPermille <= 0) return 0
        val fast = timeOnAirMs(FAST_FRAME_BYTES, sf, bwKHz, cr)
        val slow = timeOnAirMs(SLOW_FRAME_BYTES, sf, bwKHz, cr)
        val budget = dutyPermille.toLong() * 3600
        val perS = (5 * fast + slow) * TX_RATE_HZ / 6
        val reserve = minOf(FLIGHT_RESERVE_S * perS, budget / 4 * 3)
        if (budget <= reserve) return 0
        return fast * 3_600_000L / (budget - reserve)
    }

    /**
     * The gap the rocket keeps between frames in [state], ms
     * (`loraTelemetryAirtimeAllow`): the pad's spacing on the ground, at most
     * [LANDED_MAX_GAP_MS] once landed, none in flight. A state the app cannot
     * name counts as flight, so nothing is loosened on a guess.
     */
    public fun expectedGapMs(dutyPermille: Int, sf: Int, bwKHz: Double, cr: Int, state: String): Long =
        when (state) {
            "INFLIGHT", "UNKNOWN", "" -> 0
            "LANDED" -> minOf(padGapMs(dutyPermille, sf, bwKHz, cr), LANDED_MAX_GAP_MS)
            else -> padGapMs(dutyPermille, sf, bwKHz, cr)
        }

    // ── A relayed rocket ────────────────────────────────────────────────

    /**
     * The region a relayed rocket flies under: its own report ("lrg" in its
     * slow frames), else the region the base station heard from the latest
     * rocket ("lrr"), else the base station's own (it follows the rocket).
     */
    public fun relayRegion(rocketReported: Int?, baseStation: RocketConfig?): Int? {
        if (rocketReported != null && rocketReported in 1..0xFF) return rocketReported
        baseStation?.loraRocketRegion?.takeIf { it != LoraRegion.NONE }?.let { return it }
        baseStation?.loraRegion?.takeIf { it != LoraRegion.NONE }?.let { return it }
        return null
    }

    /**
     * The gap a relayed rocket's frames are expected to come apart, ms; 0 when
     * they come at the usual rate. The modulation is the base station's own (it
     * listens on the rocket's), else the region's rendezvous preset.
     * [sendingFast]: the frames are arriving at the full rate anyway (the
     * rocket's Full rate on the pad, which a relay cannot read back).
     */
    public fun relayGapMs(telemetry: TelemetryData, baseStation: RocketConfig?, sendingFast: Boolean): Long {
        if (sendingFast) return 0
        val code = relayRegion(telemetry.loraRegion, baseStation) ?: return 0
        val p = LoraRegion.profile(code) ?: return 0
        if (p.dutyPermille <= 0) return 0
        val sf = baseStation?.loraSF ?: DEFAULT_SF
        val bw = baseStation?.loraBwKHz?.toDouble() ?: p.rendezvousBwKHz
        val cr = baseStation?.loraCR ?: DEFAULT_CR
        return expectedGapMs(p.dutyPermille, sf, bw, cr, telemetry.state)
    }

    // ── Thresholds ──────────────────────────────────────────────────────

    /** Frames come further apart than the usual stale window. */
    public fun isPaced(gapMs: Long): Boolean = gapMs > USUAL_STALE_MS

    /** Stale once the next frame is 3 s late; the usual 3 s when not paced. */
    public fun staleAfterMs(gapMs: Long): Long =
        if (isPaced(gapMs)) gapMs + USUAL_STALE_MS else USUAL_STALE_MS

    /**
     * Lost after three missed gaps (the base station's own bound for a quiet
     * pad, `bsRegionPadGap3Ms`), never sooner than the usual minute.
     */
    public fun lostAfterMs(gapMs: Long): Long = maxOf(USUAL_LOST_MS, 3 * gapMs)

    // ── Frames arriving at the full rate ────────────────────────────────

    /**
     * The last few frames actually heard from one relayed rocket. The base
     * station re-sends its cached frame every 2 s and still marks it live for
     * 3 s after the packet, so one packet can reach the app up to three times
     * inside 3 s. Four frames in one state within 2.5 s therefore need the
     * rocket itself to be sending at the full rate.
     */
    public data class RecentFrames(val frames: List<Pair<Long, String>> = emptyList()) {
        public fun plus(atMs: Long, state: String): RecentFrames =
            RecentFrames((frames + (atMs to state)).takeLast(KEEP))

        public val sendingFast: Boolean
            get() {
                if (frames.size < KEEP) return false
                val last = frames.last()
                if (frames.any { it.second != last.second }) return false
                return last.first - frames.first().first <= FAST_SPAN_MS
            }

        public companion object {
            public const val KEEP: Int = 4
            public const val FAST_SPAN_MS: Long = 2_500
        }
    }

    // ── Words ───────────────────────────────────────────────────────────

    /** "41 s" under two minutes, else "5 min". */
    public fun spanText(ms: Long): String {
        val s = maxOf(0L, (ms + 999) / 1000)
        return if (s < 120) "$s s" else "${(s + 30) / 60} min"
    }

    /** "~41 s". */
    public fun gapText(ms: Long): String = "~" + spanText(ms)

    /** "last 12 s ago, next in about 29 s" (or "next one due now"). */
    public fun lastNextText(ageMs: Long, gapMs: Long): String {
        val left = gapMs - ageMs
        val next = if (left >= 1000) "next in about ${spanText(left)}" else "next one due now"
        return "last ${RocketFreshness.ageText(ageMs)} ago, $next"
    }

    /** The dashboard banner's title: "Packets every ~41 s". */
    public fun bannerTitle(gapMs: Long): String = "Packets every ${gapText(gapMs)}"

    /** The dashboard banner's line under the title. */
    public fun bannerDetail(ageMs: Long, gapMs: Long, regionName: String?): String {
        val limit = regionName?.let { "The $it airtime limit" } ?: "The region's airtime limit"
        val lastNext = lastNextText(ageMs, gapMs)
        return lastNext.replaceFirstChar { it.uppercaseChar() } +
            ". $limit spaces packets while the rocket is on the ground."
    }
}
