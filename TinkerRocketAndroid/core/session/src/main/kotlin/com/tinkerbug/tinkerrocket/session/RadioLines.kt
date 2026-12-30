package com.tinkerbug.tinkerrocket.session

/**
 * What the dashboard says about the radio beside the bars: the packets of
 * another network, a base station that has heard no rocket yet, and a rocket
 * it lost on a chosen channel.  Pure rules, no views.
 *
 * iOS twin: RadioLines.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/radio_lines.json, words included.
 */
public object RadioLines {

    public data class Line(val text: String, val warn: Boolean)

    // ── Another network ──────────────────────────────────────────────────

    /**
     * The base station's line for the packets it dropped because they carry
     * another network ID ("nidd", and since 2026-12-11 the ID itself, "nidh");
     * null when nothing was dropped.
     *
     * While it hears its rocket, another pair nearby is normal traffic (#390,
     * #1650).  With no rocket heard it is the fault that the counter exists
     * for, and the line names both IDs and the board to move: on the
     * 2026-12-11 bench (rocket 153, base station 240) the button was found
     * only by searching.
     *
     * [baseId] is this base station's own ID (null before its identity is
     * read, 0 when it was never put on a network), [appId] the app's network ID
     * (0 = none), [canPickChannel]: they came in on the base station's own
     * channel ([OthersOnChannel]), and it can be told to use another one (see
     * below).
     */
    public fun otherNetwork(
        drops: Int?,
        heard: Int?,
        baseId: Int?,
        appId: Int,
        trackingHealthy: Boolean,
        canPickChannel: Boolean,
    ): Line? {
        val n = drops?.takeIf { it > 0 } ?: return null
        val packets = if (n == 1) "1 packet" else "$n packets"
        if (trackingHealthy) {
            val hearing = "Hearing $packets from " + (heard?.let { "network ID $it" } ?: "other networks")
            return Line(
                if (canPickChannel) {
                    "$hearing on your channel. To find a clear channel, run a Frequency Scan in Settings › Radio Link."
                } else {
                    "$hearing. Normal if another pair is nearby."
                },
                warn = false,
            )
        }
        val own = when (baseId) {
            null -> "this base station "
            0 -> "this base station is on no network yet (ID 0) and "
            else -> "this base station is on ID $baseId and "
        }
        val what = "Network ID mismatch: ${own}dropped $packets" + (heard?.let { " from ID $it." } ?: ".")
        val fix = when {
            appId <= 0 -> "Give all your devices one network in Settings › Network."
            baseId != null && baseId != appId ->
                "To move this base station to ID $appId, tap \"Set Base Station to …\" in Settings › Network."
            else ->
                "Connect to ${if (heard == null) "the rocket's" else "that"} board and tap \"Set Rocket to …\" in " +
                    "Settings › Network."
        }
        return Line("$what $fix", warn = true)
    }

    /**
     * Whether another channel can be picked: the link is known to be on a fixed
     * one, no rocket is in flight (the base station then refuses a scan), and
     * the region's band holds more than one.  [region] is the base station's;
     * null from firmware from before regions.
     */
    public fun canPickChannel(hopDisabled: Boolean?, region: Int?, bwKHz: Float?, inFlight: Boolean): Boolean {
        if (hopDisabled != true || inFlight || bwKHz == null) return false
        if (region == null) return true
        val profile = LoraRegion.profile(region) ?: return false
        return !profile.keepsChannel && LoraRegion.fixedChannelRoom(profile, bwKHz.toDouble()) > 1
    }

    /**
     * Whether another network is on the base station's own channel. The count
     * that it reports ("nidd") is of all packets since it was switched on, and
     * goes on for 30 s after the last one, so what came in on the channel before
     * this one is still in it. This counts what is added on the channel in use,
     * and wants three packets: a pair that hops comes by now and then.
     */
    public class OthersOnChannel {
        public data class Channel(val mhz: Float?, val hopDisabled: Boolean?)
        private data class Added(val atSec: Double, val packets: Int)

        private var channel: Channel? = null
        private var count: Int? = null
        private var added: List<Added> = emptyList()

        /** With every frame of the base station; [count] null or 0: it reports none. */
        public fun report(count: Int?, on: Channel, atSec: Double) {
            if (on != channel) added = emptyList()
            channel = on
            if (count == null || count <= 0) return
            val last = this.count
            if (last != null && count > last) added = added + Added(atSec, count - last)
            this.count = count
            added = added.filter { atSec - it.atSec <= WINDOW_SEC }
        }

        public fun isHeard(on: Channel, atSec: Double): Boolean =
            on == channel && added.filter { atSec - it.atSec <= WINDOW_SEC }.sumOf { it.packets } >= FEWEST

        private companion object {
            const val FEWEST = 3
            const val WINDOW_SEC = 30.0
        }
    }

    // ── No rocket yet ────────────────────────────────────────────────────

    /**
     * The banner of a base station that has heard no rocket, title and detail.
     * [region] is what it reports; 0 = none, and then it sends nothing.
     */
    public fun waiting(region: Int?): Pair<String, String> =
        if (region == LoraRegion.NONE) {
            "The base station's radio is off" to
                "It has no LoRa region yet. Allow location for this app, or pick a region in Settings › Radio Link."
        } else {
            "Searching for rocket…" to
                "No rocket heard yet. The rocket's flight computer must be on. A new rocket has no LoRa region and " +
                "keeps its radio off: connect to it over Bluetooth once to give it one."
        }

    // ── Lost on a chosen channel ─────────────────────────────────────────

    /**
     * A rocket counts as lost after this long, and another one as heard until
     * the base station itself starts to look for its rockets.
     */
    public const val LOST_AFTER_SEC: Double = 60.0
    public const val BASE_LOOKS_AFTER_SEC: Double = 10.0

    /**
     * How to get a rocket back that restarted while the link was on a channel
     * that was picked: every start brings it to the region's meeting channel,
     * and the base station looks there only once it hears nothing at all.  Null
     * where that is not known to be the case, or where switching the base
     * station off would do harm.
     */
    public fun lostOnChannel(
        ageSec: Double,
        state: String,
        othersAgeSec: List<Double>,
        othersInFlight: Boolean,
        hopDisabled: Boolean?,
        region: Int?,
        freqMHz: Float?,
        scanning: Boolean,
    ): String? {
        val profile = region?.let(LoraRegion::profile) ?: return null
        val restartedUnheard = ageSec >= LOST_AFTER_SEC && state != "INFLIGHT" && state != "LANDED" &&
            !othersInFlight && !scanning && othersAgeSec.any { it <= BASE_LOOKS_AFTER_SEC }
        val offTheMeetingChannel = hopDisabled == true && freqMHz != null && !profile.keepsChannel &&
            !ScanChannelPick.sameChannel(freqMHz, profile.rendezvousMHz.toFloat())
        if (!restartedUnheard || !offTheMeetingChannel) return null
        return "If this rocket was restarted, it waits on the meeting channel, " +
            "${LoraRegionText.mhz(profile.rendezvousMHz)} MHz, where this base station is not listening. " +
            "Switch the base station off and on, then set the frequency again."
    }
}

/**
 * [RadioLines.lostOnChannel] for the rocket with this Board ID, by what this base
 * station heard and reports.
 */
public fun DeviceSession.lostOnChannelLine(rocketId: Int?, nowMs: Long): String? {
    val heard = remoteRockets.value
    val rocket = heard.firstOrNull { it.rocketId == rocketId } ?: return null
    val others = heard.filter { it !== rocket }
    val config = rocketConfig.value
    return RadioLines.lostOnChannel(
        ageSec = (nowMs - rocket.lastSeenMs) / 1000.0,
        state = rocket.telemetry.state,
        othersAgeSec = others.map { (nowMs - it.lastSeenMs) / 1000.0 },
        othersInFlight = HeardFlight.inFlight(
            others.map { HeardFlight.Rocket(it.telemetry.state, nowMs - it.lastSeenMs) },
        ),
        hopDisabled = config?.loraHopDisabled,
        region = config?.loraRegion,
        freqMHz = config?.loraFreqMHz,
        scanning = (telemetry.value.bsScanS ?: 0) > 0,
    )
}
