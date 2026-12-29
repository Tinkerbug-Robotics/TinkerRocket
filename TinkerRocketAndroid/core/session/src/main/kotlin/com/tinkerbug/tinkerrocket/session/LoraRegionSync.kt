package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

/**
 * Keeps the base station and a rocket that are both on Bluetooth in one LoRa
 * region. On two regions they sit on different channels and never hear each
 * other, and neither can say so over LoRa (bench 2026-12-28: base station
 * picked to IREC, rocket on US). Bluetooth reaches both.
 *
 * The rule is [step], played from tests_cpp/fixtures/app_behavior/
 * lora_region_sync.json by both apps; the iOS twin is `LoraRegionSync`.
 * Change both or none.
 *
 *  - A region picked by hand wins and goes to the board on Automatic.
 *  - Both on Automatic: nothing to do. The base station finds the rocket and
 *    follows it (firmware, serviceRegionSweep).
 *  - The user is asked when both were picked, when the base station's pick is
 *    not one of the channels allowed where the rocket is (a pick left over
 *    from another country), and when the rocket is armed or has landed.
 *  - Never in flight, and never between two networks: that is another pair.
 */
public object LoraRegionSync {

    public data class Board(
        val network: Int,
        /** In force ("lrg"); null: firmware from before regions, or no readback yet. */
        val region: Int?,
        /** The user's pick ("lro"); 0 = Automatic. */
        val pick: Int = LoraRegion.NONE,
        /** A rocket's flight state. */
        val state: String = "",
        /** Base station: the region it last heard a rocket report ("lrr"). */
        val heard: Int? = null,
    )

    /** What the app last sent for a rocket and its base station. */
    public data class Tried(val code: Int, val millis: Long)

    public enum class End { STATION, ROCKET }

    public sealed interface Step {
        public data object None : Step

        /** Sent; the answer is not in yet. */
        public data object Wait : Step
        public data class Send(val to: End, val code: Int) : Step

        /** Only the user can choose. Each value is what that button sends. */
        public data class Ask(val station: Int, val rocket: Int) : Step

        /** A board kept its region: its firmware has no such region. */
        public data class Refused(val by: End, val code: Int, val rocket: Int) : Step

        /** The rocket is not on Bluetooth; the base station heard it elsewhere. */
        public data class Relayed(val heard: Int) : Step
    }

    /** A board answers a pick with its settings within a second or two. */
    public const val ANSWER_MS: Long = 6_000

    public fun step(station: Board, rocket: Board?, tried: Tried?): Step {
        val own = station.region ?: return Step.None
        val stationPicked = station.pick != LoraRegion.NONE
        if (rocket == null) {
            val heard = station.heard ?: return Step.None
            return if (stationPicked && heard != LoraRegion.NONE && heard != own) Step.Relayed(heard) else Step.None
        }
        val theirs = rocket.region ?: return Step.None
        if (theirs == own || station.network != rocket.network) return Step.None
        val mayMove = when (rocket.state) {
            "READY", "INITIALIZATION" -> true
            "PRELAUNCH", "LANDED" -> false
            else -> return Step.None
        }
        val rocketPicked = rocket.pick != LoraRegion.NONE
        val ask = Step.Ask(station.pick, rocket.pick)
        if (!stationPicked && !rocketPicked) return Step.None
        if (stationPicked && rocketPicked) {
            // The same pick: one of them has yet to act on it.
            return if (station.pick == rocket.pick) Step.Wait else ask
        }
        if (stationPicked && !allowed(station.pick, theirs)) return ask
        if (!mayMove) return ask
        val to = if (stationPicked) End.ROCKET else End.STATION
        val code = if (stationPicked) station.pick else rocket.pick
        if (tried != null && tried.code == code) {
            return if (tried.millis < ANSWER_MS) Step.Wait else Step.Refused(to, code, rocket.pick)
        }
        return Step.Send(to, code)
    }

    /**
     * Is every channel of [pick] inside the bands of the region the rocket is
     * in? A rocket with no region has nothing to say against it.
     */
    public fun allowed(pick: Int, region: Int): Boolean {
        if (region == LoraRegion.NONE) return true
        val p = LoraRegion.profile(pick) ?: return false
        val here = LoraRegion.profile(region) ?: return false
        val bands = here.fixedBands + here.hopBands
        val slack = LoraRegion.EDGE_SLACK_MHZ
        return p.rendezvousBwKHz <= here.maxBwKHz && p.fixedBands.all { b ->
            bands.any { it.loMHz <= b.loMHz + slack && it.hiMHz >= b.hiMHz - slack }
        }
    }
}

/** The words. iOS: `LoraRegionSyncText`, the same. */
public object LoraRegionSyncText {
    private fun name(code: Int): String = LoraRegion.name(code) ?: "another region"

    public fun moved(who: String, code: Int, other: String): String =
        "$who switched to the ${name(code)} region to match $other."

    public fun differ(station: String, stationRegion: Int, rocket: String, rocketRegion: Int): String =
        "$station is on the ${name(stationRegion)} region and $rocket on ${name(rocketRegion)}, " +
            "so they can\u2019t hear each other."

    public fun refused(who: String, code: Int, other: String): String =
        "$who can\u2019t switch to the ${name(code)} region, so it can\u2019t hear $other. " +
            "Update its firmware, or use one region both have."

    public fun relayed(station: String, stationRegion: Int, heard: Int): String =
        "A rocket is on the ${name(heard)} region and $station on ${name(stationRegion)}, " +
            "so they can\u2019t hear each other. Connect to the rocket too and the app matches them."

    public fun use(region: Int): String = "Use ${name(region)}"
}

/** Runs the rule for the connected boards and says what it did. iOS: `LoraRegionSyncer`. */
public class LoraRegionSyncer {
    public data class Choice(val title: String, val code: Int)

    public data class Notice(
        val id: String,
        val text: String,
        val warn: Boolean,
        val choices: List<Choice> = emptyList(),
    )

    private val _notices = MutableStateFlow<List<Notice>>(emptyList())
    public val notices: StateFlow<List<Notice>> = _notices.asStateFlow()

    private class Sent(val code: Int, val at: Long, val to: LoraRegionSync.End, var asked: Boolean = false)

    /**
     * By the two boards of this connection: a board that reconnects is a new
     * session, and is tried again.
     */
    private val sent = HashMap<Pair<DeviceSession, DeviceSession>, Sent>()
    private val moved = HashMap<Pair<DeviceSession, DeviceSession>, Pair<Notice, Long>>()

    public fun run(sessions: Collection<DeviceSession>, nowMs: Long) {
        val connected = sessions.filter { it.isConnected.value }
        val up = connected.filter { it.rocketConfig.value != null && it.identity.value.unitId.isNotEmpty() }
        sent.keys.retainAll { it.first in up && it.second in up }
        moved.keys.retainAll { it.first in up && it.second in up }
        // With two base stations the app can't tell which one a rocket is for.
        val bs = up.singleOrNull { it.isBaseStation } ?: run {
            _notices.value = emptyList()
            return
        }
        val own = board(bs)
        val out = ArrayList<Notice>()

        if (connected.all { it.isBaseStation }) {
            (LoraRegionSync.step(own, null, null) as? LoraRegionSync.Step.Relayed)?.let {
                out += Notice(
                    "relayed", LoraRegionSyncText.relayed(bs.displayName, own.region ?: 0, it.heard), warn = true,
                    choices = listOf(Choice(LoraRegionSyncText.use(it.heard), LoraRegion.NONE)),
                )
            }
        }
        for (r in up.filter { !it.isBaseStation }) {
            val key = bs to r
            val id = r.identity.value.unitId
            val theirs = board(r)
            val last = sent[key]
            if (last != null && own.region == theirs.region && own.region == last.code) {
                val (who, other) = if (last.to == LoraRegionSync.End.ROCKET) r to bs else bs to r
                moved[key] = Notice(
                    id, LoraRegionSyncText.moved(who.displayName, last.code, other.displayName), warn = false,
                ) to nowMs
                sent.remove(key)
            }
            val useStation = { code: Int -> Choice(LoraRegionSyncText.use(own.region ?: 0), code) }
            val useRocket = { code: Int -> Choice(LoraRegionSyncText.use(theirs.region ?: 0), code) }
            val tried = sent[key]?.let { LoraRegionSync.Tried(it.code, nowMs - it.at) }
            when (val step = LoraRegionSync.step(own, theirs, tried)) {
                is LoraRegionSync.Step.None, is LoraRegionSync.Step.Relayed -> Unit
                is LoraRegionSync.Step.Wait -> sent[key]?.let {
                    // The app shows its own pick until the board answers: past
                    // the time an answer takes, ask for it.
                    if (!it.asked && nowMs - it.at >= LoraRegionSync.ANSWER_MS) {
                        it.asked = true
                        (if (it.to == LoraRegionSync.End.ROCKET) r else bs).requestConfig()
                    }
                }
                is LoraRegionSync.Step.Send -> {
                    sent[key] = Sent(step.code, nowMs, step.to)
                    moved.remove(key)
                    (if (step.to == LoraRegionSync.End.ROCKET) r else bs).sendLoraRegionOverride(step.code)
                }
                is LoraRegionSync.Step.Ask -> out += Notice(
                    id, LoraRegionSyncText.differ(bs.displayName, own.region ?: 0, r.displayName, theirs.region ?: 0),
                    warn = true, choices = listOf(useStation(step.station), useRocket(step.rocket)),
                )
                is LoraRegionSync.Step.Refused -> {
                    val byRocket = step.by == LoraRegionSync.End.ROCKET
                    val (who, other) = if (byRocket) r to bs else bs to r
                    // The region the refusing board keeps is the one both have.
                    out += Notice(
                        id, LoraRegionSyncText.refused(who.displayName, step.code, other.displayName), warn = true,
                        choices = listOf(if (byRocket) useRocket(step.rocket) else useStation(own.pick)),
                    )
                }
            }
            moved[key]?.let { (notice, at) ->
                if (own.region == theirs.region && nowMs - at < MOVED_MS) out += notice
            }
        }
        _notices.value = out
    }

    /** A button: the region goes to every connected board, as a pick in Settings does. */
    public fun choose(choice: Choice, sessions: Collection<DeviceSession>) {
        val bs = sessions.firstOrNull { it.isConnected.value && it.isBaseStation } ?: return
        sent.clear()
        LoraRegionOverride.send(choice.code, first = bs, others = sessions.toList())
        _notices.value = emptyList()
    }

    private fun board(d: DeviceSession): LoraRegionSync.Board {
        val cfg = d.rocketConfig.value
        return LoraRegionSync.Board(
            network = d.identity.value.networkId,
            region = cfg?.loraRegion,
            pick = cfg?.loraRegionOverride ?: LoraRegion.NONE,
            state = d.telemetry.value.state,
            heard = cfg?.loraRocketRegion,
        )
    }

    public companion object {
        /** How long "switched to …" stays. */
        public const val MOVED_MS: Long = 30_000
    }
}
