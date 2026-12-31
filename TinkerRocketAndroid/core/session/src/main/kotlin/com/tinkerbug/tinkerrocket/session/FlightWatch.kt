package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import java.util.Locale
import kotlin.math.floor

/**
 * One rocket's flight as seen from here, beyond its own numbers, and the words
 * for it (#2157 `T07-S8`): the clock from launch, each parachute the app saw
 * open, and about when the rocket is down. iOS twin: FlightWatch.swift; the
 * cases are in tests_cpp/fixtures/app_behavior/flight_watch.json.
 */
public data class FlightSeen(
    /**
     * By the phone's clock, good to about a second. Null when the app did not
     * see the rocket leave the pad.
     */
    val launchedAtMs: Long? = null,
    val hasLanded: Boolean = false,
    /**
     * Null while it flies, and when the landing was only heard of later: the
     * link usually dies at touchdown and is back on the walk.
     */
    val landedAtMs: Long? = null,
    val canopies: List<Canopy> = emptyList(),
    val touchdownAtMs: Long? = null,
    /** When it should be down, with nothing heard since ([TouchdownPredictor]). */
    val overdueAtMs: Long? = null,
) {
    public data class Canopy(val kind: DeploymentKind, val altAglM: Double, val atMs: Long)

    private fun isOverdue(nowMs: Long): Boolean = !hasLanded && overdueAtMs != null && nowMs >= overdueAtMs

    /**
     * "T+43 s", "T+2:05"; after the landing the time it took. Not once nobody
     * knows whether the rocket still flies.
     */
    public fun clock(nowMs: Long): String? {
        if (launchedAtMs == null || isOverdue(nowMs) || (hasLanded && landedAtMs == null)) return null
        val ms = (landedAtMs ?: nowMs) - launchedAtMs
        return if (ms < 3_600_000) clockText(ms) else null
    }

    private fun clockText(ms: Long): String {
        val s = maxOf(0, ms / 1000)
        return if (s < 60) "T+$s s" else String.format(Locale.ROOT, "T+%d:%02d", s / 60, s % 60)
    }

    /**
     * "Drogue Seen T+23 s at 1562 ft". "Seen", because it is worked out from
     * how fast the rocket falls: the rocket itself does not say.
     */
    public fun canopyLines(units: UnitSystem): List<String> = canopies.map { canopy ->
        val name = when (canopy.kind) {
            DeploymentKind.DROGUE -> "Drogue"
            DeploymentKind.MAIN -> "Main"
            DeploymentKind.CHUTE -> "Chute"
        }
        val time = launchedAtMs?.let { clockText(canopy.atMs - it) + " " }.orEmpty()
        "$name Seen ${time}at ${UnitFormatter.altitude(canopy.altAglM, units)}"
    }

    /** "Touchdown in About 45 s". */
    public fun touchdown(nowMs: Long): String? {
        if (hasLanded || touchdownAtMs == null) return null
        if (isOverdue(nowMs)) return "Should Be Down by Now"
        val left = (touchdownAtMs - nowMs) / 1000.0
        if (left < 10) return "Touchdown in a Few Seconds"
        val s = floor(left / 5 + 0.5).toInt() * 5
        return "Touchdown in About " + if (s < 120) "$s s" else "${floor(left / 60 + 0.5).toInt()} min"
    }
}

/**
 * Feeds a rocket's packets to the same two detectors as the voice
 * ([FlightAnnouncer]), so the card and the voice say the same; but always, with
 * the voice off too, and for every rocket.
 */
public class FlightWatch {
    public var seen: FlightSeen = FlightSeen()
        private set

    private val deployment = DeploymentWatcher()
    private val touchdown = TouchdownPredictor()
    private var isFlying = false

    /** A first packet in flight by then came right after the launch. */
    private var padUntilMs: Long? = null
    private var lastHeardAtMs: Long? = null

    /**
     * [padGapMs]: how far apart the rocket spaces its packets on the pad
     * ([LoraPadPacing]); in flight it sends twice a second everywhere.
     * [recovery]: the recovery settings of this rocket, null when it is not
     * known which one it is.
     */
    public fun note(
        t: TelemetryData,
        nowMs: Long,
        padGapMs: () -> Long = { 0 },
        recovery: () -> RecoveryProfile? = { null },
    ) {
        if (t.dataStatus != TelemetryData.DataStatus.LIVE) return
        val landed = t.landedFlag || t.state == "LANDED"
        val launched = landed || t.launchFlag || t.state == "INFLIGHT"
        // Bluetooth and the radio are heard by turns, one a little behind.
        val isClose = lastHeardAtMs?.let { nowMs - it <= GAP_MS } == true
        if (launched && !landed && seen.hasLanded && isClose) return
        // On the pad again, or up again with nothing heard from the pad.
        if (!launched || (seen.hasLanded && !landed)) startOver()
        if (!launched) {
            padUntilMs = nowMs + padGapMs() + GAP_MS
            return
        }
        if (!isFlying) {
            isFlying = true
            if (padUntilMs?.let { nowMs <= it } == true) seen = seen.copy(launchedAtMs = nowMs)
            padUntilMs = null
        }
        if (landed && !seen.hasLanded) {
            seen = seen.copy(hasLanded = true, landedAtMs = nowMs.takeIf { isClose })
        }
        lastHeardAtMs = nowMs

        if (!t.pastApogee || landed) return
        val profile = recovery()
        val event = deployment.step(
            nowMs, t.altitudeRate, t.pressureAlt, afterApogee = true, landed = false, profile = profile,
        )
        if (event is DeploymentEvent.Deployed) {
            seen = seen.copy(canopies = seen.canopies + FlightSeen.Canopy(event.kind, event.altAglM, nowMs))
        }
        if (t.state != "INFLIGHT") return
        touchdown.observe(nowMs, t.pressureAlt, t.altitudeRate, profile)
        seen = seen.copy(touchdownAtMs = touchdown.predictedTouchdownMs, overdueAtMs = touchdown.callDueMs)
    }

    private fun startOver() {
        seen = FlightSeen()
        deployment.reset()
        touchdown.reset()
        isFlying = false
        padUntilMs = null
        lastHeardAtMs = null
    }

    public companion object {
        /** Heard this close together, nothing was missed in between. */
        private const val GAP_MS = 3_000L

        /**
         * The entry of [key] in [watched]: in the first second of a link the
         * network is not known yet ([LandingLog.sameRocket]).
         */
        public fun <T> of(key: RocketKey?, watched: Map<RocketKey, T>): Map.Entry<RocketKey, T>? {
            if (key == null) return null
            return watched.entries.firstOrNull { it.key == key }
                ?: watched.entries.firstOrNull { LandingLog.sameRocket(it.key, key) }
        }
    }
}

/** How far apart the board [boardId] of this link spaces its packets on the pad: a direct link is not paced. */
public fun DeviceSession.padGapMs(boardId: Int): Long =
    if (!isBaseStation) 0
    else remoteRockets.value.firstOrNull { it.rocketId == boardId }?.padGapMs(rocketConfig.value) ?: 0

/**
 * The settings of the rocket that the board [boardId] of [session] is in. Null
 * when it is not known which that is: never another rocket's.
 */
public fun RocketProfileStore.settingsOf(
    session: DeviceSession,
    boardId: Int,
    knownDevices: KnownDeviceStore,
    nowMs: Long,
): RocketProfile? {
    val identity = session.identity.value
    val board = if (session.isBaseStation) {
        val remote = session.remoteRockets.value.firstOrNull { it.rocketId == boardId }
        KnownDeviceStore.heardBoard(
            knownDevices.devices.value, identity.networkId ?: 0, boardId, remote,
            shared = remote?.duplicateIdSuspected(nowMs) == true,
        )?.unitID
    } else {
        identity.unitId.ifEmpty { null }
    }
    return board?.let(::profileBoundTo)
}

/** Its recovery settings, as the callouts and the Flight card take them. */
public fun RocketProfileStore.recoveryOf(
    session: DeviceSession,
    boardId: Int,
    knownDevices: KnownDeviceStore,
    nowMs: Long,
): RecoveryProfile? = settingsOf(session, boardId, knownDevices, nowMs)?.let(RecoveryProfile::from)
