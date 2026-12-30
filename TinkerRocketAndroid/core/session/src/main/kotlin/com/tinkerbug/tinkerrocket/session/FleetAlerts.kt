package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlin.math.abs

/** The pop-up of a launch nobody detected. */
public data class MissedLaunchNotice(val title: String, val text: String)

/**
 * What the app says and shows of its rockets with no screen asking (#2157
 * "Voice and alerts in one pass"): a rocket that turned red on the pad and the
 * radio link ([RocketCallouts]), and a launch the flight computer did not detect
 * ([MissedLaunch]).  It lives with the fleet, not in the composition: a screen
 * that is stopped runs nothing, and a phone in a pocket shows none.
 *
 * The rules are in those two files and are shared with iOS.  Here are only the
 * facts they are fed: the dashboard's own rows, so the voice never says of a
 * rocket what its row does not show, and when the radio last heard each rocket.
 *
 * iOS twin: FleetAlerts.swift.  Fleet thread only, but for [notice] and
 * [dismiss].
 */
public class FleetAlerts(
    private val fleet: () -> FleetManager<DeviceSession>,
    private val announcer: () -> TelemetryAnnouncer,
    /** The dashboard's rows, hidden rockets left out ([dashboardRows]). */
    private val rows: (nowMs: Long) -> List<NamedRow>,
    private val clock: () -> Long = { System.currentTimeMillis() },
) {
    private val callouts = RocketCallouts()
    private val missed = mutableMapOf<RocketKey, MissedLaunch>()

    /** When a base station last heard each rocket live, in this run of the app.
     *  A rocket it only holds an old frame of was never heard. */
    private val radioHeardAtMs = mutableMapOf<RocketKey, Long>()
    private var lastLookMs: Long? = null

    private val _notice = MutableStateFlow<MissedLaunchNotice?>(null)

    /** Shown over whatever screen is up, until the flier closes it. */
    public val notice: StateFlow<MissedLaunchNotice?> = _notice.asStateFlow()

    /** The flier has read it. */
    public fun dismiss() {
        _notice.value = null
    }

    /** Every rocket frame the fleet is handed, relayed or direct. */
    public fun noteFrame(telemetry: TelemetryData, key: RocketKey) {
        val now = clock()
        val relayed = (telemetry.sourceRocketId ?: 0) > 0
        if (relayed && telemetry.dataStatus == TelemetryData.DataStatus.LIVE) radioHeardAtMs[key] = now
        if (missed.getOrPut(key) { MissedLaunch() }.note(telemetry, now)) raiseMissedLaunch(key, now)
        look()
    }

    /** Hand the rows to the rules, and say what comes back: once a second. */
    public fun look() {
        val now = clock()
        if (lastLookMs?.let { abs(now - it) < PERIOD_MS } == true) return
        lastLookMs = now
        val voice = voiceKey()
        val landingCalled = announcer().landingCalled
        val facts = rows(now).map { factsOf(it, voice, landingCalled, now) }
        callouts.note(facts, now).forEach { announcer().say(it.spoken) }
    }

    // ── Which rocket the flight's callouts are about ─────────────────────

    /** The rocket whose frames the announcer was handed last. */
    private fun voiceKey(): RocketKey? {
        val session = fleet().voiceDevice()?.session ?: return null
        return session.voiceStreamRocketId?.let { RocketKey(session.identity.value.networkId ?: 0, it) }
    }

    /** For the announcer's `voiceRocket`. */
    public fun voiceRocket(): VoiceRocket? {
        val key = voiceKey() ?: return null
        val rows = rows(clock())
        val row = rows.firstOrNull { it.rocket.key == key } ?: return null
        return VoiceRocket(row.name, several(rows))
    }

    /** More than one rocket is shown.  Two boards in one rocket are one. */
    private fun several(rows: List<NamedRow>): Boolean = rows.distinctBy { it.name }.size > 1

    // ── A row as the rules take it ───────────────────────────────────────

    private fun factsOf(row: NamedRow, voice: RocketKey?, landingCalled: Boolean, nowMs: Long): RocketCallouts.Facts {
        val rocket = row.rocket
        val isVoice = voice != null && rocket.key == voice
        val phase = when (row.row.phase) {
            // A landing called from the prediction: it is down, out of range.
            DisplayPhase.BOOST, DisplayPhase.COAST, DisplayPhase.DESCENT ->
                if (isVoice && landingCalled) RocketCallouts.Facts.Phase.LANDED else RocketCallouts.Facts.Phase.FLIGHT
            DisplayPhase.LANDED -> RocketCallouts.Facts.Phase.LANDED
            DisplayPhase.OFF, DisplayPhase.POWER_OFF_SENT -> RocketCallouts.Facts.Phase.OFF
            DisplayPhase.WAITING, DisplayPhase.STARTING, DisplayPhase.CALIBRATING, DisplayPhase.ON_PAD,
            DisplayPhase.UNKNOWN,
            -> RocketCallouts.Facts.Phase.PAD
        }
        val heard = if (rocket.relays.isEmpty()) null else rocket.key?.let(radioHeardAtMs::get)
        return RocketCallouts.Facts(
            id = rocket.id.toString(), name = row.name, phase = phase,
            level = row.row.verdict.level, headline = row.row.verdict.headline,
            radioSilentMs = heard?.let { nowMs - it },
            lostAfterMs = LoraPadPacing.lostAfterMs(rocket.padGapMs),
            isVoice = isVoice,
            baseDown = rocket.relays.isNotEmpty() && rocket.relays.all { it.baseStation.session.droppedAtMs != null },
        )
    }

    // ── A launch nobody detected ─────────────────────────────────────────

    private fun raiseMissedLaunch(key: RocketKey, nowMs: Long) {
        val rows = rows(nowMs)
        // Not on the dashboard: somebody else's rocket, or one put away.
        val row = rows.firstOrNull { it.rocket.key == key } ?: return
        announcer().sayNow(
            VoiceWords.named(row.name.takeIf { several(rows) }, VoiceWords.LAUNCH_NOT_DETECTED),
        )
        _notice.value = MissedLaunchNotice(
            VoiceWords.LAUNCH_NOT_DETECTED_TITLE, VoiceWords.launchNotDetectedText(row.name),
        )
    }

    public companion object {
        /** How often the rows are looked at. */
        public const val PERIOD_MS: Long = 1_000
    }
}

/**
 * The rows of the dashboard as they stand now, for what has no screen: the
 * rockets of the pair on it, less the ones the flier hid.
 */
public fun FleetManager<DeviceSession>.dashboardRows(
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    nowMs: Long,
): List<NamedRow> = NamedRow.of(
    FleetDashboard.displayed(scopedRockets(), hiddenRocketKeys.value, shownRocket()), shownStation(),
    knownDevices.devices.value, store, syncer, fixes = emptyMap(), phone = null, nowMs, lostLinks.value,
)
