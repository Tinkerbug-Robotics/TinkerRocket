package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Subset of [FlightAnnouncer] that [DeviceSession] calls during telemetry
 * dispatch — the Kotlin twin of the iOS `TelemetryAnnouncer` protocol.
 * A seam rather than a concrete class so dispatch tests substitute a spy
 * without any speech engine, and so the dispatch logic in [DeviceSession]
 * can be exercised end-to-end (#138 regression coverage).
 */
public interface TelemetryAnnouncer {
    public fun processTelemetry(telemetry: TelemetryData)
    public fun reset()

    /**
     * Voice moved to another rocket's stream on the same base station (see
     * [VoiceRocketPolicy]). [baseline] is that rocket's last frame before the
     * one about to be processed, or null if none was heard.
     */
    public fun followStream(baseline: TelemetryData?)

    /**
     * A line that is not the flight's own ([RocketCallouts]): after whatever is
     * playing, never over it.
     */
    public fun say(text: String) {}

    /**
     * The landing of the flight it follows was called, from a landed frame or
     * from the prediction.
     */
    public val landingCalled: Boolean get() = false

    /**
     * The rocket it was last handed a frame of, over whichever link: a base
     * station that is back goes on with that flight, or hands over to another.
     */
    public var streamRocketId: Int?
        get() = null
        set(_) {}
}

/** The rocket the flight's callouts are about. */
public data class VoiceRocket(
    val name: String,
    /** More than one rocket is on the dashboard: a callout says which. */
    val several: Boolean,
)

/**
 * The speech engine seam. `:app` implements this over Android `TextToSpeech`
 * with audio-focus ducking; tests implement it with a list.
 *
 * iOS splits the same way in spirit (`AVSpeechSynthesizer` + delegate), but
 * keeps engine and policy in one class, which is why its announcer *policy*
 * has no unit tests. This seam is what buys them here.
 */
public interface AnnouncerSpeech {
    /** True while an utterance is playing (or queued in the engine). */
    public val isBusy: Boolean

    /**
     * Speak [text]. With [interrupt] the engine cancels anything currently
     * playing first (iOS `announceImmediate`); without it the engine speaks
     * it after whatever is playing.  A periodic readout is never left waiting
     * like that: the policy checks [isBusy] first and drops it.
     */
    public fun speak(text: String, interrupt: Boolean)

    /** Cancel any current utterance immediately. */
    public fun stop()
}

/**
 * Voice-callout policy for a rocket flight, ported from the iOS
 * `FlightAnnouncer` (minus `AVAudioSession`, which has no Android twin —
 * ducking is per-utterance audio focus and lives in the `:app` speaker).
 *
 * Announces burnout speed, altitude, apogee, recovery deployments, descent
 * rate/distance, and landing. Everything time-based runs off the injected
 * [clock] (milliseconds), same convention as [DeviceSession], so the whole
 * flight profile is testable under virtual time.
 *
 * Threading: [processTelemetry]/[reset] are called on the fleet dispatcher
 * (single-writer contract); [setEnabled]/[testVoice] may be called from the
 * UI. The mutable flight state is only ever touched from the fleet thread;
 * the enabled flag crosses threads via [StateFlow].
 *
 * With more than one rocket on the dashboard the events carry the rocket's name
 * in front, and a move to another rocket is said (#2157 `T11-S8`).  The words
 * that came with that pass are in [VoiceWords], and both apps run the cases in
 * tests_cpp/fixtures/app_behavior/voice_alerts.json.
 *
 * Callout policy, in flight order (all matching iOS):
 *  - **Liftoff**: the first frame of a flight, straight after one on the pad.
 *  - **Burnout**: when the board says its motor is out, above 10 m/s. With the
 *    top speed over Bluetooth; over the radio that follows by itself, because
 *    only every sixth frame carries it.
 *  - **Altitude** every 5 s, only INFLIGHT pre-apogee and only after burnout —
 *    during powered flight the values change too fast to be useful.
 *  - **Apogee**: on the alt_apo rising edge, with max altitude.
 *  - **Deployment** (#813): drogue and main, from the descent-rate step
 *    ([DeploymentWatcher]) — the only recovery signal carried on both the
 *    direct BLE link and the base-station relay. Interrupts, like apogee.
 *  - **Chute verdict**: the settled descent rate a few seconds after each
 *    deployment. "Good chute" only when it matches the profile; otherwise the
 *    bare rate, never an alarm word.
 *  - **Descent** every 10 s after apogee (first one 5 s after apogee).
 *  - **Landed**: on the landed_flag rising edge (state=LANDED fallback), with
 *    how far and which way from the captured launch location.
 *  - **Predicted landing**: when the link dies before the landed frame gets
 *    through, which is what usually happens at touchdown, the landing is
 *    called at the predicted touchdown instead ([TouchdownPredictor]).
 *
 * The direction word ("climbing"/"descending") comes from the SIGN of the
 * altitude rate, never from the apogee-phase flag — #235's bug was "climbing"
 * spoken during descent because `alt_apo` clears below ~15 m AGL near landing.
 */
public class FlightAnnouncer(
    private val speech: AnnouncerSpeech,
    initialEnabled: Boolean = false,
    /** Persistence hook (iOS: UserDefaults `voiceAnnouncementsEnabled`). */
    private val onEnabledChanged: (Boolean) -> Unit = {},
    private val clock: () -> Long = { System.currentTimeMillis() },
    /** Read per callout so a future settings toggle applies immediately. */
    private val unitSystem: () -> UnitSystem = { UnitSystem.METRIC },
    /**
     * The recovery settings of the rocket whose frame is processed (#813), read
     * per frame so a change applies immediately. Null when it is not known which
     * rocket that is — deployments are still announced, they just go ungraded.
     */
    private val recovery: () -> RecoveryProfile? = { null },
    /**
     * Which rocket the frames are of: its name, and whether the dashboard shows
     * more than this one.  Null when it is not known which rocket that is.
     * Read when a callout needs it, never per frame.
     */
    private val voiceRocket: () -> VoiceRocket? = { null },
    /**
     * A base station is connected: without one no real flight is called out.
     * Read when voice is switched on.
     */
    private val hasBaseStation: () -> Boolean = { true },
    /**
     * Run an action at a moment on [clock] (ms) on the fleet thread; calling
     * the returned function drops it. The predicted landing call is the one
     * callout that has to fire with no frame arriving. The default schedules
     * nothing: the base station's stale re-pushes (every 2 s) still make the
     * call, just later. Production schedules on the fleet scope.
     */
    private val schedule: (atMs: Long, action: () -> Unit) -> (() -> Unit) = { _, _ -> {} },
) : TelemetryAnnouncer {

    private val _enabled = MutableStateFlow(initialEnabled)
    public val enabled: StateFlow<Boolean> = _enabled.asStateFlow()

    // ── Flight state (fleet thread only) ─────────────────────────────────

    /** Previous frame for edge detection. Survives [reset], like iOS. */
    private var previous: TelemetryData? = null

    /** Launch position for the landed-callout horizontal distance. */
    private var launchLocation: Pair<Double, Double>? = null

    private var lastAltitudeAnnounceMs: Long = Long.MIN_VALUE / 2
    private var lastDescentAnnounceMs: Long = Long.MIN_VALUE / 2

    // One-shot events (reset by [isNewFlight])
    private var liftoffAnnounced = false

    /** When the last live frame was handed over, for [LIFTOFF_MAX_GAP_MS]. */
    private var lastLiveFrameMs: Long? = null
    /** The motor is out: its callout is made, or came too late to make. */
    private var pastBurnout = false
    private var apogeeAnnounced = false
    private var landedAnnounced = false

    /** The top speed reported just before this flight: the last flight's, on a
     *  board that had no fix to clear it with. */
    private var topSpeedBefore: Float? = null

    /** The fastest a frame of this flight has said it was going. */
    private var fastestHeard = 0f

    /** "Burnout" was said without the top speed: when, and what was reported then. */
    private var topSpeedDue: Pair<Long, Float?>? = null

    /** Recovery-event detector (#813). Self-guards on apogee/landing. */
    private val deployment = DeploymentWatcher()

    /** Predicted landing: the link usually dies at touchdown, before the
     *  landed frame gets through (see [TouchdownPredictor]). */
    private val touchdown = TouchdownPredictor()

    /** The last live descent frame, for the predicted call's distance. */
    private var lastLiveDescent: TelemetryData? = null

    /** The landing call came from the prediction, not a landed frame. */
    private var landingWasPredicted = false

    private var cancelLandingCall: (() -> Unit)? = null

    // ── Enable / test ────────────────────────────────────────────────────

    public fun setEnabled(value: Boolean) {
        if (_enabled.value == value) return
        _enabled.value = value
        onEnabledChanged(value)
        if (value) {
            // Audible confirmation at the current phone volume — without it
            // the toggle is silent and the operator can't tell voice works
            // until the first in-flight callout.
            announceImmediate(VoiceWords.ready(hasBaseStation()))
        } else {
            speech.stop()
        }
    }

    /** Spoken volume/voice check for the pre-flight ritual (long-press). */
    public fun testVoice() {
        announceImmediate("Voice check. Announcements are enabled.")
    }

    // ── Main entry point ─────────────────────────────────────────────────

    /** Called for every decoded telemetry frame of the voice device. */
    override fun processTelemetry(telemetry: TelemetryData) {
        if (!_enabled.value) {
            previous = telemetry
            if (telemetry.dataStatus == TelemetryData.DataStatus.LIVE) lastLiveFrameMs = clock()
            // A move made with voice off is not news once it is on.
            if (handoverPending) {
                handoverPending = false
                calledName = voiceRocket()?.name ?: calledName
            }
            return
        }
        if (handoverPending) {
            handoverPending = false
            noteHandover()
        }

        // Skip stale/syncing frames. When the rocket goes silent mid-flight
        // the BS keeps forwarding last-known telemetry with dataStatus=STALE —
        // the time-gated callouts would otherwise re-announce the same frozen
        // reading every interval forever.
        if (telemetry.dataStatus != TelemetryData.DataStatus.LIVE) {
            // Once the link is lost these re-pushes are the frames that keep
            // arriving. Only these: a live frame means the link is up, and it
            // makes its own landing call if it carries the landed flag.
            checkPredictedLanding()
            previous = telemetry
            return
        }

        val prev = previous
        val state = telemetry.state
        val prevMs = lastLiveFrameMs
        lastLiveFrameMs = clock()

        // Reset for a new flight; capture launch position.
        if (isNewFlight(telemetry, prev)) {
            resetFlightState()
            captureLaunchLocation(telemetry)
        }
        if (state == "INFLIGHT" && prev != null && prev.state != "INFLIGHT") topSpeedBefore = prev.maxSpeedMps

        // Late capture on the launch flag if PRELAUNCH had no fix yet.  On the
        // way up only, while it is still over the pad: a first fix in the
        // descent is not where it left, and "of the pad" would be wrong.
        if (telemetry.launchFlag && launchLocation == null &&
            !telemetry.pastApogee && !telemetry.landedFlag && state != "LANDED"
        ) {
            captureLaunchLocation(telemetry)
        }

        checkLiftoff(telemetry, prev, prevMs)

        // INFLIGHT, pre-apogee.
        if (state == "INFLIGHT" && !telemetry.pastApogee) {
            checkBurnout(telemetry, prev, prevMs)
            if (pastBurnout) {
                checkTopSpeed(telemetry)
                checkPeriodicAltitude(telemetry)
            }
        }

        // Apogee rising edge.
        if (telemetry.altApo && !(prev?.altApo ?: false) && !apogeeAnnounced) {
            apogeeAnnounced = true
            val alt = telemetry.maxAltM
                ?.let { SpokenUnits.altitude(it.toDouble(), unitSystem()) }
                ?: "altitude unknown"
            announceImmediate(withName("Apogee. $alt"))
            // First descent callout 5 s after apogee, not the full 10 s.
            lastDescentAnnounceMs = clock() - (DESCENT_INTERVAL_MS - 5_000)
        }

        // Recovery events (#813) before the cadence callout: a deployment
        // should pre-empt the periodic descent readout, not race it.
        checkDeployment(telemetry, state)

        // Descent callouts (after apogee, before landed).
        if (telemetry.pastApogee && !telemetry.landedFlag && state == "INFLIGHT") {
            trackDescentForLandingCall(telemetry)
            checkDescentCallout(telemetry)
        }

        // Landing: flag edge, else the state transition as fallback.
        if (telemetry.landedFlag || state == "LANDED") clearLandingCall()
        if (telemetry.landedFlag && !(prev?.landedFlag ?: false) && !landedAnnounced) {
            landedAnnounced = true
            announceImmediate(landingCall(VoiceWords.LANDED, telemetry))
        } else if (state == "LANDED" && prev?.state != "LANDED" && !landedAnnounced) {
            landedAnnounced = true
            announceImmediate(landingCall(VoiceWords.LANDED, telemetry))
        }

        previous = telemetry
    }

    override var streamRocketId: Int? = null

    /** Reset when disconnecting or starting a new flight. */
    override fun reset() {
        resetFlightState()
        streamRocketId = null
        lastLiveFrameMs = null
        // Whichever rocket is heard next may be another one.
        handoverPending = true
        speech.stop()
    }

    // ── Which rocket ─────────────────────────────────────────────────────

    /** The rocket the callouts were last about, by name. */
    private var calledName: String? = null

    /** The stream may be another rocket's since the last frame: the first frame
     *  says so, once it is known which rocket it is of. */
    private var handoverPending = true

    /**
     * The callouts moved to another rocket.  Said only where the dashboard shows
     * more than one: with one rocket there is nothing to tell apart.
     */
    private fun noteHandover() {
        val rocket = voiceRocket() ?: return
        val called = calledName
        if (rocket.several && called != null && called != rocket.name) {
            announceImmediate(VoiceWords.nowCalling(rocket.name))
        }
        calledName = rocket.name
    }

    /**
     * An event with its rocket in front, where more than one is shown.  The
     * readouts every few seconds carry no name: the event before them did.
     */
    private fun withName(callout: String): String {
        val rocket = voiceRocket()
        if (rocket != null) calledName = rocket.name
        return VoiceWords.named(rocket?.takeIf { it.several }?.name, callout)
    }

    // ── Lines that are not the flight's own ──────────────────────────────

    override fun say(text: String) {
        if (_enabled.value) speech.speak(text, interrupt = false)
    }

    override val landingCalled: Boolean get() = landedAnnounced

    /**
     * Start following another rocket's stream ([VoiceRocketPolicy]) — iOS
     * `FlightAnnouncer.followStream`.
     *
     * The one-shots and detectors were tracking the previous rocket's flight,
     * so they start over. Without that, a rocket that flew earlier leaves
     * apogee and landing marked as announced, and the next flight calls
     * neither. [baseline] becomes the edge reference: a computer already past
     * apogee or landed does not re-announce it at the switch, which a frame
     * from the other rocket as the reference would cause.
     *
     * The pad position carries over unless the baseline gives a fresh one:
     * rockets fly from one site, and a computer picked up mid-flight has no
     * pad fix of its own. Picked up after burnout, that is not called but the
     * altitude cadence it gates runs. Picked up past apogee or landed, those
     * count as said: the live apogee votes toggle in descent (the V9's did on
     * 2026-11-21), and each toggle would otherwise be a fresh "Apogee".
     * Anything still playing finishes.
     */
    override fun followStream(baseline: TelemetryData?) {
        val pad = launchLocation
        resetFlightState()
        launchLocation = pad
        previous = baseline
        handoverPending = true
        // The voice only moves to a rocket that is being heard: its last frame
        // counts as just heard, so a launch on the very next one is called.
        lastLiveFrameMs = if (baseline == null) null else clock()
        val b = baseline ?: return
        if (!b.launchFlag && b.state != "INFLIGHT") captureLaunchLocation(b)
        if (b.pastApogee) apogeeAnnounced = true
        if (b.landedFlag || b.state == "LANDED") landedAnnounced = true
    }

    // ── Event detectors ──────────────────────────────────────────────────

    /**
     * What was said of the flight before is behind it. PRELAUNCH says so for a
     * rocket on the pad, but it needs a GNSS fix: indoors a simulated flight
     * goes from READY to INFLIGHT, and a second one stayed mute. So does a
     * simulation's start, and its Stop, after which nothing may be called of a
     * descent that was broken off.
     */
    private fun isNewFlight(telemetry: TelemetryData, prev: TelemetryData?): Boolean {
        val state = telemetry.state
        if (state == "PRELAUNCH") return prev?.state != "PRELAUNCH"
        if (prev == null) return false
        if (telemetry.simActive) {
            // Started; or started again, its Stop unheard over the radio.
            return if (prev.simActive) prev.state == "LANDED" && state != "LANDED" else prev.state != "INFLIGHT"
        }
        // A frame that only lost the flag is the same flight.
        return prev.simActive && state != "INFLIGHT" && state != "LANDED"
    }

    /**
     * The first frame of a flight, straight after one on the pad.  A flight
     * joined later (voice switched on, a link that came back) has no liftoff to
     * call: its frame before was no pad frame, or an old one.
     */
    private fun checkLiftoff(telemetry: TelemetryData, prev: TelemetryData?, prevMs: Long?) {
        if (liftoffAnnounced) return
        val state = telemetry.state
        if (!telemetry.launchFlag && state != "INFLIGHT") return
        // Whatever the frame before was, this flight's liftoff is behind it.
        liftoffAnnounced = true
        if (state == "LANDED" || telemetry.landedFlag || telemetry.pastApogee) return
        if (prev == null || prev.dataStatus != TelemetryData.DataStatus.LIVE || prev.launchFlag) return
        if (prev.state != "READY" && prev.state != "PRELAUNCH") return
        if (prevMs == null || clock() - prevMs > LIFTOFF_MAX_GAP_MS) return
        announceImmediate(withName(VoiceWords.LIFTOFF))
    }

    /**
     * The board says when its motor is out, in the frames that come twice a
     * second. It used to be read from the top speed, which rises and then stays:
     * over the radio that comes every 3 s, a short burn is over between two of
     * them, and nothing was said until apogee.
     */
    private fun checkBurnout(telemetry: TelemetryData, prev: TelemetryData?, prevMs: Long?) {
        val e = telemetry.velE
        val n = telemetry.velN
        val u = telemetry.velU
        if (e != null && n != null && u != null) fastestHeard = maxOf(fastestHeard, sqrt(e * e + n * n + u * u))
        if (pastBurnout || !telemetry.burnoutFlag) return
        // A board that was lifted off the bench burned nothing.
        val speed = maxOf(fastestHeard, telemetry.altitudeRate ?: 0f, topSpeed(telemetry) ?: 0f)
        if (speed <= BURNOUT_MIN_SPEED_MPS) return
        pastBurnout = true
        // Joined later, or after a gap: the moment has gone by.
        if (prev == null || prev.burnoutFlag || prevMs == null || clock() - prevMs > BURNOUT_MAX_GAP_MS) return

        val relayed = (telemetry.sourceRocketId ?: 0) > 0
        val top = if (relayed) null else topSpeed(telemetry)
        announceImmediate(withName(if (top == null) "Burnout" else "Burnout. ${maxSpeedPhrase(top)}"))
        if (relayed) topSpeedDue = clock() to telemetry.maxSpeedMps
    }

    /** The top speed that was not in yet at burnout: said when the radio brings
     *  a new one, or when it would have. */
    private fun checkTopSpeed(telemetry: TelemetryData) {
        val (sinceMs, reported) = topSpeedDue ?: return
        val top = topSpeed(telemetry) ?: return
        val isNew = reported == null || abs(top - reported) >= SAME_SPEED_MPS
        if (speech.isBusy || (!isNew && clock() - sinceMs < TOP_SPEED_WAIT_MS)) return
        topSpeedDue = null
        announce(maxSpeedPhrase(top))
        // An altitude that comes round while this is spoken would be dropped.
        lastAltitudeAnnounceMs = maxOf(lastAltitudeAnnounceMs, clock() - ALTITUDE_INTERVAL_MS + 3_000)
    }

    /** This flight's top speed, as far as the board has reported it: null while
     *  it is the number from before the flight, or less than was already heard. */
    private fun topSpeed(telemetry: TelemetryData): Float? {
        val top = telemetry.maxSpeedMps ?: return null
        val before = topSpeedBefore
        return when {
            top <= BURNOUT_MIN_SPEED_MPS -> null
            before != null && abs(top - before) < SAME_SPEED_MPS -> null
            top < fastestHeard - 1f -> null   // the radio rounds it to 1 m/s
            else -> top
        }
    }

    private fun maxSpeedPhrase(mps: Float): String =
        "Max speed " + SpokenUnits.speed(mps.toDouble(), unitSystem())

    /**
     * Drogue and main deployment, detected from the descent-rate curve — the
     * only signal present on BOTH the direct BLE link and the base-station
     * relay (see [DeploymentWatcher]).
     *
     * The deployment itself interrupts, because it is the callout the flyer is
     * waiting for. The verdict arrives a few seconds later on the ordinary
     * path, once the rate has settled enough to be worth quoting.
     */
    private fun checkDeployment(telemetry: TelemetryData, state: String) {
        val event = deployment.step(
            nowMs = clock(),
            altitudeRateMps = telemetry.altitudeRate,
            altAglM = telemetry.pressureAlt,
            afterApogee = telemetry.pastApogee,
            landed = telemetry.landedFlag || state == "LANDED",
            profile = recovery(),
        ) ?: return

        when (event) {
            is DeploymentEvent.Deployed -> {
                announceImmediate(withName(deployedPhrase(event.kind)))
                // Hold the cadence off so the readout that follows is the
                // verdict, not a periodic callout carrying the same number.
                lastDescentAnnounceMs = clock()
            }
            is DeploymentEvent.Verdict -> {
                announce(verdictPhrase(event))
                lastDescentAnnounceMs = clock()
            }
        }
    }

    private fun deployedPhrase(kind: DeploymentKind): String = when (kind) {
        DeploymentKind.DROGUE -> "Drogue out."
        DeploymentKind.MAIN -> "Main out."
        DeploymentKind.CHUTE -> "Chute out."
    }

    /**
     * A nominal rate earns the words "good chute"; anything else is reported as
     * the bare number (#813). Saying "no chute" at 200 m changes nothing the
     * flyer can do and is the callout most likely to be wrong — the rate itself
     * is the honest signal, and they can judge it.
     */
    private fun verdictPhrase(v: DeploymentEvent.Verdict): String {
        val rate = SpokenUnits.speed(v.rateMps, unitSystem())
        return if (v.nominal) "Good chute, descending $rate" else "Descending $rate"
    }

    private fun checkPeriodicAltitude(telemetry: TelemetryData) {
        val now = clock()
        if (now - lastAltitudeAnnounceMs < ALTITUDE_INTERVAL_MS) return
        val alt = telemetry.pressureAlt ?: return
        lastAltitudeAnnounceMs = now
        announce(altitudeWithRatePhrase(alt, telemetry.altitudeRate))
    }

    private fun checkDescentCallout(telemetry: TelemetryData) {
        val now = clock()
        if (now - lastDescentAnnounceMs < DESCENT_INTERVAL_MS) return
        val alt = telemetry.pressureAlt ?: return
        lastDescentAnnounceMs = now
        announce(altitudeWithRatePhrase(alt, telemetry.altitudeRate))
    }

    // ── Predicted landing ────────────────────────────────────────────────

    /**
     * One live descent frame: refresh the prediction and push the landing call
     * back to when it is now due. While frames keep coming the call keeps
     * moving, so it only fires once the link has gone quiet.
     */
    private fun trackDescentForLandingCall(telemetry: TelemetryData) {
        // A live frame from well off the ground after a predicted call: the
        // link came back and the rocket is still flying, so the prediction was
        // early. Take the call back and let the real landing make it.
        val alt = telemetry.pressureAlt
        if (landingWasPredicted && alt != null && alt > DeploymentWatcher.MIN_AGL_M) {
            landingWasPredicted = false
            landedAnnounced = false
        }
        touchdown.observe(clock(), telemetry.pressureAlt, telemetry.altitudeRate, recovery())
        lastLiveDescent = telemetry
        if (landedAnnounced) return
        val due = touchdown.callDueMs ?: return
        cancelLandingCall?.invoke()
        cancelLandingCall = schedule(due) { checkPredictedLanding() }
    }

    /**
     * Make the landing call from the prediction once it is due and the link
     * has gone quiet. The landed frame that arrives minutes later, once
     * someone walks into range, then finds the call already made.
     */
    private fun checkPredictedLanding() {
        if (!_enabled.value || landedAnnounced) return
        val due = touchdown.callDueMs ?: return
        if (clock() < due) return
        val last = lastLiveDescent ?: return
        landedAnnounced = true
        landingWasPredicted = true
        clearLandingCall()
        announceImmediate(landingCall(VoiceWords.PREDICTED_LANDING, last))
    }

    private fun clearLandingCall() {
        cancelLandingCall?.invoke()
        cancelLandingCall = null
    }

    // ── Phrasing ─────────────────────────────────────────────────────────

    private fun altitudeWithRatePhrase(alt: Float, rate: Float?): String {
        val altStr = SpokenUnits.altitude(alt.toDouble(), unitSystem())
        val word = rate?.let { climbDescendWord(it) }
        return if (rate != null && word != null) {
            "$altStr, $word ${SpokenUnits.speed(abs(rate).toDouble(), unitSystem())}"
        } else {
            altStr
        }
    }

    /**
     * "Landed. 1900 feet north-east of the pad" (#2157 `T06-S9`): how far and
     * which way, from where it left.  The bare word with no pad or no fix.
     */
    private fun landingCall(word: String, telemetry: TelemetryData): String =
        withName(VoiceWords.landing(word, fromPad(telemetry)))

    private fun fromPad(telemetry: TelemetryData): String? {
        val launch = launchLocation ?: return null
        val lat = telemetry.latitude ?: return null
        val lon = telemetry.longitude ?: return null
        if (lat.isNaN() || lon.isNaN()) return null
        return VoiceWords.fromPad(
            DriftCast.haversineM(launch.first, launch.second, lat, lon),
            DriftCast.bearingDeg(launch.first, launch.second, lat, lon),
            unitSystem(),
        )
    }

    private fun captureLaunchLocation(telemetry: TelemetryData) {
        val lat = telemetry.latitude ?: return
        val lon = telemetry.longitude ?: return
        if (lat.isNaN() || lon.isNaN()) return
        launchLocation = lat to lon
    }

    // ── Speech routing ───────────────────────────────────────────────────

    /**
     * Periodic announcement: skipped if the engine is mid-utterance — the
     * next scheduled callout will carry fresher data than a queued stale one.
     */
    private fun announce(message: String) {
        if (speech.isBusy) return
        speech.speak(message, interrupt = false)
    }

    /** Critical announcement: cancels current speech and speaks now. */
    private fun announceImmediate(message: String) {
        speech.speak(message, interrupt = true)
    }

    // ── State reset ──────────────────────────────────────────────────────

    private fun resetFlightState() {
        liftoffAnnounced = false
        pastBurnout = false
        apogeeAnnounced = false
        landedAnnounced = false
        topSpeedBefore = null
        fastestHeard = 0f
        topSpeedDue = null
        lastAltitudeAnnounceMs = Long.MIN_VALUE / 2
        lastDescentAnnounceMs = Long.MIN_VALUE / 2
        launchLocation = null
        deployment.reset()
        touchdown.reset()
        lastLiveDescent = null
        landingWasPredicted = false
        clearLandingCall()
    }

    public companion object {
        /** Stored voice setting's key, the same name as the iOS UserDefaults key. */
        public const val ENABLED_KEY: String = "voiceAnnouncementsEnabled"

        /**
         * Voice is on until the user turns it off (iOS `enabledByDefault`).
         * A stored choice, on or off, always wins; only a phone that never
         * set it gets this.
         */
        public const val ENABLED_BY_DEFAULT: Boolean = true

        /**
         * "Liftoff" is said on the first frame of a flight only when the frame
         * before it, on the pad, is no older than this: after a longer gap the
         * rocket has been flying for a while, and the word would be late.
         */
        public const val LIFTOFF_MAX_GAP_MS: Long = 30_000

        private const val ALTITUDE_INTERVAL_MS: Long = 5_000
        private const val DESCENT_INTERVAL_MS: Long = 10_000
        private const val BURNOUT_MIN_SPEED_MPS: Float = 10f

        /** After a longer gap than this, burnout is no news. */
        private const val BURNOUT_MAX_GAP_MS: Long = 5_000

        /** The radio brings the top speed every 3 s; a second more covers a
         *  frame that was held back. */
        private const val TOP_SPEED_WAIT_MS: Long = 4_000
        private const val SAME_SPEED_MPS: Float = 0.5f

        /**
         * Direction word for a SIGNED altitude rate, or null within the
         * deadband (near-level → omit). Single source of truth so a spoken
         * direction can never contradict the rate's sign (#235).
         */
        public fun climbDescendWord(rate: Float, deadband: Float = 1.0f): String? = when {
            rate > deadband -> "climbing"
            rate < -deadband -> "descending"
            else -> null
        }
    }
}
