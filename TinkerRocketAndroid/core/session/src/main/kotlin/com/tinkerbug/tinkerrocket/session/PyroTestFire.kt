package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.protocol.RadioPyroReport
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.pyroContinuityOf
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.drop
import kotlinx.coroutines.flow.filterNotNull
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch

/**
 * One test fire of one pyro channel (#1650; iOS `PyroTestView`'s state
 * machine, with its video from #1673).
 *
 * FIRE starts a 10 s countdown with STOP available throughout: it also stops
 * when the app is covered or left ([covered]).  At T-5 the
 * [recorder] starts a clip and rocket logging starts if it is off.  At T-0
 * the fire goes out only if
 * every guard still holds, re-checked at that instant
 * ([DeviceSession.pyroNoFireText]): nothing in [PyroTestBlock], and on a
 * base-station link the followed rocket heard live within 3 s.  What the rocket
 * refuses over the radio nothing else would say.
 *
 * Five seconds after the fire, the clip and the logging this test started
 * are stopped, and on a base-station link continuity is tested again.  A
 * fired charge burns the match open, and the LoRa downlink has no fired bit,
 * so continuity going from present to open with the fire is what tells the
 * operator whether it is safe to walk up ([verdictOf]).  On its own link the
 * rocket reports the fire itself ([directResult]).
 *
 * The clip, as on iOS: STOP, a T-0 abort and [close] stop it too, and the
 * part recorded is still saved; [State.video] says what became of this run's
 * clip.  With nothing to record with (no [recorder], no camera, or camera
 * access refused) the run goes on without video.  A clip that fails before
 * T-0 ends the run with no fire; one that fails after the fire lets the
 * post-fire window finish, so the logging stop and the re-test still happen.
 *
 * Everything runs on [scope]; the screen owns it and calls [close] when it
 * goes away.
 */
public class PyroTestFire(
    private val session: DeviceSession,
    /**
     * The rocket this test was opened for, and its channel.  The #1052 heal can
     * re-pin the focus to another rocket on the air: FIRE, the fire itself and
     * the verdict all ask whether it is still this one.
     */
    public val target: PyroTestTarget,
    private val scope: CoroutineScope,
    private val recorder: PyroTestRecorder? = null,
) {
    public enum class Phase {
        IDLE,

        /** Counting down to the fire; STOP aborts. */
        COUNTDOWN,

        /** The fire command went out; waiting before the re-test. */
        AFTER_FIRE,

        /** This run is over: fired, or stopped short with [State.error]. */
        DONE,
    }

    public data class State(
        val phase: Phase = Phase.IDLE,
        val secondsRemaining: Int = COUNTDOWN_S,
        val afterFireRemaining: Int = AFTER_FIRE_S,
        /** Why this run stopped short, or null. */
        val error: String? = null,
        /** The fire command went out this run. */
        val fired: Boolean = false,
        /**
         * The re-test after this run's fire was refused. No reading came after
         * the fire, and what the rocket still reports is from before it.
         */
        val retestRefused: Boolean = false,
        /**
         * What the channel read right before this run's fire.  Open after it
         * means that the charge fired only if this is [PyroContinuity.PRESENT].
         */
        val continuityAtFire: PyroContinuity = PyroContinuity.NO_DATA,
        /**
         * The channel showed FIRED during this run's countdown: it then still
         * does after the fire, and proves nothing.
         */
        val firedBefore: Boolean = false,
        /** Rocket logging is on because this test turned it on. */
        val startedLogging: Boolean = false,
        /** This run's clip. */
        val video: Video = Video.NONE,
        /** The saved clip's file name, once [Video.SAVED]. */
        val videoName: String? = null,
        /** Why the clip was lost, once [Video.FAILED]. */
        val videoError: String? = null,
    )

    /** What became of this run's clip (iOS `VideoOutcome`, #838 item 2). */
    public enum class Video {
        /** No clip yet this run: it starts at T-5. */
        NONE,

        RECORDING,

        /** Stopped; the clip is being saved. */
        SAVING,

        SAVED,

        /** The clip was lost: see [State.videoError]. */
        FAILED,

        /** Nothing to record with: this run goes on without video. */
        NOT_RECORDED,
    }

    /** The stand-back answer after a fire over LoRa. */
    public enum class Verdict {
        /** Continuity is being tested again. */
        RETESTING,

        /** Present right before the fire, open after it: it fired. */
        FIRED,

        /**
         * Open, but not seen present right before the fire: it may have been
         * open all along, with a loose igniter lead for example.
         */
        MAYBE_OPEN_BEFORE,

        /** Continuity is still measured: the charge may not have fired. */
        STILL_PRESENT,

        /** The link went stale or the focus moved: nothing can be said. */
        LINK_LOST,

        /** Live, but no fresh measurement came back. */
        NO_READING,
    }

    private val _state = MutableStateFlow(State())
    public val state: StateFlow<State> = _state.asStateFlow()

    private val channel: Int get() = target.channel

    private var ticker: Job? = null
    private var refusalWatch: Job? = null

    /** Counts runs, so a clip from an earlier run cannot report into this one. */
    private var run = 0

    /**
     * Test continuity once, before anything can fire
     * (iOS onAppear).  The refusal watch starts here: a cmd-36 refusal that
     * arrives mid-run aborts it.
     */
    public fun open() {
        refusalWatch?.cancel()
        refusalWatch = scope.launch {
            // drop(1): a refusal from before this screen opened is not ours.
            launch { session.contTestRefusal.drop(1).filterNotNull().collect { onRetestRefusal(it) } }
            session.pyroTestRefusal.drop(1).filterNotNull().collect { onRefusal(it) }
        }
        if (session.reaches(target.boardId)) session.sendPyroContTest(channel)
    }

    /** Start the countdown.  Does nothing while blocked or already running. */
    public fun fire() {
        if (session.pyroTestBlock(target.boardId) != null) return
        val phase = _state.value.phase
        if (phase == Phase.COUNTDOWN || phase == Phase.AFTER_FIRE) return
        // Per run: an old error, fired flag, count or clip must not carry over.
        run++
        _state.update { State(phase = Phase.COUNTDOWN, startedLogging = it.startedLogging) }
        ticker?.cancel()
        ticker = scope.launch {
            while (true) {
                delay(1_000)
                if (!tick()) break
            }
        }
    }

    /**
     * Abort the countdown: nothing is sent, and the clip and the logging this
     * test started stop.  The part of the clip recorded is still saved.
     */
    public fun safe() {
        ticker?.cancel()
        ticker = null
        stopLoggingIfStarted()
        stopRecording()
        _state.update { it.copy(phase = Phase.IDLE, secondsRemaining = COUNTDOWN_S) }
    }

    /**
     * Something covers the screen, or the app is left: the clock would run on
     * behind a lock screen or a call, where nobody can stop it.  After the fire
     * the window runs to its end.
     */
    public fun covered() {
        if (_state.value.phase != Phase.COUNTDOWN) return
        safe()
        _state.update { it.copy(error = PyroTestText.COVERED) }
    }

    /** The screen is going away: stop the clock, the clip, and any logging this test started. */
    public fun close() {
        ticker?.cancel()
        ticker = null
        refusalWatch?.cancel()
        refusalWatch = null
        stopLoggingIfStarted()
        stopRecording()
    }

    /**
     * The post-fire answer on a base-station link, or null when there is
     * none to give: not a relay, not done, or nothing was fired.
     */
    public fun verdict(continuity: PyroContinuity): Verdict? = verdict(
        retesting = session.contTestPending(channel),
        connected = session.isConnected.value,
        dataStatus = session.effectiveDataStatus.value,
        focusRocketId = session.focusRocketId.value,
        continuity = continuity,
    )

    /** [verdict] from values a screen has already collected. */
    public fun verdict(
        retesting: Boolean,
        connected: Boolean,
        dataStatus: TelemetryData.DataStatus,
        focusRocketId: Int?,
        continuity: PyroContinuity,
    ): Verdict? {
        val s = _state.value
        if (!session.isBaseStation || s.phase != Phase.DONE || !s.fired) return null
        if (retesting) return Verdict.RETESTING
        val liveAndSameRocket = connected && dataStatus == TelemetryData.DataStatus.LIVE &&
            focusRocketId == target.boardId
        // After a refused re-test the rocket still reports the reading from
        // before the fire, which says nothing about the charge now.
        val after = if (s.retestRefused) PyroContinuity.NO_DATA else continuity
        return verdictOf(liveAndSameRocket, before = s.continuityAtFire, after = after)
    }

    /**
     * Whether the rocket on its own link fired the channel, or null when there
     * is nothing to say: a relay, not done, or nothing was sent.  It follows
     * the readings: the board measures the channel again by itself.
     *
     * @param firedNow whether the channel shows FIRED.
     */
    public fun directResult(firedNow: Boolean, continuity: PyroContinuity): PyroDirectResult? {
        val s = _state.value
        if (session.isBaseStation || s.phase != Phase.DONE || !s.fired) return null
        return PyroDirectResult.of(was = s.firedBefore, now = firedNow, before = s.continuityAtFire, after = continuity)
    }

    /**
     * Through a base station, what the rocket itself says of the fire
     * ([PyroDirectResult.relayed]).  Null where it says nothing, or [verdict]
     * has something to say first; [verdict] then stands.
     */
    public fun relayedResult(
        verdict: Verdict?, report: RadioPyroReport?, continuity: PyroContinuity,
    ): PyroDirectResult? {
        if (verdict == null || verdict == Verdict.RETESTING || verdict == Verdict.LINK_LOST) return null
        val s = _state.value
        val after = if (s.retestRefused) PyroContinuity.NO_DATA else continuity
        return PyroDirectResult.relayed(channel, s.firedBefore, report, s.continuityAtFire, after)
    }

    /** One second of the run; false ends the clock. */
    private fun tick(): Boolean {
        val s = _state.value
        return when (s.phase) {
            Phase.COUNTDOWN -> {
                val left = s.secondsRemaining - 1
                val shown = channel in PadVerdict.firedChannels(session.telemetry.value, relayed = session.isBaseStation)
                _state.update { it.copy(secondsRemaining = left, firedBefore = it.firedBefore || shown) }
                if (left == LOGGING_AT_S) {
                    startLoggingIfOff()
                    startRecording()
                }
                if (left <= 0) fireNow() else true
            }
            Phase.AFTER_FIRE -> {
                val left = s.afterFireRemaining - 1
                _state.update { it.copy(afterFireRemaining = left) }
                if (left > 0) return true
                stopLoggingIfStarted()
                stopRecording()
                // Only while the base station still follows the rocket that
                // fired: a re-test would otherwise arm the other rocket, and
                // the verdict already says it cannot confirm.
                if (session.isBaseStation && session.reaches(target.boardId)) {
                    session.sendPyroContTest(channel)
                }
                _state.update { it.copy(phase = Phase.DONE) }
                false
            }
            else -> false
        }
    }

    /** T-0: every guard again, at the instant, then the fire. */
    private fun fireNow(): Boolean {
        session.pyroNoFireText(target.boardId)?.let {
            stopShort(it)
            return false
        }
        val before = lastReading()
        session.sendPyroFire(channel)
        _state.update {
            it.copy(
                phase = Phase.AFTER_FIRE, fired = true, afterFireRemaining = AFTER_FIRE_S,
                continuityAtFire = before,
            )
        }
        return true
    }

    /**
     * What the last frame says of the channel.  At T-0 that frame is recent:
     * [DeviceSession.pyroCommandPathReady] just said so.  Not
     * [DeviceSession.pyroContinuity], whose freshness is renewed only every
     * 2 s: right after a gap in the frames it still says NO_DATA, and a good
     * fire could then never be confirmed.
     */
    private fun lastReading(): PyroContinuity = pyroContinuityOf(
        telemetry = session.telemetry.value,
        channel = channel,
        isConnected = true,
        dataStatus = TelemetryData.DataStatus.LIVE,
        isBaseStation = session.isBaseStation,
        telemetryAgeMs = 0,
    )

    private fun stopShort(error: String) {
        ticker = null
        stopLoggingIfStarted()
        stopRecording()
        _state.update { it.copy(phase = Phase.DONE, error = error) }
    }

    /**
     * The out computer refused this channel's fire. The guards catch a rail
     * that is off, but not every reason is one the phone can see first (a pack
     * too high for the board), so abort as STOP does and say why.
     *
     * A board that was busy says so late, after the post-fire window: that run
     * is over, but its fire never happened, so it gets the reason too, and an
     * open channel is no sign of a fire.
     */
    private fun onRefusal(refusal: PyroTestRefusal) {
        if (refusal.cmd != 36 || refusal.channel != channel) return
        val s = _state.value
        when (s.phase) {
            Phase.COUNTDOWN, Phase.AFTER_FIRE -> safe()
            Phase.DONE -> if (!s.fired) return
            Phase.IDLE -> return
        }
        _state.update {
            it.copy(error = pyroFireRefusalText(refusal.reason), continuityAtFire = PyroContinuity.NO_DATA)
        }
    }

    private fun onRetestRefusal(refusal: PyroTestRefusal) {
        if (refusal.channel != channel) return
        _state.update { if (it.fired) it.copy(retestRefused = true) else it }
    }

    /**
     * Only if the rocket is not logging already, and remembered, so the stop
     * afterwards never ends a log the operator started (#385, #560).
     */
    private fun startLoggingIfOff() {
        if (session.telemetry.value.rocketLoggingActive) return
        session.setRocketLoggingForTest(true)
        _state.update { it.copy(startedLogging = true) }
    }

    private fun stopLoggingIfStarted() {
        if (!_state.value.startedLogging) return
        session.setRocketLoggingForTest(false)
        _state.update { it.copy(startedLogging = false) }
    }

    /** T-5: start this run's clip, or note there is nothing to record with. */
    private fun startRecording() {
        val thisRun = run
        val started = recorder?.start { end -> scope.launch { onRecordingEnd(thisRun, end) } } ?: false
        _state.update { it.copy(video = if (started) Video.RECORDING else Video.NOT_RECORDED) }
    }

    /** Stop this run's clip if it is still recording; it is saved next. */
    private fun stopRecording() {
        if (_state.value.video != Video.RECORDING) return
        recorder?.stop()
        _state.update { it.copy(video = Video.SAVING) }
    }

    /**
     * The clip of run [ofRun] was saved or lost.  A clip lost before T-0 ends
     * the run with no fire (iOS `RecordingFailureStep.endBeforeFire`);
     * anywhere else only the clip's line changes.
     */
    private fun onRecordingEnd(ofRun: Int, end: RecordingEnd) {
        if (ofRun != run) return
        when (end) {
            is RecordingEnd.Saved ->
                _state.update { it.copy(video = Video.SAVED, videoName = end.name, videoError = null) }
            is RecordingEnd.Failed -> {
                _state.update { it.copy(video = Video.FAILED, videoName = null, videoError = end.reason) }
                if (_state.value.phase == Phase.COUNTDOWN) {
                    ticker?.cancel()
                    stopShort("Video recording failed — no fire command sent")
                }
            }
        }
    }

    public companion object {
        public const val COUNTDOWN_S: Int = 10

        /** Rocket logging starts at T-5, so the fire is in the log. */
        public const val LOGGING_AT_S: Int = 5

        /** How long after the fire before the re-test. */
        public const val AFTER_FIRE_S: Int = 5

        /**
         * The stand-back verdict (iOS `PyroFireVerdict.of`), from what the
         * channel read right before the fire and what it reads now.  "Fired"
         * takes present, then open, on a live stream from the same rocket.
         * The change is the proof: a channel can be open all along, and a
         * re-test lost on the air leaves the reading from before the fire.
         * Everything else says "treat it as live", never green.
         */
        public fun verdictOf(
            liveAndSameRocket: Boolean,
            before: PyroContinuity,
            after: PyroContinuity,
        ): Verdict = when {
            !liveAndSameRocket -> Verdict.LINK_LOST
            after == PyroContinuity.PRESENT -> Verdict.STILL_PRESENT
            after != PyroContinuity.OPEN -> Verdict.NO_READING
            before == PyroContinuity.PRESENT -> Verdict.FIRED
            else -> Verdict.MAYBE_OPEN_BEFORE
        }
    }
}
