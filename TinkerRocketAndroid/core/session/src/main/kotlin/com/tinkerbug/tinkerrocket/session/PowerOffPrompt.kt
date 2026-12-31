package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.DataStatus
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.SensorHealth

/**
 * What Power off asks first, every time (user, 2026-12-28), when it cannot be
 * used, and what is said when the board stayed on.
 *
 * The question must always open and always work, on old data too: a link that
 * has gone quiet must not keep anyone from making the rocket safe.  The board
 * has the last word: it refuses in flight, and says so to nobody.
 *
 * iOS twin: PowerOffPrompt.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pinned_rows.json ("powerOff" and
 * "powerOffWatch"), words included.
 *
 * @param t the newest frame of the board's own link
 * @param staleAgeSec its age while the stream is not live, else null
 * @param transferring a file is on its way, and the board does nothing else
 *   until that ends ([DeviceSession.isBusyWithFile])
 */
public class PowerOffPrompt(name: String, t: TelemetryData, staleAgeSec: Double?, transferring: Boolean) {
    public val title: String = "Power off $name?"
    public val lines: List<String> = lines(t, staleAgeSec, transferring)
    public val message: String get() = lines.joinToString("\n\n")

    public companion object {
        /**
         * Why Power off cannot be used, line by line; null while it can.  Only
         * on a live frame: an old one that says "in flight" may be of a rocket
         * that has long since landed, and then the board decides.
         */
        public fun greyed(t: TelemetryData, staleAgeSec: Double?): List<String>? = when {
            staleAgeSec != null || t.dataStatus != DataStatus.LIVE ||
                !DisplayPhase.of(t, relayed = false).inFlight -> null
            t.simActive -> listOf("A simulated flight is running. Stop it first.")
            else -> listOf(
                "In flight. The board keeps its power on until it has landed.",
                "On the ground by mistake? Keep clear. The board ends the flight by itself, at the latest 30 minutes" +
                    " after launch.",
            )
        }

        /** The board was asked, and stayed on ([PowerOffWatch]). */
        public fun refused(t: TelemetryData, staleAgeSec: Double?): String = "The rocket did not power off. " +
            if (staleAgeSec != null && DisplayPhase.of(t, relayed = false).inFlight) {
                "Its flight computer went quiet in flight, so the board keeps the power on for up to 30 minutes."
            } else {
                "It is still on. Wait a few seconds and try again."
            }

        // ── The words ────────────────────────────────────────────────────

        private fun lines(t: TelemetryData, staleAgeSec: Double?, transferring: Boolean): List<String> = buildList {
            // First whatever else there is to say: a charge that is still live.
            val unfired = PadVerdict.unfiredChannels(t, relayed = false)
            if (unfired.isNotEmpty()) {
                val charges = if (unfired.size == 1) "its charge" else "their charges"
                add("${list(unfired)} did not fire. Treat $charges as live, also with the power off.")
            }
            if (transferring) {
                add("A flight is being downloaded. The board powers off when that ends.")
                add("Stay connected: if the link drops first, the rocket stays on.")
                return@buildList
            }

            val phase = DisplayPhase.of(t, relayed = false)
            if (staleAgeSec != null && staleAgeSec.isFinite()) {
                add("Last heard ${RocketFreshness.ageText((staleAgeSec * 1000).toLong())} ago: ${lastState(t, phase)}.")
                if (phase.inFlight) add("The board may keep the power on, for up to 30 minutes after launch.")
            } else if (t.dataStatus != DataStatus.LIVE) {
                add("It is on.")
            } else {
                liveState(t, phase, unfired)?.let(::add)
            }
            add(
                if (phase == DisplayPhase.LANDED && !t.simActive) {
                    "The flight log stays on the board. With the power off it can no longer be tracked."
                } else {
                    "With the power off it cannot deploy, record or be tracked."
                },
            )
        }

        private fun liveState(t: TelemetryData, phase: DisplayPhase, unfired: List<Int>): String? = when (phase) {
            DisplayPhase.ON_PAD -> {
                val connected = connectedChannels(t)
                // Only when each of the four was read: a charge can hang on a
                // channel that is not enabled.
                val allRead = (1..4).all { t.pyroMeasuredContinuity(it) == SensorHealth.BAD }
                "It is on and waiting for launch" + when {
                    connected.isNotEmpty() -> ", with ${list(connected)} connected."
                    allRead -> ", with no charge connected."
                    else -> "."
                }
            }
            DisplayPhase.LANDED -> {
                val fired = PadVerdict.enabledChannels(t)
                when {
                    t.simActive ->
                        "The simulated flight has landed. A simulation fires nothing, so treat every charge as live."
                    unfired.isNotEmpty() -> null   // said already
                    fired.isNotEmpty() -> "It has landed and locked its channels. ${list(fired)} fired."
                    t.hasSensorHealth -> "It has landed. No pyro channel was enabled for this flight."
                    else -> "It has landed and locked its channels."
                }
            }
            DisplayPhase.BOOST, DisplayPhase.COAST, DisplayPhase.DESCENT ->
                if (t.simActive) "A simulated flight is running." else "It is in flight."
            DisplayPhase.WAITING, DisplayPhase.OFF, DisplayPhase.STARTING, DisplayPhase.CALIBRATING,
            DisplayPhase.UNKNOWN, DisplayPhase.POWER_OFF_SENT,
            -> "It is on."
        }

        private fun lastState(t: TelemetryData, phase: DisplayPhase): String {
            val sim = if (t.simActive) " (simulation)" else ""
            return when (phase) {
                DisplayPhase.ON_PAD -> "on and waiting for launch"
                DisplayPhase.LANDED -> "landed$sim"
                DisplayPhase.BOOST, DisplayPhase.COAST, DisplayPhase.DESCENT -> "in flight$sim"
                DisplayPhase.STARTING -> "starting"
                DisplayPhase.CALIBRATING -> "calibrating"
                DisplayPhase.WAITING, DisplayPhase.OFF, DisplayPhase.UNKNOWN, DisplayPhase.POWER_OFF_SENT -> "on"
            }
        }

        /** The channels with a charge on them.  Older firmware measures only the enabled ones. */
        private fun connectedChannels(t: TelemetryData): List<Int> =
            (1..4).filter { (t.pyroMeasuredContinuity(it) ?: t.pyroHealth(it)) == SensorHealth.OK }

        /** "CH1", "CH1 and CH2", "CH1, CH2 and CH3". */
        private fun list(channels: List<Int>): String {
            val names = channels.map { "CH$it" }
            return if (names.size < 2) names.joinToString() else names.dropLast(1).joinToString() + " and " + names.last()
        }
    }
}

/**
 * Whether the board did what Power off asked.  It answers the command and says
 * nothing when it refuses, so its telemetry tells: a frame that still has the
 * power on, once the board has had the time to act.
 */
public data class PowerOffWatch private constructor(
    private val state: State,
    /** The board has had the command since; null: it is not there yet. */
    private val countsFromMs: Long?,
    /** The last sign of life: the question, or a frame. */
    private val lastSignMs: Long,
    private val camera: Boolean,
) {
    public enum class State { IDLE, WAITING, REFUSED }

    public constructor() : this(State.IDLE, null, 0, false)

    public fun state(nowMs: Long, transferring: Boolean): State =
        if (state == State.WAITING && !transferring && nowMs - lastSignMs >= GIVES_UP_AFTER_MS) State.IDLE else state

    public fun asked(nowMs: Long): PowerOffWatch = PowerOffWatch(State.WAITING, null, nowMs, false)

    /** The write of the command was answered, or [failed]. */
    public fun answered(failed: Boolean, nowMs: Long): PowerOffWatch = when {
        state != State.WAITING -> this
        failed -> copy(state = State.REFUSED)
        else -> copy(countsFromMs = nowMs)
    }

    public fun frame(t: TelemetryData, transferring: Boolean, nowMs: Long): PowerOffWatch {
        if (!t.pwrPinOn) return PowerOffWatch()
        if (state != State.WAITING) return this
        val seen = copy(lastSignMs = nowMs, camera = camera || t.cameraRecording)
        val since = countsFromMs ?: return seen
        return when {
            transferring || nowMs - lastSignMs > BUSY_GAP_MS -> seen.copy(countsFromMs = nowMs)
            nowMs - since >= (if (seen.camera) CAMERA_WITHIN_MS else ACTS_WITHIN_MS) -> seen.copy(state = State.REFUSED)
            else -> seen
        }
    }

    public companion object {
        /** The board acts within a pass of its loop. */
        public const val ACTS_WITHIN_MS: Long = 3_000

        /**
         * It first waits for a camera to write its file
         * (POWER_OFF_CAMERA_WAIT_MS in the out computer, 42 s).
         */
        public const val CAMERA_WITHIN_MS: Long = 45_000

        /**
         * Frames come every second.  After a longer gap the board was busy (a
         * file list, a delete, closing its log) and gets to the command only
         * now.
         */
        public const val BUSY_GAP_MS: Long = 2_500

        /** Nothing heard for so long: the button is there again. */
        public const val GIVES_UP_AFTER_MS: Long = 60_000
    }
}
