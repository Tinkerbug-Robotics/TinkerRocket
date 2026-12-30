package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.RadioPyroReport
import com.tinkerbug.tinkerrocket.protocol.TelemetryData

/**
 * An order to a rocket that went out through a base station, and whether the
 * rocket took it (#2157 T11-S5).  The radio brings no answer to a command, so
 * the answer is what the rocket reports of itself afterwards.
 *
 * iOS twin: RelayOrder.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/relay_commands.json, words included.
 */
public data class RelayOrder(
    val kind: Kind,
    /** What was asked for: running or not. */
    val on: Boolean,
    val rocketId: Int,
    val sentAtMs: Long,
    /** Between the rocket's frames, ms ([LoraPadPacing.relayGapMs]). */
    val gapMs: Long,
) {
    public enum class Kind { ROCKET_LOG, CAMERA, SIMULATION }

    public enum class Outcome {
        WAITING,
        DONE,
        /** The rocket is heard and has not done it. */
        NOT_DONE,
        NO_ANSWER,
    }

    public data class Line(val text: String, val level: StatusLevel)

    /**
     * [says]: whether the rocket's last frame has it running.  [heardAtMs]: when
     * that frame came.  The base station repeats it for 3 s, so one from right
     * after the order may be older than the order.
     */
    public fun outcome(says: Boolean, heardAtMs: Long?, nowMs: Long): Outcome = when {
        says == on -> Outcome.DONE
        nowMs - sentAtMs < waitMs(gapMs) -> Outcome.WAITING
        heardAtMs != null && heardAtMs - sentAtMs >= LoraPadPacing.USUAL_STALE_MS -> Outcome.NOT_DONE
        else -> Outcome.NO_ANSWER
    }

    /** Under the order's button; null once it is done. */
    public fun line(outcome: Outcome): Line? = when (outcome) {
        Outcome.DONE -> null
        Outcome.WAITING -> {
            val paced = if (LoraPadPacing.isPaced(gapMs)) ", which sends every ${LoraPadPacing.gapText(gapMs)}" else ""
            Line("Sent. Waiting for the rocket$paced.", StatusLevel.NEUTRAL)
        }
        Outcome.NO_ANSWER -> Line(
            when {
                kind != Kind.SIMULATION -> "No answer from the rocket. Tap to send again."
                on -> "The simulation did not start: no answer from the rocket."
                else -> "No answer from the rocket. Press Stop again."
            },
            StatusLevel.CAUTION,
        )
        Outcome.NOT_DONE -> {
            val done = if (on) "started" else "stopped"
            Line(
                when (kind) {
                    Kind.ROCKET_LOG -> "The rocket answers, but its log has not $done. Tap to send again."
                    Kind.CAMERA -> "The rocket answers, but its camera has not $done. Tap to send again."
                    Kind.SIMULATION ->
                        if (on) "The simulation did not start: the rocket answers, but has not taken it."
                        else "The rocket answers, but the simulation still runs. Press Stop again."
                },
                StatusLevel.CAUTION,
            )
        }
    }

    public companion object {
        /** The simulation banner's title until the rocket says that it runs one. */
        public const val SIM_SENT: String = "SIM SENT"

        /**
         * For how long nothing is said.  A frame can get lost, so it is two of
         * them, and never so short that the base station's own retries count as
         * silence.
         */
        public fun waitMs(gapMs: Long): Long = maxOf(8_000L, 2 * gapMs + 3_000)

        /** Whether a frame has what the order is about running. */
        public fun says(kind: Kind, t: TelemetryData): Boolean = when (kind) {
            Kind.ROCKET_LOG -> t.rocketLoggingActive
            Kind.CAMERA -> t.cameraRecording
            Kind.SIMULATION -> t.simActive
        }
    }
}

/**
 * What the rocket says of a test fire through a base station, over the
 * continuity answer: a charge that still reads CONT may be a dud, or the
 * command may never have arrived.
 */
public object PyroRadioResult {
    /**
     * [was]: whether the channel already showed FIRED in the countdown.
     * [report]: the rocket's word now ([TelemetryData.radioPyro]).
     */
    public fun line(channel: Int, was: Boolean, report: RadioPyroReport?): RelayOrder.Line? {
        if (report?.isCurrent != true) return null
        val ch = PyroChannelText.title(channel)
        return when {
            !report.fired(channel) -> RelayOrder.Line(
                "The rocket has not reported $ch as fired. It may not have heard the command.", StatusLevel.CAUTION,
            )
            was -> RelayOrder.Line(
                "$ch was already FIRED before this test, so the app cannot tell if it fired again.", StatusLevel.CAUTION,
            )
            else -> RelayOrder.Line("The rocket sent the pulse to $ch.", StatusLevel.NEUTRAL)
        }
    }
}
