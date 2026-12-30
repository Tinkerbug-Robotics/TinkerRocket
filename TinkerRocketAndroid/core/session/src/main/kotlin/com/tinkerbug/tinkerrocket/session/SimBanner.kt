package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData

/**
 * What the apps say of a simulated flight: the banner over the cards, with
 * its Stop, the tag in a rocket's row, and the sentence before one is started
 * (#2157 T07-S2, GAP-B5).  The banner's look is the views'.
 *
 * iOS twin: SimBanner.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pad_warnings.json, words included.
 */
public object SimBanner {

    /** In a rocket's row, beside its phase. */
    public const val TAG: String = "SIM"

    /** The tag for a screen reader. */
    public const val TAG_SPOKEN: String = "Simulated flight"
    public const val STOP: String = "Stop"

    /** What the Stop button is for a screen reader. */
    public const val STOP_SPOKEN: String = "Stop simulation"

    /** Said before one is started, in the question and on the page. */
    public const val BEFORE_START: String =
        "After it lands, press Stop on the SIM banner: until then the rocket is not ready to fly."

    /**
     * Whether the banner is up: the rocket says a simulation runs, or this
     * phone has just started one and the rocket has yet to say so.  The start
     * alone does not outlive a reconnect; the rocket's word does (#393, #1061).
     */
    public fun isShown(phase: DisplayPhase, started: Boolean, t: TelemetryData): Boolean =
        phase != DisplayPhase.OFF && (started || t.simActive)

    /**
     * The simulated flight has landed.  The flight computer stays in LANDED,
     * and fires nothing, until Stop.
     */
    public fun isFinished(t: TelemetryData): Boolean = t.simActive && t.state == "LANDED"

    /**
     * Whether a rocket's row is tagged: the phase and the numbers in it are
     * those of a real flight.
     */
    public fun isTagged(t: TelemetryData, phase: DisplayPhase): Boolean =
        t.simActive && phase != DisplayPhase.OFF && phase != DisplayPhase.WAITING &&
            phase != DisplayPhase.POWER_OFF_SENT

    /**
     * [order]: a start or a stop sent through a base station that the rocket
     * has not been seen to do yet ([RelayOrder]).
     */
    public fun title(finished: Boolean, order: RelayOrder.Open? = null): String = when {
        order?.order?.on == true -> RelayOrder.SIM_SENT
        finished -> "SIM FINISHED"
        else -> "SIM MODE"
    }

    public fun detail(finished: Boolean, order: RelayOrder.Open? = null): String =
        order?.line?.text ?: if (finished) "The simulated flight has landed. Press Stop before you fly."
        else "Simulated flight. The rocket is not moving."
}
