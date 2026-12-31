package com.tinkerbug.tinkerrocket.protocol

/**
 * What a rocket said over the radio of its charges, as a base station passes
 * its last word on ("pr", #2157).  The bits are the firmware's
 * (LoraPyroReport.h, and docs/architecture/protocols.md).
 *
 * iOS twin: RadioPyroReport.swift.
 */
@JvmInline
public value class RadioPyroReport(public val bits: Int) {
    /**
     * The flight computer's word is fresh.  Without it the fired bits are 0 and
     * say nothing.
     */
    public val isCurrent: Boolean get() = bits and 0x010 != 0

    /**
     * The out computer cut a pulse short for its current since it started.  Its
     * own knowledge, so it holds whatever [isCurrent] says.
     */
    public val faultTrip: Boolean get() = bits and 0x020 != 0

    /** Sent after the landing, so a channel it does not name was not fired. */
    public val isFinal: Boolean get() = isCurrent && bits and 0x100 != 0

    /**
     * The flight computer sent the channel's pulse, which does not say that the
     * charge burned.
     */
    public fun fired(channel: Int): Boolean =
        channel in 1..4 && isCurrent && bits and (1 shl (channel - 1)) != 0
}
