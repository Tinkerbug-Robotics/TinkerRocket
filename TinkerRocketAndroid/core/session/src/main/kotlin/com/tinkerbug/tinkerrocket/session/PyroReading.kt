package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.SensorHealth

/**
 * What a pyro channel's tile and its page say of the charge circuit.  The
 * flight computer reads all four channels once a second on the pad and after
 * landing, so the reading is always there and nobody has to ask for it (owner,
 * 2026-12-28).  Words: docs/glossary.md.
 *
 * iOS twin: PyroReading.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pinned_rows.json ("tiles").
 */
public data class PyroReading(
    val text: String,
    val tone: Tone,
    /** A circuit that was measured: its dot is filled. */
    val measured: Boolean,
) {
    public enum class Tone { GOOD, BAD, CAUTION, QUIET }

    public companion object {
        public const val CLOSED: String = "CONT"
        public const val OPEN: String = "OPEN"
        public const val NOT_READ: String = "Not Read"
        public const val NEEDS_BATTERY: String = "Needs Battery"

        /**
         * null where the board does not read: with the flight computer off, and
         * in flight, where the last reading of a channel is from before its
         * pulse.
         *
         * @param continuity what the link can say, NO_DATA once its frames are old.
         * @param enabled by the settings the app shows, for firmware that sends
         *   no health word.
         */
        public fun of(
            t: TelemetryData,
            channel: Int,
            continuity: PyroContinuity,
            relayed: Boolean,
            enabled: Boolean,
        ): PyroReading? {
            // Whether the flight computer is on is not sent over LoRa.
            if (t.state == "INFLIGHT" || (!relayed && !t.pwrPinOn)) return null
            val used = if (t.hasSensorHealth) t.pyroHealth(channel) != SensorHealth.NA else enabled
            val landed = t.state == "LANDED"
            val unproven = if (used) Tone.CAUTION else Tone.QUIET
            return when (continuity) {
                PyroContinuity.NO_DATA -> PyroReading(NOT_READ, Tone.QUIET, measured = false)
                PyroContinuity.UNTESTED -> PyroReading(NOT_READ, unproven, measured = false)
                PyroContinuity.PRESENT ->
                    if (PadVerdict.noFlightBattery(t)) {
                        PyroReading(NEEDS_BATTERY, unproven, measured = false)
                    } else {
                        // After landing, a charge that may still go off, whether
                        // or not its channel fired: green would read as good.
                        // Red where the verdict is, for a charge that nothing
                        // will fire: a trigger the board does not accept, or a
                        // channel that is not enabled.
                        val tone = when {
                            landed -> Tone.CAUTION
                            t.pyroHealth(channel) == SensorHealth.BAD || PadVerdict.wiredNotEnabled(t, channel) -> Tone.BAD
                            used -> Tone.GOOD
                            else -> Tone.QUIET
                        }
                        PyroReading(CLOSED, tone, measured = true)
                    }
                PyroContinuity.OPEN ->
                    PyroReading(OPEN, if (used && !landed) Tone.BAD else Tone.QUIET, measured = true)
            }
        }
    }
}
