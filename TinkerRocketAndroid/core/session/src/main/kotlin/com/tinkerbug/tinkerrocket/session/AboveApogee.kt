package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.formatFixed

/**
 * A pyro channel that fires on altitude on the way down, set higher than the
 * rocket is expected to fly (#2157 `T09-S7`).  The board fires it as soon as it
 * has seen apogee: at the top, with the drogue or in its place.  Mostly a height
 * in the wrong unit, or a rocket that got a smaller motor.
 *
 * The expected apogee is the flier's own number, on the rocket's page under
 * Recovery, so the line names it and says where it is: a wrong one is seen to be
 * the cause.  It is advice.  It holds up no Save and is no part of the pad
 * verdict.  iOS twin: AboveApogee.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/checklist.json.
 */
public object AboveApogee {
    private const val WHERE = "The expected apogee is on the rocket\u2019s page, under Recovery."

    /** Under the height on the channel's page, or null. */
    public fun editorLine(channel: PyroChannelConfig?, apogeeFt: Double?, units: UnitSystem): String? {
        if (channel == null || apogeeFt == null || !isAbove(channel, apogeeFt)) return null
        return "Above this rocket\u2019s expected apogee (${text(apogeeFt, units)}), so it would fire at apogee. $WHERE"
    }

    /** On the checklist, for the channels that are set so, or null. */
    public fun checklistLine(channels: List<PyroChannelConfig>, apogeeFt: Double?, units: UnitSystem): String? {
        if (apogeeFt == null) return null
        val names = channels.indices.filter { isAbove(channels[it], apogeeFt) }.map { "CH${it + 1}" }
        val last = names.lastOrNull() ?: return null
        val one = names.size == 1
        val subject = if (one) "$last is" else "${names.dropLast(1).joinToString(", ")} and $last are"
        return "$subject set above the expected apogee (${text(apogeeFt, units)}), " +
            "so ${if (one) "it" else "they"} would fire at apogee. $WHERE"
    }

    /** Not at the same height: a number typed in feet comes back a hair off. */
    private fun isAbove(c: PyroChannelConfig, apogeeFt: Double): Boolean =
        c.enabled && c.mode == PyroTriggerRule.MODE_ALTITUDE_ON_DESCENT && c.value > apogeeFt * 0.3048 + 0.1

    private fun text(ft: Double, units: UnitSystem): String =
        formatFixed(if (units == UnitSystem.METRIC) ft * 0.3048 else ft, 0) + " " + UnitFormatter.altitudeUnit(units)
}
