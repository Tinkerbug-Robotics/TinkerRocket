package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId

/*
 * Whether a base station hears a rocket in flight, and what that means for a
 * frequency scan (#2157, GAP-U18): the base station hears no rocket while it
 * scans, so a scan may not start during a flight. The update of a base station
 * asks HeardFlight too (RocketUpdatePlan.computerStartRefusal). iOS twin:
 * ScanStart.swift. Both suites run the same cases,
 * tests_cpp/fixtures/app_behavior/update_and_scan_checks.json, so change the
 * two together.
 */

/** Does a base station hear a rocket in flight? */
public object HeardFlight {

    /**
     * How long a rocket last heard in flight still counts. The base station
     * keeps its own lock for as long (`LOG_INFLIGHT_SAFETY_MS`): a rocket that
     * flew out of range is most likely still in the air.
     */
    public const val WINDOW_MS: Long = 20 * 60 * 1000L

    /** One heard rocket: its last state, and how long ago its last packet came. */
    public data class Rocket(val state: String, val ageMs: Long)

    /**
     * A simulated flight counts, as it does for the boards: they refuse by the
     * state alone.
     */
    public fun inFlight(rockets: List<Rocket>): Boolean =
        rockets.any { it.state == "INFLIGHT" && it.ageMs <= WINDOW_MS }
}

/** Why Start Scan is off. [raw] is the case table's name for it. */
public enum class ScanStartRefusal(public val raw: String, public val message: String) {
    NOT_CONNECTED("notConnected", "Connect to the base station first."),
    HEARD_IN_FLIGHT("heardInFlight", "A rocket the base station hears is in flight."),
}

public object ScanStart {

    /**
     * The command that starts a scan, and the "start" byte of the base
     * station's refusal of it, `[0xD6][60][reason]`.
     */
    public const val COMMAND: Int = BleCommandId.FREQ_SCAN_BS

    /** Why a scan may not start now, or null when it may. */
    public fun refusal(isConnected: Boolean, heardInFlight: Boolean): ScanStartRefusal? = when {
        !isConnected -> ScanStartRefusal.NOT_CONNECTED
        heardInFlight -> ScanStartRefusal.HEARD_IN_FLIGHT
        else -> null
    }

    /** Always on the scan page: what a scan costs. */
    public const val DEAF_NOTE: String = "The base station hears no rocket while it scans."

    /**
     * The wait for a result ran out. The base station sends nothing when it
     * drops a scan for another reason than a flight (busy, a range it does not
     * take).
     */
    public const val NO_RESULT: String =
        "The base station sent no scan result. Nothing was changed. Start the scan again."

    /**
     * The base station said that it did not start the scan. [reason] is from
     * the list of the pyro refusals (docs/architecture/protocols.md); it sends
     * 2 only.
     */
    public fun refused(reason: Int): String {
        val what = "The base station did not start the scan"
        return when (reason) {
            // It holds on to a rocket that restarted in flight too, so this
            // does not say "is in flight".
            2 -> "$what: a rocket it heard in flight has not reported landing. " +
                "Scan after the rocket has landed."
            PYRO_REFUSED_TOO_OLD -> "$what: the command waited too long. Start the scan again."
            else -> "$what (reason $reason). Start the scan again."
        }
    }
}
