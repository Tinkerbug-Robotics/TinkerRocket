package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import kotlin.math.ceil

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

    /** The card over Start Scan: what a scan is for, and what it costs. */
    public const val INTRO_TITLE: String = "Find the noisy channels here"
    public fun intro(channels: Int, dwellMs: Double): String =
        duration(channels, dwellMs)?.let { "The scan takes $it. $DEAF" }
            ?: "The base station hears no rocket until a scan ends."

    private const val DEAF = "The base station hears no rocket until it ends."

    /**
     * The base station goes over the channels this often, and is on each for the
     * dwell time and about 2 ms more.  It takes a dwell of 5 to 500 ms.
     */
    public const val PASSES: Int = 5
    public fun seconds(channels: Int, dwellMs: Double): Double =
        PASSES * channels * (dwellMs.coerceIn(5.0, 500.0) + 2) / 1000

    /**
     * How long a scan takes, as it stands in a row: "about 9 s".  Null without a
     * channel to scan.
     */
    public fun duration(channels: Int, dwellMs: Double): String? {
        if (channels <= 0) return null
        val s = seconds(channels, dwellMs)
        return if (s < 120) "about ${ceil(s).toInt()} s" else "about ${ceil(s / 60).toInt()} min"
    }

    /**
     * In the place of Start Scan while one runs.  [secondsLeft] is the base
     * station's own count ("bscn").
     */
    public const val RUNNING_TITLE: String = "Scanning…"
    public fun running(secondsLeft: Int?): String =
        if (secondsLeft == null || secondsLeft <= 0) DEAF else "About $secondsLeft s left. $DEAF"

    /**
     * How long to wait for a result before it counts as lost: half as long again
     * as the scan, and what the base station needs to pause a hopping rocket
     * first.
     */
    public fun resultWaitSec(channels: Int, dwellMs: Double): Double = maxOf(75.0, seconds(channels, dwellMs) * 1.5 + 30)

    /**
     * How far it is, 0 to 1, by that count and the scan that was started; null
     * before the base station has sent one.
     */
    public fun done(secondsLeft: Int?, channels: Int, dwellMs: Double): Double? {
        val whole = seconds(channels, dwellMs)
        if (secondsLeft == null || secondsLeft <= 0 || whole <= 0) return null
        return maxOf(0.0, 1 - secondsLeft / whole)
    }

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
