package com.tinkerbug.tinkerrocket.session

/**
 * What the app does by itself when a board's link drops, and the words the
 * dashboard and the voice have for it (owner, 2026-12-28, #2157).
 *
 * A board that dropped stays down until the flier connects to it again (owner,
 * 2026-12-04), with two exceptions: the restart that a confirmed Power off
 * causes, and the base station on the dashboard.  Both end by themselves.
 *
 * iOS twin: LinkLoss.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pinned_rows.json ("linkLoss" and
 * "linkWords"), words included.
 */
public object LinkLoss {
    /**
     * From the drop, not from the tap: closing the flight log can take 10 s
     * before the board restarts.
     */
    public const val POWER_OFF_MS: Long = 30_000
    public const val BASE_STATION_MS: Long = 120_000

    /** A flaky base station is left alone at its third drop in this time. */
    public const val DROPS_WITHIN_MS: Long = 300_000
    public const val DROPS_THAT_END_IT: Int = 3

    /**
     * How long the app looks by itself for a board whose link has just dropped;
     * null: it waits for the Reconnect button.
     *
     * @param onDashboard it is the base station of the page
     * @param poweringOff Power off was confirmed, and what came of it was not
     *   seen before the link went
     * @param earlierDropsMs how long ago this board dropped before
     */
    public fun looksForMs(
        isBaseStation: Boolean, onDashboard: Boolean, poweringOff: Boolean, earlierDropsMs: List<Long>,
    ): Long? {
        if (!isBaseStation) return if (poweringOff) POWER_OFF_MS else null
        val drops = earlierDropsMs.count { it < DROPS_WITHIN_MS } + 1
        return if (onDashboard && drops < DROPS_THAT_END_IT) BASE_STATION_MS else null
    }

    // ── Words ────────────────────────────────────────────────────────────

    public fun lostText(ms: Long): String = "Lost ${RocketFreshness.ageText(maxOf(0, ms))}"
    public const val LOOKING: String = "Looking…"
    public const val RECONNECT: String = "Reconnect"
    public const val STOP: String = "Stop"

    public const val POWER_OFF_SENT: String = "Power Off Sent"

    /** Under "Pyro NOT KNOWN", while nobody has seen the flight computer off. */
    public const val NOT_SEEN_OFF: String =
        "The board restarts to power off, which ends the connection. " +
            "The app has not seen the flight computer off yet."
    public const val TREAT_AS_ARMED: String = "Treat as armed."

    /** Under "Pyro SAFE", from live Bluetooth data only. */
    public const val SAFE: String =
        "The flight computer is off, so no channel can fire. The battery is still connected."

    public const val BASE_STATION_LOST_SPOKEN: String = "Base station disconnected"
    public const val BASE_STATION_BACK_SPOKEN: String = "Base station connected"
}

/**
 * A board whose link dropped by itself.  The dashboard keeps what it said last,
 * with its true age.  Nothing can be sent to it: its session is closed.
 */
public data class LostLink<S : Any>(
    /** As the drop left it. */
    val device: FleetDevice<S>,
    val droppedAtMs: Long,
    /** Power off was confirmed, and nobody has seen what came of it. */
    val poweringOff: Boolean,
    /** The app looks for it: by itself up to a limit, or since Reconnect until it is stopped. */
    val isLooking: Boolean = false,
) {
    val deviceId: String get() = device.deviceId

    /** What stands beside its name. */
    public fun state(nowMs: Long): PinnedRow.Slot =
        if (isLooking) PinnedRow.Slot(LinkLoss.LOOKING, StatusLevel.CAUTION)
        else PinnedRow.Slot(LinkLoss.lostText(nowMs - droppedAtMs), StatusLevel.STOP)
}
