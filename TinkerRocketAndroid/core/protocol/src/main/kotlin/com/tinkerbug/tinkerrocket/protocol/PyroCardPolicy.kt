package com.tinkerbug.tinkerrocket.protocol

/**
 * What the dashboard's pyro card shows, and on which link (#838 item 7).
 *
 * The card used to be wrapped in `if (!session.isBaseStation)`, commented
 * "direct rocket links only — iOS hides pyro on BS links". iOS does the
 * opposite: it renders `PyroChannelsView(relayMode: true)` on a base-station
 * link, with continuity from the relayed health scorecard. So the comment both
 * misdescribed the reference implementation and disguised a missing safety
 * display as deliberate parity.
 *
 * The cost was concrete. In the standard pad configuration — rocket relaying
 * over LoRa to a base station the phone is paired to over BLE — the Android
 * operator had NO continuity readout at all, on the only link available at the
 * pad. [pyroContinuityOf] already resolved the relay path correctly; nothing
 * on that screen ever called it with `isBaseStation = true`, because nothing
 * rendered.
 *
 * These are the display decisions that differ by link, pulled out of the
 * Compose tree so they can be pinned by a test — `:app` has no test source
 * set, which is how the gap survived.
 */
public object PyroCardPolicy {

    /** The card is shown on BOTH link types. */
    public fun showCard(): Boolean = true

    /**
     * The LoRa downlink carries no `pyro_status`, so the armed bit does not
     * exist on a relay. Render it false rather than let a zeroed field read
     * as a measurement.
     */
    public fun armed(isBaseStation: Boolean, telemetryArmed: Boolean): Boolean =
        !isBaseStation && telemetryArmed

    /** Same reasoning as [armed] — fired is direct-link only. */
    public fun fired(isBaseStation: Boolean, telemetryFired: Boolean): Boolean =
        !isBaseStation && telemetryFired

    /**
     * Where the per-channel trigger config comes from.
     *
     * A relay never receives the cmd-20 readback — config does not travel over
     * LoRa — so the settings of the rocket the followed board flies in stand
     * in, exactly as iOS's `configProvider` does on that branch: (network,
     * rocket ID) → its My Devices record → its rocket (#1676,
     * `RocketProfileStore.profileFor`), and only when the board is known to
     * hold them. Never the active rocket's, which is the one last on
     * Bluetooth, with three rockets on one base station usually another one.
     * They are what the board last confirmed over Bluetooth rather than what
     * the rocket echoes, which is why the card says "(via LoRa)".
     */
    public enum class ConfigSource { ROCKET_READBACK, BOUND_PROFILE }

    public fun configSource(isBaseStation: Boolean): ConfigSource =
        if (isBaseStation) ConfigSource.BOUND_PROFILE else ConfigSource.ROCKET_READBACK

    /** Card title; the relay form says where the numbers came from. */
    public fun title(isBaseStation: Boolean, armed: Boolean): String = when {
        isBaseStation -> "Pyro Channels (via LoRa)"
        armed -> "Pyro Channels — ARMED"
        else -> "Pyro Channels"
    }

    /**
     * #1231 provenance advisory under the tiles — iOS `pyroProvenanceNote`
     * twin.  One quiet line, only when the tiles are NOT showing what the
     * flight computer will fire on, or it holds nothing at all.  null = the
     * tiles are the FC's own stored configuration, which needs no caption.
     * Never on a relay: those tiles are the bound settings by construction.
     * That it holds nothing is said only while the board is in a rocket: out
     * of one ([inRocket] false) there is no channel to set.
     */
    public fun provenanceNote(
        isBaseStation: Boolean,
        config: RocketConfig?,
        powerPinOn: Boolean,
        inRocket: Boolean,
    ): String? {
        if (isBaseStation) return null
        val cfg = config ?: return null
        return when (cfg.pyroSource) {
            PyroConfigSource.FLIGHT_COMPUTER ->
                if (cfg.pyroStoredOnFlightComputer == false && inRocket) {
                    "Flight computer has no deployment settings. Set a channel to store them."
                } else {
                    null
                }
            PyroConfigSource.OUT_COMPUTER_CACHE ->
                if (powerPinOn) {
                    "Not confirmed by the flight computer."
                } else {
                    "Flight computer is off. Showing the last settings it reported."
                }
            PyroConfigSource.UNKNOWN -> "Not confirmed by the flight computer."
        }
    }
}
