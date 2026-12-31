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
 *
 * The card's title, the lines under it and what stands beside a channel's name
 * are `PyroLadder`'s (core/session, #2157): "ARMED" is the board's pyro state
 * there, no longer the 0.2 s of a pulse, and nothing reads "(via LoRa)".
 */
public object PyroCardPolicy {

    /** The card is shown on BOTH link types. */
    public fun showCard(): Boolean = true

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
     * the rocket echoes.
     */
    public enum class ConfigSource { ROCKET_READBACK, BOUND_PROFILE }

    public fun configSource(isBaseStation: Boolean): ConfigSource =
        if (isBaseStation) ConfigSource.BOUND_PROFILE else ConfigSource.ROCKET_READBACK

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
