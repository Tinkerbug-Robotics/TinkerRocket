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
     * Whether a tile's continuity badge is visible.
     *
     * On a direct link it reveals while armed, or for 5 s after that tile's
     * manual test. On a relay it is ALWAYS revealed: `armed` is unavailable
     * there, so gating on it would hide the readout permanently — and the
     * readout is the entire point of the card at the pad. Matches iOS
     * `relayMode || armed || contTestChannel == channel`.
     */
    public fun revealed(
        isBaseStation: Boolean,
        armed: Boolean,
        testedChannel: Int,
        channel: Int,
    ): Boolean = isBaseStation || armed || testedChannel == channel

    /**
     * The manual continuity-test button.
     *
     * Offered only while [pathReady], on both links.  On a relay it is the
     * stand-back LoRa test (#1650: cmd 50 → uplink cmd 35 to the focused
     * rocket, iOS `canTest` in relay mode), and ready means a focused rocket
     * heard live within 3 s whose ID no second rocket shares. The relay
     * carries no rail, armed or fired bit, so those gates cannot apply there;
     * the rocket's own rail-off refusal is the backstop.
     *
     * On a direct link ready means a rocket heard within 3 s that sends no
     * file: it handles no command meanwhile, so the ARM pulse would come at
     * the end of the file. The rail gate matches the iOS tile: the OC refuses
     * cmd 35 with the rail off, because a queued ARM pulse would deliver at
     * the next power-on.
     */
    public fun showTestButton(
        isBaseStation: Boolean,
        armed: Boolean,
        fired: Boolean,
        inflight: Boolean,
        powerPinOn: Boolean,
        pathReady: Boolean,
    ): Boolean = pathReady && (isBaseStation || (!armed && !fired && !inflight && powerPinOn))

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

    /**
     * #1676: the line under a relay's tiles when the followed board is not
     * known to hold its rocket's settings (never on a direct link, in no
     * rocket, or still to be sent them). A board that has none stored gives
     * its rocket none, however often it is connected: they must be set there.
     * iOS `PyroChannelsView.unboundRelayPyroNote`. The stand-back
     * continuity test and test fire still work: they need no settings.
     */
    public const val UNBOUND_RELAY_NOTE: String =
        "Trigger settings unknown. Connect to this rocket over Bluetooth once to load them, " +
            "or set them in its settings."

    /**
     * The relay note, or null: only on a relay, only while the settings are
     * not known. [notSent]: why the app does not send them to the board, when
     * the rocket would refuse them. Connecting to it does not help then.
     */
    public fun unboundNote(isBaseStation: Boolean, settingsKnown: Boolean, notSent: String? = null): String? =
        if (isBaseStation && !settingsKnown) notSent ?: UNBOUND_RELAY_NOTE else null

    /**
     * A tile's trigger line: "Trigger unknown" on a relay while the settings
     * are not known (not "Disabled", which would claim a reading), else the
     * channel's trigger or "Disabled". iOS `pyroTileForChannel`.
     */
    public fun tileText(
        isBaseStation: Boolean,
        settingsKnown: Boolean,
        enabled: Boolean,
        trigger: () -> String,
    ): String = when {
        isBaseStation && !settingsKnown -> "Trigger unknown"
        enabled -> trigger()
        else -> "Disabled"
    }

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
