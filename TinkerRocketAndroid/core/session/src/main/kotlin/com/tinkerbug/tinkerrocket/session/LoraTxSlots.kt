package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.RocketConfig

/**
 * #1676 item 7: the base station's Transmit Slots switch (iOS SettingsView
 * `txSlotsSupported` / `txSlotsFooter`). Three rockets share one base station
 * by each transmitting in its own third of the 500 ms period. The base station
 * runs the slots; the switch only turns that on or off (cmd 82).
 */
public object LoraTxSlots {

    /** The firmware's default, shown until a readback says otherwise. */
    public const val DEFAULT_ON: Boolean = true

    /** The spreading factor the slot grid is timed for. */
    public const val SLOT_SF: Int = 8

    /**
     * The base station reported `lts`, so its firmware takes cmd 82. Older
     * firmware is never sent it.
     */
    public fun supported(config: RocketConfig?): Boolean = config?.loraTxSlots != null

    /**
     * Shown on a base station on a fixed channel only: while hopping the base
     * station assigns no slots and a rocket refuses one. The setting is kept,
     * and the switch shows again on Fixed Channel.
     */
    public fun shown(isBaseStation: Boolean, hopping: Boolean): Boolean = isBaseStation && !hopping

    /** The line under the switch. [on] is what the switch shows. */
    public fun footer(connected: Boolean, config: RocketConfig?, on: Boolean): String {
        if (connected && config != null && !supported(config)) {
            return "Update this base station’s firmware to use transmit slots."
        }
        val whenText = "Works only on a fixed channel at SF$SLOT_SF."
        val sf = config?.loraSF
        if (on && sf != null && sf != SLOT_SF) return "On, but inactive at SF$sf. $whenText"
        return if (on) {
            "Each board (Board IDs 1-3) gets its own time slot, so up to three share the " +
                "channel without colliding. $whenText"
        } else {
            "Rockets transmit on their own timing. Fine for one; with several, packets " +
                "collide. $whenText"
        }
    }
}
