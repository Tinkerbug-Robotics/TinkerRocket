package com.tinkerbug.tinkerrocket.session

/**
 * What a failed update says when the phone is no longer connected to the
 * device.  iOS twin: OTAReconnectHint.swift.
 *
 * The retry needs a live link, and neither app reconnects by itself (a dropped
 * link stays down until the user connects again).  Without a line saying so,
 * the failed state offers a retry that cannot work and gives no reason.
 * 2026-12-11: an out computer's own update dropped the link while it erased
 * its update slot, and the failed state showed exactly that.
 */
public object OtaReconnectHint {
    public const val TEXT: String =
        "Your phone is no longer connected to this device, and the app " +
            "does not reconnect by itself. Connect to it again before you retry the update."

    /**
     * The line to show under a failed update, or null while the phone is still
     * connected (the retry is live then, and needs no explanation).
     */
    public fun forFailedUpdate(isConnected: Boolean): String? = if (isConnected) null else TEXT
}
