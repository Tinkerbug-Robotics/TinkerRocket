package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.staticCompositionLocalOf

/**
 * A tool screen with work it would lose asks before it closes (2026-12-18).
 * The top bar closes a tool without passing through the screen (its chevron,
 * its tabs), so the screen puts its ask here while that work is open, and the
 * bar closes the tool through [leave]. The accelerometer calibration's
 * measured faces are the first such work.
 */
class ToolLeaveGuard {
    /** The open screen's ask: it shows it, and runs `close` on Leave. Null: close at once. */
    var ask: ((close: () -> Unit) -> Unit)? = null

    /** Close the tool with [close], through the screen's ask when it has one. */
    fun leave(close: () -> Unit) {
        val a = ask
        if (a != null) a(close) else close()
    }
}

/** The guard MainActivity's top bar closes tools through; null outside it. */
val LocalToolLeaveGuard = staticCompositionLocalOf<ToolLeaveGuard?> { null }
