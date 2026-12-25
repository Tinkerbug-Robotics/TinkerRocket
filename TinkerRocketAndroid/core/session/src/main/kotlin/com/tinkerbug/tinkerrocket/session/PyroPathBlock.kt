package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TELEMETRY_STALE_THRESHOLD_MS
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.flow.distinctUntilChanged

/**
 * Why no pyro command may go out on a DIRECT rocket link now, although the link
 * is up.  While the out computer streams a file it handles no command and sends
 * no telemetry, for up to minutes, and nothing stops the stream: a test fire
 * sent meanwhile waited in its queue and went off at the end of the file.
 * Newer firmware refuses it then ([pyroFireRefusalText], reason 4); it must not
 * be sent at all.
 *
 * iOS twin: `PyroPathBlock`; the same rules and the same texts.
 */
public enum class PyroPathBlock(
    /** The reason, as shown at a disabled pyro button. */
    public val text: String,
) {
    /**
     * This app is downloading a file from the board, or gave a download up that
     * the board has not ended ([DeviceSession.isBusyWithFile]).
     */
    SENDING_FILE("The board is sending a file"),

    /** No frame for [TELEMETRY_STALE_THRESHOLD_MS]: the out computer is busy. */
    NO_TELEMETRY("No telemetry from the board"),
    ;

    /** What the test-fire screen says when this stops the fire at T-0. */
    public val noFireText: String get() = "$text — no fire command sent"
}

/**
 * The rule.  Null on a base-station link, whose own check is in
 * [DeviceSession.pyroCommandPathReady], and on a link that is down.
 *
 * @param busyWithFile [DeviceSession.isBusyWithFile].
 * @param telemetryAgeMs since the last frame on this link; null = none yet.
 */
public fun pyroPathBlockOf(
    connected: Boolean,
    relay: Boolean,
    busyWithFile: Boolean,
    telemetryAgeMs: Long?,
): PyroPathBlock? = when {
    !connected || relay -> null
    busyWithFile -> PyroPathBlock.SENDING_FILE
    telemetryAgeMs == null || telemetryAgeMs > TELEMETRY_STALE_THRESHOLD_MS -> PyroPathBlock.NO_TELEMETRY
    else -> null
}

/**
 * [DeviceSession.pyroPathBlock] for a screen, emitted only when it changes.
 * The age moves on the session's 2 s tick when no frames arrive, so this can be
 * that much behind: a check before sending asks the session.
 */
public fun DeviceSession.pyroPathBlockFlow(): Flow<PyroPathBlock?> =
    combine(isConnected, downloadState, sendsFile, telemetryAgeMs) { connected, download, sendsFile, age ->
        pyroPathBlockOf(connected, isBaseStation, download.active || sendsFile, age)
    }.distinctUntilChanged()
