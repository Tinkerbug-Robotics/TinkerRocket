package com.tinkerbug.tinkerrocket.session

/**
 * What the ✕ of the connected dashboard asks, for the [names] of the connected
 * boards.  It drops nothing by itself: it sits where the back arrow does, and
 * nothing reconnects a board but the user.
 *
 * iOS twin: DisconnectPrompt.swift.
 */
public class DisconnectPrompt(names: List<String>) {
    public val title: String = names.singleOrNull()?.let { "Disconnect $it?" } ?: "Disconnect?"

    /** One button a board, in the order of the names. */
    public val buttons: List<String> =
        if (names.size == 1) listOf("Disconnect") else names.map { "Disconnect $it" }

    /** The button that drops all of them, with two or more. */
    public val all: String? = if (names.size == 1) null else "Disconnect all"

    public companion object {
        public const val MESSAGE: String = "It stays disconnected until you connect it again."
    }
}
