package com.tinkerbug.tinkerrocket.session

/** The pages that belong to one board. */
public enum class BoardPage { FILES, SETTINGS }

/**
 * What the top bar's Files and Settings ask while the app only has the [rocket]
 * on screen over the radio: they are the rocket's, and a board gives its own
 * only over Bluetooth.
 *
 * iOS twin: RadioOnlyPrompt.swift.
 */
public class RadioOnlyPrompt(page: BoardPage, rocket: String) {
    public val title: String = "Connect to $rocket?"

    public val message: String = "The app only has $rocket over the radio. Its " +
        (if (page == BoardPage.FILES) "flights" else "settings") + " open once its board is connected by Bluetooth."

    /** Opens the same page of the base station. */
    public val baseStation: String = if (page == BoardPage.FILES) "Base Station Logs" else "Base Station Settings"

    public companion object {
        public const val CONNECT: String = "Connect"
    }
}
