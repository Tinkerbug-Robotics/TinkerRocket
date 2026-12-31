package com.tinkerbug.tinkerrocket.session

/** The pages in the menu of the base station's line. */
public enum class BoardPage { FILES, SETTINGS }

/**
 * What the top bar's Files ask while the app only has the [rocket] on screen
 * over the radio: they are the rocket's, and a board gives its own only over
 * Bluetooth.
 *
 * iOS twin: RadioOnlyPrompt.swift.
 */
public class RadioOnlyPrompt(rocket: String) {
    public val title: String = "Connect to $rocket?"

    public val message: String =
        "The app only has $rocket over the radio. Its flights open once its board is connected by Bluetooth."

    public companion object {
        public const val CONNECT: String = "Connect"

        /** Opens the base station's instead. */
        public const val BASE_STATION: String = "Base Station Logs"
    }
}
