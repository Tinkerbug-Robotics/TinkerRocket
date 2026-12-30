package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData

/**
 * A board that switched its flight computer on by itself because the last
 * flight never ended cleanly, and the flight it took up again (#2157 T03-S8).
 * Over Bluetooth only: the board says neither over the radio, and takes the
 * command that ends such a flight from nearby alone.
 *
 * iOS twin: RestoredFlight.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pad_warnings.json, words included.
 */
public object RestoredFlight {

    // ── On the ground ────────────────────────────────────────────────────

    /**
     * As a reason of the verdict ([PadVerdict]), and elsewhere as a line of the
     * Attention list ([PadNotes]).
     */
    public const val SHORT: String = "switched itself on"
    public const val WHY: String =
        "The flight computer switched itself on, because the last flight did not end cleanly."
    public const val FIX: String = "Press Power Off, then Power On, before you fly."

    // ── The flight goes on ───────────────────────────────────────────────

    /**
     * The card over the others while the board flies a flight it took up again,
     * null otherwise.
     */
    public fun cardText(t: TelemetryData, relayed: Boolean): String? {
        if (relayed || !t.restoredFlight) return null
        return (if (t.selfPowered) WHY else "The flight computer restarted during the flight.") +
            " It takes the rocket to be still in flight." +
            " On the ground? Keep clear of the charges and do not move the rocket."
    }

    public const val BUTTON: String = "End Restored Flight"
    public const val ASK_TITLE: String = "End the restored flight?"
    public const val ASK_TEXT: String =
        "Only with the rocket on the ground. The flight computer first checks that it lies still."
    public const val CONFIRM: String = "End Flight"

    /** What came of the button. */
    public sealed interface Answer {
        public data object Asked : Answer

        /** The board's own word, by its number (docs/architecture/protocols.md). */
        public data class Board(val code: Int) : Answer
        public data object Silent : Answer

        /**
         * Whether more is to come: the board passes the order on (0), and the
         * flight computer has 5 s to do it.
         */
        public val isOpen: Boolean get() = this == Asked || this == Board(0)
    }

    /** The board answers within 5 s of passing it on. */
    public const val WAIT_MS: Long = 8_000

    /** Under the button; null once the flight has ended. */
    public fun line(answer: Answer): RelayOrder.Line? {
        fun caution(text: String) = RelayOrder.Line(text, StatusLevel.CAUTION)
        return when (answer) {
            Answer.Asked, Answer.Board(0) -> RelayOrder.Line("Asking the flight computer…", StatusLevel.NEUTRAL)
            Answer.Board(1) -> caution("Not ended: the flight computer does not answer. Try again.")
            Answer.Board(2) -> caution("Not ended: the board is not in a restored flight now.")
            Answer.Board(3) -> null
            Answer.Board(4) -> caution(
                "Not ended. The rocket must lie still for 5 seconds first. If it is refused again, the board " +
                    "has seen signs of a flight: keep clear, it ends the flight by itself.",
            )
            is Answer.Board -> caution("Not ended (answer ${answer.code}).")
            Answer.Silent -> caution("No answer from the board. Try again.")
        }
    }
}
