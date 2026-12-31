package com.tinkerbug.tinkerrocket.session

/**
 * A Board ID being typed in the "Change…" box of a device's page.  The base
 * station and the transmit slots go by this number, so it changes only on Save
 * (docs/design-language.md, "Commit discipline").  iOS: `BoardIDDraft`; the
 * shared cases are tests_cpp/fixtures/app_behavior/board_id.json.
 *
 * [current]: 0, the board has none.
 */
public data class BoardIdDraft(val current: Int, val text: String) {
    /** The number typed, when a board can have it. */
    val value: Int?
        get() = text.trim().takeIf { t -> t.isNotEmpty() && t.all { it in '0'..'9' } }
            ?.toIntOrNull()?.takeIf { it in 1..254 }

    val canSave: Boolean get() = value != null && value != current

    /** The line under the field, and whether it is a refusal. */
    public fun caption(connected: Boolean): Pair<String, Boolean> = when {
        value == null -> BoardIdText.RANGE to true
        connected -> BoardIdText.UNIQUE to false
        else -> "${BoardIdText.UNIQUE} ${BoardIdText.LATER}" to false
    }

    /**
     * Of the boards on the network by the ID each has: who has this one
     * already.  It can still be saved, as for two boards that swap theirs.
     */
    public fun takenBy(others: List<Pair<Int, String>>): String? {
        val id = value?.takeIf { it != current } ?: return null
        val names = others.filter { it.first == id }.map { it.second }
        return if (names.isEmpty()) null else BoardIdText.taken(id, names)
    }

    public companion object {
        /** [free]: the lowest number nobody on the network has, for a board without one. */
        public fun of(current: Int, free: Int): BoardIdDraft =
            BoardIdDraft(current, (if (current > 0) current else free).toString())
    }
}

/** The words of the box, the same on iOS. */
public object BoardIdText {
    public const val TITLE: String = "Board ID"
    public const val CHANGE: String = "Change…"
    public const val UNIQUE: String = "1–254, unique within your network."
    public const val LATER: String = "Changes apply at the next connect."
    public const val RANGE: String = "Enter a number from 1 to 254."

    public fun label(id: Int, queued: Boolean): String =
        if (id == 0) "ID: not set" else "ID: $id" + if (queued) "  (queued)" else ""

    public fun taken(id: Int, names: List<String>): String =
        "${BoardText.names(names)} already ${if (names.size == 1) "has" else "have"} ID $id. A base station cannot tell" +
            " boards with the same ID apart, and it refuses to test their pyro channels."
}
