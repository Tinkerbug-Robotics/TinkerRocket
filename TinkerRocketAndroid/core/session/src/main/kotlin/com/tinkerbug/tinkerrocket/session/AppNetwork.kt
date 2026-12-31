package com.tinkerbug.tinkerrocket.session

import kotlin.random.Random

/**
 * The app's network: a name and an ID.  The ID is what the boards use; the
 * name is this app's label for it.  First launch takes the ID from the name
 * ([NetworkIdentity.networkIdForName]).  After that the two are changed apart,
 * on the Network page: a rename keeps the ID, and the ID is a number the user
 * types or has picked (user 2026-12-27: where to change the ID when another
 * flyer has the same one was hard to find, and meant inventing a new name).
 * iOS twin: `AppNetwork` (Models/AppNetwork.swift), the same rules.
 */
public object AppNetwork {

    /** The IDs a network can have.  0 is the firmware's factory value and the app's "not set" (#150). */
    public val ID_RANGE: IntRange = 1..255

    /** What a typed ID is worth: null unless it is a whole number from 1 to 255. */
    public fun idFromText(text: String): Int? {
        val trimmed = text.trim()
        if (trimmed.isEmpty() || !trimmed.all { it in '0'..'9' }) return null
        return trimmed.toIntOrNull()?.takeIf { it in ID_RANGE }
    }

    /**
     * Another ID, for a network that turns out to share its ID with someone
     * else's at the field: any of the 255 that is not in [avoiding].
     */
    public fun anotherId(avoiding: Set<Int>, random: Random = Random.Default): Int =
        ID_RANGE.filter { it !in avoiding }.randomOrNull(random) ?: ID_RANGE.first

    /**
     * How a board in My Devices stands to the app's network, from what it last
     * reported and what is queued for it.
     */
    public sealed interface BoardState {
        /**
         * Whether "Move all devices" has something to do for it.  The same
         * boards as [KnownDevice.isOffNetwork], but for another owner's.
         */
        public val needsMove: Boolean

        /** On the app's ID, nothing queued. */
        public data object On : BoardState {
            override val needsMove: Boolean get() = false
        }

        /** Still on [from]; the move to the app's ID goes out at its next Bluetooth connection. */
        public data class Queued(val from: Int) : BoardState {
            override val needsMove: Boolean get() = false
        }

        /** On this other ID (0: it has none yet), and no move to the app's is queued. */
        public data class Other(val id: Int) : BoardState {
            override val needsMove: Boolean get() = true
        }

        /** On this other ID, and it has another owner: it stays with theirs. */
        public data class Anothers(val id: Int) : BoardState {
            override val needsMove: Boolean get() = false
        }

        /** On the app's ID, with a move to [to] queued from before the app's network was changed back. */
        public data class Leaving(val to: Int) : BoardState {
            override val needsMove: Boolean get() = true
        }

        /** Never read: the record does not say which network it is on. */
        public data object Unread : BoardState {
            override val needsMove: Boolean get() = false
        }
    }

    /** [isAnothers]: [OwnerCodeStore.isAnothers]. */
    public fun stateOf(rec: KnownDevice, appId: Int, isAnothers: Boolean = false): BoardState {
        if (isAnothers && rec.isOffNetwork(appId)) return BoardState.Anothers(rec.networkID)
        val target = rec.pendingNetworkID
        return when {
            target == null -> when {
                rec.networkID == appId -> BoardState.On
                rec.networkID == 0 && rec.lastSeenRefSeconds == null -> BoardState.Unread
                else -> BoardState.Other(rec.networkID)
            }
            target == appId -> BoardState.Queued(rec.networkID)
            rec.networkID == appId -> BoardState.Leaving(target)
            else -> BoardState.Other(rec.networkID)
        }
    }
}
