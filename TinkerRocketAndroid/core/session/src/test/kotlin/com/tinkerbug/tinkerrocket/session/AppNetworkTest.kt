package com.tinkerbug.tinkerrocket.session

import kotlin.random.Random
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * The app's network ([AppNetwork], user 2026-12-27): the ID is a number the
 * user types or has picked, apart from the name, and every board in My Devices
 * has a state against it.  iOS: AppNetworkTests, the same cases.
 */
class AppNetworkTest {

    // ── A typed ID ───────────────────────────────────────────────────────

    @Test
    fun aTypedId_isAWholeNumberFromOneTo255() {
        assertEquals(1, AppNetwork.idFromText("1"))
        assertEquals(255, AppNetwork.idFromText("255"))
        assertEquals(42, AppNetwork.idFromText(" 42 "))
        assertEquals(7, AppNetwork.idFromText("007"))
        for (bad in listOf("", " ", "0", "256", "1000", "-5", "4.2", "4a", "forty", "٤٢", "99999999999999999999")) {
            assertNull(AppNetwork.idFromText(bad), bad)
        }
    }

    // ── Another ID ───────────────────────────────────────────────────────

    @Test
    fun anotherId_isNeverOneToAvoidNorZero() {
        val random = Random(1)
        val seen = mutableSetOf<Int>()
        repeat(5_000) {
            val id = AppNetwork.anotherId(setOf(42, 7, 0), random)
            assertTrue(id in 1..255)
            assertTrue(id != 42 && id != 7)
            seen += id
        }
        assertTrue(seen.size > 200, "it draws from all of them")
    }

    @Test
    fun anotherId_withOneLeft() {
        assertEquals(200, AppNetwork.anotherId((1..255).toSet() - 200, Random(1)))
    }

    // ── A board's state ──────────────────────────────────────────────────

    private fun board(on: Int, queued: Int? = null, read: Boolean = true) = KnownDevice(
        unitID = "a1b2c3d4", networkID = on, pendingNetworkID = queued,
        lastSeenRefSeconds = if (read) 800_000_000.0 else null,
    )

    @Test
    fun aBoardsState() {
        assertEquals(AppNetwork.BoardState.On, AppNetwork.stateOf(board(on = 42), 42))
        assertEquals(AppNetwork.BoardState.Other(7), AppNetwork.stateOf(board(on = 7), 42))
        // Read, and it has no network yet: factory settings.
        assertEquals(AppNetwork.BoardState.Other(0), AppNetwork.stateOf(board(on = 0), 42))
        // A record that was never read says nothing of its board's network.
        assertEquals(AppNetwork.BoardState.Unread, AppNetwork.stateOf(board(on = 0, read = false), 42))
        // The move is queued: it is still on the old one.
        assertEquals(AppNetwork.BoardState.Queued(7), AppNetwork.stateOf(board(on = 7, queued = 42), 42))
        assertEquals(
            AppNetwork.BoardState.Queued(0),
            AppNetwork.stateOf(board(on = 0, queued = 42, read = false), 42),
        )
        // A move queued to an ID the app has since left.
        assertEquals(AppNetwork.BoardState.Other(7), AppNetwork.stateOf(board(on = 7, queued = 9), 42))
        assertEquals(AppNetwork.BoardState.Leaving(9), AppNetwork.stateOf(board(on = 42, queued = 9), 42))
    }

    /** It is where its owner has it: not to be moved with the user's own. */
    @Test
    fun anotherOwnersBoard_staysOnItsNetwork() {
        fun state(on: Int, queued: Int? = null) = AppNetwork.stateOf(board(on, queued), 42, isAnothers = true)
        assertEquals(AppNetwork.BoardState.Anothers(7), state(on = 7))
        assertFalse(state(on = 7).needsMove)
        assertEquals(AppNetwork.BoardState.On, state(on = 42))
        // One that the user has set to move.
        assertEquals(AppNetwork.BoardState.Queued(7), state(on = 7, queued = 42))
    }

    /** "Move all devices" acts on the boards My Devices marks as on another network: one rule, said twice. */
    @Test
    fun whatNeedsAMove_isWhatMyDevicesMarks() {
        for (appId in listOf(1, 42, 255)) {
            for (on in listOf(0, 1, 7, 42, 255)) {
                for (queued in listOf(null, 1, 7, 42, 255)) {
                    for (read in listOf(true, false)) {
                        val rec = board(on, queued, read)
                        assertEquals(
                            rec.isOffNetwork(appId), AppNetwork.stateOf(rec, appId).needsMove,
                            "app $appId, on $on, queued $queued, read $read",
                        )
                    }
                }
            }
        }
    }
}
