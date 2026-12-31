package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import java.io.File
import java.util.UUID
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * Whose telemetry a link carries, for the pre-flight checklist.  A rocket's
 * run is ticked, un-ticked and frozen by live telemetry, so reading a link as
 * the wrong rocket's writes into the wrong rocket's record.  These pin the
 * one rule every checklist screen goes through (RocketFlownBy.kt; iOS
 * PreflightLinkTests).
 */
class RocketFlownByTest {

    private fun dir(): File =
        File.createTempFile("flown", "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }

    private fun store() = RocketProfileStore(dir(), MemProfileStorage(), nowMs = { 1_000 })

    /** My Devices as a phone has it after a direct link to each board. */
    private fun registry(vararg boards: Triple<String, String, Int>, nid: Int = 7): KnownDeviceStore =
        KnownDeviceStore(InMemoryKnownStorage(), nowEpochMillis = { 0L }).apply {
            boards.forEach { (unit, name, rid) ->
                deviceDidReportIdentity(unit, name, BleDeviceType.ROCKET, nid, rid, pusher = null)
            }
        }

    private fun board(unit: String) =
        DeviceIdentity(unitId = unit, deviceType = BleDeviceType.ROCKET)

    private fun baseStation(nid: Int = 7, unit: String = "base0001") =
        DeviceIdentity(unitId = unit, networkId = nid, deviceType = BleDeviceType.BASE_STATION)

    private fun heard(rid: Int, name: String) =
        RelayedRocket(rocketId = rid, unitName = name, telemetry = TelemetryData(), lastSeenMs = 0)

    /**
     * The same from a base station that says which board it hears ("rui"):
     * [board] is its hardware ID, "" for "cannot say right now".
     */
    private fun heard(rid: Int, name: String, board: String) = RelayedRocket(
        rocketId = rid, unitName = name, lastSeenMs = 0,
        telemetry = TelemetryData(sourceRocketId = rid, sourceUnitId = board),
    )

    /** [checklistCannotTell], every rocket having a checklist unless [has] says otherwise. */
    private fun cannotTell(
        bs: DeviceIdentity,
        focus: Int?,
        remotes: List<RelayedRocket>,
        store: RocketProfileStore,
        known: KnownDeviceStore?,
        shared: Boolean = false,
        virtual: Boolean = false,
        has: (UUID) -> Boolean = { true },
    ): String? = checklistCannotTell(bs, focus, remotes, store, known, shared, virtual) { has(it.rocketId) }

    /** The list of the one board in [rocket]; none in it: the rocket's own. */
    private fun list(store: RocketProfileStore, rocket: UUID) =
        ChecklistId(rocket, store.boardsIn(rocket).singleOrNull())

    /** Why the list of the one board in [rocket] is not read. */
    private fun checklistPause(
        rocket: UUID,
        link: DeviceIdentity,
        boardId: Int?,
        remotes: List<RelayedRocket>,
        store: RocketProfileStore,
        known: KnownDeviceStore?,
        shared: Boolean = false,
        isVirtual: Boolean = false,
    ): String? = checklistPause(list(store, rocket), link, boardId, remotes, store, known, shared, isVirtual)

    // ── Which rocket a link speaks for ───────────────────────────────────

    @Test
    fun aBoard_speaksForTheRocketItIsIn() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        store.moveBoard("boardA", alpha.id)
        val flown = assertNotNull(flownRocket(board("boardA"), null, emptyList(), store, null))
        assertEquals(alpha.id, flown.rocketId)
        assertEquals("boardA", flown.unitId)
        assertEquals(ChecklistId(alpha.id, "boardA"), flown.list)
        assertEquals(store.settingsOf(alpha.id), flown.settings)
        // Another board in it speaks for the same rocket, with the same
        // settings: they are the rocket's.
        store.moveBoard("boardA2", alpha.id)
        assertEquals(
            flown.copy(unitId = "boardA2"),
            flownRocket(board("boardA2"), null, emptyList(), store, null),
        )
    }

    /**
     * Before the identity readback the link has no unit id, and a board that
     * is in no rocket has no rocket: neither speaks for one, whatever the
     * active rocket is.
     */
    @Test
    fun aLinkWithNoRocket_speaksForNone() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        store.moveBoard("boardA", alpha.id)
        store.setActive(alpha.id)
        assertNull(flownRocket(board(""), null, emptyList(), store, null))
        assertNull(flownRocket(board("stray"), null, emptyList(), store, null))
        // A link whose kind is not known yet is not a rocket's either.
        assertNull(
            flownRocket(DeviceIdentity(unitId = "boardA"), null, emptyList(), store, null),
        )
        // A record is kept for a board that is in no rocket, too (its
        // calibrations): it speaks for none.
        store.saveMagCal(
            "boardB",
            MagCalData(
                offsetX = 1, offsetY = 2, offsetZ = 3, fieldRuT = 48f, residualUT = 0.5f,
                calibratedOnUnitID = "boardB", calibratedAtMs = 1_000,
            ),
        )
        assertNotNull(store.boards.value["boardB"])
        assertNull(flownRocket(board("boardB"), null, emptyList(), store, null))
        // Taken out of its rocket, a board stops speaking for it, though the
        // rocket it was last in is kept.
        store.unassignBoard("boardA")
        assertEquals(alpha, store.lastRocketOf("boardA"))
        assertNull(flownRocket(board("boardA"), null, emptyList(), store, null))
        // And one whose rocket was deleted.
        store.moveBoard("boardA", alpha.id)
        assertNotNull(flownRocket(board("boardA"), null, emptyList(), store, null))
        store.deleteRocket(alpha.id)
        assertNull(flownRocket(board("boardA"), null, emptyList(), store, null))
    }

    /**
     * The defect: the dashboard read every link as the ACTIVE rocket's.  With
     * Alpha active and Bravo's board connected, Bravo's telemetry ticked and
     * un-ticked Alpha's list.
     */
    @Test
    fun anotherRocketsBoard_isNotTheActiveRockets() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        val bravo = store.addRocket("Bravo")
        store.moveBoard("boardA", alpha.id)
        store.setActive(alpha.id)
        store.moveBoard("boardB", bravo.id)
        assertEquals(
            bravo.id,
            flownRocket(board("boardB"), null, emptyList(), store, null)?.rocketId,
        )
    }

    @Test
    fun aBaseStation_speaksForTheRocketItFollows_onceHeard() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        store.moveBoard("boardA", alpha.id)
        val known = registry(Triple("boardA", "Alpha FC", 1))
        val bs = baseStation()
        assertNull(flownRocket(bs, null, emptyList(), store, known), "following nothing")
        // Re-seeded on reconnect, before the rocket is heard on this
        // connection: the last frame is empty, not this rocket's.
        assertNull(flownRocket(bs, 1, emptyList(), store, known))

        val flown = assertNotNull(flownRocket(bs, 1, listOf(heard(1, "Alpha FC")), store, known))
        assertEquals(alpha.id, flown.rocketId)
        assertEquals("boardA", flown.unitId)

        // It moves on to a rocket My Devices does not know.
        val both = listOf(heard(1, "Alpha FC"), heard(2, "Stranger"))
        assertNull(flownRocket(bs, 2, both, store, known))
        // Board IDs are per network.
        assertNull(flownRocket(baseStation(nid = 8), 1, listOf(heard(1, "Alpha FC")), store, known))
        // No registry to look the rocket up in.
        assertNull(flownRocket(bs, 1, listOf(heard(1, "Alpha FC")), store, null))
    }

    /**
     * Two boards in My Devices on one board ID: the name the base
     * station relays picks between them.  When it picks neither (neither has
     * the name, or both do, as two boards set up with Skip, or none has been
     * relayed yet) the base station names no rocket, and both checklists and
     * the dashboard's line say why: nothing else on screen would.
     */
    @Test
    fun aBaseStation_twoBoardsOnOneBoardId_areToldApartByTheRelayedName() {
        val store = store()
        val booster = store.addRocket("Booster")
        val sustainer = store.addRocket("Sustainer")
        val other = store.addRocket("Other")
        store.moveBoard("boardB", booster.id)
        store.moveBoard("boardS", sustainer.id)
        store.moveBoard("boardO", other.id)
        val known = registry(Triple("boardB", "Booster", 1), Triple("boardS", "Sustainer", 1))
        val bs = baseStation()
        val named = listOf(heard(1, "Sustainer"))
        assertEquals(sustainer.id, flownRocket(bs, 1, named, store, known)?.rocketId)
        assertEquals(sustainer.id, rocketNamed(bs, 1, named, store, known)?.rocketId)
        assertNull(checklistPause(sustainer.id, bs, 1, named, store, known))
        // Booster is simply not on the air: "Not connected" is the whole truth.
        assertNull(checklistPause(booster.id, bs, 1, named, store, known))
        assertNull(cannotTell(bs, 1, named, store, known))

        // A name neither board has, and no name relayed yet (the roster
        // starts empty with every connection): each has its own sentence,
        // since "give one a different name" is no advice for the second.
        val cases = mapOf(
            "TinkerRocket" to PreflightChecklist.pausedTwoBoards(1),
            "" to PreflightChecklist.nameNotHeard(1),
        )
        for ((name, why) in cases) {
            val unnamed = listOf(heard(1, name))
            assertNull(flownRocket(bs, 1, unnamed, store, known), name)
            assertNull(rocketNamed(bs, 1, unnamed, store, known), name)
            assertEquals(why, checklistPause(booster.id, bs, 1, unnamed, store, known), name)
            assertEquals(why, checklistPause(sustainer.id, bs, 1, unnamed, store, known), name)
            assertNull(checklistPause(other.id, bs, 1, unnamed, store, known), name)
            assertEquals(why, cannotTell(bs, 1, unnamed, store, known), name)
        }
        // Both boards under one name.
        val why = PreflightChecklist.pausedTwoBoards(1)
        val same = registry(Triple("boardB", "TinkerRocket", 1), Triple("boardS", "TinkerRocket", 1))
        val relayed = listOf(heard(1, "TinkerRocket"))
        assertNull(flownRocket(bs, 1, relayed, store, same))
        assertEquals(why, checklistPause(booster.id, bs, 1, relayed, store, same))
        assertEquals(why, cannotTell(bs, 1, relayed, store, same))

        // Not before the number is heard, when following nothing, on a
        // board's own link, for the Virtual Rocket, or when neither board is
        // in a rocket (nobody's checklist is missing a line).
        val unnamed = listOf(heard(1, "TinkerRocket"))
        assertNull(checklistPause(booster.id, bs, 1, emptyList(), store, known))
        assertNull(checklistPause(booster.id, bs, null, unnamed, store, known))
        assertNull(checklistPause(booster.id, board("boardB"), 1, unnamed, store, known))
        assertNull(cannotTell(bs, 1, emptyList(), store, known))
        assertNull(cannotTell(bs, 1, unnamed, store, known, virtual = true))
        assertNull(cannotTell(bs, 1, unnamed, store(), known))
        // Nor when neither rocket has a checklist: no line is missing then,
        // and a rocket with no steps shows none under a link that names it.
        assertNull(cannotTell(bs, 1, unnamed, store, known) { false })
        assertNull(cannotTell(bs, 1, unnamed, store, known) { it == other.id })
        assertEquals(why, cannotTell(bs, 1, unnamed, store, known) { it == booster.id })
    }

    /** A board ID two boards in range seem to share: the checklist says so. */
    @Test
    fun aBaseStation_followingASharedBoardId_saysWhyItIsNotRead() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        store.moveBoard("boardA", alpha.id)
        val known = registry(Triple("boardA", "Alpha FC", 1))
        val bs = baseStation()
        val remotes = listOf(heard(1, "Alpha FC"))
        assertNull(checklistPause(alpha.id, bs, 1, remotes, store, known), "read as usual")
        val why = PreflightChecklist.pausedSharedNumber(1)
        assertEquals(why, checklistPause(alpha.id, bs, 1, remotes, store, known, shared = true))
        assertNull(
            checklistPause(alpha.id, bs, 1, remotes, store, known, shared = true, isVirtual = true),
        )
        // The link reads nothing, yet still names its rocket: the dashboard
        // keeps the line and the checklist opens.  One board on the ID is no
        // "can't tell which".
        assertNull(flownRocket(bs, 1, remotes, store, known, shared = true))
        assertEquals(alpha.id, rocketNamed(bs, 1, remotes, store, known, shared = true)?.rocketId)
        assertNull(cannotTell(bs, 1, remotes, store, known))
        assertNull(cannotTell(bs, 1, remotes, store, known, shared = true))
    }

    /**
     * The usual way a person's own board ID gets flagged: two of their boards
     * on it, both switched on.  The relayed name then alternates about once
     * a second, so nothing here may go by it: the link names no rocket; both
     * checklists hold the paused sentence and the dashboard's slot its own,
     * whatever name is relayed.
     */
    @Test
    fun aSharedBoardId_twoOfYourBoardsAreOn_namesNeitherWhateverTheRelayedName() {
        val store = store()
        val booster = store.addRocket("Booster")
        val sustainer = store.addRocket("Sustainer")
        val other = store.addRocket("Other")
        store.moveBoard("boardB", booster.id)
        store.moveBoard("boardS", sustainer.id)
        store.moveBoard("boardO", other.id)
        val known = registry(Triple("boardB", "Booster", 1), Triple("boardS", "Sustainer", 1))
        val bs = baseStation()
        val why = PreflightChecklist.pausedSharedNumber(1)
        for (name in listOf("Booster", "Sustainer", "")) {
            val remotes = listOf(heard(1, name))
            assertNull(flownRocket(bs, 1, remotes, store, known, shared = true), name)
            assertNull(rocketNamed(bs, 1, remotes, store, known, shared = true), name)
            assertEquals(
                why, checklistPause(booster.id, bs, 1, remotes, store, known, shared = true), name,
            )
            assertEquals(
                why, checklistPause(sustainer.id, bs, 1, remotes, store, known, shared = true), name,
            )
            assertNull(checklistPause(other.id, bs, 1, remotes, store, known, shared = true), name)
            // The slot speaks of the missing line, not of auto steps: the
            // lists may have none, or be flown already.
            assertEquals(
                PreflightChecklist.sharedNumberNoLine(1),
                cannotTell(bs, 1, remotes, store, known, shared = true), name,
            )
            assertNull(cannotTell(bs, 1, remotes, store, known, shared = true) { false }, name)
            assertNull(cannotTell(bs, 1, remotes, store, known, shared = true, virtual = true), name)
        }
        // The flag gone and the name steady, the named board is read again.
        val steady = listOf(heard(1, "Booster"))
        assertEquals(booster.id, flownRocket(bs, 1, steady, store, known)?.rocketId)
        assertEquals(booster.id, rocketNamed(bs, 1, steady, store, known)?.rocketId)
        assertNull(checklistPause(sustainer.id, bs, 1, steady, store, known))
    }

    // ── The board the base station names ("rui") ─────────────────────────

    /**
     * The case the name could never settle: two boards set up with Skip, both
     * "TinkerRocket" on board ID 1.  The hardware ID the base station relays
     * picks the board; "" takes that back (the board restarted, or the other
     * was switched on in its place), and then the name is not asked, since it
     * is still the last board's.  iOS
     * testTwoBoardsWithOneNameAreToldApartByTheRelayedBoardID.
     */
    @Test
    fun aBaseStation_twoBoardsWithOneName_areToldApartByTheRelayedBoardId() {
        val store = store()
        val booster = store.addRocket("Booster")
        val sustainer = store.addRocket("Sustainer")
        val other = store.addRocket("Other")
        store.moveBoard("boardB", booster.id)
        store.moveBoard("boardS", sustainer.id)
        store.moveBoard("boardO", other.id)
        val same = registry(Triple("boardB", "TinkerRocket", 1), Triple("boardS", "TinkerRocket", 1))
        val bs = baseStation()

        val isS = listOf(heard(1, "TinkerRocket", board = "boardS"))
        val flown = assertNotNull(flownRocket(bs, 1, isS, store, same))
        assertEquals(sustainer.id, flown.rocketId)
        assertEquals("boardS", flown.unitId)
        assertEquals(sustainer.id, rocketNamed(bs, 1, isS, store, same)?.rocketId)
        assertNull(checklistPause(sustainer.id, bs, 1, isS, store, same))
        assertNull(checklistPause(booster.id, bs, 1, isS, store, same))
        assertNull(cannotTell(bs, 1, isS, store, same))

        // The other board switched on in its place, and its beacon heard.
        val isB = listOf(heard(1, "TinkerRocket", board = "boardB"))
        assertEquals(booster.id, flownRocket(bs, 1, isB, store, same)?.rocketId)

        // Between the swap and that beacon the base station says "": neither.
        val waiting = PreflightChecklist.nameNotHeard(1)
        val notSaid = listOf(heard(1, "TinkerRocket", board = ""))
        assertNull(flownRocket(bs, 1, notSaid, store, same))
        assertNull(rocketNamed(bs, 1, notSaid, store, same))
        assertEquals(waiting, checklistPause(booster.id, bs, 1, notSaid, store, same))
        assertEquals(waiting, checklistPause(sustainer.id, bs, 1, notSaid, store, same))
        assertNull(checklistPause(other.id, bs, 1, notSaid, store, same))
        assertEquals(waiting, cannotTell(bs, 1, notSaid, store, same))
        assertNull(cannotTell(bs, 1, notSaid, store, same) { false })

        // Told apart by name as well: the name is still not asked.  It is the
        // one the LAST board said, and that board may be the one swapped out.
        val named = registry(Triple("boardB", "Booster", 1), Triple("boardS", "Sustainer", 1))
        val staleName = listOf(heard(1, "Sustainer", board = ""))
        assertNull(flownRocket(bs, 1, staleName, store, named))
        assertEquals(waiting, checklistPause(sustainer.id, bs, 1, staleName, store, named))
        assertEquals(waiting, cannotTell(bs, 1, staleName, store, named))

        // A frame with no "rui" at all (an older board's beacon): the name.
        val old = listOf(heard(1, "Sustainer"))
        assertNull(old.first().relayedUnitId)
        assertEquals(sustainer.id, flownRocket(bs, 1, old, store, named)?.rocketId)
        assertNull(cannotTell(bs, 1, old, store, named))
    }

    /**
     * With one board on the board ID "" changes nothing: the board ID is
     * enough, as it was.  Only a hardware ID says the board on the air is not it.
     */
    @Test
    fun aBaseStation_oneBoardOnTheId_isReadWhileItCannotSayWhichBoard() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        store.moveBoard("boardA", alpha.id)
        val known = registry(Triple("boardA", "Alpha FC", 1))
        val bs = baseStation()
        val notSaid = listOf(heard(1, "Alpha FC", board = ""))
        assertEquals(alpha.id, flownRocket(bs, 1, notSaid, store, known)?.rocketId)
        assertNull(checklistPause(alpha.id, bs, 1, notSaid, store, known))
        assertNull(cannotTell(bs, 1, notSaid, store, known))
    }

    /**
     * Another flyer's board on the same network and board ID, or one this
     * phone has never connected to: the base station names a board My Devices
     * does not have.  It was read as this phone's board on that ID; now it is
     * nobody's, and the checklist and the dashboard say so,
     * since nothing else on the screen would.  iOS
     * testABoardMyDevicesDoesNotHaveIsNotReadAsTheBoardOnItsID.
     */
    @Test
    fun aBaseStation_hearingABoardMyDevicesDoesNotHave_readsItAsNobodys() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        val other = store.addRocket("Other")
        store.moveBoard("boardA", alpha.id)
        store.moveBoard("boardO", other.id)
        val known = registry(Triple("boardA", "Alpha FC", 1))
        val bs = baseStation()
        val why = PreflightChecklist.boardNotInMyDevices(1)

        val stranger = listOf(heard(1, "Alpha FC", board = "ffff9999"))
        assertNull(flownRocket(bs, 1, stranger, store, known))
        assertNull(rocketNamed(bs, 1, stranger, store, known))
        assertEquals(why, checklistPause(alpha.id, bs, 1, stranger, store, known))
        assertNull(checklistPause(other.id, bs, 1, stranger, store, known))
        assertEquals(why, cannotTell(bs, 1, stranger, store, known))
        // Only where a checklist line is missing.
        assertNull(cannotTell(bs, 1, stranger, store, known) { false })
        assertNull(cannotTell(bs, 1, stranger, store, known) { it == other.id })
        assertNull(cannotTell(bs, 1, stranger, store, known, virtual = true))

        // Alpha's own board on that ID: read.
        val own = listOf(heard(1, "Alpha FC", board = "boardA"))
        assertEquals(alpha.id, flownRocket(bs, 1, own, store, known)?.rocketId)
        assertNull(checklistPause(alpha.id, bs, 1, own, store, known))
        assertNull(cannotTell(bs, 1, own, store, known))

        // A stranger on an ID none of this phone's boards is on: nobody's
        // checklist is missing a line, so nothing is said.
        val elsewhere = listOf(heard(2, "Dart", board = "ffff9999"))
        assertNull(flownRocket(bs, 2, elsewhere, store, known))
        assertNull(checklistPause(alpha.id, bs, 2, elsewhere, store, known))
        assertNull(cannotTell(bs, 2, elsewhere, store, known))
    }

    /**
     * A board given a new board ID from another phone: My Devices here still
     * has the old one.  The relayed hardware ID finds it; the board ID alone (a
     * base station that relays none) does not.
     */
    @Test
    fun aBaseStation_aBoardRenumberedElsewhere_isFoundByTheRelayedBoardId() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        store.moveBoard("boardA", alpha.id)
        val known = registry(Triple("boardA", "Alpha FC", 1))
        val bs = baseStation()
        assertNull(flownRocket(bs, 4, listOf(heard(4, "Alpha FC")), store, known))
        val byId = listOf(heard(4, "Alpha FC", board = "boardA"))
        val flown = assertNotNull(flownRocket(bs, 4, byId, store, known))
        assertEquals(alpha.id, flown.rocketId)
        assertEquals("boardA", flown.unitId)
        assertNull(cannotTell(bs, 4, byId, store, known))
    }

    /**
     * The relayed hardware ID does not undo the shared-ID flag: while two
     * boards seem to be on the board ID a frame may be either's, whichever the
     * last beacon named.  And with one of this phone's boards on it the
     * dashboard's line still names its rocket, steadily, though the relayed
     * hardware ID alternates between it and a board that is not this phone's.
     */
    @Test
    fun aSharedBoardId_readsNoneWhateverTheRelayedHardwareId() {
        val store = store()
        val booster = store.addRocket("Booster")
        val sustainer = store.addRocket("Sustainer")
        store.moveBoard("boardB", booster.id)
        store.moveBoard("boardS", sustainer.id)
        val bs = baseStation()
        val why = PreflightChecklist.pausedSharedNumber(1)

        val two = registry(Triple("boardB", "TinkerRocket", 1), Triple("boardS", "TinkerRocket", 1))
        for (board in listOf("boardB", "boardS", "", "ffff9999")) {
            val remotes = listOf(heard(1, "TinkerRocket", board = board))
            assertNull(flownRocket(bs, 1, remotes, store, two, shared = true), board)
            assertNull(rocketNamed(bs, 1, remotes, store, two, shared = true), board)
            assertEquals(why, checklistPause(booster.id, bs, 1, remotes, store, two, shared = true), board)
            assertEquals(why, checklistPause(sustainer.id, bs, 1, remotes, store, two, shared = true), board)
            assertEquals(
                PreflightChecklist.sharedNumberNoLine(1),
                cannotTell(bs, 1, remotes, store, two, shared = true), board,
            )
        }

        val one = registry(Triple("boardB", "Booster", 1))
        for (board in listOf("boardB", "ffff9999", "", "boardB")) {
            val remotes = listOf(heard(1, "Booster", board = board))
            assertNull(flownRocket(bs, 1, remotes, store, one, shared = true), board)
            assertEquals(
                booster.id, rocketNamed(bs, 1, remotes, store, one, shared = true)?.rocketId, board,
            )
            assertEquals(why, checklistPause(booster.id, bs, 1, remotes, store, one, shared = true), board)
            assertNull(cannotTell(bs, 1, remotes, store, one, shared = true), board)
        }
    }

    /**
     * Why a base station is not read is said of the rockets the boards on the
     * ID are in, not of the one a board was last in: that rocket's checklist
     * is not paused by a board that was taken out of it, and misses no line.
     */
    @Test
    fun theRocketABoardWasLastIn_isNotSaidToBeUnread() {
        val known = registry(Triple("boardB", "TinkerRocket", 1), Triple("boardS", "TinkerRocket", 1))
        val bs = baseStation()
        val remotes = listOf(heard(1, "TinkerRocket"))
        for (shared in listOf(false, true)) {
            val store = store()
            val booster = store.addRocket("Booster")
            val sustainer = store.addRocket("Sustainer")
            store.moveBoard("boardB", booster.id)
            store.moveBoard("boardS", sustainer.id)
            fun pause(rocket: UUID) = checklistPause(rocket, bs, 1, remotes, store, known, shared = shared)
            fun missed(rocket: UUID) = cannotTell(bs, 1, remotes, store, known, shared = shared) { it == rocket }
            for (rocket in listOf(booster.id, sustainer.id)) {
                assertNotNull(pause(rocket), "shared $shared")
                assertNotNull(missed(rocket), "shared $shared")
            }

            store.unassignBoard("boardB")
            assertEquals(booster, store.lastRocketOf("boardB"))
            assertNull(pause(booster.id), "shared $shared")
            assertNull(missed(booster.id), "shared $shared")
            // The other board on the ID is still in its rocket.
            assertNotNull(pause(sustainer.id), "shared $shared")
            assertNotNull(missed(sustainer.id), "shared $shared")
        }
    }

    /**
     * A session sets "telemetry received" a moment before it publishes its
     * first frame.  The frame it starts with is no rocket's, whatever the
     * flag says: read as heard it is a live pad frame with every flag clear.
     */
    @Test
    fun theFrameASessionStartsWith_isNeverHeard() {
        assertFalse(preflightFrame(TelemetryData(), hasReceivedTelemetry = true, telemetryAgeMs = 0).second)
        assertTrue(preflightFrame(TelemetryData(state = "READY"), hasReceivedTelemetry = true, telemetryAgeMs = 0).second)
    }

    /**
     * Two boards set to one board ID reach a base station as one: a frame may
     * be the other board's, or a blend of both.  It speaks for neither.  A
     * board's own link carries only that board, whatever the flag.
     */
    @Test
    fun aBaseStation_followingASharedBoardId_speaksForNone() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        store.moveBoard("boardA", alpha.id)
        val known = registry(Triple("boardA", "Alpha FC", 1))
        val remotes = listOf(heard(1, "Alpha FC"))
        assertEquals(alpha.id, flownRocket(baseStation(), 1, remotes, store, known)?.rocketId)
        assertNull(flownRocket(baseStation(), 1, remotes, store, known, shared = true))
        assertEquals(
            alpha.id,
            flownRocket(board("boardA"), null, emptyList(), store, known, shared = true)?.rocketId,
        )
    }

    /** A base station on network 7 on a fake radio, its identity read. */
    private fun TestScope.baseStationSession(): Pair<DeviceSession, FakeFirmware> {
        val fw = FakeFirmware(backgroundScope).apply {
            configJson = null
            configPyroJson = null
            configIdentityJson =
                """{"type":"config_identity","uid":"base0001","un":"Base","nid":7,"dt":"B"}"""
            pushEchoWithConfig = false
        }
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-B-Test",
            clock = { currentTime },
        )
        session.start()
        runCurrent()
        advanceTimeBy(1100)
        runCurrent()
        return session to fw
    }

    /** One relayed frame; [dup] is the base station saying two boards answer to [rid]. */
    private fun FakeFirmware.relay(rid: Int, name: String, dup: Boolean = false, state: String = "READY") {
        val flag = if (dup) ",\"dup\":1" else ""
        emitTelemetryJson("{\"rid\":$rid,\"run\":\"$name\",\"st\":\"$state\"$flag}")
    }

    /**
     * The same through a live session: the base station's own "dup" on the
     * followed board's frame is what takes its voice away, and only the
     * followed ID is asked.
     */
    @Test
    fun aBaseStationSession_toldItsBoardIdIsShared_speaksForNone() = runTest {
        val store = store()
        val alpha = store.addRocket("Alpha")
        val bravo = store.addRocket("Bravo")
        store.moveBoard("boardA", alpha.id)
        store.moveBoard("boardB", bravo.id)
        val known = registry(Triple("boardA", "Alpha FC", 1), Triple("boardB", "Bravo FC", 2))
        val (bs, fw) = baseStationSession()
        fw.relay(1, "Alpha FC")
        fw.relay(2, "Bravo FC")
        runCurrent()
        assertEquals(1, bs.focusRocketId.value)
        assertFalse(boardIdShared(bs, 1))
        assertEquals(alpha.id, rocketFlownBy(bs, store, known)?.rocketId)

        fw.relay(1, "Alpha FC", dup = true)
        runCurrent()
        assertTrue(boardIdShared(bs, 1))
        assertNull(rocketFlownBy(bs, store, known))
        // Board ID 2 is not flagged, and following nothing shares nothing.
        assertFalse(boardIdShared(bs, 2))
        assertFalse(boardIdShared(bs, null))

        // Told to follow board ID 2, it speaks for Bravo.
        bs.setFocusRocket(2)
        runCurrent()
        assertEquals(bravo.id, rocketFlownBy(bs, store, known)?.rocketId)

        // Back on board ID 1 it is silent again, until a frame comes without the flag.
        bs.setFocusRocket(1)
        runCurrent()
        assertNull(rocketFlownBy(bs, store, known))
        fw.relay(1, "Alpha FC")
        runCurrent()
        assertEquals(alpha.id, rocketFlownBy(bs, store, known)?.rocketId)
    }

    /**
     * An older base station does not flag a shared ID: the name it relays
     * alternates, and that counts the same for half a minute after the last
     * change.  A steady name again is the board's word.
     */
    @Test
    fun aRelayedNameThatAlternates_namesNeitherBoard() = runTest {
        val store = store()
        val booster = store.addRocket("Booster")
        val sustainer = store.addRocket("Sustainer")
        store.moveBoard("boardB", booster.id)
        store.moveBoard("boardS", sustainer.id)
        val known = registry(Triple("boardB", "Booster", 1), Triple("boardS", "Sustainer", 1))
        val (bs, fw) = baseStationSession()
        val station = baseStation()
        fun relays(name: String) {
            fw.relay(1, name)
            runCurrent()
        }
        fun named() = rocketNamed(station, 1, bs.remoteRockets.value, store, known, boardIdShared(bs, 1))?.rocketId
        fun pause(rocket: UUID) =
            checklistPause(rocket, station, 1, bs.remoteRockets.value, store, known, boardIdShared(bs, 1))
        relays("Booster")
        relays("Sustainer")
        assertFalse(boardIdShared(bs, 1), "one change is a rename")
        assertEquals(sustainer.id, rocketFlownBy(bs, store, known)?.rocketId)

        relays("Booster")
        assertNull(bs.telemetry.value.duplicateId)
        assertTrue(boardIdShared(bs, 1))
        assertNull(rocketFlownBy(bs, store, known))
        assertNull(named())
        for (rocket in listOf(booster.id, sustainer.id)) {
            assertEquals(PreflightChecklist.pausedSharedNumber(1), pause(rocket))
        }
        assertEquals(
            PreflightChecklist.sharedNumberNoLine(1),
            cannotTell(station, 1, bs.remoteRockets.value, store, known, shared = boardIdShared(bs, 1)),
        )

        advanceTimeBy(RelayedRocket.NAME_ALTERNATION_HOLD_MS + 1)
        relays("Booster")
        assertFalse(boardIdShared(bs, 1), "one again")
        assertEquals(booster.id, rocketFlownBy(bs, store, known)?.rocketId)
        assertEquals(booster.id, named())
        assertNull(pause(sustainer.id))
    }

    /** A relayed board that is in no rocket speaks for none. */
    @Test
    fun aRelayedBoardInNoRocket_speaksForNone() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        val known = registry(Triple("boardA", "Alpha FC", 1))
        val heard = listOf(heard(1, "Alpha FC"))
        assertNull(flownRocket(baseStation(), 1, heard, store, known))
        // It was in one, and is no more.
        store.moveBoard("boardA", alpha.id)
        assertEquals(alpha.id, flownRocket(baseStation(), 1, heard, store, known)?.rocketId)
        store.unassignBoard("boardA")
        assertNull(flownRocket(baseStation(), 1, heard, store, known))
    }

    /**
     * The Virtual Rocket's network and board ID can match a real board's, and
     * its flights carry no "simulated" flag.
     */
    @Test
    fun theVirtualRocket_speaksForNone() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        store.moveBoard("boardA", alpha.id)
        val known = registry(Triple("boardA", "Booster", 1))
        val demo = baseStation(unit = "demo0001")
        val remotes = listOf(heard(1, "Booster"))
        assertEquals(alpha.id, flownRocket(demo, 1, remotes, store, known)?.rocketId)
        assertNull(flownRocket(demo, 1, remotes, store, known, isVirtual = true))
    }

    /** The sentences, letter by letter as on iOS (PreflightLinkTests). */
    @Test
    fun whyABaseStationIsNotRead_inWords() {
        assertEquals(
            "Auto steps are paused over the base station: two boards may be using board ID 3. Connect to this " +
                "rocket\u2019s board directly, or give one a different ID in My Devices.",
            PreflightChecklist.pausedSharedNumber(3),
        )
        assertEquals(
            "The base station can\u2019t tell which of your boards with board ID 3 this is, so no checklist is read. " +
                "Connect to the board directly, or give one a different ID or name in My Devices.",
            PreflightChecklist.pausedTwoBoards(3),
        )
        assertEquals(
            "Two boards may be using board ID 3, so the base station can\u2019t tell which of your boards this is. " +
                "Open the checklist from the rocket\u2019s page, or give one a different ID in My Devices.",
            PreflightChecklist.sharedNumberNoLine(3),
        )
        assertEquals(
            "The base station hasn\u2019t said yet which of your boards with board ID 3 this is, so no checklist is " +
                "read. Connect to the board directly to read it now.",
            PreflightChecklist.nameNotHeard(3),
        )
    }

    // ── What the steps may read ──────────────────────────────────────────

    /**
     * Right after the base station is told to follow another board its own last
     * frame is still the old one's.  Each board is read from what was heard of
     * it, followed or not, and one that was not heard has nothing.
     */
    @Test
    fun aBoardIsReadFromItsOwnFrames_whicheverOneIsFollowed() = runTest {
        val (bs, fw) = baseStationSession()
        fw.relay(1, "Alpha FC", state = "INFLIGHT")
        fw.relay(2, "Bravo FC")
        runCurrent()
        for (followed in listOf(1, 2)) {
            bs.setFocusRocket(followed)
            runCurrent()
            assertEquals(followed, bs.focusRocketId.value)
            for ((boardId, state) in listOf(1 to "INFLIGHT", 2 to "READY")) {
                val (frame, heard) = preflightFrame(bs, boardId)
                assertTrue(heard)
                assertEquals(state, frame.state, "board $boardId, $followed followed")
                assertEquals(boardId, frame.sourceRocketId)
            }
        }
        assertFalse(preflightFrame(bs, 3).second)
        assertFalse(preflightFrame(bs, null).second)
    }

    /**
     * A base station goes on marking its last frame live after the board has
     * gone silent (#390).  The steps go by how long ago the board was heard.
     */
    @Test
    fun aBaseStationsFrame_isNotLiveOnceTheBoardIsSilent() {
        val remote = heard(1, "Alpha FC").copy(telemetry = TelemetryData(sourceRocketId = 1), lastSeenMs = 1_000)
        fun status(nowMs: Long, of: RelayedRocket = remote) = preflightFrame(of, nowMs).first.dataStatus
        assertEquals(TelemetryData.DataStatus.LIVE, status(4_000))
        assertEquals(TelemetryData.DataStatus.STALE, status(4_001))
        // A status the rocket itself sent is kept.
        val syncing = TelemetryData(sourceRocketId = 1, dataStatus = TelemetryData.DataStatus.SYNCING)
        assertEquals(TelemetryData.DataStatus.SYNCING, status(60_000, remote.copy(telemetry = syncing)))
    }

    /**
     * Connected is not the same as talking: a direct link that has gone quiet
     * (a file download holds telemetry back) still holds a last frame marked
     * live.
     */
    @Test
    fun aQuietDirectLinksLastFrame_isNotLive() {
        val last = TelemetryData(flightStatusBits = 0x40)
        fun status(ageMs: Long?, of: TelemetryData = last) = preflightFrame(of, true, ageMs).first.dataStatus
        assertEquals(TelemetryData.DataStatus.LIVE, status(3_000))
        assertEquals(TelemetryData.DataStatus.STALE, status(3_001))
        assertEquals(TelemetryData.DataStatus.STALE, status(null))
        // A status the rocket itself sent is kept.
        val syncing = last.copy(dataStatus = TelemetryData.DataStatus.SYNCING)
        assertEquals(TelemetryData.DataStatus.SYNCING, status(null, syncing))
        assertTrue(preflightFrame(last, true, 100).second)
        assertFalse(preflightFrame(last, false, 100).second)
    }

    // ── The dashboard's line ─────────────────────────────────────────────

    /**
     * The case this is for: one base station hears both boards of a rocket.
     * Each is read for its own list, the followed one and the other.
     */
    @Test
    fun aBaseStationThatHearsBothBoardsOfARocket_speaksForEachOnItsOwnId() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        store.moveBoard("boardA", alpha.id)
        store.moveBoard("boardC", alpha.id)
        val known = registry(Triple("boardA", "Main", 1), Triple("boardC", "Backup", 2))
        val bs = baseStation()
        val remotes = listOf(heard(1, "Main"), heard(2, "Backup"))
        val lists = listOf(ChecklistId(alpha.id, "boardA"), ChecklistId(alpha.id, "boardC"))
        for ((i, list) in lists.withIndex()) {
            assertEquals(list, flownRocket(bs, i + 1, remotes, store, known)?.list)
            assertEquals(
                PreflightLine.Progress(list),
                checklistLine(bs, i + 1, remotes, store, known, lists = lists) { true },
            )
        }
        // Only the second one's ID is shared: the first is read as before.
        assertNull(flownRocket(bs, 2, remotes, store, known, shared = true))
        assertNotNull(checklistPause(lists[1], bs, 2, remotes, store, known, shared = true))
        assertNull(checklistPause(lists[0], bs, 2, remotes, store, known, shared = true))
        // The rocket's own list, from before it had a board, is nobody's to read.
        assertNull(checklistPause(ChecklistId(alpha.id), bs, 2, remotes, store, known, shared = true))
    }

    /** A board without steps says so only beside another list of its rocket. */
    @Test
    fun aBoardWithNoSteps_hasALineOnlyWhereItsRocketHasAChecklist() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        val bravo = store.addRocket("Bravo")
        store.moveBoard("boardA", alpha.id)
        store.moveBoard("boardC", alpha.id)
        store.moveBoard("boardB", bravo.id)
        val first = ChecklistId(alpha.id, "boardA")
        val second = ChecklistId(alpha.id, "boardC")
        fun line(unit: String, withSteps: Set<ChecklistId>, lists: Set<ChecklistId> = withSteps) =
            checklistLine(board(unit), null, emptyList(), store, null, lists = lists) { it in withSteps }

        assertNull(line("boardA", emptySet()))
        assertNull(line("boardC", emptySet(), lists = setOf(first)), "headings alone are no checklist")
        assertEquals(PreflightLine.Progress(first), line("boardA", setOf(first)))
        assertEquals(PreflightLine.Progress(second), line("boardC", setOf(first)))
        assertNull(line("boardB", setOf(first)))
        assertNull(line("stray", setOf(first)), "in no rocket")
    }

    /** Two of your boards on one ID and no word on which it is: the line is the reason. */
    @Test
    fun aBaseStationThatCannotTellTwoBoardsApart_hasTheReasonForALine() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        store.moveBoard("boardA", alpha.id)
        val list = ChecklistId(alpha.id, "boardA")
        val known = registry(Triple("boardA", "TinkerRocket", 1), Triple("boardC", "TinkerRocket", 1))
        val remotes = listOf(heard(1, "TinkerRocket"))
        fun line(hasSteps: (ChecklistId) -> Boolean) =
            checklistLine(baseStation(), 1, remotes, store, known, lists = setOf(list), hasSteps = hasSteps)
        assertEquals(PreflightLine.CannotTell(PreflightChecklist.pausedTwoBoards(1)), line { it == list })
        assertNull(line { false })
    }
}
