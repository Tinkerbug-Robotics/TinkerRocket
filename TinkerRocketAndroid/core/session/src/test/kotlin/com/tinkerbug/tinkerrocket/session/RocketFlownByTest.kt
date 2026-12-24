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
    ): String? = checklistCannotTell(bs, focus, remotes, store, known, shared, virtual, has)

    // ── Which rocket a link speaks for ───────────────────────────────────

    @Test
    fun aBoard_speaksForTheRocketItIsIn() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        val set = assertNotNull(store.moveBoard("boardA", alpha.id))
        val flown = assertNotNull(flownRocket(board("boardA"), null, emptyList(), store, null))
        assertEquals(alpha.id, flown.rocketId)
        assertEquals("boardA", flown.unitId)
        assertEquals(set.id, flown.settings?.id)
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
        val set = assertNotNull(store.moveBoard("boardA", alpha.id))
        store.setActive(set.id)
        assertNull(flownRocket(board(""), null, emptyList(), store, null))
        assertNull(flownRocket(board("stray"), null, emptyList(), store, null))
        // A link whose kind is not known yet is not a rocket's either.
        assertNull(
            flownRocket(DeviceIdentity(unitId = "boardA"), null, emptyList(), store, null),
        )
        // Settings a board once flew with do not put it in a rocket: added to
        // one but never made its rocket, it speaks for none.
        val bravo = store.addRocket("Bravo")
        assertNotNull(store.addBoard("boardB", bravo.id))
        assertNull(flownRocket(board("boardB"), null, emptyList(), store, null))
        // Taken out of its rocket, a board stops speaking for it.
        store.removeBoard("boardA", alpha.id)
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
        store.setActive(assertNotNull(store.moveBoard("boardA", alpha.id)).id)
        assertNotNull(store.moveBoard("boardB", bravo.id))
        assertEquals(
            bravo.id,
            flownRocket(board("boardB"), null, emptyList(), store, null)?.rocketId,
        )
    }

    @Test
    fun aBaseStation_speaksForTheRocketItFollows_onceHeard() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        assertNotNull(store.moveBoard("boardA", alpha.id))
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
        // Rocket numbers are per network.
        assertNull(flownRocket(baseStation(nid = 8), 1, listOf(heard(1, "Alpha FC")), store, known))
        // No registry to look the rocket up in.
        assertNull(flownRocket(bs, 1, listOf(heard(1, "Alpha FC")), store, null))
    }

    /**
     * Two boards in My Devices on one rocket number: the name the base
     * station relays picks between them.  When it picks neither (neither has
     * the name, or both do, as two boards set up with Skip, or none has been
     * relayed yet) the base station names no rocket, and both checklists and
     * the dashboard's line say why: nothing else on screen would.
     */
    @Test
    fun aBaseStation_twoBoardsOnOneRocketNumber_areToldApartByTheRelayedName() {
        val store = store()
        val booster = store.addRocket("Booster")
        val sustainer = store.addRocket("Sustainer")
        val other = store.addRocket("Other")
        assertNotNull(store.moveBoard("boardB", booster.id))
        assertNotNull(store.moveBoard("boardS", sustainer.id))
        assertNotNull(store.moveBoard("boardO", other.id))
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

    /** A rocket number two rockets in range seem to share: the checklist says so. */
    @Test
    fun aBaseStation_followingASharedRocketNumber_saysWhyItIsNotRead() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        assertNotNull(store.moveBoard("boardA", alpha.id))
        val known = registry(Triple("boardA", "Alpha FC", 1))
        val bs = baseStation()
        val remotes = listOf(heard(1, "Alpha FC"))
        assertNull(checklistPause(alpha.id, bs, 1, remotes, store, known), "read as usual")
        val why = PreflightChecklist.pausedSharedNumber(1)
        assertEquals(why, checklistPause(alpha.id, bs, 1, remotes, store, known, focusShared = true))
        assertNull(
            checklistPause(alpha.id, bs, 1, remotes, store, known, focusShared = true, isVirtual = true),
        )
        // The link reads nothing, yet still names its rocket: the dashboard
        // keeps the line and the checklist opens.  One board on the number
        // is no "can't tell which".
        assertNull(flownRocket(bs, 1, remotes, store, known, focusShared = true))
        assertEquals(alpha.id, rocketNamed(bs, 1, remotes, store, known, focusShared = true)?.rocketId)
        assertNull(cannotTell(bs, 1, remotes, store, known))
        assertNull(cannotTell(bs, 1, remotes, store, known, shared = true))
    }

    /**
     * The usual way a person's own number gets flagged: two of their boards
     * on it, both switched on.  The relayed name then alternates about once
     * a second, so nothing here may go by it: the link names no rocket; both
     * checklists hold the paused sentence and the dashboard's slot its own,
     * whatever name is relayed.
     */
    @Test
    fun aSharedRocketNumber_twoOfYourBoardsAreOn_namesNeitherWhateverTheRelayedName() {
        val store = store()
        val booster = store.addRocket("Booster")
        val sustainer = store.addRocket("Sustainer")
        val other = store.addRocket("Other")
        assertNotNull(store.moveBoard("boardB", booster.id))
        assertNotNull(store.moveBoard("boardS", sustainer.id))
        assertNotNull(store.moveBoard("boardO", other.id))
        val known = registry(Triple("boardB", "Booster", 1), Triple("boardS", "Sustainer", 1))
        val bs = baseStation()
        val why = PreflightChecklist.pausedSharedNumber(1)
        for (name in listOf("Booster", "Sustainer", "")) {
            val remotes = listOf(heard(1, name))
            assertNull(flownRocket(bs, 1, remotes, store, known, focusShared = true), name)
            assertNull(rocketNamed(bs, 1, remotes, store, known, focusShared = true), name)
            assertEquals(
                why, checklistPause(booster.id, bs, 1, remotes, store, known, focusShared = true), name,
            )
            assertEquals(
                why, checklistPause(sustainer.id, bs, 1, remotes, store, known, focusShared = true), name,
            )
            assertNull(checklistPause(other.id, bs, 1, remotes, store, known, focusShared = true), name)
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

    /**
     * A session sets "telemetry received" a moment before it publishes its
     * first frame.  The frame it starts with is no rocket's, whatever the
     * flag says: read as heard it is a live pad frame with every flag clear.
     */
    @Test
    fun theFrameASessionStartsWith_isNeverHeard() {
        val live = TelemetryData.DataStatus.LIVE
        assertFalse(preflightFrame(TelemetryData(), true, false, null, live, 0).second)
        assertTrue(preflightFrame(TelemetryData(state = "READY"), true, false, null, live, 0).second)
    }

    /**
     * Two rockets set to one rocket number reach a base station as one: a
     * frame may be the other rocket's, or a blend of both.  It speaks for
     * neither.  A board's own link carries only that board, whatever the flag.
     */
    @Test
    fun aBaseStation_followingASharedRocketNumber_speaksForNone() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        assertNotNull(store.moveBoard("boardA", alpha.id))
        val known = registry(Triple("boardA", "Alpha FC", 1))
        val remotes = listOf(heard(1, "Alpha FC"))
        assertEquals(alpha.id, flownRocket(baseStation(), 1, remotes, store, known)?.rocketId)
        assertNull(flownRocket(baseStation(), 1, remotes, store, known, focusShared = true))
        assertEquals(
            alpha.id,
            flownRocket(board("boardA"), null, emptyList(), store, known, focusShared = true)?.rocketId,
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

    /** One relayed frame; [dup] is the base station saying two rockets answer to [rid]. */
    private fun FakeFirmware.relay(rid: Int, name: String, dup: Boolean = false) {
        val flag = if (dup) ",\"dup\":1" else ""
        emitTelemetryJson("{\"rid\":$rid,\"run\":\"$name\",\"st\":\"READY\"$flag}")
    }

    /**
     * The same through a live session: the base station's own "dup" on the
     * followed rocket's frame is what takes its voice away, and only the
     * followed number is asked.
     */
    @Test
    fun aBaseStationSession_toldItsRocketNumberIsShared_speaksForNone() = runTest {
        val store = store()
        val alpha = store.addRocket("Alpha")
        val bravo = store.addRocket("Bravo")
        assertNotNull(store.moveBoard("boardA", alpha.id))
        assertNotNull(store.moveBoard("boardB", bravo.id))
        val known = registry(Triple("boardA", "Alpha FC", 1), Triple("boardB", "Bravo FC", 2))
        val (bs, fw) = baseStationSession()
        fw.relay(1, "Alpha FC")
        fw.relay(2, "Bravo FC")
        runCurrent()
        assertEquals(1, bs.focusRocketId.value)
        assertFalse(focusIdShared(bs, 1))
        assertEquals(alpha.id, rocketFlownBy(bs, store, known)?.rocketId)

        fw.relay(1, "Alpha FC", dup = true)
        runCurrent()
        assertTrue(focusIdShared(bs, 1))
        assertNull(rocketFlownBy(bs, store, known))
        // Rocket 2 is not flagged, and following nothing shares nothing.
        assertFalse(focusIdShared(bs, 2))
        assertFalse(focusIdShared(bs, null))

        // Told to follow rocket 2, it speaks for Bravo.
        bs.setFocusRocket(2)
        runCurrent()
        assertEquals(bravo.id, rocketFlownBy(bs, store, known)?.rocketId)

        // Back on rocket 1 it is silent again, until a frame comes without the flag.
        bs.setFocusRocket(1)
        runCurrent()
        assertNull(rocketFlownBy(bs, store, known))
        fw.relay(1, "Alpha FC")
        runCurrent()
        assertEquals(alpha.id, rocketFlownBy(bs, store, known)?.rocketId)
    }

    /** A relayed rocket's board that is in no rocket speaks for none. */
    @Test
    fun aRelayedBoardInNoRocket_speaksForNone() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        // Has settings there, but was never made the rocket it flies in.
        assertNotNull(store.addBoard("boardA", alpha.id))
        val known = registry(Triple("boardA", "Alpha FC", 1))
        assertNull(flownRocket(baseStation(), 1, listOf(heard(1, "Alpha FC")), store, known))
    }

    /**
     * The Virtual Rocket's network and rocket numbers can match a real
     * board's, and its flights carry no "simulated" flag.
     */
    @Test
    fun theVirtualRocket_speaksForNone() {
        val store = store()
        val alpha = store.addRocket("Alpha")
        assertNotNull(store.moveBoard("boardA", alpha.id))
        val known = registry(Triple("boardA", "Booster", 1))
        val demo = baseStation(unit = "demo0001")
        val remotes = listOf(heard(1, "Booster"))
        assertEquals(alpha.id, flownRocket(demo, 1, remotes, store, known)?.rocketId)
        assertNull(flownRocket(demo, 1, remotes, store, known, isVirtual = true))
    }

    // ── What the steps may read ──────────────────────────────────────────

    /**
     * Right after the base station is told to follow another rocket its last
     * frame is still the old one's, and its own placeholder names no rocket.
     */
    @Test
    fun aBaseStationsFrame_isReadOnlyWhenItNamesTheFollowedRocket() {
        val live = TelemetryData.DataStatus.LIVE
        val rocket1 = TelemetryData(sourceRocketId = 1, state = "INFLIGHT")
        val (frame, heard) = preflightFrame(rocket1, true, true, 2, live, 100)
        assertFalse(heard, "rocket 1's flight is not rocket 2's liftoff")
        assertEquals(rocket1, frame)
        assertTrue(preflightFrame(rocket1, true, true, 1, live, 100).second)
        assertFalse(preflightFrame(TelemetryData(), true, true, 1, live, 100).second)
        assertFalse(preflightFrame(rocket1, true, true, null, live, 100).second)
        assertFalse(preflightFrame(rocket1, false, true, 1, live, 100).second)
    }

    /** A base station's "live" can outlast the rocket's signal: the session's overlay decides. */
    @Test
    fun aBaseStationsFrame_takesTheSessionsStatus() {
        val rocket1 = TelemetryData(sourceRocketId = 1)
        val (frame, heard) = preflightFrame(
            rocket1, true, true, 1, TelemetryData.DataStatus.STALE, 100,
        )
        assertTrue(heard)
        assertEquals(TelemetryData.DataStatus.STALE, frame.dataStatus)
        // The age of the link's last frame is the base station's, not the
        // rocket's: it decides nothing here.
        assertEquals(
            TelemetryData.DataStatus.LIVE,
            preflightFrame(rocket1, true, true, 1, TelemetryData.DataStatus.LIVE, null).first.dataStatus,
        )
    }

    /**
     * Connected is not the same as talking: a direct link that has gone quiet
     * (a file download holds telemetry back) still holds a last frame marked
     * live.
     */
    @Test
    fun aQuietDirectLinksLastFrame_isNotLive() {
        val live = TelemetryData.DataStatus.LIVE
        val last = TelemetryData(flightStatusBits = 0x40)
        assertEquals(live, preflightFrame(last, true, false, null, live, 3_000).first.dataStatus)
        assertEquals(
            TelemetryData.DataStatus.STALE,
            preflightFrame(last, true, false, null, live, 3_001).first.dataStatus,
        )
        assertEquals(
            TelemetryData.DataStatus.STALE,
            preflightFrame(last, true, false, null, live, null).first.dataStatus,
        )
        // A status the rocket itself sent is kept.
        val syncing = last.copy(dataStatus = TelemetryData.DataStatus.SYNCING)
        assertEquals(
            TelemetryData.DataStatus.SYNCING,
            preflightFrame(syncing, true, false, null, live, null).first.dataStatus,
        )
        assertTrue(preflightFrame(last, true, false, null, live, 100).second)
    }
}
