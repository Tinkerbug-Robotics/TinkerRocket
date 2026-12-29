package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.emptyFlow
import kotlinx.coroutines.launch
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlinx.coroutines.withTimeoutOrNull
import org.junit.jupiter.api.io.TempDir
import java.io.File
import java.io.IOException
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNotEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertSame
import kotlin.test.assertTrue

/**
 * What is left on the dashboard after a link dropped by itself, and what the
 * app does to get it back (owner, 2026-12-28, [LinkLoss]): a rocket stays down
 * until the flier taps Reconnect, but for the restart a confirmed Power off
 * causes; the base station on the dashboard is looked for, for two minutes.
 *
 * The old rule for rockets is NoAutoReconnectTest's.  iOS twin:
 * LostLinkTests.swift.
 */
class LostLinkTest {

    @TempDir
    lateinit var folder: File

    // ── Setup ────────────────────────────────────────────────────────────

    /** A board that answers only once it is near. */
    private class Link(val fw: FakeFirmware, private val reach: suspend () -> Unit) : BleTransport by fw {
        override suspend fun connect() {
            reach()
            fw.connect()
        }
    }

    /** A fleet as the app makes it. */
    private inner class Bench(val test: TestScope) {
        val known = KnownDeviceStore(InMemoryKnownStorage())
        private val boards = mutableMapOf<String, FakeFirmware>()
        private val near = mutableSetOf<String>()
        private val waiting = mutableMapOf<String, CompletableDeferred<Unit>>()

        /** Every attempt: the board, whether it was the kind that waits, and when. */
        val asked = mutableListOf<Triple<String, Boolean, Long>>()
        val said = mutableListOf<Boolean>()
        var restartsForUpdate = false
        val fleet: FleetManager<DeviceSession>

        /** What the foreground service saw. */
        val active = mutableListOf<Boolean>()

        init {
            lateinit var made: FleetManager<DeviceSession>
            made = FleetManager(
                scope = test.backgroundScope,
                scanner = object : BleScanner {
                    override fun advertisements(): Flow<BleAdvertisement> = emptyFlow()
                },
                transportFactory = object : TransportFactory {
                    override fun create(deviceId: String, autoConnect: Boolean): BleTransport {
                        asked += Triple(deviceId, autoConnect, test.currentTime)
                        return Link(boards.getValue(deviceId)) {
                            if (deviceId in near) return@Link
                            val comes = waiting.getOrPut(deviceId) { CompletableDeferred() }
                            if (autoConnect) comes.await()
                            else withTimeoutOrNull(15_000) { comes.await() } ?: throw IOException("connect timeout")
                        }
                    }
                },
                sessionFactory = object : FleetSessionFactory<DeviceSession> {
                    override fun create(
                        deviceId: String, advertisedName: String, generation: Int, transport: BleTransport,
                        initialDeviceType: BleDeviceType, seedFocusRocket: Int?,
                    ) = DeviceSession(
                        scope = test.backgroundScope, transport = transport, connectedDeviceName = advertisedName,
                        initialDeviceType = initialDeviceType, clock = { test.currentTime }, knownDevices = known,
                        onAutoFocus = { rid -> made.noteAutoFocus(deviceId, rid) },
                        onUserFocus = { rid -> made.recordFocus(deviceId, rid) },
                        onIdentity = { msg, pusher -> made.onIdentityReadback(deviceId, msg, pusher) },
                        onRocketFix = made::noteRocketFrame, fixLookup = made::lastValidRocketFix,
                        hiddenRockets = { made.hiddenRocketKeys.value },
                    ).also { session -> seedFocusRocket?.let(session::seedFocusRocket); session.start() }

                    override fun close(session: DeviceSession) = session.close()
                    override fun drop(session: DeviceSession, nowMs: Long) = session.drop(nowMs)
                    override fun isPoweringOff(session: DeviceSession) = session.isPoweringOff
                    override fun comesBackFromPowerOff(session: DeviceSession) = session.comesBackFromPowerOff
                    override fun awaitPowerOff(session: DeviceSession) = session.awaitPowerOff()
                },
                knownDevices = known,
                nowMillis = { test.currentTime },
                rebootReconnectExpected = { restartsForUpdate },
                takeOver = FleetManager<DeviceSession>::baseStationTakingOver,
                onScreen = FleetManager<DeviceSession>::pageDeviceId,
                hasRow = FleetManager<DeviceSession>::hasLostRow,
                onVoiceLink = { said += it },
            )
            fleet = made
            test.backgroundScope.launch { fleet.linkActive.collect { active += it } }
        }

        private fun make(id: String, uid: String, identity: String, config: String? = null): FakeFirmware =
            FakeFirmware(test.backgroundScope).apply {
                configJson = config
                configPyroJson = null
                configIdentityJson = """{"type":"config_identity","uid":"$uid",$identity}"""
                pushEchoWithConfig = false
            }.also { boards[id] = it }

        private fun identified() = after(1100)

        fun after(ms: Long) {
            test.advanceTimeBy(ms)
            test.runCurrent()
        }

        private fun makeStation(id: String, network: Int) = make(
            id, "BASE$network", """"un":"Base","nid":$network,"dt":"B"""",
            """{"type":"config","lsf":8,"lbw":250,"lcr":5}""",
        )

        private fun makeBoard(id: Int) =
            make("BOARD$id", "BOARD$id", """"un":"Board $id","nid":5,"rid":$id,"dt":"R"""")

        private fun join(id: String, fw: FakeFirmware): FakeFirmware {
            near += id
            fleet.connect(id)
            identified()
            return fw
        }

        fun station(id: String = "BASE", network: Int = 5) = join(id, makeStation(id, network))

        /** On its own link; [power]: the flight computer's. */
        fun board(id: Int, on: Boolean = true): FakeFirmware = join("BOARD$id", makeBoard(id)).also { it.says(on) }

        /** The board is on the air again, and whatever waits for it gets it. */
        private fun back(id: String): FakeFirmware {
            near += id
            waiting.remove(id)?.complete(Unit)
            identified()
            return boards.getValue(id)
        }

        fun stationBack() = back("BASE")
        fun boardBack(id: Int) = back("BOARD$id")

        fun FakeFirmware.says(on: Boolean = true, state: String = "READY") {
            emitTelemetryJson("""{"st":"$state","fs":${if (on) 16 else 0},"h":1}""")
            test.runCurrent()
        }

        fun FakeFirmware.hears(id: Int, state: String = "READY") {
            emitTelemetryJson("""{"rid":$id,"run":"Board $id","st":"$state","fs":16,"h":1}""")
            test.runCurrent()
        }

        fun drop(id: String) {
            near -= id
            boards.getValue(id).fireDisconnect(reason = 8)
            test.runCurrent()
        }

        fun session(id: String): DeviceSession = fleet.devices.value.getValue(id).session
        fun powerOff(id: String) {
            session(id).beginPowerOff()
            test.runCurrent()
        }

        fun powerOffState() = session("BOARD1").powerOff.value.state(test.currentTime, transferring = false)

        fun lookFor(id: String) {
            fleet.lookFor(id)
            test.runCurrent()
        }

        fun subject(id: Int): RocketSubject = fleet.scopedRockets().single { it.key?.rocketId == id }

        fun row(id: Int): PinnedRow = NamedRow.of(
            fleet.scopedRockets(), through = fleet.shownStation(), known = known.devices.value,
            store = RocketProfileStore(folder, MemProfileStorage()), syncer = null, fixes = emptyMap(), phone = null,
            nowMs = test.currentTime, lost = fleet.lostLinks.value,
        ).first { it.rocket.key?.rocketId == id }.row

        val shown: Int? get() = fleet.shownRocket()?.key?.rocketId
        val looking: List<Boolean> get() = fleet.lostLinks.value.map { it.isLooking }
        val lost: List<String> get() = fleet.lostLinks.value.map { it.deviceId }
        val attempts: List<Boolean> get() = asked.map { it.second }
    }

    private fun bench(body: Bench.() -> Unit) = runTest { Bench(this).body() }

    // ── A rocket ─────────────────────────────────────────────────────────

    @Test
    fun aDroppedRocket_keepsItsPageAndStaysDown() = bench {
        val session = board(1).let { session("BOARD1") }
        asked.clear()
        drop("BOARD1")

        assertTrue(fleet.devices.value.isEmpty())
        assertEquals("Disconnected from Unknown", fleet.statusMessage.value)
        assertSame(session, fleet.shownRocket()?.lost?.session)
        assertNull(fleet.shownRocket()?.direct)
        assertEquals("READY", session.telemetry.value.state)
        assertEquals(TelemetryData.DataStatus.STALE, session.effectiveDataStatus.value)
        assertIs<RocketFreshness.Stale>(subject(1).shownFreshness(test.currentTime))
        after(600_000)
        assertTrue(asked.isEmpty(), "a rocket stays down")
        assertEquals(listOf(false), looking)
        assertFalse(fleet.linkActive.value)
        assertTrue(fleet.pageIsFromLostLink())
        assertNull(subject(1).commandLink(), "nothing can be sent to it")
        assertTrue(said.isEmpty(), "a rocket's link drops at every launch")
    }

    /** A direct attempt first, then the kind that waits for as long as it takes. */
    @Test
    fun reconnect_looksUntilItConnectsOrIsStopped() = bench {
        board(1)
        drop("BOARD1")
        asked.clear()
        lookFor("BOARD1")
        assertEquals(listOf(true), looking)
        assertTrue(fleet.linkActive.value)
        after(3_600_000)
        assertEquals(listOf(true), looking, "no limit on what the flier asked for")
        assertEquals(listOf(false, true), attempts)

        fleet.stopLooking("BOARD1")
        test.runCurrent()
        assertFalse(fleet.linkActive.value)
        boardBack(1)
        assertTrue(fleet.devices.value.isEmpty(), "it was on the air after Stop")

        lookFor("BOARD1")
        after(1100)
        assertTrue(fleet.lostLinks.value.isEmpty())
        assertEquals("BOARD1", fleet.shownRocket()?.direct?.deviceId)
        assertTrue(said.isEmpty())
    }

    /** As at every launch: the base station hears it, and has the page. */
    @Test
    fun aBaseStationThatHearsIt_takesOver() = bench {
        val bs = station()
        board(1)
        fleet.setActiveDevice("BOARD1")
        after(10)
        bs.hears(1)
        drop("BOARD1")
        assertTrue(fleet.lostLinks.value.isEmpty())
        assertEquals(1, shown)
        assertFalse(fleet.pageIsFromLostLink())
    }

    /** Not heard yet: its row says so until it is. */
    @Test
    fun aBaseStation_takesOverOnceItHearsIt() = bench {
        val bs = station()
        bs.hears(2)
        board(1)
        fleet.setActiveDevice("BOARD1")
        drop("BOARD1")
        assertEquals(2, shown, "the page falls to the board that is still connected")
        assertNotNull(subject(1).lost)

        after(10)
        bs.hears(1)
        assertNull(subject(1).lost)
        assertNull(subject(1).lostLink(fleet.lostLinks.value))

        // Its old values do not come back when the base station goes too.
        drop("BASE")
        assertEquals(listOf("BASE"), lost)
    }

    /** While the app looks for it, Stop is there whoever hears it. */
    @Test
    fun stop_isThereWhileABaseStationHearsIt() = bench {
        val bs = station()
        board(1)
        drop("BOARD1")
        lookFor("BOARD1")
        after(10)
        bs.hears(1)
        assertNull(subject(1).lost)
        assertEquals("BOARD1", subject(1).lostLink(fleet.lostLinks.value)?.deviceId)
        fleet.stopLooking("BOARD1")
        assertNull(subject(1).lostLink(fleet.lostLinks.value))
    }

    // ── Power off ────────────────────────────────────────────────────────

    @Test
    fun theRestartOfAPowerOff_isWaitedForHalfAMinute() = bench {
        board(1)
        powerOff("BOARD1")
        asked.clear()
        active.clear()
        drop("BOARD1")
        assertEquals(listOf(true), looking)
        assertEquals("Power Off Sent", row(1).verdict.headline)
        assertEquals(PinnedRow.Slot("Not Known", StatusLevel.CAUTION), row(1).pyro)

        after(20_000)
        boardBack(1).says(on = false)
        assertEquals("BOARD1", fleet.shownRocket()?.direct?.deviceId)
        assertEquals(DisplayPhase.OFF, row(1).phase)
        assertEquals(PinnedRow.Slot("SAFE"), row(1).pyro)
        assertEquals(PowerOffWatch.State.IDLE, powerOffState())
        assertEquals(listOf(false, true), attempts)
        assertTrue(active.isEmpty(), "the foreground service saw no gap: $active")
    }

    /** It comes back switched on: it did not do it. */
    @Test
    fun aBoardThatComesBackOn_isSaidToHaveStayedOn() = bench {
        board(1)
        powerOff("BOARD1")
        drop("BOARD1")
        after(4_000)
        val fw = boardBack(1)
        repeat(20) {
            after(1_000)
            fw.says()
        }
        assertEquals(PowerOffWatch.State.REFUSED, powerOffState())
    }

    @Test
    fun itIsNotWaitedForAfterThat_norTwice() = bench {
        board(1)
        powerOff("BOARD1")
        drop("BOARD1")
        after(30_000)
        assertEquals(listOf(false), looking)
        assertFalse(fleet.linkActive.value)
        assertEquals("Power Off Sent", row(1).verdict.headline, "still not known")
        assertTrue(fleet.pageIsFromLostLink())

        // By hand it is found, and what came of it is still to be seen.
        boardBack(1)
        lookFor("BOARD1")
        after(1100)
        assertTrue(fleet.lostLinks.value.isEmpty())
        asked.clear()
        drop("BOARD1")
        assertEquals(listOf(true), fleet.lostLinks.value.map { it.poweringOff })
        assertTrue(asked.isEmpty(), "once, not at every drop")
    }

    /** What the radio brought just before the restart says nothing of it. */
    @Test
    fun anOldRadioFrame_doesNotHideIt() = bench {
        val bs = station()
        board(1)
        fleet.setActiveDevice("BOARD1")
        bs.hears(1)
        powerOff("BOARD1")
        drop("BOARD1")
        assertEquals("Power Off Sent", row(1).verdict.headline)
        assertEquals(1, shown)

        after(10)
        bs.hears(1)
        assertNotEquals("Power Off Sent", row(1).verdict.headline, "it is on: heard since")
    }

    /** A restart nobody asked for is an ordinary drop. */
    @Test
    fun withoutPowerOff_itIsNotLookedFor() = bench {
        board(1)
        session("BOARD1").sendPowerState(railOn = false)   // as a firmware update does at its end
        test.runCurrent()
        asked.clear()
        drop("BOARD1")
        after(60_000)
        assertTrue(asked.isEmpty())
        assertEquals(listOf(false), fleet.lostLinks.value.map { it.poweringOff })
    }

    // ── The base station ─────────────────────────────────────────────────

    @Test
    fun theBaseStationOfThePage_isLookedForTwoMinutes() = bench {
        station().hears(1, "INFLIGHT")
        asked.clear()
        active.clear()
        drop("BASE")

        assertEquals(1, shown, "the flight stays on screen")
        assertEquals("BASE", fleet.shownStation()?.deviceId)
        assertNull(fleet.foregroundStation(), "nothing is sent through it")
        assertEquals(DisplayPhase.BOOST, row(1).phase)
        assertEquals(StatusLevel.CAUTION, row(1).age.level)
        assertNull(subject(1).commandLink("BASE"))
        assertEquals(listOf(true), looking)

        after(118_000)
        stationBack().hears(1, "INFLIGHT")
        assertEquals("BASE", fleet.foregroundStation()?.deviceId)
        assertTrue(fleet.lostLinks.value.isEmpty())
        assertEquals(1, session("BASE").focusRocketId.value, "it goes on with the same rocket")
        assertEquals(listOf(false, true), said)
        assertEquals(listOf(false, true), attempts)
        assertTrue(active.isEmpty(), "the foreground service saw no gap: $active")
    }

    @Test
    fun afterTheTwoMinutes_itStaysDown() = bench {
        station()
        drop("BASE")
        after(120_000)
        assertEquals(listOf(false), looking)
        assertFalse(fleet.linkActive.value)
        asked.clear()
        stationBack()
        after(60_000)
        assertTrue(fleet.devices.value.isEmpty())
        assertTrue(asked.isEmpty())
        assertEquals(listOf(false), said)
    }

    @Test
    fun theThirdDropInFiveMinutes_endsIt() = bench {
        station()
        repeat(2) {
            drop("BASE")
            assertEquals(listOf(true), looking)
            after(60_000)
            stationBack()
            assertTrue(fleet.lostLinks.value.isEmpty())
        }
        drop("BASE")
        assertEquals(listOf(false), looking)
        assertFalse(fleet.linkActive.value)
        assertEquals("BASE", fleet.shownStation()?.deviceId)
    }

    @Test
    fun aBaseStationThatIsNotOnThePage_isNotLookedFor() = bench {
        station()
        station("OTHER", network = 6)
        asked.clear()
        drop("OTHER")
        assertTrue(asked.isEmpty())
        assertTrue(said.isEmpty())
        assertEquals(listOf("OTHER"), lost, "its pair is still there to look at")
        fleet.showPair("OTHER")
        assertEquals("OTHER", fleet.shownStation()?.deviceId)
        fleet.showPair("BASE")
        assertEquals("BASE", fleet.shownStation()?.deviceId)
    }

    /** Back, it has the screen only where it still had it. */
    @Test
    fun itNeverTakesTheScreenFromAnotherBoard() = bench {
        station().hears(1)
        board(2)
        assertEquals(1, shown)
        drop("BASE")
        assertEquals(1, shown, "what it said last stays")
        assertTrue(fleet.pageIsFromLostLink())

        fleet.show(subject(2))
        assertEquals(2, shown)
        assertFalse(fleet.pageIsFromLostLink())
        stationBack()
        assertEquals("BOARD2", fleet.activeDeviceId.value)
        assertEquals(2, shown)
    }

    /** The rocket on its own link is on screen: the base station's drop leaves it. */
    @Test
    fun aLiveRocket_staysOnScreen() = bench {
        val bs = station()
        board(1)
        bs.hears(1)
        fleet.setActiveDevice("BOARD1")
        asked.clear()
        drop("BASE")
        assertEquals("BOARD1", fleet.shownRocket()?.direct?.deviceId)
        assertFalse(fleet.pageIsFromLostLink())
        assertEquals("BASE", fleet.shownStation()?.deviceId, "its line says that it is lost")
        assertEquals(listOf(true), looking)
        assertEquals(1, asked.size)
    }

    /** Another of its rockets, picked while it is gone, is the one it follows once it is back. */
    @Test
    fun aRocketPickedMeanwhile_isFollowedOnceItIsBack() = bench {
        station().run { hears(1); hears(2) }
        drop("BASE")
        fleet.show(subject(2))
        assertEquals(2, shown)
        stationBack().run { hears(1); hears(2) }
        assertEquals(2, session("BASE").focusRocketId.value)
        assertEquals(2, shown)
    }

    // ── Voice ────────────────────────────────────────────────────────────

    private class Spy : TelemetryAnnouncer {
        var resets = 0
        val handovers = mutableListOf<TelemetryData?>()
        override var streamRocketId: Int? = null
        override fun processTelemetry(telemetry: TelemetryData) {}
        override fun reset() { resets++ }
        override fun followStream(baseline: TelemetryData?) { handovers += baseline }
    }

    /** A disconnect of the user's ends the flight for the callouts; a drop does not. */
    @Test
    fun theCallouts_goOnWithTheFlight() = bench {
        val voice = Spy()
        val bs = station()
        session("BASE").telemetryAnnouncer = voice
        bs.hears(1, "INFLIGHT")
        drop("BASE")
        assertEquals(0, voice.resets)

        val back = stationBack()
        session("BASE").telemetryAnnouncer = voice
        back.hears(1, "INFLIGHT")
        assertTrue(voice.handovers.isEmpty(), "the same rocket")

        drop("BASE")
        fleet.show(subject(1))
        val again = stationBack()
        session("BASE").run { telemetryAnnouncer = voice; setFocusRocket(3) }
        after(10)
        again.hears(3)
        assertEquals(1, voice.handovers.size, "another rocket")

        fleet.disconnect("BASE")
        after(10)
        assertEquals(1, voice.resets)
    }

    @Test
    fun theBaseStation_isAnnounced() {
        val spoken = mutableListOf<String>()
        val announcer = FlightAnnouncer(
            speech = object : AnnouncerSpeech {
                override val isBusy = false
                override fun speak(text: String, interrupt: Boolean) { spoken += text }
                override fun stop() {}
            },
            clock = { 0 },
        )
        announcer.setEnabled(true)
        spoken.clear()
        announcer.baseStation(isConnected = false)
        announcer.baseStation(isConnected = true)
        announcer.setEnabled(false)
        announcer.baseStation(isConnected = false)
        assertEquals(listOf("Base station disconnected", "Base station connected"), spoken)
    }

    // ── What is not a drop ───────────────────────────────────────────────

    @Test
    fun aFirmwareUpdatesRestart_isNotOne() = bench {
        station()
        restartsForUpdate = true
        drop("BASE")
        assertTrue(fleet.lostLinks.value.isEmpty())
        assertTrue(fleet.isReconnecting.value)
        assertTrue(said.isEmpty())
    }

    @Test
    fun theUsersOwnDisconnect_leavesNothing() = bench {
        station()
        board(1)
        asked.clear()
        fleet.disconnect("BOARD1")
        after(10)
        fleet.disconnectAll()
        after(60_000)
        assertTrue(fleet.lostLinks.value.isEmpty())
        assertTrue(asked.isEmpty())
        assertTrue(said.isEmpty())
    }

    /** The ✕ with every link gone closes the page, and nothing looks on. */
    @Test
    fun closingThePage_endsTheLooking() = bench {
        station()
        drop("BASE")
        fleet.disconnectAll()
        test.runCurrent()
        assertTrue(fleet.lostLinks.value.isEmpty())
        assertNull(fleet.heldId.value)
        assertFalse(fleet.linkActive.value)
        stationBack()
        assertTrue(fleet.devices.value.isEmpty())
    }

    /** The drop came while the question of the ✕ stood. */
    @Test
    fun disconnectingABoardThatHasDropped_forgetsIt() = bench {
        board(1)
        drop("BOARD1")
        fleet.disconnect("BOARD1")
        assertTrue(fleet.lostLinks.value.isEmpty())
    }
}
