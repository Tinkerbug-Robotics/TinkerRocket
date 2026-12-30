package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.OwnerBroadcast
import com.tinkerbug.tinkerrocket.protocol.OwnerKey
import com.tinkerbug.tinkerrocket.protocol.hexToBytes
import com.tinkerbug.tinkerrocket.protocol.toHex
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.UnconfinedTestDispatcher
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * The owner code on a connection ([FleetOwner]), against a stand-in for the
 * board that keeps the rules of OwnerGate.h: nothing but a proof, or a new owner
 * while it can be taken back, until it knows the phone has the code.  iOS twin:
 * OwnerConnectionTests.swift.
 */
@OptIn(ExperimentalCoroutinesApi::class)
class OwnerConnectionTest {

    private val theirs = OwnerKey.of("AAAA0000")

    /** A board as the phone sees it, over any number of links. */
    private inner class Board(
        private val test: TestScope, val unitId: String, var owner: OwnerKey? = null, val type: String = "R",
    ) {
        val link = "link:$unitId"
        var network = 5
        var mark: String? = null
        var takeBackSeconds = 0
        var refuses = false

        /** Firmware from before owner codes. */
        var isOld = false

        /** It is out of range. */
        var fails = false

        /** The hello was sent before the phone listened. */
        var losesHello = false
        var isOpen = false
            private set
        var taken = mutableListOf<Int>()
            private set
        var ignored = mutableListOf<Int>()
            private set
        lateinit var fw: FakeFirmware
            private set
        private var nonces = 0

        fun newLink(): BleTransport {
            fw = FakeFirmware(test.backgroundScope).apply {
                answersCommands = false
                configIdentityJson = identity
            }
            isOpen = owner == null
            taken = mutableListOf()
            ignored = mutableListOf()
            val fw = fw
            return object : BleTransport by fw {
                override suspend fun connect() = if (fails) error("out of range") else fw.connect()

                override suspend fun enableNotifications(char: TrCharacteristic) {
                    fw.enableNotifications(char)
                    if (char == TrCharacteristic.FILE_OPS && !isOld && !losesHello) hello()
                }

                override suspend fun write(char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean) {
                    fw.write(char, bytes, withResponse)
                    if (char == TrCharacteristic.COMMAND) take(bytes[0].toInt() and 0xFF, bytes.drop(1).toByteArray())
                }
            }
        }

        private val identity
            get() = """{"type":"config_identity","uid":"$unitId","un":"$unitId","nid":$network,"rid":1,"dt":"$type"}"""

        fun identify() {
            if (isOpen || isOld) fw.emitTelemetryJson(identity)
            test.runCurrent()
        }

        fun hello() {
            nonces++
            val flags = (if (owner == null) 0 else 1) or (if (isOpen) 2 else 0) or
                (if (mark != null && mark != owner?.radioMark?.toHex()) 8 else 0)
            fw.emitFileOpsFrame(
                byteArrayOf(0xD7.toByte(), 1, flags.toByte(), (if (isOpen) 0 else takeBackSeconds).toByte()) + nonce,
            )
        }

        private val nonce get() = ByteArray(16) { nonces.toByte() }

        private fun take(command: Int, payload: ByteArray) {
            if (!isOld && !isOpen && command != 89 && !(command == 90 && takeBackSeconds > 0)) {
                ignored += command
                return
            }
            taken += command
            when {
                isOld -> return
                command == 89 && payload.isNotEmpty() && owner != null -> {
                    if (!payload.contentEquals(owner!!.proof(nonce))) return fw.fireDisconnect(8)
                    isOpen = true
                }
                command !in 89..92 -> return
                refuses -> Unit
                command == 90 -> { owner = OwnerKey(payload); mark = null; isOpen = true }
                command == 91 -> { owner = null; mark = null }
                command == 92 -> mark = payload.toHex()
            }
            hello()
        }

        /** What a scan sees of it. */
        val broadcast get() = OwnerBroadcast(owner != null, takeBackSeconds > 0, owner?.scanLabel ?: "0000")
    }

    private inner class Rig(val test: TestScope) {
        val known = KnownDeviceStore(InMemoryKnownStorage())
        val storage = InMemoryOwnerCodes()
        val owners = OwnerCodeStore(storage, { test.currentTime })
        val sightings = MutableSharedFlow<BleAdvertisement>(extraBufferCapacity = 16)
        private val scanner = object : BleScanner {
            override fun advertisements(): Flow<BleAdvertisement> = sightings
        }
        private val boards = mutableMapOf<String, Board>()
        val connects = mutableListOf<String>()
        lateinit var fleet: FleetManager<DeviceSession>
        val owner = FleetOwner(
            test.backgroundScope, owners, known, scanner, { fleet }, UnconfinedTestDispatcher(test.testScheduler),
        )

        init {
            fleet = FleetManager(
                scope = test.backgroundScope, scanner = scanner,
                transportFactory = object : TransportFactory {
                    override fun create(deviceId: String, autoConnect: Boolean): BleTransport {
                        connects += deviceId
                        return boards.getValue(deviceId).newLink()
                    }
                },
                sessionFactory = object : FleetSessionFactory<DeviceSession> {
                    override fun create(
                        deviceId: String, advertisedName: String, generation: Int, transport: BleTransport,
                        initialDeviceType: BleDeviceType, seedFocusRocket: Int?,
                    ) = DeviceSession(
                        scope = test.backgroundScope, transport = transport, connectedDeviceName = advertisedName,
                        initialDeviceType = initialDeviceType, clock = { test.currentTime }, knownDevices = known,
                        onIdentity = { msg, pusher -> fleet.onIdentityReadback(deviceId, msg, pusher) },
                        deviceId = deviceId, ownerEvents = owner,
                    ).also { it.start() }

                    override fun close(session: DeviceSession) = session.close()
                    override fun drop(session: DeviceSession, nowMs: Long) = session.drop(nowMs)
                    override fun proofFailed(session: DeviceSession) = owner.proofFailed(session)
                },
                knownDevices = known, nowMillis = { test.currentTime },
                onSighting = { owner.onSighting(it.deviceId, it.owner) },
            )
        }

        fun board(unitId: String, owner: OwnerKey? = null, type: String = "R") =
            Board(test, unitId, owner, type).also { boards[it.link] = it }

        fun connect(board: Board) {
            fleet.connect(board.link, "TR-${board.type}-${board.unitId}")
            test.runCurrent()
        }

        fun see(board: Board) = owner.onSighting(board.link, board.broadcast)

        fun drop(board: Board) {
            board.fw.fireDisconnect(8)
            test.runCurrent()
        }

        fun session(board: Board) = fleet.devices.value[board.link]?.session
        val request get() = owner.codeRequest.value

        /** On the page: nothing that nobody tapped for opens over it (user, 2026-12-30). */
        val needed get() = owner.codeNeeded.value
        val line get() = owner.line.value
        val notice get() = owner.notice.value
    }

    private fun rig(body: suspend Rig.() -> Unit) = runTest {
        advanceTimeBy(1_000)
        Rig(this).body()
    }

    // ── Getting in ───────────────────────────────────────────────────────

    @Test
    fun aBoardWithoutAnOwnerConnectsAsEver() = rig {
        owners.setMode(OwnerMode.OFF)
        for (old in listOf(false, true)) {
            val board = board("a1").apply { isOld = old }
            known.markProvisioned("a1")
            connect(board)
            board.identify()
            test.advanceTimeBy(5_000)
            assertTrue(board.taken.containsAll(listOf(9, 20)), "${board.taken}")
            assertTrue(board.taken.none { it in 89..92 }, "${board.taken}")
            assertNull(notice)
            assertNull(line)
            assertEquals(
                if (old) BoardOwner.State.OLD_FIRMWARE else BoardOwner.State.NO_OWNER, owners.boards.value["a1"]?.state,
            )
            drop(board)
        }
    }

    @Test
    fun theUsersOwnBoard_andWhatWasSentBeforeTheProof() = rig {
        val board = board("a1", owners.makeOwn()!!.key)
        known.markProvisioned("a1")
        see(board)
        connect(board)
        assertTrue(board.isOpen)
        assertEquals(listOf(9), board.ignored, "the time, before the board had said anything")
        assertEquals(listOf(89, 9), board.taken, "the proof, and the time after it")
        test.advanceTimeBy(1_100)
        assertEquals(listOf(89, 9, 20), board.taken)
        board.identify()
        assertNull(needed)
        assertEquals("Has the Code", owners.boardState("a1"))
    }

    /** The region is sent once per connection: one the board dropped goes again. */
    @Test
    fun theRegionOfThePhoneIsSentAgainAfterTheProof() = rig {
        val board = board("a1", owners.makeOwn()!!.key).apply { losesHello = true }
        see(board)
        connect(board)
        session(board)!!.reportPhoneRegion(1)
        test.runCurrent()
        assertEquals(listOf(9, 86), board.ignored)
        // It is asked for its hello again; the readback was due before that.
        test.advanceTimeBy(2_100)
        assertEquals(listOf(9, 86, 20), board.ignored)
        assertEquals(listOf(89, 89, 9), board.taken)
        session(board)!!.reportPhoneRegion(1)
        test.runCurrent()
        assertEquals(listOf(89, 89, 9, 86), board.taken)
    }

    @Test
    fun somebodyElsesBoardIsLeft_andTheAppAsksForItsCode() = rig {
        val board = board("a1", theirs)
        see(board)
        connect(board)
        assertEquals(emptyList(), board.taken)
        assertNull(request)
        val asked = OwnerCodeRequest(board.link, "TR-R-a1", false, theirs.scanLabel)
        assertEquals(asked, needed)
        owner.ask(asked)
        assertEquals(asked, request, "the line was tapped")
        assertNull(needed)
        assertTrue(fleet.devices.value.isEmpty())
        assertTrue(fleet.lostLinks.value.isEmpty(), "it is not looked for")
    }

    @Test
    fun aSharedCodeOpensIt_andNothingOfItsOwnerChanges() = rig {
        val board = board("a1", theirs)
        see(board)
        owners.setMode(OwnerMode.ON)
        owners.add("AAAA0000", OwnerCodeUse.TODAY, "Night Owl")
        known.markProvisioned("a1")
        connect(board)
        board.identify()
        assertTrue(board.isOpen)
        assertEquals(theirs, board.owner)
        assertTrue(90 !in board.taken)
    }

    /** Its owner made a new code, and this phone has not seen its broadcast since. */
    @Test
    fun aCodeThatIsNotTheBoardsAnyMore() = rig {
        val own = owners.makeOwn()
        connect(board("a1", theirs))
        assertEquals(true, needed?.changed)
        assertNull(needed?.label)
        assertTrue(fleet.lostLinks.value.isEmpty())
        assertEquals(own, owners.own)
    }

    /**
     * A base station's link can end on a proof in flight: it is looked for as
     * after any drop.  Twice is no accident.
     */
    @Test
    fun aWeakLinkIsNotAWrongCode() = rig {
        val base = board("b1", theirs, "B")
        owners.noteLink(base.link, owners.makeOwn()!!.label)
        connect(base)
        assertEquals(2, connects.size, "it was looked for once")
        assertEquals(true, needed?.changed)
        assertTrue(fleet.lostLinks.value.isEmpty())
        test.advanceTimeBy(60_000)
        assertEquals(2, connects.size)
    }

    /** The line that a board needs its code goes once the board lets the phone in, and another board's stays. */
    @Test
    fun aBoardThatIsOpen_needsNoCode() = rig {
        val board = board("a1", theirs)
        val other = board("a2", OwnerKey.of("BBBB0000"))
        for (one in listOf(board, other)) {
            see(one)
            connect(one)
        }
        assertEquals(other.link, needed?.deviceId)
        owners.add("AAAA0000", OwnerCodeUse.ALWAYS, null)
        connect(board)
        assertTrue(board.isOpen)
        assertEquals(other.link, needed?.deviceId)
        owners.add("BBBB0000", OwnerCodeUse.ALWAYS, null)
        connect(other)
        assertNull(needed)
    }

    @Test
    fun anEnteredCode() = rig {
        val board = board("a1", theirs)
        val request = OwnerCodeRequest(board.link, "Bench", false, theirs.scanLabel)
        assertEquals(OwnerCopy.WRONG_CODE, owner.enterCode("K7QF2MRX", OwnerCodeUse.ALWAYS, null, request))
        assertEquals(emptyList(), owners.codes.value)
        storage.isBroken = true
        assertEquals(OwnerCopy.NOT_SAVED, owner.enterCode("AAAA0000", OwnerCodeUse.ALWAYS, null, request))
        storage.isBroken = false
        owner.ask(request)
        assertNull(owner.enterCode("AAAA0000", OwnerCodeUse.ALWAYS, "Night Owl", request))
        assertNull(owner.codeRequest.value, "its page closes")
        test.runCurrent()
        assertTrue(board.isOpen)
    }

    /** The page is open while its owner gives the board another code. */
    @Test
    fun theCodeIsHeldAgainstWhatTheBoardSaysNow() = rig {
        val board = board("a1", theirs)
        val request = OwnerCodeRequest(board.link, "Bench", false, theirs.scanLabel)
        owner.watch(board.link)
        test.runCurrent()
        board.owner = OwnerKey.of("K7QF2MRX")
        sightings.emit(BleAdvertisement("another", "TR-R-Else", -40, OwnerBroadcast(false, false, "0000")))
        sightings.emit(BleAdvertisement(board.link, "TR-R-a1", -40, board.broadcast))
        test.runCurrent()
        assertEquals(board.broadcast, owner.watched.value)
        assertEquals(OwnerCopy.WRONG_CODE, owner.enterCode("AAAA0000", OwnerCodeUse.TODAY, null, request))
        assertNull(owner.enterCode("K7QF2MRX", OwnerCodeUse.TODAY, null, request))
        test.runCurrent()
        assertTrue(board.isOpen)
        assertNull(owner.watched.value)
        assertEquals(0, sightings.subscriptionCount.value)
    }

    // ── Giving it ────────────────────────────────────────────────────────

    @Test
    fun theFirstBoardGetsACodeWithoutAQuestion_shownOnce() = rig {
        val board = board("a1")
        connect(board)
        board.identify()
        assertNull(board.owner, "the setup dialog is still up")
        known.markProvisioned("a1")
        owner.boardWasSetUp(session(board)!!)
        test.runCurrent()
        val own = assertNotNull(owners.own)
        assertEquals(own.key, board.owner)
        assertEquals(OwnerLine.NewCode, line)
        assertNull(notice, "it opens for a tap on the line")
        assertEquals("Has the Code", owners.boardState("a1"))
        // The next one gets the same, and nothing is said.
        owner.showNewCode()
        assertEquals(OwnerNotice.NEW_CODE, notice)
        assertNull(line)
        val next = board("a2")
        connect(next)
        next.identify()
        known.markProvisioned("a2")
        owner.boardWasSetUp(session(next)!!)
        test.runCurrent()
        assertEquals(own.key, next.owner)
        assertNull(line)
        assertEquals(listOf(own), owners.codes.value)
    }

    @Test
    fun boardsFromBeforeAreAskedAboutOnce() = rig {
        known.markProvisioned("a1")
        known.markProvisioned("b1")
        val both = listOf(board("a1"), board("b1", type = "B"))
        for (one in both) {
            connect(one)
            one.identify()
            assertNull(one.owner)
        }
        assertEquals(OwnerLine.AskToProtect, line)
        assertNull(notice)
        owner.protectBoards()
        test.runCurrent()
        assertEquals(List(2) { owners.own!!.key }, both.map { it.owner }, "both are connected")
        assertEquals(OwnerNotice.NEW_CODE, notice)
        assertNull(line)
    }

    @Test
    fun notNow() = rig {
        known.markProvisioned("a1")
        val board = board("a1")
        connect(board)
        board.identify()
        owner.doNotProtectBoards()
        test.runCurrent()
        drop(board)
        connect(board)
        board.identify()
        assertNull(line)
        assertNull(board.owner)
        assertEquals(emptyList(), owners.codes.value)
    }

    @Test
    fun noBoardGetsACodeThatThePhoneCannotKeep() = rig {
        storage.isBroken = true
        val board = board("a1")
        connect(board)
        board.identify()
        known.markProvisioned("a1")
        owner.boardWasSetUp(session(board)!!)
        test.runCurrent()
        assertNull(board.owner)
        assertEquals(OwnerLine.NotSaved, line)
    }

    @Test
    fun aNewCodeReachesABoardWhenItConnects() = rig {
        val old = owners.makeOwn()!!
        known.markProvisioned("a1")
        known.markProvisioned("a2")
        val near = board("a1", old.key)
        val away = board("a2", old.key)
        for (board in listOf(near, away)) {
            see(board)
            connect(board)
            board.identify()
        }
        drop(away)
        test.advanceTimeBy(60_000)
        owner.makeNewCode()
        test.runCurrent()
        val new = owners.own!!
        assertNotEquals(old, new)
        assertEquals(listOf(new.key, old.key), listOf(near.owner, away.owner))
        assertEquals(
            listOf("Has the Code", "Gets the New Code When It Next Connects"), listOf("a1", "a2").map(owners::boardState),
        )
        connect(away)
        away.identify()
        assertEquals(new.key, away.owner)
        assertEquals("Has the Code", owners.boardState("a2"))
        // And it opens again without a scan.
        drop(away)
        connect(away)
        assertTrue(away.isOpen)
    }

    @Test
    fun removeOwner() = rig {
        val board = board("a1", owners.makeOwn()!!.key)
        known.markProvisioned("a1")
        see(board)
        connect(board)
        board.identify()
        owner.removeOwner()
        test.runCurrent()
        assertNull(board.owner)
        assertEquals("No Code", owners.boardState("a1"))
        drop(board)
        connect(board)
        board.identify()
        assertNull(board.owner, "and it does not come back")
    }

    /** The board refuses it then; and nothing in flight goes by the code. */
    /** They keep it, and the one that is connected is given no other. */
    @Test
    fun aForgottenCode_staysOnTheBoards() = rig {
        val own = owners.makeOwn()!!.key
        owners.add("AAAA0000", OwnerCodeUse.ALWAYS, "Dana")
        val board = board("a1", own)
        val old = board("a2")
        known.markProvisioned("a1")
        known.markProvisioned("a2")
        see(board)
        connect(board)
        board.identify()
        connect(old)
        old.identify()
        assertEquals(own, old.owner)
        owner.forgetCode()
        test.runCurrent()
        board.identify()
        old.identify()
        owner.protectBoards()
        test.runCurrent()
        assertNotEquals(own, owners.own?.key)
        assertEquals(listOf(own, own), listOf(board.owner, old.owner))
        assertTrue(board.isOpen)
        assertEquals(listOf("Dana"), owners.codes.value.filterNot { it.isOwn }.map { it.from })
        drop(board)
        see(board)
        connect(board)
        assertFalse(board.isOpen, "it is somebody else's from here on")
    }

    @Test
    fun nothingIsChangedInFlight() = rig {
        owners.makeOwn()
        known.markProvisioned("a1")
        val board = board("a1")
        connect(board)
        board.fw.emitTelemetryJson("""{"st":"INFLIGHT","fs":17}""")
        board.identify()
        assertNull(board.owner)
    }

    @Test
    fun aRefusedChangeIsNotSentAgainAndAgain() = rig {
        owners.makeOwn()
        known.markProvisioned("a1")
        val board = board("a1").apply { refuses = true }
        connect(board)
        repeat(3) { board.identify() }
        assertEquals(1, board.taken.count { it == 90 })
        assertEquals("Gets the Code When It Next Connects", owners.boardState("a1"))
    }

    // ── The radio mark ───────────────────────────────────────────────────

    @Test
    fun aRocketGoesByTheMarkOfItsBaseStation() = rig {
        val own = owners.makeOwn()!!
        known.markProvisioned("a1")
        known.markProvisioned("b1")
        val base = board("b1", type = "B").apply { isOld = true }
        val rocket = board("a1")
        connect(base)
        base.identify()
        connect(rocket)
        rocket.identify()
        assertEquals(own.key, rocket.owner)
        assertEquals(OwnerRules.NO_MARK, rocket.mark, "that base station sends none")
        // Again: nothing to do.
        rocket.taken.clear()
        rocket.identify()
        assertTrue(rocket.taken.none { it in 89..92 })
        // It got the firmware, and the code: the rocket goes by it from then on.
        fleet.disconnect(base.link)
        test.runCurrent()
        base.isOld = false
        connect(base)
        base.identify()
        assertEquals(own.key, base.owner)
        rocket.identify()
        assertEquals(own.key.radioMark.toHex(), rocket.mark)
        assertTrue(92 !in base.taken)
    }

    @Test
    fun aFriendsRocketOnTheUsersNetwork() = rig {
        val own = owners.makeOwn()!!
        owners.add("AAAA0000", OwnerCodeUse.TODAY)
        known.markProvisioned("a1")
        known.markProvisioned("b1")
        val base = board("b1", own.key, "B")
        val rocket = board("a1", theirs).apply { network = 9 }
        for (board in listOf(base, rocket)) {
            see(board)
            connect(board)
            board.identify()
        }
        assertNull(rocket.mark, "it is on its own network")
        rocket.network = 5
        rocket.identify()
        assertEquals(own.key.radioMark.toHex(), rocket.mark)
        assertEquals(theirs, rocket.owner)
        assertTrue(91 !in rocket.taken)
    }

    // ── A lost code ──────────────────────────────────────────────────────

    @Test
    fun makeItMine() = rig {
        val board = board("a1", theirs)
        val asked = OwnerCodeRequest(board.link, "Bench", false, theirs.scanLabel)
        see(board)
        owner.takeBack(asked)
        test.runCurrent()
        assertEquals(FleetOwner.TakeBack(board.link, FleetOwner.TakeBack.State.TOO_LATE), owner.takeBack.value)
        assertTrue(fleet.devices.value.isEmpty())
        assertEquals(emptyList(), owners.codes.value, "no code was made for nothing")

        board.takeBackSeconds = 100
        owner.takeBack(asked)
        test.runCurrent()
        assertEquals(owners.own!!.key, board.owner)
        assertTrue(board.isOpen)
        assertEquals(FleetOwner.TakeBack.State.DONE, owner.takeBack.value?.state)
        assertEquals(OwnerNotice.NEW_CODE, notice)
        assertNull(request)
        // Only for the one it was tapped for.
        val other = board("a2", theirs).apply { takeBackSeconds = 100 }
        see(other)
        connect(other)
        assertEquals(theirs, other.owner)
        assertEquals(other.link, needed?.deviceId)
    }

    /** It is tapped again: no later connection takes the board by itself. */
    @Test
    fun makeItMineEndsWithItsConnection() = rig {
        val board = board("a1", theirs)
        val asked = OwnerCodeRequest(board.link, "Bench", false, theirs.scanLabel)
        see(board)
        for (fails in listOf(true, false)) {
            board.fails = fails
            board.losesHello = true
            owner.takeBack(asked)
            test.runCurrent()
            if (!fails) drop(board)
            assertNull(owner.takeBack.value)
            assertTrue(fleet.lostLinks.value.isEmpty())
            assertEquals(1, sightings.subscriptionCount.value, "the page goes on watching the board")
        }
        board.takeBackSeconds = 100
        board.losesHello = false
        connect(board)
        assertEquals(theirs, board.owner)
        assertEquals(board.link, needed?.deviceId)
    }

    @Test
    fun aDamagedCodeIsSaidOnce() = rig {
        owners.setMode(OwnerMode.OFF)
        known.markProvisioned("a1")
        val board = board("a1")
        connect(board)
        board.fw.emitFileOpsFrame("d7010400${"00".repeat(16)}".hexToBytes())
        board.identify()
        assertEquals(OwnerLine.Damaged("a1", givenAgain = false), line)
        owner.closeLine()
        board.identify()
        assertNull(line)
    }
}
