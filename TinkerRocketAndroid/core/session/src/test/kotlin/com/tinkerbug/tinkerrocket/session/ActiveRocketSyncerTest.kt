package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AntennaOffset
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.CalibrationSync.Advisory
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.async
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.drop
import kotlinx.coroutines.launch
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.UnconfinedTestDispatcher
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import org.junit.jupiter.api.Test
import org.junit.jupiter.api.io.TempDir
import java.io.File
import java.util.UUID
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * What the shared cases (RocketSettingsCasesTest) do not play: the other
 * commands of a connection, a servo test and pyro tests among them, what the
 * board says between the acknowledgement of a setting and the time it takes to
 * get to the flight computer, a simulated flight and a file given up in that
 * time, the write before one that failed, a pyro config that is lost on the
 * way, a link that drops while another board is attached, reports in another
 * order, the ascent channels' limits in a frame of their own, an antenna
 * offset that can't be sent, an error in a run, an app killed in the middle of
 * an edit, a phone with no storage left, a board whose family is not known
 * yet, the board's calibrations, the active rocket, the rocket the state is
 * about, two boards connected at once, and the words.
 */
@OptIn(ExperimentalCoroutinesApi::class)
class ActiveRocketSyncerTest {

    @TempDir
    lateinit var directory: File

    /** A board's link, on which nothing comes that a test does not play. */
    private class Link(private val test: TestScope, leftOpen: LeftOpenSettings) {
        val firmware = FakeFirmware(test.backgroundScope).apply { answersCommands = false }
        val session = DeviceSession(
            scope = test.backgroundScope, transport = firmware,
            connectedDeviceName = "TR-R-Atlas", clock = { test.currentTime }, leftOpenSettings = leftOpen,
        )
        val settings: SettingsLink get() = session.settingsLink.value

        /** The board's last telemetry frame. */
        private var telemetry = READY

        fun receive(vararg frames: String) {
            for (frame in frames) {
                if (""""type"""" !in frame) telemetry = frame
                firmware.emitTelemetryJson(frame)
            }
            test.runCurrent()
        }

        /** The board is heard for [ms] more: its last telemetry frame comes again [every] so often. */
        fun hear(ms: Long, every: Long = TICK) {
            check(ms % every == 0L)
            repeat((ms / every).toInt()) {
                test.advanceTimeBy(every)
                receive(telemetry)
            }
        }

        /** It is heard until its flight computer has had the time to take what was written last of [group]. */
        fun takes(group: ConfigGroup): Unit = hearUntil { settings.taken >= settings.sent.getValue(group).turn }

        /** The same for everything written. */
        fun takesAll(): Unit = hearUntil { settings.taken >= settings.writes }

        /** Not for ever: a count that stands still is what a test is to find. */
        private fun hearUntil(isTaken: () -> Boolean) {
            repeat(MOST_WRITES) { if (isTaken()) return else hear(TICK) }
            fail("the flight computer has not taken it: $settings")
        }

        /** How often [command] was sent. */
        fun sent(command: Int): Int = firmware.commandFrames.count { it[0].toInt() == command }
    }

    /** The app, and a board in a rocket on its link. */
    private inner class Rig(
        private val test: TestScope,
        folder: File = directory,
        logError: (String, Throwable) -> Unit = { _, _ -> },
    ) {
        val store = RocketProfileStore(
            folder,
            object : ActiveProfileStorage {
                override fun loadActiveId(): String? = null
                override fun saveActiveId(id: String?) = Unit
            },
        )
        val rocket = (store.rockets.value.firstOrNull() ?: store.addRocket("Atlas")).id
        val syncer = ActiveRocketSyncer(test.backgroundScope, logError)
        private val leftOpen = LeftOpenSettings()
        var link = newLink()

        val firmware: FakeFirmware get() = link.firmware
        val session: DeviceSession get() = link.session
        val state: SyncState get() = syncer.syncState.value
        val settings: RocketProfile get() = store.settingsOf(rocket)!!
        val owed: Set<ConfigGroup> get() = store.owedTo(BOARD)

        fun newLink() = Link(test, leftOpen)

        /** Its rocket's board, powered on; its flight computer answers with [pyro]. */
        fun connect(vararg pyro: String = arrayOf(NOTHING_STORED), main: String = MAIN) {
            store.moveBoard(BOARD, rocket)
            attach(link)
            receive(IDENTITY, READY, main, *pyro)
        }

        /** Connected, or the tools of a board that is are opened again. */
        fun attach(link: Link) {
            if (!link.session.isConnected.value) {
                link.session.start()
                test.runCurrent()
            }
            this.link = link
            syncer.attach(link.session, store)
            test.runCurrent()
        }

        /** The link drops; the next connection is another one. */
        fun disconnect() {
            session.close()
            syncer.detach()
            link = newLink()
        }

        fun receive(vararg frames: String): Unit = link.receive(*frames)

        /** 100 bytes of a file from its byte [offset] on, the [last] of it or not. */
        fun receivePiece(offset: Int, last: Boolean = false) {
            val flags = if (last) FakeFirmware.FLAG_EOF else 0
            firmware.emitFileTransferFrame(firmware.chunkFrame(offset.toLong(), ByteArray(100), flags))
            test.runCurrent()
        }
        fun hear(ms: Long, every: Long = TICK): Unit = link.hear(ms, every)
        fun takes(group: ConfigGroup): Unit = link.takes(group)
        fun takesAll(): Unit = link.takesAll()

        fun edit(mutate: (RocketProfile) -> RocketProfile) {
            store.edit(rocket, mutate = mutate)
            test.runCurrent()
        }

        fun sendAll() {
            syncer.sendAllSettings()
            test.runCurrent()
        }

        fun sent(command: Int): Int = link.sent(command)

        fun runCurrent(): Unit = test.runCurrent()

        /** A servo test's slider from one end to the other. */
        fun sweep() {
            for (step in -40..40) session.sendCommandFrame(Commands.servoTestAngles(List(4) { step / 2.0 }))
            test.runCurrent()
        }
    }

    // ── What is written, and when the flight computer has it ─────────────

    @Test
    fun aWriteTheBoardDoesNotTake_isNamed_andMadeAgainOnlyForANewValueOrSendAll(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(cameraType = 1, imuOrientSetting = 8) }
        rig.firmware.refusesWriteOf = { it[0].toInt() == CAMERA }
        rig.connect()
        rig.takesAll()
        assertEquals(
            SyncState.Failed(
                "The board did not take: Camera. They are sent again at the next connect, or with Send All " +
                    "Settings to Board.",
            ),
            rig.state,
        )
        assertEquals(setOf(ConfigGroup.CAMERA), rig.owed)

        rig.syncer.refresh()
        runCurrent()
        assertEquals(1, rig.sent(CAMERA))

        rig.edit { it.copy(cameraType = 2) }
        assertEquals(2, rig.sent(CAMERA))
        rig.takesAll()
        assertEquals(setOf(ConfigGroup.CAMERA), rig.owed)

        rig.firmware.refusesWriteOf = { false }
        rig.sendAll()
        assertEquals(3, rig.sent(CAMERA))
        rig.takesAll()
        assertEquals(emptySet(), rig.owed)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** One that fails takes its turn like the others, and confirms nothing. */
    @Test
    fun aWriteThatFails_saysNothingOfTheOthers() {
        val settings = RocketProfile.makeDefault("Atlas", 0L)
        val groups = listOf(ConfigGroup.CAMERA, ConfigGroup.IMU_ORIENT, ConfigGroup.PID)
        val written = groups.fold(SettingsLink()) { link, g -> link.withWrite(g, settings) }
        assertEquals(listOf(1, 2, 3), groups.map { written.sent.getValue(it).write })

        val answered = listOf(1 to false, 2 to true, 3 to false)
            .fold(written) { link, (number, failed) -> link.withAnswer(number, failed, nowMs = 0) }
        fun SettingsLink.confirmed() = sent.filterValues { it.confirmed }.keys
        assertEquals(listOf(false, true, false), groups.map { answered.sent.getValue(it).failed })
        assertEquals(3, answered.acknowledged)
        assertEquals(emptySet(), answered.confirmed(), "acknowledged is not taken")
        val taken = answered.withTaken().withTaken()
        assertEquals(setOf(ConfigGroup.CAMERA), taken.confirmed())
        assertEquals(setOf(ConfigGroup.CAMERA, ConfigGroup.PID), taken.withTaken().confirmed())
    }

    /** As the text says: at the next connect, too, and what the board then reports is not read over it. */
    @Test
    fun aWriteTheBoardDidNotTake_isMadeAgainAtTheNextConnect(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(cameraType = 1) }
        rig.firmware.refusesWriteOf = { it[0].toInt() == CAMERA }
        rig.connect()
        assertEquals(SyncState.Failed(ActiveRocketSyncer.writeFailedText(setOf(ConfigGroup.CAMERA))), rig.state)

        rig.disconnect()
        rig.connect(NOTHING_STORED.withCamera(2))
        assertEquals(1, rig.sent(CAMERA))
        rig.takesAll()
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(1, rig.settings.cameraType)
        assertEquals(emptySet(), rig.owed)
    }

    /**
     * The flight computer reports no gains of its own, and the out computer's
     * copy came at connect.  So the write before the one that failed says what
     * the board has, not that report.  And only the acknowledgement may have
     * been lost: the board is sent what the app shows again.
     */
    @Test
    fun afterAWriteThatFails_theOneBeforeItSaysWhatTheBoardHas_andItIsSentAgain(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        rig.edit { it.copy(pidKp = 0.55f) }
        rig.takesAll()
        rig.firmware.refusesWriteOf = { it[0].toInt() == PID }
        rig.edit { it.copy(pidKp = 0.77f) }
        assertEquals(SyncState.Failed(ActiveRocketSyncer.writeFailedText(setOf(ConfigGroup.PID))), rig.state)
        rig.firmware.refusesWriteOf = { false }

        val comet = rig.store.addRocket("Comet").id
        rig.store.moveBoard(BOARD, comet)
        runCurrent()
        assertEquals(0.55f, rig.store.settingsOf(comet)?.pidKp)
        assertEquals(setOf(ConfigGroup.PID), rig.owed)
        assertEquals(3, rig.sent(PID))
        rig.takesAll()
        assertEquals(emptySet(), rig.owed)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** The write before it was still on its way: known, but not confirmed. */
    @Test
    fun ofSeveralWritesAtOnce_theLastThatDidNotFailSaysWhatTheBoardHas(): Unit = runTest {
        for ((failed, kp) in mapOf(setOf(3) to 0.6f, setOf(2, 3) to 0.55f, setOf(1, 2, 3) to 0.12f, setOf(2) to 0.7f)) {
            val rig = Rig(this, directory.resolve("$failed"))
            rig.connect()
            rig.takesAll()
            rig.firmware.holdsAcknowledgementOf = { it[0].toInt() == PID }
            for (value in listOf(0.55f, 0.6f, 0.7f)) rig.edit { it.copy(pidKp = value) }
            for (write in 1..3) {
                if (write in failed) rig.firmware.failWrite(write) else rig.firmware.acknowledgeWrites(write)
                runCurrent()
            }
            rig.firmware.holdsAcknowledgementOf = { false }
            val comet = rig.store.addRocket("Comet").id
            rig.store.moveBoard(BOARD, comet)
            runCurrent()
            assertEquals(kp, rig.store.settingsOf(comet)?.pidKp, "failed: $failed")
            rig.takesAll()
            assertEquals(SyncState.Synced, rig.state, "failed: $failed")
            assertEquals(kp, rig.store.settingsOf(comet)?.pidKp, "failed: $failed")
            rig.disconnect()
        }
    }

    /** What the board took was edited since: the newer value is still to be sent, and stays the rocket's. */
    @Test
    fun aWriteOfAnOlderValue_deliversNothing(): Unit = runTest {
        val rig = Rig(this)
        rig.firmware.holdsAcknowledgementOf = { it[0].toInt() == CAMERA }
        rig.edit { it.copy(cameraType = 1) }
        rig.connect()
        assertEquals(SyncState.Sending(setOf(ConfigGroup.CAMERA)), rig.state)

        rig.receive(IN_FLIGHT)
        rig.edit { it.copy(cameraType = 2) }
        rig.firmware.acknowledgeWrites(1)
        runCurrent()
        assertEquals(SyncState.WaitingInFlight(setOf(ConfigGroup.CAMERA)), rig.state)
        assertEquals(2, rig.settings.cameraType)

        rig.receive(READY)
        assertEquals(2, rig.sent(CAMERA))
        rig.firmware.acknowledgeWrites(2)
        rig.takesAll()
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(2, rig.settings.cameraType)
    }

    /**
     * All commands that the out computer hands on wait in the same memory, and
     * the flight computer gets about one a second, whatever screen sent it.
     */
    @Test
    fun aSetting_waitsForEveryCommandWrittenBeforeIt_butNotForWhatStaysInTheOutComputer(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(cameraType = 1) }
        rig.connect()
        // The time stays; the calibrations are asked of the flight computer (#1629).
        val handedOn = rig.firmware.commandFrames.map { it[0].toInt() } - BleCommandId.KEPT_BY_OUT_COMPUTER
        val before = handedOn.takeWhile { it != CAMERA }
        assertEquals(
            setOf(BleCommandId.MAG_CAL_READ_OC, BleCommandId.SENSOR_CAL_READ_OC, BleCommandId.ACC_CAL_READ),
            before.toSet(),
        )
        rig.hear(before.size * TICK)
        assertEquals(SyncState.Sending(setOf(ConfigGroup.CAMERA)), rig.state)
        rig.hear(TICK)
        assertEquals(SyncState.Synced, rig.state)
        rig.takesAll()

        rig.session.requestConfig()
        rig.session.sendSetUnitName("Board A")
        rig.edit { it.copy(cameraType = 2) }
        rig.hear(TICK)
        assertEquals(SyncState.Synced, rig.state)

        rig.session.sendBareCommand(BleCommandId.SENSOR_CAL_RUN)
        rig.edit { it.copy(cameraType = 3) }
        rig.hear(TICK)
        assertEquals(SyncState.Sending(setOf(ConfigGroup.CAMERA)), rig.state)
        rig.hear(TICK)
        assertEquals(SyncState.Synced, rig.state)
    }

    /**
     * The servo test sends the fins' angles at every half degree of a slider.
     * Those that wait in the out computer replace one another, so of any number
     * the flight computer is taking one and one waits.
     */
    @Test
    fun theServoTestsAngles_holdUpWhatIsWrittenNext_forTwoCommandsAtMost(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        rig.sweep()
        rig.edit { it.copy(servoBias1 = 33) }
        rig.hear(2 * TICK)
        assertEquals(SyncState.Sending(setOf(ConfigGroup.SERVO)), rig.state)
        rig.hear(TICK)
        assertEquals(SyncState.Synced, rig.state)

        // Nor is what a connection leaves open more than that.
        rig.sweep()
        rig.disconnect()
        rig.connect(main = MAIN.replace(""""sb1":0""", """"sb1":33"""))
        rig.edit { it.copy(servoBias1 = 34) }
        val before = rig.link.settings.writes - 1
        rig.hear((2 + before) * TICK)
        assertEquals(SyncState.Sending(setOf(ConfigGroup.SERVO)), rig.state)
        rig.hear(TICK)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** Angles that are not counted say nothing of the setting written before them, whatever becomes of them. */
    @Test
    fun aServoTestThatFails_isNotTakenForTheSettingBeforeIt(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        rig.sweep()
        rig.edit { it.copy(servoBias1 = 33) }
        rig.firmware.refusesWriteOf = { it[0].toInt() == BleCommandId.SERVO_TEST }
        rig.sweep()
        assertEquals(SyncState.Sending(setOf(ConfigGroup.SERVO)), rig.state)
        rig.takes(ConfigGroup.SERVO)
        assertEquals(SyncState.Synced, rig.state)
    }

    /**
     * The out computer puts a pyro test in front of everything that waits.  So
     * the settings written before it are taken after it, pyro too, whose report
     * then counts only from later on.
     */
    @Test
    fun pyroTests_areTakenBeforeTheSettingsThatWaited(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        rig.edit { it.copy(cameraType = 1) }
        rig.takesAll()
        rig.edit { it.copy(cameraType = 2, pyro1Enabled = true) }
        for (channel in 1..4) rig.session.sendPyroContTest(channel)
        runCurrent()
        val (report, _) = reportOf(rig.settings)
        rig.hear(4 * TICK)
        rig.receive(report)
        assertEquals(SyncState.Sending(setOf(ConfigGroup.CAMERA, ConfigGroup.PYRO)), rig.state)
        rig.hear(TICK)
        assertEquals(setOf(ConfigGroup.PYRO), rig.owed)
        rig.session.sendPyroFire(1)
        runCurrent()
        rig.hear(TICK)
        rig.receive(report)
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        rig.hear(TICK)
        rig.receive(report)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** It takes a later turn then, but its write is answered in the order it was made. */
    @Test
    fun aSettingAPyroTestOvertook_goesByItsOwnAnswer(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        rig.firmware.holdsAcknowledgementOf = { true }
        rig.edit { it.copy(cameraType = 1) }
        rig.edit { it.copy(imuOrientSetting = 8) }
        rig.session.sendPyroContTest(1)
        runCurrent()
        rig.firmware.failWrite(1)
        rig.firmware.acknowledgeWrites(3)
        runCurrent()
        assertEquals(SyncState.Failed(ActiveRocketSyncer.writeFailedText(setOf(ConfigGroup.CAMERA))), rig.state)
        rig.hear(3 * TICK)
        assertEquals(setOf(ConfigGroup.CAMERA), rig.owed)
    }

    /**
     * One that waited too long for its turn on the phone is not written at all.
     * It has its number, so it is over: what waits behind it is still taken.
     */
    @Test
    fun aPyroTestThePhoneDropped_holdsUpNoSetting(): Unit = runTest {
        for (test in listOf<(DeviceSession) -> Unit>({ it.sendPyroContTest(1) }, { it.sendPyroFire(1) })) {
            val rig = Rig(this)
            rig.connect()
            rig.takesAll()
            rig.edit { it.copy(cameraType = 1 - it.cameraType) }
            rig.firmware.writeIfWaitMs = DeviceSession.PYRO_WRITE_MAX_WAIT_MS + 1
            test(rig.session)
            rig.hear(5 * TICK)
            assertEquals(0, rig.sent(BleCommandId.PYRO_CONT_TEST) + rig.sent(BleCommandId.PYRO_FIRE_TEST))
            assertEquals(SyncState.Synced, rig.state)
            assertEquals(rig.link.settings.writes, rig.link.settings.acknowledged)
            rig.disconnect()
        }
    }

    /** The same list as on iOS.  Every setting is handed on. */
    @Test
    fun theCommandsThatStayInTheOutComputer() {
        assertEquals(
            setOf(2, 3, 17, 18, 20, 23, 45, 46, 60, 68, 82) + (8..11) + (40..42) + (85..87) + (89..92),
            BleCommandId.KEPT_BY_OUT_COMPUTER,
        )
        val settings = RocketProfile.makeDefault("Atlas", 0L)
        val commands = ConfigGroup.entries.map { ConfigGroups.frame(it, settings)!![0].toInt() }
        assertEquals(emptySet(), commands intersect BleCommandId.KEPT_BY_OUT_COMPUTER)
    }

    /** The flight computer gets to a write when it is done with the one before. */
    @Test
    fun aWriteAcknowledgedJustBeforeTheOneBeforeItIsTaken_getsItsOwnTime(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        rig.edit { it.copy(cameraType = 1) }
        val camera = rig.link.settings.writes
        rig.hear(1_200, every = 1_200)
        rig.edit { it.copy(imuOrientSetting = 8) }
        rig.hear(100, every = 100)
        assertEquals(camera, rig.link.settings.taken)
        rig.hear(1_100, every = 100)
        assertEquals(camera, rig.link.settings.taken)
        rig.hear(200, every = 100)
        assertEquals(camera + 1, rig.link.settings.taken)
    }

    /**
     * It was done with that one long before the frame that says so.  What was
     * left of the time by then does not count for a write that was not there
     * yet.
     */
    @Test
    fun aWriteAcknowledgedJustBeforeAFrame_getsItsOwnTime(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        rig.edit { it.copy(cameraType = 1) }
        val camera = rig.link.settings.writes
        rig.hear(1_000, every = 1_000)
        assertEquals(camera - 1, rig.link.settings.taken)
        advanceTimeBy(900)
        rig.edit { it.copy(imuOrientSetting = 8) }
        rig.hear(100, every = 100)
        assertEquals(camera, rig.link.settings.taken)
        rig.hear(1_100, every = 1_100)
        assertEquals(camera, rig.link.settings.taken, "1.2 s since it was acknowledged")
        rig.hear(100, every = 100)
        assertEquals(camera + 1, rig.link.settings.taken)
    }

    /**
     * Everything is acknowledged at once.  Whatever then happens to the board,
     * its flight computer has not taken what it was not heard to take: it is
     * still owed, and at the next connect sent again and not read back.
     */
    @Test
    fun whatWasAcknowledged_isStillOwed_onceTheBoardIsNotHeardRunning(): Unit = runTest {
        for ((what, happens) in mapOf<String, (Rig) -> Unit>(
            "it falls silent" to { advanceTimeBy(60_000) },
            "it repeats old data" to { it.receive(READY.replace("}", ""","ds":1}""")); it.hear(60_000) },
            "it goes off" to { it.receive(OFF); it.hear(60_000) },
            "it flies" to { it.receive(IN_FLIGHT); it.hear(60_000) },
            "a file is downloaded" to { it.session.setDownloading(true); it.hear(60_000) },
        )) {
            val rig = Rig(this, directory.resolve(what))
            rig.edit { it.copy(cameraType = 1) }
            rig.connect()
            assertEquals(rig.link.settings.writes, rig.link.settings.acknowledged)
            happens(rig)
            assertEquals(0, rig.link.settings.taken, what)
            assertEquals(setOf(ConfigGroup.CAMERA), rig.owed, what)

            rig.disconnect()
            rig.connect(NOTHING_STORED.withCamera(2))
            assertEquals(1, rig.sent(CAMERA), what)
            assertEquals(1, rig.settings.cameraType, what)
            rig.disconnect()
        }
    }

    /**
     * In a simulated flight the flight computer goes on taking commands, and
     * ignores the settings it refuses in flight.  So what it had not taken at
     * the liftoff is written again when the flight is over.
     */
    @Test
    fun whatWaitsAtASimulatedLiftoff_isWrittenAgainAfterTheFlight(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        rig.edit { it.copy(cameraType = 1) }
        rig.edit { it.copy(imuOrientSetting = 8) }
        rig.edit { it.copy(pyro1Enabled = true) }
        rig.hear(TICK)
        rig.receive(IN_SIMULATED_FLIGHT)
        rig.hear(60_000)
        assertEquals(SyncState.WaitingInFlight(setOf(ConfigGroup.IMU_ORIENT, ConfigGroup.PYRO)), rig.state)
        assertEquals(listOf(1, 1, 1), listOf(CAMERA, BleCommandId.IMU_ORIENT, BleCommandId.PYRO_CONFIG).map(rig::sent))

        rig.receive(READY)
        assertEquals(listOf(1, 2, 2), listOf(CAMERA, BleCommandId.IMU_ORIENT, BleCommandId.PYRO_CONFIG).map(rig::sent))
        rig.takesAll()
        rig.receive(reportOf(rig.settings).first)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** In a real one it takes none, and the out computer still has them. */
    @Test
    fun whatWaitsAtALiftoff_isNotWrittenAgain(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        rig.edit { it.copy(imuOrientSetting = 8) }
        rig.receive(IN_FLIGHT)
        rig.hear(60_000)
        assertEquals(setOf(ConfigGroup.IMU_ORIENT), rig.owed)
        rig.receive(READY)
        rig.takesAll()
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(1, rig.sent(BleCommandId.IMU_ORIENT))
    }

    /** The app sees the last frame only; the time is counted at each. */
    @Test
    fun aFrameWithTheFlightComputerOff_betweenTwoOthers_breaksTheCount(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        advanceTimeBy(TICK)
        rig.receive(OFF, READY)
        assertEquals(0, rig.link.settings.taken)
        rig.hear(TICK)
        assertEquals(1, rig.link.settings.taken)
    }

    /** However long the board was not heard, it may have run for no longer than between two frames. */
    @Test
    fun aGapBetweenTwoFrames_countsForOneWriteAtMost(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        advanceTimeBy(60_000)
        rig.receive(READY)
        assertEquals(1, rig.link.settings.taken)
        // The time between frames that come more often adds up.
        rig.hear(2_000, every = 500)
        assertEquals(2, rig.link.settings.taken)
        rig.hear(500, every = 500)
        assertEquals(3, rig.link.settings.taken)
    }

    /**
     * The board may still take what the last connection sent it.  The syncer
     * was with another board when that one ended, and one that ends before the
     * board said which one it is changes nothing.
     */
    @Test
    fun whatAConnectionLeftOpen_isKnownAtTheNext(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(cameraType = 1) }
        rig.connect(NOTHING_STORED.withCamera(2))
        val first = rig.link
        rig.store.moveBoard(OTHER, rig.store.addRocket("Bravo").id)
        rig.attach(rig.newLink())
        rig.receive(IDENTITY.replace(BOARD, OTHER), READY, MAIN, NOTHING_STORED)
        first.session.close()
        rig.disconnect()

        // Put in a rocket that has no camera set.
        val comet = rig.store.addRocket("Comet").id
        rig.store.moveBoard(BOARD, comet)
        rig.attach(rig.link)
        rig.receive(READY)
        rig.disconnect()

        rig.attach(rig.link)
        rig.receive(IDENTITY, READY, MAIN, NOTHING_STORED.withCamera(2))
        assertEquals(1, rig.store.settingsOf(comet)?.cameraType, "what it was sent, not its older report")
        assertEquals(setOf(ConfigGroup.CAMERA), rig.owed)
        assertEquals(1, rig.sent(CAMERA))
        rig.takesAll()
        assertEquals(emptySet(), rig.owed)
        assertEquals(SyncState.Synced, rig.state)
    }

    /**
     * A link that drops again and again sends the same each time.  The out
     * computer's queue has 20 places and keeps one of each command, and one
     * more may be on its way: no more than those 21 are waited for.
     */
    @Test
    fun manyDroppedLinks_leaveNoMoreOpen_thanTheBoardCanHave(): Unit = runTest {
        for (drops in listOf(1, 2, 20)) {
            val rig = Rig(this, directory.resolve("$drops"))
            rig.edit { it.copy(pidKp = 0.2f, cameraType = 1, imuRateHz = 960) }
            repeat(drops) {
                rig.connect()
                rig.disconnect()
            }
            rig.connect()
            val writes = rig.link.settings.writes
            val open = minOf(drops * writes, 21)
            assertTrue(writes < 21 && 2 * writes > 21, "$writes: one connection leaves as many open, two leave more")
            assertEquals(-open, rig.link.settings.taken, "after $drops")

            val last = rig.link.settings.sent.values.maxOf { it.write }
            rig.hear((open + last - 1) * TICK)
            assertEquals(1, rig.owed.size, "after $drops")
            rig.hear(TICK)
            assertEquals(emptySet(), rig.owed, "after $drops")
            assertEquals(SyncState.Synced, rig.state, "after $drops")
            rig.disconnect()
        }
    }

    /** Send All makes everything be written again, but what the board took before still stands: its report is older. */
    @Test
    fun sendAllInFlight_andThenAnotherRocket_whichTakesWhatTheBoardHolds(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.edit { it.copy(pidKp = 0.55f) }
        rig.takesAll()
        rig.receive(IN_FLIGHT)
        rig.sendAll()
        assertTrue(ConfigGroup.PID in rig.owed)

        val comet = rig.store.addRocket("Comet").id
        rig.store.moveBoard(BOARD, comet)
        rig.receive(READY)
        assertEquals(0.55f, rig.store.settingsOf(comet)?.pidKp)
        assertEquals(emptySet(), rig.owed)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** Meanwhile the out computer hands nothing on. */
    @Test
    fun anEditDuringAFileDownload_goesOutWhenThatEnds(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        rig.firmware.answersCommands = true
        rig.firmware.deviceFiles += FakeFirmware.FakeFile("flight.bin", ByteArray(50))
        rig.firmware.downloadScript = FakeFirmware.DownloadScript(firstChunkDelayMs = 2_500)
        val download = backgroundScope.async { rig.session.downloadFile("flight.bin") }
        runCurrent()
        rig.edit { it.copy(cameraType = 1) }
        assertEquals(SyncState.WaitingForDownload(setOf(ConfigGroup.CAMERA)), rig.state)
        rig.hear(TICK)
        assertEquals(0, rig.sent(CAMERA))
        advanceTimeBy(TICK)
        runCurrent()
        assertTrue(download.isCompleted)
        assertEquals(1, rig.sent(CAMERA))
        rig.takesAll()
        assertEquals(SyncState.Synced, rig.state)
    }

    /**
     * A download that fails ends in the app only: no command stops the board,
     * which sends the file to its end and reads nothing meanwhile.  It
     * acknowledges all the same, keeps 16 commands and drops any more.
     */
    @Test
    fun afterADownloadThatFailed_nothingIsWritten_untilTheBoardHasSentTheWholeFile(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        val download = backgroundScope.async { rig.session.downloadFile("flight.bin") }
        runCurrent()
        rig.receivePiece(0)
        rig.receivePiece(200)
        assertEquals(DownloadResult.Incomplete, download.await())
        rig.edit { it.copy(pidKp = 0.55f) }
        val comet = rig.store.addRocket("Comet").id
        rig.store.edit(comet) { it.copy(cameraType = 1, pyro1Enabled = true) }
        rig.store.moveBoard(BOARD, comet)
        for (piece in 3..60) {
            advanceTimeBy(1_000)
            rig.receivePiece(piece * 100)
        }
        assertEquals(SyncState.WaitingForDownload(setOf(ConfigGroup.CAMERA, ConfigGroup.PYRO)), rig.state)
        assertEquals(0, rig.sent(PID) + rig.sent(CAMERA) + rig.sent(BleCommandId.PYRO_CONFIG))

        rig.receivePiece(6_100, last = true)
        assertEquals(listOf(0, 1, 1), listOf(PID, CAMERA, BleCommandId.PYRO_CONFIG).map(rig::sent))
        rig.takesAll()
        rig.receive(reportOf(rig.store.settingsOf(comet)!!).first)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** Time with the flight computer off says nothing of whether it answers. */
    @Test
    fun aFlightComputerThatNeverAnswers_isWaitedForWhileItCouldAnswer(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(cameraType = 1) }
        rig.connect(OUT_COMPUTERS_COPY, main = MAIN.replace(""""kp":0.12""", """"kp":0.3"""))
        rig.receive(OFF)
        rig.hear(60_000)
        rig.receive(READY)
        assertEquals(SyncState.Reading, rig.state)
        assertNull(rig.syncer.matchedRocketId.value)
        assertEquals(0, rig.sent(CAMERA))

        // An edit meanwhile does not put the end of the wait off.
        rig.hear(ActiveRocketSyncer.ANSWER_WAIT_MS - 500, every = 500)
        rig.edit { it.copy(cameraType = 2) }
        assertEquals(0, rig.sent(CAMERA))
        rig.hear(500, every = 500)
        assertEquals(1, rig.sent(CAMERA))
        assertEquals(rig.rocket, rig.syncer.matchedRocketId.value)
        rig.takesAll()
        assertEquals(SyncState.Synced, rig.state)
        // The out computer's word for it: shown, but not the rocket's own.
        assertEquals(0.3f, rig.settings.pidKp)
        assertEquals(setOf(ConfigGroup.CAMERA), rig.store.ownedBy(rig.rocket))
        assertNull(rig.syncer.exchange.value.readText("Atlas"))
    }

    // ── Pyro ─────────────────────────────────────────────────────────────

    /**
     * The out computer passes the flight computer's pyro report on only when it
     * changed, so after Send All to a board that held it already none comes by
     * itself.
     */
    @Test
    fun aPyroConfigTheFlightComputerHeldAlready_isAskedAboutUntilItAnswers(): Unit = runTest {
        val rig = Rig(this)
        val (report, _) = reportOf(rig.settings.copy(pyro1Enabled = true))
        rig.connect(report)
        assertEquals(SyncState.Synced, rig.state)
        rig.takesAll()
        val asked = rig.sent(BleCommandId.REQUEST_CONFIG)

        rig.sendAll()
        rig.takes(ConfigGroup.PYRO)
        assertEquals(asked + 1, rig.sent(BleCommandId.REQUEST_CONFIG), "at once")
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        rig.hear(ActiveRocketSyncer.ASK_AGAIN_MS - TICK)
        assertEquals(asked + 1, rig.sent(BleCommandId.REQUEST_CONFIG))
        rig.hear(TICK)
        assertEquals(asked + 2, rig.sent(BleCommandId.REQUEST_CONFIG))

        // Off, it could not answer.
        rig.receive(OFF)
        rig.hear(60_000)
        rig.receive(READY)
        assertEquals(asked + 2, rig.sent(BleCommandId.REQUEST_CONFIG))
        rig.hear(ActiveRocketSyncer.ASK_AGAIN_MS)
        assertEquals(asked + 3, rig.sent(BleCommandId.REQUEST_CONFIG))

        rig.receive(report)
        assertEquals(SyncState.Synced, rig.state)
        rig.hear(60_000)
        assertEquals(asked + 3, rig.sent(BleCommandId.REQUEST_CONFIG))
    }

    /**
     * The out computer acknowledges a command that it has no room for as well,
     * and drops it.  The flight computer goes on reporting the channels it had:
     * after half a minute of that the app sends it the config again.
     */
    @Test
    fun aPyroConfigThatNeverGotToTheFlightComputer_isWrittenAgain(): Unit = runTest {
        for (stored in listOf(true, false)) {
            val rig = Rig(this, directory.resolve("$stored"))
            rig.connect()
            rig.takesAll()
            rig.edit { it.copy(pyro1Enabled = true) }
            rig.takes(ConfigGroup.PYRO)
            val asked = rig.sent(BleCommandId.REQUEST_CONFIG)
            rig.receive(NOTHING_STORED.replace(""""fnv":false""", """"fnv":$stored"""))
            rig.hear(ActiveRocketSyncer.LATE_MS - TICK)
            assertEquals(1, rig.sent(BleCommandId.PYRO_CONFIG))
            assertEquals(asked + 5, rig.sent(BleCommandId.REQUEST_CONFIG))
            assertEquals(SyncState.ConfirmingPyro, rig.state)
            rig.hear(TICK)
            assertEquals(2, rig.sent(BleCommandId.PYRO_CONFIG))
            assertEquals(asked + 5, rig.sent(BleCommandId.REQUEST_CONFIG))

            rig.takes(ConfigGroup.PYRO)
            assertEquals(asked + 6, rig.sent(BleCommandId.REQUEST_CONFIG))
            rig.receive(reportOf(rig.settings).first)
            assertEquals(SyncState.Synced, rig.state)
            rig.hear(60_000)
            assertEquals(2, rig.sent(BleCommandId.PYRO_CONFIG))
            rig.disconnect()
        }
    }

    /** The flight computer may have it: it has not reported since, and the out computer's word says nothing of it. */
    @Test
    fun aPyroConfigOfWhichTheFlightComputerSaysNothing_isOnlyAskedAbout(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        rig.edit { it.copy(pyro1Enabled = true) }
        rig.takes(ConfigGroup.PYRO)
        val asked = rig.sent(BleCommandId.REQUEST_CONFIG)
        rig.hear(ActiveRocketSyncer.ASK_AGAIN_MS)
        rig.receive(OUT_COMPUTERS_COPY)
        rig.hear(ActiveRocketSyncer.ASK_AGAIN_MS)
        assertEquals(asked + 2, rig.sent(BleCommandId.REQUEST_CONFIG))
        assertEquals(1, rig.sent(BleCommandId.PYRO_CONFIG))
        assertEquals(SyncState.ConfirmingPyro, rig.state)
    }

    /** Its report can be older than a write still on its way.  What is told as sent is what it then confirmed. */
    @Test
    fun aPyroConfigTheFlightComputerReports_isWrittenAllTheSame_andToldAsSentOnceConfirmed(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(pyro1Enabled = true) }
        val (report, _) = reportOf(rig.settings)
        rig.connect(report)
        assertEquals(1, rig.sent(BleCommandId.PYRO_CONFIG))
        rig.takes(ConfigGroup.PYRO)
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        assertNull(rig.syncer.exchange.value.sentText)

        rig.receive(report)
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(emptySet(), rig.owed)
        assertEquals("Sent the rocket's settings to this board: Pyro.", rig.syncer.exchange.value.sentText)
    }

    /** The state says that they are not sent.  That the ones before were is told again once these can go. */
    @Test
    fun whatTheRocketWouldRefuseNow_isNotToldAsSent(): Unit = runTest {
        val rig = Rig(this)
        fun told() = rig.syncer.exchange.value.sentText
        rig.edit { it.copy(imuRateHz = 960, pyro1Enabled = true, pyro1TriggerValue = 2f) }
        rig.connect()
        rig.takesAll()
        rig.receive(reportOf(rig.settings).first)
        assertEquals("Sent the rocket's settings to this board: IMU rate, Pyro.", told())

        rig.edit { it.copy(pyro1TriggerValue = -1f) }
        assertEquals(SyncState.Failed(SettingsLimits.notSentText(ConfigGroup.PYRO, rig.settings)!!), rig.state)
        assertEquals("Sent the rocket's settings to this board: IMU rate.", told())
        rig.edit { it.copy(pyro1TriggerValue = 3f) }
        assertEquals("Sent the rocket's settings to this board: IMU rate, Pyro.", told())
    }

    /**
     * Picked by mistake and put right a moment later.  The flight computer's
     * report still says the first rocket's channels, while the other one's are
     * on their way to it.
     */
    @Test
    fun aBoardPutInAnotherRocketAndBackWithinSeconds_isSentTheFirstOnesPyroAgain(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(pyro1Enabled = true) }
        val (atlas, _) = reportOf(rig.settings)
        rig.connect(atlas)
        rig.takesAll()
        rig.receive(atlas)
        assertEquals(SyncState.Synced, rig.state)

        val comet = rig.store.addRocket("Comet").id
        rig.store.edit(comet) { it.copy(pyro2Enabled = true) }
        rig.store.moveBoard(BOARD, comet)
        rig.hear(500, every = 500)
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.receive(atlas)
        assertEquals(3, rig.sent(BleCommandId.PYRO_CONFIG))
        assertTrue(ConfigGroup.PYRO in rig.owed)

        rig.takesAll()
        assertEquals(setOf(ConfigGroup.PYRO), rig.owed)
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        rig.receive(atlas)
        assertEquals(SyncState.Synced, rig.state)
        assertTrue(rig.settings.pyro1Enabled && !rig.settings.pyro2Enabled)
        assertFalse(rig.store.settingsOf(comet)!!.pyro1Enabled)
    }

    @Test
    fun anAscentChannel_isConfirmedByTheLimitsReportToo(): Unit = runTest {
        val rig = Rig(this)
        val ascent = rig.settings.copy(
            pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_BURNOUT, pyro1TriggerValue = 1f,
        )
        // The flight computer flies the same limits with another delay.
        val (_, limits) = reportOf(ascent)
        rig.edit { ascent }
        rig.connect(reportOf(ascent.copy(pyro1TriggerValue = 2f)).first, limits!!)
        rig.takes(ConfigGroup.PYRO)
        assertEquals(SyncState.ConfirmingPyro, rig.state)

        rig.receive(reportOf(ascent).first)
        assertEquals(SyncState.ConfirmingPyro, rig.state, "those limits came before it took the write")
        rig.receive(limits)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** The first ascent channel of a connection: no limits were reported before it either. */
    @Test
    fun anAscentChannel_isNotConfirmedWithOtherLimitsThanTheRockets(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.edit {
            it.copy(
                pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_BURNOUT, pyro1TriggerValue = 1f,
                pyro1MinHeightM = 100f,
            )
        }
        rig.takes(ConfigGroup.PYRO)
        val (report, limits) = reportOf(rig.settings)
        val (_, others) = reportOf(rig.settings.copy(pyro1MinHeightM = 15f))
        rig.receive(report)
        assertEquals(SyncState.ConfirmingPyro, rig.state, "its limits are to follow")
        rig.receive(others!!)
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        rig.hear(60_000)
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        assertEquals(setOf(ConfigGroup.PYRO), rig.owed)
        assertEquals(100f, rig.settings.pyro1MinHeightM)

        rig.receive(report, limits!!)
        assertEquals(SyncState.Synced, rig.state)
    }

    /**
     * An ascent channel set on the board: its limits come in the frame after
     * the channels', and until then the screens must not take the rocket's for
     * them.  Off, the board can't report them, so that time does not count.
     */
    @Test
    fun theLimitsOfAnAscentChannelOnTheBoard_areWaitedForWhileTheyCouldCome(): Unit = runTest {
        val rig = Rig(this)
        val (report, limits) = reportOf(
            rig.settings.copy(
                pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_BURNOUT, pyro1TriggerValue = 1f,
                pyro1MinHeightM = 100f,
            ),
        )
        rig.connect(report)
        rig.hear(2 * TICK)
        rig.receive(OFF)
        rig.hear(60_000)
        rig.receive(READY)
        rig.hear(2 * TICK)
        assertEquals(rig.rocket, rig.syncer.matchedRocketId.value)
        assertNull(rig.syncer.matchedPyroRocketId.value)
        assertFalse(ConfigGroup.PYRO in rig.settings.ownedGroups)

        rig.receive(limits!!)
        assertEquals(rig.rocket, rig.syncer.matchedPyroRocketId.value)
        assertTrue(ConfigGroup.PYRO in rig.settings.ownedGroups)
        assertEquals(100f, rig.settings.pyro1MinHeightM)
    }

    /** Then the rocket's own are on their way to it, and what the board had is no longer of interest. */
    @Test
    fun theLimitsOfAnAscentChannelOnTheBoard_areNotWaitedFor_whileItIsOwedPyro(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(pyro2Enabled = true) }
        val (report, _) = reportOf(
            rig.settings.copy(pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_BURNOUT, pyro1TriggerValue = 1f),
        )
        rig.connect(report)
        assertEquals(setOf(ConfigGroup.PYRO), rig.owed)
        assertEquals(rig.rocket, rig.syncer.matchedPyroRocketId.value)
    }

    /**
     * The out computer tells its own copy of the limits as well, which need not
     * be what the flight computer flies.
     */
    @Test
    fun theOutComputersAscentLimits_areNotRead_andConfirmNothing(): Unit = runTest {
        val rig = Rig(this)
        fun outComputers(limits: String?) = limits!!.replace(""""src":"fc"""", """"src":"oc"""")
        val (report, limits) = reportOf(
            rig.settings.copy(
                pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_BURNOUT, pyro1TriggerValue = 1f,
                pyro1MinHeightM = 100f,
            ),
        )
        rig.connect(report, outComputers(limits))
        assertEquals(PyroTriggerRule.MODE_TIME_AFTER_BURNOUT, rig.settings.pyro1TriggerMode)
        assertEquals(PyroTriggerRule.DEFAULT_ASCENT_MIN_HEIGHT_M, rig.settings.pyro1MinHeightM)
        assertFalse(ConfigGroup.PYRO in rig.settings.ownedGroups)
        rig.receive(limits!!)
        assertEquals(100f, rig.settings.pyro1MinHeightM)
        assertTrue(ConfigGroup.PYRO in rig.settings.ownedGroups)
        assertEquals(SyncState.Synced, rig.state)

        rig.edit { it.copy(pyro1MinHeightM = 120f) }
        rig.takes(ConfigGroup.PYRO)
        val (newReport, newLimits) = reportOf(rig.settings)
        rig.receive(newReport, outComputers(newLimits))
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        rig.receive(newLimits!!)
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(120f, rig.settings.pyro1MinHeightM)
    }

    /** With the flight computer off the out computer tells its own copy.  On again, the old limits confirm nothing. */
    @Test
    fun aLimitChangedWithTheFlightComputerOff_isSentWhenItIsOnAgain(): Unit = runTest {
        val rig = Rig(this)
        fun outComputers(frame: String?) =
            frame!!.replace(""""src":"fc","fnv":true""", """"src":"oc"""").replace(""""src":"fc"""", """"src":"oc"""")
        rig.edit {
            it.copy(pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_BURNOUT, pyro1TriggerValue = 1f)
        }
        val (report, limits) = reportOf(rig.settings)
        rig.connect()
        rig.takes(ConfigGroup.PYRO)
        rig.receive(report, limits!!)
        assertEquals(SyncState.Synced, rig.state)

        rig.receive(OFF, outComputers(report), outComputers(limits))
        rig.edit { it.copy(pyro1MinHeightM = 120f) }
        assertEquals(SyncState.WaitingForPower(setOf(ConfigGroup.PYRO)), rig.state)
        rig.receive(READY, report, limits)
        assertEquals(2, rig.sent(BleCommandId.PYRO_CONFIG))
        rig.takes(ConfigGroup.PYRO)
        rig.receive(report, limits)
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        val (newReport, newLimits) = reportOf(rig.settings)
        rig.receive(newReport, newLimits!!)
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(120f, rig.settings.pyro1MinHeightM)
    }

    /**
     * Firmware from before that frame never sends it: after a while the
     * channels have to do.  Its report is the same for any limits, so only what
     * was written says which ones it has.
     */
    @Test
    fun anAscentChannel_onFirmwareWithoutTheLimitsReport_isConfirmedByTheOther(): Unit = runTest {
        val rig = Rig(this)
        rig.edit {
            it.copy(pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_LAUNCH, pyro1TriggerValue = 5f)
        }
        val (report, _) = reportOf(rig.settings)
        rig.connect(report)
        rig.takes(ConfigGroup.PYRO)
        rig.receive(report)
        rig.hear(ActiveRocketSyncer.ANSWER_WAIT_MS - 500, every = 500)
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        rig.hear(500, every = 500)
        assertEquals(SyncState.Synced, rig.state)

        // Once is enough for a connection.
        rig.edit { it.copy(pyro1MinHeightM = 120f) }
        assertEquals(2, rig.sent(BleCommandId.PYRO_CONFIG))
        rig.takes(ConfigGroup.PYRO)
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        rig.receive(report)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** Whatever digits a person typed, the flight computer's rounded report of them confirms them. */
    @Test
    fun everyKindOfPyroChannel_isConfirmedByWhatTheFlightComputerReportsOfIt(): Unit = runTest {
        val rig = Rig(this)
        rig.edit {
            it.copy(
                pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_APOGEE, pyro1TriggerValue = 1.234567f,
                pyro2Enabled = true, pyro2TriggerMode = PyroTriggerRule.MODE_ALTITUDE_ON_DESCENT,
                pyro2TriggerValue = 152.4f,
                pyro3Enabled = true, pyro3TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_LAUNCH, pyro3TriggerValue = 3.14159f,
                pyro3MinHeightM = 91.44f, pyro3MinClimbMps = 30.48f,
                pyro3UntilTiltOn = true, pyro3UntilTiltDeg = 9, pyro3UntilMaxDelayS = 15.405f,
                pyro4Enabled = true, pyro4TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_BURNOUT, pyro4TriggerValue = 0.777f,
                pyro4UntilTiltOn = true, pyro4UntilTiltDeg = 12, pyro4UntilMaxDelayS = 2.34567f,
            )
        }
        val typed = rig.settings
        rig.connect()
        rig.takes(ConfigGroup.PYRO)
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        val (report, limits) = reportOf(typed)
        rig.receive(report, limits!!)
        assertEquals(SyncState.Synced, rig.state)
        assertTrue(ConfigGroups.same(typed, rig.settings, ConfigGroup.PYRO))
    }

    /**
     * With a 0 in one of its limits a channel is refused.  The way out may be
     * to switch it off: the board takes that, and reports what it goes by for
     * the 0.  The 0 stays as typed, so the channel switched on is refused again.
     */
    @Test
    fun aChannelThatIsOff_withALimitOfZero_isConfirmed() {
        val zeros = mapOf<String, (RocketProfile) -> RocketProfile>(
            "tilt since launch" to { it.copy(pyro1MaxTiltEverDeg = 0) },
            "min height" to { it.copy(pyro1MinHeightM = 0f) },
            "min climb" to { it.copy(pyro1MinClimbMps = 0f) },
            "delay until" to { it.copy(pyro1UntilTiltOn = true, pyro1UntilTiltDeg = 0) },
        )
        val refused = SyncState.Failed(PyroTriggerRule.notSentText(1))
        for ((name, zero) in zeros) {
            runTest {
                val rig = Rig(this, directory.resolve(name))
                rig.edit {
                    it.copy(pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_TIME_AFTER_LAUNCH, pyro1TriggerValue = 5f)
                }
                fun report() = reportOf(rig.settings).let { (channels, limits) -> rig.receive(channels, limits!!) }
                rig.connect()
                rig.takesAll()
                report()
                assertEquals(SyncState.Synced, rig.state, name)

                rig.edit(zero)
                assertEquals(refused, rig.state, name)
                assertEquals(1, rig.sent(BleCommandId.PYRO_CONFIG), name)

                rig.edit { it.copy(pyro1Enabled = false) }
                val typed = rig.settings
                rig.takesAll()
                report()
                assertEquals(SyncState.Synced, rig.state, name)
                assertEquals(emptySet(), rig.owed, name)
                rig.hear(60_000)
                assertEquals(SyncState.Synced, rig.state, name)
                assertEquals(2, rig.sent(BleCommandId.PYRO_CONFIG), name)
                assertTrue(ConfigGroups.same(typed, rig.settings, ConfigGroup.PYRO), "$name: the 0 is still there")

                rig.edit { it.copy(pyro1Enabled = true) }
                assertEquals(refused, rig.state, name)
                assertEquals(2, rig.sent(BleCommandId.PYRO_CONFIG), name)
            }
        }
    }

    // ── The board's calibrations ─────────────────────────────────────────

    /** What the flight computer answers when it is asked; null: it has none. */
    private fun Rig.answers(mag: Int?, gyro: Int?) {
        firmware.emitFileOpsFrame(
            if (mag == null) firmware.magCalStatusFrame(subType = MagCalSubType.IDLE.raw)
            else firmware.magCalStatusFrame(subType = MagCalSubType.APPLIED.raw, offsetX = mag),
        )
        firmware.emitFileOpsFrame(
            if (gyro == null) firmware.sensorCalStatusFrame(valid = false)
            else firmware.sensorCalStatusFrame(gyroX = gyro, hgZ = 1.5f),
        )
        runCurrent()
    }

    private val Rig.calibrationsSent: List<Int>
        get() = listOf(sent(BleCommandId.MAG_CAL_APPLY_OC), sent(BleCommandId.SENSOR_CAL_APPLY_OC))

    /**
     * By the syncer.  The session asks for both as well (#1629), when it knows
     * its role and when the power comes on: [Rig.connect] has it do so twice.
     */
    private val Rig.calibrationsAsked: List<Int>
        get() = listOf(sent(BleCommandId.MAG_CAL_READ_OC) - 2, sent(BleCommandId.SENSOR_CAL_READ_OC) - 2)

    private val Rig.calAdvisories: List<Advisory>
        get() = listOf(syncer.magCalAdvisory.value, syncer.sensorCalAdvisory.value)

    private val oldMag = MagCalData(1, 2, 3, 48f, 0.5f, BOARD, calibratedAtMs = 0)
    private val oldGyro = SensorCalData(4, 2, 3, 0.5f, 1f, 2f, BOARD, calibratedAtMs = 0)

    /**
     * #2157 `T09-S3`: the phone's copies went to the board at every connect,
     * over what it had measured itself since, or another phone had.
     */
    @Test
    fun aBoardsOwnCalibrations_areKept_andNeverWrittenOver(): Unit = runTest {
        val rig = Rig(this)
        rig.store.saveMagCal(BOARD, oldMag)
        rig.store.saveSensorCal(BOARD, oldGyro)
        rig.connect()
        assertEquals(listOf(1, 1), rig.calibrationsAsked)
        assertEquals(listOf(0, 0), rig.calibrationsSent, "it is read first")
        assertEquals(BoardCalibrations(oldMag, oldGyro), rig.store.calibrationsOf(BOARD))

        val nowMs = rig.session.nowMs()
        rig.answers(mag = 7, gyro = 8)
        assertEquals(
            BoardCalibrations(
                MagCalData(7, 0, 0, 0f, 0f, BOARD, calibratedAtMs = nowMs),
                SensorCalData(8, 0, 0, 0f, 0f, 1.5f, BOARD, calibratedAtMs = nowMs),
            ),
            rig.store.calibrationsOf(BOARD),
        )
        assertEquals(listOf(Advisory.NONE, Advisory.NONE), rig.calAdvisories, "and nobody is asked")

        // They are the board's: another rocket changes nothing.
        val kept = rig.store.calibrationsOf(BOARD)
        rig.store.deleteRocket(rig.rocket)
        rig.store.moveBoard(BOARD, rig.store.addRocket("Bravo").id)
        runCurrent()
        assertEquals(kept, rig.store.calibrationsOf(BOARD))
        assertEquals(listOf(1, 1), rig.calibrationsAsked, "once per connection")

        // Send All goes by the same rule.
        rig.sendAll()
        assertEquals(listOf(2, 2), rig.calibrationsAsked)
        rig.answers(mag = 7, gyro = 8)
        assertEquals(kept, rig.store.calibrationsOf(BOARD), "the same ones keep their date")
        assertEquals(listOf(0, 0), rig.calibrationsSent)
    }

    @Test
    fun aBoardWithNone_isSentThePhonesCopies_once(): Unit = runTest {
        val rig = Rig(this)
        rig.store.saveMagCal(BOARD, oldMag)
        rig.store.saveSensorCal(BOARD, oldGyro)
        rig.connect()
        rig.answers(mag = null, gyro = null)
        assertEquals(listOf(1, 1), rig.calibrationsSent)
        assertEquals(listOf(Advisory.SENT, Advisory.SENT), rig.calAdvisories)
        val mag = rig.firmware.commandFrames.last { it[0].toInt() == BleCommandId.MAG_CAL_APPLY_OC }
        assertContentEquals(Commands.magCalApply(1, 2, 3, 48f, 0.5f), mag)
        val gyro = rig.firmware.commandFrames.last { it[0].toInt() == BleCommandId.SENSOR_CAL_APPLY_OC }
        assertContentEquals(Commands.sensorCalApply(4, 2, 3, 0.5f, 1f, 2f), gyro)

        // The answer to a read that was asked before they went out.
        rig.answers(mag = null, gyro = null)
        assertEquals(listOf(1, 1), rig.calibrationsSent)
        assertEquals(listOf(Advisory.SENT, Advisory.SENT), rig.calAdvisories)

        // The board says what it has now.
        rig.firmware.emitFileOpsFrame(
            rig.firmware.magCalStatusFrame(subType = MagCalSubType.APPLIED.raw, offsetX = 1),
        )
        rig.firmware.emitFileOpsFrame(
            rig.firmware.sensorCalStatusFrame(gyroX = 4, gyroY = 2, gyroZ = 3, hgX = 0.5f, hgY = 1f, hgZ = 2f),
        )
        runCurrent()
        assertEquals(oldGyro, rig.store.calibrationsOf(BOARD).sensor)
        assertEquals(Advisory.SENT, rig.syncer.sensorCalAdvisory.value)
        rig.sendAll()
        rig.answers(mag = 1, gyro = 4)
        assertEquals(listOf(1, 1), rig.calibrationsSent)
        assertEquals(listOf(Advisory.NONE, Advisory.NONE), rig.calAdvisories)
    }

    /** Off, its flight computer would never be asked. */
    @Test
    fun aBoardThatIsOff_isAskedOnceItRuns(): Unit = runTest {
        val rig = Rig(this)
        rig.store.saveMagCal(BOARD, oldMag)
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.attach(rig.link)
        rig.receive(IDENTITY, OFF, MAIN, NOTHING_STORED)
        assertEquals(rig.rocket, rig.syncer.matchedRocketId.value)
        val asked = rig.sent(BleCommandId.MAG_CAL_READ_OC)
        rig.receive(READY)
        assertTrue(rig.sent(BleCommandId.MAG_CAL_READ_OC) > asked)
        assertEquals(listOf(0, 0), rig.calibrationsSent)
        rig.answers(mag = null, gyro = null)
        assertEquals(listOf(1, 0), rig.calibrationsSent)
        assertEquals(listOf(Advisory.SENT, Advisory.MISSING), rig.calAdvisories)
    }

    /** The copy stays, for the day the board has none. */
    @Test
    fun aBoardThatDoesNotAnswer_isSentNothing(): Unit = runTest {
        val rig = Rig(this)
        rig.store.saveMagCal(BOARD, oldMag)
        rig.store.saveSensorCal(BOARD, oldGyro)
        rig.connect()
        rig.takesAll()
        rig.hear(60_000)
        assertEquals(listOf(0, 0), rig.calibrationsSent)
        assertEquals(listOf(1, 1), rig.calibrationsAsked)
        assertEquals(BoardCalibrations(oldMag, oldGyro), rig.store.calibrationsOf(BOARD))
        assertEquals(listOf(Advisory.NONE, Advisory.NONE), rig.calAdvisories)
    }

    /** A rocket update holds the settings back, or a file is on its way: it is asked again after that. */
    @Test
    fun whatTheBoardCannotBeSentNow_goesOutLater(): Unit = runTest {
        val rig = Rig(this)
        rig.store.saveMagCal(BOARD, oldMag)
        rig.connect()
        var held = true
        rig.syncer.settingsHold = { held }
        rig.syncer.refresh()
        rig.answers(mag = null, gyro = null)
        assertEquals(listOf(0, 0), rig.calibrationsSent)
        assertEquals(Advisory.NONE, rig.syncer.magCalAdvisory.value, "it says nothing it has not done")
        assertEquals(listOf(1, 1), rig.calibrationsAsked)
        held = false
        rig.syncer.refresh()
        runCurrent()
        assertEquals(listOf(2, 2), rig.calibrationsAsked)
        rig.answers(mag = null, gyro = null)
        assertEquals(listOf(1, 0), rig.calibrationsSent)
        assertEquals(Advisory.SENT, rig.syncer.magCalAdvisory.value)
    }

    /** The tools of another board were opened before this one had answered. */
    @Test
    fun aBoardLetGoOfBeforeItAnswered_isAskedAgain(): Unit = runTest {
        val rig = Rig(this)
        rig.store.saveMagCal(BOARD, oldMag)
        rig.connect()
        val first = rig.link
        rig.attach(rig.newLink())
        rig.attach(first)
        assertEquals(listOf(2, 2), rig.calibrationsAsked)
        rig.answers(mag = null, gyro = 8)
        assertEquals(listOf(1, 0), rig.calibrationsSent)

        // Answered, it is not.
        rig.attach(rig.newLink())
        rig.attach(first)
        assertEquals(listOf(2, 2), rig.calibrationsAsked)
        assertEquals(listOf(1, 0), rig.calibrationsSent)
    }

    /** Neither side may have any.  What the board says later, while one is made, is no answer to that question. */
    @Test
    fun aBoardWithNoCalibrations_isSaidToHaveNone_andNoneAreSaved(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.answers(mag = null, gyro = null)
        assertEquals(listOf(Advisory.MISSING, Advisory.MISSING), rig.calAdvisories)
        rig.syncer.saveMagCalFromBoard(nowMs = 5)
        runCurrent()
        assertEquals(BoardCalibrations(null, null), rig.store.calibrationsOf(BOARD))

        rig.answers(mag = 7, gyro = 8)
        assertEquals(listOf(Advisory.MISSING, Advisory.MISSING), rig.calAdvisories)
        assertEquals(BoardCalibrations(null, null), rig.store.calibrationsOf(BOARD))
        assertEquals(listOf(0, 0), rig.calibrationsSent)
    }

    /** The calibration screen saves the one it made, with its rocket: the syncer is not to come first. */
    @Test
    fun aMagCalBeingMade_isLeftToItsScreen(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        for (subType in listOf(MagCalSubType.SAMPLING, MagCalSubType.REVIEW, MagCalSubType.APPLIED)) {
            rig.firmware.emitFileOpsFrame(rig.firmware.magCalStatusFrame(subType = subType.raw, offsetX = 7))
            runCurrent()
        }
        assertNull(rig.store.calibrationsOf(BOARD).mag)
        rig.syncer.saveMagCalFromBoard(nowMs = 5, before = MagCalSubType.REVIEW)
        runCurrent()
        assertEquals(rig.rocket, rig.store.calibrationsOf(BOARD).mag?.rocketId)
    }

    /** No file can hold such a number.  The board has one all the same, so it is sent none. */
    @Test
    fun aCalibrationWithANumberThatIsNotFinite_isNotKept_andNotReplaced(): Unit = runTest {
        val rig = Rig(this)
        rig.store.saveSensorCal(BOARD, oldGyro)
        rig.connect()
        rig.firmware.emitFileOpsFrame(rig.firmware.sensorCalStatusFrame(gyroX = 7, hgZ = Float.NaN))
        runCurrent()
        assertEquals(oldGyro, rig.store.calibrationsOf(BOARD).sensor)
        assertEquals(0, rig.sent(BleCommandId.SENSOR_CAL_APPLY_OC))
        assertEquals(Advisory.NONE, rig.syncer.sensorCalAdvisory.value)
    }

    /** They are the board's, not a rocket's. */
    @Test
    fun aBoardTakenOutOfItsRocketMeanwhile_hasItsCalibrationsKept(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.store.unassignBoard(BOARD)
        rig.answers(mag = 7, gyro = 8)
        assertEquals(7, rig.store.calibrationsOf(BOARD).mag?.offsetX)
        assertEquals(8, rig.store.calibrationsOf(BOARD).sensor?.gyroX)
        assertEquals(BOARD, rig.store.calibrationsOf(BOARD).sensor?.calibratedOnUnitID)

        // At the next connects it has none: its storage was replaced.
        repeat(2) {
            rig.disconnect()
            rig.connect()
            rig.answers(mag = null, gyro = null)
            assertEquals(listOf(1, 1), rig.calibrationsSent)
        }
    }

    /**
     * The board says that its calibration is applied whenever it is asked, and
     * after it has started again.  Only one that the user has just accepted is
     * a new one, made in the rocket the board is in.  The saved one keeps its
     * date with its rocket: opening the calibration screen makes it no newer.
     */
    @Test
    fun onlyACalibrationMadeNow_isOfTheRocketTheBoardIsIn(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        fun saved(offsetX: Int, before: MagCalSubType?, nowMs: Long = 5): MagCalData? {
            rig.firmware.emitFileOpsFrame(
                rig.firmware.magCalStatusFrame(subType = MagCalSubType.APPLIED.raw, offsetX = offsetX),
            )
            runCurrent()
            rig.syncer.saveMagCalFromBoard(nowMs, before)
            runCurrent()
            return rig.store.calibrationsOf(BOARD).mag
        }
        val had = MagCalData(-1, 0, 0, 0f, 0f, BOARD, calibratedAtMs = 5, rocketId = null)
        assertEquals(had.copy(calibratedAtMs = 0), saved(-1, before = null), "as read when it connected")
        for ((offset, before) in listOf(2 to MagCalSubType.REVIEW, 3 to MagCalSubType.VERIFYING)) {
            assertEquals(had.copy(offsetX = offset, rocketId = rig.rocket), saved(offset, before))
        }

        val comet = rig.store.addRocket("Comet").id
        rig.store.moveBoard(BOARD, comet)
        for (before in MagCalSubType.entries + null) {
            assertEquals(
                had.copy(offsetX = 3, rocketId = rig.rocket), saved(3, before, nowMs = 99),
                "still the one made there and then, after $before",
            )
        }
        val without = MagCalSubType.entries - setOf(MagCalSubType.REVIEW, MagCalSubType.VERIFYING) + null
        for ((n, before) in without.withIndex()) {
            assertEquals(had.copy(offsetX = 10 + n), saved(10 + n, before), "another one, after $before")
        }
        assertEquals(comet, saved(4, MagCalSubType.VERIFYING)?.rocketId)
        assertEquals(comet, saved(4, MagCalSubType.APPLIED)?.rocketId, "and stays that rocket's")

        rig.store.unassignBoard(BOARD)
        assertEquals(had.copy(offsetX = 5), saved(5, MagCalSubType.VERIFYING), "made in no rocket")
    }

    /** #1629: the flight computer has the new alignment by then, and the old bias must not go back under it. */
    @Test
    fun theHighGsNewBias_isSaved_whenTheLinkDropsRightAfterIt(): Unit = runTest {
        val rig = Rig(this)
        rig.store.saveSensorCal(BOARD, SensorCalData(7, 0, 0, 0f, 0f, 0f, BOARD, calibratedAtMs = 0))
        rig.connect()
        rig.syncer.adoptHighGBias(BOARD, listOf(1f, 2f, 3f))
        rig.disconnect()
        runCurrent()
        assertEquals(
            SensorCalData(7, 0, 0, 1f, 2f, 3f, BOARD, calibratedAtMs = 0), rig.store.calibrationsOf(BOARD).sensor,
        )
    }

    // ── What can't be sent, and what goes wrong ──────────────────────────

    /** The settings screen takes no such offset, but a file can hold one. */
    @Test
    fun anAntennaOffsetThatCannotBeSent_staysOwed_andTheRestIsSent(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(cameraType = 1, antennaOffsetKnown = true, antennaXMm = AntennaOffset.LIMIT_MM + 1) }
        rig.connect()
        rig.takesAll()
        assertEquals(1, rig.sent(CAMERA))
        assertEquals(0, rig.sent(BleCommandId.ANTENNA_OFFSET))
        assertEquals(setOf(ConfigGroup.ANTENNA_OFFSET), rig.owed)
        assertEquals(
            SyncState.Failed(
                "GNSS antenna offset not sent: Board X, Y and Z must be within 2000 mm either way. " +
                    "Change it in the rocket's settings.",
            ),
            rig.state,
        )

        rig.edit { it.copy(antennaXMm = AntennaOffset.LIMIT_MM) }
        assertEquals(1, rig.sent(BleCommandId.ANTENNA_OFFSET))
        rig.takesAll()
        assertEquals(SyncState.Synced, rig.state)
    }

    /**
     * No frame has room for this trim.  The screens and the files let none in,
     * but an error in a run must not end the sync: what is right again is sent.
     */
    @Test
    fun anErrorInARun_isSaid_andTheNextChangeGoesOn(): Unit = runTest {
        val logged = mutableListOf<String>()
        val rig = Rig(this, logError = { text, _ -> logged += text })
        rig.connect()
        rig.edit { it.copy(servoBias1 = 40_000) }
        val text = "The settings sync failed: i16 out of range: 40000"
        assertEquals(SyncState.Failed(text), rig.state)
        rig.edit { it.copy(pyro1Enabled = true) }
        rig.hear(60_000)
        assertEquals(SyncState.Failed(text), rig.state)
        assertEquals(listOf(text), logged, "once, though it runs at every frame")
        assertEquals(setOf(ConfigGroup.SERVO, ConfigGroup.PYRO), rig.owed)

        rig.edit { it.copy(servoBias1 = 40) }
        rig.takesAll()
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        rig.receive(reportOf(rig.settings).first)
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(1, rig.sent(SERVO))
    }

    /**
     * The settings could not be saved, and then the app was killed.  The board
     * was sent the edit, the app knows nothing of it but that it owes the group:
     * the board gets the value the app shows, and is read for the rest.
     */
    @Test
    fun anEditThatWasNotSavedBeforeTheAppWasKilled_leavesTheBoardAndTheRocketAlike(): Unit = runTest {
        val killed = Rig(this)
        killed.edit { it.copy(pidKp = 0.2f) }
        killed.connect()
        val inTheWay = directory.resolve("rocket_settings/${killed.rocket.toString().uppercase()}.json.tmp")
        check(inTheWay.mkdir())
        killed.edit {
            it.copy(pidKp = 0.3f, rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 2f, angleDeg = 45f)))
        }
        assertTrue(killed.store.changesUnsaved.value)
        assertEquals(2, killed.sent(PID), "which holds nothing back")
        killed.disconnect()
        check(inTheWay.delete())

        val rig = Rig(this)
        assertEquals(killed.rocket, rig.rocket)
        assertEquals(setOf(ConfigGroup.PID), rig.owed)
        assertEquals(0.2f, rig.settings.pidKp)
        rig.connect(main = MAIN.replace(""""kp":0.12""", """"kp":0.3"""))
        rig.receive("""{"type":"config_roll","n":1,"wp":[[2.0,45.0]]}""")
        assertEquals(1, rig.sent(PID))
        assertEquals(0, rig.sent(BleCommandId.ROLL_PROFILE))
        rig.takesAll()
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(0.2f, rig.settings.pidKp)
        assertEquals(listOf(45f), rig.settings.rollWaypoints.map { it.angleDeg })
    }

    /** `boards.json` can't be written, as on a phone whose storage is full. */
    private fun fillStorage() = check(directory.resolve("boards.json.tmp").mkdir())

    private fun freeStorage() = check(directory.resolve("boards.json.tmp").delete())

    /**
     * After a restart the app knows nothing of a move that was not saved: the
     * board is in its old rocket, owed nothing.  With the new one's settings on
     * it they would be read into the old one, and its other boards sent them,
     * pyro channels, too.
     */
    @Test
    fun aMoveThatIsNotSaved_sendsTheBoardNothing_untilItIs(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(pidKp = 0.2f, pyro1Enabled = true) }
        val comet = rig.store.addRocket("Comet").id
        rig.store.edit(comet) { it.copy(pidKp = 0.55f, pyro2Enabled = true) }
        rig.connect()
        rig.takesAll()
        val (atlasReport) = reportOf(rig.settings)
        rig.receive(atlasReport)
        assertEquals(SyncState.Synced, rig.state)

        fillStorage()
        rig.store.moveBoard(BOARD, comet)
        rig.hear(10_000)
        assertEquals(SyncState.Failed(ActiveRocketSyncer.UNSAVED_TEXT), rig.state)
        assertEquals(1, rig.sent(PID))
        assertEquals(1, rig.sent(BleCommandId.PYRO_CONFIG))

        // The app is closed now, and opened again.
        val after = Rig(this)
        after.connect(atlasReport, main = MAIN.replace(""""kp":0.12""", """"kp":0.2"""))
        assertEquals(SyncState.Synced, after.state)
        assertEquals(rig.settings.copy(updatedAtMs = 0), after.settings.copy(updatedAtMs = 0))
        after.disconnect()

        freeStorage()
        rig.store.saveAgain()
        runCurrent()
        assertEquals(2, rig.sent(PID))
        assertEquals(2, rig.sent(BleCommandId.PYRO_CONFIG))
        rig.takesAll()
        rig.receive(reportOf(rig.store.settingsOf(comet)!!).first)
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(comet, Rig(this).store.rocketOfBoard(BOARD)?.id)
    }

    /**
     * A new rocket whose first settings can't be saved is gone when the app is
     * closed.  A board put in it is sent none of them, and is then where it was.
     */
    @Test
    fun aRocketThatIsNotSaved_sendsTheBoardNothing(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(pidKp = 0.2f) }
        rig.connect()
        rig.takesAll()
        assertEquals(SyncState.Synced, rig.state)

        val settings = directory.resolve("rocket_settings")
        val aside = directory.resolve("aside")
        check(settings.renameTo(aside) && settings.createNewFile())
        val comet = rig.store.addRocket("Comet").id
        rig.store.edit(comet) { it.copy(pidKp = 0.55f, pyro2Enabled = true) }
        rig.store.moveBoard(BOARD, comet)
        rig.hear(10_000)
        assertEquals(SyncState.Failed(ActiveRocketSyncer.UNSAVED_TEXT), rig.state)
        assertEquals(1, rig.sent(PID))
        assertEquals(0, rig.sent(BleCommandId.PYRO_CONFIG))
        check(settings.delete() && aside.renameTo(settings))

        // The app is closed now, and opened again.
        val after = Rig(this)
        assertEquals(listOf("Atlas"), after.store.rockets.value.map { it.name })
        assertEquals(after.rocket, after.store.rocketOfBoard(BOARD)?.id)
        after.connect(main = MAIN.replace(""""kp":0.12""", """"kp":0.2"""))
        assertEquals(SyncState.Synced, after.state)
        assertEquals(0.2f, after.settings.pidKp)
        assertEquals(0, after.sent(PID))
    }

    /** The board has what its rocket says, but not for long: the move is gone when the app is closed. */
    @Test
    fun aChangeThatIsNotSaved_isSaid_withNothingToSend(): Unit = runTest {
        val rig = Rig(this)
        val comet = rig.store.addRocket("Comet").id
        rig.connect()
        assertEquals(SyncState.Synced, rig.state)
        fillStorage()
        rig.store.moveBoard(BOARD, comet)
        runCurrent()
        assertEquals(SyncState.Failed(ActiveRocketSyncer.UNSAVED_TEXT), rig.state)
        rig.receive(OFF)
        assertEquals(SyncState.Failed(ActiveRocketSyncer.UNSAVED_TEXT), rig.state)

        // Tried again when a board connects.
        rig.disconnect()
        freeStorage()
        rig.attach(rig.link)
        rig.receive(IDENTITY, READY, MAIN, NOTHING_STORED)
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(comet, Rig(this).store.rocketOfBoard(BOARD)?.id)
    }

    // ── Which board it is, and what it is known to have ──────────────────

    /** Every group applies to a board nobody knows the family of.  Once it says it is a Beetle, only four do. */
    @Test
    fun aBoardOfUnknownFamily_isOwedEveryGroup_untilItSaysItIsABeetle(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(cameraType = 1, imuOrientSetting = 8) }
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.attach(rig.link)
        rig.receive(IDENTITY, OFF, MAIN, OUT_COMPUTERS_COPY)
        assertEquals(SyncState.WaitingForPower(setOf(ConfigGroup.CAMERA, ConfigGroup.IMU_ORIENT)), rig.state)
        assertTrue("Roll profile" in rig.syncer.unreportedGroups.value)

        rig.receive(BEETLE)
        assertEquals(SyncState.WaitingForPower(setOf(ConfigGroup.IMU_ORIENT)), rig.state)
        rig.receive(READY, NOTHING_STORED)
        rig.takesAll()
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(0, rig.sent(CAMERA))
        assertEquals(1, rig.sent(BleCommandId.IMU_ORIENT))
        assertEquals(setOf(ConfigGroup.CAMERA, ConfigGroup.IMU_ORIENT, ConfigGroup.IMU_RATE), rig.store.ownedBy(rig.rocket))
        assertEquals(setOf(ConfigGroup.CAMERA), rig.owed, "for as long as it is in this rocket")
        assertEquals(emptyList(), rig.syncer.unreportedGroups.value, "it has none of them")
    }

    /** What this rocket has set so far is nothing a Beetle has. */
    @Test
    fun aBeetleInARocketThatHasOnlySettingsForFins_isReadIntoIt(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(pidKp = 0.3f) }
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.attach(rig.link)
        rig.receive(BEETLE, READY, MAIN, NOTHING_STORED)
        assertEquals("Read this board's settings into Atlas", rig.syncer.exchange.value.readText("Atlas"))
        assertEquals(0.3f, rig.settings.pidKp)
        assertEquals(0, rig.sent(PID))
    }

    /** Its page in My Devices and the rocket's own are open all the while the board connects. */
    @Test
    fun aBoardTakenOutOfItsRocket_beforeItsHardwareIdArrives_isNotReadOrSent(): Unit = runTest {
        for ((folder, leave) in mapOf<String, (Rig) -> Unit>(
            "unassigned" to { it.store.unassignBoard(BOARD) },
            "deleted" to { it.store.deleteRocket(it.rocket) },
        )) {
            val rig = Rig(this, directory.resolve(folder))
            val bravo = rig.store.addRocket("Bravo").id
            rig.edit { it.copy(cameraType = 1) }
            rig.store.moveBoard(BOARD, rig.rocket)
            rig.attach(rig.link)
            rig.receive(READY, MAIN, NOTHING_STORED)
            assertEquals(SyncState.Reading, rig.state)
            leave(rig)
            rig.receive(IDENTITY)
            assertEquals(SyncState.NeedsRocket(), rig.state, folder)
            assertEquals(0, rig.sent(CAMERA))
            assertEquals(emptySet(), rig.store.ownedBy(bravo))
            rig.disconnect()
        }
    }

    /**
     * A flight computer with nothing stored lost its rocket's settings when
     * what it vouches for is back at the default.  The roll gains came as
     * "firmware default" here, so it vouches for none of roll control.
     */
    @Test
    fun aDefaultTheBoardDoesNotVouchFor_isNoSignOfAnErasedBoard(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(useAngleControl = true) }
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.store.delivered(BOARD, setOf(ConfigGroup.ROLL_CONTROL))
        rig.connect()
        assertEquals(rig.rocket, rig.store.rocketOfBoard(BOARD)?.id)
        assertTrue(rig.settings.useAngleControl)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** Read, its four channels off would be the rocket's, and be sent to the rocket's other boards. */
    @Test
    fun aBoardThatLostOnlyItsPyroConfig_isAskedAbout_andNotRead_andPutBackItIsSentIt(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(pyro1Enabled = true) }
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.store.delivered(BOARD, setOf(ConfigGroup.PYRO))
        rig.connect()
        assertEquals(SyncState.NeedsRocket(UnassignReason.ERASED), rig.state)
        assertEquals(rig.rocket, rig.store.lastRocketOf(BOARD)?.id)
        assertTrue(rig.settings.pyro1Enabled)
        assertEquals(setOf(ConfigGroup.PYRO), rig.store.ownedBy(rig.rocket))
        assertEquals(0, rig.sent(BleCommandId.PYRO_CONFIG))

        rig.store.moveBoard(BOARD, rig.rocket)
        runCurrent()
        assertEquals(1, rig.sent(BleCommandId.PYRO_CONFIG))
        rig.takes(ConfigGroup.PYRO)
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        val (report, _) = reportOf(rig.settings)
        rig.receive(report.replace(""""fnv":true""", """"fnv":false"""))
        assertEquals(SyncState.ConfirmingPyro, rig.state, "it has them, but not stored")
        rig.receive(report)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** Without the key nothing says that it lost them. */
    @Test
    fun aFlightComputerThatDoesNotSayWhetherItsPyroConfigIsStored_isNotTakenForAnErasedOne(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(pyro1Enabled = true) }
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.store.delivered(BOARD, setOf(ConfigGroup.PYRO))
        rig.connect(NOTHING_STORED.replace(""","fnv":false""", ""))
        assertEquals(rig.rocket, rig.store.rocketOfBoard(BOARD)?.id)
        assertTrue(rig.settings.pyro1Enabled)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** Nothing stored is said of pyro.  Other settings that are no defaults were set by somebody: they are read. */
    @Test
    fun aBoardWithNothingStored_whoseSettingsAreNotTheDefaults_isRead(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(pidKp = 0.5f) }
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.store.delivered(BOARD, setOf(ConfigGroup.PID))
        rig.connect(main = MAIN.replace(""""kp":0.12""", """"kp":0.3"""))
        assertEquals(rig.rocket, rig.store.rocketOfBoard(BOARD)?.id)
        assertEquals(0.3f, rig.settings.pidKp)
        assertEquals(SyncState.Synced, rig.state)
    }

    /** Its first answer says so, whatever it was sent since: the rest of its report may still be on its way. */
    @Test
    fun aBoardThatHadNothingStored_isAskedAbout_alsoOnceItTookThePyroConfig(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 90f))) }
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.store.delivered(BOARD, setOf(ConfigGroup.ROLL_PROFILE))
        rig.edit { it.copy(pyro1Enabled = true) }
        rig.connect()
        rig.takes(ConfigGroup.PYRO)
        rig.receive(reportOf(rig.settings).first)
        assertEquals(SyncState.Synced, rig.state)

        rig.receive("""{"type":"config_roll","n":0,"wp":[]}""")
        assertEquals(SyncState.NeedsRocket(UnassignReason.ERASED), rig.state)
        assertEquals(1, rig.settings.rollWaypoints.size)
    }

    /** With the flight computer off again the out computer tells its own copy, which may be another. */
    @Test
    fun theOutComputersPyroCopy_isNotRead_alsoAfterTheFlightComputerAnswered(): Unit = runTest {
        val rig = Rig(this)
        rig.connect(reportOf(rig.settings.copy(pyro1Enabled = true)).first)
        assertTrue(rig.settings.pyro1Enabled)
        rig.receive(OUT_COMPUTERS_COPY)
        assertTrue(rig.settings.pyro1Enabled)
    }

    /** The main report says nothing of the mounting, and comes again whenever the readback is asked for. */
    @Test
    fun theMounting_isStillKnownAfterAnotherMainReport(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.receive("""{"type":"imu_orient","code":0,"mode":0,"name":"+X","set":8}""", MAIN)
        val bravo = rig.store.addRocket("Bravo").id
        rig.store.moveBoard(BOARD, bravo)
        runCurrent()
        assertEquals(8, rig.store.settingsOf(bravo)?.imuOrientSetting)
    }

    // ── The link, from attach to detach ──────────────────────────────────

    /**
     * Until the board is matched to its rocket, its settings, its pyro channels
     * and its servo test show nothing of the rocket's, but this.
     */
    @Test
    fun whatIsSaid_untilTheBoardIsMatched(): Unit = runTest {
        val rig = Rig(this)
        fun says(state: SyncState) {
            assertEquals(state, rig.state)
            assertNull(rig.syncer.matchedRocketId.value)
            assertNull(rig.syncer.matchedPyroRocketId.value)
        }
        rig.attach(rig.link)
        says(SyncState.Reading)
        rig.receive(IDENTITY, READY, MAIN, NOTHING_STORED)
        says(SyncState.NeedsRocket())

        rig.disconnect()
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.attach(rig.link)
        rig.receive(IDENTITY)
        says(SyncState.Reading)
        rig.receive(OFF, MAIN, OUT_COMPUTERS_COPY)
        says(SyncState.WaitingForPower(emptySet()))
        rig.receive(READY)
        says(SyncState.Reading)
        rig.receive(NOTHING_STORED)
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(rig.rocket, rig.syncer.matchedRocketId.value)
        assertEquals(rig.rocket, rig.syncer.matchedPyroRocketId.value)
    }

    @Test
    fun theActiveRocket_isTheConnectedBoards_andNoneWhileThatIsInNone(): Unit = runTest {
        val rig = Rig(this)
        rig.store.setActive(rig.store.addRocket("Bravo").id)
        rig.connect()
        assertEquals(rig.rocket, rig.store.activeId.value)
        assertEquals(rig.rocket, rig.syncer.matchedRocketId.value)

        rig.store.unassignBoard(BOARD)
        runCurrent()
        assertNull(rig.store.activeId.value)
        assertNull(rig.syncer.matchedRocketId.value)
        assertNull(rig.syncer.matchedPyroRocketId.value)

        rig.session.close()
        rig.syncer.detach()
        assertEquals(rig.rocket, rig.store.activeId.value)
    }

    /**
     * A board that is moved is in its next rocket at once, and the sync gets to
     * it a moment later.  Which rocket the state is about changes with it, and
     * after it: whoever reads that first never takes the last one's state for
     * the next one's.
     */
    @Test
    fun theStateSaysWhichRocketItIsAbout(): Unit = runTest {
        val rig = Rig(this)
        assertNull(rig.syncer.shownRocketId.value)
        rig.connect()
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(rig.rocket, rig.syncer.shownRocketId.value)

        val bravo = rig.store.addRocket("Bravo").id
        rig.store.edit(bravo) { it.copy(cameraType = 1) }
        val said = mutableListOf<Pair<UUID?, SyncState>>()
        backgroundScope.launch(UnconfinedTestDispatcher(testScheduler)) {
            rig.syncer.shownRocketId.drop(1).collect { said += it to rig.state }
        }
        rig.store.moveBoard(BOARD, bravo)
        assertEquals(rig.rocket to SyncState.Synced, rig.syncer.shownRocketId.value to rig.state)
        runCurrent()
        rig.store.unassignBoard(BOARD)
        runCurrent()
        assertEquals(
            listOf(bravo to SyncState.Sending(setOf(ConfigGroup.CAMERA)), null to SyncState.NeedsRocket()),
            said,
        )

        rig.store.moveBoard(BOARD, bravo)
        runCurrent()
        assertEquals(bravo, rig.syncer.shownRocketId.value)
        rig.syncer.detach()
        assertNull(rig.syncer.shownRocketId.value)
    }

    /** So is an error: it is said of the rocket the board is in, whose settings could not be sent. */
    @Test
    fun anErrorInARun_isAboutTheRocketTheBoardIsIn(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        val bravo = rig.store.addRocket("Bravo").id
        rig.store.edit(bravo) { it.copy(servoBias1 = 40_000) }
        rig.store.moveBoard(BOARD, bravo)
        runCurrent()
        assertEquals(SyncState.Failed("The settings sync failed: i16 out of range: 40000"), rig.state)
        assertEquals(bravo, rig.syncer.shownRocketId.value)
    }

    /** It runs at every telemetry frame, and the screens draw whatever it publishes. */
    @Test
    fun whileNothingChanges_nothingIsPublished(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(pyro1Enabled = true, cameraType = 1) }
        rig.connect()
        rig.takesAll()
        rig.receive(reportOf(rig.settings).first)
        assertEquals(SyncState.Synced, rig.state)
        val published = mutableListOf<Any?>()
        val all: List<Flow<Any?>> = listOf(
            rig.syncer.canTakeSettings, rig.syncer.syncState, rig.syncer.shownRocketId, rig.syncer.matchedRocketId,
            rig.syncer.matchedPyroRocketId, rig.syncer.exchange,
            rig.syncer.unreportedGroups, rig.syncer.magCalAdvisory, rig.syncer.sensorCalAdvisory, rig.session.settingsLink,
            rig.store.boards, rig.store.profiles, rig.store.rockets, rig.store.activeId,
        )
        for (flow in all) backgroundScope.launch { flow.drop(1).collect { published += it } }
        runCurrent()
        rig.hear(60_000)
        assertEquals(emptyList(), published)
    }

    /** The app hands the link over again whenever anything about its devices changes (#375). */
    @Test
    fun handedTheSameLinkAgain_itGoesOnAsItWas(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(cameraType = 1) }
        rig.connect()
        rig.firmware.emitFileOpsFrame(rig.firmware.magCalStatusFrame(subType = MagCalSubType.IDLE.raw))
        rig.takesAll()

        rig.syncer.attach(rig.session, rig.store)
        assertEquals(SyncState.Synced, rig.state, "it does not start reading again")
        runCurrent()
        assertEquals(setOf(ConfigGroup.CAMERA), rig.syncer.exchange.value.sent)
        assertEquals(Advisory.MISSING, rig.syncer.magCalAdvisory.value, "it is asked only once")
    }

    /** The app lets go of a link a moment after it drops. */
    @Test
    fun anEditMadeAsTheLinkDrops_isOwed_andNotSaidToHaveFailed(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.session.close()
        rig.edit { it.copy(cameraType = 1) }
        rig.sendAll()
        assertEquals(0, rig.sent(CAMERA))
        assertEquals(setOf(ConfigGroup.CAMERA), rig.owed)
        assertEquals(SyncState.Synced, rig.state)
        assertFalse(rig.syncer.canTakeSettings.value)
        assertEquals(SettingsLink(), rig.session.settingsLink.value, "what it showed goes with it")
    }

    /** What the board holds would be overwritten unseen, with whatever the app shows. */
    @Test
    fun sendAll_beforeTheBoardHasReportedAnything_doesNothing(): Unit = runTest {
        val rig = Rig(this)
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.attach(rig.link)
        rig.receive(IDENTITY, READY)
        rig.sendAll()
        assertEquals(emptySet(), rig.store.ownedBy(rig.rocket) + rig.owed)
    }

    @Test
    fun letGoOf_aBoardLeavesNothingOnTheScreens_andIsSentNothingMore(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(cameraType = 1, pyro1Enabled = true) }
        rig.connect(main = MAIN.replace(""""kp":0.12""", """"kp":0.3"""))
        rig.firmware.emitFileOpsFrame(rig.firmware.magCalStatusFrame(subType = MagCalSubType.APPLIED.raw))
        rig.firmware.emitFileOpsFrame(rig.firmware.sensorCalStatusFrame(gyroX = 7))
        rig.takes(ConfigGroup.PYRO)
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        val asked = rig.sent(BleCommandId.REQUEST_CONFIG)
        val taken = rig.link.settings.taken

        val syncer = rig.syncer
        syncer.detach()
        assertNull(syncer.attachedTo.value)
        assertFalse(syncer.canTakeSettings.value)
        assertEquals(SyncState.Idle, rig.state)
        assertNull(syncer.matchedRocketId.value)
        assertNull(syncer.matchedPyroRocketId.value)
        assertEquals(SettingsExchange(), syncer.exchange.value)
        assertEquals(emptyList(), syncer.unreportedGroups.value)
        assertEquals(Advisory.NONE, syncer.magCalAdvisory.value)
        assertEquals(Advisory.NONE, syncer.sensorCalAdvisory.value)

        rig.edit { it.copy(cameraType = 2) }
        rig.hear(60_000)
        assertEquals(1, rig.sent(CAMERA))
        assertEquals(asked, rig.sent(BleCommandId.REQUEST_CONFIG))
        assertEquals(taken, rig.link.settings.taken)
    }

    /**
     * The tools of another board are opened and closed again.  Only the
     * attached board is read and sent; what the first one's link had shown
     * still counts, and what it does meanwhile is taken up on return.
     */
    @Test
    fun ofTwoBoardsConnected_onlyTheAttachedOneIsReadAndSent(): Unit = runTest {
        val rig = Rig(this)
        rig.firmware.holdsAcknowledgementOf = { it[0].toInt() == CAMERA }
        rig.edit { it.copy(cameraType = 1) }
        rig.connect()
        assertEquals(SyncState.Sending(setOf(ConfigGroup.CAMERA)), rig.state)
        val first = rig.link
        rig.answers(mag = null, gyro = null)
        val asked = first.sent(BleCommandId.MAG_CAL_READ_OC)

        val bravo = rig.store.addRocket("Bravo").id
        rig.store.moveBoard(OTHER, bravo)
        rig.attach(rig.newLink())
        rig.receive(IDENTITY.replace(BOARD, OTHER), READY, MAIN.replace(""""kp":0.12""", """"kp":0.3"""), NOTHING_STORED)
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(bravo, rig.store.activeId.value)
        assertEquals(0.3f, rig.store.settingsOf(bravo)?.pidKp)

        first.firmware.acknowledgeWrites(1)
        rig.edit { it.copy(imuOrientSetting = 8) }
        first.receive("""{"type":"config_roll","n":1,"wp":[[1.0,90.0]]}""")
        first.hear(60_000)
        assertEquals(setOf(ConfigGroup.CAMERA, ConfigGroup.IMU_ORIENT), rig.owed)
        assertEquals(0, first.sent(BleCommandId.IMU_ORIENT) + rig.sent(BleCommandId.IMU_ORIENT) + rig.sent(CAMERA))
        assertEquals(emptyList(), rig.settings.rollWaypoints)
        assertEquals(SyncState.Synced, rig.state)

        rig.attach(first)
        assertEquals(rig.rocket, rig.store.activeId.value)
        rig.takesAll()
        assertEquals(SyncState.Synced, rig.state)
        assertEquals(emptySet(), rig.owed)
        assertEquals(1, rig.sent(CAMERA), "it had been written")
        assertEquals(1, rig.sent(BleCommandId.IMU_ORIENT))
        assertEquals(1, rig.settings.rollWaypoints.size)
        assertEquals(setOf(ConfigGroup.CAMERA, ConfigGroup.IMU_ORIENT), rig.syncer.exchange.value.sent)
        assertEquals(asked, rig.sent(BleCommandId.MAG_CAL_READ_OC), "its calibrations were asked for already")
    }

    @Test
    fun ofSeveralLinks_theActiveFlightComputerIsSynced_elseTheOneAttached_elseTheFirst() {
        val connected = listOf("a", "b")
        assertEquals("b", ActiveRocketSyncer.choose(connected, active = "b", attached = "a"))
        assertEquals("b", ActiveRocketSyncer.choose(connected, active = "base station", attached = "b"))
        assertEquals("a", ActiveRocketSyncer.choose(connected, active = "base station", attached = "gone"))
        assertEquals("a", ActiveRocketSyncer.choose(connected, active = null, attached = null))
        assertNull(ActiveRocketSyncer.choose(emptyList(), active = "base station", attached = "gone"))
    }

    // ── What is said ─────────────────────────────────────────────────────

    /** What the screens say happens now, and not at the next connect.  In a rocket or in none, that is the same. */
    @Test
    fun theBoardTakesSettings_whilePoweredOn_andNotInFlight_norDuringAFileOrAnUnfinishedUpdate(): Unit = runTest {
        val rig = Rig(this)
        var held = false
        rig.syncer.settingsHold = { held }
        fun check(expected: Boolean, what: String) = assertEquals(expected, rig.syncer.canTakeSettings.value, what)

        check(false, "nothing is attached")
        rig.attach(rig.link)
        rig.receive(IDENTITY, MAIN, NOTHING_STORED)
        check(false, "no telemetry yet")
        for ((frame, takes) in listOf(READY to true, OFF to false, IN_FLIGHT to false, READY to true)) {
            rig.receive(frame)
            check(takes, frame)
        }
        rig.store.moveBoard(BOARD, rig.rocket)
        runCurrent()
        check(true, "in a rocket")

        rig.session.setDownloading(true)
        runCurrent()
        check(false, "a file is downloaded")
        rig.session.setDownloading(false)
        runCurrent()
        check(true, "it was")
        held = true
        rig.syncer.refresh()
        runCurrent()
        check(false, "a firmware update is not finished")
        held = false
        rig.syncer.refresh()
        runCurrent()
        check(true, "it is")

        rig.receive(IDENTITY.replace(""""dt":"R"""", """"dt":"B""""))
        check(false, "a base station")
    }

    /** It could take them.  But it is sent none until what it is owed is saved. */
    @Test
    fun theBoardTakesNoSettings_whileWhatIsKeptForTheBoardsIsNotSaved(): Unit = runTest {
        val rig = Rig(this)
        rig.connect()
        rig.takesAll()
        fun takesAndSent() = rig.syncer.canTakeSettings.value to rig.sent(PID)
        assertEquals(true to 0, takesAndSent())
        fillStorage()
        rig.edit { it.copy(pidKp = 0.2f) }
        assertEquals(false to 0, takesAndSent())
        freeStorage()
        rig.store.saveAgain()
        runCurrent()
        assertEquals(true to 1, takesAndSent())
    }

    /** Everything is in the way, and goes one by one.  What only the user can mend is said first. */
    @Test
    fun ofAllThatIsInTheWay_theFirstIsSaid(): Unit = runTest {
        val rig = Rig(this)
        var held = true
        rig.syncer.settingsHold = { held }
        rig.edit {
            it.copy(
                pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_ALTITUDE_ON_DESCENT, pyro1TriggerValue = 0f,
                antennaOffsetKnown = true, antennaXMm = AntennaOffset.LIMIT_MM + 1, servoHz = 30,
            )
        }
        val owed = setOf(ConfigGroup.PYRO, ConfigGroup.ANTENNA_OFFSET, ConfigGroup.SERVO)
        rig.store.moveBoard(BOARD, rig.rocket)
        rig.attach(rig.link)
        rig.receive(IDENTITY, MAIN, NOTHING_STORED)
        assertEquals(SyncState.Failed(PyroTriggerRule.notSentText(1)), rig.state)
        rig.edit { it.copy(pyro1TriggerValue = 150f) }
        assertEquals(SyncState.Failed(SettingsLimits.notSentText(ConfigGroup.SERVO, rig.settings)!!), rig.state)
        rig.edit { it.copy(servoHz = 50) }
        assertEquals(SyncState.Failed(SettingsLimits.notSentText(ConfigGroup.ANTENNA_OFFSET, rig.settings)!!), rig.state)
        rig.edit { it.copy(antennaXMm = AntennaOffset.LIMIT_MM) }
        assertEquals(SyncState.Failed(ActiveRocketSyncer.HELD_TEXT), rig.state)
        held = false
        rig.syncer.refresh()
        runCurrent()
        assertEquals(SyncState.Reading, rig.state, "no telemetry yet")
        rig.session.setDownloading(true)
        rig.receive(OFF)
        assertEquals(SyncState.WaitingForPower(owed), rig.state)
        rig.receive(IN_FLIGHT)
        assertEquals(SyncState.WaitingInFlight(owed), rig.state)
        rig.receive(READY)
        assertEquals(SyncState.WaitingForDownload(owed), rig.state)
        rig.firmware.refusesWriteOf = { it[0].toInt() == ANTENNA }
        rig.session.setDownloading(false)
        runCurrent()
        assertEquals(
            SyncState.Failed(ActiveRocketSyncer.writeFailedText(setOf(ConfigGroup.ANTENNA_OFFSET))), rig.state,
        )
        rig.firmware.refusesWriteOf = { false }
        rig.sendAll()
        assertTrue(rig.state is SyncState.Sending)
        rig.takesAll()
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        rig.edit { it.copy(cameraType = 1) }
        assertEquals(SyncState.Sending(setOf(ConfigGroup.CAMERA, ConfigGroup.PYRO)), rig.state)
        rig.takesAll()
        assertEquals(SyncState.ConfirmingPyro, rig.state)
        rig.receive(reportOf(rig.settings).first)
        assertEquals(SyncState.Synced, rig.state)
        held = true
        rig.syncer.refresh()
        runCurrent()
        assertEquals(SyncState.Synced, rig.state, "nothing waits for the firmware update")
    }

    @Test
    fun everyStateSaysWhatItIs() {
        val two = setOf(ConfigGroup.PYRO, ConfigGroup.IMU_ORIENT)
        assertNull(SyncState.Idle.text)
        assertEquals("Reading this board's settings...", SyncState.Reading.text)
        assertEquals(
            "Not synced while Bench 2 is. Tap this board's rocket on the dashboard to sync it.",
            SyncState.OtherBoard("Bench 2").text,
        )
        assertEquals("Not in a rocket. Choose the rocket this board flies in", SyncState.NeedsRocket().text)
        assertEquals("Power on the flight computer to check its settings.", SyncState.WaitingForPower(emptySet()).text)
        assertEquals("Power on the flight computer to send: IMU mounting, Pyro.", SyncState.WaitingForPower(two).text)
        assertEquals("Not sent in flight: IMU mounting, Pyro.", SyncState.WaitingInFlight(two).text)
        assertEquals("Not sent during a file download: IMU mounting, Pyro.", SyncState.WaitingForDownload(two).text)
        assertEquals("Sending the rocket's settings to this board: IMU mounting, Pyro...", SyncState.Sending(two).text)
        assertEquals("Waiting for the flight computer to confirm: Pyro.", SyncState.ConfirmingPyro.text)
        assertEquals("This board has the rocket's settings", SyncState.Synced.text)
        assertEquals("why", SyncState.Failed("why").text)
        assertEquals(
            "Settings not sent: the firmware update has not finished. Finish it in Settings > Firmware.",
            ActiveRocketSyncer.HELD_TEXT,
        )

        assertNull(SettingsExchange().readText("Atlas"))
        assertNull(SettingsExchange().sentText)
        assertEquals("Rocket updated from this board: IMU mounting, Pyro", SettingsExchange(read = two).readText("Atlas"))
        assertEquals(
            "Read this board's settings into Atlas", SettingsExchange(read = two, firstRead = true).readText("Atlas"),
        )
        assertEquals("Sent the rocket's settings to this board: IMU mounting, Pyro.", SettingsExchange(sent = two).sentText)
    }

    // ── The battery type, the out computer's own setting (#2157) ─────────

    @Test
    fun aRocketTakesTheBatteryTypeOfItsFirstBoard(): Unit = runTest {
        for ((bty, type) in mapOf(1 to 1, 0 to 0, -1 to 0)) {
            val rig = Rig(this, directory.resolve("$bty"))
            rig.connect(battery(bty), NOTHING_STORED)
            assertTrue(ConfigGroup.BATTERY in rig.settings.ownedGroups, "$bty")
            assertEquals(type, rig.settings.batteryType, "$bty")
            assertEquals(0, rig.sent(BATTERY), "$bty")
            rig.disconnect()
        }
    }

    /**
     * Nobody has set it on the board: its LiPo is a default, and a rocket with
     * a type of its own keeps that and sends it.
     */
    @Test
    fun aBoardNobodySet_isSentTheRocketsBatteryType_once(): Unit = runTest {
        val rig = Rig(this)
        rig.connect(battery(1), NOTHING_STORED)
        assertEquals(1, rig.settings.batteryType)
        rig.takesAll()
        rig.disconnect()

        // Erased since.
        rig.connect(battery(-1), NOTHING_STORED)
        assertEquals(1, rig.settings.batteryType)
        assertEquals(1, rig.sent(BATTERY))
        rig.takesAll()
        assertEquals(emptySet(), rig.owed)
        rig.receive(battery(-1))   // the readback from before the write, once more
        rig.hear(4 * TICK)
        assertEquals(1, rig.sent(BATTERY))
        assertEquals(SyncState.Synced, rig.state)
        rig.disconnect()

        rig.connect(battery(1), NOTHING_STORED)
        assertEquals(0, rig.sent(BATTERY))
        assertEquals(SyncState.Synced, rig.state)
    }

    /** Set to LiPo on the board, from another phone: that is a change. */
    @Test
    fun aBatteryTypeSetOnTheBoard_isTaken(): Unit = runTest {
        val rig = Rig(this)
        rig.connect(battery(1), NOTHING_STORED)
        rig.disconnect()
        rig.connect(battery(0), NOTHING_STORED)
        assertEquals(0, rig.settings.batteryType)
        assertEquals(0, rig.sent(BATTERY))
    }

    /** Old firmware is sent it and ignores it; updated, it is sent it again. */
    @Test
    fun firmwareThatLearnsTheBatteryType_isSentItAgain(): Unit = runTest {
        val rig = Rig(this)
        rig.edit { it.copy(batteryType = 1) }
        rig.connect()
        assertEquals(1, rig.sent(BATTERY))
        rig.takesAll()
        assertEquals(setOf(ConfigGroup.BATTERY), rig.store.tooOldFor(BOARD))
        rig.disconnect()

        rig.connect()
        assertEquals(0, rig.sent(BATTERY))
        assertEquals(1, rig.settings.batteryType)
        rig.disconnect()

        rig.connect(battery(-1), NOTHING_STORED)
        assertEquals(1, rig.sent(BATTERY))
        assertEquals(1, rig.settings.batteryType)
    }

    private companion object {
        const val BOARD = "A1000001"
        const val OTHER = "B2000002"
        const val SERVO = 12
        const val PID = 13
        const val CAMERA = 33
        const val ANTENNA = 81
        const val BATTERY = 88

        /** What the flight computer gets of the out computer in one go of telemetry. */
        const val TICK = ActiveRocketSyncer.TAKE_MS

        /** Far more than any test here writes. */
        const val MOST_WRITES = 100

        const val IDENTITY = """{"type":"config_identity","uid":"$BOARD","un":"Board A","nid":5,"rid":1,"dt":"R"}"""
        val BEETLE = IDENTITY.replace("}", ""","fw":"f204e64-m2+20261201-1000"}""")
        const val READY = """{"st":"READY","fs":16}"""
        const val IN_FLIGHT = """{"st":"INFLIGHT","fs":16}"""
        const val IN_SIMULATED_FLIGHT = """{"st":"INFLIGHT","fs":272}"""
        const val OFF = """{"st":"READY","fs":0}"""
        const val MAIN = """{"type":"config","sb1":0,"shz":333,"smn":1000,"smx":2000,"kp":0.12,"ki":0.01,"kd":0.0,""" +
            """"pmn":-20.0,"pmx":20.0,"sen":true,"gs":true,"ac":false,"rdly":0,"rmspd":0.0,"rcap":0.0,"kpang":0.0,""" +
            """"iwind":-1.0,"ge":false,"camt":2,"irate":1920}"""

        /** The battery type an out computer has: -1 when nobody has set it. */
        fun battery(bty: Int) = """{"type":"config_region","lrg":0,"lrs":0,"lro":0,"lra":false,"lrd":0,"bty":$bty}"""

        /** A flight computer that was never sent a pyro config. */
        const val NOTHING_STORED = """{"type":"config_pyro","p1e":false,"p2e":false,"p3e":false,"p4e":false,""" +
            """"src":"fc","fnv":false}"""

        /** What an out computer says of pyro before, or without, the flight computer's own report. */
        const val OUT_COMPUTERS_COPY = """{"type":"config_pyro","p1e":false,"p2e":false,"p3e":false,"p4e":false,""" +
            """"src":"oc","fnv":false}"""

        /** This pyro report with the flight computer's own camera type in it, as it comes. */
        fun String.withCamera(type: Int) = replace("}", ""","camt":$type,"camsrc":"fc"}""")

        /** What a flight computer that took the pyro config of [settings] reports: config_pyro, and its ascent limits. */
        fun reportOf(settings: RocketProfile): Pair<String, String?> =
            FakeFirmware.pyroReadbackJson(ConfigGroups.frame(ConfigGroup.PYRO, settings)!!.drop(1).toByteArray())
    }
}
