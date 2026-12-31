package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.session.PyroTestFire.Phase
import com.tinkerbug.tinkerrocket.session.PyroTestFire.Verdict
import com.tinkerbug.tinkerrocket.session.PyroTestFire.Video
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.launch
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * #1650: the test-fire flow ([PyroTestFire]) on both links: the countdown,
 * logging from T-5 only when it was off, the fire at T-0 behind every iOS
 * guard re-checked at that instant, SAFE, the relayed re-test, and the
 * stand-back verdict.  Over real DeviceSessions fed by FakeFirmware.
 */
class PyroTestFireTest {

    private fun TestScope.link(identityJson: String): Pair<DeviceSession, FakeFirmware> {
        val fw = FakeFirmware(backgroundScope).apply {
            configJson = null
            configPyroJson = null
            configIdentityJson = identityJson
            pushEchoWithConfig = false
        }
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-test",
            clock = { currentTime },
        )
        session.start()
        runCurrent()
        advanceTimeBy(1100)
        runCurrent()
        return session to fw
    }

    private fun TestScope.directRocket(fs: Int = RAIL_ON): Pair<DeviceSession, FakeFirmware> {
        val (s, fw) = link("""{"type":"config_identity","uid":"r","un":"Atlas","nid":5,"rid":1,"dt":"R"}""")
        fw.emitTelemetryJson("""{"st":"READY","fs":$fs}""")
        runCurrent()
        return s to fw
    }

    /** For the rocket that is on [session]'s link now, as the screens open it. */
    private fun testFire(session: DeviceSession, channel: Int, scope: CoroutineScope, recorder: PyroTestRecorder? = null) =
        PyroTestFire(
            session, PyroTestTarget(channel, "Atlas", session.focusRocketId.value, setting = "Trigger unknown"), scope, recorder,
        )

    /** Why FIRE is gray. */
    private fun DeviceSession.block() = pyroTestBlock(focusRocketId.value)

    /** Let [ms] pass while the rocket sends its frame every second, as a real one does. */
    private fun TestScope.reporting(fw: FakeFirmware, ms: Long, fs: Int = RAIL_ON, more: String = "") {
        var left = ms
        while (left > 0) {
            fw.emitTelemetryJson("""{"st":"READY","fs":$fs$more}""")
            val step = minOf(1_000L, left)
            advanceTimeBy(step)
            left -= step
        }
        runCurrent()
    }

    private fun TestScope.baseStation(): Pair<DeviceSession, FakeFirmware> =
        link("""{"type":"config_identity","uid":"b","un":"Base","nid":5,"dt":"B"}""")

    private fun FakeFirmware.relay(rid: Int, name: String = "Rocket $rid", extra: String = "") {
        val more = if (extra.isEmpty()) "" else ",$extra"
        emitTelemetryJson("{\"rid\":$rid,\"run\":\"$name\",\"st\":\"READY\"$more}")
    }

    /** Let [ms] pass while [rids] keep transmitting, so the relay stays live. [h] is their health word. */
    private fun TestScope.relaying(fw: FakeFirmware, ms: Long, vararg rids: Int, h: Int = 0) {
        var left = ms
        while (left > 0) {
            rids.forEach { fw.relay(it, extra = if (h == 0) "" else "\"h\":$h") }
            val step = minOf(500L, left)
            advanceTimeBy(step)
            left -= step
        }
        runCurrent()
    }

    /** The health word of a rocket whose measured continuity on channel 3 is [c]; 0 = not tested. */
    private fun ch3(c: PyroContinuity): Int = when (c) {
        PyroContinuity.PRESENT -> 1 shl 28
        PyroContinuity.OPEN -> 3 shl 28
        else -> 0
    }

    /** Command frames as unsigned ints, oldest first. */
    private fun FakeFirmware.frames(): List<List<Int>> =
        commandFrames.map { f -> f.map { it.toInt() and 0xFF } }

    private fun FakeFirmware.framesStartingWith(cmd: Int) = frames().filter { it.first() == cmd }

    // ── Direct link ──────────────────────────────────────────────────────

    @Test
    fun direct_countsDown_logsFromTMinus5_firesAtZero_stopsTheLogItStarted() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 2, backgroundScope)
        test.open()
        runCurrent()
        assertEquals(listOf(listOf(35, 2)), fw.framesStartingWith(35), "open tests continuity once")

        test.fire()
        reporting(fw, 4_500)
        assertTrue(fw.framesStartingWith(23).isEmpty(), "no logging before T-5")
        reporting(fw, 600)
        assertEquals(listOf(listOf(23, 1)), fw.framesStartingWith(23), "desired-state start at T-5")
        assertTrue(fw.framesStartingWith(36).isEmpty())

        reporting(fw, 5_000)
        assertEquals(listOf(listOf(36, 2)), fw.framesStartingWith(36), "bare cmd 36 at T-0")
        assertEquals(Phase.AFTER_FIRE, test.state.value.phase)

        reporting(fw, 5_000)
        assertEquals(listOf(listOf(23, 1), listOf(23, 0)), fw.framesStartingWith(23))
        assertEquals(Phase.DONE, test.state.value.phase)
        assertTrue(test.state.value.fired)
        assertEquals(1, fw.framesStartingWith(35).size, "no re-test on a direct link")
        assertNull(test.verdict(PyroContinuity.OPEN), "the stand-back verdict is the relay's")
    }

    /** What the rocket says of channel 3 on its own link. */
    private fun says(c: PyroContinuity, fired: Boolean) = ""","h":${ch3(c)},"ps":${if (fired) 0x40 else 0}"""

    /**
     * Fire channel 3 while the rocket reports it as [was] and [before]; it
     * reports [now] and [after] from then on.
     */
    private fun TestScope.fireDirect(
        test: PyroTestFire, session: DeviceSession, fw: FakeFirmware,
        was: Boolean, before: PyroContinuity, now: Boolean, after: PyroContinuity,
    ): PyroDirectResult? {
        fun result() = test.directResult(session.telemetry.value.pyroFired(3), session.pyroContinuity(3))
        test.fire()
        reporting(fw, 10_100, more = says(before, was))
        assertEquals(Phase.AFTER_FIRE, test.state.value.phase)
        assertNull(result(), "the window runs first")
        reporting(fw, 5_000, more = says(after, now))
        assertEquals(Phase.DONE, test.state.value.phase)
        return result()
    }

    /** iOS twin: PyroTestScreenTests, testTheRocketSaysThatItFired. */
    @Test
    fun direct_theRocketSaysWhetherItFired() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 3, backgroundScope)
        test.open()
        val present = PyroContinuity.PRESENT
        val open = PyroContinuity.OPEN
        assertEquals(
            PyroDirectResult.NOT_REPORTED,
            fireDirect(test, session, fw, was = false, before = present, now = false, after = present),
        )
        assertEquals(PyroDirectResult.FIRED, fireDirect(test, session, fw, was = false, before = present, now = true, after = open))
        // Again on the same screen: it still shows FIRED from the first one.
        assertEquals(
            PyroDirectResult.FIRED_EARLIER,
            fireDirect(test, session, fw, was = true, before = open, now = true, after = open),
        )
        // With a new charge on the channel, that it opened is the proof.
        assertEquals(PyroDirectResult.FIRED, fireDirect(test, session, fw, was = true, before = present, now = true, after = open))
        // After a restart it starts clean.
        assertEquals(
            PyroDirectResult.STILL_CONT,
            fireDirect(test, session, fw, was = false, before = present, now = true, after = present),
        )
        advanceTimeBy(6_000); runCurrent()
        assertEquals(
            PyroDirectResult.NO_DATA, test.directResult(session.telemetry.value.pyroFired(3), session.pyroContinuity(3)),
            "a rocket gone quiet",
        )
    }

    /** A frame that had no room for the pyro bits reads as not fired: one that had says otherwise. */
    @Test
    fun direct_firedAtAnyTimeInTheCountdown_isNotThisFire() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 3, backgroundScope)
        test.open()
        test.fire()
        reporting(fw, 5_000, more = says(PyroContinuity.OPEN, fired = true))
        reporting(fw, 5_100, more = says(PyroContinuity.OPEN, fired = false))
        reporting(fw, 5_000, more = says(PyroContinuity.OPEN, fired = true))
        assertEquals(PyroDirectResult.FIRED_EARLIER, test.directResult(firedNow = true, PyroContinuity.OPEN))
    }

    /** The out computer's late refusal: the channel opened, but not by this fire. */
    @Test
    fun direct_aFireRefusedLate_isNotCalledFired() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 3, backgroundScope)
        test.open()
        fireDirect(test, session, fw, was = true, before = PyroContinuity.PRESENT, now = true, after = PyroContinuity.OPEN)
        fw.emitFileOpsFrame(byteArrayOf(0xCE.toByte(), 36, 3, 4))
        runCurrent()
        assertEquals("Fire refused — the command waited too long", test.state.value.error)
        assertEquals(PyroDirectResult.FIRED_EARLIER, test.directResult(firedNow = true, PyroContinuity.OPEN))
    }

    // ── The app covered or left ──────────────────────────────────────────

    /** At whichever second: nothing goes out, and it takes a new tap to start again. */
    @Test
    fun covered_stopsTheCountdown_andSaysSo() = runTest {
        for (at in listOf(100L, 3_100L, 6_100L, 9_900L)) {
            val (session, fw) = directRocket()
            val cam = FakeRecorder()
            val test = testFire(session, 3, backgroundScope, cam)
            test.open()
            test.fire()
            reporting(fw, at)
            test.covered()
            assertEquals(Phase.IDLE, test.state.value.phase)
            assertEquals(PyroTestText.COVERED, test.state.value.error)
            reporting(fw, 20_000)
            assertEquals(Phase.IDLE, test.state.value.phase, "it does not go on by itself")
            assertTrue(fw.framesStartingWith(36).isEmpty(), "at $at ms")
            val recorded = at > 5_000
            assertEquals(if (recorded) listOf(listOf(23, 1), listOf(23, 0)) else emptyList(), fw.framesStartingWith(23))
            assertEquals(if (recorded) 1 else 0, cam.stops)

            test.fire()
            assertEquals(PyroTestFire.COUNTDOWN_S, test.state.value.secondsRemaining)
            assertNull(test.state.value.error)
            reporting(fw, 10_100)
            assertEquals(listOf(listOf(36, 3)), fw.framesStartingWith(36))
        }
    }

    /** What went out cannot be stopped: the log stop and the re-test still have to follow. */
    @Test
    fun covered_afterTheFire_letsTheWindowFinish() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        val test = testFire(bs, 3, backgroundScope)
        test.open()
        test.covered()
        assertNull(test.state.value.error, "nothing runs yet")
        test.fire()
        relaying(fw, 10_100, 1)
        test.covered()
        assertEquals(Phase.AFTER_FIRE, test.state.value.phase)
        relaying(fw, 5_000, 1)
        test.covered()
        assertEquals(Phase.DONE, test.state.value.phase)
        assertNull(test.state.value.error)
        assertEquals(listOf(listOf(50, 1, 23, 0), listOf(50, 1, 35, 3)), fw.framesStartingWith(50).takeLast(2))
        assertNull(test.directResult(firedNow = true, PyroContinuity.OPEN), "the relay has its own verdict")
    }

    @Test
    fun aLogTheOperatorStarted_isLeftAlone() = runTest {
        val (session, fw) = directRocket(fs = RAIL_ON or LOGGING)
        val test = testFire(session, 1, backgroundScope)
        test.open()
        test.fire()
        reporting(fw, 15_100, fs = RAIL_ON or LOGGING)
        assertEquals(listOf(listOf(36, 1)), fw.framesStartingWith(36))
        assertTrue(fw.framesStartingWith(23).isEmpty(), "never stop a log this test did not start")
    }

    @Test
    fun safe_sendsNothing_andStopsTheLogItStarted() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 3, backgroundScope)
        test.open()
        test.fire()
        reporting(fw, 6_100)
        test.safe()
        runCurrent()
        assertEquals(Phase.IDLE, test.state.value.phase)
        reporting(fw, 20_000)
        assertTrue(fw.framesStartingWith(36).isEmpty())
        assertEquals(listOf(listOf(23, 1), listOf(23, 0)), fw.framesStartingWith(23))
    }

    @Test
    fun railOff_blocksFire_andARailDropBeforeZeroAborts() = runTest {
        val (session, fw) = directRocket(fs = 0)
        val test = testFire(session, 1, backgroundScope)
        test.open()
        assertEquals(PyroTestBlock.POWER_OFF, session.block())
        test.fire()
        assertEquals(Phase.IDLE, test.state.value.phase, "a blocked FIRE does nothing")

        fw.emitTelemetryJson("""{"st":"READY","fs":$RAIL_ON}""")
        runCurrent()
        test.fire()
        reporting(fw, 8_100)
        reporting(fw, 2_000, fs = 0)

        assertTrue(fw.framesStartingWith(36).isEmpty(), "the OC would refuse it; never send it")
        assertEquals(Phase.DONE, test.state.value.phase)
        assertEquals("The flight computer is off — no fire command sent", test.state.value.error)
        assertEquals(listOf(23, 0), fw.framesStartingWith(23).last(), "the T-5 log is stopped")
    }

    @Test
    fun aDroppedLinkAtZero_sendsNothing() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 1, backgroundScope)
        test.open()
        test.fire()
        reporting(fw, 7_100)
        fw.fireDisconnect()
        advanceTimeBy(3_000); runCurrent()
        assertTrue(fw.framesStartingWith(36).isEmpty())
        assertEquals(Phase.DONE, test.state.value.phase)
        assertEquals("Not connected — no fire command sent", test.state.value.error)
    }

    @Test
    fun aFireRefusal_abortsThroughSafe() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 2, backgroundScope)
        test.open()
        test.fire()
        reporting(fw, 10_100)
        assertEquals(Phase.AFTER_FIRE, test.state.value.phase)

        fw.emitFileOpsFrame(byteArrayOf(0xCE.toByte(), 36, 2, 1))
        runCurrent()
        assertEquals(Phase.IDLE, test.state.value.phase)
        assertEquals("Rocket refused the fire — power is off", test.state.value.error)
        assertEquals(listOf(23, 0), fw.framesStartingWith(23).last(), "and the test's log stops")
    }

    /** A pack too high for the board: the phone cannot see it first, so the refusal is what says it. */
    @Test
    fun aFireRefusedForTheBattery_saysSo() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 2, backgroundScope)
        test.open()
        test.fire()
        reporting(fw, 10_100)
        fw.emitFileOpsFrame(byteArrayOf(0xCE.toByte(), 36, 2, 3))
        runCurrent()
        assertEquals(Phase.IDLE, test.state.value.phase)
        assertEquals("Rocket refused the fire — battery voltage too high", test.state.value.error)
    }

    /** iOS twin: PyroTestRefusalTests; the same strings. */
    @Test
    fun everyRefusalReasonHasItsOwnText() {
        assertEquals("Rocket refused the fire — power is off", pyroFireRefusalText(1))
        assertEquals("Rocket refused the fire — it is in flight", pyroFireRefusalText(2))
        assertEquals("Rocket refused the fire — battery voltage too high", pyroFireRefusalText(3))
        // The base station refuses a relayed one with this too, so not "Rocket".
        assertEquals("Fire refused — the command waited too long", pyroFireRefusalText(4))
        // A code this build does not know: its number, never another reason's text.
        assertEquals("Rocket refused the fire — reason 0", pyroFireRefusalText(0))
        assertEquals("Rocket refused the fire — reason 9", pyroFireRefusalText(9))
    }

    /**
     * A board that was busy refuses late, when the post-fire window is over.
     * The run says "Fire command sent": it must also say that no fire came of it.
     */
    @Test
    fun aRefusalAfterTheRun_isShownOnItsResult() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 2, backgroundScope)
        test.open()
        test.fire()
        reporting(fw, 15_100)
        assertEquals(Phase.DONE, test.state.value.phase)
        assertNull(test.state.value.error)

        fw.emitFileOpsFrame(byteArrayOf(0xCE.toByte(), 36, 1, 4))
        runCurrent()
        assertNull(test.state.value.error, "another channel's")
        fw.emitFileOpsFrame(byteArrayOf(0xCE.toByte(), 36, 2, 4))
        runCurrent()
        assertEquals(Phase.DONE, test.state.value.phase)
        assertEquals("Fire refused — the command waited too long", test.state.value.error)
    }

    // ── A rocket that takes no command now ───────────────────────────────
    //
    // While the out computer streams a file it handles no command and sends no
    // telemetry, and nothing stops the stream. The path counted as ready
    // whenever the link was up, so a test fire sent meanwhile waited in the
    // board's queue and went off at the end of the file, long after the
    // countdown.  iOS twin: PyroPathBlockTests.

    /** Start a download that goes on until the test ends. */
    private fun TestScope.download(session: DeviceSession, fw: FakeFirmware) {
        fw.deviceFiles += FakeFirmware.FakeFile("flight.bin", ByteArray(4_000))
        fw.downloadScript = FakeFirmware.DownloadScript(firstChunkDelayMs = 600_000)
        backgroundScope.launch { session.downloadFile("flight.bin") }
        runCurrent()
        assertTrue(session.downloadState.value.active)
    }

    @Test
    fun pathBlock_rules() {
        fun block(age: Long?, connected: Boolean = true, relay: Boolean = false, busyWithFile: Boolean = false) =
            pyroPathBlockOf(connected, relay, busyWithFile, age)

        assertNull(block(0))
        assertNull(block(3_000), "3 s old is the last age that still counts")
        assertEquals(PyroPathBlock.NO_TELEMETRY, block(3_001))
        assertEquals(PyroPathBlock.NO_TELEMETRY, block(null), "no frame yet")
        assertEquals(PyroPathBlock.SENDING_FILE, block(0, busyWithFile = true))
        assertEquals(PyroPathBlock.SENDING_FILE, block(60_000, busyWithFile = true))
        // A base station handles commands while it sends a file, and has its own check.
        assertNull(block(60_000, relay = true, busyWithFile = true))
        // A link that is down has its own reason.
        assertNull(block(60_000, connected = false))
    }

    /** iOS twin: PyroPathBlockTests; the same strings. */
    @Test
    fun pathBlock_texts() {
        assertEquals("The board is sending a file", PyroPathBlock.SENDING_FILE.text)
        assertEquals("No telemetry from the board", PyroPathBlock.NO_TELEMETRY.text)
    }

    /** The hazard itself: a download runs, and the last frame is still fresh. */
    @Test
    fun aDownload_blocksEverythingPyro() = runTest {
        val (session, fw) = directRocket()
        assertTrue(session.pyroCommandPathReady())
        download(session, fw)
        assertEquals(PyroPathBlock.SENDING_FILE, session.pyroPathBlock())
        assertEquals(false, session.pyroCommandPathReady())

        session.sendPyroFire(2)
        session.sendPyroContTest(2)
        val test = testFire(session, 2, backgroundScope)
        test.open()
        runCurrent()
        assertEquals(PyroTestBlock.SENDING_FILE, session.block())
        test.fire()
        assertEquals(Phase.IDLE, test.state.value.phase)
        reporting(fw, 12_000)
        assertTrue(fw.framesStartingWith(36).isEmpty(), "it would wait on the board until the end of the file")
        assertTrue(fw.framesStartingWith(35).isEmpty())
        assertEquals(false, session.contTestPending(2), "no TESTING for a test that did not go out")
    }

    @Test
    fun aDownloadAtZero_sendsNoFire_andSaysWhy() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 2, backgroundScope)
        test.open()
        test.fire()
        reporting(fw, 7_100)
        download(session, fw)
        reporting(fw, 3_000)
        assertTrue(fw.framesStartingWith(36).isEmpty())
        assertEquals(Phase.DONE, test.state.value.phase)
        assertEquals(false, test.state.value.fired)
        assertEquals("The board is sending a file — no fire command sent", test.state.value.error)
        assertEquals(listOf(23, 0), fw.framesStartingWith(23).last(), "the T-5 log is stopped")
    }

    /** What [fw] sends of a file at [offset]: one byte, or its end. */
    private fun TestScope.piece(fw: FakeFirmware, offset: Long, last: Boolean = false) {
        fw.emitFileTransferFrame(
            fw.chunkFrame(offset, ByteArray(if (last) 0 else 1), if (last) FakeFirmware.FLAG_EOF else 0),
        )
        runCurrent()
    }

    private fun TestScope.frame(fw: FakeFirmware) {
        fw.emitTelemetryJson("""{"st":"READY","fs":$RAIL_ON}""")
        runCurrent()
    }

    /**
     * A download the app gave up on goes on just the same, and the last frame
     * can still be a fresh one.  Two frames in a row say that it is over: one
     * gets out between two files.
     */
    @Test
    fun aFileTheAppGaveUp_blocksEverythingPyro_untilTheBoardIsDone() = runTest {
        val (session, fw) = directRocket()
        val seen = mutableListOf<PyroTestBlock?>()
        backgroundScope.launch { session.pyroTestBlockFlow(null).collect { seen += it } }
        val test = testFire(session, 2, backgroundScope)
        test.open()
        runCurrent()
        download(session, fw)
        piece(fw, offset = 100)   // its first piece is lost
        assertEquals(false, session.downloadState.value.active)
        assertTrue(session.sendsFile.value)
        assertEquals(PyroPathBlock.SENDING_FILE, session.pyroPathBlock())
        assertEquals(false, session.pyroCommandPathReady())
        assertEquals(PyroTestBlock.SENDING_FILE, session.block())
        session.sendPyroContTest(3)
        session.sendPyroFire(2)
        runCurrent()
        assertTrue(fw.framesStartingWith(36).isEmpty(), "it would go off at the end of the file")
        assertEquals(listOf(listOf(35, 2)), fw.framesStartingWith(35), "only the one from opening the screen")
        assertEquals(false, session.contTestPending(3))

        frame(fw)
        assertEquals(PyroPathBlock.SENDING_FILE, session.pyroPathBlock())
        frame(fw)
        assertNull(session.block())
        session.sendPyroFire(2)
        runCurrent()
        assertEquals(listOf(listOf(36, 2)), fw.framesStartingWith(36))

        // A file that comes without having been asked for, to its last piece.
        piece(fw, offset = 0)
        assertEquals(PyroPathBlock.SENDING_FILE, session.pyroPathBlock())
        piece(fw, offset = 1, last = true)
        assertNull(session.pyroPathBlock())
        val sending = PyroTestBlock.SENDING_FILE
        assertEquals(listOf(null, sending, null, sending, null), seen, "and the screens follow")
    }

    @Test
    fun aFileTheAppGaveUp_atZero_sendsNoFire_andSaysWhy() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 2, backgroundScope)
        test.open()
        test.fire()
        reporting(fw, 7_100)
        download(session, fw)
        piece(fw, offset = 100)
        repeat(3) {
            // One frame gets out between two files.
            frame(fw)
            piece(fw, offset = 0)
            advanceTimeBy(1_000); runCurrent()
        }
        assertTrue(fw.framesStartingWith(36).isEmpty())
        assertEquals(Phase.DONE, test.state.value.phase)
        assertEquals("The board is sending a file — no fire command sent", test.state.value.error)
    }

    /** Whatever else the board is busy with, only the silence tells. */
    @Test
    fun aRocketGoneQuiet_sendsNoFire_andSaysWhy() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 2, backgroundScope)
        test.open()
        test.fire()
        reporting(fw, 6_100)   // its last frame at 6 s
        advanceTimeBy(4_000); runCurrent()
        assertTrue(fw.framesStartingWith(36).isEmpty())
        assertEquals("No telemetry from the board — no fire command sent", test.state.value.error)

        assertEquals(PyroTestBlock.NO_TELEMETRY, session.block())
        session.sendPyroFire(2)
        session.sendPyroContTest(2)
        runCurrent()
        assertTrue(fw.framesStartingWith(36).isEmpty())
        assertEquals(1, fw.framesStartingWith(35).size, "only the one from opening the screen")
        assertEquals(false, session.contTestPending(2))

        reporting(fw, 100)
        assertNull(session.block(), "the next frame clears it")
    }

    @Test
    fun beforeTheFirstFrame_nothingPyroGoesOut() = runTest {
        val (session, fw) = link("""{"type":"config_identity","uid":"r","un":"Atlas","nid":5,"rid":1,"dt":"R"}""")
        assertEquals(PyroPathBlock.NO_TELEMETRY, session.pyroPathBlock())
        session.sendPyroFire(1)
        session.sendPyroContTest(1)
        runCurrent()
        assertTrue(fw.framesStartingWith(36).isEmpty() && fw.framesStartingWith(35).isEmpty())
    }

    /**
     * Every write waits its turn at the link, behind one that hangs for up to
     * 10 s, and the board would take a late one for fresh.
     */
    @Test
    fun aFireThatWaitedForTheLink_isDropped_andSaysSo() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 2, backgroundScope)
        test.open()
        test.fire()
        reporting(fw, 9_100)
        fw.writeIfWaitMs = 2_001
        reporting(fw, 1_000)
        assertEquals(Phase.AFTER_FIRE, test.state.value.phase)
        assertNull(test.state.value.error)
        reporting(fw, 2_100)
        assertEquals("Fire refused — the command waited too long", test.state.value.error)
        assertEquals(Phase.IDLE, test.state.value.phase)
        assertEquals(listOf(23, 0), fw.framesStartingWith(23).last(), "the T-5 log is stopped")
        reporting(fw, 20_000)
        assertTrue(fw.framesStartingWith(36).isEmpty())
    }

    @Test
    fun aFireWhoseTurnComesInTime_goesOut() = runTest {
        val (session, fw) = directRocket()
        val test = testFire(session, 2, backgroundScope)
        test.open()
        test.fire()
        fw.writeIfWaitMs = 2_000
        reporting(fw, 12_100)
        assertEquals(listOf(listOf(36, 2)), fw.framesStartingWith(36))
        assertNull(test.state.value.error)
    }

    /** The path is asked again too: here the rocket went quiet meanwhile. */
    @Test
    fun aFireWhoseRocketGoesQuietWhileItWaits_isDropped() = runTest {
        val (session, fw) = directRocket()
        fw.writeIfWaitMs = 1_500
        advanceTimeBy(2_000); runCurrent()
        assertTrue(session.pyroCommandPathReady())
        session.sendPyroFire(2)
        advanceTimeBy(1_600); runCurrent()
        assertTrue(fw.framesStartingWith(36).isEmpty())
        assertEquals(PyroTestRefusal(36, 2, PYRO_REFUSED_TOO_OLD, currentTime - 100), session.pyroTestRefusal.value)
    }

    @Test
    fun aContinuityTestThatWaitedForTheLink_isDropped() = runTest {
        val (session, fw) = directRocket()
        fw.writeIfWaitMs = 2_200
        session.sendPyroContTest(3)
        runCurrent()
        assertTrue(session.contTestPending(3))
        reporting(fw, 2_300)
        assertTrue(fw.framesStartingWith(35).isEmpty())
        assertEquals(false, session.contTestPending(3), "no reading is coming")
        assertEquals(35, session.contTestRefusal.value?.cmd)
        assertEquals(3, session.contTestRefusal.value?.channel)
        assertNull(session.pyroTestRefusal.value, "the test-fire screen would show it as a refused fire")
    }

    /** No frame arrives, so nothing but the 2 s tick can tell the screen. */
    @Test
    fun aRocketGoneQuiet_tellsTheScreens() = runTest {
        val (session, fw) = directRocket()
        val seen = mutableListOf<PyroTestBlock?>()
        backgroundScope.launch { session.pyroTestBlockFlow(null).collect { seen += it } }
        reporting(fw, 5_000)
        assertEquals(listOf<PyroTestBlock?>(null), seen)
        advanceTimeBy(5_000); runCurrent()
        assertEquals(listOf(null, PyroTestBlock.NO_TELEMETRY), seen)
        reporting(fw, 1_000)
        assertEquals(listOf(null, PyroTestBlock.NO_TELEMETRY, null), seen)
    }

    // ── Base-station link (LoRa) ─────────────────────────────────────────

    /** Its own check, the followed rocket's last frame, is all that counts there. */
    @Test
    fun relay_aDownloadFromTheBaseStation_doesNotBlock() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        download(bs, fw)
        assertNull(bs.pyroPathBlock())
        assertTrue(bs.pyroCommandPathReady())
        val test = testFire(bs, 3, backgroundScope)
        test.open()
        assertNull(bs.block())
        bs.sendPyroFire(3)
        runCurrent()
        assertEquals(listOf(listOf(50, 1, 35, 3), listOf(50, 1, 36, 3)), fw.framesStartingWith(50))
    }

    /** The fire's drop is not hidden by the re-test's, dropped right after it. */
    @Test
    fun relay_aFireAndItsReTestStuckInTheQueue_areDropped_andSaySo() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        val test = testFire(bs, 3, backgroundScope)
        test.open()
        test.fire()
        relaying(fw, 9_100, 1)
        fw.writeIfWaitMs = 8_000       // the fire's turn, at T+8 s
        relaying(fw, 5_500, 1)
        fw.writeIfWaitMs = 3_000       // the re-test's, right behind it
        relaying(fw, 15_000, 1)
        assertEquals("Fire refused — the command waited too long", test.state.value.error)
        assertEquals(listOf(listOf(50, 1, 35, 3)), fw.framesStartingWith(50).filter { it[2] != 23 },
            "only the test from opening the screen")
    }

    @Test
    fun relay_firesTheFollowedRocket_thenTestsContinuityAgain() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        val test = testFire(bs, 3, backgroundScope)
        test.open()
        runCurrent()
        test.fire()
        relaying(fw, 10_100, 1)
        relaying(fw, 5_000, 1)

        val relayed = fw.framesStartingWith(50)
        assertEquals(
            listOf(
                listOf(50, 1, 35, 3),   // open
                listOf(50, 1, 23, 1),   // T-5
                listOf(50, 1, 36, 3),   // T-0
                listOf(50, 1, 23, 0),   // T+5
                listOf(50, 1, 35, 3),   // the stand-back re-test
            ),
            relayed,
        )
        assertEquals(Phase.DONE, test.state.value.phase)
        assertEquals(Verdict.RETESTING, test.verdict(PyroContinuity.OPEN))
    }

    /**
     * The re-test after a fire was refused: the rocket goes on reporting the
     * reading from before the fire. It said "continuity still present" after a
     * good fire, and "charge fired" for a channel that read open.
     */
    @Test
    fun relay_aRefusedReTest_leavesNoReadingToGoBy() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        val test = testFire(bs, 3, backgroundScope)
        fun refuse(channel: Int) {
            fw.emitFileOpsFrame(byteArrayOf(0xCE.toByte(), 35, channel.toByte(), 4))
            runCurrent()
        }
        test.open()
        runCurrent()
        refuse(3)                             // the one from opening the screen: no fire yet
        test.fire()
        relaying(fw, 15_100, 1)
        assertEquals(Verdict.RETESTING, test.verdict(PyroContinuity.PRESENT))
        refuse(2)                             // another channel's
        assertEquals(Verdict.RETESTING, test.verdict(PyroContinuity.PRESENT))
        refuse(3)
        assertEquals(Verdict.NO_READING, test.verdict(PyroContinuity.PRESENT))
        assertEquals(Verdict.NO_READING, test.verdict(PyroContinuity.OPEN))
        assertNull(test.state.value.error, "the fire itself went out")

        // The next run on this screen starts clean.
        test.fire()
        relaying(fw, 15_100, 1, h = ch3(PyroContinuity.PRESENT))
        relaying(fw, 8_100, 1)
        assertEquals(Verdict.FIRED, test.verdict(PyroContinuity.OPEN))
        assertEquals(Verdict.STILL_PRESENT, test.verdict(PyroContinuity.PRESENT))
    }

    @Test
    fun relay_silentAtZero_sendsNoFire() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        val test = testFire(bs, 1, backgroundScope)
        test.open()
        test.fire()
        advanceTimeBy(10_100); runCurrent()   // the rocket stopped transmitting

        assertTrue(fw.framesStartingWith(50).none { it.getOrNull(2) == 36 })
        assertEquals(Phase.DONE, test.state.value.phase)
        assertEquals("The base station does not hear this rocket now — no fire command sent", test.state.value.error)
        assertEquals(listOf(50, 1, 23, 0), fw.framesStartingWith(50).last(), "the T-5 log is stopped")
    }

    @Test
    fun relay_focusMovedDuringTheCountdown_sendsNoFire() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        fw.relay(2)
        runCurrent()
        val test = testFire(bs, 1, backgroundScope)
        test.open()
        test.fire()
        relaying(fw, 6_000, 1, 2)
        bs.setFocusRocket(2)
        relaying(fw, 4_100, 1, 2)

        assertTrue(fw.framesStartingWith(50).none { it.getOrNull(2) == 36 }, "neither rocket fires")
        assertEquals("The base station now follows another rocket — no fire command sent", test.state.value.error)
    }

    @Test
    fun relay_aSharedRocketId_blocksFire() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1, extra = "\"dup\":1")
        runCurrent()
        val test = testFire(bs, 1, backgroundScope)
        test.open()
        assertEquals(PyroTestBlock.SHARED_ID, bs.block())
        test.fire()
        relaying(fw, 12_000, 1)
        assertEquals(Phase.IDLE, test.state.value.phase)
        assertTrue(fw.framesStartingWith(50).none { it.getOrNull(2) == 36 })
    }

    @Test
    fun relay_sendPyroFire_refusesASharedIdOnItsOwn() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1, extra = "\"dup\":1")
        runCurrent()
        bs.sendPyroFire(1)
        runCurrent()
        assertTrue(fw.framesStartingWith(50).none { it.getOrNull(2) == 36 })
    }

    // ── The stand-back verdict ───────────────────────────────────────────
    //
    // Any open reading after the fire used to say "charge fired": also on a
    // channel that had been open all along, and after a re-test lost on the
    // air, when the reading is still the one from before the fire.

    /** iOS twin: PyroFireVerdictTests, testOnlyPresentThenOpenSaysFired. */
    @Test
    fun onlyPresentThenOpenOnALiveLinkSaysFired() {
        for (before in PyroContinuity.entries) {
            val open = if (before == PyroContinuity.PRESENT) Verdict.FIRED else Verdict.MAYBE_OPEN_BEFORE
            assertEquals(open, PyroTestFire.verdictOf(true, before, PyroContinuity.OPEN), "$before")
            assertEquals(Verdict.STILL_PRESENT, PyroTestFire.verdictOf(true, before, PyroContinuity.PRESENT))
            assertEquals(Verdict.NO_READING, PyroTestFire.verdictOf(true, before, PyroContinuity.UNTESTED))
            assertEquals(Verdict.NO_READING, PyroTestFire.verdictOf(true, before, PyroContinuity.NO_DATA))
            // A stale link or a moved focus says nothing, whatever it reads.
            for (after in PyroContinuity.entries) {
                assertEquals(Verdict.LINK_LOST, PyroTestFire.verdictOf(false, before, after))
            }
        }
    }

    /** Fire channel 3 while the rocket reports [before]; it reports [after] from then to the verdict. */
    private fun TestScope.fireOver(
        test: PyroTestFire, bs: DeviceSession, fw: FakeFirmware, before: PyroContinuity, after: PyroContinuity,
    ): Verdict? {
        test.fire()
        relaying(fw, 10_100, 1, h = ch3(before))
        assertEquals(Phase.AFTER_FIRE, test.state.value.phase)
        relaying(fw, 13_100, 1, h = ch3(after))     // 5 s, then the re-test's 8 s
        return test.verdict(bs.pyroContinuity(3))
    }

    @Test
    fun relay_theVerdictComparesTheReadingAtTheFireWithTheOneAfterIt() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        val test = testFire(bs, 3, backgroundScope)
        test.open()
        val present = PyroContinuity.PRESENT
        val open = PyroContinuity.OPEN
        val untested = PyroContinuity.UNTESTED
        assertEquals(Verdict.FIRED, fireOver(test, bs, fw, before = present, after = open))
        // Again on the same screen: it was open before this fire.
        assertEquals(Verdict.MAYBE_OPEN_BEFORE, fireOver(test, bs, fw, before = open, after = open))
        assertEquals(Verdict.MAYBE_OPEN_BEFORE, fireOver(test, bs, fw, before = untested, after = open))
        assertEquals(Verdict.STILL_PRESENT, fireOver(test, bs, fw, before = present, after = present))
        assertEquals(Verdict.NO_READING, fireOver(test, bs, fw, before = present, after = untested))
    }

    /** The board refused the fire after all: whatever opened the channel, it was not this. */
    @Test
    fun relay_aFireRefusedLate_isNotCalledFired() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        val test = testFire(bs, 3, backgroundScope)
        test.open()
        assertEquals(Verdict.FIRED, fireOver(test, bs, fw, PyroContinuity.PRESENT, PyroContinuity.OPEN))
        fw.emitFileOpsFrame(byteArrayOf(0xCE.toByte(), 36, 3, 4))
        runCurrent()
        assertEquals("Fire refused — the command waited too long", test.state.value.error)
        assertEquals(Verdict.MAYBE_OPEN_BEFORE, test.verdict(bs.pyroContinuity(3)))
    }

    /** T-0 right after a gap in the frames: the app's own freshness lags by up to 2 s. */
    @Test
    fun relay_theReadingAtTheFireIsTheLastFrames() = runTest {
        val (bs, fw) = baseStation()
        val present = ch3(PyroContinuity.PRESENT)
        fw.relay(1)
        runCurrent()
        val test = testFire(bs, 3, backgroundScope)
        test.open()
        test.fire()
        relaying(fw, 5_000, 1, h = present)
        advanceTimeBy(4_500)
        fw.relay(1, extra = "\"h\":$present")
        advanceTimeBy(400)
        runCurrent()
        assertEquals(PyroContinuity.NO_DATA, bs.pyroContinuity(3))
        assertTrue(bs.pyroCommandPathReady())
        advanceTimeBy(200)
        runCurrent()
        assertEquals(Phase.AFTER_FIRE, test.state.value.phase)
        assertEquals(PyroContinuity.PRESENT, test.state.value.continuityAtFire)
    }

    /** The rocket refuses this one, and over the radio it cannot say so. */
    @Test
    fun relay_launchedDuringTheCountdown_sendsNoFire() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        val test = testFire(bs, 1, backgroundScope)
        test.open()
        test.fire()
        relaying(fw, 9_000, 1)
        repeat(3) {
            fw.emitTelemetryJson("""{"rid":1,"run":"Rocket 1","st":"INFLIGHT"}""")
            advanceTimeBy(500); runCurrent()
        }
        assertTrue(fw.framesStartingWith(50).none { it.getOrNull(2) == 36 })
        assertEquals("The rocket is in flight — no fire command sent", test.state.value.error)
    }

    /**
     * The page was opened for rocket 1, and the base station follows rocket 2
     * by now: nothing is sent to that one, not even the reading that the screen
     * takes when it opens.
     */
    @Test
    fun relay_aTestOfARocketNoLongerFollowed_sendsNothing() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        fw.relay(2)
        runCurrent()
        val test = testFire(bs, 3, backgroundScope)
        bs.setFocusRocket(2)
        runCurrent()
        test.open()
        test.fire()
        relaying(fw, 12_000, 1, 2)
        assertEquals(Phase.IDLE, test.state.value.phase)
        assertTrue(fw.framesStartingWith(50).isEmpty(), "${fw.framesStartingWith(50)}")
    }

    /**
     * Between the frames of a rocket that spaces them out on the pad FIRE stays
     * on, as the dashboard says that it is heard; the fire itself takes a frame
     * of the last 3 s.
     */
    @Test
    fun relay_aPacedRocket_isHeardBetweenItsFrames() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1, extra = "\"lrg\":14")   // India
        runCurrent()
        val gap = bs.remoteRockets.value.single().padGapMs(bs.rocketConfig.value)
        assertTrue(gap > 10_000, "$gap")
        val test = testFire(bs, 1, backgroundScope)
        test.fire()
        advanceTimeBy(5_000); runCurrent()
        assertNull(bs.block())
        assertEquals(PyroTestText.TOO_LONG_AGO, bs.pyroNoFireText(1))
        advanceTimeBy(5_100); runCurrent()
        assertTrue(fw.framesStartingWith(50).none { it.getOrNull(2) == 36 })
        assertEquals(Phase.DONE, test.state.value.phase)
        assertEquals(PyroTestText.TOO_LONG_AGO, test.state.value.error)
    }

    // ── The clip (#1673) ─────────────────────────────────────────────────

    /** A camera that records when told to and ends a clip when the test says so. */
    private class FakeRecorder(private val available: Boolean = true) : PyroTestRecorder {
        var starts = 0
        var stops = 0
        val ends = mutableListOf<(RecordingEnd) -> Unit>()

        override fun start(onEnd: (RecordingEnd) -> Unit): Boolean {
            if (!available) return false
            starts++
            ends += onEnd
            return true
        }

        override fun stop() {
            stops++
        }

        /** End the clip started last. */
        fun end(e: RecordingEnd) = ends.last()(e)
    }

    @Test
    fun video_recordsFromTMinus5_toTheEndOfTheWindow_andReportsTheSave() = runTest {
        val (session, fw) = directRocket()
        val cam = FakeRecorder()
        val test = testFire(session, 2, backgroundScope, cam)
        test.open()
        test.fire()
        reporting(fw, 4_500)
        assertEquals(0, cam.starts, "no clip before T-5")
        assertEquals(Video.NONE, test.state.value.video)
        reporting(fw, 600)
        assertEquals(1, cam.starts, "the clip starts at T-5, with the logging")
        assertEquals(Video.RECORDING, test.state.value.video)

        reporting(fw, 5_000)
        assertEquals(listOf(listOf(36, 2)), fw.framesStartingWith(36))
        assertEquals(0, cam.stops, "still recording through the post-fire window")

        reporting(fw, 5_000)
        assertEquals(1, cam.stops, "stopped at T+5")
        assertEquals(Phase.DONE, test.state.value.phase)
        assertEquals(Video.SAVING, test.state.value.video)

        cam.end(RecordingEnd.Saved("TinkerRocket_pyro_CH2.mp4"))
        runCurrent()
        assertEquals(Video.SAVED, test.state.value.video)
        assertEquals("TinkerRocket_pyro_CH2.mp4", test.state.value.videoName)
    }

    @Test
    fun noCamera_theTestRunsAndFiresWithoutVideo() = runTest {
        for (cam in listOf(null, FakeRecorder(available = false))) {
            val (session, fw) = directRocket()
            val test = testFire(session, 1, backgroundScope, cam)
            test.open()
            test.fire()
            reporting(fw, 5_100)
            assertEquals(Video.NOT_RECORDED, test.state.value.video)
            reporting(fw, 10_000)
            assertEquals(listOf(listOf(36, 1)), fw.framesStartingWith(36), "fired with no camera")
            assertEquals(Phase.DONE, test.state.value.phase)
            assertEquals(Video.NOT_RECORDED, test.state.value.video)
            assertEquals(0, cam?.stops ?: 0)
        }
    }

    @Test
    fun aClipLostBeforeTZero_endsTheRunWithNoFire_andStopsTheLogItStarted() = runTest {
        val (session, fw) = directRocket()
        val cam = FakeRecorder()
        val test = testFire(session, 3, backgroundScope, cam)
        test.open()
        test.fire()
        reporting(fw, 6_100)
        cam.end(RecordingEnd.Failed("Camera closed"))
        runCurrent()

        val s = test.state.value
        assertEquals(Phase.DONE, s.phase)
        assertEquals(false, s.fired)
        assertEquals("Video recording failed — no fire command sent", s.error)
        assertEquals(Video.FAILED, s.video)
        assertEquals("Camera closed", s.videoError)
        assertEquals(listOf(listOf(23, 1), listOf(23, 0)), fw.framesStartingWith(23))
        reporting(fw, 10_000)
        assertTrue(fw.framesStartingWith(36).isEmpty(), "the countdown did not go on to T-0")
    }

    @Test
    fun aClipLostAfterTheFire_letsTheWindowFinish_logStopAndReTestIncluded() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        val cam = FakeRecorder()
        val test = testFire(bs, 3, backgroundScope, cam)
        test.open()
        test.fire()
        relaying(fw, 12_100, 1)
        assertEquals(Phase.AFTER_FIRE, test.state.value.phase)
        cam.end(RecordingEnd.Failed("Storage full"))
        runCurrent()
        assertEquals(Phase.AFTER_FIRE, test.state.value.phase, "the window keeps running")
        assertEquals(Video.FAILED, test.state.value.video)

        relaying(fw, 3_000, 1)
        assertEquals(Phase.DONE, test.state.value.phase)
        assertEquals(0, cam.stops, "nothing left to stop")
        assertEquals(Video.FAILED, test.state.value.video, "the window's end does not hide the loss")
        assertEquals(
            listOf(listOf(50, 1, 23, 0), listOf(50, 1, 35, 3)),
            fw.framesStartingWith(50).takeLast(2),
            "the log stop and the stand-back re-test still go out",
        )
    }

    @Test
    fun safe_stopsTheClip_andItsSaveIsStillReported() = runTest {
        val (session, fw) = directRocket()
        val cam = FakeRecorder()
        val test = testFire(session, 1, backgroundScope, cam)
        test.open()
        test.fire()
        reporting(fw, 7_100)
        test.safe()
        assertEquals(1, cam.stops)
        assertEquals(Phase.IDLE, test.state.value.phase)
        assertEquals(Video.SAVING, test.state.value.video)
        cam.end(RecordingEnd.Saved("partial.mp4"))
        runCurrent()
        assertEquals(Video.SAVED, test.state.value.video, "SAFE keeps the part recorded, as on iOS")
        assertTrue(fw.framesStartingWith(36).isEmpty())
    }

    @Test
    fun aClipFromAnEarlierRun_doesNotReportIntoTheNext() = runTest {
        val (session, fw) = directRocket()
        val cam = FakeRecorder()
        val test = testFire(session, 1, backgroundScope, cam)
        test.open()
        test.fire()
        reporting(fw, 6_100)
        test.safe()
        val firstEnd = cam.ends.last()
        test.fire()
        reporting(fw, 5_100)
        assertEquals(2, cam.starts)
        assertEquals(Video.RECORDING, test.state.value.video)

        firstEnd(RecordingEnd.Failed("late"))
        runCurrent()
        assertEquals(Phase.COUNTDOWN, test.state.value.phase, "the first run's loss does not end this one")
        assertEquals(Video.RECORDING, test.state.value.video)
    }

    @Test
    fun aT0Abort_andLeavingTheScreen_stopTheClip() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        val cam = FakeRecorder()
        val test = testFire(bs, 1, backgroundScope, cam)
        test.open()
        test.fire()
        advanceTimeBy(10_100); runCurrent()   // the rocket stopped transmitting
        assertEquals("The base station does not hear this rocket now — no fire command sent", test.state.value.error)
        assertEquals(1, cam.stops, "the T-0 abort stops the clip")
        assertEquals(Video.SAVING, test.state.value.video)

        val (session, _) = directRocket()
        val cam2 = FakeRecorder()
        val test2 = testFire(session, 2, backgroundScope, cam2)
        test2.open()
        test2.fire()
        advanceTimeBy(6_100); runCurrent()
        test2.close()
        assertEquals(1, cam2.stops, "closing the screen stops the clip")
    }

    private companion object {
        const val RAIL_ON = 0x10
        const val LOGGING = 0x40
    }
}
