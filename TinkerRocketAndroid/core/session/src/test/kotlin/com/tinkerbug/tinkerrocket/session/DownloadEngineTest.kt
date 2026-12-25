package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.async
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * DeviceSession download engine vs the scripted [FakeFirmware] chunk server —
 * pins the EXACT iOS `handleFileChunk` semantics: append-in-ARRIVAL-order,
 * the 3 s stall timer, EOF|ABORT (#526), duplicate-EOF tolerance, and the
 * legacy no-EOF stall-complete path.
 */
class DownloadEngineTest {

    private class Harness(val session: DeviceSession, val fw: FakeFirmware)

    private fun TestScope.startedSession(configure: FakeFirmware.() -> Unit = {}): Harness {
        val fw = FakeFirmware(backgroundScope).apply(configure)
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-R-Test",
            initialDeviceType = BleDeviceType.ROCKET,
            clock = { currentTime },
        )
        session.start()
        runCurrent()
        return Harness(session, fw)
    }

    /** Load page 0 so the session knows the expected file size. */
    private fun TestScope.loadFileList(h: Harness) {
        h.session.requestFileList(0)
        advanceTimeBy(500)
        runCurrent()
    }

    private fun payload(n: Int): ByteArray = ByteArray(n) { (it * 31 + 7).toByte() }

    // ── Happy path ───────────────────────────────────────────────────────

    @Test
    fun happyPath_assemblesAllBytes_progressReachesOne() = runTest {
        val bytes = payload(1234)
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", bytes)
            downloadScript = FakeFirmware.DownloadScript(chunkSize = 500)
        }
        loadFileList(h)

        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        val success = assertIs<DownloadResult.Success>(result.await())
        assertContentEquals(bytes, success.bytes)
        assertEquals(1.0, h.session.downloadState.value.progress)
        assertFalse(h.session.downloadState.value.active)
        assertTrue(h.fw.ops.contains("write:COMMAND:4"))
    }

    // ── Stall timer ──────────────────────────────────────────────────────

    @Test
    fun stall_firesAtExactlyThreeSeconds_shortfallIsIncomplete() = runTest {
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", payload(300))
            // One 100-byte chunk arrives, then the transfer wedges forever.
            downloadScript = FakeFirmware.DownloadScript(chunkSize = 100, stallAfterChunks = 1)
        }
        loadFileList(h)

        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()   // chunk 0 arrives; stall timer armed
        assertTrue(h.session.downloadState.value.active)

        advanceTimeBy(2999)
        runCurrent()
        assertFalse(result.isCompleted)   // 2.999 s: not yet

        advanceTimeBy(1)
        runCurrent()                      // exactly 3.000 s after the last chunk
        assertEquals(DownloadResult.Incomplete, result.await())
        assertFalse(h.session.downloadState.value.active)
    }

    @Test
    fun stall_withUnknownExpectedSize_completesWithWhatArrived() = runTest {
        val bytes = payload(300)
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", bytes)
            downloadScript = FakeFirmware.DownloadScript(chunkSize = 100, stallAfterChunks = 2)
        }
        // NO file-list load → expectedSize 0 → the stall cannot detect the
        // shortfall and completes with the 200 bytes that arrived (iOS
        // parity: the stall-shortfall check needs a known expected size).
        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        advanceTimeBy(3000)
        runCurrent()
        val success = assertIs<DownloadResult.Success>(result.await())
        assertContentEquals(bytes.copyOfRange(0, 200), success.bytes)
    }

    /** The board took the request and sends nothing.  That is not an empty file, listed or not. */
    @Test
    fun aDownloadThatNeverStarts_isGivenUp() = runTest {
        for (listed in listOf(true, false)) {
            val h = startedSession {
                deviceFiles += FakeFirmware.FakeFile("flight_1.bin", payload(300))
                downloadScript = FakeFirmware.DownloadScript(stallAfterChunks = 0)
            }
            if (listed) loadFileList(h)
            val result = async { h.session.downloadFile("flight_1.bin") }
            runCurrent()
            advanceTimeBy(29_999)
            runCurrent()
            assertFalse(result.isCompleted)
            advanceTimeBy(1)
            runCurrent()
            assertTrue(result.isCompleted)
            assertEquals(DownloadResult.Incomplete, result.await())
            assertFalse(h.session.downloadState.value.active)
        }
    }

    @Test
    fun legacyNoEof_stallIsTheCompletionPath() = runTest {
        val bytes = payload(250)
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", bytes)
            downloadScript = FakeFirmware.DownloadScript(chunkSize = 100, legacyNoEof = true)
        }
        loadFileList(h)

        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()   // all 3 chunks arrive, no EOF flag anywhere
        assertFalse(result.isCompleted)

        advanceTimeBy(2999)
        runCurrent()
        assertFalse(result.isCompleted)
        advanceTimeBy(1)
        runCurrent()
        // Full byte count → the stall completes the download (legacy path).
        val success = assertIs<DownloadResult.Success>(result.await())
        assertContentEquals(bytes, success.bytes)
    }

    // ── Short of the listing, ended by the device ────────────────────────

    /**
     * Out-computer firmware before the byte-exact stream listed a file's
     * stored size but left out stored bytes outside whole log frames, then
     * ended the transfer with a correct EOF (the V5 nose cone, 2026-10-24:
     * 6,901,811 listed, 6,901,781 sent). The device sent exactly what arrived,
     * so the file is kept — and the result says it is short.
     */
    @Test
    fun eofConfirmedShortOfListing_isKeptAndSaysSo() = runTest {
        val sent = payload(270)
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", sent, reportedSize = 300)
            downloadScript = FakeFirmware.DownloadScript(chunkSize = 100)
        }
        loadFileList(h)

        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        val success = assertIs<DownloadResult.Success>(result.await())
        assertContentEquals(sent, success.bytes)
        assertEquals(300, success.listedSize)
        assertTrue(success.isShortOfListing)
        assertFalse(h.session.downloadState.value.active)
    }

    /** The same shortfall with no EOF (the transfer just went quiet) still fails. */
    @Test
    fun stallShortOfListing_isStillIncomplete() = runTest {
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", payload(270), reportedSize = 300)
            downloadScript = FakeFirmware.DownloadScript(chunkSize = 100, legacyNoEof = true)
        }
        loadFileList(h)

        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        advanceTimeBy(3000)
        runCurrent()
        assertEquals(DownloadResult.Incomplete, result.await())
    }

    @Test
    fun fullDownload_isNotShortOfListing() = runTest {
        val bytes = payload(300)
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", bytes)
            downloadScript = FakeFirmware.DownloadScript(chunkSize = 100)
        }
        loadFileList(h)

        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        val success = assertIs<DownloadResult.Success>(result.await())
        assertFalse(success.isShortOfListing)
    }

    // ── EOF / ABORT flags ────────────────────────────────────────────────

    @Test
    fun duplicateEof_isIgnored_andSessionStaysUsable() = runTest {
        val bytes = payload(300)
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", bytes)
            downloadScript = FakeFirmware.DownloadScript(chunkSize = 100, duplicateEof = true)
        }
        loadFileList(h)

        val first = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()   // chunks + EOF + the duplicate EOF all delivered
        val success = assertIs<DownloadResult.Success>(first.await())
        assertContentEquals(bytes, success.bytes)
        assertFalse(h.session.downloadState.value.active)

        // The stray EOF did not corrupt anything — a second download works.
        val second = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        assertContentEquals(bytes, assertIs<DownloadResult.Success>(second.await()).bytes)
    }

    @Test
    fun abort_discardsPartialBytes() = runTest {
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", payload(300))
            downloadScript = FakeFirmware.DownloadScript(chunkSize = 100, abortAfterChunks = 1)
        }
        loadFileList(h)

        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()   // one data chunk, then EOF|ABORT (#526)
        assertEquals(DownloadResult.Aborted, result.await())
        assertFalse(h.session.downloadState.value.active)
    }

    // ── Offset-checked reassembly (#854/#832) ────────────────────────────
    //
    // These two used to be "iOS bug-compat pins", asserting that a dropped
    // chunk still succeeded with spliced data and that the offset field was
    // ignored entirely.  iOS fixed that in #832 and Android follows here: the
    // offset IS the position the data belongs at, so a gap is detectable for
    // free, and the EOF frame carries the device's own bytes_sent.  Both
    // tests now assert the corrected contract.

    @Test
    fun droppedChunkThenEof_isIncompleteNotTruncatedSuccess() = runTest {
        val bytes = payload(300)
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", bytes)
            downloadScript = FakeFirmware.DownloadScript(chunkSize = 100, dropChunkIndex = 1)
        }
        loadFileList(h)

        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        // Chunk 1 never arrives, so chunk 2 shows up at offset 200 while only
        // 100 bytes are buffered. That gap must fail the download rather than
        // splice chunks 0 and 2 together and call it a flight log.
        assertIs<DownloadResult.Incomplete>(result.await())
    }

    @Test
    fun scrambledOffsetFields_areRejected() = runTest {
        val bytes = payload(450)
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", bytes)
            // Every chunk claims offset 0 — which is now a detectable lie.
            downloadScript = FakeFirmware.DownloadScript(chunkSize = 100, scrambleOffsets = true)
        }
        loadFileList(h)

        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        assertIs<DownloadResult.Incomplete>(result.await())
    }

    // ── Malformed frames ─────────────────────────────────────────────────

    @Test
    fun malformedFrames_shortIgnored_lyingLengthSkippedButResetsTimer() = runTest {
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", payload(300))
            // The firmware sends nothing on its own — frames are manual below.
            downloadScript = FakeFirmware.DownloadScript(stallAfterChunks = 0)
        }
        // (No file list → expectedSize 0, so the final stall would complete.)
        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()

        // A short (<7 B) frame is ignored entirely — it does NOT arm the
        // stall timer: the board still has 30 s for the first piece.
        h.fw.emitFileTransferFrame(byteArrayOf(1, 2, 3))
        runCurrent()
        advanceTimeBy(10_000)
        runCurrent()
        assertFalse(result.isCompleted)

        // A valid 10-byte chunk lands and arms the timer.
        val good = ByteArray(10) { it.toByte() }
        h.fw.emitFileTransferFrame(h.fw.chunkFrame(0, good, 0))
        runCurrent()
        advanceTimeBy(2000)
        runCurrent()

        // Zero-length EOF completes with the good chunk's bytes.
        h.fw.emitFileTransferFrame(h.fw.chunkFrame(10, ByteArray(0), FakeFirmware.FLAG_EOF))
        runCurrent()
        assertContentEquals(good, assertIs<DownloadResult.Success>(result.await()).bytes)
    }

    /**
     * #854/#832: a frame whose length field LIES (claims 50, carries 10) used
     * to be skipped in silence while the stall timer reset, so the transfer
     * carried on around a hole. Its declared offset is the correct next
     * position, so those 40 bytes were genuinely lost in transit — the file is
     * short, and saying so beats saving it and calling it a flight log.
     */
    @Test
    fun lyingLengthFrame_failsTheDownload() = runTest {
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", payload(300))
            downloadScript = FakeFirmware.DownloadScript(stallAfterChunks = 0)
        }
        val result = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()

        val good = ByteArray(10) { it.toByte() }
        h.fw.emitFileTransferFrame(h.fw.chunkFrame(0, good, 0))
        runCurrent()

        val liar = h.fw.chunkFrame(10, good, 0).also { it[4] = 50 }
        h.fw.emitFileTransferFrame(liar)
        runCurrent()

        assertIs<DownloadResult.Incomplete>(result.await())
    }

    // ── Concurrency / connection failures ────────────────────────────────

    @Test
    fun secondConcurrentDownload_isBusy() = runTest {
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_1.bin", payload(300))
            downloadScript = FakeFirmware.DownloadScript(stallAfterChunks = 0)
        }
        val first = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        val second = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        assertEquals(DownloadResult.Busy, second.await())
        assertFalse(first.isCompleted)

        // The wedged first download fails typed on disconnect.
        h.fw.fireDisconnect()
        runCurrent()
        assertEquals(DownloadResult.Disconnected, first.await())
        assertFalse(h.session.downloadState.value.active)
    }

    /**
     * No command stops a board that sends a file, so one given up goes on
     * coming.  Another request would wait until its end, and what comes until
     * then would be taken for its answer.
     */
    @Test
    fun whileAFileGivenUpStillComes_noOtherIsAskedFor() = runTest {
        val h = startedSession { answersCommands = false }
        fun piece(offset: Long, flags: Int = 0) {
            h.fw.emitFileTransferFrame(h.fw.chunkFrame(offset, payload(100), flags))
            runCurrent()
        }
        val first = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        assertTrue(h.session.sendsFile.value)
        piece(0)
        piece(200)
        assertEquals(DownloadResult.Incomplete, first.await())
        assertTrue(h.session.sendsFile.value)

        advanceTimeBy(60_000)
        piece(300)
        assertEquals(DownloadResult.Busy, h.session.downloadFile("flight_1.bin"))
        piece(400, FakeFirmware.FLAG_EOF)
        assertFalse(h.session.sendsFile.value)
        val second = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        assertEquals(2, h.fw.commandFrames.count { it[0].toInt() == 4 })
        piece(0, FakeFirmware.FLAG_EOF)
        assertIs<DownloadResult.Success>(second.await())
        assertFalse(h.session.sendsFile.value)
    }

    /**
     * The last piece can be lost, too, and older firmware marks none.  A
     * rocket's out computer sends its telemetry between two files as well, so
     * one frame of it is no sign of the end.
     */
    @Test
    fun twoTelemetryFramesInARow_sayThatNoFileComesAnyMore() = runTest {
        val h = startedSession { answersCommands = false }
        fun piece(offset: Long) {
            h.fw.emitFileTransferFrame(h.fw.chunkFrame(offset, payload(100), 0))
            runCurrent()
        }
        fun telemetry() {
            h.fw.emitTelemetry()
            runCurrent()
        }
        val download = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        piece(100)
        assertEquals(DownloadResult.Incomplete, download.await())
        telemetry()
        piece(0)
        telemetry()
        assertTrue(h.session.sendsFile.value)
        telemetry()
        assertFalse(h.session.sendsFile.value)

        // One that nobody asked for: only its acknowledgement was lost.
        piece(0)
        assertTrue(h.session.sendsFile.value)
        h.fw.fireDisconnect()
        runCurrent()
        assertFalse(h.session.sendsFile.value)
    }

    /**
     * A slider sends the servo test's angles many times a second.  They would
     * fill the memory of a board that reads nothing, and the stop after them
     * would be dropped.
     */
    @Test
    fun theServoTestSendsNoAngles_toABoardThatSendsAFile() = runTest {
        val h = startedSession { answersCommands = false }
        fun sent(command: Int) = h.fw.commandFrames.count { it[0].toInt() == command }
        fun slide() {
            repeat(240) { h.session.sendServoTest(listOf(it / 4.0, 0.0, 0.0, 0.0)) }
            runCurrent()
        }
        h.fw.emitTelemetry()
        runCurrent()
        slide()
        assertEquals(240, sent(24))

        val download = async { h.session.downloadFile("flight_1.bin") }
        runCurrent()
        slide()
        h.fw.emitFileTransferFrame(h.fw.chunkFrame(100, payload(100), 0))
        runCurrent()
        assertEquals(DownloadResult.Incomplete, download.await())
        slide()
        assertEquals(DeviceSession.SENDS_FILE_TEXT, h.session.servoTestHold.value)
        h.session.sendBareCommand(25)
        runCurrent()
        assertEquals(listOf(240, 1), listOf(24, 25).map(::sent))

        h.fw.emitFileTransferFrame(h.fw.chunkFrame(200, payload(100), FakeFirmware.FLAG_EOF))
        runCurrent()
        assertNull(h.session.servoTestHold.value)
        slide()
        assertEquals(480, sent(24))
    }

    /** It reads nothing, whatever it is busy with. */
    @Test
    fun theServoTestSendsNoAngles_toASilentBoard() = runTest {
        val h = startedSession { answersCommands = false }
        fun sent(): Int {
            h.session.sendServoTest(listOf(10.0, 0.0, 0.0, 0.0))
            runCurrent()
            return h.fw.commandFrames.count { it[0].toInt() == 24 }
        }
        assertEquals(0, sent())
        assertEquals(DeviceSession.SILENT_TEXT, h.session.servoTestHold.value)
        h.fw.emitTelemetry()
        runCurrent()
        assertNull(h.session.servoTestHold.value)
        assertEquals(1, sent())

        advanceTimeBy(3_000)
        assertEquals(2, sent())
        advanceTimeBy(1)
        assertEquals(2, sent())
        assertEquals(DeviceSession.SILENT_TEXT, h.session.servoTestHold.value)
        h.fw.emitTelemetry()
        runCurrent()
        assertEquals(3, sent())
    }

    @Test
    fun downloadBeforeConnect_isNotConnected() = runTest {
        val fw = FakeFirmware(backgroundScope)
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-R-Test",
            clock = { currentTime },
        )
        // start() not driven — the session never connected.
        assertEquals(DownloadResult.NotConnected, session.downloadFile("flight_1.bin"))
    }
}
