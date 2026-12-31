package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.FileInfo
import kotlinx.coroutines.async
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * Getting the base station's log of a rocket's flight (#2210), against a
 * stand-in base station: one page of its list at a time, the log picked from
 * it and downloaded, and no long wait for a base station that says nothing.
 * iOS twin: JointDownloadFlowTests, whose screen cases are the app's
 * JointDownloadScreenTest here.
 */
class BaseLogFetchTest {

    private companion object {
        const val FLIGHT = "flight_20261230_101500.bin"
        const val LOG = "lora_20261230_100000.bin"
    }

    private class Harness(val session: DeviceSession, val fw: FakeFirmware) {
        /** The pages of its list the base station was asked for. */
        val pagesAskedFor: List<Int> get() = fw.commandFrames.filter { it[0].toInt() == 2 }.map { it[1].toInt() }

        /** The names the base station was asked to send. */
        val logsAskedFor: List<String>
            get() = fw.commandFrames.filter { it[0].toInt() == 4 }.map { String(it, 1, it.size - 1, Charsets.UTF_8) }
    }

    private fun TestScope.baseStation(configure: FakeFirmware.() -> Unit = {}): Harness {
        val fw = FakeFirmware(backgroundScope).apply(configure)
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-B-Test",
            initialDeviceType = BleDeviceType.BASE_STATION,
            clock = { currentTime },
        )
        session.start()
        runCurrent()
        return Harness(session, fw)
    }

    private fun log(name: String, size: Int = 900) = FakeFirmware.FakeFile(name, ByteArray(size) { (it * 7).toByte() })

    /** The fetch, with a download that keeps nothing: whether the file came whole is all it says. */
    private suspend fun fetch(
        h: Harness, flight: String = FLIGHT, isSaved: (FileInfo) -> Boolean = { false },
    ): JointDownload.Outcome =
        BaseLogFetch.get(flight, h.session, isSaved) { h.session.downloadFile(it.name) is DownloadResult.Success }

    // ── One page of the list ────────────────────────────────────────────

    /** [DeviceSession.files] says nothing of a page that has what the one before it had. */
    @Test
    fun aPageIsGiven_alsoWhenItIsTheSameAsTheOneBefore() {
        runTest {
            val h = baseStation { deviceFiles += log(LOG) }
            assertEquals(listOf(LOG), h.session.fileListPage(0)?.map { it.name })
            val taken = h.session.fileListsTakenIn.value
            val began = currentTime

            assertEquals(listOf(LOG), h.session.fileListPage(0)?.map { it.name })
            assertEquals(taken + 1, h.session.fileListsTakenIn.value)
            assertEquals(DeviceSession.FILE_LIST_READ_DELAY_MS, currentTime - began, "as soon as it is read")
            assertEquals(listOf(0, 0), h.pagesAskedFor)
        }
    }

    @Test
    fun aBoardThatDoesNotAnswer_givesNoPage_afterFiveSeconds() {
        runTest {
            val h = baseStation { answersCommands = false }
            val began = currentTime
            assertNull(h.session.fileListPage(0))
            assertEquals(5_000, currentTime - began)
            assertEquals(listOf(0), h.pagesAskedFor)
        }
    }

    /** An empty list is an answer too. */
    @Test
    fun anEmptyPage_isAPage() {
        runTest {
            val h = baseStation()
            assertEquals(emptyList(), h.session.fileListPage(0))
        }
    }

    // ── The fetch ───────────────────────────────────────────────────────

    /** The list is asked for, and the log picked from it and downloaded. */
    @Test
    fun theLogIsPickedFromTheListAndDownloaded() {
        runTest {
            val h = baseStation {
                deviceFiles += log("lora_20261230_113000.bin")
                deviceFiles += log(LOG, size = 878)
            }
            assertEquals(JointDownload.Outcome.DOWNLOADED, fetch(h))
            assertEquals(listOf(0), h.pagesAskedFor)
            assertEquals(listOf(LOG), h.logsAskedFor)
            val commands = h.fw.commandFrames.map { it[0].toInt() }
            assertTrue(commands.indexOf(2) < commands.indexOf(4), "the list first")
        }
    }

    /** One this phone has already is not downloaded again. */
    @Test
    fun aLogThisPhoneHas_isLeftWhereItIs() {
        runTest {
            val h = baseStation { deviceFiles += log(LOG, size = 878) }
            assertEquals(JointDownload.Outcome.SAVED, fetch(h) { it.name == LOG && it.size == 878L })
            assertEquals(emptyList(), h.logsAskedFor)
        }
    }

    /** Nothing old enough on the first page: the next one is asked for. */
    @Test
    fun theNextPageIsAskedFor_andTheFirstAgainAfterwards() {
        runTest {
            val h = baseStation {
                // A full page of later logs, as the base station serves it.
                repeat(5) { deviceFiles += log("lora_20261230_1${it}3000.bin") }
                deviceFiles += log("lora_20261229_120000.bin")
            }
            assertEquals(JointDownload.Outcome.NO_LOG, fetch(h))
            assertEquals(emptyList(), h.logsAskedFor)
            runCurrent()
            assertEquals(listOf(0, 1, 0), h.pagesAskedFor, "the base station's own screen starts at page 1")
            advanceTimeBy(DeviceSession.FILE_LIST_READ_DELAY_MS)
            runCurrent()
            assertEquals(0, h.session.currentPage.value)
            assertEquals(5, h.session.files.value.size)
        }
    }

    /** The log is on a later page. */
    @Test
    fun theLogOnTheSecondPage_isDownloaded() {
        runTest {
            val h = baseStation {
                repeat(5) { deviceFiles += log("lora_20261230_1${it}3000.bin") }
                deviceFiles += log(LOG, size = 878)
            }
            assertEquals(JointDownload.Outcome.DOWNLOADED, fetch(h))
            assertEquals(listOf(LOG), h.logsAskedFor)
            runCurrent()
            assertEquals(listOf(0, 1, 0), h.pagesAskedFor)
        }
    }

    /** A base station with page after page of later logs is not read to its end. */
    @Test
    fun noMoreThanEightPagesAreAskedFor() {
        runTest {
            val h = baseStation {
                // The day after the flight, a minute apart.
                repeat(60) { deviceFiles += log("lora_20261231_01${it.toString().padStart(2, '0')}00.bin") }
            }
            assertEquals(JointDownload.Outcome.NO_LOG, fetch(h))
            runCurrent()
            assertEquals((0 until BaseLogFetch.MAX_PAGES).toList() + 0, h.pagesAskedFor)
        }
    }

    /** A base station that says nothing does not hold the flight up for long. */
    @Test
    fun aBaseStationThatDoesNotAnswer_holdsTheFlightUpForFiveSecondsOnly() {
        runTest {
            val h = baseStation { answersCommands = false }
            val began = currentTime
            assertEquals(JointDownload.Outcome.FAILED, fetch(h))
            assertEquals(5_000, currentTime - began)

            // A list that comes after all starts nothing.
            h.fw.emitFileOpsFrame("""[{"name":"$LOG","size":878}]""".encodeToByteArray())
            runCurrent()
            assertEquals(listOf(LOG), h.session.files.value.map { it.name })
            assertEquals(emptyList(), h.logsAskedFor)
        }
    }

    @Test
    fun aFlightWithNoTime_isNotLookedFor() {
        runTest {
            val h = baseStation { deviceFiles += log(LOG) }
            assertEquals(JointDownload.Outcome.CANNOT_TELL, fetch(h, flight = "flight_12.bin"))
            assertEquals(emptyList(), h.pagesAskedFor, "nothing to look for")
        }
    }

    @Test
    fun aBusyBaseStation_isNotAsked() {
        runTest {
            val h = baseStation {
                deviceFiles += log(LOG)
                deviceFiles += log("lora_20261229_090000.bin")
                // Its first piece comes, and no more for now.
                downloadScript = FakeFirmware.DownloadScript(chunkSize = 100, interChunkDelayMs = 1_000)
            }
            assertEquals(listOf(LOG, "lora_20261229_090000.bin"), h.session.fileListPage(0)?.map { it.name })
            val other = async { h.session.downloadFile("lora_20261229_090000.bin") }
            runCurrent()
            assertTrue(h.session.isBusyWithFile)

            val began = currentTime
            assertEquals(JointDownload.Outcome.FAILED, fetch(h))
            assertEquals(began, currentTime, "at once")
            assertEquals(listOf(0), h.pagesAskedFor, "only the list from before")
            assertTrue(other.await() is DownloadResult.Success, "the file on its way comes whole")
        }
    }

    /** A link to the base station that drops while its log comes. */
    @Test
    fun aDroppedBaseStation_letsTheFlightGoOn() {
        runTest {
            val h = baseStation {
                deviceFiles += log(LOG, size = 878)
                downloadScript = FakeFirmware.DownloadScript(chunkSize = 100, stallAfterChunks = 1)
            }
            val outcome = async { fetch(h) }
            advanceTimeBy(DeviceSession.FILE_LIST_READ_DELAY_MS)
            runCurrent()
            assertEquals(listOf(LOG), h.logsAskedFor)
            assertFalse(outcome.isCompleted, "its log is on its way")

            val dropped = currentTime
            h.fw.fireDisconnect()
            runCurrent()
            assertEquals(JointDownload.Outcome.FAILED, outcome.await())
            assertEquals(dropped, currentTime, "with the link, not a wait later")
        }
    }

    @Test
    fun aBaseStationThatIsNotConnected_isNotAsked() {
        runTest {
            val h = baseStation { deviceFiles += log(LOG) }
            h.fw.fireDisconnect()
            runCurrent()
            assertFalse(h.session.isConnected.value)
            val asked = h.fw.commandFrames.size

            assertEquals(JointDownload.Outcome.FAILED, fetch(h))
            assertEquals(asked, h.fw.commandFrames.size)
        }
    }
}
