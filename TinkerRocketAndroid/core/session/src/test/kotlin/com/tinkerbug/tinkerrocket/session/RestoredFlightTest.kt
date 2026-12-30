package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.session.RestoredFlight.Answer
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull

/**
 * The order that ends a flight the board took up again (69), and its answers
 * (0xCF; #2157 T03-S8).  The words are PadWarningCasesTest's.  iOS twin:
 * `PadWarningCasesTests.testTheAnswerToTheEndOfARestoredFlight`.
 */
class RestoredFlightTest {

    private fun TestScope.answer(fw: FakeFirmware, vararg frame: Int) {
        fw.emitFileOpsFrame(byteArrayOf(0xCF.toByte(), *frame.map { it.toByte() }.toByteArray()))
        runCurrent()
    }

    @Test
    fun theButtonAsksOnce_theAnswersFollow_andSilenceIsSaid() = runTest {
        val fw = FakeFirmware(backgroundScope)
        val session = DeviceSession(
            scope = backgroundScope, transport = fw, connectedDeviceName = "TR-R-Test", clock = { currentTime },
        )
        session.start()
        advanceTimeBy(1_100)
        runCurrent()
        assertNull(session.restoredFlightAnswer.value)

        session.endRestoredFlight()
        runCurrent()
        assertEquals(1, fw.commandFrames.count { it[0].toInt() == BleCommandId.END_RESTORED_FLIGHT })
        assertEquals(Answer.Asked, session.restoredFlightAnswer.value)
        answer(fw, 69, 0)
        assertEquals(Answer.Board(0), session.restoredFlightAnswer.value)
        answer(fw, 69, 4)
        advanceTimeBy(RestoredFlight.WAIT_MS + 1)
        assertEquals(Answer.Board(4), session.restoredFlightAnswer.value, "answered: the wait changes nothing")

        // Asked again right before the end of the first wait: only its own counts.
        session.endRestoredFlight()
        advanceTimeBy(RestoredFlight.WAIT_MS - 1_000)
        session.endRestoredFlight()
        advanceTimeBy(2_000)
        assertEquals(Answer.Asked, session.restoredFlightAnswer.value, "the wait of the order before")
        advanceTimeBy(RestoredFlight.WAIT_MS)
        assertEquals(Answer.Silent, session.restoredFlightAnswer.value)
        answer(fw, 69)
        assertEquals(Answer.Silent, session.restoredFlightAnswer.value, "a cut frame")
        answer(fw, 69, 3)
        assertNull(session.restoredFlightAnswer.value)
    }
}
