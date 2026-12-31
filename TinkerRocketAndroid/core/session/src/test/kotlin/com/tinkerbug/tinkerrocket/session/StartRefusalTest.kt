package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.session.StartRefusal.Test.GROUND_TEST
import com.tinkerbug.tinkerrocket.session.StartRefusal.Test.SERVO_TEST
import com.tinkerbug.tinkerrocket.session.StartRefusal.Test.SIMULATION
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * The rocket did not start a simulation, a ground test or a servo test: the
 * command waited too long (0xD6).  Before it said so, the app went on showing
 * SIM MODE or GROUND TEST for a test that never ran.
 *
 * iOS twin: StartRefusalTests; the same strings.
 */
class StartRefusalTest {

    private fun TestScope.rocket(): Pair<DeviceSession, FakeFirmware> {
        val fw = FakeFirmware(backgroundScope)
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-R-Test",
            clock = { currentTime },
        )
        session.start()
        advanceTimeBy(1_100)
        runCurrent()
        return session to fw
    }

    private fun TestScope.refuse(fw: FakeFirmware, vararg frame: Int) {
        fw.emitFileOpsFrame(byteArrayOf(0xD6.toByte(), *frame.map { it.toByte() }.toByteArray()))
        runCurrent()
    }

    /** Telemetry: the board is there to take the servo test's angles. */
    private fun TestScope.heard(fw: FakeFirmware) {
        fw.emitTelemetryJson("""{"st":"READY"}""")
        runCurrent()
    }

    private val simConfig = Commands.simConfig(massGrams = 500f, thrustN = 40f, burnTimeS = 1.5f, descentRateMps = 5f)

    @Test
    fun theTextSaysWhichTestDidNotStart() = runTest {
        val (session, fw) = rocket()
        refuse(fw, 6, 4)
        assertEquals("Simulation not started — the command waited too long", session.startRefusal.value?.text)
        refuse(fw, 15, 4)
        assertEquals("Ground test not started — the command waited too long", session.startRefusal.value?.text)
        refuse(fw, 24, 4)
        assertEquals("Servo test not started — the command waited too long", session.startRefusal.value?.text)
        // A code this build does not know: its number, never another reason's text.
        refuse(fw, 24, 2)
        assertEquals("Servo test not started — reason 2", session.startRefusal.value?.text)
    }

    @Test
    fun theBannerOfTheRefusedTestGoes_andOnlyThatOne() = runTest {
        val (session, fw) = rocket()
        session.markSimLaunched()
        session.setGroundTestActive(true)
        runCurrent()
        refuse(fw, SERVO_TEST.cmd, 4)
        assertTrue(session.simLaunched.value)
        assertTrue(session.groundTestActive.value)
        refuse(fw, SIMULATION.cmd, 4)
        assertFalse(session.simLaunched.value)
        assertTrue(session.groundTestActive.value)
        session.markSimLaunched()
        refuse(fw, GROUND_TEST.cmd, 4)
        assertTrue(session.simLaunched.value)
        assertFalse(session.groundTestActive.value)
    }

    @Test
    fun theTextGoesWithTheNextTest() = runTest {
        val (session, fw) = rocket()
        refuse(fw, GROUND_TEST.cmd, 4)
        session.startSimulation(simConfig, gapMs = 300)
        advanceTimeBy(301)
        assertNull(session.startRefusal.value)
        refuse(fw, SIMULATION.cmd, 4)
        session.setGroundTestActive(true)
        runCurrent()
        assertNull(session.startRefusal.value)
        refuse(fw, SIMULATION.cmd, 4)
        heard(fw)
        session.sendServoTest(listOf(10.0, 0.0, 0.0, 0.0))
        assertNull(session.startRefusal.value)
        runCurrent()
        assertContentEquals(Commands.servoTestAngles(listOf(10.0, 0.0, 0.0, 0.0)), fw.commandFrames.last())
    }

    /**
     * The servo test's angles wait while the board is silent or sends a file
     * ([DeviceSession.servoTestHold]).  Nothing was asked for then, so what the
     * last test came to still stands.
     */
    @Test
    fun aServoTestThatHasToWaitLeavesTheText() = runTest {
        val (session, fw) = rocket()
        refuse(fw, SERVO_TEST.cmd, 4)
        assertNotNull(session.servoTestHold.value)
        val sent = fw.commandFrames.size
        session.sendServoTest(listOf(10.0, 0.0, 0.0, 0.0))
        runCurrent()
        assertEquals(sent, fw.commandFrames.size)
        assertEquals(StartRefusal(SERVO_TEST, 4), session.startRefusal.value)

        heard(fw)
        assertNull(session.servoTestHold.value)
        session.sendServoTest(listOf(10.0, 0.0, 0.0, 0.0))
        assertNull(session.startRefusal.value)
    }

    @Test
    fun leavingTheServoTestTakesItsOwnTextAlong() = runTest {
        val (session, fw) = rocket()
        refuse(fw, SERVO_TEST.cmd, 4)
        session.sendServoTestStop()
        assertNull(session.startRefusal.value)
        runCurrent()
        assertContentEquals(Commands.bare(BleCommandId.SERVO_TEST_STOP), fw.commandFrames.last())
        refuse(fw, SIMULATION.cmd, 4)
        session.sendServoTestStop()
        assertEquals(SIMULATION, session.startRefusal.value?.test)
    }

    @Test
    fun theTextGoesWithTheConnection() = runTest {
        val (session, fw) = rocket()
        refuse(fw, GROUND_TEST.cmd, 4)
        assertEquals(GROUND_TEST, session.startRefusal.value?.test)
        session.close()
        runCurrent()
        assertNull(session.startRefusal.value)
    }

    /** A test only a later firmware knows, and a frame that was cut short. */
    @Test
    fun anUnknownTestChangesNothing() = runTest {
        val (session, fw) = rocket()
        session.markSimLaunched()
        refuse(fw, 29, 4)
        refuse(fw, 6)
        assertNull(session.startRefusal.value)
        assertTrue(session.simLaunched.value)
    }
}
