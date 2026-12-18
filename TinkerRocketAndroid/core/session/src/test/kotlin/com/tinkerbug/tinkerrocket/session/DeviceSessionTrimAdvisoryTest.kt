package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TrimAdvisory
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertFalse
import kotlin.test.assertTrue

/**
 * #1085 follow-up: the dashboard's "Blanks are not sensor failures" line is for
 * a frame that lost a Tier 1 field ("tr":1), not for one that lost only
 * attitude, IMU detail or diagnostics ("tr":2). A base station's relay of a
 * rocket with a fix is ~545 B against a 509 B window, so it trims the tail on
 * every frame: with "tr":1 for both, the line never came down.
 *
 * iOS twin: `TrimAdvisoryTests`.
 */
class DeviceSessionTrimAdvisoryTest {

    private fun TestScope.startedSession(): Pair<DeviceSession, FakeFirmware> {
        val fw = FakeFirmware(backgroundScope)
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-Test",
            initialDeviceType = BleDeviceType.ROCKET,
            clock = { currentTime },
        )
        session.start()
        runCurrent()
        return session to fw
    }

    private fun frame(tr: Int?): String {
        val flag = if (tr != null) ""","tr":$tr""" else ""
        return """{"st":"READY","fs":16,"nsat":15$flag}"""
    }

    @Test
    fun `a tail-only trim stays quiet`() = runTest {
        val (session, fw) = startedSession()
        fw.emitTelemetryJson(frame(2))
        runCurrent()
        assertTrue(session.telemetry.value.fieldsTrimmed)
        assertFalse(session.trimAdvisoryVisible.value)
    }

    @Test
    fun `a tier 1 trim shows the line`() = runTest {
        val (session, fw) = startedSession()
        fw.emitTelemetryJson(frame(1))
        runCurrent()
        assertTrue(session.trimAdvisoryVisible.value)
    }

    @Test
    fun `a whole frame shows nothing`() = runTest {
        val (session, fw) = startedSession()
        fw.emitTelemetryJson(frame(null))
        runCurrent()
        assertFalse(session.trimAdvisoryVisible.value)
    }

    /**
     * The hold runs from the last Tier 1 trim: tail-only frames after it
     * neither restart it nor clear it early.
     */
    @Test
    fun `tail-only frames do not extend the hold`() = runTest {
        val (session, fw) = startedSession()
        fw.emitTelemetryJson(frame(1))
        runCurrent()
        assertTrue(session.trimAdvisoryVisible.value)

        advanceTimeBy(TrimAdvisory.HOLD_MS - 1_000)
        fw.emitTelemetryJson(frame(2))
        runCurrent()
        assertTrue(session.trimAdvisoryVisible.value, "still inside the hold")

        advanceTimeBy(2_000)
        fw.emitTelemetryJson(frame(2))
        runCurrent()
        assertFalse(
            session.trimAdvisoryVisible.value,
            "a tail-only frame must not restart the hold",
        )
    }
}
