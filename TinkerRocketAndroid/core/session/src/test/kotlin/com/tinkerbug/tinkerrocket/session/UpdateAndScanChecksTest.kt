package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.double
import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * What the app checks before it flashes one computer or a base station, and
 * before a frequency scan (#2157, GAP-U2 and GAP-U18), against the cases both
 * apps share (tests_cpp/fixtures/app_behavior/update_and_scan_checks.json), and
 * then on a board's own frames.  iOS twin: UpdateAndScanChecksTests.swift.
 */
class UpdateAndScanChecksTest {

    // ── The shared cases ─────────────────────────────────────────────────

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("update_and_scan_checks.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(list: String, from: JsonObject = file): List<JsonObject> =
        from.getValue(list).jsonArray.map { it.jsonObject }

    private fun JsonObject.bool(k: String) = getValue(k).jsonPrimitive.boolean
    private fun JsonObject.text(k: String) = getValue(k).jsonPrimitive.content
    private fun JsonObject.textOrNull(k: String) = getValue(k).takeIf { it !is JsonNull }?.jsonPrimitive?.content
    private fun JsonObject.floatOrNull(k: String) = getValue(k).takeIf { it !is JsonNull }?.jsonPrimitive?.float

    @Test
    fun whenABaseStationHearsAFlight() {
        val cases = cases("heardInFlight")
        assertTrue(cases.size >= 10, "the file lost its cases")
        for (c in cases) {
            val rockets = cases("rockets", c).map {
                HeardFlight.Rocket(it.text("state"), it.getValue("ageS").jsonPrimitive.long * 1000)
            }
            assertEquals(c.bool("expect"), HeardFlight.inFlight(rockets), c.text("name"))
        }
    }

    @Test
    fun whyAOneComputerFlashDoesNotStart() {
        val cases = cases("computerStart")
        assertTrue(cases.size >= 20, "the file lost its cases")
        for (c in cases) {
            val got = RocketUpdatePlan.computerStartRefusal(
                isConnected = c.bool("connected"),
                isBaseStation = c.bool("baseStation"),
                state = c.text("state"),
                pyroArmed = c.bool("pyroArmed"),
                soc = c.floatOrNull("soc"),
                heardInFlight = c.bool("heardInFlight"),
                baseSoc = c.floatOrNull("baseSoc"),
            )
            assertEquals(c.text("expect"), got?.raw ?: "ok", c.text("name"))
            assertEquals(
                c.bool("asksCharges"), RocketUpdatePlan.asksAboutCharges(c.bool("baseStation")), c.text("name"),
            )
        }
    }

    @Test
    fun theWordsOfARefusalAndOfTheQuestion() {
        val texts = file.getValue("texts").jsonObject
        val refusals = cases("refusal", texts)
        assertTrue(refusals.size >= 5, "the file lost its cases")
        for (t in refusals) {
            val refusal = RocketUpdateRefusal.entries.first { it.raw == t.text("refusal") }
            assertEquals(t.text("text"), refusal.message(t.floatOrNull("soc")))
        }
        val question = texts.getValue("question").jsonObject
        val titles = cases("titles", question)
        assertEquals(2, titles.size)
        for (t in titles) {
            val computer = RocketComputer.entries.first { it.raw == t.text("computer") }
            assertEquals(t.text("title"), RocketUpdateText.title(computer))
        }
        assertEquals(question.text("text"), RocketUpdateText.QUESTION)
        assertEquals(question.text("chargeUnknown"), RocketUpdateText.CHARGE_UNKNOWN)
        assertEquals(question.text("confirm"), RocketUpdateText.CONFIRM)
        assertEquals(question.text("cancel"), RocketUpdateText.CANCEL)
    }

    @Test
    fun whatABoardsOwnRefusalReads() {
        val cases = cases("boardRefusal")
        assertTrue(cases.size >= 6, "the file lost its cases")
        for (c in cases) {
            assertEquals(
                c.textOrNull("expect"), RocketUpdateText.boardRefusal(c.text("err"), c.bool("baseStation")),
                "${c.text("err")}, base station ${c.bool("baseStation")}",
            )
        }
        assertNull(RocketUpdateText.boardRefusal(null, isBaseStation = false))
    }

    @Test
    fun whyAScanDoesNotStart_andItsWords() {
        val starts = cases("scanStart")
        assertTrue(starts.size >= 4, "the file lost its cases")
        for (c in starts) {
            assertEquals(
                c.text("expect"), ScanStart.refusal(c.bool("connected"), c.bool("heardInFlight"))?.raw ?: "ok",
                c.text("name"),
            )
        }
        val texts = file.getValue("scanTexts").jsonObject
        val refusals = cases("refusal", texts)
        assertEquals(2, refusals.size)
        for (t in refusals) {
            assertEquals(t.text("text"), ScanStartRefusal.entries.first { it.raw == t.text("refusal") }.message)
        }
        assertEquals(texts.text("deaf"), ScanStart.DEAF_NOTE)
        assertEquals(texts.text("noResult"), ScanStart.NO_RESULT)
        val refused = cases("scanRefused")
        assertTrue(refused.size >= 3, "the file lost its cases")
        for (c in refused) {
            val reason = c.getValue("reason").jsonPrimitive.int
            assertEquals(c.text("expect"), ScanStart.refused(reason), "reason $reason")
        }
    }

    /** GAP-U20: it said 1.7 s for a scan of about nine. */
    @Test
    fun howLongAScanTakes() {
        val durations = cases("scanDuration")
        assertTrue(durations.size >= 5, "the file lost its cases")
        for (c in durations) {
            assertEquals(
                c.getValue("expect").jsonPrimitive.contentOrNull,
                ScanStart.duration(c.getValue("channels").jsonPrimitive.int, c.getValue("dwellMs").jsonPrimitive.double),
                c.text("name"),
            )
        }
        val running = cases("scanRunning")
        assertTrue(running.size >= 3, "the file lost its cases")
        for (c in running) {
            assertEquals(c.text("expect"), ScanStart.running(c.getValue("secondsLeft").jsonPrimitive.intOrNull))
        }
    }

    // ── A board's own frames ─────────────────────────────────────────────

    /** The window is the base station's own: LOG_INFLIGHT_SAFETY_MS. */
    @Test
    fun theWindowIsTheBaseStationsTwentyMinutes() {
        assertEquals(20 * 60 * 1000L, HeardFlight.WINDOW_MS)
        assertEquals(60, ScanStart.COMMAND)
    }

    private fun TestScope.station(): Pair<DeviceSession, FakeFirmware> {
        val fw = FakeFirmware(backgroundScope)
        fw.configIdentityJson = """{"type":"config_identity","uid":"bs1","un":"Base","nid":5,"dt":"B","fw":"v1"}"""
        fw.scanResponse = null   // it answers a scan only when a test says so
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-B-Test",
            clock = { currentTime },
        )
        session.start()
        advanceTimeBy(1_100)
        runCurrent()
        assertTrue(session.isBaseStation)
        return session to fw
    }

    private fun TestScope.hear(fw: FakeFirmware, json: String) {
        fw.emitTelemetryJson(json)
        runCurrent()
    }

    /**
     * Any rocket it hears, not only the one on screen, and a simulated flight
     * like a real one: the base station refuses by the state alone.
     */
    @Test
    fun aBaseStationHearsAFlight_ofAnyRocket_simulatedOrNot() = runTest {
        val (session, fw) = station()
        assertFalse(session.hearsRocketInFlight())
        hear(fw, """{"rid":1,"run":"Booster","st":"PRELAUNCH"}""")
        assertFalse(session.hearsRocketInFlight())

        hear(fw, """{"rid":2,"run":"Sustainer","st":"INFLIGHT","fs":256}""")
        assertEquals(1, session.focusRocketId.value, "the rocket on screen is the first one")
        assertTrue(session.remoteRockets.value.first { it.rocketId == 2 }.telemetry.simActive)
        assertTrue(session.hearsRocketInFlight(), "a simulated flight of the other rocket")

        hear(fw, """{"rid":2,"run":"Sustainer","st":"LANDED","fs":256}""")
        assertFalse(session.hearsRocketInFlight())

        hear(fw, """{"rid":1,"run":"Booster","st":"INFLIGHT"}""")
        assertTrue(session.hearsRocketInFlight())
        // Out of range in flight: it counts for 20 minutes, then no more.
        advanceTimeBy(19 * 60_000L)
        assertTrue(session.hearsRocketInFlight())
        advanceTimeBy(2 * 60_000L)
        assertFalse(session.hearsRocketInFlight())
    }

    /** `[0xD6][60][2]`: before this the page waited 75 s and then said nothing. */
    @Test
    fun aRefusedScanStopsTheWaitAndSaysWhy() = runTest {
        val (session, fw) = station()
        session.startFrequencyScan(902f, 928f, 500, 30)
        runCurrent()
        assertTrue(session.isScanning.value)
        assertNull(session.scanProblem.value)

        fw.emitFileOpsFrame(byteArrayOf(0xD6.toByte(), BleCommandId.FREQ_SCAN_BS.toByte(), 2))
        runCurrent()
        assertFalse(session.isScanning.value)
        assertEquals(ScanStart.refused(2), session.scanProblem.value)
        assertNull(session.startRefusal.value, "not the banner of a test that did not start")
        // The wait of the refused scan is over: it does not put its own words there later.
        advanceTimeBy(DeviceSession.SCAN_RESULT_TIMEOUT_MS + 1_000)
        runCurrent()
        assertEquals(ScanStart.refused(2), session.scanProblem.value)

        // The next scan takes the sentence away.
        session.startFrequencyScan(902f, 928f, 500, 30)
        runCurrent()
        assertNull(session.scanProblem.value)
        assertTrue(session.isScanning.value)
    }

    /** The base station drops a scan for another reason and says nothing: the wait runs out. */
    @Test
    fun aScanWithNoResultSaysSo() = runTest {
        val (session, _) = station()
        session.startFrequencyScan(902f, 928f, 500, 30)
        runCurrent()
        advanceTimeBy(DeviceSession.SCAN_RESULT_TIMEOUT_MS - 1_000)
        runCurrent()
        assertTrue(session.isScanning.value)
        assertNull(session.scanProblem.value)
        advanceTimeBy(2_000)
        runCurrent()
        assertFalse(session.isScanning.value)
        assertEquals(ScanStart.NO_RESULT, session.scanProblem.value)
    }

    /** A dropped link ends the wait: no result can come. */
    @Test
    fun aDroppedLinkEndsTheWait() = runTest {
        val (session, fw) = station()
        session.startFrequencyScan(902f, 928f, 500, 30)
        runCurrent()
        assertTrue(session.isScanning.value)
        fw.fireDisconnect()
        runCurrent()
        assertFalse(session.isScanning.value)
        assertNull(session.scanProblem.value)
        advanceTimeBy(DeviceSession.SCAN_RESULT_TIMEOUT_MS + 1_000)
        runCurrent()
        assertNull(session.scanProblem.value, "the old wait says nothing after the drop")
    }
}
