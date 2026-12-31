package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.double
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * The Attention list, a board whose two computers run different firmware, and
 * a simulated flight, against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/pad_warnings.json, whose `_comment` is the
 * format).  iOS twin: PadWarningCasesTests.swift.
 */
class PadWarningCasesTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("pad_warnings.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    // ── The Attention list ───────────────────────────────────────────────

    @Test
    fun everyNoteOfTheSharedFile() {
        val cases = file.getValue("notes").jsonArray.map { it.jsonObject }
        if (cases.size < 27) fail("the file lost its cases")
        for (one in cases) {
            val name = one.text("name")
            val t = telemetry(one)
            val relayed = one.flag("relayed")
            val known = one["known"]?.jsonObject ?: JsonObject(emptyMap())
            val firmware = firmware(known.text("firmware"))
            val verdict = PadVerdict.of(t, relayed, known = PadVerdict.Known(firmware = firmware))
            assertEquals(one.text("verdict"), verdict.headline, name)

            val phase = DisplayPhase.of(t, relayed)
            val notes = PadNotes.of(
                t, relayed, phase, verdict,
                PadNotes.Known(
                    firmware = firmware,
                    computersDiffer = known.flag("computersDiffer"),
                    loraOff = known.flag("loraOff"),
                    noRegion = known.flag("noRegion"),
                    lostOnChannel = known.text("lostOnChannel"),
                    notCalibrated = known.text("notCalibrated"),
                    trimmed = known.flag("trimmed"),
                    firmwareDiffers = known.text("firmwareDiffers"),
                    pacing = known.text("pacing"),
                ),
            )
            val got = notes.map { listOf(it.kind.raw, it.level.name.lowercase(), it.text, it.opensSettings) }
            assertEquals(plain(one.getValue("notes")), got, name)
            if (PadNotes.isJudged(verdict, phase)) {
                assertFalse(notes.any { it.level == StatusLevel.STOP }, "$name: red beside a verdict that judges")
            }
        }
        val level = file.text("twoBoards")
        assertEquals(
            listOf(listOf("twoBoards", level, "One"), listOf("twoBoards", level, "Two")),
            PadNotes.twoBoards(listOf("One", "Two")).map { listOf(it.kind.raw, it.level.name.lowercase(), it.text) },
        )
    }

    /**
     * Whatever the board says on the pad, no line of the list is red beside a
     * verdict that judges it, and so none stands red over "Ready to fly": what
     * is red there is a reason of the verdict (#2157 T01-S4).
     */
    @Test
    fun noLineIsRedWhileTheVerdictJudges() {
        val shifts = listOf(0, 2, 4, 8, 10, 20, 12)   // baro, IMU, EKF, GNSS, battery, storage, pyro 1
        val extras: List<Map<String, JsonElement>> = listOf(
            emptyMap(),
            mapOf("pft" to JsonPrimitive(1), "pfa" to JsonPrimitive(33.0)),
            mapOf("slp" to JsonPrimitive(1)),
            mapOf("vol" to JsonPrimitive(6.8)),
            mapOf("vol" to JsonPrimitive(12.4)),
            mapOf("vol" to JsonPrimitive(6.8), "slp" to JsonPrimitive(1)),
            mapOf("btp" to JsonPrimitive(2)),
            mapOf("fs" to JsonPrimitive(8208)),
            mapOf("btp" to JsonPrimitive(1), "vol" to JsonPrimitive(8.3)),
            mapOf(
                "pft" to JsonPrimitive(2), "slp" to JsonPrimitive(1), "vol" to JsonPrimitive(12.4),
                "hu" to JsonPrimitive(3), "mst" to JsonPrimitive(2), "pfo" to JsonPrimitive(3),
            ),
        )
        var judged = 0
        var ready = 0
        for (state in listOf("READY", "PRELAUNCH")) {
            for (n in 0 until (1 shl (2 * shifts.size))) {
                var h = (1 shl 6) or (1 shl 14)   // magnetometer and pyro 2 OK
                shifts.forEachIndexed { i, shift -> h = h or (((n shr (2 * i)) and 3) shl shift) }
                // Every extra with a sample of the words, all of them with the good word.
                extras.forEachIndexed { e, extra ->
                    if (n % 61 != e && n != 0x1555) return@forEachIndexed
                    val frame = mapOf(
                        "st" to JsonPrimitive(state), "fs" to JsonPrimitive(16), "vol" to JsonPrimitive(7.9),
                        "nsat" to JsonPrimitive(14), "h" to JsonPrimitive(h),
                    ) + extra
                    val t = assertNotNull(TelemetryData.decode(JsonObject(frame)))
                    for (relayed in listOf(false, true)) {
                        for (firmware in listOf(null, BoardFirmware.UNFINISHED, BoardFirmware.DIFFERS)) {
                            val verdict = PadVerdict.of(t, relayed, known = PadVerdict.Known(firmware = firmware))
                            val phase = DisplayPhase.of(t, relayed)
                            val notes = PadNotes.of(
                                t, relayed, phase, verdict,
                                PadNotes.Known(
                                    firmware = firmware, loraOff = true, lostOnChannel = "Lost", notCalibrated = "Not calibrated: gyro",
                                    trimmed = true, firmwareDiffers = "Firmware differs", pacing = "Paced",
                                ),
                            )
                            if (!PadNotes.isJudged(verdict, phase)) continue
                            judged += 1
                            if (verdict.level == StatusLevel.OK) ready += 1
                            val red = notes.filter { it.level == StatusLevel.STOP }.map { it.text }
                            if (red.isNotEmpty()) fail("$state h=$h $extra relayed=$relayed: ${verdict.headline} with $red")
                        }
                    }
                }
            }
        }
        // The sweep met both: verdicts with reasons, and green ones.
        assertTrue(judged > 1000)
        assertTrue(ready > 0)
    }

    // ── A board whose two computers do not match ─────────────────────────

    @Test
    fun everyFirmwareOfTheSharedFile() {
        val cases = file.getValue("firmware").jsonArray.map { it.jsonObject }
        if (cases.size < 8) fail("the file lost its cases")
        for (one in cases) {
            val oc = one.text("oc")!!
            val fc = one.text("fc")!!
            val got = BoardFirmware.of(one.flag("held"), oc, fc)
            assertEquals(one.text("is"), got?.raw, one.text("name"))
            assertEquals(one.flag("differ"), BoardFirmware.computersDiffer(oc, fc), one.text("name"))
        }
        val words = file.getValue("firmwareWords").jsonObject
        assertEquals(BoardFirmware.entries.map { it.raw }.toSet(), words.keys)
        for (state in BoardFirmware.entries) {
            val want = words.getValue(state.raw).jsonArray.map { it.jsonPrimitive.content }
            assertEquals(want, listOf(state.short, state.why, state.fix), state.raw)
            assertEquals("${want[1]} ${want[2]}", state.text, state.raw)
        }
    }

    @Test
    fun theSettingsStepOfTheSharedFile() {
        val cases = file.getValue("preflight").jsonArray.map { it.jsonObject }
        if (cases.size < 7) fail("the file lost its cases")
        for (one in cases) {
            val name = one.text("name")
            val ctx = PreflightAutoContext(
                isConnected = one.flag("connected"),
                isRelay = one.flag("relayed"),
                syncState = when (one.text("sync")) {
                    "synced" -> ActiveRocketSyncer.SyncState.Synced
                    "idle" -> ActiveRocketSyncer.SyncState.Idle
                    else -> fail("$name: sync")
                },
                firmware = firmware(one.text("firmware")),
                owedSettings = one.text("owed"),
            )
            val want = one.getValue("status").jsonArray.map { it.jsonPrimitive.content }
            val got = when (val status = PreflightChecklist.autoStatus(PreflightItemKind.SETTINGS_SYNCED, ctx)) {
                PreflightAutoStatus.Satisfied -> listOf("satisfied")
                is PreflightAutoStatus.Pending -> listOf("pending", status.reason)
                is PreflightAutoStatus.Waiting -> listOf("waiting", status.reason)
                is PreflightAutoStatus.NotApplicable -> listOf("notApplicable", status.reason)
                is PreflightAutoStatus.CannotCheck -> listOf("cannotCheck", status.reason)
                null -> fail("$name: no status")
            }
            assertEquals(want, got.take(want.size), name)
        }
    }

    // ── A flight taken up again ──────────────────────────────────────────

    @Test
    fun theRestoredFlightOfTheSharedFile() {
        val cases = file.getValue("restored").jsonArray.map { it.jsonObject }
        if (cases.size < 5) fail("the file lost its cases")
        for (one in cases) {
            assertEquals(one.text("card"), RestoredFlight.cardText(telemetry(one), one.flag("relayed")), one.text("name"))
        }
        assertEquals(
            file.getValue("restoredWords").jsonObject.mapValues { it.value.jsonPrimitive.content },
            mapOf(
                "button" to RestoredFlight.BUTTON, "askTitle" to RestoredFlight.ASK_TITLE,
                "askText" to RestoredFlight.ASK_TEXT, "confirm" to RestoredFlight.CONFIRM,
            ),
        )
        val answers = file.getValue("restoredAnswers").jsonArray.map { it.jsonArray }
        if (answers.size < 8) fail("the file lost its answers")
        for (one in answers) {
            val answer = when (val said = one[0].jsonPrimitive.content) {
                "asked" -> RestoredFlight.Answer.Asked
                "silent" -> RestoredFlight.Answer.Silent
                else -> RestoredFlight.Answer.Board(said.toInt())
            }
            val line = RestoredFlight.line(answer)
            assertEquals(one[1].jsonPrimitive.contentOrNull, line?.text, "$one")
            if (line != null) assertEquals(one[2].jsonPrimitive.content, line.level.name.lowercase(), "$one")
            assertEquals(line?.level == StatusLevel.NEUTRAL, answer.isOpen, "$one")
        }
    }

    // ── A simulated flight ───────────────────────────────────────────────

    @Test
    fun everySimBannerOfTheSharedFile() {
        val cases = file.getValue("sim").jsonArray.map { it.jsonObject }
        if (cases.size < 9) fail("the file lost its cases")
        for (one in cases) {
            val name = one.text("name")
            val t = telemetry(one)
            val relayed = one.flag("relayed")
            val phase = DisplayPhase.of(t, relayed)
            val shown = SimBanner.isShown(phase, one.flag("started"), t)
            assertEquals(one.flag("shown"), shown, "$name: shown")
            assertEquals(one.flag("finished"), SimBanner.isFinished(t), "$name: finished")
            assertEquals(one.flag("tagged"), SimBanner.isTagged(t, phase), "$name: tagged")
            val row = PinnedRow.of(t, relayed, RocketFreshness.Live, nowMs = 2_000_000_000L)
            assertEquals(one.flag("tagged"), row.sim, "$name: row")
            if (shown) {
                val finished = SimBanner.isFinished(t)
                assertEquals(
                    plain(one.getValue("banner")), listOf(SimBanner.title(finished), SimBanner.detail(finished)), name,
                )
            }
        }
        val words = file.getValue("simWords").jsonObject.mapValues { it.value.jsonPrimitive.content }
        assertEquals(
            mapOf(
                "tag" to SimBanner.TAG, "tagSpoken" to SimBanner.TAG_SPOKEN, "stop" to SimBanner.STOP,
                "stopSpoken" to SimBanner.STOP_SPOKEN, "beforeStart" to SimBanner.BEFORE_START,
            ),
            words,
        )
        // A row with no frame is not tagged.
        assertFalse(PinnedRow.of(TelemetryData(), relayed = true, RocketFreshness.Lost(null), nowMs = 0).sim)
    }

    // ── Reading a case (as PinnedRowCasesTest does) ──────────────────────

    private fun firmware(raw: String?): BoardFirmware? =
        raw?.let { r -> BoardFirmware.entries.firstOrNull { it.raw == r } ?: fail("firmware $r") }

    private fun JsonObject.text(key: String): String? = this[key]?.jsonPrimitive?.contentOrNull
    private fun JsonObject.flag(key: String): Boolean = this[key]?.jsonPrimitive?.boolean ?: false

    private fun telemetry(one: JsonObject): TelemetryData {
        val frame = (file.getValue("frame").jsonObject + (one["frame"]?.jsonObject ?: emptyMap()))
            .filterValues { it !is JsonNull }.toMutableMap()
        val own = one["health"]
        if (own !is JsonPrimitive) {
            val health = file.getValue("health").jsonObject + (own?.jsonObject ?: emptyMap())
            frame["h"] = JsonPrimitive(word(health))
        }
        return assertNotNull(TelemetryData.decode(JsonObject(frame)), one.text("name"))
    }

    /** RocketComputerTypes.h, SH_*_SHIFT. */
    private fun word(health: Map<String, JsonElement>): Int {
        val code = mapOf("na" to 0, "ok" to 1, "degraded" to 2, "bad" to 3)
        var h = 0
        val single = mapOf(
            "baro" to 0, "imu" to 2, "ekf" to 4, "mag" to 6, "gnss" to 8, "batt" to 10, "storage" to 20, "absent" to 22,
        )
        for ((key, shift) in single) {
            h = h or (code.getValue(health.getValue(key).jsonPrimitive.content) shl shift)
        }
        for ((key, shift) in mapOf("pyro" to 12, "measured" to 24)) {
            health.getValue(key).jsonArray.forEachIndexed { i, state ->
                h = h or (code.getValue(state.jsonPrimitive.content) shl (shift + i * 2))
            }
        }
        return h
    }

    private fun plain(e: JsonElement): Any? = when (e) {
        is JsonNull -> null
        is JsonArray -> e.map(::plain)
        is JsonPrimitive -> if (e.isString) e.content else e.booleanOrNull ?: e.double
        is JsonObject -> fail("an object in an expected value")
    }
}
