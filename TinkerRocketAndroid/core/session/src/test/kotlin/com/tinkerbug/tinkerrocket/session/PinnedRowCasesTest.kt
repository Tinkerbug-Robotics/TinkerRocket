package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.FlightReadiness
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.SensorHealth
import com.tinkerbug.tinkerrocket.protocol.pyroContinuityOf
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
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.int
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.math.roundToLong
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.fail

/**
 * The pinned rows and the verdict, against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/pinned_rows.json, whose `_comment` is the
 * format).  iOS twin: PinnedRowCasesTests.swift.
 */
class PinnedRowCasesTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("pinned_rows.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    @Test
    fun everyCaseOfTheSharedFile() {
        val cases = file.getValue("cases").jsonArray.map { it.jsonObject }
        if (cases.size < 116) fail("the file lost its cases")
        val notOverRadio = file.getValue("notOverRadio").jsonObject
        assertEquals(notOverRadio.text("notReported"), PadVerdict.notOverRadio(TelemetryData()))
        assertEquals(notOverRadio.text("reported"), PadVerdict.notOverRadio(TelemetryData(pyroRadioReport = 0)))
        val noGnss = file.getValue("noGnss").jsonObject
        assertEquals(listOf("noAnswer", "noFix", "leftOut").map { noGnss.text(it) }, TelemetryData.NoGnssReason.entries.map { it.text })
        val failures = mutableListOf<String>()
        for (one in cases) {
            val name = one.text("name")
            val nowMs = 2_000_000_000L
            val t = telemetry(one)
            val pyroSettings = pyroSettings(one)
            val row = PinnedRow.of(
                t,
                relayed = one.flag("relayed"),
                freshness = freshness(one["fresh"], nowMs),
                nowMs = nowMs,
                away = one["away"]?.jsonArray?.map { it.jsonPrimitive.double }?.let { PinnedRow.Away(it[0], it[1]) },
                known = PadVerdict.Known(
                    pyroSettings = pyroSettings,
                    sharesId = one.flag("sharesID"),
                    firmware = BoardFirmware.UNFINISHED.takeIf { one.flag("updateUnfinished") },
                    family = family(one),
                ),
                powerOffSent = one.flag("powerOffSent"),
            )
            for ((key, want) in one.getValue("row").jsonObject) {
                val got = value(key, row)
                if (got != plain(want)) failures += "$name: $key\n  expected ${plain(want)}\n  got      $got"
            }
            one["reasons"]?.let { want ->
                val got = row.verdict.reasons.map { listOf(it.level.name.lowercase(), it.short, it.long) }
                if (got != plain(want)) failures += "$name: reasons\n  expected ${plain(want)}\n  got      $got"
            }
            one["pyroDots"]?.let { want ->
                val rows = PadVerdict.healthRows(t, pyroSettings)
                val count = want.jsonArray.size
                val got = rows.take(count).map { listOf(it.name, it.state.name.lowercase()) }
                if (got != plain(want)) failures += "$name: pyroDots\n  expected ${plain(want)}\n  got      $got"
                // The other dots keep the board's own word.
                assertEquals(t.sensorHealthRows.map { it.name }, rows.map { it.name }, name)
                assertEquals(t.sensorHealthRows.drop(count), rows.drop(count), name)
            }
        }
        if (failures.isNotEmpty()) fail("${failures.size} differences:\n" + failures.joinToString("\n"))
    }

    /**
     * The checklist's "Ready to fly" step says what the row says, for every
     * row of the file: ticked on "Ready to fly" alone, red where that is red.
     * A frame the checklist judges no step by leaves it waiting.
     */
    @Test
    fun theReadyToFlyStep_goesByTheVerdict() {
        val unjudged = mutableListOf<String?>()
        val said = mutableMapOf<StatusLevel, Int>()
        for (one in file.getValue("cases").jsonArray.map { it.jsonObject }.filter { "fresh" !in it && "powerOffSent" !in it }) {
            val name = one.text("name")
            val ctx = PreflightAutoContext(
                isConnected = true, hasTelemetry = true, isRelay = one.flag("relayed"), telemetry = telemetry(one),
                known = PadVerdict.Known(
                    pyroSettings(one), one.flag("sharesID"),
                    firmware = BoardFirmware.UNFINISHED.takeIf { one.flag("updateUnfinished") }, family = family(one),
                ),
            )
            val row = PinnedRow.of(ctx.telemetry, ctx.isRelay, RocketFreshness.Live, nowMs = 0, known = ctx.known)
            val step = PreflightChecklist.autoStatus(PreflightItemKind.READY_TO_FLY, ctx)
            val waits = step as? PreflightAutoStatus.Waiting
            if (waits != null && waits.reason != row.verdict.headline) {
                unjudged += name
                assertEquals(false, PreflightChecklist.isStop(PreflightItemKind.READY_TO_FLY, ctx), name)
                continue
            }
            val want = when (row.verdict.level) {
                StatusLevel.OK -> PreflightAutoStatus.Satisfied
                StatusLevel.NEUTRAL -> PreflightAutoStatus.Waiting(row.verdict.headline)
                else -> PreflightAutoStatus.Pending(row.verdict.headline)
            }
            assertEquals(want, step, name)
            assertEquals(row.verdict.level == StatusLevel.STOP, PreflightChecklist.isStop(PreflightItemKind.READY_TO_FLY, ctx), name)
            said.merge(row.verdict.level, 1, Int::plus)
        }
        assertEquals(plain(file.getValue("readyToFly").jsonObject.getValue("waitsForTelemetry")), unjudged)
        for (level in StatusLevel.entries) if ((said[level] ?: 0) < 5) fail("the file has too few $level rows: $said")
    }

    /** What a tap on a dot that is not green opens. */
    @Test
    fun everyDotOfTheSharedFile() {
        val dots = file.getValue("dots").jsonArray.map { it.jsonObject }
        if (dots.size < 33) fail("the file lost its dots")
        for (one in dots) {
            val name = one.text("name")
            val t = telemetry(one)
            val known = PadVerdict.Known(
                pyroSettings(one),
                magCalibrated = one["magCalibrated"]?.jsonPrimitive?.boolean,
                steers = one.flag("steers"),
                family = family(one),
            )
            val row = assertNotNull(
                PadVerdict.healthRows(t, known.pyroSettings).firstOrNull { it.name == one.text("dot") }, name,
            )
            val page = DotDetail.of(row, t, one.flag("relayed"), known)
            assertEquals(
                plain(one.getValue("page")),
                listOf(page.title, page.why, page.fix, DotDetail.flightTitle(row.state), page.flight), name,
            )
            assertEquals(row.state != SensorHealth.OK, DotDetail.opens(row), name)
        }
        // No dot of any case opens an empty page.
        for (one in file.getValue("cases").jsonArray.map { it.jsonObject }) {
            val t = telemetry(one)
            for (row in PadVerdict.healthRows(t, PadVerdict.PyroSettings.ON_BOARD).filter(DotDetail::opens)) {
                val page = DotDetail.of(row, t, relayed = false, PadVerdict.Known())
                if (page.why.isEmpty() || page.flight.isEmpty()) fail("${one.text("name")}: ${row.name}")
            }
        }
    }

    /** What the four pyro tiles say of the charge circuit. */
    @Test
    fun everyTileOfTheSharedFile() {
        val tiles = file.getValue("tiles").jsonArray.map { it.jsonObject }
        if (tiles.size < 15) fail("the file lost its tiles")
        for (one in tiles) {
            val t = telemetry(one)
            val relayed = one.flag("relayed")
            val enabled = one["enabled"]?.jsonArray?.map { it.jsonPrimitive.int }.orEmpty()
            val got = (1..4).map { ch ->
                val continuity = pyroContinuityOf(
                    t, ch, isConnected = !one.flag("old"), dataStatus = TelemetryData.DataStatus.LIVE,
                    isBaseStation = relayed, telemetryAgeMs = 0,
                )
                PyroReading.of(t, ch, continuity, relayed, enabled = ch in enabled)
                    ?.let { listOf(it.text, it.tone.name.lowercase(), it.measured) }
            }
            assertEquals(plain(one.getValue("tile")), got, one.text("name"))
        }
    }

    /** The LoRa dot, which is of the links: its colour and what a tap on it opens. */
    @Test
    fun everyLoraDotOfTheSharedFile() {
        val cases = file.getValue("lora").jsonArray.map { it.jsonObject }
        if (cases.size < 9) fail("the file lost its LoRa dots")
        for (one in cases) {
            val name = one.text("name")
            val dot = when (one.text("link")) {
                "hears" -> LoraDot.Hears
                "lastHeard" -> LoraDot.LastHeard((one.getValue("sec").jsonPrimitive.double * 1000).toLong())
                "neverHeard" -> LoraDot.NeverHeard
                "switchedOff" -> LoraDot.SwitchedOff
                "noRegion" -> LoraDot.NoRegion
                "scanning" -> LoraDot.Scanning
                "flightComputerOff" -> LoraDot.FlightComputerOff
                "notIdentified" -> LoraDot.NotIdentified
                "noBaseStation" -> LoraDot.NoBaseStation
                else -> fail("$name: link")
            }
            assertEquals(one.text("dot"), dot.state.name.lowercase(), name)
            val page = dot.detail
            assertEquals(
                plain(one.getValue("page")),
                listOf(page.title, page.why, page.fix, DotDetail.flightTitle(dot.state), page.flight), name,
            )
        }
        // Right after GNSS, and the other dots keep their word.
        val rows = telemetry(JsonObject(emptyMap())).sensorHealthRows
        val all = LoraDot.NeverHeard.among(rows)
        assertEquals(
            listOf("Pyro 1", "Pyro 2", "Battery", "Storage", "GNSS", "LoRa", "Mag", "Nav", "IMU", "Baro"),
            all.map { it.name },
        )
        assertEquals(rows, all.filter { it.name != "LoRa" })
    }

    private fun family(one: JsonObject) = one.text("family")?.let { BoardFamily.valueOf(it.uppercase()) }

    private fun pyroSettings(one: JsonObject) = when (one.text("pyroSettings")) {
        null -> PadVerdict.PyroSettings.ON_BOARD
        "sending" -> PadVerdict.PyroSettings.SENDING
        "notSent" -> PadVerdict.PyroSettings.NOT_SENT
        else -> fail("${one.text("name")}: pyroSettings")
    }

    @Test
    fun everyTapOfTheSharedFile() {
        val taps = file.getValue("taps").jsonArray.map { it.jsonObject }
        if (taps.size < 9) fail("the file lost its taps")
        for (one in taps) {
            val followed = one.text("followed")?.let(::phase)
            val tap = RowTap.of(
                followed, one["sf"]?.jsonPrimitive?.intOrNull, one["bw"]?.jsonPrimitive?.doubleOrNull,
                one["cr"]?.jsonPrimitive?.intOrNull,
            )
            assertEquals(one.text("tap"), tap.name.lowercase(), one.text("name"))
        }
    }

    @Test
    fun whatATapAsksFirst() {
        val asked = file.getValue("confirm").jsonArray.map { it.jsonObject }
        assertEquals(2, asked.size)
        for (one in asked) {
            val text = RowTap.confirmText(one.text("flying")!!, one.flag("lost"), one.text("target")!!)
            assertEquals(one.text("text"), text)
        }
    }

    /** And with it, that Signal is always the card above Pyro while there is a link to show. */
    @Test
    fun theCardsOfEveryPhase() {
        val orders = file.getValue("orders").jsonObject
        assertEquals(DisplayPhase.entries.toSet(), orders.keys.map(::phase).toSet())
        for ((word, want) in orders) {
            val got = DashboardCard.order(phase(word))
            assertEquals(plain(want), got.map { it.name.lowercase() }, word)
            assertEquals(got.distinct(), got, word)
            val signal = got.indexOf(DashboardCard.SIGNAL)
            if (signal >= 0) assertEquals(DashboardCard.PYRO, got[signal + 1], word)
        }
        val without = orders.keys.map(::phase).filter { DashboardCard.SIGNAL !in DashboardCard.order(it) }
        assertEquals(setOf(DisplayPhase.OFF, DisplayPhase.POWER_OFF_SENT), without.toSet())
        // Not heard any more: in the air Recovery comes on top, elsewhere nothing changes.
        val lost = file.getValue("ordersLost").jsonObject
        assertEquals(DisplayPhase.entries.filter { it.inFlight }.toSet(), lost.keys.map(::phase).toSet())
        for ((word, want) in orders) {
            assertEquals(plain(lost[word] ?: want), DashboardCard.order(phase(word), lost = true).map { it.name.lowercase() }, word)
        }
    }

    /**
     * Nothing changes places between the launch and the landing, and the
     * landing only puts Recovery on top (owner, 2026-12-30).
     */
    @Test
    fun noCardMovesInTheAir() {
        val boost = DashboardCard.order(DisplayPhase.BOOST)
        for (phase in DisplayPhase.entries.filter { it.inFlight }) assertEquals(boost, DashboardCard.order(phase))
        assertEquals(listOf(DashboardCard.RECOVERY) + boost, DashboardCard.order(DisplayPhase.LANDED))
    }

    /** How long the app looks for a board whose link dropped, and what it calls that. */
    @Test
    fun aLostLink() {
        val cases = file.getValue("linkLoss").jsonArray.map { it.jsonObject }
        if (cases.size < 9) fail("the file lost its cases")
        fun ms(sec: JsonElement) = (sec.jsonPrimitive.double * 1000).roundToLong()
        for (one in cases) {
            val got = LinkLoss.looksForMs(
                isBaseStation = one.flag("base"), onDashboard = one.flag("onDashboard"),
                poweringOff = one.flag("poweringOff"),
                earlierDropsMs = one["droppedSecAgo"]?.jsonArray?.map(::ms).orEmpty(),
            )
            assertEquals(one.getValue("looksForSec").takeIf { it != JsonNull }?.let(::ms), got, one.text("name"))
        }
        val words = file.getValue("linkWords").jsonObject
        for (pair in words.getValue("lost").jsonArray.map { it.jsonArray }) {
            assertEquals(pair[1].jsonPrimitive.content, LinkLoss.lostText(ms(pair[0])))
        }
        for ((key, text) in mapOf(
            "looking" to LinkLoss.LOOKING, "reconnect" to LinkLoss.RECONNECT, "stop" to LinkLoss.STOP,
            "notSeenOff" to LinkLoss.NOT_SEEN_OFF, "treatAsArmed" to LinkLoss.TREAT_AS_ARMED, "safe" to LinkLoss.SAFE,
        )) assertEquals(words.text(key), text, key)
    }

    /**
     * Whatever the health word says, a row that says ready is ready by the
     * rollup the rest of the app reads. The verdict is milder than that in one
     * thing, a log that cannot record, and only it knows READY from PRELAUNCH
     * (owner, 2026-12-28).
     */
    @Test
    fun theVerdictAgainstTheRollup() {
        val shifts = listOf(0, 2, 4, 8, 10, 20, 12)   // baro, IMU, EKF, GNSS, battery, storage, pyro 1
        for (state in listOf("READY", "PRELAUNCH")) {
            for (n in 0 until (1 shl (2 * shifts.size))) {
                var h = (1 shl 6) or (1 shl 14)   // magnetometer and pyro 2 OK
                shifts.forEachIndexed { i, shift -> h = h or (((n shr (2 * i)) and 3) shl shift) }
                val t = TelemetryData(state = state, stateReceived = true, voltage = 7.9f, sensorHealth = h)
                val want = when (t.flightReadiness) {
                    FlightReadiness.READY -> if (state == "READY") StatusLevel.CAUTION else StatusLevel.OK
                    FlightReadiness.CAUTION -> StatusLevel.CAUTION
                    FlightReadiness.NOT_READY -> {
                        val onlyTheLog = listOf(t.baroHealth, t.imuHealth, t.battHealth, t.pyroHealth(1))
                            .none { it == TelemetryData.SensorHealth.BAD }
                        if (onlyTheLog) StatusLevel.CAUTION else StatusLevel.STOP
                    }
                    else -> fail("on the pad with a health word")
                }
                assertEquals(want, PadVerdict.of(t, relayed = true).level, "$state h=$h")
            }
        }
    }

    /** What Power off asks, when it cannot be used, and what is said when the board stayed on. */
    @Test
    fun theQuestionOfPowerOff() {
        val cases = file.getValue("powerOff").jsonArray.map { it.jsonObject }
        if (cases.size < 31) fail("the file lost its cases")
        for (one in cases) {
            val name = one.text("name")
            val nowMs = 2_000_000_000L
            val t = telemetry(one)
            val age = freshness(one["fresh"], nowMs).staleAgeSec(nowMs)
            val prompt = PowerOffPrompt("Atlas", t, age, transferring = one.flag("transfer"))
            assertEquals("Power off Atlas?", prompt.title)
            assertEquals(plain(one.getValue("asks")), prompt.lines, name)
            assertEquals(plain(one.getValue("greyed")), PowerOffPrompt.greyed(t, age), name)
            assertEquals(one.text("refused"), PowerOffPrompt.refused(t, age), name)
        }
    }

    /** Whether the board did it, by what it says next. */
    @Test
    fun theWatchOfPowerOff() {
        val cases = file.getValue("powerOffWatch").jsonArray.map { it.jsonObject }
        if (cases.size < 17) fail("the file lost its cases")
        fun ms(time: JsonElement) = 2_000_000_000L + (time.jsonPrimitive.double * 1000).roundToLong()
        for (one in cases) {
            var watch = PowerOffWatch()
            for (step in one.getValue("steps").jsonArray.map { it.jsonArray }) {
                val now = ms(step[0])
                val what = step[1].jsonPrimitive.content
                val on = mapOf("on" to 0x10, "off" to 0, "camera" to 0x30, "file" to 0x10)
                watch = when (what) {
                    "ask" -> watch.asked(now)
                    "answered", "failed" -> watch.answered(failed = what == "failed", now)
                    else -> watch.frame(
                        TelemetryData(flightStatusBits = on[what] ?: fail("unknown step $what")),
                        transferring = what == "file", now,
                    )
                }
            }
            val state = watch.state(ms(one.getValue("until")), transferring = one.flag("transfer"))
            assertEquals(one.text("state"), state.name.lowercase(), one.text("name"))
        }
    }

    // ── Reading a case ───────────────────────────────────────────────────

    /** By its name in the file, "onPad". */
    private fun phase(word: String): DisplayPhase =
        DisplayPhase.entries.single { it.name.replace("_", "").equals(word, ignoreCase = true) }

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

    private fun freshness(fresh: JsonElement?, nowMs: Long): RocketFreshness {
        if (fresh is JsonPrimitive && fresh.content == "never") return RocketFreshness.Lost(null)
        if (fresh !is JsonObject) return RocketFreshness.Live
        fun ms(key: String): Long? = fresh[key]?.jsonPrimitive?.int?.let { it * 1000L }
        ms("paced")?.let { return RocketFreshness.Paced(it, ms("every")!!) }
        ms("stale")?.let { return RocketFreshness.Stale(it) }
        return RocketFreshness.Lost(nowMs - ms("lost")!!)
    }

    private fun plain(e: JsonElement): Any? = when (e) {
        is JsonNull -> null
        is JsonArray -> e.map(::plain)
        is JsonPrimitive -> if (e.isString) e.content else e.booleanOrNull ?: e.double
        is JsonObject -> fail("an object in an expected value")
    }

    private fun value(key: String, row: PinnedRow): Any? {
        fun slot(s: PinnedRow.Slot) = listOf(s.text, s.level.name.lowercase())
        val headline = row.headline
        return when (key) {
            "phase" -> row.phase.word
            "age" -> slot(row.age)
            "pyro" -> slot(row.pyro)
            "battery" -> slot(row.battery)
            "gnss" -> slot(row.gnss)
            "log" -> slot(row.log)
            "verdict" -> row.verdict.headline
            "level" -> row.verdict.level.name.lowercase()
            "more" -> row.verdict.more.toDouble()
            "detail" -> row.verdict.detail
            "line2" -> when (headline) {
                is PinnedRow.Headline.Verdict -> "verdict"
                is PinnedRow.Headline.Flight -> "flight"
                is PinnedRow.Headline.Recovery -> "recovery"
            }
            "altitudeM" -> (headline as PinnedRow.Headline.Flight).altitudeM
            "rateMps" -> (headline as PinnedRow.Headline.Flight).rateMps
            else -> fail("unknown key $key")
        }
    }
}
