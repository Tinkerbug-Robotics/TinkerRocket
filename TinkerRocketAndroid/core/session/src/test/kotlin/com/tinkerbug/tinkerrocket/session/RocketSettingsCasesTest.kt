package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import org.junit.jupiter.api.Test
import java.io.File
import java.util.UUID
import kotlin.io.path.createTempDirectory
import kotlin.math.abs
import kotlin.test.fail

/**
 * What the app does with a board's settings, step by step: the cases both apps
 * replay (tests_cpp/fixtures/app_behavior/rocket_settings_sync.json, whose
 * `_comment` is the format).  The real store over real files, the real syncer,
 * and the real [DeviceSession] fed the board's JSON as Bluetooth delivers it.
 * After every step everything is compared, so what a case does not name must
 * not have changed.  iOS twin: RocketSettingsCasesTests.swift.
 *
 * ROCKET_SETTINGS_CASES in the environment names another file in the same
 * format to run instead.
 */
class RocketSettingsCasesTest {

    @Test
    fun everyCase() {
        val other = System.getenv("ROCKET_SETTINGS_CASES")?.takeIf { it.isNotEmpty() }?.let { File(it) }
        val file = other
            ?: File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("rocket_settings_sync.json")
        if (!file.isFile) fail("missing cases at ${file.absolutePath}")
        val cases = RocketSettingsCases(Json.parseToJsonElement(file.readText()).jsonObject)
        if (cases.all.size < if (other == null) 88 else 1) fail("the file lost its cases")
        val failures = mutableListOf<String>()
        for ((name, steps) in cases.all) {
            try {
                runTest { RocketSettingsReplay(this, cases).use { it.run(steps) } }
            } catch (e: Throwable) {
                failures += "$name: ${e.message ?: e}"
            }
        }
        println("${file.name}: ${cases.all.size} cases, ${failures.size} failed")
        if (failures.isNotEmpty()) {
            fail("${failures.size} of ${cases.all.size} cases failed, the first of them:\n" + failures.take(20).joinToString("\n"))
        }
    }
}

private class RocketSettingsCases(o: JsonObject) {
    class Board(val unitId: String, val family: BoardFamily, val identity: String)

    val boards: Map<String, Board> = o.obj("boards").mapValues { (_, b) ->
        val board = b.jsonObject
        // Without its type, which the device's name does not tell either: a
        // rocket's calibrations are read, and no case has those commands.
        val identity = JsonObject(board.obj("identity") - "dt")
        Board(board.text("unitID"), BoardFamily.valueOf(board.text("family").uppercase()), identity.toString())
    }
    val telemetry: Map<String, String> = o.obj("telemetry").mapValues { it.value.toString() }
    val frames: Map<String, String> = o.obj("frames").mapValues { it.value.toString() }
    val values: Map<ConfigGroup, JsonObject> =
        o.obj("values").entries.associate { (g, contents) -> groupStoredAs(g) to contents.jsonObject }
    val all: List<Pair<String, List<JsonObject>>> = o.getValue("cases").jsonArray.map { c ->
        c.jsonObject.text("name") to c.jsonObject.getValue("steps").jsonArray.map { it.jsonObject }
    }

    /**
     * The settings-file fields content [key] of [group] stands for.  The cases
     * name them as iOS does, whose files have other names for three of an
     * ascent channel's limits.
     */
    fun fields(group: ConfigGroup, key: String): Map<String, JsonElement> =
        values.getValue(group).obj(key).mapKeys { (name, _) ->
            name.replace("AscentMinHeightM", "MinHeightM").replace("AscentMinClimbMps", "MinClimbMps")
                .replace("UntilOn", "UntilTiltOn")
        }

    fun board(name: String): Board = boards.getValue(name)
}

@OptIn(ExperimentalCoroutinesApi::class)
private class RocketSettingsReplay(
    private val test: TestScope,
    private val cases: RocketSettingsCases,
) : AutoCloseable {

    // ── The app ──────────────────────────────────────────────────────────

    private val directory = createTempDirectory("rocket-settings").toFile()
    private val prefs = Prefs()
    private var store = startStore()
    private var syncer = startSyncer()
    private var leftOpen = LeftOpenSettings()
    private var link: Link? = null
    private var hold = false

    /** The case's names for the rockets. */
    private val rocketIds = mutableMapOf<String, UUID>()

    private class Link(val board: String, val firmware: FakeFirmware, val session: DeviceSession) {
        /** So many of the firmware's commands belong to earlier steps. */
        var commandsSeen = firmware.commandFrames.size

        /** The board's last telemetry frame. */
        var telemetry: String? = null
    }

    private class Prefs : ActiveProfileStorage {
        var active: String? = null
        var rocketOfBoard: String? = null
        var migrated = false

        override fun loadActiveId(): String? = active
        override fun saveActiveId(id: String?) { active = id }
        override fun loadRocketOfBoardJson(): String? = rocketOfBoard
        override fun loadRocketsMigrated(): Boolean = migrated
        override fun saveRocketsMigrated(done: Boolean) { migrated = done }
    }

    private fun startStore() = RocketProfileStore(
        directory, prefs,
        family = { unitId -> cases.boards.values.firstOrNull { it.unitId == unitId }?.family },
        nowMs = { test.currentTime },
    )

    private fun startSyncer() = ActiveRocketSyncer(test.backgroundScope).also { it.settingsHold = { hold } }

    override fun close() {
        directory.deleteRecursively()
    }

    // ── What the case expects ────────────────────────────────────────────

    private class ExpectedRocket(var owned: Set<ConfigGroup>, var values: Map<String, JsonElement>) {
        val settings: RocketProfile get() = settingsOf(values)
    }

    private data class ExpectedBoard(
        val rocket: String = NONE,
        val last: String = NONE,
        val owed: List<String> = emptyList(),
    )

    private val rockets = mutableMapOf<String, ExpectedRocket>()
    private val boards = cases.boards.mapValues { ExpectedBoard() }.toMutableMap()
    private var state = "idle"

    fun run(steps: List<JsonObject>) {
        steps.forEachIndexed { i, step ->
            val differences = try {
                play(step, first = i == 0)
                test.runCurrent()
                compare(step["expect"]?.jsonObject ?: JsonObject(emptyMap()))
            } catch (e: Exception) {
                throw AssertionError("step ${i + 1} of ${steps.size}: $step\n  $e", e)
            }
            if (differences.isNotEmpty()) {
                fail("step ${i + 1} of ${steps.size}: $step\n" + differences.joinToString("\n") { "  $it" })
            }
        }
    }

    // ── The steps ────────────────────────────────────────────────────────

    private fun play(step: JsonObject, first: Boolean) {
        when (val action = step.text("do")) {
            "addRocket" -> rocketIds[step.text("rocket")] = store.addRocket(step.text("rocket")).id
            "deleteRocket" -> store.deleteRocket(rocketId(step))
            "duplicateRocket" -> {
                rocketIds[step.text("copy")] = store.duplicateRocket(rocketId(step))!!.id
                // Its values are the other's, the ones no content names too.
                rockets[step.text("copy")] = ExpectedRocket(emptySet(), rockets.getValue(step.text("rocket")).values)
            }
            "move" -> store.moveBoard(unitId(step), rocketId(step))
            "unassign" -> store.unassignBoard(unitId(step))
            "edit" -> {
                val fields = cases.fields(groupStoredAs(step.text("group")), step.text("value"))
                store.edit(rocketId(step), own = step.names("own").map { groupStoredAs(it) }.toSet()) {
                    settingsOf(fieldsOf(it) + fields, over = it)
                }
            }
            "sendAll" -> {
                syncer.sendAllSettings()
                leaveCalibrationsOut(link!!.session)
            }
            "connect" -> connect(step.text("board"), held = step.flag("hold"))
            "identity" -> receive(cases.board(link!!.board).identity)
            "telemetry" -> {
                link!!.telemetry = cases.telemetry.getValue(step.text("power"))
                receive(link!!.telemetry!!)
            }
            "frames" -> receive(*step.names("frames").map { cases.frames.getValue(it) }.toTypedArray())
            "command" -> link!!.session.sendCommandFrame(byteArrayOf(step.number("id").toByte(), 1))
            "ack" -> {
                val write = step.number("write")
                if (step.flag("failed")) link!!.firmware.failWrite(write) else link!!.firmware.acknowledgeWrites(write)
            }
            "pass" -> pass(step.number("ms"), silent = step.flag("silent"))
            "download" -> link!!.session.setDownloading(step.flag("on"))
            "hold" -> {
                hold = step.flag("on")
                syncer.refresh()
            }
            "answer" -> {
                check(syncer.pyroQuestion.value != null) { "nothing is asked" }
                syncer.answerPyro(keepBoards = step.text("keep") == "board")
            }
            "disconnect" -> disconnect()
            "restart" -> restart()
            "olderBuild" -> {
                check(first) { "an older build's files come before anything else" }
                writeOlderBuild(step)
                restart()
            }
            else -> error("a step this test does not know: $action")
        }
    }

    private fun rocketId(step: JsonObject): UUID = rocketIds.getValue(step.text("rocket"))
    private fun unitId(step: JsonObject): String = cases.board(step.text("board")).unitId

    private fun connect(board: String, held: Boolean) {
        check(link == null) { "still connected" }
        hold = held
        val firmware = FakeFirmware(test.backgroundScope).apply {
            answersCommands = false
            holdsAcknowledgementOf = { it[0] in GROUP_OF_COMMAND || it[0] in OTHER_COMMANDS }
        }
        val session = DeviceSession(
            scope = test.backgroundScope, transport = firmware, connectedDeviceName = "Atlas",
            clock = { test.currentTime }, leftOpenSettings = leftOpen,
        )
        session.start()
        // The session's own request for the readback is past: no case counts it.
        test.advanceTimeBy(CONNECT_MS)
        check(firmware.commandFrames.any { it.isRequest }) { "the session has not asked for the readback" }
        leaveCalibrationsOut(session)
        link = Link(board, firmware, session)
        syncer.attach(session, store)
    }

    /** They are not in the cases, and their commands would take the board's time too: as if they had been synced. */
    private fun leaveCalibrationsOut(session: DeviceSession) {
        session.updateSettingsLink { it.copy(calibrationsSynced = true) }
    }

    private fun receive(vararg frames: String) {
        val firmware = link!!.firmware
        frames.forEach { firmware.emitTelemetryJson(it) }
        check(firmware.droppedNotifications == 0) { "the link takes no telemetry" }
    }

    /** Time goes by.  The board repeats its telemetry in it, unless it is [silent]. */
    private fun pass(ms: Int, silent: Boolean) {
        check(ms % TICK_MS == 0) { "$ms ms is no number of ticks" }
        repeat(ms / TICK_MS) {
            test.advanceTimeBy(TICK_MS.toLong())
            if (!silent) link!!.telemetry?.let { receive(it) }
            test.runCurrent()
        }
    }

    /** As the fleet does it: the link drops, and the session ends with it. */
    private fun disconnect() {
        link!!.session.close()
        syncer.detach()
        link = null
    }

    private fun restart() {
        check(link == null) { "still connected" }
        store = startStore()
        syncer = startSyncer()
        leftOpen = LeftOpenSettings()
    }

    /** The files and preferences of a build from before 2026-12-22, as it wrote them. */
    private fun writeOlderBuild(step: JsonObject) {
        fun write(folder: String, id: UUID, text: String) =
            directory.resolve(folder).apply { mkdirs() }.resolve("${id.toString().uppercase()}.json").writeText(text)

        for (name in step.names("rockets")) {
            val id = UUID.randomUUID()
            rocketIds[name] = id
            write("rockets", id, RocketCodec.encode(Rocket.makeDefault(name, 0L).copy(id = id)))
        }
        for (r in step.getValue("records").jsonArray.map { it.jsonObject }) {
            val id = UUID.fromString(r.text("id"))
            val record = fieldsOf(RocketProfile.makeDefault(r.text("name"), 0L)).toMutableMap()
            for ((group, key) in r.obj("values")) record += cases.fields(groupStoredAs(group), key.jsonPrimitive.content)
            record -= "ownedGroups"
            record["id"] = jsonOf(id)
            record["createdAt"] = appleDate(0L)
            record["updatedAt"] = appleDate(r.getValue("updatedAt").jsonPrimitive.int * 1000L)
            r["rocket"]?.jsonPrimitive?.takeIf { it.isString }?.let { record["rocketId"] = jsonOf(rocketIds.getValue(it.content)) }
            r["board"]?.jsonPrimitive?.takeIf { it.isString }
                ?.let { record["lastUsedUnitID"] = JsonPrimitive(cases.board(it.content).unitId) }
            record["pendingGroups"] = r.getValue("queue")
            r["readAt"]?.jsonPrimitive?.doubleOrNull?.let { record["boardReadAt"] = appleDate((it * 1000).toLong()) }
            write("rocket_profiles", id, JsonObject(record).toString())
        }
        prefs.migrated = true
        prefs.rocketOfBoard = JsonObject(
            step.obj("map").entries.associate { (board, rocket) ->
                cases.board(board).unitId to jsonOf(rocketIds.getValue(rocket.jsonPrimitive.content))
            },
        ).toString()
    }

    // ── Comparing ────────────────────────────────────────────────────────

    /** Everything that is not as it was, or as [expect] says it is now. */
    private fun compare(expect: JsonObject): List<String> {
        check(expect.keys.all { it in EXPECTATIONS }) { "an expectation this test does not know" }
        expect["state"]?.let { state = it.jsonPrimitive.content }
        for ((name, change) in expect["boards"]?.jsonObject.orEmpty()) {
            val now = change.jsonObject
            val was = boards.getValue(name)
            boards[name] = ExpectedBoard(
                rocket = now["rocket"]?.jsonPrimitive?.content ?: was.rocket,
                last = now["last"]?.jsonPrimitive?.content ?: was.last,
                owed = if ("owed" in now) now.names("owed") else was.owed,
            )
        }
        for ((name, change) in expect["rockets"]?.jsonObject.orEmpty()) {
            if (change is JsonPrimitive) {
                check(change.content == "deleted")
                rockets.remove(name)
                continue
            }
            val rocket = rockets.getOrPut(name) { ExpectedRocket(emptySet(), configFields(DEFAULTS)) }
            rocket.owned += change.jsonObject.names("own").map { groupStoredAs(it) }
            for ((group, key) in change.jsonObject["set"]?.jsonObject.orEmpty()) {
                rocket.values += cases.fields(groupStoredAs(group), key.jsonPrimitive.content)
            }
        }

        val differences = mutableListOf<String>()
        fun differs(what: String, expected: Any?, got: Any?) {
            if (expected != got) differences += "$what: expected $expected, got $got"
        }

        val rocketNow = link?.let { rockets[boards.getValue(it.board).rocket] }
        val written = link?.let { l ->
            l.firmware.commandFrames.drop(l.commandsSeen).also { l.commandsSeen += it.size }
        }.orEmpty()
        compareSent(expect.names("sent"), written.filter { it[0] in GROUP_OF_COMMAND }, rocketNow, differences)
        differs("asks", expect["asks"]?.jsonPrimitive?.int ?: 0, written.count { it.isRequest })
        differs("state", state, nameOf(syncer.syncState.value, rocketNow))

        val names = rocketIds.entries.associate { (name, id) -> id to name }
        for ((name, expected) in boards) {
            val record = store.boards.value[cases.board(name).unitId] ?: BoardRecord()
            val got = ExpectedBoard(
                rocket = record.rocketId?.let { names[it] } ?: NONE,
                last = record.lastRocketId?.takeIf { store.rocket(it) != null }?.let { names[it] } ?: NONE,
                owed = ConfigGroup.entries.filter { it in record.owed }.map { it.storedName },
            )
            differs("board $name", expected, got)
        }

        differs("rockets", rockets.keys, store.rockets.value.mapTo(mutableSetOf()) { names[it.id] })
        differs("settings", rockets.size, store.profiles.value.size)
        for ((name, expected) in rockets) {
            val settings = store.settingsOf(rocketIds.getValue(name)) ?: continue
            differs("$name owns", expected.owned.sorted(), settings.ownedGroups.sorted())
            val got = configFields(settings)
            for (field in expected.values.keys + got.keys) {
                if (!alike(expected.values[field], got[field])) differs("$name $field", expected.values[field], got[field])
            }
        }
        return differences
    }

    /** The settings commands of this step: the groups in order, and each one's payload. */
    private fun compareSent(
        expected: List<String>, sent: List<ByteArray>, rocket: ExpectedRocket?, differences: MutableList<String>,
    ) {
        val groups = sent.map { GROUP_OF_COMMAND.getValue(it[0]) }
        if (groups.map { it.storedName } != expected) {
            differences += "sent: expected $expected, got $groups"
            return
        }
        for ((group, frame) in groups.zip(sent)) {
            val should = ConfigGroups.frame(group, rocket!!.settings)
            if (!frame.contentEquals(should)) {
                differences += "sent $group: expected ${should?.toList()}, got ${frame.toList()}"
            }
        }
    }

    /** The state as the cases write it, with the groups its text names. */
    private fun nameOf(state: SyncState, rocket: ExpectedRocket?): String {
        fun Collection<ConfigGroup>.csv() = sorted().joinToString(",") { it.storedName }
        return when (state) {
            SyncState.Idle -> "idle"
            SyncState.Reading -> "reading"
            is SyncState.OtherBoard -> "otherBoard:" + state.name
            is SyncState.NeedsRocket -> "needsRocket" + state.reason?.let { ":" + it.name.lowercase() }.orEmpty()
            is SyncState.WaitingForPower -> "waitingForPower:" + state.groups.csv()
            is SyncState.WaitingInFlight -> "waitingInFlight:" + state.groups.csv()
            is SyncState.WaitingForDownload -> "waitingForDownload:" + state.groups.csv()
            is SyncState.Sending -> "sending:" + state.groups.csv()
            SyncState.ConfirmingPyro -> "confirming:PYRO"
            SyncState.AsksPyro -> "asks:PYRO"
            SyncState.Synced -> "synced"
            is SyncState.Failed -> nameOf(state.message, rocket)
        }
    }

    /** What failed, by the text: that has to be the one for these groups, word for word. */
    private fun nameOf(message: String, rocket: ExpectedRocket?): String {
        if (message == ActiveRocketSyncer.HELD_TEXT) return "failed:held"
        val refused = rocket?.settings?.let { settings ->
            ConfigGroup.entries.firstOrNull { SettingsLimits.notSentText(it, settings) == message }
        }
        if (refused != null) return "failed:refused:${refused.storedName}"
        val named = message.substringAfter(": ").substringBefore(". ").split(", ")
        val notTaken = ConfigGroup.entries.filter { ConfigGroups.label(it) in named }
        if (ActiveRocketSyncer.writeFailedText(notTaken) != message) return "failed: $message"
        return "failed:notTaken:" + notTaken.joinToString(",") { it.storedName }
    }

    private companion object {
        const val NONE = "none"

        /** One step of the board's time. */
        const val TICK_MS = 1250

        /** By then a session has made its connect choreography. */
        const val CONNECT_MS = 1100L

        val EXPECTATIONS = setOf("sent", "asks", "state", "boards", "rockets")

        val DEFAULTS = RocketProfile.makeDefault("", 0L)

        /** Which group a command carries, by its first byte. */
        val GROUP_OF_COMMAND: Map<Byte, ConfigGroup> =
            ConfigGroup.entries.associateBy { ConfigGroups.frame(it, DEFAULTS)!![0] }

        /** Those of a "command" step: a servo test's angles, and the test of a pyro channel. */
        val OTHER_COMMANDS = setOf(BleCommandId.SERVO_TEST.toByte(), BleCommandId.PYRO_CONT_TEST.toByte())

        /** What a settings file holds besides the config groups' fields. */
        val META = setOf(
            "id", "name", "notes", "createdAt", "updatedAt", "ownedGroups",
            "drogueRateFps", "mainRateFps", "mainDeployAltAglFt", "hasDrogue",
        )

        val ByteArray.isRequest: Boolean get() = this[0].toInt() == BleCommandId.REQUEST_CONFIG

        fun fieldsOf(settings: RocketProfile): Map<String, JsonElement> =
            Json.parseToJsonElement(RocketProfileCodec.encode(settings)).jsonObject

        fun configFields(settings: RocketProfile): Map<String, JsonElement> = fieldsOf(settings) - META

        fun settingsOf(fields: Map<String, JsonElement>, over: RocketProfile = DEFAULTS): RocketProfile =
            RocketProfileCodec.decode(JsonObject(fieldsOf(over) + fields).toString(), 0L)!!

        /** The same value: numbers within 0.0001, a waypoint whatever its id. */
        fun alike(a: JsonElement?, b: JsonElement?): Boolean = when {
            a is JsonObject && b is JsonObject -> (a.keys + b.keys - "id").all { alike(a[it], b[it]) }
            a is JsonArray && b is JsonArray -> a.size == b.size && a.zip(b).all { (x, y) -> alike(x, y) }
            a is JsonPrimitive && b is JsonPrimitive -> {
                val (x, y) = a.doubleOrNull to b.doubleOrNull
                if (x != null && y != null && !a.isString && !b.isString) abs(x - y) <= 0.0001 else a == b
            }
            else -> a == b
        }
    }
}

/** The group a shared case names: by the name it is stored under. */
internal fun groupStoredAs(name: String): ConfigGroup = ConfigGroup.entries.first { it.storedName == name }

private fun JsonObject.obj(key: String): JsonObject = getValue(key).jsonObject
private fun JsonObject.text(key: String): String = getValue(key).jsonPrimitive.also { require(it.isString) }.content
private fun JsonObject.number(key: String): Int = getValue(key).jsonPrimitive.int

/** The switch under [key]; off where there is no such key. */
private fun JsonObject.flag(key: String): Boolean = this[key]?.jsonPrimitive?.let { it.booleanOrNull!! } ?: false

/** The strings under [key]; none where there is no such key. */
private fun JsonObject.names(key: String): List<String> = this[key]?.jsonArray?.map { it.jsonPrimitive.content }.orEmpty()
