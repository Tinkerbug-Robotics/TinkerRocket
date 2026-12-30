package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.SettingsLimits.NotSent
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.fail

/**
 * What the screens say about boards and rockets, against the cases both apps
 * run (tests_cpp/fixtures/app_behavior/board_and_rocket_texts.json, whose
 * `_comment` is the format).  iOS twin: BoardTextCasesTests.swift.
 */
class BoardTextCasesTest {

    @Test
    fun everyCaseOfTheSharedFile() {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("board_and_rocket_texts.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        val cases = Json.parseToJsonElement(f.readText()).jsonObject["cases"]!!.jsonArray.map { it.jsonObject }
        if (cases.size < 99) fail("the file lost its cases")
        val failures = cases.mapNotNull { c ->
            val got = answer(c.text("fn")!!, c["in"]!!.jsonObject)
            if (got == c["out"]) null else "${c.text("name")}:\n  expected ${c["out"]}\n  got      $got"
        }
        println("${f.name}: ${cases.size} cases, ${failures.size} failed")
        if (failures.isNotEmpty()) fail("${failures.size} of ${cases.size} cases failed:\n" + failures.joinToString("\n"))
    }

    private fun answer(fn: String, i: JsonObject): JsonElement = when (fn) {
        "boardLabel" -> json(BoardText.boardLabel(i.family()))
        "boardName" -> json(BoardText.boardName(i.text("name")!!, i.text("hardwareID")!!))
        "boardLine" -> json(BoardText.boardLine(i.family(), i.getValue("boardID").jsonPrimitive.int, i.text("hardwareID")!!))
        "currentRocket" -> json(BoardText.currentRocket(i.text("rocket")))
        "setupTitle" -> json(BoardText.setupTitle(i.family()))
        "scanRow" -> scanRow(i)
        "pyroQuestion" -> {
            val rocket = i.text("rocket")!!
            val rows = BoardText.pyroQuestionRows(i.channels("onBoard"), i.channels("ofRocket"), i.units())
            JsonObject(
                mapOf(
                    "title" to json(BoardText.pyroQuestionTitle(i.text("board")!!)),
                    "message" to json(BoardText.pyroQuestionMessage(rocket)),
                    "send" to json(BoardText.pyroSendRockets(rocket)),
                    "keep" to json(BoardText.PYRO_KEEP_BOARDS),
                    "keepNote" to json(BoardText.pyroKeepNote(rocket)),
                    "same" to json(BoardText.pyroOnBoth("Off")),
                    "rows" to json(
                        rows.joinToString("\n") { "${it.channel}: ${it.onBoard} | ${it.ofRocket}" + if (it.differs) " *" else "" },
                    ),
                ),
            )
        }
        "moveMessage" -> json(
            BoardText.moveMessage(
                rocket = i.text("rocket")!!,
                owned = i.groups("owned"),
                family = i.family(),
                pyro = i.getValue("pyro").jsonArray.map { it.jsonObject }.map { ch ->
                    PyroChannelConfig(
                        enabled = ch.bool("on"),
                        mode = ch.getValue("mode").jsonPrimitive.int,
                        value = ch.getValue("value").jsonPrimitive.float,
                    )
                },
                notSent = i.notSent(),
                connected = i.bool("connected"),
                canTake = i.bool("canTake"),
                otherBoards = i.bool("otherBoards"),
                calibratedElsewhere = i["calibratedElsewhere"]?.jsonPrimitive?.boolean ?: false,
                calibratedIn = i["calibratedIn"]?.jsonPrimitive?.contentOrNull,
                units = UnitSystem.valueOf(i.text("units")!!.uppercase()),
            ),
        )
        "moveTitle" -> json(BoardText.moveTitle(i.text("board")!!, i.text("rocket")!!))
        "alreadyIn" -> json(BoardText.alreadyIn(i.text("board")!!))
        "unassignTitle" -> json(BoardText.unassignTitle(i.text("board")!!, i.text("rocket")!!))
        "unassignMessage" -> json(BoardText.unassignMessage(i.text("rocket")!!))
        "forgetMessage" -> json(BoardText.forgetMessage(i.text("rocket")))
        "lastIn" -> json(BoardText.lastIn(i.text("rocket")!!))
        "erased" -> json(BoardText.erased(i.text("rocket")))
        "scanListNote" -> json(BoardText.SCAN_LIST_NOTE)
        "leftRocket" -> json(BoardText.leftRocket(i.text("board")!!, i.text("rocket")!!))
        "rocketCaption" -> json(BoardText.rocketCaption(i.text("rocket")))
        "waitingToSend" -> json(BoardText.waitingToSend(i.groups("gs"), i.notSent()))
        "settingsCaption" -> json(BoardText.settingsCaption(i.groups("owned"), i.edition(), i.families()))
        "notSetNote" -> json(BoardText.notSetNote(i.groups("owned"), i.edition(), i.families()))
        "settingsNote" -> json(
            BoardText.settingsNote(
                i.getValue("boards").jsonArray.map { it.jsonObject }.map { b ->
                    BoardText.RocketBoard(
                        name = b.text("name")!!,
                        connected = b.bool("connected"),
                        synced = b.bool(if ("synced" in b) "synced" else "connected"),
                        canTake = b.bool("canTake"),
                    )
                },
            ),
        )
        "boardWaiting" -> json(BoardText.boardWaiting(i.text("board")!!, i.groups("gs")))
        "boardsWaiting" -> json(
            BoardText.boardsWaiting(
                i.getValue("owed").jsonArray.map { it.jsonObject }
                    .map { BoardText.Owed(it.text("board")!!, it.groups("gs")) },
                i.notSent(),
            ).takeIf { it.isNotEmpty() }?.joinToString("\n"),
        )
        "savedNote" -> json(BoardText.savedNote(i.text("rocket")!!, i.names("others"), i.names("othersConnected")))
        "notSynced" -> json(BoardText.notSynced(i.text("board")!!))
        "checklistName" -> json(
            BoardText.checklistName(
                i.text("rocket")!!, i.text("board"), i.getValue("another").jsonPrimitive.boolean,
            ),
        )
        "heardName" -> json(
            BoardText.heardName(i.text("name")!!, i.text("record"), i.getValue("boardID").jsonPrimitive.int),
        )
        "card" -> {
            val card = BoardText.card(
                i.bool("identified"), i.text("board")!!, i.text("hardwareID")!!, i.family(), i.text("rocket"),
            )
            JsonObject(mapOf("rocket" to json(card.rocket), "hint" to json(card.hint), "board" to json(card.board)))
        }
        else -> fail("the file has a function this test does not know: $fn")
    }

    /** The case's records as the registry holds them, with the name of each one's rocket by hardware ID. */
    private fun scanRow(i: JsonObject): JsonElement {
        val rockets = mutableMapOf<String, String?>()
        val records = i.getValue("records").jsonArray.map { it.jsonObject }.mapIndexed { n, r ->
            val unitId = "board$n"
            rockets[unitId] = r.text("rocket")
            KnownDevice(
                unitID = unitId,
                name = r.text("name")!!,
                deviceType = when (r.text("type")) {
                    "flightComputer" -> BleDeviceType.ROCKET
                    "baseStation" -> BleDeviceType.BASE_STATION
                    else -> BleDeviceType.UNKNOWN
                },
                fcBoard = when (r.family()) {
                    BoardFamily.BEETLE -> "M2"
                    BoardFamily.MANTIS -> "V10"
                    null -> null
                },
            )
        }
        val row = BoardText.scanRow(i.text("name")!!, records) { rockets[it] }
        val icon = when (row.type) {
            BleDeviceType.ROCKET -> "board"
            BleDeviceType.BASE_STATION -> "baseStation"
            BleDeviceType.UNKNOWN -> "unknown"
        }
        return JsonObject(mapOf("icon" to json(icon), "label" to json(row.label), "rocketLine" to json(row.rocketLine)))
    }

    private fun json(text: String?): JsonElement = text?.let { JsonPrimitive(it) } ?: JsonNull

    private fun JsonObject.text(key: String): String? = getValue(key).jsonPrimitive.contentOrNull
    private fun JsonObject.bool(key: String): Boolean = getValue(key).jsonPrimitive.boolean
    private fun family(name: String?): BoardFamily? = name?.let { BoardFamily.valueOf(it.uppercase()) }
    private fun JsonObject.family(): BoardFamily? = family(text("family"))
    private fun JsonObject.units(): UnitSystem = UnitSystem.valueOf(text("units")!!.uppercase())

    /** Channels 1 to 4, each with the limits the case gives it. */
    private fun JsonObject.channels(key: String): List<PyroChannelConfig> =
        getValue(key).jsonArray.map { it.jsonObject }.map { ch ->
            PyroChannelConfig(
                enabled = ch.bool("on"),
                mode = ch.getValue("mode").jsonPrimitive.int,
                value = ch.getValue("value").jsonPrimitive.float,
                maxTiltDeg = ch["tilt"]?.jsonPrimitive?.int ?: 0,
                maxTiltEverDeg = ch["tiltEver"]?.jsonPrimitive?.int ?: 0,
                minHeightM = ch["height"]?.jsonPrimitive?.float ?: 0f,
                minClimbMps = ch["climb"]?.jsonPrimitive?.float ?: 0f,
                untilTiltOn = ch["until"]?.jsonPrimitive?.boolean ?: false,
                untilTiltDeg = ch["untilTilt"]?.jsonPrimitive?.int ?: 0,
                untilMaxDelayS = ch["untilMax"]?.jsonPrimitive?.float ?: 0f,
            )
        }
    private fun JsonObject.families(): List<BoardFamily?> =
        getValue("families").jsonArray.map { family(it.jsonPrimitive.contentOrNull) }
    private fun JsonObject.edition(): AppEdition = AppEdition.valueOf(text("edition")!!.uppercase())
    private fun JsonObject.groups(key: String): Set<ConfigGroup> =
        getValue(key).jsonArray.map { groupStoredAs(it.jsonPrimitive.content) }.toSet()

    // An older case leaves these out: none.
    private fun JsonObject.names(key: String): List<String> =
        this[key]?.jsonArray.orEmpty().map { it.jsonPrimitive.content }
    private fun JsonObject.notSent(): List<NotSent> = this["notSent"]?.jsonArray.orEmpty().map { it.jsonObject }
        .map { NotSent(groupStoredAs(it.text("group")!!), it.text("why")!!) }

    // ── What the cases do not have ───────────────────────────────────────

    /** The label is the family the registry's record says, and a base station's firmware names none. */
    @Test
    fun aRegistryRecordsLabel() {
        fun label(d: KnownDevice) = BoardText.boardLabel(d.boardFamily)
        val board = KnownDevice(unitID = "A1B2C3D4", deviceType = BleDeviceType.ROCKET)
        assertEquals("Beetle", label(board.copy(fcBoard = "M2")))
        assertEquals("Beetle", label(board.copy(ocFirmware = "ab12cd34-m3+20261001-0900")))
        assertEquals("Mantis", label(board.copy(ocBoard = "V10")))
        assertEquals("Flight computer", label(board))
        assertNull(board.copy(deviceType = BleDeviceType.BASE_STATION, ocFirmware = "ab12cd34-m2+20261001-0900").boardFamily)
        assertNull(board.copy(deviceType = BleDeviceType.UNKNOWN, fcBoard = "M2").boardFamily)
    }

    /** A record's name is empty until its board has said one: no scan result is that board. */
    @Test
    fun aScanResultWithNoNameIsNoKnownBoard() {
        val board = KnownDevice(unitID = "A1B2C3D4", name = "", deviceType = BleDeviceType.ROCKET, fcBoard = "M2")
        assertEquals(
            BoardText.ScanRow(BleDeviceType.UNKNOWN, "TinkerRocket device"),
            BoardText.scanRow("", listOf(board)) { "Atlas" },
        )
    }

    /** A new name waits for the board: until it has taken it, it advertises the one it has. */
    @Test
    fun aRenamedBoard_isFoundByTheNameItStillAdvertises() {
        val board = KnownDevice(
            unitID = "A1B2C3D4", name = "Bench 2", pendingName = "Bench 3",
            deviceType = BleDeviceType.ROCKET, fcBoard = "M2",
        )
        fun row(name: String) = BoardText.scanRow(name, listOf(board), mapOf("A1B2C3D4" to "Atlas")::get)
        assertEquals(BoardText.ScanRow(BleDeviceType.ROCKET, "Beetle", "Current Rocket: Atlas"), row("Bench 2"))
        assertEquals(BoardText.ScanRow(BleDeviceType.UNKNOWN, "TinkerRocket device"), row("Bench 3"))
    }

    /** Of two boards connected directly the syncer has one: it comes first, whatever their order in the rocket. */
    @Test
    fun ofTwoConnectedBoardsTheNoteNamesTheSyncedOneFirst() {
        fun note(canTake: Boolean) = BoardText.settingsNote(
            listOf(
                BoardText.RocketBoard("Bench 2", connected = true, synced = false, canTake = false),
                BoardText.RocketBoard("Bench 3", connected = true, synced = true, canTake = canTake),
            ),
        )
        val other = "Bench 2 is connected but not synced: changes are sent to it once you tap its rocket on the dashboard."
        assertEquals("Bench 3 is connected: changes are sent to it now. $other", note(canTake = true))
        assertEquals(
            "Bench 3 is connected but can't take changes yet. They are sent as soon as it can. $other",
            note(canTake = false),
        )
    }

    /** A board can be in My Devices under no name yet: the radio's number says more than an empty line. */
    @Test
    fun aBoardHeardWhoseRecordHasNoNameGoesByItsNumber() {
        assertEquals("Board ID 3", BoardText.heardName("", "", 3))
    }
}
