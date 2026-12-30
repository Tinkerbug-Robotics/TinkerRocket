package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.PadCalState
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import org.junit.jupiter.api.io.TempDir
import java.io.File
import java.util.UUID
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.fail

/**
 * The starter checklist, the add menu, the words of a held step, the line on a
 * main set above the expected apogee, and when a calibration was made, against
 * the cases both apps share (tests_cpp/fixtures/app_behavior/checklist.json,
 * whose `_comment` is the format).  iOS twin: ChecklistCasesTests.swift.
 */
class ChecklistCasesTest {

    @TempDir lateinit var tmp: File

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("checklist.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(key: String, atLeast: Int): List<JsonObject> {
        val cases = file.getValue(key).jsonArray.map { it.jsonObject }
        if (cases.size < atLeast) fail("the file lost its $key cases")
        return cases
    }

    private fun JsonObject.text(key: String): String? = get(key)?.jsonPrimitive?.contentOrNull
    private fun texts(list: JsonElement): List<String?> = list.jsonArray.map { it.jsonPrimitive.contentOrNull }

    @Test
    fun theStarterSteps() {
        assertEquals(
            file.getValue("starter").jsonArray.map(::texts),
            PreflightStarter.steps.map { listOf(it.kind.wire, it.title) },
        )
        // An auto step says what it checks, as one from the add menu does.
        for (step in PreflightStarter.steps.filter { it.kind.isAuto }) assertEquals(step.kind.defaultDetail, step.detail)
    }

    /** The Step Menu is every rocket's: a step it has already is used, not made again. */
    @Test
    fun theStarterList_usesTheStepsThatAreThere() {
        for (one in cases("starterOver", atLeast = 3)) {
            val name = one.text("name")
            val store = PreflightStore(tmp.resolve(UUID.randomUUID().toString())).also { it.migrateToStepMenu(emptyList()) }
            for ((kind, title) in one.getValue("menu").jsonArray.map(::texts)) {
                store.addMasterItem(
                    PreflightItem(title = title!!, kind = PreflightItemKind.entries.first { it.wire == kind }),
                )
            }
            val list = ChecklistId(UUID.randomUUID(), "BOARD1")

            store.useStarterList(list)
            assertEquals(texts(one.getValue("steps")), store.effectiveItems(list).map { it.title }, name)
            assertEquals(texts(one.getValue("menuAfter")), store.master.value.items.map { it.title }, name)

            // Only an empty list is filled, and a second board's steps are the same ones.
            val ids = store.effectiveItems(list).map { it.id }
            store.unassign(ids[1], list)
            store.useStarterList(list)
            assertEquals(ids - ids[1], store.effectiveItems(list).map { it.id }, "$name: not over a list with steps")
            val other = ChecklistId(UUID.randomUUID(), "BOARD2")
            store.useStarterList(other)
            assertEquals(ids, store.effectiveItems(other).map { it.id }, name)
            assertEquals(texts(one.getValue("menuAfter")), store.master.value.items.map { it.title }, "$name: nothing twice")
        }
    }

    @Test
    fun whatAnAddMenuOffers() {
        val want = file.getValue("addable").jsonObject
        for (edition in AppEdition.entries) for (family in BoardFamily.entries + null) {
            val features = AppFeatures(edition, family)
            assertEquals(
                texts(want.getValue(if (features.camera) "camera" else "noCamera")),
                PreflightItemKind.addable(features).map { it.wire }, "$edition $family",
            )
        }
        assertEquals(false, AppFeatures(AppEdition.DEV, BoardFamily.BEETLE).camera)
        assertEquals(true, AppFeatures(AppEdition.DEV, BoardFamily.MANTIS).camera)
    }

    @Test
    fun theWordsOfAHeldStep() {
        for (one in cases("held", atLeast = 2)) {
            assertEquals(one.text("text"), PreflightChecklist.heldText(one.text("at")!!, one.text("note")))
        }
    }

    @Test
    fun aMainAboveTheExpectedApogee() {
        for (one in cases("aboveApogee", atLeast = 10)) {
            val name = one.text("name")
            val units = if (one.text("units") == "metric") UnitSystem.METRIC else UnitSystem.IMPERIAL
            val apogee = one.getValue("apogeeFt").jsonPrimitive.doubleOrNull
            val channels = one.getValue("channels").jsonArray.map { it.jsonObject }.map { c ->
                PyroChannelConfig(
                    enabled = c.getValue("enabled").jsonPrimitive.boolean,
                    mode = c.getValue("mode").jsonPrimitive.int,
                    value = c.getValue("value").jsonPrimitive.float,
                )
            }
            assertEquals(texts(one.getValue("editor")), channels.map { AboveApogee.editorLine(it, apogee, units) }, name)
            assertEquals(one.text("checklist"), AboveApogee.checklistLine(channels, apogee, units), name)
        }
        assertNull(AboveApogee.editorLine(null, 100.0, UnitSystem.IMPERIAL), "a height that is no number yet")
    }

    @Test
    fun whenACalibrationWasMade() {
        for (one in cases("magNote", atLeast = 3)) {
            assertEquals(
                one.text("text"),
                BoardCalibration.magNote(one.text("date")!!, rocket = one.text("rocket"), current = one.text("current")),
            )
        }
        for (one in cases("gyroNote", atLeast = 8)) {
            val state = one.text("state")?.let { PadCalState.valueOf(it.uppercase()) }
            val calibrated = one.getValue("calibrated").takeIf { it != JsonNull }?.jsonPrimitive?.booleanOrNull
            assertEquals(one.text("text"), BoardCalibration.gyroNote(calibrated, state), "$one")
        }
    }
}
