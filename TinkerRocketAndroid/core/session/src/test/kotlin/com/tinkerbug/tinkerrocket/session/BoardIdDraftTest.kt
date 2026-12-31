package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.int
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.fail

/**
 * The box a Board ID is changed in, against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/board_id.json, whose `_comment` is the
 * format).  iOS twin: BoardIDDraftTests.swift.
 */
class BoardIdDraftTest {

    private val file by lazy { sharedCases("board_id.json") }

    @Test
    fun theSharedCases() {
        val others = listOf(1 to "Beetle", 4 to "Backup", 4 to "Spare")
        val cases = file.getValue("cases").jsonArray.map { it.jsonObject }
        if (cases.size < 14) fail("the file lost its cases")
        for (one in cases) {
            val name = one.getValue("name").jsonPrimitive.content
            var draft = BoardIdDraft.of(one.getValue("current").jsonPrimitive.int, one["free"]?.jsonPrimitive?.int ?: 9)
            one["type"]?.let { draft = draft.copy(text = it.jsonPrimitive.content) }
            assertEquals(one.getValue("shows").jsonPrimitive.contentOrNull, draft.text, name)
            assertEquals(one.getValue("saves").jsonPrimitive.intOrNull, draft.value.takeIf { draft.canSave }, name)
            assertEquals(one.getValue("refused").jsonPrimitive.boolean, draft.caption(connected = true).second, name)
            assertEquals(one.getValue("taken").jsonPrimitive.contentOrNull, draft.takenBy(others), name)
        }
    }

    @Test
    fun theWords() {
        val draft = BoardIdDraft(3, "3")
        val words = mapOf(
            "title" to BoardIdText.TITLE,
            "change" to BoardIdText.CHANGE,
            "notSet" to BoardIdText.label(0, queued = false),
            "set" to BoardIdText.label(3, queued = false),
            "queued" to BoardIdText.label(3, queued = true),
            "refused" to draft.copy(text = "0").caption(connected = true).first,
            "connected" to draft.caption(connected = true).first,
            "offline" to draft.caption(connected = false).first,
        )
        assertEquals(file.getValue("texts").jsonObject.mapValues { it.value.jsonPrimitive.content }, words)
    }
}
