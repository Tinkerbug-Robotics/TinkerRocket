package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * A board's file list, a page at a time, and the flight ID in a rocket's
 * entries (#1144, #2210), against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/file_list_paging.json). iOS twin:
 * FileListPagingTests.swift.
 */
class FileListPagingTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("file_list_paging.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(list: String, atLeast: Int): List<JsonObject> {
        val cases = file.getValue(list).jsonArray.map { it.jsonObject }
        assertTrue(cases.size >= atLeast, "$list lost its cases")
        return cases
    }

    private fun JsonObject.int(k: String) = getValue(k).jsonPrimitive.int
    private fun JsonObject.text(k: String) = getValue(k).jsonPrimitive.content
    private fun JsonObject.ints(k: String) = getValue(k).jsonArray.map { it.jsonPrimitive.int }

    @Test
    fun `the page size to ask for`() {
        for (c in cases("perPage", 11)) {
            // The fixture gives what one notification carries: the MTU less 3.
            val asked = FilePageNavigator.perPageForMtu(
                c.int("budget") + 3, c.getValue("baseStation").jsonPrimitive.boolean)
            assertEquals(c.int("expect"), asked, c.text("name"))
        }
    }

    @Test
    fun `a full page and whether another follows`() {
        for (c in cases("paging", 8)) {
            val name = c.text("name")
            val full = c.ints("full")
            val more = c.getValue("more").jsonArray.map { it.jsonPrimitive.boolean }
            var largest = 0
            c.ints("served").forEachIndexed { i, count ->
                largest = FilePageNavigator.observePageSize(largest, count)
                val size = FilePageNavigator.fullPageSize(c.int("asked"), largest)
                assertEquals(full[i], size, "$name, page ${i + 1}")
                val page = FileListPage(List(count) { FileInfo("flight_$it.bin", 1L) }, pageSize = size)
                assertEquals(more[i], page.hasMore, "$name, page ${i + 1}")
            }
            val size = FilePageNavigator.fullPageSize(c.int("asked"), largest)
            assertEquals(c.int("pages"), FilePageNavigator.totalPages(c.int("flights"), size), name)
        }
    }

    @Test
    fun `the flight ID in an entry`() {
        for (c in cases("entries", 5)) {
            val name = c.text("name")
            val page = assertNotNull(FileListPage.decode(c.text("page")), name)
            assertEquals(c.getValue("names").jsonArray.map { it.jsonPrimitive.content }, page.files.map { it.name }, name)
            val ids = c.getValue("flightIds").jsonArray.map { if (it is JsonNull) null else it.jsonPrimitive.int }
            assertEquals(ids, page.files.map { it.flightId }, name)
        }
    }

    /** A list the app cannot read is still refused whole: only the ID is forgiven. */
    @Test
    fun `a bad name or size still fails the page`() {
        for (page in listOf("""[{"name":"a.bin","size":-1}]""", """[{"name":7,"size":1}]""", """[{"size":1}]""")) {
            assertNull(FileListPage.decode(page), page)
        }
    }
}
