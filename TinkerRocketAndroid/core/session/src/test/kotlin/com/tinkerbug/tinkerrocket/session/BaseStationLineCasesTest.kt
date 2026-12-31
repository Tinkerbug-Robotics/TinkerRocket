package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BaseStationStorageStats
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.floatOrNull
import kotlinx.serialization.json.int
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

/**
 * What the base station's line says of the base station, against the cases both
 * apps share (tests_cpp/fixtures/app_behavior/base_station_line.json, whose
 * `_comment` is the format).  iOS twin: BaseStationLineCasesTests.swift.
 */
class BaseStationLineCasesTest {

    private val file: JsonObject by lazy { SharedFrames.file("base_station_line.json") }

    private fun cases(list: String, atLeast: Int): List<JsonObject> {
        val cases = file.getValue(list).jsonArray.map { it.jsonObject }
        assertTrue(cases.size >= atLeast, "the file lost its $list")
        return cases
    }

    private fun JsonObject.name(): String = getValue("name").jsonPrimitive.content
    private fun JsonObject.pairs(key: String): List<List<String>> =
        getValue(key).jsonArray.map { row -> row.jsonArray.map { it.jsonPrimitive.content } }

    @Test
    fun theBatteryWatch() {
        val limits = file.getValue("limits").jsonObject
        assertEquals(
            listOf("low", "nearlyEmpty", "clears").map { limits.getValue(it).jsonPrimitive.int },
            listOf(BaseBatteryWatch.LOW_AT, BaseBatteryWatch.NEARLY_EMPTY_AT, BaseBatteryWatch.CLEARS_AT),
        )
        for (one in cases("watch", 9)) {
            var watch = BaseBatteryWatch()
            val said = one.getValue("frames").jsonArray.map { frame ->
                val (soc, current) = frame.jsonArray.map { it.jsonPrimitive.floatOrNull }
                watch = watch.noting(soc, current, trimmed = frame.jsonArray.size > 2)
                watch.level.name.lowercase() to watch.color.name.lowercase()
            }
            fun expected(key: String) = one.getValue(key).jsonArray.map { it.jsonPrimitive.content }
            assertEquals(expected("level") to expected("color"), said.unzip(), one.name())
        }
    }

    @Test
    fun theLine() {
        for (one in cases("lines", 9)) {
            val soc = one.getValue("battery").jsonPrimitive.floatOrNull
            val line = BaseStationLine.of(
                BaseBatteryWatch().noting(soc, -90f).noting(soc, -90f),
                logs = one.getValue("logs").jsonPrimitive.boolean,
                closesInSec = one.getValue("closesInSec").jsonPrimitive.intOrNull,
                storage = storage(one.getValue("storage").jsonPrimitive.contentOrNull),
            )
            assertEquals(one.pairs("says"), listOf(line.battery, line.log).map { listOf(it.text, it.level.name.lowercase()) }, one.name())
            assertEquals(one.pairs("notes"), line.notes.map { listOf(it.level.name.lowercase(), it.text) }, one.name())
        }
    }

    private fun storage(said: String?): BaseStationStorageStats? = said?.let {
        BaseStationStorageStats(
            totalBytes = if (it == "notMounted") 0 else 512_000_000, usedBytes = 0, freeBytes = 0,
            backend = if (it == "ok") 2 else 0, mounted = it != "notMounted", fallback = it == "fallback",
        )
    }
}
