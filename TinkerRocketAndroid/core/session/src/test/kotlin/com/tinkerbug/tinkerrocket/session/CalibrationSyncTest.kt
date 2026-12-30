package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.MagCalRejectCode
import com.tinkerbug.tinkerrocket.protocol.MagCalStatus
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.protocol.SensorCalStatus
import com.tinkerbug.tinkerrocket.session.CalibrationSync.Advisory
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import java.util.UUID
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * Which calibration counts when a phone connects to a board (#2157 `T09-S3`),
 * against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/calibration_sync.json). iOS twin:
 * CalibrationSyncTests.swift.  What is asked and sent on a link is in
 * ActiveRocketSyncerTest.
 */
class CalibrationSyncTest {

    private val file: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("calibration_sync.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(list: String, atLeast: Int): List<JsonObject> =
        file.getValue(list).jsonArray.map { it.jsonObject }.also { assertTrue(it.size >= atLeast, "the file lost its cases") }

    private fun JsonObject.array(k: String): JsonArray? = getValue(k).takeIf { it !is JsonNull }?.jsonArray
    private fun JsonObject.text(k: String) = getValue(k).jsonPrimitive.content
    private fun JsonObject.flag(k: String) = getValue(k).jsonPrimitive.boolean
    private fun JsonElement.ints() = jsonArray.map { it.jsonPrimitive.int }
    private fun JsonElement.floats() = jsonArray.map { it.jsonPrimitive.float }

    private fun advisory(says: String): Advisory? = if (says == "same") null else Advisory.valueOf(says.uppercase())

    private fun magCal(offset: List<Int>, atMs: Long, rocketId: UUID? = null) =
        MagCalData(offset[0], offset[1], offset[2], 49.5f, 1.2f, "B1", atMs, rocketId)

    @Test
    fun theMagnetometer() {
        val rocket = UUID.randomUUID()
        for (c in cases("mag", atLeast = 12)) {
            val board = c.getValue("board").jsonArray
            val offset = if (board.size > 1) board.drop(1).map { it.jsonPrimitive.int } else listOf(0, 0, 0)
            val status = MagCalStatus(
                subType = MagCalSubType.valueOf(board[0].jsonPrimitive.content.uppercase()),
                coverageBins = 0, sampleCount = 0, instantaneousFieldUt = 0f,
                offsetX = offset[0], offsetY = offset[1], offsetZ = offset[2], fieldRUt = 49.5f, residualUt = 1.2f,
                rejectCode = MagCalRejectCode.OK, coverageMask = 0, liveXUt = 0f, liveYUt = 0f, liveZUt = 0f,
                partialMask = 0,
            )
            val saved = c.array("phone")?.let { magCal(it.ints(), atMs = 5, rocketId = rocket) }
            assertEquals(
                CalibrationSync.Step(
                    // Nobody knows which rocket one that was only read was made in.
                    keep = c.array("keep")?.let { magCal(it.ints(), atMs = 9) },
                    send = c.array("send")?.let { magCal(it.ints(), atMs = 5, rocketId = rocket) },
                    advisory = advisory(c.text("says")),
                    done = c.flag("done"),
                ),
                CalibrationSync.mag(status, saved, c.flag("sent"), "B1", nowMs = 9),
                "$c",
            )
        }
    }

    @Test
    fun theGyroAndTheHighG() {
        fun cal(parts: JsonArray, atMs: Long): SensorCalData {
            val (x, y, z) = parts[0].ints()
            val (hx, hy, hz) = parts[1].floats()
            return SensorCalData(x, y, z, hx, hy, hz, "B1", atMs)
        }
        for (c in cases("gyro", atLeast = 12)) {
            val board = c.array("board")
            val status = board?.let { cal(it, 0) }.let {
                SensorCalStatus(it != null, it?.gyroX ?: 0, it?.gyroY ?: 0, it?.gyroZ ?: 0, it?.hgX ?: 0f, it?.hgY ?: 0f, it?.hgZ ?: 0f)
            }
            val saved = c.array("phone")?.let { cal(it, atMs = 5) }
            // A copy goes out as it was saved; one that was filled in is new.
            val sendAtMs = if (board == null) 5L else 9L
            assertEquals(
                CalibrationSync.Step(
                    keep = c.array("keep")?.let { cal(it, atMs = 9) },
                    send = c.array("send")?.let { cal(it, sendAtMs) },
                    advisory = advisory(c.text("says")),
                    done = c.flag("done"),
                ),
                CalibrationSync.gyro(status, saved, c.flag("sent"), "B1", nowMs = 9),
                "$c",
            )
        }
    }

    @Test
    fun theLines() {
        for (c in cases("texts", atLeast = 6)) {
            assertEquals(
                c.getValue("text").takeIf { it !is JsonNull }?.jsonPrimitive?.content,
                CalibrationSync.text(c.text("kind"), advisory(c.text("says"))!!),
                "$c",
            )
        }
    }
}
