package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.fail

/** A file of cases both apps share, and the frames its cases describe. */
internal object SharedFrames {
    fun file(name: String): JsonObject {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve(name)
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        return Json.parseToJsonElement(f.readText()).jsonObject
    }

    /** A case's frame and health word over the file's own, as in pinned_rows.json. */
    fun telemetry(one: JsonObject, base: JsonObject): TelemetryData {
        val frame = (base.getValue("frame").jsonObject + (one["frame"]?.jsonObject ?: emptyMap()))
            .filterValues { it !is JsonNull }.toMutableMap()
        val own = one["health"]
        if (own !is JsonPrimitive) {
            frame["h"] = JsonPrimitive(healthWord(base.getValue("health").jsonObject + (own?.jsonObject ?: emptyMap())))
        }
        return TelemetryData.decode(JsonObject(frame)) ?: fail("${one["name"]}: the frame does not decode")
    }

    /** RocketComputerTypes.h, SH_*_SHIFT. */
    private fun healthWord(health: Map<String, JsonElement>): Int {
        val code = mapOf("na" to 0, "ok" to 1, "degraded" to 2, "bad" to 3)
        val single = mapOf(
            "baro" to 0, "imu" to 2, "ekf" to 4, "mag" to 6, "gnss" to 8, "batt" to 10, "storage" to 20, "absent" to 22,
        )
        var h = 0
        for ((key, shift) in single) h = h or (code.getValue(health.getValue(key).jsonPrimitive.content) shl shift)
        for ((key, shift) in mapOf("pyro" to 12, "measured" to 24)) {
            health.getValue(key).jsonArray.forEachIndexed { i, state ->
                h = h or (code.getValue(state.jsonPrimitive.content) shl (shift + i * 2))
            }
        }
        return h
    }
}
