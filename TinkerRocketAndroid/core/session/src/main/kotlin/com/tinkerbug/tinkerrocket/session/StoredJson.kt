package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.double
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import java.util.UUID

/*
 * What the settings and board files share with iOS Codable's JSON: dates as
 * Apple reference-date seconds, UUIDs in uppercase, no NaN or infinity (which
 * JSON has not, though this library writes and reads them).  Reading is
 * tolerant: a wrong type reads as a missing key.
 */

private const val APPLE_EPOCH_OFFSET_S = 978307200.0  // 2001-01-01T00:00:00Z

internal fun appleDate(ms: Long): JsonPrimitive = JsonPrimitive(ms / 1000.0 - APPLE_EPOCH_OFFSET_S)

internal fun JsonObject.dateMs(k: String): Long? =
    (this[k] as? JsonPrimitive)?.doubleOrNull?.let { ((it + APPLE_EPOCH_OFFSET_S) * 1000.0).toLong() }

internal fun jsonOf(id: UUID): JsonPrimitive = JsonPrimitive(id.toString().uppercase())

internal fun JsonObject.uuid(k: String): UUID? =
    str(k)?.let { runCatching { UUID.fromString(it) }.getOrNull() }

internal fun JsonObject.str(k: String): String? =
    (this[k] as? JsonPrimitive)?.takeIf { it.isString }?.content

internal fun JsonObject.bool(k: String): Boolean? =
    (this[k] as? JsonPrimitive)?.let { runCatching { it.boolean }.getOrNull() }

internal fun JsonObject.int(k: String): Int? =
    (this[k] as? JsonPrimitive)?.let { runCatching { it.int }.getOrNull() }

internal fun JsonObject.float(k: String): Float? =
    (this[k] as? JsonPrimitive)?.let { runCatching { it.float }.getOrNull() }?.takeIf { it.isFinite() }

internal fun JsonObject.dbl(k: String): Double? =
    (this[k] as? JsonPrimitive)?.let { runCatching { it.double }.getOrNull() }?.takeIf { it.isFinite() }

/** No NaN and no infinity in it. */
internal fun JsonElement.isFinite(): Boolean = when (this) {
    is JsonObject -> values.all { it.isFinite() }
    is JsonArray -> all { it.isFinite() }
    is JsonPrimitive -> isString || doubleOrNull?.isFinite() != false
}

internal fun JsonObject.intList(k: String): List<Int>? =
    (this[k] as? JsonArray)?.mapNotNull { (it as? JsonPrimitive)?.let { p -> runCatching { p.int }.getOrNull() } }

internal fun JsonObject.boolList(k: String): List<Boolean>? =
    (this[k] as? JsonArray)?.mapNotNull { (it as? JsonPrimitive)?.let { p -> runCatching { p.boolean }.getOrNull() } }
