package com.tinkerbug.tinkerrocket.session

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.jsonObject
import java.io.File
import java.security.MessageDigest
import java.util.Locale

/**
 * The whole-rocket updates this phone has started and not yet seen finish,
 * one per board (its hardware id), kept on disk with both images. iOS twin:
 * RocketUpdateStore.swift.
 *
 * Why on disk: a run stops partway when the app is closed, the phone walks
 * out of range or a step fails. The rocket is then left with one computer on
 * the new build and one on the old, a pair that must not fly. Keeping the
 * run's target and its two images means the next connection can offer
 * "Finish update" with nothing to pick again, at a field with no signal, and
 * that the settings hold ([RocketUpdatePlan.holdsSettings]) survives a
 * restart of the app.
 *
 * Layout: `<directory>/<unitId>/record.json`, `oc.bin`, `fc.bin`, the record
 * in the iOS Codable shape (`startedAt` in Apple reference-date seconds). The
 * images are re-hashed against the record before they are handed back.
 *
 * Owned by AppContainer (iOS: `RocketUpdateStore.shared`), in
 * `noBackupFilesDir` as iOS excludes its folder from backup. The state is in
 * StateFlows so screens can collect it; writers run on the fleet dispatcher.
 *
 * @param directory null keeps everything in memory (tests).
 */
public class RocketUpdateStore(
    private val directory: File?,
    private val clock: () -> Long = System::currentTimeMillis,
) {

    public data class Record(
        val unitId: String,
        val target: RocketUpdateTarget,
        val ocSha256: String,
        val fcSha256: String,
        val startedAtMs: Long,
    )

    /** A run's two images. */
    public class Images(public val oc: ByteArray, public val fc: ByteArray)

    private val _records = MutableStateFlow<Map<String, Record>>(emptyMap())

    /** Started and not seen finished, by hardware id. */
    public val records: StateFlow<Map<String, Record>> = _records.asStateFlow()

    private val _running = MutableStateFlow<Set<String>>(emptySet())

    /** Hardware ids with a run in progress on this phone right now. */
    public val running: StateFlow<Set<String>> = _running.asStateFlow()

    private val memoryImages = mutableMapOf<String, Images>()

    init {
        load()
    }

    // ── Reading ──────────────────────────────────────────────────────────

    public fun record(unitId: String): Record? = _records.value[unitId]

    /**
     * The run's two images, or null when they are gone or no longer match the
     * record (a damaged file is never flashed).
     */
    public fun images(unitId: String): Images? {
        val rec = _records.value[unitId] ?: return null
        val dir = unitDirectory(unitId)
        val pair = if (dir != null) {
            val oc = runCatching { File(dir, "oc.bin").readBytes() }.getOrNull() ?: return null
            val fc = runCatching { File(dir, "fc.bin").readBytes() }.getOrNull() ?: return null
            Images(oc, fc)
        } else {
            synchronized(memoryImages) { memoryImages[unitId] } ?: return null
        }
        if (sha256(pair.oc) != rec.ocSha256 || sha256(pair.fc) != rec.fcSha256) return null
        return pair
    }

    /**
     * Whether the app must send this board no settings now
     * ([RocketUpdatePlan.holdsSettings], with this phone's runs filled in).
     */
    public fun holdsSettings(unitId: String, runningOc: String, runningFc: String): Boolean {
        if (unitId.isEmpty()) return false
        return RocketUpdatePlan.holdsSettings(
            pending = _records.value[unitId]?.target,
            runActive = unitId in _running.value,
            runningOc = runningOc,
            runningFc = runningFc,
        )
    }

    // ── Writing ──────────────────────────────────────────────────────────

    /**
     * Record a run before its first byte goes out, so a run that dies at any
     * point after this is one the app knows to finish.
     */
    public fun begin(unitId: String, target: RocketUpdateTarget, oc: ByteArray, fc: ByteArray): Boolean {
        val rec = Record(
            unitId = unitId, target = target,
            ocSha256 = sha256(oc), fcSha256 = sha256(fc),
            startedAtMs = clock(),
        )
        val dir = unitDirectory(unitId)
        if (dir != null) {
            try {
                dir.mkdirs()
                atomicWrite(File(dir, "oc.bin"), oc)
                atomicWrite(File(dir, "fc.bin"), fc)
                atomicWrite(File(dir, "record.json"), RecordCodec.encode(rec).toByteArray())
            } catch (_: Exception) {
                return false
            }
        } else {
            synchronized(memoryImages) { memoryImages[unitId] = Images(oc, fc) }
        }
        _records.update { it + (unitId to rec) }
        return true
    }

    /** The run finished, or the user discarded it. */
    public fun clear(unitId: String) {
        _records.update { it - unitId }
        synchronized(memoryImages) { memoryImages.remove(unitId) }
        unitDirectory(unitId)?.let { runCatching { it.deleteRecursively() } }
    }

    public fun setRunning(unitId: String, on: Boolean) {
        _running.update { if (on) it + unitId else it - unitId }
    }

    // ── Disk ─────────────────────────────────────────────────────────────

    /**
     * A hardware id is short hex; anything else is stripped rather than
     * trusted as a path component.
     */
    private fun unitDirectory(unitId: String): File? {
        val dir = directory ?: return null
        val safe = unitId.filter { it.isLetterOrDigit() }
        if (safe.isEmpty()) return null
        return File(dir, safe)
    }

    private fun load() {
        val entries = directory?.listFiles() ?: return
        val loaded = mutableMapOf<String, Record>()
        for (dir in entries) {
            val text = runCatching { File(dir, "record.json").readText() }.getOrNull() ?: continue
            val rec = RecordCodec.decode(text) ?: continue
            loaded[rec.unitId] = rec
        }
        _records.value = loaded
    }

    private fun atomicWrite(file: File, bytes: ByteArray) {
        val tmp = File(file.parentFile, "${file.name}.tmp")
        tmp.writeBytes(bytes)
        check(tmp.renameTo(file) || run { tmp.copyTo(file, overwrite = true); tmp.delete(); true })
    }

    public companion object {
        /** Lowercase hex SHA-256, as iOS writes it into the record. */
        public fun sha256(data: ByteArray): String =
            MessageDigest.getInstance("SHA-256").digest(data)
                .joinToString("") { String.format(Locale.ROOT, "%02x", it) }
    }

    /** iOS Codable shape of [Record]: the same keys, dates in reference seconds. */
    internal object RecordCodec {
        private const val APPLE_EPOCH_OFFSET_S = 978307200.0  // 2001-01-01T00:00:00Z

        fun encode(r: Record): String = buildJsonObject {
            put("unitID", JsonPrimitive(r.unitId))
            put(
                "target",
                buildJsonObject {
                    put("ocVersion", JsonPrimitive(r.target.ocVersion))
                    put("fcVersion", JsonPrimitive(r.target.fcVersion))
                },
            )
            put("ocSha256", JsonPrimitive(r.ocSha256))
            put("fcSha256", JsonPrimitive(r.fcSha256))
            put("startedAt", JsonPrimitive(r.startedAtMs / 1000.0 - APPLE_EPOCH_OFFSET_S))
        }.toString()

        /** Null for anything that is not a whole record. */
        fun decode(text: String): Record? {
            val o = runCatching { Json.parseToJsonElement(text).jsonObject }.getOrNull() ?: return null
            fun JsonObject.str(k: String) = (this[k] as? JsonPrimitive)?.takeIf { it.isString }?.content
            val t = o["target"] as? JsonObject ?: return null
            return Record(
                unitId = o.str("unitID") ?: return null,
                target = RocketUpdateTarget(
                    ocVersion = t.str("ocVersion") ?: return null,
                    fcVersion = t.str("fcVersion") ?: return null,
                ),
                ocSha256 = o.str("ocSha256") ?: return null,
                fcSha256 = o.str("fcSha256") ?: return null,
                startedAtMs = (o["startedAt"] as? JsonPrimitive)?.doubleOrNull
                    ?.let { ((it + APPLE_EPOCH_OFFSET_S) * 1000.0).toLong() } ?: return null,
            )
        }
    }
}
