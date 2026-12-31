package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.OwnerBroadcast
import com.tinkerbug.tinkerrocket.protocol.OwnerCode
import com.tinkerbug.tinkerrocket.protocol.OwnerKey
import com.tinkerbug.tinkerrocket.protocol.hexToBytes
import com.tinkerbug.tinkerrocket.protocol.toHex
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonArray
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import kotlinx.serialization.json.longOrNull
import kotlinx.serialization.json.put
import java.time.Instant
import java.time.ZoneId

/** A code on this phone, with the key made from it. */
public data class OwnerEntry(
    val code: String,
    val isOwn: Boolean,
    val addedMs: Long,
    val from: String? = null,
    /** "Just Today": gone after it. */
    val untilMs: Long? = null,
    val key: OwnerKey = OwnerKey.of(code),
) {
    public val label: String get() = key.scanLabel

    override fun toString(): String = "OwnerEntry"
}

/** Where they are kept: the app's own storage, which Android copies to a new phone. */
public interface OwnerCodeStorage {
    public fun loadCodes(): String?

    /** False when it could not be written. */
    public fun saveCodes(json: String): Boolean
    public fun loadBoards(): String?
    public fun saveBoards(json: String)
}

/** How a code that is entered may be used. */
public enum class OwnerCodeUse(public val raw: String) { TODAY("today"), ALWAYS("always"), MINE("mine") }

/**
 * The owner codes on this phone (docs/plans/2157-owner-code.md): the user's own,
 * the ones from before "New Code", and those that somebody shared; and what the
 * app knows of each board's owner, which is not secret.  Written on the fleet
 * dispatcher only.  iOS twin: OwnerCodeStore.swift.
 */
public class OwnerCodeStore(
    private val storage: OwnerCodeStorage,
    private val nowMs: () -> Long = System::currentTimeMillis,
    private val zone: () -> ZoneId = ZoneId::systemDefault,
) {
    private val _codes = MutableStateFlow<List<OwnerEntry>>(emptyList())

    /** The newest first. */
    public val codes: StateFlow<List<OwnerEntry>> = _codes.asStateFlow()

    private val _mode = MutableStateFlow(OwnerMode.UNDECIDED)
    public val mode: StateFlow<OwnerMode> = _mode.asStateFlow()

    private val _boards = MutableStateFlow<Map<String, BoardOwner>>(emptyMap())

    /** By unit ID. */
    public val boards: StateFlow<Map<String, BoardOwner>> = _boards.asStateFlow()

    /** What each link's broadcast said last, for a connection without a scan. */
    private val links = mutableMapOf<String, String>()

    init {
        runCatching { storage.loadBoards()?.let(::readBoards) }
        _codes.value = runCatching { storage.loadCodes()?.let(::readCodes) }.getOrNull().orEmpty()
        reload()
    }

    /** A day may be over. */
    public fun reload() {
        val valid = _codes.value.filterNot(::isOver)
        if (valid.size != _codes.value.size && storage.saveCodes(write(valid))) _codes.value = valid
    }

    private fun isOver(entry: OwnerEntry): Boolean = entry.untilMs?.let { nowMs() >= it } ?: false

    // ── Looking up ───────────────────────────────────────────────────────

    /** The user's own: boards get this one. */
    public val own: OwnerEntry? get() = _codes.value.firstOrNull { it.isOwn }

    /** Their own from before "New Code": boards that were not connected since still have it. */
    public val oldOwn: List<OwnerEntry> get() = _codes.value.filter { it.isOwn }.drop(1)

    public fun entry(label: String): OwnerEntry? = _codes.value.firstOrNull { it.label == label && !isOver(it) }

    public fun access(entry: OwnerEntry?): OwnerRules.Access = when {
        entry == null -> OwnerRules.Access.NONE
        !entry.isOwn -> OwnerRules.Access.SHARED
        entry.code == own?.code -> OwnerRules.Access.OWN
        else -> OwnerRules.Access.OLD_OWN
    }

    /** What the scan list says of a board; null where it has no owner. */
    public fun scanText(broadcast: OwnerBroadcast?): String? {
        if (broadcast == null || !broadcast.hasOwner) return null
        val entry = entry(broadcast.label) ?: return OwnerCopy.NEEDS_CODE
        return if (entry.isOwn) OwnerCopy.YOURS else OwnerCopy.sharedBy(entry.from)
    }

    public fun needsCode(broadcast: OwnerBroadcast?): Boolean =
        broadcast != null && broadcast.hasOwner && entry(broadcast.label) == null

    // ── Codes ────────────────────────────────────────────────────────────

    /**
     * A new code of the user's own.  null when it could not be saved: no board
     * may be given a code that this phone would lose.
     */
    public fun makeOwn(): OwnerEntry? =
        keep(OwnerEntry(OwnerCode.make(), isOwn = true, addedMs = nowMs()))?.also { setMode(OwnerMode.ON) }

    /** The boards get the code from here on, a new one if there is none. */
    public fun protect(): OwnerEntry? = own?.also { setMode(OwnerMode.ON) } ?: makeOwn()

    /** A code that was typed or scanned, with its [key].  null when it could not be saved. */
    public fun add(
        code: String, use: OwnerCodeUse, from: String? = null, key: OwnerKey = OwnerKey.of(code),
    ): OwnerEntry? {
        // The user's own stays that, whatever was picked.
        _codes.value.firstOrNull { it.code == code && it.isOwn }?.let { return it }
        val isOwn = use == OwnerCodeUse.MINE
        val midnight = Instant.ofEpochMilli(nowMs()).atZone(zone()).toLocalDate().plusDays(1)
            .atStartOfDay(zone()).toInstant().toEpochMilli()
        val entry = keep(
            OwnerEntry(
                code, isOwn, nowMs(), from = from?.trim()?.takeIf { it.isNotEmpty() && !isOwn },
                untilMs = midnight.takeIf { use == OwnerCodeUse.TODAY }, key = key,
            ),
        )
        // They have the code on their boards again: it is not to be taken off.
        if (entry != null && isOwn && _mode.value == OwnerMode.OFF) setMode(OwnerMode.UNDECIDED)
        return entry
    }

    private fun keep(entry: OwnerEntry): OwnerEntry? {
        val all = (listOf(entry) + _codes.value.filterNot { it.code == entry.code }).sortedByDescending { it.addedMs }
        if (!storage.saveCodes(write(all))) return null
        _codes.value = all
        return entry
    }

    public fun remove(entry: OwnerEntry) {
        val rest = _codes.value.filterNot { it.code == entry.code }
        if (storage.saveCodes(write(rest))) _codes.value = rest
    }

    /** The user's own, and the ones from before "New Code": the boards keep them. */
    public fun forgetOwn() {
        val rest = _codes.value.filterNot { it.isOwn }
        if (!storage.saveCodes(write(rest))) return
        _codes.value = rest
        setMode(OwnerMode.UNDECIDED)
    }

    public fun setMode(new: OwnerMode) {
        _mode.value = new
        saveBoards()
    }

    // ── Boards ───────────────────────────────────────────────────────────

    public fun note(owner: BoardOwner, unitId: String) {
        if (unitId.isEmpty() || _boards.value[unitId] == owner) return
        _boards.value += unitId to owner
        saveBoards()
    }

    /** Whose code the board on this link has, by its last broadcast or connection. */
    public fun noteLink(deviceId: String, label: String?) {
        if (links[deviceId] == label.orEmpty()) return
        links[deviceId] = label.orEmpty()
        saveBoards()
    }

    /** null: never seen.  Empty: it had no owner. */
    public fun labelOfLink(deviceId: String): String? = links[deviceId]

    /** How a base station of My Devices sends its commands. */
    public fun base(unitId: String): OwnerRules.Base {
        val label = _boards.value[unitId]?.takeIf { it.state == BoardOwner.State.CODE }?.label
            ?: return OwnerRules.Base.Unmarked
        return _codes.value.firstOrNull { it.label == label }
            ?.let { OwnerRules.Base.Marked(it.key.radioMark.toHex()) } ?: OwnerRules.Base.Stranger
    }

    /** Whether it has an owner, and not this phone's user, by what it said last. */
    public fun isAnothers(unitId: String): Boolean {
        val owner = _boards.value[unitId]?.takeIf { it.state == BoardOwner.State.CODE } ?: return false
        return _codes.value.none { it.isOwn && it.label == owner.label }
    }

    public fun boardState(unitId: String): String =
        OwnerCopy.boardState(_boards.value[unitId], _mode.value, own?.label, oldOwn.map { it.label })

    // ── Written down ─────────────────────────────────────────────────────

    private fun write(entries: List<OwnerEntry>): String = buildJsonArray {
        for (e in entries) {
            add(
                buildJsonObject {
                    put("code", e.code)
                    put("key", e.key.bytes.toHex())
                    put("own", e.isOwn)
                    put("added", e.addedMs)
                    e.from?.let { put("from", it) }
                    e.untilMs?.let { put("until", it) }
                },
            )
        }
    }.toString()

    private fun readCodes(json: String): List<OwnerEntry> = Json.parseToJsonElement(json).jsonArray.map {
        val o = it.jsonObject
        OwnerEntry(
            code = o.text("code")!!, isOwn = o.text("own") == "true", addedMs = o.getValue("added").jsonPrimitive.long,
            from = o.text("from"), untilMs = o["until"]?.jsonPrimitive?.longOrNull,
            key = OwnerKey(o.text("key")!!.hexToBytes()),
        )
    }

    private fun saveBoards(): Unit = storage.saveBoards(
        buildJsonObject {
            put("mode", _mode.value.raw)
            put("boards", JsonObject(_boards.value.mapValues { (_, b) ->
                buildJsonObject {
                    put("state", b.state.raw)
                    b.label?.let { put("label", it) }
                    b.mark?.let { put("mark", it) }
                }
            }))
            put("links", JsonObject(links.mapValues { JsonPrimitive(it.value) }))
        }.toString(),
    )

    private fun readBoards(json: String) {
        val o = Json.parseToJsonElement(json).jsonObject
        OwnerMode.entries.firstOrNull { it.raw == o.text("mode") }?.let { _mode.value = it }
        _boards.value = o["boards"]?.jsonObject.orEmpty().mapNotNull { (unitId, v) ->
            val b = v.jsonObject
            val state = BoardOwner.State.entries.firstOrNull { it.raw == b.text("state") } ?: return@mapNotNull null
            unitId to BoardOwner(state, b.text("label"), b.text("mark"))
        }.toMap()
        for ((id, label) in o["links"]?.jsonObject.orEmpty()) links[id] = label.jsonPrimitive.content
    }

    private fun JsonObject.text(name: String): String? = this[name]?.jsonPrimitive?.contentOrNull
}
