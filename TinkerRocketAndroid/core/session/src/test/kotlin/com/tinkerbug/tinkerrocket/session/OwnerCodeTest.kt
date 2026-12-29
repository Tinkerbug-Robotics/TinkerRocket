package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.OwnerBroadcast
import com.tinkerbug.tinkerrocket.protocol.OwnerCode
import com.tinkerbug.tinkerrocket.protocol.OwnerHello
import com.tinkerbug.tinkerrocket.protocol.OwnerKey
import com.tinkerbug.tinkerrocket.protocol.hexToBytes
import com.tinkerbug.tinkerrocket.protocol.toHex
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.booleanOrNull
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import java.time.ZoneId
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/** What the app keeps of owner codes, in memory. */
class InMemoryOwnerCodes : OwnerCodeStorage {
    var codes: String? = null
    var boards: String? = null

    /** The phone cannot save. */
    var isBroken = false

    override fun loadCodes(): String? = codes
    override fun saveCodes(json: String): Boolean {
        if (!isBroken) codes = json
        return !isBroken
    }
    override fun loadBoards(): String? = boards
    override fun saveBoards(json: String) { boards = json }
}

/**
 * The owner code's rules (docs/plans/2157-owner-code.md): the bytes against the
 * vectors the firmware uses too, the rest against the cases both apps share
 * (tests_cpp/fixtures/app_behavior/owner_code.json, whose `_comment` is the
 * format), and what is kept on the phone.  iOS twin: OwnerCodeTests.swift.
 */
class OwnerCodeTest {

    private val vectors by lazy {
        val dir = File(System.getProperty("tr.appBehaviorFixtures")).parentFile
        Json.parseToJsonElement(File(dir, "ble_wire_format/owner_code_v1.json").readText()).jsonObject
    }

    private fun hex(name: String): String = vectors.getValue(name).jsonPrimitive.content

    private fun cases(name: String, atLeast: Int): List<JsonObject> =
        sharedCases("owner_code.json").getValue(name).jsonArray.map { it.jsonObject }
            .also { assertTrue(it.size >= atLeast, "the file lost its cases") }

    private fun JsonObject.text(name: String): String? = this[name]?.jsonPrimitive?.contentOrNull
    private fun JsonObject.flag(name: String): Boolean = this[name]?.jsonPrimitive?.booleanOrNull ?: false

    /** As the scanner hands it over: by its company number, which comes first. */
    private fun broadcast(field: String?): OwnerBroadcast? =
        field?.takeIf { it.startsWith("ffff") }?.let { OwnerBroadcast.parse(it.drop(4).hexToBytes()) }

    // ── The bytes ────────────────────────────────────────────────────────

    @Test
    fun theVectorsOfTheFirmware() {
        val key = OwnerKey.of(assertNotNull(OwnerCode.parse(hex("code"))))
        assertEquals(hex("key"), key.bytes.toHex())
        assertEquals(hex("scan_label"), key.scanLabel)
        assertEquals(hex("radio_mark"), key.radioMark.toHex())
        assertEquals(hex("proof"), key.proof(hex("nonce").hexToBytes()).toHex())

        val nonce = hex("nonce")
        val hellos = mapOf(
            "hello_no_owner" to OwnerHello(isOpen = true, nonce = nonce),
            "hello_closed" to OwnerHello(hasOwner = true, nonce = nonce),
            "hello_open" to OwnerHello(hasOwner = true, isOpen = true, nonce = nonce),
            "hello_take_back" to OwnerHello(hasOwner = true, takeBackSeconds = 120, nonce = nonce),
            "hello_other_mark" to OwnerHello(hasOwner = true, isOpen = true, hasOtherMark = true, nonce = nonce),
        )
        for ((name, hello) in hellos) assertEquals(hello, OwnerHello.parse(hex(name).hexToBytes()), name)
        assertEquals(vectors.keys.filter { it.startsWith("hello_") }.toSet(), hellos.keys)
        assertNull(OwnerHello.parse(hex("hello_open").dropLast(2).hexToBytes()))
        assertTrue(OwnerHello.parse(("d7010500$nonce").hexToBytes())!!.wasDamaged)

        assertEquals(OwnerBroadcast(true, false, key.scanLabel), broadcast(hex("adv_owner")))
        assertEquals(OwnerBroadcast(true, true, key.scanLabel), broadcast(hex("adv_take_back")))
        assertEquals(OwnerBroadcast(false, false, "0000"), broadcast(hex("adv_no_owner")))
        assertNull(OwnerBroadcast.parse(null))
    }

    @Test
    fun theCommandsAsTheBoardReadsThem() {
        val key = OwnerKey.of("K7QF2MRX")
        assertEquals(hex("write_proof"), Commands.ownerProof(key.proof(hex("nonce").hexToBytes())).toHex())
        assertEquals("59", Commands.ownerProof().toHex())
        assertEquals(hex("write_set_owner"), Commands.setOwner(key).toHex())
        assertEquals(hex("write_remove_owner"), Commands.removeOwner().toHex())
        assertEquals(hex("write_set_radio_mark"), Commands.setRadioMark("0a1b2c3d".hexToBytes()).toHex())
        assertEquals(hex("write_no_radio_mark"), Commands.setRadioMark(OwnerRules.NO_MARK.hexToBytes()).toHex())
    }

    @Test
    fun aCodeIsMadeOfItsAlphabet() {
        val codes = List(200) { OwnerCode.make() }.toSet()
        assertEquals(200, codes.size)
        assertTrue(codes.all { OwnerCode.parse(OwnerCode.shown(it)) == it })
        assertEquals(OwnerCode.ALPHABET.toSet(), codes.flatMap { it.toList() }.toSet())
        assertEquals(32, OwnerCode.ALPHABET.length)
        assertTrue(OwnerCode.ALPHABET.none { it in "ILOU" })
    }

    // ── The shared cases ─────────────────────────────────────────────────

    @Test
    fun findingACode() {
        for (one in cases("find", 17)) {
            val text = one.text("text")!!
            assertEquals(one.text("code"), OwnerCode.find(text)?.code, text)
            assertEquals(one.text("from"), OwnerCode.find(text)?.from, text)
        }
        for (one in cases("typed", 7)) assertEquals(one.text("shown"), OwnerCode.typed(one.text("text")!!))
        for (one in cases("message", 2)) {
            val code = one.text("code")!!
            for ((name, forQr) in listOf("text" to false, "qr" to true)) {
                val text = OwnerCopy.message(code, one.text("from"), forQr)
                assertEquals(one.text(name), text)
                assertEquals(OwnerCode.Found(code, one.text("from")), OwnerCode.find(text))
            }
        }
    }

    @Test
    fun theScanList() {
        for (one in cases("scan", 9)) {
            val store = OwnerCodeStore(InMemoryOwnerCodes())
            for (code in one["codes"]?.jsonArray.orEmpty().map { it.jsonObject }) {
                val use = OwnerCodeUse.entries.first { it.raw == code.text("use") }
                assertNotNull(store.add(code.text("code")!!, use, code.text("from")))
            }
            val seen = broadcast(one.text("field"))
            assertEquals(one.text("text"), store.scanText(seen), one.text("name"))
            assertEquals(one.flag("needsCode"), store.needsCode(seen), one.text("name"))
        }
    }

    @Test
    fun whatTheAppDoesNext() {
        for (one in cases("next", 22)) {
            val step = OwnerRules.next(
                OwnerRules.Situation(
                    mode = OwnerMode.entries.first { it.raw == one.text("mode") }, hasOwner = one.flag("hasOwner"),
                    access = OwnerRules.Access.entries.first { it.raw == one.text("access") },
                    isSetUp = one.flag("isSetUp"), justSetUp = one.flag("justSetUp"),
                    hasOtherBoards = one.flag("hasOtherBoards"), isRocket = one.flag("isRocket"),
                    hasOtherMark = one.flag("hasOtherMark"), wantedMark = one.text("wanted"),
                    ownMark = one.text("own"), lastMark = one.text("last"),
                ),
            )
            val text = when (step) {
                is OwnerRules.Step.SetMark -> "setMark ${step.mark}"
                else -> step.toString().replaceFirstChar { it.lowercase() }
            }
            assertEquals(one.text("step"), text, one.text("name"))
        }
        for (one in cases("wanted", 8)) {
            val bases = one.getValue("bases").jsonArray.map { it.jsonPrimitive.content }
            val mark = OwnerRules.wantedMark(
                bases.map {
                    when (it) {
                        "unmarked" -> OwnerRules.Base.Unmarked
                        "stranger" -> OwnerRules.Base.Stranger
                        else -> OwnerRules.Base.Marked(it)
                    }
                },
            )
            assertEquals(one.text("mark"), mark, "$bases")
        }
    }

    @Test
    fun whatShareAccessSaysOfABoard() {
        for (one in cases("state", 13)) {
            val owner = one.text("state")
                ?.let { raw -> BoardOwner(BoardOwner.State.entries.first { it.raw == raw }, one.text("label")) }
            val mode = OwnerMode.entries.first { it.raw == one.text("mode") }
            assertEquals(one.text("text"), OwnerCopy.boardState(owner, mode, "own", listOf("old")), "$one")
        }
    }

    // ── On the phone ─────────────────────────────────────────────────────

    private var clockMs = 1_800_000_000_000L
    private val zone = ZoneId.of("America/New_York")

    private fun store(storage: OwnerCodeStorage = InMemoryOwnerCodes()) = OwnerCodeStore(storage, { clockMs }, { zone })

    @Test
    fun justTodayEndsAtMidnight() {
        val storage = InMemoryOwnerCodes()
        val store = store(storage)
        val today = assertNotNull(store.add("K7QF2MRX", OwnerCodeUse.TODAY, "Night Owl"))
        val always = assertNotNull(store.add("AAAA0000", OwnerCodeUse.ALWAYS))
        val midnight = today.untilMs!!
        assertEquals("2027-01-16T00:00", java.time.Instant.ofEpochMilli(midnight).atZone(zone).toLocalDateTime().toString())
        clockMs = midnight - 1
        assertNotNull(store.entry(today.label))
        clockMs = midnight
        assertNull(store.entry(today.label), "before the list was read again")
        store.reload()
        assertEquals(listOf(always), store.codes.value)
        assertEquals(listOf(always), store(storage).codes.value)
    }

    @Test
    fun theNewestOwnCodeIsTheOneForBoards() {
        val storage = InMemoryOwnerCodes()
        val store = store(storage)
        val first = assertNotNull(store.makeOwn())
        clockMs += 60_000
        val second = assertNotNull(store.makeOwn())
        assertEquals(second, store.own)
        assertEquals(listOf(first), store.oldOwn)
        assertEquals(listOf("oldOwn", "own", "none"), listOf(first, second, null).map { store.access(it).raw })
        // Entered again from a printed page, the old one stays old.
        clockMs += 60_000
        for (use in OwnerCodeUse.entries) assertEquals(first, store.add(first.code, use, "Me"))
        assertEquals(second, store.own)
        assertEquals(second, store(storage).own, "after a new start")
    }

    @Test
    fun aCodeThatCannotBeSavedIsNotUsed() {
        val storage = InMemoryOwnerCodes().apply { isBroken = true }
        val store = store(storage)
        assertNull(store.makeOwn())
        assertNull(store.protect())
        assertNull(store.add("K7QF2MRX", OwnerCodeUse.MINE))
        assertEquals(emptyList(), store.codes.value)
        assertEquals(OwnerMode.UNDECIDED, store.mode.value)
    }

    /** Their boards have it: it is not to be taken off them again. */
    @Test
    fun enteringOnesOwnCodeAfterRemoveOwner() {
        val store = store()
        store.setMode(OwnerMode.OFF)
        store.add("AAAA0000", OwnerCodeUse.ALWAYS)
        assertEquals(OwnerMode.OFF, store.mode.value)
        store.add("K7QF2MRX", OwnerCodeUse.MINE)
        assertEquals(OwnerMode.UNDECIDED, store.mode.value)
    }

    @Test
    fun whatIsKnownOfTheBoardsOutlivesTheApp_andHasNoCode() {
        val storage = InMemoryOwnerCodes()
        val first = store(storage)
        val own = assertNotNull(first.makeOwn())
        first.note(BoardOwner(BoardOwner.State.CODE, own.label), "a1b2c3d4")
        first.noteLink("AA:01", own.label)
        val again = store(storage)
        assertEquals(OwnerMode.ON, again.mode.value)
        assertEquals("Has the Code", again.boardState("a1b2c3d4"))
        assertEquals(own.label, again.labelOfLink("AA:01"))
        assertNull(again.labelOfLink("AA:02"))
        assertEquals(OwnerRules.Base.Marked(own.key.radioMark.toHex()), again.base("a1b2c3d4"))
        assertEquals(OwnerRules.Base.Unmarked, again.base("never seen"))
        for (secret in listOf(own.code, OwnerCode.shown(own.code), own.key.bytes.toHex())) {
            assertFalse(secret in storage.boards!!)
            // Nor in anything that prints one.
            assertFalse(secret in "$own ${own.key} ${OwnerCode.find(own.code)}")
        }
    }

    /** What a damaged file has left is no reason to crash. */
    @Test
    fun aDamagedFileIsNoCode() {
        val storage = InMemoryOwnerCodes().apply { codes = "[{\"code\":"; boards = "{" }
        assertEquals(emptyList(), store(storage).codes.value)
        assertEquals(OwnerMode.UNDECIDED, store(storage).mode.value)
    }
}
