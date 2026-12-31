package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import java.io.IOException
import java.security.MessageDigest
import java.util.zip.ZipFile
import kotlin.test.AfterTest
import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFailsWith
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * One flight file for a flight's logs (#2210 part 3). The cases are the shared
 * table tests_cpp/fixtures/app_behavior/flight_file.json, which iOS's
 * FlightFileTests, the report's reader and the page's reader are tested with
 * too: the same flight makes the same bytes everywhere.
 */
class FlightFileTest {

    private val folder: File =
        File.createTempFile("flightfile", "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }

    @AfterTest
    fun clean() {
        folder.deleteRecursively()
    }

    // ── The shared cases ────────────────────────────────────────────────

    private val fixtures = File(System.getProperty("tr.appBehaviorFixtures") ?: "")

    private val table: JsonObject by lazy {
        val f = fixtures.resolve("flight_file.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }

    private fun cases(key: String): List<JsonObject> = table.getValue(key).jsonArray.map { it.jsonObject }

    private fun JsonObject.text(k: String) = getValue(k).jsonPrimitive.content
    private fun JsonObject.textOrNull(k: String) = this[k]?.takeUnless { it is JsonNull }?.jsonPrimitive?.content
    private fun JsonObject.int(k: String) = this[k]?.takeUnless { it is JsonNull }?.jsonPrimitive?.int
    private fun JsonObject.files() = getValue("files").jsonArray.map { it.jsonObject }

    /**
     * A file's bytes as the table gives them: `text`, or `size` bytes where
     * byte i is (start + i * step) & 0xFF.
     */
    private fun bytes(file: JsonObject): ByteArray {
        file.textOrNull("text")?.let { return it.toByteArray(Charsets.UTF_8) }
        val start = file.int("start") ?: 0
        val step = file.int("step") ?: 0
        return ByteArray(file.int("size") ?: 0) { ((start + it * step) and 0xFF).toByte() }
    }

    /** The case's files written in a folder of its own, and the flight of them. */
    private fun flight(c: JsonObject, name: String): FlightFile.Flight {
        val dir = File(folder, name)
        for (file in c.files()) {
            val to = File(dir, file.text("name"))
            to.parentFile.mkdirs()
            to.writeBytes(bytes(file))
        }
        val said = c.getValue("flight").jsonObject
        return FlightFile.Flight(
            log = File(dir, said.text("log")),
            summary = said.textOrNull("summary")?.let { File(dir, it) },
            rocket = said.textOrNull("rocket"),
            networkId = said.int("network_id"),
            rocketId = said.int("rocket_id"),
            flightId = said.int("flight_id"),
            baseLogs = c.getValue("base_logs").jsonArray.map { it.jsonObject }.map { base ->
                val basis = FlightPairing.Basis.entries.single { it.key == base.text("basis") }
                FlightFile.BaseLog(File(dir, base.text("log")), basis)
            },
        )
    }

    private fun sha256(d: ByteArray): String =
        MessageDigest.getInstance("SHA-256").digest(d).joinToString("") {
            (it.toInt() and 0xFF).toString(16).padStart(2, '0')
        }

    private fun entries(zip: ByteArray): Map<String, ByteArray> =
        assertIs<RocketPackageResult.Ok<Map<String, ByteArray>>>(StoredZip.entries(zip)).value

    @Test
    fun aFlightMakesTheFileTheTableSays() {
        val good = cases("write").filter { "refused" !in it }
        assertTrue(good.size >= 4, "write lost its cases")
        good.forEachIndexed { index, c ->
            val name = c.text("name")
            val madeBy = c.text("made_by")
            val flight = flight(c, "case$index")

            assertEquals(c.text("manifest"), FlightFile.manifestText(flight, madeBy), name)

            val out = File(folder, "case$index.trflight")
            FlightFile.write(flight, madeBy, out)
            val made = out.readBytes()
            assertEquals(c.text("sha256"), sha256(made), name)
            assertContentEquals(fixtures.resolve("flight_file/${c.text("file")}").readBytes(), made, name)

            // Any reader of a zip with no compression gets the files back.
            val inside = entries(made)
            assertEquals(listOf(FlightFile.MANIFEST_NAME) + c.files().map { it.text("name") }, inside.keys.toList(), name)
            assertContentEquals(c.text("manifest").toByteArray(Charsets.UTF_8), inside[FlightFile.MANIFEST_NAME], name)
            for (f in c.files()) assertContentEquals(bytes(f), inside[f.text("name")], "$name: ${f.text("name")}")
        }
    }

    @Test
    fun aFlightThatCannotBeOneFileIsRefused() {
        val refused = cases("write").filter { "refused" in it }
        assertTrue(refused.size >= 3, "write lost its refused cases")
        refused.forEachIndexed { index, c ->
            val name = c.text("name")
            val names = c.files().map { it.text("name") }
            // A name with a folder in it cannot reach the writer, which takes
            // each file's own name: the check that refuses it is this one.
            if (names.any { "/" in it }) {
                assertTrue(names.any { !FlightFile.plainName(it) }, name)
                return@forEachIndexed
            }
            val out = File(folder, "refused$index.trflight")
            assertFailsWith<FlightFile.Failure>(name) { FlightFile.write(flight(c, "refused$index"), "test", out) }
            assertFalse(out.exists(), "$name: nothing is left")
        }
    }

    @Test
    fun everyFileOfTheTableIsInTheRepository() {
        // What the readers are tested with is what this writer is held to.
        for (c in cases("read")) {
            val file = c.text("file")
            assertTrue(fixtures.resolve("flight_file/$file").isFile, file)
        }
    }

    // ── Names ───────────────────────────────────────────────────────────

    @Test
    fun onlyAPlainFileNameGoesIn() {
        for (name in listOf("flight_20261230_101500__a1cae150.bin", "lora_00012.bin", "a b.csv", "x".repeat(200))) {
            assertTrue(FlightFile.plainName(name), name)
        }
        val bad = listOf(
            "", ".hidden", "a/b.bin", "a\\b.bin", "..", "manifest.json", "flüg.bin", "a\nb", "x".repeat(201),
            "a:b", "a*b", "a?b", "a\"b", "a<b", "a>b", "a|b", "a\u007Fb", "🚀.bin",
        )
        for (name in bad) assertFalse(FlightFile.plainName(name), name)
    }

    @Test
    fun aFileWithANameThatIsNotPlainIsRefused() {
        // Refused by its name, before anything is read: the file need not be there.
        val out = File(folder, "out.trflight")
        val failure = assertFailsWith<FlightFile.Failure.Name> {
            FlightFile.write(FlightFile.Flight(log = File(folder, "flüg.bin")), "test", out)
        }
        assertEquals("flüg.bin", failure.name)
        assertFalse(out.exists())
    }

    @Test
    fun twoFilesWithOneNameAreRefused() {
        val log = File(folder, "flight_7.bin").apply { writeText("log") }
        val other = File(folder, "other/flight_7.bin").apply { parentFile.mkdirs(); writeText("heard") }
        val out = File(folder, "out.trflight")
        val failure = assertFailsWith<FlightFile.Failure.SameName> {
            val flight = FlightFile.Flight(log, baseLogs = listOf(FlightFile.BaseLog(other, FlightPairing.Basis.HAND)))
            FlightFile.write(flight, "test", out)
        }
        assertEquals("flight_7.bin", failure.name)
        assertFalse(out.exists())
    }

    @Test
    fun aLogThatIsNotThereLeavesNoFile() {
        val out = File(folder, "out.trflight")
        assertFailsWith<IOException> {
            FlightFile.write(FlightFile.Flight(log = File(folder, "flight_gone.bin")), "test", out)
        }
        assertFalse(out.exists())
    }

    /** A base station log that is gone is found out after the flight's log went in. */
    @Test
    fun aBaseLogThatIsNotThereLeavesNoFile() {
        val log = File(folder, "flight_7.bin").apply { writeText("log") }
        val gone = FlightFile.BaseLog(File(folder, "lora_gone.bin"), FlightPairing.Basis.FRAMES)
        val out = File(folder, "out.trflight")
        assertFailsWith<IOException> { FlightFile.write(FlightFile.Flight(log, baseLogs = listOf(gone)), "test", out) }
        assertFalse(out.exists())
    }

    @Test
    fun theFlightFileIsNamedForItsLog() {
        val log = File("/x/BinaryCache/flight_20261230_101500__a1cae150.bin")
        assertEquals("flight_20261230_101500__a1cae150.trflight", FlightFile.nameFor(log))
    }

    // ── The file is the same whenever it is written ─────────────────────

    @Test
    fun theSameFlightMakesTheSameFileTwice() {
        val flight = flight(cases("write").first(), "twice")
        val first = File(folder, "first.trflight")
        val second = File(folder, "second.trflight")
        FlightFile.write(flight, "test", first)
        // A file's date is no part of it.
        assertTrue(flight.log.setLastModified(System.currentTimeMillis() + 86_400_000))
        FlightFile.write(flight, "test", second)
        assertContentEquals(first.readBytes(), second.readBytes())
    }

    // ── A log is read a piece at a time ─────────────────────────────────

    /**
     * Android only: the writer never holds a log whole, so a log of several
     * pieces, the last a short one, has to come out as it went in. The zip
     * library checks each file against the checksum its header gives, and the
     * hash is what flight_file.py's `write` makes of the same flight.
     */
    @Test
    fun aLogOfSeveralPiecesGoesInWhole() {
        val long = ByteArray(200_003) { ((it * 31) xor (it shr 8)).toByte() }
        val log = File(folder, "flight_7.bin").apply { writeBytes(long) }
        val heard = File(folder, "lora_empty.bin").apply { writeBytes(ByteArray(0)) }
        val flight = FlightFile.Flight(
            log, rocket = ROCKET, baseLogs = listOf(FlightFile.BaseLog(heard, FlightPairing.Basis.ID)),
        )
        val out = File(folder, "long.trflight")
        FlightFile.write(flight, "TinkerRocket test \uD83D\uDE80", out)

        assertEquals("f5eedae7f8641eef958d38dbab0551398352cc1bb7c74d24f7de14c2805103f2", sha256(out.readBytes()))
        assertContentEquals(long, entries(out.readBytes())["flight_7.bin"])
        ZipFile(out).use { zip ->
            assertEquals(
                listOf(FlightFile.MANIFEST_NAME, "flight_7.bin", "lora_empty.bin"),
                zip.entries().asSequence().map { it.name }.toList(),
            )
            assertContentEquals(long, zip.getInputStream(zip.getEntry("flight_7.bin")).use { it.readBytes() })
            assertEquals(0, zip.getInputStream(zip.getEntry("lora_empty.bin")).use { it.readBytes() }.size)
        }
    }

    // ── A name is written by character ──────────────────────────────────

    /**
     * A character outside the first 65,536 is two units of a Kotlin string
     * and one character of the manifest, in UTF-8's four bytes. A control
     * character is written \u00xx in small letters; DEL is not one.
     */
    @Test
    fun aCharacterOfTwoUnitsStaysOneCharacter() {
        val text = FlightFile.manifestText(FlightFile.Flight(File("flight_7.bin"), rocket = ROCKET), "test")
        assertTrue("    \"rocket\": \"\uD83D\uDE80 \\u0001\\u001f\u007F\u00E9\",\n" in text, text)
        val rocket = byteArrayOf(0xF0.toByte(), 0x9F.toByte(), 0x9A.toByte(), 0x80.toByte(), 0x20)
        val bytes = text.toByteArray(Charsets.UTF_8)
        assertTrue((0..bytes.size - rocket.size).any { at -> rocket.indices.all { bytes[at + it] == rocket[it] } })
    }

    private companion object {
        /** A rocket, a space, U+0001, U+001F, DEL and an e with an accent. */
        const val ROCKET = "\uD83D\uDE80 \u0001\u001F\u007F\u00E9"
    }
}
