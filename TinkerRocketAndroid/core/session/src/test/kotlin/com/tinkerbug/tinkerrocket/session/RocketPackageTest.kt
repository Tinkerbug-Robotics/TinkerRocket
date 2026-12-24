package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.EspImage
import com.tinkerbug.tinkerrocket.protocol.FirmwareBundle
import com.tinkerbug.tinkerrocket.protocol.FirmwareCatalog
import com.tinkerbug.tinkerrocket.protocol.FirmwareManifest
import com.tinkerbug.tinkerrocket.protocol.RocketPackage
import com.tinkerbug.tinkerrocket.protocol.RocketPackageResult
import com.tinkerbug.tinkerrocket.protocol.StoredZip
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * A rocket's two images as one thing: the release manifest's `bundles` list
 * and the .trfw file (docs/plans/rocket-firmware-bundle.md, Phase 2). iOS
 * twin: RocketPackageTests.swift. The .trfw cases are the shared table
 * tests_cpp/fixtures/app_behavior/rocket_package.json.
 *
 * Here rather than in :core:protocol, where RocketPackage lives, because this
 * module's tests are the ones handed the shared app-behaviour fixtures and
 * can pair the images with [RocketUpdatePlan], as iOS does in one file.
 */
class RocketPackageTest {

    // ── The manifest's bundles ───────────────────────────────────────────

    private val images = listOf(
        """{"file":"oc9.bin","project":"out_computer","version":"abc12345-v9+1","chip_id":9,"chip":"ESP32-S3","size":100,"sha256":"${"a".repeat(64)}","board":"v9"}""",
        """{"file":"fc9.bin","project":"flight_computer","version":"abc12345-v9+2","chip_id":18,"chip":"ESP32-P4","size":100,"sha256":"${"b".repeat(64)}","board":"v9"}""",
        """{"file":"ocm2.bin","project":"out_computer","version":"abc12345-m2+1","chip_id":9,"chip":"ESP32-S3","size":100,"sha256":"${"c".repeat(64)}","board":"m2"}""",
        """{"file":"fcm2.bin","project":"flight_computer","version":"abc12345-m2+2","chip_id":9,"chip":"ESP32-S3","size":100,"sha256":"${"d".repeat(64)}","board":"m2"}""",
        """{"file":"fcold.bin","project":"flight_computer","version":"0ld00000-v9+2","chip_id":18,"chip":"ESP32-P4","size":100,"sha256":"${"e".repeat(64)}","board":"v9"}""",
    )

    private fun manifest(bundles: String?): FirmwareManifest? {
        val b = bundles?.let { ""","bundles":$it""" } ?: ""
        return FirmwareManifest.parse(
            """{"manifest_version":1,"tag":"fw-v1.4.0","images":[${images.joinToString(",")}]$b}""",
        )
    }

    private fun entry(product: String, board: String, oc: String, fc: String) =
        """{"product":"$product","board":"$board","oc":"$oc","fc":"$fc"}"""

    @Test
    fun aManifestWithoutBundlesHasNone() {
        assertEquals(emptyList(), assertNotNull(manifest(null)).bundles)
    }

    @Test
    fun aBundleResolvesToItsTwoImages() {
        val m = assertNotNull(manifest("[${entry("tinker-mantis", "V9", "oc9.bin", "fc9.bin")}]"))
        assertEquals(1, m.bundles.size)
        val b = m.bundles[0]
        assertEquals("v9", b.board, "lowercased, as image boards are")
        assertEquals("oc9.bin", b.oc.file)
        assertEquals("b".repeat(64), b.fc.sha256)
    }

    @Test
    fun aBundleThatCannotBeTrustedIsDropped() {
        val m = assertNotNull(manifest("[" + listOf(
            entry("tinker-mantis", "v9", "oc9.bin", "missing.bin"),   // not in images
            entry("tinker-mantis", "v9", "fc9.bin", "oc9.bin"),       // sides swapped
            entry("tinker-mantis", "v9", "oc9.bin", "fcold.bin"),     // two commits
            """{"product":"tinker-mantis","oc":"oc9.bin","fc":"fc9.bin"}""",  // no board
            entry("tinker-beetle", "m2", "ocm2.bin", "fcm2.bin"),     // the good one
        ).joinToString(",") + "]"))
        assertEquals(listOf("m2"), m.bundles.map { it.board })
    }

    /** As iOS reads the list: one entry that is not an object, and none is read. */
    @Test
    fun aBundlesListWithANonObjectIsReadAsNone() {
        val m = assertNotNull(manifest("[${entry("tinker-mantis", "v9", "oc9.bin", "fc9.bin")},42]"))
        assertEquals(emptyList(), m.bundles)
        assertEquals(5, m.images.size, "the images are still read")
        assertEquals(emptyList(), assertNotNull(manifest("{}")).bundles)
    }

    @Test
    fun thePairIsLookedUpByTheOutComputersBoard() {
        val m = assertNotNull(manifest("[" + listOf(
            entry("tinker-mantis", "v9", "oc9.bin", "fc9.bin"),
            entry("tinker-beetle", "m2", "ocm2.bin", "fcm2.bin"),
        ).joinToString(",") + "]"))
        assertEquals("oc9.bin", FirmwareCatalog.bundle(m, "v9", AppEdition.DEV)?.oc?.file)
        assertEquals("fcm2.bin", FirmwareCatalog.bundle(m, " M2 ", AppEdition.DEV)?.fc?.file)
        assertNull(FirmwareCatalog.bundle(m, "v10", AppEdition.DEV), "no pair for this board")
        assertNull(FirmwareCatalog.bundle(m, null, AppEdition.DEV), "an unknown board is not guessed at")
        // The store edition offers the Beetle's firmware only.
        assertNull(FirmwareCatalog.bundle(m, "v9", AppEdition.STORE))
        assertNotNull(FirmwareCatalog.bundle(m, "m2", AppEdition.STORE))
    }

    /** One rule for a stamp's commit, whichever module asks. */
    @Test
    fun theManifestPairsByThePlansCommitRule() {
        for (v in listOf("eb631a18-v10+20261209-1141", "abc1234+20260601-1430", "", "unknown", " x-v9 ")) {
            assertEquals(RocketUpdatePlan.commit(v), FirmwareBundle.commit(v), v)
        }
    }

    // ── The .trfw file (shared cases) ────────────────────────────────────

    private val fixtures: File
        get() = File(System.getProperty("tr.appBehaviorFixtures") ?: "")

    private fun packageBytes(name: String): ByteArray {
        val f = fixtures.resolve("rocket_package/$name")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        return f.readBytes()
    }

    @Test
    fun theSharedCases() {
        val f = fixtures.resolve("rocket_package.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        val cases = (Json.parseToJsonElement(f.readText()) as JsonObject)["cases"]!!.jsonArray
        assertTrue(cases.size >= 10, "the fixture lost its cases")
        for (c in cases) {
            val o = c.jsonObject
            val file = o["file"]!!.jsonPrimitive.content
            val got = RocketPackage.read(packageBytes(file))
            val ok = o["ok"] as? JsonObject
            if (ok != null) {
                if (got !is RocketPackageResult.Ok) fail("$file: expected a package, got $got")
                val p = got.value
                fun s(k: String) = ok[k]!!.jsonPrimitive.content
                assertEquals(s("tag"), p.tag, file)
                assertEquals(s("product"), p.bundle.product, file)
                assertEquals(s("board"), p.bundle.board, file)
                assertEquals(s("oc_version"), EspImage.parse(p.oc)?.version, file)
                assertEquals(s("fc_version"), EspImage.parse(p.fc)?.version, file)
                assertEquals(ok["oc_size"]!!.jsonPrimitive.int, p.oc.size, file)
                assertEquals(ok["fc_size"]!!.jsonPrimitive.int, p.fc.size, file)
            } else {
                val want = assertNotNull(o["error"]?.jsonPrimitive?.content, file)
                if (got !is RocketPackageResult.Failed) fail("$file: expected $want, got a package")
                assertEquals(want, got.why.raw, file)
            }
        }
    }

    /** A good package's images pair the same way as two picked files. */
    @Test
    fun aPackagesImagesPairLikeTwoPickedFiles() {
        val data = packageBytes("v11.trfw")
        val p = assertIs<RocketPackageResult.Ok<RocketPackage.Contents>>(RocketPackage.read(data)).value
        assertTrue(RocketPackage.looksLikePackage(data))
        val parsed = listOf(p.fc, p.oc).map { EspImage.parse(it) }
        assertEquals(
            RocketUpdatePairing.Pair(oc = 1, fc = 0),
            RocketUpdatePlan.pair(parsed.map { it?.projectName }, parsed.map { it?.version }),
        )
    }

    @Test
    fun aRawImageIsNotTakenForAPackage() {
        assertFalse(RocketPackage.looksLikePackage(packageBytes("not_a_zip.trfw")))
        assertFalse(RocketPackage.looksLikePackage(byteArrayOf(0x50, 0x4B)))
    }

    /** Bounds the reader must keep on its own, past what the shared files hold. */
    @Test
    fun theZipReaderRefusesWhatItCannotRead() {
        assertEquals(
            RocketPackageResult.Failed(RocketPackage.Failure.NOT_PACKAGE),
            StoredZip.entries(ByteArray(0)),
        )
        // An end record whose central directory points past the file.
        val eocd = ByteArray(22).also {
            it[0] = 0x50; it[1] = 0x4B; it[2] = 0x05; it[3] = 0x06
            it[10] = 1                                  // one entry
            it[16] = 0xF0.toByte(); it[17] = 0xFF.toByte(); it[18] = 0xFF.toByte(); it[19] = 0x7F
        }
        assertEquals(RocketPackageResult.Failed(RocketPackage.Failure.NOT_PACKAGE), StoredZip.entries(eocd))
        // Zip64's marker offset is refused rather than followed.
        eocd[16] = 0xFF.toByte(); eocd[17] = 0xFF.toByte(); eocd[18] = 0xFF.toByte(); eocd[19] = 0xFF.toByte()
        assertEquals(RocketPackageResult.Failed(RocketPackage.Failure.NOT_PACKAGE), StoredZip.entries(eocd))
        // An empty archive is a zip, but not a package.
        eocd[10] = 0
        eocd[16] = 0; eocd[17] = 0; eocd[18] = 0; eocd[19] = 0
        assertEquals(RocketPackageResult.Ok(emptyMap()), StoredZip.entries(eocd))
        assertEquals(RocketPackageResult.Failed(RocketPackage.Failure.NO_MANIFEST), RocketPackage.read(eocd))
    }

    // ── Opened from another app ──────────────────────────────────────────

    @Test
    fun anOpenedFileWaitsForTheFirmwareScreen() {
        val inbox = RocketPackageInbox()
        inbox.receive("mantis.trfw", packageBytes("ok.trfw"))
        assertEquals("mantis.trfw", inbox.pending.value?.name)
        assertEquals(
            "Firmware for a Tinker-Mantis V10 (local-c0ffee12) is ready. Connect to the board and tap Firmware on " +
                "its dashboard to install it.",
            inbox.notice.value,
        )
        assertNotNull(inbox.take())
        assertNull(inbox.take(), "handed over once")

        inbox.receive("bad.trfw", packageBytes("damaged.trfw"))
        assertNull(inbox.pending.value)
        assertEquals(RocketPackage.Failure.DAMAGED.message, inbox.notice.value)

        inbox.dismissNotice()
        assertNull(inbox.notice.value)
        inbox.receive("mantis.trfw", null)
        assertEquals("Could not read mantis.trfw.", inbox.notice.value)
    }

    /**
     * Android takes a file by what it holds, not by its name (iOS takes only a
     * `.trfw`): a shared file often arrives with no usable name, and the app
     * is offered for any zip or untyped file, so the reader decides.
     */
    @Test
    fun anOpenedFileIsJudgedByItsContent() {
        val inbox = RocketPackageInbox()
        inbox.receive("attachment", packageBytes("ok.trfw"))
        assertEquals("attachment", inbox.pending.value?.name, "a package with no name is taken")

        inbox.receive("not-firmware.pdf", packageBytes("not_a_zip.trfw"))
        assertNull(inbox.pending.value, "refused, and it clears what was waiting, as on iOS")
        assertEquals(RocketPackage.Failure.NOT_PACKAGE.message, inbox.notice.value)
    }

    @Test
    fun everyFailureHasAMessage() {
        for (f in RocketPackage.Failure.entries) assertTrue(f.message.isNotEmpty(), f.raw)
        assertEquals(
            listOf("not_package", "compressed", "no_manifest", "not_one_bundle", "missing_image", "damaged"),
            RocketPackage.Failure.entries.map { it.raw },
        )
    }
}
