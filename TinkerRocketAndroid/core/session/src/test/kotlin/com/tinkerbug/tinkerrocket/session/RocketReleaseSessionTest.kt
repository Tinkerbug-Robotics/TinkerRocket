package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.FirmwareBundle
import com.tinkerbug.tinkerrocket.protocol.FirmwareImage
import com.tinkerbug.tinkerrocket.protocol.FirmwareReleaseLocator
import com.tinkerbug.tinkerrocket.protocol.FirmwareRepository
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.runCurrent
import java.io.File
import java.security.MessageDigest
import kotlin.test.AfterTest
import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * The published release's pair for a rocket (docs/plans/rocket-firmware-bundle.md,
 * Phase 2). iOS twin: RocketReleaseSessionTests.swift, case for case. The
 * network is a table (a missing URL is unreachable) and the cache a
 * temporary folder.
 */
@OptIn(ExperimentalCoroutinesApi::class)
class RocketReleaseSessionTest {

    private val ocBytes = ByteArray(300) { (it % 251).toByte() }
    private val fcBytes = ByteArray(400) { ((it * 3) % 251).toByte() }
    private val ocVersion = "abc12345-v10+20261211-1000"
    private val fcVersion = "abc12345-v10+20261211-1001"

    private fun sha(d: ByteArray): String =
        MessageDigest.getInstance("SHA-256").digest(d).joinToString("") { "%02x".format(it) }

    private val listing =
        """[{"tag_name":"fw-v1.4.0","prerelease":false,"assets":[""" +
            """{"name":"manifest.json","browser_download_url":"https://x.test/m.json"},""" +
            """{"name":"oc.bin","browser_download_url":"https://x.test/oc.bin"},""" +
            """{"name":"fc.bin","browser_download_url":"https://x.test/fc.bin"}]}]"""

    private fun manifest(bundleBoard: String = "v10"): String {
        fun img(file: String, project: String, version: String, d: ByteArray) =
            """{"file":"$file","project":"$project","version":"$version",""" +
                """"chip_id":9,"chip":"ESP32-S3","size":${d.size},"sha256":"${sha(d)}",""" +
                """"board":"v10"}"""
        return """{"manifest_version":1,"tag":"fw-v1.4.0","images":[""" +
            img("oc.bin", "out_computer", ocVersion, ocBytes) + "," +
            img("fc.bin", "flight_computer", fcVersion, fcBytes) + "]," +
            """"bundles":[{"product":"tinker-mantis","board":"$bundleBoard",""" +
            """"oc":"oc.bin","fc":"fc.bin"}]}"""
    }

    private val dirs = mutableListOf<File>()

    private fun tmpDir(): File =
        java.nio.file.Files.createTempDirectory("rocketrel").toFile().also { dirs += it }

    @AfterTest
    fun cleanUp() {
        dirs.forEach { it.deleteRecursively() }
    }

    private val scope = TestScope()

    /**
     * A session whose network answers from [table] (absent = unreachable)
     * and which keeps downloads in [cache].
     */
    private fun session(table: Map<String, ByteArray>, cache: FirmwareCache?) =
        RocketReleaseSession(
            FirmwareRepository(fetch = { table[it] }, sha256 = { sha(it) }),
            scope,
            cache,
        )

    private fun online(manifest: String? = null, fc: ByteArray? = null): Map<String, ByteArray> =
        mapOf(
            FirmwareReleaseLocator.RELEASES_URL to listing.encodeToByteArray(),
            "https://x.test/m.json" to (manifest ?: manifest()).encodeToByteArray(),
            "https://x.test/oc.bin" to ocBytes,
            "https://x.test/fc.bin" to (fc ?: fcBytes),
        )

    private fun settle() = scope.runCurrent()

    // ── Finding the pair ─────────────────────────────────────────────────

    @Test
    fun thePairForThisRocketsBoardIsOffered() {
        val s = session(online(), cache = null)
        s.check(ocBoard = "v10", runningOc = "old-v10+1", runningFc = "old-v10+2")
        settle()
        val st = assertIs<RocketReleaseSession.State.Ready>(s.state.value)
        assertEquals("fw-v1.4.0", st.release.tag)
        assertEquals(ocVersion, st.bundle?.oc?.version)
        assertEquals(fcVersion, st.bundle?.fc?.version)
        assertTrue(st.boardKnown)
        assertFalse(st.offline)
        assertFalse(st.alreadyRunning)
    }

    @Test
    fun theBoardComesFromTheRunningVersionWhenNotProvisioned() {
        val s = session(online(), cache = null)
        s.check(ocBoard = null, runningOc = ocVersion, runningFc = fcVersion)
        settle()
        val st = assertIs<RocketReleaseSession.State.Ready>(s.state.value)
        assertNotNull(st.bundle)
        assertTrue(st.alreadyRunning, "both computers already run the pair")
    }

    @Test
    fun noPairForThisBoard_andAnUnknownBoard_saySo() {
        val s = session(online(), cache = null)
        s.check(ocBoard = "m2", runningOc = "x-m2+1", runningFc = "")
        settle()
        val st = assertIs<RocketReleaseSession.State.Ready>(s.state.value)
        assertNull(st.bundle)
        assertTrue(st.boardKnown)

        s.check(ocBoard = null, runningOc = "unknown", runningFc = "")
        settle()
        val st2 = assertIs<RocketReleaseSession.State.Ready>(s.state.value)
        assertNull(st2.bundle)
        assertFalse(st2.boardKnown)
    }

    @Test
    fun offlineTheSavedCatalogIsUsed_andWithNothingSavedItSaysSo() {
        val cache = FirmwareCache(tmpDir()) { sha(it) }
        val first = session(online(), cache)
        first.check(ocBoard = "v10", runningOc = "", runningFc = "")
        settle()

        val s = session(emptyMap(), cache)
        s.check(ocBoard = "v10", runningOc = "", runningFc = "")
        settle()
        val st = assertIs<RocketReleaseSession.State.Ready>(s.state.value)
        assertNotNull(st.bundle, "the bundles list survives in the saved manifest")
        assertTrue(st.offline)

        val empty = session(emptyMap(), cache = null)
        empty.check(ocBoard = "v10", runningOc = "", runningFc = "")
        settle()
        val failed = assertIs<RocketReleaseSession.State.Failed>(empty.state.value)
        assertTrue(failed.reason.contains("Could not reach"), failed.reason)
    }

    // ── Getting the bytes ────────────────────────────────────────────────

    private fun ready(s: RocketReleaseSession): FirmwareBundle {
        s.check(ocBoard = "v10", runningOc = "", runningFc = "")
        settle()
        return assertNotNull(assertIs<RocketReleaseSession.State.Ready>(s.state.value).bundle)
    }

    @Test
    fun bothImagesAreDownloadedAndProven() {
        val s = session(online(), cache = null)
        val b = ready(s)
        s.download(b)
        assertEquals(
            RocketReleaseSession.State.Downloading(b.oc, 1, keepOnly = false),
            s.state.value,
            "the card leaves the release view at once",
        )
        settle()
        val st = assertIs<RocketReleaseSession.State.Downloaded>(s.state.value)
        assertEquals("fw-v1.4.0", st.release.tag)
        assertEquals(b, st.bundle)
        assertContentEquals(ocBytes, st.oc)
        assertContentEquals(fcBytes, st.fc)
    }

    @Test
    fun aDamagedDownloadGivesNoBytes() {
        val bad = fcBytes.copyOf().also { it[10] = (it[10].toInt() xor 0xFF).toByte() }
        val s = session(online(fc = bad), cache = null)
        val b = ready(s)
        s.download(b)
        settle()
        val st = assertIs<RocketReleaseSession.State.Failed>(s.state.value)
        assertTrue(st.reason.contains("does not match"), st.reason)
    }

    @Test
    fun keptForOfflineUse_thenFlashedWithNoNetwork() {
        val cache = FirmwareCache(tmpDir()) { sha(it) }
        // Something from an older release, which keeping this one ages out.
        val staleBytes = byteArrayOf(1, 2, 3)
        val stale = FirmwareImage(
            file = "old.bin", project = "out_computer", version = "old", chipId = 9, chip = "",
            sizeBytes = 3, sha256 = sha(staleBytes), board = "v10",
        )
        cache.putImage(stale, staleBytes)

        val s = session(online(), cache)
        val b = ready(s)
        s.download(b, keepOnly = true)
        settle()
        val kept = assertIs<RocketReleaseSession.State.Kept>(s.state.value)
        assertEquals((ocBytes.size + fcBytes.size).toLong(), kept.bytesHeld)
        assertNull(cache.image(stale), "a superseded image ages out")

        // At the field: no signal, and both images still come back proven.
        val field = session(emptyMap(), cache)
        val b2 = ready(field)
        field.download(b2)
        settle()
        val got = assertIs<RocketReleaseSession.State.Downloaded>(field.state.value)
        assertContentEquals(ocBytes, got.oc)
        assertContentEquals(fcBytes, got.fc)
    }

    // ── Past the iOS cases: the guards before any work starts ────────────

    @Test
    fun nothingIsDownloadedBeforeACheck_orKeptWithNowhereToKeepIt() {
        val s = session(online(), cache = null)
        val b = ready(s)
        s.reset()
        assertEquals(RocketReleaseSession.State.Idle, s.state.value)
        s.download(b)
        assertEquals(
            RocketReleaseSession.State.Failed("No release selected. Check for a release first."),
            s.state.value,
        )

        ready(s)
        s.download(b, keepOnly = true)
        assertEquals(
            RocketReleaseSession.State.Failed("This device has nowhere to keep downloads."),
            s.state.value,
        )
    }
}
