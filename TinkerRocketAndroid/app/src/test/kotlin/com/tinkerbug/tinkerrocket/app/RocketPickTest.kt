package com.tinkerbug.tinkerrocket.app

import com.tinkerbug.tinkerrocket.protocol.RocketPackage
import com.tinkerbug.tinkerrocket.session.DeviceIdentity
import com.tinkerbug.tinkerrocket.session.RocketUpdatePairRefusal
import com.tinkerbug.tinkerrocket.session.RocketUpdateTarget
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.fail
import org.junit.Test
import java.io.ByteArrayInputStream
import java.io.File

/**
 * What the rocket update card makes of a .trfw, a release's pair and picked
 * files (docs/plans/rocket-firmware-bundle.md, Phase 2). iOS twin:
 * RocketPackageTests.testAPackageOnTheCardIsCheckedLikeTwoFiles. Plain JUnit:
 * the pick is pure, so no Android runtime is needed.
 */
class RocketPickTest {

    private val identity = DeviceIdentity(
        firmwareVersion = "0ld00000-v10+20261201-0900",
        fcFirmwareVersion = "0ld00000-v10+20261201-0901",
    )

    private fun fixture(name: String): ByteArray {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "")
            .resolve("rocket_package/$name")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        return f.readBytes()
    }

    @Test
    fun aPackageOnTheCardIsCheckedLikeTwoFiles() {
        val pick = pickRocketPackage(fixture("ok.trfw"), "mantis.trfw", identity)
        assertNotNull(pick.error, pick.pair)
        val pair = pick.pair!!
        assertEquals("mantis.trfw (local-c0ffee12)", pair.source)
        assertEquals(
            RocketUpdateTarget("c0ffee12-v10+20261211-1200", "c0ffee12-v10+20261211-1201"),
            pair.target,
        )

        val bad = pickRocketPackage(fixture("compressed.trfw"), "zipped.trfw", identity)
        assertNull(bad.pair)
        assertEquals(RocketPackage.Failure.COMPRESSED.message, bad.error)

        // A release's pair goes through the same checks.
        val release = adoptRocketRelease("fw-v1.4.0", pair.oc, pair.fc, identity)
        assertEquals("Release fw-v1.4.0", release.pair?.source)
    }

    /** iOS `RocketUpdatePick.load`: one file is a package by its content or its name. */
    @Test
    fun oneTrfwIsReadAsAPackage_twoBinFilesAsAPair() {
        val ok = fixture("ok.trfw")
        assertEquals(
            "download (local-c0ffee12)",
            loadRocketPick(listOf("download" to ok), identity).pair?.source,
        )
        assertEquals(
            RocketPackage.Failure.NOT_PACKAGE.message,
            loadRocketPick(listOf("x.TRFW" to fixture("not_a_zip.trfw")), identity).error,
        )

        val p = pickRocketPackage(ok, "mantis.trfw", identity).pair!!
        val two = loadRocketPick(listOf("fc.bin" to p.fc, "oc.bin" to p.oc), identity).pair!!
        assertEquals("fc.bin + oc.bin", two.source)
        assertArrayEquals(p.oc, two.oc)
        assertEquals(
            RocketUpdatePairRefusal.NOT_TWO.message,
            loadRocketPick(listOf("oc.bin" to p.oc), identity).error,
        )
    }

    @Test
    fun aFileTooLargeToBeAPackageIsNotRead() {
        assertArrayEquals(ByteArray(10) { 1 }, readCapped(ByteArrayInputStream(ByteArray(10) { 1 }), 10))
        assertNull(readCapped(ByteArrayInputStream(ByteArray(11)), 10))
    }
}
