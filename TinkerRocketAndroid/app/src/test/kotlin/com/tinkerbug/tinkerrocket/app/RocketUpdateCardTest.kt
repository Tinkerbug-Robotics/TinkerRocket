package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.ui.Modifier
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.FirmwareReleaseLocator
import com.tinkerbug.tinkerrocket.protocol.FirmwareRepository
import com.tinkerbug.tinkerrocket.session.OtaSession
import com.tinkerbug.tinkerrocket.session.RocketPackageInbox
import com.tinkerbug.tinkerrocket.session.RocketReleaseSession
import com.tinkerbug.tinkerrocket.session.RocketUpdatePlan
import com.tinkerbug.tinkerrocket.session.RocketUpdateSession
import com.tinkerbug.tinkerrocket.session.RocketUpdateStore
import java.io.File
import org.junit.Assert.assertEquals
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The firmware page's update of both computers
 * (docs/plans/rocket-firmware-bundle.md).  It is the board that is updated: its
 * rocket can have another one, which is not.  iOS twin:
 * RocketUpdateSessionFlowTests.testThePageUpdatesTheBoard.
 */
@RunWith(AndroidJUnit4::class)
class RocketUpdateCardTest : BoardTestBench() {

    private val board = Board("BOARD1").apply { telemetry() }
    private val updates = RocketUpdateStore(null)
    private val ota = OtaSession(scope, { board.session })
    private val update = RocketUpdateSession(scope, ota, updates, { board.session })

    /** A published release with the pair for a V10. */
    private val release = RocketReleaseSession(
        FirmwareRepository(
            fetch = { url -> (if (url == FirmwareReleaseLocator.RELEASES_URL) LISTING else MANIFEST).encodeToByteArray() },
            sha256 = { "" },
        ),
        scope,
    )

    /** The package's pair, checked against the board. */
    private fun picked() = pickRocketPackage(
        File(System.getProperty("tr.appBehaviorFixtures")!!, "rocket_package/ok.trfw").readBytes(),
        "mantis.trfw", board.session.identity.value,
    )

    private fun showCard(pick: RocketPairPick = RocketPairPick()) = show {
        Column(Modifier.verticalScroll(rememberScrollState())) {
            RocketUpdateCard(
                board.session, update, ota, updates, scope, pick,
                onChoosePair = {}, onClearPick = {}, onPick = {}, release = release, inbox = RocketPackageInbox(),
            )
        }
    }

    private fun tap(text: String) {
        compose.onNodeWithText(text).performScrollTo().performClick()
        compose.waitForIdle()
    }

    @Test
    fun itIsTheBoardThatIsUpdated() {
        board.runs(OLD_OC, OLD_FC)
        val pick = picked()
        showCard(pick)
        assertEquals(1, count("Update the board"))
        assertEquals("both images", 2, count("Matches this board"))

        tap("Update board")
        assertEquals(1, count("Update the board?"))
        compose.onNodeWithText("Cancel").performClick()

        // Both computers run the pair: the run has nothing left to send.
        val pair = pick.pair!!
        board.runs(pair.target.ocVersion, pair.target.fcVersion)
        update.start(pair.oc, pair.fc, pair.target, RocketUpdatePlan.Mode.FINISH)
        assertEquals(1, count("Board updated", substring = true))
    }

    /** By the board's revision, which the firmware it runs names here. */
    @Test
    fun aRelease_isForTheBoardOrNot() {
        board.runs(NEW_OC, NEW_FC)
        showCard()
        tap("Check for a published release…")
        assertEquals(1, count("This board already runs this pair, so this is a re-flash, not an update."))

        tap("Cancel")
        board.runs(OLD_OC.replace("v10", "v9"), OLD_FC.replace("v10", "v9"))
        tap("Check for a published release…")
        assertEquals(1, count("This release has no firmware for this board. Use files instead."))

        tap("Cancel")
        board.runs(OLD_OC.replace("-v10", ""), OLD_FC.replace("-v10", ""))
        tap("Check for a published release…")
        assertEquals(
            1,
            count("This board hasn't reported its revision, so the release's pair can't be chosen. Use files instead."),
        )
    }

    /** Until then the board is sent no settings. */
    @Test
    fun aRunThatStopped_canBeDiscarded() {
        board.runs(OLD_OC, OLD_FC)
        val pair = picked().pair!!
        updates.begin(board.unitId, pair.target, pair.oc, pair.fc)
        showCard()
        tap("Discard")
        assertEquals(1, count("Settings are sent to the board again.", substring = true))
    }

    private companion object {
        const val OLD_OC = "0ld00000-v10+20261201-0900"
        const val OLD_FC = "0ld00000-v10+20261201-0901"
        const val NEW_OC = "c0ffee12-v10+20261211-1200"
        const val NEW_FC = "c0ffee12-v10+20261211-1201"

        const val LISTING =
            """[{"tag_name":"fw-v1.4.0","prerelease":false,"assets":[""" +
                """{"name":"manifest.json","browser_download_url":"https://x.test/m.json"}]}]"""

        fun image(file: String, project: String, version: String) =
            """{"file":"$file","project":"$project","version":"$version","chip_id":9,"chip":"ESP32-S3",""" +
                """"size":300,"sha256":"${"0".repeat(64)}","board":"v10"}"""

        val MANIFEST =
            """{"manifest_version":1,"tag":"fw-v1.4.0","images":[""" +
                image("oc.bin", "out_computer", NEW_OC) + "," +
                image("fc.bin", "flight_computer", NEW_FC) + "]," +
                """"bundles":[{"product":"tinker-mantis","board":"v10","oc":"oc.bin","fc":"fc.bin"}]}"""
    }
}
