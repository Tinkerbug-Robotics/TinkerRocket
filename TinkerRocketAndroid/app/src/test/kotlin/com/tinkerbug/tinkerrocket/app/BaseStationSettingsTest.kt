package com.tinkerbug.tinkerrocket.app

import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTextReplacement
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.TinkerRocketTheme
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.LoraRegionTable
import com.tinkerbug.tinkerrocket.session.LoraRegionText
import com.tinkerbug.tinkerrocket.session.RegionStatus
import com.tinkerbug.tinkerrocket.session.ScanChannelPick
import org.junit.Assert.assertEquals
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * The base station's settings as they are drawn (user 2026-12-28): the network
 * first, then the channel with a frequency that can be typed in, and the power.
 * iOS twin: BaseStationSettingsTests.  Which rocket is not shown there is in
 * [BoardScreensTest].
 */
@RunWith(AndroidJUnit4::class)
class BaseStationSettingsTest : BoardTestBench() {

    private fun code(id: String) = LoraRegionTable.profiles.first { it.id == id }.code

    /** A base station on a fixed channel that heard a rocket just now. */
    private fun station(region: String, automatic: Boolean = false, bwKHz: Double = 250.0): Board {
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation(NETWORK)
        station.reports(915.0, bwKHz)
        station.says("""{"type":"config_region","lrg":${code(region)},"lro":${if (automatic) 0 else code(region)}}""")
        station.hears(boardId = 2, name = "Main")
        return station
    }

    private fun Board.reports(mhz: Double, bwKHz: Double = 250.0, fixed: Boolean = true) =
        says("""{"type":"config","lf":$mhz,"lsf":8,"lbw":$bwKHz,"lcr":5,"lpw":-4,"lhd":$fixed,"lts":true}""")

    private var scans = 0

    private fun showStation(station: Board) = show {
        TinkerRocketTheme {
            SettingsScreen(
                store, syncer, scope, station = station.session, knownDevices = known, onOpenFrequencyScan = { scans++ },
            )
        }
    }

    /** Hopping there is no one frequency, and nothing to type. */
    @Test
    fun theRows_followTheLinkMode() {
        val station = station("US")
        showStation(station)
        for (text in listOf("Region", "United States", "915.00 MHz", "-4 dBm", SettingsCopy.RADIO_LINK_FOOTER)) {
            assertEquals(text, 1, count(text))
        }
        for (text in listOf(LoraRegionText.ROW_BAND, "LoRa Telemetry", SettingsCopy.CONNECT_BASE_STATION)) {
            assertEquals(text, 0, count(text))
        }
        val tops = listOf(SettingsCopy.RADIO_LINK, "Region", "Link Mode", "Frequency", "Frequency Scan", "Power")
            .map { compose.onNodeWithText(it).getUnclippedBoundsInRoot().top }
        assertEquals(tops.sorted(), tops)
        compose.onNodeWithText("Frequency Scan").performScrollTo().performClick()
        assertEquals(1, scans)

        station.reports(915.0, fixed = false)
        assertEquals(listOf(1, 0), listOf(count("Hopping"), count("915.00 MHz")))
    }

    /** The limits are on the region's page, those of both link modes.  Picked by Automatic, the one in use is named. */
    @Test
    fun theRegionsPage_hasItsLimits() {
        showStation(station("US", automatic = true))
        openRegion("Automatic (United States)")
        for (text in listOf(
            "United States rules", "902–928 MHz", "Power, One Channel", "Up to -4 dBm", "Power, Hopping", "Up to 22 dBm",
        )) {
            assertEquals(text, 1, count(text))
        }
        compose.onNodeWithText("← Back").performClick()
        assertEquals(1, count("915.00 MHz"))
    }

    /**
     * The page opens with how the region stands, by what the base station says of
     * itself and of the rocket it heard (`GAP-U22`), and all the regions can be
     * picked there.
     */
    @Test
    fun theRegionsPage_saysHowItStands() {
        val station = station("US")
        showStation(station)
        openRegion("United States")
        fun says(title: String, detail: String) =
            assertEquals("$title: $detail", listOf(1, 1), listOf(count(title), count(detail, substring = true)))
        says("United States rules", "The base station uses this region.")
        station.says("""{"type":"config_region","lrg":1,"lro":1,"lrr":2}""")
        compose.waitForIdle()
        says("Two regions in use", "The base station uses United States and a rocket uses Canada.")
        station.says("""{"type":"config_region","lrg":0,"lro":0,"lrr":0}""")
        compose.waitForIdle()
        says(RegionStatus.OFF, "The base station has no region yet.")
        assertEquals("nothing is limited", 0, count(LoraRegionText.LIMITS_TITLE))
        compose.onNodeWithText("Region: Automatic").performClick()
        compose.onNodeWithText("IREC").performScrollTo().performClick()
        compose.waitForIdle()
        assertEquals(1, station.sent(BleCommandId.SET_LORA_REGION).size)
    }

    private fun openRegion(says: String) {
        compose.onNodeWithText(says).performScrollTo().performClick()
        compose.waitForIdle()
    }

    /** IREC keeps the channel through power-off, on both boards. */
    @Test
    fun irec_saysWhereBothBoardsStart() {
        showStation(station("IC", bwKHz = 500.0))
        openRegion("IREC")
        assertEquals(
            listOf(1, 1, 1),
            listOf(LoraRegionText.ROW_STARTS_ON, "912.6 MHz", LoraRegionText.STARTS_ON_BOTH).map { count(it) },
        )
    }

    @Test
    fun aFrequencyIsTyped_andTheMoveIsFollowed() {
        val station = station("IC", bwKHz = 500.0)
        showStation(station)
        compose.onNodeWithText("915.00 MHz").performScrollTo().performClick()
        assertEquals(1, count(ScanChannelPick.entryNote(500f, code("IC"))))
        compose.onNodeWithText("Switch to 915.00 MHz").assertIsNotEnabled()
        fun type(text: String) = compose.onNode(hasSetTextAction() and hasText("Frequency in MHz"))
            .performTextReplacement(text)
        type("912")
        assertEquals(1, count("912.00 MHz can’t be used in IREC."))
        compose.onNodeWithText("Switch to 912.00 MHz").assertIsNotEnabled()
        type("918,2")
        compose.onNodeWithText("Switch to 918.20 MHz").assertIsEnabled().performClick()
        assertEquals(
            listOf(Commands.loraConfig(918.2f, 500f, 8, 5, -4).toList()), station.sent(BleCommandId.LORA_CONFIG),
        )
        assertEquals("the dialog is closed", listOf(0, 1), listOf(count("Frequency in MHz"), count("Applying 918.20 MHz…")))
        assertEquals("not said before the base station does", 0, count("918.20 MHz"))
        station.reports(918.2, 500.0)
        assertEquals(listOf(1, 0), listOf(count("918.20 MHz"), count("Applying 918.20 MHz…")))
    }

    /** With no rocket heard there is nothing to move, and the dialog says so. */
    @Test
    fun withNoRocketHeard_theFrequencyStays() {
        val station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation(NETWORK)
        station.reports(915.0)
        showStation(station)
        compose.onNodeWithText("915.00 MHz").performScrollTo().performClick()
        assertEquals("on the page and here", 2, count(station.session.loraApplyRefusal()!!.message))
        compose.onNodeWithText("Switch to 915.00 MHz").assertIsNotEnabled()
    }

    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w320dp-h640dp-hdpi", fontScale = 2f)
    fun theLargestText_cutsNothingOff() {
        showStation(station("IC", bwKHz = 500.0))
        assertEquals(emptyList<String>(), compose.cut() + compose.broken())
        assertEquals(1, count("915.00 MHz"))
        openRegion("IREC")
        assertEquals(emptyList<String>(), compose.cut() + compose.broken())
    }
}
