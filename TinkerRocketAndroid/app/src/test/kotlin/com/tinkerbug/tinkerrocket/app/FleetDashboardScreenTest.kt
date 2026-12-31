package com.tinkerbug.tinkerrocket.app

import android.app.Application
import android.content.Intent
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.SemanticsMatcher
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotDisplayed
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.test.hasAnyAncestor
import androidx.compose.ui.test.hasClickAction
import androidx.compose.ui.test.hasContentDescription
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.isDialog
import androidx.compose.ui.test.longClick
import androidx.compose.ui.test.onAllNodesWithContentDescription
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithContentDescription
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.onRoot
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTouchInput
import androidx.compose.ui.unit.dp
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.BatteryText
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.DashboardSection
import com.tinkerbug.tinkerrocket.session.DeploymentKind
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.DisplayPhase
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FlightSeen
import com.tinkerbug.tinkerrocket.session.LinkLoss
import com.tinkerbug.tinkerrocket.session.LoraDot
import com.tinkerbug.tinkerrocket.session.LoraRegionTable
import com.tinkerbug.tinkerrocket.session.PadVerdict
import com.tinkerbug.tinkerrocket.session.PhoneHeight
import com.tinkerbug.tinkerrocket.session.PowerOnText
import com.tinkerbug.tinkerrocket.session.PyroLadder
import com.tinkerbug.tinkerrocket.session.PyroRocket
import com.tinkerbug.tinkerrocket.session.RecoveryProfile
import com.tinkerbug.tinkerrocket.session.RocketKey
import com.tinkerbug.tinkerrocket.session.RowTap
import com.tinkerbug.tinkerrocket.session.SavedLanding
import com.tinkerbug.tinkerrocket.session.SavedLandingText
import com.tinkerbug.tinkerrocket.session.UnitSystem
import com.tinkerbug.tinkerrocket.session.recoveryOf
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Shadows.shadowOf
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * The connected dashboard: a row for every rocket, which stay at the top, and
 * the cards of the one that was tapped.  Which rocket a board heard over the
 * radio is in, is by this phone's list.  iOS twin: `BoardScreensTests`.
 */
@RunWith(AndroidJUnit4::class)
class FleetDashboardScreenTest : BoardTestBench() {

    private lateinit var station: Board

    @Before fun connect() {
        station = Board("STATION", BleDeviceType.BASE_STATION)
        station.saysItIsABaseStation(NETWORK)
    }

    /** What the cards under the rows are of. */
    private var section: DashboardSection? = null

    /** The rows, without the cards. */
    private fun showRows() {
        val fleet = fleetOf(station)
        show {
            FleetDashboardContent(
                fleet, store, station.device, phoneLocation = null, deviceContent = { _, of -> section = of },
            )
        }
    }

    private val isRow = SemanticsMatcher.keyIsDefined(SemanticsProperties.Selected) and hasClickAction()

    /** The rows from the top: what it is called, up to the phase. The one on screen has a star. */
    private fun rows(): List<String> {
        compose.waitForIdle()
        return compose.onAllNodes(isRow).fetchSemanticsNodes().map {
            val spoken = it.config[SemanticsProperties.ContentDescription].single()
            val name = spoken.substringBefore(", On pad").substringBefore(", Boost").substringBefore(", Landed")
            if (it.config[SemanticsProperties.Selected]) "$name*" else name
        }
    }

    private fun row(name: String) = compose.onNode(isRow and hasContentDescription(name, substring = true))

    private fun tap(name: String) {
        row(name).performClick()
        compose.waitForIdle()
    }

    // ── Which rocket is on screen ────────────────────────────────────────

    /** The cards, and with them the rocket that the radio follows. */
    @Test
    fun aTap_switchesTheWholeRocket() {
        rocket("Atlas", board = "BOARD1")
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        station.hears(boardId = 1, name = "Bench 1")
        station.hears(boardId = 2, name = "Bench 2")
        showRows()
        assertEquals(listOf("Atlas, Bench 1*", "Bench 2"), rows())
        assertEquals(1, (section as DashboardSection.FocusedRelay).rocketId)

        tap("Bench 2")
        assertEquals(listOf("Atlas, Bench 1", "Bench 2*"), rows())
        assertEquals(2, (section as DashboardSection.FocusedRelay).rocketId)
        assertEquals(2, station.session.focusRocketId.value)
        assertEquals(listOf(listOf(BleCommandId.SET_FOCUS_ROCKET_BS.toByte(), 2.toByte())), station.sent(BleCommandId.SET_FOCUS_ROCKET_BS))
        tap("Bench 2")
        assertEquals("it is there already", 1, station.sent(BleCommandId.SET_FOCUS_ROCKET_BS).size)
    }

    /** Its radio settings are not read yet, so it may not be able to follow both. */
    @Test
    fun aTapAsksFirst_whileTheFollowedOneIsInTheAir() {
        station.hears(boardId = 1, name = "Bench 1", state = "INFLIGHT")
        station.hears(boardId = 2, name = "Bench 2")
        showRows()
        tap("Bench 2")
        assertEquals(listOf("Bench 1*", "Bench 2"), rows())
        compose.onNodeWithText(RowTap.CONFIRM_TITLE).assertIsDisplayed()
        assertEquals(1, count("Bench 1 is in flight", substring = true))
        compose.onNodeWithText("Cancel").performClick()
        assertEquals(listOf("Bench 1*", "Bench 2"), rows())
        tap("Bench 2")
        compose.onNodeWithText("Switch").performClick()
        assertEquals(listOf("Bench 1", "Bench 2*"), rows())
        assertEquals(0, count(RowTap.CONFIRM_TITLE))
    }

    /** By a long press. The one on screen always has a row. */
    @Test
    fun aHiddenRow_comesBackFromTheBaseStationsLine() {
        station.hears(boardId = 1, name = "Bench 1")
        station.hears(boardId = 2, name = "Bench 2")
        showRows()
        row("Bench 1").performTouchInput { longClick() }
        assertEquals(0, count("Hide"))
        row("Bench 2").performTouchInput { longClick() }
        compose.onNodeWithText("Hide").performClick()
        assertEquals(listOf("Bench 1*"), rows())
        compose.onNodeWithText("1 Hidden").performClick()
        assertEquals(listOf("Bench 1*", "Bench 2"), rows())
        assertEquals(0, count("Hidden", substring = true))
        // Not while it is in the air.
        station.hears(boardId = 2, name = "Bench 2", state = "INFLIGHT")
        compose.waitForIdle()
        row("Bench 2").performTouchInput { longClick() }
        assertEquals(0, count("Hide"))
    }

    @Test
    fun aBaseStationThatHearsNone_saysSo_andKeepsItsOwnLine() {
        showDashboard(station)
        assertEquals(emptyList<String>(), rows())
        assertEquals(listOf(1, 1), listOf("No rocket heard yet", "Searching for rocket…").map(::count))
        assertEquals(listOf(1, 1), listOf("Log Off", "+ Add").map(::count))
    }

    /** On screen by its own link, and the radio is what will be left of it. */
    @Test
    fun theBaseStationsLine_saysWhetherItHearsTheRocketOnScreen() {
        val board = Board("BOARD1").also { it.reports() }
        board.says("""{"type":"config_identity","uid":"BOARD1","un":"Bench 1","dt":"R","nid":$NETWORK,"rid":1}""")
        showDashboard(board, station)
        assertEquals(listOf(0, 1, 1), listOf("No base station connected", "Not Connected", "+ Add").map(::count))
        station.hears(boardId = 1, name = "Bench 1")
        assertEquals(listOf(1, 0), listOf("Connected", "Not Connected").map(::count))
    }

    /** So the Signal card has the LoRa bar and the way to it as well (user, 2026-12-28). */
    @Test
    fun withABaseStation_theSignalCardHasTheRadioOfTheRocketOnScreen() {
        val board = Board("BOARD1").also { it.reports() }
        board.says("""{"type":"config_identity","uid":"BOARD1","un":"Bench 1","dt":"R","nid":$NETWORK,"rid":1}""")
        val radio = listOf("LoRa", "-71 dBm")
        showDashboard(board)
        assertEquals(listOf(0, 0), radio.map(::count))
        showDashboard(board, station)
        assertEquals("not heard yet", listOf(1, 0), radio.map(::count))
        station.says("""{"rid":1,"run":"Bench 1","st":"READY","rssi":-71}""")
        compose.waitForIdle()
        assertEquals(listOf(1, 1), radio.map(::count))
        station.says("""{"rid":2,"run":"Bench 2","st":"READY","rssi":-88}""")
        compose.waitForIdle()
        assertEquals("another rocket's", listOf(1, 1, 0), (radio + "-88 dBm").map(::count))
    }

    /**
     * While a base station is connected Readiness has a LoRa dot: whether that
     * hears the rocket on screen (user, 2026-12-28).  It never changes the
     * verdict, and its page stays right when the base station goes.
     */
    @Test
    fun withABaseStation_readinessHasALoraDot() {
        val board = Board("BOARD1").also { it.reports() }
        board.says("""{"type":"config_identity","uid":"BOARD1","un":"Bench 1","dt":"R","nid":$NETWORK,"rid":1}""")
        /** Everything green, over the rocket's own link. */
        fun green() = board.saysNow("""{"st":"PRELAUNCH","fs":16,"vol":7.9,"nsat":12,"h":${0x101555}}""")
        fun hears(id: Int) {
            station.saysNow("""{"rid":$id,"run":"Bench $id","st":"PRELAUNCH","rssi":-71}""")
            green()
        }
        val dot = hasText(LoraDot.NAME) and hasClickAction()
        fun opens() = compose.onAllNodes(dot).fetchSemanticsNodes().size

        green()
        showDashboard(board)
        row("Ready to fly").assertIsDisplayed()
        assertEquals("no base station", 0, count("LoRa"))

        showDashboard(board, station)
        green()
        assertEquals("the dot and the bar", 2, count("LoRa"))
        assertEquals(1, opens())
        row("Ready to fly").assertIsDisplayed()
        hears(2)
        assertEquals("another rocket's", 1, opens())

        compose.onNode(dot).performScrollTo().performClick()
        compose.waitForIdle()
        val never = LoraDot.NeverHeard.detail
        assertEquals(
            listOf(1, 1, 1, 1, 1),
            listOf("Radio Link", never.why, never.fix, "If You Fly Anyway", never.flight).map(::count),
        )
        hears(1)
        assertEquals("the page follows the dot", listOf(1, 0), listOf("It is good now.", "If You Fly Anyway").map(::count))
        assertEquals("a green dot has nothing to say", 0, opens())
        // Not "good now" of a link nobody can see.
        showDashboard(board)
        green()
        assertEquals(listOf(0, 0), listOf("LoRa", "It is good now.").map(::count))
        row("Ready to fly").assertIsDisplayed()
    }

    /** Through the base station the bar is empty once the rocket is not heard, as the dot says. */
    @Test
    fun throughTheBaseStation_theDotAndTheBarSayWhenItIsNotHeard() {
        station.saysNow("""{"rid":1,"run":"Bench 1","st":"PRELAUNCH","vol":7.9,"nsat":12,"rssi":-71,"h":${0x101555}}""")
        showDashboard(station)
        assertEquals(listOf(2, 1), listOf("LoRa", "-71 dBm").map(::count))
        assertEquals(0, compose.onAllNodes(hasText(LoraDot.NAME) and hasClickAction()).fetchSemanticsNodes().size)
        // The base station goes on sending the last frame, with its age.
        nowMs = System.currentTimeMillis() - 20_000
        station.says("""{"rid":1,"run":"Bench 1","st":"PRELAUNCH","vol":7.9,"nsat":12,"rssi":-71,"h":${0x101555}}""")
        showDashboard(station)
        assertEquals(listOf(2, 0), listOf("LoRa", "-71 dBm").map(::count))
        assertEquals(1, compose.onAllNodes(hasText(LoraDot.NAME) and hasClickAction()).fetchSemanticsNodes().size)
    }

    /**
     * A base station and a rocket on two LoRa regions are matched, and it is said
     * above the cards.  Another rocket on screen is no reason to send it again.
     */
    @Test
    fun theRegionsOfTheBoards_areMatchedOnce_whicheverRocketIsOnScreen() {
        fun region(id: String) = LoraRegionTable.profiles.first { it.id == id }.code
        val board = Board("BOARD1").also { it.reports() }
        board.says("""{"type":"config_identity","uid":"BOARD1","un":"Bench 1","dt":"R","nid":$NETWORK,"rid":1}""")
        board.says("""{"type":"config_region","lrg":${region("US")},"lro":0}""")
        board.says("""{"st":"READY","fs":16}""")
        station.says("""{"type":"config_region","lrg":${region("IC")},"lro":${region("IC")}}""")
        station.hears(boardId = 2, name = "Bench 2")
        fun picks() = board.sent(BleCommandId.SET_LORA_REGION).size
        fun runs() {
            compose.mainClock.advanceTimeBy(2_100)
            compose.waitForIdle()
        }
        showDashboard(board, station)
        runs()
        assertEquals(1, picks())
        tap("Bench 2")
        runs()
        tap("Bench 1")
        runs()
        assertEquals("sent before", 1, picks())
        board.says("""{"type":"config_region","lrg":${region("IC")},"lro":${region("IC")}}""")
        runs()
        compose.onNodeWithText("Bench 1 switched to the IREC region", substring = true).assertIsDisplayed()
    }

    /** What the Battery card's row of [board] reads out; null: there is none. */
    private fun batteryRow(board: String): String? {
        compose.waitForIdle()
        return compose.onAllNodesWithContentDescription(board).fetchSemanticsNodes().singleOrNull()
            ?.config?.get(SemanticsProperties.StateDescription)
    }

    /**
     * Voltage, charge and current of the rocket and of the base station that is
     * connected, whichever link the rocket is on (user, 2026-12-28, whose base
     * station's current was nowhere beside a rocket on Bluetooth).
     */
    @Test
    fun theBatteryCard_hasTheRocketsCurrent_andTheBaseStations() {
        val board = Board("BOARD1").also { it.reports() }
        board.says("""{"type":"config_identity","uid":"BOARD1","un":"Bench 1","dt":"R","nid":$NETWORK,"rid":1}""")
        board.saysNow("""{"st":"READY","fs":16,"soc":88,"vol":8.12,"cur":231}""")
        val rocket = "Voltage 8.12 V, OK, charge 88%, current 231 mA"
        showDashboard(board)
        assertEquals(rocket, batteryRow("Rocket"))
        // The colour says it all: the word is for TalkBack, and no limits stand there (owner, 2026-12-30).
        assertEquals(listOf(0, 0), listOf("OK", "Minimum to fly").map { count(it, substring = true) })
        assertNull(batteryRow("Base Stn"))

        station.saysNow("""{"bsoc":96.4,"bvol":4.11}""")
        showDashboard(board, station)
        assertEquals(rocket, batteryRow("Rocket"))
        assertEquals("a board that does not measure it", "Voltage 4.11 V, OK, charge 96%, current —", batteryRow("Base Stn"))
        station.saysNow("""{"bsoc":96.4,"bvol":4.11,"bcur":412}""")
        assertEquals("Voltage 4.11 V, OK, charge 96%, current 412 mA", batteryRow("Base Stn"))

        // The Details page has the charge to a tenth.
        val fleet = fleetOf(board, station)
        show { RocketDetailsScreen(fleet, board.device, onBack = {}) {} }
        assertEquals("Voltage 8.12 V, OK, charge 88.0%, current 231 mA", batteryRow("Rocket"))
        assertEquals("Voltage 4.11 V, OK, charge 96.4%, current 412 mA", batteryRow("Base Stn"))
        // Without the base station its row goes.
        showDashboard(board)
        assertEquals(rocket, batteryRow("Rocket"))
        assertNull(batteryRow("Base Stn"))
    }

    /** Before it hears a rocket, and once it does. */
    @Test
    fun theBaseStationsCurrent_isThereWithoutARocket() {
        val base = "Voltage 4.11 V, OK, charge 96%, current 412 mA"
        station.saysNow("""{"soc":0,"vol":0,"cur":0,"bsoc":96.4,"bvol":4.11,"bcur":412}""")
        showDashboard(station)
        assertEquals(base, batteryRow("Base Stn"))
        assertNull(batteryRow("Rocket"))

        station.saysNow("""{"rid":1,"run":"Bench 1","st":"READY","soc":77,"vol":7.91,"cur":198,"bsoc":96.4,"bvol":4.11,"bcur":412}""")
        assertEquals(base, batteryRow("Base Stn"))
        assertEquals("Voltage 7.91 V, OK, charge 77%, current 198 mA", batteryRow("Rocket"))
    }

    /**
     * A base station that runs out of battery takes the radio link with it, so its
     * line and its row say so: from the second frame, and also from a frame about a
     * rocket that is not followed (#2157, T11-S6).
     */
    @Test
    fun aLowBaseStationBattery_isSaidUnderItsLine() {
        val low = "Base station battery low, 18%. Charge it or plug in USB power."
        station.saysNow("""{"rid":1,"run":"Bench 1","st":"READY","bsoc":18,"bvol":3.62,"bcur":-90}""")
        showDashboard(station)
        assertEquals("one reading is not enough", 0, count(low))
        station.saysNow("""{"rid":2,"run":"Bench 2","st":"READY","bsoc":18,"bvol":3.62,"bcur":-90}""")
        assertEquals(1, count(low))
        assertEquals("Voltage 3.62 V, Low, charge 18%, current -90 mA", batteryRow("Base Stn"))
        // It is on USB power now.
        station.saysNow("""{"rid":1,"run":"Bench 1","st":"READY","bsoc":18,"bvol":3.70,"bcur":400}""")
        assertEquals(0, count(low))
    }

    /** Two flight computers side by side: a tap brings the other one's cards, and its tools. */
    @Test
    fun ofTwoBoardsConnectedDirectly_aTapShowsTheOther() {
        rocket("Atlas", board = "BOARD1")
        val (first, second) = listOf("BOARD1", "BOARD2").map { id -> Board(id).also { it.reports() } }
        val fleet = showDashboard(first, second)
        assertEquals(listOf(true, false), rows().map { it.endsWith("*") })
        assertEquals(0, count("Current Rocket: Unassigned ›"))
        assertEquals(listOf(1, 1), listOf("No base station connected", "+ Add").map(::count))
        tap(second.session.displayName)
        assertEquals(listOf(false, true), rows().map { it.endsWith("*") })
        assertEquals("BOARD2", fleet.activeDeviceId.value)
        assertEquals(1, count("Current Rocket: Unassigned ›"))
    }

    /** What the board of a rocket called Atlas says now, on screen. */
    private fun Board.saysNow(json: String) {
        nowMs = System.currentTimeMillis()
        says(json)
        compose.waitForIdle()
    }

    private fun powerOff() {
        compose.onNodeWithText("Power off").performScrollTo().performClick()
        compose.waitForIdle()
    }

    /** The button of the question, which is over the one on the page. */
    private fun answer(text: String) {
        compose.onNode(hasText(text) and hasAnyAncestor(isDialog())).performClick()
        compose.waitForIdle()
    }

    /**
     * The "+1" of the verdict (user, 2026-12-28): a tap on it opens every
     * reason right there, however far down the page is, and the next closes them.
     */
    @Test
    fun aTapOnTheVerdict_opensItsReasons() {
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        // No battery reading, and the EKF not settled yet.
        board.saysNow("""{"st":"READY","fs":16,"nsat":12,"h":${0x100165}}""")
        val reasons = PadVerdict.of(board.session.telemetry.value, relayed = false).reasons.map { it.long }
        assertEquals(reasons.toString(), 2, reasons.size)
        assertEquals(listOf(0, 0), reasons.map(::count))
        compose.onNodeWithText("Power off").performScrollTo()
        compose.onNodeWithText("Readiness").assertIsNotDisplayed()
        tap("Not ready")
        assertEquals("at the bar, and not in Readiness as well", listOf(1, 1), reasons.map(::count))
        row(reasons[0]).assertIsDisplayed()
        row(reasons[1]).assertIsDisplayed()
        compose.onNodeWithText("Readiness").assertIsNotDisplayed()
        tap("Not ready")
        assertEquals(listOf(0, 0), reasons.map(::count))

        // Another rocket's are its own to open.
        tap("Not ready")
        val other = Board("BOARD2").also { it.reports() }
        showDashboard(board, other)
        tap(other.session.displayName)
        tap(board.session.displayName)
        assertEquals(0, count(reasons[1]))
    }

    /**
     * Over the radio, beside a green verdict, Readiness says what nobody can
     * check there. With a reason there is something else to see to first.
     */
    @Test
    fun overTheRadio_whatIsNotCheckedIsSaid() {
        val notOverRadio = PadVerdict.notOverRadio(TelemetryData())
        fun hears(health: Int, more: String = "") = station.says(
            """{"rid":1,"run":"Main Mantis","st":"PRELAUNCH","vol":8.1,"nsat":12,"h":$health$more}""",
        )
        hears(0x100555)
        showDashboard(station)
        row("Ready to fly").assertIsDisplayed()
        assertEquals(1, count(notOverRadio))
        hears(0x100555, more = ""","dup":1""")
        compose.waitForIdle()
        row("two boards, one ID").assertIsDisplayed()
        assertEquals(0, count(notOverRadio))

        val board = Board("BOARD2").also { it.reports() }
        showDashboard(board)
        board.saysNow("""{"st":"PRELAUNCH","fs":16,"vol":8.1,"nsat":12,"h":${0x100555}}""")
        row("Ready to fly").assertIsDisplayed()
        assertEquals("Bluetooth carries them", 0, count(notOverRadio))
    }

    /** Green says only that a charge is connected, and read as good beside "pyro not sent" (user, 2026-12-28). */
    @Test
    fun whileTheBoardLacksItsRocketsPyroSettings_thePyroDotIsRed() {
        val atlas = rocket("Atlas", board = "BOARD1")
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        store.edit(atlas) { it.copy(pyro1Enabled = true) }
        store.delivered("BOARD1", setOf(ConfigGroup.PYRO))
        station.says("""{"rid":1,"run":"Bench 1","st":"PRELAUNCH","vol":8.1,"nsat":12,"h":${0x100555 or (1 shl 12)}}""")
        showDashboard(station)
        fun dots() = listOf("Pyro 1", "Battery").map {
            compose.onNode(hasText(it) and SemanticsMatcher.keyIsDefined(SemanticsProperties.StateDescription))
                .fetchSemanticsNode().config[SemanticsProperties.StateDescription]
        }
        val (good, bad) = "Good" to "Red"
        row("Ready to fly").assertIsDisplayed()
        assertEquals(listOf(good, good), dots())
        // Its board still has the channel enabled.
        store.edit(atlas) { it.copy(pyro1Enabled = false) }
        compose.waitForIdle()
        row("pyro not sent").assertIsDisplayed()
        assertEquals(listOf(bad, good), dots())
    }

    /** Power off sends nothing until the question is answered, and the question names the rocket and its state. */
    @Test
    fun powerOff_asksFirst() {
        rocket("Atlas", board = "BOARD1")
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        fun asks(first: String) {
            powerOff()
            assertEquals(first, listOf(1, 1), listOf(count("Power off Atlas?"), count(first, substring = true)))
        }
        board.saysNow("""{"st":"READY","fs":16}""")
        asks("It is on and waiting for launch.")
        answer("Cancel")
        assertEquals(0, count("Power off Atlas?"))
        // Asked on old data too, also when that says "in flight".
        board.saysNow("""{"st":"INFLIGHT","fs":17,"ds":1,"age":12000}""")
        asks("Last heard 12 s ago: in flight.")
        answer("Cancel")
        assertEquals(emptyList<List<Byte>>(), board.sent(BleCommandId.POWER_TOGGLE))
        board.saysNow("""{"st":"LANDED","fs":1617,"h":${0x5000}}""")
        asks("CH1 and CH2 did not fire.")
        answer("Power off")
        assertEquals(listOf(listOf<Byte>(8, 0)), board.sent(BleCommandId.POWER_TOGGLE))
        assertEquals(1, count("Powering off…"))
    }

    /** In flight the board keeps its power on: the button says why. */
    @Test
    fun powerOff_isGreyedInFlight() {
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        board.saysNow("""{"st":"READY","fs":16}""")
        powerOff()
        // Launched while the question stood.
        board.saysNow("""{"st":"INFLIGHT","fs":17}""")
        answer("Power off")
        assertEquals(emptyList<List<Byte>>(), board.sent(BleCommandId.POWER_TOGGLE))
        compose.onNodeWithText("Power off").performScrollTo().assertIsNotEnabled()
        assertEquals(1, count("In flight. The board keeps its power on until it has landed."))
        board.saysNow("""{"st":"INFLIGHT","fs":273}""")
        compose.onNodeWithText("Power off").performScrollTo().assertIsNotEnabled()
        assertEquals(1, count("A simulated flight is running. Stop it first."))
    }

    /** The board stayed on, and the button is there for another try. */
    @Test
    fun powerOff_thatDidNotHappen() {
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        board.saysNow("""{"st":"READY","fs":16}""")
        powerOff()
        answer("Power off")
        val asked = nowMs
        for (second in 1..4) {
            nowMs = asked + second * 1000
            board.says("""{"st":"READY","fs":16}""")
        }
        assertEquals(1, count("The rocket did not power off. It is still on. Wait a few seconds and try again."))
        compose.onNodeWithText("Power off").performScrollTo().assertIsEnabled()
    }

    /** A rocket that flies without charges is ready like any other (user, 2026-12-28). */
    @Test
    fun noPyroChannelEnabled_isAGreyDot_andNoWarning() {
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        board.saysNow("""{"st":"PRELAUNCH","fs":16,"vol":8.1,"nsat":12,"h":${0x100555}}""")
        row("Ready to fly").assertIsDisplayed()
        assertEquals(1, count("Pyro") - 1)   // the dot, beside the name of the row's slot
    }

    /** What is said of one rocket never stands beside the other's cards. */
    @Test
    fun aLineAboutABoardConnectedDirectly_opensThatBoardsSettings() {
        val board = Board("BOARD1").also { it.reports(); it.isNotReady() }
        showDashboard(board, station)
        for (line in listOf("LoRa Telemetry is switched off", "Not calibrated: gyro")) {
            compose.onNodeWithText(line, substring = true).performScrollTo().performClick()
            assertEquals(line, listOf("BOARD1"), boardSettingsOpened)
            boardSettingsOpened.clear()
        }
    }

    /** A 3S pack fits the plug: said once, at the bar on the pad and as a note with the flight computer off. */
    @Test
    fun aPackOfTooManyCells_isSaidWhereverItIsSeen() {
        rocket("Atlas", board = "BOARD1")
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        for (railOn in listOf(true, false)) {
            board.says("""{"st":"READY","fs":${if (railOn) 16 else 0},"h":${3 shl 10},"vol":12.3}""")
            if (railOn) tap("battery too high")
            assertEquals("on: $railOn", 1, count("Battery voltage too high. Use a 2S pack."))
            board.says("""{"st":"READY","fs":${if (railOn) 16 else 0},"h":${3 shl 10},"vol":6.4}""")
            assertEquals("flat, on: $railOn", 0, count("Use a 2S pack", substring = true))
        }
    }

    /** The banner over the cards says why there is no GNSS where the rocket does, in the air as well. */
    @Test
    fun theNoGnssBanner_saysWhy() {
        rocket("Atlas", board = "BOARD1")
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        for ((why, text) in listOf(null to "No position, landing prediction") +
            TelemetryData.NoGnssReason.entries.map { it to "${it.text}. No position, landing prediction" }) {
            for ((state, fs) in listOf("PRELAUNCH" to 16, "INFLIGHT" to 17)) {
                board.says("""{"st":"$state","fs":${fs or ((why?.raw ?: 0) shl 11)},"nsat":0,"h":${(3 shl 8) or (3 shl 22)}}""")
                assertEquals("$state $why", 1, count("NO GNSS — DEGRADED FLIGHT"))
                assertEquals("$state $why", 1, count(text, substring = true))
            }
        }
    }

    /** What the battery's color does not say of a pack by its type (BatteryText.advisory): once, wherever it is seen. */
    @Test
    fun aPackOfTheWrongType_isSaidWhereverItIsSeen() {
        rocket("Atlas", board = "BOARD1")
        val board = Board("BOARD1").also { it.reports(); it.saysItIs("Beetle 1", fcBoard = "M3") }
        showDashboard(board)
        val unfit = "This Beetle needs about 7.0 V to start"
        board.says("""{"st":"READY","fs":0,"h":0,"vol":6.6,"btp":2}""")
        assertEquals(1, count(unfit, substring = true))
        board.says("""{"st":"READY","fs":16,"h":${3 shl 10},"vol":6.6,"btp":2}""")
        assertEquals("closed", 0, count(unfit, substring = true))
        tap("wrong battery type")
        assertEquals("at the bar", 1, count(unfit, substring = true))

        // With the flight computer off nothing judges the pack: the app does.
        board.says("""{"st":"READY","fs":0,"h":0,"vol":6.97,"soc":10}""")
        assertEquals(1, count("Battery 6.9 V is low. Charge it or unplug it."))
        // Why the board was gone, also once it is on with a full pack.
        for (fs in listOf(0, 16)) {
            board.says("""{"st":"READY","fs":$fs,"h":${1 shl 10},"vol":8.3,"soc":98,"slp":1}""")
            assertEquals("fs $fs", 1, count(BatteryText.SLEPT))
        }
    }

    /**
     * After landing the radio is the only link: the card says what to do with
     * the charges and sends nobody back to Bluetooth for a trigger.  What the
     * radio does not carry is said once, as a fact with nothing to tap (#2157).
     */
    @Test
    fun aLandedRocketOverTheRadio_asksForNoBluetooth() {
        val twoCharges = 5 shl 12   // the health word: channels 1 and 2 enabled
        val noCharge = 1
        data class Want(val frame: String, val title: String, val said: Int, val notReported: Int, val footer: String)
        for (want in listOf(
            Want(""""st":"PRELAUNCH","h":$twoCharges""", "Pyro ARMED", 0, 0, PyroLadder.RADIO_NO_POWER_OFF),
            // In the air the rocket's row says it too; on the ground the row says "Treat as Live".
            Want(""""st":"INFLIGHT","fs":1601,"h":$twoCharges""", "Pyro ARMED", 0, 3, PyroLadder.RADIO_NO_POWER_OFF_FLOWN),
            Want(""""st":"LANDED","fs":1601,"h":$twoCharges""", "Pyro LOCKED", 1, 2, PyroLadder.RADIO_NO_POWER_OFF_FLOWN),
            Want(""""st":"LANDED","fs":1601,"h":$noCharge""", "Pyro LOCKED", 0, 0, PyroLadder.RADIO_NO_POWER_OFF_FLOWN),
        )) {
            val frame = want.frame
            station.says("""{"rid":1,"run":"Bench 1",$frame}""")
            showDashboard(station)
            assertEquals(frame, 1, count(want.title))
            assertEquals(frame, want.said, count(PyroLadder.FIRED_UNKNOWN))
            assertEquals(frame, want.notReported, count("Not Reported"))
            assertEquals(frame, 1, count(want.footer))
            // The triggers of a board this phone never had on Bluetooth: asked for on the pad only.
            assertEquals(frame, if ("PRELAUNCH" in frame) 1 else 0, count(PyroRocket.UNKNOWN_NOTE))
            assertEquals(frame, listOf(0, 0, 0), listOf("FIRED", "Not Fired", "Pyro SAFE").map(::count))
        }
    }

    /**
     * The rocket's own word on its charges, passed on by the base station
     * (#2157): the same tiles and lines as on its own link.
     */
    @Test
    fun aRelayedRocket_saysWhichChargesFired() {
        val health = 0x100000 or (5 shl 12)   // channels 1 and 2 enabled
        for ((state, report, marks, line) in listOf(
            Told("INFLIGHT", 0x011, listOf(1, 0, 0), null),
            Told("LANDED", 0x111, listOf(1, 1, 0), "CH2 was not fired. Treat its charge as live."),
            Told("LANDED", 0x011, listOf(1, 0, 1), "Cannot tell whether CH2 fired. Treat its charge as live."),
            Told("LANDED", 0x113, listOf(2, 0, 0), "CH1 and CH2 FIRED."),
        )) {
            station.says("""{"rid":1,"run":"Bench 1","st":"$state","fs":1601,"h":$health,"pr":$report}""")
            showDashboard(station)
            val what = "$state $report"
            assertEquals(what, marks, listOf("FIRED", "Not Fired", "Not Reported").map(::count))
            line?.let { assertEquals(what, 1, count(it)) }
        }
    }

    private data class Told(val state: String, val report: Int, val marks: List<Int>, val line: String?)

    /**
     * On its own link the card's title is one of the five state words of
     * docs/glossary.md, from the Power On tap to the landing (#2157).
     */
    @Test
    fun thePyroCard_saysOneStateAtATime() {
        val board = Board("BOARD1").also { it.reports() }
        showDashboard(board)
        val twoCharges = 5 shl 12
        val states = listOf("Pyro SAFE", "Pyro ARMED", "Pyro FIRING", "Pyro LOCKED", "Pyro NOT KNOWN")
        fun shows(title: String, vararg lines: String) {
            assertEquals(title, states.map { if (it == title) 1 else 0 }, states.map(::count))
            assertEquals(title, lines.map { 1 }, lines.map(::count))
        }
        board.saysNow("""{"st":"READY","fs":0}""")
        shows("Pyro SAFE", LinkLoss.SAFE, PowerOnText.CAPTION)

        // Armed from the tap, before the board has answered.
        compose.onNodeWithText("Power on").performScrollTo().performClick()
        compose.waitForIdle()
        shows("Pyro ARMED", PyroLadder.ARMED_STARTING, PowerOnText.BUSY_CAPTION)
        assertEquals(0, count(PowerOnText.CAPTION))

        board.saysNow("""{"st":"PRELAUNCH","fs":16,"h":$twoCharges}""")
        shows("Pyro ARMED", PyroLadder.ARMED_ON)
        assertEquals(0, count(PowerOnText.BUSY_CAPTION))
        board.saysNow("""{"st":"PRELAUNCH","fs":16,"ps":1,"h":$twoCharges}""")
        shows("Pyro FIRING", PyroLadder.FIRING)
        board.saysNow("""{"st":"INFLIGHT","fs":1617,"ps":4,"h":$twoCharges}""")
        shows("Pyro ARMED", PyroLadder.ARMED_IN_FLIGHT)
        assertEquals(listOf(1, 0), listOf("FIRED", "Not Fired").map(::count))

        // A charge that got no pulse is said first, and on its tile.
        board.saysNow("""{"st":"LANDED","fs":1617,"ps":4,"h":$twoCharges}""")
        shows(
            "Pyro LOCKED", "CH2 was not fired. Treat its charge as live.", PyroLadder.LOCKED, "CH1 FIRED.",
            PyroLadder.FIRED_MEANS,
        )
        assertEquals(listOf(1, 1), listOf("FIRED", "Not Fired").map(::count))

        // A simulation's pulses are dry: no tile says FIRED of them. Its row says "Sim" as well.
        board.saysNow("""{"st":"LANDED","fs":1873,"ps":20,"h":$twoCharges}""")
        shows("Pyro LOCKED", PyroLadder.LOCKED_SIM, PyroLadder.SIM_FIRES_NOTHING)
        assertEquals(listOf(0, 0, 3), listOf("FIRED", "Not Fired", "Sim").map(::count))
    }

    /** The base station hears nothing while it scans. */
    @Test
    fun theFrequencyScan_isNotOfferedWhileTheRocketIsInTheAir() {
        for ((state, enabled) in listOf("PRELAUNCH" to true, "INFLIGHT" to false, "LANDED" to true)) {
            station.hears(boardId = 1, name = "Bench 1", state = state)
            showDashboard(station)
            compose.onNodeWithText("Freq scan").apply { if (enabled) assertIsEnabled() else assertIsNotEnabled() }
        }
    }

    // ── What fits ────────────────────────────────────────────────────────

    /**
     * On a small phone with two rockets, the whole Signal card is on the first
     * screen (owner, 2026-12-27).  Not after the landing, where Recovery and
     * Flight stand over it (owner, 2026-12-30).  Of its height the phone's bars and the
     * app's take 72 dp at the top, and the phone's buttons 48 at the bottom.
     */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w360dp-h740dp")
    fun theSignalCard_isOnTheFirstScreen() {
        // Every dot, two of them red, and four reasons not to fly.
        val health = 1 or (2 shl 2) or (2 shl 4) or (1 shl 6) or (2 shl 8) or (1 shl 10) or (3 shl 12) or (3 shl 14) or (1 shl 20)
        station.hears(boardId = 2, name = "Backup Beetle")
        for (state in listOf("PRELAUNCH", "INFLIGHT")) {
            station.says("""{"rid":1,"run":"Main Mantis","st":"$state","fs":16,"nsat":3,"palt":420,"arate":120,"h":$health}""")
            showDashboard(station)
            tap("Main Mantis")
            val bottom = compose.onNodeWithText("Bluetooth").getUnclippedBoundsInRoot().bottom + 12.dp   // the card's edge
            val room = compose.onRoot().getUnclippedBoundsInRoot().bottom - (72 + 48).dp
            assertTrue("$state: the card ends at $bottom of $room", bottom <= room)
        }
    }

    /**
     * The pyro card on the narrowest phone, in each state (#2157): the longest
     * trigger has to fit half its width, beside nothing.
     */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)
    @Config(qualifiers = "w320dp-h2400dp")
    fun thePyroCard_fitsTheNarrowestPhone() {
        val board = Board("BOARD1").also { it.reports() }
        board.says(
            """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.25,"p2e":true,"p2m":1,"p2v":213.36,""" +
                """"p3e":false,"p3m":0,"p3v":0,"p4e":false,"p4m":0,"p4v":0,"src":"fc","fnv":true}""",
        )
        showDashboard(board)
        val twoCharges = 5 shl 12
        for (frame in listOf(
            """{"st":"READY","fs":0}""",
            """{"st":"PRELAUNCH","fs":16,"h":$twoCharges}""",
            """{"st":"LANDED","fs":1617,"ps":4,"h":$twoCharges}""",
            """{"st":"LANDED","fs":1873,"ps":20,"h":$twoCharges}""",
        )) {
            board.saysNow(frame)
            assertEquals(frame, 1, count("700ft AGL on descent"))
            val card = listOf("Pyro ", "CH", "AGL", "Fired", "FIRED", "Sim", "charge", "flight computer")
            assertEquals(frame, emptyList<String>(), (compose.cut() + compose.broken()).filter { text -> card.any { it in text } })
        }
    }

    /**
     * The same with the way to the rocket, all it can say: from high above, and
     * heard long ago.  Not on the ground: Recovery and Flight stand over it
     * there (owner, 2026-12-30).
     */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)
    @Config(qualifiers = "w360dp-h740dp")
    fun theSignalCard_isOnTheFirstScreen_withTheArrow() {
        val phone = phoneAt(39.0, -76.1, height = 100.0)
        station.hears(boardId = 2, name = "Backup Beetle")
        for ((state, fs) in listOf("PRELAUNCH" to 16, "INFLIGHT" to 17, "INFLIGHT" to 0x411)) {
            station.says("""{"rid":1,"run":"Main Mantis","st":"$state","fs":$fs,"nsat":3,"palt":420,"arate":-20,"h":${0x100555}}""")
            showDashboard(station, phone = phone) { it.heard(state, fs, agoMs = 42_000, altM = 1732f) }
            tap("Main Mantis")
            // The Position and Battery cards, further down, have the last line too.
            val last = compose.onAllNodes(hasText("Last Fix 4", substring = true))[0]
            val bottom = maxOf(
                compose.onNodeWithText("Bluetooth").getUnclippedBoundsInRoot().bottom, last.getUnclippedBoundsInRoot().bottom,
            ) + 12.dp
            val room = compose.onRoot().getUnclippedBoundsInRoot().bottom - (72 + 48).dp
            assertTrue("$state $fs: the card ends at $bottom of $room", bottom <= room)
        }
    }

    // ── The way to it, and its flight ────────────────────────────────────

    private fun phoneAt(lat: Double, lon: Double, height: Double): PhoneLocationManager {
        val app = ApplicationProvider.getApplicationContext<Application>()
        shadowOf(app).grantPermissions(*PhoneLocationManager.PERMISSIONS)
        return PhoneLocationManager(app).also {
            it.onFix(PhoneLocationManager.PhoneFix(lat, lon, 130.0, height = PhoneHeight(height, 5.0)))
        }
    }

    /** A packet of the rocket on board ID 1, through the base station, from 1 km to the north-east. */
    private fun FleetManager<DeviceSession>.heard(state: String, fs: Int, agoMs: Long = 0, altM: Float? = null) =
        noteRocketFrame(
            TelemetryData(
                state = state, flightStatusBits = fs, latitude = 39.00636, longitude = -76.09182, numSats = 9,
                gnssAlt = altM, dataAgeMs = agoMs, sourceRocketId = 1,
                dataStatus = if (agoMs > 0) TelemetryData.DataStatus.STALE else TelemetryData.DataStatus.LIVE,
            ),
            RocketKey(NETWORK, 1),
        )

    /** Nothing is said twice: right under the Recovery card the arrow has the height alone. */
    @Test
    fun theArrow_saysTheWayAndHowOldItIs() {
        val phone = phoneAt(39.0, -76.1, height = 100.0)
        val way = listOf("ft Away", "NE, 45°", "330 ft Above\u00a0You")
        station.hears(boardId = 1, name = "Bench 1", state = "INFLIGHT")
        showDashboard(station, phone = phone) { it.heard("INFLIGHT", 17, agoMs = 42_000, altM = 200f) }
        assertEquals(0, count("Recovery"))
        assertEquals(listOf(1, 1, 1), way.map { count(it, substring = true) })
        assertEquals("under the arrow, and on Position", 2, count("Last Fix 4", substring = true))

        // Down, or not heard any more in the air: someone will walk to it.
        for ((state, fs) in listOf("INFLIGHT" to 17, "LANDED" to 25)) {
            nowMs = System.currentTimeMillis() - 250_000
            station.hears(boardId = 1, name = "Bench 1", state = state)
            nowMs = System.currentTimeMillis()
            showDashboard(station, phone = phone) { it.heard(state, fs, agoMs = 250_000, altM = 200f) }
            assertEquals(
                "$state: the bearing on Recovery alone", listOf(1, 0, 1, 1),
                (listOf("Recovery") + way).map { count(it, substring = true) },
            )
            assertEquals("$state: on Recovery and on Position", 2, count("Last Fix 4 min Ago"))
        }

        // As high as the phone, as near as the two can tell.
        showDashboard(station, phone = phone) { it.heard("LANDED", 25, altM = 110f) }
        assertEquals(0, count("You", substring = true))
    }

    @Test
    fun aRocketWithNoFixYet_saysSo() {
        station.says("""{"rid":1,"run":"Bench 1","st":"PRELAUNCH","fs":16,"nsat":0}""")
        showDashboard(station)
        assertEquals(1, count("No Fix Yet", substring = true))
        assertEquals(0, count("Last Fix", substring = true))
    }

    /** `T07-S8`: on the Flight card, also once it is down. */
    @Test
    fun theFlightCard_hasTheClockAndWhatWasSeen() {
        fun flown(fleet: FleetManager<DeviceSession>, landed: Boolean = false) {
            fleet.heard("PRELAUNCH", 16)
            fleet.heard("INFLIGHT", 17)
            if (landed) fleet.heard("LANDED", 25)
        }
        station.hears(boardId = 1, name = "Bench 1", state = "PRELAUNCH")
        showDashboard(station) { it.heard("PRELAUNCH", 16) }
        assertEquals(0, count("T+", substring = true))
        for (state in listOf("INFLIGHT", "LANDED")) {
            station.hears(boardId = 1, name = "Bench 1", state = state)
            showDashboard(station) { flown(it, landed = state == "LANDED") }
            assertEquals(state, 1, count("T+", substring = true))
        }
        val seen = FlightSeen(
            launchedAtMs = 0, canopies = listOf(FlightSeen.Canopy(DeploymentKind.DROGUE, 476.0, 23_000)),
            touchdownAtMs = 70_000, overdueAtMs = 70_000,
        )
        for (phase in listOf(DisplayPhase.DESCENT, DisplayPhase.LANDED)) {
            show { FlightCard(TelemetryData(), phase, seen = seen, nowMs = 26_000) }
            assertEquals(
                "$phase", listOf(1, 1, if (phase.inFlight) 1 else 0),
                listOf("T+26 s", "Drogue Seen T+23 s at 1562 ft", "Touchdown in About 45 s").map(::count),
            )
        }
    }

    /** What the card says in flight has its place before it is there (owner, 2026-12-30): nothing under it moves. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)
    fun theFlightCard_isAsHighFromTheLaunchToTheLanding() {
        val drogue = FlightSeen.Canopy(DeploymentKind.DROGUE, 476.0, 23_000)
        val climbing = TelemetryData(pressureAlt = 120f, altitudeRate = 90f)
        val falling = TelemetryData(pressureAlt = 400f, altitudeRate = -20f, maxAltM = 866f, maxSpeedMps = 167f)
        val heights = listOf(
            Triple(DisplayPhase.BOOST, climbing, null),
            Triple(DisplayPhase.COAST, climbing, FlightSeen(launchedAtMs = 0)),
            Triple(DisplayPhase.DESCENT, falling, FlightSeen(launchedAtMs = 0, touchdownAtMs = 70_000, overdueAtMs = 70_000)),
            Triple(
                DisplayPhase.DESCENT, falling,
                FlightSeen(
                    launchedAtMs = 0, touchdownAtMs = 70_000, overdueAtMs = 70_000,
                    canopies = listOf(drogue, drogue.copy(kind = DeploymentKind.MAIN, atMs = 25_000)),
                ),
            ),
        ).map { (phase, frame, seen) ->
            show { FlightCard(frame, phase, seen = seen, nowMs = 26_000) }
            compose.onNodeWithText("LANDED").getUnclippedBoundsInRoot().bottom
        }
        assertEquals("$heights", 1, heights.toSet().size)
    }

    /** What the parachutes are named by: never by another rocket's settings. */
    @Test
    fun aFlight_isWatchedByItsOwnRocketsRecoverySettings() {
        val atlas = rocket("Atlas", board = "BOARD1")
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        store.setActive(atlas)
        station.hears(boardId = 1, name = "Bench 1")
        station.hears(boardId = 2, name = "Bench 2")
        val board = Board("BOARD1").also { it.reports() }
        val own = RecoveryProfile.from(store.settingsOf(atlas)!!)
        fun of(link: Board, id: Int) = store.recoveryOf(link.session, id, known, nowMs)
        assertEquals("over the radio, and on its own link", listOf(own, own), listOf(of(station, 1), of(board, 1)))
        assertEquals("the active rocket is not this one", null, of(station, 2))
        station.hears(boardId = 1, name = "Bench 1", shared = true)
        assertEquals("two boards on the ID, one of them known", own, of(station, 1))
        knows("BOARD3", "Bench 3", fcBoard = "V10")
        assertEquals("either of them", null, of(station, 1))
    }

    /** `T06-S6`: a landing's place can be passed on, first the one to walk to. */
    @Test
    fun aSavedLanding_hasItsPositionToPassOn() {
        val landing = SavedLanding(
            id = "1", rocketName = "Atlas", networkId = NETWORK, rocketId = 1, launchedAtMs = 0, lastHeardAtMs = 0,
            lastPosition = SavedLanding.Position(34.49612, -116.95904, null, 8, 0),
            prediction = SavedLanding.Prediction(34.4971, -116.9581, 40.0, 100.0, 0), landedAtMs = 0,
        )
        var opened = 0
        show {
            SavedLandingsPanel(listOf(landing), true, {}, phone = null, UnitSystem.IMPERIAL, onSelect = { opened++ })
        }
        assertEquals(listOf(1, 0), listOf("34.496120, -116.959040", "34.497100, -116.958100").map(::count))
        fun menu() {
            compose.onNodeWithContentDescription("Position of Atlas").performClick()
            compose.waitForIdle()
        }
        menu()
        assertEquals(listOf(1, 1, 2), listOf("Last Heard", "Predicted Landing", "Share Position").map(::count))
        compose.onAllNodesWithText("Share Position")[0].performClick()
        compose.waitForIdle()
        val app = ApplicationProvider.getApplicationContext<Application>()
        val sent = shadowOf(app).nextStartedActivity.getParcelableExtra(Intent.EXTRA_INTENT, Intent::class.java)!!
        assertEquals(SavedLandingText.places(landing).first().shared, sent.getStringExtra(Intent.EXTRA_TEXT))
        menu()
        compose.onAllNodesWithText("Open in Maps")[1].performClick()
        compose.waitForIdle()
        assertEquals(
            "geo:34.497100,-116.958100?q=34.497100,-116.958100(Atlas%2C%20Predicted%20Landing)",
            shadowOf(app).nextStartedActivity.dataString,
        )
        assertEquals("the map stayed where it was", 0, opened)
    }

    /** On a narrow phone, over the radio and beside it, in each part of a flight. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    @Config(qualifiers = "w320dp-h640dp", fontScale = 2f)
    fun theLargestText_cutsNothingOffTheDashboard() {
        val board = Board("BOARD2").also { it.reports(); it.saysItIs("Backup Beetle 2", fcBoard = "V10") }
        for (state in listOf("PRELAUNCH", "INFLIGHT", "LANDED")) {
            station.hears(boardId = 1, name = "Main Mantis", state = state)
            for (active in listOf(station to board, board to station)) {
                showDashboard(active.first, active.second)
                assertEquals("$state, ${active.first.unitId}", emptyList<String>(), compose.cut())
            }
        }
    }

    /** The most dots there can be, on the narrowest phone, at any text size. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)
    @Config(qualifiers = "w320dp-h640dp")
    fun fourteenDots_fitTheNarrowestPhone() = fourteenDotsFit()

    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)
    @Config(qualifiers = "w320dp-h640dp", fontScale = 2f)
    fun fourteenDots_fitTheNarrowestPhone_inTheLargestText() = fourteenDotsFit()

    private fun fourteenDotsFit() {
        val health = 0x100555 or (0xAA shl 12)   // four channels, none measured
        val t = requireNotNull(TelemetryData.decode("""{"st":"PRELAUNCH","fs":16,"h":$health,"gi":2,"mo":2}"""))
        show {
            Column(Modifier.verticalScroll(rememberScrollState()).padding(16.dp)) {
                ReadinessCard(t, PadVerdict.of(t, relayed = false), lora = LoraDot.NeverHeard)
            }
        }
        val names = LoraDot.NeverHeard.among(t.sensorHealthRows).map { it.name }
        assertEquals(14, names.size)
        assertEquals(names.map { 1 }, names.map(::count))
        assertEquals(emptyList<String>(), compose.cut())
        assertEquals(emptyList<String>(), compose.broken())
        val card = compose.onRoot().getUnclippedBoundsInRoot().right - 16.dp
        for (name in names) assertTrue(name, compose.onNodeWithText(name).getUnclippedBoundsInRoot().right <= card)
    }

    /** And the Details page, of a rocket that has landed with all that a board can say. */
    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)
    @Config(qualifiers = "w320dp-h640dp", fontScale = 2f)
    fun theLargestText_cutsNothingOffTheDetails() {
        val board = Board("BOARD2").also { it.reports() }
        board.says("""{"st":"LANDED","fs":255,"nsat":18,"lat":33.712345,"lon":-118.412345,"h":89478485,"gi":2,"mo":2,"slrm":95}""")
        station.hears(boardId = 1, name = "Main Mantis", state = "LANDED")
        val fleet = fleetOf(station, board)
        for (on in listOf(station, board)) {
            show { RocketDetailsScreen(fleet, on.device, onBack = {}) {} }
            assertEquals(on.unitId, emptyList<String>(), compose.cut())
        }
    }

    // ── What the boards are called ───────────────────────────────────────

    /** This phone has never had the second one. */
    @Test
    fun aBoardHeardOverTheRadio_isCalledByItsRocket() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        station.hears(boardId = 1, name = "Bench 1")
        showRows()
        assertEquals(listOf("Bench 1*"), rows())
        rocket("Atlas", board = "BOARD1")
        assertEquals(listOf("Atlas, Bench 1*"), rows())

        station.hears(boardId = 2, name = "Bench 2")
        assertEquals(listOf("Atlas, Bench 1*", "Bench 2"), rows())
        knows("BOARD2", "Bench 2", fcBoard = "M2", boardId = 2)
        rocket("Borealis", board = "BOARD2")
        assertEquals(listOf("Atlas, Bench 1*", "Borealis, Bench 2"), rows())
    }

    @Test
    fun aBoardThatHasSentNoName_isCalledAsInMyDevices() {
        station.hears(boardId = 1, name = "")
        showRows()
        assertEquals(listOf("Board ID 1*"), rows())
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        assertEquals(listOf("Bench 1*"), rows())

        station.hears(boardId = 2, name = "")
        assertEquals(listOf("Bench 1*", "Board ID 2"), rows())
        station.hears(boardId = 1, name = "Booster")
        station.hears(boardId = 2, name = "Sustainer")
        assertEquals(listOf("Booster*", "Sustainer"), rows())
    }

    /** With the clock held still there is only that frame: no other name stands there first. */
    @Test
    fun aBoardThatHasSentNoName_isCalledSoInTheFirstFrame() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        for (boardId in listOf(1, 2)) station.hears(boardId, name = "")
        compose.mainClock.autoAdvance = false
        showRows()
        assertEquals(listOf("Bench 1*", "Board ID 2"), rows())
    }

    /** As the dashboard names it, from the first frame on. */
    @Test
    fun onTheMap_aBoardThatHasSentNoName_isCalledAsInMyDevices() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        val fleet = fleetOf(station)
        for (boardId in listOf(1, 2)) {
            station.hears(boardId, name = "")
            fleet.recordRocketFix(
                TelemetryData(latitude = 19.1, longitude = -155.0, numSats = 9), RocketKey(NETWORK, boardId),
            )
        }
        val shown = mutableListOf<List<String>>()
        show { shown += rememberRocketMapPins(fleet, station.session).map { it.title } }
        assertEquals(setOf(listOf("Bench 1", "Board ID 2")), shown.toSet())
        known.setName("Bench 9", "BOARD1", pusher = null)
        compose.waitForIdle()
        assertEquals(listOf("Bench 9", "Board ID 2"), shown.last())
    }

    /** Of two boards with one board ID it is the one with the name; with neither's, nobody knows which. */
    @Test
    fun ofTwoBoardsWithOneId_itIsTheOneWithTheName() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        knows("BOARD2", "Bench 2", fcBoard = "V10")
        rocket("Atlas", board = "BOARD1")
        rocket("Borealis", board = "BOARD2")
        station.hears(boardId = 1, name = "Bench 2")
        showRows()
        assertEquals(listOf("Borealis, Bench 2*"), rows())
        station.hears(boardId = 1, name = "Bench 3")
        assertEquals(listOf("Bench 3*"), rows())
    }

    /**
     * Two of the user's boards on one ID, both switched on, take turns naming
     * it: neither's rocket is said, and the warning stands over the cards.
     * With one of them on it the other board is somebody else's, and the name
     * stays.
     */
    @Test
    fun whileTwoOfTheUsersBoardsShareAnId_noRocketIsSaid() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        rocket("Atlas", board = "BOARD1")
        station.hears(boardId = 1, name = "Bench 1", shared = true)
        showRows()
        assertEquals(listOf("Atlas, Bench 1*"), rows())

        knows("BOARD2", "Bench 2", fcBoard = "V10")
        rocket("Borealis", board = "BOARD2")
        for (name in listOf("Bench 1", "Bench 2")) {
            station.hears(boardId = 1, name = name, shared = true)
            assertEquals(listOf("$name*"), rows())
            assertEquals(1, count("Two boards may be using board ID 1", substring = true))
        }
        station.hears(boardId = 1, name = "Bench 2")
        assertEquals("it is one board again", listOf("Borealis, Bench 2*"), rows())
        assertEquals(0, count("Two boards may be using board ID 1", substring = true))
    }

    /** A row goes by its own board's flag, not by that of the board the base station follows. */
    @Test
    fun aRow_goesByItsOwnBoardId() {
        // Two of the user's boards are on either ID.
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        knows("BOARD2", "Bench 2", fcBoard = "V10")
        knows("BOARD3", "Bench 3", fcBoard = "V10", boardId = 3)
        knows("BOARD4", "Bench 4", fcBoard = "V10", boardId = 3)
        rocket("Atlas", board = "BOARD1")
        rocket("Comet", board = "BOARD3")
        station.hears(boardId = 1, name = "Bench 1", shared = true)
        station.hears(boardId = 3, name = "Bench 3")
        showRows()
        assertEquals("the followed ID is shared", listOf("Bench 1*", "Comet, Bench 3"), rows())

        station.hears(boardId = 1, name = "Bench 1")
        station.hears(boardId = 3, name = "Bench 3", shared = true)
        assertEquals("the other one is", listOf("Atlas, Bench 1*", "Bench 3"), rows())
    }

    /** An older base station does not say that an ID is shared: the names it relays do. */
    @Test
    fun whileTheNameAlternates_noRocketIsSaid() {
        knows("BOARD1", "Bench 1", fcBoard = "V10")
        knows("BOARD2", "Bench 2", fcBoard = "V10")
        rocket("Atlas", board = "BOARD1")
        rocket("Borealis", board = "BOARD2")
        showRows()
        // The dashboard asks by the phone's clock how long ago that was.
        nowMs = System.currentTimeMillis()
        station.hears(boardId = 1, name = "Bench 1")
        assertEquals(listOf("Atlas, Bench 1*"), rows())
        station.hears(boardId = 1, name = "Bench 2")
        station.hears(boardId = 1, name = "Bench 1")
        assertEquals(listOf("Bench 1*"), rows())
    }
}
