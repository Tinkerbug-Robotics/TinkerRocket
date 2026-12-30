package com.tinkerbug.tinkerrocket.app

import android.Manifest
import android.app.Application
import android.bluetooth.BluetoothManager
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.semantics.getOrNull
import androidx.compose.ui.test.assertIsDisplayed
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.test.hasAnyAncestor
import androidx.compose.ui.test.hasClickAction
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.isDialog
import androidx.compose.ui.test.isSelectable
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onLast
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTextReplacement
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.app.theme.TrColorsLight
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.BleAdvertisement
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleScanner
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.BoardIdText
import com.tinkerbug.tinkerrocket.session.BoardQuestion
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FleetSessionFactory
import com.tinkerbug.tinkerrocket.session.KnownDeviceStorage
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.MagCalData
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.TransportEvent
import com.tinkerbug.tinkerrocket.session.TransportFactory
import com.tinkerbug.tinkerrocket.session.TrCharacteristic
import com.tinkerbug.tinkerrocket.session.UnassignReason
import com.tinkerbug.tinkerrocket.session.UnitSystem
import java.io.File
import java.util.UUID
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.awaitCancellation
import kotlinx.coroutines.cancel
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.flow
import org.json.JSONArray
import org.json.JSONObject
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Shadows.shadowOf
import org.robolectric.annotation.Config

/**
 * My Devices: what a row says of a board and the rocket it flies in; Add
 * device, where a pick goes back to the front page; and a flight computer's
 * page, on which its rocket changes only after what that does was said.
 *
 * The screen is tall enough that nothing has to be scrolled to.
 */
@RunWith(AndroidJUnit4::class)
@Config(qualifiers = "w320dp-h1600dp")
class DeviceManagerScreenTest {

    @get:Rule val compose = createComposeRule()

    /** How connecting to a board goes: at once, unless a test takes its time or has it fail. */
    private var connecting = CompletableDeferred(Unit)

    /** A board's link: it says what the test has it report. */
    private inner class Link : BleTransport {
        private val fromBoard = MutableSharedFlow<TransportEvent>(extraBufferCapacity = 8)
        override val events: Flow<TransportEvent> = fromBoard
        override suspend fun connect() = connecting.await()
        override suspend fun requestMtu(target: Int): Int = target
        override suspend fun enableNotifications(char: TrCharacteristic) = Unit
        override suspend fun write(char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean) = Unit
        override suspend fun read(char: TrCharacteristic): ByteArray = ByteArray(0)
        override suspend fun readRssi(): Int = -60
        override fun disconnect() = Unit

        fun report(json: String) {
            fromBoard.tryEmit(TransportEvent.Notification(TrCharacteristic.TELEMETRY, json.encodeToByteArray()))
        }
    }

    private class Registry(private val devices: JSONArray?) : KnownDeviceStorage {
        override fun loadDevicesJson(): String? = devices?.toString()
        override fun saveDevicesJson(json: String) = Unit
        override fun loadLegacyKnownIds(): List<String>? = null
        override fun removeLegacyKnownIds() = Unit
    }

    /** A device that was set up here.  [boardId] 0: none was given. */
    private fun device(
        unitId: String, name: String, type: String, boardId: Int = 0, network: Int = BACKYARD, fcBoard: String? = null,
    ) = JSONObject().put("unitID", unitId).put("name", name).put("deviceType", type).put("rocketID", boardId)
        .put("networkID", network).put("provisioned", true).putOpt("fcBoard", fcBoard)

    private val known = KnownDeviceStore(
        Registry(
            JSONArray()
                .put(device(BEETLE, "Bench 2", "R", boardId = 3, fcBoard = "M2"))
                .put(device(MANTIS, "Main", "R", fcBoard = "V10"))
                // Not read since boards say what they are, and never given a name.
                .put(device(NAMELESS, "", "R", boardId = 5))
                .put(device(STATION, "Field Base", "B", network = 7))
                .put(device(UNKNOWN, "", "?"))
                // Connected once, and never set up: not in My Devices.
                .put(device(NOT_SET_UP, "Drawer", "R").put("provisioned", false)),
        ),
    )
    private val scope = CoroutineScope(Dispatchers.Unconfined)
    private val folder = java.nio.file.Files.createTempDirectory("mydevices").toFile()
    private val rockets = RocketProfileStore(
        File(folder, "rockets"),
        object : ActiveProfileStorage {
            override fun loadActiveId(): String? = null
            override fun saveActiveId(id: String?) = Unit
        },
    )
    private val atlas = rockets.addRocket("Atlas").id
    private val borealis = rockets.addRocket("Borealis").id
    private val syncer = ActiveRocketSyncer(scope)
    private val app = ApplicationProvider.getApplicationContext<Application>()
    private val network = AppNetworkStore(app).also { it.setNetwork("Backyard") }

    private val links = mutableMapOf<String, Link>()

    /** What a scan finds. */
    private var inRange = listOf(BleAdvertisement("aa:02", "Bench 2", -52), BleAdvertisement("bs:01", "TR-B-77aa", -60))
    private val fleet = FleetManager(
        scope = scope,
        scanner = object : BleScanner {
            override fun advertisements() = flow {
                inRange.forEach { emit(it) }
                awaitCancellation()
            }
        },
        transportFactory = object : TransportFactory {
            override fun create(deviceId: String, autoConnect: Boolean) = Link().also { links[deviceId] = it }
        },
        sessionFactory = object : FleetSessionFactory<DeviceSession> {
            override fun create(
                deviceId: String, advertisedName: String, generation: Int, transport: BleTransport,
                initialDeviceType: BleDeviceType, seedFocusRocket: Int?,
            ) = DeviceSession(scope, transport, advertisedName, initialDeviceType).also { it.start() }

            override fun close(session: DeviceSession) = session.close()
        },
        knownDevices = known,
    )

    @After fun close() {
        syncer.detach()
        fleet.devices.value.values.forEach { it.session.close() }
        scope.cancel()
        folder.deleteRecursively()
    }

    private var page by mutableStateOf<String?>(null)
    private var backs = 0
    private val opened = mutableListOf<UUID>()

    /** The list, or the page of [unitId]. */
    private fun show(unitId: String? = null, store: KnownDeviceStore = known, units: UnitSystem = UnitSystem.IMPERIAL) {
        page = unitId
        compose.setContent {
            CompositionLocalProvider(LocalUnitSystem provides units) {
                DeviceManagerScreen(
                    store = store, rockets = rockets, syncer = syncer, fleet = fleet, network = network, fleetScope = scope,
                    onBack = { backs++ }, detailUnit = page, onDetail = { page = it }, onOpenRocket = { opened += it },
                )
            }
        }
    }

    /** Everything a row says, as it is read out. */
    private fun row(name: String, inDialog: Boolean = false): List<String> {
        compose.waitForIdle()
        val rows = hasText(name) and hasClickAction()
        val config = compose.onNode(if (inDialog) rows and hasAnyAncestor(isDialog()) else rows).fetchSemanticsNode().config
        return config[SemanticsProperties.Text].map { it.text } +
            config.getOrNull(SemanticsProperties.ContentDescription).orEmpty()
    }

    private fun count(text: String): Int {
        compose.waitForIdle()
        return compose.onAllNodesWithText(text).fetchSemanticsNodes().size
    }

    /** Taps [text], in the dialog when one is open. */
    private fun tap(text: String) {
        compose.onAllNodesWithText(text).onLast().performClick()
        compose.waitForIdle()
    }

    /** Each of [texts] is there, one under the other. */
    private fun assertInOrder(vararg texts: String) {
        compose.waitForIdle()
        val tops = texts.map { compose.onNodeWithText(it).getUnclippedBoundsInRoot().top }
        assertEquals(tops.sorted(), tops)
    }

    private fun rocketOf(unitId: String): UUID? = rockets.rocketOfBoard(unitId)?.id

    // ── The list ─────────────────────────────────────────────────────────

    @Test
    fun aRow_saysWhichBoardItIs_andTheRocketItFliesIn() {
        rockets.moveBoard(BEETLE, atlas)
        show()
        assertEquals(
            listOf("Bench 2", "Network ID 228", "Beetle · Board ID 3 · A1B2C3D4", "Current Rocket: Atlas", NOT_READ),
            row("Bench 2"),
        )
        assertEquals(
            listOf("Main", "Network ID 228", "Mantis · B7C8E150", "Current Rocket: Unassigned", NOT_READ),
            row("Main"),
        )
        assertEquals(
            listOf(
                "Board 1177", "Network ID 228", "Flight computer · Board ID 5 · C3D41177", "Current Rocket: Unassigned",
                NOT_READ,
            ),
            row("Board 1177"),
        )
        // The other kinds, which a letter stands for, fly in none.  This one is on another network.
        assertEquals(
            listOf("B", "Field Base", "⚠", "Network ID 7", "Base Station · E7F877AA", "Different network ID"),
            row("Field Base"),
        )
        assertEquals(listOf("?", "Unnamed", "Network ID 228", "Unknown type · F9A00102"), row("Unnamed"))

        known.setRocketId(3, MANTIS, pusher = null)
        assertEquals(
            listOf(
                "Main", "Network ID 228", "Mantis · Board ID 3 · B7C8E150", "queued", "Current Rocket: Unassigned",
                NOT_READ, "⚠ Same Board ID as Bench 2",
            ),
            row("Main"),
        )
    }

    /** A board can be in a rocket without its setup having been finished: here it can be moved, or taken out again. */
    @Test
    fun aBoardInARocket_isListed_thoughItWasNotSetUp() {
        show()
        assertEquals(0, count("Drawer"))
        rockets.moveBoard(NOT_SET_UP, atlas)
        assertEquals(
            listOf("Drawer", "Network ID 228", "Flight computer · $NOT_SET_UP", "Current Rocket: Atlas", NOT_READ),
            row("Drawer"),
        )
    }

    /** The list was lost, and the boards in rockets were kept: which network they are on, they have yet to say. */
    @Test
    fun aBoardThatWasNeverRead_isNotSaidToBeOnAnotherNetwork() {
        rockets.moveBoard(BEETLE, atlas)
        val store = KnownDeviceStore(Registry(null)).also { it.keep(listOf(BEETLE)) }
        val moveAll = "Move all devices to ID $BACKYARD"
        val move = "Set to “Backyard” (ID $BACKYARD)"
        show(store = store)
        assertEquals(
            listOf("Board C3D4", "Network ID 0", "Flight computer · $BEETLE", "Current Rocket: Atlas", NOT_READ),
            row("Board C3D4"),
        )
        assertEquals(0, count(moveAll))
        tap("Board C3D4")
        assertEquals(listOf(1, 0), listOf(count("ID: 0"), count(move)))

        // Now it has said that it is on none.
        store.deviceDidReportIdentity(BEETLE, "", BleDeviceType.ROCKET, 0, rocketID = 0, pusher = null)
        assertEquals(listOf(1, 1), listOf(count("⚠ ID: 0"), count(move)))
        page = null
        assertEquals(listOf("⚠", "Different network ID"), row("Board C3D4").filter { it == "⚠" || "network" in it })
        assertEquals(1, count(moveAll))
    }

    /**
     * The network's name and ID are shown, and changed on the Network page
     * (NetworkPageTest), which lists every board's state.
     */
    @Test
    fun theNetworkIsShown_andChangeNetworkOpensItsPage() {
        show()
        assertEquals(listOf(1, 1, 1), listOf(count("Name"), count("Backyard"), count("$BACKYARD")))
        assertEquals(0, count("Change network name…"))
        // The base station is on network 7.
        assertEquals(1, count(NetworkCopy.mismatchCount(1)))

        tap(NetworkCopy.CHANGE_NETWORK)
        assertEquals(1, count(NetworkCopy.CHANGE_NAME_OR_ID))
        assertEquals(1, count("On ID 7"))
        assertEquals(0, count("My Devices"))

        tap("← Back")
        assertEquals(listOf(1, 0), listOf(count("My Devices"), backs))
    }

    @Test
    fun withNoDevices_itSaysHowToAddOne() {
        show(store = KnownDeviceStore(Registry(null)))
        for (text in listOf(
            "No devices yet.", "Add device", "Connect to a board or base station and set it up to add it here.",
        )) {
            assertEquals(text, 1, count(text))
        }
    }

    // ── What the scan finds ──────────────────────────────────────────────

    /** The app may use Bluetooth, and it is on. */
    private fun allowBluetooth() {
        shadowOf(app).grantPermissions(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
        shadowOf(app.getSystemService(BluetoothManager::class.java).adapter).setEnabled(true)
    }

    @Test
    fun addDevice_scans_andAPickGoesBackToTheFrontPage() {
        rockets.moveBoard(BEETLE, atlas)
        allowBluetooth()
        show()
        tap("Add device")
        assertEquals(1, count("Add Device"))
        assertTrue(fleet.isScanning.value)
        assertEquals(listOf("Bench 2", "Beetle", "Current Rocket: Atlas"), row("Bench 2", inDialog = true).take(3))
        assertEquals(listOf("TR-B-77aa", "Base Station"), row("TR-B-77aa", inDialog = true).take(2))

        assertEquals(0, backs)
        tap("Bench 2")
        assertEquals(setOf("aa:02"), links.keys)
        assertFalse(fleet.isScanning.value)
        assertEquals(1, backs)
        assertEquals(0, count("Add Device"))
    }

    /** The front page, and My Devices over it, as the app shows them. */
    private fun showBothScreens() {
        allowBluetooth()
        var myDevices by mutableStateOf(false)
        compose.setContent {
            if (myDevices) {
                DeviceManagerScreen(
                    store = known, rockets = rockets, syncer = syncer, fleet = fleet, network = network, fleetScope = scope,
                    onBack = { myDevices = false }, detailUnit = null, onDetail = {}, onOpenRocket = {},
                )
            } else {
                ScannerScreen(fleet, rockets, onDemo = {}, onMyDevices = { myDevices = true })
            }
        }
        assertEquals(1, count("Bluetooth ready"))
        tap("My Devices")
        tap("Add device")
    }

    @Test
    fun aPick_isFollowedOnTheFrontPage() {
        connecting = CompletableDeferred()
        showBothScreens()
        tap("Bench 2")
        assertEquals(listOf(1, 0), listOf(count("Connecting to Bench 2..."), count("Bluetooth ready")))
        connecting.completeExceptionally(IllegalStateException("no answer"))
        assertEquals(1, count("Connection failed"))
    }

    /** Before the front page is up again. */
    @Test
    fun aPickThatFailsAtOnce_isSaidOnTheFrontPage() {
        connecting = CompletableDeferred<Unit>().apply { completeExceptionally(IllegalStateException("no answer")) }
        showBothScreens()
        tap("Bench 2")
        assertEquals(listOf(1, 0), listOf(count("Connection failed"), count("Bluetooth ready")))
    }

    @Test
    fun aScanThatIsStoppedInMyDevices_isNotSaidToRunOnTheFrontPage() {
        inRange = emptyList()
        showBothScreens()
        assertTrue(fleet.isScanning.value)
        tap("Done")
        tap("← Back")
        assertEquals(listOf(0, 1), listOf(count("Scanning..."), count("Bluetooth ready")))
    }

    /** The app has not been allowed to use Bluetooth. */
    @Test
    fun addDevice_doesNotScan_whereItCannot() {
        show()
        tap("Add device")
        assertEquals(1, count("Add Device"))
        assertFalse(fleet.isScanning.value)
        tap("Done")
        assertEquals(listOf(0, 0), listOf(count("Add Device"), backs))
    }

    @Test
    fun theFrontPage_saysTheSameOfAScanResult() {
        rockets.moveBoard(BEETLE, atlas)
        fleet.scan(userInitiated = true)
        compose.setContent { ScannerScreen(fleet, rockets, onDemo = {}) }
        assertEquals(listOf("Bench 2", "Beetle", "Current Rocket: Atlas"), row("Bench 2").take(3))
        rockets.unassignBoard(BEETLE)
        assertEquals("Current Rocket: Unassigned", row("Bench 2")[2])
    }

    /** The new name waits in My Devices until the board is connected: it goes on advertising the one it has. */
    @Test
    fun theScanResult_ofARenamedBoard_isStillThatBoards() {
        rockets.moveBoard(BEETLE, atlas)
        known.setName("Bench 3", BEETLE, pusher = null)
        fleet.scan(userInitiated = true)
        compose.setContent { ScannerScreen(fleet, rockets, onDemo = {}) }
        assertEquals(listOf("Bench 2", "Beetle", "Current Rocket: Atlas"), row("Bench 2").take(3))
    }

    /** Two boards of one rocket with different settings can't both keep theirs.  It is said until a rocket is picked. */
    @Test
    fun theFrontPage_saysWhichBoardLostItsRocketAtTheUpdate() {
        rockets.moveBoard(BEETLE, atlas)
        rockets.unassignBoard(BEETLE, UnassignReason.DIFFERED)
        // Taken out by the user, as is known.
        rockets.moveBoard(MANTIS, atlas)
        rockets.unassignBoard(MANTIS)
        // My Devices, where the line says to go, does not have it.
        rockets.moveBoard(NOT_SET_UP, atlas)
        rockets.unassignBoard(NOT_SET_UP, UnassignReason.DIFFERED)
        compose.setContent { ScannerScreen(fleet, rockets, onDemo = {}) }
        val left = "Bench 2 is no longer in Atlas: a rocket now has one set of settings, and this board's were different. " +
            "Pick its rocket in My Devices."
        assertEquals(
            listOf(left),
            compose.onAllNodesWithText("is no longer in", substring = true).fetchSemanticsNodes()
                .map { it.config[SemanticsProperties.Text].single().text },
        )
        assertEquals(TrColorsLight.statusWarn, compose.onNodeWithText(left).color())
        rockets.moveBoard(BEETLE, borealis)
        assertEquals(0, count(left))
    }

    // ── A flight computer's page ─────────────────────────────────────────

    @Test
    fun aBoardsPage_saysWhatItIs_andTheRocketItFliesIn() {
        // A Beetle has no servos, so it waits for one of the two.
        rockets.edit(atlas, own = setOf(ConfigGroup.SERVO, ConfigGroup.PYRO)) { it }
        rockets.moveBoard(BEETLE, atlas)
        show()
        tap("Bench 2")
        for (text in listOf(
            "Board ID", "ID: 3", "1–254, unique within your network. Changes apply at the next connect.",
            "Current Rocket", "Atlas",
            "The rocket this board flies in now. Its settings come from the rocket and are edited on the rocket's page.",
            "Waiting to send: Pyro.", "Type", "Beetle", "Hardware ID", BEETLE,
        )) {
            assertEquals(text, 1, count(text))
        }
        assertEquals(TrColorsLight.statusWarn, compose.onNodeWithText("Waiting to send: Pyro.").color())
        assertInOrder(
            "The rocket this board flies in now. Its settings come from the rocket and are edited on the rocket's page.",
            "Waiting to send: Pyro.",
        )
        tap("Open Atlas")
        assertEquals(listOf(atlas), opened)
    }

    /** It goes by this number at the base station and in the transmit slots, so it changes only on Save. */
    @Test
    fun aBoardId_changesOnlyOnSave() {
        show(BEETLE)
        fun saved() = known.device(BEETLE)!!.effectiveRocketID
        fun type(text: String) {
            compose.onNode(hasSetTextAction()).performTextReplacement(text)
            compose.waitForIdle()
        }
        tap("Change…")
        compose.onNodeWithText("Save").assertIsNotEnabled()
        type("300")
        assertEquals(1, count("Enter a number from 1 to 254."))
        compose.onNodeWithText("Save").assertIsNotEnabled()
        type("12")
        compose.onNodeWithText("Cancel").performClick()
        assertEquals(3, saved())

        tap("Change…")
        assertEquals("not what was typed before", 1, compose.onAllNodes(hasSetTextAction() and hasText("3")).fetchSemanticsNodes().size)
        type("12")
        compose.onNodeWithText("Save").performClick()
        assertEquals(12, saved())
        assertEquals(1, count("ID: 12  (queued)"))
    }

    /** It can still be saved, as for two boards that swap theirs. */
    @Test
    fun aBoardIdThatIsTaken_isSaidBeforeItIsSaved() {
        known.deviceDidReportIdentity("SPARE", "Spare", BleDeviceType.ROCKET, networkID = 228, rocketID = 7, pusher = null)
        known.deviceDidReportIdentity("AWAY", "Away", BleDeviceType.ROCKET, networkID = 9, rocketID = 8, pusher = null)
        show(BEETLE)
        tap("Change…")
        compose.onNode(hasSetTextAction()).performTextReplacement("8")
        assertEquals("on another network", 0, count(BoardIdText.taken(8, listOf("Away"))))
        compose.onNode(hasSetTextAction()).performTextReplacement("7")
        assertEquals(1, count(BoardIdText.taken(7, listOf("Spare"))))
        compose.onNodeWithText("Save").performClick()
        assertEquals(7, known.device(BEETLE)!!.effectiveRocketID)
    }

    /** 0 is none: the box offers the lowest number that nobody on the network has. */
    @Test
    fun aBoardWithoutAnId_isOfferedAFreeOne() {
        known.deviceDidReportIdentity("SPARE", "Spare", BleDeviceType.ROCKET, networkID = 9, rocketID = 0, pusher = null)
        known.deviceDidReportIdentity("AWAY", "Away", BleDeviceType.ROCKET, networkID = 9, rocketID = 1, pusher = null)
        show("SPARE")
        assertEquals(1, count("ID: not set"))
        tap("Change…")
        assertEquals(1, compose.onAllNodes(hasSetTextAction() and hasText("2")).fetchSemanticsNodes().size)
        compose.onNodeWithText("Save").performClick()
        assertEquals(2, known.device("SPARE")!!.effectiveRocketID)
    }

    /** It is on its way to no board: neither to the one in the rocket, nor to the next one that is put in it. */
    @Test
    fun whatARocketWouldRefuse_saysWhy() {
        rockets.edit(atlas) { it.copy(imuOrientSetting = 0, pyro1Enabled = true, pyro1TriggerValue = 200f) }
        rockets.moveBoard(BEETLE, atlas)
        show(BEETLE)
        assertEquals(1, count("Waiting to send: IMU mounting. $PYRO_1_NOT_SENT"))

        page = MANTIS
        tap("Change rocket…")
        tap("Atlas")
        assertEquals(
            1,
            count(
                "Atlas's settings are sent to the board the next time it is connected and powered on: IMU mounting. " +
                    "$PYRO_1_NOT_SENT Until then the board keeps its own, pyro channels included. Anything not set on " +
                    "Atlas is read from the board. Atlas already has a board. The first one to connect sets what is " +
                    "not set yet, and the others are sent it.",
            ),
        )
    }

    @Test
    fun aBaseStationsPage_hasNoRocketAndNoBoardId() {
        show(STATION)
        assertEquals(listOf(1, 1, 0, 0, 0), listOf("Hardware ID", STATION, "Board ID", "Current Rocket", "Type").map(::count))
        tap("Forget This Device")
        assertEquals(1, count("Forget “Field Base”?"))
        assertEquals(0, count("The board is set up as new at its next connect."))
    }

    /** The dialog is its own confirm: what the rocket does to the board stands over "Fly here". */
    @Test
    fun anotherRocket_isPickedOnlyOnceItWasSaidWhatItDoes() {
        rockets.edit(borealis) { it.copy(pyro1Enabled = true, pyro1TriggerMode = 0, pyro1TriggerValue = 1f) }
        rockets.moveBoard(BEETLE, atlas)
        show(BEETLE)
        tap("Change rocket…")
        assertEquals(listOf("Atlas", "Flies in this rocket now"), choice("Atlas"))
        assertEquals(1, count("Bench 2 flies in this rocket now."))
        compose.onNodeWithText("Fly here").assertIsNotEnabled()

        tap("Borealis")
        assertEquals(1, count("Fly Bench 2 in Borealis?"))
        assertEquals(
            1,
            count(
                "Borealis's settings are sent to the board the next time it is connected and powered on: Pyro. " +
                    "Pyro: CH1 1.0s after apogee, CH2 off, CH3 off, CH4 off. " +
                    "Anything not set on Borealis is read from the board.",
            ),
        )
        assertEquals(atlas, rocketOf(BEETLE))
        tap("Cancel")
        assertEquals(atlas, rocketOf(BEETLE))

        tap("Change rocket…")
        tap("Borealis")
        tap("Fly here")
        assertEquals(borealis, rocketOf(BEETLE))
        assertEquals(1, count("Open Borealis"))
    }

    @Test
    fun theQuestion_isInTheUsersUnits() {
        rockets.edit(borealis) { it.copy(pyro2Enabled = true, pyro2TriggerMode = 1, pyro2TriggerValue = 150f) }
        show(BEETLE, units = UnitSystem.METRIC)
        tap("Change rocket…")
        tap("Borealis")
        assertEquals(1, compose.onAllNodesWithText("CH2 150m AGL on descent", substring = true).fetchSemanticsNodes().size)
    }

    /** The offset is also that of what is mounted around the board. */
    @Test
    fun aBoardThatWasCalibratedInAnotherRocket_isToBeCalibratedAgain() {
        fun asks(rocket: String): String {
            tap("Change rocket…")
            tap(rocket)
            val said = compose.onAllNodesWithText("magnetometer", substring = true).fetchSemanticsNodes()
                .joinToString { it.config[SemanticsProperties.Text].single().text }
            tap("Cancel")
            return said.substringAfter("powered on. ")
        }
        rockets.saveMagCal(BEETLE, MagCalData(1, 2, 3, 48f, 1f, BEETLE, calibratedAtMs = 0, rocketId = atlas))
        show(BEETLE)
        assertEquals("", asks("Atlas"))
        assertEquals(
            "The board's magnetometer was calibrated in Atlas: calibrate it again in Borealis.", asks("Borealis"),
        )
        assertEquals(
            "The board's magnetometer was calibrated in Atlas: calibrate it again in the new rocket.",
            asks("New rocket"),
        )
        rockets.deleteRocket(atlas)
        assertEquals("Calibrate the board's magnetometer again in Borealis.", asks("Borealis"))
    }

    @Test
    fun aBoardTakenOutOfItsRocket_saysWhichItWas() {
        rockets.moveBoard(BEETLE, atlas)
        show(BEETLE)
        tap("Change rocket…")
        tap("Unassigned")
        assertEquals(1, count("Take Bench 2 out of Atlas?"))
        assertEquals(
            1,
            count(
                "The board keeps the settings it has now, pyro channels included. No settings are read or sent until " +
                    "it is in a rocket again. Atlas keeps its settings.",
            ),
        )
        assertEquals(atlas, rocketOf(BEETLE))
        tap("Unassign")
        assertNull(rocketOf(BEETLE))
        assertInOrder(
            "Unassigned",
            "Pick the rocket this board flies in. Until then it keeps the settings it has now.",
            "Last in Atlas. Put it back to use Atlas's settings, or in a new rocket to keep the ones on the board.",
        )
        assertEquals(0, count("Open Atlas"))

        // It is what the dialog opens with now, and nothing to confirm.
        tap("Change rocket…")
        assertEquals(listOf("Unassigned", "In no rocket now"), choice("Unassigned"))
        compose.onNodeWithText("Fly here").assertIsNotEnabled()
    }

    /** The app took it out: its flight computer has none of the settings that the page says of any other board it keeps. */
    @Test
    fun aBoardThatWasErased_saysThatInstead() {
        val erased = "This board's flight computer has no stored settings: it was erased or replaced."
        val inAtlas = "$erased Put it back in Atlas to send it Atlas's settings."
        val keepsThem = "Pick the rocket this board flies in. Until then it keeps the settings it has now."
        rockets.moveBoard(BEETLE, atlas)
        rockets.unassignBoard(BEETLE, UnassignReason.ERASED)
        show(BEETLE)
        assertInOrder("Unassigned", inAtlas)
        val lastIn = compose.onAllNodesWithText("Last in Atlas.", substring = true)
        assertEquals(listOf(0, 0), listOf(count(keepsThem), lastIn.fetchSemanticsNodes().size))
        tap("Change rocket…")
        assertEquals("on the page and in the dialog", listOf(2, 0), listOf(count(inAtlas), count(keepsThem)))
        tap("Cancel")
        rockets.deleteRocket(atlas)
        assertEquals(listOf(1, 0), listOf(count(erased), count(keepsThem)))

        rockets.moveBoard(BEETLE, borealis)
        rockets.unassignBoard(BEETLE)
        assertEquals(listOf(0, 1), listOf(count(erased), count(keepsThem)))
    }

    /** A Beetle has no camera, so it is sent none; and of two boards that are to be read, the first one sets the rest. */
    @Test
    fun whatARocketDoesToABoard_goesByTheBoard_andByTheOnesInIt() {
        rockets.edit(borealis, own = setOf(ConfigGroup.CAMERA)) { it }
        rockets.moveBoard(MANTIS, borealis)
        show(BEETLE)
        tap("Change rocket…")
        tap("Borealis")
        assertEquals(
            1,
            count(
                "The board's settings, pyro channels included, are read into Borealis the next time it is connected and " +
                    "powered on. Borealis already has a board. The first one to connect sets what is not set yet, pyro " +
                    "channels included, and the others are sent it.",
            ),
        )
    }

    @Test
    fun aNewRocket_isNamedInTheDialog() {
        show(NAMELESS)
        tap("Change rocket…")
        tap("New rocket")
        assertEquals(
            1,
            count(
                "The board's settings, pyro channels included, are read into the new rocket the next time it is " +
                    "connected and powered on.",
            ),
        )
        val name = compose.onNode(hasSetTextAction())
        assertEquals("Rocket 1177", name.fetchSemanticsNode().config[SemanticsProperties.EditableText].text)
        name.performTextReplacement(" ")
        compose.onNodeWithText("Fly here").assertIsNotEnabled()
        name.performTextReplacement("Comet")
        compose.onNodeWithText("Fly here").assertIsEnabled()
        tap("Fly here")
        assertEquals("Comet", rockets.rocketOfBoard(NAMELESS)?.name)
    }

    /** It is sent things at once, and whoever takes it out of its rocket is not asked which one it is in. */
    @Test
    fun aConnectedBoardsPage() {
        rockets.moveBoard(BEETLE, atlas)
        fleet.scan()
        fleet.connect("aa:02")
        val session = fleet.devices.value.getValue("aa:02").session
        syncer.attach(session, rockets)
        links.getValue("aa:02").run {
            report("""{"type":"config_identity","uid":"$BEETLE","un":"Bench 2","dt":"R","fc_board":"M2"}""")
            report("""{"st":"READY","fs":16}""")
        }
        show(BEETLE)
        assertEquals(1, count("Connected"))
        assertEquals(1, count("1–254, unique within your network."))
        tap("Change rocket…")
        tap("Borealis")
        assertEquals(1, count("The board's settings, pyro channels included, are read into Borealis now."))
        tap("Unassigned")
        tap("Unassign")
        assertNull(rocketOf(BEETLE))
        assertTrue(BoardQuestion.WHICH_ROCKET in session.asked.value)
        page = null
        assertEquals("Connected", row("Bench 2").last())
    }

    @Test
    fun aForgottenBoard_leavesItsRocket_whichIsSaidFirst() {
        rockets.moveBoard(BEETLE, atlas)
        show(BEETLE)
        tap("Forget This Device")
        assertEquals(1, count("Forget “Bench 2”?"))
        assertEquals(
            1, count("It leaves Atlas, which keeps its settings. The board is set up as new at its next connect."),
        )
        tap("Cancel")
        assertEquals(atlas, rocketOf(BEETLE))

        tap("Forget This Device")
        tap("Forget Device")
        assertNull(rocketOf(BEETLE))
        assertNull(known.device(BEETLE))
        assertNull("back in the list", page)
        assertEquals(0, count("Bench 2"))
    }

    /** The list opens at the board's own rocket, and scrolls; what the picked one does stays in view under it. */
    @Test
    @Config(qualifiers = "w320dp-h568dp")
    fun withMoreRocketsThanFit_theWordsForTheChoiceStayInView() {
        val many = (10..29).map { rockets.addRocket("Rocket $it").id }
        rockets.moveBoard(BEETLE, many.last())
        show(BEETLE)
        compose.onNodeWithText("Change rocket…").performScrollTo().performClick()
        choiceNode("Rocket 29").assertIsDisplayed()
        compose.onNodeWithText("Bench 2 flies in this rocket now.").assertIsDisplayed()

        choiceNode("Rocket 10").performScrollTo().performClick()
        compose.onNodeWithText("Fly Bench 2 in Rocket 10?").assertIsDisplayed()
        choiceNode("Rocket 10").assertIsDisplayed()
        choiceNode("New rocket").performScrollTo().performClick()
        compose.waitForIdle()
        choiceNode("New rocket").assertIsDisplayed()
        compose.onNodeWithText("The board's settings, pyro channels included, are read into the new rocket", substring = true)
            .assertIsDisplayed()
        compose.onNodeWithText("Fly here").assertIsDisplayed()
    }

    private fun choiceNode(name: String) = compose.onNode(hasText(name) and isSelectable())

    /** What a rocket in the dialog's list says. */
    private fun choice(name: String): List<String> = choiceNode(name).fetchSemanticsNode().config.let { config ->
        config[SemanticsProperties.Text].map { it.text } +
            config.getOrNull(SemanticsProperties.ContentDescription).orEmpty()
    }

    private companion object {
        const val BEETLE = "A1B2C3D4"
        const val MANTIS = "B7C8E150"
        const val NAMELESS = "C3D41177"
        const val STATION = "E7F877AA"
        const val UNKNOWN = "F9A00102"
        const val NOT_SET_UP = "0D15EA5E"

        /** The ID of the app's network, "Backyard". */
        const val BACKYARD = 228
        const val NOT_READ = "Calibration not read yet"
    }
}
