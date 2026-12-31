package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.semantics.SemanticsActions
import androidx.compose.ui.semantics.SemanticsNode
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.SemanticsMatcher
import androidx.compose.ui.test.SemanticsNodeInteraction
import androidx.compose.ui.test.SemanticsNodeInteractionsProvider
import androidx.compose.ui.test.hasClickAction
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.isEnabled
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performImeAction
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTextReplacement
import androidx.compose.ui.text.TextLayoutResult
import androidx.compose.ui.unit.dp
import androidx.test.core.app.ApplicationProvider
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.protocol.RocketStorageStats
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.BleAdvertisement
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleScanner
import com.tinkerbug.tinkerrocket.session.BleTransport
import com.tinkerbug.tinkerrocket.session.ChecklistId
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FakeFirmware
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FleetSessionFactory
import com.tinkerbug.tinkerrocket.session.PreflightItem
import com.tinkerbug.tinkerrocket.session.PreflightItemKind
import com.tinkerbug.tinkerrocket.session.PreflightStore
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.TrCharacteristic
import com.tinkerbug.tinkerrocket.session.TransportEvent
import com.tinkerbug.tinkerrocket.session.TransportFactory
import com.tinkerbug.tinkerrocket.session.baseStationTakingOver
import java.io.File
import java.util.UUID
import java.util.concurrent.CopyOnWriteArrayList
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.emptyFlow
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Rule

/** What the app says of the pyro channels it does not send, when the first one's trigger is out of range. */
internal const val PYRO_1_NOT_SENT = "Pyro settings not sent: channel 1's trigger is outside what the rocket accepts. " +
    "Change it in the rocket's settings."

/**
 * For a test that shares a file. The app's FileProvider is installed once for
 * a process and keeps the app's folders from then on; here every test has
 * folders of its own, and the provider would go by those of the first test
 * that shared one. Installing it again makes it read them anew.
 */
internal fun installFileProvider(context: android.content.Context) {
    val info = context.packageManager.resolveContentProvider("${context.packageName}.files", 0)
    androidx.core.content.FileProvider().attachInfo(context, info!!)
}

/** How a text is laid out.  It is as wide as on a phone only in [org.robolectric.annotation.GraphicsMode.Mode.NATIVE]. */
private fun SemanticsNode.layout(): TextLayoutResult {
    val layouts = mutableListOf<TextLayoutResult>()
    config[SemanticsActions.GetTextLayoutResult].action?.invoke(layouts)
    return layouts.single()
}

/** The color a text is drawn in. */
internal fun SemanticsNodeInteraction.color(): Color = fetchSemanticsNode().layout().layoutInput.style.color

/** The texts of the page, scrolled to or not, that [has] is true of. */
private fun SemanticsNodeInteractionsProvider.texts(has: (SemanticsNode, TextLayoutResult) -> Boolean): List<String> =
    onAllNodes(SemanticsMatcher.keyIsDefined(SemanticsActions.GetTextLayoutResult), useUnmergedTree = true)
        .fetchSemanticsNodes().filter { has(it, it.layout()) }.map { it.layout().layoutInput.text.text }.filter { it.isNotEmpty() }

/** What has no room on the page: a value that is wider than its field, a text that is cut or squeezed out. */
internal fun SemanticsNodeInteractionsProvider.cut(): List<String> = texts { node, layout ->
    val isField = SemanticsProperties.EditableText in node.config
    val edges = if (isField) with(node.layoutInfo.density) { 32.dp.toPx() } else 0f
    val isWider = layout.multiParagraph.maxIntrinsicWidth > node.size.width - edges + 1
    isWider && (isField || layout.lineCount == 1) || node.size.width == 0 || layout.didOverflowHeight
}

/** The texts that go on in the next line inside a word or a number. */
internal fun SemanticsNodeInteractionsProvider.broken(): List<String> = texts { _, layout ->
    val text = layout.layoutInput.text
    (1 until layout.lineCount).map(layout::getLineStart).any { text[it - 1].isLetterOrDigit() && text[it].isLetterOrDigit() }
}

/** The line of a board's checklist, with the record that its pinned row keeps. */
@Composable
internal fun ChecklistOfBoard(
    session: DeviceSession,
    links: PreflightLinks,
    preflight: PreflightStore,
    profiles: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    fleetScope: CoroutineScope,
    onOpen: (ChecklistId) -> Unit,
) {
    ChecklistLine(session, null, links, preflight, profiles, syncer, onOpen)
    ChecklistRecord(session, null, links, preflight, profiles, syncer, fleetScope)
}

/**
 * Boards that play what a test has them report, and what the screens read
 * them through: the store of rockets, their checklists, the syncer and My
 * Devices.  For the tests of a screen that shows a board or its rocket.
 */
abstract class BoardTestBench {

    @get:Rule val compose = createComposeRule()

    /** A board's link, which plays what the test has it report. */
    private class Link : BleTransport {
        private val fromBoard = MutableSharedFlow<TransportEvent>(extraBufferCapacity = 64)
        override val events: Flow<TransportEvent> = fromBoard

        /** The command whose write fails. */
        var refuses: Int? = null
        val written = CopyOnWriteArrayList<ByteArray>()
        override suspend fun connect() = Unit
        override suspend fun requestMtu(target: Int): Int = 185
        override suspend fun enableNotifications(char: TrCharacteristic) = Unit
        override suspend fun write(char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean) {
            written += bytes
            check(bytes[0].toInt() != refuses) { "not acknowledged" }
        }
        override suspend fun read(char: TrCharacteristic): ByteArray = ByteArray(0)
        override suspend fun readRssi(): Int = -60
        override fun disconnect() = Unit

        fun report(json: String) = send(TrCharacteristic.TELEMETRY, json.encodeToByteArray())

        fun send(char: TrCharacteristic, frame: ByteArray) {
            fromBoard.tryEmit(TransportEvent.Notification(char, frame))
        }

        fun drop() {
            fromBoard.tryEmit(TransportEvent.Disconnected(0))
        }
    }

    /** [hasMyDevices]: its link has My Devices to look a board up in, as in the app. */
    protected inner class Board(
        val unitId: String, type: BleDeviceType = BleDeviceType.ROCKET, hasMyDevices: Boolean = false,
    ) {
        private val link = Link()
        val session = DeviceSession(
            scope = scope,
            transport = link,
            connectedDeviceName = "TR-R-$unitId",
            initialDeviceType = type,
            clock = { nowMs },
            knownDevices = known.takeIf { hasMyDevices },
        ).also { sessions += it; it.start() }

        /** This connection, as the fleet has it. */
        val device = FleetDevice(
            deviceId = unitId, advertisedName = "TR-R-$unitId", generation = 1, session = session,
            transport = link, deviceType = type,
        )

        fun telemetry(railOn: Boolean = true) = link.report("""{"st":"READY","fs":${if (railOn) 16 else 0}}""")

        /**
         * It runs, and reports its settings; [pyro] is its channel 1, and
         * [source] says whose word the channels are.  The hardware ID comes
         * with them.
         */
        fun reports(
            pyro: String = """"p1e":true,"p1m":0,"p1v":1.0""",
            source: String = """"src":"fc","fnv":true""",
        ) {
            telemetry()
            link.report(FakeFirmware.DEFAULT_CONFIG_JSON)
            link.report(
                """{"type":"config_pyro",$pyro,"p2e":false,"p2m":0,"p2v":0,"p3e":false,"p3m":0,"p3v":0,""" +
                    """"p4e":false,"p4m":0,"p4v":0,$source}""",
            )
            link.report("""{"type":"config_identity","uid":"$unitId","dt":"R"}""")
        }

        /** What it is called, and which board it is. */
        fun saysItIs(name: String, fcBoard: String, network: Int = 0, boardId: Int = 0) {
            link.report("""{"type":"config_identity","uid":"$unitId","un":"$name","dt":"R","nid":$network,"rid":$boardId}""")
            link.report("""{"type":"fc_identity","fc_board":"$fcBoard"}""")
        }

        /** The firmware of its out computer and of its flight computer. */
        fun runs(oc: String, fc: String) {
            link.report("""{"type":"config_identity","uid":"$unitId","dt":"R","fw":"$oc"}""")
            link.report("""{"type":"fc_identity","fc_fw":"$fc"}""")
        }

        /** What an out computer that relays the flight computer's report adds; with [flightStabilization] on or not. */
        fun reportsTheRest(flightStabilization: Boolean = false) {
            link.report("""{"type":"config_pyro","camt":2,"camsrc":"fc"}""")
            link.report("""{"type":"config_servo","sb2":0,"sb3":0,"sb4":0,"fmn":-20,"fmx":20,"faz":[0,90,180,270],"frv":0,"frrv":0}""")
            link.report(
                """{"type":"config_guid","gng":3,"gma":20,"gaf":0.5,"gmf":15,"gms":30,"gcd":0,"gtm":0,"gte":0,"gtn":0,""" +
                    """"gta":600,"gkp":0.1,"gkd":0.5,"glw":0,"gen":$flightStabilization}""",
            )
            link.report("""{"type":"config_roll","n":0,"wp":[]}""")
        }

        fun saysItIsABaseStation(network: Int = 0) =
            link.report("""{"type":"config_identity","uid":"$unitId","dt":"B","nid":$network}""")

        /** A base station that hears the board of [boardId] over the radio; [shared]: it thinks there are two. */
        fun hears(boardId: Int, name: String, shared: Boolean = false, state: String = "READY") = link.report(
            """{"rid":$boardId,"run":"$name","st":"$state","palt":1.0${if (shared) ""","dup":1""" else ""}}""",
        )

        fun refuses(command: Int?) {
            link.refuses = command
        }

        /** Each [command] that was written to it. */
        fun sent(command: Int): List<List<Byte>> =
            link.written.filter { it[0].toInt() == command }.map { it.toList() }

        /** The telemetry frame [json]. */
        fun says(json: String) = link.report(json)

        /** The phone loses it. */
        fun drops() = link.drop()

        fun lists(json: String) = link.send(TrCharacteristic.FILE_OPS, json.encodeToByteArray())

        /** Its storage: the flight log is up, and what else the [flags] of the 0xCC frame say. */
        fun storage(flags: Int) = link.send(
            TrCharacteristic.FILE_OPS,
            byteArrayOf(0xCC.toByte()) + ByteArray(RocketStorageStats.SIZE).also { it[14] = (flags or 0x01).toByte() },
        )

        /** Its firmware knows owner codes, and it has none. */
        fun hasNoOwner() = link.send(TrCharacteristic.FILE_OPS, byteArrayOf(0xD7.toByte(), 1) + ByteArray(18))

        /** The test that [command] starts was not started: it came too late, or for another [reason]. */
        fun didNotStart(command: Int, reason: Int = 4) =
            link.send(TrCharacteristic.FILE_OPS, byteArrayOf(0xD6.toByte(), command.toByte(), reason.toByte()))

        /** The result of a frequency scan: [levels] (dBm) from [startMHz] on in steps of [stepKHz]. */
        fun scanned(startMHz: Float, stepKHz: Float, levels: List<Int>) = link.send(
            TrCharacteristic.FILE_OPS,
            java.nio.ByteBuffer.allocate(10 + levels.size).order(java.nio.ByteOrder.LITTLE_ENDIAN)
                .put(0xAA.toByte()).putFloat(startMHz).putFloat(stepKHz).put(levels.size.toByte())
                .apply { levels.forEach { put(it.toByte()) } }.array(),
        )

        /** Four bytes of a file from its byte [offset] on, the [last] of it or not. */
        fun sendsPiece(offset: Int, last: Boolean = false) = link.send(
            TrCharacteristic.FILE_TRANSFER,
            byteArrayOf(offset.toByte(), 0, 0, 0, 4, 0, if (last) 1 else 0, 1, 2, 3, 4),
        )

        /** The whole of a file in one piece, the last. */
        fun sendsFile(bytes: ByteArray) = link.send(
            TrCharacteristic.FILE_TRANSFER,
            byteArrayOf(0, 0, 0, 0, bytes.size.toByte(), (bytes.size shr 8).toByte(), 1) + bytes,
        )

        /** It can't send the rest of the file. */
        fun givesUp() = link.send(TrCharacteristic.FILE_TRANSFER, byteArrayOf(4, 0, 0, 0, 0, 0, 3))

        /** Where it is with its magnetometer's calibration, and the offset of the one it has. */
        fun magCalIs(subType: MagCalSubType, offsetX: Int = 0) = link.send(
            TrCharacteristic.FILE_OPS,
            FakeFirmware(scope).magCalStatusFrame(subType.raw, offsetX = offsetX),
        )

        /** Its flight computer has no pyro settings stored. */
        fun hasNoPyroSettings() = link.report("""{"type":"config_pyro","src":"fc","fnv":false}""")

        /** Its radio is switched off, and its gyro is not calibrated. */
        fun isNotReady() {
            link.report(FakeFirmware.DEFAULT_CONFIG_JSON.replace(""""ltxd":false""", """"ltxd":true"""))
            link.send(TrCharacteristic.FILE_OPS, FakeFirmware(scope).sensorCalStatusFrame(valid = false))
        }

        /** The max tilt since launch of its channel 1, in the report that follows the channels. */
        fun reportsLimits(tilt: Int) = link.report("""{"type":"config_pyro_lim","p1te":$tilt,"src":"fc"}""")
    }

    private val sessions = mutableListOf<DeviceSession>()
    protected val scope = CoroutineScope(Dispatchers.Unconfined)

    /** The clock the boards' telemetry arrives by. */
    protected var nowMs = System.currentTimeMillis()   // how old it is, the dashboard reads off the phone's clock
    private val folder = java.nio.file.Files.createTempDirectory("boardscreens").toFile()
    protected val preflight = PreflightStore(File(folder, "preflight")).also { it.migrateToStepMenu(emptyList()) }
    protected val store = RocketProfileStore(
        File(folder, "rockets"),
        object : ActiveProfileStorage {
            override fun loadActiveId(): String? = null
            override fun saveActiveId(id: String?) = Unit
        },
        preflight = preflight,
    )
    private val settingsStep = preflight.addMasterItem(PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED))
    protected val syncer = ActiveRocketSyncer(scope)

    /** It connects to nothing: a test shows the screens the boards it made. */
    protected val fleet = buildDemoFleet(ApplicationProvider.getApplicationContext(), scope)

    /** My Devices, which [knows] fills. */
    protected val known = fleet.knownDevices

    /** Every board there is, for the checklists. */
    protected val links get() = PreflightLinks(sessions.toList(), known)

    /** The board [unitId] was here before, and said what it is called and which board it is. */
    protected fun knows(unitId: String, name: String, fcBoard: String, boardId: Int = 1) {
        known.deviceDidReportIdentity(unitId, name, BleDeviceType.ROCKET, NETWORK, rocketID = boardId, pusher = null)
        known.deviceDidReportFlightComputer(unitId, fcFirmware = "", fcBoard = fcBoard, ocBoard = null)
    }

    @After fun close() {
        syncer.detach()
        sessions.forEach { it.close() }
        folder.deleteRecursively()
    }

    /** A rocket whose checklist is the settings step, with [board] in it. */
    protected fun rocket(name: String, board: String? = null): UUID {
        val id = store.addRocket(name).id
        if (board != null) store.moveBoard(board, id)
        preflight.assign(settingsStep.id, ChecklistId(id, board))
        return id
    }

    /** While the phone is [full], a change of [rocket]'s settings is not saved. */
    protected fun fillThePhone(rocket: UUID, full: Boolean = true) {
        // In the place of the file that they are written to first.
        val inTheWay = File(folder, "rockets/rocket_settings/${rocket.toString().uppercase()}.json.tmp")
        check(if (full) inTheWay.mkdir() else inTheWay.delete())
    }

    private var screen by mutableStateOf<(@Composable () -> Unit)?>(null)
    private var isHosted = false

    protected fun show(content: @Composable () -> Unit) {
        screen = content
        if (!isHosted) compose.setContent { screen?.invoke() }
        isHosted = true
        compose.waitForIdle()
    }

    /** The Settings page: the rocket's board and the base station, whichever of them is connected. */
    protected fun showSettings(board: Board?, station: Board? = null) = show {
        SettingsScreen(store, syncer, scope, board?.session, station?.session, knownDevices = known)
    }

    /** Opens a page of the rocket's settings, from their first one or from another. */
    internal fun open(group: RocketSettingsGroup) {
        toFirstPage()
        compose.onNodeWithText(group.title).performScrollTo().performClick()
        assertEquals("${group.title} did not open", 1, count("← Back"))
    }

    /** Whether there is a row for it that opens.  On the first page. */
    internal fun opens(group: RocketSettingsGroup): Boolean =
        compose.onAllNodes(hasText(group.title) and hasClickAction() and isEnabled()).fetchSemanticsNodes().isNotEmpty()

    protected fun toFirstPage() {
        if (count("← Back") > 0) compose.onNodeWithText("← Back").performScrollTo().performClick()
        compose.waitForIdle()
    }

    /** How often each of them is said on the rocket's pages, all of them opened. */
    protected fun saidOnItsPages(texts: List<String>): Map<String, Int> {
        val said = texts.associateWith { 0 }.toMutableMap()
        for (group in RocketSettingsGroup.entries) {
            toFirstPage()
            if (!opens(group)) continue
            open(group)
            for (text in texts) said[text] = said.getValue(text) + count(text)
        }
        toFirstPage()
        return said
    }

    /** One on which these are connected; the first is the active one. */
    protected fun fleetOf(vararg boards: Board): FleetManager<DeviceSession> {
        val connected = boards.associateBy { it.unitId }
        val fleet = FleetManager(
            scope,
            scanner = object : BleScanner {
                override fun advertisements() = emptyFlow<BleAdvertisement>()
            },
            transportFactory = object : TransportFactory {
                override fun create(deviceId: String, autoConnect: Boolean) = connected.getValue(deviceId).device.transport
            },
            sessionFactory = object : FleetSessionFactory<DeviceSession> {
                override fun create(
                    deviceId: String, advertisedName: String, generation: Int, transport: BleTransport,
                    initialDeviceType: BleDeviceType, seedFocusRocket: Int?,
                ) = connected.getValue(deviceId).session

                override fun close(session: DeviceSession) = Unit
            },
            knownDevices = known,
            takeOver = { baseStationTakingOver(it) },
        )
        connected.keys.forEach(fleet::connect)
        return fleet
    }

    /** The boards whose settings were opened. */
    protected val boardSettingsOpened = mutableListOf<String>()

    /** With [beside] connected too; the tools and the gear are those of the [active] one. */
    protected fun showDashboard(
        active: Board, vararg beside: Board, phone: PhoneLocationManager? = null,
        flown: (FleetManager<DeviceSession>) -> Unit = {},
    ): FleetManager<DeviceSession> {
        val fleet = fleetOf(active, *beside).also(flown)
        show {
            val devices by fleet.devices.collectAsState()
            val id by fleet.activeDeviceId.collectAsState()
            DashboardScreen(
                fleet, devices[id] ?: active.device, syncer = syncer, phoneLocation = phone, profileStore = store,
                onOpenSettings = { boardSettingsOpened += it },
            )
        }
        return fleet
    }

    /** The board [unitId], connected: the syncer is on it, and it has said which it is. */
    protected fun connect(unitId: String): Board {
        val board = Board(unitId)
        syncer.attach(board.session, store)
        board.reports()
        return board
    }

    protected fun count(text: String, substring: Boolean = false): Int {
        compose.waitForIdle()
        return compose.onAllNodesWithText(text, substring = substring).fetchSemanticsNodes().size
    }

    /** What the field [label] holds; null: there is none. */
    protected fun field(label: String): String? {
        compose.waitForIdle()
        return compose.onAllNodes(hasText(label) and hasSetTextAction()).fetchSemanticsNodes().firstOrNull()
            ?.config?.get(SemanticsProperties.EditableText)?.text
    }

    protected fun type(label: String, text: String) {
        fill(label, text)
        compose.onNode(hasText(label) and hasSetTextAction()).performImeAction()
        compose.waitForIdle()
    }

    /** The same in a dialog, which takes a field as it is. */
    protected fun fill(label: String, text: String) {
        compose.onNode(hasText(label) and hasSetTextAction()).performTextReplacement(text)
        compose.waitForIdle()
    }

    /** A rocket with its first pyro channel set. */
    protected fun pyroRocket(name: String) = rocket(name).also { id ->
        store.edit(id) { it.copy(pyro1Enabled = true, pyro1TriggerMode = 0, pyro1TriggerValue = 1f) }
    }

    protected companion object {
        /** The network of the boards in [known]. */
        const val NETWORK = 5
    }
}
